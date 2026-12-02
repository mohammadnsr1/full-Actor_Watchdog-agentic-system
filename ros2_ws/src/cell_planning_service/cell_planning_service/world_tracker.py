"""Keep the planning world current: known objects at their live poses, held parts attached.

Runs inside the planning service node (both backends), on a timer:

    poses     /get_object_poses (scene_tf_sync_node, the cell's one TF owner): every registry
              object at its TF pose now. In sim TF carries Isaac's ground truth; on hardware the
              pose estimates. Same code.
    world     each tracked object that is missing from the planning world (after a reset_world,
              at start) or moved more than position_m / orientation_deg since it was last synced
              is synced again (backend.sync_collision_objects: registry geometry at the TF pose).
              Attached objects are left alone: they move with the gripper.
    attach    part_lifted on /cell/physical_events attaches the part when no planner did;
              part_released detaches it. Planners should attach right after closing on a part
              (`<ns>/attach_object`): the lift starts before part_lifted can fire.

Tracked objects: planner.world_tracking.objects, or (empty) whatever the first full sync gave
geometry to (base1 and the parts on the fmb1 stage; placement frames and disabled entries have
none). Every backend call runs under the service server's lock, which the tracker only tries:
a tick is skipped while a plan runs, never the other way round. Unknown objects (a hand, a
dropped tool) are the depth layer's (cuRobo, planner.depth_obstacles).
"""

from __future__ import annotations

import json
import math
import threading
from collections import deque
from typing import Any


def _pose_tuple(p: dict[str, Any]) -> tuple[float, ...]:
    pos, ori = p["position"], p["orientation"]
    return (float(pos["x"]), float(pos["y"]), float(pos["z"]),
            float(ori["x"]), float(ori["y"]), float(ori["z"]), float(ori["w"]))


def moved(a: tuple[float, ...] | None, b: tuple[float, ...], position_m: float, orientation_deg: float) -> bool:
    """True when b is more than position_m or orientation_deg away from a (a None: always)."""
    if a is None:
        return True
    if math.dist(a[:3], b[:3]) > position_m:
        return True
    dot = abs(sum(x * y for x, y in zip(a[3:], b[3:])))
    angle = math.degrees(2.0 * math.acos(min(1.0, dot)))
    return angle > orientation_deg


class WorldTracker:
    def __init__(self, node: Any, backend: Any, server: Any, cfg: dict[str, Any], poses_service: str,
                 events_topic: str, callback_group: Any = None) -> None:
        from cell_planner_msgs.msg import PhysicalEvent
        from robot_backend_interfaces.srv import GetObjectPoses

        self.node, self.backend, self.server = node, backend, server
        self.log = node.get_logger()
        self.period_s = float(cfg.get("period_s", 0.2) or 0.2)
        self.position_m = float(cfg.get("position_m", 0.001) or 0.001)
        self.orientation_deg = float(cfg.get("orientation_deg", 0.5) or 0.5)
        self.auto_attach = bool(cfg.get("auto_attach", True))
        self.tracked: set[str] = {str(o) for o in (cfg.get("objects") or [])}
        self.static = [static_object(s) for s in (cfg.get("static_objects") or [])]
        self._learned = bool(self.tracked)
        self._last: dict[str, tuple[float, ...]] = {}
        self._events: deque[tuple[str, str]] = deque(maxlen=50)
        self._busy = threading.Lock()
        self._missing_logged: set[str] = set()
        kw = {"callback_group": callback_group} if callback_group is not None else {}
        self._poses = node.create_client(GetObjectPoses, poses_service, **kw)
        self._GetObjectPoses = GetObjectPoses
        node.create_subscription(PhysicalEvent, events_topic, self._on_event, 50, **kw)
        node.create_timer(self.period_s, self._tick, **kw)
        self.log.info(f"world tracking on: every {self.period_s:.2f} s, resync past {self.position_m * 1000:.1f} mm / "
                      f"{self.orientation_deg:.1f} deg, objects {sorted(self.tracked) or '(learned from the first sync)'}, "
                      f"auto attach {self.auto_attach}")

    # -- inputs ------------------------------------------------------------------

    def _on_event(self, msg: Any) -> None:
        if self.auto_attach and msg.kind in ("part_lifted", "part_released") and msg.scene_ids:
            self._events.append((str(msg.kind), str(msg.scene_ids[0])))

    def _fetch_poses(self) -> dict[str, tuple[float, ...]] | None:
        if not self._poses.service_is_ready():
            return None
        req = self._GetObjectPoses.Request()
        req.enabled_only = True
        future = self._poses.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(2.0) or future.exception() is not None:
            return None
        res = future.result()
        out = {}
        for p in json.loads(res.poses_json or "[]"):
            if p.get("ok") and p.get("object_id") and p.get("pose"):
                out[str(p["object_id"])] = _pose_tuple(p["pose"])
        return out

    # -- the tick -------------------------------------------------------------------

    def _tick(self) -> None:
        if not self._busy.acquire(blocking=False):            # the previous tick still running
            return
        try:
            poses = self._fetch_poses()                          # outside the server lock
            if poses is None:
                return
            if not self.server.lock.acquire(blocking=False):     # a plan is running: next tick
                return
            try:
                self._handle_events()
                self._sync(poses)
            finally:
                self.server.lock.release()
        except Exception as exc:  # noqa: BLE001 - tracking must never take the planning node down
            self.log.warning(f"world tracking tick failed: {exc}", throttle_duration_sec=30.0)
        finally:
            self._busy.release()

    def _handle_events(self) -> None:
        while self._events:
            kind, part = self._events.popleft()
            held = self.backend.attached_ids()
            try:
                if kind == "part_lifted" and part not in held and not held:
                    r = self.backend.attach_object(part)
                    self.log.info(f"auto attach on part_lifted: {r.message}")
                elif kind == "part_released" and part in held:
                    r = self.backend.detach_object(part)
                    self._last.pop(part, None)
                    self.log.info(f"auto detach on part_released: {r.message}")
            except Exception as exc:  # noqa: BLE001
                self.log.warning(f"auto {kind} for {part} failed: {exc}")

    def _ensure_static(self) -> None:
        """Fixed cell structure (static_objects) back in the world when missing (start, reset)."""
        if not self.static:
            return
        present = self.backend.world_object_ids()
        for obj in self.static:
            if obj.id not in present:
                import copy

                r = self.backend.add_collision_object(copy.deepcopy(obj))
                if not r.ok:
                    self.log.warning(f"world tracking: static {obj.id} refused: {r.message}", throttle_duration_sec=30.0)

    def _sync(self, poses: dict[str, tuple[float, ...]]) -> None:
        self._ensure_static()
        if not self._learned:
            if self.backend.attached_ids():
                return                                          # a full sync now would include it
            res = self.backend.sync_collision_objects([])
            self.tracked = set(res.synced)
            self._learned = bool(self.tracked)
            for oid in self.tracked:
                if oid in poses:
                    self._last[oid] = poses[oid]
            if self._learned:
                self.log.info(f"world tracking follows {sorted(self.tracked)}")
            return
        held = self.backend.attached_ids()
        present = self.backend.world_object_ids()
        changed = []
        for oid in sorted(self.tracked - held):
            pose = poses.get(oid)
            if pose is None:
                if oid not in self._missing_logged:
                    self.log.warning(f"world tracking: no pose for {oid} (TF missing or stale)")
                    self._missing_logged.add(oid)
                continue
            self._missing_logged.discard(oid)
            if oid not in present or moved(self._last.get(oid), pose, self.position_m, self.orientation_deg):
                changed.append(oid)
        if not changed:
            return
        res = self.backend.sync_collision_objects(changed)
        for oid in res.synced:
            if oid in poses:
                self._last[oid] = poses[oid]
        if res.failed:
            self.log.warning(f"world tracking: sync failed for {list(res.failed)}: {res.message}",
                             throttle_duration_sec=10.0)


def static_object(spec: dict[str, Any]) -> Any:
    """A static_objects entry ({id, frame, min, max}) as a box CollisionObject."""
    from geometry_msgs.msg import Pose
    from moveit_msgs.msg import CollisionObject
    from shape_msgs.msg import SolidPrimitive

    lo, hi = [float(v) for v in spec["min"]], [float(v) for v in spec["max"]]
    if any(h <= l for l, h in zip(lo, hi)):
        raise ValueError(f"static object {spec.get('id')}: max must exceed min")
    obj = CollisionObject()
    obj.id = str(spec["id"])
    obj.header.frame_id = str(spec.get("frame") or "world")
    prim = SolidPrimitive()
    prim.type = SolidPrimitive.BOX
    prim.dimensions = [h - l for l, h in zip(lo, hi)]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = ((l + h) * 0.5 for l, h in zip(lo, hi))
    pose.orientation.w = 1.0
    obj.primitives = [prim]
    obj.primitive_poses = [pose]
    obj.operation = CollisionObject.ADD
    return obj


def static_ids(planner: dict[str, Any]) -> list[str]:
    return [str(s["id"]) for s in (tracking_config(planner).get("static_objects") or [])]


def tracking_config(planner: dict[str, Any]) -> dict[str, Any]:
    return dict(planner.get("world_tracking") or {})


def start_tracking(node: Any, backend: Any, server: Any, planner: dict[str, Any], platform: Any,
                   callback_group: Any = None) -> WorldTracker | None:
    cfg = tracking_config(planner)
    if not cfg.get("enabled", True):
        node.get_logger().info("world tracking off (planner.world_tracking.enabled false)")
        return None
    return WorldTracker(node, backend, server, cfg, platform.service("get_object_poses"),
                        platform.topic("physical_events"), callback_group)


__all__ = ["WorldTracker", "moved", "start_tracking", "static_ids", "static_object", "tracking_config"]
