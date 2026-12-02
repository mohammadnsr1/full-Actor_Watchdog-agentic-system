"""Unknown obstacles from the scene depth camera, for the cuRobo world.

planner.depth_obstacles: true turns it on (config/cell.yaml planner.curobo.depth). What is
in the cell but in no registry (a hand, a dropped tool, a box someone left) blocks planning
without anyone naming it. Known objects (parts, fixtures, the table) are the world tracker's
(cell_planning_service/world_tracker.py) and are cut out of the depth data here.

Per depth frame (processed at most process_hz):
    stamp       the frame is placed with the camera's TF at the frame's own stamp; a frame
                without TF at that time is skipped, never placed with a later transform.
    robot       points inside the robot's collision spheres at that time (cuRobo's own model,
                joint states interpolated to the stamp, a held part included), inflated by
                robot_margin_m, are dropped: the arm never sees itself.
    known       points inside a world object's box (tracked parts, base1, the floor/table),
                inflated by known_margin_m, are dropped.
    occupancy   a fixed voxel grid over bounds (planning frame). Each processed frame adds
                hit to the voxels its points fall in and takes miss from every voxel; a voxel
                counts as occupied from occupied_at and is clamped to [0, max_score]. A thing
                must be seen in several frames before it counts, and fades a few frames after
                it is gone (or hidden: occlusion also fades it).
Output: occupied voxels grouped into connected clusters, each one a cuboid (its box, grown
by half a voxel) named depth_<n>, at most max_obstacles (largest first). cuRobo's mesh
collision checker takes cuboids natively; the clusters show in RViz with the world.

The camera's points are in sim time (Isaac) or the driver's clock (hardware); joint states
the same: the stamps are compared, never wall time.
"""

from __future__ import annotations

import bisect
import threading
import time
from collections import deque
from typing import Any

import numpy as np

from sensor_msgs.msg import CameraInfo, Image, JointState


def _stamp(msg: Any) -> float:
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9


def _quat_to_mat(w: float, x: float, y: float, z: float) -> np.ndarray:
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


class OccupancyGrid:
    """Hit/miss voxel scores over an axis-aligned box. Pure numpy (tested without ROS)."""

    def __init__(self, bounds_min: Any, bounds_max: Any, voxel: float, hit: float = 1.0, miss: float = 0.5,
                 occupied_at: float = 2.5, max_score: float = 5.0) -> None:
        self.lo = np.asarray(bounds_min, dtype=float)
        self.hi = np.asarray(bounds_max, dtype=float)
        self.voxel = float(voxel)
        self.shape = np.maximum(np.ceil((self.hi - self.lo) / self.voxel).astype(int), 1)
        self.score = np.zeros(tuple(self.shape), dtype=np.float32)
        self.hit, self.miss, self.occupied_at, self.max_score = float(hit), float(miss), float(occupied_at), float(max_score)

    def update(self, points: np.ndarray) -> None:
        self.score -= self.miss
        if points.size:
            inside = np.all((points >= self.lo) & (points < self.hi), axis=1)
            idx = np.floor((points[inside] - self.lo) / self.voxel).astype(int)
            if idx.size:
                idx = np.clip(idx, 0, self.shape - 1)
                flat = np.unique(np.ravel_multi_index(idx.T, self.shape))
                self.score.reshape(-1)[flat] += self.hit + self.miss      # net +hit for a voxel seen this frame
        np.clip(self.score, 0.0, self.max_score, out=self.score)

    def occupied(self) -> np.ndarray:
        return self.score >= self.occupied_at

    def clear(self) -> None:
        self.score[:] = 0.0

    def clusters(self, max_obstacles: int) -> list[tuple[np.ndarray, np.ndarray, int]]:
        """Connected (6-neighbour) occupied clusters as (box_min, box_max, voxel count), largest first."""
        cells = {tuple(int(v) for v in i) for i in np.argwhere(self.occupied())}
        out = []
        while cells:                               # flood fill over the (few) occupied voxels
            seed = cells.pop()
            stack, members = [seed], [seed]
            while stack:
                x, y, z = stack.pop()
                for n in ((x + 1, y, z), (x - 1, y, z), (x, y + 1, z), (x, y - 1, z), (x, y, z + 1), (x, y, z - 1)):
                    if n in cells:
                        cells.remove(n)
                        stack.append(n)
                        members.append(n)
            idx = np.array(members)
            out.append((self.lo + idx.min(axis=0) * self.voxel, self.lo + (idx.max(axis=0) + 1) * self.voxel, len(members)))
        out.sort(key=lambda c: -c[2])
        return out[:max_obstacles]


class DepthObstacleLayer:
    def __init__(self, node: Any, settings: dict[str, Any], tensor_args: Any, callback_group: Any = None) -> None:
        self.node = node
        self.log = node.get_logger()
        self.settings = dict(settings or {})
        self.tensor_args = tensor_args
        s = self.settings
        self.voxel_size = float(s.get("voxel_size_m", 0.0) or 0.0)
        self.max_depth = float(s.get("max_depth_m", 0.0) or 0.0)
        lo, hi = np.array(s.get("bounds_min", [0, 0, 0]), float), np.array(s.get("bounds_max", [0, 0, 0]), float)
        if self.voxel_size <= 0 or self.max_depth <= 0 or np.any(hi <= lo):
            raise RuntimeError("depth obstacles on but planner.curobo.depth voxel_size_m, max_depth_m, "
                               "bounds_min/bounds_max (planning frame) are not set")
        self.stride = int(s.get("pixel_stride", 4) or 4)
        self.process_period = 1.0 / float(s.get("process_hz", 5.0) or 5.0)
        self.robot_margin = float(s.get("robot_margin_m", 0.02))
        self.known_margin = float(s.get("known_margin_m", 0.01))
        self.max_obstacles = int(s.get("max_obstacles", 24))
        self.exclude = [(np.asarray(b["min"], float), np.asarray(b["max"], float)) for b in (s.get("exclude_boxes") or [])]
        self.min_cluster_voxels = int(s.get("min_cluster_voxels", 2))
        self.grid = OccupancyGrid(lo, hi, self.voxel_size, float(s.get("hit", 1.0)), float(s.get("miss", 0.5)),
                                  float(s.get("occupied_at", 2.5)), float(s.get("max_score", 5.0)))
        self.planning_frame = ""                 # set by attach(backend)
        self.backend: Any = None
        self._model: Any = None
        self._lock = threading.Lock()
        self._info: CameraInfo | None = None
        self._js: deque[tuple[float, dict[str, float]]] = deque(maxlen=400)
        self._js_t: list[float] = []
        self._last_processed = 0.0
        self._boxes: list[tuple[np.ndarray, np.ndarray, int]] = []
        self.version = 0
        self.stats: dict[str, Any] = {"frames": 0, "skipped_no_tf": 0, "skipped_no_joints": 0}
        from tf2_ros import Buffer, TransformListener  # type: ignore

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, node)
        kw = {"callback_group": callback_group} if callback_group is not None else {}
        node.create_subscription(Image, str(s.get("depth_topic")), self._on_depth, 2, **kw)
        node.create_subscription(CameraInfo, str(s.get("camera_info_topic")), self._on_info, 1, **kw)
        node.create_subscription(JointState, str(s.get("joint_state_topic") or "/joint_states"), self._on_js, 50, **kw)

    # -- wiring ----------------------------------------------------------------------

    def attach(self, backend: Any) -> None:
        """The backend this layer feeds: its planning frame, its world (known objects), its
        robot model (spheres, attached part included)."""
        from curobo.cuda_robot_model.cuda_robot_model import CudaRobotModel  # type: ignore
        from curobo.types.robot import RobotConfig  # type: ignore
        import copy

        self.backend = backend
        self.planning_frame = backend.planning_frame
        raw = copy.deepcopy(backend._robot_cfg)
        raw = raw.get("robot_cfg", raw)
        self._model = CudaRobotModel(RobotConfig.from_dict(raw, self.tensor_args).kinematics)
        self._attach_version = -1

    def _on_info(self, msg: CameraInfo) -> None:
        with self._lock:
            self._info = msg

    def _on_js(self, msg: JointState) -> None:
        t = _stamp(msg)
        with self._lock:
            if self._js and t <= self._js[-1][0]:
                if t < self._js[-1][0] - 1.0:          # sim time went back (reload): start over
                    self._js.clear()
                else:
                    return
            self._js.append((t, dict(zip(msg.name, msg.position))))

    def _joints_at(self, t: float) -> list[float] | None:
        names = list(self.backend._joint_names)
        with self._lock:
            hist = list(self._js)
        if not hist:
            return None
        times = [h[0] for h in hist]
        i = bisect.bisect_left(times, t)
        if i == 0:
            a = b = hist[0]
        elif i >= len(hist):
            a = b = hist[-1]
        else:
            a, b = hist[i - 1], hist[i]
        if abs(a[0] - t) > 0.5 and abs(b[0] - t) > 0.5:     # no joint state near the frame
            return None
        w = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
        try:
            return [(1 - w) * float(a[1][n]) + w * float(b[1][n]) for n in names]
        except KeyError:
            return None

    # -- per frame ------------------------------------------------------------------------

    def _on_depth(self, msg: Image) -> None:
        now = time.monotonic()
        if self.backend is None or now - self._last_processed < self.process_period:
            return
        self._last_processed = now
        try:
            self._process(msg)
        except Exception as exc:  # noqa: BLE001 - a bad frame must never take the planner down
            self.log.warning(f"depth layer: frame failed: {exc}", throttle_duration_sec=30.0)

    def _process(self, msg: Image) -> None:
        from rclpy.duration import Duration
        from rclpy.time import Time

        with self._lock:
            info = self._info
        if info is None:
            return
        if msg.encoding == "32FC1":
            depth = np.frombuffer(bytes(msg.data), dtype=np.float32).reshape(msg.height, msg.width)
        elif msg.encoding == "16UC1":
            depth = np.frombuffer(bytes(msg.data), dtype=np.uint16).reshape(msg.height, msg.width).astype(np.float32) / 1000.0
        else:
            return
        t = _stamp(msg)
        try:
            tf = self._tf_buffer.lookup_transform(self.planning_frame, msg.header.frame_id,
                                                  Time(seconds=t, clock_type=self.node.get_clock().clock_type),
                                                  timeout=Duration(seconds=0.05))
        except Exception:  # noqa: BLE001 - no TF at the frame's time: skip, never use a later one
            self.stats["skipped_no_tf"] += 1
            return
        q = self._joints_at(t)
        if q is None:
            self.stats["skipped_no_joints"] += 1
            return
        lock = getattr(self.backend, "gpu_lock", None)
        if lock is not None and not lock.acquire(blocking=False):   # a planning call is on the GPU
            self.stats["skipped_busy"] = self.stats.get("skipped_busy", 0) + 1
            return
        try:
            self._process_points(depth, info, tf, q)
        finally:
            if lock is not None:
                lock.release()

    def _process_points(self, depth: np.ndarray, info: Any, tf: Any, q: list[float]) -> None:
        fx, fy, cx, cy = info.k[0], info.k[4], info.k[2], info.k[5]
        v, u = np.mgrid[0:depth.shape[0]:self.stride, 0:depth.shape[1]:self.stride]
        z = depth[::self.stride, ::self.stride]
        ok = np.isfinite(z) & (z > 0.05) & (z < self.max_depth)
        pts = np.stack([(u[ok] - cx) * z[ok] / fx, (v[ok] - cy) * z[ok] / fy, z[ok]], axis=1)
        r, tr = tf.transform.rotation, tf.transform.translation
        pts = pts @ _quat_to_mat(r.w, r.x, r.y, r.z).T + np.array([tr.x, tr.y, tr.z])
        inside = np.all((pts >= self.grid.lo) & (pts < self.grid.hi), axis=1)
        pts = pts[inside]
        pts = self._drop_robot(pts, q)
        pts = self._drop_known(pts)
        self.grid.update(pts)
        boxes = [c for c in self.grid.clusters(self.max_obstacles) if c[2] >= self.min_cluster_voxels]
        changed = len(boxes) != len(self._boxes) or any(
            np.any(np.abs(a[0] - b[0]) > 1e-6) or np.any(np.abs(a[1] - b[1]) > 1e-6) for a, b in zip(boxes, self._boxes))
        with self._lock:
            self._boxes = boxes
            if changed:
                self.version += 1
        self.stats["frames"] += 1
        self.stats["last_points"] = int(pts.shape[0])
        self.stats["obstacles"] = len(boxes)

    def _drop_robot(self, pts: np.ndarray, q: list[float]) -> np.ndarray:
        if pts.size == 0 or self._model is None:
            return pts
        version = getattr(self.backend, "attach_version", 0)
        if version != self._attach_version:                    # follow the held part
            try:
                src = self.backend._motion_gen.kinematics.kinematics_config.get_link_spheres("attached_object").clone()
                self._model.kinematics_config.attach_object(sphere_tensor=src, link_name="attached_object")
            except Exception:  # noqa: BLE001
                pass
            self._attach_version = version
        sph = self._model.get_state(self.tensor_args.to_device([q])).get_link_spheres()[0].cpu().numpy()
        sph = sph[sph[:, 3] > 0]
        if sph.size == 0:
            return pts
        keep = np.ones(len(pts), dtype=bool)
        for chunk in range(0, len(sph), 64):
            s = sph[chunk:chunk + 64]
            d = np.linalg.norm(pts[:, None, :] - s[None, :, :3], axis=2)
            keep &= ~np.any(d <= s[None, :, 3] + self.robot_margin, axis=1)
        return pts[keep]

    def _drop_known(self, pts: np.ndarray) -> np.ndarray:
        if pts.size == 0 or self.backend is None:
            return pts
        keep = np.ones(len(pts), dtype=bool)
        for lo, hi in self.exclude:                      # configured never-obstacles (the robot's base)
            keep &= ~np.all((pts >= lo) & (pts <= hi), axis=1)
        for o in self.backend.world.objects():
            lo, hi = _object_box(o)
            if lo is None:
                continue
            m = self.known_margin
            keep &= ~np.all((pts >= lo - m) & (pts <= hi + m), axis=1)
        return pts[keep]

    # -- for the backend -----------------------------------------------------------------

    def boxes(self) -> list[tuple[np.ndarray, np.ndarray, int]]:
        with self._lock:
            return list(self._boxes)

    def augment(self, world_cfg: Any) -> Any:
        """world_cfg plus one cuboid per occupied cluster (depth_<n>)."""
        from curobo.geom.types import Cuboid  # type: ignore

        half = 0.5 * self.voxel_size
        extra = []
        for i, (lo, hi, _n) in enumerate(self.boxes()):
            lo, hi = lo - half, hi + half
            c = (lo + hi) * 0.5
            extra.append(Cuboid(name=f"depth_{i}", pose=[*c.tolist(), 1.0, 0.0, 0.0, 0.0], dims=(hi - lo).tolist()))
        world_cfg.cuboid = list(world_cfg.cuboid or []) + extra
        return world_cfg

    def clear(self) -> None:
        """Forget everything seen (reset_world: the scene was reset)."""
        self.grid.clear()
        with self._lock:
            self._boxes = []
            self.version += 1


def _object_box(o: Any) -> tuple[np.ndarray | None, np.ndarray | None]:
    """A world.WorldObject's axis-aligned box in the planning frame (conservative for rotated shapes)."""
    x, y, z, qw, qx, qy, qz = o.pose
    rot = _quat_to_mat(qw, qx, qy, qz)
    c = np.array([x, y, z])
    if o.kind == "cuboid":
        half = np.asarray(o.dims[:3], float) * 0.5
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * half
        pts = corners @ rot.T + c
    elif o.kind == "mesh" and o.vertices:
        pts = np.asarray(o.vertices, float) @ rot.T + c
    elif o.kind == "sphere":
        r = float(o.dims[0])
        return c - r, c + r
    elif o.kind == "cylinder":
        r, h = float(o.dims[0]), float(o.dims[1])
        ext = np.array([r, r, h / 2]) + 0.0
        corners = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * ext
        pts = corners @ rot.T + c
    else:
        return None, None
    return pts.min(axis=0), pts.max(axis=0)
