"""What cuRobo sees, for RViz (cell_planning_curobo/rviz/curobo.rviz).

Topics, under <planning namespace>/curobo/ (/cell/planning/curobo/ on the cell):

    world               visualization_msgs/MarkerArray, latched. cuRobo's own collision world
                        (world.World: what reset_world, add/remove and sync left there), in the
                        planning frame. Republished when it changes.
    robot_spheres       visualization_msgs/MarkerArray, sphere_rate_hz while someone listens.
                        The robot as cuRobo models it for collision checking: spheres from the
                        XRDF (arm) and the fitted RG2 set (config/robot/rg2_collision_spheres.yaml),
                        at the current /joint_states. Arm blue, gripper magenta, a held
                        (attached) part green.
    plan                visualization_msgs/MarkerArray, latched. The last request: goal (axes at
                        the target pose, or at the goal joints' TCP pose), the planned TCP path
                        (green; red when it failed), and a status line (call, result, wall and cuRobo
                        solve time, points, motion time, the failure).
    display_trajectory  moveit_msgs/DisplayTrajectory, latched. The last planned trajectory, for
                        RViz's MoveIt "Trajectory" display (animated robot).

attach(backend) wraps the backend's planning calls to see requests and results; it also
serializes them on one lock (MotionGen is not thread-safe), which the sphere timer only
tries (never waits on), so the picture never delays a plan. Its own kinematics model keeps it
off MotionGen's buffers. Everything here is best effort: a failure is logged, never raised
into a plan.
"""

from __future__ import annotations

import copy
import threading
import time
from typing import Any

ARM_RGBA = (0.20, 0.55, 1.00, 0.45)
GRIPPER_RGBA = (1.00, 0.25, 0.85, 0.55)
HELD_RGBA = (0.20, 1.00, 0.40, 0.65)
DEPTH_RGBA = (1.00, 0.10, 0.10, 0.45)
WORLD_RGBA = (1.00, 0.60, 0.10, 0.55)
FLOOR_RGBA = (0.55, 0.55, 0.55, 0.25)
OK_RGBA = (0.10, 0.95, 0.30, 1.0)
FAIL_RGBA = (1.00, 0.15, 0.15, 1.0)


def _color(rgba: tuple[float, float, float, float]) -> Any:
    from std_msgs.msg import ColorRGBA

    # float() each: an int here passes Python but aborts the process in the C conversion when
    # the marker is published (rosidl asserts PyFloat_Check), which took the planning node down.
    return ColorRGBA(r=float(rgba[0]), g=float(rgba[1]), b=float(rgba[2]), a=float(rgba[3]))


def _latched(depth: int = 1) -> Any:
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(depth=depth, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)


class CuRoboViz:
    def __init__(self, node: Any, backend: Any, namespace: str, cfg: dict[str, Any] | None = None) -> None:
        from moveit_msgs.msg import DisplayTrajectory
        from visualization_msgs.msg import MarkerArray

        cfg = dict(cfg or {})
        self.node = node
        self.backend = backend
        self.frame = backend.planning_frame
        self.log = node.get_logger()
        base = namespace.rstrip("/") + "/curobo"
        self.topics = {k: f"{base}/{k}" for k in ("world", "robot_spheres", "plan", "display_trajectory")}
        self._pub_world = node.create_publisher(MarkerArray, self.topics["world"], _latched())
        self._pub_spheres = node.create_publisher(MarkerArray, self.topics["robot_spheres"], 2)
        self._pub_plan = node.create_publisher(MarkerArray, self.topics["plan"], _latched())
        self._pub_traj = node.create_publisher(DisplayTrajectory, self.topics["display_trajectory"], _latched())
        self.lock = threading.Lock()                # held by every planning call (attach)
        self._world_version: Any = None
        self._sphere_count = 0
        self._model, self._sphere_rgba = self._build_model()
        rate = float(cfg.get("sphere_rate_hz", 5.0) or 0.0)
        cb = getattr(backend, "_callback_group", None)
        kw = {"callback_group": cb} if cb is not None else {}
        if rate > 0:
            node.create_timer(1.0 / rate, self._tick_spheres, **kw)
        node.create_timer(1.0, self._tick_world, **kw)
        self.log.info(f"cuRobo visualization on {base}/{{world, robot_spheres, plan, display_trajectory}}")

    # -- model -----------------------------------------------------------------------

    def _build_model(self) -> tuple[Any, list[tuple[float, float, float, float]]]:
        from curobo.cuda_robot_model.cuda_robot_model import CudaRobotModel  # type: ignore
        from curobo.types.robot import RobotConfig  # type: ignore

        raw = copy.deepcopy(self.backend._robot_cfg)
        raw = raw.get("robot_cfg", raw)
        model = CudaRobotModel(RobotConfig.from_dict(raw, self.backend._tensor_args).kinematics)
        kc = model.kinematics_config
        idx_to_name = {i: n for n, i in (kc.link_name_to_idx_map or {}).items()}
        link_of = kc.link_sphere_idx_map.cpu().tolist() if kc.link_sphere_idx_map is not None else []
        def pick(name: str) -> tuple[float, float, float, float]:
            if name == "attached_object":
                return HELD_RGBA
            return GRIPPER_RGBA if "rg2" in name.lower() else ARM_RGBA

        rgba = [pick(idx_to_name.get(int(i), "")) for i in link_of]
        self._attach_version = -1
        return model, rgba

    def _follow_attachment(self) -> None:
        """Copy the backend's attached-object spheres into this model when they changed."""
        version = getattr(self.backend, "attach_version", 0)
        if version == self._attach_version:
            return
        try:
            src = self.backend._motion_gen.kinematics.kinematics_config.get_link_spheres("attached_object").clone()
            self._model.kinematics_config.attach_object(sphere_tensor=src, link_name="attached_object")
        except Exception as exc:  # noqa: BLE001 - no attached_object link: nothing to show
            self.log.warning(f"cuRobo visualization cannot show the held part: {exc}", throttle_duration_sec=60.0)
        self._attach_version = version

    # -- planning calls --------------------------------------------------------------

    def attach(self) -> None:
        b = self.backend
        for name in ("plan_to_pose", "plan_to_joints", "plan_cartesian"):
            setattr(b, name, self._wrap(name, getattr(b, name)))
        check = b.check_trajectory

        def check_locked(r: Any) -> Any:
            with self.lock:
                return check(r)

        b.check_trajectory = check_locked

    def _wrap(self, call: str, fn: Any) -> Any:
        def wrapped(r: Any) -> Any:
            with self.lock:
                self.backend._last_curobo = None
                t0 = time.monotonic()
                try:
                    out = fn(r)
                except Exception as exc:  # noqa: BLE001 - PlanningFailure and anything else: show, re-raise
                    self._show(call, r, None, time.monotonic() - t0, str(exc))
                    raise
                self._show(call, r, out, time.monotonic() - t0, "")
                return out

        return wrapped

    def _show(self, call: str, r: Any, out: Any, elapsed: float, error: str) -> None:
        try:
            self._publish_plan(call, r, out, elapsed, error)
        except Exception as exc:  # noqa: BLE001
            self.log.warning(f"cuRobo visualization of {call} failed: {exc}")

    def _publish_plan(self, call: str, r: Any, out: Any, elapsed: float, error: str) -> None:
        from geometry_msgs.msg import Point
        from moveit_msgs.msg import DisplayTrajectory, RobotTrajectory
        from visualization_msgs.msg import Marker, MarkerArray

        now = self.node.get_clock().now().to_msg()
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        mid = 0

        def marker(kind: int, frame: str, ns: str) -> Any:
            nonlocal mid
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, now
            m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            mid += 1
            arr.markers.append(m)
            return m

        # goals
        goals: list[tuple[str, Any]] = []                 # (frame, geometry_msgs/Pose)
        if call == "plan_to_pose":
            goals.append((r.target.header.frame_id or self.frame, r.target.pose))
        elif call == "plan_cartesian":
            goals += [(w.header.frame_id or self.frame, w.pose) for w in r.waypoints]
        elif call == "plan_to_joints":
            table = dict(zip(r.joint_names, r.joint_positions))
            names = self.backend._joint_names
            if all(n in table for n in names):
                goals.append((self.frame, self._tcp_poses([[float(table[n]) for n in names]])[0]))
        for frame, pose in goals:
            m = marker(Marker.LINE_LIST, frame, "goal")
            m.pose = pose
            m.scale.x = 0.006
            for axis, rgba in (((0.08, 0, 0), (1, 0, 0, 1)), ((0, 0.08, 0), (0, 1, 0, 1)), ((0, 0, 0.08), (0, 0, 1, 1))):
                m.points += [Point(), Point(x=float(axis[0]), y=float(axis[1]), z=float(axis[2]))]
                m.colors += [_color(rgba), _color(rgba)]

        # path
        traj = out.trajectory if out is not None else None
        positions = [list(p.positions) for p in traj.points] if traj is not None else []
        if len(positions) >= 2:
            m = marker(Marker.LINE_STRIP, self.frame, "tcp_path")
            m.scale.x = 0.004
            m.color = _color(OK_RGBA)
            for p in self._tcp_poses(positions):
                m.points.append(Point(x=p.position.x, y=p.position.y, z=p.position.z))

        # status
        res = getattr(self.backend, "_last_curobo", None)
        bits = [f"cuRobo {call}: " + ("OK" if not error else "FAILED"), f"{elapsed:.2f} s"]
        if res is not None:
            bits.append(f"cuRobo solve {float(getattr(res, 'solve_time', 0.0)):.2f} s")
        if positions:
            bits.append(f"{len(positions)} points, {self._duration(traj):.1f} s motion")
        text = ", ".join(bits)
        if error:
            text += "\n" + error[:160]
        elif res is not None and getattr(res, "status", None) is not None:
            text += f"\nstatus {res.status}"
        m = marker(Marker.TEXT_VIEW_FACING, self.frame, "status")
        m.pose.position.z = 1.0
        m.scale.z = 0.045
        m.color = _color(OK_RGBA if not error else FAIL_RGBA)
        m.text = text
        self._pub_plan.publish(arr)

        if traj is not None and traj.points:
            d = DisplayTrajectory()
            rt = RobotTrajectory()
            rt.joint_trajectory = traj
            d.trajectory.append(rt)
            d.trajectory_start.joint_state.name = list(traj.joint_names)
            d.trajectory_start.joint_state.position = list(traj.points[0].positions)
            self._pub_traj.publish(d)

    @staticmethod
    def _duration(traj: Any) -> float:
        t = traj.points[-1].time_from_start
        return t.sec + t.nanosec * 1e-9

    def _tcp_poses(self, positions: list[list[float]]) -> list[Any]:
        from geometry_msgs.msg import Pose

        q = self.backend._tensor_args.to_device(positions)
        st = self._model.get_state(q)
        pos = st.ee_position.cpu().numpy().tolist()
        quat = st.ee_quaternion.cpu().numpy().tolist()               # w x y z
        out = []
        for p, qq in zip(pos, quat):
            ps = Pose()
            ps.position.x, ps.position.y, ps.position.z = (float(v) for v in p)
            ps.orientation.w, ps.orientation.x, ps.orientation.y, ps.orientation.z = (float(v) for v in qq)
            out.append(ps)
        return out

    # -- timers ---------------------------------------------------------------------------

    def _tick_spheres(self) -> None:
        if self._pub_spheres.get_subscription_count() == 0:
            return
        with self.backend._lock:
            js = self.backend._joint_state
        if js is None:
            return
        table = dict(zip(js.name, js.position))
        names = self.backend._joint_names
        if not all(n in table for n in names):
            return
        gpu = getattr(self.backend, "gpu_lock", None)          # any planning-service call running
        if gpu is not None and not gpu.acquire(blocking=False):
            return
        if not self.lock.acquire(blocking=False):            # a plan is running: skip this frame
            if gpu is not None:
                gpu.release()
            return
        try:
            self._follow_attachment()
            sph = self._model.get_state(self.backend._tensor_args.to_device([[float(table[n]) for n in names]]))
            data = sph.get_link_spheres()[0].cpu().numpy().tolist()
        except Exception as exc:  # noqa: BLE001
            self.log.warning(f"cuRobo sphere visualization failed: {exc}", throttle_duration_sec=30.0)
            return
        finally:
            self.lock.release()
            if gpu is not None:
                gpu.release()
        from visualization_msgs.msg import Marker, MarkerArray

        now = self.node.get_clock().now().to_msg()
        arr = MarkerArray()
        n = 0
        for i, (x, y, z, radius) in enumerate(data):
            if radius <= 0.0:
                continue
            m = Marker()
            m.header.frame_id, m.header.stamp = self.frame, now
            m.ns, m.id, m.type, m.action = "robot_spheres", i, Marker.SPHERE, Marker.ADD
            m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = m.scale.z = 2.0 * float(radius)
            m.color = _color(self._sphere_rgba[i] if i < len(self._sphere_rgba) else ARM_RGBA)
            arr.markers.append(m)
            n += 1
        if n != self._sphere_count:
            if self._sphere_count:
                clear = Marker()
                clear.action = Marker.DELETEALL
                arr.markers.insert(0, clear)
            self._sphere_count = n
        self._pub_spheres.publish(arr)

    def _tick_world(self) -> None:
        world = self.backend.world
        depth = getattr(self.backend, "depth_layer", None)
        version = (world.version, depth.version if depth is not None else 0)
        if version == self._world_version:
            return
        self._world_version = version
        try:
            arr = self._world_markers(world.objects())
            if depth is not None:
                self._add_depth_markers(arr, depth)
            self._pub_world.publish(arr)
        except Exception as exc:  # noqa: BLE001
            self.log.warning(f"cuRobo world visualization failed: {exc}", throttle_duration_sec=30.0)

    def _add_depth_markers(self, arr: Any, depth: Any) -> None:
        """The depth layer's obstacles (unknown objects), red boxes named depth_<n>."""
        from visualization_msgs.msg import Marker

        now = self.node.get_clock().now().to_msg()
        half = 0.5 * depth.voxel_size
        for i, (lo, hi, n) in enumerate(depth.boxes()):
            lo, hi = lo - half, hi + half
            m = Marker()
            m.header.frame_id, m.header.stamp = self.frame, now
            m.ns, m.id, m.type, m.action = "depth_obstacles", i, Marker.CUBE, Marker.ADD
            c = (lo + hi) * 0.5
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in c)
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = (float(v) for v in (hi - lo))
            m.color = _color(DEPTH_RGBA)
            arr.markers.append(m)

    def _world_markers(self, objects: list[Any]) -> Any:
        from geometry_msgs.msg import Point
        from visualization_msgs.msg import Marker, MarkerArray

        now = self.node.get_clock().now().to_msg()
        arr = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        arr.markers.append(clear)
        for i, o in enumerate(objects):
            m = Marker()
            m.header.frame_id, m.header.stamp = o.frame_id or self.frame, now
            m.ns, m.id, m.action = o.object_id, i, Marker.ADD
            x, y, z, qw, qx, qy, qz = o.pose
            m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
            m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z = qw, qx, qy, qz
            m.color = _color(FLOOR_RGBA if "floor" in o.object_id else WORLD_RGBA)
            if o.kind == "cuboid":
                m.type = Marker.CUBE
                m.scale.x, m.scale.y, m.scale.z = (float(v) for v in o.dims[:3])
            elif o.kind == "sphere":
                m.type = Marker.SPHERE
                m.scale.x = m.scale.y = m.scale.z = 2.0 * float(o.dims[0])
            elif o.kind == "cylinder":
                m.type = Marker.CYLINDER
                m.scale.x = m.scale.y = 2.0 * float(o.dims[0])
                m.scale.z = float(o.dims[1])
            elif o.kind == "mesh":
                m.type = Marker.TRIANGLE_LIST
                m.scale.x = m.scale.y = m.scale.z = 1.0
                for f in o.faces:
                    for k in f:
                        v = o.vertices[k]
                        m.points.append(Point(x=float(v[0]), y=float(v[1]), z=float(v[2])))
            else:
                continue
            arr.markers.append(m)
            label = Marker()
            label.header = m.header
            label.ns, label.id, label.type, label.action = "labels", i, Marker.TEXT_VIEW_FACING, Marker.ADD
            label.pose.position.x, label.pose.position.y, label.pose.position.z = x, y, z + 0.06
            label.pose.orientation.w = 1.0
            label.scale.z = 0.03
            label.color = _color((1.0, 1.0, 1.0, 0.9))
            label.text = o.object_id
            arr.markers.append(label)
        return arr
