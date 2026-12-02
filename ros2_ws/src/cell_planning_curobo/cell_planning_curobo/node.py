"""The cuRobo-backed planning service node (same services as the MoveIt node)."""

from __future__ import annotations

import sys
from pathlib import Path

from cell_planning_service.cell_config import load_cell_config, planner_section, repo_root

from cell_planning_curobo.venv import ensure_curobo_environment


def _resolve(spec: str, root: Path) -> Path:
    if ":" in spec and not spec.startswith("/"):
        package, rel = spec.split(":", 1)
        from ament_index_python.packages import get_package_share_directory

        return Path(get_package_share_directory(package)) / rel
    p = Path(spec).expanduser()
    return p if p.is_absolute() else root / p


def main(args: list[str] | None = None) -> int:
    # Config is read before the re-exec so the interpreter path is known.
    config, path = load_cell_config()
    if not config:
        print(f"cell_planning_curobo: config/cell.yaml not found (looked at {path})", file=sys.stderr)
        return 2
    planner = planner_section(config)
    if str(planner.get("backend", "")).strip().lower() != "curobo":
        print("cell_planning_curobo: planner.backend is not 'curobo'; refusing to start", file=sys.stderr)
        return 2
    curobo_cfg = dict(planner.get("curobo", {}) or {})
    try:
        ensure_curobo_environment(str(curobo_cfg.get("python", "")))
    except RuntimeError as exc:
        print(f"cell_planning_curobo: {exc}", file=sys.stderr)
        return 2

    import rclpy
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node

    from cell_planning_service.service_server import PlanningServiceServer

    from cell_planning_curobo.curobo_backend import CuRoboBackend

    root = repo_root() or path.parent.parent
    # Names from the platform config; cell.yaml planner.* overrides when set.
    from cell_platform_interfaces.platform_config import load_platform_config

    platform = load_platform_config(repo_root=root)
    curobo_cfg["services"] = {k: platform.service(k) for k in ("sync_scene_objects", "get_planning_scene",
                                                                "apply_planning_scene")}
    from cell_planning_service.world_tracker import static_ids

    curobo_cfg["keep_world_objects"] = list(planner.get("keep_world_objects") or []) + static_ids(planner)
    if not curobo_cfg.get("base_link"):
        curobo_cfg["base_link"] = platform.frame("base")
    if not curobo_cfg.get("ee_link"):
        curobo_cfg["ee_link"] = platform.frame("tcp")
    depth_cfg = dict(curobo_cfg.get("depth", {}) or {})
    if not depth_cfg.get("depth_topic"):
        depth_cfg["depth_topic"] = platform.camera_topic("camera2", "depth")
    if not depth_cfg.get("camera_info_topic"):
        depth_cfg["camera_info_topic"] = platform.camera_topic("camera2", "camera_info")
    if not depth_cfg.get("world_frame"):
        depth_cfg["world_frame"] = platform.frame("world")
    joint_state_topic = str(planner.get("joint_state_topic") or platform.topic("joint_states"))
    depth_cfg.setdefault("joint_state_topic", joint_state_topic)
    curobo_cfg["depth"] = depth_cfg
    rclpy.init(args=args)
    node = Node("cell_planning_service")
    node.declare_parameter("cell_config_path", "")
    group = ReentrantCallbackGroup()
    limits_text = None
    spec = str(curobo_cfg.get("joint_limits_file", ""))
    if spec:
        lp = _resolve(spec, root)
        limits_text = lp.read_text(encoding="utf-8") if lp.is_file() else None
    depth_layer = None
    try:
        tensor_args = None
        if bool(planner.get("depth_obstacles", False)):
            from curobo.types.base import TensorDeviceType  # type: ignore

            from cell_planning_curobo.depth_obstacles import DepthObstacleLayer

            tensor_args = TensorDeviceType()
            depth_layer = DepthObstacleLayer(node, dict(curobo_cfg.get("depth", {}) or {}), tensor_args, group)
            node.get_logger().info("depth obstacle layer on (planner.depth_obstacles)")
        backend = CuRoboBackend(
            node,
            defaults=curobo_cfg,
            repo_root=root,
            joint_limits_text=limits_text,
            planning_frame=str(curobo_cfg["base_link"]),
            callback_group=group,
            joint_state_topic=joint_state_topic,
            depth_layer=depth_layer,
        )
        if depth_layer is not None:
            depth_layer.attach(backend)
            node.get_logger().info(f"depth obstacles from {depth_cfg.get('depth_topic')}: voxels "
                                   f"{depth_layer.voxel_size * 100:.0f} cm over {depth_layer.grid.lo.tolist()}.."
                                   f"{depth_layer.grid.hi.tolist()} ({depth_layer.planning_frame})")
    except RuntimeError as exc:
        print(f"cell_planning_curobo: {exc}", file=sys.stderr)
        node.destroy_node()
        rclpy.shutdown()
        return 2
    namespace = str(planner.get("service_namespace") or platform.service("planning_namespace"))
    # What cuRobo sees, for RViz (rviz/curobo.rviz): planner.curobo.viz.enabled (default on).
    viz_cfg = dict(curobo_cfg.get("viz", {}) or {})
    if viz_cfg.get("enabled", True):
        try:
            from cell_planning_curobo.viz import CuRoboViz

            CuRoboViz(node, backend, namespace, viz_cfg).attach()
        except Exception as exc:  # noqa: BLE001 - the picture is optional, planning is not
            node.get_logger().warning(f"cuRobo visualization off: {exc}")
    server = PlanningServiceServer(node, backend, namespace=namespace, callback_group=group)
    # GPU work outside the planning calls (the depth layer's self-filter, the sphere display)
    # only runs when this lock is free: cuRobo records CUDA graphs on its first plan of each
    # kind, and a kernel from another thread during the recording failed the plan
    # (cudaErrorStreamCaptureInvalidated, 2026-12-02).
    backend.gpu_lock = server.lock
    from cell_planning_service.world_tracker import start_tracking

    start_tracking(node, backend, server, planner, platform, group)

    # The bringup's own objects (workspace_floor) into cuRobo's world as soon as MoveIt has them:
    # otherwise only reset_world brings them in, and a restarted bringup plans without the table.
    def _mirror_baseline() -> None:
        try:
            missing = backend.mirror_baseline()
        except Exception as exc:  # noqa: BLE001 - move_group not up yet: next tick
            node.get_logger().info(f"cuRobo world baseline not mirrored yet: {exc}", throttle_duration_sec=30.0)
            return
        if missing:
            node.get_logger().info(f"cuRobo world baseline: waiting for {missing} in MoveIt's scene",
                                   throttle_duration_sec=30.0)
            return
        node.get_logger().info(f"cuRobo world baseline mirrored: {sorted(backend.world.ids())}")
        mirror_timer.cancel()

    mirror_timer = node.create_timer(5.0, _mirror_baseline, callback_group=group)
    node.get_logger().info(f"planning service up: backend=curobo namespace={namespace} config={path}")
    executor = MultiThreadedExecutor(num_threads=8)  # headroom: calls queue on the server lock while one waits on a nested service
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
