#!/usr/bin/env python3
"""Offline check of the cuRobo environment and robot model: no ROS, no cell.

    ~/.venvs/curobo/bin/python ros2_ws/src/cell_planning_curobo/tools/offline_check.py

Builds the backend's robot config (config/robot/ur5e.xrdf + the URDF + the fitted RG2
spheres, cell_planning_curobo/robot_config.py), a world with the table top as a cuboid,
warms MotionGen up, and plans home -> a pre-grasp pose above the table and back. Prints
the collision links cuRobo models (the RG2 ones must be there), timings and success.
"""
from __future__ import annotations

import sys
import time
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(REPO / "ros2_ws/src/cell_planning_curobo"))

import torch  # noqa: E402
from curobo.geom.types import Cuboid, WorldConfig  # noqa: E402
from curobo.types.base import TensorDeviceType  # noqa: E402
from curobo.types.math import Pose  # noqa: E402
from curobo.types.robot import JointState  # noqa: E402
from curobo.wrap.reacher.motion_gen import MotionGen, MotionGenConfig, MotionGenPlanConfig  # noqa: E402

from cell_planning_curobo.robot_config import load_robot_config  # noqa: E402

HOME = [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0]


def main() -> int:
    t = TensorDeviceType()
    cfg = load_robot_config(REPO / "ros2_ws/src/robot_description/urdf/ur5e_ros.urdf", REPO / "config/robot/ur5e.xrdf",
                            REPO / "config/robot/rg2_collision_spheres.yaml", "base_link", "tcp")
    kin = cfg["robot_cfg"]["kinematics"] if "robot_cfg" in cfg else cfg["kinematics"]
    print("collision links:", len(kin["collision_link_names"]), [n for n in kin["collision_link_names"] if "rg2" in n])
    # An offline stand-in world (the cell's comes from the planning service's scene): the table
    # top flush with the robot base (as on the Vention table) and a box beside the path.
    world = WorldConfig(cuboid=[Cuboid(name="table", pose=[0.3, 0.0, -0.02, 1, 0, 0, 0], dims=[1.6, 1.2, 0.04]),
                                Cuboid(name="box", pose=[0.45, 0.0, 0.08, 1, 0, 0, 0], dims=[0.1, 0.1, 0.16])])
    t0 = time.time()
    mg = MotionGen(MotionGenConfig.load_from_robot_config(cfg, world, tensor_args=t, interpolation_dt=0.02))
    mg.warmup()
    print(f"MotionGen ready in {time.time() - t0:.1f} s; joints {mg.kinematics.joint_names}")
    start = JointState.from_position(t.to_device([HOME]), joint_names=mg.kinematics.joint_names)
    home_pose = mg.compute_kinematics(start).ee_pose
    print("home tcp:", [round(v, 4) for v in home_pose.position[0].tolist()], [round(v, 4) for v in home_pose.quaternion[0].tolist()])
    # A pre-grasp above the table: 0.4 m ahead, 0.15 m up, the home orientation (tool pointing down at home).
    goal = Pose(position=t.to_device([[0.40, -0.20, 0.15]]), quaternion=home_pose.quaternion.clone())
    ok_all = True
    for label, s, g in (("home -> pre-grasp", start, goal),):
        t1 = time.time()
        r = mg.plan_single(s, g, MotionGenPlanConfig(max_attempts=4, enable_graph=True))
        ok = bool(r.success.item())
        ok_all &= ok
        print(f"{label}: success={ok} status={r.status} in {time.time() - t1:.2f} s"
              + (f", {r.get_interpolated_plan().position.shape[0]} points" if ok else ""))
        if ok:
            back = JointState.from_position(r.get_interpolated_plan().position[-1:].clone(), joint_names=mg.kinematics.joint_names)
            t2 = time.time()
            r2 = mg.plan_single_js(back, start, MotionGenPlanConfig(max_attempts=4))
            print(f"pre-grasp -> home (joint goal): success={bool(r2.success.item())} status={r2.status} in {time.time() - t2:.2f} s")
            ok_all &= bool(r2.success.item())
    print("GPU:", torch.cuda.get_device_name(0))
    return 0 if ok_all else 1


if __name__ == "__main__":
    sys.exit(main())
