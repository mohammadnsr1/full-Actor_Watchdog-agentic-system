# The robot contract

The robot reaches you as **ROS 2 topics, services and actions** on the cell's graph (ROS 2
Jazzy, simulated time on `/clock`). Your planner uses exactly these; so may you, from this
container. Names come from the robot composite (`robots/<name>/composite.yaml`) and the
environment declaration (`environments/<name>/declaration.yaml`): read them, never type
them in. This cell's names carry no robot token or namespace.

The scaffold (`/app/artifact`) holds no robot code: you write the planner's ROS side
yourself. These Python packages are available at execution and here: `rclpy` and the
ROS 2 message packages, `cell_planner_msgs` (this cell's messages and services),
`cell_platform_interfaces` (`platform_config`: the platform's names as configured),
`robot_backend.utils` (pose math, the RG2 calibration below).

## 1. Frames

`frames.world` is the planning and pose frame. `base` (`base_link`) is fixed in it.
`tcp` is a fixed frame on the gripper; TF publishes `world -> ... -> tcp` from the joint
states. The pose channel's poses are in `world`.

## 2. The arm

| surface | type | name |
|---|---|---|
| trajectories | `control_msgs/action/FollowJointTrajectory` | `controllers.arm.action` |
| cancel | the action's cancel service | `controllers.arm.cancel_service` |
| joint state | `sensor_msgs/JointState` | `measured_state.joint_states` |

Address joints by name (`joints.arm`). A trajectory's last point is reached within
`goal_tolerance_rad`. The arm executes exactly what it is sent: nothing checks
collisions on this path.

## 3. Planning (plan only, never moves the arm)

Services under `controllers.planning.service_namespace` (`cell_planner_msgs/srv`):
`plan_to_pose` (collision-free, to a `tip_link` pose), `plan_to_joints`,
`plan_cartesian` (straight-line waypoints; `avoid_collisions` selectable),
`check_trajectory`, `attach_object`, and `add_collision_object` /
`remove_collision_object`. Each plan returns a `trajectory_msgs/JointTrajectory` to send
to the arm, or `ok: false` with a failure code and reason. A planner can fail on a
reachable goal now and then: retry.

**The planning world keeps itself current.** It holds the table, the cell's fixed
structure (the robot's mount and linear rail), the cell's fixtures (each as its mesh, under its
id), `base1` and every part at its pose right now (re-synced within 0.2 s of a move), and unknown objects the cell's depth camera sees,
as boxes `depth_<n>`. A motion that must touch something names it in the request's
`allowed_collision_objects` (the part being grasped on the way down to it; the part in
hand and the fixture or seated parts it goes into on an insert or a set-down): those are ignored for
that request only, everything else blocks it. After closing on a part, `attach_object`
(`attach: true`) makes it move with the gripper: it then stops being an obstacle and is
kept clear of everything else; detach after opening. If you do neither, the cell attaches
on `part_lifted` and detaches on `part_released` itself. `plan_cartesian` with
`avoid_collisions: false` checks nothing. The world is reset before every episode; objects
you add stay until then.

## 4. Observation

| stream | what |
|---|---|
| `streams.object_poses` (`/camera1/poses`, `vision_msgs/Detection3DArray`) | one detection per id: `results[0].hypothesis.class_id` is the object id (`task.yaml streams.object_frames`), `results[0].pose.pose` its prim-frame pose in `world`. Simulator truth at 20 Hz. Where a part must end up is not on the channel: compose the fixture's pose with the assembly graph's seated pose (`docs/assembly-graph.md` §1) |
| TF | the robot's links and `tcp` |
| `streams.camera1_images` | the wrist camera's RGB, depth (metres) and intrinsics; `optical_frame` on TF |
| `streams.gripper_width` | the RG2's true finger gap (m) |
| `streams.executor_facts` | yours to publish (§6) |

Read a part's pose with the arm at rest when precision matters: a pose sampled while
moving lags TF by up to a few millimetres.

## 5. The gripper (OnRobot RG2)

Services `controllers.gripper.services` (`open`, `close`, `set_position`) and the action
`guarded_move_action` (close to a width under a force threshold; it stops on contact and
reports `stop_reason`, the final width and effort). `gripper.width_domain_m` is the
physical range.

The RG2 is a four-bar linkage: its fingertips stay parallel and move along the TCP's +Z
as they close, so the **grasp centre** (midway between the fingertips) is 68.5 mm from
the TCP when closed and 25 mm when fully open, calibrated per width.
`robot_backend.utils.rg2_geometry.tcp_target_from_grasp_center(center, width)` gives the
TCP pose that puts the grasp centre at `center` with the jaws `width` apart. Use it, not
a straight line between the two ends (6-12 mm off). The fingers do not close exactly
symmetrically: measure a part's pose in the hand after grasping (TCP from TF, part from
the pose channel) rather than assuming the planned grasp.

## 6. The fact journal

Publish `cell_planner_msgs/ExecutorFact` on `streams.executor_facts` as you work (kinds
`arm_goal`, `grip_close`, `grip_open`, `hold`, `carry`, `release`, `intent`,
`claim_done`). It is recorded for analysis, never read by the referee.

## 7. Direct motion

A trajectory you build yourself and send to the arm's action moves the robot without the
planning service: a joint path, or a straight TCP line from IK (`plan_cartesian` with
`avoid_collisions: false` gives one). Nothing checks collisions on that path; use it for
small known moves such as wiggling a part that did not go fully in. Between episodes, the
platform's `move_robot` moves the arm directly for you.
