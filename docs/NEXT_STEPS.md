# Next steps

Updated 2026-12-02. Current state and what to do next; kept current as we go.
How it fits together: `docs/ARCHITECTURE.md`. How we got here: `docs/PROGRESS.md`.
The executor-baseline plan and decisions: `docs/EXECUTOR_BASELINE.md`.

## Where we are

- `records/` and `executor/workspace/` were cleared 2026-11-30 evening; earlier results
  are in `docs/PROGRESS.md` only.
- Sim cell, fmb1 stage: the plan-given template places 4/4 (`fmb1-given-s1`,
  seeds 0 and 2). The nominal layout has no jitter, so seeds do not vary the start yet.
- Built 2026-11-25: EB2 (task records, checker modulo symmetry and the interchangeable
  U pair), EB3 (lab verbs in Kit and on the host, lab events), EB4 (authoring container
  and session launcher), EB5 (baseline prompt layers and docs), EB6 (platform MCP:
  delivery check, budgeted evaluation, submission).
- Live check: **A, B, C passed** (2026-11-25 and 11-30). Fixed on the way: `verify_assembly`
  under Kit's Python 3.11 (module registration), 3 saved render products cleaned from the
  stage, platform episode ids named after the session (were `app-...`), `robot_health`
  waits for the first joint state, the worker starts TF at creation and `tcp_pose` waits
  for the frames, the platform server exits without the C++ abort. **D passed** (11-30:
  image built, mounts, read-only evaluations, RG2 table, scaffold run, ROS data at the
  cell's 40 Hz) after three launcher fixes: ROS sourcing under `set -u`, ROS logs on tmpfs
  (read-only root), and Fast DDS over UDP only in the container (`FASTDDS_BUILTIN_TRANSPORTS=UDPv4`:
  the container's `/dev/shm` is not the host's). D3 (a short real agent session, costs
  tokens) is optional and not run yet.
- EB7 and EB8 built offline 2026-11-30; EB7's live check below. Not committed since a5d3f41:
  everything of 11-30. Rebuilt here: `cell_planner_msgs`, `robot_backend`.
- Rebuilt here (`colcon build --packages-select ...`): `cell_platform_interfaces`,
  `robot_backend`, `cell_backend_sim`, `sim_moveit_bringup`.

## Live check: EB7, the consult condition (2026-11-30)

Done: **D2** (the container's own network), **F** (gateway and platform without an agent),
**G** first run (both agents connected; the executor agent read `/data`, probed the stage
with `run_python`, used `lab__reset_scene/resolve/checkpoint/set/verify_assembly/restore`,
began writing its planner; stopped by hand at 13 min). Fixed after G (offline, tested):
- Ctrl-C hung (the container sat in `timeout`'s own process group, out of Ctrl-C's reach)
  and interrupted the lab WatchDog agent instead. Now: Ctrl-C stops the session in order
  (container, call-log follower, lab WatchDog agent on `authoring_session_end`, platform),
  printing each step; `exit.json` says `interrupted`.
- The executor agent's records now read like the WatchDog's: `mcp_calls_executor.jsonl`
  (every tool call, one line, written live) and `events_executor.jsonl` (evaluations,
  episodes, lab actions, refusals, consultations, submission). Gone: `kit_calls.jsonl`,
  `consultations.jsonl`, `evals.jsonl`.
- The lab WatchDog agent armed no monitors (its task never asked): it now arms them,
  never halting (`halt_on_fire` refused, mode forced to `record_only`), re-arms after a fire
  or a scene reset, and each wake reports its `lag` (event age, queued, dropped).
- Rebuilt here: `robot_backend`. Nothing else to restart; no image rebuild.

**G2** — **ran 2026-11-30** (`fmb_assembly_2-consult-20261201T002636Z`, 20 min, ended on
`WALL_S`): the call and event logs were written live; the lab WatchDog agent armed 9
non-halting monitors (clamp effort, free-part slip, base1 still) and 2 wake conditions before
its first wait, re-armed them after each `reset_scene`, and every event wake carried `lag`
(one `motion_started` 22 s old, nothing dropped); no consultations. The executor agent
($3.98, 92 turns, 90 calls) was hand-testing a u_brown pick when time ran out; the lab
WatchDog agent cost $0.74. **H**: `metrics.json` written (unproven: no evaluation reached).
Found and fixed: the launcher's cleanup died on the wall-time path (`set -e` was back on and
`wait` on the finished container failed), leaving the platform server and the lab WatchDog
agent running (ended by hand; the lab WatchDog agent stopped on `authoring_session_end` in
4 s). Also: the platform server now writes `session_ended` (uvicorn re-raised SIGTERM past it),
and `study_summary.py` counts a session that never called the platform as unproven.

## Changed 2026-11-30 (evening), offline; restarts needed before the next live run

- **Acceptance bands**: 2 mm and 5 deg for all four parts (registry -> `watchdog_parts.yaml`,
  `task.yaml`); effort limits unchanged. Not 1 mm: the slots give +-1.4 mm of play and a part
  set exactly on its seat settles 1.7 mm off.
- **Seat frames on camera1 only for plan-given runs** (Mohammad: they stay in the stage for
  the plan-given option). The command server's `placement_frames(publish)` takes them off
  Isaac's TF (first in the session layer; replaced the same night by their own TF node, below); the runner sets them
  per episode (on for a task with steps, off otherwise, and the leak check now covers executor
  baseline tasks too); `run_baseline.sh` switches them off at session start; the ground-truth
  publisher drops a frame whose TF is older than 1 s sim.
- **Table physics material** 0.8/0.6 on the tabletop collider (`build_fmb1_stage.py
  --cell-physics`, stage file changed on disk; checks pass).
- **Swapped U parts** get `part_approaching/engaged_feature` against the twin's seat
  (`cell_physical_events`, from `acceptance.interchangeable`).
- **`plan_home`** retries three times like `plan_to_pose` (the 1-in-3 MoveIt failure).
- **Plan-free sessions** each get a settings file denying the other sessions' folders.
- **cuRobo**: RG2 collision spheres fitted (`tools/fit_rg2_spheres.py`, 122 spheres, full
  surface coverage); the environment is not installed yet (no CUDA toolkit; disk 98% full).

**Live, 2026-11-30 night** (MoveIt, plan-given, 2 mm / 5 deg, no U offsets, jitter +-10 mm / +-10 deg):
- First run 3/4 with every part exactly 1.71 mm below its seat: base1 floated 1.71 mm above the
  table. The layout (captured while base1 was dynamic and had settled) has it on the table; the
  stage kept the pre-settling height, and since base1 became kinematic nothing lowered it, so the
  USD pose (seats, checker) floated while the parts rested through their slots on the table.
  Fixed in the stage (`build_fmb1_stage.py --cell-physics` authors base1 at its layout pose);
  3 saved render products cleaned out of the stage on the way (they were already in a5d3f41).
- After the fix: **seed 0 4/4** (0.10-1.39 mm), **seed 1 4/4** (0.05-0.93 mm), **seed 2 3/4**:
  `inverted_u_yellow` 25.8 mm above its seat, x/y within 1.1 mm, tilted 5.7 deg (stopped on top,
  most likely at the slot entry; `line_green` before it landed 1.21 mm off on this seed).
- Plan-free leak check **failed**: editing the TF publisher's targets at runtime never takes a
  frame off /tf (the ROS2PublishTransformTree node reads its targets once). Fixed: the seat
  frames now have their own node, `/Graph/Objects_TF/PublisherTF_seats` (stage), which
  `placement_frames` switches with `set_disabled` (runtime only, tested live on a scratch node:
  94 messages / 3 s -> 0 -> 110). Needs the command server re-run, a reload and a bringup restart.
- A stage reload restarts sim time at 0: the bringup must be restarted after it (the gripper
  stopped answering after one); episode resets need nothing.
- cuRobo environment built (`~/.venvs/curobo`: torch 2.9.1+cu128, cuRobo v0.7.8, warp-lang 1.11.1;
  `planner.curobo.python` set). Offline (`cell_planning_curobo/tools/offline_check.py`) it plans
  home -> pre-grasp -> home around an obstacle after four fixes in `robot_config.py`: the
  converter's call (v0.7.8 takes a ContentPath), the XRDF's missing `tool_frames` and string
  joint default, the robot's fixed base_link out of collision (its spheres reach into the
  table), and cuRobo's stock UR5e self-collision ignores (the XRDF ignored only adjacent links).

**Live, after the restarts (2026-11-30, late)**:
- Plan-free leak check **passes**: the runner switches the seat frames off and waits for them to
  leave camera1 (cleared after 3.8 s; it waits up to 10 s, `LEAK_WAIT_S`); the skeleton stops.
- Plan-given seed 0 again (MoveIt): 2/4. `line_green` met something 26 mm above its seat on the
  way in and slid 25.5 mm up between the fingers (fingertips reached the same depth as in the
  4/4 run), was released there and landed 9.9 mm off; `inverted_u_yellow` then sat on it. The
  template's insert has no in-hand slip check. MoveIt plan-given so far: 4/4, 4/4, 3/4, 2/4.
- cuRobo **plans live**, run beside MoveIt under its own namespace (no execution): pose, joint
  and straight-line goals in 0.25-1.0 s, ending within 0.7 deg per joint of MoveIt's plan. Four
  more fixes on the way: the node never re-exec'd into `~/.venvs/curobo` (a venv's python is a
  symlink to the system one; it now compares `sys.prefix`), a collision cache for the initially
  empty world, request defaults in `planner.curobo`, and TF (targets arrive in `world`, cuRobo
  plans in `base_link`, 0.227/-0.647/0.086 m away; scene objects too). Its trajectories are
  slower than MoveIt's at the same scaling (2.1 s vs 0.8 s for a 5 cm move): tuning later.
- `config/cell.yaml` now has `planner.backend: curobo`.

**24/7 resets (2026-11-30, late)**: the planners reset themselves with the scene.
- Episode and lab resets keep sim time: the runner's new `planner_reset` stage (after the scene
  reset is verified) calls `<planning ns>/reset_world` (both backends: nothing attached, no
  collision object but `planner.keep_world_objects`, the bringup's `workspace_floor`; cuRobo
  then rebuilds its world from that, which also gives it the floor it never mirrored before)
  and probes one real plan home, retrying up to 90 s; an episode never starts on a stale or
  absent planning service. `run_baseline.sh` does the same at session start.
- Stage reloads and Isaac restarts set sim time back to 0: the bringup runs under
  `runner/supervisor/bringup_supervisor.py`, which restarts it when sim time jumps back (once the
  new clock advances), when the launch exits, or when the planning service has been gone for
  60 s; events in `records/supervisor/bringup.jsonl`. Tested offline (fake clock on domain 77):
  jump -> restart, exit -> restart, Ctrl-C -> stops the bringup and itself.
- In-hand slip during an insert is the WatchDog's to catch (Mohammad): no template change.

**Live, 2026-12-02: planners on cuRobo and MoveIt, resets, supervisor.**
- cuRobo plan-given: **seed 0 4/4** (0.3-1.4 mm), **seed 1 4/4** (0.3-1.3 mm), **seed 2 4/4**
  (0.3-1.6 mm; MoveIt placed 3/4 on this seed). MoveIt after the changes: seed 0 4/4.
- Reset of the planning world: a junk box left in cuRobo's world was cleared by the next
  episode's `reset_world` (`curobo_cleared` 2, world back to `workspace_floor`); one left in
  MoveIt's scene was removed (`removed: [junk_box_reset_test]`).
- The supervisor, all three paths live: stage reload -> restart 9-11 s later (sim time
  575 -> 0 s); planning node dead -> restart after 60 s; launch stopped -> restart after 5 s.
  The planning service is back about 20-25 s after a restart. A reload leaves Isaac paused:
  press play (`{"command":"timeline","params":{"action":"play"}}`) or the supervisor waits.
- Fixed on the way:
  - DDS discovery in a fresh process can take more than 2 s in this graph (about 30 nodes):
    the arm and gripper clients now wait up to 15 s to find their action servers and services
    (`discovery_wait_s`; at once when found), and the runner re-checks health until healthy
    within its 20 s (it judged `/joint_states` the moment `/clock` arrived). Both had failed
    episodes before the first motion.
  - cuRobo's world was empty after a bringup restart until the first `reset_world` (plans
    ignored the table): the node now mirrors `keep_world_objects` from MoveIt's scene at start.
  - The supervisor logged the backend it started with; it now re-reads `cell.yaml` each start
    (takes effect at the next supervisor start).
- **RViz per backend**: `planner.backend: curobo` opens `cell_planning_curobo/rviz/curobo.rviz`
  (cuRobo's collision spheres at the live joints, its collision world, the last plan's goal,
  TCP path and status line, the planned trajectory animated; MoveIt's scene as an unticked
  comparison; no MotionPlanning panel, which plans with OMPL through move_group). `moveit` keeps
  MoveIt's. Topics `/cell/planning/curobo/{world, robot_spheres, plan, display_trajectory}`
  (`cell_planning_curobo/viz.py`, `planner.curobo.viz.enabled`, default on). A first version
  aborted the planning node: integer marker colors pass Python but fail rosidl's C conversion.

**Live, 2026-12-02 (later)**: MoveIt seed 0 4/4 with a junk box removed by its reset; stage
reload on MoveIt -> supervisor restart in 11 s; seed 1 after it: OMPL failed u_brown's pick
(0/4), the rerun on the same bringup planned all 12 steps and placed 3/4 (`inverted_u_yellow`
25.9 mm high, 5.7 deg: the same failure as MoveIt's seed 2; never on cuRobo).
**cuRobo is the default backend** (Mohammad).

## The live world (built 2026-12-02; Mohammad chose layer 1 + the WatchDog for hits)

Mohammad: a planning world that stays current (known objects at their real poses, unknown ones
from depth, sim and hardware the same code); if the arm hits something during motion the
WatchDog catches it as an event, through the existing halt path. Plans name what they may
touch (`allowed_collision_objects`); the executor agent's study sessions plan against this
world too (both conditions).
- Messages: `allowed_collision_objects` on PlanToPose/PlanToJoints/PlanCartesian/
  CheckTrajectory; `AttachObject.srv` (`<ns>/attach_object`, attach or detach).
- Both backends: allowed objects are off for that request only (cuRobo: `enable_obstacle` on
  one shared collision checker for MotionGen, IK and RobotWorld; MoveIt: taken out of the scene
  and put back); attach/detach (cuRobo: the held part as 48 spheres on an `attached_object`
  link, copied to every kinematics model; MoveIt: AttachedCollisionObject with the RG2 touch
  links). Every backend call runs under one service lock; 8 executor threads.
- `cell_planning_service/world_tracker.py` in both nodes: every 0.2 s, base1 and the parts
  resynced when missing or moved > 1 mm / 0.5 deg (`/get_object_poses`: Isaac ground truth in
  sim, pose estimates on hardware); held parts left alone; attach on `part_lifted`, detach on
  `part_released` when a planner did not; `static_objects` (the robot's mount, the linear rail,
  the cable chain, two end pieces: boxes read from the stage) kept present like the floor.
- cuRobo depth layer rewritten (`depth_obstacles.py`, on: `planner.depth_obstacles`): frame
  placed with TF at its own stamp, the robot's spheres at that time (held part included) and
  known objects cut out, the robot's base excluded, a hit/miss voxel score (seen ~3 frames
  before it counts, gone ~10 frames after), clusters as cuboids `depth_<n>`; red in RViz.
  Straight lines with `avoid_collisions` false switch every world obstacle off in the IK chain
  too (a held part inserted beside a seated one made the IK jump).
- The plan-given template attaches after the grasp, detaches after the release, names its
  allowed objects; free moves are checked against the world, straight segments stay unchecked.
- `robot_contact` / `robot_contact_ended` physical events: Isaac contact reports on the arm and
  RG2 bodies (not the pads, not the base) against anything outside the robot, relayed on
  `/cell/robot_contacts`; the WatchDog's new `physical_event` monitor fires on any kinds, with
  halt_on_fire through the existing halt path. Hardware: from the UR flange wrench and
  protective stops, not built.
- Found on the way: (1) **the scene reset never held the arm at home**: Isaac's joint-command
  subscriber keeps the last `/joint_command` and the controller re-applies it, so the arm drove
  back to where the last trajectory ended (one MoveIt plan had wound wrist_1 to 4.19 rad, from
  which cuRobo cannot plan home); the reset now writes home into that subscriber, and
  `verify_reset` checks the arm (0.02 rad). (2) **Kit re-used stale `.pyc` on reload**: server
  edits since 11-30 19:01 had not been running; `start_in_script_editor.py` now deletes the
  Kit-version bytecode of `isaac/` before reloading. (3) **Isaac drew the robot's instanced
  link visuals at the world origin** (the upper arm and forearm lay on the table while the
  wrist floated, in the viewport and in camera2's RGB and depth, so the WatchDog's camera saw
  it too; physics, USD and Fabric transforms were right): the command server makes the robot's
  `visuals` non-instanced in the session layer, only with the timeline stopped: in
  `reload_stage` before Play, and at server start when stopped (done while playing, PhysX
  re-parsed the robot and homing failed with "physics tensor entity is not valid" until a
  stop/play). Runtime only; `health` reports `robot_visuals_uninstanced` (14). After an Isaac
  start, run `reload_stage` once (or start the server before pressing Play). (4) The contact relay never re-enabled contact
  reports after a command-server restart (`contacts_poll` answers ok with enabled false): it
  does now. (5) cuRobo locked the RG2 half closed (the converter's 0): it is locked fully open
  now (`RG2_LOCKED_OPEN`), so the model matches the gripper in transit (the depth self-filter
  had missed the real open finger). With these the depth layer reports 0 obstacles in the
  static scene. (6) The depth layer's GPU self-filter ran beside planning and broke a cuRobo
  CUDA-graph recording (first straight-line plan after a restart: cudaErrorStreamCaptureInvalidated);
  side GPU work (depth, sphere display) now only runs when the planning-service lock is free.
- robot_contact live: 15 events over seeds 0-2, all the RG2 inner knuckles brushing the part
  being grasped at ~0 impulse (expected contact, not a hit); a halting WatchDog monitor on
  robot_contact has to allow the part in hand.
- **Final live test (2026-12-02, after Mohammad's full restart)**: reset holds the arm at home
  (verify 1e-6 rad), camera2 shows the whole robot, the depth layer reports 0 obstacles in the
  static scene, world = floor + 5 static boxes + base1 + 4 parts; **plan-given seeds 0, 1, 2 on
  cuRobo with the live world (tracking, attach/detach, depth): 4/4, 4/4, 4/4** (0.3-1.4 mm,
  <= 0.43 deg); 22 robot_contact events, all RG2 inner knuckles on the part being grasped at 0
  impulse. Records `final3-curobo-s{0,1,2}`.

## Next on the sim side

1. Depth layer with a real unknown object (an intruder box in the arm's path) and a WatchDog
   episode with a physical_event monitor on robot_contact (allowing the part in hand).
2. A consult session that reaches an evaluation (`WALL_S=7200`), then H with the panel.
3. The study: 8 h sessions per condition. Not built: WatchDog session rotation, egress allowlist.
4. cuRobo trajectory timing (slower than MoveIt's at the same scaling).

## Run on the cell

From the repo root, Isaac playing with the command server
(`isaac/cell_command_server/start_in_script_editor.py`) and `sim_moveit_bringup` up.

```bash
# the bringup: under its supervisor, which restarts it after a stage reload or an Isaac restart
python3 runner/supervisor/bringup_supervisor.py          # instead of ros2 launch sim_moveit_bringup ...
# the stage changed on disk -> reopen it (never save the open copy over it); a reload restarts
# sim time at 0, and the supervisor restarts the bringup by itself. Episode resets keep sim time.
printf '{"command":"reload_stage"}\n' | nc -N 127.0.0.1 9010
printf '{"command":"health"}\n' | nc -N 127.0.0.1 9010
# layout + verify (the runner does this too)
printf '{"command":"load_layout","params":{"assembly":"fmb_assembly_2","layout":"nominal","seed":0}}\n' | nc -N 127.0.0.1 9010
printf '{"command":"verify_reset","params":{}}\n' | nc -N 127.0.0.1 9010
# one episode with the plan-given template (no agent)
runner/episode_runner/run.sh --planner executor/planner_templates/plan_given --episode-id <id> [--seed N]
# plan-free skeleton (expect: safe pose, then stopped, outcome failure)
runner/episode_runner/run.sh --planner executor/planner_templates/plan_free \
  --task config/tasks/fmb_assembly_2.plan_free.yaml --episode-id <id>
# an authoring session (the agent writes the planner)
AUTHORING_FEEDBACK=checker runner/run_authoring.sh sim plan_free
# with the WatchDog: add --watchdog plan_blind to an episode
```

- Restart `cell_physical_events` after `config/placements/` changes (it reads the
  file at start); the runner and the WatchDog read it per episode.
- Do not save the stage from Isaac after Play: each save writes that session's
  render products into the file. `tools/clean_stage_render.py --check-only` tells.
- Stage and placements can be rebuilt any time:
  `build_fmb1_stage.py` (full, from cd4d6c7), `--placements`, `--cell-physics`,
  `--check-only` (Isaac's USD; see the tool's docstring).
- Next episode check for the uncommitted checker: `verdict.json` `checker.parts.*`
  now carries `symmetry` (0 = as placed) and `swapped_from` when the U pair swaps.

## Open items

Decisions waiting on Mohammad:
- (none open)

Settled 2026-11-30: bands 2 mm / 5 deg; seat frames on camera1 for plan-given runs only; jitter
+-10 mm / +-10 deg per loose part (seed 0 nominal); the U pair's -0.5 mm place offsets removed.

Loose ends:
- `line_green` `grasp_width_m: 0.03` against a 25.8 mm plateau: kept (0.026 would squeeze
  about 4 mm harder; effort stays as is).
- camera1: mount is a sim choice, FOV/resolution from memory; replace with the
  hand-eye calibration when it exists (`config/cameras/`).
- `run_python` runs inside Kit on the host: the kit gateway's denylist and the call log are
  the controls (`docs/EXECUTOR_BASELINE.md` section 5).

Closed 2026-11-30: the U pair's -0.5 mm place offsets (removed); table physics material; swapped-U feature events; `plan_home` retries;
plan-free sessions isolated; the labmate's resolver (not staged for the executor agent, and
`assembly-graph.md` states the STEP-to-object-frame rule).

## Hardware (`TODO(mohammad)`)

Answered 2026-11-10: UR7e; RG6 via URCap and URScript, no ROS 2 readings yet;
two Orbbec Gemini 335Lg cameras; WatchDog + camera2 pipeline in the Humble
container on the workstation, the rest on the accelerator; planner from the UR
AI Accelerator SDK, cuRobo, MoveIt as backup; per-platform effort limits.
Still open:
- camera1 hand-eye calibration (on the accelerator) and its frame;
- UR driver branch and trajectory controller name (`config/platforms/hardware.yaml`);
- RG6 readings over ROS (width, force, grip detected) once a path exists;
- accelerator Python version and the SDK planner package;
- `ROS_DOMAIN_ID` and RMW for `docker/humble/compose.yaml`;
- hardware effort limits (`limits.hardware` in the registry);
- FoundationPose adapters to `vision_msgs/Detection3DArray` on both cameras;
- the M7 hardware side (runner placement, hardware episode).
