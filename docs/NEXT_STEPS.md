# Next steps

Updated 2026-12-04. Where the project stands and what comes next; kept current as we go.
How it fits together: `docs/ARCHITECTURE.md`. How we got here (every live check, every fix):
`docs/PROGRESS.md`. The executor-baseline plan and decisions: `docs/EXECUTOR_BASELINE.md`.
The long-form notes of every live check up to 2026-12-02 (costs, per-run findings) were pruned
from here: `git show 0d920c7:docs/NEXT_STEPS.md`.

## Where we are

The sim side is built and checked live. What is left there is one full consult session.
After that comes the hardware backend.

- **The cell** (Isaac Sim 5.1, UR5e + RG2, fmb1 stage) runs unattended. Episode resets hold the
  arm at home and reset the planning world. Stage reloads and Isaac restarts are handled by
  `runner/supervisor/bringup_supervisor.py`, which restarts the bringup. All three restart
  paths have been tested live.
- **Planning**: cuRobo is the default (`planner.backend: curobo`) and MoveIt is the fallback.
  Both plan against a **live world** (see below). Plan-given template on cuRobo with the live
  world: **4/4 on seeds 0, 1 and 2**, placed within 0.3-1.4 mm and 0.43 deg
  (`final3-curobo-s{0,1,2}`, 2026-12-02), and again 4/4 x3 after the floor fix below
  (`floor-curobo-s{0,1,2}`: 0.29-1.87 mm, <= 0.68 deg, no planner warnings). MoveIt's last
  results: 4/4 on seed 0, 3/4 on seed 1.
- **The WatchDog agent** watches each episode plan-blind and may halt the arm. Contacts between
  the robot and anything else are now `robot_contact` events, and its `physical_event` monitor
  can fire on them, with a halt through the usual halt path.
- **The executor baseline (EB1-EB8)** is built. Checks so far: the container and the platform
  (A-D); the consult condition with both agents connected (G, G2: 20 min, the lab WatchDog
  agent armed and re-armed its monitors, no consultation yet, no evaluation reached).
- **Committed** through 0d920c7 (the live world, robot contacts, the reset fixes). Not yet:
  the static-world fixes and check of 2026-12-02 evening, the executor agent's robot doc, these
  docs.

### The live planning world

Same code on sim and hardware; `config/cell.yaml planner.world_tracking` and
`planner.curobo.depth`.

- **Contents**:
  - the floor: `workspace_floor`, top 3 mm under the table top;
  - the fixed cell structure: `static_objects`, five boxes for the robot mount, the linear
    rail, the cable-chain bracket, the rail's end piece and a plate;
  - base1 and the four parts at their current poses: ground truth in sim, pose estimates on
    hardware. They are re-synced within 0.2 s of a move of more than 1 mm or 0.5 deg, and
    whenever missing;
  - on cuRobo, unknown objects from camera2's depth, as boxes `depth_<n>`. The robot (held
    part included), known objects and the robot's base are filtered out, and a voxel must be
    seen over about 3 frames before it counts.
- **Plan requests** name what they may touch in `allowed_collision_objects`. A held part is
  attached to the gripper (`attach_object`). If a planner does not attach it, the world
  tracker does on `part_lifted` and detaches on `part_released`.
- **Matches the stage**, checked by `tools/check_static_world.py` (2026-12-02):
  - every collision-mesh voxel of the Vention structure above the table is inside a box, and
    every box face touches the mesh;
  - the boxes cuRobo holds are within 0.0 mm of the config;
  - the floor is 2.9 mm under the table top;
  - two exceptions, both accepted: under two overhanging plates the boxes reach down to the
    table (30 mm the arm cannot get into), and the mount's top plate and bolt heads under the
    robot's base (z 0.083-0.090) are left out.

  Fixed on the way:
  - `cable_chain` ran 0.5 m past any geometry;
  - `linear_rail` overhung by 12 and 32 mm;
  - the floor sat 55 mm under the table, a default kept from an older cell whose table was
    at world z 0.

  Rerun the check after any stage or `static_objects` change; it needs Isaac and the bringup
  up.
- **If the arm hits something anyway**, Isaac's contact reports on the arm and RG2 bodies
  arrive on `/cell/robot_contacts` and become `robot_contact` events. So far every one has been
  the RG2 inner knuckles brushing the part being grasped, at zero impulse. A halting monitor on
  `robot_contact` must therefore allow the part in hand.
- **Seeing it**: with `planner.backend: curobo`, RViz opens `curobo.rviz`, which shows cuRobo's
  spheres at the live joints, its world (orange), depth obstacles (red) and the last plan.

## Next

1. **One full consult session (sim).** The executor agent writes a planner while the lab
   WatchDog agent watches and consults, and the session should reach at least one evaluation.
   `WALL_S=7200 runner/run_baseline.sh consult` (2 h; the study's sessions are 8 h); a plumbing
   check of the consult wiring, not a study run. Then look
   at:
   - `records/authoring/<session>/` (`events_executor.jsonl`: evaluations, consultations
     requested and delivered);
   - `watchdog_lab/` (the WatchDog agent's monitors, wakes and `lag`);
   - `tools/study_metrics.py` on the session, and `tools/run_panel.py` on a submitted planner.

   The executor agent's robot doc (`executor/prompts/baseline/docs/robot.md` §3) now
   describes the live world, `allowed_collision_objects` and `attach_object`: without them its
   planner's first grasp plan would fail on the part itself. The container mounts the host's
   rebuilt `cell_planner_msgs`; no image rebuild is needed.
   Compared with the paper's setup on 2026-12-04 (`docs/EXECUTOR_BASELINE.md` §2, decisions
   13-18): the executor agent now runs `claude-opus-5-5`, the paper's model, and its robot doc
   no longer claims seat frames on the pose channel (they are off outside plan-given runs).
   Still to decide: the referee's checks (rest, release, self-collision) and the scaffold.
   Still to build: parts starting in any orientation, with the FMB fixtures for reorienting.
2. **Hardware backend** (below, and the hardware column of `docs/ARCHITECTURE.md` §9).

Not blocking the session, checked when convenient:
- the depth layer with a real unknown object in the arm's path (an intruder box);
- an evaluation episode whose WatchDog agent arms a halting `physical_event` monitor on
  `robot_contact`;
- cuRobo trajectory timing: its trajectories are slower than MoveIt's at the same scaling.

For the study, still to build: WatchDog session rotation for 8 h sessions, and an egress
allowlist for the container (it reaches the internet through Docker's NAT).

## Run on the cell

From the repo root, with Isaac playing, the command server started
(`isaac/cell_command_server/start_in_script_editor.py`) and `ROS_DOMAIN_ID=42`.

```bash
# the bringup, under its supervisor (restarts it after a stage reload, an Isaac restart, a dead planner)
python3 runner/supervisor/bringup_supervisor.py
# after starting Isaac: reload the stage once (the robot's visuals are made non-instanced then;
# health shows robot_visuals_uninstanced: 14), then press play. A reload restarts sim time at 0
# and the supervisor restarts the bringup by itself; episode resets keep sim time.
printf '{"command":"reload_stage"}\n' | nc -N 127.0.0.1 9010
printf '{"command":"timeline","params":{"action":"play"}}\n' | nc -N 127.0.0.1 9010
printf '{"command":"health"}\n' | nc -N 127.0.0.1 9010
# planning world against the stage (about 1 min)
python3 tools/check_static_world.py
# one plan-given episode (no agent); add --watchdog plan_blind for a WatchDog agent
runner/episode_runner/run.sh --planner executor/planner_templates/plan_given --episode-id <id> [--seed N]
# plan-free skeleton (expect: safe pose, then stopped, outcome failure)
runner/episode_runner/run.sh --planner executor/planner_templates/plan_free \
  --task config/tasks/fmb_assembly_2.plan_free.yaml --episode-id <id>
# an executor-baseline session (baseline | consult); WALL_S and MODEL override config/cell.yaml
WALL_S=7200 runner/run_baseline.sh consult
```

- `planner.backend` changes take effect at the next supervisor start (or bringup restart).
- Restart the bringup after `config/placements/` or `planner.world_tracking` changes; the
  runner and the WatchDog read the placements per episode.
- Installed ROS packages are copies: `colcon build --packages-select <pkg>` after an edit.
- Never save the stage from Isaac after Play: each save writes that session's render products
  into the file (`tools/clean_stage_render.py --check-only` tells). The stage and placements
  are rebuilt by `tools/build_fmb1_stage.py` (`--cell-physics`, `--placements`,
  `--check-only`).

## Open items

Decisions waiting on Mohammad: none.

Loose ends:
- `line_green` `grasp_width_m: 0.03` against a 25.8 mm plateau: kept (0.026 would squeeze
  about 4 mm harder).
- camera1's mount is a sim choice and its FOV and resolution come from memory: replace them
  with the hand-eye calibration when it exists (`config/cameras/`).
- `run_python` runs inside Kit on the host. The kit gateway's denylist and the call log are
  the controls (`docs/EXECUTOR_BASELINE.md` §5).

## Hardware (`TODO(mohammad)`)

Answered 2026-11-10:
- robot: UR7e;
- gripper: RG6 via the URCap and URScript, no ROS 2 readings yet;
- cameras: two Orbbec Gemini 335Lg;
- the WatchDog and the camera2 pipeline run in the Humble container on the workstation, the
  rest on the accelerator;
- planner: the UR AI Accelerator SDK's first, cuRobo second, MoveIt as backup;
- effort limits per platform.

Still open:
- camera1 hand-eye calibration (on the accelerator) and its frame;
- UR driver branch and trajectory controller name (`config/platforms/hardware.yaml`);
- RG6 readings over ROS (width, force, grip detected) once a path exists;
- accelerator Python version and the SDK planner package;
- `ROS_DOMAIN_ID` and RMW for `docker/humble/compose.yaml`;
- hardware effort limits (`limits.hardware` in the registry);
- FoundationPose adapters to `vision_msgs/Detection3DArray` on both cameras (they feed the
  live world's part poses too);
- the hardware planning world:
  - the table height and the cell's fixed structure, in the hardware platform's world frame
    (`workspace_floor` is a sim launch default today);
  - `static_objects` measured on the real cell;
  - the RG6 collision spheres and a UR7e XRDF for cuRobo;
- `robot_contact` on hardware: from the UR flange wrench and protective stops (not built);
  `hardware.yaml` has no `robot_contacts` topic yet;
- the M7 hardware side (runner placement, a hardware episode).
