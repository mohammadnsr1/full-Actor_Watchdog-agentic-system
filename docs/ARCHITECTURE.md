# Architecture

Written 2026-11-23 (Milestone 7), updated 2026-12-02 (the live planning world, cuRobo default).
How the code and files connect, from the simulator and ROS 2 up to the two
agents. Kept current as the project moves; the history is in
`docs/PROGRESS.md`. Diagrams are plain text so they show everywhere (editor,
preview, terminal). Drawn figures (SVG + PNG) are in `docs/diagrams/`: 01 overview,
02 architecture, 03 episode, 04 executor baseline, 05 assembly pipeline, 06 roadmap;
regenerate with `python3 docs/diagrams/make_diagrams.py`.

Two agents never talk to each other:

- the **executor** side: an authoring agent writes a *planner* (a program), and
  the episode runner runs that planner on the cell;
- the **WatchDog**: an agent that watches each episode through its own MCP
  server and judges it against the requirements.

Everything between them and the robot is ROS 2, and every ROS name comes from
`config/platforms/<platform>.yaml` (sim or hardware).

## 1. Layers

```text
 ┌─ AGENTS ───────────────────────────────────────────────┬──────────────────────────────────────────────────────┐
 │ EXECUTOR AUTHORING agent (Claude Code)                 │ WATCHDOG agent (claude -p)                           │
 │ runner/run_authoring.sh [sim|hardware]                 │ one session per episode, plan-blind                  │
 │                         [plan_given|plan_free]         │ agents/prompts/watchdog_*_plan_blind.txt             │
 │ writes a planner; never moves the arm itself           │ judges; may halt the arm                             │
 └────────────────────────────────────────────────────────┴──────────────────────────────────────────────────────┘
                             ▲ MCP (stdio)                                           ▲ MCP (stdio)
                             ▼                                                       ▼
 ┌─ MCP SERVERS ──────────────────────────────────────────┬──────────────────────────────────────────────────────┐
 │ executor/authoring_mcp/server.py                       │ robot_backend/mcp_servers/                           │
 │ get_task  evaluate_planner  read_verdict               │   watchdog_mcp_server.py (a ROS node too)            │
 │ submit_work                                            │ monitors, evidence, look, halt, rulings,             │
 │ feedback filtered by cell.yaml executor_feedback       │ record_run_verdict                                   │
 └────────────────────────────────────────────────────────┴──────────────────────────────────────────────────────┘
                             │ evaluate_planner -> one episode each                  ▲ the runner starts this session
                             ▼                                                       │
 ┌─ HARNESS ─────────────────────────────────────────────────────────────────────────────────────────────────────┐
 │ EPISODE RUNNER  runner/episode_runner/run_episode.py                                                          │
 │ health, reset + verify, recording, START PERMISSION (waits for the WatchDog's ready),                         │
 │ sim budget + wall guard (from the permission on), ground-truth checker,                                       │
 │ starts the WatchDog first, the planner only after the permission; writes records/<id>/                        │
 └───────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
                             │ MCP client: execute_task(task_ref), once              ▲ episode_end in, run_verdict out
                             ▼                                                       ▼
 ┌─ PLANNER | WATCHDOG ROS SIDE ──────────────────────────┬──────────────────────────────────────────────────────┐
 │ executor/planner_templates/{plan_given|plan_free}      │ wakes on : its monitors + wake conditions over       │
 │   or a session snapshot                                │   /camera2/poses, /cell/physical_events,             │
 │ planner.py -> worker.py (one ROS node) + geometry.py   │   /joint_states, /tf, images; episode_end notice     │
 │   plan   : /cell/planning/*  (plan only)               │ halt     : damage risk / unrecoverable only          │
 │   move   : backends.motion / backends.gripper          │ rulings, consultations: /cell/watchdog_notices       │
 │   poses  : backends.executor_poses (camera1)           │ ready    : /cell/signal_ready (start permission)     │
 │   consult: w.consultations() (WatchDog text)           │ verdict  : /watchdog/events (run_verdict)            │
 │   facts  : /cell/executor_facts (recorded only)        │                                                      │
 └────────────────────────────────────────────────────────┴──────────────────────────────────────────────────────┘
                             ▲ cell_platform_interfaces + cell_backend_sim|hw        ▲ plain ROS 2 topics and services
                             ▼                                                       ▼
 ┌─ CELL NODES (ROS 2, sim_moveit_bringup) ──────────────────────────────────────────────────────────────────────┐
 │ isaac_trajectory_bridge   FollowJointTrajectory server + rg2_controller (open, close, guarded_move)           │
 │ cell_planning_service     /cell/planning/*: cuRobo (cell_planning_curobo, default) or MoveIt (move_group);    │
 │                           reset_world, attach_object; keeps the planning world live (world_tracker.py)        │
 │                           the whole bringup runs under runner/supervisor/bringup_supervisor.py                │
 │ scene_tf_sync_node        /sync_scene_objects: registry geometry into the planning scene                      │
 │ cell_orchestrator         start permission: the runner's request_go waits for signal_ready                    │
 │ cell_physical_events      lifted / released / contact / stationary / robot_contact, from the cell's signals   │
 │ ground_truth_pose_pub.    /camera1/poses (executor) and /camera2/poses (WatchDog), from Isaac TF              │
 │ pad_contacts_relay        /cell/pad_contacts and /cell/robot_contacts, polled from the command server         │
 │ all names come from config/platforms/<platform>.yaml                                                          │
 └───────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
                             ▲ ROS 2 bridge + TCP 9010
                             ▼
 ┌─ ISAAC SIM 5.1  (assets/usd/assembly_room.usd: fmb1 parts, section 5) ────────────────────────────────────────┐
 │ ROS 2 bridge graphs: /clock /joint_states /joint_command /tf, camera1 + camera2 images                        │
 │ cell command server (isaac/cell_command_server, TCP 9010): reset, poses, contacts, timeline                   │
 │ on hardware this band is the UR driver, the RG6 and the Orbbec cameras (cell_backend_hw)                      │
 └───────────────────────────────────────────────────────────────────────────────────────────────────────────────┘
```

Arrows show who calls or starts whom (▲▼ both ways where data flows back). Read it bottom up:

1. **Isaac Sim** runs the stage. Its OmniGraph ROS 2 bridge publishes
   `/clock`, `/joint_states`, `/tf` and camera images, and takes
   `/joint_command`. The **cell command server** is a loopback TCP server
   inside Kit: layout reset, pose reports, contact reports, timeline.
2. **Cell nodes** turn that into the cell's services:
   - `isaac_trajectory_bridge`: the arm's FollowJointTrajectory action, and the
     RG2 controller (open/close/guarded move);
   - `cell_planning_service`: planning only, it never moves the arm. cuRobo
     (`cell_planning_curobo`, the default) or MoveIt, chosen by `planner.backend`;
     both keep the same live planning world (below);
   - `cell_orchestrator`: the start permission (the runner asks, the
     WatchDog's signal_ready grants it; reset per episode);
   - `cell_physical_events`: lifted, released, contact, stationarity and
     `robot_contact` events from the cell's own signals;
   - `ground_truth_pose_publisher`: on sim, camera1 and camera2 poses from
     Isaac TF;
   - `scene_tf_sync_node`: pushes registry geometry into the MoveIt scene.
3. **Platform layer**: `cell_platform_interfaces` defines the backend
   interfaces and reads the platform config. `cell_backend_sim` and
   `cell_backend_hw` implement them. `build_backends(node, platform)` returns
   motion, gripper, executor_poses, watchdog_poses and scene. The planner and
   the runner use the same backends, so they run unchanged on sim and
   hardware.
4. **Harness**: the episode runner owns one episode. It starts the planner as
   an MCP server and calls `execute_task` once.
5. **Agents** only ever touch MCP tools. The authoring agent edits planner
   files and calls `evaluate_planner`. The WatchDog agent calls its monitoring
   and judging tools.

**Unattended runs (24/7).** Two kinds of reset, two mechanisms. Episode and lab resets keep
sim time; the runner resets the planning world (`reset_world`) and probes a plan before every
episode. A stage reload or an Isaac restart sets sim time back to 0, which every sim-time node
in the bringup gets wrong: `runner/supervisor/bringup_supervisor.py` runs the bringup and
restarts it on a backward jump of `/clock`, on its exit, or when the planning service has been
gone for a minute (`records/supervisor/bringup.jsonl`).

**The live planning world.** The planning service keeps its world current itself
(`cell_planning_service/world_tracker.py`, both backends): base1 and the parts at their TF poses
(ground truth in sim, pose estimates on hardware), the fixed cell structure as static boxes, the
floor; a held part attached to the gripper (planners call `<ns>/attach_object`; `part_lifted` /
`part_released` as a fallback). cuRobo adds unknown obstacles from camera2's depth
(`depth_obstacles.py`). Plan requests name what they may touch (`allowed_collision_objects`).
The floor (`workspace_floor`, sim launch default) sits 3 mm under the table top, and the static
boxes are fitted to Isaac's Vention collision meshes; `tools/check_static_world.py` checks both,
and what cuRobo actually holds, against the running stage.
If the arm hits something anyway, Isaac's contact reports on the arm and gripper bodies become
`robot_contact` physical events, which the WatchDog's `physical_event` monitor turns into a
fire (and, with halt_on_fire, the usual halt). Isaac quirk handled by the command server:
the robot's link visuals are made non-instanced at start and reload (instanced, Isaac 5.1 drew
some of them at the world origin, which camera2 and the depth layer then saw).

**Seeing the planner.** RViz follows `planner.backend`: MoveIt's config (MotionPlanning panel,
which plans with OMPL through move_group itself) for `moveit`; `cell_planning_curobo/rviz/
curobo.rviz` for `curobo`, fed by the cuRobo node's `viz.py` on `/cell/planning/curobo/*`:
the robot as cuRobo models it (30 arm spheres from the XRDF, 122 fitted RG2 spheres) at the
live joints, cuRobo's own collision world, and the last request (goal, TCP path, status,
animated trajectory). move_group runs under both backends: it holds the planning scene that
`reset_world` cleans and cuRobo mirrors its baseline from.

## 2. One episode

```text
 from               to                     what
 ──────────────────────────────────────────────────────────────────────────────────────────────────────

 ── BEFORE ANYTHING MOVES ──
 authoring MCP    → episode runner         run.sh --planner snapshots/NNN --task <task file> --seed N
 episode runner   → itself                 lock records/.cell.lock, wait for /clock, health check
 episode runner   → Isaac command srv      load_layout(assembly, layout, seed), verify_reset
 episode runner   → Isaac command srv      report_poses  -> 'before' snapshot
 episode runner   → Isaac command srv      placement_frames(publish = plan-given task); plan-free and
                                           executor-baseline tasks: leak check (no seat frame on camera1)
 episode runner   → planning service       reset_world (nothing attached, only the bringup's own objects),
                                           then one probe plan home (planner_check.py; up to 90 s)
 episode runner   → recorder               start bag + frames
 episode runner   → orchestrator           declare episode_id + guard_mode (resets the previous episode)
 episode runner   → WatchDog               start claude -p (plan_blind), session dir records/<id>/watchdog
 WatchDog         → itself                 prepare: requirements, contracts, monitors + wake conditions
 WatchDog         → orchestrator           signal_ready
 episode runner   → orchestrator           request_go(phase=run) -> START PERMISSION (immediate if no WatchDog)
 episode runner   → planner                start run.sh, call execute_task(task_ref) once; budgets start

 ── DURING THE PLANNER CALL (no gating; physics wakes the WatchDog) ──
 planner          → planning service       plan_to_pose / plan_cartesian / plan_to_joints
 planner          → bridge                 execute trajectory (FollowJointTrajectory), gripper open/grasp
 planner          → /cell/executor_facts   intent, hold, carry, release, claim_done (recorded only)
 cell physics     → WatchDog               monitor fires / wake condition matches -> wait_for_event returns
 WatchDog         → bridge                 halt = cancel the arm's goal (or a halt_on_fire monitor does it)
 WatchDog         → planner                ruling after a halt; free-text consultation -- only if consult
 planner          → episode runner         {state: done | stopped, reason}

 ── AFTER THE PLANNER ──
 episode runner   → Isaac command srv      report_poses on the sim clock until the parts are at rest (referee)
 episode runner   → WatchDog               episode_end notice
 WatchDog         → episode runner         run_verdict on /watchdog/events
 episode runner   → Isaac command srv      report_poses  -> 'after' snapshot, ground-truth checker;
                                         contacts_poll -> no pad on a part (released)
 episode runner   → move_group             /check_state_validity on the planner's joint states (self-collision)
 episode runner   → records/<id>/          manifest.json, verdict.json, runner.jsonl
 episode runner   → authoring MCP          verdict (filtered by executor_feedback) + WatchDog halts,
                                         rulings, consultations -> the agent
```

The WatchDog prepares while nothing moves; the start permission is the only
synchronisation, and the budgets start after it. The sim budget and the wall
guard are enforced by the runner: when either is
exceeded it cancels the arm's goal and stops the call.

## 3. The authoring loop and its two conditions

```text
  plan_given ─ config/tasks/fmb_assembly_2.yaml            plan_free ─ config/tasks/fmb_assembly_2.plan_free.yaml
               instruction + step plan + steps                          goal, constraints, objects
                         │                                              (tools/derive_plan_free_task.py)
                         └──────────────────┬───────────────────────────────────┘
                                            ▼ get_task
                                   ┌─────────────────┐
  planner_templates/<condition> ──►│ AUTHORING AGENT │◄──────────────────────────────┐
  copied into                      └───┬─────────┬───┘                               │
  executor/workspace/<condition>/      │ edits   │ evaluate_planner(episodes, seed)  │ feedback:
    <session>/planner/  ◄──────────────┘         ▼                                   │ verdict filtered by
                                      snapshots/NNN (frozen copy)                    │ executor_feedback
                                                 │ runs episodes (section 2)         │ watchdog | checker | both
                                                 └───────────────────────────────────┘
                                       submit_work ─► snapshots/final
```

| | `plan_given` | `plan_free` |
|---|---|---|
| Task file | full | goal, constraints, objects; plan references redacted |
| Template | runs the steps | safe pose, halt handling, primitives; stops |
| Settings | `config/settings/executor.<platform>.settings.json` | `...plan_free.settings.json` (also denies every place the plan is written) |

Both templates share `executor/planner_templates/common/`: `run.sh`, the MCP
`server.py`, `worker.py` (the ROS side) and `geometry.py`.

## 4. What each agent can reach

| | Authoring agent | WatchDog agent |
|---|---|---|
| Tools | `executor-authoring` MCP only (`--strict-mcp-config`) | `robot-backend-watchdog` MCP only |
| Files | Read: executor-side config and sources. Edit: `executor/workspace/` only. No shell. | No Read, Glob, Grep or Bash at all |
| Task | `config/tasks/...` via `get_task` | `config/requirements/<assembly>.yaml` (no steps; refused if it has any) |
| Part data | `config/parts/executor_parts.yaml` (geometry, grasp force) | `config/parts/watchdog_parts.yaml` (tolerances, limits) |
| Poses | camera1 (`/camera1/poses`) through the planner | camera2 (`/camera2/poses`); camera1 only as a flagged cue |
| Outcome of an episode | `read_verdict`, filtered by `executor_feedback` | its own run verdict |
| Never | `records/`, `agents/`, WatchDog code and config | the executor's task, planner, facts as evidence, `records/` |

See `docs/INDEPENDENCE.md` for each channel and where it is cut.

## 5. The assembly, the stage and acceptance

```text
 benchmark/assemblies/fmb1/                 (labmate's prompt-to-assembly, pinned, git-ignored)
   bundles/BodyN.usda ──────────────┐        part bundles: mesh, box colliders, material, mass
   artifacts/fmb1.assembly-graph ───┤        assembled poses (the seats), mates, classes
   artifacts/BodyN.part-graph ──────┤        proved symmetry certificates
                                    ▼
 tools/build_fmb1_stage.py  +  assets/usd/fmb1/binding.json   (body -> prim, prim <- object transform)
   ├─► assets/usd/fmb1/<part>.usda              payload of /World/<part>; fmb1's frame as child fmb1_occurrence_NN
   ├─► assets/usd/assembly_room.usd             CELL_PHYSICS (base1 kinematic, depenetration 0.5 m/s, CCD),
   │                                            table material 0.8/0.6 on the tabletop collider,
   │                                            base1 at its layout pose (on the table),
   │                                            /World/base1/<part>_placement = fmb1's seat
   └─► config/placements/fmb_assembly_2.yaml    the same seats relative to base1 + each part's symmetries
                                    │
        ┌───────────────────────────┴──────────────────────────────┐
        ▼ executor (camera1 / TF)                                  ▼ WatchDog side (camera2, derived from base1's pose)
   placement frames as published by Isaac (their       WatchDog inspect_acceptance, cell_physical_events,
   own TF node PublisherTF_seats), plan-given runs
   only (placement_frames: set_disabled, runtime)
                                                       runner checker
```

- **Acceptance** (`config/requirements/<assembly>.yaml` `acceptance`): each part
  at its placement frame within its registry tolerance, judged *modulo* the
  part's proper symmetries (a part at frame (x) S occupies the same space) and
  with `interchangeable` groups (identical parts, here `u_brown`/`u_orange`)
  free to fill each other's frames, one per frame. The runner's ground-truth
  checker and the WatchDog's `inspect_acceptance` apply the same rule.
- **The referee** (`runner/episode_runner/referee.py`, `config/cell.yaml referee`; 2026-12-04, as
  the labmate's): a PASS also needs the parts at rest before they are judged (2 mm/s, 0.02 rad/s
  over 1 s of sim time, up to 10 s), no finger pad on a part when they are judged, and no
  self-collision during the episode (the planner's joint states every 0.01 rad through
  move_group's `/check_state_validity`, robot-link pairs only, the RG2's own pairs excepted;
  Isaac cannot report it, self-collision being off on the articulation). A check that cannot run
  makes the episode invalid.
- **Cell fixtures** (`config/fixtures.yaml`; 2026-12-04): the FMB reorientation fixture, the
  labmate's bundle, static on the table right of base1 (`build_fmb1_stage.py --fixtures`), on
  Isaac's TF and both pose channels, in the object registry with its collider as mesh (so in the
  planning world, the WatchDog's part lists and the requirements' `bystanders`), and in the
  environment declaration the executor agent reads.
- **Layouts**: `config/layouts/<assembly>/<name>.yaml`, drawn by
  `isaac/cell_command_server/layouts.py`. `nominal` (fmb_assembly_2, plan-given): fixed poses
  with seeded jitter. `flat_gen` (fmb_assembly_2_flat_gen, the executor baseline's task;
  `tools/make_flat_gen_layout.py`): the labmate's flat_gen draw, each free part in its stance
  (three on their side), flipped by its proved in-plane half-turn by a coin, at a free yaw,
  resting on its collider boxes, placed in the staging region 25 mm from the others. The task
  record's `layouts.cell_layout` names the layout to the runner, `evaluate_planner`, the panel
  and `lab__reset_scene`.
- **The stage file** is only changed by tools: `build_fmb1_stage.py` (full build
  from the pre-fmb1 commit cd4d6c7, `--cell-physics`, `--placements`, `--fixtures`,
  `--check-only`) and `clean_stage_render.py` (removes render products Isaac
  writes into the file when saved after Play). Both run with Isaac's own USD
  (0.24.5); see the build tool's docstring.
- **Grasp geometry**: `robot_backend.utils.rg2_geometry` maps a grasp centre and
  jaw width to the fixed TCP with Mohammad's width-indexed calibration table
  (`isaac_trajectory_bridge/config/rg2_calibration_table.csv`; four-bar RG2, the
  grasp centre 68.5 mm from the TCP closed, 25 mm open). The planner templates'
  `tcp_for` refuses to run without the table.

## 6. Where things live

| Path | What | Used by |
|---|---|---|
| `config/platforms/{sim,hardware}.yaml` | every topic, service, action, frame and joint name | all ROS code, via `cell_platform_interfaces.platform_config` |
| `config/cell.yaml` | planner backend, budgets, WatchDog mode/consult, `executor_feedback`, recording | runner, planning service, WatchDog server, authoring MCP |
| `config/tasks/` | executor task files (full and plan-free) | planner, authoring MCP |
| `config/requirements/` | what the WatchDog judges against; `acceptance` (parts, fixtures, `interchangeable`) | WatchDog server, runner's checker |
| `config/parts/` | executor and WatchDog part data, generated from `robot_backend/config/model_registry.yaml` by `tools/split_registry.py` | planner; WatchDog; checker |
| `config/placements/<assembly>.yaml` | each placement frame relative to the fixture and each part's symmetries, derived from fmb1 (section 5); WatchDog side only | WatchDog pose source and acceptance, `cell_physical_events`, runner checker |
| `config/assembly_views/<assembly>/` | pictures of the finished assembly | both agents (`get_assembly_views`, `assembly_reference`) |
| `config/layouts/<assembly>/` | reset layouts: `nominal` (poses, jitter), `flat_gen` (generated: regions, stances, flips; `tools/make_flat_gen_layout.py`) | Isaac command server, runner |
| `config/fixtures.yaml` | the cell's fixtures: pose, function, asset | `build_fmb1_stage.py --fixtures`, `make_task_data.py` |
| `config/mcp/`, `config/settings/` | per-role MCP configs and permissions | `run_authoring.sh`, `run_episode.py`, `run_watchdog.sh` |
| `agents/` | WatchDog prompt templates and agent config; `agent_harness/` renders them | `role_context.py` in the WatchDog server |
| `executor/` | `authoring_mcp/`, `planner_templates/`, `workspace/` (ignored) | authoring sessions |
| `runner/` | episode runner, recorder, launch scripts, `jsonl.py` | everything that writes `records/` |
| `isaac/` | Kit-side code: command server, headless launch, camera setup | Isaac Sim |
| `ros2_ws/src/` | the ROS packages in section 1, plus descriptions (`robot_description`, `onrobot_rg_description`, `ur5e_moveit_config`) and `sim_moveit_bringup` (the sim launch) | the cell |
| `task_data/` | this cell's task records in the labmate's shapes, generated (section 10) | the agent's `/data`, the planner's `CELL_TASK_DATA` |
| `executor/platform_mcp/`, `executor/planner_lint.py`, `executor/prompts/baseline/` | the baseline's platform server, the shared planner lint, the baseline prompt layers and docs | `run_baseline.sh` |
| `isaac/lab_tools/`, `docker/authoring/` | the lab verbs on the Kit bridge; the authoring container | the baseline agent |
| `tools/` | `make_task_data.py`, `stage_task_data.py`, `platform_call.py`, `build_fmb1_stage.py`, `clean_stage_render.py`, `check_static_world.py`, `fit_rg2_spheres.py`, `study_metrics.py`, `run_panel.py`, `study_summary.py`, `fetch_benchmark.sh`, `pick_check.py`, `split_registry.py`, `derive_plan_free_task.py`, `measure_placements.py`, `ingest/` (CAD split, its own venv) | by hand |
| `benchmark/` (ignored) | the labmate's prompt-to-assembly pieces at a pinned commit (`UPSTREAM.json`) | stage build, checker data, later the agent's task data (EB4) |
| `assets/usd/` | `assembly_room.usd` (the stage), `fmb1/` (generated part payloads + `binding.json`), robot and table assets | Isaac |
| `assets/cad/fmb/` | FMB CAD (CC BY 4.0), split per part | reference, ingest |
| `docs/` | `ARCHITECTURE` (this), `NEXT_STEPS`, `PROGRESS`, `EXECUTOR_BASELINE`, `PLANNER_CONTRACT`, `INDEPENDENCE`, `PROVENANCE`; `diagrams/` | people and the executor prompt (`PLANNER_CONTRACT`) |
| `records/` (ignored) | episode records | runner, authoring MCP |

## 7. Records

Everything is JSON or JSON Lines (one object per line).

```
records/<episode_id>/
  manifest.json            inputs hashed, planner tree hash, git state, versions
  verdict.json             planner result, budget use, checker, WatchDog verdict, outcome
  runner.jsonl             runner events: episode_start, stage, planner_result, episode_end
  recording.json           what was recorded
  bag/  frames/            rosbag (mcap) and camera frames
  bag.stderr.jsonl  frames.stderr.jsonl
  executor/planner.jsonl         the planner's log
  executor/planner.stderr.jsonl  the planner process's raw stderr
  watchdog/                WatchDog session dir, transcript.jsonl, agent_config_watchdog.json
records/authoring/<session>/                 (executor baseline, runner/run_baseline.sh)
  transcript.jsonl           the executor agent's Claude Code stream-json, whole
  mcp_calls_executor.jsonl   its tool calls, one line each, live (tools/agent_calls.py),
                             the format of the WatchDog's mcp_calls_watchdog.jsonl
  events_executor.jsonl      session events: evaluations, episodes, lab actions, kit refusals,
                             consultations requested/received/delivered, submission
  agent_config.json  session.json  snapshots/  platform.log  exit.json  metrics.json
  watchdog_lab/              consult: the lab WatchDog agent's transcript, mcp_calls_watchdog.jsonl,
                             events_watchdog.jsonl
records/pick_check/<stamp>.json
```

## 8. Where the v1 robot_backend pieces went

How this project differs from the WatchDog paper and from the labmate's Prompt to Assembly
paper, aspect by aspect: `docs/PROGRESS.md`, "Against the two papers".

| v1 (WatchDog_V1 `robot_backend`) | v2 |
|---|---|
| motion/gripper/scene MCP servers that an LLM executor called | the planner's `worker.py` calling backends directly; the LLM writes the planner instead of driving the arm |
| `ros_moveit_backend/motion.py`: plan and execute through MoveGroup | plan: `cell_planning_service` (MoveIt or cuRobo); execute: `cell_backend_sim` FollowJointTrajectory to the bridge |
| `ros_moveit_backend/gripper.py`, `skills/gripper_skills.py` | `cell_backend_sim/gripper.py` (same RG2 controller); guarded grasp rule in `planner_templates/common/geometry.py` |
| `interfaces/*` | `cell_platform_interfaces` |
| `cell/gate.py` (per-step gating) | one start permission per episode, requested by the episode runner from `cell_orchestrator` |
| poses through TF / `/get_object_pose` | `/camera1/poses` (executor) and `/camera2/poses` (WatchDog) |
| WatchDog: `watchdog/*`, `watchdog_mcp_server`, `events`, `registry`, `contracts`, `vision` | kept in `robot_backend`, made plan-blind in Milestone 5 |
| `nodes/scene_tf_sync_node.py`, `utils/geometry.py`, `utils/rg2_geometry.py` | kept |

The executor modules were deleted in Milestone 7 (`docs/PROVENANCE.md`).

## 9. Platforms

One codebase, two platforms, one ROS 2 distro per graph. Platform selection is
`config/cell.yaml: platform` or `CELL_PLATFORM`.

| Process | Sim | Hardware |
|---|---|---|
| Robot | Isaac Sim 5.1 (Kit Python 3.11), GUI or headless | UR7e through the UR ROS 2 driver on the UR AI Accelerator (Jetson Orin, Ubuntu 22, Humble) |
| Motion server | `isaac_trajectory_bridge` FollowJointTrajectory, Jazzy | UR driver trajectory controller on the accelerator |
| Gripper | RG2 controller node | OnRobot RG6 through the URCap, URScript; no ROS 2 readings yet |
| camera1 (wrist) / camera2 (table) poses | `ground_truth_pose_publisher` from Isaac TF | FoundationPose (not built yet); Orbbec Gemini 335Lg cameras |
| Planning service | Jazzy, cuRobo default, MoveIt fallback | accelerator SDK planner first, cuRobo second, MoveIt backup |
| WatchDog MCP server | Jazzy native | Humble container on the workstation (`docker/humble/`) |
| Physical events, recorder, episode runner | Jazzy native | accelerator (Mohammad, 2026-11-10); runner placement open |

- **Single distro per graph.** Sim is Jazzy end to end. Hardware is Humble end
  to end: workstation-side hardware nodes run in `docker/humble/` with host
  networking. A Jazzy node is never started in the hardware domain, and the
  container never runs while the sim graph is up with the same `ROS_DOMAIN_ID`.
- **Python 3.10 baseline** for shared packages (everything except
  `isaac_trajectory_bridge`, `sim_moveit_bringup`, `ur5e_moveit_config`,
  `cell_backend_sim`, `isaac/`): no `type` statement, PEP 695 generics,
  `except*`, `typing.Self`, `tomllib`, `StrEnum`, `datetime.UTC`,
  `asyncio.TaskGroup`/`timeout`, `NotRequired`, `hashlib.file_digest`,
  `itertools.batched`, `typing.override`, 3.12 f-string quoting, or
  `fromisoformat` on `...Z` strings (`cell_platform_interfaces.timebase.parse_wall_time_iso`).
- **Humble/Jazzy differences** are isolated in
  `cell_platform_interfaces/compat.py`: rosbag2 storage (always `-s mcap`),
  `MotionPlanRequest.pipeline_id`, newer `MoveItErrorCodes` (fall back to
  `PLANNING_FAILED`), MoveIt config format (sim-only package), no
  `rclpy.wait_for_message` / `create_timer(autostart=)` in shared code,
  `vision_msgs` 4.1.x fields only, `use_sim_time` from the platform file.
- **Names**: topics, frames, joints, actions, services, pose topics and signals in
  `config/platforms/{sim,hardware}.yaml`; cameras in `config/cameras/`; gripper
  models in `config/gripper/`; budgets and modes in `config/cell.yaml`. Code reads
  them through `cell_platform_interfaces.platform_config` (a missing key raises);
  `ros2 run cell_platform_interfaces show_platform sim` prints what a process sees.
- **Building**: sim `cd ros2_ws && source /opt/ros/jazzy/setup.bash && colcon build`
  (installed packages are copies: rebuild after editing a package's Python);
  hardware `docker compose -f docker/humble/compose.yaml build` then
  `... run --rm cell bash`; on the accelerator, build with
  `--packages-skip isaac_trajectory_bridge sim_moveit_bringup ur5e_moveit_config cell_backend_sim`.

## 10. The executor baseline (EB2-EB8 built; EB3/EB4/EB6 live-checked, EB7 sessions G and G2 run 2026-11-30)

```text
 HOST (cell)                                                     CONTAINER cell-authoring (Jazzy, own network)
 ┌───────────────────────────────────────────────┐               ┌───────────────────────────────────────────┐
 │ Isaac Sim + cell command server (TCP 9010)    │◄── lab_* ─────┤ Claude Code --print, prompt on stdin       │
 │   lab.py: resolve checkpoint restore set      │               │   (executor/prompts/baseline/*)            │
 │   reset_scene rest contacts verify camera     │               │ MCP kit      = kit-mcp gateway ──► bridge  │
 │   lab event journal ─► lab_events_relay ─►    │               │               9009: run_python, files,     │
 │   /cell/lab_events                            │               │               lab.* (isaac/lab_tools)       │
 │ omni.kit.mcp bridge (9009) + isaac/lab_tools ◄┼── kit gateway (9021: policy, log, notes) ◄── MCP kit (HTTP)  │
 │ platform MCP (executor/platform_mcp, :9020)  ◄┼── platform ───┤ /app   rw   artifact/, report.md           │
 │   check_delivery evaluate_planner submit_work │               │ /app/evaluations  ro (written by platform)  │
 │   move_robot robot_health                     │               │ /data  ro   staged task view               │
 │   evaluate -> runner/episode_runner/run.sh    │               │ /opt/cell ro planner-side packages, config │
 │      -> the artifact's run.sh (execute_task)  │               │ ROS 2: the cell's topics (decision 11)      │
 └───────────────────────────────────────────────┘               └───────────────────────────────────────────┘
```

- **Task view** (`/data`, `CELL_TASK_DATA` for the planner): `task_data/` (generated from
  config by `tools/make_task_data.py`: `tasks/<id>/task.yaml`, the environment
  declaration, the robot composite) plus `benchmark/assemblies/<name>/` and the prompt
  docs, staged by `tools/stage_task_data.py`, which refuses WatchDog-side files.
- **Lab verbs**: one implementation, `isaac/cell_command_server/lab.py`, reachable as
  TCP commands `lab_<verb>` (host code) and as bridge tools `lab.<verb>` (the agent);
  `camera_capture` and `until_at_rest` are bridge-only (they wait across frames).
  World-changing verbs append to a journal that `cell_backend_sim lab_events_relay`
  publishes on `/cell/lab_events`, and are refused while `records/.cell.lock` is held.
- **Delivery**: `artifact/manifest.yaml` (`cell.planner-delivery/1`) + the entrypoint's
  stdio MCP server with exactly `execute_task(task_ref)`; `check_delivery`
  (`executor/platform_mcp/delivery.py`) checks the manifest, the contract lint
  (`executor/planner_lint.py`) and the live tool surface before every evaluation. The
  scaffold is `executor/planner_templates/baseline/`.
- **Episodes** are the M7 runner's: for a `droidstack.task` record it passes the task id
  as `task_ref`, sets `CELL_TASK_DATA`, and skips the plan-free placement-leak check.
- **Session**: `runner/run_baseline.sh [baseline|consult]` builds
  `executor/workspace/baseline/<session>/{app,data,session,cellroot}`, starts the platform
  server, and runs the container for up to 8 h; records in `records/authoring/<session>/`.
- **`kit` gateway** (`executor/platform_mcp/kit_gateway.py`, port 9021, same process as the
  platform): omni-kit-mcp's gateway with a policy hook (`run_python` refused on host paths,
  the environment, shells, stage saving; files only under `records/lab/`, `/tmp/lab/`;
  refusals and scene-changing lab verbs are `kit_call_refused` / `lab_action` events).
- **Session records**: the executor agent's are laid out like the WatchDog's: a call log
  (`mcp_calls_executor.jsonl`, followed live from the transcript by `tools/agent_calls.py`,
  every tool: `claude_code` built-ins, `kit`, `platform`) and an event log
  (`events_executor.jsonl`, `executor/platform_mcp/session_events.py`, the WatchDog's
  envelope: `seq`, `event_type`, `wall_time_iso`, `payload`).
- **Stopping**: the container runs in the background under `wait`, and the platform
  server, the lab WatchDog agent and the call-log follower in their own sessions
  (`setsid`), so Ctrl-C reaches only the launcher, whose cleanup stops them in order:
  container, follower, lab WatchDog agent (`authoring_session_end`), platform.
- **Network**: the container is on its own Docker network (`baseline.network`,
  172.30.57.0/24). The host is its gateway 172.30.57.1, where the platform (9020) and kit
  gateway (9021) listen; the Kit bridge (9009) and command server (9010) listen on the
  host's loopback only, out of the container's reach. ROS: Fast DDS over UDP with
  `ROS_STATIC_PEERS=172.30.57.1`. **No internet** (2026-12-04): the network forwards nothing
  past the host (a DOCKER-USER rule; `run_baseline.sh` checks from inside the image that a
  direct connection out fails before every session), Claude Code reaches the model API only
  through the allowlisting CONNECT proxy on the gateway (`executor/platform_mcp/egress_proxy.py`,
  `baseline.egress`, every request in the session's `egress.jsonl`), and WebFetch and WebSearch
  are disallowed (WebSearch runs on the API side).
- **The starting scaffold** (`executor/planner_templates/baseline`): the delivery plumbing only
  (manifest, `run.sh`, `server.py`, a `planner.py` that returns `stopped`); no robot code. The
  executor agent writes the planner's ROS side itself (2026-12-04).
- **Consult condition (EB7)**: a standing lab WatchDog (`config/mcp/watchdog.lab.mcp.json`,
  `WATCHDOG_LAB_MODE`: ends only on `authoring_session_end`, never signals ready or halts)
  woken by its own monitors, physics, `lab_event` and `consultation_request`
  (`/cell/consultation_requests`). Its monitors never halt (mode forced to `record_only`,
  `halt_on_fire` refused). Every wake reports `lag` (first event's age, still queued, dropped
  by the bounded wake queue). Its `issue_consultation(request_id=)` reaches the agent as
  `watchdog_notes` on every `platform`/`kit` result (`consult.py`, one cursor) and
  the running planner (`/cell/watchdog_notices`); `request_consultation` from the agent
  (platform) or the planner (`/cell/consultation_requests`). Evaluation episodes run with
  `CELL_WATCHDOG_CONSULT=1` (their own WatchDog, consultations on, halts off).
- **The WatchDog's role in the study** (Mohammad, 2026-12-04): it is told no plan (the
  executor agent works the plan out), but it knows what the executor agent was told about the
  task: `read_task_data` on its server serves the session's staged task data and the agent's
  brief (`WATCHDOG_TASK_DATA`, `WATCHDOG_EXECUTOR_BRIEF`, set for the lab WatchDog, the
  `evaluate_planner` episodes and the panel in `consult`). While the agent tries plans in the lab
  it observes, monitors and consults on what really happened, with no gate at all. In an
  evaluation episode it gives the one start permission, arms its monitors, judges the execution
  against the requirements and consults; its findings, verdict and consultations go back to the
  agent with the episode. It never halts: risk analysis and stopping are the executor's, and
  safety enforcement comes later. On hardware it does the same full role.
- **Study (EB8)**: `tools/study_metrics.py` (per session: episodes to first PASS, wall time,
  tokens and cost of the agent and the WatchDogs, lab calls, consultations),
  `tools/run_panel.py` (the submitted planner on `baseline.panel_seeds`),
  `tools/study_summary.py` (`records/study/summary.json`, by condition).

## 11. Where the pieces come from

Three sources, recorded file by file in `docs/PROVENANCE.md` and summarised in
`docs/PROGRESS.md` ("From the labmate's work, and what we added"):

- **WatchDog_V1** (`/home/mohammad/watchdog/WatchDog_V1`, commit `595ede33`):
  copied in M2 and since reshaped: the ROS workspace, the WatchDog agent and its
  MCP server, the robot and stage assets.
- **The labmate's work**: DroidStack (unlicensed) as *ideas only* (one-tool
  planner, facts journal, authoring loop, Kit command server, budgets,
  manifest); prompt-to-assembly (Apache-2.0) as *data* in `benchmark/` (fmb1's
  bundles, seats and symmetries are on the stage and in the placements file).
- **Written here**: everything else, including the platform layer, planning
  service, episode runner, authoring MCP, planner templates, physical events,
  command server, and the fmb1 stage tooling.
