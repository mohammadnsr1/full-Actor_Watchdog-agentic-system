# Progress

How the project has evolved, in summary. Updated 2026-12-04. Details live
elsewhere: how it fits together in `docs/ARCHITECTURE.md`, what to do next in
`docs/NEXT_STEPS.md`, the executor-baseline plan and decisions in
`docs/EXECUTOR_BASELINE.md`, where every file came from in `docs/PROVENANCE.md`.

## What the project is

A robot assembly cell (UR5e + OnRobot RG2 in Isaac Sim 5.1; UR7e + RG6 on
hardware later) with two agents that never talk to each other directly:

- the **executor**: an authoring agent writes a *planner* program, and a harness
  runs it on the cell, one episode at a time;
- the **WatchDog**: a plan-blind agent that watches each episode and judges it
  against the requirements; it may halt the arm and may send free-form
  consultations.

Research question: **do the WatchDog's consultations make the executor's
authoring faster?** The executor side is the baseline, set up like the
labmate's prompt-to-assembly workspace so that only the consultations differ.

## Status at a glance

| Track | Status |
|---|---|
| M1-M6: WatchDog brought in, platforms, planning service, plan-blind WatchDog, command server, recording | done, checked live |
| M7: planner contract, episode runner, authoring MCP | sim side done and live-tested; hardware side open |
| Planning: cuRobo default, MoveIt fallback, the live planning world, robot_contact events | done on sim, live-tested 2026-12-02; hardware open |
| M8: supervisor, operations doc, records index | bringup supervisor done (2026-11-30, live 12-02); the rest not started |
| EB1: labmate's assemblies, tasks and prompts in `benchmark/` | done |
| EB2: fmb1 on the stage, task bundle, checker | done (task records 2026-11-25) |
| EB3 lab verbs, EB4 container, EB5 prompts (baseline layers), EB6 platform MCP | built 2026-11-25, live-checked 2026-11-30 (a real agent session not run yet) |
| EB7 WatchDog in the lab, EB8 protocol | built 2026-11-30; consult sessions G and G2 ran (no evaluation reached yet) |

Plan-given template on the fmb1 stage (jitter +-10 mm / +-10 deg per loose part): **4/4 on
seeds 0, 1, 2 on cuRobo with the live planning world** (`final3-curobo-s*`, 2026-12-02).
Next: one full consult session, then the hardware backend (`docs/NEXT_STEPS.md`).

## Timeline

| Date | What happened |
|---|---|
| 2026-10-20 | Repository started. |
| 2026-11-02 | Survey of WatchDog_V1 and the labmate's DroidStack: borrow DroidStack's ideas, not its runtime (it is unlicensed). |
| 2026-11-03 | M1 build plan; M2 WatchDog_V1 copied in (commit `595ede33`), checked live; M3 (v1 numbering) planning service with switchable backends. |
| 2026-11-10 | v2 plan: hardware platform too. Every ROS name moved to `config/platforms/{sim,hardware}.yaml`; backends `cell_backend_sim`/`hw`; Humble container; planning service (MoveIt now, cuRobo written). |
| 2026-11-11 | M5: physical events from the cell's own signals; the WatchDog made plan-blind (requirements file only, camera2 poses). M6: Kit-side command server (TCP 9010), headless Isaac, cameras, MCAP recording. |
| 2026-11-17 | M6 live checks all pass (contacts on pads, headless, recording, wrist camera1). M7 starts: planner contract, plan-given/plan-free templates, episode runner, authoring MCP. |
| 2026-11-23 | M7: v1 executor stack pruned; one start permission per episode; WatchDog roles (conformance, risk, consultation); placement frames derived from the fixture; first episodes (`m7-first-s0-r3`: 1/4). |
| 2026-11-24 | Decision: the executor is the research baseline and mirrors the labmate's setup (EB1-EB8). EB1: `benchmark/` pinned at prompt-to-assembly `f36678cb`. Found this cell's `fmb_assembly_2` *is* the labmate's fmb1. fmb1's parts put on the stage, Board 2 removed. Old stage `m7-given-s0`: 3/4; first fmb1 episode `fmb1-given-s0`: 0/4, diagnosed from the bag. Fixes: kinematic base, depenetration cap, speculative CCD, hover-then-descend, in-hand correction. |
| 2026-11-25 (morning) | Stage rebuilt and stripped of 176 saved render products; placement frames re-derived from fmb1's seats; RG2 model confirmed correct (an analysis error of mine had blamed it); `fmb1-given-s1` 4/4. Checker and WatchDog acceptance accept the swapped U pair and each part's proven symmetries. |
| 2026-11-25 (later) | Docs reorganised (this file). EB2 task records in the labmate's shapes (`task_data/`, generated). EB3: twelve lab verbs on the command server and the Kit bridge (`lab__*`), host `move_robot`/`robot_health`, `/cell/lab_events`, `Worker.move_joints`/`jog`. EB4: Jazzy authoring container and `runner/run_baseline.sh`. EB5: baseline prompt layers and six docs. EB6: platform MCP (delivery check, budget 18, evidence, submission). All offline-tested; live check next. |
| 2026-11-25 (evening) | `docs/diagrams/` redrawn as six figures (overview, architecture, episode, executor baseline, assembly pipeline, roadmap) from `make_diagrams.py`; the single poster was removed. |
| 2026-11-30 | Live check of EB3/EB4/EB6 passed (lab verbs over TCP and the bridge, lab events, episode lockout, platform tools, one budgeted evaluation, the container on the cell's ROS graph); six fixes on the way (`verify_assembly` under Kit's Python 3.11, 3 saved render products cleaned from the stage, platform episode ids named after the session, `robot_health` waits for the first joint state, the worker starts TF at creation and `tcp_pose` waits for the frames, the platform server exits without the C++ abort). Container passes after three launcher fixes (ROS sourcing, logs on tmpfs, Fast DDS over UDP). |
| 2026-11-30 (later) | EB7: standing lab WatchDog (consult only), consultation requests and answers with `request_id`, notes on every tool result, host-side `kit` gateway with a logged policy around `run_python` and files, consult prompt layer. EB8: metrics, panel and summary tools. |
| 2026-11-30 (evening) | First consult session (G) ran: both agents connected, the executor agent explored and used the lab verbs; stopped by hand. Fixes from it: Ctrl-C now stops a session cleanly; the executor agent's records laid out like the WatchDog's (`mcp_calls_executor.jsonl` live, `events_executor.jsonl`); the lab WatchDog agent arms monitors (never halting) and is told its lag on every wake. |
| 2026-11-30 (night) | G2 ran (logs live, lab WatchDog agent armed and re-armed non-halting monitors, lag reported); launcher cleanup fixed for the wall-time path. Bands set to 2 mm / 5 deg; seat frames on camera1 for plan-given runs only (`placement_frames`: the seat frames' own TF node, switched at runtime); table physics material; swapped-U feature events; `plan_home` retries; plan-free sessions isolated; RG2 collision spheres fitted for cuRobo. Records and workspaces cleared. Live: base1 floated 1.71 mm above the table (stage fixed); MoveIt plan-given 4/4, 4/4, 3/4 on seeds 0-2 with jitter; cuRobo environment built and planning offline. |
| 2026-11-30 (late night) | Plan-free leak check passes (seat frames on their own TF node, runner waits for them to clear). cuRobo plans live beside MoveIt after fixes (re-exec, collision cache, defaults, TF); backend switched to cuRobo. 24/7: `reset_world` on the planning service and a `planner_reset` stage in the runner; `runner/supervisor/bringup_supervisor.py` restarts the bringup after sim-time jumps. |
| 2026-12-02 | cuRobo plan-given 4/4 on seeds 0, 1, 2 (MoveIt 3/4 on seed 2); MoveIt seed 0 4/4; `reset_world` cleared junk objects on both backends; the bringup supervisor's three restart paths worked live (stage reload, dead planner, launch exit). Fixed: discovery waits (arm/gripper 15 s, runner health), cuRobo world empty after a restart, a viz abort (int colors). cuRobo RViz (`curobo.rviz`, `viz.py`) chosen by `planner.backend`. Proposed the dynamic-obstacle design (current world, trajectory guard, UR safety). |
| 2026-12-02 (later) | cuRobo the default. The live planning world: allowed_collision_objects, attach/detach on both backends, world tracker (parts, base1, static cell structure), cuRobo depth layer rewritten (stamped TF, self/known filtering, hit/miss voxels, cuboids), robot_contact events and the WatchDog physical_event monitor. Found: the reset never held the arm at home (Isaac's joint-command subscriber replays the last command), Kit reloads used stale .pyc, Isaac drew the robot's instanced link visuals at the world origin (a ghost arm in the viewport, camera2 and the depth layer; the command server un-instances them with the timeline stopped), the relay did not re-enable contacts after a server restart, cuRobo modelled the RG2 half closed (now locked open), depth GPU work broke a CUDA-graph capture (now behind the planning lock). Final live test after a full restart: plan-given 4/4 on seeds 0, 1, 2 on cuRobo with the live world (`final3-curobo-s*`). |
| 2026-12-02 (evening) | The planning world checked against the stage (`tools/check_static_world.py`): the static boxes refitted to Isaac's Vention collision meshes (`cable_chain` ran 0.5 m past any geometry, `linear_rail` overhung 12/32 mm) and the floor raised from 55 mm to 3 mm under the table top (its default came from an older cell). Plan-given 4/4 on seeds 0, 1, 2 again with the raised floor (`floor-curobo-s*`, 0.29-1.87 mm). The executor agent's robot doc describes the live world. Docs pruned to the current state. |
| 2026-12-04 | Compared the executor baseline with the labmate's paper (decisions 13-19, `docs/EXECUTOR_BASELINE.md`): the executor agent on `claude-opus-5-5`; the planning service stays (a deliberate difference); its robot doc no longer claims seat frames on the pose channel. Built offline: the FMB reorientation fixture on the stage, in the registry and planning world, in the bystanders and the executor agent's environment; the task `fmb_assembly_2_flat_gen` with the labmate's flat_gen draw (stance, flip, yaw, staging region, 25 mm clearance) for `reset_scene`, evaluations and the panel; the referee's rest, release and self-collision checks. Not yet run on the cell. |

## Episodes so far

Their records were cleared on 2026-11-30 (with every authoring session and check so far);
the results stand here.

| Episode | Stage | Result | What it showed |
|---|---|---|---|
| `m7-first-s0-r3` | old (Board 1+2, SDF meshes) | 1/4 | harness works end to end; straight-line inserts disturbed seated parts |
| `m7-given-s0` | old | 3/4 | old mesh colliders forgave ~1.5 mm misalignment |
| `fmb1-given-s0` | fmb1 box colliders | 0/4 | 1.6 mm lateral error vs ±1.4 mm slot play; free-space approach swept into a seated part; overlap resolved by throwing a part 4.9 m |
| `fmb1-given-s1` (+ seed 2) | fmb1, fixes, re-derived seats | 4/4 | hover + in-hand correction + exact seats work |

## From the labmate's work, and what we added

The labmate's work is two repositories: **DroidStack** (`/home/mohammad/droidstack`,
unlicensed: ideas only, no code) and **prompt-to-assembly**
(`/home/mohammad/prompt-to-assembly`, Apache-2.0: data copied into the git-ignored
`benchmark/`, rebuilt by `tools/fetch_benchmark.sh`). Neither is edited.

### Taken

| From | What | Used here as |
|---|---|---|
| DroidStack (idea) | a planner is a stdio MCP server with one tool, `execute_task`, called once per episode | `docs/PLANNER_CONTRACT.md`, `executor/planner_templates/`, the episode runner |
| DroidStack (idea) | executor "robot facts" journal as untrusted hints | `/cell/executor_facts` |
| DroidStack (idea) | authoring loop: frozen snapshot, fresh episode, verdict back, `submit_work` | `executor/authoring_mcp/` |
| DroidStack (idea) | loopback newline-JSON command server inside Kit; harness-owned headless launch | `isaac/cell_command_server/`, `isaac/headless/` |
| DroidStack (idea) | sim-time budget plus wall guard; hashed episode manifest | `runner/episode_runner/` |
| DroidStack (setup) | how the authoring agent runs: Claude Code `--print`, isolated container, `kit` + `platform` MCP, evaluation budget 18, 8 h | the EB4/EB6 design in `docs/EXECUTOR_BASELINE.md` |
| prompt-to-assembly | seven assemblies with graphs, symmetry certificates and USD bundles; the fmb1 task; the prompts; ingest, resolver and checker sources | `benchmark/` (pinned, byte-identical) |
| prompt-to-assembly | fmb1's five part bundles (visual mesh, box colliders, `printed_plastic` 0.8/0.6, 0.35 mm contact offset, mass and inertia) | `assets/usd/fmb1/<part>.usda`, on the stage |
| prompt-to-assembly | fmb1's assembled poses (the seats) | the placement frames and `config/placements/fmb_assembly_2.yaml` |
| prompt-to-assembly | each part's proved symmetry group; Body2/Body5 as one interchangeable class | `symmetries` in the placements file; `acceptance.interchangeable` |
| prompt-to-assembly | physics practice: depenetration cap (PhysX SDF advice their launcher cites), speculative CCD, fixed base | `CELL_PHYSICS` in `tools/build_fmb1_stage.py` |
| prompt-to-assembly | the record shapes (task, environment declaration, robot composite) | `task_data/`, generated by `tools/make_task_data.py` (subsets, this cell's names) |
| prompt-to-assembly | the prompts (`platform.md`, `assembly.md`, `docs/`) | `executor/prompts/baseline/`, rewritten for this cell (structure and much wording follow theirs) |
| DroidStack / their setup (idea) | the lab verb set; `evaluate_planner` with a budget and evidence dirs; `submit_work` semantics; a delivery manifest checked before evaluation; the agent in a container with `/app`, `/data` | `isaac/cell_command_server/lab.py`, `isaac/lab_tools/`, `executor/platform_mcp/`, `docker/authoring/`, `runner/run_baseline.sh` (all written here) |

### Not taken

Their robots, environments, contracts, layout generator, physics profile,
reference planners, other tasks, and all DroidStack runtime. This cell keeps its
own robot, gripper (with Mohammad's RG2 calibration), controllers, ROS stack,
WatchDog and harness.

### Added by us around it

| What | Where |
|---|---|
| Matching fmb1's bodies to this cell's prims, keeping every prim frame so no config changed | `assets/usd/fmb1/binding.json`, `tools/build_fmb1_stage.py` |
| Stage build with Isaac's own USD, checks (geometry 4e-6 mm, mass, inertia, TF targets, physics, seats), `--cell-physics`, `--placements` | `tools/build_fmb1_stage.py` |
| Placement frames and the symmetry list derived from fmb1's graph (were measured on the old stage, 1-6.55 mm high) | `build_fmb1_stage.py --placements` |
| Cleaning render products Isaac saves into the stage | `tools/clean_stage_render.py` |
| Kinematic-safe teleports | `isaac/common/kit_api.py` |
| Plan-given template: hover then straight descent; in-hand correction from TF + pose channel; slip stop; `Worker.tcp_pose()` | `executor/planner_templates/` |
| Guard against the RG2 table's silent linear fallback | `planner_templates/common/geometry.py` `tcp_for` |
| Checker and WatchDog acceptance modulo symmetry and interchangeable parts | `runner/episode_runner/checker.py`, `robot_backend/watchdog/requirements.py` |
| FMB CAD split per part (all three boards) | `assets/cad/fmb/`, `tools/ingest/split_step.py` |
| Lab verbs as one implementation on two surfaces (TCP for host code, the bridge for the agent), lab-event journal and relay, episode lockout, lab cameras in the session layer | `isaac/cell_command_server/lab.py`, `isaac/lab_tools/`, `cell_backend_sim/lab_events_relay.py` |
| Direct motion for planners and the agent | `Worker.move_joints`/`jog`, `geometry.joint_path`, platform `move_robot` |
| Task view staging with a WatchDog-name guard; the planner-side cell code mounted read-only in the container | `tools/stage_task_data.py`, `runner/run_baseline.sh` |

## Milestones (build track)

| | Scope | Status |
|---|---|---|
| M1 | build plan | done 2026-11-03 |
| M2 | bring WatchDog_V1 in | done 2026-11-03, checked live |
| M3 | platform backends, names in config, Humble container | done 2026-11-10; hardware container not yet run |
| M4 | planning service (MoveIt plan-only, cuRobo package) | done; cuRobo installed 2026-11-30, default since 2026-12-02 |
| M5 | physical events, plan-blind WatchDog | done 2026-11-11 |
| M6 | command server, headless Isaac, cameras, recording | done, live checks 2026-11-17 |
| M7 | planner contract, authoring tools, episode runner | sim done 2026-11-24; hardware open |
| M8 | supervisor, operations doc, records index; budgets and health thresholds | bringup supervisor done; the rest not started |

The executor-baseline phases EB1-EB8 run alongside; `docs/EXECUTOR_BASELINE.md`
section 4.

## Removed documents

On 2026-11-25 three documents were folded in and removed; git keeps them
(`git show e4071bc:docs/<name>.md`):

- `BUILD_PLAN.md` (M1 plan, v2): its milestone table is above, its open hardware
  questions are in `docs/NEXT_STEPS.md`. Code and config comments that cite
  "BUILD_PLAN qN" refer to Mohammad's answers, kept below with the same numbers.
- `PLATFORMS.md`: now `docs/ARCHITECTURE.md` section 9.
- `INTEGRATION_SURVEY.md` (2026-11-02): the survey behind the "borrow DroidStack's
  ideas, not its runtime" decision; the credits it led to are in `docs/PROVENANCE.md`.

### Mohammad's answers to the build plan's questions (2026-11-10)

1. camera1 hand-eye calibration data is on the accelerator (`TODO(mohammad)` until fetched).
2. Both cameras are Orbbec Gemini 335Lg (G40055-270).
3. The RG6 runs through the OnRobot URCap, driven with URScript through the UR API; no ROS 2 gripper driver, so its readings are declared missing.
4. The robot is a UR7e; driver branch and controller name `TODO(mohammad)`.
5. The existing Isaac camera is the scene camera and becomes camera2; a wrist camera1 is added in the stage (done in M6).
6. No FoundationPose runs yet, sim or hardware; the pose topics are the contract, adapters come later.
7. Workstation Humble container: WatchDog and the camera2 pipeline; everything else on the accelerator; recorder and runner placement decided in M7.
8. Hardware planning: the UR AI Accelerator SDK's planner first, cuRobo, MoveIt as backup.
9. Per-platform effort limits (`limits.sim`, `limits.hardware`).
10. Builds, tests and installs are allowed here; commits and pushes are Mohammad's.
11. Prune the v1 executor modules in M7 (done).
12. `ROS_DOMAIN_ID` and RMW later (`TODO(mohammad)`).

v1 answers (2026-11-03), for the comments that cite them: WatchDog_V1 latest
commit `595ede33`; path rewrites only; copy whole, prune later; cuRobo `v0.7.8`,
same UR5e xrdf; `planner.backend: moveit`; halt = bridge cancel, no hold (v1 q6);
gripper left alone on halt; `/recorder_rgb` is in the stage; Isaac 5.1 now; the
runner sets the WatchDog session dir per episode; scorers not copied; `agents/`
stays at the root.
