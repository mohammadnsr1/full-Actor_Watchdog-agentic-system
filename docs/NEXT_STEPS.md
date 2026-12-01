# Next steps

Updated 2026-11-30 (evening). Current state and what to do next; kept current as we go.
How it fits together: `docs/ARCHITECTURE.md`. How we got here: `docs/PROGRESS.md`.
The executor-baseline plan and decisions: `docs/EXECUTOR_BASELINE.md`.

## Where we are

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

**G2. The consult session again** (costs tokens; ~20 min)
```bash
WALL_S=1200 runner/run_baseline.sh consult
```
In a second terminal, the executor agent and the lab WatchDog agent side by side:
```bash
S=$(ls -td records/authoring/*consult* | head -1)
tail -f $S/mcp_calls_executor.jsonl | jq -c '{t: .wall_time_iso[11:19], server, tool, ok, s: .elapsed_sec}'
tail -f $S/events_executor.jsonl | jq -c '{t: .wall_time_iso[11:19], event_type, payload}'
tail -f $S/watchdog_lab/mcp_calls_watchdog.jsonl | jq -c '{t: .wall_time_iso[11:19], tool, ok, s: .elapsed_sec}'
```
Expect: calls appear within a second of happening; `lab_action` events for `reset_scene`,
`set`, `restore`; the lab WatchDog agent calls `arm_custom_monitor` before its first
`wait_for_event`, and `watchdog_lab/events_watchdog.jsonl` is no longer empty; its waits
carry `lag`. **Press Ctrl-C after ~10 min**: the launcher prints the cleanup steps and
returns within about a minute; `docker ps` shows no `authoring-*` container, and
`ps aux | grep -E "platform_mcp|claude -p"` nothing of the session. Send me the folder name.

**H. The study tools on that session** (no cell needed for the first)
```bash
python3 tools/study_metrics.py records/authoring/<session>     # writes metrics.json there
python3 tools/run_panel.py records/authoring/<session>         # cell up; 9 episodes; needs a submission
python3 tools/study_summary.py                                 # records/study/summary.json
```

## After EB7: what is left on the sim side

1. **A session that reaches an evaluation** (G3): `WALL_S=7200` consult, to see
   `evaluate_planner` with the episode WatchDog agent, the lab WatchDog agent quiet in
   between, a submission, and H's panel on it.
2. **cuRobo on sim** (planned with MoveIt so far). Needs: the cuRobo environment
   (`ros2_ws/src/cell_planning_curobo/INSTALL.md` section 1, this machine's RTX A4500,
   driver 580), `planner.curobo.python`, and the RG2 collision spheres
   (`config/robot/rg2_collision_spheres.yaml` is empty; the backend refuses to start
   without them; can be fitted offline from the RG2 meshes). Then `planner.backend: curobo`,
   relaunch the bringup, and the plan-given template on seeds 0-2 against the MoveIt runs.
3. **Decisions before the study runs** (Open items below): the referee's bands, layout
   jitter for the panel seeds, camera1's placement frames in the baseline condition.
4. **The study**: full 8 h sessions, baseline and consult, a few each; `run_panel.py` on
   each submission; `study_summary.py`.
5. Not built: WatchDog session rotation for 8 h sessions (context growth); an egress
   allowlist for the container.

## Run on the cell

From the repo root, Isaac playing with the command server
(`isaac/cell_command_server/start_in_script_editor.py`) and `sim_moveit_bringup` up.

```bash
# the stage changed on disk -> reopen it (never save the open copy over it)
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
- The referee's bands (`watchdog_parts.yaml` tolerances, also told to the executor agent in
  `task.yaml`): 10-20 mm and 10 deg, against fmb1's own 1 mm / 1 deg, and different for
  the two identical U parts (u_brown 10 mm, u_orange 20 mm). A part stuck halfway into its
  slot can be within 20 mm of its seat.
- camera1's pose channel carries the `<part>_placement` frames in the baseline condition
  too (the labmate's channel has object frames only; the agent has the seats in the graph
  either way). Keep, or stop publishing them for baseline sessions.
- Layout jitter ranges per part (`config/layouts/fmb_assembly_2/nominal.yaml`;
  base1 stays 0), needed for the 9-seed panel.
- `place_u_brown` / `place_u_orange` keep a -0.5 mm `x` target offset tuned on the
  old frames (aims 0.5 mm off the exact seat).

Loose ends:
- The table has no physics material (labmate's 0.8/0.6); part-on-table friction ~0.65.
- The labmate's resolver composes STEP-frame features with centroid-frame placements
  (16.7 mm for Body1); check before the prompts point the agent at `frame()`/`locate()`.
- `run_python` (EB3) runs inside Kit on the host and can read host files
  (`docs/EXECUTOR_BASELINE.md` section 5).
- `cell_physical_events` emits approach/engage only against a part's own frame, so
  a swapped U part gets no `part_engaged_feature` (acceptance itself handles the swap).
- `line_green` `grasp_width_m: 0.03` against a 25.8 mm plateau (consider 0.026);
  MoveIt occasionally fails the `pick_inverted_u_yellow` pre-grasp plan (1 of 3).
- cuRobo: `cell_planning_curobo` written, not installed (`planner.curobo.python`);
  every episode so far planned with MoveIt.
- Plan-free sessions can read other plan-free sessions' planners; clear
  `executor/workspace/plan_free/` between sessions that must be independent.
- camera1: mount is a sim choice, FOV/resolution from memory; replace with the
  hand-eye calibration when it exists (`config/cameras/`).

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
