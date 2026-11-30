# Next steps

Updated 2026-11-30. Current state and what to do next; kept current as we go.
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

Built offline: the standing lab WatchDog, consultation requests and answers, notes on
every tool result, the host-side `kit` gateway with its policy. Rebuilt here:
`cell_planner_msgs` (new `WatchdogNotice.request_id`) and `robot_backend`. From the repo
root, the cell up as before.

**D2. The container's own network** — **passed 2026-11-30** (ROS across the bridge at 40 Hz, 9009/9010 refused, 9020/9021 open, model API reachable)
```bash
SHELL_ONLY=1 runner/run_baseline.sh baseline       # creates docker network cell-authoring once
```
Inside the container:
```bash
ros2 topic echo /joint_states --once | head -3            # a message: ROS crosses the bridge
ros2 topic hz /clock --window 50                          # about 40 Hz; Ctrl-C
(echo > /dev/tcp/127.0.0.1/9009) && echo OPEN || echo closed     # closed: the bridge is not the container's
(echo > /dev/tcp/172.30.57.1/9009) && echo OPEN || echo closed   # closed: Kit binds loopback only
(echo > /dev/tcp/172.30.57.1/9010) && echo OPEN || echo closed   # closed: the command server too
(echo > /dev/tcp/172.30.57.1/9020) && echo OPEN || echo closed   # OPEN: the platform server
(echo > /dev/tcp/172.30.57.1/9021) && echo OPEN || echo closed   # OPEN: the kit gateway
curl -sI https://api.anthropic.com | head -1                       # an HTTP status: the model API is reachable
exit
```
If the ROS lines stay silent: `sudo ufw status` on the host (a firewall dropping UDP from
the Docker bridge is the usual cause; allow `172.30.57.0/24`), and tell me what it says.

**E. Restart what changed**
1. Relaunch `sim_moveit_bringup` and re-run `start_in_script_editor.py` (the message
   changed; old nodes would drop the new field).
2. No image rebuild is needed: the container now reaches `kit` over HTTP on the host
   (9021), not through its own `kit-mcp`.

**F. The gateway and the platform together, no agent** (ROS + `ros2_ws/.venv` sourced)
```bash
PLATFORM_SESSION_DIR=$PWD/executor/workspace/baseline/_check/app PLATFORM_RECORD_DIR=$PWD/records/authoring/_check \
PLATFORM_CONDITION=consult OMNI_KIT_MCP_PORT=9009 KIT_MCP_NAMESPACE=lab \
  python executor/platform_mcp/server.py --http 127.0.0.1:9020 --kit-http 127.0.0.1:9021
```
In another terminal (ROS sourced), watch `ros2 topic echo /cell/consultation_requests`, then
```bash
python tools/kit_call.py 9021 lab__resolve '{"ref": "tcp"}'                 # a pose
python tools/kit_call.py 9021 run_python '{"code": "import subprocess"}'     # refused by the lab policy
python tools/kit_call.py 9021 get_file '{"path": "/etc/hostname"}'           # refused
python tools/kit_call.py 9020 request_consultation '{"topic": "test", "detail": "hello"}'
```
The request appears on the echo; `records/authoring/_check/kit_calls.jsonl` lists the three
kit calls with the two refusals. Then publish a fake answer and see it delivered once:
```bash
ros2 topic pub --once /cell/watchdog_notices cell_planner_msgs/msg/WatchdogNotice "{kind: consultation, detail: 'test answer', request_id: 'r1'}"
python tools/kit_call.py 9021 lab__resolve '{"ref": "tcp"}'      # ends with watchdog_notes: test answer
python tools/kit_call.py 9020 read_consultations '{}'            # the same note, index 0
python tools/kit_call.py 9021 lab__resolve '{"ref": "tcp"}'      # no notes now (delivered once)
```
Stop the server (Ctrl-C).

**G. A short consult session** (costs tokens: the executor agent and the lab WatchDog agent)
```bash
ANTHROPIC_API_KEY=... WALL_S=1200 runner/run_baseline.sh consult
```
In `records/authoring/<session>/`: `watchdog_lab/transcript.jsonl` shows the WatchDog
loading the lab task and waiting; `kit_calls.jsonl` the agent's kit calls; `transcript.jsonl`
the agent. If the agent calls `request_consultation`, the WatchDog's transcript shows a
`consultation_request` wake and an `issue_consultation` with that `request_id`, and the
agent's next tool result carries it in `watchdog_notes`. At the end the lab WatchDog stops
on `authoring_session_end`.

**H. The study tools on that session** (no cell needed for the first)
```bash
python3 tools/study_metrics.py records/authoring/<session>     # writes metrics.json there
python3 tools/run_panel.py records/authoring/<session>         # cell up; 9 episodes; needs a submission
python3 tools/study_summary.py                                 # records/study/summary.json
```
`metrics.json` should show the session's episodes, cost and tokens from the transcript, kit
calls, and the consultations requested and received.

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
