#!/usr/bin/env bash
# Launch one executor-baseline authoring session (docs/EXECUTOR_BASELINE.md, EB4).
#
# Usage: runner/run_baseline.sh [baseline|consult] [task_id]
#
# Like the labmate's setup: Claude Code --print in a container (docker/authoring/),
# the prompt as the first user message, MCP servers `kit` (the Kit bridge: run_python,
# files, lab__* verbs) and `platform` (check_delivery, evaluate_planner, submit_work,
# move_robot, robot_health), /app read-write, /app/evaluations and /data read-only.
#
#   executor/workspace/baseline/<session>/
#       app/            -> /app        artifact/ (starts as executor/planner_templates/baseline),
#                                     evaluations/ (written by the platform), report.md
#       data/           -> /data       the staged task view (tools/stage_task_data.py)
#       session/        -> /session    mcp.json, prompt.md
#   records/authoring/<session>/       (never the agent's)
#       transcript.jsonl         the executor agent's Claude Code stream-json, whole
#       mcp_calls_executor.jsonl its tool calls, one line each, written live (tools/agent_calls.py),
#                                in the format of the WatchDog's mcp_calls_watchdog.jsonl
#       events_executor.jsonl    evaluations, episodes, lab actions, refusals, consultations,
#                                the submission (executor/platform_mcp/session_events.py)
#       session.json  snapshots/  agent_config.json  platform.log  exit.json
#       watchdog_lab/            consult: the lab WatchDog agent's transcript, mcp_calls_watchdog.jsonl,
#                                events_watchdog.jsonl
#
# Ctrl-C stops the session cleanly (about 15-45 s): the container, then the lab WatchDog agent,
# then the platform server. Those run in their own process groups so that only the cleanup
# stops them, in that order.
#
# Needs: the cell up (Isaac playing with the command server and the bridge's lab_tools,
# sim_moveit_bringup), the executor agent's credentials (below: a subscription token from
# `claude setup-token`, or ANTHROPIC_API_KEY), the image (docker build ... -t cell-authoring),
# and docker access. MODEL=..., WALL_S=... override config/cell.yaml baseline.
set -euo pipefail
cd "$(dirname "$0")/.."
REPO="$(pwd)"
condition="${1:-baseline}"
task_id="${2:-fmb_assembly_2_flat_gen}"    # parts start in any orientation (2026-12-04); fmb_assembly_2 is plan-given's
case "$condition" in baseline|consult) ;; *) echo "condition must be baseline or consult" >&2; exit 1 ;; esac
# The executor agent's credentials. Subscription (preferred here): a long-lived token from
# `claude setup-token`, in CLAUDE_CODE_OAUTH_TOKEN or in $CLAUDE_TOKEN_FILE (default
# ~/.config/cell-authoring/oauth_token, chmod 600, never in the repo). Or an API key in
# ANTHROPIC_API_KEY. Never the host's own login: refreshing it inside the container could
# log the host (and the WatchDog agent) out. Only the kind is recorded, never the secret.
TOKEN_FILE="${CLAUDE_TOKEN_FILE:-$HOME/.config/cell-authoring/oauth_token}"
if [ -z "${CLAUDE_CODE_OAUTH_TOKEN:-}" ] && [ -f "$TOKEN_FILE" ]; then
  CLAUDE_CODE_OAUTH_TOKEN="$(tr -d '[:space:]' < "$TOKEN_FILE")"
fi
if [ -n "${CLAUDE_CODE_OAUTH_TOKEN:-}" ]; then AUTH=subscription; export CLAUDE_CODE_OAUTH_TOKEN; unset ANTHROPIC_API_KEY
elif [ -n "${ANTHROPIC_API_KEY:-}" ]; then AUTH=api_key
elif [ "${SHELL_ONLY:-0}" = 1 ]; then AUTH=none
else
  echo "no credentials for the executor agent: run 'claude setup-token' (subscription) and put the token in" >&2
  echo "  $TOKEN_FILE (mkdir -p, chmod 600), or export CLAUDE_CODE_OAUTH_TOKEN=..., or ANTHROPIC_API_KEY=..." >&2
  exit 1
fi

cfg() { python3 -c "import yaml,sys; print(yaml.safe_load(open('config/cell.yaml'))['baseline'][sys.argv[1]])" "$1"; }
IMAGE="$(cfg image)"; PLATFORM_MCP="$(cfg platform_mcp)"; KIT_PORT="$(cfg kit_bridge_port)"
KIT_GW="$(cfg kit_gateway)"; KIT_MCP_PATH="$(cfg kit_mcp_path)"
net() { python3 -c "import yaml,sys; print(yaml.safe_load(open('config/cell.yaml'))['baseline']['network'][sys.argv[1]])" "$1"; }
NET="$(net name)"; SUBNET="$(net subnet)"; GW="$(net gateway)"

# The container's own network (created once): the host is its gateway, nothing else of the host
# is reachable, and the host's loopback-only services (Kit bridge, command server) are not at all.
if ! docker network inspect "$NET" >/dev/null 2>&1; then
  docker network create --driver bridge --subnet "$SUBNET" --gateway "$GW" "$NET" >/dev/null
fi
ip -4 addr | grep -q "inet $GW/" || { echo "the host has no address $GW: docker network $NET is not up" >&2; exit 1; }
# No internet for the executor agent (Mohammad, 2026-12-04): the network forwards nothing past the
# host (a DOCKER-USER rule, checked before the session) and Claude Code reaches the model API only
# through the allowlisting egress proxy on the gateway (executor/platform_mcp/egress_proxy.py).
egress() { python3 -c "import yaml,sys; e = yaml.safe_load(open('config/cell.yaml'))['baseline']['egress']; v = e[sys.argv[1]]; print(' '.join(v) if isinstance(v, list) else v)" "$1"; }
EGRESS="$(egress proxy)"; EGRESS_ALLOW="$(egress allow)"
case "$EGRESS" in "$GW":*) ;; *) echo "config/cell.yaml baseline.egress.proxy must listen on $GW" >&2; exit 1 ;; esac
case "$PLATFORM_MCP $KIT_GW" in *127.0.0.1*|*localhost*)
  echo "config/cell.yaml baseline: platform_mcp and kit_gateway must listen on $GW, not loopback" >&2; exit 1 ;; esac
MODEL="${MODEL:-$(cfg model)}"; WALL_S="${WALL_S:-$(cfg wall_s)}"; BUDGET="$(cfg budget_episodes)"; RO="$(cfg read_only_root)"

session="${task_id}-${condition}-$(date -u +%Y%m%dT%H%M%SZ)"
root="$REPO/executor/workspace/baseline/$session"
records="$REPO/records/authoring/$session"
mkdir -p "$root/app/evaluations" "$root/session" "$records"
cp -rL executor/planner_templates/baseline "$root/app/artifact"
python3 tools/make_task_data.py --check || { echo "task_data/ is stale: python3 tools/make_task_data.py" >&2; exit 1; }
python3 tools/stage_task_data.py "$root/data" --task "$task_id" > "$records/staged.json"
# The task's cell layout (config/layouts/fmb_assembly_2/<name>.yaml) and opening seed, from its record.
read -r TASK_LAYOUT OPENING_SEED < <(python3 -c "import sys, yaml; l = (yaml.safe_load(open(sys.argv[1])) or {}).get('layouts') or {}; print(l.get('cell_layout') or 'nominal', int(l.get('opening_seed') or 0))" "$root/data/tasks/$task_id/task.yaml")
# The planner side's config, as the container sees it at /opt/cell/repo/config (no WatchDog files).
mkdir -p "$root/cellroot/config/platforms" "$root/cellroot/config/cameras" "$root/cellroot/config/parts"
cp config/cell.yaml "$root/cellroot/config/"
cp config/platforms/sim.yaml "$root/cellroot/config/platforms/"
cp config/cameras/sim.yaml "$root/cellroot/config/cameras/"
cp config/parts/executor_parts.yaml "$root/cellroot/config/parts/"

# The prompt: platform + assembly (+ consult) layers (EB5), budget substituted.
layers=(executor/prompts/baseline/platform.md executor/prompts/baseline/assembly.md)
[ "$condition" = consult ] && layers+=(executor/prompts/baseline/consult.md)
for f in "${layers[@]}"; do [ -f "$f" ] || { echo "$f missing (EB5)" >&2; exit 1; }; done
python3 - "$BUDGET" "$task_id" "${layers[@]}" > "$root/session/prompt.md" <<'PY'
import sys
budget, task_id, files = sys.argv[1], sys.argv[2], sys.argv[3:]
text = "\n\n".join(open(f).read().strip() for f in files) + "\n"
print(text.replace("{evaluation_budget_episodes}", budget).replace("{task_id}", task_id), end="")
PY
cat > "$root/session/mcp.json" <<JSON
{"mcpServers": {
  "kit": {"type": "http", "url": "http://$KIT_GW/mcp"},
  "platform": {"type": "http", "url": "http://$PLATFORM_MCP/mcp"}
}}
JSON

# The platform MCP server, host side, for this session only.
set +u      # the ROS setup scripts and the venv read unset variables
source /opt/ros/jazzy/setup.bash; source ros2_ws/install/setup.bash; source ros2_ws/.venv/bin/activate
set -u
# No seat frames on Isaac's TF while the executor agent works (Mohammad, 2026-11-30: they stay
# in the stage for plan-given runs only); evaluation episodes set them again per episode.
if [ "${SHELL_ONLY:-0}" != 1 ]; then
  python - <<'PY' || { echo "could not switch the placement frames off: restart the cell command server (start_in_script_editor.py) if it predates placement_frames" >&2; exit 1; }
import sys, yaml
from cell_backend_sim.scene import CommandServerClient
scene = yaml.safe_load(open("config/platforms/sim.yaml"))["scene"]
r = CommandServerClient(str(scene.get("host", "127.0.0.1")), int(scene["port"]), timeout_s=10.0).call("placement_frames", publish=False)
print(f"placement frames off: hidden {r.get('hidden')}" if r.get("ok") else f"placement_frames: {r}", file=sys.stderr)
sys.exit(0 if r.get("ok") else 1)
PY
  # The planning world back to the baseline before the executor agent's lab (planner_check.py).
  python - <<'PY' || { echo "the planning service did not answer reset_world: is the bringup (or its supervisor) up?" >&2; exit 1; }
import sys, yaml, rclpy
from rclpy.node import Node
from cell_platform_interfaces.platform_config import load_platform_config
from runner.episode_runner.planner_check import ready_planner
rclpy.init(); node = Node("baseline_planner_reset")
import threading; threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()
r = ready_planner(node, load_platform_config("sim"), yaml.safe_load(open("config/cell.yaml")), budget_s=60.0)
print(f"planner reset: {'ok' if r['ok'] else r.get('last_error')} ({r.get('backend')})", file=sys.stderr)
sys.exit(0 if r["ok"] else 1)
PY
  # The cell in the task's opening arrangement (task.yaml layouts.opening_seed) before the executor
  # agent starts: "the cell starts in the task's declared layout" (its platform brief).
  python - "$TASK_LAYOUT" "$OPENING_SEED" <<'PY' || { echo "could not put the cell into the task's opening layout" >&2; exit 1; }
import json, sys, yaml
from cell_backend_sim.scene import CommandServerClient
scene = yaml.safe_load(open("config/platforms/sim.yaml"))["scene"]
r = CommandServerClient(str(scene.get("host", "127.0.0.1")), int(scene["port"]), timeout_s=90.0).call(
    "lab_reset_scene", assembly="fmb_assembly_2", layout=sys.argv[1], seed=int(sys.argv[2]))
print(f"opening layout {sys.argv[1]} seed {sys.argv[2]}: {'ok' if r.get('ok') else json.dumps(r)[:600]}", file=sys.stderr)
sys.exit(0 if r.get("ok") else 1)
PY
fi
PLATFORM_SESSION_DIR="$root/app" PLATFORM_RECORD_DIR="$records" PLATFORM_CONDITION="$condition" \
PLATFORM_TASK="$root/data/tasks/$task_id/task.yaml" PLATFORM_BUDGET="$BUDGET" CELL_REPO_ROOT="$REPO" \
PLATFORM_EXECUTOR_BRIEF="$root/session/prompt.md" \
OMNI_KIT_MCP_PORT="$KIT_PORT" KIT_MCP_NAMESPACE=lab KIT_MCP_PATH="$KIT_MCP_PATH" KIT_LAB_LAYOUT="$TASK_LAYOUT" \
    setsid python executor/platform_mcp/server.py --http "$PLATFORM_MCP" --kit-http "$KIT_GW" > "$records/platform.log" 2>&1 &
platform_pid=$!
setsid python3 executor/platform_mcp/egress_proxy.py --listen "$EGRESS" --allow $EGRESS_ALLOW --log "$records/egress.jsonl" \
    > /dev/null 2>&1 &
egress_pid=$!
sleep 1
# From inside the image, on the session's network: a direct connection out must fail, and the
# proxy must open a tunnel to the model API and refuse anything else.
if ! docker run --rm --network "$NET" --cap-drop ALL --entrypoint python3 "$IMAGE" - "$EGRESS" <<'PY'
import socket, sys
host, port = sys.argv[1].rsplit(":", 1)
try:
    socket.create_connection(("1.1.1.1", 443), 4).close()
    print("egress check: the container reaches the internet directly (1.1.1.1:443)", file=sys.stderr)
    sys.exit(2)
except OSError:
    pass
def connect(target):
    s = socket.create_connection((host, int(port)), 5)
    s.sendall(f"CONNECT {target} HTTP/1.1\r\nHost: {target}\r\n\r\n".encode())
    line = s.recv(200).split(b"\r\n", 1)[0].decode("latin-1"); s.close()
    return line
ok, other = connect("api.anthropic.com:443"), connect("example.com:443")
print(f"egress check: model API -> {ok!r}; example.com -> {other!r}", file=sys.stderr)
sys.exit(0 if " 200 " in ok + " " and " 403 " in other + " " else 3)
PY
then
  echo "the executor agent's container must reach nothing but the model API. Once per boot (as root):" >&2
  echo "  sudo iptables -I DOCKER-USER -s $SUBNET ! -d $SUBNET -j REJECT --reject-with icmp-net-prohibited" >&2
  echo "  (traffic to the host itself, $GW, is not forwarded and stays allowed)" >&2
  kill "$egress_pid" "$platform_pid" 2>/dev/null || true      # the cleanup trap is not set yet
  exit 1
fi
watchdog_pid=""
container=""
docker_pid=""
calls_pid=""
rc=""
stop_pid() {    # stop_pid PID NAME SECONDS: TERM, wait, then KILL
  kill -0 "$1" 2>/dev/null || return 0
  kill "$1" 2>/dev/null || true
  for _ in $(seq "$3"); do kill -0 "$1" 2>/dev/null || return 0; sleep 1; done
  echo "  $2 did not stop in $3 s: killed" >&2; kill -9 "$1" 2>/dev/null || true
}
cleanup() {
  trap - EXIT; trap '' INT TERM            # a second Ctrl-C must not cut the cleanup short
  set +e                                   # nothing in the cleanup may end it early (the wall-time
                                           # path arrives here with set -e back on)
  echo "stopping session $session" >&2
  if [ -n "$container" ] && docker ps -q --filter "name=^$container\$" | grep -q .; then
    echo "  the executor agent's container (up to 10 s)" >&2
    docker stop -t 10 "$container" >/dev/null 2>&1 || true
  fi
  if [ -n "$docker_pid" ]; then wait "$docker_pid" 2>/dev/null; rc="${rc:-$?}"; fi
  if [ -n "$calls_pid" ]; then stop_pid "$calls_pid" "the call-log follower" 5; fi
  if [ -n "$watchdog_pid" ] && kill -0 "$watchdog_pid" 2>/dev/null; then
    echo "  the lab WatchDog agent: authoring_session_end, then up to 30 s to finish" >&2
    timeout 15 ros2 topic pub --once /cell/watchdog_notices cell_planner_msgs/msg/WatchdogNotice \
      "{kind: episode_end, detail: 'authoring_session_end: $session'}" >/dev/null 2>&1 || true
    for _ in $(seq 30); do kill -0 "$watchdog_pid" 2>/dev/null || break; sleep 1; done
    stop_pid "$watchdog_pid" "the lab WatchDog agent" 5
  fi
  echo "  the platform server" >&2
  stop_pid "$platform_pid" "the platform server" 10
  [ -n "${egress_pid:-}" ] && stop_pid "$egress_pid" "the egress proxy" 5
  echo "{\"container_exit\": ${rc:-null}, \"interrupted\": ${interrupted:-false}}" > "$records/exit.json"
  echo "session $session ended (container exit ${rc:-?}); records in $records" >&2
}
interrupted=false
trap cleanup EXIT
trap 'interrupted=true; echo "interrupted: stopping the session" >&2; exit 130' INT TERM
for hp in "$PLATFORM_MCP" "$KIT_GW"; do
  for _ in $(seq 50); do (echo > "/dev/tcp/${hp%:*}/${hp#*:}") 2>/dev/null && break; sleep 0.2; done
done

# consult: the standing lab WatchDog (EB7), host side, for the whole session.
if [ "$condition" = consult ]; then
  mkdir -p "$records/watchdog_lab"
  WD_MODEL="$(python3 -c "import json; print(json.load(open('config/settings/watchdog.settings.json')).get('model',''))")"
  # The WatchDog agent knows what the executor agent knows about the task (its task data and its
  # brief, read through read_task_data), never its plan (Mohammad, 2026-12-04).
  WATCHDOG_SESSION_DIR="$records/watchdog_lab" CELL_WATCHDOG_CONSULT=1 WATCHDOG_LAB_MODE=1 \
  WATCHDOG_TASK_DATA="$root/data" WATCHDOG_EXECUTOR_BRIEF="$root/session/prompt.md" \
    setsid claude -p 'Call get_rendered_task(part="system_prompt") and then get_rendered_task(part="task"). Load system_prompt as your standing instructions and task as your opening task, then begin your role.' \
      --mcp-config config/mcp/watchdog.lab.mcp.json --strict-mcp-config \
      --settings config/settings/watchdog.settings.json --output-format stream-json --verbose \
      ${WD_MODEL:+--model "$WD_MODEL"} > "$records/watchdog_lab/transcript.jsonl" 2>&1 &
  watchdog_pid=$!
fi

python3 - "$records/agent_config.json" <<PY
import json, sys
json.dump({"session": "$session", "condition": "$condition", "task": "$task_id", "model": "$MODEL", "image": "$IMAGE", "auth": "$AUTH",
           "wall_s": $WALL_S, "budget_episodes": $BUDGET, "platform_mcp": "$PLATFORM_MCP", "kit_bridge_port": $KIT_PORT},
          open(sys.argv[1], "w"), indent=2)
PY

ro_args=()
if [ "$RO" = "True" ]; then
  ro_args=(--read-only --tmpfs /tmp --tmpfs /home/agent/.claude-session --tmpfs /home/agent/.cache --tmpfs /home/agent/.local/state)
fi
echo "session $session: /app = $root/app" >&2
echo "  watch the executor agent: tail -f $records/mcp_calls_executor.jsonl $records/events_executor.jsonl" >&2
set +e
# --init: a real PID 1 (tini) that passes signals on; claude as PID 1 would ignore Ctrl-C and
# SIGTERM. A name, so the cleanup can stop the container whatever interrupted the launcher.
container="authoring-$session"
docker_args=(--rm --init --name "$container" --network "$NET" --cap-drop ALL --security-opt no-new-privileges "${ro_args[@]}"
    -v "$root/app:/app:rw" -v "$root/app/evaluations:/app/evaluations:ro" -v "$root/data:/data:ro"
    -v "$root/session:/session:ro" -v "$root/cellroot:/opt/cell/repo:ro"
    -v "$REPO/ros2_ws/install/cell_planner_msgs:/opt/cell/cell_planner_msgs:ro"
    -v "$REPO/ros2_ws/install/cell_platform_interfaces:/opt/cell/cell_platform_interfaces:ro"
    -v "$REPO/ros2_ws/install/cell_backend_sim:/opt/cell/cell_backend_sim:ro"
    -v "$REPO/ros2_ws/install/isaac_trajectory_bridge:/opt/cell/isaac_trajectory_bridge:ro"
    -v "$(ls -d "$REPO"/ros2_ws/install/robot_backend/lib/python3*/site-packages/robot_backend/utils):/opt/cell/py/robot_backend/utils:ro"
    -e ANTHROPIC_API_KEY -e CLAUDE_CODE_OAUTH_TOKEN -e MODEL="$MODEL" -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e CELL_TASK_DATA=/data
    -e ROS_HOME=/tmp/ros -e ROS_LOG_DIR=/tmp/ros/log      # the root filesystem is read-only; /tmp is tmpfs
    -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4   # Fast DDS: no shared memory across the container's own /dev/shm
    -e ROS_STATIC_PEERS="$GW"              # discovery by unicast to the host across the Docker bridge
    -e HTTPS_PROXY="http://$EGRESS" -e https_proxy="http://$EGRESS" -e HTTP_PROXY="http://$EGRESS" -e http_proxy="http://$EGRESS"
    -e NO_PROXY="$GW,localhost,127.0.0.1" -e no_proxy="$GW,localhost,127.0.0.1"   # the model API through the egress proxy only
    -e CLAUDE_CODE_DISABLE_NONESSENTIAL_TRAFFIC=1 -e DISABLE_AUTOUPDATER=1 -e DISABLE_TELEMETRY=1 -e DISABLE_ERROR_REPORTING=1)
if [ "${SHELL_ONLY:-0}" = 1 ]; then       # a shell in the container with every mount, no agent (checks)
    docker run -it "${docker_args[@]}" "$IMAGE" shell
    exit 0
fi
# In the background with a wait: bash runs the Ctrl-C trap only once its foreground command
# returns, and timeout puts docker in a process group of its own, which Ctrl-C never reaches.
: > "$records/transcript.jsonl"
timeout --signal=INT --kill-after=30 "$WALL_S" docker run "${docker_args[@]}" "$IMAGE" > "$records/transcript.jsonl" &
docker_pid=$!
setsid python3 tools/agent_calls.py "$records/transcript.jsonl" "$records/mcp_calls_executor.jsonl" \
    --follow --while-pid "$docker_pid" > /dev/null 2>&1 &
calls_pid=$!
wait "$docker_pid"
rc=$?
set -e
