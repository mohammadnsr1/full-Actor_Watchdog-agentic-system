#!/usr/bin/env python3
"""The 9-seed panel of a submitted planner (EB8, decision 6 and 12).

    python3 tools/run_panel.py records/authoring/<session> [--seeds 1001 1002 ...]

Runs the session's submitted planner (records/authoring/<session>/snapshots/submitted)
once per panel seed (config/cell.yaml baseline.panel_seeds: seeds no evaluation used)
through the episode runner, from the session's own staged task data. In the `consult`
condition every panel episode has its WatchDog with consultations on (decision 12); in
`baseline` none. Writes records/study/<session>/panel.json (and the episodes under records/).
Needs the cell up; one episode at a time.
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import yaml

REPO = Path(__file__).resolve().parents[1]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("record_dir")
    ap.add_argument("--seeds", type=int, nargs="*")
    args = ap.parse_args()
    rec = Path(args.record_dir).resolve()
    cfg = json.loads((rec / "agent_config.json").read_text())
    planner = rec / "snapshots" / "submitted"
    if not planner.is_dir():
        print(f"{planner} missing: the session submitted nothing", file=sys.stderr)
        return 2
    session = cfg["session"]
    task = REPO / "executor" / "workspace" / "baseline" / session / "data" / "tasks" / cfg["task"] / "task.yaml"
    if not task.is_file():
        print(f"{task} missing: the session's staged task data is gone", file=sys.stderr)
        return 2
    cell = yaml.safe_load((REPO / "config" / "cell.yaml").read_text())
    seeds = args.seeds or list((cell.get("baseline") or {}).get("panel_seeds") or [])
    if not seeds:
        print("no panel seeds (config/cell.yaml baseline.panel_seeds)", file=sys.stderr)
        return 2
    consult = cfg.get("condition") == "consult"
    env = {k: v for k, v in os.environ.items() if not k.startswith(("PLATFORM_", "VIRTUAL_ENV"))}
    env["CELL_REPO_ROOT"] = str(REPO)
    if consult:
        env["CELL_WATCHDOG_CONSULT"] = "1"
        env["WATCHDOG_TASK_DATA"] = str(task.parents[2])           # what the executor agent knew (read_task_data)
        brief = task.parents[3] / "session" / "prompt.md"
        if brief.is_file():
            env["WATCHDOG_EXECUTOR_BRIEF"] = str(brief)
    out_dir = REPO / "records" / "study" / session
    out_dir.mkdir(parents=True, exist_ok=True)
    rows = []
    for seed in seeds:
        episode_id = f"{session}-panel-s{seed}"
        t0 = time.monotonic()
        rc = subprocess.run([str(REPO / "runner" / "episode_runner" / "run.sh"), "--planner", str(planner), "--task", str(task),
                             "--assembly", "fmb_assembly_2", "--seed", str(seed), "--episode-id", episode_id,
                             "--watchdog", "plan_blind" if consult else "none"], cwd=str(REPO), env=env).returncode
        v = REPO / "records" / episode_id / "verdict.json"
        verdict = json.loads(v.read_text()) if v.is_file() else {"outcome": "invalid"}
        rows.append({"seed": seed, "episode_id": episode_id, "outcome": verdict.get("outcome"), "runner_exit": rc,
                     "wall_s": round(time.monotonic() - t0, 1),
                     "parts_placed": (verdict.get("checker") or {}).get("parts_placed")})
        print(json.dumps(rows[-1]))
    valid = [r for r in rows if r["outcome"] != "invalid"]
    panel = {"session": session, "condition": cfg.get("condition"), "planner": str(planner),
             "ran_wall_time_iso": datetime.now(timezone.utc).isoformat(), "seeds": seeds, "episodes": rows,
             "passes": sum(r["outcome"] == "success" for r in valid), "valid": len(valid),
             "pass_rate": (sum(r["outcome"] == "success" for r in valid) / len(valid)) if valid else None}
    (out_dir / "panel.json").write_text(json.dumps(panel, indent=2))
    print(json.dumps({k: panel[k] for k in ("passes", "valid", "pass_rate")}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
