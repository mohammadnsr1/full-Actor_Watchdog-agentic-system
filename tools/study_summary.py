#!/usr/bin/env python3
"""The study's table (EB8): every authoring session's metrics and panel, by condition.

    python3 tools/study_summary.py            # writes records/study/summary.json, prints the table

Reads records/authoring/*/metrics.json (tools/study_metrics.py; recomputed when missing) and
records/study/<session>/panel.json (tools/run_panel.py). Per condition: runs, how many passed,
episodes to first pass (each run, median), wall time to first pass, agent and WatchDog cost,
consultations, panel pass rates.
"""
from __future__ import annotations

import json
import statistics
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import study_metrics  # noqa: E402


def _median(xs: list) -> float | None:
    xs = [x for x in xs if x is not None]
    return statistics.median(xs) if xs else None


def summary(repo: Path = REPO) -> dict:
    runs = []
    for d in sorted((repo / "records" / "authoring").glob("*")):
        if not (d / "agent_config.json").is_file():
            continue                                    # M7 sessions have no baseline config; a session
                                                        # without session.json never called the platform: unproven
        m = json.loads((d / "metrics.json").read_text()) if (d / "metrics.json").is_file() else study_metrics.metrics(d, repo)
        p = repo / "records" / "study" / m["session"] / "panel.json"
        m["panel"] = json.loads(p.read_text()) if p.is_file() else None
        runs.append(m)
    by: dict[str, dict] = {}
    for cond in sorted({r["condition"] for r in runs if r.get("condition")}):
        rs = [r for r in runs if r["condition"] == cond]
        by[cond] = {
            "runs": len(rs), "passed": sum(r["status"] == "passed" for r in rs),
            "unproven": sum(r["status"] == "unproven" for r in rs),
            "episodes_to_first_pass": [r["episodes_to_first_pass"] for r in rs],
            "median_episodes_to_first_pass": _median([r["episodes_to_first_pass"] for r in rs]),
            "median_wall_s_to_first_pass": _median([r["wall_s_to_first_pass"] for r in rs]),
            "agent_cost_usd": [r["agent"].get("cost_usd") for r in rs],
            "watchdog_cost_usd": [((r["watchdog"]["lab"].get("cost_usd") or 0) + (r["watchdog"]["episodes"].get("cost_usd") or 0)) or None for r in rs],
            "consultations_received": [r["consultations"]["received"] for r in rs],
            "panel_pass_rates": [(r["panel"] or {}).get("pass_rate") for r in rs],
        }
    return {"by_condition": by, "runs": runs}


def main() -> int:
    s = summary()
    out = REPO / "records" / "study" / "summary.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(s, indent=2))
    for cond, row in s["by_condition"].items():
        print(f"{cond:9s} runs {row['runs']}  passed {row['passed']}  episodes-to-pass {row['episodes_to_first_pass']}"
              f"  median {row['median_episodes_to_first_pass']}  panel {row['panel_pass_rates']}")
    print(f"wrote {out.relative_to(REPO)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
