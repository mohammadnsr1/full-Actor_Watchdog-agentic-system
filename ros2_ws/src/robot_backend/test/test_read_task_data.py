"""read_task_data: the WatchDog reads what the executor was told about the task (2026-12-04),
inside the staged task data only, and nothing when no task data is set."""

from __future__ import annotations

import os

os.environ.setdefault("_ROBOT_BACKEND_MCP_VENV_READY", "1")

import robot_backend.mcp_servers.watchdog_mcp_server as ws  # noqa: E402


def _tree(tmp_path):
    root = tmp_path / "data"
    (root / "tasks" / "t1").mkdir(parents=True)
    (root / "tasks" / "t1" / "task.yaml").write_text("task_id: t1\n" + "x" * 100)
    (tmp_path / "secret.txt").write_text("not yours")
    brief = tmp_path / "prompt.md"
    brief.write_text("# Platform brief\n")
    return root, brief


def test_lists_reads_and_slices(tmp_path, monkeypatch):
    root, brief = _tree(tmp_path)
    monkeypatch.setenv("WATCHDOG_TASK_DATA", str(root))
    monkeypatch.setenv("WATCHDOG_EXECUTOR_BRIEF", str(brief))
    listing = ws.read_task_data()
    assert [f["path"] for f in listing["files"]] == ["tasks/t1/task.yaml"] and listing["executor_brief"] is True
    r = ws.read_task_data("tasks/t1/task.yaml", offset=0, limit=10)
    assert r["text"] == "task_id: t" and r["more"] is True and r["total_chars"] == 112
    assert ws.read_task_data("executor_brief")["text"].startswith("# Platform brief")


def test_refuses_outside_the_tree_and_without_task_data(tmp_path, monkeypatch):
    root, _ = _tree(tmp_path)
    monkeypatch.setenv("WATCHDOG_TASK_DATA", str(root))
    out = ws.read_task_data("../secret.txt")
    assert "outside the task data" in str(out)
    monkeypatch.delenv("WATCHDOG_TASK_DATA")
    assert "WATCHDOG_TASK_DATA is unset" in str(ws.read_task_data())
