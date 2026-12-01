"""The planner's side of an episode reset (24/7 sim runs).

    ready_planner(node, platform, cell, cb, budget_s=90)

After the scene is reset in Isaac, the planning service (MoveIt or cuRobo) is reset too and
must prove it plans again before the planner under test starts:

    reset_world   <planning ns>/reset_world (std_srvs/Trigger): nothing attached, no collision
                  object but the bringup's own (cell_planning_service/scene_reset.py)
    probe         <planning ns>/plan_to_joints to the platform's home pose from the current
                  state (the reset homed the arm): a real plan through the backend

Both are retried until budget_s: when the bringup supervisor (runner/supervisor/
bringup_supervisor.py) is restarting the bringup after a sim-time jump, the services come
back within a minute. Returns a record for the verdict; ok False means the episode must
not start (the runner marks it invalid).
"""
from __future__ import annotations

import json
import threading
import time
from typing import Any


def _call(client: Any, request: Any, timeout_s: float) -> Any | None:
    if not client.wait_for_service(timeout_sec=min(5.0, timeout_s)):
        return None
    future = client.call_async(request)
    done = threading.Event()
    future.add_done_callback(lambda _f: done.set())
    if not done.wait(timeout_s):
        return None
    return future.result() if future.exception() is None else None


def ready_planner(node: Any, platform: Any, cell: dict[str, Any], cb: Any = None, budget_s: float = 90.0) -> dict[str, Any]:
    from std_srvs.srv import Trigger

    from cell_planner_msgs.srv import PlanToJoints

    planner = cell.get("planner") or {}
    ns = str(planner.get("service_namespace") or platform.service("planning_namespace")).rstrip("/")
    kw = {"callback_group": cb} if cb is not None else {}
    reset = node.create_client(Trigger, f"{ns}/reset_world", **kw)
    plan = node.create_client(PlanToJoints, f"{ns}/plan_to_joints", **kw)
    home = dict(platform.get_optional("scene", "home_joint_positions", default={}) or {})
    out: dict[str, Any] = {"backend": str(planner.get("backend", "")), "namespace": ns, "attempts": 0, "ok": False}
    started = time.monotonic()
    while time.monotonic() - started < budget_s:
        out["attempts"] += 1
        r = _call(reset, Trigger.Request(), 30.0)
        if r is None:
            out["last_error"] = f"{ns}/reset_world did not answer"
            time.sleep(5.0)
            continue
        try:
            out["reset_world"] = json.loads(r.message)
        except ValueError:
            out["reset_world"] = r.message
        if not r.success:
            out["last_error"] = f"reset_world failed: {r.message[:300]}"
            time.sleep(5.0)
            continue
        req = PlanToJoints.Request()
        req.planning_group = str(platform.get("motion", "planning_group"))
        req.joint_names = list(home)
        req.joint_positions = [float(v) for v in home.values()]
        req.max_velocity_scaling = req.max_acceleration_scaling = 0.2
        t0 = time.monotonic()
        p = _call(plan, req, 60.0)
        if p is None or not p.ok:
            out["last_error"] = ("plan_to_joints did not answer" if p is None
                                 else f"probe plan failed: {p.report.failure_code} {p.report.failure_reason}"[:300])
            time.sleep(5.0)
            continue
        out.update(ok=True, probe_plan_s=round(time.monotonic() - t0, 3), probe_points=len(p.trajectory.points),
                   waited_s=round(time.monotonic() - started, 1))
        out.pop("last_error", None)
        return out
    out["waited_s"] = round(time.monotonic() - started, 1)
    return out
