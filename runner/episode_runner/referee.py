"""The referee's checks beyond the part poses (2026-12-04, Mohammad: as the labmate's referee).

After the planner returns, an episode passes only if, besides every part seated (checker.py):

    at_rest         the parts come to rest, on the sim clock: every acceptance part under
                    linear_m_s and angular_rad_s over window_s with min_samples (the labmate's
                    task.yaml referee.at_rest: 0.002 m/s, 0.02 rad/s, 1 s, 5 samples), waited for up
                    to max_wait_sim_s. The verdict's poses are read after this.
    released        no part is held: no finger pad touches a part (the command server's active pad
                    contacts) when the poses are judged.
    self_collision  the robot never touched itself during the episode: the joint states recorded
                    while the planner ran, every step_rad of motion, checked with MoveIt's
                    /check_state_validity (the robot's collision meshes, the SRDF's allowed pairs);
                    only robot-link against robot-link counts, and not two gripper links against
                    each other (the RG2's fingers meet when it closes on nothing). PhysX cannot tell:
                    self-collision is off on the arm's articulation, so the arm passes through itself.

A check that cannot run (no command server answer, pad contacts off, no move_group) makes the
episode invalid, never a pass. Thresholds: config/cell.yaml `referee`.
"""

from __future__ import annotations

import importlib.util
import threading
import time
from pathlib import Path
from typing import Any, Callable

REPO = Path(__file__).resolve().parents[2]
ROBOT_LINK = 0          # moveit_msgs/ContactInformation body types
SATURATED = 10          # move_group's state validation asks FCL for at most 10 contacts per state
DEFAULTS = {
    "at_rest": {"window_s": 1.0, "linear_m_s": 0.002, "angular_rad_s": 0.02, "min_samples": 5,
                "sample_hz": 12.0, "max_wait_sim_s": 10.0, "max_wait_wall_s": 90.0},
    "released": {"required": True},
    "self_collision": {"required": True, "step_rad": 0.01, "ignore_within_prefix": ["onrobot_rg2_"],
                       "max_states": 8000, "service_timeout_s": 5.0},
}


def config(cell: dict[str, Any]) -> dict[str, Any]:
    ref = cell.get("referee") or {}
    return {k: {**v, **(ref.get(k) or {})} for k, v in DEFAULTS.items()}


def _lab():
    """isaac/cell_command_server/lab.py's PoseHistory and at_rest (pure Python, no Kit)."""
    spec = importlib.util.spec_from_file_location("_cell_lab", REPO / "isaac" / "cell_command_server" / "lab.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def wait_until_at_rest(report_poses: Callable[[], dict[str, Any]], ids: list[str], rule: dict[str, Any],
                       sleep: Callable[[float], None] = time.sleep) -> dict[str, Any]:
    """Sample report_poses() (the command server: {sim_time_s, poses}) until every id is at rest
    under `rule`, or the sim / wall cap passes. Returns the lab's at_rest record plus the wait."""
    lab = _lab()
    hist = lab.PoseHistory(keep_s=max(3.0, 2.0 * float(rule["window_s"])))
    t0_wall = time.monotonic()
    t0_sim = last = None
    period = 1.0 / float(rule.get("sample_hz", 12.0))
    while True:
        r = report_poses() or {}
        t = r.get("sim_time_s")
        poses = r.get("poses") or {}
        if t is not None:
            t0_sim = t if t0_sim is None else t0_sim
            hist.add(float(t), {i: poses[i] for i in ids if i in poses and "position" in poses[i]})
            last = lab.at_rest(hist, ids, float(rule["window_s"]), float(rule["linear_m_s"]),
                               float(rule["angular_rad_s"]), int(rule["min_samples"]))
            if last["at_rest"]:
                break
            if float(t) - t0_sim >= float(rule["max_wait_sim_s"]):
                break
        if time.monotonic() - t0_wall >= float(rule["max_wait_wall_s"]):
            break
        sleep(period)
    out = dict(last or {"at_rest": False, "objects": {}, "reason": "no pose report with sim time"})
    out["waited_sim_s"] = round(float(t) - t0_sim, 3) if (t0_sim is not None and t is not None) else None
    out["waited_wall_s"] = round(time.monotonic() - t0_wall, 3)
    return out


def held_parts(active: list[dict[str, Any]], part_prims: dict[str, str]) -> list[dict[str, Any]]:
    """Active pad contacts whose other body is a part (its prim or below it)."""
    out = []
    for a in active or []:
        body = str(a.get("body", ""))
        for pid, prim in part_prims.items():
            if body == prim or body.startswith(prim + "/"):
                out.append({"part": pid, "pad": a.get("pad"), "body": body})
    return out


def released(contacts_poll: Callable[[], dict[str, Any]], part_prims: dict[str, str]) -> dict[str, Any]:
    r = contacts_poll() or {}
    if not r.get("ok") or not r.get("enabled"):
        return {"ok": None, "reason": "pad contact reports are off on the command server (is pad_contacts_relay up?)",
                "response": {k: r.get(k) for k in ("ok", "enabled", "error")}}
    held = held_parts(r.get("active") or [], part_prims)
    return {"ok": not held, "held": held}


class JointSampler:
    """Joint states while armed, kept every step_rad of motion (max over joints) and the last one."""

    def __init__(self, node: Any, topic: str, step_rad: float, callback_group: Any = None) -> None:
        from sensor_msgs.msg import JointState

        self.step = float(step_rad)
        self._armed = False
        self._lock = threading.Lock()
        self.samples: list[tuple[float, list[str], list[float]]] = []
        self.seen = 0
        self._last: tuple[float, list[str], list[float]] | None = None
        node.create_subscription(JointState, topic, self._on, 50, callback_group=callback_group)

    def arm(self, on: bool = True) -> None:
        with self._lock:
            self._armed = on
            if not on and self._last is not None and (not self.samples or self.samples[-1] is not self._last):
                self.samples.append(self._last)

    def _on(self, msg: Any) -> None:
        with self._lock:
            if not self._armed or not msg.name:
                return
            s = (msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9, list(msg.name), [float(v) for v in msg.position])
            self.seen += 1
            self._last = s
            if not self.samples or keep(self.samples[-1], s, self.step):
                self.samples.append(s)


def keep(prev: tuple[float, list[str], list[float]], cur: tuple[float, list[str], list[float]], step: float) -> bool:
    a = dict(zip(prev[1], prev[2]))
    return any(abs(v - a.get(n, v)) >= step for n, v in zip(cur[1], cur[2])) or set(cur[1]) != set(prev[1])


def self_contacts(contacts: list[Any], ignore_within: list[str]) -> list[dict[str, Any]]:
    """ContactInformation[] -> the robot-link/robot-link pairs that count (not two links under one
    ignored prefix)."""
    out = []
    for c in contacts or []:
        if int(c.body_type_1) != ROBOT_LINK or int(c.body_type_2) != ROBOT_LINK:
            continue
        a, b = str(c.contact_body_1), str(c.contact_body_2)
        if any(a.startswith(p) and b.startswith(p) for p in ignore_within):
            continue
        out.append({"pair": "|".join(sorted((a, b))), "depth_m": float(c.depth)})
    return out


def self_collision(node: Any, service: str, samples: list[tuple[float, list[str], list[float]]],
                   rule: dict[str, Any]) -> dict[str, Any]:
    """Check every sample with MoveIt's state validity; robot-robot contacts only (self_contacts)."""
    from moveit_msgs.srv import GetStateValidity

    client = node.create_client(GetStateValidity, service)
    try:
        if not client.wait_for_service(timeout_sec=float(rule["service_timeout_s"])):
            return {"ok": None, "reason": f"{service} not available (is move_group up?)", "states": len(samples)}
        todo = samples[: int(rule["max_states"])]
        hits: dict[str, dict[str, Any]] = {}
        checked = saturated = 0
        for t, names, pos in todo:
            req = GetStateValidity.Request()
            req.robot_state.joint_state.name = names
            req.robot_state.joint_state.position = pos
            req.robot_state.is_diff = True
            done = threading.Event()
            fut = client.call_async(req)
            fut.add_done_callback(lambda _f: done.set())
            if not done.wait(float(rule["service_timeout_s"])) or fut.result() is None:
                return {"ok": None, "reason": f"{service} did not answer", "checked": checked, "states": len(todo)}
            checked += 1
            res = fut.result()
            found = self_contacts(res.contacts, list(rule.get("ignore_within_prefix") or []))
            if not found and len(res.contacts) >= SATURATED:
                saturated += 1          # move_group returns at most 10 contacts: world ones may hide a self one
            for c in found:
                h = hits.setdefault(c["pair"], {"first_sim_s": t, "states": 0, "max_depth_m": 0.0})
                h["states"] += 1
                h["max_depth_m"] = max(h["max_depth_m"], c["depth_m"])
        return {"ok": not hits, "checked": checked, "states": len(samples), "saturated_states": saturated,
                "truncated": len(samples) > len(todo), "pairs": hits}
    finally:
        node.destroy_client(client)
