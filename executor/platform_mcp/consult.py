"""The consultation channel of the baseline's `consult` condition (EB7), host side.

    Board            consultations the WatchDog published (topics.watchdog_notices, kind
                     consultation) and a delivery cursor: every `platform` and `kit` tool
                     result carries the ones not yet delivered as `watchdog_notes`, and
                     read_consultations returns them on demand
    request()        the agent asks (topics.consultation_requests, std_msgs/String JSON);
                     the WatchDog's answer is a consultation carrying the request_id
    lab_event()      evaluation start/end and other declared lab actions on topics.lab_events

The ROS side is a small node of its own (attach()); the Board's bookkeeping is pure.
In the `baseline` condition nothing is attached and every note list is empty.
"""

from __future__ import annotations

import json
import threading
import uuid
from datetime import datetime, timezone
from typing import Any

from session_events import EVENTS


def _utc() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f") + "Z"


class Board:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.notes: list[dict[str, Any]] = []
        self.delivered = 0
        self.requests: list[dict[str, Any]] = []
        self._pub_req: Any = None
        self._pub_lab: Any = None
        self._String: Any = None
        self.enabled = False          # requests, receipts and deliveries go to events_executor.jsonl (EVENTS)

    # -- pure bookkeeping ----------------------------------------------------------
    def add(self, part: str, text: str, measurements_json: str, request_id: str, wall_time_iso: str) -> None:
        try:
            measurements = json.loads(measurements_json) if measurements_json else {}
        except ValueError:
            measurements = {}
        note = {"index": len(self.notes), "part": part or None, "text": text, "measurements": measurements,
                "request_id": request_id or None, "wall_time_iso": wall_time_iso}
        with self.lock:
            note["index"] = len(self.notes)
            self.notes.append(note)
        EVENTS.emit("consultation_received", **note)

    def undelivered(self, via: str = "") -> list[dict[str, Any]]:
        """Notes since the last call (and mark them delivered with the result of tool `via`)."""
        with self.lock:
            out = self.notes[self.delivered:]
            self.delivered = len(self.notes)
        if out:
            EVENTS.emit("consultation_delivered", indices=[n["index"] for n in out], via=via)
        return [dict(n) for n in out]

    def since(self, index: int = 0) -> list[dict[str, Any]]:
        with self.lock:
            return [dict(n) for n in self.notes[max(0, int(index)):]]

    def attach_notes(self, result: Any, via: str = "") -> Any:
        """A tool result with the undelivered notes added (dict results only)."""
        if not self.enabled or not isinstance(result, dict):
            return result
        notes = self.undelivered(via)
        return {**result, "watchdog_notes": notes} if notes else result

    # -- ROS ---------------------------------------------------------------------------
    def attach(self, platform_name: str = "sim") -> None:
        """Start a node: subscribe the notices, publishers for requests and lab events."""
        import rclpy
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from std_msgs.msg import String

        from cell_planner_msgs.msg import WatchdogNotice
        from cell_platform_interfaces.platform_config import load_platform_config

        if not rclpy.ok():
            rclpy.init(args=None)
        plat = load_platform_config(platform_name)
        self.node = Node("platform_consult")
        self._String = String

        def on_notice(msg: Any) -> None:
            if msg.kind == "consultation":
                self.add(msg.part, msg.detail, msg.measurements_json, getattr(msg, "request_id", ""), msg.wall_time_iso)

        self.node.create_subscription(WatchdogNotice, plat.topic("watchdog_notices"), on_notice, 50)
        self._pub_req = self.node.create_publisher(String, plat.topic("consultation_requests"), 10)
        lab = str(plat.get_optional("topics", "lab_events", default="") or "")
        self._pub_lab = self.node.create_publisher(String, lab, 10) if lab else None
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, name="platform_consult", daemon=True).start()
        self.enabled = True

    def request(self, topic: str, detail: str, part: str = "", plan: str = "", source: str = "authoring_agent") -> dict[str, Any]:
        if not self.enabled or self._pub_req is None:
            return {"error": "consultations are off in this session's condition"}
        request_id = uuid.uuid4().hex[:12]
        payload = {"request_id": request_id, "topic": str(topic)[:200], "detail": str(detail)[:4000], "part": str(part),
                   "plan": str(plan)[:8000], "from": source, "wall_time_iso": _utc()}
        self._pub_req.publish(self._String(data=json.dumps(payload, sort_keys=True)))
        with self.lock:
            self.requests.append(payload)
        EVENTS.emit("consultation_requested", **payload)
        return {"ok": True, "request_id": request_id,
                "note": "the answer arrives as a watchdog_note (or read_consultations) carrying this request_id"}

    def lab_event(self, kind: str, detail: dict[str, Any]) -> None:
        if self._pub_lab is None:
            return
        self._pub_lab.publish(self._String(data=json.dumps(
            {"kind": kind, "objects": [], "detail": detail, "source": "platform_mcp", "wall_time_iso": _utc()}, sort_keys=True)))

    def shutdown(self) -> None:
        try:
            self.executor.shutdown(timeout_sec=1.0)
            self.node.destroy_node()
        except Exception:  # noqa: BLE001
            pass


BOARD = Board()
