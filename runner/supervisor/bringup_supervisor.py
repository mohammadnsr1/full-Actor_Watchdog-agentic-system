#!/usr/bin/env python3
"""Keep the sim bringup alive and in step with Isaac, for unattended (24/7) runs.

    python3 runner/supervisor/bringup_supervisor.py [launch arguments ...]

Runs `ros2 launch sim_moveit_bringup sim_moveit_bringup.launch.py [launch arguments]` (the
trajectory bridge, the RG2 controller, the planning service on MoveIt or cuRobo as
config/cell.yaml planner.backend says, move_group, the pose publisher, physical events, ...)
and restarts all of it when:

    sim time jumps back   a stage reload or an Isaac restart starts sim time again at 0; every
                          node on sim time is then wrong (the RG2 controller stops answering),
                          so the bringup restarts once the new clock is advancing
    the launch exits      for any reason
    no planning service   <planning ns>/plan_to_joints has had no server for PLANNER_GONE_S
                          while the launch still runs (a planning node died; launch does not
                          exit for that)

Episode resets (load_layout, reset) keep sim time and need nothing here: the episode runner
resets the planning world itself (planner_check.py). Ctrl-C stops the bringup and the
supervisor. Events go to records/supervisor/bringup.jsonl; the bringup's own output stays on
this terminal.
"""
from __future__ import annotations

import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import Any

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO))
from runner.jsonl import JsonlLog  # noqa: E402

JUMP_BACK_S = 1.0          # sim time this far below the highest seen since the launch: a reset
ADVANCING_S = 2.0          # after a jump, restart once sim time has advanced this much again
RESTART_DELAY_S = 5.0      # after the launch exits, before starting it again
PLANNER_GRACE_S = 180.0    # after a (re)start, before the planning service must be there
PLANNER_GONE_S = 60.0      # the planning service missing this long: restart
MAX_RESTARTS, WINDOW_S, BACKOFF_S = 5, 600.0, 120.0


class Supervisor:
    def __init__(self, launch_args: list[str]) -> None:
        import rclpy
        from rclpy.node import Node
        from rosgraph_msgs.msg import Clock

        from cell_planner_msgs.srv import PlanToJoints
        from cell_platform_interfaces.platform_config import load_platform_config

        import yaml

        self.cmd = ["ros2", "launch", "sim_moveit_bringup", "sim_moveit_bringup.launch.py", *launch_args]
        if os.environ.get("BRINGUP_SUPERVISOR_TEST_CMD"):        # tests only: a stand-in for the launch
            self.cmd = os.environ["BRINGUP_SUPERVISOR_TEST_CMD"].split()
        self.log = JsonlLog(Path(os.environ.get("BRINGUP_SUPERVISOR_LOG") or REPO / "records" / "supervisor" / "bringup.jsonl"))
        platform = load_platform_config("sim", repo_root=REPO)
        planner = (yaml.safe_load((REPO / "config" / "cell.yaml").read_text()) or {}).get("planner") or {}
        ns = str(planner.get("service_namespace") or platform.service("planning_namespace")).rstrip("/")
        self.backend = str(planner.get("backend", ""))
        rclpy.init(args=None)
        self.node = Node("bringup_supervisor")          # wall time: it watches the sim clock
        self.lock = threading.Lock()
        self.sim_now: float | None = None
        self.sim_max: float | None = None
        self.jump: dict[str, float] | None = None
        self.node.create_subscription(Clock, platform.topic("clock"), self._on_clock, 50)
        self.plan_client = self.node.create_client(PlanToJoints, f"{ns}/plan_to_joints")
        self.child: subprocess.Popen | None = None
        self.started_at = 0.0
        self.restarts: list[float] = []
        self.stopping = False
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()

    def _on_clock(self, msg: Any) -> None:
        t = msg.clock.sec + msg.clock.nanosec * 1e-9
        with self.lock:
            if self.sim_max is not None and t < self.sim_max - JUMP_BACK_S and self.jump is None:
                self.jump = {"from_s": round(self.sim_max, 3), "to_s": round(t, 3)}
            self.sim_now = t
            self.sim_max = t if self.sim_max is None or self.jump is not None else max(self.sim_max, t)

    @staticmethod
    def _backend() -> str:
        import yaml

        try:
            return str(((yaml.safe_load((REPO / "config" / "cell.yaml").read_text()) or {}).get("planner") or {}).get("backend", ""))
        except (OSError, ValueError):
            return "?"

    def say(self, event: str, text: str, **fields: Any) -> None:
        self.log.write(event, **fields)
        print(f"[bringup_supervisor] {text}", file=sys.stderr, flush=True)

    # -- the bringup process ---------------------------------------------------------
    def start(self, why: str) -> None:
        now = time.monotonic()
        self.restarts = [t for t in self.restarts if now - t < WINDOW_S]
        if len(self.restarts) >= MAX_RESTARTS:
            self.say("backoff", f"{len(self.restarts)} restarts in {WINDOW_S:.0f} s: waiting {BACKOFF_S:.0f} s", seconds=BACKOFF_S)
            time.sleep(BACKOFF_S)
            self.restarts.clear()
        with self.lock:
            self.jump = None
            self.sim_max = self.sim_now
        self.child = subprocess.Popen(self.cmd, start_new_session=True)
        self.started_at = time.monotonic()
        self.restarts.append(self.started_at)
        self.backend = self._backend()          # what this start picks up (cell.yaml may have changed)
        self.say("bringup_started", f"bringup started ({why}), pid {self.child.pid}, planner backend {self.backend}",
                 why=why, pid=self.child.pid, backend=self.backend, cmd=self.cmd)

    def stop(self, why: str) -> None:
        if self.child is None or self.child.poll() is not None:
            return
        self.say("bringup_stopping", f"stopping the bringup ({why})", why=why, pid=self.child.pid)
        for sig, wait_s in ((signal.SIGINT, 20.0), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
            try:
                os.killpg(self.child.pid, sig)
            except ProcessLookupError:
                break
            try:
                self.child.wait(timeout=wait_s)
                break
            except subprocess.TimeoutExpired:
                continue
        self.say("bringup_stopped", f"bringup stopped (exit {self.child.returncode})", exit=self.child.returncode)

    def wait_advancing(self) -> None:
        """After a jump: until the new sim clock has moved ADVANCING_S (Isaac playing again)."""
        with self.lock:
            base = self.sim_now
        while not self.stopping:
            time.sleep(0.5)
            with self.lock:
                now = self.sim_now
            if base is None:
                base = now
            elif now is not None and now - base >= ADVANCING_S:
                return

    # -- the loop --------------------------------------------------------------------------
    def run(self) -> int:
        self.start("supervisor start")
        planner_missing_since: float | None = None
        while not self.stopping:
            time.sleep(0.5)
            if self.child.poll() is not None:
                self.say("bringup_exited", f"bringup exited ({self.child.returncode}); restarting in {RESTART_DELAY_S:.0f} s",
                         exit=self.child.returncode)
                time.sleep(RESTART_DELAY_S)
                if not self.stopping:
                    self.start("the launch exited")
                planner_missing_since = None
                continue
            with self.lock:
                jump = self.jump
            if jump is not None:
                self.say("sim_time_jump", f"sim time went back {jump['from_s']} -> {jump['to_s']} s (stage reload or Isaac "
                         "restart): restarting the bringup", **jump)
                self.stop("sim time jumped back")
                self.wait_advancing()
                if not self.stopping:
                    self.start("sim time jumped back")
                planner_missing_since = None
                continue
            if time.monotonic() - self.started_at > PLANNER_GRACE_S:
                if self.plan_client.service_is_ready():
                    planner_missing_since = None
                elif planner_missing_since is None:
                    planner_missing_since = time.monotonic()
                elif time.monotonic() - planner_missing_since > PLANNER_GONE_S:
                    self.say("planner_gone", f"no planning service for {PLANNER_GONE_S:.0f} s: restarting the bringup",
                             seconds=PLANNER_GONE_S)
                    self.stop("planning service gone")
                    self.start("planning service gone")
                    planner_missing_since = None
        return 0

    def shutdown(self, *_: Any) -> None:
        if self.stopping:
            return
        self.stopping = True
        self.stop("supervisor stopping")
        self.say("supervisor_stopped", "supervisor stopped")


def main() -> int:
    sup = Supervisor(sys.argv[1:])
    done = threading.Event()

    def on_signal(*_: Any) -> None:
        threading.Thread(target=lambda: (sup.shutdown(), done.set()), daemon=True).start()

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    threading.Thread(target=sup.run, daemon=True).start()
    done.wait()
    os._exit(0)


if __name__ == "__main__":
    sys.exit(main())
