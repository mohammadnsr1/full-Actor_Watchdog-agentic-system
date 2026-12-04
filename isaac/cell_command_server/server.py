"""Cell command server: runs inside Kit, listens on loopback TCP.

Protocol: one connection per request; the client sends one JSON object
terminated by a newline, {"command": ..., "params": {...}}, and receives one
JSON object terminated by a newline, {"ok": bool, ...}. The socket thread only
queues requests; every command runs on Kit's main thread in the app update
callback, which is the only safe place for USD and physics calls.

Commands
    health                      playing, sim time advancing, stage, versions, intruders
    report_poses                world pose of every prim the stage publishes to TF (+ tcp)
    load_layout(assembly, layout, seed)   teleport parts to the seeded layout (jittered or, regime
                                generated, drawn: layouts.py), then reset
    reset                       remove intruders and episode joints, home the arm, open
                                the gripper, zero part velocities (parts stay where they
                                are unless a layout was loaded)
    verify_reset(tolerances)    compare parts with the last loaded layout
    reload_stage                reopen the stage file from disk; sim time restarts at 0, so the
                                bringup (MoveIt or cuRobo) must be restarted after it
    contacts_enable(enable)     contact reports on the finger pads (one subscription,
                                folded per pad/body pair into found/lost events with
                                the contact point against the pad surface frame,
                                see contacts.py); contacts_poll(since) returns them
                                and the active pairs for the ROS-side relay
    capture_layout(name)        write the current part poses as a layout file (helper)
    placement_frames(publish?)  the seat frames' own TF publisher (/Graph/Objects_TF/
                                PublisherTF_seats) on or off; without `publish`, only reports.
                                The stage keeps them (plan-given episodes read them on camera1);
                                plan-free and executor-baseline runs switch them off (runner,
                                launcher). Runtime node state only: never saved into the USD.

Config: config/platforms/sim.yaml `scene` (port, prim paths, home joints,
gripper open position, contact pads, intruder root) read at start. The
registry is not read; prims come from the stage's own TF publisher target list.

Written from scratch. The loopback-command-server idea is credited to
DROIDSTACK in docs/PROVENANCE.md; no code from it was read for this file.
"""

from __future__ import annotations

import json
import os
import queue
import socket
import threading
import time
import traceback
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import yaml

from isaac.cell_command_server import contacts as C
from isaac.cell_command_server import lab as LB
from isaac.cell_command_server import layouts as L
from isaac.common import kit_api as K

TF_PUBLISHER_NODE = "/Graph/Objects_TF/PublisherTF"
# The ROS joint-command subscriber (stage graph): its outputs hold the last command; see _hold_joint_command.
HOME_TOLERANCE_RAD = 0.02     # verify_reset: every arm joint this close to scene.home_joint_positions
JOINT_COMMAND_NODE = "/Graph/ROS_JointStates/SubscriberJointState"
SEATS_TF_NODE = TF_PUBLISHER_NODE + "_seats"     # the seat frames alone (placement_frames)


def wall_time_iso() -> str:
    return datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f") + "Z"


def repo_root() -> Path:
    env = os.environ.get("CELL_REPO_ROOT", "").strip()
    if env:
        return Path(env).expanduser()
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "config").is_dir() and (parent / "ros2_ws").is_dir():
            return parent
    raise RuntimeError("repo root not found; set CELL_REPO_ROOT")


def load_scene_config(platform: str = "sim") -> dict[str, Any]:
    path = repo_root() / "config" / "platforms" / f"{platform}.yaml"
    with path.open("r", encoding="utf-8") as handle:
        data = yaml.safe_load(handle) or {}
    scene = dict(data.get("scene") or {})
    scene["_platform_path"] = str(path)
    scene["_arm_joints"] = list((data.get("joints") or {}).get("arm") or [])
    scene["_gripper_master"] = str((data.get("joints") or {}).get("gripper_master") or "")
    scene["_gripper_open"] = (data.get("gripper") or {}).get("open_position")
    return scene


class CellCommandServer:
    def __init__(self, scene: dict[str, Any] | None = None) -> None:
        self.scene = scene or load_scene_config()
        self.host = str(self.scene.get("host", "127.0.0.1"))
        self.port = int(self.scene.get("port", 0) or 0)
        if self.port <= 0:
            raise RuntimeError("scene.port is not set in config/platforms/sim.yaml")
        self._queue: "queue.Queue[tuple[dict[str, Any], dict[str, Any], threading.Event]]" = queue.Queue()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._sub: Any = None
        self._sock: socket.socket | None = None
        self._last_sim_time = -1.0
        self._last_sim_time_wall = 0.0
        self._sim_advancing: bool | None = None
        self._layout: dict[str, Any] | None = None
        self._placements: dict[str, dict[str, Any]] | None = None
        self._contacts: list[dict[str, Any]] = []
        self._contact_seq = 0
        self._contact_sub: Any = None
        self._tracker: C.PadContactTracker | None = None
        self._robot_tracker: C.PadContactTracker | None = None
        self._contacts_enabled = False
        self._articulation: Any = None
        self._started_wall = wall_time_iso()
        self.lab = LB.Lab(self, K, wall_time_iso, repo_root() / "records" / ".cell.lock")
        self.commands = {
            "health": self._cmd_health,
            "report_poses": self._cmd_report_poses,
            "load_layout": self._cmd_load_layout,
            "reset": self._cmd_reset,
            "verify_reset": self._cmd_verify_reset,
            "reload_stage": self._cmd_reload_stage,
            "contacts_enable": self._cmd_contacts_enable,
            "contacts_poll": self._cmd_contacts_poll,
            "capture_layout": self._cmd_capture_layout,
            "placement_frames": self._cmd_placement_frames,
            "setup_cameras": self._cmd_setup_cameras,
            "timeline": self._cmd_timeline,
            "save_stage": self._cmd_save_stage,
            "list_commands": lambda p: {"ok": True, "commands": sorted(self.commands)},
            **self.lab.commands(),
        }

    # -- lifecycle -----------------------------------------------------------------

    def start(self) -> "CellCommandServer":
        self.render_fix = self._uninstance_robot_visuals()
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self._sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._sock.bind((self.host, self.port))
        self._sock.listen(8)
        self._sock.settimeout(0.5)
        self._thread = threading.Thread(target=self._serve, name="cell_command_server", daemon=True)
        self._thread.start()
        self._sub = K.subscribe_update(self._on_update)
        print(f"[cell_command_server] listening on {self.host}:{self.port} (Kit {K.kit_version()})")
        return self

    def stop(self) -> None:
        self._stop.set()
        self._sub = None
        self._contact_sub = None
        self._tracker = None
        self._robot_tracker = None
        self._contacts_enabled = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
        if self._sock:
            try:
                self._sock.close()
            except OSError:
                pass

    # -- socket thread ---------------------------------------------------------------

    def _serve(self) -> None:
        assert self._sock is not None
        while not self._stop.is_set():
            try:
                conn, _addr = self._sock.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            threading.Thread(target=self._handle, args=(conn,), daemon=True).start()

    def _handle(self, conn: socket.socket) -> None:
        with conn:
            conn.settimeout(10.0)
            data = b""
            try:
                while b"\n" not in data:
                    chunk = conn.recv(65536)
                    if not chunk:
                        break
                    data += chunk
                line = data.split(b"\n", 1)[0]
                request = json.loads(line.decode("utf-8")) if line else {}
            except Exception as exc:  # noqa: BLE001
                self._reply(conn, {"ok": False, "error": f"bad request: {exc}"})
                return
            if not isinstance(request, dict) or not request.get("command"):
                self._reply(conn, {"ok": False, "error": "request needs a command"})
                return
            done = threading.Event()
            box: dict[str, Any] = {}
            self._queue.put((request, box, done))
            timeout = float(request.get("timeout_s", 60.0))
            if not done.wait(timeout):
                self._reply(conn, {"ok": False, "error": f"command {request['command']} did not finish in {timeout}s (is the app updating?)"})
                return
            self._reply(conn, box.get("response", {"ok": False, "error": "no response"}))

    @staticmethod
    def _reply(conn: socket.socket, response: dict[str, Any]) -> None:
        response.setdefault("wall_time_iso", wall_time_iso())
        try:
            conn.sendall((json.dumps(response) + "\n").encode("utf-8"))
        except OSError:
            pass

    # -- main thread -------------------------------------------------------------------

    def _on_update(self, _event: Any = None) -> None:
        now = time.monotonic()
        try:
            t = K.sim_time_s()
            if t != self._last_sim_time:
                self._sim_advancing = True
                self._last_sim_time = t
                self._last_sim_time_wall = now
            elif now - self._last_sim_time_wall > 2.0:
                self._sim_advancing = False
        except Exception:
            self._sim_advancing = None
        try:
            self.lab.sample()
        except Exception:
            pass
        for _ in range(8):
            try:
                request, box, done = self._queue.get_nowait()
            except queue.Empty:
                return
            try:
                handler = self.commands.get(str(request["command"]))
                if handler is None:
                    box["response"] = {"ok": False, "error": f"unknown command {request['command']!r}", "commands": sorted(self.commands)}
                else:
                    box["response"] = handler(dict(request.get("params") or {}))
            except Exception as exc:  # noqa: BLE001
                box["response"] = {"ok": False, "error": f"{type(exc).__name__}: {exc}", "traceback": traceback.format_exc()[-2000:]}
            finally:
                done.set()

    # -- helpers ---------------------------------------------------------------------------

    def _tf_prims(self) -> list[str]:
        return K.relationship_targets(TF_PUBLISHER_NODE, "inputs:targetPrims")

    def _intruders(self) -> list[str]:
        root = str(self.scene.get("intruder_root", "") or "")
        return K.children(root) if root and K.prim_exists(root) else []

    def _articulation_handle(self) -> Any:
        if self._articulation is None:
            root = str(self.scene.get("robot_prim", "") or "") or K.articulation_root_path()
            self._articulation = K.ArticulationHandle(root)
        return self._articulation

    # -- commands ---------------------------------------------------------------------------

    def _cmd_health(self, _p: dict[str, Any]) -> dict[str, Any]:
        intruders = self._intruders()
        return {
            "ok": K.is_playing() and bool(self._sim_advancing),
            "playing": K.is_playing(),
            "sim_time_s": K.sim_time_s(),
            "sim_advancing": self._sim_advancing,
            "stage": K.stage_path(),
            "version": K.kit_version(),
            "tf_prims": len(self._tf_prims()),
            "robot_visuals_uninstanced": (len(self.render_fix) if isinstance(getattr(self, "render_fix", None), list)
                                          else getattr(self, "render_fix", None)),
            "intruders": intruders,
            "episode_joints": K.episode_joints(),
            "layout_loaded": (self._layout or {}).get("name"),
            "contacts_enabled": self._contacts_enabled,
            "server_started_wall_time_iso": self._started_wall,
        }

    def _cmd_report_poses(self, _p: dict[str, Any]) -> dict[str, Any]:
        poses: dict[str, dict[str, Any]] = {}
        for path in self._tf_prims():
            try:
                poses[path.rsplit("/", 1)[-1]] = {"prim": path, **K.world_pose(path)}
            except Exception as exc:  # noqa: BLE001
                poses[path.rsplit("/", 1)[-1]] = {"prim": path, "error": str(exc)}
        tcp = str(self.scene.get("tcp_prim", "") or "")
        if tcp and K.prim_exists(tcp):
            poses["tcp"] = {"prim": tcp, **K.world_pose(tcp)}
        return {"ok": True, "frame": "world", "sim_time_s": K.sim_time_s(), "poses": poses}

    def _cmd_load_layout(self, p: dict[str, Any]) -> dict[str, Any]:
        assembly = str(p.get("assembly", "") or "")
        name = str(p.get("layout", "") or "")
        seed = int(p.get("seed", 0) or 0)
        path = repo_root() / "config" / "layouts" / assembly / f"{name}.yaml"
        if not path.is_file():
            return {"ok": False, "error": f"layout not found: {path}"}
        with path.open("r", encoding="utf-8") as handle:
            layout = yaml.safe_load(handle) or {}
        problems = L.validate_layout(layout)
        if problems:
            return {"ok": False, "error": "layout invalid", "problems": problems, "path": str(path)}
        try:
            placements = L.seeded_placements(layout, seed)
        except L.LayoutRefused as exc:
            return {"ok": False, "error": f"layout refused: {exc}", "path": str(path)}
        missing = [pid for pid, pl in placements.items() if not K.prim_exists(pl["prim"])]
        if missing:
            return {"ok": False, "error": f"layout names prims not on the stage: {missing}"}
        for pid, pl in placements.items():
            K.teleport(pl["prim"], pl["position"], pl["orientation_xyzw"])
        self._layout = {"name": name, "assembly": assembly, "seed": seed, "path": str(path), "raw": layout}
        self._placements = placements
        reset = self._cmd_reset({"keep_parts": True})
        return {"ok": bool(reset.get("ok")), "layout": name, "seed": seed, "regime": layout.get("regime", "fixed_with_seeded_jitter"),
                "placed": sorted(placements), "jittered": [k for k, v in placements.items() if v["jittered"]],
                "drawn": {k: v["drawn"] for k, v in placements.items() if v.get("drawn")}, "reset": reset}

    def _cmd_reset(self, p: dict[str, Any]) -> dict[str, Any]:
        report: dict[str, Any] = {"removed_intruders": [], "removed_episode_joints": [], "homed": False, "gripper_opened": False, "zeroed": []}
        for path in self._intruders():
            if K.remove_prim(path):
                report["removed_intruders"].append(path)
        for path in K.episode_joints():
            if K.remove_prim(path):
                report["removed_episode_joints"].append(path)
        if not p.get("keep_parts") and self._placements:
            for pid, pl in self._placements.items():
                K.teleport(pl["prim"], pl["position"], pl["orientation_xyzw"])
        for path in self._tf_prims():
            try:
                K.zero_velocities(path)
                report["zeroed"].append(path.rsplit("/", 1)[-1])
            except Exception:
                pass
        errors: list[str] = []
        if not K.is_playing():
            errors.append("timeline is not playing: joints cannot be set (press Play / run headless)")
        else:
            home = dict(self.scene.get("home_joint_positions") or {})
            if not home:
                errors.append("scene.home_joint_positions is empty")
            else:
                try:
                    missing = self._articulation_handle().set_positions({k: float(v) for k, v in home.items()})
                    report["homed"] = True
                    if missing:
                        report["home_joints_missing"] = missing
                except Exception as exc:  # noqa: BLE001
                    errors.append(f"homing failed: {exc}")
                held = self._hold_joint_command(home)
                report["joint_command_held"] = held
                if held is not True:
                    errors.append(f"homed, but the joint command still holds the last pose: {held}")
            master = str(self.scene.get("_gripper_master", "") or "")
            open_pos = self.scene.get("_gripper_open")
            if master and open_pos is not None:
                try:
                    self._articulation_handle().set_positions({master: float(open_pos)})
                    report["gripper_opened"] = True
                except Exception as exc:  # noqa: BLE001
                    errors.append(f"gripper open failed: {exc}")
            else:
                errors.append("gripper master joint or open position missing from the platform config")
        report["ok"] = not errors
        if errors:
            report["errors"] = errors
        report["sim_time_s"] = K.sim_time_s()
        return report

    def _uninstance_robot_visuals(self) -> Any:
        """Isaac 5.1 drew some of the robot's instanced link visuals at the world origin instead
        of on their links (found 2026-12-02: the upper arm and forearm lay on the table while the
        wrist floated; camera2's RGB and depth saw that ghost, so the WatchDog's camera and the
        depth obstacle layer did too). Physics, USD and Fabric transforms were right; only the
        instanced rendering was wrong. The robot's `visuals` prims are made non-instanced in the
        session layer (runtime only, the stage file is untouched); collisions stay instanced.
        Only with the timeline stopped: done while playing, PhysX re-parses the robot and the
        articulation's tensor view goes invalid (homing failed until a stop/play). reload_stage
        does it between opening the stage and Play. Returns the prims changed, or why not."""
        if K.is_playing():
            return "skipped: the timeline is playing (reload_stage applies it before Play)"
        try:
            import omni.usd
            from pxr import Usd

            stage = omni.usd.get_context().get_stage()
            root = stage.GetPrimAtPath(str(self.scene.get("robot_root") or "/World/ur5e")) if stage else None
            if root is None or not root.IsValid():
                return "no robot prim"
            changed = []
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                for prim in list(Usd.PrimRange(root)):
                    if prim.IsInstance() and prim.GetName() == "visuals":
                        prim.SetInstanceable(False)
                        changed.append(str(prim.GetPath()))
            return changed
        except Exception as exc:  # noqa: BLE001
            return f"{type(exc).__name__}: {exc}"

    def _hold_joint_command(self, home: dict[str, Any]) -> Any:
        """The ROS joint-command subscriber in the stage's graph keeps the last /joint_command
        it received, and the articulation controller re-applies it every frame: after a reset the
        arm drove straight back to wherever the last trajectory ended (found 2026-12-02, the arm
        wound up at wrist_1 4.19 rad after "homing"). Its outputs are set to home here, so the
        controller holds home until the next trajectory. True, or why not."""
        import omni.graph.core as og

        path = str(self.scene.get("joint_command_node") or JOINT_COMMAND_NODE)
        try:
            node = og.get_node_by_path(path)
            if node is None or not node.is_valid():
                return f"no node {path}"
            names_attr = og.Controller.attribute("outputs:jointNames", node)
            names = [str(n) for n in (og.Controller.get(names_attr) or [])]
            if not names:                       # nothing received yet: the controller idles
                return True
            if any(n not in home for n in names):
                return f"{path} commands joints without a home value: {[n for n in names if n not in home]}"
            og.Controller.set(og.Controller.attribute("outputs:positionCommand", node), [float(home[n]) for n in names])
            og.Controller.set(og.Controller.attribute("outputs:velocityCommand", node), [0.0] * len(names))
            return True
        except Exception as exc:  # noqa: BLE001
            return f"{type(exc).__name__}: {exc}"

    def _cmd_verify_reset(self, p: dict[str, Any]) -> dict[str, Any]:
        if not self._placements:
            return {"ok": False, "error": "no layout loaded; nothing to verify against"}
        tol = dict(p.get("tolerances") or (self._layout or {}).get("raw", {}).get("verify_tolerances") or {})
        pos_tol = tol.get("position_m")
        ori_tol = tol.get("orientation_deg")
        if not pos_tol:
            return {"ok": False, "error": "tolerances.position_m is required (TODO(mohammad) in the layout file)"}
        rows: dict[str, Any] = {}
        ok = True
        for pid, pl in self._placements.items():
            try:
                actual = K.world_pose(pl["prim"])
            except Exception as exc:  # noqa: BLE001
                rows[pid] = {"status": "missing", "error": str(exc)}
                ok = False
                continue
            dp, dq = L.pose_error(pl, actual)
            passed = dp <= float(pos_tol) and (ori_tol is None or dq <= float(ori_tol))
            rows[pid] = {"status": "pass" if passed else "fail", "position_error_m": dp, "orientation_error_deg": dq}
            ok = ok and passed
        speeds = {}
        try:
            speeds = self._articulation_handle().speeds()
        except Exception:
            pass
        # The arm at home (it drove back to its last command before _hold_joint_command existed).
        arm: dict[str, Any] = {"status": "unchecked"}
        home = dict(self.scene.get("home_joint_positions") or {})
        if home:
            try:
                now = self._articulation_handle().positions()
                err = {j: abs(float(now[j]) - float(v)) for j, v in home.items() if j in now}
                worst = max(err.values()) if err else None
                passed = worst is not None and worst <= HOME_TOLERANCE_RAD
                arm = {"status": "pass" if passed else "fail", "max_joint_error_rad": worst,
                       "tolerance_rad": HOME_TOLERANCE_RAD,
                       "off": {j: round(e, 4) for j, e in err.items() if e > HOME_TOLERANCE_RAD}}
                ok = ok and passed
            except Exception as exc:  # noqa: BLE001
                arm = {"status": "error", "error": str(exc)}
        return {"ok": ok, "parts": rows, "arm": arm, "tolerances": tol, "intruders": self._intruders(),
                "episode_joints": K.episode_joints(), "joint_speeds": speeds}

    def _cmd_reload_stage(self, _p: dict[str, Any]) -> dict[str, Any]:
        path = K.stage_path()
        self._articulation = None
        self._contacts_enabled = False
        self._contact_sub = None
        self._tracker = None
        self._robot_tracker = None
        ok = K.reopen_stage()
        if ok:
            self.render_fix = self._uninstance_robot_visuals()
        if ok and bool(self.scene.get("play_after_reload", True)):
            K.play()
        # A reload restarts sim time at 0: every ROS node on sim time (the bringup: trajectory
        # bridge, RG2 controller, MoveIt or cuRobo planning) sees the clock jump back and must be
        # restarted. Episode resets (load_layout, reset) keep sim time and need nothing.
        return {"ok": ok, "stage": path, "playing": K.is_playing(),
                "next": "restart sim_moveit_bringup now: the reload restarted sim time at 0"}

    def _cmd_contacts_enable(self, p: dict[str, Any]) -> dict[str, Any]:
        enable = bool(p.get("enable", True))
        if not enable:
            self._contact_sub = None
            self._tracker = None
            self._robot_tracker = None
            self._contacts_enabled = False
            return {"ok": True, "enabled": False}
        pads = C.parse_pads(self.scene.get("contact_pads"))
        if not pads:
            return {"ok": False, "error": "scene.contact_pads is empty (TODO(mohammad))"}
        missing_frames = [pd.surface_frame for pd in pads if pd.surface_frame and not K.prim_exists(pd.surface_frame)]
        info = {"pads": [pd.body for pd in pads], "surface_frames": [pd.surface_frame for pd in pads],
                "missing_surface_frames": missing_frames, "pad_face": self.scene.get("pad_face")}
        if self._contact_sub is not None:
            # One subscription only: a second relay must not double every event.
            return {"ok": True, "enabled": True, "already_enabled": True, **info}
        applied = K.enable_contact_report([pd.body for pd in pads])
        if not applied:
            return {"ok": False, "error": f"none of the contact pads exist on the stage: {info['pads']}"}
        pads = [pd if pd.surface_frame not in missing_frames else C.Pad(pd.body) for pd in pads if pd.body in applied]
        self._tracker = C.PadContactTracker(pads, C.parse_face(self.scene.get("pad_face")), K.world_to_local)
        # robot_contact: the arm and gripper bodies (not the pads, not the base bolted to the table)
        # touching anything that is not the robot itself. Same tracker, no pad face.
        robot_root = str(self.scene.get("robot_root") or "/World/ur5e").rstrip("/") + "/"
        bodies = [str(b) for b in (self.scene.get("contact_robot_bodies") or [])]
        robot_applied = K.enable_contact_report(bodies) if bodies else []
        self._robot_tracker = C.PadContactTracker([C.Pad(b) for b in robot_applied], None, K.world_to_local) if robot_applied else None
        info["robot_bodies"] = robot_applied
        info["robot_bodies_missing"] = [b for b in bodies if b not in robot_applied]

        def _on_contacts(reports: list[dict[str, Any]]) -> None:
            if self._tracker is None:
                return
            try:
                events = [dict(e, group="pad") for e in self._tracker.feed(reports)]
                if self._robot_tracker is not None:
                    external = [r for r in reports
                                if not (str(r.get("body0", "")).startswith(robot_root) and str(r.get("body1", "")).startswith(robot_root))]
                    events += [dict(e, group="robot") for e in self._robot_tracker.feed(external)]
            except Exception as exc:  # noqa: BLE001
                events = [{"event": "error", "error": f"{type(exc).__name__}: {exc}"}]
            if not events:
                return
            t = K.sim_time_s()
            stamp = wall_time_iso()
            for e in events:
                self._contact_seq += 1
                e.update({"seq": self._contact_seq, "sim_time_s": t, "wall_time_iso": stamp})
                self._contacts.append(e)
            del self._contacts[:-2000]

        self._contact_sub = K.subscribe_contact_reports(_on_contacts)
        self._contacts_enabled = True
        info["pads"] = applied
        return {"ok": True, "enabled": True, **info}

    def _cmd_contacts_poll(self, p: dict[str, Any]) -> dict[str, Any]:
        since = int(p.get("since_seq", 0) or 0)
        events = [e for e in self._contacts if e["seq"] > since]
        active = self._tracker.active() if self._tracker is not None else []
        robot_active = self._robot_tracker.active() if getattr(self, "_robot_tracker", None) is not None else []
        return {"ok": True, "enabled": self._contacts_enabled, "events": events[-500:], "last_seq": self._contact_seq,
                "active": active, "robot_active": robot_active}

    def _cmd_setup_cameras(self, _p: dict[str, Any]) -> dict[str, Any]:
        """isaac/cameras/setup_cameras.py: create/refresh camera1, check camera2."""
        import importlib

        from isaac.cameras import setup_cameras as SC

        SC = importlib.reload(SC)
        report = SC.main()
        cam1 = report.get("camera1", {})
        return {"ok": "error" not in cam1, **report}

    def _cmd_timeline(self, p: dict[str, Any]) -> dict[str, Any]:
        action = str(p.get("action", "") or "")
        if action == "play":
            K.play()
        elif action == "stop":
            K.stop()
        elif action:
            return {"ok": False, "error": f"timeline action {action!r}: use play or stop"}
        return {"ok": True, "playing": K.is_playing()}

    def _cmd_placement_frames(self, p: dict[str, Any]) -> dict[str, Any]:
        """The seat frames' own TF publisher (SEATS_TF_NODE, tools/build_fmb1_stage.py) on or off.
        Runtime state of the OmniGraph node only (set_disabled): nothing in USD changes, so a save
        can never drop the frames from the file; a stage reload brings the node back enabled."""
        import omni.graph.core as og

        node = og.get_node_by_path(SEATS_TF_NODE)
        if node is None or not node.is_valid():
            return {"ok": False, "error": f"{SEATS_TF_NODE} is not on the stage (tools/build_fmb1_stage.py --cell-physics)"}
        if "publish" in p:
            node.set_disabled(not bool(p["publish"]))
        frames = K.relationship_targets(SEATS_TF_NODE, "inputs:targetPrims")
        publishing = not node.is_disabled()
        return {"ok": True, "publishing": publishing, "published": frames if publishing else [],
                "hidden": [] if publishing else frames}

    def _cmd_save_stage(self, _p: dict[str, Any]) -> dict[str, Any]:
        # Saving while playing would write simulated poses and joint states into
        # the file; stop first (timeline stop restores the authored state).
        if K.is_playing():
            return {"ok": False, "error": "timeline is playing: send timeline(action=stop) first, then save_stage"}
        ok = K.save_stage()
        return {"ok": ok, "stage": K.stage_path()}

    def _cmd_capture_layout(self, p: dict[str, Any]) -> dict[str, Any]:
        """Write the current poses of the stage's parts as a layout file."""
        assembly = str(p.get("assembly", "") or "")
        name = str(p.get("name", "") or "captured")
        if not assembly:
            return {"ok": False, "error": "assembly is required"}
        poses = self._cmd_report_poses({})["poses"]
        parts: dict[str, Any] = {}
        for pid, pose in poses.items():
            if "error" in pose or pid == "tcp":
                continue
            if "/" in pose["prim"].rsplit("/World/", 1)[-1]:
                continue  # frames under fixtures are not placed parts
            parts[pid] = {"prim": pose["prim"], "position": pose["position"], "orientation_xyzw": pose["orientation_xyzw"], "jitter": {"xy_m": 0.0, "yaw_deg": 0.0}}
        layout = {
            "assembly": assembly, "name": name, "frame": "world",
            "captured_wall_time_iso": wall_time_iso(), "stage": K.stage_path(),
            "verify_tolerances": {"position_m": None, "orientation_deg": None},  # TODO(mohammad)
            "parts": parts,
            "robot": {"home_joint_positions": dict(self.scene.get("home_joint_positions") or {}), "gripper_open_position": self.scene.get("_gripper_open")},
        }
        out = repo_root() / "config" / "layouts" / assembly / f"{name}.yaml"
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text("# Captured by cell_command_server capture_layout; fill verify_tolerances and jitter.\n" + yaml.safe_dump(layout, sort_keys=False), encoding="utf-8")
        return {"ok": True, "path": str(out), "parts": sorted(parts)}


_SERVER: CellCommandServer | None = None


def start_server() -> CellCommandServer:
    """Idempotent module-level starter (Script Editor and headless both use it)."""
    global _SERVER
    if _SERVER is None:
        _SERVER = CellCommandServer().start()
    return _SERVER
