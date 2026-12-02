"""world_tracker.py decisions with a stand-in backend (no ROS graph)."""

from __future__ import annotations

import threading
from collections import deque
from types import SimpleNamespace

from cell_planning_service.backend import WorldResult
from cell_planning_service.world_tracker import WorldTracker, moved

AT = (0.4, -0.2, 0.02, 0.0, 0.0, 0.0, 1.0)


class FakeBackend:
    def __init__(self, registry=("base1", "u_brown", "u_orange")):
        self.registry = list(registry)
        self.world: set[str] = set()
        self.held: set[str] = set()
        self.synced_calls: list[list[str]] = []

    def sync_collision_objects(self, ids):
        self.synced_calls.append(list(ids))
        ids = list(ids) or self.registry
        for i in ids:
            self.world.add(i)
        return WorldResult(ok=True, synced=ids)

    def attached_ids(self):
        return set(self.held)

    def world_object_ids(self):
        return set(self.world)

    def attach_object(self, oid, link_name=""):
        self.held.add(oid)
        self.world.discard(oid)
        return WorldResult(ok=True, message=f"attached {oid}")

    def add_collision_object(self, obj):
        self.world.add(obj.id)
        self.added = getattr(self, "added", []) + [obj.id]
        return WorldResult(ok=True)

    def detach_object(self, oid):
        self.held.discard(oid)
        return WorldResult(ok=True, message=f"detached {oid}")


def tracker(backend, objects=()):
    t = WorldTracker.__new__(WorldTracker)
    t.backend = backend
    t.server = SimpleNamespace(lock=threading.RLock())
    t.log = SimpleNamespace(info=lambda *a, **k: None, warning=lambda *a, **k: None)
    t.position_m, t.orientation_deg, t.auto_attach = 0.001, 0.5, True
    t.tracked = set(objects)
    t._learned = bool(t.tracked)
    t._last, t._events, t._missing_logged = {}, deque(), set()
    t.static = []
    return t


def test_moved_thresholds():
    assert moved(None, AT, 0.001, 0.5)
    assert not moved(AT, AT, 0.001, 0.5)
    assert moved(AT, (0.4, -0.2, 0.022, 0.0, 0.0, 0.0, 1.0), 0.001, 0.5)              # 2 mm
    assert not moved(AT, (0.4005, -0.2, 0.02, 0.0, 0.0, 0.0, 1.0), 0.001, 0.5)        # 0.5 mm
    s = 0.0087                                                                         # ~1 deg about z
    assert moved(AT, (0.4, -0.2, 0.02, 0.0, 0.0, s, (1 - s * s) ** 0.5), 0.001, 0.5)


def test_learns_from_first_full_sync_then_follows_moves():
    b = FakeBackend()
    t = tracker(b)
    poses = {o: AT for o in b.registry}
    t._sync(poses)
    assert t.tracked == set(b.registry) and b.synced_calls == [[]]
    t._sync(poses)                                       # nothing moved
    assert len(b.synced_calls) == 1
    poses["u_brown"] = (0.45, -0.2, 0.02, 0.0, 0.0, 0.0, 1.0)
    t._sync(poses)
    assert b.synced_calls[-1] == ["u_brown"]


def test_resyncs_objects_missing_after_a_reset():
    b = FakeBackend()
    t = tracker(b, objects=b.registry)
    poses = {o: AT for o in b.registry}
    t._sync(poses)
    b.world.clear()                                      # reset_world
    t._sync(poses)
    assert sorted(b.synced_calls[-1]) == sorted(b.registry)


def test_held_part_left_alone_and_auto_attach_detach():
    b = FakeBackend()
    t = tracker(b, objects=b.registry)
    poses = {o: AT for o in b.registry}
    t._sync(poses)
    t._events.append(("part_lifted", "u_brown"))
    t._handle_events()
    assert b.held == {"u_brown"}
    poses["u_brown"] = (0.3, -0.1, 0.2, 0.0, 0.0, 0.0, 1.0)   # carried
    t._sync(poses)
    assert all("u_brown" not in c for c in b.synced_calls[1:])
    t._events.append(("part_released", "u_brown"))
    t._handle_events()
    assert not b.held
    t._sync(poses)
    assert b.synced_calls[-1] == ["u_brown"]


def test_no_second_attach_while_holding():
    b = FakeBackend()
    b.held = {"u_orange"}
    t = tracker(b, objects=b.registry)
    t._events.append(("part_lifted", "u_brown"))
    t._handle_events()
    assert b.held == {"u_orange"}


def test_static_objects_kept_present():
    from cell_planning_service.world_tracker import static_object

    b = FakeBackend()
    t = tracker(b, objects=b.registry)
    t.static = [static_object({"id": "linear_rail", "frame": "world", "min": [0, 0, 0], "max": [1, 0.1, 0.04]})]
    poses = {o: AT for o in b.registry}
    t._sync(poses)
    assert "linear_rail" in b.world and b.added == ["linear_rail"]
    t._sync(poses)
    assert b.added == ["linear_rail"]              # present: not added again
    b.world.clear()                                # reset_world
    t._sync(poses)
    assert b.added == ["linear_rail", "linear_rail"]
    box = t.static[0]
    assert [round(v, 3) for v in box.primitives[0].dimensions] == [1.0, 0.1, 0.04]
    assert round(box.primitive_poses[0].position.z, 3) == 0.02
