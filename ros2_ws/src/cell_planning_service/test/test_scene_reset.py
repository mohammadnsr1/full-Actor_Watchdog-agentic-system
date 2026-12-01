"""scene_reset: the diffs that put MoveIt's planning scene back to the baseline."""
from types import SimpleNamespace

from moveit_msgs.msg import AttachedCollisionObject, CollisionObject

from cell_planning_service.scene_reset import detach_all_diff, remove_all_diff, reset_moveit_scene


def _obj(oid):
    o = CollisionObject(); o.id = oid; return o


def _att(oid, link="tcp"):
    a = AttachedCollisionObject(); a.object.id = oid; a.link_name = link; return a


def test_diffs():
    d, ids = detach_all_diff([_att("u_brown")])
    assert ids == ["u_brown"] and d.is_diff and d.robot_state.is_diff
    assert d.robot_state.attached_collision_objects[0].object.operation == CollisionObject.REMOVE
    d, ids = remove_all_diff([_obj("workspace_floor"), _obj("box"), _obj("u_orange")], ("workspace_floor",))
    assert ids == ["box", "u_orange"] and all(o.operation == CollisionObject.REMOVE for o in d.world.collision_objects)


def test_reset_detaches_then_removes_keeping_the_floor():
    state = {"world": ["workspace_floor", "box"], "attached": ["u_brown"]}
    applied = []

    def scene():
        s = SimpleNamespace(world=SimpleNamespace(collision_objects=[_obj(i) for i in state["world"]]),
                            robot_state=SimpleNamespace(attached_collision_objects=[_att(i) for i in state["attached"]]))
        return SimpleNamespace(scene=s)

    def call(client, req, name):
        if client == "get":
            return scene()
        diff = req.scene
        applied.append(diff)
        for a in diff.robot_state.attached_collision_objects:      # MoveIt: detached -> back in the world
            state["attached"].remove(a.object.id); state["world"].append(a.object.id)
        for o in diff.world.collision_objects:
            state["world"].remove(o.id)
        return SimpleNamespace(success=True)

    r = reset_moveit_scene(call, "get", "/get_planning_scene", "apply", "/apply_planning_scene", ("workspace_floor",))
    assert r["detached"] == ["u_brown"] and sorted(r["removed"]) == ["box", "u_brown"]
    assert r["kept"] == ["workspace_floor"] and r["still_attached"] == [] and len(applied) == 2
