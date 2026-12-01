"""Put MoveIt's planning scene back to the cell's baseline (24/7 sim runs).

Between episodes the scene is reset in Isaac (parts teleported, arm homed, gripper opened),
but a planner can leave things in the planning world: collision objects it added or synced
at poses that no longer hold, an object still attached to the gripper. reset_moveit_scene()
detaches every attached object, then removes every world object except `keep` (the bringup's
own: workspace_floor, re-asserted by workspace_bounds_publisher). Both backends use it; the
cuRobo backend then rebuilds its own world from what is left. The planning service exposes it
as `<namespace>/reset_world` (std_srvs/Trigger); the episode runner calls it per episode.

`call(client, request, what)` is the backend's own service call (raises PlanningFailure).
"""

from __future__ import annotations

from typing import Any, Callable, Iterable

from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene

DEFAULT_KEEP = ("workspace_floor",)


def scene_request() -> Any:
    req = GetPlanningScene.Request()
    req.components.components = (PlanningSceneComponents.WORLD_OBJECT_NAMES
                                  | PlanningSceneComponents.WORLD_OBJECT_GEOMETRY
                                  | PlanningSceneComponents.ROBOT_STATE_ATTACHED_OBJECTS)
    return req


def detach_all_diff(attached: Iterable[Any]) -> tuple[Any, list[str]]:
    """A scene diff detaching every attached object (MoveIt puts a detached object back in
    the world, where the second step removes it)."""
    diff = PlanningScene()
    diff.is_diff = True
    diff.robot_state.is_diff = True
    ids = []
    for a in attached:
        d = AttachedCollisionObject()
        d.link_name = a.link_name
        d.object.id = a.object.id
        d.object.operation = CollisionObject.REMOVE
        diff.robot_state.attached_collision_objects.append(d)
        ids.append(a.object.id)
    return diff, ids


def remove_all_diff(objects: Iterable[Any], keep: Iterable[str]) -> tuple[Any, list[str]]:
    """A scene diff removing every world object not in keep."""
    keep = set(keep)
    diff = PlanningScene()
    diff.is_diff = True
    ids = []
    for o in objects:
        if o.id in keep:
            continue
        co = CollisionObject()
        co.id = o.id
        co.operation = CollisionObject.REMOVE
        diff.world.collision_objects.append(co)
        ids.append(o.id)
    return diff, ids


def reset_moveit_scene(call: Callable[[Any, Any, str], Any], get_client: Any, get_name: str,
                       apply_client: Any, apply_name: str, keep: Iterable[str] = DEFAULT_KEEP) -> dict[str, Any]:
    keep = tuple(keep)

    def apply(diff: Any) -> None:
        req = ApplyPlanningScene.Request()
        req.scene = diff
        res = call(apply_client, req, apply_name)
        if not res.success:
            raise RuntimeError(f"{apply_name} refused the reset diff")

    scene = call(get_client, scene_request(), get_name).scene
    detached: list[str] = []
    if scene.robot_state.attached_collision_objects:
        diff, detached = detach_all_diff(scene.robot_state.attached_collision_objects)
        apply(diff)
        scene = call(get_client, scene_request(), get_name).scene
    diff, removed = remove_all_diff(scene.world.collision_objects, keep)
    if removed:
        apply(diff)
        scene = call(get_client, scene_request(), get_name).scene
    left = list(scene.world.collision_objects)
    return {"detached": detached, "removed": removed, "kept": [o.id for o in left], "kept_objects": left,
            "still_attached": [a.object.id for a in scene.robot_state.attached_collision_objects]}
