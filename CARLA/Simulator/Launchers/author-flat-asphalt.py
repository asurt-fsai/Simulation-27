"""Resize the FlatAsphalt slab and its four perimeter walls in Unreal Editor."""

import json
from pathlib import Path

import unreal


MAP = "/Game/Carla/Maps/FlatAsphalt"
ASPHALT = "/Game/Carla/Maps/M_FlatAsphalt.M_FlatAsphalt"
CUBE = "/Engine/BasicShapes/Cube.Cube"
slab_config = json.loads(Path(__file__).with_name("flat-asphalt.json").read_text())["slab"]

if not unreal.EditorLoadingAndSavingUtils.load_map(MAP):
    raise RuntimeError(f"Could not load {MAP}")

cubes = []
actors = unreal.EditorLevelLibrary.get_all_level_actors()
for actor in actors:
    if not isinstance(actor, unreal.StaticMeshActor):
        continue
    component = actor.get_editor_property("static_mesh_component")
    mesh = component.get_editor_property("static_mesh")
    if mesh and mesh.get_path_name() == CUBE:
        cubes.append(actor)

ground, = [
    actor for actor in cubes
    if actor.static_mesh_component.get_material(0).get_path_name() == ASPHALT
]
center = ground.get_actor_location()
width = slab_config["width_m"] * 100.0
depth = slab_config["depth_m"] * 100.0
expected_center = [coordinate * 100.0 for coordinate in slab_config["center_m"]]
if any(abs(actual - expected) > 0.1
       for actual, expected in zip((center.x, center.y, center.z), expected_center)):
    raise RuntimeError("The level and launcher disagree on the asphalt centre.")
if abs(center.z + ground.get_actor_bounds(False)[1].z - slab_config["surface_z_m"] * 100.0) > 0.1:
    raise RuntimeError("The level and launcher disagree on the asphalt elevation.")

walls = {}
for wall in cubes:
    if wall == ground:
        continue
    position, extent = wall.get_actor_bounds(False)
    axis = "x" if extent.x < extent.y else "y"
    side = 1 if getattr(position, axis) > getattr(center, axis) else -1
    if (axis, side) in walls:
        raise RuntimeError("FlatAsphalt contains more than one wall on the same side.")
    walls[axis, side] = wall
if len(walls) != 4:
    raise RuntimeError("Expected four FlatAsphalt perimeter walls.")

ground_scale = ground.get_actor_scale3d()
ground_scale.x = width / 100.0
ground_scale.y = depth / 100.0
ground.set_actor_scale3d(ground_scale)

for (axis, side), wall in walls.items():
    location = wall.get_actor_location()
    scale = wall.get_actor_scale3d()
    thickness = scale.x * 100.0
    if axis == "x":
        location.x = center.x + side * (width + thickness) / 2.0
        location.y = center.y
        scale.y = depth / 100.0
    else:
        location.x = center.x
        location.y = center.y + side * (depth + thickness) / 2.0
        scale.y = (width + 2.0 * thickness) / 100.0
    wall.set_actor_scale3d(scale)
    wall.set_actor_location(location, False, True)

extent = ground.get_actor_bounds(False)[1]
if abs(2.0 * extent.x - width) > 0.1 or abs(2.0 * extent.y - depth) > 0.1:
    raise RuntimeError("The resized asphalt geometry does not match the launcher dimensions.")
# The session launcher spawns the only vehicle after configuring the world.
for actor in actors:
    if isinstance(actor, unreal.WheeledVehicle):
        if not unreal.EditorLevelLibrary.destroy_actor(actor):
            raise RuntimeError(f"Could not remove preplaced vehicle {actor.get_actor_label()}")
if not unreal.EditorLevelLibrary.save_current_level():
    raise RuntimeError(f"Could not save {MAP}")
unreal.log(f"ASURT_FLAT_ASPHALT_SAVED {2.0 * extent.x / 100.0} m x {2.0 * extent.y / 100.0} m")
