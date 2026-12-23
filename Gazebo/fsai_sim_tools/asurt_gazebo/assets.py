"""Prepare the selected world and car in the run directory without altering source assets."""
import copy
import math
import os
from random import Random
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

from .tracks import Cone
from .cone_assets import cone_mesh
from .ultra_puck import BEAMS, LIDAR_SAMPLES, LIDAR_VERTICAL_SAMPLES, RAW_SCAN

ASPHALT_CAR_NOSE_X = .2985 + 2.815 / 2
PHYSICS_STEP_SECONDS = .0125
# Mesa's CPU renderer shares its cores with physics and the command bridge.
SOFTWARE_RENDERING = os.environ.get("LIBGL_ALWAYS_SOFTWARE", "").lower() in {"1", "true"}
DRIVING_CAMERA_RATE = 35 if SOFTWARE_RENDERING else 50
VEHICLE_VISIBILITY = 1 << 9
SKY_VISIBILITY = 1 << 10
PUDDLE_VISIBILITY = 1 << 11
ZED_BASELINE = .120
WHEELBASE_M = 1.53
FRONT_TRACK_M = 1.2
RACK_LOCK_RAD = math.radians(30.)
BICYCLE_LOCK_RAD = math.atan(WHEELBASE_M / (WHEELBASE_M / math.tan(RACK_LOCK_RAD) + FRONT_TRACK_M / 2))


def package_root(name):
    source = Path(__file__).resolve().parents[2] / name
    if source.is_dir():
        return source
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory(name))


WORLDS = package_root("fsai_worlds")
CARS = package_root("fsai_description") / "models/asurt_fsai_car"



@dataclass(frozen=True)
class World:
    path: Path
    name: str
    bounds: tuple
    start: tuple


WORLDS_BY_ID = {
    "empty": World(WORLDS / "worlds/empty.sdf", "empty", (-150, 150, -150, 150), (0, 0, .026, 0)),
    "skidpad": World(WORLDS / "salma/skidpad/worlds/skidpad.sdf", "skidpad",
                     (-100, 100, -100, 100), (-15. - ASPHALT_CAR_NOSE_X, 0, .026, 0)),
    "acceleration": World(WORLDS / "salma/acceleration/worlds/acceleration.sdf", "acceleration",
                         (-90, 210, -150, 150), (-.30 - ASPHALT_CAR_NOSE_X, 0, .026, 0)),
}


def puddle_mesh(path, bounds):
    """Build shallow, irregular basins in one indexed visual mesh."""
    rng = Random(9218)
    vertices, normals, faces = [], ["vn 0 0 1"], []
    xmin, xmax, ymin, ymax = bounds
    # Jittered cells yield fixed basins. Their geometry slopes below the
    # asphalt so raising the water surface reveals a growing footprint.
    for x in range(math.ceil(xmin) + 4, math.floor(xmax) - 3, 8):
        for y in range(math.ceil(ymin) + 4, math.floor(ymax) - 3, 9):
            if rng.random() < .26:
                continue
            cx, cy = x + rng.uniform(-3, 3), y + rng.uniform(-3.5, 3.5)
            rx, ry = rng.uniform(.55, 2.5), rng.uniform(.35, 1.6)
            direction = rng.uniform(0, math.tau)
            angle_c, angle_s = math.cos(direction), math.sin(direction)
            height = rng.uniform(-.004, .002)
            center = len(vertices) + 1
            vertices.append(f"v {cx:.3f} {cy:.3f} {height:.5f}")
            radial = [rng.uniform(.82, 1.16) for _ in range(11)]
            for radius, depth in ((.55, .004), (1., .023)):
                for index, jitter in enumerate(radial):
                    phase = index * math.tau / len(radial)
                    px = rx * radius * jitter * math.cos(phase)
                    py = ry * radius * jitter * math.sin(phase)
                    vertices.append(f"v {cx+angle_c*px-angle_s*py:.3f} {cy+angle_s*px+angle_c*py:.3f} {height-depth:.5f}")
            count = len(radial)
            for index in range(count):
                left, right = center + 1 + index, center + 1 + (index + 1) % count
                for triangle in ((center, left, right), (left, left+count, right+count), (left, right+count, right)):
                    faces.append("f " + " ".join(f"{vertex}//1" for vertex in triangle))
    shutil.copyfile(WORLDS / "weather/asphalt_plane.mtl", path.with_suffix(".mtl"))
    path.write_text("\n".join(["mtllib " + path.with_suffix(".mtl").name,
                               *vertices, *normals, "usemtl Asphalt", *faces, ""]), encoding="ascii")


def add_puddles(world, directory, bounds):
    puddles = ET.SubElement(world, "model", name="asurt_puddles")
    ET.SubElement(puddles, "static").text = "true"
    ET.SubElement(puddles, "pose").text = "0 0 -500 0 0 0"
    link = ET.SubElement(puddles, "link", name="surface")
    visual = ET.SubElement(link, "visual", name="water")
    ET.SubElement(visual, "cast_shadows").text = "false"
    ET.SubElement(visual, "visibility_flags").text = str(PUDDLE_VISIBILITY)
    mesh_path = directory / "standing_water.obj"
    puddle_mesh(mesh_path, bounds)
    mesh = ET.SubElement(ET.SubElement(visual, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = str(mesh_path)
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "diffuse").text = ".28 .32 .38 1"
    ET.SubElement(material, "ambient").text = ".19 .23 .29 1"
    ET.SubElement(material, "specular").text = ".65 .72 .82 1"
    metal = ET.SubElement(ET.SubElement(material, "pbr"), "metal")
    ET.SubElement(metal, "metalness").text = ".72"
    ET.SubElement(metal, "roughness").text = ".12"
    ET.SubElement(metal, "environment_map").text = str(WORLDS / "weather/puddle_sky.dds")


def prepare_world(selection, directory, headless, driving=False):
    world = WORLDS_BY_ID[selection]
    tree = ET.parse(world.path)
    element = tree.find("world")
    physics = element.find("physics")
    physics.find("max_step_size").text = str(PHYSICS_STEP_SECONDS)
    if selection == "empty":
        template = ET.parse(WORLDS_BY_ID["skidpad"].path).find("world")
        for node in template:
            if (node.tag == "plugin" and ("weather-controller" in node.get("filename", "") or
                                         "particle-emitter" in node.get("filename", ""))) or (
                    node.tag == "model" and node.get("name", "") in {"weather_fog", "weather_rain", "sun_visual"}):
                element.append(copy.deepcopy(node))
        scene = ET.SubElement(element, "scene")
        ET.SubElement(scene, "ambient").text = ".38 .38 .38 1"
        ET.SubElement(scene, "background").text = ".35 .7 .9 1"
        ET.SubElement(scene, "shadows").text = "true"
        for size in element.findall(".//plane/size"):
            size.text = "300 300"
        visual = element.find("model/link/visual")
        geometry = visual.find("geometry")
        geometry.remove(geometry.find("plane"))
        mesh = ET.SubElement(geometry, "mesh")
        ET.SubElement(mesh, "uri").text = str(WORLDS / "weather/asphalt_plane.obj")
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "diffuse").text = ".91 .91 .91 1"
        ET.SubElement(material, "ambient").text = ".48 .48 .48 1"
        metal = ET.SubElement(ET.SubElement(material, "pbr"), "metal")
        ET.SubElement(metal, "roughness").text = ".94"
        ET.SubElement(metal, "metalness").text = "0"
        ET.SubElement(metal, "albedo_map")
    for node in element.iter():
        if node.tag in {"albedo_map", "color_range_image"} and (node.text or "").startswith("asurt-weather:"):
            node.text = str(WORLDS / "weather" / node.text.removeprefix("asurt-weather:"))
    for mesh in element.findall("model/link/visual/geometry/mesh"):
        name = Path(mesh.findtext("uri", "")).stem
        if name.startswith("cone_"):
            replacement = cone_mesh(name.removeprefix("cone_").replace("orange_large", "orange_big"))
            if replacement:
                mesh.find("uri").text = str(replacement)
                if (scale := mesh.find("scale")) is not None:
                    mesh.remove(scale)
    for model in element.findall("model"):
        if not model.get("name", "").startswith("cone_"):
            continue
        for collision in model.findall("link/collision"):
            geometry = collision.find("geometry")
            cylinder = geometry.find("cylinder")
            if cylinder is not None:
                # Match the single-contact base proxy used by imported cones.
                radius = cylinder.findtext("radius")
                geometry.remove(cylinder)
                ET.SubElement(ET.SubElement(geometry, "sphere"), "radius").text = radius
                collision.find("pose").text = f"0 0 {radius} 0 0 0"
    for duplicate in element.findall("scene")[1:]:
        element.remove(duplicate)
    element.find("scene/ambient").text = ".38 .38 .38 1"
    pavement = element.find("model[@name='ground_plane']/link/visual")
    if pavement is not None:
        pavement.set("name", "asurt_asphalt")
        albedo = pavement.find("material/pbr/metal/albedo_map")
        if albedo is not None:
            albedo.text = str(WORLDS / "weather/asphalt_gray_albedo.png")
    if not headless:
        add_puddles(element, directory, world.bounds)
        sky = ET.SubElement(element, "model", name="asurt_sky")
        ET.SubElement(sky, "static").text = "true"
        sky_link = ET.SubElement(sky, "link", name="sky")
        sky_visual = ET.SubElement(sky_link, "visual", name="asurt_sky_dome")
        ET.SubElement(sky_visual, "visibility_flags").text = str(SKY_VISIBILITY)
        ET.SubElement(sky_visual, "cast_shadows").text = "false"
        sphere = ET.SubElement(ET.SubElement(sky_visual, "geometry"), "sphere")
        ET.SubElement(sphere, "radius").text = "215"
        sky_material = ET.SubElement(sky_visual, "material")
        ET.SubElement(sky_material, "lighting").text = "false"
        ET.SubElement(sky_material, "double_sided").text = "true"
        ET.SubElement(sky_material, "diffuse").text = ".35 .7 .9 1"
        sensors = ET.SubElement(element, "plugin", filename="gz-sim-sensors-system",
                                name="gz::sim::systems::Sensors")
        ET.SubElement(sensors, "render_engine").text = "ogre2"
        ultra_puck = ET.SubElement(element, "plugin", filename="libasurt-gazebo-ultra-puck.so",
                                   name="asurt::UltraPuck")
        ET.SubElement(ultra_puck, "horizontal_samples").text = str(LIDAR_SAMPLES)
        ET.SubElement(ultra_puck, "vertical_samples").text = str(LIDAR_VERTICAL_SAMPLES)
        for elevation, azimuth in BEAMS:
            beam = ET.SubElement(ultra_puck, "beam")
            ET.SubElement(beam, "elevation").text = str(elevation)
            ET.SubElement(beam, "clockwise_azimuth").text = str(azimuth)
    # Native GNSS in the installed CARLA FlatAsphalt map follows its OpenDRIVE georeference.
    geo = element.find("spherical_coordinates")
    if geo is None:
        geo = ET.SubElement(element, "spherical_coordinates")
        for field, value in (("surface_model", "EARTH_WGS84"), ("world_frame_orientation", "ENU"),
                             ("latitude_deg", "41.500588"), ("longitude_deg", "2.111878"),
                             ("elevation", ".5"), ("heading_deg", "0")):
            ET.SubElement(geo, field).text = value
    if not headless:
        weather = next(plugin for plugin in element.findall("plugin")
                       if "weather-controller" in plugin.get("filename", ""))
        ET.SubElement(weather, "follow_vehicle").text = "asurt_fsai_car"
        rain = element.find(".//particle_emitter[@name='rain_emitter']")
        rain.find("size").text = "18 18 18"
        rain.find("particle_size").text = "0.035 0.42 0.035"
        ET.SubElement(rain, "color_start").text = ".66 .76 .86 .52"
        ET.SubElement(rain, "color_end").text = ".66 .76 .86 .20"
        rain_material = ET.SubElement(rain.find("material"), "pbr")
        rain_metal = ET.SubElement(rain_material, "metal")
        ET.SubElement(rain_metal, "albedo_map").text = str(WORLDS / "weather/rain_streak.png")
        fog = element.find(".//particle_emitter[@name='fog_emitter']")
        fog.find("size").text = "42 28 2"
        fog.find("particle_size").text = "8 8 8"
    if driving:
        for visual in element.findall("model[@name='sun_visual']//visual"):
            ET.SubElement(visual, "visibility_flags").text = "1024"
        chase = ET.SubElement(element, "model", name="asurt_chase_camera")
        ET.SubElement(chase, "static").text = "true"
        ET.SubElement(chase, "pose").text = "-3.65 0 1.70 0 .31 0"
        chase_mount = ET.SubElement(chase, "link", name="camera_mount")
        driving_camera(chase_mount, "chase", "0 0 0 0 0 0", DRIVING_CAMERA_RATE, fov="1.54")
        overview = ET.SubElement(element, "model", name="asurt_course_camera")
        ET.SubElement(overview, "static").text = "true"
        ET.SubElement(overview, "pose").text = "0 0 65 0 1.57079632679 1.57079632679"
        mount = ET.SubElement(overview, "link", name="camera_mount")
        camera = driving_camera(mount, "overhead", "0 0 0 0 0 0", 15)
        ET.SubElement(camera, "visibility_mask").text = str(1073741823 & ~SKY_VISIBILITY)
        ET.SubElement(mount.findall("sensor/camera")[-1], "visibility_mask").text = str(1073741823 & ~SKY_VISIBILITY)
    path = directory / "world.sdf"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return world, path


def authored_cones(world):
    if world.name == "empty":
        return []
    result = []
    root = ET.parse(world.path).find("world")
    for model in root.findall("model"):
        uri = model.findtext(".//mesh/uri", "")
        if "cone_" not in uri:
            continue
        color = Path(uri).stem.removeprefix("cone_").replace("orange_large", "orange_big")
        x, y, z, *_ = map(float, model.findtext("pose", "0 0 0 0 0 0").split())
        result.append(Cone(color, x, y, z))
    return result


def driving_camera(parent, name, pose, rate, fov="1.36"):
    sensor = ET.SubElement(parent, "sensor", name=f"driving_{name}", type="camera")
    ET.SubElement(sensor, "pose").text = pose
    ET.SubElement(sensor, "always_on").text = "false"
    ET.SubElement(sensor, "update_rate").text = str(rate)
    ET.SubElement(sensor, "topic").text = f"/asurt/driving/{name}"
    camera = ET.SubElement(sensor, "camera")
    ET.SubElement(camera, "horizontal_fov").text = fov
    image = ET.SubElement(camera, "image")
    width, height = (640, 360) if SOFTWARE_RENDERING and name != "overhead" else (960, 540)
    for tag, value in (("width", width), ("height", height), ("format", "R8G8B8")):
        ET.SubElement(image, tag).text = str(value)
    clip = ET.SubElement(camera, "clip")
    ET.SubElement(clip, "near").text = ".08"
    ET.SubElement(clip, "far").text = "450"
    depth_camera(parent, f"/asurt/driving/{name}/depth", pose, fov)
    return camera


def depth_camera(parent, topic, pose, fov, rate=15):
    sensor = ET.SubElement(parent, "sensor", name=topic.strip("/").replace("/", "_"), type="depth_camera")
    ET.SubElement(sensor, "pose").text = pose
    ET.SubElement(sensor, "always_on").text = "false"
    ET.SubElement(sensor, "update_rate").text = str(rate)
    ET.SubElement(sensor, "topic").text = topic
    camera = ET.SubElement(sensor, "camera")
    ET.SubElement(camera, "horizontal_fov").text = fov
    image = ET.SubElement(camera, "image")
    ET.SubElement(image, "width").text = "256"
    ET.SubElement(image, "height").text = "144"
    clip = ET.SubElement(camera, "clip")
    ET.SubElement(clip, "near").text = ".08"
    ET.SubElement(clip, "far").text = "300"


def prepare_vehicle(profile, directory, meshes=None, driving=False):
    converted = Path(os.environ.get("ASURT_GAZEBO_VEHICLE_MESHES", CARS))
    names = ("chassis", "front_left", "front_right", "rear_left", "rear_right")
    original_ready = meshes is not None and all((meshes / f"{name}.obj").is_file() for name in names)
    converted_ready = all((converted / f"{name}.obj").is_file() for name in names)
    if driving and not (original_ready or converted_ready):
        raise RuntimeError(f"FSAI visual meshes are missing. Install the bundled OBJ assets at {converted}.")
    tree = ET.parse(CARS / f"{profile}.urdf")
    root = tree.getroot()
    for link in root.findall("link"):
        for part in list(link):
            mesh = part.find("geometry/mesh")
            if mesh is None:
                continue
            filename = Path(mesh.get("filename")).name
            source = meshes / filename if meshes else None
            from_carla = part.tag == "visual" and converted_ready and (
                not original_ready or (converted / "asurt_paint.png").is_file())
            if from_carla:
                source = converted / filename
            if source and source.is_file():
                mesh.set("filename", str(source.resolve()))
                if from_carla and link.get("name") != "base_link":
                    part.find("origin").set("xyz", "0 0 0")
            elif link.get("name") == "base_link":
                geometry = part.find("geometry")
                geometry.remove(mesh)
                ET.SubElement(geometry, "box", size="2.815 1.37 .24")
                part.find("origin").set("xyz", ".2985 .0379 .28")
                if part.tag == "visual":
                    mat = ET.SubElement(part, "material", name="asurt_white")
                    ET.SubElement(mat, "color", rgba=".94 .94 .94 1")
            else:
                wheel = copy.deepcopy(link.find("collision"))
                wheel.tag = "visual"
                wheel.set("name", "wheel_visual")
                wheel.find("geometry/cylinder").set("length", ".23")
                mat = ET.SubElement(wheel, "material", name="rubber")
                ET.SubElement(mat, "color", rgba=".055 .055 .065 1")
                link.remove(part)
                link.append(wheel)
    # Match the installed v0.1.89-flat perception mount, in ROS body coordinates.
    sensor_mounts = {
        "zed_left_camera_frame_joint": (".484 .097 .727", "0 .261799387799 0"),
        "zed_right_camera_frame_joint": (".484 -.023 .727", "0 .261799387799 0"),
        "velodyne_joint": (".774 .037 .489", "0 0 0"),
    }
    for joint, (xyz, rpy) in sensor_mounts.items():
        origin = root.find(f"joint[@name='{joint}']/origin")
        origin.set("xyz", xyz)
        origin.set("rpy", rpy)
    for frame_id in ("imu_link", "gps_link"):
        sensor_mount = root.find(f"gazebo[@reference='{frame_id}']")
        if sensor_mount is not None:
            root.remove(sensor_mount)
    for side in ("left", "right"):
        frame = root.find(f"gazebo[@reference='zed_{side}_camera_frame']")
        camera = frame.find("sensor/camera")
        depth_camera(frame, f"/asurt/zed/{side}/depth", "0 0 0 0 0 0",
                     camera.findtext("horizontal_fov"), rate=6)
        noise = ET.SubElement(camera, "noise")
        ET.SubElement(noise, "type").text = "gaussian"
        ET.SubElement(noise, "mean").text = "0"
        ET.SubElement(noise, "stddev").text = str(1.5 / 255)
    for name in ("zed_left", "zed_right", "vlp32c"):
        root.find(f".//sensor[@name='{name}']/always_on").text = "false"
    sensor = root.find(".//sensor[@name='vlp32c']")
    sensor.find("topic").text = RAW_SCAN
    lidar = sensor.find("lidar")
    lidar.remove(lidar.find("noise"))  # UltraPuck applies noise only to the calibrated beams.
    lidar.find("scan/horizontal/samples").text = str(LIDAR_SAMPLES)
    lidar.find("scan/vertical/samples").text = str(LIDAR_VERTICAL_SAMPLES)
    ET.SubElement(lidar, "visibility_mask").text = str(
        0x3FFFFFFF & ~(VEHICLE_VISIBILITY | SKY_VISIBILITY | PUDDLE_VISIBILITY))
    plugin = root.find("gazebo/plugin[@name='asurt::Drive']")
    plugin.set("name", "asurt::DriveSystem")
    plugin.set("filename", "libasurt-gazebo-drive.so")
    motor = plugin.find("motor")
    motor.find("count").text = "1"
    for point in motor.findall("point"):
        rpm, torque = map(float, point.text.split())
        point.text = f"{rpm:g} {2 * torque:g}"
    for element in plugin.findall("steering_point"):
        plugin.remove(element)
    for tag, value in (("wheelbase_m", str(WHEELBASE_M)), ("track_m", str(FRONT_TRACK_M)), ("speed_limit_mps", "30")):
        ET.SubElement(plugin, tag).text = value
    if driving:
        cameras = ET.SubElement(root, "gazebo", reference="base_link")
        driving_camera(cameras, "cockpit", ".76 .038 .82 0 .08 0", DRIVING_CAMERA_RATE)
    path = directory / "vehicle.urdf"
    tree.write(path, encoding="utf-8", xml_declaration=True)
    return path


def prepare_spawn_model(urdf):
    """Prepare the native car collision, suspension and sensor model."""
    result = subprocess.run(["gz", "sdf", "-p", str(urdf)], capture_output=True, check=False, timeout=10)
    if result.returncode:
        raise RuntimeError(f"Gazebo could not convert the FSAI model: {result.stderr.decode(errors='replace')}")
    root = ET.fromstring(result.stdout)
    drive = root.find("model/plugin[@name='asurt::DriveSystem']")
    suspension = ET.SubElement(drive, "suspension")
    for joint in root.findall("model/joint[@type='prismatic']"):
        name = joint.get("name")
        if not name.endswith("_suspension_joint"):
            continue
        corner = name.removesuffix("_suspension_joint")
        dynamics = joint.find("axis/dynamics")
        reference = float(dynamics.findtext("spring_reference"))
        rate = float(dynamics.findtext("spring_stiffness"))
        spring = ET.SubElement(suspension, corner)
        ET.SubElement(spring, "preload").text = str(-rate * reference)
        ET.SubElement(spring, "rate").text = str(rate)
        ET.SubElement(spring, "damping").text = dynamics.findtext("damping")
        # The runtime-spawned passive joints sit on the bump stops with the
        # implicit spring. DriveSystem applies the same forces explicitly.
        for parameter in ("spring_reference", "spring_stiffness", "damping"):
            dynamics.find(parameter).text = "0"
    for visual in root.findall("model/link/visual"):
        flags = visual.find("visibility_flags")
        if flags is None:
            flags = ET.SubElement(visual, "visibility_flags")
        flags.text = str(VEHICLE_VISIBILITY)
    path = urdf.with_suffix(".sdf")
    ET.ElementTree(root).write(path, encoding="utf-8", xml_declaration=True)
    return path
