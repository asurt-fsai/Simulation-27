"""Supervise one Gazebo world, its track, and external ROS modules."""
from dataclasses import asdict, dataclass, field, replace
import fcntl
import json
import math
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
from tempfile import NamedTemporaryFile, mkdtemp
import time
from uuid import uuid4

from .assets import WORLDS, WORLDS_BY_ID, authored_cones, prepare_spawn_model, prepare_vehicle, prepare_world
from .tracks import fit_placement, is_closed_circuit, place_track, start_gate
from . import sim_settings

ASURT = Path(os.environ.get("ASURT_RELEASE", Path(__file__).with_name("bundled")))
STOCK = ASURT / "libexec/asurt-stock-tools"
PERCEPTION = ASURT / "Simulation/Systems/Perception"
PERCEPTION_WORKSPACE = PERCEPTION / "Workspace/autonomy_integration"
LIDAR_CONFIG = PERCEPTION_WORKSPACE / "src/asurt_lidar_perception/config"
LIDAR_PROFILES = {"legacy_box": "legacy_box.yaml", "legacy_lut": "legacy_lut.yaml", "fast": "legacy_fast.yaml"}
CAMERA_MODELS = {
    "YOLO26n FSOCO (end-to-end)": "yolo26n_fsoco_e2e_opset17.onnx",
    "YOLO26n FSOCO (standard)": "yolo26n_fsoco_std_opset17.onnx",
}
CONFIG = Path(os.environ.get("ASURT_GAZEBO_CONFIG", Path.home() / ".config/asurt-gazebo"))
STATE = Path(os.environ.get("ASURT_GAZEBO_STATE", Path.home() / ".local/state/asurt-gazebo"))
CAR = "asurt_fsai_car"
ACCELERATION_PLANNER = "planning_acceleration"
CIRCUIT_PLANNER = "planning_classical"
REFERENCE = "/asurt/control/reference_path"
VEHICLE_REFERENCE = "/asurt/control/vehicle_reference_path"
COMMAND = "/asurt/control/controller_command"
FS26 = ASURT / "libexec/asurt-fs26"
FS26_CONTROLLERS = {
    "control_fs26_simple": ("simple_pure_pursuit", "simplepurepuirsuit_parameters.yaml", "/ackermann_cmd"),
    "control_fs26_adaptive": ("adaptive_pure_pursuit", "adaptive_pp_parameters.yaml", "/ackr"),
}
TOPIC = re.compile(r"/[a-zA-Z_][a-zA-Z0-9_/]*")
PRESETS = {
    "Clear": ("sun reset", "cloud cover 0", "rain rate 450", "rain off", "fog rate 0", "fog off"),
    "Overcast": ("sun reset", "cloud cover 85", "sun intensity 0.45", "sun shadows off", "rain off", "fog off"),
    "Light rain": ("sun reset", "cloud cover 0", "sun intensity 0.65", "rain rate 850", "rain on", "fog off"),
    "Heavy rain": ("sun reset", "cloud cover 0", "sun intensity 0.35", "rain rate 2800", "rain on", "fog rate 0", "fog visibility 155", "fog on"),
    "Fog": ("sun reset", "cloud cover 45", "sun intensity 0.55", "rain off", "fog rate 0", "fog visibility 38", "fog on"),
    "Dust": ("sun reset", "cloud cover 20", "sun intensity .70", "rain off", "fog off", "dust density 70"),
    "Wet road": ("rain off", "fog off", "road wetness 85", "road water 45"),
    "Night": ("sun night on", "rain off", "fog off"),
}


@dataclass(frozen=True)
class Module:
    label: str
    group: str
    topic: str
    argv: list[str] = field(default_factory=list)
    setup: str = ""
    dependencies: list[str] = field(default_factory=list)
    remaps: dict[str, str] = field(default_factory=dict)
    planner_input: str = ""
    command_output: str = ""
    using_asurt: bool = False
    known_topics: list[str] = field(default_factory=list)
    inherit_command: bool = False


def json_save(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as temp:
        temporary = Path(temp.name)
        try:
            json.dump(value, temp, indent=2, allow_nan=False)
            temp.write("\n")
            temp.flush()
            os.replace(temporary, path)
        finally:
            temporary.unlink(missing_ok=True)


def json_get(path, default):
    if path.is_file():
        return json.loads(path.read_text())
    return default


def camera_model_key(value):
    path = Path(value)
    if path.name in CAMERA_MODELS.values() and (
            path == Path(path.name) or path.parent.parts[-4:] == ("Simulation", "Systems", "Perception", "Models")):
        return path.name
    return value


def bundled_modules():
    result = {
        "fake_map": Module("FakeMAP", "Mapping", "/map/global_cones"),
        "fake_slam": Module("FakeSLAM", "Mapping", "/map/global_cones"),
        "stereo": Module("ZED 2i Stereo Camera", "Perception", "/zed/zed_node/left/image_rect_color"),
        "lidar": Module("Velodyne VLP-32C Ultra Puck", "Perception", "/velodyne_points"),
        "inertial": Module("Gazebo IMU and GNSS", "Perception", "/imu"),
    }
    converter = PERCEPTION_WORKSPACE / "run_old_converter.sh"
    if converter.is_file():
        result["zed_converter"] = Module("ZED Legacy Converter", "Perception", "/perception_landmarks",
                                         ["bash", str(converter)], dependencies=["stereo"])
    if (LIDAR_CONFIG / LIDAR_PROFILES["legacy_box"]).is_file():
        result["lidar_cones"] = Module("LiDAR Cone Detection", "Perception", "/filtered_points",
                                      ["ros2", "run", "asurt_lidar_perception", "lidar_perception_node"],
                                      dependencies=["lidar"], using_asurt=True)
    registry = STOCK / "RViz/modules.conf"
    if registry.is_file():
        for line in registry.read_text().splitlines():
            parts = line.split("|")
            if len(parts) != 8:
                continue
            ident, executable, launcher, topic, _, _, label, _ = parts
            if ident in ("planning_skidpad", "planning_classical", "planning_acceleration"):
                script = ASURT / launcher
                result[ident] = Module(label, "Planning", topic, ["bash", str(script)],
                                       dependencies=["fake_map"], using_asurt=True)
            if ident in FS26_CONTROLLERS:
                package, config, command = FS26_CONTROLLERS[ident]
                binary = ASURT / executable.removeprefix("root/")
                parameters = FS26 / package / "config" / config
                if not (binary.is_file() and parameters.is_file()):
                    continue
                argv = [str(binary), "--ros-args", "--params-file", str(parameters)]
                remaps = {"/zed/zed_node/odom": "/odom"} if package == "adaptive_pure_pursuit" else {}
                if package == "simple_pure_pursuit":
                    argv.extend(["-p", "control.frame_id:=base_link", "--log-level", "warn"])
                result[ident] = Module(label, "Control", topic, argv, remaps=remaps,
                                       planner_input="/path", command_output=command)
        result["team_mpc"] = Module("Team MPC", "Control", "/mpc/tuning_state",
            ["bash", str(STOCK / "RViz/run_bundled_mpc.sh")], using_asurt=True,
            planner_input="/planning/classical/path", command_output="/drive")
    ransac = Path(__file__).with_name("bundled") / "planning_skidpad"
    result["skidpad_ransac"] = Module("Skidpad RANSAC", "Planning", "/planning/skidpad_ransac/path",
        ["/usr/bin/python3", "-m", "asurt_gazebo.bundled.planning_skidpad.path_gen",
         "--ros-args", "--params-file", str(ransac / "params.yaml")],
        dependencies=["fake_map"], remaps={f"/planning/skidpad/{name}": f"/planning/skidpad_ransac/{name}"
                                                   for name in ("path", "status", "markers")})
    return result


def stop_process(process, interrupt_timeout=5):
    if process.poll() is not None:
        return
    for sig, seconds in ((signal.SIGINT, interrupt_timeout), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=seconds)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


class Session:
    def __init__(self, domain=87, config=CONFIG, state=STATE):
        if not 0 <= domain <= 232:
            raise ValueError("ROS domain must be between 0 and 232.")
        self.domain, self.config, self.state = domain, config, state
        self.state.mkdir(parents=True, exist_ok=True)
        self.lockfile = (self.state / f"domain-{domain}.lock").open("a")
        try:
            fcntl.flock(self.lockfile, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            self.lockfile.close()
            raise RuntimeError(f"Another Gazebo System Manager is open on ROS domain {domain}. "
                               "Close that manager window, then reopen the desktop shortcut.") from exc
        self.bag_receipt = self.state / f"domain-{domain}-bag-session.json"
        self.bag_receipt.unlink(missing_ok=True)
        self.partition = f"asurt-gz-{domain}-{uuid4().hex}"
        os.environ["GZ_PARTITION"] = self.partition
        os.environ["ROS_DOMAIN_ID"] = str(domain)
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        self.env = dict(os.environ, ASURT_ROS_DOMAIN_ID=str(domain))
        self.bundled = bundled_modules()
        inherited = json_get(config / "module-bundled-commands.json", {})
        self.local = {}
        for ident, data in json_get(config / "module-sources.json", {}).items():
            module = Module(**data)
            if inherited.get(ident) == {"argv": module.argv, "setup": module.setup}:
                module = replace(module, inherit_command=True)
            self.local[ident] = module
        self.enabled = set(json_get(config / "modules.json", []))
        self.selected = json_get(config / "planner.json", "")
        self.sim_settings = sim_settings.validate(json_get(config / "sim-settings.json", {}))
        self.camera = json_get(config / "camera.json", {"backend": "yolo26", "model": "", "confidence": .30})
        self.processes = {}
        self.failures = {}
        self.rviz_view = None
        self.server = self.bridge = self.transport = self.world = self.run = None
        self.vehicle_file = self.vehicle_model = self.course = self.sensors = self.driving_video = None
        self.course_is_circuit = False
        self.owned_cones = set()
        self.fixed_cones = []
        self.weather_name = "Clear"
        self.launch_weather = None
        self.selection = None
        self.authored_gate = None

    @property
    def modules(self):
        modules = dict(self.bundled)
        for ident, local in self.local.items():
            stock = self.bundled.get(ident)
            if local.inherit_command and stock:
                local = replace(local, argv=stock.argv, setup=stock.setup, using_asurt=stock.using_asurt)
            modules[ident] = local
        return modules

    @property
    def uses_circuit_planner(self):
        if not self.course_is_circuit or self.selected or CIRCUIT_PLANNER not in self.bundled:
            return False
        if {ACCELERATION_PLANNER, CIRCUIT_PLANNER} & self.local.keys():
            return False
        planners = {ident for ident, module in self.modules.items() if ident in self.enabled and module.group == "Planning"}
        return planners == {ACCELERATION_PLANNER}

    @property
    def active_modules(self):
        if self.uses_circuit_planner:
            return (self.enabled - {ACCELERATION_PLANNER}) | {CIRCUIT_PLANNER}
        return self.enabled

    @property
    def camera_model_path(self):
        model = camera_model_key(self.camera["model"]) or next(iter(CAMERA_MODELS.values()))
        return str(PERCEPTION / "Models" / model) if model in CAMERA_MODELS.values() else model

    @property
    def running(self):
        return self.server is not None and self.server.poll() is None and self.bridge is not None

    def switch_world(self, selection, profile, headless, meshes):
        if self.running:
            self.wait_stationary()
        self.stop()
        return self.track_boot(selection, profile, headless, meshes)

    def start_driving_session(self, selection, profile, headless, meshes):
        if self.running:
            self.wait_stationary()
        self.stop()
        return self.track_boot(selection, profile, headless, meshes, render_sensors=headless, driving=not headless)

    def track_boot(self, selection, profile, headless, meshes, render_sensors=False, driving=False):
        from .transport import Transport
        from .bridge import Bridge
        from .sensors import Sensors

        if self.server is not None:
            raise RuntimeError("Stop the current Gazebo session first.")
        if not shutil.which("gz"):
            raise RuntimeError("Gazebo Harmonic is missing. See Gazebo System Manager setup.")
        self.run = Path(mkdtemp(prefix=time.strftime("%Y%m%d-%H%M%S-"), dir=self.state))
        self.selection = selection
        self.world, sdf = prepare_world(selection, self.run, headless and not (render_sensors or driving), driving=driving)
        self.vehicle_file = prepare_vehicle(profile, self.run, meshes, driving=driving)
        self.vehicle_model = prepare_spawn_model(self.vehicle_file)
        self.fixed_cones = authored_cones(self.world)
        self.authored_gate = (0., 0., 0., 3.) if selection == "skidpad" else None
        model_dirs = [WORLDS / f"salma/{name}/models" for name in ("skidpad", "acceleration")]
        self.env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(
            [*(str(path) for path in model_dirs), self.env.get("GZ_SIM_RESOURCE_PATH", "")]).rstrip(os.pathsep)
        json_save(self.run / "session.json", {"world": selection, "domain": self.domain,
            "partition": self.partition, "vehicle_profile": profile, "start": self.world.start,
            "vehicle_meshes": str(meshes) if meshes else None, "headless": headless, "driving_window": driving,
            "enabled_modules": sorted(self.enabled), "planner": self.selected})
        try:
            args = ["gz", "sim", "-v", "3", "-s"]
            if driving or (headless and render_sensors):
                args.append("--headless-rendering")
            self.server = self.process("gazebo", [*args, str(sdf)])
            self.transport = Transport(self.world.name)
            self.transport.wait_models(process=self.server, seconds=35)
            # Start physics with the vehicle absent, then spawn it with its native brake watchdog.
            self.transport.pause(False)
            start = sim_settings.perturb_spawn(self.world.start, self.sim_settings)
            self.transport.spawn_vehicle(self.vehicle_model, start)
            json_save(self.run / "start-pose.json", {"pose": start, "settings": self.sim_settings})
            self.bridge = Bridge(self.transport, self.domain)
            self.sensors = Sensors(self.bridge, self.vehicle_file, sdf)
            self.bridge.cones = list(self.fixed_cones)
            self.bridge.set_gate(self.authored_gate)
            self.weather_name = "Clear"
            self.launch_weather = self.weather_state()
            self.configure_planner()
            self.wait_stationary()
            self.reconcile()
            if driving:
                from .driving import DrivingVideo
                self.driving_video = DrivingVideo(self.transport.node)
                if self.fixed_cones:
                    self.transport.frame_course(self.fixed_cones)
                if not self.driving_video.ready.wait(timeout=15):
                    raise RuntimeError(f"No image from the Gazebo driving camera. See {self.run / 'gazebo.log'}")
            elif not headless:
                self.open_viewer()
            json_save(self.bag_receipt, {"phase": "ready", "ros_domain_id": self.domain,
                                        "state": str(self.run), "server_pid": self.server.pid})
        except Exception:
            self.stop()
            raise
        return f"Ready · {self.world.name} · ROS {self.domain}"

    def open_viewer(self):
        """Open the installed Harmonic GUI and aim its initial view at the hero."""
        gui = self.processes.get("gazebo_gui")
        if gui and gui.poll() is None:
            return "Gazebo window is already running."
        gz = Path(shutil.which("gz")).resolve()
        installed = gz.parent.parent / "share/gz/gz-sim8/gui/gui.config"
        source = Path(self.env.get("ASURT_GZ_GUI_CONFIG", installed))
        if not source.is_file():
            raise RuntimeError(f"Gazebo GUI configuration was not found at {source}.")
        x, y, z, yaw = self.world.start
        with self.bridge.lock:
            if self.bridge.odom:
                pose = self.bridge.odom.pose.pose
                x, y, z = pose.position.x, pose.position.y, pose.position.z
                q = pose.orientation
                yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        camera = f"{x-6*math.cos(yaw)} {y-6*math.sin(yaw)} {z+3} 0 0.42 {yaw}"
        config = re.sub(r"<camera_pose>[^<]*</camera_pose>", f"<camera_pose>{camera}</camera_pose>",
                        source.read_text())
        config = config.replace('show_again="true"', 'show_again="false"')
        gui_config = self.run / "gui.config"
        gui_config.write_text(config)
        viewer_log = self.run / "viewer.log"
        offset = viewer_log.stat().st_size if viewer_log.exists() else 0
        self.processes["gazebo_gui"] = gui = self.process(
            "viewer", ["gz", "sim", "-g", "-v", "3", "--gui-config", str(gui_config)])
        deadline = time.monotonic() + 18
        while time.monotonic() < deadline:
            if gui.poll() is not None:
                break
            if any(topic.startswith("/gui/camera/") for topic in self.transport.node.topic_list()):
                with viewer_log.open() as stream:
                    stream.seek(offset)
                    log = re.sub(r"\x1b\[[0-9;]*m", "", stream.read())
                if "Loaded plugin [GzSceneManager]" in log:
                    self.follow_vehicle()
                    return "Gazebo viewer connected."
                if "Failed to load plugin [GzSceneManager]" in log:
                    break
            time.sleep(.1)
        stop_process(gui)
        with viewer_log.open() as stream:
            stream.seek(offset)
            errors = [re.sub(r"\x1b\[[0-9;]*m", "", line).strip()
                      for line in stream if "[Err]" in line or "failed" in line.lower()]
        reason = errors[-1] if errors else "The viewer did not advertise its camera."
        raise RuntimeError(f"Gazebo viewer failed to open. {reason} See {viewer_log}")

    def follow_vehicle(self, pose=None):
        try:
            self.transport.follow_vehicle(pose)
        except RuntimeError as exc:
            with (self.run / "viewer.log").open("a") as log:
                log.write(f"{exc}\n")

    def process(self, name, argv, cwd=None, env=None):
        log_dir = self.run if self.running or name in {"gazebo", "viewer"} else self.state / "tools"
        log_dir.mkdir(parents=True, exist_ok=True)
        with (log_dir / f"{name}.log").open("ab") as log:
            return subprocess.Popen(argv, cwd=cwd, env=env or self.env, stdin=subprocess.DEVNULL,
                                    stdout=log, stderr=subprocess.STDOUT, start_new_session=True)

    def stop(self):
        try:
            self.bag_receipt.unlink(missing_ok=True)
            if self.bridge:
                self.bridge.hold()
            for key, process in reversed(list(self.processes.items())):
                stop_process(process, interrupt_timeout=20 if key == "bags" else 5)
            if self.driving_video:
                self.driving_video.close()
                self.driving_video = None
            if self.sensors:
                self.sensors.close()
                self.sensors = None
            if self.bridge:
                self.bridge.close()
        finally:
            if self.server:
                stop_process(self.server)
            self.processes.clear()
            self.failures.clear()
            self.server = self.bridge = self.transport = self.world = None
            self.course = None
            self.course_is_circuit = False
            self.owned_cones.clear()
        return "Gazebo stopped"

    def close(self):
        try:
            self.stop()
        finally:
            self.lockfile.close()

    def require_running(self):
        if not self.running:
            raise RuntimeError("Start a Gazebo session first.")

    def wait_stationary(self, start=None, after=0.):
        self.bridge.hold()
        deadline = time.monotonic() + 10
        settled_since = None
        while time.monotonic() < deadline:
            if self.server.poll() is not None:
                raise RuntimeError(f"Gazebo exited. See {self.run / 'gazebo.log'}.")
            with self.bridge.lock:
                if self.bridge.odom_at > after and self.bridge.stationary():
                    if start is None:
                        return
                    x, y, yaw = self.parked_pose()
                    if (math.hypot(x - start[0], y - start[1]) < .10
                            and abs(math.remainder(yaw - start[3], math.tau)) < .05):
                        stamp = self.bridge.odom_at
                        if settled_since is None:
                            settled_since = stamp
                        if stamp - settled_since >= .20:
                            return
                    else:
                        settled_since = None
                else:
                    settled_since = None
            time.sleep(.05)
        with self.bridge.lock:
            actual = self.parked_pose() if self.bridge.stationary() else None
        if start is not None and actual is not None:
            x, y, yaw = actual
            raise RuntimeError(f"Car stopped at ({x:.2f}, {y:.2f}) m, heading {math.degrees(yaw):.1f}°. "
                               f"Expected ({start[0]:.2f}, {start[1]:.2f}) m, heading {math.degrees(start[3]):.1f}°.")
        raise RuntimeError("Waiting for fresh odometry from a stopped car timed out. See the simulator log.")

    def preview(self, cones, placement):
        return place_track(cones, placement, WORLDS_BY_ID[self.selection or "empty"].bounds)

    @staticmethod
    def cone_overlaps_car(cone, pose):
        x, y, angle = pose
        dx, dy = cone.x - x, cone.y - y
        c, s = math.cos(angle), math.sin(angle)
        return abs(c * dx + s * dy - .2985) < 1.60 and abs(c * dy - s * dx - .0379) < .89

    def parked_pose(self):
        if not self.bridge:
            return None
        with self.bridge.lock:
            if not self.bridge.odom:
                return None
            pose = self.bridge.odom.pose.pose
            q = pose.orientation
            angle = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
            return pose.position.x, pose.position.y, angle

    def supported_placement(self, cones, placement):
        bounds = WORLDS_BY_ID[self.selection or "empty"].bounds
        pose = self.parked_pose()
        centered = fit_placement(cones, replace(placement, fixed_z=None), bounds)
        for anchor in (replace(placement, fixed_z=None), centered):
            for radius in (0., 2., 4., 8., 12., 20.):
                for angle in range(0, 360, 45) if radius else (0,):
                    theta = math.radians(angle)
                    candidate = replace(anchor, x=anchor.x+radius*math.cos(theta),
                                        y=anchor.y+radius*math.sin(theta))
                    try:
                        placed = place_track(cones, candidate, bounds)
                    except ValueError:
                        continue
                    if not pose or not any(self.cone_overlaps_car(cone, pose) for cone in placed):
                        return candidate
        raise ValueError("Could not fit the track on the asphalt clear of the car. Try a smaller scale or reposition the car.")

    def spawn_track(self, cones, placement):
        self.require_running()
        if self.selection != "empty":
            raise RuntimeError("Live track import uses the Empty Asphalt world.")
        placed = self.preview(cones, placement)
        self.wait_stationary()
        pose = self.parked_pose()
        if pose and any(self.cone_overlaps_car(cone, pose) for cone in placed):
            raise ValueError("A cone would overlap the parked car. Click Find ground-supported placement, then spawn.")
        if self.owned_cones:
            self.clear_track()
        prefix = "asurt_track_" + uuid4().hex
        named = [(f"{prefix}_{i}", cone) for i, cone in enumerate(placed)]
        self.owned_cones = {name for name, _ in named}
        try:
            self.transport.spawn_course(named, process=self.server)
        except Exception:
            if self.running:
                self.remove_owned()
            raise
        self.course = placed
        self.course_is_circuit = is_closed_circuit(placed)
        self.bridge.set_gate(None)
        with self.bridge.lock:
            self.bridge.cones = placed
        json_save(self.run / "layout.json", {"entities": sorted(self.owned_cones),
                  "placement": asdict(placement), "cones": [asdict(cone) for cone in placed]})
        self.reconcile()
        return f"Spawned {len(placed)} cones"

    def remove_owned(self):
        names = self.transport.models()
        for name in sorted(self.owned_cones & names):
            self.transport.remove(name)
        self.transport.wait_models(absent=self.owned_cones, process=self.server)
        self.owned_cones.clear()

    def clear_track(self):
        self.require_running()
        self.wait_stationary()
        try:
            self.remove_owned()
        finally:
            # Withdraw map and movement authority even if Gazebo only removed part of the layout.
            with self.bridge.lock:
                self.bridge.cones = list(self.fixed_cones)
            self.bridge.set_gate(None)
            self.course = None
            self.course_is_circuit = False
            self.configure_planner()
        (self.run / "layout.json").unlink(missing_ok=True)
        self.reconcile()
        return "Imported track cleared"

    def preview_car_start(self, explicit=None, *, start_offset=-2., course=None):
        world = self.world or WORLDS_BY_ID["empty"]
        course = self.course if course is None else course
        if not math.isfinite(start_offset):
            raise ValueError("Car start offset must be finite.")
        gate = None
        if explicit is not None:
            x, y, yaw = explicit
            if not all(math.isfinite(value) for value in explicit):
                raise ValueError("Car position and heading must be finite.")
            start = (x, y, .026, math.radians(yaw))
        elif course:
            gate = start_gate(course)
            x, y, yaw, _ = gate
            start = (x + start_offset * math.cos(yaw), y + start_offset * math.sin(yaw), .026, yaw)
        else:
            start, gate = world.start, self.authored_gate
        xmin, xmax, ymin, ymax = world.bounds
        if not (xmin + 2 <= start[0] <= xmax - 2 and ymin + 2 <= start[1] <= ymax - 2):
            raise ValueError("The selected car position leaves the asphalt.")
        x, y, _, yaw = start
        if any(self.cone_overlaps_car(cone, (x, y, yaw)) for cone in course or self.fixed_cones):
            raise ValueError("The start pose overlaps a cone. Adjust the start offset or placement.")
        return start, gate

    def place_car(self, explicit=None, *, start_offset=-2., expected_course=None):
        self.require_running()
        if expected_course is not None and self.course != expected_course:
            raise ValueError("Spawn this track at its current placement before positioning the car.")
        with self.bridge.lock:
            self.bridge.placement_in_progress = True
            self.bridge.hold()
            self.bridge.set_gate(None)
        try:
            return self.place_parked_car(explicit, start_offset)
        finally:
            with self.bridge.lock:
                self.bridge.placement_in_progress = False

    def place_parked_car(self, explicit, start_offset):
        self.wait_stationary()
        start, gate = self.preview_car_start(explicit, start_offset=start_offset)
        if any(self.sim_settings[key] for key in sim_settings.SPAWN_KEYS):
            disturbed = sim_settings.perturb_spawn(start, self.sim_settings)
            x, y, z, yaw = disturbed
            self.preview_car_start((x, y, math.degrees(yaw)))
            start = disturbed
        with self.bridge.lock:
            self.sensors.previous_motion = None
            self.bridge.manual_reverse = False
        if CAR in self.transport.models():
            # Keep the live camera nodes attached. Recreating depth sensors
            # during placement can invalidate Gazebo's Ogre compositor.
            self.transport.place_vehicle(start)
        else:
            self.transport.spawn_vehicle(self.vehicle_model, start)
        self.wait_stationary(start, after=time.monotonic())
        # Reset planners that anchor their working frame to the first odometry sample.
        for ident in list(self.processes):
            if ident in self.modules and self.modules[ident].group in {"Planning", "Control"}:
                self.stop_module(ident)
        self.reconcile()
        viewer = self.processes.get("gazebo_gui")
        if viewer and viewer.poll() is None:
            self.follow_vehicle(start)
        self.wait_stationary(start)
        self.bridge.set_gate(gate)
        json_save(self.run / "start-pose.json", {"pose": start, "gate": gate})
        message = "Car placed and held on the brake"
        if gate and self.uses_circuit_planner:
            message += " · Classical planner selected for this circuit"
        return message

    def weather(self, preset):
        self.require_running()
        for command in ("dust density 0", *PRESETS[preset]):
            self.weather_command(command)
        self.weather_name = preset
        json_save(self.run / "weather.json", {"preset": preset, "dry_grip": self.transport.road_grip})
        return f"Weather set to {preset}"

    def weather_command(self, command):
        self.require_running()
        reply = self.transport.weather(command)
        if reply.lower().startswith("error"):
            raise ValueError(reply)
        with (self.run / "weather.log").open("a") as out:
            out.write(f"{time.time():.3f} {command!r} {reply}\n")
        return reply

    def weather_state(self):
        from .weather import parse_weather

        self.require_running()
        report = self.transport.drive_report or ()
        return dict(parse_weather(self.transport.weather("status")), world=self.selection,
                    preset=self.weather_name, road_grip=self.transport.road_grip,
                    grip_target=self.transport.effective_road_grip,
                    applied_grip=self.transport.applied_grip, tyre_c=report[9] if len(report) >= 10 else None)

    def weather_preset_state(self, preset):
        self.weather(preset)
        return self.weather_state()

    def restore_weather(self):
        from .weather import NUMERIC, SWITCHES

        if self.launch_weather is None:
            return self.weather_preset_state("Clear")
        self.set_weather({key: self.launch_weather[key] for key in (*NUMERIC, *SWITCHES)})
        self.weather_name = "Launch weather"
        return self.weather_state()

    def set_weather(self, changes):
        from .weather import validated_weather

        changes = validated_weather(changes)
        current = self.weather_state()
        commands = []
        if {"sun_bearing", "sun_elevation"} & changes.keys():
            bearing = changes.get("sun_bearing", current["sun_bearing"])
            altitude = changes.get("sun_elevation", current["sun_elevation"])
            commands.append(f"sun direction {(bearing + 180) % 360:g} {altitude:g}")
        for key, command in (("intensity", "sun intensity"), ("spin", "sun spin"), ("sweep", "sun sweep"),
                             ("rain_rate", "rain rate"), ("fog_rate", "fog rate"), ("air_c", "air temperature"),
                             ("cloud_base", "cloud cover"), ("fog_visibility", "fog visibility"),
                             ("dust", "dust density"), ("wetness_pct", "road wetness"),
                             ("standing_water_pct", "road water")):
            if key in changes:
                commands.append(f"{command} {changes[key]:g}")
        for key, command in (("shadows", "sun shadows"), ("auto", "sun auto"), ("night", "sun night"),
                             ("rain", "rain"), ("fog", "fog")):
            if key in changes:
                commands.append(f"{command} {'on' if changes[key] else 'off'}")
        for command in commands:
            self.weather_command(command)
        if "road_grip" in changes:
            self.transport.road_grip = changes["road_grip"]
        if changes:
            self.weather_name = "Custom"
            json_save(self.run / "weather.json", {"preset": self.weather_name, "dry_grip": self.transport.road_grip})
        return self.weather_state()

    def save_module(self, ident, module, editing=False):
        existing = self.modules.get(ident)
        stock = self.bundled.get(ident)
        if not editing and existing:
            raise ValueError("This module ID already exists. Select Update module to edit it.")
        if existing and ident in self.bundled and not existing.argv:
            raise ValueError("This integrated Gazebo module does not have a local executable.")
        self.validate_module(ident, module)
        self.stop_module(ident)
        inherit_command = stock is not None and module.argv == stock.argv and module.setup == stock.setup
        self.local[ident] = replace(module, inherit_command=inherit_command)
        self.persist_modules()
        self.reconcile()
        return f"Saved module {ident}"

    def persist_modules(self):
        sources, inherited = {}, {}
        for ident, module in self.local.items():
            data = asdict(module)
            if data.pop("inherit_command"):
                inherited[ident] = {"argv": module.argv, "setup": module.setup}
            sources[ident] = data
        # Keep the executable fallback readable by earlier Gazebo releases.
        json_save(self.config / "module-sources.json", sources)
        json_save(self.config / "module-bundled-commands.json", inherited)

    def validate_module(self, ident, module):
        if not re.fullmatch(r"[a-zA-Z][a-zA-Z0-9_]{0,51}", ident) or ident in {"bags", "rosbag", "gazebo_gui", "rviz", "trackdraw", "topics", "mpc"}:
            raise ValueError("Module ID must start with a letter and contain only letters, numbers or underscores.")
        if module.group not in {"Perception", "Mapping", "Planning", "Control", "Other"}:
            raise ValueError("Unknown module group.")
        if not module.argv or not all(isinstance(arg, str) for arg in module.argv):
            raise ValueError("argv must be an array of executable arguments.")
        stock = self.bundled.get(ident)
        if not ((stock is not None and module.argv == stock.argv) or
                (Path(module.argv[0]).is_absolute() and os.access(module.argv[0], os.X_OK)) or
                (module.using_asurt and module.argv[0] == "bash" and len(module.argv) > 1 and
                 Path(module.argv[1]).is_file())):
            raise ValueError("argv must start with the absolute path to an executable.")
        if module.setup and not Path(module.setup).expanduser().is_file():
            raise ValueError("The ROS setup file does not exist.")
        if not TOPIC.fullmatch(module.topic):
            raise ValueError("Primary topic must be an absolute ROS name.")
        for value in (*module.remaps, *module.remaps.values(), *module.known_topics):
            if not TOPIC.fullmatch(value):
                raise ValueError(f"Invalid topic {value!r}")
        if module.group == "Control" and not all(TOPIC.fullmatch(v) for v in
                                                  (module.planner_input, module.command_output)):
            raise ValueError("Controllers need absolute planner_input and command_output topics.")
        if "/drive" in module.remaps.values() or module.topic == "/drive":
            raise ValueError("Only the managed relay can publish /drive.")
        if ident in module.dependencies or set(module.dependencies) - self.modules.keys():
            raise ValueError("Choose existing dependencies other than the module itself.")
        pending, visited = list(module.dependencies), set()
        while pending:
            dependency = pending.pop()
            if dependency == ident:
                raise ValueError("Module dependencies form a cycle.")
            if dependency not in visited:
                pending.extend(self.modules[dependency].dependencies)
                visited.add(dependency)

    def restore_module(self, ident):
        if ident not in self.bundled or ident not in self.local:
            raise ValueError("Select a module with a local override and a bundled build.")
        self.stop_module(ident)
        del self.local[ident]
        self.persist_modules()
        self.reconcile()
        return f"Restored bundled build for {ident}."

    def save_sim_settings(self, values, planner):
        settings = sim_settings.validate(values)
        self.select(planner)
        self.sim_settings = settings
        json_save(self.config / "sim-settings.json", settings)
        self.reconcile()
        return "Sim settings saved."

    def save_camera(self, backend, model, confidence):
        if backend not in {"off", "hsv", "yolo26"} or not .05 <= confidence <= .95:
            raise ValueError("Choose a detector and set confidence between 0.05 and 0.95.")
        model = camera_model_key(model)
        bundled = model in CAMERA_MODELS.values()
        path = (PERCEPTION / "Models" / model) if bundled else (Path(model).expanduser() if model else None)
        if backend == "yolo26" and path and (path.suffix.lower() != ".onnx" or not path.is_file()):
            raise ValueError("Select a readable YOLO26 ONNX file.")
        settings = {"backend": backend, "model": str(path.resolve()) if path else "", "confidence": confidence}
        if settings != self.camera:
            json_save(self.config / "camera.json", settings)
            self.camera = settings
            if "stereo" not in self.local:
                self.stop_module("stereo")
            self.reconcile()
        return "ZED camera settings saved."

    def unregister(self, ident):
        if ident not in self.local:
            raise ValueError("Only local registrations can be removed.")
        using = [module.label for module in self.modules.values() if ident in module.dependencies]
        if using:
            raise ValueError(f"Remove the dependency from {', '.join(using)} first.")
        self.stop_module(ident)
        self.enabled.discard(ident)
        del self.local[ident]
        self.persist_modules()
        json_save(self.config / "modules.json", sorted(self.enabled))
        self.reconcile()
        return f"Unregistered {ident}"

    def toggle(self, ident):
        module = self.modules[ident]
        if module.group == "Planning":
            self.enabled = self.active_modules.copy()
        if ident in self.enabled:
            self.enabled.remove(ident)
        else:
            if module.group in {"Control", "Mapping"}:
                for other in self.modules:
                    if self.modules[other].group == module.group:
                        self.enabled.discard(other)
            self.enabled.add(ident)
        json_save(self.config / "modules.json", sorted(self.enabled))
        self.reconcile()
        return f"{module.label}: {'on' if ident in self.enabled else 'off'}"

    def toggle_group(self, group, enabled):
        members = {key for key, module in self.modules.items() if module.group == group}
        if enabled and group in {"Control", "Mapping"}:
            raise ValueError("Select one controller or map provider.")
        if group == "Planning":
            self.enabled = self.active_modules.copy()
        if enabled:
            self.enabled.update(members)
        else:
            self.enabled.difference_update(members)
        json_save(self.config / "modules.json", sorted(self.enabled))
        self.reconcile()
        return f"{group} modules {'enabled' if enabled else 'disabled'}."

    def is_local(self, ident):
        return ident in self.local

    def select(self, ident):
        if ident and (ident not in self.modules or self.modules[ident].group != "Planning"):
            raise ValueError("Choose a registered planner.")
        self.selected = ident
        json_save(self.config / "planner.json", ident)
        self.reconcile()
        return "Planner selection saved"

    def configure_planner(self):
        if self.bridge:
            active = self.active_modules
            choices = [key for key, value in self.modules.items() if
                       key in active and value.group == "Planning"]
            selected = self.selected if self.selected in choices else ""
            if not self.selected and len(choices) == 1:
                selected = choices[0]
            hint = "The Acceleration planner needs a straight. Choose Classical Cone Path Planner for this circuit." if (
                selected == ACCELERATION_PLANNER and self.course_is_circuit and selected not in self.local) else ""
            self.bridge.select_planner(self.modules[selected].topic if selected else "", hint)

    def configure_controller(self, valid):
        controllers = [key for key in valid if self.modules[key].group == "Control"]
        ident = controllers[0] if len(controllers) == 1 else ""
        fs26 = self.uses_fs26_executable(ident)
        self.bridge.select_controller(ident, vehicle_frame=fs26,
                                      unstamped=fs26 and ident == "control_fs26_simple")

    def uses_fs26_executable(self, ident):
        return (ident in FS26_CONTROLLERS and ident in self.bundled and
                self.modules[ident].argv[:1] == self.bundled[ident].argv[:1])

    def stop_module(self, ident):
        process = self.processes.pop(ident, None)
        if process:
            if self.bridge:
                self.bridge.hold()
            stop_process(process)

    def reconcile(self):
        if not self.running:
            return
        self.configure_planner()
        active = self.active_modules
        valid = set()
        ordered = []
        while True:
            additions = [key for key, value in self.modules.items() if key in active
                         and key not in valid
                         and not (key == "zed_converter" and "stereo" not in self.local and self.camera["backend"] == "off")
                         and set(value.dependencies) <= (
                             valid | ({"fake_map"} if "fake_slam" in valid else set()))]
            if not additions:
                break
            valid.update(additions)
            ordered.extend(additions)
        self.configure_controller(valid)
        for key in reversed(list(self.processes)):
            if key in self.modules and key not in valid:
                self.stop_module(key)
        mode = next((key for key in sim_settings.MODES if key in valid), "")
        active_mode = getattr(self.bridge, "map_mode", "")
        if mode != active_mode:
            self.bridge.hold()
            for key in valid:
                if "fake_map" in self.modules[key].dependencies:
                    self.stop_module(key)
        self.bridge.configure_map(mode, self.sim_settings, self.partition)
        for group in ("inertial", "stereo", "lidar"):
            self.sensors.set_enabled(group, group in valid and group not in self.local)
        internal = {"fake_map", "fake_slam", "inertial", "lidar", "stereo"}
        if (PERCEPTION_WORKSPACE / "perception-env.sh").is_file() or "stereo" in self.local:
            internal.remove("stereo")
        watched = (valid - internal) - ({"stereo"} if "stereo" not in self.local else set())
        self.bridge.watch_topics(self.modules[key].topic for key in watched)
        for key in ordered:
            if key in internal:
                continue
            if key not in self.processes or self.processes[key].poll() is not None:
                try:
                    self.start_module(key)
                    self.failures.pop(key, None)
                except (OSError, ValueError) as exc:
                    self.failures[key] = str(exc)

    def start_module(self, ident):
        module = self.modules[ident]
        remaps = dict(module.remaps)
        fs26 = self.uses_fs26_executable(ident)
        if module.group == "Control":
            remaps[module.planner_input] = VEHICLE_REFERENCE if fs26 else REFERENCE
            remaps[module.command_output] = COMMAND
        args = [*module.argv, "--ros-args", "-p", "use_sim_time:=true"]
        if ident == "lidar_cones" and (ident not in self.local or module.inherit_command):
            profile = self.env.get("ASURT_LIDAR_PROFILE", "legacy_box")
            if profile not in LIDAR_PROFILES:
                raise ValueError(f"Unknown LiDAR detection profile {profile}.")
            args.extend(["--params-file", str(LIDAR_CONFIG / LIDAR_PROFILES[profile]), "--log-level", "warn"])
        for source, target in remaps.items():
            args.extend(["-r", f"{source}:={target}"])
        if module.setup:
            args = ["bash", "-c", 'source "$1" && shift && exec "$@"', "ros-setup", module.setup, *args]
        env = dict(self.env)
        if fs26:
            package = FS26_CONTROLLERS[ident][0]
            env["PYTHONPATH"] = os.pathsep.join(filter(None, [str(FS26 / package), str(FS26 / "dependencies"),
                                                              env.get("PYTHONPATH")]))
            env["MPLBACKEND"] = "Agg"
        if ident == "stereo" and ident not in self.local:
            model = self.camera_model_path
            setup = PERCEPTION_WORKSPACE / "perception-env.sh"
            args = ["bash", "-c", 'source "$1" && shift && exec "$@"', "zed-setup", str(setup),
                    "/usr/bin/python3", "-m", "asurt_gazebo.zed_detection", self.camera["backend"], model,
                    str(self.camera["confidence"]), "--ros-args", "-p", "use_sim_time:=true"]
            env["PYTHONPATH"] = os.pathsep.join(filter(None, [str(Path(__file__).resolve().parents[1]),
                str(PERCEPTION / "Dependencies/onnxruntime"), env.get("PYTHONPATH")]))
            env["ASURT_INFERENCE_BACKEND"] = "cpu"
        if module.using_asurt:
            args = [str(ASURT / "bin/asurt"), "exec", *args]
        if ident == "team_mpc":
            # The shared launcher reads tuning state under XDG_CONFIG_HOME/asurt.
            env["XDG_CONFIG_HOME"] = str(self.config / "mpc")
        self.processes[ident] = self.process(ident, args, env=env)

    def module_status(self, ident):
        if ident not in self.active_modules:
            return "Off"
        if not self.running:
            return "Enabled for next run"
        if ident in self.failures:
            return self.failures[ident]
        module = self.modules[ident]
        process = self.processes.get(ident)
        if ident == "zed_converter" and not process and self.camera["backend"] == "off" and "stereo" not in self.local:
            return "ZED detection is off"
        if process and process.poll() is not None:
            return f"Exited ({process.returncode})"
        if not process and ident not in {"fake_map", "fake_slam", "inertial", "stereo", "lidar"}:
            return "Waiting for dependencies"
        return self.bridge.message_status(module.topic)

    def start_bag(self):
        self.require_running()
        if "rosbag" in self.processes and self.processes["rosbag"].poll() is None:
            raise RuntimeError("A bag is already recording.")
        target = self.run / f"bag-{time.time_ns()}"
        self.processes["rosbag"] = self.process("rosbag", ["ros2", "bag", "record", "--all", "-o", str(target)])
        return f"Recording {target.name}"

    def stop_bag(self):
        if "rosbag" in self.processes:
            stop_process(self.processes.pop("rosbag"))
        return "Bag finalized"

    def tool(self, tool, view="Perception"):
        if tool not in {"mpc", "trackdraw", "bags"}:
            self.require_running()
        keys = {"topics": ["ros2", "topic", "list", "-t"]}
        if tool == "rviz":
            from .rviz_presets import write_preset

            current = self.processes.get("rviz")
            if current and current.poll() is None:
                if self.rviz_view == view:
                    return f"RViz {view} preset is already open."
                stop_process(current)
            runtime_config = self.run / f"Gazebo-{view}.rviz"
            write_preset(runtime_config, view, self.bridge.planner_topic)
            keys["rviz"] = ["rviz2", "-d", str(runtime_config), "--ros-args", "-p", "use_sim_time:=true"]
            self.rviz_view = view
        if tool == "mpc":
            args = [str(ASURT / "bin/asurt"), "exec", "/usr/bin/python3",
                    str(STOCK / "RViz/mpc_tuning_panel.py")]
            env = dict(self.env, XDG_CONFIG_HOME=str(self.config / "mpc"))
        elif tool == "bags":
            if not (STOCK / "ROS Bags/ros_bags.py").is_file():
                raise RuntimeError("The installed ASURT ROS Bags tool is missing.")
            args = ["/usr/bin/python3", "-m", "asurt_gazebo.bags", str(self.bag_receipt), str(self.config / "bags")]
            env = dict(self.env, PYTHONPATH=os.pathsep.join(filter(None, [
                str(Path(__file__).resolve().parents[1]), self.env.get("PYTHONPATH")])))
        elif tool == "trackdraw":
            args = [str(ASURT / "bin/asurt"), "trackdraw"]
            env = self.env
        else:
            args, env = keys[tool], self.env
        if tool in self.processes and self.processes[tool].poll() is None:
            return f"{tool} is already open"
        self.processes[tool] = self.process(tool, args, env=env)
        return f"Opened RViz {view} preset." if tool == "rviz" else f"Opened {tool}"
