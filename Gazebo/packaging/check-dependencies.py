"""Verify the installed manager, bundled ROS modules and desktop tools."""
import importlib
import os
from pathlib import Path
import shutil
import subprocess
import sys

here = Path(__file__).resolve().parent
for tools in (here / "Gazebo/fsai_sim_tools", here.parent / "fsai_sim_tools"):
    if tools.is_dir():
        sys.path.insert(0, str(tools))
        break

from asurt_gazebo.session import (
    ASURT, CAMERA_MODELS, FS26, FS26_CONTROLLERS, LIDAR_CONFIG, LIDAR_PROFILES, PERCEPTION,
    PERCEPTION_WORKSPACE, STOCK, bundled_modules,
)
from asurt_gazebo.assets import CARS, WORLDS
from asurt_gazebo.track_importer import COMPETITION_TRACKS

errors = []


def check(name, passed):
    print(f"{'OK' if passed else 'MISSING'}  {name}", flush=True)
    if not passed:
        errors.append(name)


def command(name, *args, env=None, contains=None, report=False):
    try:
        result = subprocess.run(args, env=env, capture_output=True, text=True, timeout=30)
        ok = result.returncode == 0 and (contains is None or contains in result.stdout)
        if report and result.stdout:
            print(result.stdout.rstrip())
        if not ok and result.stderr:
            print(result.stderr[-2000:].strip())
    except (OSError, subprocess.TimeoutExpired) as error:
        print(error)
        ok = False
    check(name, ok)


def libraries(path, env=None):
    if not path.is_file():
        check(str(path), False)
        return
    with path.open("rb") as stream:
        elf = stream.read(4) == b"\x7fELF"
    if elf:
        result = subprocess.run(["ldd", str(path)], env=env, capture_output=True, text=True, timeout=20)
        missing = [line.strip() for line in result.stdout.splitlines() if "not found" in line]
        for line in missing:
            print(f"    {line}")
        check(f"Shared libraries for {path.name}", result.returncode == 0 and not missing)
    else:
        check(f"Executable {path.name}", os.access(path, os.X_OK))


def imports(*names):
    for name in names:
        try:
            importlib.import_module(name)
        except (ImportError, OSError) as error:
            print(f"    {error}")
            check(name, False)
        else:
            check(name, True)


def gazebo():
    command("Gazebo Harmonic (Sim 8)", "gz", "sim", "--version", contains="version 8.")
    for name in ("ros2", "rviz2"):
        check(name, shutil.which(name) is not None)
    imports("tkinter", "PIL.ImageTk", "cv2", "numpy", "psutil", "yaml", "rclpy", "rosbag2_py",
            "gz.math7", "gz.msgs10.image_pb2", "gz.transport13", "asurt_gazebo.manager")
    try:
        from rclpy.type_support import check_for_type_support
        from rosidl_runtime_py.utilities import get_message
    except (ImportError, OSError) as error:
        print(error)
        check("ROS message type support", False)
        return
    for name in ("ackermann_msgs/msg/AckermannDriveStamped", "asurt_msgs/msg/LandmarkArray",
                 "nav_msgs/msg/Odometry", "rosgraph_msgs/msg/Clock", "sensor_msgs/msg/PointCloud2"):
        try:
            check_for_type_support(get_message(name))
        except (AttributeError, ImportError, OSError) as error:
            print(f"    {error}")
            check(name, False)
        else:
            check(name, True)
    plugins = Path(os.environ["ASURT_GZ_PLUGIN_DIR"])
    for name in ("asurt-gazebo-drive", "asurt-gazebo-ultra-puck", "weather-controller-system"):
        libraries(plugins / f"lib{name}.so")
    car = Path(os.environ["ASURT_GAZEBO_VEHICLE_MESHES"])
    for name in ("chassis.obj", "front_left.obj", "front_right.obj", "rear_left.obj", "rear_right.obj",
                 "fsai.mtl", "asurt_paint.png", "arl_paint.png", "white_paint.png"):
        check(f"FSAI asset {name}", (car / name).is_file())
    for filename in (CARS / "testing61.urdf", WORLDS / "worlds/empty.sdf",
                     *(WORLDS / f"salma/{name}/worlds/{name}.sdf" for name in ("skidpad", "acceleration")),
                     *COMPETITION_TRACKS.values()):
        check(filename.name, filename.is_file())
    required = {"fake_map", "fake_slam", "stereo", "lidar", "inertial", "zed_converter", "lidar_cones",
                "planning_classical", "planning_acceleration", "planning_skidpad", "skidpad_ransac",
                "team_mpc", *FS26_CONTROLLERS}
    modules = bundled_modules()
    for ident in sorted(required):
        check(f"Manager module {ident}", ident in modules)
        if ident in modules and modules[ident].argv[:1] == ["bash"]:
            check(f"{ident} launcher", Path(modules[ident].argv[1]).is_file())
    ransac = modules.get("skidpad_ransac")
    if ransac:
        imports(ransac.argv[2])
        check("Skidpad RANSAC parameters", Path(ransac.argv[-1]).is_file())
    command("ROS 2 bag CLI", "ros2", "bag", "--help")
    autonomy()


def autonomy():
    try:
        from rclpy.type_support import check_for_type_support
        from zed_msgs.msg import ObjectsStamped
        check_for_type_support(ObjectsStamped)
    except (ImportError, OSError, AttributeError) as error:
        print(error)
        check("zed_msgs/msg/ObjectsStamped", False)
    else:
        check("zed_msgs/msg/ObjectsStamped", True)
    imports("asurt_zed2i_sim.detection", "perception_zed_pkg.conversion_node", "scipy.spatial", "PyQt5.QtSvg",
            "onnxruntime", "sympy", "shapely")
    planning = ASURT / "Simulation/Systems/PathPlanning"
    for module in ("classical", "acceleration", "skidpad"):
        package = f"asurt_{module}_planning"
        libraries(planning / f"Workspace/planning_integration/install/{package}/lib/{package}/{module}_planner_node")
        check(f"{module}.yaml", (planning / "Config" / f"{module}.yaml").is_file())
    sensor = PERCEPTION_WORKSPACE / "install"
    libraries(sensor / "asurt_lidar_perception/lib/asurt_lidar_perception/lidar_perception_node")
    libraries(sensor / "perception_zed_pkg/lib/perception_zed_pkg/conversion_node")
    check("LiDAR profiles", all((LIDAR_CONFIG / filename).is_file() for filename in LIDAR_PROFILES.values()))
    imports("asurt_lidar_perception.node", "asurt_classical_planning.node",
            "asurt_skidpad_planning.node", "asurt_acceleration_planning.node")
    for package, params, _ in FS26_CONTROLLERS.values():
        binary = "simple_pp_node" if package == "simple_pure_pursuit" else "adaptive_pp_node"
        libraries(FS26 / package / "lib" / package / binary)
        check(params, (FS26 / package / "config" / params).is_file())
        sys.path.insert(0, str(FS26 / package))
    sys.path.insert(0, str(FS26 / "dependencies"))
    imports("simple_pure_pursuit.simple_pp_node", "adaptive_purepursuit.adaptive_pp_node")
    mpc = ASURT / "libexec/asurt-mpc"
    environment = dict(os.environ, LD_LIBRARY_PATH=f"{mpc}/lib:{os.environ.get('LD_LIBRARY_PATH', '')}")
    libraries(mpc / "lib/mpc_controller/mpc_controller_node", environment)
    for asset in (mpc / "share/mpc_controller/config/cost.json", STOCK / "RViz/mpc_tuning_panel.py",
                  STOCK / "ROS Bags/ros_bags.py", STOCK / "ROS Bags/bag_backend.py"):
        check(asset.name, asset.is_file())
    sys.path.insert(0, str(ASURT / "tools/Trackdraw/fs-trackdraw/src"))
    imports("trackdraw.window")
    if "onnxruntime" in sys.modules:
        import onnxruntime as ort
        options = ort.SessionOptions()
        options.intra_op_num_threads = options.inter_op_num_threads = 1
        for model in CAMERA_MODELS.values():
            try:
                ort.InferenceSession(str(PERCEPTION / "Models" / model), options,
                                     providers=["CPUExecutionProvider"])
            except Exception as error:
                print(f"    {error}")
                check(model, False)
            else:
                check(f"ZED CPU model {model}", True)


if __name__ == "__main__":
    gazebo()
    if "--check-display" in sys.argv:
        command("Tk desktop display", sys.executable, "-c",
                "import tkinter; root = tkinter.Tk(); root.withdraw(); root.update(); root.destroy()")
        command("Qt desktop display", sys.executable, "-c",
                "from PyQt5.QtWidgets import QApplication; app = QApplication([]); app.processEvents()")
    if errors:
        raise SystemExit(f"Dependency verification failed ({len(errors)} checks).")
