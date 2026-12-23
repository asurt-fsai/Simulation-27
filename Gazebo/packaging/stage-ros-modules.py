#!/usr/bin/env python3
"""Package the shared ROS modules used by Gazebo from an ASURT module export."""
import argparse
from pathlib import Path
import shutil
import subprocess
from tempfile import TemporaryDirectory

PERCEPTION = Path("Simulation/Systems/Perception")
WORKSPACE = PERCEPTION / "Workspace/autonomy_integration"
PLANNING = Path("Simulation/Systems/PathPlanning")
UNDERLAY = Path("Simulation/Systems/Common/ROSUnderlays/fs-system-26-test-build/install")
# These inputs are reusable ASURT algorithms, messages, and tools. The allowlist
# deliberately leaves out simulator launchers, bridges, client libraries, and servers.
DIRECTORIES = (
    UNDERLAY, WORKSPACE / "src/asurt_lidar_perception/config",
    PERCEPTION / "Dependencies/onnxruntime", PERCEPTION / "Models",
    PLANNING / "Workspace/planning_integration/install", PLANNING / "Config",
    "libexec/asurt-fs26", "libexec/asurt-mpc/lib", "libexec/asurt-mpc/share",
    "tools/Trackdraw/fs-trackdraw",
)
FILES = (
    "tools/RViz/mpc_tuning.py", "tools/RViz/mpc_tuning_panel.py", "tools/RViz/run_bundled_mpc.sh",
    "tools/ROS Bags/bag_backend.py", "tools/ROS Bags/ros_bags.py",
)
MODULES = (
    "planning_classical", "planning_acceleration", "planning_skidpad",
    "control_fs26_simple", "control_fs26_adaptive",
)
IGNORE = shutil.ignore_patterns("__pycache__", "*.pyc", ".git", ".venv", "tests")


def copy_directory(source, destination):
    shutil.copytree(source, destination, symlinks=True, ignore=IGNORE)


def stage(source, target):
    for item in DIRECTORIES:
        copy_directory(source / item, target / item)
    for item in FILES:
        destination = target / item
        destination.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source / item, destination)

    overlay = WORKSPACE / "install"
    (target / overlay).mkdir()
    for item in (source / overlay).iterdir():
        if item.is_file():
            shutil.copy2(item, target / overlay / item.name)
        elif item.name in {"zed_msgs", "asurt_lidar_perception", "perception_zed_pkg", "asurt_zed2i_sim"}:
            copy_directory(item, target / overlay / item.name)
    zed = target / overlay / "asurt_zed2i_sim/lib/python3.10/site-packages/asurt_zed2i_sim"
    (zed / "node.py").unlink()
    (target / overlay / "asurt_zed2i_sim/lib/asurt_zed2i_sim/zed2i_sim_node").unlink(missing_ok=True)
    bags = target / "tools/ROS Bags/ros_bags.py"
    bags.write_text("\n".join(line for line in bags.read_text().splitlines()
                              if not line.startswith(("LAUNCH = ", "sys.path.insert(0, str(LAUNCH))"))) + "\n")
    backend = target / "tools/ROS Bags/bag_backend.py"
    backend.write_text(backend.read_text().replace("Start CARLA", "Start Gazebo"))

    registry = target / "tools/RViz/modules.conf"
    rows = [line for line in (source / "tools/RViz/modules.conf").read_text().splitlines()
            if line.split("|", 1)[0] in MODULES]
    if {line.split("|", 1)[0] for line in rows} != set(MODULES):
        raise ValueError("The source bundle is missing a supported Gazebo module.")
    registry.write_text("\n".join(rows) + "\n")
    for row in rows:
        ident, _, launch, *_ = row.split("|")
        if ident.startswith("planning_"):
            name = ident.removeprefix("planning_")
            script = target / launch
            script.parent.mkdir(parents=True, exist_ok=True)
            script.write_text(f'#!/usr/bin/env bash\nset -euo pipefail\n'
                              f'config="$(dirname -- "$0")/../Config/{name}.yaml"\n'
                              f'exec ros2 run asurt_{name}_planning {name}_planner_node '
                              f'--ros-args --params-file "$config" "$@"\n')
            script.chmod(0o755)

    for item in target.rglob("*"):
        if item.is_symlink() and (item.readlink().is_absolute() or not item.resolve().is_relative_to(target)
                                  or not item.exists()):
            raise ValueError(f"Nonportable link in the module archive: {item.relative_to(target)}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("module_export", type=Path)
    parser.add_argument("archive", type=Path)
    args = parser.parse_args()
    with TemporaryDirectory() as temporary:
        target = Path(temporary) / "modules"
        stage(args.module_export.resolve(), target)
        subprocess.run(["tar", "--sort=name", "--mtime=@0", "--owner=0", "--group=0", "--numeric-owner",
                        "--mode=u+rwX,go+rX,go-w", "-czf", str(args.archive.resolve()),
                        "-C", temporary, target.name], check=True)


if __name__ == "__main__":
    main()
