"""Package a channel update using the previous released CARLA and ROS binaries."""

import argparse
import hashlib
import json
from pathlib import Path, PurePosixPath
import re
import subprocess
import tarfile
import tempfile

import asurt_update
import build_release as builder


def startup_checks(archive, names):
    with tarfile.open(archive, "r:gz") as package:
        members = {entry.name.removeprefix("./"): entry for entry in package.getmembers()}
        hashes = {}
        for name in names:
            with package.extractfile(members[name]) as file:
                data = hashlib.sha256()
                for chunk in iter(lambda: file.read(1024 * 1024), b""):
                    data.update(chunk)
                hashes[name] = data.hexdigest()
        return hashes


def pin_compatible_cooked_runtimes(manifest, pin):
    if not pin.is_file():
        return
    runtime = json.loads(pin.read_text())
    baseline = manifest["runtime"]
    if runtime.keys() != baseline.keys():
        raise ValueError("A compatible cook must provide both Windows and Ubuntu runtimes.")
    for platform, item in runtime.items():
        if any(item[key] != baseline[platform][key] for key in ("file", "shipping_sha256")):
            raise ValueError(f"The {platform} cook does not match the released simulator build.")
        if not re.fullmatch(r"testing-\d+|v\d+\.\d+\.\d+-flat", item["tag"]):
            raise ValueError(f"The {platform} cook must reference a published channel asset.")
    manifest["runtime"] = runtime


def copy_changed_files(reference, overlay, bridge_binary=None):
    changes = subprocess.check_output(
        ["git", "diff", "--no-renames", "--name-status", "-z", reference, "HEAD"],
        cwd=builder.REPOSITORY, text=True).split("\0")
    bridge_source = PurePosixPath(builder.BRIDGE_PACKAGE_SOURCE.as_posix())
    for status, name in zip(changes[::2], changes[1::2]):
        path = PurePosixPath(name)
        if path.as_posix() == "CARLA/Modules/FS-System-26.md":
            continue
        if path.as_posix() == "CARLA/Release/inference.py" and status in ("A", "M"):
            builder.copy(builder.REPOSITORY / path, overlay / "bin/inference.py")
            continue
        if path.parts == builder.DRIVING_SOURCE.parts and status in ("A", "M"):
            builder.copy_driving_window(overlay)
            continue
        if path.parts == builder.BRIDGE_CONFIG.parts and status in ("A", "M"):
            builder.copy(builder.REPOSITORY / path, overlay / builder.BRIDGE / "config" / path.name)
            continue
        if path.as_posix() == "CARLA/Modules/Perception/README.md" and status in ("A", "M"):
            builder.copy(builder.REPOSITORY / path, overlay / builder.PERCEPTION / path.name)
            continue
        perception_workspace = PurePosixPath("CARLA/Modules/Perception/Workspace/autonomy_integration")
        if path.is_relative_to(perception_workspace) and status in ("A", "M"):
            relative = path.relative_to(perception_workspace)
            if relative.as_posix() in ("run_camera.sh", "README.md", "scripts/check_perception_contract.py"):
                builder.copy(builder.REPOSITORY / path, overlay / builder.PERCEPTION_WORKSPACE / relative)
                continue
        if (path.is_relative_to(bridge_source) and status in ("A", "M") and bridge_binary
                and path.relative_to(bridge_source).parts[0] in ("CMakeLists.txt", "include", "src", "tests")):
            builder.copy(builder.REPOSITORY / path, overlay / builder.BRIDGE.joinpath(*path.parts[3:]))
            continue
        if path.parts[:2] == ("CARLA", "Modules") and (
                (len(path.parts) > 5 and path.parts[3] == "Modules" and path.parts[4] == "LegacyFS26"
                 and (path.parts[2], path.parts[5]) in {(g, p) for g, p, _, _ in builder.FS26_PACKAGES})
                or (len(path.parts) == 5 and path.parts[3] == "Launch" and
                    path.name in (*builder.FS26_LAUNCHERS.get(path.parts[2], ()),
                                  "fs26_control_pair.py", "fs26_simple_bootstrap.py"))):
            continue
        if (len(path.parts) >= 8 and path.parts[:5] == ("CARLA", "Modules", "Perception", "Adapters", "CARLA")
                and builder.PYTHON_ADAPTERS.get(path.parts[6]) == path.parts[5]
                and status in ("A", "M")):
            package = path.parts[6]
            relative = PurePosixPath(*path.parts[7:])
            if relative.as_posix() in builder.PYTHON_ADAPTER_METADATA[package]:
                builder.copy_python_adapter_metadata(package, relative, overlay)
                continue
            supported = path.name in ("node.py", "weather.py") or (
                package == "asurt_velodyne_sim" and path.name in ("scan.py", "ultra_puck.py")) or (
                package == "asurt_zed2i_sim" and path.name in ("legacy_motion.py", "optics.py", "yolo26.py"))
            if len(relative.parts) == 2 and relative.parts[0] == package and supported:
                builder.copy_python_adapter_file(package, path.name, overlay)
                continue
            if (len(relative.parts) == 2 and relative.parts[0] in ("test", "tests")
                    and path.name.startswith("test_") and path.suffix == ".py"):
                builder.copy(builder.REPOSITORY / path, overlay / builder.PERCEPTION / path.relative_to("CARLA/Modules/Perception"))
                continue
        if path.as_posix() == "CARLA/Modules/SLAM/Launch/run_fake_slam.sh" and status in ("A", "M"):
            builder.copy(builder.REPOSITORY / path, overlay / "Simulation/Systems/SLAM/Launch" / path.name)
            continue
        if path.as_posix() == "CARLA/Simulator/Bridge/scripts/spawn_asurt_hero.py" and status in ("A", "M"):
            builder.copy(builder.REPOSITORY / path, overlay / builder.BRIDGE / "scripts" / path.name)
            continue
        if path.as_posix() == "CARLA/Modules/SLAM/Modules/FakeSLAM/asurt_fake_slam/asurt_fake_slam/node.py" and status in ("A", "M"):
            slam = PurePosixPath("Simulation/Systems/SLAM")
            package = "asurt_fake_slam"
            workspace = slam / "Workspace/slam_integration"
            for target in (slam / path.relative_to("CARLA/Modules/SLAM"),
                           workspace / "src" / package / package / path.name,
                           workspace / "install" / package / "lib/python3.10/site-packages" / package / path.name):
                builder.copy(builder.REPOSITORY / path, overlay / target)
            continue
        if path.parts[:2] == ("CARLA", "Modules") or path.parts[:3] == ("CARLA", "Simulator", "Bridge"):
            raise ValueError(f"{name} requires updated compiled ROS overlays from a full release build.")
        if path.parts[:2] in (("CARLA", "Tools"), ("CARLA", "Assets")):
            if status.startswith("D"):
                raise ValueError(f"Removing {name} from an installed stack requires a full stack build.")
            target = ("tools" if path.parts[1] == "Tools" else "Assets", *path.parts[2:])
            builder.copy(builder.REPOSITORY / path, overlay.joinpath(*target))
            if path.parts[:3] == ("CARLA", "Tools", "MCP"):
                builder.copy(builder.REPOSITORY / path, overlay.joinpath("libexec/asurt-mcp", *path.parts[3:]))
            if path.as_posix() == "CARLA/Tools/Track Importer/import_cone_track.py":
                builder.copy(builder.REPOSITORY / path, overlay / "libexec/asurt-mcp/import_cone_track.py")
    if bridge_binary:
        builder.copy(bridge_binary, overlay / builder.BRIDGE_EXECUTABLE)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base-manifest", type=Path, required=True)
    parser.add_argument("--base-patch", type=Path, required=True)
    parser.add_argument("--branch", choices=("main", "testing"), required=True)
    parser.add_argument("--tag", required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--asset-directory", type=Path,
                        help="Add verification for startup files from the verified base archives.")
    parser.add_argument("--bridge-binary", type=Path,
                        help="Matching Ubuntu bridge rebuilt from the current bridge sources.")
    parser.add_argument("--mpc-prefix", type=Path,
                        help="Verified Ubuntu 22.04 Team MPC installation prefix.")
    parser.add_argument("--cooked-runtime-directory", type=Path,
                        help="Attach the pinned Windows and Ubuntu runtime archives to this channel release.")
    args = parser.parse_args()
    testing = args.branch == "testing"
    if not re.fullmatch(r"testing-\d+" if testing else r"v\d+\.\d+\.\d+-flat", args.tag):
        parser.error("Use testing-N for Testing and vX.Y.Z-flat for Release.")
    manifest = json.loads(args.base_manifest.read_text())
    reference = manifest["tag"]
    if set(manifest.get("runtime", {})) != {"linux", "windows"}:
        raise ValueError("Channel releases require both the Ubuntu and Windows runtimes.")
    pin_compatible_cooked_runtimes(manifest, builder.HERE / "cooked-runtimes.json")
    if any(manifest["stack_patch"].get(key) != value for key, value in builder.item(args.base_patch).items()):
        raise ValueError("The baseline stack patch failed verification.")
    args.output.mkdir(parents=True, exist_ok=True)
    if args.cooked_runtime_directory:
        for asset in manifest["runtime"].values():
            archive = args.cooked_runtime_directory / asset["file"]
            if archive.stat().st_size != asset["bytes"] or builder.digest(archive) != asset["sha256"]:
                raise ValueError(f"The runtime archive failed verification: {archive.name}")
            builder.copy(archive, args.output / archive.name)
            asset["tag"] = args.tag
    builder.write_installers(args.output, branch=args.branch)
    builder.copy(builder.HERE / "asurt_update.py", args.output / "asurt_update.py")
    builder.copy(builder.REPOSITORY / "asurt-maps.json", args.output / "asurt-maps.json")
    for asset in (manifest["stack"], *manifest["runtime"].values(), manifest.get("wsl_graphics", {})):
        if asset:
            asset.setdefault("tag", reference)
    if args.asset_directory:
        stack = manifest["stack"]
        archive = args.asset_directory / stack["file"]
        if builder.digest(archive) != stack["sha256"]:
            raise ValueError("The base stack archive failed verification.")
        launch = "Simulation/CARLA/Launchers"
        stack["startup_files"] = startup_checks(archive, ("bin/asurt", "bin/inference.py", f"{launch}/session.py"))
        for platform, asset in manifest["runtime"].items():
            archive = args.asset_directory / asset["file"]
            if builder.digest(archive) != asset["sha256"]:
                raise ValueError(f"The {platform} runtime archive failed verification.")
            prefix = "WindowsNoEditor/" if platform == "windows" else ""
            maps = prefix + "CarlaUE4/Content/Carla/Maps/"
            asset["startup_files"] = startup_checks(archive, (
                maps + "FlatAsphalt.umap", maps + "FlatAsphalt.uexp", maps + "OpenDrive/FlatAsphalt.xodr"))
    manifest.update(tag=args.tag, channel=args.branch,
                    updater=builder.item(args.output / "asurt_update.py"),
                    linux_installer=builder.item(args.output / "Install-ASURT.sh"),
                    ubuntu_packages=(builder.HERE / "ubuntu-packages.txt").read_text().splitlines())
    patch = args.output / manifest["stack_patch"]["file"]
    with tempfile.TemporaryDirectory() as temporary:
        overlay = Path(temporary) / "overlay"
        asurt_update.extract(args.base_patch, overlay)
        copy_changed_files(reference, overlay, args.bridge_binary)
        if args.mpc_prefix:
            if not (args.mpc_prefix / "lib/mpc_controller/mpc_controller_node").is_file():
                raise ValueError("Missing built Team MPC executable.")
            builder.copy(args.mpc_prefix, overlay / "libexec/asurt-mpc")
        if not (overlay / "libexec/asurt-mpc/lib/mpc_controller/mpc_controller_node").is_file():
            raise ValueError("The Team MPC registry requires its built package.")
        launchers = builder.REPOSITORY / "CARLA/Simulator/Launchers"
        builder.adapt_launchers(launchers, overlay)
        builder.copy(builder.HERE / "torch-runtime.json", overlay / "bin/torch-runtime.json")
        builder.stage_fs26(overlay)
        for name in ("Install-ASURT.sh", "Install-ASURT.ps1"):
            builder.copy(args.output / name, overlay / "bin" / name)
        builder.copy(builder.REPOSITORY / "ROS_TOPICS.md", overlay / "tools/RViz/ROS_TOPIC_OVERVIEW.md")
        builder.relocate(overlay, builder.REPOSITORY)
        patched_startup = tuple(path for path in ("bin/inference.py", "bin/torch-runtime.json", builder.BRIDGE_EXECUTABLE.as_posix(),
                                "libexec/asurt-mpc/lib/mpc_controller/mpc_controller_node",
                                "libexec/asurt-mpc/share/mpc_controller/config/cost.json",
                                "tools/RViz/mpc_tuning.py", "tools/RViz/mpc_tuning_panel.py",
                                "tools/RViz/run_bundled_mpc.sh", "tools/RViz/module_control.py",
                                "tools/RViz/module_inputs.py", "tools/RViz/module-entry.sh",
                                "tools/Control Center/control_center.py")
                                if (overlay / path).is_file())
        builder.pack_directory(overlay, patch)
    manifest["stack_patch"] = builder.item(patch)
    launch = "Simulation/CARLA/Launchers"
    manifest["stack_patch"]["startup_files"] = startup_checks(
        patch, ("bin/asurt", f"{launch}/session.py", f"{launch}/lap_counter.py", f"{launch}/planner_path_buffer.py", f"{launch}/world_selection.py",
                f"{launch}/map_packs.py", f"{launch}/ros-parity-env.sh", f"{launch}/release_update.py",
                f"{launch}/weather_grip.py", f"{launch}/road_weather.py", f"{launch}/windows_interop.py",
                f"{launch}/windows-server.ps1", f"{launch}/windows-directx.ps1", f"{launch}/process_ownership.py",
                "tools/RViz/modules.conf", "retired-modules.json", "libexec/asurt-fs26/control_pair",
                "libexec/asurt-fs26/classical_goal"))
    if patched_startup:
        manifest["stack_patch"]["startup_files"].update(startup_checks(patch, patched_startup))
    (args.output / "asurt-release.json").write_text(json.dumps(manifest, indent=2) + "\n")


if __name__ == "__main__":
    main()
