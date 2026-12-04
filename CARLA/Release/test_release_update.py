"""Exercise the System Manager update check and installer handoff."""

import hashlib
from contextlib import redirect_stdout
from io import StringIO
import json
import os
from pathlib import Path
import subprocess
import sys
import tarfile
import tempfile
import unittest
from unittest.mock import patch
from urllib.error import HTTPError, URLError

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Simulator/Launchers"))
import release_update as update
import asurt_update
from asurt_update import add_ros_bags_to_edited_manager, install_standalone, record_release, select_release_repository
from types import SimpleNamespace


class ReleaseUpdateTest(unittest.TestCase):
    def test_small_patch_shares_stock_binaries_and_keeps_settings_private(self):
        base, patch_dir = self.root / "base", self.root / "patch"
        binary = Path("Simulation/Systems/SLAM/lib/solver.so")
        tool = Path("tools/demo.py")
        for tree in (base, patch_dir):
            (tree / tool).parent.mkdir(parents=True)
        (base / binary).parent.mkdir(parents=True)
        (base / binary).write_bytes(b"unchanged binary")
        (base / tool).write_bytes(b"Old example")
        (patch_dir / tool).write_bytes(b"Installed at @ASURT_ROOT@")
        combined = asurt_update.stack_with_patch(base, patch_dir)
        self.assertTrue((base / binary).samefile(combined / binary))
        self.assertEqual((base / tool).read_bytes(), b"Old example")
        self.assertEqual((combined / tool).read_bytes(), (patch_dir / tool).read_bytes())

        staged, installed = self.root / "staged", self.root / "installed"
        asurt_update.stage_installation(combined, staged, installed)
        self.assertTrue((base / binary).samefile(staged / binary))
        self.assertFalse((combined / tool).samefile(staged / tool))
        self.assertEqual((staged / tool).read_bytes(), b"Installed at " + os.fsencode(installed))
        self.assertEqual((patch_dir / tool).read_bytes(), b"Installed at @ASURT_ROOT@")

    def test_seed_workspace_keeps_an_unchanged_file_in_place(self):
        stack, installation = self.root / "stack", self.root / "installed"
        tool = stack / "tools/demo.py"
        tool.parent.mkdir(parents=True)
        tool.write_text("unchanged")
        installation.mkdir()
        asurt_update.seed_workspace(self.root, stack, installation)
        seeded = self.root / "workspace/tools/demo.py"
        before = seeded.stat()
        asurt_update.seed_workspace(self.root, stack, installation)
        self.assertEqual(seeded.stat().st_ino, before.st_ino)
        self.assertEqual(seeded.stat().st_mtime_ns, before.st_mtime_ns)

    def test_standalone_installs_and_launches_the_verified_runtime(self):
        source = self.root / "source"
        shipping = source / asurt_update.SHIP["linux"]
        shipping.parent.mkdir(parents=True)
        shipping.write_text('#!/bin/sh\nprintf "%s\\n" "$@"\n')
        shipping.chmod(0o755)
        config = source / "CarlaUE4/Config/DefaultEngine.ini"
        config.parent.mkdir()
        config.write_text("[/Script/Engine.CollisionProfile]\n")
        archive = self.root / "runtime.tar.gz"
        with tarfile.open(archive, "w:gz") as package:
            package.add(source, arcname=".")
        manifest = {
            "tag": "v0.1.0-flat",
            "runtime": {"linux": {"file": archive.name, "sha256": asurt_update.digest(archive),
                                  "shipping_sha256": asurt_update.digest(shipping)}},
        }
        options = SimpleNamespace(manifest=str(self.root / "asurt-release.json"), tag=manifest["tag"],
                                  github_cli=False, maps="none", no_shortcuts=True)
        standalone = self.root / "standalone"
        with patch("asurt_update.standalone_shortcuts") as shortcuts:
            install_standalone(options, standalone, manifest)
            shortcuts.assert_not_called()
        result = subprocess.check_output(["bash", standalone / "asurt-carla", "-nullrhi"], text=True)
        self.assertEqual(result.splitlines(), ["-quality-level=Low", "-vulkan", "-nullrhi"])
        self.assertFalse((standalone / "stacks").exists())

    def test_standalone_shortcuts_use_stable_launcher_and_configured_desktop(self):
        home = self.root / "home"
        data = home / "data"
        desktop = home / "My Desktop"
        launcher = home / "CARLA workspace" / "asurt-carla"
        filename = "asurt-carla-standalone.desktop"
        with patch("asurt_update.Path.home", return_value=home), \
             patch.dict(os.environ, XDG_DATA_HOME=str(data)), \
             patch("asurt_update.subprocess.check_output", return_value=f"{desktop}\n"), \
             patch("asurt_update.shutil.which", return_value=None):
            asurt_update.standalone_shortcuts(launcher)
            original = (desktop / filename).read_bytes()
            asurt_update.standalone_shortcuts(launcher)
        for entry in (desktop / filename, data / "applications" / filename):
            self.assertEqual(entry.read_bytes(), original)
            self.assertIn(f'Exec="{launcher}"\n', entry.read_text(encoding="utf-8"))
            self.assertTrue(entry.stat().st_mode & 0o111)

    def test_runtime_cleanup_preserves_local_content_and_removes_only_verified_copies(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            source = root / "source"
            source.mkdir()
            (source / "FlatAsphalt.umap").write_bytes(b"shipped map")
            archive = root / "runtime.tar.gz"
            with tarfile.open(archive, "w:gz") as package:
                package.add(source / "FlatAsphalt.umap", arcname="FlatAsphalt.umap")
            checksum = asurt_update.digest(archive)
            cache = root / "cache"
            cache.mkdir()
            cached = cache / f"{checksum}-{archive.name}"
            archive.rename(cached)
            active = root / "runtimes" / ("f" * 64)
            active.mkdir(parents=True)
            old = active.with_name(checksum)
            asurt_update.extract(cached, old)
            custom = old / "LocalTrack.umap"
            custom.touch()
            asurt_update.prune_superseded_runtimes(cache, active, {"file": archive.name})
            self.assertTrue(custom.is_file())
            self.assertTrue(cached.is_file())
            custom.unlink()
            asurt_update.prune_superseded_runtimes(cache, active, {"file": archive.name})
            self.assertFalse(old.exists())
            self.assertFalse(cached.exists())
            self.assertTrue(active.is_dir())

    def test_runtime_cleanup_skips_stack_only_updates_independently_for_windows_and_wslg(self):
        previous, updated = self.root / "previous", self.root / "updated"
        windows = r"C:\ASURT\runtimes\current"
        runtime = self.root / "runtimes" / "current"
        for installation in (previous, updated):
            active = installation / asurt_update.ASSET_ROOT
            active.mkdir(parents=True)
            (active / "asurt-win64-flat.txt").write_text(windows + "\n")
            (active / "asurt-linux-flat").symlink_to(runtime, target_is_directory=True)
        cache, asset = self.root / "cache", {"file": "runtime.tar.gz"}

        with patch("asurt_update.prune_superseded_runtimes") as prune:
            for platform in ("windows", "linux"):
                asurt_update.prune_replaced_runtime(cache, runtime, asset, previous, updated, platform)
            prune.assert_not_called()

            wslg = updated / asurt_update.ASSET_ROOT / "asurt-linux-flat"
            wslg.unlink()
            wslg.symlink_to(runtime.with_name("replacement"), target_is_directory=True)
            asurt_update.prune_replaced_runtime(cache, runtime, asset, previous, updated, "windows")
            prune.assert_not_called()
            asurt_update.prune_replaced_runtime(cache, runtime, asset, previous, updated, "linux")
            prune.assert_called_once_with(cache, runtime, asset)

            prune.reset_mock()
            wslg.unlink()
            wslg.symlink_to(runtime, target_is_directory=True)
            (updated / asurt_update.ASSET_ROOT / "asurt-win64-flat.txt").write_text(windows + "-replacement\n")
            asurt_update.prune_replaced_runtime(cache, runtime, asset, previous, updated, "linux")
            prune.assert_not_called()
            asurt_update.prune_replaced_runtime(cache, runtime, asset, previous, updated, "windows")
            prune.assert_called_once_with(cache, runtime, asset)

    def test_stack_cleanup_keeps_rollback_references_and_workspace(self):
        root = self.root

        def packaged(group, name):
            path = root / group / name
            (path / "bin").mkdir(parents=True)
            (path / "bin/asurt").touch()
            return path

        base = packaged("stacks", "a" * 64)

        def release(digit):
            overlay = packaged("stack-patches", digit * 64)
            stack = packaged("stacks", asurt_update.patched_stack_key(base.name, overlay.name))
            installation = packaged("installations", f"windows-{stack.name[:16]}-{'f' * 16}")
            (installation / ".asurt-platform").write_text("windows\n")
            return installation, stack, overlay

        active, rollback, obsolete, configured, running = (release(str(index)) for index in range(1, 6))
        (root / "current").symlink_to(active[0], target_is_directory=True)
        workspace = root / "workspace"
        workspace.mkdir()
        (workspace / "local.py").touch()
        (obsolete[0] / "tools").symlink_to(workspace, target_is_directory=True)
        extra = root / "installations/workspace"
        extra.mkdir()
        alias = root / "stacks" / ("b" * 64)
        alias.symlink_to(workspace, target_is_directory=True)
        config = root / "config/asurt"
        config.mkdir(parents=True)
        (workspace / "local-tool").symlink_to(configured[0] / "bin/asurt")
        (config / "tool-paths.json").write_text(json.dumps({"manager": "local-tool"}))

        with subprocess.Popen(["sleep", "30"], cwd=running[0]) as process, \
             patch.dict(os.environ, XDG_CONFIG_HOME=str(config.parent)):
            try:
                self.assertEqual(asurt_update.superseded_release_paths(root, active[0], rollback[0]), list(obsolete))
                asurt_update.prune_old_release_stacks(root, active[0], rollback[0])
            finally:
                process.terminate()
        self.assertTrue(all(path.is_dir() for path in (*active, *rollback, *configured, *running, base, extra)))
        self.assertTrue(all(not path.exists() for path in obsolete))
        self.assertTrue((workspace / "local.py").is_file())
        self.assertTrue(alias.is_symlink())

    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.root = Path(temporary.name)
        self.state = self.root / "state"
        self.state.mkdir()

    def test_transition_install_records_production_for_future_downloads(self):
        args = SimpleNamespace(github_cli=True, platform="linux", with_wsl_runtime=False,
                               repository="HassanRadwannn/ASURTSIM", branch="old", catalog=None, manifest=None)
        manifest = {"repository": "asurt-fsai/Simulation-27", "tag": "v0.1.26-flat",
                    "runtime": {"linux": {"shipping_sha256": "linux-target"}}}
        select_release_repository(args, manifest)
        self.assertFalse(args.github_cli)
        record_release(self.state, args, manifest)
        installed = json.loads((self.state / update.RECEIPT).read_text())
        self.assertEqual(installed["repository"], "asurt-fsai/Simulation-27")
        self.assertEqual(installed["branch"], "main")
        self.assertIn("asurt-fsai/Simulation-27", update.installer_command(self.root, self.state, installed))

    def test_packaged_update_checker_uses_production_for_a_legacy_receipt(self):
        options = SimpleNamespace(github_cli=True, platform="linux", with_wsl_runtime=False,
                                  repository="hassanradwannn/ASURTSIM", branch="old", catalog=None)
        record_release(self.state, options, {"tag": "v0.1.24-flat", "runtime": {
            "linux": {"shipping_sha256": "linux-target"},
        }})

        urls = {
            "https://github.com/asurt-fsai/Simulation-27/releases/latest/download/asurt-release.json": {
                "format": 1, "tag": "v0.1.26-flat", "runtime": {
                    "linux": {"shipping_sha256": "linux-target"},
                }},
            "https://raw.githubusercontent.com/asurt-fsai/Simulation-27/main/asurt-maps.json": {
                "format": 1, "maps": [{"id": "optional", "label": "Optional",
                                       "base_sha256": {"LinuxNoEditor": "linux-target"}}]},
        }
        with patch("release_update.urlopen", side_effect=lambda url, **_: StringIO(json.dumps(urls[url]))), \
             patch("release_update.subprocess.run") as download, \
             patch("release_update.subprocess.check_output") as command:
            self.assertEqual(update.check_updates(self.state), ("v0.1.26-flat", ["Optional"], False))
            download.assert_not_called()
            command.assert_not_called()

    def test_public_installer_records_receipt_and_offline_manifest_stays_offline(self):
        args = SimpleNamespace(github_cli=False, platform="linux", with_wsl_runtime=False,
                               repository="asurt-fsai/Simulation-27", branch="main", catalog=None,
                               manifest="https://github.com/asurt-fsai/Simulation-27/releases/latest/download/asurt-release.json")
        payload = {"tag": "v0.1.26-flat", "runtime": {"linux": {"shipping_sha256": "linux-target"}}}
        record_release(self.state, args, payload)
        self.assertEqual(update.receipt(self.state)["repository"], args.repository)
        args.manifest = str(self.root / "asurt-release.json")
        record_release(self.state, args, payload)
        self.assertIsNone(update.receipt(self.state))

    def test_testing_uses_the_highest_published_testing_build(self):
        index = [
            dict(tag_name=tag, prerelease=preview, draft=draft,
                 assets=[{"name": "asurt-release.json"}])
            for tag, preview, draft in (("v0.1.27-flat", False, False), ("testing-2", True, False),
                                        ("testing-10", True, False), ("testing-11", True, True))
        ]
        stable = dict(tag_name="v0.1.27-flat", prerelease=False, draft=False,
                      assets=[{"name": "asurt-release.json"}])
        urls = {
            "https://api.github.com/repos/asurt-fsai/Simulation-27/releases?per_page=100&page=1": [stable] * 100,
            "https://api.github.com/repos/asurt-fsai/Simulation-27/releases?per_page=100&page=2": index,
            "https://github.com/asurt-fsai/Simulation-27/releases/download/testing-10/asurt-release.json": {
                "format": 1, "channel": "testing", "tag": "testing-10",
                "runtime": {"linux": {"shipping_sha256": "linux-target"}}},
            "https://raw.githubusercontent.com/asurt-fsai/Simulation-27/testing/asurt-maps.json": {
                "format": 1, "maps": []},
        }
        (self.state / update.RECEIPT).write_text(json.dumps({
            "repository": "asurt-fsai/Simulation-27", "branch": "main", "tag": "v0.1.27-flat",
            "base_sha256": {"LinuxNoEditor": "linux-target"},
        }))
        update.select_branch(self.state, "testing")
        with patch("release_update.urlopen", side_effect=lambda url, **_: StringIO(json.dumps(urls[url]))):
            self.assertEqual(update.check_updates(self.state), ("testing-10", [], False))
        bootstrap = (Path(__file__).resolve().parents[2] / "Install-ASURT.sh").read_text()
        lookup = bootstrap.split("testing_tag=$(python3 - \"$repository\" <<'PY'\n", 1)[1].split("\nPY\n", 1)[0]
        output = StringIO()
        with patch("urllib.request.urlopen", side_effect=lambda url, **_: StringIO(json.dumps(urls[url]))), \
             patch.object(sys, "argv", ["installer", "asurt-fsai/Simulation-27"]), redirect_stdout(output):
            exec(compile(lookup, "Install-ASURT.sh", "exec"), {})
        self.assertEqual(output.getvalue().strip(), "testing-10")

    def test_channel_defaults_to_the_version_family_in_older_receipts(self):
        installed = {"repository": "asurt-fsai/Simulation-27", "tag": "testing-2"}
        self.assertEqual(update.selected_branch(self.state, installed), "testing")
        update.select_branch(self.state, "main")
        self.assertEqual(update.selected_branch(self.state, installed), "main")
        self.assertTrue(update.is_update(installed, {"format": 1, "tag": "v0.1.39-flat"}, "main"))

    def test_release_check_retries_a_temporary_connection_failure(self):
        stable = {"format": 1, "tag": "v0.1.39-flat", "channel": "main"}
        temporary = URLError(TimeoutError("GitHub connection timed out"))
        with patch("release_update.urlopen", side_effect=[temporary, StringIO(json.dumps(stable))]) as request, \
             patch("release_update.sleep"):
            self.assertEqual(update.public_manifest("asurt-fsai/Simulation-27", "main"), stable)
            self.assertEqual(request.call_count, 2)

    def test_permanent_missing_release_is_reported_immediately(self):
        missing = HTTPError("https://example.com/release", 404, "Missing", {}, None)
        with patch("release_update.urlopen", side_effect=missing) as request:
            with self.assertRaises(HTTPError):
                update.public_manifest("asurt-fsai/Simulation-27", "main")
            request.assert_called_once()

    def test_switching_can_install_the_same_stable_release_again(self):
        stable = {"format": 1, "tag": "v0.1.27-flat"}
        self.assertTrue(update.is_update({"tag": "testing-14"}, stable, "main"))
        self.assertFalse(update.is_update({"tag": "v0.1.27-flat"}, stable, "main"))
        self.assertFalse(update.is_update({"tag": "testing-14"}, {"format": 1, "tag": "testing-8"}, "testing"))
        self.assertTrue(update.is_update({"tag": "testing-8"}, {"format": 1, "tag": "testing-14"}, "testing"))

    def test_cuda_is_rechecked_after_failure_on_the_same_release(self):
        release = {"format": 1, "tag": "v0.1.74-flat"}
        (self.state / update.RECEIPT).write_text(json.dumps({
            "repository": update.PRODUCTION_REPOSITORY, "branch": "main", "tag": release["tag"],
            "base_sha256": {"LinuxNoEditor": "linux"},
        }))
        probe = self.root / "bin/inference.py"
        probe.parent.mkdir()
        probe.touch()
        failed = subprocess.CalledProcessError(1, "detect")
        with patch.dict(os.environ, ASURT_ROOT=str(self.root)), \
             patch("release_update.public_manifest", return_value=release), \
             patch("release_update.read_public_json", return_value={"format": 1, "maps": []}), \
             patch("release_update.subprocess.run", side_effect=[failed, SimpleNamespace(stdout="cuda\n")]) as detect:
            self.assertIsNone(update.check_updates(self.state, strict=True))
            updates = update.check_updates(self.state, strict=True)
            self.assertEqual(updates, (None, [], True))
            self.assertIn("CUDA is available", update.update_details(*updates))
            self.assertEqual(detect.call_count, 2)
            self.assertEqual(detect.call_args.args[0], [sys.executable, probe, "detect"])

            (self.state / "inference-cuda/onnxruntime").mkdir(parents=True)
            self.assertIsNone(update.check_updates(self.state, strict=True))
            self.assertEqual(detect.call_count, 2)

    def test_newer_release_uses_target_compatible_maps(self):
        options = SimpleNamespace(github_cli=True, platform="windows", with_wsl_runtime=True,
                                  repository="owner/repo", branch="main", catalog=None)
        record_release(self.state, options, {"tag": "v0.1.9-flat", "runtime": {
            "windows": {"shipping_sha256": "windows-old"}, "linux": {"shipping_sha256": "linux-old"},
        }})
        manifest = {"format": 1, "tag": "v0.1.10-flat", "runtime": {
            "windows": {"shipping_sha256": "windows-new"}, "linux": {"shipping_sha256": "linux-new"},
        }}
        maps = {"format": 1, "maps": [
            {"id": "new-map", "label": "New map", "base_sha256": {"WindowsNoEditor": "windows-new"}},
            {"id": "linux-map", "label": "Linux map", "base_sha256": {"LinuxNoEditor": "linux-new"}},
            {"id": "old-map", "label": "Old map", "base_sha256": {"WindowsNoEditor": "windows-old"}},
        ]}

        def fetch(command, **_):
            Path(command[-1], "asurt-release.json").write_text(json.dumps(manifest))

        with patch("release_update.subprocess.run", side_effect=fetch), \
             patch("release_update.subprocess.check_output", return_value=json.dumps(maps)):
            self.assertEqual(update.check_updates(self.state), ("v0.1.10-flat", ["New map", "Linux map"], False))

    def test_catalog_check_ignores_installed_and_custom_revisions(self):
        registry = self.state / "maps"
        registry.mkdir()
        previous = b"previous optional map"
        latest = b"latest optional map"
        (registry / "complete.zip").write_bytes(latest)
        (registry / "custom.zip").write_bytes(b"private map")
        (registry / "replace.zip").write_bytes(previous)
        maps = [{"id": ident, "label": ident, "base_sha256": {"LinuxNoEditor": "linux"},
                 "sha256": hashlib.sha256(latest).hexdigest(),
                 "replaces_sha256": [hashlib.sha256(previous).hexdigest()]}
                for ident in ("complete", "custom", "replace", "missing")]
        self.assertEqual(update.available_maps(maps, registry, {"LinuxNoEditor": "linux"}),
                         ["replace", "missing"])

    def test_unavailable_latest_release_still_checks_maps(self):
        options = SimpleNamespace(github_cli=True, platform="linux", with_wsl_runtime=False,
                                  repository="owner/repo", branch="main", catalog=None)
        record_release(self.state, options, {"tag": "v0.1.12-flat", "runtime": {
            "linux": {"shipping_sha256": "linux"},
        }})
        data = {"format": 1, "maps": [{"id": "new-map", "label": "New map",
                                      "base_sha256": {"LinuxNoEditor": "linux"}}]}
        with patch("release_update.subprocess.run", side_effect=subprocess.TimeoutExpired("gh", 15)), \
             patch("release_update.subprocess.check_output", return_value=json.dumps(data)):
            self.assertEqual(update.check_updates(self.state), (None, ["New map"], False))

    def test_defaults_to_all_maps_on_both_operating_systems(self):
        config = {"platform": "linux", "repository": "owner/repo", "branch": "main"}
        args = update.installer_command(self.root, self.state, config)
        self.assertEqual(args[-2:], ["--maps", "all"])
        self.assertEqual(args[args.index("--root")+1], str(self.root))
        config["platform"] = "windows"
        with patch("release_update.subprocess.check_output", return_value="C:\\ASURT\\Install-ASURT.ps1\n"), \
             patch("release_update.powershell_exe", return_value="powershell.exe"):
            args = update.installer_command(self.root, self.state, config)
            optional = update.installer_command(self.root, self.state, config, add_wslg=True)
        self.assertEqual(args[-3:], ["-Maps", "all", "-NativeOnly"])
        self.assertEqual(optional[-3:], ["-Maps", "all", "-WithWslg"])
        self.assertIn("-Distribution", optional)

    def test_confirmed_release_uses_its_exact_manifest(self):
        config = {"platform": "linux", "repository": update.PRODUCTION_REPOSITORY, "branch": "main"}
        expected = "https://github.com/asurt-fsai/Simulation-27/releases/download/testing-68/asurt-release.json"
        linux = update.installer_command(self.root, self.state, config, release_tag="testing-68")
        self.assertEqual(linux[-2:], ["--manifest", expected])
        self.assertEqual(linux[linux.index("--branch") + 1], "testing")
        config["platform"] = "windows"
        with (patch("release_update.subprocess.check_output", return_value="C:\\ASURT\\Install-ASURT.ps1\n"),
              patch("release_update.powershell_exe", return_value="powershell.exe")):
            windows = update.installer_command(self.root, self.state, config, release_tag="testing-68")
        self.assertEqual(windows[-2:], ["-Manifest", expected])
        self.assertEqual(windows[windows.index("-Branch") + 1], "testing")

    def test_upgrade_selects_released_sensors_and_preserves_team_modules(self):
        stack = self.root / "stack"
        registry = stack / "tools/RViz/modules.conf"
        registry.parent.mkdir(parents=True)
        registry.write_text("zed2i|node|launcher|/objects|-|Perception|ZED|on\n"
                            "velodyne|node|launcher|/points|-|Perception|Velodyne|on\n"
                            "slam_lidar|node|launcher|/odom|-|SLAM|LiDAR SLAM|off\n")
        entry = {"binary": "/opt/local-sensor", "setup": "/opt/setup.bash", "arguments": ["--ros-args"]}
        remaps = {"topics": {"/points": "/other/points"}}
        alias = dict(entry, zip={"source": "imported"}, bundled_id="velodyne", input_settings=remaps)
        slam = dict(entry, binary="/opt/team-slam")
        settings = self.root / "xdg/asurt/module-sources.json"
        settings.parent.mkdir(parents=True)
        model = {"yolo_model_path": "/home/team/camera model.onnx"}
        before = {"zed2i": dict(entry, **model), "team_velodyne": alias, "slam_lidar": slam,
                  "external": {"binary": "/opt/zed"}}
        settings.write_text(json.dumps(before))
        with patch.dict(os.environ, XDG_CONFIG_HOME=str(settings.parent.parent)):
            asurt_update.select_bundled_perception(stack)
            asurt_update.select_bundled_perception(stack)
        updated = json.loads(settings.read_text())
        self.assertEqual(updated["zed2i"], model)
        self.assertEqual(updated["team_velodyne"], {"input_settings": remaps, "bundled_id": "velodyne"})
        self.assertEqual(updated["slam_lidar"], slam)
        self.assertEqual(updated["external"], before["external"])
        backups = list(settings.parent.glob("module-sources.before-sensors-*.json"))
        self.assertEqual(len(backups), 1)
        self.assertEqual(json.loads(backups[0].read_text()), before)

    def test_upgrade_refreshes_managed_workspace_files_with_backups(self):
        stack, workspace, first, update = (self.root / name for name in ("stack", "workspace", "first", "update"))
        sensor = Path("Simulation/Systems/Perception/Adapters/CARLA/test_sensor.py")
        carla = Path("Simulation/CARLA/Launchers/map_packs.py")
        planner = Path("Simulation/Systems/PathPlanning/Modules/test_planner.py")
        for name in (sensor, carla, planner):
            (stack / name).parent.mkdir(parents=True, exist_ok=True)
            (stack / name).write_text("original")
        for installation in (first, update):
            asurt_update.stage_installation(stack, installation, installation)
        with patch.dict(os.environ, XDG_CONFIG_HOME=str(self.root / "xdg")):
            asurt_update.seed_workspace(self.root, stack, first)
            (self.root / "current").symlink_to(first)
            for name in (sensor, carla, planner):
                (workspace / name).write_text("local")
            (stack / planner).write_text("incoming")
            asurt_update.seed_workspace(self.root, stack, update)
        for name in (sensor, carla):
            self.assertEqual((workspace / name).read_text(), "original")
            backups = list((workspace / ".asurt-backups").glob(f"*/{name.as_posix()}"))
            self.assertEqual(len(backups), 1)
            self.assertEqual(backups[0].read_text(), "local")
        self.assertEqual((workspace / planner).read_text(), "local")
        self.assertEqual((workspace / ".asurt-updates" / planner).read_text(), "incoming")

    def test_powershell_can_be_resolved_without_windows_path_entries(self):
        executable = self.root / "powershell.exe"
        executable.touch()
        with patch("windows_interop.shutil.which", return_value=None), \
             patch("windows_interop.subprocess.check_output", return_value=f"{executable}\n"):
            self.assertEqual(update.powershell_exe(), str(executable))

    def test_declining_prompts_once_per_manager_launch(self):
        with patch.dict("os.environ", {"ASURT_STATE_ROOT": str(self.state)}), \
             patch("release_update.check_updates", return_value=(None, ["Optional map"], False)) as check, \
             patch("release_update.prompt", return_value=False) as prompt, \
             patch("release_update.subprocess.Popen") as spawn:
            manager = spawn.return_value.__enter__.return_value
            manager.poll.return_value = None
            manager.wait.return_value = 0
            self.assertEqual(update.run_manager(["manager"]), 0)
            check.assert_called_once()
            prompt.assert_called_once_with(None, ["Optional map"], False)
            manager.terminate.assert_not_called()
            self.assertEqual(update.run_manager(["manager"]), 0)
            self.assertEqual(prompt.call_count, 2)

    def test_accepting_closes_the_manager_after_terminal_launch(self):
        with patch.dict("os.environ", {"ASURT_STATE_ROOT": str(self.state)}), \
             patch("release_update.check_updates", return_value=("v0.1.13-flat", [], False)), \
             patch("release_update.prompt", return_value=True), \
             patch("release_update.subprocess.Popen") as spawn:
            manager = spawn.return_value.__enter__.return_value
            manager.poll.return_value = None
            self.assertEqual(update.run_manager(["manager"]), 0)
            manager.terminate.assert_called_once()

    def test_ubuntu_terminal_acknowledgement_uses_clean_desktop_environment(self):
        def opened(command, **options):
            self.assertEqual(command[:5], ["/usr/bin/gnome-terminal", "--wait", "--window", "--title=ASURT Update", "--"])
            self.assertEqual(command[-3:-1], ["fake-installer", "--terminal-token"])
            self.assertNotIn("LD_LIBRARY_PATH", options["env"])
            self.assertEqual(options["env"]["DISPLAY"], ":0")
            self.assertIn(f"ASURT_STATE_ROOT={self.state}", command)
            token = Path(command[-1])
            self.assertEqual(token.parent.parent, self.state / "log/carla/tools")
            token.rename(token.with_name("started"))
            return SimpleNamespace(poll=lambda: 0)

        with patch.dict("os.environ", {"DISPLAY": ":0", "LD_LIBRARY_PATH": "/asurt/ros/lib"}), \
             patch("release_update.shutil.which", side_effect=lambda name: "/usr/bin/" + name), \
             patch("release_update.subprocess.Popen", side_effect=opened) as spawn:
            update.linux_terminal(["fake-installer"], self.state)
        spawn.assert_called_once()

    def test_terminal_exit_zero_without_a_worker_tries_fallback_before_reporting_success(self):
        tokens = []

        def opened(command, **_):
            token = Path(command[-1])
            tokens.append(token)
            if len(tokens) == 2:
                self.assertFalse(tokens[0].exists())
                self.assertEqual(command[:4], ["/usr/bin/xterm", "-T", "ASURT Update", "-e"])
                token.rename(token.with_name("started"))
            return SimpleNamespace(poll=lambda: 0)

        with patch("release_update.shutil.which", side_effect=lambda name: "/usr/bin/" + name), \
             patch("release_update.subprocess.Popen", side_effect=opened), \
             patch("release_update.monotonic", side_effect=iter(range(0, 90, 21))):
            update.linux_terminal(["fake-installer"], self.state)
        self.assertEqual(len(tokens), 2)

    def test_timed_out_interactive_worker_cannot_stop_simulator(self):
        stop = SimpleNamespace(stop_for_update=lambda: self.fail("The cancelled worker stopped CARLA"))
        config = {"ASURT_ROOT": str(self.root), "ASURT_STATE_ROOT": str(self.state)}
        missing = self.root / "expired" / "pending"
        with patch.dict("os.environ", config), patch.dict(sys.modules, {"session": stop}), \
             patch.object(sys, "argv", ["release_update.py", "--terminal-token", str(missing)]), \
             patch.object(sys.stdin, "isatty", return_value=True), \
             patch.object(sys.stdout, "isatty", return_value=True), \
             patch("release_update.subprocess.call") as installer:
            self.assertEqual(update.main(), 1)
        installer.assert_not_called()

    def test_novnc_uses_xfce_terminal_and_reopens_novnc_manager(self):
        launcher = self.root / "bin/Install-ASURT.ps1"
        launcher.parent.mkdir()
        launcher.touch()
        env = {"DISPLAY": ":1.0", "ASURT_ROOT": str(self.root), "ASURT_STATE_ROOT": str(self.state)}
        with patch.dict(os.environ, env), patch.object(update, "linux_terminal") as terminal, \
             patch.object(update, "windows_terminal") as windows:
            update.launch_terminal(self.root, "windows", "testing")
            terminal.assert_called_once()
            self.assertIn("--novnc-manager", terminal.call_args.args[0])
            self.assertTrue(terminal.call_args.kwargs["novnc"])
            windows.assert_not_called()
        with patch.dict(os.environ, env), patch.dict(sys.modules, {"session": SimpleNamespace(stop_for_update=lambda: None)}), \
             patch.object(sys, "argv", ["release_update.py", "--reopen-manager", "--novnc-manager"]), \
             patch.object(update, "receipt", return_value={"platform": "windows"}), \
             patch.object(update, "installer_command", return_value=["windows-installer"]), \
             patch.object(update.subprocess, "call", return_value=0), \
             patch.object(update.subprocess, "Popen") as reopen:
            self.assertEqual(update.main(), 0)
            self.assertEqual(reopen.call_args.args[0][-1], "manager-novnc")

    def test_legacy_mpc_migration_uses_installed_reference_topic_and_ros_node_arguments(self):
        control = self.root / "legacy/Control"
        wrapper = control / "Launch/run_mpc.sh"
        overlay = control / "Workspace/mpc_integration/install"
        package = overlay / "mpc_controller"
        executable = package / "lib/mpc_controller/mpc_controller_node"
        nodes = package / "share/mpc_controller/config/nodes.json"
        solver = control / "Modules/MPC/ASU-Racing-Team-Formula-AI-Control/src/mpc_controller/src/setup_solver_env.sh"
        for file in (wrapper, executable, nodes, solver, overlay / "setup.bash"):
            file.parent.mkdir(parents=True, exist_ok=True)
            file.touch()
        nodes.write_text('{"topics":{"reference_path":"/skidpad_2027/path"}}')
        xdg = self.root / "xdg"
        config = xdg / "asurt/module-sources.json"
        config.parent.mkdir(parents=True)
        original = {"control_mpc": {"binary": str(wrapper), "setup": "", "drive_topic": "/drive",
                                     "planner_input_topic": "/planning/classical/path", "arguments": ["output_enabled:=true"]},
                    "control_acceleration": {"binary": "", "arguments": ["--ros-args", "-p", "output_enabled:=true"]}}
        config.write_text(json.dumps(original))
        (config.parent / "modules.json").write_text('{"enabled":{"control_acceleration":false}}')
        registry = self.root / "installed/tools/RViz/modules.conf"
        registry.parent.mkdir(parents=True)
        registry.write_text("# bundled module catalog\n")
        with patch.dict(os.environ, XDG_CONFIG_HOME=str(xdg)):
            asurt_update.migrate_legacy_mpc(self.root, self.root / "installed")
            asurt_update.migrate_legacy_mpc(self.root, self.root / "installed")
        registered = json.loads(config.read_text())
        repaired = registered["control_mpc"]
        self.assertEqual(registered["control_acceleration"], original["control_acceleration"])
        self.assertEqual(repaired["binary"], str(executable))
        self.assertEqual(repaired["detected_planner_input"], "/skidpad_2027/path")
        self.assertEqual(repaired["planner_input_topic"], "")
        self.assertIn("output_enabled:=true", repaired["arguments"])
        backups = list(config.parent.glob("module-sources.before-mpc-*.json"))
        self.assertEqual(len(backups), 1)
        self.assertEqual(json.loads(backups[0].read_text()), original)

    def test_update_reopens_the_current_manager_after_success(self):
        active = self.root / "installations/old"
        env = {"ASURT_ROOT": str(active), "ASURT_STATE_ROOT": str(self.state)}
        for code in (0, 1):
            with self.subTest(code=code), patch.dict("os.environ", env), \
                 patch.dict(sys.modules, {"session": SimpleNamespace(stop_for_update=lambda: None)}), \
                 patch.object(sys, "argv", ["release_update.py", "--reopen-manager", "--channel", "testing"]), \
                 patch("release_update.receipt", return_value={"platform": "linux"}), \
                 patch("release_update.installer_command", return_value=["install"]), \
                 patch("release_update.subprocess.call", return_value=code), \
                 patch("release_update.subprocess.Popen") as reopen:
                self.assertEqual(update.main(), code)
                if code:
                    reopen.assert_not_called()
                else:
                    self.assertEqual(reopen.call_args.args[0],
                                     ["/bin/bash", self.root / "current/bin/asurt", "manager"])
                    self.assertNotIn("ASURT_ROOT", reopen.call_args.kwargs["env"])

    def test_ros_bags_entry_preserves_edited_manager(self):
        manager = self.root / "control_center.py"
        original = (b'# local change\r\nTOOLS = {\r\n    "Map Packs": "map-packs",\r\n'
                    b'    "My importer": "track",\r\n}\r\n')
        stock = b'    "ROS Bags": "ros-bags",'
        manager.write_bytes(original)
        add_ros_bags_to_edited_manager(manager, stock)
        add_ros_bags_to_edited_manager(manager, stock)
        self.assertEqual(manager.read_bytes(), original.replace(b'    "My importer"', stock + b'\r\n    "My importer"'))
