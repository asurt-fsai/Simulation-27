"""Exercise ZIP staging and its handoff to the shared ROS build."""

from pathlib import Path
import hashlib
from io import BytesIO, StringIO
import os
import stat
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools/Control Center"))
from github_modules import import_zip, repository_packages, ros_source_dependencies


class ZipModuleTests(unittest.TestCase):
    def test_ros_source_dependency_is_verified_and_staged(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            package = root / "planner"
            package.mkdir()
            (package / "package.xml").write_text("<package><exec_depend>eufs_msgs</exec_depend></package>")
            contents = BytesIO()
            with zipfile.ZipFile(contents, "w") as bundle:
                bundle.writestr("upstream/package.xml", "<package><name>eufs_msgs</name></package>")
            data = contents.getvalue()
            url = "https://example.com/eufs_msgs.zip"
            available = {"eufs_msgs": (url, hashlib.sha256(data).hexdigest())}
            with patch("github_modules.ROS_SOURCE_ARCHIVES", available), \
                 patch("github_modules.run_command", return_value=""), \
                 patch("github_modules.urlopen", return_value=BytesIO(data)) as download:
                resolved = ros_source_dependencies([], {"planner": package}, root, {}, StringIO())
            download.assert_called_once_with(url, timeout=45)
            self.assertTrue((resolved["eufs_msgs"] / "package.xml").is_file())
            with patch("github_modules.ROS_SOURCE_ARCHIVES", available), \
                 patch("github_modules.run_command", return_value=""), \
                 patch("github_modules.urlopen", return_value=BytesIO(b"unexpected data")):
                with self.assertRaisesRegex(ValueError, "failed verification: eufs_msgs"):
                    ros_source_dependencies([], {"planner": package}, root, {}, StringIO())

    def test_ros_source_dependency_uses_bundled_or_installed_package(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "package.xml").write_text("<package><depend>eufs_msgs</depend></package>")
            with patch("github_modules.run_command", return_value="eufs_msgs") as probe, \
                 patch("github_modules.urlopen") as download:
                self.assertEqual(ros_source_dependencies([], {"planner": root, "eufs_msgs": root}, root, {}, StringIO()), {})
                probe.assert_not_called()
                self.assertEqual(ros_source_dependencies([], {"planner": root}, root, {}, StringIO()), {})
                probe.assert_called_once()
                download.assert_not_called()

    def test_ros_repositories_only_add_needed_packages_and_their_dependencies(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)

            def package(name, dependency=""):
                folder = root / name
                folder.mkdir()
                field = f"<depend>{dependency}</depend>" if dependency else ""
                (folder / "package.xml").write_text(f"<package>{field}</package>")
                return folder

            planner = package("planner", "lib_one")
            first = package("lib_one", "lib_two")
            second = package("lib_two")
            unused = package("unused")
            repositories = {"lib_one": first, "lib_two": second, "unused": unused}
            self.assertEqual(ros_source_dependencies([], {"planner": planner}, root, {}, StringIO(),
                                                     repositories=repositories),
                             {"lib_one": first, "lib_two": second})

    def test_ros_repositories_manifest_cannot_write_outside_build(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / "dependencies.repos").write_text(
                "repositories:\n  ../outside:\n    type: git\n    url: https://example.com/repo.git\n")
            with patch("github_modules.shutil.which", return_value="/usr/bin/vcs"), \
                 patch("github_modules.run_command") as command, self.assertRaises(ValueError):
                repository_packages([], {root: {}}, root, {}, StringIO())
            command.assert_not_called()

    def test_flat_and_wrapped_archives_use_the_same_build_and_rebuild_path(self):
        for prefix in ("", "controller-main/"):
            with self.subTest(prefix=prefix), tempfile.TemporaryDirectory() as directory:
                workspace = Path(directory)
                archive = workspace / "Vehicle Controller.zip"
                script = zipfile.ZipInfo(prefix + "prepare.sh")
                script.create_system = 3
                script.external_attr = (stat.S_IFREG | 0o755) << 16
                with zipfile.ZipFile(archive, "w") as bundle:
                    bundle.writestr(prefix + "package.xml", "<package/>")
                    bundle.writestr(script, "exit 0\n")
                    bundle.writestr("__MACOSX/._package.xml", "")

                log = workspace / "build.log"
                with patch("github_modules.workspace_build", return_value=(Path("setup"), {})) as build:
                    imported = import_zip(workspace, workspace, archive, log)
                    source = Path(imported["zip"]["source"])
                    self.assertEqual(source.parent.parent, workspace / "Modules/ZIP/Vehicle-Controller")
                    self.assertEqual((source / "package.xml").read_text(), "<package/>")
                    if os.name != "nt":
                        self.assertTrue(os.access(source / "prepare.sh", os.X_OK))
                    self.assertEqual(build.call_args.args[:5],
                                     (workspace, workspace, source, source.resolve(), archive.name))
                    archive.unlink()
                    rebuilt = import_zip(workspace, workspace, None, log, previous=imported["zip"])
                    self.assertEqual(rebuilt["zip"], imported["zip"])
                    self.assertEqual(build.call_count, 2)
                    self.assertEqual(build.call_args.args[2:4], (source, source.resolve()))

    def test_invalid_entries_fail_before_build_and_leave_no_extracted_source(self):
        for name, mode in (("../outside", stat.S_IFREG), ("source/link", stat.S_IFLNK)):
            with self.subTest(name=name), tempfile.TemporaryDirectory() as directory:
                workspace = Path(directory)
                archive = workspace / "invalid.zip"
                entry = zipfile.ZipInfo(name)
                entry.create_system = 3
                entry.external_attr = mode << 16
                with zipfile.ZipFile(archive, "w") as bundle:
                    bundle.writestr("source/package.xml", "<package/>")
                    bundle.writestr(entry, "elsewhere")
                with patch("github_modules.workspace_build") as build, self.assertRaises(ValueError):
                    import_zip(workspace, workspace, archive, workspace / "build.log")
                build.assert_not_called()
                self.assertEqual(list((workspace / "Modules/ZIP/invalid").iterdir()), [])

    def test_a_failed_replacement_preserves_the_previous_source(self):
        with tempfile.TemporaryDirectory() as directory:
            workspace = Path(directory)
            archive = workspace / "module.zip"
            log = workspace / "build.log"
            with zipfile.ZipFile(archive, "w") as bundle:
                bundle.writestr("package.xml", "current")
            with patch("github_modules.workspace_build", return_value=(Path("setup"), {})):
                current = import_zip(workspace, workspace, archive, log)

            with zipfile.ZipFile(archive, "w") as bundle:
                bundle.writestr("package.xml", "replacement")
            with patch("github_modules.workspace_build", side_effect=RuntimeError("Build failed")) as build:
                with self.assertRaisesRegex(RuntimeError, "Build failed"):
                    import_zip(workspace, workspace, archive, log)
            source = Path(current["zip"]["source"])
            self.assertEqual((source / "package.xml").read_text(), "current")
            self.assertNotEqual(build.call_args.args[2], source)
