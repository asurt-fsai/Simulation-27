"""Exercise ZIP staging and its handoff to the shared ROS build."""

from pathlib import Path
import os
import stat
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools/Control Center"))
from github_modules import import_zip


class ZipModuleTests(unittest.TestCase):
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
