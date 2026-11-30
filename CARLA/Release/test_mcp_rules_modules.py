"""Verify MCP course limits, bundled rulebooks, and registry mutations."""

from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import asurt_update

SOURCE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(SOURCE / "Tools/MCP"), str(SOURCE / "Tools/RViz")]
import competition_rules
import module_control
import module_tools
from track_tools import TrackTools


class McpRulesTest(unittest.TestCase):
    def test_threshold_overrides_cannot_relax_width_or_spacing(self):
        def rules():
            names = ("min_track_width", "max_cone_spacing", "min_track_length",
                     "min_centerline_radius", "min_cone_spacing")
            return {name: SimpleNamespace(enabled=True, severity="warning", threshold=None) for name in names}

        configured = rules()
        competition_rules.apply_limits(configured, "trackdrive", {})
        self.assertEqual(configured["min_track_width"].threshold, 3)
        self.assertEqual(configured["max_cone_spacing"].threshold, 5)
        self.assertEqual(configured["max_cone_spacing"].severity, "error")
        for name, value in (("min_track_width", 2.99), ("max_cone_spacing", 5.01), ("min_track_length", 190)):
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, name):
                competition_rules.apply_limits(rules(), "trackdrive", {name: {"value_m": value}})

    def test_failing_geometry_cannot_be_requested_as_an_export(self):
        tools = TrackTools(Path("."), Path("."), Path("."))
        with self.assertRaisesRegex(ValueError, "compliant courses"):
            tools.generate_track(expectation="fail")

    def test_installer_seeds_all_four_pdfs_and_keeps_bundled_references(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            stack, installation = root / "stack", root / "installation"
            library = stack / "Assets/Rulebooks"
            library.mkdir(parents=True)
            for name in competition_rules.RULEBOOKS:
                (library / name).write_bytes((SOURCE / "Assets/Rulebooks" / name).read_bytes())
            asurt_update.stage_installation(stack, installation, installation)
            asurt_update.seed_workspace(root, stack, installation)
            workspace = root / "workspace/Assets/Rulebooks"
            for name in competition_rules.RULEBOOKS:
                self.assertEqual((workspace / name).read_bytes(), (library / name).read_bytes())
            tools = TrackTools(Path("."), workspace, root / "tracks",
                               bundled=installation / "libexec/asurt-stock-rulebooks")
            self.assertEqual(set(tools.list_rulebooks()["bundled"]), set(competition_rules.RULEBOOKS))
            (workspace / competition_rules.FS_AI).write_bytes(b"local edit")
            self.assertEqual((tools.bundled / competition_rules.FS_AI).read_bytes()[:4], b"%PDF")


class McpModuleRegistryTest(unittest.TestCase):
    def test_add_edit_and_remove_share_the_registry_and_preserve_files(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            binary = root / "planner"
            binary.write_text("#!/bin/sh\n")
            binary.chmod(0o755)
            with patch.multiple(module_control, CONFIG=root, SOURCES=root / "module-sources.json",
                                STATE=root / "modules.json", STATE_LOCK=root / "modules.lock"), \
                 patch.object(module_control, "shipped_modules", return_value=[]):
                module_control.write_switches({"test_planner": True})
                created = module_tools.add_module("test_planner", {
                    "binary": str(binary), "label": "Test Planner", "group": "Planning", "topic": "/test/path",
                })
                self.assertEqual(created["binary"], str(binary))
                self.assertNotIn("test_planner", module_control.saved_overrides())
                edited = module_tools.edit_module("test_planner", {
                    "input_settings": {"topics": {"/odom": "/test/odom"}},
                })
                self.assertEqual(edited["label"], "Test Planner")
                self.assertEqual(module_tools.get_module("test_planner")["input_settings"], edited["input_settings"])
                module_tools.remove_module("test_planner")
                self.assertTrue(binary.is_file())
                with self.assertRaisesRegex(ValueError, "Unknown module"):
                    module_tools.get_module("test_planner")
