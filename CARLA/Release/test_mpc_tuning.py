import json
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools/RViz"))
import mpc_tuning as t
import module_control as mod
from unittest.mock import patch

class TuningTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.root = Path(self.tmp.name)
        self.default = dict.fromkeys(t.FIELDS, 1.0)
        self.default["ref_velocity"] = 18.0
        self.default["weight_slack"] = 1e9
        self.weights = t.weights(self.default)

    def test_stage_changes_only_next_snapshot(self):
        first, rev = t.startup_snapshot(self.root, self.default)
        self.weights.update(q_c=900.0, r_dDelta=7.0, ref_velocity=22.0,
                            weight_state=2.0, weight_control=3.0, weight_slack=2e9)
        t.stage(self.root, self.default, self.weights)
        self.assertEqual(t.read_json(first)["q_c"], 1.0)
        next_path, next_rev = t.startup_snapshot(self.root, self.default)
        self.assertNotEqual(rev, next_rev)
        self.assertEqual(t.read_json(next_path)["q_c"], 900.0)
        self.assertEqual(t.read_json(next_path)["r_dDelta"], 7.0)
        self.assertEqual(t.read_json(next_path)["ref_velocity"], 22.0)
        self.assertEqual(t.read_json(next_path)["weight_state"], 2.0)
        self.assertEqual(t.read_json(next_path)["weight_control"], 3.0)
        self.assertEqual(t.read_json(next_path)["weight_slack"], 2e9)
        self.assertEqual(t.read_json(first)["ref_velocity"], 18.0)
        self.assertEqual(t.read_json(first)["weight_slack"], 1e9)
        self.assertEqual(t.read_json(first)["r_dDelta"], 1.0)
        (self.root / "next-run.json").unlink()
        self.assertEqual(t.startup_snapshot(self.root, self.default), (first, rev))

    def test_invalid_batch_keeps_stage(self):
        t.stage(self.root, self.default, self.weights)
        path = self.root / "next-run.json"
        before = path.read_bytes()
        for bad in (-1, float("nan"), float("inf"), True, 1e9):
            with self.assertRaises(ValueError):
                t.stage(self.root, self.default, dict(self.weights, q_c=2, r_dDelta=bad))
            self.assertEqual(path.read_bytes(), before)
        with self.assertRaises(ValueError):
            t.stage(self.root, self.default, dict(self.weights, q_r=10))

    def test_preset_save_does_not_stage(self):
        t.save_preset(self.root, self.default, dict(self.weights, q_c=5.0), "Run A")
        self.assertFalse((self.root/"next-run.json").exists())
        saved = t.read_json(t.preset_path(self.root, "Run A"))
        self.assertEqual(t.check_record(self.default, saved)["q_c"], 5.0)
        with self.assertRaises(ValueError):
            t.check_record(dict(self.default, ref_velocity=19.0), saved)
        with self.assertRaises(ValueError):
            t.preset_path(self.root, "../bad")
    def test_corrupt_staged_record_fails_closed(self):
        t.atomic_json(self.root/"next-run.json", [])
        with self.assertRaises(ValueError):
            t.startup_snapshot(self.root,self.default)

    def test_legacy_presets_and_staged_files_keep_original_defaults(self):
        old = {"schema": 1, "controller": t.CONTROLLER,
               "default_digest": t.digest(self.default), "name": "old",
               "weights": {key: 2.0 for key in t.LEGACY_FIELDS}}
        staged = self.root / "next-run.json"
        t.atomic_json(staged, old)
        original = staged.read_bytes()
        snapshot, _ = t.startup_snapshot(self.root, self.default)
        for key in t.ADDED_FIELDS:
            self.assertEqual(t.read_json(snapshot)[key], self.default[key])
        self.assertEqual(t.read_json(snapshot)["q_c"], 2.0)
        self.assertEqual(staged.read_bytes(), original)
        self.assertEqual(t.record(self.default, t.check_record(self.default, old), "new")["schema"], 2)
        old["weights"]["ref_velocity"] = 22.0
        with self.assertRaises(ValueError):
            t.check_record(self.default, old)

    def test_new_parameter_limits(self):
        for key, bad in (("ref_velocity", -1), ("ref_velocity", 101),
                         ("weight_slack", 1e13), ("weight_state", float("inf")),
                         ("weight_control", True), ("weight_slack", float("nan"))):
            with self.subTest(key=key, value=bad), self.assertRaises(ValueError):
                t.validate(dict(self.weights, **{key: bad}))

    def test_stock_mpc_uses_managed_relay_and_is_exclusive(self):
        stock = mod.Module("control_team_mpc", "/tmp/mpc_controller_node", Path("/tmp/run_mpc.sh"),
                           "/mpc/tuning_state", "-", "Control", "Team MPC", False,
                           drive_topic="/drive", planner_input_topic="/planning/classical/path")
        rival = mod.Module("team_old", "/tmp/old", None, "/old", "-", "Control", "Old MPC",
                           False, local=True, drive_topic="/old")
        with patch.object(mod, "autonomous_planner", return_value="/planning/classical/path"), \
             patch.object(mod, "autonomous_planners", return_value={"/planning/classical/path": "Classical"}):
            modules, _, active = mod.module_plan([stock, rival], {"control_team_mpc": True, "team_old": True},
                                                relay_controller=True)
        self.assertTrue(active["control_team_mpc"])
        self.assertFalse(active["team_old"])
        self.assertTrue(modules[0].controller_relay)
        self.assertIn("/drive:=/asurt/control/controller_command", modules[0].command())
        self.assertIn("/planning/classical/path:=/asurt/control/reference_path", modules[0].command())

    def test_missing_supervisor_module_is_not_reported_as_starting_forever(self):
        mpc = mod.Module("control_team_mpc", "/nonexistent/mpc", None,
                         "/mpc/tuning_state", "-", "Control", "Team MPC", True,
                         drive_topic="/drive", planner_input_topic="/planning/classical/path")
        session = {"phase": "ready", "log": str(self.root), "module_config": str(self.root)}
        (self.root / "module-status.json").write_text(json.dumps({"legacy": {"group": None}}))
        with patch.object(mod, "definitions", return_value=[mpc]), \
             patch.object(mod, "node_pids", return_value=[]):
            status = mod.live_states(session)["modules"][0]["status"]
            self.assertEqual(status, "session registry outdated; restart simulator")
            (self.root / "module-status.json").write_text(json.dumps({mpc.name: {"group": None}}))
            status = mod.live_states(session)["modules"][0]["status"]
            self.assertEqual(status, "starting")
