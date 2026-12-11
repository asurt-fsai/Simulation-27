"""MCP search and module changes without starting CARLA or touching operator settings."""
from contextlib import nullcontext
import json
from pathlib import Path
import sys
import tempfile
from threading import Event
from types import SimpleNamespace
import unittest
from unittest.mock import patch

source = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(source / "Tools/MCP"), str(source / "Tools/RViz")]
import mpc_experiments as e
import mpc_tuning as t
import module_tools as m


class ExperimentTests(unittest.TestCase):
    def setUp(self):
        self.default = dict.fromkeys(t.FIELDS, 1.)
        self.default["ref_velocity"] = 8.
        self.values = t.weights(self.default)

    def test_seeded_distinct_candidates(self):
        grid = {"q_c": [1, 2, 3], "r_delta": [4, 5]}
        first, size = e.candidates(self.default, None, grid, 4, 37)
        second, _ = e.candidates(self.default, None, grid, 4, 37)
        self.assertEqual((first, size), (second, 6))
        self.assertEqual(len({t.digest(row) for row in first}), 4)
        self.assertTrue(all(row["q_c"] in grid["q_c"] for row in first))
        self.assertTrue(all(row["ref_velocity"] == 8 for row in first))

    def test_bad_weights_fail_before_trial(self):
        for grid in ({"weight_state": [3]}, {"ref_velocity": [19]}, {"q_c": [0]},
                     {"r_delta": [float("nan")]}, {"unknown": [2]}):
            with self.subTest(grid=grid), self.assertRaises(ValueError):
                e.candidates(self.default, None, grid, 1, 0)

    def test_reject_collision_incomplete_stalled_and_failed_solver(self):
        constraints = {"require_lap": True, "min_progress_m": 20,
                       "max_rms_error_m": .3, "max_solver_failure_fraction": .05}
        metrics = {"collision_messages": 0, "lap_completed": True, "progress_m": 100,
                   "centerline_rms_error_m": .15, "solver_attempts": 100,
                   "solver_failures": 1, "lap_time_s": 20, "solve_mean_ms": 2}
        self.assertEqual(e.score_trial(metrics, constraints, "min_lap_time"), 20)
        for invalid in ({"collision_messages": 1}, {"lap_completed": False}, {"progress_m": 0},
                        {"solver_failures": 6}, {"centerline_rms_error_m": .4}):
            self.assertIsNone(e.score_trial(dict(metrics, **invalid), constraints, "min_lap_time"))

    def test_telemetry_requires_candidate_revision_and_unique_pid(self):
        candidate = {"weights": self.values, "revision": t.digest(self.default)}
        row = {"controller": t.CONTROLLER, "revision": candidate["revision"], "cost": self.default,
               "pid": 123, "status": "solved", "solver_status": 0, "solve_ms": 2}
        summary = e.summarize_telemetry([row, dict(row, solve_ms=4)], candidate)
        self.assertEqual(summary["solve_mean_ms"], 3)
        self.assertEqual(summary["solver_successes"], 2)
        for wrong in (dict(row, pid=9), dict(row, revision="old"), dict(row, cost=dict(self.default, q_c=2))):
            with self.assertRaises(RuntimeError):
                e.summarize_telemetry([row, wrong], candidate)
        with self.assertRaises(e.CandidateRejected):
            e.summarize_telemetry([dict(row, status="solver_degraded", solver_status=1)], candidate)

    def test_preset_no_stage_or_overwrite(self):
        with tempfile.TemporaryDirectory() as path:
            root = Path(path)
            default = root / "cost.json"
            default.write_text(json.dumps(self.default))
            with patch.object(t, "default_path", return_value=default), patch.object(t, "settings_root", return_value=root):
                result = e.save_mpc_preset("winner", self.values, t.digest(self.default))
                self.assertFalse(result["staged"])
                self.assertFalse((root / "next-run.json").exists())
                with self.assertRaises(ValueError):
                    e.save_mpc_preset("winner", dict(self.values, q_c=2), t.digest(self.default))
                self.assertEqual(t.read_json(root / "named/winner.json")["weights"], self.values)

    def test_switch_conflict_rejected_without_mutation(self):
        entries = [SimpleNamespace(name=x, stock_id=x, drives_vehicle=True) for x in ("a", "b")]
        with patch.object(m, "operator_settings", return_value=nullcontext()), \
             patch.object(m.module_control, "definitions", return_value=entries), \
             patch.object(m.module_control, "save_switches") as save:
            with self.assertRaises(ValueError):
                m.set_module_switches({"a": True, "b": True})
            save.assert_not_called()
            save.return_value = ({"a": True, "b": False}, {"a": True, "b": False})
            self.assertTrue(m.set_module_switches({"a": True})["effective"]["a"])

    def test_input_remap_preserves_unrelated_settings(self):
        current = {"input_settings": {"topics": {"/odom": "/old/odom", "/other": "/keep"},
                                      "modes": {"input_source": "map"}}}
        with patch.object(m, "operator_settings", return_value=nullcontext()), \
             patch.object(m.module_control, "module_sources", return_value={}), \
             patch.object(m, "describe", return_value=current), patch.object(m, "edit_module") as edit:
            m.set_module_inputs("planner", {"/odom": "/new/odom"})
            self.assertEqual(edit.call_args.args[1]["input_settings"],
                             {"topics": {"/odom": "/new/odom", "/other": "/keep"},
                              "modes": {"input_source": "map"}})

    def test_search_worker_ranks_only_complete_candidates(self):
        with tempfile.TemporaryDirectory() as path:
            root = Path(path)
            folder = root / "campaign"
            folder.mkdir()
            default = root / "cost.json"
            default.write_text(json.dumps(self.default))
            candidate = {"default_digest": t.digest(self.default), "weights": self.values}
            spec = {"candidates": [self.values, dict(self.values, q_c=2)],
                    "scenarios": [{"track_id": "a", "map_id": "flat-asphalt", "plan": {"mpc": candidate}},
                                  {"track_id": "b", "map_id": "silverstone", "plan": {"mpc": candidate}}],
                    "repeats": 1, "max_wall_time_s": 60, "objective": "min_lap_time",
                    "constraints": {"require_lap": True, "min_progress_m": 20,
                                    "max_rms_error_m": .3, "max_solver_failure_fraction": .05}}
            metrics = {"collision_messages": 0, "lap_completed": True, "progress_m": 100,
                       "centerline_rms_error_m": .15, "solver_attempts": 100, "solver_failures": 1,
                       "lap_time_s": 20}
            fake_runner = SimpleNamespace(OUTPUT=root, run_scenario_worker=lambda *_a, **_k: {"metrics": metrics})
            with patch.dict(sys.modules, {"runner": fake_runner}), patch.object(t, "default_path", return_value=default), \
                 patch.object(t, "settings_root", return_value=root), \
                 patch.object(e.shutil, "disk_usage", return_value=SimpleNamespace(free=3*1024**3)):
                result = e.search_worker(folder, spec, Event(), lambda *_a, **_k: None)
            self.assertEqual(result["trials_completed"], 4)
            self.assertFalse(result["activated"])
            self.assertEqual(len(result["top_candidates"]), 2)
            self.assertTrue((folder / "leaderboard.json").is_file())
            self.assertEqual(len(result["best"]["run_ids"]), 2)
            self.assertEqual(result["preset"]["name"], "MPC Search campaign")
            self.assertEqual(t.read_json(root / "named/MPC Search campaign.json")["weights"], result["best"]["weights"])
            self.assertFalse((root / "next-run.json").exists())
            self.assertTrue((folder / "winner.json").is_file())


if __name__ == "__main__":
    unittest.main()
