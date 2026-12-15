"""Portable tests of simulation settings, fault geometry and channel packaging."""
import json
from pathlib import Path
from random import Random
from types import SimpleNamespace as NS
import math
import sys
import tempfile
import unittest
from unittest.mock import patch

import build_channel_release
import build_release

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Tools/RViz"))
import slam_settings as settings


class SimFaultTests(unittest.TestCase):
    def test_settings_backward_compatibility_and_independent_persistence(self):
        with tempfile.TemporaryDirectory() as temp, patch.dict("os.environ", {"XDG_CONFIG_HOME": temp}):
            path = settings.settings_path()
            path.parent.mkdir()
            path.write_text(json.dumps({"fake_map": .08, "fake_slam": .12}))
            values = settings.read_sim_settings()
            self.assertEqual(values["fake_map"], .08)
            self.assertEqual(values["fake_slam"], .12)
            self.assertTrue(all(values[k] == 0 for k in settings.PERCENT_KEYS + settings.SPAWN_KEYS))
            values.update(fake_map_missing_pct=10, fake_map_ghost_pct=20,
                          fake_slam_missing_pct=30, fake_slam_ghost_pct=40,
                          spawn_forward_cm=5, spawn_lateral_cm=9, spawn_yaw_deg=3)
            settings.save_settings(values)
            self.assertEqual(settings.read_sim_settings(), values)
            for key, bad in (("fake_map_missing_pct", 101), ("fake_slam_ghost_pct", -1),
                             ("spawn_forward_cm", float("inf")), ("spawn_lateral_cm", float("nan")),
                             ("spawn_yaw_deg", 181)):
                with self.assertRaises(ValueError):
                    settings.save_settings(dict(values, **{key: bad}))
                self.assertEqual(settings.read_sim_settings(), values)

    def test_cone_counts_stability_and_zero(self):
        course = {i: (i*3., i%2*2., .2, "blue") for i in range(1, 101)}
        original = course.copy()
        missing, ghosts = settings.cone_faults(course, 10, 20, 1234)
        self.assertEqual((len(missing), len(ghosts)), (10, 20))
        self.assertEqual(settings.cone_faults(dict(reversed(list(course.items()))), 10, 20, 1234),
                         (missing, ghosts))
        self.assertNotEqual(settings.cone_faults(course, 10, 20, 5678), (missing, ghosts))
        for key, (x, y, z, style) in ghosts.items():
            self.assertLess(key, 0)
            a, b, c, d = course[-key]
            self.assertLessEqual(.5, math.hypot(x-a, y-b))
            self.assertLessEqual(math.hypot(x-a, y-b), 3.)
            self.assertEqual((z, style), (c, d))
        self.assertEqual(course, original)
        self.assertEqual(settings.cone_faults(course, 0, 0, 1234), (set(), {}))
        self.assertEqual(settings.cone_faults({}, 100, 100, 1234), (set(), {}))
        all_missing, all_ghosts = settings.cone_faults(course, 100, 100, 1234)
        self.assertEqual((len(all_missing), len(all_ghosts)), (100, 100))

    def test_spawn_symmetric_bounds_and_local_heading(self):
        values = settings.validate_settings(dict(spawn_forward_cm=10, spawn_lateral_cm=20, spawn_yaw_deg=4))
        rng = Random(42)
        samples = [settings.spawn_offsets(values, rng) for _ in range(500)]
        for i, limit in enumerate((.1, .2, 4.)):
            column = [point[i] for point in samples]
            self.assertLess(min(column), 0)
            self.assertGreater(max(column), 0)
            self.assertTrue(all(abs(x) <= limit for x in column))
        carla = NS(Location=NS, Rotation=NS, Transform=lambda l,r:NS(location=l,rotation=r))
        tf = carla.Transform(carla.Location(x=10., y=20., z=.5),
                             carla.Rotation(roll=1., pitch=2., yaw=90.))
        self.assertIs(settings.perturb_spawn(tf, carla, settings.validate_settings({})), tf)
        expected = settings.spawn_offsets(values, Random(4))
        actual = settings.perturb_spawn(tf, carla, values, Random(4))
        self.assertAlmostEqual(actual.location.x, 10.-expected[1])
        self.assertAlmostEqual(actual.location.y, 20.+expected[0])
        self.assertAlmostEqual(actual.rotation.yaw, 90.+expected[2])
        self.assertEqual((actual.location.z, actual.rotation.roll, actual.rotation.pitch), (.5, 1., 2.))
        self.assertEqual((tf.location.x, tf.location.y, tf.rotation.yaw), (10., 20., 90.))

    def test_channel_copies_live_slam_node_and_spawn_helper(self):
        package = "asurt_fake_slam"
        slam = Path("Simulation/Systems/SLAM")
        workspace = slam / "Workspace/slam_integration"
        sources = {
            "CARLA/Modules/SLAM/Modules/FakeSLAM/asurt_fake_slam/asurt_fake_slam/node.py": [
                slam / "Modules/FakeSLAM" / package / package / "node.py",
                workspace / "src" / package / package / "node.py",
                workspace / "install" / package / "lib/python3.10/site-packages" / package / "node.py"],
            "CARLA/Modules/SLAM/Launch/run_fake_slam.sh": [slam / "Launch/run_fake_slam.sh"],
            "CARLA/Simulator/Bridge/scripts/spawn_asurt_hero.py": [build_release.BRIDGE / "scripts/spawn_asurt_hero.py"],
            "CARLA/Tools/RViz/slam_settings.py": [Path("tools/RViz/slam_settings.py")],
            "CARLA/Tools/Track Importer/import_cone_track.py": [
                Path("tools/Track Importer/import_cone_track.py"), Path("libexec/asurt-mcp/import_cone_track.py")],
        }
        changes = "".join("M" + chr(0) + source + chr(0) for source in sources)
        with tempfile.TemporaryDirectory() as temp:
            root = Path(temp)
            with patch.object(build_channel_release.subprocess, "check_output", return_value=changes):
                build_channel_release.copy_changed_files("previous-release", root)
            for source, targets in sources.items():
                for target in targets:
                    self.assertEqual((root / target).read_bytes(),
                                     (build_release.REPOSITORY / source).read_bytes())


if __name__ == "__main__":
    unittest.main()
