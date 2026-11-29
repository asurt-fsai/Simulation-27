"""Test Automatic path selection independently of CARLA and ROS."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Simulator/Launchers"))
from managed_modules import PlannerActivity


class PlannerActivityTests(unittest.TestCase):
    def test_only_one_fresh_path_from_one_publisher_is_selected(self):
        tracker = PlannerActivity(46)
        tracker.node = Mock()
        tracker.executor = Mock()
        topics = ("/skidpad/path", "/planning/classical/path")
        tracker.subscriptions = dict.fromkeys(topics, object())
        publishers = {topics[0]: (b"skidpad",), topics[1]: (b"classical",)}
        tracker.publishers = publishers.__getitem__

        def path(x):
            position = SimpleNamespace(x=x, y=0.0)
            return SimpleNamespace(pose=SimpleNamespace(position=position))

        valid = SimpleNamespace(poses=[path(0.0), path(1.0)])
        with patch("managed_modules.time.monotonic", return_value=10.0) as now:
            self.assertEqual(tracker.select(topics), "")
            tracker.receive(topics[0], valid)
            self.assertEqual(tracker.select(topics), topics[0])
            publishers[topics[0]] = (b"skidpad", b"second-source")
            self.assertEqual(tracker.select(topics), "")
            publishers[topics[0]] = (b"skidpad",)
            tracker.receive(topics[1], valid)
            self.assertEqual(tracker.select(topics), "")
            tracker.receive(topics[0], SimpleNamespace(poses=[path(0.0), path(float("nan"))]))
            self.assertEqual(tracker.select(topics), topics[1])
            now.return_value += tracker.MAX_PATH_AGE
            self.assertEqual(tracker.select(topics), "")
