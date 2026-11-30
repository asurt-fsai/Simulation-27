"""Test Automatic path selection independently of CARLA and ROS."""

from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Simulator/Launchers"))
from managed_modules import PlannerActivity


class PlannerActivityTests(unittest.TestCase):
    def test_discovers_input_from_new_drive_publisher_once_unambiguous(self):
        tracker = PlannerActivity(46)
        tracker.node = Mock()
        controller = SimpleNamespace(drive_topic="/drive", input_topics=(),
                                     arguments=("--ros-args", "-r", "/reference:=/old/path"))
        ackermann = "ackermann_msgs/msg/AckermannDriveStamped"
        previous = SimpleNamespace(endpoint_gid=b"previous", topic_type=ackermann,
                                   node_name="old", node_namespace="/")
        current = SimpleNamespace(endpoint_gid=b"current", topic_type=ackermann,
                                  node_name="future_controller", node_namespace="/custom")
        publisher_info = tracker.node.get_publishers_info_by_topic
        publisher_info.return_value = [previous]
        self.assertEqual(tracker.controller_input(controller, running=False), "")
        self.assertEqual(tracker.controller_input(controller, running=True), "")
        publisher_info.return_value = [previous, current]
        self.assertEqual(tracker.controller_input(controller, running=True), "")
        publisher_info.return_value = [current]
        tracker.node.get_node_names_and_namespaces.return_value = [("future_controller", "/custom")]
        subscriptions = tracker.node.get_subscriber_names_and_types_by_node
        subscriptions.return_value = [("/old/path", ["nav_msgs/msg/Path"]), ("/odom", ["nav_msgs/msg/Odometry"]),
                                      ("/other/path", ["nav_msgs/msg/Path"])]
        self.assertEqual(tracker.controller_input(controller, running=True), "")
        subscriptions.return_value.pop()
        self.assertEqual(tracker.controller_input(controller, running=True), "")
        self.assertEqual(tracker.controller_input(controller, running=True), "/reference")
        # Restarting for a chosen planner must retain the native input.
        subscriptions.return_value = [("/new/path", ["nav_msgs/msg/Path"])]
        self.assertEqual(tracker.controller_input(controller, running=False), "/reference")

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
