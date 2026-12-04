"""Test the controller hold independently of DDS and CARLA."""

from dataclasses import dataclass, replace
from pathlib import Path
import sys
from types import SimpleNamespace as Object
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Simulator/Launchers"))
from controller_relay import ControllerRelay
from managed_modules import ManagedModules, PlannerActivity


class ControllerRelayTests(unittest.TestCase):
    def test_controller_keeps_its_process_when_path_source_changes(self):
        @dataclass
        class Controller:
            name: str = "controller"
            dependencies: tuple = ()
            controller_relay: bool = True
            planner_topic: str = "/planner/path"
            arguments: tuple = ()

        entry = Controller()
        process = Mock()
        stop = Mock()
        manager = ManagedModules([entry], {entry.name: process}, Mock(), stop)
        for topic in ("", "/other/path"):
            manager.reconfigure([replace(entry, planner_topic=topic)])
            self.assertIs(manager.processes[entry.name], process)
            stop.assert_not_called()
        manager.reconfigure([replace(entry, arguments=("--param",))])
        stop.assert_called_once_with(process)

    def test_automatic_keeps_observing_the_same_source_after_a_clear(self):
        activity = PlannerActivity(46)
        activity.node = Mock()
        activity.publishers = Mock(return_value=(b"planner",))
        activity.subscriptions = {"/planner/path": Mock()}
        pose = Object(pose=Object(position=Object(x=0., y=0.)))
        activity.receive("/planner/path", Object(poses=[pose, pose]))
        activity.receive("/planner/path", Object(poses=[]))
        self.assertEqual(activity.select(["/planner/path"]), "/planner/path")
        activity.publishers.return_value = ()
        self.assertEqual(activity.select(["/planner/path"]), "")

    def test_empty_paths_loss_and_switches_hold_commands(self):
        relay = ControllerRelay(46, "/test/path", "/test/command")
        relay.node = Mock()
        relay.node.get_publishers_info_by_topic.return_value = [Object()]
        relay.drive_output = Mock()
        relay.path_output = Mock()
        relay.time_type = Mock()
        relay.time_type.from_msg.side_effect = lambda stamp: Object(nanoseconds=stamp)
        relay.binding = Object(), "/planner/path"

        def waypoint(x):
            return Object(pose=Object(position=Object(x=x, y=0.0)))

        path = Object(header=Object(frame_id="map", stamp=100), poses=[waypoint(0), waypoint(1)])
        command = Object(header=Object(stamp=101),
                         drive=Object(speed=1., steering_angle=0., acceleration=0.,
                                      steering_angle_velocity=0., jerk=0.))
        with patch("controller_relay.time.monotonic", return_value=10.) as now:
            relay.forward_command(command)
            relay.drive_output.publish.assert_not_called()
            relay.forward_path(0, path)
            relay.path_output.publish.assert_called_once_with(path)
            relay.forward_command(command)
            relay.drive_output.publish.assert_not_called()
            now.return_value += .2
            relay.forward_command(command)
            relay.drive_output.publish.assert_called_once_with(command)
            relay.forward_command(Object(header=Object(stamp=99), drive=command.drive))
            self.assertEqual(relay.drive_output.publish.call_count, 1)

            relay.forward_path(0, Object(header=path.header, poses=[]))
            relay.forward_command(command)
            self.assertEqual(relay.drive_output.publish.call_count, 1)

            fresh = Object(header=Object(frame_id="map", stamp=101), poses=path.poses)
            relay.forward_path(0, fresh)
            now.return_value += relay.PATH_TIMEOUT / 2
            relay.forward_path(0, fresh)
            self.assertEqual(relay.path_output.publish.call_count, 2)
            now.return_value += relay.PATH_TIMEOUT / 2 + .1
            relay.forward_command(command)
            self.assertEqual(relay.drive_output.publish.call_count, 1)
