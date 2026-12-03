from pathlib import Path
import sys
from types import SimpleNamespace as Object
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "Simulator/Launchers"))
from planner_path_buffer import PlannerPathBuffer, planner_routes


class PlannerPathBufferTests(unittest.TestCase):
    def setUp(self):
        planner = Object(name="classical", topic="/planning/classical/path",
                         local=False, stock_id="planning_classical")
        local = Object(name="local", topic="/team/path", local=True, stock_id="planning_classical")
        self.topic = planner.topic
        routes = planner_routes([planner, local])
        self.assertEqual(set(routes), {"classical"})
        _, self.source = routes["classical"]
        self.buffer = PlannerPathBuffer(46)
        self.buffer.node = Mock()
        self.buffer.node.get_publishers_info_by_topic.return_value = [Object()]
        self.buffer.path_type = lambda header: Object(header=header, poses=[])
        self.buffer.input_qos = self.buffer.output_qos = Mock()
        self.buffer.configure({self.topic: self.source})
        self.route = self.buffer.outputs[self.topic]
        self.publish = self.route.publisher.publish
        self.path = Object(header=Object(frame_id="map", stamp=123), poses=[
            Object(pose=Object(position=Object(x=0., y=0.))),
            Object(pose=Object(position=Object(x=1., y=0.))),
        ])

    def receive(self, path):
        self.buffer.receive(self.topic, self.source, self.route, path)

    def test_stall_replays_original_path_and_expires_without_renewal(self):
        with patch("planner_path_buffer.time.monotonic", return_value=10.) as now:
            self.receive(self.path)
            now.return_value = 10.5
            self.buffer.refresh()
            self.assertEqual(self.publish.call_count, 2)
            self.publish.assert_called_with(self.path)
            self.assertEqual(self.route.path.header.stamp, 123)
            self.receive(self.path)
            now.return_value = 11.
            self.buffer.refresh()
            self.assertEqual(self.publish.call_count, 3)
            self.assertEqual(self.publish.call_args.args[0].poses, [])
            self.receive(self.path)
            self.buffer.refresh()
            self.assertIsNone(self.route.path)
            self.assertEqual(self.publish.call_count, 3)

    def test_new_path_replaces_the_buffer_and_empty_path_clears_it(self):
        with patch("planner_path_buffer.time.monotonic", return_value=10.) as now:
            self.receive(self.path)
            now.return_value = 10.9
            fresh = Object(header=Object(frame_id="map", stamp=124), poses=self.path.poses)
            self.receive(fresh)
            now.return_value = 11.3
            self.buffer.refresh()
            self.publish.assert_called_with(fresh)
            self.receive(Object(header=fresh.header, poses=[]))
            self.assertEqual(self.publish.call_args.args[0].poses, [])
            self.assertIsNone(self.route.path)

    def test_removed_route_ignores_an_in_flight_path(self):
        self.receive(self.path)
        self.buffer.configure({})
        self.assertEqual(self.publish.call_args.args[0].poses, [])
        stopped_count = self.publish.call_count
        self.receive(self.path)
        self.assertEqual(self.publish.call_count, stopped_count)
