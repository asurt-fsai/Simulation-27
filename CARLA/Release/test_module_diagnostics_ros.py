"""Optional integration test using real DDS in a dedicated, non-driving domain."""
import json
from pathlib import Path
import sys
import threading
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'Tools/RViz'))
from module_inputs import sample_module

try:
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from nav_msgs.msg import Path as PathMsg
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    from rosgraph_msgs.msg import Clock
except ImportError:
    rclpy = None


@unittest.skipUnless(rclpy is not None, 'ROS Humble is not sourced')
class LiveDiagnostics(unittest.TestCase):
    def test_samples_live_path_and_status_in_isolated_domain(self):
        domain = 97
        context = Context()
        context.init(args=[], domain_id=domain)
        node = rclpy.create_node('diagnostic_fixture', context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        path_pub = node.create_publisher(PathMsg, '/fixture/path', 10)
        status_pub = node.create_publisher(String, '/fixture/status', 10)
        clock_pub = node.create_publisher(Clock, '/clock', 10)
        def send():
            clock = node.get_clock().now().to_msg()
            path = PathMsg()
            path.header.frame_id = 'map'
            path.header.stamp = clock
            for x in (0., 1.):
                pose = PoseStamped()
                pose.pose.position.x = x
                pose.pose.orientation.w = 1.
                path.poses.append(pose)
            path_pub.publish(path)
            status_pub.publish(String(data=json.dumps({'state': 'active', 'valid': True})))
            clock_pub.publish(Clock(clock=clock))
        node.create_timer(.1, send)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        try:
            result = sample_module('/fixture/path', '', domain, {}, duration=2.)
            path = result['topics']['/fixture/path']
            self.assertGreater(path['messages'], 0)
            self.assertTrue(path['map_path_valid'])
            self.assertTrue(result['topics']['/fixture/status']['diagnostic']['valid'])
            self.assertGreater(result['topics']['/clock']['messages'], 0)
        finally:
            executor.shutdown()
            thread.join(timeout=5.)
            node.destroy_node()
            context.try_shutdown()
