#!/usr/bin/env python3
"""Show the requested MPC speed and steering beside the vehicle in RViz."""

from collections import deque
import json
from math import cos, degrees, hypot, isfinite, sin

from ackermann_msgs.msg import AckermannDriveStamped
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import ColorRGBA, Header, String
from visualization_msgs.msg import Marker, MarkerArray


def command_markers(command):
    speed, angle = command.drive.speed, command.drive.steering_angle
    if not (isfinite(speed) and isfinite(angle)):
        return None
    markers = []
    for ident, kind in enumerate((Marker.TEXT_VIEW_FACING, Marker.ARROW)):
        marker = Marker(header=Header(frame_id="base_link"), ns="mpc_command", id=ident,
                        type=kind, action=Marker.ADD, frame_locked=True,
                        lifetime=Duration(nanosec=500_000_000),
                        color=ColorRGBA(r=1.0, g=0.73, b=0.26, a=1.0))
        marker.pose.orientation.w = 1.0
        markers.append(marker)

    text, arrow = markers
    steering = degrees(angle)
    direction = "left" if steering > 0.05 else "right" if steering < -0.05 else "straight"
    text.text = f"MPC request  {speed * 3.6:.1f} km/h\nSteer {abs(steering):.1f}° {direction}"
    text.pose.position.z = 1.35
    text.scale.z = 0.28
    arrow.points = [Point(x=1.0, z=0.35), Point(x=1.0 + 1.7 * cos(angle), y=1.7 * sin(angle), z=0.35)]
    arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.06, 0.15, 0.24
    return MarkerArray(markers=markers)


class MpcCommandView(Node):
    def __init__(self):
        super().__init__("asurt_mpc_command_view")
        self.markers = self.create_publisher(MarkerArray, "/asurt/rviz/mpc_commands", 5)
        self.create_subscription(AckermannDriveStamped, "/mpc/command_preview", self.receive,
                                 qos_profile_sensor_data)
        self.trace = self.create_publisher(Path, "/asurt/rviz/mpc_driven_path", 5)
        self.poses = deque(maxlen=4000)
        self.run = None
        self.create_subscription(String, "/mpc/tuning_state", self.tuning, 10)
        self.create_subscription(Odometry, "/odom", self.odom, qos_profile_sensor_data)

    def tuning(self, message):
        try:
            state = json.loads(message.data)
            run = (state["pid"], state["revision"])
        except (ValueError, KeyError, TypeError):
            return
        if run != self.run:
            self.poses.clear()
            self.run = run

    def odom(self, message):
        if self.run is None or message.header.frame_id != "map":
            return
        pose = PoseStamped(header=message.header, pose=message.pose.pose)
        p = pose.pose.position
        if not all(isfinite(v) for v in (p.x, p.y, p.z)):
            return
        if self.poses:
            previous = self.poses[-1]
            q = previous.pose.position
            stamp = lambda h: h.stamp.sec * 1_000_000_000 + h.stamp.nanosec
            elapsed = stamp(pose.header) - stamp(previous.header)
            distance = hypot(p.x - q.x, p.y - q.y)
            if elapsed < 0 or distance > 10:
                self.poses.clear()
            elif elapsed < 100_000_000 or distance < 0.03:
                return
        self.poses.append(pose)
        self.trace.publish(Path(header=message.header, poses=list(self.poses)))

    def receive(self, command):
        if markers := command_markers(command):
            self.markers.publish(markers)


if __name__ == "__main__":
    rclpy.init()
    node = MpcCommandView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
