"""Route approved planner paths and gate local controller commands."""

from dataclasses import replace
from functools import partial
from math import isfinite
from threading import RLock, Thread
import time


class ControllerRelay:
    PATH_TIMEOUT = 1.0
    CONTROLLER_SETTLE = .15

    def __init__(self, domain, reference_topic, command_topic):
        self.domain = domain
        self.reference_topic = reference_topic
        self.command_topic = command_topic
        self.lock = RLock()
        self.node = self.context = self.executor = self.thread = None
        self.path_input = self.drive_output = None
        self.binding = (None, "")
        self.generation = 0
        self.valid_until = 0.
        self.ready_after = None
        self.path_stamp = 0

    def start(self):
        from ackermann_msgs.msg import AckermannDriveStamped
        from nav_msgs.msg import Path
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.time import Time
        from tf2_geometry_msgs import do_transform_pose
        from tf2_ros import Buffer, TransformException, TransformListener

        self.context = Context()
        self.context.init(args=[], domain_id=self.domain)
        self.node = Node("asurt_controller_relay", context=self.context, start_parameter_services=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.path_type, self.command_type = Path, AckermannDriveStamped
        self.time_type, self.transform_error = Time, TransformException
        self.transform_pose = do_transform_pose
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)
        self.path_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.path_output = self.node.create_publisher(
            Path, self.reference_topic, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.controller_commands = self.node.create_subscription(
            self.command_type, self.command_topic, self.forward_command, self.path_qos)
        self.thread = Thread(target=self.executor.spin, name="asurt-controller-relay", daemon=True)
        self.thread.start()

    def configure(self, module):
        owner = replace(module, planner_topic="") if module is not None else None
        source = module.planner_topic if module is not None else ""
        with self.lock:
            if self.binding == (owner, source):
                return
            if owner is not None and self.node is None:
                self.start()
            self.valid_until = 0.
            self.ready_after = None
            self.path_stamp = 0
            self.generation += 1
            if self.path_input is not None:
                self.node.destroy_subscription(self.path_input)
                self.path_input = None
            if owner is None:
                if self.drive_output is not None:
                    self.node.destroy_publisher(self.drive_output)
                    self.drive_output = None
            elif self.drive_output is None:
                self.drive_output = self.node.create_publisher(self.command_type, "/drive", 1)
            self.binding = owner, source
            if source:
                self.path_input = self.node.create_subscription(
                    self.path_type, source, partial(self.forward_path, self.generation), self.path_qos)

    def forward_path(self, generation, path):
        with self.lock:
            if generation != self.generation:
                return
            frame = path.header.frame_id.lstrip("/")
            publishers = self.node.get_publishers_info_by_topic(self.binding[1])
            if len(path.poses) < 2 or not frame or len(publishers) != 1:
                self.valid_until = 0.
                return
            if frame != "map":
                stamp = self.time_type.from_msg(path.header.stamp)
                if stamp.nanoseconds <= 0:
                    self.valid_until = 0.
                    return
                try:
                    transform = self.tf_buffer.lookup_transform("map", frame, stamp)
                    for waypoint in path.poses:
                        waypoint.pose = self.transform_pose(waypoint.pose, transform)
                except (self.transform_error, ValueError):
                    self.valid_until = 0.
                    return
            if not all(isfinite(waypoint.pose.position.x) and isfinite(waypoint.pose.position.y)
                       for waypoint in path.poses):
                self.valid_until = 0.
                return
            stamp = self.time_type.from_msg(path.header.stamp).nanoseconds
            if stamp and stamp == self.path_stamp:
                return
            path.header.frame_id = "map"
            for waypoint in path.poses:
                waypoint.header = path.header
            now = time.monotonic()
            if self.ready_after is None:
                self.ready_after = now + self.CONTROLLER_SETTLE
            self.path_output.publish(path)
            self.path_stamp = stamp
            self.valid_until = now + self.PATH_TIMEOUT

    def forward_command(self, command):
        with self.lock:
            now = time.monotonic()
            if (self.drive_output is None or self.ready_after is None or not self.ready_after <= now < self.valid_until
                    or not all(isfinite(value) for value in (
                        command.drive.speed, command.drive.steering_angle, command.drive.acceleration,
                        command.drive.steering_angle_velocity, command.drive.jerk))):
                return
            command_stamp = self.time_type.from_msg(command.header.stamp).nanoseconds
            if command_stamp and command_stamp < self.path_stamp:
                return
            if len(self.node.get_publishers_info_by_topic(self.command_topic)) != 1:
                return
            self.drive_output.publish(command)

    def ready_topic(self):
        with self.lock:
            if self.ready_after is not None and self.ready_after <= time.monotonic() < self.valid_until:
                return self.binding[1]
            return ""

    def close(self):
        with self.lock:
            self.valid_until = 0.
        if self.executor is not None:
            self.executor.shutdown()
        if self.thread is not None:
            self.thread.join()
        if self.node is not None:
            self.node.destroy_node()
        if self.context is not None:
            self.context.try_shutdown()
        self.path_input = self.drive_output = None
        self.node = self.context = self.executor = self.thread = None
        self.binding = (None, "")
