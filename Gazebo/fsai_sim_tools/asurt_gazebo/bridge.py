"""Managed ROS contract and authority for the Gazebo vehicle."""
from copy import deepcopy
import math
from threading import RLock, Thread
import time

import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from asurt_msgs.msg import Landmark, LandmarkArray
from geometry_msgs.msg import TransformStamped
from gz.msgs10.double_pb2 import Double
from gz.msgs10.clock_pb2 import Clock as GazeboClock
from gz.msgs10.odometry_pb2 import Odometry as GazeboOdometry
from nav_msgs.msg import Odometry, Path
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Bool, Int32, String
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import TransformBroadcaster

from .sim_settings import map_faults
from .tracks import cone_dimensions

REFERENCE = "/asurt/control/reference_path"
VEHICLE_REFERENCE = "/asurt/control/vehicle_reference_path"
COMMAND = "/asurt/control/controller_command"
COLORS = {"blue": 0, "yellow": 1, "orange": 2, "orange_big": 3, "unknown": 4}


class Bridge(Node):
    def __init__(self, transport, domain):
        self.context_owner = Context()
        rclpy.init(context=self.context_owner, domain_id=domain)
        super().__init__("asurt_gazebo_bridge", context=self.context_owner)
        self.transport = transport
        self.lock = RLock()
        self.closing = False
        self.placement_in_progress = False
        self.tf = TransformBroadcaster(self)
        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self.path_pub = self.create_publisher(Path, REFERENCE, 10)
        self.vehicle_path_pub = self.create_publisher(Path, VEHICLE_REFERENCE, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped, "/drive", 10)
        self.mode_pub = self.create_publisher(Bool, "/sim/feedback/autonomous_mode", 10)
        self.brake_pub = self.create_publisher(Bool, "/sim/feedback/brake_engaged", 10)
        self.lap_pub = self.create_publisher(Int32, "/sim/feedback/lap_count", 10)
        self.map_status = self.create_publisher(String, "/slam/cone_map_status", 10)
        self.message_at = {}
        self.external_topics = set()
        self.monitors = {}
        self.map_pub = None
        self.map_markers = self.create_publisher(
            MarkerArray, "/map/global_cones_markers", QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.map_mode = ""
        self.map_settings = {}
        self.map_seed = ""
        self.map_cache_key = None
        self.map_marker_signature = None
        self.seen = set()
        self.create_subscription(AckermannDriveStamped, COMMAND, self.receive_command, 10)
        self.create_subscription(Bool, "/sim/control/brake", self.receive_brake, 10)
        self.path_sub = None
        self.planner_topic = ""
        self.path_error = ""
        self.planner_hint = ""
        self.controller = ("", False, False)
        self.time_msg = Clock().clock
        self.odom = None
        self.odom_at = self.path_at = self.command_at = 0.
        self.path = self.drive = None
        self.braked = True
        self.autonomous = False
        self.manual = (0., 1., 0., True, 1.)
        self.manual_reverse = False
        self.manual_at = 0.
        self.cones = []
        self.gate = self.lap_previous = None
        self.laps = 0
        self.travel = 0.
        self.lap_started_at = None
        self.last_lap_s = None
        self.last_map = 0.
        self.last_sim_ns = None
        self.create_timer(.025, self.tick)
        self.create_timer(.1, self.publish_map)
        self.create_timer(1., self.update_monitors)
        gz = self.transport.node
        self.clock_topic = f"/world/{transport.world}/clock"
        gz.subscribe(GazeboClock, self.clock_topic, self.clock_received)
        gz.subscribe(GazeboOdometry, "/odom", self.odometry_received)
        self.spin_executor = SingleThreadedExecutor(context=self.context_owner)
        self.spin_executor.add_node(self)
        self.thread = Thread(target=self.spin_executor.spin, daemon=True)
        self.thread.start()

    def close(self):
        with self.lock:
            self.closing = True
            self.hold()
        self.transport.node.unsubscribe(self.clock_topic)
        self.transport.node.unsubscribe("/odom")
        self.transport.node.unsubscribe("/model/asurt_fsai_car/drive_state")
        self.spin_executor.shutdown()
        self.thread.join()
        self.destroy_node()
        self.context_owner.shutdown()

    def clock_received(self, value):
        with self.lock:
            if self.closing:
                return
            self.time_msg.sec, self.time_msg.nanosec = value.sim.sec, value.sim.nsec
            now_ns = value.sim.sec * 10**9 + value.sim.nsec
            if self.last_sim_ns is not None and now_ns < self.last_sim_ns:
                self.hold()
                self.set_gate(self.gate)
            self.last_sim_ns = now_ns
            self.clock_pub.publish(Clock(clock=self.time_msg))

    def odometry_received(self, value):
        with self.lock:
            if self.closing:
                return
            odom = Odometry()
            odom.header.frame_id = "map"
            # Use the pose sample time so TF stays aligned with camera and LiDAR frames.
            if value.header.HasField("stamp"):
                odom.header.stamp.sec = value.header.stamp.sec
                odom.header.stamp.nanosec = value.header.stamp.nsec
            else:
                odom.header.stamp = deepcopy(self.time_msg)
            odom.child_frame_id = "base_link"
            for field in ("position", "orientation"):
                source, target = getattr(value.pose, field), getattr(odom.pose.pose, field)
                for axis in ("x", "y", "z", "w") if field == "orientation" else ("x", "y", "z"):
                    setattr(target, axis, getattr(source, axis))
            for field in ("linear", "angular"):
                source, target = getattr(value.twist, field), getattr(odom.twist.twist, field)
                target.x, target.y, target.z = source.x, source.y, source.z
            self.odom, self.odom_at = odom, time.monotonic()
            self.odom_pub.publish(odom)
            tf = TransformStamped(header=odom.header, child_frame_id=odom.child_frame_id)
            tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = (
                odom.pose.pose.position.x, odom.pose.pose.position.y, odom.pose.pose.position.z)
            tf.transform.rotation = odom.pose.pose.orientation
            self.tf.sendTransform(tf)
            self.observe_lap(odom.pose.pose.position)

    def select_planner(self, topic, hint=""):
        with self.lock:
            self.planner_hint = hint
            if topic == self.planner_topic:
                return
            self.hold()
            if self.path_sub:
                self.destroy_subscription(self.path_sub)
            self.planner_topic = topic
            self.path_error = ""
            self.path_sub = self.create_subscription(
                Path, topic, lambda path: self.receive_path(path, topic), 10) if topic else None

    def select_controller(self, ident, *, vehicle_frame, unstamped):
        with self.lock:
            controller = (ident, vehicle_frame, unstamped)
            if controller != self.controller:
                self.hold()
                self.controller = controller

    def receive_path(self, path, topic=None):
        with self.lock:
            if topic is not None and topic != self.planner_topic:
                return
            if (path.header.frame_id != "map" or not self.fresh_stamp(path.header.stamp, 1.) or
                    len(path.poses) < 2 or any(
                        p.header.frame_id not in ("", "map") or not all(math.isfinite(v) for v in (
                            p.pose.position.x, p.pose.position.y, p.pose.position.z))
                        for p in path.poses)):
                self.path_at = 0.
                self.path_error = "Planner path is invalid or stale. Check its frame, timestamp and waypoints."
                return
            self.path_error = ""
            self.path, self.path_at = path, time.monotonic()
            self.path_pub.publish(path)
            if self.controller[1] and self.odom:
                self.vehicle_path_pub.publish(self.vehicle_path(path))

    def vehicle_path(self, source):
        pose = self.odom.pose.pose
        q = pose.orientation
        yaw = math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        path = deepcopy(source)
        path.header.frame_id = "base_link"
        for waypoint in path.poses:
            point = waypoint.pose.position
            x, y = point.x - pose.position.x, point.y - pose.position.y
            point.x, point.y = c*x + s*y, -s*x + c*y
            point.z -= pose.position.z
            waypoint.header.frame_id = "base_link"
        return path

    def fresh_stamp(self, stamp, expiry):
        age = self.time_msg.sec - stamp.sec + (self.time_msg.nanosec - stamp.nanosec) * 1e-9
        return self.last_sim_ns is not None and -.05 <= age <= expiry

    def receive_command(self, msg):
        with self.lock:
            drive = msg.drive
            if not all(math.isfinite(x) for x in (drive.speed, drive.steering_angle, drive.acceleration)):
                self.command_at = 0.
                return
            if self.controller[2] and not (msg.header.stamp.sec or msg.header.stamp.nanosec):
                # The installed Simple Pure Pursuit publishes unstamped commands.
                # Bind them to the accepted path's time only while that path is live.
                if self.path_problem() or self.count_publishers(COMMAND) != 1:
                    self.command_at = 0.
                    return
                msg.header.stamp = self.path.header.stamp
            if not self.fresh_stamp(msg.header.stamp, .5):
                self.command_at = 0.
                return
            self.drive, self.command_at = msg, time.monotonic()

    def receive_brake(self, msg):
        if msg.data:
            self.hold()

    def hold(self):
        with self.lock:
            self.braked, self.autonomous = True, False
            self.manual_at = self.command_at = self.path_at = 0.
            self.manual = (0., 1., 0., True, 1.)
            self.transport.command()

    def release(self, autonomous):
        with self.lock:
            if self.placement_in_progress:
                raise RuntimeError("Wait for car placement to finish before enabling driving.")
            clock_sources = self.count_publishers("/clock")
            odom_sources = self.count_publishers("/odom")
            if clock_sources != 1 or odom_sources != 1:
                raise RuntimeError(f"Need one clock and one odometry publisher. Found {clock_sources} clock and "
                                   f"{odom_sources} odometry publishers.")
            if self.odom is None or time.monotonic() - self.odom_at > .5:
                raise RuntimeError("Waiting for fresh vehicle odometry.")
            if not self.stationary():
                raise RuntimeError("Stop the vehicle before changing driving authority.")
            if autonomous:
                problem = self.path_problem() or self.controller_problem()
                if problem:
                    raise RuntimeError(problem)
            self.braked, self.autonomous = False, autonomous
            if autonomous:
                self.manual_reverse = False
            self.manual_at = self.command_at = 0.

    def manual_input(self, throttle, brake, steer):
        with self.lock:
            if self.autonomous:
                self.hold()
            self.manual = (throttle, brake, steer, False, -1. if self.manual_reverse else 1.)
            self.manual_at = time.monotonic()

    def toggle_manual_reverse(self):
        with self.lock:
            if self.autonomous:
                raise RuntimeError("Take keyboard control before changing direction.")
            if not self.stationary():
                raise RuntimeError("Stop the car before changing direction.")
            self.manual_reverse = not self.manual_reverse
            self.manual_at = 0.
            self.transport.command()

    def speed(self):
        return self.odom.twist.twist.linear.x if self.odom else 0.

    def stationary(self):
        if not self.odom or time.monotonic() - self.odom_at > .5:
            return False
        velocity = self.odom.twist.twist.linear
        return math.hypot(velocity.x, velocity.y) < .1

    def unique_navigation(self):
        return self.count_publishers("/clock") == 1 and self.count_publishers("/odom") == 1

    def path_ready(self):
        return not self.path_problem()

    def path_problem(self):
        if not self.planner_topic:
            return "Enable one path planner or choose one in Sim Settings → Autonomous planner."
        if self.count_publishers(self.planner_topic) != 1:
            return f"Expected one planner publisher on {self.planner_topic}."
        if not self.path_at or time.monotonic() - self.path_at >= 1. or not self.fresh_stamp(self.path.header.stamp, 1.):
            return self.planner_hint or self.path_error or f"Waiting for a fresh map-frame path on {self.planner_topic}."
        return ""

    def controller_problem(self):
        if not self.controller[0]:
            return "Turn on one controller in Modules → Control."
        if self.count_publishers(COMMAND) != 1:
            return "Waiting for one controller command publisher. Check the Control module status."
        if self.count_publishers("/drive") != 1:
            return "The Gazebo bridge needs sole ownership of /drive."
        return ""

    def tick(self):
        with self.lock:
            now = time.monotonic()
            self.mode_pub.publish(Bool(data=self.autonomous))
            self.brake_pub.publish(Bool(data=self.braked))
            self.lap_pub.publish(Int32(data=self.laps))
            self.transport.grip.publish(Double(data=self.transport.effective_road_grip))
            if self.braked or now - self.odom_at > .5 or not self.unique_navigation():
                self.transport.command()
            elif not self.autonomous:
                self.transport.command(*self.manual) if now - self.manual_at < .2 else self.transport.command()
            elif self.path_ready() and not self.controller_problem() and now - self.command_at < .5:
                msg = self.drive
                speed = max(-30., min(30., msg.drive.speed))
                error = abs(speed) - abs(self.speed())
                braking = max(-error * .4, -msg.drive.acceleration / 6., 0.)
                if speed * self.speed() < -.03 or abs(speed) < .03:
                    braking = 1.
                brake = min(1., braking)
                throttle = 0. if brake else min(1., max(0., error * .4))
                self.drive_pub.publish(msg)
                self.transport.command(throttle, brake, msg.drive.steering_angle, False, -1. if speed < 0 else 1.)
            else:
                self.transport.command()

    def configure_map(self, mode, settings, seed):
        with self.lock:
            self.map_mode, self.map_settings, self.map_seed = mode, settings, seed
            if mode and not self.map_pub:
                qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                self.map_pub = self.create_publisher(LandmarkArray, "/map/global_cones", qos)
            elif not mode and self.map_pub:
                self.destroy_publisher(self.map_pub)
                self.map_pub = None
                self.message_at.pop("/map/global_cones", None)
                self.publish_cone_markers(LandmarkArray())
                self.map_cache_key = None
                self.seen.clear()

    def visible_cones(self, candidates):
        pose = self.odom.pose.pose
        q = pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y+q.z*q.z))
        c, s = math.cos(yaw), math.sin(yaw)
        for identifier, cone in candidates:
            dx, dy = cone.x - pose.position.x, cone.y - pose.position.y
            ahead, sideways = dx*c + dy*s, dy*c - dx*s
            if ahead > 0 and abs(sideways) <= ahead and math.hypot(dx, dy) <= 30:
                self.seen.add(identifier)

    def publish_map(self):
        with self.lock:
            if not self.map_pub or self.last_sim_ns is None:
                return
            key = (self.map_mode, self.map_settings, tuple(self.cones))
            if key != self.map_cache_key:
                self.map_cache_key = key
                self.map_candidates = map_faults(self.cones, self.map_mode, self.map_settings, self.map_seed)
                self.seen.clear()
            msg = LandmarkArray()
            msg.header.frame_id = "map"
            msg.header.stamp = self.time_msg
            if self.map_mode == "fake_slam" and self.odom:
                self.visible_cones(self.map_candidates)
            for identifier, cone in self.map_candidates:
                if self.map_mode == "fake_slam" and identifier not in self.seen:
                    continue
                landmark = Landmark(identifier=identifier, type=COLORS[cone.color], probability=1.)
                landmark.position.x, landmark.position.y, landmark.position.z = cone.x, cone.y, cone.z
                msg.landmarks.append(landmark)
            self.map_pub.publish(msg)
            self.note_message("/map/global_cones")
            self.publish_cone_markers(msg)
            name = "FakeSLAM" if self.map_mode == "fake_slam" else "FakeMAP"
            self.map_status.publish(String(data=f"{name}: {len(msg.landmarks)} cones in map"))

    def publish_cone_markers(self, landmarks):
        signature = tuple((item.identifier, item.type, item.position.x, item.position.y, item.position.z)
                          for item in landmarks.landmarks)
        if signature == self.map_marker_signature:
            return
        self.map_marker_signature = signature
        colors = ((.13, .42, 1.), (1., .82, .05), (1., .35, .08), (1., .35, .08), (.5, .5, .5))
        header = deepcopy(landmarks.header)
        header.frame_id = "map"
        markers = [Marker(header=header, action=Marker.DELETEALL)]
        for ident, color, x, y, z in signature:
            radius, height = cone_dimensions(color == COLORS["orange_big"])
            marker = Marker(header=header, type=Marker.CYLINDER, action=Marker.ADD, ns="cone_map", id=ident)
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = x, y, z + height / 2
            marker.pose.orientation.w = 1.
            marker.scale.x = marker.scale.y = 2 * radius
            marker.scale.z = height
            marker.color.r, marker.color.g, marker.color.b = colors[color if 0 <= color < len(colors) else 4]
            marker.color.a = 1.
            markers.append(marker)
        self.map_markers.publish(MarkerArray(markers=markers))

    def note_message(self, topic):
        with self.lock:
            self.message_at[topic] = time.monotonic()

    def watch_topics(self, topics):
        with self.lock:
            self.external_topics = set(topics)

    def update_monitors(self):
        with self.lock:
            entries = dict(self.get_topic_names_and_types())
            for topic, subscription in list(self.monitors.items()):
                if topic not in self.external_topics or topic not in entries:
                    self.destroy_subscription(subscription)
                    self.monitors.pop(topic)
                    self.message_at.pop(topic, None)
            for topic in self.external_topics - self.monitors.keys():
                types = entries.get(topic, [])
                if len(types) != 1 or not self.count_publishers(topic):
                    continue
                try:
                    message_type = get_message(types[0])
                    self.monitors[topic] = self.create_subscription(
                        message_type, topic, lambda _, key=topic: self.note_message(key),
                        qos_profile_sensor_data, raw=True)
                except (AttributeError, ImportError, ValueError):
                    continue

    def message_status(self, topic):
        if not self.count_publishers(topic):
            return "Waiting for publisher"
        with self.lock:
            stamp = self.message_at.get(topic)
        if stamp is None:
            return "Waiting for data"
        if time.monotonic() - stamp > 2.5:
            return "Data stalled"
        return "Publishing data"

    def set_gate(self, gate):
        with self.lock:
            self.gate, self.lap_previous = gate, None
            self.laps, self.travel, self.lap_started_at = 0, 0., None
            self.last_lap_s = None

    def observe_lap(self, point):
        if not self.gate:
            return
        x, y, yaw, width = self.gate
        dx, dy = point.x - x, point.y - y
        along = math.cos(yaw) * dx + math.sin(yaw) * dy
        across = -math.sin(yaw) * dx + math.cos(yaw) * dy
        previous = self.lap_previous
        self.lap_previous = (along, across)
        if previous is None or self.last_sim_ns is None:
            return
        prev_along, prev_across = previous
        self.travel += math.hypot(along - prev_along, across - prev_across)
        sim = self.last_sim_ns * 1.e-9
        if prev_along < 0. <= along:
            fraction = -prev_along / (along - prev_along)
            crossing = prev_across + fraction * (across - prev_across)
            if abs(crossing) <= width / 2:
                if self.lap_started_at is None:
                    self.lap_started_at = sim
                    self.travel = 0.
                elif self.travel > max(15., 3 * width):
                    self.laps += 1
                    self.last_lap_s = sim - self.lap_started_at
                    self.travel = 0.
                    self.lap_started_at = sim
        elif (self.lap_started_at is None and 0. <= prev_along < .25 <= along
              and abs(across) <= width / 2):
            # A car placed directly on the line may never sample the negative side.
            self.lap_started_at = sim
            self.travel = 0.
