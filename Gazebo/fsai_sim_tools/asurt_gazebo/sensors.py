"""Relay Gazebo sensors to conventional ROS 2 messages and vehicle TF."""
from array import array
import math
import xml.etree.ElementTree as ET

import numpy as np

from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from gz.msgs10.camera_info_pb2 import CameraInfo as GzCameraInfo
from gz.msgs10.image_pb2 import Image as GzImage
from gz.math7 import Angle, Quaterniond, SphericalCoordinates, Vector3d
from gz.msgs10.pointcloud_packed_pb2 import PointCloudPacked
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, NavSatFix, NavSatStatus, PointCloud2, PointField
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster

from .assets import ZED_BASELINE
from .atmosphere import Atmosphere
from . import ultra_puck


def header(msg, frame):
    return Header(stamp=Time(sec=msg.header.stamp.sec, nanosec=msg.header.stamp.nsec), frame_id=frame)


def copy_fields(source, target, fields):
    for field in fields:
        setattr(target, field, getattr(source, field))


def image(msg, frame):
    encoding = {1: "mono8", 3: "rgb8", 4: "rgba8", 8: "bgr8"}.get(msg.pixel_format_type)
    if encoding is None:
        return None
    return Image(header=header(msg, frame), height=msg.height, width=msg.width,
                 encoding=encoding, step=msg.step, data=array("B", msg.data))


def camera_info(msg, frame):
    model = {0: "plumb_bob", 1: "rational_polynomial", 2: "equidistant"}.get(msg.distortion.model, "")
    result = CameraInfo(header=header(msg, frame), height=msg.height, width=msg.width,
                        distortion_model=model, d=list(msg.distortion.k))
    for attr, values, size in (("k", msg.intrinsics.k, 9), ("p", msg.projection.p, 12),
                               ("r", msg.rectification_matrix, 9)):
        if len(values) == size:
            setattr(result, attr, list(values))
    if frame == "zed_right_camera_optical_frame":
        result.p[3] = -result.p[0] * ZED_BASELINE
    return result


def pointcloud(msg, frame):
    fields = [PointField(name=f.name, offset=f.offset, count=f.count, datatype=f.datatype + 1)
              for f in msg.field]
    return PointCloud2(header=header(msg, frame), height=msg.height, width=msg.width,
                       fields=fields, point_step=msg.point_step, row_step=msg.row_step,
                       is_bigendian=msg.is_bigendian, is_dense=msg.is_dense, data=array("B", msg.data))


def quaternion(rpy):
    r, p, y = [float(x) / 2 for x in rpy]
    cr, cp, cy = math.cos(r), math.cos(p), math.cos(y)
    sr, sp, sy = math.sin(r), math.sin(p), math.sin(y)
    return (sr*cp*cy - cr*sp*sy, cr*sp*cy + sr*cp*sy,
            cr*cp*sy - sr*sp*cy, cr*cp*cy + sr*sp*sy)


class Sensors:
    def __init__(self, bridge, vehicle, world):
        self.bridge = bridge
        self.gz = bridge.transport.node
        self.groups = {}
        self.inertial_data = {}
        world = ET.parse(world).find("world")
        self.gravity = Vector3d(*map(float, world.findtext("gravity", "0 0 -9.8").split()))
        coords = world.find("spherical_coordinates")
        self.georeference = SphericalCoordinates(
            SphericalCoordinates.EARTH_WGS84,
            Angle(math.radians(float(coords.findtext("latitude_deg")))),
            Angle(math.radians(float(coords.findtext("longitude_deg")))),
            float(coords.findtext("elevation")),
            Angle(math.radians(float(coords.findtext("heading_deg")))),
        )
        self.gps_publisher = self.imu_publisher = self.motion_subscription = None
        self.previous_motion = None
        self.stereo_atmosphere = {side: Atmosphere(self.gz) for side in ("left", "right")}
        self.static = StaticTransformBroadcaster(bridge)
        transforms = []
        for joint in ET.parse(vehicle).getroot().findall("joint[@type='fixed']"):
            origin = joint.find("origin")
            transform = TransformStamped()
            transform.header.frame_id = joint.find("parent").get("link")
            transform.child_frame_id = joint.find("child").get("link")
            xyz = origin.get("xyz", "0 0 0").split() if origin is not None else ["0"] * 3
            rpy = origin.get("rpy", "0 0 0").split() if origin is not None else ["0"] * 3
            for axis, value in zip("xyz", xyz):
                setattr(transform.transform.translation, axis, float(value))
            for axis, value in zip("xyzw", quaternion(rpy)):
                setattr(transform.transform.rotation, axis, value)
            transforms.append(transform)
        self.static.sendTransform(transforms)

    def set_enabled(self, group, enabled):
        if enabled and group not in self.groups:
            self.groups[group] = []
            for channel in self.channels(group):
                self.connect(group, *channel)
            if group == "inertial":
                self.gps_publisher = self.bridge.create_publisher(NavSatFix, "/gps/fix", qos_profile_sensor_data)
                self.imu_publisher = self.bridge.create_publisher(Imu, "/imu", qos_profile_sensor_data)
                self.motion_subscription = self.bridge.create_subscription(
                    Odometry, "/odom", self.forward_motion, qos_profile_sensor_data)
        elif not enabled and group in self.groups:
            with self.bridge.lock:
                channels = self.groups.pop(group)
                if group == "inertial":
                    self.inertial_data.clear()
                    self.bridge.message_at.pop("/gps/fix", None)
                    self.bridge.message_at.pop("/imu", None)
                    self.bridge.destroy_subscription(self.motion_subscription)
                    self.bridge.destroy_publisher(self.gps_publisher)
                    self.bridge.destroy_publisher(self.imu_publisher)
                    self.motion_subscription = self.gps_publisher = self.imu_publisher = None
                    self.previous_motion = None
            for topic, publisher in channels:
                self.gz.unsubscribe(topic)
                ros_topic = publisher.topic_name
                with self.bridge.lock:
                    self.bridge.message_at.pop(ros_topic, None)
                    self.bridge.destroy_publisher(publisher)
            if group == "stereo":
                for atmosphere in self.stereo_atmosphere.values():
                    atmosphere.close()

    def forward_motion(self, odometry):
        # Use the current Gazebo actor's kinematics across chassis replacements.
        # The stock sensor systems can retain measurements of a deleted actor.
        point = odometry.pose.pose.position
        geographic = self.georeference.position_transform(
            Vector3d(point.x, point.y, point.z), SphericalCoordinates.LOCAL2,
            SphericalCoordinates.SPHERICAL)
        msg = NavSatFix(header=Header(stamp=odometry.header.stamp, frame_id="gps_link"),
                        status=NavSatStatus(status=NavSatStatus.STATUS_FIX, service=NavSatStatus.SERVICE_GPS),
                        latitude=math.degrees(geographic.x()), longitude=math.degrees(geographic.y()),
                        altitude=geographic.z())
        with self.bridge.lock:
            if self.gps_publisher is None:
                return
            self.gps_publisher.publish(msg)
            self.inertial_data["/gps/fix"] = msg
            self.bridge.note_message("/gps/fix")
            self.forward_imu(odometry)

    def forward_imu(self, odometry):
        stamp = odometry.header.stamp
        stamp_ns = stamp.sec * 10**9 + stamp.nanosec
        orientation = odometry.pose.pose.orientation
        rotation = Quaterniond(orientation.w, orientation.x, orientation.y, orientation.z)
        linear = odometry.twist.twist.linear
        velocity = rotation.rotate_vector(Vector3d(linear.x, linear.y, linear.z))
        previous = self.previous_motion
        self.previous_motion = stamp_ns, velocity
        if previous is None:
            return
        dt = (stamp_ns - previous[0]) * 1.e-9
        if not 0. < dt <= .12:
            return
        specific_force = rotation.rotate_vector_reverse((velocity - previous[1]) / dt - self.gravity)
        msg = Imu(header=Header(stamp=stamp, frame_id="imu_link"), orientation=orientation,
                  angular_velocity=odometry.twist.twist.angular)
        msg.linear_acceleration.x = specific_force.x()
        msg.linear_acceleration.y = specific_force.y()
        msg.linear_acceleration.z = specific_force.z()
        self.imu_publisher.publish(msg)
        self.inertial_data["/imu"] = msg
        self.bridge.note_message("/imu")

    def close(self):
        for group in list(self.groups):
            self.set_enabled(group, False)

    @staticmethod
    def channels(group):
        if group == "lidar":
            yield ultra_puck.CALIBRATED_CLOUD, "/velodyne_points", "velodyne", PointCloudPacked, PointCloud2, pointcloud
        if group == "stereo":
            for side in ("left", "right"):
                root = f"/zed/zed_node/{side}"
                frame = f"zed_{side}_camera_optical_frame"
                yield root + "/image_rect_color", root + "/image_rect_color", frame, GzImage, Image, image
                yield root + "/camera_info", root + "/camera_info", frame, GzCameraInfo, CameraInfo, camera_info

    def connect(self, group, gz_topic, ros_topic, frame, from_type, to_type, convert):
        publisher = self.bridge.create_publisher(to_type, ros_topic, qos_profile_sensor_data)

        def forward(message):
            converted = convert(message, frame)
            if group == "stereo" and converted is not None and from_type is GzImage:
                fog, dust, _ = self.bridge.transport.atmosphere
                side = "left" if frame.startswith("zed_left") else "right"
                atmosphere = self.stereo_atmosphere[side]
                if (converted.encoding == "rgb8" and (fog > 0 or dust > 0 or atmosphere.topic)
                        and message.step >= message.width * 3 and len(message.data) == message.height * message.step):
                    pixels = np.frombuffer(message.data, dtype=np.uint8).reshape(message.height, message.step)
                    rgb = pixels[:, :message.width * 3].reshape(message.height, message.width, 3)
                    shaded = atmosphere.apply(rgb, f"/asurt/zed/{side}/depth", fog, dust)
                    if shaded is not rgb:
                        converted.step = message.width * 3
                        converted.data = array("B", shaded.tobytes())
            # Drop callbacks already queued by Gazebo after a subscription has been disabled.
            with self.bridge.lock:
                if converted is not None and (gz_topic, publisher) in self.groups.get(group, ()):
                    publisher.publish(converted)
                    self.bridge.note_message(ros_topic)

        self.groups[group].append((gz_topic, publisher))
        self.gz.subscribe(from_type, gz_topic, forward)
