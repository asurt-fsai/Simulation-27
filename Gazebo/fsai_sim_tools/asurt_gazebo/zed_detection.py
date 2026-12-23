"""Run the installed ASURT stereo detector on Gazebo's ROS image streams."""
from array import array
from concurrent.futures import ThreadPoolExecutor
import argparse
import math
import time

import cv2
import numpy as np
import rclpy
from asurt_zed2i_sim.detection import CONE_LABEL_IDS, detect_stereo, draw_overlay
from asurt_zed2i_sim.legacy_motion import LegacyMotion
from asurt_zed2i_sim.optics import ADSDV_MOUNT_PITCH_DEG, Calibration
from asurt_zed2i_sim.stereo_sync import StereoSynchronizer
from asurt_zed2i_sim.tracking import ConeTracker
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.utilities import remove_ros_args
from sensor_msgs.msg import Image
from std_msgs.msg import Header
from visualization_msgs.msg import Marker, MarkerArray
from zed_msgs.msg import Object, ObjectsStamped

from .assets import PHYSICS_STEP_SECONDS

ROOT = "/zed/zed_node"
COLORS = {"blue": (.03, .18, 1.), "yellow": (1., .9, .02),
          "orange": (1., .35, .02), "large_orange": (1., .25, .01)}


def bgr(msg):
    rows = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.step)
    image = rows[:, :msg.width * 3].reshape(msg.height, msg.width, 3)
    return cv2.cvtColor(image, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else image


def objects(cones, stamp):
    message = ObjectsStamped(header=Header(stamp=stamp, frame_id="base_link"))
    for cone in cones:
        obj = Object(label=f"{cone.color}_cone", label_id=CONE_LABEL_IDS[cone.color],
                     confidence=float(cone.confidence),
                     position=[float(cone.x), float(cone.y), float(cone.z)],
                     tracking_state=1, tracking_available=True, sublabel=f"asurt_track_{cone.id}")
        x, y, w, h = cone.box
        for corner, (u, v) in zip(obj.bounding_box_2d.corners, ((x, y), (x+w, y), (x+w, y+h), (x, y+h))):
            corner.kp = [int(u), int(v)]
        obj.dimensions_3d = [0.285, 0.505, 0.285] if cone.color == "large_orange" else [0.22, 0.325, 0.22]
        message.objects.append(obj)
    return message


def cone_markers(cones, header):
    result = MarkerArray()
    for cone in cones:
        marker = Marker(header=header, ns="zed2i_detected_cones", id=cone.id,
                        type=Marker.CYLINDER, action=Marker.ADD)
        marker.pose.position.x = float(cone.x)
        marker.pose.position.y = float(cone.y)
        marker.pose.position.z = float(cone.z)
        marker.pose.orientation.w = 1.
        marker.scale.x = marker.scale.y = .285 if cone.color == "large_orange" else .22
        marker.scale.z = .505 if cone.color == "large_orange" else .325
        marker.color.r, marker.color.g, marker.color.b = COLORS[cone.color]
        marker.color.a = 1.
        marker.lifetime.sec = 1
        result.markers.append(marker)
    return result


class ZedDetection(Node):
    def __init__(self, backend, model, confidence):
        super().__init__("asurt_gazebo_zed2i")
        cv2.setNumThreads(1)
        self.calibration = Calibration(mount_pitch_deg=ADSDV_MOUNT_PITCH_DEG)
        self.detector = detect_stereo
        if backend == "yolo26":
            from asurt_zed2i_sim.yolo26 import Yolo26Stereo
            self.detector = Yolo26Stereo(model_path=model, confidence=confidence).detect_stereo
        self.enabled = backend != "off"
        self.overlay = self.create_publisher(Image, ROOT + "/rgb/cones_overlay", qos_profile_sensor_data)
        self.detections = self.create_publisher(ObjectsStamped, ROOT + "/obj_det/objects", 10) if self.enabled else None
        self.markers = self.create_publisher(MarkerArray, ROOT + "/cone_markers", 10) if self.enabled else None
        self.odom = self.create_publisher(Odometry, ROOT + "/odom", 10)
        self.pose = self.create_publisher(PoseStamped, ROOT + "/pose", 10)
        self.legacy_motion = LegacyMotion()
        self.tracker = ConeTracker()
        self.vehicle_pose = None
        self.pose_at = 0.
        # The eyes activate separately in Gazebo. Allow their render schedules
        # to be offset by up to two simulation ticks at the 6 Hz capture rate.
        self.stereo = StereoSynchronizer(max_skew_s=2 * PHYSICS_STEP_SECONDS + 1.e-6,
                                         max_pending_per_eye=3)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.create_subscription(Odometry, "/odom", self.on_odometry, qos_profile_sensor_data)
        for eye in (("left", "right") if self.enabled else ("left",)):
            self.create_subscription(Image, f"{ROOT}/{eye}/image_rect_color",
                                     lambda msg, side=eye: self.on_image(side, msg), qos_profile_sensor_data)
        self.create_timer(.02, self.update)
        self.get_logger().info(f"ZED 2i stereo from Gazebo · detection={backend} · model={model or 'none'}")

    def on_odometry(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.vehicle_pose = (p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z)))
        self.pose_at = time.monotonic()
        motion = self.legacy_motion.messages(msg)
        if motion is not None:
            self.odom.publish(motion[0])
            self.pose.publish(motion[1])

    def on_image(self, eye, msg):
        if not self.enabled:
            if self.overlay.get_subscription_count():
                self.overlay.publish(msg)
            return
        if (msg.encoding not in ("rgb8", "bgr8") or
                (msg.width, msg.height) != (self.calibration.width, self.calibration.height)):
            self.get_logger().error("ZED image does not match the installed stereo calibration.", throttle_duration_sec=5.)
            return
        stamp = msg.header.stamp
        ns = stamp.sec * 10**9 + stamp.nanosec
        self.stereo.add(eye, ns, ns * 1.e-9, msg, time.monotonic())

    def infer(self, left, right, pose, observed_at):
        image = bgr(left)
        cones = self.detector(image, bgr(right), self.calibration)
        return left, image, self.tracker.update(cones, pose, observed_at=observed_at)

    def update(self):
        if not self.enabled:
            return
        if self.future:
            if not self.future.done():
                return
            left, image, cones = self.future.result()
            self.future = None
            message = objects(cones, left.header.stamp)
            self.detections.publish(message)
            if self.markers.get_subscription_count():
                self.markers.publish(cone_markers(cones, message.header))
            if self.overlay.get_subscription_count():
                overlay = draw_overlay(image, cones)
                self.overlay.publish(Image(header=left.header, height=left.height, width=left.width,
                                           encoding="bgr8", step=left.width*3, data=array("B", overlay.tobytes())))
        pair = self.stereo.pop_latest()
        if pair:
            left, right, _ = pair
            pose = self.vehicle_pose if time.monotonic() - self.pose_at < 1.5 else None
            self.future = self.pool.submit(self.infer, left[1], right[1], pose, left[3])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("backend", choices=("off", "hsv", "yolo26"))
    parser.add_argument("model")
    parser.add_argument("confidence", type=float)
    args = parser.parse_args(remove_ros_args()[1:])
    rclpy.init()
    node = None
    try:
        node = ZedDetection(args.backend, args.model, args.confidence)
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.pool.shutdown(cancel_futures=True)
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
