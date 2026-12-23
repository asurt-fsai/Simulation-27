"""Run the installed ASURT stereo detector on Gazebo's ROS image streams."""
from array import array
from collections import deque
from dataclasses import replace
from concurrent.futures import ThreadPoolExecutor
import argparse
import math
import time

import cv2
import numpy as np
import rclpy
from asurt_zed2i_sim.detection import CONE_LABEL_IDS, detect_stereo
from asurt_zed2i_sim.legacy_motion import LegacyMotion
from asurt_zed2i_sim.optics import ADSDV_MOUNT_PITCH_DEG, Calibration
from asurt_zed2i_sim.stereo_sync import StereoSynchronizer
from asurt_zed2i_sim.tracking import ConeTracker
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, qos_profile_sensor_data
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


def draw_overlay(image, cones):
    overlay = image.copy()
    height, width = overlay.shape[:2]
    labels = []
    font = cv2.FONT_HERSHEY_SIMPLEX
    for cone in sorted(cones, key=lambda item: item.x):
        x, y, w, h = cone.box
        color = tuple(round(value * 255.) for value in reversed(COLORS[cone.color]))
        cv2.rectangle(overlay, (x, y), (x + w, y + h), color, 1)
        text = f"{cone.x:.1f} m"
        (text_w, text_h), descent = cv2.getTextSize(text, font, .35, 1)
        u = max(0, min(x, width - text_w - 4))
        for v in (y - 3, y + h + text_h + 5):
            left, top, right, bottom = u, v - text_h - 2, u + text_w + 4, v + descent
            if top < 0 or bottom >= height:
                continue
            if any(left < r and right > l and top < b and bottom > t for l, t, r, b in labels):
                continue
            labels.append((left, top, right, bottom))
            cv2.rectangle(overlay, (left, top), (right, bottom), (24, 24, 24), cv2.FILLED)
            cv2.putText(overlay, text, (u + 2, v), font, .35, color, 1, cv2.LINE_AA)
            break
    return overlay


def ground_range(cone, calibration, up, height):
    """Refine a stereo-confirmed detection against the flat course surface."""
    x, y, w, h = cone.box
    if h < 7 or x <= 0 or x + w >= calibration.width or y + h >= calibration.height:
        return cone
    eye = calibration.eye_in_base_link("left")
    ray_base = calibration.point_from_depth(x + w / 2., y + h - .5, 1.)
    incidence = sum(axis * (tip - origin) for axis, tip, origin in zip(up, ray_base, eye))
    if incidence >= -.02:
        return cone
    depth = -(height + sum(axis * origin for axis, origin in zip(up, eye))) / incidence
    foot = calibration.point_from_depth(x + w / 2., y + h - .5, depth)
    if foot is None or not .55 * cone.x < foot[0] < 1.65 * cone.x:
        return cone
    center = calibration.point_from_depth(x + w / 2., y + h / 2., depth)
    # Feet cover few pixels at long range. Blend their estimate with stereo.
    share = min(.9, h / 13.)
    return replace(cone, x=cone.x + share * (center[0] - cone.x),
                   y=cone.y + share * (center[1] - cone.y),
                   z=cone.z + share * (center[2] - cone.z))


class ZedDetection(Node):
    def __init__(self, backend, model, confidence):
        super().__init__("asurt_gazebo_zed2i")
        cv2.setNumThreads(1)
        self.calibration = Calibration(mount_pitch_deg=ADSDV_MOUNT_PITCH_DEG)
        self.detector = detect_stereo
        if backend == "yolo26":
            from asurt_zed2i_sim.yolo26 import Yolo26Stereo
            self.detector = Yolo26Stereo(model_path=model, confidence=confidence, cpu_threads=1).detect_stereo
        self.enabled = backend != "off"
        videos = QoSProfile(depth=2, reliability=qos_profile_sensor_data.reliability)
        self.overlay = self.create_publisher(Image, ROOT + "/rgb/cones_overlay", videos)
        self.detections = self.create_publisher(ObjectsStamped, ROOT + "/obj_det/objects", 10) if self.enabled else None
        self.markers = self.create_publisher(MarkerArray, ROOT + "/cone_markers", 10) if self.enabled else None
        self.odom = self.create_publisher(Odometry, ROOT + "/odom", 10)
        self.pose = self.create_publisher(PoseStamped, ROOT + "/pose", 10)
        self.legacy_motion = LegacyMotion()
        self.tracker = ConeTracker()
        self.motion_samples = deque(maxlen=40)
        # The eyes activate separately in Gazebo. Allow their render schedules
        # to be offset by up to two simulation ticks at the 6 Hz capture rate.
        self.stereo = StereoSynchronizer(max_skew_s=2 * PHYSICS_STEP_SECONDS + 1.e-6,
                                         max_pending_per_eye=3)
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.future = None
        self.create_subscription(Odometry, "/odom", self.on_odometry, qos_profile_sensor_data)
        for eye in (("left", "right") if self.enabled else ("left",)):
            self.create_subscription(Image, f"{ROOT}/{eye}/image_rect_color",
                                     lambda msg, side=eye: self.on_image(side, msg), videos)
        self.create_timer(.02, self.update)
        self.get_logger().info(f"ZED 2i stereo from Gazebo · detection={backend} · model={model or 'none'}")

    def on_odometry(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        up = (2*(q.x*q.z - q.w*q.y), 2*(q.y*q.z + q.w*q.x), 1-2*(q.x*q.x + q.y*q.y))
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if self.motion_samples and stamp < self.motion_samples[-1][0]:
            self.motion_samples.clear()
        self.motion_samples.append((stamp, (p.x, p.y, yaw), up, p.z))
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

    def infer(self, left, right, motion, observed_at):
        image = bgr(left)
        cones = self.detector(image, bgr(right), self.calibration)
        pose = None
        if motion:
            _, pose, up, height = motion
            cones = [ground_range(cone, self.calibration, up, height) for cone in cones]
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
            motion = min(self.motion_samples, key=lambda sample: abs(sample[0] - left[0]), default=None)
            if motion and abs(motion[0] - left[0]) > 50_000_000:
                motion = None
            self.future = self.pool.submit(self.infer, left[1], right[1], motion, left[3])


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
