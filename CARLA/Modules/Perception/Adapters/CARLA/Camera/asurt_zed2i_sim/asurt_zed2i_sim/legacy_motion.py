"""Publish the bridge's vehicle pose under the legacy simulated ZED topics."""

from copy import deepcopy
from math import isclose, isfinite

from geometry_msgs.msg import PoseStamped

MAX_MOTION_AGE_NS = 500_000_000
CLOCK_RESET_NS = 100_000_000


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def components(vector):
    return vector.x, vector.y, vector.z


class LegacyMotion:
    def __init__(self):
        self.last_sample_ns = None
        self.clock_ns = None

    def observe_clock(self, stamp):
        now = stamp_ns(stamp)
        if self.clock_ns is None or now >= self.clock_ns:
            self.clock_ns = now
        elif now < self.clock_ns - CLOCK_RESET_NS:
            self.clock_ns = now
            self.last_sample_ns = None

    def messages(self, source):
        if (source.header.frame_id.lstrip("/") not in ("map", "odom", "world")
                or not source.child_frame_id.strip("/")
                or any(c.isspace() for c in source.child_frame_id)):
            return None

        timestamp = stamp_ns(source.header.stamp)
        if timestamp <= 0 or (self.last_sample_ns is not None and timestamp <= self.last_sample_ns):
            return None
        if self.clock_ns is not None and abs(self.clock_ns - timestamp) > MAX_MOTION_AGE_NS:
            return None

        position = source.pose.pose.position
        orientation = source.pose.pose.orientation
        twist = source.twist.twist
        q = (*components(orientation), orientation.w)
        if not all(isfinite(v) for v in (
            *components(position), *q, *components(twist.linear), *components(twist.angular),
            *source.pose.covariance, *source.twist.covariance,
        )):
            return None
        if not isclose(sum(v * v for v in q), 1.0, abs_tol=1e-3):
            return None

        odom = deepcopy(source)
        pose = PoseStamped(header=deepcopy(odom.header), pose=deepcopy(odom.pose.pose))
        self.last_sample_ns = timestamp
        return odom, pose
