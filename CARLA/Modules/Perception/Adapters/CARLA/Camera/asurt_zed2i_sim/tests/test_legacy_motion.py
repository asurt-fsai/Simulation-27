from copy import deepcopy

import pytest
from builtin_interfaces.msg import Time
from nav_msgs.msg import Odometry

from asurt_zed2i_sim.legacy_motion import LegacyMotion


def sample(sec=20, nanosec=0):
    message = Odometry()
    message.header.stamp = Time(sec=sec, nanosec=nanosec)
    message.header.frame_id = "map"
    message.child_frame_id = "base_link"
    message.pose.pose.position.z = 1.2
    message.pose.pose.orientation.x = 0.6
    message.pose.pose.orientation.w = 0.8
    message.twist.twist.linear.y = 1.5
    message.twist.twist.angular.z = -0.3
    message.pose.covariance[0] = 0.04
    message.twist.covariance[35] = 0.09
    return message


def test_copies_full_odometry_and_pose():
    source = sample()
    odom, pose = LegacyMotion().messages(source)
    assert odom == source
    assert pose.header == source.header
    assert pose.pose == source.pose.pose
    source.pose.pose.position.z = 3.0
    assert odom.pose.pose.position.z == pose.pose.position.z == 1.2


def test_drops_duplicate_out_of_order_and_out_of_window_samples():
    motion = LegacyMotion()
    motion.observe_clock(Time(sec=20))
    assert motion.messages(sample()) is not None
    assert motion.messages(sample()) is None
    assert motion.messages(sample(19, 900_000_000)) is None
    assert motion.messages(sample(21)) is None
    motion.observe_clock(Time(sec=21))
    assert motion.messages(sample(20, 100_000_000)) is None
    assert motion.messages(sample(21)) is not None


def test_recognizes_a_reset_and_rejects_a_delayed_pre_reset_message():
    motion = LegacyMotion()
    motion.observe_clock(Time(sec=20))
    assert motion.messages(sample()) is not None
    motion.observe_clock(Time(sec=19, nanosec=990_000_000))
    assert motion.messages(sample(19, 995_000_000)) is None
    motion.observe_clock(Time(sec=1))
    assert motion.messages(sample()) is None
    assert motion.messages(sample(1)) is not None


@pytest.mark.parametrize("fault", (
    lambda m: setattr(m.header, "frame_id", "camera_optical"),
    lambda m: setattr(m, "child_frame_id", ""),
    lambda m: setattr(m.header, "stamp", Time()),
    lambda m: setattr(m.pose.pose.position, "x", float("nan")),
    lambda m: setattr(m.pose.pose.orientation, "w", 0.0),
    lambda m: setattr(m.twist.twist.angular, "x", float("inf")),
    lambda m: m.pose.covariance.__setitem__(0, float("nan")),
    lambda m: m.twist.covariance.__setitem__(35, float("nan")),
))
def test_invalid_message_does_not_advance_the_guard(fault):
    motion = LegacyMotion()
    valid = sample()
    invalid = deepcopy(valid)
    fault(invalid)
    assert motion.messages(invalid) is None
    assert motion.messages(valid) is not None
