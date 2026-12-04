import math
import unittest

from asurt_zed2i_sim.optics import Calibration


class MountTests(unittest.TestCase):
    def test_downward_center_ray_agrees_with_optical_transform(self):
        calibration = Calibration(mount_pitch_deg=-15.0, mount_yaw_deg=30.0)
        pitch, yaw = math.radians(15), math.radians(-30)
        left = calibration.eye_in_base_link("left")
        right = calibration.eye_in_base_link("right")
        self.assertAlmostEqual(math.dist(left, right), calibration.baseline_m)
        forward = calibration.mount_z / math.tan(pitch)
        depth = calibration.mount_z / math.sin(pitch)
        x, y, z = calibration.point_from_depth(calibration.cx, calibration.cy, depth)
        self.assertAlmostEqual(x, left[0] + math.cos(yaw) * forward)
        self.assertAlmostEqual(y, left[1] + math.sin(yaw) * forward)
        self.assertAlmostEqual(z, 0.0)
        qx, qy, qz, qw = calibration.body_rotation()
        self.assertAlmostEqual(2 * (qx*qz - qw*qy), -math.sin(pitch))
