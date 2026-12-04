"""Stereo pinhole calibration. Factory per-unit calibration supersedes defaults."""
from dataclasses import dataclass
from math import cos, isfinite, radians, sin, tan

ADSDV_MOUNT_PITCH_DEG = -15.0


@dataclass(frozen=True)
class Calibration:
    width: int = 640
    height: int = 360
    hfov_deg: float = 110.0
    baseline_m: float = 0.120
    mount_x: float = 0.484
    mount_y: float = 0.037
    mount_z: float = 0.727
    mount_pitch_deg: float = 0.0
    mount_yaw_deg: float = 0.0

    def __post_init__(self):
        if not (self.width > 20 and self.height > 20 and 10 < self.hfov_deg < 170):
            raise ValueError("Invalid image dimensions or horizontal field of view")
        if not 0.02 < self.baseline_m < 0.5:
            raise ValueError("Invalid stereo baseline")
        if not all(isfinite(v) for v in (self.mount_x, self.mount_y, self.mount_z,
                                          self.mount_pitch_deg, self.mount_yaw_deg)):
            raise ValueError("Invalid camera mount")

    @property
    def ros_angles(self):
        # CARLA pitch is positive up and yaw is positive right.
        return -radians(self.mount_pitch_deg), -radians(self.mount_yaw_deg)

    def body_rotation(self):
        pitch, yaw = self.ros_angles
        sp, cp = sin(pitch / 2), cos(pitch / 2)
        sy, cy = sin(yaw / 2), cos(yaw / 2)
        return -sy * sp, cy * sp, sy * cp, cy * cp

    def eye_in_base_link(self, eye):
        _, yaw = self.ros_angles
        side = self.baseline_m / 2 if eye == "left" else -self.baseline_m / 2
        return self.mount_x - sin(yaw) * side, self.mount_y + cos(yaw) * side, self.mount_z

    @property
    def fx(self):
        return self.width / (2 * tan(radians(self.hfov_deg) / 2))

    @property
    def fy(self):
        return self.fx

    @property
    def cx(self):
        return self.width / 2.0

    @property
    def cy(self):
        return self.height / 2.0

    def point_in_base_link(self, u, v, disparity):
        """Return x-forward, y-left, z-up (REP-103), in metres.

        Uses rectified stereo disparity; never looks up CARLA cone actor positions.
        """
        if disparity <= 0.75:
            return None
        depth = self.fx * self.baseline_m / disparity
        return self.point_from_depth(u, v, depth)

    def point_from_depth(self, u, v, depth):
        """Project a rectified left-eye pixel at estimated optical depth."""
        if not 0.35 <= depth <= 35.0:
            return None
        left = -(u - self.cx) * depth / self.fx
        up = -(v - self.cy) * depth / self.fy
        pitch, yaw = self.ros_angles
        forward = cos(pitch) * depth + sin(pitch) * up
        x, y, z = self.eye_in_base_link("left")
        return (float(x + cos(yaw) * forward - sin(yaw) * left),
                float(y + sin(yaw) * forward + cos(yaw) * left),
                float(z - sin(pitch) * depth + cos(pitch) * up))
