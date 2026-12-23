"""Module providing a function printing python version."""

from typing import Optional, Tuple
import math
from collections import deque
import numpy as np

try:
    from nav_msgs.msg import Odometry
except ImportError:
    class _Point:
        def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0) -> None:
            self.x, self.y, self.z = x, y, z

    class _Quaternion:
        def __init__(self, x: float = 0.0, y: float = 0.0, z: float = 0.0, w: float = 1.0) -> None:
            self.x, self.y, self.z, self.w = x, y, z, w

    class _Pose:
        def __init__(self) -> None:
            self.position = _Point()
            self.orientation = _Quaternion()

    class _PoseWithCovariance:
        def __init__(self) -> None:
            self.pose = _Pose()

    class Odometry:  # type: ignore[no-redef]
        def __init__(self) -> None:
            self.pose = _PoseWithCovariance()

try:
    from tf_transformations import euler_from_quaternion
except ImportError:
    def euler_from_quaternion(quaternion) -> Tuple[float, float, float]:
        x, y, z, w = quaternion
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        sinp = 2.0 * (w * y - z * x)
        pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)

        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        return (roll, pitch, yaw)


# Formula Student UK 2027 Rules - Section D4.1 (Skidpad Track Layout, Figure 8)
CIRCLE_CENTERS_DISTANCE = 18.25  # D4.1.2: Distance between circle centres (m)
INNER_CIRCLE_DIAMETER = 15.25    # D4.1.2: Inner circle line diameter (m) -> radius 7.625 m
OUTER_CIRCLE_DIAMETER = 21.25    # D4.1.2: Outer circle line diameter (m) -> radius 10.625 m
TRACK_WIDTH = 3.00               # D4.1.5: Driving path & entry/exit gate width (m)
INNER_CONES_COUNT = 16           # D4.1.3: 16 cones inside each inner circle
OUTER_CONES_COUNT = 13           # D4.1.3: 13 cones outside each outer circle
DEFAULT_ORIGIN_X = 15.0          # Initial longitudinal estimate of start/finish crossing (m)


class SendPath():
    """
    Class for generating a path for the skidpad according to FSUK 2027 Rules (D4.1).

    Attributes:
        state (Odometry): The current state of the vehicle.
        count (int): The number of start/finish line crossings passed.
        pastPos (np.array): The previous position of the vehicle.
        origin (np.array): Midpoint between circle centres on the start/finish line.
        threshold (float): Distance threshold (m) for boundary cone classification.
        radiusMean (float): Driving path centerline radius (9.125 m).
        innerRadius (float): Effective inner cone circle radius (7.625 m - coneRadiusOffset).
        outerRadius (float): Effective outer cone circle radius (10.625 m + coneRadiusOffset).
    """

    # =========================================================================
    # [STARTUP - Runs Once]
    # =========================================================================

    def __init__(self, cone_radius_offset: float = 0.0) -> None:
        self.state = Odometry()
        self.count = 0
        self.pastPos = np.zeros(2)
        self.threshold = 0.2

        # FSUK 2027 D4.1 dimensions
        self.centersDistance = CIRCLE_CENTERS_DISTANCE
        self.halfCentersDistance = CIRCLE_CENTERS_DISTANCE / 2.0  # 9.125 m
        self.trackWidth = TRACK_WIDTH                              # 3.00 m
        self.halfTrackWidth = TRACK_WIDTH / 2.0                    # 1.50 m
        # D4.1.3 & D4.1.4: cones sit inside the 15.25 m inner line and outside the 21.25 m outer line.
        # Use 0.0 m when cone coordinates lie directly on the lines (e.g. CARLA), or ~0.14 m for physical cone half-base.
        self.coneRadiusOffset = float(cone_radius_offset)
        self.innerRadius = (INNER_CIRCLE_DIAMETER / 2.0) - self.coneRadiusOffset  # 7.625 m - offset
        self.outerRadius = (OUTER_CIRCLE_DIAMETER / 2.0) + self.coneRadiusOffset  # 10.625 m + offset
        self.radiusMean = (INNER_CIRCLE_DIAMETER + OUTER_CIRCLE_DIAMETER) / 4.0   # 9.125 m

        self.trackYaw = 0.0
        self.origin = np.array([DEFAULT_ORIGIN_X, 0.0], dtype=float)
        self.rightCenter = np.array([DEFAULT_ORIGIN_X, -self.halfCentersDistance], dtype=float)
        self.right_center_history = deque(maxlen=20)
        self.leftCenter = np.array([DEFAULT_ORIGIN_X, self.halfCentersDistance], dtype=float)
        self.left_center_history = deque(maxlen=20)
        self.bigOrangeCones = np.empty((0, 3))
        self.pointDensity = 30
        self.waypointSpacing = 0.25
        self.i = 0
        self.half_circle_reached = False
        self.prev_s: Optional[float] = None
        self.prev_d: Optional[float] = None
        self._rng = np.random.default_rng(0)

    # =========================================================================
    # [RIGID FIGURE-8 TRACK FRAME HELPERS]
    # =========================================================================

    def _track_axes(self) -> Tuple[np.ndarray, np.ndarray]:
        """Return unit longitudinal tangent t_vec and unit left normal n_vec of the track."""
        c = math.cos(self.trackYaw)
        s = math.sin(self.trackYaw)
        return np.array([c, s], dtype=float), np.array([-s, c], dtype=float)

    def _to_track(self, xy: np.ndarray) -> np.ndarray:
        """Transform 1D [x, y] or 2D (N, 2) point(s) into track-aligned coordinates [s, d] around self.origin."""
        t_vec, n_vec = self._track_axes()
        pts = np.asarray(xy, dtype=float)
        if pts.ndim == 1:
            rel = pts[:2] - self.origin
            return np.array([float(rel @ t_vec), float(rel @ n_vec)], dtype=float)
        rel = pts[:, :2] - self.origin
        return np.column_stack((rel @ t_vec, rel @ n_vec))

    def _from_track(self, sd: np.ndarray) -> np.ndarray:
        """Transform (N, 2) track-aligned coordinates [s, d] back to planner/SLAM [x, y]."""
        t_vec, n_vec = self._track_axes()
        pts = np.asarray(sd, dtype=float)
        return self.origin + np.outer(pts[:, 0], t_vec) + np.outer(pts[:, 1], n_vec)

    def _sync_centers_from_origin(self) -> None:
        """Enforce rigid FSUK D4.1 figure-8 symmetry so right/left circles meet C1-smoothly at self.origin."""
        _, n_vec = self._track_axes()
        self.rightCenter = self.origin - self.halfCentersDistance * n_vec
        self.leftCenter = self.origin + self.halfCentersDistance * n_vec

    # =========================================================================
    # [EVERY SENSOR FRAME - Entry Point & Cone Pre-processing]
    # =========================================================================

    def getPath(self, state: Odometry, cones: np.ndarray) -> np.ndarray:
        """
        Generates a path based on the given cones and current state.

        Args:
            state (Odometry): Current state.
            cones (np.ndarray): Array of cones of shape (N, 3) [x, y, class_id].

        Returns:
            np.ndarray: Generated path as an (M, 2) NumPy array.
        """
        # Store the previous position if the current state is not None
        if self.state is not None:
            self.pastPos = np.array(
                [self.state.pose.pose.position.x, self.state.pose.pose.position.y],
                dtype=float,
            )
        self.state = state
        orientationQ = state.pose.pose.orientation
        orientationList = [orientationQ.x, orientationQ.y, orientationQ.z, orientationQ.w]
        (_, _, yaw) = euler_from_quaternion(orientationList)
        self.carDirection = yaw

        # Classify cones based on their position and color in track-aligned coordinates
        (
            rightBlueCones,
            leftBlueCones,
            rightYellowCones,
            leftYellowCones,
            orangeCones,
            self.bigOrangeCones,
            unknownCones,
        ) = self.conesClassification(cones)

        all_orange = np.concatenate((orangeCones, self.bigOrangeCones), axis=0)
        if (
            self.count == 0
            and len(self.right_center_history) == 0
            and len(self.left_center_history) == 0
            and len(all_orange) >= 4
        ):
            self._update_entry_corridor_alignment(all_orange)

        # Filter out orange cones outside the entry/exit corridor
        orangeCones = self.orangeFilter(all_orange)

        # Classify unknown-color cones (e.g., LiDAR-only detections in real life) against circle radii
        if len(unknownCones) > 0:
            rightBlueCones, rightYellowCones, leftBlueCones, leftYellowCones = self.classifyPoints(
                rightBlueCones, rightYellowCones, leftBlueCones, leftYellowCones, unknownCones
            )

        # Generate the path
        path = self.path(leftBlueCones, leftYellowCones, rightYellowCones, rightBlueCones, orangeCones)

        return path

    def conesClassification(
        self, cones: np.ndarray
    ) -> Tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
        """
        Classifies cones by color and track-frame lateral side (d < 0 = right circle, d >= 0 = left circle).
        """
        if cones is None or len(cones) == 0:
            empty = np.empty((0, 3), dtype=float)
            return (
                empty.copy(),
                empty.copy(),
                empty.copy(),
                empty.copy(),
                empty.copy(),
                empty.copy(),
                empty.copy(),
            )

        cones = np.asarray(cones, dtype=float)
        if cones.ndim == 1:
            cones = cones.reshape(-1, 3) if cones.size > 0 else np.empty((0, 3), dtype=float)

        _, n_vec = self._track_axes()
        lateral_d = (cones[:, :2] - self.origin) @ n_vec

        is_blue = cones[:, 2] == 0
        is_yellow = cones[:, 2] == 1
        is_right = lateral_d < 0.0
        is_left = ~is_right

        rightBlueCones = cones[is_blue & is_right]
        leftBlueCones = cones[is_blue & is_left]
        rightYellowCones = cones[is_yellow & is_right]
        leftYellowCones = cones[is_yellow & is_left]
        orangeCones = cones[cones[:, 2] == 2]
        bigOrange = cones[cones[:, 2] == 3]
        unknownCones = cones[cones[:, 2] == 4]

        car_x = self.state.pose.pose.position.x
        car_y = self.state.pose.pose.position.y

        def _sort_by_dist(arr: np.ndarray) -> np.ndarray:
            if len(arr) <= 1:
                return arr
            d2 = (arr[:, 0] - car_x) ** 2 + (arr[:, 1] - car_y) ** 2
            return arr[np.argsort(d2)]

        return (
            _sort_by_dist(rightBlueCones),
            _sort_by_dist(leftBlueCones),
            _sort_by_dist(rightYellowCones),
            _sort_by_dist(leftYellowCones),
            _sort_by_dist(orangeCones),
            _sort_by_dist(bigOrange),
            _sort_by_dist(unknownCones),
        )

    def orangeFilter(self, orangeCones: np.ndarray) -> np.ndarray:
        """
        Filters out orange cones lying outside the entry/exit corridor width along the track normal.
        """
        if len(orangeCones) == 0:
            return orangeCones

        _, n_vec = self._track_axes()
        lateral_d = (orangeCones[:, :2] - self.origin) @ n_vec
        gate_half_width = self.halfTrackWidth + self.coneRadiusOffset + 0.75
        return orangeCones[np.abs(lateral_d) <= gate_half_width]

    def _update_entry_corridor_alignment(self, orangeCones: np.ndarray) -> None:
        """
        Refines initial trackYaw and lateral origin alignment from >= 2 well-separated entry-gate pairs
        when the vehicle starts shifted or angled inside the physical entry corridor before circles are seen.
        """
        midpoints = self.findOrangeNodes(orangeCones)
        if len(midpoints) < 2:
            return

        mid_sd = self._to_track(midpoints[:, :2])
        # Use only entry-side gate pairs ahead of or near start (before circle exit corridor)
        entry_mask = mid_sd[:, 0] <= 2.0
        if int(np.sum(entry_mask)) < 2:
            return

        pts_xy = midpoints[entry_mask, :2]
        pts_sd = mid_sd[entry_mask]
        order = np.argsort(pts_sd[:, 0])
        pts_xy = pts_xy[order]
        pts_sd = pts_sd[order]

        # Require at least 3.5 m longitudinal baseline across paired gates to avoid short-baseline noise
        span_s = float(pts_sd[-1, 0] - pts_sd[0, 0])
        if span_s < 3.5:
            return

        # Fit line d = slope * s + intercept in current track frame
        s_vals = pts_sd[:, 0]
        d_vals = pts_sd[:, 1]
        s_mean = float(np.mean(s_vals))
        d_mean = float(np.mean(d_vals))
        denom = float(np.sum((s_vals - s_mean) ** 2))
        if denom < 1e-6:
            return

        slope = float(np.sum((s_vals - s_mean) * (d_vals - d_mean)) / denom)
        d_at_origin = d_mean + slope * (0.0 - s_mean)
        delta_yaw = math.atan(slope)
        candidate_yaw = self.trackYaw + delta_yaw

        if abs(candidate_yaw) <= math.radians(25.0) and abs(d_at_origin) <= 3.5:
            _, n_vec = self._track_axes()
            self.origin = self.origin + 0.5 * d_at_origin * n_vec
            self.trackYaw = self.trackYaw + 0.5 * delta_yaw
            self._sync_centers_from_origin()

    # =========================================================================
    # [MAIN STATE MACHINE & COORDINATOR]
    # =========================================================================

    def path(
        self,
        leftBlueCones: np.ndarray,
        leftYellowCones: np.ndarray,
        rightYellowCones: np.ndarray,
        rightBlueCones: np.ndarray,
        orangeCones: np.ndarray
    ) -> np.ndarray:
        """
        Generates a path using a Half-Circle Trigger State Machine across the FSUK D4.1 mission.
        """
        pos = np.array(
            [self.state.pose.pose.position.x, self.state.pose.pose.position.y],
            dtype=float,
        )

        # Update circle centers and coupled figure-8 pose before state transitions
        self.getCirclesCenters(leftBlueCones, leftYellowCones, rightYellowCones, rightBlueCones)
        self.getOrigin()
        self.counter(pos)
        self._update_half_circle_flag(pos)

        spacing = self.waypointSpacing
        t_vec, _ = self._track_axes()
        exit_target = self.origin + 20.0 * t_vec

        if self.count == 0:
            # Entry Straight (clamped at self.origin) + first half of Right Circle Lap 1 (+pi/2 -> -pi/2)
            entry = self.linePath(orangeCones, pos)
            right_half = self.rightCirclePath(half_only=True, step_size=spacing)
            path = self.connect_paths(entry, right_half, pos, max_gap=spacing)

        elif self.count == 1:
            # Right Circle Lap 1 -> cap circular sweep to <= 270° so path[-1] never wraps 360° onto the car
            if self.half_circle_reached:
                rem = self.rightCirclePath(pos, step_size=spacing)
                rem_len = float(np.sum(np.linalg.norm(np.diff(rem, axis=0), axis=1))) if len(rem) >= 2 else 0.0
                rem_angle = rem_len / self.radiusMean
                preview_angle = min(math.pi, max(0.35, 1.5 * math.pi - rem_angle))
                next_arc = self.rightCirclePath(max_angle=preview_angle, step_size=spacing)
                path = self.connect_paths(rem, next_arc, pos, max_gap=spacing)
            else:
                path = self.rightCirclePath(pos, max_angle=1.5 * math.pi, step_size=spacing)

        elif self.count == 2:
            # Right Circle Lap 2 -> transition to Left Circle Lap 1 only after bottom 180° apex
            if self.half_circle_reached:
                rem = self.rightCirclePath(pos, step_size=spacing)
                next_half = self.leftCirclePath(half_only=True, step_size=spacing)
                path = self.connect_paths(rem, next_half, pos, max_gap=spacing)
            else:
                path = self.rightCirclePath(pos, max_angle=1.5 * math.pi, step_size=spacing)

        elif self.count == 3:
            # Left Circle Lap 1 -> cap circular sweep to <= 270° so path[-1] never wraps 360° onto the car
            if self.half_circle_reached:
                rem = self.leftCirclePath(pos, step_size=spacing)
                rem_len = float(np.sum(np.linalg.norm(np.diff(rem, axis=0), axis=1))) if len(rem) >= 2 else 0.0
                rem_angle = rem_len / self.radiusMean
                preview_angle = min(math.pi, max(0.35, 1.5 * math.pi - rem_angle))
                next_arc = self.leftCirclePath(max_angle=preview_angle, step_size=spacing)
                path = self.connect_paths(rem, next_arc, pos, max_gap=spacing)
            else:
                path = self.leftCirclePath(pos, max_angle=1.5 * math.pi, step_size=spacing)

        elif self.count == 4:
            # Left Circle Lap 2 -> append Exit Straight from self.origin along trackYaw only after top 180° apex
            if self.half_circle_reached:
                rem = self.leftCirclePath(pos, step_size=spacing)
                exit_straight = self.createPathToTarget(self.origin, exit_target, stepSize=spacing)
                path = self.connect_paths(rem, exit_straight, pos, max_gap=spacing)
            else:
                path = self.leftCirclePath(pos, max_angle=1.5 * math.pi, step_size=spacing)

        else:
            # count >= 5: Exit Straight from current pos to origin + 20.0 m * t_vec (clamped once past target)
            pos_sd = self._to_track(pos)
            if pos_sd[0] >= 20.0:
                path = exit_target.reshape(1, 2)
            else:
                path = self.createPathToTarget(pos, exit_target, stepSize=spacing)

        return path

    # =========================================================================
    # [TRACK GEOMETRY & STATE ESTIMATION HELPERS]
    # =========================================================================

    def findOrangeNodes(self, orangeConesMap: np.ndarray) -> np.ndarray:
        """
        Finds gate centerline midpoints by pairing opposite-side orange gate cones (~3.0 m across track).
        Works independently of self.origin[1] even when the vehicle starts shifted or angled.
        """
        orangeNodes = np.zeros((0, 3), dtype=float)
        if orangeConesMap is None or len(orangeConesMap) < 2:
            return orangeNodes

        t_vec, n_vec = self._track_axes()
        min_gate_w = max(1.8, self.trackWidth - 1.0)
        max_gate_w = self.trackWidth + 2.0 * self.coneRadiusOffset + 1.4

        for idx1, cone1 in enumerate(orangeConesMap):
            lowestDist = float("inf")
            nearestCone = None
            p1 = cone1[:2]

            for idx2, cone2 in enumerate(orangeConesMap):
                if idx1 == idx2:
                    continue
                diff = cone2[:2] - p1
                ds = abs(float(diff @ t_vec))
                dd = float(diff @ n_vec)
                # Opposite gate cones sit at roughly the same longitudinal station and ~3.0 m apart laterally
                if ds <= 1.25 and min_gate_w <= abs(dd) <= max_gate_w:
                    dist = math.hypot(diff[0], diff[1])
                    if dist < lowestDist:
                        lowestDist = dist
                        nearestCone = cone2

            if nearestCone is not None:
                avgX = round(float(cone1[0] + nearestCone[0]) / 2.0, 3)
                avgY = round(float(cone1[1] + nearestCone[1]) / 2.0, 3)
                newNode = np.array([[avgX, avgY, float(cone1[2])]], dtype=float)

                if len(orangeNodes) == 0 or not np.any(
                    np.linalg.norm(orangeNodes[:, :2] - newNode[:, :2], axis=1) < 0.25
                ):
                    orangeNodes = np.concatenate((orangeNodes, newNode), axis=0)

        return orangeNodes

    def getOrigin(self) -> None:
        """
        Fuses right and left circle histories into a single rigid figure-8 pose (self.origin, self.trackYaw)
        and synchronizes self.rightCenter and self.leftCenter so all transitions at self.origin are C1-smooth.
        """
        w_r = len(self.right_center_history)
        w_l = len(self.left_center_history)
        c_r = self.get_smoothed_center(self.right_center_history)
        c_l = self.get_smoothed_center(self.left_center_history)

        if w_r > 0 and w_l > 0 and c_r is not None and c_l is not None:
            dc = c_l - c_r
            dist_c = float(np.linalg.norm(dc))
            if 15.0 <= dist_c <= 21.5:
                meas_yaw = math.atan2(dc[1], dc[0]) - 0.5 * math.pi
                meas_yaw = math.atan2(math.sin(meas_yaw), math.cos(meas_yaw))
                if abs(meas_yaw) <= math.radians(25.0):
                    alpha_yaw = min(w_r, w_l) / float(w_r + w_l)
                    yaw_err = math.atan2(
                        math.sin(meas_yaw - self.trackYaw),
                        math.cos(meas_yaw - self.trackYaw),
                    )
                    self.trackYaw = math.atan2(
                        math.sin(self.trackYaw + alpha_yaw * yaw_err),
                        math.cos(self.trackYaw + alpha_yaw * yaw_err),
                    )

            _, n_vec = self._track_axes()
            o_r = c_r + self.halfCentersDistance * n_vec
            o_l = c_l - self.halfCentersDistance * n_vec
            # History-weighted fusion prevents discontinuous jump when the second circle gets its 1st sample
            self.origin = (w_r * o_r + w_l * o_l) / float(w_r + w_l)

        elif w_r > 0 and c_r is not None:
            _, n_vec = self._track_axes()
            self.origin = c_r + self.halfCentersDistance * n_vec

        elif w_l > 0 and c_l is not None:
            _, n_vec = self._track_axes()
            self.origin = c_l - self.halfCentersDistance * n_vec

        elif len(self.bigOrangeCones) == 4:
            pts = self.bigOrangeCones[:, :2]
            t_vec, n_vec = self._track_axes()
            s_vals = pts @ t_vec
            d_vals = pts @ n_vec
            width_d = float(np.max(d_vals) - np.min(d_vals))
            span_s = float(np.max(s_vals) - np.min(s_vals))
            if 2.0 <= width_d <= 4.8 and 0.2 <= span_s <= 4.0:
                gate_mid = np.mean(pts, axis=0)
                if float(np.linalg.norm(gate_mid - self.origin)) < 5.0:
                    self.origin = 0.8 * self.origin + 0.2 * gate_mid

        self._sync_centers_from_origin()

    def counter(self, pos: np.ndarray) -> None:
        """
        Counts start/finish crossings in track-aligned coordinates (s, d), using stored previous
        longitudinal offset prev_s (immune to mid-run origin updates), segment-interpolated lateral
        offset d_cross (immune to low-FPS frame skips), and half_circle_reached jitter locking.
        """
        if np.array_equal(self.origin, np.array([0.0, 0.0])):
            return None

        s, d = self._to_track(pos)
        if self.prev_s is None or self.prev_d is None:
            prev_s, prev_d = self._to_track(self.pastPos)
        else:
            prev_s, prev_d = self.prev_s, self.prev_d

        # D4.1.5 & D4.1.6: Start/finish crossing spans the 3.00 m wide lane (±1.50 m) + 0.50 m margin
        y_tolerance = self.halfTrackWidth + 0.5  # 2.0 meters

        crossed_line = False
        if s > 0.0 and prev_s <= 0.0:
            denom = s - prev_s
            alpha = (-prev_s / denom) if denom > 1e-9 else 1.0
            d_cross = (1.0 - alpha) * prev_d + alpha * d
            crossed_line = abs(d_cross) < y_tolerance

        # Fail-safe sector backup if a low-FPS jump or boundary glitch missed the exact s = 0 instant
        sector_passed = (s > 1.5) and (abs(d) < y_tolerance)

        if self.count == 0:
            if crossed_line or sector_passed:
                self.count += 1
                self.half_circle_reached = False
        elif self.count in (1, 2, 3, 4):
            if self.half_circle_reached and (crossed_line or sector_passed):
                self.count += 1
                self.half_circle_reached = False

        self.prev_s = float(s)
        self.prev_d = float(d)
        return None

    def _update_half_circle_flag(self, pos: np.ndarray) -> None:
        """
        Latches self.half_circle_reached = True once the vehicle passes the 180° apex of the
        active circle in track-aligned coordinates, with a 0.35 rad (~3.2 m) wrap guard.
        """
        s, d = self._to_track(pos)
        if self.count in (1, 2):
            # Right circles: center in track frame is (0, -radiusMean)
            theta = math.atan2(d + self.radiusMean, s)
            theta_cw = theta - 2.0 * math.pi if theta > math.pi / 2.0 else theta
            if (-1.5 * math.pi + 0.35) < theta_cw <= (-0.5 * math.pi):
                self.half_circle_reached = True
        elif self.count in (3, 4):
            # Left circles: center in track frame is (0, +radiusMean)
            theta = math.atan2(d - self.radiusMean, s)
            theta_ccw = theta + 2.0 * math.pi if theta < -math.pi / 2.0 else theta
            if (0.5 * math.pi) <= theta_ccw < (1.5 * math.pi - 0.35):
                self.half_circle_reached = True

    def getCirclesCenters(
        self,
        leftBlueCones: np.ndarray,
        leftYellowCones: np.ndarray,
        rightYellowCones: np.ndarray,
        rightBlueCones: np.ndarray
    ) -> None:
        new_right_center = None
        right_inliers = 0
        new_left_center = None
        left_inliers = 0

        # Right circle (D4.1.2: inner yellow R=7.625 m, outer blue R=10.625 m)
        if len(rightYellowCones) >= 2 and len(rightBlueCones) >= 2:
            new_right_center, right_inliers = self._fit_dual_boundary_circle(
                rightYellowCones, rightBlueCones, self.rightCenter, len(self.right_center_history)
            )
        elif len(rightYellowCones) >= 2:
            new_right_center, right_inliers = self._fit_circle_ransac(
                points=rightYellowCones,
                radius=self.innerRadius,
                estimated_center=self.rightCenter,
                iterations=max(10, len(rightYellowCones)),
            )
        elif len(rightBlueCones) >= 2:
            new_right_center, right_inliers = self._fit_circle_ransac(
                points=rightBlueCones,
                radius=self.outerRadius,
                estimated_center=self.rightCenter,
                iterations=max(10, len(rightBlueCones)),
            )

        # Left circle (D4.1.2: inner blue R=7.625 m, outer yellow R=10.625 m)
        if len(leftBlueCones) >= 2 and len(leftYellowCones) >= 2:
            new_left_center, left_inliers = self._fit_dual_boundary_circle(
                leftBlueCones, leftYellowCones, self.leftCenter, len(self.left_center_history)
            )
        elif len(leftBlueCones) >= 2:
            new_left_center, left_inliers = self._fit_circle_ransac(
                points=leftBlueCones,
                radius=self.innerRadius,
                estimated_center=self.leftCenter,
                iterations=max(10, len(leftBlueCones)),
            )
        elif len(leftYellowCones) >= 2:
            new_left_center, left_inliers = self._fit_circle_ransac(
                points=leftYellowCones,
                radius=self.outerRadius,
                estimated_center=self.leftCenter,
                iterations=max(10, len(leftYellowCones)),
            )

        # Real-world acquisition gate: allow up to 4.5 m initial lock when >= 4 cones strongly agree
        # before history locks; enforce tight < 1.5 m gate on sparse 2-3 cone views and post-lock frames
        right_gate = 4.5 if (right_inliers >= 4 and len(self.right_center_history) < 5) else 1.5
        if new_right_center is not None and np.linalg.norm(new_right_center - self.rightCenter) < right_gate:
            self.right_center_history.append(new_right_center)

        left_gate = 4.5 if (left_inliers >= 4 and len(self.left_center_history) < 5) else 1.5
        if new_left_center is not None and np.linalg.norm(new_left_center - self.leftCenter) < left_gate:
            self.left_center_history.append(new_left_center)

    def _fit_dual_boundary_circle(
        self,
        innerBoundaryCones: np.ndarray,
        outerBoundaryCones: np.ndarray,
        estimatedCenter: np.ndarray,
        history_len: int,
    ) -> Tuple[Optional[np.ndarray], int]:
        c1, in1 = self._fit_circle_ransac(
            points=innerBoundaryCones,
            radius=self.innerRadius,
            estimated_center=estimatedCenter,
            iterations=max(10, len(innerBoundaryCones)),
        )
        c2, in2 = self._fit_circle_ransac(
            points=outerBoundaryCones,
            radius=self.outerRadius,
            estimated_center=estimatedCenter,
            iterations=max(10, len(outerBoundaryCones)),
        )

        gate1 = 4.5 if (in1 >= 4 and history_len < 5) else 1.5
        gate2 = 4.5 if (in2 >= 4 and history_len < 5) else 1.5

        if c1 is not None and np.linalg.norm(c1 - estimatedCenter) >= gate1:
            c1, in1 = None, 0
        if c2 is not None and np.linalg.norm(c2 - estimatedCenter) >= gate2:
            c2, in2 = None, 0

        if c1 is not None and c2 is not None:
            return (in1 * c1 + in2 * c2) / float(max(1, in1 + in2)), in1 + in2
        if c2 is not None:
            return c2, in2
        if c1 is not None:
            return c1, in1
        return None, 0

    def meanCircles(
        self,
        innerBoundaryCones: np.ndarray,
        outerBoundaryCones: np.ndarray,
        estimatedCenter: np.ndarray,
    ) -> Optional[np.ndarray]:
        """
        Estimates the circle center by fitting RANSAC circles to inner and outer boundary cones.
        """
        center, _ = self._fit_dual_boundary_circle(
            innerBoundaryCones, outerBoundaryCones, estimatedCenter, history_len=10
        )
        return center

    def _fit_circle_ransac(
        self,
        points: np.ndarray,
        radius: float,
        estimated_center: np.ndarray,
        threshold: float = 0.35,
        iterations: int = 12,
    ) -> Tuple[Optional[np.ndarray], int]:
        n = len(points)
        if n < 2:
            return None, 0

        pts_xy = points[:, :2]
        # Vectorized pair evaluation (exhaustive for n <= 8 -> <= 28 pairs; fast integer sampling for n > 8)
        if n <= 8:
            idx_a, idx_b = np.triu_indices(n, k=1)
        else:
            n_iters = max(12, min(int(iterations), 24))
            idx_a = self._rng.integers(0, n, size=n_iters)
            idx_b = (idx_a + self._rng.integers(1, n, size=n_iters)) % n

        p1 = pts_xy[idx_a]
        p2 = pts_xy[idx_b]
        diff = p2 - p1
        d = np.hypot(diff[:, 0], diff[:, 1])
        valid = (d >= 0.8) & (d <= 2.0 * radius)
        if not np.any(valid):
            return None, 0

        p1 = p1[valid]
        p2 = p2[valid]
        diff = diff[valid]
        d = d[valid]

        mid = 0.5 * (p1 + p2)
        h = np.sqrt(np.maximum(0.0, radius * radius - 0.25 * d * d))[:, np.newaxis]
        perp = np.column_stack((-diff[:, 1], diff[:, 0])) / d[:, np.newaxis]
        c1 = mid + h * perp
        c2 = mid - h * perp

        est = estimated_center[:2]
        d1 = np.sum((c1 - est) ** 2, axis=1)
        d2 = np.sum((c2 - est) ** 2, axis=1)
        centers = np.where((d1 < d2)[:, np.newaxis], c1, c2)

        deltas = pts_xy[np.newaxis, :, :] - centers[:, np.newaxis, :]
        radial_err = np.abs(np.hypot(deltas[:, :, 0], deltas[:, :, 1]) - radius)
        inlier_mask = radial_err <= threshold
        inliers = np.sum(inlier_mask, axis=1)
        max_inliers = int(np.max(inliers))
        if max_inliers == 0:
            return None, 0

        masked_err = np.where(inlier_mask, radial_err, 0.0)
        mean_res = np.sum(masked_err, axis=1) / np.maximum(1, inliers)
        best_idx = int(np.argmax(inliers.astype(float) - 1e-3 * mean_res))
        return centers[best_idx], int(inliers[best_idx])

    def ransac_circle_with_estimate(
        self,
        points: np.ndarray,
        radius: float,
        estimated_center: np.ndarray,
        threshold: float = 0.5,
        iterations: int = 10,
    ) -> Optional[np.ndarray]:
        center, _ = self._fit_circle_ransac(
            points=points,
            radius=radius,
            estimated_center=estimated_center,
            threshold=threshold,
            iterations=iterations,
        )
        return center

    def find_circle_center_from_estimate(self, p1, p2, radius, estimated_center):
        """Return the candidate circle center closer to estimated_center, rejecting degenerate micro-chords."""
        p1 = p1[:2]
        p2 = p2[:2]
        estimated_center = estimated_center[:2]

        mid = (p1 + p2) / 2.0
        d = float(np.linalg.norm(p1 - p2))

        # Reject identical/micro-chord cone pairs (<0.8 m) whose normal direction amplifies noise >10x
        if d < 0.8 or d > 2.0 * radius:
            return None

        h = math.sqrt(max(0.0, radius**2 - (d / 2.0) ** 2))
        perp = np.array([-(p2 - p1)[1], (p2 - p1)[0]], dtype=float) / d

        center1 = mid + h * perp
        center2 = mid - h * perp

        dist1 = float(np.linalg.norm(center1 - estimated_center))
        dist2 = float(np.linalg.norm(center2 - estimated_center))
        return center1 if dist1 < dist2 else center2

    def get_smoothed_center(self, center_history: deque) -> Optional[np.ndarray]:
        """
        Calculates the smoothed center point by averaging a history of center coordinates.
        """
        if len(center_history) == 0:
            return None

        points = np.array(center_history, dtype=float)
        return np.mean(points, axis=0)

    # =========================================================================
    # [BRANCHES BY self.count - PATH GENERATION & GEOMETRIC HELPERS]
    # =========================================================================

    def linePath(self, orangeNodes: np.ndarray, pos: np.ndarray) -> np.ndarray:
        """
        Generates the entry straight path starting strictly at pos and terminating strictly at self.origin,
        filtering forward orange gate cones along the track's longitudinal axis s.
        """
        pos_xy = np.asarray(pos, dtype=float)[:2]
        origin_xy = np.asarray(self.origin, dtype=float)[:2]
        spacing = self.waypointSpacing
        pos_sd = self._to_track(pos_xy)

        # Clamp cleanly if vehicle is already at or slightly past self.origin along the track axis
        if pos_sd[0] >= 0.0:
            return origin_xy.copy().reshape(1, 2)

        if orangeNodes is None or len(orangeNodes) < 2:
            return self.createPathToTarget(pos_xy, origin_xy, stepSize=spacing)

        cones_sd = self._to_track(orangeNodes[:, :2])
        forward = orangeNodes[(cones_sd[:, 0] >= pos_sd[0]) & (cones_sd[:, 0] <= 0.0)]
        if len(forward) < 2:
            return self.createPathToTarget(pos_xy, origin_xy, stepSize=spacing)

        midpoints = self.findOrangeNodes(forward)
        if len(midpoints) == 0:
            fwd_sd = self._to_track(forward[:, :2])
            near_center = forward[np.abs(fwd_sd[:, 1]) <= 0.6]
            midpoints = near_center if len(near_center) >= 1 else np.empty((0, 3), dtype=float)

        if len(midpoints) == 0:
            return self.createPathToTarget(pos_xy, origin_xy, stepSize=spacing)

        mid_sd = self._to_track(midpoints[:, :2])
        order = np.argsort(mid_sd[:, 0])
        midpoints = midpoints[order]
        mid_sd = mid_sd[order]

        valid_mids = [
            mp[:2]
            for mp, sd in zip(midpoints, mid_sd)
            if (pos_sd[0] + spacing) < sd[0] < (-spacing) and abs(sd[1]) <= 0.75
        ]

        if not valid_mids:
            return self.createPathToTarget(pos_xy, origin_xy, stepSize=spacing)

        anchors = [pos_xy, *valid_mids, origin_xy]
        path = self.createPathToTarget(anchors[0], anchors[1], stepSize=spacing)
        for idx in range(1, len(anchors) - 1):
            seg = self.createPathToTarget(anchors[idx], anchors[idx + 1], stepSize=spacing)
            path = self.connect_paths(path, seg, pos_xy, max_gap=spacing)

        path[-1] = origin_xy
        return path

    def createStraightPath(
        self,
        startPoint: np.ndarray,
        direction: float,
        numPoints: int,
        stepSize: float = 0.25,
    ) -> np.ndarray:
        """
        Creates points along a straight ray from startPoint with uniform stepSize spacing.
        """
        start = np.asarray(startPoint, dtype=float)[:2]
        n_pts = max(1, int(numPoints))
        deltaX = math.cos(direction)
        deltaY = math.sin(direction)
        steps = np.arange(n_pts, dtype=float) * float(stepSize)
        return start + np.column_stack((steps * deltaX, steps * deltaY))

    def createPathToTarget(
        self,
        startPoint: np.ndarray,
        target: np.ndarray,
        stepSize: float = 0.25,
    ) -> np.ndarray:
        """
        Creates a uniformly spaced straight path from startPoint[:2] to target[:2].
        """
        start = np.asarray(startPoint, dtype=float)[:2]
        end = np.asarray(target, dtype=float)[:2]
        distance = float(np.linalg.norm(end - start))

        if distance < 1e-6:
            return end.copy().reshape(1, 2)

        step = max(float(stepSize), 1e-3)
        numPoints = max(2, int(math.ceil(distance / step)) + 1)
        return np.linspace(start, end, numPoints)

    def rightCirclePath(
        self,
        pos: Optional[np.ndarray] = None,
        half_only: bool = False,
        max_angle: Optional[float] = None,
        step_size: float = 0.25,
    ) -> np.ndarray:
        """
        Generates a clockwise circular arc around self.rightCenter in track-aligned coordinates,
        guaranteeing exact C1-tangent continuity at self.origin for any track offset or heading.
        """
        if pos is None or np.array_equal(np.asarray(pos)[:2], np.array([0.0, 0.0])):
            start = math.pi / 2.0
        else:
            s, d = self._to_track(pos)
            start = math.atan2(d + self.radiusMean, s)
            if self.half_circle_reached:
                if start > 0.0:
                    start -= 2.0 * math.pi
                start = max(start, -1.5 * math.pi)
            else:
                if start > (0.5 * math.pi + 0.35):
                    start = 0.5 * math.pi

        end = -0.5 * math.pi if half_only else -1.5 * math.pi
        if max_angle is not None:
            end = max(end, start - abs(float(max_angle)))

        arc_angle = max(0.0, start - end)
        if arc_angle < 1e-6:
            end_sd = np.array(
                [[
                    self.radiusMean * math.cos(end),
                    -self.radiusMean + self.radiusMean * math.sin(end),
                ]],
                dtype=float,
            )
            return self._from_track(end_sd)

        ds = max(float(step_size), 1e-3)
        arc_length = self.radiusMean * arc_angle
        num_points = max(2, int(math.ceil(arc_length / ds)) + 1)
        seta = np.linspace(start, end, num_points)

        s_arc = self.radiusMean * np.cos(seta)
        d_arc = -self.radiusMean + self.radiusMean * np.sin(seta)
        return self._from_track(np.column_stack((s_arc, d_arc)))

    def leftCirclePath(
        self,
        pos: Optional[np.ndarray] = None,
        half_only: bool = False,
        max_angle: Optional[float] = None,
        step_size: float = 0.25,
    ) -> np.ndarray:
        """
        Generates a counter-clockwise circular arc around self.leftCenter in track-aligned coordinates,
        guaranteeing exact C1-tangent continuity at self.origin for any track offset or heading.
        """
        if pos is None or np.array_equal(np.asarray(pos)[:2], np.array([0.0, 0.0])):
            start = -math.pi / 2.0
        else:
            s, d = self._to_track(pos)
            start = math.atan2(d - self.radiusMean, s)
            if self.half_circle_reached:
                if start < 0.0:
                    start += 2.0 * math.pi
                start = min(start, 1.5 * math.pi)
            else:
                if start < (-0.5 * math.pi - 0.35):
                    start = -0.5 * math.pi

        end = 0.5 * math.pi if half_only else 1.5 * math.pi
        if max_angle is not None:
            end = min(end, start + abs(float(max_angle)))

        arc_angle = max(0.0, end - start)
        if arc_angle < 1e-6:
            end_sd = np.array(
                [[
                    self.radiusMean * math.cos(end),
                    self.radiusMean + self.radiusMean * math.sin(end),
                ]],
                dtype=float,
            )
            return self._from_track(end_sd)

        ds = max(float(step_size), 1e-3)
        arc_length = self.radiusMean * arc_angle
        num_points = max(2, int(math.ceil(arc_length / ds)) + 1)
        seta = np.linspace(start, end, num_points)

        s_arc = self.radiusMean * np.cos(seta)
        d_arc = self.radiusMean + self.radiusMean * np.sin(seta)
        return self._from_track(np.column_stack((s_arc, d_arc)))

    def dist(self, seta1: float, seta2: float) -> float:
        """
        Calculates the angular distance between two angles.
        """
        return abs(seta1 - seta2)

    def connect_paths(
        self,
        path1: np.ndarray,
        path2: np.ndarray,
        car_pos: Optional[np.ndarray] = None,
        max_gap: float = 0.25,
    ) -> np.ndarray:
        """
        Concatenates two path segments smoothly:
          - Removes duplicate junction points when path1[-1] and path2[0] coincide.
          - Linearly interpolates intermediate points whenever junction gap > max_gap.
        """
        if len(path2) == 0:
            return path1.copy()
        if len(path1) == 0:
            if car_pos is None:
                return path2.copy()
            path1 = np.asarray(car_pos, dtype=float)[:2].reshape(1, 2)

        last_point = path1[-1]
        first_point = path2[0]
        distance = float(np.linalg.norm(last_point - first_point))

        if distance < 1e-2:
            # Preserve path2[0] (exact junction anchor such as self.origin) without duplicate points
            return np.concatenate((path1[:-1], path2), axis=0)

        if distance > max_gap:
            num_points = int(np.ceil(distance / max_gap)) - 1
            t = np.linspace(0.0, 1.0, num_points + 2)[1:-1, np.newaxis]
            interpolated_points = last_point * (1.0 - t) + first_point * t
            return np.concatenate((path1, interpolated_points, path2), axis=0)

        return np.concatenate((path1, path2), axis=0)

    # =========================================================================
    # [INACTIVE / OPTIONAL HELPER - Commented out in getPath()]
    # =========================================================================

    def classifyPoints(
        self,
        rightBlueCones: np.ndarray,
        rightYellowCones: np.ndarray,
        leftBlueCones: np.ndarray,
        leftYellowCones: np.ndarray,
        unknownPoints: np.ndarray,
    ) -> tuple:
        """
        Classifies unknown cones using the already-fitted circle centers from class state.

        Uses self.rightCenter and self.leftCenter (fitted and smoothed by getCirclesCenters
        in the current timestep) to avoid redundant RANSAC refitting. For each unknown cone:
          1. Computes residual error against both stored circle centers.
          2. Assigns the cone to the circle with the lower residual (if within threshold).
          3. Within that circle, determines color from boundary distance:
             - Right circle: dist < radiusMean → inner → Yellow; else → outer → Blue
             - Left circle:  dist < radiusMean → inner → Blue;   else → outer → Yellow

        Args:
            rightBlueCones (np.ndarray):   Outer boundary cones of the right circle.
            rightYellowCones (np.ndarray): Inner boundary cones of the right circle.
            leftBlueCones (np.ndarray):    Inner boundary cones of the left circle.
            leftYellowCones (np.ndarray):  Outer boundary cones of the left circle.
            unknownPoints (np.ndarray):    Cones with unknown color to be classified.

        Returns:
            tuple: (rightBlueCones, rightYellowCones, leftBlueCones, leftYellowCones)
        """
        if len(unknownPoints) == 0:
            return rightBlueCones, rightYellowCones, leftBlueCones, leftYellowCones

        pts = unknownPoints[:, :2]

        # ── Center resolution ─────────────────────────────────────────────────────
        # Primary: use already-smoothed state centers (no refitting cost).
        # Fallback: if a circle has ZERO colored cones on both boundaries,
        #   split unknown cones by y-sign (right: y < 0, left: y > 0) and fit a
        #   temporary RANSAC circle from those unknowns for this frame only.
        right_center = self.rightCenter
        left_center  = self.leftCenter

        right_has_colored = len(rightYellowCones) > 0 or len(rightBlueCones) > 0
        left_has_colored  = len(leftYellowCones)  > 0 or len(leftBlueCones)  > 0

        _, n_vec = self._track_axes()
        unknown_d = (pts - self.origin) @ n_vec

        if not right_has_colored:
            # Filter unknowns spatially along track lateral coordinate (right side: d < 0)
            right_unknown_candidates = unknownPoints[unknown_d < 0.0]
            if len(right_unknown_candidates) >= 2:
                c_in = self.ransac_circle_with_estimate(
                    points=right_unknown_candidates,
                    radius=self.innerRadius,
                    estimated_center=self.rightCenter,
                    iterations=len(right_unknown_candidates),
                )
                c_out = self.ransac_circle_with_estimate(
                    points=right_unknown_candidates,
                    radius=self.outerRadius,
                    estimated_center=self.rightCenter,
                    iterations=len(right_unknown_candidates),
                )
                if c_in is not None and c_out is not None:
                    in_cnt = np.sum(np.abs(np.linalg.norm(right_unknown_candidates[:, :2] - c_in, axis=1) - self.innerRadius) <= 0.5)
                    out_cnt = np.sum(np.abs(np.linalg.norm(right_unknown_candidates[:, :2] - c_out, axis=1) - self.outerRadius) <= 0.5)
                    right_center = c_in if in_cnt >= out_cnt else c_out
                else:
                    right_center = c_in if c_in is not None else c_out

        if not left_has_colored:
            # Filter unknowns spatially along track lateral coordinate (left side: d > 0)
            left_unknown_candidates = unknownPoints[unknown_d > 0.0]
            if len(left_unknown_candidates) >= 2:
                c_in = self.ransac_circle_with_estimate(
                    points=left_unknown_candidates,
                    radius=self.innerRadius,
                    estimated_center=self.leftCenter,
                    iterations=len(left_unknown_candidates),
                )
                c_out = self.ransac_circle_with_estimate(
                    points=left_unknown_candidates,
                    radius=self.outerRadius,
                    estimated_center=self.leftCenter,
                    iterations=len(left_unknown_candidates),
                )
                if c_in is not None and c_out is not None:
                    in_cnt = np.sum(np.abs(np.linalg.norm(left_unknown_candidates[:, :2] - c_in, axis=1) - self.innerRadius) <= 0.5)
                    out_cnt = np.sum(np.abs(np.linalg.norm(left_unknown_candidates[:, :2] - c_out, axis=1) - self.outerRadius) <= 0.5)
                    left_center = c_in if in_cnt >= out_cnt else c_out
                else:
                    left_center = c_in if c_in is not None else c_out

        # If both centers are still unresolvable, nothing can be classified.
        if right_center is None and left_center is None:
            return rightBlueCones, rightYellowCones, leftBlueCones, leftYellowCones

        INF = np.full(len(unknownPoints), np.inf)
        if right_center is not None:
            r_dists = np.linalg.norm(pts - right_center, axis=1)
            right_err = np.minimum(np.abs(r_dists - self.innerRadius), np.abs(r_dists - self.outerRadius))
        else:
            right_err = INF
        if left_center is not None:
            l_dists = np.linalg.norm(pts - left_center, axis=1)
            left_err = np.minimum(np.abs(l_dists - self.innerRadius), np.abs(l_dists - self.outerRadius))
        else:
            left_err = INF

        best_err     = np.minimum(right_err, left_err)
        in_threshold = best_err <= self.threshold

        goes_right = in_threshold & (right_err <= left_err)
        goes_left  = in_threshold & (left_err  <  right_err)

        # --- Right circle: dist < radiusMean → inner → Yellow (1), else outer → Blue (0) ---
        if np.any(goes_right):
            right_pts  = unknownPoints[goes_right]
            right_dist = np.linalg.norm(right_pts[:, :2] - right_center, axis=1)
            is_inner_r = right_dist < self.radiusMean

            new_yellow_r = right_pts[is_inner_r]
            new_blue_r   = right_pts[~is_inner_r]

            if len(new_yellow_r) > 0:
                new_yellow_r = new_yellow_r.copy()
                new_yellow_r[:, 2] = rightYellowCones[0, 2] if len(rightYellowCones) > 0 else 1.0
                rightYellowCones = np.vstack((rightYellowCones, new_yellow_r))
            if len(new_blue_r) > 0:
                new_blue_r = new_blue_r.copy()
                new_blue_r[:, 2] = rightBlueCones[0, 2] if len(rightBlueCones) > 0 else 0.0
                rightBlueCones   = np.vstack((rightBlueCones, new_blue_r))

        # --- Left circle: dist < radiusMean → inner → Blue (0), else outer → Yellow (1) ---
        if np.any(goes_left):
            left_pts  = unknownPoints[goes_left]
            left_dist = np.linalg.norm(left_pts[:, :2] - left_center, axis=1)
            is_inner_l = left_dist < self.radiusMean

            new_blue_l   = left_pts[is_inner_l]
            new_yellow_l = left_pts[~is_inner_l]

            if len(new_blue_l) > 0:
                new_blue_l = new_blue_l.copy()
                new_blue_l[:, 2] = leftBlueCones[0, 2] if len(leftBlueCones) > 0 else 0.0
                leftBlueCones  = np.vstack((leftBlueCones, new_blue_l))
            if len(new_yellow_l) > 0:
                new_yellow_l = new_yellow_l.copy()
                new_yellow_l[:, 2] = leftYellowCones[0, 2] if len(leftYellowCones) > 0 else 1.0
                leftYellowCones = np.vstack((leftYellowCones, new_yellow_l))

        return rightBlueCones, rightYellowCones, leftBlueCones, leftYellowCones
