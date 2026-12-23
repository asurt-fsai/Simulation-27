"""ROS 2 node that plugs the skidpad planner (SendPath) into the ASURT CARLA stack.

ASURT CARLA v0.1.69-flat topic contract:
    in  /map/global_cones          asurt_msgs/LandmarkArray   frame "map"
        (also accepts /perception_landmarks in "base_link" frame)
    in  /odom                      nav_msgs/Odometry          map -> base_link
    out /planning/skidpad/path     nav_msgs/Path              frame "map"
    out /planning/skidpad/markers  visualization_msgs/MarkerArray (RViz)
    out /planning/skidpad/status   std_msgs/String            JSON
    out <sharedPathTopic>          nav_msgs/Path              optional, e.g. /planning/path

SendPath assumes a canonical skidpad frame where the car starts at (0, 0) facing +x,
the figure-8 crossing is near (15, 0), and circle centers are near (15, +/-9.125).
Because CARLA places the skidpad course at arbitrary world coordinates and heading,
this node anchors a local planar frame at the start pose (first /odom sample by
default), transforms cones and odometry into that frame for SendPath, and transforms
the generated path back to the global "map" frame before publishing.
"""

import json
import math
from typing import Optional

import numpy as np
import rclpy
from asurt_msgs.msg import Landmark
from asurt_msgs.msg import LandmarkArray
from geometry_msgs.msg import Point
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav_msgs.msg import Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray

from .SkidPadPathPlanningClass import SendPath

# Colour IDs expected by SendPath.conesClassification().
CLASS_BLUE = 0
CLASS_YELLOW = 1
CLASS_ORANGE = 2
CLASS_BIG_ORANGE = 3
CLASS_UNKNOWN = 4

# Marker height threshold separating large orange cones (~0.505 m) from standard cones (~0.325 m).
LARGE_CONE_HEIGHT_THRESHOLD = 0.40

LANDMARK_TO_CLASS = {
    Landmark.BLUE_CONE: CLASS_BLUE,
    Landmark.YELLOW_CONE: CLASS_YELLOW,
    Landmark.ORANGE_CONE: CLASS_ORANGE,
    Landmark.LARGE_CONE: CLASS_BIG_ORANGE,
    Landmark.CONE_TYPE_UNKNOWN: CLASS_UNKNOWN,
}


def yawFromQuaternion(q) -> float:
    """Return planar yaw (rad) from a geometry_msgs/Quaternion."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def classifyMarker(marker: Marker) -> Optional[int]:
    """Classify a visualization_msgs/Marker cone by RGB color and height (scale.z)."""
    r, g, b = marker.color.r, marker.color.g, marker.color.b
    if r > 0.95 and g > 0.95 and b > 0.95:
        return None
    if g > 0.8 and b < 0.4:
        return CLASS_YELLOW
    if b > 0.8 and g < 0.4 and r < 0.4:
        return CLASS_BLUE
    if marker.scale.z > LARGE_CONE_HEIGHT_THRESHOLD:
        return CLASS_BIG_ORANGE
    if r > 0.8 and 0.1 <= g < 0.8 and b < 0.4:
        return CLASS_ORANGE
    return CLASS_UNKNOWN


class PlanarFrame:
    """2D rigid transform between CARLA's global map frame and SendPath's local skidpad frame."""

    def __init__(self, x: float, y: float, yaw: float) -> None:
        self.x, self.y, self.yaw = x, y, yaw
        self.cos, self.sin = math.cos(yaw), math.sin(yaw)

    def toLocal(self, xy: np.ndarray) -> np.ndarray:
        """Transform (N, 2) points from map frame to local skidpad frame."""
        dx, dy = xy[:, 0] - self.x, xy[:, 1] - self.y
        return np.column_stack((self.cos * dx + self.sin * dy, -self.sin * dx + self.cos * dy))

    def toMap(self, xy: np.ndarray) -> np.ndarray:
        """Transform (N, 2) points from local skidpad frame to map frame."""
        return np.column_stack(
            (
                self.x + self.cos * xy[:, 0] - self.sin * xy[:, 1],
                self.y + self.sin * xy[:, 0] + self.cos * xy[:, 1],
            )
        )


class SkidPadPathPlannerNode(Node):  # type: ignore[misc]
    """ASURT CARLA ROS 2 wrapper node around SendPath."""

    def __init__(self) -> None:
        super().__init__("skidPadPathPlannerNode")

        self.declare_parameter("pathTopic", "/planning/skidpad/path")
        self.declare_parameter("conesTopic", "/map/global_cones")
        self.declare_parameter("stateTopic", "/odom")
        self.declare_parameter("markersTopic", "/planning/skidpad/markers")
        self.declare_parameter("statusTopic", "/planning/skidpad/status")
        # Optional shared planner interface (empty = disabled). Set to "/planning/path"
        # only when routing this planner directly to the shared topic.
        self.declare_parameter("sharedPathTopic", "")
        # "landmark_array" (CARLA asurt_msgs/LandmarkArray) or "marker_array" (RViz/CarMaker MarkerArray).
        self.declare_parameter("conesMsgType", "landmark_array")
        self.declare_parameter("mapFrame", "map")
        self.declare_parameter("baseFrame", "base_link")
        # "first_odom": anchor skidpad frame at first /odom pose (car spawned at skidpad start)
        # "fixed":      anchor skidpad frame at fixedStartPose [x, y, yaw_rad] in map frame
        # "none":       treat map frame directly as SendPath's skidpad frame
        self.declare_parameter("startPoseMode", "first_odom")
        self.declare_parameter("fixedStartPose", [0.0, 0.0, 0.0])
        self.declare_parameter("plannerRateHz", 20.0)
        # Maximum cone distance around the vehicle fed to SendPath (0.0 = all mapped cones).
        self.declare_parameter("coneRangeM", 0.0)
        # Publish the initial straight-line path even before the first cone message arrives.
        self.declare_parameter("publishWithoutCones", True)
        self.declare_parameter("resetOnTimeJump", True)
        # Reset planner state when consecutive /odom positions jump by more than this (0.0 = disabled).
        self.declare_parameter("resetOnPoseJumpM", 10.0)
        # FSUK 2027 D4.1.3 & D4.1.4 radial cone center offset (m) from the marked Ø15.25 m / Ø21.25 m lines.
        # 0.0 = cone centers directly on 7.625 m / 10.625 m circles (e.g. CARLA); ~0.14 = physical cone half-base.
        self.declare_parameter("coneRadiusOffsetM", 0.0)

        param = self.get_parameter
        self.mapFrame = str(param("mapFrame").value)
        self.baseFrame = str(param("baseFrame").value)
        self.conesMsgType = str(param("conesMsgType").value)
        self.startPoseMode = str(param("startPoseMode").value)
        self.fixedStartPose = [float(v) for v in param("fixedStartPose").value]
        self.coneRangeM = float(param("coneRangeM").value)
        self.publishWithoutCones = bool(param("publishWithoutCones").value)
        self.resetOnTimeJump = bool(param("resetOnTimeJump").value)
        self.resetOnPoseJumpM = float(param("resetOnPoseJumpM").value)
        self.coneRadiusOffsetM = float(param("coneRadiusOffsetM").value)

        if self.startPoseMode not in ("first_odom", "fixed", "none"):
            raise ValueError(f"startPoseMode must be 'first_odom', 'fixed', or 'none', got {self.startPoseMode!r}")
        if self.conesMsgType not in ("landmark_array", "marker_array"):
            raise ValueError(
                f"conesMsgType must be 'landmark_array' or 'marker_array', got {self.conesMsgType!r}"
            )

        # Publishers
        pathTopic = str(param("pathTopic").value)
        conesTopic = str(param("conesTopic").value)
        stateTopic = str(param("stateTopic").value)
        markersTopic = str(param("markersTopic").value)
        statusTopic = str(param("statusTopic").value)
        sharedTopic = str(param("sharedPathTopic").value)

        self.pathPub = self.create_publisher(Path, pathTopic, 10)
        self.markerPub = self.create_publisher(MarkerArray, markersTopic, 10)
        self.statusPub = self.create_publisher(String, statusTopic, 10)
        self.sharedPathPub = self.create_publisher(Path, sharedTopic, 10) if sharedTopic else None

        # Subscriptions
        odomQos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        if self.conesMsgType == "landmark_array":
            self.create_subscription(LandmarkArray, conesTopic, self.landmarksCallback, 10)
        else:
            self.create_subscription(MarkerArray, conesTopic, self.markersCallback, 10)
        self.create_subscription(Odometry, stateTopic, self.odomCallback, odomQos)

        # Internal state
        self.planner = SendPath(cone_radius_offset=self.coneRadiusOffsetM)
        self.odom: Optional[Odometry] = None
        self.cones: Optional[np.ndarray] = None  # (N, 3) [x_map, y_map, class_id]
        self.startFrame: Optional[PlanarFrame] = self.makeStartFrame()
        self.lastOdomTime: Optional[float] = None
        self.lastOdomXY: Optional[tuple] = None
        self.resets = 0
        self.warnedFrame = False
        self._posePool: list[PoseStamped] = []
        self._pathMsg = Path()
        self.status: dict = {
            "source": "planning_skidpad",
            "state": "waiting for odometry",
            "map_frame": self.mapFrame,
        }

        rate = max(float(param("plannerRateHz").value), 1.0)
        self.create_timer(1.0 / rate, self.plan)
        self.create_timer(0.5, self.publishStatus)
        self.get_logger().info(
            f"Skidpad planner ready: cones={conesTopic} ({self.conesMsgType}), "
            f"odom={stateTopic}, path={pathTopic}, startPoseMode={self.startPoseMode}, rate={rate:.1f} Hz"
        )

    # ------------------------------------------------------------------ inputs

    def makeStartFrame(self) -> Optional[PlanarFrame]:
        """Return initial PlanarFrame for 'fixed'/'none', or None to capture on first /odom."""
        if self.startPoseMode == "fixed":
            return PlanarFrame(*self.fixedStartPose[:3])
        if self.startPoseMode == "none":
            return PlanarFrame(0.0, 0.0, 0.0)
        return None

    def currentStamp(self):
        """Return a simulation-time-compatible message stamp matching CARLA /clock and /odom."""
        if bool(self.get_parameter("use_sim_time").value):
            now = self.get_clock().now()
            if now.nanoseconds > 0:
                return now.to_msg()
        if self.odom is not None:
            st = self.odom.header.stamp
            if st.sec != 0 or st.nanosec != 0:
                return st
        return self.get_clock().now().to_msg()

    def baseToMap(self, xy: np.ndarray) -> Optional[np.ndarray]:
        """Transform (N, 2) points from vehicle base_link frame to map frame using latest /odom."""
        if self.odom is None:
            return None
        if len(xy) == 0:
            return xy
        pose = self.odom.pose.pose
        carFrame = PlanarFrame(pose.position.x, pose.position.y, yawFromQuaternion(pose.orientation))
        return carFrame.toMap(xy)

    def resolvePointsToMap(self, frameId: str, xy: np.ndarray) -> Optional[np.ndarray]:
        """Ensure incoming cone coordinates are expressed in self.mapFrame."""
        cleanFrame = frameId.lstrip("/")
        if cleanFrame in ("", self.mapFrame):
            return xy
        childFrame = self.odom.child_frame_id.lstrip("/") if self.odom is not None else ""
        if cleanFrame in (self.baseFrame, childFrame):
            return self.baseToMap(xy)
        if not self.warnedFrame:
            self.get_logger().error(
                f"Unsupported cone frame '{frameId}'. Expected '{self.mapFrame}' (/map/global_cones) "
                f"or '{self.baseFrame}' (/perception_landmarks)."
            )
            self.warnedFrame = True
        return None

    def landmarksCallback(self, msg: LandmarkArray) -> None:
        """Convert asurt_msgs/LandmarkArray into (N, 3) [x_map, y_map, class_id]."""
        if not msg.landmarks:
            self.cones = np.empty((0, 3), dtype=float)
            return
        rawXY = np.array([[lm.position.x, lm.position.y] for lm in msg.landmarks], dtype=float)
        mapXY = self.resolvePointsToMap(msg.header.frame_id, rawXY)
        if mapXY is None:
            return
        classes = np.array(
            [LANDMARK_TO_CLASS.get(lm.type, CLASS_UNKNOWN) for lm in msg.landmarks],
            dtype=float,
        )
        self.cones = np.column_stack((mapXY, classes))

    def markersCallback(self, msg: MarkerArray) -> None:
        """Convert visualization_msgs/MarkerArray cones into (N, 3) [x_map, y_map, class_id]."""
        rows = []
        frameId = ""
        for m in msg.markers:
            if m.action != Marker.ADD:
                continue
            coneClass = classifyMarker(m)
            if coneClass is None:
                continue
            if not frameId:
                frameId = m.header.frame_id
            rows.append([m.pose.position.x, m.pose.position.y, float(coneClass)])
        if not rows:
            return
        arr = np.array(rows, dtype=float)
        mapXY = self.resolvePointsToMap(frameId, arr[:, :2])
        if mapXY is None:
            return
        self.cones = np.column_stack((mapXY, arr[:, 2]))

    def odomCallback(self, msg: Odometry) -> None:
        """Store latest /odom and automatically reset planner on sim restart or vehicle respawn."""
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)
        if self.resetOnTimeJump and self.lastOdomTime is not None and stamp < self.lastOdomTime - 1.0:
            self.resetPlanner("simulation clock jumped backwards")
        elif (
            self.resetOnPoseJumpM > 0.0
            and self.lastOdomXY is not None
            and math.hypot(xy[0] - self.lastOdomXY[0], xy[1] - self.lastOdomXY[1]) > self.resetOnPoseJumpM
        ):
            self.resetPlanner("vehicle respawned / pose jumped")
        self.lastOdomTime = stamp
        self.lastOdomXY = xy
        self.odom = msg

    def resetPlanner(self, reason: str) -> None:
        """Reset SendPath state machine, circle center histories, and start frame."""
        self.get_logger().warning(f"Resetting skidpad planner ({reason})")
        self.planner = SendPath(cone_radius_offset=self.coneRadiusOffsetM)
        self.startFrame = self.makeStartFrame()
        self.resets += 1

    # ---------------------------------------------------------------- planning

    def makeLocalOdom(self, x: float, y: float, yaw: float) -> Odometry:
        """Build an Odometry message expressed in self.startFrame for SendPath."""
        assert self.odom is not None and self.startFrame is not None
        local = Odometry()
        local.header = self.odom.header
        local.child_frame_id = self.odom.child_frame_id
        local.twist = self.odom.twist
        lxy = self.startFrame.toLocal(np.array([[x, y]]))[0]
        heading = yaw - self.startFrame.yaw
        local.pose.pose.position.x = float(lxy[0])
        local.pose.pose.position.y = float(lxy[1])
        local.pose.pose.orientation.z = math.sin(heading / 2.0)
        local.pose.pose.orientation.w = math.cos(heading / 2.0)
        return local

    def localCones(self, carLocalXY: np.ndarray) -> np.ndarray:
        """Return cones in self.startFrame, optionally gated by coneRangeM around the car."""
        assert self.startFrame is not None
        if self.cones is None or len(self.cones) == 0:
            return np.empty((0, 3), dtype=float)
        local = np.column_stack((self.startFrame.toLocal(self.cones[:, :2]), self.cones[:, 2]))
        if self.coneRangeM > 0.0:
            dist = np.hypot(local[:, 0] - carLocalXY[0], local[:, 1] - carLocalXY[1])
            local = local[dist <= self.coneRangeM]
        return local

    def plan(self) -> None:
        """Periodic planner execution: transform inputs -> SendPath.getPath -> publish map Path."""
        if self.odom is None:
            self.status = {
                "source": "planning_skidpad",
                "state": "waiting for odometry",
                "map_frame": self.mapFrame,
            }
            return
        if self.cones is None and not self.publishWithoutCones:
            self.status = {
                "source": "planning_skidpad",
                "state": "waiting for cones",
                "map_frame": self.mapFrame,
            }
            return

        pose = self.odom.pose.pose
        x, y = pose.position.x, pose.position.y
        yaw = yawFromQuaternion(pose.orientation)
        if self.startFrame is None:
            self.startFrame = PlanarFrame(x, y, yaw)
            self.get_logger().info(
                f"Captured skidpad start frame in '{self.mapFrame}': "
                f"x={x:.2f}, y={y:.2f}, yaw={math.degrees(yaw):.1f} deg"
            )

        localOdom = self.makeLocalOdom(x, y, yaw)
        carLocal = np.array([localOdom.pose.pose.position.x, localOdom.pose.pose.position.y])
        cones = self.localCones(carLocal)

        try:
            path = self.planner.getPath(localOdom, cones)
        except Exception as error:  # pylint: disable=broad-except
            self.get_logger().error(f"SendPath.getPath failed: {error!r}", throttle_duration_sec=2.0)
            self.status = {
                "source": "planning_skidpad",
                "state": "planner error",
                "map_frame": self.mapFrame,
                "error": repr(error),
            }
            return

        if isinstance(path, tuple):
            path = path[0]
        if path is None or len(path) == 0:
            self.status = {
                "source": "planning_skidpad",
                "state": "empty path",
                "map_frame": self.mapFrame,
                "count": int(self.planner.count),
            }
            return

        path = np.asarray(path, dtype=float)[:, :2]
        path = path[np.isfinite(path).all(axis=1)]
        if len(path) == 0:
            self.status = {
                "source": "planning_skidpad",
                "state": "no finite waypoints",
                "map_frame": self.mapFrame,
                "count": int(self.planner.count),
            }
            return

        pathMap = self.startFrame.toMap(path)
        stamp = self.currentStamp()
        pathMsg = self.buildPath(pathMap, yaw, stamp)

        self.pathPub.publish(pathMsg)
        if self.sharedPathPub is not None:
            self.sharedPathPub.publish(pathMsg)
        if self.markerPub.get_subscription_count() > 0:
            self.markerPub.publish(self.buildMarkers(pathMap, stamp))

        self.status = {
            "source": "planning_skidpad",
            "state": "running",
            "map_frame": self.mapFrame,
            "count": int(self.planner.count),
            "cones": int(len(cones)),
            "path_points": int(len(pathMap)),
            "origin_map": self.toMapList(self.planner.origin),
            "right_center_map": self.toMapList(self.planner.rightCenter),
            "left_center_map": self.toMapList(self.planner.leftCenter),
            "start_pose_map": [self.startFrame.x, self.startFrame.y, self.startFrame.yaw],
            "start_pose_mode": self.startPoseMode,
            "resets": self.resets,
        }

    # ----------------------------------------------------------------- outputs

    def buildPath(self, pathMap: np.ndarray, carYaw: float, stamp) -> Path:
        """Convert (M, 2) map-frame waypoints into nav_msgs/Path with pre-allocated PoseStamped pool."""
        n = len(pathMap)
        if n > 1:
            delta = np.diff(pathMap, axis=0)
            heading = np.arctan2(delta[:, 1], delta[:, 0])
            heading = np.append(heading, heading[-1])
            valid = np.append(np.hypot(delta[:, 0], delta[:, 1]) > 1e-9, True)
            idx = np.maximum.accumulate(np.where(valid, np.arange(n), 0))
            heading = heading[idx]
        else:
            heading = np.array([carYaw])

        half_h = 0.5 * heading
        sz_arr = np.sin(half_h)
        cw_arr = np.cos(half_h)

        while len(self._posePool) < n:
            p = PoseStamped()
            p.header.frame_id = self.mapFrame
            self._posePool.append(p)

        msg = self._pathMsg
        msg.header.frame_id = self.mapFrame
        msg.header.stamp = stamp

        px_list = pathMap[:, 0].tolist()
        py_list = pathMap[:, 1].tolist()
        sz_list = sz_arr.tolist()
        cw_list = cw_arr.tolist()
        pool = self._posePool

        for i in range(n):
            pose = pool[i]
            pose.header.stamp = stamp
            pos = pose.pose.position
            ori = pose.pose.orientation
            pos.x = px_list[i]
            pos.y = py_list[i]
            ori.z = sz_list[i]
            ori.w = cw_list[i]

        msg.poses = pool[:n]
        return msg

    def toMapList(self, localXY) -> list:
        """Transform a single local [x, y] coordinate into map-frame [x, y]."""
        assert self.startFrame is not None
        point = self.startFrame.toMap(np.array([[float(localXY[0]), float(localXY[1])]]))[0]
        return [round(float(point[0]), 4), round(float(point[1]), 4)]

    def buildMarkers(self, pathMap: np.ndarray, stamp) -> MarkerArray:
        """Build RViz markers for planned path, detected origin, and circle centers."""
        lifetime = Duration(seconds=1.0).to_msg()
        markers = MarkerArray()

        line = Marker()
        line.header.frame_id = self.mapFrame
        line.header.stamp = stamp
        line.ns, line.id = "skidpad_path", 0
        line.type, line.action = Marker.LINE_STRIP, Marker.ADD
        line.scale.x = 0.15
        line.color.r, line.color.g, line.color.b, line.color.a = 0.1, 0.9, 0.2, 1.0
        line.pose.orientation.w = 1.0
        line.lifetime = lifetime
        line.points = [Point(x=float(px), y=float(py), z=0.05) for px, py in pathMap]
        markers.markers.append(line)

        spots = (
            ("origin", self.planner.origin, (1.0, 0.0, 1.0)),
            ("right_center", self.planner.rightCenter, (1.0, 0.3, 0.3)),
            ("left_center", self.planner.leftCenter, (0.3, 0.3, 1.0)),
        )
        for i, (name, localXY, rgb) in enumerate(spots, start=1):
            mapXY = self.toMapList(localXY)
            sphere = Marker()
            sphere.header.frame_id = self.mapFrame
            sphere.header.stamp = stamp
            sphere.ns, sphere.id = f"skidpad_{name}", i
            sphere.type, sphere.action = Marker.SPHERE, Marker.ADD
            sphere.pose.position.x, sphere.pose.position.y, sphere.pose.position.z = mapXY[0], mapXY[1], 0.2
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.5
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = (*rgb, 1.0)
            sphere.lifetime = lifetime
            markers.markers.append(sphere)
        return markers

    def publishStatus(self) -> None:
        """Publish JSON planner status on /planning/skidpad/status."""
        self.statusPub.publish(String(data=json.dumps(self.status)))


def main(args=None) -> None:
    """Entry point for SkidPadPathPlannerNode."""
    rclpy.init(args=args)
    node = SkidPadPathPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
