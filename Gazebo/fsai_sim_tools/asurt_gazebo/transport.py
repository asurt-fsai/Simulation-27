"""Gazebo Harmonic transport services for an owned simulation."""
import math
import time

from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.double_pb2 import Double
from gz.msgs10.double_v_pb2 import Double_V
from gz.msgs10.empty_pb2 import Empty as GazeboEmpty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_factory_v_pb2 import EntityFactory_V
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.gui_camera_pb2 import GUICamera
from gz.msgs10.marker_pb2 import Marker
from gz.msgs10.marker_v_pb2 import Marker_V
from gz.msgs10.pose_pb2 import Pose
from gz.msgs10.scene_pb2 import Scene
from gz.msgs10.stringmsg_pb2 import StringMsg
from gz.msgs10.vector3d_pb2 import Vector3d
from gz.msgs10.world_control_pb2 import WorldControl
from gz.transport13 import Node

from .tracks import cone_sdf


class Transport:
    def __init__(self, world):
        self.node = Node()
        self.world = world
        self.drive = self.node.advertise("/model/asurt_fsai_car/drive", Double_V)
        self.grip = self.node.advertise("/model/asurt_fsai_car/road_grip", Double)
        self.road_grip = 1.
        self.weather_grip = 1.
        self.road_conditions = (0., 0., 22., 22.)
        self.atmosphere = (0., 0., 0.)
        self.applied_grip = None
        self.drive_report = None
        self.command_direction = 1.
        self.contact_samples = 0
        self.node.subscribe(Double_V, "/model/asurt_fsai_car/drive_state", self.vehicle_state)
        self.node.subscribe(Double_V, "/weather/road_state", self.weather_road_state)

    def weather_road_state(self, report):
        if len(report.data) >= 3 and 0.65 <= report.data[2] <= 1.:
            self.weather_grip = report.data[2]
            if len(report.data) >= 5:
                self.road_conditions = (*report.data[:2], *report.data[3:5])
            if len(report.data) >= 8:
                self.atmosphere = tuple(report.data[5:8])

    @property
    def effective_road_grip(self):
        return max(.65, self.road_grip * self.weather_grip)

    def request(self, service, message, reply=Boolean, timeout=2000):
        success, response = self.node.request(service, message, type(message), reply, timeout)
        if not success or (reply == Boolean and not response.data):
            raise RuntimeError(f"Gazebo rejected or timed out on {service}")
        return response

    def world_request(self, action, message, reply=Boolean, timeout=2000):
        return self.request(f"/world/{self.world}/{action}", message, reply, timeout)

    def models(self, timeout=1500):
        return {model.name for model in self.world_request("scene/info", GazeboEmpty(), Scene, timeout).model}

    def wait_models(self, present=(), absent=(), process=None, seconds=12):
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if process and process.poll() is not None:
                raise RuntimeError("Gazebo exited during startup. See gazebo.log.")
            try:
                names = self.models()
                if set(present) <= names and not set(absent) & names:
                    return
            except RuntimeError:
                pass
            time.sleep(.1)
        raise RuntimeError("Gazebo did not confirm the requested scene change. See gazebo.log.")

    def place_vehicle(self, start):
        x, y, z, yaw = start
        pose = Pose(name="asurt_fsai_car")
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        self.request("/model/asurt_fsai_car/place_parked", pose)

    def spawn_vehicle(self, filename, start):
        x, y, z, yaw = start
        request = EntityFactory(sdf_filename=str(filename), name="asurt_fsai_car")
        request.pose.position.x, request.pose.position.y, request.pose.position.z = x, y, z
        request.pose.orientation.z = math.sin(yaw / 2)
        request.pose.orientation.w = math.cos(yaw / 2)
        self.world_request("create", request, timeout=6000)
        self.wait_models(present=["asurt_fsai_car"])

    def spawn_course(self, named_cones, process=None):
        # Let the server process and publish each batch before the next scene change.
        batch_size = 24
        for first in range(0, len(named_cones), batch_size):
            batch = named_cones[first:first + batch_size]
            request = EntityFactory_V()
            for name, cone in batch:
                request.data.add(sdf=cone_sdf(name, cone), name=name)
            self.world_request("create_multiple/blocking", request, timeout=8000)
            self.wait_models(present=[name for name, _ in batch], process=process)

    def remove(self, name):
        self.world_request("remove/blocking", Entity(name=name, type=Entity.MODEL))

    def pause(self, paused):
        self.world_request("control", WorldControl(pause=paused))

    def step(self, count):
        self.world_request("control", WorldControl(pause=True, multi_step=count))

    def follow_vehicle(self, pose=None):
        if pose is not None:
            x, y, z, yaw = pose
            camera = GUICamera()
            camera.pose.position.x = x - 5.5 * math.cos(yaw)
            camera.pose.position.y = y - 5.5 * math.sin(yaw)
            camera.pose.position.z = z + 2.8
            sin_pitch, cos_pitch = math.sin(.23), math.cos(.23)
            sin_yaw, cos_yaw = math.sin(yaw/2), math.cos(yaw/2)
            camera.pose.orientation.x = -sin_pitch*sin_yaw
            camera.pose.orientation.y = sin_pitch*cos_yaw
            camera.pose.orientation.z = cos_pitch*sin_yaw
            camera.pose.orientation.w = cos_pitch*cos_yaw
            self.request("/gui/move_to/pose", camera, timeout=800)
        self.request("/gui/follow", StringMsg(data="asurt_fsai_car"), timeout=800)
        self.request("/gui/follow/offset", Vector3d(x=-5.5, z=2.8), timeout=800)

    def frame_course(self, cones):
        xs, ys = [c.x for c in cones], [c.y for c in cones]
        width, height = max(xs) - min(xs), max(ys) - min(ys)
        overhead = Pose(name="asurt_course_camera")
        overhead.position.x = (max(xs) + min(xs)) / 2
        overhead.position.y = (max(ys) + min(ys)) / 2
        overhead.position.z = max(28., 1.15 * max(width, height * 16/9) / (2 * math.tan(.68)))
        overhead.orientation.x, overhead.orientation.y = -.5, .5
        overhead.orientation.z = overhead.orientation.w = .5
        self.world_request("set_pose", overhead)

    def preview_layout(self, cones, start=None):

        request = Marker_V()
        colors = {"blue": (.05, .23, 1), "yellow": (1, .78, .04),
                  "orange": (1, .24, .03), "orange_big": (1, .32, .03), "unknown": (.5, .5, .5)}
        for ident, cone in enumerate(cones, 1):
            marker = request.marker.add(ns="asurt_track_preview", id=ident, type=Marker.SPHERE)
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = cone.x, cone.y, cone.z + .37
            marker.scale.x = marker.scale.y = marker.scale.z = .16
            marker.material.diffuse.r, marker.material.diffuse.g, marker.material.diffuse.b = colors[cone.color]
            marker.material.diffuse.a = 1
            marker.material.ambient.CopyFrom(marker.material.diffuse)
            marker.lifetime.sec = 12
        if start:
            x, y, z, yaw = start
            marker = request.marker.add(ns="asurt_track_preview", id=1001, type=Marker.LINE_LIST)
            marker.point.add(x=x, y=y, z=z + .5)
            marker.point.add(x=x+2*math.cos(yaw), y=y+2*math.sin(yaw), z=z+.5)
            marker.material.diffuse.g = marker.material.diffuse.a = 1
            marker.lifetime.sec = 12
        self.request("/marker_array", request, timeout=1400)

    def weather(self, command):
        return self.request("/weather/control", StringMsg(data=command), StringMsg).data

    def vehicle_state(self, report):
        if len(report.data) >= 7:
            self.drive_report = tuple(report.data)
            self.applied_grip, self.contact_samples = self.drive_report[5:7]

    def command(self, throttle=0., brake=1., steer=0., handbrake=True, direction=1.):
        self.command_direction = direction
        self.drive.publish(Double_V(data=[throttle, brake, steer, float(handbrake), 1., direction]))
