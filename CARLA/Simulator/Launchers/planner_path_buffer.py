"""Keep managed planner output available across brief gaps in publication."""

from functools import partial
from math import isfinite
from threading import RLock, Thread
import time


BUFFERED_PLANNERS = {"planning_classical", "planning_acceleration", "planning_skidpad"}


def planner_routes(modules):
    return {module.name: (module.topic, f"/asurt/planner_output{module.topic}")
            for module in modules if not module.local and module.stock_id in BUFFERED_PLANNERS}


class PlannerPathBuffer:
    MAX_HOLD = 1.0
    REPUBLISH_PERIOD = .35

    def __init__(self, domain):
        self.domain = domain
        self.lock = RLock()
        self.outputs = {}
        self.node = self.context = self.executor = self.thread = None

    def start(self):
        from nav_msgs.msg import Path
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

        self.path_type = Path
        self.input_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.output_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.context = Context()
        self.context.init(args=[], domain_id=self.domain)
        self.node = Node("asurt_planner_path_buffer", context=self.context, start_parameter_services=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.node.create_timer(.05, self.refresh)
        self.thread = Thread(target=self.executor.spin, name="asurt-planner-path-buffer", daemon=True)
        self.thread.start()

    def configure(self, routes):
        with self.lock:
            if routes and self.node is None:
                self.start()
            for topic in set(self.outputs) - set(routes):
                route = self.outputs.pop(topic)
                route.clear(self.path_type)
                self.node.destroy_subscription(route.subscription)
                self.node.destroy_publisher(route.publisher)
            for topic, source in routes.items():
                if topic in self.outputs:
                    continue
                publisher = self.node.create_publisher(self.path_type, topic, self.output_qos)
                route = BufferedPath(publisher)
                route.subscription = self.node.create_subscription(
                    self.path_type, source, partial(self.receive, topic, source, route), self.input_qos)
                self.outputs[topic] = route

    def receive(self, topic, source, route, path):
        with self.lock:
            if self.outputs.get(topic) is not route:
                return
            valid = (len(path.poses) >= 2 and path.header.frame_id
                     and all(isfinite(waypoint.pose.position.x) and isfinite(waypoint.pose.position.y)
                             for waypoint in path.poses)
                     and len(self.node.get_publishers_info_by_topic(source)) == 1)
            if not valid:
                route.clear(self.path_type, header=path.header if not path.poses else None)
                return
            if path.header.stamp == route.last_stamp:
                return
            now = time.monotonic()
            route.path = path
            route.last_stamp = path.header.stamp
            route.expires = now + self.MAX_HOLD
            route.published = now
            route.publisher.publish(path)

    def refresh(self):
        with self.lock:
            now = time.monotonic()
            for route in self.outputs.values():
                if route.path is None:
                    continue
                if now >= route.expires:
                    route.clear(self.path_type)
                elif now - route.published >= self.REPUBLISH_PERIOD:
                    route.publisher.publish(route.path)
                    route.published = now

    def close(self):
        self.configure({})
        if self.executor is not None:
            self.executor.shutdown()
        if self.thread is not None:
            self.thread.join()
        if self.node is not None:
            self.node.destroy_node()
        if self.context is not None:
            self.context.try_shutdown()
        self.node = self.context = self.executor = self.thread = None


class BufferedPath:
    def __init__(self, publisher):
        self.publisher = publisher
        self.subscription = None
        self.path = None
        self.last_stamp = None
        self.expires = self.published = 0.

    def clear(self, path_type, *, header=None):
        if self.path is not None:
            self.publisher.publish(path_type(header=self.path.header if header is None else header))
            self.path = None
