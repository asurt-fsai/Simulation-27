"""Reconcile module switches within the single PC simulator supervisor."""

from functools import partial
from math import isfinite
import time


class PlannerActivity:
    """Detect one registered ROS path source without publishing any commands."""

    MAX_PATH_AGE = 3.0

    def __init__(self, domain):
        self.domain = domain
        self.context = None
        self.node = None
        self.executor = None
        self.subscriptions = {}
        self.received = {}

    def start(self):
        from nav_msgs.msg import Path
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        self.context = Context()
        self.context.init(args=[], domain_id=self.domain)
        self.node = Node("asurt_planner_activity", context=self.context, start_parameter_services=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.path_type = Path
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)

    def publishers(self, topic):
        return tuple(bytes(info.endpoint_gid) for info in self.node.get_publishers_info_by_topic(topic)
                     if info.topic_type == "nav_msgs/msg/Path")

    def receive(self, topic, path):
        if len(path.poses) < 2 or not all(isfinite(p.pose.position.x) and isfinite(p.pose.position.y)
                                          for p in path.poses):
            self.received.pop(topic, None)
            return
        self.received[topic] = (time.monotonic(), self.publishers(topic))

    def select(self, topics):
        topics = set(topics)
        if self.node is None:
            if not topics:
                return ""
            self.start()

        for topic in self.subscriptions.keys() - topics:
            self.node.destroy_subscription(self.subscriptions.pop(topic))
            self.received.pop(topic, None)
        for topic in sorted(topics - self.subscriptions.keys()):
            self.subscriptions[topic] = self.node.create_subscription(
                self.path_type, topic, partial(self.receive, topic), self.qos)
        for _ in topics:
            self.executor.spin_once(timeout_sec=0)

        now = time.monotonic()
        live = []
        for topic, (stamp, publishers) in self.received.items():
            if now - stamp >= self.MAX_PATH_AGE:
                continue
            current = self.publishers(topic)
            if current:
                if len(current) != 1 or current != publishers:
                    return ""
                live.append(topic)
        return live[0] if len(live) == 1 else ""

    def close(self):
        if self.executor is not None:
            self.executor.shutdown()
        if self.node is not None:
            self.node.destroy_node()
        if self.context is not None:
            self.context.try_shutdown()
        self.executor = self.node = self.context = None
        self.subscriptions.clear()
        self.received.clear()


class ManagedModules:
    def __init__(self, entries, processes, start, stop):
        self.entries = tuple(entries)
        self.processes = processes
        self.start = start
        self.stop = stop
        self.errors = {}
        self.retry_at = {}

    def reconfigure(self, entries):
        entries = tuple(entries)
        if entries == self.entries:
            return
        current = {module.name: module for module in entries}
        changed = set()
        for module in self.entries:
            if current.get(module.name) != module or changed.intersection(module.dependencies):
                changed.add(module.name)
        for module in reversed(self.entries):
            name = module.name
            if name in changed:
                process = self.processes.pop(name, None)
                if process is not None:
                    self.stop(process)
                self.retry_at.pop(name, None)
                self.errors.pop(name, None)
        self.entries = entries

    def reconcile(self, enabled):
        now = time.monotonic()
        healthy = set()
        for module in self.entries:
            name = module.name
            proc = self.processes.get(name)
            if not enabled[name]:
                self.errors.pop(name, None)
                self.retry_at.pop(name, None)
            elif proc is not None:
                code = proc.poll()
                if code is not None:
                    self.failed(name, f"Exited {code}; see {name}.log", now)
                elif all(dep in healthy for dep in module.dependencies):
                    healthy.add(name)

        # Shut down processors before their input sources.
        for module in reversed(self.entries):
            name = module.name
            if name in self.processes and name not in healthy:
                self.stop(self.processes.pop(name))

        for module in self.entries:
            name = module.name
            if not enabled[name] or name in healthy or now < self.retry_at.get(name, 0):
                continue
            if not all(dep in healthy for dep in module.dependencies):
                continue
            try:
                self.start(name, module.command())
            except OSError as exc:
                self.failed(name, f"Launch failed: {exc}", now)
                continue
            healthy.add(name)
            self.errors.pop(name, None)

    def failed(self, name, error, now):
        self.errors[name] = error
        self.retry_at[name] = now + 30

    def snapshot(self):
        return {
            module.name: {
                "group": self.processes[module.name].pid if module.name in self.processes else None,
                "error": self.errors.get(module.name),
                **({"path_topic": module.planner_topic} if module.planner_input_topic else {}),
            }
            for module in self.entries
        }
