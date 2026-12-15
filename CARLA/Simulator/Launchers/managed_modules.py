"""Reconcile module switches within the single PC simulator supervisor."""

from dataclasses import replace
from functools import partial
from math import isfinite
from threading import Lock, Thread
import time


class PlannerActivity:
    """Detect one registered ROS path source without publishing any commands."""

    MAX_PATH_AGE = 3.0

    def __init__(self, domain):
        self.domain = domain
        self.context = None
        self.node = None
        self.executor = None
        self.thread = None
        self.lock = Lock()
        self.subscriptions = {}
        self.received = {}
        self.controller = None
        self.previous_drivers = set()
        self.input_candidate = None
        self.detected_input = ""

    def start(self):
        from nav_msgs.msg import Path
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node, NodeNameNonExistentError
        from rclpy.qos import QoSProfile, ReliabilityPolicy

        self.context = Context()
        self.context.init(args=[], domain_id=self.domain)
        self.node = Node("asurt_planner_activity", context=self.context, start_parameter_services=False)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.path_type = Path
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.missing_node_error = NodeNameNonExistentError
        self.thread = Thread(target=self.executor.spin, name="asurt-planner-activity", daemon=True)
        self.thread.start()

    def publishers(self, topic):
        return tuple(bytes(info.endpoint_gid) for info in self.node.get_publishers_info_by_topic(topic)
                     if info.topic_type == "nav_msgs/msg/Path")

    def controller_input(self, module, *, running):
        """Observe a newly launched controller before routing its reference."""
        if self.controller == module and self.detected_input:
            return self.detected_input
        if self.node is None:
            self.start()
        drivers = [info for info in self.node.get_publishers_info_by_topic("/drive")
                   if info.topic_type == "ackermann_msgs/msg/AckermannDriveStamped"]
        if self.controller != module:
            self.controller = module
            self.detected_input = ""
            self.input_candidate = None
            self.previous_drivers = {bytes(info.endpoint_gid) for info in drivers}
        if not running:
            self.previous_drivers = {bytes(info.endpoint_gid) for info in drivers}
            self.input_candidate = None
            return ""
        candidate = self.find_controller_input(module, drivers)
        if candidate and candidate == self.input_candidate:
            self.detected_input = candidate[1]
        self.input_candidate = candidate
        return self.detected_input

    def find_controller_input(self, module, drivers):
        if len(drivers) != 1 or bytes(drivers[0].endpoint_gid) in self.previous_drivers:
            return None

        node = drivers[0].node_name, drivers[0].node_namespace
        if self.node.get_node_names_and_namespaces().count(node) != 1:
            return None
        try:
            subscriptions = self.node.get_subscriber_names_and_types_by_node(*node)
        except self.missing_node_error:
            return None
        paths = [topic for topic, types in subscriptions if "nav_msgs/msg/Path" in types]
        if len(paths) != 1:
            return None

        # Existing manually configured remaps can obscure the original input.
        topic = paths[0]
        arguments = module.arguments
        rules = [rule for flag, rule in zip(arguments, arguments[1:]) if flag in ("-r", "--remap")]
        rules.extend(arg.removeprefix("--remap=") for arg in arguments if arg.startswith("--remap="))
        sources = {rule.partition(":=")[0] for rule in rules if rule.partition(":=")[2] == topic}
        sources.update(source for source, target in module.input_topics if target == topic)
        if len(sources) > 1:
            return None
        native = next(iter(sources), topic)
        if native.startswith("/") and ":" not in native and native not in ("/drive", module.drive_topic):
            return bytes(drivers[0].endpoint_gid), native
        return None

    def receive(self, topic, path):
        valid = len(path.poses) >= 2 and all(isfinite(p.pose.position.x) and isfinite(p.pose.position.y)
                                             for p in path.poses)
        with self.lock:
            if topic not in self.subscriptions:
                return
            if valid:
                self.received[topic] = (time.monotonic(), self.publishers(topic), True)
            elif topic in self.received:
                stamp, publishers, _ = self.received[topic]
                self.received[topic] = (stamp, publishers, False)

    def select(self, topics):
        topics = set(topics)
        if self.node is None:
            if not topics:
                return ""
            self.start()

        with self.lock:
            for topic in self.subscriptions.keys() - topics:
                self.node.destroy_subscription(self.subscriptions.pop(topic))
                self.received.pop(topic, None)
            for topic in sorted(topics - self.subscriptions.keys()):
                self.subscriptions[topic] = self.node.create_subscription(
                    self.path_type, topic, partial(self.receive, topic), self.qos)
            received = tuple(self.received.items())

        # Keep observing the same source between valid samples. The relay holds
        # commands immediately when that source withdraws its path.
        now = time.monotonic()
        live = []
        recent = []
        for topic, (stamp, publishers, valid) in received:
            if now - stamp >= self.MAX_PATH_AGE:
                continue
            current = self.publishers(topic)
            if current:
                if len(current) != 1 or current != publishers:
                    return ""
                recent.append(topic)
                if valid:
                    live.append(topic)
        candidates = live or recent
        return candidates[0] if len(candidates) == 1 else ""

    def close(self):
        if self.executor is not None:
            self.executor.shutdown()
        if self.thread is not None:
            self.thread.join()
        if self.node is not None:
            self.node.destroy_node()
        if self.context is not None:
            self.context.try_shutdown()
        self.thread = self.executor = self.node = self.context = None
        self.subscriptions.clear()
        self.received.clear()


class ManagedModules:
    MAX_CONSECUTIVE_FAILURES = 4
    STABLE_SECONDS = 120

    def __init__(self, entries, processes, start, stop):
        self.entries = tuple(entries)
        self.processes = processes
        self.start = start
        self.stop = stop
        self.errors = {}
        self.retry_at = {}
        self.failures = {}
        self.restart_count = {}
        self.started_at = {}
        self.last_error = {}

    def reconfigure(self, entries):
        entries = tuple(entries)
        if entries == self.entries:
            return
        current = {module.name: module for module in entries}
        changed = set()
        for module in self.entries:
            latest = current.get(module.name)
            if latest and module.controller_relay and latest.controller_relay:
                latest = replace(latest, planner_topic=module.planner_topic)
            if latest != module or changed.intersection(module.dependencies):
                changed.add(module.name)
        for module in reversed(self.entries):
            name = module.name
            if name in changed:
                process = self.processes.pop(name, None)
                if process is not None:
                    self.stop(process)
                self.retry_at.pop(name, None)
                self.errors.pop(name, None)
                self.failures.pop(name, None)
                self.started_at.pop(name, None)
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
                self.failures.pop(name, None)
                self.started_at.pop(name, None)
            elif proc is not None:
                code = proc.poll()
                if code is not None:
                    self.failed(name, f"Exited {code}; see {name}.log", now)
                elif all(dep in healthy for dep in module.dependencies):
                    healthy.add(name)
                    if now - self.started_at.get(name, now) >= self.STABLE_SECONDS:
                        self.failures.pop(name, None)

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
            except (OSError, ValueError) as exc:
                self.failed(name, f"Launch failed: {exc}", now)
                continue
            healthy.add(name)
            self.errors.pop(name, None)
            self.started_at[name] = now

    def failed(self, name, error, now):
        self.last_error[name] = error
        self.restart_count[name] = self.restart_count.get(name, 0) + 1
        failures = self.failures[name] = self.failures.get(name, 0) + 1
        self.started_at.pop(name, None)
        if failures >= self.MAX_CONSECUTIVE_FAILURES:
            self.errors[name] = f"Crash loop: {error}. Turn Off and On to retry."
            self.retry_at[name] = float('inf')
        else:
            self.errors[name] = f"{error}; retry {failures}/{self.MAX_CONSECUTIVE_FAILURES} in 30s"
            self.retry_at[name] = now + 30

    def snapshot(self):
        return {
            module.name: {
                "group": self.processes[module.name].pid if module.name in self.processes else None,
                "error": self.errors.get(module.name),
                "last_error": self.last_error.get(module.name),
                "restart_count": self.restart_count.get(module.name, 0),
                "consecutive_failures": self.failures.get(module.name, 0),
                **({"path_topic": module.planner_topic} if module.planner_input_topic else {}),
            }
            for module in self.entries
        }
