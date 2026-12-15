"""Input contracts and read-only ROS source discovery for Module Settings."""

import ast
import json
import math
import os
from pathlib import Path
import re
import time


TOPIC = re.compile(r"/[a-zA-Z_][a-zA-Z0-9_]*(?:/[a-zA-Z_][a-zA-Z0-9_]*)*")
PARAMETER = re.compile(r"[A-Za-z_][A-Za-z0-9_.]*")
CHOICE = re.compile(r"[A-Za-z_][A-Za-z0-9_.-]*")
GRAPH_INTERNALS = {"/parameter_events", "/rosout", "/tf", "/tf_static"}
PLANNER_OUTPUT_PREFIX = "/asurt/planner_output"
MANAGED_TOPIC_PREFIXES = ("/asurt/control/", "/asurt/fs26/", PLANNER_OUTPUT_PREFIX + "/")
PREVIEW_PATH = "/planning/deep_learning/raw_path"
CONTROLLER_PREVIEWS = {PREVIEW_PATH, "/mpc/predicted_path", "/slam/path"}
CONE_PLANNERS = {"planning_classical", "planning_acceleration", "planning_skidpad", "planning_deep_learning"}
CONE_MODES = {"input_source": {
    "label": "Cone source",
    "choices": {
        "perception": "Perception landmarks (/perception_landmarks)",
        "map": "Global cones (/map/global_cones)",
        "auto": "Automatic",
    },
}}
LANDMARKS = "asurt_msgs/msg/LandmarkArray"
ODOMETRY = "nav_msgs/msg/Odometry"
PATH = "nav_msgs/msg/Path"
CLOCK = "rosgraph_msgs/msg/Clock"
MODE = "std_msgs/msg/Bool"
CLOUD = "sensor_msgs/msg/PointCloud2"
GOAL = "geometry_msgs/msg/PoseStamped"
BUILTIN_PUBLISHERS = {
    "/clock": CLOCK, "/odom": ODOMETRY, "/zed/zed_node/odom": ODOMETRY, "/zed/zed_node/pose": GOAL,
    "/slam/lidar/odom": ODOMETRY, "/slam/lidar/normalized_odom": ODOMETRY,
    "/sim/feedback/autonomous_mode": MODE, "/goal_pose": GOAL,
    "/velodyne_points": CLOUD, "/filtered_points": CLOUD,
    "/zed/zed_node/obj_det/objects": "zed_msgs/msg/ObjectsStamped",
    "/perception_landmarks": LANDMARKS, "/lidar/cones": LANDMARKS, "/map/global_cones": LANDMARKS,
    **{f"/planning/{planner}/path": PATH for planner in
       ("classical", "acceleration", "skidpad", "deep_learning", "goal_pose", "track_goal")},
}
INPUT_LABELS = {
    "/clock": "Simulation clock", "/odom": "Odometry", "/velodyne_points": "LiDAR point cloud",
    "/perception_landmarks": "Perception landmarks", "/map/global_cones": "Global cones",
    "/zed/zed_node/obj_det/objects": "ZED detections",
}
LANDMARK_FRAMES = {
    "/perception_landmarks": "base_link", "/lidar/cones": "velodyne", "/map/global_cones": "map",
}
CONE_INPUTS = {"/perception_landmarks": LANDMARKS, "/map/global_cones": LANDMARKS, "/odom": ODOMETRY}
BUILTIN_TOPICS = {name: CONE_INPUTS for name in CONE_PLANNERS}
BUILTIN_TOPICS.update({
    "zed2i": {"/clock": CLOCK, "/odom": ODOMETRY},
    "velodyne": {"/clock": CLOCK},
    "zed_converter": {"/zed/zed_node/obj_det/objects": "zed_msgs/msg/ObjectsStamped", "/slam/distance": "std_msgs/msg/Float32"},
    "lidar_cones": {"/velodyne_points": CLOUD},
    "slam_lidar": {"/velodyne_points": CLOUD},
    "slam_camera": {"/perception_landmarks": LANDMARKS, "/odom": ODOMETRY, "/slam/camera/map_id": "std_msgs/msg/String"},
    "slam_cone_map": {"/perception_landmarks": LANDMARKS, "/odom": ODOMETRY, "/zed/zed_node/path_map": PATH,
                      "/zed/zed_node/pose/status": "zed_msgs/msg/PosTrackStatus"},
    "slam_fusion": {"/perception_landmarks": LANDMARKS, "/lidar/cones": LANDMARKS, "/odom": ODOMETRY,
                    "/slam/lidar/normalized_odom": ODOMETRY},
    "slam_trajectory": {"/odom": ODOMETRY},
    "slam_fake": {"/clock": CLOCK},
    "slam_fake_slam": {"/clock": CLOCK},
    "planning_goal_pose": {"/goal_pose": GOAL, "/planning/classical/path": PATH, "/planning/goal_pose/cancel": MODE},
    "planning_track_goal": {"/map/global_cones": LANDMARKS, "/odom": ODOMETRY, "/goal_pose": GOAL,
                            "/slam/cone_map_status": "std_msgs/msg/String", "/planning/track_goal/cancel": MODE},
    "control_fs26_simple": {"/path": PATH},
    "control_fs26_adaptive": {"/path": PATH, "/zed/zed_node/odom": ODOMETRY},
    "control_pure_pursuit": {"/odom": ODOMETRY, "/sim/feedback/autonomous_mode": MODE, "/planning/goal_pose/path": PATH},
    "control_stanley": {"/odom": ODOMETRY, "/sim/feedback/autonomous_mode": MODE, "/planning/track_goal/path": PATH,
                        "/planning/track_goal/status": "std_msgs/msg/String"},
    "control_pure_pursuit_auto": {"/odom": ODOMETRY, "/sim/feedback/autonomous_mode": MODE},
    "control_stanley_auto": {"/odom": ODOMETRY, "/sim/feedback/autonomous_mode": MODE},
})


def public_input_topic(topic):
    return topic.removeprefix(PLANNER_OUTPUT_PREFIX) if topic.startswith(PLANNER_OUTPUT_PREFIX + "/") else topic


def topic_choices(source, kind, publishers, *, outputs=(), controller=False):
    """Offer topics with a compatible type, including bundled publishers while offline."""
    sources = dict(BUILTIN_PUBLISHERS, **publishers)
    if not re.fullmatch(r"\w+/msg/\w+", kind):
        kind = sources.get(source)
    if not kind:
        return ()
    frame = LANDMARK_FRAMES.get(source)
    compatible = (
        topic for topic, offered_type in sources.items()
        if offered_type == kind and topic != source and topic not in outputs and topic not in GRAPH_INTERNALS
        and not topic.startswith(MANAGED_TOPIC_PREFIXES)
        and not (controller and topic in CONTROLLER_PREVIEWS)
        and (not frame or LANDMARK_FRAMES.get(topic, frame) == frame)
    )
    return tuple(sorted(compatible, key=lambda topic: (topic not in publishers, topic)))


def validate_modes(modes):
    if not isinstance(modes, dict):
        raise ValueError("Input modes must be an object.")
    for parameter, mode in modes.items():
        if not PARAMETER.fullmatch(parameter) or not isinstance(mode, dict):
            raise ValueError(f"Invalid input mode parameter: {parameter}")
        label, choices = mode.get("label"), mode.get("choices")
        if not isinstance(label, str) or not label.strip() or not isinstance(choices, dict) or not choices:
            raise ValueError(f"Input mode {parameter} needs a label and choices.")
        if any(not CHOICE.fullmatch(choice) or not isinstance(text, str) or not text.strip()
               or text == "Use module default"
               for choice, text in choices.items()) or len(set(choices.values())) != len(choices):
            raise ValueError(f"Invalid or duplicate choices for input mode {parameter}.")
    return modes


def capabilities(stock, settings):
    imported = settings.get("standalone") or settings.get("github") or settings.get("zip")
    modes = {} if imported or stock not in CONE_PLANNERS else CONE_MODES
    return dict(validate_modes(settings.get("input_modes", {})), **modes)


def read_metadata(folder):
    file = Path(folder) / "asurt-module.json"
    if not file.is_file():
        return {}, {}
    data = json.loads(file.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        return {}, {}
    topics = data.get("input_topics", {})
    if not isinstance(topics, dict) or any(
            not TOPIC.fullmatch(topic) or not isinstance(kind, str)
            or not re.fullmatch(r"\w+/msg/\w+", kind) for topic, kind in topics.items()):
        raise ValueError("Module input_topics must map absolute subscriptions to ROS message types.")
    return topics, validate_modes(data.get("input_modes", {}))


def selections(settings, stock=None):
    modes = capabilities(stock, settings)
    selected = settings.get("input_settings", {})
    if not isinstance(selected, dict):
        raise ValueError("Input settings must be an object.")
    parameters, topics = selected.get("modes", {}), selected.get("topics", {})
    if not isinstance(parameters, dict) or not isinstance(topics, dict):
        raise ValueError("Input modes and topic overrides must be objects.")
    for parameter, choice in parameters.items():
        if not isinstance(choice, str) or parameter not in modes or choice not in modes[parameter]["choices"]:
            raise ValueError(f"Choose a supported input mode for {parameter}.")
    remaps = {}
    for source, target in topics.items():
        if not isinstance(target, str) or not TOPIC.fullmatch(source) or not TOPIC.fullmatch(target):
            raise ValueError("Input topic overrides require absolute ROS topic names.")
        if source == settings.get("topic") or source == settings.get("drive_topic"):
            raise ValueError(f"{source} is a module output. Choose a subscription to remap.")
        target = public_input_topic(target)
        if source.startswith(MANAGED_TOPIC_PREFIXES) or target.startswith(MANAGED_TOPIC_PREFIXES):
            raise ValueError("Choose a public ROS topic for the module input.")
        if target == PREVIEW_PATH and (settings.get("drive_topic") or str(settings.get("group", "")).casefold() == "control"):
            raise ValueError("Choose a validated path topic for the controller input.")
        remaps[source] = target
    return parameters, remaps


def symbol(node):
    if isinstance(node, ast.Name):
        return node.id
    if isinstance(node, ast.Attribute):
        return f"{symbol(node.value)}.{node.attr}"
    return ""


def literal(node):
    return node.value if isinstance(node, ast.Constant) and isinstance(node.value, str) else ""


def python_topics(source):
    tree = ast.parse(source)
    bindings, defaults, types = {}, {}, {}
    for node in ast.walk(tree):
        if isinstance(node, ast.ImportFrom) and node.module and node.module.endswith(".msg"):
            for item in node.names:
                types[item.asname or item.name] = f"{node.module.replace('.', '/')}/{item.name}"
        if isinstance(node, (ast.Assign, ast.AnnAssign)) and node.value is not None:
            for target in node.targets if isinstance(node, ast.Assign) else (node.target,):
                if name := symbol(target):
                    bindings.setdefault(name, []).append(node.value)
        if isinstance(node, ast.Call) and symbol(node.func).endswith(".declare_parameter") and len(node.args) >= 2:
            defaults[literal(node.args[0])] = node.args[1]
        if isinstance(node, ast.Tuple) and len(node.elts) == 2 and TOPIC.fullmatch(literal(node.elts[1])):
            defaults.setdefault(literal(node.elts[0]), node.elts[1])
        if isinstance(node, ast.Dict):
            for key, value in zip(node.keys, node.values):
                if TOPIC.fullmatch(literal(value)):
                    defaults.setdefault(literal(key), value)

    def topic(node, depth=0):
        if depth >= 7:
            return ""
        if value := literal(node):
            return value
        if isinstance(node, ast.Attribute) and node.attr == "value":
            return topic(node.value, depth + 1)
        if isinstance(node, ast.Call) and node.args:
            name = symbol(node.func)
            if name in {"str", "p"} or name.endswith((".get_parameter", ".declare_parameter")):
                value = node.args[0] if name == "str" else defaults.get(literal(node.args[0]))
                return topic(value, depth + 1)
        if isinstance(node, ast.Subscript) and (key := literal(node.slice)):
            return topic(defaults.get(key), depth + 1)
        values = {topic(value, depth + 1) for value in bindings.get(symbol(node), ())}
        return next(iter(values)) if len(values) == 1 else ""

    def parameter_name(node, depth=0):
        if depth >= 5:
            return ""
        if isinstance(node, ast.Attribute) and node.attr == "value":
            return parameter_name(node.value, depth + 1)
        if isinstance(node, ast.Call) and node.args:
            function = symbol(node.func)
            if function == "str":
                return parameter_name(node.args[0], depth + 1)
            if function == "p" or function.endswith((".get_parameter", ".declare_parameter")):
                return literal(node.args[0])
        nodes = bindings.get(symbol(node), ())
        return parameter_name(nodes[0], depth + 1) if len(nodes) == 1 else ""

    inputs = {}
    outputs = {}
    modes = {}
    for node in ast.walk(tree):
        if isinstance(node, ast.If) and isinstance(node.test, ast.Compare) and len(node.test.ops) == 1:
            test = node.test
            collection = test.comparators[0]
            if (isinstance(test.ops[0], ast.NotIn) and isinstance(collection, (ast.Tuple, ast.List, ast.Set))
                    and any(isinstance(statement, ast.Raise) for statement in node.body)):
                key = parameter_name(test.left)
                values = [literal(value) for value in collection.elts]
                if (key and (key.endswith("_source") or key == "input_mode") and PARAMETER.fullmatch(key)
                        and values and all(CHOICE.fullmatch(value) for value in values)):
                    modes[key] = {"label": key.replace("_", " ").title(),
                                  "choices": {value: value.replace("_", " ").title() for value in values}}
        if not isinstance(node, ast.Call):
            continue
        function = symbol(node.func)
        if function.endswith((".create_subscription", ".create_publisher")):
            named = {item.arg: item.value for item in node.keywords}
            kind = node.args[0] if node.args else named.get("msg_type")
            address = node.args[1] if len(node.args) >= 2 else named.get("topic")
        elif function.endswith(".Subscriber") and len(node.args) >= 3:
            kind, address = node.args[1:3]
        else:
            continue
        value = topic(address)
        if TOPIC.fullmatch(value):
            found = outputs if function.endswith(".create_publisher") else inputs
            found[value] = types.get(symbol(kind), symbol(kind))
    return inputs, modes, outputs


CPP_TOPIC = re.compile(r'create_(subscription|publisher)\s*<\s*([\w:]+)\s*>\s*\(\s*(?:"(/[^"\s]+)"|(\w+))\s*,')
CPP_NODE_TOPIC = re.compile(r'\b(\w+)\s*=\s*topics\.value\(\s*"(\w+)"\s*,\s*"(/[^"\s]+)"\s*\)')
SKIP = {"build", "install", "log", "test", "tests", "examples", "third_party", "vendor", "__pycache__"}


def planner_subscription(inputs):
    paths = [topic for topic, kind in inputs.items() if kind == PATH and TOPIC.fullmatch(topic)]
    return paths[0] if len(paths) == 1 else ""


def output_defaults(outputs):
    """Use only unambiguous outputs. The drive topic is the node's original name."""
    commands = [name for name, kind in outputs.items() if kind == "ackermann_msgs/msg/AckermannDriveStamped"]
    drive = commands[0] if len(commands) == 1 else ""
    primary = next(iter(outputs)) if len(outputs) == 1 else ""
    return ("/drive" if primary and primary == drive else primary), drive


def executable_package(binary):
    executable = Path(binary).expanduser()
    for candidate in (executable, executable.resolve()):
        for directory in candidate.parents[:7]:
            for package in (directory, directory / "share" / candidate.parent.name):
                if (package / "package.xml").is_file():
                    return package
    return None


def executable_setup(binary):
    return next((parent / "local_setup.bash" for parent in Path(binary).expanduser().parents
                 if (parent / "local_setup.bash").is_file()), None)


def scan_topics(folder):
    """Scan topic declarations without importing or executing module code."""
    explicit_inputs, explicit_modes = read_metadata(folder)
    inputs, modes, outputs = {}, {}, {}
    try:
        configured_topics = json.loads((folder / "config/nodes.json").read_text(encoding="utf-8")).get("topics", {})
    except (OSError, ValueError, AttributeError):
        configured_topics = {}
    if not isinstance(configured_topics, dict):
        configured_topics = {}
    visited, inspected = 0, 0
    for root, dirs, names in os.walk(folder):
        dirs[:] = sorted(name for name in dirs if name not in SKIP and not name.startswith("."))
        visited += 1
        if visited > 120:
            break
        for name in sorted(names):
            if not name.endswith((".py", ".cpp", ".hpp", ".cc", ".cxx")) or name.startswith("test_"):
                continue
            inspected += 1
            if inspected > 200:
                break
            path = Path(root) / name
            try:
                if path.is_symlink() or path.stat().st_size > 256_000:
                    continue
                data = path.read_text(encoding="utf-8")
                if path.suffix == ".py":
                    found, parameters, published = python_topics(data)
                    modes.update(parameters)
                else:
                    data = re.sub(r"/\*.*?\*/|//[^\n]*", "", data, flags=re.DOTALL)
                    resolved = {}
                    if '"nodes.json"' in data:
                        for variable, key, default in CPP_NODE_TOPIC.findall(data):
                            topic = configured_topics.get(key, default)
                            if isinstance(topic, str) and TOPIC.fullmatch(topic):
                                resolved.setdefault(variable, set()).add(topic)
                    found, published = {}, {}
                    for operation, kind, literal_topic, variable in CPP_TOPIC.findall(data):
                        candidates = resolved.get(variable, ())
                        topic = literal_topic or (next(iter(candidates)) if len(candidates) == 1 else "")
                        if TOPIC.fullmatch(topic):
                            topics = published if operation == "publisher" else found
                            topics[topic] = kind.replace("::", "/")
            except (OSError, SyntaxError, UnicodeError, ValueError, RecursionError):
                continue
            for topic, kind in found.items():
                if topic not in GRAPH_INTERNALS:
                    inputs.setdefault(topic, kind)
            for topic, kind in published.items():
                if topic not in GRAPH_INTERNALS:
                    outputs.setdefault(topic, set()).add(kind)
        if inspected > 200:
            break
    return ({**{name: kind for name, kind in inputs.items() if name not in outputs}, **explicit_inputs},
            dict(modes, **explicit_modes),
            {name: next(iter(kinds)) for name, kinds in outputs.items() if len(kinds) == 1})


def scan_inputs(folder):
    inputs, modes, _ = scan_topics(folder)
    return inputs, modes


def live_inputs(output, drive, domain, *, routed_drive=""):
    """Read the graph only when one node owns a registered module output."""
    from rclpy.context import Context
    from rclpy.node import Node, NodeNameNonExistentError

    context = Context()
    context.init(args=[], domain_id=domain)
    node = None
    try:
        node = Node(f"asurt_input_scan_{os.getpid()}", context=context, start_parameter_services=False)
        stop = time.monotonic() + 1.2
        subscriptions = {}
        while True:
            owners = set()
            for topic in dict.fromkeys(filter(None, (output, routed_drive, drive))):
                owners = {(item.node_name, item.node_namespace) for item in node.get_publishers_info_by_topic(topic)
                          if item.node_name not in ("", "asurt_controller_relay") and item.node_namespace.startswith("/")}
                if owners:
                    break
            subscriptions = {}
            if len(owners) == 1:
                owner = owners.pop()
                if node.get_node_names_and_namespaces().count(owner) == 1:
                    try:
                        owned_outputs = dict(node.get_publisher_names_and_types_by_node(*owner))
                        subscriptions = {name: kinds[0] for name, kinds in node.get_subscriber_names_and_types_by_node(*owner)
                                         if len(kinds) == 1 and name not in GRAPH_INTERNALS
                                         and name not in owned_outputs
                                         and not name.startswith(MANAGED_TOPIC_PREFIXES)}
                    except NodeNameNonExistentError:
                        pass
            if time.monotonic() >= stop:
                break
            time.sleep(.08)
        publishers = {name: kinds[0] for name, kinds in node.get_topic_names_and_types()
                      if len(kinds) == 1 and node.count_publishers(name)}
        return subscriptions, publishers
    finally:
        if node is not None:
            node.destroy_node()
        context.try_shutdown()


def message_stamp(message):
    stamp = getattr(getattr(message, 'header', None), 'stamp', None)
    if stamp is None:
        stamp = getattr(message, 'clock', None)
    if stamp is None:
        return None
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class TopicSample:
    """Reception rates use a monotonic clock; source rewinds are separate."""
    def __init__(self):
        self.count = 0
        self.first = self.last = self.stamp = None
        self.rewinds = 0
        self.frame = None
        self.path_valid = None
        self.status = None

    def receive(self, message, now):
        self.count += 1
        if self.first is None:
            self.first = now
        self.last = now
        stamp = message_stamp(message)
        if stamp is not None:
            if self.stamp is not None and stamp < self.stamp:
                self.rewinds += 1
            self.stamp = stamp
        self.frame = getattr(getattr(message, 'header', None), 'frame_id', None)
        if hasattr(message, 'poses') and all(hasattr(p, 'pose') for p in message.poses):
            self.path_valid = (len(message.poses) >= 2 and all(
                math.isfinite(p.pose.position.x) and math.isfinite(p.pose.position.y)
                for p in message.poses) and self.frame == 'map')
        data = getattr(message, 'data', None)
        if isinstance(data, str) and len(data) <= 65536:
            try:
                value = json.loads(data)
                if isinstance(value, dict):
                    self.status = {key: value[key] for key in ('state', 'reason', 'valid', 'inference_ms', 'model_error')
                                   if key in value}
            except ValueError:
                pass

    def report(self, now):
        duration = self.last - self.first if self.count >= 2 else 0
        return {'messages': self.count, 'hz': round((self.count - 1) / duration, 2) if duration > 0 else None,
                'age_s': round(now - self.last, 3) if self.last is not None else None,
                'stamp_ns': self.stamp, 'stamp_rewinds': self.rewinds, 'frame': self.frame,
                'map_path_valid': self.path_valid, 'diagnostic': self.status}


def sample_module(output, drive, domain, inputs, *, duration=4.0):
    """Read-only, bounded graph and data inspection in the active session domain.

    No topic remaps, new publishers, controller commands or ROS daemon needed.
    A quiet topic is not proof of failure (some topics are event driven).
    """
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rosidl_runtime_py.utilities import get_message
    context = Context()
    context.init(args=[], domain_id=domain)
    node = None
    executor = None
    try:
        node = Node(f'asurt_module_probe_{os.getpid()}', context=context, start_parameter_services=False)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        wall_start, monotonic_start = time.time(), time.monotonic()
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        graph = dict(node.get_topic_names_and_types())
        wanted = {'/clock': CLOCK, '/odom': ODOMETRY, **inputs}
        owners = set()
        for topic in filter(None, (output, drive)):
            wanted.setdefault(topic, BUILTIN_PUBLISHERS.get(topic))
            owners.update((p.node_name, p.node_namespace) for p in node.get_publishers_info_by_topic(topic)
                          if p.node_name not in ('asurt_controller_relay', 'asurt_planner_path_buffer'))
        if len(owners) == 1:
            owner = next(iter(owners))
            try:
                for topic, kinds in node.get_subscriber_names_and_types_by_node(*owner):
                    if topic not in GRAPH_INTERNALS and len(kinds) == 1:
                        wanted.setdefault(topic, kinds[0])
                for topic, kinds in node.get_publisher_names_and_types_by_node(*owner):
                    if topic not in GRAPH_INTERNALS and len(kinds) == 1 and (topic.endswith('status') or 'inference_ms' in topic):
                        wanted.setdefault(topic, kinds[0])
            except Exception:
                pass  # process may have exited during discovery
        qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        samples, metadata = {}, {}
        subscriptions = []
        for topic, expected in list(wanted.items())[:20]:
            kinds = graph.get(topic, [])
            publishers = node.get_publishers_info_by_topic(topic)
            info = metadata[topic] = {'expected_type': expected, 'types': kinds,
                                      'publishers': [p.node_namespace.rstrip('/') + '/' + p.node_name for p in publishers]}
            if len(kinds) != 1 or (expected and expected != kinds[0]):
                continue
            try:
                sample = samples[topic] = TopicSample()
                subscriptions.append(node.create_subscription(get_message(kinds[0]), topic,
                    lambda msg, sample=sample: sample.receive(msg, time.monotonic()), qos))
            except (ImportError, AttributeError, ValueError, RuntimeError) as exc:
                info['error'] = str(exc)
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.1)
        now = time.monotonic()
        clock = samples.get('/clock', TopicSample()).stamp
        for topic, info in metadata.items():
            info.update(samples.get(topic, TopicSample()).report(now))
            if clock is not None and info['stamp_ns'] is not None:
                info['stamp_age_vs_clock_s'] = round((clock - info['stamp_ns']) / 1e9, 3)
            info['multiple_publishers'] = len(info['publishers']) > 1
        return {'domain': domain, 'owners': sorted(owners), 'topics': metadata,
                'wall_clock_offset_change_s': round((time.time()-wall_start)-(now-monotonic_start), 3)}
    finally:
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        context.try_shutdown()


if __name__ == '__main__':
    import sys
    request = json.loads(sys.argv[1])
    print(json.dumps(sample_module(**request), indent=2))
