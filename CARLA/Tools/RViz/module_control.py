"""Shared module registry, persistent switches, and bounded ROS process control.

Each registered executable is owned by its node, not by CARLA. Only exact
user-owned executable paths from the registry may receive a stop signal.
"""
from dataclasses import dataclass, replace
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import signal
import tempfile
import time

import module_inputs

HERE = Path(__file__).resolve().parent
ROOT = Path(os.environ.get("ASURT_ROOT", HERE.parent.parent))
WORKSPACE = ROOT / "Simulation/Systems/Perception/Workspace/autonomy_integration"
REGISTRY = HERE / "modules.conf"
CONFIG = Path(os.environ.get("XDG_CONFIG_HOME", str(Path.home() / ".config"))) / "asurt"
STATE = CONFIG / "modules.json"
STATE_LOCK = CONFIG / "modules.lock"
SOURCES = CONFIG / "module-sources.json"
RESERVED = {"server", "bridge", "driving", "viewer-inhibitor", "lap-counter"}
# The existing ID keeps saved switches and local builds when renamed to FakeMAP.
FAKE_PROVIDERS = ("slam_fake_slam", "slam_fake")
AUTONOMOUS_CONTROLLERS = ("control_pure_pursuit_auto", "control_stanley_auto")
DRIVE_CONTROLLERS = (*AUTONOMOUS_CONTROLLERS, "control_pure_pursuit", "control_stanley",
                     "control_fs26_simple", "control_fs26_adaptive", "control_team_mpc")
MANUAL_PLANNERS = {"planning_goal_pose", "planning_track_goal"}
PREVIEW_PATHS = {"/planning/deep_learning/raw_path"}
CONTROL_REFERENCE_TOPIC = "/asurt/control/reference_path"
CONTROL_COMMAND_TOPIC = "/asurt/control/controller_command"


def mpc_model_arguments(binary, arguments):
    executable = Path(binary)
    if executable.parts[-3:] != ("lib", "mpc_controller", "mpc_controller_node"):
        return ()
    if any(arg == "--params-file" or arg.startswith("--params-file=")
           or re.search(r"(?:^|:)model_path:=", arg) for arg in arguments):
        return ()
    original = executable.parents[2] / "share/mpc_controller/config/model.json"
    try:
        model = json.loads(original.read_text(encoding="utf-8"))
        if not isinstance(model, dict) or model.get("wheelbase") != 1.575:
            return ()
        if b"model_path\0" not in executable.read_bytes():
            return ()
        model["wheelbase"] = 1.530
        contents = (json.dumps(model, indent=2) + "\n").encode("utf-8")
        cache = Path(os.environ.get("XDG_CACHE_HOME", str(Path.home() / ".cache"))) / "asurt/mpc"
        target = cache / (hashlib.sha256(contents).hexdigest() + ".json")
        if not target.is_file():
            cache.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(dir=cache, delete=False) as temporary:
                temporary.write(contents)
            try:
                os.replace(temporary.name, target)
            finally:
                Path(temporary.name).unlink(missing_ok=True)
        return ("--ros-args", "-p", f"model_path:={json.dumps(str(target))}", "--")
    except (OSError, ValueError):
        return ()


@dataclass(frozen=True)
class Module:
    name: str
    binary: str
    script: Path
    topic: str
    dependency: str
    group: str
    label: str
    default_enabled: bool
    setup: str = ""
    local: bool = False
    arguments: tuple = ()
    revision: int = 0
    retired: bool = False
    bundled_id: str = ""
    drive_topic: str = ""
    planner_input_topic: str = ""
    planner_topic: str = ""
    controller_relay: bool = False
    input_parameters: tuple = ()
    input_topics: tuple = ()
    imported: bool = False
    entrypoint_kind: str = "executable"
    dependency_profile: str = "default"

    @property
    def stock_id(self):
        return self.bundled_id or self.name

    @property
    def drives_vehicle(self):
        return bool(self.drive_topic) or self.stock_id in DRIVE_CONTROLLERS

    @property
    def dependencies(self):
        return () if self.dependency == "-" else tuple(self.dependency.split(","))

    def command(self):
        arguments = self.arguments
        auto_clock = self.imported and self.local and self.group.casefold() in (
            "pathplanning", "path planning", "planning", "planner", "control")
        explicit_clock = any(re.search(r"(?:^|:)use_sim_time:=", arg) for arg in arguments)
        explicit_clock = explicit_clock or "use_sim_time" in dict(self.input_parameters)
        if auto_clock and not explicit_clock:
            # Defaults precede user arguments, including optional parameter files.
            arguments = (("use_sim_time:=true",) if self.entrypoint_kind == "launch" else
                         ("--ros-args", "-p", "use_sim_time:=true", "--")) + arguments
        if self.entrypoint_kind == "launch":
            # Launch descriptions configure their own nodes. CLI ROS node remaps cannot
            # be passed to ros2 launch, particularly the mandatory drive relay remaps.
            return ["bash", str(HERE / "module-entry.sh"), self.setup, self.binary,
                    "@ros-launch", *arguments]
        remaps = dict(self.input_topics)
        environment = []
        if self.script and self.stock_id in ("control_fs26_simple", "control_fs26_adaptive"):
            for topic, variable in (("/path", "ASURT_FS26_PATH_INPUT"), ("/zed/zed_node/odom", "ASURT_FS26_ODOM_INPUT")):
                if topic in remaps:
                    environment.append(f"{variable}={remaps.pop(topic)}")
        if remaps:
            arguments = ("--ros-args", *(flag for source, target in remaps.items()
                                         for flag in ("-r", f"{source}:={target}")), "--", *arguments)
        if self.input_parameters:
            arguments += ("--ros-args", *(flag for name, value in self.input_parameters
                                          for flag in ("-p", f"{name}:={json.dumps(value)}")), "--")
        prefix = ["env", *environment] if environment else []
        if (self.local or self.stock_id == "control_team_mpc") and self.drives_vehicle:
            arguments += mpc_model_arguments(self.binary, arguments)
        if self.controller_relay:
            arguments = ("--ros-args", "-r", f"{self.planner_input_topic}:={CONTROL_REFERENCE_TOPIC}",
                         "-r", f"{self.drive_topic or '/drive'}:={CONTROL_COMMAND_TOPIC}", "--", *arguments)
        elif self.planner_input_topic and self.planner_topic:
            # ROS applies the first matching rule. An explicit selection takes priority
            # over any remap already supplied in the module's command arguments.
            arguments = ("--ros-args", "-r", f"{self.planner_input_topic}:={self.planner_topic}", "--", *arguments)
        if not self.controller_relay and self.drive_topic and self.drive_topic != "/drive":
            arguments += ("--ros-args", "-r", f"{self.drive_topic}:=/drive")
        if not self.local:
            return [*prefix, "bash", str(self.script), *arguments]
        return [*prefix, "bash", str(HERE / "module-entry.sh"), self.setup, self.binary,
                str(self.script or ""), *arguments]


def shipped_modules(*, include_retired=False):
    """Validate the whole registry before performing a potentially live action."""
    result = []
    seen = set()
    topics = set()
    for raw in REGISTRY.read_text(encoding="utf-8").splitlines():
        raw = raw.strip()
        if not raw or raw.startswith("#"):
            continue
        fields = raw.split("|")
        if len(fields) not in (5, 8):
            raise ValueError(f"Expected 8 module fields: {raw}")
        name, binary, script, topic, dependency = fields[:5]
        group, label, default = (fields[5:] if len(fields) == 8
                                 else ("Perception", name, "off"))
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", name) or name in seen or name in RESERVED:
            raise ValueError(f"Invalid or duplicate module name: {name}")
        if any(not part or Path(part).is_absolute() or ".." in Path(part).parts
               for part in (binary, script)):
            raise ValueError(f"Invalid path for module {name}")
        if topic in topics or not re.fullmatch(r"/[a-zA-Z0-9_/]+", topic):
            raise ValueError(f"Invalid or duplicated topic for module {name}: {topic}")
        dependencies = [] if dependency == "-" else dependency.split(",")
        for dep in dependencies:
            if dep not in seen:
                raise ValueError(f"Dependency {dep} must be registered before {name}")
        if not group.strip() or not label.strip() or default not in ("on", "off", "retired"):
            raise ValueError(f"Invalid UI/default values for module {name}")
        full_script = ROOT / script
        if (os.environ.get("ASURT_PORTABLE") and Path(script).is_relative_to("tools")
                and (ROOT / "libexec/asurt-stock-tools").is_dir()):
            full_script = ROOT / "libexec/asurt-stock-tools" / Path(script).relative_to("tools")
        if not full_script.is_file():
            raise FileNotFoundError(f"Module {name} launcher missing: {full_script}")
        # Root-relative installed entrypoints allow modules in independent
        # SLAM/Control/Planning workspaces without moving their source files.
        executable = (ROOT / binary[5:] if binary.startswith("root/")
                      else WORKSPACE / "install" / binary)
        mpc = name == "control_team_mpc"
        result.append(Module(
            name, str(executable), full_script, topic,
            dependency, group.strip(), label.strip(), default == "on", retired=default == "retired",
            drive_topic="/drive" if mpc else "",
            planner_input_topic="/planning/classical/path" if mpc else "",
        ))
        seen.add(name)
        topics.add(topic)
    return result if include_retired else [module for module in result if not module.retired]


def module_sources(path=None):
    try:
        return json.loads((path or SOURCES).read_text(encoding="utf-8"))
    except FileNotFoundError:
        return {}


def local_path(value, label, validate):
    path = Path(value).expanduser()
    if not path.is_absolute() or (validate and not path.is_file()):
        raise ValueError(f"Choose an absolute path to an existing {label}: {path}")
    return str(path)


def definitions(sources=None, *, validate=False):
    sources = module_sources() if sources is None else sources
    if not isinstance(sources, dict):
        raise ValueError("Module settings must be a JSON object.")
    shipped = {m.name: m for m in shipped_modules(include_retired=True)}
    modules = shipped.copy()
    hidden = {name for name, module in shipped.items() if module.retired}
    aliases = {}
    for name, settings in sources.items():
        if not re.fullmatch(r"[a-zA-Z0-9_-]+", name) or name in RESERVED or not isinstance(settings, dict):
            raise ValueError(f"Invalid module ID: {name}")
        original = settings.get("bundled_id")
        if original is not None:
            if (not isinstance(original, str) or original not in shipped or name in shipped
                    or original in sources or original in aliases):
                raise ValueError(f"Invalid bundled module alias: {name}")
            aliases[original] = name
            modules.pop(original)
            hidden.discard(original)
    for name, settings in sources.items():
        if settings.get("hidden") is True:
            if name not in shipped:
                raise ValueError(f"Unknown bundled module: {name}")
            hidden.add(name)
            continue
        base = shipped.get(settings.get("bundled_id", name))
        override = settings.get("binary")
        imported = settings.get("github") or settings.get("zip")
        manual = settings.get("manual_runtime")
        if manual is not None and (imported or not isinstance(manual, dict)):
            raise ValueError("Invalid manual module runtime; do not mix imported and manual builds.")
        runtime = imported.get("runtime", {}) if isinstance(imported, dict) else (manual or {})
        if not isinstance(runtime, dict):
            raise ValueError("Invalid imported module runtime settings.")
        entrypoint_kind = runtime.get("entrypoint_kind", "executable")
        dependency_profile = runtime.get("dependency_profile", "default")
        if entrypoint_kind not in ("executable", "launch") or dependency_profile not in ("default", "cpu", "gpu"):
            raise ValueError("Invalid imported module entrypoint or dependency profile.")
        if override:
            binary = local_path(override, "launch file" if entrypoint_kind == "launch" else "executable", validate)
            if validate and entrypoint_kind == "executable" and not os.access(binary, os.X_OK):
                raise ValueError(f"File is not executable: {binary}")
        elif base:
            binary = base.binary
        else:
            raise ValueError("Choose a local executable for the custom module.")
        setup = settings.get("setup", "")
        setup = local_path(setup, "ROS setup script", validate) if setup else ""
        if manual:
            if not override or runtime.get("binary") != binary or runtime.get("base_setup", "") != setup:
                raise ValueError("The selected executable/setup does not match its private runtime. Review dependencies again.")
            setup = local_path(runtime.get("setup", ""), "private runtime setup", validate)
        edited = settings.get("edited", False) or base is None
        if edited:
            label, group, topic = (settings[key].strip() for key in ("label", "group", "topic"))
            depends = tuple(value.strip() for value in settings.get("dependencies", "").split(",") if value.strip())
        else:
            label, group, topic, depends = base.label, base.group, base.topic, base.dependencies
        drive_topic = settings.get("drive_topic", "").strip() or ("/drive" if override and topic == "/drive" else "")
        if base and base.stock_id == "control_team_mpc" and not override:
            drive_topic = base.drive_topic
        if drive_topic and ((not override and group.casefold() != "control")
                            or not module_inputs.TOPIC.fullmatch(drive_topic)):
            raise ValueError("Choose an absolute ROS drive output for the controller.")
        planner_input = settings.get("planner_input_topic", "")
        if base and base.stock_id == "control_team_mpc" and not override:
            planner_input = base.planner_input_topic
        if not isinstance(planner_input, str):
            raise ValueError("The planner input must be a ROS topic.")
        planner_input = planner_input.strip()
        if not planner_input and override and (drive_topic or (base and base.drives_vehicle)):
            detected = settings.get("detected_planner_input", "")
            if (isinstance(detected, str) and module_inputs.TOPIC.fullmatch(detected)
                    and detected not in ("/drive", drive_topic)):
                planner_input = detected
        if planner_input and ((not override and not (base and base.stock_id == "control_team_mpc")) or not (drive_topic or (base and base.drives_vehicle))
                              or planner_input in ("/drive", drive_topic)
                              or not re.fullmatch(r"/[a-zA-Z0-9_/]+", planner_input)):
            raise ValueError("Enter a separate absolute planner input topic for the local controller.")
        if not label or not group or (topic and not re.fullmatch(r"/[a-zA-Z0-9_/]+", topic)):
            raise ValueError("Modules need a name, a group, and an absolute ROS topic when specified.")
        if not topic and not drive_topic:
            raise ValueError("Enter the module's ROS topic or its controller command output.")
        standalone = imported or settings.get("standalone")
        arguments = settings.get("arguments", []) if edited or standalone else []
        if not isinstance(arguments, list) or not all(isinstance(arg, str) for arg in arguments):
            raise ValueError("Module arguments must be a list of strings.")
        script = base.script if base and not standalone else None
        parameters, inputs = module_inputs.selections(dict(settings, topic=topic, group=group, drive_topic=drive_topic),
                                                     base.name if base else None)
        if entrypoint_kind == "launch":
            launch_suffixes = (".launch.py", "_launch.py", ".launch.xml", "_launch.xml",
                               ".launch.yaml", "_launch.yaml", ".launch.yml", "_launch.yml")
            if not override or not setup or not binary.endswith(launch_suffixes):
                raise ValueError("Choose an installed ROS launch file with its workspace setup script.")
            if drive_topic or (base and base.drives_vehicle) or group.casefold() == "control":
                raise ValueError("Controller imports require an executable so drive safety remaps can be applied.")
            if parameters or inputs or any(not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*:=.*", arg) for arg in arguments):
                raise ValueError("Launch imports require launch arguments (name:=value), without node remaps or input modes.")
            if group.casefold() in ("pathplanning", "path planning", "planning", "planner") and runtime.get("launch_sim_time") is not True:
                raise ValueError("Planner launch files must declare and forward the use_sim_time launch argument.")
        if base and base.name == "zed2i" and (model := settings.get("yolo_model_path")):
            parameters = dict(parameters, yolo_model_path=local_path(model, "ONNX model", validate=False))
        modules[name] = Module(name, binary, script, topic, ",".join(depends) or "-",
                               group, label, base.default_enabled if base else False,
                               setup, bool(override), tuple(arguments), settings.get("revision", 0),
                               bundled_id=base.name if base and name != base.name else "",
                               drive_topic=drive_topic, planner_input_topic=planner_input,
                               input_parameters=tuple(sorted(parameters.items())), input_topics=tuple(sorted(inputs.items())),
                               imported=bool(imported or settings.get("manual_custom")), entrypoint_kind=entrypoint_kind,
                               dependency_profile=dependency_profile)
        hidden.discard(name)
    producers = {module.topic: module.name for module in modules.values() if module.topic}
    for name, module in modules.items():
        dependencies = list(module.dependencies)
        input_topics = dict(module.input_topics)
        mode = dict(module.input_parameters).get("input_source")
        if module.script and module.stock_id in module_inputs.CONE_PLANNERS and mode:
            baseline = shipped[module.stock_id].dependencies
            dependencies = [dep for dep in dependencies if dep not in baseline]
            required = {"map": "slam_cone_map", "perception": "zed_converter"}.get(mode)
            if required and required not in dependencies:
                dependencies.append(required)
        remapped_producers = {producers[topic] for topic, target in input_topics.items()
                              if topic in producers and topic != target}
        mapped = tuple(aliases.get(dependency, dependency) for dependency in dependencies
                       if aliases.get(dependency, dependency) not in remapped_producers)
        if mapped != module.dependencies:
            modules[name] = replace(module, dependency=",".join(mapped) or "-")
    dependencies = [dependency for module in modules.values() if module.local
                    for dependency in module.dependencies]
    while dependencies:
        dependency = dependencies.pop()
        if (dependency in hidden and modules[dependency].retired
                and not sources.get(dependency, {}).get("hidden")):
            hidden.remove(dependency)
            dependencies.extend(modules[dependency].dependencies)
    order, visiting, seen = [], set(), set()

    def visit(name):
        if name in seen:
            return
        if name in visiting or name not in modules:
            raise ValueError(f"Missing or circular module dependency: {name}")
        visiting.add(name)
        module = modules[name]
        for dependency in module.dependencies:
            visit(dependency)
            if dependency in hidden:
                hidden.add(name)
        order.append(module)
        visiting.remove(name)
        seen.add(name)

    for name in modules:
        visit(name)
    active = [module for module in order if module.name not in hidden]
    for field in ("topic", "binary"):
        values = [value for module in active if (value := getattr(module, field))
                  and not (field == "topic" and value == "/drive" and module.drives_vehicle)]
        if len(set(values)) != len(values):
            raise ValueError(f"Each active module needs a unique {field}.")
    return active


def autonomous_planners(*, include_explicit=False, entries=None):
    entries = definitions() if entries is None else entries
    topics = {
        module.topic: module.label
        for module in entries if module.topic and module.group.casefold() in {"pathplanning", "path planning", "planning"}
        and module.topic not in PREVIEW_PATHS
        and (module.stock_id not in MANUAL_PLANNERS or (include_explicit and module.stock_id == "planning_goal_pose"))
    }
    return topics


def autonomous_planner(config=None):
    try:
        settings = json.loads(((config or CONFIG) / "autonomous-control.json").read_text(encoding="utf-8"))
    except FileNotFoundError:
        return ""
    if not isinstance(settings, dict) or not isinstance(settings.get("planner_topic", ""), str):
        raise ValueError("Invalid autonomous planner preference.")
    topic = settings.get("planner_topic", "")
    return "" if topic in PREVIEW_PATHS else topic


def save_autonomous_planner(topic):
    if topic and topic not in autonomous_planners(include_explicit=True):
        raise ValueError("Choose a registered autonomous planner.")
    CONFIG.mkdir(parents=True, exist_ok=True)
    path = None
    try:
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=CONFIG, delete=False) as output:
            path = Path(output.name)
            json.dump({"planner_topic": topic}, output)
            output.write("\n")
        path.replace(CONFIG / "autonomous-control.json")
    finally:
        if path is not None:
            path.unlink(missing_ok=True)


def save_module_sources(sources, *, expected=None, rename=None, clear_switches=()):
    CONFIG.mkdir(parents=True, exist_ok=True)
    with STATE_LOCK.open("a+") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if expected is not None and module_sources() != expected:
            raise ValueError("Module settings changed in another window. Reopen Module Settings and retry.")
        definitions(sources, validate=True)
        descriptor, temporary = tempfile.mkstemp(prefix=".module-sources-", dir=CONFIG)
        try:
            with os.fdopen(descriptor, "w", encoding="utf-8") as target:
                json.dump(sources, target, indent=2)
                target.write("\n")
                target.flush()
                os.fsync(target.fileno())
            previous_switches = saved_overrides() if rename or clear_switches else {}
            switches = previous_switches.copy()
            if rename:
                old, new = rename
                switches.pop(new, None)
                if old in switches:
                    switches[new] = switches.pop(old)
            for name in clear_switches:
                switches.pop(name, None)
            if switches != previous_switches:
                write_switches(switches)
            try:
                os.replace(temporary, SOURCES)
            except OSError:
                if switches != previous_switches:
                    write_switches(previous_switches)
                raise
        finally:
            Path(temporary).unlink(missing_ok=True)


def select_developer_build(name, install, *, package=None, source=""):
    existing = module_sources()
    stock_id = existing.get(name, {}).get("bundled_id", name)
    bundled = next((module for module in shipped_modules(include_retired=True)
                    if module.name == stock_id and (not module.retired or existing.get(name, {}).get("binary"))), None)
    settings = existing.get(name, {})
    binary = settings.get("binary") or (bundled.binary if bundled else None)
    if not binary:
        raise ValueError(f"Unknown module: {name}")
    parent, executable = Path(binary).parts[-2:]
    package = package or parent
    sources = existing.copy()
    if settings.get("manual_runtime"):
        raise ValueError(f"A new build exists at {install}, but the current private dependency runtime belongs to the previous executable. Use Update module to select the new executable and review dependencies; the previous registration is unchanged.")
    sources[name] = dict(existing.get(name, {}), **{
        "binary": str(install / package / "lib" / package / executable),
        "setup": str(install / "local_setup.bash"),
        "revision": time.time_ns(),
    })
    sources[name].pop("hidden", None)
    sources[name].pop("standalone", None)
    if source:
        sources[name]["source"] = source
    save_module_sources(sources, expected=existing)


def saved_overrides(path=None):
    try:
        data = json.loads((path or STATE).read_text(encoding="utf-8"))
        if not isinstance(data, dict) or not isinstance(data.get("enabled"), dict):
            raise ValueError("Expected an object with enabled overrides")
        for key, value in data["enabled"].items():
            if not isinstance(key, str) or type(value) is not bool:
                raise ValueError("Invalid module enablement value")
        return data["enabled"]
    except FileNotFoundError:
        return {}


def module_plan(entries=None, overrides=None, *, config=None, automatic_planner=None, controller_input=None,
                relay_controller=False):
    entries = definitions() if entries is None else entries
    overrides = saved_overrides() if overrides is None else overrides
    desired = {module.name: overrides.get(module.name, module.default_enabled) for module in entries}
    ids = {module.stock_id: module.name for module in entries}
    fake = next((ids[name] for name in FAKE_PROVIDERS if desired.get(ids.get(name))), None)
    controllers = [ids[name] for name in DRIVE_CONTROLLERS if name in ids]
    controllers.extend(module.name for module in entries if module.drive_topic and module.name not in controllers)
    controller = next((name for name in controllers if desired.get(name)), None)
    driver = next((module for module in entries if module.name == controller and
                   (module.local or module.stock_id == "control_team_mpc")), None)
    planner_input = driver.planner_input_topic if driver else ""
    if driver and not planner_input and controller_input is not None:
        planner_input = controller_input(driver)
    planner = ""
    candidates = {}
    per_module_source = dict(driver.input_topics).get(planner_input, "") if planner_input else ""
    if planner_input:
        try:
            planner = autonomous_planner(config)
        except (OSError, ValueError):
            planner = ""
        candidates = autonomous_planners(include_explicit=bool(planner), entries=entries)
        if per_module_source:
            planner = per_module_source
            candidates[planner] = planner
    waiting_for_planner = False
    if automatic_planner is not None:
        observed = automatic_planner(candidates if planner_input and not planner else ())
        if planner_input and not planner:
            planner = observed if observed in candidates else ""
            waiting_for_planner = not planner
    if planner_input:
        selected = planner if planner in candidates else ""
        # Automatic discovery can gain or lose a source during a run. Keep
        # the controller's endpoints stable while the relay gates commands.
        entries = [replace(module, planner_input_topic=planner_input, planner_topic=selected,
                           controller_relay=relay_controller,
                           input_topics=tuple((source, target) for source, target in module.input_topics
                                              if not relay_controller or source != planner_input))
                   if module.name == controller else module for module in entries]
    cone_map = ids.get("slam_cone_map")
    if fake:
        entries = [
            replace(module, dependency=",".join(
                fake if dep == cone_map else dep for dep in module.dependencies
            ))
            if cone_map in module.dependencies else module
            for module in entries
        ]
    effective = {}
    for module in entries:
        effective[module.name] = (
            desired[module.name] and not (fake and module.name != fake and module.stock_id in FAKE_PROVIDERS)
            and not (controller and module.drives_vehicle and module.name != controller)
            and not (waiting_for_planner and module.name == controller and not relay_controller)
            and all(effective[dep] for dep in module.dependencies)
        )
    return entries, desired, effective


def effective_states(entries=None, overrides=None):
    _, desired, effective = module_plan(entries, overrides)
    return desired, effective


def save_switches(changes):
    entries = definitions()
    names = {m.name for m in entries}
    if any(name not in names or type(value) is not bool
           for name, value in changes.items()):
        raise ValueError("Unknown module or invalid switch value")
    CONFIG.mkdir(parents=True, exist_ok=True)
    with STATE_LOCK.open("a+") as stream:
        fcntl.flock(stream, fcntl.LOCK_EX)
        overrides = saved_overrides()
        overrides.update(changes)
        ids = {module.stock_id: module.name for module in entries}
        for exclusive in ([ids[name] for name in FAKE_PROVIDERS if name in ids],
                          [module.name for module in entries if module.drives_vehicle]):
            selected = next((name for name in exclusive if changes.get(name)), None)
            if selected:
                overrides.update({name: name == selected for name in exclusive if name in names})
        write_switches(overrides)
    return effective_states(entries, overrides)


def write_switches(overrides):
    descriptor, temp = tempfile.mkstemp(prefix=".modules-", dir=CONFIG)
    try:
        with os.fdopen(descriptor, "w", encoding="utf-8") as target:
            json.dump({"version": 1, "enabled": overrides}, target, indent=2, sort_keys=True)
            target.write("\n")
            target.flush()
            os.fsync(target.fileno())
        os.replace(temp, STATE)
    finally:
        Path(temp).unlink(missing_ok=True)


def owned_module_group(group, supervisor):
    if type(group) is not int or group <= 1 or type(supervisor) is not int or supervisor <= 1:
        return False
    leader = Path("/proc") / str(group)
    try:
        if leader.stat().st_uid != os.getuid():
            return False
        fields = (leader / "stat").read_text().rsplit(")", 1)[1].split()
        return fields[0] != "Z" and tuple(map(int, fields[1:4])) == (supervisor, group, group)
    except (OSError, ValueError, IndexError):
        return False


def node_pids(module, *, group=None, supervisor=None, session_log=None):
    """Resolve exact entrypoints or use the process group owned by the supervisor."""
    expected = os.path.realpath(module.binary)
    found = []
    managed = []
    # A shipped launcher can select an executable from the editable workspace.
    follow_group = owned_module_group(group, supervisor)
    uid = os.getuid()
    session_env = os.fsencode(f"ASURT_SESSION_LOG={session_log}") if session_log else None
    for path in Path("/proc").iterdir():
        if not path.name.isdecimal():
            continue
        try:
            if path.stat().st_uid != uid:
                continue
            if group is not None and os.getpgid(int(path.name)) != group:
                continue
            argv = [os.fsdecode(a) for a in (path / "cmdline").read_bytes().split(b"\0") if a]
            # The Python ROS2 console entrypoint is argv[1]. Do not match
            # arbitrary command text or a process with the same name.
            if any(arg.startswith("/") and os.path.realpath(arg) == expected
                   for arg in argv[:2]):
                if session_env is None or session_env in (path / "environ").read_bytes().split(b"\0"):
                    found.append(int(path.name))
            elif follow_group and argv:
                managed.append(int(path.name))
        except (OSError, PermissionError):
            continue
    return sorted(found or managed)


def stop_module(module, deadline_seconds=8):
    """Request ROS shutdown so CARLA actors are released by node cleanup."""
    targets = node_pids(module)
    for pid in targets:
        try:
            os.kill(pid, signal.SIGINT)
        except ProcessLookupError:
            pass
    end = time.monotonic() + deadline_seconds
    while targets and time.monotonic() < end:
        remaining = set(node_pids(module))
        if not remaining.intersection(targets):
            break
        time.sleep(0.15)
    remaining = sorted(set(node_pids(module)).intersection(targets))
    return {"signaled": targets, "still_running": remaining}


def live_states(session=None):
    """Combine module preferences and process status for the active session."""
    if session and session.get("module_config"):
        config = Path(session["module_config"])
        entries = definitions(module_sources(config / "module-sources.json"))
        entries, desired, effective = module_plan(entries, saved_overrides(config / "modules.json"), config=config)
    else:
        entries, desired, effective = module_plan()
    fake_label = next((module.label for module in entries if module.stock_id in FAKE_PROVIDERS
                       and effective[module.name]), None)
    controller = next((module.name for module in entries if module.drives_vehicle and effective[module.name]), None)
    labels = {module.name: module.label for module in entries}
    ready = bool(session and session["phase"] == "ready")
    report = {}
    report_loaded = False
    if ready:
        try:
            report = json.loads((Path(session["log"]) / "module-status.json").read_text())
            report_loaded = isinstance(report, dict)
            if not report_loaded:
                report = {}
        except FileNotFoundError:
            pass
    output = []
    status_by_id = {}
    for module in entries:
        running = report.get(module.name, {})
        group = running.get("group")
        pids = node_pids(module, group=group, supervisor=session.get("pid")) if group else []
        if ready and not group and effective[module.name]:
            pids = node_pids(module, session_log=session["log"])
        ram_kib = 0
        for pid in pids:
            try:
                for line in (Path("/proc") / str(pid) / "status").read_text().splitlines():
                    if line.startswith("VmRSS:"):
                        ram_kib += int(line.split()[1])
                        break
            except (OSError, ValueError):
                pass
        prerequisites = [labels[dep] for dep in module.dependencies]
        waiting_for = [f"{labels[dep]} ({status_by_id[dep]['status']})" for dep in module.dependencies
                       if not effective[dep] or (ready and not status_by_id[dep]["pids"])]
        status = ("running" if pids and effective[module.name] else
                  "stopping" if pids else
                  "disabled" if not desired[module.name] else
                  f"using {fake_label}" if fake_label and module.stock_id in FAKE_PROVIDERS
                  and not effective[module.name] else
                  f"using {labels[controller]}" if controller and module.drives_vehicle
                  and module.name != controller else
                  f"waiting for {', '.join(waiting_for)}" if waiting_for else
                  "simulator offline" if not ready else
                  "session registry outdated; restart simulator" if report_loaded and module.name not in report else
                  running.get("error") or "starting")
        path_topic = running.get("path_topic", module.planner_topic) if pids and effective[module.name] else None
        if (ready and effective[module.name]
                and running.get("path_topic") == "" and not running.get("error")):
            status = "waiting for a valid planner path"
        if pids and effective[module.name] and module.stock_id in AUTONOMOUS_CONTROLLERS:
            try:
                info = json.loads((Path(session["log"]) / f"{module.stock_id}-readiness.json").read_text())
                if info["pid"] in pids:
                    path_topic = info.get("path_topic")
                    waiting_for = info["waiting_for"]
                    if waiting_for:
                        status = f"waiting for {', '.join(waiting_for)}"
                    elif info["state"] == "tracking":
                        status = f"tracking {path_topic}"
                    elif info["state"] == "end_of_path":
                        status = "at end of planner path"
            except (OSError, ValueError, KeyError, TypeError):
                pass
        item = {
            "id": module.name, "label": module.label, "group": module.group,
            "topic": module.topic or "/drive", "dependency": module.dependency,
            "source": "Local" if module.local else "Bundled",
            "enabled": desired[module.name], "effective": effective[module.name],
            "pids": pids, "memory_mib": round(ram_kib / 1024, 1),
            "prerequisites": prerequisites, "waiting_for": waiting_for if desired[module.name] else [],
            "status": status,
        }
        if path_topic:
            item["path_topic"] = path_topic
        if module.imported:
            item["runtime"] = {"entrypoint": module.binary, "entrypoint_kind": module.entrypoint_kind,
                               "setup": module.setup, "dependency_profile": module.dependency_profile}
        output.append(item)
        status_by_id[module.name] = item
    return {"carla_listening": ready, "session": session, "modules": output}
