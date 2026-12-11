"""MCP access to the same module registry and import workflows as System Manager."""

import os
from pathlib import Path
import re
import shlex
import sys
import time
from contextlib import contextmanager
import fcntl

import module_control
import module_inputs


SETTINGS = {
    "label", "group", "topic", "drive_topic", "planner_input_topic", "dependencies",
    "binary", "setup", "arguments", "input_settings", "input_modes",
}


def registry_entry(module_id, sources):
    entry = next((module for module in module_control.definitions(sources) if module.name == module_id), None)
    if entry is None:
        raise ValueError(f"Unknown module: {module_id}. Use simulator_status to list registered modules.")
    return entry


def saved_fields(settings):
    entry = dict(settings)
    if set(entry) - SETTINGS:
        raise ValueError("Unsupported module setting.")
    if "dependencies" in entry:
        entry["dependencies"] = ", ".join(entry["dependencies"])
    entry.update(edited=True, revision=time.time_ns())
    return entry


def describe(module_id, sources):
    module = registry_entry(module_id, sources)
    saved = sources.get(module_id, {})
    builtin_inputs = module_inputs.BUILTIN_TOPICS.get(module.stock_id, {}) if module.script else {}
    return {"module_id": module_id, "label": module.label, "group": module.group, "topic": module.topic,
            "drive_topic": module.drive_topic, "planner_input_topic": module.planner_input_topic,
            "dependencies": list(module.dependencies), "binary": module.binary, "setup": module.setup,
            "local": module.local, "arguments": list(module.arguments),
            "input_settings": saved.get("input_settings", {}),
            "input_modes": module_inputs.capabilities(module.stock_id, saved),
            "input_topics": {**builtin_inputs, **saved.get("scanned_inputs", {})}}


def get_module(module_id):
    return describe(module_id, module_control.module_sources())


@contextmanager
def operator_settings():
    """Do not accidentally edit a scenario's isolated configuration."""
    from runner import OUTPUT, running_session
    OUTPUT.mkdir(parents=True, exist_ok=True)
    with (OUTPUT / "scenario.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("An isolated MCP scenario owns the simulator.") from None
        active = running_session()
        if active and active.get("module_config") != str(module_control.CONFIG.resolve()):
            raise RuntimeError("The active session uses a different configuration.")
        yield


def set_module_switches(changes):
    with operator_settings():
        entries = module_control.definitions()
        for exclusive in (
            {m.name for m in entries if m.drives_vehicle},
            {m.name for m in entries if m.stock_id in module_control.FAKE_PROVIDERS},
        ):
            if sum(changes.get(name) is True for name in exclusive) > 1:
                raise ValueError("Select only one controller or fake map provider per batch.")
        desired, effective = module_control.save_switches(changes)
        return {"desired": desired, "effective": effective,
                "note": "Saved switches; poll simulator_status for actual process readiness."}


def set_module_inputs(module_id, topics, modes=None):
    """Merge input overrides without erasing unrelated saved selections."""
    with operator_settings():
        sources = module_control.module_sources()
        current = describe(module_id, sources)
        saved = current["input_settings"]
        merged = {**saved.get("topics", {})}
        for source, target in topics.items():
            if not module_inputs.TOPIC.fullmatch(source):
                raise ValueError("Use absolute ROS subscription names.")
            if target is None:
                merged.pop(source, None)
            else:
                merged[source] = target
        return edit_module(module_id, {"input_settings": {
            "topics": merged, "modes": {**saved.get("modes", {}), **(modes or {})}}})


def set_autonomous_planner(topic):
    with operator_settings():
        module_control.save_autonomous_planner(topic)
        return {"planner_topic": module_control.autonomous_planner(),
                "note": "Saved preference; check live routing with simulator_status."}


def require_new_id(module_id, sources):
    if module_id in sources or any(item.name == module_id
                                   for item in module_control.shipped_modules(include_retired=True)):
        raise ValueError(f"Module {module_id} is already registered. Choose another ID or use edit_module.")


def register(module_id, settings, imported=None):
    sources = module_control.module_sources()
    require_new_id(module_id, sources)
    entry = dict(label=module_id.replace("_", " ").title(), group="Custom", topic="")
    entry.update(saved_fields(settings))
    if imported:
        entry.update(imported)
    updated = dict(sources, **{module_id: entry})
    module_control.save_module_sources(updated, expected=sources, clear_switches=(module_id,))
    return describe(module_id, updated)


def add_module(module_id, settings=None, github_link=None, zip_path=None, ros_executable=None):
    settings = settings or {}
    if not re.fullmatch(r"[A-Za-z0-9_-]+", module_id) or module_id in module_control.RESERVED:
        raise ValueError("Choose a module ID made of letters, numbers, underscores or hyphens.")
    require_new_id(module_id, module_control.module_sources())
    if sum(bool(value) for value in (settings.get("binary"), github_link, zip_path)) != 1:
        raise ValueError("Choose exactly one installed executable, GitHub link, or ZIP file.")
    if not (github_link or zip_path):
        return register(module_id, settings)
    if zip_path:
        archive = Path(zip_path).expanduser()
        if not archive.is_absolute() or not archive.is_file() or archive.suffix.casefold() != ".zip":
            raise ValueError("Choose an existing absolute ZIP path in the ASURT environment.")
        zip_path = str(archive)
    from runner import start_job

    return start_job({"kind": "module_import", "module_id": module_id, "settings": settings,
                      "github_link": github_link, "zip_path": zip_path, "ros_executable": ros_executable})


def import_worker(directory, spec, stop, status):
    root = module_control.ROOT
    stock = root / "libexec/asurt-stock-tools/Control Center"
    sys.path.insert(0, str(stock if stock.is_dir() else root / "tools/Control Center"))
    import github_modules

    workspace = Path(os.environ.get("ASURT_WORKSPACE", root))
    log = directory / "module-build.log"
    status("running", module_id=spec["module_id"], build_log=str(log))
    if spec["github_link"]:
        kind = "github"
        result = github_modules.import_module(root, workspace, spec["github_link"], log)
    else:
        kind = "zip"
        result = github_modules.import_zip(root, workspace, spec["zip_path"], log)
    if stop.is_set():
        return {"build_log": str(log)}
    executables = result["executables"]
    chosen = spec["ros_executable"] or (next(iter(executables)) if len(executables) == 1 else None)
    if chosen not in executables:
        raise ValueError("Set ros_executable to one of: " + ", ".join(sorted(executables)))
    binary, folder = executables[chosen]
    settings = github_modules.inferred_fields(chosen.split("/", 1)[0], folder)
    settings.pop("id", None)
    settings["arguments"] = shlex.split(settings.get("arguments", ""))
    if settings.get("dependencies"):
        settings["dependencies"] = [name.strip() for name in settings["dependencies"].split(",") if name.strip()]
    if settings["group"].casefold() == "control":
        settings["drive_topic"] = settings.get("drive_topic") or "/drive"
        if not settings["arguments"]:
            settings["arguments"] = ["--ros-args", "-p", "use_sim_time:=true"]
    topics, modes = module_inputs.scan_inputs(folder)
    settings.update(spec["settings"])
    settings.update(binary=str(binary), setup=str(result["setup"]),
                    input_modes=dict(modes, **settings.get("input_modes", {})))
    imported = {kind: dict(result[kind], package_source=str(folder)), "scanned_inputs": topics,
                "standalone": True}
    if stop.is_set():
        return {"build_log": str(log)}
    return {"module": register(spec["module_id"], settings, imported), "build_log": str(log)}


def edit_module(module_id, settings):
    sources = module_control.module_sources()
    module = registry_entry(module_id, sources)
    current = sources.get(module_id, {})
    stock = next((item for item in module_control.shipped_modules(include_retired=True) if item.name == module.stock_id), None)
    entry = dict(label=module.label, group=module.group, topic=module.topic, drive_topic=module.drive_topic,
                 planner_input_topic=module.planner_input_topic,
                 dependencies=", ".join(stock.dependencies if stock else module.dependencies))
    entry.update(current)
    entry.update(saved_fields(settings))
    if "binary" in settings and settings["binary"] != current.get("binary", ""):
        for key in ("source", "github", "zip", "scanned_inputs"):
            entry.pop(key, None)
    updated = dict(sources, **{module_id: entry})
    module_control.save_module_sources(updated, expected=sources)
    return describe(module_id, updated)


def remove_module(module_id):
    sources = module_control.module_sources()
    module = registry_entry(module_id, sources)
    updated = sources.copy()
    updated.pop(module_id, None)
    original = next((item for item in module_control.shipped_modules(include_retired=True)
                     if item.name == module.stock_id), None)
    if original and not original.retired:
        updated[original.name] = {"hidden": True}
    module_control.save_module_sources(updated, expected=sources, clear_switches=(module_id, module.stock_id))
    return {"module_id": module_id, "removed": True}
