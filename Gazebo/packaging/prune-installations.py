#!/usr/bin/env python3
"""Retire inactive Gazebo generations after a verified install is activated."""
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import sys
import time

GENERATION = re.compile(r"(gazebo-(?:v[0-9]+\.[0-9]+\.[0-9]+|testing-[0-9]+))\.[A-Za-z0-9]{8}")
LEGACY_STACK = re.compile(r"v[0-9]+\.[0-9]+\.[0-9]+-flat-[a-f0-9]{16}")
LEGACY_DOWNLOAD = re.compile(r"[a-f0-9]{64}-ASURT-(?:Stack-Ubuntu-22\.04-x64|Editable-Workspace)\.tar\.gz")
PROCESS_PATHS = {b"ASURT_GZ_PLUGIN_DIR", b"ASURT_GAZEBO_MODULE_ROOT", b"ASURT_RELEASE"}


def active_references():
    paths = []
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            if entry.stat().st_uid != os.getuid():
                continue
            for field in (entry / "environ").read_bytes().split(b"\0"):
                key, _, value = field.partition(b"=")
                if key in PROCESS_PATHS:
                    paths.append(os.fsdecode(value))
        except OSError:
            continue
    return paths


def local_references(config):
    def read(name):
        path = config / name
        data = json.loads(path.read_text()) if path.is_file() else {}
        if not isinstance(data, dict):
            raise ValueError(f"Invalid Gazebo settings in {path.name}.")
        return data

    overrides = read("module-sources.json")
    bundled = read("module-bundled-commands.json")
    retained = {}
    for ident, module in overrides.items():
        if not isinstance(module, dict):
            raise ValueError(f"Invalid local Gazebo module {ident}.")
        entry = dict(module)
        if bundled.get(ident) == {"argv": entry.get("argv", []), "setup": entry.get("setup", "")}:
            entry.pop("argv", None)
            entry.pop("setup", None)
        retained[ident] = entry
    return json.dumps([retained, read("camera.json")], ensure_ascii=False)


def installed_generations(prefix):
    for path in (prefix / "releases").iterdir():
        match = GENERATION.fullmatch(path.name)
        if (match and not path.is_symlink() and path.is_dir()
                and (path / "release-tag").is_file()
                and (path / "release-tag").read_text().strip() == match[1]
                and (path / "asurt-gazebo-runtime").is_file()
                and (path / "runtime.conf").is_file()):
            yield path


def referenced(path, processes, settings):
    value = str(path)
    return value in settings or any(p == value or p.startswith(value + "/") for p in processes)


def prune(prefix, config):
    current = (prefix / "current").resolve(strict=True)
    installed = list(installed_generations(prefix))
    if current not in installed:
        raise ValueError("The current Gazebo generation could not be verified.")
    settings = local_references(config)
    remaining = [generation for generation in installed if generation == current or referenced(generation, (), settings)]
    pending = [generation for generation in installed if generation not in remaining]
    deadline = time.monotonic() + 2.
    while pending:
        processes = active_references()
        still_active = []
        for generation in pending:
            if referenced(generation, processes, ""):
                still_active.append(generation)
                continue
            with (generation / ".in-use").open("a") as stream:
                try:
                    fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
                except BlockingIOError:
                    still_active.append(generation)
                    continue
                shutil.rmtree(generation)
            print(f"Removed old Gazebo installation {generation.name}.")
        if not still_active or time.monotonic() >= deadline:
            remaining.extend(still_active)
            break
        # Closing clients can release the update lease just before they exit.
        pending = still_active
        time.sleep(.15)

    modules = prefix / "modules"
    if (not modules.is_dir() or modules.is_symlink()
            or any("gazebo_stack=" in (path / "runtime.conf").read_text() for path in remaining)):
        return
    stacks = [path for path in modules.iterdir()
              if LEGACY_STACK.fullmatch(path.name) and not path.is_symlink()
              and (path / ".gazebo-stack-ready").is_file()]
    if not stacks or any(referenced(path, active_references(), settings) for path in stacks):
        return
    for path in stacks:
        shutil.rmtree(path)
        print(f"Removed retired Gazebo module cache {path.name}.")
    downloads = modules / "downloads"
    if downloads.is_dir() and not downloads.is_symlink():
        for path in downloads.iterdir():
            if LEGACY_DOWNLOAD.fullmatch(path.name) and path.is_file() and not path.is_symlink():
                path.unlink()


if __name__ == "__main__":
    config = Path(os.environ.get("ASURT_GAZEBO_CONFIG", Path.home() / ".config/asurt-gazebo"))
    try:
        prune(Path(sys.argv[1]).resolve(strict=True), config)
    except (OSError, ValueError, TypeError) as error:
        print(f"ASURT Gazebo: skipping old-install cleanup: {error}", file=sys.stderr)
