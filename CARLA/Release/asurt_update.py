"""Install or update a versioned ASURT release, including optional map packs."""

import argparse
import errno
import fcntl
import hashlib
from http.client import HTTPException
import json
import os
from pathlib import Path, PurePosixPath
import re
import shlex
import shutil
import signal
import subprocess
import sys
import tarfile
import tempfile
import time
from urllib.parse import quote
from urllib.request import Request, urlopen
from urllib.error import HTTPError, URLError
import zipfile


NAME = re.compile(r"[a-zA-Z0-9][a-zA-Z0-9._-]*")
SHA = re.compile(r"[a-f0-9]{64}")
INSTALLATION = re.compile(r"(?:linux|windows)-([a-f0-9]{16})-[a-f0-9]{16}(?:-wslg-[a-f0-9]{16})?")
REPO = re.compile(r"[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+")
PRODUCTION_REPOSITORY = "asurt-fsai/Simulation-27"
LEGACY_REPOSITORY = "hassanradwannn/ASURTSIM"
ASSET_ROOT = "Simulation/CARLA/Runtime/Active"
ICON_ROOT = "Simulation/CARLA/Launchers/Icons"
SYSTEMS = Path("Simulation/Systems")
EDITABLE = (
    Path("tools"),
    Path("Assets/Maps"),
    Path("Assets/Props"),
    Path("Assets/Rulebooks"),
    Path("Simulation/CARLA/Launchers/map_pack_panel.py"),
    Path("Simulation/CARLA/Launchers/map_packs.py"),
    *(SYSTEMS / group / folder for group in ("SLAM", "PathPlanning", "Control")
      for folder in ("Config", "Launch", "Modules")),
    *(SYSTEMS / "Perception" / folder for folder in (
        "Adapters", "Models", "Modules/LiDAR", "Modules/Fusion",
        "Modules/Camera/Tests", "Modules/Camera/README.md")),
    SYSTEMS / "Common/ROSUnderlays/fs-system-26-test-build/src",
)
TEXT_TYPES = {".py", ".sh", ".rviz", ".yaml", ".yml", ".urdf", ".dsv"}
RELEASE_TOOL_DIRS = {"Control Center", "RViz", "ROS Bags", "Track Importer",
                     "Weather Editor", "Trackdraw", "MCP"}
SHIP = {
    "linux": "CarlaUE4/Binaries/Linux/CarlaUE4-Linux-Shipping",
    "windows": "WindowsNoEditor/CarlaUE4/Binaries/Win64/CarlaUE4-Win64-Shipping.exe",
}
ACTIONS = {
    "ASURT FlatAsphalt": "start",
    "ASURT Stop Simulator": "stop",
    "ASURT CARLA System Manager": "manager",
    "ASURT CARLA Map Packs": "map-packs",
    "ASURT Cone Track Importer": "track",
    "ASURT Weather Editor": "weather",
    "ASURT Trackdraw": "trackdraw",
    "ASURT Perception RViz": "rviz",
    "ASURT ZED RViz": "zed-rviz",
    "ASURT SLAM RViz": "slam-rviz",
    "ASURT SLAM Diagnostics": "slam-diagnostics",
    "ASURT Planning RViz": "planning-rviz",
    "ASURT Control RViz": "control-rviz",
    "ASURT Track Control RViz": "track-control-rviz",
}


def digest(path):
    value = hashlib.sha256()
    with path.open("rb") as source:
        for chunk in iter(lambda: source.read(1024 * 1024), b""):
            value.update(chunk)
    return value.hexdigest()


def open_source(source):
    if source.startswith("https://"):
        return urlopen(source, timeout=90)
    if "://" in source:
        raise ValueError("Use an HTTPS URL or a local file.")
    return Path(source).open("rb")


def read_json(source):
    with open_source(source) as file:
        return json.load(file)


def artifact_source(asset, args):
    name = asset["file"]
    if not NAME.fullmatch(name) or not SHA.fullmatch(asset["sha256"]):
        raise ValueError(f"Invalid asset in release manifest: {name!r}")
    if args.manifest and not args.manifest.startswith("https://"):
        return str(Path(args.manifest).resolve().parent / name)
    tag = asset.get("tag", args.tag)
    if not NAME.fullmatch(tag):
        raise ValueError("Invalid GitHub release tag.")
    return f"https://github.com/{args.repository}/releases/download/{quote(tag)}/{name}"


def show_download_progress(received, total, *, finished=False):
    terminal = sys.stdout.isatty()
    amount = f"{received / (1024 * 1024):.1f} MiB"
    if total:
        percent = min(100, received * 100 // total)
        filled = percent // 5
        bar = "#" * filled + "-" * (20 - filled)
        amount = f"[{bar}] {percent:3d}%  {amount} / {total / (1024 * 1024):.1f} MiB"
    print(("\r" if terminal else " ") + amount, end="\n" if finished or not terminal else "", flush=True)


def copy_download(source, output, total, *, received=0):
    last_update = time.monotonic()
    interval = 1 if sys.stdout.isatty() else 10
    read = getattr(source, "read1", source.read)
    for chunk in iter(lambda: read(1024 * 1024), b""):
        output.write(chunk)
        received += len(chunk)
        now = time.monotonic()
        if now - last_update >= interval:
            show_download_progress(received, total)
            last_update = now
    show_download_progress(received, total, finished=True)


def download_https(source, partial, checksum, total, *, attempts=6):
    """Resume verified release assets across network failures and installer runs."""
    for attempt in range(attempts):
        offset = partial.stat().st_size if partial.exists() else 0
        if offset and (total is None or offset >= total):
            if digest(partial) == checksum:
                return
            if total is not None:
                partial.unlink()
                offset = 0
        headers = {"Accept-Encoding": "identity"}
        if offset:
            headers["Range"] = f"bytes={offset}-"
            print(f"Resuming {partial.name} at {offset / (1024 * 1024):.1f} MiB.", flush=True)
        try:
            with urlopen(Request(source, headers=headers), timeout=90) as response:
                status = response.status
                if status == 206:
                    match = re.fullmatch(r"bytes (\d+)-(\d+)/(\d+)", response.headers.get("Content-Range", ""))
                    if not match or int(match[1]) != offset or int(match[2]) < offset or int(match[2]) != int(match[3]) - 1 or (
                            total is not None and int(match[3]) != total):
                        partial.unlink(missing_ok=True)
                        raise ValueError("Invalid download range; restarting safely.")
                elif status == 200:
                    # A server may ignore Range. Replace rather than append.
                    offset = 0
                else:
                    raise ValueError(f"Unexpected download response: HTTP {status}")
                with partial.open("ab" if offset else "wb") as output:
                    copy_download(response, output, total, received=offset)
            size = partial.stat().st_size
            if total is not None and size < total:
                raise EOFError(f"Download ended early ({size}/{total} bytes).")
            if digest(partial) == checksum:
                return
            partial.unlink()
            raise ValueError("SHA-256 check failed; restarting download.")
        except HTTPError as error:
            error.close()
            if error.code == 416 and offset:
                partial.unlink(missing_ok=True)
            elif error.code not in (408, 429, 500, 502, 503, 504):
                raise
            failure = error
        except (URLError, TimeoutError, ConnectionError, HTTPException, EOFError, ValueError) as error:
            failure = error
        if attempt + 1 == attempts:
            raise RuntimeError(f"Download failed after {attempts} attempts: {failure}. "
                               "Rerun the installer to reuse any saved partial download.") from failure
        delay = min(2 ** attempt, 20)
        print(f"\nDownload interrupted: {failure}. Retrying in {delay}s "
              f"({attempt + 2}/{attempts}).", flush=True)
        time.sleep(delay)


def download_github(asset, args, partial, total):
    command = ["gh", "release", "download", asset.get("tag", args.tag), "--repo", args.repository,
               "--pattern", asset["file"], "--dir", str(partial.parent)]
    interval = 1 if sys.stdout.isatty() else 10
    with subprocess.Popen(command) as download:
        try:
            while True:
                try:
                    result = download.wait(timeout=interval)
                except subprocess.TimeoutExpired:
                    try:
                        received = partial.stat().st_size
                    except FileNotFoundError:
                        received = 0
                    show_download_progress(received, total)
                    continue
                if result:
                    raise subprocess.CalledProcessError(result, command)
                break
        finally:
            if download.poll() is None:
                download.kill()
    show_download_progress(partial.stat().st_size, total, finished=True)


def fetch(asset, args, cache, *, search_dirs=()):
    source = artifact_source(asset, args)
    name, checksum = asset["file"], asset["sha256"]
    target = cache / f"{checksum}-{name}"
    for candidate in (target, *(directory / name for directory in search_dirs)):
        if candidate.is_file() and digest(candidate) == checksum:
            print(f"Using verified download {name} from {candidate.parent}.", flush=True)
            return candidate
    cache.mkdir(parents=True, exist_ok=True)
    print(f"Downloading {name}…", flush=True)
    total = asset.get("bytes")
    total = total if type(total) is int and total > 0 else None
    if not args.github_cli and source.startswith("https://"):
        # A stable, checksum-keyed filename survives timeouts and Ctrl+C.
        partial = target.with_name(target.name + ".part")
        download_https(source, partial, checksum, total)
        partial.replace(target)
        return target
    with tempfile.TemporaryDirectory(dir=cache) as temporary:
        partial = Path(temporary) / name
        if args.github_cli:
            download_github(asset, args, partial, total)
        else:
            with open_source(source) as response, partial.open("wb") as output:
                copy_download(response, output, total)
        if digest(partial) != checksum:
            raise ValueError(f"SHA-256 check failed for {name}.")
        partial.replace(target)
    return target


def extract(archive, destination):
    destination.mkdir()
    with tarfile.open(archive, "r:gz") as bundle:
        for member in bundle:
            if member.isdir() and member.name in {".", "./", ""}:
                continue
            path = PurePosixPath(member.name)
            if (path.is_absolute() or not path.parts or ".." in path.parts
                    or any("\\" in part or ":" in part for part in path.parts)):
                raise ValueError(f"Invalid archive path: {member.name}")
            target = destination.joinpath(*path.parts)
            if member.isdir():
                target.mkdir(parents=True, exist_ok=True)
            elif member.isfile():
                target.parent.mkdir(parents=True, exist_ok=True)
                with bundle.extractfile(member) as source, target.open("xb") as output:
                    shutil.copyfileobj(source, output, length=1024 * 1024)
                target.chmod(0o755 if member.mode & 0o111 else 0o644)
            else:
                raise ValueError(f"Unsupported archive entry: {member.name}")


def replace_directory(staged, target):
    backup = None
    if os.path.lexists(target):
        backup = Path(tempfile.mkdtemp(prefix=target.name + ".repair-", dir=target.parent)) / "previous"
        target.rename(backup)
    try:
        staged.rename(target)
    except OSError:
        if backup is not None:
            backup.rename(target)
        raise
    if backup is not None:
        print(f"Previous files saved at {backup}.", flush=True)


def install_archive(archive, target, *, repair=False, validate=None):
    if target.is_dir() and not repair:
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as temporary:
        extracted = Path(temporary) / "stage"
        extract(archive, extracted)
        if validate is not None and not validate(extracted):
            raise ValueError(f"Released archive did not contain the expected files: {archive.name}")
        replace_directory(extracted, target)


def ensure_artifact(asset, args, cache, target, label, *, shipping=None):
    if not SHA.fullmatch(asset["sha256"]) or target.name != asset["sha256"]:
        raise ValueError(f"Invalid archive fingerprint for {label}.")
    checks = dict(asset.get("startup_files", {}))
    if shipping:
        checks[shipping] = asset["shipping_sha256"]
    for name, expected in checks.items():
        path = PurePosixPath(name)
        if (path.is_absolute() or not path.parts or ".." in path.parts or
                any("\\" in part or ":" in part for part in path.parts) or not SHA.fullmatch(expected)):
            raise ValueError(f"Invalid startup file checksum for {label}.")

    def complete(directory):
        if not directory.is_dir() or directory.is_symlink():
            return False
        try:
            if shipping and asset.get("startup_files"):
                prefix = "WindowsNoEditor/" if shipping.startswith("WindowsNoEditor/") else ""
                engine = directory / (prefix + "CarlaUE4/Config/DefaultEngine.ini")
                if b"[/Script/Engine.CollisionProfile]" not in engine.read_bytes():
                    return False
            return all((directory / path).resolve().is_relative_to(directory) and digest(directory / path) == expected
                       for path, expected in checks.items())
        except OSError:
            return False

    if complete(target):
        print(f"Using cached files for {label}.")
        return False
    if os.path.lexists(target):
        print(f"Repairing {label} from its verified release archive.", flush=True)
    install_archive(fetch(asset, args, cache), target, repair=True, validate=complete)
    return True


def activate(source, link):
    temporary = link.with_name(link.name + ".next")
    temporary.unlink(missing_ok=True)
    temporary.symlink_to(source, target_is_directory=True)
    temporary.replace(link)


def close_previous_manager(current, previous):
    """Release the packaged manager's window lock after activating a different release."""
    relative = Path("tools/Control Center/control_center.py")
    roots = {os.fsencode(current), os.fsencode(previous)}
    entrypoints = {
        os.fsencode(current / relative), os.fsencode(previous / relative),
        os.fsencode(previous / "libexec/asurt-stock-tools/Control Center/control_center.py"),
    }
    for process in Path("/proc").iterdir():
        if not process.name.isdecimal():
            continue
        try:
            if process.stat().st_uid != os.getuid():
                continue
            argv = (process / "cmdline").read_bytes().split(b"\0")
            if len(argv) < 2 or argv[1] not in entrypoints:
                continue
            markers = (process / "environ").read_bytes().split(b"\0")
            if any(b"ASURT_ROOT=" + root in markers for root in roots):
                os.kill(int(process.name), signal.SIGTERM)
        except OSError:
            continue


def link_release_file(source, target):
    try:
        os.link(source, target)
    except OSError as error:
        if error.errno not in {errno.EXDEV, errno.EMLINK, errno.EPERM, errno.EOPNOTSUPP}:
            raise
        shutil.copy2(source, target)
    return target


def link_patch_file(source, target):
    # Replacing the directory entry keeps the original stack's inode intact.
    Path(target).unlink(missing_ok=True)
    return link_release_file(source, target)


def stage_installation(stack, candidate, target):
    private = (Path("bin"), Path("Simulation/CARLA/Launchers"), Path(ASSET_ROOT), Path(".asurt-platform"))
    installed_root = os.fsencode(target)

    def stage_file(source, destination):
        path = Path(source)
        relative = path.relative_to(stack)
        if path.suffix in TEXT_TYPES:
            raw = path.read_bytes()
            Path(destination).write_bytes(raw.replace(b"@ASURT_ROOT@", installed_root))
            shutil.copystat(source, destination)
            return destination
        if any(relative.is_relative_to(folder) for folder in private):
            return shutil.copy2(source, destination)
        # seed_workspace replaces editable staging paths with the user's own
        # workspace before activation. Packaged stock data is shared.
        return link_release_file(source, destination)

    shutil.copytree(stack, candidate, symlinks=True, copy_function=stage_file)


def workspace_paths(stack):
    perception = SYSTEMS / "Perception/Workspace/autonomy_integration"
    return (
        *EDITABLE,
        perception / "src/perception_zed_pkg",
        perception / "vendor",
        *(path.relative_to(stack) for path in sorted((stack / perception).glob("*.sh"))),
    )


def add_ros_bags_to_edited_manager(target, stock):
    # Older installs may have an edited copy of the standard System Manager.
    # Add the menu item where its tool registry still follows the stock layout.
    entry = b'    "ROS Bags": "ros-bags",'
    if entry not in stock or target.is_symlink():
        return
    current = target.read_bytes()
    start = current.find(b"\nTOOLS = {")
    end = current.find(b"\n}", start)
    anchor = b'    "Map Packs": "map-packs",'
    if start < 0 or end < 0 or b'"ros-bags"' in current or current[start:end].count(anchor) != 1:
        return
    index = current.index(anchor, start, end) + len(anchor)
    newline = b"\r\n" if current[index:].startswith(b"\r\n") else b"\n"
    if not current[index:].startswith(newline):
        return
    temporary = target.with_name(target.name + ".asurt-next")
    temporary.write_bytes(current[:index] + newline + entry + current[index:])
    temporary.chmod(target.stat().st_mode & 0o777)
    temporary.replace(target)
    print(f"Added ROS Bags to the edited System Manager: {target}")


def retired_module_paths(stack):
    retirement = stack / "retired-modules.json"
    if not retirement.is_file():
        return []
    entries = read_json(str(retirement))
    if not isinstance(entries, list) or any(not isinstance(entry, str) for entry in entries):
        raise ValueError("Invalid bundled module retirement list")
    packages = [Path(entry) for entry in entries]
    for package in packages:
        if (len(package.parts) < 5 or ".." in package.parts or
                package.parts[:2] != SYSTEMS.parts or "Modules" not in package.parts[3:-1] or
                package.parts[2] not in {"Perception", "SLAM", "PathPlanning", "Control"}):
            raise ValueError(f"Invalid retired module package: {package}")
    return packages


def prune_retired_packages(stack):
    for package in retired_module_paths(stack):
        target = stack / package
        if target.is_dir() and target.resolve() == stack.resolve() / package:
            shutil.rmtree(target)


def retire_seeded_modules(workspace, stack, known, sources):
    """Remove only complete, unedited copies of retired bundled packages."""
    packages = retired_module_paths(stack)
    if not packages:
        return
    try:
        local_sources = read_json(str(sources)) if sources.is_file() else {}
    except (OSError, ValueError):
        return
    if not isinstance(local_sources, dict):
        return
    local_paths = [Path(value).expanduser().resolve() for settings in local_sources.values()
                   if isinstance(settings, dict) for name in ("binary", "setup")
                   if isinstance(value := settings.get(name), str) and value]
    for package in packages:
        if (stack / package).exists():
            continue
        target = workspace / package
        # Workspace directories can be user-managed links. Leave them alone.
        if not target.is_dir() or target.resolve() != workspace.resolve() / package:
            continue
        if any(path.is_relative_to(target.resolve()) or package.name in path.parts
               for path in local_paths):
            continue
        contents = list(target.rglob("*"))
        def unchanged(path):
            key = path.relative_to(workspace).as_posix()
            return not path.is_symlink() and (path.is_dir() or (
                path.is_file() and known.get(key) == digest(path)))

        if not all(unchanged(path) for path in contents):
            continue
        for path in sorted(contents, key=lambda item: len(item.parts), reverse=True):
            if not unchanged(path):
                continue
            if path.is_file():
                path.unlink(missing_ok=True)
            elif path.is_dir() and not any(path.iterdir()):
                path.rmdir()
        if not any(target.iterdir()):
            target.rmdir()
            print(f"Removed retired bundled module: {package.name}")


def seed_workspace(root, stack, installation):
    workspace = root / "workspace"
    workspace.mkdir(exist_ok=True)
    receipt = workspace / ".asurt-seed.json"
    known = read_json(str(receipt)) if receipt.is_file() else {}
    config = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "asurt"
    retire_seeded_modules(workspace, stack, known, config / "module-sources.json")
    current = root / "current"
    prior = current.resolve()
    refreshing = prior != installation
    backup_root = workspace / ".asurt-backups" / str(time.time_ns())
    previous = None
    if current.is_symlink() and not known and prior != installation:
        prefix = prior.name.split("-")[1:2]
        if prefix and (root / "stacks").is_dir():
            previous = next((path for path in (root / "stacks").iterdir()
                             if path.name.startswith(prefix[0])), None)
    for relative, name in (("tools", "asurt-stock-tools"), ("Assets/Rulebooks", "asurt-stock-rulebooks")):
        if (stack / relative).is_dir():
            bundled = installation / "libexec" / name
            bundled.parent.mkdir(exist_ok=True)
            activate(stack / relative, bundled)
    updated = {}
    for relative in workspace_paths(stack):
        source = stack / relative
        if not source.exists():
            continue
        files = sorted(path for path in source.rglob("*") if path.is_file()) if source.is_dir() else [source]
        for file in files:
            location = file.relative_to(stack)
            key = location.as_posix()
            target = workspace / location
            # Release tools and standard launchers are a versioned contract,
            # not implicit local overrides. Back up edits even on same-tag
            # repairs; files not shipped by the release are never touched.
            parts = location.parts
            stock_tool = len(parts) > 2 and parts[0] == "tools" and parts[1] in RELEASE_TOOL_DIRS
            stock_launch = (location.is_relative_to("Simulation/CARLA/Launchers")
                            or any(location.is_relative_to(SYSTEMS / group / "Launch")
                                   for group in ("SLAM", "PathPlanning", "Control")))
            managed = stock_tool or stock_launch or (refreshing and (
                location.is_relative_to(SYSTEMS / "Perception")
                or location.is_relative_to("Simulation/CARLA")))
            raw = file.read_bytes()
            if file.suffix in TEXT_TYPES:
                raw = raw.replace(b"@ASURT_ROOT@", os.fsencode(current))
            stock = hashlib.sha256(raw).hexdigest()
            previous_seed = known.get(key)
            if stock == previous_seed and target.is_file() and not managed:
                updated[key] = stock
                continue
            existing = digest(target) if target.is_file() else None
            if existing is None and previous and (prior / location).is_file() and (previous / location).is_file():
                old_stock = (previous / location).read_bytes()
                old_actual = (prior / location).read_bytes()
                if file.suffix in TEXT_TYPES:
                    old_stock = old_stock.replace(b"@ASURT_ROOT@", os.fsencode(prior))
                if old_actual != old_stock:
                    target.parent.mkdir(parents=True, exist_ok=True)
                    target.write_bytes(old_actual.replace(os.fsencode(prior), os.fsencode(current))
                                       if file.suffix in TEXT_TYPES else old_actual)
                    target.chmod((prior / location).stat().st_mode & 0o777)
                    existing = digest(target)
                    previous_seed = hashlib.sha256(old_stock).hexdigest()
            if existing == stock:
                updated[key] = stock
                continue
            if managed and existing is not None and existing != previous_seed:
                backup = backup_root / location
                backup.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(target, backup)
                print(f"Updated bundled file {location}. Previous copy: {backup}.")
            if managed or existing is None or existing == previous_seed:
                target.parent.mkdir(parents=True, exist_ok=True)
                temporary = target.with_name(target.name + ".asurt-next")
                temporary.write_bytes(raw)
                temporary.chmod(file.stat().st_mode & 0o777)
                temporary.replace(target)
            else:
                if stock != previous_seed:
                    incoming = workspace / ".asurt-updates" / location
                    incoming.parent.mkdir(parents=True, exist_ok=True)
                    incoming.write_bytes(raw)
                    incoming.chmod(file.stat().st_mode & 0o777)
                    print(f"Preserved an edit to {location}. Incoming version: {incoming}")
            updated[key] = stock
        link = installation / relative
        destination = workspace / relative
        if link.is_symlink() and link.resolve() == destination.resolve():
            continue
        if link.is_dir() and not link.is_symlink():
            shutil.rmtree(link)
        else:
            link.unlink(missing_ok=True)
        activate(destination, link)
    temporary = receipt.with_suffix(".next")
    temporary.write_text(json.dumps(updated, indent=2) + "\n", encoding="utf-8")
    temporary.replace(receipt)
    map_packs = root / "state/maps"
    map_packs.mkdir(parents=True, exist_ok=True)
    config.mkdir(parents=True, exist_ok=True)
    for name in ("module-sources.json", "tool-paths.json"):
        try:
            with (config / name).open("x", encoding="utf-8") as file:
                file.write("{}\n")
        except FileExistsError:
            pass
    # Older installations registered the ordinary workspace manager or its
    # portable compatibility copy as a tool override. Prefer the release-owned
    # entrypoint again, retaining the legacy source and unrelated custom tools.
    manager_entry = Path("tools/Control Center/control_center.py")
    if (stack / manager_entry).is_file():
        settings = config / "tool-paths.json"
        paths = read_json(str(settings))
        manager = paths.get("manager") if isinstance(paths, dict) else None
        if isinstance(manager, str) and manager.strip():
            selected = (workspace / Path(manager).expanduser()).resolve()
            legacy_entries = (manager_entry, manager_entry.with_name("control_center_portable.py"))
            if selected in {(workspace / entry).resolve() for entry in legacy_entries}:
                backup = backup_root / "Settings/tool-paths.json"
                backup.parent.mkdir(parents=True, exist_ok=True)
                shutil.copy2(settings, backup)
                del paths["manager"]
                temporary = settings.with_name(settings.name + ".asurt-next")
                temporary.write_text(json.dumps(paths, indent=2) + "\n", encoding="utf-8")
                temporary.chmod(settings.stat().st_mode & 0o777)
                temporary.replace(settings)
                print(f"Restored the bundled System Manager. Previous tool paths: {backup}.")
    (workspace / "Assets").mkdir(exist_ok=True)
    for link, target in (
        (workspace / "Modules", workspace / SYSTEMS),
        (workspace / "Assets/Map Packs", map_packs),
        (workspace / "Settings", config),
    ):
        if not os.path.lexists(link):
            activate(target, link)


def reuse_local_cuda(root, requirements, checksum):
    """Check a CUDA runtime already selected by a previous ASURT installation."""
    active = root / 'current'
    settings = root / 'state'
    link = settings / 'inference-cuda'
    previous_requirements = active / 'bin/cuda-requirements.txt'
    if (not active.is_symlink() or not link.is_symlink() or not previous_requirements.is_file()
            or digest(previous_requirements) != checksum):
        return None
    cuda = link.resolve()
    if cuda.is_relative_to(root / 'inference') or not (cuda / 'onnxruntime').is_dir():
        return None
    version = re.search(r'^onnxruntime-gpu==([^\s]+)', requirements.read_text(), re.MULTILINE)
    if version is None:
        return None
    probe = '''import os
import runpy
import sys
from pathlib import Path
import onnxruntime

site, version, verifier = sys.argv[1:]
if (os.environ.get("ASURT_INFERENCE_BACKEND") != "cuda"
        or onnxruntime.__version__ != version
        or Path(onnxruntime.__file__).resolve().parent != (Path(site) / "onnxruntime").resolve()):
    sys.exit("The existing CUDA runtime does not have the expected ONNX Runtime.")
sys.argv[:] = [verifier, "verify"]
runpy.run_path(verifier, run_name="__main__")
'''
    print('Checking the CUDA runtime already used by this ASURT installation…', flush=True)
    try:
        subprocess.run(['bash', active / 'bin/asurt', 'exec', sys.executable, '-c', probe,
                        str(cuda), version.group(1), str(active / 'bin/inference.py')],
                       env=dict(os.environ, ASURT_ROOT=str(active), ASURT_STATE_ROOT=str(settings),
                                ASURT_RELEASE_CUDA_ROOT=str(cuda)), check=True, timeout=90)
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired):
        print('The existing CUDA runtime failed verification. Preparing the pinned runtime.', flush=True)
        return None
    print('Reusing the verified local CUDA runtime.', flush=True)
    return cuda


def provision_cuda(root, stack, *, verify_local):
    requirements = stack / 'bin/cuda-requirements.txt'
    checksum = digest(requirements)
    target = root / 'inference' / checksum
    if target.is_dir():
        print('Using the cached CUDA and cuDNN inference runtime.', flush=True)
        return target
    if verify_local:
        existing = reuse_local_cuda(root, requirements, checksum)
        if existing is not None:
            return existing
    target.parent.mkdir(parents=True, exist_ok=True)
    wheels = root / 'cache/cuda-wheels'
    wheels.mkdir(parents=True, exist_ok=True)
    pip = [sys.executable, '-m', 'pip', '--isolated', '--disable-pip-version-check', '--no-cache-dir']
    locked_wheels = ['--only-binary=:all:', '--no-deps', '--require-hashes', '-r', requirements]
    print('Installing the pinned CUDA and cuDNN inference runtime…', flush=True)
    try:
        subprocess.run([*pip, 'download', '--index-url', 'https://pypi.org/simple',
                        '--timeout', '120', '--retries', '5',
                        '--dest', wheels, '--find-links', wheels, *locked_wheels], check=True)
    except subprocess.CalledProcessError as error:
        raise RuntimeError('CUDA wheel download failed. Rerun the installer to reuse any completed downloads.') from error
    with tempfile.TemporaryDirectory(dir=target.parent) as temp:
        stage = Path(temp) / 'site'
        subprocess.run([*pip, 'install', '--no-index', '--find-links', wheels,
                        '--target', stage, *locked_wheels], check=True)
        stage.rename(target)
    return target


def prepare_inference(root, stack):
    mode = subprocess.check_output([sys.executable, stack / 'bin/inference.py', 'detect'], text=True).strip()
    if mode == 'cuda':
        return provision_cuda(root, stack, verify_local=True)
    if mode == 'cuda-pending':
        try:
            provision_cuda(root, stack, verify_local=False)
        except (OSError, RuntimeError, subprocess.SubprocessError) as error:
            print(f'Could not cache the optional CUDA runtime: {error}', file=sys.stderr, flush=True)
        print('ASURT will use CPU inference while CUDA is unavailable. Check for updates again after repairing the driver.',
              flush=True)
    elif mode == 'cpu':
        print('ASURT will use CPU inference.', flush=True)
    else:
        raise RuntimeError(f'Unexpected inference device result: {mode}')
    return None


def provision_torch(root, stack, profile):
    """Install a release-owned, reusable PyTorch site without touching ROS or user pip."""
    requirements = stack / 'bin/torch-runtime.json'
    spec = read_json(str(requirements))[profile]
    key = digest(requirements)
    target = root / 'torch-runtime' / key / profile
    probe = '''import pathlib, sys
import numpy as np
import torch
site, profile, version = sys.argv[1:]
assert pathlib.Path(torch.__file__).resolve().is_relative_to(pathlib.Path(site).resolve())
assert torch.__version__.split('+')[0] == version
if profile == 'gpu':
    assert torch.cuda.is_available() and torch.version.cuda == '12.8'
else:
    assert torch.version.cuda is None
device = 'cuda' if profile == 'gpu' else 'cpu'
model = torch.nn.LSTM(4, 8, batch_first=True).to(device).eval()
with torch.no_grad():
    result, _ = model(torch.zeros(1, 10, 4, device=device))
assert np.isfinite(result.cpu().numpy()).all()
print('Bundled PyTorch', torch.__version__, device, 'verified.')
'''

    def verify(site):
        env = dict(os.environ, PYTHONNOUSERSITE='1', PYTHONPATH=str(site))
        env.pop('PYTHONHOME', None)
        env.pop('LD_LIBRARY_PATH', None)
        if profile == 'gpu' and Path('/usr/lib/wsl/lib').is_dir():
            env['LD_LIBRARY_PATH'] = '/usr/lib/wsl/lib'
        if profile == 'cpu':
            env['CUDA_VISIBLE_DEVICES'] = '-1'
        subprocess.run([sys.executable, '-c', probe, str(site), profile, spec['version']],
                       check=True, env=env, timeout=120)

    if (target / '.verified').is_file():
        try:
            verify(target)
            return target
        except (OSError, subprocess.SubprocessError):
            print(f'Rebuilding the cached PyTorch {profile} runtime.', flush=True)
            (target / '.verified').unlink(missing_ok=True)
    target.parent.mkdir(parents=True, exist_ok=True)
    wheels = root / 'cache/torch-wheels'
    wheels.mkdir(parents=True, exist_ok=True)
    pip = [sys.executable, '-m', 'pip', '--isolated', '--disable-pip-version-check',
           '--cache-dir', str(wheels)]
    print(f'Preparing the ASURT PyTorch {profile} runtime (cached across module builds)…', flush=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as temporary:
        stage = Path(temporary) / 'site'
        subprocess.run([*pip, 'install', '--only-binary=:all:', '--index-url', spec['index'],
                        '--timeout', '120', '--retries', '5', '--target', str(stage),
                        f"torch=={spec['version']}+{spec['flavor']}"], check=True)
        verify(stage)
        (stage / '.verified').write_text(key + '\n')
        replace_directory(stage, target)
    return target


def prepare_torch(root, stack, cuda_root):
    if not (stack / 'bin/torch-runtime.json').is_file():
        return
    provision_torch(root, stack, 'cpu')
    if cuda_root:
        try:
            provision_torch(root, stack, 'gpu')
        except (OSError, RuntimeError, subprocess.SubprocessError) as error:
            print(f'Optional PyTorch GPU runtime unavailable; CPU remains available: {error}',
                  file=sys.stderr, flush=True)


def sensor_trace_config(data):
    header = re.search(rb"(?m)^\[/Script/Engine\.CollisionProfile\][ \t]*(\r?\n)", data)
    if header is None:
        raise ValueError("CARLA collision profiles are missing")
    start = header.end()
    end = data.find(b"\n[", start - 1)
    end = end + 1 if end >= 0 else len(data)
    profiles = data[start:end]
    sensor = b'(Channel="SensorTrace",Response=ECR_Block)'
    physics = re.search(rb'(?m)^\+EditProfiles=\(Name="?PhysicsActor"?,CustomResponses=\(([^\r\n]*)\)\)', profiles)
    if physics:
        responses = physics.group(1)
        updated, count = re.subn(rb'\(Channel="?SensorTrace"?(?:,[^)]*)?\)', sensor, responses)
        if not count:
            updated = responses + (b"," if responses else b"") + sensor
        profiles = profiles[:physics.start(1)] + updated + profiles[physics.end(1):]
    else:
        profiles = (b'+EditProfiles=(Name="PhysicsActor",CustomResponses=('
                    + sensor + b'))' + header.group(1) + profiles)
    return data[:start] + profiles + data[end:]


def enable_dynamic_prop_sensor_trace(runtime):
    """Give movable cone meshes the same CARLA sensor response as static cones."""
    config = runtime / "CarlaUE4/Config/DefaultEngine.ini"
    data = config.read_bytes()
    updated = sensor_trace_config(data)
    if updated != data:
        with tempfile.TemporaryDirectory(dir=config.parent) as temporary:
            staged = Path(temporary) / config.name
            staged.write_bytes(updated)
            shutil.copymode(config, staged)
            staged.replace(config)


def matches_runtime_archive(runtime, archive):
    entries = list(runtime.rglob("*"))
    if any(path.is_symlink() or not (path.is_dir() or path.is_file()) for path in entries):
        return False
    remaining = {path.relative_to(runtime).as_posix() for path in entries if path.is_file()}
    with tarfile.open(archive, "r:gz") as bundle:
        for item in bundle:
            if item.isdir():
                continue
            relative = PurePosixPath(item.name).as_posix()
            if not item.isfile() or relative not in remaining:
                return False
            remaining.remove(relative)
            with bundle.extractfile(item) as packaged:
                local = runtime / relative
                if relative.endswith("CarlaUE4/Config/DefaultEngine.ini"):
                    original = packaged.read()
                    if local.read_bytes() not in (original, sensor_trace_config(original)):
                        return False
                else:
                    packaged_sha = hashlib.sha256()
                    for chunk in iter(lambda: packaged.read(1024 * 1024), b""):
                        packaged_sha.update(chunk)
                    if local.stat().st_size == item.size and packaged_sha.hexdigest() == digest(local):
                        continue
                    return False
    return not remaining


def prune_superseded_runtimes(cache, current, asset):
    """Only retire managed copies that still match their verified installer archive."""
    for archive in cache.glob(f"*-{asset['file']}"):
        checksum = archive.name.split("-", 1)[0]
        if not SHA.fullmatch(checksum) or checksum == current.name or archive.is_symlink():
            continue
        old = current.with_name(checksum)
        try:
            if not archive.is_file():
                continue
            print(f"Checking superseded {asset['file']} ({checksum[:12]}) for safe removal…", flush=True)
            if digest(archive) != checksum:
                continue
            if os.path.lexists(old):
                if old.is_symlink() or not old.is_dir() or not matches_runtime_archive(old, archive):
                    continue
                with tempfile.TemporaryDirectory(prefix=".retired-", dir=current.parent) as stage:
                    old.rename(Path(stage) / checksum)
            archive.unlink()
            print(f"Removed superseded {asset['file']} ({checksum[:12]}).", flush=True)
        except (OSError, ValueError, tarfile.TarError) as error:
            print(f"Could not remove a superseded CARLA runtime: {error}", file=sys.stderr)


def prune_replaced_runtime(cache, runtime, asset, previous, installation, platform):
    """Skip the runtime scan when the update keeps the same installed copy."""
    if previous:
        old = previous / ASSET_ROOT
        new = installation / ASSET_ROOT
        try:
            if platform == "windows":
                marker = "asurt-win64-flat.txt"
                if (old / marker).read_text().strip() == (new / marker).read_text().strip():
                    return
            elif (old / "asurt-linux-flat").readlink() == (new / "asurt-linux-flat").readlink():
                return
        except OSError:
            pass
    prune_superseded_runtimes(cache, runtime, asset)


def verify_installation(candidate, settings, cuda_root):
    subprocess.run(['bash', candidate / 'bin/asurt', 'check'], check=True,
                   env=dict(os.environ, ASURT_ROOT=str(candidate), ASURT_STATE_ROOT=str(settings),
                            ASURT_EXPECT_INFERENCE_BACKEND='cuda' if cuda_root else 'cpu',
                            ASURT_RELEASE_CUDA_ROOT=str(cuda_root) if cuda_root else ''))


def ensure_windows_directx(stack):
    launch = stack / "Simulation/CARLA/Launchers"
    sys.path.insert(0, str(launch))
    try:
        from windows_interop import powershell_exe
    finally:
        sys.path.pop(0)
    script = subprocess.check_output(["wslpath", "-w", launch / "windows-directx.ps1"], text=True).strip()
    result = subprocess.run([powershell_exe(), "-NoProfile", "-NonInteractive", "-ExecutionPolicy", "Bypass",
                             "-File", script, "-Install"])
    if result.returncode:
        raise RuntimeError("Windows DirectX prerequisites could not be installed. See the setup message above.")


def launcher_matches(installation, stack, *, relocated=True):
    launch = "Simulation/CARLA/Launchers"
    bridge = "Simulation/CARLA/Bridge/Carla_ASU_Bridge/install/carla_telemetry/lib/python3.10/site-packages/carla_telemetry"
    paths = ("bin/asurt", "bin/inference.py", f"{launch}/session.py", f"{launch}/world_selection.py", f"{launch}/weather_grip.py",
             f"{launch}/road_weather.py", f"{launch}/windows_interop.py", f"{launch}/windows-server.ps1",
             f"{launch}/windows-directx.ps1", f"{launch}/process_ownership.py",
             f"{launch}/ros-parity-env.sh", f"{launch}/release_update.py", f"{bridge}/manual_control.py")
    try:
        for name in paths:
            source = stack / name
            if source.is_file():
                expected = source.read_bytes()
                if relocated and source.suffix in TEXT_TYPES:
                    expected = expected.replace(b"@ASURT_ROOT@", os.fsencode(installation))
                if (installation / name).read_bytes() != expected:
                    return False
        return True
    except OSError:
        return False


def make_root(args, root, manifest, runtime, stack_dir, cuda_root, wsl_runtime=None):
    settings = root / "state"
    platform = args.platform
    stack_key = stack_dir.name
    runtime_key = manifest["runtime"][platform]["sha256"]
    version = f"{platform}-{stack_key[:16]}-{runtime_key[:16]}"
    if wsl_runtime:
        version += f"-wslg-{manifest['runtime']['linux']['sha256'][:16]}"
    target = root / "installations" / version
    if target.is_dir() and launcher_matches(target, stack_dir):
        active = target / ASSET_ROOT
        linux_runtime = wsl_runtime or (runtime if platform == "linux" else None)
        try:
            valid = (target / ".asurt-platform").read_text().strip() == platform
            if linux_runtime:
                valid = valid and (active / "asurt-linux-flat").resolve() == linux_runtime
            if platform == "windows":
                expected = subprocess.check_output(["wslpath", "-w", str(runtime)], text=True).strip()
                valid = valid and (active / "asurt-win64-flat.txt").read_text().strip() == expected
            if valid:
                if not args.fixture:
                    verify_installation(target, settings, cuda_root)
                return target
        except (OSError, subprocess.CalledProcessError):
            pass
    if os.path.lexists(target):
        print("Repairing the installed launcher and packaged tools.", flush=True)
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as temp:
        candidate = Path(temp) / "stack"
        print("Preparing the new ASURT installation and reusing packaged binaries…", flush=True)
        stage_installation(stack_dir, candidate, target)
        active = candidate / ASSET_ROOT
        active.mkdir(parents=True, exist_ok=True)
        if platform == "windows":
            win_root = subprocess.check_output(["wslpath", "-w", str(runtime)], text=True).strip()
            (active / "asurt-win64-flat.txt").write_text(win_root + "\n")
        linux_runtime = wsl_runtime or (runtime if platform == "linux" else None)
        if linux_runtime:
            (active / "asurt-linux-flat").symlink_to(linux_runtime, target_is_directory=True)
        (candidate / ".asurt-platform").write_text(platform + "\n")
        if not args.fixture:
            print("Verifying the new ASURT installation…", flush=True)
            verify_installation(candidate, settings, cuda_root)
        replace_directory(candidate, target)
    return target


def stack_with_patch(base, patch, *, repair=False):
    target = base.parent / patched_stack_key(base.name, patch.name)
    if target.is_dir() and not repair and launcher_matches(target, patch, relocated=False):
        return target
    with tempfile.TemporaryDirectory(dir=base.parent) as temporary:
        stage = Path(temporary) / "stack"
        print("Applying the update to the cached ASURT stack…", flush=True)
        shutil.copytree(base, stage, symlinks=True, copy_function=link_release_file)
        shutil.copytree(patch, stage, symlinks=True, dirs_exist_ok=True, copy_function=link_patch_file)
        prune_retired_packages(stage)
        (stage / "Simulation/CARLA/Launchers/tools-launcher.py").unlink(missing_ok=True)
        replace_directory(stage, target)
    return target


def patched_stack_key(base, patch):
    return hashlib.sha256(f"{base}:{patch}".encode()).hexdigest()


def referenced_release_paths(root, candidates):
    config = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "asurt"
    names = {os.fsencode(path.relative_to(root)): path for path in candidates}
    if not names:
        return set()
    pattern = re.compile(b"|".join(re.escape(name) for name in sorted(names, key=len, reverse=True)))
    references = set()
    for name in ("tool-paths.json", "module-sources.json"):
        try:
            settings = read_json(str(config / name))
        except FileNotFoundError:
            continue
        if not isinstance(settings, dict):
            raise ValueError(f"Expected an object in {config / name}")
        references.update(pattern.findall(os.fsencode(json.dumps(settings, ensure_ascii=False))))
        if name == "tool-paths.json":
            paths = settings.values()
        else:
            paths = (entry.get(key) for entry in settings.values() if isinstance(entry, dict)
                     for key in ("binary", "setup", "source"))
        for value in paths:
            if isinstance(value, str) and value:
                try:
                    path = (root / "workspace" / Path(value).expanduser()).resolve()
                except (OSError, RuntimeError):
                    continue
                references.update(pattern.findall(os.fsencode(path)))
    for process in Path("/proc").iterdir():
        try:
            if not process.name.isdecimal() or process.stat().st_uid != os.getuid():
                continue
            for name in ("cmdline", "environ", "cwd", "exe"):
                entry = process / name
                try:
                    data = os.fsencode(entry.readlink()) if name in ("cwd", "exe") else entry.read_bytes()
                except OSError:
                    continue
                references.update(pattern.findall(data))
        except OSError:
            continue
    return {names[name] for name in references}


def superseded_release_paths(root, installation, previous=None, *, assets=()):
    """List only installer-owned directories outside the active and rollback releases."""
    if not (root / "current").is_symlink() or (root / "current").resolve() != installation:
        return []

    directories = {}
    for name, pattern in (("installations", INSTALLATION), ("stacks", SHA), ("stack-patches", SHA)):
        parent = root / name
        directories[name] = {
            path for path in parent.iterdir()
            if pattern.fullmatch(path.name) and not path.is_symlink() and path.is_dir()
            and (path / "bin/asurt").is_file()
            and (name != "installations" or (path / ".asurt-platform").is_file())
        } if parent.is_dir() and not parent.is_symlink() else set()

    installations, stacks, patches = (directories[name] for name in ("installations", "stacks", "stack-patches"))
    if installation not in installations:
        return []
    older = installations - {installation}
    if previous not in older:
        previous = max(older, key=lambda path: (path.stat().st_mtime_ns, path.name), default=None)
    keep = {installation, previous, *assets}
    keep.update(referenced_release_paths(root, installations | stacks | patches))
    for path in installations & keep:
        prefix = INSTALLATION.fullmatch(path.name)[1]
        keep.update(stack for stack in stacks if stack.name.startswith(prefix))
    retained_keys = {path.name for path in stacks & keep}
    for patch in patches:
        for base in stacks:
            if patched_stack_key(base.name, patch.name) in retained_keys:
                keep.update((base, patch))
    return [path for group in (installations, stacks, patches) for path in sorted(group - keep)]


def prune_old_release_stacks(root, installation, previous=None, *, assets=()):
    try:
        superseded = superseded_release_paths(root, installation, previous, assets=assets)
    except (OSError, ValueError) as error:
        print(f"Could not check for superseded ASURT stacks: {error}", file=sys.stderr)
        return
    for path in superseded:
        try:
            if path.is_symlink() or path.resolve() != path:
                continue
            print(f"Removing superseded ASURT copy {path.relative_to(root)}…", flush=True)
            shutil.rmtree(path)
        except OSError as error:
            print(f"Could not remove superseded ASURT copy {path}: {error}", file=sys.stderr)


def ask(label, policy):
    if policy == "all":
        return True
    if policy == "none" or not sys.stdin.isatty():
        print(f"Optional map available: {label}")
        return False
    return input(f"Download {label}? [y/N] ").strip().casefold() in {"y", "yes"}


def update_maps(args, root, runtime, wsl_runtime=None, *, launchers=None):
    local = args.manifest and not args.manifest.startswith("https://")
    if args.catalog:
        source = args.catalog
    elif local:
        source = str(Path(args.manifest).resolve().parent / "asurt-maps.json")
        if not Path(source).exists():
            return
    elif args.github_cli:
        branch = quote(args.branch, safe="")
        endpoint = f"repos/{args.repository}/contents/asurt-maps.json?ref={branch}"
        result = subprocess.run(["gh", "api", endpoint, "-H", "Accept: application/vnd.github.raw"],
                                capture_output=True, text=True)
        if result.returncode:
            if "HTTP 404" in result.stderr:
                return
            raise ValueError(f"Could not fetch the private map catalog: {result.stderr.strip()}")
        source = None
        catalog = json.loads(result.stdout)
    else:
        branch = quote(args.branch, safe="")
        source = f"https://raw.githubusercontent.com/{args.repository}/{branch}/asurt-maps.json"
    if source:
        try:
            catalog = read_json(source)
        except URLError as error:
            if getattr(error, "code", None) == 404 and not args.catalog and args.maps != "all":
                return
            raise
    if catalog.get("format") != 1:
        raise ValueError("Unsupported map catalog format.")
    if args.platform == "windows":
        bases = {"WindowsNoEditor": (digest(runtime / SHIP["windows"]), runtime / "WindowsNoEditor")}
        if wsl_runtime:
            bases["LinuxNoEditor"] = (digest(wsl_runtime / SHIP["linux"]), wsl_runtime)
    else:
        bases = {"LinuxNoEditor": (digest(runtime / SHIP["linux"]), runtime)}
    registry = root / "state" / "maps"
    registry.mkdir(parents=True, exist_ok=True)
    # Use the installed launcher to recognize registered packs and validate their base.
    sys.path.insert(0, str(launchers or root / "current" / "Simulation/CARLA/Launchers"))
    from map_packs import check_base, read_pack, register
    compatible_count = 0
    for item in catalog["maps"]:
        map_id = item["id"]
        if not re.fullmatch(r"[a-z][a-z0-9-]{0,47}", map_id) or map_id in {"flat-asphalt", "silverstone"}:
            raise ValueError(f"Invalid add-on map ID: {map_id!r}")
        matching = {platform: game for platform, (checksum, game) in bases.items()
                    if item["base_sha256"].get(platform) == checksum}
        if not matching:
            continue
        compatible_count += 1
        pack = registry / (map_id + ".zip")
        replaces = item.get("replaces_sha256", [])
        if not isinstance(replaces, list) or any(not isinstance(value, str) or not SHA.fullmatch(value)
                                                for value in replaces):
            raise ValueError(f"Invalid previous revision checksums: {map_id}")
        if pack.exists():
            installed = digest(pack)
            if installed == item["sha256"]:
                print(f'{item["label"]} is already installed and verified.', flush=True)
                continue
            if args.maps == "none":
                continue
            if installed not in replaces:
                try:
                    valid_local = read_pack(pack).map_id == map_id
                    with zipfile.ZipFile(pack) as local_pack:
                        valid_local = valid_local and local_pack.testzip() is None
                except (OSError, ValueError, KeyError, TypeError, zipfile.BadZipFile):
                    valid_local = False
                if valid_local:
                    print(f'{item["label"]} has a local revision. Its installed files were preserved.')
                    continue
                print(f'Repairing the damaged {item["label"]} map pack.', flush=True)
                replaces = [*replaces, installed]
        elif not ask(item["label"], args.maps):
            continue
        archive = fetch(item, args, root / "cache", search_dirs=(Path.cwd(), Path.home() / "Downloads"))
        definition = read_pack(archive)
        if definition.map_id != map_id:
            raise ValueError(f"Map ID does not match the catalog: {map_id}")
        for platform, game in matching.items():
            check_base(definition, platform, game)
        register(archive, registry, replaces=replaces)
        for checksum in replaces:
            (root / "cache" / f"{checksum}-{item['file']}").unlink(missing_ok=True)
        print(f'Added {item["label"]}.')
    if args.maps == "all" and catalog["maps"] and compatible_count == 0:
        raise ValueError("No map pack in the catalog matches the installed CARLA runtime.")


def install_standalone(args, root, manifest):
    """Install the CARLA server and maps independently of the ROS stack."""
    current = root / "current"
    runtimes = root / "runtimes"
    if os.path.lexists(current) and (not current.is_symlink() or current.resolve().parent != runtimes):
        raise ValueError("Choose a separate directory for standalone CARLA.")
    asset = manifest["runtime"]["linux"]
    runtime = runtimes / asset["sha256"]
    cache = root / "cache"
    ensure_artifact(asset, args, cache, runtime, "Simulator", shipping=SHIP["linux"])
    enable_dynamic_prop_sensor_trace(runtime)
    if args.maps != "none":
        patch_asset = manifest["stack_patch"]
        patch = root / "stack-patches" / patch_asset["sha256"]
        ensure_artifact(patch_asset, args, cache, patch, "Map installer tools")
        launchers = patch / "Simulation/CARLA/Launchers"
        update_maps(args, root, runtime, launchers=launchers)
        from map_packs import catalog, check_base, install
        for pack in catalog(root / "state/maps").values():
            check_base(pack, "LinuxNoEditor", runtime)
            install(pack, "LinuxNoEditor", runtime)
    launcher = root / "asurt-carla"
    temporary = launcher.with_suffix(".next")
    temporary.write_text(
        '#!/usr/bin/env bash\n'
        'set -e\n'
        'cd -- "$(dirname -- "$0")/current"\n'
        f'exec ./{SHIP["linux"]} -quality-level=Low -vulkan "$@"\n',
        encoding="utf-8",
    )
    temporary.chmod(0o755)
    temporary.replace(launcher)
    activate(runtime, current)
    if not args.no_shortcuts:
        standalone_shortcuts(launcher)
    print(f"ASURT CARLA {manifest['tag']} is ready. Run {launcher}")


def standalone_shortcuts(launcher):
    home = Path.home()
    data_home = Path(os.environ.get("XDG_DATA_HOME", ""))
    applications = (data_home if data_home.is_absolute() else home / ".local/share") / "applications"
    desktop = home / "Desktop"
    try:
        configured = Path(subprocess.check_output(["xdg-user-dir", "DESKTOP"], text=True, timeout=5).strip())
        if configured.is_absolute() and configured != home:
            desktop = configured
    except (OSError, subprocess.SubprocessError):
        pass

    # Escape both the desktop entry value and the quoted Exec argument.
    command = re.sub(r'(["`$\\])', r'\\\1', str(launcher)).replace("\\", "\\\\").replace("%", "%%")
    entry = ("[Desktop Entry]\nType=Application\nName=ASURT CARLA (Standalone)\n"
             f'Exec="{command}"\nIcon=applications-games\nTerminal=false\nCategories=Game;Simulation;\n')
    for folder in (applications, desktop):
        folder.mkdir(parents=True, exist_ok=True)
        shortcut = folder / "asurt-carla-standalone.desktop"
        shortcut.write_text(entry, encoding="utf-8")
        shortcut.chmod(0o755)
    if gio := shutil.which("gio"):
        try:
            subprocess.run([gio, "set", str(desktop / "asurt-carla-standalone.desktop"), "metadata::trusted", "true"],
                           stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5, check=False)
        except (OSError, subprocess.SubprocessError):
            pass


def novnc_shortcuts(root):
    home = Path.home()
    desktop = home / "Desktop"
    try:
        configured = Path(subprocess.check_output(["xdg-user-dir", "DESKTOP"], text=True, timeout=5).strip())
        if configured.is_absolute() and configured != home:
            desktop = configured
    except (OSError, subprocess.SubprocessError):
        pass
    desktop.mkdir(parents=True, exist_ok=True)
    launcher = str(root / "current/bin/asurt").replace("%", "%%")
    launcher = re.sub(r'(["`$\\])', r'\\\1', launcher).replace("\\", "\\\\")
    for filename, title, action, icon in (
        ("asurt-novnc-manager.desktop", "ASURT System Manager (noVNC)", "manager-novnc", "manager"),
        ("asurt-flatasphalt-novnc.desktop", "ASURT FlatAsphalt (noVNC)", "open-map-novnc --map flat-asphalt", "novnc"),
        ("asurt-stop-novnc.desktop", "Stop ASURT CARLA (noVNC)", "stop-novnc", "stop"),
    ):
        path = desktop / filename
        path.write_text(f'[Desktop Entry]\nType=Application\nName={title}\nExec="{launcher}" {action}\n'
                        f"Icon={root}/current/{ICON_ROOT}/{icon}.png\nTerminal=false\n", encoding="utf-8")
        path.chmod(0o755)


def migrate_legacy_mpc(root, installation):
    config = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "asurt"
    settings = config / "module-sources.json"
    if not settings.is_file():
        return
    try:
        sources = read_json(str(settings))
    except (OSError, ValueError):
        return
    if not isinstance(sources, dict):
        return
    changed = False
    for entry in sources.values():
        if (not isinstance(entry, dict) or entry.get("drive_topic") != "/drive"
                or not isinstance(entry.get("binary"), str) or entry.get("setup")):
            continue
        wrapper = Path(entry["binary"])
        if not wrapper.is_absolute() or wrapper.parts[-3:] != ("Control", "Launch", "run_mpc.sh"):
            continue
        overlay = wrapper.parent.parent / "Workspace/mpc_integration/install"
        package = overlay / "mpc_controller"
        executable = package / "lib/mpc_controller/mpc_controller_node"
        nodes = package / "share/mpc_controller/config/nodes.json"
        solver = wrapper.parent.parent / ("Modules/MPC/ASU-Racing-Team-Formula-AI-Control/"
                                          "src/mpc_controller/src/setup_solver_env.sh")
        if not all(path.is_file() for path in (wrapper, executable, nodes, solver, overlay / "setup.bash")):
            continue
        arguments = entry.get("arguments", [])
        if not isinstance(arguments, list) or any(arg not in ("output_enabled:=true", "output_enabled:=false",
                                                               "csv_enabled:=true", "csv_enabled:=false")
                                                for arg in arguments):
            continue
        try:
            configured = read_json(str(nodes))
            reference = configured["topics"]["reference_path"]
            name = configured.get("node_names", {}).get("mpc_controller", "")
        except (OSError, AttributeError, KeyError, TypeError, ValueError):
            continue
        if not isinstance(reference, str) or not re.fullmatch(r"/[A-Za-z0-9_/]+", reference):
            continue
        setup = root / "workspace/Modules/Local/MPC/carla_setup.bash"
        content = f"#!/usr/bin/env bash\nsource {shlex.quote(str(solver))}\nsource {shlex.quote(str(overlay / 'setup.bash'))}\n"
        if setup.is_file() and setup.read_text() != content:
            continue
        setup.parent.mkdir(parents=True, exist_ok=True)
        setup.write_text(content, encoding="utf-8")
        params = {"csv_enabled": "false", "use_sim_time": "true"}
        params.update(arg.split(":=", 1) for arg in arguments)
        options = [item for key, value in params.items() for item in ("-p", f"{key}:={value}")]
        if isinstance(name, str) and re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name):
            options.extend(("-r", f"__node:={name}"))
        old_input = entry.get("planner_input_topic", "")
        input_settings = entry.get("input_settings")
        remaps = input_settings.get("topics", {}) if isinstance(input_settings, dict) else {}
        if (isinstance(remaps, dict) and isinstance(old_input, str) and old_input
                and old_input != reference and old_input in remaps and reference not in remaps):
            remaps[reference] = remaps.pop(old_input)
        entry.update(binary=str(executable), setup=str(setup), planner_input_topic="",
                     detected_planner_input=reference,
                     arguments=["--ros-args", *options],
                     revision=time.time_ns())
        changed = True
    if not changed:
        return
    # An older local acceleration entry can be left unregistered after switching builds.
    registry = installation / "tools/RViz/modules.conf"
    acceleration = sources.get("control_acceleration", {})
    switches = config / "modules.json"
    try:
        disabled = read_json(str(switches)).get("enabled", {}).get("control_acceleration") is False
    except (OSError, ValueError, AttributeError):
        disabled = False
    if (isinstance(acceleration, dict) and acceleration
            and not any(acceleration.get(key) for key in ("binary", "arguments", "drive_topic", "input_settings"))
            and disabled and registry.is_file()
            and not any(line.startswith("control_acceleration|") for line in registry.read_text().splitlines())
            and not any("control_acceleration" in str(entry.get("dependencies", "")).split(",")
                        for entry in sources.values() if isinstance(entry, dict))):
        del sources["control_acceleration"]
    backup = settings.with_name(f"module-sources.before-mpc-{time.time_ns()}.json")
    shutil.copy2(settings, backup)
    temporary = settings.with_suffix(".mpc-next")
    temporary.write_text(json.dumps(sources, indent=2) + "\n", encoding="utf-8")
    temporary.chmod(settings.stat().st_mode & 0o777)
    temporary.replace(settings)
    print(f"Updated the legacy MPC registration. Backed up the previous settings to {backup}.")


def select_bundled_perception(stack):
    """Install the release's sensor builds and settings without changing team modules."""
    registry = stack / "tools/RViz/modules.conf"
    if not registry.is_file():
        return
    sensors = {fields[0] for line in registry.read_text().splitlines() if not line.startswith("#")
               if len(fields := line.split("|")) == 8 and fields[5] == "Perception" and fields[7] in ("on", "off")}
    config = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "asurt"
    settings = config / "module-sources.json"
    if not settings.is_file():
        return
    with (config / "modules.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
            sources = read_json(str(settings))
        except (OSError, ValueError):
            return
        if not isinstance(sources, dict):
            return
        changed = []
        for name, entry in list(sources.items()):
            if not isinstance(entry, dict):
                continue
            stock_id = entry.get("bundled_id", name)
            if not isinstance(stock_id, str) or stock_id not in sensors:
                continue
            selected = {key: entry[key] for key in ("bundled_id", "hidden", "input_settings") if key in entry}
            if stock_id == "zed2i" and entry.get("yolo_model_path"):
                selected["yolo_model_path"] = entry["yolo_model_path"]
            if selected == entry:
                continue
            if selected:
                sources[name] = selected
            else:
                del sources[name]
            changed.append(name)
        if changed:
            backup = settings.with_name(f"module-sources.before-sensors-{time.time_ns()}.json")
            shutil.copy2(settings, backup)
            with tempfile.TemporaryDirectory(dir=config) as temporary:
                staged = Path(temporary) / settings.name
                staged.write_text(json.dumps(sources, indent=2) + "\n", encoding="utf-8")
                staged.chmod(settings.stat().st_mode & 0o777)
                staged.replace(settings)
            print(f"Selected the release's bundled sensor builds for {', '.join(changed)}. Previous settings: {backup}.",
                  flush=True)


def linux_shortcuts(root):
    applications = Path.home() / ".local/share/applications"
    desktop = Path(subprocess.check_output(["xdg-user-dir", "DESKTOP"], text=True).strip())
    for folder in (applications, desktop):
        (folder / "asurt-tools.desktop").unlink(missing_ok=True)
    entries = {
        f"asurt-{action}.desktop": (
            name, f'"{root}/current/bin/asurt" {action}', f"{root}/current/{ICON_ROOT}/{action}.png",
        )
        for name, action in ACTIONS.items()
    }
    start_icon = f"{root}/current/{ICON_ROOT}/start.png"
    open_map = f'"{root}/current/bin/asurt" open-map --map'
    entries["asurt-start.desktop"] = ("ASURT FlatAsphalt", f"{open_map} flat-asphalt", start_icon)
    sys.path.insert(0, str(root / "current" / "Simulation/CARLA/Launchers"))
    from map_packs import catalog as registered_maps
    silverstone = registered_maps(root / "state/maps").get("silverstone-section")
    if silverstone and "LinuxNoEditor" in silverstone.data["platforms"]:
        entries["asurt-silverstone.desktop"] = (
            "ASURT Silverstone Split", f"{open_map} silverstone-section", start_icon)
    entries["asurt-workspace.desktop"] = (
        "ASURT Workspace", f'xdg-open "{root}/workspace"', "folder",
    )
    for filename, (name, command, icon) in entries.items():
        data = (f"[Desktop Entry]\nType=Application\nName={name}\nExec={command}\nIcon={icon}\n"
                "Terminal=false\nCategories=Development;Education;\n")
        for folder in (applications, desktop):
            folder.mkdir(parents=True, exist_ok=True)
            shortcut = folder / filename
            shortcut.write_text(data)
            shortcut.chmod(0o755)
    for folder in (applications, desktop):
        legacy = folder / "CARLA System Manager.desktop"
        if not legacy.is_file():
            continue
        data = legacy.read_text(encoding="utf-8")
        old_entry = Path.home() / "ASURT/tools/Control Center/launch.sh"
        if any(line.startswith("Exec=") and str(old_entry) in line for line in data.splitlines()):
            legacy.write_text((folder / "asurt-manager.desktop").read_text(encoding="utf-8"),
                              encoding="utf-8")


def windows_shortcut_icons(installation, windows_root):
    destination = windows_root / "shortcut-icons"
    destination.mkdir(parents=True, exist_ok=True)
    for action in (*ACTIONS.values(), "start-wslg", "silverstone-split"):
        icon = {"start-wslg": "wslg", "start-novnc": "novnc", "novnc-viewer": "novnc"}.get(action, action)
        shutil.copyfile(installation / ICON_ROOT / f"{icon}.ico", destination / f"{action}.ico")


def record_release(state, args, manifest):
    path = state / "release-installation.json"
    production = args.repository.casefold() == PRODUCTION_REPOSITORY.casefold()
    if not args.github_cli and (not production or
                                (args.manifest and not args.manifest.startswith("https://"))):
        path.unlink(missing_ok=True)
        return
    bases = {}
    if args.platform == "windows":
        bases["WindowsNoEditor"] = manifest["runtime"]["windows"]["shipping_sha256"]
    if args.platform == "linux" or args.with_wsl_runtime:
        bases["LinuxNoEditor"] = manifest["runtime"]["linux"]["shipping_sha256"]
    catalog = args.catalog
    if catalog and not catalog.startswith("https://"):
        catalog = str(Path(catalog).resolve())
    data = dict(tag=manifest["tag"], platform=args.platform, repository=args.repository,
                branch=args.branch, base_sha256=bases, catalog=catalog)
    temporary = path.with_suffix(".next")
    temporary.write_text(json.dumps(data, indent=2) + "\n")
    temporary.replace(path)
    (state / "update-channel.json").unlink(missing_ok=True)


def select_release_repository(args, manifest):
    # The transition release serves the bootstrap from the former repository.
    # Its manifest directs subsequent downloads and the install receipt to production.
    if (args.github_cli and args.repository.casefold() == LEGACY_REPOSITORY.casefold()
            and manifest.get("repository") == PRODUCTION_REPOSITORY):
        args.repository = PRODUCTION_REPOSITORY
        args.branch = "main"
    if args.repository.casefold() == PRODUCTION_REPOSITORY.casefold():
        args.github_cli = False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--repository", default="")
    parser.add_argument("--manifest")
    parser.add_argument("--metadata", type=Path, help=argparse.SUPPRESS)
    parser.add_argument("--github-cli", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--with-wsl-runtime", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--catalog")
    parser.add_argument("--branch", default="main")
    parser.add_argument("--root", type=Path)
    parser.add_argument("--windows-root", type=Path)
    parser.add_argument("--platform", choices=SHIP, default="linux")
    parser.add_argument("--maps", choices=("ask", "all", "none"), default="ask")
    parser.add_argument("--no-shortcuts", action="store_true")
    parser.add_argument("--standalone", action="store_true")
    parser.add_argument("--fixture", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not (args.manifest and not args.manifest.startswith("https://")) and not REPO.fullmatch(args.repository):
        parser.error("Supply the GitHub owner/repository.")
    if args.platform == "windows" and args.windows_root is None:
        parser.error("A Windows installation directory is required.")
    if args.github_cli and (args.manifest or not args.metadata):
        parser.error("Authenticated downloads require the downloaded release metadata.")
    if args.with_wsl_runtime and args.platform != "windows":
        parser.error("The additional WSL runtime applies to the Windows installer.")
    if args.standalone and (args.platform != "linux" or args.windows_root):
        parser.error("Standalone CARLA requires the Linux platform.")
    default = Path.home() / ".local/share" / ("asurt-carla" if args.standalone else "asurt")
    root = (args.root or default).expanduser().resolve()
    log = root / "state/log/carla"
    log.mkdir(parents=True, exist_ok=True)
    source = args.manifest or f"https://github.com/{args.repository}/releases/latest/download/asurt-release.json"
    manifest = read_json(str(args.metadata)) if args.metadata else read_json(source)
    if manifest.get("format") != 1:
        raise ValueError("Unsupported ASURT release format.")
    select_release_repository(args, manifest)
    args.tag = manifest["tag"]
    if args.repository.casefold() == PRODUCTION_REPOSITORY.casefold():
        channel = manifest.get("channel", "main")
        tags = {"main": r"v?\d+(?:\.\d+)+(?:-flat)?", "testing": r"testing-\d+"}
        if channel != args.branch or channel not in tags or not re.fullmatch(tags[channel], args.tag):
            raise ValueError("The installer channel and ASURT release manifest do not match.")
    with (log / "session.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Stop the ASURT simulator before installing an update.") from None
        if args.standalone:
            install_standalone(args, root, manifest)
            return
        print(f"Preparing ASURT {args.tag}. Cached files will be reused where they match.", flush=True)
        runtime_asset = manifest["runtime"][args.platform]
        stack_asset = manifest["stack"]
        runtime_root = args.windows_root.resolve() if args.windows_root else root
        runtime = runtime_root / "runtimes" / runtime_asset["sha256"]
        stack = root / "stacks" / stack_asset["sha256"]
        stack_assets = [stack]
        cache = root / "cache"
        ensure_artifact(runtime_asset, args, cache, runtime, "Simulator", shipping=SHIP[args.platform])
        stack_repaired = ensure_artifact(stack_asset, args, cache, stack, "Modules and tools")
        patch_asset = manifest.get("stack_patch")
        if patch_asset:
            patch = root / "stack-patches" / patch_asset["sha256"]
            stack_assets.append(patch)
            patch_repaired = ensure_artifact(patch_asset, args, cache, patch, "Editable workspace update")
        wsl_runtime = None
        if args.with_wsl_runtime:
            wsl_asset = manifest["runtime"]["linux"]
            wsl_runtime = root / "runtimes" / wsl_asset["sha256"]
            ensure_artifact(wsl_asset, args, cache, wsl_runtime, "WSLg simulator", shipping=SHIP["linux"])
        if patch_asset:
            stack = stack_with_patch(stack, patch, repair=stack_repaired or patch_repaired)
        if args.platform == "windows" and not args.fixture:
            ensure_windows_directx(stack)
        cuda_root = None if args.fixture else prepare_inference(root, stack)
        if not args.fixture:
            prepare_torch(root, stack, cuda_root)
        installation = make_root(args, root, manifest, runtime, stack, cuda_root, wsl_runtime)
        enable_dynamic_prop_sensor_trace(runtime / "WindowsNoEditor" if args.platform == "windows" else runtime)
        if wsl_runtime:
            enable_dynamic_prop_sensor_trace(wsl_runtime)
        if args.platform == "windows":
            windows_shortcut_icons(installation, runtime_root)
        cuda_link = root / 'state/inference-cuda'
        if cuda_root:
            activate(cuda_root, cuda_link)
        else:
            cuda_link.unlink(missing_ok=True)
        print("Updating the editable workspace…", flush=True)
        seed_workspace(root, stack, installation)
        migrate_legacy_mpc(root, installation)
        current = root / "current"
        previous = current.resolve() if current.is_symlink() else None
        if previous != installation:
            select_bundled_perception(stack)
        activate(installation, current)
        record_release(root / "state", args, manifest)
        if previous and previous != installation:
            close_previous_manager(current, previous)
        try:
            update_maps(args, root, runtime, wsl_runtime)
        except (OSError, ValueError, KeyError, subprocess.CalledProcessError, zipfile.BadZipFile) as error:
            if args.maps == "all":
                raise RuntimeError(f"Base and tools installed. The requested map packs could not be installed: {error}") from error
            print(f"Base and tools installed. Silverstone or another optional map could not be installed: {error}\n"
                  "Rerun the installer with --maps all (Windows: -Maps all) to retry.", file=sys.stderr)
        prune_replaced_runtime(cache, runtime, runtime_asset, previous, installation, args.platform)
        if wsl_runtime:
            prune_replaced_runtime(cache, wsl_runtime, wsl_asset, previous, installation, "linux")
        prune_old_release_stacks(root, installation, previous, assets=stack_assets)
        if args.platform == "linux" and not args.no_shortcuts:
            linux_shortcuts(root)
        elif args.platform == "windows" and wsl_runtime and not args.fixture:
            novnc_shortcuts(root)
    print(f"ASURT {args.tag} is active at {root}.")
    print(f"Open ASURT Workspace: {root / 'workspace'}")
    print("  Modules/   ROS packages, parameters, and launch scripts")
    print("  tools/     System Manager, RViz configurations, and other desktop tools")
    print("  Assets/    Track CSVs and JSON, road descriptions, props, and installed map packs")
    print("  Settings/  Module settings and tool path overrides")


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, KeyError, RuntimeError, subprocess.CalledProcessError, tarfile.TarError, zipfile.BadZipFile) as error:
        sys.exit(f"ASURT installer: {error}")
