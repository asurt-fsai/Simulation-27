"""Stage imported ROS sources and builds in the editable workspace."""

from dataclasses import dataclass
from pathlib import Path, PurePosixPath
import hashlib
import json
import os
import re
import shlex
import shutil
import stat
import subprocess
import tempfile
import time
from urllib.parse import quote, unquote, urlsplit
from urllib.request import urlopen
import xml.etree.ElementTree as ET
import zipfile
import zlib


ROSDEP_TYPES = ("build", "build_export", "buildtool", "buildtool_export", "exec")
EUFS_MSGS_REVISION = "d9eaac3f7f85a11ff186e33ef28099d27314a646"
# This package is distributed as ROS source by EUFS rather than through rosdep.
ROS_SOURCE_ARCHIVES = {
    "eufs_msgs": (
        f"https://gitlab.com/eufs/public/eufs_msgs/-/archive/{EUFS_MSGS_REVISION}/eufs_msgs-{EUFS_MSGS_REVISION}.zip",
        "2ab6cc219f037cf508a258e9d5ce9fc874fc58dc9d05ec33c943988340afb1d8",
    ),
}


@dataclass(frozen=True)
class GitHubLink:
    url: str
    name: str
    kind: str = ""
    ref_path: tuple = ()

    @property
    def page(self):
        if not self.kind:
            return self.url
        return "/".join((self.url.removesuffix(".git"), self.kind, *(quote(part, safe="") for part in self.ref_path)))


def github_link(value):
    value = value.strip().strip("\ufeff\u200b").strip()
    # Copying a link from a chat or README can include Markdown markup.
    markdown = re.fullmatch(r"\[[^\]\r\n]*\]\(\s*(<[^>\r\n]+>|[^\s\r\n]+)\s*\)", value)
    if markdown:
        value = markdown[1]
    if value.startswith("<") and value.endswith(">"):
        value = value[1:-1].strip()
    if value.startswith("github.com/"):
        value = "https://" + value
    ssh = re.fullmatch(r"git@github\.com:([A-Za-z0-9_.-]+)/([A-Za-z0-9_.-]+)", value)
    if ssh:
        owner, repository = ssh.groups()
        kind, extra = "", []
    else:
        link = urlsplit(value)
        if link.scheme not in ("https", "http") or link.netloc.lower() not in ("github.com", "www.github.com"):
            raise ValueError("Paste a github.com repository, branch, tag, commit, or pull request link.")
        parts = unquote(link.path).strip("/").split("/")
        if len(parts) < 2:
            raise ValueError("The GitHub link needs an owner and repository.")
        owner, repository = parts[:2]
        kind, *extra = parts[2:] or [""]
        if kind == "releases" and extra[:1] == ["tag"]:
            kind, extra = "tree", extra[1:]
        elif kind not in ("tree", "blob", "commit", "pull"):
            kind, extra = "", []
    for part in (owner, repository):
        if part in ("", ".", "..") or not re.fullmatch(r"[A-Za-z0-9_.-]+", part):
            raise ValueError("Invalid GitHub owner or repository.")
    repository = repository.removesuffix(".git")
    if not repository or repository in (".", ".."):
        raise ValueError("Invalid GitHub repository name.")
    if kind not in ("", "tree", "blob", "commit", "pull") or (kind and not extra):
        raise ValueError("Use a repository link or a branch, tag, commit, or pull request link.")
    if any(part in ("", ".", "..") or any(ord(char) < 32 for char in part) for part in extra):
        raise ValueError("Invalid path in the GitHub link.")
    if kind == "pull" and (not extra[0].isdigit() or extra[0].startswith("0")):
        raise ValueError("Invalid GitHub pull request number.")
    if kind == "commit" and not re.fullmatch(r"[0-9a-fA-F]{7,40}", extra[0]):
        raise ValueError("Invalid GitHub commit hash.")
    url = f"git@github.com:{owner}/{repository}.git" if ssh else f"https://github.com/{owner}/{repository}.git"
    return GitHubLink(url, repository, kind, tuple(extra))


def run_command(command, log, *, env=None, timeout=None, capture=True, cwd=None):
    result = subprocess.run(command, stdout=subprocess.PIPE if capture else log, stderr=log, text=True,
                            env=env, timeout=timeout, check=False, cwd=cwd)
    if result.stdout:
        log.write(result.stdout)
        log.flush()
    if result.returncode:
        raise RuntimeError(f"{Path(command[0]).name} exited with code {result.returncode}.")
    return (result.stdout or "").strip()


def child_path(root, path):
    candidate = (root / path).resolve()
    if not candidate.is_relative_to(root.resolve()):
        raise ValueError("The selected source folder must be inside the checkout.")
    return candidate


def checkout(link, source, log, previous):
    git = shutil.which("git")
    if not git:
        raise RuntimeError("Git is required to import a GitHub module.")
    env = dict(os.environ, GIT_TERMINAL_PROMPT="0")
    config = []
    if link.url.startswith("https://"):
        for cli in ("gh", "gh.exe"):
            gh = shutil.which(cli)
            if gh and subprocess.run([gh, "auth", "status", "--hostname", "github.com"],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                                     timeout=15, check=False).returncode == 0:
                config = ["-c", f"credential.https://github.com.helper=!{shlex.quote(gh)} auth git-credential"]
                break

    def command(*args):
        invocation = ["-C", str(source), *args]
        try:
            return run_command([git, *config, *invocation], log, env=env, timeout=300)
        except (RuntimeError, subprocess.TimeoutExpired):
            remote = args[0] == "ls-remote" or (args[0] == "fetch" and "origin" in args)
            if not remote or not link.url.startswith("https://"):
                raise
            log.write("Retrying the GitHub request over HTTP/1.1.\n")
            log.flush()
            return run_command([git, *config, "-c", "http.version=HTTP/1.1", *invocation],
                               log, env=env, timeout=300)

    if previous and Path(previous["source"]).is_dir():
        status = run_command([git, "-C", previous["source"], "status", "--porcelain"], log, timeout=30)
        if status:
            raise ValueError("The current checkout has local edits. Commit or stash them before updating from GitHub.")
    source.mkdir()
    command("init", "--quiet")
    command("remote", "add", "origin", link.url)
    ref, subpath = "HEAD", ()
    if link.kind in ("tree", "blob"):
        refs = {line.split("\t", 1)[1] for line in command("ls-remote", "--heads", "--tags", "origin").splitlines()
                if "\t" in line}
        for length in range(len(link.ref_path), 0, -1):
            candidate = "/".join(link.ref_path[:length])
            matches = [f"refs/{prefix}/{candidate}" for prefix in ("heads", "tags")]
            ref = next((item for item in matches if item in refs), "")
            if ref:
                subpath = link.ref_path[length:]
                break
        if not ref:
            ref = link.ref_path[0]
            subpath = link.ref_path[1:]
        if link.kind == "blob":
            subpath = subpath[:-1]
    elif link.kind == "commit":
        ref = link.ref_path[0]
    elif link.kind == "pull":
        ref = f"refs/pull/{link.ref_path[0]}/head"
    try:
        command("fetch", "--depth=1", "--no-tags", "origin", "--", ref)
        command("checkout", "--quiet", "--detach", "FETCH_HEAD")
        command("submodule", "update", "--init", "--recursive")
    except RuntimeError as error:
        raise RuntimeError(f"{error} Check the link and your Git credentials. Private repositories can use gh auth login.") from error
    commit = command("rev-parse", "HEAD")
    changes = ""
    if previous and Path(previous["source"]).is_dir() and previous.get("commit"):
        command("fetch", "--no-tags", "--update-shallow", "--", previous["source"], previous["commit"])
        changes = command("diff", "--stat", "FETCH_HEAD", "HEAD")
        command("diff", "FETCH_HEAD", "HEAD")
    selected = child_path(source, Path(*subpath))
    if not selected.is_dir():
        raise ValueError("The GitHub link does not point to a source folder.")
    return selected, commit, changes


def prepare_steps(metadata_by_folder):
    scripts = {}
    for folder, metadata in metadata_by_folder.items():
        if "prepare" in metadata:
            script = child_path(folder, metadata["prepare"])
            if not script.is_file():
                raise ValueError(f"The module's preparation script does not exist: {script}")
        else:
            # A repository may ship a solver build script with no ASURT metadata.
            script = next(
                (directory / name for directory in (folder, folder / "scripts", folder / "src")
                 for name in ("build_solver.sh", "build_solvers.sh") if (directory / name).is_file()),
                None,
            )
            if script is None:
                continue
            script = child_path(folder, script)
        scripts.setdefault(script, folder)
    return scripts


def failed_blasfeo_project(staged, log, start):
    """Identify the missing-kernel failure in an AVX-512 build of vendored BLASFEO."""
    log.flush()
    with open(log.name, encoding="utf-8", errors="replace") as output:
        output.seek(start)
        if not any("undefined reference" in line and "kernel_" in line for line in output):
            return None
    # CMake records physical paths even when the importer entered through Modules.
    staged = staged.resolve()
    for cache in staged.rglob("CMakeCache.txt"):
        values = dict(line.split("=", 1) for line in cache.read_text(errors="replace").splitlines()
                      if "=" in line and not line.startswith(("#", "//")))
        targets = (values.get("TARGET:STRING"), values.get("TARGET:UNINITIALIZED"))
        if values.get("CMAKE_PROJECT_NAME:STATIC") != "blasfeo" or "X64_INTEL_SKYLAKE_X" not in targets:
            continue
        if source := values.get("CMAKE_HOME_DIRECTORY:INTERNAL"):
            project = (Path(source) / "CMakeLists.txt").resolve()
            if project.is_relative_to(staged) and project.is_file():
                return project.relative_to(staged)
    return None


def use_compatible_blasfeo(project):
    cpu_flags = [set(line.partition(":")[2].split()) for line in Path("/proc/cpuinfo").read_text().splitlines()
                 if line.partition(":")[0].strip() == "flags"]
    avx2_fma = bool(cpu_flags) and all({"avx2", "fma"} <= flags for flags in cpu_flags)
    target = "X64_INTEL_HASWELL" if avx2_fma else "GENERIC"
    native_flags = r"-march=[^ \t]+|-mavx512[^ \t]*|-DUSE_AVX512(=[^ \t]+)?"
    if not avx2_fma:
        native_flags += r"|-mavx2|-mfma|-DUSE_(AVX2|FMA)(=[^ \t]+)?"
    source = project.read_text(encoding="utf-8")
    declaration = re.search(r"(?im)^[ \t]*project\([ \t]*blasfeo\b[^)\n]*\)", source)
    if not declaration:
        raise RuntimeError("Could not apply the BLASFEO CPU fallback to this CMake project.")
    index = declaration.end()
    # Override the vendor's explicit -DTARGET in the disposable source copy.
    override = (
        f'\nset(TARGET "{target}" CACHE STRING "ASURT CPU fallback" FORCE)\n'
        "foreach(language C CXX ASM)\n"
        f'  string(REGEX REPLACE "(^|[ \\t])({native_flags})" "" '
        'CMAKE_${language}_FLAGS "${CMAKE_${language}_FLAGS}")\n'
        "endforeach()\n"
    )
    project.write_text(source[:index] + override + source[index:], encoding="utf-8")
    return target


def prepare_build(prefix, checkout, build, steps, metadata, env, log):
    compatibility_project = None
    replacement = None
    for attempt in (build, build / "prepare-retry"):
        # Preserve the imported source and never retry using partial build outputs.
        staged = attempt / "source"
        shutil.copytree(checkout, staged, symlinks=True)
        dependency_prefix = attempt / "dependencies"
        env.update(ASURT_MODULE_BUILD_DIR=str(attempt), ASURT_MODULE_DEPENDENCY_PREFIX=str(dependency_prefix))
        locations = [dependency_prefix]
        if compatibility_project:
            target = use_compatible_blasfeo(staged / compatibility_project)
            log.write(f"Retrying BLASFEO with the compatible CPU target {target}.\n")
        try:
            for script, folder in steps.items():
                chosen = replacement[1] if replacement and script == replacement[0] else script
                staged_script = staged / chosen.relative_to(checkout)
                log.write(f"Preparing dependencies with {chosen.relative_to(checkout)}\n")
                log.flush()
                start = log.tell()
                run_command([*prefix, "bash", str(staged_script)], log, env=env,
                            cwd=staged / folder.relative_to(checkout), capture=False)
                locations.append(staged_script.parent / "install")
            return staged, locations
        except RuntimeError:
            if attempt != build:
                raise
            if fallback := metadata[folder].get("prepare_fallback"):
                alternative = child_path(folder, fallback)
                if not alternative.is_file() or alternative == script:
                    raise ValueError(f"Invalid module preparation fallback: {alternative}")
                replacement = (script, alternative)
                log.write(f"Retrying with the module's preparation fallback {fallback}.\n")
            else:
                compatibility_project = failed_blasfeo_project(staged, log, start)
                if not compatibility_project:
                    raise


def discover_ros_packages(prefix, source, log_dir, env, log):
    listing = run_command([*prefix, "colcon", "--log-base", str(log_dir), "list",
                           "--base-paths", str(source)], log, env=env)
    packages = {}
    for line in listing.splitlines():
        fields = line.split("\t")
        if len(fields) != 3:
            continue
        package, path, kind = fields
        if kind.startswith("(ros.") and re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", package):
            candidate = Path(path).resolve()
            if candidate.is_relative_to(source.resolve()):
                if package in packages and packages[package] != candidate:
                    raise ValueError(f"Multiple ROS source folders declare package {package}.")
                packages[package] = candidate
    return packages


def repository_packages(prefix, metadata_by_folder, build, env, log):
    manifests = {}
    for folder, metadata in metadata_by_folder.items():
        filename = metadata.get("ros_repositories", "dependencies.repos")
        manifest = child_path(folder, filename)
        if manifest.is_file():
            manifests[manifest] = None
        elif "ros_repositories" in metadata:
            raise ValueError(f"The module's ROS repositories file does not exist: {manifest}")
    if not manifests:
        return {}
    if not shutil.which("vcs"):
        raise RuntimeError("Install python3-vcstool using the ASURT installer to import ROS source repositories.")

    import yaml
    packages = {}
    for index, manifest in enumerate(manifests, start=1):
        try:
            configuration = yaml.safe_load(manifest.read_text(encoding="utf-8"))
        except yaml.YAMLError as error:
            raise ValueError(f"Invalid ROS repositories file {manifest}: {error}") from error
        repositories = configuration.get("repositories") if isinstance(configuration, dict) else None
        if not isinstance(repositories, dict):
            raise ValueError(f"Expected a ROS repositories mapping in {manifest}.")
        directories = set()
        for name, entry in repositories.items():
            path = PurePosixPath(name) if isinstance(name, str) else PurePosixPath()
            if (not path.parts or path.is_absolute() or ".." in path.parts or "\\" in str(path)
                    or "\0" in str(path) or path in directories or not isinstance(entry, dict)
                    or entry.get("type") != "git"):
                raise ValueError(f"Expected a Git repository at a relative folder in {manifest}: {name!r}")
            directories.add(path)
        if any(directories.intersection(path.parents) for path in directories):
            raise ValueError(f"ROS repositories cannot be nested inside one another in {manifest}.")
        if not repositories:
            continue
        directory = build / "repositories" / str(index)
        directory.mkdir(parents=True)
        log.write(f"Importing ROS repositories from {manifest}\n")
        log.flush()
        run_command(["vcs", "import", "--input", str(manifest), "--recursive", str(directory)],
                    log, env=dict(env, GIT_TERMINAL_PROMPT="0"), timeout=600, capture=False)
        for name, folder in discover_ros_packages(prefix, directory, build / "log", env, log).items():
            if name in packages:
                raise ValueError(f"Multiple ROS repositories provide package {name}.")
            packages[name] = folder
    return packages


def declared_ros_dependencies(folders, env):
    tags = {"depend", "run_depend", *(f"{kind}_depend" for kind in ROSDEP_TYPES)}
    requested = set()
    for folder in folders:
        for element in ET.parse(folder / "package.xml").getroot():
            name = (element.text or "").strip()
            if element.tag not in tags or not name:
                continue
            if condition := element.get("condition"):
                from catkin_pkg.condition import evaluate_condition
                context = dict(env, ROS_VERSION="2", ROS_DISTRO="humble", ROS_PYTHON_VERSION="3")
                if not evaluate_condition(condition, context):
                    continue
            requested.add(name)
    return requested


def ros_source_dependencies(prefix, packages, build, env, log, *, repositories=None):
    repositories = repositories or {}
    requested = declared_ros_dependencies(packages.values(), env)
    sources = {}
    while missing := (requested & repositories.keys()) - packages.keys() - sources.keys():
        selected = {name: repositories[name] for name in sorted(missing)}
        sources.update(selected)
        requested.update(declared_ros_dependencies(selected.values(), env))
    requested = (requested & ROS_SOURCE_ARCHIVES.keys()) - packages.keys() - sources.keys()
    if not requested:
        return sources
    probe = ("from ament_index_python.packages import get_packages_with_prefixes; "
             "import sys; packages = get_packages_with_prefixes(); "
             "print(*[name for name in sys.argv[1:] if name in packages], sep='\\n')")
    installed = run_command([*prefix, "/usr/bin/python3", "-c", probe, *sorted(requested)], log, env=env)
    for name in sorted(requested - set(installed.splitlines())):
        url, checksum = ROS_SOURCE_ARCHIVES[name]
        log.write(f"Downloading ROS source dependency {name} from {url}\n")
        log.flush()
        with urlopen(url, timeout=45) as response:
            contents = response.read(1024 * 1024)
        if hashlib.sha256(contents).hexdigest() != checksum:
            raise ValueError(f"The downloaded ROS source archive failed verification: {name}.")
        archive = build / f"{name}.zip"
        archive.write_bytes(contents)
        sources[name] = extract_zip(archive, build)
    return sources


def install_ros_dependencies(prefix, sources, output, env, log):
    if not shutil.which("rosdep"):
        raise RuntimeError("Install python3-rosdep using the ASURT installer before building imported modules.")
    ros_home = Path(env.get("ROS_HOME", Path.home() / ".ros"))
    if not (ros_home / "rosdep/sources.cache/index").is_file():
        if not env.get("ROSDEP_SOURCE_PATH") and not Path("/etc/ros/rosdep/sources.list.d/20-default.list").is_file():
            sources = ros_home / "asurt-rosdep-sources"
            sources.mkdir(parents=True, exist_ok=True)
            url = "https://raw.githubusercontent.com/ros/rosdistro/master/rosdep/sources.list.d/20-default.list"
            with urlopen(url, timeout=30) as response:
                (sources / "20-default.list").write_bytes(response.read())
            env["ROSDEP_SOURCE_PATH"] = str(sources)
        run_command([*prefix, "rosdep", "update", "--rosdistro", "humble"], log, env=env, timeout=180)

    # ament_python is a colcon build type provided by the installed tooling.
    options = ["--from-paths", *map(str, sources), "--ignore-src", "--rosdistro", "humble",
               "--skip-keys", "ament_python", "--as-root", "pip:false"]
    for kind in ROSDEP_TYPES:
        options += ["-t", kind]
    command = [*prefix, "rosdep", "install", *options, "-y"]
    plan = run_command([*command, "--simulate"], log, env=env, timeout=90)
    installers = re.findall(r"^#\[([^\]]+)\] Installation commands:", plan, flags=re.MULTILINE)
    if not installers:
        return
    sudo = shutil.which("sudo")
    if (set(installers) == {"pip"} or os.geteuid() == 0
            or (sudo and subprocess.run([sudo, "-n", "true"], stdout=log, stderr=log, check=False).returncode == 0)):
        run_command(command, log, env=env, capture=False)
    else:
        try:
            dependency_terminal(command, output, env, log)
        finally:
            log.seek(0, os.SEEK_END)


def dependency_terminal(command, output, env, log):
    from release_update import linux_terminals, windows_terminal

    result = output / "dependencies.exit"
    started = output / "dependencies.started"
    script = output / "install-dependencies.sh"
    variables = ("ASURT_ROOT", "ASURT_WORKSPACE", "ROS_HOME", "ROSDEP_SOURCE_PATH", "PIP_TARGET")
    settings = (f"{name}={env[name]}" for name in variables if name in env)
    invocation = shlex.join(["env", *settings, *command])
    output_log = shlex.quote(log.name)
    done = shlex.quote(str(result))
    temporary = shlex.quote(str(result.with_suffix(".tmp")))
    finish = f"printf '%s\\n' \"$?\" > {temporary} && mv -- {temporary} {done}"
    script.write_text("set -o pipefail\n"
                      f"trap {shlex.quote(finish)} EXIT\n"
                      "trap 'exit 130' INT TERM HUP\n"
                      f"touch {shlex.quote(str(started))}\n"
                      f"{invocation} 2>&1 | tee -a {output_log}\n", encoding="utf-8")
    action = ["bash", str(script)]
    if os.environ.get("WSL_DISTRO_NAME") or os.environ.get("WSL_INTEROP"):
        run_command(windows_terminal(action), log, timeout=15)
    else:
        terminal = next(linux_terminals(), None)
        if not terminal:
            raise RuntimeError("No desktop terminal is available to install the missing ROS packages.")
        prefix, shell_command = terminal
        subprocess.Popen([*prefix, *([shlex.join(action)] if shell_command else action)], stdout=log, stderr=log)
    deadline = time.monotonic() + 15
    while not started.exists() and time.monotonic() < deadline:
        time.sleep(.25)
    if not started.exists():
        raise RuntimeError("The dependency installer terminal did not start.")
    deadline = time.monotonic() + 600
    while not result.exists() and time.monotonic() < deadline:
        time.sleep(.5)
    if not result.is_file() or result.read_text().strip() != "0":
        raise RuntimeError("Installing the module's missing ROS dependencies failed or was cancelled.")


def workspace_build(root, workspace, checkout_source, source, name, log):
    if not shutil.which("colcon"):
        raise RuntimeError("Install the ROS build tools with sudo apt install python3-colcon-common-extensions build-essential.")
    build = Path(tempfile.mkdtemp(prefix="build-", dir=checkout_source.parent))
    install = build / "install"
    launcher = root / "bin/asurt"
    prefix = ["bash", str(launcher), "exec"] if launcher.is_file() else []
    env = dict(os.environ, ASURT_ROOT=str(root), ASURT_WORKSPACE=str(workspace))
    env.setdefault("CMAKE_BUILD_PARALLEL_LEVEL", str(min(4, os.cpu_count() or 1)))
    packages = discover_ros_packages(prefix, source, build / "log", env, log)
    if not packages:
        raise ValueError(f"{name} does not contain a ROS package that colcon can build.")
    checkout_root = checkout_source.resolve()
    folders = dict.fromkeys([checkout_root, source, *packages.values()])
    metadata_by_folder = {folder: module_metadata(folder) for folder in folders}
    steps = prepare_steps(metadata_by_folder)
    python_packages = build / "python"
    env["PIP_TARGET"] = str(python_packages)
    # The launcher resets PYTHONPATH before it sources the ROS underlay.
    prefix += ["bash", "-c", 'export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; shift; exec "$@"',
               "asurt-module-build", str(python_packages)]
    requirements = []
    for folder, metadata in metadata_by_folder.items():
        filename = metadata.get("requirements", "requirements.txt")
        requirement = child_path(folder, filename)
        if requirement.is_file() and requirement not in requirements:
            requirements.append(requirement)
        elif "requirements" in metadata and not requirement.is_file():
            raise ValueError(f"The module's requirements file does not exist: {requirement}")
    repositories = repository_packages(prefix, metadata_by_folder, build, env, log)
    source_dependencies = ros_source_dependencies(prefix, packages, build, env, log, repositories=repositories)
    install_ros_dependencies(prefix, [source, *source_dependencies.values()], build, env, log)
    if requirements:
        args = [arg for requirement in requirements for arg in ("-r", str(requirement))]
        run_command([*prefix, "/usr/bin/python3", "-m", "pip", "install", "--upgrade", *args],
                    log, env=env, cwd=source, capture=False)
    build_source = source
    overlay_paths = {}
    if steps:
        staged, dependency_locations = prepare_build(prefix, checkout_root, build, steps, metadata_by_folder, env, log)
        build_source = staged / source.relative_to(checkout_root)
        locations = [directory for directory in dict.fromkeys(dependency_locations) if directory.is_dir()]
        library_dirs = [directory / relative for directory in locations
                        for relative in ("lib", "lib64", "lib/x86_64-linux-gnu")]
        paths = {
            "CMAKE_PREFIX_PATH": locations,
            "PKG_CONFIG_PATH": [directory / "pkgconfig" for directory in library_dirs] +
                               [directory / "share/pkgconfig" for directory in locations],
            "LD_LIBRARY_PATH": library_dirs,
        }
        for variable, directories in paths.items():
            existing = [str(directory) for directory in directories if directory.is_dir()]
            if existing:
                env[variable] = os.pathsep.join([*existing, *filter(None, [env.get(variable)])])
                if variable == "LD_LIBRARY_PATH":
                    overlay_paths[variable] = existing

    run_command([*prefix, "colcon", "--log-base", str(build / "log"), "build",
                 "--base-paths", str(build_source), *map(str, source_dependencies.values()),
                 "--packages-select", *packages, *source_dependencies,
                 "--build-base", str(build / "build"), "--install-base", str(install),
                 "--event-handlers", "console_direct+", "--cmake-args", "-DBUILD_TESTING=OFF"],
                log, env=env, capture=False)
    executables = {}
    for package, directory in packages.items():
        for binary in sorted((install / package / "lib" / package).glob("*")):
            if binary.is_file() and os.access(binary, os.X_OK):
                executables[f"{package}/{binary.name}"] = (binary, directory)
    if not executables or not (install / "local_setup.bash").is_file():
        raise ValueError("The build did not install a ROS executable under lib/<package>.")
    setup = install / "local_setup.bash"
    if python_packages.is_dir():
        overlay_paths["PYTHONPATH"] = [str(python_packages)]
    if overlay_paths:
        overlay = build / "asurt_setup.bash"
        lines = [f"source {shlex.quote(str(setup))}\n"]
        for variable, directories in overlay_paths.items():
            value = shlex.quote(os.pathsep.join(directories))
            lines.append(f"export {variable}={value}${{{variable}:+:${variable}}}\n")
        overlay.write_text("".join(lines), encoding="utf-8")
        setup = overlay
    return setup, executables


def import_module(root, workspace, value, log_path, previous=None, *, rebuild=False):
    link = github_link(value)
    parent = workspace / "Modules" / "GitHub" / link.name
    parent.mkdir(parents=True, exist_ok=True)
    with log_path.open("w", encoding="utf-8") as log:
        if rebuild:
            source = Path(previous["source"])
            selected = child_path(source, previous.get("subpath", "."))
            commit, changes = previous["commit"], ""
        else:
            source = Path(tempfile.mkdtemp(prefix="checkout-", dir=parent)) / "source"
            selected, commit, changes = checkout(link, source, log, previous)
        setup, executables = workspace_build(root, workspace, source, selected, link.name, log)
    return {
        "setup": setup, "executables": executables, "changes": changes,
        "github": {"link": link.page, "source": str(source), "commit": commit,
                   "subpath": str(selected.relative_to(source.resolve()))},
    }


def extract_zip(archive, parent):
    with tempfile.TemporaryDirectory(prefix=".extract-", dir=parent) as directory:
        extracted = Path(directory) / "contents"
        extracted.mkdir()
        try:
            with zipfile.ZipFile(archive) as bundle:
                for member in bundle.infolist():
                    name = member.orig_filename
                    path = PurePosixPath(name)
                    if (path.is_absolute() or ".." in path.parts or "\\" in name or "\0" in name
                            or any(":" in part for part in path.parts)):
                        raise ValueError(f"Invalid path in ZIP archive: {name!r}")
                    if not path.parts or path.parts[0] == "__MACOSX" or ".git" in path.parts or path.name == ".DS_Store":
                        continue
                    mode = member.external_attr >> 16 if member.create_system == 3 else 0
                    kind = stat.S_IFDIR if member.is_dir() else stat.S_IFREG
                    if stat.S_IFMT(mode) not in (0, kind):
                        raise ValueError(f"ZIP archive contains a link or unsupported file type: {name!r}")
                    target = extracted.joinpath(*path.parts)
                    if member.is_dir():
                        target.mkdir(parents=True, exist_ok=True)
                        continue
                    target.parent.mkdir(parents=True, exist_ok=True)
                    with bundle.open(member) as data, target.open("xb") as output:
                        shutil.copyfileobj(data, output)
                    # ZIPs made on Linux may carry executable bits for scripts.
                    if mode & 0o111:
                        target.chmod(target.stat().st_mode | (mode & 0o111))
        except (zipfile.BadZipFile, zlib.error) as error:
            raise ValueError(f"Could not read ZIP archive {archive.name}: {error}") from error

        entries = list(extracted.iterdir())
        if not entries:
            raise ValueError(f"ZIP archive {archive.name} is empty.")
        # Downloads often wrap the project in a single top-level folder.
        project = entries[0] if len(entries) == 1 and entries[0].is_dir() else extracted
        source = Path(tempfile.mkdtemp(prefix="import-", dir=parent)) / "source"
        project.rename(source)
        return source


def import_zip(root, workspace, archive, log_path, *, previous=None):
    with log_path.open("w", encoding="utf-8") as log:
        if previous:
            source = Path(previous["source"])
            filename = previous["filename"]
            if not source.is_dir():
                raise ValueError("The extracted source folder is missing. Choose the ZIP again in Update module.")
        else:
            archive = Path(archive)
            filename = archive.name
            name = re.sub(r"[^A-Za-z0-9_.-]+", "-", archive.stem).strip(".-")[:80] or "module"
            parent = workspace / "Modules" / "ZIP" / name
            parent.mkdir(parents=True, exist_ok=True)
            log.write(f"Extracting {archive}\n")
            log.flush()
            source = extract_zip(archive, parent)
        setup, executables = workspace_build(root, workspace, source, source.resolve(), filename, log)
    return {
        "setup": setup, "executables": executables, "changes": "",
        "zip": {"filename": filename, "source": str(source)},
    }


def module_metadata(directory):
    config = directory / "asurt-module.json"
    if config.is_file():
        values = json.loads(config.read_text(encoding="utf-8"))
        if isinstance(values, dict):
            return {key: value for key, value in values.items() if isinstance(value, str)}
    return {}


def inferred_fields(package, directory):
    label = package.replace("_", " ").replace("-", " ").title()
    groups = {"control": "Control", "controller": "Control", "planning": "PathPlanning", "planner": "PathPlanning",
              "perception": "Perception", "slam": "SLAM", "localization": "SLAM"}
    group = next((groups[token] for token in re.split(r"[_-]", package.lower()) if token in groups), "Custom")
    fields = {"id": package, "label": label, "group": group, "drive_topic": "/drive" if group == "Control" else ""}
    values = module_metadata(directory)
    for key in (*fields, "topic", "dependencies", "arguments", "planner_input_topic"):
        if key in values:
            fields[key] = values[key]
    return fields
