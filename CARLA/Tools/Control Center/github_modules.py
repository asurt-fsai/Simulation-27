"""Stage imported ROS sources and builds in the editable workspace."""

from dataclasses import dataclass
from pathlib import Path, PurePosixPath
import ast
from email.parser import Parser
import hashlib
import importlib.metadata
import json
import os
import re
import shlex
import shutil
import stat
import subprocess
import sys
import tempfile
import time
from urllib.parse import quote, unquote, urlsplit
from urllib.request import urlopen
import xml.etree.ElementTree as ET
import zipfile
import zlib

try:
    import tomllib
except ImportError:  # Ubuntu 22.04 / Python 3.10
    try:
        import tomli as tomllib
    except ImportError:
        try:
            from pip._vendor import tomli as tomllib
        except ImportError:
            tomllib = None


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


LAUNCH_SUFFIXES = (".launch.py", "_launch.py", ".launch.xml", "_launch.xml",
                   ".launch.yaml", "_launch.yaml", ".launch.yml", "_launch.yml")


def dependency_requirements(metadata_by_folder, profile):
    if profile not in ("default", "cpu", "gpu"):
        raise ValueError("Choose default, cpu or gpu for module Python dependencies.")
    requirements = []
    for folder, metadata in metadata_by_folder.items():
        filename = metadata.get("requirements", "requirements.txt")
        variant = f"requirements_{profile}"
        if profile != "default" and variant in metadata:
            filename = metadata[variant]
        elif profile != "default":
            conventional = [name for name in (f"requirements-{profile}.txt", f"requirements_{profile}.txt")
                            if child_path(folder, name).is_file()]
            if len(conventional) > 1:
                raise ValueError(f"Multiple {profile} requirements files in {folder}; declare {variant} explicitly.")
            if conventional:
                filename = conventional[0]
        requirement = child_path(folder, filename)
        if requirement.is_file() and requirement not in requirements:
            requirements.append(requirement)
        elif "requirements" in metadata or variant in metadata:
            raise ValueError(f"The module's requirements file does not exist: {requirement}")
    return requirements


def project_requirements(folders):
    """Discover declarative project dependencies without executing setup.py."""
    result = set()
    for folder in folders:
        project = folder / 'pyproject.toml'
        if project.is_file() and tomllib is not None:
            with project.open('rb') as stream:
                data = tomllib.load(stream)
            for req in data.get('project', {}).get('dependencies', []):
                result.add(validated_requirement(req))
        setup = folder / 'setup.py'
        if setup.is_file() and setup.stat().st_size < 512 * 1024:
            try:
                tree = ast.parse(setup.read_bytes())
                for node in ast.walk(tree):
                    if isinstance(node, ast.Call):
                        for kw in node.keywords:
                            if kw.arg == 'install_requires' and isinstance(kw.value, (ast.List, ast.Tuple)):
                                for value in kw.value.elts:
                                    if isinstance(value, ast.Constant) and isinstance(value.value, str):
                                        result.add(validated_requirement(value.value))
            except (OSError, SyntaxError):
                pass
    # Standard ament_python boilerplate already uses the venv's setuptools.
    return sorted(result - {'setuptools'})


PYTHON_DEPENDENCY_CHECK = r'''
import ctypes, importlib, importlib.metadata as md, os, sys
from packaging.requirements import Requirement
target, profile, *imports = sys.argv[1:]
distributions = {d.metadata['Name'].lower().replace('_', '-'): d for d in md.distributions(path=[target])}
if 'onnxruntime' in distributions and 'onnxruntime-gpu' in distributions:
    raise RuntimeError('Both ONNX Runtime CPU and GPU distributions are installed in the module target.')
if profile == 'cpu' and 'onnxruntime-gpu' in distributions:
    raise RuntimeError('CPU profile selected but the requirements install onnxruntime-gpu.')
for dist in distributions.values():
    for spec in dist.requires or ():
        req = Requirement(spec)
        if req.marker and not req.marker.evaluate({'extra': ''}):
            continue
        try:
            version = md.version(req.name)
        except md.PackageNotFoundError:
            raise RuntimeError(f'{dist.metadata["Name"]} requires missing dependency {req}')
        if req.specifier and not req.specifier.contains(version, prereleases=True):
            raise RuntimeError(f'{dist.metadata["Name"]} requires {req}, found {version}')
if profile == 'gpu':
    if os.environ.get('CUDA_VISIBLE_DEVICES') in ('', '-1'):
        raise RuntimeError('GPU profile requested but CUDA_VISIBLE_DEVICES disables CUDA.')
    cuda = ctypes.CDLL('libcuda.so.1')
    count = ctypes.c_int()
    if cuda.cuInit(0) or cuda.cuDeviceGetCount(ctypes.byref(count)) or count.value < 1:
        raise RuntimeError('GPU profile requested but no usable CUDA device is visible.')
    if 'torch' in distributions and not importlib.import_module('torch').cuda.is_available():
        raise RuntimeError('Installed PyTorch cannot access CUDA.')
    if 'onnxruntime-gpu' in distributions:
        ort = importlib.import_module('onnxruntime')
        if 'CUDAExecutionProvider' not in ort.get_available_providers():
            raise RuntimeError('Installed ONNX Runtime does not expose CUDAExecutionProvider.')
        from pathlib import Path
        provider = Path(ort.__file__).parent / 'capi/libonnxruntime_providers_cuda.so'
        ctypes.CDLL(str(provider))
for module in imports:
    importlib.import_module(module)
print('Isolated module dependency check passed:', profile, sorted(distributions))
'''


def dependency_imports(metadata_by_folder):
    imports = set()
    for metadata in metadata_by_folder.values():
        imports.update(name.strip() for name in metadata.get("python_imports", "").split(",") if name.strip())
    if any(not re.fullmatch(r"[A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*", name) for name in imports):
        raise ValueError("python_imports must contain comma-separated Python import names.")
    return sorted(imports)


def validated_requirement(value):
    """Accept only a single PEP 508 index requirement, never pip directives or URLs."""
    try:
        from packaging.requirements import Requirement
    except ImportError:
        from pip._vendor.packaging.requirements import Requirement
    value = value.strip()
    requirement = Requirement(value)
    if requirement.url or '\n' in value or '\r' in value or value.startswith('-'):
        raise ValueError(f"Unsupported requirement: {value!r}. Enter a package name and optional version constraint.")
    return str(requirement)


def manual_package_locations(binary, source=None):
    """Find candidate source/install paths without modifying or running a package."""
    binary = Path(binary).expanduser()
    roots = []
    installed = []
    if source:
        folder = Path(source).expanduser().resolve()
        if not folder.is_dir():
            raise ValueError(f"Source folder does not exist: {folder}")
        roots.append(folder)
    package = binary.parent.name if binary.parent.parent.name == 'lib' else ''
    for candidate in (binary, binary.resolve()):
        for parent in candidate.parents[:8]:
            if (parent / 'package.xml').is_file() or (parent / 'pyproject.toml').is_file():
                roots.append(parent)
                break
        if package:
            for prefix in candidate.parents[:6]:
                share = prefix / 'share' / package
                if (share / 'package.xml').is_file():
                    installed.append(share)
                    # Only this package's installed Python sources and metadata.
                    for site in sorted((prefix / 'lib').glob('python*/site-packages')) + sorted((prefix / 'lib').glob('python*/dist-packages')):
                        normalized = package.replace('-', '_').lower()
                        for child in site.iterdir():
                            name = child.name.lower().replace('-', '_')
                            if name == normalized or name == normalized + '.py' or (name.startswith(normalized + '_') and name.endswith(('.dist_info', '.egg_info'))):
                                installed.append(child)
                    break
            for parent in candidate.parents:
                if parent.name == 'install':
                    src = parent.parent / 'src'
                    if src.is_dir():
                        for index, (directory, dirs, files) in enumerate(os.walk(src)):
                            if index >= 500:
                                break
                            dirs[:] = sorted(d for d in dirs if not d.startswith('.') and d not in ('build', 'install', 'log', 'venv'))
                            if 'package.xml' in files:
                                try:
                                    if ET.parse(Path(directory) / 'package.xml').findtext('name') == package:
                                        roots.append(Path(directory))
                                except (OSError, ET.ParseError):
                                    pass
                                dirs[:] = []
                    break
    if (not roots and not installed and binary.parent.is_dir()
            and binary.parent.resolve() not in (Path('/usr/bin'), Path('/usr/local/bin'), Path('/bin'))):
        roots.append(binary.parent)
    return list(dict.fromkeys(roots)), list(dict.fromkeys(installed))


def scan_manual_dependencies(binary, source=None):
    """Read only static metadata and AST; import names are never install candidates."""
    roots, installed = manual_package_locations(binary, source)
    candidates, hints, warnings, models = {}, set(), [], set()
    base_requirements, fingerprints = set(), {}

    def add(value, origin, *, base=False):
        try:
            requirement = validated_requirement(value)
        except ValueError:
            warnings.append(f"Not selectable: {value!r} ({origin})")
            return
        candidates.setdefault(requirement, []).append(str(origin))
        if base:
            try:
                from packaging.requirements import Requirement
            except ImportError:
                from pip._vendor.packaging.requirements import Requirement
            marker = Requirement(requirement).marker
            if marker is None or ('extra' not in str(marker) and marker.evaluate({'extra': ''})):
                base_requirements.add(requirement)

    def remember(path):
        try:
            fingerprints[str(path.resolve())] = hashlib.sha256(path.read_bytes()).hexdigest()
        except OSError:
            pass

    def read_python(path):
        try:
            if path.stat().st_size > 512 * 1024:
                return
            remember(path)
            tree = ast.parse(path.read_bytes(), filename=str(path))
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    hints.update(alias.name.split('.')[0] for alias in node.names)
                elif isinstance(node, ast.ImportFrom) and node.level == 0 and node.module:
                    hints.add(node.module.split('.')[0])
        except (OSError, SyntaxError, ValueError):
            pass

    seen = set()
    inspected = 0
    for root in [*roots, *installed]:
        if root.is_file():
            if root.suffix == '.py':
                read_python(root)
            continue
        for directory, dirs, files in os.walk(root, followlinks=False):
            dirs[:] = sorted(d for d in dirs if not d.startswith('.') and d not in ('build', 'install', 'log', 'venv', '__pycache__', 'node_modules', 'ManualRuntime'))
            folder = Path(directory)
            for name in sorted(files):
                path = folder / name
                if path.is_symlink() or path in seen:
                    continue
                seen.add(path)
                inspected += 1
                if inspected > 2500:
                    warnings.append('Discovery stopped at the 2500-file scan limit.')
                    break
                if name.endswith(('.onnx', '.pt', '.pth', '.engine', '.tflite')):
                    models.add(str(path))
                if name.endswith('.py') and not name.startswith('test_'):
                    read_python(path)
                try:
                    if path.stat().st_size > 256 * 1024:
                        continue
                    if re.fullmatch(r'requirements(?:[-_][\w.-]+)?\.txt', name):
                        remember(path)
                        for line in path.read_text(encoding='utf-8').splitlines():
                            line = re.split(r'\s+#', line, maxsplit=1)[0].strip()
                            if line and not line.startswith('#'):
                                add(line, path, base=name == 'requirements.txt' and folder == root)
                    elif name == 'pyproject.toml':
                        remember(path)
                        if tomllib is None:
                            warnings.append(f'TOML parser unavailable: {path}')
                        else:
                            with path.open('rb') as stream:
                                data = tomllib.load(stream)
                            for req in data.get('project', {}).get('dependencies', []):
                                if isinstance(req, str):
                                    add(req, path, base=folder == root)
                            for extra, reqs in data.get('project', {}).get('optional-dependencies', {}).items():
                                for req in reqs:
                                    if isinstance(req, str):
                                        add(req, f'{path} (optional: {extra})')
                    elif name in ('METADATA', 'PKG-INFO') and folder.name.endswith(('.dist-info', '.egg-info')):
                        remember(path)
                        for req in Parser().parsestr(path.read_text(encoding='utf-8')).get_all('Requires-Dist', []):
                            add(req, path, base=True)
                except (OSError, UnicodeError, ValueError, TypeError, AttributeError) as error:
                    warnings.append(f'Could not read {path}: {error}')
            if inspected > 2500:
                break
        if inspected > 2500:
            break
    read_python(Path(binary))  # also inspect Python console entrypoint scripts without .py suffix
    return {'sources': [str(p) for p in roots], 'installed': [str(p) for p in installed],
            'requirements': candidates, 'imports': sorted(hints - set(sys.stdlib_module_names)),
            'base_requirements': sorted(base_requirements), 'warnings': warnings[:100], 'models': sorted(models),
            'fingerprint': hashlib.sha256(json.dumps(fingerprints, sort_keys=True).encode()).hexdigest()}


def manual_runtime_signature(binary, base_setup, source, scan):
    def stamp(value):
        if not value:
            return None
        path = Path(value)
        info = path.stat()
        return [str(path.resolve()), info.st_size, info.st_mtime_ns]
    return hashlib.sha256(json.dumps([stamp(binary), stamp(base_setup), source or '', scan['fingerprint']],
                                     sort_keys=True).encode()).hexdigest()


def manual_runtime_current(runtime, binary, base_setup, source, scan):
    if not runtime or runtime.get('kind') != 'venv' or runtime.get('binary') != binary or runtime.get('base_setup', '') != base_setup or runtime.get('source', '') != source:
        return False
    if not all(runtime.get(key) and Path(runtime[key]).is_file() for key in ('setup', 'receipt', 'venv_python')):
        return False
    if (not runtime.get('venv') or not (Path(runtime['venv']) / 'pyvenv.cfg').is_file()
            or not runtime.get('private_python') or not Path(runtime['private_python']).is_dir()):
        return False
    return runtime.get('signature') == manual_runtime_signature(binary, base_setup, source, scan)


TORCH_PATH_SUFFIX = ('source ' + shlex.quote(str(Path(__file__).resolve().parent.parent / 'RViz/module-entry.sh'))
                     + '; asurt_append_bundled_torch; ')


def prepare_manual_runtime(root, workspace, binary, base_setup, source, requirements, profile, log_path, *, hints=(), signature=None):
    """Create a new private runtime; never edit the external checkout or install tree."""
    binary = Path(binary).expanduser()
    if not binary.is_absolute() or not binary.is_file() or not os.access(binary, os.X_OK):
        raise ValueError('Choose an existing executable before preparing its dependencies.')
    if base_setup and (not Path(base_setup).is_absolute() or not Path(base_setup).is_file()):
        raise ValueError('Choose an existing ROS setup script.')
    if source and (not Path(source).is_absolute() or not Path(source).is_dir()):
        raise ValueError('Choose an existing absolute source folder.')
    if profile not in ('default', 'cpu', 'gpu'):
        raise ValueError('Choose default, cpu or gpu for module Python dependencies.')
    requirements = sorted(set(validated_requirement(req) for req in requirements))
    hints = sorted(set(name for name in hints if re.fullmatch(r'[A-Za-z_]\w*', name)))
    parent = workspace / 'Modules' / 'ManualRuntime'
    parent.mkdir(parents=True, exist_ok=True)
    build = Path(tempfile.mkdtemp(prefix='runtime-', dir=parent))
    venv = build / 'venv'
    python = venv / 'bin/python3'
    env = dict(os.environ, PYTHONNOUSERSITE='1', ASURT_ROOT=str(root), ASURT_WORKSPACE=str(workspace))
    # Creating and populating the environment must not source the module's setup,
    # reuse caller pip configuration, or write to global/user site-packages.
    for key in list(env):
        if key.startswith('PIP_') or key in ('PYTHONHOME', 'PYTHONPATH', 'VIRTUAL_ENV'):
            env.pop(key, None)
    env['PIP_CONFIG_FILE'] = os.devnull
    with log_path.open('w', encoding='utf-8') as log:
        run_command(['/usr/bin/python3', '-I', '-m', 'venv', '--system-site-packages', str(venv)], log, env=env, capture=False)
        target = Path(run_command([str(python), '-I', '-c', 'import sysconfig; print(sysconfig.get_path("purelib"))'], log, env=env))
        if not target.is_absolute() or not target.resolve().is_relative_to(venv.resolve()) or not target.is_dir():
            raise RuntimeError('Virtual environment did not provide a private Python site-packages directory.')
        if requirements:
            constraints = build / 'asurt-python-constraints.txt'
            constraints.write_text('numpy<2\n', encoding='utf-8')
            run_command([str(python), '-I', '-m', 'pip', '--isolated', '--require-virtualenv', 'install', '--no-user',
                         '--only-binary=:all:', '--ignore-installed', '-c', str(constraints), *requirements], log, env=env, capture=False)
    setup = build / 'asurt_setup.bash'
    lines = [f'source {shlex.quote(base_setup)} || return $?\n'] if base_setup else []
    lines.extend([f'export PYTHONPATH={shlex.quote(str(target))}${{PYTHONPATH:+:$PYTHONPATH}}\n',
                  f'export ASURT_MODULE_PRIVATE_SITE={shlex.quote(str(target))}\n',
                  f'export ASURT_MODULE_VENV_PYTHON={shlex.quote(str(python))}\n',
                  f'export VIRTUAL_ENV={shlex.quote(str(venv))}\n',
                  f'export PATH={shlex.quote(str(venv / "bin"))}:$PATH\n',
                  'export PYTHONNOUSERSITE=1\n'])
    if profile == 'cpu':
        lines.append('export CUDA_VISIBLE_DEVICES=-1\n')
    if profile != 'default':
        lines.append(f'export ASURT_MODULE_DEVICE={profile}\n')
    if profile == 'gpu':
        lines.append(f'for _asurt_cuda_lib in {shlex.quote(str(target))}/nvidia/*/lib; do [[ ! -d "$_asurt_cuda_lib" ]] || export LD_LIBRARY_PATH="$_asurt_cuda_lib${{LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}}"; done\n')
    setup.write_text(''.join(lines), encoding='utf-8')
    launcher = root / 'bin/asurt'
    prefix = ['bash', str(launcher), 'exec'] if launcher.is_file() else []
    prefix += ['bash', '-c', 'set -e; source "$1"; shift; ' + TORCH_PATH_SUFFIX + 'exec "$@"', 'asurt-manual-runtime', str(setup)]
    # Dependency checks need the actual ROS underlay on native development
    # installs too; only venv creation and pip run with PYTHONPATH removed.
    runtime_env = dict(env)
    if os.environ.get('PYTHONPATH'):
        runtime_env['PYTHONPATH'] = os.environ['PYTHONPATH']
    with log_path.open('a', encoding='utf-8') as log:
        run_command([*prefix, str(python), '-c', PYTHON_DEPENDENCY_CHECK, str(target), profile],
                    log, env=runtime_env, capture=False)
        # Top-level import names are only hints; never execute their code or map
        # an import name automatically onto an identically named PyPI project.
        run_command([*prefix, str(python), '-c',
                     'import sys,importlib.util; print("Static import hints (not installed automatically):"); '
                     '[(print(n, "discoverable" if importlib.util.find_spec(n) else "not found")) for n in sys.argv[1:]]',
                     *hints], log, env=runtime_env, capture=False)
    receipt = {'kind': 'venv', 'venv': str(venv), 'venv_python': str(python), 'signature': signature,
               'binary': str(binary), 'base_setup': base_setup, 'setup': str(setup), 'source': source or '',
               'build': str(build), 'private_python': str(target), 'dependency_profile': profile,
               'requirements': requirements, 'static_imports': hints, 'log': str(log_path),
               'installed_versions': installed_python_versions(target),
               'receipt': str(build / 'asurt-build.json')}
    Path(receipt['receipt']).write_text(json.dumps(receipt, indent=2) + '\n', encoding='utf-8')
    return receipt


def installed_python_versions(target):
    return dict(sorted((dist.metadata['Name'], dist.version)
                       for dist in importlib.metadata.distributions(path=[str(target)]) if dist.metadata['Name']))


def version_history(previous, history=None):
    """Retain bounded, non-recursive snapshots; never delete build artifacts."""
    history = list(previous.get('previous_versions', []) if history is None else history)
    snapshot = {key: value for key, value in previous.items() if key != 'previous_versions'}
    if snapshot:
        history.insert(0, snapshot)
    return [{key: value for key, value in entry.items() if key != 'previous_versions'} for entry in history[:5]]


def installed_entrypoints(install, packages):
    candidates = {}
    for package, directory in packages.items():
        for binary in sorted((install / package / "lib" / package).glob("*")):
            if binary.is_file() and os.access(binary, os.X_OK):
                candidates[f"{package}/{binary.name}"] = (binary, directory)
        launch_dir = install / package / "share" / package / "launch"
        for launch in sorted(launch_dir.rglob("*")):
            if launch.is_file() and launch.name.endswith(LAUNCH_SUFFIXES):
                candidates[f"{package}/launch/{launch.relative_to(launch_dir).as_posix()}"] = (launch, directory)
    return candidates


def preferred_entrypoint(candidates, metadata_by_folder):
    preferred = set()
    for folder, metadata in metadata_by_folder.items():
        for field, launch in (("preferred_executable", False), ("preferred_launch", True)):
            value = metadata.get(field)
            if not value:
                continue
            matches = [key for key, (binary, source) in candidates.items()
                       if ("/launch/" in key) == launch and
                       (key == value or binary.name == value)]
            local = [key for key in matches if candidates[key][1] == folder]
            matches = local or matches
            if len(matches) != 1:
                raise ValueError(f"{field}={value!r} does not identify exactly one installed entrypoint.")
            preferred.add(matches[0])
    if len(preferred) > 1:
        raise ValueError("Conflicting preferred entrypoints in module metadata. Declare only one.")
    return next(iter(preferred), None)


def workspace_build(root, workspace, checkout_source, source, name, log, *, dependency_profile="default"):
    colcon = shutil.which("colcon")
    if not colcon:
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
    venv = build / 'venv'
    python = venv / 'bin/python3'
    for key in list(env):
        if key.startswith('PIP_') or key in ('PYTHONHOME', 'PYTHONPATH', 'VIRTUAL_ENV'):
            env.pop(key, None)
    env['PIP_CONFIG_FILE'] = os.devnull
    run_command(['/usr/bin/python3', '-I', '-m', 'venv', '--system-site-packages', str(venv)],
                log, env=env, capture=False)
    python_packages = Path(run_command([str(python), '-I', '-c', 'import sysconfig; print(sysconfig.get_path("purelib"))'], log, env=env))
    if not python_packages.is_absolute() or not python_packages.resolve().is_relative_to(venv.resolve()) or not python_packages.is_dir():
        raise RuntimeError('Virtual environment did not provide a private Python site-packages directory.')
    env["PYTHONNOUSERSITE"] = "1"
    env['VIRTUAL_ENV'] = str(venv)
    env['PATH'] = str(venv / 'bin') + os.pathsep + env.get('PATH', os.defpath)
    env['ASURT_MODULE_PRIVATE_SITE'] = str(python_packages)
    env['ASURT_MODULE_VENV_PYTHON'] = str(python)
    if dependency_profile != "default":
        env["ASURT_MODULE_DEVICE"] = dependency_profile
    # Prepare scripts that invoke pip must also inherit the isolated target.
    env["PIP_TARGET"] = str(python_packages)
    env.pop("PIP_USER", None)
    env.pop("PIP_PREFIX", None)
    if dependency_profile == "cpu":
        env["CUDA_VISIBLE_DEVICES"] = "-1"
    # The launcher resets PYTHONPATH before it sources the ROS underlay.
    prefix += ["bash", "-c", 'export ASURT_MODULE_PRIVATE_SITE="$1"; export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; shift; ' + TORCH_PATH_SUFFIX + 'exec "$@"',
               "asurt-module-build", str(python_packages)]
    requirements = dependency_requirements(metadata_by_folder, dependency_profile)
    declared = project_requirements(folders)
    imports = dependency_imports(metadata_by_folder)
    repositories = repository_packages(prefix, metadata_by_folder, build, env, log)
    source_dependencies = ros_source_dependencies(prefix, packages, build, env, log, repositories=repositories)
    install_ros_dependencies(prefix, [source, *source_dependencies.values()], build, env, log)
    if requirements or declared:
        args = [arg for requirement in requirements for arg in ("-r", str(requirement))]
        constraints = build / "asurt-python-constraints.txt"
        constraints.write_text("numpy<2\n", encoding="utf-8")
        run_command([str(python), "-I", "-m", "pip", "--isolated", "--require-virtualenv", "install", "--no-user", "--ignore-installed",
                     "-c", str(constraints), *args, *declared],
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

    run_command([*prefix, str(python), colcon, "--log-base", str(build / "log"), "build",
                 "--base-paths", str(build_source), *map(str, source_dependencies.values()),
                 "--packages-select", *packages, *source_dependencies,
                 "--build-base", str(build / "build"), "--install-base", str(install),
                 "--event-handlers", "console_direct+", "--cmake-args", "-DBUILD_TESTING=OFF"],
                log, env=env, capture=False)
    executables = installed_entrypoints(install, packages)
    if not executables or not (install / "local_setup.bash").is_file():
        raise ValueError("The build did not install a ROS executable or supported launch file.")
    setup = install / "local_setup.bash"
    if python_packages.is_dir():
        overlay_paths["PYTHONPATH"] = [str(python_packages)]
        # NVIDIA pip wheels keep their shared libraries under nvidia/*/lib.
        # Prepend only this module's CUDA libraries; do not modify the host.
        if dependency_profile != "cpu":
            cuda_libs = [str(path) for path in sorted(python_packages.glob("nvidia/*/lib")) if path.is_dir()]
            if cuda_libs:
                overlay_paths["LD_LIBRARY_PATH"] = cuda_libs + overlay_paths.get("LD_LIBRARY_PATH", [])
    if overlay_paths or dependency_profile != "default":
        overlay = build / "asurt_setup.bash"
        lines = [f"source {shlex.quote(str(setup))}\n"]
        for variable, directories in overlay_paths.items():
            value = shlex.quote(os.pathsep.join(directories))
            lines.append(f"export {variable}={value}${{{variable}:+:${variable}}}\n")
        lines.append("export PYTHONNOUSERSITE=1\n")
        lines.extend([f'export ASURT_MODULE_VENV_PYTHON={shlex.quote(str(python))}\n',
                      f'export VIRTUAL_ENV={shlex.quote(str(venv))}\n',
                      f'export PATH={shlex.quote(str(venv / "bin"))}:$PATH\n'])
        if dependency_profile == "cpu":
            lines.append("export CUDA_VISIBLE_DEVICES=-1\n")
        if dependency_profile != "default":
            lines.append(f"export ASURT_MODULE_DEVICE={dependency_profile}\n")
        if python_packages.is_dir():
            lines.append(f"export ASURT_MODULE_PRIVATE_SITE={shlex.quote(str(python_packages))}\n")
        overlay.write_text("".join(lines), encoding="utf-8")
        setup = overlay
    if python_packages.is_dir() or requirements or imports or dependency_profile == "gpu":
        # Check after prepare and colcon have completed, using the same setup
        # file as the launched module (including native dependency overlays).
        run_command([*prefix, "bash", "-c", 'set -e; source "$1"; shift; ' + TORCH_PATH_SUFFIX + 'exec "$@"', "asurt-module-check",
                     str(setup), str(python), "-c", PYTHON_DEPENDENCY_CHECK,
                     str(python_packages), dependency_profile, *imports], log, env=env, cwd=source, capture=False)
    preferred = preferred_entrypoint(executables, metadata_by_folder)
    receipt = {"kind": "venv", "venv": str(venv), "venv_python": str(python), "private_python": str(python_packages),
               "build": str(build), "setup": str(setup), "source": str(checkout_source),
               "dependency_profile": dependency_profile, "preferred_entrypoint": preferred,
               "requirements": [str(path) for path in requirements], "project_requirements": declared, "python_imports": imports,
               "installed_versions": installed_python_versions(python_packages),
               "entrypoints": {key: str(binary) for key, (binary, _) in executables.items()},
               "launch_sim_time": [key for key, (_, folder) in executables.items() if "/launch/" in key
                                   and any(metadata_by_folder[location].get("launch_sim_time", "").lower() == "true"
                                           for location in (folder, checkout_root, source))]}
    (build / "asurt-build.json").write_text(json.dumps(receipt, indent=2) + "\n", encoding="utf-8")
    return setup, executables


def build_runtime(setup, log_path):
    setup = Path(setup)
    build = setup.parent.parent if setup.name == "local_setup.bash" else setup.parent
    receipt = build / "asurt-build.json"
    if not receipt.is_file():
        return {}
    return dict(json.loads(receipt.read_text(encoding="utf-8")), log=str(log_path), receipt=str(receipt))


def import_module(root, workspace, value, log_path, previous=None, *, rebuild=False, dependency_profile=None):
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
        profile = dependency_profile or (previous or {}).get("runtime", {}).get("dependency_profile", "default")
        options = {} if profile == "default" else {"dependency_profile": profile}
        setup, executables = workspace_build(root, workspace, source, selected, link.name, log, **options)
    return {
        "setup": setup, "executables": executables, "changes": changes, "runtime": build_runtime(setup, log_path),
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


def import_zip(root, workspace, archive, log_path, *, previous=None, dependency_profile=None):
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
        profile = dependency_profile or (previous or {}).get("runtime", {}).get("dependency_profile", "default")
        options = {} if profile == "default" else {"dependency_profile": profile}
        setup, executables = workspace_build(root, workspace, source, source.resolve(), filename, log, **options)
    return {
        "setup": setup, "executables": executables, "changes": "", "runtime": build_runtime(setup, log_path),
        "zip": {"filename": filename, "source": str(source)},
    }


def module_metadata(directory):
    config = directory / "asurt-module.json"
    if config.is_file():
        values = json.loads(config.read_text(encoding="utf-8"))
        if isinstance(values, dict):
            result = {key: value for key, value in values.items() if isinstance(value, str)}
            if type(values.get("launch_sim_time")) is bool:
                result["launch_sim_time"] = str(values["launch_sim_time"]).lower()
            return result
    return {}


def inferred_fields(package, directory):
    label = package.replace("_", " ").replace("-", " ").title()
    groups = {"control": "Control", "controller": "Control", "planning": "PathPlanning", "planner": "PathPlanning",
              "perception": "Perception", "slam": "SLAM", "localization": "SLAM"}
    group = next((groups[token] for token in re.split(r"[_-]", package.lower()) if token in groups), "Custom")
    fields = {"id": package, "label": label, "group": group, "drive_topic": ""}
    values = module_metadata(directory)
    for key in (*fields, "topic", "dependencies", "arguments", "planner_input_topic"):
        if key in values:
            fields[key] = values[key]
    return fields
