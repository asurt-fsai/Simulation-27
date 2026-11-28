"""Stage GitHub ROS builds in the editable workspace before registering them."""

from dataclasses import dataclass
from pathlib import Path
import json
import os
import re
import shlex
import shutil
import subprocess
import tempfile
import time
from urllib.parse import quote, unquote, urlsplit
from urllib.request import urlopen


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


def prepare_mpc_solver(package_dir, build_dir, env, log):
    source = package_dir / "src"
    script = source / "build_solver.sh"
    components = ("blasfeo", "hpipm")
    if not script.is_file() or not all((source / component / "CMakeLists.txt").is_file() for component in components):
        return
    solver = build_dir / "solver"
    solver.mkdir()
    shutil.copyfile(script, solver / script.name)
    for component in components:
        shutil.copytree(source / component, solver / component, symlinks=True)
    jobs = min(4, os.cpu_count() or 1)
    run_command(["bash", str(solver / script.name), "--jobs", str(jobs)], log, env=env, capture=False)
    prefix = solver / "install"
    if not all((prefix / "lib" / f"lib{component}.so").is_file() for component in components):
        raise RuntimeError("The MPC solver build did not install both BLASFEO and HPIPM.")
    env["MPC_SOLVER_INSTALL"] = str(prefix)
    env["MPC_SOLVER_BUILD"] = str(solver / "build_solver/blasfeo")


def install_ros_dependencies(prefix, source, output, env, log):
    if not shutil.which("rosdep"):
        raise RuntimeError("Install python3-rosdep using the ASURT installer before building GitHub modules.")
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
    options = ["--from-paths", str(source), "--ignore-src", "--rosdistro", "humble",
               "--skip-keys", "ament_python", "--as-root", "pip:false"]
    for kind in ("build", "build_export", "buildtool", "buildtool_export", "exec"):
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


def workspace_build(root, workspace, source, output, name, log):
    if not shutil.which("colcon"):
        raise RuntimeError("Install the ROS build tools with sudo apt install python3-colcon-common-extensions build-essential.")
    install = Path(tempfile.mkdtemp(prefix="build-", dir=output)) / "install"
    launcher = root / "bin/asurt"
    prefix = ["bash", str(launcher), "exec"] if launcher.is_file() else []
    env = dict(os.environ, ASURT_ROOT=str(root), ASURT_WORKSPACE=str(workspace))
    env.setdefault("CMAKE_BUILD_PARALLEL_LEVEL", str(min(4, os.cpu_count() or 1)))
    listing = run_command([*prefix, "colcon", "list", "--base-paths", str(source)], log, env=env)
    packages = {}
    for line in listing.splitlines():
        fields = line.split("\t")
        if len(fields) != 3:
            continue
        package, path, kind = fields
        if kind.startswith("(ros.") and re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", package):
            candidate = Path(path).resolve()
            if candidate.is_relative_to(source.resolve()):
                packages[package] = candidate
    if not packages:
        raise ValueError(f"{name} does not contain a ROS package that colcon can build.")
    python_packages = install.parent / "python"
    env["PIP_TARGET"] = str(python_packages)
    # The launcher resets PYTHONPATH before it sources the ROS underlay.
    prefix += ["bash", "-c", 'export PYTHONPATH="$1${PYTHONPATH:+:$PYTHONPATH}"; shift; exec "$@"',
               "asurt-github-module", str(python_packages)]
    install_ros_dependencies(prefix, source, install.parent, env, log)
    metadata_by_folder = {folder: module_metadata(folder) for folder in dict.fromkeys([source, *packages.values()])}
    requirements = []
    for folder, metadata in metadata_by_folder.items():
        filename = metadata.get("requirements", "requirements.txt")
        requirement = child_path(folder, filename)
        if requirement.is_file() and requirement not in requirements:
            requirements.append(requirement)
        elif "requirements" in metadata and not requirement.is_file():
            raise ValueError(f"The module's requirements file does not exist: {requirement}")
    if requirements:
        args = [arg for requirement in requirements for arg in ("-r", str(requirement))]
        run_command([*prefix, "/usr/bin/python3", "-m", "pip", "install", "--upgrade", *args],
                    log, env=env, cwd=source, capture=False)
    for folder, metadata in metadata_by_folder.items():
        if metadata.get("prepare"):
            script = child_path(folder, metadata["prepare"])
            env["ASURT_MODULE_BUILD_DIR"] = str(install.parent)
            run_command([*prefix, "bash", str(script)], log, env=env, cwd=folder, capture=False)
    if "mpc_controller" in packages:
        prepare_mpc_solver(packages["mpc_controller"], install.parent, env, log)
    run_command([*prefix, "colcon", "--log-base", str(install.parent / "log"), "build",
                 "--base-paths", str(source), "--packages-select", *packages,
                 "--build-base", str(install.parent / "build"), "--install-base", str(install),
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
        overlay = install.parent / "asurt_setup.bash"
        overlay.write_text(f"source {shlex.quote(str(setup))}\n"
                           f"export PYTHONPATH={shlex.quote(str(python_packages))}${{PYTHONPATH:+:$PYTHONPATH}}\n",
                           encoding="utf-8")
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
        setup, executables = workspace_build(root, workspace, selected, source.parent, link.name, log)
    return {
        "setup": setup, "executables": executables, "changes": changes,
        "github": {"link": link.page, "source": str(source), "commit": commit,
                   "subpath": str(selected.relative_to(source.resolve()))},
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
    for key in (*fields, "topic", "dependencies", "arguments"):
        if key in values:
            fields[key] = values[key]
    return fields
