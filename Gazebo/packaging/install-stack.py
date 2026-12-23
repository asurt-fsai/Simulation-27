"""Stage the published ASURT module bundle without installing a CARLA server."""
from contextlib import redirect_stdout
import hashlib
import importlib.util
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from urllib.request import urlopen

LOCK = Path(__file__).with_name("module-stack.json")


def verified_download(url, sha256, destination):
    with urlopen(url, timeout=30) as response:
        data = response.read()
    if hashlib.sha256(data).hexdigest() != sha256:
        raise ValueError(f"Unexpected release digest for {destination.name}")
    destination.write_bytes(data)


def install(root):
    contents = LOCK.read_bytes()
    pin = json.loads(contents)
    repository, tag = pin["repository"], pin["tag"]
    url = f"https://github.com/{repository}/releases/download/{tag}"
    target = root / f"{tag}-{hashlib.sha256(contents).hexdigest()[:16]}"
    if (target / ".gazebo-stack-ready").is_file():
        return target
    root.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory(dir=root) as directory:
        stage = Path(directory)
        metadata = stage / "asurt-release.json"
        updater = stage / "asurt_update.py"
        verified_download(f"{url}/{metadata.name}", pin["manifest_sha256"], metadata)
        verified_download(f"{url}/{updater.name}", pin["installer_sha256"], updater)
        spec = importlib.util.spec_from_file_location("asurt_release_updater", updater)
        release = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = release
        spec.loader.exec_module(release)
        manifest = release.read_json(str(metadata))
        args = SimpleNamespace(repository=repository, tag=tag, manifest=f"{url}/{metadata.name}",
                               github_cli=False)
        for key in ("stack", "stack_patch"):
            asset = manifest[key]
            cache = root / "downloads"
            cache.mkdir(exist_ok=True)
            destination = stage / asset["sha256"]
            release.ensure_artifact(asset, args, cache, destination, key)
            if key == "stack":
                base = destination
            else:
                combined = release.stack_with_patch(base, destination)
        candidate = stage / "ready"
        release.stage_installation(combined, candidate, target)
        (candidate / "libexec/asurt-stock-tools").symlink_to("../tools", target_is_directory=True)
        (candidate / ".asurt-platform").write_text("linux\n")
        (candidate / ".gazebo-stack-ready").write_bytes(contents)
        release.replace_directory(candidate, target)
    return target


if __name__ == "__main__":
    root = Path(sys.argv[1]).resolve()
    with redirect_stdout(sys.stderr):
        installed = install(root)
    print(installed)
