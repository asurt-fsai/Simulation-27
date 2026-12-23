#!/usr/bin/env python3
"""Build a Gazebo candidate or promote its exact bundle to the Release channel."""
import argparse
from base64 import b64encode
import hashlib
import json
import re
import shutil
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory

SOURCE = Path(__file__).resolve().parents[1]
BUNDLE = "ASURT-Gazebo-Linux-x64.tar.gz"
INSTALLER = "Install-ASURT-Gazebo.sh"
WINDOWS = "Install-ASURT-Gazebo.ps1"
MANIFEST = "asurt-gazebo-release.json"
TAG_LINE = re.compile(r"^release_tag='([^']+)'$", re.MULTILINE)
WINDOWS_PAYLOAD = re.compile(r"(?m)^([ \t]*\$linuxInstallerBase64 = )'[^']*'$")
RELEASE = re.compile(r"gazebo-v\d+\.\d+\.\d+")
TESTING = re.compile(r"gazebo-testing-\d+")


def sha256(path):
    with path.open("rb") as file:
        digest = hashlib.sha256()
        for chunk in iter(lambda: file.read(1024 * 1024), b""):
            digest.update(chunk)
        return digest.hexdigest()


def stage_track_examples(destination):
    """Ship importable courses from the shared map library as Gazebo data."""
    sys.path.insert(0, str(SOURCE / "fsai_sim_tools"))
    from asurt_gazebo.tracks import load_cones

    library = SOURCE.parent / "CARLA" / "Assets" / "Maps"
    if destination.is_dir():
        return  # The standalone source archive already carries the courses.
    for kind in ("CSV", "JSON"):
        count = 0
        for path in sorted((library / kind).rglob(f"*.{kind.lower()}")):
            try:
                load_cones(path)
            except ValueError:
                # The library also contains reports and non-cone data.
                continue
            target = destination / path.relative_to(library)
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(path, target)
            count += 1
        if not count:
            raise ValueError(f"No importable {kind} example tracks in {library}.")
        print(f"Bundled {count} {kind} example tracks.")

def build(bundle):
    with TemporaryDirectory() as temporary:
        staged = Path(temporary) / "Gazebo"
        staged.mkdir()
        for name in ("packaging", "fsai_sim_tools", "fsai_gazebo", "fsai_description", "fsai_worlds",
                     "fsai_sim_tests", "docs"):
            shutil.copytree(SOURCE / name, staged / name, ignore=shutil.ignore_patterns("__pycache__", "*.pyc"))
        stage_track_examples(staged / "fsai_worlds" / "track_examples")
        (staged / "images").mkdir()
        shutil.copy2(SOURCE / "images/asurt.png", staged / "images/asurt.png")
        for name in (INSTALLER, WINDOWS, "README.md"):
            shutil.copy2(SOURCE / name, staged / name)
        subprocess.run(["tar", "--sort=name", "--mtime=@0", "--owner=0", "--group=0", "--numeric-owner",
                        "--mode=u+rwX,go+rX,go-w",
                        "-czf", str(bundle.resolve()), "-C", temporary, "Gazebo"], check=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--tag")
    parser.add_argument("--commit", default="")
    parser.add_argument("--promote", type=Path, help="Directory containing the verified Testing assets")
    args = parser.parse_args()
    if args.promote and not args.tag:
        parser.error("Promotion requires an explicit Release tag.")
    template = ((args.promote or SOURCE) / INSTALLER).read_text()
    tag = args.tag or TAG_LINE.search(template).group(1)
    channel = "testing" if TESTING.fullmatch(tag) else "release"
    if channel == "release" and not RELEASE.fullmatch(tag):
        parser.error("Use gazebo-testing-N or gazebo-vX.Y.Z.")
    if args.promote and channel != "release":
        parser.error("Promotion requires an explicit Release tag.")
    args.output.mkdir(parents=True, exist_ok=True)
    bundle = args.output / BUNDLE
    installer = args.output / INSTALLER
    windows = (args.promote or SOURCE) / WINDOWS

    commit = args.commit
    if args.promote:
        prior = json.loads((args.promote / MANIFEST).read_text())
        if prior["channel"] != "testing" or not TESTING.fullmatch(prior["tag"]):
            raise ValueError("The source is not a Gazebo Testing candidate.")
        if prior["bundle"] != BUNDLE or any(
                sha256(args.promote / name) != prior[key]
                for name, key in ((BUNDLE, "bundle_sha256"), (INSTALLER, "installer_sha256"))):
            raise ValueError("A Testing asset failed its manifest checksum.")
        if args.commit and prior["source_commit"] != args.commit:
            raise ValueError("The Testing manifest does not match the tagged source commit.")
        if "windows_installer_sha256" in prior and sha256(windows) != prior["windows_installer_sha256"]:
            raise ValueError("The Windows Testing installer failed its manifest checksum.")
        if windows.is_file() and "windows_installer_sha256" not in prior:
            raise ValueError("The Windows Testing installer has no manifest checksum.")
        commit = prior["source_commit"]
        shutil.copy2(args.promote / BUNDLE, bundle)
    else:
        build(bundle)

    bundle_hash = sha256(bundle)
    installer.write_text(TAG_LINE.sub(f"release_tag='{tag}'", template, count=1)
                         .replace("@GAZEBO_BUNDLE_SHA256@", bundle_hash))
    installer.chmod(0o755)
    metadata = {"tag": tag, "channel": channel, "source_commit": commit, "bundle": BUNDLE,
                "bundle_sha256": bundle_hash, "installer_sha256": sha256(installer)}
    if windows.is_file():
        embedded = b64encode(installer.read_bytes()).decode("ascii")
        script, replacements = WINDOWS_PAYLOAD.subn(lambda match: f"{match[1]}'{embedded}'", windows.read_text())
        if replacements != 1:
            raise ValueError("The Windows installer must embed exactly one Linux installer.")
        output = args.output / WINDOWS
        output.write_text(script)
        metadata["windows_installer_sha256"] = sha256(output)
    if args.promote:
        metadata["promoted_from"] = prior["tag"]
    (args.output / MANIFEST).write_text(json.dumps(metadata, indent=2) + "\n")


if __name__ == "__main__":
    main()
