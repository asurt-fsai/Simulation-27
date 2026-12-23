"""Select and install Gazebo updates without using CARLA's release endpoints."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from tempfile import TemporaryDirectory
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

REPO = "asurt-fsai/Simulation-27"
TAGS = {"release": re.compile(r"gazebo-v(\d+)\.(\d+)\.(\d+)\Z"),
        "testing": re.compile(r"gazebo-testing-(\d+)\Z")}
PREFIXES = {"release": "gazebo-v", "testing": "gazebo-testing-"}
INSTALLER = "Install-ASURT-Gazebo.sh"
MANIFEST = "asurt-gazebo-release.json"
BUNDLE = "ASURT-Gazebo-Linux-x64.tar.gz"


def version(tag, channel):
    match = TAGS[channel].fullmatch(tag)
    return tuple(map(int, match.groups())) if match else None


def get(url):
    for attempt in range(3):
        try:
            request = Request(url, headers={"User-Agent": "ASURT-Gazebo-Updater"})
            with urlopen(request, timeout=12) as response:
                return response.read()
        except HTTPError as error:
            if error.code not in (408, 429, 500, 502, 503, 504) or attempt == 2:
                raise
        except (URLError, TimeoutError):
            if attempt == 2:
                raise
        time.sleep(attempt + 1)


def newest(channel):
    api = f"https://api.github.com/repos/{REPO}"
    refs = json.loads(get(f"{api}/git/matching-refs/tags/{PREFIXES[channel]}"))
    tags = [item["ref"].removeprefix("refs/tags/") for item in refs]
    candidates = [tag for tag in tags if version(tag, channel)]
    for tag in sorted(candidates, key=lambda tag: version(tag, channel), reverse=True):
        try:
            release = json.loads(get(f"{api}/releases/tags/{tag}"))
        except HTTPError as error:
            if error.code == 404:
                continue
            raise
        assets = {asset["name"] for asset in release["assets"]}
        # Existing gazebo-v releases can still carry the old prerelease flag.
        channel_matches = channel == "release" or release["prerelease"]
        if (release["tag_name"] == tag and channel_matches and not release["draft"]
                and {INSTALLER, MANIFEST, BUNDLE} <= assets):
            return tag
    return None


def preferred_channel(installed_channel):
    config = Path(os.environ.get("ASURT_GAZEBO_CONFIG", Path.home() / ".config/asurt-gazebo"))
    try:
        preference = json.loads((config / "updates.json").read_text())
    except (OSError, ValueError):
        return installed_channel
    channel = preference.get("channel") if isinstance(preference, dict) else None
    return channel.lower() if isinstance(channel, str) and channel.lower() in TAGS else installed_channel


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("check", "install"))
    parser.add_argument("root", type=Path)
    parser.add_argument("--channel", choices=TAGS)
    parser.add_argument("--expect-tag")
    parser.add_argument("--json", action="store_true")
    # The wrapper uses -- to separate updater options from installer flags.
    argv = sys.argv[1:]
    separator = argv.index("--") if "--" in argv else len(argv)
    args = parser.parse_args(argv[:separator])
    installer_flags = argv[separator + 1:]
    current = (args.root / "current/release-tag").read_text().strip()
    installed_channel = next((channel for channel in TAGS if version(current, channel)), None)
    if installed_channel is None:
        raise ValueError("The installed Gazebo tag is invalid.")
    channel = args.channel or preferred_channel(installed_channel)
    published = newest(channel)
    available = bool(published and (channel != installed_channel or version(published, channel) > version(current, channel)))
    if args.json:
        print(json.dumps({"installed": current, "channel": channel, "available": published if available else None}))
    elif not published:
        print(f"Installed {current}. No Gazebo {channel} build is published yet.")
    elif not available:
        print(f"ASURT Gazebo {current} is up to date on {channel}.")
    else:
        print(f"ASURT Gazebo {current} can install {published}.", flush=True)
    if args.action != "install":
        return
    if args.expect_tag and args.expect_tag != (published if available else None):
        raise ValueError("The channel changed since the last check. Check for updates again.")
    if not available:
        return
    print("Gazebo update: Downloading the verified installer…", flush=True)
    base = f"https://github.com/{REPO}/releases/download/{published}"
    metadata = json.loads(get(f"{base}/{MANIFEST}"))
    if metadata.get("tag") != published or metadata.get("channel", channel) != channel:
        raise ValueError("The Gazebo release manifest does not match the selected channel and tag.")
    body = get(f"{base}/{INSTALLER}")
    if hashlib.sha256(body).hexdigest() != metadata.get("installer_sha256"):
        raise ValueError("The Gazebo installer failed its checksum.")
    with TemporaryDirectory(prefix="asurt-gazebo-update-") as scratch:
        installer = Path(scratch) / INSTALLER
        installer.write_bytes(body)
        subprocess.run(["bash", str(installer), *installer_flags], check=True)


if __name__ == "__main__":
    try:
        main()
    except (URLError, TimeoutError, OSError, ValueError, subprocess.CalledProcessError) as error:
        raise SystemExit(f"Gazebo update failed: {error}") from None
