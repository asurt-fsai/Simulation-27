#!/usr/bin/env bash
set -euo pipefail
repository="${ASURT_REPOSITORY:-asurt-fsai/Simulation-27}"
manifest=
branch=main
platform=linux
windows_root=
root=
maps=ask
skip_dependencies=false
with_wsl_runtime=false
standalone=false
compatibility=false
no_shortcuts=false
extra=()
while (($#)); do
    case "$1" in
        --repository) repository=${2:?}; shift 2 ;;
        --manifest) manifest=${2:?}; shift 2 ;;
        --platform) platform=${2:?}; shift 2 ;;
        --windows-root) windows_root=${2:?}; shift 2 ;;
        --root) root=${2:?}; shift 2 ;;
        --maps) maps=${2:?}; shift 2 ;;
        --branch) branch=${2:?}; shift 2 ;;
        --catalog) extra+=("$1" "${2:?}"); shift 2 ;;
        --no-shortcuts) no_shortcuts=true; extra+=("$1"); shift ;;
        --fixture) extra+=("$1"); shift ;;
        --skip-dependencies) skip_dependencies=true; shift ;;
        --standalone) standalone=true; shift ;;
        --with-wsl-runtime) with_wsl_runtime=true; shift ;;
        --help) echo "Usage: bash Install-ASURT.sh [--standalone] [--maps ask|all|none] [--repository OWNER/REPO]"; exit ;;
        *) echo "Unknown option: $1" >&2; exit 2 ;;
    esac
done

wsl2=false
kernel_release=$(uname -r)
if [[ "${kernel_release,,}" == *microsoft-standard* || "${kernel_release,,}" == *wsl2* ]]; then
    wsl2=true
fi
case "$platform" in
    linux)
        if [[ "$with_wsl_runtime" == true || -n "$windows_root" ]]; then
            echo 'Use Install-ASURT.ps1 on Windows to configure the Windows and WSL runtimes.' >&2
            exit 2
        fi
        ;;
    windows)
        if [[ "$wsl2" == false || -z "$windows_root" ]]; then
            echo 'Run Install-ASURT.ps1 on Windows. It provisions the Ubuntu WSL2 environment.' >&2
            exit 2
        fi
        ;;
    *) echo 'Unknown ASURT installation platform.' >&2; exit 2 ;;
esac

source /etc/os-release
architecture=$(dpkg --print-architecture)
arm64_compatibility=false
if [[ "$ID" == ubuntu && ( "$VERSION_ID" == 24.04 || "$VERSION_ID" == 26.04 ) && "$platform" == linux &&
      "$wsl2" == false && "$standalone" == false ]]; then
    if [[ "$architecture" == amd64 ]]; then
        compatibility=true
    elif [[ "$architecture" == arm64 && "$VERSION_ID" == 26.04 ]]; then
        compatibility=true
        arm64_compatibility=true
    fi
fi
if [[ "$standalone" == true ]]; then
    if [[ "$platform" != linux || "$with_wsl_runtime" == true || "$wsl2" == true ]]; then
        echo 'Standalone CARLA requires a native Linux installation.' >&2
        exit 2
    fi
    root="${root:-$HOME/.local/share/asurt-carla}"
    extra+=(--standalone)
    echo 'Installing standalone CARLA.'
else
    root="${root:-$HOME/.local/share/asurt}"
fi

public=false
[[ "${repository,,}" != 'asurt-fsai/simulation-27' ]] || public=true
if [[ "$public" == true && "$branch" != main && "$branch" != testing ]]; then
    echo 'Choose --branch main for Release or --branch testing for Testing.' >&2
    exit 2
fi

if [[ "$manifest" == https://* || -z "$manifest" ]]; then
    [[ "$repository" =~ ^[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+$ ]] ||
        { echo "Supply the GitHub repository with --repository OWNER/REPO." >&2; exit 2; }
fi
# The Gazebo archive is unrelated to the CARLA stack. Use an installer-local
# view of APT sources so its key cannot block Ubuntu or ROS package updates.
stage_apt_sources() {
    local configuration=$1 destination=$2 source target
    mkdir -p "$destination/apt-sources"
    for source in "$configuration/sources.list" "$configuration/sources.list.d/"*.list "$configuration/sources.list.d/"*.sources; do
        [[ -f "$source" ]] || continue
        if [[ "$source" == "$configuration/sources.list" ]]; then
            target="$destination/apt-sources.list"
        else
            target="$destination/apt-sources/${source##*/}"
        fi
        if [[ "$source" == *.sources ]]; then
            awk '
                BEGIN { RS = ""; FS = "\n" }
                function is_gazebo(uri) {
                    return uri ~ /^https?:\/\/packages\.osrfoundation\.org\/gazebo\/ubuntu(-[[:alnum:]_-]+)?\/?$/
                }
                {
                    body = ""; changed = 0; uris = ""; in_uris = 0
                    for (i = 1; i <= NF; ++i) {
                        line = $i
                        if (line ~ /^#/) {
                            body = body line "\n"
                            continue
                        }
                        if (tolower(line) ~ /^uris:[[:space:]]*/) {
                            in_uris = 1
                            sub(/^[^:]+:[[:space:]]*/, "", line)
                        } else if (!in_uris || line !~ /^[[:space:]]/) {
                            in_uris = 0
                            body = body line "\n"
                            continue
                        }
                        count = split(line, entries, /[[:space:]]+/)
                        for (j = 1; j <= count; ++j) {
                            if (is_gazebo(tolower(entries[j])))
                                changed = 1
                            else if (entries[j] != "")
                                uris = uris " " entries[j]
                        }
                    }
                    if (!changed) printf "%s\n\n", $0
                    else if (uris != "") printf "URIs:%s\n%s\n", uris, body
                }' "$source" >"$target"
        else
            awk '{
                if ($0 ~ /^[[:space:]]*deb(-src)?[[:space:]]/) {
                    uri = $0
                    sub(/^[[:space:]]*deb(-src)?[[:space:]]+/, "", uri)
                    sub(/^\[[^]]*\][[:space:]]+/, "", uri)
                    sub(/[[:space:]].*$/, "", uri)
                    if (tolower(uri) ~ /^https?:\/\/packages\.osrfoundation\.org\/gazebo\/ubuntu(-[[:alnum:]_-]+)?\/?$/) next
                }
                print
            }' "$source" >"$target"
        fi
    done
    touch "$destination/apt-sources.list"
}

apt_for_asurt() {
    local -a elevate=()
    if [[ "$(id -u)" != 0 ]]; then elevate=(sudo); fi
    stage_apt_sources /etc/apt "$temp"
    # Keep cached indices for sources omitted from the installer-local view.
    "${elevate[@]}" apt-get -o "Dir::Etc::sourcelist=$temp/apt-sources.list" \
        -o "Dir::Etc::sourceparts=$temp/apt-sources" -o APT::Get::List-Cleanup=false "$@"
}

configure_ubuntu_compatibility_apt() {
    local box=$1 ipv4=false
    # Distrobox uses the host network. Prefer IPv4 when the Jammy mirror is
    # reachable on it, and let APT choose the address family otherwise.
    if curl -4fsSI --connect-timeout 4 --max-time 8 \
        http://archive.ubuntu.com/ubuntu/dists/jammy/InRelease >/dev/null 2>&1; then
        ipv4=true
    fi
    # Distrobox 1.7 also mounts unrelated Boost headers when it sets up NVIDIA.
    # A dpkg hook removes those file mounts again after each container restart.
    cat > "$temp/jammy-boost-mounts.sh" <<'BOOST'
#!/bin/sh
set -eu
for header in \
    /usr/include/boost/compute/detail/nvidia_compute_capability.hpp \
    /usr/include/boost/compute/functional/detail/nvidia_ballot.hpp \
    /usr/include/boost/compute/functional/detail/nvidia_popcount.hpp
do
    if mountpoint -q "$header"; then
        umount -- "$header"
    fi
done
BOOST
    podman cp "$temp/jammy-boost-mounts.sh" "$box:/etc/apt/asurt-boost-mounts.sh"
    {
        printf 'Acquire::ForceIPv4 "%s";\n' "$ipv4"
        cat <<'APT'
Acquire::Retries "3";
Acquire::http::Timeout "20";
Acquire::https::Timeout "20";
APT::Update::Error-Mode "any";

DPkg::Pre-Invoke {
    "/bin/sh /etc/apt/asurt-boost-mounts.sh";
};
APT
    } > "$temp/jammy-apt.conf"
    podman cp "$temp/jammy-apt.conf" "$box:/etc/apt/apt.conf.d/99-asurt-ubuntu2204"
}

prepare_arm64_emulation() {
    local image=$1 output
    local -a probe=(podman run --rm --platform linux/amd64 "$image" dpkg --print-architecture)
    # Prefer an already configured translator (including Rosetta). Only install
    # QEMU when executing the AMD64 image actually fails with an exec format error.
    if ! output=$("${probe[@]}" 2>"$temp/amd64-probe.log"); then
        if [[ "$skip_dependencies" == false ]] && grep -qi 'exec format error' "$temp/amd64-probe.log"; then
            echo 'Installing Ubuntu QEMU userspace emulation for the AMD64 ASURT runtime.'
            apt_for_asurt update
            apt_for_asurt install -y qemu-user qemu-user-binfmt
            if ! output=$("${probe[@]}" 2>"$temp/amd64-probe.log"); then
                cat "$temp/amd64-probe.log" >&2
                echo 'AMD64 emulation is not working. Check binfmt registration and rerun the installer.' >&2
                return 2
            fi
        else
            cat "$temp/amd64-probe.log" >&2
            echo 'Could not execute the AMD64 Ubuntu image. Check Podman and x86-64 emulation.' >&2
            return 2
        fi
    fi
    if [[ "$output" != amd64 ]]; then
        echo "Expected an AMD64 Ubuntu image; got $output." >&2
        return 2
    fi
    echo 'AMD64 userspace emulation verified. ARM64 graphics and simulator performance are experimental.'
}

install_arm64_container_dependencies() {
    local box=$1
    # The translated guest cannot reliably perform setuid transitions (sudo).
    # Run only dependency provisioning as container root, using Podman's
    # existing rootless user namespace. No host mount or binfmt changes.
    echo 'Installing Ubuntu 22.04 dependencies through Podman container root.'
    {
        declare -f stage_apt_sources apt_for_asurt install_full_dependencies
        cat <<'ROOT_DEPENDENCIES'
set -euo pipefail
[[ "$(id -u)" == 0 && "$(dpkg --print-architecture)" == amd64 ]]
source /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 22.04 ]]
temp=$(mktemp -d)
trap 'rm -rf -- "$temp"' EXIT
printf '%s' "$1" | base64 -d > "$temp/manifest.json"
platform=linux
with_wsl_runtime=false
export DEBIAN_FRONTEND=noninteractive
missing=()
for name in python3 curl ca-certificates gh; do
    dpkg-query -W -f='${db:Status-Status}' "$name" 2>/dev/null | grep -qx installed || missing+=("$name")
done
if ((${#missing[@]})); then
    apt_for_asurt update
    apt_for_asurt install -y "${missing[@]}"
fi
install_full_dependencies
ROOT_DEPENDENCIES
    } | podman exec -i --user 0 --workdir / --env HOME=/root "$box" \
        bash -s -- "$(base64 -w0 "$temp/manifest.json")"
}

install_ubuntu_compatibility() {
    local box=asurt-ubuntu2204 status=0 started
    local image=docker.io/library/ubuntu:22.04 image_id image_arch
    local -a image_platform=()
    local -a graphics=() args=(bash "$temp/Install-ASURT.sh" --repository "$repository" --branch "$branch" --root "$root" --maps "$maps")
    export DBX_CONTAINER_MANAGER=podman
    if ! command -v distrobox-enter >/dev/null || ! command -v podman >/dev/null; then
        echo 'Install Distrobox and Podman to run the full ASURT stack on Ubuntu 24.04 or 26.04.' >&2
        return 2
    fi
    if [[ "$arm64_compatibility" == true ]]; then
        image_platform=(--platform linux/amd64)
        prepare_arm64_emulation "$image"
    fi
    podman container exists "$box" || status=$?
    if [[ "$status" == 1 ]]; then
        if [[ "$arm64_compatibility" == false ]] && command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; then graphics=(--nvidia); fi
        distrobox-create --yes --no-entry --name "$box" --image "$image" "${image_platform[@]}" \
            --additional-packages 'mesa-vulkan-drivers python3' "${graphics[@]}" </dev/null
    elif [[ "$status" != 0 ]]; then
        return "$status"
    fi
    if [[ "$arm64_compatibility" == true ]]; then
        image_id=$(podman container inspect --format '{{.Image}}' "$box")
        image_arch=$(podman image inspect --format '{{.Architecture}}' "$image_id")
        if [[ "$image_arch" != amd64 ]]; then
            echo "Existing $box container is $image_arch, not amd64. Rename or remove that container manually before retrying; your files have not been changed." >&2
            return 2
        fi
    fi
    podman cp "$box:/usr/lib/os-release" "$temp/jammy-os-release"
    if ! grep -Eq '^ID="?ubuntu"?$' "$temp/jammy-os-release" ||
        ! grep -Eq '^VERSION_ID="?22\.04"?$' "$temp/jammy-os-release"; then
        echo "The $box container must use Ubuntu 22.04." >&2
        return 2
    fi
    configure_ubuntu_compatibility_apt "$box"
    echo 'Preparing the Ubuntu 22.04 compatibility environment for the full ASURT stack.'
    started=$(date -Is)
    distrobox-enter --name "$box" --no-tty --no-workdir -- true </dev/null || {
        status=$?
        echo "The $box container could not finish setup. Recent container output follows." >&2
        podman logs --since "$started" --tail 25 "$box" >&2 || :
        return "$status"
    }
    if [[ "$skip_dependencies" == false ]]; then
        podman exec --user 0 "$box" sh -ec '
            audit=$(dpkg --audit)
            if [ -n "$audit" ]; then
                echo "Repairing the interrupted Ubuntu package installation…"
                apt-get update
                apt-get --fix-broken install -y
            fi
        '
        if [[ "$arm64_compatibility" == true ]]; then
            install_arm64_container_dependencies "$box"
            # The rest of the installer runs as the normal desktop user.
            args+=(--skip-dependencies)
        fi
    fi
    [[ -z "$manifest_source" ]] || args+=(--manifest "$manifest_source")
    [[ "$skip_dependencies" == false ]] || args+=(--skip-dependencies)
    echo 'Installing the full ASURT stack in the Ubuntu 22.04 compatibility environment.'
    args+=("${compatibility_args[@]}")
    # Preserve the existing entry filename for installed launchers and updates.
    {
    cat <<'ENTRY'
#!/usr/bin/env bash
set -euo pipefail
# Older Distrobox versions reconstruct a shell command. Send paths and arguments as data.
payload=$(printf '%s\0' "$PWD" "$@" | base64 -w0)
code='import base64, os, sys; cwd, *args = map(os.fsdecode, base64.b64decode(sys.argv[1]).split(bytes(1))[:-1]); os.path.isdir(cwd) and os.chdir(cwd); os.execvp(args[0], args)'
tty=()
[[ -t 0 && -t 1 ]] || tty=(--no-tty)
export DBX_CONTAINER_MANAGER=podman
clean=(env -u ROS_DISTRO -u ROS_VERSION -u ROS_PYTHON_VERSION
    -u AMENT_PREFIX_PATH -u COLCON_PREFIX_PATH -u CMAKE_PREFIX_PATH
    -u PYTHONHOME -u PYTHONPATH -u LD_LIBRARY_PATH -u ROS_PACKAGE_PATH
    -u ASURT_ARM64_COMPATIBILITY)
ENTRY
    if [[ "$arm64_compatibility" == true ]]; then
        printf '%s\n' 'clean+=(ASURT_ARM64_COMPATIBILITY=1)'
    fi
    cat <<'ENTRY'
exec distrobox-enter --name asurt-ubuntu2204 --no-workdir "${tty[@]}" -- "${clean[@]}" python3 -c "$code" "$payload"
ENTRY
    } > "$temp/ubuntu24-enter"
    chmod 755 "$temp/ubuntu24-enter"
    if [[ -t 0 && -t 1 ]]; then
        "$temp/ubuntu24-enter" "${args[@]}"
    else
        "$temp/ubuntu24-enter" "${args[@]}" </dev/null
    fi
    mv -f -- "$temp/ubuntu24-enter" "$root/.ubuntu24-enter"
    if [[ "$no_shortcuts" == false ]]; then
        retire_standalone_shortcuts
    fi
}

retire_standalone_shortcuts() {
    local desktop data folder shortcut
    desktop=$(xdg-user-dir DESKTOP) || desktop=
    data="${XDG_DATA_HOME:-$HOME/.local/share}"
    [[ "$data" == /* ]] || data="$HOME/.local/share"
    for folder in "$data/applications" "$desktop" "$HOME/Desktop"; do
        [[ "$folder" == /* ]] || continue
        shortcut="$folder/asurt-carla-standalone.desktop"
        if [[ -f "$shortcut" && ! -L "$shortcut" ]] &&
            grep -Fxq 'Name=ASURT CARLA (Standalone)' "$shortcut" &&
            grep -Fxq "Exec=\"$HOME/.local/share/asurt-carla/asurt-carla\"" "$shortcut"; then
            rm -- "$shortcut"
        fi
    done
}

if [[ "$compatibility" == true ]]; then
    root=$(realpath -m -- "$root")
    mkdir -p "$root"
    temp=$(mktemp -d "$root/.compat-install.XXXXXX")
    compatibility_args=("${extra[@]}")
else
    temp=$(mktemp -d)
fi
trap 'rm -rf -- "$temp"' EXIT

if [[ "$skip_dependencies" == false ]]; then
    if [[ "$ID" != ubuntu || ( "$architecture" != amd64 && "$arm64_compatibility" == false ) ||
          ( "$VERSION_ID" != 22.04 && "$compatibility" == false &&
            ( "$VERSION_ID" != 24.04 || "$standalone" == false ) ) ]]; then
        echo 'Use Ubuntu 22.04/24.04/26.04 AMD64, or Ubuntu 26.04 ARM64 (experimental AMD64 emulation) for the full stack. Standalone supports AMD64 22.04/24.04.' >&2
        exit 2
    fi
    if [[ "$(id -u)" == 0 ]]; then
        echo "Run as your desktop user. The installer will request sudo for system packages." >&2
        exit 2
    fi
    missing=()
    bootstrap_packages=(python3 curl ca-certificates)
    if [[ "$standalone" == true ]]; then
        bootstrap_packages+=(libvulkan1 mesa-vulkan-drivers libglu1-mesa libx11-6 libxext6 libxrandr2
            libxcursor1 libxi6 libxss1 libxxf86vm1 libxkbcommon0 xdg-user-dirs)
    fi
    if [[ "$compatibility" == true ]]; then
        bootstrap_packages+=(distrobox podman uidmap slirp4netns fuse-overlayfs dbus-user-session xdg-user-dirs)
    fi
    if [[ -z "$manifest" && "$public" == false ]]; then bootstrap_packages+=(gh); fi
    for name in "${bootstrap_packages[@]}"; do
        dpkg-query -W -f='${db:Status-Status}' "$name" 2>/dev/null | grep -qx installed || missing+=("$name")
    done
    if ((${#missing[@]})); then
        apt_for_asurt update
        apt_for_asurt install -y "${missing[@]}"
    fi
fi

if [[ -z "$manifest" && "$public" == true ]]; then
    if [[ "$branch" == testing ]]; then
        testing_tag=$(python3 - "$repository" <<'PY'
import json
from itertools import count
import re
import sys
from time import sleep
from urllib.error import HTTPError, URLError
from urllib.request import urlopen

def release_page(index):
    for attempt in range(3):
        try:
            with urlopen(index, timeout=15) as stream:
                return json.load(stream)
        except HTTPError as error:
            if attempt == 2 or error.code not in (408, 429, 500, 502, 503, 504):
                raise
        except (URLError, TimeoutError, ConnectionError):
            if attempt == 2:
                raise
        sleep(attempt + 1)

latest = None
for page in count(1):
    index = f"https://api.github.com/repos/{sys.argv[1]}/releases?per_page=100&page={page}"
    releases = release_page(index)
    builds = (tag for release in releases if release["prerelease"] and not release["draft"]
              and any(asset["name"] == "asurt-release.json" for asset in release["assets"])
              if (tag := re.fullmatch(r"testing-(\d+)", release["tag_name"])))
    for tag in builds:
        if latest is None or int(tag[1]) > int(latest[1]):
            latest = tag
    if len(releases) < 100:
        break
if latest is None:
    sys.exit("No published ASURT testing build is available.")
print(latest[0])
PY
        )
        manifest="https://github.com/$repository/releases/download/$testing_tag/asurt-release.json"
    else
        manifest="https://github.com/$repository/releases/latest/download/asurt-release.json"
    fi
fi

manifest_source=$manifest
if [[ -z "$manifest_source" ]]; then
    if ! gh api --hostname github.com user >/dev/null 2>&1; then
        printf 'Sign into GitHub with access to %s.\n' "$repository"
        gh auth login --hostname github.com --web
    fi
    gh release download --repo "$repository" --pattern asurt-release.json --dir "$temp"
    mv -- "$temp/asurt-release.json" "$temp/manifest.json"
    extra+=(--github-cli)
elif [[ "$manifest_source" == https://* ]]; then
    curl -fsSL --connect-timeout 15 --retry 2 --retry-connrefused "$manifest_source" -o "$temp/manifest.json"
else
    cp -- "$manifest_source" "$temp/manifest.json"
fi
python3 - "$temp/manifest.json" "$manifest_source" "$repository" "$temp" "$compatibility" <<'PY'
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys

meta, source, repo, output, compatibility = sys.argv[1:]
data = json.loads(Path(meta).read_text())
tag = data["tag"]
if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9._-]*", tag):
    sys.exit("Invalid ASURT release tag.")
bootstrap = {"linux_installer": "Install-ASURT.sh"} if compatibility == "true" else {"updater": "asurt_update.py"}
for key, name in bootstrap.items():
    asset = data[key]
    checksum = asset["sha256"]
    if asset["file"] != name or not re.fullmatch(r"[a-f0-9]{64}", checksum):
        sys.exit(f"Invalid ASURT {key} asset.")
    target = Path(output) / name
    if not source:
        subprocess.run(["gh", "release", "download", tag, "--repo", repo,
                        "--pattern", name, "--dir", output], check=True)
    elif source.startswith("https://"):
        subprocess.run(["curl", "-fsSL", "--connect-timeout", "15", "--retry", "2", "--retry-connrefused",
                        f"https://github.com/{repo}/releases/download/{tag}/{name}", "-o", str(target)], check=True)
    else:
        shutil.copyfile(Path(source).resolve().parent / name, target)
    if hashlib.sha256(target.read_bytes()).hexdigest() != checksum:
        sys.exit(f"ASURT {name} checksum verification failed.")
PY

install_full_dependencies() {
    local url name
    local -a packages missing
    if ! apt-cache show ros-humble-ros-base >/dev/null 2>&1; then
        echo "Installing the ROS 2 Ubuntu repository configurationâ€¦"
        url=$(python3 - <<'PY'
import json
from urllib.request import urlopen
with urlopen("https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest", timeout=60) as r:
    assets = json.load(r)["assets"]
for asset in assets:
    if asset["name"].startswith("ros2-apt-source_") and asset["name"].endswith(".jammy_all.deb"):
        print(asset["browser_download_url"])
        break
else:
    raise SystemExit("The ROS 2 repository did not provide an Ubuntu 22.04 package.")
PY
        )
        [[ "$url" == https://github.com/ros-infrastructure/ros-apt-source/releases/download/* ]]
        curl -fsSL --retry 2 "$url" -o "$temp/ros2-apt-source.deb"
        apt_for_asurt install -y "$temp/ros2-apt-source.deb"
        apt_for_asurt update
    fi
    python3 - "$temp/manifest.json" >"$temp/ubuntu-packages.txt" <<'PY'
import json
from pathlib import Path
import re
import sys
packages = json.loads(Path(sys.argv[1]).read_text())["ubuntu_packages"]
if not isinstance(packages, list) or not all(isinstance(p, str) and re.fullmatch(r"[a-z0-9][a-z0-9+.-]*", p) for p in packages):
    raise SystemExit("Invalid Ubuntu dependency list in release manifest.")
print("\n".join(packages))
PY
    mapfile -t packages <"$temp/ubuntu-packages.txt"
    if [[ "$platform" == windows ]]; then
        packages+=(vulkan-tools libdrm2 libxcb1 libx11-xcb1 libxcb-dri3-0 libxcb-present0
            libxcb-xfixes0 libxcb-sync1 libxcb-randr0 libxcb-shm0 libxshmfence1 libexpat1 zlib1g libzstd1)
        if [[ "$with_wsl_runtime" == true ]]; then
            packages+=(tigervnc-standalone-server novnc websockify x11-utils xdg-user-dirs dbus-x11
                xfce4-session xfce4-settings xfce4-panel xfdesktop4 xfwm4 xfce4-terminal thunar)
        fi
    fi
    if [[ "$platform" == linux ]]; then
        packages+=(mesa-vulkan-drivers vulkan-tools xterm)
    fi
    missing=()
    for name in "${packages[@]}"; do
        dpkg-query -W -f='${db:Status-Status}' "$name" 2>/dev/null | grep -qx installed || missing+=("$name")
    done
    if ((${#missing[@]})); then
        apt_for_asurt update
        apt_for_asurt install -y "${missing[@]}"
    fi
}

if [[ "$compatibility" == true ]]; then
    install_ubuntu_compatibility
    exit
fi

if [[ "$skip_dependencies" == false && "$standalone" == false ]]; then
    install_full_dependencies
fi
if [[ "$platform" == windows && "$with_wsl_runtime" == true ]]; then
    mkdir -p -- "$root"
    touch -- "$root/.private-viewer"
fi
if [[ "$skip_dependencies" == false && "$platform" == windows ]]; then
    kit="$HOME/.local/opt/asurt-dozen-20261024"
    dozen_archive=asurt-mesa-dozen-wsl-team-kit-20261024.tar.gz
    dozen_sha=f729e89f8e069b4e717a3b38d5ce89311789a38b81e450d4b6014e08b3204200
    if [[ ! -e "$kit" && ! -L "$kit" ]]; then
        echo 'Installing the pinned Mesa Dozen userspace driver inside WSL.'
        dozen_release=$(python3 - "$temp/manifest.json" "$dozen_archive" "$dozen_sha" <<'PY'
import json
from pathlib import Path
import re
import sys

manifest = json.loads(Path(sys.argv[1]).read_text())
asset = manifest.get("wsl_graphics")
if asset is not None:
    tag = asset.get("tag", manifest["tag"])
    if (asset["file"], asset["sha256"]) != tuple(sys.argv[2:]) or not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9._-]*", tag):
        sys.exit("Invalid Mesa Dozen asset in the release manifest.")
    print(tag)
PY
        )
        if [[ -z "$dozen_release" ]]; then
            curl -fsSL --retry 2 "https://github.com/hassanradwannn/Mesa-Dozen-Custom-WSL-driver-for-Carla/releases/download/v0.1.0/$dozen_archive" -o "$temp/$dozen_archive"
        elif [[ -z "$manifest_source" ]]; then
            gh release download "$dozen_release" --repo "$repository" --pattern "$dozen_archive" --dir "$temp"
        elif [[ "$manifest_source" == https://* ]]; then
            curl -fsSL --retry 2 "https://github.com/$repository/releases/download/$dozen_release/$dozen_archive" -o "$temp/$dozen_archive"
        else
            cp -- "$(dirname -- "$manifest_source")/$dozen_archive" "$temp/$dozen_archive"
        fi
        printf '%s  %s\n' "$dozen_sha" "$temp/$dozen_archive" | sha256sum --check
        mkdir "$temp/dozen"
        tar -xzf "$temp/$dozen_archive" -C "$temp/dozen"
        ASURT_DOZEN_PREFIX="$kit" bash "$temp/dozen/scripts/install.sh"
    fi
    expected_driver=cce0e8ac41b33b179c58e1a315c94d153fe1a7f031e57d09585a7d20616ccf78
    printf '%s  %s\n' "$expected_driver" "$kit/variants/descriptor-reset-candidate/lib/x86_64-linux-gnu/libvulkan_dzn.so" | sha256sum --check
    bash "$kit/scripts/verify.sh" --files-only
    if timeout 30 "$kit/scripts/run-dozen.sh" --variant descriptor-reset-candidate vulkaninfo --summary >"$temp/dozen-vulkan.log" 2>&1 &&
       adapters=$(awk '
           function report() {
               if (driver == "Dozen" &&
                   (type == "PHYSICAL_DEVICE_TYPE_DISCRETE_GPU" || type == "PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU") &&
                   name ~ /^Microsoft Direct3D12 \(.+\)$/ && name !~ /Microsoft Basic Render Driver/) {
                   print "  " name " [" type "]"
                   found = 1
               }
           }
           /^GPU[0-9]+:/ { report(); driver = type = name = ""; device = 1; next }
           device && /^[[:space:]]*driverName[[:space:]]*=/ { sub(/^[^=]+=[[:space:]]*/, ""); driver = $0 }
           device && /^[[:space:]]*deviceType[[:space:]]*=/ { sub(/^[^=]+=[[:space:]]*/, ""); type = $0 }
           device && /^[[:space:]]*deviceName[[:space:]]*=/ { sub(/^[^=]+=[[:space:]]*/, ""); name = $0 }
           END { report(); exit !found }
       ' "$temp/dozen-vulkan.log"); then
        printf 'WSL2 Mesa Dozen hardware adapters:\n%s\n' "$adapters"
    else
        cat "$temp/dozen-vulkan.log" >&2
        echo 'The Dozen files are installed. WSLg CARLA needs a working Windows GPU driver with WSL GPU support.' >&2
    fi
fi
if [[ "$platform" == windows && "$with_wsl_runtime" == true ]]; then extra+=(--with-wsl-runtime); fi
[[ -z "$windows_root" ]] || extra+=(--windows-root "$windows_root")
[[ -z "$manifest" ]] || extra+=(--manifest "$manifest")
python3 "$temp/asurt_update.py" --metadata "$temp/manifest.json" --repository "$repository" --root "$root" --platform "$platform" --maps "$maps" --branch "$branch" "${extra[@]}"
