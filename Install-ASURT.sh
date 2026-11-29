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
        --no-shortcuts|--fixture) extra+=("$1"); shift ;;
        --skip-dependencies) skip_dependencies=true; shift ;;
        --standalone) standalone=true; shift ;;
        --with-wsl-runtime) with_wsl_runtime=true; shift ;;
        --help) echo "Usage: bash Install-ASURT.sh [--standalone] [--maps ask|all|none] [--repository OWNER/REPO]"; exit ;;
        *) echo "Unknown option: $1" >&2; exit 2 ;;
    esac
done

wsl2=false
kernel_release=$(uname -r)
if [[ "$kernel_release" == *microsoft-standard* || "$kernel_release" == *WSL2* ]]; then
    wsl2=true
fi

source /etc/os-release
if [[ "$ID" == ubuntu && "$VERSION_ID" == 24.04 && "$platform" == linux && "$wsl2" == false ]]; then
    standalone=true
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
    stage_apt_sources /etc/apt "$temp"
    # Keep cached indices for sources omitted from the installer-local view.
    sudo apt-get -o "Dir::Etc::sourcelist=$temp/apt-sources.list" \
        -o "Dir::Etc::sourceparts=$temp/apt-sources" -o APT::Get::List-Cleanup=false "$@"
}

temp=$(mktemp -d)
trap 'rm -rf -- "$temp"' EXIT

if [[ "$skip_dependencies" == false ]]; then
    if [[ "$ID" != ubuntu || "$(uname -m)" != x86_64 ||
          ( "$VERSION_ID" != 22.04 && ( "$VERSION_ID" != 24.04 || "$standalone" == false ) ) ]]; then
        echo "The ASURT ROS stack requires Ubuntu 22.04 x86-64. Standalone CARLA also supports Ubuntu 24.04 x86-64." >&2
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
python3 - "$temp/manifest.json" "$manifest_source" "$repository" "$temp/asurt_update.py" <<'PY'
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys

meta, source, repo, output = sys.argv[1:]
data = json.loads(Path(meta).read_text())
tag = data["tag"]
asset = data["updater"]
name, checksum = asset["file"], asset["sha256"]
if name != "asurt_update.py" or not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9._-]*", tag):
    sys.exit("Invalid ASURT updater asset or release tag.")
target = Path(output)
if not source:
    subprocess.run(["gh", "release", "download", tag, "--repo", repo,
                    "--pattern", name, "--dir", str(target.parent)], check=True)
elif source.startswith("https://"):
    subprocess.run(["curl", "-fsSL", "--connect-timeout", "15", "--retry", "2", "--retry-connrefused",
                    f"https://github.com/{repo}/releases/download/{tag}/{name}", "-o", str(target)], check=True)
else:
    shutil.copyfile(Path(source).resolve().parent / name, target)
if not re.fullmatch(r"[a-f0-9]{64}", checksum) or hashlib.sha256(target.read_bytes()).hexdigest() != checksum:
    sys.exit("ASURT updater checksum verification failed.")
PY

if [[ "$skip_dependencies" == false && "$standalone" == false ]]; then
    if ! apt-cache show ros-humble-ros-base >/dev/null 2>&1 && [[ ! -r /opt/ros/humble/setup.bash ]]; then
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
    if [[ "$platform" == windows || "$wsl2" == true ]]; then
        packages+=(vulkan-tools libdrm2 libxcb1 libx11-xcb1 libxcb-dri3-0 libxcb-present0
            libxcb-xfixes0 libxcb-sync1 libxcb-randr0 libxcb-shm0 libxshmfence1 libexpat1 zlib1g libzstd1)
        if [[ "$with_wsl_runtime" == true && -f "$root/.private-viewer" ]]; then
            packages+=(tigervnc-standalone-server novnc websockify x11-utils openbox)
        fi
    fi
    if [[ "$platform" == linux ]]; then
        packages+=(xterm)
    fi
    missing=()
    for name in "${packages[@]}"; do
        dpkg-query -W -f='${db:Status-Status}' "$name" 2>/dev/null | grep -qx installed || missing+=("$name")
    done
    if ((${#missing[@]})); then
        apt_for_asurt update
        apt_for_asurt install -y "${missing[@]}"
    fi
fi
if [[ "$skip_dependencies" == false && ( "$platform" == windows || "$wsl2" == true ) ]]; then
    [[ "$wsl2" == true ]] || {
        echo 'The Windows installation must run inside Ubuntu on WSL2.' >&2
        exit 2
    }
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
