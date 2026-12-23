#!/usr/bin/env bash
set -euo pipefail

release_tag='gazebo-v0.1.11'
release_tag=${ASURT_GAZEBO_INSTALL_TAG:-$release_tag}
[[ $release_tag =~ ^gazebo-(v[0-9]+[.][0-9]+[.][0-9]+|testing-[0-9]+)$ ]] || exit 2
release_url="https://github.com/asurt-fsai/Simulation-27/releases/download/$release_tag"
bundle_name='ASURT-Gazebo-Linux-x64.tar.gz'
bundle_hash='@GAZEBO_BUNDLE_SHA256@'
source_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
prefix="${XDG_DATA_HOME:-$HOME/.local/share}/asurt-gazebo"
extra_env=
container=asurt-gazebo-ubuntu2204
inside=false
force_container=false
skip_dependencies=false
shortcuts=true
jobs=2
original_args=("$@")

phase() { printf 'Gazebo update: %s\n' "$*"; }
die() { printf 'ASURT Gazebo: %s\n' "$*" >&2; exit 1; }
while (($#)); do
    case "$1" in
        --inside-distrobox) inside=true; shift ;;
        --container) force_container=true; shift ;;
        --prefix) prefix=${2:?}; shift 2 ;;
        --asurt-release) shift 2 ;; # Accept launcher arguments saved by older releases.
        --skip-dependencies) skip_dependencies=true; shift ;;
        --runtime-env) extra_env=${2:?}; shift 2 ;;
        --no-shortcuts) shortcuts=false; shift ;;
        --jobs) jobs=${2:?}; shift 2 ;;
        --help)
            cat <<'HELP'
Usage: bash Install-ASURT-Gazebo.sh [options]

Ubuntu 22.04 installs natively. Ubuntu 24.04 through 26.04 and other
supported Linux hosts run the Jammy runtime in Distrobox.
The Gazebo archive includes its ROS modules, vehicle, and cone tracks.

  --container            Use Distrobox on Ubuntu 22.04 as well
  --prefix PATH          Installation directory
  --no-shortcuts         Skip desktop and application menu entries
  --jobs N               Limit parallel plugin builds (default 2)
  --skip-dependencies    Use preinstalled system packages
  --runtime-env PATH     Use a trusted local Gazebo environment with --skip-dependencies
HELP
            exit 0 ;;
        *) die "Unknown option $1. See --help." ;;
    esac
done

[[ $(uname -s) == Linux && $(uname -m) == x86_64 ]] || die 'The bundled ROS modules require x86-64 Linux.'
[[ $(id -u) != 0 ]] || die 'Run the installer as your desktop user.'
[[ $jobs =~ ^[1-9][0-9]*$ ]] || die '--jobs must be a positive integer.'
[[ -z $extra_env || $skip_dependencies == true ]] || die '--runtime-env requires --skip-dependencies.'
for utility in realpath mktemp tar sha256sum flock; do
    command -v "$utility" >/dev/null || die "Missing host utility: $utility"
done
prefix=$(realpath -m -- "$prefix")
if [[ -n $extra_env ]]; then extra_env=$(realpath -e -- "$extra_env"); fi
source /etc/os-release

scratch=$(mktemp -d "${TMPDIR:-/tmp}/asurt-gazebo-install.XXXXXXXX")
shared_source=
trap 'rm -rf -- "$scratch"; if [[ -n "$shared_source" ]]; then rm -rf -- "$shared_source"; fi' EXIT
if [[ ! -r "$source_root/packaging/asurt-gazebo-runtime" ]]; then
    [[ $bundle_hash =~ ^[a-f0-9]{64}$ ]] || die 'Use this script from the Gazebo checkout or from the published release.'
    archive="$source_root/$bundle_name"
    if [[ ! -f "$archive" ]]; then
        if ! command -v curl >/dev/null && [[ $skip_dependencies == false ]] &&
            command -v apt-get >/dev/null && command -v sudo >/dev/null; then
            sudo apt-get update
            sudo apt-get --no-remove install -y ca-certificates curl
        fi
        command -v curl >/dev/null || die 'Install curl to download the Gazebo release.'
        archive="$scratch/$bundle_name"
        phase "Downloading Gazebo and its map assets…"
        curl -fsSL --connect-timeout 15 --speed-limit 1024 --speed-time 60 --retry 3 "$release_url/$bundle_name" -o "$archive"
    fi
    phase "Verifying and unpacking the release archive…"
    printf '%s  %s\n' "$bundle_hash" "$archive" | sha256sum --check --status ||
        die 'The Gazebo release archive failed its checksum.'
    tar --no-same-owner -xzf "$archive" -C "$scratch"
    ASURT_GAZEBO_INSTALL_TAG="$release_tag" bash "$scratch/Gazebo/Install-ASURT-Gazebo.sh" "${original_args[@]}"
    exit
fi

copy_source() {
    local destination=$1
    mkdir -p "$destination"
    tar -C "$source_root" --exclude=__pycache__ --exclude='*.pyc' -cf - \
        Install-ASURT-Gazebo.sh packaging images/asurt.png fsai_sim_tools fsai_worlds fsai_description fsai_gazebo |
        tar --no-same-owner -xf - -C "$destination"
}

use_container=false
if [[ $inside == false && ( $force_container == true || $ID != ubuntu || $VERSION_ID != 22.04 ) ]]; then
    use_container=true
fi

desktop_install() {
    local application desktop shortcut temp
    application="${XDG_DATA_HOME:-$HOME/.local/share}/applications"
    desktop=$(xdg-user-dir DESKTOP 2>/dev/null || true)
    if [[ -z $desktop || $desktop == "$HOME" ]]; then desktop="$HOME/Desktop"; fi
    mkdir -p "$application" "$desktop"
    # The Desktop Entry spec requires escaping both its value and the Exec token.
    local exec_path=$prefix/bin/asurt-gazebo
    exec_path=${exec_path//\\/\\\\\\\\}
    exec_path=${exec_path//\"/\\\\\"}
    exec_path=${exec_path//\$/\\\\\$}
    exec_path=${exec_path//\`/\\\\\`}
    exec_path=${exec_path//%/%%}
    local icon_path=$prefix/current/Gazebo/images/asurt.png
    icon_path=${icon_path//\\/\\\\}
    for shortcut in "$application/asurt-gazebo-manager.desktop" "$desktop/asurt-gazebo-manager.desktop"; do
        temp=$(mktemp "${shortcut}.XXXXXXXX")
        cat > "$temp" <<EOF
[Desktop Entry]
Type=Application
Name=ASURT Gazebo System Manager
Comment=Run ASURT Gazebo and manage tracks and ROS modules
Exec="$exec_path"
Icon=$icon_path
Terminal=false
Categories=Science;Robotics;
StartupNotify=true
EOF
        chmod 755 "$temp"
        mv -Tf "$temp" "$shortcut"
    done
    if command -v gio >/dev/null; then
        gio set "$desktop/asurt-gazebo-manager.desktop" metadata::trusted true 2>/dev/null || true
    fi
}

install_launcher() {
    local mode=$1 engine=${2:-} temporary name
    local -a update_args=(--prefix "$prefix" --jobs "$jobs")
    if [[ $mode == distrobox ]]; then update_args+=(--container); fi
    if [[ $skip_dependencies == true ]]; then update_args+=(--skip-dependencies); fi
    if [[ $shortcuts == false ]]; then update_args+=(--no-shortcuts); fi
    if [[ -n $extra_env ]]; then update_args+=(--runtime-env "$extra_env"); fi
    mkdir -p "$prefix/bin"
    temporary=$(mktemp "$prefix/bin/.launch-conf.XXXXXXXX")
    {
        printf 'gazebo_mode=%q\ngazebo_engine=%q\ngazebo_container=%q\n' "$mode" "$engine" "$container"
        printf 'gazebo_install_args=('
        printf '%q ' "${update_args[@]}"
        printf ')\n'
    } >"$temporary"
    for name in asurt-gazebo update-gazebo.py; do
        install -m 755 "$source_root/packaging/$name" "$prefix/bin/.$name.new"
        mv -Tf "$prefix/bin/.$name.new" "$prefix/bin/$name"
    done
    mv -Tf "$temporary" "$prefix/bin/launch.conf"
}

install_container_tools() {
    local -a packages=()
    if ! command -v podman >/dev/null && ! command -v docker >/dev/null; then packages+=(podman); fi
    if ! command -v curl >/dev/null; then packages+=(curl); fi
    if ! command -v python3 >/dev/null; then
        if command -v pacman >/dev/null; then packages+=(python); else packages+=(python3); fi
    fi
    if (("${#packages[@]}")); then
        [[ $skip_dependencies == false ]] || die "Missing host tools: ${packages[*]}"
        if command -v apt-get >/dev/null; then
            sudo apt-get update
            sudo apt-get --no-remove install -y "${packages[@]}" uidmap
        elif command -v dnf >/dev/null; then
            sudo dnf install -y "${packages[@]}"
        elif command -v pacman >/dev/null; then
            sudo pacman -S --needed --noconfirm "${packages[@]}"
        elif command -v zypper >/dev/null; then
            sudo zypper --non-interactive install "${packages[@]}"
        else
            die 'Install Podman or Docker and Python 3 through your distribution.'
        fi
    fi
    export PATH="$prefix/container-tools/bin:$PATH"
    if ! command -v distrobox-enter >/dev/null || ! command -v distrobox-create >/dev/null; then
        [[ $skip_dependencies == false ]] || die 'Distrobox is required with --skip-dependencies.'
        command -v curl >/dev/null || die 'Install curl to download Distrobox.'
        curl -fsSL --retry 3 https://codeload.github.com/89luca89/distrobox/tar.gz/refs/tags/1.8.2.6 -o "$scratch/distrobox.tar.gz"
        printf '%s  %s\n' 693c85f44720f9c2be8691141eaa1dc2773ee37e63ae02fff8b838dcf54c413e "$scratch/distrobox.tar.gz" |
            sha256sum --check --status || die 'The Distrobox archive failed its checksum.'
        tar --no-same-owner -xzf "$scratch/distrobox.tar.gz" -C "$scratch"
        sh "$scratch/distrobox-1.8.2.6/install" --prefix "$prefix/container-tools"
    fi
}

if [[ $use_container == true ]]; then
    install_container_tools
    if command -v podman >/dev/null && podman info >/dev/null 2>&1; then
        engine=podman
    elif command -v docker >/dev/null && docker info >/dev/null 2>&1; then
        engine=docker
    else
        die 'Podman or Docker must be usable by the current user. Run podman info or docker info to see the engine error.'
    fi
    export DBX_CONTAINER_MANAGER=$engine
    exists=false
    if [[ $engine == podman ]]; then
        if podman container exists "$container"; then exists=true; fi
    else
        if docker container inspect "$container" >/dev/null 2>&1; then exists=true; fi
    fi
    if [[ $exists == false ]]; then
        gpu=()
        if command -v nvidia-smi >/dev/null && nvidia-smi -L >/dev/null 2>&1; then gpu+=(--nvidia); fi
        distrobox-create --yes --no-entry --name "$container" --image docker.io/library/ubuntu:22.04 "${gpu[@]}"
    fi
    phase "Preparing the Ubuntu 22.04 container…"
    shared_source=$(mktemp -d "$HOME/.asurt-gazebo-stage.XXXXXXXX")
    copy_source "$shared_source"
    inner=(--inside-distrobox --no-shortcuts --prefix "$prefix" --jobs "$jobs")
    if [[ $skip_dependencies == true ]]; then inner+=(--skip-dependencies); fi
    if [[ -n $extra_env ]]; then inner+=(--runtime-env "$extra_env"); fi
    distrobox-enter --name "$container" --no-tty --no-workdir -- env ASURT_GAZEBO_INSTALL_TAG="$release_tag" bash "$shared_source/Install-ASURT-Gazebo.sh" "${inner[@]}"
    exec 9>>"$prefix/.install.lock"
    flock -w 120 9 || die "Another Gazebo installation is still running."
    install_launcher distrobox "$engine"
    if [[ $shortcuts == true ]]; then desktop_install; fi
    python3 "$source_root/packaging/prune-installations.py" "$prefix"
    printf 'ASURT Gazebo installed in Distrobox %s. Run %s/bin/asurt-gazebo --check to verify.\n' "$container" "$prefix"
    exit
fi

[[ $ID == ubuntu && $VERSION_ID == 22.04 ]] || die 'The Gazebo runtime must be installed inside Ubuntu 22.04.'
install_jammy_packages() {
    local packages installed
    mapfile -t packages < "$source_root/packaging/packages-jammy.txt"
    packages+=(ca-certificates curl gnupg)
    installed=$({ dpkg-query -W -f='${db:Status-Status}\n' "${packages[@]}" 2>/dev/null || true; } |
        awk '$0 == "installed" {count++} END {print count + 0}')
    if [[ $installed == "${#packages[@]}" ]]; then
        return
    fi
    sudo apt-get update
    sudo apt-get --no-remove install -y ca-certificates curl gnupg
    if ! apt-cache show ros-humble-ros-base >/dev/null 2>&1; then
        install -m 644 "$source_root/packaging/ros2-apt-source-jammy.deb" "$scratch/ros2-apt-source.deb"
        chmod 755 "$scratch"
        sudo apt-get --no-remove install -y "$scratch/ros2-apt-source.deb"
    fi
    if ! apt-cache show gz-harmonic >/dev/null 2>&1; then
        sudo install -m 644 "$source_root/packaging/osrf-archive-keyring.gpg" /usr/share/keyrings/asurt-osrf-archive-keyring.gpg
        printf '%s\n' 'deb [arch=amd64 signed-by=/usr/share/keyrings/asurt-osrf-archive-keyring.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable jammy main' |
            sudo tee /etc/apt/sources.list.d/asurt-gazebo.list >/dev/null
    fi
    sudo apt-get update
    sudo apt-get --no-remove install -y "${packages[@]}"
    for package in "${packages[@]}"; do
        [[ $(dpkg-query -W -f='${db:Status-Status}' "$package") == installed ]] ||
            die "Package setup did not finish: $package"
    done
}
phase "Checking system dependencies…"
if [[ $skip_dependencies == false ]]; then install_jammy_packages; fi
for utility in cmake flock python3 x86_64-linux-gnu-g++; do
    command -v "$utility" >/dev/null || die "Missing Ubuntu 22.04 build dependency: $utility"
done
[[ -r /opt/ros/humble/setup.bash ]] || die 'ROS 2 Humble setup is missing in the Ubuntu 22.04 runtime.'

mkdir -p "$prefix/releases" "$prefix/bin"
exec 9>>"$prefix/.install.lock"
phase "Waiting for exclusive access to the installation…"
flock -w 120 9 || die "Another Gazebo installation is still running."
mkdir -p "$prefix/workspace"

phase "Staging the car, tracks, and bundled modules…"
generation=$(mktemp -d "$prefix/releases/$release_tag.XXXXXXXX")
trap 'rm -rf -- "$scratch"; if [[ -n "$generation" ]]; then rm -rf -- "$generation"; fi' EXIT
copy_source "$generation/Gazebo"
printf '%s\n' "$release_tag" >"$generation/release-tag"
mkdir "$generation/car"
(
    cd -- "$generation/Gazebo"
    sha256sum --check --status packaging/fsai-white-livery.sha256
    tar --no-same-owner -xzf packaging/fsai-white-livery.tar.gz -C "$generation/car"
    sha256sum --check --status packaging/gazebo-ros-modules.sha256
    tar --no-same-owner -xzf packaging/gazebo-ros-modules.tar.gz -C "$generation"
)
rm -- "$generation/Gazebo/packaging/"{fsai-white-livery,gazebo-ros-modules}.tar.gz
install -m 755 "$source_root/packaging/asurt-gazebo-runtime" "$generation/asurt-gazebo-runtime"
install -m 644 "$source_root/packaging/check-dependencies.py" "$generation/check-dependencies.py"
{
    printf 'gazebo_extra_env=%q\n' "$extra_env"
} >"$generation/runtime.conf"

(
    set +u
    source /opt/ros/humble/setup.bash
    if [[ -n $extra_env ]]; then source "$extra_env"; fi
    cmake_args=()
    if [[ -n ${ASURT_GAZEBO_CMAKE_PREFIX:-} ]]; then
        cmake_args+=("-DCMAKE_PREFIX_PATH=$ASURT_GAZEBO_CMAKE_PREFIX")
        qt_controls="${ASURT_GAZEBO_CMAKE_PREFIX%%;*}/lib/x86_64-linux-gnu/cmake/Qt5QuickControls2"
        if [[ -d $qt_controls ]]; then cmake_args+=("-DQt5QuickControls2_DIR=$qt_controls"); fi
        protobuf=/usr/lib/x86_64-linux-gnu/libprotobuf.so.23
        if [[ -f $protobuf ]]; then
            cmake_args+=("-DProtobuf_LIBRARY=$protobuf" "-DProtobuf_LIBRARY_RELEASE=$protobuf" "-DProtobuf_LIBRARY_DEBUG=$protobuf")
        fi
    fi
    phase "Building Gazebo plugins…"
    cmake -S "$generation/Gazebo/fsai_gazebo" -B "$scratch/build" -DCMAKE_BUILD_TYPE=Release \
        "-DCMAKE_INSTALL_PREFIX=$generation" "${cmake_args[@]}"
    cmake --build "$scratch/build" --parallel "$jobs"
    cmake --install "$scratch/build"
)
phase "Validating the new installation…"
"$generation/asurt-gazebo-runtime" --check

phase "Closing Gazebo windows and switching versions…"
python3 "$generation/Gazebo/fsai_sim_tools/asurt_gazebo/installation.py" "$prefix" "$generation"
generation=
if [[ $inside == false ]]; then
    install_launcher native
    if [[ $shortcuts == true ]]; then desktop_install; fi
    python3 "$source_root/packaging/prune-installations.py" "$prefix"
fi
printf 'ASURT Gazebo ready at %s.\n' "$prefix"
