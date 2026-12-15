#!/usr/bin/env bash
set -eo pipefail

asurt_append_bundled_torch() {
    # Local module only: private site, verified Torch fallback, then ROS/distro.
    # In particular, the fallback's typing_extensions and sympy must win over
    # old apt versions explicitly present in the launcher's PYTHONPATH.
    local site=${ASURT_BUNDLED_TORCH_SITE:-} private=${ASURT_MODULE_PRIVATE_SITE:-}
    local entry candidate result= suppress=0
    local -a paths
    # Compatibility with already-created private runtime setup scripts.
    if [[ -z "$private" && -n ${VIRTUAL_ENV:-} ]]; then
        for candidate in "$VIRTUAL_ENV"/lib/python*/site-packages; do
            if [[ -d "$candidate" ]]; then private=$candidate; break; fi
        done
    fi
    if [[ -z "$private" && -n ${setup:-} && -d "${setup%/*}/python" ]]; then
        private=${setup%/*}/python
    fi
    case ${ASURT_MODULE_DEVICE:-default} in
        cpu) site=${ASURT_BUNDLED_TORCH_CPU_SITE-$site} ;;
        gpu) site=${ASURT_BUNDLED_TORCH_GPU_SITE-$site} ;;
    esac
    if [[ -n "$private" && -d "$private" ]]; then
        result=$private
        if [[ -e "$private/torch" || -e "$private/torch.py" ]] || compgen -G "$private/torch-*.dist-info" >/dev/null; then
            suppress=1
        fi
    fi
    if [[ "$suppress" == 0 && -n "$site" && -d "$site" && "$site" != "$private" ]]; then
        result="${result:+$result:}$site"
    fi
    IFS=: read -r -a paths <<< "${PYTHONPATH:-}"
    for entry in "${paths[@]}"; do
        if [[ -z "$entry" || "$entry" == "$private" || "$entry" == "$site" ||
              "$entry" == "${ASURT_BUNDLED_TORCH_SITE:-}" || "$entry" == "${ASURT_BUNDLED_TORCH_CPU_SITE:-}" ||
              "$entry" == "${ASURT_BUNDLED_TORCH_GPU_SITE:-}" ]]; then continue; fi
        result="${result:+$result:}$entry"
    done
    export PYTHONPATH="$result"
}
export -f asurt_append_bundled_torch
asurt_exec_local() {
    local executable=$1 header
    shift
    # ROS console scripts commonly have a fixed /usr/bin/python3 shebang;
    # activate the selected virtualenv even for those entrypoints. Non-Python
    # executables and custom shebang options retain their original interpreter.
    if [[ -n ${ASURT_MODULE_VENV_PYTHON:-} && $(head -c 2 "$executable") == '#!' ]]; then
        IFS= read -r header < "$executable" || true
        if [[ "$header" =~ ^\#![[:space:]]*(/[^[:space:]]*/python3?(\.[0-9]+)?|/usr/bin/env[[:space:]]+python3?(\.[0-9]+)?)[[:space:]]*$ ]]; then
            exec "$ASURT_MODULE_VENV_PYTHON" "$executable" "$@"
        fi
    fi
    exec "$executable" "$@"
}
export -f asurt_exec_local
# The build/dependency checker sources this exact helper rather than maintaining
# a second, subtly different runtime search order.
if [[ "${BASH_SOURCE[0]}" != "$0" ]]; then return; fi
setup=$1
executable=$2
launcher=$3
shift 3
if [[ "$launcher" == @ros-launch ]]; then
    if [[ ! -f "$executable" ]]; then
        echo "Local module launch file is missing: $executable" >&2
        exit 126
    fi
    if [[ -n "$setup" ]]; then source "$setup"; fi
    asurt_append_bundled_torch
    asurt_exec_local "$(command -v ros2)" launch "$executable" "$@"
fi
if [[ ! -x "$executable" ]]; then
    echo "Local module executable is missing or not executable: $executable" >&2
    exit 126
fi

asurt_module_exec() {
    if [[ "$1" == ros2 && "$2" == run ]]; then
        shift 4
    else
        shift
    fi
    set +u
    if [[ -n "$ASURT_MODULE_SETUP" ]]; then
        source "$ASURT_MODULE_SETUP"
    fi
    asurt_append_bundled_torch
    asurt_exec_local "$ASURT_MODULE_EXECUTABLE" "$@"
}
export -f asurt_module_exec

if [[ -z "$launcher" ]]; then
    if [[ -n "$setup" ]]; then source "$setup"; fi
    asurt_append_bundled_torch
    asurt_exec_local "$executable" "$@"
fi

export ASURT_MODULE_SETUP="$setup" ASURT_MODULE_EXECUTABLE="$executable"
export ASURT_MODULE_RUNNER=asurt_module_exec
exec bash "$launcher" "$@"
