#!/usr/bin/env bash
set -eo pipefail
prefix="$ASURT_ROOT/libexec/asurt-mpc"
export AMENT_PREFIX_PATH="$prefix:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$prefix/lib:${LD_LIBRARY_PATH:-}"
# Validate and snapshot once at launch. Never mutate the running process.
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
snapshot=$(/usr/bin/python3 "$here/mpc_tuning.py")
mapfile -t fields <<< "$snapshot"
[[ ${#fields[@]} == 2 ]]
exec "$prefix/lib/mpc_controller/mpc_controller_node" --ros-args -p "costs_path:=${fields[0]}" -p "asurt_tuning_revision:=${fields[1]}" -p use_sim_time:=true -- "$@"
