#!/usr/bin/env bash
# Optional simulator course map for testing against the normal SLAM topics.
set -eo pipefail
source "$(dirname -- "${BASH_SOURCE[0]}")/slam-env.sh"
set -u
settings_dir="$asurt_root/tools/RViz"
if [[ -d "$asurt_root/libexec/asurt-stock-tools/RViz" ]]; then
    settings_dir="$asurt_root/libexec/asurt-stock-tools/RViz"
fi
export PYTHONPATH="$settings_dir${PYTHONPATH:+:$PYTHONPATH}"
${ASURT_MODULE_RUNNER:-exec} "$slam_install/asurt_fake_slam/lib/asurt_fake_slam/${ASURT_FAKE_MAP_ENTRY:-fake_slam_node}" \
  --ros-args -p use_sim_time:=true "$@"
