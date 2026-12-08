#!/usr/bin/env bash
# Run inside Ubuntu 22.04 ROS Humble. Build portable x86_64 solver libraries.
set -eo pipefail
here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
out=$(realpath -m "$1")
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
git clone --quiet "${MPC_SOURCE_REPO:-https://github.com/youssefradwan/MPCC-Fine-tuned.git}" "$tmp/source"
git -C "$tmp/source" checkout --quiet --detach 90747f53b467f17886aeb0dbc4749a6b9d830b65
python3 "$here/patch_team_mpc.py" "$tmp/source"
pkg="$tmp/source/src/mpc_controller"
solver="$tmp/solver"
jobs=${MPC_BUILD_JOBS:-2}
cmake -S "$pkg/src/blasfeo" -B "$tmp/blasfeo" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$solver" -DBUILD_SHARED_LIBS=ON -DTARGET=GENERIC -DBLASFEO_TESTING=OFF -DBLASFEO_EXAMPLES=OFF
cmake --build "$tmp/blasfeo" --target blasfeo -j "$jobs"
cmake --install "$tmp/blasfeo"
cmake -S "$pkg/src/hpipm" -B "$tmp/hpipm" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$solver" -DBUILD_SHARED_LIBS=ON -DCMAKE_PREFIX_PATH="$solver" -DBLASFEO_PATH="$solver" -DTARGET=GENERIC -DHPIPM_TESTING=OFF -DHPIPM_EXAMPLES=OFF
cmake --build "$tmp/hpipm" -j "$jobs"
cmake --install "$tmp/hpipm"
test -f "$solver/lib/libhpipm.so"
test -f "$solver/lib/libblasfeo.so"
source /opt/ros/humble/setup.bash
export MPC_SOLVER_INSTALL="$solver"
export CMAKE_BUILD_PARALLEL_LEVEL="$jobs"
cmake -S "$pkg" -B "$tmp/mpc" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$out" -DBUILD_TESTING=OFF
cmake --build "$tmp/mpc" --target mpc_controller_node mpc_visualizer bicycle_simulator -j "$jobs"
cmake --install "$tmp/mpc"
test -x "$out/lib/mpc_controller/mpc_controller_node"
# Resolve shared dependencies at the final prefix, not the temporary build directory.
export LD_LIBRARY_PATH="$out/lib:${LD_LIBRARY_PATH:-}"
ldd "$out/lib/mpc_controller/mpc_controller_node" | tee "$tmp/ldd"
! grep -q 'not found' "$tmp/ldd"
grep -F "$out/lib/libhpipm.so" "$tmp/ldd"
grep -F "$out/lib/libblasfeo.so" "$tmp/ldd"
mkdir -p "$out/share/mpc_controller/asurt-provenance"
git -C "$tmp/source" rev-parse HEAD > "$out/share/mpc_controller/asurt-provenance/upstream-revision.txt"
cp "$here/patch_team_mpc.py" "$out/share/mpc_controller/asurt-provenance/"
cp "$pkg/src/blasfeo/LICENSE.txt" "$out/share/mpc_controller/asurt-provenance/BLASFEO-LICENSE.txt"
cp "$pkg/src/hpipm/LICENSE.txt" "$out/share/mpc_controller/asurt-provenance/HPIPM-LICENSE.txt"
cp "$pkg/src/hpipm-cpp-main/LICENSE" "$out/share/mpc_controller/asurt-provenance/HPIPM-CPP-LICENSE.txt"
cp /usr/share/common-licenses/Apache-2.0 "$out/share/mpc_controller/asurt-provenance/APACHE-2.0.txt"
