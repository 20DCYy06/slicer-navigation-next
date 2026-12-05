#!/usr/bin/env bash
# Build the opt-in probe against the installed Noetic ABI without changing the release.
set -eo pipefail
archive=${1:?usage: build_native_planner.sh navigation-1.17.3.tar.gz OUTPUT_DIRECTORY}
output=${2:?usage: build_native_planner.sh navigation-1.17.3.tar.gz OUTPUT_DIRECTORY}
expected=6500e427f868ea63801203715f41cbec4ed1bd1f9a29ae130a74b3776a7684f6
version=$(dpkg-query -W -f='${Version}' ros-noetic-global-planner)
if [[ "$version" != 1.17.3-* ]]; then
    printf 'Requires installed ros-noetic-global-planner 1.17.3, found %s\n' "$version" >&2
    exit 1
fi
printf '%s  %s\n' "$expected" "$archive" | sha256sum -c -
here=$(cd "$(dirname "$0")" && pwd)
scratch=$(mktemp -d /tmp/slicer-native-plan-build.XXXXXX)
trap 'rm -rf -- "$scratch"' EXIT
tar -C "$scratch" -xzf "$archive" navigation-1.17.3/global_planner
native="$scratch/navigation-1.17.3/global_planner"
/usr/bin/python3 "$here/patch_native_planner.py" "$native/src/planner_core.cpp"
source /opt/ros/noetic/setup.bash
mkdir -p -- "$output"
g++ -O2 -std=c++14 -fPIC -shared -pthread -Wl,-z,defs -Wl,-soname,libglobal_planner.so \
    -Wno-deprecated-declarations -I"$here" -I"$native/include" \
    "$native"/src/{quadratic_calculator,dijkstra,astar,grid_path,gradient_path,orientation_filter,planner_core}.cpp \
    -o "$scratch/libglobal_planner.so" $(pkg-config --cflags --libs costmap_2d pluginlib roscpp)
install -m 0755 "$scratch/libglobal_planner.so" "$output/libglobal_planner.so"
