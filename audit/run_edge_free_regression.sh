#!/usr/bin/env bash
set -euo pipefail

here=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
repo=$(dirname -- "$here")
src=research/mature_navigation/indoor
build=$(mktemp -d "$here/.edge-free.XXXXXXXX")
cleanup() {
    local file
    for file in "$build/observed_map_core.cpp" "$build/edge_free_regression"; do
        if [[ -f "$file" ]]; then rm -- "$file"; fi
    done
    rmdir -- "$build"
}
trap cleanup EXIT
export TMPDIR="$build"
export PKG_CONFIG_PATH="/opt/ros/noetic/lib/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
export LD_LIBRARY_PATH="/opt/ros/noetic/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

case "${1:-}" in
    --baseline)
        git -C "$repo" show "39fe8d38836671b384c07e6f00abfcc50a409f03:$src/observed_map.cpp" \
            | sed '/^class ObservedMap {/,$d' > "$build/observed_map_core.cpp"
        ;;
    '') sed '/^class ObservedMap {/,$d' "$repo/$src/observed_map.cpp" > "$build/observed_map_core.cpp" ;;
    *) echo "Usage: bash $0 [--baseline]" >&2; exit 2 ;;
esac

packages=(roscpp tf2_ros tf2_geometry_msgs message_filters octomap pcl_filters-1.10 eigen3)
flags=$(pkg-config --cflags --libs "${packages[@]}")
read -r -a flags <<< "$flags"
g++ -std=c++17 -O2 -I"$build" -I"$repo/$src" "$here/edge_free_regression.cpp" \
    -o "$build/edge_free_regression" "${flags[@]}"
"$build/edge_free_regression"
