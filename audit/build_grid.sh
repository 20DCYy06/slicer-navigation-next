#!/bin/bash
set -eu
here=$(cd "$(dirname "$0")" && pwd)
src=research/mature_navigation/indoor
dest=${1:?output directory}
ref=${2:-}
mkdir -p "$dest"
for file in observed_map.cpp lidar_slice.hpp planning_belief.hpp candidate_near_filter.hpp; do
    if test -z "$ref"; then
        cp "$here/../$src/$file" "$dest/"
    else
        git -C "$here" show "$ref:$src/$file" >"$dest/$file"
    fi
done
sed -e '/^class ObservedMap {/,$d' -e '/^class ObservationGrid {/a\    friend class Checkpoint;' "$dest/observed_map.cpp" >"$dest/observed_map_core.cpp"
export PKG_CONFIG_PATH="/opt/ros/noetic/lib/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
g++ -std=c++17 -O2 -I"$dest" "$here/replay_grid.cpp" -o "$dest/replay" \
    $(pkg-config --cflags --libs roscpp tf2_ros tf2_geometry_msgs message_filters octomap pcl_filters-1.10 eigen3)
sha256sum "$dest"/{observed_map.cpp,*.hpp,replay} >"$dest/manifest"
