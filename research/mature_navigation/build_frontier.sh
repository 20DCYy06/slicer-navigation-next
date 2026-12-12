#!/usr/bin/env bash
set -e
cd "$(dirname "$0")"
src=${1:?Pass a checkout of hrnr/m-explore at 712bdd41027b645c9c876a4c0071478f090825ea}
test "$(git -C "$src" rev-parse HEAD)" = 712bdd41027b645c9c876a4c0071478f090825ea
source /opt/ros/noetic/setup.bash
mkdir -p build
g++ -O3 -std=c++17 -fPIC -shared frontier_adapter.cpp "$src/explore/src/frontier_search.cpp" \
  -I"$src/explore/include" $(pkg-config --cflags --libs costmap_2d roscpp navfn) \
  -Wl,-rpath,/opt/ros/noetic/lib -o build/libfrontiers.so
