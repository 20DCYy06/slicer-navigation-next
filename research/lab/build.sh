#!/bin/bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/noetic/setup.bash
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
g++ -std=c++14 -O1 -DNDEBUG -Wno-deprecated-declarations replay.cpp -o "${1:?output path for replay}" $(pkg-config --cflags --libs teb_local_planner costmap_2d base_local_planner) -lz
