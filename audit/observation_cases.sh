#!/bin/bash
set -eu
here=$(cd "$(dirname "$0")" && pwd)
dst=$1
review=$2
{
    echo '#include "observed_map_core.cpp"'
    printf '#include <cassert>\n#include <iostream>\n#include <fstream>\n'
    sed '1,/^\/\/ INSERT MAPPING CORE HERE/d; /^int main()/,$d; s/stamp.nanosec/stamp.nsec/g' "$review/audit/probe.cpp"
    cat "$here/observation_cases.cpp"
} > "$dst/probes.cpp"
g++ -std=c++17 -O1 -I"$dst" "$dst/probes.cpp" -o "$dst/probes" \
  $(pkg-config --cflags --libs roscpp tf2_ros tf2_geometry_msgs message_filters octomap pcl_filters-1.10 eigen3)
"$dst/probes" > "$dst/probes.csv"
awk -F, '{r[$1]=$0}END{for(i in r)print r[i]}' "$dst/probes.csv" | sort
