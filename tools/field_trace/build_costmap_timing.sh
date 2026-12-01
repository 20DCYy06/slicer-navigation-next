#!/usr/bin/env bash
set -eo pipefail

if [[ $# != 1 ]]; then
    printf 'Usage: %s /path/to/libcostmap_timing.so\n' "$0" >&2
    exit 2
fi
root=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
source /opt/ros/noetic/setup.bash --local
for package in costmap_2d move_base; do
    if [[ $(pkg-config --modversion "$package") != 1.17.3 ]]; then
        printf 'Expected Noetic %s 1.17.3 for the timing probe.\n' "$package" >&2
        exit 2
    fi
done
output=$1
mkdir -p -- "$(dirname -- "$output")"
read -r -a includes <<< "$(pkg-config --cflags-only-I costmap_2d)"
system_includes=()
for include in "${includes[@]}"; do
    system_includes+=(-isystem "${include#-I}")
done
"${CXX:-g++}" -std=c++14 -O2 -Wall -Wextra -Werror -shared -fPIC "${system_includes[@]}" \
    "$root/costmap_timing.cpp" -o "$output" -ldl -pthread
