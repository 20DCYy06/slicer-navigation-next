#!/usr/bin/env bash
set -euo pipefail

usage() {
    printf 'Usage: %s --output DIR [--costmap-probe SO] [--native-library-dir DIR] -- MOVE_BASE [ARGS...]\n' "$0" >&2
    exit 2
}

output= costmap_probe= native_library_dir=
while (( $# )); do
    case "$1" in
        --output|--costmap-probe|--native-library-dir)
            (( $# > 1 )) || usage
            case "$1" in
                --output) output=$2 ;;
                --costmap-probe) costmap_probe=$2 ;;
                --native-library-dir) native_library_dir=$2 ;;
            esac
            shift 2
            ;;
        --) shift; break ;;
        *) usage ;;
    esac
done
[[ -n "$output" && ( -n "$costmap_probe" || -n "$native_library_dir" ) && $# != 0 ]] || usage
mkdir -p -- "$output"
export SLICER_NATIVE_PLAN_TRACE_DIR=$(realpath -e -- "$output")
if [[ -n "$costmap_probe" ]]; then
    [[ -r "$costmap_probe" ]] || { printf 'Missing probe: %s\n' "$costmap_probe" >&2; exit 2; }
    probe_path=$(realpath -e -- "$costmap_probe")
    export LD_PRELOAD="$probe_path${LD_PRELOAD:+:$LD_PRELOAD}"
fi
if [[ -n "$native_library_dir" ]]; then
    [[ -r "$native_library_dir/libglobal_planner.so" ]] || {
        printf 'Missing libglobal_planner.so in %s\n' "$native_library_dir" >&2; exit 2;
    }
    planner_path=$(realpath -e -- "$native_library_dir")
    export LD_LIBRARY_PATH="$planner_path${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
exec "$@"
