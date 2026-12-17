#!/bin/bash
# Inside a disposable bubblewrap. One private master, no driver or Action goals.
set -eo pipefail
test "$HOME" = /tmp
test "$ROS_MASTER_URI" = http://127.0.0.1:12130
test "$(ip -o link |wc -l)" -eq 1
test ! -e /dev/input && test ! -e /dev/c30d && test ! -e /dev/ttyACM0 || exit 79
test ! -e /run/user/1000 || exit 78
here=$(dirname "$0")
prefix=$1
start=$2
shift 2
source "$prefix/setup.bash"
export PYTHONPATH="$prefix/lib/slicer_navigation:$prefix/lib/slicer_perception:$PYTHONPATH"
test "$(realpath "$(rospack find slicer_navigation)")" = "$prefix/share/slicer_navigation"
out=/run/case/b-maps
mkdir -p "$out"
log=$(mktemp -d /run/case/b-test.XXXX)
echo "$log"
roscore -p 12130 > "$log/ros.log" 2>&1 &
pid=$!
trap 'kill -INT "$pid" || true;wait "$pid" || true' EXIT
timeout 20 bash -c 'until rosparam list >/dev/null 2>&1; do sleep .3;done'
timeout 360 python3 -u "$here/fixed_b.py" "$start" "$prefix" "$out" /run/case/STOP "$@" >"$log/result.log" 2>&1 || {
  tail -16 "$log/result.log"
  exit 1
}
grep '^input_' "$log/result.log" || true
