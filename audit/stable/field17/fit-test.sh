set -eo pipefail
test "$HOME" = /tmp
test "$(ip -o link |wc -l)" -eq 1
test "$ROS_MASTER_URI" = http://127.0.0.1:12130
test ! -e /dev/input && test ! -e /dev/c30d && test ! -e /dev/ttyACM0 || exit 79
test ! -e /run/user/1000 && test ! -e "$3/STOP" || exit 78
source "$1/install/setup.bash"
export PYTHONPATH="$2/tests:$PYTHONPATH" ROS_CACHE_TIMEOUT=120
test "$(realpath "$(rospack find slicer_navigation)")" = "$1/install/share/slicer_navigation"
out=$(mktemp -d /run/case/synthetic.XXXX)
echo "$out"
roslaunch -p 12130 "$(dirname "$0")/first.launch" > "$out/native.log" 2>&1 &
pid=$!
trap 'kill -INT "$pid" || :;wait "$pid" || :' EXIT
timeout 20 bash -c 'until rosparam get /slicer_base_driver/mock 2>/dev/null|grep -qi true && rosparam get /slicer_lio_projector/base_to_laser >/dev/null 2>&1;do sleep .5;done' || { tail -14 "$out/native.log";exit 88; }
timeout 95 python3 -B -u "$2/tests/check_first_wgs84_ros.py" "${@:4}" 2>&1 |tee "$out/result.log"
touch "$out/passed"
