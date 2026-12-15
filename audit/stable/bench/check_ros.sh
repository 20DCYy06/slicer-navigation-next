#!/bin/bash
# Use only in a throw-away network/PID namespace without hardware.
set -eo pipefail
test "$ROS_MASTER_URI" = http://127.0.0.1:12130 && test ! -c /dev/c30d && test ! -e /dev/input && test "$(ls /sys/class/net |wc -l)" -ge 1 || exit 86
test "$(ip -o link |wc -l)" -eq 1
[ ! -e "$A/STOP" ] || exit 9
case "$1" in base) install="$BASE/install";; candidate) install="$CR/install";; *) exit 2;; esac
name=$2
shift 2
out="$ST/bench/$name"
mkdir -p "$out" "$ROS_HOME"
cp "$install/.slicer-candidate-revision" "$out/revision"
source "$install/setup.bash"
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONPATH="$CR/tests:$PYTHONPATH" ST_RESULT="$out"
cd "$CR"
rospack find slicer_navigation
test "$(realpath "$(rospack find slicer_navigation)")" = "$install/share/slicer_navigation"
mock=true
if [ "${COAST:-0}" = 1 ];then mock=false;fi
geo=""
if [[ "$1" == tests/check_geographic_ros.py ]];then
  geo=/tmp/test-geographic.yaml
  printf "antenna_baseline_m: 0.40\n" > "$geo"
fi
roslaunch -p 12130 slicer_bringup ugv.launch geographic_config:="$geo" driver_mock:="$mock" hardware_enabled:=false gamepad_enabled:=false start_lio:=false start_perception:=false hardware_config:="$install/share/slicer_base/config/c30d_v110.yaml" motion_config:="$install/share/slicer_bringup/config/motion_c30d_v110_field.yaml" > "$out/launch.log" 2>&1 &
pid=$!
finish() {
  if [ -n "${filter:-}" ]; then kill -INT "$filter" 2>/dev/null || true;fi
  if [ -n "${lag:-}" ]; then kill -INT "$lag" 2>/dev/null || true;fi
  kill -INT "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
}
trap finish EXIT
if [ "$mock" = false ];then
  timeout 22 bash -c 'until rosparam get /ugv/motion/max_linear_mps >/dev/null 2>&1;do sleep .4; done'
  PYTHONPATH="$install/lib/slicer_base:$PYTHONPATH" python3 "$ST/bench/lag_driver.py" "$install/share/slicer_base/config/c30d_v110.yaml" > "$out/driver.log" 2>&1 &
  lag=$!
fi
timeout 32 bash -c 'until rosparam get /slicer_base_driver/mock 2>/dev/null |grep -qi true && rosparam get /slicer_lio_projector/base_to_laser >/dev/null 2>&1 && rosparam get /ugv/internal/move_base/TebLocalPlannerROS/max_vel_x > /dev/null 2>&1; do sleep .5;done' || { tail -24 "$out/launch.log";exit 33; }
rosparam get /ugv/motion > "$out/motion.yaml"
rosparam get /ugv/internal/move_base > "$out/move_base.yaml"
if [ -e "$A/STOP" ];then exit 9;fi
if [[ $1 == */world.py ]]; then
  "$install/lib/slicer_perception/self_scan_filter.py" "_config_file:=$install/share/slicer_perception/config/self_filter.yaml" > "$out/filter.log" 2>&1 &
  filter=$!
fi
python3 -B -u "$@" 2>&1|tee "$out/report.log"
touch "$out/finished"
