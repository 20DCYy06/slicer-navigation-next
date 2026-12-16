#!/usr/bin/env bash
# Disposable PID, network and mount namespaces only. No other role is run.
set -eo pipefail
test "$HOME" = /tmp && test "$(ip -o link |wc -l)" -eq 1 && test ! -e /dev/input && test ! -e /dev/c30d || exit 85
test -f /tmp/lab/isolated || exit 86
export XDG_RUNTIME_DIR=/tmp/lab/runtime ROS_HOME=/tmp/lab/ros
mkdir -p "$XDG_RUNTIME_DIR/slicer-field" "$HOME/.config/slicer/services" "$ROS_HOME"
ln -s /tmp/lab "$HOME/.config/slicer/services/workspace"
cd "$HOME/.config/slicer/services/workspace"
probe() (
  expected=$1
  link="$HOME/.config/slicer/services/workspace/current"
  r=$(realpath "$link")
  test "$r" = "/tmp/lab/releases/$expected"
  test "$(cat "$r/install/.slicer-candidate-revision")" = "$expected"
  export ROS_MASTER_URI=http://localhost:11311
  unset ROS_HOSTNAME ROS_IP
  source "$r/install/setup.bash"
  "$link/service/run_unit" master >"$ROS_HOME/$expected.log" 2>&1 &
  own=$!
  finish() {
    kill -TERM "$own" 2>/dev/null || true
    wait "$own" || true
  }
  trap finish EXIT
  timeout 15 bash -c 'until rosnode list 2>/dev/null |grep -q ^/rosout; do sleep .2; done' ||
    { tail -n12 "$ROS_HOME/$expected.log"; exit 1; }
  test "$(cat "$XDG_RUNTIME_DIR/slicer-field/release")" = "$r"
  for pkg in slicer_base slicer_bringup slicer_interfaces slicer_localization slicer_navigation; do
    test "$(realpath "$(rospack find "$pkg")")" = "$r/install/share/$pkg"
  done
  for lib in "$r"/install/lib/libslicer_*.so; do
    ldd "$lib" > /tmp/lab/ldd.out
    if grep -q 'not found' /tmp/lab/ldd.out; then cat /tmp/lab/ldd.out;exit 1;fi
  done
  roslaunch --nodes slicer_navigation navigation.launch >/tmp/lab/nodes
  grep -q '/ugv/internal/slicer_navigate' /tmp/lab/nodes
  python3 -B "$ST/bench/interfaces.py" "$r/install" >"/tmp/lab/$expected.md5"
  if [[ ! -e /tmp/lab/reference.md5 ]]; then cp "/tmp/lab/$expected.md5" /tmp/lab/reference.md5; fi
  cmp "/tmp/lab/$expected.md5" /tmp/lab/reference.md5
  python3 -B - "$r" <<'PY'
import hashlib,json,sys,yaml
from pathlib import Path
r=Path(sys.argv[1])
a=json.loads((r/'release.json').read_text())
assert a['source_revision']==r.name
for p,digest in a['installed_config_sha256'].items():
    assert hashlib.sha256((r/'install'/p).read_bytes()).hexdigest()==digest
motion=yaml.safe_load((r/'install/share/slicer_bringup/config/motion_c30d_v110_field.yaml').read_text())
print(r.name, 'pin and configs',len(a['installed_config_sha256']),'interfaces',len(json.loads((r.parents[1]/(r.name+'.md5')).read_text())),'cruise',motion.get('navigation_cruise_mps', motion['max_linear_mps']))
PY
)
original=$(basename "$BASE")
candidate=$(cat "$CR/install/.slicer-candidate-revision")
for rev in "$original" "$candidate" "$original"; do
  test ! -e "$A/STOP" || exit 9
  ln -s "/tmp/lab/releases/$rev" /tmp/lab/next
  mv -fT /tmp/lab/next /tmp/lab/current
  probe "$rev"
done
