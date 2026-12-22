#!/bin/bash
# Run an existing bench on a private loopback with no access to the chassis.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd -P)
ws=${SLICER_WS:-/home/ugv/workspace}
bench=$ws/slicer-navigation-next/build/worktrees/autonomy-20261214/audit/stable/bench
lab=$ws/data/slicer-lab-20261222
out=$lab/sim
mkdir -p "$out/bench"
variant=$1; shift
case "$variant" in base|refresh|patience|matched|rebuilt|pivot|arc|aim|signed|owned) ;; *) exit 2;; esac
release="$lab/b-$variant/release"
(cd "$release/.."; sha256sum -c --quiet SHA256SUMS)
python3 "$root/research/lab/scenes.py" "$bench" "$out/bench"
for scene in "$@"; do
  [[ "$scene" =~ ^[a-z0-9_]+$ ]] || exit 2
  [[ "${REPEAT:-}" =~ ^(-[0-9]+)?$ ]] || exit 2
  name=$variant-${scene}${REPEAT:-}
  [[ ! -e "$out/bench/$name" ]] || { echo "Preserved $name"; continue; }
  echo "Starting $name"
  bwrap --ro-bind / / --dev /dev --proc /proc --unshare-net --unshare-pid --unshare-ipc \
    --die-with-parent --tmpfs /run --tmpfs /tmp --bind "$out" /tmp/job \
    --chdir /tmp -- /usr/bin/env -i HOME=/tmp PATH=/usr/bin:/bin LANG=C.UTF-8 \
    ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:12130 ROS_HOME=/tmp/ros \
    OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1 \
    BASE="$release" ST=/tmp/job CR="$root" A=/tmp/job COAST=1 \
    /bin/bash "$bench/check_ros.sh" base "$name" /tmp/job/bench/world.py "$scene"
done
