#!/bin/bash
# Run the study worker in an extracted upstream ARM64 image, with only loopback,
# a synthetic /dev, and a single writable run directory.
set -eu
here=$(cd "$(dirname "$0")" && pwd)
: "${NAV2_ROOTFS:?Set NAV2_ROOTFS to the extracted Jazzy image root}"
work=$1
shift
exec env -i PATH=/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin bwrap --unshare-all --die-with-parent --new-session --ro-bind "$NAV2_ROOTFS" / \
  --dev /dev --proc /proc --tmpfs /tmp --tmpfs /dev/shm --ro-bind "$here" /study \
  --bind "$work" /run-data --setenv HOME /tmp --setenv ROS_HOME /tmp/ros \
  --setenv LANG C.UTF-8 --setenv ROS_DOMAIN_ID 153 --setenv ROS_LOCALHOST_ONLY 1 \
  --chdir /run-data /bin/bash -c 'source /opt/ros/jazzy/setup.bash && source /root/nav2_ws/install/setup.bash && exec "$@"' nav2 "$@"
