# Source this file in a separate terminal for CLI tools on the field-test master.
slicer_candidate=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd -P)
unset CMAKE_PREFIX_PATH PKG_CONFIG_PATH PYTHONPATH LD_LIBRARY_PATH LD_PRELOAD ROS_PACKAGE_PATH
unset ROS_HOSTNAME ROS_NAMESPACE SLICER_SERVICE_RUN SLICER_AIR_GROUND_RUN
source "$slicer_candidate/install/setup.bash"
export ROS_MASTER_URI="http://127.0.0.1:${SLICER_P2_PORT:-15241}" ROS_IP=127.0.0.1
export SLICER_RELEASE_MANIFEST="$slicer_candidate/release.json"
export SLICER_RECORD_RUN="$slicer_candidate/install/lib/slicer_bringup/record_run.py"
export SLICER_RUN_DIR="${SLICER_RUN_DIR:-$HOME/.local/share/slicer/p2-static}"
