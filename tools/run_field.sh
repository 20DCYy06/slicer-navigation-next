#!/usr/bin/env bash
set -eo pipefail

release=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)
control="$release/service/ctl"
if [[ ${1:-} == service ]]; then
    shift
    exec "$control" "$@"
fi
start_navigation() {
    "$control" start localization
    if [[ ${SLICER_OUTDOOR:-true} == true ]]; then
        "$control" start rtk
    fi
    "$control" start navigation
}

managed=false
settings="$HOME/.config/slicer/services/field.env"
if [[ -f "$settings" ]]; then
    source "$settings"
fi
if [[ -x "$control" ]] && "$control" installed; then
    managed=true
    if [[ ${1:-} != ui ]]; then
        if (( $# )); then
            printf '%s\n' 'Managed services use ~/.config/slicer/services/field.env for launch settings.' >&2
            exit 2
        fi
        start_navigation
        exit
    fi
    unset ROS_HOSTNAME ROS_IP
    export ROS_MASTER_URI=http://localhost:11311
    if [[ -n ${SLICER_ROS_IP:-} ]]; then
        export ROS_IP="$SLICER_ROS_IP"
    fi
    grasp=${SLICER_GRASP_INSTALL:-$HOME/workspace/slicer-visual-grasp/install}
    if [[ -f "$grasp/setup.bash" ]]; then
        export SLICER_GRASP_INSTALL="$grasp"
    fi
fi
if [[ ${1:-} == ui && -n ${SLICER_GRASP_INSTALL:-} ]]; then
    # Load the vision package without its build-time navigation underlay.
    source "${SLICER_GRASP_INSTALL%/}/setup.bash" --local
    source "$release/install/setup.bash" --extend
else
    source "$release/install/setup.bash"
fi
export SLICER_RELEASE_MANIFEST="$release/release.json"
export SLICER_RUN_DIR="${SLICER_RUN_DIR:-$HOME/.local/share/slicer/field-data}"

if [[ ${1:-} == ui ]]; then
    shift
    # Use the robot's desktop even when SSH supplies a forwarded DISPLAY.
    export DISPLAY="${SLICER_UI_DISPLAY:-:0}" QT_QPA_PLATFORM=xcb
    if [[ -z ${SLICER_UI_DISPLAY:-} && ! -S /tmp/.X11-unix/X0 ]]; then
        printf 'The robot X11 desktop (%s) is unavailable. Log in to the desktop first.\n' "$DISPLAY" >&2
        exit 1
    fi
    authority=${SLICER_UI_XAUTHORITY:-}
    if [[ -z "$authority" ]]; then
        authority="${XDG_RUNTIME_DIR:-/run/user/$EUID}/gdm/Xauthority"
        if [[ ! -r "$authority" ]]; then
            authority="$HOME/.Xauthority"
        fi
    fi
    if [[ ! -r "$authority" ]]; then
        printf 'Cannot read X11 authority file %s for display %s.\n' "$authority" "$DISPLAY" >&2
        exit 1
    fi
    export XAUTHORITY="$authority"
    if command -v xdpyinfo >/dev/null && ! xdpyinfo >/dev/null 2>&1; then
        printf 'Cannot open X11 display %s with %s. Check the desktop login and X11 authorization.\n' "$DISPLAY" "$XAUTHORITY" >&2
        exit 1
    fi
    if $managed; then
        "$control" verify-ui
        "$control" start master
        "$control" wait-ui
        "$control" start base
        start_navigation
    fi
    export SLICER_AIR_GROUND_RUN="$release/install/lib/slicer_client/air_ground_bridge.py"
    export SLICER_RECORD_RUN="$release/install/lib/slicer_bringup/record_run.py"
    if [[ -x "$control" ]]; then
        export SLICER_SERVICE_RUN="$release/run"
    fi
    exec rosrun slicer_operator_ui operator_ui.py "$@"
fi
outdoor=${SLICER_OUTDOOR:-true}
for option in "$@"; do
    case "$option" in outdoor:=true|outdoor:=false) outdoor=${option#*=} ;; esac
done
exec roslaunch slicer_bringup ugv_field.launch outdoor:="$outdoor" \
    gamepad_device:="${SLICER_GAMEPAD_DEVICE:-}" \
    gnss_config:="${SLICER_GNSS_CONFIG:-$HOME/.config/slicer/gnss.yaml}" \
    gnss_serial_device:="${SLICER_GNSS_SERIAL_DEVICE:-/dev/serial/by-id/usb-1a86_USB_Single_Serial_5185028488-if00}" \
    ntrip:="${SLICER_NTRIP:-$outdoor}" \
    ntrip_credentials_file:="${SLICER_NTRIP_CREDENTIALS_FILE:-$HOME/.config/slicer/ntrip_credentials.json}" \
    um982_gst:="${SLICER_UM982_GST:-true}" "$@"
