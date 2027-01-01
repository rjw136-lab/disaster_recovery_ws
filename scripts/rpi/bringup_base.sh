#!/usr/bin/env bash
# Only a Burger explicitly fitted with this overlay has the opposite forward axis.
set -eu
front="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)/.tb3-front"
args=()
if [[ -e "$front" || -L "$front" ]]; then
    bin="$front/lib/turtlebot3_node/turtlebot3_ros"
    params="$front/burger.yaml"
    if [[ "${TURTLEBOT3_MODEL:-}" != burger || ! -x "$bin" ||
          ! -f "$front/share/ament_index/resource_index/packages/turtlebot3_node" ]] ||
       ! grep -aqF 'wheels.reverse_front' "$bin" ||
       ! grep -Eq '^[[:space:]]+reverse_front:[[:space:]]+true[[:space:]]*$' "$params"; then
        echo "Camera-front drive installation incomplete. Refusing to start the base." >&2
        exit 1
    fi
    export AMENT_PREFIX_PATH="$front${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
    args+=("tb3_param_dir:=$params")
fi
lds="$(dirname "$front")/.tb3-lds01"
if [[ "${LDS_MODEL:-}" == LDS-01 && ( -e "$lds" || -L "$lds" ) ]]; then
    if [[ ! -x "$lds/lib/hls_lfcd_lds_driver/hlds_laser_publisher" ||
          ! -f "$lds/share/ament_index/resource_index/packages/hls_lfcd_lds_driver" ]] ||
       ! read -r TB3_LDS01_DEVICE < "$lds/device" ||
       [[ ! "$TB3_LDS01_DEVICE" =~ ^/dev/serial/by-id/usb-Silicon_Labs_CP2102_[a-zA-Z0-9_.-]+$ ]]; then
        echo "Invalid LDS-01 installation or port. Refusing to start the base." >&2
        exit 1
    fi
    export TB3_LDS01_DEVICE
    export AMENT_PREFIX_PATH="$lds${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
fi
if [[ "${1:-}" == --check ]]; then exit 0; fi
exec ros2 launch turtlebot3_bringup robot.launch.py "${args[@]}"
