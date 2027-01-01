#!/usr/bin/env bash
# Run after sourcing ROS 2 Humble. No system files are replaced.
set -eo pipefail
src="$(cd "$(dirname "$0")" && pwd)"
dest="$(cd "$src/../../.." && pwd)/.tb3-lds01"
device="${1:?Specify the LDS-01 CP2102 /dev/serial/by-id path}"
build="${2:?Specify a build directory outside the source tree}"
[[ "$device" =~ ^/dev/serial/by-id/usb-Silicon_Labs_CP2102_[a-zA-Z0-9_.-]+$ && -c "$device" ]]
stock="$(ros2 pkg prefix hls_lfcd_lds_driver)/share/hls_lfcd_lds_driver"
[[ -f "$stock/launch/hlds_laser.launch.py" ]]
stock="$(realpath "$stock")"
cmake -S "$src" -B "$build" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build" --parallel 2
ctest --test-dir "$build" --output-on-failure
cmake --install "$build" --prefix "$dest"
mkdir -p "$dest/share/ament_index/resource_index/packages"
touch "$dest/COLCON_IGNORE" "$dest/share/ament_index/resource_index/packages/hls_lfcd_lds_driver"
ln -sfn "$stock" "$dest/share/hls_lfcd_lds_driver"
printf '%s\n' "$device" > "$dest/device"
