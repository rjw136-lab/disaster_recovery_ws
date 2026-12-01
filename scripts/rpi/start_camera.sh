#!/usr/bin/env bash
# Raspberry Pi 4 Camera Module 대역폭 최적화 풀화각 모드 (camera_ros, 640x480 @ 15 FPS, sensor_mode=1640:1232, JPEG q=70)
source /opt/ros/humble/setup.bash
if [ -f "$HOME/.bashrc" ]; then
    source "$HOME/.bashrc"
fi

pkill -x camera_node 2>/dev/null || true
sleep 1

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
CAM_INFO_ARGS=()
for cand in \
    "${SCRIPT_DIR}/imx219_640x480_fullfov.yaml" \
    "/home/lab/imx219_640x480_fullfov.yaml" \
    "${REPO_ROOT}/src/disaster_recovery/config/imx219_640x480_fullfov.yaml" \
    "${REPO_ROOT}/install/disaster_recovery/share/disaster_recovery/config/imx219_640x480_fullfov.yaml" \
    "$HOME/ws/disaster_recovery_ws/src/disaster_recovery/config/imx219_640x480_fullfov.yaml" \
    "$HOME/disaster_recovery_ws/src/disaster_recovery/config/imx219_640x480_fullfov.yaml"; do
    if [ -f "$cand" ]; then
        CAM_INFO_ARGS=(-p "camera_info_url:=file://${cand}")
        break
    fi
done

echo "📷 카메라 노드 시작 (640x480 @ 15 FPS, Full-FOV 1640:1232, JPEG q=70)..."
nohup ros2 run camera_ros camera_node --ros-args \
    -p width:=640 \
    -p height:=480 \
    -p format:=BGR888 \
    -p sensor_mode:=1640:1232 \
    -p FrameDurationLimits:="[66666, 66666]" \
    -p jpeg_quality:=70 \
    "${CAM_INFO_ARGS[@]}" \
    < /dev/null > /tmp/camera_node.log 2>&1 &
sleep 2
echo "✅ 카메라 프로세스 구동 확인:"
ps aux | grep camera_node | grep -v grep
