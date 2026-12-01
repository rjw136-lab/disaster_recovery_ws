#!/usr/bin/env bash
# Raspberry Pi 4 Camera Module 대역폭 최적화 풀화각 모드 (camera_ros, 640x480 @ 15 FPS, sensor_mode=1640:1232, JPEG q=70)
source /opt/ros/humble/setup.bash
if [ -f "$HOME/.bashrc" ]; then
    source "$HOME/.bashrc"
fi

pkill -x camera_node 2>/dev/null || true
sleep 1

echo "📷 카메라 노드 시작 (640x480 @ 15 FPS, Full-FOV 1640:1232, JPEG q=70)..."
nohup ros2 run camera_ros camera_node --ros-args \
    -p width:=640 \
    -p height:=480 \
    -p format:=BGR888 \
    -p sensor_mode:=1640:1232 \
    -p FrameDurationLimits:="[66666, 66666]" \
    -p jpeg_quality:=70 \
    < /dev/null > /tmp/camera_node.log 2>&1 &
sleep 2
echo "✅ 카메라 프로세스 구동 확인:"
ps aux | grep camera_node | grep -v grep
