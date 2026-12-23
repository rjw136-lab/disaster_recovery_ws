#!/usr/bin/env bash
# Raspberry Pi 4 Camera Module 대역폭 최적화 풀화각 모드 (camera_ros, 640x480 @ 15 FPS, sensor_mode=1640:1232, JPEG q=70)
source /opt/ros/humble/setup.bash
if [ -f "$HOME/.bashrc" ]; then
    source "$HOME/.bashrc"
fi

pkill -x camera_node 2>/dev/null || true
sleep 1
# camera_ros 0.7.0은 SIGTERM을 받으면 자주 멈춘 채 카메라를 놓지 않아, 다음 시작 때 카메라가 켜지지 않는다 (#123)
pkill -9 -x camera_node 2>/dev/null || true

# 심링크로 호출돼도 SCRIPT_DIR/REPO_ROOT가 저장소 실제 위치를 가리키도록 해석
_src="${BASH_SOURCE[0]}"
while [ -h "$_src" ]; do
    _dir="$(cd -P "$(dirname "$_src")" && pwd)"
    _src="$(readlink "$_src")"
    [[ "$_src" != /* ]] && _src="$_dir/$_src"
done
SCRIPT_DIR="$(cd -P "$(dirname "$_src")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
CAM_INFO_ARGS=()
for cand in \
    "${SCRIPT_DIR}/imx219_640x480_fullfov.yaml" \
    "$HOME/imx219_640x480_fullfov.yaml" \
    "${REPO_ROOT}/src/disaster_recovery/config/imx219_640x480_fullfov.yaml" \
    "${REPO_ROOT}/install/disaster_recovery/share/disaster_recovery/config/imx219_640x480_fullfov.yaml" \
    "$HOME/ws/disaster_recovery_ws/src/disaster_recovery/config/imx219_640x480_fullfov.yaml" \
    "$HOME/disaster_recovery_ws/src/disaster_recovery/config/imx219_640x480_fullfov.yaml"; do
    if [ -f "$cand" ]; then
        CAM_INFO_ARGS=(-p "camera_info_url:=file://${cand}")
        break
    fi
done

echo "📷 카메라 노드 시작 (640x480 @ 15 FPS, Full-FOV 1640:1232, JPEG q=70, /robot_local/camera/image_raw/compressed)..."
# 노출 상한: AeExposureMode:=1(ExposureShort). ExposureTime은 선언 범위 {75}..{0}로 거부된다.
# 영상 시각: 드라이버의 센서 시각은 켜 둔 시간당 33 ms씩 밀려 13시간쯤 뒤 온보드 YOLO가 영상을 모두 버린다 (#120)
nohup ros2 run camera_ros camera_node --ros-args \
    -p width:=640 \
    -p height:=480 \
    -p format:=BGR888 \
    -p sensor_mode:=1640:1232 \
    -p AeEnable:=true \
    -p AeExposureMode:=1 \
    -p FrameDurationLimits:="[66666, 66666]" \
    -p jpeg_quality:=70 \
    -p use_node_time:=true \
    -r /camera/image_raw/compressed:=/robot_local/camera/image_raw/compressed \
    "${CAM_INFO_ARGS[@]}" \
    < /dev/null > /tmp/camera_node.log 2>&1 &
sleep 2

if ! pgrep -f '[s]tream_gate_node' >/dev/null 2>&1; then
    WS_DIR=""
    for cand in "$REPO_ROOT" "$HOME/ws/disaster_recovery_ws" "$HOME/disaster_recovery_ws"; do
        if [ -f "$cand/install/setup.bash" ]; then
            WS_DIR="$cand"
            break
        fi
    done
    if [ -n "$WS_DIR" ]; then
        source "$WS_DIR/install/setup.bash"
        echo "🚦 stream_gate_node 시작 (/robot_local/* -> /camera/image_raw/compressed, /audio/raw)..."
        nohup ros2 run disaster_recovery stream_gate_node \
            < /dev/null > /tmp/stream_gate_node.log 2>&1 &
    elif [ -f "${REPO_ROOT}/src/disaster_recovery/disaster_recovery/stream_gate_node.py" ]; then
        echo "🚦 stream_gate_node 시작 (소스 직접 실행)..."
        PYTHONPATH="${REPO_ROOT}/src/disaster_recovery${PYTHONPATH:+:${PYTHONPATH}}" \
            nohup python3 -u "${REPO_ROOT}/src/disaster_recovery/disaster_recovery/stream_gate_node.py" \
            < /dev/null > /tmp/stream_gate_node.log 2>&1 &
    else
        echo "⚠ stream_gate_node 미발견 — 관제 PC로 /camera/image_raw/compressed를 전달하려면 stream_gate_node를 별도 구동하세요."
    fi
    sleep 1
fi

echo "✅ 카메라 및 스트림 게이트 프로세스 구동 확인:"
ps aux | grep -E 'camera_node|stream_gate_node' | grep -v grep
