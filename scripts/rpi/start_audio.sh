#!/usr/bin/env bash
# Generic AB13X USB 마이크 오디오 캡처 노드 시작 (/robot_local/audio/raw -> stream_gate_node -> /audio/raw)
source /opt/ros/humble/setup.bash
if [ -f "$HOME/.bashrc" ]; then
    source "$HOME/.bashrc"
fi

# 심링크로 호출돼도 SCRIPT_DIR/REPO_ROOT가 저장소 실제 위치를 가리키도록 해석
_src="${BASH_SOURCE[0]}"
while [ -h "$_src" ]; do
    _dir="$(cd -P "$(dirname "$_src")" && pwd)"
    _src="$(readlink "$_src")"
    [[ "$_src" != /* ]] && _src="$_dir/$_src"
done
SCRIPT_DIR="$(cd -P "$(dirname "$_src")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
WS_DIR=""
for cand in "$REPO_ROOT" "$HOME/ws/disaster_recovery_ws" "$HOME/disaster_recovery_ws"; do
    if [ -f "$cand/install/setup.bash" ]; then
        WS_DIR="$cand"
        break
    fi
done

pkill -f "audio_capture_node" 2>/dev/null || true
sleep 0.5

if ! pgrep -f '[s]tream_gate_node' >/dev/null 2>&1; then
    if [ -n "$WS_DIR" ]; then
        source "$WS_DIR/install/setup.bash"
        echo "🚦 stream_gate_node 시작 (/robot_local/audio/raw -> /audio/raw)..."
        nohup ros2 run disaster_recovery stream_gate_node \
            < /dev/null > /tmp/stream_gate_node.log 2>&1 &
    elif [ -f "${REPO_ROOT}/src/disaster_recovery/disaster_recovery/stream_gate_node.py" ]; then
        echo "🚦 stream_gate_node 시작 (소스 직접 실행)..."
        PYTHONPATH="${REPO_ROOT}/src/disaster_recovery${PYTHONPATH:+:${PYTHONPATH}}" \
            nohup python3 -u "${REPO_ROOT}/src/disaster_recovery/disaster_recovery/stream_gate_node.py" \
            < /dev/null > /tmp/stream_gate_node.log 2>&1 &
    else
        echo "⚠ stream_gate_node 미발견 — 관제 PC로 /audio/raw를 전달하려면 stream_gate_node를 별도 구동하세요."
    fi
    sleep 1
fi

echo "🎙 Generic AB13X USB 마이크 오디오 캡처 노드 시작 (/robot_local/audio/raw)..."
if [ -n "$WS_DIR" ]; then
    source "$WS_DIR/install/setup.bash"
    ros2 run disaster_recovery audio_capture_node
elif [ -f "${SCRIPT_DIR}/audio_capture_node.py" ]; then
    python3 -u "${SCRIPT_DIR}/audio_capture_node.py"
else
    python3 -u "$HOME/audio_capture_node.py"
fi
