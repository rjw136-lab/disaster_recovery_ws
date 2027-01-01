#!/usr/bin/env bash
# TurtleBot3 Bringup + camera_ros + 재난 복귀 전체 노드 통합 구동 스크립트

# SSH가 끊겨도 자율 복귀는 계속돼야 한다. nohup처럼 SIGHUP을 무시하고(자식 프로세스에도 상속) 출력은 파일로 보낸다.
# 화면에는 그 파일을 따라 보여 준다. 화면이 사라지면 tail만 끝난다.
trap '' HUP
START_LOG=/tmp/start_all.log
: > "$START_LOG"
(trap '' INT; exec tail -n +1 -f --pid=$$ "$START_LOG") &
exec >> "$START_LOG" 2>&1

# 핵심 ROS 2 환경변수 강제 설정 (SSH Non-interactive 쉘에서도 누락 방지)
export TURTLEBOT3_MODEL=${TURTLEBOT3_MODEL:-burger}
export LDS_MODEL=${LDS_MODEL:-LDS-01}
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
export ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-0}

source /opt/ros/humble/setup.bash
if [ -f "$HOME/.bashrc" ]; then
    source "$HOME/.bashrc"
fi
# .bashrc는 비대화형 셸에서 조기 return하므로 Tailscale(CycloneDDS) 환경은 여기서 직접 적용
if [ "${ROS_TAILSCALE:-}" = "1" ]; then
    source "$HOME/ros_tailscale.sh"
fi

# 기존 프로세스 정리
pkill -f 'camera_node|camera_ros|robot.launch|turtlebot3_node|turtlebot3_ros|hlds_laser|robot_state_publisher|recovery_controller|aruco_docking|cmd_vel_watchdog|robot_onboard|audio_capture_node|gas_sensor_node|blackbox_recorder|lib/disaster_recovery/dds_history([[:space:]]|$)|stream_gate_node|onboard_yolo_ncnn_node|low_box_node' 2>/dev/null || true
sleep 1
# camera_ros 0.7.0은 SIGTERM을 받으면 자주 멈춘 채 카메라를 놓지 않아, 다음 시작 때 카메라가 켜지지 않는다 (#123)
pkill -9 -x camera_node 2>/dev/null || true

# 심링크로 호출돼도 SCRIPT_DIR/SCRIPT_WS가 저장소 실제 위치를 가리키도록 해석
_src="${BASH_SOURCE[0]}"
while [ -h "$_src" ]; do
    _dir="$(cd -P "$(dirname "$_src")" && pwd)"
    _src="$(readlink "$_src")"
    [[ "$_src" != /* ]] && _src="$_dir/$_src"
done
SCRIPT_DIR="$(cd -P "$(dirname "$_src")" && pwd)"
SCRIPT_WS="$(cd "${SCRIPT_DIR}/../.." && pwd)"

# Ctrl+C: stop_all.sh가 이 셸을 이어받아 모두 끄고, 정말 꺼졌는지 확인한다 (#124)
cleanup() {
    trap '' INT TERM
    echo -e "\n🛑 종료 신호 감지. 로봇과 센서 프로세스를 모두 정리합니다..."
    exec bash "$SCRIPT_DIR/stop_all.sh"
}
trap cleanup SIGINT SIGTERM

# SD 카드에 쓰기가 몰리면 노드가 자기 로그 파일을 기다리느라 제어가 멈출 수 있다. 로그는 메모리에 두고,
# stop_all.sh가 카드로 옮긴다. Linger가 꺼져 있으면 SSH가 끊길 때 시스템이 이 폴더를 지우므로 카드에 쓴다 (#161)
# ROS는 로그를 쓸 수 없으면 노드를 켜지 않는다. 쓰기 확인에 쓴 started로 stop_all.sh가 이 실행의 폴더를 알아본다.
new_log_folder() {
    local memory="${XDG_RUNTIME_DIR:-/run/user/$UID}/ros_log" folder
    [ "$(timeout 5 loginctl show-user "$UID" --property=Linger --value)" = yes ] && mkdir -p "$memory" \
        && folder=$(mktemp -d "$memory/$(date +%Y%m%d_%H%M%S)_XXXX") \
        && date > "$folder/started" && echo "$folder"
}
if [ -z "${ROS_LOG_DIR:-}" ]; then
    if ROS_LOG_DIR=$(new_log_folder 2> /dev/null); then
        export ROS_LOG_DIR
    else
        unset ROS_LOG_DIR
        echo "  ⚠ 로그를 메모리에 둘 수 없어 SD 카드에 씁니다. Linger가 꺼져 있다면 'sudo loginctl enable-linger $(id -un)'을 한 번 실행하세요."
    fi
fi

bash "$SCRIPT_DIR/bringup_base.sh" --check || exit 1

start_bringup() {
    bash "$SCRIPT_DIR/bringup_base.sh" > /tmp/bringup.log 2>&1 &
    BRINGUP_PID=$!
}

stop_bringup() {
    kill $BRINGUP_PID 2>/dev/null
    pkill -f 'robot.launch|turtlebot3_ros|hlds_laser|robot_state_publisher' 2>/dev/null
    for _ in 1 2 3 4 5; do pgrep -f 'turtlebot3_ros|hlds_laser' > /dev/null || break; sleep 1; done
}

scan_arrives() {    # --foreground: Ctrl+C가 기다리는 동안에도 듣게 한다
    timeout --foreground 15 ros2 topic echo --once --no-daemon --qos-reliability best_effort --field header \
        /scan sensor_msgs/msg/LaserScan > /dev/null 2>&1
}

# Raspberry Pi 4의 USB 포트 네 개(허브 1-1과 2)를 함께 껐다 켠다. OpenCR과 오디오도 잠깐 끊긴다.
usb_power_cycle() (
    trap '' INT TERM    # 도중에 Ctrl+C를 눌러도 전원이 꺼진 채 끝나지 않는다
    sudo -n uhubctl -l 2 -a off || exit 1    # uhubctl이 없거나 비밀번호 없는 권한이 없다
    sudo -n uhubctl -l 1-1 -a off
    sleep 10
    sudo -n uhubctl -l 1-1 -a on
    sudo -n uhubctl -l 2 -a on
) > /dev/null

echo "============================================================"
echo "  🐢 [1/3] TurtleBot3 로봇 Bringup 구동 중 (모터, 라이다, 센서)..."
start_bringup

# LiDAR(LDS-01)가 켜져도 데이터를 보내지 않을 때가 있다. 재부팅으로는 안 풀리고 USB 전원을 껐다 켜면 풀린다 (#120, #121)
USB_CYCLES=0
until scan_arrives; do
    if [ "$USB_CYCLES" -ge 2 ]; then
        echo "  ⚠ LiDAR: USB 전원을 두 번 껐다 켜도 스캔이 없습니다. 통신이 끊겨도 로봇이 멈춘 채 자율 복귀를 하지 않습니다. 케이블을 확인하세요."
        break
    fi
    USB_CYCLES=$((USB_CYCLES + 1))
    echo "  🔌 LiDAR 스캔이 없어 USB 전원을 껐다 켭니다 (${USB_CYCLES}/2)..."
    stop_bringup
    if ! usb_power_cycle; then
        echo "  ⚠ LiDAR: 스캔이 없는데 USB 전원을 제어할 수 없습니다. uhubctl과 sudoers 설정을 확인하세요 (README '통합 실행 경로')."
        start_bringup
        break
    fi
    for _ in $(seq 15); do [ -e /dev/ttyUSB0 ] && [ -e /dev/ttyACM0 ] && break; sleep 1; done
    start_bringup
done

CAM_INFO_ARGS=()
for cand in \
    "${SCRIPT_DIR}/imx219_640x480_fullfov.yaml" \
    "$HOME/imx219_640x480_fullfov.yaml" \
    "${SCRIPT_WS}/src/disaster_recovery/config/imx219_640x480_fullfov.yaml" \
    "${SCRIPT_WS}/install/disaster_recovery/share/disaster_recovery/config/imx219_640x480_fullfov.yaml" \
    "$HOME/ws/disaster_recovery_ws/src/disaster_recovery/config/imx219_640x480_fullfov.yaml" \
    "$HOME/disaster_recovery_ws/src/disaster_recovery/config/imx219_640x480_fullfov.yaml"; do
    if [ -f "$cand" ]; then
        CAM_INFO_ARGS=(-p "camera_info_url:=file://${cand}")
        break
    fi
done

echo "  📷 [2/3] 라즈베리파이 카메라 노드 구동 중 (camera_ros, 640x480, Full-FOV 1640:1232)..."
# 노출 상한: AeExposureMode:=1(ExposureShort). ExposureTime은 선언 범위 {75}..{0}로 거부된다.
# 모델이 있는 실물 프로필에서만 저상 상자 검출을 켠다. 빈 환경변수로도 끌 수 있다.
LOW_BOX_MODEL="${TB3_LOW_BOX_MODEL-$HOME/models/tb3_low_box.onnx}"
if [ ! -s "$LOW_BOX_MODEL" ]; then LOW_BOX_MODEL=""; fi
for arg in "$@"; do
    case "$arg" in --baseline|--no-onboard-yolo) LOW_BOX_MODEL="" ;; esac
done
# Pi에서는 검출용 최신 영상을 처리하고 호스트 송신률과 JPEG 품질은 링크별로 유지한다.
CAM_FRAME_US=66666
CAM_JPEG_QUALITY=70
CAM_FORWARD_HZ=15.0
if [ "${ROS_TAILSCALE:-}" = "1" ]; then
    CAM_FRAME_US=100000
    CAM_JPEG_QUALITY=40
    CAM_FORWARD_HZ=10.0
fi
if [ -n "$LOW_BOX_MODEL" ]; then CAM_FRAME_US=50000; fi
echo "  📷 카메라 전송 설정: 프레임 간격 ${CAM_FRAME_US}us, JPEG q=${CAM_JPEG_QUALITY}"
# 영상 시각: 드라이버의 센서 시각은 켜 둔 시간당 33 ms씩 밀려 13시간쯤 뒤 온보드 YOLO가 영상을 모두 버린다 (#120)
CAMERA_PREFIX=()
if [[ -n "$LOW_BOX_MODEL" && "$(LC_ALL=C taskset -pc $$ 2>/dev/null)" == *": 0-3" ]]; then
    CAMERA_PREFIX=(taskset -c 0)
fi
"${CAMERA_PREFIX[@]}" ros2 run camera_ros camera_node --ros-args \
    -p width:=640 \
    -p height:=480 \
    -p format:=BGR888 \
    -p sensor_mode:=1640:1232 \
    -p AeEnable:=true \
    -p AeExposureMode:=1 \
    -p FrameDurationLimits:="[${CAM_FRAME_US}, ${CAM_FRAME_US}]" \
    -p jpeg_quality:=${CAM_JPEG_QUALITY} \
    -p use_node_time:=true \
    -r /camera/image_raw/compressed:=/robot_local/camera/image_raw/compressed \
    "${CAM_INFO_ARGS[@]}" > /tmp/camera_node.log 2>&1 &
CAM_PID=$!
sleep 2

# 프로필 선택 (기본값: 실물 Phase 4 Track B / --phase2b: Phase 2-B 1-Ch / --baseline: 기본 프로필 / --onboard-yolo [DIR] / --no-onboard-yolo)
LAUNCH_FILE="robot_onboard_real.launch.py"
LAUNCH_ARGS=("enable_phase4:=true")
ONBOARD_YOLO_FLAG=false
ONBOARD_MODEL_DIR="${ONBOARD_YOLO_MODEL_DIR:-}"
ONBOARD_YOLO_NO_FLAG=false
ONBOARD_YOLO_EXPLICIT=false
ONBOARD_YOLO_NATIVE=false
while [ $# -gt 0 ]; do
    case "$1" in
        --phase2b)
            LAUNCH_ARGS=("enable_phase4:=false")
            ;;
        --baseline)
            LAUNCH_FILE="robot_onboard.launch.py"
            LAUNCH_ARGS=()
            ;;
        --no-onboard-yolo)
            ONBOARD_YOLO_NO_FLAG=true
            ;;
        --onboard-yolo-native)
            ONBOARD_YOLO_NATIVE=true
            ;;
        --onboard-yolo)
            ONBOARD_YOLO_EXPLICIT=true
            if [ -n "${2:-}" ] && [[ "${2}" != --* ]]; then
                ONBOARD_MODEL_DIR="$2"
                shift
            fi
            ;;
    esac
    shift
done

# 온보드 YOLO 우선순위: 1) --no-onboard-yolo 2) --onboard-yolo [DIR] 3) $ONBOARD_YOLO_MODEL_DIR 4) $HOME/models/v3_last_ncnn_model 자동
# --baseline 프로필(robot_onboard.launch.py)은 온보드 YOLO 인자를 선언하지 않으므로 선택 결과와 무관하게 인자를 전달하지 않는다
ONBOARD_YOLO_SRC="none"
if [ "${ONBOARD_YOLO_NO_FLAG}" = true ]; then
    ONBOARD_YOLO_FLAG=false
    ONBOARD_YOLO_SRC="off-flag"
elif [ "${ONBOARD_YOLO_EXPLICIT}" = true ]; then
    ONBOARD_YOLO_FLAG=true
    ONBOARD_YOLO_SRC="explicit"
    if [ -z "${ONBOARD_MODEL_DIR}" ] && [ -d "$HOME/models/v3_last_ncnn_model" ]; then
        ONBOARD_MODEL_DIR="$HOME/models/v3_last_ncnn_model"
    fi
elif [ -n "${ONBOARD_MODEL_DIR}" ]; then
    ONBOARD_YOLO_FLAG=true
    ONBOARD_YOLO_SRC="explicit-env"
elif [ -d "$HOME/models/v3_last_ncnn_model" ]; then
    ONBOARD_YOLO_FLAG=true
    ONBOARD_YOLO_SRC="auto"
    ONBOARD_MODEL_DIR="$HOME/models/v3_last_ncnn_model"
fi

# --baseline에서는 YOLO 인자를 전달하지 않으므로 off-flag 외 모든 선택을 미적용으로 표시
if [ "${LAUNCH_FILE}" != "robot_onboard_real.launch.py" ] && [ "${ONBOARD_YOLO_SRC}" != "off-flag" ]; then
    ONBOARD_YOLO_SRC="baseline-skip"
fi

case "${ONBOARD_YOLO_SRC}" in
    baseline-skip)
        echo "  🤖 온보드 YOLO: 비활성화 (--baseline 프로필: 온보드 YOLO 미적용)"
        ;;
    auto)
        echo "  🤖 온보드 YOLO: 자동 활성화 (모델 디렉터리: ${ONBOARD_MODEL_DIR})"
        ;;
    explicit|explicit-env)
        echo "  🤖 온보드 YOLO: 활성화 (명시 지정, 모델 디렉터리: ${ONBOARD_MODEL_DIR:-launch 기본값})"
        ;;
    off-flag)
        echo "  🤖 온보드 YOLO: 비활성화 (--no-onboard-yolo 지시)"
        ;;
    *)
        echo "  🤖 온보드 YOLO: 비활성화 (모델 디렉터리 없음)"
        ;;
esac

if [ "${ONBOARD_YOLO_FLAG}" = true ] && [ "${LAUNCH_FILE}" = "robot_onboard_real.launch.py" ]; then
    LAUNCH_ARGS+=("enable_onboard_yolo:=true")
    if [ "${ONBOARD_YOLO_NATIVE}" = true ]; then
        LAUNCH_ARGS+=("onboard_yolo_native:=true")
    fi
    if [ -n "${ONBOARD_MODEL_DIR}" ]; then
        LAUNCH_ARGS+=("onboard_yolo_model_dir:=${ONBOARD_MODEL_DIR}")
    fi
fi

if [ -n "$LOW_BOX_MODEL" ]; then
    LAUNCH_ARGS+=("low_box_model:=$LOW_BOX_MODEL" "camera_forward_hz:=$CAM_FORWARD_HZ")
    echo "  📦 Pi 저상 상자 검출을 요청했다. 실제 처리율은 /low_box/status에서 확인한다."
fi

echo "  🚨 [3/3] 온보드 재난 복귀 패키지 구동 (${LAUNCH_FILE})..."
if ! python3 -c "import onnxruntime" 2>/dev/null; then
    echo "  ⚠ [경고] onnxruntime 미설치 — Context-RL 비활성화 후 2D A* 폴백으로 동작합니다."
fi
echo "============================================================"
echo "  🎮 로봇 모터(/cmd_vel), 라이다(/scan), 카메라, 오디오 모두 활성화됨!"
echo "  🛑 종료하려면 언제든지 키보드 [Ctrl + C]를 누르세요."
echo "  📡 SSH가 끊겨도 계속 동작합니다. 다시 접속해 끄려면 stop_all.sh, 로그는 ${START_LOG}"
echo "============================================================"

WS_DIR=""
for cand in "$SCRIPT_WS" "$HOME/ws/disaster_recovery_ws" "$HOME/disaster_recovery_ws"; do
    if [ -f "$cand/install/setup.bash" ]; then
        WS_DIR="$cand"
        break
    fi
done

if [ -n "$WS_DIR" ]; then
    source "$WS_DIR/install/setup.bash"
    ros2 launch disaster_recovery "${LAUNCH_FILE}" "${LAUNCH_ARGS[@]}"
else
    echo "⚠ disaster_recovery_ws 빌드 후 실행하세요."
fi
