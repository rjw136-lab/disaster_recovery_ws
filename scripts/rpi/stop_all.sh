#!/usr/bin/env bash
trap '' INT HUP PIPE
# 첫 대기 중 Ctrl+C를 누르거나 SSH가 끊겨도 구동부까지 끄고 로그를 옮겨야 한다.
# 켜는 프로그램(start_all.sh, start.py 등)도 함께 끈다. 켜는 중이면 이 스크립트가 끝난 뒤에 로봇을 켤 수 있다 (#124)
# start.py --status도 아래 두 목록을 읽는다
NODES='camera_node|camera_ros|recovery_controller|aruco_docking|aruco_detector|cmd_vel_watchdog|robot_onboard|audio_capture_node|gas_sensor_node|blackbox_recorder|lib/disaster_recovery/dds_history([[:space:]]|$)|stream_gate_node|onboard_yolo_ncnn_node|low_box_node|start_(all|camera|audio|aruco)\.sh|[ /]start\.py'
BASE='robot\.launch|turtlebot3_node|turtlebot3_ros|hlds_laser|robot_state_publisher'

# 첫 글자를 [ ]로 감싸면 뜻은 같지만, 이 목록이 적힌 pkill과 pgrep 자신은 걸리지 않는다.
# 그대로 두면 동시에 실행된 두 stop_all.sh가 서로의 pgrep을 남은 프로그램으로 센다
hide() { sed -E 's/(^|\|)([a-z])/\1[\2]/g' <<< "$1"; }
NODES=$(hide "$NODES")
BASE=$(hide "$BASE")

# 노드를 본 뒤에 목록을 정하면 그 사이 새로 켠 로봇의 폴더까지 지울 수 있다 (#161).
LOG_MEMORY="${XDG_RUNTIME_DIR:-/run/user/$UID}/ros_log"
shopt -s nullglob
nothing_left() {    # pgrep의 1만 "없음"이다. 0은 남아 있음, 2 이상은 확인 실패
    local run
    RUNS=()
    for run in "$LOG_MEMORY"/*; do
        [[ ! -L $run && ! -L $run/started && -f $run/started ]] && RUNS+=("$run")
    done
    LEFT=$(pgrep -af "$NODES|$BASE")
    [ $? -eq 1 ]
}

warn_logs() { echo "⚠ 로그를 SD 카드로 다 옮기지 못했습니다. 전원을 끄면 사라집니다: $LOG_MEMORY"; }

# 짧은 잠금 대기와 재시도까지 합쳐 10초를 넘지 않도록 마이크로초로 센다.
SAVE_US=10000000
save_logs() {    # keep: 아직 쓰는 프로그램이 있으므로 메모리에도 남긴다
    [ ${#RUNS[@]} -gt 0 ] || return 0
    (( SAVE_US > 0 )) || return 1
    echo "💾 로그를 SD 카드로 옮깁니다..."
    local began=${EPOCHREALTIME/[.,]/} limit status=0
    printf -v limit '%d.%06d' "$((SAVE_US / 1000000))" "$((SAVE_US % 1000000))"
    # 파일 이름은 다른 종료가 노드로 오인하므로 폴더만 넘긴다. 막힌 sync가 SSH 출력을 쥐지 않게 한다.
    timeout "$limit" flock "$LOG_MEMORY" bash -c '
        keep=$1 card=$2; shift 2; copied=()
        for run; do
            [[ ! -L $run && ! -L $run/started && -f $run/started ]] || continue
            (( ${#copied[@]} )) || mkdir -p "$card" || exit 1
            cp -R --preserve=timestamps "$run" "$card" || exit 1
            copied+=("$run")
        done
        (( ${#copied[@]} )) || exit 0
        sync -f "$card" && { [ "$keep" = keep ] || rm -rf "${copied[@]}"; }
        ' _ "${1:-}" "$HOME/.ros/log" "${RUNS[@]}" > /dev/null 2>&1 || status=$?
    SAVE_US=$((SAVE_US + began - ${EPOCHREALTIME/[.,]/}))
    return "$status"
}

echo "🛑 로봇에서 실행 중인 노드를 모두 종료합니다..."
# 구동 노드(BASE)는 나중에 끈다. 복귀 노드가 끝나면서 보내는 정지 명령이 바퀴에 닿아야 한다
pkill -f "$NODES" 2>/dev/null || true
sleep 1
pkill -f "$BASE" 2>/dev/null || true
# camera_ros 0.7.0은 SIGTERM을 받으면 자주 멈춘 채 카메라를 놓지 않아, 다음 시작 때 카메라가 켜지지 않는다 (#123)
pkill -9 -x '[c]amera_node' 2>/dev/null || true

# 1초 간격으로 두 번 연속 없어야 꺼진 것이다. 구동 노드가 꺼진 뒤에도 바퀴는 0.64초까지 돌 수 있다.
# start_all.sh가 LiDAR의 USB 전원을 껐다 켜는 중이면 끝나는 데 10초 넘게 걸린다
EMPTY=0
for ((look = 1; look <= 22; look++)); do
    (( look == 1 )) || sleep 1
    if nothing_left; then EMPTY=$((EMPTY + 1)); else EMPTY=0; fi
    if [ "$EMPTY" -eq 2 ]; then
        save_logs
        if nothing_left; then    # 저장 중 잠깐 켰다 꺼진 실행도 메모리에 로그를 남긴다.
            (( ${#RUNS[@]} == 0 )) || warn_logs
            echo "✅ 확인 완료: 로봇에 남은 프로그램이 없습니다."    # start.py가 마지막 줄이 이 문장인지 본다
            exit 0
        fi
        EMPTY=0
    fi
    # 조회가 늦어져도 다음 1초를 기다리느라 남은 저장 시간(초 단위 올림)을 넘기지 않게 한다.
    (( SECONDS + 1 + (SAVE_US + 999999) / 1000000 < 35 )) || break
done
echo "❌ 로봇이 꺼진 것을 확인하지 못했습니다. 움직일 수 있으니 조심하세요. 남은 프로그램:"
echo "${LEFT:-(목록을 읽지 못함)}" | cut -c 1-150
save_logs keep || warn_logs
exit 1
