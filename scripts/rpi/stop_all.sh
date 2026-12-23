#!/usr/bin/env bash
# 로봇에서 실행 중인 노드를 모두 끄고, 정말 꺼졌는지 확인한다. 확인하지 못하면 1로 끝난다.
# 켜는 프로그램(start_all.sh, start.py 등)도 함께 끈다. 켜는 중이면 이 스크립트가 끝난 뒤에 로봇을 켤 수 있다 (#124)
# start.py --status도 아래 두 목록을 읽는다
NODES='camera_node|camera_ros|recovery_controller|aruco_docking|aruco_detector|cmd_vel_watchdog|robot_onboard|audio_capture_node|gas_sensor_node|blackbox_recorder|stream_gate_node|onboard_yolo_ncnn_node|start_(all|camera|audio|aruco)\.sh|[ /]start\.py'
BASE='robot\.launch|turtlebot3_node|turtlebot3_ros|hlds_laser|robot_state_publisher'

# 첫 글자를 [ ]로 감싸면 뜻은 같지만, 이 목록이 적힌 pkill과 pgrep 자신은 걸리지 않는다.
# 그대로 두면 동시에 실행된 두 stop_all.sh가 서로의 pgrep을 남은 프로그램으로 센다
hide() { sed -E 's/(^|\|)([a-z])/\1[\2]/g' <<< "$1"; }
NODES=$(hide "$NODES")
BASE=$(hide "$BASE")

echo "🛑 로봇에서 실행 중인 노드를 모두 종료합니다..."
# 구동 노드(BASE)는 나중에 끈다. 복귀 노드가 끝나면서 보내는 정지 명령이 바퀴에 닿아야 한다
pkill -f "$NODES" 2>/dev/null || true
sleep 1
pkill -f "$BASE" 2>/dev/null || true
# camera_ros 0.7.0은 SIGTERM을 받으면 자주 멈춘 채 카메라를 놓지 않아, 다음 시작 때 카메라가 켜지지 않는다 (#123)
pkill -9 -x camera_node 2>/dev/null || true

# 1초 간격으로 두 번 연속 없어야 꺼진 것이다. 구동 노드가 꺼진 뒤에도 바퀴는 0.64초까지 돌 수 있다.
# start_all.sh가 LiDAR의 USB 전원을 껐다 켜는 중이면 끝나는 데 10초 넘게 걸린다
EMPTY=0
for _ in $(seq 22); do
    LEFT=$(pgrep -af "$NODES|$BASE")
    if [ $? -eq 1 ]; then    # 1만 "없음"이다. 0은 남아 있음, 2 이상은 확인 실패
        EMPTY=$((EMPTY + 1))
    else
        EMPTY=0
    fi
    if [ "$EMPTY" -eq 2 ]; then
        echo "✅ 확인 완료: 로봇에 남은 프로그램이 없습니다."    # start.py가 마지막 줄이 이 문장인지 본다
        exit 0
    fi
    sleep 1
done
echo "❌ 로봇이 꺼진 것을 확인하지 못했습니다. 움직일 수 있으니 조심하세요. 남은 프로그램:"
echo "${LEFT:-(목록을 읽지 못함)}" | cut -c 1-150
exit 1
