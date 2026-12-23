#!/usr/bin/env bash
# 로봇에서 실행 중인 노드를 모두 끄고, 정말 꺼졌는지 확인한다. 확인하지 못하면 1로 끝난다.
# start_all.sh도 함께 끈다. LiDAR를 기다리는 중이면 이 스크립트가 끝난 뒤에 로봇을 켤 수 있다 (#124)
NODES='camera_node|camera_ros|robot.launch|turtlebot3_node|turtlebot3_ros|hlds_laser|robot_state_publisher|recovery_controller|aruco_docking|cmd_vel_watchdog|robot_onboard|audio_capture_node|gas_sensor_node|blackbox_recorder|stream_gate_node|onboard_yolo_ncnn_node|start_all.sh'

echo "🛑 로봇에서 실행 중인 노드를 모두 종료합니다..."
pkill -f "$NODES" 2>/dev/null || true
sleep 1
# camera_ros 0.7.0은 SIGTERM을 받으면 자주 멈춘 채 카메라를 놓지 않아, 다음 시작 때 카메라가 켜지지 않는다 (#123)
pkill -9 -x camera_node 2>/dev/null || true

# start_all.sh가 LiDAR의 USB 전원을 껐다 켜는 중이면 끝나는 데 10초 넘게 걸린다
for _ in $(seq 20); do
    LEFT=$(pgrep -af "$NODES")
    if [ $? -eq 1 ]; then    # 1만 "없음"이다. 0은 남아 있음, 2 이상은 확인 실패
        echo "✅ 확인 완료: 로봇에 남은 프로그램이 없습니다."    # start.py가 이 문장을 찾는다
        exit 0
    fi
    sleep 1
done
echo "❌ 로봇이 꺼진 것을 확인하지 못했습니다. 움직일 수 있으니 조심하세요. 남은 프로그램:"
echo "${LEFT:-(목록을 읽지 못함)}" | cut -c 1-150
exit 1
