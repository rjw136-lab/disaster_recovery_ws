#!/usr/bin/env bash
# 실행 중인 TurtleBot3 Bringup, 카메라, 오디오 노드 전체 정리
echo "🛑 실행 중인 TurtleBot3 Bringup, 카메라, 오디오 노드를 모두 종료합니다..."
pkill -f 'camera_node|camera_ros|robot.launch|turtlebot3_node|turtlebot3_ros|hlds_laser|robot_state_publisher|recovery_controller|aruco_docking|cmd_vel_watchdog|robot_onboard|audio_capture_node|gas_sensor_node|blackbox_recorder|stream_gate_node|onboard_yolo_ncnn_node' 2>/dev/null || true
sleep 1
# camera_ros 0.7.0은 SIGTERM을 받으면 자주 멈춘 채 카메라를 놓지 않아, 다음 시작 때 카메라가 켜지지 않는다 (#123)
pkill -9 -x camera_node 2>/dev/null || true
echo "✅ 완전히 종료되었습니다."
