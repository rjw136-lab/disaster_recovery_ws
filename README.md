# Phase 5 · 안전 구간 경로 계획과 라이다 경로 측위

SIPP로 경로와 통과 시간을 함께 계획한다. 탐사 때 기록한 라이다 스캔에 복귀 중 관측을 정합해 위치와 방향을 보정한다. 경로 측위는 `enable_route_localizer:=true`로 켠다. 전륜 카메라 기반 저상 장애물 회피는 후속 Phase 5.5에서 추가됐다.

## 보존 기준

- 2026-12-28의 개발본 `0b0d6d48e64b1487626c7a19c7f4e24d8ab5fcfe`에서 ROS 패키지와 실행 스크립트를 추출했다. 해당 단계의 복귀 알고리즘 원문을 유지했다.
- 기체별 주소와 개인 저장 경로는 예시 값으로 교체했다. 변경 파일은 ‘scripts/dataset/pseudo_label_persons.py’, ‘scripts/host/refresh_visual_evidence.sh’, ‘scripts/host/render_comp5_gifs.py’, ‘scripts/host/run_phase3_final_bench.sh’, ‘scripts/host/start.py’, ‘scripts/host/start_novnc_gui.sh’, ‘scripts/host/sync_to_gdrive.sh’, ‘scripts/rpi/aruco_detector.py’, ‘scripts/rpi/start.py’, ‘scripts/yolo/watch_train_progress.py’, ‘src/disaster_recovery/test/test_host_start.py’이다.
- 실행 전 장치 주소, 설치 경로, 모델 및 장착 방향을 확인해야 한다. 대용량 실험 자료와 개별 기체 설정은 포함하지 않는다.
- 과거 단계의 연구용 코드다. 이번 공개 과정에서 실기 주행 및 단계별 성능 비교를 다시 수행하지 않았다.

[단계별 알고리즘 해설](https://github.com/rjw136-lab/disaster_recovery_ws/blob/v5.5.0/docs/ALGORITHM_STAGES.md) · [최신 Phase 5.5](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0)
