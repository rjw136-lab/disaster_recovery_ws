# Phase 2 · A*와 강화학습 정책의 결합

Phase 2-B까지 반영했다. 경로 계획 명령과 학습 정책을 결합하고 여유 공간에 따라 개입을 제한한다. 해당 전략은 `recovery_strategy=proposed_rl`이다.

## 보존 기준

- 2026-11-19의 개발본 `57ccf351976f5e2ca1cdb22d104d7ea200e020da`에서 ROS 패키지와 실행 스크립트를 추출했다. 해당 단계의 복귀 알고리즘 원문을 유지했다.
- 기체별 주소와 개인 저장 경로는 예시 값으로 교체했다. 변경 파일은 ‘scripts/host/plot_scenario_routes_15_atlas.py’, ‘scripts/host/refresh_visual_evidence.sh’, ‘scripts/host/start.py’, ‘scripts/host/start_novnc_gui.sh’, ‘scripts/host/sync_to_gdrive.sh’, ‘scripts/rpi/aruco_detector.py’, ‘scripts/rpi/start.py’이다.
- 실행 전 장치 주소, 설치 경로, 모델 및 장착 방향을 확인해야 한다. 대용량 실험 자료와 개별 기체 설정은 포함하지 않는다.
- 과거 단계의 연구용 코드다. 이번 공개 과정에서 실기 주행 및 단계별 성능 비교를 다시 수행하지 않았다.

[단계별 알고리즘 해설](https://github.com/rjw136-lab/disaster_recovery_ws/blob/v5.5.0/docs/ALGORITHM_STAGES.md) · [최신 Phase 5.5](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0)
