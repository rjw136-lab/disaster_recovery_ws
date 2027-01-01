# Phase 4 · 동적 장애물 추적과 CBF 안전 필터

기존 최종 태그 `v4.0-phase4-final`의 제어 코드를 보존했다. 이동 장애물을 추적하고 예상 경로에 따라 통과 시점을 계획한다. 추적과 필터 사용 여부는 `enable_dynamic_tracker`와 `enable_cbf_safety_shield`로 설정한다.

## 보존 기준

- 2026-11-30의 개발본 `32bc09d37b24b26886b8b3d686e5412f8bb656a8`에서 ROS 패키지와 실행 스크립트를 추출했다. 해당 단계의 복귀 알고리즘 원문을 유지했다.
- 기체별 주소와 개인 저장 경로는 예시 값으로 교체했다. 변경 파일은 ‘scripts/host/plot_scenario_routes_15_atlas.py’, ‘scripts/host/refresh_visual_evidence.sh’, ‘scripts/host/render_comp5_gifs.py’, ‘scripts/host/run_phase3_final_bench.sh’, ‘scripts/host/start.py’, ‘scripts/host/start_novnc_gui.sh’, ‘scripts/host/sync_to_gdrive.sh’, ‘scripts/rpi/aruco_detector.py’, ‘scripts/rpi/start.py’이다.
- 실행 전 장치 주소, 설치 경로, 모델 및 장착 방향을 확인해야 한다. 대용량 실험 자료와 개별 기체 설정은 포함하지 않는다.
- 과거 단계의 연구용 코드다. 이번 공개 과정에서 실기 주행 및 단계별 성능 비교를 다시 수행하지 않았다.

[단계별 알고리즘 해설](https://github.com/rjw136-lab/disaster_recovery_ws/blob/v5.5.0/docs/ALGORITHM_STAGES.md) · [최신 Phase 5.5](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0)
