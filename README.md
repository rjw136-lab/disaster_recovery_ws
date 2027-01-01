# Baseline · 경유점 역추종과 반응형 회피

탐사 중 기록한 경유점을 역순으로 따라간다. 장애물 근처에서 TD3 정책으로 국소 회피를 수행한다.

## 보존 기준

- 2026-11-13의 개발본 `ce516fdc0d45fb33fbdd9a5112ea90d64ff8dc82`에서 ROS 패키지와 실행 스크립트를 추출했다. 해당 단계의 복귀 알고리즘 원문을 유지했다.
- 기체별 주소와 개인 저장 경로는 예시 값으로 교체했다. 변경 파일은 ‘scripts/host/start.py’, ‘scripts/rpi/aruco_detector.py’, ‘scripts/rpi/start.py’이다.
- 실행 전 장치 주소, 설치 경로, 모델 및 장착 방향을 확인해야 한다. 대용량 실험 자료와 개별 기체 설정은 포함하지 않는다.
- 과거 단계의 연구용 코드다. 이번 공개 과정에서 실기 주행 및 단계별 성능 비교를 다시 수행하지 않았다.

[단계별 알고리즘 해설](https://github.com/rjw136-lab/disaster_recovery_ws/blob/v5.5.0/docs/ALGORITHM_STAGES.md) · [최신 Phase 5.5](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0)
