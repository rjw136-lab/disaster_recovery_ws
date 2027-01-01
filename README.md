# TurtleBot3 재난 탐사와 자율 복귀

통신이 끊기면 TurtleBot3가 탐사 중 기록한 경로와 센서 관측을 이용해 출발점으로 복귀하는 ROS 2 기반 시스템이다.

## 버전별 알고리즘

| 버전 | 주요 알고리즘 | 복귀 과정에서의 역할 |
|---|---|---|
| [Baseline](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v0.1.0) | Pure Pursuit · TD3 | 경유점을 역순으로 추종하고 TD3 강화학습 정책으로 주변 장애물을 회피한다. |
| [Phase 1](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v1.0.0) | 점유 격자 기반 A\* 경로 계획 | 라이다로 갱신한 국소 점유 격자에서 다음 경유점까지 우회 경로를 탐색한다. |
| [Phase 2](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v2.0.0) | 경로 추종 제어와 강화학습 정책의 가중 결합 | 장애물과의 거리에 따라 두 제어기가 산출한 속도 명령의 가중치를 조절한다. |
| [Phase 3](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v3.0.0) | 3채널 격자 표현과 잔차 정책 학습 | 점유 정보에 저상 장애물과 위험 구역 정보를 추가해 기존 정책의 출력을 보정한다. |
| [Phase 4](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v4.0.0) | 동적 장애물 궤적 예측과 제어 장벽 함수(CBF) | 이동 장애물의 위치를 예측하고 충돌 회피 제약에 따라 속도 명령을 보정한다. |
| [Phase 5](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.0.0) | 안전 구간 경로 계획(SIPP)과 라이다 스캔 정합 | 통과 경로와 시점을 함께 계획하고 탐사 시 저장한 스캔과 현재 스캔을 정합해 위치와 방향을 추정한다. |
| [**Phase 5.5**](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0) | 단안 카메라 기반 지면 역투영과 저상 장애물 추적 | 영상에서 물체와 지면의 접점을 이용해 거리를 추정하고, 일시적으로 가려진 장애물의 상대 위치를 주행계로 갱신한다. |

[웹 관제와 3D 재구성](docs/WEB_VIEW.md) · [AI 모델 다운로드 및 설치](docs/WEB_VIEW.md#ai-화면에-필요한-모델) · [카메라 보정과 CBF 설정](docs/FRONT_DRIVE.md) · [운용 지침](docs/OPERATION_GUIDE.md) · [알고리즘 비교 실험](docs/ALGORITHM_STAGES.md) · [연구 내용](RESEARCH.md)
