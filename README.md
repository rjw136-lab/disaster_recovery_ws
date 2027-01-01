# TurtleBot3 재난 탐사와 자율 복귀

![TurtleBot3 재난 탐사 로봇 콘셉트 렌더링](docs/images/disaster_recovery_banner_latest.png)

**[Phase 5.5 다운로드](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0)** · [전체 릴리즈](https://github.com/rjw136-lab/disaster_recovery_ws/releases) · [운용 지침](docs/OPERATION_GUIDE.md) · [연구 내용](RESEARCH.md) · [실험 기록](README_DETAILED.md)

TurtleBot3 Burger로 건물 내부를 원격 탐사하는 ROS 2 프로젝트다. 조종자는 웹에서 카메라 영상과 지도를 보며 로봇을 움직인다. 통신이 끊기면 로봇의 Raspberry Pi가 지나온 경로를 따라 출발점으로 복귀를 시도한다.

**Phase 5.5**는 구동 바퀴 쪽을 전방으로 쓰는 기체에 맞춰 카메라 위치를 보정했다. 라이다 빔 아래에 있는 상자는 카메라로 앞면과 바닥이 만나는 위치를 추정한다. 제동 중 상자가 화면에서 사라져도 최근 관측과 바퀴 이동량을 이용해 우회할 공간을 판단한다.

## 탐사에서 복귀까지

| 단계 | 로봇의 동작 |
|---|---|
| 탐사 | 지나온 경유점과 라이다 스캔을 기록한다. 관제 PC는 지도에 이동 궤적과 사진을 표시한다. |
| 위치 추정 | 경로 측위를 켜면 현재 스캔을 탐사 때 저장한 스캔과 맞춰 누적된 위치·방향 오차를 보정한다. |
| 우회 | A\*로 막힌 경로를 다시 찾는다. 움직이는 장애물이 있으면 안전 구간 경로 계획(SIPP)으로 지나갈 경로와 시점을 함께 정한다. |
| 구동 | 제어 장벽 함수(CBF) 필터가 주변 장애물과의 간격을 고려해 바퀴에 보낼 속도 명령을 조정한다. |

경로 측위는 기본값이 꺼져 있다. 복귀 제어기의 `enable_route_localizer`를 `true`로 설정하면 사용할 수 있다. [단계별 알고리즘과 설정](docs/ALGORITHM_STAGES.md)

## 웹 관제와 실물 기체

![지도, 카메라, 센서 상태와 조종 버튼을 보여 주는 웹 관제 화면 예시](docs/images/web_hud_demo.png)

*웹 관제 화면 예시다. 상단 배너는 외장 콘셉트 렌더링이다.*

| 구성 | 역할 |
|---|---|
| [TurtleBot3 · Raspberry Pi 4](src/disaster_recovery/disaster_recovery/recovery_controller.py) | 라이다·카메라·주행계 처리, 장애물 인식, 복귀 판단과 모터 명령 생성 |
| [관제 PC · WSL](scripts/host/start.py) | ROS 2 연결, 지도 작성, 웹 조종과 영상 전송 |
| [GPU 서버 · V100](scripts/server/drive_scene.py) | 여러 시점의 깊이 영상과 로봇 자세, 라이다 반사점을 결합해 3D 장면 생성 |

라이다 수신이 끊겨도 카메라와 시각이 맞는 주행계가 있으면 3D 장면을 계속 갱신할 수 있다. **자동 복귀에는 유효한 라이다 스캔이 필요하다.** AI 장면과 맵 사진은 각각 초기화할 수 있고, 두 경우 모두 라이다 지도와 궤적은 남는다.

### 전륜 기체의 센서 배치

실험 기체는 카메라가 구동 바퀴 쪽을 향한다. 바퀴 축의 중앙을 바닥에 투영한 점을 원점으로 삼았다.

| 센서 | 앞뒤 | 좌우 | 바닥 기준 높이 |
|---|---:|---:|---:|
| 카메라 광학 중심 | 앞 29 mm | 왼쪽 9 mm | 117 mm |
| 라이다 중심 | 뒤 32 mm | 중앙 | — |

기체마다 장착 방향이 다를 수 있다. 저장소의 기본 설정과 실험 기체의 차이는 [전륜 조립·보정](docs/FRONT_DRIVE.md)에 정리했다.

## 버전별 다운로드

버전 링크에서 소스 ZIP과 검증용 `SHA256SUMS`를 받을 수 있다.

| 버전 | 주요 변경 |
|---|---|
| [**Phase 5.5**](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0) | 전륜 카메라 보정, 저상 장애물 위치 추정과 제동 후 재접근 개선 |
| [Phase 5](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.0.0) | SIPP와 라이다 스캔 기반 경로 측위 |
| [Phase 4](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v4.0.0) | 동적 장애물 추적·예측과 CBF 안전 필터 |
| [Phase 3](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v3.0.0) | 낮은 장애물, 사람, 가스 정보를 담은 의미 지도 |
| [Phase 2](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v2.0.0) | A\* 경로 계획과 강화학습 정책의 명령 결합 |
| [Phase 1](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v1.0.0) | 지역 격자 지도에서 A\*로 우회 경로 탐색 |
| [Baseline](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v0.1.0) | 경유점 역추종과 직접 구현·학습한 TD3 국소 회피 정책 |

## 모의 복귀 성능

15개 환경에서 탐사 주행 45개를 기록하고 각 주행에 잔해를 네 번씩 다르게 배치했다. 아래는 **같은 시뮬레이터에서 단계별 기능을 바꿔** 각 구성에 동일한 180개 배치를 적용한 결과다. 공개한 과거 ZIP별 성적이나 실물 주행 성공률과는 구분해야 한다.

| 구성 | 접촉 없이 도착 | 도착률 | 접촉 | 잘못된 도착 선언 | 시간 초과 |
|---|---:|---:|---:|---:|---:|
| Baseline | 44 | `██░░░░░░░░` 24.4% | 120 | 16 | 0 |
| Phase 1 | 128 | `███████░░░` 71.1% | 32 | 15 | 5 |
| Phase 2 | 127 | `███████░░░` 70.6% | 37 | 15 | 1 |
| Phase 3 | 127 | `███████░░░` 70.6% | 37 | 15 | 1 |
| Phase 4 | 134 | `███████░░░` 74.4% | 19 | 15 | 12 |
| SIPP · 기존 위치 보정 | 146 | `████████░░` 81.1% | 10 | 15 | 9 |
| Phase 5 · 경로 측위 | 169 | `█████████░` 93.9% | 5 | 0 | 6 |

출발점에서 25 cm 넘게 떨어진 곳에서 도착을 선언하면 잘못된 도착으로 집계했다. SIPP에 경로 측위를 적용했을 때 이런 사례가 15건에서 0건으로 줄었다. [시험 설계와 전체 결과](docs/ALGORITHM_STAGES.md)

<details>
<summary>연속 위치 보정을 켰을 때와 껐을 때의 궤적 4개 보기</summary>

아래 그림은 연속 위치 보정의 효과를 따로 살펴본 사례다. 보라색은 보정을 끈 경로, 초록색은 켠 경로다. 무너진 건물과 미끄러운 통로에서는 보정을 켜야 도착했고, 기둥이 오가는 좁은 통로에서는 오히려 실패했다.

![경로 위치 보정 방식에 따른 복귀 궤적 비교](docs/images/results/correction_on_off_routes.png)

</details>

**Phase 5.5 저상 장애물 시험**은 별도로 진행했다. 높이 3 cm 상자 진입과 빈 통로를 포함한 모의 평가 320건에서 317건은 복귀했고 3건은 상자에 접촉했다. 세 접촉 모두 진입 속도 0.17 m/s 조건에서 발생했다. [접촉 사례와 보완 전후 비교](docs/LOW_BOX.md)

## 설치와 실행

### 1. 빌드

Ubuntu 22.04, ROS 2 Humble, C/C++ 컴파일러와 [필수 패키지](README_DETAILED.md#run-guide)를 준비한다. 관제 PC와 Raspberry Pi에서 각각 실행한다.

```bash
git clone --branch main https://github.com/rjw136-lab/disaster_recovery_ws.git "$HOME/disaster_recovery_ws"
cd "$HOME/disaster_recovery_ws"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select disaster_recovery
source install/setup.bash
```

### 2. 로봇 없이 모의 복귀 실행

관제 PC에서 아래 명령을 실행하면 움직이는 장애물이 있는 통로에서 한 번 복귀하고 결과를 JSON으로 저장한다.

```bash
(
  export TURTLEBOT3_MODEL=burger ROS_LOCALHOST_ONLY=1
  out_dir="$(mktemp -d)"
  python3 scripts/host/ab_disaster_benchmark.py \
    --scenario dynamic_crossfire_alley --trials 1 \
    --proposed-strategy phase4 --proposed-only \
    --controller-param enable_route_localizer:=true --out-dir "$out_dir" &&
  echo "$out_dir"
)
```

### 3. 웹 관제 시작

[기체 설정](docs/FRONT_DRIVE.md)과 [네트워크·SSH 연결](docs/OPERATION_GUIDE.md)을 먼저 확인한다. 저상 상자 검출용 모델은 별도로 준비해야 한다. 아래 시작 명령은 실제 로봇 노드도 실행한다.

```bash
export TB3_LAN_IP="192.0.2.2"  # 로봇의 실제 IP로 변경
export TB3_ROBOT_USER="lab"    # 로봇의 SSH 계정으로 변경
python3 scripts/host/start.py --net lan --web
```

관제 PC에서 [localhost:8080](http://localhost:8080)을 연다. `WASD`로 수동 조종하고 `H`로 복귀를 요청한다. **자동 복귀 중에는 수동 조종용 스페이스바로 정지할 수 없다.** 복귀 해제와 종료 절차는 [운용 지침](docs/OPERATION_GUIDE.md)을 따른다.

```bash
python3 scripts/host/start.py --net lan --status
python3 scripts/host/start.py --net lan --stop
```

[통합 검증 기록](docs/INTEGRATION.md) · [전체 실험 기록](README_DETAILED.md) · [라이선스](LICENSE)
