# 운용 지침서

통신 단절 시 자율 복귀하는 TurtleBot3 시스템의 설치, 실행, 종료, 설정 방법을 정리한다. 제안 기법과 실험 결과는 [README.md](../README.md), 개발 과정과 전체 실험 기록은 [README_DETAILED.md](../README_DETAILED.md)에 있다. 기능의 활성화 상태와 설정값은 2026년 12월 26일에 로봇에 설치한 판(`67d85b2`)을 `start_all.sh`로 실행한 경우를 기준으로 한다.

> [!WARNING]
> 바퀴가 움직인다. 처음에는 바퀴를 지면에서 띄운 상태로 시험하고, 바닥에서는 로봇 옆에 사람이 있어야 한다. **SSH 연결을 끊거나 창을 닫아도 로봇은 멈추지 않는다.** 로봇에는 물리적인 비상 정지 버튼이 없으며, Raspberry Pi 전체가 정지하거나 전원이 차단된 경우는 시험하지 않았다.

**목차** [1. 기능별 활성화 상태](#features) · [2. 동작 절차](#procedure) · [3. 하드웨어 구성](#hardware) · [4. 설정값](#parameters) · [5. 설치](#install) · [6. 모의실험](#simulation) · [7. 로봇 실행](#robot-start) · [8. 로봇 종료](#robot-stop) · [9. 관제 기능](#monitoring) · [10. 자동 시험](#tests) · [11. 확인된 동작과 제한 사항](#limits)

<a id="features"></a>

## 1. 기능별 활성화 상태

|구분|기능|동작|로봇|
|:-|:-|:-|:-:|
|복귀|통신 감시|주행계와 관제 PC의 첫 연결 신호를 수신한 이후, 연결 신호가 3 s 넘게 없으면 복귀를 시작한다.|활성|
||경유점 기록|0.30 m 이동할 때마다, 또는 방향이 25° 이상 변하고 0.12 m 이상 이동하면 위치와 LiDAR 스캔을 저장한다.|활성|
||A\* 경로 계획|다음 경유점까지 장애물을 우회하는 경로를 탐색한다.|활성|
||동적 장애물 예측|이동 장애물의 위치를 예측하고, 안전 구간 경로 계획(SIPP)으로 지나갈 경로와 시점을 정한다. 코드에서는 예측을 IMM으로 표기한다.|활성|
||강화학습 정책|경로 계획기의 속도 명령을 보완한다.|활성|
||경유점 위치 보정(2D ICP)|경유점과 출발점 근처에서 위치를 보정한다. 아래의 경로 기준 위치 추정을 켜면 사용하지 않는다.|활성|
||연속 위치 보정(2D ICP)|이동 중 계속 위치를 보정한다.|**비활성** (바닥 비교 실험 이후 결정)|
||경로 기준 위치 추정|복귀 중의 스캔을 탐사 중에 0.25 m 이상의 간격으로 저장한 스캔에 맞추어 위치를 구한다. 위치를 잃으면 이동하면서도 다시 찾고, 경로에서 벗어난 징후가 있는 상태로 5 m를 이동하면 정지한다. 출발점이 확인되어야 도착으로 판정한다.|**비활성** (로봇에 설치하기 전)|
||마커 도킹(ArUco)|출발점의 마커를 이용하여 정밀 정차한다.|**비활성** (마커 미설치)|
|인식|온보드 YOLO|통신이 단절되면 로봇에서 저상 장애물과 사람을 검출한다.|활성|
||기존 YOLO 저상 장애물의 A\* 비용 반영|비활성 상태에서는 검출 결과를 강화학습 정책과 CBF에만 사용한다.|**비활성**|
||[Pi 저상 상자 검출](LOW_BOX.md)|일반 YOLO와 별개로 사진에서 상자 앞면을 찾고 자동복귀의 지역 경로와 제동에 반영한다.|주 모델 설치 시 사용. 근접 보조 모델은 별도 확인|
||가스 감지|MQ-2 센서값이 기준을 넘으면 복귀를 시작한다.|**센서 무응답**|
|안전|CBF|복귀 중 장애물에 접근하는 속도 명령을 수정한다.|활성|
||강건 CBF|명령 지연 중의 이동 거리까지 고려하여 명령을 제한한다.|**비활성** (모의실험에서 성공 횟수 감소)|
||정지 감시|이동 명령 이후 1.2 s 동안 새로운 명령이 없으면 정지 명령을 발행한다.|활성|
||센서 두절 정지|복귀 중 LiDAR 스캔이나 주행계가 0.5 s 넘게 없으면 정지한다.|활성|
||조종 명령 두절 정지|원격 조종 중 명령이 1 s 넘게 없으면 정지한다.|활성|
||LiDAR 자동 복구|시작할 때 스캔이 없으면 USB 전원을 재인가한다.|활성|
|기록|송신 차단|통신이 단절되면 영상과 음성의 무선 송신을 중단한다.|활성|
||블랙박스|단절 이후의 영상, 위치, 속도, 최소 LiDAR 거리, 가스 값을 SD 카드에 저장한다.|활성|

동적 장애물 예측, CBF, 의미 지도를 사용하는 강화학습 정책은 `start_all.sh`가 전달하는 `enable_phase4:=true`로 켜진다. 설정 파일만 적용하여 제어 노드를 직접 실행하면 꺼진 상태이다.

**원격 조종 중에는 CBF와 센서 두절 정지가 작동하지 않으므로** 조종자가 직접 장애물을 피해야 한다.

<a id="procedure"></a>

## 2. 동작 절차

1. 원격 조종 중 경유점의 위치와 LiDAR 스캔을 저장한다.
2. 연결 신호가 3 s 넘게 없으면 정지하고, 송신 차단과 블랙박스 기록을 시작한다.
3. 최근 경유점부터 역순으로 추종한다. 출발점에 더 가까운 경유점으로 바로 이동할 수 있으면 중간 경유점을 생략한다.
4. 100 ms마다 속도 명령을 계산하고, CBF를 거친 명령만 구동부로 보낸다.
5. 로봇이 추정한 위치가 출발점의 0.12 m 이내이면 정지하고 복귀를 종료한다.
6. 복귀 중 연결 신호가 1.2 s를 넘게 이어지면 조종권을 반환한다. 가스 감지로 시작한 복귀는 통신이 회복되어도 계속한다.

<a id="hardware"></a>

## 3. 하드웨어 구성

|부품|사양|
|:-|:-|
|로봇|TurtleBot3 Burger, OpenCR 1.0|
|탑재 컴퓨터|Raspberry Pi 4B 4 GB, Ubuntu 22.04, ROS 2 Humble|
|LiDAR|LDS-01, 5 Hz|
|카메라|Raspberry Pi Camera V2(IMX219), 640 × 480, 호스트 전송 15 FPS(Tailscale 사용 시 10 FPS), 상자 모델 사용 시 Pi 내부 20 FPS, 90° 회전 장착|
|마이크|USB 오디오(AB13X)|
|가스 센서|MQ-2, ADS1115. 결선하기 전에 [입력 전압 주의 사항](../README_DETAILED.md#gas-circuit)을 확인해야 한다.|
|관제 PC|Intel i7-8700, GTX 1050 Ti 4 GB, Windows 11의 WSL2|
|학습 서버|NVIDIA Tesla V100 32 GB|

<a id="parameters"></a>

## 4. 설정값

로봇의 설정은 [`recovery_params_real.yaml`](../src/disaster_recovery/config/recovery_params_real.yaml)에서 변경한다. 속도 한계는 복귀 중에만 적용되며, 웹 관제 화면으로 조종할 때의 최고 속도는 0.22 m/s이다.

|항목|값|매개변수|
|:-|-:|:-|
|통신 단절 판정 시간|3.0 s|`heartbeat_timeout_sec`|
|복귀 중 최고 선속도|0.18 m/s|`linear_speed_max`|
|바퀴의 최고 속도|0.21 m/s|`wheel_speed_max`|
|복귀 중 최고 각속도|0.55 rad/s|`angular_speed_max`|
|도착 판정 거리|0.12 m|`waypoint_reach_radius_m`|
|제어 주기당 A\* 확장 격자 수|2,000|`astar_max_expansions_per_tick`|
|가스 기준값|0.40 (농도가 아닌 상대값)|`gas_threshold`|
|연속 위치 보정, 탐사 중|비활성|`enable_pre_disconnect_scan_matching`|
|연속 위치 보정, 복귀 중|비활성|`enable_return_keyframe_scan_matching`|
|경로 기준 위치 추정|비활성|`enable_route_localizer`|
|저상 장애물의 A\* 비용 반영|비활성|`enable_semantic_astar_cost`|
|마커 도킹|비활성|`use_aruco_docking`|

연속 위치 보정과 경로 기준 위치 추정의 매개변수는 설정 파일에 없으며 코드의 기본값이 비활성이다. 바퀴의 최고 속도를 넘는 명령은 회전을 유지하도록 선속도를 줄인다.

<a id="install"></a>

## 5. 설치

Ubuntu 22.04와 ROS 2 Humble이 필요하다. 관제 PC와 로봇에서 같은 순서로 설치한다.

```bash
git clone --branch integration/tb3-web-lidar-20261231 https://github.com/rjw136-lab/disaster_recovery_ws.git "$HOME/disaster_recovery_ws"
cd "$HOME/disaster_recovery_ws"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select disaster_recovery
source install/setup.bash
```

빌드할 때 A\* 탐색, 안전 구간 계산, 위치 추정의 반복 계산을 C로 컴파일하므로 C 컴파일러가 필요하다. 위치 추정은 C로 계산할 수 없으면 Python으로 같은 결과를 계산하지만, Raspberry Pi 4에서는 제어 주기 100 ms를 넘는 경우가 있다. 코드를 갱신한 뒤에는 로봇에서 다시 빌드한다.

필요한 패키지, 로봇의 네트워크 설정, LiDAR 자동 복구에 필요한 권한은 [상세 기록 §5.2](../README_DETAILED.md#run-guide)에 따라 준비한다. 로봇의 저장 공간이 부족하면 다음과 같이 필요한 코드만 내려받는다.

```bash
git clone --filter=blob:none --no-checkout https://github.com/rjw136-lab/disaster_recovery_ws.git "$HOME/disaster_recovery_ws"
cd "$HOME/disaster_recovery_ws"
git sparse-checkout set --no-cone '/.gitignore' '/src/' '!/src/disaster_recovery/test/' '/scripts/rpi/'
git checkout main
```

<a id="simulation"></a>

## 6. 모의실험

복귀는 벤치마크 도구로 실행한다. 다음은 한 환경에서 제안 기법으로 1회 복귀하는 예이다. `enable_route_localizer`를 지정하지 않으면 기존 위치 보정을 사용한다. 화면은 표시되지 않으며 결과는 `--out-dir`로 지정한 폴더에 JSON으로 저장된다.

```bash
export TURTLEBOT3_MODEL=burger ROS_LOCALHOST_ONLY=1
python3 scripts/host/ab_disaster_benchmark.py --scenario dynamic_crossfire_alley --trials 1 \
  --proposed-strategy phase4 --proposed-only --controller-param enable_route_localizer:=true \
  --out-dir "$(mktemp -d)"
```

`--scenario`에는 `collapsed`(붕괴 건물), `house`(주택), `tunnel`(터널), `slip_chicane`(저마찰 굴절 통로), `u_pocket_trap`(U자형 막다른 통로) 등을 지정하며, `all15`를 지정하면 15개 환경을 모두 실행한다.

키보드로 직접 조종하려면 `sim.py`를 사용한다.

```bash
python3 scripts/host/sim.py            # 붕괴 건물
python3 scripts/host/sim.py --house    # --tunnel, --maze도 지정할 수 있다
python3 scripts/host/sim.py --stop     # 종료
```

|키|동작|
|:-:|:-|
|`W` `A` `S` `D`|이동|
|`Space`|정지|
|`H`|연결 신호를 중단하여 복귀 시작|
|`O`|지나온 경로에 잔해 투하|

> [!NOTE]
> `sim.py`는 제안 기법이 아니라 [README 2.3.2절](../README.md#exp-return)의 기준 방식(Baseline)으로 복귀한다. 저장소가 `$HOME/disaster_recovery_ws`에 있다고 가정하므로 위치가 다르면 파일 안의 경로를 수정해야 한다. 시작과 종료 시 같은 컴퓨터의 Gazebo와 복귀 제어 노드를 모두 강제로 종료하므로 다른 실험을 실행하는 동안에는 사용하지 않는다.

<a id="robot-start"></a>

## 7. 로봇 실행

> **전륜 기체는 실행 전 [장착 기준과 구동 패치](FRONT_DRIVE.md)를 확인하라.** 이 문서의 역사적 시험값은 원래 장착 상태를 기준으로 한다. 라이다 수신이 중단된 상태에서는 자동 복귀를 검증하지 않았다.

### 7.1 관제 PC에서 실행

[시작 스크립트](../scripts/host/start.py)는 로봇 주소를 환경변수 또는 실행 인수에서 읽는다. 관제 PC의 셸에서 사용하는 연결 방식의 주소를 설정한 뒤 실행한다.

|설정|값과 우선순위|
|:-|:-|
|`TB3_LAN_IP`|같은 공유기에 연결된 로봇의 주소다. 시작할 때 `--net lan`으로 이 주소를 선택한다.|
|`TB3_TAILSCALE_IP`|로봇의 Tailscale IPv4 주소다. 시작할 때 `--net tailscale`로 이 주소를 선택한다.|
|`--robot-ip`|이번 명령에서 사용할 주소다. `--net`과 환경변수보다 우선한다.|
|`TB3_ROBOT_USER`|로봇의 SSH 계정이다. 지정하지 않으면 관제 PC의 현재 사용자 이름을 쓰며, `--robot-user`로 바꿀 수 있다.|

실물 로봇과 함께 시작하려면 주소를 하나 이상 지정해야 한다. `--net`을 쓰면 해당 환경변수에 주소가 필요하다. 주소를 직접 넘길 때는 시작, 상태 확인, 종료 명령에 모두 같은 `--robot-ip`를 붙인다. 다음 명령은 환경변수를 설정한 경우다.

```bash
python3 scripts/host/start.py --web      # 로봇, YOLO, 지도, 웹 관제 화면 시작
python3 scripts/host/start.py            # 웹 화면 대신 RViz2와 키보드 조종기로 시작
python3 scripts/host/start.py --status   # 상태 확인
```

시작할 때 `--net`과 `--robot-ip`를 모두 생략하면 터미널에 설정한 주소 목록과 응답 여부가 표시된다. 상태 확인과 종료는 선택 화면 없이 `--robot-ip`로 지정한 주소를 확인한다. 생략하면 LAN과 Tailscale 순서로 처음 응답하는 주소를 사용한다. 두 주소가 서로 다른 로봇을 가리키는 경우에는 대상 주소를 직접 지정하라.

|연결 방식|사용 조건|호스트로 전송하는 영상|
|:-|:-|:-|
|일반 SSH (`lan`)|관제 PC와 로봇이 같은 공유기에 연결된 경우|15 FPS|
|Tailscale (`tailscale`)|서로 다른 네트워크에 있는 경우|10 FPS, 전송량을 줄이기 위해 화질을 낮춤|

`start.py`도 저장소가 `$HOME/disaster_recovery_ws`에 있다고 가정한다. 저장소의 위치가 다르면 파일 앞부분의 값을 수정하고, 로봇의 주소가 다르면 `--robot-ip`로 지정한다.

### 7.2 로봇에서 직접 실행

```bash
cd ~/disaster_recovery_ws
ROS_TAILSCALE=1 bash scripts/rpi/start_all.sh    # Tailscale을 사용하지 않으면 ROS_TAILSCALE=1을 생략한다
```

- `ROS_TAILSCALE=1`을 사용하려면 로봇에 Tailscale용 통신 설정 파일 `~/ros_tailscale.sh`가 있어야 한다. 이 파일은 저장소에 포함하지 않았다.
- 온보드 YOLO는 `--onboard-yolo <폴더>`, 환경변수 `ONBOARD_YOLO_MODEL_DIR`, `~/models/v3_last_ncnn_model`의 순서로 모델을 찾아 활성화된다. `--no-onboard-yolo`를 지정하면 사용하지 않는다. 준비 방법은 [상세 기록 §7.8](../README_DETAILED.md#yolo-audit)에 있다.
- 실험 옵션 `--onboard-yolo-native`는 이미 활성화한 온보드 YOLO에만 적용한다. 기본값은 꺼짐이다. [416 입력 변환](../src/disaster_recovery/disaster_recovery/onboard_yolo_runtime.py)에 C++ 확장을 선택하고 검출기 프로세스에만 `OMP_WAIT_POLICY=PASSIVE`를 지정한다. 확장을 불러오지 못하거나 시작 시 변환 검사를 통과하지 못하면 경고를 내고 NumPy로 처리한다. 이때도 PASSIVE는 유지된다. 기존 설정으로 실행하려면 옵션을 빼고 다시 시작한다. 실차 주행용 검증은 완료되지 않았다.
- [온보드 설정](../src/disaster_recovery/config/onboard_yolo_params.yaml)의 `deadline_dispatch`는 독립된 실험 옵션이다. 기본값 `false`에서는 100 ms 주기로 결과를 확인한다. 비구동 시험에서 `true`로 설정하면 작업 완료 알림으로 결과를 회수하고 다음 배정 시각에 타이머를 깨운다. 100 ms 주기의 하트비트와 온도 확인 루프는 유지한다. `--onboard-yolo-native`만으로는 이 설정이 바뀌지 않는다.

<a id="robot-stop"></a>

## 8. 로봇 종료

관제 PC에서 다음 명령으로 로봇과 관제 PC의 프로그램을 종료하고, 종료되었는지 확인한다.

```bash
python3 scripts/host/start.py --stop
```

> [!WARNING]
> "로봇과 PC가 모두 꺼진 것을 확인했습니다"가 표시되어야 종료된 것이다. "로봇이 아직 켜져 있을 수 있습니다"가 표시되면 로봇에 접근하거나 로봇을 들기 전에 로봇에서 아래의 종료 스크립트를 직접 실행하고, 바퀴가 정지하였는지 눈으로 확인한다.

```bash
bash ~/disaster_recovery_ws/scripts/rpi/stop_all.sh
```

- 켜져 있는 로봇은 관제 PC의 연결 신호가 끊기고 3 s 뒤 스스로 복귀를 시작한다. 따라서 로봇이 응답하지만 종료를 확인하지 못한 경우 `--stop`은 관제 PC의 프로그램을 의도적으로 종료하지 않는다. 로봇을 직접 종료한 뒤 `--stop`을 다시 실행한다.
- 관제 PC가 로봇에 SSH로 접속할 수 있어야 원격으로 종료할 수 있다. Tailscale은 로그인 승인이 만료될 수 있으므로, 주행 직전에 `ssh lab@<로봇 주소>`로 추가 승인 없이 접속되는지 확인한다.
- 로봇에서 `start_all.sh`를 직접 실행한 경우, 실행한 창에서 `Ctrl+C`를 눌러도 같은 종료 절차가 수행된다.
- 로봇의 ROS 로그는 주행 중 메모리에 저장되고, 위의 종료 절차에서 SD 카드의 `~/.ros/log`로 옮겨진다. 종료를 확인하기 전에 전원을 끄면 그 주행의 로그가 사라진다. "로그를 SD 카드로 다 옮기지 못했습니다"가 표시되면 전원을 끄기 전에 함께 표시된 폴더를 복사한다. 블랙박스의 영상과 주행 기록은 처음부터 SD 카드에 저장된다.

<a id="monitoring"></a>

## 9. 관제 기능

[현재 관제 화면과 C++ 전송](INTEGRATION.md)을 참고하라. AI 장면과 맵 사진을 따로 초기화할 수 있다. 두 동작 모두 라이다 지도와 이동 궤적을 유지한다.

웹의 `H`는 관제 PC가 보내는 하트비트를 끊어 복귀를 요청한다. `응답 대기`, `명령 미수신`, `정지 명령`을 구분해서 확인하라. 화면에 표시한 선속도와 각속도는 속도 명령이다. 실제 이동 여부는 주행계와 현장에서 확인한다.

자동 복귀 중에는 수동 조종용 `Space` 정지 명령이 모터에 전달되지 않는다. 통신 단절로 요청한 복귀에서 수동 조종으로 돌아가려면 `H`를 다시 눌러 하트비트를 재개하고 수동 조종 표시가 뜬 뒤 `WASD`를 새로 누른다. 가스 경보로 시작한 복귀는 하트비트를 재개해도 계속된다.

|기능|내용|구현|
|:-|:-|:-|
|관제 PC YOLO|통신이 유지되는 동안 장애물과 사람을 검출하여 지도에 표시하고, 단절 이후에 사용할 수 있도록 로봇에 전달한다.|[`host_ai_pipeline.py`](../src/disaster_recovery/disaster_recovery/host_ai_pipeline.py), [`semantic_map_node.py`](../src/disaster_recovery/disaster_recovery/semantic_map_node.py)|
|구조 요청 음성 인식|로봇 마이크의 음성을 Faster-Whisper로 문자로 변환하고 "도와주세요", "살려주세요" 등의 표현이 있으면 알린다.|[`host_ai_pipeline.py`](../src/disaster_recovery/disaster_recovery/host_ai_pipeline.py)|
|웹 관제 화면|지도, 영상, 센서 상태, 경보를 표시하고 조종 명령을 전송한다. 버튼을 누르는 동안에만 이동하며, 화면의 연결이 끊기면 정지를 요청한다.|[`web_telemetry_node.py`](../src/disaster_recovery/disaster_recovery/web_telemetry_node.py)|

`--web`으로 시작하였다면 관제 PC의 브라우저에서 `http://localhost:8080`을 연다. 이미 실행 중인 로봇에 대해 웹 관제 화면만 시작하려면 다음 명령을 사용한다.

```bash
ros2 run disaster_recovery web_telemetry_node
```

<p align="center">
  <img src="images/web_hud_demo.png" width="92%" alt="웹 관제 화면의 시연용 예시"><br/>
  웹 관제 화면. 로봇 없이 표시한 시연용 데이터이며, 화면의 수치는 측정값이 아니다.
</p>

블랙박스 기록은 로봇의 `~/blackbox_logs`에 저장된다. 관제 PC로 복사한 뒤 [`blackbox_to_mp4.py`](../scripts/host/blackbox_to_mp4.py)로 시각이 표시된 MP4를 만든다.

<a id="tests"></a>

## 10. 자동 시험

ROS 2가 설치된 환경의 저장소 최상위 폴더에서 실행한다. 커밋 `752f2b8`에서 1,553개가 모두 통과하였다. A\* 탐색의 C 확장까지 빌드하면 가상 시계를 사용하는 시험 3개가 실패한다. 연산 시간을 측정하는 시험은 컴퓨터의 부하가 크면 실패할 수 있다.

```bash
PYTHONPATH=src/disaster_recovery:$PYTHONPATH pytest -q
```

<a id="limits"></a>

## 11. 확인된 동작과 제한 사항

다음은 바퀴를 지면에서 띄운 로봇에서 확인한 결과이다.

|상황|로봇의 동작|결과|
|:-|:-|:-|
|종료 신호로 제어 노드 종료|정지 명령을 발행하고 종료한다.|36회 모두 정지|
|주행 중 고장으로 속도 명령 두절|정지 감시 노드가 정지 명령을 발행한다.|15회 모두 1.37–1.46 s에 정지|
|스캔이 없는 상태에서 복귀 시작|정지한 상태로 첫 스캔을 기다린다.|속도 명령 152개가 모두 0|
|시작할 때 LiDAR 스캔 없음|USB 전원을 재인가한다.|25회 시작 중 6회 발생, 6회 모두 복구|
|관제 PC와의 SSH 연결 종료|로봇의 프로그램은 계속 실행된다.|모든 프로그램 유지|

다음 사항은 해결되지 않았거나 확인하지 않았다.

- 실제 바닥에서의 복귀 성공률과 위치 오차를 측정하지 않았다.
- LiDAR 빔 아래에 있는 물체는 스캔에서 빠질 수 있다. 상세 기록에 따르면 온보드 YOLO는 감아 둔 멀티탭을 9장 모두에서 검출하였으나(위치는 세 번 이상 관측한 뒤인 7장에서 발행) 무늬 없는 종이상자는 9장 모두에서 검출하지 못하였다. 바닥에 놓인 전선과 밀대의 검출 기록은 없다.
- 통합 실행 시 주 모델을 설치하면 [저상 상자 전용 노드](LOW_BOX.md)가 별도로 동작한다. `/low_box/status`에서 유효 FPS와 `near_model`을 확인한다. 근접 시 화면 아래가 잘리거나 바닥과 색이 같으면 놓칠 수 있다. 자동복귀에서만 동작하며 라이다 및 주행계가 필요하다. 실물 회피 성공률은 아직 측정하지 않았다.
- 통신 단절 이후 온보드 YOLO의 첫 검출까지 약 6 s가 걸렸다(시험판에서 측정). 탑재 컴퓨터의 온도가 76 °C를 넘으면 추론 주기의 상한을 2.5 Hz에서 1.5 Hz로 낮춘다.
- YOLO가 잘못 검출하여 저장한 물체는 시간이 지나도 삭제되지 않으므로 그 위치를 계속 회피한다.
- LiDAR 자동 복구는 시작할 때만 작동한다. 복귀 중 스캔이 중단되면 로봇은 정지한 상태로 남는다. 스캔이 중단되는 원인은 규명하지 못하였다.
- 로그를 SD 카드에 직접 저장하던 이전 방식에서는 카드에 다른 쓰기가 집중되면 제어기가 멈출 수 있었다. 부하를 일부러 준 기록 재생 9회 중 1회에서 0.55 s 멈추었고, 바퀴를 띄운 로봇의 60 s 복귀에서는 제어 간격이 최대 166 ms였다. 로그를 메모리에 저장하도록 수정한 뒤에는 시작과 종료만 확인하였고 주행하지 않았다([기록](2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-161)).
- 2026년 12월 27일의 시작 과정에서 탑재 컴퓨터의 전압 부족이 한 번 기록되었다. 원인은 규명하지 못하였다.
- 출발점에서의 방향은 복원하지 않는다.
- 송신 차단은 로봇의 상태 전환만 확인하였고 실제 무선 송신량은 측정하지 않았다.
- 가스 센서는 2026년 12월 23일과 27일의 점검에서 응답하지 않았으며 농도 보정도 수행하지 않았다.
- CBF는 위험한 속도 명령을 줄일 뿐 충돌을 배제하지 못한다.

## 12. 관련 문서

|문서|내용|
|:-|:-|
|[현장 시험 점검표](FIELD_TEST_CHECKLIST.md)|로봇을 바닥에서 움직이기 전의 점검 항목. 마커 도킹 항목은 현재 사용하지 않는다.|
|[회로와 보정](CIRCUIT_AND_CALIBRATION.md)|가스 센서 결선과 카메라 보정|
|[WSL 네트워크 설정](WSL_NETWORK_SETUP.md)|관제 PC와 로봇의 통신 설정|
|[문제 해결 기록](2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md)|개발 중 발생한 문제와 해결 과정|
