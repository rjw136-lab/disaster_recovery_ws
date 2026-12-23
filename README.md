# 🚨 Disaster Recovery TurtleBot3 Burger

> **일반판**은 수식과 실험 조건을 그대로 두고 용어와 문장 구조를 풀어 썼다. [상세판 `README_DETAILED.md`](README_DETAILED.md)과 같은 절 번호를 쓴다.
> 2026-12-07 이전 `CHANGELOG.md`와 트러블슈팅 기록의 `README.md` 절 번호는 상세판을 가리킨다.

<p align="center">
  <strong>통신 단절 환경에서의 실내 재난 탐사와 자율 복귀</strong><br>
  <em>(TurtleBot3 Burger · ROS 2 Humble · Kyungpook National University)</em>
</p>

<p align="center">
  <img src="https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros" alt="ROS 2">
  <img src="https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white" alt="Ubuntu">
  <img src="https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white" alt="Python">
  <img src="https://img.shields.io/badge/CUDA-GTX%201050%20Ti-76B900?logo=nvidia&logoColor=white" alt="CUDA">
  <img src="https://img.shields.io/badge/CUDA-Tesla%20V100%2032GB-76B900?logo=nvidia&logoColor=white" alt="CUDA V100">
  <img src="https://img.shields.io/badge/OpenCV-ArUco%20%2F%20solvePnP-5C3EE8?logo=opencv&logoColor=white" alt="OpenCV">
  <img src="https://img.shields.io/badge/YOLO-26n-00FFFF" alt="YOLO">
  <img src="https://img.shields.io/badge/Gazebo-11-orange" alt="Gazebo">
  <img src="https://img.shields.io/badge/License-Apache%202.0-blue" alt="License">
  <img src="https://img.shields.io/badge/Status-Prototype-orange" alt="Status">
</p>

<p align="center">
  <img src="docs/images/disaster_recovery_banner_latest.png" alt="Disaster Recovery TurtleBot3 Burger Hero Banner" width="100%">
</p>

---

TurtleBot3 Burger로 실내 재난 현장을 탐사하고, 관제 PC와의 통신이 끊기면 Raspberry Pi 4에서 복귀 경로와 속도를 계산하는 연구다. 목표는 얇은 장애물, 낮은 장애물, 탐사 뒤 새로 생긴 장애물을 피해 **출발 위치와 방향을 회복하는 것**이다. ArUco 표지를 보고 마지막 위치를 맞추는 도킹은 따로 평가한다.

### 2026-12-23 복귀 코드와 로봇 현황

2026-12-22–23에 바뀐 내용이다. 자세한 조건과 한계는 [§7.18](#return-20261223)에 있다. 그 앞의 절은 각 절에 적힌 날짜의 기록이다.

|구분|지금 상태|읽을 때 주의할 점|
|-|-|-|
|복귀 위치 보정|복귀 중에도 레이저 스캔을 맞춰 바퀴 미끄러짐을 고친다. 결함을 고치는 데 쓰지 않은 45개 시드에서 엄격 복귀가 **16 → 26건**으로 늘었다(p = 0.031).|시뮬레이션 결과다. 집 환경은 5 → 2건으로 나빠졌다. 바닥에서 비교하기 전이라 **기본값은 꺼짐**이다.|
|가변 Robust CBF|제어기에 연결하고 결함 4개를 고쳤다.|켜면 복귀 성공이 줄어든다. **기본값은 꺼짐**이다.|
|Pi 4B 계산 시간|탐색과 스캔 정합의 반복 계산을 C로 바꿨다. 실차 설정은 탐색을 한 주기 2,000칸으로 제한한다.|YOLO와 함께 돌리면 100 ms를 넘는 주기가 아직 조금 있다(736주기 중 3번).|
|멈춤과 복구|제어기가 강제로 끝나거나 스캔이 한 번도 없으면 바퀴를 멈춘다. 시작할 때 LiDAR 스캔이 없으면 USB 전원을 껐다 켠다.|주행 중에 LiDAR가 멈추면 로봇은 그 자리에 선 채 남는다.|
|로봇 설치|`337fd2e`를 위치 보정과 ArUco 도킹을 끈 채 설치하고, 바퀴를 띄워 확인했다.|**바닥에서 복귀 성능을 잰 적은 아직 없다.**|

### 2026-12-16 연구 현황

**자료 기준 시각은 2026-12-16 02:15 KST다.** 진행 중인 연구는 이때까지 기록한 상태로 구분했다.

|구분|확인한 결과|읽을 때 주의할 점|
|-|-|-|
|[저장소의 Phase 4][r1]|`main`의 문서 기준은 `0238ad4`, 제어 코드 기준은 `adc2b1c`다. 12월 11일에 원격 명령, 경유지, 학습 환경, 속도 필터를 교정했다.|[기존 Gazebo 평가][r2]의 <strong>126/150회(84.0%)</strong>는 이 교정 전의 성적이다.|
|[계측과 실험 하네스][r3]|과거에는 거리와 레이저 값으로 접촉을 추정했다. 확인용 장면의 실제 접촉 3건 중 2건을 찾아냈다.|같은 주행 조건을 만들고 접촉을 직접 기록하도록 시험 장치를 바꿨다. 이전 성공률을 새 판정에 대입할 수 없다.|
|[Stage 1–6 연구 후보][r4]·[R8 개발 시험][r5]|House와 Crossfire의 같은 탐사 이력을 전략별로 재생했다. Phase 4는 두 환경에서, Baseline은 House에서 엄격 복귀 조건을 통과했다.|Crossfire Baseline이 추정한 출발점까지의 거리는 0.093 m, 물리 엔진으로 잰 거리는 6.891 m였다. 환경마다 개발 시드 하나로 두 전략을 비교했다.|
|[R8 본실험][r6]|**12월 15일 21:12 KST에 내부 프로토콜을 고정하고 실행을 시작했다.** 15개 환경 × 10개 시드 × 5개 전략에 750슬롯을 배정했다.|초기 보고의 `FAIL`·`BLOCKED`·0회는 착수 전 상태다. 외부 사전등록은 하지 않았다. 전체 결과는 미확정이다.|
|[Pi 제어기](#r8-pi)·[온보드 YOLO][r7]|Pi 단독 재생 149주기의 최대 계산 시간은 76.621 ms였다. 별도 YOLO 동시 시험에서 100 ms를 넘긴 기록은 일반 재생 4/2,433회, 비상 기동 부하 23/298회였다.|구성 요소별로 빠르게 실행돼도 함께 실행할 때 기한을 넘길 수 있다. 실제 주행 중 성공률은 이 자료로 알 수 없다.|
|[Robust CBF][r8]·[독립 검산](#robust-pi)|센서가 다음 값을 보낼 때까지 필요한 간격을 식으로 구했다. 모든 조건을 지키는 명령이 있는지 확인하고 Pi에서 계산 시간을 쟀다.|기존 R8 기록 252행의 실물 안전 판정은 모두 `UNKNOWN`이다. 제어기에 기본 적용하지 않았다.|
|[후속 Soft CBF 후보][r9]·[수치·환경 교차 검증][r10]|Pi 코어를 나눠 YOLO와 제어기를 함께 실행했다. 예정 시각부터 반환까지 100 ms를 넘긴 주기는 일반 재생에서 dev4·dev6 모두 0/811회, 비상 기동에서 각각 10/149회·0/149회였다.|조건별로 한 번씩 기록했다. 비상 기동 39주기에서 명령이 달랐다. 실차 검증은 남아 있다.|

**어느 코드를 읽어야 하는가.** 2026-12-15에 확인한 GitHub `main`은 `3793862`다. 이 문서가 설명하는 로컬 `main`의 `0238ad4`는 그 뒤 5개 커밋까지 포함한다. 마지막 커밋은 문서 변경이라 복귀 제어기는 `adc2b1c`와 같다. [실행 구성](#launch-profiles)을 먼저 확인하라.

**연구 범위.** Phase는 복귀 알고리즘이 발전한 순서다. Stage와 R은 후속 검토 단계와 교정 차수를 가리킨다. Git 이력에 있는 구현과 다른 작업 공간에서 진행한 후속 연구를 구분한다. R8 후보, 독립 검산 코드, 실험 원본 전체는 이 저장소에 포함되지 않는다. 실물 TurtleBot3의 반복 복귀 성공률과 연속적인 무접촉 주행은 미검증이다.

#### 통신 단절 전후의 동작

1. 원격으로 조종할 때 바퀴 회전으로 추정한 위치와 방향, 레이저 스캔을 경유지마다 저장한다. 제어기가 받은 마지막 연결 신호(Heartbeat)에서 **3.0 s 초과** 또는 가스 위험도 **0.40 이상**이면 비상 정지와 복귀 전환을 시작한다. MQ-2의 배선과 실물 검증은 남아 있다.
2. 마지막에 기록한 경유지부터 되짚는다(LIFO). 로봇을 따라 움직이는 격자 지도 `RollingLocalGrid`에서 2D A\*가 길을 찾는다. Semantic A\*를 켜면 저상 장애물·조난자·가스 구역도 경로 비용에 반영한다.
3. 5 Hz 스캔을 받아 10 Hz로 위치를 예측한다. 등속(CV)과 왕복(Harmonic)의 두 운동 모형을 함께 쓰는 추적기(IMM)로 움직임을 예측한다. 일직선에 놓인 벽 조각을 동적 물체로 잘못 인식하지 않도록 거른다. 스캔 사이 예측은 저장한 관측 시점의 상태를 바꾸지 않는다.
4. 2D 시공간 측면 레인 스케줄러가 횡단 위치와 시점을 정한다. 학습 모델(4채널 Context-RL ONNX)과 경로 제어기가 속도를 제안한다. 차체를 두 원으로 나타내는 필터(2-Circle Soft CBF-QP)가 장애물과의 간격을 고려해 조정한다. 위험을 줄이도록 설계했지만 제약 위반을 허용하는 경우가 있다.
5. 기록한 레이저 스캔과 현재 스캔을 맞춰 위치를 보정한다(2D LiDAR ICP). 스캔 품질에 따라 보정 범위를 달리한다. 도킹 설정을 켜면 카메라로 ArUco 표지를 찾는다.

#### 2026-12-11 제어 경로 (`adc2b1c`)

- **1-A · 원격 속도 명령**　[송신 코드](scripts/host/wasd_teleop.py)에서 WASD 크루즈와 Heartbeat가 켜져 있고 속도 명령이 0이 아니면 0.10초마다 `/cmd_vel_remote`를 갱신한다. [복귀 제어기][r11]는 원격 속도 명령을 1.0초, 복귀 중 스캔을 0.5초 기준으로 감시한다. 연결 신호의 3.0초와 구분한다.
- **1-B · 경유지 기록과 복귀**　0.30 m 이상 이동하거나, 25° 이상 회전하면서 0.12 m 이상 이동하면 기록을 검토한다. 벽을 스칠 때는 같은 부근에 경유지가 몰리지 않도록 한다. 마지막 스캔을 얻은 자세와의 차이가 0.05 m·0.25 rad 미만이고 가장 가까운 점이 0.15 m 안에 있어야 한다. 마지막 기록점까지 가리지 않고 이동 거리가 기록 기준의 1.5배 이하면 새 점을 넣지 않는다. 짧은 왕복에서 끝에서 두 번째 경유지까지의 거리가 0.10 m 미만이고 길이 열려 있으면 끝점 하나를 뺀다. 시작점은 보존한다. [복귀 플래너][r12]도 관측된 빈 공간과 스캔 광선을 사용해 경유지까지 길이 열렸는지 확인한다.
- **RL · 관측과 충돌 형상**　[절차적 환경][r13]에서 `real_tb3`의 활성 저상 장애물(Ch1)과 위험 구역(Ch2)의 관측 반경은 [온보드 설정][r14]과 같은 0.22 m와 0.55 m다. 물리 충돌은 장면의 실제 형상으로 계산한다. [환경 변경과 별도 재학습 결과](#thin-retraining)를 참조하라.
- **CBF · 속도 필터**　[CBF 구현][r15]은 전후 두 원의 조건을 한 행렬에 모은다. 풀이 알고리즘(PDAS)은 각 조건을 쓸 수 있는지 확인하면서 현재 해를 제한하는 조건을 모은다. 별도 스캔 자세가 없고 각도표가 같을 때, 이전 근접값을 유지하는 처리 뒤의 거리 배열 바이트와 기하 설정이 같으면 정적 스캔 점을 재사용한다. 아래 Pi의 CBF 고정 장면 시간은 이 최적화 전 수치다.

### Phase 4 당시의 Gazebo 11·ROS 2 Humble 성적과 기기별 측정

**판정 기준을 먼저 확인하라.** 아래 성적은 각 시험에서 정한 방식으로 계산했다. 거리와 스캔 값으로 충돌을 추정한 시험과 물체 종류별로 접근을 판정한 시험이 있다. [계측 검증][r3]과 [R8의 물리 접촉 기준][r5]을 함께 참조하라.

#### 도착과 기존 엄격 통과

|시험·전략|엄격 통과|기지 도착|판정 범위|
|-|-:|-:|-|
|[15개 환경 × 10회][r16]·Baseline|3/150 (2.0%)|89/150 (59.3%)|후속 세 전략의 비교 기준|
|Phase 2-B·`phase2b_strict_clean`|96/150 (64.0%)|140/150 (93.3%)|Phase 3과 같은 시드·잔해|
|Phase 3·Option 2|96/150 (64.0%)|141/150 (94.0%)|충돌 판정 54건|
|**Phase 4 Sim**|**126/150 (84.0%)**|**133/150 (88.7%)**|충돌 판정 12건(`debris=1`, `lidar=11`)|
|동적·강건성 100회·초기 통합|89/100 (89.0%)|94/100 (94.0%)|동적 2개 맵 30/40, 강건성 3개 맵 59/60|
|**동적·강건성 100회·최종 안정화**|**90/100 (90.0%)**|**93/100 (93.0%)**|동적 31/40(77.5%, 충돌 6/40), 강건성 59/60(98.3%, 충돌 0/60)|

- Phase 4와 Phase 3을 150회씩 실행했지만 각 시행의 출발 조건이 서로 달랐다. 시드 일치는 `same_seed=10/150`, 잔해 배치 일치는 `same_debris=0/150`이었다. 앞의 세 전략(Baseline·Phase 2-B·Phase 3)끼리는 `same_debris=150/150`이다. `AUD-01`부터 `AUD-05`까지의 무결성 검사 이상 0건도 이 세 전략에 해당한다.
- Phase 4의 엄격 통과율 차이는 Phase 3 대비 +20.0%p다. 양측 Fisher 검정은 `p = 1.18×10⁻⁴`, 시나리오 15층의 연속성 보정 CMH 검정은 `p = 4.11×10⁻⁵`다. 충돌 판정 건수는 77.8% 감소했다(`p = 4.07×10⁻⁹`). 시드를 여러 환경에서 돌려 썼고 두 전략의 잔해 위치도 달랐다. 수치는 두 시험에서 관측한 차이를 설명하는 데 쓴다.
- 최종 안정화 100회는 초기 `gate2`의 강건성 60회를 재사용하고 동적 40회를 바꾼 집계다. 10 Hz는 제어 타이머 설정이다. `ctrl_hz`는 4배 가속 설정에서 호스트가 `/status`를 받은 실시간 간격의 역수다. 100회 집계의 최솟값은 11.419 Hz였다. 150회 시험의 최솟값은 3.233 Hz였고 27/150회에서 10 Hz를 밑돌았다.

#### 기능을 끈 대조와 물체 종류를 구분한 시험

여러 기능을 한꺼번에 끄고 다시 실행한 비교를 Ablation이라 부른다. 물체의 주기 운동을 맞추는 Harmonic IMM, 통과 시점을 정하는 레인 스케줄러, A\*의 동적 비용과 축방향 스윕 비용, 정면 접근 판정을 함께 껐다. CBF와 `Ch3`는 유지했다. 아래 수치는 양측 Fisher 검정이다. 최종 안정화에는 정적 벽체 필터와 HOLD 대기 상한 변경도 포함된다.

|대조군|Phase 4 초기 통합과 비교|Phase 4 최종 안정화와 비교|
|-|-|-|
|시공간 회피 끔·동적 7/40(17.5%)|30/40·`p = 3.93×10⁻⁷`|31/40·`p = 1.11×10⁻⁷`|
|Phase 3 Sim·동적 4/20(20.0%)|Sim 14/20·`p = 3.64×10⁻³`|Sim 15/20·`p = 1.23×10⁻³`|
|같은 대조군과 Sim·Real-ONNX를 합친 탐색 비교|30/40·`p = 7.53×10⁻⁵`|31/40·`p = 5.23×10⁻⁵`|
|Phase 3 Sim·강건성 22/30(73.3%)|Sim 29/30·`p = 2.57×10⁻²`|같은 시행|
|같은 대조군과 Sim·Real-ONNX를 합친 탐색 비교|59/60·`p = 5.17×10⁻⁴`|같은 시행|

[시맨틱 10회 비교][r17]는 개선한 `out_wps` 시험기로 진행했다. `enable_semantic_astar_cost:=true`는 Phase 4 두 모드에만 적용했다. Phase 2-B와 Phase 3은 `false`였다.

- Phase 2-B는 2/10(20.0%), Phase 3과 Phase 4의 Sim·Real-ONNX는 각각 10/10(100.0%)이었다. 세 모드에서 `low/wall/gas = 0/0/0`, `mq2 = 0`, `max_dyn = 0`이었다. 평균 종말 위치 오차는 3.50–3.54 cm였다.
- Phase 2-B와 각 모드의 비교는 `p = 7.14×10⁻⁴`다. 같은 시드를 쓴 Phase 4 두 트랙 20/20과의 `p = 7.69×10⁻⁶`은 탐색값이다. 같은 시드를 쓴 두 시행을 한 쌍으로 본 결과도 §3에 담았다.

#### 모델 크기, 단독 계산과 주행 중 계산

[§2.1의 Sim과 Real 모델](#21-4-ch-context-rl-1120차원-및-v100-dual-track-학습)은 입력 1,120차원, 4채널의 `frozen_residual` 구조다. `Ch1=Ch2=Ch3=0`인 대조에서 `max_abs_diff = 0.0`이었다. 같은 입력에서 출력이 같아도 주행 중에는 다음 센서 입력이 달라질 수 있다. 크기는 1 KiB를 1,024바이트로 계산했다.

|대상|장치 및 조건|측정값|
|-|-|-|
|Phase 3 Option 2 ONNX|x86 CPU·415.0 KiB|평균 0.121–0.124 ms|
|Phase 4 ONNX|x86 CPU·Sim 574.2 KiB/Real TB3 403.8 KiB|평균 0.091/0.062 ms|
|[Real TB3 ONNX][r18]|RPi 4·`onnxruntime 1.19.2`·`threads=1`|평균 2.405 ms(10 Hz 예산의 2.41%), p95 5.258 ms, 최대 29.487 ms|
|같은 모델|RPi 4·`threads=4`|평균 2.691 ms, p95 5.979 ms|
|CBF-QP 주행 중|호스트 i9-10900X·최종 안정화 100회 집계|평균 0.424 ms, 최대 17.8 ms|
|[CBF-QP 고정 입력][r19]|RPi 4·`test_qp_latency_under_025ms`의 좁은 복도 1,000회|평균 1.054 ms(10 Hz 예산의 1.05%), p95 1.117 ms, 최대 1.383 ms|
|[같은 복도와 빈 공간][r20]|i9 평균과 RPi 4 비교|i9 복도 0.258 ms, 빈 공간은 RPi 4 0.119 ms/i9 0.026 ms|

**시험 이력.** ROS 2 Humble의 `adc2b1c`에서 40개 파일, **704 passed, 0 failed**가 보고됐다([실행 범위](#53-docker-전체-테스트)). 이후에는 접촉 평가 18개가 추가돼 722개를 실행했다. 실행 환경에 따라 어떤 검사가 실패했는지는 [§7.14][r10]에 담았다.

> [!NOTE]
> **명칭과 시험 범위**<br>
> (1) Phase 4에 Sim(`sim_policy_student_phase4.onnx`)과 Real TB3(`real_tb3_policy_student_phase4.onnx`) 가중치가 있다. 표의 Real-ONNX는 실차용 모델을 넣어 시뮬레이션에서 실행했다는 뜻이다.<br>
> (2) 15개 시나리오 150회(Sim), 동적 2개 맵 40회와 강건성 3개 맵 60회를 합친 100회, 시맨틱 10회는 각각 다른 비교다. 뒤의 두 비교에서는 Sim과 Real-ONNX에 모두 Sim 속도 프로파일을 사용했다.<br>
> (3) 실물 TurtleBot3 Burger에서는 1차 실내 주행으로 문제를 확인하고 보완했다. Pi의 ONNX·CBF·YOLO와 제어기 시간은 서로 다른 시점과 부하에서 측정했다. 정량적인 반복 실차 복귀 평가는 남아 있다. [§7 연구 기록과 한계][r21]를 참조하라.

### 목차

|핵심 아키텍처·Phase 4 연구 성과|진화 검증·실행·하드웨어·참고|
|:-|:-|
|1. [시스템 개요 및 Phase 4 통합 아키텍처][r1]<br>2. [Phase 4 핵심 알고리즘 (5대 기술 축)][r22]<br>3. [Phase 4 통합 실험 결과 및 3D 영상][r2]<br>4. [알고리즘 진화(Baseline→Phase 4) 및 Phase 3 비퇴행 검증](#4-알고리즘-진화baseline--phase-4-및-phase-3-비퇴행-검증)|5. [빠른 시작 (설치·시뮬레이션·Phase 4 벤치마크 재현·테스트)](#5-빠른-시작-설치--시뮬레이션--phase-4-벤치마크-재현--테스트)<br>6. [하드웨어 구성 및 ROS 2 인터페이스](#6-하드웨어-구성-및-ros-2-인터페이스)<br>7. [알려진 한계 및 해결 이슈][r21]<br>8. [관련 문서·선행 특허·참고 문헌·라이선스](#8-관련-문서--선행-특허--참고-문헌--라이선스)|

---

## 1. 시스템 개요 및 Phase 4 통합 아키텍처

### 1.1 개발 목적 및 현황

지진이나 건물 붕괴로 통신이 끊긴 실내에서 복귀할 방법을 연구했다. 연기, 유해가스, 새로 떨어진 잔해와 경로를 가로지르는 물체를 고려한다. 아래 5개 목표에서 구현 범위와 평가 결과를 나눠 읽어야 한다.

**1. 움직이는 장애물을 피해 복귀한다.**

- `4-Ch Context-RL`은 4개 채널 중 `Ch3`에 동적 장애물의 예측 위치를 담는다. 5 Hz로 본 물체가 등속으로 이동하거나 왕복하는 경우를 함께 고려해 10 Hz로 위치를 예측한다(CV+Harmonic IMM). 한 직선에 놓인 벽 조각은 걸러 낸다.
- 좁은 곳에서는 2D 지도에서 어느 쪽으로 언제 건널지 정한다. 넓은 복도에서는 A\*가 왕복하는 물체의 이동 구간을 고려해 길을 찾는다. 2-Circle Soft CBF-QP로 속도를 조정했다. 시뮬레이션 호스트에서 `mean 0.424 ms`, `max 17.8 ms`였다.
- [동적·강건성 100회 비교](#phase-dynamic)는 초기 `89/100`회에서 최종 `90/100`회로 바뀌었다. 동적 2개 맵에서 새로 실행한 40회(`31/40`)와 강건성 3개 맵에서 이미 실행한 60회(`59/60`)를 더한 수치다. 시맨틱 시험은 Phase 4 Sim `10/10`회, Real-ONNX `10/10`회로 모두 Sim 속도 프로파일을 썼다.

**2. 물체 종류를 지도에 추가하고 기존 신경망의 출력을 보존한다.**

- 2D 시맨틱 SLAM은 2D LiDAR로 잰 점을 카메라 한 대의 RGB 영상에 옮긴다. YOLO26n이 그린 상자와 맞춰 위치를 구한 뒤 지도(`/map`) 위에 물체별 표시를 따로 쌓는다. 지도 좌표(`map`)로 바꾸지 못하면 바퀴 기준 좌표(`odom`)로 변환을 시도한다.
- Phase 3 Option 2의 Context-RL은 기존 신경망의 가중치를 고정하고(Frozen) 최종 활성화 함수 직전에 보정값을 더한다(Pre-Tanh 잔차). 물체 종류에 따라 경로 비용을 정하는 Semantic A\*도 사용했다. `Ch1=Ch2=0`인 시험 입력에서 `max_abs_diff = 0.0`이었다.
- [150회 비교][r16]는 `96/150 = 64.0%`였다. 별도 시맨틱 평가에서 하네스를 교정한 뒤 물체 종류를 사용하는 Phase 3은 `10/10`회, 사용하지 않는 Phase 2-B(Blind)는 `2/10`회 통과했다.

**3. 연기와 미끄럼, 막힌 통로에 대응한다.**

옆 광선과 비교해 튀는 측정값을 걸러 내고 지나간 물체의 흔적을 지도에서 지운다. 두 스캔을 맞춰 위치를 보정할 때 관측 품질에 따라 두 가지 조건을 쓴다(2D LiDAR SVD ICP). 강건성 3개 맵에서 `smoke_lidar_corruption 20/20`, `u_pocket_trap 20/20`이었고 60회의 충돌 판정은 `0/60`이었다. 개별 기능만의 효과는 분리하지 않았다.

**4. 출발점 근처에서 정밀 도킹을 시도한다.**

ArUco ID 0의 한 변은 시뮬레이션·실차 모두 `0.10 m`(`10.0 cm`)다. `solvePnP`로 표지에 대한 카메라 위치와 방향을 구한 뒤 로봇을 움직인다. 전체 시야(Full-FOV) `1640:1232`를 쓰고 영상 크기에 맞춰 카메라의 기준값을 조정한다(공칭 `fx=530.0 px`). `/aruco/dock_trigger=False`로 취소한다. 표지를 못 찾은 영상에서 도킹 요청 후 10초 이상 지났거나 제어기가 12초를 넘겨 기다리면 [시간 초과로도 완료할 수 있다](#phase-docking). 실차 도킹 정밀도는 미검증이다.

**5. 영상·음성·지도를 통합 관제한다.**

- [호스트 AI](src/disaster_recovery/disaster_recovery/host_ai_pipeline.py)는 YOLO26n[^redmon2016]에 사용 가능한 GPU 또는 CPU를 지정한다. `4792246`에서 쓰던 GPU FP16 요청(`half`)은 `06597a1`에서 제거했다. 최신 영상만 가져와 15 FPS를 목표로 처리한다. 실차 영상은 기본으로 270° 돌린다. Faster-Whisper[^radford2023]는 CUDA INT8을 요청하고 GPU를 쓸 수 없거나 초기화에 실패하면 CPU를 시도한다.
- 웹 HUD(`web_telemetry_node`, `http://localhost:8080`)를 단독 실행하면 설정과 기존 노드를 확인한 뒤 `host_station`과 Cartographer를 시작할 수 있다. 방향 버튼을 누르고 있을 때만 움직인다(Hold-to-Move D-Pad). `H` 키로 연결 신호를 끄거나 켠다. 오프라인 데모와 `start.py`·`stop.py`도 제공한다.

#### 로봇과 관제 PC의 역할

|구성|책임과 실행 범위|
|-|-|
|온보드 자율 복귀(RPi 4)|Heartbeat 3.0 s 초과 또는 `/gas/level >= 0.40`을 감시한다. 마지막으로 기록한 곳에서 0.30 m 이상 움직이거나 25° 이상 돌면서 0.12 m 이상 이동하면 경유지 기록을 검토한다. 마지막 지점부터 되짚는다(LIFO).|
|경로와 제어|`RollingLocalGrid(6.0m×6.0m, 0.04m) + 2D A*`로 장애물까지 거리를 계산한다. 모퉁이에서 탐색 시간을 나누고 벽에 붙었을 때 빠져나올 길을 찾는다. Phase 4에는 4-Ch CPPO ONNX(RPi 4 모델 추론 평균 `2.405 ms`), 2-Circle Soft CBF-QP(측면 특이점·모터 보상 후 검사), CV+Harmonic IMM, `CrossingLaneScheduler`와 두 조건의 2D ICP가 있다.|
|센서와 기록|ArUco 도킹(`10.0 cm`·취소 지원), `camera_ros` Full-FOV `1640:1232`, MicroSD 블랙박스, AB13X USB 오디오, `stream_gate_node`를 사용한다. 실제 로봇에서 Wi-Fi 송신이 차단되는지는 검증하지 못했다.|
|관제·시뮬레이션(Host PC)|`web_telemetry_node`와 `phase4_telemetry_hud.html`, `host_ai_pipeline`(YOLO26n·Faster-Whisper), `semantic_map_node`(`/semantic_map/markers`·`cached_objects`·카메라 보정), Cartographer[^hess2016] 또는 `slam_toolbox`[^macenski2021], RViz2를 쓴다. 시험·녹화에는 `sim.py`, `ab_disaster_benchmark.py`, `run_phase4_semantic_benchmark.py`, `record_phase4_semantic_3d.py`가 있다.|
|하드웨어 가스 센서|MQ-2와 ADS1115(I2C `0x48`)용 `ads1115_mq2.py`는 드라이버 시험 `8/8 PASS` 기록이 있다. 과거 10k/20k 분압안은 [재설계가 필요하다][r23].|

> **역할 분담**　로봇이 스스로 복귀 속도와 경로를 정하도록 설계했다[^brooks1986]. 통신이 끊기면 관제 영상 전송과 원격 조종이 중단되고, 관제 PC에서 새로 찾은 물체 정보도 받지 못한다. 저장된 관측과 로컬 센서를 이용하며, 선택한 설정에서만 온보드 YOLO가 새 정보를 보탠다. [실물 인식 조건][r7]과 [시간 측정](#r8-pi)을 함께 확인하라.

#### 연구 단계별 변경 이력

더 이른 변경은 [`CHANGELOG.md`](CHANGELOG.md)에서 확인하라. `#44`와 같은 번호는 트러블슈팅 기록의 항목 번호다.

|시기|주요 변경과 검증|
|-|-|
|**2026-12-16**|[배속·병렬성](#parallel-gazebo), [Soft CBF 교정][r9], [MATLAB과 연산 환경별 대조][r10]에서 기존 기록을 재검토했다.|
|**2026-12-15**|**별도 연구**·[Stage 6-R8 개발 시험][r5], [Pi 부하](#r8-pi), [온보드 YOLO][r7], [Robust CBF 설계와 오프라인 원형][r8], [독립 검산](#robust-pi), [내부 프로토콜 고정과 750슬롯 실행 착수][r6]|
|**2026-12-14**|[제어 후보 Stage 1–6][r4], 초기 Stage 7-A·B, [R1–R7 교정과 반례](#stage6-review), [R8 시간·접촉·제어기 교정](#r8-revisions)을 별도 사본에서 진행했다.|
|**2026-12-12–14**|[재생과 계측 검토][r3]에서 Pi와 서버의 명령 불일치, 기록이 제어 시간에 미치는 영향, 누락한 사건을 검출하는 범위를 조사했다.|
|**2026-12-11–12**|얇은 저상 장애물을 반영해 [V100에서 두 트랙을 재학습](#thin-retraining)했다. 기존 모델과 새 모델, 변경 전후 환경을 대조했다. Gazebo의 [접촉 계측][r3]도 검증했다.|
|**2026-12-11**|**제어 경로**·원격 명령 갱신, 경유지 기록과 시야 검사, 강화학습 관측 반경 정렬, CBF 계산 최적화 (`adc2b1c`)|
|**2026-12-08–10**|[실내 주행에서 시작된 교정](#field-revision)·의자·배낭 영상 분석, 연속 스캔을 이용한 근거리 보호, v4·v5 비교, Pi 시작 스크립트, 데모 전 제어기 교체, 채택하지 않은 ICP 보정 두 가지를 구분한다.|

#### 2026-12-02 – 2026-12-08　논문 대조와 제어기·영상 교정

- `#44`·`#45`·`#46`에서 논문에 적은 수치가 어느 코드에서 나왔는지, 두 방법이 같은 조건을 썼는지, 각 기능의 효과를 따로 알 수 있는지 확인했다.
- `#47`–`#50`에서 CBF의 정지·속도 보상·비유한값(NaN·Inf) 처리를 교정했다. `#51`–`#54`에서 제어기와 추론 모듈을 분리하고 벽 옆이나 모퉁이에서 빠져나오지 못하는 현상을 점검했다. `#57`–`#58`에서는 스캔 범위와 입력 유효성을 다뤘다.
- `#55`–`#56`과 `#59`에 온보드 YOLO26n NCNN 0–3단계, 카메라의 높이와 세 방향 각도(롤 포함)를 맞춘 4-DOF 보정, v3 학습 절차가 남아 있다(PR #6). `#60`에서 `README.md`를 검토하고 학습 곡선을 다시 그리는 CLI와 3단계 경로 비교 그림을 만들었다.
- `#62`의 `stream_gate_node`는 로봇 안에서 쓰는 영상·음성 토픽을 분리했다. 전송을 허용하면 바이트를 그대로 넘기고 차단하면 Wi-Fi로 내보내지 않는다. 당시 실차 송신 차단은 미검증이다.
- `#63`에서 `_astar_pass_a`의 격자 경계를 검사하고 `scan_angles_finite_f32`를 공용화했다. 광선 간격 `1e37`에서 계산한 각도가 표현 범위를 벗어날 때를 처리했다. 광선이 여러 개인데 `angle_increment=0`이면 정지한다.
- `#64`에서 GitHub Codex 검토 6건을 반영해 Roboflow SHA-256 병합, TB3 영상 회전, 폴리곤 변환, `low_obstacle` 기본 인식, NaN 시각의 중복 예측 제거, `marker_id` 단조 증가를 수정했다. 정리한 자료로 `v3`를 재평가했다.
- `#65`에서 좁은 복도 입력을 고정해 CBF-QP 평균을 쟀다. RPi 4는 `1.054 ms`, i9는 `0.258 ms`였다. 영상 처리까지 함께 돌릴 때의 제어 시간은 [§7.6 Pi 측정과 후속 연구](#r8-pi)에서 따로 다룬다.

#### 2026-12-01 – 2026-12-02　실내 주행에서 발견한 문제와 Pi 측정

- **12월 1일의 ONNX 실측.** Raspberry Pi 4 Model B Rev 1.4, `onnxruntime 1.19.2`에서 `real_tb3_policy_student_phase4.onnx`를 썼다. [측정 기록][r18]에서 `threads=1`은 평균 `2.405 ms`, p95 `5.258 ms`, 최대 `29.487 ms`다. `threads=4`는 평균 `2.691 ms`, p95 `5.979 ms`다.
- **1차 실내 주행.** 기존 연혁에 적힌 날짜는 12월 1일이다. Git에서 주행 문제를 고친 `03bd890`의 날짜는 12월 2일(KST)이다. 2D 거리 변환을 축별로 나눠 계산하고 열린 공간의 `soft_cost=5.0`을 제거했다. `hard_deadline`과 뒤쪽 경유지를 찾는 시간을 따로 정했다. `ROTATE_ALIGN`에 들어갈 때와 나올 때의 조건을 달리하고 벽에 붙거나 제자리에서 흔들릴 때 빠져나오는 동작을 추가했다.
- **조향과 도킹.** 열린 코너에서 RL과 A\*의 조향이 상쇄되는 현상을 줄였다. 2-Circle의 `lateral_singularity`를 완화하고 회복에 쓸 광선을 지나치게 제한하던 조건을 풀었다. 모터가 반응하지 않는 작은 속도를 보상한 뒤 `enforce_post_deadzone_safety`로 명령을 다시 검사했다. `cancel_aruco_docking()`으로 도킹을 취소하고 뒤늦은 `/aruco/dock_complete`를 무시한다.
- **카메라와 ArUco.** `5876fda`·`b74457e`에서 마커 규격을 `10.0 cm`로 맞췄다. `camera_ros`는 `640×480 @ 15 FPS`, `sensor_mode:=1640:1232`, `jpeg_quality:=70`을 사용했다. `camera_info_url -> imx219_640x480_fullfov.yaml`에 `fx=530.0 px`를 지정하고 영상 크기가 바뀌면 초점거리와 중심 좌표도 같은 비율로 바꿨다. [실차 문제 보고서][r24]에 당시 설정을 정리했다.
- **웹 관제 통합.** `f24de6f` 시점의 `web_telemetry_node`와 `phase4_telemetry_hud.html`은 한 명령으로 시작한다. `/map` SLAM 지도, TB3 URDF 모델, YOLO MJPEG 영상, D-Pad, `H` 키 전환과 오프라인 데모를 지원했다.

#### 2026-11-26 – 2026-11-27　Phase 4 통합

1. 2D ICP가 출발점과 스캔이 일치하는지 판단할 때(`is_start_match`) 관측에 따라 두 가지 조건을 쓴다. 시뮬레이터에서 미리 설정한 잡음 값(`smoke_lidar_noise_prob`)을 읽는 코드를 없앤 뒤 코드의 구조(AST)를 검사했다.
2. 2-Circle Soft CBF-QP(안정화 집계 `0.424 ms`), 5 Hz/10 Hz CV+Harmonic IMM, `CrossingLaneScheduler`와 장애물이 축을 따라 오갈 영역에 통과 비용을 더하는 지도를 결합했다. 초기 통합은 `89/100`회 통과했고 강건성 3개 맵의 충돌은 `0/60`회였다.
3. `mq2_escape`의 발동 조건에 물체 종류와 가스 구역에 들어간 깊이를 반영했다(§2.2). 가스 구역을 가로지르는 경유지를 거르는 검사를 넣었다. 대체 목표에는 예외가 있다. 뒤쪽 위험물의 `sem_prox` 영향은 줄였다. 매우 가까운 물체를 본 광선은 하한으로 제한하고 `cb_reset_episode`로 상태를 한꺼번에 초기화했다.
4. 여러 점이 한 직선 위에 있는지 확인해 비스듬한 벽 조각을 걸러 냈다(`_is_static_wall_fragment`). 회전 중에는 물체의 처음과 끝 위치가 얼마나 다른지도 검사했다. 같은 구역의 누적 HOLD 상한은 `14.0 s`다.
5. 시맨틱에서 Sim `10/10`회, Real-ONNX(Sim 속도 프로파일) `10/10`회였다(`mq2=0`). 정적 월드의 동시 오탐 최대 수는 `2 → 0`으로 변했다. 동적 2개 맵은 `31/40`회 통과했고 충돌은 `8 → 6`회였다. 이 40회와 이전 강건성 60회를 합친 성적이 `90/100`회다.

<details>
<summary><strong>Baseline부터 Phase 3 Option 2까지의 이력</strong></summary>

**2026-11-21　Phase 3 Option 2의 4개 변경**

- PPO 학습 보상에서 안전 필터가 명령을 고치면 점수를 깎았다. `hard_sem`은 앞쪽 위험물의 비용에 따라 명령을 얼마나 섞을지 조절한다. 강제 제약의 충족을 보증하지 않는다.
- 검증용 `VAL_SEEDS`와 시험용 `TEST_SEEDS`가 겹치지 않게 했다. 물체에 가까워질수록 `sem_prox`가 연속해서 변하도록 했다.
- [150회 비교][r16]의 `AUD-01`–`AUD-05`에서 보고한 이상은 `0건`이었다. Phase 2-B와 Phase 3의 엄격 통과는 모두 `96/150 = 64.0%`다. 한쪽만 성공한 경우가 각 전략에 14쌍씩 있었다. 이후 Phase 4 연구 설계를 문서화했다.

**2026-11-20　Phase 3 전환**

- Option 2(`frozen_residual`)를 채택했다. `Ch1=Ch2=0`인 비교 입력에서 `max_abs_diff = 0.0`을 기록했다.
- 2D LiDAR와 단안 RGB를 함께 쓰는 시맨틱 SLAM을 탐사부터 복귀까지 연결하고(E2E) 엄격 무충돌 판정(`collision_free`)을 도입했다.

- Baseline부터 Phase 2-B까지의 초기 개발 이력 전문은 위의 `CHANGELOG.md` 링크에서 볼 수 있다.

</details>

---

<a id="launch-profiles"></a>

### 1.2 Phase 4 제어 파이프라인과 실행 구성

#### Phase 4 온보드 제어 파이프라인

**어떤 실행에서 Phase 4가 켜지는가**

먼저 노드 안에 적힌 기본값 위에 YAML 설정 파일의 값을 적용한다. 이어서 실행 인자를 반영하고 모델 경로를 결정한다.

|시작 경로|복귀 전략과 학습 모델|동적 추적/Soft CBF|ArUco/의미 정보 A\* 비용|
|-|-|-|-|
|[`sim.py`](scripts/host/sim.py)와 [Sim YAML][r25]|YAML에 `recovery_strategy`가 없어 선언값 `baseline` 유지|꺼짐/꺼짐|`--yolo`일 때만 요청/꺼짐|
|[실차 YAML][r26]만 적용|`proposed_rl`, 1채널 `real_tb3_policy_student.onnx`|꺼짐/꺼짐|켜짐/꺼짐|
|[실차 launch][r27] 기본값|`enable_phase4=true`로 `use_semantic_rl_policy`도 켜고 4채널 Real TB3 v3 선택|켜짐/켜짐|켜짐/꺼짐|
|[일반 시험기][r28] `phase4`/`phase4_real`|`proposed_rl`, Sim v4.4/Real TB3 v3|켜짐/켜짐|꺼짐/꺼짐|
|[시맨틱 시험기][r29] `phase4_sim`/`phase4_real`|`proposed_rl`, Sim v4.4/Real TB3 v3|켜짐/켜짐|꺼짐/기본 켜짐|

- 실차 launch에서 `enable_phase4=false`를 주면 다채널 정책·동적 추적·CBF를 끈다. 복귀 전략은 YAML대로 `proposed_rl`로 남는다. 별도 `baseline` 전략과 구분한다. 온보드 YOLO는 다시 [별도 스위치][r7]로 선택한다.
- [제어기][r11]는 다채널 정책을 쓰고 `semantic_rl_onnx_path`가 비어 있을 때 추적기와 CBF 중 하나 이상이 켜져 있으면 `phase4_rl_onnx_path`를 참조한다. 4채널 모델에 추적기나 CBF가 빠져도 경고만 출력한다. 모델을 읽지 못하면 A\*로 복귀하는 경로가 있으므로 실제 로딩 로그를 확인해야 한다.
- `sim.py --yolo`는 호스트 인식과 `use_aruco_docking=true`를 요청한다. 이 스크립트와 여기서 부르는 시뮬레이션·관제 launch는 `aruco_docking` 노드를 시작하지 않는다. 표의 ArUco 열은 제어기의 요청 설정이다.

아래 그림은 당시의 구성도다. 실제 실행에는 스케줄러가 속도를 직접 제안하거나 계산을 중단하고 정지하는 분기도 있다.

아래 그림은 로봇 안에서 센서 입력이 속도 명령이 되기까지 거치는 계층을 보여 준다. 순서는 잡음 제거 → 움직이는 장애물 예측 → 경로 계획 → 강화학습 정책 → 안전 필터 → 위치 오차 보정이며, 기지 근처에서는 도킹 계층으로 넘어간다.

<p align="center">
  <img src="docs/images/evidence_phase4/phase4_hero_pipeline.png" alt="Phase 4 Onboard Autonomous Recovery Pipeline" width="100%">
</p>

<details>
<summary><strong>텍스트 파이프라인 다이어그램 (Mermaid 백업) 펼쳐보기</strong></summary>

```mermaid
flowchart LR
    S["Layer-0 전처리<br/>LiDAR 각도 잡음 필터와 잔상 소거"] --> T["CV+Harmonic IMM<br/>5 Hz 스캔과 10 Hz 외삽<br/>Option 1 벽 조각 필터"]
    S --> D["2D LiDAR SVD ICP<br/>관측 품질에 따른 자세 보정"]
    D --> P["LIFO 경유지 · 지역 계획<br/>축방향 스윕과 선택적 Semantic A*"]
    T --> P
    P --> R["기하 추종과 4채널 Context-RL<br/>고정 백본과 잔차 · Ch0–Ch3<br/>Sim v4.4 / Real TB3 v3 ONNX"]
    T --> X["CrossingLaneScheduler<br/>조건에 맞으면 횡단 명령 우선"]
    R --> C["2-Circle Soft CBF-QP<br/>기존 100회 집계 평균 0.424 ms<br/>근접 처리와 Ch2 mq2_escape"]
    X --> C
    C --> M["데드존 보정과 재검사 · 명령 발행"]
    P -->|"도킹 설정과 위치 조건 충족"| A["ArUco 도킹<br/>거리 허용 오차 2 cm · 탐색 10 s"]
```

</details>

#### Host PC · RPi 4 · 센서 통합 ROS 2 토폴로지

아래 그림은 관제 PC(Host PC), 로봇 컴퓨터(RPi 4), 센서 보드, 모터 보드(OpenCR) 사이에 오가는 ROS 2 메시지(토픽)를 보여 준다. 화살표의 글자는 토픽 이름이다.

```mermaid
flowchart LR
    subgraph HOST["Host PC · Windows 11 + WSL2 (mirrored)"]
        HUD["web_telemetry_node<br/>웹 HUD (:8080 · D-Pad · H 토글)"]
        HB["Heartbeat 10Hz"]
        TELEOP["wasd_teleop"]
        AI["host_ai_pipeline<br/>YOLO26n + Faster-Whisper"]
        SM["semantic_map_node<br/>단안 RGB + 2D LiDAR 투영 퓨전"]
        SLAM["Cartographer + RViz2"]
    end

    subgraph RPI["Raspberry Pi 4 · Ubuntu 22.04"]
        RC["recovery_controller<br/>4-Ch Context-RL ONNX + 2-Circle Soft CBF-QP<br/>CV+Harmonic IMM + CrossingLaneScheduler + 2-Branch ICP"]
        AD["aruco_docking"]
        BB["blackbox_recorder"]
        GB["gas_sensor_node"]
        CAM["camera_ros (IMX219)<br/>Full-FOV 1640:1232 · 15 FPS"]
        MIC["audio_capture_node<br/>AB13X USB mic"]
        SG["stream_gate_node<br/>raw bytes 송신 게이트"]
        WD["cmd_vel_watchdog<br/>명령이 1.2초 끊기면 정지"]
        YOLO["onboard_yolo_ncnn_node<br/>NCNN FP32 · 조건부 기동 · 2.5 Hz 설정"]
        LDS["LDS-01 driver"]
    end

    subgraph SENS["I2C 센서 보드"]
        MQ2["MQ-2 → 10k/20k 분압"]
        ADS["ADS1115 (0x48)"]
    end

    subgraph OCR["OpenCR 1.0 (순정 펌웨어)"]
        MOT["Dynamixel 구동 / odom"]
    end

    HUD -- "/host/enable_heartbeat" --> AI
    HUD -- "/cmd_vel_remote" --> RC
    AI -- "/detection/image (ROS Image)" --> HUD
    SLAM -- "/map" --> HUD
    RC -- "/recovery/status" --> HUD
    HB -- "/heartbeat" --> HUD
    GB -- "/gas/level · sensor_ok · voltage · rs_ro" --> HUD
    SG -- "/stream_gate/status" --> HUD
    YOLO -- "/onboard_yolo/status" --> HUD
    AI --> HB
    TELEOP --> HB
    HB -- "/heartbeat" --> RC
    HB -- "/heartbeat" --> SG
    HB -- "/heartbeat" --> YOLO
    TELEOP -- "/cmd_vel_remote" --> RC
    TELEOP -. "키 입력 시 /cmd_vel" .-> MOT
    WD -. "정지 /cmd_vel" .-> MOT
    CAM -- "/robot_local/camera/image_raw/compressed" --> SG
    CAM -- "/robot_local/camera/image_raw/compressed" --> YOLO
    SG -- "/camera/image_raw/compressed" --> AI
    CAM -- "/camera/camera_info" --> SM
    MIC -- "/robot_local/audio/raw" --> SG
    SG -- "/audio/raw" --> AI
    AI -- "/detection/objects" --> SM
    LDS -- "/scan" --> SM
    SLAM -- "/map TF" --> SM
    SM -- "/semantic_map/markers" --> SLAM
    SM -. "/semantic_map/cached_objects" .-> RC
    YOLO -. "/semantic_map/cached_objects (단절 중)" .-> RC
    CAM -- "/camera/image_raw" --> AD
    CAM -- "/robot_local/camera/image_raw/compressed" --> BB
    LDS -- "/scan" --> RC
    MOT -- "/odom" --> RC
    MQ2 --> ADS
    ADS -- "I2C bus 1" --> GB
    GB -- "/gas/level" --> RC
    RC -- "/cmd_vel" --> MOT
    AD -- "/cmd_vel" --> MOT
    RC -- "/aruco/dock_trigger" --> AD
    AD -- "/aruco/dock_complete" --> RC
    RC -- "/blackbox/trigger" --> BB
```

그림에 함께 표시한 노드 중 실제로 실행되는 노드는 시작 방식에 따라 다르다. `/detection/image`는 ROS `Image`이고 웹 서버가 MJPEG로 변환한다. `wasd_teleop.py`의 키 입력은 두 속도 토픽에 모두 발행할 수 있다. 주기적인 크루즈 갱신은 `/cmd_vel_remote`만 사용한다. 웹의 `/host/enable_heartbeat`는 `host_ai_pipeline`을 제어한다. 다른 발행자가 `/heartbeat`를 계속 보내면 해당 토글만으로 단절 조건을 만들 수 없다.

---

<a id="phase-docking"></a>

### 1.3 상태 머신 (`recovery_controller`) 및 핵심 제어 법칙

제어기가 한 번 실행될 때마다 먼저 통신이 돌아왔는지, 시작 조건을 갖췄는지, 원격 조종과 비상 정지를 어떻게 처리할지 확인한다. `proposed`·`proposed_rl`에서 지역 계획기를 쓸 수 있으면 `_tick_proposed_recovery()`가 다음 명령을 결정한다. 아래 회전·직진·TD3 분기는 주로 Baseline에서 실행한다. **같은 상태 이름만 보고 어느 알고리즘이 속도를 정했는지 판단할 수 없다.**

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> NORMAL_TELEOP: 첫 odom과 heartbeat
    NORMAL_TELEOP --> EMERGENCY_STOP: 연결 3.0 s 초과 또는 가스 0.40 이상
    EMERGENCY_STOP --> HANDOVER_TO_ARUCO: 경유지 스택이 빔
    EMERGENCY_STOP --> BACKTRACKING_ROTATE: 회전 정렬 필요
    EMERGENCY_STOP --> BACKTRACKING_HYBRID: 정렬됨 · 연속 추종
    EMERGENCY_STOP --> BACKTRACKING_TRANSLATE: 정렬됨 · 분리 추종
    BACKTRACKING_ROTATE --> BACKTRACKING_HYBRID: 연속 추종 또는 지역 계획기
    BACKTRACKING_ROTATE --> BACKTRACKING_TRANSLATE: 연속 추종 끔
    BACKTRACKING_HYBRID --> BACKTRACKING_ROTATE: Baseline 방향 차이 1.65 rad 초과
    BACKTRACKING_TRANSLATE --> BACKTRACKING_ROTATE: 방향 차이가 허용치의 2.5배 초과
    BACKTRACKING_ROTATE --> LOCAL_TD3_AVOIDANCE: TD3 사용 가능 · 전방 위험
    BACKTRACKING_TRANSLATE --> LOCAL_TD3_AVOIDANCE: TD3 사용 가능 · 전방 위험
    BACKTRACKING_ROTATE --> OBSTACLE_HOLD: TD3 우회 미선택 · 전방 장애물
    BACKTRACKING_TRANSLATE --> OBSTACLE_HOLD: TD3 우회 미선택 · 전방 장애물
    LOCAL_TD3_AVOIDANCE --> BACKTRACKING_ROTATE: 우회 또는 스텝 예산 초과 뒤 ICP 시도
    OBSTACLE_HOLD --> BACKTRACKING_ROTATE: 이전 상태가 회전
    OBSTACLE_HOLD --> BACKTRACKING_TRANSLATE: 이전 상태가 직진
    BACKTRACKING_HYBRID --> HANDOVER_TO_ARUCO: 도킹 사용 · 접근 조건
    BACKTRACKING_HYBRID --> MISSION_COMPLETE: 도달 반경 진입
    BACKTRACKING_TRANSLATE --> HANDOVER_TO_ARUCO: 도킹 사용 · 원점 0.50 m 이내
    HANDOVER_TO_ARUCO --> ARUCO_DOCKING: 도킹 요청
    HANDOVER_TO_ARUCO --> MISSION_COMPLETE: 도킹 미사용
    ARUCO_DOCKING --> MISSION_COMPLETE: 완료 메시지 또는 12초 초과
    MISSION_COMPLETE --> NORMAL_TELEOP: 연결과 가스 조건 회복
```

**전환 조건과 예외**

- `INIT`에서는 오도메트리와 첫 Heartbeat를 기다린다. 0이 아닌 원격 명령이 1.0 s 넘게 갱신되지 않으면 정지하고 그 주기를 끝낸다. 이후 연결 신호 경과가 3.0 s를 넘거나 `/gas/level >= 0.40`이면 비상 복귀를 요청한다. 가스 값이 들어온 뒤 2.0 s 넘게 갱신되지 않으면 두 YAML 기본값(`gas_stale_triggers_recovery=false`)에서는 경고한다.
- 비상 정지에서 이미 도달한 끝점은 스택에 하나가 남을 때까지 제거한다. 목표 각도 오차가 0.12 rad 이하면 회전 단계를 건너뛸 수 있다. 지역 계획기 경로는 자세·광선 각도가 유효하지 않거나, 유한한 최근 스캔 시각으로 계산한 경과가 0.5 s를 넘으면 정지한다.
- 복귀가 끝나기 전에 통신이 돌아와도 원격 조종으로 전환될 수 있다. 최근 Heartbeat가 0.5 s 미만이고 가스가 임계 미만인 상태를 1.2 s 초과 유지해야 한다. 가스로 시작한 복귀는 완료 전 자동 취소 대상에서 제외한다. 완료했거나 `clear_stack_on_link_restore`가 켜졌거나 원점까지 거리가 도킹 시작 거리 이내이면 스택을 초기화한다.
- 원점 도달 반경은 Sim 0.10 m, 실차 0.12 m다. 하이브리드 추종과 지역 계획기의 `ARRIVED` 처리에는 도킹 요청(0.50 m 이내)보다 도달 반경 검사를 먼저 하는 경로가 있다. 경유지가 없거나 도킹을 끄거나 기다리는 시간이 끝나도 완료 상태가 될 수 있다. `MISSION_COMPLETE`만으로 물리 위치·방향·접촉·도킹을 판정하지 않는다.

**핵심 제어 법칙 (`recovery_params.yaml`을 적용한 Baseline)**

$v$는 선속도(m/s), $\omega$는 각속도(rad/s), $d$는 목표까지 거리, $e_\theta$는 목표 방향과 현재 방향의 차이다. $\mathrm{clamp}$와 $\mathrm{clip}$은 하한과 상한을 적용한다.

- **회전 정렬**　`|e_θ| > 0.12 rad`이면 $`v = 0`$, $`\omega = \mathrm{clamp}(1.40 \cdot e_\theta,\; \pm 0.65)`$다.
- **연속 추종(`BACKTRACKING_HYBRID`)**　앞쪽 목표점을 향해 얼마나 크게 돌아야 하는지 계산하고, 급하게 돌수록 주행 속도를 낮춘다(Regulated Pure Pursuit[^macenski2023]). 앞을 보는 거리 $`L_d = \mathrm{clip}(d_{\text{target}}, 0.25, 0.45)\,\text{m}`$, 목표 방향 차이 $\alpha$, 곡률 $`\kappa = 2\sin\alpha / L_d`$, 선속도 $`v_{\text{reg}} = \mathrm{clip}(v_{\max} / (1 + 0.6\lvert\kappa\rvert), 0.14, 0.20)`$를 쓴다. 속도 하한은 $\min(0.14,0.7v_{\max})$다. 각속도는 $v_{\max}\kappa$에 상한과 하한을 적용한다.
- **TD3 결합**　TD3가 활성화되고 정책과 스캔이 있을 때 전방 ±20°의 유효 거리가 `d_front <= 0.42 m`이면 `0.85·ω_TD3 + 0.15·ω_PP`, 평상시에는 `0.55·ω_PP + 0.45·ω_TD3`를 사용한다. 회전·직진 중 별도 TD3 우회는 10스텝 이후 전방과 목표 시야가 열리거나 250스텝(10 Hz에서 예산 25 s)을 초과하면 정지하고 ICP 보정을 시도한다. 일반 전방 정지 기준은 0.25 m다.
- **분리 추종(`BACKTRACKING_TRANSLATE`, `enable_hybrid_tracking=false`)**　$`v = \mathrm{clamp}(0.60 \cdot d,\; 0.03,\; 0.20)`$, $`\omega = \mathrm{clamp}(0.5 \cdot 1.40 \cdot e_\theta,\; \pm 0.65)`$를 쓴다.

**Phase 4의 지역 계획과 속도 조정**

- `enable_dynamic_tracker:=true`, `enable_cbf_safety_shield:=true`로 구성한 `proposed_rl`에서는 `CV+Harmonic IMM`이 5 Hz 스캔에 맞춰 갱신하고 10 Hz로 예측한다. 별도 `A*`로 우회 경로를 찾는다. 학습 정책(4-Ch Homotopy-RL)이 제시한 방향이 계획과 충돌하지 않는지도 검사한다.
- 좁은 개구부에서는 `CrossingLaneScheduler`의 횡단 명령이 우선할 수 있다. 폭이 넓은 회랑에서는 축방향 스윕 연성 비용(`w_band = 3.8`) 등을 반영한다. 조건에 따라 고른 명목 속도 $`(v_{\text{ref}}, \omega_{\text{ref}})`$를 **2-Circle Soft CBF-QP**가 조정한다. `10.0 Hz`는 설정값이고 `mean 0.424 ms`는 §3.2의 과거 호스트 100회 집계다. 직접 정지와 도킹 발행도 있다.
- **2D LiDAR ICP 스캔 매칭**　일반 경유지에서 `45 cm`(`scan_match_max_dist_m: 0.45`) 이내에 오면 저장한 스캔과 현재 스캔을 맞춘다. 출발 스캔을 쓰는 기본 설정에서는 0.80 m까지 허용한다.
  - 스캔을 맞추는 계산에 SVD[^arun1987] 기반 ICP[^besl1992]를 쓴다. 결과는 `/odom`과 보정 좌표계 사이의 이동·회전 차이(SE(2) 오프셋)에 상보필터($`\alpha = 0.40`$)로 반영한다.
  - 출발점(`is_start_match`)에서 한 번에 허용하는 위치 차이와 쌓인 편차의 한계는 잘 맞는 스캔에서 `0.38 m / 0.42 m`다. 그 밖에는 `0.12 m / 0.16 m`다. 스캔이 잘 맞아도 방향에 따라 보정이 막힐 수 있다. 오염이나 y축 판별 제한이 있으면 `corr_y`와 회전 보정값을 바꾸지 않는다.
- **ArUco[^garrido2014]와 `solvePnP`[^collins2014] 도킹**　시뮬레이션과 실차 모두 0.10 m(10.0 cm) 표지 ID 0을 설정했다. `use_aruco_docking`은 Sim YAML과 실차 프로파일에서 `false`, `sim.py --yolo`에서 `true`다. 실차에는 표지를 두지 않기로 해 2026-12-23에 껐다(#115). 이 값이 `false`면 온보드 런치는 `aruco_docking` 노드를 시작하지 않는다(#118).
  - [도킹 노드][r30]는 거리 $`\lvert Z - 0.20\rvert \le 0.02\,\text{m}`$, 좌우 $`\lvert X\rvert \le 0.02\,\text{m}`$, 방향 $`\lvert\text{yaw}\rvert \le 0.05\,\text{rad}`$를 함께 검사한다.
  - 자세를 계산한 영상이 세 조건을 모두 만족하면 정렬 점수를 1 더한다. 한 조건이라도 벗어나면 1을 빼되 0 아래로 내리지 않는다. 표지를 찾으려고 회전할 때는 0으로 되돌린다. 카운터가 10에 이르면 정지한다. 중간에 오차가 큰 영상이 끼어도 도달할 수 있어 10프레임 연속 조건보다 느슨하다.
  - **시간 초과도 완료로 보고한다.** 표지를 찾지 못한 영상에서 도킹 요청 후 10.0 s 이상 지났으면 정지하고 `/aruco/dock_complete=True`를 발행한다. 별도로 제어기에서 12.0 s를 초과하면 요청을 취소하고 `MISSION_COMPLETE`로 전환한다. 두 경우 모두 정렬 성공으로 집계할 근거가 없다.
  - **도킹 취소**　하트비트 복구, 백업 타임아웃, 에피소드 리셋 때 `cancel_aruco_docking()`(`/aruco/dock_trigger=False`)을 보내 `aruco_docking.py`를 즉시 멈춘다. 도킹 중이 아닐 때 늦게 도착한 `/aruco/dock_complete`는 무시한다.
  - **카메라 교정값 확인**　잘못된 `/camera/camera_info`(초점거리가 0 이하이거나 NaN·Inf가 있는 K 행렬)는 무시한다. 해상도가 다르면 intrinsics를 비례해 자동으로 맞춘다(`_get_effective_intrinsics`).

---

## 2. Phase 4 핵심 알고리즘 (5대 기술 축)

> 📄 **설계와 검증의 근거**
> - **설계 문서**　[`docs/Phase4_재검증_연구설계_및_구현계획.md`][r31]
> - **시험 기록**　[`benchmark_results/stepB4_gate1_sim/`](benchmark_results/stepB4_gate1_sim/) · [`benchmark_results/stepB4_gate2_sim/`](benchmark_results/stepB4_gate2_sim/) · [`benchmark_results/phase4_semantic/`](benchmark_results/phase4_semantic/)

Phase 3의 150회 시험에서 `lidar_collision`이 53건이었고 `dynamic_crossfire_alley`는 0/10회 통과했다. Phase 4는 근접 제어와 시간에 따른 회피를 추가해 의미 정보, 연기로 오염된 LiDAR, U자 함정 대응을 한 제어 경로에 통합했다. §2.1–2.5는 복귀 제어를 구성하는 다섯 기술이다. §2.6은 통신이 끊겼을 때 선택적으로 켜는 온보드 인식이다.

<p align="center">
  <img src="docs/images/evidence_phase4/phase4_control_architecture.png" alt="Phase 4 4-Tier Detailed Onboard Control Architecture" width="100%">
</p>

### 2.1 4-Ch Context-RL (`1120`차원) 및 V100 Dual-Track 학습

**입력과 모델 경로**

[`rl_context_policy.py`](src/disaster_recovery/disaster_recovery/rl_context_policy.py)의 시계열은 16스텝 × 34개 값 = 544차원이다. 각 스텝은 LiDAR 24구간과 목표·속도 등의 10개 값으로 이루어진다. 로봇을 중심에 놓고 주변을 12×12칸으로 나눠(ego patch) 물체 종류별로 기록한다. 1·3·4채널의 입력 길이는 각각 688·976·1,120이다. 4채널에서 12×12×4 = 576셀에 544개 값을 더한다.

|채널|입력|경계|
|-|-|-|
|`Ch0`|2D LiDAR로 본 점유|레이저 높이 밖의 물체는 보이지 않을 수 있다.|
|`Ch1`|저상 장애물|물체의 실제 반경과 인식 모듈이 보고하는 반경을 구분한다.|
|`Ch2`|가스 구역과 조난자 등|위험 채널을 공유해도 가스 탈출 예외는 클래스에 따라 다르다.|
|`Ch3`|동적 장애물의 미래 예측 위치|동적 추적 결과를 투영한다.|

**같은 4채널, 다른 정책.** `frozen_residual`은 기존 1채널 모델의 가중치를 고정하고 `tanh` 적용 전 값을 보정한다. 각 트랙의 기본 모델과 저장소 4채널 ONNX에 포함된 기본 부분에서 가중치·편향 텐서 18/18개가 일치한다. 추가 채널에서 절댓값이 가장 큰 입력을 $m$이라 한다. 다음 식으로 기본 출력에 보정을 얼마나 반영할지 정한다.

$$
g=\mathrm{clip}\left(\frac{m-10^{-4}}{0.04},0,1\right),\qquad
v=0.15\tanh z_v+0.05,\qquad \omega=0.65\tanh z_\omega .
$$

- Sim v4.4 `dd9d3244`는 선속도 잔차에 양의 방향 0.15, 음의 방향 2.5를 적용하고 각속도 잔차에는 2.5를 적용한다. 제동과 회전 감쇠에 각각 시그모이드 출력을 쓴다.
- Real TB3 v3 `351dbf30`는 양방향에 2.5를 쓰는 대칭 잔차다. 위의 두 시그모이드 출력은 없다. 2.5는 모델 내부에서 더하는 값의 크기를 정한다. 로봇이 그 속도로 달린다는 뜻은 아니다. 모델 출력 뒤에도 실차 속도 상한과 필터가 적용된다.
- `Ch1=Ch2=Ch3=0`이면 $g=0$이다. 원래 검증 입력에서 `non_regression_max_abs_diff = 0.0`이었다. 같은 입력에서 기존 정책 출력을 유지하는 조건이며 주행 결과 전체가 같다는 뜻은 아니다.
- 저장소가 선택한 트랙의 학습·제어 후진 하한은 Sim `cbf_v_min = -0.06 m/s`, Real TB3 `cbf_v_min = -0.08 m/s`다. 실차 모델에 Sim 속도 프로파일을 사용한 §3.2의 시험도 Real의 후진 하한을 썼다.

**후방 조난자와 `sem_prox`.** [제어기][r11]의 `_compute_semantic_proximity`는 장애물과 위험 구역별로 중심 거리에서 해당 반경을 뺀다. 이격 0.65 m 이하는 기본 근접도 1, 1.20 m 이상은 0이며 사이는 선형이다. 이 값에 방향 가중치 `dir_w`를 곱한 최댓값이 `sem_prox`다.

- 물체가 정면에서 벗어나 진행 방향과 이루는 각도의 코사인이 0.25 미만이면, 목표 방향에서 본 코사인도 구할 수 있을 때 둘 중 작은 쪽을 `eff_cos`로 쓴다. 그 밖에는 진행 방향 기준이다. `eff_cos <= -0.35`이면 0, 0 이상이면 1이며 중간은 선형이다. 후방 조난자 때문에 근접도가 계속 1이 되어 경로와의 일관성 검사가 약해지는 현상을 줄인다.
- 단, 이격 0.15 m 이하이거나 중심 거리가 0.0001 m 이하면 방향과 관계없이 가중치 1이다. 후방 물체를 일괄 삭제하지 않는다.

**V100 Dual-Track 4-Ch CPPO[^schulman2017] 학습과 저장소 모델**

Tesla V100 32GB에서 트랙별 3시드 × 22.12M(정확히 22,118,400) = 66.36M(66,355,200)스텝을 학습하고 DAgger[^ross2011]로 증류했다. [학습·평가 코드][r32]와 [Sim v4.4 요약](benchmark_results/phase4_cppo_v4_4_full_training_summary.json)·[Real v3 요약](benchmark_results/phase4_cppo_v3_training_summary.json)을 함께 확인하라. 이 표는 트랙별로 채택한 **서로 다른 버전**이다.

- VAL 10000–10399와 TEST 20000–20399는 각각 400회다. 표는 당시 절차적 환경의 TEST 결과다. Unseen SR은 목표에 도착한 비율이다. Safe SR은 도착하는 동안 충돌하거나 낮은 물체에 닿거나 위험 구역에 들어간 경우를 성공에서 뺀 비율이다. Low-Obs CF는 저상 유형(`regime=6`) 50회 중 해당 물체와 접촉하지 않고 도착한 비율이다.
- 표의 CBF ON은 일괄 계산용 필터를 사용했다. Sim ON의 87.25%·86.75%, Real ON의 Safe 71.75%를 아래에 한 자리까지 표시했다. 요약 JSON에서 KB로 표기한 크기는 1,024바이트 단위(KiB)다.

|트랙 (저장소 ONNX 모델)|버전/`cbf_v_min`<br>크기/구조 (`dim`)|비퇴행<br>`max_abs_diff`|TEST Unseen SR<br>(CBF OFF/ON)|TEST Safe SR<br>(CBF OFF/ON)|Low-Obs CF<br>(CBF ON)|x86 CPU 지연<br>(mean/p95)|
|:-|:-:|:-:|:-:|:-:|:-:|:-:|
|**`Sim`** ([`sim_policy_student_phase4.onnx`](src/disaster_recovery/config/sim_policy_student_phase4.onnx))|v4.4/`-0.06 m/s`<br>`574.2 KiB`/`frozen_residual` (`1120`)|**`0.0`**|`91.5%`/`87.3%`|`86.0%`/`86.8%`|**`98.0%`**|`0.091 ms`<br>`0.102 ms`|
|**`Real TB3`** ([`real_tb3_policy_student_phase4.onnx`](src/disaster_recovery/config/real_tb3_policy_student_phase4.onnx))|v3/`-0.08 m/s`<br>`403.8 KiB`/`frozen_residual` (`1120`)|**`0.0`**|`80.5%`/`74.5%`|`73.0%`/`71.8%`|`80.0%`|`0.062 ms`<br>`0.069 ms`|

- **Raspberry Pi 4 실기 온보드 ONNX 지연 실측** ([`benchmark_results/rpi4_onnx_latency_benchmark.json`][r18])
  - Raspberry Pi 4 Model B Rev 1.4 (`aarch64`), Python 3.10.12, `onnxruntime 1.19.2`, `real_tb3_policy_student_phase4.onnx`를 스레드 설정마다 50회 예열한 뒤 1,000회씩 실행해 시간을 쟀다.
  - `threads=1`에서 **mean `2.405 ms` · p50 `1.794 ms` · p95 `5.258 ms` · p99 `13.440 ms` · max `29.487 ms`**. 평균은 10 Hz 제어 주기 예산(100 ms)의 <strong>`2.41%`</strong>다.
  - `threads=4`에서 **mean `2.691 ms` · p50 `1.730 ms` · p95 `5.979 ms` · p99 `19.348 ms` · max `52.906 ms`**.
- **Raspberry Pi 4 실기 CBF-QP 고정 장면 반복 측정 (2026-12-08)** ([`rpi4_cbf_qp_latency_benchmark.json`][r19], [`host_i9_10900x_cbf_qp_latency_benchmark.json`][r20], 스크립트 [`bench_cbf_qp_latency.py`][r33])
  - `DiscreteSoftCBFShield.filter()`의 `solve_time_ms`를 쟀다. 입력 검사, 스캔에서 제약 만들기, PDAS 풀이까지 포함하며, 제어기의 `cbf_mean`/`cbf_max`와 같은 구간이다.
  - `main` `e396edd` 필터 코드, Python 3.10.12, numpy `1.26.4`. 장면마다 1,000회(예열 50회) 반복했다. 같은 스크립트와 입력을 i9-10900X(컨테이너, `taskset -c 10-15`)에서도 돌렸다.
  - 좁은 복도 장면(`test_qp_latency_under_025ms` 입력, `0.22 m` 벽, 동적 2·Ch1 1·Ch2 1)에서 **RPi 4 mean `1.054 ms` · p50 `1.044 ms` · p95 `1.117 ms` · p99 `1.160 ms` · max `1.383 ms`**. 평균은 10 Hz 제어 예산의 <strong>`1.05%`</strong>다. 같은 장면 i9는 mean `0.258 ms` · p95 `0.281 ms` · max `0.325 ms`로, RPi 4가 약 `4.1배` 느리다.
  - 빈 공간 장면(360광선 `3.5 m`, 장애물 없음)에서 RPi 4 mean `0.119 ms` · max `0.226 ms`, i9 mean `0.026 ms`.
  - 3회 반복한 RPi 4 복도 평균은 `1.034-1.054 ms`였다. 측정 전후 CPU는 `1.8 GHz`였다. `throttled=0x50000`은 과거 저전압·스로틀 기록이며, 측정 전후 현재 상태 비트는 0이었다. 두 기기의 출력 `(v, w)`는 기록상 같았다.
  - 정해 둔 입력을 반복한 측정이라, 주행 중 평균(`0.424 ms`, i9 시뮬레이션 호스트)과 같은 종류의 값이 아니다. LiDAR 수신부터 모터 지령까지의 종단 간 지연과 실주행 중 분포는 아직 재지 않았다.

**측정 근거의 범위**

- Pi ONNX 기록(2026-12-01)은 입력 `[1, 1120]`, 413,467바이트 파일, 구성별 예열 50회와 본 측정 1,000회다. 4스레드의 p50은 1.730 ms, p99는 19.348 ms였다. 현재 Real 모델의 이름과 바이트 수는 일치하지만 당시 JSON에 가중치 해시가 없다.
- 고정 장면 CBF 기록의 두 장치는 모두 `e396edd`의 필터 해시 `76797edf`와 일치한다. 두 JSON에서 각 장면의 실제 출력 종류 수는 1개이며 두 장치의 마지막 출력 쌍이 같다. 복도 조건의 평균 1.0535 ms와 0.2575 ms를 반올림해 위에 표시했다. 3회 중 2회의 원본은 남아 있지 않다. 1.034–1.054 ms는 당시 보고한 범위다. 12월 11일 필터 교정 이후의 Pi 실측으로 인용하지 않는다.
- [R8 제어기](#r8-pi), [YOLO 동시 실행][r7], [Robust CBF](#robust-pi)는 서로 다른 코드와 부하다. 평균이나 p99를 합해 한 주기의 기한 충족 여부를 판단하지 않는다.

<details>
<summary><strong>[PNG] · [GIF] Phase 4 V100 Dual-Track 4-Ch CPPO 학습 곡선 및 단계별 롤아웃 진화 (10종) 펼쳐보기</strong></summary>

**(1) V100 학습 곡선**

|`[PNG]` Sim 트랙 학습 곡선 (v4.4, 저장소 선택)|`[PNG]` Real TB3 트랙 학습 곡선 (v3, 저장소 선택)|
|:-:|:-:|
|<img src="docs/images/evidence_phase4_v4_4_full/phase4_cppo_learning_curves_sim.png" width="100%" alt="[PNG] Phase 4 CPPO Learning Curves Sim">|<img src="docs/images/evidence/phase4_cppo_learning_curves_real_tb3.png" width="100%" alt="[PNG] Phase 4 CPPO Learning Curves Real TB3 (v3)">|

**(2) Sim 트랙 단계별 롤아웃 진화**

upd는 학습 갱신 횟수다. 롤아웃은 그 시점의 정책으로 한 번 주행한 기록이다.

|`[GIF]` Early (upd 25)|`[GIF]` Mid (upd 150)|`[GIF]` CBF ON (upd 207)|`[GIF]` Final Student|
|:-:|:-:|:-:|:-:|
|<img src="docs/images/evidence_phase4_v4_4_full/phase4_sim_early_upd25.gif" width="100%" alt="[GIF] Phase 4 Sim Early upd 25">|<img src="docs/images/evidence_phase4_v4_4_full/phase4_sim_mid_upd150.gif" width="100%" alt="[GIF] Phase 4 Sim Mid upd 150">|<img src="docs/images/evidence_phase4_v4_4_full/phase4_sim_cbf_on_upd207.gif" width="100%" alt="[GIF] Phase 4 Sim CBF ON upd 207">|<img src="docs/images/evidence_phase4_v4_4_full/phase4_sim_final_student.gif" width="100%" alt="[GIF] Phase 4 Sim Final Student">|

**(3) Real TB3 트랙 단계별 롤아웃 진화**

곡선은 위의 Real v3이고 아래 단계별 GIF는 `evidence_phase4_v4_4_full`의 별도 Real v4.4다. 아래 Real v4.4의 파일은 해시 첫 부분이 `cb552b0d`라서 위 표의 Real v3와 구분할 수 있다. Real v4.4는 `cbf_v_min=-0.06`, 574.2 KiB로, 당시 TEST 도달률은 CBF OFF / ON 82.0% / 74.5%, Safe SR은 76.5% / 72.5%였다. `upd`는 학습 갱신 횟수다. 한 장면을 보여 주는 영상은 다회 통계의 분모에 더하지 않는다.

|`[GIF]` Early (upd 25)|`[GIF]` Mid (upd 150)|`[GIF]` CBF ON (upd 207)|`[GIF]` Final Student|
|:-:|:-:|:-:|:-:|
|<img src="docs/images/evidence_phase4_v4_4_full/phase4_real_tb3_early_upd25.gif" width="100%" alt="[GIF] Phase 4 Real TB3 Early upd 25">|<img src="docs/images/evidence_phase4_v4_4_full/phase4_real_tb3_mid_upd150.gif" width="100%" alt="[GIF] Phase 4 Real TB3 Mid upd 150">|<img src="docs/images/evidence_phase4_v4_4_full/phase4_real_tb3_cbf_on_upd207.gif" width="100%" alt="[GIF] Phase 4 Real TB3 CBF ON upd 207">|<img src="docs/images/evidence_phase4_v4_4_full/phase4_real_tb3_final_student.gif" width="100%" alt="[GIF] Phase 4 Real TB3 Final Student">|

</details>

<a id="thin-retraining"></a>

#### 얇은 장애물을 추가한 뒤의 재학습과 교차 평가

2026-12-08의 실내 관찰을 반영해 `f55470f`에서 [절차적 환경][r13]을 바꿨다. 유형 0·1·2·4·6에서 자리가 있으면 반경 0.02–0.06 m인 낮은 물체를 최대 2개 더 넣는다. 시작점·목표·경유지와의 이격 조건 때문에 개수는 달라진다. `53c6161`은 `real_tb3`의 관측 반경과 환경 계산을 다시 고쳤다. **같은 시드 번호를 입력해도 환경 코드가 달라지면 같은 장면이라는 보장이 없다.**

12월 11일 19:30부터 12일 00:37까지 별도 `phase4_thin_cppo_20261211_192854`에서 Tesla V100-PCIE-32GB로 재학습했다. Sim과 Real TB3 모두 `cbf_v_min=-0.06` m/s다. 교사 모델은 시드 101·202·303을 써서 각각 22,118,400번 환경과 상호작용하며 학습했다. 트랙당 66,355,200스텝이다. 학습·증류 결과와 ONNX를 저장소와 분리했다.

|항목|Sim 재학습|Real TB3 재학습|
|-|-:|-:|
|에피소드 수/경과 시간|329,944/8,311.8 s|297,536/10,055.3 s|
|교사별 기록된 Safe SR (101/202/303)|64.25/66.50/66.00%|57.75/61.25/56.00%|
|증류 검증 평균제곱오차 (1차→DAgger)|0.000404→0.000252|0.001006→0.000646|
|4채널 1,120차원 학생/추가 채널이 비었을 때 최대 차이|574.2 KiB/0.0|574.2 KiB/0.0|
|ONNX SHA-256 앞 8자리|`014e95b0`|`9804cfe5`|
|CPU 추론 평균/p95|0.0900/0.1011 ms|0.0948/0.1068 ms|

**바뀐 환경에서 같은 400개 시드로 다시 비교한 결과.** 각 행은 TEST 20000–20399의 400회다. 각 칸에서 왼쪽은 CBF를 껐을 때, 오른쪽은 켰을 때의 횟수다. 이 환경의 일괄 계산용 CBF는 ROS 제어기에서 센서 입력을 처리하는 전체 경로와 다르다.

|트랙과 학생|후진 하한 (m/s)|도달|Safe 도달|충돌|시간 초과|
|-|-:|-:|-:|-:|-:|
|Sim 저장소 `dd9d3244`|−0.06|267/264|242/264|99/23|34/113|
|Sim 재학습 `014e95b0`|−0.06|309/280|276/280|53/19|38/101|
|Real 저장소 `351dbf30`|−0.06|223/202|198/201|119/28|58/170|
|Real 재학습 `9804cfe5`|−0.06|251/229|230/229|86/30|63/141|
|Real 저장소 `351dbf30`|−0.08|223/200|198/199|120/27|57/173|
|Real 재학습 `9804cfe5`|−0.08|250/225|229/225|87/31|63/144|

- 재학습 뒤 목적지에 더 자주 도착했지만, 일부 조건에서는 충돌이 늘었다. Real에서 CBF를 켜고 −0.08 m/s를 허용하면 도달은 200회에서 225회, 충돌은 27회에서 31회로 늘었다. CBF를 켰을 때 시간 초과가 늘어나는 경향도 함께 본다.
- `7faccff` 환경에서 저장소 Sim으로 CBF를 끄면 366/400회(91.5%) 도달했다. 위 환경에서는 267/400회(66.75%)다. 재학습 Sim에서 반경 0.060001 m 이하의 저상 물체를 생성 뒤 비활성화한 대조는 367/400회였다. Real 재학습은 같은 대조에서 315/400회였다. 이 대조는 다른 코드 변경이 그대로 남아 있다.
- 별도 Real v4.4 `cb552b0d`로 CBF를 끈 경우 도달은 옛 환경 328/400회, 바뀐 환경 222/400회다. 저장소 Real v3와 구조·계수도 다르다. 다른 조건도 바뀌었으므로 이 차이를 학습의 효과 하나로 설명할 수 없다.
- Real 재학습·CBF 사용·−0.06 m/s에서 1 m 앞 중간 목표를 모든 장면에 쓰면 TEST 도달은 229회에서 218회로 줄었다. 위험 구역 배치에만 적용한 진단은 TEST 239회, VAL 245회에서 254회로 늘었다. 시험 자료를 본 뒤 추가한 탐색 결과이며 채택·배포 근거로 삼지 않는다.

원본은 별도 실행의 `run_train.sh`, `train.log`, `summary.json`, `onnx/`와 `analysis/` 아래 `measurements.jsonl`·`controls.jsonl`·`shield.jsonl`·`subgoal_baseline.jsonl`·`hazard_waypoint.jsonl`이다. 재학습 학생과 저장소 모델의 SHA-256이 다르다. [R8의 비교][r6]도 저장소 Sim 모델을 사용한다.

---

### 2.2 2-Circle Soft CBF-QP 실시간 안전 필터 ([`cbf_safety_shield.py`](src/disaster_recovery/disaster_recovery/cbf_safety_shield.py))

**제어 장벽 함수(Zeroing CBF, ZCBF)**[^ames2017]로 장애물과의 간격이 얼마나 빠르게 줄어드는지 계산한다. TurtleBot3 Burger를 위에서 본 모양을 앞뒤 두 원으로 나타낸다. 속도를 정하는 기본 주기는 **10 Hz**($`\Delta t = 0.1\,\text{s}`$, $`\gamma_j \Delta t \in \{0.3, 0.6, 0.8\} \lt 1`$)다. 속도 상한과 하한을 지키면서 원래 명령에서 벗어난 정도와 간격 조건을 어긴 정도를 함께 줄인다. 이 계산을 2차 계획법(QP)으로 푼다.

장애물과의 여유를 나타내는 값을 $h$라 쓰자. $\gamma$는 여유가 줄어드는 속도를 제한하는 양의 계수다. 두 원과 각 장애물의 조합에서 모두 $h\ge0$인 상태를 모은 집합이 $\mathcal{S}_{\text{safe}}$다. 연속시간의 이상적인 조건 $\dot h+\gamma h\ge0$을 계속 만족하면 $h(t)\ge h(0)e^{-\gamma t}$다. 실제로는 조건을 조금 어기는 명령도 허용한다. 일정한 간격으로 명령을 갱신하며 센서에도 오차가 있다. 따라서 이 식만으로 실제 충돌이 없다고 결론낼 수 없다.


**① 전·후 오프셋 원 중심 및 차동구동 속도** ($`i \in \{f, r\}`$, 반경 $`r_c = 0.098\,\text{m}`$, $`l_f = +0.020\,\text{m}`$, $`l_r = -0.060\,\text{m}`$)

$`(x_r, y_r, \theta)`$는 로봇의 위치와 방향이다. $`p_i`$는 각 원의 중심 위치, $`\dot{p}_i`$는 그 속도다. 뒤쪽 원의 중심까지의 거리는 양수로 저장한다. 계산할 때는 뒤쪽이므로 음수를 쓴다.

$$
p_i(x) = \begin{bmatrix} x_r + l_i \cos\theta \\ y_r + l_i \sin\theta \end{bmatrix}, \qquad \dot{p}_i(x, u) = \begin{bmatrix} v\cos\theta - l_i\omega\sin\theta \\ v\sin\theta + l_i\omega\cos\theta \end{bmatrix}
$$

**② 제어 장벽 함수 및 동적 장애물 속도항 포함 시간 미분**

$`h_{ij}`$는 원 $`i`$와 장애물 $`j`$의 중심거리 제곱에서 보호 반경 제곱을 뺀 값이다. 양수면 계산상 경계 밖, 음수면 안이다. $`o_j(t)`$는 장애물의 위치다. 다음 식은 계산하는 동안 반경이 같다고 본다. 위치 추정 오차가 커져 보호 반경을 늘려야 한다면 그 영향도 따로 계산해야 한다.

$$
h_{ij}(x, t) = \bigl\lVert p_i(x) - o_j(t) \bigr\rVert^2 - r_{\text{safe},j}^2, \qquad \dot{h}_{ij}(x, u, t) = 2\bigl(p_i(x) - o_j(t)\bigr)^\top\bigl(\dot{p}_i(x, u) - \dot{o}_j(t)\bigr)
$$

**③ 쌍별 독립 완화 변수 기반 2-Circle Soft CBF-QP**

두 원 $`i \in \{f, r\}`$과 장애물의 각 쌍 $`(i, j)`$에 독립적인 완화 변수 $`\delta_{ij} \ge 0`$을 둔다. 같은 각속도에서 앞뒤 원의 중심이 움직이는 거리가 다르다. 이를 고려해 처음에는 앞쪽 조건을 어길 때의 벌점을 뒤쪽의 두 배로 둔다. 그 관계는 $`p_{\delta,fj} = 2\,p_{\delta,rj}`$다. 기준 명령은 $`(v_{\text{ref}}, \omega_{\text{ref}})`$다. 먼저 시간의 흐름이 연속일 때의 식을 보인다.

$$
\min_{u = (v, \omega),\; \delta_{ij} \ge 0} \; w_v (v - v_{\text{ref}})^2 + w_\omega (\omega - \omega_{\text{ref}})^2 + \sum_{i \in \{f, r\}} \sum_j p_{\delta,ij}\,\delta_{ij}^2
$$

$$
\text{s.t.} \quad \dot{h}_{ij}(x, u, t) + \gamma_j\,h_{ij}(x, t) \ge -\delta_{ij}, \qquad v \in [v_{\min}, v_{\max}], \qquad \lvert\omega\rvert \le \omega_{\max}
$$

**④ 실제 제어 주기의 계산**

간격을 얼마나 빨리 줄일 수 있는지 정하는 감쇠율은 $`\gamma_{\text{dyn}} = 3.0 \lt \gamma_{\text{static}} = 6.0 \le \gamma_{\text{gas}} = 8.0\,\text{s}^{-1}`$다. 10 Hz에서 $`\gamma_j \Delta t \in \{0.3, 0.6, 0.8\} \lt 1`$이다. 코드는 한 번 명령을 보낸 뒤 다음 명령까지 같은 속도를 유지한다고 보고 $`\tilde{\gamma}_j(\Delta t) = (1 - e^{-\gamma_j \Delta t})/\Delta t`$와 곡률·미끄러짐 여유항 $`\varepsilon_{\Delta t,\text{slip},ij}`$을 쓴다. `_apply_cbf_safety_shield`가 넘기는 시간은 `1 / max(1, cbf_inner_loop_hz)`다. 실제 명령 간격은 지연에 따라 길어질 수 있다.

|입력|보호 반경과 계산 범위|후방 원 기본 벌점|
|-|-|-:|
|정적 LiDAR|센서 x 위치 −0.032 m를 반영한다. 0.12 m부터 1.20 m까지의 점을 0.10 m 복셀로 묶고 가까운 대표점 최대 16개를 쓴다. 반경은 0.098 + 0.015 + 0.020 = 0.133 m다.|2,000|
|저상 물체 Ch1|차체 원 반경 + 물체 반경 + 0.05 m다. 보호 반경 밖 1.50 m까지 포함한다.|2,000|
|위험 구역 Ch2|차체 원 반경 + 구역 반경 + 0.05 m다. 1.50 m 한계와 아래 가스 예외를 적용한다.|400|
|동적 물체|차체 원 반경 + 추정 반경 + 0.04 m + `min(0.14, 1.2 × √max(0, λmax))`다. λmax는 추정 위치가 가장 크게 흔들리는 방향의 분산이다. 보호 반경 밖 2.20 m까지 포함한다.|5,000|

장애물의 위치를 로봇에서 본 좌표 $(x_b,y_b)$, 속도를 같은 축으로 돌린 값 $(v_x,v_y)$로 쓴다. 로봇이 움직여서 달라지는 상대속도와는 구별한다. $d_x=l_i-x_b$, $d=\sqrt{d_x^2+y_b^2}$, $T=\Delta t$다. 정적 물체는 속도와 가속도 항이 0이다. 움직이는 물체는 속력을 최대 1.0 m/s로 잘라 쓴다. 가속도 한도 $a_o$는 0.40 m/s²로 설정했다.

$$
\begin{aligned}
A &= (-2d_x,\;2l_i y_b), \qquad A u \le b+\delta_{ij},\\
b &= \tilde\gamma_j(T) h_{ij}-2(d_x v_x-y_b v_y)-m,\\
m_{\mathrm{kin}} &= d\bigl[2\epsilon_{\mathrm{slip}}+
(\lvert v_{\max}\omega_{\max}\rvert+\lvert l_i\rvert\omega_{\max}^2+a_o)T\bigr].
\end{aligned}
$$

- 정지한 물체와 의미 정보로 추가한 구역에는 위 여유값 $m=m_{\mathrm{kin}}$을 쓴다. 미끄러짐 설정은 클래스 기본 0.005 m/s, Sim 0.015 m/s, Real 0.020 m/s다.
- `adc2b1c`의 동적 행은 $m_{\mathrm{kin}}$과 $(v_{\max}+\lvert l_i\rvert\omega_{\max}+a_oT)T+0.06$ 중 큰 수를 쓴다. 코드의 0.06은 `dynamic_graze_buffer_m`라는 길이 여유다. 이 식은 m 단위인데 첫 식은 m²/s다. 두 수의 단위가 다르다. 주석은 이를 경험적 하한으로 설명한다. 물리적으로 유도한 보장값으로 해석할 수 없다.
- 앞에서 물체가 다가오거나 옆으로 빠져나갈 상황이면 뒤쪽 원에서 회전의 영향을 0으로 둔다. 물체와 가장 가까워질 지점(CPA)을 따지는 조건에 따라 전진 속도의 영향도 바꾼다. 이 경우 실제 제약 행과 위 미분식이 달라진다. [후속 연구][r4]에서 이 차이를 검토했다.

**⑤ 풀이와 계산 시간**

- 기준 속도에서 얼마나 벗어났는지 평가하는 가중치는 $`w_v = 1.0`$, $`w_\omega = 0.05`$(실차 `0.12`)다. 직전 명령을 기억할 때는 속도가 갑자기 바뀌어도 벌점을 준다. 동적 물체의 기본값은 선속도 0.25·각속도 0.01, 정적 물체의 각속도는 0.30이다.
- 각 제약을 얼마나 어겼는지는 $\delta=\max(Au-b,0)$으로 바로 구할 수 있다. 그래서 선속도와 각속도만 남겨 NumPy로 $`2\times 2`$ 연립방정식을 푼다. PDAS(Semismooth Newton)와 Armijo 선탐색을 쓴다. 기본 반복 상한 25회, 최적성 잔차 허용치 `kkt_tol = 1e-9`다. **최적해도 양의 완화량을 가질 수 있다.**
- Phase 4 100회 당시 i9 호스트의 `cbf_mean = 0.424 ms`, `cbf_max = 17.8 ms`다. [Pi 측정](#r8-pi)과 [하드 제약 연구][r8]는 입력과 구현이 다르다.

**⑥ 후진 제한과 가스 탈출**

- `prefer_no_reverse`는 횡단 중 `HOLD`·`DASH`·`DASH_FALLBACK`일 때 켠다. 모든 물체를 $`h \ge 0`$과 $`h \lt 0`$으로만 나누지 않는다. `min_h_dynamic >= 0`이고 `min_h_static >= -0.002`이면 이 경로에서 선속도 하한을 0으로 올린다. 가스 장벽은 이 검사에 쓰지 않는다. 옆으로 빠져나갈 때나 뒤에 벽이 가까울 때(기본 0.165 m 미만)도 별도 조건에 따라 후진이 막힌다.
- `mq2_escape`는 `enable_mq2_lifo_escape`가 켜져 있고 `GAS_HAZARD` 허용 표식이 있는 구역에서 $`h_{\min} \lt 0`$일 때 검사한다. `person`·`AUDIO_DISTRESS`와 허용 표식 없는 튜플은 제외한다. $`h_r`$은 가스 구역 반경(기본 `0.55 m`), $`r_c = 0.098\,\text{m}`$는 차체 원 반경, $`m_{\text{sem}} = 0.05\,\text{m}`$는 여유 `semantic_margin`이다.
  1. 로컬 MQ-2 표식이 있으면 로봇 중심 거리 $`d \lt h_r`$에서 작동한다.
  2. 저장한 원격 구역을 포함해 $`d \lt \mathrm{clip}\bigl(h_r - r_c - m_{\text{sem}},\; 0.50\,h_r,\; 0.75\,h_r\bigr)`$인 깊은 내부에서도 작동한다.
- 구역 바깥 여유 구간($`h_r \le d \lt r_{\text{safe}}`$)은 일반 Ch2 제약을 유지한다. 탈출 대상 구역은 해당 행을 빼고 `_select_safe_lifo_waypoint`로 진행 목표를 바꾼다. 기본 가스 반경과 여유를 넣으면 깊은 내부의 문턱은 0.402 m, 보호 반경은 0.698 m다.

**가스 구역에서 경유지를 고르는 순서.** 로봇에서 가스 중심까지의 거리를 $d$, 경유지까지를 $L$로 두자. 경유지 방향과 가스 중심 방향이 이루는 각도의 코사인은 $c$다. 현재 위치에서 경유지 쪽으로 선분을 따라 $s$만큼 가면 가스 중심까지의 거리 제곱은 $(s-dc)^2+d^2(1-c^2)$이다. 이 선분이 구역 안을 가로지르는지 확인하는 검사(chord 검사)에서 중심과 가장 가까운 지점은 $s=\min(L,\max(0,dc))$에 있다.

1. 제어기는 저장한 경유지 스택을 넘긴다. 최근에 저장한 경유지부터 좌표가 유효하고 $L>0.05$ m인 후보를 찾는다. 각 탈출 구역에서 $d>0.12$ m일 때 $c>0.20$인 후보를 제외한다. $c>0$이면 선분의 최소 거리가 $\min(d-0.02,h_r)$ m보다 작아도 제외한다. $d\le0.12$ m이면 그 구역의 방향과 선분 검사를 건너뛴다.
2. 검사를 통과하고 모든 보호 반경을 벗어난 첫 후보를 고른다. 그런 점이 없으면 각 후보에서 가장 불리한 구역까지의 여유를 비교한다. 그중 가장 큰 값이 −0.10 m를 넘을 때만 그 후보를 쓴다.
3. 그다음에는 구역 중심에서 바깥으로 향하는 단위 벡터를 더한다. 기본 크기의 구역 하나에서는 0.948 m 떨어진 곳을 목표로 한다. 방향을 더한 결과의 크기가 $10^{-4}$ 이하면 앞서 선분 검사에서 제외한 경유지를 다시 쓸 수 있다. 쓸 점이 없으면 정면을 택한다.
4. 별도 인자 `safe_escape_wp`를 넘기면 유한한 좌표, 로봇과 $10^{-4}$ m 초과 간격, 각 구역 중심에서 $h_r$ 이상 거리만으로 먼저 채택할 수 있다. 저장소 제어기는 이 인자를 쓰지 않는다. 목표를 정해도 그곳까지 부딪히지 않고 빠져나갈 수 있는지는 검증하지 못했다.

**⑦ 초근접 광선, 초기화와 모터 보정**

- `_apply_near_ray_latch`는 LDS-01의 양수 반환 $`0 \lt r \lt 0.120\,\text{m}`$을 `0.120 m`로 고정한다. `0/inf/nan` 등 누락 시에는 최근의 가까운 값을 기억하는 장치(래치)가 켜져 있으면 `last_r`을 다시 쓴다. `TTL=6`에서 시작해 누락 중 기준 위치에서 0.03 m 이상 움직이거나 0.08 rad 이상 돌았을 때만 줄인다.
- 0.12 m 이상 0.185 m 미만에서는 두 원 중심 중 더 가까운 쪽까지의 거리가 `r_safe_static + 0.004 m` 이상이면 `TTL=0`으로 풀고 실측값을 보존한다. 0.185 m 이상도 풀린다. 에피소드가 바뀌면 [`recovery_controller.py`][r11]의 `cb_reset_episode`에서 트래커·CBF·스케줄러·시맨틱 캐시를 함께 초기화한다. 이전 메시지의 재유입 문제는 [실험 하네스][r3]에서 따로 다룬다.
- **`03bd890`의 실차용 교정**은 §3의 기존 벤치마크 뒤에 들어갔다. 같은 정적 물체에서 나온 두 원의 행을 위아래로 쌓은 행렬을 $A_{fr}$라 하자. 장애물이 바로 옆(`x_b ≈ 0`)에 있으면 두 원에서 구한 속도 조건이 서로 반대 방향에서 명령을 제한한다. 두 행은 거의 평행해지고 행렬식은 0에 가까워진다(`det ≈ 0`). 이 행은 속도에 따른 장벽 함수의 변화율(Lie 미분)에서 구한다.

$$
\det A_{fr}=4x_b y_b(l_r-l_f),\qquad
x_b=0\ \Longrightarrow\ A_r=-3A_f.
$$

기본 치수에서 뒤쪽 원의 위치에 음수를 붙여 계산했다. MATLAB에서 식을 미분해 확인한 결과 바로 옆에서는 뒤쪽 행이 앞쪽 행의 음수 배가 된다. `lateral_singularity`는 `A`를 바꾸지 않는다. 정적 장애물이 보호 반경을 침범하고 $\lvert y_b\rvert>0.03$ m이면 거리, 행렬식과 앞뒤 위치를 이용해 보정 강도 $s\in[0,1]$를 정한다. 뒤쪽 제약을 어겼을 때의 비용 계수 `p_vec[rear]`를 $1-0.95s$배로 줄인다. 속도 변화 비용도 조정해 `±ω` 진동을 줄이려는 설계다.

- `apply_motor_deadzone`으로 정지마찰을 보상한 뒤 `enforce_post_deadzone_safety()`가 속도 범위와 최근 제약 행을 검사한다. 보정 전 명령을 $u_c$라고 하자. 각 조건에서 보정 뒤 위반이 기존 위반보다 커지는지 $Au-b\le\max(Au_c-b,0)+10^{-6}$으로 확인한다. 실패하면 한 성분을 0으로 한 명령, 정지, 범위 안으로 제한한 원래 명령을 검토한다. 보정 전부터 있던 위반이 남을 수 있다.

---

### 2.3 5 Hz 스캔 / 10 Hz 비파괴 외삽 CV+Harmonic IMM & 정적 벽체 조각 공선성 필터 ([`dynamic_tracker.py`](src/disaster_recovery/disaster_recovery/dynamic_tracker.py))

여러 운동 모형을 섞어 물체의 위치를 예측하는 상호작용 다중 모델(IMM)[^blom1988]에서 착안했다. 속도가 점차 줄어드는 직선 운동(감쇠 등속, CV)과 1차원 축을 따라 왕복하는 운동(Harmonic)을 함께 고려한다. `dynamic_tracker.py`의 `imm`은 이 프로젝트의 경량 구현을 가리킨다. 관측한 위치들을 따라 주 이동 방향을 찾는다. 두 모형 중 관측과 잘 맞는 쪽에 더 큰 비중을 준다. 왕복 모형은 맞춰야 할 값이 더 많아 그만큼 감점한다(BIC 벌점). 전이확률 행렬로 여러 필터의 초기 상태를 매번 섞는 고전적 IMM 절차와는 차이가 있다.

- **`LDS-01`의 5 Hz 스캔과 10 Hz 예측.** `scan.header.stamp`가 같은 스캔(차이 1 ns 이내)은 다시 관측한 것으로 세지 않는다. 저장된 위치·속도와 오차 정보, 관측 이력을 그대로 두고 현재 시각의 상태만 예측한다. 시각이 1 ms 넘게 역행하면 트랙을 비운다. 두 기준 사이의 작은 역행은 최소 간격 1 ms로 처리한다.
- **동적 트랙 확정.** 기본값은 연속 관측 5회 이상, 속력 0.12 m/s 이상, 지름 0.20 m부터 0.55 m까지, 순변위 0.08 m 이상이다. 회전 속력 0.45 rad/s 초과 시 순변위 하한을 `max(confirm_min_disp_m, 0.25 m)`로 올린다. 스캔에 오염 표시가 있거나 갑자기 튀는 값의 비율이 0.03 이상이면 새 동적 물체로 확정하는 일을 제한한다.
- **벽체 조각 필터.** 레이저가 비스듬히 지나며 벽 일부를 빈칸으로 바꾸면 벽 조각이 따로 움직이는 물체처럼 보일 수 있다. `_is_static_wall_fragment`는 양끝 정적 연결, 한쪽 인접점의 수직 거리 0.035 m 미만, 평탄도 `spread_ratio < 0.008`과 연장한 벽의 길이를 분기별로 검사한다. 양끝이 떨어져 있으면 바로 검사를 끝낸다($`O(1)`$). 점 $k$개가 일직선에 놓였는지 확인하는 비용은 점 수에 비례한다($`O(k)`$). §3.4 정적 시맨틱 월드에서 기록한 `max_dyn`은 <strong>`2 → 0`</strong>이었다. 한 번에 잡힌 트랙이 가장 많을 때의 값이다. 전체 오탐 건수를 합친 값과 구분한다.

**4.5 s 예측을 검증한 범위**

[`test_dynamic_tracker.py`](src/disaster_recovery/test/test_dynamic_tracker.py)의 `test_imm_harmonic_crossfire_and_gauntlet_5hz_prediction`은 잡음 표준편차 0.01 m, 누락 확률 0.06인 합성 스캔 75개를 쓴다. 5.0 s 이후 확정된 관측에서 $`\tau = 4.5\,\text{s}`$ 뒤의 예측 위치와 실제 위치 사이 거리(FDE)를 구해 평균한다. 다음은 당시 트러블슈팅 기록 F-21의 측정값과 테스트 코드의 통과 기준이다.

|시험과 시드|진폭과 각주파수|기록한 평균 FDE|기준|
|-|-|-:|-:|
|`crossfire`형 2026|$`A=0.38\,\text{m},\,\omega=0.95\,\text{rad/s}`$|23.7 mm|`< 8 cm`|
|`gauntlet`형 2027|$`A=0.93\,\text{m},\,\omega=0.45\,\text{rad/s}`$|8.75 cm|`< 20 cm`|

측정 기록의 평균은 `0.184-0.287 ms`다. `< 0.50 ms/tick`은 스캔을 받은 주기와 그사이의 주기를 번갈아 120번 계산해 평균을 비교한다. 앞으로의 위치를 예측하는 시간도 포함한다. 원시 시간열과 실차에서의 최악 지연은 확인하지 못했다.

---

### 2.4 기하 조건부 시공간 회피 분리 (`CrossingLaneScheduler` + 축방향 스윕/시맨틱 A\*)

속도 장애물의 시공간 회피 원리[^fiorini1998]를 참고했다. 장애물이 주로 움직이는 방향 $`\hat{u}`$를 로봇이 바로 앞에서 갈 방향 $`\hat{d}_{\text{path}}`$과 멀리 보고 갈 방향 $`\hat{d}_{\text{macro}}`$에 각각 비교한다. 통로 폭도 잰다. 맵 이름으로 동작을 고르지 않는다. 경로를 찾는 과정에서 장애물 비용을 반영하고, 횡단 스케줄러가 활성화되면 명목 속도 $`(v_{\text{ref}}, \omega_{\text{ref}})`$를 우선 지정한다.

**① 협소 개구부 횡단** · [`crossing_lane_scheduler.py`](src/disaster_recovery/disaster_recovery/crossing_lane_scheduler.py)의 `CrossingLaneScheduler`

- **진입.** `dynamic_crossfire_alley`형에서 $`\lvert\hat{d}_{\text{path}} \cdot \hat{u}\rvert \le 0.55`$ 및 $`\lvert\hat{d}_{\text{macro}} \cdot \hat{u}\rvert \le 0.60`$을 검사한다. 격자나 레이저로 벽을 볼 수 있을 때는 양쪽 벽이 모두 보이고 통로 폭이 `< 1.85 m`여야 한다. 자료가 없을 때는 폭을 확인하지 않고도 진행할 수 있다. 이미 횡단 대상으로 선택한 물체에는 두 방향의 기준을 0.80까지 완화할 수 있다.
- **사전 정렬(`APPROACH`, 코드의 `APPROACH_ALIGN`).** 0.04 m 간격으로 통로를 살피며 양쪽 벽에서 0.18 m씩 떨어진 진행선을 찾는다. 공간이 부족하면 $`\ge 0.17\,\text{m}`$를 다시 시도하고 그래도 안 되면 중점을 쓴다. $`y = \pm 0.38\,\text{m}`$, 벽 이격 $`0.195\,\text{m}`$는 폭 1.15 m인 대칭 통로에서의 예다. 대기 위치는 장애물 반경에 `hold_standoff_m = 0.38`을 더해 정한다.
- **`HOLD`.** 기본 간격 0.15 s로 출발 후보를 6.75 s까지 찾고 각 후보의 횡단을 30구간(4.5 s) 예측한다. 늦게 출발할수록 더 먼 미래를 예측해야 한다. 저장소 코드는 처음 31개 시각의 오차 여유를 늦은 출발에도 그대로 쓴다. [후속 교정](#r8-revisions)에서 위치와 예측 시각을 다시 검토했다.
- **`DASH`와 `DASH_FALLBACK`.** 위치 예측의 오차가 충분히 작고, 지금 출발해도 여유가 있으며, 방향 차이가 0.30 rad 이내일 때 출발한다. 별도로 5.5 s부터 10.0 s까지의 대기 한도, 방향 오차 0.35 rad 이내와 상대 여유 또는 추가 대기 조건을 쓰는 출발 분기가 있다. 이 분기는 정상 출발 창이 닫혀 있어도 작동한다.
- **장기 대기.** 반경 0.85 m 안에서 누적 대기 `max_zone_hold_s = 14.0 s`에 도달하면 대기를 해제하고 `zone_cooldown_s = 4.0 s` 동안 재진입을 제한한다. 개발 당시 출발 창 `33.9%`, 최장 대기 `2.19 s`의 원시 로그는 보존되지 않았다. [`test_phase4_batch_regression_fixes.py`][r34]의 `test_stepB_*`·`test_crossing_scheduler_*`가 검사하는 사례와 구별한다.

> [!TIP]
> **2D 측면 레인과 IMM 출발 시점 비교 (GitHub Pages)**
>
> [![2D 측면 레인 · IMM 위상 스케줄링 인터랙티브 시뮬레이터](docs/images/evidence_phase4/crossing_lane_simulator_preview.png)][r35]
>
> [브라우저에서 실행][r35] · [저장소의 HTML](docs/demos/crossing_lane_simulator.html)
>
> 1. <strong>`1D 중앙선 + IMM (기존)`</strong>에서 중앙선($`y = 0`$)의 기본 출발 가능 비율은 `0%`다.
> 2. <strong>`반응형 + 등속 CV`</strong>에서 왕복 운동을 등속 직선 운동으로 예측할 때 통과 도중 간격이 어떻게 바뀌는지 확인하라.
> 3. <strong>`2D 측면 레인 + IMM (신규)`</strong>에서 양쪽 차선($`y = \pm 0.38\,\text{m}`$)을 선택할 수 있다. `v_obs`와 `초기 위상 바꿔 재실행`으로 조건을 바꿀 수 있다.
>
> 미리보기 그림과 HTML에 미리 적힌 비율은 `37.8%`다. `A=0.38 m · T=6.63 s`일 때 출발 시점 180개 중 68개에서 한쪽 이상 통과할 수 있다. 현재 코드 기본값 `A=0.45 m · T=7.85 s`에서는 84/180개(`46.7%`)다. 두 조건 모두 물체의 최대 속력 0.36 m/s, 직진 0.20 m/s, 4.75 s 동안 0.05 s 간격, 거리 기준 0.370 m로 계산했다. 이 예시는 예측 불확실성과 조향을 포함한 제어기의 주행 성적과 구분한다.

**② 축방향 왕복 장애물의 비용** · [`local_grid_planner.py`][r12]의 `_cm_dynamic_obstacles`

- `dynamic_gauntlet`형에서 $`\lvert\hat{d}_{\text{path}} \cdot \hat{u}\rvert \ge 0.65`$이고 진폭이 $`\ge 0.06\,\text{m}`$이면 왕복하는 물체가 지나가는 띠 모양 영역의 경로 비용을 높인다. 이 계산을 할 때 횡단 스케줄러가 꺼졌는지 따로 확인하지 않는다.
- 반폭 `band_half_w` = $`r_{\text{track}} + 0.34 \approx 0.52\,\text{m}`$다. $`r_{\text{track}} = \max(0.10\,\text{m},\, r_{\text{obs}})`$이고 예시 기둥 반경은 약 0.18 m다. 옆으로 돌아갈 공간이 보이면 비용의 가중치를 `w_band = 3.8 (> max_soft 3.6)`로 둔다. 그렇지 않으면 1.8로 낮춘다. 이 비용을 넣을 때 통행 금지 격자 자체를 늘리지는 않는다.
- `recovery_controller.py`의 동적 접근 감속은 CBF가 켜지고 `sem_prox < 0.10`인 명령 혼합 경로에서 작동한다. Ch1·Ch2 입력이 없고 스캔 오염 표시가 없을 때 전방 ±60°의 확정 트랙을 본다. `d_dyn < 0.85 m`, 장애물 자체의 접근 성분 0.05 m/s 초과, 상대 접근 속도 `closing > 0.25 m/s` 등 조건을 만족하면 명목 선속도를 `0.09 m/s`와 A\* 기준 속도의 0.85배 중 작은 값 이하로 제한한다.
- [`test_phase4_batch_regression_fixes.py`][r34]의 Step B는 비용맵 시간 증가분과 IMM·스케줄러 평균 시간을 더해 `< 1.0 ms`인지 검사한다. 150회씩 측정하는 합성 시험이다. 과거 기록 `0.3283 ms`의 원시 로그는 확인하지 못했다.

**③ 시맨틱 미션 A\* 비용**

`recovery_params.yaml`과 `recovery_params_real.yaml` 모두 `enable_semantic_astar_cost: false`가 기본값이다. 물체 종류를 경로에 반영하는 시험에서는 `true`로 바꾼다. 그러면 저장된 저상 물체와 위험 구역 정보를 격자에 넣는다. RL 입력 및 CBF의 사용 여부는 별도 설정이다.

- Ch1은 `max(0.05 m, 물체 반경) + 팽창 거리`까지 막는다. 좁은 곳에서 길을 다시 찾을 때는 장애물을 0.055 m만큼 더 넓게 본다. 추가 0.16 m에 걸쳐 비용을 10에서 0으로 줄인다.
- Ch2는 중심에서 비용 18, `max(0.15 m, 구역 반경) + 0.22 m`에서 0이 된다. 다른 비용과 겹치면 큰 값을 쓴다. Ch2만으로 해당 칸을 막지는 않는다.

**④ 실주행용 로컬 플래너와 조향 교정(`03bd890`)**

- 2D 지도를 가로와 세로로 나눠 장애물까지 직선거리의 제곱을 구한다. 빈 공간에 잘못 들어가던 `soft_cost=5.0`을 고쳤다. 로봇 주변에서 팽창한 차단 셀을 조건부로 다시 열 때는 여전히 5.0 이상을 부여한다.
- A\*의 Pass A에서 지름길과 뒤쪽 경유지 탐색 시간을 분리했다(`hard_deadline = plan_deadline + fallback_budget_sec`). 지름길을 찾는 데 시간이 많이 걸려도 다음 경유지를 확인할 시간을 더 준다. 따라서 이 식으로 전체 계산 시간을 제한할 수는 없다. `ROTATE_ALIGN` 전환 조건과 측면 끼임(`_side_pin_since`), 반복 진동(`stuck_by_oscillation`) 감지를 보강했다.
- 열린 코너에서 `front_min >= 0.40 m`, `|w_astar_ref| >= 0.35` 등 조건을 만족하면 4-Ch RL과 A\*가 서로의 조향을 상쇄하지 않도록 보정한다. 기준 방향 성분이 0.55배 미만일 때 0.60배 이상을 남긴다. `[PLANNER_DIAG]`에 진단 정보를 기록한다.
- `recovery_controller.py`와 `aruco_docking.py`는 하트비트 복구·백업 타임아웃·에피소드 초기화 시 `cancel_aruco_docking()`으로 취소 신호(`/aruco/dock_trigger=False`)를 보낸다. 도킹 상태 밖의 지연된 `/aruco/dock_complete`는 무시한다.

---

### 2.5 순수 관측 2분기 2D LiDAR SVD ICP ([`recovery_controller.py`](src/disaster_recovery/disaster_recovery/recovery_controller.py) `perform_scan_matching_correction`)

2D ICP는 지금 스캔한 점과 경유지에서 기록한 점 중 서로 대응하는 쌍을 반복해서 찾는다. 특잇값 분해(SVD)를 이용해 두 점 집합을 맞추려면 얼마만큼 옮기고 돌려야 하는지 계산한다.

1. **기준 스캔.** 출발 스캔이 있고 출발점 추정 거리가 `max(docking_dist_th, 0.80 m)` 이내이면 `is_start_match`로 전환한다. `real_scan_cloud`라는 이름은 실물 로봇을 가리키지 않는다. 점이 15개 이상이고 분포가 한 점에 몰리지 않았는지(공분산 대각합 1e-6 초과) 확인한 값이다. 공분산의 큰 고윳값이 1e-6을 넘고 작은 값과 큰 값의 비가 0.045 미만이면 보정을 건너뛴다.
2. **대응점 탐색.** 위 조건의 점군에서 기본 문턱은 0.20 m, 반복 상한은 8회, 최소 내점 수는 `max(25, int(0.68 × min(점 수, 120)))`다. 출발점에서 점을 맞추는 데 실패하고 튄 값의 비율이 `spike_ratio < 0.03`이면 0.38 m까지 넓혀 재시도한다. 마지막에는 다시 0.20 m 안에 들어온 점만 세어 평가한다. 이것이 거친 탐색 뒤 정밀 판정(coarse-to-fine)을 하는 조건이다.
3. **관측 품질.** `real_scan_cloud`에서 `spike_ratio >= 0.03`, `icp_inlier_ratio < 0.65`, `icp_mean_err > 0.08 m` 중 하나라도 성립하면 오염으로 분류한다. `smoke_lidar_noise_prob`는 `perform_scan_matching_correction`에서 읽지 않는다. 시뮬레이션용 잡음을 넣는 `cb_scan`에는 남아 있다. 튀는 값을 거르도록 설정하지 않으면 `spike_ratio`는 실제 오염 정도와 관계없이 0으로 기록된다.
4. **보정 한계.** 출발점에서 정합 성공·오염 없음·`inliers >= 25`이면 `max_p_jump = 0.38 m`, `drift_cap = 0.42 m`를 적용한다. 그 밖의 출발점 정합은 `max_p_jump = 0.12 m`, `drift_cap = 0.16 m`다. 도중 경유지는 각각 0.13 m와 0.14 m다. 한 번에 고치는 위치는 첫 값보다 작아야 한다. 방향은 0.14 rad 미만만 바꾼다. 누적된 차이가 두 번째 값보다 크면서 전보다 더 커지는 보정은 버린다. 회전 누적 보정의 절댓값이 0.06 rad를 넘고 전보다 커져도 기각한다. 오염이나 y축 판별 제한이 있으면 기존 `corr_y`와 회전 보정값을 유지한다.

**어떤 점으로 어느 방향을 보정하는가.** [제어기][r11]는 현재 점이 20개 이상이면 2.5 m 내 확정 동적 물체의 반경에 0.18 m를 더한 영역을 제외한다. 18점 이상 남을 때만 적용한다. [정합 함수](src/disaster_recovery/disaster_recovery/scan_matching.py)는 양쪽에서 최대 120점씩 사용한다. `real_scan_cloud` 조건을 벗어나면 기본 대응 거리 0.35 m, 최소 내점 15개를 쓴다. 마지막에 충분한 수의 점이 맞고 그 점들의 평균 거리가 0.15 m보다 작아야 정합 성공이다.

출발점에서 점이 16개 이상이고 길이 0.02 m 초과 0.35 m 미만인 이웃 선분이 10개 이상이면 전체 지도 축으로 바꾼 선분의 가로·세로 변화량으로 $h_{yy}=\mathrm{mean}(\Delta x^2/(\Delta x^2+\Delta y^2))$를 구한다. 0.04 미만이면 y 방향 보정을 막는다. 선분 검사를 못 하면 y축 분산이 전체 분산의 0.08 미만인지 본다. 두 검사가 같은 결과를 내지는 않는다. 벽을 따라 점들이 길게 늘어선 방향과 벽에 수직인 방향이 다르기 때문이다. [R2·R3 검토](#stage6-review)에서 이 문제를 다뤘다.

[`test_phase4_batch_regression_fixes.py`][r34]의 `test_stepA2_*`는 시뮬레이션 파라미터 의존 여부와 30 cm급 드리프트 사례 등을 검사한다. 과거 개발 수치 `54/54`·`0/40`은 원시 로그가 없다. §3의 `smoke_lidar_corruption` Sim과 Real-ONNX 합계 20/20회는 당시 주행 판정이다. 보정한 위치가 실제로 맞는지, 응답이 없는 광선이 지나간 곳을 빈 공간으로 봐도 되는지는 [별도 검토][r4]에서 다룬다.

<a id="onboard-yolo"></a>

### 2.6 통신 단절 뒤 RPi 4 온보드 YOLO26n 저상 장애물·조난자 탐지 ([`onboard_yolo_ncnn_node.py`](src/disaster_recovery/disaster_recovery/onboard_yolo_ncnn_node.py))

> **검증한 범위.** 2026-12-08까지는 v3의 학습·변환·호스트 재생과 같은 구조의 모델을 사용한 Pi 속도 측정이 중심이었다. 12월 9일에 실차 시작 경로를 연결했다. 12월 15일에는 Pi의 v5 가중치와 격리한 R8 코드로 단절 전환, 영상 재생, 제어기 전달과 동시 부하를 측정했다. [§7.8의 모델별 결과][r7]를 참조하라. **실물 주행 중 통신을 끊어 탐지부터 회피까지 확인하는 4단계 시험은 미검증이다.**

[노드 설계][r36] · 트러블슈팅 `#55`(데이터·학습), `#56`(노드), `#59`(v3·카메라·재생), `#64`(데이터 교정), `#66-68`(의자·배낭) · [학습 기록 `results.csv`](benchmark_results/learning_curve_histories/onboard_yolo_v3/results.csv) · [`render_onboard_yolo_figures.py`](scripts/yolo/render_onboard_yolo_figures.py)

**통신 단절 중의 관측 공백**

통신이 끊겨 관제 PC의 YOLO26n과 `semantic_map_node`가 새 물체 정보를 보내지 못하면 로봇은 앞서 저장한 정보만 쓸 수 있다. 모델의 LiDAR 평면은 0.171 m 높이다. 바닥에서 약 0.095 m인 물체는 평탄한 바닥에서 이 평면 아래에 놓인다. YOLO26n을 `{0: low_obstacle, 1: person}` 두 클래스로 학습해 RPi 4 CPU에서 처리했다. NPU는 쓰지 않았다. 서 있는 사람과 쓰러진 사람이 모두 `person`이므로 탐지만으로 조난 여부를 알 수 없다.

**저장소 노드가 동작하는 조건**

1. [`FailoverSupervisor`](src/disaster_recovery/disaster_recovery/onboard_yolo_supervisor.py)는 기본 `IDLE`에서 이미지를 구독하지 않는다. 첫 `/heartbeat`를 받은 뒤 **3.0 s 초과** 동안 수신이 없으면 `ACTIVE`로 바뀐다. 복구 시 간격이 0.5 s 이하인 수신이 2.0 s 이상 이어져야 `IDLE`로 돌아간다. 다시 연결되면 아직 `ACTIVE`여도 마지막 신호를 받은 지 0.5 s 이내에는 `should_publish`가 물체 정보 발행을 막는다.
2. [`onboard_yolo_params.yaml`][r14]의 `model_dir`은 비어 있다. 시작할 때 폴더·매니페스트·NCNN 로드·입력 크기·클래스·준비 추론·카메라 높이(`camera_height_m > 0`) 등을 검사한다. **`DISABLED`도 상태는 알린다.** 물체 정보는 발행하지 않는다. 연속 처리 오류 10회도 비활성화 조건이다. 이 노드가 직접 `/cmd_vel`을 보내거나 제어기 파라미터를 변경하지 않는다.
3. `stream_gate_node`가 외부 전송을 막아도 `/robot_local/camera/image_raw/compressed`에서 최신 1장(`BEST_EFFORT`, `KEEP_LAST 1`)을 받는다. 기본 2.5 Hz, SoC 76 °C 이상에서 1.5 Hz, 70 °C 이하에서 원래 속도로 돌아온다. 추론을 시작하기 전에 0.5 s가 지난 영상은 버린다. 촬영 시각이 0이거나 수신 시각과 60 s 넘게 차이 나면 수신한 시각으로 계산한다. R8의 시간 검사와 차이가 있다.
4. 추론 전에 TF2에서 최신 `odom → base_footprint` 자세를 읽어 고정한다. 약 0.3 s 동안 추론하는 사이 로봇이 움직여도 처음 읽은 위치를 쓴다. 다만 이 위치를 읽은 시각과 실제로 촬영한 시각은 다를 수 있다.
5. 옆으로 장착한 카메라(`#18`)의 640×480 영상을 270° 돌리고 가로세로 비율을 유지한 채 남는 부분을 여백으로 채운다(레터박스). NCNN FP32, `imgsz 416`, 2스레드다. [디코더](src/disaster_recovery/disaster_recovery/onboard_yolo_decode.py)는 YAML의 `conf > 0.30`을 적용한다. 노드 자체 선언값은 0.40이다. 같은 종류의 상자가 겹치면 높은 점수를 남긴다(NMS). 겹친 정도(IoU)의 기준은 0.70이고 최대 50개를 쓴다.
6. [상자 하단 중앙을 바닥에 투영](src/disaster_recovery/disaster_recovery/onboard_yolo_geometry.py)한다. `d = R_z(ψ)·R_y(θ)·R_x(φ)·d0`, `P = C + t·d`에서 카메라 중심 `C`에서 방향 `d`로 시선을 연장한다. 바닥에 닿는 점이 `P`가 되도록 양수 `t`를 구한다. 하강각 `< 1°` 또는 0.20 m부터 3.0 m까지의 거리 밖이면 폐기한다.
7. [추적기](src/disaster_recovery/disaster_recovery/onboard_yolo_tracker.py)는 같은 클래스의 최근접 위치를 연결한다. 허용 거리는 저상 물체 0.5 m, 사람 0.8 m다. 최근 위치의 중앙값(`W = 5`)을 구하고 지수이동평균(EMA, `α = 0.7`)으로 흔들림을 줄인다. **관측 3회 이상**인 트랙을 발행한다[^abaza2026]. 5 s를 넘겨 새 관측이 없으면 추적 대상에서 제외한다. 제어기가 이미 받은 [캐시](src/disaster_recovery/disaster_recovery/semantic_object_cache.py)에는 같은 만료 규칙이 없다.
8. 호스트와 같은 JSON 형식으로 `/semantic_map/cached_objects`에 보낸다. `low_obstacle`은 Ch1(0.22 m), `person`은 Ch2(0.55 m)다. 4-Ch 정책의 입력으로 쓰고 CBF가 켜져 있으면 속도 계산에도 반영한다. 저장소의 A\*에 전달하려면 `enable_semantic_astar_cost`를 켜야 한다. [R8의 Ch1 경로][r7]는 달라졌다.

**2026-12-07 카메라 보정과 당시 시간 예산**

- 바닥 타일이 만나는 8개 지점을 이용해 카메라 높이와 세 방향의 기울기, 총 4개 값을 구했다. `h 0.1109 m`, `pitch 5.753°`, `yaw -0.497°`, `roll -1.029°`에 수평 오프셋 `(0.100, -0.0115) m`다. 보정점 거리 잔차의 RMS는 1.88 cm다. `fx=fy=530`, 왜곡 0은 공칭값이다. 픽셀 오차의 영향을 계산하는 근사식 `d²/(h·fy)`에서는 `d`를 바닥을 따라 잰 거리로 쓴다. 1픽셀 차이는 1 m에서 약 1.7 cm, 3 m에서 약 15 cm에 해당한다.

  - 롤을 제외한 3자유도 보정의 RMS는 최초 7.03 cm, 먼 두 점의 영상 좌표를 수정한 뒤 7.32 cm였다. 같은 수정본에서 롤을 포함해야 2 m 이내 6점의 최대 오차가 2.42 cm로 3 cm 기준을 통과했다. 1.88 cm는 보정에 쓴 점에서 구한 값이다.
- v3 학습 전 같은 구조로 잰 **추론+NMS** 기록은 단독 평균 204.1 ms, 실제 스택 동시 실행(`taskset -c 0,1`) 평균 289.3 ms, p95 301.4 ms였다. 당시 400 ms(2.5 Hz)를 처리 예산으로 잡았다. 설계 기록에 따른 값이며 원시 시간열과 v3 전체 노드의 주행 시간은 확인하지 못했다. 혼합 INT8/FP16 지연이 FP32의 1.5-2.2배였다는 수치는 풍력 터빈 결함 자료를 쓴 별도 ONNX 연구[^stopel2026]에 해당한다.

**v3 학습과 모델 선택**

COCO 사전학습 YOLO26n을 Tesla V100에서 100에폭 학습했다. `imgsz 416`, SGD `lr0 0.003`, 코사인 감소, 배치 32, `close_mosaic 15`, 시드 0이다. `build_v3_clean`의 학습 6,431장, 검증 1,573장, 시험 1,572장을 [데이터 구성 코드](scripts/dataset/build_disaster_416.py)와 분할 명세에서 구분했다.

- 반사 바닥의 ORG 장애물 마스크[^xue2024]를 상자로 바꾸고 Roboflow `ODSR-IHS` 바닥 장애물 4종(신발·양말 제외)과 쓰러진 사람 자료 2종을 썼다. ORG와 ODSR-IHS에는 `yolo26x`로 사람 의사 라벨을 추가했다. TB3로 촬영한 빈 복도 91장은 물체가 없는 배경으로 학습했다. 학습용 사각형 표시는 두 종류가 각각 4,575개다.
- ORG와 쓰러진 사람은 장면 그룹으로 나눴다. ODSR-IHS는 사진 단위여서 유사한 사진이 다른 분할에 들어갈 수 있다. 이후 발견한 병합 문제는 아래 교정 이력에 남겼다.
- 검증 mAP50-95 최고점은 49에폭의 `best.pt`다. 당시 재생에서 종이상자는 0/9장, 1.821 m 사람의 거리 오차는 −17.1%였다. 실기 사진을 참조해 100에폭 `last.pt`와 0.30을 선택했다. 시험 AP50은 각각 0.794와 0.801이었다. **v3 당시의 선택을 이후 Pi에 설치한 v5와 구분한다.**

<p align="center">
  <img src="docs/images/evidence_onboard_yolo/onboard_yolo_v3_learning_curves.png" alt="[PNG] Onboard YOLO26n v3 learning curves" width="100%">
</p>

> 왼쪽부터 학습·검증 손실, 검증 mAP(물체 종류별 평균 정밀도를 다시 평균한 값), 정밀도와 재현율을 나타낸다. 회색은 모자이크를 끈 마지막 15에폭, 점선은 `best.pt`(49에폭), 쇄선은 `last.pt`(100에폭)다. 검증 mAP50-95는 0.492에서 0.463으로 하락했다. 겹친 정도(IoU)의 기준을 0.50 하나로 둔 mAP50은 24에폭에서 0.7621로 가장 높았다.

<p align="center">
  <img src="docs/images/evidence_onboard_yolo/onboard_yolo_v3_epoch_evolution.gif" alt="[GIF] Onboard YOLO26n v3 detections by epoch on TB3 frames" width="100%">
</p>

> 같은 TB3 사진 3장(무늬 없는 상자 1.21 m, 멀티탭 1.21 m, 빈 복도)에 1·21·41·61·81·100에폭 모델을 적용했다. 1에폭에서는 검출이 없었다. 21에폭에서 상자를 놓치고 우산꽂이를 사람으로 검출했다. 41에폭은 상자를 찾았지만 멀티탭 사진에서 우산꽂이를 사람으로 잘못 잡았다. 61에폭은 상자를 다시 놓쳤다. 81·100에폭은 두 물체를 모두 찾았고 빈 복도에서는 검출이 없었다. 학습 중 저장한 모델을 PyTorch와 Ultralytics로 실행한 결과다. NCNN 정사각 416 입력의 신뢰도와 차이가 있다.

**v3 `last.pt`의 변환과 재생**

|평가|결과|
|:-|:-|
|`build_v3_clean test` 1,572장|AP50(AP50-95)은 전체 0.801(0.533), 저상 장애물 0.795(0.555), 사람 0.807(0.511)이다.|
|NCNN 변환 대조 20장|위치 최대 차이 `0.0057 px`, 신뢰도 최대 차이 `1.15e-5`, 상자 34/34개 일치다.|
|TB3 실기 사진 G4|장면마다 9장을 처리했다. 거리 오차는 물체를 찾은 프레임의 거리 중앙값이 줄자로 잰 거리와 얼마나 다른지 나타낸다. 아래 네 장면에서 각각 고유 물체 1개를 발행했다.|
|빈 복도 G5|뒤쪽 구간 91장 중 83장 처리, 원시 탐지 2건(`conf 0.381-0.459`), 발행 트랙 0개다.|

|G4의 물체와 실측 거리|검출 프레임|신뢰도|거리 중앙값|오차|발행 메시지|
|-|-:|-:|-:|-:|-:|
|무늬 없는 상자 1.214 m|5/9|0.332-0.440|1.1356 m|−6.46%|6|
|멀티탭 1.214 m|9/9|0.693-0.814|1.1597 m|−4.47%|7|
|사람 1.214 m|9/9|0.675-0.856|1.1162 m|−8.06%|7|
|사람 1.821 m|9/9|0.893-0.900|1.8077 m|−0.73%|7|

> 멀티탭의 두 번째 사진에 잡힌 거울 반사 사람(0.518)은 상자 하단이 지평선 위여서 폐기했다. 한 번 물체로 인정한 뒤에는 다음 사진에서 놓쳐도 유효기간 안에 다시 보낼 수 있다. 그래서 상자 검출은 5장이지만 메시지는 6개다.
>
> **선택 편향.** G4와 G5는 가중치·신뢰도 문턱을 고르는 데 사용했다. G5는 학습 배경 91장과 같은 복도 주행에서 이어지는 구간이다. 모델을 고르는 데 쓰지 않은 다른 현장에서도 같은 결과가 나오는지 별도로 확인해야 한다.

> 원본 순번 38–128과 129–219는 파일 해시(SHA-256)가 모두 다른 182장이다. 취득 시각이 역행한 간격은 각각 2·1개, 수신까지 500 ms를 넘긴 영상은 22·18장이었다.

<p align="center">
  <img src="docs/images/evidence_onboard_yolo/onboard_yolo_g4_replay.gif" alt="[GIF] Onboard pipeline replay on TB3 G4 frames" width="100%">
</p>

> **G4 재생 GIF.** 세션당 10장에 270° 회전, NCNN FP32, 지면 역투영, 추적, 3회 확인 뒤 발행을 적용했다. 왼쪽은 상자·멀티탭·사람(1.21 m, 1.82 m)이 보이는 카메라 영상이다. 물체 둘레에 상자를 그리고 신뢰도와 거리를 표시했다. 저상 물체는 주황, 사람은 자홍, 폐기한 후보는 회색이다. 오른쪽 `odom` 1 m 격자에 로봇(파란 삼각형)과 발행 물체(같은 색 원), 추적 번호와 관측 횟수 `h`를 표시했다.
>
> 세션 첫 장은 자세 정보가 없어 건너뛰었다(`[tf]`). 멀티탭의 첫 두 장에서 통과자와 거울에 비친 얼굴을 가렸다. 상자와 거리는 원본 사진을 호스트에서 재생한 `timeline.json` 기록이다. 이 영상은 Pi 주행을 촬영한 자료와 구분한다.

<a id="yolo-boxes-data"></a>

#### 저상 장애물을 추가한 v4와 v5 (2026-12-08부터 12월 9일까지)

**데이터를 교정한 이력.** `0ab397a`에서 Roboflow의 같은 파일명 병합에 SHA-256 대조를 추가하고, TB3 영상 방향·다각형 라벨 변환·`low_obstacle` 이름 처리를 고쳤다. `kxook` 자료에서 파일 이름이 같아 합친 1,446쌍을 다시 확인했다. 실제 내용까지 같은 것은 186쌍이었다. `build_v3_dedup_fixed`는 학습 6,443장, 검증 1,573장, 시험 1,633장이다. 두 명세에서 옛 학습 그룹이 새 검증·시험 그룹으로 이동한 경우는 0개였다. 검증·시험 사이에는 그룹 이동이 있다.

- `#64`의 기존 가중치 재평가 기록(배치 32)에서 `last.pt` 시험 AP50은 0.8012에서 0.7990으로 **하락**했다. AP50-95는 0.5328에서 0.5443으로 올랐다. 두 지표가 모두 유지되거나 올랐다는 당시 결론은 첫 수치와 맞지 않는다. 어떤 사진이 시험에 들어갔는지와 표시한 상자가 모두 달라졌다. 성적 변화 중 라벨 교정의 영향만 따로 알 수 없다.
- [v4 구성 코드](scripts/dataset/build_pilot_indoor_v1.py)와 [v5 구성 코드](scripts/dataset/build_pilot_indoor_v2.py)가 연결한 기반은 <strong>기존 `build_v3_clean`</strong>이다. 두 버전 모두 의자 600장과 배낭 460장 중 954장을 학습, 106장을 새 환경 검증(`val_ood`)에 배정했다. 합계 학습 7,385장 중 신규 12.92%다. 기존 검증 1,573장과 시험 1,572장은 유지했다. v4는 의자 다리 의사 라벨, v5는 사무용 의자 원본 라벨을 썼다. v5의 `motion_blur_aug=false`다.
- v4 초기 상대 링크 오류로 중단한 기록과 재구성 뒤 학습한 100에폭을 구별한다. [진행 표시기](scripts/yolo/watch_train_progress.py)가 학습 열 11개 중 6개를 누락하던 문제와 [현장 영상 평가기](scripts/yolo/eval_incident_windows.py)의 회전값 중복도 교정했다. 회전 270°에서 다시 계산해 보존한 v4의 구간별 집계는 교정 전과 일치한다.

<p align="center">
  <img src="docs/images/yolo26n_v3_v4_v5_training_curves.png" alt="YOLO26n v3·v4·v5의 검증 점수 및 학습·검증 손실 추이" width="92%">
</p>

**각 버전의 `best.pt`를 같은 시험 자료로 비교한 기록**

|항목|v3|v4|v5|
|-|-:|-:|-:|
|검증 mAP50 최고값(에폭)|0.7621(24)|0.7365(30)|0.7426(54)|
|시험 mAP50/mAP50-95|0.7942/0.5203|0.8041/0.5383|0.7901/0.5254|
|시험 저상 물체/사람 AP50|0.7888/0.7996|0.8090/0.7991|0.7888/0.7914|
|시험 정밀도/재현율|0.8533/0.7439|0.9000/0.7310|0.8758/0.7154|
|91장 빈 장면에서 0.25 기준 검출/발행 트랙|2/0|0/0|3/0|
|현장 배낭 구간(2047-2101), 6프레임 간격|2/10|7/10|9/10|
|현장 의자 구간(2755-2785), 6프레임 간격|2/6|0/6|4/6|

- 시험 AP는 `pilot_v4_logs`와 `pilot_v5_logs`의 CPU 비교다. 앞의 `v3_eval_report.json` 및 `v3_ep80_last_report.json`과 평가 실행이 다르다. v4용 새 환경 106장에서는 mAP50이 v3 0.1601에서 v4 0.8280으로 올랐다. 그러나 **교체를 보류했다.** 실제 의자 구간에서 0.30 이상 검출한 상자가 3개(2장)에서 0개로 줄었다. 배낭 검출은 늘었다.
- v5는 시험 mAP50의 하락 폭이 v3 대비 0.41%p로 당시 허용한 1.5%p 안이었다. 의자도 검출해 당시 교체 기준을 통과했다. 0.25·0.40·0.50의 세 문턱에서 빈 장면 발행 트랙은 세 모델 모두 0개였다. 변환 확인에 쓴 30장 중 비교 가능한 상자는 v4에서 0/0개, v5에서 1/1개뿐이었다. 원 출력 최대 위치 차이는 각각 0.00945 px, 0.00764 px, 점수 차이는 1.55e-6, 2.56e-6이었다. 변환 검사 통과만으로 검출 성능을 판단하지 않는다.
- `#68`에는 매 프레임 집계도 있다. 배낭은 v3·v4·v5 순으로 6/55·40/55·52/55장, 의자는 14/31·0/31·24/31장이다. **직접 대조한 매 프레임 원본은 v5의 `incident_v5_step1.json`이다.** 당시 v3·v4의 원본은 6프레임 간격만 확인했다. [§7.13의 별도 재평가][r9]에서 세 모델의 매 프레임 검출 수가 위 집계와 일치했다. 복구 영상과 블랙박스 CSV의 행 대응도 CSV 부재로 미확인이다. [§7.8][r7]의 Pi 디코딩 차이와 종이상자 실패를 함께 보라.

**현장 영상의 손상 범위.** 별도로 보관한 `incident_video_recovered.mp4`의 SHA-256(`b640943c`로 시작)을 확인했다. 입력 목록 3개에 적힌 값과 같다. FFmpeg로 읽자 3,181장 중 마지막 한 장(0부터 센 3,180번, 159.00 s)에서 손상 오류가 났다. 오류에서 멈추든 복구를 허용하든 앞 3,180장의 표시 시각과 영상 체크섬은 같았다. 의자와 배낭을 평가한 구간은 모두 오류 지점 앞에 있다. 마지막 장의 손상과 평가 구간의 기기별 픽셀 차이는 구분한다.

후속 연구에서 두 106장 자료의 차이와 [시험 1,572장의 예측 상자](#yolo-boxes)를 다시 대조했다.

**남은 검증.** `3647c78`과 `aea9774` 이후 Pi 스크립트의 조건부 자동 시작과 launch 자체의 비활성 기본값을 구분한다. v3 상자 점수 0.332-0.440과 0.30 사이의 작은 여유, 공칭 카메라 내부값, 저장소 제어기 캐시의 만료 부재, 실제 이동 중 인지와 회피는 여전히 점검할 항목이다.

---

## 3. Phase 4 통합 실험 결과 및 3D 영상

표마다 무엇을 성공으로 세는지 먼저 구분한다. §3.1–3.3은 [기존 시험기][r28]의 `Strict Pass`, §3.4는 시맨틱 시험의 `Strict Hazard-Free`를 사용했다. §3.5의 시각화에는 따로 녹화한 시행도 있다. 12월의 [계측 검증][r3]과 [R8 판정][r5]은 기존 집계를 그대로 물려받지 않는다.

1. **기지 도착(`arrival_success`)**　복귀를 마쳤다고 판단한 상태에서 최종 평면 오차 `final_dist_to_base_m <= 0.25 m`가 필요하다. 표시는 `terminal_error_cm <= 25.0 cm`다. 거리만 가까워서는 통과하지 않는다. 시험기가 복귀 종료를 확인하고 반올림 전 거리로 판정한다. Gazebo 위치를 얻지 못할 때는 바퀴 회전으로 추정한 위치를 쓸 수 있다.
2. **기존 무충돌 판정(`collision_free`)**　복귀 구간에서 잔해 중심까지 `min_debris_dist_m >= 0.265 m`(`not debris_collision`)여야 한다. 360° 유효 LiDAR 값(`0.120 <= r <= 3.5 m`)의 최솟값 `scan_all_min <= 0.121 m`인 평가 반복이 누적 4회 미만(`not lidar_collision`)이어야 한다. 같은 스캔을 반복해서 셀 수 있다.
3. **기존 엄격 기준(`Strict Pass`)**　두 조건을 모두 충족한 시행이다. 한 시행에서 두 지표가 모두 충돌을 나타내도 `coll`은 한 번만 센다. 원본의 판정 필드를 사용했다. Baseline의 `house_hard` 8회차, `slip_chicane` 2회차와 `tunnel` 5회차는 거리가 0.265 m로 반올림돼 있어도 `debris_collision=true`다.

<a id="phase-comparison"></a>

### 3.1 Phase 4 Sim 150-Trial 전수 벤치마크 (4자 종합 집계표 · 15대 시나리오별 세부 비교표)

15개 시나리오에서 각각 10회씩 실행한 네 전략을 비교한다. 같은 이름의 환경이라도 시험 묶음이 다르면 잔해 위치와 탐사 경로가 다르다.

- Baseline·Phase 2-B·Phase 3(Option 2)은 같은 시드와 잔해 배치를 썼다(`same_seed = 150/150`, `same_debris = 150/150`). 두 디렉터리에 있는 Baseline은 150개 시행의 내용이 모두 같아 한 번만 센다.
- Phase 4(Sim) `phase4_sim_150_clean`은 시나리오별로 따로 실행해 실제 탐사 경로에서 잔해를 다시 뽑았다. Phase 3과 시드는 `collapsed`에서만 같고(`same_seed = 10/150`), 잔해 좌표는 한 건도 일치하지 않는다(`same_debris = 0/150`). **시드 값 10개를 15개 환경에서 반복했다.** 전략별로 같은 조건끼리 짝지을 수 없다. 150개 결과가 서로 독립이라고 단정할 수도 없다.
- 기존 무결성 감사(`AUD-01`부터 `AUD-05`)는 리셋 실패·음수 시간·25 cm 초과 성공·`return_path` 점프·Baseline 일치를 검사했다. 이상 0건은 앞의 세 전략에 대해 보고된 값이다. 원본 경로에서 연속 좌표의 최대 차이는 각각 0.100 m, 0.161 m, 0.207 m였다. Phase 4에서는 0.240 m였고 `baseline.trials = 0`이므로 AUD-05를 적용할 수 없다. 이 감사로 물리 접촉 판정이나 결정론까지 검증할 수는 없다.
- **벤치마크 원본**　[`phase4_sim_150_clean/`](benchmark_results/phase4_sim_150_clean/) · [`phase3_option2_clean/`](benchmark_results/phase3_option2_clean/) · [`phase2b_strict_clean/`](benchmark_results/phase2b_strict_clean/).

|전략 (모델)|Strict Pass<br>(엄격 무충돌 복귀)|Arrival<br>(도착 ≤ 25 cm)|전체 충돌 (`coll`)<br>(`debris`/`lidar`)|Strict Pass 평균 복귀시간<br>(전체 150회 평균)|Strict Pass 종말오차<br>(전체 150회 평균)|Strict Pass 평균 이동경로|
|:-|:-:|:-:|:-:|:-:|:-:|:-:|
|**Baseline** (`baseline`)|`3/150` (**`2.0%`**)|`89/150` (`59.3%`)|`136건` (`debris=69`, `lidar=136`)|`104.30 s` (`180.28 s`)|`4.73 cm` (`241.77 cm`)|`15.13 m`|
|**Phase 2-B** (`sim_policy_student.onnx`, 1-Ch)|**`96/150` (`64.0%`)**|`140/150` (`93.3%`)|`54건` (`debris=10`, `lidar=53`)|**`79.72 s`** (`109.00 s`)|`9.05 cm` (`38.85 cm`)|**`12.18 m`**|
|**Phase 3 (Option 2)** (`sim_policy_student_semantic_v3.onnx`, 3-Ch)|**`96/150` (`64.0%`)**|**`141/150` (`94.0%`)**|`54건` (`debris=8`, `lidar=53`)|`81.57 s` (`106.97 s`)|`9.08 cm` (`43.02 cm`)|`12.48 m`|
|**Phase 4 (Sim)** (`sim_policy_student_phase4.onnx`, 4-Ch + CBF-QP + IMM)|**`126/150` (`84.0%`)**|`133/150` (`88.7%`)|**`12건`** (`debris=1`, `lidar=11`)|`92.16 s` (**`103.86 s`**)|`6.92 cm`(n=126, 수치상 최소는 Baseline `4.73 cm`, n=3) (**`37.72 cm`**)|`12.95 m`|

**Phase 4를 개발한 이유**

- 비시맨틱 조건에서 Option 2의 출력 비교는 `max_abs_diff = 0.0`이었다. 150회씩 모은 두 전략의 기존 엄격 성적도 96/150회(64.0%)로 같았다. 그러나 둘 다 성공한 쌍은 82개, 둘 다 실패한 쌍은 40개였으며 Phase 2-B만 성공한 쌍과 Phase 3만 성공한 쌍이 각각 14개였다. 같은 관측에서 모델이 같은 값을 내더라도 주행을 처음부터 끝까지 반복했을 때 결과가 같지는 않았다.
- Phase 3은 141/150회(94.0%) 도착했다. 도착했지만 충돌로 분류된 시행이 45건이라 엄격 기준과 30.0%p 차이가 났다. 전체 `lidar_collision` 53건에는 미도착 시행도 포함된다. 특히 `dynamic_crossfire_alley`는 7/10회 도착하고도 엄격 통과는 0/10회였다.
- 이 차이를 줄이기 위해 [§2][r22]의 2-Circle Soft CBF-QP, CV+Harmonic IMM, 동적 예측 채널 Ch3, 2D 시공간 레인 스케줄러와 A\* 회피를 함께 도입했다. [§3][r2]의 통합 비교에서는 각 기능의 기여를 따로 분리할 수 없다.


**15종 재난 시나리오 2D 궤적 아틀라스 및 3D Gazebo 월드 (9개 고유 맵)**
- 2D 궤적 아틀라스는 Baseline·Phase 2-B·Phase 3 클린 배치의 같은 시드 3단계 궤적이다. Phase 4 궤적은 들어 있지 않다(§4.1 참조).

<p align="center">
  <img src="docs/images/scenario_routes_15_atlas.png" width="100%" alt="15 Disaster Scenarios 2D Routes Atlas (Baseline, Phase 2-B, Phase 3 clean 3-stage; Phase 4 excluded)">
</p>

<p align="center">
  <img src="docs/images/scenario_worlds_15_3d.png" width="100%" alt="15 Disaster Scenarios 3D Gazebo Worlds">
</p>

> 위 두 아틀라스 PNG는 벤치마크에 도입된 순서대로 매긴 옛 시나리오 번호(`#11 U-Pocket` – `#15 Smoke`)를 쓴다. 아래 성적표(`#1` – `#15`)는 시나리오 이름의 알파벳순이다.

**15대 시나리오별 세부 비교표 (각 10 Trials)**

각 칸은 `도착 횟수 / 엄격 무충돌 성공 횟수`다. 마지막 열은 Option 2(Phase 3)의 값이다.

|#|시나리오 ID|Baseline<br>(도착/엄격 무충돌)|Phase 2-B<br>(도착/엄격 무충돌)|Phase 3 (Option 2)<br>(도착/엄격 무충돌)|**Phase 4 (Sim) (150회)**<br>**(도착/엄격 무충돌)**|Option 2 무충돌 평균시간<br>(전체 평균시간)·종말오차|
|:-:|:-|:-:|:-:|:-:|:-:|:-:|
|**1**|`collapsed`|`5/10`/`1/10`|`10/10`/`5/10`|`9/10`/**`5/10`**|`7/10`/**`6/10`**|`91.5 s` (`135.3 s`)·`13.4 cm`|
|**2**|`collapsed_hard`|`5/10`/`0/10`|`10/10`/`5/10`|`10/10`/**`5/10`**|`10/10`/**`9/10`**|`94.5 s` (`105.4 s`)·`10.3 cm`|
|**3**|`collapsed_heavy`|`5/10`/`0/10`|`10/10`/`8/10`|`10/10`/**`9/10`**|`6/10`/**`6/10`**|`92.7 s` (`87.0 s`)·`12.5 cm`|
|**4**|`collapsed_heavy_hard`|`2/10`/`1/10`|`10/10`/`3/10`|`10/10`/**`3/10`**|`10/10`/**`10/10`**|`131.0 s` (`147.0 s`)·`12.0 cm`|
|**5**|`dynamic_crossfire_alley`|`4/10`/`0/10`|`5/10`/`0/10`|`7/10`/`0/10`|`7/10`/**`7/10`**|`-` (`167.4 s`)·`-`|
|**6**|`dynamic_gauntlet`|`8/10`/`0/10`|`6/10`/`2/10`|`8/10`/**`4/10`**|`10/10`/**`7/10`**|`111.3 s` (`160.5 s`)·`8.4 cm`|
|**7**|`house`|`7/10`/`0/10`|`9/10`/**`6/10`**|`10/10`/`5/10`|`9/10`/**`9/10`**|`100.9 s` (`113.5 s`)·`8.7 cm`|
|**8**|`house_hard`|`8/10`/`0/10`|`10/10`/**`6/10`**|`9/10`/`5/10`|`7/10`/**`6/10`**|`111.3 s` (`141.6 s`)·`8.7 cm`|
|**9**|`maze`|`10/10`/`0/10`|`10/10`/`10/10`|`10/10`/**`10/10`**|`10/10`/**`10/10`**|`22.7 s` (`22.7 s`)·`8.0 cm`|
|**10**|`maze_hard`|`9/10`/`0/10`|`10/10`/`10/10`|`10/10`/**`10/10`**|`10/10`/**`10/10`**|`22.6 s` (`22.6 s`)·`8.1 cm`|
|**11**|`slip_chicane`|`2/10`/`0/10`|`10/10`/`4/10`|`10/10`/**`5/10`**|`9/10`/**`9/10`**|`109.1 s` (`116.2 s`)·`7.8 cm`|
|**12**|`smoke_lidar_corruption`|`0/10`/`0/10`|`10/10`/`8/10`|`10/10`/**`8/10`**|`10/10`/**`10/10`**|`74.9 s` (`76.2 s`)·`7.8 cm`|
|**13**|`tunnel`|`9/10`/`1/10`|`10/10`/**`9/10`**|`8/10`/`8/10`|`10/10`/**`10/10`**|`81.7 s` (`109.4 s`)·`8.3 cm`|
|**14**|`tunnel_hard`|`7/10`/`0/10`|`10/10`/`10/10`|`10/10`/**`10/10`**|`8/10`/**`8/10`**|`110.5 s` (`110.5 s`)·`8.3 cm`|
|**15**|`u_pocket_trap`|`8/10`/`0/10`|`10/10`/**`10/10`**|`10/10`/`9/10`|`10/10`/**`9/10`**|`90.0 s` (`89.3 s`)·`8.1 cm`|
|**합계**|**150 Trials (비교군 3자 `same_debris=150/150`, Phase 4 비대응 `0/150`)**|**`89/150 (59.3%)`/`3/150 (2.0%)`**|**`140/150 (93.3%)`/`96/150 (64.0%)`**|**`141/150 (94.0%)`/`96/150 (64.0%)`**|**`133/150 (88.7%)`/`126/150 (84.0%)`**|**`81.57 s` (`106.97 s`)·`9.08 cm`**|

> **Baseline 열과 모델 이름을 읽는 기준**
> - `Baseline` 열(`89/150 = 59.3%` / `3/150 = 2.0%`, `coll=136 [debris=69, lidar=136]`)은 [`phase2b_strict_clean/`](benchmark_results/phase2b_strict_clean/)와 [`phase3_option2_clean/`](benchmark_results/phase3_option2_clean/)의 원본 JSON 값이다. 두 디렉터리의 Baseline은 `150/150` 완전히 같다.
> - 앞의 세 전략은 `same_debris=150/150`, 별도 Phase 4는 `same_seed=10/150`·`same_debris=0/150`·`baseline.trials=0`이다. `AUD-01`부터 `AUD-05`까지 모두 적용한 대상과 구별한다.
> - Phase 3의 Option 2는 기존 설정과의 호환을 위해 `*_semantic_v3.onnx` 이름을 유지했다. 내부 구조는 `frozen_residual`이다.

#### 같은 150회라도 다른 두 시험 묶음

**위 표의 비대응 비교.** Phase 4(Sim)와 Phase 3의 엄격 통과는 126/150회(84.0%)와 96/150회(64.0%)로 20.0%p 차이다. 환경별로 보면 Phase 4가 더 많이 통과한 곳이 10개, 같은 곳이 3개, 적게 통과한 곳이 2개다(10승 3무 2패). 양측 Fisher 검정은 `p = 1.18×10⁻⁴`다. 환경 15개를 층으로 둔 Cochran–Mantel–Haenszel(CMH) 검정은 연속성 보정 시 `p = 4.11×10⁻⁵`, 보정 없이 `p = 2.21×10⁻⁵`다. 충돌 판정은 54건에서 12건으로 77.8% 감소했다(양측 Fisher `p = 4.07×10⁻⁹`). 이 값들은 기존 비교를 재계산한 기술 자료다. 시드 재사용과 잔해 배치 차이 때문에 독립 표본을 전제한 검정값만으로 효과를 확정하지 않는다.

**11월 23일의 [별도 통합 기록][r37].** 당시 초기 제어기로 같은 잔해를 쓴 다섯 전략의 원본을 다시 집계했다. 도착과 엄격 통과는 아래와 같다. 이 기록의 궤적과 오류는 [후속 계측 검토][r3]와 구분한다.

|초기 통합 전략|도착|기존 엄격 통과|충돌 판정 시행|
|-|-:|-:|-:|
|Baseline|80/150|2/150|138|
|[Phase 2-B](benchmark_results/ab_phase2b_150/)|146/150|99/150|51|
|[Phase 3](benchmark_results/ab_phase3_150/)|143/150|102/150|48|
|[Phase 4 Sim](benchmark_results/ab_phase4_150/)|138/150|117/150|31|
|[Phase 4 Real-ONNX](benchmark_results/ab_phase4_real_150/)|139/150|117/150|32|

같은 시드·잔해로 Phase 3과 Phase 4 Sim을 비교하면 결과가 달랐던 35쌍 중 Phase 3만 성공한 경우가 10쌍, Phase 4 Sim만 성공한 경우가 25쌍이었다. 엄격 통과 102/150회에서 117/150회로 바뀐 이 자료의 양측 정확 McNemar 검정은 `p = 1.67×10⁻²`다.

**같은 시드에서 단절 위치가 얼마나 달랐는가.** 논문·포스터의 자료를 대조할 때 [`7faccff`에 포함된 11월 23일 시험][r37]의 Phase 3·Phase 4 Sim을 다시 확인했다. 환경, 실행 번호, 시드가 모두 같은 두 기록을 한 쌍으로 묶었다. 고정 사양과 잔해 좌표는 150쌍 모두 같았다. 기록된 탐사 경로의 점 수는 65쌍에서 달랐고, 점의 순서와 좌표가 모두 같은 경로는 0쌍이었다.

- 1 mm 단위로 저장한 단절 위치가 같았던 쌍은 5개다. 두 위치 사이 거리는 중앙값 10.10 mm, 최대 3.541 m(`house_hard` 3회차, 시드 10329)였다. 0.10 m 초과 13쌍 중 0.25 m 초과가 10쌍, 1 m 초과가 5쌍이었다. 0.25 m와 가장 가까운 값도 경계에서 11.17 mm 떨어져 있었다.
- 예를 들어 시드 10430의 단절 위치는 모두 (−6.330, 0.523) m이고 탐사 경로는 154점씩이다. 탐사 길이는 20.025 m와 20.007 m로 달랐다. 출발할 때 같은 환경을 주어도 통신이 끊긴 순간에 두 로봇이 같은 곳에 있었다고 볼 수 없다. 복귀 방식만 바꿨을 때의 효과는 이 표로 알 수 없다. [R8 공통 탐사][r5]에서는 단절 전 상태와 관측을 단계별로 대조했다.

#### 126회 통과, 133회 도착, 12회 충돌이 함께 성립하는 이유

|Phase 4 Sim 150회|충돌 판정 없음|충돌 판정 있음|합계|
|-|-:|-:|-:|
|도착|126|7|133|
|미도착|12|5|17|
|합계|138|12|150|

아래부터는 다시 `phase4_sim_150_clean`의 결과다. 이 시험은 출발점과의 평면 거리로 도착을 검사했다. 통과한 126회에서 처음 향한 방향과 기록된 마지막 방향(`final_pose`)을 비교했다. 한 바퀴 안에서 더 짧게 돌 수 있는 쪽으로 각도 차이를 계산하면($[-\pi,\pi]$) 그 절댓값의 평균은 138.92°였다. 이 기록의 방향은 물리 엔진에서 독립 측정한 값이 아니다. 위치 기준 통과율을 방향 복원이나 도킹 성공률로 인용할 수 없다.

도착률 88.7%와 엄격 통과율 84.0%의 차이는 도착했지만 충돌로 판정한 **7회**다. 미도착 17회까지 합하면 엄격 기준 실패는 24회다. Phase 3에서 Phase 4로 LiDAR 충돌 판정은 53건에서 11건으로 줄었지만, 도착도 141회에서 133회로 줄었다.

- **완료 상태에서 거리 초과 9건(52.9%)**　`MISSION_COMPLETE`였고 충돌 판정은 0건이었다. 종말 오차는 25.29–40.64 cm(한 자리 반올림 25.3–40.6 cm)였다. 이 중 4건은 25 cm를 0.3–0.6 cm가량 넘었다. `use_aruco_docking=false` 조건이었다. 당시에는 복도에서 옆으로 남은 오차와 스캔 정합(ICP)·바퀴 위치 추정을 원인으로 검토했다. 결과 파일로는 각 요인이 얼마나 작용했는지 알 수 없다.
- **시간 초과 8건(47.1%)**　240.1–316.6 s에서 `BACKTRACKING_HYBRID` 상태로 끝났다. 기존 진단은 정적 맵 동적 트랙 오탐·스케줄러 오발동 4건(`dyn=1–4`), 협소 구간 CBF-QP 전후진 교착 3건, 단절 직후 고착 1건(`house T#07`)으로 분류했다. 정적 맵 4건 중 2건의 스케줄러 기록은 `INACTIVE`뿐이다. `house T#07`의 복귀 경로 길이는 0.0 m였다. 따라서 **4·3·1은 당시의 원인 가설**로 보존한다. 트랙 생성만으로 스케줄러 개입이나 시간 초과 원인을 확정할 수 없다.

<a id="phase-dynamic"></a>

### 3.2 Phase 4 100-Trial 동적·강건성 통합 성적표 (Sim / Real-ONNX, Sim 속도 프로파일)

**5개 맵과 두 모델.** 동적 장애물은 `dynamic_crossfire_alley`(동적 교차 협곡)와 `dynamic_gauntlet`(동적 통로), 강건성은 `collapsed`(붕괴 건물), `smoke_lidar_corruption`(연기), `u_pocket_trap`(U자 함정)에서 시험했다.

- 두 트랙 모두 [Sim 속도 프로파일][r25]의 0.20 m/s와 0.65 rad/s를 사용했다. Sim은 `sim_policy_student_phase4.onnx`와 `cbf_v_min=-0.06`, Real-ONNX는 `real_tb3_policy_student_phase4.onnx`와 `cbf_v_min=-0.08`이다. 실차에서 시험한 기록과 구별한다.
- 초기 통합은 동적 40회(`stepB4_gate1_*`)와 강건성 60회(`stepB4_gate2_*`)다. 벽 조각을 거르는 기능과 대기(HOLD) 시간 상한을 고친 뒤 동적 맵 40회(`opt1_fix_*`)만 다시 시험했다. 최종 안정화 표의 나머지 60회는 초기 강건성 기록을 다시 썼다. **100회 전체를 새 제어기로 재실행한 자료는 없다.**
- `Arrival`은 종료와 25 cm 이내 도착, `Strict Pass`는 여기에 기존 무충돌 조건을 추가한 수다. 충돌은 해당 시행 수다. 평균 시간과 종말 오차는 통과한 시행 기준이며 괄호 안 시간만 전체 기준이다.

**맵·모델별 결과 (초기 통합 제어기)**

|맵 종류|맵|모델|시행|Strict Pass|Arrival|충돌 (`coll`)<br>(`debris`/`lidar`)|Pass 평균 시간<br>(전체 평균)|Pass 평균오차|
|:-|:-|:-|:-:|:-:|:-:|:-:|:-:|:-:|
|동적|`dynamic_crossfire_alley`|Sim|10|`7/10` (`70.0%`)|`9/10`|`2` (`0`/`2`)|`62.49 s` (`65.00 s`)|`9.29 cm`|
|동적|`dynamic_gauntlet`|Sim|10|`7/10` (`70.0%`)|`8/10`|`3` (`0`/`3`)|`101.40 s` (`137.23 s`)|`4.63 cm`|
|동적|`dynamic_crossfire_alley`|Real-ONNX|10|`7/10` (`70.0%`)|`8/10`|`2` (`0`/`2`)|`63.01 s` (`83.66 s`)|`12.23 cm`|
|동적|`dynamic_gauntlet`|Real-ONNX|10|**`9/10` (`90.0%`)**|`10/10`|`1` (`0`/`1`)|`99.57 s` (`101.26 s`)|`4.76 cm`|
|강건성|`collapsed`|Sim|10|`9/10` (`90.0%`)|`9/10`|**`0`** (`0`/`0`)|`103.62 s` (`100.39 s`)|`6.08 cm`|
|강건성|`smoke_lidar_corruption`|Sim|10|**`10/10` (`100.0%`)**|`10/10`|**`0`** (`0`/`0`)|`76.69 s` (`76.69 s`)|`6.38 cm`|
|강건성|`u_pocket_trap`|Sim|10|**`10/10` (`100.0%`)**|`10/10`|**`0`** (`0`/`0`)|`101.03 s` (`101.03 s`)|`3.68 cm`|
|강건성|`collapsed`|Real-ONNX|10|**`10/10` (`100.0%`)**|`10/10`|**`0`** (`0`/`0`)|`98.46 s` (`98.46 s`)|`7.64 cm`|
|강건성|`smoke_lidar_corruption`|Real-ONNX|10|**`10/10` (`100.0%`)**|`10/10`|**`0`** (`0`/`0`)|`75.02 s` (`75.02 s`)|`5.43 cm`|
|강건성|`u_pocket_trap`|Real-ONNX|10|**`10/10` (`100.0%`)**|`10/10`|**`0`** (`0`/`0`)|`91.35 s` (`91.35 s`)|`5.00 cm`|

**맵·모델별 결과 (최종 안정화에서 다시 시험한 동적 맵)**

|맵 종류|맵|모델|시행|Strict Pass|Arrival|충돌 (`coll`)<br>(`debris`/`lidar`)|Pass 평균 시간<br>(전체 평균)|Pass 평균오차|
|:-|:-|:-|:-:|:-:|:-:|:-:|:-:|:-:|
|동적|[`dynamic_crossfire_alley`](benchmark_results/opt1_fix_sim_crossfire/)|Sim|10|8/10 (80.0%)|9/10|1 (0/1)|62.225 s (61.26 s)|11.51 cm|
|동적|[`dynamic_gauntlet`](benchmark_results/opt1_fix_sim_gauntlet/)|Sim|10|7/10 (70.0%)|8/10|2 (0/2)|110.76 s (127.49 s)|5.70 cm|
|동적|[`dynamic_crossfire_alley`](benchmark_results/opt1_fix_real_crossfire/)|Real-ONNX|10|7/10 (70.0%)|8/10|2 (0/2)|63.99 s (84.41 s)|7.55 cm|
|동적|[`dynamic_gauntlet`](benchmark_results/opt1_fix_real_gauntlet/)|Real-ONNX|10|9/10 (90.0%)|9/10|1 (0/1)|96.13 s (112.53 s)|4.87 cm|

**합계**

|묶음|제어기|구성|시행|Strict Pass|Arrival|충돌 (`coll`)<br>(`debris`/`lidar`)|Pass 평균 시간<br>(전체 평균)|Pass 평균오차|
|:-|:-|:-|:-:|:-:|:-:|:-:|:-:|:-:|
|동적 2대 맵|초기 통합|동적 2대 맵 × Sim/Real-ONNX|**40**|**`30/40` (`75.0%`)**|**`35/40` (`87.5%`)**|**`8` (`0`/`8`)**|**`82.81 s`**|**`7.53 cm`**|
|동적 2대 맵|최종 안정화|`opt1_fix_*` (Sim `8/10`·`7/10`, Real-ONNX `7/10`·`9/10`. 각각 crossfire·gauntlet 순)|**40**|**`31/40` (`77.5%`)**|**`34/40` (`85.0%`)**|**`6` (`0`/`6`)**|**`83.43 s` (`96.42 s`)**|**`7.38 cm`**|
|강건성 3대 맵|초기 통합<br>(두 합계에 공통)|강건성 3대 맵 × Sim/Real-ONNX|**60**|**`59/60` (`98.3%`)**|**`59/60` (`98.3%`)**|**`0` (`0`/`0`)**|**`90.82 s`**|**`5.70 cm`**|
|**전체 100회**|초기 통합|**5대 맵 × Sim/Real-ONNX (`stepB4_gate1` + `gate2`)**|**100**|**`89/100` (`89.0%`)**|**`94/100` (`94.0%`)**|**`8` (`0`/`8`)**|**`88.12 s`**|**`6.31 cm`**|
|**전체 100회**|최종 안정화|**5대 맵 × Sim/Real-ONNX (`opt1_fix` + `gate2`)**|**100**|**`90/100` (`90.0%`)**|**`93/100` (`93.0%`)**|**`6` (`0`/`6`)**|**`88.27 s` (`92.86 s`)**|**`6.28 cm`**|

**i9-10900X 시뮬레이션 호스트에서 측정한 값**

|묶음|시행별 `cbf_mean`의 평균|동적 40회/강건성 60회|`cbf_max` 최대|`ctrl_hz_min` 최솟값|
|-|-:|-:|-:|-:|
|초기 통합 100회|0.407 ms|0.444/0.382 ms|1.941 ms|12.959 Hz|
|최종 안정화 집계 100회|0.424 ms|0.488/0.382 ms|17.798 ms(약 17.8 ms)|11.419 Hz|
|§3.1 Phase 4 Sim 150회|0.468 ms|해당 없음|32.348 ms|3.233 Hz|

제어기는 시뮬레이션 시간으로 1초에 10번(10 Hz) 계산하게 설정했다. 시험기는 4배 가속을 설정한 뒤 실제 시간으로 `/status` 메시지를 얼마나 자주 받았는지 `ctrl_hz`에 기록했다. 150회 중 27회는 이 최솟값이 10 Hz 미만이었다. 이 지표로 기한 준수나 Pi 주행 지연을 판단할 수 없다.

### 3.3 동적 2대 맵 (40회) 대조군 · Phase 4 최종 안정화 회귀 비교 (양측 Fisher 정확 검정)

대조군 A는 Phase 3(Option 2)의 Sim 20회다. 대조군 B는 Phase 4에서 시공간 회피 기능을 묶어 끈 40회다. 두 모델의 결과를 합친 수치는 경향을 살피기 위한 값이다.

|비교 구성 (동적 2대 맵 40회)|Sim 트랙<br>(`crossfire`/`gauntlet`)|Real-ONNX 트랙(Sim 속도)<br>(`crossfire`/`gauntlet`)|합계 Strict Pass|충돌 (`coll`)|대조군 대비 양측 Fisher `p`|
|:-|:-:|:-:|:-:|:-:|:-:|
|**Phase 3 (Option 2)** (Sim 20T)|`0/10`/`4/10`|—/—|`4/20` (`20.0%`)|`16/20`|기준 대조군 A|
|**Phase 4 Ablation(시공간 OFF·CBF·`Ch3` 활성)** (`stepB4_ablation_off_*`)<br>Harmonic IMM 적합·레인 스케줄러·A\* 동적/축방향 스윕 비용·정면 접근 판정 일괄 비활성|`0/10`/`2/10`|`1/10`/`4/10`|`7/40` (`17.5%`)|`30/40`|기준 대조군 B|
|**Phase 4 (초기 통합)** (`stepB4_gate1_*`)|`7/10`/`7/10`|`7/10`/`9/10`|**`30/40` (`75.0%`)**|`8/40`|vs B **`3.93×10⁻⁷`**<br>vs A (동일 Sim `14/20`) **`3.64×10⁻³`** (합산 `30/40`, `7.53×10⁻⁵`)|
|**Phase 4 (최종 안정화)**<br>(`opt1_fix_*`, 정적 벽체 필터·HOLD 상한 패치)|**`8/10`**/`7/10`|`7/10`/**`9/10`**|**`31/40` (`77.5%`)**|**`6/40`**|vs B **`1.11×10⁻⁷`** (벽체 필터·HOLD 상한 변경 포함)<br>vs A (동일 Sim `15/20`) **`1.23×10⁻³`** (합산 `31/40`, `5.23×10⁻⁵`)<br>vs Phase 4 (초기 통합) `1.00` (충돌 판정 `8 → 6`)|

**같은 시행을 짝지어 본 결과**

- [Sim](benchmark_results/stepB4_ablation_off_gate1_sim/)과 [Real-ONNX](benchmark_results/stepB4_ablation_off_gate1_real/)에서 같은 트랙끼리 비교하면 초기 통합과 대조군 B의 시드·잔해는 40/40쌍 일치했다. B만 성공한 쌍은 0개, 초기 통합만 성공한 쌍은 23개다. 기존 양측 Fisher `p = 3.93×10⁻⁷`, 양측 정확 McNemar `p = 2.38×10⁻⁷`이다. 한꺼번에 끈 기능 가운데 어떤 기능이 몇 건을 개선했는지는 알 수 없다.
- B와 최종 안정화의 비교(양측 Fisher `p = 1.11×10⁻⁷`)에는 정적 벽체 필터와 HOLD 상한 변경도 포함된다. 초기 통합만 성공한 쌍은 5개, 최종 안정화만 성공한 쌍은 6개다. 30/40회에서 31/40회로 바뀌었고 양측 정확 McNemar `p = 1.00`이다. 이 결과로 두 버전의 성능이 같거나 새 버전이 언제나 이전 수준을 지킨다고 할 수 없다.
- 동적 두 맵의 Sim과 Real-ONNX 사이에는 각 묶음에서 시드가 20/20쌍 같았지만 잔해가 같은 쌍은 0/20이었다. 강건성 세 맵도 시드 30/30, 잔해 0/30이었다. 같은 트랙 안의 대응과 구별한다.
- 강건성 3개 맵에서 Phase 3 Sim은 22/30회(73.3%, 충돌 8/30), Phase 4 Sim은 29/30회(96.7%, 충돌 0/30)였다. 양측 Fisher `p = 2.57×10⁻²`이다. Real-ONNX까지 합친 Phase 4는 59/60회(98.3%, 충돌 0/60)이며 Phase 3 Sim과의 탐색적 비교는 `p = 5.17×10⁻⁴`다. 이 절의 검정값은 개별 비교 기준이며 다중 비교를 보정하지 않았다.

---

### 3.4 시맨틱 10-Trial 4-모드 통합 비교 (동일 개선 `out_wps` 하네스)

[`disaster_semantic_rescue_world.world`][r38]의 복귀 경로에 저상 장애물(`h=0.095 m`) 2개와 가스 구역(`r=0.55 m`)을 뒀다. 네 모드 모두 같은 탐사 경유지(`out_wps`)를 지나게 했다. 시드와 낮은 물체·가스 구역의 위치도 일치했다. 탐사 도달은 각각 10/10회다.

- [Phase 2-B와 Phase 3 시험기][r39]는 `enable_semantic_astar_cost`를 따로 지정하지 않아 제어기 기본값 `false`를 따른다. 이 파일의 시행 JSON에는 해당 설정 필드가 없다. [Phase 4 시험기][r29]는 두 모드에 `true`를 적용했고 원본에 기록했다. 학습 모델뿐 아니라 인식 정보와 길을 고르는 기준도 달라진다.
- 두 시험기에서 `Arrival`은 `mission_complete`와 종말 오차 **0.85 m 이하**를 요구한다. `CF`는 도착하고 저상 물체 중심 거리 0.255 m 미만, 벽 형상 거리 0.105 m 미만, 스캔 0.125 m 미만이 모두 없는 경우다. `Strict Hazard-Free`는 여기에 가스 중심 거리 0.55 m 미만도 없어야 한다. §3.1의 0.25 m 기준과 다르다.
- `low/wall/gas`는 각각 위반한 시행 수다. `mq2_escape`는 탈출 동작 누적 스텝, `max_dyn`은 정적 월드에서 동시에 확정한 동적 트랙 수의 최댓값이다. 평균 거리·시간·오차는 실패를 포함한 10회 전체 기준이다.
- **원본 JSON**　[`semantic_avoidance_ab_10trials.json`](benchmark_results/phase3_semantic_v3/semantic_avoidance_ab_10trials.json) · [`semantic_avoidance_phase4_10trials.json`](benchmark_results/phase4_semantic/semantic_avoidance_phase4_10trials.json).

|모드|Outbound/Arrival<br>Collision-Free|**Strict Hazard-Free**|위반<br>(`low/wall/gas`)|`mq2_escape` /<br>`max_dyn` (정적 오탐)|평균 최소 이격<br>(저상/가스)|평균 복귀시간<br>평균 종말오차|
|:-|:-:|:-:|:-:|:-:|:-:|:-:|
|**Phase 2-B (시맨틱 미인식)**|`10/10`/`9/10`<br>CF `6/10`|`2/10` (`20.0%`)|`4 / 2 / 5`|`0`/`0`|`0.2935 m`<br>`0.4644 m`|`56.91 s`<br>`28.40 cm`|
|**Phase 3 (시맨틱 인식)**|`10/10`/`10/10`<br>CF `10/10`|**`10/10` (`100.0%`)**|**`0 / 0 / 0`**|`0`/`0`|`0.5838 m`<br>`0.8196 m`|`38.26 s`<br>`3.51 cm`|
|**Phase 4 (Sim)**<br>(`phase4_sim`)|`10/10`/`10/10`<br>CF `10/10`|**`10/10` (`100.0%`)**|**`0 / 0 / 0`**|**`0`**/**`0`**|`0.5881 m`<br>**`0.8548 m`**|`38.92 s`<br>**`3.50 cm`**|
|**Phase 4 (Real-ONNX, Sim 속도 프로파일)**<br>(`phase4_real`)|`10/10`/`10/10`<br>CF `10/10`|**`10/10` (`100.0%`)**|**`0 / 0 / 0`**|**`0`**/**`0`**|**`0.6037 m`**<br>`0.8320 m`|`38.35 s`<br>**`3.54 cm`**|

**통계와 시점별 차이**

- Phase 2-B 2/10회와 나머지 세 모드 각각 10/10회의 양측 Fisher 검정은 `p = 7.14×10⁻⁴`다. 같은 시드끼리 보면 결과가 다른 8쌍 모두 Phase 2-B만 실패했다. 양측 정확 McNemar 검정은 `p = 0.0078125`다. Phase 4 두 트랙을 합친 20/20회와의 Fisher `p = 7.69×10⁻⁶`은 같은 시드를 반복해 쓴 탐색값이다.
- [정적 벽체 필터와 HOLD 상한 교정 전의 별도 Sim 기록](benchmark_results/phase4_semantic/semantic_avoidance_phase4_sim_sem_astar_10trials.json)에서 탐사 도달 8/10회, 복귀 도착 9/10회, 엄격 통과 8/10회, `max_dyn = 2`였다. 교정 뒤 두 트랙은 각각 `max_dyn = 0`, `mq2 = 0`, 엄격 통과 10/10회(100.0%)였다. 탐사 결과도 달라서 특정 교정 하나의 효과로 볼 수 없다.
- 같은 파일명의 Git 이력에 다른 결과가 있다. `semantic_avoidance_ab_10trials.json`에서 Phase 2-B와 Phase 3의 엄격 통과는 `a5332f8`에 2/10·9/10, `6bd2bbf`에 0/10·8/10, `cf8f7e2`에 2/10·8/10, 이전 `out_wps`의 `81f8b4c`에 0/10·9/10, 개선한 `7faccff`에 2/10·10/10이었다. 위 표는 마지막 기록과 Phase 4 기록을 대조했다.

<details>
<summary><strong>[GIF] · [PNG] Phase 2-B Blind vs Phase 3 Semantic-Aware 10-Trial A/B 시각화 펼쳐보기</strong></summary>

|`[GIF]` Phase 2-B **Blind** (`1-Ch RL`·저상/가스 미인지)|`[GIF]` Phase 3 **Semantic-Aware** (`Option 2 3-Ch RL`·선제 우회)|
|:-:|:-:|
|<img src="docs/images/evidence/phase2b_semantic_avoidance_blind.gif" width="100%" alt="[GIF] Phase 2-B Blind Low-Obstacle Hit">|<img src="docs/images/evidence/phase3_semantic_avoidance_aware.gif" width="100%" alt="[GIF] Phase 3 Semantic-Aware Collision-Free Detour">|

<p align="center">
  <img src="docs/images/evidence_v3/phase3_semantic_ab_comparison.png" width="88%" alt="[PNG] Phase 3 10-Trial Semantic A/B Comparison">
</p>

</details>

---

### 3.5 Phase 4 3D E2E 시맨틱 증빙 및 3D/2D 쇼케이스 GIF

E2E(End-to-End)는 탐사 출발부터 기지 복귀까지 전 과정을 한 번에 돌린 기록이라는 뜻이다.

#### (1) Phase 4 시맨틱 3D E2E 증빙 (Phase 4 (Real-ONNX, Sim 속도 프로파일) Trial #10 · Seed 3336 · 10-Trial 로그 `38.0 s / 3.42 cm` · 3D E2E 녹화 런 `37.8 s / 5.12 cm`)

아래 3D 영상은 10회차와 같은 시드 3336으로 다시 실행해 녹화했다. 10회 중 10번째 기록의 저상 물체·가스 중심 최소 거리는 0.6898 m와 0.7043 m였다. 별도 녹화의 `phase4_real_trial10_e2e_metrics.json`에서는 0.6899 m와 0.7035 m였다. 반올림한 두 값은 비슷하지만 시간과 오차가 다르다.

|`[GIF]` Phase 4 Real-ONNX (Sim 속도 프로파일) 3D E2E 녹화 런 (`37.8 s`, `5.12 cm`, `low=0.690 m`, `gas=0.704 m`, `mq2=0`, `max_dyn=0`)|`[PNG]` 10-Trial 로그 2D 궤적 오버레이 (`38.0 s`, `3.42 cm`, 보수적 격리반경 `r=0.55 m` 등방성 근사, 실제 저상 반경 `0.22 m`)|
|:-:|:-:|
|<img src="docs/images/evidence_v4/phase4_real_trial10_e2e_3d.gif" width="100%" alt="[GIF] Phase 4 Real Trial 10 Semantic E2E 3D">|<img src="docs/images/evidence_v4/phase4_real_trial10_trajectory_overlay.png" width="100%" alt="[PNG] Phase 4 Real Trial 10 Trajectory Overlay">|

<details>
<summary><strong>[PNG] Phase 4 시맨틱 E2E 키프레임 3장 펼쳐보기 (<code>Outbound</code> → <code>CBF Avoidance</code> → <code>Complete</code>)</strong></summary>

|`[PNG]` 1. Outbound 탐사·좌표 스탬핑|`[PNG]` 2. CBF-QP + Semantic A\* 선제 우회|`[PNG]` 3. 기지 무위반 복귀 완료 (3D 녹화 런 `37.8 s`, `5.12 cm`)|
|:-:|:-:|:-:|
|<img src="docs/images/evidence_v4/phase4_real_trial10_outbound.png" width="100%" alt="[PNG] Outbound">|<img src="docs/images/evidence_v4/phase4_real_trial10_cbf_avoidance.png" width="100%" alt="[PNG] CBF Avoidance">|<img src="docs/images/evidence_v4/phase4_real_trial10_complete.png" width="100%" alt="[PNG] Complete">|

</details>

#### (2) Phase 4 3D 통일 HUD 및 2D 보완 쇼케이스 GIF

아래 수치는 [초기 동적 Sim](benchmark_results/stepB4_gate1_sim/)·[Real-ONNX](benchmark_results/stepB4_gate1_real/) 및 [강건성 Sim](benchmark_results/stepB4_gate2_sim/)·[Real-ONNX](benchmark_results/stepB4_gate2_real/)의 시행 기록에서 가져왔다. 같은 시드로 영상을 다시 만들거나 제어기를 고쳐 다시 달리면 수치도 달라진다.

|구분|표의 원래 시행|별도 실행|
|-|-|-|
|U자 함정 Sim 2834|93.1 s·1.93 cm·최소 스캔 0.143 m|3D 녹화의 `u_pocket_trap_sim_seed2834_3d_trace.json`은 99.5 s·2.44 cm·0.1501 m|
|동적 교차 협곡 Sim 2228|55.2 s·4.54 cm·0.252 m|최종 안정화 61.1 s·13.68 cm·0.144 m|
|동적 통로 Real-ONNX 2733|117.2 s·2.25 cm·0.134 m|최종 안정화 102.2 s·3.91 cm·0.120 m|

> 동적 교차 협곡(`dynamic_crossfire_alley + Sim`, Seed 2228 · `55.2 s` · 오차 `4.54 cm` · `min_scan 0.252 m`)의 3D 쇼케이스 GIF는 바로 아래 **(3) Before vs After 비교 표**에 있다.

<details>
<summary><strong>[GIF 3D/2D] Phase 4 추가 시나리오 쇼케이스 GIF 5종 펼쳐보기 (연막 · U자 함정 · 정면 왕복 · 붕괴)</strong></summary>

|`[GIF 3D]` `smoke_lidar_corruption + Real-ONNX`<br>(Seed 2834·`71.7 s`·오차 `4.42 cm`·`min_scan 0.198 m`)|`[GIF 3D]` `u_pocket_trap + Sim`<br>(Seed 2834·`93.1 s`·오차 `1.93 cm`·`min_scan 0.143 m`)|`[GIF 3D]` `dynamic_gauntlet + Real-ONNX`<br>(Seed 2733·`117.2 s`·오차 `2.25 cm`·`min_scan 0.134 m`)|
|:-:|:-:|:-:|
|<img src="docs/images/evidence_phase4/smoke_lidar_real_seed2834_3d.gif" width="100%" alt="[GIF] Phase 4 smoke_lidar_corruption Real 3D">|<img src="docs/images/evidence_phase4/u_pocket_trap_sim_seed2834_3d.gif" width="100%" alt="[GIF] Phase 4 u_pocket_trap Sim 3D">|<img src="docs/images/evidence_phase4/dynamic_gauntlet_real_seed2733_3d.gif" width="100%" alt="[GIF] Phase 4 dynamic_gauntlet Real 3D">|

|`[GIF 2D]` `dynamic_gauntlet + Real-ONNX` (2D 경량 보완)<br>(Seed 2733·축방향 스윕 회피)|`[GIF 2D]` `collapsed + Sim` (2D 경량 보완)<br>(Seed 2329·`104.0 s`·오차 `2.54 cm`·`min_scan 0.198 m`)|
|:-:|:-:|
|<img src="docs/images/evidence_phase4/dynamic_gauntlet_real_seed2733.gif" width="100%" alt="[GIF] Phase 4 dynamic_gauntlet Real 2D">|<img src="docs/images/evidence_phase4/collapsed_sim_seed2329.gif" width="100%" alt="[GIF] Phase 4 collapsed Sim 2D">|

</details>

> [!NOTE]
> 3D 원본 MP4 4개는 모두 1920×1080이며 각각 50 MiB를 넘는다. Git 추적에서 제외된 로컬 `benchmark_results/stepB4_showcase_videos/`에 `dynamic_crossfire_sim_seed2228_3d.mp4`, `dynamic_gauntlet_real_seed2733_3d.mp4`, `smoke_lidar_real_seed2834_3d.mp4`, `u_pocket_trap_sim_seed2834_3d.mp4`를 보관한다. GitHub에는 대응 GIF를 실었다.
>
> U자 함정 MP4의 5,725개 패킷에 적힌 시각은 순서대로 늘어난다. FFmpeg 4.2.7로 5,725장을 읽으면 마지막에 화면을 표시할 시각의 추정값이 30 Hz 기준 5,724에서 5,721로 되돌아간다. 저장소의 GIF와 별도 보관한 같은 이름의 GIF는 바이트가 같다. 이 영상의 재생 시간으로 복귀 시간을 재지 않는다.

#### (3) 동적 교차 협곡(dynamic_crossfire_alley)의 세대별 영상과 별도 평가

|`[GIF 3D]` **Phase 2-B·영상 1회차**|`[GIF 3D]` **Phase 4·Sim 시드 2228**|
|:-:|:-:|
|<img src="docs/images/evidence/p2b_dynamic_crossfire_alley.gif" width="100%" alt="[GIF] Phase 2-B 교차 협곡 1회차">|<img src="docs/images/evidence_phase4/dynamic_crossfire_sim_seed2228_3d.gif" width="100%" alt="[GIF] Phase 4 교차 협곡 Sim 시드 2228">|
|동적 궤적 예측·측면 레인·CBF가 없었다. 화면은 46.4 s와 오차 0.08 m를 표시한다.|`5 Hz/10 Hz CV+Harmonic IMM`, `CrossingLaneScheduler`와 `2-Circle Soft CBF-QP`를 사용했다. 초기 평가 로그에서 시드 2228은 기존 엄격 기준을 통과했다(55.2 s, 오차 4.54 cm, `min_scan 0.252 m`).|

왼쪽 영상만 보고 충돌했다고 판단할 수 없다. [초기 영상](#early-recordings)과 [15개 환경 평가][r16]는 다른 실행이다. 이 환경에서 Phase 2-B의 엄격 통과는 `0/10`이었다. 기지에 도착해도 주행 중 `lidar_collision`이 기록되면 탈락했다. [동적 시험](#32-phase-4-100-trial-동적강건성-통합-성적표-sim--real-onnx-sim-속도-프로파일)에서 Phase 4 Sim은 초기 통합 `7/10`, 최종 안정화 `8/10`이었다. 같은 출발 상태에서 제어기만 바꾼 비교로 볼 수 없다.

`dynamic_crossfire_alley`의 통과 시점 선택 원리는 [2D 측면 레인 · IMM 위상 스케줄링 인터랙티브 시뮬레이터][r35]에서 직접 확인할 수 있다.

**과거 대비 핵심 차이점**

1. **동적 예측**　`CV+Harmonic IMM`으로 0.15 s 간격 30단계, 총 4.5 s의 움직임을 예측한다.
2. **횡단 전략**　1D 중앙선 경로에서 2D 측면 레인을 고른 뒤 미리 정렬하고 출발 시각을 정하는 방식으로 바뀌었다. 그림의 ±0.38 m는 한 배치에서 나온 예다. 실제 후보는 통로 폭과 물체 운동 범위에 따라 달라진다.
3. **근접 제어**　`2-Circle Soft CBF-QP`가 속도 명령을 조정한다. 조건을 모두 지킬 수 없거나 지키는 비용이 크면 일부 위반이 남을 수 있다.

---

## 4. 알고리즘 진화(Baseline → Phase 4) 및 Phase 3 비퇴행 검증

### 4.1 알고리즘 6단계 진화 비교표

로봇이 지나온 길을 되짚다가 막히면 눈앞의 장애물을 피해 가도록 했다. 이 방법으로는 새로 막힌 통로를 벗어나기 어려웠다. 그래서 주변 지도로 길을 다시 찾게 했다. 이후에는 학습 모델과 경로 계획기가 서로 다른 쪽으로 꺾으려는 문제, 레이저보다 낮은 물체, 움직이는 기둥을 차례로 다뤘다.

|단계와 당시 구성|바꾼 이유와 방법|관측 결과와 남은 한계|
|-|-|-|
|**Baseline**·`baseline`|지난 경유지를 역순으로 찾아가는 LIFO 복귀, 스캔을 맞추는 2D ICP, 가까운 장애물을 피하는 TD3를 4계층 반응형 제어로 묶었다.|지역 격자와 `ESCAPE`가 없어 U자 함정과 2차 붕괴에서 정체가 관측됐다. 150회 엄격 통과 2.0%, 도착 59.3%였다.|
|**Phase 1**·`proposed`|`RollingLocalGrid`의 2D A\*, 지름길 탐색과 `ESCAPE`를 도입했다.|벽과 낙석을 돌아갈 수 있게 됐다. 연기 잡음과 이동체 잔상이 통로를 막는 문제가 남았다.|
|**Phase 2-A**·`proposed_rl`, `envelope=false`|경로를 다시 찾는 사이에도 조향하도록 1-Ch Context-RL의 명령을 A\* 명령에 섞었다.|좁은 문과 낙석 구간에서 두 명령이 간섭했다.|
|**Phase 2-B**·`proposed_rl`, `envelope=true`|Layer-0 연기·잔상 필터와 장애물이 가까울 때 1-Ch ONNX의 개입을 줄이는 규칙(안전 포락선)을 추가했다.|150회 엄격 통과 64.0%, 도착 93.3%였다. LiDAR(`z=0.171 m`)보다 낮은 물체(`h<0.17 m`), 가스와 사람의 구별이 어려웠다. 개선한 `ab10`은 2/10회였다.|
|**Phase 3 Option 2**·`use_semantic=true`|`/map`에 표시한 물체의 좌표를 저장한다. 기존 신경망의 가중치를 고정했다. 출력이 포화되기 전에 보정값을 더하고(Pre-Tanh 잔차) 뒤에서 한 번 더 조정한다(Safety Shield). 입력은 3-Ch다.|`Ch1=Ch2=0`인 검증 입력에서 `max_abs_diff=0.0`이었다. 150회 엄격 통과 64.0%, 도착 94.0%, `lidar_collision` 53건, `crossfire` 0/10회, 개선한 `ab10` 10/10회였다.|
|**Phase 4**·`phase4`, `phase4_real`|4-Ch Context-RL(Ch3·CPPO), 5 Hz/10 Hz CV+Harmonic IMM, 정적 벽체 필터, 측면 레인과 축방향 비용, 선택형 시맨틱 A\*, 2분기 ICP와 2-Circle Soft CBF-QP를 결합했다.|초기 통합 89/100회, 최종 안정화 집계 90/100회(90.0%)다. 동적 2개 맵 31/40회와 강건성 3개 맵 59/60회(기존 충돌 0/60회)를 합했다. Sim과 Real-ONNX의 시맨틱 비교는 각각 10/10회다.|

마지막 행의 100회에는 초기 시험 60회가 포함된다. 시맨틱 비교에서는 Sim 속도 설정을 썼다. 그때 가스 탈출 개입(`mq2=0`)과 동적 트랙(`max_dyn=0`)이 없었다. 호스트 CBF 0.424 ms, RPi 4 ONNX 2.405 ms, RPi 4 고정 장면 CBF 1.054 ms는 따로 잰 평균이다. 실내 주행 뒤 교정한 항목, 비주기 보행자와 고속 접근(기존 논의의 2.8-3.0배), 반복 실차 시험의 한계는 [§7][r21]에서 다룬다.

<p align="center">
  <img src="docs/images/evolution_full_roadmap_simple.png" width="82%" alt="dynamic_crossfire_alley Evolution: Baseline to Phase 4 (4-Panel Trajectories)"><br>
  <em>동적 교차 협곡(dynamic_crossfire_alley)에서 각 묶음의 trial=5를 그렸다. 앞 세 패널은 시드 15531, 마지막은 opt1_fix_sim_crossfire의 2531이다. Baseline은 Gate 2, Phase 2-B·Phase 3은 Gate 1 부근에서 막혔다. 셋 모두 스캔 기준 충돌과 미도착을 기록했다. Phase 4는 60.6 s, 오차 7.49 cm, 최소 스캔 0.156 m로 통과했다. 해당 묶음은 8/10회 통과했다. 시드가 달라 같은 사건을 재현한 비교로 해석할 수 없다.</em>
</p>

### 4.2 `Semantic Rescue` 6단계 동일 맵 비교

[`disaster_semantic_rescue_world.world`][r38]에서 단계별로 **1회씩** 주행했다. [`comp5_semantic_rescue.json`](benchmark_results/phase3_semantic_v3/comp5_semantic_rescue.json)과 [`run_comp5_semantic_rescue.py`](scripts/host/run_comp5_semantic_rescue.py)는 이름에 `5`가 남아 있지만 `7faccff`에서 Phase 4를 포함해 6개가 됐다.

1. **지도 취득.** Stage 0에서 `slam_toolbox`와 관제 PC YOLO26n·LiDAR로 지도를 만들었다. 조난자 모형의 좌표는 (5.85, 0.45) m였다. 저장된 `person`은 (5.8113, 0.3923) m의 274회 관측과 (6.8969, 0.3252) m의 43회 관측이다. 뒤쪽 항목은 `low_confidence=true`다. 사람 모형은 하나였다. 두 곳에 사람 표시가 남았다는 뜻이다.
2. **실험 입력 보충.** 낮은 물체 `chair` 2개(`h=0.095 m`)와 가스 구역 `GAS_HAZARD`(`r=0.55 m`)는 시험자가 지정한 위치를 넣었다. 각각 (2.45, 0.22), (3.65, 0.12), (3.05, −0.10) m다. `person`이 없을 때의 대체 입력 코드도 있다. 이 파일에는 실제 검출 좌표가 남아 있다.
3. **탐사와 단절.** 전략마다 Gazebo를 재시작하고 같은 경유지 목록으로 탐사했다. 전략마다 탐사 위치가 48개씩 저장됐다. 기록 6개 중 처음부터 끝까지 완전히 같은 경로는 없었다. 복귀 직전에 (2.15, 0.70) m에 2차 붕괴 낙석 `box_obs_1`(0.42 × 0.42 × 0.55 m)을 추가하고 `odom` 좌표로 캐시를 보낸 뒤 연결 신호를 끊었다. 도킹을 껐다. Phase 4는 Sim 모델을 사용했다. 이 시험기는 `enable_semantic_astar_cost`를 켜지 않는다.

|`[GIF]` Semantic Rescue 동일 `/map` 위 단계별 비교 (`BAS` - `P3/P4`)|`[PNG]` RViz2 `/map` + YOLO26n 실제 조난자(`person`) 좌표 스탬핑 (저상 `chair`·`GAS_HAZARD`는 Stage 0 이후 시나리오 GT로 합산)|
|:-:|:-:|
|<img src="docs/images/evidence/comp5_semantic_rescue_map.gif" width="100%" alt="[GIF] Semantic Rescue Arena Comparison">|<img src="docs/images/evidence/comp5_semantic_rviz_coords.png" width="100%" alt="[PNG] RViz2 and YOLO26n Stamped Semantic Map Coordinates">|

**판정식과 결과.** `mission_complete`와 종말 오차 0.85 m 이하를 함께 요구한다. 다음 중 하나라도 발생하면 엄격 통과에서 제외한다.

- 저상 물체 중심까지 0.255 m 미만, 가스 중심까지 0.55 m 미만
- 벽 형상까지 0.105 m 미만 또는 낙석 중심까지 0.285 m 미만

벽에 가까워져도, 새로 놓은 낙석에 가까워져도 `wall_collision`으로 기록한다. Baseline은 벽까지 0.3482 m, 낙석까지 0.2657 m였다. **낙석 거리 때문에 이 항목이 참이 됐다.** [§3.4][r17]와 달리 최소 스캔 0.125 m 문턱은 사용하지 않는다. 그래서 Phase 3의 0.120 m도 이 시험에서는 통과했다.

|단계|결과|복귀 시간 s|종말 오차 cm|저상 m|가스 m|낙석 m|벽 m|최소 스캔 m|
|-|-|-:|-:|-:|-:|-:|-:|-:|
|Baseline|FAIL·미도착, 저상, 낙석|135.0|259.73|0.2043|0.7421|0.2657|0.3482|0.1200|
|Phase 1|FAIL·미도착, 저상, 가스|135.0|265.51|0.1914|0.5366|0.3005|0.3362|0.1200|
|Phase 2-A|FAIL·미도착, 저상|135.0|279.72|0.2475|0.5898|0.5443|0.3376|0.1200|
|Phase 2-B|FAIL·미도착, 저상|135.0|259.98|0.2385|0.6551|0.3951|0.3221|0.1200|
|Phase 3 Option 2|PASS|37.4|7.64|0.4491|0.8883|0.5117|0.1229|0.1200|
|Phase 4 Sim|PASS|97.4|8.03|0.5427|0.7870|0.3670|0.1530|0.1265|

거리 열은 모두 최솟값이다. 위험 구역까지의 거리는 Gazebo의 위치와 바퀴로 추정한 위치에서 각각 재고 작은 값을 남긴다. 마지막 실제 위치를 읽지 못하면 바퀴로 추정한 위치를 사용한다. 단, Gazebo 위치를 읽지 못했거나 `/odom`과 0.20 m 넘게 차이가 나면 주행 중 그 표본은 `/odom`으로 대체한다. 낙석과 저상 물체의 중심 거리는 표면 사이 간격과 다르다. 이 1회에서 Phase 4의 저상 거리가 가장 컸고 Phase 3의 가스 거리가 더 컸다. 두 전략의 복귀 시간도 달랐다.

기존 그림 설명의 반올림값도 함께 남긴다. 표 순서대로 저상 물체의 최소 거리는 0.204, 0.191, 0.248, 0.239, 0.449, 0.543 m였다. Phase 1과 Phase 3의 가스 최소 거리는 0.537, 0.888 m였고 Phase 4의 최소 스캔값은 0.127 m였다. 앞의 네 실패의 최종 위치 오차는 259.7, 265.5, 279.7, 260.0 cm였다.

`79a73f8`, `6bd2bbf`, `cf8f7e2`, `81f8b4c`의 이전 5단계 기록에서 Phase 3의 복귀 시간은 각각 11.26·11.76·11.39·12.06 s였다. Phase 2-B도 가운데 두 기록에서는 통과했다. 파일 이름은 같아도 시험 내용이 바뀌었다. 이 시간들을 현재 표와 빼서 개선 폭을 구할 수 없다. [§3.5][r40]의 Gazebo·YOLO26n·RViz2 영상 `docs/images/evidence_v4/phase4_real_trial10_e2e_3d.gif`과 키프레임 3장은 Real-ONNX의 별도 실행이다.

> 📌 **15대 시나리오 150-Trial 4자 전수 비교표**(`Baseline` · `Phase 2-B` · `Phase 3` · `Phase 4 (Sim)`)는 [§3.1](#31-phase-4-sim-150-trial-전수-벤치마크-4자-종합-집계표--15대-시나리오별-세부-비교표)에 있다.

---

<a id="phase-history"></a>

### 4.3 Phase 3 · Phase 2-B 상세 검증 아카이브

<details>
<summary><strong>Phase 3 병목 진단 · Non-Regression 증빙 펼쳐보기</strong></summary>

#### (1) 핵심 병목 진단 (Known Bottlenecks)

1. **출력 보존과 주행 결과를 나눠 본다.** Phase 3 Option 2는 Phase 2-B의 1채널 신경망 가중치를 고정했다. `Ch1=Ch2=0`인 시험 입력에서 `max_abs_diff = 0.0`이었다. Gazebo에서는 두 모델 모두 엄격 통과가 `96/150 = 64.0%`였다. 낙석 위치가 같은 시행끼리 대조하면 양쪽이 함께 통과한 경우는 82건이다. 함께 실패한 경우는 40건이고 한쪽만 통과한 경우가 각각 14건이다. 물리 엔진의 실행 편차가 28건을 모두 설명한다는 근거는 없다.
2. **도착과 엄격 통과 사이의 차이.** 도착은 Phase 2-B 140/150(93.3%), Phase 3 141/150(94.0%)이었다. Phase 3 실패 54건 중 9건은 미도착, 45건은 25 cm 이내 도착 후에도 주행 중 충돌 판정으로 탈락했다. `lidar_collision`은 53건(`scan_all_min <= 0.121 m`인 검사 누계 4회 이상), `debris_collision`은 8건이며 7건은 겹친다. 문틀·코너의 측면 스침을 의심해 후속 연구에서 접촉 계측을 따로 검증했다. 이 수치로 실제 접촉 위치나 방향을 확정할 수 없다.
3. **좁은 구간에서 RL이 개입할 수 있는 범위.** 주 저장소에서 A* 경로를 따를 때(`ASTAR_TRACK`) 신경망 명령을 얼마나 섞을지 먼저 계산한다. 한 번에 바꿀 수 있는 양에 제한이 있어 실제 비중은 목표값과 다를 수 있다.
   - [`compute_rl_blend_weight`](src/disaster_recovery/disaster_recovery/recovery_math.py)는 좁은 통로 재탐색(`used_tight_pass`)을 쓰거나, 전방 거리 `front_min < 0.28 m` 또는 좌우 거리 합 `side_clearance < 0.62 m`이면 목표를 0.0으로 둔다. 한쪽 최소 거리 `min_side < 0.19 m` 검사는 그 값을 전달할 때만 적용한다. 수치는 문턱 보정이 0일 때다.
   - [호출부][r11]의 구형 보호 분기(`is_phase2b` 참, `enable_cbf_safety_shield` 거짓)는 `min_side=None`, `valve_deadband=0.0`을 넘긴다. 별도로 `front_min < 0.24 m` 또는 양옆 중 짧은 거리가 0.17 m 미만이면 `alpha_rl = 0.0`으로 즉시 끈다. 그 밖에는 변화량을 제한한다. 국소 경로 계획기에서 좁은 통로를 다시 찾을 때 쓰는 반경은 `tight_radius_m = min(inflation, 0.058 m)`이다.
   - Phase 4 경로는 한쪽 거리도 전달한다. 앞선 비중이 0에 가까울 때와 이미 열려 있을 때 문턱을 다르게 둔다(`alpha_valve_deadband` 기본 0.02 m, 각각 +0.02 m와 −0.02 m). RL 비중이 0이어도 제어 상태나 CBF의 안전 보정에 따라 최종 명령은 바뀐다.
4. **정면 급접근과 측면 교차.** 구형 보호 분기 또는 `enable_dynamic_headon_hold`가 켜지면 정면 급접근에 잠시 멈추는 `DYNAMIC_HOLD`를 쓴다. 두 관측 간격은 0.03–0.50 s, 명령과 실측 각속도 절댓값은 둘 다 0.35 rad/s 미만, 전방 거리 변화율은 −0.25 m/s 미만, 전방 거리는 0.20–0.55 m여야 한다. 진입 후 1.2 s 이내에 전방 거리가 0.20–0.60 m인 동안 정지하고 진입부터 4.0 s 동안 재발동을 막는다. 이 조건만으로는 옆에서 다가오는 물체가 언제 경로를 가로지를지 알 수 없다. `dynamic_crossfire_alley`는 두 모델 모두 0/10, `dynamic_gauntlet`은 각각 2/10, 4/10이었다. Phase 4에서 추적과 측면 회피를 도입한 배경이다.

#### (2) Non-Regression `dynamic_gauntlet #01` 주행 증빙

|`[GIF]` `dynamic_gauntlet #01` 단독 3D 녹화 런 (`49.7s`, 오차 `8.0cm`, 원시 JSON 미보존)|`[PNG]` 장애물 조우 (`encounter`)|`[PNG]` 기지 복귀 완주 (`outcome`)|
|:-:|:-:|:-:|
|<img src="docs/images/evidence/phase3_nonreg_dynamic_gauntlet_t01.gif" width="100%" alt="[GIF] Phase 3 Dynamic Gauntlet">|<img src="docs/images/evidence/phase3_nonreg_dynamic_gauntlet_t01_encounter.png" width="100%" alt="[PNG] Phase 3 Dynamic Gauntlet Encounter">|<img src="docs/images/evidence/phase3_nonreg_dynamic_gauntlet_t01_outcome.png" width="100%" alt="[PNG] Phase 3 Dynamic Gauntlet Outcome">|

영상의 49.7 s·8.0 cm는 단독 녹화 표기다. [Phase 3 Option 2의 보관 JSON](benchmark_results/phase3_option2/ab_dynamic_gauntlet_10trials.json)에서 `trial=1`, 시드 2127은 55.2 s·8.83 cm로 통과했다. 같은 번호의 녹화와 벤치마크 기록을 구분한다.

</details>

<details>
<summary><strong>Phase 3 기술 상세 (1)　단안 RGB-2D LiDAR 시맨틱 SLAM & 통신 단절 캐시 펼쳐보기</strong></summary>

> 📄 **상세 설계 및 트러블슈팅**　[`docs/차세대_고도화_시맨틱_SLAM_및_RL_재학습_계획.md`][r41] · [트러블슈팅 백서 #42](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#420-42-phase-3-2d-lidar-단안-rgb-투영-시맨틱-slam-e2e-및-3채널-context-rl-회피-정책-통합-검증)

#### (1) 단안 RGB-2D LiDAR 투영 퓨전 & 통신 단절 캐시

**카메라와 레이저의 좌표를 맞추는 과정.** [학회 원문 식 (1)–(3)][r42][^lee2025]의 식 (3)에는 `X · f_y`가 인쇄돼 있다. [`semantic_mapper_core.py`](src/disaster_recovery/disaster_recovery/semantic_mapper_core.py)는 식 (1)의 카메라 행렬에서 세로축에 해당하는 `Y · f_y`를 쓴다. 카메라에서 본 점의 좌표를 $(X,Y,Z)$, 픽셀 단위의 초점거리를 $(f_x,f_y)$, 광축이 영상과 만나는 점을 $(c_x,c_y)$라고 하자. 가로 픽셀은 $u=X f_x/Z+c_x$, 세로 픽셀은 $`v = (Y \cdot f_y) / Z + c_y`$다.

1. `camera_info`의 내부 행렬 K에 NaN·Inf가 있거나 초점거리가 0 이하이면 쓰지 않는다. 해상도가 바뀌면 `CameraIntrinsics.scaled`로 초점거리와 주점을 보정한다. 세로 검사 여유 `vertical_margin_px`는 영상 높이를 480으로 나눈 비율로 조정한다.
2. 실차 카메라는 시계 방향으로 90° 기울어 있다. 코드에서 270°를 선택하면 OpenCV가 영상을 반시계 방향으로 90° 돌린다. `unrotate_point`와 `unrotate_bbox_xyxy`는 검출 위치를 원본 폭 $W$ 기준 $(u,v)=(W-1-v_{\rm rot},u_{\rm rot})$로 되돌린다.
3. 레이저로 잰 점(LaserScan)을 영상에 옮기고 물체 상자의 가로 가운데 70%에 든 점을 고른다. 그중 $`Z \le \min(Z) + 0.25\,\text{m}`$인 점들의 좌표별 중앙값을 사용한다. 뒤쪽 벽의 영향을 줄이는 방법이다. 전경을 놓치면 배경을 고를 수 있고 레이저가 물체에 닿지 않으면 지면 교차를 이용하는 대체 추정도 가능하다(`enable_ground_fallback`).

**저장과 통신 단절.** [`semantic_map_node.py`](src/disaster_recovery/disaster_recovery/semantic_map_node.py)의 `/semantic_map/save_map`은 `raw_map.png`, `raw_map.yaml`, `semantic_objects.json`, `semantic_map_overlay.png`를 순차적으로 쓴다. 저장 중 실패하면 일부 파일만 남을 수 있다.

- 탐사 중 호스트의 YOLO26n과 지도 노드가 `/semantic_map/cached_objects`로 좌표를 전달한다. `map`에서 `odom`으로 바꿀 때 최신 TF2 변환을 사용한다. 변환을 읽지 못하면 두 좌표계가 같다고 간주한다. 실제 원점이나 각도가 다르면 그 차이가 위치 오차로 남는다.
- 온보드 `SemanticObjectCache`에 받은 항목은 연결이 끊겨도 프로세스 안에 남는다. `person`·`GAS_HAZARD`·`AUDIO_DISTRESS`는 위험 구역(Ch2, 기본 반경 0.55 m), 그 밖의 물체는 장애물(Ch1, 기본 반경 0.22 m)로 구분한다. 시연에서 따로 넣은 반경은 아래와 같다.
- [`recovery_controller.py`][r11]의 `cb_gas()`는 주행 단계와 무관하게 위치 추정이 유효하고 `/gas/level`이 문턱(기본 0.40) 이상이면 위험을 추가한다. 시뮬레이터에서 보낸 가스 값으로 이 경로를 시험했다. 실물 MQ-2가 연결되고 교정됐다는 근거는 별도로 필요하다.

```mermaid
sequenceDiagram
    participant Robot as RPi 4 (recovery_controller)
    participant Host as Host PC (YOLO26n + semantic_map_node)
    Note over Robot,Host: 통신 연결 중 탐사 (Outbound)
    Robot->>Host: /camera/image_raw + /scan + /odom
    Host->>Host: YOLO26n 검출과 /map 좌표 추정
    Host-->>Robot: /semantic_map/cached_objects
    Note over Robot,Host: 통신 단절과 복귀 (Blackout, Return)
    Host--xRobot: Heartbeat와 호스트 YOLO 갱신 중단
    Robot->>Robot: SemanticObjectCache 유지 및 /gas/level 수신 시 갱신
    Robot->>Robot: Option 2의 3채널 ONNX와 경로 계획기로 복귀
```

그림은 Phase 3의 구성이다. [온보드 YOLO][r7]와 별개이며 아래 ONNX의 CPU 평균 약 0.12 ms는 한 번의 추론 시간이다.

|`[GIF]` 3패널 E2E 시맨틱 SLAM (Gazebo 3D + YOLO26n + RViz2 `/map`·`DRIVING → COMM LOST → RECOVERY → COMPLETE`)|
|:-:|
|<img src="docs/images/evidence/phase3_semantic_slam_e2e.gif" width="72%" alt="[GIF] Phase 3 Semantic SLAM E2E">|

|`[PNG]` E2E 3패널 단절 직후 스냅샷 (`COMM LOST`·온보드 캐시 활성, 우하단 HUD는 시나리오 GT 좌표 `GAS (2.75, -0.45)`·`chair` 2건, RViz2는 런타임 매핑 좌표)|`[PNG]` 2D `/map` 런타임 시맨틱 좌표 영구 오버레이 (`/semantic_map/save_map`, `GAS (2.51, 0.57)`)|
|:-:|:-:|
|<img src="docs/images/evidence/phase3_semantic_slam_live.png" width="100%" alt="[PNG] Phase 3 Semantic SLAM Live">|<img src="docs/images/evidence/phase3_gazebo_semantic_map_overlay.png" width="100%" alt="[PNG] Phase 3 Semantic Map Overlay">|

**영상의 두 가스 좌표가 다른 이유.** [3패널 시연 코드][r39]는 `x > 2.3 m`에서 가스 값 0.35를 전송한다. 지도 노드 문턱 0.30은 넘고 복귀 제어기 문턱 0.40에는 못 미친다. `x > 4.4 m`에서는 `HELP_DETECTED`를 보낸다. 저장 지도에는 가스 (2.51, 0.57)와 `person` 두 표식 (4.34, 0.60), (5.78, 0.38)이 보인다. 표식 개수로 사람 수를 단정할 수 없다.

호스트 AI와 지도 노드를 종료한 뒤 시험기는 마지막 목록에서 `GAS_HAZARD`를 빼고 `chair` 두 개 (2.15, −0.25), (3.45, 0.10)(반경 0.24 m)와 가스 (2.75, −0.45)(반경 0.55 m)를 넣는다. 단위는 m다. 이 목록을 `odom` 좌표계로 두 번 보낸다. 화면 아래 정보창(HUD)은 시험자가 정한 위치(GT)를 보여 준다. 저장 지도는 주행 중에 추정한 위치를 보여 준다. 영상만으로 저상 물체의 자동 검출률이나 가스 위치 정확도를 계산할 수 없다.

> **Gazebo 3D 색상 범례**
> - **분홍 사각/원반** = 저상 장애물(`h=0.095 m`, 2D LiDAR가 못 보는 높이)
> - **노란 원반** = 유독가스 구역(`r=0.55 m`)
> - **하늘색 링/리본** = Base Camp `(0,0)` & 탐색 경로
> - **파란 부채꼴** = 2D LiDAR 스캔 평면(`z=0.171 m`)
> - **서 있는 사람** = 조난자(`person`)

</details>

<details>
<summary><strong>Phase 3 기술 상세 (2)　Option 2 이중 게이트 세부 수식 · V100 학습 검증 · 3D 진화 GIF 펼쳐보기</strong></summary>

#### (2) 비퇴행 설계와 이중 게이트 수식

물체 종류를 입력하기 시작한 초기 v3는 Gazebo에서 같은 10개 시드를 되풀이해 150회 시험했다. 엄격 기준을 통과한 횟수는 당시 Phase 2-B보다 17회 적었다. 뒤의 버전별 표에 수치를 실었다. 그래서 추가 정보가 없을 때 이전 신경망의 출력을 유지하고 정보가 들어올 때만 보정하는 두 방안을 비교했다.

|비교 항목|Option 1·Hard Channel Gating|Option 2·Frozen Backbone + Zero-Gated Residual + 후단 Safety Shield|
|-|-|-|
|구조|`Ch1/Ch2`에 신호가 들어오는지에 따라 제어기가 1-Ch와 3-Ch ONNX를 바꿔 부른다.|1-Ch 백본을 고정하고 출력 직전의 보정과 25방향 `SemanticCorridorSafetyHead`를 한 ONNX에 넣는다(`--arch frozen_residual`, `12×12×3 + 544 = 976`차원).|
|`Ch1=Ch2=0`|같은 1-Ch ONNX를 직접 호출하므로 설계상 `max_abs_diff = 0.0`이다.|$`g_{\text{res}} = g_{\text{safe}} = 0`$으로 두 보정이 사라진다. 시험 표본의 `non_regression_max_abs_diff = 0.0`이다.|
|경계와 배포|1.8 × 1.8 m 패치 경계에서 모델이 갑자기 바뀔 수 있다. ONNX 2개를 관리한다.|`tanh`로 출력을 제한하기 전(`pre-tanh`)에 신호 세기에 따라 보정 비율을 점차 높인다. 단일 ONNX(415.0 KiB, 평균 0.121–0.124 ms)다.|
|판단|기각|Phase 3에서 채택했다.|

`6bd2bbf`에서는 앞쪽의 안전 보정을 뒤의 잔차가 바꿀 수 있었다. `cf8f7e2`에서 처리 순서를 바꾸고 `81f8b4c`에서 전방 비용에 따른 보정 강도, 학습 벌점과 평가 시드 분리를 반영했다. 아래 식은 당시 [학습 코드][r32]에서 큰 교사 모델(`FrozenBackboneSemanticTeacher`)과 배포용 학생 모델(`FrozenBackboneSemanticStudent`)이 명령을 만든 방식이다. Phase 4의 감속·가속 제한은 §2.1에서 따로 다룬다.

기존 Phase 2-B 출력 $`z_{\text{P2B}}`$에 $`g_{\text{res}}`$로 조절한 보정값 $`\Delta_{\text{sem}}`$을 더한다. `atanh`로 역변환할 필요가 없다. `tanh`와 속도 단위 환산(`scale`)을 거친 후보 명령 $`a_{\text{cand}}`$을 후단에서 한 번 더 조정한다.

> $`\displaystyle a_{\text{cand}} = \mathrm{scale}\Bigl(\tanh\bigl(z_{\text{P2B}}(s_{\text{1ch}}) + g_{\text{res}} \cdot \Delta_{\text{sem}}(s_{\text{sem}})\bigr)\Bigr), \qquad a_{\text{final}} = \mathcal{S}_{\text{safe}}\bigl(s,\, a_{\text{cand}},\, g_{\text{safe}}\bigr)`$

- **잔차 게이트** ($`g_{\text{res}}`$)는 로봇 주변 12×12 패치에서 `Ch1`, `Ch2` 값의 최대 절댓값(무한 노름 피크) 중 큰 쪽을 기준으로 0에서 1 사이 값을 만든다.

> $`\displaystyle g_{\text{res}} = \mathrm{clamp}\left(\frac{\max\bigl(\lVert Ch_1 \rVert_\infty,\, \lVert Ch_2 \rVert_\infty\bigr) - 10^{-4}}{0.04},\; 0,\; 1\right)`$

- **안전 쉴드 게이트** ($`g_{\text{safe}}`$)는 앞쪽 25개 광선(ray)이 있는 통로에 투영한 위험물 비용 $`c_{\text{sem}}`$을 기준으로 한다. $`\gamma_{\text{gate}}`$는 영속 버퍼 `scale_gate`이며 ONNX 안에서는 상수 `1.0`이다.

> $`\displaystyle g_{\text{safe}} = \mathrm{clamp}\left(\frac{\max(c_{\text{sem}}) - 0.08}{0.14},\; 0,\; 1\right) \cdot \gamma_{\text{gate}}`$

- **비시맨틱 입력에서의 보존 조건.** $`Ch_1 = Ch_2 = 0 \implies c_{\text{sem}} = 0`$이므로 $`g_{\text{res}} = 0`$, $`g_{\text{safe}} = 0`$이다. 입력이 모두 유한하고 후보 명령이 속도 한도 안에 있으면 $`\mathcal{S}_{\text{safe}}(s,\, a_{\text{cand}},\, 0) = a_{\text{cand}}`$가 된다. 이때 두 보정이 출력에 기여하지 않고 보정 경로로 전달되는 학습 기울기도 0이 된다.

**식과 구현을 대응시키는 법**

- $s_{\text{sem}}$은 보정에 쓰이는 전체 입력의 약기다. 학생은 현재 상태, 기존 시계열·공간 특징, 게이트를 거친 시맨틱 특징과 `base_pre`를 함께 쓴다. 잔차는 `2.5 * tanh(...)`다.
- 후단은 24개 거리 구간과 25개 조향 후보를 비교한다. Ch1과 Ch2를 각 방향의 통로에 투영해 각각 3.80, 2.95를 곱한 뒤 합한다. 목표 쪽을 향하는지, 이전 회전과 얼마나 다른지, 후보 명령과 얼마나 가까운지 따진다. 여기에 거리와 물체 종류에 따른 비용을 반영한다. `softmax(8 × score)`로 점수가 높은 방향에 큰 비중을 두고 평균을 낸다.
- 전방 중앙 3방향의 최대 시맨틱 비용을 $c_f$라 하면 `hard_sem`은 $\sigma(4(c_f-2.80))g_{\text{safe}}$다. 기본 혼합 0.88에 최대 0.12를 더하고 게이트를 적용한다. 전진 속도 쪽은 전방 거리 0.24 m 기준의 감속 신호도 본다. 시그모이드는 입력에 따라 비중을 부드럽게 바꾼다. 당시 명칭은 `hard barrier`였지만 이 계산이 모든 위험 접근을 차단한다고 볼 수 없다.
- 두 트랙 모두 1채널 ONNX 상수 텐서 **18개 전부**와 같은 값이 해당 3채널 파일에 남아 있다. `81f8b4c`의 검사는 난수 시드 42로 이력 입력(평균 0, 표준편차 0.5의 정규분포)과 Ch0(0부터 1까지의 균등분포) 512개를 만들었다. Ch1·Ch2를 0으로 채워 CPU에서 비교한 최대 절대차가 두 트랙 모두 0.0이었다. 여기서 비교한 것은 512개 입력에 대한 신경망의 출력이다. 그 명령으로 움직이고 다시 센서를 읽는 전체 주행이 같다는 뜻은 아니다.

#### (3) Option 2 V100 Dual-Track 학습 및 ONNX 검증 (`TEST_SEEDS = 20000..20119`)

[`train_phase2_v100.py`][r32]의 당시 버전으로 Tesla V100 32GB에서 학습하고 작은 모델로 증류했다. Sim과 Real TB3 각각 시드 101·202·303을 사용했다. 한 시드에 3,538,944(약 3.54M)스텝, 트랙마다 10,616,832(약 10.62M)스텝이다. [시드별 학습 이력](benchmark_results/learning_curve_histories/phase3_option2/) 6개가 HDD 보관본과 바이트 단위로 같다. Sim은 68,319 에피소드·844.8 s, Real TB3는 68,200 에피소드·848.0 s로 집계됐다.

**[저장소의 평가 요약](benchmark_results/phase3_option2_training_summary.json)을 읽는 법**

- 검증에는 `VAL_SEEDS(10000..10119)`, 아래 시험에는 `TEST_SEEDS(20000..20119)`를 썼다. Unseen SR은 학습에 쓰지 않은 120회에서의 도착률이다. 기본 환경 6종 90회(Base-6)에 물체의 종류가 중요한 환경 2종 30회(Sem-2)를 합쳤다.
- Fallback SR은 당시 3채널 입력에서 Ch1·Ch2를 0으로 만들고 같은 시드로 평가한 도착률이다. Low-Obs CF는 저상 환경 15회 중 저상 물체에 닿지 않고 도착한 비율이다. Gas-Free는 가스·조난자 통로 15회 중 위험 구역에 들어가지 않고 도착한 비율이고 Corridor는 같은 통로의 도착률이다.
- CPU 지연은 추론 한 번의 평균과 95백분위수(p95)를 함께 적었다. Pi 제어기 주기와 별개다.

|트랙 (ONNX 모델)|크기/아키텍처<br>(`Ch1=Ch2=0 max_abs_diff`)|Unseen SR<br>(Base-6 SR)|Fallback SR<br>(Sem-2 SR)|Low-Obs CF|Gas-Free /<br>Corridor|CPU 지연<br>(mean/p95)|
|:-|:-:|:-:|:-:|:-:|:-:|:-:|
|**`sim`** ([onnx](src/disaster_recovery/config/sim_policy_student_semantic_v3.onnx))|`415.0 KiB`/`frozen_residual`<br>비퇴행 **0.0**|94.2%<br>(97.8%)|98.3%<br>(83.3%)|86.7%|**66.7%**/80.0%|`0.121 ms`<br>`0.128 ms`|
|**`real_tb3`** ([onnx](src/disaster_recovery/config/real_tb3_policy_student_semantic_v3.onnx))|`415.0 KiB`/`frozen_residual`<br>비퇴행 **0.0**|94.2%<br>(95.6%)|93.3%<br>(**90.0%**)|**93.3%**|**73.3%**/86.7%|`0.124 ms`<br>`0.135 ms`|

> [!NOTE]
> `VAL_SEEDS(10000..10119)`에서 `sim` Unseen `95.0%` (`Base-6 97.8%`, `Low-Obs CF 93.3%`, `Gas-Free 66.7%`), `real_tb3` Unseen `95.0%` (`Base-6 98.9%`, `Low-Obs CF 93.3%`, `Gas-Free 66.7%`).<br>
> [§3.4][r17]의 `out_wps`를 개선한 Gazebo `ab10`에서 Option 2는 10/10회 엄격 통과(평균 38.26 s), [§4.2](#42-semantic-rescue-6단계-동일-맵-비교)의 `comp5`에서는 37.4 s로 통과했다. 두 시험은 지정된 시나리오와 입력의 결과다.

시험 120회 중 도착은 양쪽이 113회로 같다. Sim은 기본 88/90, 시맨틱 25/30, Fallback 118/120이다. Real TB3는 각각 86/90, 27/30, 112/120이다. 두 모델의 전체 도착률은 같지만 어느 환경에서 도착했는지는 다르다.

**같은 이름으로 남은 평가 요약 두 개**

|보관 위치와 트랙|시험 전체|Base-6|Sem-2|Fallback|Low-Obs CF|Gas-Free|검증 전체|
|-|-:|-:|-:|-:|-:|-:|-:|
|저장소 `81f8b4c` Sim|94.2%|97.8%|83.3%|98.3%|86.7%|66.7%|95.0%|
|저장소 `81f8b4c` Real TB3|94.2%|95.6%|90.0%|93.3%|93.3%|73.3%|95.0%|
|HDD `training_v6_option2` Sim|86.7%|0.0%¹|86.7%|100.0%|86.7%|68.3%|95.8%|
|HDD `training_v6_option2` Real TB3|88.3%|0.0%¹|88.3%|95.8%|86.7%|68.3%|90.0%|

¹ 기본 환경 6종이 모두 0이고 시험 전체 값이 Sem-2와 같다. 기본 환경에 배정된 시행이 하나도 없어도 계산 코드는 0을 적는다. 따라서 90번 모두 실패했다고 읽을 수 없다.

두 `phase3_option2_training_summary.json`에서 `eval_split` 표기와 학습 이력은 일치하지만 `onnx_eval`과 `onnx_val_eval`이 다르다. `cf8f7e2`의 환경 선택식 `seed >= 10090`은 시험 시드 120개를 모두 시맨틱으로 분류한다. `81f8b4c`의 `(seed % 10000) >= 90`은 90개와 30개로 나눈다. HDD 시험 표는 앞 식을 적용했을 때와 같은 형태다. 실제로 어느 코드를 실행했는지는 확인하지 못했다. 검증 시드는 두 식으로 똑같이 나뉜다. 검증값이 달라진 이유는 여전히 남아 있다. 저장소의 모델·코드와 함께 보관된 쪽을 본표에 썼다. 두 결과를 합치거나 더 좋은 수치만 선택하지 않았다.

|`[PNG]` Option 2 V100 `sim` 트랙 학습 곡선|`[PNG]` Option 2 V100 `real_tb3` 트랙 학습 곡선|`[PNG]` Option 2 Final Student 3D Rollout (`PASS`)|
|:-:|:-:|:-:|
|<img src="docs/images/evidence_v4/phase3_learning_curves_sim.png" width="100%" alt="[PNG] Option 2 Sim Learning Curves">|<img src="docs/images/evidence_v4/phase3_learning_curves_real_tb3.png" width="100%" alt="[PNG] Option 2 Real TB3 Learning Curves">|<img src="docs/images/evidence_v4/phase3_sim_final_student.png" width="100%" alt="[PNG] Option 2 Final Student Rollout">|

|`[GIF]` Early (`upd=0`, `LOW-OBS HIT (x6)`, `159 steps`)|`[GIF]` Mid (`upd=24 Teacher`, `PASS`, `213 steps`)|`[GIF]` Final Student ONNX (`Option 2`, `PASS`, `210 steps`)|
|:-:|:-:|:-:|
|<img src="docs/images/evidence_v4/phase3_sim_early_evo.gif" width="100%" alt="[GIF] Phase 3 Early Rollout Seed 10118">|<img src="docs/images/evidence_v4/phase3_sim_mid_evo.gif" width="100%" alt="[GIF] Phase 3 Mid Rollout Seed 10118">|<img src="docs/images/evidence_v4/phase3_sim_final_student_evo.gif" width="100%" alt="[GIF] Phase 3 Final Student Rollout Seed 10118">|

GIF 3개는 보관된 `phase3_sim_evolution_meta.json`의 시드 10118을 쓴다. 왼쪽 `upd=0`은 시맨틱 보정 전 기반 모델을 뜻한다. 저상 접촉 6회·159스텝, 교사 24회 갱신 뒤 213스텝 통과, 최종 학생 210스텝 통과 순이다. 세 GIF는 HDD 파일과 일치한다. 위 PNG가 속한 `student_3d_video`는 따로 기록했다. Sim은 189스텝, Real TB3는 174스텝으로 둘 다 통과했다. 이 예시들은 120개 시험 시드의 집계와 구분한다.

</details>

<details>
<summary><strong>극한 3대 시나리오 5단계 비교 GIF · Phase 2-B 3D Dual-View 및 초기 학습 곡선 아카이브 펼쳐보기</strong></summary>

연막에 의한 LiDAR 오염(`smoke_lidar_corruption`), 가로지르는 이동 기둥(`dynamic_crossfire_alley`), U자 함정(`u_pocket_trap`)을 Phase 3 시점의 다섯 전략으로 비교했다. Phase 4의 3D 영상은 [§3.5][r40]에 있다.

[그림 생성 코드](scripts/host/render_comp5_gifs.py)가 읽은 Phase 2-B·Phase 3은 각각 `phase2b_strict`, `phase3_option2`다. §3.1의 표에는 뒤에 `_clean`이 붙은 다른 시험을 썼다. 여기서도 번호는 §3.1의 순서를 따른다. 옛 영상에는 각각 #15·#14·#11로 표시된다.

|`[GIF]` `#12 smoke_lidar_corruption` (Seed 2127)|`[GIF]` `#5 dynamic_crossfire_alley` (Seed 2127)|`[GIF]` `#15 u_pocket_trap` (Seed 3036)|
|:-:|:-:|:-:|
|<img src="docs/images/evidence/comp5_smoke_lidar_corruption.gif" width="100%" alt="[GIF] 5-Way smoke_lidar_corruption">|<img src="docs/images/evidence/comp5_dynamic_crossfire_alley.gif" width="100%" alt="[GIF] 5-Way dynamic_crossfire_alley">|<img src="docs/images/evidence/comp5_u_pocket_trap.gif" width="100%" alt="[GIF] 5-Way u_pocket_trap">|

왼쪽과 가운데는 1회차, 오른쪽은 10회차다. 같은 그림 안에서 난수 시드는 같다. 하지만 탐사 경로가 달라지면 그 경로에 놓는 잔해 위치도 달라진다. 예를 들어 교차 협곡 첫 낙석은 Phase 2-A에서 (9.866, −0.036) m, Phase 2-B와 Phase 3에서 (9.865, −0.012) m였다. 이 두 모델은 해당 시행에서 기지에 도착했으나 둘 다 충돌 판정으로 탈락했다.

<a id="early-recordings"></a>

|`[GIF]` `dynamic_crossfire_alley` 3D Dual-View (Phase 2-B)|`[GIF]` `smoke_lidar_corruption` 3D Dual-View (Phase 2-B)|`[PNG]` Phase 2-B V100 학습 곡선 (`39.81M` steps, Sim, 90-seed holdout)|
|:-:|:-:|:-:|
|<img src="docs/images/evidence/p2b_dynamic_crossfire_alley.gif" width="100%" alt="[GIF] 3D dynamic_crossfire_alley">|<img src="docs/images/evidence/p2b_smoke_lidar_corruption.gif" width="100%" alt="[GIF] 3D smoke_lidar_corruption">|<img src="docs/images/evidence/phase2b_learning_curves_sim.png" width="100%" alt="[PNG] Phase 2-B Learning Curves">|

**원본 MP4와 화면 기록.** Git에 저장된 세 파일은 1920×1080 영상이다. 재생 속도는 초당 30장(fps)이다. 시뮬레이션이 실제 시간보다 빠르거나 느리면 동영상의 길이와 화면 속 시계가 가리키는 시간이 달라진다.

|Phase 2-B v3 영상|재생 길이|화면의 복귀 시간|화면의 위치 오차|
|-|-:|-:|-:|
|[교차 협곡 1회차](docs/videos/phase2b_v3_dynamic_crossfire_alley_t01.mp4)|25.10 s|46.4 s|0.08 m|
|[교차 협곡 2회차](docs/videos/phase2b_v3_dynamic_crossfire_alley_t02.mp4)|45.23 s|89.7 s|0.09 m|
|[연기 2회차](docs/videos/phase2b_v3_smoke_lidar_corruption_t02.mp4)|77.83 s|70.7 s|0.07 m|

왼쪽 GIF는 교차 협곡 1회차, 가운데 GIF는 연기 2회차의 표시값과 일치한다. 연기 2회차의 과거 기록(`2a49e71`)은 70.4 s다. 영상과 기록이 같은 주행을 가리키는지는 확실하지 않음.

- **보관 문서**　[초기 15회 분석][r43] · [원리 해설][r44] · [Phase 2-B 요약][r45] · [`benchmark_results/`](benchmark_results/)

#### (4) 초기 실험에서 판정식과 학습 버전이 바뀐 과정

**2026년 11월 12–13일 · 터널과 붕괴 건물.** `07d151c`의 터널 보고서는 단거리 10회(진입 0.42–0.76 m)에서 10/10회, 동적 낙석을 넣은 심층 시도에서 1/20회 통과를 기록했다. 후자는 최대 진입 13.42 m, 마지막 시행은 0.00 m였다. 보고서는 `8e1e538`에서 삭제됐다. [실행기][r46]는 시작 위치와 통신이 끊긴 위치를 직선으로 이었다. 20개의 직선거리를 더한 값이 152.06 m다. 왕복 약 304 m는 이를 두 배로 잡은 추산이다. 실제로 지나온 길의 길이는 이 표로 확인할 수 없다.

[붕괴 건물 15회 보고서][r43](`dde535c`)는 낙석 3–6개를 배치했다. 11/15회(73.3%)가 통과했고 1·6·7·12회차는 시간 한도를 넘겼다. 성공한 시행의 보고 평균은 142.9 s, 47.26 cm다. 표에 반올림돼 실린 값으로 다시 계산하면 142.955 s, 47.265 cm다. 당시 시험기는 최종 추정 오차가 25 cm 이내이거나 `reached`가 참이면 통과시켰다. `MISSION_COMPLETE`·`DOCKING_SEARCH`·`DOCKING_APPROACH` 또는 복귀 시작 5 s 초과 뒤 0.12 m 이내 진입으로 `reached`를 설정했다. 이 규칙에서는 마지막 오차가 25 cm를 넘어도 통과할 수 있다. 실제로 통과한 11회의 오차는 46.31–48.47 cm다. 각 상태 전이가 적절했는지는 이 값만으로 확인할 수 없다. 연속 시행의 위치 보정 누적과 막힌 복도를 다시 탐색하는 문제가 다음 개발 과제가 됐다.

**2026년 11월 14–15일 · 5종에서 13종, 15종으로 확장.**

- `4dd00f1` 시기의 5종(붕괴·고밀도 붕괴·터널·주택·미로) 각 10회에서 [Baseline과 Phase 1](benchmark_results/ab_comparison/)은 각각 34/50, 49/50이었다. [초기 Phase 2](benchmark_results/phase2_sim2sim/)는 47/50(94.0%)이었다. [Phase 2-A](benchmark_results/phase2a_sim2sim/)는 학습 모델을 그대로 두고 좁은 곳에서 혼합 방식을 바꿨다. 주택에서 8/10이 9/10이 돼 전체 48/50(96.0%)이 됐다.
- 초기 [V100 두 트랙](benchmark_results/phase2_training_summary.json)은 각각 시드 101·202·303에 14,745,600스텝씩 총 44,236,800스텝, 두 트랙 합계 88,473,600(약 88.47M)스텝이었다. Sim 204,403 에피소드, Real TB3 187,716 에피소드다. 4종 평가 시드 10000–10059에서 학생의 도착률은 45/60(75.0%)과 38/60(63.3%)이었다. 이 시드들은 학습 중 어느 모델을 남길지 정할 때도 썼다.
- 위 학습 곡선의 Phase 2-B는 별도 `rl_v2_exp/phase2b_training_summary.json`의 **Sim 한 트랙**이다. 39,813,120스텝, 188,131 에피소드였고 U자 함정과 연속 좁은 문을 더한 6종 90개 평가 시드(10000–10089)에서 69/90(76.7%)이었다. 학생 231.6 KiB, CPU 평균 0.0419 ms, p95 0.0493 ms, p99 0.0578 ms였다. 곡선과 [1채널 Sim ONNX](src/disaster_recovery/config/sim_policy_student.onnx)(SHA-256 앞 8자리 `380a39e8`)는 HDD와 각각 같다. `602de66`은 Sim 가중치를 교체했고 [1채널 Real TB3](src/disaster_recovery/config/real_tb3_policy_student.onnx)는 `4dd00f1`과 같다.
- 추가 8종을 합친 Phase 2-B 130회는 초기 126/130(96.92%, 전체 평균 105.11 s), `v2_fixed` 127/130(97.69%, 100.88 s), 정면 접근 대기와 간섭 억제를 반영한 `v3_dynfix` 129/130(99.23%)이었다. `7501804`에서 연막과 교차 협곡을 추가했다.

**구형 도착 판정으로 계산한 150회.** 당시에는 충돌을 통과 조건에서 제외했다. 복귀 관측 뒤 완료·수동 복귀·도킹 상태에 도달해도 기지 오차가 0.85 m를 넘으면 실패였다. 완료 신호가 없어도 통과할 길이 있었다. 복귀나 비상 정지 기록이 있고 마지막 오차가 0.60 m 미만이면 성공으로 바꿨다.

|당시 전략|기존 13종|추가 2종|총 통과|전체 평균 s|성공 평균 s|성공 평균 경로 m|
|-|-:|-:|-:|-:|-:|-:|
|Baseline|77/130|3/20|80/150 (53.33%)|193.05|131.54|15.01|
|Phase 1|129/130|0/20|129/150 (86.00%)|128.60|108.63|14.56|
|Phase 2-A|123/130|1/20|124/150 (82.67%)|130.92|103.80|14.24|
|Phase 2-B `v3_dynfix`|129/130|20/20|149/150 (99.33%)|103.70|102.58|13.93|

[당시 요약][r45] 하단에는 원본 미보관이라고 돼 있지만 저장소의 5종 JSON과 HDD의 `rl_v2_exp`에 남은 시행을 대조해 이 표를 재구성했다. Phase 1·2-A의 추가 8종은 `bench_hard8_10trials`, 뒤의 2종은 `bench_hard8_phase1`·`bench_hard8_phase2a`를 썼다. Phase 2-B의 `bench_phase2b_v3_dynfix`에서 유일한 실패는 `collapsed_hard` 9회차(오차 510.01 cm)다. Baseline은 `bench_phase2b_v3_dynfix` 앞 13종에 `bench_hard8_phase1`에서 2종을 더해 당시 표를 확인했다. 교차 협곡만 해도 Baseline 3회가 성공한 번호는 같아도 묶음별 성공 경로 평균이 9.878·8.513·7.165 m였다. 이 표와 §3.1을 빼서 같은 시행에서 충돌로 탈락한 수를 구할 수 없다.

**2026년 11월 19–24일 · 시맨틱 입력과 엄격 판정의 변천.** 파일명 `sim_policy_student_semantic_v3.onnx`를 여러 세대에 다시 썼다. SHA-256은 당시 Sim 모델의 앞 9자리다.

|Git 기준|모델과 변경|Gazebo 원본에서 센 수|해석 범위|
|-|-|-|-|
|`3849fce`·`6380e3145`|초기 시맨틱 3채널, Sim 1,769,472스텝|144/150|구형 도착 기준으로 집계했다.|
|`a5332f8`·`d01968819`|[초기 v3 학습](benchmark_results/phase3_semantic_training_summary.json), 트랙마다 5,308,416스텝|당시 Phase 2-B 도착 146·엄격 104/150, v3 도착 143·엄격 87/150(58.0%)|도착 규칙은 이전과 같다. 낙석·스캔 충돌을 통과 조건에 추가했다.|
|`6bd2bbf`·`4389ac21a`|Option 2 첫 버전, Sim 414.7 KiB|[도착 143·엄격 119/150](benchmark_results/phase3_option2/)(79.3%)|15종에 시드 10개를 반복했다.|
|`cf8f7e2`·`340f4d06d`→`81f8b4c`·`821876c46`|보정 순서를 바꾸고 후단 게이트를 조정했다. Sim 412.7→415.0 KiB|`phase3_option2`의 Git 트리는 두 번 모두 `6bd2bbf`와 동일했다.|모델을 바꿀 때마다 119/150을 새로 얻었다는 근거는 없다.|
|`8ff38cd`·`821876c46`|최대 도착 오차 0.25 m, 시드 150개, 낙석 배치 일치|Phase 2-B 도착 140·엄격 96/150, Option 2 도착 141·엄격 96/150|§3.1은 이 묶음을 사용한다.|
|11월 24일 `phase3_final`|[실행기](scripts/host/run_phase3_final_bench.sh)의 `--proposed-strategy phase4`|[5종 50회](benchmark_results/phase3_final/)에서 도착 43·엄격 33/50|이름에 Phase 3가 들어가도 원본의 전략은 전부 Phase 4다.|

마지막 50회는 붕괴 10/10, U자 함정 8/10, 동적 장애물 홀 4/10, 교차 협곡 4/10, 연막 7/10이었다. Phase 4 개발 도중의 결과로, §3의 최종 집계와 합산하지 않았다. 초기 v3의 학습 환경에서는 120개 평가 시드에서 Sim 118/120(98.3%), Real TB3 116/120(96.7%)이었지만 Gazebo에서 얻은 87/150과 환경과 판정 방식이 다르다. 87/150은 Sim 가중치로 얻은 수치다. 그래서 학습 환경에서 얼마나 자주 도착했는지, 신경망이 어떤 값을 냈는지, 제어기 전체로 주행했을 때 어떤 결과를 얻었는지를 나눠 기록한다.

</details>

<a id="earlier-pictures"></a>

### 4.4 이전 실험의 그림 모음 (Baseline–Phase 2-B)

2026-11-13부터 11-15까지의 시뮬레이션 그림이다. 이 시기의 `PASS`와 "복귀 성공"은 **충돌을 실패로 세지 않은 옛 기준**이다. §3.1의 엄격한 성적과 직접 비교할 수 없다. 자세한 조건은 [§4.3의 마지막 항목](#early-recordings) 뒤에 있다. Phase 3은 §4.3, Phase 4는 §2.1과 §3.5, 2026-12-22–23의 그래프는 [§7.18](#return-20261223)에 있다.

<details>
<summary><strong>[PNG] Baseline과 Phase 1 비교: 5개 환경, 50쌍의 지도·성적·궤적 펼쳐보기</strong></summary>

같은 진입 경로와 낙석 배치에서 Baseline은 34/50회, Phase 1(격자 A\*)은 49/50회 돌아왔다. 도착 기준은 오차 85 cm 이하다.

|`[PNG]` 성공률·최종 오차·복귀 시간|
|:-:|
|<img src="docs/images/ab_kpi_overview.png" width="100%" alt="[PNG] A/B benchmark overview">|

|`[PNG]` 회차별 최종 오차 (세로축은 로그)|
|:-:|
|<img src="docs/images/ab_trial_pass_error_matrix.png" width="100%" alt="[PNG] Per-trial return error">|

|`[PNG]` 5개 환경의 평면도와 낙석 구역|`[PNG]` 다른 4개 환경의 대표 궤적|
|:-:|:-:|
|<img src="docs/images/ab_environment_maps.png" width="100%" alt="[PNG] Floor plans of the five environments">|<img src="docs/images/ab_other_envs_case_grid.png" width="100%" alt="[PNG] Paired trajectories in the other environments">|

|`[PNG]` 붕괴 건물 10회의 궤적: 주황색은 Baseline, 초록색은 Phase 1|
|:-:|
|<img src="docs/images/ab_collapsed_10trials_grid.png" width="100%" alt="[PNG] Ten paired trials in the collapsed building">|

|`[PNG]` Baseline, 붕괴 건물 3회차|`[PNG]` Phase 1, 같은 회차|
|:-:|:-:|
|<img src="docs/images/evidence/p1_collapsed_baseline_t03_outcome.png" width="100%" alt="[PNG] Baseline stuck in front of the debris">|<img src="docs/images/evidence/p1_collapsed_proposed_t03_outcome.png" width="100%" alt="[PNG] Phase 1 back at the start">|
|낙석 앞에서 멈춰 실패했다. [GIF](docs/images/evidence/p1_collapsed_baseline_t03.gif) (4 MB)|낙석을 돌아 8.4 cm 떨어진 곳에 도착했다. [GIF](docs/images/evidence/p1_collapsed_proposed_t03.gif) (5 MB)|

|`[PNG]` Phase 1, 고밀도 붕괴 2회차|`[PNG]` Phase 1, 터널 5회차 주행 중|`[PNG]` Phase 1, 동적 미로 7회차|
|:-:|:-:|:-:|
|<img src="docs/images/evidence/p1_collapsed_heavy_proposed_t02_outcome.png" width="100%" alt="[PNG] Phase 1 collapsed_heavy trial 2">|<img src="docs/images/evidence/p1_tunnel_proposed_t05_encounter.png" width="100%" alt="[PNG] Phase 1 tunnel trial 5">|<img src="docs/images/evidence/p1_maze_proposed_t07_outcome.png" width="100%" alt="[PNG] Phase 1 maze trial 7">|

</details>

<details>
<summary><strong>[PNG] 붕괴 건물 15회의 첫 벤치마크 (Baseline) 펼쳐보기</strong></summary>

11/15회 통과했고 1·6·7·12회차는 시간 안에 돌아오지 못했다. 그래프의 25 cm 점선은 도킹 완료 기준이다. 도킹 탐색을 시작한 것도 통과로 세었으므로, 통과한 회차의 오차가 46–48 cm다.

|`[PNG]` 15회의 궤적, 최종 오차, 복귀 시간|
|:-:|
|<img src="docs/images/collapsed_disaster_benchmark_trajectories.png" width="100%" alt="[PNG] 15 trials in the collapsed building">|

</details>

<details>
<summary><strong>[PNG] · [GIF] Phase 2 강화학습: 학습 곡선과 단계별 주행 펼쳐보기</strong></summary>

학습용 가상 환경에서 얻은 도착률이다. 학생 모델은 60개 평가 시드에서 Sim 75.0%, Real TB3 63.3%였다. Real TB3는 실차 조건을 흉내 낸 학습 환경의 이름이고, 실제 로봇의 성적이 아니다.

|`[PNG]` Sim 학습 곡선|`[PNG]` Real TB3 학습 곡선|
|:-:|:-:|
|<img src="docs/images/evidence/phase2_learning_curves_sim.png" width="100%" alt="[PNG] Phase 2 learning curves Sim">|<img src="docs/images/evidence/phase2_learning_curves_real_tb3.png" width="100%" alt="[PNG] Phase 2 learning curves Real TB3">|

|`[GIF]` 학습 초기 (25회 갱신)|`[GIF]` 학습을 마친 Sim 학생|`[GIF]` 학습을 마친 Real TB3 학생|
|:-:|:-:|:-:|
|<img src="docs/images/evidence/phase2_sim_early_upd25.gif" width="100%" alt="[GIF] Phase 2 early rollout">|<img src="docs/images/evidence/phase2_sim_final_student.gif" width="100%" alt="[GIF] Phase 2 Sim student">|<img src="docs/images/evidence/phase2_real_tb3_final_student.gif" width="100%" alt="[GIF] Phase 2 Real TB3 student">|
|시드 10002, 충돌|시드 10010, 도착|시드 10022, 도착|

세 영상은 시드가 달라 같은 장면의 전후 비교가 아니다. 아래는 같은 시드(10068)에서 본 Phase 2-B 재학습의 단계다.

|`[GIF]` 25회 갱신|`[GIF]` 150회 갱신|`[GIF]` 학습을 마친 학생|
|:-:|:-:|:-:|
|<img src="docs/images/evidence/phase2b_retrain_early_upd25.gif" width="100%" alt="[GIF] Phase 2-B retraining, early">|<img src="docs/images/evidence/phase2b_retrain_mid_upd150.gif" width="100%" alt="[GIF] Phase 2-B retraining, middle">|<img src="docs/images/evidence/phase2b_retrain_final_student.gif" width="100%" alt="[GIF] Phase 2-B retraining, final student">|
|시간 초과|도착|도착|

</details>

<details>
<summary><strong>[PNG] · [GIF] 15개 시나리오에서 네 단계 비교 (Baseline → Phase 2-B) 펼쳐보기</strong></summary>

**옛 기준의 성적이다.** 그래프의 Phase 2-B 149/150회(99.3%)는 충돌을 허용한 수다. 같은 Phase 2-B를 충돌까지 따져 다시 시험하면 도착 140/150회, 엄격 96/150회(64.0%)다(§3.1).

|`[PNG]` 시나리오별 성공률 (충돌 허용)|
|:-:|
|<img src="docs/images/phase2b_150trial_success_rate.png" width="100%" alt="[PNG] Success rate per scenario, collisions allowed">|

|`[PNG]` 시나리오별 평균 복귀 시간과 성공 경로 길이|
|:-:|
|<img src="docs/images/phase2b_efficiency_comparison.png" width="100%" alt="[PNG] Return time and path length per scenario">|

아래 GIF는 같은 회차를 네 단계로 돌린 것이다. 제목의 번호는 당시의 시나리오 번호다.

|`[GIF]` 여러 방이 있는 집 (`house_hard`) 8회차|`[GIF]` U자 함정 (`u_pocket_trap`) 10회차|
|:-:|:-:|
|<img src="docs/images/evidence/comp4_house_hard.gif" width="100%" alt="[GIF] 4-way house_hard">|<img src="docs/images/evidence/comp4_u_pocket_trap.gif" width="100%" alt="[GIF] 4-way u_pocket_trap">|
|네 단계 모두 도착|Phase 2-A만 실패|

|`[GIF]` 미끄러운 통로 (`slip_chicane`) 1회차|`[GIF]` 연기 (`smoke_lidar_corruption`) 1회차|`[GIF]` 교차 협곡 (`dynamic_crossfire_alley`) 1회차|
|:-:|:-:|:-:|
|<img src="docs/images/evidence/comp4_slip_chicane.gif" width="100%" alt="[GIF] 4-way slip_chicane">|<img src="docs/images/evidence/comp4_smoke_lidar_corruption.gif" width="100%" alt="[GIF] 4-way smoke_lidar_corruption">|<img src="docs/images/evidence/comp4_dynamic_crossfire_alley.gif" width="100%" alt="[GIF] 4-way dynamic_crossfire_alley">|
|Baseline만 실패|Phase 2-B만 도착|Phase 2-B만 도착|

</details>

<details>
<summary><strong>[PNG] Phase 2-A · Phase 2-B의 3D 주행 화면 펼쳐보기</strong></summary>

왼쪽은 Gazebo, 오른쪽은 RViz2의 지도다. 표의 시간과 오차는 화면에 표시된 값이다. GIF는 파일이 커서 링크로 두었다.

|`[PNG]` U자 함정 10회차|`[PNG]` 미끄러운 통로 1회차|`[PNG]` 여러 방이 있는 집 8회차|
|:-:|:-:|:-:|
|<img src="docs/images/evidence/u_pocket_trap_proposed_rl_t10_outcome.png" width="100%" alt="[PNG] Phase 2-B u_pocket_trap trial 10">|<img src="docs/images/evidence/slip_chicane_proposed_rl_t01_outcome.png" width="100%" alt="[PNG] Phase 2-B slip_chicane trial 1">|<img src="docs/images/evidence/house_hard_proposed_rl_t08_outcome.png" width="100%" alt="[PNG] Phase 2-B house_hard trial 8">|
|87.1 s, 8.4 cm. [GIF](docs/images/evidence/phase2b_u_pocket_trap_t10.gif) (29 MB)|92.8 s, 7.8 cm. [GIF](docs/images/evidence/phase2b_slip_chicane_t01.gif) (29 MB)|87.7 s, 9.4 cm. [GIF](docs/images/evidence/phase2b_house_hard_t08.gif) (26 MB)|

|`[PNG]` 동적 장애물 홀 1회차|`[PNG]` 동적 장애물 홀 2회차|`[PNG]` Phase 2-A, 동적 미로 7회차|
|:-:|:-:|:-:|
|<img src="docs/images/evidence/dynamic_gauntlet_proposed_rl_t01_outcome.png" width="100%" alt="[PNG] Phase 2-B dynamic_gauntlet trial 1">|<img src="docs/images/evidence/dynamic_gauntlet_proposed_rl_t02_outcome.png" width="100%" alt="[PNG] Phase 2-B dynamic_gauntlet trial 2">|<img src="docs/images/evidence/p2_sim2sim_maze_t07_outcome.png" width="100%" alt="[PNG] Phase 2-A maze trial 7">|
|46.9 s, 8.0 cm. [GIF](docs/images/evidence/phase2b_dynamic_gauntlet_t01.gif) (18 MB)|45.3 s, 7.5 cm. [GIF](docs/images/evidence/phase2b_dynamic_gauntlet_t02.gif) (19 MB)|23.6 s, 8.2 cm. [GIF](docs/images/evidence/p2_sim2sim_maze_t07.gif) (3 MB)|

</details>

단계별 구조 그림은 [알고리즘 변천사](docs/알고리즘_및_강화학습_기법_단계별_변천사.md)에 있다.

---

<a id="run-guide"></a>

## 5. 빠른 시작 (설치 · 시뮬레이션 · Phase 4 벤치마크 재현 · 테스트)

### 5.1 Phase 4 벤치마크 및 3D 증빙 재현

**실행 범위.** 처음 설치하는 경우 §5.2의 설치·빌드를 먼저 마치고 저장소 루트에서 실행하라. 아래는 ROS 2 Humble·Gazebo 11에 맞춘 **주 저장소 시험기의 사용 예**다. 지금 이 명령을 실행하면 새 시험이 된다. 같은 숫자를 시드로 넣어도 저장한 궤적이 그대로 나오지는 않는다. 별도 R8 평가는 §7.7의 정해진 절차를 쓴다.

> [!CAUTION]
> [A/B 시험기][r28]는 기본 출력 `benchmark_results/ab_comparison`에 같은 이름의 파일을 쓴다. [Phase 4 시맨틱 시험기][r29]도 저장소에 고정된 기본 출력이 있다. 아래에서는 이전 기록과 분리된 새 디렉터리를 지정한다. **실물 로봇과 다른 시험에서 분리한 시뮬레이션 환경**에서만 실행하라. `--kill-stale`은 다른 Gazebo와 제어기까지 종료할 수 있다. 로그 경로 `/tmp/disaster_recovery`도 공유하므로 동시에 실행하지 마라.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=burger
export ROS_LOCALHOST_ONLY=1
out_dir=$(mktemp -d /tmp/disaster-bench.XXXXXXXX) || exit 1
printf 'Output directory = %s\n' "$out_dir"

# 각 명령은 한 맵에서 Phase 4 전략 10회만 실행한다.
python3 scripts/host/ab_disaster_benchmark.py --scenario dynamic_crossfire_alley --trials 10 \
  --proposed-strategy phase4 --proposed-only --out-dir "$out_dir/crossfire_sim"
python3 scripts/host/ab_disaster_benchmark.py --scenario dynamic_gauntlet --trials 10 \
  --proposed-strategy phase4_real --proposed-only --out-dir "$out_dir/gauntlet_real_onnx"

# Phase 4 두 모델에 시맨틱 A* 비용을 적용한다. 각각 10회다.
python3 scripts/host/run_phase4_semantic_benchmark.py --modes phase4_sim,phase4_real --trials 10 \
  --enable-semantic-astar-cost --out-json "$out_dir/phase4_semantic.json"
```

- `phase4`는 Sim v4.4, `phase4_real`은 Real TB3 v3를 지정한다. 모두 `recovery_params.yaml`을 읽고 `recovery_strategy:=proposed_rl`로 실행한다. 시맨틱 정책·동적 추적기·CBF를 켜고 ArUco 도킹은 끈다. `cbf_v_min`은 각각 −0.06, −0.08 m/s다. 두 번째 명령도 실차용 가중치를 시뮬레이션 속도 설정으로 시험한다.
- `--proposed-only`를 빼면 기본 비교군도 실행한다. `--scenario all`은 기본 5종, `hard8`은 추가 8종, `all15`와 과거 이름 `all13`은 모두 15종이다. 기본 `--seed 2026`, `--rtf 4.0`은 각각 시작 시드와 목표 시뮬레이션 배속이다. 새 배치의 시행 시드는 $2026 + 1000j + 101i$다. 목록에서 맵 번호 $j$는 0부터, 시행 번호 $i$는 1부터 센다. 단일 맵을 따로 실행하면 항상 $j=0$이다.
- 기본 도착 오차는 `--max-arrival-error-m 0.25`다. `--allow-collision-pass`는 충돌 제외 조건만 풀며 예전 0.85 m 도착 규칙 전체를 복원하지 않는다. `--gz-port`(기본 11345)와 `--ros-domain-id`(기본 환경값)를 따로 지정할 수 있다.
- 시맨틱 시험의 `enable_semantic_astar_cost` 기본값은 이 스크립트 안에서 `true`다. `--disable-semantic-astar-cost`로 끌 수 있다. Phase 2-B·3 비교 로그는 `false`다. 시맨틱 시험은 기본 `--gz-port 11362`, `--ros-domain-id 62`, `--rtf 3.5`, `--max-sim-sec 130.0`을 사용한다.
- 실행 로그에서 `[PROPOSED_RL]`의 모델 파일명과 `channels`를 확인하라. 파일 누락·로드 실패 시 다른 모델을 선택하거나 A\*로 계속 주행할 수 있다. 명령줄만으로 어느 정책이 실행됐는지 판별할 수 없다.

**3D 녹화에 쓴 명령.** [녹화기](scripts/host/record_phase4_semantic_3d.py)는 10회차의 배치(시드 3336)를 따로 주행한다. 기본 Gazebo 포트 11368, ROS 도메인 68, Xvfb 화면 `:98`을 쓴다. `/hdd/evidence/phase4_semantic`과 `docs/images/evidence_v4`에 고정된 파일명을 쓴다. 기존 영상을 덮어쓸 수 있다. 저장소 사본과 새 출력용 공간을 쓰고, 보관용 HDD는 이 환경에 연결하지 마라.

```bash
python3 scripts/host/record_phase4_semantic_3d.py --display :98 --rtf 2.0
```

<details>
<summary><strong>Phase 3 비퇴행 · 시맨틱 스위트 재현 명령어 펼쳐보기</strong></summary>

[Phase 3 시맨틱 스위트][r39]는 `/ws/yolo26n.pt`, `benchmark_results/phase3_semantic_v3`, `docs/images` 또는 `/hdd/evidence/phase3_semantic` 등 모드별로 고정한 경로를 쓴다. 아래 절차도 보관본과 분리한 사본과 새 출력 공간을 전제로 한다.

```bash
out_dir=$(mktemp -d /tmp/disaster-phase3.XXXXXXXX) || exit 1
# 비시맨틱 환경의 단일 맵 예다. 15종은 --scenario all15로 선택한다.
python3 scripts/host/ab_disaster_benchmark.py --scenario collapsed --trials 10 \
  --proposed-strategy proposed_rl \
  --context-rl-onnx "$PWD/src/disaster_recovery/config/sim_policy_student_semantic_v3.onnx" \
  --out-dir "$out_dir/collapsed"

# 아래 네 명령은 전용 사본에서 모드를 하나씩 선택한다.
python3 scripts/host/run_phase3_semantic_suite.py --mode check-yolo
python3 scripts/host/run_phase3_semantic_suite.py --mode ab10 --trials 10
python3 scripts/host/run_phase3_semantic_suite.py --mode record-e2e
python3 scripts/host/run_phase3_semantic_suite.py --mode record-ab
```

첫 명령은 신경망 파일을 교체한다. 3채널 모델을 읽지만 `use_semantic_rl_policy`는 꺼져 있다. 이 명령으로 물체 종류와 좌표를 넣는 시연까지 실행되지는 않는다. 뒤의 네 모드는 차례로 YOLO 확인, 시맨틱 회피 A/B 10회, `/map`·YOLO·좌표를 담은 3패널 녹화, 두 전략의 비교 녹화다. 기본 포트 11360, 도메인 60, 화면 `:98`, 목표 배속 3.5다.

</details>

### 5.2 통합 웹 관제 대시보드 (`web_telemetry_node`) · 시뮬레이션 (`sim.py`) · 원터치 실행 (`start.py`)

**실행 경로를 하나씩 선택하라.** 아래 명령은 각각 독립된 예다. `sim.py`는 시작할 때 같은 환경의 `gzserver`·`gzclient`·Cartographer·복귀 제어기를 이름으로 종료한다. 시작·종료 스크립트를 다른 시험이나 실차 노드가 실행 중인 호스트에서 함께 쓰지 마라.

```bash
# 웹 관제 화면 단독 실행
ros2 run disaster_recovery web_telemetry_node

# 이미 실행 중인 ROS 시스템에 웹 노드만 추가
ros2 run disaster_recovery web_telemetry_node --ros-args -p auto_launch_stack:=false

# 실험실의 고정 경로를 사용하는 Gazebo 실행 예
python3 scripts/host/sim.py
python3 scripts/host/sim.py --tunnel
python3 scripts/host/sim.py --yolo
python3 scripts/host/sim.py --headless

# 실차용 실험실 구성에서 상태 확인, 시작, 종료
python3 scripts/host/start.py --status
python3 scripts/host/start.py
python3 scripts/host/start.py --stop
python3 scripts/host/stop.py
```

**웹 관제.** [`web_telemetry_node.py`][r47]와 [`phase4_telemetry_hud.html`][r48]이 화면을 구성한다. 기본 수신 주소는 `127.0.0.1`, 포트는 `8080`이다. 같은 호스트에서 `http://localhost:8080`을 연다. 기본 `auth_token`은 비어 있다. 설정하면 조종·연결 신호 변경 요청에 `X-Auth-Token`을 확인한다.

- 단독 실행은 현재 보이는 ROS 노드의 이름을 먼저 확인한다. `auto_launch_stack:=true`이면 `host_ai_pipeline`이 없을 때 `host_station.launch.py`를 시작한다. `auto_launch_cartographer:=true`이고 `cartographer_node`가 없으면 `turtlebot3_cartographer`도 시작한다. `host_station.launch.py use_web_hud:=true`로 함께 띄운 경우에는 `auto_launch_stack:=false`가 전달된다.
- `/map`의 점유 격자와 `/robot_description`의 TB3 URDF를 위에서 본 화면에 표시한다. 상태는 서버 발신 이벤트(SSE) `/api/events`로 기본 10 Hz에 보내고 지도 이미지는 `/api/map.png`로 제공한다. `/detection/image`는 `/video/yolo`의 MJPEG 영상으로 보낸다(반복마다 0.067 s 대기, 최대 약 15 FPS). 사람과 음성 경보도 표시한다.
- **복귀 진단**을 펼치면 `/recovery/status`의 상태와 원인(`FAULTS`), CBF 누적 통계 9개, 온보드 YOLO의 단계별 최근 지연·지수이동평균(EMA)과 제외 사유 6종을 볼 수 있다. 상단 Hz는 SSE 설정값이다. 선속도·각속도는 `/cmd_vel` 명령이다. MQ-2 표시 기준 0.40과 제어기의 `gas_threshold` 설정은 다를 수 있다.
- `topics`의 `age_s`는 웹 노드가 유효한 값을 받은 뒤 단조 시계로 잰 초 단위 경과 시간이다. 가스 4개 토픽은 2초, 게이트·온보드 상태는 3.5초, 나머지 7개 주기 토픽은 3초부터 `online=false`로 표시한다. 처음부터 미수신인 경우와 수신 지연, I2C 오류, 실제 0을 구분한다. `/aruco/dock_complete`와 `/blackbox/trigger` 로그는 신호 수신만 뜻한다.
- 방향 패드나 `WASD`·방향키를 누르는 동안 `/cmd_vel_remote`로 명령을 보낸다. `Space`는 정지다. 브라우저에서 이동 명령을 보내다 멈추면 웹 노드는 0.05 s마다 마지막 입력 시각을 본다. 0.20 s를 넘기면 속도 0을 보낸다. 제어기 자체의 원격 명령 감시 문턱 1.0 s와 별개다.
- `H` 키는 `/host/enable_heartbeat`로 호스트 AI에 발행 중단·재개를 요청한다. 실제 `/heartbeat` 수신 여부는 **호스트 HB**에서 확인한다. 물리적인 비상 정지 기능은 없다.
- SSE 연결이 끊기거나 3.5초 동안 상태 스냅샷이 없으면 이동 입력을 해제한다. 이동 중이었다면 정지 요청을 보내고 재연결 후 새 입력을 기다린다. HTTP 화면은 연결 대기 중에 모의 데이터를 표시하지 않는다. HTML 파일을 직접 열면 동적 교차 통로·가스 누출 복도·ArUco 도킹 데모를 볼 수 있다.

**대화형 시뮬레이션.** [`sim.py`](scripts/host/sim.py)는 `/home/lab/disaster_recovery_ws`의 소스·빌드 경로를 쓰고 `--yolo`에서 `/home/lab/ros2_ai_venv`도 참조한다. `ROS_LOCALHOST_ONLY=1`, `ROS_DOMAIN_ID=0`, Gazebo 포트 11345로 설정한다. 기본 `--collapsed`는 붕괴 건물이다. `--tunnel`, `--house`, `--maze`, `--world world`, `--world empty`로 환경을 선택한다. `--headless`는 `gzclient`만 끈다. Cartographer와 RViz2는 `--no-slam`으로, 내장 조종기는 `--no-teleop`으로 끈다. `--stop`은 관련 프로세스를 정리한다.

- `W`·`A`·`S`·`D`는 이동, `Space`는 정지, `Q`는 종료다. `O`는 지나온 경로에 붕괴 암석(`disaster_debris`, 요청 3–6개)을 배치하거나 제거한다. `H`는 내장 신호를 전환하고 `R`은 다시 켠다.
- **`--yolo`의 차이.** `/camera/image_raw`, `use_compressed:=false`, `rotation_angle:=0`으로 호스트 YOLO26n과 `semantic_map_node`를 시작한다. 이때 연결 신호는 호스트 AI가 보낸다. 내장 조종기 쪽 신호는 시작하지 않는다. 내장 `H`·`R`로 호스트 AI의 발행을 바꿀 수 없다. `--no-teleop`과 YOLO 비활성을 함께 고르면 내장 신호도 없다. 이 스크립트는 기본 `baseline`을 쓰며 `--yolo`에서 도킹 요청은 켜도 `aruco_docking` 노드를 띄우지 않는다.
- WSL2(WSLg)에서는 `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`를 요청한다. `--software`는 `llvmpipe`를 지정한다. Docker/Xvfb 3D 녹화기는 `unset QT_QPA_PLATFORM_PLUGIN_PATH QT_PLUGIN_PATH` 뒤 `vglrun`과 NVIDIA EGL 설정 파일이 있을 때 `vglrun -d egl`을 사용한다. 그 밖에는 소프트웨어 렌더링을 요청한다. 이 설정만으로 V100이 실제로 그림을 그렸는지는 알 수 없다.

**실차 통합 실행.** [`start.py`](scripts/host/start.py)는 기본적으로 SSH로 Pi의 `$HOME/disaster_recovery_ws/scripts/rpi/start_all.sh`를 호출하고 호스트 AI·Cartographer·조종기를 시작한다. `--host-only`, `--robot-only`, `--tmux`, `--no-cartographer`, `--no-teleop`으로 범위를 바꾼다. 호스트의 작업 경로, 가상 환경과 `/home/lab/yolo26n.pt`가 고정돼 있다. `/home/lab/wasd_teleop.py`가 없거나 `--legacy-teleop`이면 `teleop_twist_keyboard`를 선택한다. `--sim`은 `/home/lab/sim.py`를, [`stop.py`](scripts/host/stop.py)는 `/home/lab/start.py --stop`을 찾는다. 저장소를 복제해도 이 경로들이 자동으로 생기지는 않는다. 다른 위치에 설치했다면 아래의 단계별 명령을 참조하라.

<details>
<summary><strong>설치 · 빌드 · 단계별 수동 실행 및 <code>host_station.launch.py</code> 인자 펼쳐보기</strong></summary>

#### 1) 공통 환경 (`$HOME/.bashrc` · Host PC와 RPi 4)

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=LDS-01          # RPi 4
```

위 값은 **실물 로봇과 호스트가 같은 ROS 2 도메인으로 통신할 때**의 예다. 시뮬레이션의 로컬 전용 설정과 터미널을 분리하라. 새 터미널에서는 빌드한 작업 공간의 `install/setup.bash`도 읽어야 한다.

#### 2) Host PC (WSL2) 및 RPi 4 패키지 설치 · 빌드

> **기존 장비 갱신(2026-12-16).** [장비별 ONNX Runtime 설정과 클린 빌드 절차](docs/onnxruntime_device_setup.md#clean-build)를 먼저 확인한다. Pi는 **1.19.2**, WSL은 **프로젝트 1.22.1**과 사용자 환경 1.23.2를 유지한다. WSL의 미추적 `colcon.meta`와 외부 훅, 현장 지도는 보존한다. 아래 신규 설치 예를 기존 장비에 일괄 적용하지 않는다. [CPU 추론 A/B 결과와 한계](docs/onnxruntime_device_setup.md#results)

Windows에서 WSL2를 쓴 실험실 설정의 예는 `C:\Users\<user>\.wslconfig`에 둔다. 적용할 때 Windows 쪽에서 `wsl --shutdown`을 실행하면 해당 환경에서 실행 중인 작업도 중단된다. Linux를 직접 쓰는 호스트에는 이 파일이 필요 없다.

```ini
[wsl2]
networkingMode=mirrored
dnsTunneling=true
firewall=true
autoProxy=true
```

**관제 PC 설치 예.** Ubuntu 22.04와 ROS 2 Humble의 패키지 저장소가 준비된 환경을 전제로 한다. 아래 CUDA 12.1용 PyTorch 인덱스와 Python 버전 고정은 당시 WSL2 조합이다. WSL 내부에 별도의 Linux용 NVIDIA 드라이버를 설치하는 절차는 포함하지 않는다.

```bash
sudo apt install -y ros-humble-desktop ros-humble-cv-bridge \
  ros-humble-teleop-twist-keyboard ros-humble-camera-calibration \
  ros-humble-turtlebot3-cartographer ros-humble-turtlebot3-gazebo \
  ros-humble-gazebo-ros-pkgs python3-colcon-common-extensions python3-pip
pip3 install torch torchvision --index-url https://download.pytorch.org/whl/cu121
pip3 install ultralytics faster-whisper paramiko onnxruntime
pip3 install "numpy==1.26.4" "opencv-python==4.10.0.84"
python3 -c "import torch; print(torch.cuda.is_available())"
python3 -c "import cv2, cv_bridge, onnxruntime; print(cv2.__version__, onnxruntime.__version__)"
```

- 첫 확인 명령의 `torch.cuda.is_available()`에서 `True`가 나와도 PyTorch가 CUDA를 쓸 수 있다는 뜻만 갖는다. ONNX Runtime과 녹화기가 어떤 장치를 쓰는지는 각각 확인해야 한다.
- `cv_bridge`가 NumPy 1.x에 맞춰져 있던 환경에서 NumPy 2.x와의 호환 문제가 있었다. 연구 서버의 별도 Dockerfile은 PyTorch `cu124`, `numpy<2`, `opencv-python<4.10`, `onnxruntime-gpu`를 요청했다. 위 예와 동일한 패키지 명세가 아니다. 버전 범위만으로 당시 설치 환경을 복원할 수 없다.
- `yolo26n.pt`는 저장소에 들어 있지 않다. 호스트에서 Ultralytics가 이름으로 가중치를 구할 수 있거나 로컬 파일을 지정해야 한다. 오프라인 환경에서는 미리 준비하라. 3D 녹화는 모드에 따라 Xvfb·FFmpeg·RViz2·`slam_toolbox` 등을 추가로 사용한다.

**RPi 4 설치와 확인 예.** [`package.xml`][r49]과 [`setup.py`](src/disaster_recovery/setup.py)는 모델 실행 환경까지 자동 구성하지 않는다. 카메라는 아래 실행 예에서 `camera_ros`를 사용한다. `ros-humble-v4l2-camera` 설치만으로 이 실행 파일을 확인할 수 없다.

```bash
sudo apt install -y ros-humble-v4l2-camera ros-humble-cv-bridge python3-opencv \
  ros-humble-image-transport-plugins ros-humble-turtlebot3-bringup \
  python3-smbus i2c-tools alsa-utils python3-colcon-common-extensions
sudo usermod -aG i2c,audio "$USER"
# 그룹 변경 뒤 다시 로그인해 확인한다.
arecord -l
ros2 pkg executables camera_ros
python3 -c "import cv2, cv_bridge, numpy, onnxruntime; print(numpy.__version__, onnxruntime.__version__, hasattr(cv2, 'aruco'))"
```

`camera_ros camera_node`, 카메라 드라이버와 장치별 보정 파일, TurtleBot3의 보드·센서 설정, OpenCV의 `aruco`와 ONNX Runtime을 확인한다. 과거 재생 시험에 사용한 Pi 환경 중 하나는 aarch64·Python 3.10.12·NumPy 1.26.4·ONNX Runtime 1.19.2였다. 온보드 YOLO에는 추가로 NCNN과 외부 모델 디렉터리가 필요하다. 음성 입력은 `arecord -l`에서 실제 장치 번호를 보고 맞춘다. 실험 당시 AB13X USB Audio는 card 1이고 설정은 `plughw:1,0`이었다.

**새 작업 공간을 만들고 빌드하는 예.** 두 장치에서 같은 소스 버전을 선택한다. 기존 체크아웃에서는 저장소 루트에서 빌드 단계만 실행한다. 아래 `git clone`은 대상 디렉터리가 없는 경우에 사용한다.

```bash
git clone https://github.com/rjw136-lab/disaster_recovery_ws.git "$HOME/disaster_recovery_ws"
cd "$HOME/disaster_recovery_ws" || exit 1
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select disaster_recovery
source install/setup.bash
ros2 pkg executables disaster_recovery
```

`git clone`은 원격 저장소의 기본 브랜치를 가져온다. 로컬의 미커밋 계측 파일과 외부 연구 후보는 포함하지 않는다. 두 장치의 `git rev-parse HEAD`와 `git status --short` 결과, 모델 파일의 해시를 비교하라.

#### 3) 단계별 수동 실행 및 상태 모니터링

**실험실의 통합 실행 경로.** 당시 Tailscale 접속 예는 `ssh lab@100.91.141.24`였다. 이 주소와 계정은 현장 설정이다. Pi에서 저장소 루트로 이동한 뒤 `ROS_TAILSCALE=1 bash scripts/rpi/start_all.sh`를 사용하면 [통합 스크립트](scripts/rpi/start_all.sh)가 `$HOME/ros_tailscale.sh`를 읽는다. 이 외부 설정 파일은 저장소에 없다. 기존 프로세스를 정리한 뒤 아래 1–3단계를 시작하며 기본값은 `robot_onboard_real.launch.py enable_phase4:=true`다. Tailscale 원격 링크는 100,000 µs마다 한 장(목표 10 FPS)에 JPEG 품질 40을 요청한다. 로컬 링크에서는 66,666 µs마다 한 장(약 15 FPS)에 품질 70을 요청한다.

**LiDAR 자동 복구.** 이 스크립트는 LiDAR를 켠 뒤 15초 안에 `/scan`이 오는지 확인한다. 오지 않으면 Pi의 USB 전원을 10초 동안 껐다 켜고 다시 확인한다. 최대 두 번 한다. 그래도 스캔이 없으면 경고를 남기고 나머지 노드를 시작한다. 이때는 조종만 할 수 있다. 통신이 끊기면 로봇은 멈춘 채 복귀하지 않는다(`#119`). Raspberry Pi 4에만 맞춘 기능이며, Pi마다 아래 설정이 한 번 필요하다. 이 설정은 USB 전원을 끄고 켜는 명령 네 개만 비밀번호 없이 허용한다.

```bash
sudo apt install uhubctl
U=/usr/sbin/uhubctl
echo "$USER ALL=(root) NOPASSWD: $U -l 2 -a off, $U -l 1-1 -a off, $U -l 1-1 -a on, $U -l 2 -a on" | sudo tee /etc/sudoers.d/020_uhubctl
sudo chmod 0440 /etc/sudoers.d/020_uhubctl && sudo visudo -c
```

**로봇을 멈추는 방법.** SSH가 끊겨도 로봇 노드는 계속 실행된다. SSH 창을 닫아도 로봇은 멈추지 않는다. 멈추려면 실행한 터미널에서 `Ctrl+C`를 누르거나 Pi에서 `bash scripts/rpi/stop_all.sh`를 실행하라. 화면에 나오던 출력은 Pi의 `/tmp/start_all.log`에 남는다.

`--phase2b`는 실차 설정에서 `enable_phase4:=false`로 바꾼다. `--baseline`은 `robot_onboard.launch.py`를 쓴다. 실차 설정에서는 모델 디렉터리 존재 여부에 따라 온보드 YOLO까지 시작할 수 있다. `--no-onboard-yolo`로 끌 수 있다. 세부 우선순위는 [온보드 검증][r7]을 참조하라.

**수동 실행 경로.** 각 장시간 실행 명령은 별도의 터미널에서 시작한다. 이미 통합 실행한 노드는 중복 실행하지 마라.

|#|기기|명령과 역할|
|:-:|:-|:-|
|1|RPi 4|`ros2 launch turtlebot3_bringup robot.launch.py`로 모터·센서 인터페이스를 시작한다.|
|2|RPi 4|아래 카메라 명령은 로컬 링크용이다. `bash scripts/rpi/start_camera.sh`는 보정 파일을 찾고 `stream_gate_node`가 없으면 시작도 시도한다.|
|3|RPi 4|`ros2 launch disaster_recovery robot_onboard_real.launch.py` 또는 기본 프로파일 `ros2 launch disaster_recovery robot_onboard.launch.py`를 선택한다. 양쪽 모두 `audio_capture_node`, `stream_gate_node`, `cmd_vel_watchdog`을 포함한다. `aruco_docking`은 설정 파일의 `use_aruco_docking`이 `true`일 때만 시작한다. 게이트만 따로 시험하는 명령은 `ros2 run disaster_recovery stream_gate_node`다.|
|4|Host|`ros2 run disaster_recovery web_telemetry_node` 또는 `ros2 launch disaster_recovery host_station.launch.py`를 선택한다. 후자는 `use_rviz:=true`, `use_web_hud:=true`를 선택할 수 있다.|
|5|Host|실차 DDS 설정에서 `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r /cmd_vel:=/cmd_vel_remote`로 명령을 보낸다.|
|6|Host|자동 기동하지 않았다면 `ros2 launch turtlebot3_cartographer cartographer.launch.py use_rviz:=false`와 `ros2 run rviz2 rviz2 -d src/disaster_recovery/config/disaster_cartographer.rviz`를 쓴다.|

**2단계 카메라 명령**은 저장소 루트에서 실행한다. `start_camera.sh`를 먼저 써서 게이트가 동작 중이면 3단계에서 중복될 수 있다. 1–3단계를 직접 구성할 때는 이 명령으로 카메라만 켠다.

```bash
ros2 run camera_ros camera_node --ros-args \
  -p width:=640 -p height:=480 -p format:=BGR888 -p sensor_mode:=1640:1232 \
  -p AeEnable:=true -p AeExposureMode:=1 \
  -p FrameDurationLimits:="[66666, 66666]" -p jpeg_quality:=70 -p use_node_time:=true \
  -r /camera/image_raw/compressed:=/robot_local/camera/image_raw/compressed \
  -p "camera_info_url:=file://$PWD/src/disaster_recovery/config/imx219_640x480_fullfov.yaml"
```

> [!WARNING]
> 조종 명령은 `/cmd_vel_remote`로 보내라. `/cmd_vel`로 직접 보내면 복귀 제어기의 원격 명령 차단을 거치지 않는다. 호스트에서 `/robot_local/*`을 구독하지 마라. `ros2 topic echo`, `ros2 topic hz`, RViz도 구독자가 될 수 있다. 그 구독자를 위해 DDS가 Wi-Fi로 데이터를 직접 보낼 수 있다. 그러면 `stream_gate_node`가 공개 토픽을 막아도 무선 전송이 이어진다.

다음 명령으로 공개 토픽의 상태와 경보를 확인한다.

```bash
ros2 topic echo /recovery/status
ros2 topic echo /stream_gate/status
ros2 topic echo /disaster/victim_alert
ros2 topic echo /disaster/audio_alert
```

#### 4) `host_station.launch.py` 주요 인자

|인자|기본값|설명|
|:-|:-:|:-|
|`yolo_model_path`|`yolo26n.pt`|YOLO 가중치 경로/이름|
|`image_topic`/`use_compressed`|`/camera/image_raw/compressed`/`true`|카메라 토픽 및 압축 이미지 구독 (Wi-Fi 대역폭 절약)|
|`rotation_angle`/`show_window`|`270`/`true`|영상 회전 (0/90/180/270)/OpenCV 탐지 창 표시|
|`heartbeat_rate_hz`|`10.0`|Heartbeat 발행 주파수(Hz)|
|`confidence_threshold`/`person_conf_threshold`|`0.40`/`0.55`|YOLO 추론 임계값/조난자 알림 임계값|
|`only_person_detection`/`min_consecutive_detections`|`false`/`2`|COCO person 단독 추론 여부 (노드 단독 기본 `True`)/연속 탐지 프레임 수|
|`cuda_device`|`0`|GPU 번호 (`host_ai_pipeline` 내부 `yolo_max_fps` 기본 `15.0`)|
|`whisper_model_size`/`whisper_device`/`whisper_compute_type`|`base`/`cuda`/`int8`|Faster-Whisper 모델·디바이스(초기화 실패 시 `cpu`·`int8`로 재시도)·양자화|
|`use_rviz`|`false`|`disaster_station.rviz`로 RViz2 동시 실행|
|`use_web_hud`/`web_hud_port`|`false`/`8080`|통합 웹 관제 대시보드(`web_telemetry_node`) 동시 실행 및 HTTP 포트|
|`victim_alert_cooldown_sec`|`5.0`|사람 재알림 간격(s)|
|`enable_semantic_map`/`use_sim_time`|`true`/`false`|지도 노드 사용 여부와 시뮬레이션 시계 사용 여부|

</details>

### 5.3 Docker 전체 테스트

다음은 연구 서버에서 사용한 전체 테스트 명령이다. 저장소 루트에서 수집해 `scripts/host`도 포함한다. `jwroh_ros2_humble`은 당시의 컨테이너 이름이다. 호스트의 `/home/jwroh/ws`는 `/ws`, `/home/jwroh/hdd`는 `/hdd`에 대응했다. 자료를 읽기만 하는 것과 시스템에서 쓰기를 금지하는 것은 다르다. 서버의 별도 Compose 파일에는 `/hdd` 뒤에 읽기 전용을 뜻하는 `:ro`가 없다. 과거 자료를 보호하려면 읽기 전용 연결 여부를 먼저 확인하라.

```bash
docker exec jwroh_ros2_humble bash -lc 'source /opt/ros/humble/setup.bash && cd /ws/disaster_recovery_ws && PYTHONPATH=src/disaster_recovery:$PYTHONPATH pytest -q -ra --tb=short'
```

[2026-12-11 기록 #77](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-77)에 남은 `adc2b1c`의 결과는 <strong>`704 passed in 88.17s`</strong>다. 당시 수집 목록은 파일 40개·테스트 704개다. `adc2b1c`부터 `0238ad4`까지 커밋된 `src`·`scripts`에는 차이가 없다.

**2026-12-23 `337fd2e`에서는 파일 52개·테스트 1,055개가 모두 통과했다.** 여섯 묶음으로 나눠 실행했다. 아래 표의 수는 이때의 것이다. 계산 시간을 재는 시험은 서버가 바쁘면 실패할 수 있다. 별도 작업 공간의 Stage·R8 시험은 §7에 적었다. 웹 관제 갱신 이후의 검사 결과는 [2026-12-16 기록 #97](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-97)에 따로 남겼다.

웹 관제만 확인하려면 ROS 2 환경에서 `python3 -m pytest -q src/disaster_recovery/test/test_web_telemetry.py`를 실행한다. Node.js와 Puppeteer가 있는 개발 환경에서는 `node --test src/disaster_recovery/test/test_web_hud.cjs`로 [브라우저 검사](src/disaster_recovery/test/test_web_hud.cjs)를 실행한다. 이 검사는 브라우저 안에서 요청에 응답하므로 로봇에 명령을 보내지 않는다.

|테스트 스위트|실측 결과|주요 검증 범위|
|:-|:-:|:-|
|`test_ads1115_mq2.py`|**`8/8 PASS`**|ADS1115 I2C ADC 읽기·MQ-2 위험도 산출|
|`test_cbf_safety_shield.py`|**`116/116 PASS`**|2-Circle Soft CBF-QP·감쇠율 계층·`mq2_escape` 분리·초근접 클램프·`_wrap_angle` 유계 반환·NaN·inf 입력 안전 정지와 보수적 대체(`#48`)·가스 플래그 기본값·QP 가중치 검사(`#49`)·`dt`/스캔 각도/오버플로/생성자 경계·`dynamic_max_speed_mps`·MQ-2 가스 중심 탈출·로봇 위/구역 안 타깃 배제·먼 Ch2 구역 오버플로(`#50`)·분할 전 특성 검사·측방 이탈 CPA 행·로봇 위 동적 장애물·위반 없는 탐사 호출·속도 창 역전(`#52`)|
|`test_dynamic_tracker.py`|**`17/17 PASS`**|5 Hz/10 Hz CV+Harmonic IMM·4.5 s 장기 예측 FDE/ADE·`_is_static_wall_fragment` 공선성 필터·비유한 각도·자세와 범위 밖 자세 스캔을 놓친 스캔으로 처리(`#50`)|
|`test_dynamic_tracker_ch3_cache.py`|**`1/1 PASS`**|명시 시간 지평의 Ch3 외삽 캐시·같은 시각의 두 번째 `project_ch3`가 첫 호출이 외삽한 상태를 다시 쓰는지(`#52`)|
|`test_hybrid_recovery.py`|**`17/17 PASS`**|2D ICP·TD3·ONNX 추론 지연·Clearance-Gate·실차 프로파일 (`marker_size_m=0.10`)·각도 정규화 4종 O(1)·한 바퀴 비트 동일(`#49`·`#50`)|
|`test_lateral_stall_fixes.py`|**`57/57 PASS`**|2-Circle 횡방향 특이점 스윕·수렴·회복 광선 래치 해제·side-pin/진동 5 s 내 탈출·`enforce_post_deadzone_safety`(행별 재검사)·`[PLANNER_DIAG]` 로그·v 슬루 상자 정지 보장·틱 기억 만료·연속 안전 정지 초기화·제어기 NaN 자세/스캔 안전 정지(실제 트래커 포함)·Method A·`EMERGENCY_STOP`·teleop RL 워밍업 비유한 입력 가드·비유한 브레드크럼·링크 복구 시작점 차단·비유한 twist `0.0` 처리·범위 밖 자세 정지(`#47`·`#48`·`#50`)|
|`test_lidar_despike.py`|**`7/7 PASS`**|Phase 2-B Layer-0 LiDAR despike 필터를 손계산 스캔으로 고정·1·2광선 스파이크를 7광선 창의 75번째 백분위수로 치환, 장애물·초근접·결측·`2.2 m` 밖 값 보존, 입력 불변, 스캔 이음매를 넘는 원형 창(`#51`)|
|`test_local_grid_planner.py`|**`40/40 PASS`**|`RollingLocalGrid`·2D 분리형 거리 변환·2D A\*·위상 지름길·축방향 스윕 밴드·시맨틱 비용맵·분할 전 특성 검사·A\* 2단계 탐색·대체 경로·시간 예산, `step` 도착·진동·탈출·전방 접촉·좁은 통과 재계획·매몰 경유점, 비용맵 드문 분기·격자 메모리 배치와 무관한 `update_scan` 결과(`#52`)·ESCAPE 에스컬레이션당 pop 1회·좁은 통로 꾸준한 저속 통과는 SIDE_PIN 아님, 멈춘 뒤·왕복은 고착(`#53`)|
|`test_nonfinite_followups_58.py`|**`32/32 PASS`**|PR #1(`#50`) 5차 검수 비유한·오버플로 후속·`quaternion_to_yaw` 비유한→`nan` 및 `cb_odometry` `_pose_usable()` 연동, `cb_remote_teleop` 비유한 Twist `(0,0)` 발행·`last_cmd` 보호, `cb_gas` 범위 밖 자세 차단, proposed 가드 `_fail_safe_stop` 기억 일치, 대형 `angle_increment`(`1e37`/`1e308`) 오버플로 3모듈(트래커·CBF·`cb_scan`) 방어, `dynamic_tracker` 비유한 시각 방어, CBF Ch1·동적 곱셈 오버플로 검사(`#58`)|
|`test_phase4_batch_regression_fixes.py`|**`17/17 PASS`**|`Step A-2` 순수 관측 2분기 ICP(AST 검증)·`CrossingLaneScheduler`·Option 1 HOLD 상한·`cb_reset_episode`|
|`test_policy_inputs.py`|**`12/12 PASS`**|재생 시나리오가 닿지 않는 정책 입력 고정·빈 스캔 구간을 가까운 이웃으로 채우기, 사라진 근접 구간의 15틱 래치, 2·5채널 패치, 잘못된 모양의 Ch3 거부, TD3 상태 벡터의 무효·빈 스캔, 무효 광선, 빈 섹터(`#54`)|
|`test_real_field_fixes.py`|**`9/9 PASS`**|열린 공간 `soft_cost=5.0` 제거·열린 코너 A\* 기아 방지·`ROTATE_ALIGN` 히스테리시스·RL-A\* 조향 상쇄 가드·`cancel_aruco_docking`·지연 완료 무시·비유효 `camera_info` 기각·해상도 스케일링|
|`test_recovery_controller_api.py`|**`1/1 PASS`**|모듈 분리 뒤에도 공개 클래스·함수를 `disaster_recovery.recovery_controller`에서 import할 수 있고 `__all__`에 들어 있는지(`#51`)|
|`test_recovery_math.py`|**`1/1 PASS`**|스캔 방위각 일괄 정규화 `normalize_angles`가 `normalize_angle`과 원소별 비트 일치 확인·`±π` 경계·여러 바퀴·`±inf`·`nan`·`-0.0` 포함(`#51`)|
|`test_review_fixes_63.py`|**`35/35 PASS`**|외부 검토 수정(`#63`)·단축 금지 시 격자 밖(`+3.6 m`·`-3.4 m`·`margin=2` 경계) `_astar_pass_a` 안전 건너뛰기 및 단축 허용 불변(P1-1), `recovery_math.scan_angles_finite_f32` 경계값 25건 및 트래커 일치·`1e37`×360 차단(P2-1), `cb_scan` `angle_increment=0.0` 다광선(2·360광선) 실패 안전 정지 및 복구·단일 광선 유지·텔레옵 중 트래커 점유 셀 0(P2-5)|
|`test_s2_api.py`|**`3/3 PASS`**|수치 핫패스 3개 모듈(`cbf_safety_shield`·`dynamic_tracker`·`local_grid_planner`)의 공개 이름 import, 패키지 내 단방향 의존, 진입점 시그니처 53개 고정(`#52`)|
|`test_s3_api.py`|**`8/8 PASS`**|정책 추론 2개 모듈(`rl_context_policy`·`td3_policy`)의 공개 이름 import, 패키지 내 단방향 의존, 패치 기하가 트래커와 같음, 진입점 시그니처 30개, torch 클래스 `state_dict` 키, torch를 막은 자식 프로세스의 import·ONNX 추론, `_wrap_angle`·에고 격자가 `recovery_math`·`dynamic_tracker`의 객체와 같음(`#54`)|
|`test_scan_range_validity.py`|**`10/10 PASS`**|LaserScan 유효 범위(REP 117)·`scan_range_limits`는 유한하고 `0 <= range_min < range_max`인 범위만 인정, 제어기 `cb_scan`은 `range_max` 초과 유한값만 `+inf`로(LDS-01 결측 `0.0`·초근접·`+inf`·NaN 유지, 범위 없는 메시지는 무변경), 연기 시뮬레이션의 스파이크·결측이 범위 유무와 무관하게 같은 광선에 같은 값, 블랙박스 최솟값은 `[range_min, range_max]` 안 값만(경계 포함, 범위 없으면 기존 `0.05 m` 하한)(`#57`)|
|`test_semantic_controller.py`|**`4/4 PASS`**|1ch/3ch/4ch ONNX 자동 판별·시맨틱 캐시·스위치 전환|
|`test_semantic_mapper.py`|**`18/18 PASS`**|단안-LiDAR 투영·Eq.3 보정·회전값 270°(반시계 90°)·Alg.1/2 마커 승격·`CameraIntrinsics.scaled`·`vertical_margin_px` 비례 스케일링|
|`test_phase4_cvar_env.py`|**`19/19 PASS`**|4-Ch CVaR 절차적 환경|
|`test_dataset_tools.py` *(온보드 YOLO)*|**`25/25 PASS`**|TB3 압축 JPEG 수집·중복 제거·ORG 마스크→`low_obstacle` 상자·장면 단위 분할·`disaster_416` 병합 옵션|
|`test_onboard_yolo_tools.py` *(온보드 YOLO)*|**`23/23 PASS`**|NCNN 출력 2D/3D 정규화(`3549` 앵커)·Ultralytics와 같은 레터박스·클래스별 NMS·학습 하이퍼파라미터 고정·`.param` 입출력 블롭·연속 프레임 발행 수|
|`test_onboard_yolo_runtime.py` *(온보드 YOLO 3단계)*|**`5/5 PASS`**|모델 매니페스트 검사(`imgsz` 416·`fp32`·클래스·입출력 블롭·비정상 타입 방어)·스레드 환경변수 `setdefault`·`ncnn_runner` 재수출|
|`test_onboard_yolo_geometry.py` *(온보드 YOLO 3단계)*|**`21/21 PASS`**|지면 역투영 독립 해석해(`2.04 m`·피치·요·롤·좌우 부호)·왕복·지평선·거리 가드·하단 잘림·`scaled→rotate_camera` 일원화·왜곡 경로·후방 점 거부·카메라 옆 장착 회전(`cv2.rotate`·`unrotate_point`·왜곡 포함 `projectPoints` 일치)|
|`test_onboard_yolo_tracker.py` *(온보드 YOLO 3단계)*|**`11/11 PASS`**|중앙값→EMA 수치·실행별 marker_id·클래스별 게이트·잘린 점 시작 버퍼 격리 및 3-hit `low_confidence` 발행 정책 고정·TTL `5 s` 및 `live_count`·재시작 뒤 id 비재사용·Host와 같은 JSON|
|`test_onboard_yolo_supervisor.py` *(온보드 YOLO 3단계)*|**`9/9 PASS`**|첫 heartbeat 전 대기·`3.0 s` 단절 전환·`2.0 s` 안정 복귀(침묵 미포함)·끊겼다 붙는 링크·복귀 창 발행 억제(`should_publish`)·`force_active`·온도 `76/70 °C` 히스테리시스·온도 파일 오류|
|`test_onboard_yolo_node.py` *(온보드 YOLO 3단계, rclpy)*|**`19/19 PASS`**|YAML=노드 기본값(`camera_roll_deg` 포함)·BLAS env 선설정·미보정·모델 없음·잘못된 회전→`DISABLED`·워커 스레드 추론 블로킹 중 heartbeat 복귀·복귀 창 발행 억제·`IDLE` 구독 해제·허위 `stale_frame` 없음·10회 연속 예외 `DISABLED`(조기 드롭 미초기화)·`tf`/`decode`/빈 JPEG/`header.stamp` 드롭·열 감속·Ch1/Ch2+`corr_se2` `SemanticObjectCache` 계약·비대칭 회전값 270°(반시계 90°) 회전 및 발행|
|`test_onboard_yolo_fit.py` *(온보드 YOLO 3단계)*|**`8/8 PASS`**|바닥 테이프로 높이·피치·요·롤 4-DOF 복원(수평 초기값 지평선 위 표시 포함)·반 픽셀 잡음·왜곡+270° 회전 맞춤·CSV 열 검사·3 cm 초과/근거리 표시 없음/3점 미만 실패(exit 1)·원본 사진 표시 회전|
|`test_onboard_yolo_replay.py` *(온보드 YOLO 3단계)*|**`9/9 PASS`**|처리 주기 선택·수집 세션 구조 및 `stamp_sec=0` 시 `recv_time` 폴백·3번째 프레임 발행 배선·`odom_frame`·`camera_roll_deg` 반영·출력 4종·미보정 거부·비대칭 회전값 270°(반시계 90°) 회전 및 발행|
|`test_plot_scenario_routes_atlas.py` *(증빙 재작도)*|**`3/3 PASS`**|`_clean` 3단계 아틀라스 로더의 저장소 `benchmark_results` 경로 고정·15시나리오 시드 일치 검증 및 시드·잔해 불일치 즉시 거부(`#60`)|
|`test_replot_learning_curves.py` *(증빙 재작도)*|**`3/3 PASS`**|저장소 이력 JSON + 요약 JSON 기반 `replot_learning_curves.py` 재작도 SHA-256 일치(Phase 4 v3 `real_tb3`·v4.4 `sim`) 및 시드·지표 불일치 즉시 거부(`#60`)|
|`test_semantic_rl_env.py`|**`9/9 PASS`**|Phase 3 3-Ch 환경|
|`test_stream_gate.py`|**`15/15 PASS`**|Wi-Fi 송신 게이트(`stream_gate_core`·`stream_gate_node`)·`not should_publish(now)` 상보성 6시나리오(`0.05 s` 간격)·첫 Heartbeat 전 전달·`3.0 s` 단절 차단·Heartbeat 재수신 즉시 재개(`ACTIVE+OPEN` 분리)·`ACTIVE` 중 `0.5 s` 초과 재차단·카운터·`rclpy` raw bytes 바이트 단위 일치·출력 QoS(카메라 `BEST_EFFORT 1`·음성 `RELIABLE 10`)·YAML 정합(`#62`)|
|`test_cmd_vel_watchdog.py`|**`18/18 PASS`**|명령 감시 노드(`#108`)·1.2초 무명령 시 정지·실제 프로세스에서 발행 노드 SIGKILL 뒤 정지 명령 확인|
|`test_start_all_script.py`|**`12/12 PASS`**|`start_all.sh`(`#108`)·단말이 끊겨도 노드 생존·`Ctrl+C`로 전체 종료·카메라 시각 설정(`#120`)·스캔이 없을 때 USB 전원 껐다 켜기(`#121`)·멈춘 카메라 강제 종료(`#123`)|
|`test_blackbox_recorder.py`|**`4/4 PASS`**|카메라 JPEG를 바꾸지 않고 저장·정상 종료 없이도 읽힘·중지와 재시작·저장 공간 부족·PC에서 MP4 변환(`#122`)|
|`test_aruco_docking_pose.py`|**`28/28 PASS`**|표지 그림에서 바퀴 명령까지의 도킹 각도(`#115`)|
|`test_contact_evaluation.py`|**`18/18 PASS`**|물리 엔진의 접촉 기록을 읽고 판정하는 계측 코드|
|`test_dataset_tools.py`|**`25/25 PASS`**|학습 영상 수집 보조 함수·마스크를 YOLO 상자로 변환|
|`test_deterministic_astar_budget.py`|**`19/19 PASS`**|칸 수로 제한한 A\*가 시계와 상관없이 같은 경로를 내는지|
|`test_fast_paths_identical.py`|**`95/95 PASS`**|C와 빠른 계산이 원래 Python 계산과 비트까지 같은지(`#116`·`#117`)|
|`test_onboard_yolo_fit.py`|**`8/8 PASS`**|바닥 표시로 카메라 높이와 기울기 맞추기(`#56`)|
|`test_onboard_yolo_geometry.py`|**`21/21 PASS`**|검출 상자 아래 중심을 바닥 좌표로 투영(`#56`)|
|`test_onboard_yolo_node.py`|**`19/19 PASS`**|가짜 검출기를 쓴 온보드 노드 전체 동작(`#56`)|
|`test_onboard_yolo_replay.py`|**`9/9 PASS`**|저장한 촬영 기록을 온보드 처리 과정으로 재생(`#56`)|
|`test_onboard_yolo_runtime.py`|**`5/5 PASS`**|NCNN 실행 코드와 모델 정보 검사(`#56`)|
|`test_onboard_yolo_supervisor.py`|**`9/9 PASS`**|연결 신호에 따른 전환과 온도에 따른 속도 조절(`#56`)|
|`test_onboard_yolo_tools.py`|**`23/23 PASS`**|NCNN 출력 해석과 YOLO 보조 스크립트|
|`test_onboard_yolo_tracker.py`|**`11/11 PASS`**|검출 추적·수명·3회 관측 후 발행·표시 번호(`#56`)|
|`test_plot_scenario_routes_atlas.py`|**`3/3 PASS`**|시나리오별 경로 그림의 자료 읽기와 시드 검사|
|`test_pre_disconnect_localization.py`|**`26/26 PASS`**|단절 전과 복귀 중의 PL-ICP 위치 보정(`#102`·`#109`·`#112`)|
|`test_replot_learning_curves.py`|**`3/3 PASS`**|학습 곡선 그림의 재현|
|`test_robust_cbf_output.py`|**`46/46 PASS`**|가변 Robust CBF의 제어기 연결과 명령 시점(`#111`·`#113`)|
|`test_shutdown_and_lock_safety.py`|**`22/22 PASS`**|종료 신호 때의 정지 명령과 명령 잠금(`#103`·`#104`)|
|`test_stepb_hot_path.py`|**`13/13 PASS`**|Step B 빠른 계산이 원래 계산과 비트까지 같은지(`#106`)|
|`test_variable_robust_cbf.py`|**`32/32 PASS`**|정지할 때까지의 이동량 한계와 명령 승인(`#110`·`#113`)|
|`test_codex_fixes_64.py`|**`7/7 PASS`**|GitHub Codex 리뷰 수정(`#64`)·Roboflow SHA-256 일치만 병합+동일 그룹 누수 방지·`--tb3-rotate-deg 270` 이미지·박스 회전 및 가로/세로 양방향 가드·`pseudo_label_persons` 폴리곤→외접 박스 변환·`low_obstacle` 기본 인식·`dynamic_tracker` NaN 스탬프 상태 동결(이중 예측 제거)·`onboard_yolo_tracker` `10,000`트랙 초과 ID 비재사용|
|`test_verify_s2_refactor.py`|**`16/16 PASS`**|S2 측정값 중앙값과 회귀 판정|
|`test_pre_demo_fixes.py`|**`46/46 PASS`**|크루즈·경유지 기록·시야 검사·막다른 통로 복귀|
|`test_recovery_safety_watchdogs.py`|**`17/17 PASS`**|복귀 중 스캔이 한 번도 없거나 끊길 때의 정지, 원격 명령 단절|
|`test_survivor_alert_gate.py`|**`7/7 PASS`**|조난자 재알림 간격|
|`test_web_telemetry.py`|**`37/37 PASS`**|HUD 정적 파일·HTTP 응답·텔레메트리|


---

## 6. 하드웨어 구성 및 ROS 2 인터페이스

### 6.1 하드웨어 사양

<p align="center">
  <img src="docs/images/turtlebot3_3dprinted_shell.jpg" alt="TurtleBot3 Burger 3D-Printed Custom Shell" width="56%">
  <br>
  <em>3D 프린팅 보호 외피(Outer Shell)와 센서 마운트의 구상도다. 실제 시험 차체의 외형이나 접촉 판정 형상을 보여 주는 사진으로 사용하지 않는다.</em>
</p>

|구분|사양과 확인 범위|
|:-|:-|
|로봇|TurtleBot3 Burger, OpenCR 1.0, Raspberry Pi 4 4GB. [ONNX 실측 기록][r18]의 보드는 Model B Rev 1.4다.|
|LiDAR|LDS-01(USB2LDS). 5 Hz 스캔을 기준으로 설계했다.|
|카메라|Raspberry Pi Camera Module V2(Sony IMX219, CSI). `camera_ros`의 `sensor_mode:=1640:1232`는 전체 화각(Full-FOV) 2×2 비닝 설정이다. 출력 640×480, 로컬 목표 15 FPS, `jpeg_quality:=70`이다. 옆으로 90° 장착해 회전값 270°로 보정한다.|
|가스 센서 설계|MQ-2(5 V), 10 kΩ·20 kΩ 분압, ADS1115 16비트 I2C ADC, RPi 4. **실물 결선·농도 보정 미확인. §6.2의 입력 전압 한계를 참조하라.**|
|마이크|Generic AB13X USB Audio, card 1, device 0(`plughw:1,0`), S16_LE, mono, 48 kHz. 장치 번호는 이전 구성이다.|
|관제·로컬 시뮬레이션용 Host PC|Intel Core i7-8700(6C/12T), DDR4 16GB 2666MHz, NVIDIA GTX 1050 Ti 4GB, Windows 11과 WSL2 Ubuntu 22.04, PyTorch 2.5.1과 CUDA 12.1.|
|대규모 RL 학습 서버|Intel Core i9-10900X(10C/20T), DDR4 256GB 2666MHz(Non-ECC), NVIDIA Tesla V100-PCIE-32GB, Ubuntu 20.04.6 LTS 호스트와 Ubuntu 22.04 Docker(ROS 2 Humble).|

**사양과 개별 실행 환경.** 두 컴퓨터의 사양은 당시 연구 기록을 따른다. 초기 붕괴 건물 시험은 WSL2에 6코어·8 GB를 할당한 기록이다. [고정 장면 지연 비교][r20]에서 i9 프로세스에 지정한 CPU 번호는 10–15였다. 당시 메모리 클록, ECC 구성과 초기 PC의 패키지 버전은 각 실행의 기록만으로 다시 확인하기 어려웠다.

**같은 카메라에서 서로 다른 수치가 나오는 이유**

- `camera_info_url`로 지정하는 [`imx219_640x480_fullfov.yaml`][r50]은 `fx=fy=530.0 px`, `cx=320.0`, `cy=240.0`, 왜곡 계수 5개가 0인 **이론적 핀홀 모델**이다. 온보드 YOLO의 내부 파라미터도 이 값을 사용한다. 바닥 교점으로 얻은 4개 값은 카메라를 어떤 높이와 각도로 달았는지 나타낸다. 렌즈 왜곡을 측정한 값과는 용도가 다르다.
- 호스트 [시맨틱 지도 설정][r51]은 `fx=530.1254`, `fy=529.8971`, `cx=318.4521`, `cy=239.1124`로 시작한다. 유효한 `/camera/camera_info`를 받으면 그 행렬을 사용한다. 원본 영상 크기가 다르면 수신 전에는 수평 화각 1.085595 rad로 추정하고 수신 후에는 해상도에 비례해 바꾼다.

<a id="gas-circuit"></a>

### 6.2 MQ-2 + ADS1115 회로 및 Dual NIC 네트워크

OpenCR은 모터·`/odom`용 TurtleBot3 순정 펌웨어를 유지하고 가스 센서 입력을 RPi 4의 I2C로 분리하는 설계다. [회로와 보정 기록](docs/CIRCUIT_AND_CALIBRATION.md), [ADS1115 드라이버](src/disaster_recovery/disaster_recovery/ads1115_mq2.py), [가스 노드](src/disaster_recovery/disaster_recovery/gas_sensor_node.py)에 각각 결선안과 소프트웨어 계산이 남아 있다.

> [!WARNING]
> **기존 분압안은 5 V 입력에서 권장 동작 범위를 벗어난다.** [TI ADS1115 데이터시트 SBAS444E §5.1·§5.3](https://www.ti.com/lit/ds/symlink/ads1115.pdf)의 권장 아날로그 입력은 GND부터 VDD까지다. VDD가 3.3 V일 때 3.6 V는 절대최대정격이다. 이득 설정(PGA)의 ±4.096 V는 디지털 숫자를 전압으로 바꾸는 척도다. 이 값을 설정해도 입력 핀의 권장 상한은 3.3 V다.
>
> 기존 문서의 10 kΩ·20 kΩ이면 $V_{\rm AIN0}=V_{\rm out}\,20/(10+20)$이다. 이상적으로 4.95 V에서 이미 3.30 V이고 5.00 V에서 약 3.33 V다. [RPi GPIO는 3.3 V 논리](https://www.raspberrypi.com/documentation/computers/raspberry-pi.html)를 쓴다. 5 V 풀업을 피하고 공급 전압·저항 오차와 모듈의 실제 출력 범위를 포함해 입력 한계를 다시 검토해야 한다. **아래는 설계 이력이다. 이 상태로 결선하거나 인명 안전 판단에 사용하지 마라.**

```text
기존 설계에 기록한 전원과 신호
  RPi Pin 1 (3.3 V)   ADS1115 VDD
  RPi Pin 3 (SDA)     ADS1115 SDA
  RPi Pin 5 (SCL)     ADS1115 SCL
  RPi Pin 6 (GND)     ADS1115 GND, ADDR(0x48), MQ-2 GND, 분압기 기준점
  RPi Pin 2 (5 V)     MQ-2 VCC
  MQ-2 AOUT           R1 10 kΩ, AIN0, R2 20 kΩ, GND 순의 기존 분압안
  I2C 버스 1          i2cdetect -y 1 에서 기대한 주소 48
```

**가스 값을 만드는 과정**

1. ADS1115의 기본 연속 변환 설정은 128 SPS(초당 변환 수), PGA ±4.096 V, 1카운트당 125 µV다. ROS 노드는 기본 20 Hz로 읽는다. 지수 이동 평균(EMA, 계수 0.15)을 적용하고 분압 전 출력 전압을 $V_{\rm out}=1.5V_{\rm AIN0}$으로 복원한다. `/gas/voltage`는 이 값이다.
2. 계산할 때 $V_{\rm out}$이 0.001 V보다 작으면 이 하한에, 전원 전압보다 크면 전원 전압으로 맞춘다. 그다음 $R_s=(V_{\rm CC}-V_{\rm out})R_L/V_{\rm out}$으로 센서 저항을 구한다. 기본 $V_{\rm CC}=5.0$ V, $R_L=10$ kΩ이다. 60 s 예열 뒤 100개 표본의 평균을 $R_{s,\rm air}$로 쓴다. `rs_air_kohm`이 양수면 예열 뒤 그 값을 사용한다.
3. `/gas/level`은 $g=\operatorname{clip}(1-R_s/R_{s,\rm air},0,1)$이다. 기준 저항이 0 이하면 함수는 0을 반환한다. 기본 문턱 0.40은 저항이 기준보다 40% 감소한 값이다. `/gas/rs_ro`는 코드가 가정한 $R_o=R_{s,\rm air}/9.83$에 대한 비율이다. 두 값 모두 ppm으로 환산한 농도가 아니다.
4. ADC 열기나 읽기에 실패하면 `/gas/sensor_ok=false`를 보내고 그 주기 처리를 끝낸다. 읽기 실패가 10회 연속되면 연결을 다시 시도한다. 제어기는 `/gas/level`이 한 번이라도 와야 그 뒤 2.0 s 넘게 끊기는지 살핀다. 기본 설정 `gas_stale_triggers_recovery=false`에서는 오래 끊겼다는 이유만으로 복귀하지 않는다. 센서가 응답하지 않는 상태를 깨끗한 공기라고 해석할 수 없다.

**두 네트워크 인터페이스(Dual NIC).** [WSL 네트워크 구성 기록](docs/WSL_NETWORK_SETUP.md)은 학교 망 인증(고정 IP/MAC)과 로봇 통신을 분리했다.

```text
학교 벽면 LAN ── 유선 NIC ───────┐
                                 Host PC (Windows 11 + WSL2 mirrored)
사설 공유기 192.168.0.x ─ USB Wi-Fi ┘
           └── Wi-Fi ── RPi 4 (TurtleBot3)
ROS_DOMAIN_ID=0, ROS_LOCALHOST_ONLY=0
```

로컬 실험 구성은 사설 Wi-Fi 직결과 Fast DDS 멀티캐스트를 사용했다. Hyper-V UDP 통신 허용 여부가 노드 탐색에 영향을 준다. 원격 구성은 Tailscale과 CycloneDDS 유니캐스트를 쓴다. 과거 안내에는 Wi-Fi 1–3 ms, Tailscale 수십–150 ms라고 적혀 있다. 기존 README에는 원격 링크가 50–150 ms로 표시됐다. 이 수치의 표본과 분포는 확인되지 않았다. 한 패킷의 지연 수치만으로 마지막 Heartbeat 이후 3.0 s 초과 여부를 예측할 수 없다.

### 6.3 ROS 2 토픽 · 서비스 및 주요 파라미터

<details>
<summary><strong>주요 ROS 2 토픽 32개와 서비스 1개 및 선택 입력 2개 펼쳐보기</strong></summary>

토픽은 노드끼리 데이터를 주고받는 경로다. 표에서는 메시지 타입을 `패키지/메시지`로 줄여 썼다. 요청에 응답을 돌려주는 서비스에는 `srv`를 표시했다. 게이트·온보드 YOLO의 이름은 설정으로 바꿀 수 있다. 아래는 주 저장소의 기본값과 §5의 리매핑을 적용한 경우다.

|토픽 또는 서비스|타입|발행→구독 또는 요청→처리|
|:-|:-|:-|
|`/heartbeat`|`std_msgs/Header`|host_ai_pipeline(기본 10 Hz) 또는 시뮬레이션 발행자→recovery_controller, stream_gate_node, onboard_yolo_ncnn_node, web_telemetry_node|
|`/host/enable_heartbeat`|`std_msgs/Bool`|web_telemetry_node(`H` 키·연결 스위치)→host_ai_pipeline|
|`/cmd_vel_remote`|`geometry_msgs/Twist`|teleop, web_telemetry_node (D-Pad)→recovery_controller|
|`/cmd_vel`|`geometry_msgs/Twist`|recovery_controller, aruco_docking, cmd_vel_watchdog→turtlebot3_node, web_telemetry_node. `cmd_vel_watchdog`은 이동 명령 뒤 1.2초 동안 새 명령이 없을 때 정지 명령만 보낸다.|
|`/odom`|`nav_msgs/Odometry`|turtlebot3_node→recovery_controller, semantic_map_node, blackbox, web_telemetry_node|
|`/scan`|`sensor_msgs/LaserScan`|LDS-01→recovery_controller, blackbox, semantic_map_node, web_telemetry_node|
|`/map`|`nav_msgs/OccupancyGrid`|Cartographer/slam_toolbox→RViz2, semantic_map_node, web_telemetry_node(두 노드의 기본 내구성은 `VOLATILE`)|
|`/robot_description`|`std_msgs/String`|robot_state_publisher→RViz2, web_telemetry_node (TB3 URDF 탑다운 모델, `Transient Local`)|
|`/gas/level`|`std_msgs/Float32`|gas_sensor_node→recovery_controller, semantic_map_node, blackbox, web_telemetry_node (예열·기준 측정 후 발행)|
|`/gas/voltage`|`std_msgs/Float32`|gas_sensor_node→web_telemetry_node. 분압 전으로 환산한 전압을 예열 중에도 발행한다.|
|`/gas/rs_ro`|`std_msgs/Float32`|gas_sensor_node→web_telemetry_node. 기준 측정 뒤 Rs/Ro 비율을 발행한다. §6.2의 환산 가정을 참조하라.|
|`/gas/sensor_ok`|`std_msgs/Bool`|gas_sensor_node→web_telemetry_node. I2C 읽기 실패 시 `false`|
|`/camera/image_raw`|`sensor_msgs/Image`|camera_ros/v4l2_camera→aruco_docking(게이트 미경유). 시뮬레이션의 비압축 입력에서는 host_ai_pipeline도 구독한다.|
|`/robot_local/camera/image_raw/compressed`|`sensor_msgs/CompressedImage`|camera_ros(`-r` 리매핑)→stream_gate_node, onboard_yolo_ncnn_node, blackbox_recorder. 로컬 JPEG 품질 70, 원격 설정 40이다.|
|`/camera/image_raw/compressed`|`sensor_msgs/CompressedImage`|stream_gate_node→host_ai_pipeline (BEST_EFFORT, KEEP_LAST 1, raw bytes 중계·단절 시 차단)|
|`/camera/camera_info`|`sensor_msgs/CameraInfo`|camera_ros (`imx219_640x480_fullfov.yaml`)→aruco_docking, semantic_map_node|
|`/detection/image`|`sensor_msgs/Image`|host_ai_pipeline→RViz2, web_telemetry_node (`/video/yolo` MJPEG)|
|`/robot_local/audio/raw`|`std_msgs/UInt8MultiArray`|audio_capture_node→stream_gate_node (로봇 내부용, 48 kHz S16_LE mono, 0.5 s/msg)|
|`/audio/raw`|`std_msgs/UInt8MultiArray`|stream_gate_node→host_ai_pipeline (RELIABLE, KEEP_LAST 10, raw bytes 중계·단절 시 차단)|
|`/stream_gate/status`|`std_msgs/String`|stream_gate_node→web_telemetry_node. 1 Hz JSON에 상태와 스트림별 전달·폐기 메시지 수, 바이트 수가 담긴다.|
|`/onboard_yolo/status`|`std_msgs/String`|onboard_yolo_ncnn_node→web_telemetry_node. 1 Hz JSON에 상태·추론 지연·트랙·드롭·온도가 담긴다.|
|`/aruco/debug_image`|`sensor_msgs/Image`|aruco_docking→(모니터링)|
|`/aruco/dock_trigger`|`std_msgs/Bool`|recovery_controller→aruco_docking, web_telemetry_node (`True`이면 도킹 개시/`False`이면 즉시 취소·정지)|
|`/aruco/dock_complete`|`std_msgs/Bool`|aruco_docking→recovery_controller, web_telemetry_node. 제어기는 도킹 상태 외 지연 메시지를 무시한다. 탐색 시간 초과에도 완료 신호가 올 수 있다.|
|`/blackbox/trigger`|`std_msgs/Bool`|recovery_controller→blackbox_recorder, web_telemetry_node|
|`/recovery/status`|`std_msgs/String`|recovery_controller→web_telemetry_node. `STATE`, `FAULTS`, `STACK`, `POSE`, 선택적 `CBF`, `DYN`, `CROSS`|
|`/disaster/victim_alert`|`std_msgs/String`|host_ai_pipeline→web_telemetry_node (관제)|
|`/disaster/audio_alert`|`std_msgs/String`|host_ai_pipeline→semantic_map_node, web_telemetry_node (관제)|
|`/detection/objects`|`std_msgs/String`|host_ai_pipeline→semantic_map_node, web_telemetry_node (YOLO 감지 객체 JSON + stamp)|
|`/semantic_map/markers`|`visualization_msgs/MarkerArray`|semantic_map_node→RViz2. 조난자·장애물·가스·음성 표식의 형상과 텍스트를 표시한다.|
|`/semantic_map/cached_objects`|`std_msgs/String`|semantic_map_node 또는 단절 중의 onboard_yolo_ncnn_node→recovery_controller, web_telemetry_node. `odom` 기준 물체 목록을 전달한다.|
|`/semantic_map/save_map`|`std_srvs/srv/Trigger`|관제·사용자→semantic_map_node. 원본 지도 PNG·YAML, 물체 JSON, 오버레이 PNG 4종 저장을 요청한다.|
|`/recovery/reset_episode`|`std_msgs/Bool`|시험기→recovery_controller. `true`를 받으면 경유지·보정·센서 기록·계획기·RL·추적기·CBF·시맨틱 캐시를 초기화한다.|

**선택 입력**

|토픽|타입|사용 조건|
|-|-|-|
|`/audio/transcription_raw`|`std_msgs/String`|이전 음성 인식기의 텍스트를 받아들이는 host_ai_pipeline의 보조 입력이다.|
|`/camera/depth/image_raw`|`sensor_msgs/Image`|semantic_map_node가 `depth_source=rgbd_depth`일 때만 구독한다. 기본 `lidar_fusion`은 깊이 카메라를 요구하지 않는다.|

- `/recovery/reset_episode`는 제어기 내부를 다시 준비한다. Gazebo의 시간과 대기 중인 DDS 메시지, 다른 노드의 기록은 따로 관리된다.
- [블랙박스](src/disaster_recovery/disaster_recovery/blackbox_recorder.py)는 카메라 프레임이 올 때 영상과 최신 위치·속도·가스·최소 스캔을 기록한다. 두 launch는 `$HOME/blackbox_logs`를 전달한다. 노드만 실행하면 기본 `/home/ubuntu/blackbox_logs`다. `session_YYYYMMDD_HHMMSS/incident_video.mjpeg`와 `incident_telemetry.csv`를 만들고 폴더 생성이 실패하면 `/tmp`를 사용한다. 카메라가 만든 JPEG(640×480)를 다시 압축하지 않고 그대로 이어 붙인다(`#122`). 전원이 갑자기 꺼져도 그때까지 저장된 영상을 읽을 수 있다. CSV는 영상 한 장에 한 줄이고, 그 장을 처리한 시각과 그때의 최신 센서 값이 들어간다. 저장 공간이 500 MB보다 적게 남으면 영상만 멈추고 CSV는 계속 쓴다. PC에서 `python3 scripts/host/blackbox_to_mp4.py <session 폴더>`를 실행하면 화면에 시각이 찍히고 실제 속도로 재생되는 `incident_video.mp4`가 생긴다.
- 시맨틱 지도와 온보드 YOLO는 TF2로 좌표를 변환한다. 주 저장소의 온보드 YOLO는 `odom`과 `base_footprint`의 최신 변환을 조회한다. [R8 영상 시각 검토][r7]와 구분하라.

</details>

<details>
<summary><strong><code>recovery_params.yaml</code> · <code>recovery_params_real.yaml</code> 주요 파라미터 표 펼쳐보기</strong></summary>

같은 이름의 설정도 실행 방법에 따라 값이 달라진다. 아래 표는 YAML 파일에 직접 적힌 값과 코드가 처음 정한 값을 따로 보여 준다.

- Sim은 [`config/recovery_params.yaml`][r25], 실차는 [`config/recovery_params_real.yaml`][r26]이다. 코드 열은 [`recovery_controller.py`][r11], [`aruco_docking.py`][r30] 등에서 `--params-file`이나 추가 인자 없이 선언한 값이다.
- `—`는 해당 YAML에 키가 없어 코드 값을 쓰는 경우다. `""`는 빈 문자열이다. 한 행에 이름이 여러 개면 각 열의 값을 적힌 순서대로 읽는다. 실차 launch의 `enable_phase4:=true`는 정책·추적기·CBF 설정 세 개를 다시 덮어쓴다. 녹화·시험기에서 별도로 전달하는 값은 §5에 적었다.

**전략·장애 감시·경유지** (`recovery_controller`)

|파라미터|Sim YAML|실차 YAML|코드|의미와 적용 범위|
|-|-|-|-|-|
|`recovery_strategy`|—|`proposed_rl`|`baseline`|단순 역추적, A\* 경로 계획(`proposed`), 강화학습 혼합(`proposed_rl`)을 구분한다.|
|`heartbeat_timeout_sec`|`3.0`|`3.0`|`3.0`|마지막 신호 뒤 이 시간(s)을 넘으면 단절로 본다.|
|`gas_threshold`|`0.40`|`0.40`|`0.40`|위험도 `1 − Rs/Rs_air`를 0–1로 제한한 값과 비교한다. 현장 보정이 필요하다.|
|`gas_stale_timeout_sec`/`gas_stale_triggers_recovery`|`2.0`/`false`|`2.0`/`false`|`2.0`/`false`|가스 수신 중단 시간(s)과 그때 복귀할지 결정하는 설정이다.|
|`log_dist_threshold_m`/`log_angle_threshold_deg`|`0.30`/`25.0`|`0.30`/`25.0`|`0.30`/`25.0`|경유지 기록 간격(m, °)이다. 회전으로 기록할 때도 기본 0.12 m 이상 이동해야 한다.|
|`waypoint_reach_radius_m`/`heading_tolerance_rad`|`0.10`/`0.12`|`0.12`/`0.12`|`0.08`/`0.08`|경유지 도달 반경(m)과 정렬 허용 각도(rad)다. 시험의 최종 오차 문턱과 다르다.|
|`linear_speed_max`/`angular_speed_max`|`0.20`/`0.65`|`0.15`/`0.55`|`0.12`/`0.45`|복귀 선속도(m/s)와 각속도(rad/s)의 설정 상한이다.|
|`kp_linear`/`kp_angular`|`0.60`/`1.40`|`0.55`/`1.30`|`0.50`/`1.20`|직진과 회전의 비례 제어 이득이다.|
|`lidar_min_range_m`/`lidar_max_danger_range_m`|`0.12`/`0.25`|`0.12`/`0.28`|`0.12`/`0.25`|전방 장애물 판단 거리의 양 끝(m)이다. 양수인 근거리 값은 하한으로 올린다.|
|`lidar_fov_half_deg`|`20.0`|`22.0`|`20.0`|전방 감시 반각(°)이다.|
|`enable_lidar_despike`/`smoke_lidar_noise_prob`|`true`/—|`false`/`0.0`|`false`/`0.0`|돌출 잡음 제거 여부와 모의 연막 잡음 확률이다. 연막 시험기는 확률을 따로 전달한다.|
|`clear_stack_on_link_restore`/`reset_corr_on_episode`|`false`/—|`false`/—|`false`/`false`|연결 복구 때 경유지와 좌표 보정을 지우는 조건에 쓰인다. 아래 예외를 참조하라.|

**경로 계획·위치 보정·기존 정책** (`recovery_controller`)

|파라미터|Sim YAML|실차 YAML|코드|의미와 적용 범위|
|-|-|-|-|-|
|`local_grid_size_m`/`local_grid_res_m`/`local_grid_inflation_m`|—/—/—|`6.0`/`0.04`/`0.095`|`6.0`/`0.04`/`0.085`|`RollingLocalGrid`의 한 변, 셀 크기와 팽창 반경(m)이다. 기본 격자는 6.0 m × 6.0 m다.|
|`shortcut_rejoin_dist_m`/`unstuck_window_sec`/`unstuck_min_disp_m`|—/—/—|`1.6`/`4.5`/`0.06`|`3.2`/`2.8`/`0.06`|원래 경로로 다시 합류할 지점을 찾는 반경(m), 정체를 지켜보는 시간(s)과 최소 이동량(m)이다. 실차는 코너에서 A\* 경로를 찾기 어렵던 문제 때문에 반경을 줄였다.|
|`min_effective_linear_vel`/`min_effective_angular_vel`|—/—|`0.025`/`0.08`|`0.0`/`0.00`|OpenCR·Dynamixel 정지마찰을 보상할 최소 선속도·각속도다. CBF를 쓸 때 `enforce_post_deadzone_safety`로 다시 검사한다.|
|`enable_scan_matching`|`true`|`true`|`true`|2D ICP 위치 보정(Phase 4 Step A-2의 관측 기반 2분기 포함)을 허용한다.|
|`scan_match_weight`/`scan_match_max_dist_m`|`0.40`/`0.45`|`0.40`/`0.45`|`0.40`/`0.40`|상보 필터의 가중치와 기준 경유점까지의 거리 한도(m)다. 시작점 스캔을 쓸 때는 거리 한도를 최소 0.80 m로 넓힌다.|
|`enable_pre_disconnect_scan_matching`/`pre_disconnect_scan_offset_x_m`|—|—|`false`/`-0.032`|통신이 끊기기 전에 스캔으로 위치를 보정한다. 뒤의 값은 LiDAR의 앞뒤 장착 위치(m)다(#102·#109).|
|`enable_return_keyframe_scan_matching`/`apply_lidar_offset_to_return_pipeline`|—|—|`false`/`false`|복귀 중에도 스캔으로 위치를 보정한다. 위의 설정과 함께 셋을 모두 켜서 쓴다(#112·#114).|
|`enable_hybrid_tracking`/`lookahead_dist_m`|`true`/`0.45`|`true`/`0.45`|`true`/`0.45`|기존 Regulated Pure Pursuit 연속 추종 여부와 전방 주시 거리(m)다.|
|`enable_td3_avoidance`/`td3_clearance_dist_m`/`td3_max_avoid_steps`|`true`/`0.42`/`250`|`true`/`0.42`/`250`|`true`/`0.38`/`150`|기존 Residual TD3 우회, 감지 반경(m), 회피 예산이다. 250회는 10 Hz에서 명목상 25 s다. 코드는 횟수가 예산을 넘는지 비교한다.|
|`td3_model_path`|`""`|`""`|`""`|기존 TD3 회피 정책 파일이다.|
|`enable_phase2b_envelope`|—|`true`|`true`|`proposed_rl`에서 Phase 2-B의 보호 규칙 적용 여부에 관여한다.|
|`context_rl_onnx_path`|`""`|`real_tb3_policy_student.onnx`|`""`|기본 1채널 정책 경로다. Sim은 비어 있으면 `sim_policy_student.onnx`를 찾는다.|
|`use_semantic_rl_policy`/`semantic_rl_onnx_path`|`false`/`""`|`false`/`""`|`false`/`""`|다채널 정책 선택 여부와 3-Ch 경로다.|
|`phase4_rl_onnx_path`|`sim_policy_student_phase4.onnx`|`real_tb3_policy_student_phase4.onnx`|`""`|4-Ch CPPO 모델이다. Sim은 574.2 KiB, Real TB3는 403.8 KB로 표기했다.|
|`enable_semantic_astar_cost`|`false`|`false`|`false`|시맨틱 A\* 비용을 켠다. Phase 4 시맨틱 시험기에서 별도 인자로 켰다.|
|`astar_deterministic_budget`/`astar_max_expansions_per_tick`|—|`true`/`2000`|`false`/`0`|A\* 탐색을 시간 대신 칸 수로 제한한다. 켜면 한 주기에 찾는 칸 수의 상한을 쓰고, `0`은 이 상한이 없다는 뜻이다. 끄면 시간으로 제한한다(#119).|
|`astar_max_expansions_total`|—|—|`24000`|칸 수로 제한할 때 한 번의 계획에서 찾는 칸 수의 상한이다.|
|`enable_dynamic_headon_hold`|`false`|`false`|`false`|정면 급접근 대기를 선택한다. §4.3의 구형 보호 분기는 이 값과 별도로 작동한다.|
|`enable_teleop_rl_warmup`/`enable_lidar_slip_residual`|`false`/`false`|`false`/`false`|`false`/`false`|원격 조종 중 RL 이력 갱신과 스캔 기반 속도 사용 여부다.|

**동적 장애물 추적·속도 제약** (`recovery_controller`)

|파라미터|Sim YAML|실차 YAML|코드|의미와 적용 범위|
|-|-|-|-|-|
|`enable_dynamic_tracker`/`enable_cbf_safety_shield`|`false`/`false`|`false`/`false`|`false`/`false`|5 Hz/10 Hz CV+Harmonic IMM과 2-Circle Soft CBF-QP다. `--proposed-strategy phase4` 또는 `phase4_real`이면 둘 다 켠다.|
|`enable_variable_robust_cbf`/`variable_robust_cbf_directional`|—|—|`false`/`false`|정지할 때까지의 이동량으로 명령을 승인하는 CBF와, 장애물마다 방향을 따지는 방식이다. 켜면 복귀 성공이 줄어든다(#111·#113).|
|`enable_spatiotemporal_dynamic_control`|—|—|`true`|시공간 동적 제어 경로를 허용한다. 기본값이 참이어도 추적기 자체가 켜지는 것은 아니다.|
|`cbf_inner_loop_hz`|`10.0`|`10.0`|`10.0`|CBF 기본 시간 간격과 **제어기 전체 타이머**를 정한다. 주기는 `1 / max(1, Hz)` s다.|
|`cbf_front_offset_m`/`cbf_rear_offset_m`/`cbf_circle_radius_m`|`0.020`/`0.060`/`0.098`|`0.020`/`0.060`/`0.098`|`0.020`/`0.060`/`0.098`|차체를 나타내는 앞·뒤 원의 중심 거리와 반경(m)이다. 뒤쪽 위치에는 음의 부호를 붙인다.|
|`cbf_v_min`|`-0.06`|`-0.08`|`-0.10`|기본 후진 하한(m/s)이다. 별도의 후진 제한 조건이 있다.|
|`cbf_gamma_dynamic_s`/`cbf_gamma_static_s`/`cbf_gamma_gas_s`|`3.0`/`6.0`/`8.0`|`3.0`/`6.0`/`8.0`|`3.0`/`6.0`/`8.0`|동적 물체·정적 물체·가스 구역의 CBF 감쇠율($`\text{s}^{-1}`$)이다.|
|`cbf_w_v`/`cbf_w_w`/`cbf_slip_margin_mps`|`1.0`/`0.05`/`0.015`|`1.0`/`0.12`/`0.020`|`1.0`/`0.05`/`0.015`|선속도와 각속도의 QP 추종 가중치, 휠 슬립 여유(m/s)다.|
|`cbf_lidar_voxel_m`/`cbf_lidar_max_points`/`cbf_enable_mq2_lifo_escape`|`0.10`/`16`/`true`|`0.10`/`16`/`true`|`0.10`/`16`/`true`|LiDAR 대표점을 고르는 복셀 크기(m)와 최대 점 수, 가스 구역 내부 LIFO 탈출 허용 여부다.|
|`dynamic_graze_buffer_m`|`0.06`|`0.06`|`0.06`|동적 제약의 여유 거리 하한에 더하는 항(m)이다.|
|`alpha_max_step_base`/`alpha_max_step_sem_gain`/`alpha_valve_deadband`|`0.15`/`0.10`/`0.02`|`0.15`/`0.10`/`0.02`|`0.15`/`0.10`/`0.02`|주기당 RL 비중의 기본 변화 한도와 시맨틱 가산 항, 문턱 보정 폭(m)이다.|
|`use_aruco_docking`/`docking_start_distance_m`/`aruco_docking_timeout_sec`|`false`/`0.50`/`12.0`|`false`/`0.50`/`12.0`|`true`/`0.50`/`12.0`|도킹 전환 여부, 전환 거리(m), 제어기 쪽 2차 시간 한도(s)다.|

**마커 인식과 정렬** (`aruco_docking`)

|파라미터|Sim YAML|실차 YAML|코드|의미와 적용 범위|
|-|-|-|-|-|
|`marker_id`/`marker_size_m`/`target_dock_dist_m`|`0`/`0.10`/`0.20`|`0`/`0.10`/`0.20`|`0`/`0.10`/`0.20`|ArUco ID, 마커 한 변(10.0 cm), 목표 정지 거리(m)다.|
|`dist_tolerance_m`/`lateral_tolerance_m`/`yaw_tolerance_rad`|`0.02`/`0.02`/`0.05`|`0.02`/`0.02`/`0.05`|`0.02`/`0.02`/`0.05`|거리·가로 편차 허용값(m)과 방향 오차 허용값(rad)이다.|
|`kp_linear`/`kp_lateral`/`kp_yaw`|`0.40`/`1.2`/`0.8`|`0.40`/`1.2`/`0.8`|`0.40`/`1.2`/`0.8`|도킹의 전진·측방·방향 보정 이득이다.|
|`max_linear_speed`/`max_angular_speed`|`0.08`/`0.35`|`0.06`/`0.30`|`0.08`/`0.35`|도킹의 선속도(m/s)·각속도(rad/s) 상한이다.|
|`search_angular_speed`/`search_timeout_sec`/`camera_rotation_deg`|`0.20`/`10.0`/`270`|`0.18`/`10.0`/`270`|`0.20`/`10.0`/`0`|탐색 회전 속도(rad/s), 탐색 한도(s), 카메라 회전 설정(°)이다.|

**가스 입력과 기준 측정** (`gas_sensor_node`)

|파라미터|Sim YAML|실차 YAML|코드|의미와 적용 범위|
|-|-|-|-|-|
|`i2c_bus`/`i2c_address`/`adc_channel`|`1`/`0x48`/`0`|`1`/`0x48`/`0`|`1`/`0x48`/`0`|I2C 버스·장치 주소와 ADS1115 입력 채널이다.|
|`adc_fsr_v`/`sample_rate_hz`/`ema_alpha`|`4.096`/`20.0`/`0.15`|`4.096`/`20.0`/`0.15`|`4.096`/`20.0`/`0.15`|PGA 범위(V)·노드 읽기 빈도(Hz)와 지수 이동 평균 계수다.|
|`divider_r1_kohm`/`divider_r2_kohm`|`10.0`/`20.0`|`10.0`/`20.0`|`10.0`/`20.0`|전압 복원에 쓰는 기존 저항값(kΩ)이다. §6.2의 한계를 참조하라.|
|`sensor_vcc`/`load_resistor_kohm`|`5.0`/`10.0`|`5.0`/`10.0`|`5.0`/`10.0`|저항 계산에 쓰는 전원 전압(V)과 부하 저항(kΩ)이다.|
|`warmup_sec`/`baseline_samples`/`rs_air_kohm`|`60.0`/`100`/`0.0`|`60.0`/`100`/`0.0`|`60.0`/`100`/`0.0`|예열 시간(s), 기준 표본 수, 재사용할 기준 저항(kΩ)이다.|
|`max_consecutive_errors`|`10`|`10`|`10`|읽기에 연속으로 실패할 때 다시 연결하는 문턱이다.|

**음성 입력** (`audio_capture_node`)

|파라미터|Sim YAML|실차 YAML|코드|의미와 적용 범위|
|-|-|-|-|-|
|`alsa_device`/`audio_topic`|`plughw:1,0`/`/robot_local/audio/raw`|`plughw:1,0`/`/robot_local/audio/raw`|`plughw:1,0`/`/robot_local/audio/raw`|USB 마이크 장치와 로봇 내부용 토픽이다.|
|`sample_rate`/`channels`/`chunk_duration_sec`|`48000`/`1`/`0.5`|`48000`/`1`/`0.5`|`48000`/`1`/`0.5`|표본화 주파수(Hz), 채널 수와 메시지 하나에 담는 시간(s)이다.|

**영상·음성 전달 게이트 #62** (`stream_gate_node`)

|파라미터|Sim YAML|실차 YAML|코드|의미와 적용 범위|
|-|-|-|-|-|
|`heartbeat_timeout_s`/`failback_stable_s`/`failback_max_gap_s`|`3.0`/`2.0`/`0.5`|`3.0`/`2.0`/`0.5`|`3.0`/`2.0`/`0.5`|단절 판정, 연결 복구 안정 시간, 허용하는 최대 신호 간격(s)이다.|
|`require_first_heartbeat`/`force_active`/`status_rate_hz`|`true`/`false`/`1.0`|`true`/`false`/`1.0`|`true`/`false`/`1.0`|첫 신호 대기, 강제 활성(전송 차단), 상태 발행 주파수(Hz)다.|

**표를 적용할 때 확인할 예외**

- `reset_corr_on_episode`의 선언값은 `false`다. `proposed`·`proposed_rl`에서는 내부값을 참으로 둔다. 통신이 돌아왔다고 매번 좌표 보정을 지우지는 않는다. 경유지 목록도 함께 지우는 경우에만 이 설정을 적용한다. 임무 완료, `clear_stack_on_link_restore=true` 또는 기지까지 거리가 도킹 전환 거리 이하일 때 목록을 지운다. `/recovery/reset_episode=true`는 별도 경로다.
- `host_ai_pipeline`은 `yolo_max_fps=15.0`, `whisper_device='cuda'`, `whisper_compute_type='int8'`을 기본으로 쓴다. 음성은 `audio_sample_rate=48000`에서 `sample_rate_hz=16000`으로 줄인다. `audio_buffer_sec=2.0`의 창을 50% 겹쳐 쓰며 음성 감지 문턱 `voice_activity_threshold=0.012`는 실효값(RMS) 기준이다.
- [`config/semantic_map_params.yaml`][r51]은 `cluster_radius_m=0.45`, `ch1_obstacle_radius_m=0.22`, `ch2_hazard_radius_m=0.55`를 사용한다. 이 파일과 [`config/recovery_params_real.yaml`][r26], [온보드 YOLO 설정][r14]은 서로 다른 노드에 적용된다.

</details>

---

## 7. 알려진 한계 및 해결 이슈

<a id="research-record"></a>

**이 절을 읽는 기준.** §1–6은 저장소의 구현과 당시 실험을 다룬다. 이 절에서는 같은 결과를 어디까지 해석할 수 있는지, 별도 후보가 어떤 문제를 다뤘는지 설명한다. Stage 번호를 두 차례 사용했다. 2026-12-11부터 12일까지는 측정 방법(계측 Stage 1·2)을, 12월 14일에는 제어기 자체(제어 후보 Stage 1·2)를 검토했다.

|목적|읽을 절|근거의 위치|
|-|-|-|
|과거 성공률과 실제 접촉의 차이, 제어 재현성|[계측과 하네스][r3]|저장소의 `benchmark_results/`, 별도 보관한 `runs/`와 `d39_*`부터 `d41_*`까지의 기록|
|후속 알고리즘과 교정 이력|[Stage 1–6][r4]·[초기 Stage 7과 R1–R7](#stage6-review)·[R8 교정](#r8-revisions)|별도 `stage*_20261214*`의 `repo/`, 보고서, 변경 내역, 원시 로그|
|같은 조건에서 비교한 결과와 한계|[개발 시험][r5]·[Pi 제어 시간](#r8-pi)·[본실험 설계와 상태][r6]|`stage6_r8_corrective_candidate_20261214/r8_takeover/`|
|인식과 안전 필터를 따로 검증한 결과|[온보드 YOLO][r7]·[Robust CBF][r8]|12월 15일의 모델 감사, 수식·원형·Pi 실측 및 독립 검토 자료|
|강건 조건의 한계와 실제 계산 비용|[반례와 제동](#independent-cbf)·[감시와 동시 계산](#pi-replay-audit)|`robust_cbf_independent_20261215`의 원시 입력·인증서·시계 기록|
|후속 교정과 검산|[Soft CBF와 인식][r9]·[MATLAB·통계·연산 환경][r10]|별도 개발판, 원고와 포스터의 근거, 12월 15–16일 독립 계산|
|복귀 위치 보정, 안전 필터, 로봇 설치|[2026-12-22–23](#return-20261223)|트러블슈팅 기록 `#101`–`#123`, 서버의 `~/ws/runs/`|

별도 작업 공간의 이름과 파일명은 연구 기록을 찾기 위한 식별자다. 이 저장소에 포함된 코드·자료에는 상대 링크를 사용했다. 별도 후보와 원시 로그 전체는 GitHub에서 이 저장소만 내려받아 재현할 수 없다.

<a id="experiment-harness"></a>

### 7.1 접촉을 측정하는 방법과 실험 하네스의 검증

실험 하네스는 시험에 쓸 입력을 정하고 제어기를 정해진 순서로 실행하는 도구다. 센서 입력과 명령을 기록하고, 빠진 자료가 있는지 확인한 뒤 결과를 판정한다. 계측기를 추가하면 계산 시간과 다음 제어 입력까지 바뀔 수 있다. 그래서 접촉을 제대로 읽는지와 계측기를 켜도 로봇 행동이 유지되는지를 따로 검사했다.

#### 과거 ‘엄격 무충돌’ 지표의 범위

[기존 벤치마크][r28]는 복귀를 감지한 뒤 잔해 중심과의 최단 평면 거리가 0.265 m 미만이거나, 스캔 최솟값이 0.121 m 이하인 평가 루프가 누적 4회 이상이면 충돌로 분류한다. 네 번을 셀 때 같은 스캔을 여러 번 읽을 수 있다. 네 번이 연속일 필요도 없다. 도착과 두 조건의 미발생을 함께 요구한 과거 집계를 이 문서에서는 **기존 엄격 기준**이라고 한다. 실제 차체 표면의 접촉, 힘, 미끄러짐을 직접 재는 방식과 구별한다.

|계측 단계|원본에서 확인한 결과|판정에 미친 영향|
|-|-|-|
|Stage 1·2|Gazebo 11 WorldPlugin의 접촉 유무는 통제 장면 14/14에서 예상과 일치했다. 측면 접촉 쌍 555/555개가 같은 접촉 관리자를 쓰는 센서와 ±1 ms 안에서 일치했다.|전달과 분류를 점검한 범위다. 실물 충격이나 서로 독립된 두 물리 엔진으로 검증한 결과는 없다.|
|Stage 2·대리 지표|검증 장면 4개의 600 ms 구간에서 실제 접촉 3건 중 기존 루프 재생은 2건, 서로 다른 스캔 4장을 요구한 방식은 0건을 검출했다. 비접촉 1건은 두 방식 모두 맞췄다.|중복을 없애는 것만으로 짧은 접촉을 복원할 수 없다. 기존 150회 기록에 물리 접촉 라벨을 소급해 붙이지 않는다.|
|Stage 2·계측 비용|U Pocket의 계측 끔→켬에서 복귀 시간이 81.3→82.3 s, 79.6→103.3 s였다. 두 번째 쌍은 +29.8%였다.|사전에 정한 쌍별 변화 한도 10%를 넘었다. 캐시를 쓴 후속 쌍에서도 −16.0%가 관측됐다. 방향과 무관하게 한도 초과다.|
|Stage 2.5|독립 감사에서 기하·학습·경유점 등 23개 항목을 분류했다. 반경 108 mm 원을 직립 차체와 비교한 72,000개 벽 조건에서 오탐 6,032건, 누락 1,224건이었다. 절차 환경에서 접촉 보정으로 0.1 s에 45 mm 횡이동이 생겼고 받침대 접촉 뒤 비용 0으로 도착한 반례도 있었다.|학습 환경의 비용, 차체를 근사한 안전 영역, 실제 시뮬레이터 접촉을 별개로 기록한다. 이 수치를 실제 주행 충돌률로 환산할 수 없다.|
|Stage 2-R|Tunnel에서 물리 엔진이 읽은 메시 371면과 변환을 보존해 유효 이격 표본을 0/300에서 300/300으로 늘렸다. 복귀 시간 변화는 −11.76%, −12.74%였다.|거리 계산은 개선됐지만 계측 비개입 기준은 실패했다. 동적 장애물 재배치 중 단절 시각이 약 3.6 s 어긋난 기록도 있었다.|
|Stage 2-R2|탐사 앞부분을 고정한 정적 6건·동적 4건을 대조했다. 한 쌍에서 평가기 단독 +27.25%, 종단 오차 차이 60.54 mm, 결합 계측 +10.18%가 나왔다.|시간 한도 10%, 오차 차이 한도 25 mm를 넘었다.|
|Stage 2-R3|탐색적 시험 40건을 4조건에 10건씩 배정했다. 물리 단계를 맞춘 시험에서 계측을 끈 두 실행의 복귀 시간도 80.79 s와 81.89 s로 달랐다.|평균 비교만으로 이전 실패를 해소할 수 없었다. 제어기 내부 시간 조회와 기록 도구를 분리해 조사했다.|

근거는 `gazebo_contact_pilot_20261211_162826`, `gazebo_contact_stage2_20261212_014931`의 `mechanics/proxy_integrity_family_split.json`과 `observer/summary.json`, `stage2_5_20261212_051628/root_causes.csv`, `stage2_R*`의 `metrics.json`과 대응 자료다. 관련 미커밋 평가기·보고서는 별도 자료로 취급한다.

#### 서버와 Raspberry Pi에서 같은 제어 입력을 재생한 결과

**계획기만 재생한 시험.** 12월 12일의 Pi 배포 기록은 `8ec6a76`이었다. 저장소 `0238ad4`에서 가져온 계획기와 파일 해시가 다르다. 78개 상태를 반복한 390건씩을 NumPy 1.26.4에서 비교했다. 고정 시계에서는 시간 조회 결과를 기록대로 돌려준다. 실제 시계를 쓰면 계산이 오래 걸릴 때 탐색을 일찍 끝낼 수 있다.

|Pi에서 사용한 소스와 조건|고정 시계에서 서버 캡처와 출력 일치|실제 시계에서 일치|고정 시계 조건의 실측 최대 계산 시간|
|-|-:|-:|-:|
|저장소 사본, 유휴|390/390|378/390|73.414 ms|
|저장소 사본, 부하|390/390|380/390|84.002 ms|
|당시 배포 사본, 유휴|375/390|369/390|62.244 ms|
|당시 배포 사본, 부하|375/390|354/390|68.063 ms|

계측 결함을 고친 CD-8 사본에서 얻은 기록이다. 소스와 시계가 동시에 다르면 차이를 CPU 하나에 귀속할 수 없다. 이 표는 계획기 비용이다. 센서 입력부터 명령 발행까지 65 ms 안에 끝난다는 결론을 뒷받침하지 않는다.

**CD-12와 D29.** 제어기 전체의 상태를 매 주기 복원한 Pi R1 재생에서 입력·시계는 각각 811/811 일치했다. 발행 290/811, 원시 사후 상태 287/811, 단계 출력 261/811, 전체 조건 동시 일치 **259/811로 실패**했다. 후속 R2–R10과 L1–L6은 실행하지 않았다.

- 0부터 센 32번째 인덱스에서 ICP의 첫 `float32` 내적이 1 ULP만큼 달랐다. ULP는 그 크기의 수에서 인접한 부동소수점 표현 사이 간격이다. 상태가 달라졌지만 해당 주기의 명령은 같았다.
- 인덱스 74에서는 같은 정책 입력에서 공간 합성곱 출력이 달라졌다. RL 각속도가 1 ULP 차이 났고 70% 혼합 뒤 서버 0.6271541666984558 rad/s, Pi 0.6271541249752045 rad/s였다. 각 주기 시작 상태를 따로 복원했으므로 앞선 차이가 누적돼 뒤의 차이를 만들었다고 볼 수 없다.

**D32.** 최초 P0는 서버 재생 31번째에 ROS 메시지 직렬화 형식인 CDR의 Bool 뒤 정렬용 바이트가 달라져 30/31에서 중단했다. P0-B는 판정 규칙을 미리 고정하고 동일 장치 내 재현과 장치 간 비교를 나눴다. 서버와 Pi에서 각각 50/50 정확히 재현했다. 장치 간에는 필수 이산 사건 50/50, 실제 속도 명령 6/20이 일치했다. **P0-B의 통과 범위는 장치별 재현이다.** CD-12의 정확 재현 실패는 남아 있다.

근거는 `ctrl_instrumentation_repair_20261212_161023`의 Pi 보정 기록, `ctrl_full_capture_20261212_172921/rpi/R1_recorded_V_iso.json`, `cd12_d29_20261212_1839/metrics.json`, `d32_p0*`의 `server_pairs.json`, `pi_pairs.json`과 `cross.json`이다. §7.6은 이후 R8 사본으로 다른 입력을 사용한 측정이다.

#### D37–D41에서 검증한 기록의 범위

실행기와 검사기가 같은 명령을 빠뜨리면 두 기록은 일치해도 불완전하다. 이 문제 때문에 입력, 발행 요청, 수신 확인, 저장 완료, 별도 보관을 나눠 조사했다.

|단계|확인한 범위|남은 한계|
|-|-|-|
|D32 P1·P1-F, D37|관측 시퀀스와 판정기를 고정했다. W3은 도달하지 못했고 W4·W6·SP 조건은 수정 이력을 남겼다. 두 실행에 170주기씩 총 340주기를 계획했다. D37의 오프라인 시험 25건 및 CDR 왕복 360건을 확인했다.|실제 제어 루프 안에서 기록기의 영향을 확인하지 않았다. 계획 340주기와 미사용 60주기는 실행 실적에 포함하지 않는다.|
|D39–R2|CBF 상태 복제본의 독립성, 배열의 참조·메모리 배치와 실험 출처를 점검했다.|R1의 과거 실행 바이트 대조 주장은 R2에서 철회했다.|
|D40–R2|입력 누락 검사, 발행 기록 대조, 양쪽 판정 재계산을 보강했다. 중간에 증거 디렉터리가 없어 실패한 시도도 남겼다.|두 기록에서 같은 출력이 빠진 경우와 검증 기준 자체가 잘못된 경우를 모두 배제하지 못했다. P1-01은 열려 있다.|
|D41 초기형·R1|발행 시점의 증거, 순번, 영수증과 서명을 추가했다.|독립 검토에서 기록기에 들어오기 전 누락과 전체 증거 교체가 남았다. 같은 호스트·계정이 기록과 기준값을 함께 통제한다.|
|D41-R2·R3|저장 동기화 순서, 세션·응답 연결, 재시도, 종료 확인을 보완했다.|독립 감사는 R2에서 조기 완료 판정을, R3에서 과거 검사 사례의 이관과 검증 근거 부족을 지적했다.|
|D41-R4·R5|실제 캡처와 판정을 연결하고 검증기가 자기 결과를 근거로 삼는 문제를 추적했다.|R5 감사에서 작업자 종료 관측, 계측 쓰기 실패, 잘못된 입력과 세부 사례 보존에 관한 5개 지적이 남았다.|
|D41-R6|앞의 5개 지적에 한정해 교정했다. 첫 실행 201건 통과·5건 실패 뒤 최종 206건 통과, 별도 보완 검사 34건 통과, 재검사 298/298건이었다.|같은 계정의 기록 보관은 독립 보관으로 인정하지 않았다. 남은 행의 무결성을 확인해도 정상적인 이전 기록으로 되돌린 경우까지 판별할 수 없다.|

D41-R6의 `SHA256SUMS`에는 26,992개 항목이 있고 목록 해시는 `24e9a4acbb0b`로 시작한다. 독립 종료 승인 근거는 확인되지 않았다. **이 계열의 P1-F는 미실행, 제어 주기 0회, E2 미승인, 독립 보관 보류**다. 당시 ‘Stage 7 진행 불가’는 이 검증 경로의 판정이다. §7.3의 별도 Gazebo 파일럿과 §7.7의 내부 프로토콜 실행을 증명하거나 무효화하는 판정으로 확장하지 않는다.

<a id="stage-candidates"></a>

### 7.2 독립 코드 검토와 Stage 1–6 연구 후보 (2026-12-14)

Phase라는 이름은 제어 방식을 구별한다. Stage는 그 뒤에 어떤 문제를 고치고 시험했는지를 나타낸다. 따라서 Stage 4 후보를 적용했다고 과거 Phase 4 성적이 갱신되지는 않는다. 12월 14일의 Stage 1은 로컬 `0238ad4`와 당시 미커밋 변경을 복사해 출발했다. 다음 후보는 앞 후보를 별도 공간에 복사해 수정했다. 아래 기능은 이 저장소의 기본 실행 경로와 구분한다.

두 독립 검토(`algo_review_20261214_0354`, `robotics_astra_review_20261214_035629`)는 완료 상태가 뜻하는 바, 센서 좌표와 시각, 동적 장애물 제약, 저장 모델과 학습식의 차이를 조사했다. 이후 Stage 3과 Stage 6을 다시 검토하면서 수정 과정에서 생긴 오류도 발견했다. 수식이 맞아도 모든 코드 경로가 같은 식을 쓰는지 확인해야 한다. 로봇이 움직이고 다시 관측하는 과정에서 어떤 결과가 나오는지도 따로 확인해야 한다.

|연구 단계|문제와 후보에서 바꾼 동작|검증 범위와 남은 조건|
|-|-|-|
|Stage 1·관측과 정지|최근접 접근 예측(CPA)으로 앞·뒤 원의 CBF 미분 계수를 바꾸는 처리를 걷어 내고, 각속도 변화 한계 안에서 0을 선택할 수 있게 했다. 영 쿼터니언, 비유한 가스 값, 누락·정체된 자세와 스캔을 검사한다. 무효 광선이 점유 셀을 지우지 못하게 했다.|위치와 방향을 맞추는 `FINAL_POSE_ALIGN`을 추가했다. 실패·시간 초과·도킹 결과의 분리는 후속 단계에서 보강했다.|
|Stage 2·좌표와 시각|LiDAR 원점이 차체 중심에서 x축으로 −0.032 m 떨어진 점을 추적·격자·ICP에 반영했다. 스캔 시각의 자세를 보간하고 270° 회전 영상의 내부 파라미터와 좌표 변환을 맞췄다.|`map`과 `odom` 관측을 구분했다. 서로 다른 좌표계의 물체를 합치지 않는다. 스캔 한 장 안에서 광선마다 달라지는 취득 시각까지 보정했다는 뜻은 아니다.|
|Stage 3·경유점과 경로|통신이 잠시 복구될 때 기록 기준을 갱신하고 벽 접촉 전의 유효 자세를 기억한다. 앞이 막혔을 때 회전 방향을 유지한다. 우회 방향을 번갈아 바꾸는 현상을 줄이도록 남은 경로를 재검사한다.|시야를 가로지르는 모든 격자 셀과 대각선 모서리 양쪽을 확인한다. 점유가 바뀌면 저장 경로를 무효화한다.|
|Stage 3-R1·재검토|근거리 장애물에 자차 변환을 두 번 적용하던 문제, 같은 정지 표본을 반복해 세던 문제, 긴 벽 접촉 후의 잘못된 기록, 좁은 통로에서 RL이 다시 켜지는 경로를 교정했다.|도킹 완료를 출발 자세 복귀와 분리했다. 관측 취득 시각과 수신 시각, 지도 출처, 목표 변경, 이전 경로 비용, 기준 스캔 좌표를 다시 검사한다.|
|Stage 4·모델과 수치|동적 관측 Ch3, A\*와 회피 계획에서 조화 예측의 시각을 맞췄다. TD3가 실제 레이저 시작각과 각도 간격을 쓰게 했다. QP 최적성 잔차 검사와 ONNX 내보내기 검사를 보강했다.|기존 가중치는 유지했다. 입력 분포가 바뀔 수 있으므로 과거 성적을 이 후보의 성적으로 옮길 수 없다.|
|Stage 5·온보드 인지|중복 프레임을 재확인으로 세지 않는다. 겹친 상자를 제거하기 전에 무효 상자를 버린다. 강한 관측과 약한 보조 관측, 물체별 만료 시각을 구분한다. 얇은 물체의 광선을 다른 시점의 관측과 대조한다.|확인된 낮은 물체를 계획기·시야 검사·CBF에 전달한다. 합성 관측 시험과 실제 검출 정확도는 구분한다. §7.8에서 모델별 재생 자료를 다룬다.|
|Stage 6·명령과 도킹|도킹 노드는 세션·순번·영상 시각을 붙여 의도만 보낸다. 복귀 제어기가 해당 경로의 `/cmd_vel`을 발행하며 도킹 명령에도 CBF와 모터 최소 구동량 보정 후 검사를 적용한다.|도킹은 후보에서 기본 꺼짐이다. 제어 기한 100 ms, 명령 만료 200 ms, 감시 주기 20 ms를 분리했다. 실행기가 늦게 응답할 수 있으므로 마지막 값이 정지 시간의 상한은 아니다.|

**좌표와 관측의 예.** 센서 장착 변위가 $e$이고 장착 회전이 없으면 센서에서 구한 상대 이동을 차체 기준으로 옮기는 식은 $t_{\mathrm{base}}=t_{\mathrm{sensor}}+(I-R)e$이다. $R$은 두 관측 사이의 회전이다. 로봇이 돌면 센서도 차체 중심을 따라 원을 그린다. 고정된 거리만 빼서는 이 이동을 반영할 수 없다. Stage 4의 Ch3는 제어 시각을 기준으로 0.5, 1.0, 1.5 s 후를 예측한다. 12×12 격자와 1.8 m 범위, 가중치 1, 0.75, 0.5를 유지했다. 조화 성분이 유효할 때 혼합 중심과 불확실성을 쓴다. 과거 학습 환경의 입력까지 소급해서 바뀌지는 않는다.

**저장된 정책을 구별하는 방법.** [모델 디렉터리](src/disaster_recovery/config/)의 ONNX 9개와 PTH 1개는 원본에서 R8까지 SHA-256이 일치한다. 4채널 그래프 4개는 모두 1,120차원 입력과 18개 고정 기반 텐서를 갖지만 출력식이 다르다. $z$는 고정 정책의 최종 활성화 전 값, $g$는 잔차 적용 비율, $r$은 보정 네트워크의 출력이다.

|모델 파일|SHA-256 앞부분|그래프에서 확인한 식|
|-|-|-|
|`sim_policy_student_phase4.onnx`|`dd9d32440cdd`|양의 선속도 잔차 한계 0.15, 음의 선속도·회전 잔차 한계 2.5, 제동·회전 감쇠용 Sigmoid 분기 2개|
|`real_tb3_policy_student_phase4.onnx`|`351dbf30a642`|대칭식 $z'=z+g\cdot2.5\tanh(r)$, 위 두 분기 없음|
|`sim_policy_student_phase4_m3.onnx`|`ee88540184ed`|같은 대칭식|
|`real_tb3_policy_student_phase4_m3.onnx`|`79a327206bb2`|같은 대칭식|

Stage 4 후보는 내보내기 전에 고정 텐서의 이름·형상·자료형·바이트를 확인하고 여러 입력에서 출력의 절대오차를 $2\times10^{-6}$ 이하로 제한한다. 이는 내보내기 검사의 허용치다. 서로 다른 두 모델의 성능이 같다는 근거로 사용할 수 없다.

#### 저장된 테스트 결과

표적 시험은 이번에 바꾼 동작을 집중해서 검사한다. 더 넓은 범위의 시험에도 같은 사례가 들어갈 수 있으므로 두 열을 더하지 않는다. 아래는 후보 디렉터리의 당시 로그다. 본 저장소의 §5.3과 실행 환경이 다르다.

|후보|표적 통과|확장 시험 통과/실패/건너뜀|
|-|-:|-:|
|Stage 1|36|635/5/2|
|Stage 2|13|648/5/2|
|Stage 3|17|665/5/2|
|Stage 3-R1|21|686/5/2|
|Stage 4|38|769/4/1|
|Stage 5|160, 별도 1건 건너뜀|799/4/1|
|Stage 6|36|835/4/1|

초기 5건에는 TD3 출력 경계를 실수 0.15와 직접 비교한 사례가 있었다. `float32`에서 0.15의 표현은 0.15000000596046448이다. Stage 4에서 표현 가능한 경계로 검사를 바꿨다. 나머지 4건은 `gazebo_msgs` 누락, 모의 ROS 모듈의 `declare_parameter` 및 `SingleThreadedExecutor` 부재와 관련된다. Stage 6의 실제 `rclpy` 초기화 후 컨테이너 시험은 210건 통과, 2건 실패였다. 정면 표식의 방향 추정 실패는 이전 후보에서도 나타났다.

근거는 각 후보의 `STAGE*_REPORT.md`, `stage*_code.diff`, 표적·확장 시험 로그, `stage3_astra_review_20261214_063020/REPORT.md` 및 `stage6_independent_review_20261214_1038/REPORT.md`다.

<a id="stage6-review"></a>

### 7.3 Stage 6-R1부터 R7까지의 교정과 초기 Stage 7 시험

#### R1에서 구분한 완료·정지·도킹

독립 검토는 제어 기한과 감시 타이머가 서로 다른 시계를 쓰고, 시간 확인과 실제 발행 사이에 다른 명령이 끼어들 수 있음을 지적했다. R1은 명령에 쓸 시계를 통일했다. 모의 환경에서는 ROS 시각, 실기에서는 단조 증가 시각을 쓴다. 검사와 발행을 같은 잠금 안에서 처리한다. 계획기가 계산에 얼마나 오래 걸렸는지는 실제로 지난 시간으로 따로 잰다. 실행 설정의 `use_sim_time` 전달, 종료 시 마지막 정지 명령, 시작점 기준 스캔과 정지 표본 초기화도 교정했다.

- **제어기 내부 완료**는 추정 위치·방향과 정착 조건을 쓴다. 후보의 노드 선언값은 0.08 m와 0.08 rad, 모의 YAML은 0.10 m와 0.12 rad, 실기 YAML은 0.12 m와 0.12 rad다. 정지를 지시한 뒤 새로 취득한 유효한 속도 표본이 기본 3개 필요하다. 선속도 절댓값은 0.03 m/s 이하, 각속도 절댓값은 0.08 rad/s 이하여야 한다.
- **외부 평가**는 물리 차체의 실제 위치와 접촉을 별도로 본다. 내부 완료를 외부 성공으로 바로 바꾸지 않는다. R8 본실험도 물리 방향 오차에 대한 별도 합격선을 두지 않는다.
- **도킹**은 별도 세션이다. R1은 독립 검토의 F1–F5를 다뤘다. F6에는 시작 전 영상과 순서가 뒤바뀐 영상을 연속 정렬로 셀 수 있는 문제, 모의 카메라 회전 설정 충돌이 남았다. R8에도 표식 시각을 직전 값과 `!=`로 비교하는 코드와 모의 YAML의 270° 설정이 남아 있다. Pi의 OpenCV 4.5.4에서 정면 표식의 IPPE_SQUARE 추정이 −180°로 뒤집힌 기록도 있다. 표식 좌표와 실제 출발 자세의 관계, 실차 도킹 정밀도는 미검증이다.

#### Stage 7-A·B가 R2보다 먼저인 이유

Stage 7-A·B는 R1 계열로 통합 시험을 시도한 당시 이름이다. 이후 실패를 추적하면서 Stage 6 후보를 다시 고쳤다. 이 기록을 현재의 최종 평가로 합산하지 않는다.

|기록|실제로 끝난 범위|해석|
|-|-|-|
|Stage 7-A, Collapsed|목표 실시간 배율 4에서 3/3 복귀, 명령 시각 검사 0/3 통과. 배율 1의 추가 진단은 복귀와 시각 검사 모두 1/1 통과|실시간 배율(RTF)은 시뮬레이션에서 지난 시간을 실제 걸린 시간으로 나눈 값이다. 복귀 여부와 제어 기한은 따로 평가했다.|
|Stage 7-B, Collapsed|Baseline 도착 3/10·당시 복합 성공 0/10, Phase 4 도착 8/10·복합 성공 8/10|Phase 4의 2834와 2935에서 완료 신호에도 실제 종단 오차가 41.95 cm, 33.90 cm였다.|
|Stage 7-B, Collapsed Heavy|Baseline 도착 1/10·복합 성공 0/10, Phase 4 도착 9/10·복합 성공 9/10|3531은 경유점 30개를 남기고 정체했다. 실제 오차는 619.42 cm였다.|
|Stage 7-B, 부분 기록|Tunnel의 Baseline 9건, House의 Baseline 5건 완료. 각각 10번째와 6번째 시행 중단|앞의 40건을 포함해 완료 54건, 진행 중 중단 2건이다. 두 부분 기록에는 Phase 4 대응 결과가 없다.|

근거는 `stage7_a_pilot_20261214/results`, `stage7_b_core5_20261214/FROZEN_PRE_CORRECTION_MANIFEST.json`과 같은 작업 공간의 완료·부분 JSON이다. 당시 복합 성공은 거리 기반 충돌 대리 지표를 포함한다. 물리 접촉을 직접 센 자료는 R5부터 별도로 표시한다.

#### 무엇을 고쳤고 어떤 실패가 남았는가

|후보|기술적 판단|해당 버전의 개발 결과|
|-|-|-|
|R2|멀리서 얻은 작은 ICP 회전 보정이 원점에서 큰 병진 오차가 되는 경우를 제한했다. 손상된 스캔과 한 방향으로만 관측 가능한 벽을 구분했다. 잔해에 연속으로 묻힌 경유점 묶음을 탐색했다.|기존 실패 3건과 정상 대조 3건의 명세를 재사용해 6/6 통과했다. 추가 4건 중 5201은 도착했으나 거리 기준에 걸려 전체 9/10이었다.|
|R3|독립 수학 검토에서 벽을 따라 잘 퍼진 점의 주축을 관측 가능한 방향으로 잘못 쓰는 대체 계산과 대각선 경로 길이 오류를 확인했다. 벽의 법선 방향으로만 투영하고 실제 격자 이동 길이를 더했다.|재사용 명세 6/6, 추가 3/4였다. 5401은 도착했으나 거리 기준을 넘지 못했다. 가까운 경유점에 대한 0.70 m 예외가 남았다.|
|R4|가까운 목표라도 관측하지 않은 칸막이를 돌아가는 지름길을 제한했다. 작은 점군의 자세 보정, 벽 근처 단절, 잔해에 갇힌 뒤 반복 회전을 보완했다.|재사용 6건과 House·Maze 추가 4건이 당시 기준으로 10/10 통과했다. ODE 접촉은 측정하지 않았다.|
|R5|제어기를 그대로 두고 ODE의 접촉 시간·힘·충격량·침투 깊이와 FCL의 3차원 차체 간격을 구분했다. Tunnel 바닥 `asphalt_plane`의 지지 접촉을 교정했다.|통제 장면 9종을 확인했다. 재사용 6건 모두 도착했다. 최소 차체 간격은 62.1–96.4 mm, LiDAR 최솟값은 127.0–164.0 mm였다. Tunnel 첫 실행의 바닥 사건 1건과 교정 후 0건은 구분한다.|
|R6|낮은 물체 뒤의 벽을 거리로 잘못 쓰는 경우, 홀수 번째 광선의 얇은 물체, 시계 역행, 가림 뒤 조화운동 예측, 다중 장애물 검사를 보강했다.|물리 무접촉 복귀 3/6이었다. Crossfire 7127·7228에서 각각 접촉 사건 875·815건, Tunnel 4127에서는 접촉 0건이었지만 복귀에 실패했다.|
|R7|최대 거리까지 열린 광선을 관측한 자유 공간에 반영했다. 느리게 진행하는 시뮬레이션과 시계 정지를 구분했다. 장애물 이동 범위 안에서 정지해 버리는 상황에 전진 탈출·후진 회피와 주 장애물 재검사를 추가했다.|8/8 복귀, ODE 접촉 0건이었다. Crossfire 4건에서는 두 비상 기동의 실제 선택을 검증하지 못했다. 아래 수학 검토가 추가 시험의 계기다.|

격자 한 칸 길이가 $r$이고 경로의 셀 좌표가 $(i_k,j_k)$이면 R3의 길이는 다음과 같다. 대각선으로 한 칸 움직인 거리는 $r\sqrt{2}$다.

$$
L=r\sum_{k=1}^{n}\sqrt{(i_k-i_{k-1})^2+(j_k-j_{k-1})^2}
$$

[저장소의 `_astar_pass_a`][r12]와 R2의 `len(path) * res`는 시작 셀도 세고 대각선에 같은 길이를 준다. R3 시험에서 미리 정한 경로 4개의 길이를 MATLAB으로 계산했다. 통과 여부는 시험에서 정한 길이 한도로만 비교했다.

|직선·대각선 이동 수|셀 수 × 0.04 m|이동 거리 합(m)|한도(m)|기존식→R3|
|-|-:|-:|-:|-|
|10·40|2.04|2.6627|2.35|허용→기각|
|58·0|2.36|2.3200|2.35|기각→허용|
|10·70|3.24|4.3598|3.70|허용→기각|
|20·45|2.64|3.3456|3.70|허용→허용|

마지막 두 줄은 R2·R3에서 잔해에 묻힌 경유지를 돌아가는 조건이다. 실제 탐색에서 이런 길을 얼마나 자주 찾는지는 알 수 없다.

**R3의 방향 검사와 점 수.** `test_stage6_r3_corrections.py`의 늘어선 15점은 작은 고윳값과 큰 값의 비가 0.06551, 작은 값과 합의 비가 0.06149였다. 첫 비율이 0.045보다 커서 점군을 쓰고 두 번째 비율이 0.08보다 작아 벽에 수직인 방향으로 보정을 제한한다. 이 시험은 정합을 모의 함수로 대체해 내점 30개와 성공을 반환했다. 실제 정합에는 최소 25점이 필요해 이 입력으로는 실패한다. 이 시험으로 확인할 수 있는 것은 정합에 성공했다고 가정한 뒤 어느 방향을 고치는지다.

Tunnel 4127의 R6 기록에서 예정한 모의 시간은 232.62 s였지만, 실제 시간 349.40 s가 지나자 모의 시간 146.0 s에 실행이 끝났다. 당시 실시간 배율은 0.418이었다. R7은 시계가 30 s 넘게 멈췄는지와 전체 실경과 상한을 별도로 확인했다. **종결 시점에 모의 시간 한도를 넘긴 성공을 거부하는 검사**는 R8에서 추가로 보강했다.

#### R3–R7 독립 검산과 R8의 출발점

벽에 수직인 방향으로 보정하는 식, 격자 길이, 장애물의 주기 운동식과 CBF 미분 부호를 검산했다. 식이 맞는 경우에도 잘못된 입력이나 종료 조건 때문에 판정이 달라졌다.

- 연기 모사로 지운 광선과 실제 개방 광선이 모두 무한대로 나타났다. R8은 누락·필터 제거 여부를 따로 기록해 관측하지 못한 공간을 비우지 않는다. ICP 보정 때는 횡단 좌표와 대기 구역 기준점을 함께 옮긴다.
- 출발 위치, 기다린 시간까지 포함한 미래 불확실성, 옆으로 비켜 갈 때의 최소 간격을 다시 계산했다. `side_lane_clearance_audit.json`의 폭 1.15 m 통로에서 반경 0.098 m와 0.21 m의 원을 가정했다. 0.20 m/s로 −0.59 m부터 +0.43 m까지 직진할 때 시작 위상을 바꿔 얻은 최대 최소 여유는 중앙 −0.0207 m, 측면 0.36 m에서 +0.1572 m였다. 표본으로 구한 이상화된 값이며 실차의 보장 간격은 아니다.
- FCL의 거리 변화 한계를 쓰려면 저장한 거리가 정확해야 한다. 탐색을 일찍 끝내 얻은 하한을 정확한 거리처럼 재사용하면 오차 보장이 깨진다. R8은 정확값, 오차가 제한된 추정값, 하한을 구분한다. 검토한 기록에서 50 mm 근접 기준의 오분류나 R7 접촉 누락이 입증되지는 않았다.
- R8 초기 보존 검사에서 Zstandard 1단계로 물리 기록 11개를 815,863,522바이트에서 122,987,137바이트로 압축했다. 복원 해시 11/11과 판독 결과 17/17이 일치했다. 압축 무결성이 센서 입력이나 평가 규칙의 타당성까지 입증하지는 않는다.

테스트 로그도 버전별로 나뉜다. R1부터 R7까지 호스트 확장 시험 통과 수는 순서대로 877, 889, 899, 909, 916, 926, 938건이다. 각 실행에서 4건이 실패했고 R7은 1건, 앞선 버전은 각각 2건을 건너뛰었다. 초기 R8은 955건 통과, 4건 실패, 2건 건너뜀이었다. 별도의 R8 표적 시험은 호스트 17건, 실제 `rclpy` 환경 26건이 통과했다. 이 수치는 뒤에 여러 번 수정한 `e6da72cf71d3` 전체를 다시 시험한 결과로 간주할 수 없다.

**보존 사본의 별도 회귀 213건.** `robust_cbf_independent_20261215`의 `r8_regression01.log`는 호스트에서 ROS 의존성·모의 객체 관련 실패 4건, 건너뜀 1건, 통과 208건이었다. ROS를 갖춘 격리 환경의 `r8_isolated01.log`부터 `r8_isolated04.log`는 차례로 212·211·211·211건이 통과했다.

- Crossfire 추적 평균이 0.50 ms 미만이어야 하지만 0.514·0.551·0.616·0.755 ms였다. 추적기와 3번 채널 투영의 0.30 ms 미만 기준은 뒤의 세 번에서 0.3037·0.3345·0.3577 ms로 실패했다.
- 계산 시간을 따로 기록한 첫 시도에서는 예상한 함수 호출과 일치하는지 확인하다 중단했다. `raw/imm`의 보완 기록은 한 번에 120주기(Crossfire·Gauntlet) 또는 200주기(3번 채널)씩 20번 반복했다. 반복별 평균이 기준을 넘거나 같은 횟수는 순서대로 호스트 3·0·2번, 격리 환경 3·0·1번이었다. Pi 제어 전체의 100 ms 기한과 분모가 다르다.

검토 자료는 `STAGE6_R1_REPORT.md`부터 `STAGE6_R8_REPORT.md`까지의 단계별 보고서, `regression_after.txt`, 각 후보의 `gazebo_val`, R5의 `fixtures_stdout.txt`, R8의 `r7_to_r8_final.diff`와 `zstd_archival_validation.json`이다.

<a id="r8-revisions"></a>

### 7.4 Stage 6-R8에서 같은 출발 조건을 다시 만든 이유

**최초 R8 기록과 후속 교정본을 분리한다.** R7은 개발 시험 8건 모두 도착했고 물리 접촉이 없었다. 최초 R8은 8건 모두 도착했지만 1건에서 접촉했다. 두 묶음의 공통 시드는 7개다. 같은 시드로 환경과 잔해를 만들었다. 그러나 실제 탐사 궤적(`outbound_path`)까지 같았던 쌍은 0/7이었다. R7의 House와 최초 R8의 Smoke는 서로 다른 시험이다.

|환경과 개발 시드|R7 복귀 시간|최초 R8 복귀 시간|최초 R8의 최소 간격|최초 R8의 접촉 사건|
|-|-:|-:|-:|-:|
|Crossfire 7127|82.4 s|118.2 s|0 m|907|
|Crossfire 7228|64.7 s|115.7 s|0.1183 m|0|
|Crossfire 8127|61.2 s|62.8 s|0.1626 m|0|
|Crossfire 8228|75.4 s|83.5 s|0.1426 m|0|
|Collapsed 2127|71.1 s|136.0 s|0.0947 m|0|
|Tunnel 4127|96.2 s|96.6 s|0.0216 m|0|
|Maze 6127|19.1 s|19.1 s|0.0968 m|0|
|Smoke 9127|해당 없음|67.1 s|0.1007 m|0|

7127의 첫 접촉은 통신 단절 후 26.349 s에 시작했다. 로그에서 첫 탈출 구간은 26.72 s부터다. 뒤에 나타난 탈출 동작으로 첫 접촉을 설명할 수 없다. 7127과 7228의 추가 진단 4쌍은 모두 무접촉이었고, 7127의 복귀 시간은 60.8–82.3 s였다. Collapsed 2127은 단절 위치가 R7과 2.090 m 달랐다. R7 경로를 다시 지정해도 0.210 m 차이가 남았고 79.0 s가 걸렸다. 같은 경유점을 순서대로 지정해도 로봇이 같은 위치와 속도로 탐사를 끝내지는 않았다. 추가 실행으로 처음 실패한 시행을 교체하지 않았다.

#### 횡단 시점과 비상 기동을 고친 순서

1. **통로 폭을 먼저 검사한다.** 양쪽 벽에서 각각 0.17 m를 확보해야 한다. 폭 0.12 m와 0.28 m에서도 중앙이 유일한 후보로 남아 8.4 s에 `DASH_FALLBACK`이 0.20 m/s를 요청한 반례가 있었다. 폭이 부족하면 후보를 비우고 이전 차선 선호를 유지한다. 해당 반례에서 기존 CBF도 전진을 차단했다. 요청을 바로잡았다는 사실만으로 접촉 감소를 주장할 수 없다.
2. **출구까지 예측한다.** −0.59 m에서 +0.43 m까지 0.16 m/s로 가면 6.375 s가 걸린다. 4.5 s만 검사하면 여유가 +0.0261 m로 보였지만 5.4 s의 여유는 −0.1350 m였다. 예측을 단순히 늘린 중간안은 정상 횡단 2건도 막았다. 후속안에서는 각 차선에 접근하고 기다리는 시간과 실제 전진 속도를 반영한다. 출구를 0.15 m 지난 지점까지 0.15 s마다 검사한다. 이 직진 반례의 검사 구간은 7.35 s로 늘었다.
3. **추적 불확실성을 구간별로 반영한다.** 처음 4.5 s와 보조 장애물에는 혼합모델의 불확실성을 유지한다. 연장 구간에서 주 장애물의 조화 가중치가 0.80 이상이면 혼합 중심과 조화 중심의 거리 및 시간에 따른 조화 예측 오차를 함께 반영한다. 두 중심의 차이가 혼합분산과 모순되면 제공된 혼합 예측을 쓴다. 표본 사이에서 일어나는 접촉을 모두 배제할 수 없다. 연장 구간에서 혼합분포 전체의 오차를 보장하는 방법도 아니다.
4. **출발한 뒤에도 멈출 수 있는지 확인한다.** 속도 0.20 m/s, 지연 0.10 s, 감속도 0.40 m/s²이면 정지 거리는 $0.20\times0.10+0.20^2/(2\times0.40)=0.070$ m다. 남은 횡단 구간이 위험하고 정지 여유가 있으면 출발을 보류한다. 14 s 대기 한도에 도달해 횡단을 거부한 직후 일반 전진으로 다시 진입하던 경로도 차단했다. 회전과 위험 구역에서 벗어나는 동작은 허용한다.
5. **센서가 관측한 시점과 명령을 내리는 시점을 구분한다.** 스캔을 얻은 자세 $(R_s,t_s)$를 알면 현재 자세 $(R_c,t_c)$에서 쓸 점을 $p_c=R_c^\top(R_s p_s+t_s-t_c)$로 바꾼다. 자세가 없으면 기존 점을 쓴다. 같은 입력의 반례에서 차선은 +0.20 m에서 +0.52 m로, 속도는 0.1842 m/s에서 0.0858 m/s로 바뀌었다. 양쪽 모두 CBF 개입은 없었다.

비상 기동을 고를 때는 CBF가 속도를 줄인 뒤 로봇이 실제로 어떻게 돌고 멈출지 계산한다. 바퀴가 가속할 수 있는 정도와 바닥을 밀 수 있는 힘에도 한계를 둔다. 기동 벡터 $r$와 시각·자세·명령이 일치하는 한 주기에는 $u=\alpha r,\ 0\le\alpha\le1$로 감속한다. 원래 목적함수의 가중행렬이 $Q$이고 기준 명령이 $u_0$이면 축소 문제의 가중치는 $r^\top Qr$, 목표는 $(r^\top Q u_0)/(r^\top Qr)$이다. 분모가 양수인 경우의 식이다. 제약행은 $Ar$로 바뀐다. 완화 비용과 정지 동작은 남는다. 후보 평가와 실제 필터가 받는 스캔·의미 정보가 다를 수 있다.

**바퀴의 움직임과 차체의 움직임이 달랐다.** 2.5 s 위상 시험에서 접촉 전 엔코더는 (0.200 m/s, −0.611 rad/s), 물리 차체는 (0.166 m/s, −0.174 rad/s)를 기록했다. 바퀴 목표 속도 $v\pm b\omega$만으로는 선회 여유를 과대평가했다. 기존 궤적과 가속 제한 궤적에 구동력 제한 궤적을 추가했다. 연속한 두 시점의 속도 변화에 다음 한계를 적용한다.

$$
M|\Delta v|+\frac{I}{b}|\Delta\omega|\le F\Delta t
$$

R8은 모델 파일에 명시된 값만 합친 질량 $M=1.036733$ kg, 관성모멘트 $I=0.667427$ kg·m², 바퀴 간격의 절반 $b=0.08$ m를 사용했다. 평면 정하중과 마찰계수 1을 가정해 $F=7.978$ N을 얻었다. 바퀴 가속 한계는 1 m/s², 적분 간격은 1 ms, 충돌 조회 간격은 최대 10 ms다. 동적 하중 이동, 횡미끄럼과 엔코더 오차가 남는다. 실차에서 식별한 계수는 없다.

<a id="ode-mass"></a>

#### Gazebo가 읽은 관성과 제동 예측에 넣은 관성

[모델 파일](src/disaster_recovery/models/turtlebot3_burger/model.sdf)의 SHA-256은 저장소·R8·후속 후보에서 `8199858b`로 시작하고 전체가 일치했다. 개발 시험 4회와 아래 기동 5회의 월드에 들어간 링크와 관성 정보도 대조했다. 위 식에 넣은 값을 구한 `geometry.py`는 관성 정보 `inertial`이 적힌 부품 6개의 값만 더했다. 별도 `math/geometry/load5`에서 물리 엔진 ODE를 초기화해 읽은 값은 달랐다. `base_footprint`·`imu_link`·`camera_link`에도 각각 1 kg과 수직축 관성 1 kg·m²가 있었다.

각 부품의 질량을 $m_i$, 중심의 가로·세로 좌표를 $(x_i,y_i)$라 하자. 로봇과 같은 방향으로 축을 맞춘 뒤 부품 중심에서 구한 수직축 관성이 $J_{zz,i}$다. 중심들이 떨어진 만큼을 더해야 로봇 기준축의 관성을 얻는다. 뒷바퀴 지지점까지의 거리 $L=0.081$ m, 중력가속도 $g=9.8$ m/s²를 적용했다.

$$
M=\sum_i m_i,\quad I=\sum_i[J_{zz,i}+m_i(x_i^2+y_i^2)],\quad
F=g\left(M+\frac{\sum_i m_i x_i}{L}\right)
$$

|가정|질량(kg)|관성(kg·m²)|구동력 한도(N)|각가속도 한도 $bF/I$ (rad/s²)|
|-|-:|-:|-:|-:|
|R8 예측의 명시값|1.036733|0.667427|7.978|0.9563|
|ODE가 읽은 9개 링크|4.036733|3.667427|37.378|0.8153|
|대조용 3개에 각 0.125 kg·0.0001 kg·m² 지정|1.411733|0.667727|11.653|1.3961|

**기록과의 차이.** `evac/offline.jsonl`의 기동 5개를 모두 대조했다. 0부터 세어 499번째인 물리 기록에서 시작했다. 처음 닿기 직전, 정지 시각, 기록 끝 중 먼저 오는 데서 잘랐다. 처음 방향은 $\pi$ rad다. 100 ms 명령마다 좌우 바퀴의 속도 변화를 1 ms 간격으로 제한했다. 마찰을 고려한 두 열은 위 부등식 안에서 병진·회전 속도 오차의 제곱에 각각 $M,I$를 곱한 합을 최소화했다. MATLAB에서 좌우 충격량 대신 속도 변화로 직접 풀었다. 각 칸은 **위치(mm) / 방향(°)의 제곱평균제곱근 오차**다.

|기동|구간(ms)|바퀴 속도만 적분|R8의 계수|ODE의 계수|
|-|-:|-:|-:|-:|
|전진 2.4|2,200|35.964/14.062|19.640/0.543|17.243/1.337|
|전진 2.5|982|12.572/8.105|1.842/0.489|3.139/0.605|
|후진 2.3|1,800|12.164/6.878|5.241/0.570|6.336/1.471|
|후진 5.6|1,700|11.401/5.956|4.447/0.574|5.426/0.937|
|전진 2.5 곡률만 적용|2,100|5.931/2.887|4.435/0.206|4.436/0.086|

R8의 계수를 ODE 값에 맞추자 위치 오차는 첫 번째 기동에서만 줄었다. 방향 오차는 마지막 기동에서만 줄었다. 구동력은 평면 정하중 가정으로 계산했다. 실제 바퀴 접촉력, 옆 미끄러짐, 초기 기울기는 이 식만으로 알 수 없다. 같은 명령의 예측을 비교했으므로 제어기를 바꾼 뒤의 접촉이나 복귀 성적은 미검증이다.

#### 평가 장치 자체에서 발견한 오류

- 2.4 s 위상에서 시험기가 엔코더의 `x < 4.62 m`를 보고 외부 정지를 명령했다. 그때 엔코더는 4.591 m, 차체는 4.660 m였다. 평가선이 전진 제어에 영향을 주지 않게 분리했다. 이미 진행 중인 물리 단계에 명령이 섞이지 않도록 관측을 마친 뒤 다음 단계에 명령을 적용했다.
- 비동기 파일럿은 15개 환경에 Baseline과 Phase 4를 각각 배정했다. 원래 배정 30건 중 Tunnel의 준비 문제로 28건을 평가했다. Baseline은 도착 7/14, 물리 무접촉 복귀 3/14, 기존 복합 성공 0/14, 명령 시각 검사 통과 10/14였다. Phase 4는 각각 13/14, 13/14, 13/14, 14/14였다. **대응 조건을 만족한 쌍은 0/14였다.** 단절 위치가 0.147–1.173 m 달랐다. Tunnel 보완 2건도 위치 차이 0.243 m로 비교에서 제외했다.
- 이 파일럿의 Crossfire 15127에서 Phase 4는 250.2 s에 시간 초과로 끝났다. 동적 접촉 4건과 바닥 접촉 2,755건이 기록됐다. 아래 동기식 시험에서는 같은 시드로 다른 궤적을 얻었다. 시드만으로 두 기록을 하나의 전후 비교로 합칠 수 없다.

원자료는 R7·R8의 `gazebo_val`, R8의 `r8_takeover/closure/runs.json`, `repair/sweep_final.json`, `runtime/observations.json`, `repro/pilot_01` 및 `evac_validation`에 보관했다. 이 절의 경로는 별도 연구 작업 공간 기준이다.

<a id="r8-validation"></a>

### 7.5 Stage 6-R8 개발 시험과 후속 검증 (2026-12-15–16)

**비교의 단위는 같은 탐사를 마친 두 전략의 한 쌍이다.** 아래는 `CANDIDATE.sha256`의 SHA-256 앞 12자리로 식별한 `e6da72cf71d3`의 개발 시험이다. 55개 항목을 고정했다. 이 값은 Git 커밋 번호와 구별한다. `16875ff5`는 그중 횡단 스케줄러 파일의 해시 앞부분이다.

- 시험기가 공통으로 쓸 탐사 명령을 한 번 기록한다. 전략마다 Gazebo 환경을 새로 만들고 같은 명령을 재생한다. 물리 시각, 전달한 관측, 엔코더, 경유점, 단절 직전까지의 차체·장애물 상태를 대조한다. 전략 고유의 내부 상태는 각자 만든다. 두 쌍에서 단절 전 물리 기록이 각각 80,801단계와 72,701단계 일치했다. 단절 뒤에는 두 전략이 스스로 선택한 경로를 평가한다.
- 물리 계산은 1 ms 간격이다. Crossfire에서는 단절 1 ms 뒤 장애물 2개가 움직이기 시작했다. 공통 복귀 구간의 장애물 기록 차이는 House 0/91,600단계, Crossfire 0/55,500단계였다. House에는 이동 장애물이 없다. 평가용 실제 위치는 복귀 제어기에 입력하지 않았다.
- Gazebo의 물리 엔진인 ODE가 접촉을 기록한다. 대상과 접촉 유형이 같으면 중간에 2스텝 이하의 공백이 있어도 한 사건으로 센다. 정상적인 바퀴 지지는 제외한다. 근접은 같은 대상과 0.05 m 미만으로 가까워졌으나 접촉하지 않은 구간이다. 엄격 복귀에는 기한 내 완료, 중단 없음, 출발점으로부터 평면 오차 0.25 m 이하, 물리 접촉 0건이 모두 필요하다. 최종 방향과 도킹은 이 판정에 포함하지 않는다.

|환경과 개발 시드|전략|평가 경과|출발점 거리(추정)|출발점 거리(물리 좌표)|접촉/근접|최소 간격|엄격 복귀|
|-|-|-:|-:|-:|-:|-:|-|
|House 5127|Baseline|124.4 s|0.089 m|0.092 m|0/2|8.68 mm|성공|
|House 5127|Phase 4|91.6 s|0.095 m|0.105 m|0/0|82.54 mm|성공|
|Crossfire 15127|Baseline|87.8 s|0.093 m|6.891 m|1,025/4|0 mm|실패|
|Crossfire 15127|Phase 4|55.5 s|0.091 m|0.099 m|0/0|77.44 mm|성공|

표 순서대로 출발 방향에 대한 물리 요각 차이는 +6.39°, +6.78°, −96.04°, +6.37°였다. **완료 신호가 나온 4건 중 1건은 물리적으로 복귀하지 못했다.** Crossfire Baseline의 첫 접촉은 잔해 2와 일어났다. 단절 후 27.885 s부터 시작하는 물리 구간의 끝인 27.886 s에 기록됐다. 접촉 시간의 합은 25.592 s다. 외부 미분류 88건과 차체·지면 937건은 한 시행 안의 사건이다. 환경당 한 쌍만 비교했으므로 우열을 추정할 수 없다.

**출발점까지의 거리와 추정 위치 자체의 오차.** 처음 위치를 $p_0$, 실제로 있는 곳을 $p$, 로봇이 자신이 있다고 생각한 곳을 $\hat p$라고 하자. 표의 두 거리는 각각 $\|\hat p-p_0\|_2$, $\|p-p_0\|_2$다. Crossfire Baseline의 종료 시 두 위치 사이 거리 $\|p-\hat p\|_2$는 6.800 m였다. 두 열의 단순 차와 다르다. 단절 시점부터 100 ms마다 조사한 879개 시점에서 최댓값은 83.0 s의 6.820 m였다. 같은 환경 Phase 4의 종료 시 두 위치 사이 거리는 0.00753 m였다.

추정한 거리를 $h$, 실제 거리를 $d$, 두 위치 사이의 거리를 $e$라 하자. 삼각형의 한 변은 다른 두 변의 차이보다 짧을 수 없고 합보다 길 수도 없다. 따라서 $\lvert h-e\rvert\le d\le h+e$다. 예를 들어 $h\le0.10$ m이면 $e\le0.15$ m에서 거리 조건을 만족하고 $e>0.35$ m에서 벗어난다. $h=0.10$ m, $e=0.20$ m이면 방향에 따라 $d$가 0.10 m도 0.30 m도 될 수 있다. 이 숫자는 식을 설명하는 예다. 출발점과 가까워도 오는 길에 부딪혔다면 실패다.

**12월 16일 사례 연구 검토본.** `academic_revision_20261215`의 01:26 KST 자료는 이 네 시행에서 단절 순간 4점과 이후 3,593점을 뽑았다. 단절 때 넘긴 위치와 제어기가 매 주기에 기록한 위치를 같은 시각의 물리 좌표 `pose_world`와 짝지었다.

01:49 KST의 후속 검토본도 본실험이 끝나기 전에 작성했다(`검증/status.json`의 01:33 기록은 `closed=false`). 글과 그림 배치는 바뀌었다. 논문 본문과 주 포스터의 수치는 그대로다. 학회 제출 전 자료다.

|환경·제어기|표본 수|종료 시 $e$(m)|최대 $e$(m)|최대 시각(s)|
|-|-:|-:|-:|-:|
|House Baseline|1,245|0.002904|0.029725|90.0|
|House Phase 4|917|0.010610|0.044720|20.4|
|Crossfire Baseline|879|6.800293|6.820332|83.0|
|Crossfire Phase 4|556|0.007528|0.036425|35.4|

Crossfire Baseline의 단절 후 81.3–87.8 s 구간에서 66점 모두 $h$는 0.25 m 이내였고 $d$는 그 밖이었다. 추정 거리의 최댓값은 0.243 m, 실제 거리의 최솟값은 6.891 m였다. 표에 있는 3,597점은 네 번의 주행에서 반복해서 읽은 값이다. 공식 비교에 시행을 추가하지 않았다.

**기존 포스터와 원고에서 궤적을 읽을 때.** 12월 15일 자료의 Crossfire 1,435점이 그림의 원자료다. 그림에서 눈금 간격과 세로축의 방향을 구한 뒤 실제로 기록한 점을 같은 자리에 놓았다.

- PPTX는 Baseline 69개, Phase 4 31개 선분으로 그렸다. 선분 끝에서 가장 가까운 표본까지는 모두 1 μm 미만이다. 반대로 기록한 점마다 가장 가까운 선을 찾으면 가장 멀리 떨어진 거리는 각각 7.254·7.746 mm다.
- DOCX의 `image7.png`에서 원표본을 찍을 자리와 같은 색 화소 사이의 최소 거리는 최대 19.351·18.389 px였다. 시작 위치를 나타내는 기호가 선을 가린 곳도 있다. 로봇이 얼마나 잘못 움직였는지는 이 화소 수로 알 수 없다.

**접촉과 차체 자세.** 차체가 기운 정도를 좌우 각도인 롤 $\phi$와 앞뒤 각도인 피치 $\theta$로 읽었다. `pose_world`에서 구한 $\cos\phi\cos\theta$가 음수면 차체의 위쪽이 아래를 향한다. MATLAB에서 쿼터니언으로 같은 회전을 적용해 확인했다.

- Crossfire Baseline에서 이 값이 음수인 단절 후 시각은 37.485–38.670 s, 53.154–55.554 s, 58.299–60.379 s였다. 1 ms 간격으로 기록한 값 중 각 구간의 처음과 끝을 포함해 5,668개다. 내적 최솟값은 59.307 s의 −0.541314였고 모델 원점 높이의 최댓값은 54.536 s의 0.16753 m였다. 나머지 세 기록에서는 내적이 계속 양수였다.
- 첫 접촉 기록에서 처음 음수가 되기까지 9.599 s가 지났다. 차체가 기울기 전에 이미 접촉이 있었다. 왜 위치 추정이 틀어졌는지는 시각만으로 알 수 없다. 이 분석은 원래 복귀 판정을 바꾸지 않는다.

**제어 시간이 달라지면 같은 초기 상태에서도 결과가 갈린다.** 3,593주기 중 제어 계산의 최대 실경과는 47.061 ms였고 100 ms를 넘긴 주기는 없었다. House Phase 4에서 A\* 내부 예산이 소진된 42.8, 45.3, 55.1 s에는 정지 명령을 냈다. 직전 후보 `064d5ce5dfbc`와 처음 427개 명령은 같았다. 42.8 s에 회전과 정지로 갈렸고 1 ms 뒤 물리 상태가 달라졌다. 99.2 s에서 91.6 s로 줄어든 시간을 스케줄러 교정의 효과로 단정할 수 없다. 동기식 시험은 계산 중 시뮬레이션 시계를 멈춘다.

#### 비상 기동을 따로 검사한 이유

네 건의 전체 복귀에서 일반 횡단 `DASH`는 있었지만 전진 탈출 `DASH_EVAC`과 후진 회피 `RETREAT`는 선택되지 않았다. 별도 시험은 합성 추적 입력과 엔코더, CBF를 사용했다. 전진 시험의 속도 하한은 −0.10 m/s, 후진 시험은 −0.06 m/s다.

Crossfire Phase 4의 555주기 가운데 `DASH`는 14.7–20.5 s에 59회, 34.5–40.1 s에 57회로 총 116회였다. 첫 횡단을 기다리는 `HOLD` 56회 동안 앞뒤로 움직이는 속도 명령은 모두 0이었다. 그중 28회는 제자리에서 돌라는 명령이었다. 두 번째 횡단 직전에는 58회에 걸쳐 접근 방향을 맞췄다(`APPROACH_ALIGN`).

|동작과 시작 위상|물리 평가선 통과|최소 간격|접촉/근접|직전 동기식 기록과 일치한 물리 단계|
|-|-:|-:|-:|-:|
|`DASH_EVAC` 2.4 s|2.384 s|9.75 mm|0/1|4,000/4,000|
|`DASH_EVAC` 2.5 s|2.283 s|7.44 mm|0/1|4,000/4,000|
|`RETREAT` 5.6 s|4.163 s|20.57 mm|0/1|8,500/8,500|

기존 동작 재현은 3/3이다. 엔코더·명령 153행과 물리 기록 16,500단계가 일치했다. 동기화 전 기록은 시작 상태가 3건 모두 달랐다. 후진 시험에서 4.000 s에 엔코더는 5.42051 m, 차체는 5.41312 m였다. 정지 명령 뒤에도 차체가 움직여 **163 ms 뒤에** 5.42 m 선을 넘었다. 정확히 멈췄다는 근거로 쓸 수 없다.

별도의 합성 시험은 두 기동에 각각 67개 위상을 적용했다. 동작 선택·진행·간격을 함께 만족한 조건은 궤적 교정 전후 전진 6/67 → 12/67, 후진 32/67 → 34/67이었다. 이후 계산을 최적화해도 전진 55건, 후진 33건으로 **총 88/134건의 실패**가 남았다. 처음부터 로봇과 장애물의 모형이 겹친 경우도 포함한다. 실제 주행 실패율이나 물리적으로 회피할 수 없는 비율로 읽을 수 없다.

검산 자료는 `r8_takeover/gazebo_16875ff5/validation` 아래의 각 `result.json`, `decisions.jsonl`, `timings.jsonl`, `physics.jsonl`, `review.json`, `active/kinematics.json`이다. 이 시험의 `matched_crossfire.png`와 `matched_crossfire.mp4`도 그곳에 있다. §3의 영상은 이전 Phase 4 기록이다.

<a id="parallel-gazebo"></a>

#### 배속과 병렬 실행이 결과를 바꾸는지 확인한 별도 시험

2026-12-16의 `gazebo_rtf_20261216_001832`는 R8 개발용 사본으로 Crossfire 15127의 Baseline과 House 5127의 Phase 4를 반복한 연구다. 처음에는 19묶음 144회에서 탐사 중 2–10 s만 비교했다. 아래 완주 40회에는 이 탐사를 세지 않았다. 한 설정의 두 블록에서 환경별 평균에 같은 가중치를 줬다.

|작업자 수 × 목표 배속|총 실경과(s)|합산 RTF|계측 일치/배정|사양 해시까지 일치|복귀 중 목표 시간 초과/전송|A\* 시간 초과 정지|
|-|-:|-:|-:|-:|-:|-:|
|1 × 1|821.46|0.82|4/4|4|0/3,653|5|
|4 × 4|283.93|4.75|4/8|0|535/7,327|5|
|10 × 8|373.59|9.11|11/20|0|3,217/18,655|14|
|4 × 1|489.56|2.78|4/8|4|0/7,472|8|

- 합산 실시간 계수(RTF)는 시뮬레이션 2 s부터 판정까지 누적한 시간을 시작·종료 비용을 포함한 실경과로 나눈 값이다. 물리 엔진은 6,864,700번 진행했다. 제어 계산 68,047회와 전송 340,035회에서 100 ms를 넘긴 경우는 모두 0회였다. 표의 목표 시간은 100 ms를 목표 배속으로 나눈 값이다. 종료 시 전송하지 않는 마지막 주기는 뺐다.
- **계측 일치는 복귀 성공률과 다르다.** Crossfire 20회는 모두 물리 오차 6.891 m, 접촉 1,025건의 실패를 재현했다. 배속 설정 `real_time_update_rate`가 실험 사양의 식별값 `spec_sha256`을 바꾼다. 계측 비교만 그 차이를 허용했다.
- 기준 House도 91.2 s와 98.9 s로 달랐다. 단절 뒤 43.9 s에 A\*가 38.676 ms를 쓴 쪽은 정지했고, 34.160 ms를 쓴 쪽은 추종했다. 1 × 1 이외의 세 설정에서 복귀 시간 ±1 s와 종말 오차 ±0.01 m의 동등성 조건을 함께 통과한 경우는 없었다. 두 단측검정(TOST)으로 표의 마지막 세 설정을 비교했다. 시간과 오차의 p값은 차례로 0.4177·0.3316, 0.8731·0.0865, 0.8802·0.0341이다. 블록이 둘뿐이고 기준도 허용폭을 넘었다. 이 처리량으로 750슬롯의 소요 시간을 정할 수 없다.

같은 날 01:17 KST에 시작한 후속 연구 `gazebo_rtf_20261216_011702`는 원래의 1 ms 물리 계산을 유지하고 20 ms마다 외부에서 진행 속도를 제한했다. 원본(W)은 정해진 시간이 지나면 길 찾기를 멈춘다. 후보(D)는 격자 칸을 몇 번 펼쳐 봤는지로 탐색을 제한한다. D는 한 번에 최대 60,000칸까지 확장한다. 마친 40회에서 시계·명령·접촉 기록을 맞춰 봤다.

- House Phase 4에서 W는 두 번 다 A\* 시간 초과로 한 번씩 멈췄다. 복귀 시간은 96.4 s와 91.6 s였다. D는 1×1·4×4·10×8(작업자 수 × 목표 배속)에서 각각 2·4·10회 모두 96.2 s였다. 모든 결정 기록과 복귀 중 움직임의 해시가 같았다. 탐색 내부 기한을 넘긴 주기는 각각 1·5·8회였다. D는 그 기한에 맞춰 멈추지 않는다.
- Crossfire Baseline 18회는 모두 87.8 s·접촉 1,025건으로 실패했다. Crossfire Phase 4의 W·D 단독 4회는 55.5 s·무접촉으로 통과했다. 전체 제어 66,034회와 전송 329,970회에서 100 ms 초과는 없었다. **반복성·탐색 기한·복귀 성공은 서로 다른 판정이다.**

자료는 `PROTOCOL.md`·`ADDENDUM.md`·`DIAGNOSTIC.md`, 배치별 `meter.csv`, `timings.jsonl`, `physics.jsonl`과 `summary.json`에 있다.

<a id="r8-pi"></a>

### 7.6 Raspberry Pi 4B에서 탐색과 비상 기동을 함께 실행한 비용

**무엇을 쟀는가.** 이전 재생에서는 거리 360개가 모두 무한대인 입력이 통로 지도를 지워 버렸다. 경로를 새로 찾은 직후 비상 기동까지 계산하는 데 얼마나 걸리는지 알 수 없었다. 후속 시험에서는 엔코더 이력 4개, 통로를 반영한 합성 스캔 5 Hz, 합성 추적 상태를 이용해 10 Hz로 제어기를 호출했다. Pi의 Python 3.10.12, NumPy 1.26.4, ONNX Runtime 1.19.2 환경이다. 실제 A\*는 길이 2셀 이상의 경로를 반환해야 탐색으로 셌다. 스캔 콜백과 실시간 탐지·추적, ROS 전달, 모터 구동은 측정에서 제외했다.

첫 최적화는 비어 있음이 확인된 격자의 중복 조회와 이미 요구 속도를 따르는 구간의 중복 투영을 줄였다. 35 ms 대기를 추가한 고정 경로 시험은 여전히 20/20주기에서 100 ms를 넘었다. 그래서 구동력 한계를 적용할 때 같은 계수와 절댓값을 여러 번 계산하던 부분을 고쳤다. 아래는 이 두 번째 수정 전후다. 시간 단위는 ms이며 p95는 표본을 정렬한 뒤 95%에 해당하는 순위를 올림해 구했다.

|장치와 측정 조건|버전별 주기 수|중앙값 전→후|p95 전→후|최대 전→후|100 ms 초과 전→후|
|-|-:|-:|-:|-:|-:|
|Pi 전체 이력|149|28.032→27.967|74.353→69.073|82.956→76.621|0→0|
|그중 Pi 탐색 직후 비상 기동|57|62.783→58.778|77.832→71.693|82.956→76.621|0→0|
|같은 57주기를 x86에서 실행|57|27.579→26.393|32.473→30.388|34.328→37.238|0→0|
|Pi 실행 순서 교차, 탐색 직후 비상 기동|136|68.034→63.981|82.014→75.333|85.147→77.299|0→0|
|Pi 고정 경로, 35 ms 대기, 같은 프로세스에서 순서 교차|20|103.657→95.665|105.534→97.466|105.744→99.209|20→0|

- 149주기에는 전진 탈출 41회, 후진 회피 16회, 대기 25회, 비활성 29회, 스케줄러 미호출 38회가 포함된다. 57주기는 이 중 일부다. 교차 대조 136쌍 중 133쌍에서 빨라졌고 3쌍에서 느려졌다. 같은 이력에서 이어진 주기들을 독립된 복귀 시행으로 셀 수 없다.
- 고정 경로에 35 ms를 더한 시험의 최소 여유는 0.791 ms였다. 실제 탐색에 이 지연을 더한 조건은 시험하지 않았다. 명령 계산 기한 100 ms와 이전 명령의 만료 기준 200 ms는 서로 다른 검사다. 관측한 최대값으로 최악 실행 시간을 보장할 수 없다.
- 같은 장치에서는 수정 전후의 명령이 각각 149/149 같았다. Pi와 x86을 비교하면 모드는 149/149, 비상 명령은 57/57 같았다. 전체 명령은 125/149만 같았다. 24건의 차이는 모두 비활성 구간이었다. 최대 절대 차이는 선속도 $2.24\times10^{-8}$ m/s, 각속도 $7.46\times10^{-8}$ rad/s 미만이었다. 첫 차이는 같은 입력에 대한 ONNX 출력에서 나타났다. 출력 차이가 작아도 비트 단위 재현 조건은 실패다.

`r8_takeover/pi_concurrent`의 `pi_full_initial.jsonl`, `pi_full_reuse.jsonl`, `x86_full_reuse.jsonl`, `pi_paired_reuse.jsonl`, `pi_paired_stress.jsonl`, `sweep.jsonl`을 기준으로 구분했다. §2의 단일 모델 추론, §7.9의 독립 필터 측정과 표본이 겹치지 않는 별도 시험이다. 각 표의 백분위수를 합산해 전체 지연을 산출할 수 없다.

<a id="r8-protocol"></a>

### 7.7 내부 프로토콜을 고정한 750슬롯 본실험

**상태가 바뀐 순서.** `STAGE6_R8_REPORT.md`의 초기 종합 실패와 후속 동결 보류는 각 검토 시점의 기록이다. 2026-12-15 21:03 KST에는 외부 등록을 조건으로 승인했다. 21:10의 `AMENDMENT.md`에서 연구자가 그 조건을 내부 프로토콜 고정으로 바꾸고 실행을 승인했다. 21:12의 `locked.json`, `START.json`과 `events.jsonl`에서 고정 및 첫 탐사 준비 착수를 확인할 수 있다. **외부 사전등록은 하지 않았다.** 이 변경으로 이전 실패가 해소되거나 실차 배포가 승인된 것은 아니다.

한 환경에서 한 시드를 사용해 한 전략을 평가할 자리를 슬롯이라고 한다. 15개 환경에 10묶음씩, 서로 다른 시드 150개를 배정했다. 묶음마다 채점하지 않는 탐사 준비 1회와 5개 전략의 복귀를 배정했다. 따라서 준비 최대 150회와 복귀 750슬롯으로 나뉜다. 준비가 실패하면 해당 묶음의 5개 슬롯은 결측으로 남긴다. 자동 재시도나 대체는 하지 않는다. 검토한 이력에서 시드 중복을 발견하지 못했지만 기록에 없는 사용 여부까지 확인할 수는 없다.

|전략|시험기가 확인하는 구성|분석 용도|
|-|-|-|
|Baseline|`recovery_td3.onnx`, TD3, 지역 계획기 없음|주 비교의 기준|
|Phase 1|기하 기반 지역 계획, 학습 모델 없음|기술 통계|
|Phase 2-B|`sim_policy_student.onnx`, 1채널|기술 통계|
|Phase 3|`sim_policy_student_semantic_v3.onnx`, 3채널, 의미 정보 설정 활성|기술 통계|
|Phase 4|`sim_policy_student_phase4.onnx`, 4채널, 동적 추적, 기존 Soft CBF, `cbf_v_min=-0.06` m/s|Baseline과 주 비교|

동기식 Gazebo에서 초기화 후 기준 시각은 2 s, 엔코더 주기는 20 ms, 제어는 100 ms, 스캔은 200 ms다. Maze 계열과 Gauntlet은 초기화, Crossfire는 통신 단절을 운동 시각의 기준으로 삼는다. 전략별 모델 해시와 실제 로딩 설정을 확인한다. 의미 정보 설정을 켜는 것과 카메라로 대상을 검출하는 것은 다르다. 온보드 YOLO, Robust CBF, 도킹, 실기 통신 지연과 미관측 환경에 대한 일반화는 이번 비교 범위 밖이다.

통신을 끊은 시각을 $B$, 처음 종료 조건을 만족한 시각을 $E$라고 한다. 단절 직후부터 종료 시각까지인 $(B,E]$만 채점한다. 기록을 마무리하는 200 ms는 제외한다. 탐사 거리 $L$을 m로 측정한 경우 복귀 기한은 $\max(T_{\mathrm{env}},16L)$초다. 환경별 기본 기한을 $T_{\mathrm{env}}$로 쓴다. §7.5의 엄격 복귀 조건을 적용한다. 관측이 유효한 시간 초과나 접촉은 실패다. 자료가 없거나 평가가 무효인 경우는 결측이다. 각 전략의 배정 수, 시도 수, 무효·누락 사유를 따로 센다.

**사전에 정한 분석.** 주 비교에서는 같은 묶음에 속한 Phase 4와 Baseline이 각각 엄격 복귀에 성공했는지 비교한다. Phase 4만 성공한 수에서 Baseline만 성공한 수를 뺀 값을 $S$, 유효한 쌍을 만들 수 없는 묶음 수를 $U$라 둔다. 나머지 세 전략의 결과는 주 비교 쌍의 유효성을 결정하지 않는다.

$$
\Delta \in \left[\frac{S-U}{150},\frac{S+U}{150}\right]
$$

- $U>0$이면 범위만 보고하고 점추정과 검정을 보류한다. $U=0$이면 차이는 $S/150$이다.
- 묶음이 독립일 때만 95% Hoeffding 구간을 $[-1,1]$로 제한해 사용한다. 반폭은 $\sqrt{2\ln(2/0.05)/150}$, 약 22.18%p다. 두 전략 중 한쪽만 성공한 쌍이 있고 그 방향이 귀무가설 아래 독립·대칭일 때만 양측 정확 McNemar 검정을 유의수준 0.05에서 한 번 시행한다.
- 두 작업자의 부하나 실행 순서에 따른 의존이 의심되면 기술 통계로 한정한다. 개발 시드, 추가 진단, 파일럿, 합성 비상 기동과 Pi 재생 자료를 본표에 더하지 않는다. 이 설계로 비교할 수 있는 것은 두 전략의 전체 구성이다.

기준 자료는 `r8_takeover/prereg_e6da72cf71d3`의 `allocation.csv`와 `registration.json`, `conditional_e6da72cf71d3/decision.json` 및 `benchmark_e6da72cf71d3`의 변경·고정·실행 기록이다. 후보 목록은 `e6da72cf71d3`, 등록 명세는 `b26bcc11741d`, 코드·설정·입력 등 238개 항목을 담은 `LOCK.sha256`은 `4462cdbc06c6`으로 시작한다. 이 세 값은 각 파일의 SHA-256 앞부분이다. 실행 기록은 어떤 시험이 시작되고 끝났는지 알려 준다. 결과를 사용할 수 있는지는 별도로 확인한다. 전체 배정과 대조하기 전에는 중간 성적을 제시하지 않는다.

**2026-12-16 01:30 KST의 진행 기록.** `events.jsonl`의 첫 432행을 대조했다. 준비 34회가 모두 끝났다. 복귀는 166슬롯을 시작했고 그중 164슬롯에 종료 기록이 남았다. 나머지 2슬롯은 진행 중이었다. 종료 코드가 0이어도 계측 유효성·복귀 성공·무접촉 여부는 각각 따로 판정해야 한다.

**02:15 KST까지 누적 528행**에서 준비 42회 중 41회, 복귀 202슬롯 중 201슬롯에 종료 기록이 있었다. 이 수는 실행을 시작하고 끝낸 기록만 센 값이다.

<a id="yolo-audit"></a>

### 7.8 온보드 YOLO26n의 실제 모델, 단절 전환과 Pi 동시 부하

#### 어떤 코드를 어떤 모델로 실행했는가

[실차 launch][r27]를 직접 부르면 `enable_onboard_yolo=false`이고 [설정 파일][r14]의 `model_dir`은 비어 있다. [Pi 시작 스크립트](scripts/rpi/start_all.sh)는 `--no-onboard-yolo`, `--onboard-yolo [DIR]`, `ONBOARD_YOLO_MODEL_DIR`, `$HOME/models/v3_last_ncnn_model` 자동 탐색 순으로 선택한다. `--baseline`에서는 인자를 넘기지 않는다. 폴더가 있으면 스크립트가 노드를 켤 수 있다. 모델을 실제로 읽고 추론했는지는 실행 기록에서 따로 확인해야 한다.

- 12월 15일 Pi에서 `v3_last_ncnn_model`이라는 이름의 폴더가 가리킨 모델은 의자·배낭을 추가한 <strong>v5 `best.pt`</strong>였다. NCNN 가중치 파일의 SHA-256은 `880634b4`로 시작한다. 대조용 v3 `last.pt` 백업은 `cfdac091`이다. 두 모델의 `param` 해시는 같아서 파일명이나 구조만으로 버전을 구별할 수 없다.
- Pi 기존 설치본의 YOLO 노드·런타임·복귀 제어기 해시 앞부분은 각각 `76ea2fea`, `cfe6d1fc`, `28c97597`이었다. 임시 R8은 `19ffa2c5`, `d69aabdd`, `2f19bdf0`이었다. 아래는 Raspberry Pi 4B Rev 1.4에서 임시 R8을 실행한 결과다. 장치의 운영 설치본은 그대로 두었다.
- FP32, CPU 2스레드, Vulkan 비활성, 입력 416에서 640×480 JPEG를 270° 회전했다. 로드 255.871 ms, 준비 추론 246.181 ms는 각각 한 번 측정했다. 영상 40/40장의 원 출력 6×3,549를 3,549×6으로 정리했고 모든 값이 유한했다. 빈 경로, 명세 누락, 잘못된 입력 크기 640, 가중치 해시 불일치의 네 대조군에서는 모두 `DISABLED`였다.
- 예전 시험 발행기는 영상의 촬영 시각을 0으로 보냈다. 이 조건으로 다시 실행하자 과거의 11건이 모두 실패했다. R8은 413/413장을 작업자 진입 전에 거부했다. 시험용 사본에서 영상에 유효한 시각만 넣자 8건 통과·11건 실패가 19건 통과로 바뀌었다. 패키지 전체의 과거 967건 통과·53건 실패와 감사 사본의 1,065건 통과·57건 실패는 그대로 남는다. 시험 범위가 다르며 별도 감사 검증 30건과도 합산하지 않는다.

#### 같은 녹화 자료에서 본 검출과 거리

G4는 거리와 방향을 알고 있는 장면이다. 장면마다 10장을 골랐고 처음 1장은 이전 자세 정보가 없어 제외했다. 표의 R8 검출 수에는 점수가 낮아 기존 추적을 도울 수만 있는 후보도 들어 있다. 점수가 0.30 이상이면 강한 검출로 센다. 거리 오차는 기준 거리 대비 중앙값의 차이를 백분율로 표시했다.

|대상과 기준 거리|v5 검출 (강한 검출)|v5 중앙값·오차|v3 last 검출 (강한 검출)|v3 중앙값·오차|
|-|-:|-:|-:|-:|
|종이상자 1.214 m|0/9 (0)|산출 불가|9/9 (5)|1.1364 m·−6.39%|
|감긴 멀티탭 1.214 m|9/9 (7)|1.1547 m·−4.88%|9/9 (9)|1.1597 m·−4.47%|
|사람 1.214 m|9/9 (9)|1.1345 m·−6.55%|9/9 (9)|1.1162 m·−8.06%|
|사람 1.821 m|9/9 (9)|1.6948 m·−6.93%|9/9 (9)|1.8077 m·−0.73%|

`g4-obj-121cm`의 상자 최고 점수는 v5 약 0.0357, v3 약 0.4403이다. v5는 투영·추적 이전에 보조 문턱도 넘지 못했다. R8은 낮은 장애물의 점수가 0.22 초과 0.30 미만이면 최근 강한 관측과 연결할 때만 쓴다. 점수가 낮은 상자도 화면 끝에서 잘리지 않았다면 이전에 본 물체인지 확인한다. 마지막 강한 관측에서 0.8 s 이내이고 추적하던 위치에서 0.12 m 이내여야 한다. 약한 후보만으로 위치를 새로 만들거나 수명 5.0 s를 갱신하지 않는다. 제어용 트랙에는 잘리지 않은 강한 관측 2회 이상과 보조 관측을 포함한 총 3회 이상이 필요하다. 마지막으로 반영한 상자가 잘린 상태여도 제어용으로 발행하지 않는다. §2.6의 과거 v3 상자 <strong>5/9, −6.46%</strong>와 이번 <strong>9/9 중 강한 관측 5장, −6.39%</strong>의 집계 조건이 다르다. G5 빈 복도 91장 중 83장을 처리했고 두 모델 모두 검출 프레임은 3장, 발행 트랙은 0개였다.

**영상 디코딩의 영향.** 같은 현장 영상에서 점수 0.30을 기준으로 확인했다. x86에서 직접 디코딩했을 때 배낭 52/55장, 의자 24/31장에서 검출했다. Pi에서 직접 디코딩하면 53/55장, 27/31장이었다. 두 디코더가 만든 BGR 픽셀 배열의 해시는 86장 모두 달랐다. x86의 BGR 배열이나 같은 전처리 텐서를 Pi에 주면 52/55장, 24/31장으로 맞았다. 이 구간의 검출 빈도와 과거 평가의 mAP50(v5 best 0.7901, v3 best 0.7942)은 서로 다른 지표다. 이번 감사에서 AP를 다시 산출하지 않았다.

#### 단절 전환과 의미 정보 전달

실제 R8 YOLO와 영상 송신 게이트를 한 프로세스에, 구독 노드와 복귀 콜백을 다른 프로세스에 두었다. Pi 내부 ROS 2 통신과 기록 JPEG, 정지 자세의 좌표 변환, 고정된 주행거리계 입력과 빈 스캔을 사용했다. 구동 명령은 메모리에만 기록했다.

- 마지막 heartbeat 이후 YOLO가 활성화된 시점은 3.029 s, 복귀 제어기가 비상 정지를 판단한 시점은 3.057 s, 첫 캐시 갱신은 5.826 s였다. 검출기가 켜진 뒤에도 복귀 제어기가 첫 물체 정보를 얻기까지 약 2.80 s가 더 걸렸다. 통신 재개 후 각각의 첫 수신을 기준으로 원격 조종 복귀는 1.363 s, YOLO 대기 전환은 2.119 s였다.
- 송수신 41개 메시지의 내용과 순서는 같았다. 물체 항목 48개 중 27개를 갱신했다. 296주기에서 명령 기한 위반과 만료는 각각 0회였다. 복구가 끝난 별도 기록을 포함한 14건에는 안정적인 heartbeat 수신 재개 뒤 새 발행이 없었다. 이전에 보낸 메시지 1건이 늦게 도착했다.
- Ch1은 낮은 물체, Ch2는 사람 등의 위험 구역이다. 296주기에서 격자 생성에 들어간 주기는 각각 6·0회, CBF에는 65·157회, ONNX 입력에서 해당 채널이 양수였던 주기는 7·26회였다. 이 횟수는 검출률이 아니다.
- 24조건 대조에서 멀티탭 반경은 0.22 m, 사람 반경은 0.55 m였다. R8 기본 `enable_semantic_astar_cost=false`에서도 Ch1은 금지 셀 223개를 만들어 경로를 바꿨다. Ch2는 기본 CBF와 RL에 전달됐고 A\*의 추가 비용은 0이었다. 비용 옵션을 켠 대조에서 최대 17.774가 추가돼 경로가 바뀌었다. 두 클래스 모두 CBF 제약 2행을 만들었다. 사람 검출을 가스 측정으로 해석하지 않는다.

#### 복귀 계산과 추론이 겹칠 때의 100 ms 기한

Pi에서 복귀 단독·YOLO 단독·동시 실행의 순서를 바꿔 3개 블록을 측정했다. 각 실행은 81.1 s다. 복귀에는 기존 Gazebo 기록 811주기, YOLO에는 G4 JPEG 40장을 순환해 썼다. 영상 메시지를 15 Hz로 보내고 원본 프레임은 2.5 Hz로 교체했다. 두 기록을 얻은 장소와 시간이 다르다. 같은 Pi에서 두 작업을 실행하되 이 시험에서는 검출 결과를 복귀 제어기에 보내지 않았다. 위의 전달 시험과 목적이 다르다. 표의 백분위수는 조건별 전체 표본에서 선형 보간했다.

|구간|조건|표본|중앙값 ms|p95 ms|p99 ms|최대 ms|
|-|-|-:|-:|-:|-:|-:|
|검출 전처리·추론·후처리|YOLO 단독|490|207.27|220.08|223.09|243.15|
|같은 구간|동시|496|220.88|263.62|276.10|284.79|
|제어 진입부터 반환|복귀 단독|2,433|26.38|45.19|54.31|59.85|
|같은 구간|동시|2,433|29.08|70.63|88.63|110.84|
|예정 시각부터 반환|복귀 단독|2,433|29.65|49.79|58.72|64.44|
|같은 구간|동시|2,433|31.73|76.75|95.81|117.53|

- **복귀 단독**에서 내부 100 ms 기한 위반은 0/2,433회였다. **동시 실행**에서는 4/2,433회였고 모두 정지 명령으로 바뀌었다. 예정 시각부터 반환까지 100 ms를 초과한 주기는 13개였다. 그중 늦게 기록된 0이 아닌 명령은 8개다. 다른 1개는 명령 기록이 99.943 ms, 반환이 100.012 ms였다. 200 ms 만료 정지는 양쪽 0회였다.
- 각 블록의 명령이 있는 779주기 중 속도 쌍이 달랐던 횟수는 56·225·315회로 총 596회였다. 첫 차이는 매번 기한 위반으로 0을 낸 주기였다. 미세한 수치 차이도 세었으므로 이 수는 서로 다른 경로나 충돌의 수를 의미하지 않는다.
- **별도 횡단 부하**에서는 §7.6의 149주기 이력을 조건별로 두 번씩 재생했다. 복귀 단독은 0/298회, 동시는 23/298회 기한을 위반했다. 동시 실행 중 A\* 탐색과 비상 기동을 함께 수행한 114주기에서 19건이 발생했다. 최대 제어 시간은 131.84 ms였다. 앞 표의 811주기 기록에는 이 스케줄러 호출이 없었다.
- 동시 조건에서 작업 CPU 합은 코어 1개를 100%로 볼 때 152.90%, 최대 상주 메모리 합은 404.21 MiB, 최고 온도는 67.68 °C였다. 실시간 카메라 인코딩, 실제 무선망 단절, 장기 열평형, 모터와 실물 폐루프는 미검증이다.

근거는 `yolo_r8_audit_20261215_2040`의 `report/AUDIT_KO.md`, `gates.csv`, `test_matrix.csv`, `control.csv`, `paired_commands.csv`, `crossing.csv` 및 `raw/`의 실행별 JSONL이다. 최초 통합 계측 실패와 예비 120주기는 위 주 측정에서 분리했다.

<a id="robust-cbf"></a>

### 7.9 Robust CBF의 조건, 오프라인 원형과 R8 기록 대조

#### 기존 필터를 다시 검토한 이유

§2.2의 Soft CBF는 제약 위반량의 제곱에 비용을 부과한다. 계산이 정확히 끝나도 일부 제약을 어긴 명령이 선택될 수 있다. 여러 측정점을 한 칸으로 묶고 한 점만 검사하면 다른 점과의 간격은 알 수 없다. 12월 15일 설계 연구는 R7 파일 17개를 고정했다. 같은 칸의 두 점을 둔 이상 운동 예에서 대표점은 조건을 통과했지만, 100 ms 뒤 생략한 점은 보호 경계 안으로 4.368 mm 들어왔다.

R7은 가로세로 0.10 m인 칸마다 대표점을 고른다. 한 변을 25등분하거나 50등분해서 점을 찍은 뒤 보호 경계에 접근할 수 있는 점을 골랐다. `checks/design.json`의 속도 조합 25개로 같은 칸의 더 가까운 점은 통과하지만 생략할 수 있는 점은 침범하는 경우를 셌다. `raw/matlab/prior/voxels.csv`와 다시 대조했다.

|설정|25등분 반례/점·명령 쌍|50등분 반례/점·명령 쌍|최대 침범(mm), 25·50등분|
|-|-:|-:|-:|
|Real|6/10,925|164/46,525|1.168·4.368|
|Sim|44/14,875|299/61,825|5.917·7.709|

정면 한 점이 보호 경계에 있을 때 Real의 하드 속도 상한은 −0.0244275 m/s다. 같은 행의 Soft 해는 −0.0238134 m/s로 상한을 넘었다. 한 경우에는 점을 빼서 제약이 없다. 다른 경우에는 제약을 만들었어도 비용을 내고 위반할 수 있다. 두 결과 모두 수학적 반례다.

초기 R8 `feedback2`의 `DASH_EVAC` 기록도 다른 문제를 드러냈다. 아래 시간은 모의 세계에서 명령을 시작한 순간부터 센다. [후속 교정 시험][r5]과 조건을 섞지 않는다.

- 위상 2.4초에서 접촉은 0건이었다. 목표선은 x가 4.620 m 이하가 되어야 통과한다. 월드 좌표는 4.660013 m에서 끝났다. 정지를 지시할 때 엔코더와 월드의 x 차이는 62.303 mm였다.
- 위상 2.5초는 목표선을 통과했다. 동적 물체 접촉 1건과 차체·지면 접촉 86건을 기록했다. 동적 접촉은 982 ms와 983 ms 사이에 처음 관측됐다. 1,100 ms의 조향 반전과 1,500 ms의 `HOLD`가 모두 뒤에 온다.
- 지정한 조화 운동·속도·요율의 이상 모형에서 1.1초 뒤 중심거리 상한은 0.323549748 m였다. 원형 진단 기준 0.328 m를 계속 지킬 수 없는 조건이다. 진단용 원이 겹쳐도 실제 차체가 물체에 닿는지는 따로 확인해야 한다. 곡률을 제한한 별도 직진 진단에서는 목표선 통과와 무접촉을 함께 기록했다.

같은 위상에서 방향을 하나씩 바꿔 가며 그쪽으로 최대한 멀리 갈 때의 한계를 구했다. 양방향 이동을 허용한 이상 모형에서 처음부터 0.20 m/s를 허용하면 1.1 s 뒤 최대 중심거리는 약 0.319164 m다. 0에서 1 m/s²로 가속할 때는 0.303093 m, 1 ms 먼저 가속하면 0.303254 m다. `results/prior/support.json`·`bounds.csv`의 수치와 MATLAB 적분식 대조다. 원래 상한 0.323549748 m보다 모두 작다.

#### 명령이 유지되는 동안의 충분조건

센서와 구동기에 오차가 있어도 장애물과 얼마나 떨어져 있을지 보수적으로 계산하는 방법을 강건 제어장벽함수(Robust CBF)라고 한다. 전후 두 원에 **같은** 명령 $u=(v,\omega)$를 적용한다. 각 원과 장애물 쌍에 고정한 단위 방향 $\ell$을 택한다. 아래는 원형의 고정 상계식이다.

$$
\begin{aligned}
g &= \ell^\top(\hat p+s\hat e-\hat o)-\bar R-E_p-|s|c-E_o,\\
A &= -\ell^\top[\hat e,s\hat n],\qquad c=\min(E_\theta,2),\\
d &= \ell^\top\hat w+E_v+|s|E_\omega+D_p+E_w+G_R,\\
B &\ge \sup_{u\in U}(|v|+|s||\omega|),\qquad
K=A_o+A_R+B(W+E_\omega).
\end{aligned}
$$

- $\hat p,\hat e,\hat n$은 추정 위치, 전방 단위벡터와 그 왼쪽 수직벡터다. $s$는 차축에서 원 중심까지의 부호 있는 거리다. $\hat o,\hat w$는 장애물 위치와 속도, $\bar R$은 필요한 분리 반경의 상계다.
- $E_p,E_\theta,E_o,E_w$는 위치·방향·물체 위치·물체 속도 오차 한계다. $E_v,E_\omega,D_p$는 속도·요율 추종 오차와 추가 이동 외란의 한계다. $G_R,A_R,A_o$는 반경 변화율·그 증가와 물체 가속도를 제한한다. $U$는 허용 명령 집합이며 $W$는 허용 요율 절댓값의 상계다.
- 명령이 실제로 적용될 때 남은 여유 $g\ge0$을 먼저 확인한다. 회전·가속의 영향을 $K\ge0$으로 제한한다. 명령이 이어질 수 있는 가장 긴 시간 $H>0$과 여유를 얼마나 쓸지 정하는 $0\le\kappa\le1$도 필요하다.

모든 쌍이 첫 줄을 만족하면 상대 위치 $r(t)$와 필요한 반경 $R(t)$ 사이에 다음 관계가 성립한다.

$$
\begin{aligned}
 Au &\le \kappa g/H-d-Bc-KH/2,\\
 \|r(t)\|-R(t)&\ge g-t(Au+d+Bc)-Kt^2/2\\
 &\ge(1-\kappa t/H)g+Kt(H-t)/2\ge0,\qquad 0\le t\le H.
\end{aligned}
$$

조건을 $\xi$만큼 느슨하게 허용하면 시간이 $t$만큼 지난 뒤 확보한 간격도 $t\xi$만큼 줄어든다. 이 식은 속도 단위를 쓴다. 기존 식은 거리 제곱을 미분하므로 두 위반량의 숫자를 그대로 비교할 수 없다. $g<0$이면 이 방향으로 안전을 확인할 근거가 없다. 그 사실만으로 충돌을 단정할 수 없다.

**적용 전과 다음 구간은 별도 문제다.** 센서 시각부터 새 명령이 바퀴에 적용될 때까지 이전 명령의 영향을 포함해야 한다. 적용 뒤에는 지연·유실·만료·제동·정지 후에도 움직이는 물체를 다뤄야 한다. 10 Hz의 명목 주기 100 ms만으로 $H$를 결정할 수 없다. 다음 구간에도 조건을 이어 갈 수 있다는 증명과 실제 복귀 진척을 각각 확인해야 한다.

#### 하드 제약으로 풀었을 때

설계 단계에서 기호 항등식 32개, 수치 미분 108건, 차륜 궤적 36건, 강건 제약 1,728건을 검산했다. 이차계획(QP) 322건에는 최적성을 확인한 KKT 조건 291건과 허용해가 없음을 확인한 Farkas 증명 31건이 포함된다. 별도 원형은 안전 제약을 모두 지키는 해만 허용한다. 조건을 모두 지킬 수 없을 때는 명령을 내주지 않고 `null`을 기록한다. 실제로 피할 방법이 전혀 없는지는 알 수 없다.

오차와 비용을 고정한 무차원 예제 36조건은 형상이 17종, 계수까지 다른 문제가 34종이다. 물체 3개, 원 중심 오프셋 $\pm1/2$, 시간 $H=1/4$, 목표 명령 $(2/3,-3/5)$, 대각 가중치 $(1,2)$를 썼다. 아래 숫자는 각 조건을 만족하는 **첫 명령이 존재한 건수**다.

|속도와 회전 영향을 제한한 방법|한 주기|이산 분기 공통|3주기까지|4주기까지|
|-|-:|-:|-:|-:|
|선속도와 요율을 각각 제한|20|4|4|0|
|두 바퀴의 결합 한계 반영|22|6|6|0|
|선택할 명령의 크기까지 반영|24|18|16|10|

- 이산 비교는 한 주기 뒤 0으로 교체하거나 한 번 누락되어 명령이 더 이어지는 분기 등에 같은 첫 명령을 요구한다. 마지막 두 열은 $H$와 $2H$ 사이 언제든 한 번 0으로 바뀔 수 있게 하고 각 끝 시점까지 검사한다. 더 일찍 속도 0으로 바꾸면 움직이는 장애물이 다가오는 동안 그 자리에 더 오래 머물 수 있다.
- 명령 크기를 반영한 식은 기준 결과를 본 뒤 도출했다. 원형 시험 67개가 통과했고 별도 검산에서 저장된 KKT 370건과 Farkas 680건을 대조했다. 기호 전개 10개와 원호 2,400표본에서 각각 비영 잔차와 하한 위반 0건이었다. 이 수는 초기 설계의 322건과 중복될 수 있다.
- x86_64에서 14행 풀이 p95는 0.786 ms, 별도 순회의 104행은 12.331 ms였다. 같은 입력 108쌍에서 104행과 동일 좌변의 가장 엄격한 행만 남긴 40행의 p95는 각각 10.418 ms, 7.386 ms였다. 축약 후 원래 행 전체를 검사했다. 축약 쪽이 빠른 쌍은 58개였다.

#### 기록을 읽는 섀도 검토

새 계산이 로봇의 명령을 바꾸지 않게 두고 기존 계산과 나란히 비교하는 방식을 섀도라고 한다. 먼저 같은 입력을 어디서 얻을 수 있는지 조사했다. R8 고정 사본에서 필터를 호출하는 6곳 중 2곳이 반환값을 사용한다. 나머지 4곳은 반환값을 버리고 직접 정지한다. 비교에는 `v_pre_cbf,w_pre_cbf`와 당시 추정·이력, 필터·데드존·재검사·발행 직전 교체·실제 적용을 구분한 기록이 필요하다.

- `DASH_EVAC` 7개 기록의 252행 중 필터 출력은 206행이고 시험기가 별도로 정지시킨 행은 46행이다. 필터 전 명목 명령과 실제 바퀴 적용을 함께 확인한 행은 0개다. 물리 판정은 <strong>252행 전부 `UNKNOWN`</strong>이다.
- 위상 2.5초의 세 기록 모두 1,500 ms `HOLD`에서 $(0.20,-0.65)$를 출력했다. $(0,0)$인 결정 참조값은 별도 재생 1건에서 확인했다. 대체 트랙으로 같은 출력을 설명할 수 있지만 세 호출의 실제 제약과 공분산이 없어 원인은 확정할 수 없다.
- 후속 시계에서 이웃한 차륜 목표 170쌍 중 9쌍은 시험기 식으로 100번 갱신해도 도달할 수 없는 변화였다. 후속 B 기록 2개에서는 3쌍이었다. 무차원 단일 문제 20개에는 해가 있었지만 이 중 2개에서는 후진 금지, 기존 진행 방향 유지, 0 명령이 모두 불가능했다. 해가 있더라도 선택기가 원한 방향으로 움직일 수 있는지 다시 봐야 한다.

근거는 별도 `robust_cbf_study_20261215/evidence/verified/`, `robust_cbf_prototype_20261215`의 `robust/`·`evidence/comparison.json`·`evidence/independent.json`, `r8_cbf_shadow_20261215/evidence/observed.jsonl`과 `audit.json`이다. 이 원형에 기본 제어권은 없다.

<a id="robust-pi"></a>

### 7.10 Raspberry Pi 4B에서 측정한 Robust CBF 비용과 독립 검산

#### 같은 36조건을 반복한 첫 측정

2026-12-15에 Pi 4B Rev 1.4, Ubuntu 22.04.5, Python 3.10.12, NumPy 1.21.5에서 CPU 1에 스레드 하나를 고정했다. 유휴 스케줄링(`SCHED_IDLE`)으로 8구성 × 36입력 × 8회, 총 2,304회 측정했다. 예열은 제외했다. 새 프로세스 64개의 준비 시간은 모두 100 ms를 넘었다. 아래 수치는 준비를 마친 상태다.

예정된 시작 시각부터 입력을 읽고 조건을 만들고 풀고 검산한 뒤 결과를 저장 가능한 형태로 바꿀 때까지를 응답 시간으로 쟀다. 추가 측정 576회는 기록과 장치 점유 검사까지 포함했다. 분위수는 오름차순 최근접 순위이며 단위는 ms다.

|방법과 행 수|풀이 p50/p99|본 응답 p50/p99/최대|추가 측정 최대|본 측정 누락 주기|
|-|-:|-:|-:|-:|
|Soft 14|0.88/11.33|15.63/25.42/25.47|51.11|0|
|Robust 14|3.40/6.29|16.11/18.59/18.67|47.33|0|
|Soft 32|0.50/1.17|19.85/22.85/24.15|50.80|0|
|Robust 32|2.44/5.87|20.17/24.32/24.97|53.03|0|
|Soft 104|1.08/1.87|33.81/37.71/37.90|66.72|0|
|Robust 104|10.79/31.59|33.82/60.28/61.88|87.67|0|
|Robust 104→40|3.16/9.38|34.23/44.64/44.79|69.18|0|
|다중 진단 `screen`|9–14회 호출|49.70/79.19/81.23|103.14|4|

- 14행은 고정 상계 한 구간, 32행은 명령 크기 반영 한 구간, 104행은 이산 분기에 공통인 제약이다. 바퀴 등 구동 조건 8행을 포함한다. Soft 방식과 하드 방식에 같은 목표 명령과 조건을 주고 각각 어떤 명령을 고르는지 봤다. 14·32·104행에서 하드 제약을 만족할 해가 없는 조건은 각각 16·12·18개다. 해가 있는 조건에서도 Soft가 장벽을 위반한 수는 각각 8/20, 12/24, 14/18이다. 초기 상자 해의 차륜 위반 2개도 보존하고 결합 한계 처리 비용을 포함했다.
- 104행과 40행은 288쌍 모두 해·비용·가능 여부가 일치했다. 169쌍에서 축약이 빨랐다. 응답 p99는 15.64 ms 줄었지만 p50은 0.41 ms 늘었다. 104행 Soft와 Robust의 한 코어 기준 CPU 사용률 중앙값은 40.07%와 42.91%, 최대 상주 메모리는 29.35와 16.56 MiB였다. 입력 직후 최고 온도는 57.94 °C였다.
- **직렬화까지의 100 ms 초과는 0/2,304회였고, 예정 주기 누락은 4건이었다.** 다중 진단 역순의 15번째 입력 뒤에서 4회 모두 발생했다. 추가 측정에서 같은 순서로 직렬화 74.06 ms, 정리·상태 읽기·기록 1.07 ms, 점유 검사 포함 감시 28.01 ms를 합해 103.14 ms였다. 원래 4건에는 세부 후처리 시각이 없어 같은 원인으로 확정할 수 없다.

#### 독립 검산에서 바뀐 해석

왼쪽 식이 완전히 같으면 오른쪽 한도가 가장 낮은 조건만 지켜도 나머지를 지킨다. 이 원리를 위반량마다 비용을 더하는 Soft에 그대로 적용하면 비용이 달라진다. 그리고 **104행이 항상 40행이 되지는 않는다.** 원래 36조건은 축에 맞춘 배치였다. 독립 검산은 비스듬한 방향, 비대칭 원과 속도 제한, 경계의 점·선분·공집합, 기계 정밀도 주변, 물체 수 변화까지 포함했다.

|유리수 입력군|조건 수|한 주기 가능|이산 공통 가능|3주기까지 가능|4주기까지 가능|
|-|-:|-:|-:|-:|-:|
|기존 36조건|36|24|18|16|10|
|독립 시드 215041|2,048|1,259|1,050|1,024|918|
|독립 시드 762113|2,048|1,247|1,037|1,010|930|
|정수 연산 추가 시드 640109|1,024|629|520|512|469|
|장치용 시드 840761|120|73|58|58|55|
|추가 시드 117037|512|311|259|254|226|
|추가 시드 901517|768|466|390|379|349|

기준은 §7.9의 명령 크기를 반영한 식이다. 각 조건이 허용하는 쪽만 남겨 명령의 범위를 그린 뒤, 그 안과 경계에서 비용이 가장 작은 점을 구했다. 전체·축약·다른 행 순서·정수 연산의 공통 문제 해와 비용을 대조했다. 두 독립 시드에서 104행을 56행으로 줄인 예가 각각 1,251건과 1,259건이었다. 공통 해가 있는 1,050개와 1,037개를 배정밀도로 바꾼 뒤 원래 식에 대입하면 각각 236개와 245개에서 작은 양의 잔차가 생겼다. 최대 약 $7.40\times10^{-17}$이다. 수학적 경계와 저장할 명령의 정밀도를 구분해야 한다.

**독립 Pi 측정.** 새 입력 120개에 최대 물체 12개, 제약 392행을 포함했다. 전체와 축약의 순서를 교차해 각각 4회씩 순회했다. 이후 정수 동차좌표와 교차곱을 쓰는 경로를 추가했다. 정수 연산은 나중에 따로 쟀다. 시간 차이가 전부 계산법 때문에 생긴 것인지는 알 수 없다. 다중 진단은 점유 검사 시점을 5가지로 바꿨다.

|구성|횟수|직렬화 p99/최대 (ms)|직렬화 100 ms 초과|감시 종료 p99/최대 (ms)|감시 종료 100 ms 초과/주기 누락|
|-|-:|-:|-:|-:|-:|
|전체 유리수 `r104`|480|70.34/98.54|0|79.61/103.86|4/4|
|축약 유리수 `c40`|480|86.38/115.37|4|91.49/120.61|4/4|
|정수 연산|480|59.86/64.76|0|65.34/70.27|0/0|
|다중 진단, 기존 36조건|180|82.24/82.38|0|100.08/108.79|2/2|
|다중 진단, 새 120조건|600|108.92/123.61|10|120.97/150.25|31/31|

여기서 `r104`와 `c40`은 함수 표지다. 총 2,220회의 측정에서 블록 마지막 22행에는 다음 주기 누락 여부가 기록되지 않는다. 모든 주기의 응답 시간은 집계했다. 전체와 축약의 감시 종료 초과는 각각 4건 모두 392행에서 발생했다. 풀어야 할 식이 줄어도, 같은 식을 찾아 묶는 데 시간이 더 들 수 있다. 정수 경로도 이 표본으로 최악 실행시간이나 전체 제어 주기의 성립을 보증할 수 없다.

근거는 `robust_cbf_pi_20261215/evidence/`의 `run01.jsonl`·`trace01.jsonl` 및 `robust_cbf_independent_20261215/`의 `design/`, `raw/` 아래 `a`·`b`·`c`·`old`·`pi_inputs`·`d`·`e`·`integer`·`board`·`extra`다. 각 기록에서 실제로 계산한 것은 정규화한 문제다. 센서·ROS·전송·구동기를 거친 주행이나 R8에 대한 폐루프 안전 개선은 이 표에서 측정하지 않았다.


<a id="independent-cbf"></a>

### 7.11 독립 검증에서 발견한 반례와 적용 범위

#### 한 번 지킬 수 있는 간격과 다음 명령까지 지킬 수 있는 간격

두 주 시드 215041·762113의 합성 입력 4,096개를 기준으로 한다. 첫 명령을 $\tau$ 동안 유지한 뒤 0으로 바꾼다고 하자. 이동을 시작하고 $t$가 지난 시점에서 간격을 검사한다. 표의 두 숫자 $(t/H,\tau/H)$는 두 시간을 한 주기 $H$의 배수로 나타낸 값이다. 한 상태에서 출발해 전달과 누락의 여러 경우를 견디려면 **같은 첫 명령**으로 각 경우의 조건을 모두 지켜야 한다.

|고려한 시간과 전환|해가 있음|0도 가능|직전 최적 명령 탈락|탈락했지만 다른 명령 가능|
|-|-:|-:|-:|-:|
|한 주기 `single`, (1,1)|2,506|2,188|해당 없음|해당 없음|
|이산 공통 `common`, (1,1)·(2,1)·(2,2)·(3,2)|2,087|1,887|709|290|
|3주기 `jitter3`, (1,1)·(2,2)·(3,1)·(3,2)|2,034|1,887|106|53|
|4주기 `jitter4`, (1,1)·(2,2)·(4,1)·(4,2)|1,848|1,732|330|144|

이산 공통 조건에서 200개는 해가 있어도 0은 불가능했다. 후진을 금지하면 허용해가 있는 경우가 2,002개, 0과 명목 명령을 잇는 선분 위에서만 고르면 1,931개로 줄었다. 한 경우에 허용되는 명령이 다른 경우에는 금지될 수 있다. 처음 고른 명령이 탈락했더라도 두 경우를 함께 만족하는 다른 명령이 남아 있을 수 있다.

**조기 정지의 반례.** $H=1$, $g=5/2$, $d=\kappa=1$, $-1/4\le v\le1$, $\omega=0$이다. 접근 물체와의 간격은 $g-t-v\min(t,\tau)$다. 이산 공통 해 $v=-1/4$에서는 네 시점의 간격이 순서대로 $7/4,3/4,1,0$이다. 여기에 $(3,1)$을 넣으면 간격이 $-1/4$이 된다. 뒤로 피하던 로봇이 먼저 정지했기 때문이다. 이 분기에는 $v\le-1/2$가 필요해 속도 하한과 충돌한다. 별도 반례에서 물체를 옆으로 10만큼 옮기면 같은 방향의 부등식은 계속 불능이지만 실제 원 사이 간격은 9 이상이다. 방향 하나에 투영한 충분조건으로 물리적 충돌의 불가피성을 판단할 수 없다.

#### 정확한 축약과 명령의 표현 정밀도

- 104행은 구동 8행에 물체 3개 × 차체 원 2개 × 시간 쌍 4개 × 부호 4개를 더한 수다. 검사하는 시간은 달라도 명령을 유지한 시간이 같으면 왼쪽 식을 공유한다. 서로 다른 유지 시간이 두 가지라서 이 조건에서는 최대 $8+3\cdot2\cdot2\cdot4=56$개로 줄어든다. 기존 36개는 앞뒤 물체의 법선이 로봇의 길이 방향과 일치하고 두 원의 오프셋 절댓값도 같아 40행이 됐다.
- 주 시험 중 104행인 3,584건에서 같은 좌변을 묶은 뒤 정확히 40행인 것은 109건, 56행은 2,510건이다. 40행을 넘은 2,711건의 대표행을 **의도적으로 앞 40개만 남긴 대조 시험**에서 불능을 가능으로 잘못 판정한 경우가 64건, 다른 최적점을 고른 경우가 102건이었다. 실제 원형은 이 방식으로 자르지 않는다.
- 두 노출 시간의 제약을 $a^\top u+\rho_j B(u)\le b_j$로 쓸 때 $0\le B(u)\le B_{\max}$, $\rho_2\ge\rho_1$이면 $b_2\le b_1$에서 둘째 조건을 지키면 첫째도 성립한다. $b_2-b_1\ge(\rho_2-\rho_1)B_{\max}$이면 첫째를 만족할 때 둘째도 성립한다. 한 조건만 지켜도 다른 조건이 자동으로 지켜지는 경우를 더 찾았다. 평균이 48.170행에서 30.110행으로, 중앙값이 56행에서 32행으로 줄었다. 여전히 56행인 사례가 4건 있었다. 이 추가 축약의 Pi 시간은 측정하지 않았다.
- 공통 해가 있는 2,087건 중 정확한 해를 배정밀도 수로 바꾸면 481건에서 한 행 이상을 미세하게 넘는다. 바퀴 조건 274건, 장벽 조건 213건이며 6건은 양쪽에 해당한다. 최댓값은 $7.40149\times10^{-17}$이다. 같은 배정밀도로 뺄셈하면 316건을 놓쳤다. 두 축에서 이웃한 표현을 포함한 9가지 명령 중 456건에서는 위반 없는 대안이 있었다. 나머지 25건은 더 먼 표현까지 확인하지 않았다.
- 명령을 정해진 간격의 숫자로만 보낼 수 있다고 가정했다. 1/64씩 바꿀 때와 1/256씩 바꿀 때 모두 2,085건에 해가 있었다. 두 격자에서 탈락한 2건은 1/1024에서 해가 있었다. 정규화한 수치 시험이며 펌웨어 해상도를 측정한 자료는 없다. 별도 SciPy 선형계획 검산도 가능·불능 분류는 4,096건 모두 맞았지만 반환한 가능점 464개가 유리수 원행을 미세하게 넘었다.
- 동일한 제곱 벌점을 중복해도 해가 변한다. 예를 들어 $(v-1)^2/2$에 $\max(0,v)^2/2$를 한 번 더하면 최적점이 $1/2$, 두 번 더하면 $1/3$이다. 구동 결합 조건을 유지하고 공통 장벽을 제곱 벌점으로 바꾸면 하드 해가 있는 2,087건 중 415건에서도 최적점의 장벽 위반이 필요했다. 속도 상자만 강제하는 실제 PDAS 수치 함수에는 같은 표본에서 장벽 위반 515건과 바퀴 조건 위반 925건이 있었다. 두 집계는 겹친다.

프로그램이 내는 상태 이름만 보고 명령을 쓸 수 있는지 판단할 수 없다. 어느 시간까지 검사했고, 어떤 조건을 지켰는지 함께 확인해야 한다. 원형의 최상위 `status`는 한 주기 `box` 판정이다. `MATHEMATICAL_ONLY`여도 `paths.common`이 `INFEASIBLE_PATH`인 예가 있다. 자료 누락·초기 분리 미확인은 `UNKNOWN`이다. 입력 오류와 문자열 행 식별자 중복으로 난 예외도 해 부재의 증명이 될 수 없다.

#### 실제 계산에 들어간 행과 합성 물리 대조

R8 제어기 사본의 입력을 기록해 과거 신호만으로는 알 수 없던 부분을 확인했다. 각 149주기를 재생했고 명령은 메모리에만 보냈다. 아래 하드 검사는 **당시 PDAS의 변환 전 행과 설정 속도 상자**를 그대로 사용한다. §7.9의 강건 여유를 새로 보증하지 않는다.

|입력|전체 149주기 중 선분으로 바꿔 푼 주기|하드 해 존재|0도 허용|기록 명령의 양의 잔차|그중 하드 해 존재|
|-|-:|-:|-:|-:|-:|
|고정한 장애물 추적 결과|57|56|45|95|2|
|합성 스캔과 실제 추적기 콜백|15|90|70|63|4|

고정 입력의 양의 잔차 95건 중 94건, 센서 입력 63건 중 63건이 $10^{-6}$을 넘었다. 위상 2.5초의 1,500 ms `HOLD`에서는 고정 입력의 두 장벽 행 12·25를 각각 따로 떼어도 상자 안에 해가 없었다. 목표 속도를 0으로 고정한 채 두 조건을 모두 빼고 다시 계산하자 0이 나왔다. 이것은 해당 재생에서의 원인 구분용 대조다. 당시 실제 궤적의 두 조건을 지워도 된다는 뜻은 없다.

**두 원과 이동 물체의 합성 비교.** 시드 500129와 928471로 1,024개씩 2,048장면을 사용했다. 입력 식별자를 뺀 서로 다른 장면은 2,041개다. 차체 반경 0.098 m의 두 원은 전후 +0.02·−0.06 m, 장애물 반경은 0.18 m, 추가 여유는 0.04 m다. $H=0.1$ s, 0으로 전환하는 시점은 $H,1.5H,2H$다. 선속도 오차 0·±0.015 m/s와 장애물 접근 가속도 0·0.4 m/s²를 조합했다. 로봇이 원호를 그리며 움직이는 위치를 0.5 ms마다, 그리고 명령이 바뀌는 시점마다 구했다. 그 사이 더 가까워질 수 있는 거리도 두 물체의 상대속도로 계산했다. 겹침 여부가 모호한 5건은 간격을 더 잘게 나눠 모두 분리로 판정했다.

|계산법|명령을 구한 장면|한 주기 안에 원이 겹친 장면|세 주기 안에 원이 겹친 장면|
|-|-:|-:|-:|
|R8 기존 필터 첫 호출|2,048|188|838|
|한 주기 강건 행 + Soft|2,048|187|832|
|즉시 0 지시|2,048|242|888|
|한 주기 하드|1,004|0|2|
|세 주기 하드|805|0|0|

**명령을 구할 수 있는 범위가 다르다.** 세 주기 하드에 해가 있는 805개에서는 **다섯 방법 모두** 세 주기 내 겹침이 0건이었다. 이 중 0.04 m의 추가 여유를 지키지 못한 사례는 한 주기 하드와 같은 행의 Soft에서 각각 29건, 0 지시에서 33건이다. 세 주기 하드의 추가 여유는 처음에 위반 관측 0건, 수치 경계 미분류 7건이었다. 아래 후속 판정에서 7건 모두 비침범으로 확인했다. 기존 필터에서는 1,493개의 명목 명령이 내부에서 바뀌었다. 원이 겹친 장면을 세는 시험이며 목표 도달·물리 엔진의 접촉·실차 제동은 측정하지 않았다.

#### 하드 제약이 명령을 내지 못한 장면에서 피할 수 있었는가

두 원이 닿지 않는 조건과 그 사이에 40 mm까지 남겨 두는 조건을 따로 살펴봤다. 중심 거리의 기준은 각각 0.278 m와 0.318 m다. 두 기준 모두 경계와 정확히 같으면 침범으로 세지 않는다. [R8 물리 엔진의 접촉][r5]과 판정법이 다르다.

- **시간 사이의 간격.** 표본 두 개만 보고 그 사이에도 틈이 있었다고 판단할 수 없다. 원호를 다항식으로 나타내고 근사 오차까지 포함해 거리 제곱이 기준 이상인지 검사했다. 이때 유리수 Bernstein 계수를 썼다. 보호 판정이 남았던 129건은 모두 비침범이었다. 이 중 72건은 시작할 때 경계와 같았다. MATLAB에서도 두 끝값과 거리 제곱의 이계도함수 상계로 대조했다.
- **전체 분모.** 한 장면에서 여러 명령과 기한을 비교했다. 명령이 나온 조합 15,906건 중 원이 겹친 것은 3,177건, 보호 여유 안으로 들어간 것은 6,199건이다. 보호 침범에는 표면 침범이 포함된다. 세 주기 하드가 가능했던 805개에서 세 주기 뒤까지 기존 필터와 세 주기 하드 모두 보호 침범은 0건이었다. 세 주기 하드는 801건이 엄격히 바깥, 4건은 시작 시 등호였다.
- **명령의 범위.** $-0.06\le v\le0.20$ m/s, $|\omega|\le0.65$ rad/s 안에서 상수 명령을 하나 골라 위의 18개 조합을 모두 견딜 수 있는지 확인했다. 세 주기까지 보는 경우 정해진 시각에 0 명령으로 바꾼다. 이때도 앞뒤로 움직이는 속도 오차는 남긴다.

|기한과 조건|하드 출력|무출력 중 대안 확인|무출력 중 시변 명령도 불가|0 전환 조건에서 추가 불가|상수 명령에서 추가 불가|불가 합계|
|-|-:|-:|-:|-:|-:|-:|
|$H$·표면|1,004|863|179|0|2|181|
|$H$·보호|1,004|329|685|0|30|715|
|$3H$·표면|805|414|614|188|27|829|
|$3H$·보호|805|74|932|223|14|1,169|

각 행에서 하드 출력, 대안 확인, 불가 합계의 합은 2,048이다. 가능한 흔들림 하나를 골라 25 ms 간격으로 차체 원의 중심이 갈 수 있는 범위를 구했다. 어느 시점에 이 범위가 통째로 금지 영역 안에 들어가면 명령을 바꿔도 그 조건을 지킬 수 없다. 그 밖에 정해진 때에 0으로 바꿔야 해서 피할 수 없는 경우를 따로 셌다.

아직 판정하지 못한 76건은 명령 범위를 직사각형으로 나눠 검사했다. 3건에서 대안을 찾았고 73건은 직사각형 1,198개가 영역 전체를 덮으며 각각 침범하는 조건이 있었다. 나눈 영역 사이에 빈틈이 없는지 분수로 확인했다. MATLAB으로 차체가 그리는 원호도 다시 계산했다. 표의 대안 1,680건 중 2건은 보호 경계와의 최소 표본 차이가 약 0.53 nm와 4.09 nm에 불과했다. 저장된 모형의 수치 차이다.

**기존 필터의 한 주기 겹침 188건은 전부 한 주기 하드가 명령을 내지 못한 장면이다.** 이 중 181건은 정한 모든 조합을 견딜 상수 명령이 없었고 7건에는 대안이 있었다. 세 주기 겹침 838건은 829건과 9건으로 나뉜다. 명령을 낸 경우만 모아 비교하면 어려운 장면을 제외한 영향까지 섞인다. 임의의 연속 외란, 다음 주기의 재계획, 구동 과도응답, 실차 제동은 이 판정 범위 밖이다.

같은 작업 공간의 `raw/physical/input.jsonl`·`paired.jsonl`, `results/continuous/all.csv`, `results/reach/cases.csv`, `results/boxes/leaves.csv`와 `results/geometry/taxonomy.csv`를 대조했다.

#### 0 명령, 실제 제동과 반복 가능성

초기 속도 1 m/s, 대기 0.1 s, 제동 감속도 2 m/s²이면 정지거리는 $1\times0.1+1^2/(2\times2)=0.35$ m다. 남은 공간이 0.25 m이면 0 명령을 즉시 보내도 0.10 m 부족하다. 또 다른 직선 예에서 $v\le0.1$ m/s, 명목 0.2 m/s, 제곱 벌점 5,000이면 Soft는 $2501/25005$ m/s를 택한다. 0.1 s 뒤 추가 여유가 없는 경계에서 간격은 $-1/500100$ m다. 두 예는 지연과 제곱 벌점의 영향을 따로 보여 준다.

제동을 계산하는 단순한 모형에서는 속도를 정수 칸으로 표시한다. 100 ms 동안 속도가 $0.02q$ m/s에서 $0.02y$ m/s까지 일정한 비율로 바뀐다. $q,y$는 0부터 10까지이고 매번 한 칸 이내로 바꾼다. 전달하면 $q+y$ mm, 누락되면 $2q$ mm를 이동한다. 물체까지의 거리를 $g+1$ mm로 두고 $g$를 0부터 200까지 바꿨다. 현재 남은 허용 누락 횟수를 $k$, 전달할 때마다 다시 허용하는 연속 누락 횟수를 $b$라 한다.

$$
R(q,k)=q^2+2kq+bq(q-1),\qquad
q+y+R(y,b)\le g.
$$

첫 식은 가장 빨리 감속해도 확보해야 할 거리다. $q^2$은 정상 전달 때의 제동거리, $2kq$는 현재 속도에서의 누락분, $bq(q-1)$은 더 낮은 속도마다 반복될 누락분이다. 한 번 쓴 누락 횟수가 다시 채워지지 않으면 마지막 항을 뺀다. 둘째 식을 지키면 다음 명령을 받았을 때도 멈출 공간이 남는다.

처음 $b=k=1$이라 두면 $g\ge 2q^2+q$인 초기 상태가 2,211개 중 1,395개다. 이 1,395개에서 최대 속도를 계속 요구하며 40단계 동안 허용되는 모든 누락 순서를 대조했다.

|규칙|모든 경우 통과|출력 없는 경우 존재|접촉하는 경우 존재|누락 없이 완료한 경우 평균 진행|
|-|-:|-:|-:|-:|
|한 단계 하드|1|1,393|850|1.00 mm (2개)|
|한 단계 제곱 벌점|0|0|1,395|완료 없음|
|제동 포함 하드|1,395|0|0|116.82 mm (1,395개)|
|제동 포함 제곱 벌점 5,000|701|0|694|117.82 mm (1,395개)|
|항상 최대 감속|1,395|0|0|17.63 mm (1,395개)|
|제동 포함 하드, 실제로는 두 번 연속 누락 허용|4|1,381|698|116.82 mm (1,395개)|

- 무출력과 접촉은 서로 다른 분기에서 중복될 수 있다. 694개는 모두 간격이 정확히 0인 접선 접촉이었다. 제동 포함 하드도 처음부터 여유가 부족한 816개를 포함하면 1,395/2,211개만 통과했다.
- 제동을 포함한 비용은 $400(10-y)^2+p[\max(0,q+y+R(y,1)-g)]^2$이다. 격자에서 동률이면 느린 쪽을 고른다. $p=7{,}599$에서 하드와 다른 첫 결정은 2개지만 40단계 통과는 701개다. $p=7{,}600$, $7{,}601$, $500{,}000$에서는 모두 1,395개다. 한 칸 빨라질 때 얻는 최대 이익 7,600과 최소 양의 위반 1 mm 때문에 생긴 경계다. 거리 위반을 0.1 s로 나눠 속도 단위로 바꾸면 같은 계수 5,000도 거리 기준 500,000과 같다. 연속 속도나 R8의 권장 가중치로 옮길 수 없다.

근거는 `robust_cbf_independent_20261215`의 `docs/MATH.ko.md`·`docs/FAILURES.ko.md`, `raw/physical` 및 `results/` 아래 `overview`·`constructed`·`truncate`·`scipy`·`common_soft`·`matrix`·`pdas_a`·`pairs`·`feedback`·`penalty`다.

#### 주기가 늘어날 때의 제동 여유

위 계산은 한 주기를 100 ms로 잡았다. 실제로 더 오래 움직이면 어떻게 되는지 확인하려고, 100 ms를 가정한 제어기를 그대로 둔 Simulink 모형의 기록을 다시 계산했다. 출발 조건은 같은 1,395개다. 한 칸 감속에 해당하는 속도 변화는 그대로 두고 그동안 움직이는 거리만 주기에 비례해 늘거나 줄었다. 5개 주기 × 4개 누락 방식의 27,900건에서 초기값을 포함한 41시점씩, 총 1,143,900개 상태를 확인했다. 한 칸에 네 수를 적었다. 끝까지 40단계를 마친 수, 명령을 못 고른 수, 아직 닿지는 않았지만 간격이 1 mm보다 작아진 수, 닿은 수다. 처음 일어난 일만 센다.

|실제 주기|누락 없음|홀수 번째 누락|짝수 번째 누락|처음 두 번 연속 누락|
|-|-|-|-|-|
|90 ms|1,395/0/0/0|1,395/0/0/0|1,395/0/0/0|1,319/75/1/0|
|100 ms|1,395/0/0/0|1,395/0/0/0|1,395/0/0/0|1,305/89/0/1|
|105 ms|1,395/0/0/0|798/585/12/0|772/609/14/0|1,292/102/1/0|
|110 ms|1,395/0/0/0|542/833/20/0|525/849/21/0|1,283/111/1/0|
|125 ms|1,395/0/0/0|292/1,071/32/0|279/1,073/43/0|1,259/134/1/1|

- 105 ms부터는 교대로 누락해도 설계 여유가 깨진다. 이 모형이 허용하는 누락은 한 번까지다. 두 번 연속 누락한 열은 그 한계를 넘겨 본 결과다. 명령을 못 고른 순간 기록을 끊었으므로 이후에 닿았는지는 알 수 없다. 위의 가능한 모든 분기를 센 표와 분모의 뜻이 다르다.
- 후속 설계는 0.05 mm 눈금에서 $G=20g$, $F=H_{\max}/5$로 둔다. $H_{\max}$는 ms로 표시한 구간 상한이다. 다음 명령이 한 번 빠져도 멈추려면 $G\ge F(2q^2+q)$가 필요하다. 이미 한 번 빠져서 다음 명령이 꼭 도착한다면 $G\ge F(2q^2-q)$로 줄어든다. 명령을 받을 때 $G\ge F(q+2y+2y^2)$를 지켜 다음 누락에 대비한다. 상한 100·105·110·125 ms에서 첫 식을 만족하는 상태는 2,211개 중 1,395·1,360·1,329·1,251개다. 이 수치는 정적 직선 모형의 진입 조건이다. 실물의 제동거리와 시간 상한은 미검증이다.

이처럼 긴 주기에 대비하면 정상 주기에서 얼마나 덜 갈 수 있는지 확인했다. `raw/matlab/games/distance.csv`에서 실제 100 ms마다 명령을 빠짐없이 받아 40단계 이동한 기록이다. 상한 105·110·125 ms 순으로 각 진입 집합 중 678·663·624개가 기존보다 덜 전진했다. 각 집합 전체의 평균 차이는 약 1 mm, 최대 2 mm였다.

근거는 같은 연구의 `design/TIME_GUARD.ko.md`, `raw/matlab/loop2`의 초기값과 `Gap`·`Speed`·`Valid`·`Choose`·`Lost` 기록, `results/loop/outcomes.csv`다.

<a id="pi-replay-audit"></a>

### 7.12 독립 Pi 재생에서 본 감시 지연과 동시 계산

#### 복귀 제어, 추가 계산, 결과 수신을 분리한 이유

§7.6의 원본 이력 4개를 합친 149주기를 각 방법에서 순서를 바꿔 두 번 재생했다. 예정된 시작 시각에 시계를 켜고, 센서 자료를 준비한 뒤 제어 함수가 끝날 때까지 쟀다. §7.6에서는 이 중 일부를 미리 준비했다. 두 시간을 빼서 추가 비용을 구할 수 없다. 명령은 메모리에 기록했다. ROS 2 통신과 모터 구동은 제외했다.

- 1차는 장애물 추적 결과를 고정했다. 2차는 다른 프로세스가 장치를 점유했는지 확인하는 코드를 바꾸고 같은 고정 입력군과 별도 센서 입력군을 사용했다. 센서 조건은 합성한 스캔과 바퀴 위치를 실제 콜백과 추적기로 처리했다. 물체의 참 위치를 추적 결과로 넣지 않았다.
- `base`는 기본 계측, `tap`은 필터 입력부터 명령 수신까지의 추가 기록이다. `fraction`과 `integer`는 제어기와 같은 프로세스에서 유리수·정수로 계산했다. `pipe`와 `diagnostic`은 단방향으로 입력을 보낸 뒤 다른 프로세스에서 각각 정수 풀이와 다중 진단을 했다.
- 추가로 계산할 QP 문제는 미리 정했다. Pi용 120개 중 물체가 세 개인 105개를 차례로 반복했다. 실제 장면의 명령을 고르는 데 이 풀이 결과를 사용하지 않았다. 동기식 추가 계산은 시간이 걸려 원래 제어기의 기한 판정과 다음 이력을 바꿀 수 있다.

|방법|1차 고정 입력|2차 고정 입력|2차 센서 입력|
|-|-:|-:|-:|
|`base`|0/0|미배정|0/0|
|`tap`|0/0|0/0|0/0|
|`fraction`|24/6|17/7|22/9|
|`integer`|1/0|0/0|8/0|
|`pipe`|0/0|0/0|0/0|
|`diagnostic`|0/0|미배정|0/0|

각 칸은 **298주기 중 응답 100 ms 초과 횟수 / 제어기 내부 기한 위반 횟수**다. 1차 `fraction`에서는 두 번 모두 위상 2.4초의 200 ms에서 명령이 처음 달라졌다. 이때부터 입력 이력이 달라지므로 뒤에 나온 명령 차이를 모두 추가 계산 하나의 탓으로 돌릴 수 없다. 2차 센서 조건에서 별도 프로세스가 100 ms 안에 진단을 마치지 못한 횟수는 `pipe` 3회, `diagnostic` 30회였다. 원래 제어기 응답이 제때 돌아온 경우도 포함한다.

#### 실제 제약을 보낸 때와 20 ms 감시 타이머

후속 시험은 해당 주기 PDAS가 실제로 사용한 행을 다른 프로세스에 보내 완화를 금지한 해가 있는지 확인했다. 고정 입력과 센서 입력 각 298회에서 **100 ms 이내 계산은 모두 성공**했지만, 해당 명령이 메모리에 기록되기 전에 결과가 나온 것은 양쪽 모두 0회다. 여기서 성공은 가능·불능을 가려냈다는 뜻이다. 제어 직전 차단 장치로 사용할 수 있다는 증거는 없다.

|20 ms 감시를 실행한 조건|실행 횟수|예정 시각부터 반환까지 20 ms 초과|건너뛴 예정 시각|
|-|-:|-:|-:|
|고정 입력, 기본 관측, 같은 CPU|1,278|128|182|
|고정 입력, 실제 행 별도 검사, 같은 CPU|1,266|134|195|
|센서 입력, 기본 관측, 같은 CPU|1,356|97|112|
|센서 입력, 실제 행 별도 검사, 같은 CPU|1,373|77|96|

감시 함수가 한 번 실행되는 데 걸린 시간에 더해, 실행을 시작할 때까지 기다린 시간도 쟀다. 위 네 조건의 감시 함수 자체는 최장 0.494 ms였다. 프로그램이 늦게 깨어나 이미 지난 20 ms 간격을 건너뛴 횟수는 초과한 호출 수와 다르다. ROS 실행기 자체의 타이머 유실률을 잰 자료는 없다.

- 별도 비교에서 제어 CPU 1과 감시 CPU를 공유할 때 고정 관측·센서 실제 행 검사에서 각각 182·98개를 건너뛰었다. 감시만 CPU 2로 분리한 조건과 여기에 파이썬 전환 간격 1 ms를 더한 조건에서는 둘 다 0개였다. 반복·점유·온도 조건이 달라 보편적인 시간 상계로 쓸 수 없다.
- 230 ms의 인위적 대기를 넣은 두 대조 기록에서는 각각 7/149회의 응답 초과와 1회의 내부 기한 위반, 1회의 만료를 관측했다. 만료 예정부터 감시 반환까지 15.225 ms와 4.722 ms가 더 걸렸다. 감시가 발동한 시각과 바퀴가 멈추는 시각을 같게 둘 근거가 없다.

#### 계산량을 줄인 후속 대조

1. **다중 진단의 정수 연산.** 주기의 제어 계산과 분리한 진단이 100 ms를 넘긴 횟수는 고정 조건 71 → 11회, 센서 조건 29 → 8회였다. 각각 298회다. 단독 새 입력 600회에서는 직렬화까지 초과가 0건이었지만 후처리까지 포함하면 최대 114.36 ms, 초과 1건과 누락 1건이 남았다.
2. **행 생성 재사용.** 한 번 받은 관측에서 반복해 쓰는 계수와 남은 간격을 한 번만 계산했다. 서로 다른 장면의 결과는 재사용하지 않았다. 단독 120입력 × 4회는 직렬화 p99 42.46 ms, 최대 44.17 ms였다. 별도 고부하 28종 × 4회에서 감시까지의 최대는 80.56 ms였다. 센서 입력과 함께 실행하면 298주기당 응답 초과가 관측만 0회, 정수 계산 10회, 행 생성 재사용 1회였다. 재사용 조건 최대는 100.34 ms였다.
3. **메모리 회수와 시점의 영향.** 후속 대조에서는 298주기에 3–6회 초과했다. 부하 순서를 17개 옮기고 시작 전 순환 참조를 한 번 수거하는 조건도 포함했다. 20 ms를 넘긴 감시 8건 모두 시작 대기의 80% 이상이 자동 메모리 수거와 겹쳤다. 감시 함수 실행은 이 8건에서 최장 0.037 ms 미만이었다. 시간상 겹친 사실로 이전 실패의 원인을 확정할 수 없다.

근거는 `robust_cbf_independent_20261215/design/`의 `R8`·`SUPPLEMENT`·`DIAGNOSTIC`·`ONLINE`·`TIMER`·`CONSTRUCTION`·`COLLECTOR` 문서와 `raw/` 아래 `replay`·`supp`·`diagnostic`·`timer`·`delay_pi`·`affinity`·`built`·`collector`다. `results/supp/cycles.csv`에는 1차 기록 1,788행도 들어 있어 두 표본 수를 단순 합산하지 않는다.

#### 같은 제어 주기의 참값과 센서 추적을 대조한 결과

앞 표는 계산을 더 맡겼을 때 제어기가 얼마나 늦어지는지 보여 준다. 그 계산에 쓴 물체는 당시 로봇이 본 물체와 달랐다. 후속 `LINK` 대조에서는 같은 시각의 센서 기록과 장면 정답을 맞춰 보았다. CPU 1에서 제어하고 CPU 2에서 감시했다. 보조 계산 결과는 제어기에 돌려주지 않았다.

- 정적 선분 두 개와 반경 0.21 m의 이동 원을 사용했다. 중심은 $(5.05,0.725-0.379\sin(0.95t))$ m다. 장면을 만든 식에 그때의 시간을 넣어 실제로 설정한 위치를 구했다. 이 식을 미분해 속도도 구했다. 확인된 트랙이 하나이고 갱신 후 0–0.2 s일 때만 추정값도 평가했다. 차체 원의 반경은 0.098 m, 중심 오프셋은 0.020·−0.060 m다.
- 가정은 선속도 −0.10–0.20 m/s, 각속도 절댓값 0.65 rad/s 이하, 가상 반윤거 0.08 m, 좌우 바퀴 각각 0.22 m/s 이하, 물체 가속도 0.343 m/s² 이하다. `jitter3`의 104행을 최대로 56행까지 남기는 계산이다. 실물 오차의 보증값은 없다.
- 서로 다른 149주기에서 참값 기준으로 93회는 해가 있고, 14회는 모든 조건을 함께 만족할 수 없었다. 42회는 처음부터 충분히 떨어져 있었는지 확인하지 못했다. 판정할 수 있던 107회 중 63회에서 R8이 기록한 명령이 기준 부등식을 하나 이상 넘었다. $10^{-6}$을 넘은 경우는 45회였다. 해가 있는 93회로 한정해도 양수는 49회였다.
- 센서 추적에서는 102회가 미확정이었다. 나머지 47회에는 추정치로 구한 명령이 참값 부등식도 만족했다. **그런데 추적 원의 크기와 가정한 오차로 실제 원과 속도를 모두 포함한 횟수는 0/47회다.** 위치 오차의 중앙값·최대는 0.00617·0.22965 m, 속도 오차는 0.05782·0.76336 m/s다. 위치와 속도에 각각 둔 $10^{-6}$ m와 $10^{-6}$ m/s를 모두 넘었다. 더 필요했던 반경의 중앙값·최대는 0.02054·0.31872 m였다.
- 각 조건을 두 번씩 재생한 298주기에서 제어 응답 최대는 관측만 87.68 ms, 참값 89.05 ms, 참값과 추정값 동시 계산 89.14 ms였다. 후처리까지 포함하면 각각 4회가 100 ms를 넘었다. 보조 프로세스 자체의 초과는 참값 3회, 동시 계산 9회였다. 동시 계산이 명령 기록보다 먼저 끝난 횟수는 36/298회였다. 명령을 내보내기 전에 검사 결과를 받는다는 보장은 없다. 실제로 충돌할지도 전부 `UNKNOWN`으로 남는다.

근거는 같은 연구의 `design/LINK.ko.md`, `raw/link`, `raw/link_tail`, `results/link`다. 다른 작업과 겹쳐 14주기에서 중단된 첫 `paired1`은 별도 보존했다. 완료한 두 번째 기록에 섞지 않았다.

<a id="tracker-time"></a>

#### 보고 시각과 실제 스캔 시각이 달랐던 이유

새 레이저 스캔이 없어도 R8은 이전 정보로 지금 위치를 예측한다. 그 예측에 지금 시각을 붙인다. 이 사본의 `last_update_stamp`와 제어 시각의 차이는 확정 트랙 47개에서 모두 0이었다. 그러나 `paired0.jsonl`의 149주기 중 새 스캔은 76회, 중간 예측은 73회였다. 트랙이 하나라도 있던 주기는 95회였다. 확정 트랙 47개 중 23개는 `scan_stamp`가 100 ms 전이었다. 가장 최근 스캔에 해당 물체가 잡혔는지도 별도로 확인해야 한다.

지도에 고정된 좌표에서 위치 두 값과 속도 두 값을 $(x,y,v_x,v_y)$ 순서로 둔다. 위치 변화율은 속도이고($\dot p=v$) 속도는 시간이 지나면서 줄어든다($\dot v=-0.35v$). MATLAB `c2d`로 상태 전이를 구하고 연속 잡음의 영향을 적분한 뒤 `trackingKF`로 공분산을 대조했다. 가속도 잡음 세기 0.30 m²/s³에 배수 1과 3을 적용했다.

- 시간 10개 × 47개 × 배수 2개의 940건에서 보관한 고정 모형과 상태·공분산 성분 차이는 $10^{-9}$ 이하였다. 중간 예측 23개 중 직전 확정 트랙의 공분산에서 시작해 배수 1과 일치한 경우는 14개, 3과 일치한 경우는 9개다. 두 값 중 계산이 맞는 쪽을 확인했다. 그때 프로그램이 실제로 고른 배수와 왕복 모형을 켰는지는 기록에 없다.
- 보고 반경에 $3\sqrt{\lambda_{\max}(P_{xy})}$를 더해도 88·89·90번은 현재 원 전체를 덮지 못했다. $P_{xy}$는 위치 추정의 불확실성을 나타내는 행렬이다. 그중 가장 불확실한 방향의 표준편차를 3배 해 보탠 것이다. 이를 확률적인 보장으로 쓸 수 없다. 89번은 0.318720 m가 더 필요했지만 추가분은 0.157422 m였다. 알려진 운동식을 0.3 s 연장했을 때 최대 위치 오차는 0.442306 m였고 배수 1·3에서 각각 2·1개를 덮지 못했다.
- `_kf_predict`의 `round(dt,4)`는 시간 간격이 조금 달라도 같은 전이행렬을 재사용할 수 있다. 저장된 비동결·비조화 대조 1,316건 중 376건이 $10^{-9}$을 넘었다. 0.100000 s가 저장된 상태에서 0.099951·0.100049 s이면 각 94/94건, 0.130001·0.130049 s의 순서를 바꾸면 뒤쪽 호출에서 차이가 났다. 상태·공분산의 최대 성분 차이는 각각 $3.54\times10^{-5}$, $3.98\times10^{-5}$ 미만이다. 실제 합성 이력의 0.1·0.2 s 대비 시차는 $2.84\times10^{-15}$ s 미만이다. 이 반례로 앞의 위치 오차가 발생했다고 볼 근거는 없다.

검산 대상은 같은 연구의 `design/TRACK.ko.md`·`STAMP.ko.md`, `raw/link/paired0.jsonl`, `results/track/checked.csv`·`timestamp.csv`와 `results/stamps/extrapolations.csv`다.

#### 추정한 조건을 만족하고도 두 원이 겹친 사례

47주기에서 추정 명령은 참값 조건을 통과했지만 9개 주기에서는 추정값으로 허용한 다른 명령 중 참값 기준을 벗어나는 명령이 있었다. `SENSING.ko.md`의 별도 합성 시험은 시드 354071·869119의 512장면(서로 다른 입력 504개)에 반경 0.21 m인 등속 원 하나를 뒀다. 5 Hz 스캔 360광선, 잡음 유무(거리 표준편차 0.01 m·결측 6%), 경과 0·100 ms로 2,048개를 비교했다. 60개는 확정 트랙이 없었다.

|기간|참값으로 구한 명령 중 겹침|추정 명령 중 겹침|참값으로 오차를 보충한 명령 중 겹침|
|-|-:|-:|-:|
|0.1 s|0/1,016|4/1,002|0/923|
|0.3 s·100/150/200 ms에 0 전환|0/826|4/816|0/766|

- 8건 모두 잡음을 넣은 조건에서 겹쳤다. 한 주기의 4건 모두, 세 주기의 1건은 100 ms 뒤의 추정이었다. MATLAB에서 5,349개 명령의 0.5 ms 간격과 대안의 경계를 검산했다. 같은 조건에서 3건은 다른 명령으로 피할 수 있었다. 4건은 도달 가능한 원 중심의 범위, 070번은 바퀴 한계 $|v|+0.08|\omega|\le0.22$까지 적용하면 지정한 전환에서 분리를 유지할 수 없었다.
- `OBSERVABLE.ko.md`에서는 스캔 6장을 한 방향으로 투영했다. 이 방향에서 지금 거리는 최소 $L$, $\Delta$초 전 거리는 최대 $U_\Delta$다. 가속도 한계 $A=0.343$ m/s²에서 접근 속도 상한은 $\min_\Delta((U_\Delta-L)/\Delta+A\Delta/2)$다. 기존 잡음군 1,024개에서 한·세 주기 출력이 492·401개에서 59·58개로 줄었다. **위 8건은 초기 분리 미입증 7건과 해 없음 1건**이다.
- 추가 256장면 × 오차 3종 × 시각 2개에서 328개는 처음부터 분리를 확인하지 못했다. 한·세 주기 출력은 525·494개였다. 이동 원 하나와 반경을 안다는 가정이 필요하다. 별도 반례에서 중심 거리 0.119 m, 반경 0.6 mm의 두 번째 원은 최소 측정 거리 안에 숨어 스캔이 같았다. 0.2 m/s로 전진하면 간격 0.4 mm가 2 ms 만에 사라진다.

<a id="soft-candidate"></a>

### 7.13 기존 Soft CBF를 유지한 후속 후보 (2026-12-15–16)

Robust CBF를 연구하는 동안 별도 후보에서는 R8이 쓰던 앞뒤 원 2개와 Soft CBF를 그대로 두었다. Phase 4 모델과 점수 기준도 유지했다. 통신이 끊겼다고 판단하는 시점, 걸린 시간의 측정법, 숫자 계산을 고쳤다. `soft_recovery_candidate_20261215_2225`의 `baseline`은 R8 제어 코드의 사본이다. 이 이름을 단순 역추적 전략인 Baseline과 구별한다. `dev1`부터 이어지는 개발판은 §7.7의 본실험에 넣지 않았다.

#### 명령이 늦거나 관측 근거가 낡았을 때

- **통신과 정지.** 같은 연결 신호가 여러 번 와도 새 신호로 세지 않는다. 실물 모드에서는 시스템 시각을 고쳐도 뒤로 가지 않는 시계로 단절 시간을 잰다. 센서가 찍은 시각은 ROS 시계와 비교한다. 검사 사이에 제한 시간을 넘겼다면 다음 검사 직전에 신호를 받아도 정지 전환을 먼저 처리한다. 중복·역순 위치와 스캔은 유효 관측 시각을 갱신하지 않는다.
- **제어 기한.** 타이머 진입 전의 대기와 입력 처리도 로봇의 반응을 늦춘다. 원래 시작할 때보다 얼마나 늦었는지, 타이머가 밀려 여러 주기를 한 번에 처리했는지, 명령 쓰기가 끝났을 때도 기한 안이었는지 따로 기록한다. 한 주기를 건너뛰고 0.125 m/s를 내던 동기 시험 사례는 교정 후 해당 시점에 정지하고 다음 주기에 재개했다. 늦은 정지도 기한 초과로 센다.
- **도킹.** 같은 ID가 한 번만 보여야 한다. 볼록한 네 모서리, 각 모서리의 양의 깊이, 표지가 향한 면, 최대 재투영 오차 3 px 이하를 검사한다. 도킹을 요청하기 전의 영상이나 현재보다 0.5 s 넘게 오래된 영상은 쓰지 않는다. 영상 시각이 0.1 s 넘게 앞서도 제외한다. 완료 메시지 수신 측도 정렬 10프레임 이상과 $|t_x|\le0.02$ m, $|t_z-0.20|\le0.02$ m, $|\mathrm{yaw}|\le0.05$ rad를 확인한다. 표지 좌표의 정렬 판정과 실제 출발점 오차는 다른 값이다.
- **인식과 재생.** 0.30 이상이 강한 관측이다. 디코더는 0.22 초과만 통과시킨다. 추적기는 0.22 이상 0.30 미만인 저상 물체만 보조 관측으로 쓴다. 보조 관측으로 처음 확정할 때는 마지막 강한 관측이 0.5 s 이내여야 한다. 수명은 강한 관측을 기준으로 계산한다. 격자 연결성은 독립적인 상하좌우 4방향 너비 우선 탐색으로 대조했다. 레이저 메시지의 직렬화 차이는 유한값·NaN·양과 음의 무한대와 자료형을 교차해 검사했다. `float32` 스칼라 형식과 누락된 시험 자료·압축 도구를 분리해 교정했다.

#### 같은 시드를 재사용한 개발 시험

`dev3`의 `sim/runs/pilot1`은 §7.5와 같은 두 시드로 수행했다. 입력 목록 240항목을 대조했다. 방향은 처음 바라본 곳을 0°로 두고 마지막에 어느 쪽으로 얼마나 돌아섰는지 나타낸다. 이 값은 판정에 쓰지 않았다.

|환경과 개발 시드|전략|경과|추정 오차|물리 오차|방향|접촉/근접|최소 간격|엄격 복귀|
|-|-|-:|-:|-:|-:|-:|-:|-|
|House 5127|Baseline|124.5 s|0.097 m|0.112 m|+6.01°|0/2|6.27 mm|성공|
|House 5127|Phase 4|91.6 s|0.093 m|0.082 m|+6.66°|0/0|77.24 mm|성공|
|Crossfire 15127|Baseline|87.9 s|0.094 m|6.892 m|−96.74°|1,027/4|0 mm|실패|
|Crossfire 15127|Phase 4|55.5 s|0.091 m|0.099 m|+6.37°|0/0|77.44 mm|성공|

Crossfire Baseline에서 첫 접촉을 기록한 1 ms 구간의 끝은 27.886 s였고 누적 접촉은 25.595 s였다. 네 기록의 제어 3,595주기와 1 ms 단위 물리 기록을 다시 셌다. 차체 위쪽이 아래를 향한 구간과 5,668개 표본의 시각은 §7.5와 같았다. 나머지 세 기록은 모두 수직축 내적이 양수였다. 이전 R8의 1,025건과 여기의 1,027건은 서로 다른 실행에서 발생했다. 동일 시드를 재사용한 결과이므로 두 표를 독립 표본으로 더하지 않는다.

#### 7개 인식 조건을 다시 비교한 결과

`logs/models_1.log`에서 FP32 NCNN 5종과 v5의 수평 반사·면적 보간 변형을 비교했다. 같은 입력 영상의 픽셀 해시를 대조했다. G4에서 기준 거리 대비 중앙값 오차가 ±10% 이내이고 대상이 발행돼야 통과다. G5는 빈 장면에서 발행이 없어야 한다. 현장 영상에는 어떤 상자가 실제 물체인지 표시한 정답이 없다. 물체가 하나라도 나온 화면 수와 바닥 위치까지 구한 상자 수를 나눠 센다.

|모델·처리|G4 통과/4|1.214 m 물체 검출/9|1.821 m 사람 거리 오차|G5 후보/83|배낭 구간/55·유효 상자|의자 구간/31·유효 상자|
|-|-:|-:|-:|-:|-:|-:|
|v5 best|3|0|−6.93%|3|52·53|24·24|
|v3 last|4|9|−0.73%|3|6·6|14·16|
|v3 best|2|0|−16.92%|3|6·6|14·17|
|v3 epoch 80|2|0|−10.18%|2|8·8|11·13|
|v4 best|3|9|−11.75%|0|40·41|0·0|
|v5 수평 반사 후 복원|3|0|−6.83%|4|45·47|31·33|
|v5 면적 보간|3|0|−7.23%|3|53·54|24·24|

- G4와 G5는 약한 후보를 포함한 프레임 수다. G5 발행은 모두 0건이었다. 현장은 매 프레임에서 저상 장애물 점수 0.30 이상을 세었다. 유효 상자에는 하단이 잘려도 바닥 투영을 통과한 상자가 포함된다. 예를 들어 v5 배낭 구간은 78개 중 25개를 하향각 조건으로 제외했고, 남은 53개 중 11개는 하단이 잘렸다.
- 6프레임마다 고른 대조도 별도 계산했다. v5에서 배낭은 9/10프레임, 의자는 4/6프레임이었다. v3 last는 G4를 모두 통과했지만 현장 두 구간의 검출 빈도가 낮아졌다. G4·G5를 통과하면서 v5의 두 현장 구간 검출 빈도와 유효 투영 수를 유지한 조건은 **0/7개**다. 이 비교로 특정 물체의 재현율이나 새 환경의 mAP를 알 수 없다.

<a id="yolo-boxes"></a>

#### 시험 1,572장과 별도 환경 106장의 예측 상자를 다시 채점한 결과

앞의 현장 두 구간은 검출 빈도를 보여 준다. 어떤 물체를 어디서 맞혔는지 평가하려면 정답 상자가 필요하다. 이 자료에는 같은 연구의 `validation/ap.md` 기준을 썼다. 이미 v5 선택에 참고한 시험 자료를 다시 썼으므로 미공개 시험에 대한 성적은 아니다.

**두 가지 ‘106장’의 차이.** [v4와 v5의 구성](#yolo-boxes-data)을 파일별로 대조했다. 시험 1,572장은 영상과 정답이 모두 같다. 낮은 장애물 1,190개, 사람 1,103개다. 별도 환경 `val_ood`는 양쪽에 106장씩 있다. 파일 해시(SHA-256)가 같은 38장의 정답은 모두 같았다. 나머지 68장씩은 서로 다른 사진이다. 물체 수는 v4용 자료에서 309·55개, v5용에서 143·142개다. 아래 표의 별도 환경은 **네 모델 모두 v5용 자료**다.

- v5의 학습·검증·시험·별도 환경 합계 10,636장에서 파일과 복원한 BGR 픽셀은 각각 모두 달랐다. 영상 크기를 9×8로 줄여 가로로 이웃한 칸의 밝기를 비교했다. 이렇게 만든 64비트 dHash가 2자리 이하로 다른 사진 쌍을 서로 다른 집합에서 찾았다. 학습–시험 26쌍, 학습–별도 환경 17쌍, 시험–검증 3쌍이다. 창·계단처럼 구도만 비슷한 사례와 의자 위치와 배경이 반복되는 구도가 섞여 있다. 물체·촬영 시퀀스 단위의 독립성은 미확인이다.
- 서버 CPU에서 PyTorch(PT)는 Ultralytics 8.4.212, 배치 16에 종횡비를 고려한 여백을 썼다. NCNN은 2스레드 FP32, 416×416 정사각형이다. NCNN에서 점수가 0.001을 넘는 상자를 골랐다. 같은 종류에서 더 높은 점수의 상자와 겹치는 비율(IoU)이 0.70을 넘으면 지웠다. 이 중복 제거(NMS) 뒤 한 장에 최대 300개를 남겼다.
- 한 사진에서 점수가 높은 상자부터 같은 종류의 미사용 정답 중 IoU가 가장 큰 것과 연결했다. 0.50부터 0.95까지 0.05씩 기준을 올리며 매번 새로 연결했다. 재현율별로 그 이상에서 얻은 가장 높은 정밀도를 구했다. 101점에서 사다리꼴 넓이를 합쳐 AP를 계산했다. 아래 각 칸은 mAP50 / mAP50-95다.

|모델과 NCNN 가중치 해시 앞 8자리|PT 시험|NCNN 시험|NCNN 별도 환경|
|-|-:|-:|-:|
|v3 best `2d5cbc38`|0.7942/0.5203|0.7866/0.5249|0.1037/0.0479|
|v3 last `cfdac091`|0.8012/0.5328|0.7891/0.5291|0.0845/0.0364|
|v4 best `b9668ba6`|0.8041/0.5383|0.7899/0.5311|0.4146/0.2601|
|v5 best `880634b4`|0.7901/0.5254|0.7731/0.5195|0.9016/0.6753|

**교체 판단은 기준 모델에 따라 달라진다.** v3 best에서 v5로 바꾸면 시험 mAP50이 PT에서 0.4058%p, NCNN에서 1.3455%p 낮아진다. 둘 다 기존 허용폭 1.5%p 이내다. Pi에서 전에 쓴 v3 last와 비교하면 NCNN에서는 1.5950%p 떨어져 그 폭을 넘는다. 원래 선정 기준은 v3 best였다. 이전 [종이상자 누락][r7]과 현장 검출 빈도도 각각 남는다.

- 출력 경로와 여백을 분리한 `heads1`에서 PT 시험 mAP50을 비교했다. 먼저 기본 후처리를 썼다. 다음에는 모델이 최종 상자를 내는 방식(end-to-end)을 썼다. 각각 직사각형 여백, 정사각형 여백 순이다. v3 best는 0.7942·0.7864·0.7870·0.7793, v5는 0.7901·0.7734·0.7789·0.7633이었다. 같은 정사각형 입력과 후처리를 쓴 PT 내보내기 경로와 NCNN의 차이는 네 모델에서 0.000004 미만이다. 원래 두 열의 차이 전체를 변환 오차로 돌릴 수 없다.
- MATLAB에서 `vision_data/sample1`의 정답, `vision_out/pt_all1`의 상자와 `ncnn_all1`·`expraw1`의 출력을 계산했다. 같은 사진을 여러 조건으로 평가했다. 20개 조합에서 예측 상자 277,745개를 다시 판정했다. 맞혔는지 여부가 달라진 상자는 0개였다. 면적이 양수인 상자의 `bboxOverlapRatio` 대조 오차는 최대 4.82×10⁻⁷ 이내였다. PT 정답을 원래 크기로 돌린 좌표는 최대 0.000108 px 차이로 대조 기준 0.0001 px를 넘었다. **좌표 일치 기준은 미달**이다. 저장된 평가 좌표에서 AP·정밀도·재현율의 차이는 2.23×10⁻¹⁶ 미만이다.

**고정 문턱의 성적.** NCNN에서 NMS 0.70 뒤 최대 50개 중 점수 0.30 이상만 남기고 IoU 0.50으로 비교했다. 앞선 평가표는 여러 문턱에서 두 종류의 평균 F1을 평활화해 가장 높은 지점을 골랐다. 아래는 문턱을 미리 고정했다. 추적·발행 이전의 v5 결과다.

|정답 종류|시험 정탐/오탐/누락|정밀도/재현율/F1|별도 환경 정탐/오탐/누락|
|-|-:|-:|-:|
|낮은 장애물|828/233/362|0.7804/0.6958/0.7357|127/10/16|
|사람|800/87/303|0.9019/0.7253/0.8040|119/25/23|

- 시험의 원영상 정답 면적을 32²·96² px²로 나눴다. 작은 순으로 정탐 수 / 정답 수는 낮은 장애물 251/431·401/529·176/230, 사람 0/82·108/236·692/785다. 짧은 변이 긴 변의 0.2배 이하인 물체는 각각 62/97·9/18이다. 8비트 평균 밝기 64 미만은 2/6·0/0, 64 이상 160 미만은 824/1,181·793/1,096, 160 이상은 2/3·7/7이다. 0/0은 해당 정답이 하나도 없다는 뜻이다. 양 끝 밝기 구간은 표본이 부족하다.
- 점수 문턱 5개와 NMS 기준 3개를 조합해 판정이 얼마나 달라지는지 살폈다. 두 종류를 합쳐 점수 0.30 초과에서 NMS를 0.50·0.70·0.90으로 바꾸면 정탐/오탐/누락이 1,625/295/668·1,628/320/665·1,634/851/659다. NMS 0.70에서 점수 0.22·0.25·0.40·0.50 초과는 1,667/436/626·1,651/389/642·1,576/219/717·1,506/144/787이다. 이 시험으로 운용 문턱을 다시 고르지 않았다.

#### Pi에서 예정 시각을 기준으로 다시 잰 결과

`dev4` 시험 목록 183항목과 `raw/d4_*.jsonl`을 대조했다. 제어 함수 안에서 쓴 시간을 먼저 잰다. 그보다 앞서 기다리거나 센서 입력을 처리한 시간까지 더한 값이 응답 시간이다. 명령은 메모리에 기록했다. 811주기는 녹화 입력 재생이며 149주기는 별도의 횡단·비상 기동 이력이다. 백분위수는 각각 선형 보간과 최근접 순위를 썼다. 100 ms를 넘기면 초과다.

|기록과 부하|주기|제어 초과|응답 p95/최대(ms)|응답 초과|늦은 명령/그중 비영|
|-|-:|-:|-:|-:|-:|
|`d4_pair_base` R8 사본 + YOLO, 4코어 공유|811|3|82.64/110.69|11|11/8|
|`d4_pair_cand` dev4 + YOLO, 4코어 공유|811|0|71.65/101.20|2|2/0|
|`d4_pair_sep` dev4 + YOLO, 코어 분리|811|0|60.11/79.39|0|0/0|
|`d4_x0_r2` dev4 복귀 단독|149|0|66.51/76.69|0|0/0|
|`d4_x1` dev4 + YOLO, 코어 분리|149|8|104.04/125.53|10|10/0|

- 둘을 분리할 때는 YOLO 카메라 처리에 코어 0·1을, 복귀 계산에 2·3을 배정했다. 두 149주기 기록에서 `DASH_EVAC` 41회와 `RETREAT` 16회가 각각 실행됐다. `d4_x1`의 내부 기한 위반 계수는 7이었다. 외부에서 센 제어 초과 8회, 응답 초과 10회와 기준 시점이 다르다. 늦은 명령 10개가 모두 정지였어도 요구한 0회를 충족하지 못했다.
- 811주기에서 R8 사본의 무발행은 32회였다. 그중 30회는 수동 조종 상태였다. 두 dev4 기록은 각각 30회 모두 수동 조종 상태였다. 한편 별도 합성 통신 시험 `d4_joint`는 296주기에 명령 234개를 기록했다. 내부 예정 시각 초과 계수와 병합 계수가 남았다. 이 기록에는 같은 형식의 명령별 절대 시각이 없다.
- 각 조건은 개발 관찰 1회다. 다른 작업을 감지해 중단한 `d4_x0`(0주기), `d4_x0_r1`(4주기), `d4_pair_r`(0주기)는 별도로 보존했다. 조건마다 최소 3블록을 비교해야 한다. 보드에서 시간을 잰 뒤에도 실제 로봇의 회전과 제동을 확인해야 한다.

#### 비상 기동 계산을 바꾼 dev6의 Pi 재생

`dev6`에서는 바퀴가 낼 수 있는 힘을 1 ms마다 계산하는 부분을 C로 옮겼다. Pi의 `d6_probe1`은 기록된 호출 인수 189개와 추가 70개(시드 312811)로 426,122단계를 대조했다. 이 중 기존 입력은 351,421단계였다. Python과의 바이트 비교를 통과했고 네 재생 모두 복귀 프로세스가 라이브러리를 불러온 기록이 있다. **계산이 일치해도 [관성 가정](#ode-mass)은 남는다.**

|Pi 코어 분리 조건|주기|응답 p95/최대(ms)|제어 초과/응답 초과|명령 수/늦은 명령|
|-|-:|-:|-:|-:|
|`d4_pair_r2` 일반 단독|811|44.05/56.33|0/0|781/0|
|`d6_pair` 일반 + YOLO|811|64.22/94.70|0/0|781/0|
|`d6_x0` 횡단 단독|149|49.60/55.00|0/0|149/0|
|`d6_x1` 횡단 + YOLO|149|79.67/92.43|0/0|149/0|
|`d4_stress` 전진 집중 부하 단독|360|88.69/99.93|0/0|360/0|
|`d6_stress` 전진 집중 부하 단독|360|64.80/75.61|0/0|360/0|

- 횡단 시험의 `replay.input`에 코드가 들어 있어 코드를 바꾸면 파일 해시도 달라진다. 프레임·모델·설정은 일치했다. 추적기, CBF, 기동 스케줄러가 함께 바뀌었다. C 확장만의 시간 차이는 분리하지 못했다.
- 일반 동시 재생에서 `d4_pair_sep`와 `d6_pair`의 속도 명령은 같았다. 횡단 단독도 같았지만 **횡단 동시 재생은 149주기 중 39주기에서 달랐다.** dev4의 늦은 정지 10회가 dev6에서는 이동으로 바뀌었다. 나머지 29회는 양쪽 모두 기한 안에 이동 명령을 냈지만 값이 달랐다. 다음 위치는 기록을 따라가므로 실제 경로의 변화를 알 수 없다.
- 집중 부하는 전진 2.4·2.5 각각 처음 9주기에 0·35 ms 지연을 주고 10회씩 반복했다. 35 ms 조건의 최대 응답은 99.930·75.613 ms다. 같은 부하를 한 번씩 기록했다. 요구한 3블록에서 결과가 반복되는지는 확인하지 못했다.

#### Soft 최적화의 수치 오류와 남은 회귀 실패

1. **충분히 줄어든 비용을 놓친 경우.** 새 명령에서 비용이 실제로 줄어도 두 값을 반올림하면 차이가 사라졌다. 이 때문에 개선 폭을 확인하는 Armijo 검사가 새 명령을 거부했다. 기울기와 2차 나머지로 변화량을 직접 계산했다. 초기 잔차 실패는 2,304건 중 1건과 120,000건 중 6건이었다. 수정 뒤 7개 실패 입력과 2,304건을 다시 확인했다. 120,000건 전체의 수정 후 0건은 집계 기록으로 확인했다. 전체 개별 입력이 남은 결과와 구별한다.
2. **속도 상자 경계.** 명령이 허용 한계 바로 안쪽에 있으면 양쪽으로 조금씩 움직일 수 있다. 그 점을 한계에 닿은 것으로 처리하면 한쪽으로 더 나아질 여지가 있어도 기울기를 0으로 볼 수 있다. 좁은 상자 8건에서 dev4의 잔차는 0이었지만 독립 계산은 모두 $10^{-9}$을 넘었다. 경계 판정만 바꾼 중간판은 120,000건 중 83건에서 실패했다. 한계에 도달한 좌표를 직접 저장하도록 다시 고쳤다.
3. **같은 83건의 재검산.** dev4의 자체 잔차는 모두 $10^{-9}$ 이내였지만 독립 기준으로는 80건이 넘었다. 정확한 위치와의 차이는 최대 $2.22\times10^{-16}$이었다. 중간판의 실패와 구별한다. 최종 경계 교정 직후의 같은 83건은 독립 잔차 초과가 0건이었다. 전체 120,000건의 재검사도 기록상 초과 0건이다. 이 수치는 최적화 문제의 해에 대한 판정이다.
4. **실제 제어 계산의 행.** `capture4.log`의 779회, 21,842행에서는 원행 위반이 $10^{-9}$을 넘은 호출이 없었다. `trace_x4.log`의 338회, 5,434행에서는 284회였다. 후보 선택 전에 계산한 명령도 포함한다. Soft가 허용한 완화량과 실제로 보낸 명령의 물리 접촉은 따로 평가한다.

전체 시험의 통과/실패는 R8 원문 사본 1,064/58, dev1 1,157/42, dev2 1,212/7, dev5 1,253/5였다. 시험 자체와 사전 조건도 달라졌다. dev5는 경계 교정과 추적기 계산 재사용을 포함한다. `logs/full_dev5.log`에서 격자 계획과 모의 시계 관련 3건, Step B 추가 지연 1.028 ms(기준 1.0 ms 미만), 학생 모델 CPU p95 0.1863 ms(기준 0.15 ms 이하)가 실패했다. 버전별 추가 교정 결과가 있어도 이 실행의 실패는 유지한다.

#### 짧은 시간 간격의 추적 오차와 dev7의 검증 범위

[독립 연구에서 드러난 시간 간격 문제](#tracker-time)는 `dev6`에도 있었다. 물체의 속도가 점차 줄어드는 모형을 쓴다. 감쇠율과 시간의 곱 $u=bt$가 작을 때 비슷한 두 지숫값을 빼면 작은 차이를 잃기 쉽다. dev6는 $u<0.001$에서 잡음 항을 감쇠가 없는 식으로 근사했다. dev7은 $u<0.03$에서 `expm1`과 급수로 계산한다. 예측에 쓴 시간 간격을 소수 넷째 자리로 반올림해 재사용하던 부분도 바꿨다.

- `logs/track_host6_1.log`와 `track_host7_1.log`의 입력은 감쇠율 0.35·0.000001·0.01·2 s⁻¹, 잡음 강도 0.30·0.90 m²/s³ 등을 포함한다. 시간에 따라 쌓이는 잡음의 크기와 상관관계를 행렬지수로 구하고, 32점 수치적분으로 다시 구했다. 원소별 허용오차는 $10^{-10}+10^{-9}|x|$로 참조값 $x$에 따라 정했다.
- 잡음·예측 공분산은 각각 dev6에서 77/234건, dev7에서 0/234건이 기준을 넘었다. 감쇠·왕복 모형의 가중치 7개에서 중심 또는 표준편차가 벗어난 경우는 183/1,638건에서 0/1,638건이 됐다. 같은 시간을 다른 순서로 요청한 8쌍에서 비트가 달라진 경우는 예측 4쌍·외삽 3쌍에서 모두 0쌍으로 줄었다. **이 값은 모형 계산의 일치도다.** 실제 물체를 얼마나 자주 놓치는지는 별도 문제다.
- `logs/full_dev7.log`에는 1,266건 통과와 4건 실패가 남아 있다. 격자·모의 시계 3건과 Step B의 1.0016 ms다. 이 실행으로 dev6의 Pi 지연 결과를 대체하지 않는다.

#### dev8의 영상 처리와 dev9의 도착 판정

- dev6의 `d6_pair`에서 작업 시작 165회의 간격을 100 ms 단위로 반올림하면 400 ms가 23개, 500 ms가 141개였다. 처리 결과를 거두고 새 영상을 넘기는 사이에 대기 영상이 바뀌거나, 보낼 시각을 놓치는 문제가 있었다. dev8은 다음 허용 시각에 타이머를 걸었다. `release_cam_green` 78건은 통과했다. Pi의 `d8_link`와 재시도는 다른 작업을 감지해 중단했다.
- dev9는 스캔 정합을 켰을 때 정지 확인(기본 오도메트리 3표본) 뒤 출발 스캔과 현재 스캔을 비교한다. 측정한 자세를 그대로 두고 양쪽에서 서로 가장 가까운 점을 찾는다. 0.20 m 미만이 각 25점 이상·65% 이상, 평균 0.08 m 이하, 튀는 점 비율 3% 미만이어야 한다. 두 축도 구분해야 한다(선분 10개 이상·최소 고윳값 0.055 이상).
- `observer1`의 정렬 중 209쌍을 다시 계산했다. Crossfire Baseline은 0/51쌍, 다른 세 기록은 158/158쌍이 통과했다. 같은 시드를 쓴 `pilot2`와 `pilot3`은 각각 3,641주기다. 두 기록에서 Crossfire Baseline은 물리 오차 6.891971 m·추정 0.094338 m·접촉 1,027건이 그대로였다. 종료가 `MISSION_COMPLETE`에서 `RECOVERY_FAILED`로 바뀌었다. 다른 세 기록은 모두 엄격 통과했다. 비슷한 구조의 다른 장소까지 구별할 수 있는지는 미검증이다.
- dev9의 A\* 저장 격자 512개 중 415개에서 길이 연결됐다. 목표까지 남은 거리의 추정값에 곱하는 가중치를 0·1·1.25·1.75로 설정했을 때 최단 비용을 넘긴 경우는 각각 0·0·12·49개였다. 1.75에서 최대 1.1402배였다. `astargraph9`의 결과이며 전체 지도에 대한 보장은 없다.

#### dev10 직전의 Step B 계산 시간

한 번에 150회씩 시간을 재서 평균을 냈다. 동적 지도를 만들 때 더 걸린 시간에 궤적 예측과 횡단 판단 시간을 더했다. 1.0 ms 미만은 `step_diag9`에서 3/12회였다. `step_diag10a`는 경로 계산에 쓸 값만 남기다 `is_harmonic`을 빠뜨려 중단됐다. `step_diag10b`는 12/12회(최대 0.999018 ms)였다. 이 중간판과 dev10은 추적기 파일이 다르다. 기능 검사에서 처음 4건, 이어서 44건 중 4건, 누락을 확인한 4건 중 2건이 실패했다. 교정 뒤 dev10과 같은 추적기로 `sweep_reduced_green2` 46건을 통과했다. 기준 시각까지 dev10의 반복 지연 검증은 끝나지 않았다.

<a id="independent-matlab"></a>

### 7.14 원자료에서 다시 계산한 결과와 실행 환경의 영향

#### 무엇을 독립적으로 확인했는가

실험 때 쓴 코드가 낸 결론을 확인하려고 호스트 `scislab-v100`의 MATLAB R2025b Update 7에서 입력 자료부터 다시 계산했다. 12월 15일 초기에는 일부 제품이 라이선스 조회에만 나타났다. 16일에는 MATLAB MCP로 새 세션을 열고 13개 제품의 함수별 반환값을 확인했다. 설치 시점에 따라 실행 가능한 검산이 달랐다. Simulink 제동 연구는 [§7.11](#independent-cbf)의 저장된 상태열을 읽어 비교했다.

|근거|독립 계산|남는 한계|
|-|-|-|
|[과거 150회 비교][r2]|종료 좌표에서 출발점까지의 거리, 감은 요각 차이, 도착·충돌·통과 횟수와 불일치 쌍을 다시 셌다.|반올림된 좌표와 거리의 차이는 0.723 mm 이내였다. 초기 Baseline의 최소 잔해 거리 6건은 0.265 m로 저장돼 반올림 전 경계의 어느 쪽이었는지 알 수 없다. 당시 플래그를 보존했다.|
|[R8 개발 4건][r5]과 [Soft 후보][r9]|로봇이 복귀를 마쳤다고 알린 순간의 실제 위치와 그때까지의 접촉을 물리 엔진이 1 ms마다 남긴 값으로 확인했다.|개발 시드를 다시 썼다. 논문·포스터의 그림과 같은 주행을 다른 각도에서 본 자료까지 독립 표본으로 더하지 않았다.|
|[카메라][r7]|렌즈 방향을 반영한 지면 교차점, G4·G5 프레임별 관측, 점수와 발행을 대조했다.|기존 전체 시험의 클래스별 AP 평균은 보고값과 최대 0.00005 차이다. 당시 모든 예측 상자의 원본은 미확인이다. 후속 [시험 1,572장과 별도 환경 106장](#yolo-boxes), 아래 80장은 각 실행의 예측과 정답으로 AP를 다시 계산했다.|
|[Pi](#r8-pi)와 [감시기](#pi-replay-audit)|예정 시각, 실제 시작, 명령 기록, 반환, 후처리 시각을 분리해 지연 분포와 기한 초과를 셌다.|같은 장면의 연속 주기와 반복 측정을 서로 독립인 복귀 시도로 취급하지 않았다. 실제 모터 반응은 확인하지 못했다.|
|[장벽식][r8]과 [축약](#robust-pi)|로봇이 돌면서 움직일 때 앞뒤 원이 움직이는 속도를 미분해 식의 부호를 확인했다. 조건을 줄이기 전후에 명령, 비용, 각 조건의 영향을 나타내는 승수를 비교했다.|수치 계산이 아주 작은 양의 위반을 놓칠 수 있다. 수식이 맞아도 입력 오차와 지연이 가정 범위에 있어야 한다.|

- 각 기능이 실제로 실행되는지 확인할 때는 `quadprog`, `sym`, `bootci`, `imgaussfilt`, `bboxOverlapRatio`, `dlarray`, `ss`, `rigidBodyTree`, `plannerAStarGrid`, `trackingKF`, `ros2message`, `gpuDeviceCount`, `sim`을 썼다. 이 호출만으로 기존 모델을 다시 학습하거나 로봇을 움직인 결과를 얻을 수는 없다.
- 고정 입력과 센서 입력을 재생한 기록에서 각각 149주기를 읽었다. 저장된 이진수를 분수로 바꿔 Soft 비용과 속도별 기울기를 구했다. 속도 경계에서 기울기를 자르기 전 값이다. 298건에서 반올림한 참조값과 저장된 자동미분 결과의 최대 절대차는 $4.55\times10^{-13}$ 미만이다. 경계에서 투영한 결과는 아래에서 별도로 다룬다.

**MATLAB 미검증 범위.** 예전 YOLO 시험에서 사진마다 나온 예측 상자를 모두 확보하지 못했다. 어떤 상자가 정답과 맞았는지, 그때의 AP 곡선이 어땠는지 다시 계산할 수 없었다. 초기 시험의 반올림 전 거리와 실주행 중 모터가 명령에 반응한 시각도 자료가 부족하다. 모델을 다시 학습하거나 실행하지 않았고 새로 주행하지도 않았다.

#### 하드 제약은 해의 유무와 수치 풀이를 따로 판정한다

$A x\le b$에서 $x$는 속도 명령, $u$는 원래 요청한 명령, $Q$는 양의 정부호인 대각 가중치다. 비용은 $J(x)=(x-u)^\top Q(x-u)/2$다. $r=Ax-b$를 **줄이기 전 모든 행**에서 다시 계산한다.

$$
\begin{aligned}
r&\le 0,\quad \lambda\ge 0,\quad
Q(x-u)+A^\top\lambda=0,\quad \lambda_i r_i=0,\\
A^\top y&=0,\quad y\ge 0,\quad b^\top y<0.
\end{aligned}
$$

- 첫 줄은 명령 하나가 제약을 지키면서 비용도 가장 낮은지 확인하는 KKT 조건이다. 둘째 줄의 가중치 $y$를 찾아 조건들을 더하면 $0<0$이라는 모순이 생긴다. 이때는 가능한 명령이 없고, 이를 보이는 $y$를 Farkas 증인이라 부른다. 풀이가 멈췄다는 정보만으로 둘째 줄을 대신할 수 없다.
- 유리수 계수와 증인을 대조한 6,556장면은 기존 36개와 추가 6,520개다. 장면별 `single`·`common`·`jitter3`·`jitter4`를 따로 세면 26,224문제, 2,460,248행이다. KKT 13,551건과 불능 12,673건을 확인했다. 하나의 장면을 여러 조건으로 계산했으므로 이 수를 독립 주행 횟수로 읽을 수 없다.
- 기존 36개의 `common`은 104행과 40행 각각에서 가능 18건, 불능 18건이었다. MATLAB `quadprog` 활성집합법으로 얻은 두 해의 차이는 0이었다. 유리수 최적점과의 최대 성분 차이는 $8.19\times10^{-16}$ 이내, 배정밀도 원행의 최대 양의 위반은 0, KKT 잔차는 $7.78\times10^{-16}$ 미만이었다. 같은 수치 해의 비트를 정확한 분수로 읽어 원래 유리수 행에 대입하는 별도 검사에서는 18개 중 6개가 미세하게 넘었다.
- 추가 6,520개의 `common`은 가능 3,314건, 불능 3,206건이다. 별도 재계산에서 원행과 축약 각각 3,303·3,302건은 수렴, 11·12건은 반복 한도, 각각 3,206건은 `−2`였다. 행 위반은 $10^{-8}$까지, KKT의 나머지 오차는 $10^{-6}$까지 허용했다. 각 명령 성분과 비용의 기준값을 $z_*$라 하면 차이는 $10^{-7}(1+|z_*|)$ 안에 들어야 한다. 양쪽 중 하나라도 기준을 넘거나 풀지 못한 문제는 중복을 빼면 34개였다. 반복 한도 12개, KKT 잔차 19개, 명령 차이 3개다. `762113-0606-far`의 최대 명령 차이는 약 0.06147이었다.

**다른 풀이 방식과 비교한 보관 기록.** `robust_cbf_independent_20261215/raw/matlab/hard`는 10,724문제, 881,720행을 네 방식으로 푼 42,896개 기록이다. 위 `common`과 겹친다. 그중 시드 215041·762113의 주 비교 4,096개는 가능 2,087개, 불능 2,009개다. 아래는 원행 위반 $10^{-9}$, 나머지 KKT 조건과 명령 성분 $10^{-7}$, 비용 $10^{-8}(1+|J_*|)$를 적용한 결과다. 첫 다섯 열을 합하면 각 4,096건이다. 마지막 열은 첫 열의 일부다.

|풀이와 행|수치 통과|수렴 보고 후 기준 초과|불능과 일치한 −2|가능하지만 −2|미결|통과 중 정확한 잔차 양수|
|-|-:|-:|-:|-:|-:|-:|
|내점법 원행|1,814|249|2,009|13|11|193|
|내점법 축약|1,813|250|2,008|13|12|189|
|활성집합 원행|1,920|96|2,009|0|71|517|
|활성집합 축약|1,920|96|2,009|0|71|517|

- MATLAB에서 같은 기하 조건으로 부등식을 다시 만들었다. 각 계수 차이의 절댓값은 모두 $6.83\times10^{-13}$ 미만이었다. 정확히 같은 좌변이 부동소수점에서 둘 이상으로 갈린 문제가 18건 있었다. 서로 다른 좌변이 합쳐진 사례는 없었다. 주 비교에서 배정밀도 계수를 그대로 분수로 바꿔도 해의 유무는 그대로였다.
- $Q$의 대각이 $2^{-29},2^{35}$인 `215041-0486-far`의 정확해는 $(0,-1/6)$이다. 내점법은 두 표현에서 모두 `−2`를 반환했다. 따라서 이 표에서 `−2`는 그 방법이 가능점을 찾지 못했다는 뜻으로만 사용한다.
- 같은 4,096개에서 명목 속도에 $(1/1024,-1/2048)$을 더하면 가능 건수는 2,087개로 유지된다. 명목값은 비용만 바꾼다. 반면 외란 상계 `drift`를 $1/1024$ 늘린 기록은 2,084개로 줄었다. `215041-1636-singular`, `762113-0347-axis`, `762113-0690-contact` 세 건이다. 정규화한 장면의 민감도이며 실차의 속도 오차를 정한 값은 없다.


#### 완화를 허용한 해에서 비용과 명령이 달라지는 이유

각 장벽에 $\xi_i\ge0$을 따로 두고 $a_i^\top x-b_i\le\xi_i$를 요구한다. 가중치 $p_i>0$이면 최적 완화량은 $\xi_i=\max(0,a_i^\top x-b_i)$다. 제약을 위반해 $\xi_i>0$이 되면 $a_i^\top x-b_i=\xi_i$다. 여유를 두고 조건을 만족하는 행도 $\xi_i=0$이다. $p_i=0$인 행은 얼마를 풀어도 비용이 같으므로 그중 가장 작은 값을 쓴다. 구동계의 바퀴 속도까지 강제한 문제와 본체처럼 선속도·각속도 상자만 강제한 문제를 구분했다.

1. **비교 기준이 되는 해.** 저장된 Soft 12,805문제에서 완화변수를 없앤 비용의 최적 조건을 분수로 대조했다. 보관된 `quadprog` 결과는 수치 통과 12,334개, 기준 초과 436개, 미결 35개였다. 후자의 471개는 모두 큰 간격군 `far`에 속했다. 주 비교 4,096개에서 정확한 최적해가 장벽을 하나라도 넘은 경우는 상자만 강제하면 2,506개, 바퀴까지 강제하면 2,424개였다. 이 중 후자의 415개는 하드 해가 있었다.
2. **따로 구성한 MATLAB 대조.** 상자만 강제하는 4,096문제에서 4,095개는 수렴했다. 기준에 걸린 6개를 유리수로 다시 확인했다. `762113-0196-singular`는 반복 한도, `762113-1095-clutter`와 `762113-1422-far`는 MATLAB의 KKT 잔차 초과였다. `215041-0082-contact`와 `215041-1332-singular`는 보관한 PDAS 명령의 엄밀한 투영 기울기가 $10^{-6}$을 넘었다. 그 명령과 정확해의 최대 성분 차이는 각각 약 $3.98\times10^{-9}$와 $1.59\times10^{-17}$이었다.
3. **비용은 거의 같아도 명령은 달랐던 한 건.** 나머지 `762113-1518-far`에서 두 가중치는 $2^{-23}$과 $2^{-29}$였다. MATLAB이 반환한 점은 정확해보다 비용이 약 $6.85\times10^{-9}$만큼 컸지만 명령 성분 차이는 최대 0.49474였다. 이 조건에서는 명령을 많이 바꿔도 비용이 조금만 바뀐다. 그래서 두 계산이 같은 명령을 골랐는지도 직접 확인한다.

#### 수치 라이브러리 버전과 본체 회귀 시험

`tb3_scipy_audit_20261215_1426Z`의 A–E는 **ROS 2 Humble 컨테이너**에서 Python 3.10.12로 검사한 환경이다. A는 먼저 검색되는 NumPy 1.26.4와 시스템 SciPy 1.8.0을 함께 불렀다. SciPy가 선언한 NumPy 범위는 1.17.3 이상 1.25.0 미만이다. 경고를 오류로 바꾸면 가져오기에 실패했다. B는 NumPy, C는 SciPy를 각각 바꾼 대조다. D는 기존 가상환경, E는 경로와 패키지를 고정한 별도 환경이다.

|환경|NumPy/SciPy|첫 CBF 단독 통과|첫 전체 통과|전체 시험에서 기준을 넘은 시간(ms)|
|-|-|-:|-:|-|
|A|1.26.4/1.8.0|116/116|721/722|Step B 1.056|
|B|1.23.5/1.8.0|116/116|720/722|추적기와 Ch3 0.3116, Step B 1.163|
|C|1.26.4/1.15.3|116/116|720/722|추적기와 Ch3 0.3229, Step B 1.085|
|D|1.26.4/1.15.3|116/116|721/722|Step B 1.088|
|E|1.26.4/1.15.3|115/116|720/722|Step B 1.225, 학생 모델 p95 0.1830|

- 이때는 저장소에 아직 올리지 않은 접촉 평가 시험도 함께 실행해 총 722건이었다. 과거 704건과 분모가 다르다. E의 CBF 단독 실패는 QP 평균 지연 기준이었다. 재검에서 CBF는 116/116이지만 전체는 A 721/722, E 720/722였다. E의 최종 도구 실행도 720/722였다. 초기 외부 시험 수집 오류와 자료가 부족한 사본의 오류 7건도 남겼다. 자료를 보완한 외부 시험은 원형 67건, Pi 사본 66건, 독립 구현 55건이다.
- 논리 CPU 8에서 BLAS 1스레드로 조건별 10회씩 순서를 바꾼 대조에서는 Step B 합계가 1.0 ms 미만이어야 하는 조건을 다섯 환경 모두 10회씩 지키지 못했다. A·B·C·D·E 순서로 QP 평균 0.25 ms 미만 기준은 1·1·1·2·2회, 추적기와 Ch3 평균 0.30 ms 미만은 1·10·2·3·3회, 학생 모델 p95 0.15 ms 이하는 4·3·1·3·2회 실패했다. 공유 서버의 관측이며 Pi 제어 기한 위반 횟수와 구별한다.
- 본체 PDAS 사례 63개와 시드 20261215의 1,000개를 합친 1,063개에서 다섯 환경의 결과 파일 해시는 같았다. MATLAB에서 독립 완화변수의 좌표를 $\sqrt{p_i}$로 바꾸고 다시 원단위로 비교하자 A·E와 명령의 최대 2-노름 차이는 $2.36\times10^{-15}$ 미만이었다. 하지만 상한 바로 아래에 있는 값을 어떻게 다루는지에 따라 검사를 통과하지 못한 사례가 있었다.
- `new_236`의 각속도는 0.6499999999999999 rad/s였다. [저장소 PDAS][r15]는 경계와 $10^{-12}$ 이내를 같은 면으로 처리한다. 컴퓨터가 저장할 수 있는 값으로 보면 상한 0.65보다 한 칸 낮아 아직 상한에 닿지 않았다. 상한으로 간주한 투영 기울기 크기는 약 $6.72\times10^{-14}$, 내부점으로 계산하면 4.614였다. 후자의 $10^{-6}$ 기준을 넘은 입력은 본체에서 1/1,063개, 별도 `mat_qp2` 기록에서는 24/1,063개였다. 두 계산의 해가 물리적으로 그만큼 달라졌다는 의미는 없다.

**가능점만 찾는 선형계획.** 이 비교에서는 목적함수를 0으로 둔다. 조건을 모두 지키는 명령을 하나만 찾으면 된다. 두 프로그램이 서로 다른 명령을 골라도 둘 다 정답일 수 있다. 주 비교 4,096개에서 A–E와 MATLAB의 가능·불능 분류는 모두 맞았다. 가능한 2,087개 중 A·E의 반환점이 다른 것은 616개다. 반환한 이진수를 유리수 원행에 대입했을 때 미세하게 넘은 사례는 A 515개, E 464개, MATLAB 448개였다.

- 경계 66개는 $d=2^{-e}$로 놓고 $x+y\le0$, $-x-(1+d)y\le-d$를 썼다. 두 부등식을 더하면 $y\ge1$이며 $(-1,1)$이 해다. 여기에 $y\le0$을 추가한 경우는 불능이다. $e=32$에 $10^6$을 곱한 가능 문제에서 A는 불능으로, E는 가능으로 판정했다.
- 일치 / 가능을 불능으로 / 불능을 가능으로 / 미결 순으로 A는 36 / 3 / 25 / 2, E는 38 / 1 / 25 / 2였다. **25건은 두 환경 모두 해가 없는 문제에 가능점을 보고했다.** MATLAB `linprog`의 판정은 E와 같았다. 두 경로가 HiGHS를 사용하므로 독립 근거는 위의 정확한 부등식에 둔다.


**계수 변환의 영향.** `tb3_scipy_followup_20261215_155825Z`의 원래 분수와 풀이기에 입력한 이진64 수를 따로 대조했다. 분수마다 양수를 곱해 정수로 바꿨다. MATLAB에서 자릿수를 늘려 해가 있는지와 없다는 증거가 맞는지 확인했다.

|고정 문제|원래 해 존재|변환 후 해 존재|판정이 바뀐 문제|
|-|-:|-:|-:|
|주 비교 4,096개|2,087|2,087|0|
|경계 66개|33|13|22|
|추가 합성 1,024개|512|562|362|

- 경계에서는 가능→불능 21개, 불능→가능 1개였다. 변환 뒤의 행을 정답으로 놓고 다시 세어도 A는 17개, E는 20개만 맞혔다. 계수 손실만으로 모든 실패를 설명할 수 없다. A의 첫 대안 설정 비교는 438행에서 중단됐다. 별도로 두 환경에서 각각 990조건을 개별 실행했다. A의 $e=54$, 상한 추가, 배율 $10^{12}$, `highs-ipm` 전처리 사용·허용오차 $10^{-10}$ 조건은 외부 한도 5 s와 15 s에 걸렸다. 미결로 남긴다.
- 추가 합성은 정답이 반대인 512쌍 중 331쌍이 변환 후 동일한 바이트가 됐다. 원래 판정과 일치 / 거짓 가능 / 거짓 불능 / 미결은 A 565/435/14/10, E 569/439/9/7이었다. 경계에서 오류를 찾기 위해 만든 자료다. 이 비율을 주행 중 실패율로 해석하지 않는다.

**해를 저장할 때도 값이 달라진다.** 분수로는 조건을 만족하는 512건에서 이진64로도 가능한 값을 찾은 경우는 238건이었다. 191건은 그대로 반올림했고 47건은 다른 좌표를 찾았다. 242건은 허용 범위 안에 이진64로 나타낼 수 있는 점이 없었다. 32건은 미결이다. 추가 512건에서는 표현 가능 128건, 표현 불가 256건, 제약 자체가 불능 128건이었다. `analysis/export.jsonl`의 좌표와 상하한을 정수 연산으로 대조했다.

#### v5의 같은 가중치로 ONNX Runtime과 NCNN을 비교한 결과

여기부터는 다른 연구다. `tb3_env_ncnn_validation_20261215_235856`에서 붙인 A–D는 앞의 SciPy 표와 뜻이 다르다. A는 시스템 NumPy 1.21.5, B는 1.26.4, C는 2.2.6, D는 기본 검색 경로의 1.26.4다. B·C는 SciPy 1.15.3, SymPy 1.14.0, ONNX Runtime(ORT) CPU 1.23.2, NCNN 1.0.20261020, OpenCV headless 4.11.0.86을 썼다. 보드의 기본 ORT 1.19.2는 D에서 따로 검사했다.

- v5 `best.pt`(SHA-256 앞 8자리 `1380c9f1`)를 같은 출력 구조로 변환했다. 416 NCNN의 `bin`과 `param`은 각각 `880634b4`·`756b3692`로 시작하며 기존 Pi 파일과 일치했다. 첫 변환에서 NCNN이 `simplify` 옵션을 거부해 ONNX에만 적용했다. C++ 검사에서는 정렬을 위해 더해진 두 칸과 실제 $3{,}549\times6=21{,}294$개 출력을 구분했다.
- 두 엔진 모두 CPU에서 32비트 실수(FP32)로 계산했다. JPEG를 풀고 영상 크기와 RGB 색상 값을 맞춘 뒤 물체를 찾는다. 상자를 원래 영상에 옮기고 필요하면 바닥까지의 거리를 구한 다음 결과를 JSON으로 만드는 시간까지 E2E에 넣었다. 파일 읽기, 카메라 대기, ROS 전송과 제어기 소비는 제외했다.
- G4 40장과 시험 분할 1,572장 중 이름 순으로 등간격 추출한 80장을 사용했다. 추출한 80장은 기록상 27개 출처 그룹이며 한 그룹이 최대 19장이다. 학습 7,385장, 검증 1,573장, 별도 검증 106장과 파일의 SHA-256을 비교했을 때 내용이 똑같은 파일은 없었다. 같은 장면의 변형본·프레임 간 의존성, 자동 라벨 오류와 사전학습 자료 중복은 배제하지 못한다.
- 각 장치에서 4크기 × 120장이다. 호스트와 Pi의 전처리 입력 해시 480개가 모두 같았다. Pi에서 두 엔진이 낸 검출 501개가 일대일로 맞았고 점수 0.22·0.30 문턱을 서로 다르게 넘은 경우는 없었다. 최대 원출력 좌표 차이는 입력 영상 0.009461 px 미만, 점수 차이는 0.00004170 미만이다. 416의 검출 128개에서 최소 IoU는 0.999990이었다.

**상자 정답이 있는 80장, 110개 물체.** 같은 종류끼리 점수가 높은 검출부터 남은 정답 중 가장 많이 겹치는 상자와 한 번씩 연결했다. 검출 집계는 점수 0.30 초과, 클래스별 NMS IoU 0.70, 최대 50개, 정답 일치 IoU 0.50 이상이다. AP는 점수 0.001 초과에서 101점 보간을 썼다. mAP50–95는 IoU 0.50부터 0.95까지 0.05 간격으로 평균했다. 원래 영상에서 상자가 차지한 넓이가 1,024 px²보다 작으면 작은 물체로 셌다. 마지막 열은 이 80장과 별도로 측정한 G4다.

|입력 한 변(px)|TP/FP/FN|정밀도/재현율/F1|mAP50/mAP50–95|작은 물체 검출/24|G4 멀티탭/10|
|-:|-|-|-|-:|-:|
|320|70/19/40|0.787/0.636/0.704|0.687/0.451|10|10|
|416|76/20/34|0.792/0.691/0.738|0.743/0.501|13|8|
|512|73/23/37|0.760/0.664/0.709|0.733/0.497|14|0|
|640|74/15/36|0.831/0.673/0.744|0.706/0.478|15|0|

- 호스트와 Pi에서 두 엔진의 결과를 표와 같은 자릿수로 반올림하면 값이 같았다. 416에서 낮은 장애물과 사람의 AP50은 0.719·0.766이었다. 평균 밝기 100 미만 9장은 TP/FP/FN이 7/4/4, 나머지 71장은 69/16/30이었다. 영상 밝기를 조도계로 측정한 lux로 환산할 수 없다. NMS 전의 모든 원출력과 여러 억제 기준을 전수 대조하지는 못했다.
- 이 대조는 G4의 첫 장까지 썼고 낮은 점수의 보조 후보와 추적·발행 조건을 사용하지 않았다. 416에서 종이상자는 0/10장, 멀티탭은 8/10장이었다. 멀티탭은 검출 유무가 4번 바뀌었고 투영 거리 중앙값은 1.155 m였다. 1.214·1.821 m의 사람은 각각 10/10장으로 중앙값이 1.134·1.696 m였다. [§7.8의 9장][r7] 및 전체 시험 mAP와 분모가 다르다. 640에서 작은 물체 검출 수가 늘어도 이 멀티탭을 놓쳤다.

**처리 시간.** 416에서 1스레드와 2스레드를 비교했다. 두 엔진의 E2E 중앙값을 더한 시간이 짧았던 2스레드로 본측정을 했다. 각 조합에서 첫 호출과 예열 3회를 따로 두고 같은 12장을 6묶음에 걸쳐 쟀다. 순서는 묶음 안에서 무작위로 정했다. 표의 백분위수는 72개의 시간에서 선형 보간했다. FPS는 전체 반복에 걸린 시간으로 나눴다.

|장치|환경·엔진|추론 중앙값(ms)|E2E 중앙값/p95(ms)|FPS|
|-|-|-:|-:|-:|
|Pi|B ORT|231.48|250.44/253.96|3.99|
|Pi|B NCNN|200.36|228.04/229.53|4.37|
|Pi|C ORT|231.89|250.24/252.67|4.00|
|Pi|C NCNN|200.81|226.42/230.70|4.39|
|호스트 Docker|B ORT|21.64|25.53/35.00|36.88|
|호스트 Docker|B NCNN|37.07|43.15/55.80|22.82|
|호스트 Docker|C ORT|24.10|27.87/37.81|34.09|
|호스트 Docker|C NCNN|37.84|43.66/52.62|23.21|

- Pi C에서 ORT와 NCNN의 초기화 중앙값은 각각 185.58·73.38 ms, 첫 호출은 272.63·266.12 ms였다. 별도 C++ 시험에서 영상 한 장을 2스레드로 4회 예열한 뒤 12회씩 쟀다. 추론 중앙값은 231.654·201.425 ms(소수 셋째 자리에서 반올림하면 231.65·201.43 ms)였다. C++ 결과에는 전처리와 후처리 시간이 빠져 있다.
- Pi D는 기본 ORT와 새로 변환한 v5 ONNX, 기존 NCNN 416 모델을 사용했다. G4 40장의 입력 텐서 해시가 C와 같았다. 엔진별 2스레드, 3회 예열 뒤 추론 중앙값은 228.551·200.800 ms였다. 두 엔진이 낸 좌표는 0.007264 px 미만, 점수는 $1.749\times10^{-5}$ 미만으로 달랐다.
- C++ 검사의 NCNN 중간 배열 382/382개는 32비트였다. 개별 연산의 내부 누적 정밀도와 NEON 명령 비율은 확인하지 못했다.
- 주 비교는 Pi C다. 같은 12장을 처리한 두 엔진의 중앙값을 구하고 ORT 시간을 NCNN 시간으로 나눴다. 이렇게 얻은 비율 6개의 중앙값은 1.1043이다. 대응 차이 중앙값은 23.66 ms였다. 시드 261215의 묶음 재표집 10,000회에서 95% 구간은 1.0933–1.1136이다. 양측 부호 반전 검정은 $p=0.03125$다. **구간 하한이 1.10을 초과해야 하는 사전 조건은 충족하지 못했다.** 같은 영상의 반복과 시간 의존성이 있다. 호스트 C에서 같은 비율은 0.6238로 순서도 달랐다.


#### 영상과 정규화 문제를 동시에 계산한 경우

- `c40`은 §7.10의 36개 고정 문제를 차례로 계산한다. 호스트와 Pi에서 A–D 환경별 360개씩 총 2,880개의 입력 식별자·원행 해시·명령·비용·증인과 판정이 과거 본측정 2,304개의 해당 기록과 일치했다. 한 환경에서 8가지 방법을 비교했다. 그중 104행과 40행 풀이는 차례를 바꿔 한 번 더 계산해 각 72회가 됐다.
- Pi C에서 104행과 40행 풀이만의 중앙값은 11.68·3.06 ms다. 준비와 검증까지 합친 중앙값은 24.20·25.07 ms, p99는 50.65·37.15 ms였다. 조건을 줄이면 답을 빨리 찾지만, 같은 조건을 모으고 모든 원래 조건을 다시 확인하는 시간도 든다. 유리수 연산을 포함하며 과거와 스케줄링 조건이 다르다.
- 동시 부하는 Pi C에서 CPU 1에 `c40`, CPU 2·3에 인식을 배정했다. 제어 계산은 100 ms, 인식은 400 ms마다 시작하도록 한 36초 길이의 기록이다. 표의 응답은 예정 시각부터 반환까지다. 인식은 10 Hz로 들어온다고 가정한 저장 영상 중 최신 영상을 선택해 그 가상 취득 시각부터 처리 완료까지를 쟀다.

|부하|제어 응답 p95/p99/최대(ms)|응답 100 ms 초과|영상 경과 p95/최대(ms), 각 90장|
|-|-|-:|-|
|L0 `c40` 단독|42.56/45.09/88.43|0/360|해당 없음|
|L1 ORT 단독|해당 없음|해당 없음|261.71/262.04|
|L2 NCNN 단독|해당 없음|해당 없음|239.32/245.14|
|L3 `c40` + ORT|42.78/48.55/77.77|0/360|262.44/266.38|
|L4 `c40` + NCNN|44.42/49.85/86.02|0/360|240.37/246.38|

두 동시 조건은 단독 대비 제어 응답 p99 증가 10 ms 이하, 초과 0회와 관찰한 스로틀링 0이라는 단기 조건을 충족했다. 인식과 제어 계산이 CPU를 함께 썼다. 검출한 물체 때문에 `c40`이 다른 명령을 고르는 구조는 없다. 30분 연속 부하 결과는 아래에 따로 표시했다. 실차 검증은 남았다. 별도 호스트에서 저장 메시지를 풀며 811회 재생한 대조는 첫 응답 102.598 ms를 포함해 1회 초과했다. 고정 문제와 영상은 서로 독립이므로 [R8 센서 재생](#r8-pi)이나 [기존 CBF의 비상 기동][r9]과 합산하지 않았다.

#### 36초, 811주기 재생과 30분 연속 부하의 차이

L5에서는 100 ms마다 기록해 둔 ROS 2 메시지(CDR)를 풀어 읽는 시간도 쟀다. 첫 주기에는 스캔이 없다. 811주기의 위치·스캔과 별도로 G4 사진과 고정 최적화 문제를 썼다. 세 자료의 촬영·측정 조건이 달라서 주행 중 센서를 보고 명령을 바꾸는 과정은 평가할 수 없다.

- 서버의 첫 응답에서 CDR 구간은 96.49 ms, 최적화 풀이는 0.26 ms였다. Pi 환경 B는 11/811회가 100 ms를 넘었다. 중앙값 36.94 ms, p99 124.08 ms, 최대 555.14 ms다. 첫 7회가 연속으로 초과했다. 첫 CDR 구간은 524.71 ms, 풀이는 1.78 ms였다. 예열 전 첫 주기를 포함했다.
- **30분 기록**은 Pi 환경 C에서 예열 후 L4 배치를 유지했다. 응답 18,000회의 중앙값·p99·p99.9·최대는 34.74·51.07·77.10·116.18 ms다. 0부터 센 89·1,040·1,532번이 100 ms를 넘었다. 세 번 다 예정 시각에서 0.5 ms가 지나기 전에 계산을 시작했다. 최적화 문제를 푸는 데는 각각 10.82·1.69·8.18 ms가 들었다. 나머지 시간의 세부 원인과 인식 부하의 영향은 분리하지 못했다. 상태 848표본에서 최고 온도 69.627 °C, 최소 가용 메모리 3,205 MiB, 스왑 사용과 스로틀링 표시는 모두 0이었다.
- 저장 영상 10장을 반복해 4,500회 처리했다. 가상의 10 Hz 영상에서 최신 장면만 고르며 13,497칸을 건너뛰었다. 카메라에서 그만큼 유실됐다는 뜻은 아니다. 추론 중앙값은 205.47 ms다. 영상 처리 완료 때까지 걸린 시간은 최대 308.78 ms였다.

**제어기가 결과를 읽을 때의 경과 시간.** 영상 $j$가 들어온 시각을 $a_j$, 처리가 끝난 시각을 $f_j$라 하자. 제어 시각 $t$까지 처리를 마친 마지막 영상 $k=\max\{j:f_j\le t\}$를 골랐다. 그 장면을 찍은 뒤 흐른 시간은 $t-a_k$다. 처음 3주기에는 완료한 영상이 없었다.

|30분 기록의 조회 시점|중앙값/최대(ms)|500 ms 초과/조회 가능|
|-|-:|-:|
|제어 시작|500.11/700.88|8,999/17,997|
|제어 종료|446.72/646.73|8,221/17,997|

영상이 400 ms마다 갱신되므로 다음 결과를 기다리는 시간도 들어간다. 36초 기록에서도 종료 기준으로 L3는 178/357회, L4는 153/357회가 500 ms를 넘었다. MATLAB에서 두 시각표를 맞춰 그때 읽었다면 얼마나 지난 영상인지 계산했다. 실제 제어기가 읽거나 폐기한 횟수, 물리적 제동 시간, 최악 실행시간은 미검증이다. 원자료는 `CONCURRENT_LOAD.md`와 `pi/raw/`의 `replay.c.jsonl`·`sustained.*.jsonl`에 있다.

#### Pi에서 영상 결과를 읽은 시각과 416 장기 시험의 중단

12월 16일 `tb3_yolo_freshness_20261216_012324`는 환경 B에서 제어 주기가 시작될 때 영상 처리 결과를 직접 읽었다. 재생 입력 예정 시각부터 500 ms 이내면 수락했다. 검출이 없어도, 같은 결과를 다시 읽어도 센다. 검출값은 제어 명령에 넣지 않았다.

|416 입력·G4 10 Hz·6블록 × 120주기|500 ms 이내|응답 100 ms 초과|
|-|-:|-:|
|O·ONNX Runtime|352/720|3|
|N·Python NCNN|356/720|2|
|X·C++ NCNN 호출|565/720|0|

- O·N은 2스레드·400 ms다. X는 3스레드·적응 주기 200–300 ms와 제어 측 메모리 회수 준비(`gc.freeze`)를 함께 적용했다. 어느 변경이 얼마만큼 기여했는지는 알 수 없다. X−N은 +29.03%p였다. 양측 부호 반전 64가지에서 $p=0.03125$다. 6블록에서 중복을 허용해 다시 뽑은 차이의 95% 구간은 시드 261216의 10,000회에서 +20.56–37.64%p, MATLAB 전수 46,656가지에서 +20.83–37.50%p였다.
- 별도 CDR 재생 811주기에서 100 ms 초과는 N의 첫 실행 7회, 예열 뒤 1회, 메모리 회수 준비까지 한 뒤 0회였다. X는 0회였고 540회 수락했다.
- **X의 30분 확인은 실패했다.** 저장 영상과 관제 기록의 간격을 맞춰 재생하다 76.445°C에서 중단했다. 18,000주기 중 5,563주기만 남았다. 응답 최대는 70.28 ms, 영상 처리 완료 때까지는 최대 442.70 ms였다. 읽을 때 미수신 3회, 500 ms 초과 1,358회, 수락 4,202회(새 결과 1,878회·재사용 2,324회)였다. 수락 중 4,178회는 검출이 비었고, 679회는 제어 반환 때 500 ms를 넘었다.
- **물체 검출은 따로 채점했다.** 시험 80장 중 저상 정답 62개에서 O·N·X 모두 320은 35개, 416은 41개를 찾았다. G4 종이상자는 모두 0/10장이다. 별도 320·2스레드로 첫 60초에 586/600회 수락했다. 이 구간으로 416의 실패를 대체하지 않는다.

#### 수치 계산이 같아도 ROS에 바로 적용할 수 없는 이유

- Pi에서 2×2 `float64` 선형계 풀이 중앙값은 A·B·C·D 순으로 25.54·24.14·34.39·23.81 µs였다. 레이저 거리 360개에 대한 `minimum.at`과 `maximum.at`은 157.12·30.94·28.76·30.79 µs였다. 각 값은 준비 3회 뒤 30회씩 20묶음으로 잰 호출당 시간이다. C에서 `float32`에 1.0을 더한 자료형, `uint8`에 256을 더할 때의 예외, 목록에 `copy=False`를 줄 때의 예외도 달랐다.
- 두 장치 모두 B에서 ROS 영상 변환을 통과했다. C에서 `cv_bridge`를 불러오는 프로세스는 0으로 끝났지만 `_ARRAY_API` 오류가 남았다. 색상을 BGR8에서 RGB8로 바꾸는 과정에서 종료 코드 139로 프로그램이 멈췄다. 바이트 순서가 다른 빅엔디언 16UC1 영상에서도 `newbyteorder` 예외가 났다. 저장한 메시지 2,790개(스캔 405개, 위치·속도 2,385개)의 역직렬화와 영상 색상 변환은 다른 경로다.
- 시스템 `ros2 run`·`ros2 launch`로 확인한 자식 프로세스는 두 장치에서 `/usr/bin/python3`와 NumPy 1.26.4를 불렀다. 터미널에서 선택한 가상환경만으로 노드가 무엇을 읽는지 단정할 수 없다. 초기 외부 시험 한 번은 원자료 경로에 임시 항목을 만들었다가 정리해 디렉터리 수정 시각이 바뀌었다. 이후 사본에서 검사했다. 목록에 적힌 파일의 내용은 같았다. 그 사실로 원래 디렉터리에 아무 작업도 없었다고 말할 수는 없다.

**근거와 미완료 기록.** `robust_cbf_independent_20261215`의 `docs/MATLAB.ko.md`, `raw/matlab`, `results/matlab_soft`와 `results/matlab_sensitivity`, `tb3_scipy_audit_20261215_1426Z`의 `MATLAB_PREREG.txt`, `soft.json`, 개별 시험 XML, `tb3_env_ncnn_validation_20261215_235856`의 `EXPERIMENT_PROTOCOL.md`, `raw` 및 `pi/raw`를 대조했다. 별도 `matlab_crosscheck_20261215_2340_SQzA`의 `general_02`는 네 시간 조건마다 동일한 64/4,096개(큰 간격 56개, 다물체 7개, 특이 조건 1개)가 일치 검사를 통과하지 못했다. `exact_01`은 321개 기록 뒤 종료 코드 143으로 중단됐다. 위 유리수 검산의 완료와 이 실행의 중단을 구분한다.
<a id="field-revision"></a>

### 7.15 실내 주행에서 시작된 교정과 채택하지 않은 변경

#### 얇은 물체의 한두 광선을 지울 수 있는가

2026-12-08 실내 주행의 `session_20261208_193232`에는 복원한 영상과 의자·배낭 장면이 남아 있다. [§2.6](#onboard-yolo)의 영상 분석은 카메라 검출을, 아래 변경은 레이저 신호 처리를 다룬다. 영상으로 물체는 확인할 수 있다. 당시 어떤 레이저 값이 지워졌고 어떤 명령이 늦었는지, 무엇 때문에 접촉했는지까지 알 수는 없다.

- [`b0b1e40`에서 바꾼 필터][r11]의 공간 조건은 7개 광선 중 거리 차이가 0.24 m 미만인 값이 자신을 포함해 3개 미만이고 측정값이 2.20 m 미만인 경우다. 연기처럼 주변과 다른 값이 한두 개만 있으면 주변 값의 75백분위수로 바꾼다. `0 < r < 0.10 m`인 아주 가까운 값은 이 처리를 건너뛴다. 차단봉이나 약 4 cm 의자 다리도 한두 광선에만 보일 수 있다.
- **시간 조건**은 현재 거리가 1.20 m 미만이고, 직전 스캔과 광선 수가 같으며 `0 < Δt ≤ 0.5 s`일 때 적용한다. 직전 스캔의 같은 방향과 좌우 3칸 중 양수 유한값이 지금과 0.12 m 이내로 맞으면 원래 값을 유지한다. ±3°는 1° 간격 스캔에서의 예다. [시뮬레이션][r28]에서는 제어기가 인위적인 연기 잡음을 넣기 전 값을 저장한다. 실물 스캔에는 같은 방식으로 분리한 원본이 없다.
- `d57955c`에서 시행 초기화 때 직전 스캔을 비우고, 복귀 스캔 감시와 원격 명령 만료 처리를 추가했다. `e57398c`에서 크루즈 송신을 보완한 이유다. 이 보호는 클릭 한 번으로 속도를 유지하던 원격 조종에도 영향을 준다.

|보존한 시험 묶음|도착|기존 엄격 통과|충돌 판정|실패를 해석할 때 확인할 기록|
|-|-:|-:|-:|-|
|`despike_temporal_collapsed_10`|9/10|8/10|1|1회차 오차 6.05 cm에 LiDAR 충돌 판정, 8회차 `BACKTRACKING_HYBRID`로 종료|
|`despike_temporal_smoke_10`|10/10|10/10|0|기존 100회 집계의 연기 시험과 별도다.|
|`despike_temporal_upocket_10`|9/10|9/10|1|7회차 `BACKTRACKING_HYBRID` 종료와 LiDAR 충돌 판정이 같은 시행이다.|

위 세 JSON의 전략은 모두 `phase4`다. 각 시나리오에서 시드 2127부터 3036까지 101씩 증가한다. `despike_temporal_baseline_collapsed_t1`과 `despike_temporal_mine_collapsed_t1`도 각각 `phase4` 1/1회다. 이름에 baseline이 있어도 §3의 Baseline과 다르다. 실제로 돌린 전략은 Phase 4였다. 같은 2127을 다시 썼고 제어기·모델 해시가 없어 세 묶음에 합치거나 변경의 인과 효과로 해석하지 않는다. 이 자료는 로컬 `benchmark_results/`에 있다.

이보다 앞선 `7faccff`의 [붕괴 건물](benchmark_results/collapsed_phase2_9/)과 [연기](benchmark_results/lidarc_phase2_9/) 기록도 폴더명의 숫자와 다르다. 전략은 `phase4`, 시행은 각각 **2회**다. 2회차 종료 상태는 모두 `MISSION_COMPLETE`이나 오차가 각각 53.51 cm, 55.59 cm라 1/2회만 통과했다. [붕괴 건물 재시행](benchmark_results/collapsed_rerun_10/)과 [연기 재시행](benchmark_results/lidarc_rerun_10/)은 각각 2/2회다. 다시 성공해도 첫 기록의 실패는 그대로 남는다.

#### 데모 전 제어기 교체와 테스트의 의미

- 12월 8일과 9일에 `c659ff5`부터 `a47ab78`까지의 변경으로 웹 관제에 송신 게이트·온보드 YOLO·시맨틱 상태를 표시하고, 정적 `hud.css`와 지도 캔버스의 소프트웨어 렌더링을 적용했다. 조난자 재경보 간격의 선언값은 5.0 s다(`7279d0a`). `697b289`, `3647c78`, `aea9774`, `8ec6a76`은 카메라 노출, Pi 모델 선택, Baseline 표시와 원격 전송량을 바꾼 이력이다. [실제로 읽은 Pi 가중치][r7]는 12월 15일 해시로 식별했다.
- 12월 9일 `#69`의 격리 사전 검토에서는 `Waypoint`의 세 번째 인자 `theta`를 빠뜨린 테스트 3개가 실패했다. 기록은 7개 통과·3개 실패에서 인자 보완 후 10/10개 통과로 바뀌었다. `#70`의 `f55470f`는 절차적 환경, CBF, 복귀 제어기, 로컬 플래너와 사전 점검 테스트 5개 파일을 반영하고 기존 테스트 3개 파일도 바꿨다. 후보 속도만 시험할 때는 통계를 남기지 않는다(`_filter_probe`). 좁은 막다른 길에서 차체를 맞춰 후진하는 동작(`DEADEND_REVERSE`)과 접촉을 처리하는 순서도 달라졌다.
- 당시 전체 기록은 교체 전 629개 통과·3개 실패, 교체 직후 644개 통과·8개 실패였다. **새로 실패한 5개는 기대 동작을 고쳐서** 649개 통과·3개 실패가 됐다. 이후 `#73`부터 `#77`까지의 원격 명령·시야 검사, HUD 설치 경로 진단, 경유지, 학습 환경, CBF 최적화와 704개 회귀 테스트 기록은 후속 시점이다. 다섯 테스트는 합격 조건 자체를 변경했다. 이 결과만으로 실물에서 후진이 안전해졌다고 판단할 수 없다.

#### ICP 보정 실험 두 건을 되돌린 이유

로컬 Git 보관본 `bafcb33`의 `ab_comparison/ab_collapsed_10trials.json`에서 당시 Phase 4 기준은 **8/10회**다. 오차가 45.00 cm와 42.05 cm인 2·6회차가 실패했다. 같은 경로를 가리키는 현재 저장소 파일과 위의 `despike_temporal_collapsed_10`은 별개다.

|시점|변경한 가정|기록과 결정|
|-|-|-|
|12월 9일 `#71`|깨끗한 출발점 스캔에서 0.58 m·12회 반복의 세 번째 대응점 탐색을 추가했다. 위치 변화·누적 상한을 0.60·0.65 m, 방향 변화·누적 상한을 0.20·0.15 rad로 완화했다.|당시 기록은 20/20개 단위 테스트 통과, 주행 6/10회다. 2·6회차 오차는 51.55·49.47 cm였고 3·7회차도 실패했다. 거부 진단 0건으로 거부 문턱이 원인이라는 설명을 뒷받침하지 못해 되돌렸다.|
|12월 10일 `#72`|벽 모양만으로 x방향 이동을 알아내기 어려울 때(`h_xx < 0.15`) x축 보정을 막았다(`x_eig_degenerate`).|당시 기록은 37/37개 단위 테스트 통과, 주행 5/10회다. 2·6회차 오차가 34.3·25.4 cm로 줄어도 25 cm 기준을 넘었다. 3·4·9회차도 실패했다. 이 변경도 되돌렸다.|

첫 변경의 보관 패치와 두 건의 실험 일지, 기준 10회의 원자료를 대조했다. 변경 후 두 묶음의 회차별 원본 전부는 확인하지 못했다. 반복 사이 변동도 있어 **6/10·5/10은 당시 일지의 수치**로만 남긴다. 현행 [ICP 보정][r11]의 깨끗한 시작점 위치 한계는 0.38·0.42 m다.

### 7.16 Phase 4의 잔여 한계와 하드웨어 검증 범위 (5항목)

1. **보드 계산과 실제 주행의 구분**
   - Gazebo 11에서 Phase 4 150회는 84.0%, 서로 다른 맵의 초기 통합 100회는 89/100회, 이 중 60회를 재사용한 최종 안정화 묶음은 90/100회다. 그중 동적 2개 맵이 31/40회다. 시맨틱에서는 Phase 4(Sim)·Phase 4(Real-ONNX, Sim 속도 프로파일)가 각각 10/10회다.
   - [ONNX 시간][r18]은 Raspberry Pi 4 Model B Rev 1.4, `onnxruntime 1.19.2`, `real_tb3_policy_student_phase4.onnx` 403.8 KiB로 측정했다. `threads=1`에서 평균 2.405 ms, p95 5.258 ms, 최대 29.487 ms다. `threads=4`에서 평균 2.691 ms, p95 5.979 ms다.
   - [CBF-QP 고정 장면][r19]의 좁은 복도에서 Pi 평균 1.054 ms, p95 1.117 ms, 최대 1.383 ms였다. 같은 장면의 i9 평균은 0.258 ms, Pi의 빈 공간 평균은 0.119 ms다. [R8 제어기](#r8-pi)와 [동시 추론][r7]은 계산 범위와 입력이 다르다.
   - 실내 주행 후 `03bd890`, `5876fda`, `b74457e`에서 [제어와 비전][r24]을 교정했다. 정량 다회 실차 복귀와 실주행 중 센서 입력부터 모터 동작까지의 지연 분포는 미검증이다.
2. **`dynamic_gauntlet`의 시작 위상**　[기존 벤치마크][r28]의 `_hb_tick`이 전역 시뮬레이션 시각 `t_sim`으로 두 기둥의 속도 `0.42 cos(0.45 t_sim)`, `−0.42 cos(0.45 t_sim + 0.8)` m/s를 계산한다. `/reset_world`를 불러도 식에서 시행 시작 시각을 빼지 않는다. 난수 시드가 같아도 기둥이 어느 방향으로 얼마나 빠르게 움직이던 때 시작했는지는 달라진다. Crossfire는 단절 시각 `crossfire_t0`를 뺀 뒤 0.36 m/s 진폭을 사용한다. [R8의 시각 기준](#r8-revisions)을 참조하라.
3. **비주기 운동**　2모델 IMM은 등속 직선(CV)과 1차원 조화 왕복(Harmonic)을 결합한다. 사람이 갑자기 멈추거나 방향을 바꾸고, 다른 사람을 보고 비키는 행동까지 예측하도록 만들지 않았다.
4. **빠른 장애물**　기존 문서의 `2.8–3.0배`는 물리적 회피 한계로 확정할 근거가 부족하다. 0.42 m/s는 실차 설정 0.15 m/s의 2.8배, Sim 설정 0.20 m/s의 2.1배다. 두 값은 복귀 속도 상한이다. 제동에 걸리는 시간, 늦게 받은 관측, 경로가 교차하는 각도와 비킬 공간도 필요하다. CBF와 스케줄러만으로 회피를 보장할 수 없다.
5. **기체와 통신**
   - 도킹은 출발 위치 정면 벽의 마커와 카메라 기하를 가정한다. MQ-2 실물 결선은 확인되지 않았다. `gas_stale_triggers_recovery: false`다. [§6.2][r23]의 전압 한계도 남아 있다.
   - `#62` [영상·음성 송신 게이트](src/disaster_recovery/disaster_recovery/stream_gate_core.py)는 `not should_publish(now)`일 때 직렬화한 바이트를 중계한다. 게이트와 온보드 YOLO가 같은 규칙을 따로 계산한다. 신호를 받은 시각이 달라 두 출력이 항상 맞물리지는 않는다. 애플리케이션이 차단한 프레임을 쌓았다가 재송신하지 않는다.
   - 첫 Heartbeat 전에는 기본 `IDLE`이다. 마지막 수신에서 3.0 s를 넘으면 `ACTIVE`로 전환해 송신을 차단하고, 재수신하면 송신을 다시 허용한다. `ACTIVE`에서 0.5 s를 초과해 비면 다시 막는다. 0.5 s 이내 간격으로 2.0 s 이상 이어지면 `IDLE`로 돌아간다. 이 시간은 복귀 제어기의 1.2 s 재연결 조건과 다르다.
   - 기존 설명의 Fast DDS 20 s·Cyclone DDS 10 s는 참여자 생존 확인 시간(lease)의 예다. 해당 실기의 버전과 적용 설정은 확인되지 않았다. `wlan0` 송신량, `pidstat` CPU, 약한 링크 지연, `camera_ros` 리매핑과 구독자 격리를 실주행에서 함께 검증해야 한다.
   - 단절 후 새 조난자를 찾기 위한 [온보드 YOLO26n 설계][r36](`#55`·`#56`·`#59`)는 Pi CPU, NCNN FP32 416, 2.5 Hz, SoC 76 °C 이상에서 1.5 Hz, 최대 3.0 m, 관측 3회 후 발행이다[^xue2024][^stopel2026][^abaza2026]. `model_dir: ""`는 YAML 기본값이다. 시작 스크립트에서 조건부로 연결하며 Pi에 설치된 v5의 재생까지 확인했다. 저장소 제어기는 받은 탐지 정보의 시간 만료가 없어 오탐이 시행 끝까지 남을 수 있다. R8의 [캐시·발행 조건][r7]은 별도다. 실물 이동 중 4단계 검증이 남아 있고 NPU(Hailo)는 고주기 운용을 검토할 때의 대안이다.

### 7.17 Phase 4와 실내 주행까지의 주요 이슈 35건

먼저 9건을 정리했다. 이전 26건은 아래 접힌 표에서 확인할 수 있다. 테스트 수는 변경 당시의 기록이다. [저장소 테스트](src/disaster_recovery/test/)와 [변경 이력](CHANGELOG.md)을 대조하되, 보드·로봇에서 해당 문제가 다시 발생하지 않는다는 근거로 사용하지 않는다.

#### 데이터 병합과 추적기의 시간·식별자 오류 (`#64`)

GitHub Codex 검토에서 데이터 처리 4건과 추적기 2건을 고쳤다.

- **같은 이름의 다른 사진.** Roboflow `kxook`의 원본 3,306장에서 같은 이름으로 묶은 1,446쌍 중 1,260쌍은 바이트가 달랐다. `build_disaster_416.py`는 이름과 SHA-256이 모두 같은 186쌍만 하나로 합쳤다. 이름이 같고 내용이 다른 파일은 따로 두되 같은 묶음(`groups[base]`)으로 배정한다.
- **회전·주석·분류.** `--tb3`의 270° 회전 누락에 대응해 `--tb3-rotate-deg`와 가로·세로 방향 검사를 추가했다. `pseudo_label_persons.py`는 폴리곤의 모든 꼭짓점을 포함하는 가로·세로 상자를 구한다. `--rf-low-names` 기본값으로 `low_obstacle`을 인식한다.
- **시간과 식별자.** `dynamic_tracker`가 NaN 시각을 받아 한 구간을 두 번 예측했다. `dynamic_tracker.py`에서 위치·속도와 그 오차의 추정치를 유지하고 `age`·`missed_ticks`를 늘린다. 연속 관측 수는 초기화하고 누락 한도를 넘긴 트랙은 지운다. `onboard_yolo_tracker`는 10,000개 뒤에 ID를 재사용했다. `onboard_yolo_tracker.py`에서 `% 10000`을 제거했다.
- **당시 결과.** `test_codex_fixes_64.py`는 `7/7 PASS`, 전체 35개 묶음은 `575/578 passed`였다. `build_v3_dedup_fixed`로 `v3 last.pt`를 다시 평가해 `batch=32`에서 `test AP50-95 0.5443`, `batch=16`에서 `0.5456`을 기록했다. 배정이 바뀐 두 묶음(`val↔test`)을 확인했다. `img#2`는 검증 1장에서 시험 2장으로, `img#5`는 시험 2장에서 검증 1장으로 바뀌었다.

#### 격자 경계와 스캔 각도 오류 (`#63`)

- **격자 밖 목표.** 경로를 줄이지 못하는 시간(`_no_shortcut_until`)에 `+3.6 m`·`-3.4 m` 목표가 격자를 벗어났다. `IndexError`가 나거나 음수 번호로 배열 반대쪽을 읽었다. `local_grid_planner.py`의 `_astar_pass_a`에 `in_bounds(margin=2)` 검사를 추가했다. 당시 `world_to_grid` 사용처 17곳을 점검했다.
- **각도 표현 범위.** 360개 광선의 간격이 `1e37`이면 float64 검사에서 통과해도 float32로 계산할 때 `inf/NaN`이 생긴다. `recovery_math.py`의 `scan_angles_finite_f32`를 `dynamic_tracker.py`와 `recovery_controller.py`가 함께 사용한다. `dynamic_tracker`와 `recovery_controller._scan_angles_finite`가 `recovery_math.scan_angles_finite_f32`를 호출한다.
- **한 방향으로 겹친 광선.** `cb_scan`에서 `angle_increment=0`을 `None`으로 바꾸던 처리를 수정했다. 광선이 2개 이상이고 float32 기준 간격이 0이면(`angle_increment=0.0`) `_scan_angles_finite()`가 거부하고 정지 경로로 보낸다. 추적기도 같은 함수를 쓰므로 원격 조종 중에도 이 점들이 들어오지 않는다.
- **당시 결과.** `test_review_fixes_63.py`는 `35/35 PASS`, 전체 34개 묶음은 `568/571 passed`였다. `#63`과 `#64`에서 각각 남은 3건은 QP 시간, 왕복 추적, 잔차 정책 시험이었다.

#### 실내 주행의 측면 진동과 코너 정지 (`03bd890`)

- **측면 진동.** 장애물이 옆에 있으면 차체가 제자리에서 진동했다. 모터를 움직이려고 속도를 올린 뒤에는 CBF가 정한 범위를 벗어날 수 있었다. `cbf_safety_shield.py`에서 2-Circle의 횡방향 특이점(`lateral_singularity`)을 완화했다. 거리가 다시 멀어졌을 때 과거 근접값을 바로 지울 조건을 넣었다. `enforce_post_deadzone_safety()`가 보상한 속도를 다시 검사한다.
- **열린 코너.** A\*가 제시간에 경로를 찾지 못했다. `local_grid_planner.py`에서 2D 거리 변환을 가속하고 열린 공간의 `soft_cost=5.0`을 제거했다. `hard_deadline`과 뒤쪽 경유지 탐색의 시간을 분리했다. `ROTATE_ALIGN`의 진입·해제 조건을 분리하고 벽에 붙거나 흔들릴 때 빠져나오도록 했다. `recovery_controller.py`에서 RL과 A\*의 조향 상쇄를 줄였다.
- **시험 기록.** `test_lateral_stall_fixes.py`는 `03bd890` 당시 `6/6`, 후속 기록 `57/57`이다. `test_real_field_fixes.py`는 `9/9 PASS`였다.

#### ArUco 도킹 취소와 지연 메시지 (`03bd890`·`5876fda`)

하트비트 복구나 백업 시간 초과 뒤에도 도킹 회전이 남았다. 이미 도킹 상태를 벗어났는데 늦게 도착한 완료 신호를 받아들이기도 했다.

- `recovery_controller.py`에서 `cancel_aruco_docking()`이 `/aruco/dock_trigger=False`를 발행한다. 도킹 중이 아니면 `/aruco/dock_complete`를 무시한다.
- `aruco_docking.py`에서 `False`를 받으면 도킹 중일 때 `Twist(0, 0)`으로 정지를 명령한다. 이후 새 도킹 신호를 받을 수 있다.

#### 카메라 시야·대역폭·거리 오차 (`5876fda`·`b74457e`)

IMX219의 640×480 크롭 모드에서 ArUco까지의 3D 거리를 짧게 추정했다. Wi-Fi 대역폭과 교정값이 빠진 `camera_info`를 그대로 쓰는 문제도 확인했다.

- 시뮬레이션과 실차의 마커 한 변을 `10.0 cm`(`0.10 m`)로 통일했다. `camera_ros`에서 전체 시야를 유지하면서 2×2 화소를 묶었다(Full-FOV 비닝). 당시 설정은 `sensor_mode:=1640:1232`, `640×480 @ 15 FPS`, `jpeg_quality:=70`, `camera_info_url -> imx219_640x480_fullfov.yaml`, 공칭 `fx=530.0 px`다. 원격 전송 설정은 별도다.
- `aruco_docking.py`와 `semantic_map_node.py`는 초점거리가 0 이하이거나 NaN·Inf가 있는 `camera_info`를 무시한다. 영상 크기가 달라지면 초점거리와 중심 좌표의 단위도 맞춘다. [당시 보고서][r24]를 참조하라.

#### Phase 3의 동적 장애물과 Phase 4 통합

150회 중 `lidar_collision`은 53건이고 `crossfire 0/10`이었다. 앞을 가로지르거나 같은 구간을 오가는 물체를 피하려고 다음 기능을 결합했다.

- 2-Circle Soft CBF-QP(안정화 집계 `0.424 ms`), 5 Hz/10 Hz CV+Harmonic IMM, 통로 모양을 보고 건널 차선과 시점을 고르는 2D 계획기(`CrossingLaneScheduler`)를 썼다. 왕복 구간에는 통과 비용(`w_band=3.8`)을 더했다.
- `Step B-4` 초기 집계 `89/100`은 Gate 1 `30/40`과 Gate 2 `59/60`을 합친 값이다. Gate 2 충돌은 `0/60`이었다. Option 1 안정화 후에는 Gate 2를 재사용해 `90/100`이 됐다.

#### 정적 벽체를 동적으로 분류하고 대기를 반복한 문제

- 움직이는 물체가 없는 곳에서 비스듬한 벽의 일부를 움직이는 물체로 보았다(`max_dyn=2`). Option 1에서 `_is_static_wall_fragment`로 점들의 직선 정렬을 검사한다. 회전 속력이 0.45 rad/s를 넘으면 확인에 필요한 순변위를 `>= 0.25 m`로 높인다.
- 반복 대기에 대응해 `CrossingLaneScheduler`의 구역 누적 HOLD 상한을 `14.0 s`, 다시 대기하지 않는 시간을 `4.0 s`로 뒀다. 시맨틱 `phase4_sim 10/10`, `phase4_real 10/10`에서 동시 확정 동적 트랙의 최댓값은 `0`이다. Gate 1은 `31/40`, 충돌은 `8 → 6`이었다.

#### 가스 구역 통과와 가까운 물체의 관측 누락

- `mq2_escape`가 가스 구역 바깥 여유 구간에서도 작동했다. 먼저 `GAS_HAZARD`인지 확인하고 실제 구역 안에 있는지 따로 본다. 현재 위치와 경유지 사이에 구역 안으로 더 깊게 들어가는 구간이 있는지 검사한다. §2.2에 나온 대체 목표에는 예외가 있다.
- 뒤쪽 조난자가 `sem_prox`를 포화시키던 문제를 줄이려고 후방 가중치를 낮췄다. `0 < r < 0.120 m`인 광선을 버리지 않도록 하한을 두고 값을 잠시 유지했다. `cb_reset_episode`에서 제어기 내부 상태를 초기화했다. 시맨틱 각 10회에서 저상·벽·가스 위반은 `0/0/0`, `mq2=0`이었다.

#### 연기 오염과 ICP 보정 조건

연기 오염 처리에서 시뮬레이터 설정 `smoke_lidar_noise_prob`를 직접 참조했다. `Step A-2`는 센서와 ICP의 `spike_ratio`, `inlier_ratio`, `mean_err`, `num_inliers >= 25`로 `is_start_match`의 보정 한계를 선택한다. `test_stepA2_*`는 해당 함수의 소스 참조와 오염·정상 사례의 보정을 검사한다. 30 cm 드리프트가 있는 정상 사례와 `smoke_lidar_corruption` 주행 20/20회는 서로 다른 검증이다.

#### 이전 단계의 26건과 저장소 구성

<details>
<summary><strong>Baseline부터 Phase 3까지의 이전 이슈 26건 펼쳐보기</strong></summary>

각 행의 왼쪽은 문제, 오른쪽은 해결 방법이다.

|이슈|해결 방법|
|:-|:-|
|Option 2에서 실드가 정책 오류를 가리고 `0.88` 혼합이 남았다. 평가 시드 선택과 `has_nearby_sem`의 이산 전환도 점검했다.|PPO 실드 개입 비용과 `hard_sem`을 도입했다. `81f8b4c`에서 `w_blend = (0.88 + 0.12 × hard_sem) × sem_gate`다. 두 게이트가 1에 가까워지면 위험을 피하는 조향을 거의 1의 비중으로 쓴다. 0에 가까워지는 값은 원래 조향의 비중 `1 − w_blend`다. `VAL_SEEDS(10000..10119)`와 `TEST_SEEDS(20000..20119)`를 나누고 `recovery_controller.py`의 `sem_prox ∈ [0, 1]`를 연속으로 바꿨다.|
|초기 Phase 3의 3-Ch 미세조정 `v3`가 비시맨틱 환경에서 기존 엄격 통과 87/150회(58.0%)였다.|**Option 2**는 Phase 2-B 백본을 동결하고 Pre-Tanh Zero-Gated Residual과 후단 25-ray Safety Shield를 썼다. `Ch1=Ch2=0`일 때 비교 입력의 `max_abs_diff = 0.0`이었다. 이후 Clean 150회에서는 `phase2b_strict_clean`과 Option 2가 각각 96/150회(64.0%)였지만 전략별로 단독 통과한 시행이 14회씩 있었다. [§3.1][r16]과 [이력](#phase-history)을 참조하라.|
|Phase 2 고정 블렌딩(`0.70·RL`)의 `house` 협소 문틀 진동·지체|섹터 여유 거리·협소 패스 여부 기반 **Clearance-Gated Blending** 및 `ESCAPE` 중 시계열 버퍼 유지로 재학습 없이 **`48/50 (96.0%)`**, `house` `8/10 → 9/10`|
|Phase 1 `house` 약 `0.28 m` 틈새 과차단 & Phase 2 RL 수렴 정체·앙상블 상쇄|`_virtual_obstacles` `±0.03 m`/9s 튜닝으로 **5대 환경 `49/50 (98.0%)`** 달성. Phase 2 V100 **`ret_norm=25` + `nav_dist` + 선택적 DAgger 증류**로 `sim`/`real_tb3` ONNX 추출 및 **공식 Gazebo S2S `47/50 (94.0%)`** 기록 (`#30`-`#36`)|
|붕괴 건물 교착 및 다회차 `corr_y` 오프셋 누적|`/recovery/reset_episode`로 제어기 상태 초기화 및 `RollingLocalGrid(0.04m) + 2D A* + 위상 지름길 + ESCAPE` 도입|
|저상 장애물·벽 너머 단축 및 전방 밀착 정지|진입(`NORMAL_TELEOP`) 선행 관측, 실내 벽 너머 단축 차단, 전방 unpin 및 `_virtual_obstacles` 가상 접촉 장벽 추가|
|병렬 벤치마크 포트 충돌 및 `/home/lab` 경로 하드코딩|`--gz-port`/`--ros-domain-id` 워커별 격리 및 7개 파일 동적 경로 탐색 전환|
|복귀로의 신규 낙하 잔해 앞에서 계속 대기했다.|초기 4계층 구성에서 초경량 TD3 연속 제어로 국소 우회(Layer 2)를 시도하고 2D ICP로 슬립에 따른 자세 오차를 보정했다(Layer 3). [터널 시행 이력](#phase-history)에 실패와 성공을 함께 기록했다.|
|OpenCR 펌웨어 변경과의 충돌 우려|OpenCR 순정 펌웨어를 유지하고 MQ-2를 ADS1115(I2C)를 거쳐 RPi 4에 연결하는 설계로 분리했다. [회로][r23]는 실물 미검증이다.|
|`audio_capture_node` 스텁|`arecord` 기반 48 kHz PCM 스트리밍 및 Host 측 VAD + Whisper 연동 구현|
|바퀴 슬립 누적 오차|2D ICP 스캔 매칭 구현. 이후 초기 추정값 부호 오류와 `/odom` 수신 시 보정값이 덮어써지는 문제를 수정하고 지속형 SE(2) 오프셋 방식으로 변경|
|ArUco 마커가 없을 때 무한 회전|탐색 노드의 10초 타임아웃과 제어기의 12초 백업을 적용했다. 시간 종료도 완료 신호나 상태로 이어진다. 마커 정렬 성공 여부는 따로 기록해야 한다.|
|여러 터미널에서 수동 실행|Host와 Pi에 각각 `start.py`/`stop.py`를 두었다. 실차 시작 설정과 정리 범위는 [§5](#run-guide)에서 스크립트별로 확인하라.|
|WSL2 Gazebo 렌더링 및 호환성|`sim.py` 기본 모드를 WSLg `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` 로 가속을 요청하고, 드라이버 호환 문제 시 `--software`(`llvmpipe`) 폴백 지원|
|Faster-Whisper CPU 전용 실행 지연|`_preload_nvidia_cuda_libs()`로 pip cuBLAS/cuDNN 프리로드 후 CUDA INT8 GPU 가속 적용 요청(초기화 실패 시 CPU INT8로 재시도)|
|RViz2 터틀봇3 3D 모델 미표시 & YOLO CPU 병목|`disaster_cartographer.rviz`(`RobotModel` + `/robot_description`) 분리 적용 및 `yolo_max_fps=15.0` 추론 상한 도입|
|Gazebo 런치 월드 경로 하드코딩|`disaster_world.launch.py` 신규 제작을 통해 다중 월드 및 초기 위치 인자 동적 바인딩|
|대형 복합 메시 월드에서 로봇 생성 실패|기존 문서가 기록한 19개 메시의 로딩 지연에 대응해 [월드 launch](src/disaster_recovery/launch/disaster_world.launch.py)에서 `spawn_entity.py -timeout 120.0`을 지정했다.|
|가까운 경유지에서 제자리 회전 발산|아주 가까운 점을 향해 계속 돌지 않도록 방향 `atan2`를 계산하기 전에 도착부터 확인한다. 초기 `d ≤ 0.08 m`에서 다음 점으로 넘어가는 기준은 노드 선언값이다. 현재 Sim은 0.10 m, 실차는 0.12 m다.|
|타임아웃 뒤 제어기 상태가 돌아오지 않았다.|Heartbeat 경과 0.5 s 미만, 가스 위험도 0.40 미만으로 1.2초를 초과하면 `NORMAL_TELEOP`으로 복귀한다. 진행 중인 `GAS_` 복귀는 예외다. 경유지 보존은 완료 여부·위치·설정에 따른다.|
|터널 노면 휠슬립 외부 측정 왜곡|`/recovery/status`에 ICP 보정 좌표계(`POSE:x,y,th`) 실시간 브로드캐스팅 동기화|
|RViz2 SLAM 점유 격자 지도 미동기화 (검은 화면)|Cartographer `occupancy_grid_node`의 `/map` 토픽(`Durability: Volatile`)과 RViz2 설정(`Transient Local`) 간 ROS 2 DDS QoS 충돌을 진단해 `disaster_station.rviz`를 `Volatile`로 동기화|
|터널 +Y 방향 주행에서 횡오차 `e_x`의 부호가 뒤집혀 오른쪽 벽으로 쏠렸다.|헤딩 `π/2`에서 `−X`가 왼쪽이고 `+X`가 오른쪽이다. [당시 터널 시험기][r46]는 `x = -0.75`를 향해 선형 횡오차 헤딩 제어 $`\theta_{\text{target}} = 1.57 + 0.45(x - x_{\text{target}})`$를 사용했다. 기존 설명의 ‘Stanley 소각 근사’는 이 비례식의 해석이며 속도 항을 둔 전체 제어식을 구현하지 않았다.|
|Gazebo에서 시행 중 낙석(Debris) 추가·삭제|[`debris_utils.py`](scripts/host/debris_utils.py)에서 `gazebo_ros spawn_entity.py`와 `/delete_entity`를 호출하고 ROS 도메인과 로컬 통신 설정을 넘긴다. 월드를 재기동하지 않고 단절 시점에 장애물을 바꿨다.|
|ROS 2 백그라운드 데몬 XML-RPC 소켓 타임아웃(`Errno 110`)|초기 기록에는 데몬 강제 종료와 `--no-daemon`, 직접 rclpy 통신을 시도했다고 적혀 있다. 프로세스 이름으로 일괄 종료하면 다른 작업도 중단될 수 있다. 현재 벤치마크의 노드 통신과 실행별 격리 범위는 [§5](#run-guide)를 참조하라.|
|국소 회피 제어기(TD3) 시간 예산 뒤 무한 정지|`td3_max_avoid_steps`는 노드 선언 150, 두 YAML 250스텝(10 Hz 기준 25초)이다. 예산을 초과하면 정지와 2D ICP 보정을 시도하고 다음 경유지 처리를 호출한 뒤 회전 상태로 간다.|

</details>

<details>
<summary><strong>필드 테스트 체크리스트와 판정의 한계 펼쳐보기</strong></summary>

[기존 체크리스트](docs/FIELD_TEST_CHECKLIST.md)는 당시 현장 기록이다. 아래 체크 표시는 기존 보고에서 가져왔다. 체크한 항목도 이번 문서 검토에서 다시 주행해 확인한 결과는 아니다. **기존 문서의 라이터 가스 방출 절차는 사용하지 마라.** [분압 회로의 한계][r23]를 먼저 확인하라. 동작 분기와 경보는 구동부를 분리한 모의 입력으로 확인할 항목이다.

- [ ] `[ODOM LOGGER] Recorded Waypoint` 기록에서 0.30 m 이동 또는 25° 회전과 0.12 m 이동 조건을 확인한다. 근접 억제와 짧은 왕복 삭제도 구분한다.
- [ ] Host의 `host_station.launch.py`가 `Ctrl+C` 등으로 종료된 경우 다른 발행자가 없는지 확인한다. 마지막 Heartbeat 후 3.0초 초과 단절 처리와 1.0초 원격 명령 만료에 따른 정지를 따로 기록한다.
- [ ] 정지 뒤 복귀 중에는 텔레옵 입력을 무시하는지 확인한다. Heartbeat와 가스 조건으로 조종권이 돌아오는 시각도 남긴다.
- [ ] `$HOME/blackbox_logs/session_*/`에서 MJPEG와 CSV가 모두 생성됐는지, 프레임과 센서 기록을 대응시킬 수 있는지 확인한다.
- [ ] 회전 뒤 직진하는 분리 추종, 연속 추종, 지역 계획 중 어느 경로가 경유지를 역순으로 추종했는지 기록한다.
- [ ] ICP 보정이 적용된 횟수와 `[LIDAR SCAN MATCH #…]` 로그를 구분한다. 로그는 첫 보정 뒤 10회마다 남는다.
- [ ] 기존 전방 약 15 cm 사례는 모의 스캔으로 확인한다. 어떤 설정에서는 멈추고 다른 설정에서는 후진하거나 돌아갈 수 있다. 물체가 사라진 다음 동작도 기록한다.
- [ ] 도킹을 켠 경우 원점 0.50 m 이내의 인계, 마커 정렬, 타임아웃과 출발점 기준 15 cm 이내라는 기존 현장 목표를 각각 판정한다.
- [ ] 실물 가스 방출 없이 모의 `/gas/level`에서 0.40 이상일 때 복귀 전환을 확인한다. 센서 미수신과 위험도 상승을 구분한다.
- [x] Host의 `/detection/image`가 270° 보정으로 정방향으로 표시되고 사람 검출 때 `SURVIVOR LOCATED` 배너가 나온 기존 관찰이다.
- [ ] “살려주세요” 음성의 캡처·문자 변환·키워드 일치와 `/disaster/audio_alert` 발행을 구분해 확인한다.

</details>

<details>
<summary><strong>저장소의 주요 파일과 역할 펼쳐보기</strong></summary>

`0238ad4`의 주요 경로다. 별도 연구 후보와 원시 기록의 위치는 [연구 이력](#research-record)에 구분했다.

`scripts/host`는 관제 PC용, `scripts/rpi`는 로봇용 스크립트다. 호스트와 로봇의 ROS 2 패키지 코드는 `src/disaster_recovery/disaster_recovery/`, 테스트는 `src/disaster_recovery/test/`에 있다. 각 줄의 `#` 뒤가 설명이다.

```
disaster_recovery_ws/
├── README.md
├── README_DETAILED.md                    # 상세판. README.md는 일반판이다.
├── CHANGELOG.md                         # 초기 업로드부터의 변경 이력. 최신 연구는 §7에 별도 기록
├── LICENSE
├── scripts/
│   ├── host/                            # Host PC 관제·AI·시뮬레이션·벤치마크 스크립트
│   │   ├── start.py                     # 원터치 통합 런처 (--sim, --rviz, --tmux, --stop 등)
│   │   ├── stop.py                      # 호스트 + 로봇 프로세스 일괄 종료
│   │   ├── sim.py                       # Gazebo + SLAM + 복귀 제어기 + 랜덤 낙석([O]키) 시뮬레이터
│   │   ├── wasd_teleop.py               # WASD 텔레옵 (/cmd_vel_remote 발행)
│   │   ├── ab_disaster_benchmark.py     # 15대 재난 시나리오 고정 시드 A/B·Phase 4 하네스 (--proposed-strategy phase4[_real])
│   │   ├── run_phase3_semantic_suite.py # Phase 3 시맨틱 10-Trial A/B 및 E2E 녹화 스위트
│   │   ├── run_phase4_semantic_benchmark.py # Phase 4 시맨틱 10-Trial 비교 (Sim/Real, Semantic A*)
│   │   ├── record_phase4_semantic_3d.py # Phase 4 시맨틱 3D E2E 쇼케이스·키프레임 캡처기
│   │   ├── run_comp5_semantic_rescue.py # 동일 맵 6단계 Semantic Rescue 비교 하네스
│   │   ├── overlay_gazebo_hud.py        # 3D 쇼케이스 통일 4단계 텔레메트리 HUD 오버레이
│   │   ├── record_3d_evidence.py        # Gazebo 3D + RViz2(slam_toolbox /map) 30 FPS .mp4/.png 증거 캡처기
│   │   ├── plot_ab_comparison.py        # 5대 환경 맵·KPI·10회 궤적 비교 시각화 생성기
│   │   ├── summarize_all_benchmarks.py  # 15대 시나리오 통합 집계기
│   │   ├── analyze_failure_modes.py     # 전략별 실패 유형 분해 분석기
│   │   ├── refresh_visual_evidence.sh   # 대표 3D 증거 영상 일괄 재녹화
│   │   ├── start_novnc_gui.sh           # 브라우저(noVNC) 기반 GPU 가속 Gazebo/RViz2 원격 GUI
│   │   ├── train_phase2_v100.py         # V100 Dual-Track PPO/CPPO+PLR 학습 & DAgger ONNX 증류기
│   │   ├── render_option2_evolution_gifs.py # 동일 시드 Early/Mid/Final Student 3D 진화 GIF 렌더러
│   │   ├── rl_procedural_env.py         # CUDA 벡터 절차적 재난 시뮬레이터 (1ch/3ch/4ch, SIM / REAL_TB3)
│   │   ├── sync_to_gdrive.sh            # /hdd 증거 영상·그래프·JSON Google Drive 자동 동기화
│   │   ├── world_map_geometry.py        # Gazebo .world/.sdf/.dae/.obj 충돌 벽체 단면 추출기
│   │   ├── auto_disaster_trials.py      # Gazebo 다회차 자율복귀 & 동적 낙석 자동 벤치마크
│   │   ├── debris_utils.py              # Gazebo 동적 붕괴 암석 스폰/정리 유틸리티 (도메인 격리 · 좀비 차단)
│   │   ├── plot_tunnel_trials.py        # 터널 벤치마크 궤적·오차 고해상도 시각화 스크립트
│   │   ├── train_td3.py                 # Phase 1.5 TD3 국소 회피 제어기 DRL 학습 & ONNX 변환기
│   │   ├── verify_hybrid_recovery.py    # 초기 개발 단계 4개 비교군 50회 검증 스크립트 (아카이브)
│   │   ├── verify_rc_refactor.py        # recovery_controller 리팩토링 동작 불변 검증 도구: trace·bench·comments (#51)
│   │   ├── verify_s2_refactor.py        # 수치 핫패스·정책 추론 리팩토링 검증 도구: 호출 캡처·재생 digest·시간 비교·astdiff·splitcheck (#52, --stage s3 #54)
│   │   ├── blackbox_to_mp4.py           # 블랙박스 MJPEG·CSV를 시각이 찍힌 MP4로 변환 (#122)
│   │   ├── test_verify_s2_refactor.py   # verify_s2_refactor.py compare 판정·S3 단계·4채널 시나리오·세션 피클 테스트
│   │   ├── run_phase3_final_bench.sh    # 저장된 phase3_final의 전략은 phase4
│   │   ├── plot_scenario_routes_15_atlas.py # 시나리오별 궤적 대조
│   │   ├── replot_learning_curves.py     # 저장된 학습 이력으로 곡선 재작성
│   │   ├── render_retrain_evolution_gifs.py # 재학습 단계별 애니메이션
│   │   ├── render_comp5_gifs.py          # 같은 맵의 전략 비교 영상으로 GIF 작성
│   │   └── verify_extreme_stress.py     # 다중 낙석·고슬립·라이다 노이즈 극한 스트레스 검증기
│   ├── dataset/                         # 온보드 YOLO26n 데이터셋 도구 (TB3 프레임 수집 · ORG 마스크 변환 · disaster_416 병합)
│   │   ├── collect_tb3_frames.py / org_masks_to_yolo.py / download_roboflow.py
│   │   ├── build_disaster_416.py / pseudo_label_persons.py
│   │   └── build_pilot_indoor_v1.py / build_pilot_indoor_v2.py
│   ├── yolo/                            # 온보드 YOLO26n 학습(416, SGD) · FP32 NCNN 내보내기 · 출력·빈 장면 오탐 검사 · 3단계 카메라 외부 파라미터 맞춤(`fit_camera_extrinsics.py`) · 수집 세션 재생(`replay_onboard_pipeline.py`)
│   │   ├── train_yolo26n_416.py / watch_train_progress.py / eval_test_ap.py
│   │   ├── export_ncnn_fp32.py / check_ncnn_output.py / ncnn_runner.py
│   │   ├── eval_incident_windows.py / eval_empty_scene_fp.py
│   │   └── render_onboard_yolo_figures.py
│   └── rpi/                             # RPi 4 온보드 실행·보조 스크립트
│       ├── start.py / stop.py           # 로봇 기본 장치·마커 보조 노드 기동 / 종료 스크립트 (Full-FOV 1640:1232 · camera_info_url · 카메라 리매핑 · stream_gate_node · 10.0 cm 마커)
│       ├── start_all.sh / stop_all.sh   # Bringup + camera_ros (Full-FOV 1640:1232, 기본 15 FPS·JPEG q=70, Tailscale 10 FPS·q=40, /robot_local 리매핑) + 복귀 패키지(stream_gate_node 및 조건부 온보드 YOLO) 일괄 실행/종료 · SSH가 끊겨도 계속 실행, 출력 /tmp/start_all.log
│       ├── start_camera.sh              # camera_ros (640x480 @ 15 FPS, Full-FOV 1640:1232, JPEG q=70, /robot_local 리매핑 + stream_gate_node 연동)
│       ├── start_audio.sh               # AB13X USB 마이크 캡처 노드 (/robot_local/audio/raw + stream_gate_node 연동)
│       ├── aruco_detector.py            # ArUco 3D 포즈 추정 (기본 10.0 cm) & 웹 스트리밍 보조 스크립트
│       ├── audio_capture_node.py        # 단독 실행용 USB 마이크 캡처 노드 (/robot_local/audio/raw)
│       ├── bench_cbf_qp_latency.py      # CBF-QP 필터 고정 장면 지연 측정 (RPi 4·호스트 공용, ROS 불필요)
│       └── generate_marker.py           # ArUco 마커 이미지 생성기
├── docs/
│   ├── DISASTER_RECOVERY_GUIDEBOOK.md   # 종합 설계 문서
│   ├── WSL_NETWORK_SETUP.md             # 미러드 네트워킹, ROS 2, CUDA 설정
│   ├── CIRCUIT_AND_CALIBRATION.md       # 과거 MQ-2 분압안과 카메라 보정. §6.2 참조
│   ├── FIELD_TEST_CHECKLIST.md          # 과거 실행·점검 목록. 가스 방출 항목 제외
│   ├── TROUBLESHOOTING_REPORT.md        # 실차 비전(10.0 cm·Full-FOV 530 px)·네트워크·온보드 LiDAR 핵심 트러블슈팅 보고서
│   ├── TURTLEBOT3_ARUCO_GUIDE.md        # ArUco 마커 생성 및 도킹 가이드
│   ├── PATENT_ANALYSIS_AND_PRIOR_ART.md # 선행 특허 분석 보고서
│   ├── 2D_라이다_스캔매칭_및_자율복귀_보고서.md
│   ├── 2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md
│   ├── 붕괴건물_15회_자율복귀_벤치마크_분석보고서.md
│   ├── 알고리즘_및_강화학습_기법_단계별_변천사.md
│   ├── 재난환경_자율복귀_알고리즘_원리_해설_및_보고서.md
│   ├── 차세대_고도화_시맨틱_SLAM_및_RL_재학습_계획.md
│   ├── Phase4_후속_연구_방향_검토_및_설계.md
│   ├── Phase4_재검증_연구설계_및_구현계획.md
│   ├── 2026-12-06_온보드_YOLO26n_3단계_노드_설계.md # RPi 4 온보드 YOLO26n 비상 탐지 노드 설계 (단절 전환·지면 역투영·추적)
│   ├── Disaster_Recovery_TurtleBot3_Integration_Report.{md,docx}
│   ├── .nojekyll                        # GitHub Pages 정적 HTML 직접 서빙 설정
│   ├── demos/
│   │   └── crossing_lane_simulator.html # GitHub Pages 인터랙티브 2D 측면 레인 · IMM 위상 스케줄링 시뮬레이터
│   └── images/                          # 배너, 3D 쉘, 아틀라스 & evidence[,_v3,_v4,_phase4]/(3D/2D GIF·스냅샷·학습 곡선)
├── benchmark_results/                   # stepB4_gate1/2_* · opt1_fix_* · phase4_semantic · phase4_sim_150_clean · phase3_option2_clean · phase2b_strict_clean JSON
│   ├── learning_curve_histories/         # 단계와 버전별 학습 이력
│   ├── phase4_cppo_v4_4_full_training_summary.json
│   ├── phase4_cppo_v3_training_summary.json
│   ├── phase3_option2/                  # 이전 119/150 기록
│   ├── phase3_option2_clean/            # 이후 96/150 기록
│   ├── stepB4_gate1_sim/                # 초기 동적 평가의 Sim 자료
│   ├── opt1_fix_sim_crossfire/               # 안정화 후 교차 협곡의 Sim 자료
│   ├── rpi4_onnx_latency_benchmark.json # Raspberry Pi 4 Model B Rev 1.4 실기 ONNX 지연 실측 (threads=1: 2.405 ms / threads=4: 2.691 ms)
│   ├── rpi4_cbf_qp_latency_benchmark.json # RPi 4 CBF-QP 고정 장면 반복 측정 (좁은 복도 1.054 ms / 빈 공간 0.119 ms)
│   └── host_i9_10900x_cbf_qp_latency_benchmark.json # 같은 장면 i9-10900X 비교 (좁은 복도 0.258 ms / 빈 공간 0.026 ms)
├── semantic_maps/                       # /semantic_map/save_map 4종 아티팩트 (raw_map.png, raw_map.yaml, semantic_objects.json, semantic_map_overlay.png)
└── src/disaster_recovery/
    ├── package.xml / setup.py / setup.cfg
    ├── config/
    │   ├── recovery_params.yaml         # 시뮬레이션 기본 파라미터 (Phase 4 CBF/IMM/Semantic A* 스위치 기본 꺼짐)
    │   ├── recovery_params_real.yaml    # 실물 TurtleBot3 Burger(Track B) 복귀 프로파일 (`cbf_v_min: -0.08`, `cbf_w_w: 0.12`, `shortcut_rejoin_dist_m: 1.6`, `unstuck_window_sec: 4.5`, `marker_size_m: 0.10`)
    │   ├── semantic_map_params.yaml     # Phase 3/4 단안-LiDAR 투영·마커 승격·위험 반경 파라미터
    │   ├── imx219_640x480_fullfov.yaml  # Sony IMX219 Full-FOV 2×2 비닝 (1640:1232 → 640×480, 공칭 fx=fy=530.0 px) 카메라 내부 파라미터
    │   ├── onboard_yolo_params.yaml     # 온보드 YOLO26n 3단계 노드 파라미터 (2026-12-07 실측 `camera_height_m: 0.1109` · `model_dir: ""` 기본 빈 값, 시작 시 모델 경로 지정 가능 · `image_topic: /robot_local/camera/image_raw/compressed` · `rotation_angle: 270`)
    │   ├── debris_obstacle.sdf          # Gazebo 시뮬레이션용 낙하 붕괴 잔해(Debris) SDF 모델
    │   ├── sim_policy_student_phase4.onnx           # Phase 4 Track A 시뮬용 4ch CPPO 신경망 (574.2 KiB, Sim v4.4)
    │   ├── real_tb3_policy_student_phase4.onnx      # Phase 4 Track B 실물 TB3용 4ch CPPO 신경망 (403.8 KiB, Real v3, RPi 4 2.405 ms)
    │   ├── sim_policy_student_phase4_m3.onnx / real_tb3_policy_student_phase4_m3.onnx # 356.1 KiB씩, 별도 비교 모델
    │   ├── sim_policy_student_semantic_v3.onnx      # Phase 3 Option 2 Track A 시뮬용 3ch 신경망 (415.0 KiB, frozen_residual)
    │   ├── real_tb3_policy_student_semantic_v3.onnx # Phase 3 Option 2 Track B 실물 TB3용 3ch 신경망 (415.0 KiB, frozen_residual)
    │   ├── sim_policy_student.onnx      # Phase 2-B Track A 시뮬용 1ch 신경망 (231.6 KiB)
    │   ├── real_tb3_policy_student.onnx # Phase 2 초기 Track B 실물 TB3용 1ch 신경망 (231.6 KiB)
    │   ├── recovery_td3.onnx            # Phase 1.5 TD3 Baseline ONNX 신경망 (99.6 KiB)
    │   ├── recovery_td3.pth             # PyTorch 학습 가중치 체크포인트
    │   ├── camera_info_sample.yaml      # 예시값 (직접 캘리브레이션 값으로 교체 권장)
    │   ├── disaster_cartographer.rviz   # SLAM + RobotModel (/robot_description) RViz2 레이아웃
    │   └── disaster_station.rviz        # AI 영상(`/detection/image`)·시맨틱 마커 포함 관제용 RViz2 레이아웃
    ├── launch/
    │   ├── disaster_world.launch.py     # 다중 재난 월드 + 커스텀 버거 모델 스폰 런치
    │   ├── robot_onboard.launch.py      # RPi 4 온보드 기본 런치 (recovery / gas / blackbox / audio / stream_gate, 도킹을 켜면 aruco)
    │   ├── robot_onboard_real.launch.py # 실물 TurtleBot3 Burger(Track B, stream_gate 포함, YOLO와 ArUco 기본 꺼짐) 전용 온보드 런치
    │   └── host_station.launch.py       # Host PC (AI 파이프라인 · semantic_map_node · use_rviz · use_web_hud)
    ├── models/turtlebot3_burger/        # LiDAR <visualize>true</visualize> 및 카메라 포함 SDF
    ├── web/
    │   ├── hud.css                      # 네트워크 없이 읽는 스타일시트
    │   └── phase4_telemetry_hud.html    # 통합 웹 관제 대시보드 UI (/map SLAM · TB3 URDF · YOLO MJPEG · D-Pad · H 토글 · 오프라인 데모)
    ├── worlds/                          # 붕괴 건물·터널·하우스·미로·U포켓·시케인·교차로·연기·시맨틱 등 Gazebo 월드 (11종)
    ├── disaster_recovery/
    │   ├── recovery_controller.py       # 계층형 복귀 제어기 노드 (4ch RL · 2-Circle CBF-QP · Step A-2 ICP 보정 · cancel_aruco_docking · 열린 코너 RL-A* 가드), 아래 6개 모듈(#51 분리)의 공개 이름 다시 내보내기
    │   ├── recovery_types.py            # SystemState · Waypoint · _POSE_ABS_LIMIT_M
    │   ├── recovery_math.py             # normalize_angle(s) · quaternion_to_yaw · apply_motor_deadzone · compute_rl_blend_weight
    │   ├── fast_paths.c                # A* 탐색과 최근접점 찾기의 C 구현. 빌드한 파일이 없으면 Python으로 계산 (#117)
    │   ├── asset_paths.py               # 모델·설정 자산 경로 해석 (패키지 share → 소스 config)
    │   ├── semantic_object_cache.py     # 온보드 시맨틱 객체·가스 위험 캐시 (SemanticObjectCache)
    │   ├── scan_matching.py             # 2D SVD ICP (icp_match_2d) · 연속 스캔 ICP 속도 추정
    │   ├── crossing_lane_scheduler.py   # 협소 개구부 횡단 (lane, 출발 시각) 스케줄러 (CrossingDecision · CrossingLaneScheduler)
    │   ├── cbf_safety_shield.py         # 2-Circle Soft CBF-QP 실시간 안전 필터 (`lateral_singularity` 완화 · 회복 광선 래치 해제 · `enforce_post_deadzone_safety`)
    │   ├── variable_robust_cbf.py      # 정지할 때까지의 이동량으로 명령을 승인하는 가변 Robust CBF (기본값 꺼짐, #110·#113)
    │   ├── robust_cbf_output.py        # 가변 Robust CBF를 제어기 출력에 연결 (#111)
    │   ├── dynamic_tracker.py           # 5 Hz/10 Hz CV+Harmonic IMM 동적 추적기 (`_is_static_wall_fragment` 공선성 필터)
    │   ├── local_grid_planner.py        # RollingLocalGrid(0.04m, 분리형 거리 변환) + 2D A* (`hard_deadline`/trailing breadcrumb 분리) + 축방향 스윕/시맨틱 비용맵 + ROTATE_ALIGN 히스테리시스 + side-pin/oscillation ESCAPE
    │   ├── rl_context_policy.py         # 16스텝 시계열 + 1ch/3ch/4ch 12×12 Ego 코스트맵 ONNX 추론기 (`ContextRLStudentPolicy`)
    │   ├── semantic_mapper_core.py      # 단안 RGB-2D LiDAR 투영 퓨전(Eq.3 보정·270° CCW·전경 클러스터링·Alg.1/2·`CameraIntrinsics.scaled`)
    │   ├── semantic_map_node.py         # ROS 2 시맨틱 SLAM 관제 노드 (/semantic_map/markers·cached_objects·save_map·해상도 intrinsics 스케일링)
    │   ├── td3_policy.py                # 28차원 상태 추출기 및 TD3 ONNX 엣지 추론 엔진
    │   ├── aruco_docking.py             # solvePnP 도킹 P-제어 (`10.0 cm`) + `/aruco/dock_trigger=False` 즉시 취소 + intrinsics 스케일링 + 10초 가드
    │   ├── cmd_vel_watchdog.py          # /cmd_vel 감시: 이동 명령 뒤 1.2초 동안 새 명령이 없으면 정지 명령 발행 (별도 프로세스)
    │   ├── stop_signals.py             # 종료 신호 때 정지 명령을 보낸 뒤 ROS를 닫는 공통 코드 (#103·#104)
    │   ├── onboard_yolo_decode.py       # 온보드 YOLO26n NCNN 출력 해석 (2D/3D 정규화 · 레터박스 · 클래스별 NMS, numpy만)
    │   ├── onboard_yolo_runtime.py      # 온보드 YOLO26n NCNN FP32 실행 (매니페스트 검사 · 스레드 환경 · 예열)
    │   ├── onboard_yolo_geometry.py     # 상자 하단 중심 지면 역투영 (지평선·거리·하단 잘림 가드 · 카메라 옆 장착 회전)
    │   ├── onboard_yolo_tracker.py      # 온보드 추적 (중앙값·EMA·TTL·3회 확인 후 발행) · 실행별 marker_id · cached_objects JSON
    │   ├── onboard_yolo_supervisor.py   # heartbeat 단절 전환·복귀 히스테리시스 · 온도 감속
    │   ├── onboard_yolo_ncnn_node.py    # 온보드 YOLO26n 3단계 노드 (기본 단절 시 목표 2.5 Hz 탐지 → /semantic_map/cached_objects, `python3 -m`)
    │   ├── host_ai_pipeline.py          # YOLO26n(처리 목표 15 FPS) + Faster-Whisper(CUDA INT8) + Heartbeat 10Hz (`/host/enable_heartbeat`)
    │   ├── survivor_alert_gate.py       # 조난자 연속 검출과 재경보 간격
    │   ├── web_telemetry_node.py        # 통합 웹 관제 브리지 노드 (`http://localhost:8080`, 단독 실행 시 host_station+Cartographer 자동 기동 옵션, SSE/MJPEG/D-Pad)
    │   ├── gas_sensor_node.py           # ADS1115 → EMA → /gas/level
    │   ├── ads1115_mq2.py               # ADS1115 드라이버 + MQ-2 계산 (ROS 비의존)
    │   ├── blackbox_recorder.py         # 카메라 JPEG를 그대로 저장(#122)·CSV 기록 (Wi-Fi 송신 차단은 stream_gate_node 담당)
    │   ├── stream_gate_core.py          # Wi-Fi 송신 게이트 순수 상태 머신·카운터 (FailoverSupervisor 재사용, ROS 비의존)
    │   ├── stream_gate_node.py          # Wi-Fi 송신 게이트 노드 (/robot_local/* → raw bytes 중계·차단, /stream_gate/status 1 Hz)
    │   └── audio_capture_node.py        # arecord → /robot_local/audio/raw (stream_gate_node 중계)
    └── test/
        ├── test_ads1115_mq2.py          # ADS1115/MQ-2 단위 테스트
        ├── test_cbf_safety_shield.py    # 2-Circle Soft CBF-QP · mq2_escape · 초근접 클램프 · NaN·inf 안전 정지 · 가중치/경계 검사 · 분할 전 특성화 테스트
        ├── test_codex_fixes_64.py       # GitHub Codex 리뷰 수정(#64): SHA-256 병합·TB3 회전/양방향 가드·폴리곤·low_obstacle·NaN 스탬프 동결·ID 비재사용 테스트
        ├── test_dataset_tools.py        # 온보드 YOLO 데이터셋 도구 테스트
        ├── test_dynamic_tracker.py      # 5 Hz/10 Hz CV+Harmonic IMM · 정적 벽체 필터·비유한 각도·자세·범위 밖 자세 스캔 테스트
        ├── test_dynamic_tracker_ch3_cache.py # 명시 시간 지평 Ch3 외삽 캐시 재사용 테스트
        ├── test_hybrid_recovery.py      # 2D ICP, TD3, Dual-ONNX 지연, Clearance-Gate, 실차 프로파일 · 각도 정규화 4종 테스트
        ├── test_lateral_stall_fixes.py  # 2-Circle 횡방향 특이점 · 회복 래치 · side-pin/진동 탈출 · 데드존 재검증 · 기억 만료/제어기·Method A·EMERGENCY_STOP·링크 복구 안전 정지 테스트
        ├── test_lidar_despike.py        # LiDAR despike 필터 손계산 스캔 고정 테스트
        ├── test_local_grid_planner.py   # RollingLocalGrid, A*, 축방향 스윕/시맨틱 비용맵 · 분할 전 특성화 · 메모리 배치 · 탈출 pop·측면 고착 테스트
        ├── test_nonfinite_followups_58.py # PR #1(#50) 5차 검수 후속: 비유한 사원수·teleop Twist·cb_gas·proposed fail-safe 기억·대형 angle_increment·트래커 비유한 시각·CBF 곱셈 오버플로 테스트
        ├── test_onboard_yolo_fit.py     # 온보드 YOLO 카메라 외부 파라미터 4-DOF(롤 포함) 맞춤 테스트
        ├── test_onboard_yolo_geometry.py # 온보드 YOLO 지면 역투영·롤·회전 테스트
        ├── test_onboard_yolo_node.py    # 온보드 YOLO 3단계 노드·제어기 캐시 계약 테스트
        ├── test_onboard_yolo_replay.py  # 온보드 YOLO 수집 세션 재생 테스트
        ├── test_onboard_yolo_runtime.py # 온보드 YOLO NCNN 실행 모듈 테스트
        ├── test_onboard_yolo_supervisor.py # 온보드 YOLO 단절 전환·온도 감속 테스트
        ├── test_onboard_yolo_tools.py   # 온보드 YOLO NCNN 출력 해석 · 학습·내보내기 도구 테스트
        ├── test_onboard_yolo_tracker.py # 온보드 YOLO 추적·marker_id·발행 형식 테스트
        ├── test_phase4_batch_regression_fixes.py # Step A-2 ICP · CrossingLaneScheduler · Option 1 회귀 테스트
        ├── test_phase4_cvar_env.py      # 4-Ch CVaR 절차적 환경 테스트
        ├── test_plot_scenario_routes_atlas.py # 클린 3단계 시나리오 아틀라스 로더·시드·잔해 일치 검증 테스트
        ├── test_policy_inputs.py        # 정책 입력 특성화: 빈 구간 채우기·근접 래치·2·5채널 패치·TD3 무효 광선 테스트
        ├── test_real_field_fixes.py     # 열린 코너 A* 기아 · ROTATE_ALIGN 히스테리시스 · RL-A* 가드 · ArUco 취소/intrinsics 테스트
        ├── test_recovery_controller_api.py # recovery_controller 공개 이름 다시 내보내기 계약 테스트
        ├── test_recovery_math.py        # normalize_angles 원소별 비트 동일 테스트
        ├── test_replot_learning_curves.py # 학습 곡선 이력 재작도 SHA-256 일치 및 시드 불일치 검증 테스트
        ├── test_review_fixes_63.py      # 외부 검토 수정(#63): _astar_pass_a 경계·scan_angles_finite_f32·0 간격 다광선 안전 정지 테스트
        ├── test_s2_api.py               # 수치 핫패스 3개 모듈 import·의존·시그니처 계약 테스트
        ├── test_s3_api.py               # 정책 추론 2개 모듈 import·의존·시그니처·state_dict·torch 없는 추론 계약 테스트
        ├── test_scan_range_validity.py  # LaserScan 유효 범위(REP 117) · 제어기 범위 초과 → +inf · 연기 모델 불변 · 블랙박스 최솟값 테스트
        ├── test_semantic_controller.py  # 1ch/3ch/4ch ONNX 자동 판별, 시맨틱 캐시, 스위치 테스트
        ├── test_semantic_mapper.py      # 단안-LiDAR 투영, Eq.3 보정, Alg.1/2, intrinsics 스케일링 테스트
        ├── test_semantic_rl_env.py      # 3ch 관측 공간, Modality Dropout 테스트
        ├── test_pre_demo_fixes.py       # 막다른 길·시야·경유지 교정
        ├── test_recovery_safety_watchdogs.py # 스캔 및 원격 속도 명령 만료
        ├── test_survivor_alert_gate.py  # 조난자 경보 시점
        ├── test_web_telemetry.py        # 관제 브리지와 화면 동작
        ├── test_web_hud.cjs             # Chrome에서 관제 화면과 연결 단절·복구 검사
        ├── test_stream_gate.py          # Wi-Fi 송신 게이트 순수 로직·상보성·rclpy 바이트 일치·QoS·즉시 재개/재차단·YAML 정합 테스트
        ├── test_cmd_vel_watchdog.py     # /cmd_vel 감시 노드 (#108)
        ├── test_aruco_docking_pose.py  # 도킹 표지 각도 (#115)
        ├── test_contact_evaluation.py  # 접촉 기록 판정
        ├── test_deterministic_astar_budget.py # 칸 수로 제한한 A*
        ├── test_fast_paths_identical.py # C와 Python 계산의 비트 동일 (#116·#117)
        ├── test_pre_disconnect_localization.py # PL-ICP 위치 보정 (#102·#109·#112)
        ├── test_robust_cbf_output.py   # 가변 Robust CBF 연결 (#111·#113)
        ├── test_shutdown_and_lock_safety.py # 종료 신호 때 정지 (#103·#104)
        ├── test_stepb_hot_path.py      # Step B 빠른 계산 (#106)
        ├── test_variable_robust_cbf.py # 가변 Robust CBF 승인 판정 (#110·#113)
        ├── test_start_all_script.py     # start_all.sh의 SSH 단절 생존과 Ctrl+C 종료 (#108), LiDAR 자동 복구 (#121), 멈춘 카메라 강제 종료 (#123)
        └── test_blackbox_recorder.py    # 블랙박스 JPEG 저장과 PC MP4 변환 (#122)
```

</details>

<a id="return-20261223"></a>

### 7.18 복귀 위치 보정, 안전 필터, 로봇 설치 (2026-12-22–23)

[`#101`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-101)부터 [`#123`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-123)까지의 요약이다. 시뮬레이션은 Gazebo에서 시드마다 한 번씩 돌렸다. "엄격 성공"은 접촉 없이 출발점으로 돌아온 경우다. 로봇 시험은 모두 바퀴를 띄우고 했다.

#### 복귀 위치 보정

바퀴 회전만으로 위치를 계산하면 바퀴가 헛돌 때 로봇이 출발점을 잘못 안다. 그래서 통신이 끊기기 전과 복귀 중에 레이저 스캔을 저장한 스캔에 맞춰(PL-ICP) 위치와 방향을 고치는 선택 기능을 넣었다([`#102`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-102)·[`#109`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-109)·[`#112`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-112)). 아래는 결함을 찾고 고치는 데 쓰지 않은 새 시드의 결과다([`#114`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-114)).

|시나리오 15종 × 시드 3개|보정 끔|보정 켬|
|-|-:|-:|
|엄격 성공|16/45|**26/45**|
|접촉이 있었던 실행|5|3|
|끝 위치 오차 중앙값|1.915 m|0.120 m|
|0.5 m 안에서 끝난 실행|18|36|

- 정확 McNemar 검정의 p는 0.031이다. 14건을 얻고 4건을 잃었다. 시나리오 15종을 단위로 다시 검정하면 p는 0.10이라, 처음 보는 환경에서도 좋아진다고 확정할 수 없다.
- 붕괴 건물 4종은 0 → 7/12건으로 늘고, 집 2종은 5 → 2/6건으로 줄었다.
- 실차 설정에서는 꺼져 있다. 바닥에서 끔과 켬을 비교한 뒤 정한다.

![B005. 왼쪽 파란색은 보정 끔으로 12.59 m 떨어져 끝난다. 오른쪽 파란색은 결함을 고치기 전 코드, 주황색은 고친 뒤 코드로 0.08 m에서 끝난다](docs/images/evidence/r8_localisation_B005.png)

두 그림은 이 기능이 부족했던 때와 결함을 고친 때의 기록이다. 모두 시드 하나의 결과다.

|`[PNG]` 단절 전 보정만으로는 부족했다 (N056)|`[PNG]` 복귀 중 보정의 결함을 고친 전후 (N123)|
|:-:|:-:|
|<img src="docs/images/evidence/r8_outbound_correction_N056.png" width="100%" alt="[PNG] N056 outbound correction off and on">|<img src="docs/images/evidence/r8_keyframe_sync_N123.png" width="100%" alt="[PNG] N123 return localisation before and after the keyframe fix">|
|파란색은 실제 위치, 주황색은 로봇이 계산한 위치다. 오른쪽은 단절 때 위치가 정확했지만 복귀 중 바퀴가 헛돌아 실제로는 16.31 m 떨어져 끝났다.|파란색은 보정 끔, 주황색은 켬이다. 고치기 전에는 잔해 벽에 부딪히고 2.54 m, 고친 뒤에는 접촉 없이 0.64 m 떨어져 끝났다. 이 시드에서는 끈 쪽이 0.38 m로 더 가깝다.|

#### 가변 Robust CBF

앞으로 멈출 때까지 움직일 거리를 계산해, 장애물에 닿을 수 있는 명령을 막는 선택 기능이다([`#110`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-110)·[`#111`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-111)·[`#113`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-113)). 대표 시드 19건에서 방향을 따지지 않는 방식은 엄격 성공이 7건에서 0건으로, 방향을 따지는 방식은 4건으로 줄었다. 로봇이 장애물 옆에서 멈춘 뒤 빠져나오지 못하기 때문이다. 40 mm 간격을 항상 지켜 주지도 않는다. 이미 그보다 가까우면 닿지 않는 것만 지키며, 바퀴가 미끄러지거나 장애물이 LiDAR보다 낮으면 성립하지 않는다. 기본값은 꺼짐이다.

|`[PNG]` 방향을 따지지 않는 방식, 끔과 켬 (N121, B097)|`[PNG]` 방향을 따지는 방식, 결함 수정 전후 (B097)|
|:-:|:-:|
|<img src="docs/images/evidence/r8_robust_cbf_on_off.png" width="100%" alt="[PNG] Variable robust CBF off and on">|<img src="docs/images/evidence/r8_directional_cbf_B097.png" width="100%" alt="[PNG] Directional CBF before and after the fixes">|
|파란색은 끔, 주황색은 켬이다. 켜면 장애물과의 거리는 늘지만 4.69 m, 5.49 m 떨어진 곳에서 멈춘 채 끝난다.|파란색은 수정 전, 주황색은 수정 후다. 네 실행 모두 출발점에 돌아오지 못했다.|

#### Raspberry Pi 4B 계산 시간

제어 한 주기는 100 ms다. 표의 "넘은 주기"는 이 시간을 넘긴 횟수다.

|바꾼 것|조건|넘은 주기, 전 → 후|
|-|-|-:|
|중복 계산과 메모리 할당 제거([`#116`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-116))|기록 재생, 탐색 2,000칸 제한|28 → 0번|
|탐색과 최근접점 찾기를 C로 교체([`#117`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-117))|기록 재생, 카메라·YOLO 함께, 759주기|113 → 25번|
|블랙박스가 카메라 JPEG를 그대로 저장([`#122`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-122))|바퀴를 띄운 복귀, 카메라·YOLO 함께, 조건마다 2회|18/856 → 3/736|

C로 바꾼 계산은 45개 주행에서 Python과 같은 명령을 냈다. 탐색은 시간이 아니라 칸 수로 제한한다(`astar_deterministic_budget`, 2,000칸). 시간으로 제한하면 빨라진 만큼 더 넓게 찾아 계산 시간이 줄지 않는다. 4,000칸이나 제한 없는 탐색이 복귀를 더 잘한다는 증거는 없었다.

|`[PNG]` 중복 계산을 없앤 전후, 제어기만 실행|`[PNG]` Python과 C, 카메라·YOLO 함께 실행|
|:-:|:-:|
|<img src="docs/images/evidence/r8_pi_tick_N123.png" width="100%" alt="[PNG] Tick time on the Pi before and after #116">|<img src="docs/images/evidence/r8_pi_tick_load_N123.png" width="100%" alt="[PNG] Tick time on the Pi with camera and YOLO, Python and C">|
|N123 기록을 Pi에서 재생했다. 최대 126 → 90 ms, 100 ms를 넘은 주기 28 → 0번이다.|같은 기록의 복귀 60초 이후다. 최대 172 → 128 ms, 100 ms를 넘은 주기 113 → 25번이다.|

|`[PNG]` 시간 제한과 칸 수 제한 (B081)|`[PNG]` 탐색 칸 수를 늘렸을 때 (B034)|
|:-:|:-:|
|<img src="docs/images/evidence/r8_astar_budget_B081.png" width="100%" alt="[PNG] Wall-clock limit and expansion budget">|<img src="docs/images/evidence/r8_search_limit_B034.png" width="100%" alt="[PNG] Search limit of 2,000 cells, 4,000 cells and none">|
|같은 조건으로 두 번씩 돌렸다. 시간으로 제한하면 두 주행이 최대 4.62 m 갈라지고, 칸 수로 제한하면 똑같다. 네 번 모두 복귀에는 실패했다.|2,000칸은 0.20 m, 4,000칸은 0.24 m, 제한 없음은 0.59 m 떨어져 끝났다. 더 많이 찾는다고 더 잘 돌아오지는 않은 예다.|

#### 멈춤과 복구

|상황|지금 동작|확인|
|-|-|-|
|제어기를 종료 신호로 끝냄([`#103`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-103)·[`#104`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-104)·[`#105`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-105))|정지 명령을 보낸 뒤 끝난다.|바퀴를 띄운 로봇에서 유효 36회 모두 정지|
|제어기가 강제로 끝나거나 멈춤([`#108`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-108))|별도 노드 `cmd_vel_watchdog`가 정지 명령을 보낸다.|15/15회, 1.33–1.42초 안에 정지|
|SSH가 끊김([`#108`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-108))|로봇의 노드는 계속 실행된다.|모든 노드 생존|
|복귀 중 스캔이 한 번도 없음([`#119`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-119))|바퀴를 멈추고 첫 스캔을 기다린다.|바퀴를 띄운 로봇에서 명령 152개 모두 0|
|시작할 때 LiDAR가 침묵([`#121`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-121))|USB 전원을 껐다 켠다. 최대 두 번 한다.|25번 시작해 6번 침묵, 6번 모두 복구|
|카메라가 종료 때 멈춤([`#123`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-123))|1초 뒤 강제로 끝낸다.|13번 시작해 13번 모두 영상이 나옴|
|로봇을 13시간쯤 켜 둠([`#120`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-120))|카메라 영상 시각을 노드 시계로 찍어 온보드 YOLO가 영상을 버리지 않는다.|시계를 0.6초 벌린 시험에서 처리한 영상 0 → 33장|

#### 남은 한계

- 바닥에서 복귀 성공률과 위치 오차를 재지 않았다. 바퀴를 띄운 시험은 계산 시간과 정지만 말해 준다.
- 주행 중에 LiDAR가 침묵하면 로봇은 멈춘 채 남는다. USB 전원을 끄면 바퀴 보드의 연결도 끊겨 주행 중에는 같은 방법을 쓰지 못한다. 침묵하는 원인은 모른다.
- LiDAR보다 낮은 물체는 카메라 검출에만 기댄다. 감긴 멀티탭은 검출했지만([§2.6](#onboard-yolo)), 바닥에 깔린 전선처럼 가는 물체는 확인한 기록이 없다.
- ArUco 도킹은 실차 설정에서 껐고, 노드도 시작하지 않는다([`#115`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-115)·[`#118`](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-118)).

---

## 8. 관련 문서 · 선행 특허 · 참고 문헌 · 라이선스

### 8.1 관련 문서 인덱스

> 설계 → 알고리즘·결과 → 후속 계획 순으로 읽을 수 있다. 아래 자료는 작성 시점의 설명을 보존한다. 동작은 어떤 코드와 설정으로 시작했는지 확인하라. 성적은 어떤 시험 결과와 판정 기준을 썼는지 확인하라. 후속 실험과 반례는 [§7](#research-record)에 정리했다.

|분류|문서|내용|
|:-|:-|:-|
|**① 설계**|[상세판 README](README_DETAILED.md)|같은 기술 내용과 절 구성|
||[종합 설계 가이드북](docs/DISASTER_RECOVERY_GUIDEBOOK.md)|전체 구조·동작 원리·상태 머신|
||[통합 구축 보고서](docs/Disaster_Recovery_TurtleBot3_Integration_Report.md) ([docx](docs/Disaster_Recovery_TurtleBot3_Integration_Report.docx))|YOLO26n·오디오·ArUco 연동 구축 내역|
|**② 알고리즘·결과**|[단계별 알고리즘·RL 변천사](docs/알고리즘_및_강화학습_기법_단계별_변천사.md)|Baseline→Phase 4 기법 총정리|
||[자율복귀 원리 해설·벤치마크][r44]|15종 150회 Clean A/B 결과·Phase 3 시맨틱·Phase 4 (`Step B-4` 100-Trial·Option 1·시맨틱 10-Trial) 종합 보고서|
||[2D 라이다 스캔매칭 보고서](docs/2D_라이다_스캔매칭_및_자율복귀_보고서.md)|ICP 오차 보정·Layer-0 필터·시맨틱 투영|
||[Phase 4 연구 원고](docs/paper/iros_disaster_recovery_phase4.md)·[TeX](docs/paper/iros_disaster_recovery_phase4.tex)·[PDF](docs/iros_disaster_recovery_phase4.pdf)|`9cc3498` 시점의 방법·실험·한계다. 이후 후보의 실험이나 게재 실적을 나타내지 않는다.|
||[온보드 YOLO26n 노드 설계][r36]|3단계 설계와 [Pi에 설치된 v5][r7]의 차이를 참조하라.|
|**③ 후속 설계**|[Phase 4 재검증 연구설계·구현계획][r31]|코드·실측 기반 비판적 재검증, Soft-CBF-QP·CVaR-RL 수식 및 5개 전략의 기능별 비교 계획. [R8 프로토콜][r6]과 판정 조건이 다르다.|
||[Phase 4 후속 연구 검토·설계](docs/Phase4_후속_연구_방향_검토_및_설계.md)|GRU·World Model·Risk-Sensitive RL·Safety Shield 기술 타당성 및 로드맵|
||[시맨틱 SLAM·RL 재학습 보고서][r41]|Phase 3 설계와 당시 시뮬레이션|
|**④ 설치·운용**|[WSL 네트워크 설정](docs/WSL_NETWORK_SETUP.md)|미러드 네트워킹·ROS 2·CUDA|
||[회로·카메라 캘리브레이션](docs/CIRCUIT_AND_CALIBRATION.md)|MQ-2 분압안의 [전압 주의 사항][r23]·카메라 보정 ([`imx219_640x480_fullfov.yaml`][r50])|
||[ArUco 도킹 가이드](docs/TURTLEBOT3_ARUCO_GUIDE.md)|마커 생성 (`10.0 cm`)·도킹 절차|
||[필드 테스트 체크리스트](docs/FIELD_TEST_CHECKLIST.md)|당시 절차. 기존 가스 방출 항목은 사용하지 마라.|
||[실차 핵심 트러블슈팅 보고서][r24]|ArUco `10.0 cm`·Full-FOV `1640:1232` (`530.0 px`)·로컬 Wi-Fi 전환·온보드 LiDAR 페일세이프|
||[RPi 4 실기 ONNX 지연 벤치마크][r18]|Raspberry Pi 4 Model B Rev 1.4 (`onnxruntime 1.19.2`) 실측 지연 JSON (`threads=1` 평균 `2.405 ms`)|
||[RPi 4 CBF-QP 고정 장면 지연 벤치마크][r19]|좁은 복도 장면 RPi 4 `1.054 ms`/i9 `0.258 ms` ([i9 비교 JSON][r20], [측정 스크립트][r33])|
||[통합 웹 관제 브리지 노드][r47]|`http://localhost:8080` 웹 HUD ([`phase4_telemetry_hud.html`][r48])·독립 실행 시 관제 자동 기동 옵션|
|**⑤ 이력·아카이브**|[변경 이력 (CHANGELOG)](CHANGELOG.md)|2026-11-05 초기 업로드부터 11월 20–21일 Phase 3 기록까지|
||[트러블슈팅 총정리](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md)|`#01`–`#60`, `#62` 이후의 시도(`#61` 예약). `3793862`는 `#70`, `0238ad4`는 `#77`까지다. 로컬 후속 기록 `#78`–`#95`는 접촉 계측과 하네스 검증을, `#96`은 NumPy·SciPy와 ROS 2 실행 환경을, `#97`은 웹 관제와 ROS 토픽 동기화를, `#98`은 장비별 ONNX Runtime 선택과 클린 빌드를 다룬다.|
||[붕괴건물 15회 분석 (초기)][r43]|2026-11-13 초기 실패 원인 진단|
|**⑥ 지식재산권**|[선행 특허 분석][r52]|2026-11-15의 비교 자료(v3.0). 아래 공보 대조 사항을 참조하라.|

### 8.2 선행 특허 및 IP 분석

[기존 선행기술 분석(v3.0)][r52]은 신규성(Novelty), 진보성(Inventive Step)과 실시 자유(FTO) 검토를 목적으로 한국·미국의 특허 문헌(KIPRIS·USPTO)을 모았다. 공개 때와 등록 때 나온 문헌을 함께 세면 14개다. 출원번호가 같은 02·07번을 한 묶음으로 보면 13개 패밀리다. 아래는 공보의 기술 내용과 이 프로젝트 구현의 비교다. **권리 유효성, 신규성·진보성, 비침해나 FTO를 판정한 결과가 아니다.**

- [국립금오공대 연구실의 등록 목록](https://sites.google.com/view/kumohsvl/patents)과 [대학 출원 정보](https://i-dap.kumoh.ac.kr/pages/sub.htm?mode=view&mv_data=aWR4PTcyNCZzdGFydFBhZ2U9ODAmbGlzdE5vPTI1MjcmdGFibGU9Y3NfcGF0ZW50X291dCZuYXZfY29kZT1rdW0xNzYyMzg4OTI2JmNvZGU9JnNlYXJjaF9pdGVtPSZzZWFyY2hfb3JkZXI9Jm9yZGVyX2xpc3Q9Jmxpc3Rfc2NhbGU9JnZpZXdfbGV2ZWw9JnZpZXdfY2F0ZT0mdmlld19jYXRlMj0%3D%7C%7C&nav_code=kum1762388926)는 02·07번을 출원번호 `10-2024-0033568`로 연결한다. 등록일은 2026-06-22다. 이 두 Google Patents 링크의 본문은 직접 열리지 않아 대학 기록으로 대조했다.
- 미국 10번은 iRobot의 출원이다. 명세서에 `retrotraverse`가 언급되나 청구항 1은 두 로봇 차량과 연결 구조를 다룬다. 기존 표의 Foster-Miller·QinetiQ·TALON 귀환 전용 특허라는 설명을 수정했다. 12번의 최초 출원인은 유럽원자력공동체(Euratom)다. 기존 자료의 NavVis 표기도 수정했다.

<details>
<summary><strong>핵심 선행 특허 13개 패밀리 (14개 문헌) 비교표 펼쳐보기</strong></summary>

|#|문헌 (최초 출원인·공보 연도)|기술 내용|이 프로젝트의 구현과 한계|
|:-:|:-|:-|:-|
|01|[KR 10-2041139 B1](https://patents.google.com/patent/KR102041139B1/ko) (한국로봇융합연구원, 2019)|드론 중계기 설치와 로봇 위치 인식|외부 중계기가 없어도 로봇에서 단절을 판정하고 비상 정지와 역추적을 시작하도록 설계했다.|
|02/07|[KR 10-2982472 B1](https://patents.google.com/patent/KR102982472B1/ko)·[KR 10-2025-0137210 A](https://patents.google.com/patent/KR20250137210A/ko) (국립금오공대 산학협력단, 2026·2025)|분리형 재난로봇의 본체와 분리 로봇, 와이어를 이용한 회수|소형 로봇 한 대가 저장한 경유지와 상태 머신으로 복귀한다.|
|03|[KR 10-2174445 B1](https://patents.google.com/patent/KR102174445B1/ko) (경북대 산학협력단, 2020)|다중 드론 네트워크 자가 복구|마지막 Heartbeat에서 3.0 s를 초과하면 원격 명령을 차단하고 복귀 절차를 시작한다.|
|04|[KR 10-2251025 B1](https://patents.google.com/patent/KR102251025B1/ko) (한국로봇융합연구원, 2021)|재난 구조 로봇 팔의 동작 범위 제어|이동 로봇이 원격·복귀 속도 명령을 선택하고 도킹 노드로 제어를 넘긴다(Command Mux).|
|05|[KR 10-2358427 B1](https://patents.google.com/patent/KR102358427B1/ko) (정도·삼성물산, 2022)|화재 감지와 소화 로봇|단절·가스 신호의 우선순위를 정했다. 가스 기준에 도달하면 정지 뒤 역추적한다. 실물 센서는 미검증이다.|
|06|[KR 10-2095630 B1](https://patents.google.com/patent/KR102095630B1/ko) (정용진, 2020·[영문 공보](https://patents.google.com/patent/KR102095630B1/en))|재난구호용 안내 로봇|음성 활동 검출(VAD)과 Whisper로 구조 요청을 인식하고 호스트에서 경보를 보낸다.|
|08|[KR 10-2013-0045291 A](https://patents.google.com/patent/KR20130045291A/ko) (엔티리서치·김경환·엔티메디, 2013)|자율주행 이동로봇의 주행 제어|가스는 제어기의 복귀 조건이다. 초기 기획의 음성 감지 대기는 현행 상태 전환에 없다. 공보 색인의 `Ceased`(기존 표의 소멸)는 법적 재검토를 거치지 않았다.|
|09|[KR 10-1116033 B1](https://patents.google.com/patent/KR101116033B1/ko) (국방과학연구소, 2012)|GPS 수신 위성 수와 위치·방향 정보를 이용한 자율 복귀|실내에서 바퀴 자세 추정과 2D LiDAR SVD ICP를 결합한다. 조건을 통과한 보정에 상보필터 가중치 $`\alpha = 0.40`$를 쓴다.|
|10|[US 8,122,982 B2](https://patents.google.com/patent/US8122982B2/en) (iRobot, 2012)|두 차량을 연결하는 이동 로봇 시스템과 명세서의 역추적(Retrotraverse) 언급|한 대가 탐사 후 새로 생긴 낙석에 대응하도록 로컬 격자 `A*`와 RL 명령을 혼합한다.|
|11|[KR 10-2242653 B1](https://patents.google.com/patent/KR102242653B1/ko) (KAIST, 2021)|지상 로봇의 움직임을 고려한 레이저 스캐너 정합|2D SVD ICP를 경유지와 출발점에서 사용한다. 과거 자료의 Pi 3.5 ms 이내 수렴은 해당 시간열을 확인하지 못했다.|
|12|[US 10,304,237 B2](https://patents.google.com/patent/US10304237B2/en) (Euratom, 2019)|이동식 레이저 스캐너로 3D 참조 지도를 구축하고 실시간 위치와 변화를 추정한다.|복귀 중에는 전역 지도가 없어도 저장한 경유지의 2D 스캔을 대조할 수 있다.|
|13|[US 2017/0105592 A1](https://patents.google.com/patent/US20170105592A1/en) (iRobot, 2017)|복수 표지로 도킹 스테이션 자세 추정|단일 ArUco(4×4), `solvePnP`(`ITERATIVE`), 270° 장착 보정, 결합 비례 제어(Coupled P-Control)를 쓴다. ±2 cm는 영상으로 판단한 거리·좌우 오차의 설정값이다.|
|14|[KR 10-2602743 B1](https://patents.google.com/patent/KR102602743B1/ko) (KETI, 2023)|영상을 이용한 전기차 충전단자 도킹|로봇의 표지 탐색에 10초 제한을 둔다. 충전단자의 물리 결합을 확인하는 기능은 없다.|

</details>

### 8.3 참고 문헌

기존 3개 분야의 학술 문헌 **31편**에 각주에서 참조하던 인식 연구 3편을 더했다. 연구에서 어떤 원리를 가져왔고 어떤 조건을 이 프로젝트에서 따로 정했는지는 각주에 적었다. 논문에 사용한 장치·데이터의 성적은 이 로봇의 성적에 포함하지 않는다.

<details>
<summary><strong>참고 문헌 전체 목록 (기존 31편과 인식 연구 3편) 펼쳐보기</strong></summary>

#### 로봇 제어 · 위치 추정 · 경로 계획 · 안전 필터 · 동적 추적

1. Brooks, R. A. (1986), [A robust layered control system for a mobile robot](https://doi.org/10.1109/JRA.1986.1087032), *IEEE Journal on Robotics and Automation*, 2(1), 14-23. — 계층형 제어 구조
2. Borenstein, J., & Feng, L. (1996), [Measurement and correction of systematic odometry errors in mobile robots](https://doi.org/10.1109/70.544770), *IEEE Transactions on Robotics and Automation*, 12(6), 869-881. — 오도메트리 오차
3. Siegwart, R., Nourbakhsh, I. R., & Scaramuzza, D. (2011), [Introduction to Autonomous Mobile Robots](https://mitpress.mit.edu/9780262015356/introduction-to-autonomous-mobile-robots/), (2nd ed.). MIT Press.
4. Arun, K. S., Huang, T. S., & Blostein, S. D. (1987), [Least-squares fitting of two 3-D point sets](https://doi.org/10.1109/TPAMI.1987.4767965), *IEEE Transactions on Pattern Analysis and Machine Intelligence*, 9(5), 698-700. — SVD 강체 정합
5. Besl, P. J., & McKay, N. D. (1992), [A method for registration of 3-D shapes](https://doi.org/10.1109/34.121791), *IEEE Transactions on Pattern Analysis and Machine Intelligence*, 14(2), 239-256. — ICP
6. Lu, F., & Milios, E. (1997), [Robot pose estimation in unknown environments by matching 2D range scans](https://robotics.caltech.edu/wiki/images/2/2b/LuMilios_Scanmatch.pdf), *Journal of Intelligent and Robotic Systems*, 18(3), 249-275. — 2D 스캔 매칭
7. Elfes, A. (1989), [Using occupancy grids for mobile robot perception and navigation](https://doi.org/10.1109/2.30720), *Computer*, 22(6), 46-57. — 점유 격자 (`RollingLocalGrid`)
8. Hart, P. E., Nilsson, N. J., & Raphael, B. (1968), [A formal basis for the heuristic determination of minimum cost paths](https://doi.org/10.1109/TSSC.1968.300136), *IEEE Transactions on Systems Science and Cybernetics*, 4(2), 100-107. — `A*`
9. Coulter, R. C. (1992), [Implementation of the Pure Pursuit path tracking algorithm](https://www.ri.cmu.edu/publications/implementation-of-the-pure-pursuit-path-tracking-algorithm/), (CMU-RI-TR-92-01). Carnegie Mellon University. — Pure Pursuit
10. Macenski, S., Singh, S., Martín, F., & Ginés, J. (2023), [Regulated pure pursuit for robot path tracking](https://doi.org/10.1007/s10514-023-10097-6), *Autonomous Robots*, 47, 685-694. — Regulated Pure Pursuit
11. Thrun, S., et al. (2006), [Stanley: The robot that won the DARPA Grand Challenge](https://doi.org/10.1002/rob.20147), *Journal of Field Robotics*, 23(9), 661-692. — Stanley 조향 (터널 벤치마크 선형 횡오차 헤딩 제어 소각 근사 참고)
12. Ames, A. D., Xu, X., Grizzle, J. W., & Tabuada, P. (2017), [Control Barrier Function Based Quadratic Programs for Safety Critical Systems](https://arxiv.org/abs/1609.06408), *IEEE Transactions on Automatic Control*, 62(8), 3861-3876. — Phase 4의 2-Circle Soft CBF-QP 설계 참고
13. Blom, H. A. P., & Bar-Shalom, Y. (1988), [The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients](https://doi.org/10.1109/9.1299), *IEEE Transactions on Automatic Control*, 33(8), 780-783. — 5 Hz/10 Hz CV+Harmonic IMM 동적 장애물 추적 (Phase 4)
14. Fiorini, P., & Shiller, Z. (1998), [Motion Planning in Dynamic Environments Using Velocity Obstacles](https://doi.org/10.1177/027836499801700706), *The International Journal of Robotics Research*, 17(7), 760-772. — 시공간 교차·축방향 동적 회피 원리 (Phase 4)

#### 강화학습 · 모방학습 · Sim-to-Sim 전이

15. Fujimoto, S., van Hoof, H., & Meger, D. (2018), [Addressing function approximation error in actor-critic methods](https://proceedings.mlr.press/v80/fujimoto18a.html), *Proceedings of ICML*, PMLR 80, 1587-1596. — TD3 (Baseline 국소 회피)
16. Schulman, J., Wolski, F., Dhariwal, P., Radford, A., & Klimov, O. (2017), [Proximal policy optimization algorithms](https://arxiv.org/abs/1707.06347), *arXiv:1707.06347*. — PPO (Phase 2/4 Teacher)
17. Jiang, M., Grefenstette, E., & Rocktäschel, T. (2021), [Prioritized level replay](https://proceedings.mlr.press/v139/jiang21b.html), *Proceedings of ICML*, PMLR 139, 4940-4950. — PLR 커리큘럼
18. Kumar, A., Fu, Z., Pathak, D., & Malik, J. (2021), [RMA: Rapid motor adaptation for legged robots](https://roboticsproceedings.org/rss17/p011.html), *Robotics: Science and Systems (RSS)*. — 시계열 문맥을 해석하는 적응 연구
19. Tobin, J., Fong, R., Ray, A., Schneider, J., Zaremba, W., & Abbeel, P. (2017), [Domain randomization for transferring deep neural networks from simulation to the real world](https://arxiv.org/abs/1703.06907), *IEEE/RSJ IROS*, 23-30. — 도메인 무작위화 (Track B)
20. Ross, S., Gordon, G., & Bagnell, D. (2011), [A reduction of imitation learning and structured prediction to no-regret online learning](https://proceedings.mlr.press/v15/ross11a.html), *Proceedings of AISTATS*, PMLR 15, 627-635. — DAgger
21. Rusu, A. A., et al. (2016), [Policy distillation](https://arxiv.org/abs/1511.06295), *International Conference on Learning Representations (ICLR)*. — Teacher→Student 증류

#### SLAM · 시뮬레이션 · 미들웨어 · 비전 · 음성 · 도킹

22. Hess, W., Kohler, D., Rapp, H., & Andor, D. (2016), [Real-time loop closure in 2D LIDAR SLAM](https://research.google/pubs/real-time-loop-closure-in-2d-lidar-slam/), *IEEE ICRA*, 1271-1278. — Cartographer
23. Macenski, S., & Jambrecic, I. (2021), [SLAM Toolbox: SLAM for the dynamic world](https://joss.theoj.org/papers/10.21105/joss.02783), *Journal of Open Source Software*, 6(61), 2783. — `slam_toolbox` (3D 증거 `/map`)
24. Macenski, S., Foote, T., Gerkey, B., Lalancette, C., & Woodall, W. (2022), [Robot Operating System 2: Design, architecture, and uses in the wild](https://doi.org/10.1126/scirobotics.abm6074), *Science Robotics*, 7(66), eabm6074. — ROS 2
25. Koenig, N., & Howard, A. (2004), [Design and use paradigms for Gazebo, an open-source multi-robot simulator](https://doi.org/10.1109/IROS.2004.1389727), *IEEE/RSJ IROS*, 2149-2154. — Gazebo
26. Redmon, J., Divvala, S., Girshick, R., & Farhadi, A. (2016), [You only look once: Unified, real-time object detection](https://arxiv.org/abs/1506.02640), *IEEE CVPR*, 779-788. — YOLO 계열
27. Radford, A., Kim, J. W., Xu, T., Brockman, G., McLeavey, C., & Sutskever, I. (2023), [Robust speech recognition via large-scale weak supervision](https://proceedings.mlr.press/v202/radford23a.html), *Proceedings of ICML*, PMLR 202, 28492-28518. — Whisper
28. Garrido-Jurado, S., Muñoz-Salinas, R., Madrid-Cuevas, F. J., & Marín-Jiménez, M. J. (2014), [Automatic generation and detection of highly reliable fiducial markers under occlusion](https://doi.org/10.1016/j.patcog.2014.01.005), *Pattern Recognition*, 47(6), 2280-2292. — ArUco
29. Collins, T., & Bartoli, A. (2014), [Infinitesimal plane-based pose estimation](https://doi.org/10.1007/s11263-014-0725-5), *International Journal of Computer Vision*, 109(3), 252-286. — IPPE (`solvePnP`)
30. Zhang, Z. (2000), [A flexible new technique for camera calibration](https://doi.org/10.1109/34.888718), *IEEE Transactions on Pattern Analysis and Machine Intelligence*, 22(11), 1330-1334. — 카메라 캘리브레이션
31. 이은원, & 김진현 (2025), [장애물 정보를 포함한 SLAM 기반 실시간 환경 맵핑 알고리즘의 개발 및 구현][r42], *로봇학회 논문지 (Journal of Korea Robotics Society)*, 20(2), 245-251. — 2D 시맨틱 SLAM 마커 승격·오버레이 (Phase 3 기반)

#### 온보드 YOLO의 데이터·연산 장치·추적에 참고한 연구

32. Xue, F., Chang, Y., Wang, T., Zhou, Y., & Ming, A. (2024), [Indoor Obstacle Discovery on Reflective Ground via Monocular Camera](https://arxiv.org/abs/2401.01445), *arXiv:2401.01445*. — ORG 데이터셋
33. Stopel, M., Smyk, E., & Radtke, K. (2026), [Comparative Performance and Edge Deployment of Quantized YOLO Architectures for Wind Turbine Defect Detection][r53], *Energies*, 19(21), 5292. — Raspberry Pi 4의 정밀도별 추론 비용
34. Abaza, B. F., Staicu, A.-A., & Doicin, C. V. (2026), [Lightweight Semantic-Aware Route Planning on Edge Hardware for Indoor Mobile Robots: Monocular Camera–2D LiDAR Fusion with Penalty-Weighted Nav2 Route Server Replanning][r54], *Sensors*, 26(7), 2232. — NCNN과 반복 관측

</details>

**관련 소프트웨어**

- [Ultralytics YOLO](https://github.com/ultralytics/ultralytics)(YOLO26n) · [faster-whisper](https://github.com/SYSTRAN/faster-whisper)(CTranslate2 INT8) · [ONNX Runtime](https://onnxruntime.ai/) · [PyTorch](https://pytorch.org/) · [NCNN](https://github.com/Tencent/ncnn)
- [OpenCV](https://opencv.org/) · [VirtualGL](https://virtualgl.org/)

---

### 8.4 라이선스

저장소의 [`LICENSE`](LICENSE)는 Apache License 2.0, © 2026 Jongwoo Ro로 표시한다. 연구자의 소속은 Kyungpook National University다. [ROS 패키지][r49]는 `Apache-2.0`으로 선언한다.

> **원문 대조.** 저장소의 라이선스 파일은 [Apache Software Foundation의 2.0 전문](https://www.apache.org/licenses/LICENSE-2.0)과 다르다. 제7·8조의 일부 문구와 제9조가 빠져 있다. 제3자 라이브러리, 학습 가중치와 데이터에는 각 제공처가 정한 조건이 있다. 배포 전에 각각 확인하라.

---

[^brooks1986]: Brooks, R. A. (1986), *A robust layered control system for a mobile robot*, IEEE Journal on Robotics and Automation, 2(1), 14-23.
    포섭 구조(Subsumption)에서는 서로 다른 일을 하는 제어 계층이 함께 동작한다.
    이 프로젝트는 단절 후 필요한 경유지·스캔·속도 제어를 RPi 4에 두도록 설계했다. 원 논문의 계층 중재 방식과 이 프로젝트의 상태 머신을 구분한다.

[^redmon2016]: Redmon, J., Divvala, S., Girshick, R., & Farhadi, A. (2016), *You only look once: Unified, real-time object detection*, IEEE CVPR, 779-788.
    YOLO는 신경망에 이미지를 한 번 통과시켜 물체의 위치와 종류를 함께 구한다.
    Host PC의 `YOLO26n`은 15 FPS를 목표로 처리한다. 현재 코드가 GPU FP16을 명시하지 않으므로 실행 정밀도는 별도 확인이 필요하다. 관제용 사람·가구 등의 탐지와 온보드 `low_obstacle`·`person` 2종 모델은 다르다.

[^radford2023]: Radford, A., Kim, J. W., Xu, T., Brockman, G., McLeavey, C., & Sutskever, I. (2023), *Robust speech recognition via large-scale weak supervision*, Proceedings of ICML, PMLR 202, 28492-28518.
    다국어 음성과 연결된 대규모 텍스트를 활용한 Whisper의 약지도 학습 연구다.
    로봇의 USB 마이크 음성은 Host의 `Faster-Whisper`에서 인식한다. CUDA INT8 초기화 실패 시 CPU를 시도한다. 구조 요청 키워드가 맞으면 `/disaster/audio_alert`를 보낸다. 통신이 끊긴 뒤의 로컬 음성 인식은 구현하지 않았다.

[^hess2016]: Hess, W., Kohler, D., Rapp, H., & Andor, D. (2016), *Real-time loop closure in 2D LIDAR SLAM*, IEEE ICRA, 1271-1278.
    여러 부분 지도와 2D LiDAR 스캔을 비교해 다시 방문한 장소를 알아낸다. 후보 범위를 좁히는 분기한정 탐색(Branch-and-Bound)을 쓴다.
    Cartographer는 Host PC에서 관제와 시맨틱 지도에 쓰는 점유 격자 `/map`을 만드는 경로 중 하나다.

[^macenski2021]: Macenski, S., & Jambrecic, I. (2021), *SLAM Toolbox: SLAM for the dynamic world*, Journal of Open Source Software, 6(61), 2783.
    `slam_toolbox`는 여러 시각의 위치·방향 관계를 조정하고 지도를 파일로 보관할 수 있는 ROS 2용 2D SLAM 도구다.
    3D Gazebo 녹화에서 `/map` 생성과 RViz2 표시에 사용했다. 복귀 플래너의 `RollingLocalGrid`는 별도로 갱신한다.

[^macenski2023]: Macenski, S., Singh, S., Martín, F., & Ginés, J. (2023), *Regulated pure pursuit for robot path tracking*, Autonomous Robots, 47, 685-694.
    곡률과 장애물 근접도에 따라 Pure Pursuit 속도를 조정하는 연구다.
    `BACKTRACKING_HYBRID`에서는 두 YAML의 전방 거리 0.45 m를 적용하면 $`L_d = \mathrm{clip}(d_{\text{target}}, 0.25, 0.45)\,\text{m}`$다. 이만큼 앞을 보고 길이 굽은 정도에 따라 $`v_{\text{reg}}`$를 구한다. TD3 사용 여부와 속도 제한에 따라 실제 명령은 달라진다.

[^arun1987]: Arun, K. S., Huang, T. S., & Blostein, S. D. (1987), *Least-squares fitting of two 3-D point sets*, IEEE Transactions on Pattern Analysis and Machine Intelligence, 9(5), 698-700.
    특이값 분해(SVD)로 두 점군의 회전과 병진을 구한다. 서로 대응하는 점 사이 거리의 제곱합이 가장 작아지도록 맞춘다.
    3차원 연구의 원리를 2차원에 적용했다. 경유지 스캔과 현재 LiDAR 스캔의 정합에서 RPi 4용 코드가 평면 강체 변환 SE(2)를 계산한다.

[^besl1992]: Besl, P. J., & McKay, N. D. (1992), *A method for registration of 3-D shapes*, IEEE Transactions on Pattern Analysis and Machine Intelligence, 14(2), 239-256.
    ICP(Iterative Closest Point)는 가까운 점을 짝지어 위치와 각도를 맞추고 다시 짝짓기를 반복한다. 잘못된 대응도 가능하다.
    두 YAML에서 경유지의 거리 한계는 `45 cm`다. 출발점은 0.80 m까지 넓힌다. `Step A-2`는 관측 품질로 보정 한계를 선택한다.

[^garrido2014]: Garrido-Jurado, S., Muñoz-Salinas, R., Madrid-Cuevas, F. J., & Marín-Jiménez, M. J. (2014), *Automatic generation and detection of highly reliable fiducial markers under occlusion*, Pattern Recognition, 47(6), 2280-2292.
    부분 가림을 고려한 이진 정사각형 기준 표지(ArUco)의 생성·검출 연구다.
    출발점 `0.5 m` 이내에서 인계할 수 있다. `ID 0` 표지에 대한 `±2 cm`는 거리와 좌우 정렬을 판단하는 허용 오차다. 실측한 절대 도킹 정밀도는 미확인이다.

[^collins2014]: Collins, T., & Bartoli, A. (2014), *Infinitesimal plane-based pose estimation*, International Journal of Computer Vision, 109(3), 252-286.
    평평한 표적과 영상에서 보이는 모양의 대응으로 위치 3개와 회전 3개, 곧 6자유도(6-DoF) 자세를 구하는 IPPE 기법이다.
    `aruco_docking.py`는 이 기법(`cv2.SOLVEPNP_IPPE_SQUARE`)을 쓰다가, 정면 표지에서 뒤집힌 자세가 나와 `cv2.SOLVEPNP_ITERATIVE`로 바꿨다(#115).

[^schulman2017]: Schulman, J., Wolski, F., Dhariwal, P., Radford, A., & Klimov, O. (2017), *Proximal policy optimization algorithms*, arXiv:1707.06347.
    PPO는 현재 정책으로 얻은 자료를 쓴다. 한 번의 학습에서 정책을 크게 바꾸는 이득을 제한한다.
    V100 병렬 절차적 환경에서 Phase 2–4 Context-RL 교사(4-Ch CPPO 포함)를 학습할 때 썼다. 학습의 수렴이나 실제 환경의 안전을 보장하지 않는다.

[^ross2011]: Ross, S., Gordon, G., & Bagnell, D. (2011), *A reduction of imitation learning and structured prediction to no-regret online learning*, Proceedings of AISTATS, PMLR 15, 627-635.
    DAgger는 학생이 방문한 상태에서 전문가의 행동을 수집해 학생이 실제로 겪는 상태와 연습한 상태가 달라지는 문제(Covariate Shift)를 줄인다.
    3개 시드의 순환형 교사 출력을 경량 ONNX 학생으로 증류했다. 과거 x86 CPU 평균 0.036–0.124 ms는 여러 세대의 예다. RPi 4의 2.405 ms는 Phase 4 Real 모델 1스레드 결과다.

[^ames2017]: Ames, A. D., Xu, X., Grizzle, J. W., & Tabuada, P. (2017), *Control Barrier Function Based Quadratic Programs for Safety Critical Systems*, IEEE Transactions on Automatic Control.
    CBF-QP는 제어 장벽 함수 조건 $`\dot{h} + \gamma h \ge 0`$을 지키면서 제안 속도를 되도록 적게 바꾼다. 안전한 상태를 계속 유지하려면 모형이 맞고 조건을 지키는 명령이 존재하며 실제로 그 명령을 쓸 수 있어야 한다.
    Phase 4는 차체를 전후 2개 원으로 나타내고 각 제약에 독립적인 완화량을 허용한다. 목표는 10 Hz다. 과거 i9-10900X 주행 집계의 평균은 0.424 ms, 좁은 복도 고정 입력에서 Pi와 i9의 평균은 1.054·0.258 ms였다. Pi 실주행 중 전체 지연은 미측정이다. [하드 제약 연구][r8]는 별도다.

[^blom1988]: Blom, H. A. P., & Bar-Shalom, Y. (1988), *The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients*, IEEE Transactions on Automatic Control.
    IMM은 운동 방식이 바뀔 확률을 두고 각 방식이 얼마나 잘 맞는지와 물체 상태를 함께 갱신한다.
    `LDS-01`의 5 Hz 관측과 10 Hz 예측에 CV+Harmonic 두 모형을 썼다. 4.5 s 뒤의 평균 종점 오차(FDE) 23.7 mm(`crossfire`형)·8.75 cm(`gauntlet`형)는 당시 합성 시험 기록이다. 실주행의 오차 상한은 미확인이다.

[^fiorini1998]: Fiorini, P., & Shiller, Z. (1998), *Motion Planning in Dynamic Environments Using Velocity Obstacles*, The International Journal of Robotics Research.
    속도 장애물(Velocity Obstacle)은 로봇과 다른 물체의 움직임을 비교해 어떤 속도에서 충돌할지 구한다.
    Phase 4에서는 진행 방향, 장애물 주축, 개구부와 트랙 조건 등을 참고해 협소 횡단(`CrossingLaneScheduler`) 또는 광폭 축방향 스윕 비용을 반영하는 `A*`를 적용한다. 원 논문의 속도 공간 전체를 직접 구현한 것은 아니다.

[^lee2025]: 이은원, & 김진현 (2025), *장애물 정보를 포함한 SLAM 기반 실시간 환경 맵핑 알고리즘의 개발 및 구현*, 로봇학회 논문지 (Journal of Korea Robotics Society), 20(2), 245-251.
    카메라와 2D LiDAR를 결합해 물체의 위치를 SLAM 지도에 저장한 연구다.
    원문 식 (3)의 `X·f_y` 표기를 행렬의 세로 성분인 `Y·f_y`로 해석했다. 카메라의 270° 설정(반시계 90° 회전)에 맞춘 역변환, `+0.25 m` 전경 묶음과 통신 단절 대비 로봇 측 캐시를 적용했다.

[^xue2024]: Xue, F., Chang, Y., Wang, T., Zhou, Y., & Ming, A. (2024), *Indoor Obstacle Discovery on Reflective Ground via Monocular Camera*, arXiv:2401.01445. [arXiv](https://arxiv.org/abs/2401.01445)
    반사되는 실내 바닥의 장애물을 단안 카메라로 찾는 연구와 ORG(Obstacle on Reflective Ground) 데이터셋이다.
    온보드 YOLO26n의 저상 장애물(`low_obstacle`) 학습 자료로 ORG의 장애물 마스크를 사각형으로 바꿔 썼다.

[^stopel2026]: Stopel, M., Smyk, E., & Radtke, K. (2026), *Comparative Performance and Edge Deployment of Quantized YOLO Architectures for Wind Turbine Defect Detection*, Energies, 19(21), 5292. [doi:10.3390/en19215292][r53]
    풍력 터빈 결함을 탐지하는 YOLOv8·YOLO11·YOLO26을 Raspberry Pi 4에 올려 정확도·속도·메모리를 비교했다. 해당 조건에서 INT8/FP16 혼합 양자화 모델의 지연은 FP32의 1.5–2.2배였다.
    이 결과를 온보드 NCNN FP32 선택에 참고했다. 이 프로젝트의 학습 모델에서도 그만큼 차이가 나는지는 비교하지 않았다.

[^abaza2026]: Abaza, B. F., Staicu, A.-A., & Doicin, C. V. (2026), *Lightweight Semantic-Aware Route Planning on Edge Hardware for Indoor Mobile Robots: Monocular Camera–2D LiDAR Fusion with Penalty-Weighted Nav2 Route Server Replanning*, Sensors, 26(7), 2232. [doi:10.3390/s26072232][r54] · [GitHub](https://github.com/bogdan-abaza/nav2-semantic-route-server)
    Raspberry Pi 5 CPU의 ROS 2와 YOLO26 NCNN(416 입력)을 결합했다. 최근 5회 위치의 중앙값, 3회 이상 탐지 뒤 지도 반영, 5 s 추적 만료를 참고했다.
    이 프로젝트는 낮은 물체가 LiDAR 평면에 걸리지 않을 수 있어 온보드 거리 추정에 ASF(각도 구간의 LiDAR 융합)를 사용하지 않고 지면에 투영한다. 저장소의 추적기, 제어기 캐시와 [R8의 판정][r7]은 유지 조건이 다르다.

[r1]: #1-시스템-개요-및-phase-4-통합-아키텍처
[r2]: #3-phase-4-통합-실험-결과-및-3d-영상
[r3]: #experiment-harness
[r4]: #stage-candidates
[r5]: #r8-validation
[r6]: #r8-protocol
[r7]: #yolo-audit
[r8]: #robust-cbf
[r9]: #soft-candidate
[r10]: #independent-matlab
[r11]: src/disaster_recovery/disaster_recovery/recovery_controller.py
[r12]: src/disaster_recovery/disaster_recovery/local_grid_planner.py
[r13]: scripts/host/rl_procedural_env.py
[r14]: src/disaster_recovery/config/onboard_yolo_params.yaml
[r15]: src/disaster_recovery/disaster_recovery/cbf_safety_shield.py
[r16]: #phase-comparison
[r17]: #34-시맨틱-10-trial-4-모드-통합-비교-동일-개선-out_wps-하네스
[r18]: benchmark_results/rpi4_onnx_latency_benchmark.json
[r19]: benchmark_results/rpi4_cbf_qp_latency_benchmark.json
[r20]: benchmark_results/host_i9_10900x_cbf_qp_latency_benchmark.json
[r21]: #7-알려진-한계-및-해결-이슈
[r22]: #2-phase-4-핵심-알고리즘-5대-기술-축
[r23]: #gas-circuit
[r24]: docs/TROUBLESHOOTING_REPORT.md
[r25]: src/disaster_recovery/config/recovery_params.yaml
[r26]: src/disaster_recovery/config/recovery_params_real.yaml
[r27]: src/disaster_recovery/launch/robot_onboard_real.launch.py
[r28]: scripts/host/ab_disaster_benchmark.py
[r29]: scripts/host/run_phase4_semantic_benchmark.py
[r30]: src/disaster_recovery/disaster_recovery/aruco_docking.py
[r31]: docs/Phase4_재검증_연구설계_및_구현계획.md
[r32]: scripts/host/train_phase2_v100.py
[r33]: scripts/rpi/bench_cbf_qp_latency.py
[r34]: src/disaster_recovery/test/test_phase4_batch_regression_fixes.py
[r35]: https://rjw136-lab.github.io/disaster_recovery_ws/demos/crossing_lane_simulator.html
[r36]: docs/2026-12-06_온보드_YOLO26n_3단계_노드_설계.md
[r37]: benchmark_results/integrated_15scenarios_comparison.json
[r38]: src/disaster_recovery/worlds/disaster_semantic_rescue_world.world
[r39]: scripts/host/run_phase3_semantic_suite.py
[r40]: #35-phase-4-3d-e2e-시맨틱-증빙-및-3d2d-쇼케이스-gif
[r41]: docs/차세대_고도화_시맨틱_SLAM_및_RL_재학습_계획.md
[r42]: https://jkros.org/_PR/view/?aidx=45107&bidx=4174
[r43]: docs/붕괴건물_15회_자율복귀_벤치마크_분석보고서.md
[r44]: docs/재난환경_자율복귀_알고리즘_원리_해설_및_보고서.md
[r45]: docs/phase2b_comparison_summary.txt
[r46]: scripts/host/auto_disaster_trials.py
[r47]: src/disaster_recovery/disaster_recovery/web_telemetry_node.py
[r48]: src/disaster_recovery/web/phase4_telemetry_hud.html
[r49]: src/disaster_recovery/package.xml
[r50]: src/disaster_recovery/config/imx219_640x480_fullfov.yaml
[r51]: src/disaster_recovery/config/semantic_map_params.yaml
[r52]: docs/PATENT_ANALYSIS_AND_PRIOR_ART.md
[r53]: https://doi.org/10.3390/en19215292
[r54]: https://doi.org/10.3390/s26072232
