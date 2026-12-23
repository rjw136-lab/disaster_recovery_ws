# 7.17 Phase 4와 실내 주행까지의 주요 이슈 35건

[README §7.17](../README.md)의 본문이다. GitHub가 README를 512,000바이트까지만 보여 주므로 여기로 옮겼다.

먼저 9건을 정리했다. 이전 26건은 아래 접힌 표에서 확인할 수 있다. 테스트 수는 변경 당시의 기록이다. [저장소 테스트](../src/disaster_recovery/test/)와 [변경 이력](../CHANGELOG.md)을 대조하되, 보드·로봇에서 해당 문제가 다시 발생하지 않는다는 근거로 사용하지 않는다.

## 데이터 병합과 추적기의 시간·식별자 오류 (`#64`)

GitHub Codex 검토에서 데이터 처리 4건과 추적기 2건을 고쳤다.

- **같은 이름의 다른 파일.** Roboflow `kxook`의 원본 3,306장에서 같은 이름으로 묶은 1,446쌍 중 1,260쌍은 바이트가 달랐다. `build_disaster_416.py`는 이름과 SHA-256이 모두 같은 186쌍만 하나로 합쳤다. 이름이 같고 내용이 다른 파일은 따로 두되 같은 묶음(`groups[base]`)으로 배정한다.
- **회전·주석·분류.** `--tb3`의 270° 회전 누락에 대응해 `--tb3-rotate-deg`와 가로·세로 방향 검사를 추가했다. `pseudo_label_persons.py`는 폴리곤의 모든 꼭짓점을 포함하는 가로·세로 상자를 구한다. `--rf-low-names` 기본값으로 `low_obstacle`을 인식한다.
- **시간과 식별자.** `dynamic_tracker`가 NaN 시각을 받아 한 구간을 두 번 예측했다. `dynamic_tracker.py`에서 위치·속도와 그 오차의 추정치를 유지하고 `age`·`missed_ticks`를 늘린다. 연속 관측 수는 초기화하고 누락 한도를 넘긴 트랙은 지운다. `onboard_yolo_tracker`는 10,000개 뒤에 ID를 재사용했다. `onboard_yolo_tracker.py`에서 `% 10000`을 제거했다.
- **당시 결과.** `test_codex_fixes_64.py`는 `7/7 PASS`, 전체 35개 묶음은 `575/578 passed`였다. `build_v3_dedup_fixed`로 `v3 last.pt`를 다시 평가해 `batch=32`에서 `test AP50-95 0.5443`, `batch=16`에서 `0.5456`을 기록했다. 배정이 바뀐 두 묶음(`val↔test`)을 확인했다. `img#2`는 검증 1장에서 시험 2장으로, `img#5`는 시험 2장에서 검증 1장으로 바뀌었다.

## 격자 경계와 스캔 각도 오류 (`#63`)

- **격자 밖 목표.** 경로를 줄이지 못하는 시간(`_no_shortcut_until`)에 `+3.6 m`·`-3.4 m` 목표가 격자를 벗어났다. `IndexError`가 나거나 음수 번호로 배열 반대쪽을 읽었다. `local_grid_planner.py`의 `_astar_pass_a`에 `in_bounds(margin=2)` 검사를 추가했다. 당시 `world_to_grid` 사용처 17곳을 점검했다.
- **각도 표현 범위.** 360개 광선의 간격이 `1e37`이면 float64 검사에서 통과해도 float32로 계산할 때 `inf/NaN`이 생긴다. `recovery_math.py`의 `scan_angles_finite_f32`를 `dynamic_tracker.py`와 `recovery_controller.py`가 함께 사용한다. `dynamic_tracker`와 `recovery_controller._scan_angles_finite`가 `recovery_math.scan_angles_finite_f32`를 호출한다.
- **한 방향으로 겹친 광선.** `cb_scan`에서 `angle_increment=0`을 `None`으로 바꾸던 처리를 수정했다. 광선이 2개 이상이고 float32 기준 간격이 0이면(`angle_increment=0.0`) `_scan_angles_finite()`가 거부하고 정지 경로로 보낸다. 추적기도 같은 함수를 쓰므로 원격 조종 중에도 이 점들이 들어오지 않는다.
- **당시 결과.** `test_review_fixes_63.py`는 `35/35 PASS`, 전체 34개 묶음은 `568/571 passed`였다. `#63`과 `#64`에서 각각 남은 3건은 QP 시간, 왕복 추적, 잔차 정책 시험이었다.

## 실내 주행의 측면 진동과 코너 정지 (`03bd890`)

- **측면 진동.** 장애물이 옆에 있으면 차체가 제자리에서 진동했다. 모터를 움직이려고 속도를 올린 뒤에는 CBF가 정한 범위를 벗어날 수 있었다. `cbf_safety_shield.py`에서 2-Circle의 횡방향 특이점(`lateral_singularity`)을 완화했다. 거리가 다시 멀어졌을 때 과거 근접값을 바로 지울 조건을 넣었다. `enforce_post_deadzone_safety()`가 보상한 속도를 다시 검사한다.
- **열린 코너.** A\*가 제시간에 경로를 찾지 못했다. `local_grid_planner.py`에서 2D 거리 변환을 가속하고 열린 공간의 `soft_cost=5.0`을 제거했다. `hard_deadline`과 뒤쪽 경유지 탐색의 시간을 분리했다. `ROTATE_ALIGN`의 진입·해제 조건을 분리하고 벽에 붙거나 흔들릴 때 빠져나오도록 했다. `recovery_controller.py`에서 RL과 A\*의 조향 상쇄를 줄였다.
- **시험 기록.** `test_lateral_stall_fixes.py`는 `03bd890` 당시 `6/6`, 후속 기록 `57/57`이다. `test_real_field_fixes.py`는 `9/9 PASS`였다.

## ArUco 도킹 취소와 지연 메시지 (`03bd890`·`5876fda`)

하트비트 복구나 백업 시간 초과 뒤에도 도킹 회전이 남았다. 이미 도킹 상태를 벗어났는데 늦게 도착한 완료 신호를 받아들이기도 했다.

- `recovery_controller.py`에서 `cancel_aruco_docking()`이 `/aruco/dock_trigger=False`를 발행한다. 도킹 중이 아니면 `/aruco/dock_complete`를 무시한다.
- `aruco_docking.py`에서 `False`를 받으면 도킹 중일 때 `Twist(0, 0)`으로 정지를 명령한다. 이후 새 도킹 신호를 받을 수 있다.

## 카메라 시야·대역폭·거리 오차 (`5876fda`·`b74457e`)

IMX219의 640×480 크롭 모드에서 ArUco까지의 3D 거리를 짧게 추정했다. Wi-Fi 대역폭과 교정값이 빠진 `camera_info`를 그대로 쓰는 문제도 확인했다.

- 시뮬레이션과 실차의 마커 한 변을 `10.0 cm`(`0.10 m`)로 통일했다. `camera_ros`에서 전체 시야를 유지하면서 2×2 화소를 묶었다(Full-FOV 비닝). 당시 설정은 `sensor_mode:=1640:1232`, `640×480 @ 15 FPS`, `jpeg_quality:=70`, `camera_info_url -> imx219_640x480_fullfov.yaml`, 공칭 `fx=530.0 px`다. 원격 전송 설정은 별도다.
- `aruco_docking.py`와 `semantic_map_node.py`는 초점거리가 0 이하이거나 NaN·Inf가 있는 `camera_info`를 무시한다. 영상 크기가 달라지면 초점거리와 중심 좌표의 단위도 맞춘다. [당시 보고서][r24]를 참조하라.

## Phase 3의 동적 장애물과 Phase 4 통합

150회 중 `lidar_collision`은 53건이고 `crossfire 0/10`이었다. 앞을 가로지르거나 같은 구간을 오가는 물체를 피하려고 다음 기능을 결합했다.

- 2-Circle Soft CBF-QP(안정화 집계 `0.424 ms`), 5 Hz/10 Hz CV+Harmonic IMM, 통로 모양을 보고 건널 차선과 시점을 고르는 2D 계획기(`CrossingLaneScheduler`)를 썼다. 왕복 구간에는 통과 비용(`w_band=3.8`)을 더했다.
- `Step B-4` 초기 집계 `89/100`은 Gate 1 `30/40`과 Gate 2 `59/60`을 합친 값이다. Gate 2 충돌은 `0/60`이었다. Option 1 안정화 후에는 Gate 2를 재사용해 `90/100`이 됐다.

## 정적 벽체를 동적으로 분류하고 대기를 반복한 문제

- 움직이는 물체가 없는 곳에서 비스듬한 벽의 일부를 움직이는 물체로 보았다(`max_dyn=2`). Option 1에서 `_is_static_wall_fragment`로 점들의 직선 정렬을 검사한다. 회전 속력이 0.45 rad/s를 넘으면 확인에 필요한 순변위를 `>= 0.25 m`로 높인다.
- 반복 대기에 대응해 `CrossingLaneScheduler`의 구역 누적 HOLD 상한을 `14.0 s`, 다시 대기하지 않는 시간을 `4.0 s`로 뒀다. 시맨틱 `phase4_sim 10/10`, `phase4_real 10/10`에서 동시 확정 동적 트랙의 최댓값은 `0`이다. Gate 1은 `31/40`, 충돌은 `8 → 6`이었다.

## 가스 구역 통과와 가까운 물체의 관측 누락

- `mq2_escape`가 가스 구역 바깥 여유 구간에서도 작동했다. 먼저 `GAS_HAZARD`인지 확인하고 실제 구역 안에 있는지 따로 본다. 현재 위치와 경유지 사이에 구역 안으로 더 깊게 들어가는 구간이 있는지 검사한다. §2.2에 나온 대체 목표에는 예외가 있다.
- 뒤쪽 조난자가 `sem_prox`를 포화시키던 문제를 줄이려고 후방 가중치를 낮췄다. `0 < r < 0.120 m`인 광선을 버리지 않도록 하한을 두고 값을 잠시 유지했다. `cb_reset_episode`에서 제어기 내부 상태를 초기화했다. 시맨틱 각 10회에서 저상·벽·가스 위반은 `0/0/0`, `mq2=0`이었다.

## 연기 오염과 ICP 보정 조건

연기 오염 처리에서 시뮬레이터 설정 `smoke_lidar_noise_prob`를 직접 참조했다. `Step A-2`는 센서와 ICP의 `spike_ratio`, `inlier_ratio`, `mean_err`, `num_inliers >= 25`로 `is_start_match`의 보정 한계를 선택한다. `test_stepA2_*`는 해당 함수의 소스 참조와 오염·정상 사례의 보정을 검사한다. 30 cm 드리프트가 있는 정상 사례와 `smoke_lidar_corruption` 주행 20/20회는 서로 다른 검증이다.

## 이전 단계의 26건과 저장소 구성

<details>
<summary><strong>Baseline부터 Phase 3까지의 이전 이슈 26건 펼쳐보기</strong></summary>

각 행의 왼쪽은 문제, 오른쪽은 해결 방법이다.

|이슈|해결 방법|
|:-|:-|
|Option 2에서 실드가 정책 오류를 가리고 `0.88` 혼합이 남았다. 평가 시드 선택과 `has_nearby_sem`의 이산 전환도 점검했다.|PPO 실드 개입 비용과 `hard_sem`을 도입했다. `81f8b4c`에서 `w_blend = (0.88 + 0.12 × hard_sem) × sem_gate`다. 두 게이트가 1에 가까워지면 위험을 피하는 조향을 거의 1의 비중으로 쓴다. 0에 가까워지는 값은 원래 조향의 비중 `1 − w_blend`다. `VAL_SEEDS(10000..10119)`와 `TEST_SEEDS(20000..20119)`를 나누고 `recovery_controller.py`의 `sem_prox ∈ [0, 1]`를 연속으로 바꿨다.|
|초기 Phase 3의 3-Ch 미세조정 `v3`가 비시맨틱 환경에서 기존 엄격 통과 87/150회(58.0%)였다.|**Option 2**는 Phase 2-B 백본을 동결하고 Pre-Tanh Zero-Gated Residual과 후단 25-ray Safety Shield를 썼다. `Ch1=Ch2=0`일 때 비교 입력의 `max_abs_diff = 0.0`이었다. 이후 Clean 150회에서는 `phase2b_strict_clean`과 Option 2가 각각 96/150회(64.0%)였지만 전략별로 단독 통과한 시행이 14회씩 있었다. [§3.1][r16]과 [이력](../README.md#phase-history)을 참조하라.|
|Phase 2 고정 블렌딩(`0.70·RL`)의 `house` 협소 문틀 진동·지체|섹터 여유 거리·협소 패스 여부 기반 **Clearance-Gated Blending** 및 `ESCAPE` 중 시계열 버퍼 유지로 재학습 없이 **`48/50 (96.0%)`**, `house` `8/10 → 9/10`|
|Phase 1 `house` 약 `0.28 m` 틈새 과차단 & Phase 2 RL 수렴 정체·앙상블 상쇄|`_virtual_obstacles` `±0.03 m`/9s 튜닝으로 **5개 환경 `49/50 (98.0%)`** 달성. Phase 2 V100 **`ret_norm=25` + `nav_dist` + 선택적 DAgger 증류**로 `sim`/`real_tb3` ONNX 추출 및 **공식 Gazebo S2S `47/50 (94.0%)`** 기록 (`#30`-`#36`)|
|붕괴 건물 교착 및 다회차 `corr_y` 오프셋 누적|`/recovery/reset_episode`로 제어기 상태 초기화 및 `RollingLocalGrid(0.04m) + 2D A* + 위상 지름길 + ESCAPE` 도입|
|저상 장애물·벽 너머 단축 및 전방 밀착 정지|진입(`NORMAL_TELEOP`) 선행 관측, 실내 벽 너머 단축 차단, 전방 unpin 및 `_virtual_obstacles` 가상 접촉 장벽 추가|
|병렬 벤치마크 포트 충돌 및 `/home/lab` 경로 하드코딩|`--gz-port`/`--ros-domain-id` 워커별 격리 및 7개 파일 동적 경로 탐색 전환|
|복귀로의 신규 낙하 잔해 앞에서 계속 대기했다.|초기 4계층 구성에서 초경량 TD3 연속 제어로 국소 우회(Layer 2)를 시도하고 2D ICP로 슬립에 따른 자세 오차를 보정했다(Layer 3). [터널 시행 이력](../README.md#phase-history)에 실패와 성공을 함께 기록했다.|
|OpenCR 펌웨어 변경과의 충돌 우려|OpenCR 순정 펌웨어를 유지하고 MQ-2를 ADS1115(I2C)를 거쳐 RPi 4에 연결하는 설계로 분리했다. [회로][r23]는 실물 미검증이다.|
|`audio_capture_node` 스텁|`arecord` 기반 48 kHz PCM 스트리밍 및 Host 측 VAD + Whisper 연동 구현|
|바퀴 슬립 누적 오차|2D ICP 스캔 매칭 구현. 이후 초기 추정값 부호 오류와 `/odom` 수신 시 보정값이 덮어써지는 문제를 수정하고 지속형 SE(2) 오프셋 방식으로 변경|
|ArUco 마커가 없을 때 무한 회전|탐색 노드의 10초 타임아웃과 제어기의 12초 백업을 적용했다. 시간 종료도 완료 신호나 상태로 이어진다. 마커 정렬 성공 여부는 따로 기록해야 한다.|
|여러 터미널에서 수동 실행|Host와 Pi에 각각 `start.py`/`stop.py`를 두었다. 실차 시작 설정과 정리 범위는 [§5](../README.md#run-guide)에서 스크립트별로 확인하라.|
|WSL2 Gazebo 렌더링 및 호환성|`sim.py` 기본 모드를 WSLg `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` 로 가속을 요청하고, 드라이버 호환 문제 시 `--software`(`llvmpipe`) 폴백 지원|
|Faster-Whisper CPU 전용 실행 지연|`_preload_nvidia_cuda_libs()`로 pip cuBLAS/cuDNN 프리로드 후 CUDA INT8 GPU 가속 적용 요청(초기화 실패 시 CPU INT8로 재시도)|
|RViz2 터틀봇3 3D 모델 미표시 & YOLO CPU 병목|`disaster_cartographer.rviz`(`RobotModel` + `/robot_description`) 분리 적용 및 `yolo_max_fps=15.0` 추론 상한 도입|
|Gazebo 런치 월드 경로 하드코딩|`disaster_world.launch.py` 신규 제작을 통해 다중 월드 및 초기 위치 인자 동적 바인딩|
|대형 복합 메시 월드에서 로봇 생성 실패|기존 문서가 기록한 19개 메시의 로딩 지연에 대응해 [월드 launch](../src/disaster_recovery/launch/disaster_world.launch.py)에서 `spawn_entity.py -timeout 120.0`을 지정했다.|
|가까운 경유지에서 제자리 회전 발산|아주 가까운 점을 향해 계속 돌지 않도록 방향 `atan2`를 계산하기 전에 도착부터 확인한다. 초기 `d ≤ 0.08 m`에서 다음 점으로 넘어가는 기준은 노드 선언값이다. 현재 Sim은 0.10 m, 실차는 0.12 m다.|
|타임아웃 뒤 제어기 상태가 돌아오지 않았다.|Heartbeat 경과 0.5 s 미만, 가스 위험도 0.40 미만으로 1.2초를 초과하면 `NORMAL_TELEOP`으로 복귀한다. 진행 중인 `GAS_` 복귀는 예외다. 경유지 보존은 완료 여부·위치·설정에 따른다.|
|터널 노면 휠슬립 외부 측정 왜곡|`/recovery/status`에 ICP 보정 좌표계(`POSE:x,y,th`) 실시간 브로드캐스팅 동기화|
|RViz2 SLAM 점유 격자 지도 미동기화 (검은 화면)|Cartographer `occupancy_grid_node`의 `/map` 토픽(`Durability: Volatile`)과 RViz2 설정(`Transient Local`) 간 ROS 2 DDS QoS 충돌을 진단해 `disaster_station.rviz`를 `Volatile`로 동기화|
|터널 +Y 방향 주행에서 횡오차 `e_x`의 부호가 뒤집혀 오른쪽 벽으로 쏠렸다.|헤딩 `π/2`에서 `−X`가 왼쪽이고 `+X`가 오른쪽이다. [당시 터널 시험기][r46]는 `x = -0.75`를 향해 선형 횡오차 헤딩 제어 $`\theta_{\text{target}} = 1.57 + 0.45(x - x_{\text{target}})`$를 사용했다. 기존 설명의 ‘Stanley 소각 근사’는 이 비례식의 해석이며 속도 항을 둔 전체 제어식을 구현하지 않았다.|
|Gazebo에서 시행 중 낙석(Debris) 추가·삭제|[`debris_utils.py`](../scripts/host/debris_utils.py)에서 `gazebo_ros spawn_entity.py`와 `/delete_entity`를 호출하고 ROS 도메인과 로컬 통신 설정을 넘긴다. 월드를 재기동하지 않고 단절 시점에 장애물을 바꿨다.|
|ROS 2 백그라운드 데몬 XML-RPC 소켓 타임아웃(`Errno 110`)|초기 기록에는 데몬 강제 종료와 `--no-daemon`, 직접 rclpy 통신을 시도했다고 적혀 있다. 프로세스 이름으로 일괄 종료하면 다른 작업도 중단될 수 있다. 현재 벤치마크의 노드 통신과 실행별 격리 범위는 [§5](../README.md#run-guide)를 참조하라.|
|국소 회피 제어기(TD3) 시간 예산 뒤 무한 정지|`td3_max_avoid_steps`는 노드 선언 150, 두 YAML 250스텝(10 Hz 기준 25초)이다. 예산을 초과하면 정지와 2D ICP 보정을 시도하고 다음 경유지 처리를 호출한 뒤 회전 상태로 간다.|

</details>

<details>
<summary><strong>필드 테스트 체크리스트와 판정의 한계 펼쳐보기</strong></summary>

[기존 체크리스트](FIELD_TEST_CHECKLIST.md)는 당시 현장 기록이다. 아래 체크 표시는 기존 보고에서 가져왔다. 체크한 항목도 이번 문서 검토에서 다시 주행해 확인한 결과는 아니다. **기존 문서의 라이터 가스 방출 절차는 사용하지 마라.** [분압 회로의 한계][r23]를 먼저 확인하라. 동작 분기와 경보는 구동부를 분리한 모의 입력으로 확인할 항목이다.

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

2026-12-23 `main`의 주요 경로다. 별도 연구 후보와 원시 기록의 위치는 [연구 이력](../README.md#research-record)에 구분했다.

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
│   │   ├── plot_ab_comparison.py        # 5개 환경 맵·KPI·10회 궤적 비교 시각화 생성기
│   │   ├── summarize_all_benchmarks.py  # 15개 시나리오 통합 집계기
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
│   ├── README_7.17_주요_이슈와_저장소_구성.md  # README.md §7.17의 본문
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

[r16]: ../README.md#phase-comparison
[r23]: ../README.md#gas-circuit
[r24]: TROUBLESHOOTING_REPORT.md
[r46]: ../scripts/host/auto_disaster_trials.py
