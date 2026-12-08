# 🚨 Disaster Recovery TurtleBot3 Burger

> 📄 상세판: [`README_DETAILED.md`](README_DETAILED.md)

<p align="center">
  <strong>통신이 끊겨도 스스로 돌아오는 실내 재난 탐사 로봇 시스템</strong><br>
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

> 이 TurtleBot3 Burger 시스템은 다음 두 경우에 외부 관제 없이 베이스캠프(출발 기지)로 스스로 돌아온다.
> - 통신이 끊긴 경우: 관제 PC의 연결 신호(Heartbeat)가 3.0 s 동안 오지 않을 때
> - 유해 가스가 감지된 경우: 가스 센서(MQ-2) 값이 임계치를 넘을 때
>
> 복귀에 필요한 계산은 모두 로봇에 탑재한 Raspberry Pi 4에서 한다. 사용한 기술은 다음과 같다.
> - **LIFO 역추적:** 지나온 경유지를 마지막 것부터 되짚어 간다.
> - **RollingLocalGrid 2D A\*:** 로봇을 따라 움직이는 작은 격자 지도에서 A\* 알고리즘으로 경로를 찾는다.
> - **4채널 Context-RL ONNX:** 주변 상황을 4개 채널로 입력받는 강화학습 정책이다(ONNX 형식 모델).
> - **2-Circle Soft CBF-QP:** 차체를 원 2개로 감싸 계산하고, 속도 명령이 안전 조건을 어기면 최소한으로 고치는 안전 필터다.
> - **5 Hz 스캔 + 10 Hz 비파괴 외삽 CV+Harmonic IMM:** 움직이는 장애물을 등속(CV)·왕복(Harmonic) 두 운동 모델로 추적한다. 새 스캔은 5 Hz로 들어오고, 그 사이에는 내부 상태를 바꾸지 않고(비파괴) 예측만 10 Hz로 연장(외삽)한다.
> - **정적 벽체 조각 공선성 필터:** 일직선으로 늘어선 벽 조각을 움직이는 물체로 오인하지 않도록 거른다.
> - **2D 시공간 측면 레인 스케줄러:** 경로가 움직이는 장애물의 왕복 구간을 가로지를 때, 좌우 후보 차선 하나와 출발 시각을 골라 정렬·대기한 뒤 한 번에 통과한다.
> - **순수 관측 2분기 2D LiDAR ICP:** 레이저 스캔 정합으로 위치 오차를 보정한다. 출발점에서는 센서·ICP 지표만으로 스캔 오염 여부를 판단해 두 경우로 나눠 처리한다.
> - **Semantic A\*:** 지도에 기록한 위험물(조난자·저상 장애물·가스 구역)을 경로 비용에 반영한 A\* 경로 탐색이다.
> - **ArUco 도킹:** 기지의 표지를 카메라로 보고 정밀하게 정지한다.

### 핵심 성과 요약 (Gazebo 11 · ROS 2 Humble 실측)

| 검증 항목 | 핵심 결과 | 비교 기준 및 실시간 지표 |
| :--- | :---: | :--- |
| **Phase 4 (Sim) 150-Trial 전수 벤치마크**<br>(15대 시나리오 × 10회) | **`126/150` (`84.0%`)** 성공<br>도착 `133/150` (`88.7%`)<br>충돌 **`12건`** (`debris=1`, `lidar=11`) | • Phase 3 (Option 2) `96/150` (`64.0%`, 충돌 `54건`)보다 **`+20.0%p`** 높다. Baseline은 `3/150` (`2.0%`)이다.<br>• Phase 4는 비교군과 시드·잔해 배치가 맞지 않는(비대응) 클린 배치다: `same_seed=10/150`, `same_debris=0/150`.<br>• 통계 검정: 양측 Fisher `p = 1.18×10⁻⁴`, 15층 CMH `p = 4.11×10⁻⁵`, 충돌 `-77.8%` `p = 4.07×10⁻⁹`<br>• `same_debris=150/150`과 무결성 감사 `AUD-01`-`AUD-05` 이상 `0건`은 비교군 3자(Baseline·Phase 2-B·Phase 3) 사이에서 성립한다. |
| **Phase 4 100-Trial 동적·강건성 성적** | **`90/100` (`90.0%`)** 성공 · 도착 `93/100` (`93.0%`)<br>(최종 안정화 기준. 이 100회 중 강건성 60회는 초기 통합 결과를 그대로 썼다. 초기 통합은 `89/100` · 도착 `94/100`)<br>동적 2대 맵 (40회): **`31/40` (`77.5%`)**, 충돌 `6/40` (최종 안정화. 초기 `30/40`)<br>강건성 3대 맵 (60회): **`59/60` (`98.3%`)** · 충돌 **`0/60`** | • **기능 제거 실험(Ablation):** 시공간 회피 기능을 끈 상태(Harmonic IMM 적합·레인 스케줄러·A\* 동적/축방향 스윕 비용·정면 접근 판정을 모두 끄고 CBF·`Ch3`는 켬)에서 동적 2대 맵 `7/40` (`17.5%`). 초기 `30/40`과의 차이는 양측 Fisher `p = 3.93×10⁻⁷`, 최종 `31/40`과의 차이는 `p = 1.11×10⁻⁷`이다(최종에는 벽체 필터·HOLD 상한 변경도 포함).<br>• **Phase 3 Option 2, 동적 2대 맵, Sim 단독:** `4/20` (`20.0%`). 같은 Sim 트랙끼리 비교하면 최종 `15/20` `p = 1.23×10⁻³`, 초기 `14/20` `p = 3.64×10⁻³`. Sim+Real-ONNX를 합친 탐색적 비교는 최종 `31/40` `p = 5.23×10⁻⁵`, 초기 `30/40` `p = 7.53×10⁻⁵`.<br>• **강건성 3대 맵, Sim 단독:** `22/30` (`73.3%`). 같은 Sim 트랙 `29/30` `p = 2.57×10⁻²`, Sim+Real-ONNX 합산 `59/60` `p = 5.17×10⁻⁴`.<br>• **제어 주기:** 제어 타이머는 `10 Hz`다. 기록된 `ctrl_hz`는 4배 가속 시뮬레이션에서 `/status` 메시지를 받은 실제 시간(wall-clock) 간격이며, 실제 제어 주기가 아니다. 최종 안정화 100회에서 최소 `11.419 Hz`·CBF 최대 `17.8 ms`, 클린 150회에서 최소 `3.233 Hz`이고 `27/150`회가 `< 10 Hz`였다. |
| **Phase 4 시맨틱 10-Trial 최종 성적**<br>(`enable_semantic_astar_cost:=true`는 Phase 4 두 모드에만 적용했다. Phase 2-B·Phase 3 비교 실행은 기본값 `false`) | **Phase 4 (Sim) `10/10` (`100.0%`)**<br>**Phase 4 (Real-ONNX, Sim 속도 프로파일) `10/10` (`100.0%`)**<br>`low/wall/gas = 0/0/0` · `mq2 = 0` · `max_dyn = 0` | • 같은 개선 하네스(`out_wps`) 기준 Phase 2-B (시맨틱 미인식)는 `2/10` (`20.0%`)이다. 개별 비교 양측 Fisher `p = 7.14×10⁻⁴`. Sim+Real `20/20`을 합친 탐색적 비교는 `p = 7.69×10⁻⁶`이다(같은 시드 공유).<br>• Phase 3 (시맨틱 인식)는 `10/10` (`100.0%`)이다.<br>• 평균 종말오차(기지 도착 위치 오차): **`3.50-3.54 cm`**<br>• 정적 월드에서 동적 장애물 오탐: **`0건`** |
| **Phase 4 4-Ch ONNX 경량성 · CBF-QP 지연** | Sim 트랙 `574.2 KB` (x86 `0.091 ms`)<br>Real TB3 트랙 `403.8 KB` (x86 `0.062 ms` / **RPi 4 `2.405 ms`**)<br>CBF-QP **`0.424 ms`** (max `17.8 ms`. i9-10900X 시뮬레이션 호스트에서 주행 중에 측정)<br>CBF-QP 고정 장면 반복 측정 **RPi 4 `1.054 ms`** (같은 장면 i9 `0.258 ms`) | • `frozen_residual` 구조의 4-Ch 모델(입력 `1120`차원). `Ch1=Ch2=Ch3=0`이면 이전 버전과 출력이 같다(비퇴행, `max_abs_diff = 0.0`).<br>• **RPi 4 실기 실측** ([`rpi4_onnx_latency_benchmark.json`](benchmark_results/rpi4_onnx_latency_benchmark.json), `onnxruntime 1.19.2`): `threads=1` mean `2.405 ms` / p95 `5.258 ms` / max `29.487 ms` (`10 Hz` 제어 예산의 `2.41%`), `threads=4` mean `2.691 ms` / p95 `5.979 ms`<br>• **CBF-QP 고정 장면 반복 측정** ([`rpi4_cbf_qp_latency_benchmark.json`](benchmark_results/rpi4_cbf_qp_latency_benchmark.json), [`host_i9_10900x_cbf_qp_latency_benchmark.json`](benchmark_results/host_i9_10900x_cbf_qp_latency_benchmark.json)): 기존 지연 테스트(`test_qp_latency_under_025ms`)의 좁은 복도 장면을 1,000회 반복했다. RPi 4 mean `1.054 ms` / p95 `1.117 ms` / max `1.383 ms` (`10 Hz` 제어 예산의 `1.05%`), i9 mean `0.258 ms`. 빈 공간 장면은 RPi 4 `0.119 ms` / i9 `0.026 ms`. 주행 중 평균(`0.424 ms`)과는 다른 측정이다. |
| **단위 테스트 (핵심 런타임·안전·회귀 20스위트)** | **`394/395 passed`**<br>(전체 35스위트 `575/578 passed`) | • 스위트별 통과 수: ADS1115 `8` · CBF `107/108` · DynamicTracker `17` · DynamicTrackerCh3Cache `1` · Hybrid `13` · **LateralStall `57`** · LidarDespike `1` · LocalGrid `40` · **Nonfinite58 `32`** · Phase4회귀 `17` · PolicyInputs `12` · **RealField `9`** · RcAPI `1` · RecoveryMath `1` · **ReviewFixes63 `35`** · S2API `3` · S3API `8` · **ScanRange `10`** · SemCtrl `4` · SemMapper `18` = `394/395`<br>• CBF의 실패 1건(`test_qp_latency_under_025ms`)은 중앙값 `0.253-0.267 ms`가 예산 `0.25 ms` 경계에 걸려 실행마다 통과·실패가 갈린다.<br>• 전체 `575/578`에는 구버전 학습/환경 테스트 실패 2건, 온보드 YOLO 9스위트 `130/130` [데이터셋 `25` · 도구 `23` · 3단계 노드 `82`], 증빙 재작도 2스위트 `6/6`, Wi-Fi 스트림 게이트 1스위트 `15/15`, Codex 리뷰 회귀 1스위트 `7/7`이 포함된다. |
| *(보조)* **Phase 3 150-Trial 비퇴행 벤치마크**<br>(15대 시나리오 × 10회) | **`96/150` (`64.0%`)** · 도착 `141/150` (`94.0%`) | • 비교: `phase2b_strict_clean` 엄격 `96/150` (`64.0%`) · 도착 `140/150` (`93.3%`), Baseline `3/150` (`2.0%`)<br>• 무결성 감사 `AUD-01`-`AUD-05` 이상 `0건`<br>• Option 2 ONNX `415.0 KB` (`0.121-0.124 ms`, `max_abs_diff = 0.0`) |

> [!NOTE]
> **명칭 안내**<br>
> (1) **Phase 4**는 하나의 최종 통합 시스템이다. 로봇의 물리 파라미터에 맞춰 두 가지 모델로 배포한다: **Sim 트랙**(`sim_policy_student_phase4.onnx`)과 **Real TB3 트랙**(`real_tb3_policy_student_phase4.onnx`).<br>
> (2) 벤치마크는 세 가지다: **15대 시나리오 전수 평가(150회, Sim)**, **동적 2대 맵(40회) + 강건성 3대 맵(60회) = 100회(Sim·Real-ONNX [Sim 속도 프로파일])**, **시맨틱 10회(Sim·Real-ONNX [Sim 속도 프로파일])**. `Real-ONNX`는 실물 로봇용 모델(Real TB3 트랙)을 시뮬레이션에서 시뮬 속도 설정으로 돌린 것이다.<br>
> (3) 위 벤치마크 수치는 모두 Gazebo 11 · ROS 2 Humble 시뮬레이션에서 잰 결과다. 실물 TurtleBot3 Burger (RPi 4)에서는 ONNX 추론 시간 실측과 1차 실내 주행 디버깅·패치를 마쳤다. 여러 번 반복하는 정량 실차 벤치마크는 앞으로 진행한다([§7 알려진 한계](#7-알려진-한계-및-해결-이슈) 참조).

### 목차

| 핵심 아키텍처 · Phase 4 연구 성과 | 진화 검증 · 실행 · 하드웨어 · 참고 |
| :--- | :--- |
| 1. [시스템 개요 및 Phase 4 통합 아키텍처](#1-시스템-개요-및-phase-4-통합-아키텍처)<br>2. [Phase 4 핵심 알고리즘 (5대 기술 축)](#2-phase-4-핵심-알고리즘-5대-기술-축)<br>3. [Phase 4 통합 실험 결과 및 3D 영상](#3-phase-4-통합-실험-결과-및-3d-영상)<br>4. [알고리즘 진화(Baseline → Phase 4) 및 Phase 3 비퇴행 검증](#4-알고리즘-진화baseline--phase-4-및-phase-3-비퇴행-검증) | 5. [빠른 시작 (설치 · 시뮬레이션 · Phase 4 벤치마크 재현 · 테스트)](#5-빠른-시작-설치--시뮬레이션--phase-4-벤치마크-재현--테스트)<br>6. [하드웨어 구성 및 ROS 2 인터페이스](#6-하드웨어-구성-및-ros-2-인터페이스)<br>7. [알려진 한계 및 해결 이슈](#7-알려진-한계-및-해결-이슈)<br>8. [관련 문서 · 선행 특허 · 참고 문헌 · 라이선스](#8-관련-문서--선행-특허--참고-문헌--라이선스) |

---

## 1. 시스템 개요 및 Phase 4 통합 아키텍처

### 1.1 개발 목적 및 현황

이 프로젝트의 대상 환경은 지진, 건물 붕괴, 연기, 유해가스 누출, 움직이며 경로를 가로지르는 장애물(동적 교차 장애물) 때문에 통신 인프라가 끊긴 실내 재난 현장이다. 이 환경에서 다음 5가지 목표를 달성하는 것이 목적이다.

| # | 목표 | 핵심 구현 및 검증 수준 | 상태 |
| :-: | :--- | :--- | :-: |
| 1 | **Phase 4 실시간 안전 차폐 · 시공간 동적 회피 · 4-Ch Context-RL** | **구현:**<br>• `4-Ch Context-RL`: 상황 정보를 4개 채널로 받는 강화학습 정책. `Ch3`는 움직이는 장애물의 예측 위치를 입력으로 투영한다.<br>• **2-Circle Soft CBF-QP**: 충돌을 막는 안전 필터. 계산 시간 `mean 0.424 ms`, `max 17.8 ms` (시뮬레이션 호스트 측정)<br>• **5 Hz/10 Hz CV+Harmonic IMM & 정적 벽체 공선성 필터**: 움직이는 장애물 추적과, 벽 조각을 장애물로 오인하지 않게 하는 필터<br>• **2D 시공간 측면 레인 스케줄러 · 축방향 스윕 A\***: 좁은 통로와 복도에서 통과 시점과 경로를 정하는 계획기<br>**검증:**<br>• Phase 4 최종 안정화 100-Trial **`90/100`** [초기 통합 `89/100`]<br>• 최종 안정화 동적 2대 맵 (40회) **`31/40`**, 강건성 3대 맵 (60회) **`59/60`**<br>• 시맨틱 **Phase 4 (Sim) `10/10` · Phase 4 (Real-ONNX, Sim 속도 프로파일) `10/10`** | ✅ 시뮬 완료 |
| 2 | **2D 시맨틱 SLAM & 비퇴행 Context-RL** | **구현:**<br>• 시맨틱 SLAM(지도를 만들며 그 위에 물체 종류를 표시): 카메라 영상(단안 RGB)에서 YOLO26n이 찾은 물체를 2D LiDAR 거리값에 투영해 합치고, 지도(`/map`)에 영구 마커로 남긴다.<br>• 비퇴행 강화학습: 기존 신경망(백본)을 고정(Frozen)하고 활성화 함수 직전(Pre-Tanh)에 보정값(잔차)만 더한다. Semantic A\*와 함께 쓴다.<br>**검증:**<br>• 새 입력이 0이면 이전 버전과 출력이 같다: `Ch1=Ch2=0` 비퇴행 `max_abs_diff = 0.0`<br>• Clean 150회 `96/150 = 64.0%`<br>• 개선 하네스에서 Phase 3 (시맨틱 인식) `10/10` vs Blind `2/10` | ✅ 시뮬 완료 |
| 3 | **극한 재난 환경 강인성 확보** | **구현:**<br>• LiDAR 이웃 각도 잡음 필터: 연기로 생긴 튀는 측정값을 이웃 각도와 비교해 거른다.<br>• 동적 잔상 빠른 소거: 지나간 장애물의 흔적을 지도에서 빨리 지운다.<br>• 순수 관측 2분기 2D LiDAR SVD ICP: 스캔 정합으로 위치 오차를 보정한다.<br>**검증:** `smoke_lidar_corruption 20/20`, `u_pocket_trap 20/20`, 강건성 3대 맵 (60회) 충돌 `0/60` | ✅ 완료 |
| 4 | **베이스캠프 정밀 도킹** | • ArUco 표지(ID 0)의 크기는 **`0.10 m` / `10.0 cm`로 시뮬·실차 통일**했다.<br>• `solvePnP`로 표지와의 상대 위치를 계산하고, 그 값으로 로봇을 움직인다(비주얼 서보잉).<br>• 카메라는 전체 화각 모드(Full-FOV `1640:1232`, `fx=530.0 px`)로 쓰고, 해상도가 바뀌면 카메라 내부 파라미터(intrinsics)를 비례해 자동으로 맞춘다.<br>• 안전장치: `/aruco/dock_trigger=False`를 받으면 즉시 취소하고, 10초 타임아웃으로 멈춘다(제어기 12초 2차 백업). | ✅ 완료 |
| 5 | **저지연 AI 재난 관제 · 웹 HUD** | • YOLO26n[^redmon2016] 물체 인식: GPU FP16 · 최대 15 FPS · 270° 회전 보정<br>• Faster-Whisper[^radford2023] 음성 인식: CUDA INT8 · GPU를 쓸 수 없으면 CPU로 자동 전환(폴백)<br>• **통합 웹 관제 대시보드** (`web_telemetry_node` · `http://localhost:8080`): 명령 하나로 `host_station`+Cartographer 자동 기동, 누르고 있는 동안만 움직이는 방향 버튼(Hold-to-Move D-Pad), `H` 키 통신단절 토글, 오프라인 데모<br>• 원터치 런처 `start.py` / `stop.py` | ✅ 실차 검증 |

| 구분 | 구성 모듈 및 현황 | 상태 |
| :--- | :--- | :-: |
| **온보드 자율 복귀 (RPi 4)** | • 감시(워치독): Heartbeat(3.0 s)·가스(`/gas/level >= 0.40`)<br>• LIFO 오도메트리 로거: 바퀴 회전으로 추정한 위치(오도메트리)를 0.30 m 이동 또는 25° 회전마다 기록<br>• `RollingLocalGrid(6.0m×6.0m, 0.04m) + 2D A*`: 분리형 거리 변환, 열린 코너 예산 분리, side-pin/oscillation(옆면 끼임·좌우 진동) 탈출<br>• 4-Ch CPPO ONNX 정책(RPi 4 `2.405 ms`)<br>• 2-Circle Soft CBF-QP: 횡방향 특이점 완화, 모터 데드존 처리 후 재검증<br>• CV+Harmonic IMM, `CrossingLaneScheduler`, 순수 관측 2분기 2D ICP<br>• ArUco 도킹(`10.0 cm`·즉시 취소), `camera_ros` Full-FOV `1640:1232`<br>• MicroSD 블랙박스, AB13X USB 오디오 캡처, `stream_gate_node`(Wi-Fi 송신 게이트, 실차 미검증) | ✅ 시뮬 · 1차 실주행 패치 |
| **관제 · AI · 시뮬 (Host PC)** | • `web_telemetry_node`: `phase4_telemetry_hud.html` 통합 웹 HUD<br>• `host_ai_pipeline`: YOLO26n + Faster-Whisper<br>• `semantic_map_node`: `/semantic_map/markers` · `cached_objects` · intrinsics 스케일링<br>• 지도 작성: Cartographer[^hess2016]/`slam_toolbox`[^macenski2021] + RViz2<br>• 시뮬레이션·벤치마크 스크립트: `sim.py`, `ab_disaster_benchmark.py`, `run_phase4_semantic_benchmark.py`, `record_phase4_semantic_3d.py` | ✅ 구현 · 실차 관제 검증 |
| **하드웨어 가스 센서** | MQ-2 → 10k/20k 분압 → ADS1115(I2C `0x48`) 드라이버(`ads1115_mq2.py`, `8/8 PASS`) | ⏳ 결선 예정 |

> **설계 원칙:** 생존과 복귀에 필요한 제어 루프는 모두 로봇 내부(RPi 4)에서 완결된다. Host PC(관제 PC)는 관제, AI, Heartbeat만 담당한다. 따라서 Host PC 연결이 끊겨도 로봇의 복귀 제어에는 영향이 없다[^brooks1986].

**최근 핵심 마일스톤 (Phase 4 · 실주행 · 웹 HUD)** (전체 누적 패치노트: [`CHANGELOG.md`](CHANGELOG.md))

표의 `#44` 같은 번호는 트러블슈팅 총정리 문서의 항목 번호다.

| 일자 | 마일스톤 요약 |
| :--- | :--- |
| **2026-12-02 - 2026-12-08 (`최신`)** | **감사 정합화 · 제어기 회귀/안전 보강 · 온보드 YOLO26n NCNN · Wi-Fi 스트림 게이트 (`#44`-`#60`, `#62`-`#65`)**<br>• `#44`: 감사 결과 정정, 논문과 수치 맞추기<br>• `#45`-`#54`, `#57`-`#58`: 실차 횡방향·코너·ArUco·CBF 보강, 비유한값(NaN·Inf)·스캔 범위 가드, 모듈 분할<br>• `#55`-`#56`, `#59`, PR #6: 온보드 YOLO26n NCNN 0-3단계, 카메라 롤 포함 4-DOF 보정, v3 학습 레시피<br>• `#60`: `README.md` 정밀 감사 수정, 학습 곡선 이력 재작성 CLI·클린 3단계 아틀라스 구축<br>• `#62`: `stream_gate_node` Wi-Fi 영상·음성 송신 차단 구현(로봇 내부 토픽 분리·raw bytes 중계, 실차 미검증)<br>• `#63`: 외부 검토 수정(`_astar_pass_a` 격자 경계 검사, `scan_angles_finite_f32` 공용화·`1e37` 차단, `angle_increment=0` 다광선 안전 정지)<br>• `#64`: GitHub Codex 리뷰 6건 수정(Roboflow SHA-256 병합·TB3 회전·폴리곤 변환·`low_obstacle` 기본 인식·NaN 스탬프 이중 예측 제거·`marker_id` 단조 증가) 및 `v3` 클린 재평가<br>• `#65`: RPi 4 CBF-QP 고정 장면 지연 실측(좁은 복도 `1.054 ms` / 같은 장면 i9 `0.258 ms`) |
| **2026-12-01 - 2026-12-02** | **RPi 4 실기 ONNX 지연 실측 · 통합 웹 관제 대시보드 (`f24de6f`)**<br>• Raspberry Pi 4 Model B Rev 1.4 (`onnxruntime 1.19.2`)에서 `real_tb3_policy_student_phase4.onnx`의 추론 시간을 실측했다: `threads=1` mean **`2.405 ms`** / p95 `5.258 ms` / max `29.487 ms`, `threads=4` mean **`2.691 ms`** / p95 `5.979 ms` ([`rpi4_onnx_latency_benchmark.json`](benchmark_results/rpi4_onnx_latency_benchmark.json))<br>• 통합 웹 관제 대시보드(`web_telemetry_node` + `phase4_telemetry_hud.html`)를 구축했다: 단일 명령 자동 기동, `/map` SLAM 지도, TB3 URDF 모델, YOLO MJPEG 영상, D-Pad, `H` 키 토글, 오프라인 데모 |
| **2026-12-01** | **1차 실내 실주행 네비게이션·안전 패치 (`03bd890`)**<br>• 경로 계획: 2D 분리형 거리 변환 가속, 열린 공간 `soft_cost=5.0` 제거, `hard_deadline`·trailing breadcrumb(뒤따르는 경유지) 예산 분리<br>• 주행: `ROTATE_ALIGN` 히스테리시스, side-pin/oscillation 탈출<br>• 안전 필터: 2-Circle `lateral_singularity` 완화, 회복 광선 과클램프 제거, `enforce_post_deadzone_safety`<br>• 도킹·조향: `cancel_aruco_docking()`, 지연된 `/aruco/dock_complete` 무시, 열린 코너에서 RL과 A\* 조향이 서로 상쇄되는 것을 막는 가드 |
| **2026-12-01 - 2026-12-02** | **카메라 Full-FOV 대역폭 최적화 및 ArUco `10.0 cm` 통일 (`5876fda`, `b74457e`)**<br>• 카메라 설정: `camera_ros` `640×480 @ 15 FPS` · `sensor_mode:=1640:1232` · `jpeg_quality:=70` · `camera_info_url -> imx219_640x480_fullfov.yaml` [`fx=530.0 px`]<br>• 해상도 비례 intrinsics 자동 스케일링<br>• 실차 트러블슈팅 보고서 정리([`docs/TROUBLESHOOTING_REPORT.md`](docs/TROUBLESHOOTING_REPORT.md)) |
| **2026-11-26 - 2026-11-27** | **Phase 4 완결 (순수 관측 2분기 2D ICP · 동적 회피 통합 · 시맨틱 안정화 · 최종 안정화)**<br>① 순수 관측 2분기 `is_start_match` ICP 가드. 시뮬레이터의 잡음 설정값(`smoke_lidar_noise_prob`)을 참조하던 코드를 AST 검사로 제거했다.<br>② 2-Circle Soft CBF-QP(`0.424 ms`) · 5 Hz/10 Hz CV+Harmonic IMM · `CrossingLaneScheduler` · 축방향 스윕 연성 비용맵을 결합했다. 결과: 초기 통합 100-Trial **`89/100`**, 강건성 3대 맵 (60회) 충돌 `0/60`<br>③ 가스 탈출 동작(`mq2_escape`)의 적용 조건을 위험물 종류(클래스)와 가스 구역 내부 깊이로 분리했다(조건은 §2.2). 가스 구역을 가로지르는 경로(현 관통)를 금지했다. 후방 `sem_prox` 감쇠, 초근접 광선 클램프, `cb_reset_episode` 원자적 초기화도 넣었다.<br>④ Phase 4 (최종 안정화): 정적 벽체 조각 공선성 필터(`_is_static_wall_fragment`), 회전 순변위 게이트, 구역 HOLD 상한(`14.0 s`)을 도입했다. 결과: 시맨틱 **Phase 4 (Sim) `10/10` · Phase 4 (Real-ONNX, Sim 속도 프로파일) `10/10` (`mq2=0`, 동적 오탐 `2 → 0`)**, 동적 2대 맵 (40회) **`31/40` (충돌 `8 → 6`)**, 최종 안정화 100-Trial **`90/100`** |

<details>
<summary><strong>이전 개발 마일스톤 펼쳐보기 (Baseline - Phase 3 Option 2 이력)</strong></summary>

| 일자 | 마일스톤 요약 |
| :--- | :--- |
| 2026-11-21 | **Phase 3 Option 2 4대 구조 개선**<br>• PPO 쉴드 개입 페널티: 안전 필터가 개입하면 학습 보상을 깎는다.<br>• `hard_sem` 하드 배리어: 정면의 위험물 비용이 크면 안전 쉴드가 더 강하게 개입한다.<br>• `VAL_SEEDS`/`TEST_SEEDS` 독립 분리: 검증용과 시험용 무작위 시드를 겹치지 않게 나눈다.<br>• 연속 `sem_prox` 램프: 위험물 근접도를 계단이 아닌 연속값으로 준다.<br>**150-Trial 무결성 감사:** `AUD-01`-`AUD-05` 이상 `0건`, 엄격 무충돌 `96/150 = 64.0%`로 비퇴행을 입증했다.<br>**Phase 4 연구설계 문서화** |
| 2026-11-20 | • Phase 3 **Option 2 (`frozen_residual`)** 채택 (`Ch1=Ch2=0` `max_abs_diff = 0.0`)<br>• 2D LiDAR-단안 RGB 시맨틱 SLAM 전 구간(E2E) 통합<br>• 엄격 무충돌(`collision_free`) 판정 도입 |

- Baseline부터 Phase 2-B까지의 초기 개발 이력 전문은 위의 `CHANGELOG.md` 링크에서 볼 수 있다.

</details>

---

### 1.2 Phase 4 최종 제어 파이프라인 및 시스템 아키텍처

#### Phase 4 온보드 제어 파이프라인

아래 그림은 로봇 안에서 센서 입력이 속도 명령이 되기까지 거치는 계층을 보여 준다. 순서는 잡음 제거 → 움직이는 장애물 예측 → 경로 계획 → 강화학습 정책 → 안전 필터 → 위치 오차 보정이며, 기지 근처에서는 도킹 계층으로 넘어간다.

<p align="center">
  <img src="docs/images/evidence_phase4/phase4_hero_pipeline.png" alt="Phase 4 Onboard Autonomous Recovery Pipeline" width="100%">
</p>

<details>
<summary><strong>텍스트 파이프라인 다이어그램 (Mermaid 백업) 펼쳐보기</strong></summary>

```mermaid
flowchart LR
    S["전처리 계층 (Layer-0)<br/>LiDAR 각도 잡음 필터 + 잔상 소거"] --> T["동적 인지·예측 계층 (IMM)<br/>CV+Harmonic IMM (5Hz 스캔/10Hz 외삽)<br/>+ Option 1 정적 벽체 조각 공선성 필터"]
    T --> P["전역·시공간 계획 계층 (Planner)<br/>LIFO 지름길 · CrossingLaneScheduler (우선)<br/>축방향 스윕 & 시맨틱 A*"]
    P --> R["4-Ch Context-RL 계층 (Policy)<br/>Frozen 백본 + 4-Ch 잔차 (Ch0-Ch3)<br/>Sim v4.4 / Real TB3 v3 ONNX"]
    R --> C["실시간 안전 차폐 계층 (Shield)<br/>2-Circle Soft CBF-QP (mean 0.424 ms)<br/>초근접 클램프 · Ch2 mq2_escape 분리"]
    C --> D["오차 보정 계층 (Drift Reset)<br/>순수 관측 2분기 2D LiDAR SVD ICP"]
    D --> P
    P -->|"기지 0.5m 진입"| A["종말 도킹 계층 (Terminal)<br/>ArUco 2cm 도킹 (+10s 가드)"]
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
        YOLO["onboard_yolo_ncnn_node<br/>NCNN FP32 · 2.5 Hz (단절 중)"]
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
    AI -- "/detection/image (MJPEG)" --> HUD
    SLAM -- "/map" --> HUD
    RC -- "/recovery/status" --> HUD
    HB -- "/heartbeat" --> RC
    HB -- "/heartbeat" --> SG
    HB -- "/heartbeat" --> YOLO
    TELEOP -- "/cmd_vel_remote" --> RC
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
    CAM --> AD
    CAM --> BB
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

---

### 1.3 상태 머신 (`recovery_controller`) 및 핵심 제어 법칙

제어기(`recovery_controller`)는 정해진 상태 중 하나에 있으며, 조건을 만족하면 다음 상태로 넘어간다(상태 머신). 아래 그림의 화살표 글자가 전환 조건이다.

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> NORMAL_TELEOP: odom 수신 + 첫 heartbeat
    NORMAL_TELEOP --> EMERGENCY_STOP: heartbeat > 3.0s 또는 gas >= 0.40
    EMERGENCY_STOP --> BACKTRACKING_ROTATE: 스택 pop
    BACKTRACKING_ROTATE --> BACKTRACKING_HYBRID: 헤딩 정렬 (enable_hybrid_tracking=true)
    BACKTRACKING_ROTATE --> BACKTRACKING_TRANSLATE: 헤딩 정렬 (enable_hybrid_tracking=false)
    BACKTRACKING_HYBRID --> BACKTRACKING_ROTATE: 큰 헤딩 발산 (|alpha| > 1.65 rad)
    BACKTRACKING_ROTATE --> LOCAL_TD3_AVOIDANCE: 전방 잔해 감지 (<=0.42m)
    BACKTRACKING_TRANSLATE --> LOCAL_TD3_AVOIDANCE: 전방 잔해 감지 (<=0.42m)
    BACKTRACKING_ROTATE --> OBSTACLE_HOLD: TD3 비활성화 + 전방 위험 감지
    BACKTRACKING_TRANSLATE --> OBSTACLE_HOLD: TD3 비활성화 + 전방 위험 감지
    LOCAL_TD3_AVOIDANCE --> BACKTRACKING_ROTATE: 우회 완료 또는 250스텝(25s) 만료 + 2D ICP
    OBSTACLE_HOLD --> BACKTRACKING_ROTATE: 장애물 제거
    BACKTRACKING_HYBRID --> HANDOVER_TO_ARUCO: 원점 0.50m 이내 (use_aruco_docking=true)
    BACKTRACKING_HYBRID --> MISSION_COMPLETE: 원점 0.10m 이내 (use_aruco_docking=false)
    BACKTRACKING_TRANSLATE --> HANDOVER_TO_ARUCO: 원점 0.50m 이내
    HANDOVER_TO_ARUCO --> ARUCO_DOCKING: use_aruco_docking=true
    HANDOVER_TO_ARUCO --> MISSION_COMPLETE: use_aruco_docking=false
    ARUCO_DOCKING --> MISSION_COMPLETE: 도킹 성공 또는 12초 백업 타임아웃
    MISSION_COMPLETE --> NORMAL_TELEOP: Heartbeat 1.2s 이상 정상 복구
```

**핵심 제어 법칙 요약** (`recovery_params.yaml` 기본값 기준)

아래 식에서 $`v`$는 선속도(m/s), $`\omega`$는 회전 속도(rad/s), $`e_\theta`$는 목표 방향과 현재 방향의 차이(헤딩 오차)다. `clamp`와 `clip`은 값을 정해진 범위 안으로 자르는 함수다.

- **회전 정렬 (`|e_θ| > 0.12 rad`)**: 방향 차이가 크면 제자리에서 돈다.
  - $`v = 0`$, $`\omega = \mathrm{clamp}(1.40 \cdot e_\theta,\; \pm 0.65)`$
- **하이브리드 연속 추종 (`BACKTRACKING_HYBRID`, 기본 활성)**: 경로 추종 알고리즘 Regulated Pure Pursuit[^macenski2023]의 출력과, 로컬 `A*`·Context-RL의 출력을 연속적으로 섞는다(블렌딩).
  - Pure Pursuit 계산값은 다음과 같다. 앞쪽 목표점까지의 거리(Lookahead) $`L_d = \mathrm{clip}(d_{\text{target}}, 0.25, 0.45)\,\text{m}`$, 곡률 $`\kappa = 2\sin\alpha / L_d`$, 곡률이 클수록 줄이는 선속도 $`v_{\text{reg}} = \mathrm{clip}(v_{\max} / (1 + 0.6\lvert\kappa\rvert), 0.14, 0.20)`$.
  - 섞는 비율은 상황에 따라 다르다.
    - 전방 장애물 거리 `d_front <= 0.42 m`이면 TD3 정책 비중을 높인다: `0.85·ω_TD3 + 0.15·ω_PP`
    - 평소에는 `0.55·ω_PP + 0.45·ω_TD3`
    - Phase 4에서는 4-Ch Homotopy-RL과 명목 일관성 가드(RL 명령을 A\* 경로 기준 명령 쪽으로 붙잡아 두는 가드)를 적용한다.
- **레거시 직진 단계 (`BACKTRACKING_TRANSLATE`, `enable_hybrid_tracking=false`)**: 블렌딩 없이 직진한다.
  - $`v = \mathrm{clamp}(0.60 \cdot d,\; 0.03,\; 0.20)`$, $`\omega = \mathrm{clamp}(0.5 \cdot 1.40 \cdot e_\theta,\; \pm 0.65)`$
- **Phase 4 안전 차폐 · 시공간 스케줄링 (`enable_dynamic_tracker:=true`, `enable_cbf_safety_shield:=true`)**: `BACKTRACKING_HYBRID`에서 다음 세 단계를 차례로 거친다.
  1. 동적 예측: `CV+Harmonic IMM`이 5 Hz 스캔에 맞춰 장애물 상태를 갱신하고, 그 사이에는 상태를 바꾸지 않고(비파괴) 10 Hz로 예측만 연장(외삽)한다.
  2. 시공간 회피: 좁은 개구부를 가로지를 때는 `CrossingLaneScheduler`(우선 분기)를, 넓은 복도에서는 복도 축 방향으로 휩쓰는 장애물 영역에 비용을 주는 연성 비용맵(`w_band = 3.8`)을 쓴다. 여기에 4-Ch RL을 더해 목표 속도(명목 속도) $`(v_{\text{ref}}, \omega_{\text{ref}})`$를 만든다.
  3. 안전 투영: 맨 마지막 단계의 **2-Circle Soft CBF-QP**(`10.0 Hz`, `mean 0.424 ms`)가 목표 속도를 안전한 범위로 고친다.
- **2D LiDAR ICP 스캔 매칭**: 경유지에서 `45 cm` (`scan_match_max_dist_m: 0.45`) 이내에 오면, 저장해 둔 스캔과 현재 스캔을 맞춰 누적 위치 오차(드리프트)를 보정한다.
  - 맞추는 계산에는 SVD[^arun1987] 기반 ICP[^besl1992]를 쓴다. 결과는 `/odom` 좌표에서 보정 좌표계로 가는 SE(2) 오프셋(평면 위 이동+회전)에 상보필터($`\alpha = 0.40`$)로 조금씩 반영한다.
  - Phase 4 순수 관측 2분기 2D ICP: 출발점 앵커(`is_start_match`)에서는 센서와 ICP 관측값만 보고 두 경우로 나눈다.
    - 오염 스캔: 허용 폭 `0.12 m / 0.16 m`, 좌우(`corr_y`) 보정 차단
    - 정상 고품질 스캔: 허용 폭 `0.38 m / 0.42 m`, 좌우(`corr_y`) 보정 허용
- **ArUco[^garrido2014] + `solvePnP`[^collins2014] 도킹 수렴 및 세이프티 가드**: `0.10 m` (`10.0 cm`, 시뮬·실차 통일) 표지를 보고 마지막 정밀 정지(종말 도킹)를 하며, 여러 겹의 안전장치를 둔다.
  - 수렴 기준: 아래 세 조건을 10프레임 연속 만족하면 완료한다. 표지와의 거리 $`\lvert Z - 0.20\rvert \le 0.02\,\text{m}`$, 좌우 오차 $`\lvert X\rvert \le 0.02\,\text{m}`$, 각도 오차 $`\lvert\text{yaw}\rvert \le 0.05\,\text{rad}`$. (`use_aruco_docking` 기본값: 시뮬 YAML은 `false`, `sim.py --yolo`와 실차 프로파일은 `true`)
  - 타임아웃 백업: 표지가 보이지 않으면 10.0 s 뒤 정지하고 `MISSION_COMPLETE`로 넘어간다(제어기 12.0 s 2차 백업).
  - 즉시 취소·지연 방어: 하트비트 복구, 백업 타임아웃, 에피소드 리셋 때 `cancel_aruco_docking()`(`/aruco/dock_trigger=False`)을 보내 `aruco_docking.py`를 즉시 멈춘다. 도킹 중이 아닐 때 늦게 도착한 `/aruco/dock_complete`는 무시한다.
  - 카메라 내부 파라미터 방어: 잘못된 `/camera/camera_info`(초점거리가 0 이하이거나 NaN·Inf가 있는 K 행렬)는 무시한다. 해상도가 다르면 intrinsics를 비례해 자동으로 맞춘다(`_get_effective_intrinsics`).

---

## 2. Phase 4 핵심 알고리즘 (5대 기술 축)

> 📄 **설계 · 검증 근거**:
> - 설계 문서: [`docs/Phase4_재검증_연구설계_및_구현계획.md`](docs/Phase4_재검증_연구설계_및_구현계획.md)
> - 벤치마크 디렉터리: [`benchmark_results/stepB4_gate1_sim/`](benchmark_results/stepB4_gate1_sim/) · [`benchmark_results/stepB4_gate2_sim/`](benchmark_results/stepB4_gate2_sim/) · [`benchmark_results/phase4_semantic/`](benchmark_results/phase4_semantic/)

Phase 4는 마지막 개발 단계다. Phase 3의 150회 시험을 감사한 결과 두 가지 핵심 병목이 드러났다.
1. 장애물에 아주 가까운 구간에서 LiDAR 기준 충돌(`lidar_collision`)이 53건 있었다.
2. 경로를 가로지르거나 왕복하는 장애물을 시간까지 고려해 피하는 기능(시공간 회피)이 없었다. 그 결과 `dynamic_crossfire_alley 0/10`이었다.

Phase 4는 이 두 병목을 해소했다. 동시에 위험물 회피(시맨틱 회피), 연기로 오염된 LiDAR 값, U자 함정 탈출까지 하나의 제어 파이프라인으로 통합했다.

<p align="center">
  <img src="docs/images/evidence_phase4/phase4_control_architecture.png" alt="Phase 4 4-Tier Detailed Onboard Control Architecture" width="100%">
</p>

### 2.1 4-Ch Context-RL (`1120`차원) 및 V100 Dual-Track 학습

- **4채널 관측 공간 및 비퇴행 구조** ([`rl_context_policy.py`](src/disaster_recovery/disaster_recovery/rl_context_policy.py)):
  - 정책이 받는 입력은 모두 **`1120`차원**이다.
    - 로봇 중심의 작은 비용 지도(Ego 코스트맵): `12×12×4 = 576`셀
    - 최근 16스텝의 수치 기록(시계열 스칼라): `544`차원
  - 코스트맵의 4개 채널은 다음과 같다: `Ch0` 2D LiDAR, `Ch1` 저상 장애물(LiDAR 높이보다 낮은 장애물), `Ch2` 가스/조난자, **`Ch3` 동적 장애물 미래 예측 투영**.
  - `frozen_residual` 구조를 쓴다. 위험물과 동적 장애물이 없을 때(`Ch1=Ch2=Ch3=0`) 출력이 이전 버전과 똑같다(비퇴행, `non_regression_max_abs_diff = 0.0`).
- **트랙별 `cbf_v_min` 정합**: 학습 환경의 후진 속도 하한을 실제로 쓰는 CBF-QP 안전 필터의 값과 같게 맞췄다.
  - **Sim 트랙 (`cbf_v_min = -0.06 m/s`)**
  - **Real TB3 트랙 (`cbf_v_min = -0.08 m/s`)**
- **후방 생존자 `sem_prox` 방향 감쇠** ([`recovery_controller.py`](src/disaster_recovery/disaster_recovery/recovery_controller.py) `_compute_semantic_proximity`):
  - 대상: 복귀를 시작할 때 이미 로봇 뒤쪽에 있는 조난자(`cos <= -0.35`)
  - 처리: 이 조난자의 방향 가중치 `dir_w`를 `0`까지 선형으로 줄인다.
  - 이유: 뒤에 있는 조난자 때문에 위험물 근접도(`sem_prox`)가 불필요하게 최댓값에 붙고, 그 결과 명목 명령 일관성 가드가 풀리는 것을 막는다.

**V100 Dual-Track 4-Ch CPPO[^schulman2017] 학습 및 배포 ONNX 요약**
- Tesla V100 32GB GPU에서 트랙마다 3시드 × `22.12M` = **`66.36M` steps**를 학습했다. 그 뒤 DAgger[^ross2011] 증류로 작은 배포용 모델(Student)을 뽑았다.
- 학습 요약 JSON: [`phase4_cppo_v4_4_full_training_summary.json`](benchmark_results/phase4_cppo_v4_4_full_training_summary.json) · [`phase4_cppo_v3_training_summary.json`](benchmark_results/phase4_cppo_v3_training_summary.json)

표의 용어: SR은 성공률, CF는 무충돌률, Unseen은 학습에 쓰지 않은 시험 환경(시드), Low-Obs는 저상 장애물 시나리오다.

| 트랙 (배포 ONNX 모델) | 버전 / `cbf_v_min`<br>크기 / 구조 (`dim`) | 비퇴행<br>`max_abs_diff` | TEST Unseen SR<br>(CBF OFF / ON) | TEST Safe SR<br>(CBF OFF / ON) | Low-Obs CF<br>(CBF ON) | x86 CPU 지연<br>(mean / p95) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`Sim`** ([`sim_policy_student_phase4.onnx`](src/disaster_recovery/config/sim_policy_student_phase4.onnx)) | v4.4 / `-0.06 m/s`<br>`574.2 KB` / `frozen_residual` (`1120`) | **`0.0`** | `91.5%` / `87.3%` | `86.0%` / `86.8%` | **`98.0%`** | `0.091 ms`<br>`0.102 ms` |
| **`Real TB3`** ([`real_tb3_policy_student_phase4.onnx`](src/disaster_recovery/config/real_tb3_policy_student_phase4.onnx)) | v3 / `-0.08 m/s`<br>`403.8 KB` / `frozen_residual` (`1120`) | **`0.0`** | `80.5%` / `74.5%` | `73.0%` / `71.8%` | `80.0%` | `0.062 ms`<br>`0.069 ms` |

- **Raspberry Pi 4 실기 온보드 ONNX 지연 실측** ([`benchmark_results/rpi4_onnx_latency_benchmark.json`](benchmark_results/rpi4_onnx_latency_benchmark.json)):
  - 측정 환경: Raspberry Pi 4 Model B Rev 1.4 (`aarch64`), Python 3.10.12, `onnxruntime 1.19.2`, `real_tb3_policy_student_phase4.onnx`를 1,000회 실행했다.
  - `threads=1`: **mean `2.405 ms` · p50 `1.794 ms` · p95 `5.258 ms` · p99 `13.440 ms` · max `29.487 ms`**. 평균은 10 Hz 제어 주기 예산(100 ms)의 **`2.41%`**다.
  - `threads=4`: **mean `2.691 ms` · p95 `5.979 ms` · max `52.906 ms`**.
- **Raspberry Pi 4 실기 CBF-QP 고정 장면 반복 측정 (2026-12-08)** ([`rpi4_cbf_qp_latency_benchmark.json`](benchmark_results/rpi4_cbf_qp_latency_benchmark.json), [`host_i9_10900x_cbf_qp_latency_benchmark.json`](benchmark_results/host_i9_10900x_cbf_qp_latency_benchmark.json), 스크립트 [`bench_cbf_qp_latency.py`](scripts/rpi/bench_cbf_qp_latency.py)):
  - 측정 대상: `DiscreteSoftCBFShield.filter()`의 `solve_time_ms`다. 입력 검사, 스캔에서 제약 만들기, PDAS 풀이까지 포함하며, 제어기의 `cbf_mean`/`cbf_max`와 같은 구간이다.
  - 조건: `main` `e396edd` 셰이드 코드, Python 3.10.12, numpy `1.26.4`. 장면마다 1,000회(예열 50회) 반복했다. 같은 스크립트와 입력을 i9-10900X(컨테이너, `taskset -c 10-15`)에서도 돌렸다.
  - 좁은 복도 장면(`test_qp_latency_under_025ms` 입력: `0.22 m` 벽, 동적 2·Ch1 1·Ch2 1): **RPi 4 mean `1.054 ms` · p50 `1.044 ms` · p95 `1.117 ms` · p99 `1.160 ms` · max `1.383 ms`**. 평균은 10 Hz 제어 예산의 **`1.05%`**다. 같은 장면 i9는 mean `0.258 ms` · p95 `0.281 ms` · max `0.325 ms`로, RPi 4가 약 `4.1배` 느리다.
  - 빈 공간 장면(360광선 `3.5 m`, 장애물 없음): RPi 4 mean `0.119 ms` · max `0.226 ms`, i9 mean `0.026 ms`.
  - 3회 반복한 RPi 4 복도 평균은 `1.034-1.054 ms`였다. 측정 전후 CPU는 `1.8 GHz`였다. `throttled=0x50000`은 과거 저전압·스로틀 기록이며, 측정 전후 현재 상태 비트는 0이었다. 두 기기의 출력 `(v, w)`는 비트 단위로 같았다.
  - 정해 둔 입력을 반복한 측정이라, 주행 중 평균(`0.424 ms`, i9 시뮬레이션 호스트)과 같은 종류의 값이 아니다. LiDAR 수신부터 모터 지령까지의 종단 간 지연과 실주행 중 분포는 아직 재지 않았다.

<details>
<summary><strong>[PNG] · [GIF] Phase 4 V100 Dual-Track 4-Ch CPPO 학습 곡선 및 단계별 롤아웃 진화 (10종) 펼쳐보기</strong></summary>

**(1) V100 학습 곡선**

| `[PNG]` Sim 트랙 학습 곡선 (v4.4, 배포) | `[PNG]` Real TB3 트랙 학습 곡선 (v3, 배포) |
| :---: | :---: |
| <img src="docs/images/evidence_phase4_v4_4_full/phase4_cppo_learning_curves_sim.png" width="100%" alt="[PNG] Phase 4 CPPO Learning Curves Sim"> | <img src="docs/images/evidence/phase4_cppo_learning_curves_real_tb3.png" width="100%" alt="[PNG] Phase 4 CPPO Learning Curves Real TB3 (v3)"> |

**(2) Sim 트랙 단계별 롤아웃 진화**

upd는 학습 갱신 횟수다. 롤아웃은 그 시점의 정책으로 한 번 주행한 기록이다.

| `[GIF]` Early (upd 25) | `[GIF]` Mid (upd 150) | `[GIF]` CBF ON (upd 207) | `[GIF]` Final Student |
| :---: | :---: | :---: | :---: |
| <img src="docs/images/evidence_phase4_v4_4_full/phase4_sim_early_upd25.gif" width="100%" alt="[GIF] Phase 4 Sim Early upd 25"> | <img src="docs/images/evidence_phase4_v4_4_full/phase4_sim_mid_upd150.gif" width="100%" alt="[GIF] Phase 4 Sim Mid upd 150"> | <img src="docs/images/evidence_phase4_v4_4_full/phase4_sim_cbf_on_upd207.gif" width="100%" alt="[GIF] Phase 4 Sim CBF ON upd 207"> | <img src="docs/images/evidence_phase4_v4_4_full/phase4_sim_final_student.gif" width="100%" alt="[GIF] Phase 4 Sim Final Student"> |

**(3) Real TB3 트랙 단계별 롤아웃 진화**

| `[GIF]` Early (upd 25) | `[GIF]` Mid (upd 150) | `[GIF]` CBF ON (upd 207) | `[GIF]` Final Student |
| :---: | :---: | :---: | :---: |
| <img src="docs/images/evidence_phase4_v4_4_full/phase4_real_tb3_early_upd25.gif" width="100%" alt="[GIF] Phase 4 Real TB3 Early upd 25"> | <img src="docs/images/evidence_phase4_v4_4_full/phase4_real_tb3_mid_upd150.gif" width="100%" alt="[GIF] Phase 4 Real TB3 Mid upd 150"> | <img src="docs/images/evidence_phase4_v4_4_full/phase4_real_tb3_cbf_on_upd207.gif" width="100%" alt="[GIF] Phase 4 Real TB3 CBF ON upd 207"> | <img src="docs/images/evidence_phase4_v4_4_full/phase4_real_tb3_final_student.gif" width="100%" alt="[GIF] Phase 4 Real TB3 Final Student"> |

</details>

---

### 2.2 2-Circle Soft CBF-QP 실시간 안전 필터 ([`cbf_safety_shield.py`](src/disaster_recovery/disaster_recovery/cbf_safety_shield.py))

**개요.** 제어 장벽 함수(CBF)는 "장애물까지의 거리 여유"를 나타내는 함수 $`h`$를 정의하고, 이 값이 0 아래로 내려가지 않도록 속도 명령을 고치는 방법이다. 여기서는 연속시간 **Zeroing CBF(ZCBF)**[^ames2017]를 쓴다.
- 차체 모양: TurtleBot3 Burger 차체를 앞·뒤 두 개의 원으로 덮어(2-원 커버링) 계산한다.
- 실행 주기: **10 Hz 제어 주기**($`\Delta t = 0.1\,\text{s}`$, $`\gamma_j \Delta t \in \{0.3, 0.6, 0.8\} \lt 1`$)로 매 스텝 적용한다.
- 풀이 방식: 원래 명령과 가장 가까우면서 안전 조건을 만족하는 명령을 2차 계획법(QP)으로 찾는다.

**① 앞·뒤 오프셋 원의 중심과 차동구동 속도** ($`i \in \{f, r\}`$, 반경 $`r_c = 0.098\,\text{m}`$, $`l_f = +0.020\,\text{m}`$, $`l_r = -0.060\,\text{m}`$):

$`p_i`$는 각 원의 중심 위치, $`\dot{p}_i`$는 그 속도다. $`(x_r, y_r, \theta)`$는 로봇의 위치와 방향이다.

$$
p_i(x) = \begin{bmatrix} x_r + l_i \cos\theta \\ y_r + l_i \sin\theta \end{bmatrix}, \qquad \dot{p}_i(x, u) = \begin{bmatrix} v\cos\theta - l_i\omega\sin\theta \\ v\sin\theta + l_i\omega\cos\theta \end{bmatrix}
$$

**② 제어 장벽 함수와, 움직이는 장애물의 속도를 포함한 시간 미분**:

$`h_{ij}`$는 원 $`i`$와 장애물 $`j`$ 사이 거리의 제곱에서 안전 반경의 제곱을 뺀 값이다. 양수면 안전, 음수면 침범이다. $`o_j(t)`$는 장애물 위치다.

$$
h_{ij}(x, t) = \bigl\lVert p_i(x) - o_j(t) \bigr\rVert^2 - r_{\text{safe},j}^2, \qquad \dot{h}_{ij}(x, u, t) = 2\bigl(p_i(x) - o_j(t)\bigr)^\top\bigl(\dot{p}_i(x, u) - \dot{o}_j(t)\bigr)
$$

**③ 쌍마다 독립 완화 변수를 쓰는 2-Circle Soft CBF-QP**:
- 완화 변수 $`\delta_{ij} \ge 0`$은 안전 조건을 조금 어기는 것을 허용하되 벌점을 주는 변수다(Soft 제약). 해가 없는 상황을 막는다.
- 두 원 $`i \in \{f, r\}`$이 완화 변수를 공유하지 않고, 각 $`(i, j)`$ 제약마다 따로 둔다.
- 앞쪽 원이 조향에 미치는 지렛대 효과가 비대칭인 것을 보정하려고 벌점 가중치를 $`p_{\delta,fj} = 2\,p_{\delta,rj}`$로 준다.

아래 식은 "원래 명령 $`(v_{\text{ref}}, \omega_{\text{ref}})`$에서 최소한으로만 바꾸면서, 모든 원·장애물 쌍의 안전 조건과 속도 한계를 지키는 명령"을 찾는다는 뜻이다.

$$
\min_{u = (v, \omega),\; \delta_{ij} \ge 0} \; w_v (v - v_{\text{ref}})^2 + w_\omega (\omega - \omega_{\text{ref}})^2 + \sum_{i \in \{f, r\}} \sum_j p_{\delta,ij}\,\delta_{ij}^2
$$

$$
\text{s.t.} \quad \dot{h}_{ij}(x, u, t) + \gamma_j\,h_{ij}(x, t) \ge -\delta_{ij}, \qquad v \in [v_{\min}, v_{\max}], \qquad \lvert\omega\rvert \le \omega_{\max}
$$

* **계층별 감쇠율 및 실시간 풀이**:

  * 감쇠율 $`\gamma`$는 장애물에 다가갈 수 있는 빠르기를 정한다. 작을수록 더 일찍, 더 보수적으로 감속한다.
    * 값: $`\gamma_{\text{dyn}} = 3.0 \lt \gamma_{\text{static}} = 6.0 \le \gamma_{\text{gas}} = 8.0\,\text{s}^{-1}`$ (10 Hz 실행 시 $`\gamma_j \Delta t \in \{0.3, 0.6, 0.8\} \lt 1`$).
    * 코드에서는 실행 주기가 바뀌어도 같은 효과가 나도록 계수 $`\tilde{\gamma}_j(\Delta t) = (1 - e^{-\gamma_j \Delta t})/\Delta t`$를 쓴다. 또 스텝 사이의 곡률·바퀴 미끄러짐(슬립) 여유항 $`\varepsilon_{\Delta t,\text{slip},ij}`$을 반영한다.

  * 계산을 빠르게 한 방법은 다음과 같다. 그 결과 **Phase 4 100-Trial 실측 `cbf_mean = 0.424 ms` / `cbf_max = 17.8 ms`**를 달성했다.
    * 비대칭 가중치: $`w_v = 1.0`$, $`w_\omega = 0.05`$ (실차 `0.12`)
    * 장애물 점 줄이기: 0.10 m 크기의 격자(복셀)로 묶은 뒤 가장 가까운 16점만 쓴다.
    * 풀이: 완화 변수를 해석적으로 소거해 문제를 $`2\times 2`$로 줄이고, NumPy만으로 PDAS(Semismooth Newton)와 Armijo 선탐색으로 푼다.

* **`prefer_no_reverse` · Ch2 `mq2_escape` 분기 · 초근접 광선 클램프**:

  * `prefer_no_reverse`: 좁은 통로 횡단의 `HOLD`(대기)/`DASH`(돌파) 중, 안전 경계 안($`h \ge 0`$)에서는 불필요한 후진을 막는다. 경계를 침범하면($`h \lt 0`$) 비상 후진은 그대로 허용한다.

  * **`mq2_escape` 예외 분기**: 가스 구역 안에서 빠져나오기 위한 예외 동작이다. 다음 조건을 모두 만족해야 켜진다.
    * 위험물 종류가 `GAS_HAZARD`다(`person`/`AUDIO_DISTRESS`는 제외).
    * 안전 경계 침범($`h_{\min} \lt 0`$)이 발생했다.
    * 아래 두 분기 중 하나를 만족한다.

    기호: $`h_r`$은 가스 구역 반경(기본 `0.55 m`), $`r_c = 0.098\,\text{m}`$는 차체를 덮는 원의 반경, $`m_{\text{sem}} = 0.05\,\text{m}`$는 시맨틱 안전 여유 반경(`semantic_margin`)이다.

    1. **로컬 MQ-2 실측 가스 구역**: 로봇 중심 거리 $`d \lt h_r`$

    2. **캐시된 원격 가스 구역**: 깊은 내부 $`d \lt \mathrm{clip}\bigl(h_r - r_c - m_{\text{sem}},\; 0.50\,h_r,\; 0.75\,h_r\bigr)`$

    * 가스 구역 바깥쪽 여유 구간($`h_r \le d \lt r_{\text{safe}}`$)에서는 일반 Ch2 CBF 반발을 그대로 둔다. 그래서 이 구간에서 탈출 동작이 잘못 켜지는 일이 원천적으로 없다. 또 `_select_safe_lifo_waypoint`는 가스 구역을 가로지르는 현(chord) 경로를 금지한다.

  * **초근접 광선 래치 개선 및 원자적 초기화**: LiDAR(LDS-01)가 아주 가까운 거리를 잘못 읽는 문제, 회복된 측정값을 과하게 잘라내는 문제, 이전 에피소드의 상태가 남는 문제를 없앴다.
    * `_apply_near_ray_latch`: 측정 사각지대의 아주 가까운 양수 값($`0 \lt r \lt 0.120\,\text{m}`$)을 `0/inf/nan` 누락(드롭아웃)과 구분한다. 이런 값은 `0.120 m`로 클램프하고 그 상태를 유지(래치)한다.
    * 측정값이 2-Circle 안전 반경(`r_safe_static + 0.004 m`) 바깥으로 회복되면 래치를 즉시 해제(`TTL=0`)하고 실측 거리(`last_r`)를 쓴다. 이로써 회복된 광선을 `0.12 m`로 과하게 자르던 문제를 없앴다.
    * 에피소드가 바뀔 때 [`recovery_controller.py`](src/disaster_recovery/disaster_recovery/recovery_controller.py)의 `cb_reset_episode`가 트래커·CBF·스케줄러·시맨틱 캐시를 한 번에(원자적으로) 초기화한다.

  * **2-Circle 횡방향 특이점 완화 (`lateral_singularity`) & 데드존 후 재검증 (`enforce_post_deadzone_safety`)** *(커밋 `03bd890`. 모든 벤치마크 이후에 추가한 실차 패치이므로 이 README와 논문의 벤치마크 수치에는 반영되지 않았고, 논문 방법론에서도 제외했다)*: 실차에서 측면 근접 시 생기던 진동과, 데드존 보정 뒤의 경계 침범을 막는다.
    * 문제: 장애물이 차체 바로 옆(`x_b ≈ 0`)에 있으면 앞·뒤 두 원의 Lie 미분 행렬이 특이(`det ≈ 0`)해진다. 그 결과 뒤쪽 원의 지렛대가 과해지고 로봇이 제자리에서 `±ω`로 진동했다.
    * 해결: 제약 행렬 `A`는 그대로 두고, 뒤쪽 원의 완화 가중치(`p_vec[rear]`)를 연속적으로 완화하고 각속도와 그 변화율에 감쇠(댐핑)를 줬다.
    * 데드존 후 재검증: 실차의 정지마찰을 보상하는 `apply_motor_deadzone`이 명령을 키운 직후, `enforce_post_deadzone_safety()`가 최근 CBF 부등식(`A u <= b`)과 동적 속도 경계를 다시 확인한다. 이로써 보정된 명령이 경계를 침범하지 않게 한다.

---

### 2.3 5 Hz 스캔 / 10 Hz 비파괴 외삽 CV+Harmonic IMM & 정적 벽체 조각 공선성 필터 ([`dynamic_tracker.py`](src/disaster_recovery/disaster_recovery/dynamic_tracker.py))

**개요.** 상호작용 다중 모델(IMM)[^blom1988]은 움직이는 물체를 여러 운동 모델로 동시에 추적하고, 어느 모델이 맞는지 확률로 섞는 방법이다. 여기서는 두 모델만 쓰는 가벼운 구조로 만들었다.
- 등속(CV) 모델: 일정한 속도로 직선 이동
- 1D 조화왕복(Harmonic) 모델: 한 축을 따라 왔다 갔다 하는 이동

실제 LiDAR(`LDS-01`)의 스캔 주기(`5 Hz`)와 제어 주기(`10 Hz`)에 맞췄다.

- **5 Hz 스캔 게이팅 & 10 Hz 비파괴 외삽**: 스캔 시각(`scan.header.stamp`)이 앞으로 나아간 경우에만 관측으로 갱신한다(5 Hz). 그 사이의 제어 틱(10 Hz)에서는 내부 공분산과 이력을 바꾸지 않고 예측만 연장한다(비파괴 외삽).
- **정적 벽체 조각 공선성 필터(`_is_static_wall_fragment`) & 회전 순변위 게이트 (Phase 4 최종 안정화)**:
  - 문제: 비스듬한 광선이 격자 지도의 이어진 벽을 깎아 내면(사선 광선 카빙), 벽의 일부가 떨어져 나온 조각처럼 남아 움직이는 물체로 오인될 수 있다.
  - 필터: 조각의 양 끝이 정적 벽에 붙어 있는지, 점들이 얼마나 일직선인지(공분산 평탄도 `spread_ratio < 0.008`), 연장한 길이가 얼마인지로 판단해 기각한다. 계산량은 $`O(1)`$-$`O(k)`$다.
  - 회전 게이트: 로봇이 제자리에서 돌 때는 트랙을 확정하는 데 필요한 순변위를 `max(confirm_min_disp_m, 0.25 m)`로 올린다. 이로써 회전 중 정적 벽·기둥을 움직이는 물체로 잘못 잡는 일을 없앴다(정적 시맨틱 월드 동적 오탐 **`2 → 0건`**).
- **장기 4.5 s 궤적 예측 정밀도**: 5 Hz 잡음 LiDAR 기준으로 $`\tau = 4.5\,\text{s}`$ 앞까지 예측하며, 틱당 계산 시간은 `< 0.50 ms/tick`이다.
  - 4.5 s 뒤 예측 위치 오차(FDE, 결정론적 단위 테스트 실측):
    - `crossfire`형($`A=0.38\,\text{m},\,\omega=0.95\,\text{rad/s}`$): `23.7 mm`, 통과 기준 `< 8 cm`
    - `gauntlet`형($`A=0.93\,\text{m},\,\omega=0.45\,\text{rad/s}`$): `8.75 cm`, 통과 기준 `< 20 cm`
  - 단위 테스트(`test_imm_harmonic_crossfire_and_gauntlet_5hz_prediction`, [`test_dynamic_tracker.py`](src/disaster_recovery/test/test_dynamic_tracker.py))에서 매 틱 `< 0.50 ms`(실측 평균 `0.184-0.287 ms`)를 통과한다.

---

### 2.4 기하 조건부 시공간 회피 분리 (`CrossingLaneScheduler` + 축방향 스윕/시맨틱 A\*)

**개요.** 속도 장애물(velocity obstacle) 기반 시공간 회피 원리[^fiorini1998]를 쓴다. 맵마다 좌표나 시나리오 이름을 코드에 넣지 않고, 아래 세 값만 보고 회피 전략을 자동으로 고른다.
- 움직이는 장애물의 주 이동 방향 단위벡터 $`\hat{u}`$
- 로봇의 진행 방향: 가까운 경로 기준 $`\hat{d}_{\text{path}}`$, 전체 경로 기준 $`\hat{d}_{\text{macro}}`$
- 로컬 점유 격자에서 잰 통로 입구(개구부) 폭

우선순위는 다음과 같다.

1. **1순위 (우선 분기) — 협소 개구부 횡단 (`CrossingLaneScheduler`, [`crossing_lane_scheduler.py`](src/disaster_recovery/disaster_recovery/crossing_lane_scheduler.py))**:
   - **발동 조건** (`dynamic_crossfire_alley`형): 다음을 모두 만족하면 가장 먼저 이 분기를 쓴다.
     - 로컬 격자에서 왼쪽과 오른쪽 벽이 모두 보인다.
     - **개구부 폭이 `< 1.85 m`**다.
     - 장애물이 로봇 경로를 가로지른다: $`\lvert\hat{d}_{\text{path}} \cdot \hat{u}\rvert \le 0.55`$ 및 $`\lvert\hat{d}_{\text{macro}} \cdot \hat{u}\rvert \le 0.60`$. 이때 스케줄러가 명목 속도 $`(v_{\text{ref}}, \omega_{\text{ref}})`$를 직접 만든다.
   - **동작**:
     - 먼저 좌·우 벽에서 $`\ge 0.17\,\text{m}`$ 떨어진 양쪽 측면 차선(레인)을 계산한다. 표준 협곡에서는 $`y = \pm 0.38\,\text{m}`$, 벽과의 거리 $`0.195\,\text{m}`$이다.
     - 그다음 세 단계로 움직인다.
       1. `APPROACH`: 측면 차선에 미리 맞춰 선다(사전 정렬).
       2. `HOLD`: 멈춰서 기다린다. 장애물 왕복의 전 주기 위상을 탐색해 안전하게 출발할 수 있는 시간 창을 계산한다. 개발 당시 수치는 `33.9%` · 최악 대기 `2.19 s`였으나 원시 로그는 남아 있지 않다. 단위 테스트 [`test_phase4_batch_regression_fixes.py`](src/disaster_recovery/test/test_phase4_batch_regression_fixes.py)의 `test_stepB_*`·`test_crossing_scheduler_*`로 검증한다.
       3. `DASH`: 멈추지 않고 이어서 통과한다(연속 돌파).
   - **HOLD 상한 기아 방지 (Phase 4 최종 안정화)**: 반경 `0.85 m` 구역 안에서 누적 대기 시간이 `max_zone_hold_s = 14.0 s`를 넘으면 대기를 끝낸다. 해제 뒤 `zone_cooldown_s = 4.0 s` 동안은 다시 대기하지 않는다. 영원히 기다리는 교착(기아)을 막기 위해서다.

   > [!TIP]
   > **인터랙티브 2D 측면 레인 · IMM 위상 스케줄링 시뮬레이터 (GitHub Pages 라이브 데모)**
   >
   > [![2D 측면 레인 · IMM 위상 스케줄링 인터랙티브 시뮬레이터](docs/images/evidence_phase4/crossing_lane_simulator_preview.png)](https://rjw136-lab.github.io/disaster_recovery_ws/demos/crossing_lane_simulator.html)
   >
   > 🔗 **브라우저에서 직접 실행하기**: [2D 측면 레인 · IMM 위상 스케줄링 인터랙티브 시뮬레이터](https://rjw136-lab.github.io/disaster_recovery_ws/demos/crossing_lane_simulator.html) (위 미리보기 이미지를 클릭해도 이동한다)
   > - 미리보기 PNG는 `A=0.38 m · T=6.63 s` 기준 2D 안전 창 `37.8%`를 보여 준다.
   > - 현재 라이브 HTML의 기본값은 `A=0.45 m · T=7.85 s` [`46.7%`]이다.
   > - 웹 데모 수치는 직선·등속 운동으로 단순화한 계산이므로, IMM 불확실성 반경을 반영한 실제 스케줄러의 수치와 다르다.
   >
   > **3단계 원리 체험 가이드:**
   > 1. **`1D 중앙선 + IMM (기존)`**: 통로 중앙선($`y = 0`$)에서 기다리면 안전 창이 `0%`에 가까워져 영원히 출발하지 못하는(데드락) 현상을 확인한다.
   > 2. **`반응형 + 등속 CV`**: 왕복하는 장애물을 직선 등속으로 잘못 예측해, 통과 도중 충돌하는 현상을 확인한다.
   > 3. **`2D 측면 레인 + IMM (신규)`**: 양쪽 측면 차선($`y = \pm 0.38\,\text{m}`$)에 미리 서고 IMM 위상에 맞춰 출발하면 안전 창이 열려 충돌 없이 통과하는 과정을 확인한다. `v_obs` 슬라이더와 `초기 위상 바꿔 재실행`으로 조건 변화에 대한 민감도도 볼 수 있다.

2. **2순위 — 광폭 회랑 정면 왕복 (축방향 스윕 연성 비용맵, [`local_grid_planner.py`](src/disaster_recovery/disaster_recovery/local_grid_planner.py) `_cm_dynamic_obstacles`)**:
   - **발동 조건** (`dynamic_gauntlet`형): 다음을 모두 만족하면 작동한다.
     - 협소 개구부 스케줄러가 꺼져 있다.
     - 장애물이 로봇 진행 방향과 나란히 왕복한다: $`\lvert\hat{d}_{\text{path}} \cdot \hat{u}\rvert \ge 0.65`$, 진폭 $`\ge 0.06\,\text{m}`$
     - 옆으로 비켜 갈 수 있을 만큼 복도가 넓다.
   - **동작**: 장애물이 복도 축을 따라 휩쓸고 지나가는 띠 영역에 비용을 준다. 그러면 `A*`가 옆쪽 안전 차선으로 경로를 낸다.
     - 띠의 반폭 `band_half_w` = $`r_{\text{track}} + 0.34 \approx 0.52\,\text{m}`$. 여기서 $`r_{\text{track}} = \max(0.10\,\text{m},\, r_{\text{obs}})`$는 IMM이 추정한 장애물의 물리 반경이며, 표준 동적 기둥은 약 `0.18 m`이다.
     - 가중치 `w_band = 3.8 (> max_soft 3.6)`
   - 정면에서 가까워지는 장애물(`d_dyn < 0.85 m`, 접근 속도 `closing > 0.25 m/s`)을 감지하면 선속도 상한을 `0.09 m/s`로 낮춘다.
   - 추가 계산 시간: Phase 4 축방향 비용맵 + IMM + 스케줄러를 더해도 `< 1.0 ms`임을 단위 테스트 [`test_phase4_batch_regression_fixes.py`](src/disaster_recovery/test/test_phase4_batch_regression_fixes.py)로 보증한다.
3. **시맨틱 미션 A\* 비용 연동**: `recovery_params.yaml`과 `recovery_params_real.yaml`의 기본값은 `enable_semantic_astar_cost: false`다. 위험물이 없는 15개 시나리오의 재현성을 지키기 위해서다. 위험물이 있는 시맨틱 미션의 실행(런치)과 벤치마크에서만 명령줄(CLI)로 `true`를 넣는다.
4. **실주행 로컬 플래너 · 조향 안정화 패치 (`03bd890`)**:
   - **`local_grid_planner.py`**: 비용맵 계산을 빠르게 하고, 열린 코너에서 A\*가 경로를 못 찾는 문제와 끼임·진동을 일찍 벗어나게 했다.
     - 2D 분리형 제곱 유클리드 거리 변환으로 비용맵 생성을 빠르게 했다. 열린 공간에 불필요하게 칠해지던 `soft_cost=5.0`을 제거했다.
     - 탐색 1단계(Pass A)를 둘로 나눴다: 제한 시간 안의 지름길 탐색, 그리고 보장된 시간 예산으로 하는 뒤따르는 경유지(trailing breadcrumb) 탐색(`hard_deadline = plan_deadline + fallback_budget_sec`). 이로써 열린 코너에서 A\*가 시간이 모자라 경로를 못 내던 문제(starvation)를 없앴다.
     - `ROTATE_ALIGN` 히스테리시스를 넣고, 측면 끼임(`_side_pin_since`)과 좌우 진동(`stuck_by_oscillation`)을 일찍 벗어나는 로직을 보강했다.
   - **`recovery_controller.py` · `aruco_docking.py`**: 열린 코너에서의 조향 보존과, 도킹 취소·늦은 완료 신호 방어를 추가했다.
     - 위험하지 않은 열린 코너(`front_min >= 0.40 m`, `|w_astar_ref| >= 0.35`)에서 4-Ch RL과 A\*의 조향이 서로 상쇄되지 않도록 조향 보존 가드를 넣었다. 진단용 구조화 로그 `[PLANNER_DIAG]`도 추가했다.
     - 하트비트 복구, 백업 타임아웃, 에피소드 리셋 때 `cancel_aruco_docking()`(`/aruco/dock_trigger=False`)으로 도킹을 즉시 멈춘다. 도킹 중이 아닐 때 늦게 온 `/aruco/dock_complete`는 무시한다.

---

### 2.5 순수 관측 2분기 2D LiDAR SVD ICP ([`recovery_controller.py`](src/disaster_recovery/disaster_recovery/recovery_controller.py) `perform_scan_matching_correction`)

ICP는 두 LiDAR 스캔의 점들을 맞춰 두 시점 사이의 위치 차이를 구하는 방법이다. 이 값으로 누적된 위치 오차를 보정한다.

- 시뮬레이션에서만 있는 파라미터 `smoke_lidar_noise_prob`(연기 잡음 확률)를 코드가 직접 참조하던 부분을 완전히 없앴다. 실차에는 이 값이 없기 때문이다. AST·소스 단위 테스트 `test_phase4_batch_regression_fixes.py`로 검증했다.
- 출발점 앵커(`is_start_match`)에서는 센서와 ICP 관측 지표만으로 스캔이 오염됐는지 판단해 두 경우로 나눈다. 오염 기준은 다음 중 하나다: `spike_ratio >= 0.03`, `icp_inlier_ratio < 0.65`, `icp_mean_err > 0.08 m`.
  - **오염/저품질 스캔**: 보수적 가드(`max_p_jump = 0.12 m`, `drift_cap = 0.16 m`, `corr_y` 차단)를 유지해 연기로 오염된 스캔의 영향을 막는다.
    - 검증: Step A-2 단위 테스트 `test_stepA2_*`, Gazebo `smoke_lidar_corruption` Sim+Real-ONNX `20/20` 무충돌
  - **정상 고품질 스캔(`inliers >= 25`)**: `0.38 m` 거친 단계에서 정밀 단계로 가는(coarse-to-fine) ICP와 완화된 가드(`max_p_jump = 0.38 m`, `drift_cap = 0.42 m`, `corr_y` 허용)를 쓴다. 30 cm급 누적 오차도 흡수한다.
    - 검증: 단위 테스트 `test_stepA2_*`로 오탐이 없음을 확인
  - 두 경우를 나눠서, 오염 스캔 차단과 큰 오차 보정을 함께 달성한다.

### 2.6 통신 단절 뒤 RPi 4 온보드 YOLO26n 저상 장애물·조난자 탐지 ([`onboard_yolo_ncnn_node.py`](src/disaster_recovery/disaster_recovery/onboard_yolo_ncnn_node.py))

> ⚠️ **현재 상태 (2026-12-08): 로봇에서 아직 실제로 돌려 보지 않았다.**
> - 끝난 것: 노드 구현과 단위 테스트, 시험셋 평가, NCNN 변환 일치 확인, TB3로 찍은 사진을 Host PC에서 노드와 같은 단계로 재생한 시험, RPi 4에서 같은 구조의 YOLO26n 속도 측정.
> - 안 한 것: 이 노드를 로봇(RPi 4)에서 켜고 통신을 끊은 뒤, 탐지부터 제어기 회피까지 확인하는 실주행 시험(4단계).
> - 그래서 이 절이 보여 주는 것은 "통신이 끊긴 뒤에도 RPi에서 탐지할 수 있도록 만들고 오프라인으로 확인했다"까지다. 로봇에서 실제로 된다는 것은 4단계에서 확인한다.

> 📄 **설계 · 검증 근거**:
> - 설계 문서: [`docs/2026-12-06_온보드_YOLO26n_3단계_노드_설계.md`](docs/2026-12-06_온보드_YOLO26n_3단계_노드_설계.md)
> - 트러블슈팅 기록: `#55`(데이터·학습 도구), `#56`(노드 설계·구현), `#59`(`v3` 재학습·카메라 보정·실기 사진 재생)
> - 참고 연구: ORG 데이터셋[^xue2024], RPi 4 YOLO 양자화 비교[^stopel2026], 엣지 ROS 2 YOLO26 NCNN 지도화[^abaza2026]
> - 학습 기록: [`benchmark_results/learning_curve_histories/onboard_yolo_v3/results.csv`](benchmark_results/learning_curve_histories/onboard_yolo_v3/results.csv) · 그림 스크립트: [`scripts/yolo/render_onboard_yolo_figures.py`](scripts/yolo/render_onboard_yolo_figures.py)

**왜 필요한가.**
- 통신이 끊기면(Heartbeat가 `3.0 s` 넘게 오지 않으면) Host PC의 YOLO26n과 `semantic_map_node`의 결과가 로봇에 오지 않는다.
- 복귀 제어기는 끊기기 전에 받아 둔 물체만 안다. 끊긴 뒤 새로 나타난 물체는 모른다.
- 저상 장애물은 LiDAR로도 보이지 않는다. LiDAR 스캔 평면은 바닥에서 `0.171 m` 높이에 있어서, 그보다 낮은 물체(예: 약 `0.095 m`)는 스캔에 걸리지 않는다.
- 그래서 YOLO26n을 저상 장애물(`low_obstacle`)과 쓰러진 사람(`person`) 2종으로 다시 학습시켰다. 그리고 통신이 끊긴 동안 로봇의 RPi 4가 혼자 이 모델로 카메라 영상에서 물체를 찾도록 노드를 만들었다. NPU 같은 별도 가속기 없이 RPi 4 CPU만 쓰도록 설계했다.

**작동 원리 (한 주기의 순서)**
1. **켜지는 조건:**
   - 노드는 평소에는 쉬고(`IDLE`), 이미지도 받지 않는다.
   - Heartbeat를 한 번 이상 받은 뒤 `3.0 s` 넘게 끊기면 켜진다(`ACTIVE`). 제어기가 자율 복귀를 시작하는 기준과 같다.
   - Heartbeat가 `2.0 s` 동안 끊김 없이(간격 `0.5 s` 이하) 다시 들어와야 쉰다. 그래서 끊겼다 붙었다 하는 링크에서도 탐지가 꺼지지 않는다.
2. **사진 한 장 꺼내기:**
   - 로봇 내부 카메라 압축 영상(`/robot_local/camera/image_raw/compressed`)에서 가장 최근 한 장만 꺼낸다. `0.5 s`보다 오래된 사진은 건너뛴다. 그래서 `stream_gate_node`가 관제 PC 송신을 막아도 온보드 탐지는 계속 영상을 받는다.
   - 이 순간의 로봇 위치(`odom → base_footprint`)도 함께 고정한다. 추론하는 약 0.3 s 동안 로봇이 움직여도 물체 위치가 어긋나지 않게 하기 위해서다.
3. **세우기와 추론:**
   - 카메라가 옆으로 달려 있어서 사진을 270° 돌려 세운다(`#18`).
   - 416×416 입력에 맞춘 뒤 YOLO26n을 NCNN FP32로 추론한다(CPU 스레드 2개). RPi 4에서는 INT8/FP16 양자화가 FP32보다 오히려 느리다는 연구 결과[^stopel2026]를 따라 FP32를 쓴다.
   - 신뢰도 `0.30` 이상인 상자만 남기고, 같은 종류끼리 겹친 상자를 정리한다(클래스별 NMS).
4. **바닥 좌표로 바꾸기(지면 역투영):**
   - 상자 아래쪽 가장자리의 가운데 점을 물체가 바닥에 닿은 곳으로 본다.
   - 그 픽셀에서 나가는 시선을 카메라 높이와 기울기로 계산하고, 바닥 평면과 만나는 점을 구한다.
   - 카메라 값(2026-12-07 실측): 높이 `0.1109 m`, 아래로 숙인 각 `5.753°`, 좌우 방향 `-0.497°`, 롤 `-1.029°`, 렌즈 위치 `(0.100, -0.0115) m`. 바닥 타일 교점 8개로 맞췄고, 오차는 RMS `1.88 cm`다.
   - 지평선 근처(아래로 향한 각도 `1°` 미만)와 `0.20-3.0 m` 밖의 점은 버린다. 멀수록 1픽셀 오차가 큰 거리 오차가 되기 때문이다. 1픽셀이 바꾸는 거리는 대략 `d²/(h·fy)`라서, 이 카메라(`h = 0.1109 m`, `fy = 530`)에서는 1 m에서 약 1.7 cm, 3 m에서 약 15 cm다.
5. **추적과 발행:**
   - 같은 종류의 물체를 가까운 것끼리 묶어 추적한다(묶는 거리: 저상 장애물 `0.5 m`, 사람 `0.8 m`).
   - 위치는 최근 5개 점의 중앙값을 다시 평활(EMA)해 흔들림을 줄인다.
   - **같은 물체를 3번 본 뒤에야** 발행한다. 한 번 스친 오탐이 지도에 올라가지 않게 하기 위해서다[^abaza2026].
   - `5 s` 동안 다시 보이지 않으면 추적을 지운다.
6. **제어기에 넘기기:**
   - 결과를 Host의 `semantic_map_node`와 같은 형식으로 `/semantic_map/cached_objects`에 보낸다. 제어기는 이 토픽을 원래 구독하므로 제어기 코드를 바꾸지 않았다.
   - 저상 장애물은 `Ch1`(반경 `0.22 m`), 사람은 `Ch2`(반경 `0.55 m`)로 들어간다. 그다음 Phase 4의 4-Ch 정책 입력과 CBF 안전 필터(켜져 있을 때)에 반영되고, 시맨틱 A\* 비용(`enable_semantic_astar_cost`)이 켜져 있으면 경로 비용에도 들어간다.
7. **과열 보호:** SoC가 `76 °C` 이상이면 처리 주기를 `2.5 Hz`에서 `1.5 Hz`로 낮추고, `70 °C` 이하로 내려오면 되돌린다.
8. **안전한 실패:** 모델 폴더, 카메라 보정, ncnn 중 하나라도 없으면 노드는 꺼진 상태(`DISABLED`)로 남고 아무것도 발행하지 않는다. 어떤 경우에도 `/cmd_vel`이나 제어기 파라미터는 건드리지 않는다.
- **RPi 4 시간 예산:** RPi 4에서 로봇의 전체 스택을 함께 돌리며 잰 값으로, 추론과 NMS가 평균 `289.3 ms`(p95 `301.4 ms`)였다. 그래서 처리 주기를 `400 ms`(`2.5 Hz`)로 잡았다.
  - 이 값은 `v3` 학습 전에 같은 구조의 YOLO26n(입력 416, NCNN FP32, 스레드 2개)으로 잰 것이다. 이 노드 전체를 로봇에서 돌린 시간은 4단계에서 잰다.

**학습 (`v3`)**
- 시작점: COCO로 미리 학습된 YOLO26n
- 설정: 입력 416, 100에폭, SGD(`lr0 0.003`, 코사인 감소), 배치 32, Tesla V100. 마지막 15에폭은 여러 사진을 이어 붙이는 증강(모자이크)을 꺼서 상자 위치를 다듬었다(`close_mosaic 15`).
- 데이터(`build_v3_clean`): 학습 `6,431`장, 검증 `1,573`장, 시험 `1,572`장.
  - 저상 장애물: ORG 반사 바닥 데이터셋[^xue2024]의 장애물 마스크를 상자로 바꿔 썼다. Roboflow `ODSR-IHS`의 바닥 장애물 4종도 넣었다. 신발과 양말은 사람의 발과 헷갈려 뺐다.
  - 사람: Roboflow 쓰러진 사람 데이터 2종을 썼다. ORG와 ODSR-IHS 사진 속 사람에는 큰 모델(`yolo26x`)로 만든 의사 라벨을 붙였다.
  - TB3로 찍은 빈 복도 91장을 '물체 없음' 사진으로 학습에 넣었다.
  - 나누는 방법: ORG와 쓰러진 사람 데이터는 장면(촬영 묶음) 단위로 나눠, 같은 장면이 학습과 시험에 함께 들어가지 않게 했다.
  - ODSR-IHS는 사진 한 장 단위로 나눴다. 그래서 비슷한 사진이 학습과 시험에 나뉘어 들어갔을 수 있다.
- 배포 모델 선택:
  - 검증 mAP50-95가 가장 높은 것은 49에폭 모델(`best.pt`)이었다. 그러나 실제 TB3 사진에서 무늬 없는 상자를 놓쳤고(`0/9`), 사람 거리 오차가 `-17.1%`였다.
  - 그래서 모자이크를 끈 뒤 상자 위치를 다듬은 100에폭 모델(`last.pt`)을 골랐다. 시험셋에서도 `last`의 AP50이 `0.801`로 `best`(`0.794`)보다 높았다.

<p align="center">
  <img src="docs/images/evidence_onboard_yolo/onboard_yolo_v3_learning_curves.png" alt="[PNG] Onboard YOLO26n v3 learning curves" width="100%">
</p>

- 위 그림(학습 곡선): 왼쪽부터 손실(학습·검증), 검증 mAP, 검증 정밀도·재현율이다.
  - 회색 구간은 모자이크를 끈 마지막 15에폭, 점선은 `best.pt`(49에폭), 쇄선은 배포한 `last.pt`(100에폭)다.
  - 검증 손실은 초반 뒤 거의 내려가지 않는다. 검증 mAP50-95는 49에폭 `0.492`에서 100에폭 `0.463`으로 조금 내려간다. 위에 적은 대로 배포 모델은 이 값이 아니라 실제 TB3 사진 결과로 골랐다.

<p align="center">
  <img src="docs/images/evidence_onboard_yolo/onboard_yolo_v3_epoch_evolution.gif" alt="[GIF] Onboard YOLO26n v3 detections by epoch on TB3 frames" width="100%">
</p>

- 위 GIF(학습 진행에 따른 탐지 변화): 같은 TB3 사진 3장(무늬 없는 상자 1.21 m, 멀티탭 1.21 m, 빈 복도)에 1·21·41·61·81·100에폭 모델을 차례로 적용했다.
  - 1에폭은 아무것도 잡지 못한다.
  - 21에폭은 상자를 놓치고, 우산꽂이를 사람으로 잘못 잡는다. 41에폭은 상자를 잡지만, 멀티탭 사진에서 우산꽂이를 사람으로 잘못 잡는다. 61에폭은 다시 상자를 놓친다.
  - 81·100에폭은 상자와 멀티탭을 모두 잡고, 빈 복도에서는 아무것도 잡지 않는다.
  - **주의:** 이 사진들은 학습에는 쓰지 않았지만, 배포 모델과 신뢰도 기준(`0.30`)을 고를 때 쓴 사진이다. 그래서 독립 검증이 아니며, 실제 성능보다 좋아 보일 수 있다.
  - 이 그림은 PyTorch 체크포인트를 Ultralytics 기본 추론으로 돌린 것이다. 그래서 RPi 노드(NCNN, 416×416 정사각 입력)가 내는 신뢰도 숫자와 조금 다르다.

**결과**

| 평가 | 결과 |
| :--- | :--- |
| 시험셋 `build_v3_clean test`<br>(`1,572`장, 학습에 쓰지 않음) | • 전체 AP50 `0.801` (AP50-95 `0.533`)<br>• 저상 장애물 `0.795` (`0.555`)<br>• 사람 `0.807` (`0.511`) |
| NCNN 변환 일치<br>(검증 사진 20장) | PyTorch 결과와 비교해 상자 위치 최대 차이 `0.0057 px`, 신뢰도 최대 차이 `1.15e-5`, 상자 `34/34` 일치 |
| TB3 실기 사진 재생 G4<br>(각 9프레임, 줄자로 잰 거리 대비 오차) | • 무늬 없는 상자 `1.214 m`: `5/9` 탐지(`conf 0.332-0.440`), `-6.46%`<br>• 멀티탭 `1.214 m`: `9/9`(`conf 0.693-0.814`), `-4.47%`. 이 세션의 두 번째 프레임에서 거울에 비친 사람을 잡은 원시 탐지 1건(`conf 0.518`)은 상자 아래 끝이 지평선보다 위에 있어 바닥 위치를 구할 수 없으므로(지평선 가드) 버려졌다<br>• 사람 `1.214 m`: `9/9`(`conf 0.675-0.856`), `-8.06%`<br>• 사람 `1.821 m`: `9/9`(`conf 0.893-0.900`), `-0.73%`<br>• 네 경우 모두 물체 1개로 발행 |
| 빈 복도 재생 G5<br>(`83`프레임) | 원시 탐지 2건(`conf 0.381-0.459`), 3회 규칙에 걸러져 발행 `0`건 |

> G4·G5 사진은 배포 모델(`last.pt`)과 신뢰도 기준(`0.30`)을 고를 때 쓴 튜닝 세트다. 또 G5 빈 복도는 학습에 넣은 빈 복도 91장과 같은 주행의 바로 다음 구간이다. 모델 선택에 쓰지 않은 독립 검증은 아직 하지 않은 로봇 실주행 시험(4단계)이다.

<p align="center">
  <img src="docs/images/evidence_onboard_yolo/onboard_yolo_g4_replay.gif" alt="[GIF] Onboard pipeline replay on TB3 G4 frames" width="100%">
</p>

- 위 GIF(온보드 파이프라인 재생): G4의 상자·멀티탭·사람(`1.21 m`, `1.82 m`) 사진을 노드와 같은 단계(270° 회전 → NCNN FP32 추론 → 지면 역투영 → 3회 추적 → 발행)로 재생했다. 네 세션을 10프레임씩 이어 붙였다.
  - 왼쪽은 카메라 사진과 탐지 상자·신뢰도·거리다. 저상 장애물은 주황, 사람은 자홍, 가드에 걸려 버려진 탐지는 회색이다.
  - 오른쪽은 `odom` 좌표(1 m 격자)에서 로봇(파란 삼각형)과 발행된 물체(같은 색의 원, 추적 번호와 탐지 횟수 `h`)다.
  - 각 세션의 첫 프레임에는 로봇 위치(TF)가 아직 없다. 그래서 노드와 똑같이 처리하지 않고 넘겼다(`[tf]` 표시). 멀티탭 첫 프레임에 크게 찍힌 사람에게 상자가 없는 이유다.
  - 멀티탭 세션의 첫 두 프레임에는 지나가는 사람과 거울에 비친 모습이 찍혀 있다. 그래서 얼굴을 부득이하게 모자이크했다. 상자와 거리는 원본 사진으로 재생한 기록을 그대로 그렸으므로, 모자이크는 탐지 결과에 영향을 주지 않는다.
  - Host PC에서 RPi와 같은 NCNN 모델로 재생한 결과이며, RPi 실주행 영상이 아니다. 위 G4 주의 사항이 그대로 적용된다.

**남은 일** ([§7](#7-알려진-한계-및-해결-이슈)과 같은 내용)
- 실차 주행 검증(4단계)을 아직 하지 않았다. 로봇 실행 스크립트(launch)에 넣지 않았고, 모델 파일도 RPi에 배치하지 않았다(`model_dir: ""`이면 노드는 꺼진 상태로 남는다).
- 제어기 캐시에는 온보드 탐지의 만료가 없다. 오탐이 한 번 올라가면 그 시행이 끝날 때까지 장애물로 남는다.
- 무늬 없는 상자의 신뢰도(`0.332-0.440`)는 기준 `0.30`과 차이가 작다. 카메라 내부 파라미터는 공칭값(`fx=fy=530`, 왜곡 0)을 쓴다.

---

## 3. Phase 4 통합 실험 결과 및 3D 영상

예전에는 기지에 도착했는지만 봤다. 지금은 모든 벤치마크를 더 엄격한 **엄격 무충돌 판정(`Strict Pass`)**으로 집계한다. 다음 두 조건을 모두 만족해야 성공이다.
1. **기지 도착 (`arrival_success`)**: 기지까지 남은 거리가 25 cm 이하다. `terminal_error_cm <= 25.0 cm` (`final_dist_to_base_m <= 0.25 m`)
2. **무충돌 (`collision_free`)**: 복귀하는 동안 다음 두 가지가 모두 지켜져야 한다.
   - 떨어진 잔해의 중심까지 거리가 항상 `min_debris_dist_m >= 0.265 m`다 (`not debris_collision`).
   - 360° 유효 LiDAR 값(`0.120 <= r <= 3.5 m`) 중 최솟값이 `scan_all_min <= 0.121 m`인 상태가 누적 4스텝 미만이다 (`not lidar_collision`). 즉 차체가 물체에 닿을 만큼 가까운 상태가 4스텝 이상 쌓이면 충돌로 본다.

### 3.1 Phase 4 Sim 150-Trial 전수 벤치마크 (4자 종합 집계표 · 15대 시나리오별 세부 비교표)

**실험 구성.** 15개 재난 시나리오를 각각 10회(150 Trials) 돌려 4개 버전을 비교했다.
- Baseline · Phase 2-B · Phase 3 (Option 2) 세 버전은 같은 잔해 배치로 시험했다(`same_seed = 150/150`, `same_debris = 150/150`). 이 셋은 일대일 대응 비교가 가능하다.
- Phase 4 (Sim)(`phase4_sim_150_clean`)는 시나리오별로 따로 실행했다. 이때 잔해가 탐사(외향) 때 실제로 지나간 경로를 따라 다시 뽑혔으므로, Phase 3과 비교하면 `same_seed = 10/150`(`collapsed`만 일치), `same_debris = 0/150`이다. 그래서 Phase 4는 **비대응(독립) 표본**으로 다룬다.
- 무결성 감사(`AUD-01`-`AUD-05`) 이상 `0건`은 Baseline · Phase 2-B · Phase 3 (Option 2) 세 버전 비교에서 성립한다. 감사 항목은 리셋 실패, 음수 시간, 25 cm를 넘었는데 성공으로 잡힌 경우, `return_path` 점프, Baseline 일치 여부다.
  - `phase4_sim_150_clean`은 단독 실행이라 `baseline.trials = 0`이므로 AUD-05는 적용하지 않는다. 대신 비대응 검정으로 비교한다.
- 원본 벤치마크 디렉터리: [`phase4_sim_150_clean/`](benchmark_results/phase4_sim_150_clean/) · [`phase3_option2_clean/`](benchmark_results/phase3_option2_clean/) · [`phase2b_strict_clean/`](benchmark_results/phase2b_strict_clean/).

| 전략 (모델) | Strict Pass<br>(엄격 무충돌 복귀) | Arrival<br>(물리 도착 ≤ 25 cm) | 전체 충돌 (`coll`)<br>(`debris` / `lidar`) | Strict Pass 평균 복귀시간<br>(전체 150회 평균) | Strict Pass 종말오차<br>(전체 150회 평균) | Strict Pass 평균 이동경로 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline** (`baseline`) | `3/150` (**`2.0%`**) | `89/150` (`59.3%`) | `136건` (`debris=69`, `lidar=136`) | `104.30 s` (`180.28 s`) | `4.73 cm` (`241.77 cm`) | `15.13 m` |
| **Phase 2-B** (`sim_policy_student.onnx`, 1-Ch) | **`96/150` (`64.0%`)** | `140/150` (`93.3%`) | `54건` (`debris=10`, `lidar=53`) | **`79.72 s`** (`109.00 s`) | `9.05 cm` (`38.85 cm`) | **`12.18 m`** |
| **Phase 3 (Option 2)** (`sim_policy_student_semantic_v3.onnx`, 3-Ch) | **`96/150` (`64.0%`)** | **`141/150` (`94.0%`)** | `54건` (`debris=8`, `lidar=53`) | `81.57 s` (`106.97 s`) | `9.08 cm` (`43.02 cm`) | `12.48 m` |
| **Phase 4 (Sim)** (`sim_policy_student_phase4.onnx`, 4-Ch + CBF-QP + IMM) | **`126/150` (`84.0%`)** | `133/150` (`88.7%`) | **`12건`** (`debris=1`, `lidar=11`) | `92.16 s` (**`103.86 s`**) | `6.92 cm`(n=126; 수치상 최소는 Baseline `4.73 cm`, n=3) (**`37.72 cm`**) | `12.95 m` |

- **Phase 4 개발 동기**: Option 2는 위험물이 없는 환경에서 이전 버전과 성능이 같음(완전 비퇴행)을 입증했다(`96/150 = 64.0%`, `max_abs_diff = 0.0`). 하지만 도착률(`94.0%`)과 엄격 무충돌 성공률 사이에 차이가 남았다.
  - 이 차이의 대부분은 근접 `lidar_collision`(`53건`)과 동적 교차 회피 부재(`dynamic_crossfire_alley 0/10`)에서 나왔다.
  - 이 진단에서 [§2](#2-phase-4-핵심-알고리즘-5대-기술-축)-[§3](#3-phase-4-통합-실험-결과-및-3d-영상)의 Phase 4 설계(2-Circle Soft CBF-QP + CV+Harmonic IMM + 시공간 스케줄러)가 나왔다.


**15종 재난 시나리오 2D 궤적 아틀라스 및 3D Gazebo 월드 (9개 고유 맵)**
- 2D 궤적 아틀라스는 Baseline·Phase 2-B·Phase 3 클린 배치의 같은 시드 3단계 궤적이다. Phase 4 궤적은 들어 있지 않다(§4.1 참조).

<p align="center">
  <img src="docs/images/scenario_routes_15_atlas.png" width="100%" alt="15 Disaster Scenarios 2D Routes Atlas (Baseline, Phase 2-B, Phase 3 clean 3-stage; Phase 4 excluded)">
</p>

<p align="center">
  <img src="docs/images/scenario_worlds_15_3d.png" width="100%" alt="15 Disaster Scenarios 3D Gazebo Worlds">
</p>

> 참고: 위 두 아틀라스 PNG는 벤치마크에 도입된 순서대로 매긴 옛 시나리오 번호(`#11 U-Pocket` – `#15 Smoke`)를 쓴다. 아래 성적표(`#1` – `#15`)는 시나리오 이름의 알파벳순이다.

**15대 시나리오별 세부 비교표 (각 10 Trials)**

각 칸은 `도착 횟수 / 엄격 무충돌 성공 횟수`다. 마지막 열은 Option 2(Phase 3)의 값이다.

| # | 시나리오 ID | Baseline<br>(도착 / 엄격 무충돌) | Phase 2-B<br>(도착 / 엄격 무충돌) | Phase 3 (Option 2)<br>(도착 / 엄격 무충돌) | **Phase 4 (Sim) (최신)**<br>**(도착 / 엄격 무충돌)** | Option 2 무충돌 평균시간<br>(전체 평균시간) · 종말오차 |
| :-: | :--- | :---: | :---: | :---: | :---: | :---: |
| **1** | `collapsed` | `5/10` / `1/10` | `10/10` / `5/10` | `9/10` / **`5/10`** | `7/10` / **`6/10`** | `91.5 s` (`135.3 s`) · `13.4 cm` |
| **2** | `collapsed_hard` | `5/10` / `0/10` | `10/10` / `5/10` | `10/10` / **`5/10`** | `10/10` / **`9/10`** | `94.5 s` (`105.4 s`) · `10.3 cm` |
| **3** | `collapsed_heavy` | `5/10` / `0/10` | `10/10` / `8/10` | `10/10` / **`9/10`** | `6/10` / **`6/10`** | `92.7 s` (`87.0 s`) · `12.5 cm` |
| **4** | `collapsed_heavy_hard` | `2/10` / `1/10` | `10/10` / `3/10` | `10/10` / **`3/10`** | `10/10` / **`10/10`** | `131.0 s` (`147.0 s`) · `12.0 cm` |
| **5** | `dynamic_crossfire_alley` | `4/10` / `0/10` | `5/10` / `0/10` | `7/10` / `0/10` | `7/10` / **`7/10`** | `-` (`167.4 s`) · `-` |
| **6** | `dynamic_gauntlet` | `8/10` / `0/10` | `6/10` / `2/10` | `8/10` / **`4/10`** | `10/10` / **`7/10`** | `111.3 s` (`160.5 s`) · `8.4 cm` |
| **7** | `house` | `7/10` / `0/10` | `9/10` / **`6/10`** | `10/10` / `5/10` | `9/10` / **`9/10`** | `100.9 s` (`113.5 s`) · `8.7 cm` |
| **8** | `house_hard` | `8/10` / `0/10` | `10/10` / **`6/10`** | `9/10` / `5/10` | `7/10` / **`6/10`** | `111.3 s` (`141.6 s`) · `8.7 cm` |
| **9** | `maze` | `10/10` / `0/10` | `10/10` / `10/10` | `10/10` / **`10/10`** | `10/10` / **`10/10`** | `22.7 s` (`22.7 s`) · `8.0 cm` |
| **10** | `maze_hard` | `9/10` / `0/10` | `10/10` / `10/10` | `10/10` / **`10/10`** | `10/10` / **`10/10`** | `22.6 s` (`22.6 s`) · `8.1 cm` |
| **11** | `slip_chicane` | `2/10` / `0/10` | `10/10` / `4/10` | `10/10` / **`5/10`** | `9/10` / **`9/10`** | `109.1 s` (`116.2 s`) · `7.8 cm` |
| **12** | `smoke_lidar_corruption` | `0/10` / `0/10` | `10/10` / `8/10` | `10/10` / **`8/10`** | `10/10` / **`10/10`** | `74.9 s` (`76.2 s`) · `7.8 cm` |
| **13** | `tunnel` | `9/10` / `1/10` | `10/10` / **`9/10`** | `8/10` / `8/10` | `10/10` / **`10/10`** | `81.7 s` (`109.4 s`) · `8.3 cm` |
| **14** | `tunnel_hard` | `7/10` / `0/10` | `10/10` / `10/10` | `10/10` / **`10/10`** | `8/10` / **`8/10`** | `110.5 s` (`110.5 s`) · `8.3 cm` |
| **15** | `u_pocket_trap` | `8/10` / `0/10` | `10/10` / **`10/10`** | `10/10` / `9/10` | `10/10` / **`9/10`** | `90.0 s` (`89.3 s`) · `8.1 cm` |
| **합계** | **150 Trials (비교군 3자 `same_debris=150/150`, Phase 4 비대응 `0/150`)** | **`89/150 (59.3%)` / `3/150 (2.0%)`** | **`140/150 (93.3%)` / `96/150 (64.0%)`** | **`141/150 (94.0%)` / `96/150 (64.0%)`** | **`133/150 (88.7%)` / `126/150 (84.0%)`** | **`81.57 s` (`106.97 s`) · `9.08 cm`** |

> **Baseline 열 및 모델 명칭 기준 안내:**
> - `Baseline` 열(`89/150 = 59.3%` / `3/150 = 2.0%`, `coll=136 [debris=69, lidar=136]`)은 [`phase2b_strict_clean/`](benchmark_results/phase2b_strict_clean/)와 [`phase3_option2_clean/`](benchmark_results/phase3_option2_clean/)의 원본 JSON 값이다. 두 디렉터리의 Baseline은 `150/150` 완전히 같다.
> - 같은 잔해 시드(`same_debris=150/150`)와 클린 감사(`AUD-01`-`AUD-05`) 조건의 대응 비교는 **Baseline vs Phase 2-B vs Phase 3 (Option 2)** 세 버전 사이에서 성립한다.
> - **Phase 4 (Sim)**(`phase4_sim_150_clean`)는 `same_seed=10/150`·`same_debris=0/150`·`baseline.trials=0`인 **비대응(독립) 클린 배치**다. 그래서 비대응 검정(양측 Fisher, 시나리오 15층 CMH)을 적용했다.
> - 참고: 잔해가 같은 별도의 대응 통합 배치(초기 통합 제어기)에서는 Phase 3 대비 Strict Pass가 `102/150 → 117/150`이었다(exact McNemar `p = 1.67×10⁻²`).
> - 최신 Option 2 모델의 ONNX 파일 이름이 `*_semantic_v3.onnx`인 것은 기존 런치·파라미터 파일에 그대로 끼워 쓸 수 있게(드롭인 호환) 하려는 것이다. 내부 구조는 `frozen_residual` Option 2다.

- **전수 비교 핵심 결과**:
  - Phase 4 (Sim)(`126/150 = 84.0%`)는 비대응 Phase 3 (Option 2)(`96/150 = 64.0%`)보다 **`+20.0%p`** 높다.
  - 통계: 양측 Fisher **`p = 1.18×10⁻⁴`**, 시나리오 15층 CMH **`p = 4.11×10⁻⁵`**. 15개 시나리오별로는 **`10승 3무 2패`**다.
  - 전체 충돌은 **`54건 → 12건` (`-77.8%`, `p = 4.07×10⁻⁹`)**으로 줄었다.
- **도착률(`88.7%`)과 엄격 무충돌(`84.0%`)의 차이: 실패 17건 원인 분해**
  - 배경: Phase 3의 스침 충돌이 `53건 → 11건`으로 줄어든 대신, 안전과 도착 사이의 맞바꿈(트레이드오프)이 생겼다.
  - **(1) `9건` (`52.9%`) 경계 탈락**: 충돌 `0건`으로 기지 복귀(`MISSION_COMPLETE`)는 마쳤다. 하지만 `use_aruco_docking=false` 조건에서 복도 좌우 방향으로 남은 ICP/오도메트리 오차(`25.3–40.6 cm`) 때문에 `<= 25 cm` 기준을 넘었다. 이 중 4건은 기준을 `0.3–0.6 cm`만 넘었다.
  - **(2) `8건` (`47.1%`) 중도 타임아웃(`240.1–316.6 s`)**: 원인별로 나누면 다음과 같다.
    - 정적 맵에서 움직이는 물체를 잘못 잡고(동적 트랙 오탐) 스케줄러가 잘못 켜짐: `4건`, `dyn=1–4`
    - 좁은 구간에서 CBF-QP가 전진과 후진 사이에서 교착: `3건`
    - 통신 끊김(블랙아웃) 직후 제자리 고착: `1건`, `house T#07`

### 3.2 Phase 4 100-Trial 동적·강건성 통합 성적표 (Sim / Real-ONNX, Sim 속도 프로파일)

**무엇을 쟀나.** Phase 4 제어기를 Gazebo 시뮬레이션의 맵 5개에서 시험했다. 맵마다 두 정책 모델을 10회씩 돌려 모두 100회다.
- 동적 장애물 맵 2개 (40회): `dynamic_crossfire_alley`(동적 교차 협곡), `dynamic_gauntlet`(동적 장애물 교차 홀)
- 강건성 맵 3개 (60회): `collapsed`(붕괴 건물), `smoke_lidar_corruption`(연기·분진으로 LiDAR 값이 튀거나 빠지는 협곡), `u_pocket_trap`(ㄷ자 막다른 함정)

**두 모델: Sim과 Real-ONNX.** Phase 4 정책은 로봇 조건에 맞춰 두 ONNX 모델로 배포한다([§2.1](#21-4-ch-context-rl-1120차원-및-v100-dual-track-학습)의 Dual-Track 표 참조).
- `Sim`: 시뮬레이터 속 로봇에 맞춰 학습한 모델(`sim_policy_student_phase4.onnx`, 후진 하한 `cbf_v_min=-0.06`)
- `Real-ONNX`: 실물 TurtleBot3에 맞춰 학습한 모델(Real TB3 트랙)
- **두 모델 모두 같은 Gazebo 시뮬레이션에서 돌렸다. `Real-ONNX` 행은 실물 로봇 시험 결과가 아니다.**
  - `Real-ONNX` 행은 Sim 속도 프로파일(`0.20 m/s`, `0.65 rad/s`)에서 정책 모델만 `real_tb3_policy_student_phase4.onnx`로, 후진 하한만 `cbf_v_min=-0.08`로 바꿔 평가했다.
  - "Sim 속도 프로파일"은 시뮬레이션 설정 파일(`recovery_params.yaml`)의 속도 상한이다. 실차 설정의 속도 상한(`0.15 m/s`, `0.55 rad/s`)은 이 시험에 쓰지 않았다.

**두 단계: 초기 통합과 최종 안정화.**
- 초기 통합 (`stepB4_gate1_*`, `stepB4_gate2_*`): 처음 통합한 제어기다.
- 최종 안정화 (`opt1_fix_*`): 정적 벽체 조각 필터와 HOLD 상한을 더한 최종 제어기다.
- **최종 제어기로 다시 돌린 것은 동적 맵 40회뿐이다.** 강건성 맵 60회는 초기 통합 때 결과(`stepB4_gate2_*`)를 두 합계에 똑같이 넣었다. 그래서 최종 안정화 합계 `90/100`은 최종 제어기 40회와 초기 통합 제어기 60회를 더한 값이다.

**표의 열.**
- Strict Pass: 엄격 무충돌 성공이다. 기지 25 cm 이내에 도착하고 복귀 중 충돌이 없어야 한다(판정 기준은 3장 첫머리).
- Arrival: 충돌 여부와 관계없이 기지 25 cm 이내에 도착한 횟수다.
- 충돌: 충돌이 난 시행 수다. 괄호 안은 그중 잔해 충돌(`debris`)과 LiDAR 근접 충돌(`lidar`)로 판정된 시행 수다.
- Pass 평균 시간: Strict Pass한 시행의 평균 복귀 시간이다. 괄호 안은 그 묶음 전체 시행의 평균이다. 일부 합계 칸에는 Strict Pass 평균만 있다.
- Pass 평균오차: Strict Pass한 시행에서 로봇이 멈춘 위치와 기지 사이 거리(종말 오차)의 평균이다.

**맵·모델별 결과 (초기 통합 제어기)**

| 맵 종류 | 맵 | 모델 | 시행 | Strict Pass | Arrival | 충돌 (`coll`)<br>(`debris` / `lidar`) | Pass 평균 시간<br>(전체 평균) | Pass 평균오차 |
| :--- | :--- | :--- | :-: | :---: | :---: | :---: | :---: | :---: |
| 동적 | `dynamic_crossfire_alley` | Sim | 10 | `7/10` (`70.0%`) | `9/10` | `2` (`0` / `2`) | `62.49 s` (`65.00 s`) | `9.29 cm` |
| 동적 | `dynamic_gauntlet` | Sim | 10 | `7/10` (`70.0%`) | `8/10` | `3` (`0` / `3`) | `101.40 s` (`137.23 s`) | `4.63 cm` |
| 동적 | `dynamic_crossfire_alley` | Real-ONNX | 10 | `7/10` (`70.0%`) | `8/10` | `2` (`0` / `2`) | `63.01 s` (`83.66 s`) | `12.23 cm` |
| 동적 | `dynamic_gauntlet` | Real-ONNX | 10 | **`9/10` (`90.0%`)** | `10/10` | `1` (`0` / `1`) | `99.57 s` (`101.26 s`) | `4.76 cm` |
| 강건성 | `collapsed` | Sim | 10 | `9/10` (`90.0%`) | `9/10` | **`0`** (`0` / `0`) | `103.62 s` (`100.39 s`) | `6.08 cm` |
| 강건성 | `smoke_lidar_corruption` | Sim | 10 | **`10/10` (`100.0%`)** | `10/10` | **`0`** (`0` / `0`) | `76.69 s` (`76.69 s`) | `6.38 cm` |
| 강건성 | `u_pocket_trap` | Sim | 10 | **`10/10` (`100.0%`)** | `10/10` | **`0`** (`0` / `0`) | `101.03 s` (`101.03 s`) | `3.68 cm` |
| 강건성 | `collapsed` | Real-ONNX | 10 | **`10/10` (`100.0%`)** | `10/10` | **`0`** (`0` / `0`) | `98.46 s` (`98.46 s`) | `7.64 cm` |
| 강건성 | `smoke_lidar_corruption` | Real-ONNX | 10 | **`10/10` (`100.0%`)** | `10/10` | **`0`** (`0` / `0`) | `75.02 s` (`75.02 s`) | `5.43 cm` |
| 강건성 | `u_pocket_trap` | Real-ONNX | 10 | **`10/10` (`100.0%`)** | `10/10` | **`0`** (`0` / `0`) | `91.35 s` (`91.35 s`) | `5.00 cm` |

**합계**

| 묶음 | 제어기 | 구성 | 시행 | Strict Pass | Arrival | 충돌 (`coll`)<br>(`debris` / `lidar`) | Pass 평균 시간<br>(전체 평균) | Pass 평균오차 |
| :--- | :--- | :--- | :-: | :---: | :---: | :---: | :---: | :---: |
| 동적 2대 맵 | 초기 통합 | 동적 2대 맵 × Sim/Real-ONNX | **40** | **`30/40` (`75.0%`)** | **`35/40` (`87.5%`)** | **`8` (`0` / `8`)** | **`82.81 s`** | **`7.53 cm`** |
| 동적 2대 맵 | 최종 안정화 | `opt1_fix_*` (Sim `8/10`·`7/10`, Real-ONNX `7/10`·`9/10`. 각각 crossfire·gauntlet 순) | **40** | **`31/40` (`77.5%`)** | **`34/40` (`85.0%`)** | **`6` (`0` / `6`)** | **`83.43 s` (`96.42 s`)** | **`7.38 cm`** |
| 강건성 3대 맵 | 초기 통합<br>(두 합계에 공통) | 강건성 3대 맵 × Sim/Real-ONNX | **60** | **`59/60` (`98.3%`)** | **`59/60` (`98.3%`)** | **`0` (`0` / `0`)** | **`90.82 s`** | **`5.70 cm`** |
| **전체 100회** | 초기 통합 | **5대 맵 × Sim/Real-ONNX (`stepB4_gate1` + `gate2`)** | **100** | **`89/100` (`89.0%`)** | **`94/100` (`94.0%`)** | **`8` (`0` / `8`)** | **`88.12 s`** | **`6.31 cm`** |
| **전체 100회** | 최종 안정화 | **5대 맵 × Sim/Real-ONNX (`opt1_fix` + `gate2`)** | **100** | **`90/100` (`90.0%`)** | **`93/100` (`93.0%`)** | **`6` (`0` / `6`)** | **`88.27 s` (`92.86 s`)** | **`6.28 cm`** |

> 최종 안정화 합계의 강건성 60회는 초기 통합 제어기의 결과(`gate2`)다. 최종 제어기로 강건성 맵을 다시 돌린 결과는 아직 없다.

- **Phase 4 100-Trial 실시간 제어 텔레메트리 (i9-10900X 시뮬레이션 호스트 측정)**:
  - 최종 안정화 100회: `cbf_mean = 0.424 ms` (동적 40회 `0.488 ms`, 강건성 60회 `0.382 ms`), `cbf_max = 17.8 ms`
  - 초기 통합 100회: `cbf_mean = 0.407 ms` (동적 40회 `0.444 ms`, 강건성 60회 `0.382 ms`), `cbf_max = 1.941 ms`
  - 제어 타이머는 `10 Hz`로 고정이다. 기록된 `ctrl_hz`는 4배 가속 시뮬레이션에서 `/status` 메시지를 받은 실제 시간(wall-clock) 간격이며, 실제 제어 주기가 아니다. 최솟값은 최종 안정화 100회 `11.419 Hz`, 초기 통합 100회 `12.959 Hz`, 클린 150회 `3.233 Hz`이고, 클린 150회 중 `27/150`회가 `< 10 Hz`였다.

### 3.3 동적 2대 맵 (40회) 대조군 · Phase 4 최종 안정화 회귀 비교 (양측 Fisher 정확 검정)

이 표는 움직이는 장애물 맵 2개에서 Phase 4가 비교 대상(대조군)보다 나은지 통계로 확인한다. 대조군은 두 가지다.
- 대조군 A: 이전 버전 Phase 3 (Option 2)
- 대조군 B: Phase 4에서 시공간 회피 기능만 끈 버전(Ablation)

| 비교 구성 (동적 2대 맵 40회) | Sim 트랙<br>(`crossfire` / `gauntlet`) | Real-ONNX 트랙(Sim 속도)<br>(`crossfire` / `gauntlet`) | 합계 Strict Pass | 충돌 (`coll`) | 대조군 대비 양측 Fisher `p` |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **Phase 3 (Option 2)** (Sim 20T) | `0/10` / `4/10` | — / — | `4/20` (`20.0%`) | `16/20` | 기준 대조군 A |
| **Phase 4 Ablation(시공간 OFF·CBF·`Ch3` 활성)** (`stepB4_ablation_off_*`)<br>Harmonic IMM 적합·레인 스케줄러·A\* 동적/축방향 스윕 비용·정면 접근 판정 일괄 비활성 | `0/10` / `2/10` | `1/10` / `4/10` | `7/40` (`17.5%`) | `30/40` | 기준 대조군 B |
| **Phase 4 (초기 통합)** (`stepB4_gate1_*`) | `7/10` / `7/10` | `7/10` / `9/10` | **`30/40` (`75.0%`)** | `8/40` | vs B: **`3.93×10⁻⁷`**<br>vs A (동일 Sim `14/20`): **`3.64×10⁻³`** (풀링 `30/40`: `7.53×10⁻⁵`) |
| **Phase 4 (최종 안정화)**<br>(`opt1_fix_*`, 정적 벽체 필터·HOLD 상한 패치) | **`8/10`** / `7/10` | `7/10` / **`9/10`** | **`31/40` (`77.5%`)** | **`6/40`** | vs B: **`1.11×10⁻⁷`** (벽체 필터·HOLD 상한 변경 포함)<br>vs A (동일 Sim `15/20`): **`1.23×10⁻³`** (풀링 `31/40`: `5.23×10⁻⁵`)<br>vs Phase 4 (초기 통합): `1.00` (비퇴행 + 충돌 `8 → 6`) |

- **Ablation 비교 해석:**
  - Ablation 배치(`stepB4_ablation_off_gate1_*`)는 초기 통합 단계에서 돌렸다.
  - 따라서 최종 안정화와의 비교(`p = 1.11×10⁻⁷`)에는 기능 스위치(플래그) 말고 다른 변경(정적 벽체 공선성 필터, 구역 HOLD 상한)도 섞여 있다.
  - 플래그만의 효과는 같은 단계의 초기 통합 모델과 비교한 값으로 본다: 양측 Fisher `p = 3.93×10⁻⁷`, 시드·잔해가 같은 대응 비교 exact McNemar `p = 2.38×10⁻⁷`.
- 강건성 3대 맵에서도 개선이 유의했다.
  - Sim 단독: Phase 4 **`29/30` (`96.7%`, 충돌 `0/30`)** vs Phase 3 (Option 2) `22/30` (`73.3%`, 충돌 `8/30`), 양측 Fisher **`p = 2.57×10⁻²`**
  - Real-ONNX를 합친 60회(**`59/60`**, `98.3%`, 충돌 `0/60`)의 탐색적 비교: `p = 5.17×10⁻⁴`

---

### 3.4 시맨틱 10-Trial 4-모드 통합 비교 (동일 개선 `out_wps` 하네스)

**실험 내용.** [`disaster_semantic_rescue_world.world`](src/disaster_recovery/worlds/disaster_semantic_rescue_world.world)에서 4개 모드를 같은 시험 장치(하네스)로 비교했다. 이 하네스는 개선된 탐사 경유지(Outbound 경유지, `out_wps`)를 쓴다.
- 실험 조건: 복귀 경로에 저상 장애물(`h=0.095 m`) 2개와 유해 가스 구역(`r=0.55 m`)을 놓았다. 개선된 탐사 경유지(`out_wps`)는 `10/10` 도달했다.
- 주의: 위험물을 경로 비용에 넣는 `enable_semantic_astar_cost: true`는 Phase 4 두 모드에만 적용했다. Phase 2-B·Phase 3 비교 실행은 기본값 `false`로 돌렸다. (`enable_semantic_astar_cost`: Phase 2-B·Phase 3 기본값 `false`, Phase 4 두 모드만 CLI `true`)
- 원본 JSON: [`semantic_avoidance_ab_10trials.json`](benchmark_results/phase3_semantic_v3/semantic_avoidance_ab_10trials.json) · [`semantic_avoidance_phase4_10trials.json`](benchmark_results/phase4_semantic/semantic_avoidance_phase4_10trials.json).

표의 용어: Strict Hazard-Free는 위험물 위반 없이 엄격하게 성공한 횟수, `low/wall/gas`는 저상 장애물·벽·가스 구역 위반 횟수, `max_dyn`은 정적 월드에서 움직이는 물체로 잘못 잡은 최대 개수다.

| 모드 | Outbound / Arrival<br>Collision-Free | **Strict Hazard-Free** | 위반<br>(`low/wall/gas`) | `mq2_escape` /<br>`max_dyn` (정적 오탐) | 평균 최소 이격<br>(저상 / 가스) | 평균 복귀시간<br>평균 종말오차 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Phase 2-B (시맨틱 미인식)** | `10/10` / `9/10`<br>CF `6/10` | `2/10` (`20.0%`) | `4 / 2 / 5` | `0` / `0` | `0.2935 m`<br>`0.4644 m` | `56.91 s`<br>`28.40 cm` |
| **Phase 3 (시맨틱 인식)** | `10/10` / `10/10`<br>CF `10/10` | **`10/10` (`100.0%`)** | **`0 / 0 / 0`** | `0` / `0` | `0.5838 m`<br>`0.8196 m` | `38.26 s`<br>`3.51 cm` |
| **Phase 4 (Sim)**<br>(`phase4_sim`) | `10/10` / `10/10`<br>CF `10/10` | **`10/10` (`100.0%`)** | **`0 / 0 / 0`** | **`0`** / **`0`** | `0.5881 m`<br>**`0.8548 m`** | `38.92 s`<br>**`3.50 cm`** |
| **Phase 4 (Real-ONNX, Sim 속도 프로파일)**<br>(`phase4_real`) | `10/10` / `10/10`<br>CF `10/10` | **`10/10` (`100.0%`)** | **`0 / 0 / 0`** | **`0`** / **`0`** | **`0.6037 m`**<br>`0.8320 m` | `38.35 s`<br>**`3.54 cm`** |

- **통계적 유의성 및 Phase 4 최종 안정화 개선 효과**:
  - Phase 2-B (시맨틱 미인식) `2/10`과, 각각 `10/10`인 세 모드(Phase 3 (시맨틱 인식), Phase 4 (Sim), Phase 4 (Real-ONNX, Sim 속도 프로파일))를 하나씩 비교한 정확한 양측 Fisher 검정 결과는 **`p = 7.14×10⁻⁴`**다. Phase 4 Sim 트랙과 Real-ONNX 트랙을 합친 `20/20`으로 탐색적으로 비교하면 `p = 7.69×10⁻⁶`이다(같은 시드 공유).
  - 정적 벽체 필터·HOLD 상한 패치(Phase 4 최종 안정화)를 넣기 전(`semantic_avoidance_phase4_sim_sem_astar_10trials.json`)에는, 정적 시맨틱 월드에서 움직이는 물체 오탐 `max_dyn = 2`가 있었고 통과는 `8/10`이었다. 최종 안정화를 넣은 뒤에는 Phase 4 (Sim)과 Phase 4 (Real-ONNX, Sim 속도 프로파일) 모두 **`max_dyn = 0`, `mq2 = 0`, `10/10` (`100.0%`)**을 달성했다.
  - (참고: 처음의 옛 `out_wps` 하네스로 기록한 초판에서는 Phase 2-B (시맨틱 미인식) `0/10` vs Phase 3 (시맨틱 인식) `9/10`이었다. 개선된 같은 `out_wps` 하네스로 다시 평가해 위 4개 모드 수치를 확정했다.)

<details>
<summary><strong>[GIF] · [PNG] Phase 2-B Blind vs Phase 3 Semantic-Aware 10-Trial A/B 시각화 펼쳐보기</strong></summary>

| `[GIF]` Phase 2-B **Blind** (`1-Ch RL` · 저상/가스 미인지) | `[GIF]` Phase 3 **Semantic-Aware** (`Option 2 3-Ch RL` · 선제 우회) |
| :---: | :---: |
| <img src="docs/images/evidence/phase2b_semantic_avoidance_blind.gif" width="100%" alt="[GIF] Phase 2-B Blind Low-Obstacle Hit"> | <img src="docs/images/evidence/phase3_semantic_avoidance_aware.gif" width="100%" alt="[GIF] Phase 3 Semantic-Aware Collision-Free Detour"> |

<p align="center">
  <img src="docs/images/evidence_v3/phase3_semantic_ab_comparison.png" width="88%" alt="[PNG] Phase 3 10-Trial Semantic A/B Comparison">
</p>

</details>

---

### 3.5 Phase 4 3D E2E 시맨틱 증빙 및 3D/2D 쇼케이스 GIF

E2E(End-to-End)는 탐사 출발부터 기지 복귀까지 전 과정을 한 번에 돌린 기록이라는 뜻이다.

#### (1) Phase 4 시맨틱 3D E2E 증빙 (Phase 4 (Real-ONNX, Sim 속도 프로파일) Trial #10 · Seed 3336 · 10-Trial 로그 `38.0 s / 3.42 cm` · 3D E2E 녹화 런 `37.8 s / 5.12 cm`)

| `[GIF]` Phase 4 Real-ONNX (Sim 속도 프로파일) 3D E2E 녹화 런 (`37.8 s`, `5.12 cm`, `low=0.690 m`, `gas=0.704 m`, `mq2=0`, `max_dyn=0`) | `[PNG]` 10-Trial 로그 2D 궤적 오버레이 (`38.0 s`, `3.42 cm`, 보수적 격리반경 `r=0.55 m` 등방성 근사; 실제 저상 반경 `0.22 m`) |
| :---: | :---: |
| <img src="docs/images/evidence_v4/phase4_real_trial10_e2e_3d.gif" width="100%" alt="[GIF] Phase 4 Real Trial 10 Semantic E2E 3D"> | <img src="docs/images/evidence_v4/phase4_real_trial10_trajectory_overlay.png" width="100%" alt="[PNG] Phase 4 Real Trial 10 Trajectory Overlay"> |

<details>
<summary><strong>[PNG] Phase 4 시맨틱 E2E 키프레임 3장 펼쳐보기 (`Outbound` → `CBF Avoidance` → `Complete`)</strong></summary>

| `[PNG]` 1. Outbound 탐사·좌표 스탬핑 | `[PNG]` 2. CBF-QP + Semantic A\* 선제 우회 | `[PNG]` 3. 기지 무위반 복귀 완료 (3D 녹화 런 `37.8 s`, `5.12 cm`) |
| :---: | :---: | :---: |
| <img src="docs/images/evidence_v4/phase4_real_trial10_outbound.png" width="100%" alt="[PNG] Outbound"> | <img src="docs/images/evidence_v4/phase4_real_trial10_cbf_avoidance.png" width="100%" alt="[PNG] CBF Avoidance"> | <img src="docs/images/evidence_v4/phase4_real_trial10_complete.png" width="100%" alt="[PNG] Complete"> |

</details>

#### (2) Phase 4 3D 통일 HUD 및 2D 보완 쇼케이스 GIF

> 동적 교차 협곡(`dynamic_crossfire_alley + Sim`, Seed 2228 · `55.2 s` · 오차 `4.54 cm` · `min_scan 0.252 m`)의 3D 쇼케이스 GIF는 바로 아래 **(3) Before vs After 비교 표**에 있다.

<details>
<summary><strong>[GIF 3D/2D] Phase 4 추가 시나리오 쇼케이스 GIF 5종 펼쳐보기 (연막 · U자 함정 · 정면 왕복 · 붕괴)</strong></summary>

| `[GIF 3D]` `smoke_lidar_corruption + Real-ONNX`<br>(Seed 2834 · `71.7 s` · 오차 `4.42 cm` · `min_scan 0.198 m`) | `[GIF 3D]` `u_pocket_trap + Sim`<br>(Seed 2834 · `93.1 s` · 오차 `1.93 cm` · `min_scan 0.143 m`) | `[GIF 3D]` `dynamic_gauntlet + Real-ONNX`<br>(Seed 2733 · `117.2 s` · 오차 `2.25 cm` · `min_scan 0.134 m`) |
| :---: | :---: | :---: |
| <img src="docs/images/evidence_phase4/smoke_lidar_real_seed2834_3d.gif" width="100%" alt="[GIF] Phase 4 smoke_lidar_corruption Real 3D"> | <img src="docs/images/evidence_phase4/u_pocket_trap_sim_seed2834_3d.gif" width="100%" alt="[GIF] Phase 4 u_pocket_trap Sim 3D"> | <img src="docs/images/evidence_phase4/dynamic_gauntlet_real_seed2733_3d.gif" width="100%" alt="[GIF] Phase 4 dynamic_gauntlet Real 3D"> |

| `[GIF 2D]` `dynamic_gauntlet + Real-ONNX` (2D 경량 보완)<br>(Seed 2733 · 축방향 스윕 회피) | `[GIF 2D]` `collapsed + Sim` (2D 경량 보완)<br>(Seed 2329 · `104.0 s` · 오차 `2.54 cm` · `min_scan 0.198 m`) |
| :---: | :---: |
| <img src="docs/images/evidence_phase4/dynamic_gauntlet_real_seed2733.gif" width="100%" alt="[GIF] Phase 4 dynamic_gauntlet Real 2D"> | <img src="docs/images/evidence_phase4/collapsed_sim_seed2329.gif" width="100%" alt="[GIF] Phase 4 collapsed Sim 2D"> |

</details>

> [!NOTE]
> 고해상도 1080p 3D 원본 MP4는 `50 MiB`를 넘어서 GitHub 용량 정책상 원격 저장소에 올리지 않았다. 로컬 작업 공간의 `benchmark_results/stepB4_showcase_videos/`에 보관한다: `dynamic_crossfire_sim_seed2228_3d.mp4`, `dynamic_gauntlet_real_seed2733_3d.mp4`, `smoke_lidar_real_seed2834_3d.mp4`, `u_pocket_trap_sim_seed2834_3d.mp4`.

#### (3) Before vs After: 동적 교차 협곡(dynamic_crossfire_alley) 충돌 회피 개선 비교

| `[GIF 3D]` **Before · Phase 2-B** (`0/10` Strict Pass) | `[GIF 3D]` **After · Phase 4** (`8/10` 최종 안정화 / `7/10` 초기 통합) |
| :---: | :---: |
| <img src="docs/images/evidence/p2b_dynamic_crossfire_alley.gif" width="100%" alt="[GIF] Before Phase 2-B dynamic_crossfire_alley Collision"> | <img src="docs/images/evidence_phase4/dynamic_crossfire_sim_seed2228_3d.gif" width="100%" alt="[GIF] After Phase 4 dynamic_crossfire_alley Collision-Free Pass"> |
| 움직이는 장애물의 궤적 예측, 측면 차선, CBF가 없어서 좁은 통로를 가로지르다 왕복하는 기둥과 부딪히거나 스쳤다.<br>(도착하더라도 근접 `lidar_collision`이 쌓였다) | 세 가지를 결합해 충돌 없이 통과했다: `5 Hz/10 Hz CV+Harmonic IMM` 장기 예측, `CrossingLaneScheduler`의 2D 측면 차선(±0.38 m)에서 위상에 맞춘 출발, `2-Circle Soft CBF-QP` 안전 필터<br>(`55.2 s`, 오차 `4.54 cm`, `min_scan 0.252 m`) |

▶ 위 `dynamic_crossfire_alley` 횡단 회피 원리를 브라우저에서 직접 조작해 볼 수 있다: [2D 측면 레인 · IMM 위상 스케줄링 인터랙티브 시뮬레이터](https://rjw136-lab.github.io/disaster_recovery_ws/demos/crossing_lane_simulator.html)

**과거 대비 핵심 차이점**
1. **동적 예측**: 예측 없이 단순 정지 → `CV+Harmonic IMM`으로 `4.5 s` 앞까지 왕복 운동 예측
2. **횡단 전략**: 통로 중앙선(1D)으로 돌파하다 충돌 → 2D 측면 차선(±0.38 m)에 미리 서서 위상에 맞춰 출발
3. **근접 안전**: 근접 스침에 대한 대비 없음 → `2-Circle Soft CBF-QP`로 매 순간 명령을 안전 범위로 보정

---

## 4. 알고리즘 진화(Baseline → Phase 4) 및 Phase 3 비퇴행 검증

### 4.1 알고리즘 6단계 진화 비교표

알고리즘은 다음 순서로 발전했다.
1. **Baseline**
2. **Phase 1**: 2D A\* + 지름길
3. **Phase 2-A**: 1-Ch RL 단순 혼합
4. **Phase 2-B**: Layer-0 필터 + 안전 포락선 + 1-Ch RL
5. **Phase 3 Option 2**: 시맨틱 SLAM 캐시 + Frozen 백본 2단 직렬 3-Ch RL
6. **Phase 4**: 4-Ch CPPO + 2-Circle Soft CBF-QP + 5 Hz/10 Hz CV+Harmonic IMM/정적 벽체 필터 + 2D 시공간 스케줄러·축방향 스윕/시맨틱 A\* + 순수 관측 2분기 2D ICP

마지막 열은 같은 `Semantic Rescue` 맵에서 단계별로 한 번 주행한 결과다. `low`는 저상 장애물과의 최소 거리, `gas`는 가스 구역과의 최소 거리다.

| 단계 | 핵심 제어 구조 | 장점 | 한계 | Semantic Rescue 동일 맵 결과 |
| :--- | :--- | :--- | :--- | :--- |
| **Baseline**<br>(`baseline`) | 4계층 반응형 + 단순 TD3 + LIFO + 2D ICP | 구조가 단순하고 연산 부하가 가장 작다. | 격자 플래너와 `ESCAPE`(함정 탈출 동작)가 없어 U자 함정과 2차 붕괴에서 멈춘다.<br>(`150회 엄격 2.0% / 도착 59.3%`) | **FAIL** (미도착·저상/벽 충돌)<br>`low=0.204m`, `135.0s` |
| **Phase 1**<br>(`proposed`) | `RollingLocalGrid` 2D A\* + 위상 지름길 + `ESCAPE` | 3D 벽·낙석을 돌아가고, U자 함정에서 잘 빠져나온다. | • 연기 잡음과 움직이는 물체의 잔상 때문에 길을 과하게 막는다.<br>• 저상 장애물, 가스, 조난자를 인식하지 못한다. | **FAIL** (미도착·저상/가스 위반)<br>`low=0.191m`, `gas=0.537m` |
| **Phase 2-A**<br>(`proposed_rl`,<br>`envelope=false`) | 1-Ch Context-RL + A\* 단순 블렌딩 | A\*가 경로를 다시 계산하느라 늦어지는 구간에서도 조향이 끊기지 않는다. | • 좁은 문틀과 낙석 구간에서 RL 조향이 A\*와 충돌한다.<br>• 저상 장애물과 가스를 인식하지 못한다. | **FAIL** (미도착·저상 충돌)<br>`low=0.248m`, `135.0s` |
| **Phase 2-B**<br>(`proposed_rl`,<br>`envelope=true`, 1-Ch) | **Layer-0 연기·잔상 필터 + 안전 포락선** + 1-Ch ONNX | 2D LiDAR 스캔 높이(`z=0.171m`)에 있는 장애물, 연기, 움직이는 물체 회피가 좋다.<br>(`150회 엄격 64.0% / 도착 93.3%`) | 스캔 높이보다 낮은 장애물(`h<0.17m`)과 유독가스, 조난자를 인식하지 못한다.<br>(`ab10 2/10`) | **FAIL** (미도착·저상 충돌)<br>`low=0.239m`, `135.0s` |
| **Phase 3 (Option 2)**<br>(`use_semantic=true`, 3-Ch) | **`/map` 시맨틱 캐시** + **Frozen 백본 + Pre-Tanh 잔차 + 하드 배리어 Safety Shield** | • 비퇴행: `Ch1=Ch2=0`이면 이전과 출력이 같다(`max_abs_diff=0.0`, `150회 엄격 64.0% / 도착 94.0%`).<br>• 저상 장애물, 가스, 조난자를 미리 피한다(개선 하네스 `ab10 10/10`). | • 근접 `lidar_collision` 53건<br>• 가로지르거나 왕복하는 장애물을 시간까지 고려해 피하는 기능이 없다(`crossfire 0/10`). | **PASS** (무위반 복귀)<br>`low=0.449m`, `gas=0.888m`, `37.4s` |
| **Phase 4 (최종 안정화)**<br>(`phase4` / `phase4_real`, 4-Ch) | **4-Ch Context-RL (`Ch3`) + 2-Circle Soft CBF-QP + 5 Hz/10 Hz CV+Harmonic IMM(정적 벽체 필터) + 2D 시공간 스케줄러·축방향 스윕/시맨틱 A\* + 순수 관측 2분기 ICP** | • **Phase 4 최종 안정화 100-Trial `90/100 (90.0%)`** (초기 통합 `89/100`)<br>• 최종 안정화 동적 2대 맵 (40회) **`31/40`**<br>• 강건성 3대 맵 (60회) **`59/60` (충돌 `0/60`)**<br>• 시맨틱 **Phase 4 (Sim) `10/10` · Phase 4 (Real-ONNX, Sim 속도 프로파일) `10/10`** (`mq2=0`, 동적 오탐 `0`)<br>• CBF `0.424 ms`(시뮬레이션 호스트), RPi 4 ONNX `2.405 ms`, RPi 4 CBF 고정 장면 `1.054 ms` | • RPi 4 ONNX 실측, CBF 고정 장면 실측, 1차 실내 실주행 패치는 끝났다. 여러 번 반복하는 정량 실차 벤치마크는 앞으로 진행한다.<br>• 주기가 없거나 의도를 갖고 움직이는 보행자는 예측에 한계가 있다.<br>• 아주 빠른(`2.8-3.0×`) 장애물은 물리적으로 피하기 어렵다. | **PASS** (최대 저상 마진·무위반)<br>`low=0.543m`, `gas=0.787m`, `min_scan=0.127m` |

<p align="center">
  <img src="docs/images/evolution_full_roadmap_simple.png" width="82%" alt="dynamic_crossfire_alley Evolution: Baseline to Phase 4 (4-Panel Trajectories)"><br>
  <em>▲ dynamic_crossfire_alley 같은 맵에서 잰 실제 궤적의 변화 (trial=5; Panel 1–3은 clean 배치 Seed 15531, Panel 4는 최종 안정화 opt1_fix_sim_crossfire 배치 Seed 2531 · Strict 8/10): Baseline(Gate 2에서 충돌·정지) → Phase 2-B·Phase 3(Gate 1에서 가로지르는 장애물과 충돌) → Phase 4(2D 측면 레인·IMM·CBF-QP로 충돌 없이 복귀, 오차 7.49 cm)</em>
</p>

### 4.2 `Semantic Rescue` 6단계 동일 맵 비교

[`disaster_semantic_rescue_world.world`](src/disaster_recovery/worlds/disaster_semantic_rescue_world.world)에서 6개 알고리즘이 같은 맵을 주행한 결과를 비교했다.
- 시나리오 구성:
  - **조난자(`person`), 저상 장애물 2개(`h=0.095 m`), 유독가스 구역(`r=0.55 m`)**을 배치했다.
  - 탐사(Outbound) 중 SLAM과 YOLO26n으로 위치를 지도에 기록(좌표 스탬핑)한다.
  - 통신이 끊기는 시점(Blackout)에 **2차 붕괴 3D 낙석(`box_obs_1`)**이 돌아갈 길을 막는다.
- 원본 데이터·하네스: [`comp5_semantic_rescue.json`](benchmark_results/phase3_semantic_v3/comp5_semantic_rescue.json) · [`run_comp5_semantic_rescue.py`](scripts/host/run_comp5_semantic_rescue.py).

| `[GIF]` Semantic Rescue 동일 `/map` 위 단계별 비교 (`BAS` - `P3/P4`) | `[PNG]` RViz2 `/map` + YOLO26n 실제 조난자(`person`) 좌표 스탬핑 (저상 `chair`·`GAS_HAZARD`는 Stage 0 이후 시나리오 GT로 합산) |
| :---: | :---: |
| <img src="docs/images/evidence/comp5_semantic_rescue_map.gif" width="100%" alt="[GIF] Semantic Rescue Arena Comparison"> | <img src="docs/images/evidence/comp5_semantic_rviz_coords.png" width="100%" alt="[PNG] RViz2 and YOLO26n Stamped Semantic Map Coordinates"> |

- **결과 판독**: 6단계 중 **`Phase 3 (Option 2)`와 `Phase 4`만 저상 장애물·가스·벽을 하나도 위반하지 않고 엄격하게 복귀(`PASS`)**했다.
  - 실패 4단계 (저상 장애물 충돌 및 미도착):
    - `Baseline`: `low=0.204 m`, 벽 충돌, 미도착 `259.7 cm`
    - `Phase 1`: `low=0.191 m`, `gas=0.537 m`, 미도착 `265.5 cm`
    - `Phase 2-A`: `low=0.248 m`, 미도착 `279.7 cm`
    - `Phase 2-B`: `low=0.239 m`, 미도착 `260.0 cm`
  - 성공 2단계 (`PASS`):
    - **`Phase 3 (Option 2)`**: `low=0.449 m`, `gas=0.888 m`, `37.4 s`, 오차 `7.64 cm`
    - **`Phase 4`**: `low=0.543 m`, `gas=0.787 m`, `min_scan=0.127 m`, 오차 `8.03 cm`
- **Phase 4 3D E2E 시맨틱 주행 영상**: 위 2D `/map` 비교에 대응하는 Phase 4 단독 3D 영상(Gazebo+YOLO26n+RViz2, `docs/images/evidence_v4/phase4_real_trial10_e2e_3d.gif`)과 키프레임 3장은 [§3.5](#35-phase-4-3d-e2e-시맨틱-증빙-및-3d2d-쇼케이스-gif)에 있다.

> 📌 **15대 시나리오 150-Trial 4자 전수 비교표**(`Baseline` · `Phase 2-B` · `Phase 3` · `Phase 4 (Sim)`)는 [§3.1](#31-phase-4-sim-150-trial-전수-벤치마크-4자-종합-집계표--15대-시나리오별-세부-비교표)에 있다.

---

### 4.3 Phase 3 · Phase 2-B 상세 검증 아카이브

<details>
<summary><strong>Phase 3 병목 진단 · Non-Regression 증빙 펼쳐보기</strong></summary>

#### (1) 핵심 병목 진단 (Known Bottlenecks)
1. **비퇴행 실증**: Option 2는 Phase 2-B 신경망(백본)을 고정하고, `Ch1=Ch2=0`일 때 보정값(잔차)과 안전 쉴드가 0이 되게 했다(`max_abs_diff = 0.0`). 그 결과 Phase 2-B Strict(`96/150 = 64.0%`)와 정확히 같은 Strict Pass를 기록했다. 시나리오별 작은 차이는 Gazebo 물리 엔진의 비결정성 때문이다.
2. **도착률(`93.3%-94.0%`)과 Strict Pass(`64.0%`)의 차이**:
   - Option 2의 실패 54건 중 미도착은 9건뿐이다. **나머지 45건은 기지에 도착(`<= 25 cm`)했지만 복귀 중 스침 충돌**로 판정됐다.
   - 충돌 54건 중 **53건이 `lidar_collision`(`scan_all_min <= 0.121 m`가 4스텝 이상)**이다(`debris_collision`은 8건).
   - 주원인은 좁은 문틀이나 코너를 지날 때 옆이나 대각선으로 스치는 것이다.
3. **근접 구간에서 RL 비중이 0으로 수렴**: 아주 가까운 구간에서는 RL 가중치가 0이 되어 제어가 공통 로컬 플래너에 넘어간다.
   - `compute_rl_blend_weight`는 다음 중 하나면 목표 가중치를 `0.0`으로 만든다: `used_tight_pass == True`, `front_min < 0.28 m`, `side_clearance < 0.62 m`, `min_side < 0.19 m`.
   - `front_min < 0.24 m` 또는 `min_side < 0.17 m`이면 즉시 `alpha_rl = 0.0`으로 막고 제어를 `local_grid_planner.py`에 맡긴다. 그래서 근접 성능은 공통 로컬 플래너의 한계(`tight_radius_m = min(inflation, 0.058 m)`)에 묶인다.
4. **가로지르는 동적 장애물 회피 부재**: `DYNAMIC_HOLD`(1.2초 정지)는 정면에서 빠르게 다가오는 장애물에만 반응한다. 그래서 옆에서 가로지르는 장애물은 피하지 못했다: `dynamic_crossfire_alley`(양 모델 `0/10`), `dynamic_gauntlet`(`2/10`, `4/10`).

#### (2) Non-Regression `dynamic_gauntlet #01` 주행 증빙

| `[GIF]` `dynamic_gauntlet #01` 단독 3D 녹화 런 (`49.7s`, 오차 `8.0cm`, 원시 JSON 미보존) | `[PNG]` 장애물 조우 (`encounter`) | `[PNG]` 기지 복귀 완주 (`outcome`) |
| :---: | :---: | :---: |
| <img src="docs/images/evidence/phase3_nonreg_dynamic_gauntlet_t01.gif" width="100%" alt="[GIF] Phase 3 Dynamic Gauntlet"> | <img src="docs/images/evidence/phase3_nonreg_dynamic_gauntlet_t01_encounter.png" width="100%" alt="[PNG] Phase 3 Dynamic Gauntlet Encounter"> | <img src="docs/images/evidence/phase3_nonreg_dynamic_gauntlet_t01_outcome.png" width="100%" alt="[PNG] Phase 3 Dynamic Gauntlet Outcome"> |

</details>

<details>
<summary><strong>Phase 3 기술 상세 (1): 단안 RGB-2D LiDAR 시맨틱 SLAM & 통신 단절 캐시 펼쳐보기</strong></summary>

> 📄 **상세 설계 및 트러블슈팅**: [`docs/차세대_고도화_시맨틱_SLAM_및_RL_재학습_계획.md`](docs/차세대_고도화_시맨틱_SLAM_및_RL_재학습_계획.md) · [트러블슈팅 백서 #42](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#420-42-phase-3-2d-lidar-단안-rgb-투영-시맨틱-slam-e2e-및-3채널-context-rl-회피-정책-통합-검증)

#### (1) 단안 RGB-2D LiDAR 투영 퓨전 & 통신 단절 캐시

- **선행 논문 수식 3 오타 정정 & 270° CCW 역변환** ([`semantic_mapper_core.py`](src/disaster_recovery/disaster_recovery/semantic_mapper_core.py)):
  - 참고한 2D 시맨틱 SLAM 연구[^lee2025]의 수식 (3)에 있는 `X · f_y` 오타를 `Y · f_y` ($`v = (Y \cdot f_y) / Z + c_y`$)로 바로잡았다.
  - 실차 카메라가 시계방향으로 90° 돌아간 채 달려 있어, 영상 좌표를 270° 반시계(CCW)로 되돌리는 변환(`unrotate_point`, `unrotate_bbox_xyxy`)을 맞췄다.
- **전경 클러스터링(`+0.25 m`) & 영구 아티팩트 저장** ([`semantic_map_node.py`](src/disaster_recovery/disaster_recovery/semantic_map_node.py)):
  - 물체 상자(바운딩 박스)의 가로 가운데 70% 안에 들어오는 LaserScan 점만 쓴다. 그중 가장 가까운 점에서 0.25 m 이내($`Z \le \min(Z) + 0.25\,\text{m}`$)인 앞쪽 점 무리의 중앙값을 물체 거리로 삼는다. 뒤쪽 벽을 물체로 잘못 잡지 않기 위해서다.
  - `/semantic_map/save_map`을 호출하면 `raw_map.png`, `raw_map.yaml`, `semantic_objects.json`, `semantic_map_overlay.png`를 한 번에(원자적으로) 저장한다.
- **통신 단절 캐시 동작 및 intrinsics 스케일링**:
  - 탐사(Outbound) 중에는 Host PC의 `YOLO26n` + `semantic_map_node`가 `/semantic_map/cached_objects`로 로봇의 `SemanticObjectCache`에 실시간 백업한다. 그래서 통신이 끊긴 뒤에도 조난자(`r=0.55 m`), 저상 장애물(`Ch1`), 가스(`Ch2`)의 좌표가 남는다.
  - 복귀 중 새로 만난 유독가스는 로봇의 MQ-2(`/gas/level`)가 감지하고, [`recovery_controller.py`](src/disaster_recovery/disaster_recovery/recovery_controller.py)의 `cb_gas()`가 즉시 추가한다.
  - `semantic_map_node.py`와 `semantic_mapper_core.py`는 잘못된 `camera_info`(초점거리가 0 이하이거나 NaN·Inf가 있는 K 행렬)를 무시한다. 해상도가 다르면 intrinsics를 비례해 자동으로 맞춘다(`CameraIntrinsics.scaled`, `vertical_margin_px` 비례 보정).

아래 그림은 통신이 연결된 동안과 끊긴 뒤에 로봇과 Host PC가 주고받는 내용을 시간 순서로 보여 준다.

```mermaid
sequenceDiagram
    participant Robot as RPi 4 (recovery_controller)
    participant Host as Host PC (YOLO26n + semantic_map_node)
    Note over Robot,Host: 1단계: 통신 연결 중 (탐사 · Outbound)
    Robot->>Host: /camera/image_raw + /scan + /odom
    Host->>Host: YOLO26n person/chair 탐지 + /map 좌표 스탬핑
    Host-->>Robot: /semantic_map/cached_objects (온보드 사전 백업 동기화)
    Note over Robot,Host: 2단계: 통신 단절 발생 (Blackout · Return)
    Host--xRobot: Heartbeat & YOLO26n 링크 중단 (신규 YOLO 탐지 불가)
    Robot->>Robot: SemanticObjectCache 영속 유지 + 온보드 MQ-2(/gas/level) 실시간 추가
    Robot->>Robot: Option 2 3-Ch Context-RL ONNX (0.12ms)로 캐싱된 조난자·저상·가스 우회 복귀
```

| `[GIF]` 3패널 E2E 시맨틱 SLAM (Gazebo 3D + YOLO26n + RViz2 `/map` · `DRIVING → COMM LOST → RECOVERY → COMPLETE`) |
| :---: |
| <img src="docs/images/evidence/phase3_semantic_slam_e2e.gif" width="72%" alt="[GIF] Phase 3 Semantic SLAM E2E"> |

| `[PNG]` E2E 3패널 단절 직후 스냅샷 (`COMM LOST` · 온보드 캐시 활성; 우하단 HUD는 시나리오 GT 좌표 `GAS (2.75, -0.45)`·`chair` 2건, RViz2는 런타임 매핑 좌표) | `[PNG]` 2D `/map` 런타임 시맨틱 좌표 영구 오버레이 (`/semantic_map/save_map`, `GAS (2.51, 0.57)`) |
| :---: | :---: |
| <img src="docs/images/evidence/phase3_semantic_slam_live.png" width="100%" alt="[PNG] Phase 3 Semantic SLAM Live"> | <img src="docs/images/evidence/phase3_gazebo_semantic_map_overlay.png" width="100%" alt="[PNG] Phase 3 Semantic Map Overlay"> |

> **Gazebo 3D 색상 범례**:
> - **분홍 사각/원반** = 저상 장애물(`h=0.095 m`, 2D LiDAR가 못 보는 높이)
> - **노란 원반** = 유독가스 구역(`r=0.55 m`)
> - **하늘색 링/리본** = Base Camp `(0,0)` & 탐색 경로
> - **파란 부채꼴** = 2D LiDAR 스캔 평면(`z=0.171 m`)
> - **서 있는 사람** = 조난자(`person`)

</details>

<details>
<summary><strong>Phase 3 기술 상세 (2): Option 2 이중 게이트 세부 수식 · V100 학습 검증 · 3D 진화 GIF 펼쳐보기</strong></summary>

#### (2) 비퇴행 설계: Option 1 vs Option 2 및 이중 게이트 수식

새 입력 채널(위험물)을 더하면서도, 위험물이 없을 때는 이전 버전과 똑같이 동작하게 하는 두 가지 방법을 비교했다.

| 비교 항목 | Option 1: Hard Channel Gating<br>(Dual-ONNX 조건부 스위칭) | Option 2: Frozen Backbone + Zero-Gated Residual + 후단 Safety Shield (**채택**) |
| :--- | :--- | :--- |
| **구조** | 제어기가 매 스텝 `Ch1/Ch2`가 켜졌는지 보고 1-Ch ONNX와 3-Ch ONNX를 번갈아 부른다. | ONNX 하나 안에 세 부분을 직렬로 묶었다: 고정한 Phase 2-B 1-Ch 백본 + Pre-Tanh 잔차 어댑터 + 후단 25-ray `SemanticCorridorSafetyHead` (`--arch frozen_residual`, `12×12×3 + 544 = 976`차원) |
| **비시맨틱 구간 (`Ch1=Ch2=0`)** | 1-Ch ONNX를 직접 부른다 (`max_abs_diff = 0.0`). | $`g_{\text{res}} = g_{\text{safe}} = 0`$이 되어 잔차, 쉴드, 시맨틱 기울기가 모두 사라진다 (`non_regression_max_abs_diff = 0.0`). |
| **경계 연속성 / 배포** | 1.8×1.8 m 패치 경계에서 모델이 갑자기 바뀐다 / ONNX 2개를 관리해야 한다. | ONNX 내부의 `pre-tanh` 연속 램프로 부드럽게 바뀐다 + ONNX 하나(`415.0 KB`, `0.121-0.124 ms`)로 기존 파일과 바로 교체(드롭인)할 수 있다. |
| **결정** | ❌ 기각 | ✅ 채택 |

교사 모델 Teacher(`FrozenBackboneSemanticTeacher`)와 배포용 ONNX 학생 모델 Student(`FrozenBackboneSemanticStudent`)는 같은 구조를 쓴다. 둘 다 `atanh` 왕복 변환 없이 같은 `pre-tanh` 잔차 합성과 후단 Safety Shield를 쓴다 ([`train_phase2_v100.py`](scripts/host/train_phase2_v100.py)).

아래 식의 뜻: 기존 Phase 2-B 출력 $`z_{\text{P2B}}`$에 위험물 보정값 $`\Delta_{\text{sem}}`$을 게이트 $`g_{\text{res}}`$만큼 더한 뒤 행동 후보를 만들고, 안전 쉴드 $`\mathcal{S}_{\text{safe}}`$가 게이트 $`g_{\text{safe}}`$만큼 고친다.

> $`\displaystyle a_{\text{cand}} = \mathrm{scale}\Bigl(\tanh\bigl(z_{\text{P2B}}(s_{\text{1ch}}) + g_{\text{res}} \cdot \Delta_{\text{sem}}(s_{\text{sem}})\bigr)\Bigr), \qquad a_{\text{final}} = \mathcal{S}_{\text{safe}}\bigl(s,\, a_{\text{cand}},\, g_{\text{safe}}\bigr)`$

- **잔차 게이트** ($`g_{\text{res}}`$): 로봇 주변 12×12 패치에서 `Ch1`, `Ch2` 값의 최대 절댓값(무한 노름 피크) 중 큰 쪽을 기준으로 0에서 1 사이 값을 만든다.

> $`\displaystyle g_{\text{res}} = \mathrm{clamp}\left(\frac{\max\bigl(\lVert Ch_1 \rVert_\infty,\, \lVert Ch_2 \rVert_\infty\bigr) - 10^{-4}}{0.04},\; 0,\; 1\right)`$

- **안전 쉴드 게이트** ($`g_{\text{safe}}`$): 앞쪽 25개 광선 통로에 투영한 위험물 비용 $`c_{\text{sem}}`$을 기준으로 한다. $`\gamma_{\text{gate}}`$는 영속 버퍼 `scale_gate`이며 ONNX 안에서는 상수 `1.0`이다.

> $`\displaystyle g_{\text{safe}} = \mathrm{clamp}\left(\frac{\max(c_{\text{sem}}) - 0.08}{0.14},\; 0,\; 1\right) \cdot \gamma_{\text{gate}}`$

- **비시맨틱 항등 보존 조건**: $`Ch_1 = Ch_2 = 0 \implies c_{\text{sem}} = 0`$이므로 $`g_{\text{res}} = 0`$, $`g_{\text{safe}} = 0`$이 된다. 그리고 $`\mathcal{S}_{\text{safe}}(s,\, a_{\text{cand}},\, 0) = a_{\text{cand}}`$(게이트가 0이면 쉴드가 아무것도 바꾸지 않음)이므로, 출력이 Phase 2-B 1-Ch 출력과 수치적으로 완전히 같다(`max_abs_diff = 0.0`).

#### (3) Option 2 V100 Dual-Track 학습 및 ONNX 검증 (`TEST_SEEDS = 20000..20119`)

[`train_phase2_v100.py`](scripts/host/train_phase2_v100.py)로 Tesla V100 32GB에서 두 트랙(Dual-Track)을 학습하고 증류했다. 트랙마다 3시드 × `3.54M` = `10.62M` steps/track이다.
- 검증용 `VAL_SEEDS(10000..10119)`와 시험용 `TEST_SEEDS(20000..20119)`를 따로 나눠 평가했다. 요약: [`phase3_option2_training_summary.json`](benchmark_results/phase3_option2_training_summary.json).

표의 용어: SR은 성공률, CF는 무충돌률이다. Base-6은 위험물이 없는 기본 환경 6종, Sem-2는 위험물이 있는 환경 2종(저상 장애물·가스)에서의 성공률이다. Fallback SR은 위험물 채널(`Ch1`·`Ch2`)을 모두 끈 상태로 시험한 성공률이다.

| 트랙 (ONNX 모델) | 크기 / 아키텍처<br>(`Ch1=Ch2=0 max_abs_diff`) | Unseen SR<br>(Base-6 SR) | Fallback SR<br>(Sem-2 SR) | Low-Obs CF | Gas-Free /<br>Corridor | CPU 지연<br>(mean / p95) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **`sim`** ([onnx](src/disaster_recovery/config/sim_policy_student_semantic_v3.onnx)) | `415.0 KB` / `frozen_residual`<br>비퇴행 **0.0** | 94.2%<br>(97.8%) | 98.3%<br>(83.3%) | 86.7% | **66.7%** / 80.0% | `0.121 ms`<br>`0.128 ms` |
| **`real_tb3`** ([onnx](src/disaster_recovery/config/real_tb3_policy_student_semantic_v3.onnx)) | `415.0 KB` / `frozen_residual`<br>비퇴행 **0.0** | 94.2%<br>(95.6%) | 93.3%<br>(**90.0%**) | **93.3%** | **73.3%** / 86.7% | `0.124 ms`<br>`0.135 ms` |

> [!NOTE]
> `VAL_SEEDS(10000..10119)` 검증 결과: `sim` Unseen `95.0%` (`Base-6 97.8%`, `Low-Obs CF 93.3%`, `Gas-Free 66.7%`), `real_tb3` Unseen `95.0%` (`Base-6 98.9%`, `Low-Obs CF 93.3%`, `Gas-Free 66.7%`).<br>
> 학습 환경과 별개인 물리 시뮬레이터(Gazebo)에서도 잘 동작하는지(일반화)는 최신 개선 `out_wps` 하네스로 확인했다: [§3.4](#34-시맨틱-10-trial-4-모드-통합-비교-동일-개선-out_wps-하네스) Gazebo `ab10`(`10/10` 엄격 무위험 · `38.26 s`), [§4.2](#42-semantic-rescue-6단계-동일-맵-비교) `comp5`(`37.4 s` PASS).

| `[PNG]` Option 2 V100 `sim` 트랙 학습 곡선 | `[PNG]` Option 2 V100 `real_tb3` 트랙 학습 곡선 | `[PNG]` Option 2 Final Student 3D Rollout (`PASS`) |
| :---: | :---: | :---: |
| <img src="docs/images/evidence_v4/phase3_learning_curves_sim.png" width="100%" alt="[PNG] Option 2 Sim Learning Curves"> | <img src="docs/images/evidence_v4/phase3_learning_curves_real_tb3.png" width="100%" alt="[PNG] Option 2 Real TB3 Learning Curves"> | <img src="docs/images/evidence_v4/phase3_sim_final_student.png" width="100%" alt="[PNG] Option 2 Final Student Rollout"> |

| `[GIF]` Early (`upd=0`, `LOW-OBS HIT (x6)`, `159 steps`) | `[GIF]` Mid (`upd=24 Teacher`, `PASS`, `213 steps`) | `[GIF]` Final Student ONNX (`Option 2`, `PASS`, `210 steps`) |
| :---: | :---: | :---: |
| <img src="docs/images/evidence_v4/phase3_sim_early_evo.gif" width="100%" alt="[GIF] Phase 3 Early Rollout Seed 10118"> | <img src="docs/images/evidence_v4/phase3_sim_mid_evo.gif" width="100%" alt="[GIF] Phase 3 Mid Rollout Seed 10118"> | <img src="docs/images/evidence_v4/phase3_sim_final_student_evo.gif" width="100%" alt="[GIF] Phase 3 Final Student Rollout Seed 10118"> |

</details>

<details>
<summary><strong>극한 3대 시나리오 5단계 비교 GIF · Phase 2-B 3D Dual-View 및 초기 학습 곡선 아카이브 펼쳐보기</strong></summary>

같은 시드 조건에서 세 가지 극한 시나리오를 Phase 3 시점의 5단계로 비교한 영상과, Phase 2-B 자료 모음이다.
- 시나리오: 연막 LiDAR 오염(`smoke_lidar_corruption`), 가로지르는 이동 기둥(`dynamic_crossfire_alley`), U자 함정(`u_pocket_trap`)
- Phase 4 3D 통일 HUD 쇼케이스 GIF는 [§3.5](#35-phase-4-3d-e2e-시맨틱-증빙-및-3d2d-쇼케이스-gif)에 있다.

| `[GIF]` `#12 smoke_lidar_corruption` (Seed 2127) | `[GIF]` `#5 dynamic_crossfire_alley` (Seed 2127) | `[GIF]` `#15 u_pocket_trap` (Seed 3036) |
| :---: | :---: | :---: |
| <img src="docs/images/evidence/comp5_smoke_lidar_corruption.gif" width="100%" alt="[GIF] 5-Way smoke_lidar_corruption"> | <img src="docs/images/evidence/comp5_dynamic_crossfire_alley.gif" width="100%" alt="[GIF] 5-Way dynamic_crossfire_alley"> | <img src="docs/images/evidence/comp5_u_pocket_trap.gif" width="100%" alt="[GIF] 5-Way u_pocket_trap"> |

| `[GIF]` `dynamic_crossfire_alley` 3D Dual-View (Phase 2-B) | `[GIF]` `smoke_lidar_corruption` 3D Dual-View (Phase 2-B) | `[PNG]` Phase 2-B V100 학습 곡선 (`39.81M` steps/track, 90-seed holdout) |
| :---: | :---: | :---: |
| <img src="docs/images/evidence/p2b_dynamic_crossfire_alley.gif" width="100%" alt="[GIF] 3D dynamic_crossfire_alley"> | <img src="docs/images/evidence/p2b_smoke_lidar_corruption.gif" width="100%" alt="[GIF] 3D smoke_lidar_corruption"> | <img src="docs/images/evidence/phase2b_learning_curves_sim.png" width="100%" alt="[PNG] Phase 2-B Learning Curves"> |

- 아카이브 문서: [초기 15회 분석](docs/붕괴건물_15회_자율복귀_벤치마크_분석보고서.md) · [원리 해설](docs/재난환경_자율복귀_알고리즘_원리_해설_및_보고서.md) · [Phase 2-B 요약](docs/phase2b_comparison_summary.txt) · [`benchmark_results/`](benchmark_results/)

</details>

---

## 5. 빠른 시작 (설치 · 시뮬레이션 · Phase 4 벤치마크 재현 · 테스트)

### 5.1 Phase 4 벤치마크 및 3D 증빙 재현

아래 명령은 Host PC에서 실행한다. 각 줄 위의 주석이 무엇을 재현하는지 설명한다.
- `ab_disaster_benchmark.py`: 동적·강건성 맵에서 엄격 무충돌 벤치마크를 돌린다. `phase4`는 Sim v4.4 모델, `phase4_real`은 Real TB3 v3 모델이며, CBF와 IMM은 자동으로 켜진다.
- `run_phase4_semantic_benchmark.py`: 위험물이 있는 시맨틱 맵 10회 벤치마크를 돌린다.
- `record_phase4_semantic_3d.py`: 화면 없이(VirtualGL / Xvfb) 3D 증빙 영상을 녹화한다.

```bash
# Phase 4 동적·강건성 엄격 무충돌 벤치마크 (phase4 = Sim v4.4 / phase4_real = Real TB3 v3, CBF+IMM 자동 활성)
python3 scripts/host/ab_disaster_benchmark.py --scenario dynamic_crossfire_alley --trials 10 \
  --proposed-strategy phase4
python3 scripts/host/ab_disaster_benchmark.py --scenario dynamic_gauntlet --trials 10 \
  --proposed-strategy phase4_real

# Phase 4 시맨틱 10-Trial 공정 벤치마크 (Phase 4 모드 enable_semantic_astar_cost:=true, Phase 2-B/3 비교 로그는 기본값 false로 실행됨)
python3 scripts/host/run_phase4_semantic_benchmark.py --modes phase4_sim,phase4_real --trials 10

# Phase 4 시맨틱 3D E2E 증빙 녹화 (Trial #10, VirtualGL / Xvfb)
python3 scripts/host/record_phase4_semantic_3d.py --display :98 --rtf 2.0
```

<details>
<summary><strong>Phase 3 비퇴행 · 시맨틱 스위트 재현 명령어 펼쳐보기</strong></summary>

```bash
# Phase 3 15대 재난 시나리오 비퇴행 엄격 무충돌 벤치마크
python3 scripts/host/ab_disaster_benchmark.py --scenario collapsed --trials 10 \
  --proposed-strategy proposed_rl \
  --context-rl-onnx src/disaster_recovery/config/sim_policy_student_semantic_v3.onnx

# Phase 3 시맨틱 구조·회피 10-Trial A/B & 3패널 E2E /map+YOLO+좌표 녹화
python3 scripts/host/run_phase3_semantic_suite.py --mode check-yolo
python3 scripts/host/run_phase3_semantic_suite.py --mode ab10 --trials 10
python3 scripts/host/run_phase3_semantic_suite.py --mode record-e2e
python3 scripts/host/run_phase3_semantic_suite.py --mode record-ab
```

</details>

### 5.2 통합 웹 관제 대시보드 (`web_telemetry_node`) · 시뮬레이션 (`sim.py`) · 원터치 실행 (`start.py`)

실행 방법은 세 가지다.
- 웹 관제 대시보드: 명령 하나로 관제 화면과 필요한 프로그램을 함께 띄운다.
- `sim.py`: Gazebo 시뮬레이터에서 직접 조작해 본다. 옵션으로 맵과 표시 방식을 고른다.
- `start.py` / `stop.py`: 실제 로봇과 Host PC 쪽 프로그램을 한 번에 켜고 끈다.

```bash
# 통합 웹 관제 대시보드 (단일 명령으로 host_station + Cartographer 자동 기동 → http://localhost:8080)
ros2 run disaster_recovery web_telemetry_node

# Gazebo 인터랙티브 시뮬레이션
python3 scripts/host/sim.py                # 기본값: 지진 붕괴 건물 재난 맵 (--collapsed)
python3 scripts/host/sim.py --tunnel       # 지하 터널 (--house / --maze / --world world 가능)
python3 scripts/host/sim.py --yolo         # 가상 카메라(/camera/image_raw, rotation_angle:=0) + YOLO26n + semantic_map_node
python3 scripts/host/sim.py --headless     # gzclient 없이 물리 서버만 구동 (--no-slam / --no-teleop / --software / --stop)

# 실차 원터치 통합 실행 (Host PC: RPi 4 원격 브링업 + Host AI + SLAM + WASD 텔레옵)
python3 scripts/host/start.py              # 옵션: --sim / --tmux / --host-only / --no-cartographer / --status
python3 scripts/host/stop.py               # 전체 종료
```

- **통합 웹 관제 대시보드 (`http://localhost:8080`)**: [`web_telemetry_node.py`](src/disaster_recovery/disaster_recovery/web_telemetry_node.py)와 [`phase4_telemetry_hud.html`](src/disaster_recovery/web/phase4_telemetry_hud.html)로 만든 하나의 관제 화면이다. 기능은 다음과 같다.
  - 자동 기동: 실행하면 아직 켜지지 않은 `host_station.launch.py`와 `turtlebot3_cartographer`를 자동으로 켠다(`auto_launch_stack:=true`, `auto_launch_cartographer:=true`).
  - 지도와 로봇: Cartographer SLAM이 만든 점유 격자 지도(`/map`) 위에 TB3 URDF 모델(`/robot_description`)을 위에서 내려다본 모습으로 그린다. 브라우저로는 10 Hz SSE(`/api/events`)와 `/api/map.png`로 보낸다.
  - 영상과 경보: YOLO26n 인식 결과 영상(`/detection/image`)을 실시간 MJPEG 스트림(`/video/yolo`, 최대 15 FPS)으로 보여 주고, 생존자·음성 경보 배너를 띄운다.
  - 수동 조종: 누르고 있는 동안만 움직이는 방향 버튼(Hold-to-Move D-Pad)이다. `WASD` / 방향키로 움직이고 `Space`로 멈추며, 명령은 `/cmd_vel_remote`로 간다. 입력이 0.20 s 끊기면 자동으로 멈춘다(dead-man 워치독).
  - 통신 단절 시험: `H` 키나 전용 킬스위치로 연결 신호를 끊는다(`/host/enable_heartbeat`). 3.0 s 뒤 로봇이 자율 복귀를 시작한다.
  - 오프라인 데모 모드: 로봇 없이 3종 시나리오(동적 교차 통로 / 가스 누출 복도 / ArUco 도킹)를 재생한다.
- **시뮬레이션 텔레옵 키**:
  - `W`/`A`/`S`/`D`: 이동, `Space`: 정지, `Q`: 종료
  - `H`: Heartbeat 중단 → 3초 후 자율 복귀, `R`: Heartbeat 복구
  - `O`: 경로 위에 무작위 붕괴 암석(`disaster_debris`) 3-6개를 떨어뜨리거나 치운다(토글).
- 그래픽 가속 설정:
  - WSL2(WSLg)에서 `sim.py`는 `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA`로 D3D12 GPU 가속을 쓴다. `--software`를 주면 소프트웨어 렌더러 `llvmpipe`를 강제한다.
  - Docker/Xvfb에서 화면 없이(헤드리스) 녹화할 때는 `unset QT_QPA_PLATFORM_PLUGIN_PATH QT_PLUGIN_PATH`와 `vglrun -d egl`로 V100 EGL 가속을 쓴다.

<details>
<summary><strong>설치 · 빌드 · 단계별 수동 실행 및 <code>host_station.launch.py</code> 인자 펼쳐보기</strong></summary>

#### 1) 공통 환경 (`~/.bashrc` — Host PC · RPi 4)

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export TURTLEBOT3_MODEL=burger
export LDS_MODEL=LDS-01          # RPi 4
```

#### 2) Host PC (WSL2) 및 RPi 4 패키지 설치 · 빌드

`C:\Users\<user>\.wslconfig`:
```ini
[wsl2]
networkingMode=mirrored
dnsTunneling=true
firewall=true
autoProxy=true
```

```bash
# Host PC (WSL2: wsl --shutdown 후 재진입, Linux용 NVIDIA 드라이버 별도 설치 금지)
sudo apt install -y ros-humble-desktop ros-humble-cv-bridge \
                    ros-humble-teleop-twist-keyboard ros-humble-camera-calibration \
                    ros-humble-turtlebot3-cartographer ros-humble-turtlebot3-gazebo
pip3 install torch torchvision --index-url https://download.pytorch.org/whl/cu121
pip3 install ultralytics faster-whisper
pip3 install "numpy==1.26.4" "opencv-python==4.10.0.84"     # cv_bridge(NumPy 1.x) 호환 고정
python3 -c "import torch; print(torch.cuda.is_available())"   # True 확인

# RPi 4
sudo apt install -y ros-humble-v4l2-camera ros-humble-cv-bridge python3-opencv \
                    ros-humble-image-transport-plugins \
                    python3-smbus i2c-tools alsa-utils
sudo usermod -aG i2c,audio $USER   # 재로그인 필요
arecord -l                          # card 1: AB13X USB Audio 확인

# 빌드 (Host PC · RPi 4 공통)
mkdir -p ~/disaster_recovery_ws && cd ~/disaster_recovery_ws
git clone https://github.com/rjw136-lab/disaster_recovery_ws.git .
colcon build --symlink-install --packages-select disaster_recovery
source install/setup.bash
```

> - `yolo26n.pt`는 저장소에 없다. 처음 실행할 때 Ultralytics가 자동으로 내려받는다.
> - NumPy 2.x를 설치하면 `cv_bridge` import가 실패한다. 그래서 위의 버전 고정을 유지한다.

#### 3) 단계별 수동 실행 및 상태 모니터링

`start.py`를 쓰지 않고 하나씩 켤 때의 순서다. 1–3은 로봇(RPi 4), 4–6은 Host PC에서 실행한다.

| # | 기기 | 명령 |
| :-: | :--- | :--- |
| 1 | RPi 4 | `ros2 launch turtlebot3_bringup robot.launch.py` (또는 `bash scripts/rpi/start_all.sh` / `python3 scripts/rpi/start.py`) |
| 2 | RPi 4 | `ros2 run camera_ros camera_node --ros-args -p width:=640 -p height:=480 -p format:=BGR888 -p sensor_mode:=1640:1232 -p FrameDurationLimits:="[66666, 66666]" -p jpeg_quality:=70 -r /camera/image_raw/compressed:=/robot_local/camera/image_raw/compressed -p camera_info_url:=file://<ws>/src/disaster_recovery/config/imx219_640x480_fullfov.yaml` (또는 `bash scripts/rpi/start_camera.sh`가 경로 탐색·`stream_gate_node` 확인을 함께 처리) |
| 3 | RPi 4 | `ros2 launch disaster_recovery robot_onboard_real.launch.py` (또는 기본 `robot_onboard.launch.py`. 두 launch 모두 `audio_capture_node`와 `stream_gate_node`를 함께 띄운다. 단독 실행 시 `ros2 run disaster_recovery stream_gate_node`) |
| 4 | Host | `ros2 run disaster_recovery web_telemetry_node` (단일 통합 관제 HUD) 또는 `ros2 launch disaster_recovery host_station.launch.py` (`use_rviz:=true` / `use_web_hud:=true`) |
| 5 | Host | `python3 scripts/host/wasd_teleop.py topic:=/cmd_vel_remote` (또는 `teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_remote`) |
| 6 | Host | `ros2 launch turtlebot3_cartographer cartographer.launch.py use_rviz:=false` + `ros2 run rviz2 rviz2 -d src/disaster_recovery/config/disaster_cartographer.rviz` |

> ⚠ 텔레옵(원격 조종) 명령은 반드시 `/cmd_vel_remote`로 리매핑한다. `/cmd_vel`로 직접 보내면 워치독이 원격 명령을 막지 못한다.
> ⚠ Host PC에서는 `/robot_local/*` 토픽을 구독하지 않는다(`ros2 topic echo`, `ros2 topic hz`, RViz 포함). Host에서 구독하면 DDS가 해당 스트림을 Wi-Fi로 보내 `stream_gate_node`를 우회한다.

```bash
ros2 topic echo /recovery/status
ros2 topic echo /stream_gate/status
ros2 topic echo /disaster/victim_alert
ros2 topic echo /disaster/audio_alert
```

#### 4) `host_station.launch.py` 주요 인자

| 인자 | 기본값 | 설명 |
| :--- | :-: | :--- |
| `yolo_model_path` | `yolo26n.pt` | YOLO 가중치 경로/이름 |
| `image_topic` / `use_compressed` | `/camera/image_raw/compressed` / `true` | 카메라 토픽 및 압축 이미지 구독 (Wi-Fi 대역폭 절약) |
| `rotation_angle` / `show_window` | `270` / `true` | 영상 회전 (0/90/180/270) / OpenCV 탐지 창 표시 |
| `heartbeat_rate_hz` | `10.0` | Heartbeat 발행 주기 |
| `confidence_threshold` / `person_conf_threshold` | `0.40` / `0.55` | YOLO 추론 임계값 / 조난자 알림 임계값 |
| `only_person_detection` / `min_consecutive_detections` | `false` / `2` | COCO person 단독 추론 여부 (노드 단독 기본 `True`) / 연속 탐지 프레임 수 |
| `cuda_device` | `0` | GPU 번호 (`host_ai_pipeline` 내부 `yolo_max_fps` 기본 `15.0`) |
| `whisper_model_size` / `whisper_device` / `whisper_compute_type` | `base` / `cuda` / `int8` | Faster-Whisper 모델·디바이스(실패 시 `cpu` 자동 폴백)·양자화 |
| `use_rviz` | `false` | `disaster_station.rviz`로 RViz2 동시 실행 |
| `use_web_hud` / `web_hud_port` | `false` / `8080` | 통합 웹 관제 대시보드(`web_telemetry_node`) 동시 실행 및 HTTP 포트 |

</details>

### 5.3 단위 테스트 (핵심 20스위트 `394/395 passed` / 전체 35스위트 `575/578 passed`)

단위 테스트는 각 기능이 정해진 입력에 정해진 결과를 내는지 자동으로 확인하는 코드다. 아래 명령으로 실행한다.
- 첫 번째 명령: 실행 중 안전과 실주행 회귀에 직접 관련된 핵심 20개 스위트
- 두 번째 명령: 전체 35개 스위트

```bash
source /opt/ros/humble/setup.bash && source install/setup.bash
# 핵심 런타임·안전·실주행 회귀 20개 스위트 (394/395 passed; 실패 1건은 아래 표의 CBF 지연 테스트)
python3 -m pytest -p no:anyio \
  src/disaster_recovery/test/test_ads1115_mq2.py \
  src/disaster_recovery/test/test_cbf_safety_shield.py \
  src/disaster_recovery/test/test_dynamic_tracker.py \
  src/disaster_recovery/test/test_dynamic_tracker_ch3_cache.py \
  src/disaster_recovery/test/test_hybrid_recovery.py \
  src/disaster_recovery/test/test_lateral_stall_fixes.py \
  src/disaster_recovery/test/test_lidar_despike.py \
  src/disaster_recovery/test/test_local_grid_planner.py \
  src/disaster_recovery/test/test_nonfinite_followups_58.py \
  src/disaster_recovery/test/test_phase4_batch_regression_fixes.py \
  src/disaster_recovery/test/test_policy_inputs.py \
  src/disaster_recovery/test/test_real_field_fixes.py \
  src/disaster_recovery/test/test_recovery_controller_api.py \
  src/disaster_recovery/test/test_recovery_math.py \
  src/disaster_recovery/test/test_review_fixes_63.py \
  src/disaster_recovery/test/test_s2_api.py \
  src/disaster_recovery/test/test_s3_api.py \
  src/disaster_recovery/test/test_scan_range_validity.py \
  src/disaster_recovery/test/test_semantic_controller.py \
  src/disaster_recovery/test/test_semantic_mapper.py -q

# 전체 35개 스위트 (575/578 passed, taskset -c 10-15 기준; 세부 3건 기존 실패 사유는 아래 표 참조, 온보드 YOLO 9스위트 130/130 · 증빙 재작도 2스위트 6/6 · 스트림 게이트 1스위트 15/15 · Codex 리뷰 1스위트 7/7 포함)
python3 -m pytest -p no:anyio src/disaster_recovery/test -q
```

아래 표는 스위트별 결과와 검증 범위다. 표의 `#48` 같은 번호는 트러블슈팅 총정리의 항목 번호이고, *(신규)*는 최근 추가된 스위트다. 실패 3건(`test_cbf_safety_shield.py` 1건, `test_phase4_cvar_env.py` 1건, `test_semantic_rl_env.py` 1건)의 사유는 각 행에 적었다: 계산 시간 예산 경계에서의 변동, 환경 튜닝 뒤 바뀐 값과 옛 상한, 학습 코드의 키 변경 미동기화.

| 테스트 스위트 | 실측 결과 | 주요 검증 범위 |
| :--- | :---: | :--- |
| `test_ads1115_mq2.py` | **`8/8 PASS`** | ADS1115 I2C ADC 읽기 · MQ-2 위험도 산출 |
| `test_cbf_safety_shield.py` | `107/108 passed` | 2-Circle Soft CBF-QP · 감쇠율 계층 · `mq2_escape` 분리 · 초근접 클램프 · `_wrap_angle` 유계 반환 · NaN·inf 입력 안전 정지와 보수적 대체(`#48`) · 가스 플래그 기본값·QP 가중치 검사(`#49`) · `dt`/스캔 각도/오버플로/생성자 경계·`dynamic_max_speed_mps`·MQ-2 가스 중심 탈출·로봇 위/구역 안 타깃 배제·먼 Ch2 구역 오버플로(`#50`) · 분할 전 특성화: 측방 이탈 CPA 행·로봇 위 동적 장애물·위반 없는 탐사 호출·속도 창 역전(`#52`) (1건 실패: `test_qp_latency_under_025ms`, 구 예산 `0.25 ms` 경계 변동) |
| `test_dynamic_tracker.py` | **`17/17 PASS`** | 5 Hz/10 Hz CV+Harmonic IMM · 4.5 s 장기 예측 FDE/ADE · `_is_static_wall_fragment` 공선성 필터 · 비유한 각도·자세와 범위 밖 자세 스캔을 놓친 스캔으로 처리(`#50`) |
| `test_dynamic_tracker_ch3_cache.py` *(신규)* | **`1/1 PASS`** | 명시 시간 지평의 Ch3 외삽 캐시: 같은 시각의 두 번째 `project_ch3`가 첫 호출이 외삽한 상태를 다시 쓰는지(`#52`) |
| `test_hybrid_recovery.py` | **`13/13 PASS`** | 2D ICP · TD3 · ONNX 추론 지연 · Clearance-Gate · 실차 프로파일 (`marker_size_m=0.10`) · 각도 정규화 4종 O(1)·한 바퀴 비트 동일(`#49`·`#50`) |
| `test_lateral_stall_fixes.py` *(신규)* | **`57/57 PASS`** | 2-Circle 횡방향 특이점 스윕·수렴 · 회복 광선 래치 해제 · side-pin/진동 5 s 내 탈출 · `enforce_post_deadzone_safety`(행별 재검사) · `[PLANNER_DIAG]` 로그 · v 슬루 상자 정지 보장 · 틱 기억 만료·연속 안전 정지 초기화·제어기 NaN 자세/스캔 안전 정지(실제 트래커 포함)·Method A·`EMERGENCY_STOP`·teleop RL 워밍업 비유한 입력 가드·비유한 브레드크럼·링크 복구 시작점 차단·비유한 twist `0.0` 처리·범위 밖 자세 정지(`#47`·`#48`·`#50`) |
| `test_lidar_despike.py` *(신규)* | **`1/1 PASS`** | Phase 2-B Layer-0 LiDAR despike 필터를 손계산 스캔으로 고정: 1·2광선 스파이크를 7광선 창의 75번째 백분위수로 치환, 장애물·초근접·결측·`2.2 m` 밖 값 보존, 입력 불변, 스캔 이음매를 넘는 원형 창(`#51`) |
| `test_local_grid_planner.py` | **`40/40 PASS`** | `RollingLocalGrid` · 2D 분리형 거리 변환 · 2D A\* · 위상 지름길 · 축방향 스윕 밴드 · 시맨틱 비용맵 · 분할 전 특성화: A\* 2단계 탐색·대체 경로·시간 예산, `step` 도착·진동·탈출·전방 접촉·좁은 통과 재계획·매몰 경유점, 비용맵 드문 분기 · 격자 메모리 배치와 무관한 `update_scan` 결과(`#52`) · ESCAPE 에스컬레이션당 pop 1회 · 좁은 통로 꾸준한 저속 통과는 SIDE_PIN 아님, 멈춘 뒤·왕복은 고착(`#53`) |
| `test_nonfinite_followups_58.py` *(신규)* | **`32/32 PASS`** | PR #1(`#50`) 5차 검수 비유한·오버플로 후속: `quaternion_to_yaw` 비유한 → `nan` 및 `cb_odometry` `_pose_usable()` 연동, `cb_remote_teleop` 비유한 Twist `(0,0)` 발행·`last_cmd` 보호, `cb_gas` 범위 밖 자세 차단, proposed 가드 `_fail_safe_stop` 기억 일치, 대형 `angle_increment`(`1e37`/`1e308`) 오버플로 3모듈(트래커·CBF·`cb_scan`) 방어, `dynamic_tracker` 비유한 시각 방어, CBF Ch1·동적 곱셈 오버플로 검사(`#58`) |
| `test_phase4_batch_regression_fixes.py` | **`17/17 PASS`** | `Step A-2` 순수 관측 2분기 ICP(AST 검증) · `CrossingLaneScheduler` · Option 1 HOLD 상한 · `cb_reset_episode` |
| `test_policy_inputs.py` *(신규)* | **`12/12 PASS`** | 재생 시나리오가 닿지 않는 정책 입력 고정: 빈 스캔 구간을 가까운 이웃으로 채우기, 사라진 근접 구간의 15틱 래치, 2·5채널 패치, 잘못된 모양의 Ch3 거부, TD3 상태 벡터의 무효·빈 스캔, 무효 광선, 빈 섹터(`#54`) |
| `test_real_field_fixes.py` *(신규)* | **`9/9 PASS`** | 열린 공간 `soft_cost=5.0` 제거 · 열린 코너 A\* 기아 방지 · `ROTATE_ALIGN` 히스테리시스 · RL-A\* 조향 상쇄 가드 · `cancel_aruco_docking`·지연 완료 무시 · 비유효 `camera_info` 기각·해상도 스케일링 |
| `test_recovery_controller_api.py` *(신규)* | **`1/1 PASS`** | 모듈 분리 뒤에도 공개 클래스·함수를 `disaster_recovery.recovery_controller`에서 import할 수 있고 `__all__`에 들어 있는지(`#51`) |
| `test_recovery_math.py` *(신규)* | **`1/1 PASS`** | 스캔 방위각 일괄 정규화 `normalize_angles`가 `normalize_angle`과 원소별로 비트가 같은지: `±π` 경계·여러 바퀴·`±inf`·`nan`·`-0.0` 포함(`#51`) |
| `test_review_fixes_63.py` *(신규)* | **`35/35 PASS`** | 외부 검토 수정(`#63`): 단축 금지 시 격자 밖(`+3.6 m`·`-3.4 m`·`margin=2` 경계) `_astar_pass_a` 안전 건너뛰기 및 단축 허용 불변(P1-1), `recovery_math.scan_angles_finite_f32` 경계값 25건 및 트래커 일치·`1e37`×360 차단(P2-1), `cb_scan` `angle_increment=0.0` 다광선(2·360광선) 실패 안전 정지 및 복구·단일 광선 유지·텔레옵 중 트래커 점유 셀 0(P2-5) |
| `test_s2_api.py` *(신규)* | **`3/3 PASS`** | 수치 핫패스 3개 모듈(`cbf_safety_shield`·`dynamic_tracker`·`local_grid_planner`)의 공개 이름 import, 패키지 내 단방향 의존, 진입점 시그니처 53개 고정(`#52`) |
| `test_s3_api.py` *(신규)* | **`8/8 PASS`** | 정책 추론 2개 모듈(`rl_context_policy`·`td3_policy`)의 공개 이름 import, 패키지 내 단방향 의존, 패치 기하가 트래커와 같음, 진입점 시그니처 30개, torch 클래스 `state_dict` 키, torch를 막은 자식 프로세스의 import·ONNX 추론, `_wrap_angle`·에고 격자가 `recovery_math`·`dynamic_tracker`의 객체와 같음(`#54`) |
| `test_scan_range_validity.py` *(신규)* | **`10/10 PASS`** | LaserScan 유효 범위(REP 117): `scan_range_limits`는 유한하고 `0 <= range_min < range_max`인 범위만 인정, 제어기 `cb_scan`은 `range_max` 초과 유한값만 `+inf`로(LDS-01 결측 `0.0`·초근접·`+inf`·NaN 유지, 범위 없는 메시지는 무변경), 연기 시뮬레이션의 스파이크·결측이 범위 유무와 무관하게 같은 광선에 같은 값, 블랙박스 최솟값은 `[range_min, range_max]` 안 값만(경계 포함, 범위 없으면 기존 `0.05 m` 하한)(`#57`) |
| `test_semantic_controller.py` | **`4/4 PASS`** | 1ch/3ch/4ch ONNX 자동 판별 · 시맨틱 캐시 · 스위치 전환 |
| `test_semantic_mapper.py` | **`18/18 PASS`** | 단안-LiDAR 투영 · Eq.3 보정 · 270° CCW · Alg.1/2 마커 승격 · `CameraIntrinsics.scaled`·`vertical_margin_px` 비례 스케일링 |
| `test_phase4_cvar_env.py` | `15/16 passed` | 4-Ch CVaR 절차적 환경 (1건 실패: `test_sinusoidal_reciprocating_regime_and_ch3_plicp_dr`, 튜닝 후 `sin_env_frac=0.77` vs 구 상한 `0.75`) |
| `test_dataset_tools.py` *(온보드 YOLO)* | **`25/25 PASS`** | TB3 압축 JPEG 수집·중복 제거 · ORG 마스크 → `low_obstacle` 상자 · 장면 단위 분할 · `disaster_416` 병합 옵션 |
| `test_onboard_yolo_tools.py` *(온보드 YOLO)* | **`23/23 PASS`** | NCNN 출력 2D/3D 정규화(`3549` 앵커) · Ultralytics와 같은 레터박스 · 클래스별 NMS · 학습 하이퍼파라미터 고정 · `.param` 입출력 블롭 · 연속 프레임 발행 수 |
| `test_onboard_yolo_runtime.py` *(온보드 YOLO 3단계)* | **`5/5 PASS`** | 모델 매니페스트 검사(`imgsz` 416 · `fp32` · 클래스 · 입출력 블롭 · 비정상 타입 방어) · 스레드 환경변수 `setdefault` · `ncnn_runner` 재수출 |
| `test_onboard_yolo_geometry.py` *(온보드 YOLO 3단계)* | **`21/21 PASS`** | 지면 역투영 독립 해석해(`2.04 m` · 피치 · 요 · 롤 · 좌우 부호) · 왕복 · 지평선·거리 가드 · 하단 잘림 · `scaled→rotate_camera` 일원화 · 왜곡 경로 · 후방 점 거부 · 카메라 옆 장착 회전(`cv2.rotate`·`unrotate_point`·왜곡 포함 `projectPoints` 일치) |
| `test_onboard_yolo_tracker.py` *(온보드 YOLO 3단계)* | **`11/11 PASS`** | 중앙값→EMA 수치 · 실행별 marker_id · 클래스별 게이트 · 잘린 점 시작 버퍼 격리 및 3-hit `low_confidence` 발행 정책 고정 · TTL `5 s` 및 `live_count` · 재시작 뒤 id 비재사용 · Host와 같은 JSON |
| `test_onboard_yolo_supervisor.py` *(온보드 YOLO 3단계)* | **`9/9 PASS`** | 첫 heartbeat 전 대기 · `3.0 s` 단절 전환 · `2.0 s` 안정 복귀(침묵 미포함) · 끊겼다 붙는 링크 · 복귀 창 발행 억제(`should_publish`) · `force_active` · 온도 `76/70 °C` 히스테리시스 · 온도 파일 오류 |
| `test_onboard_yolo_node.py` *(온보드 YOLO 3단계, rclpy)* | **`19/19 PASS`** | YAML=노드 기본값(`camera_roll_deg` 포함) · BLAS env 선설정 · 미보정·모델 없음·잘못된 회전 → `DISABLED` · 워커 스레드 추론 블로킹 중 heartbeat 복귀 · 복귀 창 발행 억제 · `IDLE` 구독 해제·허위 `stale_frame` 없음 · 10회 연속 예외 `DISABLED`(조기 드롭 미초기화) · `tf`/`decode`/빈 JPEG/`header.stamp` 드롭 · 열 감속 · Ch1/Ch2+`corr_se2` `SemanticObjectCache` 계약 · 비대칭 270° CCW 회전 및 발행 |
| `test_onboard_yolo_fit.py` *(온보드 YOLO 3단계)* | **`8/8 PASS`** | 바닥 테이프로 높이·피치·요·롤 4-DOF 복원(수평 초기값 지평선 위 표시 포함) · 반 픽셀 잡음 · 왜곡+270° 회전 맞춤 · CSV 열 검사 · 3 cm 초과/근거리 표시 없음/3점 미만 실패(exit 1) · 원본 사진 표시 회전 |
| `test_onboard_yolo_replay.py` *(온보드 YOLO 3단계)* | **`9/9 PASS`** | 처리 주기 선택 · 수집 세션 구조 및 `stamp_sec=0` 시 `recv_time` 폴백 · 3번째 프레임 발행 배선 · `odom_frame`·`camera_roll_deg` 반영 · 출력 4종 · 미보정 거부 · 비대칭 270° CCW 회전 및 발행 |
| `test_plot_scenario_routes_atlas.py` *(증빙 재작도)* | **`3/3 PASS`** | 클린 3단계 아틀라스 로더의 저장소 `benchmark_results` 경로 고정·15시나리오 시드 일치 검증 및 시드·잔해 불일치 즉시 거부(`#60`) |
| `test_replot_learning_curves.py` *(증빙 재작도)* | **`3/3 PASS`** | 저장소 이력 JSON + 요약 JSON 기반 `replot_learning_curves.py` 재작도 SHA-256 일치(Phase 4 v3 `real_tb3` · v4.4 `sim`) 및 시드·지표 불일치 즉시 거부(`#60`) |
| `test_semantic_rl_env.py` | `8/9 passed` | Phase 3 3-Ch 환경 (1건 실패: `test_frozen_residual_option2_exact_phase2b_parity_and_semantic_grad`, Phase 4 `train_phase2_v100.py` `load_warm_start` 키 변경 미동기화) |
| `test_stream_gate.py` *(신규)* | **`15/15 PASS`** | Wi-Fi 송신 게이트(`stream_gate_core`·`stream_gate_node`): `not should_publish(now)` 상보성 6시나리오(`0.05 s` 간격) · 첫 Heartbeat 전 전달 · `3.0 s` 단절 차단 · Heartbeat 재수신 즉시 재개(`ACTIVE+OPEN` 분리) · `ACTIVE` 중 `0.5 s` 초과 재차단 · 카운터 · `rclpy` raw bytes 바이트 단위 일치 · 출력 QoS(카메라 `BEST_EFFORT 1` · 음성 `RELIABLE 10`) · YAML 정합(`#62`) |
| `test_codex_fixes_64.py` *(신규)* | **`7/7 PASS`** | GitHub Codex 리뷰 수정(`#64`): Roboflow SHA-256 일치만 병합+동일 그룹 누수 방지 · `--tb3-rotate-deg 270` 이미지·박스 회전 및 가로/세로 양방향 가드 · `pseudo_label_persons` 폴리곤→외접 박스 변환 · `low_obstacle` 기본 인식 · `dynamic_tracker` NaN 스탬프 상태 동결(이중 예측 제거) · `onboard_yolo_tracker` `10,000`트랙 초과 ID 비재사용 |

---

## 6. 하드웨어 구성 및 ROS 2 인터페이스

### 6.1 하드웨어 사양

<p align="center">
  <img src="docs/images/turtlebot3_3dprinted_shell.jpg" alt="TurtleBot3 Burger 3D-Printed Custom Shell" width="56%">
  <br>
  <em>▲ 3D 프린팅 맞춤형 보호 외피(Outer Shell) 및 센서 마운팅 하드웨어 구상도</em>
</p>

| 구분 | 사양 |
| :--- | :--- |
| 로봇 | TurtleBot3 Burger (OpenCR 1.0 + Raspberry Pi 4 4GB) |
| LiDAR | LDS-01 (USB2LDS) |
| 카메라 | Raspberry Pi Camera Module V2 (Sony IMX219, CSI)<br>• 구동: `camera_ros`, 센서 전체 화각(Full-FOV)을 쓰는 2×2 비닝(인접 화소 4개를 하나로 합침) 모드<br>• 설정: `sensor_mode:=1640:1232`, `640×480 @ 15 FPS`, `jpeg_quality:=70`, `camera_info_url -> imx219_640x480_fullfov.yaml`, `fx=fy=530.0 px`<br>• 장착: 90° 옆으로 달려 있어 소프트웨어에서 270° 회전 보정한다. 해상도가 바뀌면 intrinsics를 비례해 자동으로 맞춘다. |
| 가스 센서 | MQ-2 (5 V 구동) → 10k/20k 분압 → ADS1115 16-bit I2C ADC → RPi 4<br>(센서 출력 전압을 저항 두 개로 낮춘 뒤, 아날로그-디지털 변환기 ADS1115로 읽는다) |
| 마이크 | Generic AB13X USB Audio (card 1, device 0 = `plughw:1,0`, S16_LE · mono · 48 kHz) |
| Host PC (관제/로컬 시뮬) | Intel Core i7-8700 (6C/12T) / DDR4 16GB 2666MHz / NVIDIA GTX 1050 Ti 4GB / Windows 11 + WSL2 Ubuntu 22.04 / PyTorch 2.5.1 + CUDA 12.1 |
| 학습 서버 (대규모 RL) | Intel Core i9-10900X (10C/20T) / DDR4 256GB 2666MHz (Non-ECC) / NVIDIA Tesla V100-PCIE-32GB / Ubuntu 20.04.6 LTS Host + Ubuntu 22.04 Docker (ROS 2 Humble) |

### 6.2 MQ-2 + ADS1115 회로 및 Dual NIC 네트워크

- 모터 보드 OpenCR은 TurtleBot3 순정 펌웨어(모터 구동·`/odom`)를 그대로 쓴다.
- 가스 센서는 RPi 4의 I2C 버스로 읽는다.
- ADS1115에는 **반드시 3.3 V 전원을 넣는다**. RPi GPIO 핀은 5 V 입력을 견디지 못한다(5 V 비허용).
- 상세 결선·보정: [`docs/CIRCUIT_AND_CALIBRATION.md`](docs/CIRCUIT_AND_CALIBRATION.md)

아래 그림의 왼쪽은 센서 결선, 오른쪽은 네트워크 구성이다. Host PC는 네트워크 카드 두 개(Dual NIC)를 쓴다: 유선은 학교 망, USB Wi-Fi는 로봇과 연결된 사설 공유기.

```
 RPi Pin 1 (3.3V) ──── ADS1115 VDD          |  [학교 벽면 LAN] ── 유선 NIC ──┐
 RPi Pin 3 (SDA)  ──── ADS1115 SDA          |                               ├── Host PC (Win 11 + WSL2 mirrored)
 RPi Pin 5 (SCL)  ──── ADS1115 SCL          |  [사설 공유기 192.168.0.x] ── USB Wi-Fi ──┘
 RPi Pin 6 (GND)  ──┬─ ADS1115 GND, ADDR(0x48)        │
                    ├─ MQ-2 GND             |         └── Wi-Fi ── RPi 4 (TurtleBot3)
 RPi Pin 2 (5V)   ──┼─ MQ-2 VCC             |
                    │  MQ-2 AOUT ─[10kΩ]─┬─ AIN0   공통: ROS_DOMAIN_ID=0, ROS_LOCALHOST_ONLY=0
                    │                  [20kΩ]      Fast DDS 멀티캐스트 (Hyper-V UDP 허용 필요)
                    └────────────────────┘
 V_AIN0 = V_out × 20k/(10k+20k) ≤ 3.33 V (허용 3.6 V) · PGA ±4.096 V · 128 SPS · i2cdetect -y 1 → 48
```

- 학교 망 인증(고정 IP/MAC)은 유선 NIC에서 유지하고, ROS 2 통신은 사설 공유기로 분리한다.
- Tailscale + CycloneDDS 유니캐스트로도 연결할 수 있다. 하지만 지연(50-150 ms)과 지터(지연의 흔들림) 때문에 Heartbeat가 끊긴 것으로 잘못 판단될 위험이 있다. 그래서 현장 시험에는 사설 Wi-Fi 직결을 권장한다 ([`docs/WSL_NETWORK_SETUP.md`](docs/WSL_NETWORK_SETUP.md)).

### 6.3 ROS 2 토픽 · 서비스 및 주요 파라미터

<details>
<summary><strong>ROS 2 토픽 · 서비스 표 (33개) 펼쳐보기</strong></summary>

ROS 2에서 프로그램(노드)끼리는 이름 붙은 통로(토픽)로 메시지를 주고받는다. 표의 마지막 열은 메시지를 보내는 노드(발행)와 받는 노드(구독)다.

| 토픽 | 타입 | 발행 → 구독 |
| :--- | :--- | :--- |
| `/heartbeat` | `std_msgs/Header` | host_ai_pipeline → recovery_controller, stream_gate_node, onboard_yolo_ncnn_node (10 Hz) |
| `/host/enable_heartbeat` | `std_msgs/Bool` | web_telemetry_node (`H` 키/킬스위치) → host_ai_pipeline (통신 단절/복구 토글) |
| `/cmd_vel_remote` | `geometry_msgs/Twist` | teleop, web_telemetry_node (D-Pad) → recovery_controller |
| `/cmd_vel` | `geometry_msgs/Twist` | recovery_controller, aruco_docking → turtlebot3_node, web_telemetry_node |
| `/odom` | `nav_msgs/Odometry` | turtlebot3_node → recovery_controller, semantic_map_node, blackbox, web_telemetry_node |
| `/scan` | `sensor_msgs/LaserScan` | LDS-01 → recovery_controller, blackbox, semantic_map_node, web_telemetry_node |
| `/map` | `nav_msgs/OccupancyGrid` | Cartographer / slam_toolbox → RViz2, semantic_map_node, web_telemetry_node (`Volatile`) |
| `/robot_description` | `std_msgs/String` | robot_state_publisher → RViz2, web_telemetry_node (TB3 URDF 탑다운 모델, `Transient Local`) |
| `/gas/level` | `std_msgs/Float32` | gas_sensor_node → recovery_controller, semantic_map_node, blackbox, web_telemetry_node (예열·기준 측정 후 발행) |
| `/gas/voltage` | `std_msgs/Float32` | gas_sensor_node → (모니터링) MQ-2 출력 전압 |
| `/gas/rs_ro` | `std_msgs/Float32` | gas_sensor_node → (모니터링) 데이터시트 ppm 곡선용 Rs/Ro |
| `/gas/sensor_ok` | `std_msgs/Bool` | gas_sensor_node → (모니터링) I2C 읽기 실패 시 false |
| `/camera/image_raw` | `sensor_msgs/Image` | camera_ros / v4l2_camera → aruco_docking, blackbox (로봇 내부용, 게이트 미경유) |
| `/robot_local/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | camera_ros (`-r` 리매핑) → stream_gate_node, onboard_yolo_ncnn_node (로봇 내부용, JPEG q=70) |
| `/camera/image_raw/compressed` | `sensor_msgs/CompressedImage` | stream_gate_node → host_ai_pipeline (BEST_EFFORT, KEEP_LAST 1, raw bytes 중계 · 단절 시 차단) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | camera_ros (`imx219_640x480_fullfov.yaml`) → aruco_docking, semantic_map_node |
| `/detection/image` | `sensor_msgs/Image` | host_ai_pipeline → RViz2, web_telemetry_node (`/video/yolo` MJPEG) |
| `/robot_local/audio/raw` | `std_msgs/UInt8MultiArray` | audio_capture_node → stream_gate_node (로봇 내부용, 48 kHz S16_LE mono, 0.5 s/msg) |
| `/audio/raw` | `std_msgs/UInt8MultiArray` | stream_gate_node → host_ai_pipeline (RELIABLE, KEEP_LAST 10, raw bytes 중계 · 단절 시 차단) |
| `/stream_gate/status` | `std_msgs/String` | stream_gate_node → (모니터링, 1 Hz JSON: 상태 · 스트림별 전달/폐기 메시지 수와 바이트 수) |
| `/onboard_yolo/status` | `std_msgs/String` | onboard_yolo_ncnn_node → (모니터링, 1 Hz JSON: 상태 · 추론 지연 · 트랙 · 드롭 · 온도) |
| `/aruco/debug_image` | `sensor_msgs/Image` | aruco_docking → (모니터링) |
| `/aruco/dock_trigger` | `std_msgs/Bool` | recovery_controller → aruco_docking (`True`: 도킹 개시 / `False`: 즉시 취소·정지) |
| `/aruco/dock_complete` | `std_msgs/Bool` | aruco_docking → recovery_controller (도킹 상태 외 지연 메시지 무시) |
| `/blackbox/trigger` | `std_msgs/Bool` | recovery_controller → blackbox_recorder |
| `/recovery/status` | `std_msgs/String` | recovery_controller → web_telemetry_node (모니터링) |
| `/disaster/victim_alert` | `std_msgs/String` | host_ai_pipeline → web_telemetry_node (관제) |
| `/disaster/audio_alert` | `std_msgs/String` | host_ai_pipeline → semantic_map_node, web_telemetry_node (관제) |
| `/detection/objects` | `std_msgs/String` | host_ai_pipeline → semantic_map_node, web_telemetry_node (YOLO 감지 객체 JSON + stamp) |
| `/semantic_map/markers` | `visualization_msgs/MarkerArray` | semantic_map_node → RViz2 (조난자·장애물·가스·음성 4종 영구 마커) |
| `/semantic_map/cached_objects` | `std_msgs/String` | semantic_map_node, onboard_yolo_ncnn_node (단절 중) → recovery_controller (RPi 4 온보드 캐시 동기화) |
| `/semantic_map/save_map` | `std_srvs/srv/Trigger` | 관제/사용자 → semantic_map_node (raw_map, yaml, json, overlay 4종 아티팩트 저장 서비스) |
| `/recovery/reset_episode` | `std_msgs/Bool` | benchmark_harness → recovery_controller (에피소드 상태·트래커·CBF·시맨틱 캐시 원자적 초기화) |

</details>

<details>
<summary><strong><code>recovery_params.yaml</code> · <code>recovery_params_real.yaml</code> 주요 파라미터 표 펼쳐보기</strong></summary>

- 시뮬레이션 기본: [`config/recovery_params.yaml`](src/disaster_recovery/config/recovery_params.yaml) · 실차 프로파일: [`config/recovery_params_real.yaml`](src/disaster_recovery/config/recovery_params_real.yaml).
- 설정 파일을 지정하지 않으면(`--params-file` 미지정) [`recovery_controller.py`](src/disaster_recovery/disaster_recovery/recovery_controller.py)·[`aruco_docking.py`](src/disaster_recovery/disaster_recovery/aruco_docking.py) 코드 안에 들어 있는 대체(폴백) 기본값이 쓰인다. 이 값도 함께 적었다.
- 기본값 열에서 괄호 밖의 값은 시뮬레이션 YAML 값이다. 괄호 안의 `실차`는 실차 YAML 값, `코드 폴백`(또는 `폴백`)은 코드 내장 값이다.

| 파라미터 | 기본값 (`recovery_params.yaml` / 실차 YAML / 코드 폴백) | 의미 |
| :--- | :-: | :--- |
| `heartbeat_timeout_sec` | 3.0 | 통신 단절 판정 시간 |
| `gas_threshold` | 0.40 | 가스 위험 판정값 (`1 − Rs/Rs_air`, ppm 아님 · 현장 보정 필요) |
| `gas_stale_timeout_sec` / `gas_stale_triggers_recovery` | 2.0 / false | `/gas/level` 끊김 경고 / 끊김 시 복귀 여부 |
| `warmup_sec` / `baseline_samples` | 60 / 100 | MQ-2 예열 시간 / 기준 측정 샘플 수 |
| `rs_air_kohm` | 0.0 | 0보다 크면 저장된 기준값 재사용 |
| `log_dist_threshold_m` / `log_angle_threshold_deg` | 0.30 / 25.0 | 경유지 기록 간격 (거리 / 회전) |
| `waypoint_reach_radius_m` / `heading_tolerance_rad` | 0.10 / 0.12 (실차 `0.12 / 0.12`, 코드 폴백 `0.08 / 0.08`) | 경유지 도달 판정 반경 / 정렬 허용 각도 |
| `linear_speed_max` / `angular_speed_max` | 0.20 / 0.65 (실차 `0.15 / 0.55`, 코드 폴백 `0.12 / 0.45`) | 복귀 속도 상한 (m/s, rad/s) |
| `kp_linear` / `kp_angular` | 0.60 / 1.40 (실차 `0.55 / 1.30`, 코드 폴백 `0.50 / 1.20`) | 직진 / 회전 비례 제어 게인 |
| `lidar_min_range_m` / `lidar_max_danger_range_m` | 0.12 / 0.25 (실차 `0.12 / 0.28`) | 정지 거리 구간 |
| `lidar_fov_half_deg` | 20.0 (실차 `22.0`) | 전방 감시 반각 |
| `local_grid_size_m` / `local_grid_res_m` / `local_grid_inflation_m` | 6.0 / 0.04 / 0.085 (시뮬 YAML 미기재·코드 폴백 / 실차 팽창 `0.095`) | `RollingLocalGrid` 런타임 크기(`6.0m×6.0m`) · 해상도 · 팽창 반경 |
| `shortcut_rejoin_dist_m` / `unstuck_window_sec` / `unstuck_min_disp_m` | 3.2 / 2.8 / 0.06 (시뮬 YAML 미기재·코드 폴백 / 실차 **`1.6 / 4.5 / 0.06`**) | 위상 지름길 탐색 반경(실차 실내 코너 A\* 기아 방지) · 정체 판정 창(s) · 최소 변위(m) |
| `min_effective_linear_vel` / `min_effective_angular_vel` | 0.0 / 0.0 (시뮬 YAML 미기재·코드 폴백 / 실차 **`0.025 / 0.08`**) | OpenCR/Dynamixel 정지마찰 보상 최소 유효 선·각속도 (데드존 후 `enforce_post_deadzone_safety` 재검증) |
| `docking_start_distance_m` | 0.50 | ArUco 도킹 전환 거리 |
| `enable_scan_matching` | true | 2D ICP 스캔 매칭 보정 활성화 (`Step A-2` 순수 관측 2분기) |
| `scan_match_weight` / `scan_match_max_dist_m` | 0.40 / 0.45 (코드 폴백 `0.40`) | 상보필터 가중치 / ICP 매칭 발동 반경 |
| `enable_hybrid_tracking` / `lookahead_dist_m` | true / 0.45 | Regulated Pure Pursuit 연속 추종 / 전방 주시 거리 |
| `enable_td3_avoidance` / `td3_clearance_dist_m` / `td3_max_avoid_steps` | true / 0.42 (폴백 `0.38`) / 250 (폴백 `150`) | Residual TD3 국소 우회 / 회피 반경 / 최대 스텝 수 (10 Hz 25초) |
| `use_semantic_rl_policy` / `semantic_rl_onnx_path` | false / `""` | Phase 3/4 다채널 RL 정책 활성화 / 3-Ch ONNX 자동 탐색 경로 |
| `phase4_rl_onnx_path` | `sim_policy_student_phase4.onnx` (실차 `real_tb3_policy_student_phase4.onnx` / 코드 폴백 `""`) | Phase 4 4-Ch CPPO 배포 ONNX 모델 (`574.2 KB` / `403.8 KB`) |
| `enable_semantic_astar_cost` | `false` (양쪽 기본 `false`) | 비시맨틱 15-시나리오 재현성 보존용 기본 `false`; 시맨틱 미션·벤치마크에서 CLI `true` 주입 |
| `enable_dynamic_tracker` / `enable_cbf_safety_shield` | `false` / `false` (Phase 3 하위 호환 기본) | `true` 시 5 Hz/10 Hz CV+Harmonic IMM 및 2-Circle Soft CBF-QP 활성화 (`--proposed-strategy phase4[_real]` 시 자동 활성) |
| `cbf_inner_loop_hz` | `10.0` (양쪽 동일) | 2-Circle Soft CBF-QP 내부 안전 필터 주기 (Hz) |
| `cbf_front_offset_m` / `cbf_rear_offset_m` / `cbf_circle_radius_m` | `0.020` / `0.060` / `0.098` | TurtleBot3 Burger 전·후 2-원 근사 기하 파라미터 (m) |
| `cbf_v_min` | **`-0.06`** (실차 **`-0.08`** / 코드 폴백 `-0.10`) | 트랙별 정합 CBF 후진 하한 (m/s) |
| `cbf_gamma_dynamic_s` / `cbf_gamma_static_s` / `cbf_gamma_gas_s` | `3.0` / `6.0` / `8.0` | 동적 / 정적 / 가스 CBF 감쇠율 ($`\text{s}^{-1}`$) |
| `cbf_w_v` / `cbf_w_w` / `cbf_slip_margin_mps` | `1.0` / `0.05` / `0.015` (실차 `1.0` / **`0.12`** / **`0.020`**) | QP 속도·각속도 가중치 및 휠 슬립 여유 (m/s) |
| `cbf_lidar_voxel_m` / `cbf_lidar_max_points` / `cbf_enable_mq2_lifo_escape` | `0.10` / `16` / `true` | LiDAR 복셀 다운샘플링 크기 · 최대 제약점 · 가스 내부 LIFO 탈출 가드 |
| `dynamic_graze_buffer_m` | `0.06` | 동적 행 grazing 하드 플로어 버퍼 (m) |
| `alpha_max_step_base` / `alpha_max_step_sem_gain` / `alpha_valve_deadband` | `0.15` / `0.10` / `0.02` | RL 블렌딩 슬루율 기본/시맨틱 가산 및 불감대 |
| `use_aruco_docking` / `aruco_docking_timeout_sec` / `search_timeout_sec` | false (실차·폴백 `true`) / 12.0 / 10.0 | ArUco 도킹 전환 / 제어기 2차 타임아웃 / 마커 탐색 타임아웃 |
| `marker_size_m` / `target_dock_dist_m` / `camera_rotation_deg` | **`0.10`** (시뮬·실차 통일, `10.0 cm`) / 0.20 / 270 (폴백 `0`) | ArUco 마커 크기 / 목표 정지 거리 / 카메라 회전 보정 |
| `alsa_device` / `sample_rate` / `chunk_duration_sec` / `audio_topic` | `plughw:1,0` / 48000 / 0.5 / `/robot_local/audio/raw` | USB 마이크 장치 / 샘플레이트 / 청크 길이 / 내부 음성 토픽 |
| `stream_gate_node`: `heartbeat_timeout_s` / `failback_stable_s` / `failback_max_gap_s` | `3.0` / `2.0` / `0.5` | Wi-Fi 송신 게이트 단절 판정 / 복귀 안정 시간 / 최대 Heartbeat 간격 (`#62`) |

- Host AI 파라미터 (`host_ai_pipeline` 기본값):
  - 영상 인식: `yolo_max_fps=15.0`
  - 음성 인식: `whisper_device='cuda'`, `whisper_compute_type='int8'`
  - 오디오: `audio_sample_rate=48000`(입력), `sample_rate_hz=16000`(인식용), `audio_buffer_sec=2.0`(50% 중첩), 음성 감지 임계값 `voice_activity_threshold=0.012`(RMS)
- 시맨틱 매핑 파라미터 상세(`cluster_radius_m=0.45`, `ch1_obstacle_radius_m=0.22`, `ch2_hazard_radius_m=0.55` 등): [`config/semantic_map_params.yaml`](src/disaster_recovery/config/semantic_map_params.yaml) · 실차 프로파일: [`config/recovery_params_real.yaml`](src/disaster_recovery/config/recovery_params_real.yaml).

</details>

---

## 7. 알려진 한계 및 해결 이슈

이 저장소는 프로토타입이다. 지금까지 끝낸 것과 남은 것은 다음과 같다.
- 끝낸 것: 시뮬레이션 검증, RPi 4에서의 ONNX 추론 시간 실측, 1차 실내 실주행 디버깅·패치
- 남은 것: 실제 로봇으로 여러 번 반복하는 정량 현장(필드) 벤치마크

### Phase 4 잔여 한계 및 하드웨어 미결선 (5항목)

1. **RPi 4 ONNX·CBF-QP 고정 장면 실측 및 1차 실내 실주행 디버깅·패치 완료, 정량 다회 실차 필드 벤치마크는 후속 진행 예정**:
   - **Gazebo 11 검증 완료**: Phase 4 150-Trial (`84.0%`), 최종 안정화 100-Trial (`90/100`, 초기 통합 `89/100`), 최종 안정화 동적 2대 맵 (40회) `31/40`, 시맨틱 10-Trial (Phase 4 (Sim) `10/10` · Phase 4 (Real-ONNX, Sim 속도 프로파일) `10/10`) 전수 완료.
   - **RPi 4 실기 ONNX 지연 실측 완료** ([`rpi4_onnx_latency_benchmark.json`](benchmark_results/rpi4_onnx_latency_benchmark.json)):
     - **Raspberry Pi 4 Model B Rev 1.4 (`onnxruntime 1.19.2`)**, `real_tb3_policy_student_phase4.onnx` (`403.8 KB`).
     - `threads=1` mean **`2.405 ms`** · p95 `5.258 ms` · max `29.487 ms` / `threads=4` mean **`2.691 ms`** · p95 `5.979 ms`.
   - **RPi 4 실기 CBF-QP 고정 장면 반복 측정 완료** ([`rpi4_cbf_qp_latency_benchmark.json`](benchmark_results/rpi4_cbf_qp_latency_benchmark.json)): 좁은 복도 장면 mean **`1.054 ms`** · p95 `1.117 ms` · max `1.383 ms` (같은 장면 i9 `0.258 ms`), 빈 공간 장면 `0.119 ms`.
   - **1차 실내 실주행 패치 완료 및 후속 과제**: 실주행 디버깅과 비전 패치(`03bd890`, `5876fda`, `b74457e`, [`docs/TROUBLESHOOTING_REPORT.md`](docs/TROUBLESHOOTING_REPORT.md))는 끝냈다. 여러 번 반복하는 정량 실차 필드 벤치마크와, RPi 4에서 실제로 주행하면서 CBF-QP 지연(종단 간)을 재는 실측은 앞으로 진행한다.
2. **`dynamic_gauntlet` 전역 시뮬레이션 시각(`t_sim`) 비초기화 표본 분산**: Gazebo의 동적 장애물 플러그인은 에피소드가 바뀌어도 전역 시각 `t_sim`을 0으로 되돌리지 않는다. 그래서 같은 시드라도 실행 시점에 따라 움직이는 기둥의 시작 위치(위상)가 달라지고, 결과에 흩어짐(표본 분산)이 생긴다.
3. **CV+Harmonic IMM의 비주기·의도 기반 보행자 한계**: 지금의 2-모델 IMM은 등속 직선(CV)과 1D 왕복(Harmonic) 운동에 맞춰져 있다. 그래서 갑자기 멈추거나 방향을 틀거나 서로 피해 가는(사회적 상호작용) 사람처럼, 주기가 없고 의도를 갖고 움직이는 보행자는 예측에 한계가 있다.
4. **로봇 최대 속도 대비 `2.8-3.0배` 초고속 장애물 물리 한계**: TurtleBot3 Burger의 최대 선속도는 `0.15-0.20 m/s`다. 이보다 `2.8-3.0배` 이상 빠르게 다가오는 장애물은, 로봇의 운동 능력과 제동 거리 때문에 CBF-QP와 시공간 스케줄러만으로는 물리적으로 피하기 어렵다.
5. **하드웨어·운용 잔여 항목**:
   - 도킹 위치 가정: 도킹 표지가 출발 위치 정면 벽에 있다고 가정한다.
   - MQ-2 실물을 아직 연결하지 않았다(`gas_stale_triggers_recovery: false`).
   - Wi-Fi 영상·음성 송신 차단: `stream_gate_node`로 구현했다(`#62`). 전달 조건은 온보드 YOLO 발행 조건과 같은 규칙의 반대(프로세스별 독립 판정, `not should_publish(now)`)다. Heartbeat가 `3.0 s` 끊기면 `/camera/image_raw/compressed`와 `/audio/raw` 송신을 버퍼링 없이 멈춘다. Heartbeat가 다시 들어오면 즉시 송신을 재개해 복귀 직후 `2.0 s` 탐지 공백을 없앤다. 대신 복귀 직후 `2.0 s` 동안 막아 두던 보호는 사라지며, `ACTIVE` 상태에서 Heartbeat 간격이 `0.5 s`를 넘을 때마다 다시 막힌다. 링크가 약해도 Heartbeat가 `3.0 s` 안에 오면 `IDLE`을 유지해 막지 않는다. 로봇 내부 소비(`blackbox_recorder`, `aruco_docking`, `onboard_yolo_ncnn_node`)는 그대로 유지한다. DDS가 상대 lease 만료(Fast DDS 기본 `20 s`, Cyclone DDS 기본 `10 s`) 전까지 보내는 구간과 약한 링크 구간에서 대역폭을 아낀다. **아직 실제 로봇에서 검증하지 않았다**(로봇 `wlan0` 송신량, `pidstat` CPU, 약한 링크 지연 비교, RPi `camera_ros` 리매핑·구독자 격리 확인 대기).
   - 통신이 끊긴 뒤 새로 나타난 조난자는 Host의 YOLO로 찾을 수 없다. 이를 위해 RPi 4 CPU에서 도는 온보드 YOLO26n 비상 탐지 노드를 구현했다(`#55`·`#56`·`#59`, [설계 문서](docs/2026-12-06_온보드_YOLO26n_3단계_노드_설계.md))[^xue2024][^stopel2026][^abaza2026].
     - 설계: NPU 없이 NCNN FP32(416 입력)로 `2.5 Hz`로 돌도록 했다. SoC가 `76 °C` 이상이면 `1.5 Hz`로 낮춘다. 이 주기는 RPi 4에서 잰 추론 시간(평균 `289.3 ms`)으로 정했고, 노드 전체를 로봇에서 돌려 확인하지는 않았다.
     - Heartbeat가 `3.0 s` 끊기면 탐지 결과를 내보내기 시작한다. Heartbeat가 다시 들어오면(간격 `0.5 s` 이내) 내보내기를 바로 멈추고, `2.0 s` 동안 안정적으로 이어지면 노드가 대기 상태(`IDLE`)로 돌아간다. 같은 물체를 3번 본 뒤에야 로봇 캐시에 올리며, 최대 거리는 `3.0 m`다.
     - 남은 일:
       - 실차 주행 검증(4단계)을 아직 하지 않았다.
       - 로봇 실행 스크립트(launch)에 아직 넣지 않았고, 모델 파일도 RPi에 배치하지 않았다(`model_dir: ""`이면 노드가 꺼진 상태로 남는다).
       - 제어기 캐시에는 온보드 탐지의 만료가 없다. 오탐이 한 번 올라가면 그 시행이 끝날 때까지 장애물로 남는다.
     - NPU(예: Hailo)는 더 높은 탐지 주기가 필요할 때의 선택지로 남는다.

### 최신 Phase 4 · 실주행 핵심 해결 이슈 (상위 9건 / 전체 35건)

| 이슈 | 해결 방법 |
| :--- | :--- |
| **GitHub Codex 리뷰 6건 (`#64`)**<br>• Roboflow 동일 basename 무검증 병합(`kxook` 1,260쌍 다른 픽셀 혼합)<br>• `--tb3` 270° 회전 누락 · 폴리곤 오파싱 · `low_obstacle` 기본 거부<br>• `dynamic_tracker` NaN 스탬프 이중 예측 · `onboard_yolo_tracker` 10,000트랙 ID 재사용 | • `build_disaster_416.py`: SHA-256 일치만 병합하고 다른 해시는 같은 `groups[base]`에 분리(누수 방지), `--tb3-rotate-deg` 회전·가로/세로 양방향 가드, `--rf-low-names` 기본 인식 추가<br>• `pseudo_label_persons.py`: 폴리곤을 외접 박스로 변환<br>• `dynamic_tracker.py`·`onboard_yolo_tracker.py`: NaN 스탬프 물리 상태 동결(`missed_ticks`만 증가), `% 10000` 제거<br>• 검증: `test_codex_fixes_64.py` `7/7 PASS`, 전체 35스위트 `575/578 passed`, `build_v3_dedup_fixed` 재평가 시 `v3 last.pt` `test AP50-95 0.5443`(`batch=32`; `batch=16` `0.5456`, `img#2`/`img#5` `val↔test` 교환·프레임 증가 포함) |
| **외부 검토 경계·스캔 각도 결함 (`#63`)**<br>• 단축 금지(`_no_shortcut_until`) 중 격자 밖(`+3.6 m`·`-3.4 m`) 목표가 `_astar_pass_a`에서 `IndexError`·음수 인덱스 감김 유발<br>• 제어기가 `1e37`×360 각도를 float64로만 검사해 float32 소비자에서 `inf/NaN` 발생<br>• `cb_scan`이 `angle_increment=0` 다광선을 `None`으로 바꿔 모든 광선이 한 방위에 몰림 | • `local_grid_planner.py`: `_astar_pass_a`에 `in_bounds(margin=2)` 가드 추가(`world_to_grid` 17곳 전수 점검)<br>• `recovery_math.py`·`dynamic_tracker.py`·`recovery_controller.py`: `scan_angles_finite_f32` 공용화 및 `_scan_angles_finite()` float32 검사 연동<br>• `recovery_controller.py`: `cb_scan`에서 다광선 `angle_increment=0.0`을 비유한 각도와 같은 안전 정지 경로로 처리<br>• `recovery_math.py`: 공용 검사가 광선 2개 이상에서 간격 0(float32 기준)을 거부해, 각도 검사 없이 도는 텔레옵 중 트래커 갱신에도 한 방위로 몰린 점이 들어가지 않게 함(검증 중 발견)<br>• 검증: `test_review_fixes_63.py` `35/35 PASS`, 전체 34스위트 `568/571 passed` |
| **실차 실내 주행 문제 (`03bd890`)**<br>• 장애물이 차체 옆에 가까우면 제자리에서 좌우로 진동(lateral stall)<br>• 열린 코너에서 A\*가 시간 안에 경로를 못 냄(starvation)<br>• 모터 데드존 보상 뒤 CBF 경계 침범 | • `cbf_safety_shield.py`: 2-Circle 횡방향 특이점 완화(`lateral_singularity`), 회복 광선 래치 즉시 해제, `enforce_post_deadzone_safety()` 추가<br>• `local_grid_planner.py`: 2D 분리형 거리 변환 가속, 열린 공간 `soft_cost=5.0` 제거, `hard_deadline`/trailing breadcrumb 예산 분리, `ROTATE_ALIGN` 히스테리시스, side-pin/oscillation 탈출<br>• `recovery_controller.py`: 열린 코너 RL-A\* 조향 상쇄 가드<br>• 검증: `test_lateral_stall_fixes.py` `03bd890` 당시 `6/6`·현행 `57/57`, `test_real_field_fixes.py` `9/9 PASS` |
| **도킹 종료 문제 (`03bd890`, `5876fda`)**<br>• 하트비트 복구나 백업 타임아웃 뒤에도 ArUco 도킹 회전이 남음<br>• 도킹 중이 아닐 때 늦게 온 `/aruco/dock_complete` 때문에 상태가 잘못 바뀜(오전이) | • `recovery_controller.py`: `cancel_aruco_docking()`(`/aruco/dock_trigger=False`) 발행, 도킹 중이 아닐 때 늦게 온 `/aruco/dock_complete` 무시<br>• `aruco_docking.py`: `False` 트리거를 받으면 즉시 `Twist(0, 0)`으로 정지하고, 다시 트리거할 수 있게 함 |
| **카메라 문제 (`5876fda`, `b74457e`)**<br>• IMX219 640×480 크롭 모드에서 ArUco까지의 3D 거리가 실제보다 작게 계산됨<br>• Wi-Fi 카메라 대역폭 병목<br>• 보정 안 된 `camera_info`에 취약 | • ArUco 마커 규격을 `10.0 cm` (`0.10 m`)로 시뮬·실차 통일<br>• `camera_ros`를 Full-FOV 2×2 비닝으로 전환(`sensor_mode:=1640:1232`, `640×480 @ 15 FPS`, `jpeg_quality:=70`, `camera_info_url -> imx219_640x480_fullfov.yaml`, `fx=530.0 px`)<br>• `aruco_docking.py`·`semantic_map_node.py`: 잘못된(초점거리 0 이하 또는 NaN·Inf) `camera_info` 무시, 해상도 비례 intrinsics 자동 스케일링<br>• ([`docs/TROUBLESHOOTING_REPORT.md`](docs/TROUBLESHOOTING_REPORT.md)) |
| **Phase 3 150-Trial의 근접 `lidar_collision` 53건, 가로지르거나 왕복하는 장애물 회피 부재 (`crossfire 0/10`)** | • Phase 4에서 통합: **2-Circle Soft CBF-QP**(`0.424 ms`) + **5 Hz/10 Hz CV+Harmonic IMM** + 기하 조건에 따른 **2D 시공간 측면 레인 스케줄러(`CrossingLaneScheduler`) · 축방향 스윕 연성 비용맵(`w_band=3.8`)**<br>• 결과: `Step B-4` 초기 통합 100-Trial **`89/100`** (Gate 1 `30/40`, Gate 2 `59/60` 충돌 `0/60`). Option 1 안정화 후 최종 **`90/100`** |
| **정적 시맨틱 월드에서 비스듬한 벽 조각을 움직이는 물체로 오인(`max_dyn=2`), 구역 HOLD 기아 위험** | • Option 1 **정적 벽체 조각 공선성 필터(`_is_static_wall_fragment`)**, 회전 순변위 게이트(`>= 0.25 m`)<br>• `CrossingLaneScheduler` 구역 누적 HOLD 상한(`14.0 s`)·쿨다운(`4.0 s`)<br>• 결과: 시맨틱 **`phase4_sim 10/10` · `phase4_real 10/10` (동적 오탐 `0`)**, Gate 1 **`31/40` (충돌 `8 → 6`)** |
| **시맨틱 미션의 문제**<br>• `mq2_escape`가 가스 구역 바깥 여유 구간에서 잘못 켜짐<br>• 가스 구역을 가로지르는 경로(현 관통)<br>• 뒤쪽 조난자 때문에 `sem_prox`가 최댓값에 붙음<br>• 아주 가까운 광선 누락 | • `mq2_escape`를 종류(`GAS_HAZARD`)와 내부 반경으로 분리, 현 관통 금지<br>• 뒤쪽 방향 `sem_prox` 감쇠<br>• `0 < r < 0.120 m` 초근접 광선 클램프·래치<br>• `cb_reset_episode` 원자적 초기화<br>• 결과: 시맨틱 위반 `0/0/0`, `mq2=0` |
| **연기 오염 스캔을 거르는 ICP 가드가 시뮬레이션 전용 파라미터(`smoke_lidar_noise_prob`)를 직접 참조** | • `Step A-2`: 센서·ICP 관측값(`spike_ratio`, `inlier_ratio`, `mean_err`, `num_inliers >= 25`)만으로 두 경우를 나누는 `is_start_match` 가드로 전환(AST 검증)<br>• 단위 테스트 `test_stepA2_*`: 오염 스캔은 막고, 정상 스캔의 30 cm 드리프트 보정은 오탐 없이 함께 되는지 검증 (`smoke_lidar_corruption 20/20`) |

<details>
<summary><strong>이전 단계 해결 이슈 펼쳐보기 (Baseline - Phase 3 · 26건)</strong></summary>

각 행의 왼쪽은 문제, 오른쪽은 해결 방법이다.

| 이슈 | 해결 방법 |
| :--- | :--- |
| Option 2 쉴드 마스킹·`0.88` 소프트 블렌드 잔존·평가 시드 선택 편향·제어기 `has_nearby_sem` 불리언 분기 | PPO 쉴드 개입 페널티 + `hard_sem` 하드 배리어(`w_blend → 0`) + `VAL_SEEDS(10000..10119)`/`TEST_SEEDS(20000..20119)` 분리 + `recovery_controller.py` 연속 `sem_prox ∈ [0, 1]` 램프 적용 |
| Phase 3 초기 3-Ch 미세조정(`v3`)의 비시맨틱 환경(`Ch1=Ch2=0`) 엄격 무충돌 퇴행 (`58.0%`) | **Option 2**(동결 Phase 2-B 백본 + Pre-Tanh Zero-Gated Residual + 후단 25-ray Safety Shield) 채택·재학습으로 `Ch1=Ch2=0`에서 `max_abs_diff = 0.0` 완전 일치 복원 및 Clean 150회 엄격 무충돌 `96/150 (64.0%)` 검증 (`phase2b_strict_clean` `96/150 (64.0%)`과 완전 비퇴행 일치) |
| Phase 2 고정 블렌딩(`0.70·RL`)의 `house` 협소 문틀 진동·지체 | 섹터 여유 거리·협소 패스 여부 기반 **Clearance-Gated Blending** 및 `ESCAPE` 중 시계열 버퍼 유지로 재학습 없이 **`48/50 (96.0%)`**, `house` `8/10 → 9/10` |
| Phase 1 `house` 약 `0.28 m` 틈새 과차단 & Phase 2 RL 수렴 정체·앙상블 상쇄 | `_virtual_obstacles` `±0.03 m`/9s 튜닝으로 **5대 환경 `49/50 (98.0%)`** 달성; Phase 2 V100 **`ret_norm=25` + `nav_dist` + 선택적 DAgger 증류**로 `sim`/`real_tb3` ONNX 추출 및 **공식 Gazebo S2S `47/50 (94.0%)`** 검증 완료 (`#30`-`#36`) |
| 붕괴 건물 교착 및 다회차 `corr_y` 오프셋 누적 | `/recovery/reset_episode`로 에피소드 상태 초기화 및 `RollingLocalGrid(0.04m) + 2D A* + 위상 지름길 + ESCAPE` 도입 |
| 저상 장애물·벽 너머 단축 및 전방 밀착 정지 | 진입(`NORMAL_TELEOP`) 선행 관측, 실내 벽 너머 단축 차단, 전방 unpin 및 `_virtual_obstacles` 가상 접촉 장벽 추가 |
| 병렬 벤치마크 포트 충돌 및 `/home/lab` 경로 하드코딩 | `--gz-port` / `--ros-domain-id` 워커별 격리 및 7개 파일 동적 경로 탐색 전환 |
| 복귀로 상 신규 낙하 잔해 앞 영구 대기 | 초경량 TD3 연속 제어 국소 우회(Layer 2) 및 2D ICP 슬립 소거(Layer 3)를 연동한 4계층 하이브리드 아키텍처 구현 및 회피 복귀 검증 완료 |
| OpenCR 펌웨어 충돌 | MQ-2를 ADS1115(I2C)로 RPi 4에 직결, OpenCR은 순정 펌웨어 유지 |
| `audio_capture_node` 스텁 | `arecord` 기반 48 kHz PCM 스트리밍 및 Host 측 VAD + Whisper 연동 구현 |
| 바퀴 슬립 누적 오차 | 2D ICP 스캔 매칭 구현. 이후 초기 추정값 부호 오류와 `/odom` 수신 시 보정값이 덮어써지는 문제를 수정하고 지속형 SE(2) 오프셋 방식으로 변경 |
| ArUco 마커 부재 시 무한 회전 | 10초 타임아웃 세이프티 가드 추가 |
| 다중 터미널 수동 실행 | `start.py` / `stop.py` 원터치 실행·종료 |
| WSL2 Gazebo 렌더링 및 호환성 | `sim.py` 기본 모드를 WSLg `MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` 하드웨어 GPU 가속으로 전환하고, 드라이버 호환 문제 시 `--software`(`llvmpipe`) 폴백 지원 |
| Faster-Whisper CPU 전용 실행 지연 | `_preload_nvidia_cuda_libs()`로 pip cuBLAS/cuDNN 프리로드 후 CUDA INT8 GPU 가속 적용 (미가용 시 CPU 자동 폴백) |
| RViz2 터틀봇3 3D 모델 미표시 & YOLO CPU 병목 | `disaster_cartographer.rviz`(`RobotModel` + `/robot_description`) 분리 적용 및 `yolo_max_fps=15.0` 추론 상한 도입 |
| Gazebo 런치 월드 경로 하드코딩 | `disaster_world.launch.py` 신규 제작을 통해 다중 월드 및 초기 위치 인자 동적 바인딩 |
| 대형 복합 메쉬 월드 엔티티 스폰 실패 | 19개 메쉬 로딩 지연 대응 `spawn_entity.py -timeout 120.0` 플래그 적용 |
| 근거리 웨이포인트 제자리 회전 발산 | `d ≤ 0.08 m` 도달 시 즉시 pop 및 불감대 예외 처리로 `atan2` 특이점 진동 해소 |
| 타임아웃 발생 후 제어기 상태 데드락 | Heartbeat 1.2초 이상 연속 정상 수신 시 `NORMAL_TELEOP`으로 완전 복구하는 글로벌 리셋 워치독 구현 |
| 터널 노면 휠슬립 외부 측정 왜곡 | `/recovery/status`에 ICP 보정 좌표계(`POSE:x,y,th`) 실시간 브로드캐스팅 동기화 |
| RViz2 SLAM 점유 격자 지도 미동기화 (검은 화면) | Cartographer `occupancy_grid_node`의 `/map` 토픽(`Durability: Volatile`)과 RViz2 설정(`Transient Local`) 간 ROS 2 DDS QoS 충돌을 진단해 `disaster_station.rviz`를 `Volatile`로 동기화 |
| 터널 +Y 축 주행 시 횡방향 조향 부호 역전 (우측 벽 쏠림) | Gazebo 터널 좌표계에서 로봇이 +Y(헤딩 `π/2`) 방향으로 전진할 때 `-X`가 좌측, `+X`가 우측임에 따라 단순 횡오차(`e_x`) 적용 시 조향이 역전되던 문제를 **선형 횡오차 헤딩 제어(Stanley 소각 근사, $`\theta_{\text{target}} = 1.57 + 0.45(x - x_{\text{target}})`$)** 로 전환하여 중앙 차선(`x = -0.75`) 정밀 추종 달성 |
| Gazebo 시뮬레이션 중 동적 낙석(Debris) 런타임 투하/삭제 | 물리 월드 재기동 없이 통신 단절 시점마다 `gazebo_ros spawn_entity.py` 및 `/delete_entity` 서비스 호출을 결합하고, 로컬호스트 도메인 환경변수를 주입하여 실시간 낙석 투하 및 라이다 회피 연동 검증 |
| ROS 2 백그라운드 데몬 XML-RPC 소켓 타임아웃 (`Errno 110`) | 반복된 CLI 호출로 백그라운드 데몬 응답 지연 발생 시 `pkill -9 -f "ros2.*daemon"` 자동 플러시 및 `--no-daemon` 플래그/직접 rclpy 노드 통신을 적용하여 무중단 연속 벤치마크 안정화 |
| 국소 회피 제어기(TD3) 스텝 버짓 초과 후 무한 정지 데드락 | `td3_max_avoid_steps`를 250스텝(25초)으로 확장하고 스텝 만료 시 2D ICP 보정 후 다음 웨이포인트로 자동 전진(Pop)하여 복귀 지속 처리 |

</details>

<details>
<summary><strong>필드 테스트 체크리스트 펼쳐보기</strong></summary>

실제 로봇으로 현장 시험할 때 확인할 항목이다. 체크된 항목은 확인을 마친 것이다. 전체 체크리스트: [`docs/FIELD_TEST_CHECKLIST.md`](docs/FIELD_TEST_CHECKLIST.md)

- [ ] 텔레옵 주행 중 `[ODOM LOGGER] Recorded Waypoint` 로그가 0.3 m / 25° 간격으로 출력되는가
- [ ] Host PC의 `host_station.launch.py`를 `Ctrl+C`로 종료하면 약 3초 후 정지하는가
- [ ] 정지 이후 텔레옵 키 입력이 무시되는가
- [ ] `~/blackbox_logs/session_*/`에 mp4·csv가 생성되는가
- [ ] 제자리 회전 → 직진으로 경유지를 역순 추종하는가
- [ ] 복귀 중 `[LIDAR SCAN MATCH]` 로그가 출력되는가
- [ ] 복귀 중 전방 약 15 cm에 장애물을 두면 정지하고, 치우면 재개하는가
- [ ] 원점 0.5 m 이내에서 ArUco 도킹으로 전환되고 최종 위치가 출발점 15 cm 이내인가
- [ ] 라이터 가스(점화 금지)를 MQ-2에 근접시켰을 때 동일한 복귀 시퀀스가 시작되는가
- [x] Host 탐지 창/`/detection/image`가 정방향(270° 보정)으로 표시되고 사람 앞에서 `SURVIVOR LOCATED` 배너가 뜨는가
- [ ] 마이크 앞에서 "살려주세요"라고 말하면 `/disaster/audio_alert`가 발행되는가

</details>

<details>
<summary><strong>저장소 디렉터리 구조 펼쳐보기</strong></summary>

`scripts/host`는 관제 PC용, `scripts/rpi`는 로봇용 스크립트다. 로봇에서 도는 ROS 2 패키지 코드는 `src/disaster_recovery/disaster_recovery/`, 테스트는 `src/disaster_recovery/test/`에 있다. 각 줄의 `#` 뒤가 설명이다.

```
disaster_recovery_ws/
├── README.md
├── CHANGELOG.md                         # 초기 업로드부터 최신 누적 변경 이력
├── LICENSE
├── scripts/
│   ├── host/                            # Host PC 관제·AI·시뮬레이션·벤치마크 스크립트
│   │   ├── start.py                     # 원터치 통합 런처 (--sim, --rviz, --tmux, --stop 등)
│   │   ├── stop.py                      # 호스트 + 로봇 프로세스 일괄 종료
│   │   ├── sim.py                       # Gazebo + SLAM + 복귀 제어기 + 랜덤 낙석([O]키) 시뮬레이터
│   │   ├── wasd_teleop.py               # WASD 텔레옵 (/cmd_vel_remote 발행)
│   │   ├── ab_disaster_benchmark.py     # 15대 재난 시나리오 고정 시드 A/B·Phase 4 하네스 (--proposed-strategy phase4[_real])
│   │   ├── run_phase3_semantic_suite.py # Phase 3 시맨틱 10-Trial A/B 및 E2E 녹화 스위트
│   │   ├── run_phase4_semantic_benchmark.py # Phase 4 시맨틱 10-Trial 공정 벤치마크 (Sim/Real, Semantic A*)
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
│   │   ├── test_verify_s2_refactor.py   # verify_s2_refactor.py compare 판정·S3 단계·4채널 시나리오·세션 피클 테스트 (16/16 PASS)
│   │   └── verify_extreme_stress.py     # 다중 낙석·고슬립·라이다 노이즈 극한 스트레스 검증기
│   ├── dataset/                         # 온보드 YOLO26n 데이터셋 도구 (TB3 프레임 수집 · ORG 마스크 변환 · disaster_416 병합)
│   ├── yolo/                            # 온보드 YOLO26n 학습(416, SGD) · FP32 NCNN 내보내기 · 출력·빈 장면 오탐 검사 · 3단계 카메라 외부 파라미터 맞춤(`fit_camera_extrinsics.py`) · 수집 세션 재생(`replay_onboard_pipeline.py`)
│   └── rpi/                             # RPi 4 온보드 실행·보조 스크립트
│       ├── start.py / stop.py           # 로봇 단독 올인원 기동 / 종료 스크립트 (Full-FOV 1640:1232 · camera_info_url · 카메라 리매핑 · stream_gate_node · 10.0 cm 마커)
│       ├── start_all.sh / stop_all.sh   # Bringup + camera_ros (Full-FOV 1640:1232 @ 15 FPS, JPEG q=70, /robot_local 리매핑) + 복귀 패키지(stream_gate_node 포함) 일괄 실행/종료
│       ├── start_camera.sh              # camera_ros (640x480 @ 15 FPS, Full-FOV 1640:1232, JPEG q=70, /robot_local 리매핑 + stream_gate_node 연동)
│       ├── start_audio.sh               # AB13X USB 마이크 캡처 노드 (/robot_local/audio/raw + stream_gate_node 연동)
│       ├── aruco_detector.py            # ArUco 3D 포즈 추정 (기본 10.0 cm) & 웹 스트리밍 보조 스크립트
│       ├── audio_capture_node.py        # 단독 실행용 USB 마이크 캡처 노드 (/robot_local/audio/raw)
│       ├── bench_cbf_qp_latency.py      # CBF-QP 셰이드 고정 장면 지연 측정 (RPi 4·호스트 공용, ROS 불필요)
│       └── generate_marker.py           # ArUco 마커 이미지 생성기
├── docs/
│   ├── DISASTER_RECOVERY_GUIDEBOOK.md   # 종합 설계 문서
│   ├── WSL_NETWORK_SETUP.md             # 미러드 네트워킹, ROS 2, CUDA 설정
│   ├── CIRCUIT_AND_CALIBRATION.md       # MQ-2 분압 회로 및 카메라 캘리브레이션
│   ├── FIELD_TEST_CHECKLIST.md          # 실행 순서 및 검증 체크리스트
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
│   ├── rpi4_onnx_latency_benchmark.json # Raspberry Pi 4 Model B Rev 1.4 실기 ONNX 지연 실측 (threads=1: 2.405 ms / threads=4: 2.691 ms)
│   ├── rpi4_cbf_qp_latency_benchmark.json # RPi 4 CBF-QP 고정 장면 반복 측정 (좁은 복도 1.054 ms / 빈 공간 0.119 ms)
│   └── host_i9_10900x_cbf_qp_latency_benchmark.json # 같은 장면 i9-10900X 비교 (좁은 복도 0.258 ms / 빈 공간 0.026 ms)
├── semantic_maps/                       # /semantic_map/save_map 4종 아티팩트 (raw_map.png, raw_map.yaml, semantic_objects.json, semantic_map_overlay.png)
└── src/disaster_recovery/
    ├── package.xml / setup.py / setup.cfg
    ├── config/
    │   ├── recovery_params.yaml         # 시뮬레이션 기본 파라미터 (Phase 4 CBF/IMM/Semantic A* 기본-안전 설정 포함)
    │   ├── recovery_params_real.yaml    # 실물 TurtleBot3 Burger(Track B) 안전 프로파일 (`cbf_v_min: -0.08`, `cbf_w_w: 0.12`, `shortcut_rejoin_dist_m: 1.6`, `unstuck_window_sec: 4.5`, `marker_size_m: 0.10`)
    │   ├── semantic_map_params.yaml     # Phase 3/4 단안-LiDAR 투영·마커 승격·위험 반경 파라미터
    │   ├── imx219_640x480_fullfov.yaml  # Sony IMX219 Full-FOV 2×2 비닝 (1640:1232 → 640×480, fx=fy=530.0 px) 카메라 내부 파라미터
    │   ├── onboard_yolo_params.yaml     # 온보드 YOLO26n 3단계 노드 파라미터 (2026-12-07 실측 `camera_height_m: 0.1109` · `model_dir: ""` 모델 배치 전 비활성 · `image_topic: /robot_local/camera/image_raw/compressed` · `rotation_angle: 270`)
    │   ├── debris_obstacle.sdf          # Gazebo 시뮬레이션용 낙하 붕괴 잔해(Debris) SDF 모델
    │   ├── sim_policy_student_phase4.onnx           # Phase 4 Track A 시뮬용 4ch CPPO 신경망 (574.2 KB, Sim v4.4)
    │   ├── real_tb3_policy_student_phase4.onnx      # Phase 4 Track B 실물 TB3용 4ch CPPO 신경망 (403.8 KB, Real v3, RPi 4 2.405 ms)
    │   ├── sim_policy_student_semantic_v3.onnx      # Phase 3 Option 2 Track A 시뮬용 3ch 신경망 (415.0 KB, frozen_residual)
    │   ├── real_tb3_policy_student_semantic_v3.onnx # Phase 3 Option 2 Track B 실물 TB3용 3ch 신경망 (415.0 KB, frozen_residual)
    │   ├── sim_policy_student.onnx      # Phase 2-B Track A 시뮬용 1ch 신경망 (231.6 KB)
    │   ├── real_tb3_policy_student.onnx # Phase 2-B Track B 실물 TB3용 1ch 신경망 (231.6 KB)
    │   ├── recovery_td3.onnx            # Phase 1.5 TD3 Baseline ONNX 신경망 (99.6 KB)
    │   ├── recovery_td3.pth             # PyTorch 학습 가중치 체크포인트
    │   ├── camera_info_sample.yaml      # 예시값 (직접 캘리브레이션 값으로 교체 권장)
    │   ├── disaster_cartographer.rviz   # SLAM + RobotModel (/robot_description) RViz2 레이아웃
    │   └── disaster_station.rviz        # AI 영상(`/detection/image`)·시맨틱 마커 포함 관제용 RViz2 레이아웃
    ├── launch/
    │   ├── disaster_world.launch.py     # 다중 재난 월드 + 커스텀 버거 모델 스폰 런치
    │   ├── robot_onboard.launch.py      # RPi 4 온보드 기본 런치 (recovery / aruco / gas / blackbox / audio / stream_gate)
    │   ├── robot_onboard_real.launch.py # 실물 TurtleBot3 Burger(Track B, 10 cm ArUco, stream_gate 포함) 전용 온보드 런치
    │   └── host_station.launch.py       # Host PC (AI 파이프라인 · semantic_map_node · use_rviz · use_web_hud)
    ├── models/turtlebot3_burger/        # LiDAR <visualize>true</visualize> 및 카메라 포함 SDF
    ├── web/
    │   └── phase4_telemetry_hud.html    # 통합 웹 관제 대시보드 UI (/map SLAM · TB3 URDF · YOLO MJPEG · D-Pad · H 토글 · 오프라인 데모)
    ├── worlds/                          # 붕괴 건물·터널·하우스·미로·U포켓·시케인·교차로·연기·시맨틱 등 Gazebo 월드 (11종)
    ├── disaster_recovery/
    │   ├── recovery_controller.py       # 계층형 복귀 제어기 노드 (4ch RL · 2-Circle CBF-QP · Step A-2 ICP 보정 · cancel_aruco_docking · 열린 코너 RL-A* 가드), 아래 6개 모듈(#51 분리)의 공개 이름 re-export
    │   ├── recovery_types.py            # SystemState · Waypoint · _POSE_ABS_LIMIT_M
    │   ├── recovery_math.py             # normalize_angle(s) · quaternion_to_yaw · apply_motor_deadzone · compute_rl_blend_weight
    │   ├── asset_paths.py               # 모델·설정 자산 경로 해석 (패키지 share → 소스 config)
    │   ├── semantic_object_cache.py     # 온보드 시맨틱 객체·가스 위험 캐시 (SemanticObjectCache)
    │   ├── scan_matching.py             # 2D SVD ICP (icp_match_2d) · 연속 스캔 ICP 속도 추정
    │   ├── crossing_lane_scheduler.py   # 협소 개구부 횡단 (lane, 출발 시각) 스케줄러 (CrossingDecision · CrossingLaneScheduler)
    │   ├── cbf_safety_shield.py         # 2-Circle Soft CBF-QP 실시간 안전 필터 (`lateral_singularity` 완화 · 회복 광선 래치 해제 · `enforce_post_deadzone_safety`)
    │   ├── dynamic_tracker.py           # 5 Hz/10 Hz CV+Harmonic IMM 동적 추적기 (`_is_static_wall_fragment` 공선성 필터)
    │   ├── local_grid_planner.py        # RollingLocalGrid(0.04m, 분리형 거리 변환) + 2D A* (`hard_deadline`/trailing breadcrumb 분리) + 축방향 스윕/시맨틱 비용맵 + ROTATE_ALIGN 히스테리시스 + side-pin/oscillation ESCAPE
    │   ├── rl_context_policy.py         # 16스텝 시계열 + 1ch/3ch/4ch 12×12 Ego 코스트맵 ONNX 추론기 (`ContextRLStudentPolicy`)
    │   ├── semantic_mapper_core.py      # 단안 RGB-2D LiDAR 투영 퓨전(Eq.3 보정·270° CCW·전경 클러스터링·Alg.1/2·`CameraIntrinsics.scaled`)
    │   ├── semantic_map_node.py         # ROS 2 시맨틱 SLAM 관제 노드 (/semantic_map/markers·cached_objects·save_map·해상도 intrinsics 스케일링)
    │   ├── td3_policy.py                # 28차원 상태 추출기 및 TD3 ONNX 엣지 추론 엔진
    │   ├── aruco_docking.py             # solvePnP 도킹 P-제어 (`10.0 cm`) + `/aruco/dock_trigger=False` 즉시 취소 + intrinsics 스케일링 + 10초 가드
    │   ├── onboard_yolo_decode.py       # 온보드 YOLO26n NCNN 출력 해석 (2D/3D 정규화 · 레터박스 · 클래스별 NMS, numpy만)
    │   ├── onboard_yolo_runtime.py      # 온보드 YOLO26n NCNN FP32 실행 (매니페스트 검사 · 스레드 환경 · 예열)
    │   ├── onboard_yolo_geometry.py     # 상자 하단 중심 지면 역투영 (지평선·거리·하단 잘림 가드 · 카메라 옆 장착 회전)
    │   ├── onboard_yolo_tracker.py      # 온보드 추적 (중앙값·EMA·TTL·3회 발행) · 실행별 marker_id · cached_objects JSON
    │   ├── onboard_yolo_supervisor.py   # heartbeat 단절 전환·복귀 히스테리시스 · 온도 감속
    │   ├── onboard_yolo_ncnn_node.py    # 온보드 YOLO26n 3단계 노드 (단절 중에만 2.5 Hz 탐지 → /semantic_map/cached_objects, `python3 -m`)
    │   ├── host_ai_pipeline.py          # YOLO26n(15 FPS 안정화) + Faster-Whisper(CUDA INT8) + Heartbeat 10Hz (`/host/enable_heartbeat`)
    │   ├── web_telemetry_node.py        # 통합 웹 관제 브리지 노드 (`http://localhost:8080`, host_station+Cartographer 자동 기동, SSE/MJPEG/D-Pad)
    │   ├── gas_sensor_node.py           # ADS1115 → EMA → /gas/level
    │   ├── ads1115_mq2.py               # ADS1115 드라이버 + MQ-2 계산 (ROS 비의존)
    │   ├── blackbox_recorder.py         # MicroSD 영상(/camera/image_raw)·CSV 기록 (Wi-Fi 송신 차단은 stream_gate_node 담당)
    │   ├── stream_gate_core.py          # Wi-Fi 송신 게이트 순수 상태 머신·카운터 (FailoverSupervisor 재사용, ROS 비의존)
    │   ├── stream_gate_node.py          # Wi-Fi 송신 게이트 노드 (/robot_local/* → raw bytes 중계·차단, /stream_gate/status 1 Hz)
    │   └── audio_capture_node.py        # arecord → /robot_local/audio/raw (stream_gate_node 중계)
    └── test/
        ├── test_ads1115_mq2.py          # ADS1115/MQ-2 단위 테스트 (8/8 PASS)
        ├── test_cbf_safety_shield.py    # 2-Circle Soft CBF-QP · mq2_escape · 초근접 클램프 · NaN·inf 안전 정지 · 가중치/경계 검사 · 분할 전 특성화 테스트 (107/108 passed)
        ├── test_codex_fixes_64.py       # GitHub Codex 리뷰 수정(#64): SHA-256 병합·TB3 회전/양방향 가드·폴리곤·low_obstacle·NaN 스탬프 동결·ID 비재사용 테스트 (7/7 PASS)
        ├── test_dataset_tools.py        # 온보드 YOLO 데이터셋 도구 테스트 (25/25 PASS)
        ├── test_dynamic_tracker.py      # 5 Hz/10 Hz CV+Harmonic IMM · 정적 벽체 필터·비유한 각도·자세·범위 밖 자세 스캔 테스트 (17/17 PASS)
        ├── test_dynamic_tracker_ch3_cache.py # 명시 시간 지평 Ch3 외삽 캐시 재사용 테스트 (1/1 PASS)
        ├── test_hybrid_recovery.py      # 2D ICP, TD3, Dual-ONNX 지연, Clearance-Gate, 실차 프로파일 · 각도 정규화 4종 테스트 (13/13 PASS)
        ├── test_lateral_stall_fixes.py  # 2-Circle 횡방향 특이점 · 회복 래치 · side-pin/진동 탈출 · 데드존 재검증 · 기억 만료/제어기·Method A·EMERGENCY_STOP·링크 복구 안전 정지 테스트 (57/57 PASS)
        ├── test_lidar_despike.py        # LiDAR despike 필터 손계산 스캔 고정 테스트 (1/1 PASS)
        ├── test_local_grid_planner.py   # RollingLocalGrid, A*, 축방향 스윕/시맨틱 비용맵 · 분할 전 특성화 · 메모리 배치 · 탈출 pop·측면 고착 테스트 (40/40 PASS)
        ├── test_nonfinite_followups_58.py # PR #1(#50) 5차 검수 후속: 비유한 사원수·teleop Twist·cb_gas·proposed fail-safe 기억·대형 angle_increment·트래커 비유한 시각·CBF 곱셈 오버플로 테스트 (32/32 PASS)
        ├── test_onboard_yolo_fit.py     # 온보드 YOLO 카메라 외부 파라미터 4-DOF(롤 포함) 맞춤 테스트 (8/8 PASS)
        ├── test_onboard_yolo_geometry.py # 온보드 YOLO 지면 역투영·롤·회전 테스트 (21/21 PASS)
        ├── test_onboard_yolo_node.py    # 온보드 YOLO 3단계 노드·제어기 캐시 계약 테스트 (19/19 PASS, rclpy)
        ├── test_onboard_yolo_replay.py  # 온보드 YOLO 수집 세션 재생 테스트 (9/9 PASS)
        ├── test_onboard_yolo_runtime.py # 온보드 YOLO NCNN 실행 모듈 테스트 (5/5 PASS)
        ├── test_onboard_yolo_supervisor.py # 온보드 YOLO 단절 전환·온도 감속 테스트 (9/9 PASS)
        ├── test_onboard_yolo_tools.py   # 온보드 YOLO NCNN 출력 해석 · 학습·내보내기 도구 테스트 (23/23 PASS)
        ├── test_onboard_yolo_tracker.py # 온보드 YOLO 추적·marker_id·발행 형식 테스트 (11/11 PASS)
        ├── test_phase4_batch_regression_fixes.py # Step A-2 ICP · CrossingLaneScheduler · Option 1 회귀 테스트 (17/17 PASS)
        ├── test_phase4_cvar_env.py      # 4-Ch CVaR 절차적 환경 테스트 (15/16 passed)
        ├── test_plot_scenario_routes_atlas.py # 클린 3단계 시나리오 아틀라스 로더·시드·잔해 일치 검증 테스트 (3/3 PASS)
        ├── test_policy_inputs.py        # 정책 입력 특성화: 빈 구간 채우기·근접 래치·2·5채널 패치·TD3 무효 광선 테스트 (12/12 PASS)
        ├── test_real_field_fixes.py     # 열린 코너 A* 기아 · ROTATE_ALIGN 히스테리시스 · RL-A* 가드 · ArUco 취소/intrinsics 테스트 (9/9 PASS)
        ├── test_recovery_controller_api.py # recovery_controller 공개 이름 re-export 계약 테스트 (1/1 PASS)
        ├── test_recovery_math.py        # normalize_angles 원소별 비트 동일 테스트 (1/1 PASS)
        ├── test_replot_learning_curves.py # 학습 곡선 이력 재작도 SHA-256 일치 및 시드 불일치 검증 테스트 (3/3 PASS)
        ├── test_review_fixes_63.py      # 외부 검토 수정(#63): _astar_pass_a 경계·scan_angles_finite_f32·0 간격 다광선 안전 정지 테스트 (35/35 PASS)
        ├── test_s2_api.py               # 수치 핫패스 3개 모듈 import·의존·시그니처 계약 테스트 (3/3 PASS)
        ├── test_s3_api.py               # 정책 추론 2개 모듈 import·의존·시그니처·state_dict·torch 없는 추론 계약 테스트 (8/8 PASS)
        ├── test_scan_range_validity.py  # LaserScan 유효 범위(REP 117): 제어기 범위 초과 → +inf · 연기 모델 불변 · 블랙박스 최솟값 테스트 (10/10 PASS)
        ├── test_semantic_controller.py  # 1ch/3ch/4ch ONNX 자동 판별, 시맨틱 캐시, 스위치 테스트 (4/4 PASS)
        ├── test_semantic_mapper.py      # 단안-LiDAR 투영, Eq.3 보정, Alg.1/2, intrinsics 스케일링 테스트 (18/18 PASS)
        ├── test_semantic_rl_env.py      # 3ch 관측 공간, Modality Dropout 테스트 (8/9 passed)
        └── test_stream_gate.py          # Wi-Fi 송신 게이트 순수 로직·상보성·rclpy 바이트 일치·QoS·즉시 재개/재차단·YAML 정합 테스트 (15/15 PASS)
```

</details>

---

## 8. 관련 문서 · 선행 특허 · 참고 문헌 · 라이선스

### 8.1 관련 문서 인덱스

> 처음 읽는 경우 **① 설계 → ② 알고리즘·결과 → ③ 차세대 고도화** 순서를 권장한다.

| 분류 | 문서 | 내용 |
| :--- | :--- | :--- |
| **① 설계** | [상세판 README](README_DETAILED.md) | 이 문서와 같은 절 구성의 상세판 |
| | [종합 설계 가이드북](docs/DISASTER_RECOVERY_GUIDEBOOK.md) | 전체 구조 · 동작 원리 · 상태 머신 |
| | [통합 구축 보고서](docs/Disaster_Recovery_TurtleBot3_Integration_Report.md) ([docx](docs/Disaster_Recovery_TurtleBot3_Integration_Report.docx)) | YOLO26n · 오디오 · ArUco 연동 구축 내역 |
| **② 알고리즘·결과** | [단계별 알고리즘·RL 변천사](docs/알고리즘_및_강화학습_기법_단계별_변천사.md) | Baseline → Phase 4 기법 총정리 |
| | [자율복귀 원리 해설·벤치마크](docs/재난환경_자율복귀_알고리즘_원리_해설_및_보고서.md) | 15종 150회 Clean A/B 결과 · Phase 3 시맨틱 · Phase 4 (`Step B-4` 100-Trial · Option 1 · 시맨틱 10-Trial) 종합 보고서 |
| | [2D 라이다 스캔매칭 보고서](docs/2D_라이다_스캔매칭_및_자율복귀_보고서.md) | ICP 오차 보정 · Layer-0 필터 · 시맨틱 투영 |
| **③ 차세대** | [Phase 4 재검증 연구설계·구현계획](docs/Phase4_재검증_연구설계_및_구현계획.md) | 코드·실측 기반 비판적 재검증, Soft-CBF-QP·CVaR-RL 수식 및 5자 Ablation 마스터 블루프린트 |
| | [Phase 4 후속 연구 검토·설계](docs/Phase4_후속_연구_방향_검토_및_설계.md) | GRU·World Model·Risk-Sensitive RL·Safety Shield 기술 타당성 및 로드맵 |
| | [시맨틱 SLAM·RL 재학습 보고서](docs/차세대_고도화_시맨틱_SLAM_및_RL_재학습_계획.md) | 논문 기반 Phase 3 설계·구현·시뮬 검증 완료 |
| **④ 설치·운용** | [WSL 네트워크 설정](docs/WSL_NETWORK_SETUP.md) | 미러드 네트워킹 · ROS 2 · CUDA |
| | [회로·카메라 캘리브레이션](docs/CIRCUIT_AND_CALIBRATION.md) | MQ-2 분압 회로 · 카메라 보정 ([`imx219_640x480_fullfov.yaml`](src/disaster_recovery/config/imx219_640x480_fullfov.yaml)) |
| | [ArUco 도킹 가이드](docs/TURTLEBOT3_ARUCO_GUIDE.md) | 마커 생성 (`10.0 cm`) · 도킹 절차 |
| | [필드 테스트 체크리스트](docs/FIELD_TEST_CHECKLIST.md) | 실행 순서 · 검증 항목 |
| | [실차 핵심 트러블슈팅 보고서](docs/TROUBLESHOOTING_REPORT.md) | ArUco `10.0 cm` · Full-FOV `1640:1232` (`530.0 px`) · 로컬 Wi-Fi 전환 · 온보드 LiDAR 페일세이프 |
| | [RPi 4 실기 ONNX 지연 벤치마크](benchmark_results/rpi4_onnx_latency_benchmark.json) | Raspberry Pi 4 Model B Rev 1.4 (`onnxruntime 1.19.2`) 실측 지연 JSON (`threads=1`: `2.405 ms`) |
| | [RPi 4 CBF-QP 고정 장면 지연 벤치마크](benchmark_results/rpi4_cbf_qp_latency_benchmark.json) | 좁은 복도 장면 RPi 4 `1.054 ms` / i9 `0.258 ms` ([i9 비교 JSON](benchmark_results/host_i9_10900x_cbf_qp_latency_benchmark.json), [측정 스크립트](scripts/rpi/bench_cbf_qp_latency.py)) |
| | [통합 웹 관제 브리지 노드](src/disaster_recovery/disaster_recovery/web_telemetry_node.py) | `http://localhost:8080` 웹 HUD ([`phase4_telemetry_hud.html`](src/disaster_recovery/web/phase4_telemetry_hud.html)) · 단일 명령 자동 기동 |
| **⑤ 이력·아카이브** | [변경 이력 (CHANGELOG)](CHANGELOG.md) | 2026-11-05 부터 누적 패치노트 |
| | [트러블슈팅 총정리](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md) | `#01` - `#60`·`#62`-`#65` 시도 내역 통합 (`#61` 예약) |
| | [붕괴건물 15회 분석 (초기)](docs/붕괴건물_15회_자율복귀_벤치마크_분석보고서.md) | 2026-11-13 초기 실패 원인 진단 |
| **⑥ 지식재산권** | [선행 특허 분석](docs/PATENT_ANALYSIS_AND_PRIOR_ART.md) | 선행 특허 · 진보성 분석 (v3.0) |

### 8.2 선행 특허 및 IP 분석

목적은 세 가지다: 이 프로젝트가 새로운지(신규성, Novelty), 기존 기술에서 쉽게 생각해 낼 수 없는지(진보성, Inventive Step), 기존 특허를 침해하지 않는지(침해 회피, FTO).
- 범위: 대한민국 특허청(KIPRIS)과 미국 특허청(USPTO)의 핵심 선행 특허 **13개 패밀리(14개 문헌)**
- `#02` 등록공보와 `#07` 공개공보는 같은 패밀리다.
- 상세 전문: [`docs/PATENT_ANALYSIS_AND_PRIOR_ART.md`](docs/PATENT_ANALYSIS_AND_PRIOR_ART.md)

<details>
<summary><strong>핵심 선행 특허 13개 패밀리 (14개 문헌) 비교표 펼쳐보기</strong></summary>

| # | 문헌 (출원인, 연도) | 핵심 내용 | 본 프로젝트의 차별점 / 회피설계 |
| :-: | :--- | :--- | :--- |
| 01 | [KR 10-2041139 B1](https://patents.google.com/patent/KR102041139B1/ko) (한국로봇융합연구원, 2019) | 드론을 이용한 중계기 설치 및 로봇 위치 인식 | 외부 중계기 없이 로봇 단독 온보드 연산으로 비상 정지·역추적 복귀 |
| 02 / 07 | [KR 10-2982472 B1](https://patents.google.com/patent/KR102982472B1/ko) · [KR 10-2025-0137210 A](https://patents.google.com/patent/KR20250137210A/ko) (금오공대 산학협력단, 2026) | 분리형 재난로봇 (등록공보 · 공개공보, 동일 패밀리) | 물리적 와이어 회수 장치 대신 단일 소형 로봇의 온보드 상태 머신 제어 |
| 03 | [KR 10-2174445 B1](https://patents.google.com/patent/KR102174445B1/ko) (경북대 산학협력단, 2020) | 다중 드론 네트워크 자가 복구 | 드론 재배치 대신 Heartbeat 3.0 s 타임아웃 즉시 제어권 차단 및 안전 귀환 |
| 04 | [KR 10-2251025 B1](https://patents.google.com/patent/KR102251025B1/ko) (한국로봇융합연구원, 2021) | 재난 구조 로봇 제어시스템 | 로봇 팔 동작 제한 대신 이동 로봇 주행 명령 선택(Command Mux) 구조 |
| 05 | [KR 10-2358427 B1](https://patents.google.com/patent/KR102358427B1/ko) (삼성물산, 2022) | 지능형 화재감지 소화용 로봇 | 복합 비상 신호 우선순위 및 가스 감지 시 진입 차단·안전 역추적 |
| 06 | [KR 10-2095630 B1](https://patents.google.com/patent/KR102095630B1/ko) (정용진, 2020) | 재난구호용 안내 로봇 | 스피커 안내 대신 VAD + Whisper 음성 인식 기반 구조 요청 검출 |
| 08 | [KR 10-2013-0045291 A](https://patents.google.com/patent/KR20130045291A/ko) (엔티리서치 외, 2013, 소멸) | 자율주행 이동로봇 및 주행 제어 방법 | 원격 제어 차단 + 가스(복귀)/음성(대기) 분리 + 우선순위 상태 머신 |
| 09 | [KR 10-1116033 B1](https://patents.google.com/patent/KR101116033B1/ko) (국방과학연구소, 2012) | 통신 단절 시 이동 궤적 역추적(Retrotraverse) | 단순 오도메트리 역추적의 휠 슬립 누적 오차를 2D LiDAR SVD ICP + 상보필터($`\alpha = 0.40`$)로 상쇄 |
| 10 | [US 8,122,982 B2](https://patents.google.com/patent/US8122982B2/en) (Foster-Miller / QinetiQ, 2012) | TALON 로봇 통신 두절 시 Retrotraverse | 동일 (+ 로컬 격자 `A*` 우회 · RL 블렌딩으로 신규 낙석 대응) |
| 11 | [KR 10-2242653 B1](https://patents.google.com/patent/KR102242653B1/ko) (KAIST, 2021) | 지상 로봇 움직임을 고려한 레이저 스캐너 매칭 | RPi 4에서 3.5 ms 내 수렴하는 초경량 SVD 2D ICP 폐루프 |
| 12 | [US 10,304,237 B2](https://patents.google.com/patent/US10304237B2/en) (NavVis GmbH, 2019) | 실시간 매핑·위치 추정 | 전역 지도 없이 키프레임 스캔 대조만으로 드리프트 보정 |
| 13 | [US 2017/0105592 A1](https://patents.google.com/patent/US20170105592A1/en) (iRobot, 2017) | 복수 마커 기반 도킹 스테이션 포즈 추정 | 단일 ArUco(4×4) + `solvePnP`(IPPE_SQUARE) + 270° 회전 보정 + Coupled P-Control, ±2 cm 도킹 |
| 14 | [KR 10-2602743 B1](https://patents.google.com/patent/KR102602743B1/ko) (KETI, 2023) | 영상분석 기반 충전단자 도킹 | 동일 (+ 10초 세이프티 가드) |

</details>

### 8.3 참고 문헌

구현의 바탕이 된 학술 문헌 **31편**(로봇 제어, 위치 추정, 안전 필터, 강화학습, SLAM, 비전, 도킹 분야)과 핵심 오픈소스 소프트웨어다.

<details>
<summary><strong>참고 문헌 전체 목록 (31편 · 3개 분야) 펼쳐보기</strong></summary>

#### 로봇 제어 · 위치 추정 · 경로 계획 · 안전 필터 · 동적 추적

1. Brooks, R. A. (1986). A robust layered control system for a mobile robot. *IEEE Journal on Robotics and Automation*, 2(1), 14-23. — 계층형 제어 구조
2. Borenstein, J., & Feng, L. (1996). Measurement and correction of systematic odometry errors in mobile robots. *IEEE Transactions on Robotics and Automation*, 12(6), 869-881. — 오도메트리 오차
3. Siegwart, R., Nourbakhsh, I. R., & Scaramuzza, D. (2011). *Introduction to Autonomous Mobile Robots* (2nd ed.). MIT Press.
4. Arun, K. S., Huang, T. S., & Blostein, S. D. (1987). Least-squares fitting of two 3-D point sets. *IEEE Transactions on Pattern Analysis and Machine Intelligence*, 9(5), 698-700. — SVD 강체 정합
5. Besl, P. J., & McKay, N. D. (1992). A method for registration of 3-D shapes. *IEEE Transactions on Pattern Analysis and Machine Intelligence*, 14(2), 239-256. — ICP
6. Lu, F., & Milios, E. (1997). Robot pose estimation in unknown environments by matching 2D range scans. *Journal of Intelligent and Robotic Systems*, 18(3), 249-275. — 2D 스캔 매칭
7. Elfes, A. (1989). Using occupancy grids for mobile robot perception and navigation. *Computer*, 22(6), 46-57. — 점유 격자 (`RollingLocalGrid`)
8. Hart, P. E., Nilsson, N. J., & Raphael, B. (1968). A formal basis for the heuristic determination of minimum cost paths. *IEEE Transactions on Systems Science and Cybernetics*, 4(2), 100-107. — `A*`
9. Coulter, R. C. (1992). *Implementation of the Pure Pursuit path tracking algorithm* (CMU-RI-TR-92-01). Carnegie Mellon University. — Pure Pursuit
10. Macenski, S., Singh, S., Martín, F., & Ginés, J. (2023). Regulated pure pursuit for robot path tracking. *Autonomous Robots*, 47, 685-694. — Regulated Pure Pursuit
11. Thrun, S., et al. (2006). Stanley: The robot that won the DARPA Grand Challenge. *Journal of Field Robotics*, 23(9), 661-692. — Stanley 조향 (터널 벤치마크 선형 횡오차 헤딩 제어 소각 근사 참고)
12. Ames, A. D., Xu, X., Grizzle, J. W., & Tabuada, P. (2017). Control Barrier Function Based Quadratic Programs for Safety Critical Systems. *IEEE Transactions on Automatic Control*. — 2-Circle Soft CBF-QP 실시간 안전 차폐 (Phase 4)
13. Blom, H. A. P., & Bar-Shalom, Y. (1988). The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients. *IEEE Transactions on Automatic Control*. — 5 Hz/10 Hz CV+Harmonic IMM 동적 장애물 추적 (Phase 4)
14. Fiorini, P., & Shiller, Z. (1998). Motion Planning in Dynamic Environments Using Velocity Obstacles. *The International Journal of Robotics Research*. — 시공간 교차·축방향 동적 회피 원리 (Phase 4)

#### 강화학습 · 모방학습 · Sim-to-Sim 전이

15. Fujimoto, S., van Hoof, H., & Meger, D. (2018). Addressing function approximation error in actor-critic methods. *Proceedings of ICML*, PMLR 80, 1587-1596. — TD3 (Baseline 국소 회피)
16. Schulman, J., Wolski, F., Dhariwal, P., Radford, A., & Klimov, O. (2017). Proximal policy optimization algorithms. *arXiv:1707.06347*. — PPO (Phase 2/4 Teacher)
17. Jiang, M., Grefenstette, E., & Rocktäschel, T. (2021). Prioritized level replay. *Proceedings of ICML*, PMLR 139, 4940-4950. — PLR 커리큘럼
18. Kumar, A., Fu, Z., Pathak, D., & Malik, J. (2021). RMA: Rapid motor adaptation for legged robots. *Robotics: Science and Systems (RSS)*. — 시계열 문맥 기반 능동 적응
19. Tobin, J., Fong, R., Ray, A., Schneider, J., Zaremba, W., & Abbeel, P. (2017). Domain randomization for transferring deep neural networks from simulation to the real world. *IEEE/RSJ IROS*, 23-30. — 도메인 무작위화 (Track B)
20. Ross, S., Gordon, G., & Bagnell, D. (2011). A reduction of imitation learning and structured prediction to no-regret online learning. *Proceedings of AISTATS*, PMLR 15, 627-635. — DAgger
21. Rusu, A. A., et al. (2016). Policy distillation. *International Conference on Learning Representations (ICLR)*. — Teacher→Student 증류

#### SLAM · 시뮬레이션 · 미들웨어 · 비전 · 음성 · 도킹

22. Hess, W., Kohler, D., Rapp, H., & Andor, D. (2016). Real-time loop closure in 2D LIDAR SLAM. *IEEE ICRA*, 1271-1278. — Cartographer
23. Macenski, S., & Jambrecic, I. (2021). SLAM Toolbox: SLAM for the dynamic world. *Journal of Open Source Software*, 6(61), 2783. — `slam_toolbox` (3D 증거 `/map`)
24. Macenski, S., Foote, T., Gerkey, B., Lalancette, C., & Woodall, W. (2022). Robot Operating System 2: Design, architecture, and uses in the wild. *Science Robotics*, 7(66), eabm6074. — ROS 2
25. Koenig, N., & Howard, A. (2004). Design and use paradigms for Gazebo, an open-source multi-robot simulator. *IEEE/RSJ IROS*, 2149-2154. — Gazebo
26. Redmon, J., Divvala, S., Girshick, R., & Farhadi, A. (2016). You only look once: Unified, real-time object detection. *IEEE CVPR*, 779-788. — YOLO 계열
27. Radford, A., Kim, J. W., Xu, T., Brockman, G., McLeavey, C., & Sutskever, I. (2023). Robust speech recognition via large-scale weak supervision. *Proceedings of ICML*, PMLR 202, 28492-28518. — Whisper
28. Garrido-Jurado, S., Muñoz-Salinas, R., Madrid-Cuevas, F. J., & Marín-Jiménez, M. J. (2014). Automatic generation and detection of highly reliable fiducial markers under occlusion. *Pattern Recognition*, 47(6), 2280-2292. — ArUco
29. Collins, T., & Bartoli, A. (2014). Infinitesimal plane-based pose estimation. *International Journal of Computer Vision*, 109(3), 252-286. — IPPE (`solvePnP`)
30. Zhang, Z. (2000). A flexible new technique for camera calibration. *IEEE Transactions on Pattern Analysis and Machine Intelligence*, 22(11), 1330-1334. — 카메라 캘리브레이션
31. 이은원, & 김진현 (2025). 장애물 정보를 포함한 SLAM 기반 실시간 환경 맵핑 알고리즘의 개발 및 구현. *로봇학회 논문지 (Journal of Korea Robotics Society)*, 20(2), 245-251. — 2D 시맨틱 SLAM 마커 승격·오버레이 (Phase 3 기반)

</details>

**소프트웨어**:
- AI · 추론: [Ultralytics YOLO](https://github.com/ultralytics/ultralytics) (YOLO26n) · [faster-whisper](https://github.com/SYSTRAN/faster-whisper) (CTranslate2 INT8) · [ONNX Runtime](https://onnxruntime.ai/) · [PyTorch](https://pytorch.org/)
- 비전 · 렌더링: [OpenCV](https://opencv.org/) · [VirtualGL](https://virtualgl.org/)

---

### 8.4 라이선스

[Apache License 2.0](LICENSE) © 2026 Jongwoo Ro (Kyungpook National University)

---

[^brooks1986]: Brooks, R. A. (1986), *A robust layered control system for a mobile robot*, IEEE Journal on Robotics and Automation, 2(1), 14-23.
    제어를 여러 계층으로 나누고, 위 계층이 끊겨도 아래의 반사·생존 계층이 혼자서 로봇을 유지하게 하는 포섭(Subsumption) 계층형 제어 원리다.
    이 시스템에서는 자율복귀 제어 루프를 모두 RPi 4 안에서 완결했다. 그래서 Host PC와 통신이 끊겨도 생존 복귀는 독립적으로 동작한다.

[^redmon2016]: Redmon, J., Divvala, S., Girshick, R., & Farhadi, A. (2016), *You only look once: Unified, real-time object detection*, IEEE CVPR, 779-788.
    객체 위치 회귀와 클래스 분류를 단일 순전파 네트워크로 통합해 실시간 객체 탐지를 달성한 YOLO 패러다임이다.
    본 시스템에서는 Host PC 관제 파이프라인에서 `YOLO26n`(GPU FP16, 최대 15 FPS)으로 조난자·저상 장애물을 실시간 탐지하고 시맨틱 지도에 투영한다.

[^radford2023]: Radford, A., Kim, J. W., Xu, T., Brockman, G., McLeavey, C., & Sutskever, I. (2023), *Robust speech recognition via large-scale weak supervision*, Proceedings of ICML, PMLR 202, 28492-28518.
    대규모 약지도 다국어 음성 학습으로 잡음 환경에서도 강인한 음성 인식을 수행하는 Whisper 모델이다.
    본 시스템에서는 `Faster-Whisper`(CUDA INT8, CPU 자동 폴백)로 온보드 USB 마이크 구조 요청 음성을 실시간 인식해 `/disaster/audio_alert`를 발행한다.

[^hess2016]: Hess, W., Kohler, D., Rapp, H., & Andor, D. (2016), *Real-time loop closure in 2D LIDAR SLAM*, IEEE ICRA, 1271-1278.
    서브맵과 분기한정(Branch-and-Bound) 스캔 매칭으로 실시간 루프 폐쇄를 수행하는 2D LiDAR SLAM(Cartographer) 알고리즘이다.
    본 시스템에서는 Host PC 관제·시맨틱 지도 생성 시 `/map` 실시간 점유 격자 백엔드로 사용한다.

[^macenski2021]: Macenski, S., & Jambrecic, I. (2021), *SLAM Toolbox: SLAM for the dynamic world*, Journal of Open Source Software, 6(61), 2783.
    포즈 그래프 최적화(로봇 위치 기록 전체를 한꺼번에 맞추는 계산)와 지도 저장·불러오기(직렬화)를 지원하는 ROS 2 표준 2D SLAM 프레임워크(`slam_toolbox`)다.
    본 시스템에서는 3D Gazebo 벤치마크 증빙 녹화 시 실시간 `/map` 생성 및 RViz2 시각화에 활용한다.

[^macenski2023]: Macenski, S., Singh, S., Martín, F., & Ginés, J. (2023), *Regulated pure pursuit for robot path tracking*, Autonomous Robots, 47, 685-694.
    곡률 반비례 감속과 근접 장애물 속도 조절을 결합해 Pure Pursuit의 급회전 이탈을 억제하는 경로 추종 기법이다.
    본 시스템에서는 `BACKTRACKING_HYBRID`에서 Lookahead $`L_d = \mathrm{clip}(d_{\text{target}}, 0.25, 0.45)\,\text{m}`$ 및 $`v_{\text{reg}}`$ 계산으로 명목 추종 속도를 생성한다.

[^arun1987]: Arun, K. S., Huang, T. S., & Blostein, S. D. (1987), *Least-squares fitting of two 3-D point sets*, IEEE Transactions on Pattern Analysis and Machine Intelligence, 9(5), 698-700.
    두 점군 사이의 최소제곱 강체 변환(회전·병진)을 특이값 분해(SVD)로 닫힌 해(Closed-form)로 구하는 정합 기법이다.
    본 시스템에서는 저장 경유지 스캔과 현재 2D LiDAR 스캔의 SE(2) 오프셋을 RPi 4에서 저지연 SVD ICP로 산출하는 핵심 커널로 사용한다.

[^besl1992]: Besl, P. J., & McKay, N. D. (1992), *A method for registration of 3-D shapes*, IEEE Transactions on Pattern Analysis and Machine Intelligence, 14(2), 239-256.
    최근접 점 대응과 강체 변환 추정을 반복해 점군 정합 오차를 수렴시키는 ICP(Iterative Closest Point) 알고리즘이다.
    본 시스템에서는 경유지 `45 cm` 이내 진입 시 2D 스캔 정합에 적용하고, `Step A-2`에서는 순수 관측 지표로 오염 스캔과 정상 스캔의 정합 가드를 2분기한다.

[^garrido2014]: Garrido-Jurado, S., Muñoz-Salinas, R., Madrid-Cuevas, F. J., & Marín-Jiménez, M. J. (2014), *Automatic generation and detection of highly reliable fiducial markers under occlusion*, Pattern Recognition, 47(6), 2280-2292.
    부분 가림과 조명 변화에서도 높은 식별 신뢰도를 제공하는 이진 정방형 기준 마커(ArUco) 생성·검출 기법이다.
    본 시스템에서는 베이스캠프 복귀 종말 단계(`0.5 m` 이내)에서 `ID 0` 마커 기반 `±2 cm` 정밀 도킹 기준으로 사용한다.

[^collins2014]: Collins, T., & Bartoli, A. (2014), *Infinitesimal plane-based pose estimation*, International Journal of Computer Vision, 109(3), 252-286.
    평면 표적의 호모그래피 미소 변형 해석으로 단일 카메라 6-DoF 자세를 빠르고 정확하게 추정하는 IPPE 알고리즘이다.
    본 시스템에서는 `aruco_docking.py`의 `cv2.SOLVEPNP_IPPE_SQUARE`로 ArUco 마커의 거리($`Z`$), 횡오차($`X`$), 요각을 실시간 추정한다.

[^schulman2017]: Schulman, J., Wolski, F., Dhariwal, P., Radford, A., & Klimov, O. (2017), *Proximal policy optimization algorithms*, arXiv:1707.06347.
    클리핑된 대리 목적함수로 정책 갱신 폭을 제한해 대규모 병렬 시뮬레이션에서 안정적으로 수렴하는 온-폴리시 강화학습 알고리즘이다.
    본 시스템에서는 V100 GPU 병렬 절차적 환경에서 Phase 2-4 Context-RL Teacher(4-Ch CPPO 포함)를 학습하는 기반 최적화기로 사용한다.

[^ross2011]: Ross, S., Gordon, G., & Bagnell, D. (2011), *A reduction of imitation learning and structured prediction to no-regret online learning*, Proceedings of AISTATS, PMLR 15, 627-635.
    학생 정책이 직접 방문한 상태에서 전문가 행동을 반복 수집해 공변량 이동(Covariate Shift)을 해소하는 DAgger 모방학습 알고리즘이다.
    이 시스템에서는 시드 3개로 학습한 순환 신경망 교사 모델(3-Seed Recurrent Teacher)들의 합의 행동을, RPi 4용 가벼운 정적 ONNX 학생 모델(x86 CPU `0.036-0.124 ms`, RPi 4 실측 `2.405 ms`)로 옮기는(증류) 데 쓴다.

[^ames2017]: Ames, A. D., Xu, X., Grizzle, J. W., & Tabuada, P. (2017), *Control Barrier Function Based Quadratic Programs for Safety Critical Systems*, IEEE Transactions on Automatic Control.
    제어 장벽 함수 조건 $`\dot{h} + \gamma h \ge 0`$을 선형 제약으로 둔 2차 계획법(CBF-QP)이다. 원래 제어 명령을 최소한으로만 고쳐서, 안전한 상태 집합 안에 계속 머물도록(전방 불변) 보장한다.
    이 시스템에서는 TurtleBot3 Burger를 앞·뒤 두 원으로 덮고, 원·장애물 쌍마다 독립 완화 변수를 둬서 10 Hz 실시간 안전 필터로 구현했다. 평균 풀이 시간 `0.424 ms`는 i9-10900X Gazebo 시뮬레이션 호스트에서 주행 중에 잰 값이다. RPi 4에서는 정해 둔 장면을 반복하는 측정만 했고, 좁은 복도 장면 평균이 `1.054 ms`(같은 장면 i9 `0.258 ms`)였다. 실제 주행 중 지연은 아직 재지 않았다.

[^blom1988]: Blom, H. A. P., & Bar-Shalom, Y. (1988), *The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients*, IEEE Transactions on Automatic Control.
    마르코프 전환 확률로 복수 운동 모델의 상태 추정과 모드 확률을 상호 혼합·갱신하는 IMM 추적 필터다.
    본 시스템에서는 5 Hz `LDS-01` 스캔 동기 갱신과 10 Hz 비파괴 외삽의 CV+Harmonic 2-모델 경량 구조로 구현해 결정론 단위 테스트 기준 `4.5 s` 장기 예측 FDE `23.7 mm`(`crossfire`형) / `8.75 cm`(`gauntlet`형)를 달성했다.

[^fiorini1998]: Fiorini, P., & Shiller, Z. (1998), *Motion Planning in Dynamic Environments Using Velocity Obstacles*, The International Journal of Robotics Research.
    이동 장애물과의 상대 속도 공간에서 충돌 유발 속도 집합(Velocity Obstacle)을 배제해 동적 시공간 회피를 계획하는 원리다.
    본 시스템에서는 개구부 폭과 진행·장애물 주축 내적만으로 협소 횡단(`CrossingLaneScheduler`)과 광폭 축방향 스윕 `A*`로 자동 분기한다.

[^lee2025]: 이은원, & 김진현 (2025), *장애물 정보를 포함한 SLAM 기반 실시간 환경 맵핑 알고리즘의 개발 및 구현*, 로봇학회 논문지 (Journal of Korea Robotics Society), 20(2), 245-251.
    카메라 객체 탐지와 2D LiDAR 거리 정보를 결합해 SLAM 지도 위에 시맨틱 장애물 마커를 승격·저장하는 프레임워크다.
    본 시스템에서는 수식 (3) 오타(`X·f_y → Y·f_y`) 정정, 270° CCW 역변환, `+0.25 m` 전경 클러스터링 및 통신 단절 대비 온보드 캐시로 확장 적용했다.

[^xue2024]: Xue, F., Chang, Y., Wang, T., Zhou, Y., & Ming, A. (2024), *Indoor Obstacle Discovery on Reflective Ground via Monocular Camera*, arXiv:2401.01445. [arXiv](https://arxiv.org/abs/2401.01445)
    반사가 심한 실내 바닥에서 단안 카메라로 장애물을 찾는 연구이며, ORG(Obstacle on Reflective Ground) 데이터셋을 공개했다.
    본 시스템에서는 온보드 YOLO26n의 저상 장애물(`low_obstacle`) 학습 데이터로 ORG의 장애물 마스크를 상자로 바꿔 썼다.

[^stopel2026]: Stopel, M., Smyk, E., & Radtke, K. (2026), *Comparative Performance and Edge Deployment of Quantized YOLO Architectures for Wind Turbine Defect Detection*, Energies, 19(21), 5292. [doi:10.3390/en19215292](https://doi.org/10.3390/en19215292)
    경량 YOLO(YOLOv8·YOLO11·YOLO26)를 Raspberry Pi 4에 배포해 정확도·속도·메모리를 비교했다. 이 CPU에서는 혼합 INT8/FP16 양자화 모델이 FP32보다 1.5-2.2배 느렸다.
    본 시스템에서는 RPi 4 온보드 YOLO26n을 양자화하지 않은 FP32로 돌리는 근거로 썼다.

[^abaza2026]: Abaza, B. F., Staicu, A.-A., & Doicin, C. V. (2026), *Lightweight Semantic-Aware Route Planning on Edge Hardware for Indoor Mobile Robots: Monocular Camera–2D LiDAR Fusion with Penalty-Weighted Nav2 Route Server Replanning*, Sensors, 26(7), 2232. [doi:10.3390/s26072232](https://doi.org/10.3390/s26072232) · [GitHub](https://github.com/bogdan-abaza/nav2-semantic-route-server)
    Raspberry Pi 5 CPU에서 ROS 2 + YOLO26 NCNN(416 입력)으로 물체를 찾아 지도에 올리는 실내 로봇 경로 계획이다. 위치는 중앙값 창으로 안정화하고, 3번 이상 탐지된 물체만 지도에 남긴다.
    본 시스템에서는 온보드 YOLO26n의 NCNN 416 입력, 3회 탐지 후 캐시 반영, 추적 만료값(`5 s`)을 이 연구에서 가져왔다. LiDAR 융합(ASF)은 LiDAR 평면보다 낮은 물체를 지우므로 쓰지 않았다.
