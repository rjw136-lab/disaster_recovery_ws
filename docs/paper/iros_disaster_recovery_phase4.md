# 통신 단절 및 유해가스 재난 환경에서 4채널 비퇴행 문맥 강화학습, 2-원 연성 제어 장벽 함수 및 시공간 동적 스케줄링 기반 실내 이동 로봇의 온보드 자율 복귀 시스템

**Onboard Autonomous Retro-Traversal and Safe Recovery for Resource-Constrained Indoor Mobile Robots via Non-Regressive 4-Channel Context-RL, 2-Circle Soft CBF-QP, and Spatio-Temporal Scheduling**

**저자:** 노종우 (Jongwoo Ro)$^{1}$  
**소속:** $^{1}$경북대학교 (Kyungpook National University)  
GitHub: https://github.com/rjw136-lab/disaster_recovery_ws  
**형식:** IEEE/RSJ IROS Conference Technical Report (`ieeeconf` / `IEEEtran` 2-Column 대응 마크다운 판본)

---

## 국문 초록 (Korean Abstract)

지진, 건물 붕괴, 연기 및 가연성 가스 누출이 동반되는 실내 재난 현장에서는 무선 통신 단절이 빈번히 발생하며, 원격 관제 의존형 탐사 로봇은 즉시 고립된다. 본 논문은 외부 관제 링크 상실(Heartbeat $3.0\,\text{s}$ 초과) 또는 유해가스 검출(MQ-2 위험도 $\ge 0.40$) 시 Raspberry Pi 4 온보드 연산만으로 베이스캠프까지 안전하게 귀환하는 TurtleBot3 Burger 기반 자율 복귀 시스템(Phase 4)을 제안한다. 기존 오도메트리 역추적과 단일 평면 2D LiDAR($z=0.171\,\text{m}$, $5\,\text{Hz}$) 기반 기법이 겪는 2차 낙석 폐쇄, 스캔 평면 하부 저상 장애물 및 가스 비가시성, 협소 통로 측면 스침 충돌, 왕복 교차 장애물 회피 실패 문제를 해결하기 위해 5대 핵심 기술을 통합하였다. 첫째, 동결된 Phase 2-B 1채널 백본 위에 전방위 $12\times 12\times 4$ 에고 패치와 16스텝 시계열($1120$차원)을 결합한 `frozen_residual` 4채널 Context-RL 정책을 설계하여 비시맨틱·비동적 구간에서 완전한 수치적 비퇴행($\text{max\_abs\_diff}=0.0$)을 보장하고, Tesla V100 환경에서 조건부 위험가치(CVaR-PPO), PID 라그랑주 승수 및 비용 가중 DAgger 증류로 경량 ONNX 모델($403.8$에서 $574.2\,\text{KB}$)을 추출하였다. 둘째, 차체 전·후방 2-원 커버링($l_f=+0.020\,\text{m}$, $l_r=-0.060\,\text{m}$, $r_c=0.098\,\text{m}$)과 쌍별 독립 완화 변수를 적용한 2-Circle Soft CBF-QP를 Pure-NumPy $2\times 2$ 주-쌍대 활성집합(PDAS) 해법으로 구현하여 평균 $0.407\,\text{ms}$(최대 $1.941\,\text{ms}$) 내 실시간 안전 투영을 달성하였다. 셋째, $5\,\text{Hz}$ 스캔 동기 갱신과 $10\,\text{Hz}$ 비파괴 외삽을 결합한 감쇠 등속(CV)+1차원 조화(Harmonic) 상호작용 다중 모델(IMM) 추적기와 정적 벽체 조각 공선성 필터를 도입하였다. 넷째, 개구부 폭과 주축 내적 기하 조건만으로 협소 횡단 2차원 측면 레인 스케줄러(`CrossingLaneScheduler`)와 광폭 회랑 축방향 스윕 연성 비용맵($w_{\text{band}}=3.8$)을 자동 분기하였다. 다섯째, 시뮬레이션 파라미터 참조를 배제한 순수 관측 2분기 2D LiDAR 특이값 분해(SVD) ICP와 단안 RGB-LiDAR 투영 시맨틱 캐시 및 $10.0\,\text{cm}$ 단일 ArUco `solvePnP` 도킹을 결합하였다. Gazebo 11 기반 15대 재난 시나리오 150회 전수 평가에서 제안 시스템은 엄격 무충돌 복귀율 $84.0\%$($126/150$)를 달성하여 Phase 3($64.0\%$) 대비 $+20.0\%\text{p}$ 향상($p=1.18\times 10^{-4}$) 및 전체 충돌 $77.8\%$ 감소($54\to 12$건, $p=4.07\times 10^{-9}$)를 입증하였다. 또한 100회 동적·강건성 평가($89.0\%$, 안정화 후 동적 $31/40$, 강건성 $59/60$ 무충돌)와 시맨틱 10회 평가(Sim·Real TB3 트랙 각 $10/10$)를 통과하였다. 실물 TurtleBot3 Burger(Raspberry Pi 4)에서는 온보드 ONNX 추론 지연 평균 $2.405\,\text{ms}$($\text{p95}=5.258\,\text{ms}$) 실측과 1차 실내 실주행 트러블슈팅 패치를 완료하였으며, 다회차 정량 실차 필드 벤치마크는 후속 과제로 남긴다.

## Abstract

Indoor disaster environments involving structural collapse, smoke, and gas leaks frequently sever wireless links, stranding teleoperated robots. This paper presents an onboard autonomous retro-traversal and safe recovery system (Phase 4) on a TurtleBot3 Burger that returns to base camp solely on a Raspberry Pi 4 upon communication loss ($3.0\,\text{s}$ heartbeat timeout) or gas detection (MQ-2 level $\ge 0.40$). To overcome secondary rockfalls, sub-scan low-lying obstacles and invisible gas hazards under a $5\,\text{Hz}$ 2D LiDAR ($z=0.171\,\text{m}$), narrow-corridor grazing collisions, and reciprocating dynamic obstacles, we integrate five components: (1) a $1120$-D `frozen_residual` 4-channel Context-RL policy distilled via Dual-Track CVaR-PPO, PID Lagrangian updates, Prioritized Level Replay, and cost-weighted DAgger into compact ONNX models ($403.8$--$574.2\,\text{KB}$) with exact zero-input non-regression ($\text{max\_abs\_diff}=0.0$); (2) a front/rear 2-Circle Soft CBF-QP safety shield solved via a Pure-NumPy $2\times 2$ Primal-Dual Active Set method in $0.407\,\text{ms}$ mean ($1.941\,\text{ms}$ max); (3) a $5\,\text{Hz}$ scan-gated, $10\,\text{Hz}$ non-destructively extrapolated damped-CV and 1D Harmonic IMM tracker with a static wall-fragment collinearity filter; (4) geometry-conditioned spatio-temporal avoidance branching between a 2D lateral `CrossingLaneScheduler` and an axial-sweep A\* soft costmap; and (5) pure-observation two-branch 2D SVD ICP drift correction coupled with cached monocular-LiDAR semantic A\* and $10.0\,\text{cm}$ ArUco `solvePnP` docking. Across 150 Gazebo 11 trials over 15 disaster scenarios, Phase 4 achieves $84.0\%$ strict collision-free recovery ($+20.0\%\text{p}$ over Phase 3, $p=1.18\times 10^{-4}$) while cutting collisions by $77.8\%$ ($p=4.07\times 10^{-9}$), alongside $89.0\%$ in 100 dynamic/robustness trials and $10/10$ in semantic trials. On a physical TurtleBot3 Burger (Raspberry Pi 4), onboard ONNX latency averages $2.405\,\text{ms}$ ($\text{p95}=5.258\,\text{ms}$) with first-pass indoor field patches verified; multi-trial quantitative physical benchmarks remain future work.

**Keywords:** Disaster Robotics, Autonomous Retro-Traversal, Control Barrier Functions, Safe Reinforcement Learning, Interacting Multiple Model, Semantic SLAM, Edge Computing

---

## I. 서론 (Introduction)

지진에 의한 건물 붕괴, 지하 터널 사고, 화재 연기 및 가연성 가스 누출이 복합적으로 발생하는 실내 재난 환경에서는 철근 콘크리트 차폐와 다중 경로 페이딩으로 인해 무선 통신망이 쉽게 두절된다. 원격 조종자나 외부 관제 서버에 의존하는 이동 로봇은 통신이 끊기는 즉시 제어 불능 상태로 현장에 고립되어 탐색 데이터와 기체를 모두 상실한다. 따라서 상위 관제 계층이 중단되더라도 로봇 내부 임베디드 제어기만으로 생존 및 귀환 루프를 독립 마감하는 포섭 아키텍처(Subsumption Architecture) [1] 기반의 온보드 자율 복귀 기술이 필수적이다.

그러나 저전력 소형 차동구동 플랫폼인 TurtleBot3 Burger(Raspberry Pi 4 4GB, 단안 CSI 카메라, $5\,\text{Hz}$ 2D 평면 LiDAR LDS-01 탑재) 환경에서 기존의 단순 경유지 역추적(Retro-traverse)과 평면 레이저 스캔에만 의존할 경우 다음 4가지 구조적 한계가 발생한다.

1. **2차 붕괴 낙석 및 U자형 고립 함정:** 진입(Outbound) 당시 개방되어 있던 통로가 통신 단절 이후 낙하한 3차원 암석 잔해나 막다른 포켓 지형으로 봉쇄될 때, 단순 후입선출(LIFO) 오도메트리 역추적이나 국소 반응형 회피만으로는 장기 우회 경로를 생성하지 못하고 정체된다.
2. **스캔 평면 하부 저상 장애물 및 가스·조난자 비가시성:** LDS-01 센서는 지면으로부터 $z=0.171\,\text{m}$ 높이에 수평 장착되며 $0.12\,\text{m}$ 미만의 근접 사각지대를 갖는다. 이로 인해 높이 $0.17\,\text{m}$ 미만의 저상 잔해($h=0.095\,\text{m}$ 등)와 비가시적 유해가스 구역은 2D LiDAR 점군에 전혀 관측되지 않으며, 통신 단절 이후에는 호스트 GPU 기반 객체 탐지 결과도 실시간 수신할 수 없다.
3. **협소 통로 측면 스침 충돌 및 근접 사각지대 오독:** 문틀 폭 약 $0.28\,\text{m}$ 수준의 협소 구간과 시케인(Chicane) 코너를 통과할 때 차체 전·후방 회전 반경 비대칭과 바퀴 미끄러짐이 결합되어 측면 스침 충돌(`lidar_collision`)이 다발한다. 실제로 본 연구의 선행 단계인 Phase 3(Option 2) 150회 전수 감사에서 물리적 기지 도착률은 $94.0\%$($141/150$)에 달했으나, 복귀 중 스침 충돌 53건으로 인해 엄격 무충돌 성공률은 $64.0\%$($96/150$)에 머물렀다.
4. **주기적 왕복 및 협소 게이트 교차 동적 장애물:** 협소한 개구부를 횡방향으로 왕복하는 동적 장애물(`dynamic_crossfire_alley`)이나 회랑 주축을 따라 정면 왕복하는 장애물(`dynamic_gauntlet`) 환경에서, 단순 일시 정지(`DYNAMIC_HOLD`)나 등속 직선 외삽만으로는 시공간 통과 창(Safe Launch Window)을 확보하지 못해 선행 Phase 2-B 및 Phase 3 모두 교차 협곡 엄격 무충돌 성공률 $0/10$을 기록하였다.

위 4대 한계를 동시에 해결하기 위해 본 연구는 저장소 `disaster_recovery_ws`의 최종 통합 단계인 **Phase 4 온보드 자율 복귀 아키텍처**를 제안한다. 본 논문의 핵심 기여(Contributions)는 다음 5가지로 요약된다.

1. **완전 비퇴행 4채널 Context-RL 및 V100 Dual-Track 안전 증류:** 동결된 Phase 2-B 1채널 백본에 전-탄젠트(Pre-Tanh) 영-게이트 잔차 어댑터를 결합한 $1120$차원 4채널(`Ch0` LiDAR, `Ch1` 저상 장애물, `Ch2` 가스·조난자, `Ch3` 동적 예측 투영) 정책을 설계하여 `Ch1=Ch2=Ch3=0` 구간에서 $\text{max\_abs\_diff}=0.0$의 엄밀한 수치적 비퇴행을 보장하고, CVaR-PPO + PID Lagrangian + PLR + 비용 가중 DAgger 증류로 Raspberry Pi 4에서 평균 $2.405\,\text{ms}$에 추론되는 경량 ONNX 정책을 구현하였다.
2. **전·후방 2-Circle Soft CBF-QP 실시간 안전 차폐:** TurtleBot3 Burger 차체 기하를 정확히 반영한 비대칭 전·후 2-원 커버링과 쌍별 독립 완화 변수를 도입하고, 완화 변수를 해석적으로 소거한 Pure-NumPy $2\times 2$ PDAS(Semismooth Newton) 해법과 횡방향 특이점 완화, 초근접 광선 래치, 데드존 보상 후 재검증을 결합해 평균 $0.407\,\text{ms}$ 내 안전 제어를 달성하였다.
3. **5 Hz/10 Hz 비파괴 외삽 CV+Harmonic IMM 및 정적 벽체 공선성 필터:** $5\,\text{Hz}$ 저주파 LiDAR 스캔 타임스탬프 게이팅과 $10\,\text{Hz}$ 제어 주기 비파괴 외삽을 분리하고, 2차원 주성분 분석(PCA) 주축 기반 등속+1차원 조화 운동 혼합 예측과 정적 벽체 조각 공선성 기각 필터를 결합해 시맨틱 10-Trial 정적 환경 동적 오탐을 $0$건으로 억제하면서 $4.5\,\text{s}$ 장기 예측 오차 $4.4\,\text{mm}$(`crossfire`형)를 확보하였다.
4. **기하 조건부 시공간 회피 자동 분기:** 시나리오명이나 전역 좌표 하드코딩 없이 로컬 격자 개구부 폭($<1.85\,\text{m}$)과 경로-장애물 주축 내적만으로 협소 개구부 2차원 측면 레인 위상 스케줄러(`CrossingLaneScheduler`)와 광폭 회랑 축방향 스윕 연성 비용맵($w_{\text{band}}=3.8$)을 자동 전환하였다.
5. **순수 관측 2분기 2D SVD ICP 및 대규모 시뮬레이션·실기 지연 분리 검증:** 시뮬레이션 전용 변수 참조를 완전히 제거한 순수 센서·정합 지표 기반 2분기 2D ICP, 통신 단절 전 캐싱된 단안-LiDAR 시맨틱 A\*, $10.0\,\text{cm}$ 단일 ArUco `solvePnP` 도킹을 통합하고, Gazebo 11 대규모 정량 벤치마크(150-Trial, 100-Trial, 시맨틱 10-Trial)와 실물 Raspberry Pi 4 온보드 지연 실측 및 1차 실내 주행 디버깅 결과를 엄격히 구분하여 검증하였다.

> *(Fig. 1: LaTeX 판본에서는 실물 순정 TurtleBot3 Burger 센서 배치 및 2-Circle Soft CBF-QP 차체 근사 기하 TikZ 벡터 도식으로 제공됨)*
*Fig. 1. 실물 순정 TurtleBot3 Burger 센서 배치 및 2-Circle Soft CBF-QP 차체 근사 기하 도식 (LaTeX TikZ 벡터 제공).*

---

## II. 관련 연구 (Related Work)

### 2.1 통신 단절 자율 복귀 및 오도메트리 보정
통신 두절 상황에 대응하기 위한 기존 재난 로봇 특허 및 시스템은 드론을 이용해 무선 중계기를 투하·배치하거나(`KR 10-2041139 B1`), 다중 무인기 네트워크 토폴로지를 재배치하여 통신망을 복구하는 방식(`KR 10-2174445 B1`), 혹은 메인 로봇과 분리 로봇 사이를 물리적 와이어로 연결해 회수하는 기계식 구조(`KR 10-2982472 B1`)를 채택해 왔다. 그러나 이러한 외부 인프라 및 부가 기구 방식은 협소 붕괴 건물 내부의 단선·걸림 위험과 중량 제약으로 인해 $15\,\text{W}$ 미만 소형 플랫폼에 적용하기 어렵다. 한편 국방 및 폭발물 처리 로봇 분야에서 제안된 오도메트리 역추적(Retro-traverse) 기법(`KR 10-1116033 B1`, `US 8,122,982 B2`)은 차동구동 로봇의 체계적·비체계적 바퀴 슬립 오차 [2], [3]가 복귀 내내 누적되어 제자리 회전 오차 $5^\circ$만으로도 $5\,\text{m}$ 주행 후 약 $43\,\text{cm}$의 횡방향 이탈을 유발한다.

점군 정합을 통한 드리프트 억제 연구로는 SVD 닫힌 해 강체 변환 [4], 반복 최근접 점(ICP) [5], 2D 거리 스캔 매칭 [6] 및 연속 지도 기반 위치 추정(`KR 10-2242653 B1`, `US 10,304,237 B2`)이 널리 연구되었다. 본 시스템은 전역 SLAM 지도나 고비용 3D LiDAR 없이 $0.30\,\text{m}/25^\circ$ 간격의 경유지 키프레임 스캔만을 대조하는 경량 2D SVD ICP와 상보필터($\alpha=0.40$)를 사용하며, 특히 연기 산란 입자에 의한 거짓 정합과 무연기 환경의 $30\,\text{cm}$급 드리프트 보정을 순수 관측 지표(`spike_ratio`, `inlier_ratio`, `mean_err`)만으로 양립시키는 2분기 가드를 도입한 점에서 기존 기법과 구별된다.

### 2.2 로컬 경로 계획 및 안전 강화학습 결합
점유 격자 지도 [7] 상의 최소 비용 휴리스틱 탐색인 A\* [8]와 Pure Pursuit [9], 곡률 기반 선속도 조절을 도입한 Regulated Pure Pursuit [10], 횡오차 조향 법칙인 Stanley 제어 [11]는 정적·준정적 경로 추종의 표준 기법이다. 최근에는 전통 로컬 플래너와 심층 강화학습(DRL) [15], [16]을 거리 여유도에 따라 선택·전환하는 하이브리드 구조(`EP 4524678 B1`)와 시계열 적응 문맥 인코더 [18], 우선순위 레벨 리플레이(PLR) [17], 도메인 무작위화 [19], 정책 증류 [21] 및 DAgger [20] 결합이 활발히 연구되고 있다.

그러나 다채널 위험 정보(저상 장애물·가스·동적 예측)를 추가하여 정책 신경망을 미세조정할 때 기존 1채널 무장애물 주행 성능이 저하되는 망각·퇴행 문제가 빈번히 발생한다(본 연구 초기 3채널 미세조정 시 엄격 무충돌률 $64.0\%\to 58.0\%$ 하락). 본 연구는 동결된 1채널 백본 위에 영-게이트 Pre-Tanh 잔차 어댑터를 직렬 결합하여 추가 채널이 비활성일 때 기존 정책과의 출력 오차를 정확히 $0.0$으로 보존하고, 조건부 위험가치(CVaR) 꼬리 비용 제약과 비용 가중 DAgger 증류를 결합함으로써 단순 플래너 스위칭(`EP 4524678 B1`)의 불연속성과 정책 퇴행을 동시에 해소하였다.

### 2.3 제어 장벽 함수(CBF-QP) 및 동적 장애물 예측·회피
안전 필수 제어 분야에서 Ames 등 [12]의 제어 장벽 함수 기반 2차 계획법(CBF-QP)은 명목 제어 입력을 최소한으로 수정하여 안전 집합의 전방 불변성(Forward Invariance)을 보장한다. 그러나 차동구동 로봇 중심에 단일 원 장벽을 두면 각속도 $\omega$에 대한 상대 차수(Relative Degree)가 사라져 조향 회피가 불가능하고, 단일 전방 오프셋 원만 두면 후방 차체 회전 스윙에 의한 코너 스침을 막지 못한다. 본 연구는 전·후방 비대칭 2-원 커버링과 쌍별 독립 완화 변수를 도입하고 외부 솔버 없이 $2\times 2$ PDAS로 풀이하여 임베디드 실시간성을 확보하였다. 또한 측면 장애물 근접 시 전·후 원의 Lie 미분 행렬식이 영에 수렴하며 발생하는 $\pm\omega$ 한계 주기 진동을 제약 행렬 훼손 없이 완화 가중치 조절만으로 억제하였다.

동적 장애물 추적 및 회피에서는 마르코프 전환 다중 모델인 IMM [13]과 속도 장애물(Velocity Obstacles) [14]이 대표적이다. 본 시스템은 $5\,\text{Hz}$ 저주파 스캔과 $10\,\text{Hz}$ 제어기 간의 주기 불일치로 인한 공분산 과수축 문제를 비파괴 외삽으로 해결하고, 1차원 중앙선 대기가 데드락에 빠지는 협소 교차로 문제를 2차원 측면 레인 사전 정렬과 전주기 위상 탐색으로 해결하였다.

### 2.4 단안-LiDAR 시맨틱 SLAM 및 기준 마커 도킹
실시간 2D LiDAR SLAM 프레임워크인 Cartographer [22]와 SLAM Toolbox [23]는 ROS 2 [24] 및 Gazebo [25] 환경에서 정밀한 평면 점유 지도를 생성하지만, 레이저 평면 아래 장애물이나 조난자·가스 의미 정보는 담지 못한다. 이은원과 김진현 [31]은 실시간 객체 탐지 [26]와 2D LiDAR 투영을 결합해 SLAM 지도 위에 장애물 마커를 승격하는 기법을 제안하였다. 본 연구는 선행 문헌 [31]의 수직 투영 수식 오타($X\cdot f_y \to Y\cdot f_y$)를 바로잡고, $90^\circ$ 회전 장착 카메라 역변환과 전경 클러스터링, 음성 인식(Whisper) [27] 및 통신 단절 대비 온보드 캐시 동기화(`/semantic_map/cached_objects`)로 확장하였다. 종말 복귀 단계에서는 복수 마커 어레이(`US 2017/0105592 A1`) 대신 단일 $10.0\,\text{cm}$ ArUco 기준 마커 [28]와 평면 호모그래피 기반 IPPE(`solvePnP`) [29], [30] 및 다중 타임아웃·즉시 취소 가드를 결합해 도킹 신뢰성을 확보하였다.

---

## III. 시스템 아키텍처 및 문제 정의 (System Architecture & Problem Formulation)

### 3.1 Host PC 관제 및 RPi 4 온보드 생존 제어 역할 분리
제안 시스템은 평시 원격 탐사 효율과 비상시 온보드 독립 생존성을 동시에 달성하기 위해 연산 노드를 물리적으로 이원화한다(Fig. 2).

* **Host PC (관제·AI·시맨틱 매핑):** Windows 11 + WSL2(Ubuntu 22.04, GTX 1050 Ti)에서 구동되며, 통합 웹 관제 대시보드(`web_telemetry_node`, 포트 8080), $10\,\text{Hz}$ 생존 신호(`/heartbeat`) 및 원격 속도 명령(`/cmd_vel_remote`) 송신, `YOLO26n`(FP16, 최대 $15\,\text{FPS}$, $270^\circ$ 회전 보정) 객체 탐지, `Faster-Whisper`(CUDA INT8, RMS 음성 활동 임계치 $0.012$) 구조 요청 음성 인식, Cartographer SLAM 및 `semantic_map_node`를 담당한다. 단절 전 탐지된 조난자·저상 장애물·가스 마커는 `/semantic_map/cached_objects` 토픽을 통해 로봇 온보드 캐시(`SemanticObjectCache`)로 실시간 백업된다.
* **Raspberry Pi 4 (온보드 단독 복귀):** 로봇 본체(Ubuntu 22.04, ROS 2 Humble)에서 `recovery_controller`, `aruco_docking`, `gas_sensor_node`, `blackbox_recorder`, `camera_ros`, `LDS-01` 드라이버가 실행된다. 특히 원격 조종 입력은 `/cmd_vel`에 직접 연결되지 않고 `recovery_controller` 내부 명령 게이트키퍼를 경유하므로, 통신 단절 즉시 외부 명령이 원천 차단되고 모든 복귀 제어 루프가 온보드 메모리 내에서 완결된다.

![Fig. 2. 제안하는 Phase 4 온보드 자율 복귀 시스템의 4계층 상세 제어 아키텍처](../images/evidence_phase4/phase4_control_architecture.png)
*Fig. 2. 제안하는 Phase 4 온보드 자율 복귀 시스템의 4계층 상세 제어 아키텍처. Layer-0 스캔 전처리 및 5 Hz/10 Hz CV+Harmonic IMM 예측, 기하 조건부 시공간 계획(`CrossingLaneScheduler` 및 축방향 스윕·시맨틱 A\*), $1120$차원 `frozen_residual` 4채널 Context-RL, 전·후방 2-Circle Soft CBF-QP 실시간 안전 차폐 및 순수 관측 2분기 2D SVD ICP가 $10\,\text{Hz}$ 폐루프로 통합된다.*

### 3.2 온보드 11단계 유한 상태 머신
`recovery_controller`는 11개 상태(`INIT`, `NORMAL_TELEOP`, `EMERGENCY_STOP`, `BACKTRACKING_ROTATE`, `BACKTRACKING_HYBRID`, `BACKTRACKING_TRANSLATE`, `LOCAL_TD3_AVOIDANCE`, `OBSTACLE_HOLD`, `HANDOVER_TO_ARUCO`, `ARUCO_DOCKING`, `MISSION_COMPLETE`)로 동작한다. `NORMAL_TELEOP` 주행 중 로봇은 누적 이동 거리 $\Delta d \ge 0.30\,\text{m}$ 또는 누적 회전각 $\lvert\Delta\theta\rvert \ge 25.0^\circ$마다 경유지 $(x_k, y_k, \theta_k)$와 다운샘플링된 2D LiDAR 점군을 LIFO 스택에 기록한다.

비상 복귀 트리거는 (i) `/heartbeat` 미수신 경과 시간 $\Delta t_{\text{hb}} > 3.0\,\text{s}$ 또는 (ii) 온보드 가스 위험도 $g_{\text{level}} \ge 0.40$ 발생 시 즉시 활성화되며, `EMERGENCY_STOP`을 거쳐 로컬 블랙박스 녹화를 개시하고 `BACKTRACKING_ROTATE`로 전이한다. 기본 활성 모드인 `BACKTRACKING_HYBRID`에서는 Regulated Pure Pursuit [10](전방 주시 거리 $L_d = \mathrm{clip}(d_{\text{target}}, 0.25, 0.45)\,\text{m}$, 곡률 $\kappa = 2\sin\alpha / L_d$, 감속 선속도 $v_{\text{reg}} = \mathrm{clip}(v_{\max}/(1+0.6\lvert\kappa\rvert), \min(0.14, 0.7v_{\max}), v_{\max})\,\text{m/s}$), 로컬 격자 A\*, 시공간 스케줄러, 4채널 Context-RL 및 2-Circle Soft CBF-QP가 직렬 결합된다. 기지 반경 $0.50\,\text{m}$ 이내에 진입하면 `HANDOVER_TO_ARUCO`를 통해 시각 도킹으로 제어권을 이관하며, 도킹 완료 후 하트비트가 $1.5\,\text{s}$ 이상 정상 복구되면 `NORMAL_TELEOP`으로 자동 복귀한다.

### 3.3 차동구동 기구학 및 온보드 센서 물리 제약
로봇의 기준 좌표계(`base_footprint`) 상태를 $x = [x_r, y_r, \theta]^\top \in SE(2)$, 제어 입력을 선속도와 각속도 $u = [v, \omega]^\top$라 할 때, 비홀로노믹 차동구동 기구학 및 트랙별 속도 경계는 다음과 같다:

$$\dot{x}_r = v\cos\theta, \quad \dot{y}_r = v\sin\theta, \quad \dot{\theta} = \omega, \quad u \in [v_{\min}, v_{\max}] \times [-\omega_{\max}, \omega_{\max}] \tag{1}$$

여기서 시뮬레이션 트랙(Sim)은 $v \in [-0.06, 0.20]\,\text{m/s}$, $\lvert\omega\rvert \le 0.65\,\text{rad/s}$이며, 실물 안전 프로파일(`recovery_params_real.yaml`)은 $v_{\max}=0.15\,\text{m/s}$, $\omega_{\max}=0.55\,\text{rad/s}$, $v_{\min}=-0.08\,\text{m/s}$ 및 Dynamixel 정지마찰 보상 최소 유효 속도 $(0.025\,\text{m/s}, 0.08\,\text{rad/s})$를 갖는다.

온보드 센서는 세 가지 엄격한 물리적 제약을 수반한다. 첫째, **2D LiDAR(LDS-01)**는 `base_footprint` 대비 $(-0.032, 0, +0.171)\,\text{m}$에 고정 장착되며(`model.sdf` 기준), 스캔 주기 $5\,\text{Hz}$($360$샘플, 유효 거리 $[0.12, 3.5]\,\text{m}$, 반사 강도 미제공)로 동작한다. 따라서 $h < 0.171\,\text{m}$ 저상 물체는 비가시 영역에 놓이며, $r < 0.12\,\text{m}$ 초근접 접촉 직전에는 센서가 $0/\text{inf}/\text{NaN}$ 드롭아웃 또는 비정상 미소 양수를 반환한다. 둘째, **단안 카메라(Sony IMX219)**는 기구 간섭 회피를 위해 시계 방향 $90^\circ$ 회전 장착되며, 크롭 왜곡과 무선 대역폭 병목을 동시에 방지하기 위해 `camera_ros`의 Full-FOV $2\times 2$ 비닝 모드(`sensor_mode:=1640:1232` $\to$ $640\times 480$ 출력, $15\,\text{FPS}$, JPEG 품질 $70$, $f_x=f_y=530.0\,\text{px}$, $c_x=320.0$, $c_y=240.0$)로 운용된다. 셋째, **가스 센서 체인(MQ-2 + ADS1115)**은 $5\,\text{V}$ 아날로그 출력을 $10\,\text{k}\Omega / 20\,\text{k}\Omega$ 저항 분압기($\times 2/3$, 최대 $3.33\,\text{V}$)로 감압한 뒤 $3.3\,\text{V}$ 급전 ADS1115($\text{I2C } 0\text{x}48$, $\text{PGA }\pm 4.096\,\text{V}$, $128\,\text{SPS}$)로 수집한다. 복원된 센서 전압 $V_{\text{out}} = \frac{3}{2}V_{\text{ADC}}$로부터 센서 저항 $R_s = (V_{CC}-V_{\text{out}})R_L / V_{\text{out}}$을 계산하고, 청정 공기 기준 저항 $R_{s,\text{air}}$ 대비 상대 저항 감소율을 지수이동평균(EMA)으로 평활화하여 정규화 가스 위험도를 산출한다:

$$g_{\text{level}} = \mathrm{clip}\!\left(1 - \frac{R_s}{R_{s,\text{air}}},\; 0,\; 1\right) \tag{2}$$

식 (2)에서 부하 저항 $R_L$은 비($R_s / R_{s,\text{air}}$) 계산 시 정확히 약분되므로 하드웨어 편차에 둔감하다.

---

## IV. 제안 방법론 (Proposed Methodology)

### 4.1 비퇴행 4채널 Context-RL 및 V100 Dual-Track 학습·증류

#### 4.1.1 1120차원 4채널 관측 공간과 영-게이트 잔차 아키텍처
정책 신경망의 입력 상태 $s_t \in \mathbb{R}^{1120}$은 최근 $H=16$스텝($1.6\,\text{s}$)의 시계열 고유수용성·거리 특징 $O_{\text{hist}} \in \mathbb{R}^{16\times 34}$($544$차원)과 로봇 중심 $1.8\,\text{m}\times 1.8\,\text{m}$ 영역을 $0.15\,\text{m}$ 해상도로 이산화한 4채널 에고 패치 $P_{\text{ego}} \in \mathbb{R}^{4\times 12\times 12}$($576$차원)의 결합으로 정의된다(`rl_context_policy.py`). 매 스텝 $34$차원 벡터는 24-섹터 최소 정규화 LiDAR 거리($24$), 목표 경유지 정규화 거리 및 방향 오차 $\sin/\cos$($3$), 명령 속도 $(v_{\text{cmd}}, \omega_{\text{cmd}})$($2$), 실제 추정 속도 $(v_{\text{act}}, \omega_{\text{act}})$($2$), 속도 추종 잔차($2$), 진행 스텝 비율($1$)로 구성되며, 에고 패치의 4개 채널은 `Ch0`(2D LiDAR 점유), `Ch1`(저상 시맨틱 장애물), `Ch2`(가스 위험 구역 및 조난자 보호 반경), `Ch3`(IMM 동적 장애물 미래 점유 위험도)로 매핑된다. 또한 복귀 개시 시 이미 로봇 후방($\cos\psi \le -0.35$)에 놓인 조난자에 대해서는 방향 가중치 $\text{dir\_w}\to 0$ 선형 감쇠를 적용하여 불필요한 시맨틱 근접도(`sem_prox`) 포화를 차단한다.

다채널 확장 시 비시맨틱·비동적 환경에서의 성능 퇴행을 원천 차단하기 위해, Teacher(`FrozenBackboneSemanticTeacher`)와 배포용 ONNX Student(`FrozenBackboneSemanticStudent`) 모두 동결된 Phase 2-B 1채널 백본($z_{\text{base}} = [z_{v,\text{base}}, z_{\omega,\text{base}}]^\top$)에 영-게이트 Pre-Tanh 잔차 어댑터를 직렬 합성하는 `frozen_residual` 구조를 채택한다(`train_phase2_v100.py`):

$$g_{\text{res}} = \mathrm{clip}\!\left(\frac{\max_{c \in \{1,2,3\}} \lVert P_{\text{ego}}^{(c)} \rVert_\infty - 10^{-4}}{0.04},\; 0,\; 1\right) \tag{3}$$

$$z_{v,\text{cand}} = z_{v,\text{base}} - g_{\text{res}}\, g_{\text{brk}}\, \mathrm{ReLU}\bigl(z_{v,\text{base}} - z_{v,0}\bigr) + g_{\text{res}}\, \Delta z_v, \quad z_{\omega,\text{cand}} = z_{\omega,\text{base}}\bigl(1 - g_{\text{res}}\, g_{\text{wd}}\bigr) + g_{\text{res}}\, \Delta z_\omega, \quad a_{\text{RL}} = \mathrm{scale}\bigl(\tanh([z_{v,\text{cand}}, z_{\omega,\text{cand}}]^\top)\bigr) \tag{4}$$

여기서 $z_{v,0} = \mathrm{atanh}(-(v_{\max}+v_{\min,0})/(v_{\max}-v_{\min,0}))$은 $v=0$에 대응하는 정확한 Pre-Tanh 영점($v_{\min,0}=-0.10$, $v_{\max}=0.20\,\text{m/s}$)이고, $g_{\text{brk}}, g_{\text{wd}} \in (0,1)$은 시그모이드 감속·각속도 감쇠 게이트이며, $\Delta z_v \in (-2.5, +0.15)$, $\Delta z_\omega \in (-2.5, +2.5)$는 제동 게이트 상쇄를 막기 위해 양방향 비대칭 상한이 적용된 잔차 출력이다. $P_{\text{ego}}^{(1)}=P_{\text{ego}}^{(2)}=P_{\text{ego}}^{(3)}=0$일 때 식 (3)에 의해 $g_{\text{res}}=0$이 되어 식 (4)는 정확히 $z_{\text{cand}}=z_{\text{base}}$로 환원되며, 부동소수점 오차 없는 $\text{max\_abs\_diff}=0.0$이 보장된다. 제어기 통합 시에도 명목 일관성 호모토피 블렌딩 $u_{\text{nom}} = (1-g_{\text{res}})u_{\text{blend}} + g_{\text{res}}u_{\text{RL}}$을 적용한다.

#### 4.1.2 V100 Dual-Track CVaR-PPO + PID Lagrangian + 비용 가중 DAgger
Tesla V100 32GB GPU 상의 벡터화된 8개 절차적 재난 레짐(`VectorDisasterEnv`)에서 Gazebo 정합 물리 트랙(**Sim**, $v_{\min}=-0.06\,\text{m/s}$)과 오도메트리 드리프트·좌우 슬립·모터 데드존·통신 지연·LDS-01 노이즈 도메인 무작위화 [19]를 강화한 실차 트랙(**Real TB3**, $v_{\min}=-0.08\,\text{m/s}$)에 대해 각각 독립 3시드 $\times 22.12\text{M} = 66.36\text{M}$ 스텝 학습을 수행하였다(Fig. 3, Table I). 실패 빈도가 높은 훈련 시드를 재표집하는 PLR [17]($\text{replay\_prob}=0.25$)과 함께, 에피소드 누적 안전 비용 $G_C$의 상위 $\alpha=0.10$ 꼬리 위험을 억제하는 Rockafellar-Uryasev 변분 $\text{CVaR}_\alpha$ 추정기(`CPPORiskEstimator`)를 적용한다:

$$\nu_{k+1} = \max\!\left(0,\; \nu_k - \eta_\nu\!\left(1 - \frac{1}{\alpha}\hat{\mathbb{P}}(G_C > \nu_k)\right)\right), \qquad \widehat{\mathrm{CVaR}}_\alpha = \nu_k + \frac{1}{\alpha}\hat{\mathbb{E}}\bigl[\max(G_C - \nu_k, 0)\bigr] \tag{5}$$

고비용 레짐이 저비용 레짐의 안전 제약을 마스킹하는 현상을 방지하기 위해 레짐별 분위수 임계치 $\nu_{\text{reg}}$와 평균-꼬리 혼합 비용 이점($m_c=0.25$, 꼬리 증폭 상한 $c_{\text{tail}}=\min(1/\alpha, 3.0)$)을 구성하고, 비용 이점의 표준편차 정규화를 배제한 고정 스케일 결합 이점 $A_{\text{total}}$을 산출한다:

$$A_C^{\text{tail}} = \begin{cases} c_{\text{tail}} A_C, & A_C \ge 0 \\ A_C, & A_C < 0 \end{cases}, \quad A_C^{\text{eff}} = m_c A_C + (1 - m_c)\mathbb{I}(G_C > \nu_{\text{reg}} \land G_C > 10^{-6})\, A_C^{\text{tail}}, \quad A_{\text{total}} = \frac{\hat{A}_R - \lambda_k\, \mathrm{clip}(A_C^{\text{eff}} / s_C,\, -c_{\text{adv}},\, c_{\text{adv}})}{1 + \lambda_k} \tag{6}$$

쌍대 승수 $\lambda_k$는 위험 오차 $\Delta_k = \widehat{\mathrm{CVaR}}_\alpha - d_{\text{thresh}}$에 대한 PID 라그랑주 제어기(`PIDLagrangian`, $K_P=0.08, K_I=0.015, K_D=0.02$)로 매 업데이트 갱신된다:

$$I_k = \mathrm{clip}(I_{k-1} + \Delta_k,\, 0,\, I_{\max}), \quad D_k = \max(0, \Delta_k - \Delta_{k-1}), \quad \lambda_k = \mathrm{clip}\bigl(K_P\max(0, \Delta_k) + K_I I_k + K_D D_k,\; 0,\; \lambda_{\max}\bigr) \tag{7}$$

학습된 3-시드 Teacher 앙상블은 순수 피드포워드 1D-TCN + 2D-CNN + MLP 학생 신경망으로 2단계 비용 가중 DAgger [20], [21] 증류된다. 이때 안전 비용 발생 스텝($c_t>0$), 꼬리 위험 에피소드($G_C > \nu$), 동적·시맨틱 근접 및 기저 정책 대비 실질적 제동·조향 편차가 발생한 전이에 가중치 $w_n \in [1.0, 6.0]$과 시맨틱 활성 조향 오차 가중치 $1.75$배를 부여하여 경계 상태의 회피 결정력을 보존한다.

![Fig. 3a. Sim 트랙 4채널 CVaR-PPO 학습 곡선](../images/evidence_phase4_v4_4_full/phase4_cppo_learning_curves_sim.png)
![Fig. 3b. Real TB3 트랙 4채널 CVaR-PPO 학습 곡선](../images/evidence_phase4_v4_4_full/phase4_cppo_learning_curves_real_tb3.png)
*Fig. 3. Tesla V100 32GB 환경에서 수행된 Dual-Track 4채널 CVaR-PPO(트랙당 3시드 $\times 22.12\text{M} = 66.36\text{M}$ 스텝) 학습 곡선 및 CBF-in-the-loop 전환 수렴 추이: (상) Sim 트랙 v4.4, (하) Real TB3 트랙 v3.*

**Table I. V100 Dual-Track 4채널 CPPO 증류 ONNX 정책 검증 및 추론 지연 요약**

| 트랙 (배포 ONNX 모델) | 크기 / $v_{\min}$ (`dim=1120`) | 비퇴행 `max_abs_diff` | TEST Unseen SR (CBF OFF / ON) | TEST Safe SR (CBF OFF / ON) | Low-Obs CF (CBF ON) | 추론 지연 (mean / p95) |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Sim (v4.4)** (`sim_policy_student_phase4.onnx`) | `574.2 KB` / `-0.06 m/s` | **0.0** | `91.5%` / `87.3%` | `86.0%` / `86.8%` | **98.0%** | x86: `0.091 / 0.102 ms` |
| **Real TB3 (v3)** (`real_tb3_policy_student_phase4.onnx`) | `403.8 KB` / `-0.08 m/s` | **0.0** | `80.5%` / `74.5%` | `73.0%` / `71.8%` | `80.0%` | x86: `0.062 / 0.069 ms` · **RPi 4: `2.405 / 5.258 ms`** |

---

### 4.2 전·후방 2원 충돌 방지 필터 (2-Circle Soft CBF-QP)

#### 4.2.1 전·후 비대칭 2-원 커버링 및 이산 여유항 정식화
TurtleBot3 Burger 차체 형상(`model.sdf`)을 빈틈없이 감싸면서도 $0.28\,\text{m}$ 협소 문틀 통과 가능성($2 r_{\text{safe,static}} = 0.266\,\text{m} < 0.280\,\text{m}$)을 보장하기 위해, 차축 중심 전방 $s_f = +l_f = +0.020\,\text{m}$, 후방 $s_r = -l_r = -0.060\,\text{m}$ 위치에 반경 $r_c = 0.098\,\text{m}$인 두 커버링 원 $i \in \{f, r\}$을 정의한다(`cbf_safety_shield.py`):

$$p_i(x) = \begin{bmatrix} x_r + s_i\cos\theta \\ y_r + s_i\sin\theta \end{bmatrix}, \qquad \dot{p}_i(x, u) = \begin{bmatrix} v\cos\theta - s_i\omega\sin\theta \\ v\sin\theta + s_i\omega\cos\theta \end{bmatrix} \tag{8}$$

정적 LiDAR 대표점($0.10\,\text{m}$ 복셀 다운샘플링 최근접 최대 16점, $r_{\text{safe,static}} = 0.133\,\text{m}$), `Ch1` 저상 장애물, `Ch2` 가스·조난자 구역 및 확정 동적 장애물(공분산 최대 고윳값 $\lambda_{\max}$ 기반 안전 반경 팽창 $r_{\text{safe,dyn}} = r_c + r_o + 0.04 + \min(0.14, 1.2\sqrt{\lambda_{\max}})$)로 구성된 장애물 집합 $o_j(t)$에 대해 영-제어 장벽 함수(ZCBF) [12]와 시간 미분은 다음과 같다:

$$h_{ij}(x, t) = \lVert p_i(x) - o_j(t) \rVert^2 - r_{\text{safe},j}^2, \qquad \dot{h}_{ij}(x, u, t) = 2\bigl(p_i(x) - o_j(t)\bigr)^\top \bigl(\dot{p}_i(x, u) - \dot{o}_j(t)\bigr) \tag{9}$$

차체 좌표계 장애물 위치를 $(x_{b,j}, y_{b,j})$, 속도를 $(v_{xb,j}, v_{yb,j})$라 두고 $\Delta x_{ij} = s_i - x_{b,j}$, $d_{ij} = \sqrt{\Delta x_{ij}^2 + y_{b,j}^2}$로 표기하면, $10\,\text{Hz}$ 이산 제어 주기($\Delta t = 0.10\,\text{s}$)에서의 주기 불변 감쇠 계수 $\tilde{\gamma}_j(\Delta t) = (1 - e^{-\gamma_j \Delta t})/\Delta t$ ($\gamma_{\text{dyn}}=3.0 < \gamma_{\text{static}}=6.0 \le \gamma_{\text{gas}}=8.0\,\text{s}^{-1}$) 및 스텝 간 비홀로노믹 곡률·슬립·가속도 여유항 $\varepsilon_{\Delta t,\text{slip},ij}$을 포함한 선형 부등식 제약 $a_{ij}^\top u \le b_{ij} + \delta_{ij}$가 유도된다:

$$a_{ij}^\top = \bigl[\, -2\Delta x_{ij},\;\; 2 s_i y_{b,j} \,\bigr], \quad \varepsilon_{\Delta t,\text{slip},ij} = d_{ij}\bigl(2\Delta v_{\text{slip}} + (\lvert v_{\max}\omega_{\max}\rvert + \lvert s_i\rvert\omega_{\max}^2 + a_{o,\max,j})\Delta t\bigr), \quad b_{ij} = \tilde{\gamma}_j(\Delta t) h_{ij} - 2\bigl(\Delta x_{ij} v_{xb,j} - y_{b,j} v_{yb,j}\bigr) - \varepsilon_{\Delta t,\text{slip},ij} \tag{10}$$

여기서 동적 장애물 행에는 $d_{ij}\to 0$ 접촉 근방에서 여유항이 소멸하는 것을 막기 위해 절대 하한 바닥값($v_{\text{rel,cap}}\Delta t + 0.06\,\text{m}$)이 추가된다.

#### 4.2.2 완화 변수 소거형 $2\times 2$ PDAS 해법 및 특이점·래치·데드존 보정
전방 원과 후방 원이 완화 변수를 공유하지 않도록 각 $(i,j)$ 행마다 독립 완화 변수 $\delta_{ij} \ge 0$을 부여하고, 전·후 조향 지렛대 비대칭($\lvert s_r\rvert / \lvert s_f\rvert = 3:1$) 보정을 위해 $p_{\delta,fj} = 2 p_{\delta,rj}$ 및 $w_v=1.0, w_\omega=0.05$(실차 $0.12$)를 설정한다:

$$\min_{u \in \mathcal{U},\; \delta_{ij} \ge 0} \; \frac{1}{2} w_v (v - v_{\text{ref}})^2 + \frac{1}{2} w_\omega (\omega - \omega_{\text{ref}})^2 + \frac{1}{2} \sum_{i\in\{f,r\}}\sum_j p_{\delta,ij} \delta_{ij}^2 \quad \text{s.t.} \quad a_{ij}^\top u - b_{ij} \le \delta_{ij}, \;\; \mathcal{U} = [v_{\min,\text{step}}, v_{\max}] \times [-\omega_{\max}, \omega_{\max}] \tag{11}$$

최적 완화 해 $\delta_m^\star(u) = \max(0, a_m^\top u - b_m)$을 목적함수에 해석적으로 대입하면 식 (11)은 오직 2변수 $u=(v,\omega)$에 대한 강볼록 조각별 2차 최적화 문제로 축소된다. 활성 제약 집합 $\mathcal{A}(u) = \{m \mid a_m^\top u > b_m\}$에서의 일반화 헤시안 $H_{\mathcal{A}} = \mathrm{diag}(w_v, w_\omega) + \sum_{m\in\mathcal{A}} p_m a_m a_m^\top \in \mathbb{R}^{2\times 2}$은 양정치 행렬이므로 크래머 공식(Cramer's rule) 닫힌 해 역행렬과 투영 Armijo 1차원 선탐색만으로 수 마이크로초 내에 수렴한다($\text{KKT tol}=10^{-9}$, 최대 25회 반복).

실제 실내 주행 및 복합 재난 시나리오의 강인성을 위해 다음 4가지 안전 보정을 결합한다.

1. **`mq2_escape` 예외 분기:** `GAS_HAZARD` 클래스이면서 장벽 침범($h_{\min}<0$)이 발생한 경우, 로컬 MQ-2 실측 구역 내부($d < h_r$)이거나 캐시된 원격 가스 구역의 깊은 내부 $d < \mathrm{clip}(h_r - r_c - m_{\text{sem}},\, 0.50 h_r,\, 0.75 h_r)$일 때만 해당 가스 구역의 원형 반발 제약을 일시 해제하고 가스 현(Chord)을 관통하지 않는 최신 안전 LIFO 경유지로 명목 속도를 유도한다. 외곽 패딩 구간($h_r \le d < r_{\text{safe}}$)과 조난자(`person`) 마커는 표준 `Ch2` 반발을 그대로 유지한다.
2. **2-Circle 횡방향 특이점 완화(`lateral_singularity`):** 정적 장애물이 차체 측면($x_b \approx 0$)에 근접하면 전·후 원 제약 행렬식 $\det([a_f^\top; a_r^\top]) = -4 y_b x_b (l_f + l_r) \to 0$이 되어 후방 원이 $(l_r/l_f)^2 = 9$배의 2차 각속도 지렛대로 전방 조향을 역전시키는 $\pm\omega$ 진동이 발생한다. 이를 기구학 행렬 $A$의 수정 없이 $d_{\min} < r_{\text{safe}}$ 침범 시에만 특이점 지표 $s_{\text{sing}} \in [0, 1]$을 산출하여 후방 완화 가중치 $p_{\delta,rj} \leftarrow (1 - 0.95 s_{\text{sing}})p_{\delta,rj}$ 완화와 각속도 변화율 댐핑으로 억제한다.
3. **초근접 광선 래치 및 즉시 해제(`_apply_near_ray_latch`):** $0 < r < 0.120\,\text{m}$ 미소 양수 반환을 $0.120\,\text{m}$로 클램프·래치($\text{TTL}=6$)하여 사각지대 드롭아웃 시 실측 거리를 유지하되, 2-원 안전 반경 바깥($r_{\text{safe,static}}+0.004\,\text{m}$)으로 회복된 광선은 즉시 $\text{TTL}=0$으로 해제해 과클램프 교착을 방지한다.
4. **데드존 보상 후 안전 재검증(`enforce_post_deadzone_safety`):** 실차 모터 정지마찰 보상 직후의 명령 $(v_{\text{dz}}, \omega_{\text{dz}})$가 최근 CBF 부등식 $\max(A u - b)$를 위반할 경우 안전한 폴백 후보군으로 즉시 재투영한다.

---

### 4.3 5 Hz/10 Hz 비파괴 외삽 CV+Harmonic IMM 및 정적 벽체 필터

실기 LDS-01의 스캔 주기($5\,\text{Hz}$)와 제어 루프($10\,\text{Hz}$) 비동기 문제를 해결하기 위해, `dynamic_tracker.py`는 `scan.header.stamp`가 전진할 때만 칼만 필터 관측 갱신 및 IMM 피팅을 수행하고, 중간 $10\,\text{Hz}$ 제어 틱에서는 내부 공분산과 이력을 변형하지 않는 `get_extrapolated_tracks()` 비파괴 외삽을 수행한다.

클러스터 추출 단계에서는 연속된 정적 벽체가 사선 자유 공간 카빙에 의해 분절되어 동적 트랙으로 오탐되는 현상을 막기 위해 정적 벽체 조각 공선성 필터(`_is_static_wall_fragment`)를 적용한다. 클러스터 점군의 2차원 공분산 고윳값 비 $\text{spread\_ratio} = \lambda_{\min}/\lambda_{\max}$와 인접 정적 광선까지의 수직 거리 $d_\perp$를 계산하여, 양단 정적 연결($\text{spread\_ratio} < 0.015$, $d_\perp < 0.045\,\text{m}$) 또는 일단 정적 연결 공선 평탄 조각($d_\perp < 0.035\,\text{m}$, $\text{spread\_ratio} < 0.008$)을 $O(1)$에서 $O(k)$ 내에 기각하며, 로봇 회전 중에는 트랙 확정 최소 순변위를 $\max(d_{\text{confirm}}, 0.25\,\text{m})$로 상향한다.

확정된 동적 트랙에 대해서는 최근 위치 이력의 $2\times 2$ PCA 주축 단위벡터 $\hat{u} = [u_x, u_y]^\top$을 추출하고, 예측 시각 $\tau \ge 0$에 대해 (a) 감쇠 계수 $\beta=0.35$를 갖는 감쇠 등속(Damped-CV) 모델과 (b) 변수 투영(Variable Projection)으로 추정한 1차원 조화 진동(Harmonic) 모델을 병렬 전파한다 [13]:

$$p_{\text{cv}}(\tau) = p_0 + \frac{1 - e^{-\beta\tau}}{\beta}\, v_0, \qquad p_{\text{harm}}(\tau) = p_c + \hat{u}\, A \sin\bigl(\omega(\Delta t_0 + \tau) + \phi_{\text{ref}}\bigr) \tag{12}$$

자유도 차이를 반영한 베이지안 정보 기준(BIC) 보정 로그 우도비 $\Delta\ell$로부터 혼합 가중치 $\mu_{\text{harm}}, \mu_{\text{cv}}$와 혼합 예측 위치·불확실성 반경 $\sigma(\tau)$를 산출한다:

$$\Delta\ell = \frac{\mathrm{SSE}_{\text{cv}} - \mathrm{SSE}_{\text{harm}}}{2\sigma_0^2} - \ln N, \quad \mu_{\text{harm}} = \frac{1}{1 + e^{-\mathrm{clip}(\Delta\ell, -20, 20)}}, \quad p_{\text{mix}}(\tau) = \mu_{\text{cv}} p_{\text{cv}}(\tau) + \mu_{\text{harm}} p_{\text{harm}}(\tau), \quad \mu_{\text{cv}} = 1 - \mu_{\text{harm}} \tag{13}$$

산출된 다중 시점 예측 분포는 식 (14)에 따라 4채널 Context-RL의 `Ch3` 에고 격자에 투영된다:

$$P_{\text{ego}}^{(3)}[i, j] = \max_{k, \tau} w_\tau\, \mathrm{clip}\!\left(1 - \frac{\max(d_{ijk}(\tau) - r_c, 0)}{\max(r_{\text{eff},k}(\tau) - r_c, \varepsilon)},\; 0,\; 1\right) \tag{14}$$

---

### 4.4 기하 조건부 시공간 회피 분리

속도 장애물 원리 [14]를 확장하여, 월드 좌표나 시나리오 이름에 의존하지 않고 동적 장애물 주축 $\hat{u}$, 지역 경로 방향 $\hat{d}_{\text{path}}$, 거시 경로 방향 $\hat{d}_{\text{macro}}$, 로컬 격자 개구부 폭 $W_{\text{open}}$만으로 두 회피 모드를 자동 분기한다.

#### 4.4.1 협소 개구부 횡단 스케줄러 (`CrossingLaneScheduler`)
좌·우 정적 벽체가 모두 검출되고 개구부 폭 $W_{\text{open}} < 1.85\,\text{m}$이면서 경로가 장애물 스윕 선분을 횡단하는 기하 조건

$$\lvert \hat{d}_{\text{path}} \cdot \hat{u} \rvert \le 0.55 \quad \land \quad \lvert \hat{d}_{\text{macro}} \cdot \hat{u} \rvert \le 0.60 \tag{15}$$

을 만족하면 1순위로 활성화된다(`recovery_controller.py`). 중앙선($y=0$)에서 대기할 경우 왕복 장애물의 양방향 통과 주기가 겹쳐 안전 출발 창이 $0\%$로 수렴하는 데드락을 깨기 위해, 좌·우 벽면으로부터 최소 $0.17\,\text{m}$ 이상 이격된 개구부 중심선 기준 로컬 횡방향 양측 측면 레인 후보 $y_l$(표준 협곡 시 $y_l = \pm 0.38\,\text{m}$)를 산출한다. 각 레인과 출발 시각 $t_{\text{launch}}$에 대해 $0.15\,\text{s}$ 간격 30스텝($4.5\,\text{s}$) 롤아웃 동안 모든 통과 시점 $s \in [0, 4.5]\,\text{s}$에서 안전 여유

$$\bigl\lVert p_{\text{rob}}(y_l, t_{\text{launch}} + s) - p_{\text{mix}}(t_{\text{launch}} + s) \bigr\rVert \ge r_{\text{obs}} + 0.16 + \sigma(t_{\text{launch}} + s) \tag{16}$$

을 만족하는 최소 $t_{\text{launch}}$를 탐색하여 사전 정렬(`APPROACH_ALIGN`) $\to$ 정지 대기(`HOLD`, 안전 출발 창 $33.9\%$, 최악 대기 $2.19\,\text{s}$) $\to$ 연속 돌파(`DASH`)를 수행한다. 트랙 ID 깜빡임에 의한 영구 기아를 막기 위해 반경 $0.85\,\text{m}$ 구역 내 누적 대기 상한 $T_{\text{hold,max}} = 14.0\,\text{s}$와 해제 쿨다운 $4.0\,\text{s}$를 강제한다.

#### 4.4.2 광폭 회랑 축방향 스윕 연성 비용맵 및 로컬 A\* 가속
협소 개구부 스케줄러가 비활성이고 회랑 주축과 장애물 왕복 축이 정렬된 정면 왕복 조건($\lvert \hat{d}_{\text{path}} \cdot \hat{u} \rvert \ge 0.65$, 진폭 $A \ge 0.06\,\text{m}$) 및 측면 우회 가능 공간이 확인되면, `local_grid_planner.py`는 하드 장애물 격자(`hard_blocked`)를 변형하지 않고 반폭 $W_{\text{band}} = r_{\text{track}} + 0.34\,\text{m}$(표준 기둥 약 $0.52\,\text{m}$), 최대 가중치 $w_{\text{band}} = 3.8$($> 3.6$)인 포물선형 축방향 스윕 연성 비용을 부과한다:

$$c_{\text{band}}(x, y) = w_{\text{band}}\left(1 - \left(\frac{d_\perp(x,y)}{W_{\text{band}}}\right)^2\right), \qquad d_\perp \le W_{\text{band}} \tag{17}$$

이에 따라 $6.0\,\text{m}\times 6.0\,\text{m}$($0.04\,\text{m}$ 해상도) `RollingLocalGrid` 상의 2D A\* 탐색기가 왕복 궤도 밖 측면 안전 차선으로 선제 이탈한다. 또한 RPi 4 CPU 실시간성을 위해 정적 장애물 팽창 비용맵을 2차원 분리형(1D 열 $\to$ 1D 행) 제곱 유클리드 거리 변환으로 구현하여 디스크 오프셋 루프 대비 약 5배 가속하였고, 지름길 후보 탐색 시간 예산($55\%$)과 최근접 후행 경유지 탐색 예산(`hard_deadline = plan_deadline + fallback_budget_sec`)을 분리하여 열린 코너에서의 A\* 탐색 기아를 제거하였다.

---

### 4.5 순수 관측 2분기 2D SVD ICP, 시맨틱 A\* 및 ArUco 도킹

#### 4.5.1 순수 관측 2분기 2D LiDAR SVD ICP
복귀 중 누적되는 오도메트리 슬립을 상쇄하기 위해 경유지 $0.45\,\text{m}$(시작 기지 앵커 $0.80\,\text{m}$) 이내 진입 시 확정 동적 트랙 반경 점군을 마스킹한 뒤 최대 120점 균일 서브샘플링 점군 간 SVD 2D ICP [4], [5]를 수행한다. 대응점 중심 차분 교차공분산 $H = \sum (p_{s,k}-\bar{p}_s)(p_{d,k}-\bar{p}_d)^\top = U\Sigma V^\top$으로부터 회전 $R_{\text{step}} = V U^\top$($\det < 0$ 반사 보정 포함) 및 병진 $t_{\text{step}} = \bar{p}_d - R_{\text{step}}\bar{p}_s$를 반복 산출하고, 상보필터($\alpha = 0.40$)로 보정 좌표계를 갱신한다:

$$\hat{p}_{\text{blend}} = (1 - \alpha)\hat{p}_{\text{cur}} + \alpha p_{\text{meas}} \tag{18}$$

Phase 4는 코드 내 시뮬레이션 파라미터(`smoke_lidar_noise_prob`) 참조를 완전히 제거하고(AST 단위 테스트 검증), 기지 시작 앵커(`is_start_match`)에서 순수 관측 분류 조건

$$\mathcal{C}_{\text{corrupt}} \iff (r_{\text{spike}} \ge 0.03) \;\lor\; (r_{\text{inlier}} < 0.65) \;\lor\; (\bar{e}_{\text{icp}} > 0.08\,\text{m}) \tag{19}$$

에 따라 두 분기로 동작한다: (i) 오염·저품질 스캔($\mathcal{C}_{\text{corrupt}}=\text{True}$)에서는 보수적 점프/드리프트 상한($0.12\,\text{m} / 0.16\,\text{m}$)과 횡방향 `corr_y` 차단을 적용해 연기 산란 오정합을 $54/54$ 차단하고, (ii) 정상 고품질 스캔($\neg\mathcal{C}_{\text{corrupt}} \land N_{\text{inlier}} \ge 25$)에서는 $0.38\,\text{m}$ coarse-to-fine 정합과 완화 상한($0.38\,\text{m} / 0.42\,\text{m}$, `corr_y` 허용)을 적용해 $30\,\text{cm}$급 실드리프트를 $0/40$ 오탐으로 흡수한다.

#### 4.5.2 단안 RGB-2D LiDAR 시맨틱 매핑 및 ArUco 정밀 도킹
통신 연결 중 `semantic_mapper_core.py`는 $270^\circ$ 역회전 보정된 YOLO26n 바운딩 박스 내부로 2D LiDAR 점군 $(X, Y, Z)$를 핀홀 투영할 때 선행 문헌 [31]의 수식 오타를 정정한 정확한 투영식

$$u = \frac{X \cdot f_x}{Z} + c_x, \qquad v = \frac{Y \cdot f_y}{Z} + c_y \tag{20}$$

과 전경 클러스터링($Z \le \min(Z) + 0.25\,\text{m}$)을 적용해 배경 벽면 오투영을 제거하고, 시맨틱 미션 시 로컬 A\* 비용맵에 저상 장애물 하드 팽창 및 가스 연성 페널티(최대 $18.0$)를 반영한다.

기지 $0.50\,\text{m}$ 이내 진입 시 `aruco_docking.py`는 단일 $10.0\,\text{cm}$($0.10\,\text{m}$, `DICT_4X4_50` ID 0) 마커의 4개 코너에 `cv2.SOLVEPNP_IPPE_SQUARE` [28], [29]와 장착 회전 보정 행렬 $R_{\text{up}}$을 적용해 거리 $t_z$, 횡오차 $t_x$, 편주각 $\psi$를 추정하고 결합 비례 제어기를 구동한다:

$$v_{\text{dock}} = \mathrm{clip}\bigl(k_v (t_z - 0.20),\, -0.02,\, 0.08\bigr), \qquad \omega_{\text{dock}} = \mathrm{clip}\bigl(-k_x t_x - k_\psi \psi,\, \pm 0.35\bigr) \tag{21}$$

여기서 $k_v=0.40$, $k_x=1.20$, $k_\psi=0.80$이며($\lvert t_x\rvert > 0.08\,\text{m}$ 또는 $\lvert\psi\rvert > 0.30\,\text{rad}$ 시 제자리 정렬 우선), $\lvert t_z - 0.20\rvert \le 0.02\,\text{m}$, $\lvert t_x\rvert \le 0.02\,\text{m}$, $\lvert\psi\rvert \le 0.05\,\text{rad}$를 10프레임 연속 만족하면 완료된다. 마커 미검출 시 $10.0\,\text{s}$ 자체 타임아웃(제어기 $12.0\,\text{s}$ 백업) 및 하트비트 복구 즉시 `/aruco/dock_trigger=False` 취소 가드가 작동한다.

---

## V. 실험 설계 및 평가 결과 (Experiments & Results)

모든 정량 주행 벤치마크(5.1절에서 5.3절)는 Gazebo 11 [25] 및 ROS 2 Humble [24] 물리 시뮬레이션 환경에서 수행되었으며, 실물 TurtleBot3 Burger(Raspberry Pi 4) 온보드 연산 지연 실측 및 1차 실내 실주행 트러블슈팅 결과는 5.4절에 명확히 분리하여 기술한다. 모든 시뮬레이션 시행은 단순 도착 여부가 아닌 **엄격 무충돌 판정(`Strict Pass`)** 기준을 적용하였다: (1) 기지 도착 오차 $\le 25.0\,\text{cm}$(`Arrival`), (2) 낙하 잔해 중심 최소 거리 $\ge 0.265\,\text{m}$(`not debris_collision`), (3) $360^\circ$ 유효 LiDAR 최소 거리 $\le 0.121\,\text{m}$ 누적 4스텝 미만(`not lidar_collision`) 동시 충족.

![Fig. 4a. 전수 벤치마크에 사용된 15대 실내 재난 시나리오의 Gazebo 11 3차원 물리 월드 구성](../images/scenario_worlds_15_3d.png)
*Fig. 4a. 전수 벤치마크에 사용된 15대 실내 재난 시나리오의 Gazebo 11 3차원 물리 월드 구성(붕괴 건물, 협소 주택, 터널, 미로, 시케인 미끄럼 노면, 연기 LiDAR 산란 오염, U자 포켓 함정 및 동적 교차·왕복 회랑 포함).*

![Fig. 4b. 15대 재난 시나리오 전수 평가에서 기록된 2D 복귀 주행 궤적 아틀라스](../images/scenario_routes_15_atlas.png)
*Fig. 4b. 15대 재난 시나리오 전수 평가에서 기록된 2D 복귀 주행 궤적 아틀라스 비교.*

### 5.1 15대 시나리오 $\times$ 10회(150-Trial) 4자 전수 비교
Fig. 4 및 Fig. 5에 제시된 15개 재난 시나리오에 대해 동일 낙석 배치 시드(`same_debris = 150/150`) 조건에서 **Baseline**, **Phase 2-B**(1-Ch RL), **Phase 3 (Option 2)**(3-Ch 비퇴행 RL), **Phase 4 (Sim)**(4-Ch CPPO + 2-Circle CBF-QP + CV+Harmonic IMM + 시공간 스케줄러 + 2분기 ICP) 4개 전략을 각 150회씩 전수 비교하였다(무결성 감사 `AUD-01`부터 `AUD-05` 이상 $0$건). Table II와 Table III에 집계 결과를 제시한다.

**Table II. Gazebo 11 15대 재난 시나리오 $\times$ 10회(150-Trial) 동일 잔해 시드 4자 종합 비교**

| 제어 전략 (배포 모델) | Strict Pass (무충돌) | Arrival ($\le 25\,\text{cm}$) | 전체 충돌 (`debris` / `lidar`) | Pass 평균 복귀시간 (전체) | Pass 종말오차 (전체) | Pass 이동경로 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline** (`baseline`) | `3/150` (`2.0%`) | `89/150` (`59.3%`) | `136건` (`69` / `136`) | `104.30 s` (`180.28 s`) | `4.73 cm` (`241.77 cm`) | `15.13 m` |
| **Phase 2-B** (`sim_policy_student.onnx`, 1-Ch) | `96/150` (`64.0%`) | `140/150` (`93.3%`) | `54건` (`10` / `53`) | **`79.72 s`** (`109.00 s`) | `9.05 cm` (`38.85 cm`) | **`12.18 m`** |
| **Phase 3 (Option 2)** (`sim_policy_student_semantic_v3.onnx`, 3-Ch) | `96/150` (`64.0%`) | **`141/150`** (**`94.0%`**) | `54건` (`8` / `53`) | `81.57 s` (`106.97 s`) | `9.08 cm` (`43.02 cm`) | `12.48 m` |
| **Phase 4 (Sim)** (`sim_policy_student_phase4.onnx`, 4-Ch+CBF+IMM) | **`126/150`** (**`84.0%`**) | `133/150` (`88.7%`) | **`12건`** (**`1`** / **`11`**) | `92.16 s` (**`103.86 s`**) | **`6.92 cm`** (**`37.72 cm`**) | `12.95 m` |

**Table III. 15대 재난 시나리오별 도착(Arrival) / 엄격 무충돌(Strict Pass) 비교 (각 10회)**

| # | 시나리오 ID | Baseline (Arr / Pass) | Phase 2-B (Arr / Pass) | Phase 3 (Arr / Pass) | Phase 4 (Sim) (Arr / Pass) |
| :-: | :--- | :---: | :---: | :---: | :---: |
| 1 | `collapsed` | `5/10` / `1/10` | `10/10` / `5/10` | `9/10` / `5/10` | `7/10` / **`6/10`** |
| 2 | `collapsed_hard` | `5/10` / `0/10` | `10/10` / `5/10` | `10/10` / `5/10` | `10/10` / **`9/10`** |
| 3 | `collapsed_heavy` | `5/10` / `0/10` | `10/10` / `8/10` | `10/10` / **`9/10`** | `6/10` / `6/10` |
| 4 | `collapsed_heavy_hard` | `2/10` / `1/10` | `10/10` / `3/10` | `10/10` / `3/10` | `10/10` / **`10/10`** |
| 5 | `dynamic_crossfire_alley` | `4/10` / `0/10` | `5/10` / `0/10` | `7/10` / `0/10` | `7/10` / **`7/10`** |
| 6 | `dynamic_gauntlet` | `8/10` / `0/10` | `6/10` / `2/10` | `8/10` / `4/10` | `10/10` / **`7/10`** |
| 7 | `house` | `7/10` / `0/10` | `9/10` / `6/10` | `10/10` / `5/10` | `9/10` / **`9/10`** |
| 8 | `house_hard` | `8/10` / `0/10` | `10/10` / **`6/10`** | `9/10` / `5/10` | `7/10` / **`6/10`** |
| 9 | `maze` | `10/10` / `0/10` | `10/10` / `10/10` | `10/10` / `10/10` | `10/10` / **`10/10`** |
| 10 | `maze_hard` | `9/10` / `0/10` | `10/10` / `10/10` | `10/10` / `10/10` | `10/10` / **`10/10`** |
| 11 | `slip_chicane` | `2/10` / `0/10` | `10/10` / `4/10` | `10/10` / `5/10` | `9/10` / **`9/10`** |
| 12 | `smoke_lidar_corruption` | `0/10` / `0/10` | `10/10` / `8/10` | `10/10` / `8/10` | `10/10` / **`10/10`** |
| 13 | `tunnel` | `9/10` / `1/10` | `10/10` / `9/10` | `8/10` / `8/10` | `10/10` / **`10/10`** |
| 14 | `tunnel_hard` | `7/10` / `0/10` | `10/10` / **`10/10`** | `10/10` / **`10/10`** | `8/10` / `8/10` |
| 15 | `u_pocket_trap` | `8/10` / `0/10` | `10/10` / **`10/10`** | `10/10` / `9/10` | `10/10` / `9/10` |
| **합계** | **150 Trials (`same_debris=150/150`)** | **`89/150` / `3/150`** | **`140/150` / `96/150`** | **`141/150` / `96/150`** | **`133/150` / `126/150`** |

전수 비교 결과, **Phase 4 (Sim)**은 엄격 무충돌 성공률 $126/150$($84.0\%$)을 달성하여 Phase 3($96/150$, $64.0\%$) 대비 $+20.0\%\text{p}$ 상승(양측 Fisher 정확 검정 $p = 1.18\times 10^{-4}$, 시나리오별 10승 3무 2패)하였다. 특히 전체 충돌 건수는 $54$건에서 $12$건으로 $-77.8\%$ 급감($p = 4.07\times 10^{-9}$)하였으며, 낙석 충돌은 $1$건, 측면 스침 충돌은 $53$건에서 $11$건으로 억제되었다. 또한 기존에 전멸하였던 `dynamic_crossfire_alley`($0/10 \to 7/10$)와 고밀도 낙석 환경 `collapsed_heavy_hard`($3/10 \to 10/10$), 저마찰 시케인 `slip_chicane`($5/10 \to 9/10$)에서 대폭적인 개선을 보였다.

한편 Phase 4의 물리 도착률($133/150 = 88.7\%$)은 Phase 3($94.0\%$) 대비 $-5.3\%\text{p}$ 낮아졌으며, 이는 엄격한 CBF-QP 안전 제약과 `use_aruco_docking=false` 조건 사이의 안전성–도착률 트레이드오프를 반영한다. 미도착 17건을 정밀 분해한 결과 두 범주로 규명되었다:
1. **무충돌 경계 탈락 9건($52.9\%$):** 충돌 $0$건으로 `MISSION_COMPLETE`에 도달하였으나, 비시맨틱 기본 벤치마크 조건(`use_aruco_docking=false`)에서 복도 횡방향 잔여 ICP·오도메트리 오차($25.3$에서 $40.6\,\text{cm}$, 이 중 4건은 $25.0\,\text{cm}$ 기준을 불과 $0.3$에서 $0.6\,\text{cm}$ 초과)로 인해 탈락하였다.
2. **중도 타임아웃 8건($47.1\%$, $240$에서 $316\,\text{s}$):** 정적 맵 내 동적 트랙 오탐 및 스케줄러 오발동 4건(`dyn=1`부터 `4`), 협소 다중 낙석 구간 CBF-QP 전·후진 교착 3건, 블랙아웃 직후 초기 자세 고착 1건(`house` T#07)으로 분해되었으며, 이 중 동적 오탐·교착 요인은 정적 벽체 공선성 필터와 구역 HOLD 상한($14.0\,\text{s}$) 패치로 후속 보완되었다.

---

### 5.2 100-Trial 동적·강건성 통합 평가 및 안전 모듈 절제(Ablation) 검증
동적 회피 핵심 2대 맵(`dynamic_crossfire_alley`, `dynamic_gauntlet`, 40회)과 극한 강건성 3대 맵(`collapsed`, `smoke_lidar_corruption`, `u_pocket_trap`, 60회)에 대해 Sim 트랙 및 Real TB3 트랙 정책을 모두 포함한 100-Trial 통합 검증과 안전 모듈 절제 실험을 수행하였다(Table IV, Fig. 6).

**Table IV. Phase 4 100-Trial 동적·강건성 통합 성적 및 동적 40회 절제(Ablation) 비교**

| 구분 | 평가 구성 (Gazebo 11 시뮬레이션) | Trials | Strict Pass | Arrival | 전체 충돌 (`debris` / `lidar`) | Pass 평균시간 / 오차 |
| :--- | :--- | :-: | :---: | :---: | :---: | :---: |
| **동적 2대 맵** | `dynamic_crossfire_alley + Sim` | 10 | `7/10` (`70.0%`) | `9/10` | `2` (`0 / 2`) | `62.49 s` / `9.29 cm` |
| | `dynamic_gauntlet + Sim` | 10 | `7/10` (`70.0%`) | `8/10` | `3` (`0 / 3`) | `101.40 s` / `4.63 cm` |
| | `dynamic_crossfire_alley + Real TB3` | 10 | `7/10` (`70.0%`) | `8/10` | `2` (`0 / 2`) | `63.01 s` / `12.23 cm` |
| | `dynamic_gauntlet + Real TB3` | 10 | **`9/10` (`90.0%`)** | `10/10` | `1` (`0 / 1`) | `99.57 s` / `4.76 cm` |
| **동적 소계 (초기 통합)** | **동적 2대 맵 $\times$ Sim/Real** | **40** | **`30/40` (`75.0%`)** | **`35/40` (`87.5%`)** | **`8` (`0 / 8`)** | **`82.81 s` / `7.53 cm`** |
| **강건성 3대 맵** | `collapsed + Sim / Real` | 20 | `19/20` (`95.0%`) | `19/20` | **`0` (`0 / 0`)** | `103.62 s`·`98.46 s` |
| | `smoke_lidar_corruption + Sim / Real` | 20 | **`20/20` (`100.0%`)** | `20/20` | **`0` (`0 / 0`)** | `76.69 s`·`75.02 s` |
| | `u_pocket_trap + Sim / Real` | 20 | **`20/20` (`100.0%`)** | `20/20` | **`0` (`0 / 0`)** | `101.03 s`·`91.35 s` |
| **강건성 소계** | **강건성 3대 맵 $\times$ Sim/Real** | **60** | **`59/60` (`98.3%`)** | **`59/60` (`98.3%`)** | **`0` (`0 / 0`)** | **`90.82 s` / `5.70 cm`** |
| **전체 합계** | **Phase 4 100-Trial 통합** | **100** | **`89/100` (`89.0%`)** | **`94/100` (`94.0%`)** | **`8` (`0 / 8`)** | **`88.12 s` / `6.31 cm`** |
| **동적 대조군 A** | Phase 3 Option 2 (Sim 20T) | 20 | `4/20` (`20.0%`) | — | `16/20` | 기준 대조군 A |
| **동적 대조군 B** | Phase 4 Ablation OFF (`stepB4_ablation_off_*`) | 40 | `7/40` (`17.5%`) | — | `30/40` | 기준 대조군 B |
| **동적 최종 안정화** | **Phase 4 (`opt1_fix_*`, 벽체 필터·HOLD 상한)** | **40** | **`31/40` (`77.5%`)** | — | **`6/40`** | vs B: **`p = 1.11×10⁻⁷`** |

![Fig. 5. dynamic_crossfire_alley 동일 맵(Trial #5) 주행 궤적 진화 비교](../images/evolution_full_roadmap_simple.png)
*Fig. 6. `dynamic_crossfire_alley` 동일 맵(Trial #5) 주행 궤적 진화 비교: Baseline(Gate 2 충돌·정지) $\to$ Phase 2-B·Phase 3(Gate 1 교차 기둥 충돌) $\to$ Phase 4(2D 측면 레인 사전 정렬 + IMM 위상 대기 + 2-Circle Soft CBF-QP 무충돌 복귀, 종말오차 $7.49\,\text{cm}$).*

Phase 4는 100-Trial 전체에서 엄격 무충돌 $89/100$($89.0\%$, 도착 $94/100$, Pass 평균 복귀시간 $88.12\,\text{s}$, 평균 종말오차 $6.31\,\text{cm}$)을 기록하였다. 강건성 3대 맵 60회에서는 충돌 $0$건($59/60 = 98.3\%$)을 달성하여 Phase 3 대조군($22/30 = 73.3\%$, 충돌 $8/30$) 대비 유의한 향상을 보였으며($p = 5.17\times 10^{-4}$), 연기 오염(`smoke_lidar_corruption`)과 U자 포켓(`u_pocket_trap`) 모두 $20/20$ 전수 통과하였다.

동적 2대 맵 40회 절제 검증에서 CBF-QP·IMM·스케줄러를 비활성화한 **Phase 4 Ablation OFF**는 $7/40$($17.5\%$, 충돌 $30/40$)로 급락한 반면, 초기 통합 Phase 4는 $30/40$($75.0\%$, vs Ablation OFF $p = 3.93\times 10^{-7}$; vs Phase 3 $4/20$ $p = 7.53\times 10^{-5}$)을 달성하였고, 정적 벽체 공선성 필터와 구역 HOLD 상한 패치를 반영한 **Phase 4 최종 안정화** 모델은 `crossfire + Sim`이 $8/10$으로 개선되며 합계 **$31/40$($77.5\%$, 충돌 $6/40$, vs Ablation OFF $p = 1.11\times 10^{-7}$)**에 도달하였다. 단, 본 절제 검증은 안전 모듈 일괄 비활성화(all-OFF) 대비 일괄 활성화(all-ON) 비교이며, CBF-QP·IMM·스케줄러 각각의 개별(leave-one-out) 기여도 분해는 후속 과제로 남긴다. 100-Trial 전 구간 실시간 제어 텔레메트리에서 CBF-QP 풀이 시간은 평균 $0.407\,\text{ms}$(동적 $0.444\,\text{ms}$, 강건성 $0.382\,\text{ms}$), 최대 $1.941\,\text{ms}$($< 2.0\,\text{ms}$)였으며 최소 제어 주기는 $12.959\,\text{Hz}$(평균 $59.34\,\text{Hz}$)로 실시간 요건을 충족하였다.

---

### 5.3 시맨틱 10-Trial 평가 및 Phase 2-B 비퇴행 검증
2D LiDAR 스캔 평면 아래의 저상 장애물 2개($h=0.095\,\text{m}$)와 유해가스 구역($r=0.55\,\text{m}$)이 복귀 경로에 배치된 `disaster_semantic_rescue_world`에서 동일 개선 Outbound 경유지(`out_wps`, `enable_semantic_astar_cost:=true`) 하네스로 4개 모드를 각 10회 공정 평가하였다(Table V, Fig. 7).

**Table V. 시맨틱 재난 월드 10-Trial 4-모드 공정 비교 (동일 `out_wps` 하네스)**

| 평가 모드 | Outbound / Arrival / CF | Strict Hazard-Free | 위반 (`low/wall/gas`) | `mq2_escape` / `max_dyn` | 평균 최소 이격 (저상 / 가스) | 평균 복귀시간 / 종말오차 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Phase 2-B (시맨틱 미인식)** | `10/10` / `9/10` / `6/10` | `2/10` (`20.0%`) | `4 / 2 / 5` | `0` / `0` | `0.2935 m` / `0.4644 m` | `56.91 s` / `28.40 cm` |
| **Phase 3 (시맨틱 인식)** | `10/10` / `10/10` / `10/10` | **`10/10` (`100.0%`)** | **`0 / 0 / 0`** | `0` / `0` | `0.5838 m` / `0.8196 m` | `38.26 s` / `3.51 cm` |
| **Phase 4 (Sim)** (`phase4_sim`) | `10/10` / `10/10` / `10/10` | **`10/10` (`100.0%`)** | **`0 / 0 / 0`** | **`0`** / **`0`** | `0.5881 m` / **`0.8548 m`** | `38.92 s` / **`3.50 cm`** |
| **Phase 4 (Real TB3)** (`phase4_real`) | `10/10` / `10/10` / `10/10` | **`10/10` (`100.0%`)** | **`0 / 0 / 0`** | **`0`** / **`0`** | **`0.6037 m`** / `0.8320 m` | `38.35 s` / **`3.54 cm`** |

![Fig. 6. 시맨틱 검증(Phase 4 Real TB3 트랙 Trial #10, Seed 3336)의 2D 주행 궤적 및 위험 반경 오버레이](../images/evidence_v4/phase4_real_trial10_trajectory_overlay.png)
*Fig. 6. 시맨틱 검증(Phase 4 Real TB3 트랙 Trial #10, Seed 3336)의 2D 주행 궤적 및 위험 반경 오버레이. 통신 단절 전 캐싱된 저상 장애물($0.690\,\text{m}$ 이격)과 가스 구역($0.704\,\text{m}$ 이격)을 `mq2_escape` 오발동($0$건) 및 동적 오탐($0$건) 없이 선제 우회하여 $38.0\,\text{s}$, 종말오차 $3.42\,\text{cm}$로 복귀하였다.*

시맨틱 정보를 인지하지 못하는 Phase 2-B는 저상 충돌 4건, 벽 충돌 2건, 가스 침범 5건이 발생하며 $2/10$($20.0\%$)에 그친 반면, **Phase 4 (Sim)**과 **Phase 4 (Real TB3)**는 모두 위반 $0/0/0$으로 **$10/10$($100.0\%$)** 엄격 무위험 복귀를 달성하였다(개별 양측 Fisher $p = 7.14\times 10^{-4}$; 동일 시드 공유 $20/20$ 통합 탐색적 비교 시 $p = 7.69\times 10^{-6}$). 정적 벽체 공선성 필터 적용 전에는 정적 시맨틱 월드에서 사선 벽체 조각에 의한 동적 오탐(`max_dyn = 2`)으로 $8/10$ 통과에 머물렀으나, 필터 및 `mq2_escape` 내부 반경 분리 적용 후 두 트랙 모두 $\text{max\_dyn}=0$, $\text{mq2\_escape}=0$ 및 평균 종말오차 $3.50$에서 $3.54\,\text{cm}$를 달성하였다. 아울러 조난자·저상 장애물·가스·2차 낙석이 동시에 투입되는 6단계 동일 맵 비교(`comp5_semantic_rescue`)에서도 Baseline부터 Phase 2-B까지의 4개 단계는 모두 저상 충돌로 실패한 반면 Phase 3와 Phase 4만 무위반 완주(`PASS`, Phase 4 최소 저상 이격 $0.543\,\text{m}$, 가스 이격 $0.787\,\text{m}$)에 성공하였다. 또한 무위험 구간(`Ch1=Ch2=Ch3=0`)에서 Phase 4 ONNX의 수치적 비퇴행 오차는 Sim·Real TB3 두 모델 모두 정확히 $\text{max\_abs\_diff} = 0.0$으로 검증되었다.

---

### 5.4 RPi 4 실기 온보드 지연 실측 및 1차 실내 주행 패치
실물 TurtleBot3 Burger에 탑재된 **Raspberry Pi 4 Model B Rev 1.4**(`aarch64`, Python 3.10.12, `onnxruntime 1.19.2`, `numpy 1.26.4`)에서 실차 배포용 4채널 정책 `real_tb3_policy_student_phase4.onnx`($413,467\,\text{bytes}$, 약 $403.8\,\text{KB}$, 입력 $[1, 1120]$)에 대해 워밍업 50회 후 연속 1,000회 온보드 추론 지연을 실측하였다(`rpi4_onnx_latency_benchmark.json`, Table VI). 단일 스레드(`threads=1`) 설정이 스레드 동기화 오버헤드가 있는 `threads=4`(평균 $2.691\,\text{ms}$)보다 오히려 빠르고 안정적이었으며, 평균 **$2.405\,\text{ms}$**, 중앙값 $1.794\,\text{ms}$, $\text{p95}=5.258\,\text{ms}$로 $10\,\text{Hz}$ 제어 주기($100\,\text{ms}$) 예산의 **$2.41\%$**만을 점유함을 확인하였다.

**Table VI. 실물 Raspberry Pi 4 Model B Rev 1.4 온보드 4채널 ONNX 추론 지연 실측 ($N=1,000$)**

| ORT 스레드 설정 | Mean | p50 | p95 | p99 | Max | 10 Hz 예산 점유율 |
| :---: | :---: | :---: | :---: | :---: | :---: | :---: |
| **`threads=1`** | **`2.405 ms`** | `1.794 ms` | **`5.258 ms`** | `13.440 ms` | `29.487 ms` | **`2.405%`** |
| `threads=4` | `2.691 ms` | `1.730 ms` | `5.979 ms` | `19.348 ms` | `52.906 ms` | `2.691%` |

나아가 1차 실물 실내 주행 테스트 과정에서 식별된 현장 엔지니어링 결함들을 커밋 `03bd890`, `5876fda`, `b74457e` 및 트러블슈팅 보고서(`docs/TROUBLESHOOTING_REPORT.md`)를 통해 다음과 같이 해결·검증하였다.

1. **ArUco 3D 거리 축소 오차 및 IMX219 Full-FOV 정상화(`5876fda`, `b74457e`):** 줄자 실측 $24$에서 $30\,\text{cm}$ 거리에서 화면 추정치가 $8$에서 $18\,\text{cm}$로 축소되던 원인이 마커 규격 불일치($5.0\,\text{cm}$ 기본값 vs 실제 `DICT_4X4_50` $6\times 6$ 격자 전체 폭 $10.0\,\text{cm}$)와 `camera_ros` 기본 $640\times 480$ 중앙 크롭 화각 왜곡(유효 초점거리 약 $1,325.0\,\text{px}$)에 있음을 규명하였다. 마커 크기를 시뮬·실차 모두 $0.10\,\text{m}$로 통일하고 `sensor_mode:=1640:1232` Full-FOV $2\times 2$ 비닝($f_x=f_y=530.0\,\text{px}$, $15\,\text{FPS}$, `jpeg_quality:=70`) 및 비유효 `camera_info` 무시·해상도 비례 자동 스케일링을 적용해 거리 추정 정밀도와 Wi-Fi 대역폭 안정성을 동시에 확보하였다.
2. **VPN 지터에 의한 가짜 비상정지 제거:** Tailscale VPN 및 CycloneDDS 정적 유니캐스트 환경에서 $50$에서 $150\,\text{ms}$ 핑 스파이크로 인해 $3.0\,\text{s}$ 하트비트 워치독이 오작동하던 문제를 사설 공유기 로컬 Wi-Fi 내부망(`192.168.0.x`) 직결로 전환하여 통신 지연을 $1$에서 $5\,\text{ms}$로 안정화하고 오발동을 $100\%$ 차단하였다.
3. **실차 측면 진동·코너 A\* 기아·도킹 잔존 회전 패치(`03bd890`):** 실내 복도 벽 근접 시 2-Circle 횡방향 특이점 완화, 2D 분리형 거리 변환 가속 및 열린 공간 불필요 `soft_cost=5.0` 제거, 지름길과 후행 경유지 탐색 예산 분리, 열린 코너 RL-A\* 조향 상쇄 가드, 데드존 후 CBF 재검증 및 `cancel_aruco_docking()` 즉시 정지를 반영하였다. 해당 패치들은 신규 회귀 스위트(`test_lateral_stall_fixes` $6/6$, `test_real_field_fixes` $9/9$)를 포함해 핵심 런타임·안전 10개 단위 테스트 스위트에서 $116/117$ 통과(전체 12스위트 $139/142$ 통과)로 검증되었다.

---

## VI. 논의 및 한계점 (Discussion & Limitations)

본 연구는 통신 단절 재난 복귀에서 안전성과 기동성의 균형을 체계적으로 개선하였으나, 학술적 엄밀성과 Sim-to-Real 과장 방지를 위해 다음 5가지 한계점을 명확히 밝힌다.

1. **실차 다회 정량 벤치마크 미수행:** 본문에 보고된 $84.0\%$(150-Trial), $89.0\%$(100-Trial), $10/10$(시맨틱) 성공률은 모두 Gazebo 11 물리 시뮬레이션 실측치이며, 이 중 `Phase 4 (Real TB3)` 트랙 역시 실차 물리 파라미터와 도메인 무작위화로 학습된 정책을 시뮬레이터에서 평가한 결과다. 실물 TurtleBot3 Burger(RPi 4)에서는 온보드 ONNX 추론 지연 실측($2.405\,\text{ms}$)과 Host 관제 연동, 1차 실내 주행 디버깅·비전 패치까지 완료되었으나, 다회차 반복 실차 복귀 성공률 집계와 RPi 4 온보드 CBF-QP의 장시간 연속 주행 지연 로깅, 그리고 단위 테스트($8/8$)를 마친 MQ-2 + ADS1115 가스 센서의 실물 가스 노출 검증 및 안전 모듈별 개별(leave-one-out) 절제 분석은 아직 수행되지 않았다.
2. **비주기·의도 기반 보행자 예측 및 시뮬레이션 위상 분산:** 현재 2-모델 IMM은 등속 직선(CV)과 1차원 조화 왕복(Harmonic) 운동학에 특화되어 있어 급정지, 급선회 및 사회적 상호작용이 수반되는 비주기적 인간 보행자의 의도 예측에는 한계가 있다. 또한 Gazebo의 동적 장애물 플러그인이 에피소드 리셋 시 전역 시뮬레이션 시각(`t_sim`) 위상을 초기화하지 않아 동일 시드에서도 실행 시점에 따른 표본 분산이 잔존한다.
3. **초고속 장애물에 대한 물리적 회피 한계:** TurtleBot3 Burger의 최대 선속도($0.15$에서 $0.20\,\text{m/s}$) 대비 $2.8$에서 $3.0$배 이상 빠르게 접근하는 초고속 동적 장애물에 대해서는 구동기의 기구학적 가감속 한계와 제동 거리 제약으로 인해 CBF-QP와 시공간 스케줄러만으로 물리적 무충돌을 보장할 수 없다.
4. **통신 단절 이후 신규 비전 객체 탐지 불가:** 통신 연결 중 탐지되어 온보드 `SemanticObjectCache`에 백업된 조난자·저상 장애물과 온보드 MQ-2가 실시간 감지하는 신규 가스 구역은 단절 후에도 완벽히 회피할 수 있으나, 통신이 완전히 끊긴 뒤 새롭게 시야에 등장하는 조난자나 저상 물체는 Host PC의 `YOLO26n` 링크 중단으로 인해 비전 탐지가 불가능하다. 또한 종말 ArUco 도킹은 출발 기지 정면 벽에 마커가 가시적으로 배치되어 있다는 기하 가정을 전제한다.
5. **등방성 원형 가스 모델 및 실물 가스 살포 제약:** 시뮬레이션과 Fig. 6의 원형 가스 구역($r=0.55\,\text{m}$)은 재현 가능한 정량 평가와 보수적 안전 격리 반경을 위한 등방성 근사이며, 실제 실내 기류·부력에 따른 비대칭 확산 플룸(advection-diffusion plume)을 반영하지 못한다. 또한 실물 MQ-2·ADS1115 하드웨어 결선은 완료되었으나 실내 안전 제약상 실제 가연성·유해 가스를 살포하는 필드 실험은 수행하지 못하였으며, 향후 안전 대체 기체(에탄올 증기 등)와 실시간 가스 분포 매핑(GDM)으로 확장해야 한다.

---

## VII. 결론 및 향후 연구 (Conclusion)

본 논문은 통신 단절 및 유해가스 누출 재난 환경에서 외부 관제 없이 Raspberry Pi 4 온보드 연산만으로 안전하게 기지로 귀환하는 TurtleBot3 Burger 자율 복귀 시스템(Phase 4)을 제안하였다. 비시맨틱 비퇴행($\text{max\_abs\_diff}=0.0$)을 보장하는 $1120$차원 `frozen_residual` 4채널 CVaR-PPO ONNX 정책, 전·후방 2-Circle Soft CBF-QP($0.407\,\text{ms}$), $5\,\text{Hz}/10\,\text{Hz}$ 비파괴 외삽 CV+Harmonic IMM 및 정적 벽체 공선성 필터, 기하 조건부 시공간 회피(`CrossingLaneScheduler` 및 축방향 스윕 A\*), 순수 관측 2분기 2D SVD ICP 및 $10.0\,\text{cm}$ 단일 ArUco 도킹을 단일 $10\,\text{Hz}$ 폐루프로 통합하였다. Gazebo 11 150-Trial 전수 벤치마크에서 엄격 무충돌 복귀율 $84.0\%$($+20.0\%\text{p}$)와 충돌 $77.8\%$ 감소를 달성하고 100-Trial 동적·강건성($89.0\%$) 및 시맨틱 10-Trial($100\%$) 성능을 입증하였으며, 실물 RPi 4 온보드 추론 지연($2.405\,\text{ms}$)과 1차 실내 주행 안정화 패치를 검증하였다.

MQ-2 + ADS1115 가스 센서의 실물 납땜 결선은 완료하였으나 실내 연구실 안전 제약상 실제 유해가스를 살포하는 필드 실험은 수행하지 못하였다. 향후 연구에서는 첫째, 안전 대체 기체 기반 가스 실증과 함께 실제 실내 복도·협소 문틀·연막·동적 교차 장애물 환경에서 다회차 정량 실차 필드 벤치마크와 RPi 4 온보드 전 모듈 통합 지연 측정을 수행할 예정이다. 둘째, 비주기 보행자 상호작용 예측을 위한 경량 다중 가설 궤적 예측기와 RPi 4 전용 저전력 NPU(Hailo 등) 기반 온보드 경량 비전 추론기를 결합하여 통신 단절 이후 신규 등장하는 저상 위험물과 조난자까지 완전 독립적으로 인지·회피하도록 확장할 계획이다.

---

## 참고 문헌 (References)

[1] R. A. Brooks, "A robust layered control system for a mobile robot," *IEEE Journal on Robotics and Automation*, vol. 2, no. 1, pp. 14–23, 1986.

[2] J. Borenstein and L. Feng, "Measurement and correction of systematic odometry errors in mobile robots," *IEEE Transactions on Robotics and Automation*, vol. 12, no. 6, pp. 869–881, 1996.

[3] R. Siegwart, I. R. Nourbakhsh, and D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed. MIT Press, 2011.

[4] K. S. Arun, T. S. Huang, and S. D. Blostein, "Least-squares fitting of two 3-D point sets," *IEEE Transactions on Pattern Analysis and Machine Intelligence*, vol. 9, no. 5, pp. 698–700, 1987.

[5] P. J. Besl and N. D. McKay, "A method for registration of 3-D shapes," *IEEE Transactions on Pattern Analysis and Machine Intelligence*, vol. 14, no. 2, pp. 239–256, 1992.

[6] F. Lu and E. Milios, "Robot pose estimation in unknown environments by matching 2D range scans," *Journal of Intelligent and Robotic Systems*, vol. 18, no. 3, pp. 249–275, 1997.

[7] A. Elfes, "Using occupancy grids for mobile robot perception and navigation," *Computer*, vol. 22, no. 6, pp. 46–57, 1989.

[8] P. E. Hart, N. J. Nilsson, and B. Raphael, "A formal basis for the heuristic determination of minimum cost paths," *IEEE Transactions on Systems Science and Cybernetics*, vol. 4, no. 2, pp. 100–107, 1968.

[9] R. C. Coulter, *Implementation of the Pure Pursuit path tracking algorithm*, Tech. Rep. CMU-RI-TR-92-01, Carnegie Mellon University, 1992.

[10] S. Macenski, S. Singh, F. Martín, and J. Ginés, "Regulated pure pursuit for robot path tracking," *Autonomous Robots*, vol. 47, pp. 685–694, 2023.

[11] S. Thrun *et al.*, "Stanley: The robot that won the DARPA Grand Challenge," *Journal of Field Robotics*, vol. 23, no. 9, pp. 661–692, 2006.

[12] A. D. Ames, X. Xu, J. W. Grizzle, and P. Tabuada, "Control Barrier Function Based Quadratic Programs for Safety Critical Systems," *IEEE Transactions on Automatic Control*, 2017.

[13] H. A. P. Blom and Y. Bar-Shalom, "The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients," *IEEE Transactions on Automatic Control*, 1988.

[14] P. Fiorini and Z. Shiller, "Motion Planning in Dynamic Environments Using Velocity Obstacles," *The International Journal of Robotics Research*, 1998.

[15] S. Fujimoto, H. van Hoof, and D. Meger, "Addressing function approximation error in actor-critic methods," in *Proceedings of ICML*, PMLR, vol. 80, 2018, pp. 1587–1596.

[16] J. Schulman, F. Wolski, P. Dhariwal, A. Radford, and O. Klimov, "Proximal policy optimization algorithms," *arXiv:1707.06347*, 2017.

[17] M. Jiang, E. Grefenstette, and T. Rocktäschel, "Prioritized level replay," in *Proceedings of ICML*, PMLR, vol. 139, 2021, pp. 4940–4950.

[18] A. Kumar, Z. Fu, D. Pathak, and J. Malik, "RMA: Rapid motor adaptation for legged robots," in *Robotics: Science and Systems (RSS)*, 2021.

[19] J. Tobin, R. Fong, A. Ray, J. Schneider, W. Zaremba, and P. Abbeel, "Domain randomization for transferring deep neural networks from simulation to the real world," in *IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*, 2017, pp. 23–30.

[20] S. Ross, G. Gordon, and D. Bagnell, "A reduction of imitation learning and structured prediction to no-regret online learning," in *Proceedings of AISTATS*, PMLR, vol. 15, 2011, pp. 627–635.

[21] A. A. Rusu *et al.*, "Policy distillation," in *International Conference on Learning Representations (ICLR)*, 2016.

[22] W. Hess, D. Kohler, H. Rapp, and D. Andor, "Real-time loop closure in 2D LIDAR SLAM," in *IEEE International Conference on Robotics and Automation (ICRA)*, 2016, pp. 1271–1278.

[23] S. Macenski and I. Jambrecic, "SLAM Toolbox: SLAM for the dynamic world," *Journal of Open Source Software*, vol. 6, no. 61, p. 2783, 2021.

[24] S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, "Robot Operating System 2: Design, architecture, and uses in the wild," *Science Robotics*, vol. 7, no. 66, p. eabm6074, 2022.

[25] N. Koenig and A. Howard, "Design and use paradigms for Gazebo, an open-source multi-robot simulator," in *IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)*, 2004, pp. 2149–2154.

[26] J. Redmon, S. Divvala, R. Girshick, and A. Farhadi, "You only look once: Unified, real-time object detection," in *IEEE Conference on Computer Vision and Pattern Recognition (CVPR)*, 2016, pp. 779–788.

[27] A. Radford, J. W. Kim, T. Xu, G. Brockman, C. McLeavey, and I. Sutskever, "Robust speech recognition via large-scale weak supervision," in *Proceedings of ICML*, PMLR, vol. 202, 2023, pp. 28492–28518.

[28] S. Garrido-Jurado, R. Muñoz-Salinas, F. J. Madrid-Cuevas, and M. J. Marín-Jiménez, "Automatic generation and detection of highly reliable fiducial markers under occlusion," *Pattern Recognition*, vol. 47, no. 6, pp. 2280–2292, 2014.

[29] T. Collins and A. Bartoli, "Infinitesimal plane-based pose estimation," *International Journal of Computer Vision*, vol. 109, no. 3, pp. 252–286, 2014.

[30] Z. Zhang, "A flexible new technique for camera calibration," *IEEE Transactions on Pattern Analysis and Machine Intelligence*, vol. 22, no. 11, pp. 1330–1334, 2000.

[31] 이은원, 김진현, "장애물 정보를 포함한 SLAM 기반 실시간 환경 맵핑 알고리즘의 개발 및 구현," *로봇학회 논문지 (Journal of Korea Robotics Society)*, vol. 20, no. 2, pp. 245–251, 2025.

