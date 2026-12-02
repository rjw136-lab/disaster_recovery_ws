# 통신 단절 및 유해가스 재난 환경에서 4채널 비퇴행 문맥 강화학습, 2-원 연성 제어 장벽 함수 및 시공간 스케줄링 기반 온보드 자율 복귀

**Onboard Autonomous Retro-Traversal and Safe Recovery for Indoor Mobile Robots via Non-Regressive 4-Channel Context-RL, 2-Circle Soft CBF-QP, and Spatio-Temporal Scheduling**

노종우 (Jongwoo Ro) · 경북대학교 (Kyungpook National University)  
Source code and benchmark logs: https://github.com/rjw136-lab/disaster_recovery_ws

---

## 초록 (Abstract)

실내 재난 현장에서는 통신 단절과 유해가스 누출로 원격 탐사 로봇이 고립되기 쉽다. 본 논문은 하트비트 타임아웃($3.0\,\text{s}$) 또는 가스 경보 임계치($g_{\text{level}}\ge 0.40$) 조건에서 Raspberry Pi 4 온보드 연산만으로 기지에 귀환하는 TurtleBot3 Burger 자율 복귀 시스템(**Proposed**)을 제안한다. 단일 평면 2D LiDAR($z=0.171\,\text{m}, 5\,\text{Hz}$)의 한계를 극복하기 위해 (1) 보조 채널 영입력 시 정책 수준 수치 비퇴행($\text{max\_abs\_diff}=0.0$)을 보장하는 $1120$차원 `frozen_residual` 4채널 CVaR-PPO ONNX 정책, (2) 전·후방 2-Circle Soft CBF-QP($0.424\,\text{ms}$), (3) $5\,\text{Hz}/10\,\text{Hz}$ CV+Harmonic IMM 및 정적 벽체 공선성 필터, (4) 기하 조건부 시공간 회피(`CrossingLaneScheduler`/축방향 스윕 A*), (5) 순수 관측 2분기 2D SVD ICP와 단안-LiDAR 시맨틱 A*를 통합하였다(단일 ArUco 도킹 및 MQ-2 하드웨어 인터페이스는 보조 모듈로 구현). Gazebo 11 150회 평가에서 엄격 무충돌 복귀율 $84.0\%$($126/150$, 3-Ch Semantic-RL 대비 $+20.0\%\text{p}$, 비대응 양측 Fisher exact $p=1.18\times 10^{-4}$), 전용 동적 40회 최종 안정화 $77.5\%$($31/40$)·강건성 60회 $98.3\%$($59/60$), 시맨틱 10-Trial 트랙별 $10/10$을 달성하였고, 실물 RPi 4에서 ONNX 추론 평균 $2.405\,\text{ms}$($\text{p95}=5.258\,\text{ms}$)와 1차 실내 주행 점검을 확인하였다.

> **Abstract—**Indoor disaster zones frequently sever wireless links, isolating teleoperated robots. We present an onboard autonomous recovery system (Proposed) for a TurtleBot3 Burger on a Raspberry Pi 4 triggered by a $3.0\,\text{s}$ heartbeat loss or a gas alert threshold ($g_{\text{level}}\ge 0.40$). To overcome single-plane 2D LiDAR limits ($z=0.171\,\text{m}, 5\,\text{Hz}$), we integrate: (1) a $1120$-D `frozen_residual` 4-channel CVaR-PPO ONNX policy with policy-level numerical non-regression ($\text{max\_abs\_diff}=0.0$ under zeroed auxiliary channels); (2) a 2-Circle Soft CBF-QP ($0.424\,\text{ms}$ mean in the final 100-trial batch); (3) a $5\,\text{Hz}/10\,\text{Hz}$ CV+Harmonic IMM tracker with a static wall-fragment filter; (4) geometry-conditioned spatio-temporal branching; and (5) observation-only two-branch 2D SVD ICP with semantic A* (while single-marker ArUco docking and MQ-2 hardware interfacing are implemented as auxiliary onboard modules). Across 150 Gazebo 11 trials, Proposed achieves $84.0\%$ strict collision-free recovery ($+20.0\%\text{p}$ over 3-Ch Semantic-RL in an unpaired batch, two-sided Fisher exact $p=1.18\times 10^{-4}$), $77.5\%$ ($31/40$) in final stabilized dynamic trials, $98.3\%$ ($59/60$) in robustness trials, and $10/10$ per track in semantic trials. On physical RPi 4 hardware, ONNX inference averages $2.405\,\text{ms}$ ($\text{p95}=5.258\,\text{ms}$) with first-pass indoor field verification; multi-trial physical benchmarks, quantitative ArUco docking trials, and physical gas-release experiments remain future work.

**Index Terms—** Disaster Robotics, Autonomous Retro-Traversal, Control Barrier Functions, Safe Reinforcement Learning, Interacting Multiple Model, Semantic SLAM, Edge Computing

---

## I. 서론 (Introduction)

건물 붕괴, 지하 터널 사고, 연기 및 가연성 가스 누출이 복합된 실내 재난 현장에서는 차폐와 다중 경로 페이딩으로 무선 통신이 쉽게 두절된다. 외부 관제 서버에 의존하는 탐사 로봇은 링크 상실 즉시 현장에 고립되므로, 상위 관제가 끊겨도 온보드 제어기 내부에서 생존·복귀 루프를 독립 마감하는 포섭 아키텍처 [1] 기반 자율 복귀 기술이 필수적이다.

그러나 저전력 소형 플랫폼인 TurtleBot3 Burger(Raspberry Pi 4 4GB, IMX219 단안 카메라, $5\,\text{Hz}$ 2D LiDAR LDS-01)에서 단순 오도메트리 역추적과 평면 스캔에만 의존하면 4가지 한계가 발생한다: (1) **2차 낙석 및 U자 포켓 고립**—진입 후 붕괴한 3D 잔해가 퇴로를 막을 때 단순 LIFO 역추적은 우회하지 못하고 정체된다; (2) **저상 장애물·가스 비가시성**—LDS-01 스캔 높이($z=0.171\,\text{m}$) 아래의 저상 잔해($h=0.095\,\text{m}$)와 가스 구역은 점군에 관측되지 않으며 단절 후에는 호스트 비전 추론도 중단된다; (3) **협로 스침 충돌**—약 $0.28\,\text{m}$ 문틀 통과 시 전·후 차체 회전 반경 차이와 $0.12\,\text{m}$ 사각지대로 측면 스침(`lidar_collision`)이 누적된다(선행 3-Ch Semantic-RL 150회 평가에서 도착률 $94.0\%$ 대비 스침 53건으로 엄격 무충돌 $64.0\%$ 기록); (4) **동적 교차 장애물**—협소 게이트 횡단 왕복 장애물(`dynamic_crossfire_alley`)에서 단순 정지나 등속 예측만으로는 안전 창을 찾지 못해 선행 모델 모두 $0/10$에 머물렀다.

이를 해결하기 위한 본 연구(**Proposed**)의 핵심 기여는 다음과 같다.
1. **정책 수준 비퇴행 4채널 Context-RL 및 Dual-Track 안전 증류:** 동결된 1-Ch Context-RL 백본과 영-게이트 Pre-Tanh 잔차 어댑터를 결합한 $1120$차원 4채널 정책으로 보조 채널 영입력(`Ch1=Ch2=Ch3=0`) 시 정책 출력의 수치적 일치($\text{max\_abs\_diff}=0.0$)를 보장하고, CVaR-PPO·PID Lagrangian·PLR·비용 가중 DAgger로 RPi 4 평균 $2.405\,\text{ms}$ 추론 ONNX 정책을 구축하였다.
2. **전·후방 2-Circle Soft CBF-QP 안전 필터:** 비대칭 2-원 커버링과 쌍별 독립 완화 변수를 해석적으로 소거한 Pure-NumPy $2\times 2$ PDAS 해법과 초근접 광선 래치로 평균 $0.424\,\text{ms}$(최종 100회 배치) 내 안전 투영을 달성하였다.
3. **5 Hz/10 Hz 비파괴 외삽 CV+Harmonic IMM 및 벽체 필터:** $5\,\text{Hz}$ 스캔 갱신과 $10\,\text{Hz}$ 비파괴 외삽을 분리하고 PCA 주축 조화 예측과 정적 벽체 조각 공선성 필터를 결합해 시맨틱 10-Trial 정적 환경 동적 오탐 $0$건을 달성하였다.
4. **기하 조건부 시공간 회피 분리:** 월드 좌표 하드코딩 없이 개구부 폭($<1.85\,\text{m}$)과 주축 내적만으로 2D 측면 레인 스케줄러와 광폭 회랑 축방향 스윕 연성 비용맵($w_{\text{band}}=3.8$)을 자동 분기하였다.
5. **순수 관측 2분기 2D ICP 및 시뮬·실기 분리 검증:** 시뮬레이션 파라미터 참조 없는 2분기 SVD ICP와 단안-LiDAR 시맨틱 A*를 통합하고 Gazebo 11 대규모 벤치마크와 실물 RPi 4 추론 지연·1차 실내 점검을 엄격히 구분 검증하였다(ArUco 도킹 및 MQ-2 하드웨어 인터페이스는 보조 모듈로 구현).

---

## II. 관련 연구 (Related Work)

**재난·통신 단절 자율 복귀 및 스캔 매칭:** 지하·재난 환경 탐사 로봇은 통신 두절 시 온보드 자율 귀환 및 강건한 위치 추정이 필수적이다 [1], [2]. 단순 오도메트리 역추적은 바퀴 슬립 누적 오차 [3], [4]에 취약하며, 이를 보정하기 위한 SVD 점군 정합 [5], ICP [6], 2D 레이저 스캔 매칭 [7] 및 SLAM [26], [27]이 널리 연구되었다. 본 연구는 전역 지도 재구축 없이 $0.30\,\text{m}/25^\circ$ 키프레임 스캔 대조와 순수 관측 지표 기반 2분기 SVD ICP로 연기·오염 스캔과 정상 스캔을 분리 처리한다.

**안전 강화학습 및 제어 장벽 함수(CBF-QP):** 점유 격자 [8] 기반 A* [9], Pure Pursuit [10], Regulated Pure Pursuit [11], Stanley 제어 [12] 등 고전 제어기는 동적·복합 장애물에서 유연성이 제한되며, 순수 DRL [19], [20]은 다채널 확장 시 기존 주행 성능 망각과 안전 제약 위반 위험을 겪는다. 이를 해결하기 위해 CBF-QP 안전 필터 [13]와 강화학습을 결합한 안전 강화학습 [14], 문맥 적응 [22], PLR [21], 도메인 무작위화 [23], DAgger·정책 증류 [24], [25]가 제안되었다. 본 시스템은 영-게이트 잔차 구조와 CVaR 제약을 결합해 보조 채널 영입력 시 정책 수준 수치 비퇴행을 유지하고, 단일 원 CBF의 후방 스윙 누락과 특이점 문제를 비대칭 2-원 커버링으로 보완하였다.

**동적 장애물 회피 및 시맨틱 인지:** 동적 환경 회피에서는 속도 장애물 [16], ORCA [17], 심층 강화학습 기반 군중 회피 [18] 및 다중 모델 추적(IMM) [15]이 대표적이다. 본 연구는 저사양 온보드 CPU에서 $5\,\text{Hz}$ LiDAR에 맞춘 비파괴 외삽 CV+Harmonic IMM과 기하 조건부 2D 측면 레인 스케줄러를 결합하였다. 또한 ROS 2 [28]·Gazebo [29] 환경에서 단안 비전(YOLO26 [30])·음성(Whisper [31]) 기반 위험물 캐시와 시맨틱 A*를 통합하고, 보조 귀환 모듈로 단일 ArUco 마커 [32] 및 IPPE `solvePnP` [33], [34] 도킹 인터페이스를 구현하였다.

---

## III. 시스템 아키텍처 및 문제 정의

### A. Host PC 관제와 RPi 4 온보드 제어 분리 및 상태 머신
시스템은 원격 AI 관제와 온보드 생존 제어를 물리적으로 분리한다. **Host PC**(WSL2, GTX 1050 Ti)는 웹 관제 HUD(포트 8080), $10\,\text{Hz}$ `/heartbeat` 및 `/cmd_vel_remote` 송신, `YOLO26n`(`yolo26n.pt` [30], FP16, $15\,\text{FPS}$, $270^\circ$ 보정), `Faster-Whisper`(CUDA INT8), Cartographer 및 시맨틱 맵 노드를 실행하며, 탐지된 위험·조난자 좌표를 `/semantic_map/cached_objects`로 로봇에 상시 백업한다. **RPi 4**는 온보드 복귀 제어기의 명령 게이트키퍼를 통해 평시에만 원격 명령을 통과시키고 비상시 외부 입력을 즉시 차단하여 온보드 단독 폐루프로 귀환한다.

온보드 제어기의 11단계 유한 상태 머신은 `NORMAL_TELEOP` 중 $\Delta d \ge 0.30\,\text{m}$ 또는 $|\Delta\theta| \ge 25.0^\circ$ 간격으로 경유지와 스캔 점군을 LIFO 스택에 저장한다. 하트비트 타임아웃($>3.0\,\text{s}$) 또는 가스 경보 임계치($g_{\text{level}} \ge 0.40$) 조건 시 `EMERGENCY_STOP` 및 블랙박스 트리거 후 `BACKTRACKING_ROTATE`를 거쳐 `BACKTRACKING_HYBRID`로 진입하며, Regulated Pure Pursuit, 로컬 A*, 시공간 스케줄러, 4-Ch RL, CBF-QP를 결합한다. 원점 $0.50\,\text{m}$ 이내에서는 옵션 설정 시 보조 ArUco 도킹(`HANDOVER_TO_ARUCO` $\to$ `ARUCO_DOCKING`)으로 인계하며, 비활성 조건에서는 원점 도달 시 즉시 `MISSION_COMPLETE`로 종료한다.

### B. 차동구동 기구학 및 센서 물리 제약

$$\dot{x}_r = v\cos\theta,\quad \dot{y}_r = v\sin\theta,\quad \dot{\theta} = \omega,\quad u \in [v_{\min}, v_{\max}]\times[-\omega_{\max}, \omega_{\max}] \tag{1}$$

여기서 Sim 트랙은 $v\in[-0.06, 0.20]\,\text{m/s}$, $\omega_{\max}=0.65\,\text{rad/s}$이며, 실차 프로파일은 $v\in[-0.08, 0.15]\,\text{m/s}$, $\omega_{\max}=0.55\,\text{rad/s}$ 및 최소 유효 정지마찰 보상 속도 $(0.025\,\text{m/s}, 0.08\,\text{rad/s})$를 사용한다.

- **LDS-01 LiDAR:** $(-0.032, 0, +0.171)\,\text{m}$ 장착, $5\,\text{Hz}$($360$샘플, $[0.12, 3.5]\,\text{m}$), $h<0.171\,\text{m}$ 저상 비가시성 및 $r<0.12\,\text{m}$ 사각지대 드롭아웃.
- **IMX219 카메라:** $90^\circ$ 측면 장착, Full-FOV $2\times 2$ 비닝($1640\times 1232 \to 640\times 480$, $15\,\text{FPS}$, JPEG 품질 $70$, $f_x=f_y=530.0\,\text{px}$, $c_x=320.0, c_y=240.0$).
- **MQ-2 + ADS1115:** $10\,\text{k}\Omega/20\,\text{k}\Omega$ 분압 $\le 3.33\,\text{V}$, I2C `0x48`, $\pm 4.096\,\text{V}$, $128\,\text{SPS}$ 온보드 하드웨어 인터페이스:

$$g_{\text{level}} = \mathrm{clip}\!\left(1 - \frac{R_s}{R_{s,\text{air}}},\; 0,\; 1\right), \quad R_s = \frac{V_{CC}-V_{\text{out}}}{V_{\text{out}}}R_L \tag{2}$$

---

## IV. 제안 방법론 (Proposed Methodology)

### A. 비퇴행 4채널 Context-RL 및 V100 Dual-Track 증류
관측 벡터 $s_t \in \mathbb{R}^{1120}$은 16스텝 시계열 $O_{\text{hist}}\in\mathbb{R}^{16\times 34}$($544$차원)과 $1.8\,\text{m}\times 1.8\,\text{m}$ 에고 패치 $P_{\text{ego}}\in\mathbb{R}^{4\times 12\times 12}$($576$차원: `Ch0` LiDAR, `Ch1` 저상 장애물, `Ch2` 가스·조난자, `Ch3` 동적 예측)로 구성된다. 동결된 1-Ch Context-RL 백본 출력 $z_{\text{base}}=[z_{v,\text{base}}, z_{\omega,\text{base}}]^\top$에 영-게이트 잔차를 결합하는 `frozen_residual` 구조를 사용한다:

$$g_{\text{res}} = \mathrm{clip}\!\left(\frac{\max_{c \in \{1,2,3\}} \| P_{\text{ego}}^{(c)} \|_\infty - 10^{-4}}{0.04},\; 0,\; 1\right) \tag{3}$$

$$z_{v,\text{cand}} = z_{v,\text{base}} - g_{\text{res}}\, g_{\text{brk}}\, \mathrm{ReLU}(z_{v,\text{base}} - z_{v,0}) + g_{\text{res}}\, \Delta z_v, \quad z_{\omega,\text{cand}} = z_{\omega,\text{base}}(1 - g_{\text{res}}\, g_{\text{wd}}) + g_{\text{res}}\, \Delta z_\omega \tag{4}$$

여기서 $g_{\text{brk}}=\sigma(f_{\text{brk}}(h_{\text{res}}))\in(0,1)$은 전진 감속 게이트, $g_{\text{wd}}=\sigma(f_{\text{wd}}(h_{\text{res}}))\in(0,1)$은 각속도 감쇠 게이트이며, $\Delta z_v\in(-2.5,+0.15)$, $\Delta z_\omega\in(-2.5,+2.5)$이다. Pre-Tanh 출력 $z_v$는 $v=\tfrac{v_{\max}+v_{\min}}{2}+\tfrac{v_{\max}-v_{\min}}{2}\tanh(z_v)$($v_{\min}=-0.10, v_{\max}=0.20\,\text{m/s}$)로 매핑되며, $z_{v,0}=\operatorname{atanh}\!\bigl(-(v_{\max}+v_{\min})/(v_{\max}-v_{\min})\bigr)$은 물리 속도 $v=0$에 대응하는 Pre-Tanh 영점이다. 보조 채널이 모두 $0$(`Ch1=Ch2=Ch3=0`)이면 $g_{\text{res}}=0$이 되어 신경망 정책 출력이 1-Ch 백본과 수치적으로 일치한다(정책 수준 수치 비퇴행, $\text{max\_abs\_diff}=0.0$). 시스템 수준 폐루프 주행에서는 CBF-QP 제약 및 동적 오탐에 따른 도착률 변화가 별도로 발생한다(5.1절).

Tesla V100 32GB에서 Sim($v_{\min}=-0.06$) 및 도메인 무작위화 Real($v_{\min}=-0.08$) 트랙별로 3시드 $\times 22.12\text{M} = 66.36\text{M}$ 스텝 학습을 수행하였다. PLR($\text{replay\_prob}=0.25$)과 상위 $\alpha=0.10$ 꼬리 비용 변분 $\text{CVaR}_\alpha$ 추정기 및 PID 라그랑주 승수(`train_phase2_v100.py`의 `cppo` 코드 기본값 $K_P=0.06, K_I=0.012, K_D=0.02$; 실제 학습 CLI 인자는 로그 미기록)를 결합한다(식 5--6).

Fig. 3(B)의 음수 일반화 격차($\text{Gen Gap}=\text{Train}-\text{Unseen}\approx -14$--$-28\%\text{p}$)는 훈련 롤아웃이 PLR 고난도 실패 시드 재표집($\text{replay\_prob}=0.25$), 확률적 탐색 샘플링(`deterministic=False`), 훈련 시 도메인 무작위화 및 CBF 개입 섭동을 포함하는 반면, 미관측 평가는 균일 시드에서 결정론적 평균 행동(`deterministic=True`)으로 평가하기 때문이다. 또한 Table I의 CBF-ON 적용 시 충돌률과 $\text{CVaR}_{0.10}$은 감소하지만(Sim v4.4: 충돌 $6.00\%\to 5.75\%$, $\text{CVaR}_{0.10}$ $7.535\to 7.040$; Real v3: 충돌 $7.25\%\to 4.25\%$, $\text{CVaR}_{0.10}$ $11.118\to 7.496$), 보수적 제동에 의한 타임아웃 증가(Sim v4.4: $2.50\%\to 7.00\%$, 주로 `gas_victim_corridor` $98.0\%\to 66.0\%$; Real v3: $12.25\%\to 21.25\%$)로 인해 `Unseen SR`이 하락하고 Real v3에서는 `Safe SR`도 소폭 하락($73.0\%\to 71.8\%$)하였다.

[../images/evidence_phase4_v4_4_full/phase4_cppo_learning_curves_sim.png]
[../images/evidence/phase4_cppo_learning_curves_real_tb3.png]

**Table I. V100 Dual-Track 4-Ch CPPO 배포 ONNX 검증 및 추론 지연 ($N=400$)**

| 트랙 | 크기 / $v_{\min}$ ($1120$-D) | 비퇴행 오차 | Unseen SR (OFF/ON) | Safe SR (OFF/ON) | Low-Obs CF (OFF/ON) | 지연 (mean/p95) x86 / RPi 4 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Sim v4.4** | $574.2\,\text{KB}$ / $-0.06$ | **0.0** | $91.5 / 87.3\%$ | $86.0 / \mathbf{86.8\%}$ | $92.0 / \mathbf{98.0\%}$ | $0.091/0.102\,\text{ms}$ / — |
| **Real v3** | $403.8\,\text{KB}$ / $-0.08$ | **0.0** | $80.5 / 74.5\%$ | $73.0 / 71.8\%$ | $84.0 / 80.0\%$ | $0.062/0.069$ / **2.405/5.258 ms** |

*(참고: Fig. 3 패널 (D)의 막대 지표는 Table I의 CBF-OFF 기준 `onnx_eval` 수치와 일치한다.)*

### B. 전·후방 2원 충돌 방지 필터 (2-Circle Soft CBF-QP)
전·후 오프셋 $s_f=+0.020\,\text{m}$, $s_r=-0.060\,\text{m}$, 반경 $r_c=0.098\,\text{m}$의 2-원 중심 $p_i(x)$에 대해 장벽 함수 $h_{ij}(x,t)=\|p_i(x)-o_j(t)\|^2 - r_{\text{safe},j}^2$로부터 로봇 **바디 프레임($\theta=0$)** 기준 선형 제약 $a_{ij}^\top u - b_{ij} \le \delta_{ij}$을 구성한다($\Delta x_{ij}=s_i-x_{b,j}$, $d_{ij}=\sqrt{\Delta x_{ij}^2+y_{b,j}^2}$):

$$a_{ij}^\top = [-2\Delta x_{ij},\; 2 s_i y_{b,j}], \quad \varepsilon_{\Delta t,\text{slip},ij} = d_{ij}\bigl(2\Delta v_{\text{slip}} + (|v_{\max}\omega_{\max}| + |s_i|\omega_{\max}^2 + a_{o,\max,j})\Delta t\bigr) \tag{8}$$

$$b_{ij} = \tilde{\gamma}_j(\Delta t) h_{ij} - 2(\Delta x_{ij} v_{xb,j} - y_{b,j} v_{yb,j}) - \varepsilon_{\Delta t,\text{slip},ij}$$

장애물 속도 $(v_{xb}, v_{yb})$는 장애물 관성 속도를 로봇 바디 프레임으로 투영한 값($R(\theta)^\top v_o$)이다. 초근접 광선 래치 및 가상 가스 침범($h_{\min}<0$) 시 심부 조건(온보드 MQ-2 국소 감지 시 $d<h_r$, 또는 $d<\mathrm{clip}(h_r-r_c-m_{\text{sem}},0.50h_r,0.75h_r)$)의 보조 탈출 로직(`mq2_escape`)을 결합하여 $2\times 2$ Pure-NumPy PDAS로 풀이한다.

### C. 5 Hz/10 Hz 비파괴 외삽 CV+Harmonic IMM 및 벽체 필터
$5\,\text{Hz}$ 스캔 갱신과 $10\,\text{Hz}$ 비파괴 외삽을 분리하고, 공분산 평탄도($\lambda_{\min}/\lambda_{\max}<0.008$, 수직 편차 $<0.035\,\text{m}$) 기반 정적 벽체 공선성 필터를 적용한다. 확정 트랙은 PCA 주축 $\hat{u}$ 상에서 감쇠 등속($\beta=0.35$)과 1D 조화 모델을 BIC 로그 우도비 $\Delta\ell$로 혼합한다 [15]:

$$\Delta\ell = \frac{\mathrm{SSE}_{\text{cv}}-\mathrm{SSE}_{\text{harm}}}{2\sigma_0^2} - \ln N, \quad \mu_{\text{harm}} = \frac{1}{1+e^{-\mathrm{clip}(\Delta\ell,-20,20)}} \tag{10}$$

여기서 $\sigma_0=\max(0.032\,\text{m},\sigma_{\text{meas}})$는 유효 관측 잡음 표준편차, $N$은 트랙 위치 이력 샘플 수이며, 1D 조화 모델($k_{\text{harm}}=4$)과 감쇠 등속 모델($k_{\text{cv}}=2$) 간 자유도 차 $\Delta k=2$로부터 BIC 페널티 $\tfrac{\Delta k}{2}\ln N=\ln N$이 유도된다.

### D. 기하 조건부 시공간 회피 분리
개구부 폭 $W_{\text{open}}<1.85\,\text{m}$ 및 주축 내적 조건 충족 시 `CrossingLaneScheduler`가 양측 횡방향 레인($y_l=\pm 0.38\,\text{m}$)에 대해 $4.5\,\text{s}$(30스텝) 전 구간 안전 조건을 만족하는 최소 출발 시각을 산출한다:

$$\| p_{\text{rob}}(y_l, t_{\text{launch}}+s) - p_{\text{mix}}(t_{\text{launch}}+s) \| \ge r_{\text{obs}} + 0.16 + \sigma(t_{\text{launch}}+s) \tag{12}$$

여기서 $r_{\text{obs}}$는 추적 장애물 반경, $p_{\text{rob}}(y_l, t_{\text{launch}}+s)=(x_{\text{launch}}+v_{\text{dash}}s,\,y_l)$은 발사 후 $s$초 시점의 로봇 예측 중심 좌표, $\sigma(t)=\bigl[(1-\mu_{\text{harm}})(\sigma_{\text{cv}}^2(t)+\|p_{\text{cv}}(t)-p_{\text{mix}}(t)\|^2)+\mu_{\text{harm}}(\sigma_{\text{harm}}^2(t)+\|p_{\text{harm}}(t)-p_{\text{mix}}(t)\|^2)\bigr]^{1/2}$는 IMM 혼합 위치 불확실성 표준편차다.

### E. 순수 관측 2분기 2D SVD ICP, 시맨틱 A* 및 보조 ArUco 모듈
시작 앵커에서 순수 관측 조건 $\mathcal{C}_{\text{corrupt}} \iff (r_{\text{spike}}\ge 0.03)\lor(r_{\text{inlier}}<0.65)\lor(\bar{e}_{\text{icp}}>0.08\,\text{m})$(식 13)으로 오염 스캔과 정상 고품질 스캔을 2분기한다. 단안-LiDAR 시맨틱 매핑은 표준 핀홀 카메라 투영식 $u=(X\cdot f_x)/Z+c_x$, $v=(Y\cdot f_y)/Z+c_y$로 위험 마커를 캐싱한다. 단일 $10.0\,\text{cm}$ ArUco 도킹 모듈은 실차 보조 모듈로 구현되었으나 제5장 정량 벤치마크에서는 비활성화(`use_aruco_docking=false`)하였다.

---

## V. 실험 설계 및 평가 결과 (Experiments & Results)

### A. 15대 시나리오 × 10회(150-Trial) 4자 비교

**Table II. Gazebo 11 15대 시나리오 × 10회(150-Trial) 4자 종합 비교**

| 전략 | Strict Pass | Arrival ($\le 25\,\text{cm}$) | 전체 충돌 (`debris`/`lidar`) | Pass 평균시간 (전체) | Pass 종말오차 (전체) | Pass 경로길이 |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Baseline** | $3/150$ ($2.0\%$) | $89/150$ ($59.3\%$) | $136$건 ($69/136$) | $104.30\,\text{s}$ ($180.28\,\text{s}$) | $4.73\,\text{cm}$ ($241.77\,\text{cm}$) | $15.13\,\text{m}$ |
| **1-Ch Context-RL** | $96/150$ ($64.0\%$) | $140/150$ ($93.3\%$) | $54$건 ($10/53$) | **79.72 s** ($109.00\,\text{s}$) | $9.05\,\text{cm}$ ($38.85\,\text{cm}$) | **12.18 m** |
| **3-Ch Semantic-RL** | $96/150$ ($64.0\%$) | **141/150 (94.0%)** | $54$건 ($8/53$) | $81.57\,\text{s}$ ($106.97\,\text{s}$) | $9.08\,\text{cm}$ ($43.02\,\text{cm}$) | $12.48\,\text{m}$ |
| **Proposed (Sim)** | **126/150 (84.0%)** | $133/150$ ($88.7\%$) | **12건 (1 / 11)** | $92.16\,\text{s}$ (**103.86 s**) | $6.92\,\text{cm}$ (**37.72 cm**) | $12.95\,\text{m}$ |

**Proposed (Sim)**은 3-Ch Semantic-RL 대비 Strict Pass $+20.0\%\text{p}$(양측 Fisher exact $p=1.18\times 10^{-4}$, 시나리오 15층 CMH $p=4.11\times 10^{-5}$), 충돌 $54\to 12$건 $-77.8\%$(Fisher exact $p=4.07\times 10^{-9}$)를 달성하였다. Proposed 클린 배치(결과 커밋 `2e9edca`)와 비교군 클린 배치(`8ff38cd`)는 잔해가 외향 실제 경로를 따라 매 실행 재표집되어(`ab_disaster_benchmark.py`) 동일 시드에서도 잔해 배치가 $0/150$ 일치하는 비대응 표본이므로 비대응 검정을 적용하였다. (잔해가 동일한 대응 통합 배치(`7faccff`, 초기 통합 제어기)에서는 3-Ch 대비 $102/150\to 117/150$, 대응 exact McNemar $n_{01}=25, n_{10}=10, p=1.67\times 10^{-2}$; 충돌 $48\to 31$건, $p=7.63\times 10^{-3}$. 충돌 $31$건 대 $12$건 차이는 비교군 성적이 유사하므로(3-Ch 충돌 $48$ 대 $54$) 잔해 난이도가 아니라 제어기 버전 차이이며 `crossfire`에 $+9$건(속도 부호 반전 $1361$회 대 $129$회)이 집중되었다.) Table II의 Pass 종말오차 수치상 최소는 Baseline $4.73\,\text{cm}$($n=3$)이다. 시스템 수준 도착률은 $94.0\%\to 88.7\%$($-5.3\%\text{p}$, 비대응 Fisher exact $p=0.150$, 유의하지 않음)로 하락하였으며, 미도착 17건은 도킹 비활성 조건에서 종말 허용 오차($25.0\,\text{cm}$)를 초과한 경계 사례 9건($25.3$--$40.6\,\text{cm}$)과 중도 타임아웃 8건(정적 맵 동적 오탐 `Ch3` 활성화 4건, 협로 CBF 교착 3건, 초기 고착 1건)으로 분해된다.

### B. 전용 동적(40회)·강건성(60회) 배치 및 Ablation 검증 (Table III와 별도 배치, 결과 커밋 `7faccff`)

`Real-ONNX (Sim 속도 프로파일)`: Sim 속도 프로파일에 $v_{\min}=-0.08\,\text{m/s}$와 Real 트랙 ONNX를 적용한 시뮬레이션 조건이다.

**Table IV. 전용 동적(40회)·강건성(60회) 배치 성적 및 동적 Ablation 비교**

| 구분 | 평가 구성 (시뮬레이션) | N | Strict Pass | Arr | 충돌 |
| :--- | :--- | :---: | :---: | :---: | :---: |
| 동적 (최종 안정화) | `crossfire + Sim` | 10 | $8/10$ ($80\%$) | $9/10$ | $1$ |
| 동적 (최종 안정화) | `gauntlet + Sim` | 10 | $7/10$ ($70\%$) | $8/10$ | $2$ |
| 동적 (최종 안정화) | `crossfire + Real-ONNX (Sim 속도 프로파일)` | 10 | $7/10$ ($70\%$) | $8/10$ | $2$ |
| 동적 (최종 안정화) | `gauntlet + Real-ONNX (Sim 속도 프로파일)` | 10 | **9/10 (90%)** | $9/10$ | $1$ |
| **동적 소계 (최종 안정화)** | **Sim + Real-ONNX** | **40** | **31/40 (77.5%)** | **34/40** | **6** |
| 강건성 | `collapsed` (Sim+Real) | 20 | $19/20$ ($95\%$) | $19/20$ | **0** |
| 강건성 | `smoke_lidar` (Sim+Real) | 20 | **20/20 (100%)** | $20/20$ | **0** |
| 강건성 | `u_pocket_trap` (Sim+Real) | 20 | **20/20 (100%)** | $20/20$ | **0** |
| **강건성 소계** | **Sim + Real-ONNX** | **60** | **59/60 (98.3%)** | **59/60** | **0** |
| 동적 대조군 | 3-Ch Semantic-RL (Sim) | 20 | $4/20$ ($20.0\%$) | $15/20$ | $16/20$ |
| 동적 대조군 | Proposed Ablation (시공간 OFF, CBF 활성) | 40 | $7/40$ ($17.5\%$) | $31/40$ | $30/40$ |
| 동적 대조군 | Proposed (초기 통합, Sim+Real) | 40 | $30/40$ ($75.0\%$) | $35/40$ | $8/40$ |

동일 트랙(`Sim`, $N=20$) 비교에서 3-Ch Semantic-RL($4/20$) 대비 Proposed 최종 안정화(`Sim`, $15/20$)는 양측 Fisher $p=1.23\times 10^{-3}$(초기 통합 `Sim` $14/20$: $p=3.64\times 10^{-3}$)으로 유의하게 개선되었으며, 시공간 스케줄러만 끈 Ablation(CBF 활성, `--disable-spatiotemporal-control`) 대비 시드·잔해 동일 대응 exact McNemar은 40회 $p=1.19\times 10^{-7}$($n_{01}=24, n_{10}=0$), Sim 20회 $p=2.44\times 10^{-4}$($n_{01}=13, n_{10}=0$)이다. 단, 본 Ablation은 시공간 스케줄러 단일 스위치 비교(CBF 활성은 로그로 확인되었으며, IMM 등 잔여 실행 파라미터는 로그 미기록)이며 CBF·4-Ch RL 단독 및 모듈별 개별 분해는 향후 과제다. 온보드 제어 타이머는 $10\,\text{Hz}$로 고정이며, 로거의 `ctrl_hz`는 4배 가속 시뮬레이션의 `/status` 수신 간격 wall-clock 측정치로 실제 제어 주기가 아니다. 최종 안정화 100회 배치에서 CBF-QP 평균 $0.424\,\text{ms}$(최대 $17.8\,\text{ms}$), 최소 `ctrl_hz` $11.419\,\text{Hz}$였고, 클린 150회 배치에서는 최소 $3.233\,\text{Hz}$, $27/150$회가 $10\,\text{Hz}$ 미만이었다.

### C. 시맨틱 10-Trial 및 정책 비퇴행 검증

**Table V. 시맨틱 재난 월드 10-Trial 4-모드 비교 (시맨틱 A* 비용은 Proposed 두 모드에서만 활성, 1-Ch·3-Ch는 기본값 비활성; Proposed (Real)은 Real-ONNX (Sim 속도 프로파일))**

| 모드 | Hazard-Free (Strict) | 위반 (`l/w/g`) | `mq2`/`dyn` | 최소 이격 (m) (저상/가스) | 시간 / 오차 (s / cm) |
| :--- | :---: | :---: | :---: | :---: | :---: |
| **1-Ch Context-RL** | $2/10$ ($20\%$) | $4/2/5$ | $0/0$ | $0.293 / 0.464$ | $56.91 / 28.40$ |
| **3-Ch Semantic-RL** | **10/10 (100%)** | **0/0/0** | $0/0$ | $0.584 / 0.820$ | $38.26 / 3.51$ |
| **Proposed (Sim)** | **10/10 (100%)** | **0/0/0** | **0/0** | $0.588 / \mathbf{0.855}$ | $38.92 / \mathbf{3.50}$ |
| **Proposed (Real)** | **10/10 (100%)** | **0/0/0** | **0/0** | $\mathbf{0.604} / 0.832$ | $38.35 / 3.54$ |

트랙별 독립 10-Trial 동일 시드 대응 exact McNemar $p=7.81\times 10^{-3}$($n_{01}=8, n_{10}=0$; Fisher $p=7.14\times 10^{-4}$). 3-Ch Semantic-RL은 시맨틱 A* 비용 없이도 $10/10$이므로 본 결과는 시맨틱 채널(`Ch2`) 유무에 따른 차이만 보여 주며 4채널 RL 또는 시맨틱 A* 비용의 추가 기여는 분리되지 않고, 전 모드 `mq2=0`으로 가상 가스 구역 외곽 우회만 검증되었다.

[../images/evidence_v4/phase4_real_trial10_trajectory_overlay.png] (Fig. 6: Proposed (Real-ONNX, Sim 속도 프로파일) Trial #10, Seed 3336, 복귀 $38.0\,\text{s}$, 종말 오차 $3.42\,\text{cm}$, 위반 $0$; `scripts/host/plot_semantic_trial_overlay.py`로 로그에서 재생성)

### D. RPi 4 실기 온보드 지연 실측 및 1차 실주행 점검
실물 Raspberry Pi 4(`aarch64`, `onnxruntime 1.19.2`, $N=1,000$)에서 배포 Real 트랙 ONNX($403.8\,\text{KB}$)는 `threads=1` 평균 **$2.405\,\text{ms}$**($\text{p50}=1.794\,\text{ms}$, $\text{p95}=5.258\,\text{ms}$, $10\,\text{Hz}$ 점유 $2.405\%$)를 기록하였다. 1차 실내 점검에서 IMX219 Full-FOV $2\times 2$ 비닝($f_x=530.0\,\text{px}$) 보정과 로컬 Wi-Fi 직결($1$--$5\,\text{ms}$)을 통한 지터 오탐 해소를 확인하였다.

---

## VI. 논의 및 한계점 (Discussion & Limitations)

1. **실차 정량 다회 벤치마크 및 모듈별 절제 미수행:** 다회 성공률은 Gazebo 11 실측치이며, 실차 다회 필드 벤치마크·RPi 4 장시간 CBF-QP/Rolling A* 지연 로깅·leave-one-out 절제는 향후 과제다. 특히 시맨틱 A* 비용은 3-Ch Semantic-RL이 이를 사용하지 않고도 시맨틱 10-Trial $10/10$을 달성하였으므로 단독 기여가 검증되지 않았다.
2. **ArUco 도킹 정량 검증 미수행:** 전 정량 벤치마크가 `use_aruco_docking=false` 조건에서 수행되어 도킹 성공률·종말 오차 정량 평가는 향후 과제다. 도킹 모듈은 `/cmd_vel`에 직접 발행하므로 도킹 구간에서는 CBF-QP와 LiDAR 가드를 거치지 않는다.
3. **비주기 보행자 예측 및 위상 분산:** 2-모델 IMM은 비주기 보행자 예측에 한계가 있으며, 조화 예측 오차 검증 역시 이상적 정현파 합성 조건에 국한된다.
4. **초고속 장애물 물리 한계:** 로봇 최대 속도 대비 $2.8$--$3.0$배 이상 고속 장애물은 제동 한계로 회피가 제한된다.
5. **단절 후 신규 비전 탐지 불가:** 단절 이후 신규 등장 조난자·저상 물체는 Host `YOLO26n` 중단으로 탐지할 수 없다.
6. **등방성 원형 가스 모델 및 실물 가스·`mq2_escape` 검증 제약:** 실물 MQ-2·ADS1115 결선은 완료되었으나 실물 가스 살포 및 `mq2_escape` 다회 발동은 향후 과제다.
7. **비대응 배치·버전 혼재 및 실시간성:** Table II/III의 Proposed와 비교군은 잔해 배치가 다른 비대응 배치이며, Table IV와 통합 배치는 클린 배치와 다른 제어기 버전으로 수행되었다. 가속 시뮬레이션 `ctrl_hz`는 클린 150회 중 $27$회에서 $10\,\text{Hz}$ 미만이었다.

---

## VII. 결론 및 향후 연구 (Conclusion)

본 논문은 통신 단절·가스 경보 조건에서 RPi 4 온보드 연산만으로 귀환하는 TurtleBot3 Burger 자율 복귀 시스템(**Proposed**)을 제안하여 Gazebo 11 150-Trial $84.0\%$($+20.0\%\text{p}$, 비대응 Fisher exact $p=1.18\times 10^{-4}$), 전용 동적 40회 $77.5\%$·강건성 60회 $98.3\%$, 시맨틱 10-Trial 트랙별 $10/10$과 RPi 4 ONNX 평균 $2.405\,\text{ms}$를 달성하였다. 향후 다회 실차 필드 벤치마크, ArUco 도킹 정량 평가, 안전 대체 기체 기반 가스·`mq2_escape` 실증 및 leave-one-out 절제 연구를 수행할 예정이다.

---

## 참고 문헌 (References)

1. R. A. Brooks, "A robust layered control system for a mobile robot," *IEEE J. Robot. Autom.*, vol. 2, no. 1, pp. 14–23, 1986.
2. M. Tranzatto *et al.*, "CERBERUS in the DARPA Subterranean Challenge," *Sci. Robot.*, vol. 7, no. 66, p. eabp9742, 2022.
3. J. Borenstein and L. Feng, "Measurement and correction of systematic odometry errors in mobile robots," *IEEE Trans. Robot. Autom.*, vol. 12, no. 6, pp. 869–881, 1996.
4. R. Siegwart, I. R. Nourbakhsh, and D. Scaramuzza, *Introduction to Autonomous Mobile Robots*, 2nd ed. MIT Press, 2011.
5. K. S. Arun, T. S. Huang, and S. D. Blostein, "Least-squares fitting of two 3-D point sets," *IEEE Trans. Pattern Anal. Mach. Intell.*, vol. 9, no. 5, pp. 698–700, 1987.
6. P. J. Besl and N. D. McKay, "A method for registration of 3-D shapes," *IEEE Trans. Pattern Anal. Mach. Intell.*, vol. 14, no. 2, pp. 239–256, 1992.
7. F. Lu and E. Milios, "Robot pose estimation in unknown environments by matching 2D range scans," *J. Intell. Robot. Syst.*, vol. 18, no. 3, pp. 249–275, 1997.
8. A. Elfes, "Using occupancy grids for mobile robot perception and navigation," *Computer*, vol. 22, no. 6, pp. 46–57, 1989.
9. P. E. Hart, N. J. Nilsson, and B. Raphael, "A formal basis for the heuristic determination of minimum cost paths," *IEEE Trans. Syst. Sci. Cybern.*, vol. 4, no. 2, pp. 100–107, 1968.
10. R. C. Coulter, *Implementation of the Pure Pursuit path tracking algorithm*, Tech. Rep. CMU-RI-TR-92-01, Carnegie Mellon Univ., 1992.
11. S. Macenski, S. Singh, F. Martín, and J. Ginés, "Regulated pure pursuit for robot path tracking," *Auton. Robots*, vol. 47, pp. 685–694, 2023.
12. S. Thrun *et al.*, "Stanley: The robot that won the DARPA Grand Challenge," *J. Field Robot.*, vol. 23, no. 9, pp. 661–692, 2006.
13. A. D. Ames, X. Xu, J. W. Grizzle, and P. Tabuada, "Control Barrier Function Based Quadratic Programs for Safety Critical Systems," *IEEE Trans. Autom. Control*, 2017.
14. R. Cheng, G. Orosz, R. M. Murray, and J. W. Burdick, "End-to-End Safe Reinforcement Learning through Barrier Functions for Safety-Critical Continuous Control Tasks," in *Proc. AAAI Conf. Artif. Intell.*, vol. 33, no. 01, 2019, pp. 3387–3395.
15. H. A. P. Blom and Y. Bar-Shalom, "The Interacting Multiple Model Algorithm for Systems with Markovian Switching Coefficients," *IEEE Trans. Autom. Control*, 1988.
16. P. Fiorini and Z. Shiller, "Motion Planning in Dynamic Environments Using Velocity Obstacles," *Int. J. Robot. Res.*, 1998.
17. J. van den Berg, S. J. Guy, M. Lin, and D. Manocha, "Reciprocal *n*-Body Collision Avoidance," in *Robotics Research (ISRR)*, Springer Tracts in Advanced Robotics, 2011.
18. Y. F. Chen, M. Everett, M. Liu, and J. P. How, "Socially Aware Motion Planning with Deep Reinforcement Learning," in *Proc. IEEE/RSJ IROS*, 2017.
19. S. Fujimoto, H. van Hoof, and D. Meger, "Addressing function approximation error in actor-critic methods," in *Proc. ICML*, PMLR, vol. 80, 2018, pp. 1587–1596.
20. J. Schulman, F. Wolski, P. Dhariwal, A. Radford, and O. Klimov, "Proximal policy optimization algorithms," *arXiv:1707.06347*, 2017.
21. M. Jiang, E. Grefenstette, and T. Rocktäschel, "Prioritized level replay," in *Proc. ICML*, PMLR, vol. 139, 2021, pp. 4940–4950.
22. A. Kumar, Z. Fu, D. Pathak, and J. Malik, "RMA: Rapid motor adaptation for legged robots," in *Robotics: Science and Systems (RSS)*, 2021.
23. J. Tobin, R. Fong, A. Ray, J. Schneider, W. Zaremba, and P. Abbeel, "Domain randomization for transferring deep neural networks from simulation to the real world," in *IEEE/RSJ IROS*, 2017, pp. 23–30.
24. S. Ross, G. Gordon, and D. Bagnell, "A reduction of imitation learning and structured prediction to no-regret online learning," in *Proc. AISTATS*, PMLR, vol. 15, 2011, pp. 627–635.
25. A. A. Rusu *et al.*, "Policy distillation," in *Int. Conf. Learn. Represent. (ICLR)*, 2016.
26. W. Hess, D. Kohler, H. Rapp, and D. Andor, "Real-time loop closure in 2D LIDAR SLAM," in *IEEE ICRA*, 2016, pp. 1271–1278.
27. S. Macenski and I. Jambrecic, "SLAM Toolbox: SLAM for the dynamic world," *J. Open Source Softw.*, vol. 6, no. 61, p. 2783, 2021.
28. S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, "Robot Operating System 2: Design, architecture, and uses in the wild," *Sci. Robot.*, vol. 7, no. 66, p. eabm6074, 2022.
29. N. Koenig and A. Howard, "Design and use paradigms for Gazebo, an open-source multi-robot simulator," in *IEEE/RSJ IROS*, 2004, pp. 2149–2154.
30. G. Jocher, J. Qiu, M. Liu, S. Lyu, F. C. Akyon, and M. E. Kalfaoglu, "Ultralytics YOLO26: Unified Real-Time End-to-End Vision Models," *arXiv:2606.03748*, 2026.
31. A. Radford, J. W. Kim, T. Xu, G. Brockman, C. McLeavey, and I. Sutskever, "Robust speech recognition via large-scale weak supervision," in *Proc. ICML*, PMLR, vol. 202, 2023, pp. 28492–28518.
32. S. Garrido-Jurado, R. Muñoz-Salinas, F. J. Madrid-Cuevas, and M. J. Marín-Jiménez, "Automatic generation and detection of highly reliable fiducial markers under occlusion," *Pattern Recognit.*, vol. 47, no. 6, pp. 2280–2292, 2014.
33. T. Collins and A. Bartoli, "Infinitesimal plane-based pose estimation," *Int. J. Comput. Vis.*, vol. 109, no. 3, pp. 252–286, 2014.
34. Z. Zhang, "A flexible new technique for camera calibration," *IEEE Trans. Pattern Anal. Mach. Intell.*, vol. 22, no. 11, pp. 1330–1334, 2000.
