<h1 align="center">통신 단절 환경에서 재난 탐사 로봇의<br/>온보드 자율 복귀 시스템</h1>

> **2027-01-01 통합 브랜치**  [Pi 저상 상자 검출과 복귀 시험](docs/LOW_BOX.md) · [전륜 기준 설정](docs/FRONT_DRIVE.md) · [시험 결과와 알려진 제한](docs/INTEGRATION.md) · [운용 지침](docs/OPERATION_GUIDE.md)
>
> 기본 설정은 이전 장착 방향의 실험을 재현한다. 카메라가 구동 바퀴를 향하는 기체는 구동부와 두 좌표 파일을 함께 확인해야 한다. 보드 교체 후에도 라이다 수신에 최대 3.61초의 공백이 남았다.

<h3 align="center">An Onboard Autonomous Return System for a Disaster-Exploration Robot<br/>under Communication Loss</h3>

<p align="center">Jongwoo Ro<br/>Kyungpook National University</p>

> 이 문서는 저장소의 연구 내용을 학술대회 논문 형식으로 정리한 것으로, 심사를 거쳐 게재된 논문이 아니다. 로봇을 실행하기 전에 [부록 A](#appendix-a)의 안전 주의 사항과 [운용 지침서](docs/OPERATION_GUIDE.md)를 확인해야 한다. 전체 실험 기록은 [README_DETAILED.md](README_DETAILED.md)에 있다.

<a id="abstract"></a>

## 요약

원격 조종으로 재난 현장을 탐사하는 로봇은 통신이 단절되면 제어할 수 없으므로 회수하기 어렵다. 본 논문에서는 통신 단절을 감지한 이동로봇이 외부 컴퓨터의 도움 없이 출발점까지 복귀하는 온보드 자율 복귀 시스템을 제안한다. 제안 시스템은 탐사 중에 저장한 LiDAR 스캔에 복귀 중의 스캔을 정합하여 지나온 경로를 기준으로 위치를 추정하고, 위치를 잃으면 다시 찾으며 경로를 벗어난 징후가 이어지면 정지한다. 이 위치 추정을 가중 A\* 경로 계획, 문맥 기반 강화학습 정책, 안전 구간 경로 계획(Safe Interval Path Planning, SIPP), 제어 장벽 함수(Control Barrier Function, CBF) 기반 이차계획법과 100 ms 제어 주기에서 결합한다. 15개 환경의 같은 배치 180개를 사용한 모의실험에서 접촉 없이 도착한 횟수는 기준 방식 44회, 기존 위치 보정을 사용한 구성 146회, 제안 기법 169회였다. 편도 113–158 m의 새로운 배치 32개에서는 기존 위치 보정이 21회, 제안 기법이 32회 도착하였고, 도착을 선언한 위치의 오차 중앙값은 15.8 cm에서 2.0 cm로 감소하였다. LiDAR에 관측되지 않는 장애물과 가스 구역이 있는 배치 40개에서는 의미 지도를 사용하였을 때 안전한 도착이 11회에서 31회로 증가하였다. 강화학습 정책을 추가한 효과는 확인되지 않았다. Raspberry Pi 4에서 카메라와 의미 인식(CPU 2스레드)을 함께 실행하면서 로봇이 위치를 자주 잃은 주행 기록의 첫 400주기를 12회 재생하였다. 제어 연산 시간은 4,800주기 중 2주기에서 100 ms를 초과하였으며, 최대값은 108.3 ms였다. 구동부와 LiDAR까지 실행한 실제 주행에서는 연산 시간을 측정하지 않았다. 실제 로봇의 형상과 센서 특성을 반영한 이전 버전의 모의실험에서는 이동 장애물이 가로지르는 좁은 문이 있는 환경에서 39회 중 많아야 1회 도착하였으며, 실제 바닥에서의 복귀 성공률은 측정하지 않았다.

<a id="introduction"></a>

## Ⅰ. 서론

재난 현장의 탐사에는 원격 조종 로봇이 사용되어 왔다 [1]. 그러나 무선 조종 신호가 닿지 않으면 임무를 계속할 수 없고, 스스로 이동하지 못하는 로봇은 회수하기도 어렵다. 이에 대응하는 연구로 Hsieh 등 [2]은 전파 세기 지도와 반응형 제어기를 이용하여 로봇 팀의 통신 링크를 유지하는 방법을 제시하였고, Caccamo 등 [3]은 전파 지도를 추정하여 통신이 가능한 위치로 이동하는 경로 계획기를 제안하였다. Hada 등 [4]은 수신 신호 세기를 감시하면서 주행 경로를 기록하고, 통신 범위를 벗어나면 그 경로를 자율적으로 되짚어 통신을 복구하는 기능을 제안하였다.

기록한 경로를 되짚는 방법은 그 경로가 여전히 통행 가능하고 로봇이 자신의 위치를 안다고 전제한다. 그러나 재난 현장에서는 새로 떨어진 잔해나 이동하는 장애물이 경로를 막을 수 있고, 주행계(odometry)의 오차는 이동한 거리에 따라 누적되어 기록한 경로와 실제 위치가 어긋난다. 이 오차를 줄이기 위해 Sprunk 등 [5]은 사람이 시연한 경로의 LiDAR 스캔에 현재 스캔을 정합하여 경로를 재현하는 방법을, Bogoslavskyi 등 [6]은 지도가 일관성을 잃으면 탐사 중에 저장한 RGB-D 카메라의 점군에 현재 점군을 정합하면서 주로 후진하여 출발점으로 돌아오는 방법을 제시하였다. Kuchkin 등 [7]은 단안 영상에서 평면 운동과 장소 특징을 함께 추정하고, 지나온 장소를 다시 인식하면 누적된 위치 오차를 보정하는 방법을 제안하였다. 그러나 공개 주행 자료인 KITTI의 08번 경로에서는 이전 장소에 다시 접근한 영상의 대부분이 반대 방향을 향하였고, 전방 영상을 사용하는 이 방법은 재방문을 한 번도 인식하지 못하였다. 본 연구에서 사용하는 저가 LiDAR는 측정 거리가 3.5 m로 짧아 주변에서 정합할 대상을 찾지 못하는 구간이 생기므로, 위치를 잃었을 때의 동작까지 정해야 한다. 또한 외부 컴퓨터를 사용할 수 없으므로 위치 추정, 경로 재계획, 충돌 회피를 탑재 컴퓨터의 제한된 연산 자원으로 제어 주기 안에 수행해야 한다.

따라서 본 논문에서는 통신 단절 이후의 판단과 제어를 모두 탑재 컴퓨터에서 수행하는 자율 복귀 시스템을 제안한다. 주요 내용은 다음과 같다.

- 지나온 경로의 스캔을 기준으로 위치와 센서의 비율 오차를 함께 추정하고, 위치를 잃으면 경로에서 벗어난 거리에 따라 정지하는 위치 추정 방법을 설계한다.
- 위치 추정, 경로 재계획, 동적 장애물 예측과 회피 시점 계획, 강화학습 정책, CBF 기반 안전 필터를 100 ms 제어 주기에서 결합한 복귀 구조를 구성한다.
- 물리 엔진의 접촉 기록으로 판정하는 모의실험에서 구성 요소를 하나씩 추가하거나 제외하여 각 요소의 효과와 한계를 분석하고, 편도 100 m가 넘는 경로에서 위치 추정 방법을 비교한다.
- 탑재 컴퓨터의 연산 시간과 실제 로봇의 조건을 반영한 모의실험으로 실제 로봇에 적용할 때의 제약을 확인한다.

<a id="body"></a>

## Ⅱ. 본론

<a id="system-model"></a>

### 2.1 시스템 모델

#### 2.1.1 로봇 및 통신 모델

로봇은 차동 구동 방식의 TurtleBot3 Burger로 Raspberry Pi 4B를 탑재하며, 소프트웨어는 ROS 2 [8]의 Humble 배포판에서 동작한다. 2차원 LiDAR(LDS-01)는 바닥에서 약 0.18 m(모의실험 모델은 0.17 m) 높이의 평면을 5 Hz로 스캔한다. 바닥은 평탄하다고 가정하며, 로봇의 위치 $`(x, y)`$와 방향 $`\theta`$는 식 (1)의 운동 모델을 따른다.

```math
\dot{x}=v\cos\theta,\qquad \dot{y}=v\sin\theta,\qquad \dot{\theta}=\omega \qquad\qquad (1)
```

여기서 $`v`$와 $`\omega`$는 각각 선속도와 각속도이며, 제어 입력은 $`u=[v,\ \omega]^{\top}`$, 제어 주기는 $`\Delta t=100`$ ms이다. 관제 PC는 연결 신호(heartbeat)를 주기적으로 발행한다. 로봇은 마지막 연결 신호를 수신한 뒤 3 s가 지나면 통신이 단절된 것으로 판정하고, 정지한 다음 자율 복귀를 시작한다. 복귀 중 연결 신호가 1.2 s 넘게 다시 이어지면 조종권을 반환한다. 가스를 감지하여 시작한 복귀는 통신이 회복되어도 계속한다.

#### 2.1.2 복귀 문제와 성공 판정

로봇이 기록한 경유점의 열을 $`W=(w_0, \ldots, w_K)`$라 하고, $`w_0`$를 출발점이라 한다. 복귀 문제는 통신 단절 시점부터 제한 시간 $`T_{\max}`$ 이내에 장애물과 충돌하지 않고 $`w_0`$에 도달하도록 매 제어 주기의 입력 $`u`$를 결정하는 것이다. 성공 여부 $`S`$는 식 (2)로 정의한다.

```math
S=\mathbf{1}\{\lVert p_f-w_0\rVert\le 0.25\ \mathrm{m}\}\cdot\mathbf{1}\{t_f\le T_{\max}\}\cdot(1-C) \qquad (2)
```

여기서 $`\mathbf{1}\{\cdot\}`$은 지시 함수, $`p_f`$는 제어기가 도착을 선언할 때 시뮬레이터에서 얻은 위치의 참값, $`t_f`$는 통신이 단절된 뒤 도착을 선언할 때까지의 시간이며, $`C`$는 복귀 중 로봇이 장애물이나 벽과 접촉하면 1, 그렇지 않으면 0이다. 도착을 선언하지 않은 주행은 $`S=0`$으로 한다. 이하에서 $`S=1`$인 주행을 접촉 없는 도착이라 한다. 제안 시스템은 출발점에서의 방향을 복원하지 않으므로 방향은 판정에 포함하지 않는다.

<a id="proposed-method"></a>

### 2.2 제안 기법

#### 2.2.1 경유점 기록과 경로 기준 위치 추정

로봇은 마지막으로 저장한 위치에서 0.30 m 이상 이동하거나, 방향이 25° 이상 변하고 0.12 m 이상 이동하였을 때 자세를 경유점으로 저장한다. 최근 3개를 제외한 경유점의 0.35 m 이내로 되돌아오고 그 사이에 장애물이 없으면, 해당 경유점 이후에 저장한 경유점을 삭제한다. 복귀할 때는 가장 최근의 경유점부터 역순으로 추종한다.

위치는 지나온 경로를 기준으로 추정한다. 통신이 유지되는 동안 표면이 충분히 관측된 LiDAR 스캔을 출발점을 제외하면 0.25 m 이상의 간격으로 저장하여 기준점으로 삼고, 새로운 스캔을 받을 때마다 주변의 기준점에 정합한다. 추정 상태는 자세 $`(x, y, \theta)`$와 자이로 및 바퀴의 비율 오차로 구성되는 5차원 벡터이며, 확장 칼만 필터로 갱신한다. 예측에는 바퀴로 측정한 이동 거리와 자이로로 측정한 방향 변화를 사용한다. LiDAR는 한 바퀴를 0.2 s에 걸쳐 측정하므로 각 점을 측정한 순간의 자세로 옮긴 뒤 정합한다. 정합은 점-직선 거리의 ICP(Iterative Closest Point) [9], [10]에 필터의 예측을 더한 것으로, 가중치와 대응점을 갱신하면서 식 (3)을 최소화하는 이동과 회전 $`\xi=(\mathbf{t},\psi)`$를 구한다.

```math
\xi^{\ast}=\arg\min_{\xi}\ \sum_{i}w_i\left[n_i^{\top}\left(R(\psi)\,a_i+\mathbf{t}-b_i\right)\right]^2+(\xi-\xi_0)^{\top}\Lambda\,(\xi-\xi_0) \qquad (3)
```

여기서 $`a_i`$는 현재 스캔의 점, $`b_i`$와 $`n_i`$는 1.2 m 이내의 기준점 최대 8개에서 찾은 대응점과 그 점의 법선이다. $`w_i`$는 잔차가 큰 점과 한 기준점에서만 관측된 점을 낮추는 가중치, $`\xi_0`$와 $`\Lambda`$는 필터의 예측과 그 정보행렬로, 긴 벽처럼 정합이 위치를 정하지 못하는 방향에서는 예측을 따르게 한다. 정합 결과가 예측에서 통계적으로 벗어나거나, 그 위치에서 보여야 할 벽과 모서리가 스캔에 없으면 사용하지 않는다. 다만 스캔의 대부분이 일치하고 위치가 모든 방향으로 정해지면 바퀴의 미끄러짐으로 보고 예측과 어긋나도 채택하며, 이때 비율 오차는 갱신하지 않는다.

세 번 연속으로 정합하지 못하거나 주행계가 갑자기 크게 변하면 위치를 잃은 것으로 판정하고, 상관 정합 [11]과 같이 지나온 경로 주변의 여러 위치와 방향을 비교하여 다시 찾는다. 비슷한 후보가 둘 이상이면 채택하지 않는다. 통신이 단절된 시점에 위치를 잃은 상태이면 최대 10 s 동안 정지하여 찾는다. 이동 중에 위치를 잃으면 추정 위치가 경로에서 1.2 m 넘게 벗어났거나 보여야 할 표면의 30%도 일치하지 않는 동안의 이동 거리만 누적하고, 이 거리가 5 m에 이르면 정지한다. 탐사할 때에도 표면이 관측되지 않은 구간은 누적에서 제외한다. 영상 기반 경로 재현 시스템인 VT&R(Visual Teach and Repeat)은 위치를 확인하지 못한 채 이동한 거리 전체가 20 m를 넘으면 정지한다 [12]. 본 연구의 규칙은 경로를 벗어났다는 근거가 있는 거리만 누적하므로, 측정 거리 안에 아무것도 없는 넓은 구간을 지나면서도 경로에서 벗어난 로봇은 일찍 정지시킨다. 출발점 부근에서 위치가 확인되면 추정 거리가 2 cm 이내가 되거나 더 줄지 않을 때까지 접근한 뒤 도착을 선언하고, 확인되지 않으면 선언하지 않는다. 마지막 정합 이후의 이동이 1 m 이내이고 추정의 표준편차가 8 cm 이하인 경우도 확인된 것으로 본다.

비교 대상인 기존 위치 보정은 본 시스템의 이전 버전에서 사용한 방법이다. 경유점에 저장한 스캔과 이동 중 갱신하는 기준 스캔에 현재 스캔을 정합하고, 정합 결과의 일부를 추정 자세에 반영하며, 추정 거리가 10 cm 이내이면 도착을 선언한다. 제안하는 위치 추정은 실제 로봇에서 확인하기 전까지 로봇에서 비활성화하였다.

#### 2.2.2 롤링 격자 기반 경로 계획

로봇을 중심으로 하는 6 m × 6 m, 해상도 4 cm의 점유 격자 [13]를 최신 스캔으로 갱신하고, 다음 경유점까지의 경로를 가중 A\* [14], [15]로 탐색한다. 셀 $`n`$에서 이웃 셀 $`n'`$으로 이동하는 비용 $`c`$와 평가 함수 $`f`$는 식 (4)와 같다.

```math
c(n,n')=d(n,n')+\phi(n'),\qquad f(n)=g(n)+\varepsilon\,d_{\mathrm{oct}}(n) \qquad\qquad (4)
```

여기서 $`d`$는 셀 단위의 이동 거리, $`g`$는 누적 비용, $`d_{\mathrm{oct}}`$는 목표까지의 옥타일(octile) 거리이다. $`\phi`$는 장애물에 가까울수록 커지는 비용이다. 저상 장애물과 위험 구역에 대한 비용은 실험 4에서 추적을 포함한 구성에만 사용하였고 로봇에서는 비활성화하였다. 휴리스틱 가중치 $`\varepsilon`$(1.25 또는 1.75)은 탐색량을 줄이기 위한 것으로, 최소 비용 경로를 보장하지 않는다. 로봇에서는 제어 주기당 확장하는 셀을 2,000개로 제한한다. 출발점에 더 가까운 경유점까지 통행할 수 있으면 중간 경유점을 생략하고, 정체되면 후진하거나 회전한다.

#### 2.2.3 동적 장애물 예측과 안전 구간 경로 계획

스캔에서 정적 배경을 제외한 점을 군집화하고 원을 적합하여 이동 장애물의 중심과 반경을 구한다. 중심의 운동은 속도가 감쇠하는 등속 모델과 왕복 운동을 나타내는 조화 모델로 예측하고, $`\tau`$초 뒤의 위치 $`\hat{o}(\tau)`$를 식 (5)와 같이 결합한다.

```math
\begin{aligned}
\hat{o}(\tau)&=(1-\mu)\,o_{\mathrm{cv}}(\tau)+\mu\,o_{\mathrm{h}}(\tau),\\
\mu&=\frac{1}{1+e^{-z}},\qquad z=\frac{\mathrm{SSE}_{\mathrm{cv}}-\mathrm{SSE}_{\mathrm{h}}}{2\sigma^2}-\ln N
\end{aligned}\qquad\qquad (5)
```

여기서 $`\mu`$는 조화 모델의 혼합 비율이다. $`o_{\mathrm{cv}}`$는 칼만 필터로 추정한 속도를 지수적으로 감쇠시켜 구한 위치이고, $`o_{\mathrm{h}}`$는 이동 방향의 주축 좌표를 $`a_0+A\cos\omega_h t+B\sin\omega_h t`$로 적합하여 구한 위치이다. $`\mathrm{SSE}_{\mathrm{cv}}`$와 $`\mathrm{SSE}_{\mathrm{h}}`$는 최근 $`N`$개의 관측에 일차 함수(매개변수 2개)와 조화 함수(각주파수 $`\omega_h`$를 포함한 4개)를 각각 적합한 잔차 제곱합, $`\sigma`$는 하한을 0.032 m로 둔 관측 잡음의 표준편차이며, $`\ln N`$은 매개변수 수의 차이에 대한 BIC(Bayesian Information Criterion) [16] 벌점의 절반이다. 관측이 부족하거나 적합 오차가 크거나 운동이 직선을 벗어나면 $`\mu=0`$으로 둔다. 모델 간 전이 확률을 사용하지 않는 점에서 상호작용 다중 모델(IMM) 필터 [17]와 다르다.

이동 장애물이 앞으로 지날 경로나 로봇에 접근하면 SIPP [18]로 경로와 시점을 함께 정한다. 탐색 상태는 간격 8 cm의 격자점, 8개의 방향, 안전 구간으로 구성되며, 동작은 전진, 후진, 45° 선회, 제자리 회전이다. 안전 구간은 격자점 $`p`$가 모든 이동 장애물 $`j`$에 대하여 $`\lVert p-\hat{o}_j(t)\rVert>r_j+r_b+\epsilon`$를 만족하는 연속된 시간이다. 왕복 운동이 확실하지 않으면 장애물이 있을 수 있는 선분까지의 거리를 사용한다. $`r_j`$는 장애물의 반경, $`r_b=0.124`$ m는 바퀴 축에서 로봇의 가장 먼 모서리까지의 거리이고, $`\epsilon`$은 격자 간격과 예측의 불확실성에 따른 여유이다. 안전 구간의 앞뒤에는 0.25 s의 시간 여유를 두며, 경로가 없으면 두 여유를 단계적으로 줄인다. 예측은 30 s까지 사용하고, 목표에 도달하는 계획이 없으면 장애물이 지나지 않는 위치에서 기다린다. 계획은 0.4 s 뒤의 위치에서 출발하는 것으로 계산하며, 로봇에서는 별도의 스레드를 사용한다. 주행 중에는 매 제어 주기에 장애물과의 거리를, 0.4 s마다 벽과의 거리를 다시 검사하여 조건을 어기면 다시 계획한다.

#### 2.2.4 문맥 기반 강화학습 정책

강화학습 정책은 경로 계획기의 명령 $`u_{A^{\ast}}`$를 보완하는 속도 명령 $`u_{RL}`$을 출력한다. 입력은 최근 16주기(1.6 s)의 주기별 특징 34개와 로봇 중심 1.8 m × 1.8 m 영역의 12 × 12 격자 4채널로 구성되는 1,120차원 벡터이다. 네 채널은 각각 LiDAR 점유, 저상 장애물, 위험 구역(사람과 가스), 동적 장애물의 예측 점유를 나타낸다. 정책은 누적 보상 $`G_R`$을 최대화하면서 누적 비용 $`G_C`$의 조건부 위험가치(Conditional Value-at-Risk, CVaR)를 제한하도록 학습한다.

```math
\max_{\pi}\ \mathbb{E}[G_R]\qquad \mathrm{s.t.}\qquad \min_{\nu}\left\{\nu+\frac{1}{\alpha}\,\mathbb{E}\left[(G_C-\nu)^{+}\right]\right\}\le C_{\max} \qquad\qquad (6)
```

여기서 $`\pi`$는 정책, $`\nu`$는 보조 변수, $`(\cdot)^{+}=\max(\cdot,0)`$이고, 제약의 좌변은 비용의 상위 $`\alpha`$ 꼬리에 대한 CVaR의 표현 [19]이다. $`\alpha=0.10`$이며 제한값의 목표는 $`C_{\max}=1.0`$이다. 비용은 충돌, 저상 장애물 접촉, 위험 구역 진입, 동적 장애물 근접으로 구성한다. 학습 알고리즘은 PPO [20] 기반의 CVaR 제약 학습 [21]과 PID 라그랑주 승수 [22]를 결합하여 변형한 것이다. 서로 다른 시드로 학습한 교사 정책 3개는 DAgger [23] 방식으로 하나의 학생 정책에 증류한다. 학생 정책은 LiDAR 점유 채널만 사용하는 기존 정책의 가중치를 고정하고, 나머지 세 채널에 따른 보정량을 더하는 잔차 구조이다. 모의실험용 $`\pi_{\mathrm{sim}}`$과 로봇 탑재용 $`\pi_{\mathrm{real}}`$은 센서 잡음, 결측, 미끄러짐, 지연의 무작위화 [24] 범위와 잔차 신경망의 구조가 다르다. 경로를 추종할 때의 명목 명령은 식 (7)과 같다.

```math
u_{\mathrm{nom}}=(1-\rho)\left[(1-\lambda)\,u_{A^{\ast}}+\lambda\,u_{RL}\right]+\rho\,u_{RL} \qquad\qquad (7)
```

여기서 $`\lambda\in[0,\ 0.82]`$는 전방과 측방의 여유 거리, 의미 인식으로 얻은 물체와의 거리로 정하는 혼합 비율로, 좁은 통로에서는 0으로 낮춘다. $`\rho\in[0,\ 1]`$은 저상 장애물, 위험 구역, 동적 장애물 채널의 최댓값으로 정하는 문맥 게이트로, 세 채널이 모두 비어 있으면 0이다. $`\rho`$는 CBF를 사용하는 구성에만 적용하며, 이 채널에 정보가 있으면 좁은 통로에서도 정책이 개입한다. 이후 상황에 따른 감속과 조향 보정을 추가하며, SIPP가 작동하면 그 계획을 추종하는 명령을 명목 명령으로 사용한다. 바깥쪽 바퀴가 구동 한계(0.21 m/s)를 넘는 명령은 회전을 유지하도록 선속도를 줄인다.

#### 2.2.5 2원 근사 연성 제약 CBF-QP

명목 명령은 CBF [25] 기반의 이차계획법(Quadratic Programming, QP)으로 수정한다. 로봇의 본체는 전후 방향 위치 $`s_1=0.020`$ m와 $`s_2=-0.060`$ m에 중심을 둔 반경 0.098 m의 원 두 개로 근사한다(실제 로봇의 설정은 0.060 m와 −0.020 m). 로봇 좌표축의 성분으로 나타낸 장애물 $`j`$의 위치를 $`(x_j, y_j)`$, 지면에 대한 속도를 $`(v_{x,j}, v_{y,j})`$, 필요한 중심 간 거리를 $`D_j`$라 하면 장벽 함수와 제약은 식 (8), (9)와 같다.

```math
h_{ij}=(x_j-s_i)^2+y_j^2-D_j^2 \qquad\qquad (8)
```

```math
\begin{aligned}
2(x_j-s_i)\,v+2s_i y_j\,\omega\ \le\ &\kappa_j h_{ij}-m_{ij}+\delta_{ij}\\
&+2\left[(x_j-s_i)v_{x,j}+y_j v_{y,j}\right]
\end{aligned}\qquad\qquad (9)
```

식 (9)는 $`\dot{h}_{ij}\ge-\kappa_j h_{ij}+m_{ij}`$를 입력에 대해 정리하고 우변에 완화 변수 $`\delta_{ij}\ge 0`$을 더한 것이다. $`\kappa_j=(1-e^{-\gamma_j\Delta t})/\Delta t`$는 장애물의 종류에 따른 계수 $`\gamma_j`$로 정하는 감쇠율이고, $`m_{ij}`$는 미끄러짐, 한 제어 주기 동안의 이동, 동적 장애물의 가속을 고려한 여유이다. 안전 필터는 식 (10)의 QP를 기본형으로 한다.

```math
\min_{u\in\mathcal{U},\ \delta\ge 0}\ \frac{1}{2}(u-u_{\mathrm{nom}})^{\top}Q\,(u-u_{\mathrm{nom}})+\frac{1}{2}\sum_{i,j}P_{ij}\,\delta_{ij}^2\quad \mathrm{s.t.}\ (9) \qquad (10)
```

여기서 $`Q`$는 입력의 양의 정부호 가중 행렬, $`P_{ij}>0`$는 장애물의 종류와 원의 위치에 따른 벌점, $`\mathcal{U}`$는 속도 한계이다. 완화 변수를 소거하면 변수가 $`v`$와 $`\omega`$뿐인 문제가 되므로 원-쌍대 활성집합법으로 매 제어 주기에 풀 수 있다. 식 (9)는 위반을 허용하는 연성 제약이므로 이 필터는 충돌 위험을 줄이기 위한 것이며 안전을 보장하지 않는다. 실제 구현은 식 (8)–(10)의 기본형에 정면 접근, 협로 탈출, 가스 구역 탈출에 대한 예외 규칙과 구동부 불감대 보상을 추가한 것이다.

#### 2.2.6 온보드 의미 인식과 정지 감시

LiDAR 평면보다 낮은 장애물과 사람은 카메라 영상에서 YOLO26n [26]으로 검출한다. 통신이 단절되면 ncnn [27]으로 변환한 모델을 로봇에서 최대 2.5 Hz로 실행하고, 검출 상자의 하단이 바닥에 닿는다고 가정하여 물체의 위치를 계산한다. 세 번 이상 관측된 물체만 정책과 CBF에 전달한다. 가스 센서의 측정값이 임계값을 넘으면 그 위치를 위험 구역으로 등록하고 복귀를 시작한다.

바퀴 구동부는 마지막으로 받은 속도 명령을 유지하므로 제어 노드가 비정상 종료하면 로봇이 계속 움직인다. 이를 방지하기 위해 독립 프로세스인 정지 감시 노드가 속도 명령을 0.1 s마다 검사하고, 이동 명령 이후 1.2 s 동안 새로운 명령이 없으면 정지 명령을 발행한다.

<a id="experiments"></a>

### 2.3 실험 결과

#### 2.3.1 실험 조건

<div align="center">

**표 1.** 실험 조건

|항목|실험 1|실험 2|실험 3|실험 4|실험 5|실험 6|
|:-|:-|:-|:-|:-|:-|:-|
|목적|구성 요소의 효과|위치 추정 방법|먼 거리 복귀|의미 지도|실시간성, 고장 정지|실제 로봇 조건|
|배치|180개|180개 (실험 1과 동일)|32개|40개|–|91개|
|비교|9개 구성|4개 방법|4개 방법|9개 구성|–|이전 버전, 환경별|
|로봇|모의실험 모델|모의실험 모델|모의실험 모델|모의실험 모델|실제 로봇 (기록 재생, 바퀴 부양)|실제 형상을 반영한 모델|
|최고 속도 (m/s)|0.20|0.20|0.20|0.20|0.15|0.18|
|접촉 판정|물리 엔진|물리 엔진|물리 엔진|물리 엔진|–|물리 엔진|

</div>

실험 1–4와 6은 Gazebo [28] 모의실험이다. 실험 1과 2의 환경은 월드 9종에 잔해 수와 탐사 거리를 달리한 15개이다. 탐사 구간에서는 기록해 둔 조종 명령을 재생하므로 비교하는 구성은 통신이 단절될 때까지 같은 센서 신호를 받는다. 통신이 단절되면 지나온 경로 부근에 반경 0.18 m의 원기둥 잔해를 놓으며, 다른 물체와 겹치는 위치는 다시 뽑는다. 실험 1–4의 주행계는 실제 로봇과 같이 이동 거리를 바퀴로, 방향을 자이로로 측정한다(표 3의 바퀴 방법은 제외). 자이로에는 실제 로봇의 기록에서 정한 범위에서 주행마다 비율 오차(±1% 이내)와 편향, 불규칙 잡음을 부여하였다. LiDAR에는 표준편차 1 cm의 잡음을 더하였고, 바퀴에는 실제 구동부의 속도 한계를 적용하였다. 컴퓨터의 부하가 영향을 주지 않도록 제어기의 연산이 끝날 때까지 시뮬레이션을 멈춘다. $`T_{\max}`$는 실험 1과 2에서 환경별 기준값과 탐사 거리 1 m당 16 s 중 큰 값, 실험 3에서 1 m당 16 s, 실험 4에서 130 s이다.

실험 1과 2의 배치 180개는 탐사 주행 45개(환경마다 3개)에 잔해를 네 번씩 새로 뽑은 것이다. 같은 탐사 주행에서 나온 배치는 서로 독립이 아니므로, 탐사 주행을 단위로 성공 횟수 차이의 부호를 뒤집는 양측 순열검정과 부트스트랩 신뢰구간(Confidence Interval, CI)을 사용하였다. 실험 3에는 환경 16개를, 실험 4에는 배치를 단위로 같은 검정을 적용하였다. p 값은 모든 부호 조합을 계산한 정확한 값이며, 실험 1과 4에서 계획한 무작위 부호 2만 회의 결과와 유의 여부가 같다. 실험 1과 4의 비교 8개는 지표마다 Holm 방법 [29]으로 보정하였으며, 신뢰구간은 보정하지 않은 값이다. 실험 6의 짝지은 비율에는 McNemar 정확 검정 [30], 단일 비율의 구간에는 Clopper–Pearson 방법 [31]을 사용하였다. 실험 1–4의 배치, 비교, 판정 기준은 결과를 보기 전에 정하였으며, 개발에 사용한 배치는 포함하지 않았다. 실험 1–4와 실험 5의 제안 기법 연산 시간에는 $`\pi_{\mathrm{sim}}`$을, 나머지에는 $`\pi_{\mathrm{real}}`$을 사용하였다.

<a id="exp-return"></a>

#### 2.3.2 구성 요소별 비교 실험

구성 요소를 차례로 추가한 7개 구성을 비교하였다. 기준 방식은 경유점 역추종에 TD3 [32] 기반 국소 회피를 결합한 방식이다. A\*는 롤링 격자 경로 계획과 정체 탈출을 적용한 구성이고, 여기에 LiDAR 점유만 입력하는 강화학습 정책, 저상 장애물과 위험 구역의 의미 지도, 이동 장애물의 추적과 횡단 시점 스케줄러 및 CBF를 차례로 추가하였다. 다음 구성은 횡단 시점 스케줄러를 SIPP로 교체한 것이며, 제안 기법은 마지막으로 기존 위치 보정을 경로 기준 위치 추정으로 교체한 것이다. 추가로 두 요소를 하나씩 제외하였다. 첫째는 강화학습 개입 제한으로, 정책이 가까운 벽이나 경로 계획과 반대 방향으로 조향하거나 정체에서 벗어난 직후일 때 정책 대신 경로 계획의 명령을 따르게 하는 규칙이며, CBF를 추가한 구성부터는 사용하지 않는다. 둘째는 명령의 안전성을 마지막에 검사하는 CBF이다.

<div align="center">

**표 2.** 구성 요소의 효과 (실험 1, 같은 배치 180개)

|비교|접촉 없는 도착|차이 (%p) [95% CI]|p|접촉|p|
|:-|-:|-:|-:|-:|-:|
|기준 방식 → A\*|44 → 128|+46.7 [+35.6, +57.8]|< 0.001|120 → 32|< 0.001|
|A\* → + 강화학습|128 → 127|−0.6 [−3.9, +2.8]|1|32 → 37|1|
|+ 의미 지도 → + 추적, CBF|127 → 134|+3.9 [−2.2, +10.6]|1|37 → 19|0.027|
|+ 추적, CBF → SIPP로 교체|134 → 146|+6.7 [+1.1, +13.3]|0.38|19 → 10|0.38|
|SIPP로 교체 → 제안 기법|146 → 169|+12.8 [+5.0, +21.7]|0.024|10 → 5|1|
|개입 제한 제외 → 포함|126 → 127|+0.6 [−3.3, +4.4]|1|36 → 37|1|
|CBF 제외 → 포함|135 → 134|−0.6 [−6.1, +5.0]|1|22 → 19|1|

</div>

표 2에서 가장 큰 향상은 A\* 경로 계획에서 나타났다. 접촉 없는 도착이 44회에서 128회로 증가하고 접촉이 120회에서 32회로 감소하였다. 추적과 CBF를 함께 추가하면 접촉이 37회에서 19회로 감소하였으나 도착의 증가는 유의하지 않았고, CBF만 제외한 비교에서는 차이가 확인되지 않아 이 감소가 CBF에서 나왔다는 근거는 없다. 강화학습 정책과 개입 제한의 효과는 확인되지 않았다. 이 실험의 의미 지도는 비어 있으므로 이를 추가한 구성은 추가하기 전과 모든 배치에서 같은 주행을 하였다(표 2에서 생략).

경로 기준 위치 추정으로 교체하면 도착이 146회에서 169회로 증가하였고, 출발점에서 0.25 m를 넘게 벗어난 위치에서 접촉 없이 도착을 선언한 주행이 15회에서 0회로 감소하였다. 결과를 확인한 뒤 환경을 나누어 보면, SIPP의 이득은 이동 장애물이 있는 두 환경의 배치 24개(11회에서 23회)에서만 나타났고 나머지 156개에서는 123회로 같았다. 제안 기법은 각각 24회와 145회 도착하였다. 제안 기법의 실패 11회는 접촉 5회와 시간 초과 6회이며, 접촉 가운데 4회는 터널의 어려운 환경에서 발생하였다.

<a id="exp-correction"></a>

#### 2.3.3 위치 추정 방법 비교 및 먼 거리 복귀 실험

실험 2에서는 SIPP를 포함한 같은 구성에서 위치 추정 방법과 그에 따른 정지 및 도착 판정을 달리하였다. 실험 3에서는 사무실, 넓은 홀, 터널, 벽만 있는 통로의 네 종류로 만든 새로운 환경 16개에서 편도 113–158 m를 이동한 뒤 복귀하게 하였다. 환경마다 배치는 두 개이며, 두 배치 모두 경로 위에 잔해 6–10개가 떨어지고 한 배치에는 이동 장애물 2개가 추가된다.

<div align="center">

**표 3.** 위치 추정 방법별 결과 (n은 도착 선언 횟수)

|방법|실험 2 도착 (180)|접촉|도착 선언 위치의 오차, 중앙값 (최대)|실험 3 도착 (32)|도착 선언 위치의 오차, 중앙값 (최대)|
|:-|-:|-:|-:|-:|-:|
|바퀴|67|17|126 cm (17.9 m), n = 163|0|90 cm (153 cm), n = 12|
|바퀴 + 자이로|102|9|19.9 cm (4.9 m), n = 169|4|54 cm (114 cm), n = 23|
|기존 위치 보정|146|10|10.4 cm (1.9 m), n = 163|21|15.8 cm (71 cm), n = 31|
|**제안하는 위치 추정**|**169**|**5**|**2.2 cm (3.8 cm)**, n = 174|**32**|**2.0 cm (2.4 cm)**, n = 32|

</div>

제안하는 위치 추정은 두 실험 모두 가장 많이 도착하였다(표 3). 실험 3에서 기존 위치 보정은 32회 중 21회, 제안 기법은 32회 모두 도착하였으며(p = 0.0039), 네 방법 모두 접촉은 없었다. 기존 위치 보정의 실패 11회는 10회가 0.25 m 밖에서 도착을 선언한 것이고 1회가 시간 초과이다. 도착을 선언한 위치의 오차는 편도 거리가 실험 2의 12–23 m에서 113–158 m로 길어져도 증가하지 않았다. 이는 이동량을 누적하지 않는 방법의 특성과 일치하나, 두 실험은 환경도 다르므로 거리만의 영향은 아니다. 이 오차는 접촉 여부와 관계없이 도착을 선언한 순간의 값이다.

위치를 잃었을 때의 정지 규칙은 개발 중인 버전으로 별도로 비교하였다. LiDAR에 아무것도 관측되지 않는 구간의 길이를 6–25 m로 만든 넓은 홀의 배치 16개에서 접촉 없이 도착한 횟수는 제안하는 규칙 16회, 확인하지 못한 채 이동한 거리가 20 m를 넘으면 정지하는 규칙 12회, 5 m를 넘으면 정지하는 규칙 0회였다. 로봇이 위치를 잃는 개발용 배치 2개에서 다시 찾는 기능을 끄고 LiDAR 잡음만 바꾸어 10회 주행하면 20 m 규칙은 9회 단에서 떨어졌고, 나머지 두 규칙은 떨어지기 전에 정지하였다. 도착의 차이는 5 m 규칙에 대해서는 유의하였으나(p = 0.016), 20 m 규칙에 대해서는 빈 구간을 20 m보다 길게 만든 건물 두 개에서만 나타나 유의하지 않았다(p = 0.5). 같은 제어기에서 정지 규칙만 바꾼 비교이므로 VT&R 시스템의 성능을 나타내지 않는다.

<a id="exp-dynamic"></a>

#### 2.3.4 의미 지도 실험

실험 4에서는 높이 9.5 cm로 LiDAR에 관측되지 않는 저상 장애물 2개와 반경 0.55 m의 가스 구역을 배치하고, 그 위치를 의미 지도로 모든 구성에 전송하였다. 의미 지도를 사용하지 않는 강화학습 구성은 40회 중 11회, 의미 지도를 사용하는 구성은 31회 안전하게 도착하였다(p < 0.001). 안전한 도착은 접촉과 가스 구역 진입이 모두 없는 도착이다. 추적과 CBF, 의미 지도를 반영한 경로 비용을 함께 추가하면 가스 구역 진입이 9회에서 0회로 감소하였다(p = 0.027). CBF만 제외하여도 0회였다. 기준 방식(13회)보다 A\*만 적용한 구성(7회)의 도착이 적었으나 유의한 차이는 아니다(p = 0.22). 제안 기법은 접촉과 가스 구역 진입 없이 36회 도착하였고, 나머지 4회는 시간을 초과하였다. 의미 지도에는 인식 결과가 아닌 참값을 입력하였으므로 이 결과는 인식 성능을 포함하지 않는다.

<a id="exp-onboard"></a>

#### 2.3.5 온보드 실시간성 및 고장 정지 실험

<div align="center">

**표 4.** 온보드 실시간성 및 고장 정지 실험의 결과

|항목|측정 조건|결과|
|:-|:-|:-|
|제어 주기 연산 시간, 제안 기법|위치를 자주 잃는 복귀의 기록 재생, 1,616주기, 카메라 미사용|중앙값 25.8 ms, 99% 값 67.1 ms, 최대 82.1 ms|
|제어 주기 연산 시간, 제안 기법|동일한 1,616주기, 카메라와 의미 인식 동시 실행, 실행 설정 수정 후|중앙값 25.6 ms, 99% 값 72.3 ms, 최대 96.4 ms|
|제어 주기 연산 시간, 제안 기법|동일한 기록의 첫 400주기를 12회 재생(총 4,800주기), 카메라와 의미 인식(CPU 2스레드) 동시 실행|중앙값 29.1 ms, 99% 값 83.9 ms, 최대 108.3 ms, 100 ms 초과 2/4,800|
|위치 추정 연산 시간, 제안 기법|동일한 기록, 카메라 미사용, 위치를 찾는 스캔 203회|중앙값 23.0 ms, 최대 58.6 ms|
|제어 주기 연산 시간, 이전 버전|2회 복귀, 의미 인식과 영상 기록 동시 실행|100 ms 초과 3/736, 중앙값 36.8 ms, 최대 117.0 ms|
|속도 명령 간격, 이전 버전|동일한 2회 복귀|평균 100.0 ms, 150 ms 초과 25/734, 최대 178.5 ms|
|정책 추론 시간|단독 실행 1,000회|평균 2.4 ms, 최대 29.5 ms|
|CBF-QP 연산 시간|단독 실행 1,000회, 고정된 복도 장면, 이전 버전|평균 1.1 ms, 최대 1.4 ms|
|고장 후 바퀴 정지|고장 5종, 종류별 3회|15/15회 정지, 1.37–1.46 s|

</div>

표 4는 실험 5의 결과이다. 제어 주기의 연산 시간에는 제어 함수와 LiDAR 콜백의 실행 시간이 포함된다. 제안하는 위치 추정을 Python으로만 구현하면 1,616주기 중 54주기가 100 ms를 초과하였고, 그 가운데 51주기는 위치를 찾는 중이었다. 점과 격자를 순회하는 계산을 C로 옮긴 뒤에는 카메라를 사용하지 않고 같은 1,616주기를 재생하였을 때 100 ms를 초과한 주기가 없었으며, 두 구현의 출력은 기록한 주행 5개의 호출 18,927회에서 비트 단위로 같았다. 편도 125–158 m의 복귀 3개(21,700주기)를 재생한 경우의 최대값은 67.8 ms이다. 이 측정에서는 카메라를 사용하지 않았다.

카메라와 의미 인식을 함께 실행한 기존 시험에서는 표 4의 1,616주기 중 첫 400주기를 실행 설정 변경 전후에 재생하였다. 변경 전 세 번의 재생에서 각각 31주기, 22주기, 29주기가 100 ms를 초과하였고 최대값은 197.2 ms였다. 이후 제어 노드를 의미 인식의 첫 번째 스레드와 같은 코어에 배치하고 의미 인식의 우선순위를 낮추었다. 변경 후 같은 구간을 네 번 재생하였을 때에는 100 ms를 초과한 주기가 없었고 최대값은 96.7 ms였다.

카메라와 의미 인식(CPU 2스레드)을 함께 실행하는 현행 설정으로 같은 기록의 첫 400주기를 12회 추가로 재생하였다. 총 4,800주기 중 2주기에서 연산 시간이 각각 108.3 ms와 101.2 ms로 100 ms를 초과하였다. 두 주기 모두 재생 시작 후 10.3 s에 해당하며, 이때 제어기는 회전 정렬 중 LiDAR 스캔으로 위치를 다시 찾고 있었다. 의미 인식의 평균 처리율은 초당 약 2.1장(480 s 동안 1,007장)으로 설정 상한인 초당 2.5장에 미치지 못하였다.

제안하는 위치 추정이 없는 이전 버전에서는 의미 인식을 함께 실행하였을 때 제어 주기 736개 중 3개(0.4%)가 100 ms를 초과하였고, 속도 명령의 간격은 734회 중 25회(3.4%)에서 150 ms를 넘었다. 의미 인식은 별도의 60 s 복귀 시험에서 영상 106장을 처리하여 상한인 2.5 Hz에 미치지 못하였다.

고장은 제어 노드의 세 종류(직진 중 종료, 회전 중 종료, 정지)와 현재 로봇에서 사용하지 않는 마커 도킹의 두 종류(도킹 노드 종료, 영상 두절)를 3회씩 주입하였다. 15회 모두 정지 감시 노드의 명령으로 1.5 s 이내에 바퀴가 정지하였고, 0.05 m/s로 직진하던 6회에서 정지할 때까지 바퀴가 회전한 거리는 6.6–7.0 cm이다. 바퀴를 띄운 상태이므로 하중과 지면 마찰의 영향은 포함되지 않는다.

<a id="exp-real-shape"></a>

#### 2.3.6 실제 로봇 조건의 모의실험

실험 6에서는 실제 로봇의 몸체 형상, LiDAR의 장착 위치와 회전 측정, 반사가 없을 때 0을 출력하는 특성, 실물 설정(0.18 m/s)을 모의실험에 반영하였다. 제안하는 위치 추정을 추가하기 전의 버전을 사용하였다. 배치 91개에서 49회 접촉 없이 도착하고 13회 접촉하였다. 통로를 왕복하는 장애물에서는 39회 중 38회 도착하였으나, 장애물이 가로지르는 폭 1.15 m의 문에서는 39회 중 한 번도 도착하지 못하였다(95% CI 0–9.0%). 반사가 없을 때의 0 출력을 추적기가 빈 공간으로 해석하고, 스캔의 측정 시각과 실제 차체의 크기 및 LiDAR의 위치를 안전 필터에 반영하도록 함께 수정한 버전은 같은 배치에서 접촉이 13회에서 5회로 감소하였으나(McNemar 검정, p = 0.039) 도착은 49회로 같았다. 방향을 실제 로봇과 같이 자이로로 측정하여 다시 비교한 97개 배치에서도 접촉은 20회에서 10회로 감소하고(p = 0.041) 도착은 53회로 같았으며, 좁은 문에서는 39회 중 각각 1회와 0회 도착하였다. 다만 같은 탐사 주행에서 나온 배치를 묶어 검정하면 접촉의 감소는 두 비교 모두 유의하지 않다(p = 0.125). 제안 기법은 이 수정을 포함하며, 실제 로봇의 조건에서는 다시 시험하지 않았다.

<a id="discussion"></a>

### 2.4 논의 및 한계

**실환경 검증.** 실제 바닥에서의 복귀 성공률과 위치 오차는 측정하지 않았다. 실험 1–4는 단순화한 모델과 0.20 m/s의 속도로 수행하였으므로 그 결과를 로봇의 성능으로 해석할 수 없다.

**위치 추정.** 제안하는 방법은 지나온 경로에서 정합할 대상이 보인다고 가정한다. 구별되는 형상이 없는 평행한 벽이나 똑같이 생긴 통로에서 바퀴가 감지하지 못하는 이동이 발생하면 잘못된 위치에서 도착을 선언할 수 있으므로, 출발점에 구별되는 고정물을 두어야 한다. 임무 내내 3.5 m 이내에 아무것도 관측되지 않으면 편도 1 m를 넘을 때 도착을 선언하지 않는다. 출발점에 정지한 로봇을 0.2–0.4 m 옮기거나 시야가 계속 가려지면 선언하지 않고 기다릴 수 있다.

**강화학습 정책.** 실험 1에서 정책을 추가한 효과는 확인되지 않았다. 의미 지도의 정보가 정책을 통해 전달될 때에는 실험 4와 같이 효과가 있었다. 학습용 시뮬레이터의 시험 배치 400개에서 정책만으로 시험한 비용의 CVaR는 $`\pi_{\mathrm{sim}}`$ 7.5, $`\pi_{\mathrm{real}}`$ 10.6으로, 두 정책 모두 식 (6)의 제한값 1.0을 만족하지 못하였다.

**안전 필터.** CBF만의 효과는 실험 1에서 확인되지 않았다. CBF는 원격 조종 중에는 작동하지 않으며, 연성 제약이므로 안전을 보장하지 않는다.

**인식.** 저상 장애물의 회피는 카메라 인식에 의존하나, 무늬 없는 종이상자는 영상 9장에서 모두 검출하지 못하였다([상세 기록](README_DETAILED.md#yolo-audit)). 가스 센서는 점검에서 응답하지 않아 실제 가스 회피를 검증하지 못하였다. 복귀 중 LiDAR 스캔이나 주행계가 중단되면 다시 수신될 때까지 정지한다.

**시험 범위.** 실험 1의 이동 장애물은 일정한 주기로 왕복하는 원통이며, 방향을 바꾸며 걷는 사람은 시험하지 않았다. 배치마다 LiDAR 잡음을 한 번만 뽑았고, 모의실험의 LiDAR는 센서에서 12 cm 이내의 물체를 관측하지 못한다. 연산 시간은 구동부와 LiDAR를 실행하지 않고 기록한 입력을 재생하여 측정한 것이므로 최악의 경우를 보증하지 않는다. 로그를 저장하는 SD 카드에 다른 쓰기를 집중시킨 시험에서는 재생 9회 중 1회에서 제어가 0.55 s 멈추었다. 이후 로그를 메모리에 저장하고 종료할 때 SD 카드로 옮기도록 수정하였으나, 수정한 뒤에는 주행하지 않았다([상세 기록](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md#record-161)).

<a id="conclusion"></a>

## Ⅲ. 결론

본 논문에서는 통신이 단절된 이동로봇이 탑재 컴퓨터만으로 출발점까지 복귀하는 시스템을 제안하고, 구성 요소를 하나씩 추가하거나 제외하여 효과를 분석하였다. 같은 배치 180개에서 접촉 없는 도착은 기준 방식 44회에서 제안 기법 169회로 증가하였으며, 통계적으로 확인된 증가는 A\* 경로 계획과 경로 기준 위치 추정에서 나왔다. 편도 113–158 m의 배치 32개에서는 기존 위치 보정의 21회에 대하여 32회 모두 도착하였고, 도착을 선언한 위치의 오차는 최대 2.4 cm였다. 의미 지도는 LiDAR에 관측되지 않는 위험을 피하는 데 효과가 있었으나, 강화학습 정책을 추가한 효과는 확인되지 않았다. 탑재 컴퓨터에서 카메라와 의미 인식(CPU 2스레드)을 함께 실행하고 한 주행 기록의 첫 400주기를 12회 재생한 결과, 4,800주기 중 2주기에서 제어 연산 시간이 100 ms를 초과하였다. 주입한 고장 15회에서 모두 1.5 s 이내에 바퀴가 정지하였다. 그러나 실제 로봇의 조건을 반영한 이전 버전은 이동 장애물이 가로지르는 좁은 문이 있는 환경에서 거의 도착하지 못하였다. 따라서 향후에는 실제 바닥에서 주행하며 연산 시간과 복귀 성공률을 측정하고, 실제 로봇의 조건에서 좁은 문을 통과하는 계획을 개선할 필요가 있다.

<a id="references"></a>

## 참고문헌

[1] R. R. Murphy, *Disaster Robotics*. Cambridge, MA, USA: MIT Press, 2014.<br/>
[2] M. A. Hsieh, A. Cowley, V. Kumar, and C. J. Taylor, "[Maintaining network connectivity and performance in robot teams](https://doi.org/10.1002/rob.20221)," *J. Field Robot.*, vol. 25, no. 1–2, pp. 111–131, 2008.<br/>
[3] S. Caccamo, R. Parasuraman, L. Freda, M. Gianni, and P. Ögren, "[RCAMP: A resilient communication-aware motion planner for mobile robots with autonomous repair of wireless connectivity](https://doi.org/10.1109/IROS.2017.8206020)," in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst.*, 2017, pp. 2010–2017.<br/>
[4] Y. Hada, T. Mori, T. Suzuki, and O. Takizawa, "[Communication recovery using autonomous backtrack function for remote control mobile robot out of communication range](https://doi.org/10.1299/jsmermd.2010._1A1-G19_1)," in *Proc. JSME Annu. Conf. Robot. Mechatron.*, 2010, Paper 1A1-G19 (in Japanese).<br/>
[5] C. Sprunk, G. D. Tipaldi, A. Cherubini, and W. Burgard, "[Lidar-based teach-and-repeat of mobile robot trajectories](https://doi.org/10.1109/IROS.2013.6696803)," in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst.*, 2013, pp. 3144–3149.<br/>
[6] I. Bogoslavskyi, M. Mazuran, and C. Stachniss, "[Robust homing for autonomous robots](https://doi.org/10.1109/ICRA.2016.7487410)," in *Proc. IEEE Int. Conf. Robot. Autom.*, 2016, pp. 2550–2556.<br/>
[7] O. Kuchkin, A. Sazonov, A. Lipnickas, I. Cherepanska, and V. Tsapar, "[APEX: Asymptotic primitive expansion for real-time visual odometry and relocalization on the edge](https://doi.org/10.3390/robotics0004689821)," *Robotics*, vol. 16, no. 1, Art. no. 1, 2027.<br/>
[8] S. Macenski, T. Foote, B. Gerkey, C. Lalancette, and W. Woodall, "[Robot Operating System 2: Design, architecture, and uses in the wild](https://doi.org/10.1126/scirobotics.abm6074)," *Sci. Robot.*, vol. 7, no. 66, Art. no. eabm6074, 2022.<br/>
[9] P. J. Besl and N. D. McKay, "[A method for registration of 3-D shapes](https://doi.org/10.1109/34.121791)," *IEEE Trans. Pattern Anal. Mach. Intell.*, vol. 14, no. 2, pp. 239–256, 1992.<br/>
[10] A. Censi, "[An ICP variant using a point-to-line metric](https://doi.org/10.1109/ROBOT.2008.4543181)," in *Proc. IEEE Int. Conf. Robot. Autom.*, 2008, pp. 19–25.<br/>
[11] E. B. Olson, "[Real-time correlative scan matching](https://doi.org/10.1109/ROBOT.2009.5152375)," in *Proc. IEEE Int. Conf. Robot. Autom.*, 2009, pp. 4387–4393.<br/>
[12] M. Gridseth, "Towards deep learning for long-term visual localization in visual teach and repeat," Ph.D. dissertation, Univ. Toronto, Toronto, ON, Canada, 2022.<br/>
[13] A. Elfes, "[Using occupancy grids for mobile robot perception and navigation](https://doi.org/10.1109/2.30720)," *Computer*, vol. 22, no. 6, pp. 46–57, 1989.<br/>
[14] P. E. Hart, N. J. Nilsson, and B. Raphael, "[A formal basis for the heuristic determination of minimum cost paths](https://doi.org/10.1109/TSSC.1968.300136)," *IEEE Trans. Syst. Sci. Cybern.*, vol. 4, no. 2, pp. 100–107, 1968.<br/>
[15] I. Pohl, "[Heuristic search viewed as path finding in a graph](https://doi.org/10.1016/0004-3702%2870%2990007-X)," *Artif. Intell.*, vol. 1, no. 3–4, pp. 193–204, 1970.<br/>
[16] G. Schwarz, "[Estimating the dimension of a model](https://doi.org/10.1214/aos/1176344136)," *Ann. Statist.*, vol. 6, no. 2, pp. 461–464, 1978.<br/>
[17] H. A. P. Blom and Y. Bar-Shalom, "[The interacting multiple model algorithm for systems with Markovian switching coefficients](https://doi.org/10.1109/9.1299)," *IEEE Trans. Autom. Control*, vol. 33, no. 8, pp. 780–783, 1988.<br/>
[18] M. Phillips and M. Likhachev, "[SIPP: Safe interval path planning for dynamic environments](https://doi.org/10.1109/ICRA.2011.5980306)," in *Proc. IEEE Int. Conf. Robot. Autom.*, 2011, pp. 5628–5635.<br/>
[19] R. T. Rockafellar and S. Uryasev, "[Optimization of conditional value-at-risk](https://doi.org/10.21314/JOR.2000.038)," *J. Risk*, vol. 2, no. 3, pp. 21–41, 2000.<br/>
[20] J. Schulman, F. Wolski, P. Dhariwal, A. Radford, and O. Klimov, "Proximal policy optimization algorithms," arXiv:[1707.06347](https://arxiv.org/abs/1707.06347), 2017.<br/>
[21] C. Ying, X. Zhou, H. Su, D. Yan, N. Chen, and J. Zhu, "[Towards safe reinforcement learning via constraining conditional value-at-risk](https://doi.org/10.24963/ijcai.2022/510)," in *Proc. Int. Joint Conf. Artif. Intell.*, 2022, pp. 3673–3680.<br/>
[22] A. Stooke, J. Achiam, and P. Abbeel, "[Responsive safety in reinforcement learning by PID Lagrangian methods](https://proceedings.mlr.press/v119/stooke20a.html)," in *Proc. Int. Conf. Mach. Learn.*, PMLR vol. 119, 2020, pp. 9133–9143.<br/>
[23] S. Ross, G. Gordon, and D. Bagnell, "[A reduction of imitation learning and structured prediction to no-regret online learning](https://proceedings.mlr.press/v15/ross11a.html)," in *Proc. Int. Conf. Artif. Intell. Statist.*, PMLR vol. 15, 2011, pp. 627–635.<br/>
[24] X. B. Peng, M. Andrychowicz, W. Zaremba, and P. Abbeel, "[Sim-to-real transfer of robotic control with dynamics randomization](https://doi.org/10.1109/ICRA.2018.8460528)," in *Proc. IEEE Int. Conf. Robot. Autom.*, 2018, pp. 3803–3810.<br/>
[25] A. D. Ames, X. Xu, J. W. Grizzle, and P. Tabuada, "[Control barrier function based quadratic programs for safety critical systems](https://doi.org/10.1109/TAC.2016.2638961)," *IEEE Trans. Autom. Control*, vol. 62, no. 8, pp. 3861–3876, 2017.<br/>
[26] G. Jocher, J. Qiu, M. Liu, S. Lyu, F. C. Akyon, and M. E. Kalfaoglu, "Ultralytics YOLO26: Unified real-time end-to-end vision models," arXiv:[2606.03748](https://arxiv.org/abs/2606.03748), 2026.<br/>
[27] Tencent, "ncnn." [Online]. Available: https://github.com/Tencent/ncnn (accessed Dec. 24, 2026).<br/>
[28] N. Koenig and A. Howard, "[Design and use paradigms for Gazebo, an open-source multi-robot simulator](https://doi.org/10.1109/IROS.2004.1389727)," in *Proc. IEEE/RSJ Int. Conf. Intell. Robots Syst.*, vol. 3, 2004, pp. 2149–2154.<br/>
[29] S. Holm, "[A simple sequentially rejective multiple test procedure](https://www.jstor.org/stable/4615733)," *Scand. J. Statist.*, vol. 6, no. 2, pp. 65–70, 1979.<br/>
[30] Q. McNemar, "[Note on the sampling error of the difference between correlated proportions or percentages](https://doi.org/10.1007/BF02295996)," *Psychometrika*, vol. 12, no. 2, pp. 153–157, 1947.<br/>
[31] C. J. Clopper and E. S. Pearson, "[The use of confidence or fiducial limits illustrated in the case of the binomial](https://doi.org/10.1093/biomet/26.4.404)," *Biometrika*, vol. 26, no. 4, pp. 404–413, 1934.<br/>
[32] S. Fujimoto, H. van Hoof, and D. Meger, "[Addressing function approximation error in actor-critic methods](https://proceedings.mlr.press/v80/fujimoto18a.html)," in *Proc. Int. Conf. Mach. Learn.*, PMLR vol. 80, 2018, pp. 1587–1596.

---

<a id="appendix-a"></a>

## 부록 A. 실행 방법

설치, 네트워크 설정, 기능별 활성화 상태, 설정값은 [운용 지침서](docs/OPERATION_GUIDE.md)에 정리하였다. 아래는 핵심 명령이다.

**모의실험.** 한 환경에서 제안 기법의 복귀를 1회 수행한다. 화면은 표시되지 않으며 결과는 `--out-dir`로 지정한 폴더에 JSON으로 저장된다. `enable_route_localizer`는 제안하는 위치 추정을 켜는 매개변수이며, 지정하지 않으면 기존 위치 보정을 사용한다. 이 도구의 주행계는 오차가 없는 참값이고 배치도 새로 뽑으므로 본문의 실험과 조건이 다르다.

```bash
export TURTLEBOT3_MODEL=burger ROS_LOCALHOST_ONLY=1
python3 scripts/host/ab_disaster_benchmark.py --scenario dynamic_crossfire_alley --trials 1 \
  --proposed-strategy phase4 --proposed-only --controller-param enable_route_localizer:=true \
  --out-dir "$(mktemp -d)"
```

**로봇.** 관제 PC에서 같은 공유기에 연결된 로봇의 주소를 `TB3_LAN_IP`에, Tailscale 주소를 `TB3_TAILSCALE_IP`에 설정한다. 사용하는 쪽만 설정해도 된다. SSH 계정이 현재 사용자와 다르면 `TB3_ROBOT_USER`를 지정한다. 각 명령에 `--robot-ip`로 주소를 직접 지정하면 그 주소를 우선 사용한다. [접속 방식과 계정 선택](docs/OPERATION_GUIDE.md#robot-start)을 확인하라.

```bash
python3 scripts/host/start.py --web      # 로봇, 의미 인식, 지도, 웹 관제 화면 시작
python3 scripts/host/start.py --status   # 상태 확인
python3 scripts/host/start.py --stop     # 로봇과 관제 PC 종료 및 종료 확인
```

> [!WARNING]
> 바퀴가 움직인다. 처음에는 바퀴를 지면에서 띄운 상태로 시험하고, 바닥에서는 로봇 옆에 사람이 있어야 한다. **SSH 연결을 끊거나 창을 닫아도 로봇은 멈추지 않는다.** 켜져 있는 로봇은 관제 PC의 신호가 끊기고 3 s 뒤 스스로 복귀를 시작한다.
>
> 종료 명령을 실행한 뒤 "로봇과 PC가 모두 꺼진 것을 확인했습니다"가 표시되어야 종료된 것이다. 그렇지 않으면 로봇에 접근하기 전에 [운용 지침서의 종료 절차](docs/OPERATION_GUIDE.md#robot-stop)를 따른다.

<a id="appendix-b"></a>

## 부록 B. 관제와 검증 범위

웹 관제는 라이다 한 회전의 점과 카메라 깊이 영상을 주행계 좌표에서 누적한다. 스캔이 늦으면 이전 점은 흐려지고, 새 사진과 동기화된 자세가 있는 동안에는 카메라 기반 갱신을 계속한다. 카메라가 본 적 없는 방향에는 실측한 거리점만 남는다. [구현과 제한](docs/INTEGRATION.md)을 확인하라.

이 브랜치에는 새 촬영 영상, 실내 지도, 기체별 접속 정보와 원시 실험 로그를 포함하지 않았다. 논문 형식의 본문과 각 표는 이전 실험 기록이며 이번 통합본의 실물 주행 결과와 구분한다.

<a id="appendix-c"></a>

## 부록 C. 저장소 구성

|본문|구현 파일|
|:-|:-|
|2.2.1절|[`route_localizer.py`](src/disaster_recovery/disaster_recovery/route_localizer.py), [`route_kernels.c`](src/disaster_recovery/disaster_recovery/route_kernels.c), [`recovery_controller.py`](src/disaster_recovery/disaster_recovery/recovery_controller.py), [`scan_matching.py`](src/disaster_recovery/disaster_recovery/scan_matching.py)(기존 위치 보정)|
|2.2.2절|[`local_grid_planner.py`](src/disaster_recovery/disaster_recovery/local_grid_planner.py), [`fast_paths.c`](src/disaster_recovery/disaster_recovery/fast_paths.c)|
|2.2.3절|[`dynamic_tracker.py`](src/disaster_recovery/disaster_recovery/dynamic_tracker.py), [`safe_interval_planner.py`](src/disaster_recovery/disaster_recovery/safe_interval_planner.py), [`safe_intervals.c`](src/disaster_recovery/disaster_recovery/safe_intervals.c)|
|2.2.4절|[`rl_context_policy.py`](src/disaster_recovery/disaster_recovery/rl_context_policy.py), [`train_phase2_v100.py`](scripts/host/train_phase2_v100.py)|
|2.2.5절|[`cbf_safety_shield.py`](src/disaster_recovery/disaster_recovery/cbf_safety_shield.py)|
|2.2.6절|[`onboard_yolo_ncnn_node.py`](src/disaster_recovery/disaster_recovery/onboard_yolo_ncnn_node.py), [`cmd_vel_watchdog.py`](src/disaster_recovery/disaster_recovery/cmd_vel_watchdog.py)|
|2.3절|[2026년 12월 27일 실험의 집계 결과](#experiments), [단계별 비교 조건](docs/ALGORITHM_STAGES.md)|

코드와 영상에서 IMM으로 표기한 예측기는 2.2.3절의 혼합 예측이다. 개발 기록의 Baseline은 기준 방식, Phase 1은 A\*, Phase 2는 강화학습, Phase 3은 의미 지도, Phase 4는 추적과 CBF를 추가한 구성, Phase 5는 SIPP와 경로 기준 위치 추정을 포함한 제안 기법이며, 각 단계의 알고리즘은 [단계별 해설](docs/ALGORITHM_STAGES.md)에 정리하였다. 이번 공개본은 실험 1–4와 6의 주행별 결과, 실험 5의 주기별 연산 시간과 물리 기록 원본을 제외하고 본문에 집계값을 실었다. 거리로 충돌을 추정한 2026년 11월의 실험은 본문에서 제외하고 [README_DETAILED.md](README_DETAILED.md)에 기록으로 남겼다.

**검산 범위.** 실험 1–4의 횟수, 오차, 검정과 실험 5의 제안 기법의 연산 시간은 원자료에서 Python과 MATLAB으로 각각 다시 계산하였다. 실험 6의 횟수는 시험을 수행한 코드와 별도로 작성한 코드로 다시 세었다. 식 (8)–(10)과 완화 변수를 소거한 QP는 MATLAB과 Wolfram 언어로 검산하였다. 다음 항목은 예외이다.

- 정책 추론과 CBF-QP의 단독 실행 시간은 저장된 요약값이다. 정지 규칙을 비교한 횟수는 MATLAB으로 다시 계산하지 않았다.
- 고장 후 정지 시간은 바퀴 속도가 처음 0으로 기록된 시점을 기준으로 다시 계산하였다. 시험 프로그램이 저장한 값(1.33–1.42 s)보다 최대 0.06 s 길다.
- 동적 장애물 제약의 예외 규칙, 조화 모델의 적합, SIPP의 탐색, 영상 검출 결과는 MATLAB으로 검증하지 않았다. SIPP와 위치 추정은 Python과 C로 작성한 두 구현의 결과가 같은 것을 확인하였다.

|문서|내용|
|:-|:-|
|[운용 지침서](docs/OPERATION_GUIDE.md)|설치, 실행과 종료, 기능별 활성화 상태, 설정값, 하드웨어 구성|
|[단계별 해설](docs/ALGORITHM_STAGES.md)|기준 방식부터 제안 기법까지의 알고리즘 변화와 비교|
|[README_DETAILED.md](README_DETAILED.md)|개발 과정, 이전 실험과 수치, 수식의 상세 유도, 선행 특허|
|[문제 해결 기록](docs/2026-11-10_통신단절_재난대응_터틀봇3_프로젝트_시도내역_및_트러블슈팅_총정리.md)|개발 중 발생한 문제와 해결 과정|
|[현장 시험 점검표](docs/FIELD_TEST_CHECKLIST.md)|로봇을 바닥에서 움직이기 전의 점검 항목|

라이선스는 [Apache License 2.0](LICENSE)이다. © 2026 Jongwoo Ro, Kyungpook National University.
