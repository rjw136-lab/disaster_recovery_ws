<h1 align="center">TurtleBot3 재난 탐사와 자율 복귀</h1>

<p align="center">
  <a href="#탐사에서-복귀까지">복귀</a> ·
  <a href="#웹-관제와-실물-기체">관제</a> ·
  <a href="#모의-복귀-성능">성능</a> ·
  <a href="#버전별-알고리즘">버전</a> ·
  <a href="#ai-화면에-필요한-모델">모델</a> ·
  <a href="#설치와-실행">실행</a>
</p>

웹에서 TurtleBot3 Burger를 조종해 건물 내부를 탐사하는 ROS 2 프로젝트다. 통신이 끊기면 로봇의 Raspberry Pi가 탐사 중 기록한 경로를 따라 출발점으로 복귀를 시도한다.

<p align="center">
  <a href="https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0"><img src="docs/images/results/low_box_detour.gif" width="680" alt="흰 상자 앞에서 제동한 로봇이 뒤로 물러나 화면 아래쪽으로 우회하는 모의 주행"></a>
</p>

**Phase 5.5 · 높이 3 cm 상자 우회**

라이다 빔 아래에 있는 흰 상자는 가까워지면 카메라 시야에서도 사라진다. 로봇은 마지막 관측 위치와 바퀴 이동량으로 상자까지의 거리를 추정하고, 뒤로 물러난 뒤 초록색 궤적을 따라 우회한다.

*모의 주행 한 사례 · 진입 속도 0.17 m/s · 최소 간격 6.4 cm · 복귀 시간 32.3초 · 구간별 재생 속도 조정*

**[Phase 5.5 다운로드](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0)** · [전체 릴리즈](https://github.com/rjw136-lab/disaster_recovery_ws/releases) · [운용 지침](docs/OPERATION_GUIDE.md) · [연구 내용](RESEARCH.md) · [실험 기록](README_DETAILED.md)

## 탐사에서 복귀까지

탐사 때 통과한 길도 복귀할 때는 막힐 수 있다. 아래 두 모의 주행에서 흰색 로봇은 오른쪽에서 출발해 왼쪽으로 돌아간다.

| [Phase 3 · 위험 구역 우회](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v3.0.0) | [Phase 4 · 이동 장애물 통과](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v4.0.0) |
|---|---|
| ![분홍색 장애물 두 개와 노란 가스 구역 위로 우회하는 로봇](docs/images/results/phase3_hazards.gif) | ![빨간색과 주황색 기둥이 가로지르는 통로를 지나는 로봇](docs/images/results/phase4_crossing.gif) |
| 분홍색 장애물과 노란 가스 구역의 위치를 지도에서 받아 화면 위쪽으로 우회한다. | 빨간색과 주황색 기둥의 움직임을 예측해 통로에 진입할 시점을 정한다. 초기 통합판의 주행이다. |

1. **위치 추정** · 탐사 중 기록한 경유점을 역순으로 따라간다. 경로 측위를 켜면 현재 라이다 스캔과 탐사 때 저장한 스캔을 정합해 위치와 방향을 보정한다.
2. **경로 계획** · 잔해가 길을 막으면 A\*로 우회로를 찾는다. 안전 구간 경로 계획(SIPP)은 장애물이 지나갈 때까지 기다리는 경로와 즉시 우회하는 경로를 비교한다.
3. **속도 제어** · 제어 장벽 함수(CBF) 기반 안전 필터가 차체와 장애물 사이의 간격을 고려해 바퀴에 보낼 속도 명령을 조정한다.

### 위치 오차가 쌓이면 어디에서 멈출까?

![연속 위치 보정을 끈 왼쪽과 켠 오른쪽에서 추정 위치와 실제 위치가 달라지는 과정](docs/images/results/believed_position.gif)

*별도 모의 주행 · 왼쪽은 연속 위치 보정을 끄고 오른쪽은 켰다. 파란색은 로봇이 추정한 위치, 주황색은 시뮬레이터가 기록한 실제 위치다.*

경로 측위는 기본적으로 꺼져 있다. 복귀 제어기에서 `enable_route_localizer:=true`로 켤 수 있다. [단계별 알고리즘과 설정](docs/ALGORITHM_STAGES.md)

## 웹 관제와 실물 기체

### AI 주행 시점과 360° 누적 지도

같은 시점의 실습실을 **왼쪽은 3차원 재구성**, **오른쪽은 전방 카메라**로 보여 준다. 청록색 영역은 의자별로 분할한 픽셀이다.

![실습실의 3차원 재구성과 같은 시점의 카메라 영상에 표시한 의자 분할 결과와 추정 거리](docs/images/web_hud_demo.png)

*실습실 녹화 영상 재생 · 제어 상태는 시연용이다. 왼쪽 거리는 여러 프레임에서 추적한 위치로, 오른쪽 거리는 현재 영상의 깊이로 추정한다.*

실습실 녹화 영상을 V100에서 YOLO26x-seg, H2-DETR-X-seg, 자체 학습한 YOLO26n v3로 처리하고 Depth Pro 2 L로 깊이를 추정했다. 분할 결과가 없으면 사각형을 표시한다. 화면에 WSL YOLO26n만 표시될 때는 관제 PC의 검출 결과를 사용한다. [모델 다운로드와 연결 방법](#ai-화면에-필요한-모델)

<details>
<summary>360° 전체 보기에서 이전에 지나온 공간 확인하기</summary>

**360° 전체**를 누르면 이전에 본 공간까지 위에서 확인할 수 있다. 로봇이 이동하거나 회전하면서 본 여러 장의 깊이 영상을 주행계 좌표에 맞춰 쌓는다. 카메라 한 장의 시야 밖은 해당 방향을 관측한 뒤에 채워진다.

![360도 전체 보기에서 확인하는 누적 지형, 라이다 측정점, 이동 궤적과 우회 경로](docs/images/web_hud_surround.png)

*누적 지도 시연에는 합성 입력을 사용했다.*

</details>

### 시스템 구성

| 구성 | 역할 |
|---|---|
| [TurtleBot3 · Raspberry Pi 4](src/disaster_recovery/disaster_recovery/recovery_controller.py) | 라이다·카메라·주행계 처리, 장애물 인식, 복귀 판단과 모터 명령 생성 |
| [관제 PC · WSL](scripts/host/start.py) | ROS 2 연결, 지도 작성, 웹 조종과 영상 전송 |
| [GPU 서버 · V100](scripts/server/drive_scene.py) | 여러 시점의 깊이 영상과 로봇 자세, 라이다 반사점을 결합해 3D 장면 생성 |

라이다 수신이 끊겨도 카메라와 시각이 맞는 주행계가 있으면 3D 장면을 계속 갱신할 수 있다. **자동 복귀에는 유효한 라이다 스캔이 필요하다.** AI 장면과 맵 사진은 각각 초기화할 수 있고, 두 경우 모두 라이다 지도와 궤적은 남는다.

### 전륜 기체의 센서 배치

실험 기체는 카메라가 구동 바퀴 쪽을 향하며 수평에서 아래로 7.5° 기울어져 있다. 바퀴 축의 중앙을 바닥에 투영한 점을 원점으로 삼았다.

| 센서 | 앞뒤 | 좌우 | 바닥 기준 높이 |
|---|---:|---:|---:|
| 카메라 광학 중심 | 앞 약 29 mm | 왼쪽 9 mm | 117 mm |
| 라이다 스캔 평면 | 뒤 32 mm | 중앙 | 182 mm (ROS 좌표 기준) |

기체마다 장착 방향이 다를 수 있다. 저장소의 기본 설정과 실험 기체의 차이는 [전륜 조립·보정](docs/FRONT_DRIVE.md)에 정리했다.

<details>
<summary>외장 콘셉트 렌더링 보기</summary>

![TurtleBot3 재난 탐사 로봇 콘셉트 렌더링](docs/images/disaster_recovery_banner_latest.png)

</details>

## 모의 복귀 성능

**같은 180개 배치에서 경로 측위를 적용하자 접촉 없이 복귀한 횟수가 146회에서 169회로 늘었다.** 출발점에서 25 cm 넘게 떨어진 곳에서 도착을 선언한 사례는 15회에서 0회로 줄었다.

![모의 주행 180회 중 무접촉 도착률. Baseline 24.4%, Phase 1 71.1%, Phase 2와 3 각각 70.6%, Phase 4 74.4%, SIPP와 기존 위치 보정 81.1%, SIPP와 경로 측위 93.9%](docs/images/results/return_comparison_180.png)

15개 시나리오에서 탐사 경로를 3개씩 기록하고 경로마다 잔해를 4가지로 배치했다. 같은 시뮬레이터에서 기능을 바꿔 비교했다. 이 시험에서는 저상 장애물과 위험 구역 정보가 비어 있어 Phase 2와 3의 주행이 같았다.

<details>
<summary>구성별 도착률과 실패 원인 보기</summary>

| 구성 | 접촉 없이 도착 | 도착률 | 접촉 | 잘못된 도착 선언 | 시간 초과 |
|---|---:|---:|---:|---:|---:|
| Baseline | 44 | 24.4% | 120 | 16 | 0 |
| Phase 1 | 128 | 71.1% | 32 | 15 | 5 |
| Phase 2 | 127 | 70.6% | 37 | 15 | 1 |
| Phase 3 | 127 | 70.6% | 37 | 15 | 1 |
| Phase 4 | 134 | 74.4% | 19 | 15 | 12 |
| SIPP · 기존 위치 보정 | 146 | 81.1% | 10 | 15 | 9 |
| SIPP · 경로 측위 (Phase 5) | 169 | 93.9% | 5 | 0 | 6 |

[시험 설계와 전체 결과](docs/ALGORITHM_STAGES.md)에는 나머지 대조군과 통계 검정도 포함했다.

</details>

<details>
<summary>연속 위치 보정을 켰을 때와 껐을 때의 궤적 4개 보기</summary>

아래 그림은 연속 위치 보정의 효과를 따로 살펴본 사례다. 보라색은 보정을 끈 경로, 초록색은 켠 경로다. 무너진 건물과 미끄러운 통로에서는 보정을 켜야 도착했고, 기둥이 오가는 좁은 통로에서는 오히려 실패했다.

![경로 위치 보정 방식에 따른 복귀 궤적 비교](docs/images/results/correction_on_off_routes.png)

</details>

### Phase 5.5 저상 장애물 시험

[보완 전 시험](docs/LOW_BOX.md)에서 320회 중 317회 복귀했고, 0.17 m/s로 진입한 3회는 상자에 접촉했다. 이후 검출이 끊겼다가 다시 나타난 상자를 이전 관측과 연결하고, 후진 중에도 제동 방향을 유지하도록 수정했다.

**[Phase 5.5 모의 시험](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0)**은 개발·회귀·별도 평가를 합쳐 4,900회다. 복귀 4,846회, 접촉 27회, 미도착 27회를 기록했다. 위의 180개 배치 비교와는 시험 조건이 다르다. 실물 주행 성능은 별도로 검증해야 한다.

### 평가 지도와 15개 시나리오

Gazebo 지도 **9개**에서 잔해 배치와 난이도 등을 달리해 **15개 시나리오**를 구성했다. 아래 아틀라스는 각 환경에서 Baseline, Phase 2-B, Phase 3가 같은 조건으로 주행한 이전 실험의 대표 궤적이다. 위 그래프의 180개 배치는 별도로 평가했다.

[![붕괴 건물부터 연무 환경까지 15개 시나리오의 탐사 및 복귀 궤적](docs/images/scenario_routes_15_atlas.png)](docs/images/scenario_routes_15_atlas.png)

[Gazebo 3차원 지도 보기](docs/images/scenario_worlds_15_3d.png) · [시나리오 설정](scripts/host/ab_disaster_benchmark.py)

<details>
<summary>아틀라스 번호별 지도와 시나리오 ID 보기</summary>

| 그림 번호 | 지도와 시험 조건 | 시나리오 ID |
|---:|---|---|
| 1 | 붕괴 건물 | `collapsed` |
| 2 | 붕괴 건물 · 잔해 밀집 | `collapsed_heavy` |
| 3 | 터널 | `tunnel` |
| 4 | 주택 내부 | `house` |
| 5 | 미로 | `maze` |
| 6 | 붕괴 건물 · 고난도 | `collapsed_hard` |
| 7 | 붕괴 건물 · 잔해 밀집 고난도 | `collapsed_heavy_hard` |
| 8 | 터널 · 고난도 | `tunnel_hard` |
| 9 | 주택 내부 · 고난도 | `house_hard` |
| 10 | 미로 · 고난도 | `maze_hard` |
| 11 | U자형 막다른 통로 | `u_pocket_trap` |
| 12 | 저마찰 굴절 통로 | `slip_chicane` |
| 13 | 출입구를 가로지르는 이동 장애물 | `dynamic_gauntlet` |
| 14 | 통로를 왕복하는 이동 장애물 | `dynamic_crossfire_alley` |
| 15 | 연무에 의한 라이다 관측 교란 | `smoke_lidar_corruption` |

</details>

## 버전별 알고리즘

같은 붕괴 건물의 3회차 모의 주행이다. 초록색 원이 복귀 지점이다.

| Baseline · 잔해 앞에서 정체 | Phase 1 · 벽 끝을 돌아 복귀 |
|---|---|
| ![출발점으로 향하던 로봇이 노란 잔해 앞에 멈춘다](docs/images/results/baseline_return.gif) | ![청록색 로봇이 왼쪽으로 우회해 초록색 원에 도착한다](docs/images/results/phase1_detour.gif) |

<details>
<summary>Phase 2-B · 강화학습 정책이 기둥 사이를 통과하는 과정 보기</summary>

![기둥 사이를 이동하는 로봇과 로봇 기준으로 관측한 장애물의 상대 위치](docs/images/evidence/phase2b_retrain_final_student.gif)

*모의 주행 · 왼쪽은 로봇과 기둥을 위에서 본 장면이다. 오른쪽은 로봇이 움직이면서 달라지는 장애물의 상대 위치다.*

</details>

버전을 선택하면 당시의 문제와 수정 방법, 시험 결과, 소스 코드를 볼 수 있다.

| 버전 | 주요 알고리즘 | 복귀 과정에서의 역할 |
|---|---|---|
| [Baseline](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v0.1.0) | Pure Pursuit · TD3 | 경유점을 역순으로 추종하고 TD3 강화학습 정책으로 주변 장애물을 회피한다. |
| [Phase 1](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v1.0.0) | 점유 격자 기반 A\* 경로 계획 | 라이다로 갱신한 국소 점유 격자에서 다음 경유점까지 우회 경로를 탐색한다. |
| [Phase 2](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v2.0.0) | 경로 추종 제어와 강화학습 정책의 가중 결합 | 장애물과의 거리에 따라 두 제어기가 산출한 속도 명령의 가중치를 조절한다. |
| [Phase 3](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v3.0.0) | 3채널 격자 표현과 잔차 정책 학습 | 점유 정보에 저상 장애물과 위험 구역 정보를 추가해 기존 정책의 출력을 보정한다. |
| [Phase 4 Final](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v4.0.0) | 동적 장애물 궤적 예측과 제어 장벽 함수(CBF) | 이동 장애물의 위치를 예측하고 충돌 회피 제약에 따라 속도 명령을 보정한다. |
| [Phase 5](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.0.0) | 안전 구간 경로 계획(SIPP)과 라이다 스캔 정합 | 통과 경로와 시점을 함께 계획하고 탐사 시 저장한 스캔과 현재 스캔을 정합해 위치와 방향을 추정한다. |
| [**Phase 5.5**](https://github.com/rjw136-lab/disaster_recovery_ws/releases/tag/v5.5.0) | 단안 카메라 기반 지면 역투영과 저상 장애물 추적 | 영상에서 물체와 지면의 접점을 이용해 거리를 추정하고, 일시적으로 가려진 장애물의 상대 위치를 주행계로 갱신한다. |

## AI 화면에 필요한 모델

처음에는 **Depth Pro 2 L만** 설치해 3D 장면을 확인하는 구성을 권장한다. 물체의 이름과 윤곽이 필요하면 YOLO26x를 추가하고, 사람과 의자를 다른 검출기로도 확인하려면 H2-DETR-X를 함께 사용한다. 이 서버는 관제용이다. Pi가 복귀 중 상자를 피하는 데 쓰는 [저상 장애물 검출기](docs/LOW_BOX.md)는 별도로 동작한다.

| 모델 | 용도 | 다운로드와 서버 옵션 |
|---|---|---|
| **Depth Pro 2 L** · 필수 | 연속 영상에서 픽셀별 거리 추정 | [Apple 모델 파일](https://huggingface.co/apple/DepthPro2-L/tree/main) · `--depth` |
| YOLO26x-seg · Objects365 | 가구와 생활용품 등 물체 검출·분할 | [Ultralytics 가중치](https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26x-objv1-seg.pt) · `--wide` |
| H2-DETR-X-seg | 사람과 의자 등 추가 검출·분할 | [코드](https://github.com/Intellindust-AI-Lab/H2-DETR/tree/0af665f02bd635c6d4bf2408c42531d626a71bf0) · [가중치](https://github.com/capsule2077/H2-DETR/releases/download/v1/h2detr_seg_x.pth) · `--h2` |
| YOLO26n v3 · 자체 학습 | 낮은 물체와 사람 검출 보조 | [학습 기록](README_DETAILED.md#yolo-audit) · `--own` · 가중치 미배포 |

[모델 로더](scripts/server/drive_models.py) → [깊이 영상의 3D 변환](scripts/server/drive_scene.py) · [라이다 누적](scripts/server/drive_sweep.py) → [물체 표시](scripts/server/drive_names.py) → [관제 서버](scripts/server/drive_view_server.py) → [웹 화면](src/disaster_recovery/web/phase4_telemetry_hud.html)

<details>
<summary><b>GPU 서버에 모델 설치 및 WSL 웹 관제 연결</b></summary>

#### 1. GPU 서버에서 깊이 모델 준비

저장소 루트에서 실행한다. 실험 환경은 Tesla V100, Python 3.12, PyTorch 2.7.1과 CUDA 12.6이다. NVIDIA 드라이버, EGL, Git과 한글 글꼴이 필요하다. [모델별 사용 조건](README_DETAILED.md#drive-view)을 먼저 확인한다.

```bash
python3.12 -m venv "$HOME/.venvs/tb3-view"
source "$HOME/.venvs/tb3-view/bin/activate"
python -m pip install torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu126
python -m pip install -r scripts/server/drive_view_requirements.txt
MODEL_DIR="$HOME/tb3-models"
mkdir -p "$MODEL_DIR"
hf download apple/DepthPro2-L --local-dir "$MODEL_DIR/DepthPro2-L"
```

C++ 전송을 사용하려면 [V100 빌드 절차](src/disaster_recovery/native/BUILD.md#v100)에 따라 `_tb3_http`를 빌드하고 출력 폴더를 `PYTHONPATH`에 추가한다. 확장이 없으면 Python HTTP 서버로 실행된다.

#### 2. 선택한 검출기 추가

깊이 모델만 사용할 때는 이 단계를 건너뛴다. 아래 명령은 서버에서 같은 셸로 실행한다.

```bash
curl -fL https://github.com/ultralytics/assets/releases/download/v8.4.0/yolo26x-objv1-seg.pt \
  -o "$MODEL_DIR/yolo26x-objv1-seg.pt"

git clone https://github.com/Intellindust-AI-Lab/H2-DETR.git "$MODEL_DIR/H2-DETR"
git -C "$MODEL_DIR/H2-DETR" checkout --detach 0af665f02bd635c6d4bf2408c42531d626a71bf0
curl -fL https://github.com/capsule2077/H2-DETR/releases/download/v1/h2detr_seg_x.pth \
  -o "$MODEL_DIR/h2detr_seg_x.pth"
```

#### 3. GPU 서버 시작

GPU 서버와 관제 PC에서 같은 임의의 긴 영문·숫자 토큰을 입력한다. 전송은 HTTP이므로 두 장치를 같은 Tailscale 사설망에 연결하고 서버 포트를 인터넷에 공개하지 않는다. 다음 Bash 예시는 설치한 검출기만 선택한다. 세 검출기를 함께 쓰려면 위의 두 분할 모델을 설치하고 같은 셸에서 `TB3_YOLO26N_WEIGHTS`에 자체 학습한 YOLO26n v3의 `.pt` 파일 경로를 지정한다.

```bash
read -rsp "Drive View token: " DRIVE_VIEW_TOKEN && echo
export DRIVE_VIEW_TOKEN
options=()
if [[ -n "${TB3_YOLO26N_WEIGHTS:-}" ]]; then
  options+=(--own "$TB3_YOLO26N_WEIGHTS")
fi
if [[ -f "$MODEL_DIR/yolo26x-objv1-seg.pt" ]]; then
  options+=(--wide "$MODEL_DIR/yolo26x-objv1-seg.pt")
fi
if [[ -d "$MODEL_DIR/H2-DETR" && -f "$MODEL_DIR/h2detr_seg_x.pth" ]]; then
  options+=(--h2 "$MODEL_DIR/H2-DETR" "$MODEL_DIR/h2detr_seg_x.pth")
fi
python scripts/server/drive_view_server.py --address "$(tailscale ip -4)" --port 8791 \
  --depth "$MODEL_DIR/DepthPro2-L" "${options[@]}"
```

#### 4. 관제 PC의 WSL에서 연결

서버가 `drive view ready`를 출력하면 WSL에서 다음 환경변수를 지정한다. 주소에는 **GPU 서버**의 Tailscale IPv4를 입력한다.

```bash
read -rp "GPU server Tailscale IPv4: " GPU_IP
export DRIVE_VIEW_URL="http://${GPU_IP}:8791"
read -rsp "Drive View token: " DRIVE_VIEW_TOKEN && echo
export DRIVE_VIEW_TOKEN
```

같은 셸에서 아래의 웹 관제 시작 절차를 따른다. 카메라와 주행계가 수신되면 **AI 화면 그리기**를 누른다. **360° 전체**와 **주행 시점**으로 전환할 수 있다. 서버 연결이 없으면 브라우저의 기본 3D 구조 화면을 사용한다.

</details>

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
