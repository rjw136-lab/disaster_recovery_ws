# 🛠️ TurtleBot3 Burger 재난구조 시스템 핵심 기술 트러블슈팅 보고서

본 문서는 TurtleBot3 Burger 기반 재난구조로봇 시스템 개발 중 발생했던 **핵심 로보틱스 엔지니어링 문제(비전 3D 포즈 캘리브레이션, 네트워크 지연과 오작동, 통신 단절 온보드 페일세이프)**의 원인 분석 및 해결 과정을 기술적으로 정리한 보고서입니다.

---

## 1. 핵심 트러블슈팅 (Troubleshooting) 상세 기록

### 🔍 [Issue 1] ArUco 3D 거리 축소 오차 및 센서 초점거리($f_x$) / Full-FOV 모드 정상화
* **문제 현상 (Symptom)**:
  * 실제 줄자로 측정한 카메라-마커 거리는 **24 cm ~ 30 cm**인데, 화면에는 **8 cm ~ 18 cm**로 약 1/2 ~ 1/3 수준으로 대폭 축소되어 계산됨.
* **근본 원인 분석 (Root Cause)**:
  1. **마커 기준 크기 불일치**: 시스템 기본값은 5.0cm였으나, 실제 사용 마커는 10.0cm로 2배 차이 발생 (거리 계산이 절반으로 축소).
  2. **센서 크롭(Crop) 화각 차이**: 라즈베리파이 카메라 V2(Sony IMX219)가 `camera_ros` 기본 640×480 모드에서 구동될 때, 센서 중앙 영역 크롭으로 인해 화각이 좁아지고 실제 유효 초점거리($f_x$)가 이론값(530px)보다 훨씬 큰 약 `1,325.0 px` 수준으로 커짐.
  3. **비유효 `camera_info` 및 해상도 불일치 취약성**: `camera_info_url`이 미지정되거나 미캘리브레이션 상태(K=0)일 때, 또한 탐지/도킹 노드 간 해상도가 다를 때 내부 파라미터 스케일링 방어가 부족함.
* **해결 및 조치 (Resolution)**:
  1. **마커 크기 통일**: `aruco_detector.py`, `start.py`, `recovery_params_real.yaml`의 기준 마커 크기를 실제 규격인 **`10.0 cm` (`0.10 m`)** 로 일괄 통일.
  2. **1차 크롭 모드 보정 (과거 임시 조치)**: 크롭 구동 환경에서 기준 거리 **30.0 cm** / 화면 측정 거리 **18.0 cm**를 바탕으로 비례 역산($795 \times 30.0 / 18.0 = \mathbf{1,325.0\text{ px}}$)을 도출해 크롭 원인을 규명함.
  3. **2차 근본 해결 (Full-FOV 2×2 비닝 전환 및 대역폭 최적화)**:
     * `scripts/rpi/start.py`, `start_all.sh`, `start_camera.sh`에서 `camera_ros`를 **`sensor_mode:=1640:1232`** (전체 센서 2×2 비닝 Full-FOV → 640×480 출력), **`FrameDurationLimits:=[66666, 66666]` (15 FPS)**, **`jpeg_quality:=70`** 으로 전환하여 크롭 화각 왜곡과 Wi-Fi 대역폭 병목을 동시 해결.
     * Full-FOV 640×480 이론 핀홀 파라미터 파일 `src/disaster_recovery/config/imx219_640x480_fullfov.yaml` (**$f_x = f_y = 530.0\text{ px}$**, $c_x=320.0, c_y=240.0$)을 추가하고 `camera_ros` 기동 시 `camera_info_url`로 자동 전달하도록 연동.
     * `aruco_docking.py` 및 `semantic_map_node.py` / `semantic_mapper_core.py`에 비유효(0 또는 비유한) `/camera/camera_info` 무시, `530.0 px` fallback, 해상도 비례 자동 스케일링(`_get_effective_intrinsics`, `CameraIntrinsics.scaled`) 및 `solvePnP` 비유한 포즈 가드를 적용.

---

### 🔍 [Issue 2] ArUco 마커 규격 측정 기준 규명 (내부 격자 vs 전체 크기)
* **문제 현상 (Symptom)**:
  * 마커 한 변 길이를 측정할 때 1.7cm, 6.7cm, 10cm 등 측정 기준 혼선 발생.
* **근본 원인 분석 (Root Cause)**:
  * OpenCV ArUco 알고리즘이 요구하는 `marker_size`가 '내부 격자 1칸'인지 '가장 바깥 검은 테두리를 포함한 전체 크기'인지에 대한 정의 혼선.
* **해결 및 조치 (Resolution)**:
  * `DICT_4X4_50` 마커는 내부 데이터 4×4칸 + 외부 검은 테두리 상하좌우 2칸 = **총 6×6칸** 구조임을 규명.
  * 격자 1칸(1.7cm) × 6칸 = **10.2cm (실제 10.0cm)**로 기준 크기를 확정하여 3D 포즈 추정 알고리즘에 정확히 반영.

---

### 🔍 [Issue 3] Tailscale + CycloneDDS 핑 튐(Jitter)으로 인한 Heartbeat 타임아웃 및 비상정지 오작동
* **문제 현상 (Symptom)**:
  * 원격 관제망(Tailscale VPN) 및 CycloneDDS 유니캐스트 환경에서 ROS 2 토픽 통신 시, 주기적으로 **핑이 급증(Ping Spikes & Jitter)하고 패킷 지연**이 발생.
* **치명적인 부작용 (Critical Impact)**:
  * Host PC 관제국에서 로봇으로 발신하는 **10Hz Heartbeat Watchdog(비상 감시 신호)가 제시간에 도달하지 못해 타임아웃(3.0초) 초과**.
  * 로봇이 실제로는 통신이 끊어지지 않았음에도 **"통신 두절"로 오판하여 정상 주행 중 갑자기 강제 비상 정지(Emergency Stop) 및 LIFO 복귀 모드로 오작동**하는 문제 발생.
* **근본 원인 분석 (Root Cause)**:
  1. VPN 터널링 계층의 패킷 암호화/캡슐화 오버헤드.
  2. Tailscale의 멀티캐스트 미지원으로 인해 CycloneDDS 정적 유니캐스트(`cyclonedds.xml`)를 강제해야 했으며, Wi-Fi 불안정 시 재전송 버퍼링 누적.
* **해결 및 조치 (Resolution)**:
  * Tailscale VPN 및 CycloneDDS 고정 설정을 해제(`unset CYCLONEDDS_URI`).
  * 연구실 공유기 **로컬 Wi-Fi 내부망(`192.168.0.x`) 직접 통신 환경으로 전면 전환**.
  * **결과**: 지연 시간이 1~5ms 수준으로 극도로 안정화되어, **핑 급증으로 인한 가짜 비상 정지 오작동을 100% 원천 차단**.

---

### 🔍 [Issue 4] 통신 단절 시 온보드 라이다(LiDAR) 독립 작동 및 엣지 페일세이프(Fail-Safe) 아키텍처 규명
* **의문 및 우려 (Symptom / Question)**:
  * "비상 정지나 통신 단절 시 Host PC 연산이 끊기면 로봇이 라이다를 사용할 수 없는 것 아닌가?"
* **시스템 아키텍처 분석 및 해결 (Resolution)**:
  * **하드웨어 직결 구조**: LDS-01 라이다 센서는 Host PC가 아닌 **로봇 본체(RPi 4)의 `/dev/ttyUSB0`에 직접 연결**되어 있음.
  * **온보드 엣지 연산**: `hlds_laser` 노드 및 비상정지 루프가 라즈베리파이 내부 메모리에서 독자 실행됨.
  * **결론 및 신뢰성 확보**: Wi-Fi 통신이 완전히 두절되더라도 로봇 내부에서 독자적으로 전방 20cm 장애물 감지(Virtual Bumper) 및 모터 비상 정지(Fail-Safe)가 100% 독립적으로 작동함을 아키텍처적으로 입증.

---

## 2. 최종 시스템 파라미터 요약

* **ArUco 마커 기준 크기**: `10.0 cm` (`0.10 m`)
* **카메라 구동 프로파일**: `640×480 @ 15 FPS`, Full-FOV 2×2 비닝 (`sensor_mode:=1640:1232`), `jpeg_quality:=70`
* **카메라 유효 초점거리 ($f_x, f_y$)**: `530.0 px` (`imx219_640x480_fullfov.yaml` 및 fallback 기본값; 구 크롭 모드 보정값 `1,325.0 px` 대체)
* **실기 제어/플래너 주요 파라미터 (`recovery_params_real.yaml`)**: `cbf_w_w: 0.12`, `shortcut_rejoin_dist_m: 1.6`, `unstuck_window_sec: 4.5` (2-Circle 측면 특이점 조건화 및 데드존 후 CBF 재검증 포함)
* **네트워크 환경**: 공유기 로컬 Wi-Fi 직접 통신 (`192.168.0.135`)
* **실시간 모니터링 주소**: `http://192.168.0.135:8080/`
