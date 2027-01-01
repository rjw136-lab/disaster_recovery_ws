# 전륜 기체의 카메라 외부 파라미터와 CBF 설정

이 프로젝트의 실험 기체는 구동 바퀴 쪽을 전방으로 사용한다. 바퀴 축의 중앙을 바닥에 투영한 점이 원점이다. 전방은 +x, 왼쪽은 +y, 위쪽은 +z다.

## 카메라 장착 각도

| 항목 | 설정값 | 물리적 의미 |
|---|---:|---|
| 하향각(pitch) | 7.5° | 광축이 수평선에서 아래로 기울어진 각도 |
| 수평 회전각(yaw) | −1.53° | 차체 정면에서 오른쪽으로 1.53° 회전 |
| 광축 주위 회전각(roll) | −0.53° | 영상의 좌우 기울기를 보정하는 각도 |

[카메라 설정](../src/disaster_recovery/config/onboard_yolo_params.yaml)에서 광학 중심은 축보다 앞쪽 29 mm, 왼쪽 9 mm, 바닥에서 117 mm다. 전방 거리 29 mm는 근삿값이다. 두 거리에서 상자 앞면과 바닥의 접점을 이용해 하향각을 보정했다. 수평 회전각과 광축 주위 회전각은 기존 보정값을 유지했다. [좌표 변환 코드](../src/disaster_recovery/disaster_recovery/onboard_yolo_geometry.py)

## 제어 장벽 함수(CBF)의 차체 모델

충돌 회피 제약을 계산할 때 차체를 반지름 98 mm인 두 원으로 근사한다. 전륜 기체에서는 앞쪽 원의 중심이 바퀴 축보다 **20 mm 앞**, 뒤쪽 원의 중심이 **60 mm 뒤**에 있다. 이 값은 원의 중심 위치다.

| 항목 | 저장소 기본값(이전 실험 재현용) | 전륜 기체 |
|---|---|---|
| CBF 앞·뒤 원 중심의 축방향 거리 | 60 mm, 20 mm | 20 mm, 60 mm |
| 라이다 위치 및 방향 | 앞 25 mm, 오른쪽 6 mm, 왼쪽 회전 2.6° | 뒤 32 mm, 좌우 0 mm, 회전 0° |

카메라에는 전륜 설정이 반영돼 있다. 라이다와 제어기 기본값은 이전 실험 조건을 유지하므로 전륜 기체에서 실행하기 전에 아래 패치와 실제 장착 상태를 대조한다.

## 두 장치의 라이다와 차체 설정

먼저 변경 사항이 없는 별도 작업본에서 확인한다. [좌표 패치](../scripts/rpi/front-drive-calibration.patch)는 Pi의 제어기와 관제 PC의 카메라 장착 정보 로더가 참조하는 서로 다른 파일을 함께 바꾼다. 카메라 YAML과 구동기의 부호는 바꾸지 않는다. 아래 명령은 각 장치의 워크스페이스 루트에서 실행하며 노드를 시작하지 않는다.

```bash
git apply --check scripts/rpi/front-drive-calibration.patch
git apply scripts/rpi/front-drive-calibration.patch
git diff -- src/disaster_recovery/config/recovery_params_real.yaml src/disaster_recovery/config/lidar_mount.yaml
colcon build --packages-select disaster_recovery
```

기존 설정이 이미 바뀐 작업본에서는 패치를 강제로 적용하지 않는다. 표와 설치된 파일의 값부터 비교한다. [통합 시험](../src/disaster_recovery/test/test_front_drive_mount.py)은 기본 작업본의 임시 복사본에서 적용·좌표 일치·원복을 검증한다. 기본 형상을 가정한 기존 회귀 시험도 패치 전 작업본에서 실행한다.

## 방향 보정이 필요한 기체의 드라이버

[구동 패치](../scripts/rpi/turtlebot3_node-2.3.6-reverse-front.patch)의 대상은 ROS Humble [turtlebot3_node 2.3.6 소스](https://github.com/ros2-gbp/turtlebot3-release/tree/82688eac151ff41831e24a36ccb928480c06e3ab)다. 이 기체에서는 기존 양의 선속도에 대해 후진하는 현상을 실측했다. 동일한 현상을 확인한 기체에만 사용한다. 기본값은 꺼져 있다. 활성화하면 `linear.x`의 부호를 바꾸고 `angular.z`를 유지한다. 관절과 엔코더의 좌우를 교환하고 두 부호를 반전해 전후 변위와 회전 방향을 맞춘다. 상위 명령과 주행계에 부호 보정을 또 적용하지 않는다.

별도 빌드 폴더에 위 버전을 `src/turtlebot3_node`로 준비하고, `PROJECT`는 이 프로젝트 루트의 절대경로로 지정한다. 다음 명령은 실물과 통신하지 않는다.

```bash
git -C src/turtlebot3_node apply --check "$PROJECT/scripts/rpi/turtlebot3_node-2.3.6-reverse-front.patch"
git -C src/turtlebot3_node apply "$PROJECT/scripts/rpi/turtlebot3_node-2.3.6-reverse-front.patch"
python3 "$PROJECT/scripts/rpi/check_reverse_front.py"
colcon build --base-paths src/turtlebot3_node --packages-select turtlebot3_node --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

[기동 스크립트](../scripts/rpi/bringup_base.sh)는 프로젝트 루트에 `.tb3-front`가 있을 때만 이 설치를 사용한다. 해당 디렉터리에 빌드한 패키지의 설치 prefix 내용과 기체용 `burger.yaml` 전체가 필요하다. 이 파일의 기존 노드별 `ros__parameters` 아래 `wheels`에 `reverse_front: true`를 추가한다. 기체별 파일은 Git으로 배포하지 않는다. `TURTLEBOT3_MODEL=burger LDS_MODEL=LDS-01 bash scripts/rpi/bringup_base.sh --check`는 설치돼 있는 오버레이의 형식만 확인한다. 오버레이가 없어도 검사는 성공한다. 실제 사용 여부는 기동 로그의 `wheels.reverse_front=true`로 확인한다.

## 원복과 제한

패치로 변경한 좌표는 `git apply --reverse --check scripts/rpi/front-drive-calibration.patch`로 확인하고 `git apply --reverse scripts/rpi/front-drive-calibration.patch`로 되돌린 뒤 다시 빌드한다. 기구 전방을 원복할 때는 드라이버 오버레이와 카메라 보정도 같은 기준으로 맞춘다. 라이다 수신 공백과 실물 복귀 검증 상황은 [통합 기록](INTEGRATION.md)에 있다.
