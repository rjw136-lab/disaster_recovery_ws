# MATLAB에서 ROS 2 연구 데이터 수신

기본 사용 범위는 **이미 발행 중인 센서 토픽을 짧게 실시간으로 수신해 MATLAB에서 검산하는 작업**이다. 발행자, 로봇, 시뮬레이터를 켜거나 재부팅하지 않는다. 제어 명령을 발행하지 않는다. ROS 2 자체의 노드 발견과 파라미터 등 관리 트래픽은 발생한다.

## 실행

Linux에서 MATLAB과 ROS Toolbox를 준비하고 현재 실험의 도메인 번호를 확인한다. 아래 88은 격리된 예시다. 다른 연구의 도메인을 임의로 재사용하지 않는다. 로컬 송신자는 같은 네트워크 네임스페이스를 사용해야 한다. Docker에서 시험한 모드는 host다.

```bash
# /odom과 /scan을 동시에 15초간 수신
matlab-dds 88 15

# 다른 실험의 토픽 이름과 형식을 쌍으로 지정
matlab-dds 88 15 /imu sensor_msgs/Imu /odom nav_msgs/Odometry

# 원격 송신자의 Tailscale IPv4 주소를 연결할 때 사용
matlab-dds "$ROS_DOMAIN_ID" 15 --peer "$ROBOT_IP" /scan sensor_msgs/LaserScan
```

서버에서는 사용자 PATH의 `matlab-dds`를 사용한다. 다른 체크아웃에서는 이 문서와 같은 폴더의 `./matlab-dds`를 사용한다. 셸 도구는 새 MATLAB 배치 프로세스를 쓴다. MATLAB MCP나 기존 MATLAB에서 실행할 때는 이 폴더를 현재 디렉터리로 지정한 뒤 아래처럼 호출한다.

```matlab
folder = capture_ros2_dds(88,15,["/odom","nav_msgs/Odometry";"/scan","sensor_msgs/LaserScan"]);
s = load(fullfile(folder,"capture.mat"));
disp(s.meta.topics)
disp(s.count)
m = s.messages{1}{1};
t_ns = int64(m.header.stamp.sec)*int64(1000000000)+int64(m.header.stamp.nanosec);
```

원격일 때는 네 번째 인수로 피어 주소를 전달한다. 기본 토픽 두 개를 그대로 쓸 때 세 번째 인수는 `[]`이다. 연결은 기본적으로 `lo`에 한정한다. 원격 프로필은 `tailscale0`에서 지정 피어를 대상으로 발견을 시작한다. 송신자도 대응하는 인터페이스·도메인·피어 구성을 사용해야 한다. 호스트의 임시 프로필이 로봇 쪽 설정을 변경하지 않는다. 시험할 장치가 사용 중이면 재부팅하거나 기존 노드를 종료하지 않는다.

### 같은 서버에서 송신할 때

Humble 송신자에서 Fast DDS와 `ROS_LOCALHOST_ONLY=1`을 사용한 재생 시험은 이 관측기로 수신됐다. Cyclone DDS 0.10.5에서 XML로 `lo`를 지정하면 `ROS_LOCALHOST_ONLY=1`까지 지정했을 때 송신 노드가 중복 인터페이스 오류로 시작하지 못했다. 이 경우 아래 예의 원격 프로필에서 인터페이스를 `lo`, 피어를 `127.0.0.1`로 바꾸고 해당 송신 프로세스에서만 `ROS_LOCALHOST_ONLY=0`으로 설정한다. 로컬 통신 범위는 XML이 제한한다.

시험한 추가 예시는 `std_msgs/Float64`와 `geometry_msgs/PointStamped`를 함께 구독하는 경우다. 토픽 둘 중 하나가 발행되지 않으면 수신한 쪽의 원자료와 진단 파일을 남기고 오류로 종료한다.

### 원격 실험의 송신자 설정

실기 검증에서는 Pi의 평소 설정을 유지하고 시험 프로세스에만 아래와 같은 임시 Cyclone DDS 프로필을 지정했다. 같은 도메인에서 송신자는 서버의 주소를, 서버의 `--peer`는 송신자의 주소를 썼다. 다른 대상을 가리키는 기본 프로필이나 이미 실행 중인 노드에 자동으로 반영되지 않는다. SSH가 연결돼도 DDS 전달은 따로 확인해야 한다.

```xml
<CycloneDDS><Domain Id="any">
  <General>
    <Interfaces><NetworkInterface name="tailscale0"/></Interfaces>
    <AllowMulticast>false</AllowMulticast>
  </General>
  <Discovery>
    <ParticipantIndex>auto</ParticipantIndex>
    <MaxAutoParticipantIndex>32</MaxAutoParticipantIndex>
    <Peers><Peer address="SERVER_TAILSCALE_IP"/></Peers>
  </Discovery>
</Domain></CycloneDDS>
```

`SERVER_TAILSCALE_IP`는 실험 서버의 실제 Tailscale IPv4 주소로 바꾼다. 별도 실험에서 송신자를 시작할 권한이 있을 때만 송신자 프로세스에 같은 `ROS_DOMAIN_ID`, `ROS_LOCALHOST_ONLY=0`, `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `CYCLONEDDS_URI=file:///실제/절대경로/robot.xml`을 전달한다. 상시 설정을 덮어쓰지 않는다. 이 구성의 실기 검증은 정지한 Burger의 `/odom`, `/scan`, `/imu`에 한정한다.

송신 장치 안의 별도 수신기도 동시에 검증할 때는 해당 장치의 Tailscale 주소를 같은 `<Peers>` 안의 두 번째 `<Peer>`로 추가할 수 있다. 자기 주소를 추가한 시험에서는 양쪽 수신기가 첫 발행 전에 연결됐다. 설정만으로 연결 시점이 보장되지는 않는다.

## 단절 중 센서 기록을 복구할 때

[실기 시작 프로필](../../../src/disaster_recovery/launch/robot_onboard_real.launch.py)의 기본값은 `enable_dds_history:=true`다. 평소처럼 실기 프로필을 시작하면 독립된 [기록 노드](../../../src/disaster_recovery/disaster_recovery/dds_history.py)가 한 개 실행된다. 끄려면 해당 프로필의 인수를 `enable_dds_history:=false`로 지정한다. 이미 실행 중인 프로세스에는 적용되지 않는다. 기록기만 필요한 다른 실험에서는 송신 장치에서 환경을 불러온 뒤 `ros2 run disaster_recovery dds_history`로 단독 실행할 수 있다. 도메인당 기록기는 하나만 사용한다.

기록기는 `/odom`, `/scan`, `/imu`의 원본 CDR 바이트를 수신한다. 구동 명령도 과거 센서값도 원래 토픽으로 발행하지 않는다. 별도 토픽 `/_matlab_dds/v1/pages`와 `/_matlab_dds/v1/status`에만 이력과 마지막 처리 순번을 보낸다. 두 토픽은 `std_msgs/String`, reliable, transient local이며 보관 깊이는 각각 256묶음과 상태 1건이다. 각 묶음은 최대 32건, 원문 합계 40,960바이트다. 남아 있는 표본은 0.5초 타이머에서 묶는다. 초기 연결 전과 종료 직전 미처리분은 들어가지 않을 수 있다.

원격 `--peer` 사용 시에는 해당 이력도 자동 구독한다. 재접속하면 송신자가 보관 중인 묶음이 전달된다. 로컬에서는 `--history`로 켠다. 실시간 구독 토픽을 하나만 지정해도 기록기 이력은 세 센서 전체다. 이력을 원하지 않으면 `--live-only`를 사용한다.

```bash
# 이력 수신과 처음부터의 연속성을 모두 요구한다.
matlab-dds "$ROS_DOMAIN_ID" 30 --peer "$ROBOT_IP" --history

# 수신기를 새로 시작할 때 직전에 저장한 같은 세션의 history.mat을 합친다.
matlab-dds "$ROS_DOMAIN_ID" 30 --peer "$ROBOT_IP" --resume "$PREVIOUS/history.mat"
```

`history_packets.mat`은 수신한 원문과 콜백 시각을 보관한다. `history.mat`은 세션별 순번으로 정렬한 표본이다. 동일 순번·동일 내용의 중복만 제거한다. 다른 세션이나 충돌하는 중복은 합치지 않는다. 다시 연결할 때는 보관분이 재전송될 시간을 두고 수집한다. 실시간 수신이 0건이어도 먼저 저장된 이력은 확인할 수 있다.

```matlab
q = load(fullfile(folder,"history.mat"));
disp(q.history.complete)
disp(q.history.missing)    % 누락 순번의 양 끝을 포함하는 구간
disp(q.history.errors)
[scans,seq] = read_dds_history(q.history,"/scan");
```

`history.complete`는 기록기 세션의 1번부터 관측된 마지막 처리 순번 `through`까지의 판정이다. 원 발행 건수와의 일치는 별도 검사한다. 기록 노드가 받기 전의 유실, 송신기 종료·재부팅, 보관량 초과 및 단일 표본 크기 초과는 자동 복구할 수 없다. `--history`와 `--resume`에서는 누락 시 오류로 종료한다. 자동 모드에서는 이력이 없으면 실시간 자료만 남기고 불완전한 이력에는 경고한다. 장시간 시험은 원본 기록을 병행한다. 이력을 이용해 실시간 응답이나 당시 제어 입력을 소급 판정하지 않는다.

## 판정과 기록

- MATLAB은 토픽별 누적 건수와 마지막 콜백 후 경과 시간을 매초 출력한다. 결과는 `~/ws/runs/matlab_dds/YYYYMMDD_HHMMSS/`에 저장한다. 같은 시각의 폴더가 이미 있으면 덮어쓰지 않는다.
- `capture.mat`에 `meta.topics` 순서대로 원본 메시지 셀 배열 `messages`, 로컬 단조 시계 기준 콜백 시각(초) `arrival`, 건수 `count`, 버전·도메인·구독 설정·관측 시작과 끝 `meta`가 들어 있다. `observer.xml`은 해당 수신기의 프로필이다. 원격 주소가 들어가는 경우 공개 전에 확인한다.
- `counts.csv`는 건수, 연속 콜백 간 최대 간격(ms), 관측 종료 시 마지막 수신 후 경과(ms)를 기록한다. 간격이 정의되지 않는 칸은 NaN이다. 하나라도 0건이면 자료를 남기고 오류로 종료한다. 1건 이상은 수신 사실만 뜻한다. 지속 수신·손실·중복·순서·발행자 수·처리 기한은 별도 판정한다.
- 기록은 메모리에 쌓인 뒤 종료 시 저장된다. 고용량 영상이나 장시간 무손실 녹화에는 별도 기록기를 병행한다. 시뮬레이션 시계와 호스트 시각을 직접 빼지 않는다. 지연 검증에는 동기화된 시계가 필요하다. 기존 원자료·고정 실험·CSV·MAT·rosbag 및 오프라인 재검산 경로를 보존한다.

## 누락과 100 ms 주기를 검증할 때

1. 첫 건부터 확인해야 하면 발행 측에서 구독자 연결과 메시지 형식·QoS를 확인한 뒤 측정용 발행을 시작한다. 이미 발행 중이면 관측 범위를 명시한다. MATLAB 노드명이 가려질 수 있어 노드명만으로 연결을 판정하지 않는다. 원격 피어를 명시한 송신자에 같은 장치의 독립 구독기도 붙는다면 두 경로를 모두 확인한다.
2. 송신자 단위의 순번과 시각, 고정된 시작·종료 경계, 독립 수신 기록을 보존한다. 송신자 한 명과 고유 헤더 시각을 확인한 뒤 건별 누락·중복·역순과 메시지 필드를 대조한다. 두 수신기의 공통 구간만 맞으면 구간 밖 누락과 동시 누락은 미검증이다. 재접속 후 누락분의 자동 복구를 가정하지 않는다.
3. 발행 시각과 수신 시각, 새 표본의 생성 간격, 제어기 예정 시각부터 완료까지의 응답, 연속 시작·완료 간격을 분리한다. 기동·정상·장애 구간에서 빠진 예정 주기와 초과를 각각 센다. 관측 최대값은 최악 실행시간의 증거가 아니다. 이 도구는 제어기의 실행 기한이나 주행 안전을 보장하지 않는다.

## 적용 한계

R2025b MATLAB 관측기의 실시간 구독에는 Cyclone DDS와 명시적 피어, best effort·volatile·깊이 100을 쓴다. Humble의 `rmw_dds_common/Gid`는 24바이트이고 이 MATLAB의 것은 16바이트다. 그래프 메시지 역직렬화 충돌을 피하기 위해 관측기에서만 `ros_discovery_info`를 제외한다. 노드 목록과 상대 이름 조회는 불완전할 수 있다. 발행자 확인은 Humble에서 `ros2 topic info -v`로 수행한다.

Humble의 형식 해시 메타데이터를 읽지 못했다는 MATLAB 경고가 남을 수 있다. 형식이 같다고 가정하지 않는다. 새 토픽·릴리스·장치에서는 양측 메시지와 중첩 형식의 정의, QoS를 확인하고 독립 Humble 구독 기록과 공통 시각 구간의 원본 필드를 비교한다. 표준 형식은 `패키지/메시지`로 전달한다. 사용자 정의 메시지는 MATLAB에 해당 형식을 먼저 등록해야 한다. 명시적 구독 시험은 그래프·서비스·액션·제어·폐루프 안전 검증을 포함하지 않는다.
