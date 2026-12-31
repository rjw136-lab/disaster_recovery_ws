# 관제 화면과 추론 서버의 C++ 전송 모듈

두 서비스에서 같은 C++17 소스를 쓴다. Linux, C++17 컴파일러, Python 개발 헤더, pybind11, Boost.Beast와 OpenSSL 개발 헤더 및 libcrypto가 필요하다. Python 인터프리터와 확장 모듈의 ABI가 같아야 한다. ROS와 추론 서버가 서로 다른 Python 버전을 쓰면 각각 빌드한다.

## WSL ROS 2 Humble

ROS 환경을 읽은 워크스페이스 루트에서 기존 colcon 빌드에 포함된 확장을 확인한다. 의존성이 빠져도 패키지 설치가 성공할 수 있으므로 가져오기까지 확인한다.

```bash
colcon build --packages-select disaster_recovery
source install/setup.bash
python3 -c 'from disaster_recovery._tb3_http import Server; print(Server)'
```

## V100

추론 서비스의 가상환경을 활성화하고 저장소 루트에서 실행한다. BOOST_INCLUDE는 boost/beast/http.hpp가 들어 있는 디렉터리의 기준 경로다. 아래 예시는 PyTorch에 포함된 pybind11 헤더를 쓴다. 운영 서버가 사용하는 확장 파일은 실행 중 덮어쓰지 않는다. 새 파일을 먼저 읽어 본 뒤 별도 배포 단계에서 교체한다.

```bash
set -eu
BOOST_INCLUDE=${BOOST_INCLUDE:-/usr/include}
PYBIND11_INCLUDE=${PYBIND11_INCLUDE:-$(python -c 'import torch, pathlib; print(pathlib.Path(torch.__file__).parent / "include")')}
PYTHON_INCLUDE=$(python -c 'import sysconfig; print(sysconfig.get_path("include"))')
SUFFIX=$(python -c 'import sysconfig; print(sysconfig.get_config_var("EXT_SUFFIX"))')
BUILD=$(mktemp -d)
g++ -O2 -std=c++17 -fPIC -fvisibility=hidden -shared -DBOOST_ERROR_CODE_HEADER_ONLY \
    -I"$BOOST_INCLUDE" -I"$PYBIND11_INCLUDE" -I"$PYTHON_INCLUDE" \
    src/disaster_recovery/native/tb3_http.cpp -pthread -lcrypto -o "$BUILD/_tb3_http$SUFFIX"
(cd "$BUILD" && python -c 'from _tb3_http import Server; print(Server)')
printf '%s\n' "$BUILD/_tb3_http$SUFFIX"
```

배포할 때 검증된 파일을 동일한 이름으로 scripts/server에 설치한다. 시작 로그에서 WSL은 `HUD: using native HTTP server`, V100은 `drive view: using native HTTP server`를 확인한다. 확장을 가져올 수 없으면 Python 경로를 사용한다. 서비스 재시작 전에는 지도와 사진, 궤적, 추론 장면의 보존 범위를 확인한다.
