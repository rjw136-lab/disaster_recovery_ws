# TurtleBot3 재난 탐사와 자율 복귀

TurtleBot3로 재난 현장을 원격 탐사하는 ROS 2 프로젝트다. 웹에서 로봇을 조종하고 실시간 영상과 3D 지도, 이동 경로를 확인할 수 있다.

통신이 끊기면 로봇은 탐사 중에 기록한 경로와 라이다 스캔으로 위치를 추정해 출발점으로 복귀를 시도한다. 카메라로 라이다 높이보다 낮은 장애물도 감지해 우회 경로를 찾는다.

[운용 지침](docs/OPERATION_GUIDE.md) · [전륜 설정](docs/FRONT_DRIVE.md) · [복귀 시험](docs/LOW_BOX.md) · [연구 내용](RESEARCH.md) · [실험 기록](README_DETAILED.md)
