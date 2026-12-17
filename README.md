# AMoDE · 자율주행 관제 시스템

**final_driving · [G3 c2.27z26_signal](g3_drive/)** · [팀원 설치 및 실행 안내](g3_drive/TEAM_SETUP.md) · [신호등 및 통신 진단](g3_drive/README.md)

전방 장애물 자동 정지가 꺼진 모형 트랙 전용 설정입니다. 가드와 주행기는 같은 z26 폴더에서 실행하세요. V2 모델 설치 방법은 팀원 안내에 있습니다.

이 저장소는 SW Architecture 개발용 도면을 기준으로 구성했습니다. 검증한 구성 요소를 `dev`에서 통합하고, 팀이 승인한 버전을 `main`에 반영합니다.
재구성 전 실행 코드와 당시 문서는 [보존 태그](https://github.com/sesac-robotics/fms_repo_1/tree/archive/pre-reconstruction)에서 확인할 수 있습니다.

## Git 작업 순서

1. 최신 `dev`에서 개인 작업 브랜치(`feature/*`)를 만듭니다. 기존 브랜치에서 진행 중인 작업은 그대로 이어갈 수 있습니다.
2. 변경한 기능을 로컬에서 테스트하고 작업 브랜치에만 커밋과 푸시를 합니다.
3. `dev`를 대상으로 PR을 열고 변경 내용, 테스트 결과와 확인하지 못한 항목을 적습니다. 팀원이 코드를 검토하고 필요한 테스트를 직접 실행한 뒤 `dev`에 병합합니다.
4. 팀이 통합 결과와 필요한 실물 시험 결과를 확인하고 배포를 승인하면 Git 담당자가 `dev` → `main` PR을 병합합니다. `main`에 직접 푸시하지 않습니다.

기존 브랜치의 코드를 옮길 때는 출처 커밋을 기록하고 검증한 코드와 관련 계약, 테스트만 새 경로로 옮깁니다.
[로컬 검사 명령](docs/checks.md)은 개발자와 AI 도구가 필요에 따라 직접 실행할 수 있습니다.

## 구성 요소

관제와 관리는 PyQt6 앱 하나로 통합합니다. 고객 화면은 Android 앱에서 제공합니다.
Main Control과 Web Service는 Python을 사용합니다. 실제 차량 구동은 기본적으로 비활성입니다.

| 구분 | 구성 요소 | 위치 |
| --- | --- | --- |
| UI | [AMO Admin](UI/MainControllerPC/AMOAdmin/README.md) | `UI/MainControllerPC/AMOAdmin` |
| UI | [고객 앱](UI/UserMobile/AndroidApp/README.md) | `UI/UserMobile/AndroidApp` |
| Service | [Main Control](Service/AMOMainServer/AmoMainControlService/README.md) | `Service/AMOMainServer/AmoMainControlService` |
| Service | [Amo DB](Service/AMOMainServer/AmoDB/README.md) | `Service/AMOMainServer/AmoDB` |
| Service | [Web Service](Service/WebServer/AmoWebService/README.md) | `Service/WebServer/AmoWebService` |
| Service | [AI Interface](Service/AMOAIServer/AMOAIInterface/README.md) | `Service/AMOAIServer/AMOAIInterface` |
| Service | [Vision](Service/AMOAIServer/Vision/README.md) | `Service/AMOAIServer/Vision` |
| Equipment | [Camera Streamer](Equipment/AMOVehicle/AmoControlBoard/CameraStreamer/README.md) | `Equipment/AMOVehicle/AmoControlBoard/CameraStreamer` |
| Equipment | [Driving Controller](Equipment/AMOVehicle/AmoControlBoard/DrivingController/README.md) | `Equipment/AMOVehicle/AmoControlBoard/DrivingController` |
| Equipment | [Depot Controller](Equipment/AMODepot/DepotServer/DepotController/README.md) | `Equipment/AMODepot/DepotServer/DepotController` |
| Equipment | [Parking Controller](Equipment/AMODepot/ParkingStationKit/ParkingControlBoard/ParkingController/README.md) | `Equipment/AMODepot/ParkingStationKit/ParkingControlBoard/ParkingController` |
| Equipment | [Charging Controller](Equipment/AMODepot/ChargingStationKit/ChargingControlBoard/ChargingController/README.md) | `Equipment/AMODepot/ChargingStationKit/ChargingControlBoard/ChargingController` |
| Equipment | [LED Controller](Equipment/SignalKit/SignalController/LEDController/README.md) | `Equipment/SignalKit/SignalController/LEDController` |
| interfaces | [ROS 2 공용 인터페이스](interfaces/amo_msgs/README.md) | `interfaces/amo_msgs` |
| interfaces | [TCP 계약](interfaces/tcp/README.md) | `interfaces/tcp` |
| interfaces | [HTTP 계약](interfaces/http/README.md) | `interfaces/http` |
| maps | [공유 지도](maps/README.md) | `maps` |
| docker | [배포 환경](docker/README.md) | `docker` |
| tests | [통합 검증](tests/integration/README.md) | `tests/integration` |

## 작업 기준

[개발 및 검증 규칙](AGENTS.md) · [아키텍처와 연동 쟁점](docs/architecture.md) · [브랜치 작업 절차](docs/workflow.md)
