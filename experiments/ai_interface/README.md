# AMO AI Interface

Pinky 카메라의 JPEG를 노트북에서 받고, 주행 인식, 교통규칙, 진행 방향 Vision에 HTTP로 전달한다.

| 방식 | Pinky에서 AI Interface까지 | 문서 |
| --- | --- | --- |
| 직접 UDP | JPEG를 UDP 조각으로 보내고, AI Interface에서 재조립 | [UDP 실행 방법](udp/README.md) |
| ROS 2 | Pinky별 `CompressedImage` 토픽으로 JPEG 송수신 | [ROS 2 실행 방법](ros2/README.md) |

각 폴더에 자체 Compose 설정과 실행 파일이 있다. 사용할 폴더 하나만 복사해 실행할 수 있다. 폴더 내부 구성은 다음과 같다.

- `pinky/`는 카메라 캡처 및 이미지 송신 코드
- `server/`는 AI Interface 수신 및 Vision 전달 코드
- `common/`은 해당 방식에서 쓰는 이미지 형식, 미리보기 등
- `vision/`은 실제 V4 차선 인식과 테스트용 Vision 2, 3 HTTP 서비스

두 방식 모두 기본 5 FPS, 640×480, 180도 보정을 사용하며 차량별 최신 대기 사진 한 장을 유지한다. 기본 포트가 겹치므로 한 방식의 폴더에서 `docker compose down`을 실행한 뒤 다른 방식을 시작한다. 기존 `amo-ai-test`가 실행 중이라면 그 폴더에서도 같은 포트를 사용하는 컨테이너를 먼저 종료한다.

Vision 1은 V4 차선 결과를 반환한다. 차량별 카메라 보정 파일이 필요하다. 설치와 결과 확인 방법은 [Vision 1 문서](udp/vision/driving_perception/README.md)를 참고한다. Vision 2와 3은 JPEG 수신을 확인한다.
