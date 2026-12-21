# Pinky 카메라·주행 실험

| 경로 | 역할 |
| --- | --- |
| [ros2](ros2/README.md) | 기존 ROS 2 카메라 송수신 실험과 독립 Compose |
| [udp](udp/README.md) | UDP 관측값을 사용하는 속도 상한·빨간 바닥·텔레옵 실험과 수신 기록 |
| [UDP 실차 통합 서버](../../Server/AMOAIServer/udp/README.md) | Pinky JPEG 수신, 실제 Vision 세 곳에 HTTP 요청, 주행 노트북으로 결과 전달 |

실차 통합 배포는 저장소의 [주행용 Compose](../../docker/vision-driving.compose.yaml)를 사용한다.
