# 교통규칙 인식 테스트

`traffic_rules_test`는 가로형 차량 신호등과 제한속도 30·50 km/h 표지판을 사진과 녹화 영상에서 검출하는 폴더다. 두 테스트는 같은 Docker 이미지에서 실행한다.

## Docker 이름

| 구분 | 이름 |
|---|---|
| Compose 프로젝트 | `taxi-traffic-rules` |
| Compose 서비스 | **`traffic-rules`** |
| 빌드 이미지 | `taxi-traffic-rules-traffic-rules:latest` |
| 테스트 명령 | `traffic-lights` 신호등 / `speed-signs` 표지판 |

`docker compose run --rm traffic-rules`의 `traffic-rules`는 서비스 이름이다. 실행할 때 임시 컨테이너가 만들어지고, 종료하면 컨테이너가 삭제된다. 신호등·표지판 검출 결과는 Ubuntu의 `results/` 폴더에 저장된다.

빌드 환경은 `python:3.12-slim`, CPU용 PyTorch 2.15.0·TorchVision 0.29.2, Ultralytics 8.4.216이다.

## Docker별 모델 이름

| ID | Docker 역할 | 인식 기능 | 모델 이름과 가중치 |
|---|---|---|---|
| 1 | 주행인식 | 차선·횡단보도·차량 | 이 프로젝트 폴더 기준 미확정 |
| 2 | 교통규칙 `traffic-rules` | 차량용 신호등 위치 검출 | **YOLO11n** · `yolo11n.pt` |
| 2 | 교통규칙 `traffic-rules` | 차량용 신호등 상태 분류 | **AI Hub 188 MobileNetV2** · `aihub188_mobilenetv2.ckpt` |
| 2 | 교통규칙 `traffic-rules` | 제한속도 30·50 km/h 표지판 검출 | **YOLOv8s** · `yolov8s-best.pt` |
| 3 | 진행방향 | 바닥 화살표 | 이 프로젝트 폴더 기준 미확정 |

`traffic-lights`는 신호등 위치 검출과 상태 분류를 순서대로 실행한다. `speed-signs`는 같은 `traffic-rules` 서비스에서 표지판 모델을 실행한다.

## 폴더 구조

| 위치 | 역할 |
|---|---|
| `compose.yaml`, `Dockerfile`, `entrypoint.sh` | 모델·입출력 폴더 연결, 실행 환경 빌드, 테스트 명령 선택 |
| `traffic_lights/models/` | 신호등 모델 가중치 |
| `speed_signs/models/` | 속도제한 표지판 모델 가중치 |
| 두 테스트의 `images/`, `videos/` | 테스트할 원본 사진과 영상 |
| 두 테스트의 `results/` | 검출 박스를 그린 사진과 영상 |
| 두 테스트의 `results/fhd_stable/` | 기존 1080p·0.5배속 최종 영상 `*_final.mp4` |
| 두 테스트의 `SOURCES.md` | 사용한 모델, 사진, 영상 출처 |
| `aihub188/trafficlight/` | AI Hub 188 원본 모델 패키지와 신호 상태 분류용 샘플 |

`predict_traffic_lights.py`와 `predict_speed_sign.py`가 각 테스트를 실행한다. `annotated_video.py`는 결과 MP4를 저장하고, `stabilized_video.py`는 녹화 영상의 박스 끊김을 보정한다.

## 실행 방법

```bash
cd /home/sesac/dev_ws/Taxi_Project/traffic_rules_test
```

이미지가 없거나 `Dockerfile` 또는 실행 코드를 수정했다면 `docker compose build traffic-rules`로 빌드한다.

### 사진 테스트

각 명령은 해당 테스트의 `images/`에 있는 사진을 처리한다. 아래 예시는 결과를 각 `results/local_test/`에 저장한다.

```bash
docker compose run --rm traffic-rules traffic-lights \
  --output /outputs/traffic_lights/local_test

docker compose run --rm traffic-rules speed-signs \
  --output /outputs/speed_signs/local_test
```

`docker compose run --rm traffic-rules`만 실행하면 AI Hub 샘플 한 장의 신호 상태와 신뢰도를 터미널에 출력한다.

### 영상 테스트

아래 명령은 프로젝트에 있는 Full HD 샘플을 실행한다. 새 영상을 시험하려면 해당 테스트의 `videos/`에 MP4를 넣고 `--source`의 파일명을 바꾼다. 명령의 `/inputs/`와 `/outputs/`는 Docker 안에서 보이는 경로다. Compose가 Ubuntu의 입력 폴더와 결과 폴더를 여기에 연결한다.

```bash
docker compose run --rm traffic-rules traffic-lights \
  --source /inputs/traffic_light_videos/dashcam_fhd_kr_lights.mp4 \
  --output /outputs/traffic_lights/local_test

for speed in 30 50
do
  docker compose run --rm traffic-rules speed-signs \
    --source "/inputs/speed_sign_videos/dashcam_fhd_stable_speed_${speed}.mp4" \
    --imgsz 1280 --output /outputs/speed_signs/local_test
done
```

영상 결과는 `*_detected.mp4`로 저장된다. 같은 명령에 `--stabilize`를 붙이면 `*_stabilized.mp4`가 생성된다. 이 녹화 영상 검토용 옵션은 위치가 겹치고 같은 라벨이 최소 3프레임에서 확인된 박스를 표시한다. 앞뒤 검출 사이의 누락은 최대 2프레임까지 보간하고 `*`를 붙인다. 기존 `*_final.mp4`의 0.5배속은 검출 결과를 저장한 뒤 재생 속도에 적용한 것이다.
