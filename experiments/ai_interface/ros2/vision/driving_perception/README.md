# Vision 1 — V4 차선 인식

`server.py`는 AI Interface에서 받은 HTTP 이미지를 디코딩해, Docker 이미지에 포함된 V4 차선 인식 노드에 전달한다. 노드는 주행 제어 없이 차선만 계산한다. HTTP 응답의 `lane`에 유효 여부, 실패 사유, 차선 폭, 좌우 경계와 중심선 좌표를 담는다. 좌표 단위는 미터이며 기준 좌표계는 `coordinate_frame`에 표시한다.

## Docker 이미지 준비

최초 한 번, 받은 이미지 백업 파일을 Docker에 불러온다. 파일을 프로젝트에 복사할 필요는 없다.

```bash
docker load -i /home/sesac/Desktop/amode-lane-v4_jazzy-cpu_linux-amd64.tar.gz
```

이 폴더를 포함하는 UDP 또는 ROS 2 실행 폴더에서 기존 `bash run.sh ...` 명령을 사용하면 Compose가 Vision 1의 HTTP 서버 이미지를 빌드한다. Vision 2와 3은 기존 수신 확인 서비스를 사용한다.

## 카메라 보정

실제 Pinky 카메라 보정 파일을 `calibration/<차량 ID>.yaml`에 넣는다. 예를 들어 `--robot-id pinky_de7b`라면 `calibration/pinky_de7b.yaml`이다. 보정 파일을 다른 디렉터리에 관리하는 경우 실행 전에 `AMO_LANE_CALIBRATION_DIR`에 해당 디렉터리 경로를 지정할 수 있다.

보정 파일은 V4의 `geometry_status`, `calibration_id`, `camera_matrix`, `optical_to_base`, `distortion_coefficients`, `image_size` 키를 사용한다. 실제 카메라는 실측 보정과 실제 송신 해상도 및 방향을 맞춘다. 파일이 없으면 `lane.valid: false`와 `CALIBRATION_REQUIRED`를 반환한다. 보정 파일을 교체했다면 Vision 1 컨테이너를 재시작한다.

## 결과 확인

해당 실행 폴더에서 `docker compose logs -f --tail 20 ai-interface`로 확인한다. `Lane result … valid=True … center_points=…`는 Vision 1이 유효한 결과를 반환했음을 뜻한다. `HTTP Vision results … 1:OK`는 HTTP 응답을 정상적으로 받았음을 뜻하며, 차선의 유효 여부는 `Lane result`로 판단한다.

기본 포트로 실행 중이라면 저장한 JPEG 한 장으로 Vision 1의 JSON 응답을 직접 볼 수 있다. 사진 경로와 차량 ID를 실제 값으로 바꿔 실행한다.

```bash
curl -fsS http://127.0.0.1:18101/infer \
  -H 'Content-Type: image/jpeg' \
  -H "X-Frame-Id: $(python3 -c 'import uuid; print(uuid.uuid4().hex)')" \
  -H 'X-Vision-Id: 1' -H 'X-Robot-Id: pinky_de7b' \
  --data-binary @/path/to/photo.jpg | python3 -m json.tool
```
