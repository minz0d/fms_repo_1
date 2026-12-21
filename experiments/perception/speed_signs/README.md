# 핑키프로 30·50 km/h 표지판 인식

핑키프로 카메라에서 영상을 받아 YOLOv8s로 제한속도 **30 km/h와 50 km/h** 표지판을 검출한다. 화면에 표지판 위치, 속도, 신뢰도를 표시한다. 한 프레임에 30과 50이 함께 검출되면 신뢰도가 가장 높은 박스 하나를 실시간 화면, 로그, 저장 이미지에 표시한다.

## 처음 설치

Ubuntu 24.04 데스크톱에서 `run.sh`가 있는 폴더를 연다. 처음 설치는 인터넷에 연결된 상태에서 진행한다. Python 가상환경, SSH 클라이언트, `curl`이 없으면 `sudo apt install python3.12-venv openssh-client curl libgl1`로 설치한다.

```bash
bash setup.sh
```

설치 스크립트는 폴더 안에 `.venv`를 만들고 CPU용 PyTorch와 필요한 패키지를 설치한다. 원본 저장소에서 `yolov8s-best.pt`를 내려받은 뒤, 테스트한 파일과 SHA-256이 일치하면 `models/`에 저장한다. 파일을 이미 갖고 있다면 `bash setup.sh /path/to/yolov8s-best.pt`로 그 파일을 사용할 수 있다.

## 카메라로 실행

Ubuntu PC를 핑키프로의 `pinky_****` Wi-Fi에 연결한다. 로봇에 SSH로 접속할 수 있어야 하고, 로봇에서 `rpicam-vid`를 실행할 수 있어야 한다.

```bash
bash run.sh --host pinky@192.168.4.1 --log-detections
```

암호를 요청하면 SSH 프롬프트에 입력한다. 같은 공유기를 거치는 경우 `--host`에 로봇의 현재 `wlan0` IP를 지정한다. 카메라 창에서 `Q` 또는 `Esc`를 누르면 종료된다.

기본 실행은 **카메라 1280×960, 모델 입력 1280, 신뢰도 임곗값 0.85, CPU**를 사용한다. 화면에서 작게 보였던 50 표지판은 640×480 테스트에서 놓친 경우가 있었다.

## 저장 이미지로 실행

```bash
bash run.sh --image frame.jpg --output annotated.jpg
```

## 파일과 모델 출처

- `live_speed_sign.py`는 추론과 화면 표시를 담당한다.
- `pinky_camera.py`는 핑키프로에서 SSH로 JPEG 스트림을 받는다.
- `requirements.txt`, `setup.sh`, `run.sh`는 설치와 실행에 사용한다.

사용 모델은 Hanzla Aslam의 YOLOv8s 체크포인트다. 원본 프로젝트 README에는 MIT가, 체크포인트 메타데이터에는 Ultralytics AGPL-3.0이 표시돼 있다. 이 폴더는 설치 시 원본에서 가중치를 받는다. [원본 프로젝트와 가중치](https://github.com/HanzlaAslam/road-sign-detection-yolo/blob/main/yolov8s-best.pt)
