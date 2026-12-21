# 핑키프로 모형 신호등 인식

핑키프로 카메라 영상에서 YOLO11n으로 차량용·보행자용 신호등 박스를 찾고, OpenCV로 램프 위치의 밝기와 밝기 차를 비교해 점등 상태를 표시한다.

## 실행

Ubuntu 24.04 데스크톱에서 `traffic_lights` 폴더를 열고 아래 명령을 실행한다. 최초 환경 설치는 인터넷에 연결된 상태에서 진행한다. `setup.sh`는 Python 3.12로 폴더 안에 `.venv`를 만들고 CPU용 PyTorch와 실행 패키지를 설치한다. Python 가상환경 모듈이나 SSH 클라이언트가 없으면 `sudo apt install python3.12-venv openssh-client`로 추가한다.

```bash
# checkpoints/에 아래 표의 V2 모델을 먼저 놓는다.
bash setup.sh
bash run.sh
```

`run.sh`는 checkpoints/의 V2 검출 모델과 OpenCV 점등 판정을 사용한다. 기본 주소 `pinky@192.168.4.1`은 핑키프로 자체 Wi-Fi에 연결할 때 사용한다. 실시간 모드에는 SSH 클라이언트, 로봇에 접속할 수 있는 계정, 로봇의 `rpicam-vid`가 필요하다. 창에서 `Q`를 눌러 종료한다.

같은 공유기로 연결한 경우 `로봇_IP`를 핑키프로의 현재 `wlan0` 주소로 바꾼다.

```bash
bash run.sh --host pinky@로봇_IP
```

OpenCV와 별도 YOLO 점등 상태 분류기의 결과를 같은 화면에서 비교하려면 `bash run.sh --compare`를 실행한다. 호스트가 다르면 `--compare` 뒤에 `--host`를 지정한다.

카메라 없이 저장된 전체 프레임을 확인하려면 다음 명령을 실행한다.

```bash
bash run.sh --image frame.jpg --output annotated.jpg
```

## 폴더 구조

| 파일 또는 폴더 | 내용 |
| --- | --- |
| `setup.sh`, `run.sh` | 최초 설치와 실행을 담당한다. |
| `live_compare.py` | 실시간 영상 또는 저장 이미지에서 신호등 검출과 점등 상태 표시를 실행한다. |
| `compare.py`, `results/summary.json` | OpenCV 판정 규칙과 임곗값, 기존 점등 상태 비교 실험 결과를 담는다. |
| `pinky_camera.py`, `models/` | SSH 영상 수신, 프레임 처리, 데이터 수집과 160×160 크롭을 담당한다. |
| `checkpoints/v2-best-epoch-010.pt` | 차량용과 보행자용 신호등을 모두 검출하는 V2 모델이다. |
| `checkpoints/v1-detector.pt` | V2 학습을 시작하는 데 사용한 V1 검출 모델이다. |
| `checkpoints/selected_best.pt` | `--compare`에서 쓰는 별도 YOLO 점등 상태 분류기다. |
| `training/` | 검출·상태 분류 학습 코드, 데이터 설정, 에폭별 지표를 담는다. |

## 학습과 평가

V2 검출의 데이터 분할은 학습 12,093장, 검증 1,233장, 시험 1,233장이다. V1 가중치에서 시작했고, 학습 세트에는 추가 이미지·라벨 2,227쌍을 넣었다. 라벨 ID는 `0`이 보행자용, `1`이 차량용이다. 시연에 사용한 V2 체크포인트의 내부 기록은 10번째 에폭이며, 이때 검증 mAP50은 100.00%, mAP50–95는 93.04%였다.

검출 모델을 다시 학습하려면 YOLO 형식 데이터셋을 준비하고 해당 `data.yaml`의 `path`를 데이터셋 위치로 바꾼다. 학습용 가상환경을 활성화한 뒤 아래 명령을 사용한다. V2 스크립트는 checkpoints/에 별도로 배치한 V1 가중치를 기본으로 사용한다. V2의 `args.yaml`은 기존 재개 학습의 설정 기록이다.

```bash
bash training/train_v1.sh training/detector-v1/data.yaml
bash training/train_v2.sh training/detector-v2/data.yaml
```

V1과 같은 GPU 학습을 하려면 CUDA용 PyTorch가 설치된 환경을 사용한다. CPU로 V1을 학습하려면 `PINKY_DEVICE=cpu`를 명령 앞에 붙인다.

기존 YOLO 점등 상태 비교 실험의 기록은 `training/state/`에 보관한다. 같은 실험을 다시 실행하려면 크롭 데이터를 준비하고 `python compare.py --output runs/state-comparison`을 사용한다. 상태 분류 모델을 재학습하려면 `training/train_state.py`에 필요한 CUDA 환경, `checkpoints/yolo11n-cls.pt` 초기 가중치, `models/pinky_signal_state_dataset/data/classify/`의 분할 데이터와 `split_manifest.csv`를 준비한다.

시험용 신호등 크롭 2,730장의 점등 상태 정확도는 OpenCV 99.01%, 별도 YOLO 분류기의 Top-1 99.52%였다. 전체 프레임의 박스 검출과 상태 판정을 합친 성능은 별도로 측정한다. 이 폴더의 실행 확인에는 저장된 카메라 프레임을 사용했다.

가중치는 별도 배포한다. 실시간 기본 실행에는 V2 한 개, 점등 분류 비교에는 selected_best.pt, V2 학습에는 V1 체크포인트가 필요하다.
