# 바닥 화살표 인식 테스트

한국 도로 블랙박스에서 기존 YOLO11n과 새 YOLO11s를 사진으로 비교하고, 새 모델로 영상 6개를 추론했다. 사진 7장 중 비교 대상으로 고른 화살표 8개의 방향 일치는 **3개에서 5개**로 늘었다. 좌회전과 직진+좌회전의 방향 오분류가 남아 있어 모델을 주행 판단에 연결하기 전 추가 평가가 필요하다.

## 보정 재시험

좌회전 방향과 점선 오검출을 보정한 재시험은 [result2 결과와 실행 방법](result2/README.md)에 정리했다.

## 모델 조사

| 후보 | 확인 결과 |
| --- | --- |
| [CeyMo YOLO11s](https://github.com/VamshiKrishnaMacha/Intelligent-Road-Infrastructure-Assessment-Using-YOLO/blob/main/yolov11.pt) | 공개 가중치 18.3 MiB. 직진, 좌회전, 우회전, 직진+좌회전, 직진+우회전 클래스가 모두 들어 있다. 국내 사진과 영상에 적용했다. |
| [같은 저장소의 CeyMo YOLOv8](https://github.com/VamshiKrishnaMacha/Intelligent-Road-Infrastructure-Assessment-Using-YOLO/blob/main/yolov8.pt) | 6.0 MiB. 체크포인트의 라벨을 확인했으며 직진+우회전 클래스가 없다. |
| [AI Hub 654 도로 로드마크 인식을 위한 주행 영상 데이터](https://aihub.or.kr/aihubdata/data/view.do?dataSetSn=654) | 국내 주행 데이터와 DetectoRS 모델 다운로드 항목을 확인했다. 다운로드 요청이 HTML 오류 화면을 반환해 가중치 추론과 크기 확인은 보류했다. |
| [SeRM 연구 데이터](https://github.com/yiliu-coding/SeRMdataset) | 서울과 고양에서 수집한 데이터에 방향 화살표와 차선 라벨이 있다. 저자에게 데이터 다운로드를 요청하는 방식이다. |
| [기존 YOLO11n](https://github.com/SyedSarimAbbas/Road-Lane-Sign-Prediction/blob/main/Road_Lane_Detector.pt) | 공개 가중치 5.3 MiB. 동일 조건 사진 비교에 사용했다. |

새 모델은 저장소에서 공개한 학습 가중치를 그대로 사용했다. 바닥 화살표 5종의 박스만 출력하고 신뢰도가 0.25 미만인 박스를 표시하지 않았다. 입력 크기는 640이며, 사진과 영상 결과는 원본 해상도로 저장했다.

## 폴더

```text
/home/sesac/dev_ws/Taxi_Project/road_arrow_test/
├── models/
│   ├── ceymo-yolo11s.pt         새 모델
│   └── Road_Lane_Detector.pt    비교용 기존 모델
├── original/
│   ├── images/samples/         시험한 원본 사진 7장
│   ├── images/custom/          직접 찍은 사진을 넣는 곳
│   └── videos/                 원속도로 자른 한국 블랙박스 영상 6개
├── result/
│   ├── images/                 새 모델 박스, 비교 사진, 수동 판정 CSV
│   │   └── baseline/           기존 모델로 같은 사진을 추론한 결과
│   └── videos/                 새 모델의 박스 영상과 프레임별 JSON
├── compose.yaml
└── predict.py
```

`*_detected.jpg`와 `*_detected.mp4`를 열면 박스와 방향, 신뢰도를 볼 수 있다. 입력과 결과의 파일명 앞부분이 일치한다. `photo_comparison.jpg`는 원본, 기존 모델, 새 모델 순서로 노면 부분을 확대해 보여 준다.

## 테스트 결과

사진에서 위치가 대응하는 주요 화살표 8개를 육안으로 대조했다. 전체 박스에 대해 정답 라벨을 만든 평가가 아니라 표식이 잘 보이는 사례를 확인한 소규모 비교다.

| 사진 평가 | 기존 YOLO11n | 새 YOLO11s |
| --- | ---: | ---: |
| 위치와 방향 일치 | 3 | 5 |
| 방향 오분류 | 2 | 2 |
| 미검출 | 3 | 1 |
| 화살표가 없는 사진에서 오검출 | 0/2장 | 0/2장 |

새 모델은 01에서 직진과 직진+우회전을 함께 잡았다. 같은 사진의 반대편 흰 점선은 직진으로 오검출했다. 02에서 좌회전을 우회전으로, 04에서 직진+좌회전을 직진+우회전으로 표시했다. 03의 가까운 우회전은 0.86으로 검출했다. 대상별 결과는 `result/images/image_review.csv`에 있다.

영상은 1920×1080, 초당 30프레임으로 원래 속도를 유지했다. 720프레임을 모두 추론했다. 박스가 표시된 프레임 수는 탐지 출력량을 뜻한다. 정답이 맞은 프레임 수는 따로 집계하지 않았다.

| 번호 | `avante_1.mp4` 시간 | 박스가 표시된 프레임 | 영상에서 확인한 결과 |
| --- | --- | ---: | --- |
| 01 | 10.1–13.6초 | 64/105 | 직진과 직진+우회전을 함께 잡는 구간이 있다. 오른쪽 복합 표식을 직진으로 바꿔 읽는 프레임도 있다. |
| 02 | 19.7–23.8초 | 60/123 | 중앙 좌회전을 우회전으로 읽었다. |
| 03 | 43.8–47.8초 | 66/120 | 가까워진 우회전을 검출했다. 먼 프레임에서는 다른 표식이 먼저 표시됐다. |
| 04 | 104.8–109.2초 | 85/132 | 중앙 직진+좌회전을 직진+우회전으로 읽는 구간이 반복됐다. |
| 05 | 36.0–40.0초 | 0/120 | 교차로 곡선 점선 구간에는 화살표 박스가 없었다. |
| 07 | 115.5–119.5초 | 63/120 | 추가 구간에서 직진은 표시됐고 오른쪽 복합 화살표는 미검출 또는 다른 방향으로 표시된 프레임이 있었다. |

영상 박스는 매 프레임의 추론 결과다. 한 구간에서 박스가 끊기거나 방향이 바뀌는 문제가 보인다. 이 테스트는 기존 로컬 Docker 이미지에서 CPU로 실행했다. Pinky Pro 카메라 높이와 프로젝트 맵에서의 성능은 별도로 확인해야 한다.

## 직접 실행

```bash
cd /home/sesac/dev_ws/Taxi_Project/road_arrow_test

# 직접 찍은 사진을 original/images/custom/에 넣은 뒤 실행
docker compose run --rm direction-recognition \
  --source /inputs/images/custom --output /outputs/images/custom

# original/videos/에 넣은 영상 한 개 실행
docker compose run --rm direction-recognition \
  --source /inputs/videos/03_right_turn.mp4 --output /outputs/videos/retest
```

서비스 이름은 `direction-recognition`이다. 로컬 이미지 `taxi-traffic-rules-traffic-rules:latest`를 사용한다. 제공한 영상 결과는 Ubuntu FFmpeg에서 H.264 MP4로 변환했다.

## 영상 출처

Kim, Jeonghyeon, Kim, Youngwon, Lee, Jun Seong. [EgoSpeed-MultiVehicle](https://huggingface.co/datasets/Jeonghyeon3575/EgoSpeed-MultiVehicle)의 국내 블랙박스 `avante_1.mp4`에서 일부를 잘랐다. 정지 사진은 해당 녹화에서 뽑은 프레임이다. 사진 06은 77초 지점이다. [CC BY-NC 4.0](https://creativecommons.org/licenses/by-nc/4.0/).
