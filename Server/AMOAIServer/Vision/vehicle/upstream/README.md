# Pinky Pro 전방 차량 후미등 인식

기존 차체와 후미등 ONNX 모델을 사용해 전방 후보 차량의 표시를 읽는다. 카메라 좌표에서 차체 높이와 위치로 대상을 선택하고, 두 차량에 겹쳐 소유자를 구분할 수 없는 후미등은 제외한다. 검출과 색상 판정, 추적, [점멸 규약](../../../../interfaces/vehicle_lights)을 순서대로 적용한다.

## 기존 4상태 결과 재사용

저장소 루트에서 Python 3.12로 실행한다. 이 경로는 표준 라이브러리만 필요하다.

```bash
python3 -m Service.AMOAIServer.Vision.vehicle_intention.tracks < detections.jsonl > intentions.jsonl
```

`car-light-test`의 `infer.py` 또는 `ros2_light_node.py`가 생성한 한 카메라의 JSON을 촬영 시각 순서대로 입력한다. `timestamp`는 초 단위이며 중복·역순 및 시계 종류 변경을 거부한다. 각 `track_id`의 `observed_light_state`와 신뢰도를 사용한다. 이전 `temporal_state`와 `allow_blink_hold`는 점멸 판정에 사용하지 않는다. 추적 ID가 없는 후보는 제외한다.

출력의 `tracks`는 각 후미등 추적 결과다. `vehicle_confirmed`는 입력의 차체 확인 근거를 보존한다. `observation_valid`와 `intention_valid`로 현재 관측과 시계열 판정의 유효성을 구별한다.

## 기존 영상과 두 모델로 실행

```bash
python3 -m pip install -r Service/AMOAIServer/Vision/vehicle_intention/requirements.txt
python3 -m Service.AMOAIServer.Vision.vehicle_intention.cli \
  --source "${VIDEO_PATH:?}" --vehicle-model "${AMO_VEHICLE_ONNX:?}" \
  --light-model "${AMO_LIGHT_ONNX:?}" --output Service/AMOAIServer/Vision/vehicle_intention/output/run01
```

[config.json](config.json)의 SHA-256과 일치하는 모델 두 개를 별도 제공한다. 기본 환경은 CPU와 화면 없는 OpenCV다. `--show`에는 GUI 지원 OpenCV, `--device cuda`에는 GPU용 ONNX Runtime이 필요하다. 새 출력 폴더에 `front_vehicle.mp4`, `observations.jsonl`, `summary.json`, `preview.jpg`를 저장한다. 차체 높이는 후보 순위를 위한 근사치이며 실제 거리는 미확정이다.

## 출처와 검증 범위

기존 로컬 작업본 `7ac0a28ae452a2f530d9bad4cb212d5e333ffa7c`의 판독기와 테스트를 이관했다. 기존 [4상태 인식 브랜치](https://github.com/sesac-robotics/fms_repo_1/tree/car-light-test/experiments/pinky_light_project)의 입력 형식을 지원한다. 실차 녹화 검토에서는 빨강 지속과 소등 지속이 확인됐다. 네 점멸 패턴은 규약 단위 시험으로 확인했으며 독립 라벨을 갖춘 실차 정확도 평가는 남아 있다.
