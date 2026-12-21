# Pinky Pro 비전과 신호등 제어 길잡이

교차로에서 **신호등을 켜는 장치**, **카메라로 신호를 읽는 프로그램**, **차량의 움직임을 결정하는 제어기**는 서로 다른 일을 합니다. 예를 들어 A 보드가 녹색을 회신해도 카메라에서는 빛 반사로 색을 읽지 못할 수 있습니다. 장치 시험은 보드 회신을, 인식 시험은 같은 프레임의 카메라 판정과 유효성을 확인하세요.

## 처음이라면 여기서 시작하세요

| 확인하려는 것 | 입력 → 결과 | 코드와 설명 |
| --- | --- | --- |
| 교차로 신호등을 어떻게 켜나? | 웹 버튼 또는 시간표 → A·B·C ESP32의 색상 명령과 보드별 회신 | [SignalTimeline · PR #28](https://github.com/sesac-robotics/fms_repo_1/blob/dc3ccd072c7a840d8365836d640bc8b95da8c08f/Equipment/SignalKit/SignalController/SignalTimeline/README.md) |
| 차선과 정지선은 어디인가? | 전방 영상과 카메라 보정값 → 좌우 경계·중심선 좌표와 정지선까지의 거리(m) | [Vision 1 · 차선과 정지선](../../Server/AMOAIServer/Vision/driving_perception/README.md) |
| 어떤 신호가 켜져 있나? | 영상에서 신호등 위치 검출 → 종류와 점등 색상, 판독이 어려우면 `unknown` | [Vision 2 · 신호등](../../Server/AMOAIServer/Vision/traffic/inference.py) |
| 제한속도 표지판에 어떤 숫자가 있나? | 같은 영상의 표지판 → 30 또는 50과 검출 위치. 단위는 km/h | [Vision 2 · 표지판](../../Server/AMOAIServer/Vision/traffic/inference.py) |
| 앞차가 있고 얼마나 떨어져 있나? | 차량 후보와 카메라 보정값 → 선택한 앞차, 후미등 관측, 앞범퍼 기준 간격(cm) | [Vision 3 · 앞차와 거리](../../Server/AMOAIServer/Vision/vehicle/README.md) |
| 내 차의 동작을 어떻게 표시하고 앞차의 의도는 어떻게 읽나? | 속도·회전·제동 → LED 패턴. 같은 차량의 연속 관측 → 여섯 가지 의도와 판정 유효성 | [표시와 판독 규약 · PR #25](https://github.com/sesac-robotics/fms_repo_1/blob/ebb4c990c789ab2695c62cc625ed1571a06ba46b/interfaces/vehicle_lights/README.md) |
| 등록한 사람이 카메라 앞에 있는지 어떻게 시험하나? | 두 카메라의 얼굴 영상 → 등록 특징 일치, 입체 구조, 고개 회전, 종합 판정 | [두 카메라 실험 · PR #34](https://github.com/sesac-robotics/fms_repo_1/blob/8035e0e38f3ad7879b38373305fce1ea0a81de85/experiments/doublecam_face_recognize/README.md) |

차량·차선·신호등·제한속도 인식은 팀의 [통합 PR #33](https://github.com/sesac-robotics/fms_repo_1/pull/33)에서 `dev`에 들어왔습니다. [#25](https://github.com/sesac-robotics/fms_repo_1/pull/25), [#28](https://github.com/sesac-robotics/fms_repo_1/pull/28), [#34](https://github.com/sesac-robotics/fms_repo_1/pull/34)는 독립적으로 검토할 수 있도록 위 표에서 해당 커밋의 안내서로 연결했습니다. 개인 지도 화살표 모델은 적용을 보류했습니다.

## 차를 움직이지 않고 첫 결과 읽기

저장소 루트에서 Python 3로 아래 코드를 실행하면 팀이 저장한 수신 기록 중 앞차 간격과 후미등이 모두 유효한 첫 사례를 볼 수 있습니다. 카메라나 모델 설치가 필요 없습니다.

```bash
python3 - <<'PY'
import json
from pathlib import Path

log = Path("experiments/ai_interface/udp/verification/server-layout-http.jsonl")
for line in log.read_text().splitlines():
    row = json.loads(line)
    report = row["received"]
    car = report["vehicle"]
    if car["range_status"] == "estimated" and car["taillight_valid"]:
        print(row["input"], car["front_bumper_gap_cm"], car["taillight_state"])
        print(report["results"]["lane"]["failure_reason"])
        break
PY
```

이 기록에서는 **77.0 cm, RED**가 나오고 차선은 **CALIBRATION_REQUIRED**로 표시됩니다. 앞차 후미등이 빨간색이라는 관측과 차선 보정이 필요하다는 결과가 한 화면에서 동시에 나올 수 있습니다. [49건의 원본 기록](../../experiments/ai_interface/udp/verification/server-layout-http.jsonl) 중 30건에 거리 추정값이 있고 16건에 후미등 유효 판정이 있습니다. 49건 모두 차선 보정이 필요했습니다. 이 숫자는 응답별로 어떤 값이 있었는지 보여 줍니다.

## 실시간 결과를 연결할 때

Pinky가 보낸 JPEG 한 장을 AI Interface가 세 서비스에 전달합니다. 세 결과는 같은 `robot_id`와 `frame_id`로 묶여 주행 PC의 `POST /vision/results`에 도착합니다. 여러 차량을 사용할 때는 차량별로 `captured_at_ns`가 최신인지 확인합니다. [설치와 실행 순서](../../README.vision.md) · [수신기](../../Server/AMOAIServer/udp/drive_receiver.py) · [HTTP 필드 명세](../../Server/AMOAIServer/udp/driving-http-contract.md)

| 읽을 값 | 사용 조건 |
| --- | --- |
| `results.lane.centerline.points_xy_m` | `results.lane.valid`가 참일 때만 사용합니다. 정지선은 별도 `stop_line.status`가 `detected`여야 합니다. 정지선 거리의 기준점은 로봇 좌표 원점입니다. |
| `results.traffic_lights[]`, `results.speed_signs[]` | 신호등은 `type`과 `state`, 표지판은 `limit_kmh`를 읽습니다. 빈 배열은 미검출입니다. 결과 키가 없으면 `errors`를 확인합니다. |
| 최상위 `vehicle` | `status=detected`일 때 앞차가 선택됩니다. `range_status=estimated`일 때만 간격을 사용합니다. `null`은 미측정입니다. |

## 실물 시험에서 구분할 것

- **교차로** — 기본 미리보기는 A → B → C 순으로 각 방향에 녹색 10초, 황색 3초, 전 방향 적색 2초를 배정해 45초마다 반복합니다. 보드까지 제어하려면 웹에서 실물 연동을 켭니다. 서버 전용 순환은 별도 모드이며 보드 회신을 기다리므로 실제 주기는 길어질 수 있습니다. [G-3 장치 시험](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/33423361)
- **차량 후미등** — Vision 3은 한 프레임에서 읽은 색과 유효성을 제공합니다. 빨간색이 계속 켜지면 제동·정지, 꺼졌다 켜지면 비상 표시일 수 있습니다. 같은 차량을 시간 순서로 추적하고 `intention_valid`를 확인하세요. #25의 독립 판독기와 Vision 3이 인식 코드를 공유합니다. [차량·후미등 실험](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/21528578)
- **승객 확인** — 등록 사진도 얼굴 특징이 일치할 수 있어 두 카메라로 코와 주변 부위의 깊이 차이와 고개 움직임을 함께 검사합니다. 기존 보정은 엄격한 기준을 통과하지 못했습니다. 실험의 PASS는 데모 조건 충족을 뜻하며 탑승 승인과 연결되지 않습니다. [라이브니스 보고서](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/18645011)

알고리즘이 바뀐 배경은 [차선 V4 보고서](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/7078191)와 [초기 신호등·표지판 시험](https://k8c1.atlassian.net/wiki/spaces/K8C1sesac/pages/8290746)에서 확인할 수 있습니다. 현재 실행 방법과 응답 필드는 위의 저장소 안내와 HTTP 명세를 따르세요.
