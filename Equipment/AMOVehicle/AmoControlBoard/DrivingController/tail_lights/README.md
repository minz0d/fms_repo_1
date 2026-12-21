# Pinky Pro 후미등 표시기

주행 상태를 입력받아 [여섯 가지 후미등 신호](../../../../../interfaces/vehicle_lights)를 생성한다. Python 3.12로 저장소 루트에서 실행한다. 기본 실행은 표준 출력에 상태 변화만 기록한다.

```bash
lights=Equipment.AMOVehicle.AmoControlBoard.DrivingController.tail_lights
python3 -m "$lights" --mode LEFT_TURN --duration 4
python3 -m "$lights" --auto <<'EOF'
{"speed_mps":0.05,"yaw_rate_rad_s":-0.12,"brake":false}
EOF
```

## 자동 판정

`--auto`는 표준 입력에서 실시간 JSON 한 줄을 한 시점의 전체 상태로 받는다. 입력 버퍼에 여러 건이 있으면 가장 최근 상태를 사용한다. 각 시점에 `speed_mps`를 반드시 제공하고 0.5초보다 짧은 간격으로 갱신한다. 시간은 로컬 단조 시계 기준이다. 0.5초 이상 입력이 없으면 `UNKNOWN`으로 전환하고 소등한다. EOF 또는 지정한 실행 시간이 지나면 종료한다.

| 입력 | 의미와 기본값 |
|---|---|
| `speed_mps` | 전진 양수, 후진 음수. 절댓값 0.003 m/s 이하는 정지 |
| `yaw_rate_rad_s` | 좌회전 양수, 기본 0. 자동 판정 시작 0.10 rad/s, 해제 0.06 rad/s |
| `acceleration_mps2` | 차체 전방 기준 가속도, 기본 0. 진행 반대 방향 0.04 m/s² 이상이면 제동 |
| `turn` | 기본 `auto`는 각속도 사용. 명시적인 `left`, `right`, `none`은 각속도보다 우선 |
| `brake`, `emergency` | JSON 불리언, 기본 false |

동시 입력은 긴급 → 제동·정지 → 후진 → 방향 전환 → 정상 순으로 처리한다. 위 문턱값과 우선순위는 초기 설정이다. [controller.py](controller.py)의 `Controller.step(now, Motion(...))`을 직접 호출할 수도 있다. 같은 판단을 반복해도 점멸 주기가 초기화되지 않는다.

## 선택적 LED 출력

`--apply`와 `--mapping PATH`를 함께 지정한 경우에만 ROS 2 Jazzy의 `pinky_interfaces/srv/SetLed` 서비스에 요청한다. 서비스 이름 기본값은 `/set_led`이며 `--service`로 변경한다. 기존 `pinky_tail_lights.mapping.json`에서 실물 확인을 마친 `left_pixels`, `right_pixels` 배열을 읽는다. 장치별 매핑 파일은 로컬에 보관한다.

`set_pixel`로 후미등 그룹만 변경한다. 좌우 교대 시 반대쪽 소등을 먼저 요청한 뒤 해당 쪽을 켠다. 두 요청은 순차적으로 처리된다. 모든 응답을 확인한 뒤에만 `applied=true`를 기록한다. 서비스 거부나 응답 만료 시 오류로 종료하며 정리 단계에서 후미등 소등을 시도한다. 통신 단절 시 실제 LED 상태는 확인할 수 없다.
