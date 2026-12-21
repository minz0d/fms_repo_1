# Pinky Pro 후미등 신호 규약

[차량 표시기](https://github.com/sesac-robotics/fms_repo_1/blob/ebb4c990c789ab2695c62cc625ed1571a06ba46b/Equipment/AMOVehicle/AmoControlBoard/DrivingController/tail_lights/README.md)와 [전방 차량 판독기](../../upstream/README.md)는 [같은 상태표](__init__.py)를 사용한다. 좌우는 표시하는 차량 자체의 방향이다. 이 규약은 팀의 축소 차량 실험용이다.

| 동작 | 1초 구간 A | 1초 구간 B |
|---|---|---|
| `NORMAL` | 모두 소등 | 모두 소등 |
| `BRAKING_OR_STOPPED` | 양쪽 빨강 | 양쪽 빨강 |
| `LEFT_TURN` | 왼쪽 노랑 | 모두 소등 |
| `RIGHT_TURN` | 오른쪽 노랑 | 모두 소등 |
| `EMERGENCY` | 양쪽 빨강 | 모두 소등 |
| `REVERSING` | 왼쪽 노랑 | 오른쪽 노랑 |

- 점멸은 두 구간을 반복한다. 판독은 어느 구간에서나 시작할 수 있다. 같은 조합의 상태 전이 두 번과 그 사이의 1.0 ± 0.25초 구간을 확인한다. 상태 변경은 0.15초간 관측한 뒤 반영한다.
- 빨강이나 소등 상태는 1.5초 지속되면 확정한다. 소등 판정에는 등화 장치가 보인다는 근거가 필요하다. 관측 누락은 `UNKNOWN`으로 처리한다.
- 순간 관측이 없으면 `observation_valid`가 즉시 꺼진다. 관측 공백이 0.30초를 넘으면 전이 기록과 `intention_valid`를 해제하고, 0.60초를 넘으면 이전 표시도 `UNKNOWN`으로 바꾼다. 대상을 바꾸면 이전 차량 기록을 폐기한다.
- `PENDING`은 판정 대기, `UNKNOWN`은 근거 부족이다. 둘 다 송신 명령으로 사용할 수 없다.

아래 검사는 [PR #25의 독립 실행 브랜치](https://github.com/sesac-robotics/fms_repo_1/pull/25)에서 제공한다. 해당 브랜치의 저장소 루트에서 Python 3.12와 pytest로 실행한다.

```bash
python3 -m pytest -q Equipment/AMOVehicle/AmoControlBoard/DrivingController/tail_lights/tests Service/AMOAIServer/Vision/vehicle_intention/tests
```

시험은 8, 15, 30 FPS에서 등화 출력과 입력 판정의 일치 여부를 검사한다. 실제 차량의 점멸 주기, 좌우 배선, 카메라 오인식률은 별도 실측 항목이다.
