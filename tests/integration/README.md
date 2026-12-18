# 통합 검증

편도 운행, 취소·경로 변경, 렌트·화물·분실물 순서로 통합 시나리오를 검증합니다.

## 연동 범위

시험별로 참여 구성 요소와 계약 버전, 초기 상태, 이벤트, 예상 전이와 증거를 명시합니다.

## 통합 전 검증

앞 단계의 통과 결과를 기록한 뒤 다음 단계로 진행합니다. 모의 결과와 실제 장치 결과를 분리합니다.

## 4대 통합 시뮬레이션 (`fleet_sim.py`, simulated)

관제(Main Control `Fms` + ROS 링크, 메모리 버스) ↔ 차량 에이전트 4개 ↔ 주행 브레인 4개를 주행팀 시뮬레이터 `World`(G-3 지도, 지연·소음·LiDAR·신호·충돌 판정)에서 한 번에 돌린다. 진짜 코드만 잇고, 카메라 · Wi-Fi · 승객은 모형이다.

```bash
PYTHONPATH=Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive \
Service/AMOMainServer/AmoMainControlService/.venv/bin/python \
tests/integration/fleet_sim.py --minutes 60 --ride-every 30 --keep-localizer --out /tmp/fleet
```

결과: `/tmp/fleet-report.json`(차량별 횡오차 · 신호 위반 · 정지선 정지 위치 · 정체 시간 · 위치 추정 오차, 호출 통계, 충돌·근접), `/tmp/fleet-events.json`(미션 · 정체 · 추정 상실 시각), `/tmp/fleet-fms-events.jsonl`(관제 사건 전부). 옵션: `--no-reroute`(관제 재계획 끔), `--keep-localizer`(주행 중 미션 변경 시 브레인 위치 추정 유지 — 실차 `brain_node`의 현재 동작), `--vehicles`, `--seed`.

시뮬레이션 1분에 실제 10~20초. 결과는 저장소에 넣지 않는다(Main Control README의 표에 요약).
