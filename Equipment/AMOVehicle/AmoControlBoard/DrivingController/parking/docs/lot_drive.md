# lot_drive.py: 주차장 주행 순서 (상태 기계) 계산

`src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/lot_drive.py` 의 방법 설명 (코드 파일 200 줄 규칙 때문에 따로 둠).

```text
- 차선 바꿈: 지도 (lot_map) 의 평행 줄 탐색 시작 자세로 가는 Reeds-Shepp 경로 (car_path.plan, 회전 반경 = 주차와 같음).
  탐색 시작 = 첫 나눔 선 lead 앞. lead 는 lead_max (시뮬에서 검증된 탐색 출발 거리) 부터 줄여 가며 전진만으로 갈 수 있는
  가장 큰 값 (입구가 줄에 가까워 차선 바꿀 거리가 모자라면 줄임). 줄일 간격 = 경로 점 간격 (CarParams.step)
  지도 길이 이미 차선 옆 (LaneKeep offset) 에 세우므로 그 뒤 탐색은 선 전 칸 쪽 기울기를 끔 (approach_deg 0,
  lot_sim_args.par_case. 12-13 실물: 기울기가 한 번 더 붙어 차선 30 mm 까지 감 -> 주차 계획 실패)
- 다 찬 줄 (2 단계): 탐색이 END (줄 끝 또는 max_dist 까지 빈 칸 없음) 를 내면 PAR_FULL 판단 기록 (after_row: uturn
  / stop) 뒤 지도의 U 턴 화살표 (lot_v28_map.yaml uturn) 를 차례로 따라가고 (UTURN), 출구 화살표 머리까지 가서 (TO_EXIT)
  EXITED. 지도에 U 턴·출구가 없으면 PAR_FULL 에서 멈춤. 탐색 FAIL (차선 놓침·앞 물체) 은 FAIL
- 화살표 올라타기 (lot_route.join_line): 화살표 선 위 꼬리부터 다음 화살표 쪽으로 경로 점 간격씩 옮기며 전진만으로 닿는
  가장 가까운 점. 도면 화살표 모서리 반경 (120 mm) 이 로봇 최소 회전 반경 (150 mm) 보다 작아 꺾는 곳에 딱 맞출 수 없음.
  버리는 경로: 화살표 선이나 지금 진행 선을 반대쪽으로 넘는 S 자 (벽·칸 쪽으로 크게 돎), 차체 네 모서리가 칸 줄 경계
  (줄의 차선 쪽 선) 를 넘는 경로 (돌 때 뒤끝이 바깥으로 쏠림, 줄 끝에서 칸 쪽으로 기울어 서 있으면 생김)
- 앞 감시 (lot_guard): 지도 길 (ENTER, UTURN, TO_EXIT) 동안 라이다 점이 차체 앞 guard_gap 안 (폭 = 차체 반폭 + 장애물
  여유) 에 2 점 이상이면 멈춰 기다림 (guard_wait 기록), 비켜지면 다시 감 (guard_clear). 탐색 노드 앞 감시와 같은 함수·값
- 직각 3a (park_type front / rear, row N / M / P): 출발 = 그 줄 차로에서 정답 칸과 나란한 자리 (lot_perp.perp_start,
  lot_sim 이 정함), 바로 PERP_PARK: perp_park/start 를 부르고 perp_park 노드가 지도 정답 칸 (파라미터, 센서 오차 없음)
  에 주차 (관측 -> Hybrid A* -> 주행 -> 칸 안이 아니면 빼었다 다시 넣기 1 번). 3b 에서 탐색으로 칸을 찾게 바뀜.
  직각 칸 계산 (perp_park): 평행 칸 계산을 90 도 돌린 칸에 그대로 씀 (양옆 이웃 칸 상자·침범 = 돌린 칸의 앞뒤,
  뒤 선 = 칸의 앞쪽, 입구 = open end). 칸 안 = 차체 네 모서리가 칸 선에서 line_margin 안쪽
- 자세: 지도 좌표 = 출발 자세 (지도 start) 에서 odom 변화만큼 (odom 원점이 어디든 됨, 실물 누적 odom 도)
- 판단 기록 (학습 데이터): 판단·상태가 바뀔 때마다 dict (record) -> 노드가 lot_drive/debug 에 JSON 으로 발행, bag 녹화.
  내용: t, event, state, park_type, pose (지도 좌표), decision (name, options, choice, rule) 또는 이유
```
