# search_eval.py: search_eval

`tools/real/search_eval.py` 의 방법 설명 (코드 파일 200 줄 규칙 때문에 따로 둠).

```text
실시간 재생 (replay_search.sh) 은 영상을 받는 때가 매번 달라 결과가 흔들림 -> bag 메시지를 시각 순서대로 직접 넣음.
노드와 같은 것: 출발 = CRUISE 때 odom, 스캔 -> LidarView (라이다 장착 = tf_static + laser_yaw 보정),
스캔 3 장 뒤부터 영상 0.2 s 마다 -> LineMap.add (라이다 물체 칸과 그 뒤 가림) -> lines (LaneRef: 차선보다 로봇 쪽 조각 뺌)
-> fuse (occ, measured 는 mem)
스캔마다 차체 앞 / 칸 쪽 옆 가장 가까운 라이다 점까지 거리의 최소값 min_gap_mm (근거리 보정 REAL_NEAR 한 점) 과,
탐색 충돌 방지 (search_guard, guard_gap 0.03) 에 처음 걸린 때 guard (노드라면 거기서 정지 + FAIL. 여기서는 계속 봄).
lane_note = LaneRef 가 기준을 버리거나 옮긴 때. 차선을 못 본 채 0.30 m 넘게 가면 FAIL (src lane lost)
-> slot_side 1 후보 중 첫째가 cam+lidar 면 최근 6 개, 평균에서 5 mm 안이면 확정. 줄 끝 (row_end, 3 장 연속) / max_dist 1.0 m 면 FAIL.
로봇 움직임은 bag 그대로 (원래 주행) 이므로 원래 멈춘 때 + 0.5 s 까지만 봄. 그때까지 확정 못 하면 NONE.
계산은 노드와 같은 search_core.SearchCore (한 곳). bag 읽기 = bag_decode, 그림 = search_snap, 장마다 글 = search_trace
출력: 화면 표 + bag 폴더 옆 search_eval_<시각>.csv
--trace: 영상 장마다 기준 차선 (로봇 기준 방향, 옆 거리)·첫 후보·연속 수. --fp 이름=값: FusionParams 값 바꿔 비교
--snap: bag 폴더 안 snap/ 에 장면 그림 (왼쪽 영상: 라이다로 가린 영역 빨강 / 오른쪽 지도: 선 칸 흰색, 라이다 물체 주황,
        맞춘 선 노랑 (뺀 선 보라), 고른 차선 초록, 칸 후보 하늘색, 로봇 분홍). 후보가 있는 장과 1 s 마다
(예: --fp ref_len=1e9 = 기준을 안 정함 = 가장 가까운 선 규칙). --modes standard: 그 방식만
```
