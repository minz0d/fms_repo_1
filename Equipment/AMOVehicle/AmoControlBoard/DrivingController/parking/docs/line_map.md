# line_map.py: 여러 장의 칸 선을 바닥 지도에 쌓기 + 차선 쪽 선으로 자세 보정

`src/pinky_wall_parking_vision/pinky_wall_parking_vision/line_map.py` 의 방법 설명 (코드 파일 200 줄 규칙 때문에 따로 둠).

```text
(주차 칸 지도에 흔한 증거 격자 + 지도 맞춤 자세 보정)
1. 사진마다 line_extract 선 마스크 (대비 기준, 라이다 물체 칸과 그 뒤 뺌) 와 보인 영역 (시야, near~far, 차에 안 가려진 바닥)
   을 위에서 본 격자로 만든다
2. 자세 보정 (correct, 기본 끔): 사진의 차선 쪽 선 (line_fit: 그 선의 칸 전체로 맞춘 선) 을 지도 기준 선
   (처음 ref_frames 장 평균) 과 비교해 방향·옆 위치 차이의 gain 배만큼 보정 (corr: odom -> 지도) 을 갱신.
   합성 시험: 한 장의 선 방향이 0.5~1 deg 흔들려, odom 이 맞을 때는 오히려 약 0.5 deg 오차를 만들고
   쏠림 3 deg/m 일 때는 마지막 방향 오차를 1.65 -> 0.3~0.8 deg 로 줄임 -> 실물 odom 측정 뒤 다시 판단.
   길이 방향 (차선을 따라) 은 이 선으로 보정되지 않음 (C 단계: 라이다 앞뒤 차로 보완)
3. 보정된 자세로 두 격자를 지도 격자에 회전·이동 (warpAffine) 해서 센다 (선으로 보인 횟수, 보인 횟수)
4. 보인 횟수 >= min_seen, 선 비율 >= min_ratio 인 칸 = 선 -> line_fit.fit_lines / line_slot.find_slots (지도 좌표)
오도메트리 오차는 움직인 거리만큼 쌓이므로 칸 근처 짧은 구간만 쌓고 탐색마다 새 지도로 시작한다
clear_ahead: 선 끝 너머 바닥을 봤고 선이 없는지 (탐색의 줄 끝 판정, row_end.row_end)
look_ahead: 같은 바닥이 clear / line / unseen (덜 봄) 중 무엇인지 (칸 끝 이웃 상태, row_end.end_states)
with_camera(px_tol=...): 영상 한 줄이 바닥 px_tol 보다 넓은 먼 바닥은 지도에 넣지 않음 (lp.far 를 카메라 모델로 줄임).
  12-04 시뮬: 출발 직후 0.64-0.70 m (한 줄 9-11 mm) 의 앞 나눔 선으로 칸을 확정해 앞뒤 오차 최대 6.3 mm
믿을 거리 (sure, m): 그 안에서 본 것만 따로 센 격자를 하나 더 둔다 (evidence / lines 의 sure=True).
  with_camera 는 카메라 파일의 잰 오차 표에서 오차 <= px_tol 인 거리 (camera_model.sure_range) 를 씀. 표가 없으면 far 와 같음.
  12-09 실물: 앞 0.36 m 넘는 가로 선은 8-13 mm 어긋나게 보이는데 (가까이서는 2 mm) 본 횟수만 세면 먼 값이 지도에 남아,
  끝 선을 0.40-0.45 m 앞에서만 본 채 칸을 확정해 앞으로 19 mm 치우침 -> 칸 앞뒤 경계는 sure 격자의 선으로 정함 (slot_fusion)
```
