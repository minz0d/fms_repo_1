# 바닥 화살표 보정 결과

기존 YOLO11s 가중치 `models/ceymo-yolo11s.pt`로 바운딩 박스를 검출한 뒤, `shape_verify.py`가 박스 주변의 도색 모양을 확인한다. 화살촉과 가지가 반대쪽을 가리킬 때 방향을 수정한다. 화살촉 없는 선에 더 가까운 박스는 제외한다. 영상에서는 겹치는 박스가 같은 화살표를 따라가고 여러 프레임의 모양 판정이 일치할 때 방향 판정을 공유한다.

## 확인한 내용

| 영상과 구간 | 기존 | 보정 결과 |
| --- | --- | --- |
| 01 1.20–1.80초 반대편 점선 | 19프레임 중 2프레임에 `straight` 박스 | 19프레임 모두 해당 점선에 박스 없음 |
| 02 1.20–1.80초 중앙 좌회전 | `right` 11프레임 | `left` 11프레임. 나머지 8프레임에는 해당 위치 박스 없음 |
| 03 2.30–2.70초 중앙 우회전 | `right` 10프레임 | `right` 10프레임 유지 |
| 04 1.80–3.20초 중앙 직진+좌회전 | `straight_right` 40프레임 | `straight_left` 40프레임. 3프레임은 `straight` |
| 08 1.15–2.25초 추가 교차로 중앙 좌회전 | `left` 0프레임 | `left` 10프레임. 일부는 방향 오류 또는 미검출 |

위 수치는 영상 전체의 인식률이 아니라 표에 적힌 시간과 위치의 수동 확인 결과다. 좌회전이 잘 보이는 국내 블랙박스 추가 구간은 같은 EgoSpeed `avante_1.mp4`의 25.5–28.5초에서 잘랐다. 테스트 영상 7개, 810프레임에 적용했으며 원본 해상도와 재생 속도를 유지했다. 사진 결과 8장은 `images/`에 있다.

[사진 전후 비교](images/before_after.jpg)에서 기존 박스와 보정 박스를 나란히 볼 수 있다. 수정된 방향 라벨의 숫자는 생략했다. JSON의 `confidence`는 원래 YOLO 라벨의 신뢰도이며 `raw_label`과 함께 읽는다. `shape_overlap`은 도색 모양과 기준 모양의 일치 점수다. `shape_rejected`에는 선으로 판단해 제외한 박스가 있다. 영상 확인 구간의 집계는 [review.csv](videos/review.csv)에 있다.

화살표 자체를 YOLO가 놓치면 보정 단계에 들어오지 않는다. 도색이 흐리거나 정지선, 유리 반사와 겹치는 프레임에서도 방향 오류가 남을 수 있다. 카메라 중심과 촬영 각도를 사용한 보정이므로 Pinky Pro 실물 맵은 별도 검증이 필요하다.

## 다시 실행

```bash
cd /home/sesac/dev_ws/Taxi_Project/road_arrow_test

docker compose run --rm direction-recognition --verify-shape \
  --source /inputs/images/samples --output /outputs2/images

docker compose run --rm direction-recognition --verify-shape \
  --source /inputs/videos --output /outputs2/videos
```

직접 찍은 사진은 `original/images/custom/`에 넣고, 사진 명령의 입력과 출력을 `/inputs/images/custom`과 `/outputs2/images/custom`으로 지정한다. 보정된 영상은 Ubuntu FFmpeg로 H.264 MP4로 저장했다.
