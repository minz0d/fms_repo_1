# test_self_filter.py: 안전 정지의 자기 몸 구분 시험 (self_filter.SelfFilter)

`src/pinky_wall_parking_maneuver/test/test_self_filter.py` 의 방법 설명 (코드 파일 200 줄 규칙 때문에 따로 둠).

```text
실물 1호기 값 (라이다 장착 x -17 mm, yaw 180 - 2.2 deg, 0.5 deg 간격 720 빔, 근거리 보정표) 으로 스캔을 만든다
- 들린 앞판: 스캔 각 140~163 deg 에 36~63 mm (12-03 측정). 대부분 근거리 한도 (60 mm) 안, 일부는 60 mm 이상.
  로봇이 움직여도 닿음 판정 없음 (이전 판정 = 차체 사각형 + 여유 안의 점 으로는 같은 스캔이 정지였음)
- 판정: 앞판이 들리면 바로 wait + "PAUSE ... (앞 오른쪽 방향)" 한 번, 그 뒤 말 없이 wait.
  앞판이 내려가고 hold (1 초) + resume (2 초) 가 지나면 go + "RESUME" 한 번
- 기다리는 동안 손이 차체 가까이 있으면 (닿는 점) 멈춤이 아니라 계속 기다림, 손이 떠난 뒤 resume 초 뒤 재개
- 기다리는 동안 로봇이 8 mm 밀리면 stop + "FAIL moved while paused"
- 바깥 물체: 가려지지 않았을 때 차체 앞 끝에서 outer (3 mm) 안이면 닿음 / stop, 12 mm 넘게 떨어져 있으면 아님
  (실물 보정표 / 시뮬 = 보정표 없음 둘 다)
- 앞판이 내려간 뒤에는 그 방향의 물체를 다시 봄
```
