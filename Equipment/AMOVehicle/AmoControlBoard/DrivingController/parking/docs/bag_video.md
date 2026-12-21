# bag_video.py: bag_video

`tools/real/bag_video.py` 의 방법 설명 (코드 파일 200 줄 규칙 때문에 따로 둠).

```text
bag 읽기 = bag_decode (MCAP·CDR 을 직접 풂, bag_read), 그리기 도구 = bag_draw.
라이다 점 = 스캔 시각의 odom 자세 (보간) x /tf_static 의 base_footprint -> 라이다 프레임.
영상 시간 = bag 시간 그대로 (fps 장/초, --speed 로 빨리 감기). 끝에 ffmpeg 가 있으면 h264 로 다시 압축 (작고 어디서나 재생)
```
