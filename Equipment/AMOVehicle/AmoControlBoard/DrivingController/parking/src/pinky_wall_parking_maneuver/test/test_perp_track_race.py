"""src/pinky_wall_parking_maneuver/test/test_perp_track_race.py

직각 다시 재기 (perp_track) 가 영상 처리 중 주차가 끝나도 넘긴 칸 시각으로 보내는지 시험

역할: 영상 줄이 영상을 기다리는 사이 센서 줄이 주차 끝 (DONE) 을 받아 sent 를 지워도, 그 영상의 다시 잰
      칸은 처음 읽은 goal 시각으로 보낸다 (12-15 젯슨: None 시각으로 보내다 노드가 죽음).
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_perp_track_race.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from types import SimpleNamespace as NS  # 가짜 메시지

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.perp_track import PerpTrack  # 시험 대상

SENT = NS(sec=7, nanosec=0)  # 넘긴 칸의 goal 시각


class Fake(PerpTrack):
    def __init__(self):
        self.phase, self.sent, self.start = 'DONE', SENT, (0.0, 0.0, 0.0)
        self.core = NS(refine=lambda rgb, robot: (0.5, 0.2, 0.0))
        self.out, self.records = [], []
        self.fix_pub = NS(publish=self.out.append)

    def shot(self, msg):
        self.on_park(NS(data='DONE'))  # 기다리는 사이 다른 줄에서 주차 끝
        return 'rgb', (0.0, 0.0, 0.0)

    def publish_record(self, event, **extra):
        self.records.append(event)


def test_park_ends_while_measuring():
    n = Fake()
    n.on_image(NS(header=NS(stamp=NS(sec=8, nanosec=0))))
    assert n.sent is None  # 주차 끝은 그대로 반영
    assert len(n.out) == 1 and n.out[0].header.stamp is SENT  # None 이 아님
    assert n.records == ['refine']
