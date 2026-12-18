"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/search_core.py

칸 탐색 계산 한 곳 (ROS 없이, 노드와 bag 도구 공용)

역할: 탐색 한 번 (출발 ~ 확정 / 실패) 의 계산과 상태. 탐색 노드 (slot_search_node) 와 bag 재생 도구
      (tools/real/search_eval.py)
      가 같은 클래스를 써서 계산이 한 곳에만 있다. 자세는 모두 출발 기준 (출발 = 원점, 진행 = +x).
방법: scan  : 스캔 점 -> LidarView (모든 점 격자 = 물체가 있는 곳, 모양 무관) + 충돌 방지
              (search_guard)
              + 옆에 주차된 물체 비켜 가기 (lane_avoid -> LaneKeep.limit. 옆 물체로는 닿기 직전에만 멈춤)
      image : LineMap.add (영상, 자세, 라이다가 본 물체 칸과 그 뒤 가림) -> 지도 선 -> LaneRef (차선보다
              로봇 쪽 조각 = 바닥 반사 뺌, 기준 확인) -> 차선을 못 본 채 lane_lost 넘게 가면 end -> LaneKeep (선
              기준 주행) -> DividerMemory (size_free) -> fuse -> check -> 줄
              끝 (차선 기준이 정해진 뒤, row_end_frames 장 연속이면 end. 그 장에 확정용 후보가 쌓이는 중이면
              confirm_k 장까지 미룸 = confirm_run.Hold)
              fuse 의 나눔 선 = 카메라가 믿을 거리 안에서 본 선 (LineMap.lines(sure=True)): 먼 선만 보고는 칸을
              정하지 않고 더 다가감
      check : slot_side 쪽 후보만. 첫 후보 (pick n >= 1 이면 진행 방향 n 번째 빈 칸) 가 need 출처이고 최근
              confirm_k 개가 모두 평균에서 confirm_tol 안이면 확정 (image 가 True)
      goal  : 확정한 confirm_k 개의 평균 칸 (중심, 방향, 길이, 폭) + 칸 둘레 물체 격자
      log 는 그 장에서 남길 로그 문장 (노드가 출력), last 는 기록용 판단 근거 (search_record)
실행: 라이브러리.
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 평균
from pinky_wall_parking_vision.line_map import LineMap  # 칸 선 지도
from pinky_wall_parking_vision.line_model import LineModel  # 학습 선 모델

from pinky_wall_parking_maneuver.confirm_run import Hold  # 확정 중 줄 끝 미루기

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.divider_memory import (
    DividerMemory,  # 본 나눔 선 기억 (size_free)
)
from pinky_wall_parking_maneuver.lane_avoid import (
    side_limit,  # 옆에 주차된 물체 비켜 가기
)
from pinky_wall_parking_maneuver.lane_keep import LaneKeep  # 선 기준 주행
from pinky_wall_parking_maneuver.lane_ref import LaneRef  # 처음 차선 쪽 선 기준
from pinky_wall_parking_maneuver.occupancy import LidarView  # 물체 있는 곳 누적
from pinky_wall_parking_maneuver.row_end import (
    Streak,  # 연속 장 수
    row_end,  # 줄 끝 판정
)
from pinky_wall_parking_maneuver.search_confirm import SearchConfirm
from pinky_wall_parking_maneuver.search_guard import guard_hit  # 탐색 중 부딪힘 막기
from pinky_wall_parking_maneuver.search_learn import SearchLearn  # 잡음·학습 판단
from pinky_wall_parking_maneuver.slot_fusion import fuse  # 칸 융합


class SearchCore(SearchConfirm, SearchLearn):
    """One search run: p = parameters (DEFAULTS keys), fp = FusionParams, op =
    ObsParams.
    """

    def __init__(self, p, fp, op):
        self.p, self.fp, self.op = p, fp, op
        self.track = LidarView()
        self.hits, self.skip = [], []  # 확정 후보, 건너뛸 칸 (계획 실패, slot_skip)
        self.scans = 0
        self.end = None
        self.last = {}
        model = p.get('line_model')  # 비우면 룰 선 뽑기, 주면 학습 모델
        self.map = LineMap.with_camera(  # 한 줄·잰 오차 <= confirm_tol 기준
            p['camera_file'], p['confirm_tol'], extract=model and LineModel(model)
        )
        self.keep = LaneKeep(
            p['cruise_v'],
            p['k_yaw'],
            fp,
            side=p['slot_side'],
            approach_deg=p['approach_deg'],  # 선 기준 주행 (새 선, 선 전 칸 쪽으로)
            approach_max=p['approach_max'],
        )
        self.mem = (
            DividerMemory(fp) if fp.size_free else None
        )  # 본 나눔 선·폭 (새 탐색)
        self.lane = LaneRef(fp)  # 차선 기준 (새 탐색)
        self.streak = Streak(p['row_end_frames'])  # 줄 끝 연속 장 수 (새 탐색)
        self.hold = Hold(p['confirm_k'])  # 확정 중이면 줄 끝 미룸 (새 탐색)
        self.learn_init(p)  # 칸 후보 잡음, 학습 정책 (기본 둘 다 꺼짐)
        self.dbg_t, self.log = -1e9, []  # 진단 로그 시각, 이 장의 로그
        # 이 장의 중간 결과 (그림·기록용)
        self.raw = []
        self.lines = []
        self.robot = None  # 마지막 영상의 로봇 자세
        self.row_done = False  # 줄 끝 (end 가 줄 끝일 때만 True, 차선 놓침은 False)
        self.boxes = []
        self.occ = []
        self.cands = []

    def scan(self, pts, robot, sensor_xy):
        """Add scan points pts (lidar at sensor_xy, robot pose robot); return the guard
        text if too close, else None.
        """
        self.track.update(pts, sensor_xy)
        self.scans += 1
        line = self.keep.line  # 주행 기준 선 (없으면 피하기 없음)
        self.keep.limit = line and side_limit(
            self.track.occupied(),
            robot,
            line,
            self.op,
            self.op.margin + self.track.cell,
            self.keep.max_a,
            self.keep.cp.turn_radius,
        )
        if self.p['guard_gap'] > 0:  # 옆은 닿기 직전 (계획 여유) 만, 앞은 guard_gap
            return guard_hit(
                pts,
                robot,
                self.op,
                self.p['slot_side'],
                self.p['guard_gap'],
                side_gap=self.op.margin,
            )
        return None

    def image(self, rgb, odom, now):
        """Process one image taken at robot pose odom (time now, s); return True when
        the slot is confirmed.
        """
        self.log, self.robot = [], odom
        # 영상 가림 = 라이다가 본 물체 칸과 그 뒤 (모양 무관, 직각 탐색과 같음)
        self.boxes = self.track.occluders(odom)
        self.map.add(rgb, odom, self.boxes)
        self.occ, self.raw = (
            self.track.occupied(),
            self.map.lines(),
        )  # 라이다가 본 물체 점 (모양 무관)
        self.lines = lines = self.lane.clean(
            self.raw, odom, self.occ
        )  # 차선보다 로봇 쪽 조각 뺌
        diag = {}
        if (
            self.keep.limit is not None and self.lane.ref is not None
        ):  # 물체를 비켜 가는 동안은
            self.lane.seen_s = float(
                self.lane.ref[0] @ np.asarray(odom[:2])
            )  # 차선 못 본 거리를 세지 않음
        if self.lane.note:  # 기준 버림 / 옮김
            self.log.append(self.lane.note)
        if self.p['lane_lost'] > 0 and self.lane.unseen(odom) > self.p['lane_lost']:
            self.end = (
                f'lane lost: lane line not seen for {self.lane.unseen(odom):.3f} m'
            )
            return False
        if self.keep.update(lines, odom):  # 처음 고른 차선 쪽 선
            self.log.append(self.keep.text(odom))
        if self.mem is not None:
            self.mem.update(lines, odom)
        cands = fuse(
            lines,
            odom,
            self.fp,
            diag=diag,
            occ=self.occ,
            mem=self.mem,
            sure=self.map.lines(sure=True),
        )
        if self.noise is not None:
            cands = self.noise.apply(cands, odom)
        done = self.check(cands, len(lines), diag, now)
        ref = (
            getattr(lines, 'lane_ref', None) is not None
        )  # 차선 기준이 정해진 뒤에만 줄 끝
        end = self.streak.update(
            row_end(lines, odom, self.fp, self.map) if ref else None
        )
        pending = (
            not done and self.last.get('spread') is not None
        )  # 확정용 후보 쌓는 중
        self.end = self.hold.update(end, pending) or (
            self.noise and self.noise.false_end(odom)
        )
        self.row_done = self.end is not None  # 빈 칸 없이 줄 끝 (탐색 END)
        return self.decide(done, cands, odom)  # 학습 정책이면 그 판단
