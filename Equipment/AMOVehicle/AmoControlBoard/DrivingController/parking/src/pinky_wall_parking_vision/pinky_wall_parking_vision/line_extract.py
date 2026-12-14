"""src/pinky_wall_parking_vision/pinky_wall_parking_vision/line_extract.py

바닥 칸 선 픽셀 뽑기 (대비 / 색) + 한 장 검출

역할: 앞 카메라 영상에서 바닥 칸 선을 위에서 본 격자 (line_slot.top_view) 의 선 칸 마스크로 뽑는다. ROS 미사용.
방법: (차선 검출의 표준 구성: 바닥 역투영 (IPM) -> 가는 띠 형태 필터 -> 문턱)
      mode contrast (기본): 바닥과 선의 색에 관계없이 밝기 대비만으로 찾는다
        1. 회색조 영상을 바닥 격자로 역투영 (가장 가까운 픽셀, 색 방식 마스크와 같은 격자): 바닥 좌표에서 선 폭이
           거리와 관계없이 일정 (선형 보간은 먼 선을 번지게 해 Hough 조각이 기울어짐).
           화면 밖 칸은 가장 가까운 화면 안 칸의 값, 이웃 차 칸은 바닥 밝기로 채우고 그 칸의 필터 응답은 버림:
           시야 가장자리에 잘린 넓은 덩어리 (판 밖 바닥의 쐐기 끝) 가 가는 띠로 보이지 않음. 이웃 차 칸까지 가까운 값으로
           채우면 차에 닿은 선이 차 쪽으로 늘어나 넓어짐. 한계: 시야 가장자리를 따라 가는 선은 못 찾음
        2. top-hat (주변보다 밝은 가는 띠) / black-hat (어두운 가는 띠), 필터 폭 line_max:
           그보다 넓은 덩어리 (검은 핑키 차체, 큰 그림자, 판 바깥) 는 선이 아님.
           넓은 덩어리의 경계 (가는 띠를 지운 그림에서 step 칸 안의 밝기 변화가 그 칸 띠 대비의 edge 배 이상) 의 응답은 버림:
           격자에 비스듬한 경계 (판 가장자리) 의 계단 칸이 점선처럼 남아 직선으로 잡히던 것을 막음 (step 0 = 끔)
        3. 문턱 = max(바닥 잡음 기준, half x 가장 뚜렷한 선 대비 (잡음 기준을 넘는 칸의 peak_pct 백분위)) 이상 = 선:
           대비가 큰 선 (흰 / 검정) 도 선 가장자리의 섞인 픽셀까지 넓어지지 않음 (반값 폭).
           바닥 잡음 기준 = 응답의 중간값 + noise_k x 퍼짐 (MAD, 최소 밝기 1 단계): 밝기 절대값 (이전 40) 대신
           그 영상의 바닥 무늬·잡음보다 얼마나 튀는지로 정함 (조명·노출이 바뀌어도 같은 기준).
           1호기 실물 (검은 판, 2026-12-01): 퍼짐 3.0~4.4 -> 기준 26~38, 흰 선 대비 약 79
           polarity auto = 밝은 띠 / 어두운 띠를 따로 뽑아 긴 띠 (score_len 이상 덩어리의 길이 합) 가 많은 쪽으로 정함,
           긴 띠가 없으면 (또는 같으면) 가장 뚜렷한 띠 대비가 큰 쪽. dark / bright / both 고정 가능.
           바닥 밝기 절대값 (이전 128 기준) 으로 정하면 실물에서 뒤집힘: 검은 판이 조명 반사·자동 노출로
           회색조 166 으로 찍혀 흰 선을 버림 (2026-12-01 1호기)
           이웃 차 칸을 채우는 바닥 밝기 = 로봇 바로 앞 주행 경로 (앞 ref_x, 좌우 ref_y) 의 중간 밝기 (비어 있으면 보인 칸
           전체)
      mode color: 채도 높은 파란 픽셀 (line_slot.line_mask, 이전 방식, 비교용)
      이웃 차 (boxes, 라이다 OBB) 가 덮는 픽셀은 두 방식 모두 뺀다 (line_slot.occluder_mask)
      4. 영상 좌우 끝 띠 (edge_px) 안에만 있고 화면 테두리 방향 (바닥에서 약 +-28 deg) 과 edge_deg 안으로 나란한 조각은
         버림 (drop_border_streaks): 실물 1호기 (2026-12-07 AC_B_f 1, 2 회차) 에서 화면 끝의 조명 반사 +
         주변 어두움 (비네팅) 이 밝기 3~6 단계의 약한 밝은 둔덕을 만들어, 극성이 bright 로 바뀐 장에서 비스듬한 가짜 선이 되어 탐색이
         칸 쪽으로 꺾임. 끝 띠를 통째로 버리면 화면 끝으로 들어오는 진짜 칸 선 (차선 쪽, 연석) 까지 잘려 테두리와 나란한 조각만 버림
      영상은 맨 앞에서 cam.rectify 로 렌즈 왜곡을 편다 (실물 보정 파일, 시뮬 카메라는 그대로)
실행: 라이브러리 (line_map.LineMap.add, test_line_extract / test_line_slot 에서 호출)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
from dataclasses import dataclass  # 파라미터 묶음

# --- 외부 라이브러리 ---------------------------------------------------------------
import cv2  # 색 변환, 형태 필터
import numpy as np  # 배열

from pinky_wall_parking_vision.border_streaks import drop_border_streaks

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_vision.camera_model import Camera  # 카메라 모델
from pinky_wall_parking_vision.line_fit import fit_lines  # 직선 맞춤
from pinky_wall_parking_vision.line_slot import (
    LineParams,  # 검출 파라미터
    find_slots,  # 칸 조건
    line_mask,  # 파란 픽셀 (color)
    occluder_mask,  # 이웃 차 영역
    top_view,  # 바닥 역투영
)
from pinky_wall_parking_vision.top_input import top_gray  # 선 뽑기 입력


@dataclass
class ExtractParams:
    mode: str = 'contrast'  # contrast / color
    polarity: str = 'auto'  # auto / dark / bright / both
    line_max: float = 0.030  # 선 최대 폭 = 필터 폭 (m)
    noise_k: float = 8.0  # 선 대비 최소 = 바닥 잡음의 이 배수
    ref_x: tuple = (0.10, 0.25)  # 바닥 밝기 영역: 앞 (m)
    ref_y: float = 0.05  # 바닥 밝기 영역: 좌우 (m)
    half: float = 0.35  # 문턱 = 가장 뚜렷한 선 대비의 이 비율
    step: int = 5  # 넓은 덩어리 경계 판정 창 (칸, 0 = 끔)
    peak_pct: float = 90.0  # 가장 뚜렷한 선 대비 (잡음 넘는 칸 백분위)
    edge: float = 0.5  # 경계 판정: 바닥 계단 / 띠 대비
    score_len: float = 0.10  # 극성 판단: 긴 띠 최소 길이 (m)
    edge_px: int = 64  # 영상 좌우 끝 띠 폭 (px, 0 = 끔)
    edge_in: float = 0.9  # 조각이 끝 띠 안에 든 비율 이상이면
    edge_deg: float = 10.0  # 화면 테두리 방향과 이 각도 안이면 버림
    edge_len: float = 0.05  # 그 방향 길이 이상, 폭의 3 배 이상 (m)


def stripes(gray, hidden, op, kernel, xp):
    """Return (thin-stripe response, noise floor) of gray (op MORPH_OPEN = bright,
    MORPH_CLOSE = dark stripes).
    """
    base = cv2.morphologyEx(gray, op, kernel)  # 가는 띠를 지운 바닥
    hat = cv2.absdiff(gray, base)  # top-hat / black-hat
    floor = noise_floor(hat, hidden, xp)  # 경계를 버리기 전 응답으로 잼
    if xp.step > 0:  # 넓은 덩어리의 경계는 선이 아님
        box = np.ones((xp.step, xp.step), np.uint8)
        edge = cv2.morphologyEx(base, cv2.MORPH_GRADIENT, box)  # 바닥 계단 크기
        hat[edge >= np.maximum(hat * xp.edge, 1)] = 0  # 띠 대비의 edge 배 이상이면 경계
    hat[hidden] = 0
    return hat, floor


def noise_floor(resp, hidden, xp):
    """Return the smallest response that counts as a line: median + noise_k x robust
    spread of the floor.
    """
    v = resp[~hidden].astype(np.float32)
    if not v.size:
        return 255.0
    med = float(np.median(v))
    return med + xp.noise_k * max(
        1.4826 * float(np.median(np.abs(v - med))), 1.0
    )  # 퍼짐 최소 = 밝기 1 단계


def peak(resp, floor, hidden, xp):
    """Return the contrast of the clearest stripe (peak_pct percentile of the cells
    above the noise floor).
    """
    v = resp[~hidden & (resp >= floor)]
    return float(np.percentile(v, xp.peak_pct)) if v.size else 0.0


def cut(resp, floor, hidden, xp):
    """Return the uint8 mask (255 = line cell) of response resp at max(noise floor, half
    x peak).
    """
    return np.where(
        resp >= max(floor, xp.half * peak(resp, floor, hidden, xp)), 255, 0
    ).astype(np.uint8)


def long_stripes(mask, min_cells):
    """Return the summed extent (cells) of connected blobs at least min_cells long: how
    line-like the mask is.
    """
    stats = cv2.connectedComponentsWithStats(mask, connectivity=8)[2][1:]  # 배경 뺌
    ext = (
        np.maximum(stats[:, cv2.CC_STAT_WIDTH], stats[:, cv2.CC_STAT_HEIGHT])
        if len(stats)
        else np.zeros(0)
    )
    return int(ext[ext >= min_cells].sum())


def line_top(rgb, occ, cam, lp, xp):
    """Return the uint8 top-view mask (255 = line cell) of one RGB image; occ = pixels
    covered by neighbor cars.
    """
    rgb = cam.rectify(rgb)  # 렌즈 왜곡 펴기 (없으면 그대로)
    if xp.mode == 'color':
        mask = line_mask(rgb, lp)
        mask[occ > 0] = 0
        return top_view(mask, cam, lp)
    gray, seen, cars = top_gray(rgb, occ, cam, lp)  # 바닥 그림, 화면 안, 이웃 차
    hidden = cars | ~seen
    r0, r1 = int((lp.side - xp.ref_y) / lp.res), int((lp.side + xp.ref_y) / lp.res) + 1
    c0, c1 = int(xp.ref_x[0] / lp.res), int(xp.ref_x[1] / lp.res) + 1
    ref = gray[r0:r1, c0:c1][~hidden[r0:r1, c0:c1]]  # 로봇 바로 앞 주행 경로
    floor = (
        np.median(ref)
        if ref.size
        else (np.median(gray[~hidden]) if (~hidden).any() else 0)
    )  # 바닥 밝기
    gray[cars] = floor  # 이웃 차 = 바닥 (차에 닿은 선을 늘리지 않음)
    if (~seen).any() and seen.any():  # 화면 밖 = 가장 가까운 화면 안 칸 값
        lab = cv2.distanceTransformWithLabels(
            (~seen).astype(np.uint8), cv2.DIST_L2, 3, labelType=cv2.DIST_LABEL_PIXEL
        )[1]
        src = np.zeros(lab.max() + 1, gray.dtype)
        src[lab[seen]] = gray[seen]
        gray = src[lab]
    k = int(xp.line_max / lp.res) | 1  # 필터 폭 (칸, 홀수)
    kernel = cv2.getStructuringElement(cv2.MORPH_RECT, (k, k))
    hats = {
        'dark': stripes(gray, hidden, cv2.MORPH_CLOSE, kernel, xp),
        'bright': stripes(gray, hidden, cv2.MORPH_OPEN, kernel, xp),
    }  # 극성 -> (응답, 잡음 기준)
    if xp.polarity == 'both':
        (dark, fd), (bright, fb) = hats['dark'], hats['bright']
        return drop_border_streaks(
            cut(np.maximum(dark, bright), max(fd, fb), hidden, xp), cam, lp, xp
        )
    if xp.polarity != 'auto':
        return drop_border_streaks(cut(*hats[xp.polarity], hidden, xp), cam, lp, xp)
    tops = {pol: cut(hat, floor, hidden, xp) for pol, (hat, floor) in hats.items()}
    score = {
        pol: long_stripes(top, int(xp.score_len / lp.res)) for pol, top in tops.items()
    }
    if score['dark'] == score['bright']:  # 긴 띠 없음 (또는 같음): 대비 큰 쪽
        score = {
            pol: peak(hat, floor, hidden, xp) for pol, (hat, floor) in hats.items()
        }
    return drop_border_streaks(
        tops[max(score, key=score.get)], cam, lp, xp
    )  # 긴 띠가 많은 쪽 = 선


def detect(rgb, cam=None, lp=None, boxes=None, xp=None):
    """Return (SlotRect list, merged lines, top-view mask) for one RGB image (boxes =
    neighbor cars, base).
    """
    cam, lp, xp = cam or Camera(), lp or LineParams(), xp or ExtractParams()
    occ = occluder_mask(boxes or [], cam, lp)
    top = line_top(rgb, occ, cam, lp, xp)
    lines = fit_lines(top, lp)
    return find_slots(lines, lp), lines, top
