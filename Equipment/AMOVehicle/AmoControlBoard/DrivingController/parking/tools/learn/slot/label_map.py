#!/usr/bin/env python3
"""tools/learn/slot/label_map.py - 실물 주차장 녹화에 도면 기반 선 정답을 입혀 학습 자료로 저장

역할: bag 마다 탐색 구간을 룰로 다시 돌려 (label_run.replay) 영상을 모으고, 그 주행의 선 지도
      (LineMap.lines) 를 v28 도면에 맞춘 (x, y, yaw) 하나로 (map_fit.fit) 영상마다 도면 선 (도면 yaml 의
      선 폭) 을 그린다. 두 단계: 자리 고르기 = 전체 선 (나눔 선까지 써서 앞뒤 자리 구분), 마무리 = 고른
      자세에서 믿을 거리 안 선만으로 작은 한도 안 다시 맞춤 (near_fit, 먼 선 = 기울기 오차 큼; 점이
      fit_min 보다 적거나 못 맞추면 고른 자세 그대로).
      룰이 본 선과 상관없는 정답 (룰이 놓친 선도 1, 판 이음매·걸레받이·반사도 0).
시작값 후보 (map_pick): 녹화 odom (지도 출발 = 입구 화살표 꼬리) + 지도에서 가장 긴 선들을 도면의 긴 주차 선
      (long_seg 이상, 줄 종류 무관) 위에 놓고 slide 간격으로 민 자세 (룰 확정 칸과 무관, odom 과 같은 쪽 방향만).
고르기: 맞은 비율이 가장 높은 자리. other_gap 넘게 떨어진 다른 자리도 amb 안으로 맞으면 odom 시작값에
      other_gap 안으로 가까운 자리 하나만 인정, 아니면 AMBIG.
      잔차가 fit_max 를 넘거나 맞은 비율이 inlier_min 아래면 FIT_BAD.
가림: 주행 동안 라이다로 쌓은 물체 칸 (탐색과 같은 occluders) 을 높이 obj_h, 옆 obj_grow 넓혀 영상마다 가린
      바닥 = 정답 없음 (색 무관; 늦게 본 물체도 앞 영상에 적용). 입력 hidden 은 탐색과 같게 둠.
      그 뒤에도 둘레 바닥 중앙값보다 어두운 선 칸 = 라이다가 못 본 (낮은) 물체에 가린 선 -> 정답 없음
      (dark 에 저장, 겹친 그림에 노랑). 한계: 낮은 흰 물체가 가린 선은 못 거름.
장마다: 주행 하나의 자세에서 시작해 그 장의 룰 선 칸 (믿을 거리 안) 으로 frame_gates·frame_turn 안만 다시
      맞추고 (map_fit.refine, odom 밀림 몫), 보정을 앞뒤 frame_win 장의 중앙값으로 고르게 함 (map_pick.smooth,
      맞추지 못한 장도 이웃 보정을 받음). 중앙값에서 frame_jump 넘게 벗어난 장은 진행 줄에 번호.
출력: <out>/real_map/<bag 이름>.npz = gray, hidden, rule, label (label_real 과 같은 키), result,
      dark (어두워 뺀 선 칸), pose (장별 도면 자세 x, y, yaw),
      fit (x, y, yaw, 잔차 m, 맞은 비율, odom 시작값에서 옮긴 거리 m)
진행: bag 마다 한 줄 = 결과, 고른 시작값, 잔차, 맞은 비율 (다른 자리), odom 과 차이, 룰 확정 칸이 놓인 도면 칸,
      가까운 선 마무리로 옮긴 mm / deg,
      룰 선 중 도면 선 위 비율, 도면 선 중 룰이 본 비율, 어두워 뺀 선 칸 비율 (장 평균), 많이 빠진 장 번호,
      다시 맞춘 장 비율, 장별 보정 중앙·최대 mm, 튀는 장 번호
실행: python3 tools/learn/slot/label_map.py ~/real_bags_lot/2026-12-11/*_lot_*/
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import math  # 각도
import os  # 경로
import sys  # 인자

# --- 외부 라이브러리 ---------------------------------------------------------------
import numpy as np  # 배열

# --- 로컬 ---------------------------------------------------------------------
from synth_data import REPO, load_cfg  # 저장소 경로 (src 경로도 넣음), 설정

# isort: split
from label_run import replay, run_bags  # noqa: E402  녹화 재생, bag 반복
from map_fit import (  # noqa: E402
    Plan,
    bands,
    dark_lines,
    fit,
    label,
    points,
    refine,
    segments,
    settle,
)
from map_pick import choose, slot_of, smooth, starts  # noqa: E402  시작값·고르기
from pinky_wall_parking_maneuver.lot_map import load_lot  # noqa: E402
from pinky_wall_parking_maneuver.pose_math import relative  # noqa: E402
from pinky_wall_parking_vision.line_slot import occluder_mask, top_view  # noqa: E402
from pinky_wall_parking_vision.map_math import compose  # noqa: E402


def hidden_by_objects(core, odom, lm, mc):
    """Return ground-grid cells hidden by every object the lidar saw in the run."""
    g = mc['obj_grow']
    boxes = [
        (x, y, yaw, hl + g, hw + g, mc['obj_h'])
        for x, y, yaw, hl, hw, _ in core.track.occluders(odom)
    ]
    return top_view(occluder_mask(boxes, lm.cam, lm.lp), lm.cam, lm.lp) > 0


def near_fit(plan, lm, pose, mc):
    """Return (pose, note): the chosen pose fitted again with the lines seen within
    the sure range only (far lines carry the camera tilt error), within the small
    gates; the pose stays when those lines have fewer than fit_min points or the
    fit fails.
    """
    pts = points(lm.lines(sure=True), mc['step'], lm.lp.min_len)
    if len(pts) < mc['fit_min']:
        return pose, f'가까운 선 마무리 안 함 (점 {len(pts)})'
    p = settle(plan, pts, pose, mc)
    if p is None:
        return pose, '가까운 선 마무리 못 맞춤 (한도 밖)'
    move = math.dist(p[:2], pose[:2]) * 1000
    turn = math.degrees(math.remainder(p[2] - pose[2], 2 * math.pi))
    return p, f'가까운 선 마무리 {move:.1f} mm / {turn:.2f} deg'


def label_bag(bag, cfg, plan, names, lot):
    """Return (progress text, data dict) of one bag."""
    mc, lab = cfg['map'], cfg['label']
    ev, res, core, seen = replay(bag, cfg)
    if core is None or not seen:
        return res['result'], {}
    lm = core.map
    first = tuple(
        float(v) for v in ev['odom'][0][1:4]
    )  # 녹화 첫 odom = 출발 자리 (추정)
    init = compose(lot.start, relative(first, res['start']))
    lines = lm.lines()  # 자리 고르기 = 전체 선 (나눔 선까지 = 앞뒤 자리 구분)
    pts = points(lines, mc['step'], lm.lp.min_len)
    args = (mc['gates'], mc['iters'], mc['tol'])
    tries = [
        (n, *fit(plan, pts, p0, *args))
        for n, p0 in starts(plan, names, lines, init, mc)
    ]
    pick, other, note = choose(tries, init, mc)
    if pick is None:
        return (
            f'AMBIG 맞은 비율 {max(q[3] for q in tries):.2f} = 다른 자리 {other:.2f}',
            {},
        )
    name, pose, err, share = pick
    moved = math.dist(pose[:2], init[:2])
    turn = math.degrees(math.remainder(pose[2] - init[2], 2 * math.pi))
    head = (
        f'{res["result"]}, 시작값 {name}{note}, 맞춤 잔차 {err * 1000:.1f} mm, 맞은 비율 '
        f'{share:.2f} (다른 자리 {other:.2f}), odom 과 차이 {moved * 1000:.0f} mm / '
        f'{turn:.1f} deg, 확정 칸 = 도면 {slot_of(core, pose, lot)}'
    )
    fitinfo = np.array([*pose, err, share, moved])
    if err > mc['fit_max'] or share < mc['inlier_min']:
        return f'FIT_BAD {head}', {'fit': fitinfo}
    pose, near = near_fit(plan, lm, pose, mc)
    head, fitinfo[:3] = f'{head}, {near}', pose
    starts_ = [compose(pose, fp) for _, fp, *_ in seen]  # 주행 자세로 본 장별 자세
    deltas = []  # 장별 다시 맞춤 보정 (로봇 기준), 못 맞추면 None
    for q, p in zip(seen, starts_, strict=True):
        f = refine(plan, q[4], lm.lp, p, mc, lm.sure)
        deltas.append(None if f is None else relative(p, f))
    fixes, odd = smooth(deltas, mc['frame_win'], mc['frame_jump'])
    out = {k: [] for k in ('gray', 'hidden', 'rule', 'label', 'dark', 'pose')}
    win = round(mc['floor_win'] / lm.lp.res)
    band = bands(lm.lp, lm.cam, seen[0][2].shape, mc['band'], mc['tilt_err'])
    for (odom, _, gray, hidden, rule), p, fix in zip(seen, starts_, fixes, strict=True):
        fpose = compose(p, fix)  # 장별 보정 (앞뒤 장 중앙값)
        geo = hidden | hidden_by_objects(core, odom, lm, mc)
        args = (gray.shape, lm.lp, band, geo, lab['ignore'])
        y = label(plan, fpose, *args)
        dark = dark_lines(y, gray, win, mc['median_step'])
        y[dark] = lab['ignore']  # 라이다가 못 본 물체에 가린 선 (빼기만 함)
        for k, v in zip(out, (gray, hidden, rule, y, dark, fpose), strict=True):
            out[k].append(v)
    y, r = np.array(out['label']), np.array(out['rule'])
    on = np.sum(r & (y == 1)) / max(np.sum(r & (y != lab['ignore'])), 1)
    got = np.sum(r & (y == 1)) / max(np.sum(y == 1), 1)
    dk = np.array(out['dark']).sum((1, 2))
    lost = dk / np.maximum(dk + (y == 1).sum((1, 2)), 1)  # 장마다 빠진 선 칸 비율
    many = np.flatnonzero(lost > mc['dark_max']).tolist()
    shift = np.hypot(fixes[:, 0], fixes[:, 1]) * 1000  # 장별 보정 크기 (mm)
    fix, big = np.median(shift), shift.max()
    text = (
        f'룰 선 중 도면 선 위 {on:.2f}, 도면 선 중 룰이 본 {got:.2f}, 어두워 뺀 선 칸 '
        f'{lost.mean():.2f} (장 평균), {mc["dark_max"]:.0%} 넘게 빠진 장 {many}, 장마다 다시 '
        f'맞춘 장 {np.mean([q is not None for q in deltas]):.2f}, 보정 중앙 {fix:.1f} / '
        f'최대 {big:.1f} mm, 튀는 장 {odd}'
    )
    return f'{head}, {text}', {**out, 'fit': fitinfo}


def main(bags):
    cfg = load_cfg()
    mc = cfg['map']
    lot = load_lot(os.path.join(REPO, mc['lot']))
    scene = os.path.join(REPO, os.path.dirname(mc['lot']), lot.scene)
    hard, weak, names = segments(scene, mc['soft'])
    plan = Plan(hard, weak, mc['res'], mc['pad'])
    out = os.path.join(REPO, cfg['out'], 'real_map')
    run_bags(bags, out, lambda bag: label_bag(bag, cfg, plan, names, lot))


if __name__ == '__main__':
    main(sys.argv[1:])
