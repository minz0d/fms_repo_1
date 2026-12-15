"""src/pinky_wall_parking_maneuver/test/test_perp_hidden.py

직각 칸 찾기: 앞 칸 물체에 가려진 나눔 선 채우기와 후보 없는 입구 선 시험 (perp_find)

역할: 12-14 실물 N2 (앞 칸 의자가 N2 의 가까운 나눔 선을 가려 쌍이 없었음) 의 규칙을 확인한다.
      1. 본 나눔 선 하나 + 로봇 쪽 앞 칸의 물체 -> 칸 폭으로 채운 후보 (one), 빈 칸 판정은 쌍과 같음
      2. 채우지 않는 경우: 가린 물체 없음 (줄 시작 앞 빈 바닥), 그 자리를 선 없는 바닥으로 봄,
         그 사이에 본 선이 있음, clear 를 안 줌 (옛 동작)
      3. 입구 선: 후보가 있든 없든 입구 끝이 보인 나눔 선으로만 만듦, 끝이 덮인 선은 안 씀
         (12-15 젯슨 rear_1: 입구 쪽이 잘린 조각의 끝을 후보 입구로 써 70 mm 안쪽)
실행: cd ~/pinky_wall_parking && python3 -m pytest -q
        src/pinky_wall_parking_maneuver/test/test_perp_hidden.py
"""

# --- 외부 라이브러리 ---------------------------------------------------------------
import pytest  # 근사 비교

# --- 이 패키지 ---------------------------------------------------------------------
from pinky_wall_parking_maneuver.perp_find import entrance, find_perp  # 시험 대상
from test_perp_search import DEPTH, FP, Q0, W, across  # 같은 시험 줄 (오른쪽 칸)

SEEN = [across(0.65)]  # 본 나눔 선 하나 (칸 0.50 ~ 0.65 의 먼 쪽 선)
BEFORE = (0.42, -0.26)  # 앞 칸 (0.35 ~ 0.50) 의 물체 점 = 0.50 선을 가림
IN_SLOT = (0.57, -0.26)  # 채운 칸 안의 물체 점


def hidden(*args):
    """Floor never seen clear (hidden behind an object)."""
    return False


def shown(*args):
    """Floor seen with no line."""
    return True


def test_divider_hidden_behind_an_object_is_filled():
    (c,) = find_perp(SEEN, 1, W, DEPTH, FP, occ=[BEFORE], clear=hidden)
    assert c.one and c.free
    assert (c.x0, c.x1, c.cx) == pytest.approx((0.5, 0.65, 0.575))
    assert c.q0 == pytest.approx(Q0) and c.cy == pytest.approx(-(Q0 + DEPTH / 2))
    (d,) = find_perp(SEEN, 1, W, DEPTH, FP, occ=[BEFORE, IN_SLOT], clear=hidden)
    assert d.one and not d.free  # 채운 칸 안에 물체 = 찬 칸
    (e,) = find_perp(
        SEEN, 1, W, DEPTH, FP, occ=[BEFORE], seen=lambda xy: False, clear=hidden
    )
    assert not e.free  # 라이다 빛이 가운데를 아직 못 지나감


def test_left_side_row_fills_the_same_way():
    lines = [across(0.65, side=-1)]
    (c,) = find_perp(lines, -1, W, DEPTH, FP, occ=[(0.42, 0.26)], clear=hidden)
    assert c.one and c.free and c.cy == pytest.approx(Q0 + DEPTH / 2)


def test_not_filled_without_a_reason():
    assert find_perp(SEEN, 1, W, DEPTH, FP, occ=[BEFORE]) == []  # clear 없음 = 옛 동작
    assert find_perp(SEEN, 1, W, DEPTH, FP, clear=hidden) == []  # 가린 물체 없음
    assert find_perp(SEEN, 1, W, DEPTH, FP, occ=[IN_SLOT], clear=hidden) == []
    assert find_perp(SEEN, 1, W, DEPTH, FP, occ=[BEFORE], clear=shown) == []  # 바닥 봄
    lines = [across(0.55), across(0.65)]  # 그 사이에 본 선 (간격은 칸 폭 아님)
    assert find_perp(lines, 1, W, DEPTH, FP, occ=[(0.45, -0.26)], clear=hidden) == []


def test_pair_is_not_doubled_and_the_hidden_place_is_asked():
    asked = []

    def clear(p, e, dist):
        asked.append((p, e, dist))
        return False

    lines = [across(0.5), across(0.65)]
    (c,) = find_perp(lines, 1, W, DEPTH, FP, occ=[BEFORE], clear=clear)
    assert not c.one  # 쌍 하나뿐: 0.50 선 앞 칸 (0.20 ~ 0.35) 엔 가린 물체가 없음
    asked.clear()
    find_perp(SEEN, 1, W, DEPTH, FP, occ=[BEFORE], clear=clear)
    (p, e, dist) = asked[0]  # 빠진 선 자리: 입구 끝에서 칸 안쪽으로 본 선 길이만큼
    assert p == pytest.approx((0.5, -Q0)) and e == (0.0, -1)
    assert dist == pytest.approx(DEPTH)


def test_entrance_without_candidates_uses_seen_divider_ends():
    x, y, yaw = entrance(SEEN, [], 1, FP, shown)
    assert (x, y, yaw) == pytest.approx((0.65, -Q0, 0.0))
    assert entrance(SEEN, [], 1, FP, hidden) is None  # 입구 끝이 덮였을 수 있음
    assert entrance(SEEN, [], 1, FP) is None  # clear 없음 = 옛 동작
    pair = [across(0.5), across(0.65)]
    cands = find_perp(pair, 1, W, DEPTH, FP)
    assert entrance(pair, cands, 1, FP) == pytest.approx((0.575, -Q0, 0.0))  # 옛 동작
    assert entrance(pair, cands, 1, FP, hidden) is None  # 후보가 있어도 끝을 봐야 함


def test_entrance_skips_a_divider_cut_on_the_lane_side():
    cut = Q0 + 0.07  # 입구 쪽 70 mm 를 못 본 조각 (rear_1: 44 mm 조각)
    lines = [across(0.5, q0=cut, q1=cut + 0.044), across(0.65)]

    def end_seen(p, e, dist):  # 잘린 조각의 끝 앞은 아직 선 (못 봄)
        return p[1] == pytest.approx(-Q0)

    cands = find_perp(lines, 1, W, DEPTH, FP)
    assert cands[0].q0 == pytest.approx(Q0)  # 후보 입구 = 가까운 끝 (min) 은 맞음
    assert entrance([lines[0]], [], 1, FP, end_seen) is None  # 조각 하나뿐 = 선 없음
    x, y, _ = entrance(lines, cands, 1, FP, end_seen)
    assert (x, y) == pytest.approx((0.65, -Q0))  # 끝을 본 선만
    one = find_perp([lines[0]], 1, W, DEPTH, FP, occ=[(0.27, -0.26)], clear=hidden)
    assert one[0].q0 == pytest.approx(cut)  # 채운 후보는 잘린 끝을 입구로 씀
    assert entrance([lines[0]], one, 1, FP, end_seen) is None  # 그 입구는 안 씀
