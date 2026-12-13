"""tools/learn/cand_outcome.py - 확정한 칸 오차 -> 주차 결과 (빠른 환경용)

역할: 확정 칸 (기억 평균) 이 정답에서 앞뒤 ea, 옆 ec (m) 틀렸을 때의 주차 결과: 계획 실패, 칸 선 침범 (mm,
      경로 중 최대 + 연석 넘음), 참 이웃과 닿음, 끝 오차. 경로 계산으로 만든 표 (outcome_table.py ->
      runs/learn/outcome_table.json, 만든 자료라 저장소에 안 넣음) 에서 장면·기어별로
      가장 가까운 격자 값을 쓴다. 격자 밖 오차는 끝 값에 넘은 만큼 침범을 더함 (추정).
      표가 없으면 임시 모양 (config outcome slack).
장면 이름 = 뒤·앞 이웃 상태 (config table scenes 와 같은 값: 1 찬 칸, 0 빈 칸, -1 줄 끝).
실행: 라이브러리 (par_env)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import json  # 표
import os  # 경로

HERE = os.path.dirname(os.path.abspath(__file__))
TABLE = os.path.join(HERE, '../../runs/learn/outcome_table.json')
_rows = None


def table():
    """Return {(scene, gear): [rows]} from the outcome table, or {} if missing."""
    global _rows
    if _rows is None:
        _rows = {}
        if os.path.exists(TABLE):
            with open(TABLE) as f:
                for r in json.load(f):
                    _rows.setdefault((r['scene'], r['gear']), []).append(r)
        else:
            print(
                f'주의: {TABLE} 없음 -> 임시 모양 (outcome_table.py 먼저)', flush=True
            )
    return _rows


def scene_of(states, cfg):
    """Return the table scene for neighbor states (rear, front); an empty rear neighbor
    (a slot past a free one) uses the occupied one (more constrained, 추정).
    """
    want = [1 if s == 0 and i == 0 else s for i, s in enumerate(states)]
    for name, st in cfg['table']['scenes'].items():
        if list(st) == want:
            return name
    return None


def outcome(ea, ec, gear, cfg, states=None):
    """Return {'plan_fail', 'intr_mm', 'hit', 'end_x_mm', 'end_y_mm'} for slot error
    (ea, ec) m with neighbor states (rear, front).
    """
    rows = table().get((scene_of(states, cfg), gear)) if states else None
    if not rows:
        o = cfg['outcome']
        intr = max(0.0, abs(ea) - o['slack_along']) + max(
            0.0, abs(ec) - o['slack_across']
        )
        return {'plan_fail': False, 'intr_mm': round(intr * 1000, 2), 'hit': False,
                'end_x_mm': ea * 1000, 'end_y_mm': ec * 1000}  # fmt: skip
    a, c = ea * 1000, ec * 1000
    r = min(rows, key=lambda q: abs(q['ea_mm'] - a) + abs(q['ec_mm'] - c))
    if r['plan_fail']:
        return {
            'plan_fail': True,
            'intr_mm': 0.0,
            'hit': False,
            'end_x_mm': a,
            'end_y_mm': c,
        }
    over = max(0.0, abs(a) - abs(r['ea_mm'])) + max(0.0, abs(c) - abs(r['ec_mm']))
    return {
        'plan_fail': False,
        'intr_mm': round(
            r['intr_mm'] + r['curb_mm'] + (over if r['intr_mm'] > 0 else 0.0), 2
        ),
        'hit': bool(r['hit']),
        'end_x_mm': a,
        'end_y_mm': c,
    }
