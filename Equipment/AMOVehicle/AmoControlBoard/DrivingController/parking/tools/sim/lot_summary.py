"""tools/sim/lot_summary.py - 주차장 주행 묶음 결과를 조건별로 묶어 성공 수와 평균 ± 표준편차 (비교 기준표)

역할: table.py 의 행 (회차마다 한 줄) 을 조건 (이름에서 _<회> 뺀 것) 별로 묶는다. 룰베이스 (0 단계) 와 나중 학습 모델을
      같은 묶음·지표로 비교하기 위한 표 (benchmark_rules: 성공, 선 침범, 최종 위치·각도 오차, 시간, 반복 평균 ± 편차).
      성공 = 이름이 full, _full, _exit 이면 lot 상태 EXITED (다 찬 줄 -> U 턴·출구, 갈 수 있는 빈 칸 없음),
      아니면 평가 DONE + lot 상태 PARKED (12-15: lot_rows 의 full 이 _full 로 안 끝나 늘 0 으로 셌음).
      평균은 성공한 회차의 값만 (실패 회차는 성공 수에만 들어감)
실행: 라이브러리 (table.py 가 부름)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import re  # 이름에서 회차 떼기
import statistics  # 평균, 표준편차

COLS = (
    ('end x mm', 0),
    ('end y mm', 1),
    ('end yaw deg', 2),
)  # 최종 자세 (정답) 칸 안 값
HEAD = ('case', 'ok/n', 'end x mm', 'end y mm', 'end yaw deg', 'intr mm', 'lot s')


def num(v):
    try:
        return float(v)
    except ValueError:
        return None


def exits(name):
    """Return True if the case expects EXITED (name full, *_full or *_exit)."""
    return name == 'full' or name.endswith(('_full', '_exit'))


def ok(r, h):
    """Return True if the run row r (columns h) succeeded."""
    name, lot = re.sub(r'_\d+$', '', r[h.index('case')]), r[h.index('lot')]
    if exits(name):
        return lot == 'EXITED'
    return r[h.index('result')].startswith('DONE') and lot == 'PARKED'


def stat(vals):
    vals = [v for v in vals if v is not None]
    if not vals:
        return '-'
    sd = statistics.stdev(vals) if len(vals) > 1 else 0.0
    return f'{statistics.mean(vals):+.1f} ± {sd:.1f}'


def summary(h, rows):
    """Return the per-case summary table text for table rows (h = header)."""
    groups = {}
    for r in rows:
        groups.setdefault(re.sub(r'_\d+$', '', r[h.index('case')]), []).append(r)
    out = [HEAD]
    for name, rs in groups.items():
        good = [r for r in rs if ok(r, h)]
        end = [r[h.index('end x/y/yaw (truth)')].split('/') for r in good]
        cols = [stat([num(e[i]) for e in end if len(e) == 3]) for _, i in COLS]
        out.append(
            (
                name,
                f'{len(good)}/{len(rs)}',
                *cols,
                stat([num(r[h.index('intr')]) for r in good]),
                stat([num(r[h.index('lot s')]) for r in good]),
            )
        )
    w = [max(len(str(r[i])) for r in out) for i in range(len(HEAD))]
    return '\n'.join(
        '  '.join(str(v).ljust(w[i]) for i, v in enumerate(r)) for r in out
    )
