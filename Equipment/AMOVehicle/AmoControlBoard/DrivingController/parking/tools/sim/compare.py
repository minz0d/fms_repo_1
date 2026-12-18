"""tools/sim/compare.py - 두 시뮬 묶음 결과 (table.csv) 를 조건별로 나란히 놓기 (예전 규칙 대 새 규칙)

역할: run_cases.sh 가 남긴 <폴더>/table.csv 두 개 (기준, 비교) 를 조건 (이름에서 _<회> 뺀 것) 별로 묶어 성공 수, 최종 위치
      (정답 칸 안 x / y mm, 방향 deg) 평균 ± 표준편차, 주행 시간 (lot s) 을 나란히 적는다 (lot_summary 와 같은 성공
      규칙·계산). 기준 = 줄 선택 룰 (lot_rows.sh), 비교 = 차로 가운데 주행 (lot_center.sh) 처럼 같은 지표로
      학습 모델과도 비교하기 위한 표. 같은 이름끼리 맞춤, 한쪽에만 있는 조건 (새 묶음의 N5_f 등) 은 그쪽만 적음.
      주의: N1_A_f 는 두 묶음의 정답 칸이 다름 (lot_rows N1, lot_center A = 먼저 닿는 칸)
실행: python3 tools/sim/compare.py runs/rows_base runs/center [결과.md]
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import csv  # 표 읽기
import re  # 이름에서 회차 떼기
import sys  # 인자
from pathlib import Path  # 폴더

# --- 이 폴더 -----------------------------------------------------------------------
from lot_summary import num, ok, stat  # 성공 규칙, 평균 ± 편차


def groups(folder):
    """Return {case: (header, rows)} of folder/table.csv."""
    with open(Path(folder) / 'table.csv', newline='') as f:
        h, *rows = list(csv.reader(f))
    out = {}
    for r in rows:
        out.setdefault(re.sub(r'_\d+$', '', r[0]), (h, []))[1].append(r)
    return out


def cell(g):
    """Return (ok/n, end x/y/yaw, lot s) text of one case group, or dashes."""
    if g is None:
        return '-', '-', '-'
    h, rows = g
    good = [r for r in rows if ok(r, h)]
    end = [r[h.index('end x/y/yaw (truth)')].split('/') for r in good]
    pos = ' / '.join(stat([num(e[i]) for e in end if len(e) == 3]) for i in range(3))
    return (
        f'{len(good)}/{len(rows)}',
        pos,
        stat([num(r[h.index('lot s')]) for r in good]),
    )


def main():
    base, new = groups(sys.argv[1]), groups(sys.argv[2])
    head = ('case', 'base ok', 'new ok', 'base end x/y/yaw', 'new end x/y/yaw')
    head += ('base lot s', 'new lot s')
    lines = [
        '| ' + ' | '.join(head) + ' |',
        '|' + '---|' * len(head),
    ]
    for name in list(base) + [n for n in new if n not in base]:
        b, n = cell(base.get(name)), cell(new.get(name))
        lines.append(
            f'| {name} | {b[0]} | {n[0]} | {b[1]} | {n[1]} | {b[2]} | {n[2]} |'
        )
    text = '\n'.join(lines)
    print(text)
    if len(sys.argv) > 3:
        Path(sys.argv[3]).write_text(text + '\n')


if __name__ == '__main__':
    main()
