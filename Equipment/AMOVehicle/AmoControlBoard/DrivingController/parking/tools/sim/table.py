"""tools/sim/table.py - 시뮬 실행 로그 폴더에서 결과 표 만들기

역할: run_cases.sh 가 남긴 <이름>_<회>.log 마다 한 줄:
      결과 (평가 DONE / STOP / FAIL 먼저, 없으면 탐색 END·FAIL, 정답 아닌 칸에 주차하면 parked, not the
      truth slot), 탐색 시간 (벽시계 s, CRUISE -> STOP), 경로 생성 시간 (시뮬 s, "plan ok in"),
      찾은 칸 오차 (정답),
      기어 수, 주행 끝 방향 (odom), 자세 맞춤마다 방향 (odom), 최종 위치 (정답), 칸 선 침범 (정답),
      이웃 최소 거리, 실제 배속 (브리지가 10 s 마다 찍는 값의 평균)
      주차장 주행 (lot_drive) 로그면 lot (마지막 상태), lot s (시작 -> 마지막 상태, 시뮬 s, 기록 t) 도
      표는 <폴더>/table.csv 로도 저장, 끝에 조건별 요약 (lot_summary: 성공 수, 평균 ± 표준편차)
실행: python3 tools/sim/table.py runs/slots (run_cases.sh 가 끝에 부름)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import csv  # 표 저장
import re  # 로그 줄 읽기
import sys  # 인자
from pathlib import Path  # 로그 폴더

# --- 이 폴더 -----------------------------------------------------------------------
from lot_summary import summary  # 조건별 평균 ± 편차

HEAD = (
    'case',
    'result',
    'search s',
    'plan s',
    'found along/across/yaw',
    'gears',
    'drive yaw',
    'align yaw',
    'end x/y/yaw (truth)',
    'intr',
    'gap',
    'rtf',
    'lot',
    'lot s',
)


def stamp(line):
    """Return the ROS log time stamp of a line, or None."""
    m = re.search(r'\[(\d+\.\d+)\]', line)
    return float(m.group(1)) if m else None


def row(path):
    """Return one table row for a run log."""
    t = path.read_text(errors='ignore').splitlines()

    def find(pat):
        return next((ln for ln in t if re.search(pat, ln)), '')

    def grab(pat, line, join='/'):
        m = re.search(pat, line)
        return join.join(m.groups()) if m else '-'

    cr, st = stamp(find(r'slot search CRUISE')), stamp(find(r'slot search STOP'))
    ev = find(r'EVAL (DONE|STOP|FAIL)')
    end = find(r'slot search (FAIL|END)')
    # 평가 (정답 칸) 먼저. 평가 없음 = 탐색이 끝냄 (줄마다 탐색: 첫 줄 END 뒤 다른 줄 주차 가능)
    res = grab(r'EVAL (DONE|STOP|FAIL)', ev)
    if res == '-' and end:
        res = 'search ' + grab(r'slot search (FAIL|END)', end)
    if res in ('-', 'search END') and lot(t)[0] == 'PARKED':
        res = 'parked, not the truth slot'  # 평가 노드는 정답 칸만 채점
    res = 'no result' if res == '-' else res
    note = re.search(
        r'(?:slot parallel|perp park) (DONE \([^)]*\)|FAIL[^\n]*)',
        find(r'(slot parallel|perp park) (DONE \(|FAIL)'),
    )
    if note and '(' in note.group(1):
        res += ' ' + note.group(1)[5:]
    plan = find(r'plan ok')
    align = [
        re.search(r'yaw ([-+\d.]+) deg', ln).group(1)
        for ln in t
        if 'ALIGN end (odom)' in ln
    ]
    rtf = [float(v) for ln in t for v in re.findall(r'real time factor ([\d.]+)', ln)]
    return (
        path.stem,
        res,
        f'{st - cr:.1f}' if cr and st else '-',
        grab(r'plan ok in ([\d.]+) s', plan),
        grab(
            r'along ([-+\d.]+) mm, across ([-+\d.]+) mm, yaw ([-+\d.]+)',
            find(r'EVAL found slot'),
        ),
        grab(r'gears (\d+)', plan),
        grab(r'yaw ([-+\d.]+) deg', find(r'DRIVE end \(odom\)')),
        ' '.join(align) or '-',
        grab(r'end truth x ([-+\d.]+) y ([-+\d.]+) mm yaw ([-+\d.]+)', ev),
        grab(r'intrusion truth ([\d.]+)', ev),
        grab(r'neighbor min gap ([\d.]+|n/a)', ev),
        f'{sum(rtf) / len(rtf):.2f}' if rtf else '-',
        *lot(t),
    )


def lot(t):
    """Return (last lot_drive state, sim seconds from the first to the last lot_drive
    record) or dashes.
    """
    rec = [re.search(r'lot drive ([A-Z_]+): \S+ t=([\d.]+)', ln) for ln in t]
    rec = [m for m in rec if m]
    if not rec:
        return '-', '-'
    return rec[-1].group(1), f'{float(rec[-1].group(2)) - float(rec[0].group(2)):.1f}'


def main():
    rows = [row(p) for p in sorted(Path(sys.argv[1]).glob('*.log'))]
    w = [max(len(str(r[i])) for r in rows + [HEAD]) for i in range(len(HEAD))]
    for r in [HEAD] + rows:
        print('  '.join(str(v).ljust(w[i]) for i, v in enumerate(r)))
    with open(Path(sys.argv[1]) / 'table.csv', 'w', newline='') as f:
        csv.writer(f).writerows([HEAD] + rows)
    if any(r[-2] != '-' for r in rows):  # 주차장 주행 묶음
        text = summary(HEAD, rows)
        (Path(sys.argv[1]) / 'summary.txt').write_text(text + '\n')
        print('\n' + text)


if __name__ == '__main__':
    main()
