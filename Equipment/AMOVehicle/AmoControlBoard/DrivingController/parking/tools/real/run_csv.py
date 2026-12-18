"""tools/real/run_csv.py - 실물 회차 표 한 줄 만들기·쓰기

역할: 표 열·손 측정 순서 (HEADER, MEASURE), 로그 값과 손 측정으로 끝 자세 (end_pose), 표 한 줄 (csv_row), 표에
      덧붙이기 (append_csv), 입력 묻기 (ask). (run_summary.py 에서 나눔, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import csv  # 결과 표
import math  # 각도
import os  # 경로

HEADER = (
    'date,method,commit,case,run,start_mark,result,fail_reason,'
    'search_s,plan_s,total_s,gears,F_mm,R_mm,Lf_mm,'
    'Lr_mm,Cf_mm,Cr_mm,end_x_mm,end_y_mm,end_yaw_deg,'
    'intr_mm,side_over_mm,contact,hand_stop,bag,note'
).split(',')
MEASURE = ('F', 'R', 'Lf', 'Lr', 'Cf', 'Cr')  # 손 측정 순서
WHEEL_BASE_MM = 118.0  # Lf, Lr 사이 거리 (yaw 계산)


def end_pose(m):
    """Return (end_x mm, end_y mm, yaw deg) from hand measurements {F, R, Lf, Lr, Cf,
    Cr}, or Nones if incomplete.
    """
    if any(m.get(k) is None for k in MEASURE):
        return None, None, None
    return (
        round((m['R'] - m['F']) / 2, 1),
        round(((m['Cf'] + m['Cr']) - (m['Lf'] + m['Lr'])) / 4, 1),
        round(math.degrees(math.atan((m['Lr'] - m['Lf']) / WHEEL_BASE_MM)), 2),
    )


def csv_row(info, case, run, start, commit, bag, m, when, note=''):
    """Return the result table row (dict over HEADER)."""
    ex, ey, eyaw = end_pose(m)
    odom = info['odom_end']
    auto = [
        f'칸 확정 x {info["slot"][0]:.3f} y {info["slot"][1]:.3f} (출발 기준)'
        if info['slot']
        else '',
        f'odom 끝 x {odom[0]:+.1f} mm yaw {odom[2]:+.2f} deg' if odom else '',
        note,
    ]
    row = dict.fromkeys(HEADER, '')
    row.update(
        date=when,
        method='rule_based',
        commit=commit,
        case=case,
        run=run,
        start_mark=start,
        result=info['result'],
        fail_reason=info['fail_reason'],
        search_s=info['search_s'],
        plan_s=info['plan_s'],
        total_s=info['total_s'],
        gears=info['gears'],
        end_x_mm=ex,
        end_y_mm=ey,
        end_yaw_deg=eyaw,
        intr_mm=info['intr_mm'],
        bag=bag,
        note='. '.join(s for s in auto if s),
    )
    row.update({f'{k}_mm': m.get(k) for k in MEASURE})
    return {k: ('' if v is None else v) for k, v in row.items()}


def append_csv(path, row):
    """Append row to the csv at path (writing the header first if the file is new)."""
    new = not os.path.exists(path) or os.path.getsize(path) == 0
    with open(path, 'a', newline='', encoding='utf-8') as f:
        w = csv.DictWriter(f, fieldnames=HEADER)
        if new:
            w.writeheader()
        w.writerow(row)


def ask(prompt):
    """Return the number typed for prompt, or None on Enter (asks again on a typo)."""
    while True:
        s = input(prompt).strip()
        if not s:
            return None
        try:
            return float(s)
        except ValueError:
            print('  숫자만 (Enter = 비움)')
