"""tools/real/test_run_summary.py - 실물 회차 로그 -> 결과 표 한 줄 시험 (run_summary)

역할: 12-07 실물 로그 조각 (test_data/, 필요한 줄만) 에서 뽑은 값이 손으로 적은 real_parallel.csv 값과 같은지,
      손 측정 -> 끝 위치 오차 계산, 표 쓰기·meta.json 을 확인한다
      - AC_B_f 7 회차: DONE, 탐색 23.4 s, 계획 2.7 s, 전체 60.2 s, 기어 11, odom 끝 +2.2 mm / +0.48
        deg, 칸 0.909 손 측정 50 70 18 19 20 21 -> 앞뒤 +10.0, 좌우 +1.0 mm, 각도 +0.49 deg
      - 2 회차: FAIL row_end 14.3 s / 1 회차: FAIL max_dist 34.7 s
실행: cd ~/pinky_wall_parking && python3 -m pytest -q tools/real/test_run_summary.py
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import csv  # 표 읽기
import json  # meta 읽기
import os  # 경로
import sys  # 모듈 경로

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run_summary  # noqa: E402  시험 대상 (같은 폴더)


def log(name):
    with open(os.path.join(HERE, 'test_data', name), encoding='utf-8') as f:
        return f.read()


def test_done_run_matches_hand_record():
    info = run_summary.parse_log(log('done_7.log'))
    assert (info['result'], info['fail_reason']) == ('DONE', '')
    assert (info['search_s'], info['plan_s'], info['total_s'], info['gears']) == (
        23.4,
        2.7,
        60.2,
        11,
    )
    assert info['odom_end'] == [2.2, 0.1, 0.48] and info['intr_mm'] == 0.0
    assert info['slot'][:2] == [0.909, -0.199]


def test_fail_reasons():
    row_end = run_summary.parse_log(log('row_end_2.log'))
    assert (row_end['result'], row_end['fail_reason'], row_end['total_s']) == (
        'FAIL',
        'row_end',
        14.3,
    )
    far = run_summary.parse_log(log('max_dist_1.log'))
    assert (far['result'], far['fail_reason'], far['total_s']) == (
        'FAIL',
        'max_dist',
        34.7,
    )
    assert run_summary.parse_log('')['result'] == 'ABORT'


def test_end_pose_from_hand_measure():
    m = dict(zip(run_summary.MEASURE, (50, 70, 18, 19, 20, 21), strict=False))
    assert run_summary.end_pose(m) == (10.0, 1.0, 0.49)
    assert run_summary.end_pose({**m, 'Cr': None}) == (None, None, None)


def test_main_writes_row_and_meta(tmp_path):
    src, bag = tmp_path / 'run.log', tmp_path / 'bag'
    src.write_text(log('done_7.log'), encoding='utf-8')
    bag.mkdir()
    table = tmp_path / 'runs.csv'
    for run in ('7', '8'):  # 두 번째는 머리줄 없이 추가
        run_summary.main(
            [
                str(src),
                '--case',
                'AC_B_f',
                '--run',
                run,
                '--bag',
                str(bag),
                '--csv',
                str(table),
                '--start',
                'side110_back485',
                '--args',
                'pick:=0',
                '--commit',
                '266d53b',
                '--measure',
                '50',
                '70',
                '18',
                '19',
                '20',
                '21',
            ]
        )
    rows = list(csv.DictReader(table.open(encoding='utf-8')))
    assert [r['run'] for r in rows] == ['7', '8'] and list(
        rows[0]
    ) == run_summary.HEADER
    r = rows[0]
    assert (
        r['result'],
        r['search_s'],
        r['F_mm'],
        r['end_x_mm'],
        r['end_yaw_deg'],
        r['hand_stop'],
    ) == ('DONE', '23.4', '50', '10.0', '0.49', 'no')
    meta = json.loads((bag / 'meta.json').read_text(encoding='utf-8'))
    assert meta['launch_args'] == 'pick:=0' and meta['end'] == {
        'x_mm': 10.0,
        'y_mm': 1.0,
        'yaw_deg': 0.49,
    }
