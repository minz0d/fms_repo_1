"""tools/real/search_eval_args.py - search_eval.py 인자, 결과 표 열, csv 저장

역할: search_eval.py 의 명령줄 인자 (parser), 결과 표 열 이름 (KEYS), csv 저장 (save_csv).
      (search_eval.py 에서 나눔, 파일 200 줄 규칙)
"""

# --- 표준 라이브러리 ---------------------------------------------------------------
import argparse  # 인자
import csv  # 결과 표

KEYS = [  # 결과 표 열
    'bag',
    'mode',
    'result',
    't_s',
    'robot_x_mm',
    'slot_x_mm',
    'slot_y_mm',
    'length_mm',
    'width_mm',
    'src',
    'orig_stop_s',
    'hits',
    'min_gap_mm',
    'guard',
    'lane_note',
]


def parser():
    """Return the argument parser of search_eval.py."""
    ap = argparse.ArgumentParser(
        description='bag 으로 칸 찾기 표준 / 잰 값만 비교 (순서대로 처리)'
    )
    ap.add_argument('bags', nargs='+')
    ap.add_argument(
        '--laser-yaw',
        type=float,
        default=-2.2,
        help='라이다 장착 yaw 보정 deg (launch 로그 값)',
    )
    ap.add_argument(
        '--camera',
        default=None,
        help='카메라 파일 (기본 vision config/camera_pinky1.yaml)',
    )
    ap.add_argument(
        '--trace', action='store_true', help='영상 장마다 기준 차선·후보·연속 수 출력'
    )
    ap.add_argument(
        '--fp',
        action='append',
        default=[],
        help='FusionParams 값 바꾸기 (예: --fp ref_len=1e9)',
    )
    ap.add_argument(
        '--snap',
        action='store_true',
        help='장면 그림 저장 (bag 폴더 안 snap/, 영상 + 선 지도)',
    )
    ap.add_argument('--modes', default='standard,measured', help='돌릴 방식 (쉼표)')
    return ap


def save_csv(out, keys, rows):
    """Write rows (dicts) to out with the columns keys (missing = empty)."""
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows({k: r.get(k, '') for k in keys} for r in rows)
