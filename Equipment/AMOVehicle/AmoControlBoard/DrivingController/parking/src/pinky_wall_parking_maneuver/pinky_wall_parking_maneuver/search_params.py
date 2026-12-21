"""src/pinky_wall_parking_maneuver/pinky_wall_parking_maneuver/search_params.py

탐색 판단 파라미터와 로그 문장

역할: 탐색 판단 파라미터 기본값 (DEFAULTS, 노드 파라미터와 bag 도구가 같이 씀) 과 확정에 쓸 후보가 없을 때의 로그 문장
      (skip_text). (search_core.py 에서 나눔, 파일 200 줄 규칙)
"""

DEFAULTS = {
    'cruise_v': 0.03,
    'k_yaw': 1.5,
    'need': 'cam+lidar',
    'confirm_k': 6,
    'confirm_tol': 0.005,
    'slot_side': 1,
    'pick': 0,
    'row_end_frames': 3,
    'approach_deg': 10.0,
    'approach_max': 0.15,
    'guard_gap': 0.03,
    'lane_lost': 0.30,
    'camera_file': '',
    'cand_noise_seed': -1,  # >= 0 = 칸 후보 실물 잡음 (시뮬·학습 전용, cand_noise)
    'decider': 'rule',  # rule = 확정 규칙, policy = 학습 정책 (search_learn, 비교용)
    'policy_file': '',  # decider policy 의 정책 npz (tools/learn/export_policy.py)
    'line_model': '',  # 선 칸 고르기 모델 onnx (비우면 룰, vision line_model)
}  # 탐색 판단 파라미터 기본값


def skip_text(best, n_cands, diag, n_lines, n_occ):
    """Return the search log text when no candidate can be used for confirmation
    (slot_search_node).
    """
    what = (
        f'best ({best.cx:.3f}, {best.cy:.3f}) {best.src["check"]}, {n_cands} cands'
        if best
        else 'no candidate (' + ' '.join(f'{k} {v}' for k, v in diag.items()) + ')'
    )
    return f'skip: {what} | lines {n_lines} | object cells {n_occ}'
