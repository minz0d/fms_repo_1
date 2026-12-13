"""tools/learn/slot/test_replay_compare.py - 녹화 재생 비교 표 (replay_compare) 시험

방법: bag 읽기와 탐색 다시 돌리기를 가짜로 바꿔 (결과 꼴은 search_eval.run 과 같게) 표 줄·요약·파일 저장을 본다.
실행: python3 -m pytest tools/learn/slot/test_replay_compare.py
"""

# --- 로컬 ---------------------------------------------------------------------
import replay_compare as rc  # 시험 대상

START = (1.0, 2.0, 0.0)  # 가짜 탐색 시작 자세 (odom)
DONE = {'result': 'DONE', 't_s': 5.0, 'slot_x_mm': 400, 'slot_y_mm': -150}
DONE = {**DONE, 'length_mm': 240, 'width_mm': 130, 'src': 'near 3 far 2 curb 2'}
EVENTS = {
    'drive': {'search': [(0.0, 'CRUISE')], 'goal': [(9.0, (1.4, 1.85, 0.0))]},
    'lost': {'search': [(0.0, 'CRUISE')], 'goal': []},
    'idle': {'search': [(0.0, 'IDLE')], 'goal': []},
}


def fake_run(ev, tfs, cam, free, laser_yaw, **kw):
    """Return a result like search_eval.run: the model is 3 mm off / finds nothing."""
    kw['each'](None, None, None)
    model = kw['p']['line_model']
    if ev['goal']:
        return {**DONE, 'start': START, 'slot_x_mm': 403 if model else 400}
    if model:
        return {'result': 'NONE', 'start': START, 'hits': 2}
    return {'result': 'FAIL', 'start': START, 't_s': 7.5, 'src': 'row end'}


def patch(monkeypatch):
    monkeypatch.setattr(rc, 'load', lambda bag: (EVENTS[bag.split('/')[-1]], {}))
    monkeypatch.setattr(rc, 'run', fake_run)


def test_rows_compare_rule_model_and_original_goal(monkeypatch):
    patch(monkeypatch)
    rule, model = rc.bag_rows('/b/drive', 'cam', 'm.onnx')
    assert len(rule) == len(model) == len(rc.COLS)
    assert rule[:4] == ['drive', 'goal', '룰', 'DONE'] and model[2] == '모델'
    assert rule[11] == model[11] == '3'  # 룰과 모델의 칸 위치 차 mm
    assert (rule[12], model[12]) == ('0', '3')  # 원래 넘긴 칸과의 차 mm
    lost = rc.bag_rows('/b/lost', 'cam', 'm.onnx')
    assert [r[3] for r in lost] == ['FAIL', 'NONE'] and lost[0][11] == '-'
    assert lost[0][10] == 'row end' and lost[1][10] == '후보 2'
    assert rc.bag_rows('/b/idle', 'cam', 'm.onnx') == []


def test_main_writes_table_and_summary(monkeypatch, tmp_path, capsys):
    patch(monkeypatch)
    monkeypatch.setattr(rc, 'load_cfg', lambda: {'camera_file': 'c', 'out': '.'})
    monkeypatch.setattr(rc, 'REPO', str(tmp_path))
    rc.main('m.onnx', ['/b/drive/', '/b/lost', '/b/idle'])
    text = next(tmp_path.glob('replay_*.md')).read_text()
    assert '- 룰: 확정 1/2, 원래 칸을 넘긴 주행 중 확정 1/1' in text
    assert '- 모델: 확정 1/2' in text and text.count('| drive |') == 2
    assert '탐색 없음' in capsys.readouterr().out
