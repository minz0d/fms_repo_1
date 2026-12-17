#!/usr/bin/env bash
# Static preflight: no ROS nodes, Docker containers or robot connections.
set -euo pipefail
kit=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
team=${AMODE_TEAM:-$HOME/fms_repo_1/Equipment/AMOVehicle/AmoControlBoard/DrivingController/basic_drive}
(cd "$team" && sha256sum --quiet -c "$kit/team.sha256")
(cd "${AMODE_TURNS:-$HOME/amode_pc/turns_patch}" && sha256sum --quiet -c "$kit/r6b.sha256")
for script in "$kit"/*.sh "$kit"/overlay/*.sh; do
    bash -n "$script"
done
python3 -BIS - "$kit" <<'PY'
import ast
from hashlib import sha256
import sys
from pathlib import Path
kit = Path(sys.argv[1])
for path in kit.rglob('*.py'):
    compile(path.read_bytes(), str(path), 'exec')
for name in ('run_drive.sh', 'run_monitor.sh', 'pinky_guard.sh', 'connect_pinky.sh', 'preflight.py',
             'signal_v2/__init__.py', 'signal_v2/gate.py', 'signal_v2/bus.py',
             'signal_v2/worker.py', 'signal_v2/inference.py', 'signal_v2/fixture.py','signal_v2/recording.py',
             'link_session.py','link_probe.py','link_report.py','run_diag.sh','north_left_z26.py',
             'top_z25.py', 'g3_control.py', 'right_turns_z15.py', 'west_approach_z16.py', 'left_final_map.py', 'g3_plan.py', 'run_drive_udp.sh', 'g3_check_tf_udp.py',
             'left_z19.py', 'north_entry_z18.py', 'west_left_z18.py', 'east_merge_z18.py',
             'station.py', 'station.sh','station_routes.json','z20_routes_20261217.csv','station_z20.py','station_bar_z20.py',
             'station_report_z20.py','station_exit_z20.py','station_paint_z20.py','west_rows_z20.py','short_right_z20.py',
             'g3_vision.launch.py', 'fastdds_vision.xml',
             'stopline_node.py', 'camera_road.py', 'link_paint.py', 'brain_node.py', 'camera_frames.py', 'sitecustomize.py', 'g3_monitor.py',
             'amode_live_turns.py', 'amode_lane_change.py', 'lc2_vision.py',
             'side_from_pieces.py', 'shift_paint.py', 'maps/amode_map/export.py', 'maps/amode_map/graph.py',
             'overlay/print_board.rviz', 'overlay/print_grid.png'):
    if not (kit / name).is_file():
        raise SystemExit(f'필요한 파일이 없습니다. {name}')
import json, math
table = json.loads((kit/'station_routes.json').read_text())['stations']
if set(table) != {f'S{i}' for i in range(1,13)} | {f'D{i}' for i in range(1,5)}:
    raise SystemExit('정류장 또는 주차칸 위치표가 누락됐습니다.')
for key, site in table.items():
    if len(site['map']) != 3 or not all(map(math.isfinite,site['map'])):
        raise SystemExit('위치 좌표 오류 '+key)
# Guard the boundary between initial planner and motion. Static inspection only.
tree = ast.parse((kit/'g3_control.py').read_text())
coord = next(c for c in tree.body if isinstance(c,ast.ClassDef) and c.name=='Coordinator')
guarded = {'switch','advance','finish','step','update','special','arrival','gate_cap','follow','checked',
           'z15_prepare','z15_on_approach','z15_track','z15_arc','station_merge','station_arrival','light_limit','verify_departure','light_stop'}
for method in coord.body:
    if isinstance(method,ast.FunctionDef) and method.name in guarded:
        for node in ast.walk(method):
            if isinstance(node,ast.Attribute) and node.attr in {'graph','g','board_odom','map_from_odom','dmap','lanes'}:
                raise SystemExit(f'주행 중 지도 참조가 있습니다. {method.name} / {node.attr}')
            if isinstance(node,ast.Attribute) and node.attr=='path' and ast.unparse(node.value)=='self.trip':
                raise SystemExit(f'주행 중 계획선 참조가 있습니다. {method.name}')
            if isinstance(node,ast.Name) and node.id in {'FIELD','BOARD','plan'}:
                raise SystemExit(f'주행 중 지도 경로 계산이 있습니다. {method.name}')
if 'lane_bias' in (kit/'g3_control.py').read_text() or 'make_driver(' in (kit/'brain_node.py').read_text():
    raise SystemExit('주행기 연결을 확인하세요.')
if "'accept_authorized_route': 'false'" not in (kit/'g3_vision.launch.py').read_text():
    raise SystemExit('비전 입력에 계획 경로가 섞이지 않도록 설정하세요.')
if 'amode-g3' not in (kit / 'maps/amode_map/f17.py').read_text():
    raise SystemExit('G3 도로 그래프를 확인하세요.')
for block in (kit / 'pinky_guard.sh').read_text().split("<<'PY'")[1:]:
    compile(block.split('\n', 1)[1].split('\nPY\n')[0], 'pinky_guard.sh', 'exec')
for name, expected in {
    'v2-best-epoch-010.pt': 'dc87376d773495a08f9607009ba5a84ef157e5a54e81cb6d3d932f229ec76949',
    'signal_thresholds.json': '461461e634032b64b19786f5175045113b5c98e9cf11d610b1099b670956866c',
}.items():
    if sha256((kit/'signal_v2'/'assets'/name).read_bytes()).hexdigest() != expected:
        raise SystemExit('V2 모델 또는 설정 파일이 다릅니다. '+name)
for name, expected in {
    'slam_reference/map_clean.pgm': '83527764118ee03e4d1b3ea86c8ac91c7f4f1952ad9cdb540cb9036a800159b2',
    'slam_reference/map_clean.yaml': '6e5638477ae7523ce348786886c40a5b33d89c144d11189ba5371c7816db8186',
    'print_board.yaml': 'ec9066b406b4b4d2f3e284d1922bf2b50ba9e3760a7b0f37d185258086ecfeeb',
    'print_board.png': '7190e8b76d39490ea3ab09240abaeea55b94a84fa6ccb8aac56c71489600e402',
}.items():
    if sha256((kit / 'overlay' / name).read_bytes()).hexdigest() != expected:
        raise SystemExit(f'G3 지도 또는 도면 등록 정보가 다릅니다. {name}')
print('G3 z26_signal 소스 버전, 지도, Python 및 Bash 구문 확인 완료.')
PY
