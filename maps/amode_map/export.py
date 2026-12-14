"""Export the F-17 map as JSON in the shared map frame.

Shared frame: metres, origin at the board's lower-left corner, x to the right
(east on the drawing) and y up (north). The drawing frame is millimetres with
y down, so x_m = x / 1000 and y_m = (H - y) / 1000.

    cd maps && python -m amode_map.export --out /tmp/amode_f17_map.json
"""

from __future__ import annotations

import argparse
import json
import math
import sys

from amode_map import f17_features as feat
from amode_map.f17 import MAP_ID, VERSION, build
from amode_map.lanes import CITY_50, SCHOOL_30
from amode_map.shapes import H, Point, W
from amode_map.validate import check, min_radius, signal_distances

SPEED_LIMITS = {CITY_50: 0.10, SCHOOL_30: 0.06}  # m/s, from the vision driving guide


def pt(p: Point) -> list[float]:
    return [round(p[0] / 1000, 4), round((H - p[1]) / 1000, 4)]


def pts(points) -> list[list[float]]:
    return [pt(p) for p in points]


def to_dict() -> dict:
    reg = build()
    report = check(reg)
    if report.problems:
        raise ValueError('map has problems: ' + '; '.join(report.problems))
    lanelets = []
    for lane in reg.lanelets.values():
        p = lane.piece.points
        radius = min_radius(p)
        lanelets.append(
            {
                'id': lane.id,
                'road': lane.road,
                'maneuver': lane.maneuver,
                'speed_zone': lane.zone,
                'access': lane.access,
                'length_m': round(sum(map(math.dist, p, p[1:])) / 1000, 4),
                'min_radius_m': None if math.isinf(radius) else round(radius / 1000, 3),
                'successors': list(lane.successors),
                'change_left': lane.left,
                'change_right': lane.right,
                'points': pts(p),
            }
        )
    dist = signal_distances()
    return {
        'map_id': MAP_ID,
        'version': VERSION,
        'frame': {
            'units': 'm',
            'origin': 'board lower-left corner',
            'axes': 'x right, y up (drawing north)',
            'board_m': [W / 1000, H / 1000],
        },
        'speed_limits_mps': SPEED_LIMITS,
        'known_issues': report.known,
        'lanelets': lanelets,
        'stop_lines': [
            {'id': i, 'points': pts(line), 'lanelets': list(lanes), 'signal': sig}
            for i, line, _, _, lanes, sig in feat.STOP_LINES
        ],
        'signals': [
            {
                'id': i,
                'approach': approach,
                'stop_line': line,
                'head': pt(head),
                'pole': pt(pole or head),
                'distance_at_stop_line_m': round(dist[i][0] / 1000, 3),
                'green_phase': feat.HEAD_PHASES[i][0],
                'yellow_phase': feat.HEAD_PHASES[i][1],
                'hardware': None,
            }
            for i, approach, line, head, pole in feat.SIGNALS
        ],
        'crosswalks': [{'id': i, 'polygon': pts(poly)} for i, poly in feat.CROSSWALKS],
        'zones': [
            {'id': i, 'kind': kind, 'polygon': pts(poly)}
            for i, kind, poly in feat.ZONES
        ],
        'places': [
            {
                'id': i,
                'kind': kind,
                'name': feat.NAMES.get(i),
                'point': pt(p),
                'lanelet': lane,
                'polygon': pts(feat.AREAS[i]) if i in feat.AREAS else None,
            }
            for i, kind, p, lane in feat.PLACES
        ],
        'props': [
            *(
                {'id': i, 'kind': k, 'polygon': pts(poly)}
                for i, k, poly in feat.BUILDINGS
            ),
            *(
                {
                    'id': f'TREE-{n + 1}',
                    'kind': 'tree',
                    'point': pt(c),
                    'radius_m': feat.TREE_RADIUS / 1000,
                }
                for n, c in enumerate(feat.TREES)
            ),
            *({'id': i, 'kind': k, 'point': pt(c)} for i, k, c in feat.SIGNS),
        ],
        'walls': [pts(feat.WALL)],
    }


def dumps() -> str:
    return json.dumps(to_dict(), ensure_ascii=False, indent=1) + '\n'


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--out', help='output file (default: standard output)')
    args = parser.parse_args(argv)
    text = dumps()
    if args.out:
        with open(args.out, 'w', encoding='utf-8') as f:
            f.write(text)
    else:
        sys.stdout.write(text)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
