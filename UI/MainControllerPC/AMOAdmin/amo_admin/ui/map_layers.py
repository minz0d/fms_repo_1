"""Static layers of the fleet map, drawn once from the road map.

Each layer is one item group so the operator can hide it. Sizes are in scene
pixels (PX_PER_M per metre); the lane surface is the real 195 mm lane width.
"""

from __future__ import annotations

import math

from PyQt6.QtCore import QPointF, Qt
from PyQt6.QtGui import QBrush, QColor, QFont, QPainterPath, QPen, QPolygonF
from PyQt6.QtWidgets import QGraphicsItem, QGraphicsItemGroup, QGraphicsScene

from amo_admin.road_map import Point, RoadMap

PX_PER_M = 320.0
LANE_W = 0.195 * PX_PER_M
LAYERS = {  # key: (label, z order)
    'road': ('도로', 0),
    'zones': ('횡단보도·보호구역', 1),
    'lanes': ('차로 중심선', 2),
    'signals': ('신호·정지선', 3),
    'places': ('장소', 4),
    'props': ('건물·소품', 5),
}
MANEUVER = {'left': '#8250df', 'right': '#bf8700', 'straight': '#1a7f37'}
PLACE_KIND = {
    'stop': '정류장',
    'depot': '대기소',
    'stand': '대기 자리',
}


def to_scene(p: Point) -> QPointF:
    return QPointF(p[0] * PX_PER_M, -p[1] * PX_PER_M)


def _path(points, closed: bool = False) -> QPainterPath:
    path = QPainterPath(to_scene(points[0]))
    for p in points[1:]:
        path.lineTo(to_scene(p))
    if closed:
        path.closeSubpath()
    return path


def _pen(color: str, width: float, style=Qt.PenStyle.SolidLine) -> QPen:
    pen = QPen(QColor(color), width, style)
    pen.setCapStyle(Qt.PenCapStyle.FlatCap)
    return pen


def _text(
    scene: QGraphicsScene, group, text: str, at: QPointF, size=8, color='#57606a'
):
    item = scene.addText(text, QFont('', size))
    item.setDefaultTextColor(QColor(color))
    item.setPos(at - item.boundingRect().center())
    group.addToGroup(item)
    return item


def build(scene: QGraphicsScene, road: RoadMap) -> dict[str, QGraphicsItemGroup]:
    groups = {}
    for key, (_, z) in LAYERS.items():
        group = QGraphicsItemGroup()
        group.setZValue(z)
        scene.addItem(group)
        groups[key] = group
    _road(scene, road, groups['road'])
    _zones(scene, road, groups['zones'])
    _lanes(scene, road, groups['lanes'])
    _signals(scene, road, groups['signals'])
    _places(scene, road, groups['places'])
    _props(scene, road, groups['props'])
    return groups


def _add(group: QGraphicsItemGroup, item: QGraphicsItem) -> None:
    group.addToGroup(item)


def _road(scene, road: RoadMap, group) -> None:
    w, h = road.board
    board = scene.addRect(0, -h * PX_PER_M, w * PX_PER_M, h * PX_PER_M,
                          _pen('#d0d7de', 1), QBrush(QColor('#ffffff')))  # fmt: skip
    _add(group, board)
    surface = QPen(QColor('#c9ced4'), LANE_W)
    surface.setCapStyle(Qt.PenCapStyle.RoundCap)
    surface.setJoinStyle(Qt.PenJoinStyle.RoundJoin)
    for lane in road.lanes:
        _add(group, scene.addPath(_path(lane.points), surface))


ZONE_STYLE = {
    # kind: (fill RGBA, outline, label, label colour)
    'school_30': ((207, 34, 46, 60), '#cf222e', '어린이 보호구역 30', '#a40e26'),
}


def _zones(scene, road: RoadMap, group) -> None:
    for zone in road.zones:
        fill, line, label, ink = ZONE_STYLE.get(zone.kind, ZONE_STYLE['school_30'])
        brush = QBrush(QColor(*fill))
        item = scene.addPath(_path(zone.shape, True), _pen(line, 1), brush)
        _add(group, item)
        _text(scene, group, label, item.boundingRect().center(), 9, ink)
    for walk in road.crosswalks:
        brush = QBrush(QColor('#ffffff'), Qt.BrushStyle.BDiagPattern)
        _add(group, scene.addPath(_path(walk.shape, True), _pen('#8c959f', 1), brush))


def _lanes(scene, road: RoadMap, group) -> None:
    for lane in road.lanes:
        color = MANEUVER.get(lane.maneuver, '#6e7781')
        style = (
            Qt.PenStyle.DashLine if lane.road == 'junction' else Qt.PenStyle.SolidLine
        )
        _add(group, scene.addPath(_path(lane.points), _pen(color, 1.2, style)))
        mid = len(lane.points) // 2
        a, b = to_scene(lane.points[mid - 1]), to_scene(lane.points[mid])
        angle = math.atan2(b.y() - a.y(), b.x() - a.x())
        head = QPolygonF([b + QPointF(6 * math.cos(angle + s), 6 * math.sin(angle + s))
                          for s in (math.pi * 0.85, 0.0, -math.pi * 0.85)])  # fmt: skip
        head[1] = b + QPointF(4 * math.cos(angle), 4 * math.sin(angle))
        _add(group, scene.addPolygon(head, _pen(color, 1), QBrush(QColor(color))))


def _signals(scene, road: RoadMap, group) -> None:
    signalled = {signal.ref for signal in road.signals}
    for line in road.stop_lines:
        if line.id in signalled:
            pen = _pen('#cf222e', 5)
        else:  # A yield line where a road joins the loop: no signal.
            pen = _pen('#bf8700', 3, Qt.PenStyle.DashLine)
        _add(group, scene.addPath(_path(line.shape), pen))
    for signal in road.signals:
        head, pole = to_scene(signal.point), to_scene(signal.shape[0])
        if pole != head:
            _add(group, scene.addLine(pole.x(), pole.y(), head.x(), head.y(),
                                      _pen('#57606a', 2)))  # fmt: skip
        dot = scene.addEllipse(head.x() - 7, head.y() - 7, 14, 14,
                               _pen('#1f2328', 1.5), QBrush(QColor('#afb8c1')))  # fmt: skip
        dot.setData(1, signal.id)  # Signal id, for the state colour.
        _add(group, dot)
        _text(scene, group, signal.id, head + QPointF(0, 16), 8, '#1f2328')


def _places(scene, road: RoadMap, group) -> None:
    for place in road.places:
        if place.shape:
            dash = Qt.PenStyle.DashLine
            _add(
                group, scene.addPath(_path(place.shape, True), _pen('#0969da', 1, dash))
            )
        if place.point is None:
            continue
        at, size = to_scene(place.point), 16.0
        if place.kind == 'stop':
            _add(group, scene.addRect(at.x() - size / 2, at.y() - size / 2, size, size,
                                      _pen('#0969da', 1.5), QBrush(QColor('#ddf4ff'))))  # fmt: skip
        name = place.name or PLACE_KIND.get(place.kind, '')
        label = f'{place.id} {name}'.strip() if place.kind == 'stop' else name
        if place.kind in ('depot_bay', 'stand'):
            label = place.id  # D1-D4, W1-W4: one car each.
        _text(
            scene, group, label, at + QPointF(0, 0 if place.shape else 16), 8, '#0969da'
        )


def _props(scene, road: RoadMap, group) -> None:
    for wall in road.walls:
        _add(group, scene.addPath(_path(wall), _pen('#57606a', 6)))
    for prop in road.props:
        if prop.kind == 'tree':
            at, r = to_scene(prop.point), (prop.radius_m or 0.03) * PX_PER_M
            _add(group, scene.addEllipse(at.x() - r, at.y() - r, 2 * r, 2 * r,
                                         _pen('#1a7f37', 1), QBrush(QColor('#aceebb'))))  # fmt: skip
        elif prop.kind.startswith('speed_'):
            at = to_scene(prop.point)
            _add(group, scene.addEllipse(at.x() - 9, at.y() - 9, 18, 18,
                                         _pen('#cf222e', 2), QBrush(QColor('#ffffff'))))  # fmt: skip
            _text(scene, group, prop.kind.removeprefix('speed_'), at, 7, '#1f2328')
        elif prop.shape:
            item = scene.addPath(_path(prop.shape, True), _pen('#8a6d3b', 1),
                                 QBrush(QColor('#f2e5cf')))  # fmt: skip
            _add(group, item)
