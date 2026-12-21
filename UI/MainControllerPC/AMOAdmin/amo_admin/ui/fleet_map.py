"""Fleet map: the road map with vehicles on top, in map metres (x right, y up).

The road map layers are drawn once (map_layers); each snapshot only redraws
the vehicles.

A vehicle whose last report is older than STALE_S is drawn faded with its age,
so an old position is never mistaken for a current one. Clicking a vehicle
selects it.
"""

from __future__ import annotations

import math
from datetime import datetime

from PyQt6.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt6.QtGui import QBrush, QColor, QFont, QPainter, QPen
from PyQt6.QtWidgets import QGraphicsItem, QGraphicsScene, QGraphicsView

from amo_admin.model import Snapshot, Vehicle
from amo_admin.road_map import RoadMap
from amo_admin.ui import labels, map_layers
from amo_admin.ui.map_layers import PX_PER_M
from amo_admin.ui.signals import LIGHT_COLORS
from amo_admin.ui.style import STALE_S, vehicle_color

VEHICLE_R = 13.0
VEHICLE_Z = 10
_ID = 0  # QGraphicsItem data key holding the vehicle id.


class FleetMap(QGraphicsView):
    vehicle_clicked = pyqtSignal(int)

    def __init__(self, road: RoadMap, parent=None) -> None:
        super().__init__(parent)
        self.road = road
        self.setScene(QGraphicsScene(self))
        self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.setMinimumSize(420, 300)
        self.setBackgroundBrush(QColor('#f6f8fa'))
        self.layers = map_layers.build(self.scene(), road)
        self._vehicles: list[QGraphicsItem] = []
        w, h = road.board
        self._fit = QRectF(0, -h * PX_PER_M, w * PX_PER_M, h * PX_PER_M).adjusted(
            -20, -20, 20, 20
        )

    def to_scene(self, x_m: float, y_m: float) -> QPointF:
        return QPointF(x_m * PX_PER_M, -y_m * PX_PER_M)

    def show_lights(self, lights: dict[str, str]) -> None:
        """Colour each signal head: GREEN, YELLOW, RED or UNKNOWN."""
        for item in self.layers['signals'].childItems():
            head = item.data(1)
            if head:
                color = LIGHT_COLORS.get(lights.get(head, ''), LIGHT_COLORS['UNKNOWN'])
                item.setBrush(QBrush(QColor(color)))

    def set_layer(self, key: str, visible: bool) -> None:
        self.layers[key].setVisible(visible)

    def show_snapshot(
        self, snapshot: Snapshot, selected: int | None, now: datetime
    ) -> None:
        scene = self.scene()
        for item in self._vehicles:
            scene.removeItem(item)
        self._vehicles = []
        stacked: dict[tuple[int, int], int] = {}  # Vehicles at the same spot.
        for vehicle in snapshot.vehicles:
            if vehicle.x_m is None or vehicle.y_m is None:
                continue
            at = self.to_scene(vehicle.x_m, vehicle.y_m)
            spot = (round(at.x() / VEHICLE_R), round(at.y() / VEHICLE_R))
            nth = stacked[spot] = stacked.get(spot, -1) + 1
            self._vehicle(vehicle, vehicle.id == selected, vehicle.age_s(now), nth)

    def showEvent(self, event) -> None:  # noqa: N802 - Qt name
        super().showEvent(event)
        self.fitInView(self._fit, Qt.AspectRatioMode.KeepAspectRatio)

    def resizeEvent(self, event) -> None:  # noqa: N802 - Qt name
        super().resizeEvent(event)
        self.fitInView(self._fit, Qt.AspectRatioMode.KeepAspectRatio)

    def mousePressEvent(self, event) -> None:  # noqa: N802 - Qt name
        item = self.itemAt(event.position().toPoint())
        while item is not None and item.data(_ID) is None:
            item = item.parentItem()
        if item is not None:
            self.vehicle_clicked.emit(int(item.data(_ID)))
        super().mousePressEvent(event)

    def _vehicle(self, v: Vehicle, selected: bool, age: float | None, nth: int) -> None:
        """`nth` > 0: another vehicle is drawn at this spot; shift so both show."""
        scene, at = self.scene(), self.to_scene(v.x_m, v.y_m)
        at += QPointF(0.8 * VEHICLE_R * nth, 2.6 * VEHICLE_R * nth)
        color = vehicle_color(v)
        r = VEHICLE_R
        width = 3.0 if selected else 1.0
        body = scene.addEllipse(
            QRectF(at.x() - r, at.y() - r, 2 * r, 2 * r),
            QPen(QColor('#1f2328') if selected else color.darker(130), width),
            QBrush(color),
        )
        body.setData(_ID, v.id)
        body.setZValue(VEHICLE_Z)
        self._vehicles.append(body)
        if v.yaw_rad is not None:  # Heading: map yaw is counter-clockwise.
            tip = QPointF(at.x() + 1.8 * r * math.cos(v.yaw_rad),
                          at.y() - 1.8 * r * math.sin(v.yaw_rad))  # fmt: skip
            arrow = scene.addLine(at.x(), at.y(), tip.x(), tip.y(), QPen(color, 3))
            arrow.setZValue(VEHICLE_Z)
            self._vehicles.append(arrow)
        number = scene.addText(v.number.removeprefix('PINKY-'), QFont('', 9, 700))
        number.setDefaultTextColor(QColor('#ffffff'))
        number.setPos(at - number.boundingRect().center())
        number.setParentItem(body)
        caption = labels.state(v.status)
        if v.stopped:
            caption += f' · {labels.STOP_REASONS.get(v.stop_reason, v.stop_reason)}'
        stale = age is None or age > STALE_S
        if stale:
            caption += f' · {labels.age(age)}'
            body.setOpacity(0.45)
        text = scene.addText(f'{v.number}\n{caption}', QFont('', 9))
        text.setDefaultTextColor(QColor('#1f2328'))
        text.setPos(at.x() + r + 4, at.y() - r - 4)
        text.setData(_ID, v.id)
        text.setZValue(VEHICLE_Z)
        self._vehicles.append(text)
