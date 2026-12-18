"""Colors and the application style sheet.

A colour always comes with a text label (state, reason), so nothing depends on
colour alone.
"""

from __future__ import annotations

from PyQt6.QtGui import QColor

from amo_admin.model import Vehicle

ALERT = QColor('#cf222e')  # Needs the operator.
STOPPED = QColor('#9a6700')  # Stopped, no approval needed.
OFFLINE = QColor('#8c959f')  # Not connected or never registered.
MOVING = QColor('#0969da')
READY = QColor('#1a7f37')
STALE_S = 3.0  # A position older than this is drawn faded with its age.


def vehicle_color(v: Vehicle) -> QColor:
    if v.needs_operator:
        return ALERT
    if v.connection != 'CONNECTED':
        return OFFLINE
    if v.stopped:
        return STOPPED
    if v.status.startswith('TO_') or v.status == 'PARKING':
        return MOVING
    return READY


SHEET = """
QWidget { font-size: 13px; }
QLabel#title { font-size: 17px; font-weight: 600; }
QLabel#muted { color: #57606a; }
QLabel#bad { color: #cf222e; font-weight: 600; }
QFrame#card { border: 1px solid #d0d7de; border-radius: 6px; background: #ffffff; }
QFrame#alert { border: 1px solid #cf222e; border-left: 4px solid #cf222e;
               border-radius: 6px; background: #fff8f8; }
QPushButton { padding: 5px 10px; }
QPushButton#danger { color: #ffffff; background: #cf222e; border-radius: 4px; }
QPushButton#danger:disabled { background: #e6a4a8; }
QTableWidget { gridline-color: #eaeef2; }
"""
