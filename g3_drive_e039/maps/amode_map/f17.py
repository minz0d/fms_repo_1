"""Assemble the G-3 lane graph: loop, T-junction roads and the depot aisle."""

from __future__ import annotations

from amode_map.f17_loop import add_loop
from amode_map.f17_roads import add_roads
from amode_map.lanes import Registry

MAP_ID, VERSION = 'amode-g3', '1.0.0'  # G-3: approved 2026-12-11


def build() -> Registry:
    reg = Registry()
    add_loop(reg)
    add_roads(reg)
    return reg
