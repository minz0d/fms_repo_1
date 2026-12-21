"""Observed occupancy only; preserve open building interiors and map origins."""

import math
from pathlib import Path

import numpy as np
import yaml
from PIL import Image


class OccupancyMap:
    """Conservative exact rectangle/cell overlap with unknown/outside blocked."""

    def __init__(self, grid, resolution, origin, map_from_track=(0.0, 0.0, 0.0),
                 *, front=0.06, rear=0.076, half_width=0.06):
        self.grid = np.asarray(grid, dtype=np.int16)
        self.resolution = float(resolution)
        self.origin = np.asarray(origin, dtype=float)
        self.map_from_track = np.asarray(map_from_track, dtype=float)
        self.front, self.rear, self.half_width = map(float, (front, rear, half_width))
        if (
            self.grid.ndim != 2
            or min(self.grid.shape) < 2
            or not np.isin(self.grid, [-1, 0, 100]).all()
            or not math.isfinite(self.resolution)
            or self.resolution <= 0
            or self.origin.shape != (3,)
            or self.map_from_track.shape != (3,)
            or not np.isfinite(self.origin).all()
            or not np.isfinite(self.map_from_track).all()
            or not all(math.isfinite(v) and v > 0 for v in
                       (self.front, self.rear, self.half_width))
        ):
            raise ValueError('Invalid occupancy map geometry')
        self.height, self.width = self.grid.shape

    @classmethod
    def from_yaml(cls, path, map_from_track=(0.0, 0.0, 0.0)):
        path = Path(path)
        cfg = yaml.safe_load(path.read_text())
        if cfg.get('mode', 'trinary') != 'trinary':
            raise ValueError('Localization map must use trinary occupancy')
        free, occupied = float(cfg['free_thresh']), float(cfg['occupied_thresh'])
        if not 0 <= free < occupied <= 1:
            raise ValueError('Invalid occupancy thresholds')
        image = np.asarray(
            Image.open(path.parent / cfg['image']).convert('L'), dtype=float
        )
        probability = image / 255 if cfg.get('negate', 0) else (255 - image) / 255
        grid = np.full(image.shape, -1, dtype=np.int16)
        grid[probability < free] = 0
        grid[probability > occupied] = 100
        return cls(np.flipud(grid), cfg['resolution'], cfg['origin'], map_from_track)

    def track_to_local(self, poses):
        p = np.asarray(poses, dtype=float)
        if p.ndim != 2 or p.shape[1] != 3 or not np.isfinite(p).all():
            raise ValueError('Occupancy checks require finite poses')
        a = self.map_from_track
        c, s = math.cos(a[2]), math.sin(a[2])
        world = p[:, :2] @ np.array([[c, s], [-s, c]]) + a[:2]
        relative = world - self.origin[:2]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        xy = relative @ np.array([[c, -s], [s, c]])
        return np.column_stack([xy, p[:, 2] + a[2] - self.origin[2]])

    def poses_clear(self, poses, margin=0.005):
        local = self.track_to_local(poses)
        if not math.isfinite(margin) or margin < 0:
            raise ValueError('Invalid footprint margin')
        result = np.ones(len(local), dtype=bool)
        half_a = (self.front + self.rear) / 2 + margin
        half_b, cell = self.half_width + margin, self.resolution / 2
        offset = (self.front - self.rear) / 2
        span = math.ceil(math.hypot(half_a, half_b) / self.resolution) + 2
        xx, yy = np.meshgrid(np.arange(-span, span + 1), np.arange(-span, span + 1))
        shifts = np.column_stack([xx.ravel(), yy.ravel()])
        for start in range(0, len(local), 128):
            p = local[start : start + 128]
            c, s = np.cos(p[:, 2]), np.sin(p[:, 2])
            center = p[:, :2] + np.column_stack([offset * c, offset * s])
            index = np.floor(center / self.resolution).astype(int)[:, None, :] + shifts
            dx = (index[:, :, 0] + 0.5) * self.resolution - center[:, 0, None]
            dy = (index[:, :, 1] + 0.5) * self.resolution - center[:, 1, None]
            cross = cell * (np.abs(c) + np.abs(s))[:, None]
            intersects = (
                (np.abs(dx * c[:, None] + dy * s[:, None]) <= half_a + cross)
                & (np.abs(-dx * s[:, None] + dy * c[:, None]) <= half_b + cross)
                & (
                    np.abs(dx)
                    <= (half_a * np.abs(c) + half_b * np.abs(s))[:, None] + cell
                )
                & (
                    np.abs(dy)
                    <= (half_a * np.abs(s) + half_b * np.abs(c))[:, None] + cell
                )
            )
            ix, iy = index[:, :, 0], index[:, :, 1]
            inside = (ix >= 0) & (iy >= 0) & (ix < self.width) & (iy < self.height)
            free = (
                self.grid[
                    np.clip(iy, 0, self.height - 1), np.clip(ix, 0, self.width - 1)
                ]
                == 0
            )
            result[start : start + len(p)] = ~np.any(
                intersects & (~inside | ~free), axis=1
            )
        return result

    def points_free(self, points):
        points = np.asarray(points, dtype=float)
        local = self.track_to_local(np.column_stack([points, np.zeros(len(points))]))
        index = np.floor(local[:, :2] / self.resolution).astype(int)
        x, y = index[:, 0], index[:, 1]
        inside = (x >= 0) & (y >= 0) & (x < self.width) & (y < self.height)
        free = (
            self.grid[np.clip(y, 0, self.height - 1), np.clip(x, 0, self.width - 1)]
            == 0
        )
        return inside & free
