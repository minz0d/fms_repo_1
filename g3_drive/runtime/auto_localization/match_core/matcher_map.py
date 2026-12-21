"""Immutable occupancy geometry; open walls remain open."""

import math
import time

import numpy as np
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.spatial import cKDTree


class Deadline(Exception):
    pass


def wrap(angle):
    return (angle + math.pi) % (2 * math.pi) - math.pi


class MapModel:
    def __init__(self, grid, radius=0.10, region=None):
        self.width, self.height = int(grid['width']), int(grid['height'])
        self.resolution = float(grid['resolution'])
        self.origin = np.asarray(grid.get('origin', (0, 0, 0)), dtype=float)
        values = np.asarray(grid['data'])
        if (
            min(self.width, self.height) < 3
            or self.width * self.height > 2000000
            or not 0.001 <= self.resolution <= 1
            or self.origin.shape != (3,)
            or not np.isfinite(self.origin).all()
            or not math.isfinite(radius)
            or radius <= 0
            or values.size != self.width * self.height
            or not np.isin(values, [-1, 0, 100]).all()
        ):
            raise ValueError('invalid_trinary_map')
        self.values = values.reshape(self.height, self.width).copy()
        self.radius = float(radius)
        self.region = region
        walls = self.values == 100
        if walls.sum() < 8:
            raise ValueError('insufficient_map_walls')
        padded = np.pad(self.values == 0, 1, constant_values=False)
        self.clearance = distance_transform_edt(padded)[1:-1, 1:-1] * self.resolution
        self.clearance -= self.resolution * math.sqrt(2) / 2
        faces = []
        for iy, ix in np.argwhere(walls):
            for dx, dy in [(-1, 0), (1, 0), (0, -1), (0, 1)]:
                nx, ny = ix + dx, iy + dy
                if not (0 <= nx < self.width and 0 <= ny < self.height):
                    continue
                if self.values[ny, nx] != 0:
                    continue
                t = np.linspace(0, 1, 5)
                if dx:
                    faces.extend(np.column_stack([t * 0 + ix + (dx > 0), iy + t]))
                else:
                    faces.extend(np.column_stack([ix + t, t * 0 + iy + (dy > 0)]))
        if len(faces) < 8:
            raise ValueError('insufficient_observed_wall_faces')
        tree = cKDTree(np.asarray(faces) * self.resolution)
        yy, xx = np.meshgrid(
            np.arange(self.height * 2 + 1), np.arange(self.width * 2 + 1), indexing='ij'
        )
        points = np.column_stack([xx.ravel(), yy.ravel()]) * self.resolution / 2
        self.field = tree.query(points)[0].reshape(yy.shape)

    def local(self, pose):
        xy = np.asarray(pose[:2]) - self.origin[:2]
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        return np.array(
            [
                c * xy[0] + s * xy[1],
                -s * xy[0] + c * xy[1],
                wrap(pose[2] - self.origin[2]),
            ]
        )

    def world(self, pose):
        c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
        return [
            float(self.origin[0] + c * pose[0] - s * pose[1]),
            float(self.origin[1] + s * pose[0] + c * pose[1]),
            float(wrap(pose[2] + self.origin[2])),
        ]

    def cells(self, x, y):
        ix, iy = (
            np.floor(x / self.resolution).astype(int),
            np.floor(y / self.resolution).astype(int),
        )
        inside = (ix >= 0) & (iy >= 0) & (ix < self.width) & (iy < self.height)
        return inside, self.values[
            np.clip(iy, 0, self.height - 1), np.clip(ix, 0, self.width - 1)
        ]

    def clear(self, poses):
        p = np.asarray(poses)
        inside, cell = self.cells(p[:, 0], p[:, 1])
        distances = map_coordinates(
            self.clearance,
            [p[:, 1] / self.resolution - 0.5, p[:, 0] / self.resolution - 0.5],
            order=1,
            mode='constant',
            cval=-1,
        )
        allowed = inside & (cell == 0) & (distances > self.radius)
        if self.region is not None:
            c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
            world_xy = p[:, :2] @ np.array([[c, s], [-s, c]]) + self.origin[:2]
            allowed &= self.region(world_xy)
        return allowed

    def endpoints(self, x, y):
        inside, cells = self.cells(x, y)
        known = inside & (cells >= 0)
        shape = np.asarray(x).shape
        coords = (
            np.vstack([np.asarray(y).ravel(), np.asarray(x).ravel()])
            * 2
            / self.resolution
        )
        distances = map_coordinates(
            self.field, coords, order=1, mode='constant', cval=0.15
        ).reshape(shape)
        return np.where(known, distances, 0.15), known

    def score(self, poses, points, deadline):
        out = []
        for start in range(0, len(poses), 128):
            if time.monotonic() > deadline:
                raise Deadline()
            p = poses[start : start + 128]
            c, s = np.cos(p[:, 2, None]), np.sin(p[:, 2, None])
            x = p[:, 0, None] + c * points[None, :, 0] - s * points[None, :, 1]
            y = p[:, 1, None] + s * points[None, :, 0] + c * points[None, :, 1]
            d, known = self.endpoints(x, y)
            count = max(1, math.ceil(len(points) * 0.85))
            score = np.partition(np.minimum(d, 0.12), count - 1, axis=1)[
                :, :count
            ].mean(axis=1)
            score += 0.12 * (1 - known.mean(axis=1))
            score[~self.clear(p)] = math.inf
            out.append(score)
        return np.concatenate(out) if out else np.empty(0)
