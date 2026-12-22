"""Manual AMCL verification uses the planner's deployed rectangular footprint."""

import math

import numpy as np

from .matcher_map import MapModel
from .occupancy import OccupancyMap


class ManualFootprintModel(MapModel):
    def __init__(self, grid, radius=0.10, region=None, *, front=0.06,
                 rear=0.076, half_width=0.06, margin=0.005):
        super().__init__(grid, radius=radius, region=region)
        self.exclusions = None
        self.margin = float(margin)
        if not math.isfinite(self.margin) or self.margin < 0:
            raise ValueError('Invalid rectangular footprint margin')
        # MapModel poses and values are already in bottom-up raster-local axes.
        self.footprint = OccupancyMap(
            self.values, self.resolution, (0.0, 0.0, 0.0),
            front=front, rear=rear, half_width=half_width,
        )

    def clear(self, poses):
        poses = np.asarray(poses, dtype=float)
        clear = self.footprint.poses_clear(poses, margin=self.margin)
        if self.region is not None:
            c, s = math.cos(self.origin[2]), math.sin(self.origin[2])
            world_xy = poses[:, :2] @ np.array([[c, s], [-s, c]]) + self.origin[:2]
            clear &= self.region(world_xy)
        return clear
