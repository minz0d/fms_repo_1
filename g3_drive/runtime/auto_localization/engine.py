"""Startup-only LiDAR matching against the selected live occupancy map.

The pure matcher is copied from amode_localization_reusable_20261203.
This adapter has no ROS publisher, service client, or motion output.
"""

import hashlib
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from match_core.manual_footprint_model import ManualFootprintModel
from match_core.matcher_fit import validate_pose_fit
from match_core.matcher_search import match_global_pose


class GraphRegion:
    """Restrict base-centre candidates near the graph without changing its frame."""

    def __init__(self, path, corridor):
        if not math.isfinite(corridor) or not 0.06 <= corridor <= 1.0:
            raise ValueError('invalid_graph_search_corridor')
        content = json.loads(Path(path).expanduser().read_text())
        features = content.get('features')
        if not isinstance(features, list):
            raise ValueError('graph_prior_requires_geojson_features')
        batches = []
        count = 0
        for feature in features:
            geometry = feature.get('geometry') or {}
            kind, coordinates = geometry.get('type'), geometry.get('coordinates')
            if kind == 'Point':
                line = np.asarray([coordinates[:2]], dtype=float)
            elif kind == 'LineString':
                line = np.asarray(coordinates, dtype=float)
                if line.ndim == 2 and line.shape[1] >= 2:
                    line = line[:, :2]
            else:
                continue
            if line.ndim != 2 or line.shape[1] != 2 or not len(line) or not np.isfinite(line).all():
                raise ValueError('invalid_graph_prior_geometry')
            if len(line) == 1:
                batches.append(line)
                count += 1
            else:
                for start, end in zip(line[:-1], line[1:], strict=True):
                    steps = max(1, math.ceil(float(np.linalg.norm(end - start)) / 0.01))
                    if steps > 100000 or count + steps + 1 > 1000000:
                        raise ValueError('graph_prior_too_large')
                    points = np.linspace(start, end, steps + 1)
                    batches.append(points)
                    count += len(points)
            if count > 1000000:
                raise ValueError('graph_prior_too_large')
        if not batches:
            raise ValueError('empty_graph_search_prior')
        self.tree = cKDTree(np.concatenate(batches))
        self.corridor = float(corridor)

    def __call__(self, world_xy):
        points = np.asarray(world_xy, dtype=float)
        if points.ndim != 2 or points.shape[1] != 2 or not np.isfinite(points).all():
            raise ValueError('invalid_graph_search_query')
        distance, _ = self.tree.query(points)
        return distance <= self.corridor


def normalized_grid(source):
    """Convert Nav2 occupancy probabilities to a conservative trinary grid."""
    width, height = source['width'], source['height']
    if (isinstance(width, bool) or isinstance(height, bool)
            or not isinstance(width, (int, np.integer))
            or not isinstance(height, (int, np.integer))
            or min(width, height) < 3 or width * height > 2000000):
        raise ValueError('invalid_live_map_dimensions')
    raw = np.asarray(source['data'])
    if (raw.size != width * height or not np.issubdtype(raw.dtype, np.number)
            or not np.isfinite(raw).all() or np.any(raw < -1) or np.any(raw > 100)):
        raise ValueError('invalid_live_map_occupancy')
    resolution = float(source['resolution'])
    origin = np.asarray(source['origin'], dtype=float)
    if (not math.isfinite(resolution) or not 0.001 <= resolution <= 1.0
            or origin.shape != (3,) or not np.isfinite(origin).all()):
        raise ValueError('invalid_live_map_geometry')
    values = np.full(raw.shape, -1, dtype=np.int8)
    values[(raw >= 0) & (raw <= 19)] = 0
    values[raw >= 65] = 100
    return {'width': int(width), 'height': int(height), 'resolution': resolution,
            'origin': origin.tolist(), 'data': values.ravel()}


class Engine:
    """Global search and independent scan-fit checks; no ongoing control gate."""

    def __init__(self, grid_dict, graph_path=None, corridor=0.16):
        grid = normalized_grid(grid_dict)
        descriptor = {key: grid[key] for key in ('width', 'height', 'resolution', 'origin')}
        signature = json.dumps(descriptor, sort_keys=True, separators=(',', ':')).encode()
        self.digest = hashlib.sha256(signature + grid['data'].tobytes()).hexdigest()
        self.region = GraphRegion(graph_path, corridor) if graph_path else None
        self.model = ManualFootprintModel(
            grid, front=0.055, rear=0.055, half_width=0.055,
            margin=0.005, region=self.region,
        )

    def search(self, points, origin, budget_s=60):
        return match_global_pose(points, model=self.model, origin=origin, budget_s=budget_s)

    def check(self, points, origin, pose):
        return validate_pose_fit(self.model, points, pose, origin)
