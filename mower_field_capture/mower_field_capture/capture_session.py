"""ROS-independent capture state. Coordinates use local metres, not lat/lon."""
from dataclasses import asdict
import hashlib
import json
import math
from copy import deepcopy

from mower_field_capture.polygon_geometry import validate_polygon


def boundary_id(points):
    payload = json.dumps([[float(v) for v in p] for p in points], allow_nan=False, separators=(',', ':'))
    return hashlib.sha256(payload.encode('utf-8')).hexdigest()[:16]


class CaptureSession:
    def __init__(self, **limits):
        self.limits = limits
        self.points = []
        self.sources = []
        self.point_metadata = []
        self.fit = None
        self.confirmed = False

    def _invalidate(self):
        self.fit = None
        self.confirmed = False

    def add(self, x, y, z=0.0, source='keyboard', metadata=None):
        point = tuple(float(v) for v in (x, y, z))
        if not all(math.isfinite(v) for v in point):
            raise ValueError('坐标必须为有限数值。')
        if len(self.points) >= 100:
            raise ValueError('单个地块最多采集 100 点；请先 undo 或 reset。')
        if any(math.hypot(point[0]-p[0], point[1]-p[1]) < 0.05 for p in self.points):
            raise ValueError('新点与已有点距离小于 0.05 m；请检查重复点击。')
        self.points.append(point)
        self.sources.append(source)
        self.point_metadata.append(deepcopy(metadata or {}))
        self._invalidate()

    def undo(self):
        if not self.points:
            raise ValueError('没有可以撤销的点。')
        self.points.pop()
        self.sources.pop()
        self.point_metadata.pop()
        self._invalidate()

    def reset(self):
        self.points.clear()
        self.sources.clear()
        self.point_metadata.clear()
        self._invalidate()

    def preview(self):
        self._invalidate()
        self.fit = validate_polygon([(p[0], p[1]) for p in self.points],
            minimum_edge=self.limits.get('minimum_edge', 1.0),
            minimum_area=self.limits.get('minimum_area', 4.0),
            minimum_point_distance=self.limits.get('minimum_point_distance', 0.05))
        return self.fit

    def confirm(self):
        if self.fit is None:
            raise ValueError('至少需要三个按边界顺序排列的点，并通过 preview 检查。')
        self.confirmed = True

    def submission(self):
        if not self.confirmed or self.fit is None:
            raise ValueError('尚未确认地块；先执行 preview，再执行 confirm。')
        return tuple(self.points)

    def snapshot(self):
        return {
            'schema_version': 1, 'coordinate_units': 'metres',
            'raw_corners_xyz': [list(p) for p in self.points],
            'boundary_type': 'ordered_polygon',
            'sources': list(self.sources),
            'point_metadata': deepcopy(self.point_metadata),
            'boundary_id': boundary_id(self.points),
            'confirmed': self.confirmed,
            'fit_check_only': asdict(self.fit) if self.fit else None,
            'validation_limits': self.limits,
        }
