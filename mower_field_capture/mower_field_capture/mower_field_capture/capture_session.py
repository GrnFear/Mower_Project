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
        self._undo_stack = []
        self._redo_stack = []

    def _invalidate(self):
        self.fit = None
        self.confirmed = False

    def _push_undo(self):
        self._undo_stack.append((
            list(self.points),
            list(self.sources),
            deepcopy(self.point_metadata),
        ))
        if len(self._undo_stack) > 64:
            self._undo_stack.pop(0)
        self._redo_stack.clear()

    def _restore_state(self, state):
        points, sources, metadata = state
        self.points = list(points)
        self.sources = list(sources)
        self.point_metadata = deepcopy(metadata)
        self._invalidate()

    @property
    def can_undo(self):
        return bool(self._undo_stack) or bool(self.points)

    @property
    def can_redo(self):
        return bool(self._redo_stack)

    def add(self, x, y, z=0.0, source='keyboard', metadata=None):
        point = tuple(float(v) for v in (x, y, z))
        if not all(math.isfinite(v) for v in point):
            raise ValueError('坐标必须为有限数值。')
        if len(self.points) >= 100:
            raise ValueError('单个地块最多采集 100 点；请先 undo 或 reset。')
        if any(math.hypot(point[0]-p[0], point[1]-p[1]) < 0.05 for p in self.points):
            raise ValueError('新点与已有点距离小于 0.05 m；请检查重复点击。')
        self._push_undo()
        self.points.append(point)
        self.sources.append(source)
        self.point_metadata.append(deepcopy(metadata or {}))
        self._invalidate()

    def update_point(self, index, x, y, z=None, source=None):
        if not 0 <= index < len(self.points):
            raise ValueError('所选边界点不存在。')
        old = self.points[index]
        point = (float(x), float(y), float(old[2] if z is None else z))
        if not all(math.isfinite(v) for v in point):
            raise ValueError('坐标必须为有限数值。')
        for other_index, other in enumerate(self.points):
            if other_index != index and math.hypot(point[0]-other[0], point[1]-other[1]) < 0.05:
                raise ValueError(f'与 P{other_index + 1} 距离小于 0.05 m；请调整坐标。')
        self._push_undo()
        self.points[index] = point
        if source is not None:
            self.sources[index] = source
        self._invalidate()

    def insert_point(self, index, x, y, z=0.45, source='ui_insert_edge', metadata=None):
        if len(self.points) >= 100:
            raise ValueError('单个地块最多采集 100 点。')
        point = tuple(float(v) for v in (x, y, z))
        if not all(math.isfinite(v) for v in point):
            raise ValueError('坐标必须为有限数值。')
        if any(math.hypot(point[0]-p[0], point[1]-p[1]) < 0.05 for p in self.points):
            raise ValueError('插入点与已有边界点距离小于 0.05 m。')
        insert_at = max(0, min(len(self.points), int(index)))
        self._push_undo()
        self.points.insert(insert_at, point)
        self.sources.insert(insert_at, source)
        self.point_metadata.insert(insert_at, deepcopy(metadata or {}))
        self._invalidate()

    def delete_point(self, index):
        if not 0 <= index < len(self.points):
            raise ValueError('所选边界点不存在。')
        self._push_undo()
        self.points.pop(index)
        self.sources.pop(index)
        self.point_metadata.pop(index)
        self._invalidate()

    def replace_all(self, points, sources=None, metadata=None, source='coordinate_file'):
        """Atomically replace all boundary points as a single undoable operation."""
        new_points = []
        for p in points:
            if len(p) == 2:
                pt = (float(p[0]), float(p[1]), 0.45)
            elif len(p) == 3:
                pt = tuple(float(v) for v in p)
            else:
                raise ValueError('批量导入的坐标必须为有限的 [x, y] 或 [x, y, z]。')
            if not all(math.isfinite(v) for v in pt):
                raise ValueError('批量导入的坐标必须为有限数值。')
            new_points.append(pt)
        if len(new_points) > 100:
            raise ValueError('单个地块最多 100 个边界点。')
        self._push_undo()
        self.points = new_points
        self.sources = list(sources) if sources is not None else [source] * len(new_points)
        self.point_metadata = deepcopy(list(metadata)) if metadata is not None else [{} for _ in new_points]
        self._invalidate()

    def undo(self):
        if self._undo_stack:
            self._redo_stack.append((
                list(self.points),
                list(self.sources),
                deepcopy(self.point_metadata),
            ))
            self._restore_state(self._undo_stack.pop())
            return
        if not self.points:
            raise ValueError('没有可以撤销的点。')
        self._redo_stack.append((
            list(self.points),
            list(self.sources),
            deepcopy(self.point_metadata),
        ))
        self.points.pop()
        self.sources.pop()
        self.point_metadata.pop()
        self._invalidate()

    def redo(self):
        if not self._redo_stack:
            raise ValueError('没有可以重做的操作。')
        self._undo_stack.append((
            list(self.points),
            list(self.sources),
            deepcopy(self.point_metadata),
        ))
        self._restore_state(self._redo_stack.pop())

    def reset(self):
        if self.points:
            self._push_undo()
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

