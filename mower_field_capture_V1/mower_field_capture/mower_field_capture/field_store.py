"""Transactional field imports and atomic drafts / immutable confirmed versions."""
import json
import os
import tempfile
import time
import uuid
from pathlib import Path

from mower_field_capture.capture_session import CaptureSession
from mower_field_capture.planning_parameters import validate_parameters
from mower_field_capture.polygon_geometry import validate_polygon

def atomic_json(path, value):
    target = Path(path).expanduser()
    target.parent.mkdir(parents=True, exist_ok=True)
    data = json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(mode='w', encoding='utf-8', dir=target.parent,
                                         prefix=target.name + '.', suffix='.tmp', delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary, target)
    finally:
        if temporary is not None and temporary.exists():
            temporary.unlink()
    return target

def read_field(path, frame, limits, allow_partial=False):
    target = Path(path).expanduser()
    if target.suffix.lower() in ('.yaml', '.yml'):
        import yaml
        try:
            value = yaml.safe_load(target.read_text(encoding='utf-8'))
        except yaml.YAMLError as exc:
            raise ValueError(f'地块 YAML 格式无效：{exc}') from exc
    else:
        value = json.loads(target.read_text(encoding='utf-8'))
    if not isinstance(value, dict) or value.get('schema_version') != 1:
        raise ValueError('地块格式版本必须为 schema_version=1。')
    if value.get('coordinate_units') != 'metres' or value.get('frame_id') != frame:
        raise ValueError(f'地块须使用 {frame} 坐标系、metres 单位；禁止仅修改坐标系名称冒充变换。')
    if 'field_id' in value and (not isinstance(value['field_id'],str) or not value['field_id'] or len(value['field_id'])>80 or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in value['field_id'])):
        raise ValueError('历史地块编号无效。')
    if 'field_name' in value and (not isinstance(value['field_name'],str) or not value['field_name'].strip()):
        raise ValueError('历史地块名称无效。')
    if 'revision' in value and (isinstance(value['revision'],bool) or not isinstance(value['revision'],int) or value['revision']<0):
        raise ValueError('地块版本必须为非负整数。')
    points = value.get('raw_corners_xyz')
    if not isinstance(points, list) or not (0 <= len(points) <= 100 if allow_partial else 3 <= len(points) <= 100):
        raise ValueError('历史地块需要 3 至 100 个有序 xyz 点；草稿最多 100 点。')
    session = CaptureSession(**limits)
    sources, metadata = value.get('sources', []), value.get('point_metadata', [])
    if not isinstance(sources, list) or not isinstance(metadata, list):
        raise ValueError('sources 和 point_metadata 必须为数组。')
    for index, point in enumerate(points):
        if not isinstance(point, (list, tuple)) or len(point) != 3:
            raise ValueError(f'第 {index+1} 点需要 [x,y,z]。')
        try:
            point = tuple(float(v) for v in point)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f'第 {index+1} 点包含无效数值。') from exc
        meta = metadata[index] if index < len(metadata) else {}
        if not isinstance(meta, dict):
            raise ValueError('定位元数据必须为对象。')
        session.add(*point, source=sources[index] if index < len(sources) else 'loaded_history',
                    metadata=dict(meta, loaded_from=str(target), positioning_quality=meta.get('positioning_quality', 'unknown')))
    # Validate before replacing the live session. Never inherit a historical confirmation.
    if len(points) >= 3:
        session.preview()
    session._invalidate()
    parameters = validate_parameters(value.get('planning_parameters', {}))
    return session, parameters, value

class FieldStore:
    def __init__(self, directory):
        self.directory = Path(directory).expanduser()

    def save_version(self, value):
        record = dict(value)
        field_id = str(record.get('field_id', ''))
        if not field_id or len(field_id) > 80 or any(c not in 'abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_-' for c in field_id):
            raise ValueError('地块编号无效。')
        output = self.directory / field_id
        output.mkdir(parents=True, exist_ok=True)
        revisions = [int(p.stem[1:]) for p in output.glob('v*.json') if p.stem[1:].isdigit()]
        record.update(revision=max(revisions, default=0)+1, saved_unix_time_s=time.time())
        path = output / f"v{record['revision']:04d}.json"
        atomic_json(path, record)
        return record, path

    def entries(self):
        entries = []
        for path in self.directory.glob('*/v*.json'):
            try:
                value = json.loads(path.read_text(encoding='utf-8'))
                entries.append(dict(path=str(path), field_id=value['field_id'],
                    name=value.get('field_name', '未命名地块'), revision=value.get('revision', 0),
                    saved_unix_time_s=value.get('saved_unix_time_s', 0)))
            except (OSError, ValueError, KeyError, TypeError):
                continue
        return sorted(entries, key=lambda v: float(v['saved_unix_time_s']) if isinstance(v['saved_unix_time_s'],(int,float)) else 0, reverse=True)

def new_identity(name='未命名地块'):
    return dict(field_id=uuid.uuid4().hex, field_name=name, revision=0,
                coordinate_reference=dict(frame='world', datum='unknown', origin='unknown'),
                physical_reference=dict(name='localization/base_pose', offset_m='unknown'))
