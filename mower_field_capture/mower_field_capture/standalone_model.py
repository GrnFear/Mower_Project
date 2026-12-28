"""Local task snapshots and planner adapter. No ROS, Gazebo or GUI imports."""
from copy import deepcopy
import csv
import json
import math
from pathlib import Path
from types import SimpleNamespace

from mower_field_capture.planning_parameters import snapshot_id, validate_parameters
from mower_field_capture.capture_session import boundary_id
from mower_field_capture.polygon_geometry import validate_polygon


# Explicit simulation profile, never a substitute for the measured task boundary.
LAWN = ((-12.5,-8.33333333335),(12.5,-8.33333333335),
        (12.5,8.33333333335),(-12.5,8.33333333335))


def read_coordinates(path):
    """Read ordered world/metre XY[Z], allowing one explicit header."""
    rows=[];header_seen=False
    for line_number,raw in enumerate(Path(path).read_text(encoding='utf-8-sig').splitlines(),1):
        line=raw.strip()
        if not line or line.startswith('#'):continue
        parts=next(csv.reader([line])) if ',' in line else line.split()
        labels=[value.strip().lower() for value in parts]
        if not rows and not header_seen and labels in (['x','y'],['x','y','z']):
            header_seen=True;continue
        if len(parts) not in (2,3):
            raise ValueError(f'坐标文件第 {line_number} 行需要 x,y 或 x,y,z；单位 m，坐标系 world。')
        try:values=[float(value.strip()) for value in parts]
        except ValueError as exc:raise ValueError(f'坐标文件第 {line_number} 行不是有效数值。') from exc
        if not all(math.isfinite(value) for value in values):
            raise ValueError(f'坐标文件第 {line_number} 行含非有限坐标。')
        rows.append(tuple(values if len(values)==3 else values+[.45]))
    validate_field(rows)
    return rows


def validate_field(points,lawn=LAWN):
    if not isinstance(points,(list,tuple)) or any(not isinstance(point,(list,tuple)) or
        len(point)!=3 or not all(math.isfinite(float(value)) for value in point)
        for point in points):
        raise ValueError('每个有序地块边界点必须为有限的 [x,y,z] 米制坐标。')
    result=validate_polygon(points,minimum_edge=1.,minimum_area=4.,minimum_point_distance=.05)
    from shapely.geometry import Polygon
    allowed=Polygon(lawn)
    if not allowed.is_valid or not Polygon(LAWN).covers(allowed) or not allowed.covers(Polygon(result.points)):
        raise ValueError('地块边界必须完全位于中央绿色作业区域内；外围浅绿色区域不可进入。')
    return result


def task_snapshot(points,parameters,identity,generation,pose=None,map_snapshot=None):
    from time import time
    from uuid import uuid4
    lawn=map_snapshot.get('polygon',LAWN) if map_snapshot else LAWN
    validate_field(points,lawn);parameters=validate_parameters(parameters)
    bid=boundary_id(points)
    return deepcopy(dict(schema_version=1,coordinate_units='metres',frame_id='world',
        boundary_type='ordered_polygon',raw_corners_xyz=points,
        boundary_id=bid,planning_parameters=parameters,
        confirmed_snapshot_id=snapshot_id(bid,parameters),request_id=uuid4().hex,
        planner_generation=generation,generated_unix_time_s=time(),
        recalculated=True,pose=pose,map_snapshot=map_snapshot,**identity))


def load_experiment(path):
    """Load legacy standalone records and the shared PNG-export index schema."""
    index_path=Path(path).expanduser().resolve()
    index_value=json.loads(index_path.read_text(encoding='utf-8'))
    if not isinstance(index_value,dict):raise ValueError('历史实验索引必须为 JSON 对象。')
    value=index_value
    lawn=LAWN
    if 'metadata' in value:
        if value.get('schema_version')!=1:raise ValueError('历史实验索引版本不支持。')
        map_value=value.get('map',{})
        if not isinstance(map_value,dict) or map_value.get('frame_id')!='world':
            raise ValueError('历史地图必须在 world 坐标系。')
        lawn=tuple(tuple(float(v) for v in p) for p in map_value.get('polygon',()))
        validate_polygon(lawn,minimum_edge=.001,minimum_area=.001,minimum_point_distance=.001)
        rgba=map_value.get('color_rgba',())
        if len(rgba)!=4 or not all(math.isfinite(float(v)) and 0.<=float(v)<=1. for v in rgba):
            raise ValueError('历史地图颜色必须是有限的 RGBA 值。')
        from mower_path_export.rendering import fingerprint
        expected_hash=map_value.get('content_hash')
        unhashed={key:item for key,item in map_value.items() if key!='content_hash'}
        if expected_hash and expected_hash!=fingerprint(unhashed):
            raise ValueError('历史地图内容摘要不匹配。')
        metadata=value.get('metadata')
        if not isinstance(metadata,dict) or metadata.get('frame_id')!='world':
            raise ValueError('历史任务元数据格式或坐标系无效。')
        # The export index keeps the complete task record under metadata.
        # Normalize it to the same shape used by legacy standalone records.
        value=deepcopy(metadata)
        value['map_snapshot']=map_value
        validate_field(value.get('raw_corners_xyz',[]),lawn)
        routes=value.get('all_candidates',[])
        exported=index_value.get('candidates',[])
        if not isinstance(routes,list) or len(exported)!=len(routes):
            raise ValueError('历史实验候选数量与图片索引不一致。')
        for route,image in zip(routes,exported):
            if not isinstance(route,dict) or not isinstance(image,dict):
                raise ValueError('历史候选或图片索引记录格式无效。')
            if route.get('id')!=image.get('id'):raise ValueError('历史候选顺序与图片索引不一致。')
            filename=image.get('png','')
            if not filename or Path(filename).name!=filename:
                raise ValueError('历史 PNG 文件名无效。')
            target=(index_path.parent/filename).resolve()
            if target.parent!=index_path.parent or not target.is_file():
                raise ValueError('历史 PNG 缺失或位于实验目录外。')
            route['png']=filename
            route['display_name']=image.get('display_name',route.get('display_name'))
            route['preview_valid']=image.get('preview_valid',route.get('preview_valid'))
    elif not isinstance(value,dict):raise ValueError('历史实验必须是 JSON 对象。')
    if value.get('frame_id','world')!='world':raise ValueError('历史地块必须使用 world 坐标系。')
    points=value.get('raw_corners_xyz')
    validate_field(points,lawn)
    routes=value.get('all_candidates',[])
    if not isinstance(routes,list):raise ValueError('历史候选必须是数组。')
    from shapely.geometry import LineString,Polygon
    safe_lawn=Polygon(lawn)
    if not safe_lawn.is_valid or safe_lawn.is_empty or not Polygon(LAWN).covers(safe_lawn):
        raise ValueError('历史地图超出中央绿色作业区域或几何无效。')
    route_ids=set()
    for route in routes:
        if not isinstance(route,dict):raise ValueError('历史候选记录无效。')
        route_id=route.get('id')
        if not isinstance(route_id,str) or not route_id or route_id in route_ids:
            raise ValueError('历史候选 ID 缺失或重复。')
        route_ids.add(route_id)
        x,y,yaw=route.get('x',[]),route.get('y',[]),route.get('yaw',[])
        if x or y or yaw:
            if not (len(x)==len(y)==len(yaw)) or len(x)==1 or not all(math.isfinite(float(v)) for seq in (x,y,yaw) for v in seq):
                raise ValueError('历史候选 x/y/yaw 数组长度或数值无效。')
            if len(x)>1 and not safe_lawn.covers(LineString(zip(x,y))):
                raise ValueError('历史候选路线越出中央绿色作业区域。')
        if not route.get('segments') and x and y:
            route['segments']=[dict(kind='UNKNOWN',purpose='legacy_unclassified',points=list(zip(x,y)))]
        if not isinstance(route.get('segments',[]),list):raise ValueError('历史路线分段格式无效。')
        for segment in route.get('segments',[]):
            if not isinstance(segment,dict) or segment.get('kind') not in ('WORK','TRANSIT','UNKNOWN'):
                raise ValueError('历史路线分段类型无效。')
            points=segment.get('points',[])
            if not isinstance(points,list) or any(not isinstance(p,(list,tuple)) or len(p)<2 or
                not all(math.isfinite(float(v)) for v in p[:2]) for p in points):
                raise ValueError('历史路线分段坐标无效。')
            if len(points)>1 and not safe_lawn.covers(LineString([(p[0],p[1]) for p in points])):
                raise ValueError('历史路线分段越出中央绿色作业区域。')
    return value,lawn


def lawn_snapshot(polygon=LAWN,color_rgba=(120/255,162/255,89/255,1.)):
    from mower_path_export.rendering import fingerprint
    validate_field([(p[0],p[1],0.) for p in polygon],polygon)
    value=dict(frame_id='world',polygon=[list(p) for p in polygon],
        color_rgba=list(color_rgba),
        purpose='explicit_central_lawn_simulation_profile')
    if len(polygon)==len(LAWN) and all(math.dist(a[:2],b[:2])<1e-8 for a,b in zip(polygon,LAWN)):
        value['scene_profile']=dict(version=1,frame_id='world',
            source='mower_sim_gz/map_geometry.py: MAP_WIDTH_M=80/2.4, MAP_HEIGHT_M=60/2.4',
            outer_polygon=[[-80/4.8,-60/4.8],[80/4.8,-60/4.8],
                           [80/4.8,60/4.8],[-80/4.8,60/4.8]])
    value['content_hash']=fingerprint(value)
    return value


def _finite_json(value):
    if isinstance(value,float) and not math.isfinite(value):return None
    if isinstance(value,dict):return {key:_finite_json(item) for key,item in value.items()}
    if isinstance(value,(list,tuple)):return [_finite_json(item) for item in value]
    return value


def compute_routes(task):
    from farmland_path_core.coverage_planner import PlannerConfig,Pose2
    from farmland_path_core.constrained_coverage import plan_constrained,evaluate_candidates
    points=task['raw_corners_xyz'];options=validate_parameters(task['planning_parameters'])
    map_snapshot=task.get('map_snapshot') or {}
    lawn=map_snapshot.get('polygon',LAWN)
    validate_field(points,lawn)
    poly=tuple((p[0],p[1]) for p in points)
    center=(sum(p[0] for p in poly)/len(poly),sum(p[1] for p in poly)/len(poly))
    if options['start_source']=='current_pose' and task.get('pose') is None:
        raise ValueError('独立模式没有实时车辆位姿；请使用边界起点或指定起点。')
    start=(task['pose'] if options['start_source']=='current_pose' else
           options['specified_start_xyyaw'] if options['start_source']=='specified_pose' else [*center,0.])
    cfg=PlannerConfig(mowing_polygon=poly,transit_polygon=tuple(tuple(p) for p in lawn),obstacles=(),
        start_pose=Pose2(*start),entry_pose=Pose2(*start),
        effective_width_m=options['working_width_m'],lane_spacing_m=options['lane_spacing_m'],
        wheelbase_m=options['wheelbase_m'],track_m=options['track_m'],
        max_steer_rad=options['max_steer_rad'],vehicle_length_m=options['vehicle_length_m'],
        vehicle_width_m=options['vehicle_width_m'],minimum_clearance_m=options['minimum_clearance_m'],
        boundary_margin_m=options['boundary_offset_m'],sample_step_m=options['interpolation_step_m'],
        grid_resolution_m=options['grid_resolution_m'],
        closure_position_tolerance_m=options['closure_position_tolerance_m'],
        closure_heading_tolerance_rad=options['closure_heading_tolerance_rad'],planning_options=options)
    if options['planning_mode']=='legacy_original':
        from mower_field_capture.rectangle_geometry import fit_rectangle
        fit_rectangle(poly,minimum_edge=1.,minimum_area=4.,minimum_point_distance=.05)
        from farmland_path_core.ros1_coverage_backend import plan_original,safe_coverage_polygon
        path=SimpleNamespace(polygon_points=[SimpleNamespace(x=x,y=y) for x,y in poly],
            arr_points=[],offset_width=options['boundary_offset_m'],working_wide=options['lane_spacing_m'],
            interpolation_step=options['interpolation_step_m'],home_turn_radius=-1.,spray_turn_radius=-1.,
            refill_x=center[0],refill_y=center[1])
        candidates,_=plan_original(cfg,path,'work')
        evaluate_candidates(cfg,candidates,safe_coverage_polygon(cfg))
    else:candidates,_=plan_constrained(cfg)
    routes=[]
    for number,candidate in enumerate(candidates,1):
        poses=candidate.base_poses(cfg.wheelbase_m)
        segments=[dict(index=index,kind='WORK' if segment.kind==0 else 'TRANSIT',
            purpose=segment.purpose or ('legacy_work' if segment.kind==0 else 'legacy_transit'),
            length_m=sum(math.dist(
                (a.x+cfg.wheelbase_m*.5*math.cos(a.yaw),a.y+cfg.wheelbase_m*.5*math.sin(a.yaw)),
                (b.x+cfg.wheelbase_m*.5*math.cos(b.yaw),b.y+cfg.wheelbase_m*.5*math.sin(b.yaw)))
                for a,b in zip(segment.poses,segment.poses[1:])),
            yaw=[p.yaw for p in segment.poses],
            points=[[p.x+cfg.wheelbase_m*.5*math.cos(p.yaw),
                     p.y+cfg.wheelbase_m*.5*math.sin(p.yaw)] for p in segment.poses])
            for index,segment in enumerate(candidate.segments,1)]
        routes.append(dict(id=candidate.name,display_name=f'割草路径_{number}',
            feasible=candidate.feasible,preview_valid=candidate.feasible,issues=candidate.issues,
            warnings=candidate.warnings,length_m=candidate.length_m,evaluation=candidate.evaluation,
            x=[p.x for p in poses],y=[p.y for p in poses],yaw=[p.yaw for p in poses],segments=segments))
    return _finite_json(routes)


def planning_worker(connection,task):
    """Spawn-safe worker. Cancellation terminates computation without touching files."""
    try:
        routes=compute_routes(task)
        record=deepcopy(task)
        for key in ('experiment_root','map_snapshot'):record.pop(key,None)
        record.update(stage='candidates_received',all_candidates=routes)
        from mower_path_export.rendering import export_experiment,fingerprint
        lawn=task.get('map_snapshot') or lawn_snapshot()
        key=fingerprint(dict(task=record,map=lawn))
        index=export_experiment(task['experiment_root'],lawn,record,key)
        connection.send(dict(index_file=str(index)))
    except Exception as exc:connection.send(dict(error=str(exc)))
    finally:connection.close()
