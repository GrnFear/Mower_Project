"""Vehicle-side boundary validation and isolated existing-planner bridge."""
import json
import hashlib
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from common_msgs.msg import CoveragePlanArray, CoveragePlanConfig, PathPointSimple, PathPointarr
from geometry_msgs.msg import Point, Point32, Pose2D, PoseStamped
from nav_msgs.msg import Path as RosPath
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from mower_field_capture.capture_session import boundary_id
from mower_field_capture.parameters import declare_common, geometry_limits
from mower_field_capture.rectangle_geometry import fit_rectangle
from mower_field_capture.planning_parameters import TUNABLE_RANGES, snapshot_id, validate_parameters


ROOT = '/field_capture/planning'
LAWN_BOUNDS = (-12.5, -8.33333333335, 12.5, 8.33333333335)
MIN_SAFE_BOUNDARY_OFFSET_M = 1.0


class PlannerGateway(Node):
    def __init__(self):
        super().__init__('field_planner_gateway')
        self._tuning = {}
        declare_common(self)
        defaults = {
            'working_width_m': 0.68, 'lane_spacing_m': 0.60,
            'boundary_offset_m': MIN_SAFE_BOUNDARY_OFFSET_M, 'interpolation_step_m': 0.10,
            'grid_resolution_m': 0.20,
            'wheelbase_m': 0.80, 'track_m': 0.64, 'max_steer_rad': 0.55,
            # Keep a small steering margin for the Pure Pursuit controller.
            'turn_radius_scale': 1.06,
            'vehicle_length_m': 1.15, 'vehicle_width_m': 0.76,
            'minimum_clearance_m': 0.20,
            'closure_position_tolerance_m': 0.03, 'closure_heading_tolerance_rad': 0.03,
            # The support surface is a code-enforced world bound, not a tunable field.
            'obstacles_xyr': [0.0, 0.0, 0.1],  # ignored while obstacle_count is zero
            'obstacle_count': 0,
            'use_current_pose_for_start': True,
            'start_pose_xyyaw': [0.0, 0.0, 0.0],
            'entry_pose_xyyaw': [0.0, 0.0, 0.0],
            'start_pose_topic': '/localization/base_pose', 'maximum_pose_age_s': 2.0,
            'sweep_offsets_rad': [0.0, 1.5707963267948966],
            'phase_fractions': [0.0], 'planner_timeout_s': 180.0,
            'gateway_record_file': '~/mower_field_capture_ws/results/gateway_last_request.json',
            'show_all_candidates': False,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.frame = str(self.get_parameter('field_frame').value)
        if self.frame != 'world':
            raise ValueError('当前已有规划器只支持 world；不能仅改 frame_id 冒充坐标变换。')
        self.retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                   reliability=ReliabilityPolicy.RELIABLE)
        self.status = self.create_publisher(String, '/field_capture/gateway_status', self.retained)
        self.export_snapshot = self.create_publisher(String, '/field_capture/export_snapshot', self.retained)
        self.markers = self.create_publisher(MarkerArray, '/field_capture/route_markers', self.retained)
        self.lawn_map = self.create_publisher(Marker, '/field_capture/lawn_map', self.retained)
        self.selected_path = self.create_publisher(RosPath, '/field_capture/selected_path_preview', self.retained)
        self.tracking_source = self.create_publisher(
            RosPath, '/field_capture/tracking_source_path', self.retained)
        self.config_pub = self.create_publisher(CoveragePlanConfig, ROOT + '/coverage_config', 10)
        self.select_pub = self.create_publisher(String, ROOT + '/coverage/select', 10)
        self.create_subscription(String, '/field_capture/boundary_upload', self._upload, 10)
        self.create_subscription(String, '/field_capture/planner_command', self._command, 10)
        self.create_subscription(CoveragePlanArray, ROOT + '/coverage_candidates', self._results, self.retained)
        self.create_subscription(String, ROOT + '/coverage_report', self._report, self.retained)
        self.generation = -1
        self.last_report_generation = -1
        self.report_cache = {}
        self.result_cache = {}
        self.retired_ids = set()
        self.capture_event_seq = -1
        self.ready = False
        self.pending = False
        self.timed_out = False
        self.display_active = False
        self.started_at = 0.0
        self.request_id = ''
        self.upload_value = {}
        self.candidates = []
        self.last_result_candidates = []
        self.selected = -1
        self.selection_confirmed = False
        self.latest_pose = None
        self.pose_received_at = 0.0
        self.create_subscription(PoseStamped, str(self._p('start_pose_topic')), self._pose, 10)
        self.create_timer(0.5, self._timeout)
        self._publish_lawn_map()
        self._status('starting', '等待独立规划器启动基线；不会显示或执行其启动示例。')

    def _p(self, name):
        if name in self._tuning:
            return self._tuning[name]
        return self.get_parameter(name).value

    def _publish_lawn_map(self):
        marker = Marker()
        marker.header.frame_id = self.frame
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns, marker.id = 'central_lawn', 0
        marker.type, marker.action = Marker.CUBE, Marker.ADD
        marker.pose.position.x = 0.0
        marker.pose.position.y = 0.0
        marker.pose.position.z = 0.016
        marker.pose.orientation.w = 1.0
        marker.scale.x, marker.scale.y, marker.scale.z = 25.0, 16.6666666667, 0.006
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.20, 0.48, 0.18, 1.0
        self.lawn_map.publish(marker)

    def _pose(self, message):
        self.latest_pose = message
        self.pose_received_at = time.monotonic()

    def _upload(self, message):
        received_id = ''
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict):
                raise ValueError('上传数据必须是 JSON 对象。')
            received_id = str(value.get('request_id', ''))
            if received_id in self.retired_ids:
                return
            if not received_id or len(received_id) > 128:
                raise ValueError('缺少有效 request_id。')
            if self.pending:
                if self.request_id in self.retired_ids:
                    raise ValueError('上一地块已清除，但规划器仍在计算；等待旧请求返回后再提交。')
                raise ValueError('上一请求仍在计算；等待其结束。超时无法撤销已有规划器任务。')
            if not self.ready:
                raise ValueError('独立规划器尚未完成启动基线，请稍后再 submit。')
            if self.config_pub.get_subscription_count() != 1:
                raise ValueError('专用规划输入必须恰好有一个订阅者；检查 launch 是否启动。')
            if self.count_publishers(ROOT + '/coverage_config') != 1:
                raise ValueError('专用规划输入出现其他发布者，请停止额外发布端。')
            if self.count_publishers(ROOT + '/coverage_candidates') != 1:
                raise ValueError('专用候选话题必须只有一个规划器。')
            if value.get('schema_version') != 1 or value.get('confirmed') is not True:
                raise ValueError('上传格式版本错误或有序地块尚未确认。')
            if value.get('frame_id') != self.frame or value.get('coordinate_units') != 'metres':
                raise ValueError('需要 world 坐标系下以 m 为单位的本地坐标。')
            raw = value.get('raw_corners_xyz', [])
            if not isinstance(raw,list) or not 3<=len(raw)<=100 or any(not isinstance(p,(tuple,list)) or len(p)!=3 for p in raw):
                raise ValueError('上传必须包含 3 至 100 个有序 xyz 边界点。')
            points = [tuple(float(v) for v in p) for p in raw]
            if not all(math.isfinite(v) for p in points for v in p):
                raise ValueError('角点必须为有限数值。')
            if boundary_id(points) != value.get('boundary_id'):
                raise ValueError('boundary_id 与点位内容不匹配。')
            proposed = validate_parameters(value.get('planning_parameters',
                {name: self._p(name) for name in TUNABLE_RANGES}))
            if proposed['planning_mode']=='legacy_original':
                if len(points)!=4:
                    raise ValueError('原算法对照模式仅支持四点矩形；三点及多边形请使用 row_sweep 或 custom。')
                fit = fit_rectangle([(p[0], p[1]) for p in points], **geometry_limits(self))
            else:
                from mower_field_capture.polygon_geometry import validate_polygon
                fit = validate_polygon([(p[0], p[1]) for p in points], **geometry_limits(self))
            if ('confirmed_snapshot_id' in value and value['confirmed_snapshot_id'] !=
                    snapshot_id(value['boundary_id'], proposed)):
                raise ValueError('边界与参数快照不匹配，请重新确认后提交。')
            previous_tuning = self._tuning
            self._tuning = proposed
            try:
                config = self._make_config(points, fit)
            except Exception:
                self._tuning = previous_tuning
                raise
            self.request_id = received_id
            self.capture_event_seq = int(value.get('event_seq', -1))
            self.upload_value = dict(value, planning_parameters=proposed,
                confirmed_snapshot_id=snapshot_id(value['boundary_id'], proposed),
                requires_confirmation=('confirmed_snapshot_id' in value))
            self.candidates = []
            self.last_result_candidates = []
            self.selected = -1
            self.selection_confirmed = False
            self.display_active = True
            self._clear_routes()
            self._save_record('received', config)
            self._status('received', f'车端已收到 {len(points)} 个有序点并独立复检通过；正在下发规划参数。')
            self.started_at = time.monotonic()
            self.pending = True
            self.timed_out = False
            self.config_pub.publish(config)
            self._status('submitted', f'{len(points)} 个实测边界点已下发独立规划器，等待候选路线。')
        except (ValueError, TypeError, KeyError, OverflowError, OSError) as exc:
            self._status('rejected', str(exc), request_id=received_id)

    def _make_config(self, points, fit, pose_override=None):
        from farmland_path_core.planning_contract import VERSION, PARAMETERS
        options = validate_parameters(self._tuning or {
            name: self._p(name) for name in TUNABLE_RANGES})
        for name, spec in PARAMETERS.items():
            if spec['status'] == 'readonly' and self.get_parameter(name).value != options[name]:
                raise ValueError(f'{name} 标定配置与统一目录不一致；请先同步车辆标定，禁止静默覆盖。')
        values = {name: float(self._p(name)) for name in TUNABLE_RANGES}
        for name, number in values.items():
            low, high = TUNABLE_RANGES[name]
            if not math.isfinite(number) or not low <= number <= high:
                raise ValueError(f'{name} 范围为 {low:g}..{high:g}。')
        if values['lane_spacing_m'] > values['working_width_m']:
            raise ValueError('lane_spacing_m 不得大于 working_width_m，否则会产生理论漏割。')
        # The fit defines sweep orientation only. Never replace the measured boundary.
        message = CoveragePlanConfig()
        message.planning_contract_version = VERSION
        message.planning_options_json = json.dumps(options, allow_nan=False)
        message.header.frame_id = self.frame
        message.header.stamp = self.get_clock().now().to_msg()
        p = message.path_config
        p.polygon_points = [PathPointSimple(x=x, y=y) for x, y, _ in points]
        offset = float(self._p('boundary_offset_m'))
        if offset < MIN_SAFE_BOUNDARY_OFFSET_M:
            raise ValueError(f'为保证整车留在中央绿地，boundary_offset_m 不得小于 {MIN_SAFE_BOUNDARY_OFFSET_M:.1f} m。')
        p.offset_width = offset
        # In the original ROS1 contract working_wide is scan-row spacing.
        # effective_width_m separately describes the equivalent coverage swath.
        p.working_wide = float(self._p('lane_spacing_m'))
        p.interpolation_step = float(self._p('interpolation_step_m'))
        p.home_turn_radius = p.spray_turn_radius = -1.0
        start, entry = list(self._p('start_pose_xyyaw')), list(self._p('entry_pose_xyyaw'))
        if pose_override is not None:
            start, entry = list(pose_override[0]), list(pose_override[1])
        elif (bool(self._p('use_current_pose_for_start')) if options['planning_mode'] == 'legacy_original'
              else options['start_source'] == 'current_pose'):
            if self.latest_pose is None or time.monotonic()-self.pose_received_at > float(self._p('maximum_pose_age_s')):
                raise ValueError(f'需要新鲜的 {self._p("start_pose_topic")} 作为出发与入口位姿；请检查定位适配器。')
            if self.latest_pose.header.frame_id != self.frame:
                raise ValueError('当前车位姿坐标系与 world 不一致。')
            q = self.latest_pose.pose.orientation
            yaw = math.atan2(2.0*(q.w*q.z+q.x*q.y), 1.0-2.0*(q.y*q.y+q.z*q.z))
            pose = [self.latest_pose.pose.position.x, self.latest_pose.pose.position.y, yaw]
            start = pose
            entry = pose
        if len(start) != 3 or len(entry) != 3:
            raise ValueError('start_pose_xyyaw 和 entry_pose_xyyaw 必须是 [x,y,yaw]。')
        if not all(math.isfinite(float(v)) for v in start+entry):
            raise ValueError('start_pose_xyyaw 和 entry_pose_xyyaw 必须为有限值。')
        message.start_pose = Pose2D(x=float(start[0]), y=float(start[1]), theta=float(start[2]))
        message.entry_pose = Pose2D(x=float(entry[0]), y=float(entry[1]), theta=float(entry[2]))
        p.refill_x, p.refill_y = float(start[0]), float(start[1])
        self.planning_pose = (list(map(float, start)), list(map(float, entry)))
        # Hard world limit matching the central green rectangle in Gazebo.
        xmin, ymin, xmax, ymax = LAWN_BOUNDS
        transit = [xmin, ymin, xmax, ymin, xmax, ymax, xmin, ymax]
        message.transit_polygon = [Point32(x=float(transit[i]), y=float(transit[i+1]), z=0.0)
                                   for i in range(0, len(transit), 2)]
        obstacle_count = int(self._p('obstacle_count'))
        obstacles = list(self._p('obstacles_xyr')) if obstacle_count else []
        if obstacle_count < 0 or len(obstacles) != obstacle_count * 3:
            raise ValueError('obstacle_count 必须与 obstacles_xyr 中的 x,y,r 组数一致。')
        p.arr_points = [PathPointarr(x=float(obstacles[i]), y=float(obstacles[i+1]),
                                    r=float(obstacles[i+2])) for i in range(0, len(obstacles), 3)]
        for field, parameter in (
            ('effective_width_m', 'working_width_m'), ('lane_spacing_m', 'lane_spacing_m'),
            ('wheelbase_m', 'wheelbase_m'), ('track_m', 'track_m'),
            ('max_steer_rad', 'max_steer_rad'), ('vehicle_length_m', 'vehicle_length_m'),
            ('vehicle_width_m', 'vehicle_width_m'), ('minimum_clearance_m', 'minimum_clearance_m'),
            ('boundary_margin_m', 'boundary_offset_m'), ('route_sample_step_m', 'interpolation_step_m'),
            ('coverage_grid_resolution_m', 'grid_resolution_m'),
            ('closure_position_tolerance_m', 'closure_position_tolerance_m'),
            ('closure_heading_tolerance_rad', 'closure_heading_tolerance_rad'),
        ):
            setattr(message, field, float(self._p(parameter)))
        reference = fit.corners if hasattr(fit, 'corners') else fit.points
        a, b = reference[:2]
        angle = math.atan2(b[1]-a[1], b[0]-a[0])
        message.sweep_angles_rad = [angle+float(offset) for offset in self._p('sweep_offsets_rad')]
        message.phase_fractions = list(map(float, self._p('phase_fractions')))
        message.turn_radius_scale = float(self._p('turn_radius_scale'))
        return message

    def _results(self, message):
        generation = int(message.generation)
        self.result_cache[generation] = message
        self._evaluate_readiness(generation)
        if not self.ready:
            self.generation = generation
            return
        if generation <= self.generation:
            return
        self.generation = generation
        if not self.pending:
            return  # selection refreshes and unsolicited results do not replace our snapshot
        self.pending = False
        if not self.display_active:
            self._status('discarded', '原采点已变更，本次完成的候选已丢弃。')
            return
        self.candidates = []
        self.last_result_candidates = []
        self.selected = -1
        self.selection_confirmed = False
        self._clear_routes()
        if message.header.frame_id != self.frame:
            self._status('rejected', '规划器返回的坐标系不一致。')
            return
        if not message.candidates:
            report = self.report_cache.get(generation, {})
            try:
                self._save_record('candidates_received')
            except OSError as exc:
                self.get_logger().error(f'保存本轮空结果时出错：{exc}')
            if report.get('error'):
                self._status('planner_error', str(report['error']))
            else:
                self._status('rejected', '规划器返回空候选；本轮已记录，查看本包专用 coverage_report。')
            return
        for c in message.candidates:
            if (len(c.x) != len(c.y) or len(c.x) != len(c.yaw) or
                    len(c.x) == 1 or (c.feasible and len(c.x) < 2)):
                self._status('rejected', '规划器返回的 x/y/yaw 数组长度无效；通过候选至少需要两个点。')
                return
            if not all(math.isfinite(v) for array in (c.x, c.y, c.yaw) for v in array):
                self._status('rejected', '规划器返回非有限路线坐标。')
                return
        self.last_result_candidates = list(message.candidates)
        outside_count = sum(bool({'vehicle_envelope_outside_transit',
                                  'vehicle_envelope_outside_field'}.intersection(candidate.issues))
                            for candidate in message.candidates if not candidate.feasible)
        other_count = sum(not candidate.feasible and
                          not {'vehicle_envelope_outside_transit',
                               'vehicle_envelope_outside_field'}.intersection(candidate.issues)
                          for candidate in message.candidates)
        valid_candidates = [candidate for candidate in message.candidates if bool(candidate.feasible)]
        excluded = (f'；{outside_count} 条触及中央绿地安全边界' if outside_count else '')
        excluded += (f'；{other_count} 条存在其他规划问题' if other_count else '')
        if not valid_candidates:
            try:
                self._save_record('candidates_received')
            except OSError as exc:
                self.get_logger().error(f'保存本轮失败结果时出错：{exc}')
            self._status('rejected', f'本轮没有可预览候选{excluded}；旧路线已清除。输入 params 查看参数，调整后 replan。')
            return
        self._empty_tracking_source()
        self._empty_path()
        self.candidates = valid_candidates
        self.selected = 0
        self.selection_confirmed = False
        self._draw_routes()
        try:
            self._save_record('candidates_received')
        except OSError as exc:
            self.get_logger().error(f'规划成功，但保存回执失败：{exc}')
        good = len(self.candidates)
        late = '（超时后到达）' if self.timed_out else ''
        self._status('candidates_received',
                     f'收到 {len(message.candidates)} 条候选{late}，{good} 条预览通过{excluded}；'
                     '当前显示第 1 条，select N 可逐条查看；阿克曼跟踪尚未验收。')

    def _report(self, message):
        try:
            report = json.loads(message.data)
        except ValueError:
            return
        generation = int(report.get('generation', -1))
        self.report_cache[generation] = report
        self._evaluate_readiness(generation)
        # A diagnostic arriving after its result must never be attributed to a newer task.
        if generation < self.generation:
            return
        if generation == self.generation:
            if self.display_active and self.request_id and not self.pending:
                try:
                    self._save_record('candidates_received')
                    if self.candidates:
                        self._status('candidates_received', '规划评价已更新：整块实测地块与安全内区分别统计；跟踪尚未验收。')
                except OSError as exc:
                    self.get_logger().error(f'补写本轮规划诊断时失败：{exc}')
            if (generation > self.last_report_generation and self.display_active and
                    self.request_id and report.get('error')):
                self.last_report_generation = generation
                self._status('planner_error', str(report['error']))
            return
        if generation <= self.last_report_generation:
            return
        self.last_report_generation = generation
        if self.display_active and self.request_id and report.get('error'):
            self._status('planner_error', str(report['error']))

    def _evaluate_readiness(self, generation):
        if self.ready or generation not in self.report_cache or generation not in self.result_cache:
            return
        report = self.report_cache[generation]
        if report.get('error'):
            self._status('planner_not_ready', '基线规划失败：' + str(report['error']))
            return
        if self.result_cache[generation].header.frame_id != self.frame:
            self._status('planner_not_ready', '基线规划结果的坐标系不是 world。')
            return
        self.ready = True
        self._status('ready', '已收到同一代规划器候选和诊断回执；可以确认并 submit 有序地块。')

    def _command(self, message):
        try:
            value = json.loads(message.data)
            command = value.get('command')
            if command == 'clear':
                stale_id = str(value.get('request_id', ''))
                if not stale_id:
                    return
                self.retired_ids.add(stale_id)
                if stale_id == self.request_id:
                    self.display_active = False
                    self.candidates = []
                    self.selected = -1
                    self._clear_routes()
                    self._status('preview_cleared', '原采点已变更，旧预览已清除。')
                return
            if value.get('request_id') != self.request_id or not self.request_id:
                return
            if int(value.get('event_seq', -1)) < self.capture_event_seq:
                return
            if self.pending or not self.display_active:
                raise ValueError('本次请求尚无可用候选，请等待规划结果。')
            if command in ('set','replan') and self.upload_value.get('requires_confirmation'):
                raise ValueError('该任务使用已确认快照；请在采集端应用参数，再 preview、confirm、submit。')
            if command == 'params':
                values = {name: self._p(name) for name in TUNABLE_RANGES}
                values['ranges'] = TUNABLE_RANGES
                values['trial_history_file'] = str(Path(
                    str(self._p('gateway_record_file'))).expanduser().with_name(
                        'gateway_planning_trials.jsonl'))
                self._status('parameters', json.dumps(values, ensure_ascii=False))
            elif command == 'set':
                if len(value.get('args', [])) != 2:
                    raise ValueError('用法：set 参数名 数值；可调参数：' + ', '.join(TUNABLE_RANGES))
                name, raw = value['args']
                if name not in TUNABLE_RANGES:
                    raise ValueError('不可调参数；可调参数：' + ', '.join(TUNABLE_RANGES))
                number = float(raw)
                low, high = TUNABLE_RANGES[name]
                if not math.isfinite(number) or not low <= number <= high:
                    raise ValueError(f'{name} 范围为 {low:g}..{high:g}。')
                effective = {key: self._p(key) for key in TUNABLE_RANGES}
                effective[name] = number
                if effective['lane_spacing_m'] > effective['working_width_m']:
                    raise ValueError('lane_spacing_m 不得大于 working_width_m，否则会产生理论漏割。')
                self._tuning[name] = number
                self._status('parameters_updated', f'{name}={number:g}；输入 replan 使用当前边界重新规划。')
            elif command == 'replan':
                from mower_field_capture.polygon_geometry import validate_polygon
                if self.pending:
                    raise ValueError('上一轮仍在规划，请等候候选结果后再 replan。')
                points = self.upload_value.get('raw_corners_xyz', [])
                if len(points) < 3:
                    raise ValueError('没有当前地块的有效边界记录，请先提交一次地块。')
                if self.upload_value.get('planning_parameters',{}).get('planning_mode')=='legacy_original':
                    if len(points)!=4:raise ValueError('原算法对照模式仅支持四点矩形。')
                    fit=fit_rectangle([(float(p[0]),float(p[1])) for p in points],**geometry_limits(self))
                else:
                    fit=validate_polygon([(float(p[0]),float(p[1])) for p in points],**geometry_limits(self))
                config = self._make_config(points, fit, pose_override=self.planning_pose)
                effective = validate_parameters(self._tuning or {key: self._p(key) for key in TUNABLE_RANGES})
                self.upload_value.update(planning_parameters=effective,
                    confirmed_snapshot_id=snapshot_id(self.upload_value['boundary_id'], effective),
                    compatibility_debug=True)
                self._empty_tracking_source()
                self._clear_routes()
                self.candidates = []
                self.selected = -1
                self.selection_confirmed = False
                self.pending = True
                self.timed_out = False
                self.started_at = time.monotonic()
                self._save_record('replanned', config)
                self.config_pub.publish(config)
                self._status('submitted', '保留当前有序边界，已应用当前参数重新规划。')
            elif command == 'select':
                if not self.candidates:
                    raise ValueError('当前没有可供预览的候选路线。')
                index = int(value['args'][0])-1
                if index < 0 or index >= len(self.candidates):
                    raise ValueError(f'编号范围为 1..{len(self.candidates)}。')
                self.selected = index
                self.selection_confirmed = True
                self._empty_tracking_source()
                self.select_pub.publish(String(data=self.candidates[index].candidate_id))
                self._draw_routes()
                self._status('selected', f'已显示候选 {index+1}；尚未发送任何行驶指令。')
            elif command == 'publish_selected':
                if self.selected < 0:
                    raise ValueError('尚未选择候选路线。')
                route = self.candidates[self.selected]
                path = RosPath()
                path.header.frame_id = self.frame
                path.header.stamp = self.get_clock().now().to_msg()
                for x, y, yaw in zip(route.x, route.y, route.yaw):
                    p = PoseStamped()
                    p.header = path.header
                    p.pose.position = Point(x=float(x), y=float(y), z=0.10)
                    p.pose.orientation.z = math.sin(yaw*0.5)
                    p.pose.orientation.w = math.cos(yaw*0.5)
                    path.poses.append(p)
                self.selected_path.publish(path)
                qualification = ('中央绿地和实测地块内预览通过' if route.feasible
                                 else '未通过绿地或实测地块边界检查')
                route_warnings = sorted(set(route.diagnostic_issue).intersection(
                    {'route_crossover', 'route_overlap'}))
                if route_warnings:
                    qualification += '；存在路线交叉/重叠提示，查看诊断坐标'
                self._status('preview_published',
                    f'已发布 nav_msgs/Path 到 selected_path_preview；{qualification}，不会驱动车辆。')
            elif command == 'prepare_tracking':
                if self._tuning.get('planning_mode', 'legacy_original') != 'legacy_original':
                    raise ValueError('新规划模式仅开放预览；同速后桥滑移与转角变化率尚未验收，暂不准备跟踪。')
                if self.selected < 0:
                    raise ValueError('尚未选择候选路线。')
                if not self.selection_confirmed:
                    raise ValueError('请先输入 select N 明确选择要跟踪的候选路线。')
                route = self.candidates[self.selected]
                if route.turn_style == 'ROS1_ORIGINAL':
                    raise ValueError('该路线当前仅为规划预览；原算法掉头与起点接入尚未完成阿克曼适配，不能准备跟踪。')
                if self.tracking_source.get_subscription_count() != 1:
                    raise ValueError('未发现唯一的跟踪路线适配器；请用 path_tracking:=true 启动仿真。')
                if not route.feasible:
                    raise ValueError('所选候选未通过规划器约束，不能准备跟踪。')
                if len(route.x) < 2 or len(route.x) != len(route.y) or len(route.x) != len(route.yaw):
                    raise ValueError('所选候选的 x/y/yaw 路线数据无效。')
                if (len(route.travel_direction) != len(route.x)-1 or
                        any(direction != 1 for direction in route.travel_direction)):
                    raise ValueError('当前纯跟踪链只接受全程前进的候选；路线含倒车或方向数据缺失。')
                path = RosPath()
                path.header.frame_id = self.frame
                path.header.stamp = self.get_clock().now().to_msg()
                for x, y, yaw in zip(route.x, route.y, route.yaw):
                    p = PoseStamped()
                    p.header = path.header
                    p.pose.position = Point(x=float(x), y=float(y), z=0.10)
                    p.pose.orientation.z = math.sin(yaw*0.5)
                    p.pose.orientation.w = math.cos(yaw*0.5)
                    path.poses.append(p)
                self.tracking_source.publish(path)
                self._status('tracking_path_submitted',
                    f'已将可行候选 {self.selected+1} 发往跟踪适配器；只准备路径，不启动车辆。')
            else:
                raise ValueError('不支持的转接端命令。')
        except (ValueError, KeyError, IndexError, TypeError) as exc:
            self._status('command_rejected', str(exc))

    def _timeout(self):
        if self.pending and not self.timed_out and time.monotonic()-self.started_at > float(self._p('planner_timeout_s')):
            self.timed_out = True
            self._status('timeout', '规划等待超时；仍保留在途请求，防止迟到结果被误认为下一地块。')

    def _status(self, stage, detail, request_id=None):
        data = {'request_id': self.request_id if request_id is None else request_id,
                'confirmed_snapshot_id': self.upload_value.get('confirmed_snapshot_id', ''),
                'field_id': self.upload_value.get('field_id', ''),
                'field_revision': self.upload_value.get('revision', 0),
                'planning_parameters': self.upload_value.get('planning_parameters', {}),
                'stage': stage, 'detail': detail, 'generation': self.generation,
                'selected_index': self.selected+1 if self.selected >= 0 else None,
                'candidates': [{'index': i+1, 'id': c.candidate_id, 'feasible': c.feasible,
                    'display_name': self._candidate_display_name(c.candidate_id),
                    'preview_valid': bool(c.feasible), 'tracking_validated': False,
                    'issues': list(c.issues),
                    'warnings': self._candidate_warnings(c.candidate_id) + sorted(set(c.diagnostic_issue).intersection(
                        {'route_crossover','route_overlap','ackermann_curvature_exceeded'})) +
                        (['tracking_not_validated'] if c.turn_style == 'ROS1_ORIGINAL' else []),
                    'length_m': c.total_length_m,
                    'evaluation': self._candidate_evaluation(c.candidate_id),
                                'coverage_percent_grid_estimate': c.coverage_percent}
                               for i, c in enumerate(self.candidates)]}
        self.status.publish(String(data=json.dumps(data, ensure_ascii=False, allow_nan=False)))
        if stage in ('rejected', 'timeout', 'planner_error'):
            self.get_logger().warning(detail)
        else:
            self.get_logger().info(detail)

    def _save_record(self, stage, config=None):
        record = dict(self.upload_value)
        record.update(stage=stage, saved_unix_time_s=time.time(), planner_generation=self.generation,
                      selected_index=self.selected+1 if self.selected >= 0 else None,
                      candidates=[{'id': c.candidate_id, 'feasible': c.feasible,
                                   'issues': list(c.issues),
                                   'diagnostics': list(c.diagnostic_issue),
                                   'length_m': float(c.total_length_m),
                                   'coverage_percent_grid_estimate': float(c.coverage_percent),
                                   'x': list(c.x), 'y': list(c.y),
                                   'yaw': list(c.yaw)} for c in self.candidates])
        record['all_candidates'] = [dict(
            id=c.candidate_id, preview_valid=bool(c.feasible),
            display_name=self._candidate_display_name(c.candidate_id),
            tracking_validated=False, issues=list(c.issues), diagnostics=list(c.diagnostic_issue),
            length_m=float(c.total_length_m), coverage_percent_grid_estimate=float(c.coverage_percent),
            covered_area_m2=float(c.covered_area_m2), uncovered_area_m2=float(c.uncovered_area_m2),
            repeated_area_m2=float(c.repeated_area_m2),
            evaluation=self._candidate_evaluation(c.candidate_id),
            segments=self._candidate_segments(c.candidate_id),
            x=list(c.x), y=list(c.y), yaw=list(c.yaw)) for c in self.last_result_candidates]
        record['planner_report'] = self.report_cache.get(self.generation, {})
        if config is not None:
            # Exact ROS message parameters including unchanged measured boundary.
            from rosidl_runtime_py.convert import message_to_ordereddict
            record['planner_config'] = message_to_ordereddict(config)
            self.last_config = record['planner_config']
        elif hasattr(self, 'last_config'):
            record['planner_config'] = self.last_config
        target = Path(str(self._p('gateway_record_file'))).expanduser()
        target.parent.mkdir(parents=True, exist_ok=True)
        temporary = target.with_suffix(target.suffix+'.tmp')
        temporary.write_text(json.dumps(record, ensure_ascii=False, indent=2, allow_nan=False)+'\n', encoding='utf-8')
        os.replace(temporary, target)
        if stage == 'candidates_received' and self.generation in self.report_cache:
            self.export_snapshot.publish(String(data=json.dumps(record, ensure_ascii=False, allow_nan=False)))
        if stage == 'candidates_received':
            history = target.with_name('gateway_planning_trials.jsonl')
            trial_dir = target.parent / 'planning_trials'
            trial_dir.mkdir(exist_ok=True)
            request_hash = hashlib.sha256(self.request_id.encode('utf-8')).hexdigest()[:12]
            trial_key = f'{request_hash}_generation_{self.generation}'
            trial_path = trial_dir / f'{trial_key}.json'
            trial = dict(record)
            trial['trial_key'] = trial_key
            trial['planner_report'] = self.report_cache.get(self.generation, {})
            trial['all_candidates'] = record['all_candidates']
            trial_path.write_text(json.dumps(trial, ensure_ascii=False, allow_nan=False) + '\n', encoding='utf-8')
            snapshot = dict(
                trial_key=trial_key,
                routes_file=str(trial_path),
                saved_unix_time_s=record['saved_unix_time_s'],
                boundary_id=self.upload_value.get('boundary_id'),
                planner_generation=self.generation,
                planner_error=self.report_cache.get(self.generation, {}).get('error', ''),
                tuned_parameters=self.upload_value.get('planning_parameters', {}),
                candidates=[{'id': c.candidate_id, 'preview_valid': bool(c.feasible),
                             'tracking_validated': False,
                             'issues': list(c.issues),
                             'diagnostics': list(c.diagnostic_issue),
                             'length_m': float(c.total_length_m),
                             'coverage_percent_grid_estimate': float(c.coverage_percent)}
                            for c in self.last_result_candidates])
            rows = []
            if history.exists():
                for line in history.read_text(encoding='utf-8').splitlines():
                    try:
                        old = json.loads(line)
                    except ValueError:
                        continue
                    if old.get('trial_key') != trial_key:
                        rows.append(old)
            rows.append(snapshot)
            temporary_history = history.with_suffix('.jsonl.tmp')
            temporary_history.write_text(''.join(
                json.dumps(row, ensure_ascii=False, allow_nan=False) + '\n'
                for row in rows), encoding='utf-8')
            os.replace(temporary_history, history)

    def _candidate_evaluation(self, candidate_id):
        report = self.report_cache.get(self.generation, {})
        return next((c.get('evaluation', {}) for c in report.get('candidates', [])
                     if c.get('id') == candidate_id), {})

    def _candidate_segments(self, candidate_id):
        report = self.report_cache.get(self.generation, {})
        return next((c.get('segments', []) for c in report.get('candidates', [])
                     if c.get('id') == candidate_id), [])

    def _candidate_display_name(self, candidate_id):
        number=next((i for i,c in enumerate(self.last_result_candidates,1) if c.candidate_id==candidate_id),0)
        return f'割草路径_{number}'

    def _candidate_warnings(self, candidate_id):
        report=self.report_cache.get(self.generation,{})
        return next((list(c.get('warnings',[])) for c in report.get('candidates',[])
                     if c.get('id')==candidate_id),[])

    def _empty_path(self):
        path = RosPath()
        path.header.frame_id = self.frame
        self.selected_path.publish(path)

    def _empty_tracking_source(self):
        path = RosPath()
        path.header.frame_id = self.frame
        self.tracking_source.publish(path)

    def _clear_routes(self):
        self.export_snapshot.publish(String(data=json.dumps(
            {'stage': 'invalidated', 'request_id': self.request_id}, ensure_ascii=False)))
        clear = Marker()
        clear.action = Marker.DELETEALL
        self.markers.publish(MarkerArray(markers=[clear]))
        self._empty_path()
        self._empty_tracking_source()

    def _draw_routes(self):
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers = [clear]
        palette = [(0.45, 0.24, 0.12)]
        for index, candidate in enumerate(self.candidates):
            if not bool(self._p('show_all_candidates')) and index != self.selected:
                continue
            if not candidate.x:
                continue
            route_warnings=sorted(set(candidate.diagnostic_issue).intersection(
                {'route_crossover','route_overlap'}))
            m = Marker()
            m.header.frame_id = self.frame
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns, m.id, m.type, m.action = 'candidates', index, Marker.LINE_STRIP, Marker.ADD
            m.pose.orientation.w = 1.0
            m.scale.x = 0.14 if index == self.selected else 0.08
            m.color.r, m.color.g, m.color.b = palette[index % len(palette)]
            m.color.a = 1.0 if index == self.selected else 0.45
            if not candidate.feasible:
                m.color.r, m.color.g, m.color.b = 1.0, 0.2, 0.15
            m.points = [Point(x=float(x), y=float(y), z=0.20+index*0.004)
                        for x, y in zip(candidate.x, candidate.y)]
            markers.append(m)
            warning=Marker()
            warning.header.frame_id=self.frame
            warning.header.stamp=self.get_clock().now().to_msg()
            warning.ns,warning.id,warning.type,warning.action=(
                'candidate_route_warning',index,Marker.SPHERE_LIST,Marker.ADD)
            warning.pose.orientation.w=1.0
            warning.scale.x=warning.scale.y=0.30
            warning.scale.z=0.16
            warning.color.r,warning.color.g,warning.color.b,warning.color.a=(1.0,0.62,0.02,0.95)
            warning.points=[Point(x=float(x),y=float(y),z=0.26)
                for issue,x,y in zip(candidate.diagnostic_issue,candidate.diagnostic_x,
                                     candidate.diagnostic_y)
                if issue in {'route_crossover','route_overlap'}]
            if warning.points:
                markers.append(warning)
        self.markers.publish(MarkerArray(markers=markers))
        # Keep both RViz displays in sync, including late subscribers.
        path = RosPath()
        path.header.frame_id = self.frame
        path.header.stamp = self.get_clock().now().to_msg()
        if 0 <= self.selected < len(self.candidates):
            route = self.candidates[self.selected]
            for x, y, yaw in zip(route.x, route.y, route.yaw):
                p = PoseStamped()
                p.header = path.header
                p.pose.position = Point(x=float(x), y=float(y), z=0.20)
                p.pose.orientation.z = math.sin(yaw*0.5)
                p.pose.orientation.w = math.cos(yaw*0.5)
                path.poses.append(p)
        self.selected_path.publish(path)


def main(args=None):
    rclpy.init(args=args)
    node = PlannerGateway()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
