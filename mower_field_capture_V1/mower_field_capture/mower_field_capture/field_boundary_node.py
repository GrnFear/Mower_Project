"""Operator-side point collection, validation, upload and RViz feedback."""
import json
import math
from pathlib import Path
import shlex
import time
import uuid

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Point, PointStamped, PoseStamped
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray

from mower_field_capture.capture_session import CaptureSession
from mower_field_capture.parameters import declare_common, geometry_limits
from mower_field_capture.pose_capture import AutoTrack, PoseCapture
from mower_field_capture.field_store import FieldStore, atomic_json, new_identity, read_field
from mower_field_capture.planning_parameters import catalogue, defaults, snapshot_id, validate_parameters


class FieldBoundaryNode(Node):
    def __init__(self):
        super().__init__('mower_field_capture')
        declare_common(self)
        self.declare_parameter('capture_pose_topic', '/localization/base_pose')
        self.declare_parameter('maximum_pose_age_s', 2.0)
        self.declare_parameter('allow_clicked_points', False)
        self.declare_parameter('auto_minimum_distance_m', 0.25)
        self.declare_parameter('auto_minimum_interval_s', 0.5)
        self.declare_parameter('auto_maximum_points', 10000)
        self.declare_parameter('track_visualization_max_points', 2000)
        self.declare_parameter('track_file', '~/mower_field_capture_ws/results/capture_track.json')
        self.declare_parameter('boundary_file', '~/mower_field_capture_ws/results/field_boundary.json')
        self.declare_parameter('draft_file', '~/mower_field_capture_ws/results/field_boundary_draft.json')
        self.declare_parameter('field_library', '~/mower_field_capture_ws/results/fields')
        self.declare_parameter('restore_draft', True)
        self.frame = str(self.get_parameter('field_frame').value)
        self.session = CaptureSession(**geometry_limits(self))
        self.tuning = defaults()
        self.identity = new_identity()
        self.store = FieldStore(str(self.get_parameter('field_library').value))
        self.confirmed_snapshot = ''
        self.draft_writable = True
        self.position = PoseCapture()
        self.track = AutoTrack(
            float(self.get_parameter('auto_minimum_distance_m').value),
            float(self.get_parameter('auto_minimum_interval_s').value),
            int(self.get_parameter('auto_maximum_points').value))
        self.auto_enabled = False
        self.request_id = ''
        self.gateway_state = {}
        self.event_seq = 0
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.markers = self.create_publisher(MarkerArray, '/field_capture/markers', retained)
        self.status = self.create_publisher(String, '/field_capture/status', retained)
        # Upload is volatile: starting a gateway later must never replay an old task.
        self.upload = self.create_publisher(String, '/field_capture/boundary_upload', 10)
        self.planner_command = self.create_publisher(String, '/field_capture/planner_command', 10)
        self.create_subscription(PointStamped, '/clicked_point', self._clicked, 10)
        self.create_subscription(String, '/field_capture/command', self._command, 10)
        self.create_subscription(String, '/field_capture/gateway_status', self._gateway, retained)
        self.create_subscription(PoseStamped, str(self.get_parameter('capture_pose_topic').value),
                                 self._pose, qos_profile_sensor_data)
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self._auto_tick, clock=self._steady_clock)
        detail = '采集端就绪：按边界顺序采集至少 3 点或加载有序地块，再 preview、confirm、submit。'
        draft = Path(str(self.get_parameter('draft_file').value)).expanduser()
        if bool(self.get_parameter('restore_draft').value) and draft.exists():
            try:
                self._load_field(draft, allow_partial=True)
                detail = '已恢复自动草稿；历史确认失效，请重新 preview、confirm。'
            except (ValueError, OSError, TypeError) as exc:
                self.draft_writable = False
                detail = f'草稿恢复失败，保留原文件：{exc}；加载有效文件或 reset 后恢复自动保存。'
        self._feedback(detail)

    def _invalidate_preview(self):
        self.confirmed_snapshot = ''
        if self.request_id:
            self.planner_command.publish(String(data=json.dumps(
                {'request_id': self.request_id, 'command': 'clear', 'args': []})))
            self.request_id = ''
        self.gateway_state = {}

    def _pose(self, message):
        p = message.pose.position
        stamp = message.header.stamp
        try:
            self.position.update((p.x, p.y, p.z), message.header.frame_id,
                                 stamp.sec + stamp.nanosec * 1e-9, time.monotonic())
        except ValueError:
            pass  # The invalid fix is cleared; recording will explain the failure.

    def _current_fix(self):
        return self.position.current(
            frame_id=self.frame, now=time.monotonic(),
            clock_s=self.get_clock().now().nanoseconds * 1e-9,
            max_age_s=float(self.get_parameter('maximum_pose_age_s').value))

    def _auto_tick(self):
        if not self.auto_enabled:
            return
        try:
            fix = self._current_fix()
            if self.track.append(fix, str(self.get_parameter('capture_pose_topic').value)):
                self._feedback(f'自动轨迹已记录 {len(self.track.samples)} 点；不计入地块边界点。')
        except ValueError as exc:
            self.auto_enabled = False
            self._feedback(f'自动采样已停止：{exc}；定位恢复后手动 auto_start。', error=True)

    def _clicked(self, message):
        try:
            if not bool(self.get_parameter('allow_clicked_points').value):
                raise ValueError('地图点选默认关闭；请用采点面板记录当前位置。坐标点选仅供仿真对照。')
            if message.header.frame_id != self.frame:
                raise ValueError(f'点位坐标系必须是 {self.frame}，实际为 {message.header.frame_id!r}。')
            p = message.point
            self.session.add(p.x, p.y, p.z, 'rviz_mouse')
            self._invalidate_preview()
            self._feedback(f'已记录 P{len(self.session.points)}：({p.x:.3f}, {p.y:.3f}, {p.z:.3f}) m')
        except ValueError as exc:
            self._feedback(str(exc), error=True)

    def _command(self, message):
        try:
            words = shlex.split(message.data)
            if not words:
                return
            command, args = words[0].lower(), words[1:]
            if command == 'help':
                raise ValueError('命令：record_pose、auto_start/auto_stop、record_track_pose、track_save/track_clear、point x y [z]、undo、reset、load 路径、library、name 名称、preview、confirm、submit、params、set 参数 值、tune JSON、select N、publish_selected、prepare_tracking、status、save、save_as 路径。')
            elif command == 'point':
                if len(args) not in (2, 3):
                    raise ValueError('用法：point x y [z]，单位 m。')
                p = list(map(float, args))
                self.session.add(*p, source='keyboard_local_xyz')
                self._invalidate_preview()
                text = f'已记录 P{len(self.session.points)}：{self.session.points[-1]} m'
            elif command == 'record_pose':
                self._require_no_args(args)
                fix = self._current_fix()
                self.session.add(*fix.xyz, source='capture_pose_topic',
                                 metadata=fix.metadata(str(self.get_parameter('capture_pose_topic').value)))
                self._invalidate_preview()
                text = f'已记录当前参考点 P{len(self.session.points)}：{self.session.points[-1]} m'
            elif command == 'record_track_pose':
                self._require_no_args(args)
                fix = self._current_fix()
                added = self.track.append_manual(
                    fix, str(self.get_parameter('capture_pose_topic').value))
                text = (f'已人工记录参考轨迹点 {len(self.track.samples)}：{fix.xyz} m。'
                        if added else '当前定位样本已记录，不重复追加。')
            elif command in ('auto_start', 'auto_stop'):
                self._require_no_args(args)
                if command == 'auto_start':
                    self._current_fix()
                self.auto_enabled = command == 'auto_start'
                text = ('自动轨迹采样已开启，满足距离和时间门限才记录；边界点仍由人工触发。'
                        if self.auto_enabled else '自动采样已停止；轨迹保留，可 track_save。')
            elif command == 'track_clear':
                self._require_no_args(args)
                self.auto_enabled = False
                self.track.clear()
                text = '自动采样已停止，参考轨迹已清空；地块边界点保留。'
            elif command == 'track_save':
                self._require_no_args(args)
                self._save_track()
                text = f'参考轨迹已保存，共 {len(self.track.samples)} 点。'
            elif command in ('undo', 'reset'):
                self._require_no_args(args)
                getattr(self.session, command)()
                if command == 'reset':
                    self.identity = new_identity()
                    self.draft_writable = True
                self._invalidate_preview()
                text = '已更新点位；原确认失效，需要重新 preview 和 confirm。'
            elif command == 'load':
                if len(args) != 1:
                    raise ValueError('用法：load JSON文件路径')
                self._load_field(args[0])
                self._invalidate_preview()
                self._save_draft()
                text = '有序地块已载入；旧确认不会沿用。请重新 preview 检查后 confirm。'
            elif command == 'preview':
                self._require_no_args(args)
                self._invalidate_preview()
                fit = self.session.preview()
                text = (f'简单多边形检查通过：{len(fit.points)} 点，面积 {fit.area:.3f} m²，'
                        f'周长 {fit.perimeter:.3f} m，边界已闭合。')
            elif command == 'confirm':
                self._require_no_args(args)
                self.session.confirm()
                self.confirmed_snapshot = snapshot_id(self.session.snapshot()['boundary_id'], self.tuning)
                try:
                    record, path = self.store.save_version(self._snapshot())
                except (ValueError, OSError, TypeError):
                    self.session.confirmed = False
                    self.confirmed_snapshot = ''
                    raise
                self.identity['revision'] = record['revision']
                text = f'边界与规划参数已确认，版本 v{record["revision"]} 已保存：{path}；submit 才请求规划。'
            elif command == 'submit':
                self._require_no_args(args)
                self.session.submission()
                if self.confirmed_snapshot != snapshot_id(self.session.snapshot()['boundary_id'], self.tuning):
                    raise ValueError('边界或参数已变化，请重新 preview、confirm。')
                if (self.request_id and self.gateway_state.get('stage')
                        in ('queued', 'received', 'submitted', 'timeout')):
                    raise ValueError('当前地块请求仍在规划中；等待候选或失败回执后再提交。')
                if self.upload.get_subscription_count() == 0:
                    raise ValueError('尚未发现规划转接端；请先启动 planner_gateway。')
                request_id = uuid.uuid4().hex
                payload = self._snapshot()
                payload.update(request_id=request_id, frame_id=self.frame, confirmed=True,
                               event_seq=self.event_seq)
                self._save(payload)
                self.request_id = request_id
                self.gateway_state = {'stage': 'queued', 'detail': '请求已从操作端发送。'}
                self.upload.publish(String(data=json.dumps(payload, ensure_ascii=False, allow_nan=False)))
                text = f'{len(self.session.points)} 个有序边界点已上传，request_id={request_id}；等待转接端回执。'
            elif command == 'save':
                self._require_no_args(args)
                self._save()
                text = '当前采点记录已保存。'
            elif command == 'save_as':
                if len(args) != 1:
                    raise ValueError('用法：save_as 文件路径（JSON 或 YAML）。')
                target = Path(args[0]).expanduser()
                # JSON is also a valid YAML document.
                atomic_json(target, self._snapshot())
                text = f'已另存为 {target}。'
            elif command == 'name':
                if len(args) != 1 or not args[0].strip():
                    raise ValueError('用法：name 地块名称。')
                self.identity['field_name'] = args[0].strip()
                text = '地块名称已更新。'
            elif command == 'library':
                self._require_no_args(args)
                text = f'地块库共 {len(self.store.entries())} 个历史版本。'
            elif command in ('tune', 'set'):
                if command == 'tune':
                    if len(args) != 1:
                        raise ValueError('用法：tune JSON对象。')
                    changes = json.loads(args[0])
                else:
                    if len(args) != 2:
                        raise ValueError('用法：set 参数名 数值。')
                    changes = {args[0]: args[1]}
                if not isinstance(changes, dict):
                    raise ValueError('参数必须为对象。')
                tuned = validate_parameters(dict(self.tuning, **changes))
                if tuned != self.tuning:
                    self.tuning = tuned
                    self.session._invalidate()
                    self._invalidate_preview()
                text = '参数草稿已应用；请 preview、confirm 后 submit。'
            elif command == 'params':
                self._require_no_args(args)
                text = json.dumps(self.tuning, ensure_ascii=False)
            elif command == 'replan':
                self._require_no_args(args)
                raise ValueError('重新规划请先 preview、confirm，再 submit；参数变更必须重新确认。')
            elif command == 'status':
                self._require_no_args(args)
                text = (f'边界点 {len(self.session.points)}/3+，confirmed={self.session.confirmed}，'
                        f'自动采样={self.auto_enabled}，参考轨迹 {len(self.track.samples)} 点。')
            elif command in ('select', 'publish_selected', 'prepare_tracking'):
                if not self.request_id:
                    raise ValueError('请先提交本地块并等待候选路线。')
                if command == 'select' and (len(args) != 1 or not args[0].isdigit()):
                    raise ValueError('用法：select 1（编号从 1 开始）。')
                if command in ('publish_selected', 'prepare_tracking'):
                    self._require_no_args(args)
                payload = {'request_id': self.request_id, 'command': command, 'args': args,
                           'event_seq': self.event_seq}
                self.planner_command.publish(String(data=json.dumps(payload)))
                text = f'已向转接端发送 {message.data}。'
            else:
                raise ValueError(f'未知命令 {command}；在键盘终端输入 help 查看说明。')
            self._feedback(text, ack_command=message.data)
        except (ValueError, OSError, TypeError, OverflowError) as exc:
            self._feedback(str(exc), error=True, ack_command=message.data)

    @staticmethod
    def _require_no_args(args):
        if args:
            raise ValueError('该命令不接受额外参数。')

    def _gateway(self, message):
        try:
            value = json.loads(message.data)
        except (ValueError, TypeError):
            return
        if not isinstance(value, dict):
            return
        # Ignore retained status from a preceding session.
        if not self.request_id and value.get('request_id', '') == '':
            self.gateway_state = value
            self._feedback('转接端：' + value.get('detail', value.get('stage', 'unknown')),
                           error=value.get('stage') in ('rejected', 'timeout', 'planner_error'))
            return
        if value.get('request_id') != self.request_id:
            return
        self.gateway_state = value
        self._feedback('转接端：' + value.get('detail', value.get('stage', 'unknown')),
                       error=value.get('stage') in ('rejected', 'timeout'))

    def _save_track(self):
        value = {'schema_version': 1, 'coordinate_units': 'metres', 'frame_id': self.frame,
                 'purpose': 'reference_track_only', 'samples': self.track.samples,
                 'saved_unix_time_s': time.time()}
        self._write_json('track_file', value)

    def _save(self, payload=None):
        value = self._snapshot() if payload is None else dict(payload)
        value.update(frame_id=self.frame, saved_unix_time_s=time.time())
        self._write_json('boundary_file', value)

    def _save_draft(self):
        if not self.draft_writable:
            return
        value = self._snapshot()
        value.update(frame_id=self.frame, saved_unix_time_s=time.time(), draft=True)
        self._write_json('draft_file', value)

    def _write_json(self, parameter, value):
        target = Path(str(self.get_parameter(parameter).value)).expanduser()
        atomic_json(target, value)

    def _snapshot(self):
        value = self.session.snapshot()
        value.update(self.identity)
        value.update(frame_id=self.frame, planning_parameters=dict(self.tuning),
                     confirmed_snapshot_id=self.confirmed_snapshot)
        return value

    def _load_field(self, path, allow_partial=False):
        session, tuning, value = read_field(path, self.frame, geometry_limits(self), allow_partial)
        identity = new_identity(value.get('field_name', '导入地块'))
        for key in identity:
            if key in value:
                identity[key] = value[key]
        self.session, self.tuning, self.identity = session, tuning, identity
        self.confirmed_snapshot = ''
        self.draft_writable = True

    def _feedback(self, detail, error=False, ack_command=''):
        value = self._snapshot()
        value.update(frame_id=self.frame, request_id=self.request_id,
                     parameter_catalogue=catalogue(), field_library=self.store.entries(),
                     detail=detail, error=error, ack_command=ack_command, gateway=self.gateway_state,
                     capture_pose_topic=str(self.get_parameter('capture_pose_topic').value),
                     auto_enabled=self.auto_enabled, track_count=len(self.track.samples),
                     event_seq=self.event_seq)
        self.event_seq += 1
        self.status.publish(String(data=json.dumps(value, ensure_ascii=False, allow_nan=False)))
        # Keep this logger at one severity. Humble's Python logger can raise
        # when a single logger is alternated between INFO and WARN calls;
        # the structured status message above carries the error flag.
        self.get_logger().info(detail)
        try:
            self._save_draft()
        except OSError as exc:
            self.get_logger().error(f'自动保存采点草稿失败：{exc}')
        self._draw()

    def _marker(self, namespace, identity, kind, color):
        m = Marker()
        m.header.frame_id = self.frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = namespace, identity, kind, Marker.ADD
        m.pose.orientation.w = 1.0
        m.color.r, m.color.g, m.color.b, m.color.a = color
        return m

    def _draw(self):
        clear = Marker()
        clear.action = Marker.DELETEALL
        markers = [clear]
        if self.track.samples:
            line = self._marker('reference_track', 0, Marker.LINE_STRIP, (0.8, 0.4, 1.0, 1.0))
            line.scale.x = 0.04
            limit = int(self.get_parameter('track_visualization_max_points').value)
            samples = self.track.visualization_samples(limit)
            line.points = [Point(x=s['xyz'][0], y=s['xyz'][1], z=0.10) for s in samples]
            markers.append(line)
        for i, (x, y, _) in enumerate(self.session.points):
            m = self._marker('corners', i, Marker.SPHERE, (1.0, 0.8, 0.1, 1.0))
            m.pose.position = Point(x=x, y=y, z=0.12)
            m.scale.x = m.scale.y = m.scale.z = 0.25
            markers.append(m)
            label = self._marker('labels', i, Marker.TEXT_VIEW_FACING, (1.0, 1.0, 1.0, 1.0))
            label.pose.position = Point(x=x, y=y, z=0.60)
            label.scale.z = 0.32
            label.text = f'P{i+1} ({x:.2f}, {y:.2f})'
            markers.append(label)
        if len(self.session.points) >= 2:
            line = self._marker('raw_boundary', 0, Marker.LINE_STRIP, (1.0, 0.85, 0.1, 1.0))
            line.scale.x = 0.06
            points = self.session.points + (self.session.points[:1] if len(self.session.points) >= 3 else [])
            line.points = [Point(x=x, y=y, z=0.08) for x, y, _ in points]
            markers.append(line)
        self.markers.publish(MarkerArray(markers=markers))


def main(args=None):
    rclpy.init(args=args)
    node = FieldBoundaryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
