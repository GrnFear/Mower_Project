"""Standalone, ROS-free field editor and constrained route planning workbench."""
import json
import math
import multiprocessing
import os
from pathlib import Path
import subprocess
import sys
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk
import uuid

from mower_field_capture.capture_session import CaptureSession, boundary_id
from mower_field_capture.field_store import FieldStore, atomic_json, new_identity, read_field
from mower_field_capture.map_view import MapViewport
from mower_field_capture.planning_parameters import PARAMETERS, defaults, validate_parameters
from mower_field_capture.polygon_geometry import diagnose_polygon, validate_polygon
from mower_path_export.rendering import (LAYER_COLORS, PURPOSE_LABELS, PREVIEW_STYLE_VERSION,
    render_image, route_segments)
from mower_field_capture.standalone_model import (
    lawn_snapshot,
    load_experiment,
    planning_worker,
    read_coordinates,
    task_snapshot,
)


LAWN = (
    (-12.5, -8.33333333335),
    (12.5, -8.33333333335),
    (12.5, 8.33333333335),
    (-12.5, 8.33333333335),
)
UI_COLORS = {
    'sidebar': '#182334',
    'sidebar_hover': '#24344d',
    'sidebar_border': '#293a54',
    'accent': '#2563eb',
    'accent_hover': '#1d4ed8',
    'accent_soft': '#eff6ff',
    'accent_bar': '#60a5fa',
    'success': '#0f9f6e',
    'success_hover': '#057a55',
    'success_soft': '#ecfdf5',
    'warning': '#b45309',
    'warning_soft': '#fffbeb',
    'warning_border': '#f5d08a',
    'danger': '#b42318',
    'danger_soft': '#fef2f2',
    'danger_border': '#f3c2c2',
    'bg': '#f1f5f9',
    'surface': '#ffffff',
    'surface_alt': '#f8fafc',
    'border': '#dbe3ee',
    'border_strong': '#cbd5e1',
    'map': '#e9eef3',
    'map_grid_minor': '#dde5ec',
    'map_grid_major': '#cdd8e2',
    'lawn': '#5b9650',
    'lawn_outline': '#2e5d32',
    'field_fill': '#d9b85a',
    'field_border': '#a16207',
    'field_ok': '#0f766e',
    'field_error': '#dc2626',
    'route_work': '#7c431f',
    'route_transit': '#2563eb',
    'route_unknown': '#475569',
    'start_marker': '#10b981',
    'end_marker': '#ef4444',
    'robot_marker': '#0284c7',
    'ink': '#1e293b',
    'ink_secondary': '#475569',
    'muted': '#64748b',
    'brown': '#754324',
}


class RoundedButton(tk.Canvas):
    """Refined canvas button with crisp rounded corners, left active indicator, and clear hover/disabled states."""

    def __init__(
        self,
        parent,
        text='',
        command=None,
        *,
        width=100,
        height=44,
        image=None,
        active=False,
        variant='dark',
        text_color='white',
        radius=10,
    ):
        self.command = command
        self.label = text
        self.icon = image
        self.active = active
        self.variant = variant
        self.text_color = text_color
        self.radius = radius
        self.enabled = True
        parent_bg = parent.cget('bg') if 'bg' in parent.keys() else UI_COLORS['sidebar']
        super().__init__(
            parent,
            width=width,
            height=height,
            bg=parent_bg,
            highlightthickness=0,
            bd=0,
            cursor='hand2',
            takefocus=1,
        )
        self.bind('<Configure>', self._draw)
        self.bind('<Enter>', self._on_enter)
        self.bind('<Leave>', self._on_leave)
        self.bind('<Button-1>', self._on_click)
        self.bind('<FocusIn>', lambda _e: self._draw())
        self.bind('<FocusOut>', lambda _e: self._draw())
        self.bind('<Return>', self._on_click)
        self.bind('<space>', self._on_click)
        self._hover = False
        self._draw()

    def _fill(self):
        if not self.enabled:
            return '#e2e8f0' if self.variant == 'light' else '#1f2c40'
        if self.variant == 'light':
            return '#f8fafc' if not self._hover else '#eef2f7'
        if self.variant == 'primary':
            return UI_COLORS['accent_hover'] if self._hover else UI_COLORS['accent']
        if self.active:
            return UI_COLORS['accent_hover'] if self._hover else UI_COLORS['accent']
        return UI_COLORS['sidebar_hover'] if self._hover else UI_COLORS['sidebar']

    def _outline(self):
        if self.focus_get() == self:
            return '#93c5fd'
        if self.variant == 'light':
            return UI_COLORS['border_strong']
        return ''

    def _draw_rounded(self, x1, y1, x2, y2, radius, fill, outline='', width=1):
        r = max(2.0, min(radius, (x2 - x1) / 2.0, (y2 - y1) / 2.0))
        pts = []
        for cx, cy, start in (
            (x1 + r, y1 + r, 180),
            (x2 - r, y1 + r, 270),
            (x2 - r, y2 - r, 0),
            (x1 + r, y2 - r, 90),
        ):
            for degree in range(start, start + 91, 15):
                angle = math.radians(degree)
                pts.append((cx + r * math.cos(angle), cy + r * math.sin(angle)))
        self.create_polygon(
            [v for p in pts for v in p],
            fill=fill,
            outline=outline,
            width=width,
            smooth=False,
        )

    def _draw(self, _event=None):
        self.delete('all')
        w, h = max(1, self.winfo_width()), max(1, self.winfo_height())
        if w <= 2 or h <= 2:
            w, h = int(self.cget('width')), int(self.cget('height'))
        outline = self._outline()
        self._draw_rounded(1, 1, w - 1, h - 1, self.radius, self._fill(), outline=outline, width=1)
        if self.variant == 'dark' and self.active:
            self._draw_rounded(1, 8, 5, h - 8, 2, UI_COLORS['accent_bar'])
        fg = self.text_color
        if not self.enabled:
            fg = '#94a3b8' if self.variant == 'light' else '#64748b'
        elif self.variant == 'dark' and not self.active and not self._hover:
            fg = '#cbd5e1'
        if self.icon is not None:
            self.create_image(22 if self.variant != 'light' else 20, h / 2, image=self.icon)
        if self.label:
            if self.icon is not None and self.variant != 'light':
                self.create_text(
                    44,
                    h / 2,
                    text=self.label,
                    anchor='w',
                    fill=fg,
                    font=('TkDefaultFont', 10, 'bold' if self.active else 'normal'),
                )
            elif self.icon is not None:
                self.create_text(
                    w / 2 + 12,
                    h / 2,
                    text=self.label,
                    anchor='center',
                    fill=fg,
                    font=('TkDefaultFont', 10, 'bold'),
                )
            else:
                self.create_text(
                    w / 2,
                    h / 2,
                    text=self.label,
                    anchor='center',
                    fill=fg,
                    font=('TkDefaultFont', 10, 'bold'),
                )

    def _on_enter(self, _event):
        if self.enabled:
            self._hover = True
            self._draw()

    def _on_leave(self, _event):
        self._hover = False
        self._draw()

    def _on_click(self, _event=None):
        if self.enabled and self.command:
            self.command()

    def set_active(self, active):
        self.active = bool(active)
        self._draw()

    def set_enabled(self, enabled):
        self.enabled = bool(enabled)
        self.configure(cursor='hand2' if self.enabled else 'arrow')
        self._draw()


class StandalonePlannerUI:
    def __init__(self, root, data_directory=None):
        self.root = root
        self.root.title('割草机独立规划工作台')
        self.root.geometry('1360x780')
        self.root.minsize(1024, 650)
        self.data_directory = Path(data_directory or '~/mower_field_capture_ws/results').expanduser()
        self.data_directory.mkdir(parents=True, exist_ok=True)
        self.fields_directory = self.data_directory / 'fields'
        self.coordinate_directory = self.data_directory / 'coordinate_inputs'
        self.experiment_directory = self.data_directory / 'standalone_experiments'
        self.log_directory = self.data_directory / 'logs' / 'standalone_ui'
        for directory in (self.fields_directory, self.coordinate_directory,
                          self.experiment_directory, self.log_directory):
            directory.mkdir(parents=True, exist_ok=True)
        self.store = FieldStore(self.fields_directory)
        self.session = CaptureSession(
            **dict(minimum_edge=1.0, minimum_area=4.0, minimum_point_distance=0.05)
        )
        self.identity = new_identity('独立规划地块')
        self.parameters = defaults()
        self.parameters['planning_mode'] = 'row_sweep'
        self.confirmed_id = ''
        self.routes = []
        self.experiments = []
        self.viewport = MapViewport(30.0)
        self.map_bounds = None
        self.pose = None
        self.pose_received_at = None
        self.loaded_experiment_path = None
        self.loaded_experiment = None
        self.current_index_path = None
        self.result_task = None
        self.generation = 0
        self.worker = None
        self.worker_pipe = None
        self.ros_preview = None
        self.ros_poll_generation = 0
        self.ros_lawn = None
        self.ros_map_data = None
        self.ros_routes = []
        self.ros_status = ''
        self.draft_path = self.data_directory / 'standalone_draft.json'
        self.aliases_path = self.data_directory / 'experiment_aliases.json'
        self.experiment_aliases = self._load_experiment_aliases()
        self.experiment_page = 0
        self.experiment_page_size = 8
        self._drag = None
        self._edge_rotation = None
        self._vertex_drag = None
        self.interaction_mode = tk.StringVar(value='pan')
        self.add_point_mode = tk.BooleanVar(value=False)
        self._syncing_mode = False
        self._pressed_map_action = None
        self._pressed_path_point = None
        self._visible_path_points = []
        self._selected_path_point = None
        self._selected_boundary_index = None
        self._cursor_world = None
        self._last_diagnosis = None
        self._field_dirty = False
        self._params_dirty = False
        self._params_outdated_routes = False
        self._boundary_outdated_routes = False
        self._planning_state = 'idle'  # idle|running|cancelling|cancelled|done|failed|timeout
        self._cancel_requested = False
        self._last_successful_snapshot = None
        self._last_successful_routes = []
        self._last_successful_index = None
        self._last_run_params = None
        self._ros_state = 'disconnected'  # disconnected|connecting|connected|failed|reconnecting
        self._current_page = 'map'
        self._plan_elapsed_job = None
        self._suppress_log_trace = False
        self.show_lawn_layer = tk.BooleanVar(value=True)
        self.show_field_layer = tk.BooleanVar(value=True)
        self.show_route_points = tk.BooleanVar(value=False)
        self.show_map_grid = tk.BooleanVar(value=True)
        self.show_map_legend = tk.BooleanVar(value=True)
        self._ui_images = {}
        self._map_overlay_photos = {}
        self._hover_map_button = None
        self._lawn_photo = None
        self._lawn_photo_key = None
        self._lawn_source_image = None
        self.progress_value = tk.DoubleVar(value=0.0)
        self.progress_stage_text = tk.StringVar(value='')
        self.param_drawer_widgets = {}
        self.param_popup = None
        self.param_popup_canvas = None
        self.param_draft_btn = None
        self._progress_frame = None
        self._route_preview_photos = []
        self._route_compare_mode = False
        self._route_png_images = {}
        self._route_png_refresh_job = None
        self._route_png_render_signature = None
        self._last_png_body_size = None
        self._result_sashes_initialized = False
        self._route_view_mode = 'png'  # png|vector
        self._vector_viewport = MapViewport(26.0)
        self._vector_bounds = None
        self._vector_drag = None
        self._param_view_mode = 'draft'  # draft|current_run|history|diff
        self._param_search_var = tk.StringVar(value='')
        self._param_filter_var = tk.StringVar(value='all')  # all|active|readonly|planned
        self._planned_group_expanded = tk.BooleanVar(value=False)
        self._log_entries = []
        self._log_level_filter = tk.StringVar(value='ALL')
        self._log_search_var = tk.StringVar(value='')
        self._log_scope_var = tk.StringVar(value='all')  # all|experiment
        self._log_autoscroll_var = tk.BooleanVar(value=True)
        self.log_text = None
        self.log_tree = None
        self.log_file = self.log_directory / (
            time.strftime('standalone_ui_%Y%m%d_%H%M%S_') + uuid.uuid4().hex[:8] + '.log'
        )
        self._log_write_error = ''
        self.log_storage_hint = tk.StringVar(value=f'自动保存目录：{self.log_directory}')
        self.status = tk.StringVar(value='独立模式：无需启动 Gazebo 或 ROS；所有路线只用于预览。')
        self.status.trace_add('write', self._on_status_log_trace)
        self.interaction_mode.trace_add('write', self._on_interaction_mode_change)
        self.add_point_mode.trace_add('write', self._on_add_point_var_change)
        self._init_param_vars()
        self.build()
        self._append_log('独立规划工作台已启动（独立模式：无需启动 Gazebo 或 ROS；所有路线只用于预览）。', 'INFO', source='系统')
        self.root.bind_all('<Button-1>', self._on_root_click, add='+')
        self.root.bind_all('<Escape>', self._on_global_escape, add='+')
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.refresh_library()
        self.refresh_experiments()
        self._update_workflow_state()
        self._update_header_badges()
        self._update_footer_telemetry()
        self.draw_map()
        if self.draft_path.exists():
            try:
                value = json.loads(self.draft_path.read_text(encoding='utf-8'))
                if value.get('raw_corners_xyz'):
                    self.status.set('发现上次自动保存的草稿；点击“恢复”继续编辑，旧确认不会沿用。')
            except (OSError, ValueError):
                pass

    def _load_experiment_aliases(self):
        if not self.aliases_path.is_file():
            return {}
        try:
            data = json.loads(self.aliases_path.read_text(encoding='utf-8'))
            return {str(k): str(v) for k, v in data.items() if isinstance(v, str)} if isinstance(data, dict) else {}
        except (OSError, ValueError):
            return {}

    def _save_experiment_aliases(self):
        try:
            atomic_json(self.aliases_path, self.experiment_aliases)
        except (OSError, ValueError, TypeError) as exc:
            self._append_log(f'实验名称别名保存失败：{exc}', 'WARN', source='实验')

    def _on_interaction_mode_change(self, *_args):
        if self._syncing_mode:
            return
        mode = self.interaction_mode.get()
        self._syncing_mode = True
        try:
            self.add_point_mode.set(mode == 'add_point')
        finally:
            self._syncing_mode = False
        if hasattr(self, 'canvas'):
            cursor_map = {
                'pan': '',
                'add_point': 'crosshair',
                'delete_point': 'pirate',
                'edit_point': 'fleur',
            }
            self.canvas.configure(cursor=cursor_map.get(mode, ''))
        self.update_add_point_hint()
        self._update_footer_telemetry()
        self.draw_map()

    def _on_add_point_var_change(self, *_args):
        if self._syncing_mode:
            return
        self._syncing_mode = True
        try:
            if self.add_point_mode.get():
                self.interaction_mode.set('add_point')
            elif self.interaction_mode.get() == 'add_point':
                self.interaction_mode.set('pan')
        finally:
            self._syncing_mode = False
        self._on_interaction_mode_change()

    def _on_global_escape(self, _event=None):
        if self._edge_rotation is not None:
            self._finish_edge_rotation(cancel=True)
            return
        if self._vertex_drag is not None:
            self._finish_vertex_drag(cancel=True)
            return
        if self.param_popup is not None and self.param_popup.winfo_manager():
            self.close_param_draft_drawer()
            return
        if self.interaction_mode.get() != 'pan':
            self.interaction_mode.set('pan')
            self._set_status_quiet('已退出编辑模式，恢复浏览平移。')

    def _set_status_quiet(self, msg):
        self._suppress_log_trace = True
        try:
            self.status.set(msg)
        finally:
            self._suppress_log_trace = False

    def _infer_log_source(self, msg):
        if any(k in msg for k in ('ROS', 'ros', '/field_capture')):
            return 'ROS'
        if any(k in msg for k in ('参数', '草稿')):
            return '参数'
        if any(k in msg for k in ('规划', '候选', '超时', '取消')):
            return '规划'
        if any(k in msg for k in ('历史实验', '实验', 'PNG', '导出')):
            return '实验'
        if any(k in msg for k in ('点', '边线', '多边形', '边界', '调角', '坐标', '地块')):
            return '地图'
        if any(k in msg for k in ('日志', '保存', '读取', '加载')):
            return '文件'
        return '系统'

    def _on_status_log_trace(self, *_args):
        if getattr(self, '_suppress_log_trace', False):
            return
        msg = self.status.get().strip()
        if not msg:
            return
        if any(k in msg for k in ('失败', '超时', '拒绝', '无效', '错误')):
            level = 'ERROR'
        elif any(k in msg for k in ('通过', '已保存', '已加载', '已连接', '已导出', '已完成', '已导入')):
            level = 'SUCCESS'
        elif any(k in msg for k in ('取消', '警告', '忽略', '未找到', '已退出', '不一致')):
            level = 'WARN'
        else:
            level = 'INFO'
        self._append_log(msg, level, source=self._infer_log_source(msg))
        self._update_footer_telemetry()

    def _current_log_context(self):
        if self.loaded_experiment_path is not None:
            return self.loaded_experiment_path.parent.name[:16]
        if self.current_index_path is not None:
            return self.current_index_path.parent.name[:16]
        name = self.identity.get('field_name', '')
        return name[:12] if name else '-'

    def _append_log(self, message, level='INFO', source='系统', context=None):
        ts = time.strftime('%Y-%m-%d %H:%M:%S')
        ctx = context if context is not None else self._current_log_context()
        entry = (ts, level, str(source), str(ctx), str(message))
        self._log_entries.append(entry)
        try:
            with self.log_file.open('a', encoding='utf-8') as stream:
                stream.write(f'[{ts}] [{level}] [{source}] [{ctx}] {message}\n')
            self._log_write_error = ''
            self.log_storage_hint.set(f'自动保存目录：{self.log_directory}')
        except OSError as exc:
            self._log_write_error = str(exc)
            self.log_storage_hint.set(f'日志自动保存失败：{exc}；本次记录仍保留在界面中。')
        if self.log_tree is not None:
            self._refresh_log_view(insert_last=entry)

    def save_current_log(self):
        try:
            self.log_directory.mkdir(parents=True, exist_ok=True)
            text = ''.join(
                f'[{ts}] [{level}] [{source}] [{ctx}] {message}\n'
                for ts, level, source, ctx, message in self._log_entries
            )
            self.log_file.write_text(text, encoding='utf-8')
            self._log_write_error = ''
            self.status.set(f'当前日志已保存：{self.log_file}')
        except OSError as exc:
            self.status.set(f'日志保存失败：{exc}')
            messagebox.showerror('日志保存失败', str(exc), parent=self.root)

    def view_history_log(self):
        name = filedialog.askopenfilename(
            parent=self.root, title='查看历史日志', initialdir=str(self.log_directory),
            filetypes=[('日志文件', '*.log *.txt'), ('所有文件', '*')],
        )
        if not name:
            return
        try:
            path = Path(name)
            content = path.read_text(encoding='utf-8-sig')
        except (OSError, UnicodeError) as exc:
            self.status.set(f'历史日志读取失败：{exc}')
            messagebox.showerror('历史日志读取失败', str(exc), parent=self.root)
            return
        window = tk.Toplevel(self.root)
        window.title(f'历史日志 — {path.name}')
        window.geometry('1000x650')
        window.minsize(640, 360)
        ttk.Label(window, text=path.name, padding=10).pack(fill='x')
        body = ttk.Frame(window, padding=(10, 0, 10, 10))
        body.pack(fill='both', expand=True)
        scrollbar = ttk.Scrollbar(body, orient='vertical')
        scrollbar.pack(side='right', fill='y')
        viewer = tk.Text(
            body, wrap='word', font=('TkFixedFont', 10), bg='#ffffff',
            fg=UI_COLORS['ink'], padx=10, pady=8, yscrollcommand=scrollbar.set,
        )
        viewer.pack(side='left', fill='both', expand=True)
        scrollbar.configure(command=viewer.yview)
        viewer.insert('1.0', content)
        viewer.configure(state='disabled')
        self.status.set(f'已打开历史日志：{path.name}')

    @staticmethod
    def _file_name_part(value):
        return ''.join(c if c.isalnum() or c in '-_' else '_' for c in str(value))[:48] or '未命名'

    @staticmethod
    def _file_timestamp(value, fallback_path):
        try:
            timestamp = float(value)
            if not math.isfinite(timestamp):
                raise ValueError('invalid timestamp')
            return time.strftime('%Y%m%d_%H%M%S', time.localtime(timestamp))
        except (TypeError, ValueError, OverflowError, OSError):
            return time.strftime('%Y%m%d_%H%M%S', time.localtime(fallback_path.stat().st_mtime))

    def _publish_field_files(self, entries):
        # Keep canonical versions untouched; expose complete dated snapshots in
        # the field directory so the file picker needs no subfolder traversal.
        for entry in entries:
            source = Path(entry['path'])
            try:
                value = json.loads(source.read_text(encoding='utf-8'))
                stamp = self._file_timestamp(value.get('saved_unix_time_s'), source)
                label = self._file_name_part(value.get('field_name', '地块'))
                field_id = self._file_name_part(value.get('field_id', source.parent.name))
                revision = int(value.get('revision', 0))
                target = self.fields_directory / f'{stamp}_{label}_{field_id}_v{revision:04d}.json'
                if not target.exists():
                    atomic_json(target, value)
            except (OSError, ValueError, TypeError) as exc:
                self._append_log(f'地块文件整理失败：{source.name}；{exc}', 'WARN')

    def _init_param_vars(self):
        self.param_vars = {}
        self.param_display_vars = {}
        self.suspend_parameter_trace = True
        for name in PARAMETERS:
            var = tk.StringVar()
            value = self.parameters[name]
            var.set(
                json.dumps(value, ensure_ascii=False) if isinstance(value, (list, dict, bool)) else str(value)
            )
            var.trace_add('write', self.on_parameter_edit)
            self.param_vars[name] = var
        self.suspend_parameter_trace = False

    def _draft_drawer_parameter_items(self):
        return [(name, spec) for name, spec in PARAMETERS.items()
                if spec['status'] == 'active' and spec.get('ui_level') != 'advanced']

    @staticmethod
    def _system_config_parameter_items():
        return [(name, dict(spec, group='高级设置') if spec.get('ui_level') == 'advanced' else spec)
                for name, spec in PARAMETERS.items()
                if spec['status'] != 'active' or spec.get('ui_level') == 'advanced']

    def _parameter_ui_var(self, name):
        spec = PARAMETERS[name]
        labels = spec.get('choice_labels') or ({'true': '启用', 'false': '关闭'} if spec['type'] == 'bool' else {})
        if not labels:
            return self.param_vars[name], None
        if name not in self.param_display_vars:
            raw = self.param_vars[name]
            display = tk.StringVar(value=labels.get(raw.get(), raw.get()))
            def to_raw(*_args):
                value = next((key for key, label in labels.items() if label == display.get()), None)
                if value is not None and value != raw.get():
                    raw.set(value)
            def to_display(*_args):
                value = labels.get(raw.get(), raw.get())
                if display.get() != value:
                    display.set(value)
            display.trace_add('write', to_raw)
            raw.trace_add('write', to_display)
            self.param_display_vars[name] = display
        return self.param_display_vars[name], tuple(labels.values())

    @staticmethod
    def _parameter_hint(spec):
        state = {'active': '已接入', 'readonly': '车辆配置，只读', 'planned': '尚未接入，不参与规划'}[spec['status']]
        return f"{spec['unit'] + ' · ' if spec['unit'] else ''}{state} · {spec['description']}"

    def _parameter_tooltip(self, widget, name):
        popup = [None]
        def hide(_event=None):
            if popup[0] is not None:
                popup[0].destroy()
                popup[0] = None
        def show(_event):
            hide()
            tip = tk.Toplevel(widget)
            tip.wm_overrideredirect(True)
            spec = PARAMETERS[name]
            reason = getattr(self, '_parameter_disabled_reasons', {}).get(name, '')
            tk.Label(tip, text=f"{name}\n{self._parameter_hint(spec)}" + ('\n' + reason if reason else ''),
                     font=('TkDefaultFont', 8), wraplength=min(360, max(120, widget.winfo_screenwidth()-40)),
                     justify='left', bg='#fffce8', fg='#243642', padx=8, pady=6, relief='solid', bd=1).pack()
            tip.update_idletasks()
            x = min(widget.winfo_rootx()+10, widget.winfo_screenwidth()-tip.winfo_reqwidth()-8)
            y = widget.winfo_rooty()+widget.winfo_height()+4
            if y+tip.winfo_reqheight() > widget.winfo_screenheight()-8:
                y = widget.winfo_rooty()-tip.winfo_reqheight()-4
            tip.wm_geometry(f'+{max(0,x)}+{max(0,y)}')
            popup[0] = tip
        widget.bind('<Enter>', show, add='+')
        widget.bind('<Leave>', hide, add='+')
        widget.bind('<Destroy>', hide, add='+')

    @staticmethod
    def _bind_vertical_wheel(widget, canvas):
        def _on_wheel(event):
            if getattr(event, 'delta', 0):
                canvas.yview_scroll(int(-1 * (event.delta / 120)), 'units')
            return 'break'

        widget.bind('<MouseWheel>', _on_wheel, add='+')
        widget.bind('<Button-4>', lambda _e: (canvas.yview_scroll(-1, 'units'), 'break')[1], add='+')
        widget.bind('<Button-5>', lambda _e: (canvas.yview_scroll(1, 'units'), 'break')[1], add='+')

    def _configure_styles(self):
        style = ttk.Style(self.root)
        try:
            style.theme_use('clam')
        except tk.TclError:
            pass
        bg = UI_COLORS['bg']
        surface = UI_COLORS['surface']
        ink = UI_COLORS['ink']
        style.configure('.', font=('TkDefaultFont', 9), background=bg, foreground=ink)
        style.configure('TFrame', background=bg)
        style.configure('Surface.TFrame', background=surface)
        style.configure('TLabel', background=bg, foreground=ink)
        style.configure('Surface.TLabel', background=surface, foreground=ink)
        style.configure('Muted.TLabel', background=bg, foreground=UI_COLORS['muted'], font=('TkDefaultFont', 9))
        style.configure('TCheckbutton', background=bg, foreground=ink)
        style.configure('Surface.TCheckbutton', background=surface, foreground=ink)
        style.configure('TRadiobutton', background=bg, foreground=ink)
        style.configure('TEntry', fieldbackground=surface, foreground=ink, bordercolor=UI_COLORS['border_strong'], padding=4)
        style.map('TEntry',
                  fieldbackground=[('readonly', '#f1f5f9'), ('disabled', '#f1f5f9')],
                  foreground=[('readonly', '#475569'), ('disabled', '#94a3b8')])
        style.configure('TCombobox', fieldbackground=surface, foreground=ink, bordercolor=UI_COLORS['border_strong'], padding=3)
        style.map('TCombobox',
                  fieldbackground=[('readonly', surface), ('disabled', '#f1f5f9')],
                  foreground=[('disabled', '#94a3b8')])

        # Clear button hierarchy: Default/Secondary, Primary, Success, Danger, Compact
        style.configure('TButton',
                        background=surface, foreground=ink,
                        bordercolor=UI_COLORS['border_strong'], lightcolor=surface, darkcolor=surface,
                        padding=(10, 5), relief='flat', focusthickness=1, focuscolor=UI_COLORS['accent'])
        style.map('TButton',
                  background=[('disabled', '#f1f5f9'), ('pressed', '#e2e8f0'), ('active', '#f1f5f9')],
                  foreground=[('disabled', '#94a3b8'), ('active', UI_COLORS['ink'])],
                  bordercolor=[('disabled', '#e2e8f0'), ('active', '#94a3b8')])

        style.configure('Primary.TButton',
                        background=UI_COLORS['accent'], foreground='#ffffff',
                        bordercolor=UI_COLORS['accent'], lightcolor=UI_COLORS['accent'], darkcolor=UI_COLORS['accent'],
                        padding=(12, 6), font=('TkDefaultFont', 9, 'bold'), relief='flat')
        style.map('Primary.TButton',
                  background=[('disabled', '#bfdbfe'), ('pressed', '#1e40af'), ('active', UI_COLORS['accent_hover'])],
                  foreground=[('disabled', '#f8fafc')],
                  bordercolor=[('disabled', '#bfdbfe'), ('active', UI_COLORS['accent_hover'])])

        style.configure('Success.TButton',
                        background=UI_COLORS['success'], foreground='#ffffff',
                        bordercolor=UI_COLORS['success'], lightcolor=UI_COLORS['success'], darkcolor=UI_COLORS['success'],
                        padding=(10, 5), font=('TkDefaultFont', 9, 'bold'), relief='flat')
        style.map('Success.TButton',
                  background=[('disabled', '#a7f3d0'), ('pressed', '#046c4e'), ('active', UI_COLORS['success_hover'])],
                  foreground=[('disabled', '#f0fdf4')])

        style.configure('Danger.TButton',
                        background=UI_COLORS['danger_soft'], foreground=UI_COLORS['danger'],
                        bordercolor=UI_COLORS['danger_border'], lightcolor=UI_COLORS['danger_soft'], darkcolor=UI_COLORS['danger_soft'],
                        padding=(10, 5), relief='flat')
        style.map('Danger.TButton',
                  background=[('disabled', '#f8fafc'), ('pressed', '#fecaca'), ('active', '#fee2e2')],
                  foreground=[('disabled', '#cbd5e1'), ('active', '#991b1b')])

        style.configure('Compact.TButton',
                        background=surface, foreground=ink,
                        bordercolor=UI_COLORS['border_strong'], padding=(6, 3), relief='flat', font=('TkDefaultFont', 9))
        style.map('Compact.TButton',
                  background=[('disabled', '#f1f5f9'), ('pressed', '#e2e8f0'), ('active', '#eef2f7')],
                  foreground=[('disabled', '#94a3b8')])

        style.configure('ActiveTab.TButton',
                        background=UI_COLORS['accent_soft'], foreground=UI_COLORS['accent'],
                        bordercolor='#bfdbfe', padding=(8, 4), font=('TkDefaultFont', 9, 'bold'), relief='flat')
        style.map('ActiveTab.TButton',
                  background=[('active', '#dbeafe')])

        style.configure('Treeview',
                        rowheight=26, background=surface, fieldbackground=surface,
                        foreground=ink, bordercolor=UI_COLORS['border'], font=('TkDefaultFont', 9))
        style.map('Treeview',
                  background=[('selected', '#dbeafe')],
                  foreground=[('selected', '#1e3a8a')])
        style.configure('Treeview.Heading',
                        background=UI_COLORS['surface_alt'], foreground=UI_COLORS['ink_secondary'],
                        bordercolor=UI_COLORS['border'], padding=(6, 5),
                        font=('TkDefaultFont', 9, 'bold'), relief='flat')
        style.map('Treeview.Heading',
                  background=[('active', '#e2e8f0')])

        style.configure('Horizontal.TProgressbar',
                        troughcolor='#e2e8f0', background=UI_COLORS['accent'],
                        bordercolor='#e2e8f0', lightcolor=UI_COLORS['accent'], darkcolor=UI_COLORS['accent'])

    def _make_badge(self, parent, label_prefix=''):
        frame = tk.Frame(parent, bg=UI_COLORS['surface_alt'],
                         highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=7, pady=3)
        dot = tk.Label(frame, text='●', bg=UI_COLORS['surface_alt'], fg=UI_COLORS['muted'], font=('TkDefaultFont', 7))
        dot.pack(side='left', padx=(0, 4))
        if label_prefix:
            tk.Label(frame, text=label_prefix, bg=UI_COLORS['surface_alt'],
                     fg=UI_COLORS['muted'], font=('TkDefaultFont', 8)).pack(side='left', padx=(0, 3))
        val = tk.Label(frame, text='-', bg=UI_COLORS['surface_alt'], fg=UI_COLORS['ink'],
                       font=('TkDefaultFont', 8, 'bold'))
        val.pack(side='left')
        return {'frame': frame, 'dot': dot, 'label': val}

    @staticmethod
    def _set_badge(badge, text, fg, bg, border):
        badge['frame'].configure(bg=bg, highlightbackground=border)
        badge['dot'].configure(bg=bg, fg=fg)
        badge['label'].configure(bg=bg, fg=fg, text=text)
        for child in badge['frame'].winfo_children():
            if child not in (badge['dot'], badge['label']):
                child.configure(bg=bg)

    def _update_header_badges(self):
        if not hasattr(self, '_hdr_badges'):
            return
        page_meta = {
            'map': ('地图作业规划', '编辑地块边界、检查几何合法性并生成候选路线'),
            'route_preview': ('路径预览管理', '核验候选路线指标、来源与预览图，管理历史实验'),
            'parameters': ('系统参数配置', '管理草稿参数、查看本次/历史运行快照与差异对比'),
            'history': ('历史日志记录', '按级别、来源与上下文检索工作台操作与规划记录'),
        }
        title, sub = page_meta.get(self._current_page, ('割草机独立规划工作台', ''))
        self._hdr_title.set(title)
        self._hdr_subtitle.set(sub)

        field_name = (self.identity.get('field_name') or '未命名地块').strip()
        if len(field_name) > 10:
            field_name = field_name[:9] + '…'
        rev = self.identity.get('revision', 0)
        dirty_txt = '·未保存' if self._field_dirty else ''
        self._set_badge(
            self._hdr_badges['field'],
            f'{field_name} v{rev}{dirty_txt}',
            UI_COLORS['warning'] if self._field_dirty else UI_COLORS['ink'],
            UI_COLORS['warning_soft'] if self._field_dirty else UI_COLORS['surface_alt'],
            UI_COLORS['warning_border'] if self._field_dirty else UI_COLORS['border'],
        )

        # Boundary check status
        if self.session.confirmed and self.confirmed_id:
            if self._last_diagnosis and self._last_diagnosis.get('warnings'):
                self._set_badge(self._hdr_badges['check'], '有警告', UI_COLORS['warning'], UI_COLORS['warning_soft'], UI_COLORS['warning_border'])
            else:
                self._set_badge(self._hdr_badges['check'], '已通过', UI_COLORS['field_ok'], UI_COLORS['success_soft'], '#a7f3d0')
        elif self._last_diagnosis is not None and not self._last_diagnosis.get('valid'):
            self._set_badge(self._hdr_badges['check'], '检查失败', UI_COLORS['danger'], UI_COLORS['danger_soft'], UI_COLORS['danger_border'])
        else:
            self._set_badge(self._hdr_badges['check'], '待检查', UI_COLORS['ink_secondary'], UI_COLORS['surface_alt'], UI_COLORS['border'])

        # Planning lifecycle status
        plan_map = {
            'idle': ('空闲', UI_COLORS['ink_secondary'], UI_COLORS['surface_alt'], UI_COLORS['border']),
            'running': ('规划中', UI_COLORS['accent'], UI_COLORS['accent_soft'], '#bfdbfe'),
            'cancelling': ('已请求取消', UI_COLORS['warning'], UI_COLORS['warning_soft'], UI_COLORS['warning_border']),
            'cancelled': ('已取消', UI_COLORS['warning'], UI_COLORS['warning_soft'], UI_COLORS['warning_border']),
            'done': ('已完成', UI_COLORS['field_ok'], UI_COLORS['success_soft'], '#a7f3d0'),
            'failed': ('规划失败', UI_COLORS['danger'], UI_COLORS['danger_soft'], UI_COLORS['danger_border']),
            'timeout': ('规划超时', UI_COLORS['danger'], UI_COLORS['danger_soft'], UI_COLORS['danger_border']),
        }
        ptxt, pfg, pbg, pbd = plan_map.get(self._planning_state, plan_map['idle'])
        if self._planning_state == 'running' and hasattr(self, 'worker_started'):
            ptxt = f'规划中 {time.monotonic() - self.worker_started:.0f}s'
        self._set_badge(self._hdr_badges['plan'], ptxt, pfg, pbg, pbd)

        # Result source status
        if self.loaded_experiment_path is not None:
            self._set_badge(self._hdr_badges['source'], '查看历史', UI_COLORS['warning'], UI_COLORS['warning_soft'], UI_COLORS['warning_border'])
        elif self.routes:
            if self._boundary_outdated_routes or self._params_outdated_routes:
                self._set_badge(self._hdr_badges['source'], '结果过期', UI_COLORS['warning'], UI_COLORS['warning_soft'], UI_COLORS['warning_border'])
            else:
                self._set_badge(self._hdr_badges['source'], '本次结果', UI_COLORS['field_ok'], UI_COLORS['success_soft'], '#a7f3d0')
        else:
            self._set_badge(self._hdr_badges['source'], '无结果', UI_COLORS['muted'], UI_COLORS['surface_alt'], UI_COLORS['border'])

        # ROS status (strictly independent of local planning)
        ros_map = {
            'disconnected': ('未连接', UI_COLORS['muted'], UI_COLORS['surface_alt'], UI_COLORS['border']),
            'connecting': ('连接中', UI_COLORS['accent'], UI_COLORS['accent_soft'], '#bfdbfe'),
            'connected': ('已连接', UI_COLORS['field_ok'], UI_COLORS['success_soft'], '#a7f3d0'),
            'failed': ('连接失败', UI_COLORS['danger'], UI_COLORS['danger_soft'], UI_COLORS['danger_border']),
            'reconnecting': ('重连中', UI_COLORS['warning'], UI_COLORS['warning_soft'], UI_COLORS['warning_border']),
        }
        rtxt, rfg, rbg, rbd = ros_map.get(self._ros_state, ros_map['disconnected'])
        self._set_badge(self._hdr_badges['ros'], rtxt, rfg, rbg, rbd)

        # Quick jump button to new candidate results
        if hasattr(self, '_hdr_jump_btn'):
            if self.routes and self._planning_state == 'done' and self._current_page != 'route_preview':
                if not self._hdr_jump_btn.winfo_manager():
                    self._hdr_jump_btn.pack(side='left', padx=(8, 0))
            elif self._hdr_jump_btn.winfo_manager():
                self._hdr_jump_btn.pack_forget()

    def _update_footer_telemetry(self):
        if not hasattr(self, '_footer_mode_var'):
            return
        mode_labels = {
            'pan': '模式: 浏览平移',
            'add_point': '模式: 单击打点 (Esc退出)',
            'delete_point': '模式: 点击删点 (Esc退出)',
            'edit_point': '模式: 拖动调点 (Esc退出)',
        }
        self._footer_mode_var.set(mode_labels.get(self.interaction_mode.get(), '模式: 浏览'))
        self._footer_zoom_var.set(f'缩放: {self.viewport.zoom_percent}%')
        n = len(self.session.points)
        closed = '已闭合' if n >= 3 else '未闭合'
        self._footer_points_var.set(f'点位: {n} ({closed})')
        if self._cursor_world is not None:
            self._footer_coord_var.set(f'坐标: X {self._cursor_world[0]:.2f}, Y {self._cursor_world[1]:.2f} m')
        else:
            self._footer_coord_var.set('坐标: —')
        save_txt = '未保存变更' if (self._field_dirty or self._params_dirty) else '草稿已保存'
        self._footer_save_var.set(save_txt)

    def build(self):
        self.root.configure(bg=UI_COLORS['bg'])
        self._configure_styles()
        shell = tk.Frame(self.root, bg=UI_COLORS['bg'])
        shell.pack(fill='both', expand=True)

        # Compact, balanced industrial sidebar (204px) keeping existing white icons clear.
        sidebar = tk.Frame(shell, bg=UI_COLORS['sidebar'], width=204)
        sidebar.pack(side='left', fill='y')
        sidebar.pack_propagate(False)
        self._load_ui_icons()
        brand = tk.Frame(sidebar, bg=UI_COLORS['sidebar'], padx=14, pady=16)
        brand.pack(fill='x')
        logo = self._ui_images.get('mower')
        if logo:
            tk.Label(brand, image=logo, bg=UI_COLORS['sidebar']).pack(side='left', padx=(0, 10))
        brand_text = tk.Frame(brand, bg=UI_COLORS['sidebar'])
        brand_text.pack(side='left', fill='x')
        tk.Label(
            brand_text, text='割草机规划', bg=UI_COLORS['sidebar'], fg='#ffffff',
            font=('TkDefaultFont', 12, 'bold'), anchor='w',
        ).pack(anchor='w')
        tk.Label(
            brand_text, text='独立作业工作台', bg=UI_COLORS['sidebar'], fg='#94a3b8',
            font=('TkDefaultFont', 8), anchor='w',
        ).pack(anchor='w', pady=(2, 0))
        tk.Frame(sidebar, bg=UI_COLORS['sidebar_border'], height=1).pack(fill='x', padx=14, pady=(0, 10))

        nav = tk.Frame(sidebar, bg=UI_COLORS['sidebar'])
        nav.pack(fill='x', pady=(2, 0))
        self.nav_buttons = {}
        for key, label, icon in (
            ('map', '地图作业规划', 'map'),
            ('route_preview', '路径预览管理', 'route_preview'),
            ('parameters', '系统参数配置', 'parameters'),
            ('history', '历史日志记录', 'history'),
        ):
            btn = RoundedButton(
                nav,
                label,
                command=lambda page=key: self.show_page(page),
                width=182,
                height=44,
                image=self._ui_images.get(icon),
                active=(key == 'map'),
                radius=9,
            )
            btn.pack(fill='x', padx=11, pady=4)
            self.nav_buttons[key] = btn

        # Compact workflow summary pinned gently at bottom of sidebar
        tk.Frame(
            sidebar,
            bg=UI_COLORS['sidebar_border'],
            height=1
        ).pack(side='bottom', fill='x', padx=14, pady=(0, 10))

        sb_foot = tk.Frame(
            sidebar,
            bg=UI_COLORS['sidebar'],
            padx=14
        )
        sb_foot.pack(side='bottom', fill='x', pady=(0, 12))

        tk.Label(
            sb_foot,
            text='本地独立规划可用',
            bg=UI_COLORS['sidebar'],
            fg='#cbd5e1',
            font=('TkDefaultFont', 8, 'bold'),
            anchor='w',
        ).pack(anchor='w')

        tk.Label(
            sb_foot,
            text='ROS 仅作可选预览连接',
            bg=UI_COLORS['sidebar'],
            fg='#64748b',
            font=('TkDefaultFont', 8),
            anchor='w',
        ).pack(anchor='w')


        # Main workspace column: stable Top Status Bar + Page Host + Rich Bottom Status Bar
        main = tk.Frame(shell, bg=UI_COLORS['bg'])
        main.pack(side='left', fill='both', expand=True)

        header = tk.Frame(main, bg=UI_COLORS['surface'], height=56, padx=16)
        header.pack(side='top', fill='x')
        header.pack_propagate(False)
        tk.Frame(main, bg=UI_COLORS['border'], height=1).pack(side='top', fill='x')

        hdr_left = tk.Frame(header, bg=UI_COLORS['surface'])
        hdr_left.pack(side='left', fill='y', pady=8)
        self._hdr_title = tk.StringVar(value='地图作业规划')
        self._hdr_subtitle = tk.StringVar(value='')
        tk.Label(hdr_left, textvariable=self._hdr_title, bg=UI_COLORS['surface'], fg=UI_COLORS['ink'],
                 font=('TkDefaultFont', 12, 'bold'), anchor='w').pack(anchor='w')
        tk.Label(hdr_left, textvariable=self._hdr_subtitle, bg=UI_COLORS['surface'], fg=UI_COLORS['muted'],
                 font=('TkDefaultFont', 8), anchor='w').pack(anchor='w')

        hdr_right = tk.Frame(header, bg=UI_COLORS['surface'])
        hdr_right.pack(side='right', fill='y', pady=12)
        self._hdr_badges = {}
        for key, prefix in (('field', '地块'), ('check', '检查'), ('plan', '规划'), ('source', '结果'), ('ros', 'ROS')):
            badge = self._make_badge(hdr_right, prefix)
            badge['frame'].pack(side='left', padx=(0, 6))
            self._hdr_badges[key] = badge
        self._hdr_jump_btn = ttk.Button(
            hdr_right, text='查看本次候选', style='Success.TButton',
            command=lambda: self.show_page('route_preview'),
        )

        self.pages_host = ttk.Frame(main)
        self.pages_host.pack(fill='both', expand=True)
        self.map_page = tk.Frame(self.pages_host, bg=UI_COLORS['map'])
        self.route_preview_page = ttk.Frame(self.pages_host, padding=10)
        self.parameter_page = ttk.Frame(self.pages_host, padding=10)
        self.history_page = ttk.Frame(self.pages_host, padding=10)
        self.map_stage = tk.Frame(self.map_page, bg=UI_COLORS['map'])
        self.map_stage.pack(side='left', fill='both', expand=True)
        self.canvas = tk.Canvas(
            self.map_stage, background=UI_COLORS['map'], highlightthickness=0, bd=0
        )
        self.canvas.pack(fill='both', expand=True)
        self.canvas.bind('<Configure>', self.on_resize)
        self.canvas.bind('<MouseWheel>', self.on_wheel)
        self.canvas.bind('<Button-4>', lambda e: self.on_wheel(e, 1.15))
        self.canvas.bind('<Button-5>', lambda e: self.on_wheel(e, 1 / 1.15))
        self.canvas.bind('<ButtonPress-1>', self.on_press)
        self.canvas.bind('<B1-Motion>', self.on_drag)
        self.canvas.bind('<ButtonRelease-1>', self.on_release)
        self.canvas.bind('<Button-3>', lambda _e: self._on_global_escape())
        self.canvas.bind('<Motion>', self.on_canvas_motion)
        self.canvas.bind('<Leave>', lambda _e: (setattr(self, '_cursor_world', None), self._update_footer_telemetry()))
        self._build_map_overlays()

        self.field_drawer = tk.Frame(
            self.map_stage,
            width=408,
            padx=10,
            pady=10,
            bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border_strong'],
            highlightthickness=1,
        )
        self.field_drawer.pack_propagate(False)
        drawer_head = tk.Frame(self.field_drawer, bg=UI_COLORS['surface'])
        drawer_head.pack(fill='x', pady=(0, 6))
        tk.Label(drawer_head, text='地块与规划', bg=UI_COLORS['surface'], fg=UI_COLORS['ink'],
                 font=('TkDefaultFont', 11, 'bold')).pack(side='left')
        ttk.Button(drawer_head, text='收起', style='Compact.TButton',
                   command=self.toggle_field_drawer).pack(side='right')
        tk.Frame(self.field_drawer, bg=UI_COLORS['border'], height=1).pack(fill='x', pady=(0, 6))

        drawer_body_host = tk.Frame(self.field_drawer, bg=UI_COLORS['surface'])
        drawer_body_host.pack(fill='both', expand=True)
        self._drawer_canvas = tk.Canvas(
            drawer_body_host, highlightthickness=0, bd=0, background=UI_COLORS['surface']
        )
        drawer_scroll = ttk.Scrollbar(
            drawer_body_host, orient='vertical', command=self._drawer_canvas.yview
        )
        drawer_scroll.pack(side='right', fill='y')
        self._drawer_canvas.pack(side='left', fill='both', expand=True)
        self._drawer_canvas.configure(yscrollcommand=drawer_scroll.set)
        self.field_tab = tk.Frame(self._drawer_canvas, bg=UI_COLORS['surface'], padx=2, pady=2)
        self._drawer_window = self._drawer_canvas.create_window(0, 0, window=self.field_tab, anchor='nw')
        self.field_tab.bind('<Configure>', self._resize_field_drawer_content)
        self._drawer_canvas.bind('<Configure>', self._resize_field_drawer_content)
        self._bind_vertical_wheel(self._drawer_canvas, self._drawer_canvas)
        self._bind_vertical_wheel(self.field_tab, self._drawer_canvas)

        self.param_tab = ttk.Frame(self.parameter_page, padding=2)
        self.result_tab = ttk.Frame(self.route_preview_page, padding=2)
        self.history_log_tab = ttk.Frame(self.history_page, padding=2)
        self.tabs = self.pages_host
        self.build_field_tab()
        self.build_parameter_tab()
        self.build_result_tab()
        self.build_history_log_tab()
        self.param_tab.pack(fill='both', expand=True)
        self.result_tab.pack(fill='both', expand=True)
        self.history_log_tab.pack(fill='both', expand=True)

        # Structured bottom footer with readable status message + live map/save telemetry
        tk.Frame(main, bg=UI_COLORS['border'], height=1).pack(side='bottom', fill='x')
        footer = tk.Frame(main, bg=UI_COLORS['surface'], padx=12, pady=5)
        footer.pack(side='bottom', fill='x')
        self.status_bar = tk.Label(
            footer, textvariable=self.status, anchor='w', bg=UI_COLORS['surface'],
            fg=UI_COLORS['ink_secondary'], font=('TkDefaultFont', 9),
        )
        self.status_bar.pack(side='left', fill='x', expand=True)
        self._footer_mode_var = tk.StringVar(value='模式: 浏览平移')
        self._footer_zoom_var = tk.StringVar(value='缩放: 100%')
        self._footer_coord_var = tk.StringVar(value='坐标: —')
        self._footer_points_var = tk.StringVar(value='点位: 0 (未闭合)')
        self._footer_save_var = tk.StringVar(value='草稿已保存')
        for var in (
            self._footer_mode_var,
            self._footer_coord_var,
            self._footer_points_var,
            self._footer_zoom_var,
            self._footer_save_var,
        ):
            tk.Frame(footer, bg=UI_COLORS['border'], width=1, height=14).pack(side='left', padx=8)
            tk.Label(footer, textvariable=var, bg=UI_COLORS['surface'],
                     fg=UI_COLORS['muted'], font=('TkDefaultFont', 8)).pack(side='left')
        self.show_page('map')

    def _load_ui_icons(self):
        try:
            from PIL import Image, ImageDraw, ImageTk

            icon_dir = Path(__file__).resolve().parent / 'icons'
            for name, size in (
                ('mower', 38),
                ('map', 22),
                ('route_preview', 22),
                ('parameters', 22),
                ('history', 22),
                ('layers', 18),
            ):
                path = icon_dir / f'{name}.png'
                image = None
                if path.is_file():
                    try:
                        resampling = getattr(Image, 'Resampling', Image)
                        with Image.open(path) as source:
                            image = source.convert('RGBA').resize((size, size), resampling.LANCZOS)
                    except (OSError, ValueError):
                        image = None
                if image is None:
                    image = self._draw_fallback_icon(name, size, Image, ImageDraw)
                self._ui_images[name] = ImageTk.PhotoImage(image, master=self.root)
        except (ImportError, tk.TclError) as exc:
            self.status.set('界面图标初始化失败：' + str(exc))

    @staticmethod
    def _draw_fallback_icon(name, size, Image, ImageDraw):
        """Create compact built-in icons when optional PNG resources are absent."""
        canvas_size = 96
        image = Image.new('RGBA', (canvas_size, canvas_size), (0, 0, 0, 0))
        draw = ImageDraw.Draw(image)
        white = (247, 250, 252, 255)
        dark = (47, 58, 72, 255)
        blue = (45, 125, 235, 255)
        if name == 'mower':
            draw.rounded_rectangle((4, 4, 92, 92), radius=18, fill=blue)
            draw.line((50, 28, 66, 42, 80, 42), fill=white, width=6)
            draw.line((65, 42, 72, 57), fill=white, width=6)
            draw.rounded_rectangle((21, 49, 70, 67), radius=7, fill=white)
            draw.rectangle((15, 61, 78, 69), fill=white)
            draw.ellipse((21, 64, 39, 82), fill=dark)
            draw.ellipse((57, 64, 75, 82), fill=dark)
            draw.ellipse((26, 69, 34, 77), fill=white)
            draw.ellipse((62, 69, 70, 77), fill=white)
            draw.line((37, 48, 47, 38, 61, 38), fill=white, width=5)
        elif name == 'map':
            draw.line((13, 22, 39, 12, 62, 22, 84, 12), fill=white, width=7, joint='curve')
            draw.line((13, 22, 13, 79, 39, 68, 62, 79, 84, 68, 84, 12), fill=white, width=7, joint='curve')
            draw.line((39, 12, 39, 68), fill=white, width=6)
            draw.line((62, 22, 62, 79), fill=white, width=6)
        elif name == 'route_preview':
            # Large bottom-left pin + smaller top-right pin + winding S-shaped path (Figure 1)
            draw.ellipse((8, 22, 38, 52), fill=white)
            draw.polygon(((10, 42), (36, 42), (23, 64)), fill=white)
            draw.ellipse((16, 30, 30, 44), fill=UI_COLORS['sidebar'])
            draw.ellipse((64, 14, 86, 36), fill=white)
            draw.polygon(((66, 28), (84, 28), (75, 45)), fill=white)
            draw.ellipse((70, 20, 80, 30), fill=UI_COLORS['sidebar'])
            draw.line((23, 76, 56, 76, 62, 68, 55, 61, 46, 56, 52, 48, 74, 48), fill=white, width=7, joint='curve')
            draw.ellipse((19, 72, 27, 80), fill=white)
        elif name == 'parameters':
            for x, y in ((27, 48), (50, 31), (73, 61)):
                draw.line((x, 14, x, 82), fill=white, width=6)
                draw.ellipse((x - 9, y - 9, x + 9, y + 9), fill=UI_COLORS['sidebar'], outline=white, width=5)
        elif name == 'history':
            draw.rounded_rectangle((18, 11, 69, 78), radius=7, outline=white, width=6)
            draw.line((29, 29, 57, 29), fill=white, width=5)
            draw.line((29, 42, 51, 42), fill=white, width=5)
            draw.line((29, 55, 44, 55), fill=white, width=5)
            draw.ellipse((51, 48, 87, 84), outline=white, width=5)
            draw.line((69, 54, 69, 66, 78, 71), fill=white, width=4)
        elif name == 'layers':
            color = (63, 70, 82, 255)
            draw.polygon(((48, 12), (85, 32), (48, 52), (11, 32)), fill=color)
            draw.polygon(((14, 45), (48, 63), (82, 45), (89, 52), (48, 75), (7, 52)), fill=color)
            draw.polygon(((14, 63), (48, 81), (82, 63), (89, 70), (48, 93), (7, 70)), fill=color)
        resampling = getattr(Image, 'Resampling', Image)
        return image.resize((size, size), resampling.LANCZOS)

    def _build_map_overlays(self):
        # All map controls are drawn on the map canvas itself. They overlay the
        # fitted lawn without taking any space away from the map viewport.
        self.map_hint = self.canvas
        self.map_hint_items = {}
        self._map_button_actions = {
            'map_layer_button': self.toggle_layer_popup,
            'field_tools_button': self.toggle_field_drawer,
            'mode_pan_button': lambda: self.interaction_mode.set('pan'),
            'mode_add_button': lambda: self.interaction_mode.set('add_point'),
            'mode_edit_button': lambda: self.interaction_mode.set('edit_point'),
            'mode_del_button': lambda: self.interaction_mode.set('delete_point'),
            'fit_field_button': self.fit_to_field,
            'locate_button': self.locate_start,
            'zoom_in_button': lambda: self.viewport.zoom_at(1.25),
            'zoom_out_button': lambda: self.viewport.zoom_at(1 / 1.25),
            'reset_view_button': self.viewport.reset,
            'clear_sel_button': self.clear_map_selection,
            'return_draft_button': self._clear_loaded_history_banner,
        }
        for tag in self._map_button_actions:
            self.canvas.tag_bind(tag, '<Enter>', lambda _e, t=tag: self._map_button_hover(t, True))
            self.canvas.tag_bind(tag, '<Leave>', lambda _e, t=tag: self._map_button_hover(t, False))
        self.canvas.tag_bind('add_point_hint', '<Enter>', lambda _e: self.canvas.configure(cursor='hand2'))
        self.canvas.tag_bind('add_point_hint', '<Leave>', lambda _e: self.canvas.configure(cursor=''))
        self.layer_popup = tk.Frame(
            self.map_stage, bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border_strong'], highlightthickness=1, padx=8, pady=8,
        )
        tk.Label(
            self.layer_popup, text='地图显示图层', bg=UI_COLORS['surface'],
            fg=UI_COLORS['ink'], font=('TkDefaultFont', 9, 'bold'),
        ).pack(anchor='w', padx=4, pady=(0, 4))
        for label, var in (
            ('中央绿色作业区', self.show_lawn_layer),
            ('世界坐标网格', self.show_map_grid),
            ('地块边界与路线', self.show_field_layer),
            ('详细路径点', self.show_route_points),
            ('底部语义图例', self.show_map_legend),
        ):
            tk.Checkbutton(
                self.layer_popup,
                text=label,
                variable=var,
                command=self.on_route_point_layer_toggle if var is self.show_route_points else self.draw_map,
                bg=UI_COLORS['surface'],
                activebackground=UI_COLORS['surface_alt'],
                selectcolor=UI_COLORS['surface'],
                anchor='w',
                font=('TkDefaultFont', 9),
                fg=UI_COLORS['ink'],
            ).pack(fill='x', padx=2, pady=1)

    @staticmethod
    def _round_panel(canvas, x1, y1, x2, y2, radius, fill, outline='', tags=()):
        points = []
        for cx, cy, start in (
            (x1 + radius, y1 + radius, 180),
            (x2 - radius, y1 + radius, 270),
            (x2 - radius, y2 - radius, 0),
            (x1 + radius, y2 - radius, 90),
        ):
            for degree in range(start, start + 91, 5):
                angle = math.radians(degree)
                points.append((cx + radius * math.cos(angle), cy + radius * math.sin(angle)))
        return canvas.create_polygon(
            [v for p in points for v in p], fill=fill, outline=outline, smooth=False, tags=tags
        )

    def _run_map_action(self, callback):
        self._drag = None
        callback()
        self.draw_map()
        return 'break'

    def _map_tags_at(self, x, y):
        for item in reversed(self.canvas.find_overlapping(x, y, x, y)):
            tags = set(self.canvas.gettags(item))
            if 'ui_map_button' in tags or 'ui_map_card' in tags:
                return tags
        return set()

    def _map_button_hover(self, tag, hover):
        if not hasattr(self, 'canvas'):
            return
        self._hover_map_button = tag if hover else None
        self.canvas.configure(cursor='hand2' if hover else '')
        box = self._map_button_boxes.get(tag)
        if box:
            x1, y1, x2, y2 = box
            radius = min(14, (y2 - y1) / 2, (x2 - x1) / 3)
            photo = self._rounded_overlay_image(
                x2 - x1,
                y2 - y1,
                fill=(242, 244, 246, 255) if hover else (255, 255, 255, 255),
                radius=radius,
                outline='#d6dbe0',
                shadow=True,
            )
            for item in self.canvas.find_withtag(tag + '_bg'):
                self.canvas.itemconfigure(item, image=photo)

    def _rounded_overlay_image(
        self, width, height, *, fill=(255, 255, 255, 235), radius=8, outline='#e2e2e2', shadow=True
    ):
        width, height = int(width), int(height)
        key = (width, height, fill, int(radius), outline, bool(shadow))
        photo = self._map_overlay_photos.get(key)
        if photo is not None:
            return photo
        from PIL import Image, ImageDraw, ImageFilter, ImageTk

        pad = 8 if shadow else 0
        factor = 3
        image = Image.new('RGBA', ((width + pad * 2) * factor, (height + pad * 2) * factor), (0, 0, 0, 0))
        left = pad * factor
        top = pad * factor
        right = left + width * factor - 1
        bottom = top + height * factor - 1
        if shadow:
            mask = Image.new('L', image.size, 0)
            ImageDraw.Draw(mask).rounded_rectangle(
                (left, top + 2 * factor, right, bottom + 2 * factor),
                radius=int(radius) * factor,
                fill=255,
            )
            blurred = mask.filter(ImageFilter.GaussianBlur(8 * factor))
            shade = Image.new('RGBA', image.size, (0, 0, 0, 0))
            shade.putalpha(blurred.point(lambda value: (value * 20) // 255))
            image.alpha_composite(shade)
        ImageDraw.Draw(image).rounded_rectangle(
            (left, top, right, bottom),
            radius=int(radius) * factor,
            fill=fill,
            outline=outline,
            width=factor,
        )
        resampling = getattr(Image, 'Resampling', Image)
        image = image.resize((width + pad * 2, height + pad * 2), resampling.LANCZOS)
        photo = ImageTk.PhotoImage(image, master=self.root)
        self._map_overlay_photos[key] = photo
        return photo

    def _draw_canvas_button(self, tag, box, label, *, icon=None, font_size=9, active=False, accent=False):
        x1, y1, x2, y2 = box
        radius = 7
        self._map_button_boxes[tag] = box
        hover = self._hover_map_button == tag
        if active or accent:
            fill = (29, 78, 216, 255) if hover else (37, 99, 235, 255)
            outline = '#1d4ed8'
            fg = '#ffffff'
        else:
            fill = (241, 245, 249, 255) if hover else (255, 255, 255, 255)
            outline = '#cbd5e1'
            fg = UI_COLORS['ink']
        button_image = self._rounded_overlay_image(
            x2 - x1, y2 - y1, fill=fill, radius=radius, outline=outline, shadow=not active,
        )
        self.canvas.create_image(
            x1 - (0 if active else 8), y1 - (0 if active else 8),
            anchor='nw', image=button_image, tags=('ui_map_button', tag, tag + '_bg')
        )
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        if icon is not None:
            self.canvas.create_image(cx - 14, cy, image=icon, tags=('ui_map_button', tag))
            self.canvas.create_text(
                cx + 12, cy, text=label, anchor='center', fill=fg,
                font=('TkDefaultFont', font_size, 'bold'), tags=('ui_map_button', tag),
            )
        else:
            self.canvas.create_text(
                cx, cy, text=label, anchor='center', fill=fg,
                font=('TkDefaultFont', font_size, 'bold' if active else 'normal'),
                tags=('ui_map_button', tag),
            )

    def _draw_map_overlays(self, width, height):
        c = self.canvas
        self._map_button_boxes = {}
        mode = self.interaction_mode.get()
        drawer_open = self.field_drawer.winfo_manager() == 'place'
        right_edge = width - (408.0 + 14.0 if drawer_open else 14.0)

        # Compact floating top-left toolbar: Tools + Mode switcher
        tx, ty = 14.0, 14.0
        self._draw_canvas_button(
            'map_layer_button', (tx, ty, tx + 78, ty + 34), '图层',
            icon=self._ui_images.get('layers'), font_size=9,
        )
        self._draw_canvas_button(
            'field_tools_button', (tx + 86, ty, tx + 172, ty + 34),
            '收起工具' if drawer_open else '地块工具', font_size=9, active=drawer_open,
        )
        # Mode segmented strip sharing the exact same state as the drawer checkbox
        mx, my = tx + 184, ty
        mode_specs = (
            ('mode_pan_button', '浏览', 'pan'),
            ('mode_add_button', '打点', 'add_point'),
            ('mode_edit_button', '调点', 'edit_point'),
            ('mode_del_button', '删点', 'delete_point'),
        )
        seg_w, seg_h, seg_pad = 48, 28, 4
        strip_w = seg_pad * 2 + seg_w * len(mode_specs) + 2 * (len(mode_specs) - 1)
        strip_img = self._rounded_overlay_image(
            strip_w, 34, fill=(255, 255, 255, 244), radius=8, outline='#cbd5e1', shadow=True,
        )
        c.create_image(mx - 8, my - 8, anchor='nw', image=strip_img, tags=('ui_map_card', 'mode_strip_bg'))
        cx = mx + seg_pad
        for tag, label, mkey in mode_specs:
            self._draw_canvas_button(
                tag, (cx, my + 3, cx + seg_w, my + 3 + seg_h), label,
                font_size=9, active=(mode == mkey),
            )
            cx += seg_w + 2

        # Compact hint chip directly under toolbar when editing mode is active
        hint_map = {
            'pan': 'World · 滚轮缩放，左键拖平移 · 双击边线可调角',
            'add_point': '打点模式：单击空白处添加边界点 · 拖动仍可平移 · Esc 退出',
            'edit_point': '调点模式：拖动任意 P 点调整位置 · Esc 退出',
            'delete_point': '删点模式：点击 P 点直接删除 · Esc 退出',
        }
        hint_txt = hint_map.get(mode, '')
        hint_w = min(max(290, len(hint_txt) * 11 + 20), max(240, right_edge - tx - 10))
        hy = ty + 42
        hint_bg = (239, 246, 255, 242) if mode != 'pan' else (255, 255, 255, 232)
        hint_outline = '#93c5fd' if mode != 'pan' else '#dbe3ee'
        hint_img = self._rounded_overlay_image(hint_w, 26, fill=hint_bg, radius=6, outline=hint_outline, shadow=False)
        c.create_image(tx, hy, anchor='nw', image=hint_img, tags=('ui_map_card', 'ui_map_card_bg', 'add_point_hint'))
        c.create_text(
            tx + 10, hy + 13, anchor='w', text=hint_txt,
            fill=UI_COLORS['accent'] if mode != 'pan' else UI_COLORS['ink_secondary'],
            font=('TkDefaultFont', 8, 'bold' if mode != 'pan' else 'normal'),
            tags=('ui_map_card', 'ui_map_card_text', 'add_point_hint'),
        )

        # Prominent amber banner whenever user is inspecting a historical experiment
        if self.loaded_experiment_path is not None:
            exp_name = (self.loaded_experiment or {}).get('field_name', '历史实验')
            gen = (self.loaded_experiment or {}).get('planner_generation', '?')
            btxt = f'正在查看历史实验：{exp_name}（代次 {gen}）'
            bw = min(340, max(210, right_edge - tx - 12))
            bx = max(tx + 8, right_edge - bw)
            by = 14.0
            bimg = self._rounded_overlay_image(bw, 34, fill=(255, 251, 235, 248), radius=8, outline='#f59e0b', shadow=True)
            c.create_image(bx - 8, by - 8, anchor='nw', image=bimg, tags=('ui_map_card', 'hist_banner'))
            c.create_text(
                bx + 10, by + 17, anchor='w', text=btxt,
                fill=UI_COLORS['warning'], font=('TkDefaultFont', 8, 'bold'),
                tags=('ui_map_card', 'hist_banner'),
            )
            self._draw_canvas_button(
                'return_draft_button', (bx + bw - 68, by + 4, bx + bw - 6, by + 30),
                '回当前', font_size=8,
            )

        # Compact bottom-left color semantics legend
        if self.show_map_legend.get() and height > 220:
            legend_items = (
                (UI_COLORS['lawn'], '可作业区'),
                (UI_COLORS['field_ok'] if (self.session.confirmed and self.confirmed_id) else UI_COLORS['field_border'], '地块边界'),
                (UI_COLORS['route_work'], '割草段'),
                (UI_COLORS['route_transit'], '转场段'),
                (UI_COLORS['start_marker'], '起点'),
                (UI_COLORS['end_marker'], '终点'),
                (UI_COLORS['field_error'], '问题段'),
            )
            lx, ly = 14.0, height - 38.0
            lw = len(legend_items) * 66 + 14
            if lw < right_edge - 340:
                limg = self._rounded_overlay_image(lw, 26, fill=(255, 255, 255, 232), radius=6, outline='#dbe3ee', shadow=False)
                c.create_image(lx, ly, anchor='nw', image=limg, tags=('ui_map_card', 'map_legend'))
                cursor = lx + 10
                for color, text in legend_items:
                    c.create_oval(cursor, ly + 9, cursor + 8, ly + 17, fill=color, outline='', tags=('ui_map_card', 'map_legend'))
                    c.create_text(cursor + 12, ly + 13, anchor='w', text=text,
                                  fill=UI_COLORS['ink_secondary'], font=('TkDefaultFont', 8),
                                  tags=('ui_map_card', 'map_legend'))
                    cursor += 66

        # Enhanced bottom-right viewport navigation bar with live zoom %, Fit Field, Locate, Zoom, Reset, Clear
        specs = (
            ('fit_field_button', '适应', 42),
            ('locate_button', '定位', 42),
            ('zoom_out_button', '−', 28),
            ('zoom_readout', f'{self.viewport.zoom_percent}%', 44),
            ('zoom_in_button', '＋', 28),
            ('reset_view_button', '复位', 42),
            ('clear_sel_button', '清选', 42),
        )
        btn_h, gap, pad = 28.0, 4.0, 6.0
        group_w = pad * 2 + sum(w for _, _, w in specs) + gap * (len(specs) - 1)
        group_h = btn_h + pad * 2
        group_x = right_edge - group_w
        group_y = height - group_h - 12.0
        group_image = self._rounded_overlay_image(
            group_w, group_h, fill=(255, 255, 255, 244), radius=8, outline='#cbd5e1', shadow=True
        )
        c.create_image(
            group_x - 8, group_y - 8, anchor='nw', image=group_image, tags=('ui_map_card', 'map_nav_panel')
        )
        cursor_x = group_x + pad
        for tag, label, bw in specs:
            if tag == 'zoom_readout':
                c.create_text(
                    cursor_x + bw / 2, group_y + pad + btn_h / 2,
                    text=label, anchor='center', fill=UI_COLORS['ink_secondary'],
                    font=('TkDefaultFont', 8, 'bold'), tags=('ui_map_card', 'zoom_readout'),
                )
            else:
                self._draw_canvas_button(
                    tag, (cursor_x, group_y + pad, cursor_x + bw, group_y + pad + btn_h),
                    label, font_size=8,
                )
            cursor_x += bw + gap

    def show_page(self, page):
        self._current_page = page
        for frame in (self.map_page, self.route_preview_page, self.parameter_page, self.history_page):
            frame.pack_forget()
        target = {
            'map': self.map_page,
            'route_preview': self.route_preview_page,
            'parameters': self.parameter_page,
            'history': self.history_page,
        }[page]
        target.pack(fill='both', expand=True)
        for key, button in self.nav_buttons.items():
            button.set_active(key == page)
        if page == 'map':
            self.draw_map()
        elif page == 'route_preview':
            self._update_route_context_banner()
            self._refresh_route_png_panel()
            self._render_vector_route_preview()
        elif page == 'parameters':
            self._refresh_parameter_view()
        elif page == 'history':
            self._refresh_log_view()
        self._update_header_badges()
        self._update_footer_telemetry()

    def toggle_field_drawer(self):
        if self.field_drawer.winfo_manager():
            self.close_param_draft_drawer()
            self.field_drawer.place_forget()
        else:
            self.layer_popup.place_forget()
            self.field_drawer.place(relx=1.0, y=0, relheight=1.0, anchor='ne')
        self.draw_map()

    @staticmethod
    def _is_descendant(widget, ancestor):
        current = widget
        while current is not None:
            if current == ancestor:
                return True
            current = getattr(current, 'master', None)
        return False

    def _on_root_click(self, event):
        if self.param_popup is None or not self.param_popup.winfo_manager():
            return
        widget = getattr(event, 'widget', None)
        if widget is None:
            self.close_param_draft_drawer()
            return
        if 'popdown' in str(widget).lower():
            return
        if self._is_descendant(widget, self.param_popup):
            return
        if self.param_draft_btn is not None and self._is_descendant(widget, self.param_draft_btn):
            return
        self.close_param_draft_drawer()

    def close_param_draft_drawer(self):
        if self.param_popup is not None and self.param_popup.winfo_manager():
            self.param_popup.place_forget()
            self._commit_parameter_draft(notify=True)

    def toggle_param_draft_drawer(self):
        if self.param_popup is None:
            return
        if self.param_popup.winfo_manager():
            self.close_param_draft_drawer()
            return
        self.field_drawer.update_idletasks()
        if self.param_draft_btn is not None:
            bx = self.param_draft_btn.winfo_rootx() - self.field_drawer.winfo_rootx()
            by = (
                self.param_draft_btn.winfo_rooty()
                - self.field_drawer.winfo_rooty()
                + self.param_draft_btn.winfo_height()
            )
            bw = max(240, self.param_draft_btn.winfo_width())
        else:
            bx, by, bw = 9, 380, 404
        avail_h = max(200, self.field_drawer.winfo_height() - by - 12)
        pop_h = min(310, avail_h)
        self.param_popup.place(x=bx, y=by + 2, width=bw, height=pop_h)
        self.param_popup.lift()

    def toggle_layer_popup(self):
        if self.layer_popup.winfo_manager():
            self.layer_popup.place_forget()
        else:
            self.layer_popup.place(x=14, y=54)
            self.layer_popup.lift()
        self.draw_map()

    def toggle_add_point_mode(self, _event=None):
        self.interaction_mode.set('pan' if self.interaction_mode.get() == 'add_point' else 'add_point')
        return 'break'

    def update_add_point_hint(self, *_args):
        if hasattr(self, 'canvas'):
            self.draw_map()

    def on_route_point_layer_toggle(self):
        if not self.show_route_points.get():
            self._selected_path_point = None
        self.draw_map()

    @staticmethod
    def _route_points(route):
        x_values, y_values = route.get('x', []), route.get('y', [])
        if x_values and len(x_values) == len(y_values):
            yaw_values = route.get('yaw', [])
            if len(yaw_values) == len(x_values):
                return [
                    (float(x), float(y), float(yaw))
                    for x, y, yaw in zip(x_values, y_values, yaw_values)
                ]
            return [(float(x), float(y)) for x, y in zip(x_values, y_values)]
        points = []
        for segment in route.get('segments', []):
            for point in segment.get('points', []):
                xy = (float(point[0]), float(point[1]))
                if not points or math.hypot(xy[0] - points[-1][0], xy[1] - points[-1][1]) > 1e-8:
                    points.append(xy)
        return points

    def _find_path_point_at(self, x, y, radius=11):
        if not self.show_route_points.get():
            return None
        nearest = None
        best_distance = radius * radius
        for point in self._visible_path_points:
            dx, dy = point['canvas'][0] - x, point['canvas'][1] - y
            distance = dx * dx + dy * dy
            if distance <= best_distance:
                nearest, best_distance = point, distance
        return nearest

    def _draw_path_point(self, route_name, source, route_id, index, point, xy):
        canvas_point = xy(point)
        key = (source, str(route_id), int(index))
        record = {
            'key': key, 'route_name': route_name, 'index': int(index),
            'world': (float(point[0]), float(point[1])), 'canvas': canvas_point,
            'yaw': float(point[2]) if len(point) > 2 and math.isfinite(float(point[2])) else None,
        }
        self._visible_path_points.append(record)
        selected = self._selected_path_point == key
        radius = 6 if selected else 1.8
        self.canvas.create_oval(
            canvas_point[0] - radius, canvas_point[1] - radius,
            canvas_point[0] + radius, canvas_point[1] + radius,
            fill='#754324' if not selected else '#f05a3f',
            outline='#402719' if not selected else '#641d17',
            width=1.2 if selected else 0.7,
            tags=('route_point_marker',),
        )

    def _draw_selected_path_point_info(self, width, height):
        if not self.show_route_points.get() or self._selected_path_point is None:
            return
        point = next(
            (item for item in self._visible_path_points if item['key'] == self._selected_path_point),
            None,
        )
        if point is None:
            self._selected_path_point = None
            return
        x, y = point['world']
        label = f"{point['route_name']}  ·  路径点 {point['index'] + 1}  ·  X: {x:.3f} m,  Y: {y:.3f} m"
        if point['yaw'] is not None:
            label += f"  ·  Yaw: {point['yaw']:.3f} rad"
        panel_w, panel_h = min(max(330, len(label) * 15), max(260, width - 40)), 42
        panel_x, panel_y = 20, max(12, height - panel_h - 18)
        image = self._rounded_overlay_image(
            panel_w, panel_h, fill=(255, 255, 255, 240), radius=8,
            outline='#d6dbe0', shadow=True,
        )
        self.canvas.create_image(
            panel_x - 8, panel_y - 8, anchor='nw', image=image,
            tags=('ui_map_card', 'selected_path_point_info'),
        )
        self.canvas.create_text(
            panel_x + 12, panel_y + panel_h / 2, anchor='w', text=label,
            fill=UI_COLORS['ink'], font=('TkDefaultFont', 9, 'bold'),
            tags=('ui_map_card', 'selected_path_point_info'),
        )

    def _build_param_draft_popup(self):
        self.param_popup = tk.Frame(
            self.field_drawer,
            bg='#f3f5f6',
            highlightbackground='#9aa5b1',
            highlightthickness=1,
        )
        canvas = tk.Canvas(
            self.param_popup, highlightthickness=0, bd=0, background='#f3f5f6'
        )
        scrollbar = ttk.Scrollbar(self.param_popup, orient='vertical', command=canvas.yview)
        scrollbar.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        canvas.configure(yscrollcommand=scrollbar.set)
        self.param_popup_canvas = canvas

        form = tk.Frame(canvas, bg='#f3f5f6', padx=7, pady=6)
        window = canvas.create_window(0, 0, window=form, anchor='nw')
        form.bind('<Configure>', lambda _e: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>', lambda e: canvas.itemconfigure(window, width=e.width))
        self._bind_vertical_wheel(canvas, canvas)
        self._bind_vertical_wheel(form, canvas)

        self.param_drawer_widgets = {}
        row = 0
        group = None
        for name, spec in self._draft_drawer_parameter_items():
            if spec['group'] != group:
                group = spec['group']
                grp_lbl = tk.Label(
                    form,
                    text=group,
                    bg='#f3f5f6',
                    fg=UI_COLORS['ink'],
                    font=('TkDefaultFont', 9, 'bold'),
                    anchor='w',
                )
                grp_lbl.grid(row=row, column=0, columnspan=2, sticky='w', pady=(6, 2))
                self._bind_vertical_wheel(grp_lbl, canvas)
                row += 1

            var, choices = self._parameter_ui_var(name)
            lbl = tk.Label(
                form,
                text=spec['label'],
                bg='#f3f5f6',
                fg=UI_COLORS['ink'],
                font=('TkDefaultFont', 9),
                wraplength=150,
                justify='left',
                anchor='w',
            )
            lbl.grid(row=row, column=0, sticky='w', padx=(0, 6))
            self._bind_vertical_wheel(lbl, canvas)

            if choices:
                widget = ttk.Combobox(
                    form,
                    textvariable=var,
                    values=choices,
                    width=18,
                    state='readonly',
                    font=('TkDefaultFont', 9),
                )
                if name == 'planning_mode':
                    widget.bind(
                        '<<ComboboxSelected>>',
                        lambda _e: self._on_drawer_param_commit(reset_unsupported=True),
                        add='+',
                    )
                else:
                    widget.bind(
                        '<<ComboboxSelected>>',
                        lambda _e: self._on_drawer_param_commit(),
                        add='+',
                    )
            else:
                widget = ttk.Entry(form, textvariable=var, width=20, font=('TkDefaultFont', 9))
                widget.bind('<FocusOut>', lambda _e: self._on_drawer_param_commit(), add='+')
                widget.bind('<Return>', lambda _e: self._on_drawer_param_commit(), add='+')
            widget.grid(row=row, column=1, sticky='ew')
            self._bind_vertical_wheel(widget, canvas)
            self.param_drawer_widgets[name] = widget

            self._parameter_tooltip(widget, name)
            self._parameter_tooltip(lbl, name)
            row += 1

        form.columnconfigure(1, weight=1)

    def _on_drawer_param_commit(self, reset_unsupported=False):
        if reset_unsupported:
            self.update_parameter_states(reset_unsupported=True)
        self._commit_parameter_draft(notify=True)

    def _resize_field_drawer_content(self, _event=None):
        # Fill spare height with the history list; retain scrolling on short windows.
        width = max(1, self._drawer_canvas.winfo_width())
        height = max(self._drawer_canvas.winfo_height(), self.field_tab.winfo_reqheight())
        self._drawer_canvas.itemconfigure(self._drawer_window, width=width, height=height)
        self._drawer_canvas.configure(scrollregion=self._drawer_canvas.bbox('all'))

    def build_field_tab(self):
        f = self.field_tab

        def section_box(title):
            box = tk.Frame(f, bg=UI_COLORS['surface_alt'],
                           highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=8, pady=7)
            box.pack(fill='x', pady=(0, 7))
            tk.Label(box, text=title, bg=UI_COLORS['surface_alt'], fg=UI_COLORS['ink'],
                     font=('TkDefaultFont', 9, 'bold'), anchor='w').pack(anchor='w', pady=(0, 4))
            return box

        # ── Section 1: Boundary Point Entry & List ─────────────────────
        pt_box = section_box('边界点位（world 坐标系，单位 m，按顺序闭合）')
        row = tk.Frame(pt_box, bg=UI_COLORS['surface_alt'])
        row.pack(fill='x')
        self.xy_vars = [tk.StringVar(value='0.0'), tk.StringVar(value='0.0')]
        for label, var in zip(('X', 'Y'), self.xy_vars):
            tk.Label(row, text=f'{label}(m)', bg=UI_COLORS['surface_alt'], fg=UI_COLORS['ink_secondary'],
                     font=('TkDefaultFont', 8, 'bold')).pack(side='left')
            ttk.Entry(row, textvariable=var, width=8).pack(side='left', padx=(3, 6))
        ttk.Button(row, text='添加点', style='Primary.TButton',
                   command=self.add_manual_point).pack(side='left', padx=(0, 3))
        ttk.Button(row, text='更新选中', style='Compact.TButton',
                   command=self.update_selected_point).pack(side='left')

        mode_row = tk.Frame(pt_box, bg=UI_COLORS['surface_alt'])
        mode_row.pack(fill='x', pady=(5, 3))
        tk.Checkbutton(
            mode_row, text='地图单击添加边界点', variable=self.add_point_mode,
            bg=UI_COLORS['surface_alt'], activebackground=UI_COLORS['surface_alt'],
            selectcolor=UI_COLORS['surface'], fg=UI_COLORS['ink'], font=('TkDefaultFont', 9),
        ).pack(side='left')
        tk.Label(mode_row, text='（拖动仍可平移，Esc 退出）', bg=UI_COLORS['surface_alt'],
                 fg=UI_COLORS['muted'], font=('TkDefaultFont', 8)).pack(side='left', padx=(4, 0))

        point_wrap = tk.Frame(pt_box, bg=UI_COLORS['surface'])
        point_wrap.pack(fill='x', pady=(2, 4))
        point_scroll = ttk.Scrollbar(point_wrap, orient='vertical')
        point_scroll.pack(side='right', fill='y')
        self.point_list = tk.Listbox(
            point_wrap, height=5, bg=UI_COLORS['surface'], fg=UI_COLORS['ink'],
            selectbackground='#dbeafe', selectforeground='#1e3a8a',
            highlightbackground=UI_COLORS['border'], highlightthickness=1, bd=0,
            font=('TkFixedFont', 9), exportselection=False, yscrollcommand=point_scroll.set,
        )
        self.point_list.pack(side='left', fill='x', expand=True)
        point_scroll.configure(command=self.point_list.yview)
        self.point_list.bind('<<ListboxSelect>>', self._on_point_list_select)
        self.point_list.bind('<Double-1>', self._on_point_list_locate)

        # Compact point edit actions
        edit_row = tk.Frame(pt_box, bg=UI_COLORS['surface_alt'])
        edit_row.pack(fill='x', pady=(0, 3))
        for col, (text, cmd, style_name) in enumerate((
            ('撤销', self.undo, 'Compact.TButton'),
            ('重做', self.redo, 'Compact.TButton'),
            ('边中插点', self.insert_edge_midpoint, 'Compact.TButton'),
            ('删除选中', self.delete_selected_point, 'Danger.TButton'),
            ('清空', self.reset, 'Danger.TButton'),
        )):
            edit_row.columnconfigure(col, weight=1)
            ttk.Button(edit_row, text=text, style=style_name, command=cmd).grid(
                row=0, column=col, sticky='ew', padx=(0 if col == 0 else 3, 0)
            )

        # ── Section 2: Current Field Identity & Persistence ────────────
        id_box = section_box('当前地块与文件')
        self.name = tk.StringVar(value=self.identity['field_name'])
        name_row = tk.Frame(id_box, bg=UI_COLORS['surface_alt'])
        name_row.pack(fill='x', pady=(0, 4))
        tk.Label(name_row, text='地块名', bg=UI_COLORS['surface_alt'], fg=UI_COLORS['ink_secondary'],
                 font=('TkDefaultFont', 8, 'bold')).pack(side='left')
        ttk.Entry(name_row, textvariable=self.name, width=16).pack(side='left', fill='x', expand=True, padx=(5, 4))
        ttk.Button(name_row, text='保存版本', style='Success.TButton',
                   command=self.save_field).pack(side='left')

        file_row = tk.Frame(id_box, bg=UI_COLORS['surface_alt'])
        file_row.pack(fill='x')
        for col, (text, cmd, weight) in enumerate((
            ('导入坐标预览', self.import_coordinates, 14),
            ('加载地块', self.load_field, 12),
            ('恢复草稿', self.restore_draft, 12),
        )):
            file_row.columnconfigure(col, weight=weight)
            ttk.Button(file_row, text=text, style='Compact.TButton', command=cmd).grid(
                row=0, column=col, sticky='ew', padx=(0 if col == 0 else 3, 0)
            )

        # ── Section 3: Guided Planning Workflow ────────────────────────
        wf = section_box('规划流程：1 检查多边形 → 2 确认参数 → 3 生成候选')
        self._wf_state_var = tk.StringVar(value='当前：待输入至少 3 个有序边界点')
        self._wf_state_lbl = tk.Label(
            wf, textvariable=self._wf_state_var, bg=UI_COLORS['surface_alt'],
            fg=UI_COLORS['muted'], font=('TkDefaultFont', 8), anchor='w', wraplength=352, justify='left',
        )
        self._wf_state_lbl.pack(fill='x', pady=(0, 4))

        ttk.Button(wf, text='1  检查多边形', style='TButton', command=self.preview).pack(fill='x', pady=(0, 3))
        self.param_draft_btn = ttk.Button(
            wf, text='2  参数草稿（快捷调整）', style='TButton', command=self.toggle_param_draft_drawer
        )
        self.param_draft_btn.pack(fill='x', pady=(0, 3))
        self.plan_btn = ttk.Button(wf, text='3  生成候选路线', style='Primary.TButton', command=self.plan)
        self.plan_btn.pack(fill='x', pady=(0, 3))
        plan_ctrl = tk.Frame(wf, bg=UI_COLORS['surface_alt'])
        plan_ctrl.pack(fill='x')
        plan_ctrl.columnconfigure(0, weight=1)
        plan_ctrl.columnconfigure(1, weight=1)
        self.cancel_plan_btn = ttk.Button(
            plan_ctrl, text='取消本次规划', style='Danger.TButton', command=self.cancel_plan, state='disabled'
        )
        self.cancel_plan_btn.grid(row=0, column=0, sticky='ew', padx=(0, 2))
        self.view_candidates_btn = ttk.Button(
            plan_ctrl, text='查看本次候选', style='Success.TButton',
            command=lambda: self.show_page('route_preview'), state='disabled',
        )
        self.view_candidates_btn.grid(row=0, column=1, sticky='ew', padx=(2, 0))

        self.preview_text = tk.StringVar(value='等待至少三个有序边界点。')
        tk.Label(
            wf, textvariable=self.preview_text, bg=UI_COLORS['surface_alt'],
            fg=UI_COLORS['ink_secondary'], font=('TkDefaultFont', 8),
            wraplength=352, justify='left', anchor='w',
        ).pack(fill='x', pady=(5, 0))

        self._plan_gate_reason = tk.StringVar(value='')
        tk.Label(
            wf, textvariable=self._plan_gate_reason, bg=UI_COLORS['surface_alt'],
            fg=UI_COLORS['warning'], font=('TkDefaultFont', 8),
            wraplength=352, justify='left', anchor='w',
        ).pack(fill='x', pady=(2, 0))

        # Progress bar packed only while active; indeterminate when worker sends no real percentage.
        self._progress_frame = tk.Frame(wf, bg=UI_COLORS['surface_alt'])
        self.progress_bar = ttk.Progressbar(
            self._progress_frame, mode='indeterminate', maximum=100, variable=self.progress_value
        )
        self.progress_bar.pack(fill='x', pady=(4, 2))
        tk.Label(
            self._progress_frame, textvariable=self.progress_stage_text,
            bg=UI_COLORS['surface_alt'], fg=UI_COLORS['accent'],
            font=('TkDefaultFont', 8, 'bold'), wraplength=352, anchor='w', justify='left',
        ).pack(fill='x')

        # ── Section 4: Saved Field Versions (Boundary Only) ────────────
        lib_box = tk.Frame(f, bg=UI_COLORS['surface_alt'],
                           highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=8, pady=7)
        lib_box.pack(fill='both', expand=True)
        lib_head = tk.Frame(lib_box, bg=UI_COLORS['surface_alt'])
        lib_head.pack(fill='x', pady=(0, 4))
        tk.Label(lib_head, text='已保存地块（仅加载边界）', bg=UI_COLORS['surface_alt'],
                 fg=UI_COLORS['ink'], font=('TkDefaultFont', 9, 'bold')).pack(side='left')
        ttk.Button(lib_head, text='刷新', style='Compact.TButton',
                   command=self.refresh_library).pack(side='right')
        lib_wrap = tk.Frame(lib_box, bg=UI_COLORS['surface'])
        lib_wrap.pack(fill='both', expand=True)
        lib_scroll = ttk.Scrollbar(lib_wrap, orient='vertical')
        lib_scroll.pack(side='right', fill='y')
        self.library = ttk.Treeview(
            lib_wrap, columns=('name', 'rev'), show='headings', height=5, yscrollcommand=lib_scroll.set,
        )
        self.library.heading('name', text='地块名称')
        self.library.heading('rev', text='版本')
        self.library.column('name', width=250)
        self.library.column('rev', width=65, anchor='center')
        self.library.pack(side='left', fill='both', expand=True)
        lib_scroll.configure(command=self.library.yview)
        self.library.bind('<Double-1>', lambda _e: self.load_selected_history())
        ttk.Button(lib_box, text='加载选中地块版本', style='Compact.TButton',
                   command=self.load_selected_history).pack(fill='x', pady=(4, 0))

        self._build_param_draft_popup()
        for child in f.winfo_children():
            self._bind_vertical_wheel(child, self._drawer_canvas)

    def build_parameter_tab(self):
        f = self.param_tab

        # Sticky top toolbar: View-mode tabs (Draft vs Frozen Run Snapshot vs History vs Diff) + Search
        toolbar = tk.Frame(f, bg=UI_COLORS['surface'],
                           highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=12, pady=8)
        toolbar.pack(fill='x', pady=(0, 8))

        mode_row = tk.Frame(toolbar, bg=UI_COLORS['surface'])
        mode_row.pack(fill='x')
        tk.Label(mode_row, text='参数视图：', bg=UI_COLORS['surface'], fg=UI_COLORS['muted'],
                 font=('TkDefaultFont', 9)).pack(side='left', padx=(0, 6))
        self._param_mode_buttons = {}
        for mkey, mlabel in (
            ('draft', '当前草稿（可编辑）'),
            ('current_run', '本次规划快照'),
            ('history', '历史实验快照'),
            ('diff', '参数差异对比'),
        ):
            btn = ttk.Button(
                mode_row, text=mlabel,
                style='ActiveTab.TButton' if mkey == 'draft' else 'Compact.TButton',
                command=lambda k=mkey: self._set_param_view_mode(k),
            )
            btn.pack(side='left', padx=(0, 4))
            self._param_mode_buttons[mkey] = btn

        filter_row = tk.Frame(toolbar, bg=UI_COLORS['surface'])
        filter_row.pack(fill='x', pady=(7, 0))
        tk.Label(filter_row, text='筛选：', bg=UI_COLORS['surface'], fg=UI_COLORS['muted'],
                 font=('TkDefaultFont', 8)).pack(side='left', padx=(0, 4))
        self._param_filter_buttons = {}
        for fkey, flabel in (('all', '全部'), ('active', '可编辑'), ('readonly', '只读'), ('planned', '后续接入')):
            fb = ttk.Button(
                filter_row, text=flabel,
                style='ActiveTab.TButton' if fkey == 'all' else 'Compact.TButton',
                command=lambda k=fkey: (self._param_filter_var.set(k), self._refresh_parameter_view()),
            )
            fb.pack(side='left', padx=(0, 3))
            self._param_filter_buttons[fkey] = fb

        tk.Label(filter_row, text='搜索：', bg=UI_COLORS['surface'], fg=UI_COLORS['muted'],
                 font=('TkDefaultFont', 8)).pack(side='left', padx=(12, 4))
        search_entry = ttk.Entry(filter_row, textvariable=self._param_search_var, width=22)
        search_entry.pack(side='left')
        ttk.Button(
            filter_row, text='清除', style='Compact.TButton',
            command=lambda: (self._param_search_var.set(''), self._refresh_parameter_view()),
        ).pack(side='left', padx=(4, 0))
        self._param_search_var.trace_add('write', lambda *_a: self._refresh_parameter_view())

        # Context banner distinguishing editable draft vs frozen snapshot
        self._param_banner = tk.Frame(
            f, bg=UI_COLORS['accent_soft'],
            highlightbackground='#bfdbfe', highlightthickness=1, padx=12, pady=6,
        )
        self._param_banner.pack(fill='x', pady=(0, 8))
        self._param_banner_text = tk.StringVar(
            value='正在编辑当前草稿参数；修改后需点击“保存并应用草稿”或重新规划，不会改变历史实验快照。'
        )
        self._param_banner_lbl = tk.Label(
            self._param_banner, textvariable=self._param_banner_text,
            bg=UI_COLORS['accent_soft'], fg=UI_COLORS['accent'], font=('TkDefaultFont', 8, 'bold'), anchor='w',
        )
        self._param_banner_lbl.pack(fill='x')

        # Main scrollable body for grouped editable cards
        self._param_scroll_host = tk.Frame(f, bg=UI_COLORS['bg'])
        self._param_scroll_host.pack(fill='both', expand=True)
        canvas = tk.Canvas(self._param_scroll_host, highlightthickness=0, bd=0, background=UI_COLORS['bg'])
        scrollbar = ttk.Scrollbar(self._param_scroll_host, orient='vertical', command=canvas.yview)
        scrollbar.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        canvas.configure(yscrollcommand=scrollbar.set)
        self._param_canvas = canvas
        self._param_form = tk.Frame(canvas, bg=UI_COLORS['bg'])
        window = canvas.create_window(0, 0, window=self._param_form, anchor='nw')
        self._param_form.bind('<Configure>', lambda _e: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>', lambda e: canvas.itemconfigure(window, width=e.width))
        self._bind_vertical_wheel(canvas, canvas)
        self._bind_vertical_wheel(self._param_form, canvas)

        # Read-only Snapshot / Diff Treeview (shown in current_run, history, diff modes)
        self._param_table_host = tk.Frame(
            f, bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=8, pady=8,
        )
        pt_scroll = ttk.Scrollbar(self._param_table_host, orient='vertical')
        pt_scroll.pack(side='right', fill='y')
        self._param_snapshot_tree = ttk.Treeview(
            self._param_table_host,
            columns=('group', 'label', 'col_a', 'col_b', 'unit', 'status'),
            show='headings', yscrollcommand=pt_scroll.set,
        )
        for col, title, width, anchor in (
            ('group', '分组', 120, 'w'),
            ('label', '参数名称', 200, 'w'),
            ('col_a', '参数值 / 草稿值', 170, 'w'),
            ('col_b', '对比值 / 说明', 190, 'w'),
            ('unit', '单位', 70, 'center'),
            ('status', '状态', 90, 'center'),
        ):
            self._param_snapshot_tree.heading(col, text=title)
            self._param_snapshot_tree.column(col, width=width, anchor=anchor)
        self._param_snapshot_tree.pack(side='left', fill='both', expand=True)
        pt_scroll.configure(command=self._param_snapshot_tree.yview)
        self._param_snapshot_tree.tag_configure('changed', background='#fffbeb', foreground='#92400e')
        self._param_snapshot_tree.tag_configure('readonly', foreground='#64748b')

        self.param_widgets = {}
        self._param_cards = []
        self._param_rows = []
        self.suspend_parameter_trace = True

        group_order = []
        grouped = {}
        for name, spec in self._system_config_parameter_items():
            grp = spec['group']
            if grp not in grouped:
                group_order.append(grp)
                grouped[grp] = []
            grouped[grp].append((name, spec))

        group_descs = {
            '高级设置': '控制插值精度、评价栅格、闭合容差与单次规划预算（关键参数请谨慎调整）。',
            '车辆标定（只读）': '来源于实车底盘标定配置，本工作台仅展示不修改。',
            '后续接入': '预留参数字段；当前规划引擎尚未接入，修改不会影响本次路线结果。',
        }

        for card_row, grp in enumerate(group_order):
            items = grouped[grp]
            is_planned = all(spec['status'] == 'planned' for _, spec in items)
            is_readonly = all(spec['status'] == 'readonly' for _, spec in items)
            card_bg = '#f8fafc' if (is_planned or is_readonly) else UI_COLORS['surface']
            card_border = UI_COLORS['border'] if not is_readonly else '#cbd5e1'
            card = tk.Frame(
                self._param_form, bg=card_bg,
                highlightbackground=card_border, highlightthickness=1, padx=14, pady=10,
            )
            card.grid(row=card_row, column=0, sticky='ew', pady=(0, 8))
            card.columnconfigure(0, weight=1)

            head = tk.Frame(card, bg=card_bg)
            head.grid(row=0, column=0, sticky='ew')
            tag_text = '预留字段' if is_planned else ('只读标定' if is_readonly else '可调参数')
            tag_fg = UI_COLORS['muted'] if (is_planned or is_readonly) else UI_COLORS['accent']
            tag_bg = '#eef2f7' if (is_planned or is_readonly) else UI_COLORS['accent_soft']
            tk.Label(head, text=grp, bg=card_bg, fg=UI_COLORS['ink'],
                     font=('TkDefaultFont', 10, 'bold')).pack(side='left')
            tk.Label(head, text=f' {tag_text} · {len(items)} 项 ', bg=tag_bg, fg=tag_fg,
                     font=('TkDefaultFont', 8, 'bold'), padx=4, pady=1).pack(side='left', padx=(8, 0))
            if grp in group_descs:
                tk.Label(head, text=group_descs[grp], bg=card_bg, fg=UI_COLORS['muted'],
                         font=('TkDefaultFont', 8)).pack(side='left', padx=(10, 0))

            body = tk.Frame(card, bg=card_bg)
            body.grid(row=2, column=0, sticky='ew', pady=(6, 0))
            for col in range(2):
                body.columnconfigure(col, weight=1, uniform=f'pcol_{card_row}')

            if is_planned:
                toggle_btn = ttk.Button(
                    head, text='展开参数' if not self._planned_group_expanded.get() else '折叠参数',
                    style='Compact.TButton',
                )
                toggle_btn.pack(side='right')
                def _make_toggle(b=body, btn=toggle_btn):
                    def _toggle():
                        new_val = not self._planned_group_expanded.get()
                        self._planned_group_expanded.set(new_val)
                        if new_val:
                            b.grid(row=2, column=0, sticky='ew', pady=(6, 0))
                            btn.configure(text='折叠参数')
                        else:
                            b.grid_remove()
                            btn.configure(text='展开参数')
                        canvas.configure(scrollregion=canvas.bbox('all'))
                    return _toggle
                toggle_btn.configure(command=_make_toggle())
                if not self._planned_group_expanded.get():
                    body.grid_remove()

            tk.Frame(card, bg=UI_COLORS['border'], height=1).grid(row=1, column=0, sticky='ew', pady=(6, 0))

            card_item_meta = []
            for item_index, (name, spec) in enumerate(items):
                col = item_index % 2
                frow = item_index // 2
                cell = tk.Frame(body, bg=card_bg, pady=4, padx=(0 if col == 0 else 16))
                cell.grid(row=frow, column=col, sticky='w')
                # Fixed bounded label + input width so maximized monitors never overstretch inputs!
                lbl_prefix = '⚠ ' if name in ('planning_timeout_s', 'closure_position_tolerance_m', 'closure_heading_tolerance_rad') else ''
                label = tk.Label(
                    cell, text=f"{lbl_prefix}{spec['label']}", bg=card_bg,
                    fg=UI_COLORS['muted'] if spec['status'] != 'active' else UI_COLORS['ink'],
                    font=('TkDefaultFont', 9, 'normal' if spec['status'] != 'active' else 'bold'),
                    width=22, anchor='w', justify='left',
                )
                label.grid(row=0, column=0, sticky='w', padx=(0, 6))
                var, choices = self._parameter_ui_var(name)
                widget = (
                    ttk.Combobox(cell, textvariable=var, values=choices, width=16, state='readonly')
                    if choices
                    else ttk.Entry(cell, textvariable=var, width=18)
                )
                widget.grid(row=0, column=1, sticky='w')
                unit_txt = spec.get('unit') or ''
                tk.Label(cell, text=unit_txt, bg=card_bg, fg=UI_COLORS['muted'],
                         font=('TkDefaultFont', 8), width=7, anchor='w').grid(row=0, column=2, sticky='w', padx=(5, 0))
                self.param_widgets[name] = widget
                if name == 'planning_mode':
                    widget.bind(
                        '<<ComboboxSelected>>',
                        lambda _e: self.update_parameter_states(reset_unsupported=True),
                    )
                self._parameter_tooltip(widget, name)
                self._parameter_tooltip(label, name)
                self._bind_vertical_wheel(cell, canvas)
                self._bind_vertical_wheel(widget, canvas)
                card_item_meta.append((name, spec, cell))
            self._param_cards.append((card, body, is_planned, card_item_meta))
            self._param_rows.extend(card_item_meta)
        self._param_form.columnconfigure(0, weight=1)

        # Sticky bottom action bar
        tk.Frame(f, bg=UI_COLORS['border'], height=1).pack(fill='x', pady=(6, 0))
        action_bar = tk.Frame(f, bg=UI_COLORS['surface'], padx=12, pady=8)
        action_bar.pack(fill='x')
        self.param_hint = tk.StringVar(value='● 参数草稿已同步。')
        self._param_dirty_lbl = tk.Label(
            action_bar, textvariable=self.param_hint, bg=UI_COLORS['surface'],
            fg=UI_COLORS['field_ok'], font=('TkDefaultFont', 9, 'bold'), anchor='w',
        )
        self._param_dirty_lbl.pack(side='left', fill='x', expand=True)
        ttk.Button(
            action_bar, text='与上次实验比较', style='TButton',
            command=lambda: self._set_param_view_mode('diff'),
        ).pack(side='left', padx=(0, 6))
        ttk.Button(
            action_bar, text='恢复默认值', style='Danger.TButton',
            command=self._reset_parameters_to_defaults,
        ).pack(side='left', padx=(0, 6))
        ttk.Button(
            action_bar, text='保存并应用草稿', style='Primary.TButton',
            command=self.apply_parameters,
        ).pack(side='left')

        self.update_parameter_states()
        self.suspend_parameter_trace = False

    def _set_param_view_mode(self, mode):
        self._param_view_mode = mode
        for key, btn in self._param_mode_buttons.items():
            btn.configure(style='ActiveTab.TButton' if key == mode else 'Compact.TButton')
        self._refresh_parameter_view()

    def _refresh_parameter_view(self):
        if not hasattr(self, '_param_scroll_host'):
            return
        mode = self._param_view_mode
        flt = self._param_filter_var.get()
        query = self._param_search_var.get().strip().lower()
        for key, btn in self._param_filter_buttons.items():
            btn.configure(style='ActiveTab.TButton' if key == flt else 'Compact.TButton')

        if mode == 'draft':
            self._param_table_host.pack_forget()
            self._param_scroll_host.pack(fill='both', expand=True, before=self._param_dirty_lbl.master)
            self._param_banner.configure(bg=UI_COLORS['accent_soft'], highlightbackground='#bfdbfe')
            self._param_banner_lbl.configure(bg=UI_COLORS['accent_soft'], fg=UI_COLORS['accent'])
            if self._params_outdated_routes:
                self._param_banner_text.set('⚠ 当前草稿参数与已生成路线不一致；请重新规划以获取匹配结果。')
            else:
                self._param_banner_text.set('当前为草稿编辑模式：调整参数后自动保存到草稿，不会改变历史实验快照。')
            for card, body, is_planned, items in self._param_cards:
                visible = 0
                for name, spec, cell in items:
                    match_status = flt == 'all' or spec['status'] == flt
                    haystack = f"{name} {spec.get('label','')} {spec.get('description','')} {spec.get('unit','')}".lower()
                    match_query = not query or query in haystack
                    if match_status and match_query:
                        cell.grid()
                        visible += 1
                    else:
                        cell.grid_remove()
                if visible:
                    card.grid()
                    if is_planned and (query or flt == 'planned' or self._planned_group_expanded.get()):
                        body.grid(row=2, column=0, sticky='ew', pady=(6, 0))
                    elif is_planned:
                        body.grid_remove()
                else:
                    card.grid_remove()
            self._param_canvas.configure(scrollregion=self._param_canvas.bbox('all'))
            return

        # Snapshot or Diff table modes
        self._param_scroll_host.pack_forget()
        self._param_table_host.pack(fill='both', expand=True, before=self._param_dirty_lbl.master)
        tree = self._param_snapshot_tree
        tree.delete(*tree.get_children())

        if mode == 'current_run':
            snap = self._last_run_params or (self.result_task or {}).get('planning_parameters')
            if not snap:
                self._param_banner_text.set('尚无本次规划参数快照；完成一次规划后可在此核验当时冻结的参数。')
                return
            self._param_banner.configure(bg=UI_COLORS['success_soft'], highlightbackground='#a7f3d0')
            self._param_banner_lbl.configure(bg=UI_COLORS['success_soft'], fg=UI_COLORS['field_ok'])
            self._param_banner_text.set('只读快照：以下为最近一次规划任务实际冻结的参数，修改草稿不会改变此视图。')
            tree.heading('col_a', text='本次运行值（冻结）')
            tree.heading('col_b', text='当前草稿值')
            for name, spec in PARAMETERS.items():
                if flt != 'all' and spec['status'] != flt:
                    continue
                if query and query not in f"{name} {spec.get('label','')} {spec.get('description','')}".lower():
                    continue
                val_a = snap.get(name, '-')
                val_b = self.parameters.get(name, '-')
                changed = val_a != val_b
                tag = ('changed',) if changed else (('readonly',) if spec['status'] != 'active' else ())
                tree.insert('', 'end', values=(
                    spec['group'], spec['label'], str(val_a), str(val_b),
                    spec.get('unit', ''), '与草稿不同' if changed else '一致',
                ), tags=tag)
        elif mode == 'history':
            if not self.loaded_experiment:
                self._param_banner_text.set('尚未加载历史实验；请在“路径预览管理”页双击加载一条历史实验。')
                return
            snap = self.loaded_experiment.get('planning_parameters', {})
            self._param_banner.configure(bg=UI_COLORS['warning_soft'], highlightbackground=UI_COLORS['warning_border'])
            self._param_banner_lbl.configure(bg=UI_COLORS['warning_soft'], fg=UI_COLORS['warning'])
            exp_name = self.loaded_experiment.get('field_name', '历史实验')
            gen = self.loaded_experiment.get('planner_generation', '?')
            self._param_banner_text.set(f'历史实验参数快照：{exp_name}（代次 {gen}）· 只读，仅用于追溯解释该次结果。')
            tree.heading('col_a', text='历史实验值（冻结）')
            tree.heading('col_b', text='当前草稿值')
            for name, spec in PARAMETERS.items():
                if flt != 'all' and spec['status'] != flt:
                    continue
                if query and query not in f"{name} {spec.get('label','')} {spec.get('description','')}".lower():
                    continue
                val_a = snap.get(name, '-')
                val_b = self.parameters.get(name, '-')
                changed = val_a != val_b
                tag = ('changed',) if changed else (('readonly',) if spec['status'] != 'active' else ())
                tree.insert('', 'end', values=(
                    spec['group'], spec['label'], str(val_a), str(val_b),
                    spec.get('unit', ''), '与草稿不同' if changed else '一致',
                ), tags=tag)
        else:  # diff
            base_label = '本次规划快照' if self._last_run_params else ('历史实验' if self.loaded_experiment else '')
            base = self._last_run_params or (self.loaded_experiment or {}).get('planning_parameters')
            if not base:
                self._param_banner_text.set('暂无可对比的规划或历史快照；完成一次规划或加载历史实验后可自动比较差异。')
                return
            tree.heading('col_a', text=f'{base_label}值')
            tree.heading('col_b', text='当前草稿值')
            diffs = 0
            for name, spec in PARAMETERS.items():
                val_a = base.get(name)
                val_b = self.parameters.get(name)
                if val_a == val_b:
                    continue
                diffs += 1
                tree.insert('', 'end', values=(
                    spec['group'], spec['label'], str(val_a), str(val_b),
                    spec.get('unit', ''), '已修改',
                ), tags=('changed',))
            self._param_banner.configure(
                bg=UI_COLORS['warning_soft'] if diffs else UI_COLORS['success_soft'],
                highlightbackground=UI_COLORS['warning_border'] if diffs else '#a7f3d0',
            )
            self._param_banner_lbl.configure(
                bg=UI_COLORS['warning_soft'] if diffs else UI_COLORS['success_soft'],
                fg=UI_COLORS['warning'] if diffs else UI_COLORS['field_ok'],
            )
            self._param_banner_text.set(
                f'当前草稿与{base_label}共有 {diffs} 项参数差异。' if diffs else f'当前草稿与{base_label}完全一致。'
            )

    def _reset_parameters_to_defaults(self):
        if not messagebox.askyesno('恢复默认参数', '确认将所有可编辑参数恢复为默认值？（不影响历史实验快照）', parent=self.root):
            return
        self.suspend_parameter_trace = True
        try:
            default_vals = defaults()
            default_vals['planning_mode'] = 'row_sweep'
            for name, var in self.param_vars.items():
                if PARAMETERS[name]['status'] == 'active':
                    val = default_vals[name]
                    var.set(json.dumps(val, ensure_ascii=False) if isinstance(val, (list, dict, bool)) else str(val))
        finally:
            self.suspend_parameter_trace = False
        self.apply_parameters()
        self.status.set('可编辑参数已恢复默认值并保存到草稿。')

    def build_result_tab(self):
        f = self.result_tab

        # Top attribution banner: ALWAYS shows which field/version/experiment owns the displayed candidates.
        self._route_ctx_banner = tk.Frame(
            f, bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=10, pady=6,
        )
        self._route_ctx_banner.pack(fill='x', pady=(0, 6))
        self._route_ctx_var = tk.StringVar(value='暂无候选路线 · 在“地图作业规划”页检查多边形后生成，或从右侧加载历史实验')
        self._route_ctx_lbl = tk.Label(
            self._route_ctx_banner, textvariable=self._route_ctx_var,
            bg=UI_COLORS['surface'], fg=UI_COLORS['ink_secondary'],
            font=('TkDefaultFont', 9, 'bold'), anchor='w',
        )
        self._route_ctx_lbl.pack(side='left', fill='x', expand=True)
        ttk.Button(
            self._route_ctx_banner, text='查看本次参数快照', style='Compact.TButton',
            command=self._open_route_params_snapshot,
        ).pack(side='left', padx=(6, 0))
        ttk.Button(
            self._route_ctx_banner, text='与草稿对比', style='Compact.TButton',
            command=lambda: (self._set_param_view_mode('diff'), self.show_page('parameters')),
        ).pack(side='left', padx=(4, 0))

        # Three adjustable areas: route table (top), preview (bottom-left), summary/actions/history (bottom-right)
        self.route_result_split = tk.PanedWindow(
            f, orient='vertical', sashwidth=6, sashpad=1, sashrelief='flat',
            bg=UI_COLORS['border'], bd=0, relief='flat', opaqueresize=True,
        )
        self.route_result_split.pack(fill='both', expand=True)
        table_area = tk.Frame(
            self.route_result_split, bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border'], highlightthickness=1,
        )
        bottom = tk.Frame(self.route_result_split, bg=UI_COLORS['bg'])
        self.route_result_split.add(table_area, minsize=120, stretch='always')
        self.route_result_split.add(bottom, minsize=220, stretch='always')
        self.route_bottom_split = tk.PanedWindow(
            bottom, orient='horizontal', sashwidth=6, sashpad=1, sashrelief='flat',
            bg=UI_COLORS['border'], bd=0, relief='flat', opaqueresize=True,
        )
        self.route_bottom_split.pack(fill='both', expand=True)

        # Top Area: Candidate Table separating 来源 (本次/历史) from 检查 (通过/警告/拒绝/未检查)
        cand_wrap = tk.Frame(table_area, bg=UI_COLORS['surface'])
        cand_wrap.pack(fill='both', expand=True)
        cand_scroll = ttk.Scrollbar(cand_wrap, orient='vertical')
        cand_scroll.pack(side='right', fill='y')
        self._candidate_columns = (
            ('name', '路线名称', 0.16),
            ('source', '来源', 0.08),
            ('state', '检查结论', 0.10),
            ('whole', '整块 %', 0.09),
            ('safe', '安全内区 %', 0.11),
            ('length', '总长 m', 0.09),
            ('transit', '转场 m', 0.09),
            ('point_count', '点数', 0.08),
            ('time_s', '预计 s', 0.09),
            ('note', '特征/备注', 0.11),
        )
        self.candidates = ttk.Treeview(
            cand_wrap,
            columns=tuple(col for col, _, _ in self._candidate_columns),
            show='headings',
            height=6,
            selectmode='extended',
            yscrollcommand=cand_scroll.set,
        )
        for col, title, _fraction in self._candidate_columns:
            self.candidates.heading(col, text=title)
            self.candidates.column(col, width=90, minwidth=46, stretch=False, anchor='center')
        self.candidates.pack(side='left', fill='both', expand=True)
        self.candidates.tag_configure('pass', foreground='#0f766e')
        self.candidates.tag_configure('warn', foreground='#b45309')
        self.candidates.tag_configure('fail', foreground='#b42318')
        self.candidates.tag_configure('history', foreground='#475569')
        self.candidates.bind('<Button-1>', self._block_candidate_column_resize, add='+')
        cand_wrap.bind('<Configure>', self._resize_candidate_columns, add='+')
        cand_scroll.configure(command=self.candidates.yview)
        self.candidates.bind('<<TreeviewSelect>>', self.select_route)

        self._cand_empty_overlay = tk.Frame(table_area, bg=UI_COLORS['surface'], padx=12, pady=12)
        tk.Label(
            self._cand_empty_overlay,
            text='当前无候选路线记录',
            bg=UI_COLORS['surface'], fg=UI_COLORS['ink_secondary'],
            font=('TkDefaultFont', 10, 'bold'),
        ).pack(pady=(6, 2))
        tk.Label(
            self._cand_empty_overlay,
            text='可前往“地图作业规划”完成检查并生成路线，或在右下角双击加载一条历史实验。',
            bg=UI_COLORS['surface'], fg=UI_COLORS['muted'], font=('TkDefaultFont', 8),
        ).pack(pady=(0, 6))
        empty_btns = tk.Frame(self._cand_empty_overlay, bg=UI_COLORS['surface'])
        empty_btns.pack()
        ttk.Button(empty_btns, text='前往地图规划', style='Primary.TButton',
                   command=lambda: self.show_page('map')).pack(side='left', padx=4)
        ttk.Button(empty_btns, text='浏览 index.json', style='Compact.TButton',
                   command=self.load_experiment).pack(side='left', padx=4)

        self._cand_note_var = tk.StringVar(value='')
        self._cand_note_bar = tk.Label(
            table_area, textvariable=self._cand_note_var, bg=UI_COLORS['warning_soft'],
            fg=UI_COLORS['warning'], font=('TkDefaultFont', 8), anchor='w', padx=8, pady=3,
        )

        # Bottom-Left: Preview Card with PNG Preview / Interactive Vector Inspection Tabs
        png_card = tk.Frame(
            self.route_bottom_split,
            bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border'],
            highlightthickness=1,
        )
        right = tk.Frame(self.route_bottom_split, bg=UI_COLORS['bg'])
        self.route_bottom_split.add(png_card, minsize=280, stretch='always')
        self.route_bottom_split.add(right, minsize=310, stretch='never')

        png_head = tk.Frame(png_card, bg=UI_COLORS['surface_alt'], padx=8, pady=5)
        png_head.pack(fill='x')
        tk.Frame(png_card, bg=UI_COLORS['border'], height=1).pack(fill='x')
        self.route_png_title = tk.StringVar(value='路线预览')
        tk.Label(
            png_head, textvariable=self.route_png_title,
            bg=UI_COLORS['surface_alt'], fg=UI_COLORS['ink'],
            font=('TkDefaultFont', 9, 'bold'), anchor='w',
        ).pack(side='left', fill='x', expand=True)

        self._pv_mode_btns = {}
        for mkey, mlabel in (('png', 'PNG 预览'), ('vector', '矢量检查')):
            b = ttk.Button(
                png_head, text=mlabel,
                style='ActiveTab.TButton' if mkey == 'png' else 'Compact.TButton',
                command=lambda k=mkey: self._set_route_view_mode(k),
            )
            b.pack(side='left', padx=(3, 0))
            self._pv_mode_btns[mkey] = b
        self.route_png_back_btn = ttk.Button(
            png_head, text='返回单图', style='Compact.TButton', command=self._exit_compare_mode
        )

        self.route_png_body = tk.Frame(png_card, bg=UI_COLORS['surface_alt'])
        self.route_png_body.pack(fill='both', expand=True)
        self.route_png_body.bind('<Configure>', self._on_route_png_body_configure, add='+')

        # Interactive vector canvas sharing viewport across candidate switches!
        self._vector_host = tk.Frame(png_card, bg=UI_COLORS['map'])
        self._vector_canvas = tk.Canvas(self._vector_host, bg=UI_COLORS['map'], highlightthickness=0, bd=0)
        self._vector_canvas.pack(fill='both', expand=True)
        self._vector_canvas.bind('<Configure>', lambda _e: self._render_vector_route_preview())
        self._vector_canvas.bind('<MouseWheel>', self._on_vector_wheel)
        self._vector_canvas.bind('<Button-4>', lambda e: self._on_vector_wheel(e, 1.18))
        self._vector_canvas.bind('<Button-5>', lambda e: self._on_vector_wheel(e, 1 / 1.18))
        self._vector_canvas.bind('<ButtonPress-1>', self._on_vector_press)
        self._vector_canvas.bind('<B1-Motion>', self._on_vector_drag)
        self._vector_canvas.bind('<ButtonRelease-1>', lambda _e: setattr(self, '_vector_drag', None))

        vec_bar = tk.Frame(self._vector_host, bg=UI_COLORS['surface'], padx=8, pady=3)
        vec_bar.pack(side='bottom', fill='x')
        self._vector_hint_var = tk.StringVar(value='切换候选保持同一视角 · 滚轮缩放，拖动平移')
        tk.Label(vec_bar, textvariable=self._vector_hint_var, bg=UI_COLORS['surface'],
                 fg=UI_COLORS['muted'], font=('TkDefaultFont', 8)).pack(side='left')
        ttk.Button(vec_bar, text='重置视角', style='Compact.TButton',
                   command=self._reset_vector_view).pack(side='right')

        # Bottom-Right: Organized Summary + Route Actions + Paginated Compact History
        summary_card = tk.Frame(
            right, bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=10, pady=8,
        )
        summary_card.pack(fill='x', pady=(0, 6))
        tk.Label(summary_card, text='当前选中路线摘要', bg=UI_COLORS['surface'],
                 fg=UI_COLORS['ink'], font=('TkDefaultFont', 9, 'bold'), anchor='w').pack(fill='x', pady=(0, 3))
        self.metric_text = tk.StringVar(value='尚未选择路线。')
        metrics = tk.Label(
            summary_card, textvariable=self.metric_text, bg=UI_COLORS['surface'],
            fg=UI_COLORS['ink_secondary'], font=('TkDefaultFont', 8),
            justify='left', anchor='w', wraplength=280,
        )
        metrics.pack(fill='x')
        metrics.bind('<Configure>', lambda e: metrics.configure(wraplength=max(160, e.width - 6)))

        act_card = tk.Frame(
            right, bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=10, pady=8,
        )
        act_card.pack(fill='x', pady=(0, 6))
        tk.Label(act_card, text='当前路线操作', bg=UI_COLORS['surface'],
                 fg=UI_COLORS['ink'], font=('TkDefaultFont', 9, 'bold'), anchor='w').pack(fill='x', pady=(0, 5))
        r1 = tk.Frame(act_card, bg=UI_COLORS['surface'])
        r1.pack(fill='x', pady=(0, 4))
        r1.columnconfigure(0, weight=1)
        r1.columnconfigure(1, weight=1)
        ttk.Button(r1, text='分段与安全预留', style='Primary.TButton',
                   command=self.show_route_details).grid(row=0, column=0, sticky='ew', padx=(0, 2))
        ttk.Button(r1, text='对比多条路线', style='Compact.TButton',
                   command=self.compare_selected_pngs).grid(row=0, column=1, sticky='ew', padx=(2, 0))
        r2 = tk.Frame(act_card, bg=UI_COLORS['surface'])
        r2.pack(fill='x', pady=(0, 4))
        r2.columnconfigure(0, weight=1)
        r2.columnconfigure(1, weight=1)
        ttk.Button(r2, text='打开实验文件夹', style='Compact.TButton',
                   command=self.save_experiment).grid(row=0, column=0, sticky='ew', padx=(0, 2))
        self.ros_button = ttk.Button(
            r2, text='连接 ROS 预览', style='Compact.TButton', command=self.toggle_ros_preview
        )
        self.ros_button.grid(row=0, column=1, sticky='ew', padx=(2, 0))
        tk.Label(
            act_card, text='仅发布至 /field_capture/selected_path_preview，不发送控制命令。',
            bg=UI_COLORS['surface'], fg=UI_COLORS['muted'], font=('TkDefaultFont', 7),
            wraplength=280, justify='left', anchor='w',
        ).pack(fill='x')

        # Compact Scannable Experiment History with Inline Rename & Pagination
        hist_card = tk.Frame(
            right, bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=10, pady=8,
        )
        hist_card.pack(fill='both', expand=True)
        hist_head = tk.Frame(hist_card, bg=UI_COLORS['surface'])
        hist_head.pack(fill='x', pady=(0, 4))
        tk.Label(hist_head, text='实验历史', bg=UI_COLORS['surface'],
                 fg=UI_COLORS['ink'], font=('TkDefaultFont', 9, 'bold')).pack(side='left')
        ttk.Button(hist_head, text='改名', style='Compact.TButton',
                   command=self.rename_selected_experiment).pack(side='right', padx=(3, 0))
        ttk.Button(hist_head, text='刷新', style='Compact.TButton',
                   command=self.refresh_experiments).pack(side='right', padx=(3, 0))
        ttk.Button(hist_head, text='浏览', style='Compact.TButton',
                   command=self.load_experiment).pack(side='right')

        hist_wrap = tk.Frame(hist_card, bg=UI_COLORS['surface'])
        hist_wrap.pack(fill='both', expand=True)
        hist_scroll = ttk.Scrollbar(hist_wrap, orient='vertical')
        hist_scroll.pack(side='right', fill='y')
        self.history = tk.Listbox(
            hist_wrap, height=6, bg=UI_COLORS['surface'], fg=UI_COLORS['ink'],
            selectbackground='#dbeafe', selectforeground='#1e3a8a',
            highlightbackground=UI_COLORS['border'], highlightthickness=1, bd=0,
            font=('TkDefaultFont', 9), exportselection=False, yscrollcommand=hist_scroll.set,
        )
        self.history.pack(side='left', fill='both', expand=True)
        hist_scroll.configure(command=self.history.yview)
        self.history.bind('<Double-1>', self.load_history_experiment)
        self.history.bind('<Motion>', self._on_history_hover)

        page_bar = tk.Frame(hist_card, bg=UI_COLORS['surface'])
        page_bar.pack(fill='x', pady=(5, 0))
        self._hist_prev_btn = ttk.Button(
            page_bar, text='‹ 上页', style='Compact.TButton', command=lambda: self._change_exp_page(-1)
        )
        self._hist_prev_btn.pack(side='left')
        self._hist_page_var = tk.StringVar(value='1 / 1')
        tk.Label(page_bar, textvariable=self._hist_page_var, bg=UI_COLORS['surface'],
                 fg=UI_COLORS['muted'], font=('TkDefaultFont', 8, 'bold')).pack(side='left', expand=True)
        self._hist_next_btn = ttk.Button(
            page_bar, text='下页 ›', style='Compact.TButton', command=lambda: self._change_exp_page(1)
        )
        self._hist_next_btn.pack(side='right')

        self.route_result_split.bind('<Configure>', self._initialize_result_sashes, add='+')
        self.root.after_idle(self._initialize_result_sashes)

    def _open_route_params_snapshot(self):
        if self.loaded_experiment is not None:
            self._set_param_view_mode('history')
        else:
            self._set_param_view_mode('current_run')
        self.show_page('parameters')

    def _set_route_view_mode(self, mode):
        self._route_view_mode = mode
        for key, btn in self._pv_mode_btns.items():
            btn.configure(style='ActiveTab.TButton' if key == mode else 'Compact.TButton')
        if mode == 'vector':
            self.route_png_body.pack_forget()
            self._vector_host.pack(fill='both', expand=True)
            self._render_vector_route_preview()
        else:
            self._vector_host.pack_forget()
            self.route_png_body.pack(fill='both', expand=True)
            self._route_png_render_signature = None
            self._refresh_route_png_panel()

    def _update_route_context_banner(self):
        if not hasattr(self, '_route_ctx_var'):
            return
        if not self.routes:
            self._cand_empty_overlay.place(relx=0.5, rely=0.55, anchor='center')
            self._route_ctx_banner.configure(bg=UI_COLORS['surface'], highlightbackground=UI_COLORS['border'])
            self._route_ctx_lbl.configure(bg=UI_COLORS['surface'], fg=UI_COLORS['muted'])
            self._route_ctx_var.set('暂无候选路线 · 请前往“地图作业规划”生成，或在右侧加载历史实验')
            return
        self._cand_empty_overlay.place_forget()
        if self.loaded_experiment_path is not None and self.loaded_experiment:
            name = self.loaded_experiment.get('field_name', '历史地块')
            gen = self.loaded_experiment.get('planner_generation', '?')
            ts = self.loaded_experiment.get('generated_unix_time_s')
            tstr = time.strftime('%Y-%m-%d %H:%M', time.localtime(float(ts))) if isinstance(ts, (int, float)) else '-'
            alias = self.experiment_aliases.get(str(self.loaded_experiment_path), '')
            tag = f'（{alias}）' if alias else ''
            self._route_ctx_banner.configure(bg=UI_COLORS['warning_soft'], highlightbackground=UI_COLORS['warning_border'])
            self._route_ctx_lbl.configure(bg=UI_COLORS['warning_soft'], fg=UI_COLORS['warning'])
            self._route_ctx_var.set(f'历史实验快照：{name}{tag} · 代次 {gen} · 时间 {tstr} · 来源与当前编辑地块已隔离')
        else:
            name = self.identity.get('field_name', '未命名地块')
            rev = self.identity.get('revision', 0)
            warn = ''
            if self._boundary_outdated_routes:
                warn = ' · ⚠ 边界已修改，以下为旧结果'
            elif self._params_outdated_routes:
                warn = ' · ⚠ 参数草稿已修改，与以下结果不一致'
            bg = UI_COLORS['warning_soft'] if warn else UI_COLORS['success_soft']
            bd = UI_COLORS['warning_border'] if warn else '#a7f3d0'
            fg = UI_COLORS['warning'] if warn else UI_COLORS['field_ok']
            self._route_ctx_banner.configure(bg=bg, highlightbackground=bd)
            self._route_ctx_lbl.configure(bg=bg, fg=fg)
            self._route_ctx_var.set(f'本次规划结果：{name} v{rev} · 代次 {self.generation} · 共 {len(self.routes)} 条候选{warn}')

    def _on_vector_wheel(self, event, factor=None):
        if factor is None:
            factor = 1.18 if getattr(event, 'delta', 0) > 0 else 1 / 1.18
        self._vector_viewport.zoom_at(factor, (event.x, event.y))
        self._render_vector_route_preview()
        return 'break'

    def _on_vector_press(self, event):
        self._vector_drag = (event.x, event.y)

    def _on_vector_drag(self, event):
        if self._vector_drag is None:
            return
        dx, dy = event.x - self._vector_drag[0], event.y - self._vector_drag[1]
        self._vector_drag = (event.x, event.y)
        self._vector_viewport.pan_pixels(dx, dy)
        self._render_vector_route_preview()

    def _reset_vector_view(self):
        self._vector_viewport.reset()
        self._render_vector_route_preview()

    def _render_vector_route_preview(self):
        if not hasattr(self, '_vector_canvas') or self._route_view_mode != 'vector':
            return
        c = self._vector_canvas
        w = max(80, c.winfo_width())
        h = max(80, c.winfo_height())
        c.delete('all')
        selected = self.candidates.selection() if hasattr(self, 'candidates') else ()
        if not selected or not self.routes:
            c.create_text(w / 2, h / 2, text='请先在上方表格中选择一条候选路线。',
                          fill=UI_COLORS['muted'], font=('TkDefaultFont', 10))
            return
        record = self.loaded_experiment or self.result_task or {}
        poly = record.get('raw_corners_xyz') or self.session.points
        lawn = (record.get('map_snapshot') or {}).get('polygon') or self.active_lawn()
        bounds = (
            min(p[0] for p in lawn), min(p[1] for p in lawn),
            max(p[0] for p in lawn), max(p[1] for p in lawn),
        )
        if bounds != self._vector_bounds:
            self._vector_bounds = bounds
            self._vector_viewport.set_world_bounds(bounds, w, h, preserve_view=self._vector_viewport.initialized)
        else:
            self._vector_viewport.resize(w, h, preserve_view=True)
        xy = self._vector_viewport.world_to_canvas

        # Draw lawn + field boundary
        lp = [xy(p) for p in lawn]
        c.create_polygon(*[v for p in lp for v in p], fill='#5f9a53', outline='#2e5d32', width=1.5)
        if len(poly) >= 3:
            fp = [xy(p) for p in poly]
            c.create_polygon(*[v for p in fp for v in p], fill='#e8d294', stipple='gray25',
                             outline=UI_COLORS['field_border'], width=2)

        # Draw selected route(s) — supports two-route overlay comparison!
        palette_overlay = ((UI_COLORS['route_work'], UI_COLORS['route_transit']), ('#7c3aed', '#0ea5e9'))
        has_vector = False
        for order, iid in enumerate(selected[:2]):
            idx = int(iid)
            if idx >= len(self.routes):
                continue
            route = self.routes[idx]
            work_color, transit_color = palette_overlay[order % 2]
            segs = route_segments(route)
            if any(len(s.get('points', [])) > 1 for s in segs):
                has_vector = True
            for seg in segs:
                pts = [xy(p) for p in seg.get('points', [])]
                if len(pts) < 2:
                    continue
                kind = seg.get('kind', 'UNKNOWN')
                color = work_color if kind == 'WORK' else (transit_color if kind == 'TRANSIT' else UI_COLORS['route_unknown'])
                dash = (5, 3) if kind == 'TRANSIT' else ()
                c.create_line(*[v for p in pts for v in p], fill=color, width=2.4 if order == 0 else 2.0, dash=dash)
            # Start / End / direction arrows
            rpts = self._route_points(route)
            if len(rpts) >= 2:
                has_vector = True
                sx, sy = xy(rpts[0])
                ex, ey = xy(rpts[-1])
                c.create_oval(sx - 5, sy - 5, sx + 5, sy + 5, fill=UI_COLORS['start_marker'], outline='white', width=1.5)
                c.create_text(sx, sy - 10, text='起', fill='#065f46', font=('TkDefaultFont', 8, 'bold'))
                c.create_rectangle(ex - 4, ey - 4, ex + 4, ey + 4, fill=UI_COLORS['end_marker'], outline='white', width=1.5)
                c.create_text(ex, ey - 10, text='终', fill='#991b1b', font=('TkDefaultFont', 8, 'bold'))
                stride = max(1, len(rpts) // 8)
                for pi in range(stride, len(rpts) - 1, stride):
                    a, b = xy(rpts[pi]), xy(rpts[pi + 1])
                    if math.hypot(b[0] - a[0], b[1] - a[1]) >= 4:
                        c.create_line(a[0], a[1], b[0], b[1], fill='#fef3c7', width=1.3, arrow='last', arrowshape=(5, 6, 3))
        if not has_vector:
            c.create_text(w / 2, h / 2, text='当前记录仅含静态 PNG，无矢量点位数据；请切换回“PNG 预览”。',
                          fill='#ffffff', font=('TkDefaultFont', 9, 'bold'))
        self._vector_hint_var.set(
            f'矢量缩放 {self._vector_viewport.zoom_percent}% · 已叠加 {min(2, len(selected))} 条 · 切换候选保持视角'
            if has_vector else '无矢量点位数据（请查看静态 PNG）'
        )

    def _on_history_hover(self, event):
        if not hasattr(self, 'history'):
            return
        idx = self.history.nearest(event.y)
        page_items = self._paged_experiments()
        if 0 <= idx < len(page_items):
            full_path = Path(page_items[idx])
            self._set_status_quiet(f'历史实验完整路径：{full_path.parent.name}')

    def _paged_experiments(self):
        start = self.experiment_page * self.experiment_page_size
        return self.experiments[start:start + self.experiment_page_size]

    def _change_exp_page(self, delta):
        total_pages = max(1, math.ceil(len(self.experiments) / self.experiment_page_size))
        self.experiment_page = max(0, min(total_pages - 1, self.experiment_page + delta))
        self._render_experiment_page()

    def _render_experiment_page(self):
        if not hasattr(self, 'history'):
            return
        self.history.delete(0, 'end')
        total_pages = max(1, math.ceil(len(self.experiments) / self.experiment_page_size))
        self.experiment_page = max(0, min(total_pages - 1, self.experiment_page))
        for raw_path in self._paged_experiments():
            self.history.insert('end', self._format_experiment_label(Path(raw_path)))
        if hasattr(self, '_hist_page_var'):
            self._hist_page_var.set(f'{self.experiment_page + 1} / {total_pages}（共 {len(self.experiments)}）')
            self._hist_prev_btn.configure(state='normal' if self.experiment_page > 0 else 'disabled')
            self._hist_next_btn.configure(state='normal' if self.experiment_page < total_pages - 1 else 'disabled')

    def _format_experiment_label(self, path):
        alias = self.experiment_aliases.get(str(path))
        try:
            value = json.loads(path.read_text(encoding='utf-8'))
            meta = value.get('metadata', value)
            ts = meta.get('generated_unix_time_s')
            tstr = time.strftime('%m-%d %H:%M', time.localtime(float(ts))) if isinstance(ts, (int, float)) else path.parent.name[:11]
            count = len(meta.get('all_candidates', []))
            name = alias or meta.get('field_name') or '历史实验'
            if len(name) > 12:
                name = name[:11] + '…'
            return f'{name}  ·  {tstr}  ({count}条)'
        except (OSError, ValueError, TypeError):
            name = alias or path.parent.name[:14]
            return f'{name}'

    def rename_selected_experiment(self):
        sel = self.history.curselection()
        page_items = self._paged_experiments()
        if not sel or sel[0] >= len(page_items):
            messagebox.showinfo('实验改名', '请先在实验历史列表中选中一条记录。', parent=self.root)
            return
        target_path = Path(page_items[sel[0]])
        current = self.experiment_aliases.get(str(target_path), '')
        if not current:
            try:
                value = json.loads(target_path.read_text(encoding='utf-8'))
                current = (value.get('metadata', value)).get('field_name', '')
            except (OSError, ValueError):
                current = target_path.parent.name[:16]
        win = tk.Toplevel(self.root)
        win.title('重命名实验显示名称')
        win.geometry('380x155')
        win.resizable(False, False)
        win.configure(bg=UI_COLORS['surface'])
        win.transient(self.root)
        win.grab_set()
        tk.Label(win, text='仅修改列表显示名称，不改变底层实验 ID 与文件路径。',
                 bg=UI_COLORS['surface'], fg=UI_COLORS['muted'], font=('TkDefaultFont', 8)).pack(anchor='w', padx=14, pady=(12, 4))
        tk.Label(win, text=f'标识：{target_path.parent.name[:34]}',
                 bg=UI_COLORS['surface'], fg=UI_COLORS['ink_secondary'], font=('TkFixedFont', 8)).pack(anchor='w', padx=14, pady=(0, 6))
        name_var = tk.StringVar(value=current)
        entry = ttk.Entry(win, textvariable=name_var)
        entry.pack(fill='x', padx=14)
        entry.focus_set()
        entry.select_range(0, 'end')
        btns = tk.Frame(win, bg=UI_COLORS['surface'])
        btns.pack(fill='x', padx=14, pady=12)
        def _save(_e=None):
            new_name = name_var.get().strip()
            if new_name:
                self.experiment_aliases[str(target_path)] = new_name[:40]
            else:
                self.experiment_aliases.pop(str(target_path), None)
            self._save_experiment_aliases()
            self._render_experiment_page()
            self._update_route_context_banner()
            win.destroy()
            self.status.set(f'实验显示名称已更新：{new_name or "恢复默认"}')
        entry.bind('<Return>', _save)
        ttk.Button(btns, text='取消', style='Compact.TButton', command=win.destroy).pack(side='right', padx=(6, 0))
        ttk.Button(btns, text='保存名称', style='Primary.TButton', command=_save).pack(side='right')

    def build_history_log_tab(self):
        f = self.history_log_tab
        header = tk.Frame(f, bg=UI_COLORS['bg'])
        header.pack(fill='x', pady=(0, 6))
        title_box = tk.Frame(header, bg=UI_COLORS['bg'])
        title_box.pack(side='left', fill='x', expand=True)
        tk.Label(
            title_box, text='历史日志记录', bg=UI_COLORS['bg'], fg=UI_COLORS['ink'],
            font=('TkDefaultFont', 13, 'bold'), anchor='w',
        ).pack(anchor='w')
        tk.Label(
            title_box, text='按时间记录地图检查、参数草稿、规划状态、ROS 连接与实验操作。',
            bg=UI_COLORS['bg'], fg=UI_COLORS['muted'], font=('TkDefaultFont', 8), anchor='w',
        ).pack(anchor='w')

        actions = tk.Frame(header, bg=UI_COLORS['bg'])
        actions.pack(side='right')
        ttk.Button(actions, text='导出当前日志', style='Primary.TButton',
                   command=self.save_current_log).pack(side='left', padx=(0, 5))
        ttk.Button(actions, text='查看历史文件', style='Compact.TButton',
                   command=self.view_history_log).pack(side='left', padx=(0, 5))
        ttk.Button(actions, text='清空当前显示', style='Compact.TButton',
                   command=self._clear_log_display).pack(side='left')

        # Filter toolbar
        flt_bar = tk.Frame(
            f, bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=8, pady=6,
        )
        flt_bar.pack(fill='x', pady=(0, 6))
        tk.Label(flt_bar, text='级别', bg=UI_COLORS['surface'], fg=UI_COLORS['ink_secondary'],
                 font=('TkDefaultFont', 8, 'bold')).pack(side='left', padx=(0, 4))
        self._log_level_buttons = {}
        for lvl, label in (('ALL', '全部'), ('INFO', '信息'), ('SUCCESS', '成功'), ('WARN', '警告'), ('ERROR', '错误')):
            btn = ttk.Button(
                flt_bar, text=label,
                style='ActiveTab.TButton' if lvl == 'ALL' else 'Compact.TButton',
                command=lambda v=lvl: (self._log_level_filter.set(v), self._refresh_log_view()),
            )
            btn.pack(side='left', padx=(0, 3))
            self._log_level_buttons[lvl] = btn

        tk.Label(flt_bar, text='范围', bg=UI_COLORS['surface'], fg=UI_COLORS['ink_secondary'],
                 font=('TkDefaultFont', 8, 'bold')).pack(side='left', padx=(10, 4))
        scope_cb = ttk.Combobox(
            flt_bar, textvariable=self._log_scope_var,
            values=('all', 'experiment'), state='readonly', width=10,
        )
        scope_cb.pack(side='left', padx=(0, 10))
        scope_cb.bind('<<ComboboxSelected>>', lambda _e: self._refresh_log_view())

        tk.Label(flt_bar, text='关键词', bg=UI_COLORS['surface'], fg=UI_COLORS['ink_secondary'],
                 font=('TkDefaultFont', 8, 'bold')).pack(side='left', padx=(0, 4))
        search_entry = ttk.Entry(flt_bar, textvariable=self._log_search_var, width=20)
        search_entry.pack(side='left', padx=(0, 4))
        ttk.Button(flt_bar, text='清空', style='Compact.TButton',
                   command=lambda: (self._log_search_var.set(''), self._refresh_log_view())).pack(side='left')
        self._log_search_var.trace_add('write', lambda *_a: self._refresh_log_view())

        tk.Checkbutton(
            flt_bar, text='自动滚动', variable=self._log_autoscroll_var,
            bg=UI_COLORS['surface'], activebackground=UI_COLORS['surface'],
            selectcolor=UI_COLORS['surface'], fg=UI_COLORS['ink_secondary'],
            font=('TkDefaultFont', 8),
        ).pack(side='right')
        self._log_count_var = tk.StringVar(value='共 0 条')
        tk.Label(flt_bar, textvariable=self._log_count_var, bg=UI_COLORS['surface'],
                 fg=UI_COLORS['muted'], font=('TkDefaultFont', 8)).pack(side='right', padx=(0, 10))

        # Structured table + collapsible bottom detail pane
        self._log_cleared_before = 0
        self._log_filtered_entries = []
        split = tk.PanedWindow(
            f, orient='vertical', sashwidth=6, sashpad=1, sashrelief='flat',
            bg=UI_COLORS['border'], bd=0, relief='flat', opaqueresize=True,
        )
        split.pack(fill='both', expand=True)

        table_card = tk.Frame(
            split, bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border'], highlightthickness=1,
        )
        scroll = ttk.Scrollbar(table_card, orient='vertical')
        scroll.pack(side='right', fill='y')
        self.log_tree = ttk.Treeview(
            table_card,
            columns=('ts', 'level', 'source', 'ctx', 'summary'),
            show='headings',
            height=12,
            yscrollcommand=scroll.set,
        )
        for col, title, width, anchor, stretch in (
            ('ts', '时间', 148, 'center', False),
            ('level', '级别', 72, 'center', False),
            ('source', '来源', 76, 'center', False),
            ('ctx', '上下文 / 实验', 138, 'center', False),
            ('summary', '摘要', 520, 'w', True),
        ):
            self.log_tree.heading(col, text=title)
            self.log_tree.column(col, width=width, minwidth=54, anchor=anchor, stretch=stretch)
        self.log_tree.tag_configure('INFO', foreground='#1d4ed8')
        self.log_tree.tag_configure('SUCCESS', foreground='#0f766e')
        self.log_tree.tag_configure('WARN', foreground='#b45309', background='#fffbeb')
        self.log_tree.tag_configure('ERROR', foreground='#b42318', background='#fef2f2')
        self.log_tree.pack(side='left', fill='both', expand=True)
        scroll.configure(command=self.log_tree.yview)
        self.log_tree.bind('<<TreeviewSelect>>', self._on_log_select)
        split.add(table_card, minsize=140, stretch='always')

        detail_card = tk.Frame(
            split, bg=UI_COLORS['surface'],
            highlightbackground=UI_COLORS['border'], highlightthickness=1, padx=8, pady=6,
        )
        detail_head = tk.Frame(detail_card, bg=UI_COLORS['surface'])
        detail_head.pack(fill='x', pady=(0, 4))
        tk.Label(detail_head, text='日志详情', bg=UI_COLORS['surface'], fg=UI_COLORS['ink'],
                 font=('TkDefaultFont', 9, 'bold')).pack(side='left')
        tk.Label(detail_head, textvariable=self.log_storage_hint, bg=UI_COLORS['surface'],
                 fg=UI_COLORS['muted'], font=('TkDefaultFont', 8)).pack(side='left', padx=(12, 0))
        ttk.Button(detail_head, text='复制该条', style='Compact.TButton',
                   command=self._copy_selected_log).pack(side='right', padx=(4, 0))
        ttk.Button(detail_head, text='定位上下文', style='Compact.TButton',
                   command=self._open_selected_log_context).pack(side='right')
        self.log_text = tk.Text(
            detail_card, height=4, wrap='word', state='disabled',
            bg=UI_COLORS['surface_alt'], fg=UI_COLORS['ink'],
            font=('TkFixedFont', 9), padx=8, pady=6, bd=0,
            highlightbackground=UI_COLORS['border'], highlightthickness=1,
        )
        self.log_text.pack(fill='both', expand=True)
        split.add(detail_card, minsize=95, stretch='never')
        self._refresh_log_view()

    def _log_entry_matches(self, entry):
        ts, level, source, ctx, message = entry
        flt = self._log_level_filter.get()
        if flt != 'ALL' and level != flt:
            return False
        if self._log_scope_var.get() == 'experiment':
            current_ctx = self._current_log_context()
            if current_ctx == '-' or ctx != current_ctx:
                return False
        query = self._log_search_var.get().strip().lower()
        if query:
            hay = f'{ts} {level} {source} {ctx} {message}'.lower()
            if query not in hay:
                return False
        return True

    def _refresh_log_view(self, insert_last=None):
        if self.log_tree is None:
            return
        if hasattr(self, '_log_level_buttons'):
            active_lvl = self._log_level_filter.get()
            for lvl, btn in self._log_level_buttons.items():
                btn.configure(style='ActiveTab.TButton' if lvl == active_lvl else 'Compact.TButton')
        if insert_last is not None:
            if self._log_entry_matches(insert_last):
                idx = len(self._log_filtered_entries)
                self._log_filtered_entries.append(insert_last)
                ts, level, source, ctx, message = insert_last
                summary = message.replace('\n', ' ')
                if len(summary) > 120:
                    summary = summary[:117] + '...'
                self.log_tree.insert('', 'end', iid=str(idx),
                                     values=(ts, level, source, ctx, summary), tags=(level,))
                if self._log_autoscroll_var.get():
                    self.log_tree.see(str(idx))
            if hasattr(self, '_log_count_var'):
                self._log_count_var.set(f'显示 {len(self._log_filtered_entries)} / {len(self._log_entries)} 条')
            return
        self.log_tree.delete(*self.log_tree.get_children())
        self._log_filtered_entries = []
        base = self._log_entries[getattr(self, '_log_cleared_before', 0):]
        for entry in base:
            if not self._log_entry_matches(entry):
                continue
            idx = len(self._log_filtered_entries)
            self._log_filtered_entries.append(entry)
            ts, level, source, ctx, message = entry
            summary = message.replace('\n', ' ')
            if len(summary) > 120:
                summary = summary[:117] + '...'
            self.log_tree.insert('', 'end', iid=str(idx),
                                 values=(ts, level, source, ctx, summary), tags=(level,))
        if self._log_filtered_entries and self._log_autoscroll_var.get():
            self.log_tree.see(str(len(self._log_filtered_entries) - 1))
        if hasattr(self, '_log_count_var'):
            self._log_count_var.set(f'显示 {len(self._log_filtered_entries)} / {len(self._log_entries)} 条')

    def _on_log_select(self, _event=None):
        if self.log_text is None or self.log_tree is None:
            return
        sel = self.log_tree.selection()
        text = ''
        if sel:
            idx = int(sel[0])
            if 0 <= idx < len(self._log_filtered_entries):
                ts, level, source, ctx, message = self._log_filtered_entries[idx]
                text = f'时间：{ts}    级别：{level}    来源：{source}    上下文：{ctx}\n{message}'
        self.log_text.configure(state='normal')
        self.log_text.delete('1.0', 'end')
        self.log_text.insert('1.0', text)
        self.log_text.configure(state='disabled')

    def _copy_selected_log(self):
        sel = self.log_tree.selection() if self.log_tree is not None else ()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self._log_filtered_entries):
            ts, level, source, ctx, message = self._log_filtered_entries[idx]
            payload = f'[{ts}] [{level}] [{source}] [{ctx}] {message}'
            self.root.clipboard_clear()
            self.root.clipboard_append(payload)
            self._set_status_quiet('已复制选中日志条目。')

    def _clear_log_display(self):
        self._log_cleared_before = len(self._log_entries)
        self._refresh_log_view()
        if self.log_text is not None:
            self.log_text.configure(state='normal')
            self.log_text.delete('1.0', 'end')
            self.log_text.configure(state='disabled')
        self._set_status_quiet('已清空界面日志显示（磁盘日志文件保留完整记录）。')

    def _open_selected_log_context(self):
        sel = self.log_tree.selection() if self.log_tree is not None else ()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self._log_filtered_entries):
            source = self._log_filtered_entries[idx][2]
            if source == '参数':
                self.show_page('parameters')
            elif source in ('实验', '规划'):
                self.show_page('route_preview')
            else:
                self.show_page('map')

    def add_manual_point(self):
        try:
            self.session.add(
                float(self.xy_vars[0].get()), float(self.xy_vars[1].get()), 0.45, 'standalone_manual'
            )
        except (ValueError, TypeError) as exc:
            messagebox.showerror('点位无效', str(exc))
            return
        self._selected_boundary_index = len(self.session.points) - 1
        self.changed(f'已添加边界点 P{len(self.session.points)}。')

    def add_world_point(self, p):
        try:
            self.session.add(float(p[0]), float(p[1]), 0.45, 'standalone_map_click')
        except ValueError as exc:
            self.status.set(str(exc))
            return
        self._selected_boundary_index = len(self.session.points) - 1
        # Keep add_point mode active until manually toggled off or Esc pressed.
        self.changed(f'已在地图上添加边界点 P{len(self.session.points)}。')

    def update_selected_point(self):
        sel = self.point_list.curselection() if hasattr(self, 'point_list') else ()
        idx = int(sel[0]) if sel else self._selected_boundary_index
        if idx is None or not (0 <= idx < len(self.session.points)):
            messagebox.showinfo('未选中点位', '请先在坐标列表或地图中选中一个边界点。')
            return
        try:
            x = float(self.xy_vars[0].get())
            y = float(self.xy_vars[1].get())
            z = self.session.points[idx][2]
            self.session.update_point(idx, x, y, z, source='standalone_manual_edit')
        except (ValueError, TypeError) as exc:
            messagebox.showerror('更新失败', str(exc))
            return
        self._selected_boundary_index = idx
        self.changed(f'已更新边界点 P{idx + 1} 为 ({x:.3f}, {y:.3f}) m。')

    def delete_selected_point(self):
        sel = self.point_list.curselection() if hasattr(self, 'point_list') else ()
        idx = int(sel[0]) if sel else self._selected_boundary_index
        if idx is None or not (0 <= idx < len(self.session.points)):
            messagebox.showinfo('未选中点位', '请先在坐标列表或地图中选中一个边界点。')
            return
        try:
            self.session.delete_point(idx)
        except ValueError as exc:
            self.status.set(str(exc))
            return
        if not self.session.points:
            self._selected_boundary_index = None
        else:
            self._selected_boundary_index = min(idx, len(self.session.points) - 1)
        self.changed(f'已删除边界点 P{idx + 1}；其余点位已自动重新编号。')

    def insert_edge_midpoint(self):
        pts = self.session.points
        if len(pts) < 2:
            messagebox.showinfo('无法插点', '请至少添加 2 个边界点后再插入边中点。')
            return
        sel = self.point_list.curselection() if hasattr(self, 'point_list') else ()
        idx = int(sel[0]) if sel else (self._selected_boundary_index if self._selected_boundary_index is not None else len(pts) - 1)
        if not (0 <= idx < len(pts)):
            idx = len(pts) - 1
        a = pts[idx]
        b = pts[(idx + 1) % len(pts)]
        mx, my, mz = (a[0] + b[0]) * 0.5, (a[1] + b[1]) * 0.5, (a[2] + b[2]) * 0.5
        insert_pos = idx + 1
        try:
            self.session.insert_point(insert_pos, mx, my, mz, source='standalone_midpoint')
        except ValueError as exc:
            messagebox.showerror('插点失败', str(exc))
            return
        self._selected_boundary_index = insert_pos
        self.changed(f'已在边 P{idx + 1}-P{((idx + 1) % len(pts)) + 1} 中点插入 P{insert_pos + 1}。')

    def _on_point_list_select(self, _event=None):
        sel = self.point_list.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.session.points):
            self._selected_boundary_index = idx
            p = self.session.points[idx]
            self.xy_vars[0].set(f'{p[0]:.3f}')
            self.xy_vars[1].set(f'{p[1]:.3f}')
            self.draw_map()

    def _on_point_list_locate(self, _event=None):
        sel = self.point_list.curselection()
        if not sel:
            return
        idx = int(sel[0])
        if 0 <= idx < len(self.session.points):
            self._selected_boundary_index = idx
            self.viewport.locate(self.session.points[idx][:2])
            self.draw_map()

    def fit_to_field(self):
        if not hasattr(self, 'canvas'):
            return
        if len(self.session.points) >= 2:
            xs = [p[0] for p in self.session.points]
            ys = [p[1] for p in self.session.points]
            bounds = (min(xs), min(ys), max(xs), max(ys))
            self.viewport.fit_bounds(bounds, padding_ratio=0.18)
            self._set_status_quiet('视图已缩放到当前地块范围。')
        else:
            self.viewport.reset()
            self._set_status_quiet('当前点数不足 2 个，已复位至草地全局视图。')
        self.draw_map()

    def clear_map_selection(self):
        changed = False
        if self._selected_path_point is not None:
            self._selected_path_point = None
            changed = True
        if self._selected_boundary_index is not None:
            self._selected_boundary_index = None
            changed = True
        if hasattr(self, 'point_list'):
            self.point_list.selection_clear(0, 'end')
        if changed:
            self.draw_map()
            self._set_status_quiet('已清除地图选中状态。')

    def _clear_loaded_history_banner(self):
        self.loaded_experiment_path = None
        self.loaded_experiment = None
        self.draw_map()
        if hasattr(self, '_update_route_context_banner'):
            self._update_route_context_banner()
        self._update_header_badges()

    def on_canvas_motion(self, event):
        if not hasattr(self, 'canvas'):
            return
        try:
            wx, wy = self.viewport.canvas_to_world((event.x, event.y))
            self._cursor_world = (wx, wy)
        except Exception:
            self._cursor_world = None
        self._update_footer_telemetry()

    def _find_boundary_point_at(self, x, y, radius=10):
        if not self.show_field_layer.get():
            return None
        best = None
        best_dist = radius + 1e-6
        for i, p in enumerate(self.session.points):
            px, py = self.viewport.world_to_canvas(p)
            d = math.hypot(x - px, y - py)
            if d <= best_dist:
                best_dist = d
                best = i
        return best

    def _begin_vertex_drag(self, idx, event):
        if not (0 <= idx < len(self.session.points)):
            return False
        self._vertex_drag = {
            'index': idx,
            'original': tuple(self.session.points[idx]),
            'press': (event.x, event.y),
            'moved': False,
        }
        self._selected_boundary_index = idx
        if hasattr(self, 'point_list') and idx < self.point_list.size():
            self.point_list.selection_clear(0, 'end')
            self.point_list.selection_set(idx)
            self.point_list.see(idx)
        self.canvas.configure(cursor='fleur')
        return True

    def _drag_boundary_vertex(self, event):
        state = self._vertex_drag
        if not state:
            return
        if not state['moved'] and math.dist(state['press'], (event.x, event.y)) <= 3:
            return
        wx, wy = self.viewport.canvas_to_world((event.x, event.y))
        idx = state['index']
        old = state['original']
        self.session.points[idx] = (wx, wy, old[2])
        self.xy_vars[0].set(f'{wx:.3f}')
        self.xy_vars[1].set(f'{wy:.3f}')
        state['moved'] = True
        self.draw_map()

    def _finish_vertex_drag(self, cancel=False):
        state = self._vertex_drag
        self._vertex_drag = None
        mode = self.interaction_mode.get()
        cursor_map = {'pan': '', 'add_point': 'crosshair', 'delete_point': 'pirate', 'edit_point': 'fleur'}
        self.canvas.configure(cursor=cursor_map.get(mode, ''))
        if not state:
            return
        idx = state['index']
        orig = state['original']
        if cancel or not state['moved']:
            self.session.points[idx] = orig
            self.draw_map()
            return
        wx, wy, wz = self.session.points[idx]
        # Restore original before invoking session.update_point so undo stack records original.
        self.session.points[idx] = orig
        try:
            self.session.update_point(idx, wx, wy, wz, source='ui_vertex_drag')
        except ValueError as exc:
            self.status.set('顶点拖动无效，已恢复：' + str(exc))
            self.draw_map()
            return
        self._selected_boundary_index = idx
        self.changed(f'已拖动更新顶点 P{idx + 1} 至 ({wx:.3f}, {wy:.3f}) m。')

    def on_resize(self, event):
        self.viewport.resize(event.width, event.height, preserve_view=True)
        self.draw_map()

    def on_wheel(self, event, factor=None):
        if factor is None:
            factor = 1.15 if event.delta > 0 else 1 / 1.15
        self.viewport.zoom_at(factor, (event.x, event.y))
        self.draw_map()
        self._update_footer_telemetry()
        return 'break'

    def on_press(self, event):
        self._pressed_path_point = None
        current = self._map_tags_at(event.x, event.y)
        self._pressed_map_action = next((tag for tag in self._map_button_actions if tag in current), None)
        if 'add_point_hint' in current:
            self._pressed_map_action = 'add_point_hint'
        if 'history_banner_close' in current:
            self._pressed_map_action = 'history_banner_close'
        if self._pressed_map_action or 'ui_map_card' in current:
            self._drag = None
            return 'break'
        self._pressed_path_point = self._find_path_point_at(event.x, event.y)
        if self._pressed_path_point is not None:
            self._drag = None
            return 'break'
        mode = self.interaction_mode.get()
        hit_pt = self._find_boundary_point_at(event.x, event.y)
        if mode == 'delete_point' and hit_pt is not None:
            self._drag = None
            self._selected_boundary_index = hit_pt
            self.delete_selected_point()
            return 'break'
        if mode == 'edit_point' and hit_pt is not None:
            self._drag = None
            self._begin_vertex_drag(hit_pt, event)
            return 'break'
        if mode == 'pan' and hit_pt is not None:
            # Select clicked boundary vertex smoothly without blocking pan if user drags.
            self._selected_boundary_index = hit_pt
            p = self.session.points[hit_pt]
            self.xy_vars[0].set(f'{p[0]:.3f}')
            self.xy_vars[1].set(f'{p[1]:.3f}')
            if hasattr(self, 'point_list') and hit_pt < self.point_list.size():
                self.point_list.selection_clear(0, 'end')
                self.point_list.selection_set(hit_pt)
                self.point_list.see(hit_pt)
        if mode in ('pan', 'edit_point') and self._begin_edge_rotation(event):
            self._drag = None
            return 'break'
        self._drag = (event.x, event.y, event.x, event.y)

    def on_drag(self, event):
        if self._vertex_drag is not None:
            self._drag_boundary_vertex(event)
            return 'break'
        if self._edge_rotation is not None:
            self._rotate_boundary_edge(event)
            return 'break'
        if self._drag is None:
            return
        x0, y0, x1, y1 = self._drag
        if math.hypot(event.x - x0, event.y - y0) > 3:
            self.viewport.pan_pixels(event.x - x1, event.y - y1)
        self._drag = (x0, y0, event.x, event.y)
        self.on_canvas_motion(event)
        self.draw_map()

    def on_release(self, event):
        if self._vertex_drag is not None:
            self._finish_vertex_drag()
            return 'break'
        if self._edge_rotation is not None:
            self._finish_edge_rotation()
            return 'break'
        pressed = self._pressed_map_action
        self._pressed_map_action = None
        path_point = self._pressed_path_point
        self._pressed_path_point = None
        if path_point is not None:
            released_point = self._find_path_point_at(event.x, event.y)
            if released_point is not None and released_point['key'] == path_point['key']:
                self._selected_path_point = path_point['key']
                self.draw_map()
            return 'break'
        current = self._map_tags_at(event.x, event.y)
        if pressed and pressed in current:
            if pressed == 'add_point_hint':
                self.toggle_add_point_mode()
            elif pressed == 'history_banner_close':
                self._clear_loaded_history_banner()
            else:
                self._run_map_action(self._map_button_actions[pressed])
            return 'break'
        if self._drag is None:
            return
        x0, y0, _x1, _y1 = self._drag
        self._drag = None
        dragged = math.hypot(event.x - x0, event.y - y0) > 3
        if (
            'ui_map_button' not in current
            and 'ui_map_card' not in current
            and self.interaction_mode.get() == 'add_point'
            and not dragged
        ):
            self.add_world_point(self.viewport.canvas_to_world((event.x, event.y)))
        elif not dragged and self._selected_path_point is not None:
            self._selected_path_point = None
            self.draw_map()

    def _begin_edge_rotation(self, event):
        points = self.session.points
        if not self.show_field_layer.get() or len(points) < 3:
            return False
        pixels = [self.viewport.world_to_canvas(p) for p in points]
        choices = []
        for index, (a, b) in enumerate(zip(pixels, pixels[1:]+pixels[:1])):
            dx, dy = b[0]-a[0], b[1]-a[1]
            length2 = dx*dx+dy*dy
            if length2 < 1:
                continue
            t = max(0., min(1., ((event.x-a[0])*dx+(event.y-a[1])*dy)/length2))
            distance = math.hypot(event.x-a[0]-t*dx, event.y-a[1]-t*dy)
            if distance <= 7:
                choices.append((distance, index, t))
        if not choices:
            return False
        _, index, t = min(choices)
        # Hold the closer endpoint fixed and rotate the far endpoint. The
        # other incident edge defines the angle reference at this vertex.
        pivot = index if t <= .5 else (index+1) % len(points)
        moving = (index+1) % len(points) if t <= .5 else index
        fixed = (pivot-1) % len(points) if t <= .5 else (pivot+1) % len(points)
        self._edge_rotation = dict(original=list(points), pivot=pivot, moving=moving,
            fixed=fixed, length=math.dist(points[pivot][:2], points[moving][:2]),
            angle=None, moved=False, press=(event.x,event.y))
        self.canvas.configure(cursor='crosshair')
        self.status.set('拖动边线调角：靠近 30°、45°、60°、90°、180° 时吸附；松开保存，Esc 取消。')
        self.canvas.bind('<Escape>', lambda _e: self._finish_edge_rotation(cancel=True))
        self.canvas.focus_set()
        return True

    def _rotate_boundary_edge(self, event):
        state = self._edge_rotation
        if not state['moved'] and math.dist(state['press'], (event.x,event.y)) <= 3:
            return
        px, py = self.session.points[state['pivot']][:2]
        fx, fy = self.session.points[state['fixed']][:2]
        x, y = self.viewport.canvas_to_world((event.x,event.y))
        if math.hypot(x-px,y-py) < .01:
            return
        reference = math.atan2(fy-py,fx-px)
        angle = (math.atan2(y-py,x-px)-reference+math.pi) % (2*math.pi)-math.pi
        sign = -1 if angle < 0 else 1
        target = min((30,45,60,90,180), key=lambda degree: abs(math.degrees(abs(angle))-degree))
        if abs(math.degrees(abs(angle))-target) <= 2:
            angle = sign*math.radians(target)
        heading = reference+angle
        old = self.session.points[state['moving']]
        self.session.points[state['moving']] = (
            px+state['length']*math.cos(heading),py+state['length']*math.sin(heading),old[2])
        state.update(angle=angle, reference=reference, moved=True)
        self.draw_map()

    def _finish_edge_rotation(self, cancel=False):
        state = self._edge_rotation
        self._edge_rotation = None
        self.canvas.configure(cursor='')
        self.canvas.unbind('<Escape>')
        if not state:
            return
        if cancel or not state['moved']:
            self.session.points[:] = state['original']
            self.draw_map()
            return
        try:
            from mower_field_capture.standalone_model import validate_field
            validate_field(self.session.points,self.active_lawn())
        except ValueError as exc:
            self.session.points[:] = state['original']
            self.status.set('调角未保存，已恢复原边界：'+str(exc))
            self.draw_map()
            return
        index = state['moving']
        self.session.sources[index] = 'ui_edge_rotation'
        self.session.point_metadata[index] = dict(self.session.point_metadata[index],
            adjusted_by='edge_rotation', angle_deg=math.degrees(abs(state['angle'])))
        self.changed(f"边线调角已保存：{math.degrees(abs(state['angle'])):.1f}°；请重新检查地块。")

    def _draw_boundary_angle_hint(self):
        state = self._edge_rotation
        if not state or not state['moved']:
            return
        points = self.session.points
        px,py = self.viewport.world_to_canvas(points[state['pivot']])
        mx,my = self.viewport.world_to_canvas(points[state['moving']])
        self.canvas.create_line(px,py,mx,my,fill='#b57b29',width=4,tags='angle_hint')
        sign = -1 if state['angle'] < 0 else 1
        for degree in (30,45,60,90,180):
            angle = state['reference']+sign*math.radians(degree)
            self.canvas.create_line(px+27*math.cos(angle),py-27*math.sin(angle),
                px+48*math.cos(angle),py-48*math.sin(angle),fill='#a6a284',dash=(2,3),tags='angle_hint')
            self.canvas.create_text(px+65*math.cos(angle),py-65*math.sin(angle),text=f'{degree}°',
                fill='#85866f',font=('TkDefaultFont',8),tags='angle_hint')
        self.canvas.create_text(px+8,py+24,anchor='nw',text=f"{math.degrees(abs(state['angle'])):.1f}°",
            fill='#704b18',font=('TkDefaultFont',9,'bold'),tags='angle_hint')

    def world_bounds(self):
        # Keep the viewport fitted to the current green work area.
        lawn = self.active_lawn()
        return (
            min(p[0] for p in lawn),
            min(p[1] for p in lawn),
            max(p[0] for p in lawn),
            max(p[1] for p in lawn),
        )

    def active_lawn(self):
        return tuple(tuple(p) for p in (self.ros_lawn or LAWN))

    def update_parameter_states(self, reset_unsupported=False):
        mode = self.param_vars.get('planning_mode')
        mode = mode.get() if mode else self.parameters.get('planning_mode', 'row_sweep')
        def rawval(name):
            return self.param_vars[name].get()
        points = self.session.points
        rectangle = len(points) < 3 or (len(points) == 4 and all(
            abs((points[(i+1)%4][0]-points[i][0])*(points[(i+2)%4][0]-points[(i+1)%4][0])+
                (points[(i+1)%4][1]-points[i][1])*(points[(i+2)%4][1]-points[(i+1)%4][1]))
            <= 1e-6*max(1., math.dist(points[i][:2], points[(i+1)%4][:2])*
                         math.dist(points[(i+1)%4][:2], points[(i+2)%4][:2])) for i in range(4)))
        self._parameter_disabled_reasons = {}
        for name, spec in PARAMETERS.items():
            supported = spec['status'] == 'active' and mode in spec['modes']
            if not supported and reset_unsupported:
                value = spec['default']
                self.param_vars[name].set(
                    json.dumps(value, ensure_ascii=False)
                    if isinstance(value, (list, dict, bool))
                    else str(value)
                )
            reason = ''
            if name in ('start_edge_index', 'start_edge_fraction', 'start_heading_mode') and rawval('start_source') != 'boundary_anchor':
                reason = '仅边界锚点起点使用此项。'
            elif name == 'start_heading_rad' and (rawval('start_source') != 'boundary_anchor' or rawval('start_heading_mode') != 'specified'):
                reason = '仅边界锚点的指定航向使用此项。'
            elif name == 'specified_start_xyyaw' and rawval('start_source') != 'specified_pose':
                reason = '请先选择手工指定起点位姿。'
            elif name == 'specified_goal_xyyaw' and rawval('goal_mode') != 'specified_pose':
                reason = '请先选择指定终点位姿。'
            elif name == 'border_laps' and rawval('border_finish').lower() != 'true':
                reason = '开启边缘补扫后使用此项。'
            elif name == 'travel_clockwise' and mode != 'spiral' and rawval('border_finish').lower() != 'true':
                reason = '环绕路线或边缘补扫使用此项。'
            elif name in ('row_order', 'row_skip_count', 'row_group_size') and not rectangle:
                reason = '一般多边形目前采用自动安全连接排序；指定行序尚未接入。'
            elif name == 'row_skip_count' and rawval('row_order') != 'skip':
                reason = '仅跳行顺序使用此项。'
            elif name == 'row_group_size' and rawval('row_order') != 'grouped':
                reason = '仅分组顺序使用此项。'
            self._parameter_disabled_reasons[name] = reason or (
                '车辆标定配置，只读。' if spec['status'] == 'readonly' else
                '尚未接入，不参与规划。' if spec['status'] == 'planned' else
                '当前路线方式不使用此项。' if not supported else '')
            supported = supported and not reason
            for widget_map in (self.param_widgets, self.param_drawer_widgets):
                widget = widget_map.get(name)
                if widget is None:
                    continue
                try:
                    widget.configure(
                        state=('readonly' if spec.get('choices') or spec['type'] == 'bool' else 'normal') if supported else 'disabled'
                    )
                except tk.TclError:
                    pass

    def draw_map(self):
        if not hasattr(self, 'canvas'):
            return
        c = self.canvas
        w = max(c.winfo_width(), 80)
        h = max(c.winfo_height(), 80)
        c.delete('all')
        self._visible_path_points = []
        c.configure(background=UI_COLORS['map'])
        bounds = self.world_bounds()
        if bounds != self.map_bounds:
            self.map_bounds = bounds
            self.viewport.set_world_bounds(bounds, w, h, preserve_view=self.viewport.initialized)
        else:
            self.viewport.resize(w, h, preserve_view=True)
        xy = self.viewport.world_to_canvas
        selected = self.candidates.selection() if hasattr(self, 'candidates') else ()
        route_indices = [int(i) for i in selected] if selected else list(range(len(self.routes)))
        lawn_points = self.active_lawn()
        lawn = [xy(p) for p in lawn_points]

        # Subtle world metric background grid
        if self.show_map_grid.get():
            try:
                wx0, wy1 = self.viewport.canvas_to_world((0, 0))
                wx1, wy0 = self.viewport.canvas_to_world((w, h))
                span = max(abs(wx1 - wx0), abs(wy1 - wy0), 1.0)
                step = 1.0
                for candidate in (0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0):
                    if span / candidate <= 14:
                        step = candidate
                        break
                gx = math.floor(min(wx0, wx1) / step) * step
                while gx <= max(wx0, wx1):
                    px, _ = xy((gx, 0))
                    is_axis = abs(gx) < 1e-6
                    c.create_line(px, 0, px, h, fill='#cbd5c8' if is_axis else '#dfe6dc',
                                  width=1.5 if is_axis else 1, tags='map_grid')
                    if 40 < px < w - 20:
                        c.create_text(px + 2, h - 14, text=f'{gx:g}m', fill='#7b8a78',
                                      font=('TkDefaultFont', 7), anchor='sw', tags='map_grid')
                    gx += step
                gy = math.floor(min(wy0, wy1) / step) * step
                while gy <= max(wy0, wy1):
                    _, py = xy((0, gy))
                    is_axis = abs(gy) < 1e-6
                    c.create_line(0, py, w, py, fill='#cbd5c8' if is_axis else '#dfe6dc',
                                  width=1.5 if is_axis else 1, tags='map_grid')
                    if 54 < py < h - 30:
                        c.create_text(6, py - 2, text=f'{gy:g}m', fill='#7b8a78',
                                      font=('TkDefaultFont', 7), anchor='sw', tags='map_grid')
                    gy += step
            except Exception:
                pass

        if self.show_lawn_layer.get():
            try:
                from PIL import Image, ImageDraw, ImageTk

                texture_path = Path(__file__).resolve().parent / 'maps' / 'grass.png'
                if self._lawn_source_image is None:
                    with Image.open(texture_path) as source:
                        self._lawn_source_image = source.convert('RGB')
                min_world_x = min(p[0] for p in lawn_points)
                max_world_x = max(p[0] for p in lawn_points)
                min_world_y = min(p[1] for p in lawn_points)
                max_world_y = max(p[1] for p in lawn_points)
                left_top = xy((min_world_x, max_world_y))
                right_bottom = xy((max_world_x, min_world_y))
                x0, y0 = min(left_top[0], right_bottom[0]), min(left_top[1], right_bottom[1])
                pixel_width = max(1, min(4096, int(math.ceil(max(p[0] for p in lawn) - x0))))
                pixel_height = max(1, min(4096, int(math.ceil(max(p[1] for p in lawn) - y0))))
                relative_polygon = tuple((round(px - x0, 2), round(py - y0, 2)) for px, py in lawn)
                photo_key = (pixel_width, pixel_height, relative_polygon)
                if photo_key != self._lawn_photo_key:
                    resampling = getattr(Image, 'Resampling', Image)
                    texture = self._lawn_source_image.resize((pixel_width, pixel_height), resampling.LANCZOS)
                    mask = Image.new('L', (pixel_width, pixel_height), 0)
                    ImageDraw.Draw(mask).polygon(relative_polygon, fill=255)
                    texture.putalpha(mask)
                    self._lawn_photo = ImageTk.PhotoImage(texture, master=self.root)
                    self._lawn_photo_key = photo_key
                c.create_image(x0, y0, anchor='nw', image=self._lawn_photo, tags='map_texture')
                c.create_polygon(
                    *[v for p in lawn for v in p],
                    fill='',
                    outline='#3f7139',
                    width=2,
                    tags='map_background',
                )
            except (ImportError, OSError, ValueError, tk.TclError):
                c.create_polygon(
                    *[v for p in lawn for v in p],
                    fill=UI_COLORS['lawn'],
                    outline='#3f7139',
                    width=2,
                    tags='map_background',
                )

        # Boundary diagnostics for highlighting problem vertices and edges
        diag = self._last_diagnosis
        problem_pts = set(diag.get('problem_points', ())) if diag else set()
        problem_edges = set()
        if diag:
            for e_item in diag.get('problem_edges', ()):
                if isinstance(e_item, (tuple, list)) and len(e_item) == 2:
                    problem_edges.add((int(e_item[0]), int(e_item[1])))
                elif isinstance(e_item, int) and self.session.points:
                    problem_edges.add((e_item, (e_item + 1) % len(self.session.points)))

        if self.show_field_layer.get():
            pts_world = self.session.points
            if len(pts_world) >= 3:
                pts = [xy(p) for p in pts_world] + [xy(pts_world[0])]
                has_err = bool(diag and not diag.get('valid', True))
                fill_color = '#fca5a5' if has_err else '#d9b85a'
                c.create_polygon(
                    *[v for p in pts for v in p], fill=fill_color, stipple='gray25' if has_err else 'gray50',
                    outline='', tags='field_fill',
                )
            if len(pts_world) >= 2:
                edge_count = len(pts_world) if len(pts_world) >= 3 else len(pts_world) - 1
                for i in range(edge_count):
                    j = (i + 1) % len(pts_world)
                    pa, pb = xy(pts_world[i]), xy(pts_world[j])
                    is_bad = (i, j) in problem_edges or (j, i) in problem_edges
                    c.create_line(
                        pa[0], pa[1], pb[0], pb[1],
                        fill='#dc2626' if is_bad else '#90651f',
                        width=3.5 if is_bad else 2.2,
                        dash=(6, 3) if is_bad else (),
                        tags='field_boundary',
                    )
                    if is_bad:
                        mx, my = (pa[0] + pb[0]) * 0.5, (pa[1] + pb[1]) * 0.5
                        c.create_text(mx, my - 10, text=f'问题边 P{i+1}-P{j+1}',
                                      fill='#b91c1c', font=('TkDefaultFont', 8, 'bold'), tags='field_diag')
            for i, p in enumerate(pts_world):
                x, y = xy(p)
                is_sel = self._selected_boundary_index == i
                is_bad_pt = i in problem_pts
                if is_sel:
                    c.create_oval(x - 10, y - 10, x + 10, y + 10,
                                  fill='', outline='#2563eb', width=2.5, tags='field_vertex_sel')
                if is_bad_pt:
                    c.create_oval(x - 9, y - 9, x + 9, y + 9,
                                  fill='#fee2e2', outline='#dc2626', width=2, tags='field_diag')
                r = 6 if is_sel else 5
                fill_pt = '#dc2626' if is_bad_pt else ('#dbeafe' if is_sel else '#fff0a1')
                out_pt = '#7f1d1d' if is_bad_pt else ('#1d4ed8' if is_sel else '#6b4b1c')
                c.create_oval(x - r, y - r, x + r, y + r, fill=fill_pt, outline=out_pt, width=1.5)
                c.create_text(
                    x + 12, y - 12, text=f'P{i + 1}',
                    fill='#b91c1c' if is_bad_pt else ('#1d4ed8' if is_sel else '#17232b'),
                    font=('TkDefaultFont', 8, 'bold' if (is_sel or is_bad_pt) else 'normal'),
                )
            if diag and diag.get('issues'):
                first_issue = diag['issues'][0]
                if isinstance(first_issue, dict):
                    issue_msg = first_issue.get('message', '')
                else:
                    issue_msg = str(first_issue)
                if issue_msg and pts_world:
                    cx = sum(xy(p)[0] for p in pts_world) / len(pts_world)
                    cy = sum(xy(p)[1] for p in pts_world) / len(pts_world)
                    c.create_text(cx, cy, text=f'⚠ {issue_msg[:40]}', fill='#991b1b',
                                  font=('TkDefaultFont', 9, 'bold'), tags='field_diag')

        if self.show_field_layer.get() and not self.show_route_points.get():
            for i in route_indices:
                if i >= len(self.routes):
                    continue
                route = self.routes[i]
                for segment in route_segments(route):
                    pts = [xy(p) for p in segment['points']]
                    if len(pts) > 1:
                        kind = segment.get('kind', 'WORK')
                        if kind == 'TRANSIT':
                            seg_color, seg_width, seg_dash = LAYER_COLORS['transit'], 2.2, (6, 4)
                        elif kind == 'WORK':
                            seg_color, seg_width, seg_dash = LAYER_COLORS['work'], 3.0, ()
                        else:
                            seg_color, seg_width, seg_dash = '#64748b', 2.4, (3, 3)
                        c.create_line(
                            *[v for p in pts for v in p],
                            fill=seg_color,
                            width=seg_width,
                            dash=seg_dash,
                            smooth=False,
                            tags='route_layer',
                        )
                # Direction cues and start/end markers
                points = list(zip(route.get('x', []), route.get('y', [])))
                headings = route.get('yaw', [])
                stride = max(1, len(points) // 10)
                for point_index in range(stride, min(len(points) - 1, len(headings)), stride):
                    x, y = xy(points[point_index])
                    angle = headings[point_index]
                    c.create_line(
                        x - 5 * math.cos(angle), y + 5 * math.sin(angle),
                        x + 8 * math.cos(angle), y - 8 * math.sin(angle),
                        fill='#fff5dc', width=1.5, arrow='last',
                        arrowshape=(6, 7, 3), tags='route_direction',
                    )
                if points:
                    sx, sy = xy(points[0])
                    ex, ey = xy(points[-1])
                    c.create_oval(sx - 8, sy - 8, sx + 8, sy + 8, fill='#0f766e', outline='white', width=1.5, tags='route_endpoint')
                    c.create_text(sx, sy, text='起', fill='white', font=('TkDefaultFont', 7, 'bold'), tags='route_endpoint')
                    c.create_oval(ex - 8, ey - 8, ex + 8, ey + 8, fill='#b42318', outline='white', width=1.5, tags='route_endpoint')
                    c.create_text(ex, ey, text='终', fill='white', font=('TkDefaultFont', 7, 'bold'), tags='route_endpoint')
            for _index, frame, points in self.ros_routes:
                if frame == 'world' and len(points) > 1:
                    pixels = [xy(point) for point in points]
                    c.create_line(
                        *[v for p in pixels for v in p],
                        fill=LAYER_COLORS['work'],
                        width=2,
                        dash=(),
                        tags='ros_route_layer',
                    )
        if self.show_route_points.get():
            for i in route_indices:
                if i >= len(self.routes):
                    continue
                route = self.routes[i]
                route_name = route.get('display_name', f'割草路径_{i + 1}')
                route_id = route.get('id', i)
                for point_index, point in enumerate(self._route_points(route)):
                    self._draw_path_point(route_name, 'local', route_id, point_index, point, xy)
            for index, frame, points in self.ros_routes:
                if frame == 'world':
                    for point_index, point in enumerate(points):
                        self._draw_path_point(
                            f'ROS 路径_{index}', 'ros', index, point_index, point, xy
                        )
        if self.pose:
            x, y = xy(self.pose)
            c.create_oval(x - 7, y - 7, x + 7, y + 7, fill='#0ea5e9', outline='white', width=2, tags='robot_pose')
        self._draw_boundary_angle_hint()
        self._draw_selected_path_point_info(w, h)
        self._draw_map_overlays(w, h)
        self._update_footer_telemetry()

    def _update_workflow_state(self):
        pts = len(self.session.points)
        running = self._planning_state in ('running', 'cancelling')
        if pts >= 2:
            try:
                self._last_diagnosis = diagnose_polygon(self.session.points, lawn=self.active_lawn())
            except Exception:
                self._last_diagnosis = None
        else:
            self._last_diagnosis = None

        gate_reason = ''
        can_plan = False
        if running:
            gate_reason = '当前正在计算中，请等待完成或先点击“取消本次规划”。'
        elif pts < 3:
            gate_reason = '请先输入至少 3 个有序边界点。'
        elif self._last_diagnosis and not self._last_diagnosis.get('valid', True):
            first = self._last_diagnosis['issues'][0]
            msg = first['message'] if isinstance(first, dict) else str(first)
            gate_reason = f'几何检查未通过：{msg}'
        elif not self.session.confirmed or not self.confirmed_id:
            gate_reason = '请先点击“1 检查多边形”通过校验后再生成候选路线。'
        elif self._params_outdated_routes and self.routes:
            can_plan = True
            gate_reason = '参数已变更；点击“生成候选路线”将基于新参数重新规划。'
        else:
            can_plan = True
            if self._boundary_outdated_routes and self.routes:
                gate_reason = '边界已变更，旧候选路线已过期。'

        if hasattr(self, 'plan_btn'):
            self.plan_btn.configure(state='normal' if can_plan else 'disabled')
        if hasattr(self, 'cancel_plan_btn'):
            self.cancel_plan_btn.configure(state='normal' if self._planning_state == 'running' else 'disabled')
        if hasattr(self, 'view_candidates_btn'):
            has_routes = bool(self.routes)
            self.view_candidates_btn.configure(state='normal' if has_routes else 'disabled')
        if hasattr(self, '_plan_gate_reason'):
            self._plan_gate_reason.set(gate_reason)
        if hasattr(self, '_wf_state_var'):
            if self._planning_state == 'cancelling':
                self._wf_state_var.set('当前：已请求取消，等待规划进程安全退出…')
            elif self._planning_state == 'running':
                self._wf_state_var.set('当前：正在后台生成候选路线（界面仍可操作）')
            elif pts < 3:
                self._wf_state_var.set(f'当前：已录 {pts}/3 个点，待继续添加边界点')
            elif self._last_diagnosis and not self._last_diagnosis.get('valid', True):
                self._wf_state_var.set(f"当前：几何异常（{len(self._last_diagnosis.get('issues', []))} 项问题），请在地图上修正")
            elif self.session.confirmed and self.confirmed_id:
                self._wf_state_var.set('当前：检查已通过，可点击“3 生成候选路线”')
            else:
                self._wf_state_var.set('当前：边界已就绪（待检查），请点击“1 检查多边形”')
        if hasattr(self, '_param_dirty_lbl'):
            if self._params_dirty or self._params_outdated_routes:
                self._param_dirty_lbl.configure(
                    text='● 有未保存或待重新规划的参数变更', fg=UI_COLORS['warning'],
                )
            else:
                self._param_dirty_lbl.configure(
                    text='● 参数草稿已同步', fg=UI_COLORS['field_ok'],
                )
        self._update_header_badges()
        self._update_footer_telemetry()

    def _stop_plan_elapsed(self):
        if self._plan_elapsed_job is not None:
            try:
                self.root.after_cancel(self._plan_elapsed_job)
            except tk.TclError:
                pass
            self._plan_elapsed_job = None
        if hasattr(self, 'progress_bar'):
            try:
                self.progress_bar.stop()
            except tk.TclError:
                pass

    def _schedule_plan_elapsed(self):
        if self.worker is None or self._planning_state not in ('running', 'cancelling'):
            return
        elapsed = time.monotonic() - self.worker_started
        timeout = max(1.0, float(self.worker_task['planning_parameters']['planning_timeout_s']))
        prefix = '已请求取消，等待进程退出' if self._planning_state == 'cancelling' else '正在规划候选路线'
        if self.progress_bar.cget('mode') == 'indeterminate':
            self.progress_stage_text.set(f'{prefix} · 已耗时 {elapsed:.1f}s / 预算 {timeout:.0f}s')
        self._plan_elapsed_job = self.root.after(250, self._schedule_plan_elapsed)

    def _restore_previous_success(self):
        if self._last_successful_routes:
            self.routes = list(self._last_successful_routes)
            self.result_task = self._last_successful_snapshot
            self.current_index_path = self._last_successful_index
            self.populate_candidates()
            return True
        return False

    def changed(self, text):
        if self._planning_state in ('running', 'cancelling'):
            self.cancel_plan(silent=True)
        self.session._invalidate()
        self.confirmed_id = ''
        self._field_dirty = True
        if self.routes or self._last_successful_routes:
            self._boundary_outdated_routes = True
        self.loaded_experiment_path = None
        self.loaded_experiment = None
        self.point_list.delete(0, 'end')
        for i, p in enumerate(self.session.points, 1):
            self.point_list.insert('end', f'P{i}: ({p[0]:.3f}, {p[1]:.3f}) m')
        if self._selected_boundary_index is not None and 0 <= self._selected_boundary_index < len(self.session.points):
            self.point_list.selection_set(self._selected_boundary_index)
            self.point_list.see(self._selected_boundary_index)
        elif self.session.points:
            self.point_list.see('end')
        self.preview_text.set(text)
        self.status.set(text)
        self.update_parameter_states()
        self._update_workflow_state()
        if hasattr(self, '_update_route_context_banner'):
            self._update_route_context_banner()
        self.draw_map()
        self.save_draft()

    def save_draft(self):
        value = self.session.snapshot()
        value.update(
            self.identity,
            frame_id='world',
            planning_parameters=self.parameters,
            confirmed=False,
            confirmed_snapshot_id='',
            boundary_type='ordered_polygon',
            draft_updated_unix_time_s=time.time(),
        )
        try:
            atomic_json(self.draft_path, value)
        except (OSError, TypeError, ValueError) as exc:
            self.status.set('草稿自动保存失败：' + str(exc))

    def _commit_parameter_draft(self, notify=False):
        try:
            from mower_field_capture.planning_parameters import parse_value, snapshot_id

            proposed = validate_parameters(
                {name: parse_value(PARAMETERS[name], var.get()) for name, var in self.param_vars.items()}
            )
        except (ValueError, TypeError):
            return False
        changed = proposed != self.parameters
        if changed:
            self.parameters = proposed
            self._params_dirty = True
            if self._last_run_params is not None and proposed != self._last_run_params:
                self._params_outdated_routes = True
            if self.session.fit is not None and self.session.confirmed and len(self.session.points) >= 3:
                self.confirmed_id = snapshot_id(boundary_id(self.session.points), self.parameters)
            self._update_workflow_state()
            if hasattr(self, '_refresh_parameter_view') and self._current_page == 'parameters':
                self._refresh_parameter_view()
            if hasattr(self, '_update_route_context_banner'):
                self._update_route_context_banner()
            self.draw_map()
            self.save_draft()
            if notify:
                self._set_status_quiet('参数草稿已自动保存（未覆盖已生成的历史结果）。')
        return True

    def _hide_progress(self):
        self._stop_plan_elapsed()
        if self._progress_frame is not None and self._progress_frame.winfo_manager():
            self._progress_frame.pack_forget()

    def preview(self):
        """Check polygon geometry and directly mark it ready for planning."""
        self.close_param_draft_drawer()
        diag = None
        if self.session.points:
            diag = diagnose_polygon(self.session.points, lawn=self.active_lawn())
            self._last_diagnosis = diag
        try:
            result = self.session.preview()
            self.validate_in_lawn()
            from mower_field_capture.planning_parameters import parse_value, snapshot_id

            proposed = validate_parameters(
                {name: parse_value(PARAMETERS[name], var.get()) for name, var in self.param_vars.items()}
            )
            self.parameters = proposed
            self.session.confirm()
            self.confirmed_id = snapshot_id(boundary_id(self.session.points), self.parameters)
        except ValueError as exc:
            self._update_workflow_state()
            self.draw_map()
            detail = str(exc)
            if diag and diag.get('issues'):
                detail = '\n'.join(
                    f"• {item['message'] if isinstance(item, dict) else item}"
                    for item in diag['issues']
                )
            messagebox.showerror('地块检查失败', detail)
            return
        self.identity['field_name'] = self.name.get().strip() or '未命名地块'
        self._boundary_outdated_routes = False
        warn_count = len(diag.get('warnings', ())) if diag else 0
        warn_suffix = f'（含 {warn_count} 条几何提醒）' if warn_count else ''
        msg = f'检查通过{warn_suffix}：{len(result.points)} 点；面积 {result.area:.2f} m²；周长 {result.perimeter:.2f} m。可生成候选路线。'
        self.preview_text.set(msg)
        self.param_hint.set(msg)
        self.status.set(msg)
        self._hide_progress()
        self.progress_value.set(0.0)
        self.progress_stage_text.set('')
        self._update_workflow_state()
        self.draw_map()
        self.save_draft()

    def on_parameter_edit(self, *_args):
        if getattr(self, 'suspend_parameter_trace', False):
            return
        self._commit_parameter_draft(notify=True)
        if hasattr(self, 'param_widgets'):
            self.update_parameter_states()

    def apply_parameters(self):
        try:
            from mower_field_capture.planning_parameters import parse_value, snapshot_id

            proposed = validate_parameters(
                {name: parse_value(PARAMETERS[name], var.get()) for name, var in self.param_vars.items()}
            )
        except (ValueError, TypeError) as exc:
            messagebox.showerror('参数无效', str(exc))
            return
        changed = proposed != self.parameters
        if changed:
            self.parameters = proposed
            if self._last_run_params is not None and proposed != self._last_run_params:
                self._params_outdated_routes = True
            if self.session.fit is not None and self.session.confirmed and len(self.session.points) >= 3:
                self.confirmed_id = snapshot_id(boundary_id(self.session.points), self.parameters)
        self._params_dirty = False
        self.update_parameter_states()
        self._update_workflow_state()
        if hasattr(self, '_refresh_parameter_view'):
            self._refresh_parameter_view()
        if hasattr(self, '_update_route_context_banner'):
            self._update_route_context_banner()
        self.draw_map()
        self.status.set('参数草稿已保存并应用。' + ('（与上次规划参数不同，请重新生成路线。）' if self._params_outdated_routes else ''))
        self.param_hint.set('参数草稿已保存并应用；可运行检查多边形或生成候选路线。')
        self.save_draft()

    def confirm_snapshot(self):
        """Compatibility alias: check polygon and ready state in one step."""
        self.preview()

    def plan(self):
        if self._planning_state in ('running', 'cancelling'):
            self._set_status_quiet('已有规划任务在执行中，请勿重复启动。')
            return
        self.close_param_draft_drawer()
        try:
            if not self.session.confirmed or not self.confirmed_id:
                raise ValueError('请先运行“1 检查多边形”。')
            from mower_field_capture.planning_parameters import parse_value, snapshot_id

            proposed = validate_parameters(
                {name: parse_value(PARAMETERS[name], var.get()) for name, var in self.param_vars.items()}
            )
            self.parameters = proposed
            self.confirmed_id = snapshot_id(boundary_id(self.session.points), self.parameters)
            if self.parameters['start_source'] == 'current_pose' and (
                self.pose is None
                or self.pose_received_at is None
                or time.monotonic() - self.pose_received_at > 2.0
            ):
                raise ValueError('当前 ROS 位姿超过 2 秒未更新；请恢复定位，或改用指定起点/边界起点。')
            self.validate_in_lawn()
            self.generation += 1
            map_snapshot = self.map_snapshot()
            task = task_snapshot(
                self.session.points, self.parameters, self.identity, self.generation, self.pose, map_snapshot
            )
            if task['confirmed_snapshot_id'] != self.confirmed_id:
                raise ValueError('地块或参数已变化，请重新运行“1 检查多边形”。')
            task['experiment_root'] = str(self.data_directory / 'standalone_experiments')
            task['map_snapshot'] = map_snapshot
            context = multiprocessing.get_context('spawn')
            self.worker_pipe, child = context.Pipe(duplex=False)
            self.worker = context.Process(target=planning_worker, args=(child, task), daemon=True)
            self.worker_task = task
            self.worker_started = time.monotonic()
            self._last_run_params = json.loads(json.dumps(self.parameters))
            self._cancel_requested = False
            self._planning_state = 'running'
            self.worker.start()
            child.close()
        except Exception as exc:
            if 'child' in locals():
                child.close()
            self._planning_state = 'failed'
            self._update_workflow_state()
            messagebox.showerror('规划失败', str(exc))
            return
        self.progress_bar.configure(mode='indeterminate')
        self.progress_bar.start(14)
        self.progress_value.set(0.0)
        self.progress_stage_text.set('正在启动规划进程…')
        if self._progress_frame is not None and not self._progress_frame.winfo_manager():
            self._progress_frame.pack(fill='x', pady=(4, 0))
        self.status.set('正在后台生成候选路线；界面仍可交互，可随时取消。')
        self._update_workflow_state()
        self._schedule_plan_elapsed()
        self.root.after(100, self.poll_plan)

    def poll_plan(self):
        if self.worker is None:
            return
        try:
            elapsed = time.monotonic() - self.worker_started
            timeout = max(1.0, float(self.worker_task['planning_parameters']['planning_timeout_s']))
            while self.worker_pipe.poll():
                task = self.worker_task
                result = self.worker_pipe.recv()
                if (
                    isinstance(result, dict)
                    and ('progress' in result or 'stage' in result or 'route_index' in result)
                    and 'index_file' not in result
                    and 'error' not in result
                ):
                    if 'progress' in result:
                        self.progress_bar.stop()
                        self.progress_bar.configure(mode='determinate')
                        self.progress_value.set(max(0.0, min(99.0, float(result['progress']))))
                    if result.get('route_index'):
                        self.progress_stage_text.set(
                            f"已生成候选 #{result['route_index']} · 已耗时 {elapsed:.1f}s"
                        )
                    elif result.get('stage'):
                        self.progress_stage_text.set(f"{result['stage']} · 已耗时 {elapsed:.1f}s")
                    continue
                was_cancel = self._cancel_requested
                self._stop_plan_elapsed()
                self._terminate_worker()
                if was_cancel:
                    self._planning_state = 'cancelled'
                    self._cancel_requested = False
                    self._hide_progress()
                    self._restore_previous_success()
                    self._update_workflow_state()
                    self.status.set('已取消本轮规划；已保留上次成功结果。')
                    return
                if 'error' in result:
                    raise ValueError(result['error'])
                if task['confirmed_snapshot_id'] != self.confirmed_id:
                    self._planning_state = 'cancelled'
                    self._hide_progress()
                    self._update_workflow_state()
                    self._set_status_quiet('地块或参数在计算期间已变更，已忽略过期结果。')
                    return
                index = Path(result['index_file'])
                if index.parent.parent.resolve() != (self.data_directory / 'standalone_experiments').resolve():
                    raise ValueError('规划器返回的历史路径不在当前实验库中。')
                self._hide_progress()
                self.progress_value.set(0.0)
                self.progress_stage_text.set('')
                self._planning_state = 'done'
                self._params_outdated_routes = False
                self._boundary_outdated_routes = False
                self._params_dirty = False
                self.load_experiment_path(index, from_current_run=True)
                self.result_task = task
                self.current_index_path = index
                self._last_successful_snapshot = task
                self._last_successful_routes = list(self.routes)
                self._last_successful_index = index
                self._update_workflow_state()
                self.refresh_experiments()
                self.status.set(f'规划完成（耗时 {elapsed:.1f}s），共生成 {len(self.routes)} 条候选；点击“查看本次候选”对比预览。')
                return
            if elapsed > timeout:
                self._terminate_worker()
                self._hide_progress()
                self._planning_state = 'timeout'
                self._restore_previous_success()
                self._update_workflow_state()
                self.status.set(f'规划超出预算 {timeout:.0f}s，已中止；已保留上次成功结果。')
                return
            if not self.worker.is_alive():
                if self._cancel_requested:
                    self._terminate_worker()
                    self._hide_progress()
                    self._planning_state = 'cancelled'
                    self._cancel_requested = False
                    self._restore_previous_success()
                    self._update_workflow_state()
                    self.status.set('规划进程已退出（已取消）；已保留上次成功结果。')
                    return
                raise ValueError('规划进程异常退出但未返回有效结果。')
        except (OSError, ValueError, EOFError) as exc:
            self._terminate_worker()
            self._hide_progress()
            self.progress_value.set(0.0)
            self.progress_stage_text.set('')
            self._planning_state = 'failed'
            self._restore_previous_success()
            self._update_workflow_state()
            self.status.set('规划失败（已保留上次成功结果）：' + str(exc))
            return
        self.root.after(100, self.poll_plan)

    def _terminate_worker(self):
        if self.worker is not None:
            try:
                if self.worker.is_alive():
                    self.worker.terminate()
                self.worker.join(timeout=0.6)
                self.worker.close()
            except Exception:
                pass
            self.worker = None
        if self.worker_pipe is not None:
            try:
                self.worker_pipe.close()
            except Exception:
                pass
            self.worker_pipe = None

    def cancel_plan(self, silent=False):
        if self.worker is None:
            self._hide_progress()
            self.progress_value.set(0.0)
            self.progress_stage_text.set('')
            if self._planning_state in ('running', 'cancelling'):
                self._planning_state = 'cancelled'
            self._update_workflow_state()
            return
        if silent:
            self._terminate_worker()
            self._hide_progress()
            self._cancel_requested = False
            self._planning_state = 'idle'
            self._update_workflow_state()
            return
        # Request graceful cancel and confirm exit before reporting "已取消"
        self._cancel_requested = True
        self._planning_state = 'cancelling'
        self._update_workflow_state()
        self.status.set('已请求取消规划，正在等待后台进程安全退出…')
        try:
            if self.worker.is_alive():
                self.worker.terminate()
        except Exception:
            pass
        if not self.worker.is_alive():
            self._terminate_worker()
            self._hide_progress()
            self._cancel_requested = False
            self._planning_state = 'cancelled'
            self._restore_previous_success()
            self._update_workflow_state()
            self.status.set('已取消本轮规划；已保留上次成功结果。')

    def close(self):
        self.cancel_plan(silent=True)
        if self.ros_preview is not None:
            self.ros_preview.close()
            self.ros_preview = None
        self.root.destroy()

    def _format_candidate_row(self, route, source_label):
        e = route.get('evaluation', {})
        def num(val):
            return f'{val:.1f}' if isinstance(val, (int, float)) and math.isfinite(val) else '-'
        feasible = route.get('feasible')
        issues = route.get('issues') or []
        warnings = e.get('warnings') or route.get('warnings') or []
        if feasible is True:
            state_label = '警告' if warnings else '通过'
            tag = 'warn' if warnings else 'pass'
        elif feasible is False:
            state_label = '拒绝'
            tag = 'fail'
        else:
            state_label = '未检查'
            tag = 'history'
        note = ''
        if issues:
            note = str(issues[0])[:18]
        elif warnings:
            note = str(warnings[0])[:18]
        elif e.get('ackermann_geometry_passed') is True:
            note = '阿克曼几何通过'
        elif e.get('ackermann_geometry_passed') is False:
            note = '几何待核验'
        elif source_label == '历史':
            note = '只读历史记录'
        row_tag = tag if source_label != '历史' or tag == 'fail' else 'history'
        return (
            (
                route.get('display_name', '候选路线'),
                source_label,
                state_label,
                num(e.get('whole_field_coverage_percent')),
                num(e.get('safe_interior_coverage_percent')),
                num(route.get('length_m')),
                num(e.get('transit_length_m')),
                str(len(self._route_points(route))),
                num(e.get('estimated_time_s')),
                note or '—',
            ),
            row_tag,
        )

    def _update_candidate_table_chrome(self):
        if hasattr(self, '_cand_empty_overlay'):
            if self.routes:
                self._cand_empty_overlay.place_forget()
            else:
                self._cand_empty_overlay.place(relx=0.5, rely=0.54, anchor='center')
        if hasattr(self, '_cand_note_bar'):
            signatures = []
            for r in self.routes:
                e = r.get('evaluation', {})
                signatures.append((
                    round(float(e.get('whole_field_coverage_percent', -1) or -1), 1),
                    round(float(e.get('safe_interior_coverage_percent', -1) or -1), 1),
                    round(float(r.get('length_m', -1) or -1), 1),
                    len(self._route_points(r)),
                ))
            dup_warning = len(signatures) >= 2 and len(set(signatures)) < len(signatures)
            if dup_warning:
                self._cand_note_var.set('提示：存在两条或以上候选路线的覆盖率/长度/点数完全相同，建议切换到“矢量检查”或叠加对比差异。')
                if not self._cand_note_bar.winfo_manager():
                    self._cand_note_bar.pack(fill='x', side='bottom')
            elif self._boundary_outdated_routes or self._params_outdated_routes:
                reason = '边界' if self._boundary_outdated_routes else '参数'
                self._cand_note_var.set(f'⚠ 当前{reason}已修改，表格中仍为旧结果；请重新生成候选路线以匹配当前配置。')
                if not self._cand_note_bar.winfo_manager():
                    self._cand_note_bar.pack(fill='x', side='bottom')
            elif self._cand_note_bar.winfo_manager():
                self._cand_note_bar.pack_forget()

    def populate_candidates(self, source_label='本次'):
        self.candidates.delete(*self.candidates.get_children())
        self._route_compare_mode = False
        self._route_png_images.clear()
        self._route_png_render_signature = None
        for i, route in enumerate(self.routes):
            values, tag = self._format_candidate_row(route, source_label)
            self.candidates.insert('', 'end', iid=str(i), values=values, tags=(tag,))
        self._update_candidate_table_chrome()
        if hasattr(self, '_update_route_context_banner'):
            self._update_route_context_banner()
        first = next((i for i, route in enumerate(self.routes) if route.get('feasible')), 0)
        if self.routes:
            self.candidates.selection_set(str(first))
            self.select_route()
        else:
            self._refresh_route_png_panel()
            if hasattr(self, '_render_vector_route_preview') and self._route_view_mode == 'vector':
                self._render_vector_route_preview()
        self._update_workflow_state()
        self.draw_map()

    def select_route(self, _event=None):
        selected = self.candidates.selection()
        if not selected:
            self._refresh_route_png_panel()
            if hasattr(self, '_render_vector_route_preview') and self._route_view_mode == 'vector':
                self._render_vector_route_preview()
            return
        route_index = int(selected[0])
        if route_index >= len(self.routes):
            return
        route = self.routes[route_index]
        route_key = ('local', str(route.get('id', route_index)))
        if self._selected_path_point is not None and self._selected_path_point[:2] != route_key:
            self._selected_path_point = None
        if len(selected) == 1:
            self._route_compare_mode = False
        e = route.get('evaluation', {})
        def metric(key, unit=''):
            value = e.get(key)
            return f'{value:.1f}{unit}' if isinstance(value, (int, float)) and math.isfinite(value) else '未记录'
        source_tag = '历史实验' if self.loaded_experiment_path is not None else '本次规划'
        self.metric_text.set(
            f"{route.get('display_name', '候选路线')}（{source_tag} · 规划等效估算）\n"
            f"整块覆盖 {metric('whole_field_coverage_percent', '%')} / 安全内区 {metric('safe_interior_coverage_percent', '%')}\n"
            f"漏覆盖 {metric('whole_field_uncovered_area_m2', ' m²')} / 重复 {metric('whole_field_repeated_area_m2', ' m²')}\n"
            f"作业 {metric('work_length_m', ' m')} / 转场 {metric('transit_length_m', ' m')} / 预计 {metric('estimated_time_s', ' s')}\n"
            f"路径点 {len(self._route_points(route))} 个 · "
            f"{'阿克曼几何通过' if e.get('ackermann_geometry_passed') else '阿克曼几何未确认'}\n"
            '说明：覆盖率为规划等效估算；跟踪未验收，同速后桥滑移未标定。'
        )
        if self.ros_preview is not None and route.get('feasible'):
            try:
                self.ros_preview.publish(route)
            except (ValueError, RuntimeError) as exc:
                self.status.set('ROS 预览发布失败：' + str(exc))
        self._refresh_route_png_panel()
        if hasattr(self, '_render_vector_route_preview') and self._route_view_mode == 'vector':
            self._render_vector_route_preview()
        self.draw_map()

    def show_route_details(self):
        selected = self.candidates.selection()
        if not selected:
            messagebox.showinfo('路线详情', '请先选择一条候选路线。')
            return
        route = self.routes[int(selected[0])]
        e = route.get('evaluation', {})
        def number(value, unit=' m'):
            return f'{value:.3f}{unit}' if isinstance(value, (int, float)) and math.isfinite(value) else '未记录'
        lines = [route.get('display_name', '候选路线'),
                 '评价为规划等效覆盖估算，不是实测割草率。',
                 '跟踪未验收；刚性同速后桥的转弯滑移尚未标定。', '',
                 f"等效作业宽度：{number(e.get('working_width_m'))}",
                 f"车辆配置宽度：{number(e.get('vehicle_width_m'))}"]
        if e.get('width_matches_vehicle') is False:
            lines.append('当前作业宽度与车宽不同；与其他实验比较前请统一评价条件。')
        lines.extend(['', '安全预留（各项有 max、参考点转换等关系，不是全部直接相加）：'])
        labels = [('boundary_offset', '用户边界安全距离'),
                  ('vehicle_sweep_radius', '车体保守扫掠半径'),
                  ('minimum_clearance', '最小净距'),
                  ('interpolation_padding', '连续采样保护余量'),
                  ('base_to_rear_reference', '车体中心至后桥参考点偏移'),
                  ('conservative_rear_reference_inset', '后桥参考点综合内缩'),
                  ('effective_headland', '行尾地头预留（沿扫描方向）'),
                  ('coverage_safe_inset', '覆盖评价内区内缩')]
        reserve = e.get('safety_reserve_m', {})
        lines.extend(f'  {label}：{number(reserve.get(key))}' for key, label in labels)
        lines.extend(['车体中心安全参考线是保守圆盘包络参考；不代表精确物理可达边界。',
                      '评价内区只改变覆盖率分母，不替代整车安全检查。', '', '评价与连接检查：'])
        for key, label, unit in [('whole_field_coverage_percent', '整块覆盖率', '%'),
                                 ('safe_interior_coverage_percent', '安全内区覆盖率', '%'),
                                 ('whole_field_uncovered_area_m2', '漏覆盖面积', ' m²'),
                                 ('whole_field_repeated_area_m2', '重复覆盖面积', ' m²'),
                                 ('estimated_time_s', '预计用时', ' s'),
                                 ('closure_position_error_m', '闭合位置误差', ' m'),
                                 ('closure_heading_error_rad', '闭合航向误差', ' rad'),
                                 ('requested_turn_radius_m', '请求转弯半径', ' m'),
                                 ('physical_min_radius_m', '物理最小转弯半径', ' m')]:
            lines.append(f'  {label}：{number(e.get(key), unit)}')
        lines.extend([f"问题：{', '.join(route.get('issues', [])) or '无预览拒绝项'}", '',
                      '路线分段（按执行顺序；长度参考车体中心 base_link）：',
                      '序号    类型    用途                 长度 / 点数'])
        for index, segment in enumerate(route_segments(route), 1):
            kind = {'WORK': '作业', 'TRANSIT': '转场'}.get(segment.get('kind'), '未分类')
            purpose = PURPOSE_LABELS.get(segment.get('purpose'), segment.get('purpose') or '未记录')
            points = segment.get('points', [])
            length = segment.get('length_m')
            if length is None and len(points) > 1:
                length = sum(math.dist(a[:2], b[:2]) for a, b in zip(points, points[1:]))
            lines.append(f'{index:03d}    {kind}    {purpose}    {number(length)} / {len(points)} 点')
        win = tk.Toplevel(self.root)
        win.title('路径分段与安全预留')
        win.geometry('820x650')
        scrollbar = ttk.Scrollbar(win, orient='vertical')
        scrollbar.pack(side='right', fill='y')
        body = tk.Text(win, wrap='word', padx=16, pady=12, yscrollcommand=scrollbar.set)
        body.pack(fill='both', expand=True)
        scrollbar.configure(command=body.yview)
        body.insert('1.0', '\n'.join(lines))
        body.configure(state='disabled')

    def toggle_ros_preview(self):
        if self.ros_preview is not None:
            self.ros_poll_generation += 1
            self.ros_preview.close()
            self.ros_preview = None
            self._ros_state = 'disconnected'
            self.ros_button.configure(text='连接 ROS 预览')
            self._update_header_badges()
            self.status.set('ROS 预览连接已关闭。')
            return
        self._ros_state = 'connecting'
        self._update_header_badges()
        try:
            from mower_field_capture.ros_preview_adapter import RosPreviewPublisher

            callbacks = {
                'map': self.on_ros_map,
                'pose': self.on_ros_pose,
                'routes': self.on_ros_routes,
                'status': self.on_ros_status,
            }
            self.ros_preview = RosPreviewPublisher(callbacks=callbacks)
            self._ros_state = 'connected'
            self.ros_button.configure(text='断开 ROS 预览')
            self.ros_poll_generation += 1
            poll_generation = self.ros_poll_generation
            selected = self.candidates.selection()
            if selected:
                self.select_route()
            self.root.after(50, self.poll_ros_preview, poll_generation)
            self._update_header_badges()
            self.status.set('已连接 ROS；仅发布所选路线预览，不发布车辆控制命令。')
        except Exception as exc:
            self.ros_preview = None
            self._ros_state = 'failed'
            self.ros_button.configure(text='连接 ROS 预览')
            self._update_header_badges()
            self.status.set('ROS 连接失败；独立规划仍可使用：' + str(exc))

    def poll_ros_preview(self, generation=None):
        generation = self.ros_poll_generation if generation is None else generation
        if self.ros_preview is None or generation != self.ros_poll_generation:
            return
        try:
            self.ros_preview.drain_callbacks()
        except Exception as exc:
            self._ros_state = 'failed'
            self._update_header_badges()
            self.status.set('ROS 状态读取失败：' + str(exc))
        if self.ros_preview is not None and generation == self.ros_poll_generation:
            self.root.after(50, self.poll_ros_preview, generation)

    def on_ros_map(self, value):
        try:
            from shapely.geometry import Polygon
            from mower_field_capture.standalone_model import validate_field

            if value.get('frame_id') != 'world':
                raise ValueError('中央草地地图必须使用 world 坐标系。')
            polygon = Polygon(value['polygon'])
            if (
                not polygon.is_valid
                or polygon.is_empty
                or not polygon.exterior.is_simple
                or polygon.area <= 1.0e-6
                or not Polygon(LAWN).covers(polygon)
            ):
                raise ValueError('ROS 地图超出中央草地固定边界或几何无效，已拒绝。')
            if len(self.session.points) >= 3:
                validate_field(self.session.points, value['polygon'])
            self.ros_lawn = tuple(tuple(p) for p in value['polygon'])
            self.ros_map_data = dict(value)
            self.map_bounds = None
            self.draw_map()
            self.status.set('已收到 /field_capture/lawn_map；地图仅作仿真背景，作业地块仍来自人工输入。')
        except (ValueError, KeyError, TypeError) as exc:
            self.ros_lawn = None
            self.ros_map_data = None
            self.status.set('忽略中央草地地图：' + str(exc))
            self.draw_map()

    def on_ros_pose(self, pose):
        self.pose = pose
        self.pose_received_at = time.monotonic()
        self.draw_map()

    def on_ros_routes(self, routes):
        self.ros_routes = routes
        self.draw_map()

    def on_ros_status(self, status):
        self.ros_status = status
        if status:
            self.status.set('ROS 采点状态：' + status)

    def locate_start(self):
        if (
            self.pose is not None
            and self.pose_received_at is not None
            and time.monotonic() - self.pose_received_at <= 2.0
        ):
            point = self.pose[:2]
        elif self.parameters['start_source'] == 'specified_pose':
            point = self.parameters['specified_start_xyyaw'][:2]
        elif self.parameters['start_source'] == 'boundary_anchor' and len(self.session.points) >= 3:
            i = self.parameters['start_edge_index'] - 1
            if i >= len(self.session.points):
                self.status.set(f'起点边编号须在 1..{len(self.session.points)}；请应用有效参数。')
                return
            a = self.session.points[i]
            b = self.session.points[(i + 1) % len(self.session.points)]
            t = self.parameters['start_edge_fraction']
            point = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
        else:
            self.status.set('独立模式没有实时车辆位姿；请填写指定起点或使用边界起点。')
            return
        self.viewport.locate(point)
        self.draw_map()

    def undo(self):
        try:
            self.session.undo()
        except ValueError as exc:
            self.status.set(str(exc))
            return
        if self._selected_boundary_index is not None and self._selected_boundary_index >= len(self.session.points):
            self._selected_boundary_index = len(self.session.points) - 1 if self.session.points else None
        self.changed('已撤销上一步边界修改；请重新检查多边形。')

    def redo(self):
        try:
            self.session.redo()
        except ValueError as exc:
            self.status.set(str(exc))
            return
        if self._selected_boundary_index is not None and self._selected_boundary_index >= len(self.session.points):
            self._selected_boundary_index = len(self.session.points) - 1 if self.session.points else None
        self.changed('已重做边界修改；请重新检查多边形。')

    def _confirm_discard_unsaved(self, action_label='切换'):
        if not (self._field_dirty or self._params_dirty):
            return True
        parts = []
        if self._field_dirty:
            parts.append('地块边界')
        if self._params_dirty:
            parts.append('参数草稿')
        what = '、'.join(parts)
        return messagebox.askyesno(
            '存在未保存修改',
            f'当前{what}存在尚未保存/应用的修改。\n继续“{action_label}”将覆盖当前编辑内容（仍可从草稿或历史记录查找），是否继续？',
            parent=self.root,
        )

    def reset(self):
        if self.session.points and not messagebox.askyesno('清空地块', '确认清空当前全部边界点？操作可通过“撤销”恢复。', parent=self.root):
            return
        self.session.reset()
        self._selected_boundary_index = None
        self.identity = new_identity('独立规划地块')
        self.changed('地块已清空（可通过“撤销”恢复）。')

    def load_field(self):
        if not self._confirm_discard_unsaved('加载地块'):
            return
        name = filedialog.askopenfilename(
            parent=self.root, title='加载地块 JSON/YAML', initialdir=str(self.fields_directory),
            filetypes=[('地块 JSON/YAML', '*.json *.yaml *.yml'), ('所有文件', '*')]
        )
        if not name:
            return
        try:
            self.load_path(Path(name))
        except (OSError, ValueError, TypeError) as exc:
            messagebox.showerror('地块加载失败', str(exc))

    def restore_draft(self):
        if not self.draft_path.exists():
            self.status.set('没有找到自动保存的草稿。')
            return
        if not self._confirm_discard_unsaved('恢复草稿'):
            return
        try:
            self.load_path(self.draft_path, allow_partial=True)
            self._field_dirty = False
            self._params_dirty = False
            self._update_workflow_state()
            self.status.set('自动草稿已恢复；需要重新检查多边形。')
        except (OSError, ValueError, TypeError) as exc:
            messagebox.showerror('草稿恢复失败', str(exc))

    def import_coordinates(self):
        name = filedialog.askopenfilename(
            parent=self.root, title='导入坐标', initialdir=str(self.coordinate_directory),
            filetypes=[('坐标文本', '*.txt *.csv'), ('所有文件', '*')],
        )
        if not name:
            return
        try:
            rows = read_coordinates(name)
            diag = diagnose_polygon(rows, lawn=self.active_lawn())
        except (OSError, ValueError, TypeError) as exc:
            messagebox.showerror('坐标导入失败', str(exc))
            return

        # Preview & confirm dialog before replacing current boundary
        win = tk.Toplevel(self.root)
        win.title('批量坐标导入预览')
        win.geometry('520x420')
        win.transient(self.root)
        win.grab_set()
        win.configure(bg=UI_COLORS['surface'])

        tk.Label(
            win, text=f'文件：{Path(name).name}（共 {len(rows)} 点）',
            bg=UI_COLORS['surface'], fg=UI_COLORS['ink'],
            font=('TkDefaultFont', 10, 'bold'), anchor='w',
        ).pack(fill='x', padx=14, pady=(12, 4))

        valid = diag['valid']
        badge_bg = UI_COLORS['success_soft'] if valid else UI_COLORS['danger_soft']
        badge_fg = UI_COLORS['field_ok'] if valid else UI_COLORS['danger']
        summary = (
            f"✓ 几何预检通过 · 面积 {diag['area']:.2f} m² · 周长 {diag['perimeter']:.2f} m"
            if valid
            else '⚠ 预检发现问题：' + '；'.join(item['message'] for item in diag['issues'][:2])
        )
        tk.Label(
            win, text=summary, bg=badge_bg, fg=badge_fg,
            font=('TkDefaultFont', 8, 'bold'), anchor='w', padx=10, pady=6, wraplength=480, justify='left',
        ).pack(fill='x', padx=14, pady=(0, 8))

        list_wrap = tk.Frame(win, bg=UI_COLORS['surface'])
        list_wrap.pack(fill='both', expand=True, padx=14)
        sc = ttk.Scrollbar(list_wrap, orient='vertical')
        sc.pack(side='right', fill='y')
        lb = tk.Listbox(
            list_wrap, bg=UI_COLORS['surface_alt'], fg=UI_COLORS['ink'],
            font=('TkFixedFont', 9), yscrollcommand=sc.set,
        )
        for i, p in enumerate(rows, 1):
            pz = p[2] if len(p) > 2 else 0.45
            lb.insert('end', f'P{i:02d}: ({p[0]:.3f}, {p[1]:.3f}, {pz:.3f}) m')
        lb.pack(side='left', fill='both', expand=True)
        sc.configure(command=lb.yview)

        tk.Label(
            win, text='确认后将替换当前全部边界点（可通过“撤销”一键回退）。',
            bg=UI_COLORS['surface'], fg=UI_COLORS['muted'], font=('TkDefaultFont', 8), anchor='w',
        ).pack(fill='x', padx=14, pady=(6, 0))

        def _apply_import():
            try:
                self.session.replace_all(rows, source='coordinate_file')
            except ValueError as exc:
                messagebox.showerror('导入无效', str(exc), parent=win)
                return
            self._selected_boundary_index = 0 if rows else None
            self.identity = new_identity(Path(name).stem)
            self.name.set(self.identity['field_name'])
            self.confirmed_id = ''
            self.loaded_experiment = None
            self.loaded_experiment_path = None
            win.destroy()
            self.changed(f'已批量导入 {len(rows)} 个 world 米制坐标点（可撤销回退）；请运行“1 检查多边形”。')

        btns = tk.Frame(win, bg=UI_COLORS['surface'])
        btns.pack(fill='x', padx=14, pady=12)
        ttk.Button(btns, text='取消', style='Compact.TButton', command=win.destroy).pack(side='right', padx=(6, 0))
        ttk.Button(btns, text='确认导入替换', style='Primary.TButton', command=_apply_import).pack(side='right')

    def save_field(self):
        try:
            valid = self.session.preview()
            self.validate_in_lawn()
            self.identity['field_name'] = self.name.get().strip() or '未命名地块'
            value = self.session.snapshot()
            value.update(
                self.identity,
                frame_id='world',
                planning_parameters=self.parameters,
                confirmed=False,
                confirmed_snapshot_id='',
                boundary_type='ordered_polygon',
            )
            record, path = self.store.save_version(value)
            self.identity['revision'] = record['revision']
            self.session.confirmed = False
            self.confirmed_id = ''
            self._field_dirty = False
            self.refresh_library()
            self._update_workflow_state()
            self.status.set(f'地块版本已保存：{path.name} v{record["revision"]}（{len(valid.points)} 点，旧确认未沿用）。')
        except (ValueError, OSError, TypeError) as exc:
            messagebox.showerror('保存失败', str(exc))

    def refresh_library(self):
        entries = self.store.entries()
        self._publish_field_files(entries)
        if not hasattr(self, 'library'):
            return
        self._library_entries = entries
        self.library.delete(*self.library.get_children())
        for i, item in enumerate(entries):
            self.library.insert('', 'end', iid=str(i), values=(item['name'], f"v{item['revision']}"))

    def validate_in_lawn(self):
        if len(self.session.points) < 3:
            raise ValueError('至少需要 3 个按边界顺序排列的点。')
        from shapely.geometry import Polygon

        field = Polygon([(p[0], p[1]) for p in self.session.points])
        lawn = Polygon(self.active_lawn())
        if not field.is_valid or field.is_empty or not lawn.covers(field):
            raise ValueError('地块边界必须完全位于中央绿色作业区域内；外围浅绿色区域不可进入。')

    def load_selected_history(self):
        selected = self.library.selection()
        if not selected:
            return
        if not self._confirm_discard_unsaved('加载已保存地块'):
            return
        self.load_path(Path(self._library_entries[int(selected[0])]['path']))

    def load_path(self, path, allow_partial=False):
        self.cancel_plan(silent=True)
        limits = dict(
            minimum_edge=1.0,
            minimum_area=4.0,
            minimum_point_distance=0.05,
            max_angle_error_deg=8.0,
            max_fit_error=0.25,
        )
        session, parameters, value = read_field(path, 'world', limits, allow_partial=allow_partial)
        from shapely.geometry import Polygon

        if len(session.points) >= 3 and not Polygon(self.active_lawn()).covers(
            Polygon([(p[0], p[1]) for p in session.points])
        ):
            raise ValueError('历史地块边界不在中央绿色作业区域内。')
        self.session = session
        self.parameters = parameters
        self.confirmed_id = ''
        self.session.confirmed = False
        self._selected_boundary_index = 0 if session.points else None
        self.identity.update({k: v for k, v in value.items() if k in self.identity})
        self.name.set(self.identity['field_name'])
        self.suspend_parameter_trace = True
        for key, var in self.param_vars.items():
            val = parameters[key]
            var.set(json.dumps(val, ensure_ascii=False) if isinstance(val, (list, dict, bool)) else str(val))
        self.suspend_parameter_trace = False
        self.update_parameter_states()
        self.changed('地块已加载；点数不少于 3 时请运行检查多边形，旧确认不会沿用。')
        self._field_dirty = False
        self._params_dirty = False
        self._update_workflow_state()

    def save_experiment(self):
        if self.current_index_path is None or not self.current_index_path.is_file():
            messagebox.showinfo('没有实验文件', '请先生成候选或加载一条历史实验。')
            return
        try:
            folder = self.current_index_path.parent.resolve()
            if os.name == 'nt':
                os.startfile(str(folder))
            elif sys.platform == 'darwin':
                subprocess.Popen(['open', str(folder)])
            else:
                subprocess.Popen(['xdg-open', str(folder)])
            self.status.set(f'已打开实验目录：{folder}')
        except (OSError, ValueError, TypeError) as exc:
            self.status.set('无法打开实验目录：' + str(exc))

    def map_snapshot(self):
        return self.ros_map_data or lawn_snapshot(self.active_lawn())

    def load_experiment(self):
        if not self._confirm_discard_unsaved('加载历史实验'):
            return
        name = filedialog.askopenfilename(
            parent=self.root, title='加载历史实验', initialdir=str(self.experiment_directory),
            filetypes=[('历史实验', '*_index.json index.json'), ('JSON', '*.json')],
        )
        if not name:
            return
        try:
            self.load_experiment_path(Path(name))
        except (OSError, ValueError, TypeError) as exc:
            messagebox.showerror('历史实验读取失败', str(exc))

    def load_history_experiment(self, _event=None):
        selected = self.history.curselection()
        if not selected:
            return
        paged = self._paged_experiments()
        if selected[0] < len(paged):
            if not self._confirm_discard_unsaved('加载历史实验'):
                return
            self.load_experiment_path(Path(paged[selected[0]]))

    def refresh_experiments(self):
        paths = sorted(self.experiment_directory.glob('*/index.json'), reverse=True)
        self.experiments = [str(path) for path in paths]
        for path in paths:
            try:
                value = json.loads(path.read_text(encoding='utf-8'))
                metadata = value.get('metadata', value)
                stamp = self._file_timestamp(metadata.get('generated_unix_time_s'), path)
                label = self._file_name_part(metadata.get('field_name', '历史实验'))
                # Relative references keep PNGs beside their original index.
                filename = f'{stamp}_{label}_{path.parent.name}_index.json'
                shortcut = self.experiment_directory / filename
                reference = dict(
                    schema_version=1, record_type='standalone_experiment_reference',
                    index_file=path.relative_to(self.experiment_directory).as_posix(),
                )
                if not shortcut.exists():
                    atomic_json(shortcut, reference)
            except (OSError, ValueError, TypeError, AttributeError) as exc:
                self._append_log(f'历史实验入口整理失败：{path.parent.name}；{exc}', 'WARN', source='实验')
        self._render_experiment_page()

    def load_experiment_path(self, path, from_current_run=False):
        try:
            from mower_field_capture.standalone_model import validate_field

            path = Path(path).resolve()
            index_value = json.loads(path.read_text(encoding='utf-8'))
            if isinstance(index_value, dict) and index_value.get('record_type') == 'standalone_experiment_reference':
                relative = index_value.get('index_file')
                if not isinstance(relative, str):
                    raise ValueError('历史实验入口缺少 index_file。')
                target = (path.parent / relative).resolve()
                if target.parent.parent != path.parent or target.name != 'index.json':
                    raise ValueError('历史实验入口必须指向同一实验库下的 index.json。')
                path = target
                index_value = json.loads(path.read_text(encoding='utf-8'))
            value, map_polygon = load_experiment(path)
            value['preview_style_version'] = index_value.get('preview_style_version', 0)
            points = value.get('raw_corners_xyz')
            if not isinstance(points, list) or not 3 <= len(points) <= 100:
                raise ValueError('历史实验中没有有效的 3 至 100 点边界。')
            session = CaptureSession(minimum_edge=1.0, minimum_area=4.0, minimum_point_distance=0.05)
            for point in points:
                if not isinstance(point, (list, tuple)) or len(point) != 3:
                    raise ValueError('历史实验边界点格式无效。')
                session.add(*point, source='loaded_experiment')
            session.preview()
            validate_field(points)
            params = validate_parameters(value.get('planning_parameters', {}))
            if not from_current_run:
                self.cancel_plan(silent=True)
                self.result_task = None
            self.ros_lawn = tuple(tuple(p) for p in map_polygon)
            self.ros_map_data = value.get('map_snapshot')
            self.session = session
            self.parameters = params
            self._selected_boundary_index = 0 if session.points else None
            if not from_current_run:
                self.confirmed_id = ''
                self.session.confirmed = False
            self.identity.update(
                field_id=value.get('field_id', self.identity['field_id']),
                field_name=value.get('field_name', '历史地块'),
                revision=value.get('revision', 0),
            )
            self.name.set(self.identity['field_name'])
            if hasattr(self, 'point_list'):
                self.point_list.delete(0, 'end')
                for i, p in enumerate(self.session.points, 1):
                    self.point_list.insert('end', f'P{i}: ({p[0]:.3f}, {p[1]:.3f}) m')
            self.suspend_parameter_trace = True
            for key, var in self.param_vars.items():
                val = params[key]
                var.set(json.dumps(val, ensure_ascii=False) if isinstance(val, (list, dict, bool)) else str(val))
            self.suspend_parameter_trace = False
            self.update_parameter_states()
            self._route_compare_mode = False
            self._route_png_images.clear()
            self._route_png_render_signature = None
            self.candidates.delete(*self.candidates.get_children())
            self.routes = []
            source_label = '本次' if from_current_run else '历史'
            for i, item in enumerate(value.get('all_candidates', [])):
                route = dict(item)
                route.setdefault('segments', [])
                if not route['segments'] and route.get('x'):
                    route['segments'] = [dict(kind='UNKNOWN', purpose='legacy_unclassified',
                                              points=list(zip(route['x'], route['y'])))]
                self.routes.append(route)
                values, tag = self._format_candidate_row(route, source_label)
                self.candidates.insert('', 'end', iid=str(i), values=values, tags=(tag,))
            if from_current_run:
                self.loaded_experiment_path = None
                self.loaded_experiment = None
                self._boundary_outdated_routes = False
                self._params_outdated_routes = False
                self._field_dirty = False
                self._params_dirty = False
            else:
                self.loaded_experiment_path = path
                self.loaded_experiment = value
                self.result_task = None
                self._field_dirty = False
                self._params_dirty = False
                self._boundary_outdated_routes = False
                self._params_outdated_routes = False
            self.current_index_path = path
            self.identity['field_name'] = value.get('field_name', '历史地块')
            self._update_candidate_table_chrome()
            if hasattr(self, '_update_route_context_banner'):
                self._update_route_context_banner()
            if hasattr(self, '_refresh_parameter_view'):
                self._refresh_parameter_view()
            self._update_workflow_state()
            if not from_current_run:
                self.status.set(
                    f"历史实验已加载：{value.get('field_name', '')}；代次 {value.get('planner_generation')}；"
                    "当前为只读历史结果，边界已重新校验，旧确认未沿用。"
                )
            if self.routes:
                first = next((i for i, r in enumerate(self.routes) if r.get('feasible')), 0)
                self.candidates.selection_set(str(first))
                self.select_route()
            else:
                self._refresh_route_png_panel()
                if hasattr(self, '_render_vector_route_preview') and self._route_view_mode == 'vector':
                    self._render_vector_route_preview()
            self.draw_map()
        except (OSError, ValueError, TypeError) as exc:
            messagebox.showerror('历史实验读取失败', str(exc))

    def _get_route_pil_image(self, route_index):
        if route_index in self._route_png_images:
            return self._route_png_images[route_index].copy()
        from PIL import Image

        route = self.routes[route_index]
        filename = route.get('png')
        preview_style_version = (self.loaded_experiment or {}).get('preview_style_version', 0)
        if filename and self.loaded_experiment_path and preview_style_version == PREVIEW_STYLE_VERSION:
            target = (self.loaded_experiment_path.parent / filename).resolve()
            if target.parent != self.loaded_experiment_path.parent.resolve():
                raise ValueError('PNG 必须位于历史实验目录。')
            with Image.open(target) as source:
                image = source.convert('RGB').copy()
        else:
            image = self.render_route_image(route)
        self._route_png_images[route_index] = image
        return image.copy()

    def _open_zoomed_png(self, route_index):
        try:
            from PIL import Image, ImageTk

            route = self.routes[route_index]
            image = self._get_route_pil_image(route_index)
            resampling = getattr(Image, 'Resampling', Image)
            image.thumbnail((1160, 820), resampling.LANCZOS)
            window = tk.Toplevel(self.root)
            window.title(route.get('display_name', '候选路径') + ' — 高清放大预览')
            photo = ImageTk.PhotoImage(image, master=window)
            label = ttk.Label(window, image=photo)
            label.image = photo
            label.pack(fill='both', expand=True)
        except (OSError, ValueError, TypeError) as exc:
            messagebox.showerror('PNG 放大失败', str(exc))

    def _exit_compare_mode(self):
        self._route_compare_mode = False
        self._refresh_route_png_panel()

    def _block_candidate_column_resize(self, event):
        region = self.candidates.identify_region(event.x, event.y)
        if region == 'separator':
            return 'break'

    def _resize_candidate_columns(self, event):
        available = max(420, int(event.width) - 22)
        for col, _title, fraction in self._candidate_columns:
            width = max(52, int(available * fraction))
            self.candidates.column(col, width=width, minwidth=width, stretch=False)

    def _initialize_result_sashes(self, _event=None):
        if self._result_sashes_initialized:
            return
        self.route_result_split.update_idletasks()
        height = self.route_result_split.winfo_height()
        width = self.route_bottom_split.winfo_width()
        if height <= 180 or width <= 320:
            self.root.after(100, self._initialize_result_sashes)
            return
        self.route_result_split.sash_place(0, 0, max(125, int(height * 0.28)))
        self.route_bottom_split.sash_place(0, max(320, width - 338), 0)
        self._result_sashes_initialized = True

    def _on_route_png_body_configure(self, event):
        size = (int(event.width), int(event.height))
        if size[0] > 40 and size[1] > 40 and size != getattr(self, '_last_png_body_size', None):
            self._last_png_body_size = size
            if self._route_png_refresh_job is not None:
                try:
                    self.root.after_cancel(self._route_png_refresh_job)
                except tk.TclError:
                    pass
            self._route_png_refresh_job = self.root.after(140, self._refresh_route_png_panel)

    def _refresh_route_png_panel(self):
        if not hasattr(self, 'route_png_body'):
            return
        self._route_png_refresh_job = None
        selected = self.candidates.selection() if hasattr(self, 'candidates') else ()
        signature = (
            tuple(selected), bool(self._route_compare_mode), len(self.routes),
            int(self.route_png_body.winfo_width()), int(self.route_png_body.winfo_height()),
        )
        if signature == self._route_png_render_signature:
            return
        self._route_png_render_signature = signature
        for child in self.route_png_body.winfo_children():
            child.destroy()
        self._route_preview_photos = []
        if not selected or not self.routes:
            if hasattr(self, 'route_png_back_btn') and self.route_png_back_btn.winfo_manager():
                self.route_png_back_btn.pack_forget()
            self.route_png_title.set('路线 PNG 预览（点击上方路线自动加载）')
            tk.Label(
                self.route_png_body,
                text='点击上方表格内任意路线即可自动加载并展示对应 PNG 图片（支持点击图片放大查看）。',
                bg='#f1f3f0',
                fg='#647080',
                wraplength=420,
            ).pack(expand=True, padx=16, pady=16)
            return

        body_w = max(320, self.route_png_body.winfo_width() - 16)
        body_h = max(220, self.route_png_body.winfo_height() - 16)

        try:
            from PIL import Image, ImageTk

            resampling = getattr(Image, 'Resampling', Image)
            if self._route_compare_mode and len(selected) >= 2:
                if hasattr(self, 'route_png_back_btn') and not self.route_png_back_btn.winfo_manager():
                    self.route_png_back_btn.pack(side='right', padx=6, pady=2)
                self.route_png_title.set(
                    f'多路线并排对比（共 {len(selected)} 条 · 点击任意图片放大查看）'
                )
                cols = 2 if len(selected) <= 4 else 3
                cell_w = max(160, (body_w - (cols + 1) * 8) // cols)
                rows_needed = max(1, math.ceil(len(selected) / cols))
                cell_h = max(120, (body_h - rows_needed * 30) // rows_needed)
                grid_host = tk.Frame(self.route_png_body, bg='#f1f3f0')
                grid_host.pack(fill='both', expand=True, padx=4, pady=4)
                for col in range(cols):
                    grid_host.columnconfigure(col, weight=1)
                for pos, iid in enumerate(selected):
                    idx = int(iid)
                    route = self.routes[idx]
                    img = self._get_route_pil_image(idx)
                    img.thumbnail((cell_w, cell_h), resampling.LANCZOS)
                    photo = ImageTk.PhotoImage(img, master=self.route_png_body)
                    self._route_preview_photos.append(photo)
                    card = tk.Frame(
                        grid_host,
                        bg='#ffffff',
                        highlightbackground='#cfd6df',
                        highlightthickness=1,
                        padx=4,
                        pady=4,
                    )
                    card.grid(row=pos // cols, column=pos % cols, sticky='nsew', padx=3, pady=3)
                    tk.Label(
                        card,
                        text=route.get('display_name', f'割草路径_{idx + 1}'),
                        bg='#ffffff',
                        fg=UI_COLORS['ink'],
                        font=('TkDefaultFont', 9, 'bold'),
                        anchor='w',
                    ).pack(fill='x')
                    lbl = tk.Label(card, image=photo, bg='#f1f3f0', cursor='hand2')
                    lbl.pack(fill='both', expand=True)
                    lbl.bind('<Button-1>', lambda _e, ri=idx: self._open_zoomed_png(ri))
            else:
                if hasattr(self, 'route_png_back_btn') and self.route_png_back_btn.winfo_manager():
                    self.route_png_back_btn.pack_forget()
                idx = int(selected[0])
                route = self.routes[idx]
                self.route_png_title.set(
                    f"{route.get('display_name', f'割草路径_{idx + 1}')} — PNG 预览（点击图片放大查看）"
                )
                img = self._get_route_pil_image(idx)
                img.thumbnail((body_w, body_h), resampling.LANCZOS)
                photo = ImageTk.PhotoImage(img, master=self.route_png_body)
                self._route_preview_photos.append(photo)
                lbl = tk.Label(
                    self.route_png_body,
                    image=photo,
                    bg='#f1f3f0',
                    cursor='hand2',
                )
                lbl.pack(expand=True, padx=6, pady=6)
                lbl.bind('<Button-1>', lambda _e, ri=idx: self._open_zoomed_png(ri))
        except (ImportError, OSError, ValueError, TypeError) as exc:
            tk.Label(
                self.route_png_body,
                text='PNG 预览加载失败：' + str(exc),
                bg='#f1f3f0',
                fg='#b42318',
            ).pack(expand=True)

    def render_route_image(self, route):
        # Historical images use their saved task, never the current UI edits.
        record = self.loaded_experiment or self.result_task
        if record is None:
            record = dict(raw_corners_xyz=list(self.session.points),
                          planning_parameters=self.parameters,
                          request_id='local-preview', planner_generation=0,
                          revision=self.identity.get('revision', 0))
        lawn = record.get('map_snapshot') or self.map_snapshot()
        number = next((i for i, item in enumerate(self.routes, 1) if item is route), 1)
        return render_image(lawn, route, record, number)

    def compare_selected_pngs(self):
        selected = self.candidates.selection()
        if len(selected) < 2:
            messagebox.showinfo('选择多条路线', '请按住 Ctrl 或 Shift 选择至少 2 条候选路线后点击“比较多个路线”。')
            return
        self._route_compare_mode = True
        self._refresh_route_png_panel()
        self.status.set(f'已在左侧并排比较 {len(selected)} 条候选路线 PNG。')


def main():
    root = tk.Tk()
    StandalonePlannerUI(root)
    root.mainloop()


if __name__ == '__main__':
    main()

