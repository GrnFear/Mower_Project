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
from mower_field_capture.polygon_geometry import validate_polygon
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
    'sidebar': '#202838',
    'sidebar_hover': '#2b374b',
    'accent': '#2879e8',
    'map': '#edf1ed',
    'lawn': '#579448',
    'lawn_grid': '#6ca75b',
    'ink': '#202938',
    'muted': '#6a7481',
    'brown': '#754324',
}


class RoundedButton(tk.Canvas):
    """Small canvas button with a genuinely rounded rectangle shape."""

    def __init__(
        self,
        parent,
        text='',
        command=None,
        *,
        width=100,
        height=48,
        image=None,
        active=False,
        variant='dark',
        text_color='white',
    ):
        self.command = command
        self.label = text
        self.icon = image
        self.active = active
        self.variant = variant
        self.text_color = text_color
        parent_bg = parent.cget('bg') if 'bg' in parent.keys() else UI_COLORS['sidebar']
        super().__init__(
            parent,
            width=width,
            height=height,
            bg=parent_bg,
            highlightthickness=0,
            bd=0,
            cursor='hand2',
        )
        self.bind('<Configure>', self._draw)
        self.bind('<Enter>', self._on_enter)
        self.bind('<Leave>', self._on_leave)
        self.bind('<Button-1>', self._on_click)
        self._hover = False
        self._draw()

    def _fill(self):
        if self.variant == 'light':
            return '#f4f7f2' if not self._hover else '#e8efe5'
        if self.active:
            return UI_COLORS['accent']
        return UI_COLORS['sidebar_hover'] if self._hover else UI_COLORS['sidebar']

    def _draw(self, _event=None):
        self.delete('all')
        w, h = max(1, self.winfo_width()), max(1, self.winfo_height())
        if w <= 2 or h <= 2:
            w, h = int(self.cget('width')), int(self.cget('height'))
        radius = min(21, h / 2, w / 3)
        pts = []
        for cx, cy, start in (
            (radius, radius, 180),
            (w - radius, radius, 270),
            (w - radius, h - radius, 0),
            (radius, h - radius, 90),
        ):
            for degree in range(start, start + 91, 10):
                angle = math.radians(degree)
                pts.append((cx + radius * math.cos(angle), cy + radius * math.sin(angle)))
        self.create_polygon(
            [v for p in pts for v in p],
            fill=self._fill(),
            outline='',
            smooth=True,
            splinesteps=20,
        )
        if self.icon is not None:
            self.create_image(24 if self.variant != 'light' else 26, h / 2, image=self.icon)
        if self.label:
            if self.icon is not None and self.variant != 'light':
                self.create_text(
                    52,
                    h / 2,
                    text=self.label,
                    anchor='w',
                    fill=self.text_color,
                    font=('TkDefaultFont', 11, 'bold' if self.active else 'normal'),
                )
            elif self.icon is not None:
                self.create_text(
                    w / 2 + 16,
                    h / 2,
                    text=self.label,
                    anchor='center',
                    fill=self.text_color,
                    font=('TkDefaultFont', 11, 'bold'),
                )
            else:
                self.create_text(
                    w / 2,
                    h / 2,
                    text=self.label,
                    anchor='center',
                    fill=self.text_color,
                    font=('TkDefaultFont', 12, 'bold'),
                )

    def _on_enter(self, _event):
        self._hover = True
        self._draw()

    def _on_leave(self, _event):
        self._hover = False
        self._draw()

    def _on_click(self, _event):
        if self.command:
            self.command()

    def set_active(self, active):
        self.active = bool(active)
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
        self._drag = None
        self._edge_rotation = None
        self.add_point_mode = tk.BooleanVar(value=False)
        self._pressed_map_action = None
        self._pressed_path_point = None
        self._visible_path_points = []
        self._selected_path_point = None
        self.show_lawn_layer = tk.BooleanVar(value=True)
        self.show_field_layer = tk.BooleanVar(value=True)
        self.show_route_points = tk.BooleanVar(value=False)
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
        self._log_entries = []
        self.log_text = None
        self.log_file = self.log_directory / (
            time.strftime('standalone_ui_%Y%m%d_%H%M%S_') + uuid.uuid4().hex[:8] + '.log'
        )
        self._log_write_error = ''
        self.log_storage_hint = tk.StringVar(value=f'自动保存目录：{self.log_directory}')
        self.status = tk.StringVar(value='独立模式：无需启动 Gazebo 或 ROS；所有路线只用于预览。')
        self.status.trace_add('write', self._on_status_log_trace)
        self._init_param_vars()
        self.build()
        self._append_log('独立规划工作台已启动（独立模式：无需启动 Gazebo 或 ROS；所有路线只用于预览）。', 'INFO')
        self.root.bind_all('<Button-1>', self._on_root_click, add='+')
        self.root.protocol('WM_DELETE_WINDOW', self.close)
        self.refresh_library()
        self.refresh_experiments()
        self.draw_map()
        if self.draft_path.exists():
            try:
                value = json.loads(self.draft_path.read_text(encoding='utf-8'))
                if value.get('raw_corners_xyz'):
                    self.status.set('发现上次自动保存的草稿；点击“恢复”继续编辑，旧确认不会沿用。')
            except (OSError, ValueError):
                pass

    def _on_status_log_trace(self, *_args):
        msg = self.status.get().strip()
        if not msg:
            return
        if any(k in msg for k in ('失败', '超时', '拒绝', '无效', '错误')):
            level = 'ERROR'
        elif any(k in msg for k in ('通过', '已保存', '已加载', '已连接', '已导出', '已完成')):
            level = 'SUCCESS'
        elif any(k in msg for k in ('取消', '警告', '忽略', '未找到')):
            level = 'WARN'
        else:
            level = 'INFO'
        self._append_log(msg, level)

    def _append_log(self, message, level='INFO'):
        ts = time.strftime('%Y-%m-%d %H:%M:%S')
        entry = (ts, level, str(message))
        self._log_entries.append(entry)
        try:
            with self.log_file.open('a', encoding='utf-8') as stream:
                stream.write(f'[{ts}] [{level}] {message}\n')
            self._log_write_error = ''
            self.log_storage_hint.set(f'自动保存目录：{self.log_directory}')
        except OSError as exc:
            # Do not set status here: its trace feeds back into this method.
            self._log_write_error = str(exc)
            self.log_storage_hint.set(f'日志自动保存失败：{exc}；本次记录仍保留在界面中。')
        if self.log_text is not None:
            try:
                self.log_text.configure(state='normal')
                self.log_text.insert('end', f'[{ts}] ', 'ts')
                self.log_text.insert('end', f'[{level}] ', level)
                self.log_text.insert('end', f'{message}\n', 'msg')
                self.log_text.see('end')
                self.log_text.configure(state='disabled')
            except tk.TclError:
                pass

    def save_current_log(self):
        try:
            self.log_directory.mkdir(parents=True, exist_ok=True)
            self.status.set(f'当前日志已保存：{self.log_file}')
            text = ''.join(f'[{ts}] [{level}] {message}\n'
                           for ts, level, message in self._log_entries)
            self.log_file.write_text(text, encoding='utf-8')
            self._log_write_error = ''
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

    def build(self):
        self.root.configure(bg='#eef1f4')
        style = ttk.Style(self.root)
        try:
            style.theme_use('clam')
        except tk.TclError:
            pass
        style.configure('TFrame', background='#f5f7f9')
        style.configure('TLabel', background='#f5f7f9', foreground=UI_COLORS['ink'])
        style.configure('Treeview', rowheight=26, background='#ffffff', fieldbackground='#ffffff')
        shell = tk.Frame(self.root, bg='#eef1f4')
        shell.pack(fill='both', expand=True)
        sidebar = tk.Frame(shell, bg=UI_COLORS['sidebar'], width=250)
        sidebar.pack(side='left', fill='y')
        sidebar.pack_propagate(False)
        self._load_ui_icons()
        brand = tk.Frame(sidebar, bg=UI_COLORS['sidebar'], height=155)
        brand.pack(fill='x')
        brand.pack_propagate(False)
        logo = self._ui_images.get('mower')
        if logo:
            tk.Label(brand, image=logo, bg=UI_COLORS['sidebar']).place(x=24, y=43)
        tk.Label(
            brand,
            text='割草机独立\n规划工作台',
            bg=UI_COLORS['sidebar'],
            fg='white',
            font=('TkDefaultFont', 17, 'bold'),
            justify='left',
        ).place(x=91, y=48)
        nav = tk.Frame(sidebar, bg=UI_COLORS['sidebar'])
        nav.pack(fill='x', pady=(24, 0))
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
                width=226,
                height=62,
                image=self._ui_images.get(icon),
                active=(key == 'map'),
            )
            btn.pack(padx=12, pady=9)
            self.nav_buttons[key] = btn
        tk.Frame(sidebar, bg='#344053', height=1).pack(side='bottom', fill='x', padx=18, pady=(0, 12))
        tk.Label(
            sidebar,
            text='独立规划模式  ·  ROS 可选连接',
            bg=UI_COLORS['sidebar'],
            fg='#bac5d3',
            font=('TkDefaultFont', 9),
        ).pack(side='bottom', anchor='w', padx=18, pady=(0, 12))
        main = tk.Frame(shell, bg='#eef1f4')
        main.pack(side='left', fill='both', expand=True)
        self.pages_host = ttk.Frame(main)
        self.pages_host.pack(fill='both', expand=True)
        self.map_page = tk.Frame(self.pages_host, bg=UI_COLORS['map'])
        self.route_preview_page = ttk.Frame(self.pages_host, padding=12)
        self.parameter_page = ttk.Frame(self.pages_host, padding=12)
        self.history_page = ttk.Frame(self.pages_host, padding=12)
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
        self._build_map_overlays()

        self.field_drawer = tk.Frame(
            self.map_stage,
            width=430,
            padx=9,
            pady=9,
            bg='#f5f7f9',
            highlightbackground='#dce2e8',
            highlightthickness=1,
        )
        self.field_drawer.pack_propagate(False)
        drawer_head = ttk.Frame(self.field_drawer)
        drawer_head.pack(fill='x', pady=(0, 6))
        ttk.Label(drawer_head, text='地块与规划', font=('TkDefaultFont', 13, 'bold')).pack(side='left')
        ttk.Button(drawer_head, text='收起', command=self.toggle_field_drawer).pack(side='right')

        # Scrollable container for the field drawer body with a draggable right-side vertical scrollbar.
        drawer_body_host = ttk.Frame(self.field_drawer)
        drawer_body_host.pack(fill='both', expand=True)
        self._drawer_canvas = tk.Canvas(
            drawer_body_host, highlightthickness=0, bd=0, background='#f5f7f9'
        )
        drawer_scroll = ttk.Scrollbar(
            drawer_body_host, orient='vertical', command=self._drawer_canvas.yview
        )
        drawer_scroll.pack(side='right', fill='y')
        self._drawer_canvas.pack(side='left', fill='both', expand=True)
        self._drawer_canvas.configure(yscrollcommand=drawer_scroll.set)
        self.field_tab = ttk.Frame(self._drawer_canvas, padding=2)
        self._drawer_window = self._drawer_canvas.create_window(0, 0, window=self.field_tab, anchor='nw')
        self.field_tab.bind(
            '<Configure>',
            self._resize_field_drawer_content,
        )
        self._drawer_canvas.bind(
            '<Configure>', self._resize_field_drawer_content
        )
        self._bind_vertical_wheel(self._drawer_canvas, self._drawer_canvas)
        self._bind_vertical_wheel(self.field_tab, self._drawer_canvas)

        self.param_tab = ttk.Frame(self.parameter_page, padding=8)
        self.result_tab = ttk.Frame(self.route_preview_page, padding=4)
        self.history_log_tab = ttk.Frame(self.history_page, padding=8)
        # Keep the old name as an alias for any future integrations; pages are
        # now driven by the left navigation instead of a tab strip.
        self.tabs = self.pages_host
        self.build_field_tab()
        self.build_parameter_tab()
        self.build_result_tab()
        self.build_history_log_tab()
        self.param_tab.pack(fill='both', expand=True)
        self.result_tab.pack(fill='both', expand=True)
        self.history_log_tab.pack(fill='both', expand=True)
        self.status_bar = tk.Label(
            main,
            textvariable=self.status,
            anchor='w',
            padx=12,
            pady=6,
            bg='#e7ebf0',
            fg='#536071',
            font=('TkDefaultFont', 9),
        )
        self.status_bar.pack(side='bottom', fill='x')
        self.show_page('map')

    def _load_ui_icons(self):
        try:
            from PIL import Image, ImageDraw, ImageTk

            icon_dir = Path(__file__).resolve().parent / 'icons'
            for name, size in (
                ('mower', 52),
                ('map', 30),
                ('route_preview', 30),
                ('parameters', 30),
                ('history', 30),
                ('layers', 24),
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
            'locate_button': self.locate_start,
            'zoom_in_button': lambda: self.viewport.zoom_at(1.25),
            'zoom_out_button': lambda: self.viewport.zoom_at(1 / 1.25),
            'reset_view_button': self.viewport.reset,
        }
        for tag in self._map_button_actions:
            self.canvas.tag_bind(tag, '<Enter>', lambda _e, t=tag: self._map_button_hover(t, True))
            self.canvas.tag_bind(tag, '<Leave>', lambda _e, t=tag: self._map_button_hover(t, False))
        self.canvas.tag_bind('add_point_hint', '<Enter>', lambda _e: self.canvas.configure(cursor='hand2'))
        self.canvas.tag_bind('add_point_hint', '<Leave>', lambda _e: self.canvas.configure(cursor=''))
        self.add_point_mode.trace_add('write', self.update_add_point_hint)
        self.layer_popup = tk.Frame(
            self.map_stage, bg='#f4f7f2', highlightbackground='#dce2e8', highlightthickness=1
        )
        tk.Label(
            self.layer_popup,
            text='地图图层',
            bg='#f4f7f2',
            fg=UI_COLORS['ink'],
            font=('TkDefaultFont', 10, 'bold'),
        ).pack(anchor='w', padx=10, pady=(8, 3))
        for label, var in (
            ('中央绿色作业区', self.show_lawn_layer),
            ('地块边界与路线', self.show_field_layer),
            ('详细路径点', self.show_route_points),
        ):
            tk.Checkbutton(
                self.layer_popup,
                text=label,
                variable=var,
                command=self.on_route_point_layer_toggle if var is self.show_route_points else self.draw_map,
                bg='#f4f7f2',
                activebackground='#edf3e9',
                selectcolor='#f4f7f2',
                anchor='w',
                font=('TkDefaultFont', 9),
            ).pack(fill='x', padx=7, pady=2)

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

    def _draw_canvas_button(self, tag, box, label, *, icon=None, font_size=11):
        x1, y1, x2, y2 = box
        radius = 8
        self._map_button_boxes[tag] = box
        hover = self._hover_map_button == tag
        button_image = self._rounded_overlay_image(
            x2 - x1,
            y2 - y1,
            fill=(242, 244, 246, 255) if hover else (255, 255, 255, 255),
            radius=radius,
            outline='#d6dbe0',
            shadow=True,
        )
        self.canvas.create_image(
            x1 - 8, y1 - 8, anchor='nw', image=button_image, tags=('ui_map_button', tag, tag + '_bg')
        )
        cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
        if icon is not None:
            # Center the icon + label unit horizontally within the compact button.
            self.canvas.create_image(cx - 16, cy, image=icon, tags=('ui_map_button', tag))
            self.canvas.create_text(
                cx + 14,
                cy,
                text=label,
                anchor='center',
                fill=UI_COLORS['ink'],
                font=('TkDefaultFont', font_size, 'bold'),
                tags=('ui_map_button', tag),
            )
        else:
            self.canvas.create_text(
                cx,
                cy,
                text=label,
                anchor='center',
                fill=UI_COLORS['ink'],
                font=('TkDefaultFont', font_size, 'bold'),
                tags=('ui_map_button', tag),
            )

    def _draw_map_overlays(self, width, height):
        c = self.canvas
        self._map_button_boxes = {}
        # Floating tool surfaces share one restrained, readable industrial style.
        x, y = 20.0, 20.0
        card_w, card_h = 280.0, 100.0
        card_image = self._rounded_overlay_image(
            card_w, card_h, fill=(255, 255, 255, 235), radius=8, outline='#e2e2e2', shadow=True
        )
        c.create_image(x - 8, y - 8, anchor='nw', image=card_image, tags=('ui_map_card', 'ui_map_card_bg'))
        c.create_text(
            x + 20,
            y + 30,
            anchor='w',
            text='World  |  滚轮缩放，左键拖动可平移；',
            fill=UI_COLORS['ink'],
            font=('TkDefaultFont', 10),
            tags=('ui_map_card', 'ui_map_card_text'),
        )
        c.create_text(
            x + 22,
            y + 69,
            anchor='w',
            text='启用“地图单击添加边界点”',
            fill=UI_COLORS['accent'] if self.add_point_mode.get() else '#3a4655',
            font=('TkDefaultFont', 9, 'bold' if self.add_point_mode.get() else 'normal'),
            tags=('ui_map_card', 'ui_map_card_text', 'add_point_hint'),
        )
        # Compact floating buttons (~1 Chinese character width horizontal padding on each side),
        # centered content, preserving original left anchor position.
        tools_x, tools_y = 20.0, 132.0
        tools_w, button_h, gap = 96.0, 46.0, 12.0
        self._draw_canvas_button(
            'map_layer_button',
            (tools_x, tools_y, tools_x + tools_w, tools_y + button_h),
            '图层',
            icon=self._ui_images.get('layers'),
            font_size=10,
        )
        field_y = tools_y + button_h + gap
        self._draw_canvas_button(
            'field_tools_button',
            (tools_x, field_y, tools_x + tools_w, field_y + button_h),
            '收起地块' if self.field_drawer.winfo_manager() else '地块工具',
            font_size=10,
        )
        # Four equal controls stay at the lower right until the field drawer
        # opens; then the group shifts left and leaves a small clear gap to it.
        specs = (
            ('locate_button', '◎'),
            ('zoom_in_button', '＋'),
            ('zoom_out_button', '−'),
            ('reset_view_button', '复位'),
        )
        button_w, button_h, gap, pad = 48.0, 40.0, 6.0, 8.0
        group_w = pad * 2 + button_w * len(specs) + gap * (len(specs) - 1)
        group_h = button_h + pad * 2
        drawer_open = self.field_drawer.winfo_manager() == 'place'
        right_edge = width - (430.0 + 12.0 if drawer_open else 12.0)
        group_x = right_edge - group_w
        group_y = height - group_h - 12.0
        group_image = self._rounded_overlay_image(
            group_w, group_h, fill=(255, 255, 255, 235), radius=8, outline='#e2e2e2', shadow=True
        )
        c.create_image(
            group_x - 8, group_y - 8, anchor='nw', image=group_image, tags=('ui_map_card', 'map_nav_panel')
        )
        cursor_x = group_x + pad
        for tag, label in specs:
            self._draw_canvas_button(
                tag,
                (cursor_x, group_y + pad, cursor_x + button_w, group_y + pad + button_h),
                label,
                font_size=9,
            )
            cursor_x += button_w + gap

    def show_page(self, page):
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
            self._refresh_route_png_panel()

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
            self.layer_popup.place(x=126, y=132)
            self.layer_popup.lift()
        self.draw_map()

    def toggle_add_point_mode(self, _event=None):
        self.add_point_mode.set(not self.add_point_mode.get())
        return 'break'

    def update_add_point_hint(self, *_args):
        if hasattr(self, 'map_hint'):
            self.map_hint.itemconfigure(
                'add_point_hint',
                fill=UI_COLORS['accent'] if self.add_point_mode.get() else '#3a4655',
                font=('TkDefaultFont', 9, 'bold' if self.add_point_mode.get() else 'normal'),
            )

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
        row = ttk.Frame(f)
        row.pack(fill='x')
        self.xy_vars = [tk.StringVar(value='0.0'), tk.StringVar(value='0.0')]
        for label, var in zip(('X (m)', 'Y (m)'), self.xy_vars):
            ttk.Label(row, text=label).pack(side='left')
            ttk.Entry(row, textvariable=var, width=10).pack(side='left', padx=4)
        ttk.Button(row, text='添加点', command=self.add_manual_point).pack(side='left', padx=3)
        ttk.Checkbutton(f, text='地图单击添加边界点', variable=self.add_point_mode).pack(anchor='w', pady=3)
        ttk.Label(
            f, text='点位必须沿边界依次输入；至少 3 点。三点后自动闭合。', wraplength=390
        ).pack(anchor='w')

        # Point list: compressed height (max 4 points visible) + draggable right vertical scrollbar.
        point_wrap = ttk.Frame(f)
        point_wrap.pack(fill='x', pady=3)
        point_scroll = ttk.Scrollbar(point_wrap, orient='vertical')
        point_scroll.pack(side='right', fill='y')
        self.point_list = tk.Listbox(point_wrap, height=4, yscrollcommand=point_scroll.set)
        self.point_list.pack(side='left', fill='x', expand=True)
        point_scroll.configure(command=self.point_list.yview)

        # Row 1: compact proportional layout — shortened 撤销点 / 清空 so 恢复 fits cleanly edge-to-edge.
        row = ttk.Frame(f)
        row.pack(fill='x', pady=(0, 3))
        for col, (text, cmd, w, weight) in enumerate(
            (
                ('撤销点', self.undo, 6, 11),
                ('清空', self.reset, 4, 9),
                ('加载地块 JSON/YAML', self.load_field, 16, 26),
                ('恢复', self.restore_draft, 5, 10),
            )
        ):
            row.columnconfigure(col, weight=weight)
            ttk.Button(row, text=text, width=w, command=cmd).grid(
                row=0, column=col, sticky='ew', padx=(0 if col == 0 else 3, 0)
            )

        # Row 2: 地块名 + Entry + compact 导入坐标 + 保存当前版本 (no edge clipping).
        self.name = tk.StringVar(value=self.identity['field_name'])
        row = ttk.Frame(f)
        row.pack(fill='x', pady=(0, 4))
        ttk.Label(row, text='地块名').pack(side='left')
        ttk.Entry(row, textvariable=self.name, width=14).pack(
            side='left', fill='x', expand=True, padx=(4, 4)
        )
        ttk.Button(row, text='导入坐标', width=8, command=self.import_coordinates).pack(
            side='left', padx=(0, 3)
        )
        ttk.Button(row, text='保存当前版本', width=12, command=self.save_field).pack(side='left')

        # Workflow module: swapped step 1/2 order, parameter draft dropdown, conditional progress bar below feedback.
        wf = ttk.Frame(f)
        wf.pack(fill='x', pady=(2, 2))
        ttk.Label(wf, text='检查多边形 → 参数草稿 → 生成候选。').pack(anchor='w', pady=(0, 3))
        ttk.Button(wf, text='1 检查多边形', command=self.preview).pack(fill='x', pady=1)
        self.param_draft_btn = ttk.Button(
            wf, text='2 参数草稿', command=self.toggle_param_draft_drawer
        )
        self.param_draft_btn.pack(fill='x', pady=1)
        ttk.Button(wf, text='3 生成候选路线', command=self.plan).pack(fill='x', pady=1)
        ttk.Button(wf, text='取消本次规划', command=self.cancel_plan).pack(fill='x', pady=1)

        # Feedback hint sits fixed directly below 取消本次规划.
        self.preview_text = tk.StringVar(value='等待至少三个有序边界点。')
        ttk.Label(wf, textvariable=self.preview_text, wraplength=390).pack(
            fill='x', anchor='w', pady=(4, 0)
        )

        # Progress bar + stage hint are only packed when planning is active; zero blank space otherwise.
        self._progress_frame = ttk.Frame(wf)
        self.progress_bar = ttk.Progressbar(
            self._progress_frame, mode='determinate', maximum=100, variable=self.progress_value
        )
        self.progress_bar.pack(fill='x', pady=(0, 2))
        ttk.Label(
            self._progress_frame,
            textvariable=self.progress_stage_text,
            foreground=UI_COLORS['accent'],
            wraplength=390,
        ).pack(fill='x', anchor='w')

        # Historical fields grow toward the drawer bottom as window height permits.
        ttk.Label(f, text='历史地块：').pack(anchor='w', pady=(4, 0))
        lib_wrap = ttk.Frame(f)
        lib_wrap.pack(fill='both', expand=True)
        lib_scroll = ttk.Scrollbar(lib_wrap, orient='vertical')
        lib_scroll.pack(side='right', fill='y')
        self.library = ttk.Treeview(
            lib_wrap,
            columns=('name', 'rev'),
            show='headings',
            height=6,
            yscrollcommand=lib_scroll.set,
        )
        self.library.heading('name', text='地块名称')
        self.library.heading('rev', text='版本')
        self.library.column('name', width=280)
        self.library.column('rev', width=75)
        self.library.pack(side='left', fill='both', expand=True)
        lib_scroll.configure(command=self.library.yview)

        row = ttk.Frame(f)
        row.pack(fill='x', pady=(4, 0))
        ttk.Button(row, text='加载选中版本', command=self.load_selected_history).pack(
            side='left', fill='x', expand=True
        )
        ttk.Button(row, text='刷新历史', command=self.refresh_library).pack(
            side='left', fill='x', expand=True, padx=(3, 0)
        )

        self._build_param_draft_popup()

        # Ensure mouse wheel works cleanly over widgets inside the scrollable drawer.
        for child in f.winfo_children():
            if child not in (point_wrap, lib_wrap):
                self._bind_vertical_wheel(child, self._drawer_canvas)

    def build_parameter_tab(self):
        f = self.param_tab
        heading = ttk.Frame(f)
        heading.pack(fill='x', pady=(0, 8))
        ttk.Label(heading, text='系统参数配置', font=('TkDefaultFont', 13, 'bold')).pack(anchor='w')
        ttk.Label(
            heading,
            text='高级精度与规划预算、车辆标定（只读）及后续预留参数；修改可编辑参数后自动保存草稿。',
            foreground='#637083',
        ).pack(anchor='w', pady=(2, 0))
        scroll_host = ttk.Frame(f)
        scroll_host.pack(fill='both', expand=True)
        canvas = tk.Canvas(scroll_host, highlightthickness=0, background='#eef1f4')
        scrollbar = ttk.Scrollbar(scroll_host, orient='vertical', command=canvas.yview)
        scrollbar.pack(side='right', fill='y')
        canvas.pack(side='left', fill='both', expand=True)
        canvas.configure(yscrollcommand=scrollbar.set)
        form = ttk.Frame(canvas)
        window = canvas.create_window(0, 0, window=form, anchor='nw')
        form.bind('<Configure>', lambda _e: canvas.configure(scrollregion=canvas.bbox('all')))
        canvas.bind('<Configure>', lambda e: canvas.itemconfigure(window, width=e.width))
        self._bind_vertical_wheel(canvas, canvas)
        self._bind_vertical_wheel(form, canvas)
        self.param_widgets = {}
        self.suspend_parameter_trace = True
        row = 0
        group = None
        group_items = []

        def add_group_card(group_name, items, card_row):
            card = tk.Frame(
                form, bg='#ffffff', highlightbackground='#d5dde6', highlightthickness=1, padx=16, pady=12
            )
            card.grid(row=card_row, column=0, columnspan=2, sticky='ew', pady=(0, 8))
            tk.Label(
                card, text=group_name, bg='#ffffff', fg=UI_COLORS['ink'],
                font=('TkDefaultFont', 10, 'bold'), anchor='w'
            ).grid(row=0, column=0, columnspan=2, sticky='ew', pady=(0, 8))
            tk.Frame(card, bg='#e4e9ef', height=1).grid(
                row=1, column=0, columnspan=2, sticky='ew', pady=(0, 5)
            )
            for column in range(2):
                card.columnconfigure(column, weight=1, uniform='parameter_column')
            for item_index, (name, spec) in enumerate(items):
                col = item_index % 2
                field_row = 2 + (item_index // 2) * 2
                cell = tk.Frame(card, bg='#ffffff', padx=(0 if col == 0 else 14), pady=5)
                cell.grid(row=field_row, column=col, sticky='nsew', padx=(0, 8 if col == 0 else 0))
                cell.columnconfigure(1, weight=1)
                label = tk.Label(
                    cell, text=spec['label'], bg='#ffffff', fg=UI_COLORS['ink'],
                    font=('TkDefaultFont', 9, 'bold'), anchor='w', wraplength=210, justify='left'
                )
                label.grid(row=0, column=0, sticky='w', padx=(0, 8))
                var, choices = self._parameter_ui_var(name)
                widget = (
                    ttk.Combobox(cell, textvariable=var, values=choices, width=16, state='readonly')
                    if choices
                    else ttk.Entry(cell, textvariable=var, width=18)
                )
                widget.grid(row=0, column=1, sticky='ew')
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

        for name, spec in self._system_config_parameter_items():
            if spec['group'] != group:
                if group_items:
                    add_group_card(group, group_items, row)
                    row += 1
                group = spec['group']
                group_items = []
            group_items.append((name, spec))
        if group_items:
            add_group_card(group, group_items, row)
        form.columnconfigure(0, weight=1)
        self.param_hint = tk.StringVar(value='参数修改后自动保存草稿。')
        self.update_parameter_states()
        self.suspend_parameter_trace = False

    def build_result_tab(self):
        f = self.result_tab
        # Three adjustable areas: route table (top), then preview/control panes.
        self.route_result_split = tk.PanedWindow(
            f, orient='vertical', sashwidth=7, sashpad=1, sashrelief='raised',
            bg='#d6dde5', bd=0, relief='flat', opaqueresize=True,
        )
        self.route_result_split.pack(fill='both', expand=True)
        table_area = ttk.Frame(self.route_result_split)
        bottom = ttk.Frame(self.route_result_split)
        self.route_result_split.add(table_area, minsize=90, stretch='always')
        self.route_result_split.add(bottom, minsize=130, stretch='always')
        self.route_bottom_split = tk.PanedWindow(
            bottom, orient='horizontal', sashwidth=7, sashpad=1, sashrelief='raised',
            bg='#d6dde5', bd=0, relief='flat', opaqueresize=True,
        )
        self.route_bottom_split.pack(fill='both', expand=True)
        # Top Area: fixed-width table columns; the whole table fills its pane.
        cand_wrap = ttk.Frame(table_area)
        cand_wrap.pack(fill='both', expand=True, pady=(0, 2))
        cand_scroll = ttk.Scrollbar(cand_wrap, orient='vertical')
        cand_scroll.pack(side='right', fill='y')
        self.candidates = ttk.Treeview(
            cand_wrap,
            columns=('name', 'whole', 'safe', 'length', 'point_count', 'state'),
            show='headings',
            height=7,
            selectmode='extended',
            yscrollcommand=cand_scroll.set,
        )
        self._candidate_columns = (
            ('name', '路线', 0.24),
            ('whole', '整块 %', 0.14),
            ('safe', '安全内区 %', 0.17),
            ('length', '长度 m', 0.14),
            ('point_count', '路径点数量', 0.17),
            ('state', '检查', 0.14),
        )
        for col, title, _fraction in self._candidate_columns:
            self.candidates.heading(col, text=title)
            self.candidates.column(col, width=100, minwidth=40, stretch=False, anchor='center')
        self.candidates.pack(side='left', fill='both', expand=True)
        self.candidates.bind('<Button-1>', self._block_candidate_column_resize, add='+')
        cand_wrap.bind('<Configure>', self._resize_candidate_columns, add='+')
        cand_scroll.configure(command=self.candidates.yview)
        self.candidates.bind('<<TreeviewSelect>>', self.select_route)

        # Bottom-Left: PNG Auto-Preview & Side-by-Side Comparison Panel
        png_card = tk.Frame(
            self.route_bottom_split,
            bg='#ffffff',
            highlightbackground='#b5bcc4',
            highlightthickness=1,
        )
        right = ttk.Frame(self.route_bottom_split)
        self.route_bottom_split.add(png_card, minsize=180, stretch='always')
        self.route_bottom_split.add(right, minsize=150, stretch='always')
        png_head = tk.Frame(png_card, bg='#e9ecef')
        png_head.pack(fill='x')
        self.route_png_title = tk.StringVar(value='路线 PNG 预览（点击上方路线自动加载）')
        tk.Label(
            png_head,
            textvariable=self.route_png_title,
            bg='#e9ecef',
            fg=UI_COLORS['ink'],
            font=('TkDefaultFont', 9, 'bold'),
            anchor='w',
            padx=8,
            pady=4,
        ).pack(side='left', fill='x', expand=True)
        self.route_png_back_btn = ttk.Button(
            png_head, text='返回单图', command=self._exit_compare_mode
        )
        self.route_png_body = tk.Frame(png_card, bg='#f1f3f0')
        self.route_png_body.pack(fill='both', expand=True)
        self.route_png_body.bind('<Configure>', self._on_route_png_body_configure, add='+')

        # Bottom-Right: Figure 2 Controls Panel
        self.metric_text = tk.StringVar(value='规划结果仅预览，不发送 ROS 命令。')
        metrics = ttk.Label(right, textvariable=self.metric_text, wraplength=420, justify='left')
        metrics.pack(fill='x', pady=(0, 4))
        metrics.bind('<Configure>', lambda e: metrics.configure(wraplength=max(120, e.width-8)))
        ttk.Button(right, text='查看分段与安全预留', command=self.show_route_details).pack(fill='x', pady=(0, 3))
        ttk.Button(right, text='打开当前实验文件夹', command=self.save_experiment).pack(fill='x')
        self.ros_button = ttk.Button(right, text='连接 ROS 并发布预览', command=self.toggle_ros_preview)
        self.ros_button.pack(fill='x', pady=3)
        ttk.Label(
            right,
            text='仅向 /field_capture/selected_path_preview 发布选中且通过预览检查的路线；不会发送底盘命令。',
            wraplength=420,
        ).pack(anchor='w')
        ttk.Button(right, text='加载历史实验 index.json', command=self.load_experiment).pack(fill='x', pady=3)
        ttk.Button(right, text='比较多个路线', command=self.compare_selected_pngs).pack(fill='x', pady=3)
        ttk.Label(right, text='历史实验 / 当前对比').pack(anchor='w', pady=(2, 0))
        hist_wrap = ttk.Frame(right)
        hist_wrap.pack(fill='both', expand=True)
        hist_scroll = ttk.Scrollbar(hist_wrap, orient='vertical')
        hist_scroll.pack(side='right', fill='y')
        self.history = tk.Listbox(hist_wrap, height=6, yscrollcommand=hist_scroll.set)
        self.history.pack(side='left', fill='both', expand=True)
        hist_scroll.configure(command=self.history.yview)
        self.history.bind('<Double-1>', self.load_history_experiment)
        ttk.Button(right, text='刷新实验历史', command=self.refresh_experiments).pack(fill='x', pady=(3, 0))
        self.route_result_split.bind('<Configure>', self._initialize_result_sashes, add='+')
        self.root.after_idle(self._initialize_result_sashes)

    def build_history_log_tab(self):
        f = self.history_log_tab
        header = ttk.Frame(f)
        header.pack(fill='x')
        ttk.Label(header, text='历史日志记录', font=('TkDefaultFont', 13, 'bold')).pack(side='left')
        actions = ttk.Frame(header)
        actions.pack(side='right')
        ttk.Button(actions, text='保存当前日志', width=14, command=self.save_current_log).pack(
            side='left', padx=(0, 8)
        )
        ttk.Button(actions, text='查看历史日志', width=14, command=self.view_history_log).pack(side='left')
        ttk.Label(
            f,
            text='按时间顺序逐条记录工作台操作、几何检查、参数草稿与规划任务状态。',
            foreground='#536071',
        ).pack(anchor='w', pady=(2, 8))
        ttk.Label(f, textvariable=self.log_storage_hint, foreground='#637083').pack(
            anchor='w', pady=(0, 6)
        )
        log_wrap = ttk.Frame(f)
        log_wrap.pack(fill='both', expand=True)
        log_scroll = ttk.Scrollbar(log_wrap, orient='vertical')
        log_scroll.pack(side='right', fill='y')
        self.log_text = tk.Text(
            log_wrap,
            wrap='word',
            state='disabled',
            bg='#ffffff',
            fg=UI_COLORS['ink'],
            font=('TkFixedFont', 10),
            padx=10,
            pady=8,
            relief='solid',
            bd=1,
            yscrollcommand=log_scroll.set,
        )
        self.log_text.pack(side='left', fill='both', expand=True)
        log_scroll.configure(command=self.log_text.yview)
        self.log_text.tag_configure('ts', foreground='#5a6675')
        self.log_text.tag_configure('INFO', foreground='#1e5bb8', font=('TkFixedFont', 10, 'bold'))
        self.log_text.tag_configure('SUCCESS', foreground='#1f6f36', font=('TkFixedFont', 10, 'bold'))
        self.log_text.tag_configure('WARN', foreground='#9a630a', font=('TkFixedFont', 10, 'bold'))
        self.log_text.tag_configure('ERROR', foreground='#b42318', font=('TkFixedFont', 10, 'bold'))
        self.log_text.tag_configure('msg', foreground=UI_COLORS['ink'])
        self.log_text.configure(state='normal')
        for ts, level, message in self._log_entries:
            self.log_text.insert('end', f'[{ts}] ', 'ts')
            self.log_text.insert('end', f'[{level}] ', level)
            self.log_text.insert('end', f'{message}\n', 'msg')
        self.log_text.see('end')
        self.log_text.configure(state='disabled')

    def add_manual_point(self):
        try:
            self.session.add(
                float(self.xy_vars[0].get()), float(self.xy_vars[1].get()), 0.45, 'standalone_manual'
            )
        except (ValueError, TypeError) as exc:
            messagebox.showerror('点位无效', str(exc))
            return
        self.changed('已添加边界点。')

    def add_world_point(self, p):
        try:
            self.session.add(float(p[0]), float(p[1]), 0.45, 'standalone_map_click')
        except ValueError as exc:
            self.status.set(str(exc))
            return
        # Keep add_point_mode active until manually toggled off by the user.
        self.changed('已在地图上添加边界点。')

    def on_resize(self, event):
        self.viewport.resize(event.width, event.height, preserve_view=True)
        self.draw_map()

    def on_wheel(self, event, factor=None):
        if factor is None:
            factor = 1.15 if event.delta > 0 else 1 / 1.15
        self.viewport.zoom_at(factor, (event.x, event.y))
        self.draw_map()
        return 'break'

    def on_press(self, event):
        self._pressed_path_point = None
        current = self._map_tags_at(event.x, event.y)
        self._pressed_map_action = next((tag for tag in self._map_button_actions if tag in current), None)
        if 'add_point_hint' in current:
            self._pressed_map_action = 'add_point_hint'
        if self._pressed_map_action or 'ui_map_card' in current:
            self._drag = None
            return 'break'
        self._pressed_path_point = self._find_path_point_at(event.x, event.y)
        if self._pressed_path_point is not None:
            self._drag = None
            return 'break'
        if self._begin_edge_rotation(event):
            self._drag = None
            return 'break'
        self._drag = (event.x, event.y, event.x, event.y)

    def on_drag(self, event):
        if self._edge_rotation is not None:
            self._rotate_boundary_edge(event)
            return 'break'
        if self._drag is None:
            return
        x0, y0, x1, y1 = self._drag
        if math.hypot(event.x - x0, event.y - y0) > 3:
            self.viewport.pan_pixels(event.x - x1, event.y - y1)
        self._drag = (x0, y0, event.x, event.y)
        self.draw_map()

    def on_release(self, event):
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
            else:
                self._run_map_action(self._map_button_actions[pressed])
            return 'break'
        if self._drag is None:
            return
        x0, y0, _x1, _y1 = self._drag
        self._drag = None
        if (
            'ui_map_button' not in current
            and 'ui_map_card' not in current
            and self.add_point_mode.get()
            and math.hypot(event.x - x0, event.y - y0) <= 3
        ):
            self.add_world_point(self.viewport.canvas_to_world((event.x, event.y)))
        elif self._selected_path_point is not None:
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
        if self.show_field_layer.get():
            if len(self.session.points) >= 3:
                pts = [xy(p) for p in self.session.points] + [xy(self.session.points[0])]
                c.create_polygon(
                    *[v for p in pts for v in p], fill='#d9b85a', stipple='gray50', outline='', tags='field_fill'
                )
            if len(self.session.points) >= 2:
                pts = list(self.session.points) + (
                    self.session.points[:1] if len(self.session.points) >= 3 else []
                )
                pixels = [xy(p) for p in pts]
                c.create_line(
                    *[v for p in pixels for v in p],
                    fill='#90651f',
                    width=2,
                    smooth=False,
                    tags='field_boundary',
                )
            for i, p in enumerate(self.session.points, 1):
                x, y = xy(p)
                c.create_oval(x - 5, y - 5, x + 5, y + 5, fill='#fff0a1', outline='#6b4b1c')
                c.create_text(x + 12, y - 12, text=f'P{i}', fill='#17232b')
        if self.show_field_layer.get() and not self.show_route_points.get():
            for i in route_indices:
                if i >= len(self.routes):
                    continue
                route = self.routes[i]
                for segment in route_segments(route):
                    pts = [xy(p) for p in segment['points']]
                    if len(pts) > 1:
                        c.create_line(
                            *[v for p in pts for v in p],
                            fill=LAYER_COLORS['work'],
                            width=3,
                            dash=(),
                            smooth=False,
                            tags='route_layer',
                        )
                # Direction cues belong only to the continuous-line view.
                points = list(zip(route.get('x', []), route.get('y', [])))
                headings = route.get('yaw', [])
                stride = max(1, len(points) // 10)
                for point_index in range(stride, min(len(points)-1, len(headings)), stride):
                    x, y = xy(points[point_index])
                    angle = headings[point_index]
                    c.create_line(
                        x-5*math.cos(angle), y+5*math.sin(angle),
                        x+8*math.cos(angle), y-8*math.sin(angle),
                        fill='#fff5dc', width=1.5, arrow='last',
                        arrowshape=(6, 7, 3), tags='route_direction',
                    )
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
            c.create_oval(x - 6, y - 6, x + 6, y + 6, fill='#18a7e0', outline='white')
        self._draw_boundary_angle_hint()
        self._draw_selected_path_point_info(w, h)
        self._draw_map_overlays(w, h)

    def changed(self, text):
        self.cancel_plan(silent=True)
        self.result_task = None
        self.current_index_path = None
        self.session._invalidate()
        self.confirmed_id = ''
        self.routes = []
        if hasattr(self, 'candidates'):
            self.candidates.delete(*self.candidates.get_children())
        self.loaded_experiment_path = None
        self.loaded_experiment = None
        self.point_list.delete(0, 'end')
        for i, p in enumerate(self.session.points, 1):
            self.point_list.insert('end', f'P{i}: ({p[0]:.3f}, {p[1]:.3f}) m')
        self.point_list.see('end')
        self.preview_text.set(text)
        self.status.set(text)
        self.update_parameter_states()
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
            self.cancel_plan(silent=True)
            self.parameters = proposed
            self.result_task = None
            self.current_index_path = None
            self.routes = []
            self.loaded_experiment_path = None
            self.loaded_experiment = None
            if hasattr(self, 'candidates'):
                self.candidates.delete(*self.candidates.get_children())
            if self.session.fit is not None and self.session.confirmed and len(self.session.points) >= 3:
                self.confirmed_id = snapshot_id(boundary_id(self.session.points), self.parameters)
            self.draw_map()
            self.save_draft()
            if notify:
                self.status.set('参数草稿已自动保存。')
        return True

    def _hide_progress(self):
        if self._progress_frame is not None and self._progress_frame.winfo_manager():
            self._progress_frame.pack_forget()

    def preview(self):
        """Check polygon geometry and directly mark it ready for planning (snapshot step removed)."""
        self.close_param_draft_drawer()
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
            messagebox.showerror('地块检查失败', str(exc))
            return
        self.identity['field_name'] = self.name.get().strip() or '未命名地块'
        self.result_task = None
        self.current_index_path = None
        self.routes = []
        if hasattr(self, 'candidates'):
            self.candidates.delete(*self.candidates.get_children())
        msg = f'检查通过：{len(result.points)} 点；面积 {result.area:.2f} m²；周长 {result.perimeter:.2f} m。可规划。'
        self.preview_text.set(msg)
        self.param_hint.set(msg)
        self.status.set(msg)
        self._hide_progress()
        self.progress_value.set(0.0)
        self.progress_stage_text.set('')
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
        self.cancel_plan(silent=True)
        if proposed != self.parameters:
            self.parameters = proposed
            self.result_task = None
            self.current_index_path = None
            self.routes = []
            self.loaded_experiment_path = None
            self.loaded_experiment = None
            self.candidates.delete(*self.candidates.get_children())
            if self.session.fit is not None and self.session.confirmed and len(self.session.points) >= 3:
                self.confirmed_id = snapshot_id(boundary_id(self.session.points), self.parameters)
            self.draw_map()
        self.update_parameter_states()
        self.status.set('参数草稿已保存并应用。')
        self.param_hint.set('参数草稿已保存并应用；可运行检查多边形或直接生成候选路线。')
        self._hide_progress()
        self.progress_value.set(0.0)
        self.progress_stage_text.set('')
        self.save_draft()

    def confirm_snapshot(self):
        """Compatibility alias: check polygon and ready state in one step."""
        self.preview()

    def plan(self):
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
            self.cancel_plan(silent=True)
            if self.parameters['start_source'] == 'current_pose' and (
                self.pose is None
                or self.pose_received_at is None
                or time.monotonic() - self.pose_received_at > 2.0
            ):
                raise ValueError('当前 ROS 位姿超过 2 秒未更新；请恢复定位，或改用指定起点/边界起点。')
            self.current_index_path = None
            self.result_task = None
            self.routes = []
            self.candidates.delete(*self.candidates.get_children())
            self.draw_map()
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
            self.worker.start()
            child.close()
        except Exception as exc:
            if 'child' in locals():
                child.close()
            self.cancel_plan(silent=True)
            messagebox.showerror('规划失败', str(exc))
            return
        self.progress_value.set(10.0)
        self.progress_stage_text.set('当前阶段：初始化规划任务与离散栅格...')
        if self._progress_frame is not None and not self._progress_frame.winfo_manager():
            self._progress_frame.pack(fill='x', pady=(4, 0))
        self.status.set('正在本地计算候选；界面仍可交互，可随时取消。')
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
                        self.progress_value.set(max(0.0, min(99.0, float(result['progress']))))
                    if result.get('route_index'):
                        self.progress_stage_text.set(
                            f"已生成候选路径 #{result['route_index']}，继续优化评估..."
                        )
                    elif result.get('stage'):
                        self.progress_stage_text.set(f"当前阶段：{result['stage']}")
                    continue
                self.cancel_plan(silent=True)
                if 'error' in result:
                    raise ValueError(result['error'])
                if task['confirmed_snapshot_id'] != self.confirmed_id:
                    return
                self.result_task = task
                self.routes = task.get('result_routes', [])
                index = Path(result['index_file'])
                if index.parent.parent.resolve() != (self.data_directory / 'standalone_experiments').resolve():
                    raise ValueError('规划器返回的历史路径不在当前实验库中。')
                self._hide_progress()
                self.progress_value.set(0.0)
                self.progress_stage_text.set('')
                self.populate_candidates()
                self.load_experiment_path(index)
                self.result_task = task
                self.current_index_path = index
                return
            est = min(92.0, 12.0 + (elapsed / max(2.5, timeout * 0.25)) * 80.0)
            self.progress_value.set(est)
            if est < 30.0:
                stage_text = '当前阶段：构建作业区域约束与起始位姿...'
            elif est < 52.0:
                stage_text = '当前阶段：正在生成候选路径 #1...'
            elif est < 74.0:
                stage_text = '当前阶段：正在生成候选路径 #2...'
            else:
                stage_text = '当前阶段：正在生成并评估候选路径 #3...'
            self.progress_stage_text.set(stage_text)
            if elapsed > timeout:
                raise ValueError('规划预算超时；本轮计算已取消，旧结果不会覆盖新任务。')
            if not self.worker.is_alive():
                raise ValueError('规划进程结束但没有返回有效结果。')
        except (OSError, ValueError, EOFError) as exc:
            self.cancel_plan(silent=True)
            self._hide_progress()
            self.progress_value.set(0.0)
            self.progress_stage_text.set('')
            self.status.set('规划失败：' + str(exc))
            return
        self.root.after(100, self.poll_plan)

    def cancel_plan(self, silent=False):
        if self.worker is not None:
            if self.worker.is_alive():
                self.worker.terminate()
            self.worker.join(timeout=0.5)
            self.worker.close()
            self.worker = None
        if self.worker_pipe is not None:
            self.worker_pipe.close()
            self.worker_pipe = None
        self._hide_progress()
        self.progress_value.set(0.0)
        self.progress_stage_text.set('')
        if not silent:
            self.status.set('本轮规划已取消；未生成新的候选路线。')

    def close(self):
        self.cancel_plan(silent=True)
        if self.ros_preview is not None:
            self.ros_preview.close()
            self.ros_preview = None
        self.root.destroy()

    def populate_candidates(self):
        self.candidates.delete(*self.candidates.get_children())
        self._route_compare_mode = False
        self._route_png_images.clear()
        self._route_png_render_signature = None
        for i, route in enumerate(self.routes):
            e = route.get('evaluation', {})
            self.candidates.insert(
                '',
                'end',
                iid=str(i),
                values=(
                    route['display_name'],
                    f"{e.get('whole_field_coverage_percent', 0):.1f}",
                    f"{e.get('safe_interior_coverage_percent', 0):.1f}",
                    f"{route.get('length_m', 0):.1f}",
                    str(len(self._route_points(route))),
                    '通过' if route.get('feasible') else '拒绝',
                ),
            )
        first = next((i for i, route in enumerate(self.routes) if route.get('feasible')), 0)
        if self.routes:
            self.candidates.selection_set(str(first))
            self.select_route()
        else:
            self._refresh_route_png_panel()
        self.draw_map()

    def select_route(self, _event=None):
        selected = self.candidates.selection()
        if not selected:
            self._refresh_route_png_panel()
            return
        route_index = int(selected[0])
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
        self.metric_text.set(
            f"{route.get('display_name', '候选路线')} · 规划等效覆盖估算\n"
            f"整块覆盖 {metric('whole_field_coverage_percent', '%')} / 安全内区 {metric('safe_interior_coverage_percent', '%')}\n"
            f"漏覆盖 {metric('whole_field_uncovered_area_m2', ' m²')} / 重复 {metric('whole_field_repeated_area_m2', ' m²')}\n"
            f"作业 {metric('work_length_m', ' m')} / 转场 {metric('transit_length_m', ' m')}\n"
            f"路径点 {len(self._route_points(route))} 个 · "
            f"{'阿克曼几何通过' if e.get('ackermann_geometry_passed') else '阿克曼几何未确认'}\n"
            '跟踪未验收，同速后桥滑移未标定。'
        )
        if self.ros_preview is not None and route.get('feasible'):
            try:
                self.ros_preview.publish(route)
            except (ValueError, RuntimeError) as exc:
                self.status.set('ROS 预览发布失败：' + str(exc))
        self._refresh_route_png_panel()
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
            self.ros_button.configure(text='连接 ROS 并发布预览')
            self.status.set('ROS 预览连接已关闭。')
            return
        try:
            from mower_field_capture.ros_preview_adapter import RosPreviewPublisher

            callbacks = {
                'map': self.on_ros_map,
                'pose': self.on_ros_pose,
                'routes': self.on_ros_routes,
                'status': self.on_ros_status,
            }
            self.ros_preview = RosPreviewPublisher(callbacks=callbacks)
            self.ros_button.configure(text='断开 ROS 预览')
            self.ros_poll_generation += 1
            poll_generation = self.ros_poll_generation
            selected = self.candidates.selection()
            if selected:
                self.select_route()
            self.root.after(50, self.poll_ros_preview, poll_generation)
            self.status.set('已连接 ROS；仅发布所选路线预览，不发布车辆控制命令。')
        except Exception as exc:
            self.ros_preview = None
            self.status.set('ROS 连接失败；独立规划仍可使用：' + str(exc))

    def poll_ros_preview(self, generation=None):
        generation = self.ros_poll_generation if generation is None else generation
        if self.ros_preview is None or generation != self.ros_poll_generation:
            return
        try:
            self.ros_preview.drain_callbacks()
        except Exception as exc:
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
        self.changed('已撤销末点；请重新运行检查多边形。')

    def reset(self):
        self.session.reset()
        self.identity = new_identity('独立规划地块')
        self.changed('地块已清空。')

    def load_field(self):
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
        try:
            self.load_path(self.draft_path, allow_partial=True)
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
            session = CaptureSession(minimum_edge=1.0, minimum_area=4.0, minimum_point_distance=0.05)
            for point in rows:
                session.add(*point, source='coordinate_file')
            session.preview()
            from shapely.geometry import Polygon

            if not Polygon(LAWN).covers(Polygon([(p[0], p[1]) for p in session.points])):
                raise ValueError('坐标地块必须完全位于中央绿色作业区域内。')
            self.session = session
            self.identity = new_identity(Path(name).stem)
            self.name.set(self.identity['field_name'])
            self.confirmed_id = ''
            self.routes = []
            self.loaded_experiment = None
            self.loaded_experiment_path = None
            self.changed(f'已导入 {len(rows)} 个 world 米制坐标点；请运行检查多边形。')
        except (OSError, ValueError, TypeError) as exc:
            messagebox.showerror('坐标导入失败', str(exc))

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
            self.refresh_library()
            self.status.set(f'地块版本已保存：{path}（{len(valid.points)} 点，旧确认未沿用）。')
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
        if selected:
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
        self.identity.update({k: v for k, v in value.items() if k in self.identity})
        self.name.set(self.identity['field_name'])
        self.suspend_parameter_trace = True
        for key, var in self.param_vars.items():
            val = parameters[key]
            var.set(json.dumps(val, ensure_ascii=False) if isinstance(val, (list, dict, bool)) else str(val))
        self.suspend_parameter_trace = False
        self.update_parameter_states()
        self.changed('地块已加载；点数不少于 3 时请运行检查多边形，旧确认不会沿用。')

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
        if selected and selected[0] < len(self.experiments):
            self.load_experiment_path(Path(self.experiments[selected[0]]))

    def refresh_experiments(self):
        paths = sorted(self.experiment_directory.glob('*/index.json'), reverse=True)
        self.experiments = [str(path) for path in paths]
        if hasattr(self, 'history'):
            self.history.delete(0, 'end')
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
                filename = f'{path.parent.name}_index.json'
                self._append_log(f'历史实验入口整理失败：{path.parent.name}；{exc}', 'WARN')
            if hasattr(self, 'history'):
                self.history.insert('end', filename)

    def load_experiment_path(self, path):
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
            self.cancel_plan(silent=True)
            self.result_task = None
            self.ros_lawn = tuple(tuple(p) for p in map_polygon)
            self.ros_map_data = value.get('map_snapshot')
            self.session = session
            self.parameters = params
            self.confirmed_id = ''
            self.session.confirmed = False
            self.identity.update(
                field_id=value.get('field_id', self.identity['field_id']),
                field_name=value.get('field_name', '历史地块'),
                revision=value.get('revision', 0),
            )
            self.name.set(self.identity['field_name'])
            self.suspend_parameter_trace = True
            for key, var in self.param_vars.items():
                val = params[key]
                var.set(json.dumps(val, ensure_ascii=False) if isinstance(val, (list, dict, bool)) else str(val))
            self.suspend_parameter_trace = False
            self.update_parameter_states()
            self._route_compare_mode = False
            self._route_png_images.clear()
            self._route_png_render_signature = None
            for child in self.candidates.get_children():
                self.candidates.delete(child)
            self.routes = []
            for i, item in enumerate(value.get('all_candidates', [])):
                route = dict(item)
                route.setdefault('segments', [])
                if not route['segments'] and route.get('x'):
                    route['segments'] = [dict(kind='UNKNOWN', purpose='legacy_unclassified',
                                              points=list(zip(route['x'], route['y'])))]
                self.routes.append(route)
                e = route.get('evaluation', {})
                self.candidates.insert(
                    '',
                    'end',
                    iid=str(i),
                    values=(
                        route.get('display_name', f'割草路径_{i+1}'),
                        f"{e.get('whole_field_coverage_percent', 0):.1f}",
                        f"{e.get('safe_interior_coverage_percent', 0):.1f}",
                        f"{route.get('length_m', 0):.1f}",
                        str(len(self._route_points(route))),
                        '历史',
                    ),
                )
            self.loaded_experiment_path = path
            self.loaded_experiment = value
            self.result_task = None
            self.current_index_path = path
            self.identity['field_name'] = value.get('field_name', '历史地块')
            self.status.set(
                f"历史实验已加载：{value.get('field_name', '')}；代次 {value.get('planner_generation')}；边界已重新校验，旧确认未沿用。"
            )
            if self.routes:
                self.candidates.selection_set('0')
                self.select_route()
            else:
                self._refresh_route_png_panel()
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
        self.route_result_split.sash_place(0, 0, max(70, int(height * .25)))
        self.route_bottom_split.sash_place(0, max(160, int(width * .75)), 0)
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
