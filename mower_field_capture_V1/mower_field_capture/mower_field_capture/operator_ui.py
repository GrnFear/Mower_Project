"""Integrated mower capture, coverage review, manual control and diagnostics UI."""
import json
import math
from pathlib import Path
import shlex
import time
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import rclpy
from common_msgs.msg import DriveCommand
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Path as RosPath
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float64, String
from std_srvs.srv import SetBool
from visualization_msgs.msg import Marker, MarkerArray

from mower_control.command_protocol import CommandSequence
from mower_control.kinematics import (GEAR_FORWARD, GEAR_NEUTRAL, GEAR_REVERSE,
    max_center_steering_angle, solve_drive_setpoint_from_steering)
from mower_path_export.rendering import marker_map
from mower_field_capture.map_view import MapViewport


class OperatorUI(Node):
    def __init__(self, root):
        super().__init__('mower_operator_ui')
        self.root = root
        self.sequence = CommandSequence('operator_ui')
        self.gear = GEAR_NEUTRAL
        self.steering = 0.0
        self.speed = 0.20
        self.braking = False
        self.active = False
        self.owns_manual = False
        self.drive_token = 0
        self.estopped = False
        self.closed = False
        self.tracking_ready = False
        self.pending_command = None
        self.pending_since = 0.0
        self.last_name = None
        self.last_selection = None
        self.last_export_status = None
        self.pose = None
        self.corners = []
        self.gateway = {}
        self.sim_wheels = [None, None]
        self.logs = []
        self.raw_logs = []
        self.parameter_specs = []
        self.parameter_vars = {}
        self.backend_parameters = None
        self.capture_state = {}
        self.export_index = None
        self.export_key = None
        self.library_entries = []
        self.candidate_rows = []
        self.lawn = None
        # Keep this import local so offline UI harnesses can construct the class.
        from mower_field_capture.map_view import MapViewport
        self.viewport=MapViewport(margin=30.0)
        self._drag_origin=None
        self._layer_ids=[]
        self.cmd = self.create_publisher(String, '/field_capture/command', 10)
        self.drive = self.create_publisher(DriveCommand, '/control/manual/operator_ui', 1)
        self.stop = self.create_client(SetBool, '/control/emergency_stop')
        self.auto = self.create_client(SetBool, '/control/auto_enable')
        self.tracking_enable = self.create_client(SetBool, '/tracking/enable')
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/field_capture/status', self.on_capture, retained)
        self.create_subscription(String, '/field_capture/gateway_status', self.on_gateway, retained)
        self.create_subscription(String, '/control/mode', self.on_mode, retained)
        self.create_subscription(PoseStamped, '/localization/base_pose', self.on_pose, 10)
        self.create_subscription(Marker, '/field_capture/lawn_map', self.on_map, retained)
        self.create_subscription(MarkerArray, '/field_capture/route_markers', self.on_markers, retained)
        self.create_subscription(Float64, '/sim/rear_axle/left_wheel_velocity',
            lambda m: self.on_wheel(0, m), 10)
        self.create_subscription(Float64, '/sim/rear_axle/right_wheel_velocity',
            lambda m: self.on_wheel(1, m), 10)
        self.create_subscription(String, '/tracking/status', self.on_tracking, 10)
        self.create_subscription(String, '/tracking/route_status', self.on_route_status, retained)
        self.create_subscription(String, '/field_capture/export_status',
            lambda m: self.on_export(m), retained)
        root.title('割草机操作台')
        root.geometry('1440x900')
        root.minsize(1150,760)
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.bind('<FocusOut>',lambda _e:root.after(100,self.check_focus))
        style=ttk.Style(root)
        style.theme_use('clam')
        style.configure('.',foreground='#182630',background='#f3f5f6')
        style.map('TButton',foreground=[('disabled','#58636b')])
        style.map('TLabel',foreground=[('disabled','#58636b')])
        style.map('TEntry',foreground=[('disabled','#58636b')])
        self.build()
        root.after(50, self.poll)
        root.after(100, self.publish_drive)

    def build(self):
        shell = ttk.Frame(self.root, padding=8); shell.pack(fill='both', expand=True)
        self.banner = tk.StringVar(value='连接中；操作台未接管手动驾驶')
        ttk.Label(shell, textvariable=self.banner, font=('TkDefaultFont', 13, 'bold')).pack(anchor='w')
        split = ttk.Panedwindow(shell, orient=tk.HORIZONTAL); split.pack(fill='both', expand=True, pady=8)
        left = ttk.Frame(split); right = ttk.Frame(split, width=500)
        split.add(left, weight=4); split.add(right, weight=2)
        self.canvas = tk.Canvas(left, background='#253228', highlightthickness=0)
        self.canvas.pack(fill='both', expand=True); self.canvas.bind('<Configure>', self.on_canvas_resize)
        self.canvas.bind('<MouseWheel>',self.on_map_wheel);self.canvas.bind('<Button-4>',lambda e:self.on_map_wheel(e,1.15));self.canvas.bind('<Button-5>',lambda e:self.on_map_wheel(e,1/1.15))
        self.canvas.bind('<ButtonPress-1>',self.on_map_press);self.canvas.bind('<B1-Motion>',self.on_map_drag);self.canvas.bind('<ButtonRelease-1>',self.on_map_release)
        self.map_bounds=None; self.routes=[]; self.route_indices=[]
        controls=ttk.Frame(left);controls.place(relx=1.0,rely=1.0,x=-12,y=-12,anchor='se')
        for label,action in (('+',lambda:self.viewport.zoom_at(1.25)),('−',lambda:self.viewport.zoom_at(1/1.25)),('定位',self.locate_vehicle),('复位',self.reset_view)):
            ttk.Button(controls,text=label,width=5,command=lambda f=action:(f(),self.draw_map())).pack(side='left',padx=2)
        self.tabs=ttk.Notebook(right); self.tabs.pack(fill='both',expand=True)
        field=ttk.Frame(self.tabs,padding=8); control=ttk.Frame(self.tabs,padding=8); diag=ttk.Frame(self.tabs,padding=8)
        parameters=ttk.Frame(self.tabs,padding=8); review=ttk.Frame(self.tabs,padding=8)
        self.tabs.add(field,text='地块');self.tabs.add(parameters,text='参数');self.tabs.add(review,text='候选/图片')
        self.tabs.add(control,text='手动底盘');self.tabs.add(diag,text='日志')
        self.tabs.bind('<<NotebookTabChanged>>',lambda _e:self.release_manual() if self.owns_manual else None)
        row=0
        for label,cmd in [('记录当前位置','record_pose'),('撤销角点','undo'),('重置地块','reset'),('1 预览检查','preview'),('2 确认快照','confirm'),('3 提交规划','submit'),('保存当前','save'),('自动采样开始','auto_start'),('自动采样停止','auto_stop'),('记录轨迹点','record_track_pose'),('保存轨迹','track_save'),('清空轨迹','track_clear')]:
            ttk.Button(field,text=label,command=lambda c=cmd:self.send(c)).grid(row=row//3,column=row%3,sticky='ew',padx=2,pady=2); row+=1
        self.field_name=tk.StringVar(value='未命名地块')
        ttk.Entry(field,textvariable=self.field_name).grid(row=4,column=0,columnspan=2,sticky='ew',pady=4)
        ttk.Button(field,text='设置名称',command=lambda:self.send('name '+shlex.quote(self.field_name.get()))).grid(row=4,column=2)
        coordinate=ttk.Frame(field);coordinate.grid(row=5,column=0,columnspan=3,sticky='ew')
        self.coordinate_vars=[tk.StringVar(value='0.0') for _ in range(3)]
        for column,(name,var) in enumerate(zip(('X','Y','Z'),self.coordinate_vars)):
            ttk.Label(coordinate,text=name).grid(row=0,column=2*column)
            ttk.Entry(coordinate,textvariable=var,width=8).grid(row=0,column=2*column+1)
        ttk.Button(field,text='添加输入坐标 (world, m)',command=self.add_point).grid(row=6,column=0,columnspan=3,sticky='ew')
        ttk.Button(field,text='加载 JSON/YAML',command=self.load_field).grid(row=7,column=0,sticky='ew',pady=4)
        ttk.Button(field,text='另存为',command=self.save_as).grid(row=7,column=1,sticky='ew')
        ttk.Button(field,text='刷新历史库',command=lambda:self.send('library')).grid(row=7,column=2,sticky='ew')
        self.step_text=tk.StringVar(value='第 1/5 步：采集或加载地块')
        ttk.Label(field,textvariable=self.step_text,wraplength=420).grid(row=8,column=0,columnspan=3,sticky='w',pady=6)
        self.points=tk.Listbox(field,height=5);self.points.grid(row=9,column=0,columnspan=3,sticky='ew')
        ttk.Label(field,text='历史地块与版本（选择后点击加载）').grid(row=10,column=0,columnspan=3,sticky='w',pady=5)
        self.library=ttk.Treeview(field,columns=('name','revision'),show='headings',height=7)
        self.library.heading('name',text='地块名称');self.library.heading('revision',text='版本')
        self.library.column('name',width=270);self.library.column('revision',width=70)
        self.library.grid(row=11,column=0,columnspan=3,sticky='nsew')
        ttk.Button(field,text='加载选中的历史版本',command=self.load_history).grid(row=12,column=0,columnspan=3,sticky='ew',pady=4)
        ttk.Label(parameters,text='后端支持的参数；单位、范围来自采集节点。\n修改后：应用草稿 → 预览 → 确认 → 提交。',wraplength=420).pack(anchor='w')
        parameter_scroll=ttk.Frame(parameters);parameter_scroll.pack(fill='both',expand=True,pady=10)
        self.parameter_canvas=tk.Canvas(parameter_scroll,highlightthickness=0,background='#f3f5f6')
        scrollbar=ttk.Scrollbar(parameter_scroll,orient='vertical',command=self.parameter_canvas.yview)
        scrollbar.pack(side='right',fill='y');self.parameter_canvas.pack(side='left',fill='both',expand=True)
        self.parameter_canvas.configure(yscrollcommand=scrollbar.set)
        self.parameter_form=ttk.Frame(self.parameter_canvas)
        item=self.parameter_canvas.create_window(0,0,window=self.parameter_form,anchor='nw')
        self.parameter_form.bind('<Configure>',lambda _e:self.parameter_canvas.configure(scrollregion=self.parameter_canvas.bbox('all')))
        self.parameter_canvas.bind('<Configure>',lambda e:self.parameter_canvas.itemconfigure(item,width=e.width))
        self.parameter_hint=tk.StringVar(value='等待后端参数清单；未连接时不能应用。')
        ttk.Label(parameters,textvariable=self.parameter_hint,wraplength=420).pack(fill='x',pady=8)
        self.apply_button=ttk.Button(parameters,text='应用规划参数草稿',command=self.apply_tuning,state='disabled');self.apply_button.pack(fill='x')
        ttk.Button(parameters,text='查询当前草稿参数',command=lambda:self.send('params')).pack(fill='x',pady=5)
        ttk.Label(parameters,text='模式：legacy_original 原算法；row_sweep 行切；spiral 中心向外环绕；custom 有序位姿。灰色项尚未接入或不适用。切换模式会恢复不适用项默认值。',wraplength=420).pack(anchor='w',pady=8)
        ttk.Label(review,text='逐条选择会同步 RViz 和中央预览，不动车辆。',wraplength=420).pack(anchor='w')
        self.candidates=ttk.Treeview(review,columns=('id','cov','safe','length','state'),show='headings',height=10)
        for column,title,width in [('id','路线编号',115),('cov','整块 %',65),('safe','内区 %',65),('length','长度 m',65),('state','预览',55)]:
            self.candidates.heading(column,text=title,anchor='center')
            self.candidates.column(column,width=width,anchor='center')
        self.candidates.pack(fill='both',expand=True,pady=8)
        self.candidates.bind('<<TreeviewSelect>>',self.select_candidate)
        self.evaluation_text=tk.StringVar(value='选择候选查看几何资格、闭合误差和评价；跟踪尚未验收。')
        ttk.Label(review,textvariable=self.evaluation_text,wraplength=420).pack(fill='x',pady=5)
        self.export_text=tk.StringVar(value='等待本轮候选图片。')
        ttk.Label(review,textvariable=self.export_text,wraplength=420).pack(fill='x',pady=5)
        ttk.Button(review,text='查看本轮 PNG（逐张）',command=self.open_png).pack(fill='x')
        ttk.Button(review,text='浏览历史实验 index.json',command=self.open_experiment).pack(fill='x',pady=4)
        ttk.Button(review,text='准备跟踪（未验收）',state='disabled',command=lambda:self.send('prepare_tracking')).pack(fill='x',pady=4)
        ttk.Label(review,text='跟踪执行暂未开放；预览通过不代表跟踪已验收。',wraplength=420).pack(anchor='w')
        field.columnconfigure(0,weight=1);field.rowconfigure(11,weight=1)
        ttk.Label(control,text='速度 (m/s)').grid(row=0,column=0,sticky='w')
        self.speed_var=tk.DoubleVar(value=.20)
        self.speed_label=tk.StringVar(value='0.20 m/s')
        ttk.Scale(control,from_=0.05,to=0.90,variable=self.speed_var,command=self.speed_changed).grid(row=0,column=1,sticky='ew')
        ttk.Label(control,textvariable=self.speed_label).grid(row=0,column=2)
        ttk.Label(control,text='转向中心角').grid(row=1,column=0,sticky='w')
        self.angle=tk.DoubleVar(value=0.0)
        ttk.Scale(control,from_=-0.46,to=0.46,variable=self.angle,command=self.angle_changed).grid(row=1,column=1,columnspan=2,sticky='ew')
        buttons=ttk.Frame(control);buttons.grid(row=2,column=0,columnspan=3,pady=10)
        for text,gear,col in [('按住前进',GEAR_FORWARD,0),('按住倒车',GEAR_REVERSE,1)]:
            b=ttk.Button(buttons,text=text);b.grid(row=0,column=col,padx=4)
            b.bind('<ButtonPress-1>',lambda _e,g=gear:self.start_drive(g));b.bind('<ButtonRelease-1>',lambda _e:self.stop_drive())
            b.bind('<Leave>',lambda _e:self.stop_drive() if self.owns_manual else None)
        ttk.Button(buttons,text='空挡滑行',command=self.coast).grid(row=0,column=2,padx=4)
        self.brake_button=ttk.Button(buttons,text='制动',command=self.toggle_brake);self.brake_button.grid(row=1,column=0,pady=6)
        ttk.Button(buttons,text='急停',command=lambda:self.emergency(True)).grid(row=1,column=1,padx=4)
        ttk.Button(buttons,text='急停复位',command=lambda:self.emergency(False)).grid(row=1,column=2,padx=4)
        ttk.Button(buttons,text='释放操作台控制权',command=self.release_manual).grid(row=2,column=0,columnspan=3,sticky='ew',pady=4)
        ttk.Button(buttons,text='AUTO（未验收，暂不开放）',command=self.enable_auto,state='disabled').grid(row=3,column=0,columnspan=3,sticky='ew')
        ttk.Label(control,text='按住行驶，松开或离开按钮后制动。\n独立制动保留挡位；释放制动不会恢复旧速度。\n需要使用键盘驾驶时先释放操作台控制权。',wraplength=420).grid(row=4,column=0,columnspan=3,sticky='w',pady=12)
        self.wheels=tk.StringVar(value='等待后轮实际转速反馈')
        ttk.Label(control,textvariable=self.wheels).grid(row=3,column=0,columnspan=3,sticky='w')
        control.columnconfigure(1,weight=1)
        self.status=tk.StringVar(value='等待 ROS 状态')
        ttk.Label(diag,textvariable=self.status,wraplength=340).pack(fill='x')
        self.log=tk.Text(diag,height=24,state='disabled',wrap='word');self.log.pack(fill='both',expand=True,pady=6)
        ttk.Button(diag,text='导出日志与原始报文',command=self.save_logs).pack(fill='x')
        ttk.Button(diag,text='清空显示日志（原始报文保留）',command=self.clear_log).pack(fill='x',pady=4)

    def log_line(self,text,module='UI',payload=None):
        request=self.capture_state.get('request_id') or self.gateway.get('request_id','')
        entry=dict(time=time.time(),module=module,request_id=request,payload=payload if payload is not None else text)
        self.raw_logs.append(entry)
        line=f'{time.strftime("%H:%M:%S")} [{module}] [{request[:8] or "-"}] {text}'
        self.logs.append(line)
        self.log.configure(state='normal');self.log.insert('end',line+'\n');self.log.see('end');self.log.configure(state='disabled')

    def clear_log(self):
        self.logs.clear();self.log.configure(state='normal');self.log.delete('1.0','end');self.log.configure(state='disabled')

    def save_logs(self):
        path=filedialog.asksaveasfilename(defaultextension='.json',initialfile='operator_log.json')
        if not path:return
        try:Path(path).write_text(json.dumps(self.raw_logs,ensure_ascii=False,indent=2),encoding='utf-8')
        except OSError as exc:messagebox.showerror('日志保存失败',str(exc))

    def send(self,command):
        if self.cmd.get_subscription_count()==0:
            self.log_line('采集节点未连接；命令未发送。');return
        if self.pending_command is not None:
            self.log_line('上一条命令等待回执；请稍候。');return
        if command in ('preview','confirm','submit') and self.parameter_vars:
            try:unedited=self.read_parameter_draft()==self.backend_parameters
            except (ValueError,TypeError):unedited=False
            if not unedited:
                self.log_line('参数栏有未应用修改，请先应用参数草稿。');return
        if command=='reset' and not messagebox.askyesno('重置当前地块','清空当前点位和确认状态？历史版本仍可加载。'):return
        if command=='submit' and self.gateway.get('stage') in ('queued','received','submitted','timeout') and self.capture_state.get('request_id')==self.gateway.get('request_id'):
            self.log_line('当前规划尚未结束；请等待结果或重新预览后提交。');return
        self.pending_command=command;self.pending_since=time.monotonic()
        self.pending_event_seq=self.capture_state.get('event_seq',-1)
        self.cmd.publish(String(data=command))
        self.status.set('已发送，等待采集端回执：'+command)
        self.log_line('已发送，等待回执：'+command)

    def add_point(self):
        try:
            values=[float(v.get()) for v in self.coordinate_vars]
            if not all(math.isfinite(v) for v in values):raise ValueError('坐标须为有限数值。')
        except ValueError as exc:messagebox.showerror('坐标无效',str(exc));return
        self.send('point '+' '.join(str(v) for v in values))

    def load_field(self):
        path=filedialog.askopenfilename(filetypes=[('地块 JSON/YAML','*.json *.yaml *.yml'),('所有文件','*')])
        if path:self.send('load '+shlex.quote(path))

    def save_as(self):
        path=filedialog.asksaveasfilename(defaultextension='.json',filetypes=[('JSON','*.json'),('YAML','*.yaml')])
        if path:self.send('save_as '+shlex.quote(path))

    def load_history(self):
        selected=self.library.selection()
        if selected:self.send('load '+shlex.quote(self.library_entries[int(selected[0])]['path']))

    def on_capture(self,msg):
        try:
            v=json.loads(msg.data)
            if not isinstance(v,dict):return
        except ValueError:return
        previous_request=self.capture_state.get('request_id')
        self.capture_state=v
        if self.pending_command is not None and v.get('ack_command')==self.pending_command:
            self.pending_command=None
        self.corners=v.get('raw_corners_xyz',[]);self.points.delete(0,'end')
        for i,p in enumerate(self.corners,1):self.points.insert('end',f'P{i}: ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f})')
        self.status.set(v.get('detail',''))
        if v.get('detail'):self.log_line(v['detail'],'采集',v)
        specs=v.get('parameter_catalogue',[])
        if specs and specs!=self.parameter_specs:
            self.parameter_specs=specs
            for child in self.parameter_form.winfo_children():child.destroy()
            self.parameter_vars={}
            self.parameter_widgets={}
            row=0;group=None
            for spec in specs:
                if spec.get('group')!=group:
                    group=spec.get('group')
                    ttk.Label(self.parameter_form,text=group or '规划参数',font=('TkDefaultFont',11,'bold')).grid(row=row,column=0,columnspan=2,sticky='w',pady=(9,4));row+=1
                var=tk.StringVar();self.parameter_vars[spec['name']]=var
                ttk.Label(self.parameter_form,text=spec['label'],wraplength=210).grid(row=row,column=0,sticky='w')
                choices=spec.get('choices') or (('true','false') if spec.get('type')=='bool' else None)
                entry=(ttk.Combobox(self.parameter_form,textvariable=var,values=choices,width=18,state='readonly')
                       if choices else ttk.Entry(self.parameter_form,textvariable=var,width=22))
                entry.grid(row=row,column=1,sticky='ew');self.parameter_widgets[spec['name']]=entry
                if spec['name']=='planning_mode':entry.bind('<<ComboboxSelected>>',lambda _e:self.change_planning_mode())
                low=spec.get('minimum');high=spec.get('maximum')
                bounds=(f'≥ {low:g}' if low is not None else '')+(f' ≤ {high:g}' if high is not None else '')
                hint=f"{spec['name']} ({spec['unit']}) {bounds} | {spec['status']} | {spec.get('description','')}"
                ttk.Label(self.parameter_form,text=hint,wraplength=400).grid(row=row+1,column=0,columnspan=2,sticky='w',pady=(0,8))
                row+=2
            self.parameter_form.columnconfigure(1,weight=1)
            self.backend_parameters=None
        params=v.get('planning_parameters',{})
        if params!=self.backend_parameters:
            for name,var in self.parameter_vars.items():var.set(json.dumps(params.get(name)) if isinstance(params.get(name),(list,dict,bool)) else str(params.get(name,'')))
            self.backend_parameters=dict(params)
            self.parameter_hint.set('当前参数已同步；修改后应用草稿会使旧确认失效。')
        self.update_parameter_states()
        self.apply_button.configure(state='normal' if self.parameter_vars else 'disabled')
        if v.get('field_name')!=self.last_name:
            self.last_name=v.get('field_name');self.field_name.set(self.last_name or '未命名地块')
        entries=v.get('field_library',[])
        if entries!=self.library_entries:
            self.library_entries=entries
            self.library.delete(*self.library.get_children())
            for i,item in enumerate(entries):self.library.insert('','end',iid=str(i),values=(item['name'],f"v{item['revision']}"))
        if not v.get('request_id') or v.get('request_id')!=previous_request:
            self.export_index=None;self.export_text.set('等待本轮候选图片。')
            self.gateway={};self.candidate_rows=[];self.last_selection=None;self.routes=[];self.route_indices=[]
            self.candidates.delete(*self.candidates.get_children())
        embedded=v.get('gateway',{})
        if v.get('request_id') and embedded.get('request_id')==v.get('request_id'):
            # Retained subscriptions may arrive in any order after a UI restart.
            self.on_gateway(String(data=json.dumps(embedded,ensure_ascii=False)))
        self.update_step();self.draw_map()

    def update_step(self):
        v=self.capture_state
        if v.get('request_id'):
            text='第 5/5 步：选择候选与查看图片' if v.get('gateway',{}).get('stage')=='candidates_received' else '第 4/5 步：等待规划回执'
        elif v.get('confirmed'):text='第 3/5 步：快照已确认，可以提交规划'
        elif v.get('fit_check_only'):text='第 2/5 步：预览检查通过，可以确认'
        else:text=f'第 1/5 步：采集或加载地块，当前 {len(self.corners)} 点（至少 3 点）'
        self.step_text.set(text)

    def on_gateway(self,msg):
        try:
            v=json.loads(msg.data)
            if not isinstance(v,dict):return
        except ValueError:return
        old_key=(self.gateway.get('request_id'),self.gateway.get('generation'))
        new_key=(v.get('request_id'),v.get('generation'))
        current_request=self.capture_state.get('request_id')
        if self.capture_state and v.get('request_id') and v.get('request_id')!=current_request:
            self.log_line('忽略其他请求的规划状态。','规划',v);return
        self.gateway=v;self.status.set(v.get('detail',''))
        if old_key!=new_key:
            self.export_index=None;self.export_text.set('等待当前任务的完整候选图片。')
            self.last_selection=None
        rows=v.get('candidates',[])
        if rows!=self.candidate_rows:
            self.candidate_rows=rows
            self.candidates.delete(*self.candidates.get_children())
            for i,c in enumerate(rows):
                metrics=c.get('evaluation',{})
                whole=metrics.get('whole_field_coverage_percent')
                safe=metrics.get('safe_interior_coverage_percent',c.get('coverage_percent_grid_estimate',0))
                self.candidates.insert('','end',iid=str(i),values=(c.get('display_name',f'割草路径_{i+1}'),f'{whole:.1f}' if whole is not None else '待评价',f'{safe:.1f}',f"{c.get('length_m',0):.1f}",'通过' if c.get('preview_valid',c.get('feasible')) else '未通过'))
        selected=v.get('selected_index')
        if selected and 0<selected<=len(rows):
            self.last_selection=selected
            self.candidates.selection_set(str(selected-1))
        if v.get('detail'):self.log_line(v['detail'],'规划',v)
        self.refresh_export()

    def on_export(self,msg):
        try:
            v=json.loads(msg.data)
            if not isinstance(v,dict):return
        except ValueError:return
        if self.last_export_status==v:return
        self.last_export_status=v
        self.log_line(v.get('detail',''),'导出',v)
        self.refresh_export()

    def refresh_export(self):
        v=self.last_export_status or {}
        if v.get('request_id')!=self.gateway.get('request_id'):return
        self.export_text.set(v.get('detail',''))
        if v.get('stage')!='completed':return
        try:
            path=Path(v['index_file'])
            index=json.loads(path.read_text(encoding='utf-8'))
            meta=index['metadata']
            if (meta['request_id']!=self.gateway.get('request_id') or meta['planner_generation']!=self.gateway.get('generation') or meta['confirmed_snapshot_id']!=self.gateway.get('confirmed_snapshot_id')):
                raise ValueError('导出图片版本与当前规划不一致。')
            self.export_index=(path,index);self.export_key=v['export_key']
            # Restore the selected geometry even if its retained Marker arrived
            # before the matching capture status during UI startup.
            selected=self.gateway.get('selected_index')
            if selected and 0<selected<=len(self.candidate_rows):
                candidate_id=self.candidate_rows[selected-1]['id']
                route=next((r for r in meta.get('all_candidates',[]) if r['id']==candidate_id),None)
                if route is not None:
                    self.routes=[(meta['frame_id'],list(zip(route['x'],route['y'])))];self.route_indices=[selected-1];self.draw_map()
        except (OSError,ValueError,KeyError,TypeError) as exc:self.export_text.set('读取图片索引失败：'+str(exc))

    def apply_tuning(self):
        try:
            values=self.read_parameter_draft()
        except ValueError as exc:messagebox.showerror('参数无效',str(exc));return
        self.send('tune '+shlex.quote(json.dumps(values,ensure_ascii=False,allow_nan=False)))

    def read_parameter_draft(self):
        from mower_field_capture.planning_parameters import parse_value, validate_parameters
        return validate_parameters({spec['name']:parse_value(spec,self.parameter_vars[spec['name']].get())
                                    for spec in self.parameter_specs})

    def update_parameter_states(self):
        mode=self.parameter_vars.get('planning_mode')
        mode=mode.get() if mode else 'legacy_original'
        for spec in self.parameter_specs:
            entry=self.parameter_widgets[spec['name']]
            supported=spec['status']=='active' and mode in spec.get('modes',[mode])
            state='readonly' if isinstance(entry,ttk.Combobox) else 'normal'
            entry.configure(state=state if supported else 'disabled')

    def change_planning_mode(self):
        mode=self.parameter_vars['planning_mode'].get()
        for spec in self.parameter_specs:
            if mode not in spec.get('modes',[mode]):
                value=spec['default']
                self.parameter_vars[spec['name']].set(json.dumps(value) if isinstance(value,(list,dict,bool)) else str(value))
        self.update_parameter_states()
        self.parameter_hint.set('模式草稿已切换；不适用参数已恢复默认。应用后重新预览、确认、提交。')

    def enable_auto(self):
        self.log_line('自动跟踪尚未验收，本轮不开放执行。')

    def select_candidate(self,_event=None):
        selected=self.candidates.selection()
        if selected:
            index=int(selected[0])+1
            c=self.candidate_rows[index-1];e=c.get('evaluation',{})
            self.evaluation_text.set('阿克曼几何：'+('通过' if e.get('ackermann_geometry_passed') else '未确认')+
                '；跟踪未验收。\n闭合到起始位姿：'+str(e.get('return_to_start_pose','未检查'))+
                '；请求半径：'+str(e.get('requested_turn_radius_m','原算法'))+' m\n'+
                '位置 / 航向闭合误差：'+str(e.get('closure_position_error_m','未检查'))+' m / '+str(e.get('closure_heading_error_rad','未检查'))+' rad\n'+
                '边界锚点：'+str(e.get('boundary_anchor_xy','原算法'))+'\n实际起点 [x,y,yaw]：'+str(e.get('resolved_start_base_xyyaw','原算法'))+'\n'+
                '提示：'+', '.join(c.get('warnings',[])))
            self.draw_map()
            if index!=self.last_selection:
                self.send(f'select {index}')

    def open_png(self):
        selected=self.candidates.selection()
        if not self.export_index:
            self.log_line('请等待本轮全部 PNG 导出完成。');return
        path,index=self.export_index
        candidate=self.candidate_rows[int(selected[0])]['id'] if selected else None
        position=next((i for i,c in enumerate(index['candidates']) if c['id']==candidate),0)
        if position is not None:self.show_images(path,index,position)

    def open_experiment(self):
        name=filedialog.askopenfilename(title='选择历史实验 index.json',filetypes=[('实验索引','index.json')])
        if not name:return
        try:
            path=Path(name);index=json.loads(path.read_text(encoding='utf-8'))
            if not isinstance(index.get('candidates'),list) or not index['candidates']:raise ValueError('索引中没有候选。')
            self.show_images(path,index,0,historical=True)
        except (OSError,ValueError,KeyError,TypeError) as exc:messagebox.showerror('历史实验读取失败',str(exc))

    def show_images(self,path,index,position,historical=False):
        from PIL import Image, ImageTk
        window=tk.Toplevel(self.root);window.title('历史实验（仅查看）' if historical else '本轮候选 PNG')
        window.geometry('1100x830')
        label=ttk.Label(window,anchor='center');label.pack(fill='both',expand=True)
        footer=ttk.Frame(window,padding=6);footer.pack(fill='x')
        caption=tk.StringVar();ttk.Label(footer,textvariable=caption).pack(side='left')
        state={'position':position}
        def show(delta=0):
            state['position']=(state['position']+delta)%len(index['candidates'])
            entry=index['candidates'][state['position']]
            target=(path.parent/entry['png']).resolve()
            if target.parent!=path.parent.resolve():messagebox.showerror('图片路径无效','图片必须位于实验目录中。');return
            try:
                with Image.open(target) as source:
                    picture=source.convert('RGB');picture.thumbnail((1060,750),resample=getattr(Image,'Resampling',Image).LANCZOS)
                label.image=ImageTk.PhotoImage(picture);label.configure(image=label.image)
                caption.set(f"{state['position']+1}/{len(index['candidates'])}  割草路径_{state['position']+1} | {index.get('metadata',{}).get('request_id','')}")
            except OSError as exc:messagebox.showerror('图片读取失败',str(exc))
        ttk.Button(footer,text='下一条 →',command=lambda:show(1)).pack(side='right')
        ttk.Button(footer,text='← 上一条',command=lambda:show(-1)).pack(side='right')
        show()

    def on_map(self,m):
        try:self.lawn=marker_map(m)
        except ValueError as exc:self.lawn=None;self.log_line(str(exc),'地图')
        self.draw_map()

    def on_canvas_resize(self,event):
        self.viewport.resize(event.width,event.height,preserve_view=True)
        self.draw_map()

    def on_map_wheel(self,event,factor=None):
        if factor is None:factor=1.15 if event.delta>0 else 1/1.15
        self.viewport.zoom_at(factor,(event.x,event.y));self.draw_map();return 'break'

    def on_map_press(self,event):self._drag_origin=(event.x,event.y)

    def on_map_drag(self,event):
        if self._drag_origin is None:return
        self.viewport.pan_pixels(event.x-self._drag_origin[0],event.y-self._drag_origin[1])
        self._drag_origin=(event.x,event.y);self.draw_map()

    def on_map_release(self,_event):self._drag_origin=None

    def locate_vehicle(self):
        if self.pose and len(self.pose)>=4 and self.pose[2]=='world':point=self.pose[:2]
        elif self.pose and len(self.pose)>=3 and self.pose[-1]=='world':point=self.pose[:2]
        elif self.capture_state.get('raw_corners_xyz'):
            points=self.capture_state['raw_corners_xyz']
            if self.capture_state.get('planning_parameters',{}).get('start_source')=='specified_pose':point=self.capture_state['planning_parameters']['specified_start_xyyaw'][:2]
            else:point=(sum(p[0] for p in points)/len(points),sum(p[1] for p in points)/len(points))
        else:
            self.log_line('当前没有可用车辆位姿或任务起点。','地图');return
        self.viewport.locate(point);self.draw_map()

    def reset_view(self):self.viewport.reset()

    def on_markers(self,msg):
        self.routes=[];self.route_indices=[]
        if self.capture_state and not self.capture_state.get('request_id'):
            self.draw_map();return
        for m in msg.markers:
            if m.action==Marker.ADD and m.type==Marker.LINE_STRIP and m.ns=='candidates':
                self.routes.append((m.header.frame_id,[(p.x,p.y) for p in m.points]))
                self.route_indices.append(m.id)
        self.draw_map()

    def draw_map(self):
        if not hasattr(self,'canvas'):return
        c=self.canvas;c.delete('all');w=max(c.winfo_width(),80);h=max(c.winfo_height(),80)
        if not self.lawn:
            c.create_text(w/2,h/2,fill='white',text='等待 /field_capture/lawn_map 地图');return
        frame=self.lawn['frame_id'];polygon=self.lawn['polygon']
        selected_index=(self.last_selection-1 if self.last_selection else None)
        routes=[r for i,(f,r) in zip(self.route_indices,self.routes) if f==frame and (selected_index is None or i==selected_index)]
        corners=self.corners if self.capture_state.get('frame_id')==frame else []
        # Keep the camera fixed to the retained central-lawn map. New routes or
        # field edits must not change the scale or move the viewport.
        xmin,ymin=min(p[0] for p in polygon),min(p[1] for p in polygon)
        xmax,ymax=max(p[0] for p in polygon),max(p[1] for p in polygon)
        bounds=(xmin,ymin,xmax,ymax)
        if bounds!=self.map_bounds:
            self.map_bounds=bounds
            self.viewport.set_world_bounds(bounds,w,h,preserve_view=self.viewport.initialized)
        else:self.viewport.resize(w,h,preserve_view=True)
        xy=self.viewport.world_to_canvas
        rgba=self.lawn['color_rgba'];bg=(37,50,40)
        color='#'+''.join(f'{round(v*255*rgba[3]+b*(1-rgba[3])):02x}' for v,b in zip(rgba[:3],bg))
        c.create_polygon(*[v for p in polygon for v in xy(p)],fill=color,outline='#a0bd83',width=2)
        if len(corners)>=3:
            field_pixels=[xy(p) for p in corners]
            c.create_polygon(*[v for p in field_pixels for v in p],fill='#e9c86a',stipple='gray50',outline='',tags='field_fill')
        # Cache a supersampled route layer; preserve route coordinates.
        image_key = (w,h,self.viewport.center,self.viewport.zoom,self.viewport.scale,tuple(tuple(route) for route in routes))
        if getattr(self,'route_image_key',None) != image_key:
            from PIL import Image, ImageDraw, ImageTk
            factor = 3
            layer = Image.new('RGBA',(w*factor,h*factor),(0,0,0,0))
            brush = ImageDraw.Draw(layer)
            for route in routes:
                if len(route)>1:
                    pixels = [(factor*x,factor*y) for x,y in map(xy,route)]
                    brush.line(pixels,fill='#734020',width=4*factor,joint='curve')
            layer = layer.resize((w,h),getattr(Image,'Resampling',Image).LANCZOS)
            self.route_image = ImageTk.PhotoImage(layer,master=self.root)
            self.route_image_key = image_key
        c.create_image(0,0,image=self.route_image,anchor='nw')
        for route in routes:
            if len(route)>1:
                for p,text in ((route[0],'起点'),(route[-1],'终点')):
                    x,y=xy(p);c.create_oval(x-5,y-5,x+5,y+5,fill='#75cfff');c.create_text(x+14,y+10,text=text,fill='white')
        if len(corners)>1:
            boundary=corners+corners[:1] if len(corners)>=3 else corners
            pixels=[xy(p) for p in boundary]
            c.create_line(*[v for p in pixels for v in p],fill='#b68732',width=2,smooth=False,tags='field_boundary')
        for i,p in enumerate(corners):
            x,y=xy(p);c.create_oval(x-5,y-5,x+5,y+5,fill='#fff0a1');c.create_text(x+12,y-12,text=f'P{i+1}',fill='white')
        if self.pose and self.pose[2]==frame:
            x,y=xy(self.pose);c.create_oval(x-6,y-6,x+6,y+6,fill='#36c8ff',outline='white')
        c.create_text(12,12,anchor='nw',fill='white',text=f'{frame} | 绿色：仿真背景  黄色：实测边界  棕色：路线（预览）')

    def on_pose(self,msg):
        self.pose=(msg.pose.position.x,msg.pose.position.y,msg.header.frame_id);self.draw_map()

    def on_mode(self,msg):
        self.banner.set('控制模式：'+msg.data+' | '+('操作台接管手动控制' if self.owns_manual else '操作台仅查看'))
        self.estopped=msg.data=='ESTOP'

    def on_tracking(self,msg):
        self.log_line(msg.data,'跟踪',msg.data)

    def on_route_status(self,msg):
        self.log_line(msg.data,'跟踪路线',msg.data)
    def on_wheel(self,index,msg):
        self.sim_wheels[index]=float(msg.data)
        if None not in self.sim_wheels:self.wheels.set(f'后左 {self.sim_wheels[0]:.3f} rad/s   后右 {self.sim_wheels[1]:.3f} rad/s   差 {abs(self.sim_wheels[0]-self.sim_wheels[1]):.6f} rad/s')
    def speed_changed(self,_v):self.speed=float(self.speed_var.get());self.speed_label.set(f'{self.speed:.2f} m/s  ({self.speed*3.6:.2f} km/h)')
    def angle_changed(self,_v):self.steering=float(self.angle.get())
    def start_drive(self,gear):
        if self.estopped:return
        self.drive_token+=1
        token=self.drive_token
        # Prove a released state before the first motion of this source session.
        self.owns_manual=True;self.active=False;self.braking=False;self.gear=GEAR_NEUTRAL
        self._publish_drive_once()
        self.root.after(150,lambda:self.arm_drive(token,gear))

    def arm_drive(self,token,gear):
        if self.closed or token!=self.drive_token or self.estopped or not self.owns_manual:return
        self.sequence.authorize_motion()
        self.active=True;self.braking=False;self.gear=gear
        self.brake_button.configure(text='制动');self._publish_drive_once()

    def stop_drive(self):
        if not self.owns_manual:return
        self.drive_token+=1;self.active=True;self.braking=True
        self.brake_button.configure(text='释放制动');self._publish_drive_once()

    def coast(self):
        self.drive_token+=1;self.owns_manual=True
        self.gear=GEAR_NEUTRAL;self.active=True;self.braking=False
        self.brake_button.configure(text='制动');self._publish_drive_once()

    def toggle_brake(self):
        self.drive_token+=1;self.owns_manual=True
        self.braking=not self.braking
        # Releasing a brake never restores the preceding motion request.
        self.active=self.braking
        self.brake_button.configure(text='释放制动' if self.braking else '制动')
        self._publish_drive_once()

    def release_manual(self):
        if not self.owns_manual:return
        self.drive_token+=1
        self.active=False;self.braking=False;self.gear=GEAR_NEUTRAL
        # The mux treats owner release as a stop and retains its brake latch.
        self._publish_drive_once();self.owns_manual=False
        self.brake_button.configure(text='制动')
        self.log_line('已释放操作台手动控制权；再次行驶需要新的按下指令。')

    def check_focus(self):
        if not self.closed and self.owns_manual and self.root.focus_displayof() is None:self.stop_drive()

    def emergency(self,enabled):
        if self.stop.service_is_ready():
            future=self.stop.call_async(SetBool.Request(data=enabled))
            future.add_done_callback(self.emergency_done)
        else:self.log_line('急停服务不可用；已撤除本地驱动请求')
        if enabled:
            self.owns_manual=True;self.stop_drive()

    def emergency_done(self,future):
        try:
            response=future.result();self.log_line(response.message,'急停',dict(success=response.success,message=response.message))
        except Exception as exc:self.log_line('急停服务调用失败：'+str(exc),'急停')

    def _publish_drive_once(self):
        if not self.owns_manual:return
        spd=float(self.speed_var.get()) if self.active and not self.braking else 0.0
        signed=spd if self.gear==GEAR_FORWARD else -spd if self.gear==GEAR_REVERSE else 0.0
        s=solve_drive_setpoint_from_steering(signed,self.steering,gear=self.gear)
        msg=DriveCommand()
        self.sequence.fill(msg,s,self.get_clock().now().to_msg(),self.active and not self.estopped,1.0 if self.braking else 0.0)
        self.drive.publish(msg)

    def publish_drive(self):
        if not self.closed and rclpy.ok():
            self._publish_drive_once();self.root.after(100,self.publish_drive)

    def poll(self):
        if not self.closed and rclpy.ok():
            rclpy.spin_once(self,timeout_sec=0.0)
            if self.pending_command is not None and time.monotonic()-self.pending_since>5:
                self.log_line('采集命令回执超时，请查看日志和节点状态：'+self.pending_command)
                self.pending_command=None
            self.root.after(30,self.poll)

    def close(self):
        try:self.release_manual()
        except Exception:pass
        self.closed=True
        self.root.after(150,self.root.destroy)


def main(args=None):
    rclpy.init(args=args);root=tk.Tk();node=OperatorUI(root)
    try:root.mainloop()
    finally:
        if rclpy.ok():node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
