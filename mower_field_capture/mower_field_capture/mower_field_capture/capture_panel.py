"""Mouse-operated capture commands; never sends a vehicle motion command."""
import json
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


class CapturePanel(Node):
    def __init__(self, root):
        super().__init__('field_capture_panel')
        self.root = root
        self.publisher = self.create_publisher(String, '/field_capture/command', 10)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/field_capture/status', self._status, retained)
        root.title('割草机 · 人工打点')
        root.minsize(740, 420)
        root.bind('<KeyPress-r>', lambda _event: self.send('record_pose'))
        root.bind('<KeyPress-R>', lambda _event: self.send('record_pose'))
        root.bind('<KeyPress-t>', lambda _event: self.send('record_track_pose'))
        root.bind('<KeyPress-T>', lambda _event: self.send('record_track_pose'))
        frame = ttk.Frame(root, padding=12)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text='边界点：按顺序点击“记录边界当前位置”或按 R；至少 3 点。\n'
                             '运动轨迹：自动采样，或点击人工轨迹点/按 T。两类数据互不混用。').pack(anchor='w')
        self.detail = tk.StringVar(value='等待采集端状态……')
        ttk.Label(frame, textvariable=self.detail, wraplength=530).pack(fill='x', pady=8)
        self.points = tk.Listbox(frame, height=5)
        self.points.pack(fill='x')
        for commands in (
            [('记录边界当前位置', 'record_pose'), ('人工记录轨迹点', 'record_track_pose')],
            [('撤销末点', 'undo'), ('清空边界', 'reset')],
            [('检查预览', 'preview'), ('确认边界', 'confirm'), ('保存地块', 'save')],
            [('开始自动轨迹', 'auto_start'), ('停止自动轨迹', 'auto_stop'),
             ('保存轨迹', 'track_save'), ('清空轨迹', 'track_clear')],
            [('刷新状态', 'status'), ('提交规划（需开启规划端）', 'submit')],
        ):
            row = ttk.Frame(frame)
            row.pack(fill='x', pady=4)
            for label, command in commands:
                ttk.Button(row, text=label, command=lambda c=command: self.send(c)).pack(
                    side='left', padx=3)

    def send(self, command):
        if self.publisher.get_subscription_count() == 0:
            self.detail.set('未发现采集端；请先启动 field_capture.launch.py。')
            return
        self.publisher.publish(String(data=command))

    def _status(self, message):
        try:
            value = json.loads(message.data)
            if not isinstance(value, dict):
                return
            self.detail.set(f"{value.get('detail', '')}\n"
                            f"位置源：{value.get('capture_pose_topic', '?')}；"
                            f"自动采样：{value.get('auto_enabled', False)}；"
                            f"轨迹点数：{value.get('track_count', 0)}")
            self.points.delete(0, tk.END)
            for i, point in enumerate(value.get('raw_corners_xyz', []), 1):
                self.points.insert(tk.END, f'P{i}: ({point[0]:.3f}, {point[1]:.3f}, {point[2]:.3f}) m')
        except (ValueError, TypeError, IndexError):
            self.detail.set('采集端返回的状态格式错误。')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        root = tk.Tk()
        node = CapturePanel(root)

        def poll():
            if rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.0)
                root.after(50, poll)
            else:
                root.destroy()

        root.after(50, poll)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
