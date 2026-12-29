"""Interactive terminal for the operator-side ROS 2 capture commands."""
import json
import threading
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


HELP = '''
鼠标模式：采点面板“记录四角当前位置”或“人工记录轨迹点”；RViz 地图点选默认关闭。
键盘模式：
  point x y [z]        用 world 坐标手工增加一个角点，单位 m
  record_pose          人工触发记录位置源（默认 /sim/base_pose 仿真真值）
  record_track_pose    人工触发记录独立运动轨迹样本
  auto_start/auto_stop 开启/停止参考轨迹采样，不代替四角
  track_save           保存参考轨迹 JSON
  track_clear          停止采样、清空参考轨迹并保留四角
  undo                 撤销最后一个角点
  reset                清空四角
  preview              检查四点并显示拟合矩形
  confirm              确认预览的四角
  submit               上传四个实测角点并触发候选规划
  params               查看当前规划参数及可调范围
  set NAME VALUE       设置安全范围内的参数（不立即规划）
  replan               保留当前四角，按最新参数重新生成候选
  select N             高亮第 N 条候选（从 1 开始）
  publish_selected     发布预览 nav_msgs/Path，不驱动车辆
  prepare_tracking     校验并准备跟踪路线，不启动车辆
  status               查看采点数和确认状态
  save                 保存当前记录 JSON
  help                 显示本说明
  quit                 退出键盘端（ROS 节点继续运行）
'''


class KeyboardCommand(Node):
    def __init__(self):
        super().__init__('field_capture_keyboard')
        self.publisher = self.create_publisher(String, '/field_capture/command', 10)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/field_capture/status', self._status, retained)

    def send(self, line):
        self.publisher.publish(String(data=line))

    def _status(self, message):
        try:
            value = json.loads(message.data)
        except ValueError:
            return
        if not isinstance(value, dict):
            return
        print('[采点状态] ' + str(value.get('detail', '状态已更新')))
        for i, p in enumerate(value.get('raw_corners_xyz', []), 1):
            print(f'  P{i}: ({p[0]:.3f}, {p[1]:.3f}, {p[2]:.3f}) m')
        gateway = value.get('gateway') or {}
        if gateway.get('stage'):
            print(f"[规划回执] {gateway.get('stage')}: {gateway.get('detail', '')}")
            for candidate in gateway.get('candidates', []):
                flag = '预览通过' if candidate.get('preview_valid', candidate.get('feasible')) else '预览未通过'
                tracking = '跟踪未验收' if not candidate.get('tracking_validated', False) else '跟踪已验收'
                print(f"  {candidate.get('index')}. {candidate.get('id')} {flag} / {tracking}, "
                      f"作业区覆盖估算 {candidate.get('coverage_percent_grid_estimate', 0):.1f}%, "
                      f"长度 {candidate.get('length_m', 0):.1f} m; "
                      f"问题={candidate.get('issues', [])}; "
                      f"提示={candidate.get('warnings', [])}")


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardCommand()
    spinner = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spinner.start()
    wait_until = time.monotonic() + 10.0
    while rclpy.ok() and node.publisher.get_subscription_count() == 0 and time.monotonic() < wait_until:
        time.sleep(0.1)
    if node.publisher.get_subscription_count() == 0:
        node.get_logger().warning('尚未发现 field_boundary；请先启动 field_capture.launch.py。')
    print(HELP)
    try:
        while True:
            try:
                line = input('field> ').strip()
            except EOFError:
                break
            if not line:
                continue
            if line.lower() == 'help':
                print(HELP)
            elif line.lower() in ('quit', 'exit'):
                break
            else:
                node.send(line)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        spinner.join(timeout=1.0)

