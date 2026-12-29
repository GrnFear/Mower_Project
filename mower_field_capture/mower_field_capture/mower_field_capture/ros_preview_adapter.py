"""Optional ROS-only adapter; publishes preview paths and never vehicle commands."""
import math
import queue
import threading


class RosPreviewPublisher:
    def __init__(self,topic='/field_capture/selected_path_preview',callbacks=None):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from rclpy.node import Node
        from nav_msgs.msg import Path
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import String
        from visualization_msgs.msg import Marker,MarkerArray
        from mower_path_export.rendering import marker_map
        self.context=Context();rclpy.init(context=self.context)
        self.node=Node('standalone_field_planner_preview',context=self.context)
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.message_type=Path;self.publisher=self.node.create_publisher(Path,topic,qos)
        self.qos=qos;self.callbacks=callbacks or {};self.commands=queue.Queue(maxsize=32)
        self.closed=False
        self.node.create_subscription(Marker,'/field_capture/lawn_map',
            lambda msg:self._deliver('map',lambda:marker_map(msg)),qos)
        self.node.create_subscription(PoseStamped,'/localization/base_pose',
            lambda msg:self._deliver('pose',(msg.pose.position.x,msg.pose.position.y,
                math.atan2(2*(msg.pose.orientation.w*msg.pose.orientation.z+
                    msg.pose.orientation.x*msg.pose.orientation.y),
                    1-2*(msg.pose.orientation.y**2+msg.pose.orientation.z**2)))),10)
        self.node.create_subscription(MarkerArray,'/field_capture/route_markers',
            lambda msg:self._deliver('routes',self._routes(msg,Marker)),qos)
        self.node.create_subscription(String,'/field_capture/gateway_status',
            lambda msg:self._deliver('status',msg.data),qos)
        self.executor=SingleThreadedExecutor(context=self.context);self.executor.add_node(self.node)
        self.thread=threading.Thread(target=self.executor.spin,name='ros-preview-spin',daemon=True)
        self.thread.start()

    def _deliver(self,name,value):
        # ROS callbacks run on the executor thread; only enqueue data here.
        try:
            item=(name,value() if callable(value) else value)
            self.commands.put_nowait(item)
        except queue.Full:
            try:self.commands.get_nowait()
            except queue.Empty:pass
            try:self.commands.put_nowait(item)
            except queue.Full:pass
        except Exception as exc:
            try:self.commands.put_nowait(('status',f'ROS 消息转换失败：{exc}'))
            except queue.Full:pass

    def drain_callbacks(self):
        """Deliver queued ROS data on the caller thread (the Tk main loop)."""
        delivered=0
        # A continuously publishing ROS graph must never hold the GUI thread
        # inside this method indefinitely.
        for _ in range(self.commands.maxsize):
            try:name,value=self.commands.get_nowait()
            except queue.Empty:return delivered
            callback=self.callbacks.get(name)
            if callback is not None:
                try:callback(value)
                except Exception as exc:
                    status=self.callbacks.get('status')
                    if status is not None:status(f'ROS 预览数据处理失败：{exc}')
            delivered+=1
        return delivered

    @staticmethod
    def _routes(message,Marker):
        return [(marker.id,marker.header.frame_id,[(p.x,p.y) for p in marker.points])
            for marker in message.markers if marker.action==Marker.ADD and
            marker.type==Marker.LINE_STRIP and marker.ns=='candidates']

    def publish(self,route):
        from geometry_msgs.msg import PoseStamped
        x,y,yaw=route.get('x',[]),route.get('y',[]),route.get('yaw',[])
        if not x or len(x)!=len(y) or len(x)!=len(yaw):
            raise ValueError('所选路线没有完整的 x/y/yaw 预览数据。')
        if not all(math.isfinite(float(value)) for values in (x,y,yaw) for value in values):
            raise ValueError('所选路线含非有限坐标，拒绝发布。')
        message=self.message_type();message.header.frame_id='world'
        # Retained preview data is not a timed command; avoid mixing clocks.
        message.header.stamp.sec=0;message.header.stamp.nanosec=0
        for px,py,heading in zip(x,y,yaw):
            pose=PoseStamped();pose.header=message.header
            pose.pose.position.x=float(px);pose.pose.position.y=float(py);pose.pose.position.z=.12
            pose.pose.orientation.z=math.sin(float(heading)*.5)
            pose.pose.orientation.w=math.cos(float(heading)*.5)
            message.poses.append(pose)
        self.publisher.publish(message)

    def close(self):
        if self.closed:return
        self.closed=True
        self.executor.shutdown(timeout_sec=1.0)
        if self.thread.is_alive():self.thread.join(timeout=1.0)
        self.node.destroy_node()
        if self.context.ok():self.context.shutdown()
