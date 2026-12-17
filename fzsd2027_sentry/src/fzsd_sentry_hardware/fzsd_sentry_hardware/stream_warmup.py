"""Wait for fresh continuous driver streams before starting the estimator."""
import math
import time


class StreamWarmup:
    def __init__(self, seconds=2., max_gap=.25, max_age=.25):
        if not all(math.isfinite(v) and v>0 for v in (seconds,max_gap,max_age)):
            raise ValueError('warmup durations must be positive and finite')
        self.seconds,self.max_gap,self.max_age=seconds,max_gap,max_age
        self.first={};self.last={};self.wall={}

    def observe(self, kind, stamp, now, wall):
        if kind not in ('imu','lidar'):
            raise ValueError('unexpected sensor stream')
        if not math.isfinite(stamp) or stamp<=0 or not -.1<=now-stamp<=self.max_age:
            self.first.pop(kind,None);self.last.pop(kind,None);self.wall.pop(kind,None)
            return
        previous=self.last.get(kind)
        if previous is None or not 0<stamp-previous<=self.max_gap:
            self.first[kind]=stamp
        self.last[kind]=stamp;self.wall[kind]=wall

    def ready(self, now, wall):
        return all(kind in self.first
            and self.last[kind]-self.first[kind]>=self.seconds-1e-9
            and -.1<=now-self.last[kind]<=self.max_age
            and 0<=wall-self.wall[kind]<=self.max_age
            for kind in ('imu','lidar'))


def main():
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,HistoryPolicy
    from sensor_msgs.msg import Imu,PointCloud2
    rclpy.init()
    node=rclpy.create_node('sensor_stream_warmup')
    node.declare_parameter('stable_seconds',2.)
    node.declare_parameter('max_gap',.25)
    node.declare_parameter('timeout',30.)
    check=StreamWarmup(float(node.get_parameter('stable_seconds').value),
                       float(node.get_parameter('max_gap').value))
    def receive(kind,message):
        stamp=message.header.stamp.sec+message.header.stamp.nanosec*1e-9
        check.observe(kind,stamp,node.get_clock().now().nanoseconds*1e-9,time.monotonic())
    qos=QoSProfile(depth=200,history=HistoryPolicy.KEEP_LAST,reliability=ReliabilityPolicy.BEST_EFFORT)
    node.create_subscription(Imu,'livox/imu',lambda m:receive('imu',m),qos)
    node.create_subscription(PointCloud2,'livox/lidar/pointcloud',lambda m:receive('lidar',m),qos)
    node.get_logger().info('Waiting for fresh continuous MID360 IMU and lidar before starting Point-LIO')
    deadline=time.monotonic()+float(node.get_parameter('timeout').value)
    result=2
    try:
        while rclpy.ok() and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            if check.ready(node.get_clock().now().nanoseconds*1e-9,time.monotonic()):
                node.get_logger().info('MID360 streams stable; starting Point-LIO and navigation sensor adapter')
                result=0
                break
        if result:
            node.get_logger().error('MID360 stream warmup timed out; estimator not started')
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
    return result
