"""Live driver. Inputs are the six noisy sensor streams, never simulator TF."""

from pathlib import Path
import signal
import time

import cv2
from geometry_msgs.msg import PoseStamped, Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, Imu, JointState, PointCloud2, PointField
from std_msgs.msg import Empty, String

from .localization import Estimate, pose
from .navigation import Driver, LONG, RING
from .survey import Survey


def seconds(m):
    stamp = m.header.stamp
    return stamp.sec + stamp.nanosec*1e-9


class Inspector(Node):

    def __init__(self):
        super().__init__('inspector')
        default = str(Path.home()/'VISTEC-inspections'/time.strftime('%Y%m%d-%H%M%S'))
        self.survey = Survey(self.declare_parameter('output', default).value)
        self.get_logger().info(f'Reviews saved in {self.survey.folder}')
        self.driver = Driver()
        self.cmd = self.create_publisher(Twist, 'cmd_vel', 10)
        self.fused = self.create_publisher(PoseStamped, 'inspection/pose', 10)
        self.wheel = self.create_publisher(PoseStamped, 'inspection/wheel_pose', 10)
        self.cloud = self.create_publisher(PointCloud2, 'inspection/map', 1)
        self.status = self.create_publisher(String, 'inspection/status', 10)
        self.reset()
        for name, kind, fn in [
            ('wheel_encoders', JointState, self.encoders), ('livox/imu', Imu, self.imu),
            ('livox/lidar', PointCloud2, self.scan), ('camera/color/image_raw', Image, self.rgb),
            ('camera/depth/image_raw', Image, self.depth),
        ]:
            self.create_subscription(kind, name, fn, qos_profile_sensor_data)
        self.create_subscription(Empty, 'simulation/reset', self.reset, 10)
        self.create_subscription(String, 'inspection/request', self.request, 10)
        self.create_timer(.04, self.tick)
        self.create_timer(1., self.map_and_status)

    def reset(self, msg=None):
        self.stop('Waiting for sensors')
        self.e = Estimate()
        self.times = {}
        self.frames = {}
        self.survey.frame = None
        self.survey.covered.fill(False)

    def stop(self, reason='Stopped'):
        self.driver.stop(reason)
        self.cmd.publish(Twist())

    def encoders(self, msg):
        stamp = seconds(msg)
        dt = stamp-self.times.get('enc', stamp)
        self.times['enc'] = stamp
        self.e.encoders(np.array(msg.position[::2]), np.array(msg.velocity[1::2]), dt)

    def imu(self, msg):
        stamp = seconds(msg)
        dt = stamp-self.times.get('imu', stamp)
        self.times['imu'] = stamp
        acc, gyro = msg.linear_acceleration, msg.angular_velocity
        self.e.imu((acc.x, acc.y, acc.z), (gyro.x, gyro.y, gyro.z), dt)

    def scan(self, msg):
        self.e.scan(np.frombuffer(msg.data, '<f4').reshape(-1, 3), seconds(msg))
        if self.e.ready and self.driver.status == 'Waiting for sensors':
            self.driver.status = 'Ready'

    def rgb(self, msg):
        self.image(msg, 'rgb', np.frombuffer(msg.data, 'u1').reshape(msg.height, msg.width, 3))

    def depth(self, msg):
        self.image(msg, 'depth', np.frombuffer(msg.data, '<f4').reshape(msg.height, msg.width))

    def image(self, msg, kind, data):
        stamp = seconds(msg)
        frame = self.frames.setdefault(stamp, {})
        frame[kind] = data
        if len(frame) == 2 and self.e.ready:
            self.times['camera'] = stamp
            self.survey.observe(frame['rgb'], frame['depth'], self.e.pos, stamp)
            del self.frames[stamp]
        if len(self.frames) > 6:
            del self.frames[min(self.frames)]

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def healthy(self):
        return self.e.ready and self.now()-min(self.e.last_fix, *(
            self.times.get(k, 0) for k in ('imu', 'enc', 'camera'))) < .7

    def request(self, msg):
        if msg.data in ('length', 'ring'):
            self.go(LONG if msg.data == 'length' else RING)
        elif msg.data == 'stop':
            self.stop()
        else:
            try:
                x, u = map(float, msg.data.split())
                if not np.isfinite([x, u]).all():
                    raise ValueError
                self.go('Point', (x, u))
            except ValueError:
                self.stop('Expected depth and arc in metres')

    def go(self, mode, goal=None):
        if not self.healthy():
            self.stop('Waiting for sensors')
            return
        try:
            self.driver.start(self.e.pos, self.now(), mode, goal)
        except ValueError as exc:
            self.stop(str(exc))

    def tick(self):
        if self.driver.mode:
            vx, vy = self.driver.update(
                self.e.pos, self.now(), self.survey.offsets, self.healthy())
            cmd = Twist()
            cmd.linear.x, cmd.linear.y = float(vx), float(vy)
            self.cmd.publish(cmd)
        if self.e.ready:
            for pub, values in [(self.fused, (*self.e.pos, self.e.yaw)),
                                (self.wheel, self.e.wheel)]:
                msg = PoseStamped()
                msg.header.frame_id = 'tank_link'
                msg.header.stamp = self.get_clock().now().to_msg()
                p, q = msg.pose.position, msg.pose.orientation
                (p.x, p.y, p.z), (q.x, q.y, q.z, q.w) = pose(*values)
                pub.publish(msg)

    def map_and_status(self):
        self.status.publish(String(data=self.driver.status))
        if not self.cloud.get_subscription_count() or not self.e.ready:
            return
        points = self.e.points()
        msg = PointCloud2(height=1, width=len(points), point_step=12,
                          row_step=12*len(points), is_dense=True)
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'tank_link'
        msg.fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
                      for i, k in enumerate('xyz')]
        msg.data = points.tobytes()
        self.cloud.publish(msg)


def main():
    cv2.setNumThreads(1)
    rclpy.init()
    node = Inspector()
    try:
        if node.declare_parameter('gui', True).value:
            from .window import run
            # Quit through Qt instead of interrupting a paint or ROS callback.
            from PyQt5.QtCore import QCoreApplication
            signal.signal(signal.SIGINT, lambda *_: QCoreApplication.quit())
            run(node)
        else:
            rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        rclpy.try_shutdown()
