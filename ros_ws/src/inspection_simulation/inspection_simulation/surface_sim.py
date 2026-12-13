"""ROS interface for the ideal, wall-constrained simulator."""

from copy import copy
from math import cos, isfinite, sin
import signal

from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty as ResetEvent
from std_srvs.srv import Empty
from tf2_ros import TransformBroadcaster

from .motion import Motion
from .sensors import Sensors

MODULES = ['front_left', 'front_right', 'rear_left', 'rear_right']


class SurfaceSim(Node):

    def __init__(self):
        super().__init__('surface_sim')
        self.motion = Motion()
        self.sensors = Sensors(self)
        self.slip = self.declare_parameter('slip', 0.03).value
        if not 0 <= self.slip < 1:
            raise ValueError('slip must be in [0,1)')
        self.truth = self.create_publisher(PoseStamped, 'ground_truth/pose', 10)
        self.tf = TransformBroadcaster(self)
        self.joints = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(Twist, 'cmd_vel', self.command, 10)
        self.notice = self.create_publisher(ResetEvent, 'simulation/reset', 10)
        self.create_service(Empty, 'reset_sim', self.reset)
        self.velocity = (0.0, 0.0)
        self.last_tick = self.last_command = self.get_clock().now()
        self.create_timer(0.02, self.tick)

    def command(self, msg):
        v = (msg.linear.x, msg.linear.y)
        self.velocity = v if all(map(isfinite, v)) else (0.0, 0.0)
        self.last_command = self.get_clock().now()

    def reset(self, request, response):
        self.motion = Motion()
        self.velocity = (0.0, 0.0)
        self.sensors.velocity.fill(0)
        self.notice.publish(ResetEvent())
        return response

    def tick(self):
        now = self.get_clock().now()
        dt = min(0.05, (now - self.last_tick).nanoseconds / 1e9)
        self.last_tick = now
        if (now - self.last_command).nanoseconds > 350_000_000:
            self.velocity = (0.0, 0.0)
        m = self.motion
        previous = copy(m)
        if not m.step(*self.velocity, dt, self.slip):
            self.get_logger().warn('Blocked. Reverse or reset.', throttle_duration_sec=2.0)

        pose = TransformStamped()
        pose.header.stamp = now.to_msg()
        pose.header.frame_id = 'tank_link'
        pose.child_frame_id = 'base_link'
        p = pose.transform.translation
        p.x, p.y, p.z = m.position()
        # Roll about +X keeps the top of the robot pointed towards the centre.
        pose.transform.rotation.x = sin(m.angle / 2)
        pose.transform.rotation.w = cos(m.angle / 2)
        self.tf.sendTransform(pose)
        truth = PoseStamped(header=pose.header)
        truth.pose.position.x, truth.pose.position.y, truth.pose.position.z = m.position()
        truth.pose.orientation = pose.transform.rotation
        self.truth.publish(truth)

        state = JointState()
        state.header.stamp = pose.header.stamp
        for name in MODULES:
            state.name.extend([name + '_steer', name + '_drive'])
            state.position.extend([m.steering, m.spin])
        self.joints.publish(state)
        self.sensors.publish(m, previous, dt, state)


def main():
    rclpy.init()
    node = SurfaceSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
