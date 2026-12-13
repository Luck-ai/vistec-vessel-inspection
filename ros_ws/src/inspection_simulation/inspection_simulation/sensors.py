"""Publish synthetic measurements independently of the truth topics."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Vector3
import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, Imu, JointState, PointCloud2, PointField

from . import optics
from .samples import sample


class Sensors:

    def __init__(self, node):
        self.noise = node.declare_parameter('noise', True).value
        self.rng = np.random.default_rng(42)
        path = Path(get_package_share_directory('inspection_description'))
        self.camera = optics.Camera(path / 'meshes' / 'cracks.stl')
        self.velocity = np.zeros(3)
        self.frame = 0

        def pub(kind, name):
            return node.create_publisher(kind, name, qos_profile_sensor_data)

        self.encoders = pub(JointState, 'wheel_encoders')
        self.imu = pub(Imu, 'livox/imu')
        self.cloud = pub(PointCloud2, 'livox/lidar')
        self.color = pub(Image, 'camera/color/image_raw')
        self.depth = pub(Image, 'camera/depth/image_raw')
        self.info = pub(CameraInfo, 'camera/camera_info')

    def publish(self, m, previous, dt, state):
        if dt <= 0:
            return
        stamp = state.header.stamp
        enc = JointState()
        enc.header.stamp = stamp
        enc.name = state.name
        angles, rates, acc, gyro, self.velocity = sample(
            m, previous, dt, self.velocity, self.rng, self.noise)
        enc.position = angles.tolist()
        enc.velocity = rates.tolist()
        self.encoders.publish(enc)

        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, 'livox_link'
        imu.orientation_covariance[0] = -1.0
        imu.linear_acceleration = Vector3(x=float(acc[0]), y=float(acc[1]), z=float(acc[2]))
        imu.angular_velocity = Vector3(x=float(gyro[0]), y=float(gyro[1]), z=float(gyro[2]))
        if self.noise:
            for i in (0, 4, 8):
                imu.linear_acceleration_covariance[i] = 0.03**2
                imu.angular_velocity_covariance[i] = 0.002**2
        self.imu.publish(imu)
        self.frame += 1
        if self.frame % 5 == 0:
            self.scan(stamp, m)
        if self.frame % 5 == 2:
            self.images(stamp, m)

    def scan(self, stamp, m):
        xyz = optics.lidar(m, self.rng, self.noise)
        msg = PointCloud2(height=1, width=len(xyz), point_step=12,
                          row_step=12*len(xyz), is_dense=True)
        msg.header.stamp, msg.header.frame_id = stamp, 'livox_link'
        msg.fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
                      for i, k in enumerate('xyz')]
        msg.data = xyz.tobytes()
        self.cloud.publish(msg)

    def images(self, stamp, m):
        rgb, depth = self.camera.render(m, self.rng, self.noise)
        info = CameraInfo(height=optics.HEIGHT, width=optics.WIDTH)
        info.header.stamp, info.header.frame_id = stamp, 'camera_optical_frame'
        f, x, y = optics.FOCAL, optics.CX, optics.CY
        info.distortion_model = 'plumb_bob'
        info.d = [0.0]*5
        info.k = [f, 0., x, 0., f, y, 0., 0., 1.]
        info.r = np.eye(3).flatten().tolist()
        info.p = [f, 0., x, 0., 0., f, y, 0., 0., 0., 1., 0.]
        self.info.publish(info)
        for pub, data, encoding in [(self.color, rgb, 'rgb8'), (self.depth, depth, '32FC1')]:
            image = Image(header=info.header, height=info.height, width=info.width,
                          encoding=encoding, step=data.strides[0])
            image.data = data.tobytes()
            pub.publish(image)
