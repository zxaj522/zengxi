"""Compliant 3D map-cloud accumulator for the lidar track.

Only /exam/lidar/points is used as geometry.  Every point is transformed into
the map frame through the normal TF chain (localization map->exam_odom, wheel
odom exam_odom->base, robot_state_publisher base->lidar); no Gazebo truth is
used.  The accumulated cloud is published on /exam/map_cloud with the
RELIABLE + TRANSIENT_LOCAL QoS used by save_map_cloud.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener

from .map_viewer import build_point_cloud2
from .ros_contract import LATCHED, MAP_CLOUD


class LidarMapCloud(Node):
    def __init__(self):
        super().__init__('student_lidar_map_cloud')
        self.declare_parameter('voxel_size', 0.05)
        self.declare_parameter('min_range', 0.20)
        self.declare_parameter('max_range', 8.0)
        self.declare_parameter('max_points', 400000)
        self.voxel_size = max(0.01, float(self.get_parameter('voxel_size').value))
        self.min_range = float(self.get_parameter('min_range').value)
        self.max_range = float(self.get_parameter('max_range').value)
        self.max_points = int(self.get_parameter('max_points').value)
        self.voxels = {}
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/exam/lidar/points', self.on_cloud, 10)
        self.cloud_pub = self.create_publisher(PointCloud2, MAP_CLOUD, LATCHED)
        self.create_timer(1.0, self.publish_cloud)
        self.get_logger().info(
            f'3D map cloud accumulator: voxel={self.voxel_size:.3f} m, '
            f'range=[{self.min_range:.2f}, {self.max_range:.2f}] m')

    def extract_points(self, message):
        names = {field.name: field for field in message.fields}
        if not {'x', 'y', 'z'} <= set(names):
            return None
        offsets = []
        for axis in ('x', 'y', 'z'):
            field = names[axis]
            if field.datatype != 7 or field.count != 1:
                return None
            offsets.append(field.offset)
        step = int(message.point_step)
        count = int(message.width) * int(message.height)
        if count <= 0 or step < 12:
            return None
        raw = np.frombuffer(message.data, dtype=np.uint8)
        if raw.size < count * step:
            return None
        arr = raw[:count * step].reshape(count, step)
        xyz = np.column_stack([
            arr[:, offsets[0]:offsets[0] + 4].copy().view('<f4').reshape(-1),
            arr[:, offsets[1]:offsets[1] + 4].copy().view('<f4').reshape(-1),
            arr[:, offsets[2]:offsets[2] + 4].copy().view('<f4').reshape(-1),
        ]).astype(np.float64)
        finite = np.isfinite(xyz).all(axis=1)
        if not np.any(finite):
            return None
        return xyz[finite]

    def on_cloud(self, message):
        points = self.extract_points(message)
        if points is None or points.size == 0:
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', message.header.frame_id, Time())
        except Exception:
            return
        t = tf.transform.translation
        q = tf.transform.rotation
        # Quaternion rotation matrix; all points are transformed as one array.
        x, y, z, w = q.x, q.y, q.z, q.w
        rotation = np.array([
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ])
        points = points @ rotation.T
        points[:, 0] += t.x
        points[:, 1] += t.y
        points[:, 2] += t.z
        ranges = np.linalg.norm(points - np.array([t.x, t.y, t.z]), axis=1)
        valid = (ranges >= self.min_range) & (ranges <= self.max_range)
        points = points[valid]
        if points.size == 0:
            return
        keys = np.floor(points / self.voxel_size).astype(np.int64)
        for key, point in zip(map(tuple, keys), points):
            if key not in self.voxels:
                self.voxels[key] = (float(point[0]), float(point[1]), float(point[2]))
                if len(self.voxels) >= self.max_points:
                    # Keep the map bounded without losing the current scan.
                    self.voxels = dict(list(self.voxels.items())[-self.max_points // 2:])
                    break

    def publish_cloud(self):
        if not self.voxels:
            return
        points = np.asarray(list(self.voxels.values()), dtype=np.float64)
        message = build_point_cloud2(points, frame_id='map')
        message.header.stamp = self.get_clock().now().to_msg()
        self.cloud_pub.publish(message)


def main():
    rclpy.init()
    node = LidarMapCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
