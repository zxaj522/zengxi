"""No-ground-truth 2D localization for the RC2027 lidar maze.

The node uses the saved occupancy map (maze.yaml + maze.pgm), the live 2D
LaserScan, and the platform wheel odometry (exam_odom -> exam_base_footprint)
in a small particle filter.  It publishes map -> exam_odom, the robot pose,
and the localization path.  No Gazebo truth topic or service is used.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from .map_viewer import build_occupancy_grid
from .pcd_io import load_occupancy_map
from .ros_contract import LATCHED, LOC_PATH, POSE, now, pose2, stamped_pose


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class LidarLocalization(Node):
    def __init__(self):
        super().__init__('student_lidar_localization')
        self.declare_parameter('map_yaml', '')
        self.declare_parameter('initial_pose', [0.0, 0.0, 0.0])
        self.declare_parameter('particle_count', 300)
        self.declare_parameter('sensor_sigma', 0.12)
        self.declare_parameter('odom_xy_noise', 0.015)
        self.declare_parameter('odom_yaw_noise', 0.01)
        self.declare_parameter('beam_step', 2)
        self.declare_parameter('max_scan_range', 8.0)

        map_yaml = str(self.get_parameter('map_yaml').value)
        if not map_yaml:
            raise ValueError('map_yaml parameter is required')
        initial = [float(v) for v in self.get_parameter('initial_pose').value]
        if len(initial) != 3:
            raise ValueError('initial_pose must be [x, y, yaw]')
        self.initial_pose = initial
        self.map_values, self.resolution, self.origin = load_occupancy_map(map_yaml)
        self.grid_msg = build_occupancy_grid(
            self.map_values, self.resolution, self.origin, frame_id='map')
        self.height, self.width = self.map_values.shape
        self.occupied = self.map_values == 100
        self.distance_field = distance_transform_edt(~self.occupied) * self.resolution
        self.sensor_sigma = max(0.03, float(self.get_parameter('sensor_sigma').value))
        self.odom_xy_noise = max(0.001, float(self.get_parameter('odom_xy_noise').value))
        self.odom_yaw_noise = max(0.001, float(self.get_parameter('odom_yaw_noise').value))
        self.beam_step = max(1, int(self.get_parameter('beam_step').value))
        self.max_scan_range = float(self.get_parameter('max_scan_range').value)

        count = max(50, int(self.get_parameter('particle_count').value))
        rng = np.random.default_rng(2027)
        self.rng = rng
        self.particles = np.column_stack((
            rng.normal(initial[0], 0.06, count),
            rng.normal(initial[1], 0.06, count),
            rng.normal(initial[2], 0.04, count),
        ))
        self.weights = np.full(count, 1.0 / count)
        self.scan = None
        self.last_odom = None
        self.last_odom_stamp = None
        self.estimate = None
        self.odom_pose = None
        self.path = []
        self.last_path_time = 0.0
        self.last_map_time = 0.0
        self.last_pose_time = 0.0
        # Always publish a usable map frame, even before the first scan match.
        self.map_odom = (0.0, 0.0, 0.0)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', LATCHED)
        self.pose_pub = self.create_publisher(PoseStamped, POSE, 10)
        self.path_pub = self.create_publisher(Path, LOC_PATH, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/exam/scan', self.on_scan, 10)
        self.create_timer(0.10, self.update)
        self.create_timer(0.05, self.publish_state)
        self.create_timer(0.05, self.publish_tf)
        self.create_timer(1.0, self.publish_map)
        self.get_logger().info(
            f'localization map={map_yaml} {self.width}x{self.height} '
            f'res={self.resolution:.3f} particles={count}')
        self.publish_map()

    def on_scan(self, message):
        self.scan = message

    def lookup(self, parent, child):
        try:
            return self.tf_buffer.lookup_transform(parent, child, Time())
        except Exception:
            return None

    def update(self):
        if self.scan is None:
            return
        odom = self.lookup('exam_odom', 'exam_base_footprint')
        lidar = self.lookup('exam_base_footprint', 'exam_lidar_link')
        if odom is None or lidar is None:
            return
        tx = odom.transform.translation.x
        ty = odom.transform.translation.y
        q = odom.transform.rotation
        tyaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        odom_pose = (tx, ty, tyaw)
        stamp = self.get_clock().now().to_msg()

        if self.last_odom is not None:
            dx = tx - self.last_odom[0]
            dy = ty - self.last_odom[1]
            dyaw = wrap(tyaw - self.last_odom[2])
            n = len(self.particles)
            sx = self.odom_xy_noise * (abs(dx) + abs(dy)) + 0.002
            sy = self.odom_xy_noise * (abs(dx) + abs(dy)) + 0.002
            syaw = self.odom_yaw_noise * abs(dyaw) + 0.002
            self.particles[:, 0] += dx + self.rng.normal(0.0, sx, n)
            self.particles[:, 1] += dy + self.rng.normal(0.0, sy, n)
            self.particles[:, 2] = np.array([
                wrap(a + dyaw + self.rng.normal(0.0, syaw))
                for a in self.particles[:, 2]
            ])
        self.last_odom = odom_pose

        self.measure(self.scan, lidar.transform.translation.x,
                     lidar.transform.translation.y, odom_pose)
        self.odom_pose = odom_pose
        self.last_odom_stamp = stamp

        # Map -> base estimate and map -> odom correction.
        weights = self.weights
        x = float(np.sum(weights * self.particles[:, 0]))
        y = float(np.sum(weights * self.particles[:, 1]))
        s = float(np.sum(weights * np.sin(self.particles[:, 2])))
        c = float(np.sum(weights * np.cos(self.particles[:, 2])))
        yaw = math.atan2(s, c)
        self.estimate = (x, y, yaw)

        cy, sy = math.cos(yaw), math.sin(yaw)
        co, so = math.cos(tyaw), math.sin(tyaw)
        # T_map_odom = T_map_base @ inverse(T_odom_base)
        r_odom_inv = np.array([[co, so], [-so, co]])
        t_odom_map = r_odom_inv @ np.array([tx, ty])
        t_map_odom = np.array([x, y]) - np.array([[cy, -sy], [sy, cy]]) @ t_odom_map
        yaw_map_odom = wrap(yaw - tyaw)
        self.odom_pose = odom_pose
        self.map_odom = (float(t_map_odom[0]), float(t_map_odom[1]), yaw_map_odom)

        if self.last_path_time == 0.0 or now(self) - self.last_path_time >= 0.25:
            self.path.append((x, y, yaw))
            self.last_path_time = now(self)

    def measure(self, scan, lidar_x, lidar_y, odom_pose):
        ranges = np.asarray(scan.ranges, dtype=np.float64)
        if ranges.size == 0:
            return
        idx = np.arange(0, ranges.size, self.beam_step)
        rr = ranges[idx]
        angles = scan.angle_min + idx * scan.angle_increment
        valid = np.isfinite(rr) & (rr > max(0.12, float(scan.range_min))) & (
            rr < min(float(scan.range_max), self.max_scan_range))
        if not np.any(valid):
            return
        rr = rr[valid]
        angles = angles[valid]
        # Point in the laser frame, then in the robot base frame, then in map.
        bx = rr * np.cos(angles) + lidar_x
        by = rr * np.sin(angles) + lidar_y
        px = self.particles[:, 0:1]
        py = self.particles[:, 1:2]
        yaw = self.particles[:, 2:3]
        c = np.cos(yaw)
        s = np.sin(yaw)
        mx = px + c * bx[None, :] - s * by[None, :]
        my = py + s * bx[None, :] + c * by[None, :]
        col = np.floor((mx - self.origin[0]) / self.resolution).astype(int)
        row = np.floor((my - self.origin[1]) / self.resolution).astype(int)
        inside = (col >= 0) & (col < self.width) & (row >= 0) & (row < self.height)
        dist = np.full(mx.shape, 4.0)
        rows = np.clip(row, 0, self.height - 1)
        cols = np.clip(col, 0, self.width - 1)
        dist[inside] = self.distance_field[rows[inside], cols[inside]]
        likelihood = np.exp(-0.5 * (dist / self.sensor_sigma) ** 2)
        score = np.sum(likelihood, axis=1)
        score = np.maximum(score, 1e-12)
        self.weights *= score
        total = float(np.sum(self.weights))
        if not np.isfinite(total) or total <= 0.0:
            self.weights.fill(1.0 / len(self.weights))
            return
        self.weights /= total
        n_eff = 1.0 / float(np.sum(self.weights ** 2))
        if n_eff < len(self.weights) * 0.55:
            self.resample()

    def resample(self):
        n = len(self.weights)
        positions = (self.rng.random() + np.arange(n)) / n
        cumulative = np.cumsum(self.weights)
        indices = np.searchsorted(cumulative, positions)
        indices = np.clip(indices, 0, n - 1)
        self.particles = self.particles[indices]
        self.weights.fill(1.0 / n)

    def publish_tf(self, stamp=None):
        if stamp is None:
            stamp = self.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'exam_odom'
        transform.transform.translation.x = self.map_odom[0]
        transform.transform.translation.y = self.map_odom[1]
        transform.transform.translation.z = 0.0
        yaw = self.map_odom[2]
        transform.transform.rotation.z = math.sin(yaw / 2.0)
        transform.transform.rotation.w = math.cos(yaw / 2.0)
        self.tf_broadcaster.sendTransform(transform)

    def publish_map(self):
        stamp = self.get_clock().now().to_msg()
        self.grid_msg.header.stamp = stamp
        self.map_pub.publish(self.grid_msg)

    def publish_state(self):
        if self.estimate is None:
            return
        stamp = self.get_clock().now().to_msg()
        x, y, yaw = self.estimate
        self.pose_pub.publish(stamped_pose(stamp, x, y, yaw))
        if now(self) - self.last_pose_time >= 0.5:
            message = Path()
            message.header.stamp = stamp
            message.header.frame_id = 'map'
            for px, py, pyaw in self.path:
                message.poses.append(stamped_pose(stamp, px, py, pyaw))
            self.path_pub.publish(message)
            self.last_pose_time = now(self)


def main():
    rclpy.init()
    node = LidarLocalization()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
