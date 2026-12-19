"""Lidar-track mission: no-truth goal navigation, local obstacle avoidance, status.

The node receives /exam/mission/goal (PoseStamped), plans an A* path on the
saved 2D occupancy map and follows it with a small DWA that also uses the live
2D LaserScan.  It does not publish the final controller topic; the velocity
guard is the single publisher of /exam/drive_controller/cmd_vel_unstamped.
"""
import heapq
import math
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.time import Time
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener

from .ros_contract import CMD, GOAL, LATCHED, POSE, STATUS, now, pose2, status


def wrap(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class LidarMission(Node):
    def __init__(self):
        super().__init__('student_lidar_mission')
        self.declare_parameter('robot_radius', 0.36)
        self.declare_parameter('xy_goal_tolerance', 0.07)
        self.declare_parameter('yaw_goal_tolerance', 0.10)
        self.declare_parameter('lookahead', 0.35)
        self.declare_parameter('max_linear', 0.28)
        self.declare_parameter('max_angular', 1.2)
        self.declare_parameter('use_tf_scan_offset', True)
        self.declare_parameter('use_3d_obstacles', True)
        self.declare_parameter('low_z_min', 0.04)
        self.declare_parameter('low_z_max', 0.35)
        self.declare_parameter('goal_zone_step', 0.05)
        self.declare_parameter('reverse_speed', 0.15)
        self.declare_parameter('stop_clearance', 0.0)

        self.robot_radius = float(self.get_parameter('robot_radius').value)
        self.xy_goal_tolerance = float(self.get_parameter('xy_goal_tolerance').value)
        self.yaw_goal_tolerance = float(self.get_parameter('yaw_goal_tolerance').value)
        self.lookahead = float(self.get_parameter('lookahead').value)
        self.max_linear = float(self.get_parameter('max_linear').value)
        self.max_angular = float(self.get_parameter('max_angular').value)
        self.use_tf_scan_offset = bool(self.get_parameter('use_tf_scan_offset').value)
        self.use_3d_obstacles = bool(self.get_parameter('use_3d_obstacles').value)
        self.low_z_min = float(self.get_parameter('low_z_min').value)
        self.low_z_max = float(self.get_parameter('low_z_max').value)
        self.goal_zone_step = max(0.05, float(self.get_parameter('goal_zone_step').value))
        self.reverse_speed = min(0.3, abs(float(self.get_parameter('reverse_speed').value)))
        self.stop_clearance = max(0.05, float(self.get_parameter('stop_clearance').value))

        self.map_values = None
        self.resolution = 0.0
        self.origin = (0.0, 0.0)
        self.dist_field = None
        self.map_width = 0
        self.map_height = 0
        self.pose = None
        self.goal = None
        self.goal_pose = None
        self.path = []
        self.path_index = 0
        self.scan = None
        self.pose_time = 0.0
        self.goal_time = 0.0
        self.start_time = now(self)
        self.elapsed = 0.0
        self.state = 'waiting'
        self.error = ''
        self.last_replan = 0.0
        self.arrived = False
        self.selected_goal = None
        self.goal_zone = None
        self.zone_yaw_allowance = math.radians(20.0)
        self.points_msg = None
        self.low_points = np.zeros((0, 2))
        self.dynamic_low_points = np.zeros((0, 2))
        self.low_blocked = None
        self.last_goal_select = 0.0
        self.last_progress_pose = None
        self.last_progress_time = 0.0
        self.recovery_until = 0.0
        self.last_low_log = 0.0

        self.load_goal_zone()
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(PoseStamped, POSE, self.on_pose, 10)
        self.create_subscription(PoseStamped, GOAL, self.on_goal, LATCHED)
        self.create_subscription(LaserScan, '/exam/scan', self.on_scan, 10)
        if self.use_3d_obstacles:
            self.create_subscription(PointCloud2, '/exam/lidar/points', self.on_points, 10)
        self.cmd_pub = self.create_publisher(Twist, '/exam/nav/cmd_vel', 10)
        self.arrived_pub = self.create_publisher(Bool, '/exam/nav/arrived', LATCHED)
        self.status_pub = self.create_publisher(String, STATUS, 10)
        self.arrived_pub.publish(Bool(data=False))
        self.create_timer(0.10, self.tick)
        self.get_logger().info('mission node waiting for map, pose and /exam/mission/goal')

    def on_map(self, message):
        if self.map_values is None:
            values = np.asarray(message.data, dtype=np.int8).reshape(
                message.info.height, message.info.width)
            self.map_values = values
            self.map_height, self.map_width = values.shape
            self.resolution = float(message.info.resolution)
            self.origin = (float(message.info.origin.position.x),
                           float(message.info.origin.position.y))
            self.dist_field = distance_transform_edt(values != 100) * self.resolution
            self.get_logger().info(
                f'mission map {self.map_width}x{self.map_height} '
                f'res={self.resolution:.3f} origin={self.origin}')

    def on_pose(self, message):
        self.pose = self.pose2(message)
        self.pose_time = now(self)

    def on_goal(self, message):
        new_pose = (float(message.pose.position.x),
                    float(message.pose.position.y),
                    self.yaw(message.pose.orientation))
        # A transient/latched goal publisher may repeat the same target.  Do
        # not retract an already-true arrived state for the same stop pose.
        if self.arrived and self.goal_pose is not None:
            if (math.hypot(new_pose[0] - self.goal_pose[0],
                           new_pose[1] - self.goal_pose[1]) < 0.05 and
                    abs(wrap(new_pose[2] - self.goal_pose[2])) < 0.10):
                return
        self.goal = message
        self.goal_time = now(self)
        self.goal_pose = new_pose
        self.selected_goal = None
        self.path = []
        self.path_index = 0
        self.arrived = False
        self.last_replan = 0.0
        self.last_goal_select = 0.0
        self.last_progress_pose = None
        self.last_progress_time = 0.0
        self.recovery_until = 0.0
        self.last_low_log = 0.0
        self.state = 'planning'
        self.error = ''
        self.arrived_pub.publish(Bool(data=False))

    def on_scan(self, message):
        self.scan = message

    def on_points(self, message):
        self.points_msg = message

    @staticmethod
    def extract_points(message):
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
        return np.column_stack([
            arr[:, offsets[0]:offsets[0] + 4].copy().view('<f4').reshape(-1),
            arr[:, offsets[1]:offsets[1] + 4].copy().view('<f4').reshape(-1),
            arr[:, offsets[2]:offsets[2] + 4].copy().view('<f4').reshape(-1),
        ]).astype(np.float64)

    def process_low_points(self):
        """Project 3D non-ground low points into map; catches the 0.2 m cube."""
        if not self.use_3d_obstacles or self.points_msg is None or self.pose is None:
            return
        message = self.points_msg
        points = self.extract_points(message)
        if points is None or points.size == 0:
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', message.header.frame_id, Time())
        except Exception:
            return
        t = tf.transform.translation
        q = tf.transform.rotation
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
        keep = (points[:, 2] > self.low_z_min) & (points[:, 2] < self.low_z_max)
        # Remove the robot's own deck/body points using the actual footprint
        # rectangle in the base frame.  Do NOT use a large circular range
        # filter: a 0.20 m red cube only 0.33 m away would otherwise be
        # discarded as "self", allowing the robot to drive into it.
        try:
            tf_base = self.tf_buffer.lookup_transform(
                'exam_base_footprint', message.header.frame_id, Time())
            tb = tf_base.transform.translation
            qb = tf_base.transform.rotation
            ax, ay, az, aw = qb.x, qb.y, qb.z, qb.w
            rb = np.array([
                [1 - 2 * (ay * ay + az * az), 2 * (ax * ay - az * aw), 2 * (ax * az + ay * aw)],
                [2 * (ax * ay + az * aw), 1 - 2 * (ax * ax + az * az), 2 * (ay * az - ax * aw)],
                [2 * (ax * az - ay * aw), 2 * (ay * az + ax * aw), 1 - 2 * (ax * ax + ay * ay)],
            ])
            base = self.extract_points(message) @ rb.T
            base[:, 0] += tb.x
            base[:, 1] += tb.y
            self_mask = ((np.abs(base[:, 0]) < 0.31) &
                         (np.abs(base[:, 1]) < 0.29))
            keep &= ~self_mask
        except Exception:
            px, py, _ = self.pose
            keep &= np.hypot(points[:, 0] - px, points[:, 1] - py) > 0.30
        points = points[keep]
        if points.size == 0:
            self.low_points = np.zeros((0, 2))
            self.low_blocked = None
            return
        self.low_points = points[:, :2]
        cell_cols = np.floor((points[:, 0] - self.origin[0]) / self.resolution).astype(int)
        cell_rows = np.floor((points[:, 1] - self.origin[1]) / self.resolution).astype(int)
        in_map = ((cell_cols >= 0) & (cell_cols < self.map_width) &
                  (cell_rows >= 0) & (cell_rows < self.map_height))
        dynamic = np.zeros(len(points), dtype=bool)
        if np.any(in_map):
            dynamic[in_map] = self.map_values[cell_rows[in_map], cell_cols[in_map]] == 0
        self.dynamic_low_points = points[dynamic, :2]
        if now(self) - self.last_low_log > 2.0:
            px, py, _ = self.pose
            nearest = float(np.min(np.hypot(self.low_points[:, 0] - px,
                                           self.low_points[:, 1] - py)))
            self.get_logger().info(
                f'3D low points={len(self.low_points)} dynamic={len(self.dynamic_low_points)} '
                f'nearest={nearest:.3f} m')
            self.last_low_log = now(self)
        mask = np.zeros((self.map_height, self.map_width), dtype=bool)
        cols = np.floor((points[:, 0] - self.origin[0]) / self.resolution).astype(int)
        rows = np.floor((points[:, 1] - self.origin[1]) / self.resolution).astype(int)
        inside = ((cols >= 0) & (cols < self.map_width) &
                  (rows >= 0) & (rows < self.map_height))
        if np.any(inside):
            mask[rows[inside], cols[inside]] = True
            self.low_blocked = (distance_transform_edt(~mask) * self.resolution <=
                                self.robot_radius + 0.02)
        else:
            self.low_blocked = None

    def load_goal_zone(self):
        """Read the task's stop-zone rectangle from the shipped maze spec."""
        try:
            path = (Path(get_package_share_directory('rc2027_exam')) /
                    'config' / 'maze_spec.yaml')
            spec = yaml.safe_load(path.read_text(encoding='utf-8'))
            # The visible blue stop pad in the simulation is the marker
            # 'goal_pad' (5.675, 5.40; 0.80 x 0.95).  Previous versions used
            # lidar_goal_zone (4.20-4.90), which is west of the blue pad.
            pad = spec['markers']['goal_pad']
            cx, cy = float(pad['pose'][0]), float(pad['pose'][1])
            sx, sy = float(pad['size'][0]), float(pad['size'][1])
            self.goal_zone = (cx - sx / 2.0, cx + sx / 2.0,
                              cy - sy / 2.0, cy + sy / 2.0)
            self.zone_yaw_allowance = math.radians(20.0)
            self.get_logger().info(
                f'blue goal_pad stop zone x=[{self.goal_zone[0]:.2f},'
                f'{self.goal_zone[1]:.2f}] y=[{self.goal_zone[2]:.2f},'
                f'{self.goal_zone[3]:.2f}]')
        except Exception as exc:
            self.goal_zone = None
            self.get_logger().warn(f'goal_pad unavailable: {exc}')

    @staticmethod
    def yaw(q):
        return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    @staticmethod
    def pose2(message):
        return (float(message.pose.position.x),
                float(message.pose.position.y),
                LidarMission.yaw(message.pose.orientation))

    def world_to_cell(self, x, y):
        return (int(math.floor((x - self.origin[0]) / self.resolution)),
                int(math.floor((y - self.origin[1]) / self.resolution)))

    def cell_to_world(self, col, row):
        return (self.origin[0] + (col + 0.5) * self.resolution,
                self.origin[1] + (row + 0.5) * self.resolution)

    def build_blocked(self):
        if self.map_values is None:
            return None
        # Unknown and occupied cells are never free; inflation keeps the robot
        # body away from walls and the cube the map may contain.  The same
        # robot-radius inflation is applied to live low 3D points (red cube).
        blocked = (self.map_values != 0) | (self.dist_field < self.robot_radius)
        if self.low_blocked is not None:
            blocked = blocked | self.low_blocked
        return blocked

    def nearest_free(self, cell, blocked, max_radius=12):
        col, row = cell
        best = None
        for radius in range(0, max_radius + 1):
            for dc in range(-radius, radius + 1):
                for dr in range(-radius, radius + 1):
                    if abs(dc) != radius and abs(dr) != radius:
                        continue
                    c, r = col + dc, row + dr
                    if 0 <= c < self.map_width and 0 <= r < self.map_height and not blocked[r, c]:
                        return (c, r)
            if best is not None:
                return best
        return None

    def plan(self, start_pose, goal, allow_goal_adjust=True):
        blocked = self.build_blocked()
        if blocked is None:
            return []
        start = self.world_to_cell(start_pose[0], start_pose[1])
        target = self.world_to_cell(goal[0], goal[1])
        if not (0 <= start[0] < self.map_width and 0 <= start[1] < self.map_height):
            return []
        if blocked[start[1], start[0]]:
            start = self.nearest_free(start, blocked, 8)
            if start is None:
                return []
        goal_cell = None
        if 0 <= target[0] < self.map_width and 0 <= target[1] < self.map_height:
            if not blocked[target[1], target[0]]:
                goal_cell = target
            elif allow_goal_adjust:
                goal_cell = self.nearest_free(target, blocked, 16)
            else:
                return []
        elif allow_goal_adjust:
            goal_cell = self.nearest_free((min(max(target[0], 0), self.map_width - 1),
                                           min(max(target[1], 0), self.map_height - 1)),
                                          blocked, 16)
        else:
            return []
        if goal_cell is None:
            return []
        # 8-connected A*.
        open_heap = [(0.0, start)]
        came = {}
        g_score = {start: 0.0}
        while open_heap:
            _, current = heapq.heappop(open_heap)
            if current == goal_cell:
                cells = [current]
                while current in came:
                    current = came[current]
                    cells.append(current)
                cells.reverse()
                return [self.cell_to_world(c, r) for c, r in cells]
            cx, cy = current
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1),
                           (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nx, ny = cx + dx, cy + dy
                if not (0 <= nx < self.map_width and 0 <= ny < self.map_height):
                    continue
                if blocked[ny, nx]:
                    continue
                step = 1.41421356 if dx and dy else 1.0
                # Do not cut diagonally through a wall corner.
                if dx and dy and (blocked[cy, nx] or blocked[ny, cx]):
                    continue
                candidate = g_score[current] + step
                if candidate < g_score.get((nx, ny), 1e9):
                    g_score[(nx, ny)] = candidate
                    came[(nx, ny)] = current
                    h = math.hypot(nx - goal_cell[0], ny - goal_cell[1])
                    heapq.heappush(open_heap, (candidate + h, (nx, ny)))
        return []

    def choose_stop(self):
        """Pick the nearest safe, reachable point inside the task stop zone."""
        if self.goal_pose is None or self.pose is None or self.map_values is None:
            return False
        nominal = self.goal_pose
        yaw = nominal[2]
        candidates = []
        if self.goal_zone is None:
            candidates.append(nominal)
        else:
            x0, x1, y0, y1 = self.goal_zone
            if x0 <= nominal[0] <= x1 and y0 <= nominal[1] <= y1:
                candidates.append(nominal)
            for x in np.arange(x0, x1 + 1e-6, self.goal_zone_step):
                for y in np.arange(y0, y1 + 1e-6, self.goal_zone_step):
                    candidates.append((float(x), float(y), yaw))
        # Prefer a point near the center of the blue stop pad; the published
        # goal may be the old 4.65 point west of the pad.
        if self.goal_zone is not None:
            x0, x1, y0, y1 = self.goal_zone
            center = ((x0 + x1) / 2.0, (y0 + y1) / 2.0)
        else:
            center = (nominal[0], nominal[1])
        candidates.sort(key=lambda c: (
            math.hypot(c[0] - center[0], c[1] - center[1]),
            math.hypot(c[0] - self.pose[0], c[1] - self.pose[1])))
        seen = set()
        for candidate in candidates:
            key = (round(candidate[0], 2), round(candidate[1], 2))
            if key in seen:
                continue
            seen.add(key)
            if self.dynamic_low_points.size:
                d_low = float(np.min(np.hypot(self.dynamic_low_points[:, 0] - candidate[0],
                                              self.dynamic_low_points[:, 1] - candidate[1])))
                if d_low < self.robot_radius + self.stop_clearance:
                    continue
            path = self.plan(self.pose, candidate, allow_goal_adjust=False)
            if path:
                self.selected_goal = candidate
                self.path = path
                self.path_index = 0
                self.last_replan = now(self)
                self.last_goal_select = now(self)
                self.state = 'navigating'
                self.error = ''
                self.get_logger().info(
                    f'selected stop ({candidate[0]:.3f}, {candidate[1]:.3f}) '
                    f'in goal zone {self.goal_zone}')
                return True
        self.selected_goal = None
        self.path = []
        self.error = 'no reachable safe stop point in goal zone'
        return False

    def scan_points_map(self):
        if self.scan is None or self.pose is None:
            return np.zeros((0, 2))
        ranges = np.asarray(self.scan.ranges, dtype=np.float64)
        if ranges.size == 0:
            return np.zeros((0, 2))
        angles = self.scan.angle_min + np.arange(ranges.size) * self.scan.angle_increment
        valid = (np.isfinite(ranges) & (ranges > 0.12) &
                 (ranges < min(float(self.scan.range_max), 8.0)))
        rr = ranges[valid]
        aa = angles[valid]
        if rr.size == 0:
            return np.zeros((0, 2))
        lx, ly = -0.02, 0.0
        if self.use_tf_scan_offset:
            try:
                tf = self.tf_buffer.lookup_transform(
                    'exam_base_footprint', 'exam_lidar_link', Time())
                lx = float(tf.transform.translation.x)
                ly = float(tf.transform.translation.y)
            except Exception:
                pass
        bx = rr * np.cos(aa) + lx
        by = rr * np.sin(aa) + ly
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        return np.column_stack((x + c * bx - s * by, y + s * bx + c * by))

    def path_lookahead(self):
        if not self.path:
            return None
        px, py, _ = self.pose
        # Follow the closest point that is still ahead; do not go backwards.
        best_i = 0
        best_d = 1e9
        for i in range(self.path_index, min(len(self.path), self.path_index + 20)):
            d = math.hypot(self.path[i][0] - px, self.path[i][1] - py)
            if d < best_d:
                best_d = d
                best_i = i
        self.path_index = max(self.path_index, best_i)
        for i in range(best_i, len(self.path)):
            if math.hypot(self.path[i][0] - px, self.path[i][1] - py) >= self.lookahead:
                return self.path[i]
        return self.path[-1]

    def tick(self):
        self.elapsed = now(self) - self.start_time
        command = Twist()
        if self.map_values is None or self.pose is None:
            self.publish(command)
            return
        self.process_low_points()
        if self.goal_pose is None:
            self.state = 'waiting'
            self.publish(command)
            return
        # Select a safe stop point inside the task's blue stop zone.  Do not
        # simply stop at the published point if the cube blocks it/the path.
        if self.selected_goal is None or now(self) - self.last_goal_select > 2.0:
            if not self.choose_stop():
                self.state = 'error'
                self.publish(command)
                return
        if self.selected_goal is None:
            self.state = 'error'
            self.publish(command)
            return
        gx, gy, gyaw = self.selected_goal
        distance = math.hypot(gx - self.pose[0], gy - self.pose[1])
        yaw_error = wrap(gyaw - self.pose[2])
        zone_ok = True
        if self.goal_zone is not None:
            x0, x1, y0, y1 = self.goal_zone
            zone_ok = x0 <= self.pose[0] <= x1 and y0 <= self.pose[1] <= y1
        if distance <= self.xy_goal_tolerance and not self.arrived and zone_ok:
            if abs(yaw_error) <= self.yaw_goal_tolerance:
                self.state = 'arrived'
                self.arrived = True
                self.path = []
                self.arrived_pub.publish(Bool(data=True))
                self.publish(command)
                return
            # Position is inside the stop point/zone but heading is not settled.
            self.state = 'aligning'
            command.linear.x = 0.0
            command.angular.z = max(-self.max_angular,
                                    min(self.max_angular, 1.0 * math.copysign(1.0, yaw_error)))
            self.publish(command)
            return
        if self.arrived:
            self.state = 'arrived'
            self.publish(command)
            return
        live = self.scan_points_map()
        if self.low_points.size:
            live = (np.vstack((live, self.low_points)) if live.size
                    else self.low_points.copy())
        # Recovery: back up briefly if a low obstacle blocks the only exit.
        if now(self) < self.recovery_until:
            command.linear.x = -self.reverse_speed
            command.angular.z = 0.0
            self.publish(command)
            return
        # Track progress; reverse (allowed negative linear.x) after a stall.
        if (self.last_progress_pose is None or
                math.hypot(self.pose[0] - self.last_progress_pose[0],
                           self.pose[1] - self.last_progress_pose[1]) > 0.03):
            self.last_progress_pose = self.pose
            self.last_progress_time = now(self)
        elif now(self) - self.last_progress_time > 2.0:
            if not self.collides(-self.reverse_speed, 0.0, live):
                self.recovery_until = now(self) + 1.0
                self.last_progress_time = now(self)
            else:
                self.last_progress_time = now(self)
        if not self.path or now(self) - self.last_replan > 2.0:
            self.path = self.plan(self.pose, self.selected_goal)
            self.path_index = 0
            self.last_replan = now(self)
            if not self.path:
                if not self.choose_stop():
                    self.state = 'error'
                    self.publish(command)
                    return
                gx, gy, gyaw = self.selected_goal
                self.path = self.plan(self.pose, self.selected_goal)
                self.path_index = 0
                self.last_replan = now(self)
                if not self.path:
                    self.state = 'error'
                    self.publish(command)
                    return
        self.state = 'navigating'
        target = self.path_lookahead()
        if target is None:
            self.publish(command)
            return
        tx, ty = target
        heading = math.atan2(ty - self.pose[1], tx - self.pose[0])
        err = wrap(heading - self.pose[2])
        # Pure-pursuit steering with a stable turn-in-place deadband.
        if abs(err) > 0.45:
            command.linear.x = 0.0
            command.angular.z = math.copysign(1.0, err)
        else:
            command.linear.x = max(0.06, self.max_linear * (1.0 - 0.45 * abs(err) / 0.45))
            command.angular.z = max(-self.max_angular, min(self.max_angular, 1.35 * err))
        # Live 2D + low 3D safety: stop/turn if the cube/wall is in the
        # forward cone.  The A* already treats the same low points as blocked.
        if self.live_obstacle_ahead(live):
            command.linear.x = 0.0
            command.angular.z = math.copysign(1.0, err) if abs(err) > 0.10 else 1.0
        self.publish(command)

    def live_obstacle_ahead(self, live):
        if live.size == 0:
            return False
        x, y, yaw = self.pose
        dx = live[:, 0] - x
        dy = live[:, 1] - y
        distance = np.hypot(dx, dy)
        relative = np.arctan2(dy, dx) - yaw
        relative = (relative + np.pi) % (2.0 * np.pi) - np.pi
        close = (distance > 0.12) & (distance < 0.50) & (np.abs(relative) < 0.45)
        return bool(np.any(close))

    def collides(self, v, w, live):
        dt = 0.1
        x, y, yaw = self.pose
        for _ in range(15):
            yaw += w * dt
            x += v * math.cos(yaw) * dt
            y += v * math.sin(yaw) * dt
            col, row = self.world_to_cell(x, y)
            if not (0 <= col < self.map_width and 0 <= row < self.map_height):
                return True
            if self.map_values[row, col] != 0:
                return True
            if self.dist_field[row, col] < self.robot_radius + 0.03:
                return True
            if live.size:
                if np.min(np.hypot(live[:, 0] - x, live[:, 1] - y)) < self.robot_radius + 0.08:
                    return True
        return False

    def score(self, v, w, err, target, distance, live, desired):
        # Follow the path heading and stay close to the lateral path; penalize
        # leaving the corridor (the previous version rewarded pure speed).
        heading_score = 1.0 - abs(err)
        goal_score = 1.0 / (1.0 + distance)
        clearance = self.robot_radius + 0.05
        if self.dist_field is not None:
            col, row = self.world_to_cell(self.pose[0], self.pose[1])
            if 0 <= col < self.map_width and 0 <= row < self.map_height:
                clearance = min(clearance, float(self.dist_field[row, col]))
        cross = 0.0
        if self.path:
            pts = np.asarray(self.path, dtype=np.float64)
            cross = float(np.min(np.hypot(pts[:, 0] - self.pose[0],
                                          pts[:, 1] - self.pose[1])))
        direction_bonus = 0.04 if v >= 0.0 else 0.0
        return (1.4 * heading_score + 0.3 * goal_score + 0.2 * clearance +
                direction_bonus - 0.9 * min(1.5, cross) + 0.15 * v)

    def publish(self, command):
        self.cmd_pub.publish(command)
        pose = self.pose if self.pose is not None else None
        message = status('lidar', self.state, pose, command, self.elapsed, self.error)
        self.status_pub.publish(message)


def main():
    rclpy.init()
    node = LidarMission()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
