"""Read-only PCD saver for /exam/map_cloud (no driving, no 2D map writes).

Trigger:
  ros2 run rc2027_exam save_map_cloud --ros-args -p output:=/path/to/maze.pcd
  # after a 3D mapper has published /exam/map_cloud:
  ros2 service call /exam/save_map_cloud std_srvs/srv/Trigger

The node only subscribes to /exam/map_cloud and writes the requested .pcd; it
never opens maze.yaml or maze.pgm and never publishes cmd_vel.
"""
from pathlib import Path

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Trigger

from .ros_contract import LATCHED, MAP_CLOUD


class SaveMapCloud(Node):
    def __init__(self):
        super().__init__('save_map_cloud')
        self.declare_parameter('output', '')
        self.output = str(self.get_parameter('output').value)
        self.cloud = None
        self.create_subscription(PointCloud2, MAP_CLOUD, self.on_cloud, LATCHED)
        self.create_service(Trigger, '/exam/save_map_cloud', self.on_save)
        self.get_logger().info(
            f'save map cloud node: trigger with ros2 service call /exam/save_map_cloud '
            f'std_srvs/srv/Trigger; output={self.output or "(parameter output empty)"}')

    def on_cloud(self, message):
        self.cloud = message

    def on_save(self, request, response):
        if self.cloud is None:
            response.success = False
            response.message = 'no /exam/map_cloud received yet'
            return response
        if not self.output:
            response.success = False
            response.message = 'output parameter is empty'
            return response
        try:
            path = Path(self.output).expanduser()
            path.parent.mkdir(parents=True, exist_ok=True)
            points = self.extract_points(self.cloud)
            self.write_pcd(path, points)
            response.success = True
            response.message = f'wrote {len(points)} points to {path}'
            self.get_logger().info(response.message)
        except Exception as exc:
            response.success = False
            response.message = f'failed: {exc}'
            self.get_logger().error(response.message)
        return response

    def extract_points(self, message):
        # Generic PointCloud2 reader: use x/y/z field offsets and the message
        # point_step; no external point-cloud helper is required.
        names = {field.name: field for field in message.fields}
        if not {'x', 'y', 'z'} <= set(names):
            raise ValueError('cloud lacks x/y/z fields')
        out = []
        for field, axis in ((names['x'], 0), (names['y'], 1), (names['z'], 2)):
            if field.datatype != 7 or field.count != 1:  # FLOAT32
                raise ValueError('only float32 x/y/z are supported')
            out.append(field.offset)
        offsets = out
        step = int(message.point_step)
        raw = np.frombuffer(message.data, dtype=np.uint8)
        count = int(message.width) * int(message.height)
        if count <= 0 or step < 12:
            raise ValueError('cloud has no points')
        if raw.size < count * step:
            raise ValueError('cloud data is shorter than width*height*point_step')
        arr = raw[:count * step].reshape(count, step)
        xyz = np.column_stack([
            arr[:, offsets[0]:offsets[0] + 4].copy().view('<f4').reshape(-1),
            arr[:, offsets[1]:offsets[1] + 4].copy().view('<f4').reshape(-1),
            arr[:, offsets[2]:offsets[2] + 4].copy().view('<f4').reshape(-1),
        ])
        finite = np.isfinite(xyz).all(axis=1)
        return xyz[finite]

    @staticmethod
    def write_pcd(path, points):
        with open(path, 'w', encoding='ascii') as handle:
            handle.write('# generated from /exam/map_cloud by save_map_cloud\n')
            handle.write('VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n')
            handle.write(f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n')
            handle.write(f'POINTS {len(points)}\nDATA ascii\n')
            for x, y, z in points:
                handle.write(f'{float(x):.6f} {float(y):.6f} {float(z):.6f}\n')


def main():
    rclpy.init()
    node = SaveMapCloud()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
