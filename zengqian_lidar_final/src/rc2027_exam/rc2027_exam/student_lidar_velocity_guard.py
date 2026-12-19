"""Single velocity publisher and dead-man watchdog for the lidar mission.

The mission node only publishes intent on /exam/nav/cmd_vel.  This node clamps
the command to the task limits and is the only publisher of
/exam/drive_controller/cmd_vel_unstamped.  If no intent arrives within
watchdog_timeout seconds (default 2.0 s), it publishes zero.
"""
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from .ros_contract import CMD


class LidarVelocityGuard(Node):
    def __init__(self):
        super().__init__('student_lidar_velocity_guard')
        self.declare_parameter('watchdog_timeout', 2.0)
        self.declare_parameter('max_linear', 0.36)
        self.declare_parameter('max_angular', 1.2)
        self.watchdog_timeout = max(0.1, float(self.get_parameter('watchdog_timeout').value))
        self.max_linear = min(1.0, float(self.get_parameter('max_linear').value))
        self.max_angular = min(2.0, float(self.get_parameter('max_angular').value))
        self.last_command = None
        self.last_stamp = 0.0
        self.tripped = False
        self.input_pub = self.create_subscription(Twist, '/exam/nav/cmd_vel', self.on_cmd, 10)
        self.output_pub = self.create_publisher(Twist, CMD, 10)
        self.create_timer(0.05, self.tick)
        self.get_logger().info(
            f'velocity guard single publisher of {CMD}, watchdog={self.watchdog_timeout:.1f}s')

    def on_cmd(self, message):
        self.last_command = message
        self.last_stamp = self.get_clock().now().nanoseconds * 1e-9
        self.tripped = False

    def tick(self):
        now_s = self.get_clock().now().nanoseconds * 1e-9
        command = Twist()
        if self.last_command is None or now_s - self.last_stamp > self.watchdog_timeout:
            if self.last_command is not None and not self.tripped:
                self.get_logger().warn(
                    f'command stream timeout > {self.watchdog_timeout:.1f}s: locking zero')
                self.tripped = True
        else:
            command.linear.x = max(-0.6, min(self.max_linear, float(self.last_command.linear.x)))
            command.angular.z = max(-2.0, min(self.max_angular,
                                              float(self.last_command.angular.z)))
        self.output_pub.publish(command)


def main():
    rclpy.init()
    node = LidarVelocityGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
