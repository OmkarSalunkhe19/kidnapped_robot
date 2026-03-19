import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool, String
import time
import math

METHODS = ['scan_matching', 'particle_spread', 'grid_search']
RUNS_PER_METHOD = 20
KIDNAP_POSITIONS = [
    {'x': 1.5, 'y': 0.0},
    {'x': -1.5, 'y': 1.5},
    {'x': 1.5, 'y': -1.5},
    {'x': -1.5, 'y': -1.5},
    {'x': 0.0, 'y': 2.0},
]

class MultiTest(Node):
    def __init__(self):
        super().__init__('multi_test')

        self.kidnap_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.method_pub = self.create_publisher(
            String, '/recovery_method', 10)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)

        self.current_covariance = 0.0

        self.get_logger().info('Multi Method Test Started!')
        self.get_logger().info(f'Methods: {METHODS}')
        self.get_logger().info(f'Runs per method: {RUNS_PER_METHOD}')
        self.get_logger().info(f'Total runs: {len(METHODS) * RUNS_PER_METHOD}')

        self.timer = self.create_timer(15.0, self.start_testing)

    def pose_callback(self, msg):
        cov_x = msg.pose.covariance[0]
        cov_y = msg.pose.covariance[7]
        self.current_covariance = math.sqrt(cov_x**2 + cov_y**2)

    def kidnap_robot(self, x, y):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = 1.0
        msg.pose.covariance[7] = 1.0
        msg.pose.covariance[35] = 1.0
        self.kidnap_pub.publish(msg)

    def set_method(self, method):
        msg = String()
        msg.data = method
        self.method_pub.publish(msg)
        self.get_logger().info(f'Method set to: {method}')

    def start_testing(self):
        self.timer.cancel()

        for method in METHODS:
            self.get_logger().info(f'\n=== Testing Method: {method} ===')
            self.set_method(method)
            time.sleep(3.0)

            for run in range(RUNS_PER_METHOD):
                # Pick kidnap position
                pos = KIDNAP_POSITIONS[run % len(KIDNAP_POSITIONS)]
                self.get_logger().info(f'Run {run+1}/{RUNS_PER_METHOD} | Kidnap: x={pos["x"]} y={pos["y"]}')

                # Kidnap robot
                self.kidnap_robot(pos['x'], pos['y'])
                time.sleep(5.0)

                # Reset
                self.kidnap_robot(0.0, 0.0)
                time.sleep(3.0)

        self.get_logger().info('Multi method testing complete!')

def main(args=None):
    rclpy.init(args=args)
    node = MultiTest()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
