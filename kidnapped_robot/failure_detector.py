import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool
import math

class FailureDetector(Node):
    def __init__(self):
        super().__init__('failure_detector')

        # Subscribe to AMCL pose to monitor covariance
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped,
            '/amcl_pose',
            self.pose_callback,
            10)

        # Publisher to announce localization failure
        self.failure_pub = self.create_publisher(Bool, '/localization_failure', 10)

        # Threshold - if covariance exceeds this, robot is lost
        self.covariance_threshold = 0.5

        # Metrics tracking
        self.total_checks = 0
        self.total_failures = 0
        self.covariance_history = []

        self.get_logger().info('Failure Detector Node Started!')
        self.get_logger().info(f'Covariance threshold: {self.covariance_threshold}')

    def pose_callback(self, msg):
        # Get covariance values (x and y position uncertainty)
        cov_x = msg.pose.covariance[0]
        cov_y = msg.pose.covariance[7]
        total_cov = math.sqrt(cov_x**2 + cov_y**2)

        # Track metrics
        self.total_checks += 1
        self.covariance_history.append(total_cov)

        # Keep only last 100 readings
        if len(self.covariance_history) > 100:
            self.covariance_history.pop(0)

        avg_cov = sum(self.covariance_history) / len(self.covariance_history)
        max_cov = max(self.covariance_history)

        self.get_logger().info(
            f'Covariance: x={cov_x:.4f} y={cov_y:.4f} '
            f'total={total_cov:.4f} avg={avg_cov:.4f} max={max_cov:.4f}')

        # Check if robot is lost
        failure_msg = Bool()
        if total_cov > self.covariance_threshold:
            failure_msg.data = True
            self.total_failures += 1
            self.get_logger().warn('========== FAILURE DETECTED ==========')
            self.get_logger().warn(f'Covariance:       {total_cov:.4f}')
            self.get_logger().warn(f'Threshold:        {self.covariance_threshold}')
            self.get_logger().warn(f'Total checks:     {self.total_checks}')
            self.get_logger().warn(f'Total failures:   {self.total_failures}')
            self.get_logger().warn('======================================')
        else:
            failure_msg.data = False
            self.get_logger().info('Localization OK')

        self.failure_pub.publish(failure_msg)

def main(args=None):
    rclpy.init(args=args)
    node = FailureDetector()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
