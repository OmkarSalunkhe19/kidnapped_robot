import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String, Float32
import math
import time
import csv
import random

NOISE_LEVELS = [
    {'name': 'Low_Noise',    'sigma': 0.01, 'runs': 20},
    {'name': 'Medium_Noise', 'sigma': 0.05, 'runs': 20},
    {'name': 'High_Noise',   'sigma': 0.10, 'runs': 20},
]

KIDNAP_POSITIONS = [
    {'x': 1.5,  'y': 0.0},
    {'x': -1.5, 'y': 1.5},
    {'x': 1.5,  'y': -1.5},
    {'x': -1.5, 'y': -1.5},
    {'x': 0.0,  'y': 2.0},
]

class NoiseTest(Node):
    def __init__(self):
        super().__init__('noise_test')

        self.kidnap_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.noise_pub = self.create_publisher(
            Float32, '/noise_level', 10)
        self.scenario_pub = self.create_publisher(
            String, '/current_scenario', 10)

        self.current_covariance = 0.0
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)

        # CSV setup
        self.csv_file = '/root/noise_results.csv'
        with open(self.csv_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['Noise_Level', 'Sigma', 'Run', 'Kidnap_X',
                           'Kidnap_Y', 'Status', 'Recovery_Time_s', 'Cov_At_Failure'])

        self.all_results = []
        self.get_logger().info('Noise Test Node Started!')
        self.get_logger().info(f'Total runs: {sum(n["runs"] for n in NOISE_LEVELS)}')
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

    def set_noise(self, sigma):
        msg = Float32()
        msg.data = sigma
        self.noise_pub.publish(msg)

    def start_testing(self):
        self.timer.cancel()
        attempt = 0

        for noise in NOISE_LEVELS:
            self.get_logger().info(f'=== Noise Level: {noise["name"]} (sigma={noise["sigma"]}) ===')
            
            # Set noise level
            self.set_noise(noise['sigma'])
            
            # Publish scenario
            scenario_msg = String()
            scenario_msg.data = noise['name']
            self.scenario_pub.publish(scenario_msg)
            time.sleep(3.0)

            for run in range(noise['runs']):
                attempt += 1
                pos = KIDNAP_POSITIONS[run % len(KIDNAP_POSITIONS)]
                cov_before = self.current_covariance

                self.get_logger().info(
                    f'Run {run+1}/{noise["runs"]} | Kidnap: x={pos["x"]} y={pos["y"]}')

                # Kidnap robot
                start = time.time()
                self.kidnap_robot(pos['x'], pos['y'])
                for _ in range(50):
                    rclpy.spin_once(self, timeout_sec=0.1)
                recovery_time = time.time() - start
                cov_after = self.current_covariance
                status = 'SUCCESS' if cov_after < 0.5 else 'FAILED'

                result = {
                    'noise_level': noise['name'],
                    'sigma': noise['sigma'],
                    'run': run + 1,
                    'kidnap_x': pos['x'],
                    'kidnap_y': pos['y'],
                    'status': status,
                    'recovery_time': round(recovery_time, 3),
                    'cov_at_failure': round(cov_before, 4),
                }
                self.all_results.append(result)

                self.get_logger().info(
                    f'{status} | Time:{recovery_time:.3f}s | Cov:{cov_after:.4f}')

                # Save to CSV
                with open(self.csv_file, 'a', newline='') as f:
                    writer = csv.writer(f)
                    writer.writerow([noise['name'], noise['sigma'], run+1,
                                   pos['x'], pos['y'], status,
                                   recovery_time, cov_before])

                # Reset robot
                self.kidnap_robot(0.0, 0.0)
                for _ in range(30):
                    rclpy.spin_once(self, timeout_sec=0.1)

        self.get_logger().info('Noise testing complete!')
        self.get_logger().info(f'Total results: {len(self.all_results)}')
        self.get_logger().info('Saved to /root/noise_results.csv!')

def main(args=None):
    rclpy.init(args=args)
    node = NoiseTest()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
