import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
import math
import time
import csv

class RecoveryNode(Node):
    def __init__(self):
        super().__init__('recovery_node')

        self.key_poses = [
            {'x': 0.0,  'y': 0.0,  'yaw': 0.0},
            {'x': 0.5,  'y': 0.5,  'yaw': 0.0},
            {'x': -0.5, 'y': 0.5,  'yaw': 0.0},
            {'x': 0.5,  'y': -0.5, 'yaw': 0.0},
            {'x': -0.5, 'y': -0.5, 'yaw': 0.0},
        ]

        self.attempt_number = 0
        self.successful_recoveries = 0
        self.failed_recoveries = 0
        self.recovery_times = []
        self.stored_scans = {}
        self.current_scan = None
        self.recovery_in_progress = False
        self.current_pose_x = 0.0
        self.current_pose_y = 0.0
        self.current_covariance = 0.0
        self.current_scenario = 'Unknown'
        self.scenario_map = {
            range(1, 21):   'Straight_Path',
            range(21, 41):  'Circular_Path',
            range(41, 61):  'Turn_Navigation',
            range(61, 81):  'Static_Kidnapping',
            range(81, 101): 'Motion_Kidnapping',
            range(101, 121):'Extreme_X',
            range(121, 141):'Extreme_XY',
        }

        # CSV file setup
        self.csv_file = '/root/recovery_results.csv'
        with open(self.csv_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['Scenario', 'Attempt', 'Status', 'Recovery_Time_s',
                           'Best_Pose_X', 'Best_Pose_Y', 'Pose_Error_m',
                           'Best_Score', 'Cov_At_Failure', 'Success_Rate'])

        # Subscriptions
        self.failure_sub = self.create_subscription(
            Bool, '/localization_failure', self.failure_callback, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)
        self.scenario_sub = self.create_subscription(
            String, '/current_scenario', self.scenario_callback, 10)

        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

        self.get_logger().info('Recovery Node Started!')
        self.get_logger().info('Metrics tracking enabled!')
        self.get_logger().info(f'CSV saving to: {self.csv_file}')

    def scenario_callback(self, msg):
        self.current_scenario = msg.data
        self.get_logger().info(f'Scenario: {self.current_scenario}')

    def pose_callback(self, msg):
        self.current_pose_x = msg.pose.pose.position.x
        self.current_pose_y = msg.pose.pose.position.y
        cov_x = msg.pose.covariance[0]
        cov_y = msg.pose.covariance[7]
        self.current_covariance = math.sqrt(cov_x**2 + cov_y**2)

    def scan_callback(self, msg):
        self.current_scan = msg.ranges

    def failure_callback(self, msg):
        if msg.data and not self.recovery_in_progress:
            self.attempt_number += 1
            # Set scenario based on attempt number
            for r, name in self.scenario_map.items():
                if self.attempt_number in r:
                    self.current_scenario = name
                    break
            self.get_logger().warn(f'--- ATTEMPT #{self.attempt_number} ---')
            self.get_logger().warn('Failure detected! Starting recovery...')
            self.recovery_in_progress = True
            self.cov_at_failure = self.current_covariance
            self.start_time = time.time()
            self.recover()

    def compare_scans(self, scan1, scan2):
        if scan1 is None or scan2 is None:
            return float('inf')
        min_len = min(len(scan1), len(scan2))
        diff = 0.0
        valid = 0
        for i in range(min_len):
            v1 = scan1[i]
            v2 = scan2[i]
            if math.isfinite(v1) and math.isfinite(v2):
                diff += abs(v1 - v2)
                valid += 1
        if valid == 0:
            return float('inf')
        return diff / valid

    def recover(self):
        if self.current_scan is None:
            self.get_logger().warn('No scan available!')
            self.recovery_in_progress = False
            return

        best_pose = None
        best_score = float('inf')

        for i, pose in enumerate(self.key_poses):
            key = f'pose_{i}'
            if key in self.stored_scans:
                score = self.compare_scans(self.current_scan, self.stored_scans[key])
                self.get_logger().info(f'Pose {i} score: {score:.4f}')
                if score < best_score:
                    best_score = score
                    best_pose = pose
            else:
                self.stored_scans[key] = list(self.current_scan)
                self.get_logger().info(f'Stored scan for pose {i}')

        if best_pose:
            recovery_time = time.time() - self.start_time
            self.recovery_times.append(recovery_time)
            self.successful_recoveries += 1
            pose_error = math.sqrt(
                (self.current_pose_x - best_pose['x'])**2 +
                (self.current_pose_y - best_pose['y'])**2)
            success_rate = (self.successful_recoveries / self.attempt_number) * 100
            avg_time = sum(self.recovery_times) / len(self.recovery_times)

            self.get_logger().info('========== RECOVERY METRICS ==========')
            self.get_logger().info(f'Scenario:        {self.current_scenario}')
            self.get_logger().info(f'Attempt:         #{self.attempt_number}')
            self.get_logger().info(f'Status:          SUCCESS')
            self.get_logger().info(f'Recovery time:   {recovery_time:.3f} seconds')
            self.get_logger().info(f'Best match pose: x={best_pose["x"]} y={best_pose["y"]}')
            self.get_logger().info(f'Pose error:      {pose_error:.4f} meters')
            self.get_logger().info(f'Cov at failure:  {self.cov_at_failure:.4f}')
            self.get_logger().info(f'Best score:      {best_score:.4f}')
            self.get_logger().info(f'Total success:   {self.successful_recoveries}')
            self.get_logger().info(f'Total failed:    {self.failed_recoveries}')
            self.get_logger().info(f'Success rate:    {success_rate:.1f}%')
            self.get_logger().info(f'Avg rec. time:   {avg_time:.3f} seconds')
            self.get_logger().info('======================================')

            # Save to CSV
            with open(self.csv_file, 'a', newline='') as f:
                writer = csv.writer(f)
                writer.writerow([self.current_scenario, self.attempt_number,
                               'SUCCESS', round(recovery_time, 3),
                               best_pose['x'], best_pose['y'],
                               round(pose_error, 4), round(best_score, 4),
                               round(self.cov_at_failure, 4),
                               round(success_rate, 1)])

            self.reinitialize_pose(best_pose)
        else:
            self.failed_recoveries += 1
            success_rate = (self.successful_recoveries / self.attempt_number) * 100
            self.get_logger().warn('========== RECOVERY METRICS ==========')
            self.get_logger().warn(f'Scenario:        {self.current_scenario}')
            self.get_logger().warn(f'Attempt:         #{self.attempt_number}')
            self.get_logger().warn(f'Status:          FAILED')
            self.get_logger().warn(f'Total success:   {self.successful_recoveries}')
            self.get_logger().warn(f'Total failed:    {self.failed_recoveries}')
            self.get_logger().warn('======================================')

            # Save failed to CSV
            with open(self.csv_file, 'a', newline='') as f:
                writer = csv.writer(f)
                writer.writerow([self.current_scenario, self.attempt_number,
                               'FAILED', '-', '-', '-', '-', '-',
                               round(self.cov_at_failure, 4), round(success_rate, 1)])

        self.recovery_in_progress = False

    def reinitialize_pose(self, pose):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = pose['x']
        msg.pose.pose.position.y = pose['y']
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.1
        self.pose_pub.publish(msg)
        self.get_logger().info('Recovery pose published!')

def main(args=None):
    rclpy.init(args=args)
    node = RecoveryNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
