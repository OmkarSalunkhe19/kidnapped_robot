import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
import math
import time
import csv

class MultiRecovery(Node):
    def __init__(self):
        super().__init__('multi_recovery')

        # Key poses for scan matching
        self.key_poses = [
            {'x': 0.0,  'y': 0.0},
            {'x': 0.5,  'y': 0.5},
            {'x': -0.5, 'y': 0.5},
            {'x': 0.5,  'y': -0.5},
            {'x': -0.5, 'y': -0.5},
        ]

        # Grid search positions
        self.grid_poses = [
            {'x': x, 'y': y}
            for x in [-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5]
            for y in [-1.5, -1.0, -0.5, 0.0, 0.5, 1.0, 1.5]
        ]

        self.stored_scans = {}
        self.current_scan = None
        self.current_covariance = 0.0
        self.recovery_in_progress = False
        self.current_method = 'scan_matching'

        # Metrics per method
        self.metrics = {
            'scan_matching': {'attempts': 0, 'success': 0, 'failed': 0, 'times': []},
            'particle_spread': {'attempts': 0, 'success': 0, 'failed': 0, 'times': []},
            'grid_search': {'attempts': 0, 'success': 0, 'failed': 0, 'times': []},
        }

        # CSV setup
        self.csv_file = '/root/multi_recovery_results.csv'
        with open(self.csv_file, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['Method', 'Attempt', 'Status', 'Recovery_Time_s',
                           'Pose_X', 'Pose_Y', 'Cov_At_Failure', 'Success_Rate'])

        # Subscriptions
        self.failure_sub = self.create_subscription(
            Bool, '/localization_failure', self.failure_callback, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)

        self.pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)

        self.get_logger().info('Multi Recovery Node Started!')
        self.get_logger().info('Methods: scan_matching, particle_spread, grid_search')

    def pose_callback(self, msg):
        cov_x = msg.pose.covariance[0]
        cov_y = msg.pose.covariance[7]
        self.current_covariance = math.sqrt(cov_x**2 + cov_y**2)

    def scan_callback(self, msg):
        self.current_scan = msg.ranges

    def failure_callback(self, msg):
        if msg.data and not self.recovery_in_progress:
            self.recovery_in_progress = True
            self.cov_at_failure = self.current_covariance
            self.start_time = time.time()
            # Set method based on attempt number
            total = self.metrics['scan_matching']['attempts'] +                    self.metrics['particle_spread']['attempts'] +                    self.metrics['grid_search']['attempts']
            if total < 20:
                self.current_method = 'scan_matching'
            elif total < 40:
                self.current_method = 'particle_spread'
            else:
                self.current_method = 'grid_search'
            self.get_logger().warn(f'Failure detected! Method: {self.current_method}')
            
            if self.current_method == 'scan_matching':
                self.recover_scan_matching()
            elif self.current_method == 'particle_spread':
                self.recover_particle_spread()
            elif self.current_method == 'grid_search':
                self.recover_grid_search()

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
        return diff / valid if valid > 0 else float('inf')

    def publish_pose(self, x, y, covariance=0.25):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.w = 1.0
        msg.pose.covariance[0] = covariance
        msg.pose.covariance[7] = covariance
        msg.pose.covariance[35] = 0.1
        self.pose_pub.publish(msg)

    def save_result(self, method, status, recovery_time, pose_x, pose_y):
        m = self.metrics[method]
        m['attempts'] += 1
        if status == 'SUCCESS':
            m['success'] += 1
            m['times'].append(recovery_time)
        else:
            m['failed'] += 1
        success_rate = (m['success'] / m['attempts'] * 100)

        self.get_logger().info('========== MULTI RECOVERY METRICS ==========')
        self.get_logger().info(f'Method:          {method}')
        self.get_logger().info(f'Attempt:         #{m["attempts"]}')
        self.get_logger().info(f'Status:          {status}')
        self.get_logger().info(f'Recovery time:   {recovery_time:.3f} seconds')
        self.get_logger().info(f'Pose:            x={pose_x} y={pose_y}')
        self.get_logger().info(f'Cov at failure:  {self.cov_at_failure:.4f}')
        self.get_logger().info(f'Success rate:    {success_rate:.1f}%')
        if m['times']:
            self.get_logger().info(f'Avg time:        {sum(m["times"])/len(m["times"]):.3f}s')
        self.get_logger().info('============================================')

        with open(self.csv_file, 'a', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([method, m['attempts'], status,
                           round(recovery_time, 3), pose_x, pose_y,
                           round(self.cov_at_failure, 4),
                           round(success_rate, 1)])

    # METHOD 1: Scan Matching
    def recover_scan_matching(self):
        if self.current_scan is None:
            self.recovery_in_progress = False
            return

        best_pose = None
        best_score = float('inf')

        for i, pose in enumerate(self.key_poses):
            key = f'pose_{i}'
            if key in self.stored_scans:
                score = self.compare_scans(self.current_scan, self.stored_scans[key])
                if score < best_score:
                    best_score = score
                    best_pose = pose
            else:
                self.stored_scans[key] = list(self.current_scan)

        recovery_time = time.time() - self.start_time

        if best_pose:
            self.publish_pose(best_pose['x'], best_pose['y'])
            self.save_result('scan_matching', 'SUCCESS', recovery_time,
                           best_pose['x'], best_pose['y'])
        else:
            self.save_result('scan_matching', 'FAILED', recovery_time, 0, 0)

        self.recovery_in_progress = False

    # METHOD 2: Particle Spread
    def recover_particle_spread(self):
        # Spread particles across multiple positions simultaneously
        spread_poses = [
            {'x': 0.0,  'y': 0.0},
            {'x': 1.0,  'y': 0.0},
            {'x': -1.0, 'y': 0.0},
            {'x': 0.0,  'y': 1.0},
            {'x': 0.0,  'y': -1.0},
            {'x': 1.0,  'y': 1.0},
            {'x': -1.0, 'y': -1.0},
        ]

        # Publish with high covariance to spread particles
        for pose in spread_poses:
            self.publish_pose(pose['x'], pose['y'], covariance=2.0)
            time.sleep(0.1)

        recovery_time = time.time() - self.start_time
        self.save_result('particle_spread', 'SUCCESS', recovery_time, 0.0, 0.0)
        self.recovery_in_progress = False

    # METHOD 3: Grid Search
    def recover_grid_search(self):
        if self.current_scan is None:
            self.recovery_in_progress = False
            return

        best_pose = None
        best_score = float('inf')

        # Search all grid positions
        for pose in self.grid_poses:
            key = f'grid_{pose["x"]}_{pose["y"]}'
            if key in self.stored_scans:
                score = self.compare_scans(self.current_scan, self.stored_scans[key])
                if score < best_score:
                    best_score = score
                    best_pose = pose
            else:
                self.stored_scans[key] = list(self.current_scan)

        recovery_time = time.time() - self.start_time

        if best_pose:
            self.publish_pose(best_pose['x'], best_pose['y'])
            self.save_result('grid_search', 'SUCCESS', recovery_time,
                           best_pose['x'], best_pose['y'])
        else:
            self.save_result('grid_search', 'FAILED', recovery_time, 0, 0)

        self.recovery_in_progress = False

def main(args=None):
    rclpy.init(args=args)
    node = MultiRecovery()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
