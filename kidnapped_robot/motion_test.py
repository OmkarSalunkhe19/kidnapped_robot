import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped
from std_msgs.msg import Bool, String
import time
import math

# Motion scenarios - robot drives then gets kidnapped
MOTION_SCENARIOS = [
    {
        'name': 'Straight_Drive',
        'goals': [{'x': 1.5, 'y': 0.0}],
        'kidnap': {'x': -1.5, 'y': 0.0},
        'runs': 20
    },
    {
        'name': 'Circular_Drive',
        'goals': [
            {'x': 1.0, 'y': 0.0},
            {'x': 0.0, 'y': 1.0},
            {'x': -1.0, 'y': 0.0},
        ],
        'kidnap': {'x': 1.5, 'y': 1.5},
        'runs': 20
    },
    {
        'name': 'Turn_Navigation',
        'goals': [
            {'x': 1.0, 'y': 0.0},
            {'x': 1.0, 'y': 1.0},
            {'x': -1.0, 'y': 1.0},
        ],
        'kidnap': {'x': -1.5, 'y': -1.5},
        'runs': 20
    },
]

class MotionTest(Node):
    def __init__(self):
        super().__init__('motion_test')

        # Publishers
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.kidnap_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.scenario_pub = self.create_publisher(String, '/current_scenario', 10)

        # Results
        self.all_results = []
        self.current_covariance = 0.0
        self.failure_covariance = 0.0

        # Subscribe to amcl pose
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)

        self.get_logger().info('Motion Test Node Started!')
        self.get_logger().info(f'Total scenarios: {len(MOTION_SCENARIOS)}')
        self.get_logger().info(f'Total runs: {sum(s["runs"] for s in MOTION_SCENARIOS)}')

        self.timer = self.create_timer(15.0, self.start_testing)

    def pose_callback(self, msg):
        cov_x = msg.pose.covariance[0]
        cov_y = msg.pose.covariance[7]
        self.current_covariance = math.sqrt(cov_x**2 + cov_y**2)

    def send_goal(self, x, y):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.orientation.w = 1.0
        self.goal_pub.publish(msg)
        self.get_logger().info(f'Goal sent: x={x} y={y}')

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

    def start_testing(self):
        self.timer.cancel()
        attempt = 0

        for scenario in MOTION_SCENARIOS:
            self.get_logger().info(f'=== Motion Scenario: {scenario["name"]} ===')

            # Publish scenario name
            scenario_msg = String()
            scenario_msg.data = scenario['name']
            self.scenario_pub.publish(scenario_msg)

            for run in range(scenario['runs']):
                attempt += 1
                self.get_logger().info(f'Run {run+1}/{scenario["runs"]}')

                # Send robot on path
                for goal in scenario['goals']:
                    self.send_goal(goal['x'], goal['y'])
                    time.sleep(5.0)  # Let robot move for 5 seconds

                # Kidnap robot mid-navigation!
                self.get_logger().info('KIDNAPPING ROBOT!')
                start = time.time()
                self.kidnap_robot(scenario['kidnap']['x'], scenario['kidnap']['y'])

                # Wait for recovery
                time.sleep(5.0)
                recovery_time = time.time() - start
                cov_after = self.current_covariance

                status = 'SUCCESS' if cov_after < 0.5 else 'FAILED'

                result = {
                    'scenario': scenario['name'],
                    'attempt': attempt,
                    'run': run + 1,
                    'kidnap_x': scenario['kidnap']['x'],
                    'kidnap_y': scenario['kidnap']['y'],
                    'status': status,
                    'recovery_time': round(recovery_time, 3),
                    'cov_after': round(cov_after, 4),
                }

                self.all_results.append(result)
                self.get_logger().info(
                    f'{status} | Time:{recovery_time:.3f}s | CovAfter:{cov_after:.4f}')

                # Reset robot to start
                self.kidnap_robot(0.0, 0.0)
                time.sleep(3.0)

        self.get_logger().info('Motion testing complete!')
        self.get_logger().info(f'Total results: {len(self.all_results)}')
        # Save to CSV
        import csv
        with open('/root/motion_results.csv', 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow(['Scenario','Attempt','Run','Kidnap_X','Kidnap_Y',
                           'Status','Recovery_Time_s','Cov_After'])
            for r in self.all_results:
                writer.writerow([r['scenario'], r['attempt'], r['run'],
                               r['kidnap_x'], r['kidnap_y'], r['status'],
                               r['recovery_time'], r['cov_after']])
        self.get_logger().info('Saved to /root/motion_results.csv!')

def main(args=None):
    rclpy.init(args=args)
    node = MotionTest()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
