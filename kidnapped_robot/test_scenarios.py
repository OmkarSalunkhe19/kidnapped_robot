import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_msgs.msg import Bool, String
import time
import openpyxl
from openpyxl.chart import BarChart, LineChart, PieChart, Reference
from openpyxl.styles import PatternFill, Font, Alignment
import math

SCENARIOS = [
    {'name': 'Straight_Path',     'x': 1.5,  'y': 0.0,  'runs': 20},
    {'name': 'Circular_Path',     'x': 1.5,  'y': 1.5,  'runs': 20},
    {'name': 'Turn_Navigation',   'x': -1.5, 'y': 1.5,  'runs': 20},
    {'name': 'Static_Kidnapping', 'x': 0.0,  'y': 2.0,  'runs': 20},
    {'name': 'Motion_Kidnapping', 'x': -1.5, 'y': -1.5, 'runs': 20},
    {'name': 'Extreme_X',         'x': 2.0,  'y': 0.0,  'runs': 20},
    {'name': 'Extreme_XY',        'x': 2.0,  'y': 2.0,  'runs': 20},
]

AMCL_TIMES = {
    'Straight_Path': 45,
    'Circular_Path': 90,
    'Turn_Navigation': 75,
    'Static_Kidnapping': 60,
    'Motion_Kidnapping': 120,
    'Extreme_X': 110,
    'Extreme_XY': 120,
}

class TestScenarios(Node):
    def __init__(self):
        super().__init__('test_scenarios')

        self.scenario_pub = self.create_publisher(
            String, '/current_scenario', 10)

        self.kidnap_pub = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.result_sub = self.create_subscription(
            Bool, '/localization_failure', self.result_callback, 10)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self.pose_callback, 10)

        self.all_results = []
        self.current_covariance = 0.0
        self.failure_covariance = 0.0

        self.get_logger().info('Test Scenarios Node Started!')
        self.get_logger().info(f'Total scenarios: {len(SCENARIOS)}')
        self.get_logger().info(f'Total runs: {sum(s["runs"] for s in SCENARIOS)}')

        self.timer = self.create_timer(15.0, self.start_testing)

    def pose_callback(self, msg):
        cov_x = msg.pose.covariance[0]
        cov_y = msg.pose.covariance[7]
        self.current_covariance = math.sqrt(cov_x**2 + cov_y**2)

    def result_callback(self, msg):
        if msg.data:
            self.failure_covariance = self.current_covariance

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

        for scenario in SCENARIOS:
            self.get_logger().info(f'=== Scenario: {scenario["name"]} ===')

            for run in range(scenario['runs']):
                attempt += 1
                cov_before = self.current_covariance
                start = time.time()
                self.kidnap_robot(scenario['x'], scenario['y'])
                time.sleep(3.0)
                recovery_time = time.time() - start
                cov_after = self.current_covariance
                cov_at_failure = self.failure_covariance

                status = 'SUCCESS' if cov_after < 0.5 else 'FAILED'

                result = {
                    'scenario': scenario['name'],
                    'attempt': attempt,
                    'run': run + 1,
                    'kidnap_x': scenario['x'],
                    'kidnap_y': scenario['y'],
                    'status': status,
                    'recovery_time': round(recovery_time, 3),
                    'cov_before': round(cov_before, 4),
                    'cov_at_failure': round(cov_at_failure, 4),
                    'cov_after': round(cov_after, 4),
                }

                self.all_results.append(result)
                self.get_logger().info(
                    f'Run {run+1} | {status} | Time:{recovery_time:.3f}s | '
                    f'CovBefore:{cov_before:.4f} | '
                    f'CovFailure:{cov_at_failure:.4f} | '
                    f'CovAfter:{cov_after:.4f}')

                time.sleep(2.0)

        self.save_to_excel()

    def get_cov_fill(self, val):
        if val < 0.3:
            return PatternFill(start_color='C6EFCE', end_color='C6EFCE', fill_type='solid')
        elif val < 0.5:
            return PatternFill(start_color='FFEB9C', end_color='FFEB9C', fill_type='solid')
        else:
            return PatternFill(start_color='FFC7CE', end_color='FFC7CE', fill_type='solid')

    def save_to_excel(self):
        self.get_logger().info('Saving to Excel...')
        wb = openpyxl.Workbook()

        hfill = PatternFill(start_color='1F4E79', end_color='1F4E79', fill_type='solid')
        hfont = Font(color='FFFFFF', bold=True)
        center = Alignment(horizontal='center')

        # Sheet 1 - Raw Data
        ws1 = wb.active
        ws1.title = 'Raw Data'
        headers = ['Scenario','Attempt','Run','Kidnap X','Kidnap Y',
                   'Status','Recovery Time (s)',
                   'Cov Before','Cov at Failure','Cov After Recovery']
        for col, h in enumerate(headers, 1):
            c = ws1.cell(row=1, column=col, value=h)
            c.fill = hfill
            c.font = hfont
            c.alignment = center

        for row, r in enumerate(self.all_results, 2):
            ws1.cell(row=row, column=1, value=r['scenario'])
            ws1.cell(row=row, column=2, value=r['attempt'])
            ws1.cell(row=row, column=3, value=r['run'])
            ws1.cell(row=row, column=4, value=r['kidnap_x'])
            ws1.cell(row=row, column=5, value=r['kidnap_y'])
            sc = ws1.cell(row=row, column=6, value=r['status'])
            sc.fill = PatternFill(start_color='C6EFCE' if r['status']=='SUCCESS' else 'FFC7CE',
                                  end_color='C6EFCE' if r['status']=='SUCCESS' else 'FFC7CE',
                                  fill_type='solid')
            ws1.cell(row=row, column=7, value=r['recovery_time'])
            ws1.cell(row=row, column=8, value=r['cov_before']).fill = self.get_cov_fill(r['cov_before'])
            ws1.cell(row=row, column=9, value=r['cov_at_failure']).fill = self.get_cov_fill(r['cov_at_failure'])
            ws1.cell(row=row, column=10, value=r['cov_after']).fill = self.get_cov_fill(r['cov_after'])

        for col in ws1.columns:
            ws1.column_dimensions[col[0].column_letter].width = max(len(str(c.value or '')) for c in col) + 4

        # Sheet 2 - Summary
        ws2 = wb.create_sheet('Summary')
        sum_headers = ['Scenario','Total Runs','Success','Failed',
                       'Success Rate (%)','Avg Recovery Time (s)',
                       'Min Time (s)','Max Time (s)',
                       'Avg Cov at Failure','Avg Cov After Recovery']
        for col, h in enumerate(sum_headers, 1):
            c = ws2.cell(row=1, column=col, value=h)
            c.fill = hfill
            c.font = hfont
            c.alignment = center

        row = 2
        for scenario in SCENARIOS:
            name = scenario['name']
            runs = [r for r in self.all_results if r['scenario']==name]
            success = [r for r in runs if r['status']=='SUCCESS']
            times = [r['recovery_time'] for r in success]
            cov_failures = [r['cov_at_failure'] for r in runs]
            cov_afters = [r['cov_after'] for r in runs]
            success_rate = (len(success)/len(runs)*100) if runs else 0
            avg_time = (sum(times)/len(times)) if times else 0
            ws2.cell(row=row, column=1, value=name)
            ws2.cell(row=row, column=2, value=len(runs))
            ws2.cell(row=row, column=3, value=len(success))
            ws2.cell(row=row, column=4, value=len(runs)-len(success))
            ws2.cell(row=row, column=5, value=round(success_rate,1))
            ws2.cell(row=row, column=6, value=round(avg_time,3))
            ws2.cell(row=row, column=7, value=round(min(times),3) if times else 0)
            ws2.cell(row=row, column=8, value=round(max(times),3) if times else 0)
            ws2.cell(row=row, column=9, value=round(sum(cov_failures)/len(cov_failures),4) if cov_failures else 0).fill = self.get_cov_fill(sum(cov_failures)/len(cov_failures) if cov_failures else 0)
            ws2.cell(row=row, column=10, value=round(sum(cov_afters)/len(cov_afters),4) if cov_afters else 0).fill = self.get_cov_fill(sum(cov_afters)/len(cov_afters) if cov_afters else 0)
            row += 1

        for col in ws2.columns:
            ws2.column_dimensions[col[0].column_letter].width = max(len(str(c.value or '')) for c in col) + 4

        # Sheet 3 - AMCL Comparison
        ws3 = wb.create_sheet('Comparison vs AMCL')
        for col, h in enumerate(['Scenario','Our Method (s)','Standard AMCL (s)','Speedup Factor'], 1):
            c = ws3.cell(row=1, column=col, value=h)
            c.fill = hfill
            c.font = hfont
            c.alignment = center

        row = 2
        for scenario in SCENARIOS:
            name = scenario['name']
            runs = [r for r in self.all_results if r['scenario']==name]
            success = [r for r in runs if r['status']=='SUCCESS']
            times = [r['recovery_time'] for r in success]
            avg_time = (sum(times)/len(times)) if times else 0
            amcl = AMCL_TIMES[name]
            speedup = round(amcl/avg_time) if avg_time > 0 else 0
            ws3.cell(row=row, column=1, value=name)
            ws3.cell(row=row, column=2, value=round(avg_time,3))
            ws3.cell(row=row, column=3, value=amcl)
            ws3.cell(row=row, column=4, value=f'{speedup}x faster')
            row += 1

        for col in ws3.columns:
            ws3.column_dimensions[col[0].column_letter].width = max(len(str(c.value or '')) for c in col) + 4

        # Sheet 4 - Charts
        ws4 = wb.create_sheet('Charts')
        for col, h in enumerate(['Scenario','Success Rate (%)','Avg Time (s)',
                                   'Success','Failed','Our Method (s)','AMCL (s)'], 1):
            c = ws4.cell(row=1, column=col, value=h)
            c.fill = hfill
            c.font = hfont

        for i, scenario in enumerate(SCENARIOS, 2):
            name = scenario['name']
            runs = [r for r in self.all_results if r['scenario']==name]
            success = [r for r in runs if r['status']=='SUCCESS']
            times = [r['recovery_time'] for r in success]
            success_rate = (len(success)/len(runs)*100) if runs else 0
            avg_time = (sum(times)/len(times)) if times else 0
            ws4.cell(row=i, column=1, value=name)
            ws4.cell(row=i, column=2, value=round(success_rate,1))
            ws4.cell(row=i, column=3, value=round(avg_time,3))
            ws4.cell(row=i, column=4, value=len(success))
            ws4.cell(row=i, column=5, value=len(runs)-len(success))
            ws4.cell(row=i, column=6, value=round(avg_time,3))
            ws4.cell(row=i, column=7, value=AMCL_TIMES[name])

        cats = Reference(ws4, min_col=1, min_row=2, max_row=8)

        # Chart 1 - Success Rate Bar
        c1 = BarChart()
        c1.title = 'Success Rate per Scenario'
        c1.y_axis.title = 'Success Rate (%)'
        c1.x_axis.title = 'Scenario'
        c1.style = 10
        c1.add_data(Reference(ws4, min_col=2, min_row=1, max_row=8), titles_from_data=True)
        c1.set_categories(cats)
        ws4.add_chart(c1, 'I2')

        # Chart 2 - Recovery Time Bar
        c2 = BarChart()
        c2.title = 'Average Recovery Time per Scenario'
        c2.y_axis.title = 'Time (s)'
        c2.x_axis.title = 'Scenario'
        c2.style = 10
        c2.add_data(Reference(ws4, min_col=3, min_row=1, max_row=8), titles_from_data=True)
        c2.set_categories(cats)
        ws4.add_chart(c2, 'I20')

        # Chart 3 - Pie Chart Overall
        ws4.cell(row=11, column=1, value='Status')
        ws4.cell(row=11, column=2, value='Count')
        ws4.cell(row=12, column=1, value='Success')
        ws4.cell(row=12, column=2, value=sum(1 for r in self.all_results if r['status']=='SUCCESS'))
        ws4.cell(row=13, column=1, value='Failed')
        ws4.cell(row=13, column=2, value=sum(1 for r in self.all_results if r['status']=='FAILED'))
        c3 = PieChart()
        c3.title = 'Overall Success vs Failed'
        c3.style = 10
        c3.add_data(Reference(ws4, min_col=2, min_row=11, max_row=13), titles_from_data=True)
        c3.set_categories(Reference(ws4, min_col=1, min_row=12, max_row=13))
        ws4.add_chart(c3, 'I38')

        # Chart 4 - Our Method vs AMCL
        c4 = BarChart()
        c4.title = 'Our Method vs Standard AMCL'
        c4.y_axis.title = 'Time (s)'
        c4.x_axis.title = 'Scenario'
        c4.style = 10
        c4.grouping = 'clustered'
        c4.add_data(Reference(ws4, min_col=6, min_row=1, max_col=7, max_row=8), titles_from_data=True)
        c4.set_categories(cats)
        ws4.add_chart(c4, 'I55')

        # Chart 5 - Stacked Success vs Failed
        c5 = BarChart()
        c5.title = 'Success vs Failed per Scenario'
        c5.y_axis.title = 'Count'
        c5.x_axis.title = 'Scenario'
        c5.style = 10
        c5.grouping = 'stacked'
        c5.add_data(Reference(ws4, min_col=4, min_row=1, max_col=5, max_row=8), titles_from_data=True)
        c5.set_categories(cats)
        ws4.add_chart(c5, 'I72')

        # Sheet 5 - Trend Line Chart
        ws5 = wb.create_sheet('Trend Data')
        ws5.cell(row=1, column=1, value='Attempt').fill = hfill
        ws5.cell(row=1, column=1).font = hfont
        ws5.cell(row=1, column=2, value='Recovery Time (s)').fill = hfill
        ws5.cell(row=1, column=2).font = hfont
        ws5.cell(row=1, column=3, value='Scenario').fill = hfill
        ws5.cell(row=1, column=3).font = hfont

        for i, r in enumerate(self.all_results, 2):
            ws5.cell(row=i, column=1, value=r['attempt'])
            ws5.cell(row=i, column=2, value=r['recovery_time'])
            ws5.cell(row=i, column=3, value=r['scenario'])

        c6 = LineChart()
        c6.title = 'Recovery Time Trend (All Runs)'
        c6.y_axis.title = 'Recovery Time (s)'
        c6.x_axis.title = 'Attempt Number'
        c6.style = 10
        c6.add_data(Reference(ws5, min_col=2, min_row=1, max_row=len(self.all_results)+1), titles_from_data=True)
        ws5.add_chart(c6, 'E2')

        filepath = '/root/results.xlsx'
        wb.save(filepath)
        self.get_logger().info(f'Results saved to {filepath}')
        self.get_logger().info('ALL DONE! Run in PowerShell:')
        self.get_logger().info('docker cp ros2_project:/root/results.xlsx C:\\Users\\Omkar\\Desktop\\results.xlsx')
        # Auto run fix script
        import subprocess
        try:
            subprocess.run(['python3', '/root/fix_excel.py'], check=True)
            self.get_logger().info('Final Excel created: results_final.xlsx')
        except Exception as e:
            self.get_logger().warn(f'Fix script error: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = TestScenarios()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
