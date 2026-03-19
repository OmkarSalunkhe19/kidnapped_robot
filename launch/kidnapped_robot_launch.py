from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        # Failure Detector Node
        Node(
            package='kidnapped_robot',
            executable='failure_detector',
            name='failure_detector',
            output='screen',
        ),
        # Recovery Node
        Node(
            package='kidnapped_robot',
            executable='recovery_node',
            name='recovery_node',
            output='screen',
        ),
    ])
