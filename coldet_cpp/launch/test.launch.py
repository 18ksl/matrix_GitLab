from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
                Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
        ),
        Node(
            package='coldet_cpp',
            executable='kalmanfilter',
            output='screen',
        ),
        # Node(
        #     package='coldet_cpp',
        #     executable='dart_detector',
        #     output='screen',
        # ),
    ])