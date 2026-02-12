from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='mission',
            executable='motor_control',
            output='screen',
            # 필요하다면 parameters=[ 'config/xxx.yaml' ]
        ),
    ])

