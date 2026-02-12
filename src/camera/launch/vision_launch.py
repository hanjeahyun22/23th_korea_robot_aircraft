# vision_launch.py
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='camera',
            executable='camera_router_node',
            name='camera_router_node'
        ),
        Node(
            package='camera',
            executable='camera_node',
            name='camera_node'
        ),
        Node(
            package='camera',
            executable='aruco_node',
            name='aruco_node'
        ),
        Node(
            package='camera',
            executable='red_node',
            name='red_node'
        ),
        Node(
            package='camera',
            executable='circle_node',
            name='circle_node'
        ),
        Node(
            package='camera',
            executable='rectangular_node',
            name='rectangular_node'
        ),
        Node(
            package='camera',
            executable='yolo_node',
            name='yolo_node'
        ),
        Node(
            package='camera',
            executable='depth_camera_router_node',
            name='depth_camera_router_node'
        ),
        Node(
            package='camera',
            executable='depth_camera_node',
            name='depth_camera_node'
        ),
    ])
