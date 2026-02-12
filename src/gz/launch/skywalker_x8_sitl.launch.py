#!/usr/bin/env python3
"""
Launch file for quadplane SITL using iris_runway world in Gazebo Garden.
This launch file launches the iris_runway world (which includes the quadplane model)
and then starts sim_vehicle.py in quadplane mode using the gazebo_quadplane.parm parameter file.
Lidar sensor and RViz are disabled.
"""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Package directories
    home_dir = os.path.expanduser("~")
    pkg_gazebo = os.path.join(home_dir, "robotaircraft_23th_pnuav", "src" ,"gz")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    pkg_description = os.path.join(home_dir, "robotaircraft_23th_pnuav", "src" ,"gz")
    
    # World file: skywalker_x8_quad_runway.sdf from gz/worlds
    world_file = str(Path(pkg_gazebo) / "worlds" / "skywalker_x8_quad_runway.sdf")

    # Launch Gazebo simulation server
    gz_sim_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(pkg_ros_gz_sim) / "launch" / "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": "-v4 -s -r " + world_file
        }.items(),
    )
    
    # Launch Gazebo simulation GUI
    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(pkg_ros_gz_sim) / "launch" / "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": "-g"
        }.items(),
    )

    # Bridge for camera topics
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/camera@sensor_msgs/msg/Image@gz.msgs.Image',
            '/camera_info@sensor_msgs/msg/CameraInfo@gz.msgs.CameraInfo',
            '/depth_camera@sensor_msgs/msg/Image@gz.msgs.Image'
        ],
        output='screen'
    )
    
    return LaunchDescription([
        gz_sim_server,
        gz_sim_gui,
        bridge
    ])

if __name__ == '__main__':
    generate_launch_description()
