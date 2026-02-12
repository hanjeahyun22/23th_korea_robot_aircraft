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
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    # Package directories
    pkg_bringup = get_package_share_directory("ardupilot_gz_bringup")
    pkg_gazebo = get_package_share_directory("ardupilot_gz_gazebo")
    pkg_ros_gz_sim = get_package_share_directory("ros_gz_sim")
    pkg_description = get_package_share_directory("ardupilot_gz_description")
    
    # World file: alti_transition_runway.sdf from ardupilot_gz_gazebo/worlds
    world_file = str(Path(pkg_gazebo) / "worlds" / "alti_transition_runway.sdf")
    
    # Quadplane model SDF file: (from ardupilot_gz_description/models/alti_transition_quad)
    # (현재는 world 파일 내 include로 quadplane 모델을 포함하므로 사용하지 않음)
    quadplane_sdf = str(Path(pkg_description) / "models" / "alit_transition_quad" / "model.sdf")
    
    # Parameter file for SITL (gazebo_quadplane.parm from ~/ardupilot/Tools/autotest/default_params)
    home_dir = os.path.expanduser("~")
    param_file1 = os.path.join(home_dir, "ros2_ws", "src", "ardupilot_gz","ardupilot_gz_description", "models", "skywalker_x8_quad", "parameter_data", "skywalker_x8_quad.param")
    param_file2 = os.path.join(home_dir, "ros2_ws", "src", "ardupilot", "Tools", "autotest", "default_params", "gazebo_quadplane.parm")
    
    
    # Launch Gazebo simulation server with the iris_runway.sdf world.
    gz_sim_server = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(pkg_ros_gz_sim) / "launch" / "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": "-v4 -s -r " + world_file
        }.items(),
    )
    
    # Launch Gazebo simulation GUI.
    gz_sim_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(Path(pkg_ros_gz_sim) / "launch" / "gz_sim.launch.py")
        ),
        launch_arguments={
            "gz_args": "-v4 -g"
        }.items(),
    )
    
    # Launch Ardupilot SITL (sim_vehicle.py) in quadplane mode
    # → TimerAction를 이용해 5초 후에 실행하도록 지연
    sim_vehicle = TimerAction(
        period=5.0,  # 센서 초기화 시간 확보를 위해 5초 지연 (필요에 따라 조정)
        actions=[
            ExecuteProcess(
                cmd=[
                    "sim_vehicle.py",
                    "-v", "ArduPlane",
                    "--model", "JSON" ,
                    "--console",
                    "--map",
                    "--add-param-file", param_file1,
#                    "--add-param-file", param_file2
                ],
                output="screen"
            )
        ]
    )
    
    return LaunchDescription([
        gz_sim_server,
        gz_sim_gui,
#        sim_vehicle,
    ])

if __name__ == '__main__':
    generate_launch_description()

