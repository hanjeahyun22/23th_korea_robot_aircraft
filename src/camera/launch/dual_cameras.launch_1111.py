from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # --- 런치 인자 선언 ---
    declare_args = [
        DeclareLaunchArgument('open_downward_window', default_value='true',
                              description='Show window for real_cam_on (Downward Camera)'),
        DeclareLaunchArgument('open_depth_windows', default_value='true',
                              description='Show windows for depth_camera_viewer'),
        DeclareLaunchArgument('device_path', default_value='/dev/video6'
,
                              description='V4L2 device path (e.g., /dev/v4l/by-id/...)'),
        DeclareLaunchArgument('device_index', default_value='6',
                              description='Fallback device index if device_path is empty'),
        DeclareLaunchArgument('serial_no', default_value='',
                              description='RealSense serial_no (empty=auto select)'),
        DeclareLaunchArgument('color_profile', default_value='640x480x30'),
        DeclareLaunchArgument('depth_profile', default_value='640x480x30'),
    ]

    rs_launch = os.path.join(
        get_package_share_directory('realsense2_camera'),
        'launch', 'rs_launch.py'
    )

    # --- RealSense 카메라 ---
    realsense = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(rs_launch),
        launch_arguments={
            'camera_name': 'depth_camera',
            'serial_no': LaunchConfiguration('serial_no'),
            'enable_color': 'true',
            'enable_depth': 'true',
            'align_depth.enable': 'true',
            'rgb_camera.color_profile': LaunchConfiguration('color_profile'),
            'depth_module.depth_profile': LaunchConfiguration('depth_profile'),
            'enable_gyro': 'true',
            'enable_accel': 'true',
            'unite_imu_method': '2', # D435i의 경우 copy가 권장됩니다.
            'pointcloud.enable': 'false',
        }.items()
    )

    # --- 하방 카메라 노드 ---
    downward = Node(
        package='camera',
        executable='real_cam_on',
        name='downward_cam_node',
        output='screen',
        parameters=[{
            'device_path': LaunchConfiguration('device_path'),
            'device_index': ParameterValue(LaunchConfiguration('device_index'), value_type=int),
            'show_window': ParameterValue(LaunchConfiguration('open_downward_window'), value_type=bool),
            'window_name': 'Downward Camera',
        }],
    )

    # --- D435 뷰어 (컬러 + 정렬 깊이) ---
    d435_viewer = Node(
        package='camera',
        executable='depth_camera_viewer',
        name='depth_camera_viewer',
        output='screen',
        parameters=[{
            'color_topic': '/camera/depth_camera/color/image_raw',
            'depth_topic': '/camera/depth_camera/aligned_depth_to_color/image_raw',
            'depth_min_m': 0.3,
            'depth_max_m': 6.0,
            'show': ParameterValue(LaunchConfiguration('open_depth_windows'), value_type=bool),
        }],
    )

    # --- IMU 필터 노드 (추가된 부분) ---
    imu_filter = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        name='imu_filter',
        output='screen',
        parameters=[{
            'use_mag': False,
            'world_frame': 'enu',
            'publish_tf': False
        }],
        remappings=[
            ('/imu/data_raw', '/camera/depth_camera/imu'),
            ('/imu/data', '/imu/data')
        ]
    )

    # --- 실행할 모든 노드와 인자를 리스트로 묶어 반환 ---
    return LaunchDescription(declare_args + [realsense, downward, d435_viewer, imu_filter])


# dual_cameras.launch.py  (개선판)

# from launch import LaunchDescription
# from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
# from launch.substitutions import LaunchConfiguration
# from launch.launch_description_sources import PythonLaunchDescriptionSource
# from launch_ros.actions import Node
# from launch_ros.parameter_descriptions import ParameterValue
# from ament_index_python.packages import get_package_share_directory
# import os

# def generate_launch_description():
#     # --- 런치 인자 선언 ---
#     declare_args = [
#         DeclareLaunchArgument('open_downward_window', default_value='true',
#                               description='Show window for real_cam_on (Downward Camera)'),
#         DeclareLaunchArgument('open_depth_windows', default_value='true',
#                               description='Show windows for depth_camera_viewer'),
#         DeclareLaunchArgument('device_path', default_value='/dev/video6',
#                               description='V4L2 device path (e.g., /dev/v4l/by-id/...)'),
#         DeclareLaunchArgument('device_index', default_value='6',
#                               description='Fallback device index if device_path is empty'),
#         DeclareLaunchArgument('serial_no', default_value='',
#                               description='RealSense serial_no (empty=auto select)'),
#         # ✅ 기본 해상도/프레임: 컬러 640x480@30, 깊이 640x480@15 (부하↓)
#         DeclareLaunchArgument('color_profile', default_value='640x480x30'),
#         DeclareLaunchArgument('depth_profile', default_value='640x480x15'),
#     ]

#     rs_launch = os.path.join(
#         get_package_share_directory('realsense2_camera'),
#         'launch', 'rs_launch.py'
#     )

#     # --- RealSense 카메라 ---
#     # 변경사항:
#     # 1) align_depth.enable: true -> false  (정합 계산 OFF, 부하↓)
#     # 2) enable_sync: false                 (프레임 동기화 OFF, 블로킹↓)
#     # 3) publish_tf/publish_odom_tf: false  (안 쓰면 OFF)
#     # 4) depth fps 30 -> 15                 (USB/CPU 부하↓)
#     # 5) pointcloud.enable: false 유지
#     realsense = IncludeLaunchDescription(
#         PythonLaunchDescriptionSource(rs_launch),
#         launch_arguments={
#             'camera_name': 'depth_camera',
#             'serial_no': LaunchConfiguration('serial_no'),
#             'enable_color': 'true',
#             'enable_depth': 'true',

#             # ✅ 부하 큰 정합/동기화 비활성화
#             'align_depth.enable': 'false',
#             'enable_sync': 'false',

#             # ✅ 사용 안 하면 꺼서 오버헤드 감소
#             'publish_tf': 'false',
#             'publish_odom_tf': 'false',

#             # ✅ 프로파일(해상도/FPS)
#             'rgb_camera.color_profile': LaunchConfiguration('color_profile'),
#             'depth_module.depth_profile': LaunchConfiguration('depth_profile'),

#             # ✅ IMU는 사용하므로 유지
#             'enable_gyro': 'true',
#             'enable_accel': 'true',
#             'unite_imu_method': '2',  # D435i 권장(copy)

#             # ✅ 포인트클라우드 계산 OFF
#             'pointcloud.enable': 'false',

#             # imu 계산량 줄이기
#             'enable_gyro': 'true',
#             'enable_accel': 'true',
#             'gyro_fps': '200',
#             'accel_fps': '63',
#         }.items()
#     )

#     # --- 하방 카메라 노드 ---
#     downward = Node(
#         package='camera',
#         executable='real_cam_on',
#         name='downward_cam_node',
#         output='screen',
#         parameters=[{
#             'device_path': LaunchConfiguration('device_path'),
#             'device_index': ParameterValue(LaunchConfiguration('device_index'), value_type=int),
#             'show_window': ParameterValue(LaunchConfiguration('open_downward_window'), value_type=bool),
#             'window_name': 'Downward Camera',
#         }],
#     )

#     # --- D435 뷰어 ---
#     # 변경사항: align_depth를 끄므로, 뷰어도 정렬 깊이 토픽 대신 rect 깊이 토픽을 구독
#     d435_viewer = Node(
#         package='camera',
#         executable='depth_camera_viewer',
#         name='depth_camera_viewer',
#         output='screen',
#         parameters=[{
#             'color_topic': '/camera/depth_camera/color/image_raw',
#             # ⬇️ 기존 '/aligned_depth_to_color/image_raw' -> '/depth/image_rect_raw'
#             'depth_topic': '/camera/depth_camera/depth/image_rect_raw',
#             'depth_min_m': 0.3,
#             'depth_max_m': 6.0,
#             'show': ParameterValue(LaunchConfiguration('open_depth_windows'), value_type=bool),
#         }],
#     )

#     # --- IMU 필터 노드 ---
#     imu_filter = Node(
#         package='imu_filter_madgwick',
#         executable='imu_filter_madgwick_node',
#         name='imu_filter',
#         output='screen',
#         parameters=[{
#             'use_mag': False,
#             'world_frame': 'enu',
#             'publish_tf': False
#         }],
#         remappings=[
#             ('/imu/data_raw', '/camera/depth_camera/imu'),
#             ('/imu/data', '/imu/data')
#         ]
#     )

#     return LaunchDescription(declare_args + [realsense, downward, d435_viewer, imu_filter])
