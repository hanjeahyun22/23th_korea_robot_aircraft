from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    # MAVROS 패키지의 공유 디렉토리 경로를 찾습니다.
    mavros_pkg_dir = get_package_share_directory('mavros')

    # MAVROS에서 ArduPilot에 사용하는 기본 설정 파일들의 경로를 지정합니다.
    apm_pluginlists_yaml_path = os.path.join(mavros_pkg_dir, 'launch', 'apm_pluginlists.yaml')
    apm_config_yaml_path = os.path.join(mavros_pkg_dir, 'launch', 'apm_config.yaml')

    return LaunchDescription([
        # fcu_url과 gcs_url을 외부에서 입력받을 수 있도록 선언
        DeclareLaunchArgument('fcu_url', default_value='/dev/ttyUSB0:57600'),
        DeclareLaunchArgument('gcs_url', default_value=''), # 기본값은 GCS 연결 안 함

        # 1. MAVROS 노드를 직접 실행합니다.
        # Include 대신 Node 액션을 사용하여 필요한 설정 파일들을 파라미터로 직접 전달합니다.
        Node(
            package='mavros',
            executable='mavros_node',
            name='mavros',
            output='screen',
            parameters=[
                # 픽스호크 연결 설정
                {'fcu_url': LaunchConfiguration('fcu_url')},
                {'gcs_url': LaunchConfiguration('gcs_url')},
                {'fcu_protocol': 'v2.0'},
                
                # ArduPilot용 플러그인 및 설정 YAML 파일 로드
                # 이 부분이 apm.launch가 하던 핵심 역할입니다.
                {'pluginlists_yaml_file': apm_pluginlists_yaml_path},
                {'config_yaml_file': apm_config_yaml_path}
            ]
        ),

        # 2. 집게 제어 서버 노드 실행 (이전과 동일)
        Node(
            package='mission',
            executable='gripper_server',
            name='gripper_control_server',
            output='screen'
        ),

        # 3. RC 서비스 클라이언트 노드 실행 (이전과 동일)
        Node(
            package='mission',
            executable='rc_client',
            name='rc_service_client',
            output='screen'
        ),
    ])

