from setuptools import setup

setup(
    name='mission',
    version='0.0.0',

    # 1️⃣  파이썬 패키지(= import 경로) 명시
    packages=[
        'mission',
        'mission.flight_mission',
        'mission.sample_code',
        'mission.aruco_landing_mission',
        'mission.fail_safe',
        'mission.rescue_mission',
    ],

    # 2️⃣  “mission 패키지는 setup.py가 있는 바로 이 폴더”라고 지정
    package_dir={'mission': '.'},

    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/mission']),
        ('share/mission', ['package.xml']),
        ('share/mission/launch', [
            'launch/apm.launch',
            'launch/node.launch',
            'launch/apm_config.yaml',
            'launch/apm_pluginlists.yaml',
            'launch/rescue_mission.launch.py',
            'launch/mission_control.launch.py',
        ]),
    ],

    install_requires=['setuptools', 'rclpy', 'pymavlink', 'numpy', 'pandas',
    			# ➕ ArUco 관련 노드 등록			
    			'opencv-python','matplotlib',
                'mavros_msgs'
    ],
    zip_safe=True,
    maintainer='pnuav',
    maintainer_email='pnuav@todo.todo',
    description='Mission package for flight, rescue, aruco detection missions',

    entry_points={
        'console_scripts': [
            ############################## flight_mission 디렉토리 ##############################
            #  풀 시나리오
            'FULL_SCENARIO_YANGSAN_sim = mission.flight_mission.FULL_SCENARIO_YANGSAN_sim:main',
            'FULL_SCENARIO_YANGSAN_real = mission.flight_mission.FULL_SCENARIO_YANGSAN_real:main',
         
            ############################## sample_code 디렉토리 ##############################
            #  이착륙 후 heading 확인
            'takeoff_test = mission.sample_code.takeoff_test:main',
            'takeoff_test_real = mission.sample_code.takeoff_test_real:main',
            #  회전익 이동 확인
            'guided_test = mission.sample_code.guided_test:main',
            'guided_test_real = mission.sample_code.guided_test_real:main',
            #  회전익 -> 고정익 비행 확인
            'transition_test = mission.sample_code.transition_test:main',
            'transition_test_real = mission.sample_code.transition_test_real:main',
            #  이륙 후, aruco 마커 착륙 확인
            'aruco_test = mission.sample_code.aruco_test:main',
            'aruco_test_real = mission.sample_code.aruco_test_real:main',
            #  기체 실제로 들고다니면서 waypoint 도달하나 확인
            'waypoint_test = mission.sample_code.waypoint_test:main',
            'waypoint_test_real = mission.sample_code.waypoint_test_real:main',
            
            ############################## aruco_landing_mission 디렉토리 ##############################
            #  메인 코드
            'landing_ros2 = mission.aruco_landing_mission.landing_ros2:main',
            'landing_ros2_real = mission.aruco_landing_mission.landing_ros2_real:main',
            'yolo_gazebo_camera = mission.aruco_landing_mission.yolo_gazebo_camera:main',           
            #  작년 마커 기준 코드
            'aruco_marker_last_year_node = mission.aruco_landing_mission.landing_ros2_fiducial:main',
            'state = mission.aruco_landing_mission.state:main',
            
            ############################## rescue_mission 디렉토리 ##############################
            'motor_control = mission.rescue_mission.motor_control:main',
            'motor_1_infinite_release = mission.rescue_mission.motor_1_infinite_release:main',
            'motor_1_infinite_hold = mission.rescue_mission.motor_1_infinite_hold:main',
            'motor_2_infinite_release = mission.rescue_mission.motor_2_infinite_release:main',
            'motor_2_infinite_hold = mission.rescue_mission.motor_2_infinite_hold:main',
            'service_receive = mission.rescue_mission.service_receive:main',
            'hold = mission.rescue_mission.hold:main',
            'release_test = mission.rescue_mission.release_test:main',
            'release_1 = mission.rescue_mission.release_1:main',
            'release = mission.rescue_mission.release:main',

            'rescue_test_real = mission.rescue_mission.rescue_test_real:main',
            'rescue_ground = mission.rescue_mission.rescue_ground:main',
            
            'gripper_real = mission.rescue_mission.gripper_real:main',
            'gripper_server = mission.rescue_mission.gripper_control_server:main',
            'rc_client = mission.rescue_mission.rc_service_client:main',

            ############################## fail_safe 디렉토리 ##############################
            'fail_safe = mission.fail_safe.fail_safe:main',

        ],
    },
)

