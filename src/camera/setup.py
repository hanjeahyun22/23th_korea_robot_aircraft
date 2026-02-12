from setuptools import setup, find_packages

package_name = 'camera'

setup(
    name='camera',
    version='0.1.0',
    packages=['camera_topic_pub','depth', 'sample_hong', 'practice_code'],
    install_requires=['setuptools','opencv-python','opencv-python-headless'],
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # launch 폴더도 꼭 포함시켜야 함
        ('share/' + package_name + '/launch', ['launch/vision_launch.py']),
        ('share/' + package_name + '/launch', ['launch/dual_cameras.launch.py']),
    ],
    zip_safe=True,
    maintainer='your_name',
    maintainer_email='your_email@example.com',
    description='My first ROS 2 Python node',
    license='Apache License 2.0',
    #tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            ############################## flight_mission 디렉토리 ##############################
            #  홍준형 제공 코드
            #############################
            'camera_router_node = sample_hong.camera_router_node:main',
            'camera_node = sample_hong.camera_node:main',
            'aruco_node = sample_hong.aruco_node:main',
            'red_node = sample_hong.red_node:main',
            'circle_node = sample_hong.circle_node:main',
            'rectangular_node = sample_hong.rectangular_node:main',
            'yolo_node = sample_hong.yolo_node:main',
            'depth_camera_router_node = sample_hong.depth_camera_router_node:main',
            'depth_camera_node = sample_hong.depth_camera_node:main',
            'user = sample_hong.user:main',
            'video_saver_node = sample_hong.video_saver_node:main',
            ############################## flight_mission 디렉토리 ##############################
            #  연습
            #############################
            'yolo_test = practice_code.yolo_test:main',
            'yolo_test_pt = practice_code.yolo_test_pt:main',
            'yolo_test_engine = practice_code.yolo_test_engine:main',
            'yolo_calculator = practice_code.yolo_calculator:main',
            'yolo_calculator_real = practice_code.yolo_calculator_real:main',

            ############################## flight_mission 디렉토리 ##############################
            #  실제 사용하는 코드
            #############################

            ################### 토픽 발행 ###############
            ## 모노 카메라########
            'real_cam_on = camera_topic_pub.real_cam_on:main',

            #################### depth 측정 ###############
            'depth_reader = depth.depth_reader:main',
            'depth_reader_real = depth.depth_reader_real:main',
            'depth_camera_viewer = camera_topic_pub.depth_camera_viewer:main',
            'depth_test = depth.depth_test:main',
            
            
        ],
    },
)
