cmake_minimum_required(VERSION 3.5)
project(mission)

find_package(ament_cmake REQUIRED)
find_package(ament_python REQUIRED)
find_package(rclpy REQUIRED)

# setup.py 에 정의된 대로 파이썬 패키지를 설치
ament_python_install_package(${PROJECT_NAME})

# launch 디렉터리, resource 디렉터리 설치
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
install(
  DIRECTORY resource
  DESTINATION share/${PROJECT_NAME}
)

ament_package()

