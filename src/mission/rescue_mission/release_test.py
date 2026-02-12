#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from st3215 import ST3215
import time

class ST3215ReleaseController(Node):
    def __init__(self):
        super().__init__('motor_release_controller')
        # 사용할 파라미터를 선언합니다.
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('speed', 500)
        # '릴리즈'할 위치 파라미터를 추가합니다. (기본값 3000)
        self.declare_parameter('release_position', 3000)

        # 파라미터 값을 가져옵니다.
        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.speed = self.get_parameter('speed').get_parameter_value().integer_value
        self.release_pos = self.get_parameter('release_position').get_parameter_value().integer_value

        self.sid = 2  # 서보 ID

        try:
            self.servo = ST3215(self.serial_port)
        except Exception as e:
            self.get_logger().error(f'ST3215 인스턴스 생성 실패: {e}')
            sys.exit(1)

    def run(self):
        # 서보가 연결되어 있는지 확인합니다.
        if not self.servo.ping(self.sid):
            self.get_logger().error(f">> 오류: ID={self.sid} 서보가 감지되지 않습니다.")
            return

        # 모드를 0 (위치 제어 모드)으로 설정합니다.
        self.servo.SetMode(self.sid, 0)
        
        # 릴리즈를 위해 먼저 모터 토크가 켜져 있는지 확인하고 켭니다.
        self.servo.Torque(self.sid, 2)

        self.get_logger().info(f"릴리즈 위치({self.release_pos})로 이동을 시작합니다.")

        # 1. 지정된 릴리즈 위치로 이동
        success = self.servo.MoveTo(self.sid, self.release_pos, speed=self.speed, acc=50, wait=True)
        
        if not success:
            self.get_logger().error("릴리즈 위치로 이동 실패 (MoveTo 명령 실패)")
            return
            
        self.get_logger().info(f"릴리즈 위치({self.release_pos}) 도착 완료.")
        time.sleep(0.5) # 이동 완료 후 잠시 대기

        # 2. 모터 토크(힘)를 해제(OFF)
        self.servo.Torque(self.sid, 0)
        self.get_logger().info("릴리즈 위치 도착 후, 모터 토크를 해제(OFF)했습니다.")

        self.get_logger().info('>> 릴리즈 동작 완료')

def main(args=None):
    rclpy.init(args=args)
    controller = ST3215ReleaseController()
    controller.run()
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()