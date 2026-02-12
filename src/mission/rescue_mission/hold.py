#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from st3215 import ST3215
import time  # 시간 지연을 위해 time 모듈 추가

class ST3215PositionController(Node):
    def __init__(self):
        super().__init__('motor_position_controller')
        # 사용할 파라미터들을 선언합니다.
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('resolution', 4096)
        self.declare_parameter('speed', 500)
        # 시작 위치와 끝 위치 파라미터를 새로 추가합니다.
        self.declare_parameter('start_position', 3000)
        self.declare_parameter('end_position', 2000)

        # 파라미터 값을 가져옵니다.
        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.resolution = self.get_parameter('resolution').get_parameter_value().integer_value
        self.speed = self.get_parameter('speed').get_parameter_value().integer_value
        self.start_pos = self.get_parameter('start_position').get_parameter_value().integer_value
        self.end_pos = self.get_parameter('end_position').get_parameter_value().integer_value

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

        self.get_logger().info(f"지정된 위치로 이동을 시작합니다: {self.start_pos} -> {self.end_pos}")

        # 1. 시작 위치로 이동
        self.get_logger().info(f"시작 위치({self.start_pos})로 이동 중...")
        success_start = self.servo.MoveTo(self.sid, self.start_pos, speed=self.speed, acc=50, wait=True)
        if success_start:
            self.get_logger().info(f"시작 위치({self.start_pos}) 도착 완료.")
        else:
            self.get_logger().error("시작 위치로 이동 실패 (MoveTo 명령 실패)")
            return

        # 두 움직임 사이에 잠시 대기 (선택 사항)
        time.sleep(1.0)

        # 2. 끝 위치로 이동
        self.get_logger().info(f"끝 위치({self.end_pos})로 이동 중...")
        success_end = self.servo.MoveTo(self.sid, self.end_pos, speed=self.speed, acc=50, wait=True)
        if success_end:
            self.get_logger().info(f"끝 위치({self.end_pos}) 도착 완료.")
        else:
            self.get_logger().error("끝 위치로 이동 실패 (MoveTo 명령 실패)")
            return

        self.get_logger().info('>> 모든 위치 이동 제어 완료')

def main(args=None):
    rclpy.init(args=args)
    controller = ST3215PositionController()
    controller.run()
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
