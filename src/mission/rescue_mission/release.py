#!/usr/bin/env python3
import sys
import rclpy
from rclpy.node import Node
from st3215 import ST3215
import time

class ST3215ReleaseController(Node):
    def __init__(self):
        super().__init__('motor_release_controller')
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('speed', 500)
        self.declare_parameter('release_position', 3000)

        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.speed = self.get_parameter('speed').get_parameter_value().integer_value
        self.release_pos = self.get_parameter('release_position').get_parameter_value().integer_value

        # 서보 ID를 2로 직접 지정
        self.sid = 2

        try:
            self.servo = ST3215(self.serial_port)
        except Exception as e:
            self.get_logger().error(f'ST3215 인스턴스 생성 실패: {e}')
            sys.exit(1)

    def run(self):
        # ID 2번 서보 연결 확인
        if not self.servo.ping(self.sid):
            self.get_logger().error(f">> 오류: ID={self.sid} 서보가 감지되지 않습니다.")
            return
        self.get_logger().info(f">> ID={self.sid} 서보 연결 확인 완료.")

        # 위치 제어 모드(0)로 설정
        self.servo.SetMode(self.sid, 0)
        self.get_logger().info(">> 모드: 위치 제어 모드(0)로 설정되었습니다.")

        # 토크 켜기는 MoveTo에서 자동으로 처리되므로 명시적으로 호출할 필요가 없습니다.
        # self.servo.StartServo(self.sid) 
        # self.get_logger().info(">> 모터 토크를 활성화(ON)했습니다.")

        self.get_logger().info(f">> 릴리즈 위치({self.release_pos})로 이동을 시작합니다...")

        # 지정된 위치로 이동하고, 끝날 때까지 기다립니다.
        # <--- 수정된 핵심 부분 시작 --->
        success = self.servo.MoveTo(self.sid, self.release_pos, speed=self.speed, wait=True)
        
        if success:
            self.get_logger().info(f">> 릴리즈 위치({self.release_pos}) 도착 완료.")
        else:
            self.get_logger().error("릴리즈 위치로 이동 실패 (MoveTo 명령 실패)")
            return
        # <--- 수정된 핵심 부분 끝 --->
        
        time.sleep(0.5)

        # 토크 끄기
        self.servo.StopServo(self.sid)
        self.get_logger().info(">> 릴리즈 위치 도착 후, 모터 토크를 해제(OFF)했습니다.")

        self.get_logger().info('>> 릴리즈 동작 완료')

def main(args=None):
    rclpy.init(args=args)
    controller = ST3215ReleaseController()
    controller.run()
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()