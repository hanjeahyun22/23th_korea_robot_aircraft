#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from st3215 import ST3215
import sys

# --- 사용자 설정 변수 (User Configuration) ---
SERVO_SERIAL_PORT = "/dev/ttyACM0"    # ST3215 서보 컨트롤러의 시리얼 포트
SERVO_ID = 2                          # 제어할 서보 모터의 ID
HOLD_POSITION = 2000                  # '잡기' 동작의 서보 목표 위치
RELEASE_POSITION = 3000               # '놓기' 동작의 서보 목표 위치
SERVO_SPEED = 2000                     # 서보 이동 속도
# ----------------------------------------------

class GripperControlServer(Node):
    def __init__(self):
        super().__init__('gripper_control_server')
        self.servo = None
        
        if not self.setup_servo():
            self.get_logger().error("서보 초기화 실패. 노드를 종료합니다.")
            sys.exit(1)

        self.hold_service = self.create_service(Trigger, 'hold_gripper', self.hold_callback)
        self.release_service = self.create_service(Trigger, 'release_gripper', self.release_callback)
        self.get_logger().info("집게 제어 서버가 준비되었습니다. 'hold_gripper'와 'release_gripper' 서비스를 제공합니다.")

    def setup_servo(self):
        try:
            self.servo = ST3215(SERVO_SERIAL_PORT)
            if not self.servo.ping(SERVO_ID):
                self.get_logger().error(f">> 오류: ID={SERVO_ID} 서보가 감지되지 않습니다.")
                return False
            self.get_logger().info(f">> ID={SERVO_ID} 서보 연결 확인 완료.")
            self.servo.SetMode(SERVO_ID, 0)
            self.get_logger().info(">> 모드: 위치 제어 모드(0)로 설정되었습니다.")
            return True
        except Exception as e:
            self.get_logger().error(f'ST3215 인스턴스 생성 실패: {e}')
            return False

    def hold_callback(self, request, response):
        self.get_logger().info("'hold_gripper' 서비스 요청 수신...")
        success = self.servo.MoveTo(SERVO_ID, HOLD_POSITION, speed=SERVO_SPEED, wait=True)
        if success:
            self.get_logger().info(f"홀드 위치({HOLD_POSITION}) 도착 완료.")
            response.success = True
            response.message = "Hold operation successful."
        else:
            self.get_logger().error("홀드 위치로 이동 실패.")
            response.success = False
            response.message = "Hold operation failed."
        return response

    def release_callback(self, request, response):
        self.get_logger().info("'release_gripper' 서비스 요청 수신...")
        success = self.servo.MoveTo(SERVO_ID, RELEASE_POSITION, speed=SERVO_SPEED, wait=True)
        if success:
            self.get_logger().info(f"릴리즈 위치({RELEASE_POSITION}) 도착 완료.")
            response.success = True
            response.message = "Release operation successful."
        else:
            self.get_logger().error("릴리즈 위치로 이동 실패.")
            response.success = False
            response.message = "Release operation failed."
        return response

def main(args=None):
    rclpy.init(args=args)
    gripper_server = GripperControlServer()
    rclpy.spin(gripper_server)
    gripper_server.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

