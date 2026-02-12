#!/usr/bin/env python3
import time
import sys

import rclpy
from rclpy.node import Node
from st3215 import ST3215

class ST3215Controller(Node):
    def __init__(self):
        super().__init__('motor_control')

        # ➊ 필수 파라미터만 선언
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('resolution', 4096)

        # ➋ 서보 설정은 코드 내 하드코딩
        self.servos_map = {
            1: {'rotations': 8, 'speed': 2000},
            2: {'rotations': 5, 'speed': 1500},
        }

        # 파라미터 읽기
        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.resolution  = self.get_parameter('resolution').get_parameter_value().integer_value

        # ST3215 초기화
        try:
            self.servo = ST3215(self.serial_port)
        except Exception as e:
            self.get_logger().error(f'ST3215 인스턴스 생성 실패: {e}')
            sys.exit(1)

    def run(self):
        ids = self.servo.ListServos()
        if not ids:
            self.get_logger().error('>> 오류: 서보가 감지되지 않습니다.')
            return

        missing = [sid for sid in self.servos_map if sid not in ids]
        if missing:
            self.get_logger().error(f'>> 오류: 설정에 없는 ID가 감지되었습니다: {missing}')
            return

        # 회전 명령 전송 및 지속시간 계산
        t0 = time.time()
        durations = {}
        for sid, params in self.servos_map.items():
            rot = params['rotations']
            spd = params['speed']

            self.servo.StartServo(sid)
            self.servo.SetMode(sid, 1)               # 연속 회전 모드
            self.servo.SetSpeed(sid, abs(spd))
            self.servo.Rotate(sid, spd)

            dur = rot * self.resolution / abs(spd)
            durations[sid] = dur
            self.get_logger().info(f'ID {sid}: speed={spd}, target={rot}회전 → duration={dur:.2f}s')

        # 목표 시간 경과 후 자동 정지
        stopped = {sid: False for sid in self.servos_map}
        while rclpy.ok() and not all(stopped.values()):
            elapsed = time.time() - t0
            for sid, dur in durations.items():
                if not stopped[sid] and elapsed >= dur:
                    self.servo.StopServo(sid)
                    self.get_logger().info(f'ID {sid}: {dur:.2f}s 경과, 정지 완료')
                    stopped[sid] = True
            time.sleep(0.01)

        self.get_logger().info('>> 모든 서보 정지 완료')

def main(args=None):
    rclpy.init(args=args)
    controller = ST3215Controller()
    controller.run()
    controller.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
