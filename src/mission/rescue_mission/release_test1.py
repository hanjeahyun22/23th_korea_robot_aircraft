#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from std_msgs.msg import Bool
import inspect

# 실제 드라이버 시도
try:
    from st3215 import ST3215 as _RealST3215
except Exception:
    _RealST3215 = None

# ── 모터 없는 환경용 가짜 드라이버 ───────────────────────────────────────────
class FakeST3215:
    def __init__(self, port):
        self._pos = 10000
        self._moving = False
    def ping(self, sid): return True
    def SetMode(self, sid, mode): return True
    def ReadPosition(self, sid): return self._pos
    def MoveTo(self, sid, target, speed=500, acc=50, wait=True):
        self._moving = True
        time.sleep(0.3)     # 이동 시간 흉내
        self._pos = target
        self._moving = False
        return True
    def is_moving(self, sid): return self._moving

class ST3215ReleaseService(Node):
    def __init__(self):
        super().__init__('motor_release_service')

        self._wait_table = {}

        # 파라미터 (원본 release.py와 동일 기본값 유지)
        self.declare_parameter('serial_port', '/dev/ttyACM0')
        self.declare_parameter('resolution', 4096)
        self.declare_parameter('rotations', 0.2)   # 회전수
        self.declare_parameter('speed', 500)
        self.declare_parameter('sid', 2)
        self.declare_parameter('simulate', False)  # 모터 없이 테스트용

        self.serial_port = self.get_parameter('serial_port').value
        self.resolution  = int(self.get_parameter('resolution').value)
        self.rotations   = float(self.get_parameter('rotations').value)
        self.speed       = int(self.get_parameter('speed').value)
        self.sid         = int(self.get_parameter('sid').value)
        self.simulate    = bool(self.get_parameter('simulate').value)

        # 드라이버 선택
        if self.simulate or _RealST3215 is None:
            self.servo = FakeST3215(self.serial_port)
            self.get_logger().warn("🧪 SIMULATION MODE: FakeST3215 사용 (하드웨어 불필요)")
        else:
            self.servo = _RealST3215(self.serial_port)
            self.get_logger().info(f"ST3215 연결: {self.serial_port}")

        # 서비스 & 상태 퍼블리셔
        # ➜ grip 버전과 짝을 맞춰 'start_release'로 만들었고, 완료 신호는 '/release/status'
        self.srv = self.create_service(Trigger, 'start_release', self.start_release_callback)
        self.status_pub = self.create_publisher(Bool, '/release/status', 10)

        # 대기 로그용
        self._first_request = False
        self._wait_timer = self.create_timer(1.0, self._wait_log_cb)

        # 동작 중복 방지
        self._moving = False

        self.get_logger().info("✅ 준비 완료: /start_release 서비스 호출을 기다립니다.")

    def _wait_log_cb(self):
        if not self._first_request:
            self.get_logger().info("⏳ start_release 서비스 대기중…")
        else:
            self._wait_timer.cancel()

    def wait(self, duration: float, *_dummy) -> bool:
        """
        duration 만 넣으면 자동으로 call‑site 를 key 로 사용한다.
        """
        # ── 호출 위치를 고유 key 로 생성 ─────────────
        frame = inspect.currentframe().f_back       # 호출자 프레임
        key   = (frame.f_code.co_filename, frame.f_lineno)

        now = time.time()
        t0  = self._wait_table.get(key)

        if t0 is None:          # 첫 호출
            self._wait_table[key] = now
            return False

        if now - t0 >= duration:
            del self._wait_table[key]
            return True

        return False


    def start_release_callback(self, request, response):
        self.get_logger().info("📨 start_release 요청 수신")
        self._first_request = True

        if self._moving:
            self.get_logger().warn("⚠ 이미 동작 중입니다.")
            response.success = False
            response.message = "already moving"
            return response

        try:
            self._moving = True

            if not self.servo.ping(self.sid):
                self.get_logger().error(f"ID={self.sid} 서보 미응답")
                response.success = False
                response.message = "servo not detected"
                return response

            # 위치 제어 모드
            self.servo.SetMode(self.sid, 0)

            current_pos = self.servo.ReadPosition(self.sid)
            if current_pos is None:
                self.get_logger().error("현재 위치 읽기 실패")
                response.success = False
                response.message = "read position failed"
                return response

            self.get_logger().info(f"현재 위치: {current_pos} steps")

            # 🔓 release: 원본 release.py처럼 + 방향으로 이동
            move_steps = int(self.rotations * self.resolution)
            target_pos = current_pos + move_steps

            self.get_logger().info(f"release 시작 → 목표 {target_pos} (속도 {self.speed})")
            ok = self.servo.MoveTo(self.sid, target_pos, speed=self.speed, acc=50, wait=True)

            if ok:
                self.get_logger().info("✅ release 완료")
                self.get_logger().info("3초 대기 후 rescue 코드 전환")
                    # 완료 신호 퍼블리시 → rescue_test가 이걸 보고 다음 시퀀스로
                self.status_pub.publish(Bool(data=True))
                response.success = True
                response.message = "release done"
            else:
                self.get_logger().error("❌ MoveTo 실패")
                response.success = False
                response.message = "move failed"

        except Exception as e:
            self.get_logger().error(f"예외: {e}")
            response.success = False
            response.message = f"exception: {e}"
        finally:
            self._moving = False

        return response

def main(args=None):
    rclpy.init(args=args)
    node = ST3215ReleaseService()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
