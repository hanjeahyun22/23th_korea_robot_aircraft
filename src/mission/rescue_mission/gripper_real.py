#!/usr/bin/env python3
# ROS2 Humble node for ST3215 gripper (auto-detect port)
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from st3215 import ST3215
import glob

DEFAULTS = {
    "serial_port": "",     # 빈 문자열이면 자동 탐색
    "sid": 2,
    "speed": 300,
    "open_position": 3000,
    "close_position": 2000,
    "acc": 50,
    "verbose": True,
}

CANDIDATE_GLOBS = ["/dev/ttyACM*", "/dev/ttyUSB*"]


def find_port_for_sid(sid: int, verbose: bool = True):
    ports = []
    for pat in CANDIDATE_GLOBS:
        ports.extend(glob.glob(pat))
    if verbose:
        print(f"[gripper] 후보 포트: {ports if ports else '없음'}")

    for p in ports:
        try:
            if verbose:
                print(f"[gripper] 포트 시도: {p} ...", end="", flush=True)
            dev = ST3215(p)
            if dev.ping(sid):
                if verbose:
                    print(" 연결 OK")
                return p
            else:
                if verbose:
                    print(" ping 실패")
        except Exception as e:
            if verbose:
                print(f" 예외({e})")
            continue
    return None


class ST3215GripperNode(Node):
    def __init__(self):
        super().__init__('st3215_gripper')

        # Declare params
        self.declare_parameter('serial_port', DEFAULTS["serial_port"])
        self.declare_parameter('sid', DEFAULTS["sid"])
        self.declare_parameter('speed', DEFAULTS["speed"])
        self.declare_parameter('open_position', DEFAULTS["open_position"])
        self.declare_parameter('close_position', DEFAULTS["close_position"])
        self.declare_parameter('acc', DEFAULTS["acc"])
        self.declare_parameter('verbose', DEFAULTS["verbose"])

        # Read params
        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.sid         = self.get_parameter('sid').get_parameter_value().integer_value
        self.speed       = self.get_parameter('speed').get_parameter_value().integer_value
        self.open_pos    = self.get_parameter('open_position').get_parameter_value().integer_value
        self.close_pos   = self.get_parameter('close_position').get_parameter_value().integer_value
        self.acc         = self.get_parameter('acc').get_parameter_value().integer_value
        self.verbose     = self.get_parameter('verbose').get_parameter_value().bool_value

        # Connect to servo (auto-detect if port is empty)
        try:
            port = self.serial_port or find_port_for_sid(self.sid, verbose=self.verbose)
            if not port:
                raise RuntimeError(
                    f"ST3215(ID={self.sid}) 포트를 찾지 못했습니다. USB 연결/권한(dialout) 확인 또는 serial_port 지정 필요."
                )
            self.serial_port = port
            self.servo = ST3215(self.serial_port)
            if not self.servo.ping(self.sid):
                raise RuntimeError(f"ST3215 ping 실패: port={self.serial_port}, sid={self.sid}")

            # Position control mode
            self.servo.SetMode(self.sid, 0)
            self.get_logger().info(
                f"연결 완료: port={self.serial_port}, sid={self.sid}, speed={self.speed}, "
                f"open={self.open_pos}, close={self.close_pos}, acc={self.acc}"
            )
        except Exception as e:
            self.get_logger().error(f"그리퍼 초기화 실패: {e}")
            raise

        # Services
        self.open_srv  = self.create_service(Trigger, 'open',  self.open)
        self.close_srv = self.create_service(Trigger, 'close', self.close)

    def open(self, req, resp):
        try:
            if self.verbose:
                self.get_logger().info(f"[OPEN] pos={self.open_pos}, speed={self.speed}, acc={self.acc}")
            ok = self.servo.MoveTo(self.sid, self.open_pos, speed=self.speed, acc=self.acc, wait=True)
            resp.success = bool(ok)
            resp.message = "opened" if ok else "open failed"
            if ok and self.verbose:
                self.get_logger().info("[OPEN] 완료 (토크 ON 상태로 유지)")
        except Exception as e:
            resp.success = False
            resp.message = f"exception: {e}"
            self.get_logger().error(f"[OPEN] 예외: {e}")
        return resp

    def close(self, req, resp):
        try:
            if self.verbose:
                self.get_logger().info(f"[CLOSE] pos={self.close_pos}, speed={self.speed}, acc={self.acc}")
            ok = self.servo.MoveTo(self.sid, self.close_pos, speed=self.speed, acc=self.acc, wait=True)
            resp.success = bool(ok)
            resp.message = "closed" if ok else "close failed"
            if ok and self.verbose:
                self.get_logger().info("[CLOSE] 완료 (토크 ON 상태로 유지)")
        except Exception as e:
            resp.success = False
            resp.message = f"exception: {e}"
            self.get_logger().error(f"[CLOSE] 예외: {e}")
        return resp

class ST3215Gripper:
    def __init__(self, serial_port="/dev/ttyACM0", sid=2, speed=300,
                 open_pos=3000, close_pos=2000, acc=50):
        self.servo = ST3215(serial_port)
        self.sid = sid
        self.speed = speed
        self.open_pos = open_pos
        self.close_pos = close_pos
        self.acc = acc

        if not self.servo.ping(self.sid):
            raise RuntimeError("서보 연결 실패")
        self.servo.SetMode(self.sid, 0)

    def open(self):
        return self.servo.MoveTo(self.sid, self.open_pos,
                                 speed=self.speed, acc=self.acc, wait=True)

    def close(self):
        return self.servo.MoveTo(self.sid, self.close_pos,
                                 speed=self.speed, acc=self.acc, wait=True)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ST3215GripperNode()
        rclpy.spin(node)
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
