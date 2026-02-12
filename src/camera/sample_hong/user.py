import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import sys
import termios
import tty

# 키 → 모드 매핑 정의
KEY_MODE_MAP = {
    'a': 'aruco',
    's': 'red',
    'd': 'circle',
    'f': 'yolo',
    'r': 'rectangular'
}

class KeyboardVisionPublisher(Node):
    def __init__(self):
        super().__init__('keyboard_vision_publisher')
        self.publisher = self.create_publisher(String, '/vision/mode', 10)
        self.get_logger().info('키보드 입력 대기 중... [a → aruco, s → red, d → circle, r → rectangular, f → yolo, q → 종료]')
        self.run()

    def run(self):
        try:
            while rclpy.ok():
                key = self.get_key()
                if key == 'q':
                    self.get_logger().info('종료합니다.')
                    break
                elif key in KEY_MODE_MAP:
                    mode = KEY_MODE_MAP[key]
                    msg = String()
                    msg.data = mode
                    self.publisher.publish(msg)
                    self.get_logger().info(f'Published vision mode: {mode}')
                else:
                    self.get_logger().info(f'알 수 없는 키: {key} (a/s/d/r 사용)')
        except KeyboardInterrupt:
            pass

    def get_key(self):
        # 터미널에서 키 입력 1글자를 바로 읽어옴
        fd = sys.stdin.fileno()
        old_settings = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            key = sys.stdin.read(1)
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        return key

def main(args=None):
    rclpy.init(args=args)
    node = KeyboardVisionPublisher()
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

# 아래는 1회 publisher 예제

# if __name__ == '__main__':
#     main()

# import rclpy
# from rclpy.node import Node
# from std_msgs.msg import String

# class OneShotPublisher(Node):
#     def __init__(self):
#         super().__init__('one_shot_publisher')
#         publisher = self.create_publisher(String, '/vision/mode', 10)
#         msg = String()
#         msg.data = 'aruco'
#         
#         self.get_logger().info(f'Published: {msg.data}')

# def main(args=None):
#     rclpy.init(args=args)
#     node = OneShotPublisher()
#     rclpy.shutdown()

# if __name__ == '__main__':
#     main()