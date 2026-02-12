import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class CameraRouter(Node):
    def __init__(self):
        super().__init__('camera_router_node')

        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, '/camera/image', 10)

        # USB 카메라 우선 시도
        self.cap = cv2.VideoCapture(4)
        if self.cap.isOpened():
            self.get_logger().info('USB 카메라를 감지하여 실제 모드로 실행합니다.')
            self.timer = self.create_timer(1.0 / 30.0, self.capture_from_usb)
            self.use_usb = True
        else:
            self.get_logger().warn('USB 카메라가 감지되지 않아 시뮬레이션 모드로 전환합니다.')
            self.use_usb = False
            self.sub_sim = self.create_subscription(
                Image,
                # -- 시뮬레이션 토픽
                #######################################################################################
                '/world/map/model/iris/model/iris_with_standoffs/link/camera_link/sensor/camera/image',
                #######################################################################################
                self.sim_callback,
                10
            )

    def capture_from_usb(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn('USB 카메라로부터 프레임을 읽을 수 없습니다.')
            return

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.publisher.publish(msg)

    def sim_callback(self, msg):
        self.publisher.publish(msg)

    def destroy_node(self):
        if hasattr(self, 'cap') and self.cap.isOpened():
            self.cap.release()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = CameraRouter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()