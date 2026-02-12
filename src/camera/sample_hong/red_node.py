import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import PolygonStamped, Point32
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile
import cv2
import numpy as np

class RedObjectNode(Node):
    def __init__(self):
        super().__init__('red_node')

        self.bridge = CvBridge()
        self.enabled = False  # Vision Manager에서 "red" 모드일 때만 동작

        qos_profile = QoSProfile(depth=10)

        # 이미지 수신
        self.subscription = self.create_subscription(
            Image,
            '/camera/image',
            self.image_callback,
            qos_profile
        )

        # 모드 수신
        self.mode_sub = self.create_subscription(
            String,
            '/vision/mode',
            self.mode_callback,
            10
        )

        # 바운딩 박스 publish
        self.box_publisher = self.create_publisher(
            PolygonStamped,
            '/vision/red/boxes',
            10
        )

        self.get_logger().info('RedObjectNode initialized.')

    def mode_callback(self, msg: String):
        self.enabled = (msg.data.lower() == 'red')
        # self.get_logger().info(f"[Mode] RedObjectNode enabled: {self.enabled}")

    def image_callback(self, msg: Image):
        if not self.enabled:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Error converting image: {e}')
            return

        # BGR을 HSV로 변환
        hsv = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        # 빨간색 HSV 범위 정의
        lower_red1 = np.array([0, 100, 100])
        upper_red1 = np.array([10, 255, 255])
        lower_red2 = np.array([160, 100, 100])
        upper_red2 = np.array([180, 255, 255])

        # 빨간색 마스크 생성
        mask1 = cv2.inRange(hsv, lower_red1, upper_red1)
        mask2 = cv2.inRange(hsv, lower_red2, upper_red2)
        mask = cv2.bitwise_or(mask1, mask2)

        # 윤곽선 검출
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area > 500:  # 작은 객체는 무시
                x, y, w, h = cv2.boundingRect(cnt)

                polygon_msg = PolygonStamped()
                polygon_msg.header = msg.header

                # 네 꼭짓점 좌표 생성
                points = [
                    (x, y),
                    (x + w, y),
                    (x + w, y + h),
                    (x, y + h)
                ]

                for px, py in points:
                    point = Point32()
                    point.x = float(px)
                    point.y = float(py)
                    point.z = 0.0
                    polygon_msg.polygon.points.append(point)

                self.box_publisher.publish(polygon_msg)

def main(args=None):
    rclpy.init(args=args)
    node = RedObjectNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()