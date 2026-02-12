import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import PolygonStamped, Point32
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile
import cv2
import numpy as np

class CircleDetectorNode(Node):
    def __init__(self):
        super().__init__('circle_node')

        self.bridge = CvBridge()
        self.enabled = False  # Vision Manager에서 "circle" 모드일 때만 동작

        qos_profile = QoSProfile(depth=10)

        # 이미지 수신
        self.subscription = self.create_subscription(
            Image,
            '/camera/depth_camera/color/image_raw',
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
            '/vision/circle/boxes',
            10
        )

        self.get_logger().info('CircleDetectorNode initialized.')

    def mode_callback(self, msg: String):
        self.enabled = (msg.data.lower() == 'circle')
        # self.get_logger().info(f"[Mode] CircleDetectorNode enabled: {self.enabled}")

    def image_callback(self, msg: Image):
        if not self.enabled:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Error converting image: {e}')
            return

        # 그레이스케일 변환 및 블러 처리
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        blurred = cv2.GaussianBlur(gray, (9, 9), 2)

        # 허프 원 검출
        circles = cv2.HoughCircles(
            blurred,
            cv2.HOUGH_GRADIENT,
            dp=1.2,
            minDist=30,
            param1=100,
            param2=80,
            minRadius=10,
            maxRadius=0
        )

        best_circle = None
        best_score = -1

        if circles is not None:
            circles = np.uint16(np.around(circles[0, :]))

            for (x, y, r) in circles:
                mask = np.zeros_like(gray)
                cv2.circle(mask, (x, y), r, 255, -1)
                contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)

                if len(contours) == 0:
                    continue

                cnt = contours[0]
                area = cv2.contourArea(cnt)
                perimeter = cv2.arcLength(cnt, True)
                if perimeter == 0:
                    continue

                circularity = 4 * np.pi * area / (perimeter ** 2)

                if circularity > best_score:
                    best_score = circularity
                    best_circle = (x, y, r)

        if best_circle is not None:
            x, y, r = map(int, best_circle)
            # 바운딩 박스 좌표 계산
            x1, y1 = x - r, y - r
            x2, y2 = x + r, y + r

            polygon_msg = PolygonStamped()
            polygon_msg.header = msg.header

            points = [
                (x1, y1),
                (x2, y1),
                (x2, y2),
                (x1, y2)
            ]

            for px, py in points:
                pt = Point32()
                pt.x = float(px)
                pt.y = float(py)
                pt.z = 0.0
                polygon_msg.polygon.points.append(pt)

            self.box_publisher.publish(polygon_msg)

def main(args=None):
    rclpy.init(args=args)
    node = CircleDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()