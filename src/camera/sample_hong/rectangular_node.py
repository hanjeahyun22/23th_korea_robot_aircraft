import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import PolygonStamped, Point32
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile
import cv2
import numpy as np

class rectangularDetectorNode(Node):
    def __init__(self):
        super().__init__('rectangular_node')

        self.bridge = CvBridge()
        self.enabled = False  # Vision Manager에서 "rectangular" 모드일 때만 동작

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
            '/vision/rectangular/boxes',
            10
        )

        self.get_logger().info('CircleDetectorNode initialized.')

    def mode_callback(self, msg: String):
        self.enabled = (msg.data.lower() == 'rectangular')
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
        blurred = cv2.GaussianBlur(gray, (5, 5), 0)
        edges = cv2.Canny(blurred, 50, 150)

        # 허프 원 검출
        contours,_ = cv2.findContours(
            edges,
            cv2.RETR_EXTERNAL,
            cv2.CHAIN_APPROX_SIMPLE
        )

        for cnt in contours:
            # 근사화하여 꼭짓점 수 확인
            epsilon = 0.02 * cv2.arcLength(cnt, True)
            approx = cv2.approxPolyDP(cnt, epsilon, True)
            print("1")

            # 꼭짓점이 4개이고, 면적이 일정 이상이며, 볼록한 경우
            if len(approx) == 4 and cv2.contourArea(cnt) > 500 and cv2.isContourConvex(approx):
                print("2")

                cv2.drawContours(cv_image, [approx], -1, (0, 255, 0), 2)
                # cv2.imshow("Detected", cv_image)
                cv2.waitKey(1)
                
                # 사각형으로 간주
                x, y, w, h = cv2.boundingRect(approx)

                x1, y1 = x, y
                x2, y2 = x + w, y + h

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
    node = rectangularDetectorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()