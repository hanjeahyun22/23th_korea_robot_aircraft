import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import PolygonStamped, Point32
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile
from ultralytics import YOLO
import cv2
import numpy as np

class YoloNode(Node):
    def __init__(self):
        super().__init__('yolo_node')

        self.bridge = CvBridge()
        self.enabled = False
        self.model = YOLO("yolo11n.pt")  # YOLO 모델 경로 (weights)

        qos_profile = QoSProfile(depth=10)

        # 이미지 구독
        self.subscription = self.create_subscription(
            Image,
            '/camera/image',
            self.image_callback,
            qos_profile
        )

        # 모드 구독
        self.mode_sub = self.create_subscription(
            String,
            '/vision/mode',
            self.mode_callback,
            10
        )

        # 박스 퍼블리셔
        self.box_publisher = self.create_publisher(
            PolygonStamped,
            '/vision/yolo/boxes',
            10
        )

        self.get_logger().info('YOLO node initialized.')

    def mode_callback(self, msg: String):
        self.enabled = (msg.data.lower() == 'yolo')

    def image_callback(self, msg: Image):
        if not self.enabled:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Error converting image: {e}')
            return

        # YOLO 검출
        results = self.model.predict(cv_image, verbose=False)

        for result in results:
            for box in result.boxes:
                x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())  # xmin, ymin, xmax, ymax

                polygon_msg = PolygonStamped()
                polygon_msg.header = msg.header

                # 네 꼭짓점 좌표 생성
                points = [
                    (x1, y1),
                    (x2, y1),
                    (x2, y2),
                    (x1, y2)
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
    node = YoloNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()