import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String, Float32
from geometry_msgs.msg import PolygonStamped, PoseStamped
import numpy as np
import cv2
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile


class CameraNode(Node):
    def __init__(self):
        super().__init__('camera_node')

        self.bridge = CvBridge()
        qos_profile = QoSProfile(depth=10)

        self.boxes = []
        self.current_mode = None
        self.box_sub = None
        self.current_distance = None
        self.current_pose = None 
        self.pose_sub = None

        self.processed_image_pub = self.create_publisher(Image, '/camera/processed_image', qos_profile)

        # 이미지 구독
        self.subscription = self.create_subscription(
            Image,
            '/camera/depth_camera/color/image_raw',
            self.image_callback,
            qos_profile
        )

        # 모드 구독
        self.mode_sub = self.create_subscription(
            String,
            '/vision/mode',
            self.mode_callback,
            qos_profile
        )

        #  거리 구독
        self.distance_sub = self.create_subscription(
            Float32,
            '/depth_camera/distance',
            self.distance_callback,
            qos_profile
        )
        
        self.get_logger().info('Camera node initialized.')

    def distance_callback(self, msg: Float32):  # 거리 콜백 함수
        self.current_distance = msg.data

    def pose_callback(self, msg: PoseStamped):
        self.current_pose = msg.pose    

    def mode_callback(self, msg: String):
        mode = msg.data.lower()
        if mode == self.current_mode:
            return

        self.current_mode = mode

        if self.box_sub is not None:
            self.destroy_subscription(self.box_sub)
            self.box_sub = None
            self.boxes = []

        if self.pose_sub:
            self.destroy_subscription(self.pose_sub)
            self.pose_sub = None
            self.current_pose = None

        if mode == 'aruco':
            self.pose_sub = self.create_subscription(
                PoseStamped,
                '/vision/aruco/pose',
                self.pose_callback,
                10
            )
            topic = '/vision/aruco/boxes'
        elif mode == 'red':
            topic = '/vision/red/boxes'
        elif mode == 'circle':
            topic = '/vision/circle/boxes'
        elif mode == 'yolo':
            topic = '/vision/yolo/boxes'
        else:
            self.get_logger().info('No valid mode selected.')
            return

        self.box_sub = self.create_subscription(
            PolygonStamped,
            topic,
            self.box_callback,
            10
        )

    def box_callback(self, msg: PolygonStamped):
        self.boxes = msg.polygon.points

    def image_callback(self, msg: Image):
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Error converting image: {e}')
            return

        height, width, _ = cv_image.shape
        img_center_x, img_center_y = width // 2, height // 2
        crosshair_size = 20
        offset_text = "No box detected"

        if self.boxes and len(self.boxes) == 4:
            pts = [(int(p.x), int(p.y)) for p in self.boxes]
            cv2.polylines(cv_image, [np.array(pts)], isClosed=True, color=(255, 0, 0), thickness=2)

            bbox_center_x = int(sum(p.x for p in self.boxes) / 4)
            bbox_center_y = int(sum(p.y for p in self.boxes) / 4)

            cv2.circle(cv_image, (bbox_center_x, bbox_center_y), 5, (255, 0, 0), -1)
            cv2.line(cv_image, (img_center_x, img_center_y), (bbox_center_x, bbox_center_y), (0, 255, 0), 2)

            dx = bbox_center_x - img_center_x
            dy = -(bbox_center_y - img_center_y)
            offset_text = f"Offset (px, py): ({dx}, {dy})"

        # 화면 중심 십자선
        cv2.line(cv_image, (img_center_x - crosshair_size, img_center_y),
                 (img_center_x + crosshair_size, img_center_y), (0, 255, 0), 2)
        cv2.line(cv_image, (img_center_x, img_center_y - crosshair_size),
                 (img_center_x, img_center_y + crosshair_size), (0, 255, 0), 2)

        # 텍스트 정보
        mode_display = f"Mode: {self.current_mode if self.current_mode else 'none'}"
        cv2.putText(cv_image, mode_display, (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.putText(cv_image, offset_text, (10, 55),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

        # 거리 정보 텍스트 표시 (우측 상단)
        if self.current_distance is not None and self.current_distance > 0 and not np.isnan(self.current_distance):
            distance_text = f"Distance: {self.current_distance:.2f} m"
        else:
            distance_text = "Distance: N/A"

        text_size, _ = cv2.getTextSize(distance_text, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
        text_width, text_height = text_size
        top_right = (width - text_width - 10, 30)

        cv2.putText(cv_image, distance_text, top_right,
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)

        # ArUco 마커 Pose/Quat 정보 (좌측 하단)
        if self.current_mode == 'aruco':
            if self.current_pose is not None:
                x = self.current_pose.position.x
                y = self.current_pose.position.y
                z = self.current_pose.position.z
                ox = self.current_pose.orientation.x
                oy = self.current_pose.orientation.y
                oz = self.current_pose.orientation.z
                ow = self.current_pose.orientation.w

                if all(np.isfinite(v) for v in [x, y, z]):
                    pose_text = f"Pose: x={x:.2f}, y={y:.2f}, z={z:.2f}"
                else:
                    pose_text = "Pose: N/A"

                if all(np.isfinite(v) for v in [ox, oy, oz, ow]):
                    quat_text = f"Quat: x={ox:.2f}, y={oy:.2f}, z={oz:.2f}, w={ow:.2f}"
                else:
                    quat_text = "Quat: N/A"
            else:
                pose_text = "Pose: N/A"
                quat_text = "Quat: N/A"

            cv2.putText(cv_image, pose_text,
                        (10, height - 40),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

            cv2.putText(cv_image, quat_text,
                        (10, height - 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        cv2.imshow("Camera View", cv_image)

        try:
            processed_msg = self.bridge.cv2_to_imgmsg(cv_image, encoding='bgr8')
            self.processed_image_pub.publish(processed_msg)
        except Exception as e:
            self.get_logger().error(f'Error converting to Image msg: {e}')

        self.boxes = []

        if cv2.waitKey(1) & 0xFF == ord('q'):
            self.get_logger().info('Shutting down camera node.')
            self.destroy_node()
            cv2.destroyAllWindows()
            rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = CameraNode()
    rclpy.spin(node)
    node.destroy_node()
    cv2.destroyAllWindows()

if __name__ == '__main__':
    main()