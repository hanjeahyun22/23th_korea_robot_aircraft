import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from geometry_msgs.msg import PolygonStamped, Point32, PoseStamped
from cv_bridge import CvBridge
from rclpy.qos import QoSProfile
import cv2
import numpy as np

# ArUco 딕셔너리 설정 (AprilTag 36h10 사용)
aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h10)
parameters = cv2.aruco.DetectorParameters()

# 마커 한 변 길이 (미터 단위)
marker_length = 0.50  # 50 cm

# 카메라 파라미터 (예시 값: 반드시 실제 값으로 교체 필요)
camera_matrix = np.array([
    [179.52,     0, 320],
    [    0, 179.52, 240],
    [    0,     0,   1]
], dtype=np.float64)
dist_coeffs = np.zeros((5,))  # 왜곡 없음 가정

class ArucoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')

        self.bridge = CvBridge()
        self.enabled = False

        qos_profile = QoSProfile(depth=10)

        self.subscription = self.create_subscription(
            Image,
            '/camera/image',
            self.image_callback,
            qos_profile
        )

        self.mode_sub = self.create_subscription(
            String,
            '/vision/mode',
            self.mode_callback,
            10
        )

        self.box_publisher = self.create_publisher(
            PolygonStamped,
            '/vision/aruco/boxes',
            10
        )

        self.pose_publisher = self.create_publisher(
            PoseStamped,
            '/vision/aruco/pose',
            10
        )

        self.get_logger().info('ArucoNode initialized.')

    def mode_callback(self, msg: String):
        self.enabled = (msg.data.lower() == 'aruco')

    def image_callback(self, msg: Image):
        if not self.enabled:
            return

        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Error converting image: {e}')
            return

        corners, ids, _ = cv2.aruco.detectMarkers(cv_image, aruco_dict, parameters=parameters)

        if ids is not None:
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                corners, marker_length, camera_matrix, dist_coeffs)

            for i in range(len(ids)):
                # 바운딩 박스 publish
                polygon_msg = PolygonStamped()
                polygon_msg.header = msg.header
                for pt in corners[i][0]:  # corners[i]: shape (1, 4, 2)
                    point = Point32(x=float(pt[0]), y=float(pt[1]), z=0.0)
                    polygon_msg.polygon.points.append(point)
                self.box_publisher.publish(polygon_msg)

                # 3D Pose publish
                tvec = tvecs[i][0]  # (x, y, z)
                rvec = rvecs[i][0]  # 회전 벡터 (Rodrigues)

                # 회전 행렬 → 쿼터니언 변환
                R, _ = cv2.Rodrigues(rvec)
                quat = self.rotation_matrix_to_quaternion(R)

                pose_msg = PoseStamped()
                pose_msg.header = msg.header
                pose_msg.pose.position.x = tvec[0]
                pose_msg.pose.position.y = tvec[1]
                pose_msg.pose.position.z = tvec[2]
                pose_msg.pose.orientation.x = quat[0]
                pose_msg.pose.orientation.y = quat[1]
                pose_msg.pose.orientation.z = quat[2]
                pose_msg.pose.orientation.w = quat[3]
                self.pose_publisher.publish(pose_msg)

    def rotation_matrix_to_quaternion(self, R):
        """3x3 회전 행렬 → [x, y, z, w] 쿼터니언 변환"""
        q = np.empty((4,))
        trace = np.trace(R)
        if trace > 0:
            s = 0.5 / np.sqrt(trace + 1.0)
            q[3] = 0.25 / s
            q[0] = (R[2, 1] - R[1, 2]) * s
            q[1] = (R[0, 2] - R[2, 0]) * s
            q[2] = (R[1, 0] - R[0, 1]) * s
        else:
            if R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
                s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
                q[3] = (R[2, 1] - R[1, 2]) / s
                q[0] = 0.25 * s
                q[1] = (R[0, 1] + R[1, 0]) / s
                q[2] = (R[0, 2] + R[2, 0]) / s
            elif R[1, 1] > R[2, 2]:
                s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
                q[3] = (R[0, 2] - R[2, 0]) / s
                q[0] = (R[0, 1] + R[1, 0]) / s
                q[1] = 0.25 * s
                q[2] = (R[1, 2] + R[2, 1]) / s
            else:
                s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
                q[3] = (R[1, 0] - R[0, 1]) / s
                q[0] = (R[0, 2] + R[2, 0]) / s
                q[1] = (R[1, 2] + R[2, 1]) / s
                q[2] = 0.25 * s
        return q  # [x, y, z, w]

def main(args=None):
    rclpy.init(args=args)
    node = ArucoNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()