import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class DepthCameraRouter(Node):
    def __init__(self):
        super().__init__('depth_camera_router_node')

        self.bridge = CvBridge()
        self.publisher = self.create_publisher(Image, '/depth_camera/image', 10)

        # 현재는 실제 depth 카메라가 없으므로 시뮬레이션 전용
        self.get_logger().info('카메라가 감지되지 않아 시뮬레이션 모드로 전환합니다.')

        self.sub_sim = self.create_subscription(
            Image,
            '/world/map/model/iris/model/iris_with_standoffs/link/depth_camera_link/sensor/depth_camera/depth_image',
            self.sim_callback,
            10
        )

    def sim_callback(self, msg):
        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = DepthCameraRouter()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()