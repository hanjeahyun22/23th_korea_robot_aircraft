import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import Float32
from rclpy.qos import QoSProfile
from cv_bridge import CvBridge
import cv2
import numpy as np
import matplotlib.pyplot as plt

class DepthCameraNode(Node):
    def __init__(self):
        super().__init__('depth_camera_node')

        self.bridge = CvBridge()
        qos_profile = QoSProfile(depth=10)

        self.subscription = self.create_subscription(
            Image,
            '/depth_camera/image',
            self.image_callback,
            qos_profile
        )

        self.mean_pub = self.create_publisher(
            Float32,
            '/depth_camera/distance',
            qos_profile
        )

        self.get_logger().info('Depth camera node initialized.')

        # # 그래프 초기화
        # plt.style.use('ggplot')
        # self.fig, self.ax = plt.subplots()
        # self.x_data = np.linspace(0, 10, 100)  # 0~10m, 100 bins
        # self.y_data = np.zeros_like(self.x_data)
        # self.bar_container = self.ax.bar(self.x_data, self.y_data, width=0.1, align='edge')
        # self.ax.set_xlim(0, 10)
        # self.ax.set_ylim(0, 100)
        # self.ax.set_xlabel('Distance (m)')
        # self.ax.set_ylabel('Percentage of Pixels (%)')
        # self.ax.set_title('Depth Pixel Distribution (%)')

        self.latest_depth = None
        self.text_pos = (10, 30)
        self.font = cv2.FONT_HERSHEY_SIMPLEX

    def image_callback(self, msg: Image):
        try:
            depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        except Exception as e:
            self.get_logger().error(f'Error converting depth image: {e}')
            return

        self.latest_depth = depth_image

        # # 시각화를 위한 정규화 및 컬러맵
        # depth_normalized = cv2.normalize(depth_image, None, 0, 255, cv2.NORM_MINMAX)
        # depth_normalized = depth_normalized.astype('uint8')
        # depth_inverted = 255 - depth_normalized
        # depth_colored = cv2.applyColorMap(depth_inverted, cv2.COLORMAP_JET)

        # 유효 거리 픽셀만 추출
        valid_depths = depth_image[(depth_image > 0) & (depth_image <= 10)]
        total_pixels = depth_image.size
        valid_ratio = valid_depths.size / total_pixels

        if valid_ratio < 0.05:
            # text_info = "Scene too far or mostly empty"
            # cv2.putText(depth_colored, text_info, (10, 30), self.font, 0.7, (0, 0, 255), 2)
            self.mean_pub.publish(Float32(data=float('nan')))
        elif valid_depths.size > 0:
            mean_dist = float(np.mean(valid_depths))
            std_dist = float(np.std(valid_depths))
            # text_mean = f"Mean Distance: {mean_dist:.2f} m"
            # text_std = f"Std Dev: {std_dist:.2f} m"
            # cv2.putText(depth_colored, text_mean, (10, 30), self.font, 0.7, (255, 255, 255), 2)
            # cv2.putText(depth_colored, text_std, (10, 60), self.font, 0.7, (255, 255, 255), 2)

            if np.isfinite(mean_dist):
                self.mean_pub.publish(Float32(data=mean_dist))

        # cv2.imshow("Depth Camera View", depth_colored)

        # if cv2.waitKey(1) & 0xFF == ord('q'):
        #     self.get_logger().info('Shutting down depth camera node.')
        #     cv2.destroyAllWindows()
        #     plt.close('all')
        #     self.destroy_node()
        #     rclpy.shutdown()

    def update_plot(self):
        return  # 그래프 비활성화로 인해 바로 리턴

        # if self.latest_depth is None:
        #     return

        # valid_depths = self.latest_depth[(self.latest_depth > 0) & (self.latest_depth <= 10)]
        # total_pixels = self.latest_depth.size

        # if valid_depths.size == 0:
        #     percentages = np.zeros(100)
        # else:
        #     counts, _ = np.histogram(valid_depths, bins=100, range=(0, 10))
        #     percentages = counts / total_pixels * 100  # 전체 픽셀 수 기준 퍼센트

        # for percentage, rect in zip(percentages, self.bar_container.patches):
        #     rect.set_height(percentage)

        # self.ax.set_ylim(0, max(100, percentages.max() + 5))

        # if valid_depths.size > 0:
        #     mu = np.mean(valid_depths)
        #     sigma = np.std(valid_depths)
        #     x = np.linspace(0, 10, 100)
        #     gaussian = (1 / (sigma * np.sqrt(2 * np.pi))) * np.exp(-0.5 * ((x - mu) / sigma) ** 2)
        #     gaussian_scaled = gaussian / gaussian.max() * percentages.max()

        #     if hasattr(self, 'gaussian_line'):
        #         self.gaussian_line.set_ydata(gaussian_scaled)
        #     else:
        #         self.gaussian_line, = self.ax.plot(x, gaussian_scaled, color='blue', linewidth=2)
        #         self.ax.legend()

        # self.fig.canvas.draw_idle()


def main(args=None):
    rclpy.init(args=args)
    node = DepthCameraNode()

    # plt.show(block=False)

    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.update_plot()
            # plt.pause(0.01)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    # cv2.destroyAllWindows()
    # plt.close('all')
    rclpy.shutdown()

if __name__ == '__main__':
    main()