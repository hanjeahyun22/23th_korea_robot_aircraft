import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
import os
from datetime import datetime
from pathlib import Path


class VideoSaverNode(Node):
    def __init__(self):
        super().__init__('video_saver_node')
        self.bridge = CvBridge()

        self.video_writer = None
        self.fps = 30
        self.frame_size = None
        self.fourcc = cv2.VideoWriter_fourcc(*'MJPG')

        # /home/rec 폴더로 경로 설정
        desktop_path = Path.home() / 'rec'
        desktop_path.mkdir(parents=True, exist_ok=True)

        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.output_path = str(desktop_path / f'{timestamp}.avi')

        self.subscription = self.create_subscription(
            Image,
            '/camera/processed_image',
            self.image_callback,
            10
        )

        self.get_logger().info(f"VideoSaverNode initialized. Saving to {self.output_path}")

    def image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception as e:
            self.get_logger().error(f'Failed to convert image: {e}')
            return

        if self.video_writer is None:
            height, width, _ = frame.shape
            self.frame_size = (width, height)
            self.video_writer = cv2.VideoWriter(self.output_path, self.fourcc, self.fps, self.frame_size)
            self.get_logger().info(f'Video writer started: {self.output_path}')

        self.video_writer.write(frame)

    def destroy_node(self):
        if self.video_writer is not None:
            self.video_writer.release()
            self.get_logger().info(f'Video saved to: {self.output_path}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VideoSaverNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()