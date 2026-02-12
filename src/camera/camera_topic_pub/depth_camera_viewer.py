#!/usr/bin/env python3
import cv2, numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge

class DepthCameraViewer(Node):
    def __init__(self):
        super().__init__('depth_camera_viewer')
        self.bridge = CvBridge()

        # 기본 토픽(원하면 런치에서 바꿔줄 수 있음)
        self.declare_parameter('color_topic', '/camera/depth_camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/depth_camera/depth/image_rect_raw')  # 정렬된 깊이
        self.declare_parameter('depth_min_m', 0.3)
        self.declare_parameter('depth_max_m', 6.0)
        self.declare_parameter('show', True)

        self.color_topic = self.get_parameter('color_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.dmin = float(self.get_parameter('depth_min_m').value)
        self.dmax = float(self.get_parameter('depth_max_m').value)
        self.show = bool(self.get_parameter('show').value)

        if self.show:
            try:
                cv2.namedWindow('D435 Color', cv2.WINDOW_NORMAL)
                cv2.namedWindow('D435 Depth', cv2.WINDOW_NORMAL)
            except Exception:
                self.get_logger().warn("OpenCV GUI를 만들 수 없습니다. (DISPLAY 확인)")
                self.show = False

        self.create_subscription(Image, self.color_topic, self.on_color, qos_profile_sensor_data)
        self.create_subscription(Image, self.depth_topic, self.on_depth, qos_profile_sensor_data)

        self.get_logger().info(f"Viewer subscribing:\n  color: {self.color_topic}\n  depth: {self.depth_topic}")

    def on_color(self, msg: Image):
        if not self.show: return
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        cv2.imshow('D435 Color', img); cv2.waitKey(1)

    def on_depth(self, msg: Image):
        if not self.show: return
        # RealSense depth는 보통 16UC1(mm)
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough').astype(np.float32)
        depth_m = depth * 0.001
        norm = (np.clip(depth_m, self.dmin, self.dmax) - self.dmin) / (self.dmax - self.dmin + 1e-6)
        vis = (255.0 * (1.0 - norm)).astype(np.uint8)
        vis = cv2.applyColorMap(vis, cv2.COLORMAP_JET)
        cv2.imshow('D435 Depth', vis); cv2.waitKey(1)

    def destroy_node(self):
        try:
            if self.show:
                cv2.destroyWindow('D435 Color')
                cv2.destroyWindow('D435 Depth')
        finally:
            super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = DepthCameraViewer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
