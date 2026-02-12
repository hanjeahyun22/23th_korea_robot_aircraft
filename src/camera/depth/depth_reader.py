import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from std_msgs.msg import Float32, Float32MultiArray
import numpy as np
import cv2
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

class DepthReader(Node):
    def __init__(self):
        super().__init__('depth_reader')

        self.object_center_x = None
        self.object_center_y = None
        self.object_r_px = None
        self.depth_mean_value = None
        qos_profile = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,  # Depth가 UNKNOWN으로 나오므로, 1로 설정하는 것이 안전합니다.
            durability=QoSDurabilityPolicy.VOLATILE
        )

        self.depth_pub = self.create_publisher(Float32, '/depth_length_info', 1)

        # self.create_subscription(
        #     Image,
        #     '/depth_camera',  # 실제 토픽명에 맞게 수정 가능
        #     self.image_callback,
        #     1)
        self.create_subscription(
            Image,
            '/camera/depth_camera/depth/image_rect_raw',  # 실제 토픽명에 맞게 수정 가능
            self.image_callback,
            10)
        
        
        # self.create_subscription(Float32MultiArray, '/object_info', self.object_info_callback, 10)
        self.bridge = CvBridge()

    # def object_info_callback(self, msg: Float32MultiArray):
    #     try:
    #         self.object_center_x = msg.data[0]
    #         self.object_center_y = msg.data[1]
    #         self.object_r_px = msg.data[2]
    #     except Exception as e:
    #         self.get_logger().error(f"Failed to process object information: {e}")

    def image_callback(self, msg):
        self.get_logger().info("Depth 정보를 받고 있습니다.")
        depth_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        

        # if None not in (self.object_center_x, self.object_center_y, self.object_r_px):
        mask = np.ones_like(depth_image, dtype=bool)

        #객체 내부 부분만 False로 마스크 처리
        # x0 = int(max(self.object_center_x - self.object_r_px, 0))
        # x1 = int(min(self.object_center_x + self.object_r_px, depth_image.shape[1]))
        # y0 = int(max(self.object_center_y - self.object_r_px, 0))
        # y1 = int(min(self.object_center_y + self.object_r_px, depth_image.shape[0]))
        y0 = 120
        y1 = 480
        x0 = 0
        x1 = 640
        mask[y0:y1, x0:x1] = False

        # 유효한 값 (finite + >0)만 선택
        valid = np.isfinite(depth_image) & (depth_image > 0)

        # 객체 외부이면서 유효한 값만 선택
        final_mask = mask & valid
        depth_vals = depth_image[final_mask] - 171.0

        if len(depth_vals) > 0:
            self.depth_mean_value = np.mean(depth_vals)
            msg_out = Float32()
            msg_out.data = float(self.depth_mean_value)
            self.depth_pub.publish(msg_out)
        else:
            self.depth_mean_value = None
                
        if self.depth_mean_value is None or self.depth_mean_value == 0.0:
            self.get_logger().info("Invalid depth at center")
        else:
            self.get_logger().info(f"Depth at center (m): {self.depth_mean_value:.3f}")

def main(args=None):
    rclpy.init(args=args)
    node = DepthReader()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()