#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
DepthAGLFastManual — 최소 오버헤드 버전 (CameraInfo 미사용, 사용자 제공 intrinsics 사용)
- /imu/data의 쿼터니언 + Z16 depth로 AGL(지면까지 수직거리) 추정
- fx, fy, cx, cy는 파라미터로 직접 지정 (CameraInfo 구독/확인 코드 없음)
- 연산은 완전 벡터화, float32 사용, ROI/stride로 부하 최소화
"""

from collections import deque
from typing import Optional

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Float32
from cv_bridge import CvBridge


class DepthAGLFastManual(Node):
    def __init__(self):
        super().__init__('depth_agl_fast_manual')

        # ---------------------- Parameters ----------------------
        self.declare_parameter('depth_topic', '/camera/depth_camera/depth/image_rect_raw')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('out_topic', '/depth_length_info')

        # 640x480 해상도 기준 Intrinsics
        self.declare_parameter('fx', 387.020812988281)
        self.declare_parameter('fy', 387.020812988281)
        self.declare_parameter('cx', 320.284362792969)
        self.declare_parameter('cy', 239.217300415039)

        self.declare_parameter('roi_x0', 0)
        self.declare_parameter('roi_y0', 100)
        self.declare_parameter('roi_x1', 320)
        self.declare_parameter('roi_y1', 340)
        self.declare_parameter('stride', 2)

        self.declare_parameter('depth_scale', 0.001)
        self.declare_parameter('offset_m', 0.16)

        self.declare_parameter('publish_hz', 20)
        self.declare_parameter('use_median', True)
        self.declare_parameter('temporal_window', 5)
        self.declare_parameter('min_valid_ratio', 0.05)

        # [수정 1] R_bc는 카메라 내부 IMU와 Depth 센서의 관계이므로, 단위행렬이 맞습니다.
        self.declare_parameter('R_bc', [1.0, 0.0, 0.0,  0.0, 1.0, 0.0,  0.0, 0.0, 1.0])

        # ---------------------- Load params ---------------------
        self.depth_topic = self.get_parameter('depth_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        self.out_topic = self.get_parameter('out_topic').value

        self.fx = float(self.get_parameter('fx').value)
        self.fy = float(self.get_parameter('fy').value)
        self.cx = float(self.get_parameter('cx').value)
        self.cy = float(self.get_parameter('cy').value)

        self.x0 = int(self.get_parameter('roi_x0').value)
        self.y0 = int(self.get_parameter('roi_y0').value)
        self.x1 = int(self.get_parameter('roi_x1').value)
        self.y1 = int(self.get_parameter('roi_y1').value)
        self.stride = int(self.get_parameter('stride').value)

        self.depth_scale = float(self.get_parameter('depth_scale').value)
        self.offset_m = float(self.get_parameter('offset_m').value)

        self.pub_period_ns = int(1e9 / max(1.0, float(self.get_parameter('publish_hz').value)))
        self.use_median = bool(self.get_parameter('use_median').value)
        self.temporal_window = int(self.get_parameter('temporal_window').value)
        self.min_valid_ratio = float(self.get_parameter('min_valid_ratio').value)

        Rbclist = self.get_parameter('R_bc').value
        self.R_bc = np.array(Rbclist, dtype=np.float64).reshape(3,3)

        # ---------------------- ROS setup -----------------------
        self.qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Float32, self.out_topic, self.qos)
        self.create_subscription(Image, self.depth_topic, self.image_cb, self.qos)
        self.create_subscription(Imu, self.imu_topic, self.imu_cb, self.qos)

        # ------------------- Precompute grid --------------------
        self._rebuild_grid()
        self.R_wb = np.eye(3, dtype=np.float64)
        self.have_orientation = False

        self.median_buf = deque(maxlen=max(1, self.temporal_window))
        self.last_pub_ns = 0
        self.last_value: Optional[float] = None

        self.get_logger().info(
            f'AGL fast manual ready. depth={self.depth_topic}, imu={self.imu_topic}, out={self.out_topic}'
        )

    def _rebuild_grid(self):
        u = np.arange(self.x0 + 0.5, self.x1, self.stride, dtype=np.float32)
        v = np.arange(self.y0 + 0.5, self.y1, self.stride, dtype=np.float32)
        uu, vv = np.meshgrid(u, v, indexing='xy')
        self.xg = (uu - self.cx) / self.fx
        self.yg = (vv - self.cy) / self.fy
        self.roi_slice = np.s_[self.y0:self.y1:self.stride, self.x0:self.x1:self.stride]

    def imu_cb(self, msg: Imu):
        q = msg.orientation
        x, y, z, w = q.x, q.y, q.z, q.w
        n = x*x + y*y + z*z + w*w
        if n > 0.0:
            s = 2.0 / n
            xx, yy, zz = x*x*s, y*y*s, z*z*s
            xy, xz, yz = x*y*s, x*z*s, y*z*s
            wx, wy, wz = w*x*s, w*y*s, w*z*s
            self.R_wb = np.array([
                [1.0 - (yy + zz), xy - wz,        xz + wy       ],
                [xy + wz,         1.0 - (xx + zz), yz - wx       ],
                [xz - wy,         yz + wx,         1.0 - (xx + yy)]
            ], dtype=np.float64)
            self.have_orientation = True

    def image_cb(self, msg: Image):
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')
        roi = depth[self.roi_slice]
        if roi.size == 0:
            return

        valid = roi > 0
        valid_count = int(valid.sum())
        if valid_count < max(1, int(roi.size * self.min_valid_ratio)):
            if self.last_value is not None:
                self.publish_with_rate(self.last_value)
            return

        if not self.have_orientation:
            if self.last_value is not None:
                self.publish_with_rate(self.last_value)
            return

        # 3D 포인트 직접 변환 방식
        Z = roi[valid].astype(np.float32) * np.float32(self.depth_scale)
        X_cam = self.xg[valid] * Z
        Y_cam = self.yg[valid] * Z
        Z_cam = Z
        
        points_cam = np.vstack((X_cam, Y_cam, Z_cam)).T

        R = self.R_wb @ self.R_bc
        points_world = points_cam @ R.T

        # [수정 2] 월드 좌표계(ENU, Z-up)에서 지면의 Z좌표는 음수이므로, -1을 곱해 양수인 고도로 변환합니다.
        hv = -points_world[:, 2]

        if hv.size == 0:
            if self.last_value is not None:
                self.publish_with_rate(self.last_value)
            return

        agl_px = float(np.median(hv)) if self.use_median else float(hv.mean())

        agl_out = agl_px - self.offset_m
        if self.use_median and self.median_buf.maxlen > 1:
            self.median_buf.append(agl_out)
            agl_out = float(np.median(np.fromiter(self.median_buf, dtype=np.float32)))

        self.publish_with_rate(agl_out)

    def publish_with_rate(self, value_m: float):
        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self.last_pub_ns > self.pub_period_ns:
            self.pub.publish(Float32(data=float(value_m)))
            self.last_pub_ns = now_ns
            self.last_value = float(value_m)


def main(args=None):
    rclpy.init(args=args)
    node = DepthAGLFastManual()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()