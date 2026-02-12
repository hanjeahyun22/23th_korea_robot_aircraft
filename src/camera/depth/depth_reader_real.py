#!/usr/bin/env python3
# -*- coding: utf-8 -*-

"""
DepthAGLFastManual — 2× ROI 지원 버전
- /imu/data 쿼터니언 + Z16 depth로 AGL(지면까지 수직거리) 추정
- fx, fy, cx, cy는 파라미터로 직접 지정(CameraInfo 미사용)
- ROI/stride로 부하 최소화
- ROI #1은 기존과 동일, ROI #2를 선택적으로 추가 발행(out_topic2)
"""

from collections import deque
from typing import Optional, List

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy
from sensor_msgs.msg import Image, Imu
from std_msgs.msg import Float32
from cv_bridge import CvBridge


class ROITrack:
    """각 ROI 별로 그리드/퍼블리셔/버퍼를 관리"""
    def __init__(self, node: Node, name: str,
                 x0: int, y0: int, x1: int, y1: int, stride: int,
                 fx: float, fy: float, cx: float, cy: float,
                 out_topic: str, use_median: bool, temporal_window: int,
                 qos: QoSProfile):
        self.name = name
        self.x0, self.y0, self.x1, self.y1, self.stride = x0, y0, x1, y1, stride

        # precompute projection grid for this ROI
        u = np.arange(self.x0 + 0.5, self.x1, self.stride, dtype=np.float32)
        v = np.arange(self.y0 + 0.5, self.y1, self.stride, dtype=np.float32)
        uu, vv = np.meshgrid(u, v, indexing='xy')
        self.xg = (uu - cx) / fx
        self.yg = (vv - cy) / fy
        self.roi_slice = np.s_[self.y0:self.y1:self.stride, self.x0:self.x1:self.stride]

        # ROS pub + smoothing buffers
        self.pub = node.create_publisher(Float32, out_topic, qos)
        self.use_median = bool(use_median)
        self.median_buf = deque(maxlen=max(1, int(temporal_window)))
        self.last_pub_ns = 0
        self.last_value: Optional[float] = None

    def publish_with_rate(self, node: Node, period_ns: int, value_m: float):
        now_ns = node.get_clock().now().nanoseconds
        if now_ns - self.last_pub_ns > period_ns:
            self.pub.publish(Float32(data=float(value_m)))
            self.last_pub_ns = now_ns
            self.last_value = float(value_m)


class DepthAGLFastManual(Node):
    def __init__(self):
        super().__init__('depth_agl_fast_manual')

        # ---------------------- Parameters ----------------------
        self.declare_parameter('depth_topic', '/camera/depth_camera/depth/image_rect_raw')
        self.declare_parameter('imu_topic', '/imu/data')
        self.declare_parameter('out_topic', '/depth_length_info')

        # 640x480 기준 intrinsics (원하는 값으로 덮어쓰기 가능)
        self.declare_parameter('fx', 387.020812988281)
        self.declare_parameter('fy', 387.020812988281)
        self.declare_parameter('cx', 320.284362792969)
        self.declare_parameter('cy', 239.217300415039)

        # ROI #1 (기본값: 왼쪽-중단 띠)
        self.declare_parameter('roi_x0', 280)
        self.declare_parameter('roi_y0', 200)
        self.declare_parameter('roi_x1', 360)
        self.declare_parameter('roi_y1', 240)
        self.declare_parameter('stride', 2)

        # ROI #2 (비활성 기본, 켜면 별도 토픽으로 발행)
        self.declare_parameter('roi2_enabled', True)
        self.declare_parameter('roi2_x0',280)
        self.declare_parameter('roi2_y0', 240)
        self.declare_parameter('roi2_x1', 360)
        self.declare_parameter('roi2_y1', 280)
        self.declare_parameter('out_topic2', '/depth_length_info_landing')

        self.declare_parameter('depth_scale', 0.001)   # mm→m
        self.declare_parameter('offset_m', 0.16)       # 카메라-기체 기준 오프셋 보정

        self.declare_parameter('publish_hz', 20)
        self.declare_parameter('use_median', True)
        self.declare_parameter('temporal_window', 5)
        self.declare_parameter('min_valid_ratio', 0.05)

        # D435i 내부 IMU vs Depth 카메라 정렬(기본: 단위행렬)
        self.declare_parameter('R_bc', [1.0, 0.0, 0.0,
                                        0.0, 1.0, 0.0,
                                        0.0, 0.0, 1.0])

        # ---------------------- Load params ---------------------
        self.depth_topic = self.get_parameter('depth_topic').value
        self.imu_topic = self.get_parameter('imu_topic').value
        out_topic1 = self.get_parameter('out_topic').value

        self.fx = float(self.get_parameter('fx').value)
        self.fy = float(self.get_parameter('fy').value)
        self.cx = float(self.get_parameter('cx').value)
        self.cy = float(self.get_parameter('cy').value)

        x0 = int(self.get_parameter('roi_x0').value)
        y0 = int(self.get_parameter('roi_y0').value)
        x1 = int(self.get_parameter('roi_x1').value)
        y1 = int(self.get_parameter('roi_y1').value)
        stride = int(self.get_parameter('stride').value)

        roi2_enabled = bool(self.get_parameter('roi2_enabled').value)
        x0_2 = int(self.get_parameter('roi2_x0').value)
        y0_2 = int(self.get_parameter('roi2_y0').value)
        x1_2 = int(self.get_parameter('roi2_x1').value)
        y1_2 = int(self.get_parameter('roi2_y1').value)
        out_topic2 = self.get_parameter('out_topic2').value

        self.depth_scale = float(self.get_parameter('depth_scale').value)
        self.offset_m = float(self.get_parameter('offset_m').value)

        self.pub_period_ns = int(1e9 / max(1.0, float(self.get_parameter('publish_hz').value)))
        self.use_median = bool(self.get_parameter('use_median').value)
        self.temporal_window = int(self.get_parameter('temporal_window').value)
        self.min_valid_ratio = float(self.get_parameter('min_valid_ratio').value)

        Rbclist = self.get_parameter('R_bc').value
        self.R_bc = np.array(Rbclist, dtype=np.float64).reshape(3, 3)

        # ---------------------- ROS setup -----------------------
        self.qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.bridge = CvBridge()
        self.create_subscription(Image, self.depth_topic, self.image_cb, self.qos)
        self.create_subscription(Imu, self.imu_topic, self.imu_cb, self.qos)

        # ------------------- ROI publishers --------------------
        self.rois: List[ROITrack] = []
        roi1 = ROITrack(self, "roi1",
                        x0, y0, x1, y1, stride,
                        self.fx, self.fy, self.cx, self.cy,
                        out_topic1, self.use_median, self.temporal_window, self.qos)
        self.rois.append(roi1)

        if roi2_enabled:
            roi2 = ROITrack(self, "roi2",
                            x0_2, y0_2, x1_2, y1_2, stride,
                            self.fx, self.fy, self.cx, self.cy,
                            out_topic2, self.use_median, self.temporal_window, self.qos)
            self.rois.append(roi2)

        # ---------------- Orientation state --------------------
        self.R_wb = np.eye(3, dtype=np.float64)
        self.have_orientation = False

        self.get_logger().info(
            f'AGL fast manual ready. depth={self.depth_topic}, imu={self.imu_topic}, outs={[p.pub.topic_name for p in self.rois]}'
        )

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
        # depth image (Z16)
        depth = self.bridge.imgmsg_to_cv2(msg, desired_encoding='passthrough')

        if not self.have_orientation:
            # 아직 자세 없음: 각 ROI는 이전값 있으면 레이트 제한으로 유지
            for roi in self.rois:
                if roi.last_value is not None:
                    roi.publish_with_rate(self, self.pub_period_ns, roi.last_value)
            return

        # 공통 회전행렬(월드←바디←카메라)
        R = self.R_wb @ self.R_bc

        for roi in self.rois:
            # 슬라이스 취득
            sub = depth[roi.roi_slice]
            if sub.size == 0:
                continue

            valid = sub > 0
            valid_count = int(valid.sum())
            if valid_count < max(1, int(sub.size * self.min_valid_ratio)):
                if roi.last_value is not None:
                    roi.publish_with_rate(self, self.pub_period_ns, roi.last_value)
                continue

            # 3D 포인트 변환 (카메라 좌표)
            Z = sub[valid].astype(np.float32) * np.float32(self.depth_scale)
            X_cam = roi.xg[valid] * Z
            Y_cam = roi.yg[valid] * Z
            points_cam = np.vstack((X_cam, Y_cam, Z)).T

            # 월드 좌표(ENU, Z-up). 지면까지 수직거리 = -Z_world
            points_world = points_cam @ R.T
            hv = -points_world[:, 2]
            if hv.size == 0:
                if roi.last_value is not None:
                    roi.publish_with_rate(self, self.pub_period_ns, roi.last_value)
                continue

            agl_px = float(np.median(hv)) if roi.use_median else float(hv.mean())
            agl_out = agl_px - self.offset_m

            if roi.use_median and roi.median_buf.maxlen > 1:
                roi.median_buf.append(agl_out)
                agl_out = float(np.median(np.fromiter(roi.median_buf, dtype=np.float32)))

            roi.publish_with_rate(self, self.pub_period_ns, agl_out)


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
