#!/usr/bin/env python3
import cv2, numpy as np
import time, os, datetime
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class DepthCameraViewer(Node):
    def __init__(self):
        super().__init__('depth_camera_viewer')
        self.bridge = CvBridge()

        # ---------- Parameters ----------
        self.declare_parameter('color_topic', '/camera/depth_camera/color/image_raw')
        self.declare_parameter('depth_topic', '/camera/depth_camera/depth/image_rect_raw')  # 정렬된 깊이(표시는 안 함)
        self.declare_parameter('depth_min_m', 0.3)
        self.declare_parameter('depth_max_m', 6.0)

        # 녹화 옵션 (컬러만 저장) — 실행 즉시 시작
        self.declare_parameter('record_color', True)   # ← 기본 True: 실행과 동시에 녹화 시작
        self.declare_parameter('record_fps', 30.0)
        self.declare_parameter('record_path', '~/video/marker_recording')  # 디렉토리·확장자 없는 경로도 OK
        self.declare_parameter('record_codec', 'mp4v') # 기본 mp4v (실패시 자동 XVID.avi 폴백)

        self.color_topic = self.get_parameter('color_topic').value
        self.depth_topic = self.get_parameter('depth_topic').value
        self.dmin = float(self.get_parameter('depth_min_m').value)
        self.dmax = float(self.get_parameter('depth_max_m').value)

        self.record_on = bool(self.get_parameter('record_color').value)
        self.record_fps = float(self.get_parameter('record_fps').value)
        self.record_path_cfg = self.get_parameter('record_path').value or ''
        self.record_codec_cfg = (self.get_parameter('record_codec').value or 'mp4v').lower()

        # ---------- 창 표시(컬러만) ----------
        self.show = True
        try:
            cv2.namedWindow('D435 Color', cv2.WINDOW_NORMAL)
        except Exception:
            self.get_logger().warn("OpenCV GUI를 만들 수 없습니다. (DISPLAY/Wayland 확인)")
            self.show = False

        # FPS 상태(원하면 로깅용으로만 유지)
        self._c_last = None
        self._c_hist = deque(maxlen=60)

        # VideoWriter 상태(컬러만)
        self._writer = None
        self._writer_path = None
        self._writer_size = None  # (w, h)

        self.create_subscription(Image, self.color_topic, self.on_color, qos_profile_sensor_data)
        # 깊이는 구독만 해두고 화면/녹화는 안 함 (원하면 주석 해제해 로깅만 사용)
        # self.create_subscription(Image, self.depth_topic, self.on_depth, qos_profile_sensor_data)

        self.get_logger().info(
            "Viewer subscribing:\n"
            f"  color: {self.color_topic}\n"
            f"  record_color={self.record_on}, record_fps={self.record_fps}, codec={self.record_codec_cfg}\n"
            f"  show_window={self.show}"
        )

    # ---------- 내부 유틸 (녹화 경로/뱃지) ----------
    def _timestamp(self):
        return datetime.datetime.now().strftime("%Y%m%d_%H%M%S")

    def _resolve_output_path(self, preferred_ext: str) -> str:
        """
        record_path가 디렉토리거나 확장자가 없으면
        d435_color_<ts>.<ext> 형태로 생성.
        """
        raw = os.path.expanduser(self.record_path_cfg.strip())
        if not raw:
            base_dir = os.path.expanduser("~/Videos")
            os.makedirs(base_dir, exist_ok=True)
            return os.path.join(base_dir, f"d435_color_{self._timestamp()}.{preferred_ext}")

        # 디렉토리인 경우
        if raw.endswith(os.sep) or os.path.isdir(raw):
            os.makedirs(raw, exist_ok=True)
            return os.path.join(raw, f"d435_color_{self._timestamp()}.{preferred_ext}")

        # 파일인데 확장자가 없는 경우
        root, ext = os.path.splitext(raw)
        if ext == '':
            os.makedirs(os.path.dirname(root) or '.', exist_ok=True)
            return f"{root}_{self._timestamp()}.{preferred_ext}"

        # 파일 + 확장자 지정된 경우
        os.makedirs(os.path.dirname(raw) or '.', exist_ok=True)
        return raw

    def _init_writer_if_needed(self, frame_bgr):
        """필요 시 VideoWriter 초기화(컬러 프레임 사이즈 기반)"""
        if self._writer is not None:
            return True
        if not self.record_on:
            return False

        h, w = frame_bgr.shape[:2]
        self._writer_size = (w, h)

        codec = self.record_codec_cfg
        # 첫 시도: 지정 코덱/확장자 mp4
        path = self._resolve_output_path('mp4')
        fourcc = cv2.VideoWriter_fourcc(*codec.upper())
        writer = cv2.VideoWriter(path, fourcc, self.record_fps, (w, h))
        if writer.isOpened():
            self._writer = writer
            self._writer_path = path
            self.get_logger().info(f"Recording COLOR -> {path} ({codec}, {self.record_fps}fps, {w}x{h})")
            return True

        # 폴백: XVID + avi
        alt_path = self._resolve_output_path('avi')
        fourcc = cv2.VideoWriter_fourcc(*'XVID')
        writer = cv2.VideoWriter(alt_path, fourcc, self.record_fps, (w, h))
        if writer.isOpened():
            self._writer = writer
            self._writer_path = alt_path
            self.get_logger().warn(f"코덱 {codec} 실패 → XVID로 폴백: {alt_path}")
            return True

        self.get_logger().error("VideoWriter 초기화 실패(코덱/경로 권한/디스플레이 드라이버 확인)")
        return False

    def _release_writer(self):
        if self._writer is not None:
            try:
                self._writer.release()
            except Exception:
                pass
            self.get_logger().info(f"Recording saved: {self._writer_path}")
            self._writer = None
            self._writer_path = None
            self._writer_size = None

    def _draw_rec_badge(self, img, org=(8, 30)):
        """녹화 중 배지(빨간 ●REC) — HUD 없이 최소 표시"""
        x, y = org
        cv2.circle(img, (x + 10, y), 7, (0, 0, 255), -1)
        cv2.putText(img, "REC", (x + 25, y + 5),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 255), 2, cv2.LINE_AA)

    # ---------- 콜백: 컬러 ----------
    def on_color(self, msg: Image):
        # FPS 계산(원하면 로그나 디버깅용으로 사용)
        now = time.perf_counter()
        if self._c_last is None:
            c_fps_inst = 0.0
        else:
            dt = now - self._c_last
            c_fps_inst = (1.0 / dt) if dt > 0 else 0.0
        self._c_last = now
        self._c_hist.append(c_fps_inst)

        # 이미지
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')

        # 녹화 켜져 있으면 writer 초기화 후 기록
        if self.record_on and self._init_writer_if_needed(img):
            # 사이즈 불일치 방지
            if self._writer_size == (img.shape[1], img.shape[0]):
                self._writer.write(img)
            else:
                resized = cv2.resize(img, self._writer_size, interpolation=cv2.INTER_AREA)
                self._writer.write(resized)

        # 화면 표시(최소 표시 + REC 배지)
        if self.show:
            vis = img.copy()
            if self.record_on and self._writer is not None:
                self._draw_rec_badge(vis, org=(8, 30))
            cv2.imshow('D435 Color', vis)
            # 'q' 누르면 종료
            if (cv2.waitKey(1) & 0xFF) == ord('q'):
                # 노드를 안전 종료 → destroy_node()에서 파일 저장
                rclpy.shutdown()

    # ---------- (선택) 콜백: 깊이 ----------
    def on_depth(self, msg: Image):
        # 현재는 표시/녹화 안 함. 필요시 로깅·디버깅용으로만 유지 가능
        pass

    def destroy_node(self):
        try:
            self._release_writer()  # 종료 시 자동 저장
            if self.show:
                try:
                    cv2.destroyWindow('D435 Color')
                except Exception:
                    pass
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
