#!/usr/bin/env python3
import os
import re
import glob
import time
import subprocess
from collections import deque
from rclpy.qos import qos_profile_sensor_data
import cv2
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge


class DownwardCamNode(Node):
    def __init__(self):
        super().__init__('downward_cam_node')

        # 파라미터
        self.declare_parameter('device_path', '/dev/video6')
        self.declare_parameter('device_index', 6)
        self.declare_parameter('show_window', True)
        self.declare_parameter('window_name', 'Downward Camera')

        # 자동 선택 관련(추가)
        self.declare_parameter('auto_select', False)
        self.declare_parameter('preferred_device_name', 'UC60 Video')

        dev_path = self.get_parameter('device_path').get_parameter_value().string_value
        dev_idx  = int(self.get_parameter('device_index').value)
        self.show = bool(self.get_parameter('show_window').value)
        self.win  = self.get_parameter('window_name').get_parameter_value().string_value
        auto      = bool(self.get_parameter('auto_select').value)
        pref_name = self.get_parameter('preferred_device_name').get_parameter_value().string_value

        self.publisher_ = self.create_publisher(Image, '/downward_camera/image_raw', 1)
        self.bridge = CvBridge()

        # ─────────────────────────────────────────────
        # 자동 선택: UC60 Video의 "첫 번째 /dev/videoN" 고르기
        # ─────────────────────────────────────────────
        if auto:
            auto_path = self._autodetect_v4l_device(pref_name)
            if auto_path:
                dev_path = auto_path
                self.get_logger().info(f'[AUTO] {pref_name} → {dev_path} 선택')
            else:
                self.get_logger().warn(f'[AUTO] "{pref_name}" 장치를 찾지 못했습니다. '
                                       f'파라미터 device_path/index를 사용합니다.')

        # 장치 열기 (경로 우선)
        if dev_path and os.path.exists(dev_path):
            self.get_logger().info(f'Using device_path: {dev_path}')
            self.cap = cv2.VideoCapture(dev_path, cv2.CAP_V4L2)
        else:
            self.get_logger().info(f'Using device_index: {dev_idx}')
            self.cap = cv2.VideoCapture(dev_idx, cv2.CAP_V4L2)

        if not self.cap.isOpened():
            raise RuntimeError("하방 카메라가 작동하지 않습니다. (장치 오픈 실패)")

        # 기본 캡처 세팅
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
        self.cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        self.cap.set(cv2.CAP_PROP_FOCUS, 0)
        self.cap.set(cv2.CAP_PROP_AUTO_WB, 0)
        self.cap.set(cv2.CAP_PROP_WB_TEMPERATURE, 5200)
        self.cap.set(cv2.CAP_PROP_FPS, 30)

        fps = self.cap.get(cv2.CAP_PROP_FPS) or 30.0
        if fps < 1:
            fps = 30.0

        # 창 생성
        if self.show:
            try:
                cv2.namedWindow(self.win, cv2.WINDOW_NORMAL)
            except Exception:
                self.get_logger().warn("OpenCV GUI를 만들 수 없습니다. (DISPLAY 확인)")
                self.show = False

        # FPS 상태
        self._fps_last = None
        self._fps_hist = deque(maxlen=60)

        # 타이머 시작
        self.timer = self.create_timer(1.0 / fps, self.publish_frame)
        self.get_logger().info(f"하방 카메라 작동... (FPS={fps})")

    # ─────────────────────────────────────────────
    # 자동 선택 헬퍼들
    # ─────────────────────────────────────────────
    def _autodetect_v4l_device(self, preferred_name: str):
        """
        preferred_name(예:'UC60 Video')을 포함하는 장치의 '가장 작은 /dev/videoN' 경로를 반환.
        1) /dev/v4l/by-id  →  2) /sys/class/video4linux  →  3) v4l2-ctl 파싱
        실패 시 None
        """
        # 1) by-id 심볼릭 링크
        path = self._find_by_id(preferred_name)
        if path:
            return path

        # 2) sysfs name 파일
        path = self._find_by_sysfs(preferred_name)
        if path:
            return path

        # 3) v4l2-ctl --list-devices 파싱
        path = self._find_by_v4l2ctl(preferred_name)
        if path:
            return path

        return None

    def _find_by_id(self, preferred_name: str):
        try:
            cands = []
            for p in glob.glob('/dev/v4l/by-id/*'):
                base = os.path.basename(p).lower()
                if preferred_name.lower() in base:
                    real = os.path.realpath(p)
                    m = re.search(r'/dev/video(\d+)$', real)
                    if m and os.path.exists(real):
                        cands.append((int(m.group(1)), real))
            if cands:
                cands.sort(key=lambda x: x[0])  # videoN 작은 것 우선
                return cands[0][1]
        except Exception:
            pass
        return None

    def _find_by_sysfs(self, preferred_name: str):
        try:
            cands = []
            for vpath in glob.glob('/sys/class/video4linux/video*'):
                name_file = os.path.join(vpath, 'name')
                if not os.path.exists(name_file):
                    continue
                with open(name_file, 'r', encoding='utf-8', errors='ignore') as f:
                    nm = f.read().strip()
                if preferred_name.lower() in nm.lower():
                    m = re.search(r'video(\d+)$', vpath)
                    if m:
                        idx = int(m.group(1))
                        cands.append((idx, f'/dev/video{idx}'))
            if cands:
                cands.sort(key=lambda x: x[0])
                return cands[0][1]
        except Exception:
            pass
        return None

    def _find_by_v4l2ctl(self, preferred_name: str):
        try:
            out = subprocess.check_output(['v4l2-ctl', '--list-devices'], text=True, stderr=subprocess.STDOUT)
        except Exception:
            return None

        # 블록 단위 파싱
        block = []
        for line in out.splitlines():
            if line.strip() == '':
                # 블록 종료
                path = self._parse_block_for_device(block, preferred_name)
                if path:
                    return path
                block = []
            else:
                block.append(line)
        # 마지막 블록 체크
        path = self._parse_block_for_device(block, preferred_name)
        return path

    def _parse_block_for_device(self, lines, preferred_name):
        """
        v4l2-ctl 블록(헤더 + 들여쓰기 경로들)에서 preferred_name이 있으면
        첫 번째 '/dev/videoN' 반환
        """
        if not lines:
            return None
        header = lines[0].lower()
        if preferred_name.lower() not in header:
            return None
        for ln in lines[1:]:
            ln = ln.strip()
            m = re.match(r'^/dev/video(\d+)$', ln)
            if m:
                return ln
        return None

    # ─────────────────────────────────────────────

    def _overlay_fps(self, frame, inst_fps: float, avg_fps: float):
        text = f"FPS {inst_fps:4.1f}  |  AVG {avg_fps:4.1f}"
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)
        cv2.rectangle(frame, (8, 8), (8 + tw + 10, 8 + th + 10), (0, 0, 0), -1)
        cv2.putText(frame, text, (13, 8 + th + 2),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)

    def publish_frame(self):
        ok, frame = self.cap.read()
        if not ok:
            self.get_logger().warn("하방 카메라 프레임을 인식할 수 없습니다.")
            return

        # FPS 계산
        now = time.perf_counter()
        if self._fps_last is None:
            inst_fps = 0.0
        else:
            dt = now - self._fps_last
            inst_fps = (1.0 / dt) if dt > 0 else 0.0
        self._fps_last = now
        self._fps_hist.append(inst_fps)
        avg_fps = (sum(self._fps_hist) / len(self._fps_hist)) if self._fps_hist else 0.0

        if self.show:
            self._overlay_fps(frame, inst_fps, avg_fps)
            cv2.imshow(self.win, frame)
            cv2.waitKey(1)

        self.publisher_.publish(self.bridge.cv2_to_imgmsg(frame, "bgr8"))

    def destroy_node(self):
        try:
            if hasattr(self, 'cap') and self.cap is not None:
                self.cap.release()
            if self.show:
                cv2.destroyWindow(self.win)
        finally:
            super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DownwardCamNode()
        rclpy.spin(node)
    except Exception as e:
        if node is not None:
            node.get_logger().error(str(e))
        else:
            print(f'[downward_cam_node] {e}')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
