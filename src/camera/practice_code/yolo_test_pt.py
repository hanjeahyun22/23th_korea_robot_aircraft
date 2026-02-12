#! /usr/bin/env python3
import os
import time
from collections import deque

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import Image
from cv_bridge import CvBridge, CvBridgeError

# ---- (Optional) mission utilities; keep imports flexible so script runs both as module and as script
try:
    from .kalmanfilter import Aruco_Res, euler_from_quaternion
except Exception:
    try:
        from mission.rescue_mission.kalmanfilter import Aruco_Res, euler_from_quaternion
    except Exception:
        Aruco_Res = None
        def euler_from_quaternion(*args, **kwargs):
            return (0.0, 0.0, 0.0)

try:
    from ultralytics import YOLO
except Exception as e:
    YOLO = None
    print("[WARN] ultralytics not available:", e)


class MissionNode(Node):
    """
    Rescue_test_1와 같은 메커니즘:
      - 구독은 시작시에 바로 생성(고정 QoS: RELIABLE/DEPTH=10)
      - 이미지 콜백은 최신 프레임만 저장
      - 별도 타이머(main_loop)에서 주기적으로 추론/표시/퍼블리시
    """
    def __init__(self):
        super().__init__('mission_node')

        # ---------- Parameters / Paths ----------
        self.topic_in = '/camera/depth_camera/color/image_raw'
        # self.topic_in = '/downward_camera/image_raw'   # 입력 토픽(하방 카메라)
        self.topic_out = '/camera_masked'              # 출력 토픽(미리보기 퍼블리시)
        self.model_path = '/home/pnuav/robotaircraft_23th_pnuav/src/datasets/DropOffPad/best.pt'  # YOLO 세그 모델

        # ---------- Model ----------
        if YOLO is None:
            raise RuntimeError("ultralytics가 설치되어 있지 않습니다. `pip install ultralytics` 후 재실행하세요.")
        self.model = YOLO(self.model_path, task='segment')
        self.get_logger().info(f"Loaded YOLO model: {self.model_path}")

        # ---------- Bridge / Pub ----------
        self.bridge = CvBridge()
        self.pub_vis = self.create_publisher(Image, self.topic_out, 10)

        # ---------- Subscription (rescue_test_1 스타일: 고정 QoS로 즉시 구독) ----------
        self.qos = QoSProfile(
        reliability=QoSReliabilityPolicy.BEST_EFFORT,
        history=QoSHistoryPolicy.KEEP_LAST,
        depth=1,
        durability=QoSDurabilityPolicy.VOLATILE,
        )
        qos_reliable = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        self.sub_img = self.create_subscription(Image, self.topic_in, self.on_image, self.qos)

        # ---------- GUI ----------
        self.show = True
        try:
            cv2.namedWindow("basket_mask", cv2.WINDOW_NORMAL)
        except Exception:
            self.get_logger().warn("OpenCV GUI 생성 실패 (DISPLAY/Wayland 확인)")
            self.show = False

        # ---------- Frame buffer ----------
        self.latest_frame = None
        self._first_rx_logged = False

        # ---------- Perf ----------
        self._fps_hist = deque(maxlen=60)     # 프레임 간격 기반 FPS 평균
        self._last_tick = None                # 이전 프레임 시각
        self._infer_hist = deque(maxlen=60)   # 추론 지연(ms) 평균

        # ---------- (Optional) Filters/TF ----------
        self.kalmanfilter = Aruco_Res() if Aruco_Res else None
        self.prev_long_angle_deg = None
        self.font = cv2.FONT_HERSHEY_PLAIN
        self.epoch = 0

        # ---------- Timer loop (rescue_test_1처럼 주기 처리) ----------
        self.timer = self.create_timer(0.05, self.main_loop)  # 30Hz
        self.get_logger().info("MissionNode initialized (rescue_test_1 style).")

    # --------------- Image subscription ---------------
    def on_image(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(f"cv_bridge error: {e}")
            return
        self.latest_frame = frame
        if not self._first_rx_logged:
            self.get_logger().info("✅ first image received")
            self._first_rx_logged = True

    # --------------- Helper: angle smoothing ---------------
    @staticmethod
    def _angle_norm_0_180(a: float) -> float:
        a = a % 180.0
        if a < 0:
            a += 180.0
        return a

    def _stabilize_long_angle(self, a: float, ema: float = 0.0) -> float:
        a0 = self._angle_norm_0_180(a)
        if self.prev_long_angle_deg is None:
            self.prev_long_angle_deg = a0
            return a0
        candidates = [a0, a0 + 180.0, a0 - 180.0]
        chosen = min(candidates, key=lambda x: abs(x - self.prev_long_angle_deg))
        smoothed = (1.0 - ema) * self.prev_long_angle_deg + ema * chosen if ema > 0.0 else chosen
        stabilized = self._angle_norm_0_180(smoothed)
        self.prev_long_angle_deg = stabilized
        return stabilized

    @staticmethod
    def _minarea_from_poly(poly_xy: np.ndarray):
        if poly_xy is None or len(poly_xy) < 3:
            return None
        cnt = poly_xy.astype(np.float32).reshape((-1, 1, 2))
        rect = cv2.minAreaRect(cnt)
        (cx, cy), (w, h), angle = rect
        box = cv2.boxPoints(rect).astype(np.float32)
        if w < h:
            long_angle = angle + 90.0
            long_w, long_h = h, w
        else:
            long_angle = angle
            long_w, long_h = w, h
        area = long_w * long_h
        return {
            'center': (float(cx), float(cy)),
            'long_angle_deg': float(long_angle),
            'size': (float(long_w), float(long_h)),
            'box': box,
            'area': float(area)
        }

    def _draw_hud(self, img, lines, org=(10, 30)):
        """여러 줄 텍스트를 좌상단에 표시"""
        x, y = org
        pad = 6
        lh = 22
        w = 0
        for t in lines:
            tw, th = cv2.getTextSize(t, cv2.FONT_HERSHEY_SIMPLEX, 0.7, 2)[0]
            w = max(w, tw)
        h = lh * len(lines)
        cv2.rectangle(img, (x - pad, y - lh - pad), (x + w + pad, y - lh + h + pad), (0, 0, 0), -1)
        for i, t in enumerate(lines):
            yy = y + i * lh
            cv2.putText(img, t, (x, yy), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2, cv2.LINE_AA)

    # --------------- Main periodic loop (rescue_test_1 style) ---------------
    def main_loop(self):
        if self.latest_frame is None:
            return

        frame = self.latest_frame  # 최신 프레임 사용
        vis = frame.copy()

        # FPS(clock) 계산
        now = time.perf_counter()
        if self._last_tick is None:
            fps_inst = 0.0
        else:
            dt = now - self._last_tick
            fps_inst = (1.0 / dt) if dt > 0 else 0.0
        self._last_tick = now
        self._fps_hist.append(fps_inst)
        fps_avg = (sum(self._fps_hist) / len(self._fps_hist)) if self._fps_hist else 0.0

        # ---------- YOLO segmentation inference + latency measure ----------
        t0 = time.perf_counter()
        try:
            results = self.model.predict(
                vis,
                imgsz=640,
                conf=0.35,
                iou=0.6,
                retina_masks=True,
                max_det=5,
                verbose=False
            )
            r = results[0]
        except Exception as e:
            self.get_logger().error(f"Inference error: {e}")
            return
        t1 = time.perf_counter()
        infer_ms = (t1 - t0) * 1000.0
        self._infer_hist.append(infer_ms)
        infer_avg = (sum(self._infer_hist) / len(self._infer_hist)) if self._infer_hist else 0.0

        if getattr(r, "masks", None) is not None and len(r.masks) > 0:
            try:
                confs = r.boxes.conf.detach().cpu().numpy() if r.boxes is not None else None
                if confs is None or len(confs) != len(r.masks.xy):
                    best_idx = 0
                    conf_val = float('nan')
                else:
                    best_idx = int(np.argmax(confs))
                    conf_val = float(confs[best_idx])

                poly = r.masks.xy[best_idx]
                info = self._minarea_from_poly(poly)
            except Exception as e:
                self.get_logger().error(f"postprocess error: {e}")
                info = None

            # draw bbox labels (optional)
            try:
                if r.boxes is not None and len(r.boxes) > 0:
                    xyxy = r.boxes.xyxy.detach().cpu().numpy()
                    confa = r.boxes.conf.detach().cpu().numpy()
                    clss = r.boxes.cls.detach().cpu().numpy().astype(int) if r.boxes.cls is not None else None
                    names = getattr(self.model, "names", None)
                    for i, (x1, y1, x2, y2) in enumerate(xyxy):
                        x1, y1, x2, y2 = map(int, (x1, y1, x2, y2))
                        color = (0, 165, 255) if i == best_idx else (0, 255, 255)
                        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
                        if clss is not None and names is not None:
                            cname = names[clss[i]] if isinstance(names, list) else names.get(clss[i], str(clss[i]))
                        else:
                            cname = "obj"
                        label = f"{cname} {confa[i]:.2f}"
                        cv2.putText(vis, label, (x1, max(0, y1 - 5)), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                                    (255, 255, 255), 1, cv2.LINE_AA)
            except Exception as e:
                self.get_logger().warn(f"draw boxes error: {e}")

            if info is not None:
                cx, cy = info['center']
                raw_long_angle_deg = info['long_angle_deg']
                long_angle_deg = self._stabilize_long_angle(raw_long_angle_deg, ema=0.1)
                box = info['box'].astype(np.int32)

                # draw mask poly + min area rect + center
                cv2.polylines(vis, [poly.astype(np.int32).reshape((-1, 1, 2))], True, (0, 255, 0), 2)
                cv2.drawContours(vis, [box], 0, (255, 0, 0), 2)
                cv2.circle(vis, (int(cx), int(cy)), 5, (0, 0, 255), -1)

                # (Optional) pose text
                cv2.putText(vis, f"angle={long_angle_deg:.1f} deg, conf={conf_val:.2f}",
                            (int(cx) + 10, max(0, int(cy) - 10)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2, cv2.LINE_AA)
        # else: 탐지 없음 → 조용히 넘어감

        # HUD: FPS와 추론 지연(instant/avg) 둘 다 표시
        hud_lines = [
            f"FPS {fps_inst:4.1f} | AVG {fps_avg:4.1f}",
            f"INF {infer_ms:5.1f} ms | AVG {infer_avg:5.1f} ms",
        ]
        self._draw_hud(vis, hud_lines, org=(10, 30))

        # Show
        if self.show:
            try:
                cv2.imshow("basket_mask", vis)
                cv2.waitKey(1)
            except Exception as e:
                self.get_logger().warn(f"imshow error: {e}")

        # Publish
        try:
            self.pub_vis.publish(self.bridge.cv2_to_imgmsg(vis, encoding="bgr8"))
        except CvBridgeError as e:
            self.get_logger().error(str(e))


def main():
    rclpy.init()
    node = MissionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass


if __name__ == '__main__':
    main()
