#!/usr/bin/env python3
# -*- coding: utf-8 -*-

from std_msgs.msg import Bool, Float64, Float32, Float32MultiArray, Int8
from rclpy.node import Node
from mavros_msgs.msg import State
from tf2_ros import TransformBroadcaster
import tf2_ros as tf2
import math
import numpy as np
from threading import Thread
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data, QoSDurabilityPolicy, QoSHistoryPolicy
from ultralytics import YOLO
import os
import math, time, argparse, sys,  cv2
import cv2.aruco as aruco
import inspect, time
from sensor_msgs.msg import Image, NavSatFix, Imu
from mavros_msgs.srv import SetMode
from matplotlib import pyplot as plt
import rclpy
from rclpy.clock import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy
from pymavlink import mavutil
from collections import deque

from geometry_msgs.msg import PoseStamped, TwistStamped
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TransformStamped, Twist
from .kalmanfilter import Aruco_Res, euler_from_quaternion
from .vel_cmd_rc_real import MulticopterController, send_rc_channels
# from .vel_cmd_rc import MulticopterController, send_rc_channels
from std_srvs.srv import Trigger, SetBool
try:
    from ultralytics import YOLO
except Exception as e:
    YOLO = None
    print("[WARN] ultralytics not available:", e)

USB = '/dev/ttyUSB0'

class MissionNode(Node):
    """
    서비스 트리거 기반 정밀 제어 노드:
      - /precision_control/toggle (SetBool) : start/stop
      - /precision_control/get_rc (Trigger) : 최근 RC 값 "vx,vy,wz" 문자열 반환
      - /precision/rc_cmd (Twist)           : v_x_cmd, v_y_cmd, w_z_cmd 발행
      - /object_info (Float32MultiArray)    : [x1,x2,y1,y2] → depth 노드 ROI 힌트
    """
    def __init__(self):
        super().__init__('mission_node')

        # ---------- Parameters ----------
        self.declare_parameter('topic_in', '/camera')
        self.declare_parameter('topic_out', '/camera_masked')
        self.declare_parameter('topic_rel_alt', '/rel_alt')
        self.declare_parameter('topic_depth_value', '/depth_length_info')
        self.declare_parameter('topic_rc_out', '/calculated/rc_cmd')
        self.declare_parameter('topic_object_info', '/object_info')
        self.declare_parameter('detect_topic','/yolo/detect')

        self.declare_parameter('model_path_basket', '/home/pnuav/robotaircraft_23th_pnuav/src/datasets/basket/n_test.engine')
        self.declare_parameter('model_path_drop', '/home/pnuav/robotaircraft_23th_pnuav/src/datasets/DropOffPad/best.engine')

        self.declare_parameter('use_segmentation', True)  # 엔진이 세그 모델이면 True

        # ROS 2 파라미터 서버에 기본값을 포함한 파라미터를 등록
        self.declare_parameter('P_x_gain',                   0.4)          #기존값 0.3
        self.declare_parameter('P_y_gain',                   0.4)
        self.declare_parameter('Prevent_peak_large',         0.50)
        self.declare_parameter('Prevent_peak_small',         0.05)
        self.declare_parameter('Saturation_linear_large',    0.50)
        self.declare_parameter('Saturation_angular_large',   0.50)
        self.declare_parameter('Saturation_linear_small',    0.05)
        self.declare_parameter('Saturation_angular_small',   0.18)
        self.declare_parameter('P_heading_gain',             0.40)
########################################################################################################################################
        # Intel D435i  카메라 파라미터
        self.declare_parameter('intel_camera_matrix', [603.43359375, 0.0, 331.601593017578,
                                                 0.0, 602.849609375, 247.201080322266,
                                                 0.0, 0.0,   1.0])

        # 하방 카메라 파라미터
        self.declare_parameter('downward_camera_matrix', [277.0 * 2, 0.0, 320.0,
                                                 0.0, 277.0 * 2, 240.0,
                                                 0.0, 0.0,   1.0])
########################################################################################################################################
        # ---------- Load parameters ----------
        self.topic_in          = self.get_parameter('topic_in').value
        self.topic_out         = self.get_parameter('topic_out').value
        self.topic_rel_alt     = self.get_parameter('topic_rel_alt').value
        self.topic_depth_value = self.get_parameter('topic_depth_value').value
        self.topic_rc_out      = self.get_parameter('topic_rc_out').value
        self.topic_object_info = self.get_parameter('topic_object_info').value
        self.detect_topic = self.get_parameter('detect_topic').value
        self.model_path_basket     = self.get_parameter('model_path_basket').value
        self.model_path_drop       = self.get_parameter('model_path_drop').value

        self.use_segmentation  = bool(self.get_parameter('use_segmentation').value)

        self.P_x_gain          = float(self.get_parameter('P_x_gain').value)
        self.P_y_gain          = float(self.get_parameter('P_y_gain').value)
        self.P_heading_gain    = float(self.get_parameter('P_heading_gain').value)
        self.Saturation_linear_large  = self.get_parameter('Saturation_linear_large').value
        self.Saturation_angular_large = self.get_parameter('Saturation_angular_large').value
        self.Saturation_linear_small  = self.get_parameter('Saturation_linear_small').value
        self.Saturation_angular_small = self.get_parameter('Saturation_angular_small').value
        self.Prevent_peak_small= float(self.get_parameter('Prevent_peak_small').value)
##############################################################################################################################3
        intel_cm = self.get_parameter('intel_camera_matrix').value
        self.intel_camera_matrix = np.array(intel_cm, dtype=np.float32).reshape(3,3)

        downward_cm = self.get_parameter('downward_camera_matrix').value
        self.downward_camera_matrix = np.array(downward_cm, dtype=np.float32).reshape(3,3)
#########################################################################################################################3
        self.qos_fast = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        # ---------- Model ----------
        if YOLO is None:
            raise RuntimeError("ultralytics가 설치되어 있지 않습니다. `pip install ultralytics` 후 재실행하세요.")
        self.model_basket = YOLO(self.model_path_basket, task=('segment' if self.use_segmentation else 'detect'))
        self.model_drop = YOLO(self.model_path_drop,task=('segment' if self.use_segmentation else 'detect'))                                      #--------------------------segment로 수정했는데 확인좀요
        # self.get_logger().info(f"Loaded YOLO model: {self.model_path_basket} (task={ 'segment' if self.use_segmentation else 'detect'})")

        # ---------- Bridge / Pub / Sub ----------
        self.bridge = CvBridge()
        # self.pub_vis = self.create_publisher(Image, self.topic_out, 10)
        self.pub_rc  = self.create_publisher(Twist, self.topic_rc_out, self.qos_fast)
        self.pub_detect = self.create_publisher(Int8, self.detect_topic, self.qos_fast)
        self.pub_obj = self.create_publisher(Float32MultiArray, self.topic_object_info, 10)
        # self.object_info publisher removed; using self.pub_obj instead

        self.master = mavutil.mavlink_connection(USB, baud=57600)
        # self.master = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
        self.master.wait_heartbeat()

        # --- controller ---
        self.controller = MulticopterController(master=self.master         #사용자 정의 class, vel_cmd_rc에 있음/ PID 제어기를 초기화하는 부분
                                                 ,kp=3, ki=0, kd=0)

        # RELIABLE QoS for image
        qos_reliable = QoSProfile(depth=10,reliability=QoSReliabilityPolicy.RELIABLE,durability=QoSDurabilityPolicy.VOLATILE)
        
        qos_reliable_camera = QoSProfile(depth=1,reliability=QoSReliabilityPolicy.RELIABLE,durability=QoSDurabilityPolicy.VOLATILE)
        # self.sub_img = self.create_subscription(Image, self.topic_in, self.image_cb, qos_reliable_camera)              # gazebo
        self.sub_rel_alt = self.create_subscription(Float32, self.topic_rel_alt, self.on_rel_alt, self.qos_fast)
        self.sub_depth   = self.create_subscription(Float32, self.topic_depth_value, self.on_depth_value, self.qos_fast)
        self.create_subscription(Int8, '/yolo/mode', self.yolo_mode_cb, self.qos_fast)
        self.create_subscription(Image, '/downward_camera/image_raw',self.image_cb, self.qos_fast )                      # real
        self.create_subscription(Image, '/camera/depth_camera/color/image_raw',self.intel_image_cb, self.qos_fast )      # real

        # ---------- Services ---------

        # ---------- State ----------
        self.show = True
        try:
            cv2.namedWindow("TensorRT", cv2.WINDOW_NORMAL)
        except Exception:
            self.get_logger().warn("OpenCV GUI 생성 실패 (DISPLAY/Wayland 확인)")
            self.show = False

        self.latest_frame = None
        self._first_rx_logged = False

        self.active = True
        self.detect_flag = 0
        self.initial_trig = 0  # 필요시 로직 확장용
        self.epoch = 0
        self.cnt_large = 0
        self.last_detect_flag = None

        self.depth_value = None     # m
        self.rel_alt = 10.0         # m (초깃값)
        self.center_x = None
        self.center_y = None

        self.Vx_hist = deque(maxlen=3)
        self.Vy_hist = deque(maxlen=3)
        self.Wz_hist = deque(maxlen=3)
        self.V_x_cmd_storage=[]     
        self.V_y_cmd_storage=[]
        self.W_z_cmd_storage=[]

        self.V_x_cmd_storage.append(0)
        self.V_y_cmd_storage.append(0)
        self.W_z_cmd_storage.append(0)

        self.last_rc = (0.0, 0.0, 0.0)
        self.last_rc_time = 0.0

        self.kalmanfilter = Aruco_Res() if Aruco_Res else None
        self.prev_long_angle_deg = None

        self.font = cv2.FONT_HERSHEY_PLAIN
        self._fps_hist = deque(maxlen=60)
        self._infer_hist = deque(maxlen=60)
        self._last_tick = None
        self.br_ = tf2.TransformBroadcaster(self)
        self.velocity_cmd = TwistStamped()
        self.bridge = CvBridge()
        self.annotated = None
        self.frame = None
        self.frame1 = None
        self.trig = 0
        self._publish_detect(0)
        self.yolo_mode = 0

        # 10Hz 주기
        self.timer = self.create_timer(0.1, self.main_loop)
        self.get_logger().info("MissionNode initialized with service control.")

    # -------------------- Subscribers --------------------
    def yolo_mode_cb(self, msg: Int8):
        self.yolo_mode = int(msg.data)

    def image_cb(self, msg: Image):
        try:
            self.frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
        except CvBridgeError as e:
            self.get_logger().error(f"cv_bridge error: {e}")
            return
        self.latest_frame = self.frame
        # self.frame1 = self.frame   # 가제보용
        # if not self._first_rx_logged:
        #     self.get_logger().info("✅ first image received")
        #     self._first_rx_logged = True

    def on_rel_alt(self, msg: Float32):
        self.rel_alt = float(msg.data)

    def detect_cb(self, msg: Bool):
        self.detect_flag = bool(msg.data)
    
    def euler_to_quaternion(roll, pitch, yaw):
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        q = [0] * 4
        q[0] = cy * cp * cr + sy * sp * sr # w
        q[1] = cy * cp * sr - sy * sp * cr # x
        q[2] = sy * cp * sr + cy * sp * cr # y
        q[3] = sy * cp * cr - cy * sp * sr # z
        return q

    def on_depth_value(self, msg: Float32):
        self.depth_value = float(msg.data)
    

    def _publish_detect(self, val: Int8):
        """detect_flag 변화를 Bool 토픽으로 발행 (변경 시에만)"""
        if self.last_detect_flag == val:
            return
        msg = Int8()
        msg.data = int(val)
        self.pub_detect.publish(msg)
        self.last_detect_flag = val


    # def on_get_rc(self, req: Trigger.Request, res: Trigger.Response)
        # 최근 0.5초 내 업데이트가 있으면 성공으로 보고 문자열 반환
        # now = time.perf_counter()
        # vx, vy, wz = self.last_rc
        # if (now - self.last_rc_time) <= 0.5:
        #     res.success = True
        #     res.message = f"{vx:.6f},{vy:.6f},{wz:.6f}"
        # else:
        #     res.success = False
        #     res.message = "no fresh RC"
        # return res

    # -------------------- Helpers --------------------
    @staticmethod
    def _angle_norm_0_180(a: float) -> float:
        a = a % 180.0
        if a < 0:
            a += 180.0
        return a
    
    def slew_limit(prev, target, max_step):
        delta = target - prev
        if abs(delta) > max_step:
            return prev + math.copysign(max_step, delta)
        return target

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
    
    def intel_image_cb(self, msg: Image):
        try:
            self.frame1 = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
        except CvBridgeError as e:
            self.get_logger().error(str(e))

    def _draw_hud(self, img, fps_inst, fps_avg, infer_ms=None, infer_avg=None):
        lines = [f"FPS {fps_inst:4.1f} | AVG {fps_avg:4.1f}"]
        if infer_ms is not None and infer_avg is not None:
            lines.append(f"INF {infer_ms:5.1f} ms | AVG {infer_avg:5.1f} ms")
        x, y = 10, 30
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

    # -------------------- Main loop --------------------
    def main_loop(self):
        if self.yolo_mode == 0:
            cv2.imshow("TensorRT", self.frame1) # 욜로 모드 아니면 이거 사용하기
            cv2.waitKey(1)
            return


        # --- 모드별 필요한 프레임 존재 여부 체크
        if self.yolo_mode == 1 and self.latest_frame is None:
            return
        if self.yolo_mode in (2, 3) and self.frame1 is None:
            return

        # FPS
        now = time.perf_counter()
        if self._last_tick is None:
            fps_inst = 0.0
        else:
            dt = now - self._last_tick
            fps_inst = (1.0 / dt) if dt > 0 else 0.0
        self._last_tick = now
        self._fps_hist.append(fps_inst)
        fps_avg = (sum(self._fps_hist) / len(self._fps_hist)) if self._fps_hist else 0.0

        # Inference
        t0 = time.perf_counter()

        # --- 모드별 추론 입력/모델 호출 ---
        try:
            if self.yolo_mode == 1:
                self.annotated = self.frame
                self.results = self.model_basket(self.frame, conf=0.4, verbose=False)[0]

            elif self.yolo_mode == 2:
                self.annotated = self.frame1
                self.results = self.model_basket(self.frame1, conf=0.5, verbose=False)[0]
                # 여기서 바로 return 하지 말고, 아래 공통 처리로 내려가서 HUD/표시/라인까지 동일 처리

            elif self.yolo_mode == 3:
                self.annotated = self.frame1
                self.results = self.model_drop(self.frame1, conf=0.2, verbose=False)[0]

            else:
                # 정의되지 않은 모드
                return
        except Exception as e:
            self.get_logger().error(f"Inference error: {e}")
            return

        # --- self.results 접근 전 가드 ---
        if not hasattr(self, 'results') or self.results is None:
            return

        r = self.results
        # 바운딩/마스크 그려진 이미지(annotated)로 갱신
        self.annotated = self.results.plot()

        height, width, _ = self.annotated.shape
        img_center_x, img_center_y = width // 2, height // 2

        # 탐지 처리
        if self.results.boxes:
            self.detect_flag = 1
            self._publish_detect(1)
            best_idx = self.results.boxes.conf.argmax()
            best_box = self.results.boxes[best_idx]

            b = best_box.xyxy[0].cpu().numpy().astype(int)
            x1, y1, x2, y2 = b[0], b[1], b[2], b[3]
            self.center_x = (x1 + x2) // 2
            self.center_y = (y1 + y2) // 2

            cv2.putText(self.annotated, "detected", (10, 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.putText(self.annotated, f'x={self.center_x} y={self.center_y}',
                        (self.center_x + 30, self.center_y + 30),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
            cv2.circle(self.annotated, (self.center_x, self.center_y), 2, (255, 0, 0), -1)
            cv2.line(self.annotated, (img_center_x, img_center_y),
                    (self.center_x, self.center_y), (0, 255, 0), 2)

            self.get_logger().info("Basket detected by yolo", throttle_duration_sec=1.0)
        else:
            x1 = x2 = y1 = y2 = None
            self.detect_flag = 0
            self._publish_detect(0)

        # 추론 지연계산
        t1 = time.perf_counter()
        infer_ms = (t1 - t0) * 1000.0
        self._infer_hist.append(infer_ms)
        infer_avg = (sum(self._infer_hist) / len(self._infer_hist)) if self._infer_hist else 0.0

        # HUD
        self._draw_hud(self.annotated, fps_inst, fps_avg, infer_ms=infer_ms, infer_avg=infer_avg)

        # GUI
###################################################################################################################
        if self.show:
            try:
                if self.yolo_mode != 0:
                    cv2.imshow("TensorRT", self.annotated) 
                    cv2.waitKey(1)
                elif self.yolo_mode ==0:
                    cv2.imshow("TensorRT", self.frame1) # 욜로 모드 아니면 이거 사용하기
                    cv2.waitKey(1)

            except Exception as e:
                self.get_logger().warn(f"imshow error: {e}")
#######################################################################################################################
        # ----------- Control (only when active & detected) -----------
        if not self.active or self.detect_flag == 0 or self.center_x is None:
            return

        self.cnt_large += 1
        self.epoch += 1

        
        # if x1 is not None and x2 is not None and y1 is not None and y2 is not None:            #depth_reader로 픽셀값 전달
        #     msg = Float32MultiArray()
        #     msg.data = [float(x1), float(x2), float(y1), float(y2)]
        #     self.pub_obj.publish(msg)
        # if  self.rel_alt > 3.5 or self.depth_value is None:
##############################################################################################################################################################
        if self.depth_value > 6 or self.depth_value is None:                #뎁스 거리 측정이 6m까지는 정확하므로 이렇게 해도 될듯함요
            Z_m = self.rel_alt
        else:
            Z_m = self.depth_value                                          # 지금은 바스켓을 제외한 거리 성분 받고 있으므로 수정 필요 - 수정됨요
###############################################################################################################################################################3                                    
        if self.yolo_mode == 1:
            fx = self.downward_camera_matrix[0, 0]  # fx
            fy = self.downward_camera_matrix[1, 1]  #fy
            # m 단위가 돼야 함

            cx = self.downward_camera_matrix[0, 2]
            cy = self.downward_camera_matrix[1, 2]
        elif self.yolo_mode ==2 or self.yolo_mode ==3:
            fx = self.intel_camera_matrix[0, 0]  # fx
            fy = self.intel_camera_matrix[1, 1]  #fy
            # m 단위가 돼야 함

            cx = self.intel_camera_matrix[0, 2]
            cy = self.intel_camera_matrix[1, 2]

        X_m = (self.center_x - cx) * Z_m / fx
        Y_m = (self.center_y - cy) * Z_m / fy
#########################################################################################################################################################################3        


        # cv2.putText(self.annotated, f"Z={Z_m:.1f}m", (self.center_x+10,self.center_y),
        #             cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,0,0), 1)

        tvec_large = X_m, Y_m, Z_m
        q1 = 1.0, 0.0, 0.0, 0.0

        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "aruco"
        t.child_frame_id = "base_link"
        t.transform.translation.x = float(tvec_large[0])
        t.transform.translation.y = float(tvec_large[1])
        t.transform.translation.z = float(tvec_large[2])
        t.transform.rotation.x = q1[1]
        t.transform.rotation.y = q1[2]
        t.transform.rotation.z = q1[3]
        t.transform.rotation.w = q1[0]
        self.br_.sendTransform(t)
        #-- Kalman Filter
        self.kalmanfilter.Kalman_Filter(self.epoch, 30.0, tvec_large[0],tvec_large[1], tvec_large[2], q1[1], q1[2], q1[3], q1[0])
        roll_marker_large, pitch_marker_large, yaw_marker_large_kalman = euler_from_quaternion(self.kalmanfilter.stat_transform_rotation_x,self.kalmanfilter.stat_transform_rotation_y, self.kalmanfilter.stat_transform_rotation_z, self.kalmanfilter.stat_transform_rotation_w)
        #-- Print the large marker position
        # position_marker_large = "Large MARKER x={} y={} z={} yaw={}".format(self.kalmanfilter.stat_transform_translation_x,self.kalmanfilter.stat_transform_translation_y,self.kalmanfilter.stat_transform_translation_z, yaw_marker_large_kalman)
        # cv2.putText(self.annotated, position_marker_large, (0, 100), self.font, 1, (0, 0, 255), 2, cv2.LINE_AA)
        if self.kalmanfilter is not None:
            kf = self.kalmanfilter
            self.get_logger().info(
                "오차거리"
                f"x={kf.stat_transform_translation_x:.3f}m "
                f"y={kf.stat_transform_translation_y:.3f}m "
                f"z={kf.stat_transform_translation_z:.3f}m",
                throttle_duration_sec=1.0,)
        # -- X_err
        X_err = self.kalmanfilter.stat_transform_translation_y  # image frame y-axis
        target_vx = -X_err * self.P_x_gain

        prev_vx = self.V_x_cmd_storage[-1] if self.V_x_cmd_storage else 0.0
        step = self.Prevent_peak_small  # 틱당 허용 최대 변화량
        V_x_cmd_slew = prev_vx + max(-step, min(step, target_vx - prev_vx))

        sat = self.Saturation_linear_large
        V_x_cmd = max(-sat, min(sat, V_x_cmd_slew))


        # -- Y_err
        Y_err = self.kalmanfilter.stat_transform_translation_x  # image frame x-axis
        target_vy = -Y_err * self.P_y_gain

        prev_vy = self.V_y_cmd_storage[-1] if self.V_y_cmd_storage else 0.0
        V_y_cmd_slew = prev_vy + max(-step, min(step, target_vy - prev_vy))

        V_y_cmd = max(-sat, min(sat, V_y_cmd_slew))



        # -- Heading_err (Yaw)
        Heading_err = yaw_marker_large_kalman
        target_wz = Heading_err * self.P_heading_gain

        prev_wz = self.W_z_cmd_storage[-1] if self.W_z_cmd_storage else 0.0
        # 필요하면 yaw만 따로 step_yaw를 둬도 됨 (예: step_yaw = self.Prevent_peak_yaw)
        step_yaw = step
        W_z_cmd_slew = prev_wz + max(-step_yaw, min(step_yaw, target_wz - prev_wz))

        sat_ang = self.Saturation_angular_large
        W_z_cmd = max(-sat_ang, min(sat_ang, W_z_cmd_slew))

        
        # 발행
        tw = Twist()
        tw.linear.x = float(V_x_cmd)
        tw.linear.y = float(V_y_cmd)
        tw.linear.z = float(W_z_cmd)
        tw.angular.x = float(self.kalmanfilter.stat_transform_translation_x)
        tw.angular.y = float(self.kalmanfilter.stat_transform_translation_y)
        self.pub_rc.publish(tw)

        # update histories for next iteration
        self.V_x_cmd_storage.append(float(V_x_cmd))
        self.V_y_cmd_storage.append(float(V_y_cmd))
        self.W_z_cmd_storage.append(float(W_z_cmd))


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
