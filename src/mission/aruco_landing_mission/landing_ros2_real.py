import rclpy
from std_srvs.srv import Trigger
from std_msgs.msg import Bool, Float64, Float32, Empty
from rclpy.node import Node
from sensor_msgs.msg import Image
from mavros_msgs.srv import SetMode
from tf2_ros import TransformBroadcaster
import tf2_ros as tf2
from cv_bridge import CvBridge
import math
import numpy as np
from threading import Thread
from rclpy.qos import qos_profile_sensor_data
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data, QoSDurabilityPolicy, QoSHistoryPolicy
import inspect
from mavros_msgs.msg import Waypoint
import pandas as pd


#! /usr/bin/env python3
import numpy as np
import math, time, argparse, sys,  cv2, os, signal
import cv2.aruco as aruco

from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image, NavSatFix, Imu
from mavros_msgs.msg import HomePosition, WaypointList, OverrideRCIn, WaypointReached
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State

from matplotlib import pyplot as plt
from .kalmanfilter import Aruco_Res, euler_from_quaternion
from .vel_cmd_rc_real import MulticopterController, send_rc_channels
# from .vel_cmd_rc import MulticopterController, send_rc_channels

import rclpy
from rclpy.clock import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
import rclpy
from pymavlink import mavutil
import time

USB = '/dev/ttyUSB0'

# --- function ---
def isRotationMatrix(R):            # rotation matrix인지 확인 (직교, det = 1)
    Rt = np.transpose(R)
    shouldBeIdentity = np.dot(Rt, R)
    I = np.identity(3, dtype=R.dtype)
    n = np.linalg.norm(I - shouldBeIdentity)
    return n < 1e-6

def rotationMatrixToEulerAngles(R):
    assert (isRotationMatrix(R))
    sy = math.sqrt(R[0, 0] * R[0, 0] + R[1, 0] * R[1, 0])
    singular = sy < 1e-6
    if not singular:
        x = math.atan2(R[2, 1], R[2, 2])
        y = math.atan2(-R[2, 0], sy)
        z = math.atan2(R[1, 0], R[0, 0])
    else:
        x = math.atan2(-R[1, 2], R[1, 1])
        y = math.atan2(-R[2, 0], sy)
        z = 0
    return np.array([x, y, z])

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

class MissionNode(Node):
    def __init__(self):
        super().__init__('landing_node')
        self.terminate_srv = self.create_service(Trigger, 'terminate', self._on_terminate_srv)
        self.terminate_sub = self.create_subscription(Empty, '/fail_safe/terminate',
                                                    self._on_terminate_msg, 10)
        self._terminating = False

        # Velocity subscription for landing detection
        self._wait_table = {}
        self.waypoints = []

        self.waypoints = self.read_waypoints_from_csv('/home/pnuav/robotaircraft_23th_pnuav/src/mission/waypoint/transition_test.csv')

        self.vz = None
        self.create_subscription(
        TwistStamped,
        '/mavros/local_position/velocity_body',
        self.vel_cb,
        qos_profile_sensor_data)

        self.qos_profile_best_effort = QoSProfile(              # ros2의 퍼블리셔와 서브스크라이버 간의 통신 품질 설정
            reliability=ReliabilityPolicy.BEST_EFFORT,          
            depth=10                                            # 10개의 메시지를 저장
        )
        qos_reliable = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,     # ← 반드시 RELIABLE
            durability=QoSDurabilityPolicy.VOLATILE        # ← MAVROS 기본값과 맞춤
        )
        self.qos_fast = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
# landing control flag
        self.landing_active = False
        self.rel_alt = None  # 실시간 상대고도 저장
# Create Trigger service server to start landing
        self.create_service(Trigger, "start_landing", self.start_landing_callback)
        # publisher to signal landing completion
        self.status_pub = self.create_publisher(Bool, "/landing/status", 10)
        self.create_timer(0.1, self._post_landing_check)
        self.master = mavutil.mavlink_connection(USB, baud=57600)
        # self.master = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
        self.master.wait_heartbeat()

        # --- Publishers ---
        # self.image_pub = self.create_publisher(
        #     Image,          # 퍼블리시할 메시지 타입 (센서 이미지)
        #     '/camera',      # 퍼블리시할 토픽 이름
        #     1              # QoS depth (기본 설정, RELIABLE + depth=10)
        #     )                   
        self.velocity_command_pub = self.create_publisher(
            TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        self.loiter_position_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10)
        self.rcin_pub = self.create_publisher(
            OverrideRCIn, '/mavros/rc/override', 10)
        
        self.timer = self.create_timer(0.1, self.main_loop)

        # --- Service client ---
        self.set_mode_client = self.create_client(
            SetMode, '/mavros/set_mode')

        # --- Subscribers ---
        # 상대고도 구독

# ── __init__() 안, 다른 create_subscription 들 바로 아래 ──
        self.curr_alt = None
        self.create_subscription(
            Float64,                        # 메시지 타입
            '/landing/curr_alt',            # 토픽 이름 (aruco_test와 동일)
        self.curr_alt_cb, 10)               # 기본 QoS(depth 10, RELIABLE)
        self.create_subscription(
            Image, '/downward_camera/image_raw',
            # Image, '/camera',
            self.image_cb, self.qos_fast )
        self.create_subscription(HomePosition, '/mavros/home_position/home',self.home_cb, 10)
        self.create_subscription(NavSatFix,'/mavros/global_position/global',self.global_position_cb,self.qos_profile_best_effort)
        # self.create_subscription(WaypointList, '/mavros/mission/waypoints',self.waypoints_cb, 10)
        self.create_subscription(Float32,'/local_alt_error', self.local_alt_error_cb, self.qos_fast)
        
        self.create_subscription(State, '/mavros/state', self.state_cb, qos_reliable)                             
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.local_pose_cb, qos_profile_sensor_data)

        self.create_subscription(Float32,'/depth_length_info',self.depth_callback,self.qos_fast)
        self.create_subscription(Float64,'/mavros/global_position/rel_alt', self.rel_alt_cb, qos_profile_sensor_data)
        self.create_subscription(WaypointList, '/mavros/mission/waypoints', self.waypoints_cb, qos_reliable)

        
        # WGS84 상수
        self.WGS84_A = 6378137.0
        self.WGS84_F = 1 / 298.257223563
        self.WGS84_B = self.WGS84_A * (1 - self.WGS84_F)
        self.WGS84_E2 = 1 - (self.WGS84_B / self.WGS84_A) ** 2
        self.WGS84_E2_PRIME = (self.WGS84_A / self.WGS84_B) ** 2 - 1

        self.depth_value = None
        self.epoch = 0
        self.trig = 0
        self.descend_trig = 0
        self.markerless_trig = 0
        self.small_descend_trig = 0
        self.landing_procedure_trig = 0
        self.cnt_large = 0
        self.spray_start_waypoint = 0
        self.spray_end_waypoint = 0
        self.previous_altitude = None
        self.last_change_time = time.time()
        self.theta = 0
        self.circling_radius = 0
        self.wp_nows = 0
        self.sj_trig = 0
        self.frame = None
        self.local_rel_alt = None

        self.R_flip  = np.zeros((3,3), dtype=np.float32)
        self.R_flip[0,0] = 1.0
        self.R_flip[1,1] = -1.0
        self.R_flip[2,2] = -1.0
        self.initial_iter = 0
        self.new_trig = 0
        self.initial_trig = 0

        # --- initialize ---
        self.br_ = tf2.TransformBroadcaster(self)
        self.velocity_cmd = TwistStamped()
        self.bridge = CvBridge()
        self.loiter_position = PoseStamped()
        self.aruco_dict_extra = aruco.getPredefinedDictionary(aruco.DICT_4X4_1000)
        self.aruco_dict_large = aruco.getPredefinedDictionary(aruco.DICT_5X5_1000)
        self.aruco_dict_center = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h10)
        self.parameters  = aruco.DetectorParameters()

        self.camera_matrix = np.array([[277.0*2, 0, 160.0*2],
                          [0, 277.0*2, 120.0*2],
                          [0, 0, 1]])
        self.camera_distortion = np.array([0, 0, 0, 0, 0])
        self.marker_size_large = 2.7 # [m]
        self.marker_size_small = 0.5  # [m]
        
        self.V_x_cmd_storage=[]
        self.V_y_cmd_storage=[]
        self.W_z_cmd_storage=[]

        self.waypoints_list = []

        self._waypoints_logged = False


        self.kalmanfilter = Aruco_Res()
        self.font = cv2.FONT_HERSHEY_PLAIN

        self.qrtl_trig = 0


        # ROS 2 파라미터 서버에 기본값을 포함한 파라미터를 등록
        self.declare_parameter('P_x_gain',                   0.30)
        self.declare_parameter('P_y_gain',                   0.30)
        self.declare_parameter('Prevent_peak_large',         0.50)
        self.declare_parameter('Prevent_peak_small',         0.10)              # 기존 값 : 0.05
        self.declare_parameter('Saturation_linear_large',    0.50)                  
        self.declare_parameter('Saturation_angular_large',   0.50)
        self.declare_parameter('Saturation_linear_small',    0.50)              # 기존 값 : 0.10
        self.declare_parameter('Saturation_angular_small',   0.50)              # 기존 값 : 0.18
        self.declare_parameter('P_heading_gain',             0.40)

        # 등록한 파라미터 값을 클래스 내부 변수로 읽기
        self.P_x_gain                 = self.get_parameter('P_x_gain').value
        self.P_y_gain                 = self.get_parameter('P_y_gain').value
        self.Prevent_peak_large       = self.get_parameter('Prevent_peak_large').value
        self.Prevent_peak_small       = self.get_parameter('Prevent_peak_small').value
        self.Saturation_linear_large  = self.get_parameter('Saturation_linear_large').value
        self.Saturation_angular_large = self.get_parameter('Saturation_angular_large').value
        self.Saturation_linear_small  = self.get_parameter('Saturation_linear_small').value
        self.Saturation_angular_small = self.get_parameter('Saturation_angular_small').value
        self.P_heading_gain           = self.get_parameter('P_heading_gain').value
    

        # --- controller ---
        self.controller = MulticopterController(master=self.master,         #사용자 정의 class, vel_cmd_rc에 있음/ PID 제어기를 초기화하는 부분
                                                kp=3, ki=0, kd=0)

        # --- 컴퓨터 부하가 크면 주석처리할것 ---                                  OpenCV를 이용해 드론 카메라 영상(또는 처리 결과 영상)을 동영상 파일로 저장
        # fourcc = cv2.VideoWriter_fourcc(*'XVID')
        # self.out = cv2.VideoWriter('output.avi', fourcc, 20.0, (640, 480))
        print("intialize ended")

    def _graceful_shutdown(self, reason: str):
        if self._terminating:
            return  
        self._terminating = True
        self.get_logger().warn(f'[guided_node] 종료 요청 수신: {reason}')   
        # 로그 정리
        try:
            self.log_thread_event.set()
            if hasattr(self, 'logging_thread'):
                self.logging_thread.join(timeout=1.0)
            if hasattr(self, 'csvfile') and self.csvfile:
                self.csvfile.flush()
                self.csvfile.close()
        except Exception as e:
            self.get_logger().error(f'로그 정리 중 예외: {e!r}')

        # 노드/콘텍스트 정리 후 프로세스 종료
        try:
            self.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()
        os.kill(os.getpid(), signal.SIGINT)
        sys.exit(0) 

    def _on_terminate_srv(self, req, res):
        self._graceful_shutdown('terminate service 호출')
        res.success = True
        res.message = 'guided_node terminating'
        return res    
    
    def _on_terminate_msg(self, _msg: Empty):
        self._graceful_shutdown('/fail_safe/terminate 토픽 수신')

    def local_pose_cb(self, msg):
        self.current_pose = msg

        val = msg.pose.position.z

        # ── ⬇︎ 추가: 비정상 값(±200 m 초과) 필터 ─────────────────
        if abs(val) > 200:          # 한계는 필요하면 조정
            self.log_throttle(
                'warn',                   # 레벨
                5.0,                      # 같은 메시지는 5 초에 한 번만
                f"⚠️ rel_alt 가 이상치({val:.1f} m) → 무시하고 직전 값 유지"
            )
            return                      # self.local_rel_alt 갱신하지 않음
        # ────────────────────────────────────────────────

        self.local_rel_alt = val
    def waypoints_cb(self, msg):
        # 처음 한 번(혹은 필요 시)만 알림
        if not self._waypoints_logged:
            self.get_logger().info(f"Waypoints received ({len(msg.waypoints)} items)")
            self._waypoints_logged = True

        # 리스트는 매번 갱신
        self.waypoints_list = msg.waypoints

    def depth_callback(self, msg: Float32):
        self.depth_value = msg.data
        self.get_logger().info(f"📏 받은 깊이값: {self.depth_value}",throttle_duration_sec=5.0)


    def set_mode(self, mode):
        if not self.set_mode_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Set mode service not available')
            return

        request = SetMode.Request()
        request.base_mode = 0
        request.custom_mode = mode
        future = self.set_mode_client.call_async(request)
        # rclpy.spin_until_future_complete(self, future)
        # if future.result().mode_sent:
        #     self.get_logger().info(f"Mode {mode} set successfully")
        #     return True
        # else:
        #     self.get_logger().error(f"Failed to set mode {mode}")
        #     return False

    def local_alt_error_cb(self, val: Float32):
        self.local_alt_error = val.data

    def image_cb(self, msg: Image):
        try:
            self.frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as e:
            self.get_logger().error(str(e))

    def read_waypoints_from_csv(self, file_path):
        df = pd.read_csv(file_path)  # CSV 파일 읽기
        waypoints = []  # 경로점 리스트 초기화
        for index, row in df.iterrows():
            lat = float(row['lat'])
            lon = float(row['lon'])
            alt = float(row['alt'])

            wp = Waypoint()
            wp.frame = 6  # # MAV_FRAME_GLOBAL_RELATIVE_ALT
            wp.command = 16  # NAV_WAYPOINT: uint16
            wp.is_current = (index == 0)  # bool
            wp.autocontinue = True  # bool

            wp.param1 = 0.0  # float
            wp.param2 = 4.0  # float
            wp.param3 = 0.0  # float
            wp.param4 = 0.0  # float
            wp.x_lat = lat  # float
            wp.y_long = lon  # float
            wp.z_alt = alt  # float

            waypoints.append(wp)
        return waypoints

    def home_cb(self, msg: HomePosition):
        self.get_logger().info("HomePosition received", once=True)

    # def home_cb(self, msg: HomePosition):
    #     self.get_logger().info("Received HomePosition")

    def global_position_cb(self, msg: NavSatFix):
        self.current_gps = msg
        self.get_logger().info("Received Global Position", throttle_duration_sec=10.0)


    def curr_alt_cb(self, msg: Float64):
        """현재고도 콜백 (/landing/curr_alt)"""
        self.curr_alt = msg.data

    def vel_cb(self, msg: TwistStamped):
        """Callback to store vertical velocity from body frame velocity topic."""
        self.vz = msg.twist.linear.z
    def rel_alt_cb(self, msg: Float64):
        """상대고도 콜백: /mavros/global_position/rel_alt 토픽 구독"""
        self.rel_alt = msg.data

    def imu_cb(self, msg: Imu):
        self.get_logger().info("Received IMU data")
    
    def state_cb(self, msg: State):
        self.current_state = msg

    def goto_qguided(self, lat, lon, alt, yaw=np.nan):
        alt1 = alt + self.local_alt_error
        if not self.master:
            return
        self.master.mav.command_int_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mavutil.mavlink.MAV_CMD_DO_REPOSITION,   # = 192
            0, 0,            # current, autocontinue  → 0
            0,               # p1 : 유효 half-range 속도 (0=기본)
            0,               # p2 : 무시
            0,               # p3 : 무시
            yaw,             # p4 : yaw(°)  NaN=hold current
            int(lat*1e7),    # x : 위도 *1e7
            int(lon*1e7),    # y : 경도 *1e7
            alt1              # z : 상대고도(m)
        )

    def calculate_linear_distance(self, lat1, lon1, lat2, lon2):
        lat1, lon1, lat2, lon2 = map(np.radians, [lat1, lon1, lat2, lon2])
        dlat = lat2 - lat1
        dlon = lon2 - lon1
        a = np.sin(dlat / 2.0) ** 2 + np.cos(lat1) * np.cos(lat2) * np.sin(dlon / 2.0) ** 2
        c = 2 * np.arctan2(np.sqrt(a), np.sqrt(1 - a))
        distance = self.WGS84_A * c
        return distance

    def calculate_3d_distance(self,
                            lat1, lon1, alt1,
                            lat2, lon2, alt2,
                            *, max_dz=None):
        """
        입력 고도(alt1·alt2)가 None/NaN 이면 0 으로 간주.
        max_dz : 수직 오차 허용 상한(m).   초과분은 잘라내어
                ‘고도 값이 튀어서 3‑D 거리가 폭증’ 하는 것을 막는다.
        """
        if alt1 is None or np.isnan(alt1):
            alt1 = 0.0
        if alt2 is None or np.isnan(alt2):
            alt2 = 0.0

        dist_2d = self.calculate_linear_distance(lat1, lon1, lat2, lon2)

        dz = alt2 - alt1
        if max_dz is not None:
            dz = np.clip(dz, -max_dz, max_dz)   # ±max_dz 로 제한

        return math.hypot(dist_2d, dz)
    
    def global_pose_cb(self, msg):
        self.current_gps = msg

    def wait(self, duration: float, *_dummy) -> bool:
        """
        duration 만 넣으면 자동으로 call‑site 를 key 로 사용한다.
        """
        # ── 호출 위치를 고유 key 로 생성 ─────────────
        frame = inspect.currentframe().f_back       # 호출자 프레임
        key   = (frame.f_code.co_filename, frame.f_lineno)

        now = time.time()
        t0  = self._wait_table.get(key)

        if t0 is None:          # 첫 호출
            self._wait_table[key] = now
            return False

        if now - t0 >= duration:
            del self._wait_table[key]
            return True

        return False

    #------------------------------------------------------------------
    # 메인 타이머에서 landing_done 확인 → 알림 & 안전한 종료
    def _post_landing_check(self):
        if getattr(self, "_landing_done", False):
            self.get_logger().info("✅ Landing complete → publish & shutdown")
            self.status_pub.publish(Bool(data=True))
            # 잠깐 여유를 주고 안전 종료
            rclpy.shutdown()
            return True

    def main_loop(self):
        rc_values = None
        if not self.landing_active:
            return
        if self.current_state is None:
            return False
        if self.current_state.mode == "QRTL":
            return
        if self.current_state.mode == "RTL":
            return
    
        if not getattr(self, "landing_active", False):
            return
        # print("main loop")
        if self.qrtl_trig > 2:
            if self.current_state.mode == "QRTL":
                self.get_logger().info("QRTL 모드로 변경 확인", throttle_duration_sec=1.0)
            else:
                self.set_mode("QRTL")
                self.get_logger().info("탐지 실패하여 QRTL 모드로 변경", throttle_duration_sec=1.0)
                return 
        
        self.V_x_cmd_storage.append(0)
        self.V_y_cmd_storage.append(0)
        self.W_z_cmd_storage.append(0)

        if self.frame is None:
            return
        
        if self.sj_trig == 0 or self.sj_trig == 1:
            
            # --- QLOITER MODE, 해당 코드에서는 안돌아가서(이유모름) 직접 qloiter 실행해야함. 수정필요 ---
            if self.wp_nows == 0 and self.trig == 0:
                # print("[WP] waypoint : 0")
                # self.trig = 1

                x = 0
                y = 0
                z = 1515
                yaw = 0

                # --- RC input, code 바뀜 ---
                send_rc_channels(self.master, x, y, z, yaw)
                
                if self.current_state.mode == "QLOITER":                    
                    # ★ 안정화 타이머·플래그 초기화 (여기가 핵심)
                    self.mode_is_guided = False    
                    self.trig = 1               
                    self.get_logger().info("QLOITER detected (external switch) – stabilization window started")
                else:
                    self.get_logger().info("QLOITER 모드 변환 대기중", throttle_duration_sec=1.0)
                    self.set_mode("QLOITER")
                    return False

            elif self.wp_nows == 0 and self.trig == 1:
                # print("[CAM] Cam ON!")
                clock = Clock()
                t = clock.now()
                seconds = t.nanoseconds / 1e9

                self.sj_trig = 1

                rate_hz = 10.0  
                loop_rate = self.create_rate(rate_hz) 

                
            if self.sj_trig == 1:

                if self.initial_trig == 1:
                    if not self.mode_is_guided:
                        if self.current_state.mode == "GUIDED":
                            self.mode_is_guided = True
                            self.initial_waypoint_move = True
                            self.get_logger().info("Guided 모드로 변경 확인", throttle_duration_sec=1.0)
                        else:
                            self.set_mode("GUIDED")
                            self.get_logger().info("탐지 실패하여 Guided 모드로 변경", throttle_duration_sec=1.0)
                            return                      #여기서 return이 있어야 guided모드로 변경되는 시간 벌어다 줄듯
                    
                    if getattr(self, "initial_waypoint_move", False) and self.wait(2):
                        self.goto_qguided(self.waypoints[1].x_lat, self.waypoints[1].y_long, 8.0)
                        self.get_logger().info("초기 위치로 guided 명령 전송", throttle_duration_sec=1.0)
                        self.initial_waypoint_move = False                            
                    else:
                        pass

                    dist3d = self.calculate_3d_distance(self.current_gps.latitude, self.current_gps.longitude, self.rel_alt, self.waypoints[1].x_lat, self.waypoints[1].y_long, 8.0)
                    if dist3d > 2.0:
                        pass
                    elif dist3d < 2.0:
                        # self.mode_is_guided = False
                        self.get_logger().info("초기위치로 도착", throttle_duration_sec=1.0)
                        if self.wait(5):
                            self.trig = 0
                            self.sj_trig = 0
                            self.qrtl_trig += 1
                            print("-------------------------sibal")
                            self.initial_trig = 0

                gray = cv2.cvtColor(self.frame, cv2.COLOR_BGR2GRAY)
                blurred = cv2.GaussianBlur(gray, (9, 9), 2)

                ###################################################################################################################################################################
                # 객체 인식 파트 들어가는곳, 모든 객체에 대한 (output = x,y, 검출여부)
                # 검출 여부는 ids_center, ids_large와 같이 지정해주면 되고, 해당 변수로 착륙 프로세스가 진행됨. 
                # 해당 코드에서는 landing_0901 파일과 다르게 2개로 진행됨(large marker -> small marker) - 보조 마커는 우리 대회에서 안쓰니까 없앰
                # 혹시 3개로 진행한다면, 하나 더 추가해서(large marker -> small marker -> very small marker를 예로 들면,)
                # if np.all(self.ids_verysmall != None) and self.trig == 3:
                # 이런식으로 center marker에 대한 코드 다음에 이걸 넣어서 쓰면됨.
                # (if문은 large marker, center marker에 대한 검출 여부를 판단하는 수준과 동일한 수준에서 사용하고(들여쓰기에 관한 얘기임), 객체 인식은 이부분에서 해야됨)
                #
                # 유의할 점은 속도가 시뮬레이션과 실제가 아예 다르니 실험나가서 얻은 적당한 RC VALUE를 인가할 수 있도록 값을 조정해야함(꼭)
                # 지금 이 코드도 임의로 지정한 값이니 수정해서 사용하면됨(정렬해야하는 정도나, 속도 INPUT이나, 인식할 객체)
                ###################################################################################################################################################################

                # 여기서 corners_large랑 ids_large가 detected marker에 의한 변수임. ids_() = None or [0], 검출 여부를 판단한다고 보면됨
                self.corners_center, self.ids_center, rejectedImgPoints_center = aruco.detectMarkers(gray, self.aruco_dict_center, parameters=self.parameters)
                # gray = cv2.medianBlur(gray, 5) # medianBlur, GaussianBlur를 쓰기도 하는데, circle 검출 또는 검출하는거에 따라서 실험해보고 좋은걸 쓰는게?
                
                self.circles = cv2.HoughCircles(
                    blurred,
                    cv2.HOUGH_GRADIENT,
                    dp=1.2,
                    minDist=30,
                    param1=100,
                    param2=80,
                    minRadius=10,
                    maxRadius=0
                )

                self.R_m = 1.35

                # if copter reached home and cam image sended from MC
                if gray is not None and self.trig == 1:
                    print("precision landing start")
                    self.trig = 2
                    # self.markerless_trig = 1

                if self.circles is None and self.depth_value > 8:
                    self.new_trig = 1
                elif self.ids_center is None and self.depth_value < 8:
                    self.new_trig = 1


                # no marker detected(마커 검출 안되면 그 위치에서 상승해서 마커 찾을때까지 올라감. 이건 gps 위치랑 마커 위치랑 다를때를 생각한건데, 내려가는게 나을수도있음)
                if self.new_trig == 1 and self.depth_value > 2.0 :
                    self.initial_iter += 1
                    self.get_logger().info("NO LARGE MARKER,FINDING MARKER FOR LANDING", throttle_duration_sec = 1.0)
                    dt = 0.1
                    if self.initial_iter > 10:
                        rc_values = self.controller.velocity_yaw_to_rc(0, 0, -35, 0, dt) # rc value 3번째에 넣은 -20이 올라가는거임
                    if rc_values is None:
                        rc_values = self.controller.velocity_yaw_to_rc(0, 0, 0, 0, dt)
                    send_rc_channels(self.master, *rc_values)
                    self.get_logger().info(f"rc_value : {rc_values}", throttle_duration_sec=1.0)
                    # print(str(V_x_cmd)+"\t"+str(V_y_cmd)+"\t"+str(W_z_cmd))

                    if self.rel_alt > 12.0:
                        self.initial_trig = 1

                

                self.new_trig = 0
                # large marker detected first time
                # if np.all(self.circles != None): # and self.markerless_trig == 1:
                #     dt = 1
                    # rc_values = self.controller.velocity_yaw_to_rc(0, 0, -20, 0, dt)
                    # send_rc_channels(self.master, *rc_values)
                    # self.markerless_trig = 0
                    
                # large marker detected
                if (self.circles is not None) and (self.circles.size > 0) and (self.depth_value > 8.0):
                    self.initial_iter = 0
                    self.get_logger().info("---------------------------------------------", throttle_duration_sec=1.0)
                    self.get_logger().info("Large MARKER DETECTED", throttle_duration_sec=1.0)

                    self.cnt_large += 1
                    self.epoch += 1

                    # ---- HoughCircles 결과 정리 (N,3) float32 ----
                    circles = np.squeeze(self.circles).astype(np.float32)
                    if circles.ndim == 1:   # 후보 1개인 경우 (3,)
                        circles = circles[np.newaxis, :]

                    H, W = gray.shape[:2]
                    edges = cv2.Canny(gray, 80, 160)  # 필요시 튜닝

                    best_circle = None
                    best_score  = -1.0
                    RING = 2                 # 원 둘레 주변 고리 두께(픽셀)
                    MIN_SUPPORT = 0.25       # 엣지 지지도 임계값(0~1)

                    for cx, cy, r in circles:
                        ix, iy, ir = int(round(cx)), int(round(cy)), int(round(r))

                        # 프레임 경계/최소 크기 체크
                        if ir < 5 or ix < ir or iy < ir or ix + ir >= W or iy + ir >= H:
                            continue

                        # 고리(annulus) 마스크: [r-RING, r+RING]
                        ring = np.zeros((H, W), dtype=np.uint8)
                        cv2.circle(ring, (ix, iy), ir + RING, 255, -1)
                        if ir - RING > 0:
                            cv2.circle(ring, (ix, iy), ir - RING, 0, -1)

                        ring_idx = ring > 0
                        ring_pix = int(np.count_nonzero(ring_idx))
                        if ring_pix == 0:
                            continue

                        # 엣지 지지도(고리 내부 엣지 비율)
                        support = np.count_nonzero(edges[ring_idx]) / ring_pix
                        if support < MIN_SUPPORT:
                            continue

                        # "엣지가 잘 맞는 + 큰" 원 선호
                        score = support * ir  # 더 엄격: (support**2) * ir

                        if score > best_score:
                            best_score  = score
                            best_circle = (ix, iy, ir)

                    # 후보 없으면 종료
                    if best_circle is None:
                        self.get_logger().warn("No valid circle after filtering", throttle_duration_sec=1.0)
                        return

                    # ---- 바운딩 박스 (클리핑 포함) ----
                    x, y, r = best_circle
                    x1 = max(0, x - r);  y1 = max(0, y - r)
                    x2 = min(W - 1, x + r);  y2 = min(H - 1, y + r)
                    cv2.rectangle(self.frame, (x1, y1), (x2, y2), (0, 255, 0), 2)

                    # ---- 픽셀 -> 카메라 좌표계 ----
                    u, v   = float(x), float(y)
                    r_px   = float(r)
                    f      = float(self.camera_matrix[0, 0])  # fx (보통 fx=fy)
                    cx_    = float(self.camera_matrix[0, 2])
                    cy_    = float(self.camera_matrix[1, 2])
                    Z_m    = float(self.depth_value)          # 필요시: 원 내부/중앙 ROI의 depth median 사용 권장

                    X_m = (u - cx_) * Z_m / f
                    Y_m = (v - cy_) * Z_m / f
                

                    self.get_logger().info(f"[픽셀 중심] u={u}, v={v}, r={r_px}", once=True)
                    if self.depth_value is not None:
                        self.get_logger().info(f"[3D 좌표] X={X_m:.2f} m, Y={Y_m:.2f} m, Z={Z_m:.2f} m, depth_길이 : {self.depth_value*100:.2f}", throttle_duration_sec=1.0)
                    else:                        
                        self.get_logger().info(f"[3D 좌표] X={X_m:.2f} m, Y={Y_m:.2f} m, Z={Z_m:.2f} m", throttle_duration_sec=1.0)


                    # 원 그리는 코드, 같은 프레임에서 원이 많이 그려지는데, 이유를 모르겠음 나도(수정 필요-프레임 받아지는 rate가 코드 도는 rate보다 낮아서 그런것같음)
                    # cv2.circle(self.frame, (u, v), r_px, (0, 255, 0), 2)
                    # cv2.circle(self.frame, (u, v), 3, (0, 0, 255), -1)
                    cv2.putText(self.frame, f"Z={Z_m:.1f}cm", (int(u+10), int(v)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255,0,0), 1)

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
                    position_marker_large = "Large MARKER x={} y={} z={} yaw={}".format(self.kalmanfilter.stat_transform_translation_x,self.kalmanfilter.stat_transform_translation_y,self.kalmanfilter.stat_transform_translation_z, yaw_marker_large_kalman)
                    cv2.putText(self.frame, position_marker_large, (0, 100), self.font, 1, (0, 0, 255), 2, cv2.LINE_AA)

                    #################################################### circle detection ####################################################

                    #-- X_err
                    X_err = self.kalmanfilter.stat_transform_translation_y # image frame y-axis
                    V_x_cmd_saturation = -X_err * self.P_x_gain
                    del_V_x_cmd = abs(self.V_x_cmd_storage[self.cnt_large]-self.V_x_cmd_storage[self.cnt_large-1])

                    #-- Prevent Marker's peak data
                    if del_V_x_cmd > self.Prevent_peak_small :
                        V_x_cmd_saturation = self.V_y_cmd_storage[self.cnt_large-1]

                    #-- Saturation
                    if V_x_cmd_saturation > self.Saturation_linear_large :
                        V_x_cmd = self.Saturation_linear_large
                    elif V_x_cmd_saturation < -1*self.Saturation_linear_large:
                        V_x_cmd = -1*self.Saturation_linear_large
                    else :
                        V_x_cmd = V_x_cmd_saturation

                    #-- Y_err
                    Y_err = self.kalmanfilter.stat_transform_translation_x # image frame x-axis
                    V_y_cmd_saturation = -Y_err * self.P_y_gain
                    del_V_y_cmd = abs(self.V_y_cmd_storage[self.cnt_large]-self.V_y_cmd_storage[self.cnt_large-1])

                    #-- Prevent Marker's peak data
                    if del_V_y_cmd > self.Prevent_peak_small :
                        V_y_cmd_saturation = self.V_y_cmd_storage[self.cnt_large-1]

                    #-- Saturation - 아마 물리적인 한계로 걸어놓은 값으로 보임
                    if V_y_cmd_saturation > self.Saturation_linear_large :
                        V_y_cmd = self.Saturation_linear_large
                    elif V_y_cmd_saturation < -1*self.Saturation_linear_large:
                        V_y_cmd = -1*self.Saturation_linear_large
                    else :
                        V_y_cmd = V_y_cmd_saturation

                    #-- Heading_err
                    Heading_err = yaw_marker_large_kalman
                    W_z_cmd_saturation = Heading_err * self.P_heading_gain
                    del_W_z_cmd = abs(self.W_z_cmd_storage[self.cnt_large]-self.W_z_cmd_storage[self.cnt_large-1])

                    #-- Prevent Marker's peak data
                    if del_W_z_cmd > self.Prevent_peak_small :
                        W_z_cmd_saturation = self.W_z_cmd_storage[self.cnt_large-1]

                    #-- Saturation
                    if W_z_cmd_saturation > self.Saturation_angular_large : 
                        W_z_cmd = self.Saturation_angular_large
                    elif W_z_cmd_saturation < -1*self.Saturation_angular_large: 
                        W_z_cmd = -1*self.Saturation_angular_large
                    else :
                        W_z_cmd = W_z_cmd_saturation
                    
                    # velocity_cmd.header.stamp.secs = Pixhawk_time_secs
                    # velocity_cmd.header.stamp.nsecs = Pixhawk_time_nsecs


                    # self.get_logger().info(f"x-dir velocity is {V_x_cmd:.5f}", throttle_duration_sec=1.0)
                    # self.get_logger().info(f"y-dir velocity is {V_y_cmd:.5f}", throttle_duration_sec=1.0)
                    # self.get_logger().info(f"z-dir velocity is {W_z_cmd:.5f}", throttle_duration_sec=1.0)

                    self.velocity_cmd.twist.linear.x = float(V_x_cmd)
                    self.velocity_cmd.twist.linear.y = float(V_y_cmd)
                    self.velocity_cmd.twist.linear.z = float(0.0)
                    self.velocity_cmd.twist.angular.z = float(W_z_cmd)
                    #velocity_command_pub.publish(velocity_cmd)
                    
                    # if self.rel_alt > 2.0:
                    dt = 0.1
                    rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*50, V_y_cmd*50, 0, 0, dt)
                    # else:
                    #     dt = 0.1
                    #     if abs(self.kalmanfilter.stat_transform_translation_x) < 0.5 and abs(self.kalmanfilter.stat_transform_translation_y) < 0.5:
                    #         rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*100, V_y_cmd*100, 0, 0, dt)
                    #     elif abs(self.kalmanfilter.stat_transform_translation_x) < 0.5 and abs(self.kalmanfilter.stat_transform_translation_y) < 1:
                    #         rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*100, V_y_cmd*50, 0, 0, dt)
                    #     elif abs(self.kalmanfilter.stat_transform_translation_x) < 1 and abs(self.kalmanfilter.stat_transform_translation_y) < 0.5:
                    #         rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*50, V_y_cmd*100, 0, 0, dt)
                    #     elif abs(self.kalmanfilter.stat_transform_translation_x) < 1 and abs(self.kalmanfilter.stat_transform_translation_y) < 1:
                    #         rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*50, V_y_cmd*50, 0, 0, dt)

                    self.get_logger().info(f"rc_value: {rc_values}", throttle_duration_sec=1.0)
                    # send_rc_channels(self.master, *rc_values)
                    
                    print(f"---------------alt : {self.depth_value:.1f}")
                    print(f"transf_x : {self.kalmanfilter.stat_transform_translation_x:.4f}")
                    print(f"transf_y : {self.kalmanfilter.stat_transform_translation_y:.4f}")
                    # if x-direction error < 0.5 and y-direction_error < 0.5 and z-direction_angle_error < 0.09
                    # z값을 바꾸지 않고 마커 위에 정렬한다음에, 다음줄에 위치하는 "정렬됐다" 는 판단이 있을때만 하강함.
                    if abs(self.kalmanfilter.stat_transform_translation_x) < 2.0 and abs(self.kalmanfilter.stat_transform_translation_y) < 2.0:
                        # self.markerless_trig = 0
                        self.descend_trig = 1
                        self.landing_procedure_trig = 1

                    if self.descend_trig == 1:
                        #-- Send velocity command
                        self.get_logger().info("Descend", throttle_duration_sec=1.0)
                        # velocity_cmd.header.stamp.secs = Pixhawk_time_secs
                        # velocity_cmd.header.stamp.nsecs = Pixhawk_time_nsecs

                        self.velocity_cmd.twist.linear.x = 0.0
                        self.velocity_cmd.twist.linear.y = 0.0
                        self.velocity_cmd.twist.linear.z = -0.3
                        self.velocity_cmd.twist.angular.z = float(W_z_cmd)
                        #velocity_command_pub.publish(velocity_cmd)

                        dt = 0.1
                        rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*50, V_y_cmd*50, 35, 0, dt)
                        # send_rc_channels(self.master, *rc_values)
                        # time.sleep(0.1)
                        self.descend_trig = 0
                        # self.trig = 3
                        # print(str(V_x_cmd)+"\t"+str(V_y_cmd)+"\t"+str(W_z_cmd))

                    send_rc_channels(self.master, *rc_values)

                if self.ids_center == None:
                    self.get_logger().info("Aruco Marker is not detected", throttle_duration_sec=1.0)
                else:
                    self.get_logger().info("Aruco Marker is detected", throttle_duration_sec=1.0)
                # self.get_logger().info(f"ids center is {self.ids_center}", throttle_duration_sec=1.0)
                # print(f"ids center is {self.ids_center}")
                # print(f"self trig is {self.trig}")
                # if large marker not detected and small center marker detected
                # if np.all(self.ids_large == None) and np.all(self.ids_center != None) and self.trig == 3:
                # 여기가 내부 작은 마커 검출됐을때 수행하는거임. 구조는 동일함
                if np.all(self.ids_center != None) and self.depth_value < 8.0:
                    self.initial_iter = 0
                    self.get_logger().info("---------------------------------------------", throttle_duration_sec=1.0)

                    rvec_center, tvec_center, _ = aruco.estimatePoseSingleMarkers(self.corners_center, self.marker_size_small, self.camera_matrix, self.camera_distortion)
                    #-- Obtain the rotation matrix tag->camera
                    R_ct_center = np.matrix(cv2.Rodrigues(rvec_center[0])[0])
                    R_tc_center = R_ct_center.transpose()
                    RotationMatrix_center = np.matmul(self.R_flip, R_tc_center)

                    #-- Get the attitude in terms of euler (Needs to be flipped first)
                    roll_marker_center, pitch_marker_center, yaw_marker_center = rotationMatrixToEulerAngles(RotationMatrix_center)

                    q2 = euler_to_quaternion(roll_marker_center, pitch_marker_center, yaw_marker_center)
                    self.kalmanfilter.Kalman_Filter(3, 30.0, tvec_center[0][0][0],tvec_center[0][0][1], tvec_center[0][0][2], q2[1], q2[2], q2[3], q2[0])
                    roll_marker_center, pitch_marker_center, yaw_marker_center_kalman = euler_from_quaternion(
                        self.kalmanfilter.stat_transform_rotation_x,self.kalmanfilter.stat_transform_rotation_y, self.kalmanfilter.stat_transform_rotation_z, self.kalmanfilter.stat_transform_rotation_w)

                    #-- Print the small marker position
                    position_marker_center = "Small MARKER x={} y={} z={} yaw={}".format(self.kalmanfilter.stat_transform_translation_x,self.kalmanfilter.stat_transform_translation_y,self.kalmanfilter.stat_transform_translation_z, yaw_marker_center_kalman)
                    cv2.putText(self.frame, position_marker_center, (0, 150), self.font, 1, (0, 0, 255), 2, cv2.LINE_AA)

                    #-- X_err
                    X_err = self.kalmanfilter.stat_transform_translation_y # image frame y-axis
                    V_x_cmd_saturation = -X_err * self.P_x_gain
                    self.V_x_cmd_storage.append(V_x_cmd_saturation)
                    del_V_x_cmd = abs(self.V_x_cmd_storage[self.cnt_large]-self.V_x_cmd_storage[self.cnt_large-1])

                    #-- Prevent Marker's peak data
                    if del_V_x_cmd > self.Prevent_peak_small :
                        V_x_cmd_saturation = self.V_x_cmd_storage[self.cnt_large-1]

                    #-- Saturation
                    if V_x_cmd_saturation > self.Saturation_linear_small :
                        V_x_cmd = self.Saturation_linear_small
                    elif V_x_cmd_saturation < -1*self.Saturation_linear_small:
                        V_x_cmd = -1*self.Saturation_linear_small
                    else :
                        V_x_cmd = V_x_cmd_saturation

                    #-- Y_err
                    Y_err = self.kalmanfilter.stat_transform_translation_x # image frame x-axis
                    V_y_cmd_saturation = -Y_err * self.P_y_gain
                    self.V_y_cmd_storage.append(V_y_cmd_saturation)
                    del_V_y_cmd = abs(self.V_y_cmd_storage[self.cnt_large]-self.V_y_cmd_storage[self.cnt_large-1])

                    #-- Prevent Marker's peak data
                    if del_V_y_cmd > self.Prevent_peak_small :
                        V_y_cmd_saturation = self.V_y_cmd_storage[self.cnt_large-1]

                    #-- Saturation
                    if V_y_cmd_saturation > self.Saturation_linear_small :
                        V_y_cmd = self.Saturation_linear_small
                    elif V_y_cmd_saturation < -1*self.Saturation_linear_small:
                        V_y_cmd = -1*self.Saturation_linear_small
                    else :
                        V_y_cmd = V_y_cmd_saturation

                    #-- Heading_err
                    Heading_err = yaw_marker_center_kalman
                    W_z_cmd_saturation = Heading_err * self.P_heading_gain
                    self.W_z_cmd_storage.append(W_z_cmd_saturation)
                    del_W_z_cmd = abs(self.W_z_cmd_storage[self.cnt_large]-self.W_z_cmd_storage[self.cnt_large-1])

                    #-- Prevent from Marker's peak data
                    if del_W_z_cmd > self.Prevent_peak_small : 
                        W_z_cmd_saturation = self.W_z_cmd_storage[self.cnt_large-1]

                    #-- Saturation
                    if W_z_cmd_saturation > self.Saturation_angular_small : # 10 deg.
                        W_z_cmd = self.Saturation_angular_small # 10 deg/s
                    elif W_z_cmd_saturation < -1*self.Saturation_angular_small: 
                        W_z_cmd = -1*self.Saturation_angular_small
                    else :
                        W_z_cmd = W_z_cmd_saturation
                    
                    #-- Send velocity command                    
                    self.get_logger().info("Detect small marker", throttle_duration_sec=1.0)
                    # velocity_cmd.header.stamp.secs = Pixhawk_time_secs
                    # velocity_cmd.header.stamp.nsecs = Pixhawk_time_nsecs
                    self.velocity_cmd.twist.linear.x = float(V_x_cmd)
                    self.velocity_cmd.twist.linear.y = float(V_y_cmd)
                    self.velocity_cmd.twist.linear.z = float(-0.3)
                    self.velocity_cmd.twist.angular.z = float(W_z_cmd)
                    #velocity_command_pub.publish(velocity_cmd)

                     #-- Send velocity command
                    # print("Descend")
                    # velocity_cmd.header.stamp.secs = Pixhawk_time_secs
                    # velocity_cmd.header.stamp.nsecs = Pixhawk_time_nsecs

                    # if self.rel_alt > 2.0:
                    dt = 0.1
                    rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*50, V_y_cmd*50, 0, 0, dt)
                    # else:
                    #     dt = 0.1
                    #     if abs(self.kalmanfilter.stat_transform_translation_x) < 0.5 and abs(self.kalmanfilter.stat_transform_translation_y) < 0.5:
                    #         rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*100, V_y_cmd*100, 0, 0, dt)
                    #     elif abs(self.kalmanfilter.stat_transform_translation_x) < 0.5 and abs(self.kalmanfilter.stat_transform_translation_y) < 1:
                    #         rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*100, V_y_cmd*50, 0, 0, dt)
                    #     elif abs(self.kalmanfilter.stat_transform_translation_x) < 1 and abs(self.kalmanfilter.stat_transform_translation_y) < 0.5:
                    #         rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*50, V_y_cmd*100, 0, 0, dt)
                    #     elif abs(self.kalmanfilter.stat_transform_translation_x) < 1 and abs(self.kalmanfilter.stat_transform_translation_y) < 1:
                    #         rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*50, V_y_cmd*50, 0, 0, dt)

                    print(f"---------------alt : {self.depth_value:.1f}")
                    print(f"transf_x : {self.kalmanfilter.stat_transform_translation_x:.4f}")
                    print(f"transf_y : {self.kalmanfilter.stat_transform_translation_y:.4f}")
                    
                    self.get_logger().info(f"rc_value: {rc_values}", throttle_duration_sec=1.0)
                    # send_rc_channels(self.master, *rc_values)
                    if self.depth_value > 5.0:
                        if abs(self.kalmanfilter.stat_transform_translation_x) < 1.0 and abs(self.kalmanfilter.stat_transform_translation_y) < 1.0:
                            self.small_descend_trig = 1
                            self.landing_procedure_trig = 2
                    elif self.depth_value < 5.0:
                        if abs(self.kalmanfilter.stat_transform_translation_x) < 0.8 and abs(self.kalmanfilter.stat_transform_translation_y) < 0.8:
                            self.small_descend_trig = 1
                            self.landing_procedure_trig = 2                    

                    
                    if self.small_descend_trig == 1 and self.landing_procedure_trig == 2:
                        dt = 0.1
                        rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*50, V_y_cmd*50, 30, 0, dt)
                        # send_rc_channels(self.master, *rc_values)
                        self.get_logger().info("Descend", throttle_duration_sec=1.0)
                        self.small_descend_trig = 0

                    send_rc_channels(self.master, *rc_values)


                    
            if self.depth_value < 2.0:
                if self.wait(3):
                    dt = 0.1
                    rc_values = self.controller.velocity_yaw_to_rc(0, 0, 0, 0, dt)
                    send_rc_channels(self.master, *rc_values)
                    self.sj_trig = 2

            #-- show the frame to our screen
            # self.frame_resize = cv2.resize(self.frame, (640,480)) # 연산 부하때문에 해상도 낮춰놓음
            cv2.imshow("Image window", self.frame)
            cv2.waitKey(1)
            # if cv2.waitKey(1) & 0xFF == ord('q') :
            #     pass

            # if time.time() - last_change_time >= 5 and markerless_trig == 2:
                # self.get_logger().info("[Cam] Cam OFF!", throttle_duration_sec=1.0)
                # self.trig = 3
                # self.out.release()

            # try:
            #     if rclpy.ok():
            #         self.image_pub.publish(self.bridge.cv2_to_imgmsg(self.frame, "bgr8"))
            #         print("djaldjflajdlfjjjjjjjffffffffffffffffffffffffffffffffff")

            # except CvBridgeError as e:
            #     print(e)
        if self.sj_trig == 2:
            if self.current_state.mode == "QLAND":
                self.sj_trig = 3
                self.get_logger().info("QLAND 모드로 변경 확인", throttle_duration_sec=1.0)
            else:
                self.set_mode("QLAND")
                self.get_logger().info("탐지 실패하여 QLAND 모드로 변경", throttle_duration_sec=1.0)
                return  
            cv2.imshow("Image window", self.frame)
            cv2.waitKey(1)

        if self.sj_trig == 3:
            self.get_logger().info("QLAND 진행 중")
            cv2.imshow("Image window", self.frame)
            cv2.waitKey(1)
        # elif self.trig == 3:
        #     print("trig 3")
        # # elseif :
        #     print("[WP] Waypoint : " + str(self.wp_nows))

    # aruco_test의 서비스 수신    
    def start_landing_callback(self, request, response):
        self.get_logger().info("✅ 착륙 요청 수신 → ArUco 착륙 시작")
        if (not hasattr(self, 'process') or 
            self.process is None or 
            not self.process.is_alive()):
            self.get_logger().info("🚀 Starting new landing thread")
            self.process = Thread(target=self._landing_thread_wrapper)
            self.process.start()
            response.success = True
            response.message = "Landing started"
        else:
            self.get_logger().warn("⚠ Landing already running thread, skipping")
            response.success = False
            response.message = "Landing already running"
        self.landing_active = True
        self._landing_done = False
        return response    


# Wrapper thread that runs the original Image_converter then publishes completion

    def _landing_thread_wrapper(self):
        try:
            self.get_logger().info("🧵 Landing thread started")
            THRESH = 0.1
            VEL_THRESH = 0.15
            REQUIRED_COUNT = 100
            count = 0
            rate = self.create_rate(10.0)

            while rclpy.ok() and self.landing_active:
                alt = self.depth_value
                self.get_logger().info(f"[DBG] alt={alt:.2f}, vz={self.vz:.5f}, count={count}", throttle_duration_sec=1.0)

                if self.depth_value is not None and self.depth_value <= THRESH and (self.vz is None or abs(self.vz) <= VEL_THRESH):
                    count += 1
                else:
                    count = 0
                self.get_logger().info(f"count : {count}")
                if count >= REQUIRED_COUNT:
                    self.get_logger().info(f"✅ Landing complete (alt={alt:.2f} m, vz={self.vz})")
                    self._landing_done = True
                    # self.landing_active = False
                if count >= 150:
                    rclpy.shutdown()

                rate.sleep()
        except Exception as e:
            self.get_logger().error(f"❌ Landing thread crashed: {e}")

def main():
    rclpy.init()
    node = MissionNode()
    try:
        while rclpy.ok():
            rclpy.spin_once(node)
            if node._post_landing_check == True :
                break
    finally:
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
