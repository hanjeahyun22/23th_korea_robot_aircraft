## active 하면 됨
#! /usr/bin/env python3
import rclpy
from std_srvs.srv import Trigger
from std_msgs.msg import Bool, Float64, Float32, Float32MultiArray, Int8, Empty
from rclpy.node import Node
from mavros_msgs.srv import SetMode
from mavros_msgs.msg import State
from tf2_ros import TransformBroadcaster
import tf2_ros as tf2
import numpy as np
from threading import Thread
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data, QoSDurabilityPolicy, QoSHistoryPolicy
import os
import math, time, argparse, sys,  cv2
import cv2.aruco as aruco
import inspect, time
import signal
import threading
import rclpy.logging

from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image, NavSatFix, Imu
from mavros_msgs.msg import HomePosition, WaypointList, OverrideRCIn, WaypointReached, Waypoint
from geometry_msgs.msg import PoseStamped, TwistStamped, Twist

from matplotlib import pyplot as plt
from .kalmanfilter import Aruco_Res, euler_from_quaternion
from .vel_cmd_rc_real import MulticopterController, send_rc_channels
# from .vel_cmd_rc import MulticopterController, send_rc_channels
from rclpy.clock import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
from pymavlink import mavutil

USB = '/dev/ttyUSB0'

from .gripper_real import ST3215Gripper                                      # 모터용 추가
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
        super().__init__('rescue_node')
        
        self.current_state = None
        self._wait_table = {}
        self.waypoints = []
        self.waypoints_logged = False                           # waypoint received 한번만 띄우기 위해서 선언 근데 필요 없을꺼 같긴해
        # Velocity subscription for landing detection
        self.vz = None
        self.create_subscription(TwistStamped,'/mavros/local_position/velocity_body',self.vel_cb,qos_profile_sensor_data)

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
        self._terminating = False

        # ── 추가 ───────────────────────
        self._log_lock = threading.Lock()
        self._info_log   = self.get_logger()  # severity_=INFO
        self._warn_log   = rclpy.logging.get_logger('guided_node.warn')  # severity_=WARN
        self._log_throttle_table = {}
        # ──────────────────────────────────────────────────

        # landing control flag
        self.landing_active = False
        self.rel_alt = None  # 실시간 상대고도 저장
        # Create Trigger service server to start landing
        self.create_service(Trigger, "start_landing", self.start_landing_callback)
        # publisher to signal landing completion
        self.status_pub = self.create_publisher(Bool, "/landing/status", 10)
        self.create_timer(0.1, self._post_landing_check)

        # --- Publishers ---
        # self.image_pub = self.create_publisher(Image,'/camera',10)                   
        self.velocity_command_pub = self.create_publisher(TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        self.loiter_position_pub = self.create_publisher(PoseStamped, '/mavros/setpoint_position/local', 10)
        self.rcin_pub = self.create_publisher(OverrideRCIn, '/mavros/rc/override', 10)
        self.timer = self.create_timer(0.1, self.main_loop)
        self.object_info = self.create_publisher(Float32MultiArray, '/object_info', 10)
        self.yolo_mode_pub = self.create_publisher(Int8, '/yolo/mode', self.qos_fast)

        # --- Service client ---
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.terminate_srv = self.create_service(Trigger, 'terminate', self._on_terminate_srv)

        # --- Subscribers ---

        # ── __init__() 안, 다른 create_subscription 들 바로 아래 ──
        # self.curr_rel_alt = None

        self.create_subscription(Float32,'/local_alt_error', self.local_alt_error_cb, self.qos_fast)
        self.create_subscription(Float64,'/mavros/global_position/rel_alt', self.rel_alt_cb, qos_profile_sensor_data)
        self.create_subscription(State, '/mavros/state', self.state_cb, qos_reliable)                             
        # self.create_subscription(Image, '/downward_camera/image_raw',self.image_cb, self.qos_fast )
        # self.create_subscription(Image, '/camera/depth_camera/color/image_raw',self.intel_image_cb, self.qos_fast )
        # self.create_subscription(Image, '/depth_camera',self.depth_image_cb, 10 )

        # ---------------------------가제보 카메라---------------------------
        # self.create_subscription(Image, '/camera',self.image_cb, 1 )              
        # self.create_subscription(Image, '/camera',self.intel_image_cb, 1 )

        self.create_subscription(HomePosition, '/mavros/home_position/home',self.home_cb, 10)
        self.create_subscription(NavSatFix,'/mavros/global_position/global',self.global_position_cb,self.qos_profile_best_effort)
        self.create_subscription(NavSatFix, '/mavros/global_position/global', self.global_pose_cb, qos_profile_sensor_data)
        self.create_subscription(WaypointList, '/mavros/mission/waypoints',self.waypoints_cb, 10)
        self.create_subscription(NavSatFix,'/mavros/global_position/global',self.global_position_cb,self.qos_profile_best_effort)
        self.create_subscription(Twist, '/calculated/rc_cmd', self.calc_cb, self.qos_fast)
        self.create_subscription(Int8, '/yolo/detect', self.detect_cb, self.qos_fast)
        self.terminate_sub = self.create_subscription(Empty, '/fail_safe/terminate',self._on_terminate_msg, 10)

        self.depth_value = None
        self.create_subscription(Float32,'/depth_length_info',self.depth_callback, self.qos_fast)
        os.environ['YOLO_VERBOSE'] = 'False'

        # WGS84 상수
        self.WGS84_A = 6378137.0
        self.WGS84_F = 1 / 298.257223563
        self.WGS84_B = self.WGS84_A * (1 - self.WGS84_F)
        self.WGS84_E2 = 1 - (self.WGS84_B / self.WGS84_A) ** 2
        self.WGS84_E2_PRIME = (self.WGS84_A / self.WGS84_B) ** 2 - 1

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
        self.frame1 = None
        self.frame2 = None
        self.rel_alt1 = 0
        self.first_descend_trig =0                      #첫 기체 하강을 위한 하강 
        self.last_print_time_1 = 0                      #주기 로깅을 위한 변수
        self.last_print_time_2 = 0
        self.last_print_time_3 = 0
        self.basket = 0
        self.detect = 0                                   #yolo가 탐지 됐나 판단
        self.annotated = None
        self.precsison_hovering =0                       #정밀 제어를 위한 플래그
        self.center_x = None
        self.center_y = None
        self.R_flip  = np.zeros((3,3), dtype=np.float32)
        self.R_flip[0,0] = 1.0
        self.R_flip[1,1] = -1.0
        self.R_flip[2,2] = -1.0
        self.first_rescue_alt = 8.0                         # 수정사항
        #------------------------------------------------------------------------------------------------------------
        self.uh_latitude = 35.3214474                       # 수정사항 (조난자 위치)
        self.uh_longitude = 129.010323                     # 수정사항
        #------------------------------------------------------------------------------------------------------------
        self.drop_latitude = 35.3213706
        self.drop_longitude = 129.010484
        #------------------------------------------------------------------------------------------------------------
        self.landing_latitude = 35.3214429
        self.landing_longitude = 129.010396
        #------------------------------------------------------------------------------------------------------------
        self.x_camera_gain = 0.54
        self.y_camera_gain = 0.4
        #------------------------------------------------------------------------------------------------------------
        self.mode_is_guided = False
        self.initial_waypoint_move = False
        self.drop_check_waypoint_move = False
        self.grip_check_waypoint_move = False
        self.landing_waypoint_move = True
        self.drop_waypoint_move = True
        self.X_err_bound = 2.0
        self.Y_err_bound = 2.0
        self.grip_alt = 0.4
        self.grip_alt_err = 0.1
        self.check_alt = 6.0
        self.check_alt_err = 0.5
        self.rescue_trig = 0
        self.grip_trig = 0
        self.initial_trig = 0
        self.descend_rc = 1430
        self.ascent_rc = 1560
        self.hover_rc = 1515                            # 수정사항
        self._grip_iter = 0
        self.check_trig = 0
        self.drop_trig = 0
        self.mode_is_qloiter = False
        self.drop_alt = 5.0
        self.drop_alt_err = 0.5
        self.V_x_cmd = 0.0
        self.V_y_cmd = 0.0
        self.last_yolo_mode = 0
        self.yolo_mode = 0
        self.local_alt_error = 0.0
        self.initail_iter = 0
        self.hover_start_time = time.time()
        self.hover_time = False
        self.rescue_time = time.time()
        self.skip_count = 0
        self.rescue_hover_start_time = None
        self.rescue_skip = False

        # --- initialize ---
        self.br_ = tf2.TransformBroadcaster(self)
        self.velocity_cmd = TwistStamped()
        self.bridge = CvBridge()
        self.loiter_position = PoseStamped()
        self.aruco_dict_extra = aruco.getPredefinedDictionary(aruco.DICT_4X4_1000)
        self.aruco_dict_large = aruco.getPredefinedDictionary(aruco.DICT_5X5_1000)
        self.aruco_dict_center = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h10)
        self.parameters  = aruco.DetectorParameters()

        self.camera_matrix = np.array([[277.0*2, 0, 160.0*2],                                        #----------------------수정 필요
                          [0, 277.0*2, 120.0*2],
                          [0, 0, 1]])
        self.camera_distortion = np.array([0, 0, 0, 0, 0])
        self.marker_size_large = 3.0 # [m]
        self.marker_size_small = 0.1  # [m]
        
        self.V_x_cmd_storage=[]
        self.V_y_cmd_storage=[]
        self.W_z_cmd_storage=[]

        self.waypoints_list = []

        self.kalmanfilter = Aruco_Res()
        # self.font = cv2.FONT_HERSHEY_PLAIN
        # self.gripper = ST3215Gripper(serial_port="/dev/ttyACM0", sid=2)                         # 모터용 추가
        # self.gripper.open()

        self.rescue_alt = 1.5
        self.rescue_alt_err = 0.2

        self.grip_cli = self.create_client(Trigger, 'start_grip')
        self.grip_future = None
        self.grip_done = False
        self.grip_started = False
        self.status_sub = self.create_subscription(Bool, "/grip/status", self.grip_status_cb, 10)

        # ★ Release service & status
        self.release_cli = self.create_client(Trigger, 'start_release')
        self.release_future = None
        self.release_done = False
        self.release_started = False
        self.release_status_sub = self.create_subscription(Bool, '/release/status', self.release_status_cb, 10)

        # ★ post-release target: relative +1 m from grip_alt (0.5 + 1.0 = 1.5 m)
        self.post_release_alt = self.grip_alt + 1.0
        self.post_release_alt_err = 0.05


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
        
        self.master = mavutil.mavlink_connection(USB, baud=57600)
        # self.master = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
        self.master.wait_heartbeat()

        # --- controller ---
        self.controller = MulticopterController(master=self.master         #사용자 정의 class, vel_cmd_rc에 있음/ PID 제어기를 초기화하는 부분
                                                 ,kp=3, ki=0, kd=0)

        # --- 컴퓨터 부하가 크면 주석처리할것 ---                                  OpenCV를 이용해 드론 카메라 영상(또는 처리 결과 영상)을 동영상 파일로 저장
        # fourcc = cv2.VideoWriter_fourcc(*'XVID')
        # self.out = cv2.VideoWriter('output.avi', fourcc, 20.0, (640, 480))
        print("intialize ended")

    def local_alt_error_cb(self, val: Float32):
        self.local_alt_error = val.data

    def _publish_yolo_mode(self, val: Int8):
        if self.last_yolo_mode == val:
            return
        msg = Int8()
        msg.data = int(val)
        self.yolo_mode_pub.publish(msg)
        self.last_yolo_mode = val

    def calc_cb(self, msg: Twist):
        # 수신한 값 꺼내기
        self.V_x_cmd = msg.linear.x
        self.V_y_cmd = msg.linear.y
        self.kalmanfilter.stat_transform_translation_x = msg.angular.x
        self.kalmanfilter.stat_transform_translation_y = msg.angular.y

        # # 로그로 확인
        # self.get_logger().info(
        #     f"[RC_CMD] vx={vx:.3f}, vy={vy:.3f}, wz={wz:.3f}"
        # )

        # 내부 상태 변수 저장 (필요시)
        # self.last_vx = vx
        # self.last_vy = vy

        # 예: 리스트에 히스토리 저장 가능
        # self.vx_hist.append(vx)
        # self.vy_hist.append(vy)
        # self.wz_hist.append(wz)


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
    
    def detect_cb(self, msg: Int8):
        self.detect = int(msg.data)
    
    def grip_status_cb(self, msg: Bool):
        if msg.data:
            self.grip_done = True


    def release_status_cb(self, msg: Bool):
        if msg.data:
            self.release_done = True
            self.get_logger().info("✅ /release/status=True 수신(Release 완료)", throttle_duration_sec=1.0)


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

    def global_pose_cb(self, msg):
        self.current_gps = msg

    def state_cb(self, msg: State):
   
        self.current_state = msg

    def depth_callback(self, msg: Float32):
        self.depth_value = msg.data
        self.get_logger().debug(f"📏 받은 깊이값: {self.depth_value:.2f}", throttle_duration_sec=5.0)

    # Linear 거리 계산 함수
    def calculate_linear_distance(self, lat1, lon1, lat2, lon2):
        lat1, lon1, lat2, lon2 = map(np.radians, [lat1, lon1, lat2, lon2])
        dlat = lat2 - lat1
        dlon = lon2 - lon1
        a = np.sin(dlat / 2.0) ** 2 + np.cos(lat1) * np.cos(lat2) * np.sin(dlon / 2.0) ** 2
        c = 2 * np.arctan2(np.sqrt(a), np.sqrt(1 - a))
        distance = self.WGS84_A * c
        return distance

    # 3D 상 거리 계산 함수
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

    # def image_cb(self, msg: Image):
    #     try:
    #         self.frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
    #         self.frame1 = self.frame
            
    #     except CvBridgeError as e:
    #         self.get_logger().error(str(e))

    # def intel_image_cb(self, msg: Image):
    #     try:
    #         self.frame1 = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            
    #     except CvBridgeError as e:
    #         self.get_logger().error(str(e))
    

    # def depth_image_cb(self, msg: Image):
    #     try:
    #         self.frame2 = self.bridge.imgmsg_to_cv2(msg, desired_encoding='16UC1')
            
    #     except CvBridgeError as e:
    #         self.get_logger().error(str(e))

    def home_cb(self, msg: HomePosition):
        self.get_logger().info("HomePosition received", throttle_duration_sec=5.0)

    # def home_cb(self, msg: HomePosition):
    #     self.get_logger().info("Received HomePosition")

    def global_position_cb(self, msg: NavSatFix):
        self.get_logger().debug("Received Global Position", throttle_duration_sec=5.0)


    # def curr_rel_alt_cb(self, msg: Float64):
    #     """현재고도 콜백 ('/mavros/global_position/rel_alt')"""
    #     self.curr_rel_alt = msg.data

    def vel_cb(self, msg: TwistStamped):
        """Callback to store vertical velocity from body frame velocity topic."""
        self.vz = msg.twist.linear.z

    def log_throttle(self, level: str, period: float, msg: str):
        now = time.time()
        key = (level, msg)
        if now - self._log_throttle_table.get(key, 0) >= period:
            self._log_throttle_table[key] = now
            with self._log_lock:
                if level == 'info':
                    self._info_log.info(msg)
                else:  # 'warn'
                    self._warn_log.warn(msg)

    def rel_alt_cb(self, msg):
        val = msg.data
        # ── ⬇︎ 추가: 비정상 값(±200 m 초과) 필터 ─────────────────
        if abs(val) > 200:          # 한계는 필요하면 조정
            self.log_throttle(
                'warn',                   # 레벨
                5.0,                      # 같은 메시지는 5 초에 한 번만
                f"⚠️ rel_alt 가 이상치({val:.1f} m) → 무시하고 직전 값 유지"
            )
            return                      # self.rel_alt 갱신하지 않음
        # ────────────────────────────────────────────────
        self.rel_alt = val 
        self.get_logger().debug(f"📡 rel_alt: {self.rel_alt:.2f} m", throttle_duration_sec=1.0)
    

    def waypoints_cb(self, msg):
        # 처음 한 번(혹은 필요 시)만 알림
        if not self.waypoints_logged:
            self.get_logger().info(f"Waypoints received ({len(msg.waypoints)} items)")
            self.waypoints_logged = True

        # 리스트는 매번 갱신
        self.waypoints_list = msg.waypoints

    def imu_cb(self, msg: Imu):
        self.get_logger().info("Received IMU data")

    #------------------------------------------------------------------
    # 메인 타이머에서 landing_done 확인 → 알림 & 안전한 종료
    def _post_landing_check(self):
        if getattr(self, "_landing_done", False):
            self.get_logger().info("✅ Landing complete → publish & shutdown")
            self.status_pub.publish(Bool(data=True))
            # 잠깐 여유를 주고 안전 종료
            time.sleep(0.5)
            rclpy.shutdown()
    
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

    def main_loop(self):

        if self.current_state is None:
            return False
        
        if self.current_state.mode == "QRTL":
            self.get_logger().info("QRTL로 인한 코드 중지", once = True)
            # self.gripper.open()
            return False
        
        if self.current_state.mode == "RTL":
            self.get_logger().info("RTL로 인한 코드 중지", once = True)
            # self.gripper.open()
            return False
        
        current_time = time.time()
        rc_values = None
        if not self.landing_active:
            return

        self.get_logger().debug("main loop", throttle_duration_sec=10.0)
        
        if self.rel_alt is not None:                                # 고도가 안들올때를 대비함
            self.rel_alt1 = self.rel_alt
        else:
            self.rel_alt = self.rel_alt1

        if self.detect is None and self.rescue_trig != 1:              #이게 잘못됨. yolo탐지 안되는 구간에서 코드가 멈춤 지금은 rescue_trig가 2가 돼도 코드가 진행됨
            return
            
        if self.sj_trig == 0 or self.sj_trig != 10:                      # 여기도 1m 하강후에 sj_trig가 2여서 진행이 안됐음--------이거 항상 참이게 되는거 아닌가요?
            if self.skip_count == 2:
                self.get_logger().info("구조 실패---> 하기 위치로 이동", once = True)
                self.grip_trig = 10
                send_rc_channels(self.master, 0, 0, 1700, 0)
                if self.mode_is_qloiter:
                    if self.rel_alt > 8.0:
                        if not self.mode_is_guided:
                            # send_rc_channels(self.master, 0, 0, self.hover_rc, 0)
                            if self.current_state.mode == "GUIDED":
                                self.mode_is_guided = True
                                self.mode_is_qloiter = False
                                self.drop_check_waypoint_move = True
                                self.get_logger().info("Guided 모드로 변경 확인", throttle_duration_sec=1.0)
                            else:
                                self.set_mode("GUIDED")
                                self.get_logger().info("탐지 실패하여 Guided 모드로 변경", throttle_duration_sec=1.0)
                                return                      #여기서 return이 있어야 guided모드로 변경되는 시간 벌어다 줄듯
                elif self.mode_is_guided:
                    self.drop_check_waypoint_move = True            

                if getattr(self, "drop_check_waypoint_move", False) and self.wait(2):
                    self.goto_qguided(self.drop_latitude, self.drop_longitude, 10.0)
                    self.get_logger().info("하기 위치로 guided 명령 전송", once = True)
                    self.drop_check_waypoint_move = False
                    self.skip_count += 1
                dist3d = self.calculate_3d_distance(self.current_gps.latitude, self.current_gps.longitude, self.rel_alt, self.drop_latitude, self.drop_longitude, 10.0)
                if dist3d > 2.0:
                    pass
                elif dist3d < 2.0:
                    self.get_logger().info("하기위치로 도착", throttle_duration_sec=1.0)
                    if self.wait(5):
                        self.drop_trig = 1
                        self.sj_trig = 10
                    else:
                        return
            

            # --- QLOITER MODE, 해당 코드에서는 안돌아가서(이유모름) 직접 qloiter 실행해야함. 수정필요 ---
            if self.wp_nows == 0 and self.trig == 0:
                print("[WP] waypoint : 0")

                x = 0
                y = 0
                z = self.hover_rc                            # 수정사항
                yaw = 0

                # --- RC input, code 바뀜 ---
                send_rc_channels(self.master, x, y, z, yaw)
                print("✅1")
                if not self.mode_is_qloiter:
                    if self.current_state.mode == "QLOITER":
                        # ★ 안정화 타이머·플래그 초기화 (여기가 핵심)
                        self.mode_is_guided = False
                        self.mode_is_qloiter = True    
                        self.trig = 1               
                        self.get_logger().info("QLOITER detected (external switch) – stabilization window started")
                    else:
                        self.get_logger().info("QLOITER 모드 변환 대기중", throttle_duration_sec=1.0)
                        self.set_mode("QLOITER")
                        return False

            elif self.wp_nows == 0 and self.trig == 1:
                # print("[CAM] Cam ON!")
                # clock = Clock()
                # t = clock.now()
                # seconds = t.nanoseconds / 1e9
                self.sj_trig = 1                                # qloiter 명령안주게 해줌
                self._publish_yolo_mode(1)
                # rate_hz = 10.0  
                # loop_rate = self.create_rate(rate_hz)

            if self.first_descend_trig == 0:                                            # 구조 고도까지 하강하기
                self.get_logger().info("============================================",throttle_duration_sec=0.5)
                if self.rel_alt > self.first_rescue_alt:
                    send_rc_channels(self.master, 0, 0, 1430, 0)                        # 1400 값이 괜찮은지에 대해 논의 필요
                    self.get_logger().info("------------ 8m 까지 하강중 ------------",throttle_duration_sec=0.5)
                    self.get_logger().info(f"------------ alt : {self.rel_alt}m ------------",throttle_duration_sec=0.5)
                elif self.rel_alt < self.first_rescue_alt:
                    send_rc_channels(self.master, 0, 0, self.hover_rc, 0)
                    if self.wait(5):
                        self.first_descend_trig = 1                
                    self.get_logger().info("------------ 8 m에서 5초간 호버링 유지 중 ------------",throttle_duration_sec=0.5)
                self.get_logger().info("============================================",throttle_duration_sec=0.5)
                
            if self.sj_trig == 1 and self.first_descend_trig == 1:              #qloiter와 구조 고도로 내려오면 실행
                # -----------------------------------------------------------------------------------------------------------------------------------------------------------------
                # ---------------------------------------------------------------------------- 객체 인식 ----------------------------------------------------------------------------
                # -----------------------------------------------------------------------------------------------------------------------------------------------------------------

                # no marker detected(마커 검출 안되면 그 위치에서 상승해서 마커 찾을때까지 올라감. 이건 gps 위치랑 마커 위치랑 다를때를 생각한건데, 내려가는게 나을수도있음)
                if self.detect == 0 and self.initial_trig == 0:
                    dist = self.calculate_linear_distance(self.current_gps.latitude,  self.current_gps.longitude, self.uh_latitude, self.uh_longitude)
                    if dist >= 3.0:
                        self.initail_iter += 1
                        if self.initail_iter > 5:
                            self.initial_trig = 1
                            self.initail_iter = 0
                    elif dist < 3.0:                                    # 오차가 작으면 하강 해서 탐지 시도
                        if self.depth_value < 5.0:
                            dt = 0.1
                            self.get_logger().info(f"-------------- 이전 YOLO 추종 상승 중 iter: {self.initail_iter} --------------", throttle_duration_sec=0.5)
                            rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*50, self.V_y_cmd*50, -25, 0, dt)
                            send_rc_channels(self.master, *rc_values)
                            self.initail_iter += 1
                            if self.initail_iter > 30: 
                                self.initial_trig = 1
                                self.initail_iter = 0
                        else:
                            send_rc_channels(self.master, 0, 0, self.descend_rc, 0)   
                            self.get_logger().info("----------------- YOLO 탐지 실패로 인한 하강 -----------------", throttle_duration_sec=0.5)        
                    self.get_logger().info(f"----------- Yolo 탐지 실패----------- 거리 오차 {dist}m", throttle_duration_sec=0.5)
                
                if self.initial_trig == 1:
                    send_rc_channels(self.master, 0, 0, 1700, 0)
                    if self.rel_alt > 8.0:
                        if not self.mode_is_guided:
                            # send_rc_channels(self.master, 0, 0, self.hover_rc, 0)
                            if self.current_state.mode == "GUIDED":
                                self.mode_is_guided = True
                                self.mode_is_qloiter = False
                                self.initial_waypoint_move = True
                                self.get_logger().info("Guided 모드로 변경 확인", throttle_duration_sec=1.0)
                            else:
                                self.set_mode("GUIDED")
                                self.get_logger().info("탐지 실패하여 Guided 모드로 변경", throttle_duration_sec=1.0)
                                return                      #여기서 return이 있어야 guided모드로 변경되는 시간 벌어다 줄듯
                        
                    if getattr(self, "initial_waypoint_move", False) and self.wait(2):
                        self.goto_qguided(self.uh_latitude, self.uh_longitude, self.first_rescue_alt)
                        self.get_logger().info("구조 위치로 guided 명령 전송", throttle_duration_sec=1.0)
                        self.initial_waypoint_move = False
                        self.skip_count += 1
                    dist3d = self.calculate_3d_distance(self.current_gps.latitude, self.current_gps.longitude, self.rel_alt, self.uh_latitude, self.uh_longitude, self.first_rescue_alt)
                    if dist3d > 2.0:
                        pass
                    elif dist3d < 2.0:
                        self.get_logger().info("구조위치로 도착", throttle_duration_sec=1.0)
                        if self.wait(5):
                            self.trig = 0
                            self.first_descend_trig = 0
                            self.initial_trig = 0
                        else:
                            return
                            

                # # large marker detected first time
                # if self.detect == 1 and self.initial_trig == 0:
                #     dt = 1
                #     rc_values = self.controller.velocity_yaw_to_rc(0, 0, -20, 0, dt)
                #     send_rc_channels(self.master, *rc_values)
                #     # print("🚀3")

                # large marker detected
                if self.detect == 1 and self.initial_trig == 0:
                    self.initail_iter = 0
                    self.get_logger().info("============================================")
                    self.get_logger().info("----------------정밀제어 진행 중---------------") #, throttle_duration_sec=1.0)
                
                    # if self.trig != 4:
                    dt = 0.1
                    if self.depth_value > 2.0:
                        rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*50, self.V_y_cmd*50, 0, 0, dt)
                    else:
                        rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*80, self.V_y_cmd*80, 0, 0, dt)
                    
                    # elif self.trig == 4:
                    #     dt = 0.1
                    #     rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*80, self.V_y_cmd*80, 0, 0, dt)
                    
                    # send_rc_channels(self.master, *rc_values)
                    # print("🧵4")
                    # print(rc_values)

                    # --------------------------------------------------------------------------------------------------------------------------------------------------------------------
                    #-------------------------------------------------------------------x y 제어, 1m까지 하강---------------------------------------------------------------------------------------
                    # --------------------------------------------------------------------------------------------------------------------------------------------------------------------
                    # 1m 이내로 들어오면 하강 트리거 발동  --현재는 구조 고도 임
                    self.X_err_bound = self.x_camera_gain*self.depth_value/3
                    self.Y_err_bound = self.y_camera_gain*self.depth_value/3
                    
                    self.get_logger().info(f'--------------alt:{self.depth_value:.1f}---------------')
                    self.get_logger().info(f'X_err_bound:{self.X_err_bound:.3f},Y_err_bound:{self.Y_err_bound:.3f}')
                    self.get_logger().info(f'kalman_x:{self.kalmanfilter.stat_transform_translation_x:.3f},kalman_y:{self.kalmanfilter.stat_transform_translation_y:.3f}')


                    if abs(self.kalmanfilter.stat_transform_translation_x) < self.Y_err_bound and abs(self.kalmanfilter.stat_transform_translation_y) < self.X_err_bound and self.trig != 4:
                        self.descend_trig = 1                
                        # self.landing_procedure_trig = 1               # 쓸모 없을 듯
                    
                    if self.descend_trig == 1:
                        dt = 0.1
                        rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*50, self.V_y_cmd*50, 30, 0, dt)
                        self.descend_trig = 0
                        self.trig = 3

                    if self.depth_value is None:
                        pass
                    elif  self.depth_value < self.rescue_alt + 0.5:

                        self.trig = 4
                        self.precsison_hovering =1
                        if self.depth_value > self.rescue_alt:
                            send_rc_channels(self.master, 0, 0, 1430, 0)
                            self.get_logger().info("1.5 m 호버링을 위한 하강 중")
                            self.hover_iter = 0
                        elif (self.depth_value > (self.rescue_alt - self.rescue_alt_err) and self.depth_value < self.rescue_alt):                            
                            send_rc_channels(self.master, *rc_values)
                            self.get_logger().info(f"rc_value : {rc_values}")
                            if (abs(self.kalmanfilter.stat_transform_translation_x) < self.Y_err_bound and abs(self.kalmanfilter.stat_transform_translation_y) < self.X_err_bound):
                                self.hover_iter += 1
                                self.get_logger().info(f"1.5 m 호버링 진행 중  : {self.hover_iter} / 20 ")
                                if self.hover_iter > 15:
                                    self.rescue_trig = 1
                                    self.sj_trig = 2
                                    self.hover_iter = 0
                                    self.get_logger().info("🔄9 - 1.5 m 호버링 완료")
                        elif self.depth_value < (self.rescue_alt - self.rescue_alt_err):
                            self.hover_iter = 0
                            send_rc_channels(self.master, 0, 0, 1580, 0)
                            self.get_logger().info("1.5 m 호버링을 위한 상승 중")

                if rc_values is not None and self.precsison_hovering == 0:
                    send_rc_channels(self.master, *rc_values)
                    self.get_logger().info(f"rc_value : {rc_values}", throttle_duration_sec=0.5)

                self.precsison_hovering = 0
                # self.get_logger().info("============================================")
                

            if self.rescue_trig == 1 and self.grip_trig == 0:          
                if not hasattr(self, "hover_time"):
                    self.hover_start_time = time.time()
                    self.hover_time = True
                self.rescue_time = time.time()
                time_interval = self.rescue_time - self.hover_start_time
                if time_interval > 20.0:
                    self.get_logger().info("20초 호버링 완료 및 0.4 m 하강",throttle_duration_sec = 0.5)
                else:
                    send_rc_channels(self.master, 0, 0, 0, 0)
                    self.get_logger().info(f"{time_interval:.1f} / 20 초 호버링 진행 중",throttle_duration_sec = 0.5)
                    self.get_logger().info(f"--------- alt : {self.depth_value:.1f}m---------",throttle_duration_sec = 0.5)
                    self.get_logger().info("============================================",throttle_duration_sec = 0.5)
                    return

                self.get_logger().info("============================================",throttle_duration_sec = 0.5)
                self.annotated = None                                                                   # 여기서 None값을 줘야 이미지가 계속 업데이트 됨                               
                if self.depth_value > self.grip_alt:
                    send_rc_channels(self.master, 0, 0, 1430, 0)
                    self.get_logger().info("🔄10 ----------- 0.4 m 하강 중 -----------", throttle_duration_sec=0.5)
                    # self._hover_iter = 0
                elif (self.depth_value > (self.grip_alt - self.grip_alt_err) and self.depth_value < self.grip_alt):
                    send_rc_channels(self.master, 0, 0, self.hover_rc, 0)
                    self.get_logger().info("🔄10 ----------- 0.4 m 호버링 유지 중-----------", throttle_duration_sec=0.5)
                    # self._hover_iter += 1
                    if self.wait(10):
                        self.grip_trig = 1
                        self.rescue_trig = 0        
                        self.hover_time = False                                                    # ★★★ 추가: 다음 단계로 넘기며 접근 단계 종료
                        self.get_logger().info("🔄11 ----------- 0.4 m 호버링 완료 -----------", throttle_duration_sec=0.5)
                elif self.depth_value < (self.grip_alt - self.grip_alt_err):
                    send_rc_channels(self.master, 0, 0, self.ascent_rc, 0)
                    self.get_logger().info("🔄10 ----------- 0.4 m 상승 중 -----------", throttle_duration_sec=0.5)
                    # self._hover_iter = 0
                self.get_logger().info(f"--------- alt:{self.depth_value:.1f}m---------", throttle_duration_sec=0.5)
                # self.get_logger().info("============================================")/
                

            if self.grip_trig == 1:
                send_rc_channels(self.master, 0, 0, self.hover_rc, 0)
                self.get_logger().info("------------grip 시작------------", once=True)
                if self.rescue_hover_start_time is None:
                    self.rescue_hover_start_time = time.time()
                time_interval = time.time() - self.rescue_hover_start_time

                # if not hasattr(self, "hover_time"):
                #     self.hover_start_time = time.time()
                #     self.hover_time = True
                # self.rescue_time = time.time()
                # time_interval = self.rescue_time - self.hover_start_time
                if time_interval > 30.0:
                     self.grip_trig = 2
                else:
                    send_rc_channels(self.master, 0, 0, 0, 0)
                    self.get_logger().info(f"{time_interval:.1f} / 50 초 호버링 진행 중    alt: {self.depth_value:.1f}m")
                    # self.get_logger().info(f"--------- alt:{self.depth_value:.1f}---------", throttle_duration_sec=1.0)
                    # self.get_logger().info("============================================", throttle_duration_sec=1.0)
                    return

                # 0.5 m 유지(깊이값 있는 경우는 목표대역±err로 유지, 없으면 호버 RC)
                # if self.depth_value is not None:
                #     if self.depth_value > self.grip_alt:
                #         send_rc_channels(self.master, 0, 0, 1480, 0)     # 살짝 하강
                #     elif self.depth_value < (self.grip_alt - self.grip_alt_err):
                #         send_rc_channels(self.master, 0, 0, 1550, 0)     # 살짝 상승
                #     else:
                #         send_rc_channels(self.master, 0, 0, self.hover_rc, 0)  # 대역 내 → 호버
                # else:
                

                # print("---------------- 그리퍼 닫힘 완료 ----------------")
               
                # if self.gripper.close():  # 목표 위치 도달 후 True 반환
                #     print("---------------- 그리퍼 닫힘 완료 ----------------")
                #     self.grip_trig = 2
                # else:
                #     print("----------------그리퍼 닫힘 실패!----------------")
                #     return

            if self.grip_trig == 2:
                if self.rel_alt > self.check_alt:
                    send_rc_channels(self.master, 0, 0, self.descend_rc, 0)
                elif (self.rel_alt > (self.check_alt - self.check_alt_err) and self.rel_alt < self.check_alt):
                    send_rc_channels(self.master, 0, 0, self.hover_rc, 0)
                    self.get_logger().info("🔄----------6 m 호버링 ---------- ", throttle_duration_sec =1.0)
                    if self.wait(5.0):
                        self.get_logger().info("🔄----------6 m 호버링 완료---------- ", throttle_duration_sec =1.0)
                          # ★ 다음 단계(0.5m로 재하강)
                        # self.skip_count += 1
                        # if self.skip_count <= 2:
                        self.grip_trig = 3
                        # else:
                        #     self.grip_trig = 10 
                elif self.rel_alt < (self.check_alt - self.check_alt_err):
                    self.get_logger().info("⬆️ 고도 6 m로 상승중", throttle_duration_sec=2.0)
                    send_rc_channels(self.master, 0, 0, 1700, 0)


            if self.grip_trig == 3:                                 # 5m 상승
                if not self.mode_is_guided:
                    if self.current_state.mode == "GUIDED":
                        self.mode_is_guided = True
                        self.mode_is_qloiter = False
                        self.grip_check_waypoint_move = True
                        self.get_logger().info("Guided 모드로 변경 확인", throttle_duration_sec=1.0)
                    else:
                        self.set_mode("GUIDED")
                        self.get_logger().info("Guided 모드로 변경 중", throttle_duration_sec=1.0)
                        return                      #여기서 return이 있어야 guided모드로 변경되는 시간 벌어다 줄듯
                
                if getattr(self, "grip_check_waypoint_move", False) and self.wait(2):
                    self.goto_qguided(self.uh_latitude, self.uh_longitude, 8.0)
                    self.get_logger().info("파지 확인 위치로 guided 명령 전송", throttle_duration_sec=1.0)
                    self.grip_check_waypoint_move = False
                dist3d = self.calculate_3d_distance(self.current_gps.latitude, self.current_gps.longitude, self.rel_alt, self.uh_latitude, self.uh_longitude, 8.0)
                if dist3d > 2.0:
                    pass
                elif dist3d < 2.0:
                    self.grip_trig = 4
                    self._publish_yolo_mode(2)
                    self.get_logger().info("파지 확인 위치 8m 도착", throttle_duration_sec=1.0)

            if self.grip_trig == 4:                                 # 파지 성공 여부 확인 -------------------------------------------
                if not self.wait(10):
                    if self.detect == 1:                                                      #바운딩 박스가 안쳐지면 넘어감
                        self.get_logger().info(f"바구니 발견 / iter : {self._grip_iter}")
                        self._grip_iter += 1
                    else:                        
                        self.get_logger().info(f"바구니 발견 실패 / iter : {self._grip_iter}")
                else:
                    self.grip_trig = 5
                    self.rescue_skip = False

            if self._grip_iter > 30 and self.grip_trig == 5:            #------------------------------파지 실패------------------------------
                self.get_logger().info("------------- 파지 실패 -------------")
                if not getattr(self, "rescue_skip", False):
                    self.skip_count += 1
                    self.rescue_skip = True
                if self.skip_count == 2:
                    return
                # print("그리퍼 열기 시작")
                self._publish_yolo_mode(1)
                # if self.gripper.open():  # 목표 위치 도달 후 True 반환
                #     print("그리퍼 열림 완료 → 다음 코드 실행")
                # else:
                #     print("그리퍼 열기 실패!")
                #     return
                if getattr(self, "initial_waypoint_move", False) and self.wait(2):
                    self.goto_qguided(self.uh_latitude, self.uh_longitude, self.first_rescue_alt)
                    self.get_logger().info("구조자 위치로 guided 명령 전송", throttle_duration_sec=1.0)
                    self.initial_waypoint_move = False
                dist3d = self.calculate_3d_distance(self.current_gps.latitude, self.current_gps.longitude, self.rel_alt, self.uh_latitude, self.uh_longitude, self.first_rescue_alt)
                if dist3d > 2.0:
                    pass
                elif dist3d < 2.0:                                          # 초기화 확인할 것 !!!!!!!!! ---------------------------------------
                    self.trig = 0
                    self.first_descend_trig = 0
                    self.initial_trig = 0
                    self.grip_trig = 0
                    self._grip_iter = 0
                    self.get_logger().info("-------------------구조자 위치로 도착-------------------", throttle_duration_sec=1.0)

            elif self._grip_iter <= 30 and self.grip_trig == 5:              #------------------------------파지 성공------------------------------
                self.get_logger().info("------------- 파지 성공 -------------",throttle_duration_sec = 1.0)
                if getattr(self, "drop_waypoint_move", False) and self.wait(2):
                    self.goto_qguided(self.drop_latitude, self.drop_longitude, 10.0)
                    self.get_logger().info("하기 위치로 guided 명령 전송", throttle_duration_sec=1.0)
                    self.drop_waypoint_move = False
                dist3d = self.calculate_3d_distance(self.current_gps.latitude, self.current_gps.longitude, self.rel_alt, self.drop_latitude, self.drop_longitude, 10.0)
                if dist3d > 2.0:
                    pass
                elif dist3d < 2.0:                                       
                    self._grip_iter = 0
                    self.get_logger().info("-------------------하기위치로 도착-------------------", throttle_duration_sec=1.0)                    
                    self.drop_trig = 1
                    self.sj_trig = 10
                    send_rc_channels(self.master, 0, 0, self.hover_rc, 0)

        if self.sj_trig == 10:
            if self.drop_trig != 9:
                self.safe_dist = self.calculate_linear_distance(self.current_gps.latitude, self.current_gps.longitude, self.drop_latitude, self.drop_longitude)

                if self.safe_dist > 10:
                    send_rc_channels(self.master, 0, 0, 1700, 0)
                    if self.rel_alt > 8.0:
                        if not self.mode_is_guided:
                            if self.current_state.mode == "GUIDED":
                                self.mode_is_guided = True
                                self.mode_is_qloiter = False
                                self.safe_initial_trig = True
                                self.get_logger().info("Guided 모드로 변경 확인", throttle_duration_sec=1.0)
                            else:
                                self.set_mode("GUIDED")
                                self.get_logger().info("하기마커 탐지 실패하여 Guided 모드로 변경", throttle_duration_sec=1.0)
                                return
                    if getattr(self, "safe_initial_trig", False) and self.wait(2):
                        self.goto_qguided(self.drop_latitude, self.drop_longitude, 10.0)
                        self.get_logger().info("하기 위치로 guided 명령 전송", throttle_duration_sec=1.0)
                        self.safe_initial_trig = False
                    dist3d = self.calculate_3d_distance(self.current_gps.latitude, self.current_gps.longitude, self.rel_alt, self.drop_latitude, self.drop_longitude, 10.0)
                    if dist3d > 2.0:
                        pass
                    elif dist3d < 2.0:
                        self.get_logger().info("하기위치로 도착", throttle_duration_sec=1.0)
                        if self.wait(5):
                            self.drop_trig = 1
                        else:
                            return
                        
            if self.drop_trig == 1:                                     # 하기를 위해 Qloiter 모드 전환 
                if not self.mode_is_qloiter:
                    if self.current_state.mode == "QLOITER":
                        self.mode_is_qloiter = True
                        self.mode_is_guided = False
                        self.get_logger().info("Qloiter 모드로 변경 확인", throttle_duration_sec=1.0)
                        self.drop_trig = 2
                        self._publish_yolo_mode(3)
                    else:
                        self.set_mode("QLOITER")
                        self.get_logger().info("Qloiter 모드로 변경 중", throttle_duration_sec=1.0)
                        return 


            if self.drop_trig in (2, 3):
                # -----------------------------------------------------------------------------------------------------------------------------------------------------------------
                # ---------------------------------------------------------------------------- 객체 인식 ----------------------------------------------------------------------------
                # -----------------------------------------------------------------------------------------------------------------------------------------------------------------                 

                # no marker detected(마커 검출 안되면 그 위치에서 상승해서 마커 찾을때까지 올라감. 이건 gps 위치랑 마커 위치랑 다를때를 생각한건데, 내려가는게 나을수도있음)
                if self.detect == 0 and self.initial_trig == 0:
                    dist = self.calculate_linear_distance(self.current_gps.latitude,  self.current_gps.longitude, self.drop_latitude, self.drop_longitude)
                    if dist > 5.0:
                        self.initail_iter += 1
                        if self.initail_iter > 5:
                            self.initial_trig = 1
                            self.initail_iter = 0 
                    else:
                        if self.depth_value < 6.0:
                            dt = 0.1
                            self.get_logger().info(f"-------------- 이전 YOLO 추종 상승 중 iter: {self.initail_iter} --------------")
                            rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*50, self.V_y_cmd*50, -25, 0, dt)
                            send_rc_channels(self.master, *rc_values)
                            self.initail_iter += 1
                            if self.initail_iter > 30: 
                                self.initial_trig = 1
                                self.initail_iter = 0
                        else:
                            send_rc_channels(self.master, 0, 0, self.descend_rc, 0)   
                            self.get_logger().info("----------------- YOLO 탐지 실패로 인한 하강 -----------------", throttle_duration_sec=1.0) 
                
                if self.initial_trig == 1:
                    send_rc_channels(self.master, 0, 0, 1700, 0)
                    if self.rel_alt > 8.0:
                        if not self.mode_is_guided:
                            if self.current_state.mode == "GUIDED":
                                self.mode_is_guided = True
                                self.mode_is_qloiter = False
                                self.initial_waypoint_move = True                                
                                self.get_logger().info("Guided 모드로 변경 확인", throttle_duration_sec=1.0)
                            else:
                                self.set_mode("GUIDED")
                                self.get_logger().info("탐지 실패하여 Guided 모드로 변경", throttle_duration_sec=1.0)
                                return                      #여기서 return이 있어야 guided모드로 변경되는 시간 벌어다 줄듯
                        
                    if getattr(self, "initial_waypoint_move", False) and self.wait(2):
                        self.goto_qguided(self.drop_latitude, self.drop_longitude, 10.0)
                        self.get_logger().info("하기 위치로 guided 명령 전송", throttle_duration_sec=1.0)
                        self.initial_waypoint_move = False
                    dist3d = self.calculate_3d_distance(self.current_gps.latitude, self.current_gps.longitude, self.rel_alt, self.drop_latitude, self.drop_longitude, 10.0)
                    if dist3d > 2.0:
                        pass
                    elif dist3d < 2.0:
                        self.get_logger().info("하기위치로 도착", throttle_duration_sec=1.0)
                        if self.wait(5):
                            self.initial_trig = 0
                            self.drop_trig = 1
                            return
                    

                # Drop marker detected
                if self.detect == 1 and self.initial_trig == 0:
                    self.initail_iter = 0
                    # self.get_logger().info("----------------하기 정밀제어 진행 중---------------", throttle_duration_sec=1.0)

                    if self.drop_trig != 3:
                        dt = 0.1
                        rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*50, self.V_y_cmd*50, 0, 0, dt)
                    elif self.drop_trig == 3:
                        dt = 0.1
                        rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*80, self.V_y_cmd*80, 0, 0, dt)
                    #     if abs(self.kalmanfilter.stat_transform_translation_x) < 0.5 and abs(self.kalmanfilter.stat_transform_translation_y) < 0.5:
                    #         rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*500, self.V_y_cmd*500, 0, 0, dt)
                    #     elif abs(self.kalmanfilter.stat_transform_translation_x) < 0.5 and abs(self.kalmanfilter.stat_transform_translation_y) < 1:
                    #         rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*500, self.V_y_cmd*300, 0, 0, dt)
                    #     elif abs(self.kalmanfilter.stat_transform_translation_x) < 1 and abs(self.kalmanfilter.stat_transform_translation_y) < 0.5:
                    #         rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*300, self.V_y_cmd*500, 0, 0, dt)
                    #     elif abs(self.kalmanfilter.stat_transform_translation_x) < 1 and abs(self.kalmanfilter.stat_transform_translation_y) < 1:
                    #         rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*300, self.V_y_cmd*300, 0, 0, dt)

                    # --------------------------------------------------------------------------------------------------------------------------------------------------------------------
                    #-------------------------------------------------------------------x y 제어, 3m까지 하강---------------------------------------------------------------------------------------
                    # --------------------------------------------------------------------------------------------------------------------------------------------------------------------
                    # 1m 이내로 들어오면 하강 트리거 발동  --현재는 구조 고도 임
                    if abs(self.kalmanfilter.stat_transform_translation_x) < 1.0 and abs(self.kalmanfilter.stat_transform_translation_y) < 1.0 and self.drop_trig != 3:
                        self.descend_trig = 1
                        # self.landing_procedure_trig = 1               # 쓸모 없을 듯

                    if self.descend_trig == 1:
                        dt = 0.1
                        rc_values = self.controller.velocity_yaw_to_rc(self.V_x_cmd*50, self.V_y_cmd*50, 40, 0, dt)
                        self.descend_trig = 0

                    if self.rel_alt is None:
                        pass
                    elif  self.rel_alt < self.drop_alt + self.drop_alt_err:  # alt < 5.5
                        self.drop_trig = 3
                        self.precsison_hovering =1
                        if self.rel_alt > self.drop_alt:  # alt > 5
                            send_rc_channels(self.master, 0, 0, self.descend_rc, 0)
                        elif (self.rel_alt > (self.drop_alt - self.drop_alt_err) and self.rel_alt < self.drop_alt):   # 4.5<alt<5 
                            send_rc_channels(self.master, *rc_values)
                            self.get_logger().info("🔄8 - 5 m 호버링 유지 중(xy 정렬)", throttle_duration_sec =1.0)
                            if (abs(self.kalmanfilter.stat_transform_translation_x) < 0.5 and abs(self.kalmanfilter.stat_transform_translation_y) < 0.5):
                                if self.wait(5.0):
                                    self.drop_trig = 4
                                    self.get_logger().info("🔄9 - 5 m 호버링 완료", throttle_duration_sec =1.0)
                                    self._publish_yolo_mode(0)
                        elif self.rel_alt < (self.drop_alt - self.drop_alt_err):   # alt < 4.5 
                            send_rc_channels(self.master, 0, 0, self.ascent_rc, 0)

                if rc_values is not None and self.precsison_hovering == 0:
                    send_rc_channels(self.master, *rc_values)
                    self.get_logger().info(f"alt:{self.rel_alt:1f}  rc:{rc_values}", throttle_duration_sec =1.0)
                self.precsison_hovering = 0

            # ★ 3m에서 다시 0.5m로 내려와 호버
            if self.drop_trig == 4:
                self.get_logger().info("---------------------------------------------------",throttle_duration_sec = 0.5)
                if self.depth_value > 0.7:  # alt > 0.5
                    if self.depth_value > 2.0:
                        send_rc_channels(self.master, 0, 0, 1420, 0)
                    elif self.depth_value < 2.0:
                        send_rc_channels(self.master, 0, 0, 1430, 0)
                    self.get_logger().info("🔄10 -------- 0.5 m 하강 중 --------",throttle_duration_sec = 0.5)
                    self._hover_iter = 0
                elif (self.depth_value > (0.7 - self.grip_alt_err) and self.depth_value < 0.7):    # 0.4<alt<0.5
                    send_rc_channels(self.master, 0, 0, self.hover_rc, 0)
                    self.get_logger().info("🔄10 - 0.5 m 호버링 유지 중", throttle_duration_sec=0.5)
                    # self._hover_iter += 1
                    if self.wait(10):
                    # if self._hover_iter > 50:
                        self.drop_trig = 5
                        self.get_logger().info("🔄11 - 0.5m 호버링 완료", throttle_duration_sec=0.5)
                elif self.depth_value < (0.7 - self.grip_alt_err):    # alt <0.4
                    send_rc_channels(self.master, 0, 0, 1580, 0)
                    self.get_logger().info("🔄10 -------- 0.5 m 상승 중 --------",throttle_duration_sec = 0.5)
                    # self._hover_iter = 0
                self.get_logger().info(f"--------- alt:{self.depth_value:.1f}m---------",throttle_duration_sec = 0.5)
                self.get_logger().info(f"rc value : {rc_values}",throttle_duration_sec = 0.5)
                self.get_logger().info("---------------------------------------------------",throttle_duration_sec = 0.5)

            # ★ release 서비스 호출 및 완료 대기
            if self.drop_trig == 5:
                self.get_logger().info("🔄------------release 시작------------", once=True)
                # 0.5 m 유지(깊이값 있는 경우는 목표대역±err로 유지, 없으면 호버 RC)
                # if self.depth_value is not None:
                #     if self.depth_value > self.grip_alt:
                #         send_rc_channels(self.master, 0, 0, self.descend_rc, 0)     # 살짝 하강
                #     elif self.depth_value < (self.grip_alt - self.grip_alt_err):
                #         send_rc_channels(self.master, 0, 0, self.ascent_rc, 0)     # 살짝 상승
                #     else:
                #         send_rc_channels(self.master, 0, 0, self.hover_rc, 0)  # 대역 내 → 호버
                # else:
                #     send_rc_channels(self.master, 0, 0, self.hover_rc, 0)
                send_rc_channels(self.master, 0, 0, self.hover_rc, 0)
                print("그리퍼 열림 완료 → 다음 코드 실행")
                self.drop_trig = 6
                # if self.gripper.open():  # 목표 위치 도달 후 True 반환
                #     print("그리퍼 열림 완료 → 다음 코드 실행")
                #     self.drop_trig = 6
                # else:
                #     print("그리퍼 열기 실패!")
                #     return

            # ★ release 후 2m 상승 및 호버
            if self.drop_trig == 6:
                # self.get_logger().info("---------------------------------------------------")
                # if self.rel_alt > self.check_alt:
                #     send_rc_channels(self.master, 0, 0, self.descend_rc, 0)
                # elif (self.rel_alt > (self.check_alt - self.check_alt_err) and self.rel_alt < self.check_alt):
                #     send_rc_channels(self.master, 0, 0, self.hover_rc, 0)
                #     self.get_logger().info("🔄----------6 m 호버링 ---------- ", throttle_duration_sec =1.0)
                #     if self.wait(2.0):
                #         self.get_logger().info("🔄----------6 m 호버링 완료---------- ", throttle_duration_sec =1.0)
                #         self.drop_trig = 7
                # elif self.rel_alt < (self.check_alt - self.check_alt_err):
                #     self.get_logger().info("⬆️ 고도 6 m로 상승중", throttle_duration_sec=2.0)
                #     send_rc_channels(self.master, 0, 0, self.ascent_rc, 0)
                send_rc_channels(self.master, 0, 0, 1700, 0)
                self.get_logger().info("---------guided를 위한 8m 상승중---------", once = True)
                if self.rel_alt > 8.0:
                    self.drop_trig = 7
                self.get_logger().info(f"--------- alt:{self.rel_alt:.1f}m---------",throttle_duration_sec = 0.5)
                self.get_logger().info(f"rc value : {rc_values}",throttle_duration_sec = 0.5)
                self.get_logger().info("---------------------------------------------------",throttle_duration_sec = 0.5)
            
            # 5m 상승 후 버티포트로 이동
            if self.drop_trig == 7:
                send_rc_channels(self.master, 0, 0, 1700, 0)
                if not self.mode_is_guided:
                    if self.current_state.mode == "GUIDED":
                        self.mode_is_guided = True
                        self.mode_is_qloiter = False
                        self.drop_check_waypoint_move = True
                        self.get_logger().info("Guided 모드로 변경 확인", throttle_duration_sec=1.0)
                    else:
                        self.set_mode("GUIDED")
                        self.get_logger().info("Guided 모드로 변경 중", throttle_duration_sec=1.0)
                        return
                
                if getattr(self, "drop_check_waypoint_move", False) and self.wait(2):
                    self.goto_qguided(self.drop_latitude, self.drop_longitude, 10.0)
                    self.get_logger().info("10m 상승 위치로 guided 명령 전송", throttle_duration_sec=1.0)
                    self.drop_check_waypoint_move = False
                dist3d = self.calculate_3d_distance(self.current_gps.latitude, self.current_gps.longitude, self.rel_alt, self.drop_latitude, self.drop_longitude, 10.0)
                if dist3d > 3.0:
                    pass
                elif dist3d < 3.0:
                    self.drop_trig = 8
                    self.get_logger().info("10m 상승 위치 도착", throttle_duration_sec=1.0)

            if self.drop_trig == 8:
                if getattr(self, "landing_waypoint_move", False) and self.wait(2):
                    self.goto_qguided(self.landing_latitude, self.landing_longitude, 10.0)
                    self.get_logger().info("버티포트 위치로 guided 명령 전송", throttle_duration_sec=1.0)
                    self.landing_waypoint_move = False
                dist3d = self.calculate_3d_distance(self.current_gps.latitude, self.current_gps.longitude, self.rel_alt, self.landing_latitude, self.landing_longitude, 10.0)
                if dist3d > 2.0:
                    pass
                elif dist3d < 2.0:
                    self._qland_pending = True
                    self.drop_trig = 9
                    self.get_logger().info("버티포트 위치 10m 도착", throttle_duration_sec=1.0)
            if self.drop_trig == 9:
                # 2) RC 중립 후 3초 안정화 → QLAND
                if getattr(self, "_qland_pending", False):
                    self.get_logger().info("⏳ RC 중립 후 안정화 대기 (5.0s)...", throttle_duration_sec=1.0)
                    if self.wait(5.0):                          # ← 여기서 시간텀을 줌
                        # (선택) 오버라이드 간섭 방지: 잠깐 중립 유지 후 모드 전환
                        # send_rc_channels(self.master, 1505, 0, self.hover_rc, 0)
                        self.set_mode('QLAND')
                        self.get_logger().info("🛬 QLAND 진입")
                        self._qland_pending = False
                        self.drop_trig = 10
                        # 착륙 진행 상황 감시
                    
        #-- show the frame to our screen
        # if self.annotated is not None:
        #     # self.frame_resize = cv2.resize(self.annotated, (1280,720)) # 연산 부하때문에 해상도 낮춰놓음 실제 비행에서는 낮춰도 됨
            
        #     cv2.imshow("Image window", self.annotated)
        #     cv2.waitKey(1)
        # elif self.sj_trig ==2:
        #     cv2.imshow("Image window", self.frame)
        #     cv2.waitKey(1)
        # elif self.drop_trig in (4, 5, 6, 7, 8, 9):
        #     cv2.imshow("Image window", self.frame1)
        #     cv2.waitKey(1)

        # if cv2.waitKey(1) & 0xFF == ord('q') :
        # # if time.time() - last_change_time >= 5 and markerless_trig == 2:
        #     print("[Cam] Cam OFF!")
        #     self.trig = 3
        #     # self.out.release()

        # try:
        #     if rclpy.ok():
        #         self.image_pub.publish(self.bridge.cv2_to_imgmsg(self.frame, "bgr8"))

        # except CvBridgeError as e:
        #     print(e)

        # elif self.trig == 3:
        #     print("trig 3")

# Wrapper thread that runs the original Image_converter then publishes completion

    def _landing_thread_wrapper(self):
        try:
            self.get_logger().info("🧵 Landing thread started")
            THRESH = 0.01
            VEL_THRESH = 0.15
            REQUIRED_COUNT = 100
            count = 0
            rate = self.create_rate(10.0)

            while rclpy.ok() and self.landing_active:
                alt = self.depth_value
                self.get_logger().debug(f"[DBG] alt={alt}, vz={self.vz}, count={count}",throttle_duration_sec=10.0)

                if alt is not None and alt <= THRESH and (self.vz is None or abs(self.vz) <= VEL_THRESH):
                    count += 1
                else:
                    count = 0

                if count >= REQUIRED_COUNT:
                    self.get_logger().info(f"✅ Landing complete (alt={alt:.2f} m, vz={self.vz})", throttle_duration_sec=1.0)
                    self._landing_done = True
                    self.landing_active = False
                    return

                rate.sleep()
        except Exception as e:
            self.get_logger().error(f"❌ Landing thread crashed: {e}")

def main():
    rclpy.init()
    node = MissionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()