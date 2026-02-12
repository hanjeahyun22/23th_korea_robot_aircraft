#!/usr/bin/env python3

# =============================================================================================================================================    
# ============================                              코드 실행을 위한 import                                 ==============================
# ============================================================================================================================================= 

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data, QoSDurabilityPolicy, QoSHistoryPolicy
from sensor_msgs.msg import NavSatFix, TimeReference, Imu
from mavros_msgs.msg import State, Waypoint, WaypointReached, WaypointList
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL, WaypointPush, WaypointClear
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Float64, Float32, Empty
from pymavlink import mavutil
from math import radians, degrees, atan2, cos, sin
import numpy as np
import pandas as pd
import threading
from datetime import datetime
import csv
import sys
import os
import inspect, time

from std_srvs.srv import Trigger
from std_msgs.msg import Bool

# 로그 기록을 위해 추가
import math
USB = '/dev/ttyUSB0'

# =============================================================================================================================================    
# ============================                              클래스 구조 시작                                 ================================
# ============================================================================================================================================= 

class MissionNode(Node):
    def __init__(self):
        super().__init__('transition_test') # 노드 이름 설정

        self.terminate_srv = self.create_service(Trigger, 'terminate', self._on_terminate_srv)
        self.terminate_sub = self.create_subscription(Empty, '/fail_safe/terminate',
                                                    self._on_terminate_msg, 10)
        self._terminating = False

        self.waypoints = []

        # ── 추가 ───────────────────────
        self._log_lock = threading.Lock()
        self._info_log   = self.get_logger()  # severity_=INFO
        self._warn_log   = rclpy.logging.get_logger('transition_test_node.warn')  # severity_=WARN
        # ──────────────────────────────────────────────────

        # landing status flag & subscriber
        self.landing_done = False
        self.landing_started = False
        self.create_subscription(Bool, "/landing/status", self.landing_status_cb, 10)

        # Aruco-landing 서비스 클라이언트
        self.landing_cli = self.create_client(Trigger, 'start_landing')
        self.landing_future   = None  # Trigger future 저장용
        # landing_started flag unchanged

        # QoS 설정 (BEST_EFFORT로 변경)
        qos_reliable = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,     # ← 반드시 RELIABLE
            durability=QoSDurabilityPolicy.VOLATILE        # ← MAVROS 기본값과 맞춤
        )

        qos_besteffort = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.BEST_EFFORT,     # ← 반드시 RELIABLE
            durability=QoSDurabilityPolicy.VOLATILE        # ← MAVROS 기본값과 맞춤
        )

        qos_fast = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )

        ## 현장의 MSL 고도 측정 및 값 변경 필요
        ################################################################
        self.field_msl = 0.0
        ################################################################

        self.mean_value = 0
        self.mean_local_iter = 0

        self._last_reached_seq = -1   # ← 마지막으로 찍은 seq
        self._waypoints_logged = False

        self.local_rel_alt = None
        self.local_alt_error = 0.0

        self.auto_manual_flag = 0
        self._log_throttle_table = {}   # key → last_print_time

        # 현재 상태, 위치, GPS, 방향, 속도, 경로점 리스트, 경로점 인덱스, 미션 플래그, 경로점 플래그 초기화
        self.current_state = None
        self.current_pose = None
        self.current_gps = None
        self.current_heading = None
        self.current_speed = 0.0
        self.waypoints_list = []
        self.current_waypoint_index = 0.0
        self.mission_flag = 0.0
        self.waypoint_flag = 0.0
        self.vtol_mission_flag = None
        self.vtol_waypoint_flag = None
        self.waypoint_for_log = 1.0
        self.start_alt = 0.0
        self.ref_alt = None
        self.ref_lat = None
        self.ref_lon = None
        self.landing_flag = 0.0
        self.a = 0.0
        self.main_trg = False
        self.rel_alt = None
        self.local_rel_alt = None
        self.local_alt_error = 0.0
        self.heading_integral = 0
        self.start_time = time.time()

         # 현재 고도 퍼블리셔
        self.curr_rel_alt_pub = self.create_publisher(Float64, '/curr_rel_alt', 10)
        self.local_alt_error_pub = self.create_publisher(Float32, '/local_alt_error', qos_fast)
        self.curr_rel_alt = 0.0

        self.mode_is_guided = False   # GUIDED/QGUIDED 모드로 전환 완료했는지
        self.already_armed  = False   # ARM 이 한 번이라도 성공했는지
        self.arm_cmd_sent = False 

        self.ACCEPTANCE_RADIUS = 5.0
        self.LOITER_RADIUS = 60.0
        self.HEADING_TOLERANCE = 10.0
        self.FIXED_WING_SPEED = 20.0
        self.TURNING_FIXED_WING_SPEED = 15.0
        self.TRANSITION_SPEED = 12.0
        self.ROTARY_WING_SPEED = 5.0

        # WGS84 상수
        self.WGS84_A = 6378137.0
        self.WGS84_F = 1 / 298.257223563
        self.WGS84_B = self.WGS84_A * (1 - self.WGS84_F)
        self.WGS84_E2 = 1 - (self.WGS84_B / self.WGS84_A) ** 2
        self.WGS84_E2_PRIME = (self.WGS84_A / self.WGS84_B) ** 2 - 1

        # 로그 스레드 종료 이벤트
        self.log_thread_event = threading.Event()
        self.gps_time_sec = None  # GPS 시간 저장용 변수
        self.create_subscription(
            TimeReference,
            '/mavros/time_reference',
            self.time_reference_cb,
            qos_besteffort
        )
        self.create_subscription(Imu, '/mavros/imu/data', self.imu_cb, qos_profile_sensor_data)

        # CSV 로그 작성기 (후에 설정됨)
        self.csv_writer = None

        # 콜백 등록
        self.create_subscription(State, '/mavros/state', self.state_cb, qos_reliable)
        self.create_subscription(PoseStamped, '/mavros/local_position/pose', self.local_pose_cb, qos_profile_sensor_data)
        self.create_subscription(NavSatFix, '/mavros/global_position/global', self.global_pose_cb, qos_profile_sensor_data)
        self.create_subscription(Float64, '/mavros/global_position/compass_hdg', self.heading_cb, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, '/mavros/local_position/velocity_body', self.speed_cb, qos_profile_sensor_data)
        self.create_subscription(WaypointList, '/mavros/mission/waypoints', self.waypoints_cb, qos_reliable)
        self.create_subscription(WaypointReached, '/mavros/mission/reached', self.waypoint_reached_cb, qos_reliable)
        self.create_subscription(Float64,'/mavros/global_position/rel_alt', self.rel_alt_cb, qos_profile_sensor_data)

        # 퍼블리셔 등록
        self.velocity_pub = self.create_publisher(TwistStamped, '/mavros/setpoint_velocity/cmd_vel', qos_reliable)

        # 서비스 클라이언트 등록
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.wp_push_client = self.create_client(WaypointPush, '/mavros/mission/push')
        self.wp_clear_client = self.create_client(WaypointClear, '/mavros/mission/clear')

        ##############################################################################################################################
        # 서비스 클라이언트: 착륙 시작
        self.landing_cli = self.create_client(Trigger, 'start_landing')

        # 착륙 완료 상태 구독
        self.landing_done = False
        self.create_subscription(Bool, '/landing/status', self._landing_status_cb, 10)

        # 착륙 노드에 현재 상대고도 전달
        self.curr_alt_pub = self.create_publisher(Float64, '/landing/curr_alt', 10)

        ##############################################################################################################################

        self.get_logger().info("노드 초기화 완료")

        # MAVLink 연결
        self.master = None
        self.connect_to_mavlink()

        self.current_imu = None
        self._wait_table = {}          #  ←  반드시 한 줄 추가

        ### 시작 위치 변경 변수 ###
        self._guided_stab_start = None
        self._guided_stab_done  = False
        self._dyn_wp_pushed     = False
        self.elapsed = None

    def _landing_status_cb(self, msg: Bool):
        # 착륙 노드가 완료를 알리면 다음 단계로 진행
        if msg.data:
            self.landing_done = True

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

    # MAVLink 연결
    def connect_to_mavlink(self):
        try:
            self.master = mavutil.mavlink_connection(USB, baud=57600)
            # self.master = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
            self.master.wait_heartbeat()
            self.get_logger().info("MAVLink 연결 완료")
        except Exception as e:
            self.get_logger().error(f"MAVLink 연결 실패: {e}")
            rclpy.shutdown()
            
    # 좌표 변환 함수 (LLA -> ECEF)
    def lla_to_ecef(self, lat, lon, alt):
        lat = np.radians(lat)
        lon = np.radians(lon)
        xi = np.sqrt(1 - self.WGS84_E2 * np.sin(lat) ** 2)
        x = (self.WGS84_A / xi + alt) * np.cos(lat) * np.cos(lon)
        y = (self.WGS84_A / xi + alt) * np.cos(lat) * np.sin(lon)
        z = (self.WGS84_A * (1 - self.WGS84_E2) / xi + alt) * np.sin(lat)
        return x, y, z

    # 좌표 변환 함수 (ECEF -> ENU)
    def ecef_to_enu(self, x, y, z, lat0, lon0, alt0):
        x0, y0, z0 = self.lla_to_ecef(lat0, lon0, alt0)
        lat0 = np.radians(lat0)
        lon0 = np.radians(lon0)
        t = np.array([
            [-np.sin(lon0), np.cos(lon0), 0],
            [-np.sin(lat0)*np.cos(lon0), -np.sin(lat0)*np.sin(lon0), np.cos(lat0)],
            [np.cos(lat0)*np.cos(lon0), np.cos(lat0)*np.sin(lon0), np.sin(lat0)]
        ])
        dx = x - x0
        dy = y - y0
        dz = z - z0
        enu = np.dot(t, np.array([dx, dy, dz]))
        return enu[0], enu[1], enu[2]

    # 좌표 변환 함수 (ENU -> ECEF)
    def enu_to_ecef(self, xEast, yNorth, zUp, lat0, lon0, alt0):
        x0, y0, z0 = self.lla_to_ecef(lat0, lon0, alt0)
        lat0 = np.radians(lat0)
        lon0 = np.radians(lon0)
        t_inv = np.array([
            [-np.sin(lon0), -np.sin(lat0)*np.cos(lon0), np.cos(lat0)*np.cos(lon0)],
            [np.cos(lon0), -np.sin(lat0)*np.sin(lon0), np.cos(lat0)*np.sin(lon0)],
            [0, np.cos(lat0), np.sin(lat0)]
        ])
        ecef = np.dot(t_inv, np.array([xEast, yNorth, zUp]))
        x = ecef[0] + x0
        y = ecef[1] + y0
        z = ecef[2] + z0
        return x, y, z

    # 좌표 변환 함수 (ECEF -> LLA)
    def ecef_to_lla(self, x, y, z):
        p = np.sqrt(x ** 2 + y ** 2)
        theta = np.arctan2(z * self.WGS84_A, p * self.WGS84_B)
        lon = np.arctan2(y, x)
        lat = np.arctan2(z + self.WGS84_E2_PRIME * self.WGS84_B * np.sin(theta) ** 3,
                         p - self.WGS84_E2 * self.WGS84_A * np.cos(theta) ** 3)
        N = self.WGS84_A / np.sqrt(1 - self.WGS84_E2 * np.sin(lat) ** 2)
        alt = p / np.cos(lat) - N
        lat = np.degrees(lat)
        lon = np.degrees(lon)
        return lat, lon, alt

    # 좌표 변환 함수 (ENU -> LLA)
    def enu_to_lla(self, xEast, yNorth, zUp, lat0, lon0, alt0):
        x, y, z = self.enu_to_ecef(xEast, yNorth, zUp, lat0, lon0, alt0)
        lat, lon, alt = self.ecef_to_lla(x, y, z)
        return lat, lon, alt

    # 좌표 변환 함수 (LLA -> ENU)
    def lla_to_enu(self, lat, lon, alt, lat0, lon0, alt0):
        x, y, z = self.lla_to_ecef(lat, lon, alt)
        xEast, yNorth, zUp = self.ecef_to_enu(x, y, z, lat0, lon0, alt0)
        return xEast, yNorth, zUp

    def euler_from_quaternion(self, x, y, z, w):
        # Roll (x-axis rotation)
        sinr_cosp = 2 * (w * x + y * z)
        cosr_cosp = 1 - 2 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)

        # Pitch (y-axis rotation)
        sinp = 2 * (w * y - z * x)
        pitch = math.asin(sinp) if abs(sinp) < 1 else math.copysign(math.pi / 2, sinp)

        # Yaw (z-axis rotation)
        siny_cosp = 2 * (w * z + x * y)
        cosy_cosp = 1 - 2 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        return roll, pitch, yaw
       
    # CSV 파일에서 경로점 읽기 함수
    def read_waypoints_from_csv(self, file_path):
        df = pd.read_csv(file_path)  # CSV 파일 읽기
        waypoints = []  # 경로점 리스트 초기화
        for index, row in df.iterrows():
            lat = float(row['lat'])
            lon = float(row['lon'])
            alt = float(row['alt'])

            wp = Waypoint()
            wp.frame = 3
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


    # 경로점 설정 함수 (WaypointPush 서비스 호출)
    def set_waypoints(self, waypoints):

        # 0) 기존 미션을 지워 두는 편이 안전 (실패해도 경고만 출력)
        if self.wp_clear_client.wait_for_service(timeout_sec=1.0):
            clr_req   = WaypointClear.Request()
            clr_fut   = self.wp_clear_client.call_async(clr_req)
            rclpy.spin_until_future_complete(self, clr_fut)
            if not clr_fut.result() or not clr_fut.result().success:
                self.get_logger().warn("Mission clear failed (continuing)…")
        else:
            self.get_logger().warn("WaypointClear service not available, skipping clear")

        # 1) PUSH
        if not self.wp_push_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("/mavros/mission/push service not available")
            return False

        req               = WaypointPush.Request()
        req.start_index   = 0
        req.waypoints     = waypoints

        fut = self.wp_push_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut)
        resp = fut.result()

        # 2) 결과 체크
        if resp and resp.success and resp.wp_transfered == len(waypoints):
            self.get_logger().info(f"Waypoints uploaded ({resp.wp_transfered} items)")
            return True
        else:
            transferred = 0 if resp is None else resp.wp_transfered
            self.get_logger().error(f"Waypoint upload failed (sent {transferred}/{len(waypoints)})")
            return False

    # 경로점 수신 콜백 함수
    def waypoints_cb(self, msg):
        # 처음 한 번(혹은 필요 시)만 알림
        if not self._waypoints_logged:
            self.get_logger().info(f"Waypoints received ({len(msg.waypoints)} items)")
            self._waypoints_logged = True

        # 리스트는 매번 갱신
        self.waypoints_list = msg.waypoints

    # 경로점 도달 콜백 함수
    def waypoint_reached_cb(self, msg):
        # 중복이면 무시
        if msg.wp_seq == self._last_reached_seq:
            return
        self._last_reached_seq = msg.wp_seq

        # 실제로 바뀐 경우에만 로그·변수 갱신
        self.get_logger().info(f"Waypoint reached: {msg.wp_seq}")
        self.waypoint_flag = msg.wp_seq

    # 원하는 waypoint의 허용오차 조정 함수
    def set_waypoint_tolerance(self, waypoints, index, tolerance):
        if index < len(waypoints):
            waypoints[index].param2 = tolerance
        else:
            self.get_logger().warn(f"Waypoint index {index} out of range")

    # 추가 경로점들을 생성하기 위해 연장된 두 선분에 접하는 원을 이용한 함수
    def WP_gen_one_turn(self, wp_s, wp_m, wp_e, R):
        wp1 = np.array(self.lla_to_enu(wp_s[0], wp_s[1], wp_s[2], wp_m[0], wp_m[1], wp_m[2]))
        wp2 = np.array([0, 0, 0])
        wp3 = np.array(self.lla_to_enu(wp_e[0], wp_e[1], wp_e[2], wp_m[0], wp_m[1], wp_m[2]))

        v21 = wp1 - wp2
        v23 = wp3 - wp2
        d21 = np.linalg.norm(v21)
        d23 = np.linalg.norm(v23)

        theta = np.arccos(np.dot(v21, v23) / (d21 * d23))
        theta2 = np.pi - theta

        uv12 = -v21 / d21
        uv32 = -v23 / d23
        uv_loit = (uv12 + uv32) / np.linalg.norm(uv12 + uv32)

        uv12p = np.array([uv12[1], -uv12[0], uv12[2]])
        uv32p = np.array([uv32[1], -uv32[0], uv32[2]])

        if np.cross(uv12, uv32)[2] > 0:
            if np.cross(uv12, uv12p)[2] > 0:
                uv12p = -uv12p
            if np.cross(uv32, uv32p)[2] < 0:
                uv32p = -uv32p
        else:
            if np.cross(uv12, uv12p)[2] < 0:
                uv12p = -uv12p
            if np.cross(uv32, uv32p)[2] > 0:
                uv32p = -uv32p

        wp_sl = wp2 + R * uv12p
        wp_el = wp2 + R * uv32p
        d_ml = np.sqrt(4 * R**2 - R**2 * (np.sin(0.5 * theta2))**2) - R * np.cos(0.5 * theta2)

        wp_ml = wp2 + d_ml * uv_loit
        WP_sp = 0.5 * (wp_sl + wp_ml)
        WP_ep = 0.5 * (wp_el + wp_ml)

        nwp1 = self.enu_to_lla(WP_sp[0], WP_sp[1], WP_sp[2], wp_m[0], wp_m[1], wp_m[2])
        nwp2 = self.enu_to_lla(wp_ml[0], wp_ml[1], wp_ml[2], wp_m[0], wp_m[1], wp_m[2])
        nwp3 = self.enu_to_lla(WP_ep[0], WP_ep[1], WP_ep[2], wp_m[0], wp_m[1], wp_m[2])

        return nwp1, nwp2, nwp3

    # 회전 경로점 삽입 함수
    def add_turning_waypoints(self, waypoints, index, radius, altitudes):
        WP1 = [waypoints[index - 1].x_lat, waypoints[index - 1].y_long, waypoints[index - 1].z_alt]
        WP2 = [waypoints[index].x_lat, waypoints[index].y_long, waypoints[index].z_alt]
        WP3 = [waypoints[index + 1].x_lat, waypoints[index + 1].y_long, waypoints[index + 1].z_alt]

        NWP1, NWP2, NWP3 = self.WP_gen_one_turn(WP1, WP2, WP3, radius)

        ex_waypoints = [
            Waypoint(frame=3, command=16, is_current=False, autocontinue=True, param1=0.0, param2=6.0, param3=0.0, param4=0.0,
                     x_lat=NWP1[0], y_long=NWP1[1], z_alt=float(altitudes[0])),
            Waypoint(frame=3, command=18, is_current=False, autocontinue=True, param1=0.0, param2=1.0, param3=90.0, param4=1.0,
                     x_lat=NWP2[0], y_long=NWP2[1], z_alt=float(altitudes[1])),
            Waypoint(frame=3, command=16, is_current=False, autocontinue=True, param1=0.0, param2=6.0, param3=0.0, param4=0.0,
                     x_lat=NWP3[0], y_long=NWP3[1], z_alt=float(altitudes[2]))
        ]

        return waypoints[:index + 1] + ex_waypoints + waypoints[index + 1:]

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



    # Send waypoint 함수
    def send_waypoint(self, lat, lon, alt):
        if self.master:
            self.master.mav.mission_item_int_send(
                self.master.target_system,                       # uint8
                self.master.target_component,                    # uint8
                0,                                               # seq: uint16 (정수)
                mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
                mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
                0,                                               # current: uint8 (0 = non-current)
                1,                                               # autocontinue: uint8 (1 = 자동 진행)
                0.0,                                             # param1
                0.0,                                             # param2
                0.0,                                             # param3
                0.0,                                             # param4
                int(lat * 1e7),                                  # x (위도 *1e7)
                int(lon * 1e7),                                  # y (경도 *1e7)
                float(alt),                                      # z (고도 m)
                mavutil.mavlink.MAV_MISSION_TYPE_MISSION        # mission type (uint8)
            )

    # Copter/QuadPlane 의 GUIDED ( QGUIDED ) 모드에서 목표점 이동 함수
    # QGUIDED 모드에서 멀티로터를 지정 좌표로 이동시킨다.
    # yaw   : 목표 헤딩(도).   np.nan → 현 헤딩 유지
    # alt   : 상대고도(m).     절대고도로 쓰려면 frame 바꿔도 OK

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


    def enable_guided_nav(self):
        """Plane/QuadPlane에서 DO_REPOSITION이 먹도록 NAV_GUIDED_ENABLE=1 전송"""
        if not self.master:
            return
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_GUIDED_ENABLE,  # 92
            0,   # confirmation
            1,   # p1 = 1 → enable
            0,0,0,0,0,0
        )
        self.get_logger().info("NAV_GUIDED_ENABLE sent")


    # 로그 기록 함수
    def log_thread(self, writer):
        hz = 10.0
        period = 1.0 / hz
        next_t = time.monotonic()
        flush_every = 10   # 1초마다 flush
        i = 0

        while rclpy.ok() and not self.log_thread_event.is_set():
            # 10 Hz 주기 정밀 유지
            now = time.monotonic()
            if now < next_t:
                time.sleep(next_t - now)
            next_t += period

            # 콜백 업데이트는 메인 스레드에서만 수행해야 함 → 여기서는 읽기만
            if self.current_gps is None or self.current_imu is None:
                continue

            # 위도/경도
            lat = self.current_gps.latitude
            lon = self.current_gps.longitude
            lat_str = f"{lat:.6f}"
            lon_str = f"{lon:.6f}"

            # 자세/가속도
            q = self.current_imu.orientation
            roll, pitch, yaw = self.euler_from_quaternion(q.x, q.y, q.z, q.w)
            ax = self.current_imu.linear_acceleration.x
            ay = self.current_imu.linear_acceleration.y
            az = self.current_imu.linear_acceleration.z

            # GPS Time (없으면 헤더 시간)
            ros_header_time = (self.current_gps.header.stamp.sec +
                            self.current_gps.header.stamp.nanosec * 1e-9)
            gps_time = self.gps_time_sec if self.gps_time_sec else ros_header_time

            # ── 고도: rel_alt 우선, None/이상치면 대체값 ───────────────────
            rel = self.rel_alt
            if rel is None or not np.isfinite(rel) or abs(rel) > 200.0:
                # 대체: GPS AMSL - 이륙 시 AMSL
                start_alt = self.start_alt if self.start_alt is not None else self.current_gps.altitude
                rel = (self.current_gps.altitude - start_alt)
            # 착륙 노드 안정 판정용: 현재 상대고도 계속 퍼블리시
            try:
                self.curr_alt_pub.publish(Float64(data=float(rel)))
            except Exception:
                pass


            msl_log = rel + float(self.field_msl)

            # CSV 출력
            writer.writerow({
                "자동/수동 Flag": self.auto_manual_flag,
                "경로점":        self.waypoint_for_log,
                "GPS Time":     f"{gps_time:.5f}",
                "Latitude":     lat_str,
                "Longitude":    lon_str,
                "Altitude":     f"{msl_log:.1f}",
                "Ax":           f"{ax:.2f}",
                "Ay":           f"{ay:.2f}",
                "Az":           f"{az:.2f}",
                "roll":         f"{roll:.2f}",
                "pitch":        f"{pitch:.2f}",
                "yaw":          f"{yaw:.2f}",
            })

            i += 1
            if self.csvfile and (i % flush_every == 0):
                self.csvfile.flush()


    # ===================== 상태 콜백 함수 =====================

    # ───────────── IMU 콜백 추가 (클래스 내부) ─────────────
    def imu_cb(self, msg: Imu):
        self.current_imu = msg

    # ───────────── gps time 콜백 추가 (클래스 내부) ─────────────
    def time_reference_cb(self, msg: TimeReference):
        """ /mavros/time_reference 콜백 → GPS Time(float 초 단위) 저장 """
        self.gps_time_sec = msg.time_ref.sec + msg.time_ref.nanosec * 1e-9

    def state_cb(self, msg: State):
        self.current_state = msg
        # manual_input == True  →  스틱을 사용 중 → 수동(0)
        # manual_input == False →  자동 모드 운용  → 자동(1)
        self.auto_manual_flag = 0 if msg.manual_input else 1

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
            return                      # self.rel_alt 갱신하지 않음
        # ────────────────────────────────────────────────

        self.local_rel_alt = val 

    def global_pose_cb(self, msg):
        self.current_gps = msg
        self.curr_rel_alt = (self.rel_alt
                            if self.rel_alt is not None
                            else self.current_gps.altitude - self.start_alt)
        alt_msg = Float64()
        alt_msg.data = self.curr_rel_alt
        self.curr_rel_alt_pub.publish(alt_msg)

    def heading_cb(self, msg):
        self.current_heading = msg.data

    def speed_cb(self, msg):
        v = msg.twist.linear
        self.current_speed = np.sqrt(v.x**2 + v.y**2 + v.z**2)


    def landing_status_cb(self, msg: Bool):
        """Callback: sets landing_done when /landing/status is True"""
        if msg.data:
            self.landing_done = True

    # ===================== 드론 ARM / DISARM =====================

    def arm(self):
        if not self.arm_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Arming service not available')
            return False

        request = CommandBool.Request()
        request.value = True
        future = self.arm_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result().success:
            self.get_logger().info("Vehicle armed")
            return True
        else:
            self.get_logger().error("Arming failed")
            return False

    def disarm(self):
        if not self.arm_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Disarming service not available')
            return False

        request = CommandBool.Request()
        request.value = False
        future = self.arm_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result().success:
            self.get_logger().info("Vehicle disarmed")
            return True
        else:
            self.get_logger().error("Disarming failed")
            return False

    # ===================== 모드 설정 =====================

    def set_mode(self, mode):
        if not self.set_mode_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('Set mode service not available')
            return

        request = SetMode.Request()
        request.base_mode = 0
        request.custom_mode = mode
        future = self.set_mode_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)
        if future.result().mode_sent:
            self.get_logger().info(f"Mode {mode} set successfully")
            return True
        else:
            self.get_logger().error(f"Failed to set mode {mode}")
            return False
        

    def set_mode_and_wait(self, mode: str, retry_interval: float = 0.5) -> None:
        """
        FCU 가 원하는 mode 로 변할 때까지 계속 요청-대기 반복.
        retry_interval : 재시도 주기 [s] (0.5 초 기본)
        끊기지 않는 한 무한 반복하므로 호출 측에서 rclpy.ok() 검사를 병행하세요.
        """
        while rclpy.ok():
            # 이미 원하는 모드면 반환
            if self.current_state and self.current_state.mode == mode:
                return
            # 모드 전환 요청
            self.set_mode(mode)
            # 모드 변화가 반영될 시간을 주면서 spin
            end_t = time.time() + retry_interval
            while rclpy.ok() and time.time() < end_t:
                rclpy.spin_once(self, timeout_sec=0.05)

    # ===================== 이륙 명령 =====================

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

    def takeoff(self, altitude: float) -> bool:
        """
        VTOL/멀티로터용 이륙 명령.
        모든 필수 파라미터(p1~p7)를 채워 보내지 않으면
        펌웨어가 명령을 무시합니다.
        """
        # ── GPS 고정 확인 ─────────────────────────────────────────────
        if not self.current_gps:
            self.get_logger().error("No GPS fix – take-off aborted")
            return False

        # ── 서비스 대기 ──────────────────────────────────────────────
        if not self.takeoff_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("Takeoff service not available")
            return False

        alt = altitude + self.local_alt_error                                   # sangheon check

        # ── 요청 작성 ────────────────────────────────────────────────
        req              = CommandTOL.Request()
        req.min_pitch    = 0.0                       # p1 : 멀티로터는 0
        req.yaw          = -1.0                      # p2 : 현 방향 유지
        req.latitude     = self.current_gps.latitude # p5
        req.longitude    = self.current_gps.longitude# p6
        req.altitude     = float(alt)           # p7

        fut = self.takeoff_client.call_async(req)
        rclpy.spin_until_future_complete(self, fut)

        ok = fut.result() and fut.result().success
        self.get_logger().info(f"Take-off command {'accepted' if ok else 'rejected'}")
        return ok
    
    def takeoff_vtol(self, alt_m: float) -> bool:
        """
        QuadPlane 수직이륙 (MAV_CMD_NAV_VTOL_TAKEOFF = 84)
        """
        if not self.master or not self.current_gps:
            return False
        self.master.mav.command_long_send(
            self.master.target_system,
            self.master.target_component,
            mavutil.mavlink.MAV_CMD_NAV_VTOL_TAKEOFF,
            0,                 # confirmation
            0, 0, 0, 0,        # p1~p4 (옵션)
            self.current_gps.latitude,
            self.current_gps.longitude,
            float(alt_m)       # AMSL
        )
        return True


    # ===================== 속도 명령 (고정익 속도) =====================

    def set_fixed_wing_speed(self, target_speed):
        if self.master:
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_DO_CHANGE_SPEED,
                0,
                0,  # type: airspeed
                target_speed,
                -1,
                0, 0, 0, 0
            )
            self.get_logger().info(f"Fixed-wing speed set to {target_speed} m/s")

    # ===================== VTOL 전환 =====================

    def send_vtol_transition(self, transition_type):
        if self.master:
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION,
                0,
                transition_type,
                0, 0, 0, 0, 0, 0
            )
            self.get_logger().info(f"Sent VTOL transition command: type {transition_type}")
            # time.sleep(1)

    # ===================== RC 채널 조작 =====================
    def send_rc_channels(self, yaw_value):
        """yaw(CH4)만 조작하고 나머지는 '무시'(65535)로 설정"""
        if self.master:
            IGNORE = 65535                # 해당 채널 무시 값
            self.master.mav.rc_channels_override_send(
                self.master.target_system,        # 1) system id
                self.master.target_component,     # 2) component id
                IGNORE, IGNORE, IGNORE,           # CH1 ~ CH3
                int(yaw_value),                   # CH4 (yaw)
                IGNORE, IGNORE, IGNORE, IGNORE,   # CH5 ~ CH8
                *(IGNORE for _ in range(10))      # CH9 ~ CH18
            )

    def clear_rc_override(self):
        IGNORE = 65535
        self.master.mav.rc_channels_override_send(
            self.master.target_system,
            self.master.target_component,
            *(IGNORE for _ in range(18))
        )
       


    # ===================== 헤딩 계산 =====================

    def calculate_heading(self, lat1, lon1, lat2, lon2):
        delta_lon = lon2 - lon1
        x = cos(radians(lat2)) * sin(radians(delta_lon))
        y = cos(radians(lat1)) * sin(radians(lat2)) - sin(radians(lat1)) * cos(radians(lat2)) * cos(radians(delta_lon))
        heading = degrees(atan2(x, y))
        return (heading + 360) % 360

    def get_current_heading(self):
        return self.current_heading

    def map_heading_to_rc(self, current_heading, target_heading):
        center_value = 1500
        max_value = 1700
        min_value = 1300
        integral = 0
        dt = 1.0
        error = target_heading - current_heading
        if error > 180:
            error -= 360
        elif error < -180:
            error += 360
        integral += error * dt
        Kp = 3.5
        Ki = 0.1
        yaw_value = center_value + Kp * error + Ki*integral
        yaw_value = max(min(yaw_value, max_value), min_value)
        return int(yaw_value)

    def update_waypoint_log_flag(self):
        # waypoint_for_log 업데이트
        if self.mission_flag in [0, 1]:
            self.waypoint_for_log = 1
        elif self.mission_flag == 2:
            self.waypoint_for_log = 2
        elif self.mission_flag == 3:
            self.waypoint_for_log = 3    
        elif self.mission_flag in [4, 5]:
            self.waypoint_for_log = 4
        elif self.mission_flag in [6, 7]:
            self.waypoint_for_log = 0

    

    # ─────────────────────────────────────────────────────────
    # 로거 쓰로틀:   self.log_throttle('info', 1.0, "message")
    #               self.log_throttle('warn', 2.0, "message")
    # ─────────────────────────────────────────────────────────
    #──────────────────────────────────────────────────
    def log_throttle(self, level: str, period: float, msg: str):
        """level = 'info'|'warn'|'error' …"""
        now  = time.time()
        key  = (level, msg)
        last = self._log_throttle_table.get(key, 0.0)
        if now - last >= period:
            self._log_throttle_table[key] = now
            getattr(self.get_logger(), level)(msg)
    #──────────────────────────────────────────────────

    def _update_vertiport_wp_from_current(self) -> bool:
        """
        현재 GPS(lat, lon)를 사용해
        - vertiport(인덱스 0)
        - waypoint1(인덱스 1)
        - 마지막 waypoint
        의 위도/경도를 갱신한다. 고도(z_alt)는 CSV 값 유지.
        """
        if self.current_gps is None or not self.waypoints:
            self.get_logger().error("GPS or waypoints not ready – cannot update dynamic waypoints")
            return False

        lat = float(self.current_gps.latitude)
        lon = float(self.current_gps.longitude)

        n = len(self.waypoints)
        if n < 2:
            self.get_logger().error("Need at least 2 waypoints (vertiport, waypoint1)")
            return False

        # 0: vertiport
        self.waypoints[0].x_lat  = lat
        self.waypoints[0].y_long = lon

        # 1: waypoint1
        self.waypoints[1].x_lat  = lat
        self.waypoints[1].y_long = lon

        # 마지막 waypoint (wp5)
        self.waypoints[-1].x_lat  = lat
        self.waypoints[-1].y_long = lon

        self.get_logger().info(
            f"Dynamic WPs updated from current GPS (lat={lat:.6f}, lon={lon:.6f}) "
            f"[vport=0, wp1=1, wp_last={n-1}]"
        )
        return True



    # ***********************************************************************************
    # =============== execute_mission : 회전익 takeoff -> 고정익 auto 비행 =====================
    # ***********************************************************************************
    
    def execute_mission(self, writer):
        # ───────────────────────── 단계별 설정 값 ─────────────────────────
        heading_tolerance   = self.HEADING_TOLERANCE    # °  (사용 안 하면 지워도 OK)
        climb_target  = 35.0                     # m   수직이륙 목표고도
        alt_margin    = 1.0                       # m   고도 허용 오차
        # ────────────────────────────────────────────────────────────────

        # 0) /mavros/state 가 아직 안 들어오면 다음 루프
        if self.current_state is None:
            return False
        if self.current_state.mode == "QRTL":
            return
        if self.current_state.mode == "RTL":
            return

        # ───────────────────── mission_flag 0 : 이륙 시퀀스 ─────────────────────
        if self.mission_flag == 0:
            # 0-1) GUIDED 모드 진입
            if not self.mode_is_guided:
                if self.current_state.mode == "GUIDED":
                    self.mode_is_guided = True
                    # ★ 안정화 타이머·플래그 초기화 (여기가 핵심)
                    self._guided_stab_start = time.monotonic()
                    self._guided_stab_done  = False
                    self._dyn_wp_pushed     = False
                    self.get_logger().info("GUIDED detected (external switch) – stabilization window started")
                else:
                    self.get_logger().info("수동 Guided 모드 변환 대기중", throttle_duration_sec=1.0)
                    return False


            # 0-1) GUIDED 진입 완료 후: 10초 안정화 구간
            if not self._guided_stab_done:
                self.elapsed = time.monotonic() - self._guided_stab_start

                # 안정화 초반에 한 번만 동적 WP 갱신 + push
                if (not self._dyn_wp_pushed) and (self.elapsed >= 0.5):
                    if self._update_vertiport_wp_from_current():
                        # 변경된 waypoints를 FCU로 업로드
                        if self.set_waypoints(self.waypoints):
                            self.get_logger().info("Dynamic waypoints pushed during GUIDED stabilization")
                        else:
                            self.get_logger().warn("Waypoint push failed during stabilization")
                    self._dyn_wp_pushed = True

                # 안정화 시간 안내(스로틀)
                remain = max(0.0, 10.0 - self.elapsed)
                # self.log_throttle('info', 1.0, f"안정화 대기 중… {remain:.1f}s 남음", key="guided_stabilizing")
                self.get_logger().info(f"안정화 대기 중… {remain:.1f}s 남음", throttle_duration_sec=1.0)
                
                if self.elapsed < 10.0:
                    if self.local_rel_alt != None:
                        self.local_alt_error = self.local_rel_alt
                        self.get_logger().info(f"Global_rel_alt와 Local_rel_alt 간의 오차 : {self.local_rel_alt:.2f} m", throttle_duration_sec=1.0)
                    return False  # 아직 안정화 중
                val = Float32()
                val.data = self.local_alt_error
                self.local_alt_error_pub.publish(val)
                self._guided_stab_done = True
                self.get_logger().info("GUIDED 안정화 10초 완료")

            # 0-2) ARM
            if not self.already_armed:
                if self.current_state.armed:
                    self.already_armed = True
                    self.get_logger().info("ARM confirmed by FCU")
                else:
                    if not self.arm_cmd_sent:
                        if not self.arm():
                            return False
                        self.arm_cmd_sent = True
                    return False

            # 0-3) VTOL 수직이륙
            if not hasattr(self, "_vtol_tof_sent"):
                if not self.takeoff(climb_target):
                    return False
                self.get_logger().info("VTOL take-off command sent")
                self._vtol_tof_sent = True
                self.start_alt = self.current_gps.altitude   # 기준 고도 저장

            # 0-4) 30 m 도달 대기
            self.curr_rel_alt = (self.rel_alt
                            if self.rel_alt is not None
                            else self.current_gps.altitude - self.start_alt)
            self.get_logger().info(f"현재 상승 고도: {self.curr_rel_alt:.1f} m / {climb_target} m")

            if self.curr_rel_alt < climb_target - alt_margin:
                return False   # 아직 목표 고도 미달 → 다음 루프

            self.get_logger().info("-------------35m takeoff 완료-------------")
            if not hasattr(self, 'mf0_wait'):
                    if not self.wait(5.0):                    # 5 초가 안 지났으면
                        self.get_logger().info("takeoff 완료 후, 안정화 5초 기다림", throttle_duration_sec=1.0)
                        return False                          # 다음 틱으로 넘어감
                    else:
                        self.mf0_wait = True
            self.mission_flag = 1
            self.update_waypoint_log_flag()
            return False   # 다음 단계로 넘어가도록 루프 유지

        elif self.mission_flag == 1 and self.waypoint_flag == 0:
            target_lat = self.waypoints[1].x_lat
            target_lon = self.waypoints[1].y_long
            target_alt = self.waypoints[1].z_alt

            dist = self.calculate_3d_distance(self.current_gps.latitude,  self.current_gps.longitude, self.rel_alt or self.current_gps.altitude, target_lat,target_lon, target_alt)

            if dist > 3.0 and not hasattr(self, "mf1_tof"):
                self.get_logger().info(f"waypoint1까지 남은 거리: {dist}m")
                self.goto_qguided(target_lat, target_lon, target_alt)
                rclpy.spin_once(self, timeout_sec=0.05)
                self.mf1_tof = True
            else:
                if not hasattr(self, 'mf1_heading_wait'):
                    if not self.wait(5.0):                    # 5 초가 안 지났으면
                        self.get_logger().info("heading 정렬 전 5초 대기 중", throttle_duration_sec=1.0)
                        return False                          # 다음 틱으로 넘어감
                    else:
                        self.mf1_heading_wait = True
                        self.start_time = time.time()
                if not self.wait(2.0):
                    return False
                self.get_logger().info("Adjusting the heading")
                target_heading = self.calculate_heading(
                    self.current_gps.latitude, self.current_gps.longitude,
                    self.waypoints[2].x_lat, self.waypoints[2].y_long)
                timeout = 20.0
                while rclpy.ok():                   
                    rclpy.spin_once(self, timeout_sec=0.05) # 센서 갱신
                    current_heading = self.get_current_heading()
                    if current_heading is None:
                        continue
                    error = abs(current_heading - target_heading)
                    if error > 180:
                        error = 360 - error
                    if error < heading_tolerance:
                        self.get_logger().info("이미 heading이 적절합니다.")
                        break
                    yaw_value = self.map_heading_to_rc(current_heading, target_heading)
                    self.send_rc_channels(yaw_value)
                    self.get_logger().info(f"heading 오차: {error}")
                    heading_time = time.time() - self.start_time
                    self.get_logger().info(f"헤딩 정렬 중 :{heading_time:.1f} s")
                   # 다음 틱으로 넘어감
                    if time.time() - self.start_time > timeout:
                        self.get_logger().warn("헤딩 조정 타임아웃 발생")
                        break
                self.clear_rc_override()
                self.get_logger().info("heading 조정 완료, 10초 대기")
                if self.wait(5):
                    self.mission_flag = 2
                    self.update_waypoint_log_flag()
                else:
                    self.get_logger().info(f"----------5초 대기 중----------",throttle_duration_sec=1.0)

        elif self.mission_flag == 2:
            if not hasattr(self, 'mf2_start'):
                if not self.wait(10.0):                   # 10 초가 안 지났으면
                    return False                            # 다음 틱으로 넘어감
                
            self.mode_is_guided=False
            self.set_mode("AUTO")
            self.get_logger().info("Mode set to AUTO, waypoint1 도달 후 AUTO 모드 전환")
            self.set_fixed_wing_speed(20)
            self.mission_flag = 3
            self.update_waypoint_log_flag()

        elif self.mission_flag == 3 and self.waypoint_flag == 2:
            self.set_fixed_wing_speed(20)
            self.get_logger().info("waypoint2에서 waypoint3으로 고정익 모드로 비행")
            self.mission_flag=4
            self.update_waypoint_log_flag()

        elif self.mission_flag == 4 and self.waypoint_flag == 3:
            self.get_logger().info("waypoint3도착 완료, waypoint4로 가면서 역천이")
            self.set_fixed_wing_speed(11)
            self.get_logger().info("waypoint3 도착 후, 역천이를 위한 감속 시작 - 11m/s 설정")
            if not hasattr(self,'mf3_wait'):
                if not self.wait(5.0):
                    return False
                else:
                    self.mf3_wait = True
            self.get_logger().info("감속하도록 5초 기다림")
            self.get_logger().info("역천이 명령 - send_vtol_transition")
            self.send_vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_MC)
            self.get_logger().info("역천이 시작, GUIDED 모드 변환")
            self.set_mode("GUIDED")

            if self.current_state.mode == "GUIDED":
                self.get_logger().info("역천이 및 GUIDED 모드 전환 완료") 
                self.mission_flag = 5
                self.update_waypoint_log_flag()
                self.goto_qguided(self.waypoints[4].x_lat,self.waypoints[4].y_long,self.waypoints[4].z_alt)
                self.get_logger().info("Waypoint4로 회전익 경로점 추종비행 시작") 
            else:
                self.get_logger().info("에러 방지용 1초 뒤에 다시 GUIDED 모드 다시 변환") 
                self.wait(1.0)
                self.set_mode("GUIDED")

        elif self.mission_flag == 5:
            self.get_logger().info("역천이 완료 후, waypoint4로 이동: 회전익", throttle_duration_sec=3.0)
            
            dist3d = self.calculate_3d_distance(
                        self.current_gps.latitude,
                        self.current_gps.longitude,
                        self.rel_alt,
                        self.waypoints[4].x_lat,
                        self.waypoints[4].y_long,
                        self.waypoints[4].z_alt,
                        max_dz=50)

            self.get_logger().info(f"Waypoint4 까지 남은 3‑D 거리: {dist3d:.2f} m", throttle_duration_sec=1.0)

            # ── ★ 1) 재포지셔닝은 필요‑시 + 1 초 주기로만 ★ --------------------
            if dist3d > 3.0 and self.wait(1.0, "mf4_continue"):     # ← 키포인트
                pass
            elif dist3d <= 3.0 and self.wait(3.0, "mf4_complete"):
                self.log_throttle('info', 1.0,"Waypoint4 정밀 도착 및 10초 대기 시작")
                if self.wait(10.0,"mf4_finish"):
                    self.mission_flag = 6
                    self.update_waypoint_log_flag()
                    self.goto_qguided(self.waypoints[1].x_lat,self.waypoints[1].y_long,10.0)
                    self.get_logger().info("Waypoint1로 회전익 경로점 추종비행 시작")

        elif self.mission_flag == 6:
            self.get_logger().info("waypoint1로 이동: 회전익", throttle_duration_sec=3.0)
            
            dist3d = self.calculate_3d_distance(
                        self.current_gps.latitude,
                        self.current_gps.longitude,
                        self.rel_alt,
                        self.waypoints[1].x_lat,
                        self.waypoints[1].y_long,
                        10.0,
                        max_dz=50)
            
            self.get_logger().info(f"Waypoint1 까지 남은 3‑D 거리: {dist3d:.2f} m", throttle_duration_sec=1.0)
            # ── ★ 1) 재포지셔닝은 필요‑시 + 1 초 주기로만 ★ --------------------
            if dist3d > 3.0 and self.wait(1.0, "mf6_continue"):     # ← 키포인트
                pass
            elif dist3d <= 3.0 and self.wait(3.0, "mf6_complete"):
                self.log_throttle('info', 1.0,"Waypoint1 정밀 도착 및 10초 대기 시작")
                if self.wait(10.0,"mf6_finish"):
                    self.mission_flag = 7
                    self.update_waypoint_log_flag()
        
            
        elif self.mission_flag == 7:
            #
            #  ⬇︎ ① 착륙 완료 신호가 오면 다음 단계로 ─────────────────────
            #
            if getattr(self, "landing_done", False):
                self.get_logger().info("Landing node reported DONE → mission_flag 3")
                self.mission_flag    = 8
                self.landing_started = False      # 단계 변수 초기화
                self.update_waypoint_log_flag()
                return False                      # 다음 루프에서 flag 3 처리
            #
            #  ⬇︎ ② 최초 진입: 착륙 노드에 START 서비스 1‑회 호출 ──────────
            #
            if not getattr(self, "landing_started", False):
                self.get_logger().info("🔔 착륙 노드에게 START 신호 전송")
                if not self.landing_cli.wait_for_service(timeout_sec=2.0):
                    self.get_logger().error("start_landing 서비스가 보이지 않습니다!")
                    return False
                self.landing_future  = self.landing_cli.call_async(Trigger.Request())
                self.landing_started = True
                return False
            #
            #  ⬇︎ ③ 진행 상황 모니터 (1 Hz 로그) ─────────────────────────
            #
            alt = getattr(self, "curr_rel_alt", None)
            if self.wait(1.0, "mf2_monitor"):
                if alt is not None:
                    self.log_throttle('info', 1.0,
                        f"Landing 진행 중… 현재 상대고도 {alt:.1f} m")
                else:
                    self.log_throttle('info', 1.0,
                        "Landing 진행 중… (고도 정보 없음)")
            return False
        
        elif self.mission_flag == 8:               # ── 지상 ‑ Disarm & 종료
            #
            #  ⬇︎ ① Disarm 요청 — 1‑회만 전송 ────────────────────────────
            #
            if self.current_state.armed and not hasattr(self, "_disarm_sent"):
                self.get_logger().info("지상 확인 → Disarm 시도")
                # 안전모드 전환 후 disarm(권장)

                self.set_mode_and_wait("QLOITER")
                if self.disarm():
                    self._disarm_sent = True
                    self.log_throttle('info', 2.0, "Disarm 명령 수락됨")
                else:
                    self.log_throttle('warn', 2.0, "Disarm 실패 – 재시도 예정")
                return False
            #
            #  ⬇︎ ② FCU armed 플래그가 해제될 때까지 대기 ────────────────
            #
            if self.current_state.armed:
                # 0.5 s 간격으로만 메시지
                self.log_throttle('info', 0.5, "Disarming… 대기 중")
                return False
            #
            #  ⬇︎ ③ Disarm 완료 → 1 s 안정 대기 후 종료 신호 ────────────
            #
            if not hasattr(self, "_land_hold"):
                self._land_hold = time.time()
                return False
            if time.time() - self._land_hold < 1.0:
                return False
            self.get_logger().info("vertiport에 착륙 및 Disarm 완료 — 미션 종료")
            return True

        # 로그 플래그 설정
        self.update_waypoint_log_flag()
        return False

            
def main():
    rclpy.init()
    mission_node = MissionNode()   # ← 바깥으로 꺼냄

    # 1) CSV에서 경로점 읽기
    file_path = '/home/pnuav/robotaircraft_23th_pnuav/src/mission/waypoint/transition_test.csv'
    mission_node.waypoints = mission_node.read_waypoints_from_csv(file_path)

    # 2) GPS가 잡힐 때까지 “무제한” 대기 --------------------------------------
    mission_node.get_logger().info("GPS 수신 대기 중…")
    while rclpy.ok() and mission_node.current_gps is None:
        rclpy.spin_once(mission_node, timeout_sec=0.1)
    # 여기까지 오면 current_gps 가 반드시 존재


    # 3) 기준점 설정
    mission_node.ref_lat   = mission_node.current_gps.latitude
    mission_node.ref_lon   = mission_node.current_gps.longitude
    mission_node.ref_alt   = mission_node.current_gps.altitude
    mission_node.start_alt = mission_node.current_gps.altitude

    # 5) 업로드
    mission_node.set_waypoints(mission_node.waypoints)

    # 6) 로그 파일 오픈 + 미션 실행
    log_path = '/home/pnuav/robotaircraft_23th_pnuav/src/mission/flight_log_data/flightdata_transition_test.csv'
    csvfile = None
    
    try:
        csvfile = open(log_path, 'w', newline='')
        fieldnames = [
            '자동/수동 Flag', '경로점', 'GPS Time',
            'Latitude', 'Longitude', 'Altitude',
            'Ax', 'Ay', 'Az',
            'roll', 'pitch', 'yaw'
        ]
        mission_node.csvfile = csvfile


        writer = csv.DictWriter(csvfile, fieldnames=fieldnames)
        writer.writeheader()

        # 로그 스레드
        mission_node.logging_thread = threading.Thread(
            target=mission_node.log_thread,
            args=(writer,),
            daemon=True
        )
        mission_node.logging_thread.start()

        # ▶ 메인 미션 루프
        while rclpy.ok():
            rclpy.spin_once(mission_node)
            if mission_node.execute_mission(writer):
                break

    finally:
        # 항상 실행: 로그 스레드 중지 → join → 파일 닫기 → 노드 종료
        mission_node.log_thread_event.set()
        if hasattr(mission_node, 'logging_thread'):
            mission_node.logging_thread.join()
        if csvfile:
            csvfile.close()
        mission_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()