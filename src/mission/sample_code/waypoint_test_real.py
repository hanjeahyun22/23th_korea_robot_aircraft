#!/usr/bin/env python3

# =============================================================================================================================================    
# ============================                              코드 실행을 위한 import                                 ==============================
# ============================================================================================================================================= 

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data, QoSDurabilityPolicy
from sensor_msgs.msg import NavSatFix, TimeReference, Imu
from mavros_msgs.msg import State, Waypoint, WaypointReached, WaypointList
from mavros_msgs.srv import CommandBool, SetMode, CommandTOL, WaypointPush, WaypointClear
from geometry_msgs.msg import PoseStamped, TwistStamped
from std_msgs.msg import Float64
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

# 로그 기록을 위해 추가
import math

# USB 연결 시 마다 수정 필요
USB = '/dev/ttyUSB0'

# =============================================================================================================================================    
# ============================                              클래스 구조 시작                                 ================================
# ============================================================================================================================================= 

class MissionNode(Node):
    def __init__(self):
        super().__init__('waypoint_real_node') # 노드 이름 설정
        self.waypoints = []
        # QoS 설정 (BEST_EFFORT로 변경)
        qos_reliable = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,     # ← 반드시 RELIABLE
            durability=QoSDurabilityPolicy.VOLATILE        # ← MAVROS 기본값과 맞춤
        )

        ## 현장의 MSL 고도 측정 및 값 변경 필요
        ################################################################
        self.field_msl = 0.0
        ################################################################

        self._last_reached_seq = -1   # ← 마지막으로 찍은 seq
        self._waypoints_logged = False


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
        self.start_alt = None
        self.ref_alt = None
        self.ref_lat = None
        self.ref_lon = None
        self.landing_flag = 0.0
        self.a = 0.0
        self.main_trg = False
        self.rel_alt = None
        self.create_subscription(Float64,'/mavros/global_position/rel_alt', self.rel_alt_cb, qos_profile_sensor_data)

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
            10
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

        # 퍼블리셔 등록
        self.velocity_pub = self.create_publisher(TwistStamped, '/mavros/setpoint_velocity/cmd_vel', qos_reliable)

        # 서비스 클라이언트 등록
        self.arm_client = self.create_client(CommandBool, '/mavros/cmd/arming')
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')
        self.takeoff_client = self.create_client(CommandTOL, '/mavros/cmd/takeoff')
        self.wp_push_client = self.create_client(WaypointPush, '/mavros/mission/push')
        self.wp_clear_client = self.create_client(WaypointClear, '/mavros/mission/clear')

        self.get_logger().info("노드 초기화 완료")

        # MAVLink 연결
        self.master = None
        self.connect_to_mavlink()

        self.current_imu = None
        self._wait_table = {}          #  ←  반드시 한 줄 추가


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
            wp.frame = 3  # GLOBAL 프레임: uint8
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
            alt              # z : 상대고도(m)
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

        while rclpy.ok() and not self.log_thread_event.is_set():
            # ① 10 Hz 간격 유지용 슬립 ---------------------------------
            time.sleep(period)

            # ② 최신 토픽 한번 받아오기 (논블로킹)
            rclpy.spin_once(self, timeout_sec=0.0)

            # ③ 값이 모두 들어왔는지 확인
            if self.current_gps is None or self.current_imu is None:
                continue

            # ── (a) 자릿수 포맷 & (b) 지오이드 보정 ─────────────────
            lat_str = f"{self.current_gps.latitude: .6f}"
            lon_str = f"{self.current_gps.longitude:.6f}"

            # ── (c) 가속도·Euler 각 등 포맷팅 ------------------------
            q = self.current_imu.orientation
            roll, pitch, yaw = self.euler_from_quaternion(q.x, q.y, q.z, q.w)

            ax, ay, az = (self.current_imu.linear_acceleration.x,
                          self.current_imu.linear_acceleration.y,
                          self.current_imu.linear_acceleration.z)

            # GPS Time
            ros_header_time = (self.current_gps.header.stamp.sec +
                               self.current_gps.header.stamp.nanosec * 1e-9)
            gps_time = self.gps_time_sec if self.gps_time_sec else ros_header_time

            # 고도
            alt_rel = self.current_gps.altitude - self.ref_alt       # 0 점을 출발 시점으로
            alt_log = alt_rel + self.field_msl                       # 현장 MSL 고도 보정
            alt_str = f"{alt_log: .1f}"                              # 0.1 단위


            # ④ CSV 출력 ---------------------------------------------
            writer.writerow({
                "자동/수동 Flag": self.auto_manual_flag,
                "경로점":        self.waypoint_for_log,
                "GPS Time":     f"{gps_time:.5f}",
                "Latitude":     lat_str,
                "Longitude":    lon_str,
                "Altitude":     alt_str,
                "Ax":           f"{ax: .2f}",
                "Ay":           f"{ay: .2f}",
                "Az":           f"{az: .2f}",
                "roll":         f"{roll: .2f}",
                "pitch":        f"{pitch:.2f}",
                "yaw":          f"{yaw: .2f}",
            })
            if self.csvfile:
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

    def global_pose_cb(self, msg):
        self.current_gps = msg

    def heading_cb(self, msg):
        self.current_heading = msg.data

    def speed_cb(self, msg):
        v = msg.twist.linear
        self.current_speed = np.sqrt(v.x**2 + v.y**2 + v.z**2)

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

        # ── 요청 작성 ────────────────────────────────────────────────
        req              = CommandTOL.Request()
        req.min_pitch    = 0.0                       # p1 : 멀티로터는 0
        req.yaw          = -1.0                      # p2 : 현 방향 유지
        req.latitude     = self.current_gps.latitude # p5
        req.longitude    = self.current_gps.longitude# p6
        req.altitude     = float(altitude)           # p7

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
        max_value = 2000
        min_value = 1000
        error = target_heading - current_heading
        if error > 180:
            error -= 360
        elif error < -180:
            error += 360
        Kp = 4.25
        yaw_value = center_value + Kp * error
        yaw_value = max(min(yaw_value, max_value), min_value)
        return int(yaw_value)

    def update_waypoint_log_flag(self):
        # waypoint_for_log 업데이트
        if self.mission_flag in [0, 1]:
            self.waypoint_for_log = 1
        elif self.mission_flag in [2, 3]:
            self.waypoint_for_log = 2
        elif self.mission_flag == 4:
            self.waypoint_for_log = 1
        elif self.mission_flag in [5, 6]:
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


    # ***********************************************************************************
    #             =============== execute_mission ====================
    # ***********************************************************************************
    
    def execute_mission(self, writer):
        # ───────────────────────── 단계별 설정 값 ─────────────────────────
        heading_tolerance   = self.HEADING_TOLERANCE    # °  (사용 안 하면 지워도 OK)
        climb_target  = 1.0                       # m   수직이륙 목표고도
        alt_margin    = 0.05                       # m   고도 허용 오차
        # ────────────────────────────────────────────────────────────────

        # 0) /mavros/state 가 아직 안 들어오면 다음 루프
        if self.current_state is None:
            return False

        # ───────────────────── mission_flag 0 : 이륙 시퀀스 ─────────────────────
        if self.mission_flag == 0:
            # 0-1) GUIDED 모드 진입
            if not self.mode_is_guided:
                if self.current_state.mode == "GUIDED":
                    self.mode_is_guided = True
                else:
                    self.set_mode("GUIDED")
                    return False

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

            # 0-4) 1 m 도달 대기
            curr_rel_alt = (self.rel_alt
                            if self.rel_alt is not None
                            else self.current_gps.altitude - self.start_alt)
            self.get_logger().info(f"현재 상승 고도: {curr_rel_alt:.1f} m / {climb_target} m")

            if curr_rel_alt < climb_target - alt_margin:
                return False   # 아직 목표 고도 미달 → 다음 루프

            # 0-5) 첫 번째 WP 로 재포지셔닝
            wp1 = self.waypoints[1]
            self.goto_qguided(wp1.x_lat, wp1.y_long, wp1.z_alt)
            self.get_logger().info("Waypoint-1 전송 완료 → mission_flag 1")
            self.mission_flag = 1            
            self.get_logger().info("3초 대기")
            self.wait(3.0)
            self.update_waypoint_log_flag()
            return False   # 다음 단계로 넘어가도록 루프 유지

        elif self.mission_flag == 1:
            target = self.waypoints[1]
            dist = self.calculate_3d_distance(
                self.current_gps.latitude, self.current_gps.longitude,
                self.rel_alt or self.current_gps.altitude,
                target.x_lat, target.y_long, target.z_alt,
                max_dz=50)

            # ① 재포지셔닝 (1 Hz)
            if dist > 5.0:
                if self.wait(1.0, "mf1_repos"):
                    self.goto_qguided(target.x_lat, target.y_long, target.z_alt)
                    self.log_throttle('info', 1.0,
                        f"WP1까지 {dist:.1f} m 남음")
                return False

            # ② 헤딩 정렬
            self.log_throttle('info', 1.0, "Adjusting heading…")
            target_hdg = self.calculate_heading(
                self.current_gps.latitude, self.current_gps.longitude,
                self.waypoints[2].x_lat, self.waypoints[2].y_long)

            timeout = 20.0
            t0 = time.time()
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                chdg = self.get_current_heading()
                if chdg is None:
                    continue

                err = abs((chdg - target_hdg + 180) % 360 - 180)
                if err < heading_tolerance:
                    break

                if self.wait(0.1, "yaw_loop"):
                    yaw_val = self.map_heading_to_rc(chdg, target_hdg)
                    self.send_rc_channels(yaw_val)
                    self.log_throttle('info', 0.5, f"heading 오차: {err:.1f}°")

                if time.time() - t0 > timeout:
                    self.get_logger().warn("헤딩 조정 타임아웃")
                    break

            self.clear_rc_override()

            # ③ 3 초 안정화 대기
            if not self.wait(3.0, "mf1_hold"):
                return False

            # ④ 다음 단계
            self.mission_flag = 2
            self.update_waypoint_log_flag()
                
        elif self.mission_flag == 2:
            # ① (옵션) QGUIDED 활성
            self.enable_guided_nav()

            # ② 첫 0.2 s 안정화
            if not self.wait(0.2, "mf2_settle"):
                return False

            # ③ 목표 WP2까지 거리 모니터
            while rclpy.ok():
                dist = self.calculate_linear_distance(
                    self.current_gps.latitude, self.current_gps.longitude,
                    self.waypoints[2].x_lat, self.waypoints[2].y_long
                )

                # 콘솔 로그는 1 Hz
                self.log_throttle('info', 1.0,
                    f"WP2까지 남은 거리: {dist:.1f} m")

                if dist <= 1.5:
                    break

                # 1 s 주기로만 거리 재계산
                if not self.wait(1.0, "mf2_poll"):
                    rclpy.spin_once(self, timeout_sec=0.05)
                    continue

            # ④ 다음 단계로
            self.mission_flag = 3
            self.update_waypoint_log_flag()

        elif self.mission_flag == 3:
            # ── 목표 WP3 좌표 ───────────────────────────
            wp3 = self.waypoints[2]
            target_lat, target_lon, target_alt = wp3.x_lat, wp3.y_long, wp3.z_alt

            # ① 1 s 주기로 거리 계산/로그
            if not self.wait(1.0, "mf3_poll"):
                # 간단 Spin → 센서 갱신
                rclpy.spin_once(self, timeout_sec=0.05)
                # 1 Hz 로깅 (스팸 방지)
                dist_tmp = self.calculate_3d_distance(
                    self.current_gps.latitude, self.current_gps.longitude,
                    self.rel_alt or self.current_gps.altitude,
                    target_lat, target_lon, target_alt
                )
                self.log_throttle('info', 1.0,
                    f"waypoint3까지 남은 거리: {dist_tmp:.1f} m")
                return False

            # ② 거리 체크
            dist = self.calculate_3d_distance(
                self.current_gps.latitude, self.current_gps.longitude,
                self.rel_alt or self.current_gps.altitude,
                target_lat, target_lon, target_alt
            )
            if dist > 5.0:
                self.goto_qguided(target_lat, target_lon, target_alt)
                return False   # 아직 접근 중

            # ③ 헤딩 조정 단계 ──────────────────────────
            self.get_logger().info("Adjusting heading toward WP4")
            target_heading = self.calculate_heading(
                self.current_gps.latitude, self.current_gps.longitude,
                self.waypoints[3].x_lat, self.waypoints[3].y_long
            )
            timeout = 20.0
            start_t = time.time()

            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)
                hdg = self.get_current_heading()
                if hdg is None:
                    continue
                err = abs((hdg - target_heading + 180) % 360 - 180)
                if err < heading_tolerance:
                    break
                yaw_cmd = self.map_heading_to_rc(hdg, target_heading)
                self.send_rc_channels(yaw_cmd)
                self.log_throttle('info', 1.0, f"헤딩 오차: {err:.1f}°")
                if time.time() - start_t > timeout:
                    self.get_logger().warn("헤딩 조정 타임아웃")
                    break
                if not self.wait(0.1, "mf3_yaw"):
                    continue

            self.clear_rc_override()
            self.log_throttle('info', 1.0, "heading 조정 완료, 3 초 대기")
            if not self.wait(3.0, "mf3_hold"):
                return False

            # ④ 다음 단계로
            self.mission_flag = 4
            self.update_waypoint_log_flag()

        elif self.mission_flag == 4:
            # ── 한 번만: GUIDED‑NAV 활성화 ───────────────────
            if not hasattr(self, "_mf4_guided"):
                self.enable_guided_nav()
                self._mf4_guided = True     # 플래그

            # 0.2 s 유예
            if not self.wait(0.2, "mf4_init"):
                return False

            # ① 1 s 주기로 거리 재계산 & 로깅
            if not self.wait(1.0, "mf4_poll"):
                return False

            dist3d = self.calculate_3d_distance(
                self.current_gps.latitude, self.current_gps.longitude,
                self.rel_alt or 0.0,
                self.waypoints[1].x_lat, self.waypoints[1].y_long,
                self.waypoints[1].z_alt,
                max_dz=50
            )
            self.log_throttle('info', 1.0,
                f"waypoint1 까지 남은 3‑D 거리: {dist3d:.1f} m")

            # ② 필요 시 재포지셔닝 (1 s 주기)
            if dist3d > 2.0 and self.wait(1.0, "mf4_repo"):
                self.goto_qguided(
                    self.waypoints[1].x_lat,
                    self.waypoints[1].y_long,
                    self.waypoints[1].z_alt
                )
                return False   # 계속 접근 중

            # ③ 도착 판정
            if dist3d > 1.5:
                return False   # 아직 멀다

            # ④ 다음 단계로
            self.mission_flag = 5
            self.update_waypoint_log_flag()

        elif self.mission_flag == 5:
            # ── ① 2 s 정지 후 QLAND 전환 ───────────────────────────
            if not hasattr(self, "_mf5_stage"):
                self._mf5_stage = 0

            if self._mf5_stage == 0:
                if not self.wait(2.0, "mf5_hold"):    # 2 s 대기
                    return False
                if not self.set_mode("QLAND"):        # 실패 시 경고 후 재시도
                    self.get_logger().warn("QLAND 전환 실패 – 재시도 예정")
                    return False
                self._mf5_stage = 1                   # 다음 단계로
                self.log_throttle('info', 1.0, "QLAND 모드 진입")

            # ── ② 하강 모니터링 (1 Hz) ─────────────────────────────
            if not self.wait(1.0, "mf5_poll"):
                return False                           # 아직 1 s 안됨

            if self.rel_alt is None:
                self.get_logger().warn("rel_alt 토픽 없음 – 상대고도 확인 불가")
                return False

            # 이상치 필터 (±200 m)
            rel_alt = np.clip(self.rel_alt, -200, 200)
            self.log_throttle('info', 1.0,
                f"지면까지 남은 고도: {rel_alt:.1f} m")

            if abs(rel_alt) > 0.3:
                return False                           # 아직 높다

            # ── ③ 착륙 완료 ───────────────────────────────────────
            self.mission_flag = 6
            self.update_waypoint_log_flag()
            del self._mf5_stage
        

        elif self.mission_flag == 6:
            # self.get_logger().info("vertiport에 도착하여 착륙완료")
            if self.current_state.armed:
                self.disarm()
                self.get_logger().info("vertiport에 도착하여 착륙완료")
            return True

        # 로그 플래그 설정
        self.update_waypoint_log_flag()
        return False

    

def main():
    rclpy.init()
    mission_node = MissionNode()   # ← 바깥으로 꺼냄

    # 1) CSV에서 경로점 읽기
    file_path = '/home/pnuav/robotaircraft_23th_pnuav/src/mission/waypoint/busan_uni_wp_test.csv'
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
    log_path = '/home/pnuav/robotaircraft_23th_pnuav/src/mission/flight_log_data/flightdata_waypoint_test.csv'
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