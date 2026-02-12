#!/usr/bin/env python3

# =============================================================================================================================================    
# ============================                              코드 실행을 위한 import                                 ==============================
# ============================================================================================================================================= 

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, qos_profile_sensor_data, QoSDurabilityPolicy
from sensor_msgs.msg import NavSatFix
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
import time

# USB 연결 시 마다 수정 필요
USB = '/dev/ttyUSB0'

# =============================================================================================================================================    
# ============================                              클래스 구조 시작                                 ================================
# ============================================================================================================================================= 

class MissionNode(Node):
    def __init__(self):
        super().__init__('guided_node') # 노드 이름 설정
        self.waypoints = []
        # QoS 설정 (BEST_EFFORT로 변경)
        qos_reliable = QoSProfile(
            depth=10,
            reliability=QoSReliabilityPolicy.RELIABLE,     # ← 반드시 RELIABLE
            durability=QoSDurabilityPolicy.VOLATILE        # ← MAVROS 기본값과 맞춤
        )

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
        self.HEADING_TOLERANCE = 5.0
        self.FIXED_WING_SPEED = 20.0
        self.TURNING_FIXED_WING_SPEED = 15.0
        self.TRANISITIOM_SPEED = 12.0
        self.ROTARY_WING_SPEED = 5.0

        # WGS84 상수
        self.WGS84_A = 6378137.0
        self.WGS84_F = 1 / 298.257223563
        self.WGS84_B = self.WGS84_A * (1 - self.WGS84_F)
        self.WGS84_E2 = 1 - (self.WGS84_B / self.WGS84_A) ** 2
        self.WGS84_E2_PRIME = (self.WGS84_A / self.WGS84_B) ** 2 - 1

        # 로그 스레드 종료 이벤트
        self.log_thread_event = threading.Event()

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
    # CSV 파일에서 경로점 읽기 함수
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
        self.get_logger().info("Waypoints received")
        self.waypoints_list = msg.waypoints

    # 경로점 도달 콜백 함수
    def waypoint_reached_cb(self, msg):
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
    def calculate_3d_distance(self, lat1, lon1, alt1, lat2, lon2, alt2):
        dist_2d = self.calculate_linear_distance(lat1, lon1, lat2, lon2)
        return np.sqrt(dist_2d ** 2 + (alt2 - alt1) ** 2)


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
        rate = self.create_rate(10)
        while rclpy.ok() and not self.log_thread_event.is_set():
            if self.current_gps and self.current_pose:
                utc_time = self.get_clock().now().to_msg().sec
                dt = datetime.utcfromtimestamp(utc_time)
                writer.writerow({
                    'AUTO/MANUAL Flag': int(self.main_trg),
                    'Latitude': round(self.current_gps.latitude, 6),
                    'Longitude': round(self.current_gps.longitude, 6),
                    'Altitude': round(self.current_gps.altitude - self.ref_alt, 1),
                    'UTC Year': dt.year,
                    'UTC Month': dt.month,
                    'UTC Day': dt.day,
                    'UTC Hour': dt.hour,
                    'UTC Min': dt.minute,
                    'UTC Sec': dt.second,
                    'UTC ms': 0,
                    'WPT number': self.waypoint_for_log
                })
            time.sleep(0.1)



    # ===================== 상태 콜백 함수 =====================

    def state_cb(self, msg):
        self.current_state = msg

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
        self.rel_alt = msg.data 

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
            time.sleep(1)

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


    # ***********************************************************************************
    # =============== execute_mission : 회전익 takeoff -> 고정익 auto 비행 =====================
    # ***********************************************************************************
    
    def execute_mission(self, writer):
        # ───────────────────────── 단계별 설정 값 ─────────────────────────
        heading_tolerance   = self.HEADING_TOLERANCE    # °  (사용 안 하면 지워도 OK)
        climb_target  = 30.0                      # m   수직이륙 목표고도
        alt_margin    = 1.0                       # m   고도 허용 오차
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

            # 0-4) 30 m 도달 대기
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
            return False   # 다음 단계로 넘어가도록 루프 유지

        elif self.mission_flag == 1 and self.waypoint_flag == 0:
            target_lat = self.waypoints[1].x_lat
            target_lon = self.waypoints[1].y_long
            target_alt = self.waypoints[1].z_alt

            dist = self.calculate_3d_distance(self.current_gps.latitude,  self.current_gps.longitude, self.rel_alt or self.current_gps.altitude, target_lat,target_lon, target_alt)

            if dist > 5.0:
                self.get_logger().info(f"waypoint1까지 남은 거리: {dist}m")
                self.goto_qguided(target_lat, target_lon, target_alt)
                rclpy.spin_once(self, timeout_sec=0.05)
            else:
                self.get_logger().info("Adjusting the heading")
                target_heading = self.calculate_heading(
                    self.current_gps.latitude, self.current_gps.longitude,
                    self.waypoints[2].x_lat, self.waypoints[2].y_long)
                timeout = 20.0
                start_time = time.time()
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
                    time.sleep(0.1)
                    if time.time() - start_time > timeout:
                        self.get_logger().warn("헤딩 조정 타임아웃 발생")
                        break
                self.clear_rc_override()
                self.get_logger().info("heading 조정 완료, 10초 대기")
                time.sleep(10)
                self.mission_flag = 2
                self.mode_is_guided=False
                self.set_mode("AUTO")
                self.get_logger().info("Mode set to AUTO, waypoint1 도달 후 AUTO 모드 전환")
                self.set_fixed_wing_speed(17)

        elif self.mission_flag == 2 and self.waypoint_flag == 1:
            self.get_logger().info("waypoint1에서 waypoint2로 이동: 고정익 모드 전환")
            time.sleep(1)
            self.send_vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_FW)
            self.mission_flag = 3

        elif self.mission_flag == 3 and self.waypoint_flag == 2:
            self.set_fixed_wing_speed(20)
            self.get_logger().info("waypoint2에서 waypoint3으로 고정익 모드로 비행")
            self.mission_flag = 4

        elif self.mission_flag == 4 and self.waypoint_flag in [3, 4, 5, 6]:
            self.get_logger().info("waypoint3에서 waypoint4로 고정익 선회비행")
            self.set_fixed_wing_speed(15)
            if self.waypoint_flag == 6:
                self.mission_flag = 5

        elif self.mission_flag == 5 and self.waypoint_flag == 7:
            self.set_fixed_wing_speed(20)
            self.get_logger().info("복귀한 waypoint3에서 waypoint4로 고정익 비행")
            self.mission_flag = 6

        elif self.mission_flag == 6 and self.waypoint_flag in [8, 9, 10, 11]:
            self.set_fixed_wing_speed(15)
            self.get_logger().info("waypoint4에서 waypoint2로 고정익 선회비행")
            self.mission_flag = 7

        elif self.mission_flag == 7 and self.waypoint_flag == 12:
            self.set_fixed_wing_speed(15)
            self.get_logger().info("복귀한 waypoint4에서 waypoint2로 고정익 비행")
            self.mission_flag = 8

        elif self.mission_flag == 8 and self.waypoint_flag == 13:
            self.waypoint_for_log = 6
            self.get_logger().info("조난자 구조 최초 위치로 역천이 시작")
            self.set_fixed_wing_speed(14)
            time.sleep(1)
            self.set_fixed_wing_speed(12)
            time.sleep(2)
            self.send_vtol_transition(mavutil.mavlink.MAV_VTOL_STATE_MC)
            time.sleep(4)

            self.get_logger().info("GUIDED 모드 전환 대기…")
            self.set_mode_and_wait("GUIDED")
            self.get_logger().info("GUIDED 모드 전환 완료")
            self.mission_flag = 9
            self.vtol_mission_flag = 9
            self.vtol_waypoint_flag = 13
            return True  # VTOL 진입 조건

        # 로그 플래그 설정
        self.update_waypoint_log_flag()
        return False

    def update_waypoint_log_flag(self):
        # waypoint_for_log 업데이트
        if self.mission_flag == 0 and self.waypoint_flag == 0:
            self.waypoint_for_log = 1
        elif self.mission_flag == 1 and self.waypoint_flag == 0:
            self.waypoint_for_log = 1
        elif self.waypoint_flag == 1:
            self.waypoint_for_log = 2
        elif self.waypoint_flag == 2:
            self.waypoint_for_log = 3
        elif self.waypoint_flag in [3, 4, 5, 6, 7]:
            self.waypoint_for_log = 4
        elif self.waypoint_flag in [8, 9, 10, 11, 12]:
            self.waypoint_for_log = 2
        elif self.waypoint_flag == 13:
            self.waypoint_for_log = 5


    # ***********************************************************************************
    # =============== vtol_mode_mission : 회전익 QGUIDED_MODE 비행 =====================
    # ***********************************************************************************

    def vtol_mode_mission(self, writer):
        start_time = time.time()
        self.heading_tolerance = self.HEADING_TOLERANCE
        rescue_wp = self.waypoints[14]
        dropoff_wp = self.waypoints[15]
        landing_wp = self.waypoints[0]
        if self.current_state.mode != "GUIDED":
            self.set_mode("GUIDED")
        self.enable_guided_nav()
        time.sleep(0.2)
        if self.vtol_mission_flag == 9 and self.vtol_waypoint_flag == 13:
            self.waypoint_for_log = "최초 조난자 위치"
            self.get_logger().info("waypoint2에서 '최초 조난자' 위치로 회전익 모드로 이동")
            time.sleep(1)
            self.goto_qguided(rescue_wp.x_lat, rescue_wp.y_long, rescue_wp.z_alt)
            time.sleep(0.3)
            while rclpy.ok():
                d = self.calculate_linear_distance(
                    self.current_gps.latitude, self.current_gps.longitude,
                    rescue_wp.x_lat, rescue_wp.y_long
                )
                self.get_logger().info(f"최초 조난자 위치까지 남은 거리: {d:.2f} m")
                rclpy.spin_once(self, timeout_sec=0.05)
                if d <= 1.5:
                    self.vtol_mission_flag = 10
                    break
                time.sleep(1)
            time.sleep(10)

            mission_alt = 2
            self.goto_qguided(rescue_wp.x_lat, rescue_wp.y_long, mission_alt)
            while rclpy.ok():
                    if self.rel_alt is None:
                        self.get_logger().warn("rel_alt 토픽 없음 - 상대고도 확인 불가")
                        break
                    curr_rel_alt = self.rel_alt
                    d = abs(mission_alt - curr_rel_alt)
                    self.get_logger().info(f"고도 2m까지 남은 거리: {d:.2f} m")
                    if d <= 0.5:
                        self.vtol_mission_flag = 11
                        self.vtol_waypoint_flag = 14
                        break
                    rclpy.spin_once(self, timeout_sec=0.05)
                    time.sleep(1)
            self.get_logger().info("조난자 구조 미션 시작")
            time.sleep(5)

            self.get_logger().info("조난자 구조 미션 완수 및 고도 10m 상승 시작")
            self.goto_qguided(rescue_wp.x_lat, rescue_wp.y_long, 10)
            while rclpy.ok():
                if self.rel_alt is None:
                    self.get_logger().warn("rel_alt 토픽 없음 – 상대고도 확인 불가")
                    break    
                d2 = abs(10 - self.rel_alt)
                self.get_logger().info(f"고도 10 m까지 남은 거리: {d2:.2f} m")
                
                if d2 <= 0.5:
                    self.vtol_mission_flag = 12
                    break

                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(1)
            time.sleep(1)

        elif self.vtol_mission_flag == 12 and self.vtol_waypoint_flag == 14:
            self.get_logger().info("하기 위치로 이동하기 위해서 heading조정")
            target_heading = self.calculate_heading(
                self.current_gps.latitude, self.current_gps.longitude,
                dropoff_wp.x_lat, dropoff_wp.y_long
            )
            start_time = time.time()
            while True:
                current = self.get_current_heading()
                if current is None:
                    time.sleep(0.1)
                    continue
                error = abs(current - target_heading)
                if error > 180:
                    error = 360 - error
                if error < self.heading_tolerance:
                    break
                yaw_val = self.map_heading_to_rc(current, target_heading)
                self.send_rc_channels(yaw_val)
                if time.time() - start_time > 10:
                    break
                time.sleep(0.1)
            self.clear_rc_override()    
            time.sleep(5)
            self.get_logger().info("조난자 구조 미션 완수 후 조난자 하기 위치로 이동")
            self.goto_qguided(dropoff_wp.x_lat, dropoff_wp.y_long, dropoff_wp.z_alt)
            while rclpy.ok():
                d = self.calculate_linear_distance(
                    self.current_gps.latitude, self.current_gps.longitude,
                    dropoff_wp.x_lat, dropoff_wp.y_long
                )
                rclpy.spin_once(self, timeout_sec=0.05)
                if d <= 0.5:
                    self.vtol_mission_flag = 14
                    break
                time.sleep(1)

        elif self.vtol_mission_flag == 14 and self.vtol_waypoint_flag == 14:
            self.get_logger().info("조난자 하기 위치 도착 및 하기를 위해서 고도 2m 지점으로 이동")
            mission_alt = 2 
            self.goto_qguided(dropoff_wp.x_lat, dropoff_wp.y_long, mission_alt)
            while rclpy.ok():
                if self.rel_alt is None:
                    self.get_logger().warn("rel_alt 토픽 없음 – 상대고도 확인 불가")
                    break
                d = abs(mission_alt - self.rel_alt)
                self.get_logger().info(f"고도 2 m까지 남은 거리: {d:.2f} m")

                if d <= 0.5:
                    self.vtol_mission_flag = 15
                    self.vtol_waypoint_flag = 15
                    break
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(1)
            self.get_logger().info("조난자 하기 미션 시작")
            time.sleep(5)
            self.get_logger().info("조난자 하기 미션 완료, 10m로 고도 상승")

            target_rel_alt = 10.0
            self.goto_qguided(dropoff_wp.x_lat, dropoff_wp.y_long, target_rel_alt)
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)   # <─ 센서 갱신
                if self.rel_alt is None:
                    self.get_logger().warn("rel_alt 토픽 없음 – 상대고도 확인 불가")
                    break
                rem_alt = abs(self.rel_alt - target_rel_alt)
                self.get_logger().info(f"고도 10 m까지 남은 거리: {rem_alt:.2f} m")

                if rem_alt <= 0.5:
                    break
                time.sleep(1)
            time.sleep(5)
            self.get_logger().info("vertiport(착륙장)로 이동 시작")
            start_time = time.time()
            target_rel_alt = 10.0
            self.goto_qguided(landing_wp.x_lat, landing_wp.y_long, target_rel_alt)
            while rclpy.ok():
                rclpy.spin_once(self, timeout_sec=0.05)

                if self.rel_alt is None:
                    self.get_logger().warn("rel_alt 토픽 없음 – 상대고도 확인 불가")
                    break

                dist3d = self.calculate_3d_distance(
                    self.current_gps.latitude,  self.current_gps.longitude,  self.rel_alt,
                    landing_wp.x_lat,           landing_wp.y_long,           target_rel_alt
                )
                self.get_logger().info(f"vertiport 위의 10M지점까지 남은 3-D 거리: {dist3d:.2f} m")
                if dist3d <= 1.0:
                    self.vtol_mission_flag  = 17
                    self.vtol_waypoint_flag = 16
                    break

                if time.time() - start_time > 20:
                    self.get_logger().warn("vertiport 접근 타임아웃 – 재시도 중…")
                    start_time = time.time()

                time.sleep(1)
            time.sleep(5)

        elif self.vtol_mission_flag == 17 and self.vtol_waypoint_flag == 16:
            if self.rel_alt is None:
                self.get_logger().warn("rel_alt 토픽 없음 – 상대고도 확인 불가, 즉시 착륙")
                self.set_mode("QLAND")
                self.vtol_waypoint_flag = 0
                self.vtol_mission_flag = 18
                return
            # 1) vertiport 정밀 위치로 재포지셔닝
            self.goto_qguided(landing_wp.x_lat, landing_wp.y_long, landing_wp.z_alt)
            # 2) 3D 거리 1 m 이하가 될 때까지 대기
            while rclpy.ok():
                dist3d = self.calculate_3d_distance(
                    self.current_gps.latitude,  self.current_gps.longitude,  self.rel_alt,
                    landing_wp.x_lat,           landing_wp.y_long,           10
                )

                self.get_logger().info(f"vertiport 접근 거리: {dist3d:.2f} m")

                if dist3d <= 1.0:
                    break
                
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(1)
            # 3) QLAND(수직착륙) 모드 전환
            time.sleep(2)
            self.set_mode("QLAND")

            # 4) 지면까지 상대고도가 ±1 m 이내가 될 때까지 대기
            while rclpy.ok():
                if self.rel_alt is None:
                    self.get_logger().warn("rel_alt 토픽 없음 – 상대고도 확인 불가")
                    break
                
                self.get_logger().info(f"지면까지 남은 고도: {self.rel_alt:.1f} m")

                if abs(self.rel_alt) <= 1.0:
                    break
                
                rclpy.spin_once(self, timeout_sec=0.05)
                time.sleep(1)
          
            self.vtol_waypoint_flag = 0
            self.vtol_mission_flag = 18

        elif self.vtol_mission_flag == 18 and self.vtol_waypoint_flag == 0:
            self.get_logger().info("vertiport에 도착하여 착륙완료")
            if self.current_state.armed:
                self.disarm()
            self.vtol_mission_flag = 19

        # waypoint_for_log 갱신
        if self.vtol_waypoint_flag == 13:
            self.waypoint_for_log = 5
        elif self.vtol_waypoint_flag == 14:
            self.waypoint_for_log = 6
        elif self.vtol_waypoint_flag in [15, 16, 0]:
            self.waypoint_for_log = 0

def main():
    rclpy.init()
    mission_node = MissionNode()   # ← 바깥으로 꺼냄

    # 1) CSV에서 경로점 읽기
    file_path = '/home/pnuav/robotaircraft_23th_pnuav/src/mission/waypoint/LLA_WP(YANGSAN).csv'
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

    # 4) 경로점 추가·편집
    mission_node.waypoints = mission_node.add_turning_waypoints(
        mission_node.waypoints, 3, 150, [30.0, 30.0, 30.0]
    )
    mission_node.waypoints.insert(7, mission_node.waypoints[3])
    mission_node.waypoints = mission_node.add_turning_waypoints(
        mission_node.waypoints, 8, 150, [30.0, 30.0, 30.0]
    )
    mission_node.waypoints.insert(12, mission_node.waypoints[8])
    mission_node.waypoints.insert(13, mission_node.waypoints[2])
    low_point = Waypoint(
        frame=3, command=16, is_current=False, autocontinue=True,
        param1=0.0, param2=6.0, param3=0.0, param4=0.0,
        x_lat=mission_node.waypoints[1].x_lat,
        y_long=mission_node.waypoints[1].y_long,
        z_alt=10.0
    )
    mission_node.waypoints.insert(16, low_point)

    # 5) 업로드
    mission_node.set_waypoints(mission_node.waypoints)

    # 6) 로그 파일 오픈 + 미션 실행
    log_path = '/home/pnuav/robotaircraft_23th_pnuav/src/mission/flight_log_data/flightdata.csv'
    csvfile = None
    try:
        csvfile = open(log_path, 'w', newline='')
        fieldnames = [
            'AUTO/MANUAL Flag','Latitude','Longitude','Altitude',
            'UTC Year','UTC Month','UTC Day','UTC Hour',
            'UTC Min','UTC Sec','UTC ms','WPT number'
        ]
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

        # ▶ VTOL 모드
        while rclpy.ok():
            rclpy.spin_once(mission_node)
            mission_node.vtol_mode_mission(writer)
            if mission_node.vtol_mission_flag == 19 and mission_node.vtol_waypoint_flag == 0:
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