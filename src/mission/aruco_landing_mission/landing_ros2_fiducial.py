import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from mavros_msgs.srv import SetMode
from tf2_ros import TransformBroadcaster
import tf2_ros as tf2
from cv_bridge import CvBridge
import math
import numpy as np

#! /usr/bin/env python3
import numpy as np
import math, time, argparse, sys,  cv2
import cv2.aruco as aruco

from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image, NavSatFix, Imu
from mavros_msgs.msg import HomePosition, WaypointList, OverrideRCIn, WaypointReached
from mavros_msgs.srv import SetMode
from geometry_msgs.msg import PoseStamped, TwistStamped

from matplotlib import pyplot as plt
from .kalmanfilter import Aruco_Res, euler_from_quaternion
from .vel_cmd_rc import MulticopterController, send_rc_channels
import rclpy
from rclpy.clock import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import TransformStamped
import rclpy
from pymavlink import mavutil

# --- function ---
def isRotationMatrix(R):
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
        super().__init__('mission_node')

        self.qos_profile_best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            depth=10
        )

        # --- Publishers ---
        self.image_pub = self.create_publisher(
            Image, '/camera', 10)
        self.velocity_command_pub = self.create_publisher(
            TwistStamped, '/mavros/setpoint_velocity/cmd_vel', 10)
        self.loiter_position_pub = self.create_publisher(
            PoseStamped, '/mavros/setpoint_position/local', 10)
        self.rcin_pub = self.create_publisher(
            OverrideRCIn, '/mavros/rc/override', 10)

        # --- Service client ---
        self.set_mode_client = self.create_client(
            SetMode, '/mavros/set_mode')

        # --- Subscribers ---
        self.create_subscription(
            Image, '/camera',
            self.image_cb, 10)
        self.create_subscription(
            HomePosition, '/mavros/home_position/home',
            self.home_cb, 10)
        self.create_subscription(
            NavSatFix,
            '/mavros/global_position/global',
            self.global_position_cb,
            self.qos_profile_best_effort
        )
        self.create_subscription(
            WaypointList, '/mavros/mission/waypoints',
            self.waypoints_cb, 10)
        self.create_subscription(
            NavSatFix,
            '/mavros/global_position/global',
            self.global_position_cb,
            self.qos_profile_best_effort
        )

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

        self.R_flip  = np.zeros((3,3), dtype=np.float32)
        self.R_flip[0,0] = 1.0
        self.R_flip[1,1] = -1.0
        self.R_flip[2,2] = -1.0

        # ì ì­ë³ì ë©¤ë²í
        self.br_ = tf2.TransformBroadcaster(self)
        self.velocity_cmd = TwistStamped()
        self.bridge = CvBridge()
        self.loiter_position = PoseStamped()
        self.timer = self.create_timer(0.05, self.main_loop)

        self.aruco_dict_extra = aruco.getPredefinedDictionary(aruco.DICT_4X4_1000)
        self.aruco_dict_large = aruco.getPredefinedDictionary(aruco.DICT_5X5_1000)
        self.aruco_dict_center = aruco.getPredefinedDictionary(aruco.DICT_6X6_1000)
        self.parameters  = aruco.DetectorParameters_create()

        self.camera_matrix = np.array([[277.0*2, 0, 160.0*2],
                          [0, 277.0*2, 120.0*2],
                          [0, 0, 1]])
        self.camera_distortion = np.array([0, 0, 0, 0, 0])
        self.marker_size_large = 3.0 # [m]
        self.marker_size_small = 0.1  # [m]
        
        self.V_x_cmd_storage=[]
        self.V_y_cmd_storage=[]
        self.W_z_cmd_storage=[]

        self.kalmanfilter = Aruco_Res()
        self.font = cv2.FONT_HERSHEY_PLAIN

        self.declare_parameter('P_x_gain',                   0.30)
        self.declare_parameter('P_y_gain',                   0.30)
        self.declare_parameter('Prevent_peak_large',         0.50)
        self.declare_parameter('Prevent_peak_small',         0.05)
        self.declare_parameter('Saturation_linear_large',    0.50)
        self.declare_parameter('Saturation_angular_large',   0.50)
        self.declare_parameter('Saturation_linear_small',    0.05)
        self.declare_parameter('Saturation_angular_small',   0.18)
        self.declare_parameter('P_heading_gain',             0.40)

        self.P_x_gain                 = self.get_parameter('P_x_gain').value
        self.P_y_gain                 = self.get_parameter('P_y_gain').value
        self.Prevent_peak_large       = self.get_parameter('Prevent_peak_large').value
        self.Prevent_peak_small       = self.get_parameter('Prevent_peak_small').value
        self.Saturation_linear_large  = self.get_parameter('Saturation_linear_large').value
        self.Saturation_angular_large = self.get_parameter('Saturation_angular_large').value
        self.Saturation_linear_small  = self.get_parameter('Saturation_linear_small').value
        self.Saturation_angular_small = self.get_parameter('Saturation_angular_small').value
        self.P_heading_gain           = self.get_parameter('P_heading_gain').value
        
        self.master = mavutil.mavlink_connection('udpin:0.0.0.0:14550')
        self.master.wait_heartbeat()

        # ② RC/PID 계산용 컨트롤러 인스턴스
        self.controller = MulticopterController(master=self.master,
                                                kp=3, ki=0, kd=0)


        fourcc = cv2.VideoWriter_fourcc(*'XVID')
        self.out = cv2.VideoWriter('output.avi', fourcc, 20.0, (640, 480))
        print("intialize ended")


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

    def image_cb(self, msg: Image):
        try:
            self.frame = self.bridge.imgmsg_to_cv2(msg, 'bgr8')
        except CvBridgeError as e:
            self.get_logger().error(str(e))

    def home_cb(self, msg: HomePosition):
        self.get_logger().info("HomePosition received")
        # 필요 시 데이터를 저장하거나 처리할 수 있음
        # 예: self.home_position = msg

    def home_cb(self, msg: HomePosition):
        self.get_logger().info("Received HomePosition")

    def global_position_cb(self, msg: NavSatFix):
        self.get_logger().info("Received Global Position")

    def waypoints_cb(self, msg: WaypointList):
        self.get_logger().info(f"Received {len(msg.waypoints)} waypoints")

    def imu_cb(self, msg: Imu):
        self.get_logger().info("Received IMU data")

    def main_loop(self):
        print("main loop")
        
        self.V_x_cmd_storage.append(0)
        self.V_y_cmd_storage.append(0)
        self.W_z_cmd_storage.append(0)

        if self.frame is None:
            return
        
        if self.sj_trig == 0 or self.sj_trig == 1:

            # mode QLOITER, RC input
            if self.wp_nows == 0 and self.trig == 0:
                print("[WP] waypoint : 0")
                self.trig = 1

                self.set_mode("QLOITER")
                print("QLOITER MODE")

                x = 0
                y = 0
                z = 1515
                yaw = 0

                # send RC input command for initialize
                send_rc_channels(self.master, x, y, z, yaw)

            # CAM on
            elif self.wp_nows == 0 and self.trig == 1:
                print("[CAM] Cam ON!")
                # rcin_pub.publish(RCOver_end)
                clock = Clock()
                t = clock.now()
                seconds = t.nanoseconds / 1e9

                self.sj_trig = 1

                rate_hz = 10.0  
                loop_rate = self.create_rate(rate_hz) 

                
            if self.sj_trig == 1:

                gray = cv2.cvtColor(self.frame, cv2.COLOR_BGR2GRAY)
                #-- lists of ids and the corners belonging to each id

                # 여기서 corners_large랑 ids_large가 detected marker에 의한 변수임. ids_large = None or [0]
                self.corners_large, self.ids_large, rejectedImgPoints_large = aruco.detectMarkers(gray, self.aruco_dict_large, parameters=self.parameters)
                self.corners_center, self.ids_center, rejectedImgPoints_center = aruco.detectMarkers(gray, self.aruco_dict_center, parameters=self.parameters)
                self.corners_extra, self.ids_extra, rejectedImgPoints_extra = aruco.detectMarkers(gray, self.aruco_dict_extra, parameters=self.parameters)
                print(f"center marker is {self.ids_center}") 
                # if copter reached home and cam image sended from MC
                if gray is not None and self.trig == 1 :
                    print("precision landing start")
                    self.trig = 2
                    self.markerless_trig = 1

                # no marker detected
                if np.all(self.ids_large == None) and np.all(self.ids_center == None) and self.landing_procedure_trig == 0:
                    
                    print("NO LARGE MARKER,FINDING MARKER FOR LANDING")
                    dt = 0.1
                    rc_values = self.controller.velocity_yaw_to_rc(0, 0, -20, 0, dt)
                    send_rc_channels(self.master, *rc_values)
                    # print(str(V_x_cmd)+"\t"+str(V_y_cmd)+"\t"+str(W_z_cmd))

                # large marker detected first time
                if np.all(self.ids_large != None) and self.markerless_trig == 1:
                    dt = 1
                    rc_values = self.controller.velocity_yaw_to_rc(0, 0, -20, 0, dt)
                    send_rc_channels(self.master, *rc_values)
                    markerless_trig = 0
                    
                # large marker detected
                if np.all(self.ids_large != None) and np.all(self.ids_center == None):
                    print("Large MARER DETECTED")

                    self.cnt_large += 1
                    self.epoch += 1
                    rvec_large, tvec_large, _ = aruco.estimatePoseSingleMarkers(self.corners_large, self.marker_size_large, 
                                                                                self.camera_matrix, self.camera_distortion)
                    #-- aruco.drawAxis(frame, camera_matrix, camera_distortion, rvec_large, tvec_large, marker_size_large*0.6)
                    #-- Obtain the rotation matrix tag->camera
                    R_ct_large = np.matrix(cv2.Rodrigues(rvec_large[0])[0])
                    R_tc_large = R_ct_large.transpose()
                    RotationMatrix_large = np.matmul(self.R_flip, R_tc_large)            
                    #-- Get the attitude in terms of euler (Needs to be flipped first)
                    roll_marker_large, pitch_marker_large, yaw_marker_large = rotationMatrixToEulerAngles(RotationMatrix_large)
                    #-- vision_pose : transform from marker coordinate to local coordinate
                    q1 = euler_to_quaternion(roll_marker_large, pitch_marker_large, yaw_marker_large)

                    t = TransformStamped()
                    t.header.stamp = self.get_clock().now().to_msg()
                    t.header.frame_id = "aruco"
                    t.child_frame_id = "base_link"
                    t.transform.translation.x = float(tvec_large[0][0][0])
                    t.transform.translation.y = float(tvec_large[0][0][1])
                    t.transform.translation.z = float(tvec_large[0][0][2])
                    t.transform.rotation.x = q1[1]
                    t.transform.rotation.y = q1[2]
                    t.transform.rotation.z = q1[3]
                    t.transform.rotation.w = q1[0]
                    self.br_.sendTransform(t)
                    #-- Kalman Filter
                    self.kalmanfilter.Kalman_Filter(self.epoch, 30.0, tvec_large[0][0][0],tvec_large[0][0][1], tvec_large[0][0][2], q1[1], q1[2], q1[3], q1[0])
                    roll_marker_large, pitch_marker_large, yaw_marker_large_kalman = euler_from_quaternion(self.kalmanfilter.stat_transform_rotation_x,self.kalmanfilter.stat_transform_rotation_y, self.kalmanfilter.stat_transform_rotation_z, self.kalmanfilter.stat_transform_rotation_w)
                    #-- Print the large marker position
                    position_marker_large = "Large MARKER x={} y={} z={} yaw={}".format(self.kalmanfilter.stat_transform_translation_x,self.kalmanfilter.stat_transform_translation_y,self.kalmanfilter.stat_transform_translation_z, yaw_marker_large_kalman)
                    cv2.putText(self.frame, position_marker_large, (0, 100), self.font, 1, (0, 0, 255), 2, cv2.LINE_AA)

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

                    #-- Saturation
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

                    print(f"x-dir velocity is {V_x_cmd}")
                    print(f"y-dir velocity is {V_y_cmd}")
                    print(f"z-dir velocity is {W_z_cmd}")

                    self.velocity_cmd.twist.linear.x = V_x_cmd
                    self.velocity_cmd.twist.linear.y = V_y_cmd
                    self.velocity_cmd.twist.linear.z = 0.0
                    self.velocity_cmd.twist.angular.z = float(W_z_cmd)
                    #velocity_command_pub.publish(velocity_cmd)
                    
                    # send RC input command
                    dt = 0.1
                    rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*30, V_y_cmd*30, 0, 0, dt)
                    send_rc_channels(self.master, *rc_values)
                    print(rc_values)
                    # time.sleep(0.1)
                    print("position aligning")
                    print(f"{self.kalmanfilter.stat_transform_translation_x}, {abs(self.kalmanfilter.stat_transform_translation_y)}")
                    # print(str(kalmanfilter.stat_transform_translation_x)+"\t"+str(kalmanfilter.stat_transform_translation_y)+"\t"+str(yaw_marker_large_kalman))

                    # if x-direction error < 0.5 and y-direction_error < 0.5 and z-direction_angle_error < 0.09
                    if abs(self.kalmanfilter.stat_transform_translation_x) < 0.5 and abs(self.kalmanfilter.stat_transform_translation_y) < 0.5:
                        markerless_trig = 0
                        self.descend_trig = 1
                        self.landing_procedure_trig = 1

                    if self.descend_trig == 1:
                        #-- Send velocity command
                        print("Descend")
                        # velocity_cmd.header.stamp.secs = Pixhawk_time_secs
                        # velocity_cmd.header.stamp.nsecs = Pixhawk_time_nsecs

                        self.velocity_cmd.twist.linear.x = 0.0
                        self.velocity_cmd.twist.linear.y = 0.0
                        self.velocity_cmd.twist.linear.z = -0.3
                        self.velocity_cmd.twist.angular.z = float(W_z_cmd)
                        #velocity_command_pub.publish(velocity_cmd)

                        dt = 0.1
                        rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*20, V_y_cmd*20, 30, 0, dt)
                        send_rc_channels(self.master, *rc_values)
                        # time.sleep(0.1)
                        self.descend_trig = 0
                        self.trig = 3
                        # print(str(V_x_cmd)+"\t"+str(V_y_cmd)+"\t"+str(W_z_cmd))

                
                print(f"ids center is {self.ids_center}")
                print(f"self trig is {self.trig}")
                # if large marker not detected and small center marker detected
                # if np.all(self.ids_large == None) and np.all(self.ids_center != None) and self.trig == 3:
                if np.all(self.ids_center != None) and self.trig == 3:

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
                    print("Detect small marker")
                    # velocity_cmd.header.stamp.secs = Pixhawk_time_secs
                    # velocity_cmd.header.stamp.nsecs = Pixhawk_time_nsecs
                    self.velocity_cmd.twist.linear.x = V_x_cmd
                    self.velocity_cmd.twist.linear.y = V_y_cmd
                    self.velocity_cmd.twist.linear.z = -0.3
                    self.velocity_cmd.twist.angular.z = float(W_z_cmd)
                    #velocity_command_pub.publish(velocity_cmd)

                     #-- Send velocity command
                    # print("Descend")
                    # velocity_cmd.header.stamp.secs = Pixhawk_time_secs
                    # velocity_cmd.header.stamp.nsecs = Pixhawk_time_nsecs


                    dt = 0.1
                    rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*60, V_y_cmd*60, 30, 0, dt)
                    send_rc_channels(self.master, *rc_values)
                    print(rc_values)
                    # if x-direction error < 0.5 and y-direction_error < 0.5 and z-direction_angle_error < 0.09
                    if abs(self.kalmanfilter.stat_transform_translation_x) < 0.3 and abs(self.kalmanfilter.stat_transform_translation_y) < 0.3:
                        self.small_descend_trig = 1
                        self.landing_procedure_trig = 2
                    
                    if self.small_descend_trig == 1 and self.landing_procedure_trig == 2:
                        dt = 0.1
                        rc_values = self.controller.velocity_yaw_to_rc(V_x_cmd*60, V_y_cmd*60, 30, 0, dt)
                        send_rc_channels(self.master, *rc_values)
                        print("Descend")
                        self.small_descend_trig = 0


            #-- show the frame to our screen
            # frame_resize = cv2.resize(self.frame, (480,640))
            cv2.imshow("Image window", self.frame)
            cv2.waitKey(1)
            # print(str(time.time() - last_change_time )+"\t"+str(descend_trig)+"\t"+str(last_change_time))
            self.out.write(self.frame)

            if cv2.waitKey(1) & 0xFF == ord('q') :

            # if time.time() - last_change_time >= 5 and markerless_trig == 2:
                print("[Cam] Cam OFF!")
                self.trig = 3
                self.out.release()
                cv2.destroyAllWindows()

            try:
                self.image_pub.publish(self.bridge.cv2_to_imgmsg(self.frame, "bgr8"))

            except CvBridgeError as e:
                print(e)

        elif self.trig == 3:
            print("trig 3")
        # elseif :
        #     print("[WP] Waypoint : " + str(self.wp_nows))

# ------------------- main -----------------
def main():
    rclpy.init()
    node = MissionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
