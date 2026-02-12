#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, qos_profile_sensor_data, QoSDurabilityPolicy
from mavros_msgs.msg import State, ExtendedState, RCIn, RCOut   # ROS2: mavros_msgs/msg/...
from std_msgs.msg import Bool, Float64, Float32, Empty
from console_utils.split_console import SplitConsole

class ModeWatcher(Node):
    def __init__(self):
        super().__init__('mode_watcher')
        self.mode = None
        self.ui = SplitConsole(header_rows=8, title="Landing/VTOL")
        self.ui.enter()
        self.ui_timer = self.create_timer(0.2, self._ui_cb)


        # QoS: 상태 토픽은 신뢰성(RELIABLE) + 마지막 하나만 유지(KEEP_LAST(1)) 권장
        self.qos = QoSProfile(
            reliability=QoSReliabilityPolicy.RELIABLE,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1
        )
        self.qos_depth = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=1,
            durability=QoSDurabilityPolicy.VOLATILE,
        )
        #------------------에러방지-----------------------------
        self.mode = None
        self.rel_alt = None
        self.rc_channels = [None, None, None, None]      
        self.rc_channels_out = [None, None, None, None, None, None, None, None]
        self.depth_value = None

        # 1) 기본 상태: 모드/armed/connected 등
        self.create_subscription(State, '/mavros/state', self.state_cb, self.qos)
        self.create_subscription(Float32,'/depth_length_info',self.depth_callback,self.qos_depth)
        self.create_subscription(Float64,'/mavros/global_position/rel_alt', self.rel_alt_cb, qos_profile_sensor_data)    
        self.create_subscription(RCIn, '/mavros/rc/in', self.rcin_callback, self.qos)
        self.create_subscription(RCOut, '/mavros/rc/out', self.rcout_callback, self.qos)
    
    def _ui_cb(self):
    # None일 때 포맷팅 에러 방지
        depth_str = "-" if self.depth_value is None else f"{self.depth_value:.3f}"
        rel_alt_str = "-" if self.rel_alt is None else f"{self.rel_alt:.3f}"
        rc_in_vals  = self.rc_channels or [None, None, None, None]
        rc_out_vals = self.rc_channels_out or [None, None, None, None]
        rc_strs = [ "-" if v is None else str(v) for v in rc_in_vals ]
        rc_strs_out = [ "-" if v is None else str(v) for v in rc_out_vals ]
        rc_in_line = f"R1:{rc_strs[0]}  R2:{rc_strs[1]}  R3:{rc_strs[2]}  R4:{rc_strs[3]}"
        rc_out_line = f"R1:{rc_strs_out[4]}  R2:{rc_strs_out[5]}  R3:{rc_strs_out[6]}  R4:{rc_strs_out[7]}"
        self.ui.set(
                **{
        "1_Mode": self.mode,
        "2_Rel_alt": rel_alt_str,
        "3_Depth_m": depth_str,
        "4_RC_IN": rc_in_line,
        "5_RC_OUT": rc_out_line,
            }   
        )
        self.ui.update_header()

    def state_cb(self, msg: State):
        self.mode = msg.mode

    def depth_callback(self, msg: Float32):
        self.depth_value = msg.data

    def rel_alt_cb(self, msg: Float64):
        self.rel_alt = msg.data

    def ext_cb(self, msg: ExtendedState):
        self.mode = msg.mode

    def rcin_callback(self, msg: RCIn):
        for i in range(4):  # RC1~RC4만 저장
            if i < len(msg.channels):
                self.rc_channels[i] = msg.channels[i]
    
    def rcout_callback(self, msg: RCOut):
        for i in range(8):  # RC1~RC4
            if i < len(msg.channels):
                self.rc_channels_out[i] = msg.channels[i]
    
def main():
    rclpy.init()
    node = ModeWatcher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()