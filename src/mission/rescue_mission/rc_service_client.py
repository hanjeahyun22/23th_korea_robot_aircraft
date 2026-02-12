#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from mavros_msgs.msg import RCIn

# --- 사용자 설정 변수 (User Configuration) ---
RC_CHANNEL_INDEX = 13 # RC 채널 14번은 0부터 시작하는 배열에서 13번 인덱스
HOLD_PWM_VALUE = 2085
RELEASE_PWM_VALUE = 945
PWM_TOLERANCE = 50 # PWM 값의 오차 범위를 설정
# ----------------------------------------------

class RCServiceClient(Node):
    def __init__(self):
        super().__init__('rc_service_client')
        
        self.hold_client = self.create_client(Trigger, 'hold_gripper')
        self.release_client = self.create_client(Trigger, 'release_gripper')
        
        self.rc_subscriber = self.create_subscription(
            RCIn,
            '/mavros/rc/in',
            self.rc_in_callback,
            10)
        
        self.current_rc_state = None

        while not self.hold_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("'hold_gripper' 서비스를 기다리는 중...")
        while not self.release_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info("'release_gripper' 서비스를 기다리는 중...")
        
        self.get_logger().info("모든 서비스가 연결되었습니다. RC 채널 감시를 시작합니다.")

    def rc_in_callback(self, msg):
        try:
            pwm_value = msg.channels[RC_CHANNEL_INDEX]
            
            if abs(pwm_value - HOLD_PWM_VALUE) < PWM_TOLERANCE and self.current_rc_state != 'hold':
                self.current_rc_state = 'hold'
                self.call_service('hold')

            elif abs(pwm_value - RELEASE_PWM_VALUE) < PWM_TOLERANCE and self.current_rc_state != 'release':
                self.current_rc_state = 'release'
                self.call_service('release')
                
        except IndexError:
            self.get_logger().warn(f"RC 채널 인덱스({RC_CHANNEL_INDEX})를 읽을 수 없습니다. 14채널 이상을 지원하는지 확인하세요.")

    def call_service(self, service_type):
        client = self.hold_client if service_type == 'hold' else self.release_client
        if not client.service_is_ready():
            self.get_logger().error(f"'{service_type}_gripper' 서비스가 응답하지 않습니다.")
            return

        request = Trigger.Request()
        self.get_logger().info(f"'{service_type}_gripper' 서비스 호출 중...")
        
        future = client.call_async(request)
        future.add_done_callback(self.service_response_callback)

    def service_response_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info(f"서비스 호출 성공: {response.message}")
            else:
                self.get_logger().error(f"서비스 호출 실패: {response.message}")
        except Exception as e:
            self.get_logger().error(f'서비스 호출 중 예외 발생: {e}')

def main(args=None):
    rclpy.init(args=args)
    rc_client_node = RCServiceClient()
    rclpy.spin(rc_client_node)
    rc_client_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

