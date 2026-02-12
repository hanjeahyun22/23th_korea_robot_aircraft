#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import rclpy, time, subprocess, shlex
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSDurabilityPolicy
from mavros_msgs.msg import State
from std_srvs.srv import Trigger as ShutdownSrv
from std_msgs.msg import Empty
from mission.rescue_mission.gripper_real import ST3215Gripper

class FailSafeNode(Node):
    def __init__(self):
        super().__init__('fail_safe')
        qos = QoSProfile(depth=10,
                         reliability=QoSReliabilityPolicy.RELIABLE,
                         durability=QoSDurabilityPolicy.VOLATILE)
        self.create_subscription(State, '/mavros/state', self._cb_state, qos)

        # 종료 브로드캐스트 퍼블리셔
        self.terminate_pub = self.create_publisher(Empty, '/fail_safe/terminate', 10)

        # 파라미터: 감시 모드 & 종료 대상 노드/프로세스
        self.declare_parameter('trigger_modes', ['QRTL','RTL'])
        self.declare_parameter('service_timeout_sec', 2.0)

        self._gripper = None   # ← 추가: 트리거 시 최초 1회 초기화

        self._pkill_timer = None

        self.declare_parameter('grace_period_sec', 0.0)  # 0.0이면 즉시 pkill
        self._pkill_timer = None


        ##############################################################################################
        ########################################### 종료할  노드 이름 ########################################3
        ##############################################################################################
        self.declare_parameter('targets', [  # 종료할 “노드 이름” 목록
            'aruco_node',
            'aruco_real_node',
            'aruco_real_ground_node',
            
            'guided_node',
            'guided_real_node',

            'takeoff_node',
            'takeoff_real_node',

            'transition_node',
            'transition_real_node',

            'waypoint_node',
            'waypoint_real_node',

            'landing_node',

            'rescue_node',

            'FULL_SCENARIO_YANGSAN_sim',
            # 'landing_ros2_real', ...
        ])
        ##############################################################################################
        

        ##############################################################################################
        ########################################### 종료할  mavros  - 최후의 비상용 ########################################3
        ##############################################################################################
        self.declare_parameter('kill_patterns', [  # 최후수단용 프로세스 패턴
            'ros2 run mission aruco_test',
            # 'ros2 run mission aruco_test_real',

            # 'ros2 run mission guided_test',
            # 'ros2 run mission guided_test_real',

            # 'ros2 run mission takeoff_test',
            # 'ros2 run mission takeoff_test_real',

            # 'ros2 run mission waypoint_test',
            # 'ros2 run mission waypoint_test_real',

            # 'ros2 run mission FULL_SCENARIO_YANGSAN_sim',

            # 'ros2 run mission landing_ros2',
            # 'ros2 run mission landing_ros2_real',

            # # 'ros2 run mission rescue_test_real',
            # 'ros2 run mission rescue_ground',
            
            'mavros',  # mavros 노드 프로세스
        ])
        ##############################################################################################



        self.declare_parameter('max_attempts', 1)
        self.declare_parameter('cooldown_sec', 3.0)

        self.trigger_modes   = set(self.get_parameter('trigger_modes').get_parameter_value().string_array_value)
        self.timeout_sec     = float(self.get_parameter('service_timeout_sec').value)
        self.targets         = list(self.get_parameter('targets').get_parameter_value().string_array_value)
        self.kill_patterns   = list(self.get_parameter('kill_patterns').get_parameter_value().string_array_value)
        self.max_attempts    = int(self.get_parameter('max_attempts').value)
        self.cooldown_sec    = float(self.get_parameter('cooldown_sec').value)

        self._last_ts = 0.0
        self._done    = False
        self.get_logger().info('FAIL SAFE 작동... (QRTL/RTL → 등록 노드 종료)')

    def _cb_state(self, msg: State):
        mode = (msg.mode or '').strip()
        now = time.time()
        if self._done:
            return
        if mode in self.trigger_modes and (now - self._last_ts) > self.cooldown_sec:
            self._last_ts = now
            self.get_logger().warn(f'{mode} 감지 → 종료 시퀀스 시작')
            self._run_shutdown_sequence()

    # 종료 시퀀스: 서비스 → 브로드캐스트 → pkill
    def _run_shutdown_sequence(self):
        # (A) 그리퍼 열기 (예외 나도 계속)
        try:
            if self._gripper is None:
                self._gripper = ST3215Gripper(serial_port="/dev/ttyACM0", sid=2)
            self.get_logger().warn('FailSafe: 착륙 전 그리퍼 OPEN 수행')
            ok = self._gripper.open()
            if not ok:
                self.get_logger().error('그리퍼 OPEN 실패(응답 False)')
        except Exception as e:
            self.get_logger().error(f'그리퍼 OPEN 예외: {e!r}')

        # (B) 브로드캐스트 토픽 (협조형 노드 즉시 종료 유도)
        self.get_logger().warn('브로드캐스트: /fail_safe/terminate')
        self.terminate_pub.publish(Empty())

        # (C) 모든 종료 서비스 “동시에” 발사 (대기 없음)
        self._blast_terminate_services()

        # (D) 짧은 그레이스 뒤 바로 pkill (0.0 이면 즉시 pkill)
        grace = float(self.get_parameter('grace_period_sec').value)
        if grace <= 0.0:
            self._pkill_fallback_once()
        else:
            self._pkill_timer = self.create_timer(grace, self._pkill_fallback_once)

        self._done = True


    def _call_terminate_service(self, node_name: str) -> bool:
        srv_name = f'/{node_name}/terminate'
        cli = self.create_client(ShutdownSrv, srv_name)
        self.get_logger().info(f'노드 종료 서비스 호출: {srv_name}')
        tries = 0
        while tries < self.max_attempts:
            tries += 1
            if not cli.service_is_ready():
                if not cli.wait_for_service(timeout_sec=self.timeout_sec):
                    self.get_logger().error(f'{srv_name} 대기 타임아웃')
                    continue
            fut = cli.call_async(ShutdownSrv.Request())
            rclpy.spin_until_future_complete(self, fut, timeout_sec=self.timeout_sec)
            if fut.done():
                try:
                    resp = fut.result()
                    if getattr(resp, 'success', True):
                        self.get_logger().info(f'{node_name}: 정상 종료 응답 ({getattr(resp,"message","")})')
                        return True
                    else:
                        self.get_logger().error(f'{node_name}: 종료 실패 ({getattr(resp,"message","")})')
                except Exception as e:
                    self.get_logger().error(f'{node_name}: 종료 서비스 예외 {e!r}')
            else:
                self.get_logger().error(f'{node_name}: 종료 서비스 타임아웃')
        return False

    def _pkill_fallback_once(self):
        if hasattr(self, "_pkill_timer") and self._pkill_timer is not None:
            try:
                self.destroy_timer(self._pkill_timer)
            except Exception as e:
                self.get_logger().error(f'타이머 제거 예외: {e!r}')
            finally:
                self._pkill_timer = None

        self.get_logger().warn('최후수단: 프로세스 강제 종료 (SIGINT → SIGTERM → SIGKILL)')
        for sig in ['-INT', '-TERM', '-KILL']:
            for pat in self.kill_patterns:
                cmd = f'pkill -f {sig} "{pat}"'
                self.get_logger().warn(cmd)
                try:
                    subprocess.run(shlex.split(cmd), check=False)
                except Exception as e:
                    self.get_logger().error(f'pkill 실패: {e!r}')


    def _blast_terminate_services(self):
        req = ShutdownSrv.Request()
        for name in self.targets:
            srv_name = f'/{name}/terminate'
            cli = self.create_client(ShutdownSrv, srv_name)
            # 준비 안 되어 있어도 기다리지 않음 (짧게만 문 두드려 보기)
            try:
                cli.wait_for_service(timeout_sec=0.1)
            except Exception:
                pass
            try:
                cli.call_async(req)  # ← 비동기 fire-and-forget
                self.get_logger().info(f'노드 종료 서비스 비동기 전송: {srv_name}')
            except Exception as e:
                self.get_logger().error(f'{srv_name} 전송 예외: {e!r}')

def main():
    rclpy.init()
    node = FailSafeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        finally:
            if rclpy.ok():
                rclpy.shutdown()

if __name__ == '__main__':
    main()
