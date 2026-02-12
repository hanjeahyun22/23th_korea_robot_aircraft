import rclpy
from rclpy.node import Node
from camera.srv import SelectMode  # 커스텀 서비스 불러오기

class VisionManagerNode(Node):
    def __init__(self):
        super().__init__('vision_manager_node')

        # 서비스 서버 생성 (다른 노드가 이 노드에게 요청함)
        self.srv = self.create_service(SelectMode, 'mode_selector', self.mode_callback)

        # 하위 노드들에 연결하는 서비스 클라이언트
        self.clients = {
            'aruco': self.create_client(SelectMode, 'aruco_mode_service'),
            'red': self.create_client(SelectMode, 'red_mode_service'),
            'circle': self.create_client(SelectMode, 'circle_mode_service'),
        }

        self.get_logger().info('Vision Manager Node ready.')

    def mode_callback(self, request, response):
        mode = request.vision_mode.lower()

        if mode not in self.clients:
            response.success = False
            response.message = f"알 수 없는 모드: {mode}"
            self.get_logger().warn(response.message)
            return response

        client = self.clients[mode]

        if not client.wait_for_service(timeout_sec=2.0):
            response.success = False
            response.message = f"{mode} 노드의 서비스가 활성화되어 있지 않음"
            self.get_logger().warn(response.message)
            return response

        sub_request = SelectMode.Request()
        sub_request.vision_mode = mode

        future = client.call_async(sub_request)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is not None:
            result = future.result()
            response.success = result.success
            response.message = f"{mode} 노드 응답: {result.message}"
            self.get_logger().info(response.message)
        else:
            response.success = False
            response.message = f"{mode} 노드 서비스 호출 실패"
            self.get_logger().error(response.message)

        return response

def main(args=None):
    rclpy.init(args=args)
    node = VisionManagerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()