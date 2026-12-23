import rclpy                      # ROS2 파이썬 라이브러리
from rclpy.node import Node       # 모든 노드가 물려받는 기본 클래스
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다


class HelloNode(Node):
    """1초마다 몇 번째 인사인지 로그로 남기는 노드."""

    def __init__(self):
        # super().__init__(이름): 이 이름으로 노드를 만든다. ros2 node list에 이 이름이 보인다
        super().__init__("hello_node")
        self.count = 0
        # create_timer(간격 초, 함수): 정해진 간격마다 함수를 불러 주는 타이머를 만든다
        self.timer = self.create_timer(1.0, self.on_timer)
        # get_logger().info(글): [INFO] 수준의 로그를 남긴다. print 대신 쓴다
        self.get_logger().info("부서를 차렸다")

    def on_timer(self):
        """타이머가 부를 때마다 실행된다. 받는 값도 돌려주는 값도 없다."""
        self.count += 1
        self.get_logger().info(f"안녕하세요 {self.count}번째")


def main():
    rclpy.init()                  # 통신망 접속
    node = HelloNode()            # 부서 차리기
    try:
        rclpy.spin(node)          # Ctrl+C를 누를 때까지 타이머 알림을 처리하며 기다린다
    except (KeyboardInterrupt, ExternalShutdownException):     # Ctrl+C를 누르면 이 예외가 생긴다
        pass
    node.destroy_node()           # 부서 정리
    rclpy.try_shutdown()          # 통신망에서 나가기 (이미 나갔으면 그냥 넘어간다)


if __name__ == "__main__":
    main()
# [INFO] [1766329200.123] [hello_node]: 부서를 차렸다
# [INFO] [1766329201.124] [hello_node]: 안녕하세요 1번째
# [INFO] [1766329202.124] [hello_node]: 안녕하세요 2번째
# [INFO] [1766329203.124] [hello_node]: 안녕하세요 3번째
