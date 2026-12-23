import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from rclpy.signals import SignalHandlerOptions   # Ctrl+C 처리 방식을 고를 때 쓴다
from geometry_msgs.msg import Twist    # 속도 명령 양식 (1장 1-4)


class Driver(Node):
    """10Hz로 속도 명령을 보낸다. 2초 직진, 1초 회전을 되풀이해 거북이가 네모를 그린다."""

    def __init__(self):
        super().__init__("driver")
        # create_publisher(양식, 토픽 이름, 큐 크기): 이 토픽에 글을 올리는 발행자를 만든다
        # 큐 크기 10 = 상대가 늦게 읽을 때 최대 10건까지 쌓아 둔다
        self.pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self.tick = 0                              # 타이머가 불린 횟수 (0.1초마다 1씩)
        self.timer = self.create_timer(0.1, self.on_timer)

    def on_timer(self):
        """0.1초마다 지금 단계에 맞는 속도를 만들어 올린다."""
        msg = Twist()                              # 모든 칸이 0인 속도 명령
        phase = self.tick % 30                     # 3초(30번)마다 처음으로 돌아간다
        if phase < 20:                             # 처음 2초: 직진
            msg.linear.x = 1.5                     # 1.5 m/s 앞으로
        else:                                      # 다음 1초: 제자리 회전
            msg.angular.z = 1.5708                 # 1초에 90도(1.5708 rad) 왼쪽으로
        self.pub.publish(msg)                      # publish(메시지): 토픽에 올린다
        if phase == 0:
            self.get_logger().info(f"{self.tick // 30 + 1}번째 변을 간다")
        self.tick += 1


def main():
    # Ctrl+C를 ROS2가 아니라 우리 코드가 처리하게 한다. 그래야 끝낼 때 정지 명령을 보낼 수 있다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Driver()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.pub.publish(Twist())                      # 끝낼 때 정지 명령을 한 번 보낸다
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [driver]: 1번째 변을 간다
# [INFO] [driver]: 2번째 변을 간다
# [INFO] [driver]: 3번째 변을 간다
# [INFO] [driver]: 4번째 변을 간다
