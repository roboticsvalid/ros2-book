import math
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from rclpy.signals import SignalHandlerOptions   # Ctrl+C 처리 방식을 고를 때 쓴다
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose

GOALS = [(2.0, 2.0), (9.0, 2.0), (9.0, 9.0), (2.0, 9.0)]   # 순찰할 네 모서리
ARRIVE = 0.1                                               # 이만큼 가까우면 도착(칸)


def wrap(a):
    """각도 a(라디안)를 -pi~pi 사이로 맞춰 돌려준다. 350도 차이를 -10도로 바꾸는 일이다."""
    return math.atan2(math.sin(a), math.cos(a))


class Patrol(Node):
    """GOALS를 차례로 돌며 비례 제어로 목표까지 가는 노드."""

    def __init__(self):
        super().__init__("patrol")
        self.pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self.sub = self.create_subscription(Pose, "/turtle1/pose", self.on_pose, 10)
        self.pose = None
        self.idx = 0                          # 지금 가는 목표 번호
        self.start = time.time()              # 이번 목표를 향해 출발한 시각
        self.timer = self.create_timer(0.05, self.control)   # 20Hz 제어

    def on_pose(self, msg):
        """위치를 받아 저장한다."""
        self.pose = msg

    def control(self):
        """지금 위치와 목표로 속도를 계산해 보낸다. 도착하면 다음 목표로 바꾼다."""
        if self.pose is None:
            return
        gx, gy = GOALS[self.idx]
        dx, dy = gx - self.pose.x, gy - self.pose.y
        dist = math.hypot(dx, dy)                         # math.hypot(a, b): 빗변 길이 = 거리
        if dist < ARRIVE:
            took = time.time() - self.start
            self.get_logger().info(f"{self.idx + 1}번 목표 ({gx:.0f}, {gy:.0f}) 도착, {took:.1f}초")
            self.idx = (self.idx + 1) % len(GOALS)        # 다음 목표 (마지막 다음은 처음)
            self.start = time.time()
            self.pub.publish(Twist())                     # 잠깐 멈춘다
            return
        err = wrap(math.atan2(dy, dx) - self.pose.theta)  # 방향 오차
        cmd = Twist()
        cmd.angular.z = 4.0 * err                         # 비례 제어: 오차 × 이득
        if abs(err) < 0.1:                                # 방향이 거의 맞을 때만 앞으로
            cmd.linear.x = min(1.5 * dist, 3.0)
        self.pub.publish(cmd)


def main():
    # Ctrl+C를 ROS2가 아니라 우리 코드가 처리하게 한다. 그래야 끝낼 때 정지 명령을 보낼 수 있다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Patrol()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.pub.publish(Twist())
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [patrol]: 1번 목표 (2, 2) 도착, 4.5초
# [INFO] [patrol]: 2번 목표 (9, 2) 도착, 4.4초
# [INFO] [patrol]: 3번 목표 (9, 9) 도착, 4.3초
# [INFO] [patrol]: 4번 목표 (2, 9) 도착, 4.2초
# [INFO] [patrol]: 1번 목표 (2, 2) 도착, 4.3초
