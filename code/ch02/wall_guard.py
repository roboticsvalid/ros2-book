import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from rclpy.signals import SignalHandlerOptions   # Ctrl+C 처리 방식을 고를 때 쓴다
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose

WALL = 1.0          # 벽에서 이만큼(칸) 안으로 들어오면 위험으로 본다
SIZE = 11.08        # turtlesim 화면 크기(칸)


def distance_ahead(p):
    """위치 p(Pose)를 받아서, 바라보는 방향으로 벽까지 남은 거리(칸)를 돌려준다."""
    dx, dy = math.cos(p.theta), math.sin(p.theta)        # 바라보는 방향의 단위 벡터
    ds = []
    if dx > 1e-6:
        ds.append((SIZE - p.x) / dx)                     # 오른쪽 벽까지
    if dx < -1e-6:
        ds.append(-p.x / dx)                             # 왼쪽 벽까지
    if dy > 1e-6:
        ds.append((SIZE - p.y) / dy)                     # 위쪽 벽까지
    if dy < -1e-6:
        ds.append(-p.y / dy)                             # 아래쪽 벽까지
    return min(ds)


class WallGuard(Node):
    """앞쪽 벽까지 거리가 WALL보다 가까우면 왼쪽으로 돌고, 아니면 직진한다."""

    def __init__(self):
        super().__init__("wall_guard")
        self.pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self.sub = self.create_subscription(Pose, "/turtle1/pose", self.on_pose, 10)
        self.pose = None
        self.turning = False                             # 지금 도는 중인가
        self.timer = self.create_timer(0.1, self.control)

    def on_pose(self, msg):
        """위치를 받아 저장한다."""
        self.pose = msg

    def control(self):
        """0.1초마다 앞쪽 거리를 보고 직진 또는 회전 명령을 보낸다."""
        if self.pose is None:
            return
        d = distance_ahead(self.pose)
        cmd = Twist()
        if d < WALL:
            cmd.angular.z = 2.0                          # 위험: 제자리에서 왼쪽으로 돈다
            if not self.turning:
                self.get_logger().info(f"벽까지 {d:.2f}칸. 돈다")
            self.turning = True
        else:
            cmd.linear.x = 2.0                           # 안전: 직진
            if self.turning:
                self.get_logger().info(f"앞이 {d:.2f}칸 비었다. 직진")
            self.turning = False
        self.pub.publish(cmd)


def main():
    # Ctrl+C를 ROS2가 아니라 우리 코드가 처리하게 한다. 그래야 끝낼 때 정지 명령을 보낼 수 있다
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = WallGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.pub.publish(Twist())
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [wall_guard]: 벽까지 0.93칸. 돈다
# [INFO] [wall_guard]: 앞이 1.47칸 비었다. 직진
# [INFO] [wall_guard]: 벽까지 0.89칸. 돈다
# [INFO] [wall_guard]: 앞이 2.38칸 비었다. 직진
