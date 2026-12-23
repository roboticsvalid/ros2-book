import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry            # 바퀴로 계산한 위치·속도 양식


class OdomDrive(Node):
    """/odom으로 지나온 거리를 재면서, distance 파라미터만큼 앞으로 가고 멈춘다."""

    def __init__(self):
        super().__init__("odom_drive")
        self.goal = self.declare_parameter("distance", 1.0).value   # 갈 거리 (m)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.sub = self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.start = None                    # 출발할 때 위치 (x, y)
        self.done = False
        self.last_log = -1

    def on_odom(self, msg):
        """위치를 받을 때마다 지나온 거리를 계산해 속도를 정한다. 다 가면 멈추고 done을 켠다."""
        p = msg.pose.pose.position
        if self.start is None:
            self.start = (p.x, p.y)
            self.get_logger().info(f"출발 위치 ({p.x:.2f}, {p.y:.2f})")
        moved = math.hypot(p.x - self.start[0], p.y - self.start[1])
        left = self.goal - moved
        cmd = Twist()
        if left > 0.005:
            cmd.linear.x = max(0.05, min(0.3, 1.0 * left))   # 남은 거리에 비례, 0.05~0.3 m/s
        elif not self.done:
            self.get_logger().info(f"도착: {moved:.3f}m 이동")
            self.done = True
        step = int(moved * 4)                                 # 25cm마다 로그
        if step != self.last_log and not self.done:
            self.get_logger().info(f"{moved:.2f}m 왔다. 속도 {cmd.linear.x:.2f} m/s")
            self.last_log = step
        self.pub.publish(cmd)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = OdomDrive()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.pub.publish(Twist())
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [odom_drive]: 출발 위치 (-0.00, -0.00)
# [INFO] [odom_drive]: 0.00m 왔다. 속도 0.30 m/s
# [INFO] [odom_drive]: 0.25m 왔다. 속도 0.30 m/s
# [INFO] [odom_drive]: 0.51m 왔다. 속도 0.30 m/s
# [INFO] [odom_drive]: 0.76m 왔다. 속도 0.24 m/s
# [INFO] [odom_drive]: 도착: 0.996m 이동
