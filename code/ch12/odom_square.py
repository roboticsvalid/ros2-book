import math
import csv
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped           # Jazzy 터틀봇3는 시간표가 붙은 Twist를 받는다
from nav_msgs.msg import Odometry

SIDE = 0.6          # 한 변 길이 (m)
SPEED = 0.15        # 직진 속도 (m/s). 버거 최대 0.22
TURN = 0.6          # 회전 속도 (rad/s). 버거 최대 2.84


def yaw_of(q):
    """쿼터니언(q.x, q.y, q.z, q.w)에서 z축 회전 각도(라디안, -pi~pi)를 꺼내 돌려준다."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angle_diff(a, b):
    """a - b를 -pi~pi 범위로 돌려준다. 179도와 -179도의 차이를 2도로 계산하기 위해 쓴다."""
    return math.atan2(math.sin(a - b), math.cos(a - b))


class OdomSquare(Node):
    """오도메트리를 보며 한 변 SIDE m 정사각형을 그리는 노드. 직진 -> 좌회전 90도를 4번 한다."""

    def __init__(self):
        super().__init__("odom_square")
        self.pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.pose = None                      # 지금 (x, y, yaw)
        self.start = None                     # 지금 동작을 시작할 때의 (x, y, yaw)
        self.state, self.count = "forward", 0  # 지금 할 일, 끝낸 변 수
        self.path = []                         # 지나간 (x, y) 기록
        self.create_timer(0.05, self.step)     # 1초에 20번 판단

    def on_odom(self, msg):
        """오도메트리가 올 때마다 위치와 방향을 저장한다."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.pose = (p.x, p.y, yaw_of(q))
        self.path.append((p.x, p.y))

    def send(self, v, w):
        """직진 속도 v(m/s), 회전 속도 w(rad/s)를 보낸다."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = "base_link"
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        self.pub.publish(msg)

    def step(self):
        """타이머마다 지금 동작이 끝났는지 보고 속도를 보낸다."""
        if self.pose is None or self.state == "done":
            return
        if self.start is None:
            self.start = self.pose
        x, y, yaw = self.pose
        x0, y0, yaw0 = self.start
        if self.state == "forward":
            gone = math.hypot(x - x0, y - y0)                 # 이번 변에서 간 거리
            if gone >= SIDE:
                self.state, self.start = "turn", self.pose
                self.get_logger().info(f"{self.count + 1}번째 변 끝: ({x:.3f}, {y:.3f}) 간 거리 {gone:.3f}m")
            else:
                self.send(SPEED, 0.0)
        elif self.state == "turn":
            turned = angle_diff(yaw, yaw0)                     # 이번 회전에서 돈 각도
            if turned >= math.radians(90):
                self.count += 1
                self.state, self.start = ("done", None) if self.count == 4 else ("forward", self.pose)
                self.get_logger().info(f"회전 끝: {math.degrees(turned):.1f}도, 방향 {math.degrees(yaw):.1f}도")
            else:
                self.send(0.0, TURN)
        if self.state == "done":
            self.send(0.0, 0.0)
            self.get_logger().info(f"끝: 출발점에서 {math.hypot(x, y) * 100:.1f}cm 떨어진 곳에 섰다")


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C 뒤에도 정지 명령을 보내려고
    node = OdomSquare()
    try:
        while rclpy.ok() and node.state != "done":
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.send(0.0, 0.0)                                      # 어떻게 끝나든 멈춘다
        with open("odom_square.csv", "w", newline="", encoding="utf-8") as fp:
            csv.writer(fp).writerows(node.path)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
