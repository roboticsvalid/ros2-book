import math
import csv
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TwistStamped

SPEED = 0.18          # 직진 속도 (m/s)
TURN = 1.0            # 제자리 회전 속도 (rad/s)
BLOCKED = 0.40        # 앞이 이보다 가까우면 막힌 것으로 본다 (m)
CLEAR = 0.70          # 돌다가 앞이 이만큼 트이면 다시 간다 (m)
DURATION = 240.0      # 지도를 그리려고 4분 돌아다닌다


def sector_min(msg, center_deg, half_deg):
    """center_deg 가운데 좌우 half_deg 안의 가장 가까운 거리(m)를 돌려준다. 잰 점이 없으면 inf."""
    best = math.inf
    for i, r in enumerate(msg.ranges):
        a = math.degrees(msg.angle_min + i * msg.angle_increment)
        if abs((a - center_deg + 180) % 360 - 180) <= half_deg and msg.range_min <= r <= msg.range_max:
            best = min(best, r)
    return best


class Wander(Node):
    """부딪히지 않고 돌아다니는 노드. 앞이 막히면 더 트인 쪽으로 돌고, 트이면 다시 간다."""

    def __init__(self):
        super().__init__("wander")
        self.pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.state = "go"                 # go: 직진, turn: 제자리 회전
        self.turn_dir = 1.0               # +1 왼쪽, -1 오른쪽
        self.path = []
        self.turns = 0
        self.t0 = self.get_clock().now()

    def on_odom(self, msg):
        """지나간 위치를 기록한다 (그림 그리기용)."""
        p = msg.pose.pose.position
        self.path.append((p.x, p.y))

    def send(self, v, w):
        """속도 명령을 보낸다."""
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.twist.linear.x, m.twist.angular.z = float(v), float(w)
        self.pub.publish(m)

    def on_scan(self, msg):
        """스캔이 올 때마다(1초에 약 5번) 다음 동작을 정한다."""
        front = sector_min(msg, 0, 25)
        left, right = sector_min(msg, 50, 30), sector_min(msg, -50, 30)
        if self.state == "go":
            if front < BLOCKED:
                self.state = "turn"
                self.turn_dir = 1.0 if left > right else -1.0      # 더 트인 쪽으로
                self.turns += 1
                self.get_logger().info(f"막힘(앞 {front:.2f}m) -> {'왼쪽' if self.turn_dir > 0 else '오른쪽'}으로 돈다")
                self.send(0.0, self.turn_dir * TURN)
            else:
                # 가면서 가까운 쪽에서 살짝 멀어진다: 왼쪽이 가까우면 오른쪽으로 조금 꺾는다
                steer = 0.6 * (min(left, 1.5) - min(right, 1.5))
                self.send(SPEED, steer)
        else:
            if front > CLEAR:
                self.state = "go"
                self.send(SPEED, 0.0)
            else:
                self.send(0.0, self.turn_dir * TURN)                 # 정한 쪽으로 계속 돈다

    def time_up(self):
        """DURATION초가 지났으면 True."""
        return (self.get_clock().now() - self.t0).nanoseconds / 1e9 > DURATION


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Wander()
    try:
        while rclpy.ok() and not node.time_up():
            rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info(f"{DURATION:.0f}초 끝. 막혀서 돈 횟수 {node.turns}번")
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.send(0.0, 0.0)
        with open("wander.csv", "w", newline="", encoding="utf-8") as fp:
            csv.writer(fp).writerows(node.path)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
