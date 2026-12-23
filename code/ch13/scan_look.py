import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanLook(Node):
    """라이다 한 바퀴를 받아 생김새와 방향별 가장 가까운 거리를 한 번 출력하고 끝나는 노드."""

    def __init__(self):
        super().__init__("scan_look")
        self.done = False
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)

    def sector_min(self, msg, center_deg, half_deg):
        """center_deg를 가운데로 좌우 half_deg 안에서 가장 가까운 거리(m)를 돌려준다. 없으면 inf."""
        best = math.inf
        for i, r in enumerate(msg.ranges):
            a = math.degrees(msg.angle_min + i * msg.angle_increment)      # 이 점의 방향 (0 = 앞, 왼쪽으로 +)
            d = (a - center_deg + 180) % 360 - 180                         # 가운데와의 차이를 -180~180으로
            if abs(d) <= half_deg and msg.range_min <= r <= msg.range_max:  # 범위 밖 값(inf 등)은 버린다
                best = min(best, r)
        return best

    def on_scan(self, msg):
        """첫 스캔만 정리해 출력한다."""
        if self.done:
            return
        self.done = True
        n = len(msg.ranges)
        bad = sum(1 for r in msg.ranges if not (msg.range_min <= r <= msg.range_max))
        self.get_logger().info(f"점 {n}개, 각도 {math.degrees(msg.angle_min):.0f}~{math.degrees(msg.angle_max):.0f}도, "
                               f"간격 {math.degrees(msg.angle_increment):.2f}도, 거리 {msg.range_min:.2f}~{msg.range_max:.1f}m, 못 잰 점 {bad}개")
        for name, deg in [("앞", 0), ("왼쪽", 90), ("뒤", 180), ("오른쪽", -90)]:
            self.get_logger().info(f"{name:4s} ±30도 안 가장 가까운 것: {self.sector_min(msg, deg, 30):.2f}m")


def main():
    rclpy.init()
    node = ScanLook()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
