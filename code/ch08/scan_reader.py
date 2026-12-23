import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from rclpy.qos import qos_profile_sensor_data      # 센서 토픽용 QoS (2장 2-5)
from sensor_msgs.msg import LaserScan


def sector_min(scan, center_deg, width_deg=30):
    """scan에서 center_deg 방향 좌우 width_deg/2 범위의 가장 가까운 거리(m)를 돌려준다. 없으면 inf."""
    best = math.inf
    for i, r in enumerate(scan.ranges):
        ang = math.degrees(scan.angle_min + i * scan.angle_increment)
        diff = (ang - center_deg + 180) % 360 - 180           # -180~180으로 맞춘 각도 차이
        if abs(diff) <= width_deg / 2 and scan.range_min < r < scan.range_max:
            best = min(best, r)
    return best


class ScanReader(Node):
    """라이다를 구독해서 1초마다 앞·왼쪽·뒤·오른쪽의 가장 가까운 거리를 로그로 남긴다."""

    def __init__(self):
        super().__init__("scan_reader")
        self.sub = self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.scan = None
        self.timer = self.create_timer(1.0, self.report)
        self.first = True

    def on_scan(self, msg):
        """스캔을 받아 저장한다. 처음 받을 때 스캔 정보를 한 번 남긴다."""
        if self.first:
            self.get_logger().info(f"점 {len(msg.ranges)}개, {math.degrees(msg.angle_min):.0f}~"
                                   f"{math.degrees(msg.angle_max):.0f}도, 범위 {msg.range_min}~{msg.range_max}m")
            self.first = False
        self.scan = msg

    def report(self):
        """네 방향 거리를 남긴다."""
        if self.scan is None:
            return
        d = {name: sector_min(self.scan, deg) for name, deg in [("앞", 0), ("왼쪽", 90), ("뒤", 180), ("오른쪽", -90)]}
        self.get_logger().info("  ".join(f"{k} {v:.2f}m" for k, v in d.items()))


def main():
    rclpy.init()
    node = ScanReader()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [scan_reader]: 점 360개, -180~180도, 범위 0.11999999731779099~3.5m
# [INFO] [scan_reader]: 앞 2.01m  왼쪽 1.46m  뒤 0.76m  오른쪽 0.60m
# [INFO] [scan_reader]: 앞 2.04m  왼쪽 1.46m  뒤 0.76m  오른쪽 0.60m
