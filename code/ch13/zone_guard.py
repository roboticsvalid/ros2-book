import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

SLOW_ZONE = 0.50     # 이 안에 무언가 있으면 감속 (m)
STOP_ZONE = 0.25     # 이 안에 무언가 있으면 직진 금지 (m)
HALF_WIDTH = 30      # 앞 ±30도를 본다


class ZoneGuard(Node):
    """/cmd_vel_raw로 들어온 명령을 앞쪽 거리에 따라 줄이거나 막아 /cmd_vel로 내보내는 노드."""

    def __init__(self):
        super().__init__("zone_guard")
        self.front = math.inf                    # 앞쪽 가장 가까운 거리
        self.zone = "clear"
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(TwistStamped, "/cmd_vel_raw", self.on_cmd, 10)
        self.pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)

    def on_scan(self, msg):
        """앞 ±HALF_WIDTH도 안에서 가장 가까운 거리를 저장한다."""
        best = math.inf
        for i, r in enumerate(msg.ranges):
            a = math.degrees(msg.angle_min + i * msg.angle_increment)
            if abs((a + 180) % 360 - 180) <= HALF_WIDTH and msg.range_min <= r <= msg.range_max:
                best = min(best, r)
        self.front = best

    def on_cmd(self, msg):
        """들어온 명령의 직진 속도를 구역에 맞게 바꿔 내보낸다. 회전과 후진은 그대로 둔다."""
        v = msg.twist.linear.x
        if self.front < STOP_ZONE:
            zone, v = "stop", min(v, 0.0)          # 앞으로는 못 가고, 뒤로는 갈 수 있다
        elif self.front < SLOW_ZONE:
            zone, v = "slow", min(v, 0.05)
        else:
            zone = "clear"
        if zone != self.zone:                      # 구역이 바뀔 때만 로그를 남긴다
            self.get_logger().info(f"{self.zone} -> {zone} (앞 {self.front:.2f}m)")
            self.zone = zone
        msg.twist.linear.x = v
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ZoneGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
