import csv
import math
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    """쿼터니언에서 z축 회전 각도(라디안)를 돌려준다."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class PoseCompare(Node):
    """1초에 2번 오도메트리 위치(odom 기준)와 SLAM이 고친 위치(map 기준)를 함께 기록하는 노드."""

    def __init__(self):
        super().__init__("pose_compare")
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.odom = None
        self.create_subscription(Odometry, "/odom", self.on_odom, 10)
        self.rows = []
        self.create_timer(0.5, self.record)

    def on_odom(self, msg):
        """가장 최근 오도메트리 위치를 저장한다."""
        p = msg.pose.pose.position
        self.odom = (p.x, p.y)

    def record(self):
        """map -> base_footprint TF와 오도메트리를 한 줄로 기록한다. map이 아직 없으면 건너뛴다."""
        if self.odom is None:
            return
        try:
            t = self.buf.lookup_transform("map", "base_footprint", Time())
        except Exception:
            return
        p = t.transform.translation
        self.rows.append((round(self.odom[0], 3), round(self.odom[1], 3), round(p.x, 3), round(p.y, 3)))
        if len(self.rows) % 40 == 0:                       # 20초마다 한 번 보여 준다
            ox, oy, mx, my = self.rows[-1]
            self.get_logger().info(f"odom ({ox:.2f}, {oy:.2f})  map ({mx:.2f}, {my:.2f})  차이 {math.hypot(ox - mx, oy - my) * 100:.0f}cm")


def main():
    rclpy.init()
    node = PoseCompare()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        with open("pose_compare.csv", "w", newline="", encoding="utf-8") as fp:
            csv.writer(fp).writerows(node.rows)
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
