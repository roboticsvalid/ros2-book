import math
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, LaserScan
from cv_bridge import CvBridge

STOP_DIST = 0.35      # 앞쪽 장애물이 이만큼 가까우면 멈춘다 (m)


class PalletSeeker(Node):
    """카메라로 주황 팔레트를 찾아 몸을 돌리고, 라이다로 거리를 보며 다가가 멈춘다."""

    def __init__(self):
        super().__init__("pallet_seeker")
        self.bridge = CvBridge()
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(Image, "/camera/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.offset = None        # 팔레트가 사진 가운데에서 벗어난 정도 (-1 왼쪽 ~ +1 오른쪽), 안 보이면 None
        self.front = math.inf     # 앞쪽 가장 가까운 거리
        self.state = "찾기"
        self.timer = self.create_timer(0.1, self.control)

    def on_image(self, msg):
        """사진에서 주황색 무게중심을 찾아 self.offset에 넣는다."""
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        mask = cv2.inRange(cv2.cvtColor(img, cv2.COLOR_BGR2HSV), (5, 120, 80), (25, 255, 255))
        if cv2.countNonZero(mask) < 200:                 # 너무 작으면 못 본 것으로
            self.offset = None
            return
        cx = float(np.nonzero(mask)[1].mean())
        self.offset = (cx - img.shape[1] / 2) / (img.shape[1] / 2)

    def on_scan(self, msg):
        """앞쪽 ±15도의 가장 가까운 거리를 self.front에 넣는다."""
        n = len(msg.ranges)
        idx = [i for i in range(n) if abs(msg.angle_min + i * msg.angle_increment) < math.radians(15)]
        vals = [msg.ranges[i] for i in idx if msg.range_min < msg.ranges[i] < msg.range_max]
        self.front = min(vals) if vals else math.inf

    def set_state(self, s):
        """상태가 바뀔 때만 로그를 남긴다."""
        if s != self.state:
            self.get_logger().info(f"{self.state} -> {s} (앞 {self.front:.2f}m)")
            self.state = s

    def control(self):
        """상태에 따라 속도를 보낸다: 찾기(제자리 회전) -> 접근(조향하며 직진) -> 도착(정지)."""
        cmd = Twist()
        if self.state == "도착":
            pass
        elif self.front < STOP_DIST:
            self.set_state("도착")
        elif self.offset is None:
            self.set_state("찾기")
            cmd.angular.z = 0.5                          # 왼쪽으로 돌며 찾는다
        else:
            self.set_state("접근")
            cmd.angular.z = -1.2 * self.offset           # 팔레트가 오른쪽이면 오른쪽으로
            cmd.linear.x = 0.25 if abs(self.offset) < 0.3 else 0.05
        self.pub.publish(cmd)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PalletSeeker()
    try:
        while rclpy.ok() and node.state != "도착":
            rclpy.spin_once(node, timeout_sec=0.1)
        node.get_logger().info("팔레트 앞에 도착했다")
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.pub.publish(Twist())
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [pallet_seeker]: 찾기 -> 접근 (앞 infm)
# [INFO] [pallet_seeker]: 접근 -> 도착 (앞 0.35m)
# [INFO] [pallet_seeker]: 팔레트 앞에 도착했다
