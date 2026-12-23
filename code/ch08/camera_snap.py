import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from cv_bridge import CvBridge                     # ROS 사진 메시지 <-> OpenCV 배열


class CameraSnap(Node):
    """카메라 사진을 한 장 받아 PNG로 저장하고, 주황색 픽셀이 사진의 어디에 있는지 알려 준다."""

    def __init__(self):
        super().__init__("camera_snap")
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, "/camera/image", self.on_image, qos_profile_sensor_data)
        self.done = False

    def on_image(self, msg):
        """사진 메시지를 받아 저장하고 주황색 영역을 찾는다. 한 번 하면 done을 켠다."""
        if self.done:
            return
        # imgmsg_to_cv2(메시지, "bgr8"): ROS 사진을 OpenCV용 BGR 배열로 바꿔 돌려준다
        img = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        cv2.imwrite("camera_snap.png", img)
        hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
        # inRange(사진, 아래, 위): 색 범위 안이면 255, 밖이면 0인 흑백 사진을 돌려준다
        mask = cv2.inRange(hsv, (5, 120, 80), (25, 255, 255))      # 주황색 범위
        n = int(cv2.countNonZero(mask))
        self.get_logger().info(f"사진 {img.shape[1]}x{img.shape[0]} 저장: camera_snap.png")
        if n > 0:
            ys, xs = np.nonzero(mask)
            cx = float(xs.mean())
            side = "가운데" if abs(cx - img.shape[1] / 2) < 40 else ("왼쪽" if cx < img.shape[1] / 2 else "오른쪽")
            self.get_logger().info(f"주황색 {n}픽셀, 무게중심 x={cx:.0f} ({side})")
        else:
            self.get_logger().info("주황색이 안 보인다")
        self.done = True


def main():
    rclpy.init()
    node = CameraSnap()
    while rclpy.ok() and not node.done:
        rclpy.spin_once(node, timeout_sec=0.1)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [camera_snap]: 사진 640x480 저장: camera_snap.png
# [INFO] [camera_snap]: 주황색 14161픽셀, 무게중심 x=141 (왼쪽)
