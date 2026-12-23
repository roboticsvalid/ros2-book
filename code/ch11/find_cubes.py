import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge                     # 8장: ROS 사진 <-> OpenCV 배열
from tf2_ros import Buffer, TransformListener
import tf2_geometry_msgs  # noqa: F401  buffer.transform이 PointStamped를 다룰 수 있게 해 준다

CUBE_TOP = 0.03                                     # 물체 윗면 높이 (m). 카메라는 윗면을 본다

# 색 이름: HSV 범위 목록 (빨강은 색상 0 근처와 180 근처 두 군데에 걸친다)
COLORS = {
    "red":  [((0, 120, 70), (10, 255, 255)), ((170, 120, 70), (180, 255, 255))],
    "blue": [((100, 120, 70), (130, 255, 255))],
}


class CubeFinder(Node):
    """위 카메라 사진에서 색 물체를 찾아 world 좌표로 바꾸는 노드."""

    def __init__(self, name="cube_finder"):
        super().__init__(name)
        self.bridge = CvBridge()
        self.image = None                                # 가장 최근 사진 (OpenCV 배열)
        self.K = None                                    # 카메라 내부 값: fx, fy, cx, cy
        self.create_subscription(Image, "/table_cam/image", self.on_image, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, "/table_cam/camera_info", self.on_info, qos_profile_sensor_data)
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)

    def on_image(self, msg):
        """사진이 올 때마다 OpenCV 배열로 바꿔 둔다."""
        self.image = self.bridge.imgmsg_to_cv2(msg, "bgr8")

    def on_info(self, msg):
        """camera_info의 k(3x3 행렬, 9개 숫자)에서 fx, fy, cx, cy를 꺼내 둔다."""
        k = msg.k
        self.K = (k[0], k[4], k[2], k[5])

    def find_pixels(self):
        """사진에서 색마다 가장 큰 덩어리의 가운데 픽셀 (u, v)를 찾아 {색: (u, v)}로 돌려준다."""
        hsv = cv2.cvtColor(self.image, cv2.COLOR_BGR2HSV)
        found = {}
        for name, ranges in COLORS.items():
            mask = np.zeros(hsv.shape[:2], np.uint8)
            for lo, hi in ranges:
                mask |= cv2.inRange(hsv, lo, hi)            # 범위 안이면 255, 밖이면 0
            contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            if not contours:
                continue
            c = max(contours, key=cv2.contourArea)          # 가장 큰 덩어리
            if cv2.contourArea(c) < 100:                     # 너무 작으면 잡티로 본다
                continue
            m = cv2.moments(c)                               # 덩어리의 무게중심 계산용 값
            found[name] = (m["m10"] / m["m00"], m["m01"] / m["m00"])
        return found

    def pixel_to_world(self, u, v):
        """픽셀 (u, v)가 가리키는 곳이 높이 CUBE_TOP 평면과 만나는 world 좌표 (x, y)를 돌려준다."""
        fx, fy, cx, cy = self.K
        # 1) 카메라에서 픽셀 쪽으로 뻗는 방향. 광학 좌표계: x 오른쪽, y 아래, z 앞(카메라가 보는 쪽)
        ray = ((u - cx) / fx, (v - cy) / fy, 1.0)
        # 2) 카메라 원점과 방향 위의 한 점을 TF로 world 좌표로 옮긴다 (6장의 점 옮기기)
        pts = []
        for x, y, z in [(0.0, 0.0, 0.0), ray]:
            p = PointStamped()
            p.header.frame_id = "table_cam_optical"
            p.header.stamp = Time().to_msg()                # 0 = 가장 최근 TF를 쓴다
            p.point.x, p.point.y, p.point.z = x, y, z
            q = self.buf.transform(p, "world")
            pts.append(np.array([q.point.x, q.point.y, q.point.z]))
        origin, d = pts[0], pts[1] - pts[0]
        # 3) 원점에서 d 방향으로 s배 가면 높이가 CUBE_TOP이 되는 s를 구한다
        s = (CUBE_TOP - origin[2]) / d[2]
        hit = origin + s * d
        return hit[0], hit[1]

    def wait_ready(self, timeout=10.0):
        """사진, camera_info, TF가 모두 올 때까지 기다린다. 준비되면 True."""
        end = self.get_clock().now().nanoseconds + timeout * 1e9
        while rclpy.ok() and self.get_clock().now().nanoseconds < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.image is not None and self.K is not None and self.buf.can_transform("world", "table_cam_optical", Time()):
                return True
        return False

    def find(self):
        """물체를 찾아 {색: (x, y)} world 좌표로 돌려준다."""
        for _ in range(5):                                  # 최신 사진을 받으려고 몇 번 돌린다
            rclpy.spin_once(self, timeout_sec=0.1)
        return {name: self.pixel_to_world(u, v) for name, (u, v) in self.find_pixels().items()}


def main():
    rclpy.init()
    node = CubeFinder()
    if not node.wait_ready():
        node.get_logger().error("사진, camera_info, TF 중 무언가가 오지 않는다")
        return
    for name, (u, v) in node.find_pixels().items():
        x, y = node.pixel_to_world(u, v)
        node.get_logger().info(f"{name}: 픽셀 ({u:.0f}, {v:.0f}) -> world ({x:.3f}, {y:.3f})")
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
