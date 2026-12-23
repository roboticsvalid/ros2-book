import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from turtlesim.msg import Pose          # 거북이 위치 양식 (x, y, theta, ...)


class PoseWatcher(Node):
    """거북이 위치를 구독해서 0.5초에 한 번씩 x, y, 방향(도)을 로그로 남긴다."""

    def __init__(self):
        super().__init__("pose_watcher")
        # create_subscription(양식, 토픽, 콜백 함수, 큐 크기):
        #   이 토픽에 글이 올라올 때마다 콜백 함수를 불러 주는 구독자를 만든다
        self.sub = self.create_subscription(Pose, "/turtle1/pose", self.on_pose, 10)
        self.last = None                                   # 가장 최근에 받은 위치
        self.timer = self.create_timer(0.5, self.report)   # 보고는 0.5초에 한 번만

    def on_pose(self, msg):
        """위치 메시지(msg)를 받을 때마다 불린다. 받은 것을 저장만 한다."""
        self.last = msg

    def report(self):
        """가장 최근 위치를 사람이 읽기 쉬운 글로 남긴다."""
        if self.last is None:
            self.get_logger().warn("아직 위치를 못 받았다. turtlesim이 떠 있는지 확인한다")
            return
        deg = math.degrees(self.last.theta)                # math.degrees(라디안): 도 단위로 바꾼다
        self.get_logger().info(f"x={self.last.x:5.2f}  y={self.last.y:5.2f}  방향={deg:6.1f}도")


def main():
    rclpy.init()
    node = PoseWatcher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# (2-2의 Driver를 함께 돌릴 때)
# [INFO] [pose_watcher]: x= 6.86  y= 5.54  방향=   0.0도
# [INFO] [pose_watcher]: x= 7.63  y= 5.54  방향=   0.0도
# [INFO] [pose_watcher]: x= 8.38  y= 5.54  방향=   0.0도
# [INFO] [pose_watcher]: x= 8.52  y= 5.54  방향=  36.0도
# [INFO] [pose_watcher]: x= 8.52  y= 5.54  방향=  80.6도
# [INFO] [pose_watcher]: x= 8.51  y= 6.14  방향=  90.7도
