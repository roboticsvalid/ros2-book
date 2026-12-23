import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster                  # 움직이는 변환을 보내는 도구
from turtlesim.msg import Pose


class TurtleTF(Node):
    """turtle 파라미터로 정한 거북이의 위치를 world -> 거북이 이름 변환으로 계속 보낸다."""

    def __init__(self):
        super().__init__("turtle_tf")
        self.name = self.declare_parameter("turtle", "turtle1").value
        self.br = TransformBroadcaster(self)
        self.sub = self.create_subscription(Pose, f"/{self.name}/pose", self.on_pose, 10)
        self.count = 0

    def on_pose(self, msg):
        """위치 메시지를 받을 때마다 같은 내용을 변환으로 바꿔 보낸다."""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = "world"
        t.child_frame_id = self.name
        t.transform.translation.x = msg.x
        t.transform.translation.y = msg.y
        # 평면 회전(요)만 있으므로 쿼터니언은 z, w 두 칸만 쓴다
        t.transform.rotation.z = math.sin(msg.theta / 2)
        t.transform.rotation.w = math.cos(msg.theta / 2)
        self.br.sendTransform(t)
        self.count += 1
        if self.count % 62 == 1:                           # 1초에 한 번쯤만 로그
            self.get_logger().info(f"world -> {self.name}: ({msg.x:.2f}, {msg.y:.2f}) 방향 {math.degrees(msg.theta):.0f}도")


def main():
    rclpy.init()
    node = TurtleTF()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [turtle_tf]: world -> turtle1: (5.54, 5.54) 방향 0도
# [INFO] [turtle_tf]: world -> turtle1: (5.54, 5.54) 방향 0도
