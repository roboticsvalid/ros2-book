import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from rclpy.time import Time
from geometry_msgs.msg import Twist
from tf2_ros import Buffer, TransformListener, TransformException
from turtlesim.srv import Spawn


class Follower(Node):
    """turtle2를 만들고, TF로 turtle1의 상대 위치를 구해 따라가게 한다."""

    def __init__(self):
        super().__init__("follower")
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)       # /tf를 받아 버퍼에 넣는다
        self.pub = self.create_publisher(Twist, "/turtle2/cmd_vel", 10)
        self.spawn_turtle2()
        self.timer = self.create_timer(0.1, self.follow)
        self.was_close = None

    def spawn_turtle2(self):
        """/spawn 서비스로 (2, 2)에 turtle2를 만든다. 이미 있으면 turtlesim이 거절한다."""
        cli = self.create_client(Spawn, "/spawn")
        cli.wait_for_service()
        f = cli.call_async(Spawn.Request(x=2.0, y=2.0, theta=0.0, name="turtle2"))
        rclpy.spin_until_future_complete(self, f)
        self.get_logger().info(f"만든 거북이: '{f.result().name}' (비어 있으면 이미 있다)")

    def follow(self):
        """0.1초마다 turtle2 기준 turtle1 위치를 구해서 속도를 보낸다."""
        try:
            # lookup_transform(목표, 원래, 시각): 목표(turtle2) 좌표계에서 본 원래(turtle1)의 변환
            t = self.buf.lookup_transform("turtle2", "turtle1", Time())
        except TransformException as e:                        # 아직 변환이 없을 때
            self.get_logger().info(f"변환 기다리는 중: {e}", throttle_duration_sec=2.0)
            return
        x, y = t.transform.translation.x, t.transform.translation.y   # turtle2 기준 turtle1 위치
        dist = math.hypot(x, y)
        cmd = Twist()
        close = dist < 1.0
        if not close:
            cmd.angular.z = 4.0 * math.atan2(y, x)              # turtle1 쪽으로 돈다
            cmd.linear.x = 1.0 * dist                           # 멀수록 빨리
        if close != self.was_close:
            self.get_logger().info("가까워서 멈춘다" if close else f"{dist:.1f}칸 떨어짐. 따라간다")
            self.was_close = close
        self.pub.publish(cmd)


def main():
    rclpy.init()
    node = Follower()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [follower]: 만든 거북이: 'turtle2' (비어 있으면 이미 있다)
# [INFO] [follower]: 5.9칸 떨어짐. 따라간다
# [INFO] [follower]: 가까워서 멈춘다
# [INFO] [follower]: 1.1칸 떨어짐. 따라간다
# [INFO] [follower]: 가까워서 멈춘다
