import math
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from std_srvs.srv import SetBool

GOALS = [(2.0, 2.0), (9.0, 2.0), (9.0, 9.0), (2.0, 9.0)]


def wrap(a):
    """각도 a(라디안)를 -pi~pi로 맞춰 돌려준다."""
    return math.atan2(math.sin(a), math.cos(a))


class PausablePatrol(Node):
    """네 모서리를 도는 순찰 노드. max_speed 파라미터와 /patrol/pause 서비스를 가진다."""

    def __init__(self):
        super().__init__("patrol")
        self.declare_parameter("max_speed", 2.0)
        self.pub = self.create_publisher(Twist, "/turtle1/cmd_vel", 10)
        self.sub = self.create_subscription(Pose, "/turtle1/pose", self.on_pose, 10)
        self.srv = self.create_service(SetBool, "/patrol/pause", self.on_pause)
        self.pose, self.idx, self.paused = None, 0, False
        self.start = time.time()
        self.timer = self.create_timer(0.05, self.control)

    def on_pose(self, msg):
        """위치를 받아 저장한다."""
        self.pose = msg

    def on_pause(self, request, response):
        """request.data가 True면 멈추고 False면 다시 간다. 결과를 response에 채워 돌려준다."""
        self.paused = request.data
        response.success = True
        response.message = "일시 정지" if self.paused else "순찰 재개"
        self.get_logger().info(response.message)
        return response

    def control(self):
        """20Hz로 목표를 향한 속도를 보낸다. 일시 정지 중이면 정지 명령을 보낸다."""
        if self.pose is None:
            return
        cmd = Twist()
        if self.paused:
            self.pub.publish(cmd)                          # 속도 0을 계속 보낸다
            return
        gx, gy = GOALS[self.idx]
        dx, dy = gx - self.pose.x, gy - self.pose.y
        dist = math.hypot(dx, dy)
        if dist < 0.1:
            self.get_logger().info(f"{self.idx + 1}번 목표 도착, {time.time() - self.start:.1f}초")
            self.idx = (self.idx + 1) % len(GOALS)
            self.start = time.time()
        else:
            err = wrap(math.atan2(dy, dx) - self.pose.theta)
            cmd.angular.z = 4.0 * err
            if abs(err) < 0.1:
                vmax = self.get_parameter("max_speed").value    # 매번 읽으므로 바꾸면 바로 적용
                cmd.linear.x = min(1.5 * dist, vmax)
        self.pub.publish(cmd)


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = PausablePatrol()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.pub.publish(Twist())
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [patrol]: 1번 목표 도착, 5.2초
# [INFO] [patrol]: 2번 목표 도착, 5.3초
# [INFO] [patrol]: 일시 정지
# [INFO] [patrol]: 순찰 재개
# [INFO] [patrol]: 3번 목표 도착, 11.6초
# [INFO] [patrol]: 4번 목표 도착, 4.9초
