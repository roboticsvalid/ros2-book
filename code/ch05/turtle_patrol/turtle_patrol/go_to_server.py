import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup   # 여러 콜백을 동시에 돌려도 되는 묶음
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose
from factory_interfaces.action import GoTo                 # 5장에서 만든 액션 양식


def wrap(a):
    """각도 a(라디안)를 -pi~pi로 맞춰 돌려준다."""
    return math.atan2(math.sin(a), math.cos(a))


class GoToServer(Node):
    """go_to 액션 서버. 목표 (x, y)까지 비례 제어로 거북이를 몰고, 남은 거리를 피드백으로 보낸다."""

    def __init__(self):
        super().__init__("go_to_server")
        self.declare_parameter("max_speed", 2.0)           # 직진 속도 상한
        self.declare_parameter("tolerance", 0.1)           # 도착 판정 거리
        group = ReentrantCallbackGroup()                   # 위치 구독과 액션 실행이 동시에 돌게 한다
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)        # 앞에 /가 없다: 이름공간을 따른다
        self.sub = self.create_subscription(Pose, "pose", self.on_pose, 10, callback_group=group)
        self.server = ActionServer(self, GoTo, "go_to", self.execute,
                                   goal_callback=self.on_goal, cancel_callback=lambda h: CancelResponse.ACCEPT,
                                   callback_group=group)
        self.pose, self.busy = None, False

    def on_pose(self, msg):
        """위치를 받아 저장한다."""
        self.pose = msg

    def on_goal(self, goal):
        """일하는 중이면 거절하고, 아니면 받는다."""
        if self.busy:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def execute(self, handle):
        """목표까지 20Hz로 속도를 보낸다. 도착하면 성공, 취소되면 멈춘다. 결과(GoTo.Result)를 돌려준다."""
        self.busy = True
        result = GoTo.Result()
        t_wait = time.time()
        while self.pose is None and time.time() - t_wait < 3.0:   # 위치가 아직 안 왔으면 3초까지 기다린다
            time.sleep(0.05)
        if self.pose is None:
            self.get_logger().error("거북이 위치를 받지 못했다")
            handle.abort()                                       # 서버 사정으로 그만둔다 (ABORTED)
            self.busy = False
            return result
        gx, gy = handle.request.x, handle.request.y
        t0, fb = time.time(), GoTo.Feedback()
        tol = self.get_parameter("tolerance").value
        while rclpy.ok():
            if handle.is_cancel_requested:
                self.pub.publish(Twist())
                handle.canceled()
                break
            dx, dy = gx - self.pose.x, gy - self.pose.y
            dist = math.hypot(dx, dy)
            fb.distance_left = dist
            handle.publish_feedback(fb)
            if dist < tol:
                self.pub.publish(Twist())
                handle.succeed()
                result.success = True
                break
            err = wrap(math.atan2(dy, dx) - self.pose.theta)
            cmd = Twist()
            cmd.angular.z = 4.0 * err
            if abs(err) < 0.1:
                cmd.linear.x = min(1.5 * dist, self.get_parameter("max_speed").value)
            self.pub.publish(cmd)
            time.sleep(0.05)
        result.elapsed = time.time() - t0
        self.busy = False
        return result


def main():
    rclpy.init()
    node = GoToServer()
    try:
        rclpy.spin(node, executor=MultiThreadedExecutor())
    except (KeyboardInterrupt, ExternalShutdownException):   # Ctrl+C 또는 launch가 끄라고 할 때
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
