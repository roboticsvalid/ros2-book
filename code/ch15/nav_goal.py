import math
import sys
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from nav2_msgs.action import NavigateToPose          # Nav2의 "이 자세로 가라" 액션
from geometry_msgs.msg import PoseStamped


def make_pose(node, x, y, yaw_deg):
    """map 기준 목표 자세 (x, y, 방향)를 PoseStamped로 만들어 돌려준다."""
    p = PoseStamped()
    p.header.frame_id = "map"
    p.header.stamp = node.get_clock().now().to_msg()
    p.pose.position.x, p.pose.position.y = x, y
    p.pose.orientation.z = math.sin(math.radians(yaw_deg) / 2)
    p.pose.orientation.w = math.cos(math.radians(yaw_deg) / 2)
    return p


class GoalSender(Node):
    """NavigateToPose 액션으로 목표를 보내고, 가는 동안 남은 거리를 보여 주는 노드."""

    def __init__(self):
        super().__init__("goal_sender", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.client = ActionClient(self, NavigateToPose, "navigate_to_pose")
        self.last_log = 0.0
        self.goal_handle = None                                 # 지금 진행 중인 목표 (취소할 때 쓴다)

    def on_feedback(self, fb_msg):
        """피드백이 올 때마다 부른다. 2초에 한 번만 남은 거리와 걸린 시간을 쓴다."""
        fb = fb_msg.feedback
        t = fb.navigation_time.sec + fb.navigation_time.nanosec * 1e-9
        if t - self.last_log >= 2.0:
            self.last_log = t
            p = fb.current_pose.pose.position
            self.get_logger().info(f"{t:4.1f}초 위치 ({p.x:.2f}, {p.y:.2f}) 남은 거리 {fb.distance_remaining:.2f}m, 다시 계획 {fb.number_of_recoveries}번")

    def go(self, x, y, yaw_deg):
        """목표로 가서 끝날 때까지 기다린다. 결과 상태 숫자를 돌려준다 (4 = 성공)."""
        self.client.wait_for_server()
        goal = NavigateToPose.Goal()
        goal.pose = make_pose(self, x, y, yaw_deg)
        self.last_log = -10.0
        f = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        rclpy.spin_until_future_complete(self, f)
        self.goal_handle = f.result()
        if not self.goal_handle.accepted:
            self.get_logger().warn("목표가 거절됐다")
            return -1
        rf = self.goal_handle.get_result_async()
        rclpy.spin_until_future_complete(self, rf)
        status = rf.result().status
        self.goal_handle = None
        return status

    def cancel(self):
        """진행 중인 목표가 있으면 취소한다. 로봇이 그 자리에 선다."""
        if self.goal_handle is not None:
            f = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, f, timeout_sec=3.0)
            self.get_logger().info("목표를 취소했다")


def main():
    # 사용법: python3 nav_goal.py x y 방향(도)
    x, y, yaw = (float(v) for v in sys.argv[1:4])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)   # Ctrl+C 뒤에도 취소 요청을 보내려고
    node = GoalSender()
    try:
        status = node.go(x, y, yaw)
        node.get_logger().info("도착" if status == 4 else f"실패 (상태 {status})")
    except (KeyboardInterrupt, ExternalShutdownException):
        node.cancel()                                     # 프로그램만 끝나고 로봇은 계속 가는 일을 막는다
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
