import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient                 # 액션을 맡기는 쪽
from action_msgs.msg import GoalStatus                # 끝난 상태 번호 (SUCCEEDED 등)
from turtlesim.action import RotateAbsolute


class Rotator(Node):
    """turtlesim 회전 액션에 목표를 보내고, 피드백과 결과를 로그로 남기는 노드."""

    def __init__(self):
        super().__init__("rotator")
        # ActionClient(노드, 양식, 액션 이름): 이 액션에 목표를 보낼 클라이언트를 만든다
        self.client = ActionClient(self, RotateAbsolute, "/turtle1/rotate_absolute")
        self.last_report = None

    def rotate(self, deg):
        """거북이를 deg도 방향으로 돌리고, 끝날 때까지 기다린 뒤 (상태, 결과)를 돌려준다."""
        self.client.wait_for_server()                      # 서버가 나타날 때까지 기다린다
        goal = RotateAbsolute.Goal()
        goal.theta = math.radians(deg)                     # math.radians(도): 라디안으로 바꾼다
        self.last_report = None
        # send_goal_async(목표, feedback_callback): 목표를 보낸다. 피드백이 오면 콜백이 불린다
        send_future = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()                      # 서버가 받아들였는지 담긴 손잡이
        if not handle.accepted:
            self.get_logger().warn("목표가 거절됐다")
            return None, None
        result_future = handle.get_result_async()          # 결과가 들어올 자리
        rclpy.spin_until_future_complete(self, result_future)
        res = result_future.result()
        return res.status, res.result

    def on_feedback(self, msg):
        """피드백(msg.feedback.remaining)을 받는다. 남은 각도가 30도 줄 때마다 한 번 로그를 남긴다."""
        left = math.degrees(abs(msg.feedback.remaining))
        if self.last_report is None or self.last_report - left >= 30:
            self.get_logger().info(f"  남은 각도 {left:5.1f}도")
            self.last_report = left


def main():
    rclpy.init()
    node = Rotator()
    for deg in [90, 180, -90, 0]:
        node.get_logger().info(f"{deg}도 방향으로 돌린다")
        status, result = node.rotate(deg)
        ok = "성공" if status == GoalStatus.STATUS_SUCCEEDED else f"상태 {status}"
        node.get_logger().info(f"{ok}, 실제로 돈 각도 {abs(math.degrees(result.delta)):.1f}도")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [rotator]: 90도 방향으로 돌린다
# [INFO] [rotator]:   남은 각도  90.0도
# [INFO] [rotator]:   남은 각도  59.7도
# [INFO] [rotator]:   남은 각도  29.5도
# [INFO] [rotator]: 성공, 실제로 돈 각도 88.9도
# [INFO] [rotator]: 180도 방향으로 돌린다
# [INFO] [rotator]:   남은 각도  91.1도
# [INFO] [rotator]:   남은 각도  60.8도
# [INFO] [rotator]:   남은 각도  30.6도
# [INFO] [rotator]:   남은 각도   0.3도
# [INFO] [rotator]: 성공, 실제로 돈 각도 90.8도
# ...
