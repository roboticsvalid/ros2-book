import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.executors import MultiThreadedExecutor, ExternalShutdownException     # 여러 일을 동시에 처리하는 실행기
from turtlesim.action import RotateAbsolute

SPEED = math.radians(45)          # 테이블 회전 속도: 1초에 45도
STEP = 0.1                        # 0.1초마다 움직이고 보고한다


class Turntable(Node):
    """/turntable/rotate 액션 서버. 목표 각도까지 돌며 피드백을 보내고, 취소를 받으면 멈춘다."""

    def __init__(self):
        super().__init__("turntable")
        self.angle = 0.0                                 # 지금 테이블 각도(라디안)
        self.busy = False                                # 지금 돌고 있는가
        # ActionServer(노드, 양식, 이름, 실행 함수, goal_callback, cancel_callback)
        self.server = ActionServer(
            self, RotateAbsolute, "/turntable/rotate", self.execute,
            goal_callback=self.on_goal, cancel_callback=self.on_cancel)
        self.get_logger().info("회전 테이블 준비 (0도)")

    def on_goal(self, goal):
        """목표를 받을지 정한다. 돌고 있는 중이거나 -360~360도 밖이면 거절한다."""
        if self.busy:
            self.get_logger().warn("돌고 있는 중이라 새 목표를 거절")
            return GoalResponse.REJECT
        deg = math.degrees(goal.theta)
        if abs(deg) > 360:
            self.get_logger().warn(f"{deg:.0f}도는 범위 밖이라 거절")
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def on_cancel(self, goal_handle):
        """취소 요청을 받을지 정한다. 언제든 받아 준다."""
        self.get_logger().info("취소 요청을 받았다")
        return CancelResponse.ACCEPT

    def execute(self, goal_handle):
        """목표 각도까지 0.1초마다 조금씩 돌며 피드백을 보낸다. 끝나면 결과를 돌려준다."""
        self.busy = True
        target = goal_handle.request.theta
        start = self.angle
        self.get_logger().info(f"{math.degrees(start):.0f}도 -> {math.degrees(target):.0f}도 회전 시작")
        fb = RotateAbsolute.Feedback()
        while True:
            if not rclpy.ok():                            # 노드가 꺼지는 중이면 조용히 끝낸다
                return RotateAbsolute.Result(delta=self.angle - start)
            if goal_handle.is_cancel_requested:           # 맡긴 쪽이 취소했는가
                goal_handle.canceled()                    # 상태를 CANCELED로
                self.get_logger().info(f"{math.degrees(self.angle):.0f}도에서 멈췄다")
                self.busy = False
                return RotateAbsolute.Result(delta=self.angle - start)
            left = target - self.angle
            if abs(left) < 1e-3:
                break
            move = max(-SPEED * STEP, min(SPEED * STEP, left))   # 한 번에 최대 4.5도
            self.angle += move
            fb.remaining = target - self.angle
            goal_handle.publish_feedback(fb)              # 피드백 보내기
            time.sleep(STEP)                              # 실제 테이블이 도는 시간 흉내
        goal_handle.succeed()                             # 상태를 SUCCEEDED로
        self.busy = False
        self.get_logger().info(f"{math.degrees(self.angle):.0f}도 도착")
        return RotateAbsolute.Result(delta=self.angle - start)


def main():
    rclpy.init()
    node = Turntable()
    executor = MultiThreadedExecutor()                    # 실행 중에도 취소 요청을 받을 수 있게 한다
    try:
        rclpy.spin(node, executor=executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [turntable]: 회전 테이블 준비 (0도)
# [INFO] [turntable]: 0도 -> 90도 회전 시작
# [INFO] [turntable]: 90도 도착
# [WARN] [turntable]: 400도는 범위 밖이라 거절
# [INFO] [turntable]: 90도 -> -90도 회전 시작
# [INFO] [turntable]: 취소 요청을 받았다
# [INFO] [turntable]: -45도에서 멈췄다
