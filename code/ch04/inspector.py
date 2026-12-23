import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from turtlesim.action import RotateAbsolute

FACES = [0, 90, 180, 270]          # 촬영할 방향(도)


class Inspector(Node):
    """회전 테이블에 방향을 차례로 맡기고, 도착하면 촬영한다. 시간이 넘으면 취소하고 멈춘다."""

    def __init__(self):
        super().__init__("inspector")
        self.declare_parameter("timeout", 4.0)
        self.client = ActionClient(self, RotateAbsolute, "/turntable/rotate")

    def wait(self, future, limit):
        """future가 끝나기를 최대 limit초 기다린다. 제때 끝나면 True."""
        end = time.time() + limit
        while not future.done() and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.05)       # 0.05초씩 일을 처리하며 기다린다
        return future.done()

    def turn_to(self, deg):
        """테이블을 deg도로 돌린다. 성공하면 True, 시간 초과로 취소하면 False."""
        goal = RotateAbsolute.Goal(theta=math.radians(deg))
        f = self.client.send_goal_async(goal)
        self.wait(f, 2.0)
        handle = f.result()
        if handle is None or not handle.accepted:
            self.get_logger().error(f"{deg}도 목표가 거절됐다")
            return False
        rf = handle.get_result_async()
        limit = self.get_parameter("timeout").value
        if not self.wait(rf, limit):                      # 제한 시간 안에 결과가 안 왔다
            self.get_logger().error(f"{deg}도 회전이 {limit:.0f}초를 넘었다. 취소한다")
            cf = handle.cancel_goal_async()               # 취소 요청
            self.wait(cf, 2.0)
            self.wait(rf, 2.0)                            # 서버가 멈추고 결과를 보낼 때까지
            return False
        return rf.result().status == GoalStatus.STATUS_SUCCEEDED

    def run(self):
        """네 면을 차례로 검사하고, 성공한 면 수를 돌려준다."""
        if not self.client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("회전 테이블 서버가 없다")
            return 0
        t0, done = time.time(), 0
        for i, deg in enumerate(FACES, start=1):
            if not self.turn_to(deg):
                self.get_logger().error("검사 중단")
                break
            self.get_logger().info(f"{i}면 촬영 ({deg}도)")
            done += 1
        self.get_logger().info(f"끝: {done}/{len(FACES)}면, {time.time() - t0:.1f}초")
        return done


def main():
    rclpy.init()
    node = Inspector()
    node.run()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [inspector]: 1면 촬영 (0도)
# [INFO] [inspector]: 2면 촬영 (90도)
# [INFO] [inspector]: 3면 촬영 (180도)
# [INFO] [inspector]: 4면 촬영 (270도)
# [INFO] [inspector]: 끝: 4/4면, 6.1초
