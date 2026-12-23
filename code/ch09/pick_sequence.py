import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration

# 미리 가르쳐 둔 자세 (joint1~4, 라디안). 10장에서 이 숫자를 계산으로 구한다
POSES = {
    "home":        [0.00, 0.00, 0.00, 0.00],
    "above_pick":  [0.00, 0.92, 0.89, 1.33],     # 집게 끝 (0.22, 0, 0.08): 물체 바로 위
    "pick":        [0.00, 1.18, 0.98, 0.98],     # (0.22, 0, 0.013): 물체 가운데 높이까지 내려감
    "lift":        [0.00, 0.89, 0.79, 1.47],     # (0.22, 0, 0.10): 들어 올림
    "above_place": [1.06, 0.75, 1.03, 1.36],     # (0.10, 0.18, 0.10): 놓을 자리 위 (왼쪽 앞)
    "place":       [1.06, 0.99, 1.21, 0.94],     # (0.10, 0.18, 0.03): 물체 바닥이 닿는 높이
}
OPEN, CLOSE = 0.02, 0.010                        # 손가락 하나가 벌어지는 거리(m). 0.015에서 물체에 닿는다

# 할 일 순서: (종류, 값, 걸리는 초)
STEPS = [("grip", OPEN, 1.0), ("move", "above_pick", 2.0), ("move", "pick", 1.5), ("grip", CLOSE, 1.0),
         ("move", "lift", 1.5), ("move", "above_place", 2.5), ("move", "place", 1.5), ("grip", OPEN, 1.0),
         ("move", "above_place", 1.5), ("move", "home", 2.5)]


class PickSequence(Node):
    """정해진 자세와 집게 동작을 차례로 실행해 물체를 옮기는 노드."""

    def __init__(self):
        super().__init__("pick_sequence")
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.gripper = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")

    def send(self, client, joints, values, seconds):
        """client에 관절 이름과 목표 값을 보내고 끝날 때까지 기다린다. 오류 번호(0이면 성공)를 돌려준다."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        p = JointTrajectoryPoint(positions=[float(v) for v in values],
                                 time_from_start=Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9)))
        goal.trajectory.points = [p]
        client.wait_for_server()
        f = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f)
        rf = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, rf)
        return rf.result().result.error_code

    def run(self):
        """STEPS를 차례로 실행한다. 하나라도 실패하면 멈추고 False를 돌려준다."""
        for i, (kind, value, sec) in enumerate(STEPS, start=1):
            if kind == "move":
                code = self.send(self.arm, ["joint1", "joint2", "joint3", "joint4"], POSES[value], sec)
                what = f"자세 {value}"
            else:
                code = self.send(self.gripper, ["finger_left_joint", "finger_right_joint"], [value, value], sec)
                what = "집게 " + ("열기" if value == OPEN else "닫기")
            self.get_logger().info(f"{i:2d}. {what:18s} {'성공' if code == 0 else f'실패({code})'}")
            if code != 0:
                return False
        return True


def main():
    rclpy.init()
    node = PickSequence()
    ok = node.run()
    node.get_logger().info("옮기기 끝" if ok else "중간에 멈췄다")
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
