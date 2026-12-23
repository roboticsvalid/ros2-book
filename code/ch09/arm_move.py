import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory        # 관절 궤적을 따라가라는 액션
from trajectory_msgs.msg import JointTrajectoryPoint          # 궤적의 점 하나: 각도들 + 도착 시각
from builtin_interfaces.msg import Duration

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]


class ArmMover(Node):
    """arm_controller에 목표 각도를 보내 팔을 움직이는 노드."""

    def __init__(self):
        super().__init__("arm_mover")
        self.client = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")

    def move(self, angles, seconds):
        """4축 각도(라디안 목록)로 seconds초 동안 움직인다. 끝나면 (오류 번호, 설명)을 돌려준다."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        point = JointTrajectoryPoint()
        point.positions = [float(a) for a in angles]
        point.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
        goal.trajectory.points = [point]                         # 점 하나: 지금 자세 -> 이 자세
        self.client.wait_for_server()
        f = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f)
        if not f.result().accepted:
            return -1, "거절됨"
        rf = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, rf)
        r = rf.result().result
        return r.error_code, r.error_string                     # 0이면 성공


def main():
    rclpy.init()
    node = ArmMover()
    poses = [("앞으로 숙이기", [0.0, 0.8, 0.8, 0.8], 2.0),
             ("왼쪽 보기", [1.2, 0.8, 0.8, 0.8], 2.0),
             ("차렷", [0.0, 0.0, 0.0, 0.0], 3.0)]
    for name, angles, sec in poses:
        code, text = node.move(angles, sec)
        node.get_logger().info(f"{name} {angles} -> {code} {text}")
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
