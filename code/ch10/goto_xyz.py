import sys
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from arm_kinematics import ik_down


class GotoXYZ(Node):
    """좌표를 받아 IK로 각도를 구하고 arm_controller에 보내는 노드."""

    def __init__(self):
        super().__init__("goto_xyz")
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")

    def go(self, x, y, z, seconds=2.0):
        """손끝을 (x, y, z)로 보낸다. 성공하면 True, 못 가거나 실패하면 False를 돌려준다."""
        q = ik_down(x, y, z)
        if q is None:
            self.get_logger().warn(f"({x}, {y}, {z})에는 갈 수 없다")
            return False
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["joint1", "joint2", "joint3", "joint4"]
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=q, time_from_start=Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9)))]
        self.arm.wait_for_server()
        f = self.arm.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f)
        rf = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, rf)
        ok = rf.result().result.error_code == 0
        self.get_logger().info(f"({x}, {y}, {z}) 각도 {[round(v, 2) for v in q]} -> {'도착' if ok else '실패'}")
        return ok


def main():
    # 사용법: python3 goto_xyz.py x y z   (단위 m, world 기준)
    x, y, z = (float(v) for v in sys.argv[1:4])
    rclpy.init()
    GotoXYZ().go(x, y, z)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
