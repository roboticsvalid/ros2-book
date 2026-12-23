import rclpy
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from arm_kinematics import ik_down                 # 10장
from find_cubes import CubeFinder                   # 이 장 앞부분

BINS = {"red": (0.05, 0.20), "blue": (0.05, -0.20)}  # 색마다 놓을 자리 (world, m)
ABOVE, GRASP, CARRY, DROP = 0.08, 0.013, 0.10, 0.035  # 손끝 높이: 물체 위, 집기, 옮기기, 내려놓기
OPEN, CLOSE = 0.02, 0.010


class CubeSorter(CubeFinder):
    """CubeFinder에 팔 움직이기를 더해, 찾은 물체를 색별 자리로 옮기는 노드."""

    def __init__(self):
        super().__init__("cube_sorter")                  # 노드 이름만 바꿔 CubeFinder를 그대로 물려받는다
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.gripper = ActionClient(self, FollowJointTrajectory, "/gripper_controller/follow_joint_trajectory")

    def send(self, client, joints, values, seconds):
        """관절 목표를 보내고 끝날 때까지 기다린다. 성공이면 True."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = joints
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[float(v) for v in values],
            time_from_start=Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9)))]
        client.wait_for_server()
        f = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f)
        rf = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, rf)
        return rf.result().result.error_code == 0

    def move(self, x, y, z, seconds=1.5):
        """손끝을 (x, y, z)로 보낸다. 못 가는 곳이면 보내지 않고 False."""
        q = ik_down(x, y, z)
        if q is None:
            self.get_logger().warn(f"({x:.3f}, {y:.3f}, {z:.3f})에는 갈 수 없다")
            return False
        return self.send(self.arm, ["joint1", "joint2", "joint3", "joint4"], q, seconds)

    def grip(self, width):
        """손가락을 width(m)만큼 벌린다(닫는다)."""
        return self.send(self.gripper, ["finger_left_joint", "finger_right_joint"], [width, width], 2.0)   # 천천히 닫아야 물체가 튕기지 않는다

    def pick_and_place(self, x, y, bx, by):
        """(x, y)의 물체를 집어 (bx, by)에 놓는다. 단계 하나라도 실패하면 False."""
        steps = [lambda: self.grip(OPEN),
                 lambda: self.move(x, y, ABOVE, 2.0), lambda: self.move(x, y, GRASP),
                 lambda: self.grip(CLOSE), lambda: self.move(x, y, CARRY),
                 lambda: self.move(bx, by, CARRY, 2.5), lambda: self.move(bx, by, DROP),
                 lambda: self.grip(OPEN), lambda: self.move(bx, by, CARRY)]
        return all(step() for step in steps)              # all()은 False가 나오면 거기서 멈춘다


def main():
    rclpy.init()
    node = CubeSorter()
    if not node.wait_ready():
        node.get_logger().error("사진, camera_info, TF 중 무언가가 오지 않는다")
        return
    found = node.find()
    node.get_logger().info("찾은 물체: " + ", ".join(f"{k} ({x:.3f}, {y:.3f})" for k, (x, y) in found.items()))
    for color, (x, y) in found.items():
        bx, by = BINS[color]
        ok = node.pick_and_place(x, y, bx, by)
        node.get_logger().info(f"{color}: ({x:.3f}, {y:.3f}) -> ({bx}, {by}) {'완료' if ok else '실패'}")
    node.send(node.arm, ["joint1", "joint2", "joint3", "joint4"], [0.0, 0.0, 0.0, 0.0], 2.5)   # 차렷
    after = node.find()                                   # 다시 찍어서 결과 확인
    node.get_logger().info("옮긴 뒤: " + ", ".join(f"{k} ({x:.3f}, {y:.3f})" for k, (x, y) in after.items()))
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
