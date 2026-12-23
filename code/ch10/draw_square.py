import sys
import csv
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.duration import Duration as RDuration
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from builtin_interfaces.msg import Duration
from tf2_ros import Buffer, TransformListener      # 6장: TF를 받아 두고 물어보는 도구
from arm_kinematics import ik_down

Z = 0.05                                             # 바닥 위 5cm에서 그린다
CORNERS = [(0.12, -0.04), (0.20, -0.04), (0.20, 0.04), (0.12, 0.04), (0.12, -0.04)]   # 한 변 8cm 정사각형


def to_duration(t):
    """초(실수)를 궤적 시간 형식으로 바꿔 돌려준다."""
    return Duration(sec=int(t), nanosec=int((t % 1) * 1e9))


def make_points(step):
    """모서리 사이를 step(m) 간격으로 나눈 좌표 목록을 돌려준다. step이 None이면 모서리만."""
    pts = [CORNERS[0]]
    for (x0, y0), (x1, y1) in zip(CORNERS, CORNERS[1:]):
        n = 1 if step is None else round(max(abs(x1 - x0), abs(y1 - y0)) / step)
        pts += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(1, n + 1)]
    return pts


class SquareDrawer(Node):
    """손끝으로 정사각형을 그리고, 그동안 손끝 위치를 TF로 기록하는 노드."""

    def __init__(self):
        super().__init__("square_drawer")
        self.arm = ActionClient(self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.buf = Buffer()
        self.listener = TransformListener(self.buf, self)
        self.path = []                                   # 기록한 손끝 위치 (x, y, z)
        self.timer = None

    def record(self):
        """타이머가 부를 때마다 world 기준 tool_link 위치를 path에 더한다."""
        try:
            t = self.buf.lookup_transform("world", "tool_link", rclpy.time.Time())
        except Exception:
            return                                       # TF가 아직 없으면 이번은 건너뛴다
        p = t.transform.translation
        self.path.append((p.x, p.y, p.z))

    def send(self, xy_list, seconds_per_point):
        """좌표 목록을 IK로 바꿔 궤적 하나로 보내고 끝날 때까지 기다린다. 오류 번호를 돌려준다."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ["joint1", "joint2", "joint3", "joint4"]
        for i, (x, y) in enumerate(xy_list, start=1):
            q = ik_down(x, y, Z)
            if q is None:                                # 한 점이라도 못 가면 아예 보내지 않는다
                self.get_logger().error(f"({x:.3f}, {y:.3f}, {Z})에는 갈 수 없다")
                return -100
            goal.trajectory.points.append(JointTrajectoryPoint(positions=q, time_from_start=to_duration(i * seconds_per_point)))
        self.arm.wait_for_server()
        f = self.arm.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, f)
        rf = f.result().get_result_async()
        rclpy.spin_until_future_complete(self, rf)
        return rf.result().result.error_code


def main():
    # 사용법: python3 draw_square.py corner   또는   python3 draw_square.py fine
    mode = sys.argv[1] if len(sys.argv) > 1 else "fine"
    rclpy.init()
    node = SquareDrawer()
    node.send([CORNERS[0]], 2.0)                          # 먼저 시작 모서리로 간다
    if mode == "corner":
        pts, sec = make_points(None), 2.0                # 모서리 4개만, 한 변에 2초
    else:
        pts, sec = make_points(0.01), 0.25               # 1cm마다 점, 한 변(8점)에 2초
    node.timer = node.create_timer(0.05, node.record)    # 1초에 20번 손끝 기록
    code = node.send(pts[1:], sec)
    node.get_logger().info(f"{mode}: 점 {len(pts) - 1}개 보냄 -> {code}, 기록 {len(node.path)}개")
    with open(f"path_{mode}.csv", "w", newline="", encoding="utf-8") as fp:
        csv.writer(fp).writerows(node.path)
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
