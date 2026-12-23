import math
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped


def make_initial_pose(node, x, y, yaw_deg):
    """map 기준 (x, y, 방향)을 /initialpose 메시지로 만들어 돌려준다."""
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    yaw = math.radians(yaw_deg)
    msg.pose.pose.orientation.z = math.sin(yaw / 2)       # z축으로만 돈 쿼터니언 (6장)
    msg.pose.pose.orientation.w = math.cos(yaw / 2)
    cov = [0.0] * 36                                       # 6×6 표. 대각선만 쓴다: x, y, ..., yaw
    cov[0], cov[7], cov[35] = 0.05, 0.05, 0.03             # "이 근처 어딘가"의 크기 (m², rad²)
    msg.pose.covariance = cov
    return msg


def main():
    # 사용법: python3 set_initial_pose.py [x y 방향(도)]  기본값은 0 0 0 (지도를 그리기 시작한 자리)
    x, y, yaw = (float(v) for v in sys.argv[1:4]) if len(sys.argv) >= 4 else (0.0, 0.0, 0.0)
    rclpy.init()
    node = Node("set_initial_pose", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
    pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
    while pub.get_subscription_count() == 0:               # amcl이 구독할 때까지 기다린다
        rclpy.spin_once(node, timeout_sec=0.2)
    for _ in range(3):                                     # 놓치지 않게 몇 번 보낸다
        rclpy.spin_once(node, timeout_sec=0.3)             # 시뮬레이션 시계(/clock)를 받아 둔다
        pub.publish(make_initial_pose(node, x, y, yaw))
    node.get_logger().info(f"처음 위치를 ({x}, {y}), {yaw}도로 알렸다")
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
