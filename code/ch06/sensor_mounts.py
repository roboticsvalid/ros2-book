import math
import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException   # 끄라는 신호로 spin이 멈출 때 생긴다
from geometry_msgs.msg import TransformStamped           # 변환 하나를 담는 양식
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster


def quaternion_from_rpy(roll, pitch, yaw):
    """롤·피치·요(라디안)를 받아 쿼터니언 (x, y, z, w)를 돌려준다."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def make_tf(node, parent, child, xyz, rpy):
    """부모·자식 이름, 이동(xyz), 회전(rpy)으로 TransformStamped 하나를 만들어 돌려준다."""
    t = TransformStamped()
    t.header.stamp = node.get_clock().now().to_msg()     # 지금 시각
    t.header.frame_id = parent                           # 부모 좌표계
    t.child_frame_id = child                             # 자식 좌표계
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    q = quaternion_from_rpy(*rpy)
    t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = q
    return t


class SensorMounts(Node):
    """로봇 몸통(base_link)에 붙은 라이다와 카메라의 장착 위치를 /tf_static으로 알린다."""

    def __init__(self):
        super().__init__("sensor_mounts")
        self.br = StaticTransformBroadcaster(self)       # 고정 변환을 보내는 도구
        tfs = [
            # 라이다: 몸통 가운데에서 뒤로 3cm, 위로 17cm. 회전 없음
            make_tf(self, "base_link", "base_scan", (-0.03, 0.0, 0.17), (0.0, 0.0, 0.0)),
            # 카메라 몸체: 앞으로 10cm, 위로 25cm, 30도 숙임
            make_tf(self, "base_link", "camera_link", (0.10, 0.0, 0.25), (0.0, math.radians(30), 0.0)),
            # 카메라 광학 좌표계: z가 앞, x가 오른쪽, y가 아래가 되도록 돌린다
            make_tf(self, "camera_link", "camera_optical", (0.0, 0.0, 0.0), (-math.pi / 2, 0.0, -math.pi / 2)),
        ]
        self.br.sendTransform(tfs)                       # 한 번 보내면 끝
        for t in tfs:
            self.get_logger().info(f"{t.header.frame_id} -> {t.child_frame_id} 알림")


def main():
    rclpy.init()
    node = SensorMounts()
    try:
        rclpy.spin(node)                                 # 노드가 살아 있어야 나중에 온 노드도 받는다
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
# [INFO] [sensor_mounts]: base_link -> base_scan 알림
# [INFO] [sensor_mounts]: base_link -> camera_link 알림
# [INFO] [sensor_mounts]: camera_link -> camera_optical 알림
