import math
import rclpy
from rclpy.time import Time
from geometry_msgs.msg import PointStamped, TransformStamped
from tf2_ros import Buffer
import tf2_geometry_msgs  # noqa: F401  buffer.transform이 PointStamped를 다룰 수 있게 해 준다


def quaternion_from_rpy(roll, pitch, yaw):
    """롤·피치·요(라디안)를 쿼터니언 (x, y, z, w)로 바꿔 돌려준다."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def tf(parent, child, xyz, rpy):
    """부모, 자식, 이동, 회전으로 시각 0의 TransformStamped를 만들어 돌려준다."""
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = parent, child
    t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = xyz
    (t.transform.rotation.x, t.transform.rotation.y,
     t.transform.rotation.z, t.transform.rotation.w) = quaternion_from_rpy(*rpy)
    return t


rclpy.init()
buf = Buffer()                                                  # 변환 창고
# set_transform_static(변환, 보낸 쪽 이름): 고정 변환을 창고에 직접 넣는다
buf.set_transform_static(tf("base_link", "camera_link", (0.10, 0.0, 0.25), (0.0, math.radians(30), 0.0)), "me")
buf.set_transform_static(tf("camera_link", "camera_optical", (0, 0, 0), (-math.pi / 2, 0.0, -math.pi / 2)), "me")

p = PointStamped()
p.header.frame_id = "camera_optical"            # 이 점은 카메라 광학 좌표계 기준이다
p.point.x, p.point.y, p.point.z = 0.0, 0.05, 0.60   # 사진 가운데, 5cm 아래, 60cm 앞
q = buf.transform(p, "base_link")               # 몸통 기준으로 바꾸기
print(f"카메라 기준 ({p.point.x:.2f}, {p.point.y:.2f}, {p.point.z:.2f})")
print(f"몸통 기준   ({q.point.x:.3f}, {q.point.y:.3f}, {q.point.z:.3f})")

t = buf.lookup_transform("base_link", "camera_optical", Time())  # Time() = 가장 최근 것
print(f"몸통에서 본 카메라 위치 ({t.transform.translation.x:.2f}, {t.transform.translation.y:.2f}, {t.transform.translation.z:.2f})")
rclpy.try_shutdown()
# 카메라 기준 (0.00, 0.05, 0.60)
# 몸통 기준   (0.595, 0.000, -0.093)
# 몸통에서 본 카메라 위치 (0.10, 0.00, 0.25)
