"""my_arm(9장)의 정기구학(FK)과 역기구학(IK). ROS 없이 계산만 한다."""
from math import atan2, acos, cos, sin, hypot, pi

# 9장 URDF의 치수 (m)
H = 0.10     # 바닥 ~ 어깨(joint2) 높이: 받침 0.06 + 회전부 0.04
L2 = 0.13    # 윗팔: 어깨 ~ 팔꿈치
L3 = 0.12    # 아래팔: 팔꿈치 ~ 손목
L4 = 0.07    # 손: 손목 ~ 집게 끝(tool_link)

LIMITS = [(-pi, pi), (-pi / 2, pi / 2), (-2.6, 2.6), (-2.0, 2.0)]   # URDF의 관절 범위


def fk(q1, q2, q3, q4):
    """관절 각도 4개(라디안)를 받아 손끝 위치 (x, y, z)와 손끝 기울기(라디안)를 돌려준다."""
    a2 = q2              # 윗팔이 수직에서 앞으로 기운 각도
    a3 = q2 + q3         # 아래팔이 기운 각도 (앞 관절 각도가 쌓인다)
    a4 = q2 + q3 + q4    # 손이 기운 각도. pi(180도)이면 손끝이 바로 아래를 본다
    # 팔 평면 안에서: r = 받침 중심에서 앞으로 간 거리, z = 높이
    r = L2 * sin(a2) + L3 * sin(a3) + L4 * sin(a4)
    z = H + L2 * cos(a2) + L3 * cos(a3) + L4 * cos(a4)
    # 팔 평면을 joint1만큼 돌려 x, y로 나눈다
    return r * cos(q1), r * sin(q1), z, a4


def ik_down(x, y, z, elbow_up=True):
    """손끝이 바로 아래를 보며 (x, y, z)에 가는 관절 각도 4개를 돌려준다. 못 가면 None."""
    q1 = atan2(y, x)                 # 1) 목표 쪽으로 몸을 돌린다
    r = hypot(x, y)                  # 2) 팔 평면 안의 앞 거리
    wr, wz = r, z + L4               # 3) 손끝이 아래를 보므로 손목은 손끝 바로 위 L4에 있다
    dr, dz = wr, wz - H              # 어깨에서 손목까지
    d2 = dr * dr + dz * dz
    c3 = (d2 - L2 * L2 - L3 * L3) / (2 * L2 * L3)   # 4) 삼각형 세 변으로 팔꿈치 각도의 cos를 구한다
    if not -1.0 <= c3 <= 1.0:
        return None                  # 팔을 다 펴도 안 닿거나, 너무 가까워 접어도 안 된다
    q3 = acos(c3) if elbow_up else -acos(c3)
    # 5) 어깨 각도: 어깨→손목 방향에서 팔꿈치가 꺾인 만큼 뺀다
    q2 = atan2(dr, dz) - atan2(L3 * sin(q3), L2 + L3 * cos(q3))
    q4 = pi - q2 - q3                # 6) 세 각도의 합이 pi가 되게 손목을 맞춘다
    q = [q1, q2, q3, q4]
    for v, (lo, hi) in zip(q, LIMITS):
        if not lo <= v <= hi:
            return None              # 계산은 됐지만 관절 범위를 벗어난다
    return q
