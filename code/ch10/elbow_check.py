from math import degrees
from arm_kinematics import ik_down, LIMITS
import arm_kinematics as K

# 같은 목표에 "팔꿈치 위"와 "팔꿈치 아래" 두 답이 있다. 관절 범위 검사를 잠시 풀고 둘 다 본다
saved = K.LIMITS[:]
K.LIMITS[:] = [(-10, 10)] * 4
for elbow_up in (True, False):
    q = ik_down(0.22, 0.0, 0.08, elbow_up)
    print("팔꿈치 위 " if elbow_up else "팔꿈치 아래", [f"{degrees(v):.0f}도" for v in q])
K.LIMITS[:] = saved
print("joint2 범위:", [f"{degrees(v):.0f}도" for v in LIMITS[1]])
