from arm_kinematics import fk

# 9-5에서 명령으로 보낸 자세. TF로 본 손끝은 (0.210, 0.115, 0.176)이었다
x, y, z, tilt = fk(0.5, 0.6, 0.8, 1.0)
print(f"FK 계산: ({x:.3f}, {y:.3f}, {z:.3f}), 손 기울기 {tilt:.2f}rad")

# 모든 관절 0: 팔이 똑바로 서면 손끝은 받침 위 0.10+0.13+0.12+0.07 = 0.42m
print("차렷:", [round(v, 3) for v in fk(0, 0, 0, 0)])
