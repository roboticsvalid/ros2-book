from arm_kinematics import fk, ik_down

targets = [(0.22, 0.0, 0.08), (0.10, 0.18, 0.03), (0.15, -0.10, 0.05), (0.40, 0.0, 0.05), (0.02, 0.0, 0.05)]
for t in targets:
    q = ik_down(*t)
    if q is None:
        print(f"{t} -> 못 간다")
        continue
    x, y, z, tilt = fk(*q)          # 구한 각도를 다시 FK에 넣어 검산한다
    print(f"{t} -> 각도 {[round(v, 2) for v in q]} -> FK ({x:.3f}, {y:.3f}, {z:.3f}) 기울기 {tilt:.2f}")
