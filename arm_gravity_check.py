import mujoco
import math

model = mujoco.MjModel.from_xml_path("arm.xml")
data = mujoco.MjData(model)
m, g, L = 1.0, 9.81, 0.5    # must match arm.xml

def gravity_comp(angle1, angle2):
    gcomp1 = -m * g * ((3 * L / 2) * math.cos(angle1) + (L / 2) * math.cos(angle1 + angle2))
    gcomp2 = -m * g * (L / 2) * math.cos(angle1 + angle2)
    return gcomp1, gcomp2

# poses in degrees (theta1, theta2): same set as the FK check
angles = [(0,0),(90,0),(-90,0),(180,0),(45,-45),(20,-50),(-45,120),
          (135,-70),(10,170),(-100,-40),(60,60),(37,112),(-63,28)]

max_diff = 0.0
for theta1, theta2 in angles:
    data.qpos[0] = math.radians(theta1)
    data.qpos[1] = math.radians(theta2)
    data.qvel[:] = 0
    mujoco.mj_forward(model, data)

    mine1, mine2 = gravity_comp(data.qpos[0], data.qpos[1])
    mj1, mj2 = data.qfrc_bias[0], data.qfrc_bias[1]
    diff1 = abs(mine1 - mj1)
    diff2 = abs(mine2 - mj2)
    max_diff = max(max_diff, diff1, diff2)

    print(f"Pose {theta1:5}, {theta2:5} deg")
    print(f"  Mine:   {mine1:10.6f} {mine2:10.6f}")
    print(f"  MuJoCo: {mj1:10.6f} {mj2:10.6f}")
    print(f"  Diff:   {diff1:.2e} {diff2:.2e}")

print("Largest difference:", max_diff)