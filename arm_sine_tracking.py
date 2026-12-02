import mujoco
import math
import matplotlib.pyplot as plt
import pandas as pd

model = mujoco.MjModel.from_xml_path("arm.xml")
m, g, L = 1.0, 9.81, 0.5
freq, amp = 0.5, 0.5

def run_sine(use_target_rate, use_gravity_compensation, kp = 200, kd = 10, sec = 6):
    n = int(round(sec / model.opt.timestep))
    data = mujoco.MjData(model)
    rows = []
    

    for i in range(n):
        target1, target2= amp * math.sin(2 * math.pi * freq * data.time), 0
        angle1, angle2 = data.qpos[0], data.qpos[1]
        vel1, vel2 = data.qvel[0], data.qvel[1]
        if use_target_rate:
                target1_vel = amp * math.pi * math.cos(math.pi * data.time)
        else:
            target1_vel = 0
    
        if use_gravity_compensation:
            gcomp1 = -m * g * ((3 * L / 2) * math.cos(angle1) + (L / 2) * math.cos(angle1 + angle2))
            gcomp2 = -m * g * (L / 2) * math.cos(angle1 + angle2)
        else:
            gcomp1, gcomp2 = 0, 0

        torque1 = kp * (target1 - angle1) + kd * (target1_vel - vel1) + gcomp1
        torque2 = kp * (target2 - angle2) - kd * vel2 + gcomp2
        data.ctrl[0] = torque1
        data.ctrl[1] = torque2
        err1, err2 = target1 - angle1, target2 - angle2
        rows.append({
            "Time" : data.time,  
            "Target1" : target1, "Position1" : data.qpos[0], "Err1" : err1,
            "Target2" : target2, "Position2" : data.qpos[1], "Err2" : err2
        })
        mujoco.mj_step(model, data)
    return pd.DataFrame(rows)

status = [(True, True), (True, False), (False, True), (False, False)]

results = []
for rate, gravity in status:
    table = run_sine(rate, gravity)
    compensation_table = table[table["Time"] >= 2.0]
    rmse1 = math.sqrt((compensation_table["Err1"] ** 2).mean())
    rmse2 = math.sqrt((compensation_table["Err2"] ** 2).mean())
    label = f"rate={rate}, gravity={gravity}"
    print(label, "| RMSE1:", rmse1, "| RMSE2:", rmse2)
    results.append((label, table))

for label, table in results:
    plt.plot(table["Time"], table["Err1"] * 57.3, label=label)
plt.xlabel("Time (s)")
plt.ylabel("Joint 1 error (degrees)")
plt.legend()
plt.savefig("sine_tracking_error.png")
plt.show()
