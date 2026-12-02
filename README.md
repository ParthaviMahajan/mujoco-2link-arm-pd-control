# 2-Link Arm PD Control in MuJoCo

A planar 2-link robot arm simulated in MuJoCo and controlled by a joint-space PD controller written in Python. Joint angles, velocities and torques are logged every step and analysed with Pandas and Matplotlib.

## Files
- `arm.xml`: arm model (two links, two hinge joints about the y axis, two motors, gravity, 2 ms timestep)
- `arm_pd_control.py`: simulation, PD controller, metrics and plots
- `Link1_comparison.png`, `Link2_comparison.png`: joint angle against time for each gain set

## Run
```
pip install mujoco pandas matplotlib
python arm_pd_control.py
```

## Controller
`torque = Kp * (target - angle) - Kd * velocity`, computed once per 2 ms step for each joint. The target is 0 for both joints (arm held horizontal).

## Results (5 s simulation, target 0 deg)

| Kp | Kd | Link 1 steady-state error | Link 1 overshoot | Link 2 steady-state error | Link 2 overshoot |
|----|----|----|----|----|----|
| 50 | 5 | 11.01 deg | 2.65 deg (24.1 %) | 2.73 deg | 0.86 deg (31.6 %) |
| 100 | 10 | 5.59 deg | 0.57 deg (10.2 %) | 1.39 deg | 0.20 deg (14.2 %) |
| 200 | 10 | 2.81 deg | 0.66 deg (23.5 %) | 0.70 deg | 0.22 deg (30.7 %) |

Kp = 200, Kd = 20 was unstable: the arm oscillated and did not settle.

![Link 1 angle](Link1_comparison.png)
![Link 2 angle](Link2_comparison.png)

## Sine-wave tracking

Joint 1 follows `target1(t) = 0.5 sin(2 pi * 0.5 * t)` (amplitude 0.5 rad, about 28.6 deg; frequency 0.5 Hz, so one cycle takes 2 s). Joint 2 holds 0. Peak target velocity is 1.57 rad/s and peak acceleration 4.93 rad/s^2. Gains: Kp = 200, Kd = 10.

Each run lasts 6 s. The first cycle (t < 2 s) is excluded from the RMSE as a start-up transient, which leaves exactly two whole cycles (t = 2 to 6 s).

Two controller options are compared:
- **Target rate in the D term:** `Kd * (target_velocity - velocity)` instead of `-Kd * velocity`.
- **Gravity compensation:** the torque needed to hold the arm against gravity at the current angles is added to the command (shoulder `-m*g*[(3L/2)cos(th1) + (L/2)cos(th1+th2)]`, elbow `-m*g*(L/2)cos(th1+th2)`). The formulas were checked against MuJoCo's `qfrc_bias` over 13 poses (max difference: 1.7763568394002505e-15).

| Target rate in D | Gravity comp | Shoulder RMSE | Elbow RMSE |
|---|---|---|---|
| off | off | 0.0737 rad (4.22 deg) | 0.0120 rad (0.69 deg) |
| on | off | 0.0471 rad (2.70 deg) | 0.0120 rad (0.69 deg) |
| off | on | 0.0579 rad (3.32 deg) | 0.0037 rad (0.21 deg) |
| on | on | 0.0118 rad (0.68 deg) | 0.0038 rad (0.22 deg) |

![Joint 1 tracking error](sine_tracking_error.png)

### Why the errors look like this
The shoulder error has three parts: a constant gravity offset, a drag from the damper opposing the intended motion (Kd x velocity, about 0.0785 rad peak), and a part from accelerating the arm (about 0.0165 rad peak, using an estimated inertia of 0.67 kg m^2 for the extended arm). A hand estimate of these three predicted the four RMSEs to within about 2%. One part (the gravity offset) was inferred from the baseline run, so this is a consistency check rather than a fully independent prediction.

## Observations
- With a constant target, the arm settles below it, because holding the arm up against gravity needs a nonzero error. The steady-state error roughly halves each time Kp doubles (11.01, 5.59, 2.81 deg for Link 1), consistent with error = gravity torque / Kp.
- Overshoot was lowest for Kp = 100, Kd = 10. Raising Kp to 200 while keeping Kd = 10 gave back more overshoot, because damping did not increase along with stiffness.
- The instability at Kd = 20 is probably related to the discrete 2 ms control step, but I have not confirmed this.
- Both joints peak at the same time, because the shoulder's motion disturbs the elbow (the two links are coupled).
- Forward kinematics (own formula) checked against MuJoCo's tip position over 13 poses, including negative and large angles: maximum error about 2e-16 m.

## Not done
- An integral term (gravity is handled by feed-forward compensation instead)
- Unknown or mis-estimated model parameters: gravity compensation here uses the exact masses and lengths from the model, which a real robot would not have
- Other amplitudes, frequencies and gain sets were not explored