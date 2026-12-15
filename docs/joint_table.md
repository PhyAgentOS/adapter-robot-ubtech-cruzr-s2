# UBTECH Cruzr S2 (`cruzr_s2_v1`) — Full-Body 26-DOF Joint Specification

All kinematic parameters below are extracted directly from `assets/urdf/cruzr_s2_v1.urdf` and verified in MuJoCo 4.1 (`assets/mjcf/cruzr_s2.xml`).

## 1. Active Actuated Joints (26 DOF — Canonical Order)

| # | Joint Name | Group | Type | Unit | URDF Limits | Safe Soft Limits | Max Vel | Max Effort | World Axis @ `q=0` | Positive Direction |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| 0 | `driving_wheel_left_joint` | `wheels` | revolute | rad | `[-1e9, +1e9]` | `[-1000, +1000]` | 15.0 rad/s | 1000 Nm | `(0, +1, 0)` | Forward roll (`+X`) |
| 1 | `driving_wheel_right_joint` | `wheels` | revolute | rad | `[-1e9, +1e9]` | `[-1000, +1000]` | 15.0 rad/s | 1000 Nm | `(0, +1, 0)` | Forward roll (`+X`) |
| 2 | `lifter_pitch_1_joint` | `lifter_waist` | revolute | rad | `[-1.5708, +1.5708]` | `[-0.55, +0.75]` | 1.2 rad/s | 600 Nm | `(0, -1, 0)` | Lower lifter pitch backward (`-X`) |
| 3 | `lifter_pitch_2_joint` | `lifter_waist` | revolute | rad | `[-2.6180, +2.6180]` | `[-1.50, +1.10]` | 1.2 rad/s | 500 Nm | `(0, -1, 0)` | Mid lifter knee pitch (coupled `-2s` for vertical squat) |
| 4 | `lifter_pitch_3_joint` | `lifter_waist` | revolute | rad | `[-1.5708, +1.5708]` | `[-0.55, +0.75]` | 1.2 rad/s | 400 Nm | `(0, -1, 0)` | Upper lifter pitch (`q1+q2+q3=0` keeps torso vertical) |
| 5 | `waist_yaw_joint` | `lifter_waist` | revolute | rad | `[-2.9671, +2.9671]` | `[-2.60, +2.60]` | 1.5 rad/s | 300 Nm | `(0, 0, -1)` | Clockwise from top (`±170°`) |
| 6 | `head_yaw_joint` | `head` | revolute | rad | `[-1.6580, +1.6580]` | `[-1.40, +1.40]` | 3.14 rad/s | 4.5 Nm | `(0, 0, +1)` | Turn head left (CCW from top) |
| 7 | `head_pitch_joint` | `head` | revolute | rad | `[-0.7854, +0.5236]` | `[-0.65, +0.45]` | 3.14 rad/s | 4.5 Nm | `(0, -1, 0)` | Tilt head up (`+`) / down (`-`) |
| 8 | `L_shoulder_pitch_joint` | `left_arm` | revolute | rad | `[-2.8623, +2.8623]` | `[-2.40, +2.40]` | 3.14 rad/s | 80 Nm | `(0, -0.985, -0.174)` | Swing left arm backward (`+`) / forward (`-`) |
| 9 | `L_shoulder_roll_joint` | `left_arm` | revolute | rad | `[-1.8850, +0.1222]` | `[-1.75, +0.05]` | 3.14 rad/s | 80 Nm | `(-1, 0, 0)` | Negative abducts left arm outward (`+Y`) |
| 10 | `L_shoulder_yaw_joint` | `left_arm` | revolute | rad | `[-2.9322, +2.9322]` | `[-2.60, +2.60]` | 3.14 rad/s | 45 Nm | `(0, +0.174, -0.985)` | Upper-arm internal/external roll |
| 11 | `L_elbow_roll_joint` | `left_arm` | revolute | rad | `[-2.6529, +0.0349]` | `[-2.45, 0.00]` | 3.14 rad/s | 45 Nm | `(+1, 0, 0)` | Negative flexes left elbow |
| 12 | `L_elbow_yaw_joint` | `left_arm` | revolute | rad | `[-2.9322, +2.9322]` | `[-2.60, +2.60]` | 3.14 rad/s | 20 Nm | `(0, +0.174, -0.985)` | Forearm pronation/supination |
| 13 | `L_wrist_pitch_joint` | `left_arm` | revolute | rad | `[-1.6580, +1.6580]` | `[-1.50, +1.50]` | 3.14 rad/s | 20 Nm | `(0, -0.985, -0.174)` | Wrist pitch |
| 14 | `L_wrist_roll_joint` | `left_arm` | revolute | rad | `[-2.0245, +2.0245]` | `[-1.90, +1.90]` | 3.14 rad/s | 20 Nm | `(-1, 0, 0)` | Wrist flange roll |
| 15 | `L_finger1_joint` | `left_gripper` | prismatic | m | `[-0.100, +0.100]` | `[-0.038, 0.000]` | 0.25 m/s | 30 N | `(-1, 0, 0)` | Negative opens finger outward (`0` = closed) |
| 16 | `L_finger2_joint` | `left_gripper` | prismatic | m | `[-0.100, +0.100]` | `[-0.038, 0.000]` | 0.25 m/s | 30 N | `(+1, 0, 0)` | Negative opens finger outward (`0` = closed) |
| 17 | `R_shoulder_pitch_joint` | `right_arm` | revolute | rad | `[-2.8623, +2.8623]` | `[-2.40, +2.40]` | 3.14 rad/s | 80 Nm | `(0, +0.985, -0.174)` | Mirrored right shoulder pitch |
| 18 | `R_shoulder_roll_joint` | `right_arm` | revolute | rad | `[-1.8850, +0.1222]` | `[-1.75, +0.05]` | 3.14 rad/s | 80 Nm | `(+1, 0, 0)` | Negative abducts right arm outward (`-Y`) |
| 19 | `R_shoulder_yaw_joint` | `right_arm` | revolute | rad | `[-2.9322, +2.9322]` | `[-2.60, +2.60]` | 3.14 rad/s | 45 Nm | `(0, -0.174, -0.985)` | Mirrored upper-arm yaw |
| 20 | `R_elbow_roll_joint` | `right_arm` | revolute | rad | `[-2.6529, +0.0349]` | `[-2.45, 0.00]` | 3.14 rad/s | 45 Nm | `(-1, 0, 0)` | Negative flexes right elbow |
| 21 | `R_elbow_yaw_joint` | `right_arm` | revolute | rad | `[-2.9322, +2.9322]` | `[-2.60, +2.60]` | 3.14 rad/s | 20 Nm | `(0, -0.174, -0.985)` | Mirrored forearm yaw |
| 22 | `R_wrist_pitch_joint` | `right_arm` | revolute | rad | `[-1.6580, +1.6580]` | `[-1.50, +1.50]` | 3.14 rad/s | 20 Nm | `(0, +0.985, -0.174)` | Mirrored wrist pitch |
| 23 | `R_wrist_roll_joint` | `right_arm` | revolute | rad | `[-2.0245, +2.0245]` | `[-1.90, +1.90]` | 3.14 rad/s | 20 Nm | `(+1, 0, 0)` | Mirrored wrist flange roll |
| 24 | `R_finger1_joint` | `right_gripper` | prismatic | m | `[-0.100, +0.100]` | `[-0.038, 0.000]` | 0.25 m/s | 30 N | `(+1, 0, 0)` | Negative opens finger outward (`0` = closed) |
| 25 | `R_finger2_joint` | `right_gripper` | prismatic | m | `[-0.100, +0.100]` | `[-0.038, 0.000]` | 0.25 m/s | 30 N | `(-1, 0, 0)` | Negative opens finger outward (`0` = closed) |

## 2. Passive Base Wheels & Fixed Sensor Frames

- **Passive continuous joints (16)**: Four dual-wheel caster assemblies (`driven_wheel_{left,right}_{front,rear}_{yaw,roll_left,roll_right}_joint`, 12 DOF) plus four anti-tip protection rollers (`protection_{left,right}_{front,rear}_joint`, 4 DOF). Modeled as damped passive hinges in `assets/mjcf/cruzr_s2.xml`.
- **Fixed sensor & mount frames (9)**: `base_lifter_joint`, `torso_waist_joint`, `head_base_joint`, `L_arm_base_joint`, `R_arm_base_joint`, `L_sixforce_joint` (6-axis F/T sensor), `R_sixforce_joint`, `L_pgc_base_joint`, `R_pgc_base_joint`.
