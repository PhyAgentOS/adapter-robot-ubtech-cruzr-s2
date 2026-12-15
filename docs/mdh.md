# Kinematics, MDH, End-Effector Offsets (`t_ee`), and Calibration Provenance

## 1. Kinematic Chain Summary (`cruzr_s2_v1.urdf`)

All link transforms below come verbatim from the UBTECH `cruzr_s2_description` (`cruzr_s2_v1.urdf`, Apache-2.0) and were verified via MuJoCo 4.1 forward kinematics (`mj_forward`):

### Mobile Base & Lifter Chain
- **Wheelbase**: `driving_wheel_left_link` at `(0, +0.270, 0) m`, `driving_wheel_right_link` at `(0, -0.270, 0) m`; tire radius `r = 0.133 m` (wheel bottom sits at `z = -0.133 m` in `base_link`, so `base_link` is placed at `z = +0.133 m` in `scene.xml`).
- **Differential-drive mapping**:
  - `omega_left  = (vx - 0.270 * wz) / 0.133` (rad/s)
  - `omega_right = (vx + 0.270 * wz) / 0.133` (rad/s)
- **Articulated Lifter + Waist**:
  - `base_link → lifter_base_link`: `pos = (0, 0, 0.281) m`
  - `lifter_pitch_1 → lifter_pitch_2`: link length `0.276 m`
  - `lifter_pitch_2 → lifter_pitch_3`: link length `0.255 m`
  - `lifter_pitch_3 → waist_yaw_link`: offset `0.0855 m`
  - **Coupled vertical squat invariant**: `q_lifter_1 + q_lifter_2 + q_lifter_3 = 0` keeps `torso_link` vertical (`(q1, q2, q3) = (+s, -2s, +s)`).
- **Standing height (`q = 0`)**: `1.7728 m` (wheel bottom `0.000 m` to top of `head_pitch_link` `1.7728 m`).
- **Total URDF mass**: `176.78 kg`; neutral `CoM` at `(-0.0088, +0.0020, +0.3934) m` (in world frame with `base_link` at `z=0.133 m`).

### Dual 7-DOF Arm MDH / Link-Length Parameters
Both arms mount symmetrically onto `torso_link` at `y = ±0.15387 m` with a `10°` outward shoulder cant (`sin(10°) ≈ 0.1736`, `cos(10°) ≈ 0.9848`):

| Segment | Link Offset (URDF) | Joint Axis | Notes |
| --- | --- | --- | --- |
| `torso_link → {L,R}_arm_base_link` | `(0, ±0.15387, 0) m` | — | Symmetric 10° shoulder cant |
| `shoulder_pitch → shoulder_roll` | `d = 0.060 m` | Z-local | Shoulder offset |
| `shoulder_roll → shoulder_yaw` | `a = 0.083 m` | Z-local | Upper shoulder bridge |
| `shoulder_yaw → elbow_roll` | `a = -0.020 m, d = 0.213 m` | Z-local | Upper arm (`~0.296 m` combined shoulder-to-elbow) |
| `elbow_roll → elbow_yaw` | `a = +0.020 m, d = 0.10368 m` | Z-local | Elbow offset |
| `elbow_yaw → wrist_pitch` | `d = 0.11832 m` | Z-local | Forearm (`0.222 m` elbow-to-wrist) |
| `wrist_pitch → wrist_roll` | `a = 0.076 m` | Z-local | Wrist pitch-to-roll |
| `wrist_roll → sixforce_link` | `d = 0.07712 m` | fixed | 6-axis F/T sensor flange |
| `pgc_base_link → finger{1,2}_link` | **`t_ee = (0, 0, 0.22048) m`** | prismatic | PGC parallel gripper fingertip reference |

## 2. Provenance & Calibration Status (`rotation`, `scale`, `t_ee`)

| Parameter | Value / Formula | Source | Verification Status |
| --- | --- | --- | --- |
| **MDH / Link Frames** | Extracted from `assets/urdf/cruzr_s2_v1.urdf` | UBTECH `cruzr_s2_description` | Verified in MuJoCo 4.1 (`mj_forward` + 42-stage full-body sweep, zero NaN/Inf, 0 collisions) |
| **`t_ee` (L & R)** | `[0.0, 0.0, 0.22048] m` from `pgc_base_link` | `cruzr_s2_v1.urdf` (`L/R_finger1_joint`) | Verified in URDF & MuJoCo; real fingertip verification pending hardware |
| **VR `rotation` & `scale`** | OpenXR → Base `R = [[0,0,-1],[-1,0,0],[0,1,0]]`, `scale = [1,1,1]` | `config/vr.example.yaml` | Template placeholder (`N/A` — no VR headset or physical robot attached) |
| **Real FK Cross-Check** | Pending | Requires live Cruzr S2 hardware | Pending hardware arrival (`[○]`) |
