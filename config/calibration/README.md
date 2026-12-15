# Calibration Artifacts (`config/calibration/`)

Store site-specific calibration files here (gitignored or committed without secrets):

- `camera_extrinsics.yaml`: Head RGB-D and wrist camera extrinsics relative to `head_pitch_link`, `L_wrist_roll_link`, and `R_wrist_roll_link`.
- `ft_zero_offsets.yaml`: Six-axis force/torque sensor bias offsets for `L_sixforce_link` and `R_sixforce_link`.
- `vr_alignment.yaml`: Verified `rotation`, `scale`, and `t_ee` offsets once a physical VR teleoperation workcell is commissioned.

> **Current status**: No physical Cruzr S2 unit is attached yet; no hardware calibration files have been recorded.
