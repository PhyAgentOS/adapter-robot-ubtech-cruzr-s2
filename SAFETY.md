# Safety Policy — UBTECH Cruzr S2 (`adapter-robot-ubtech-cruzr-s2`)

The UBTECH Cruzr S2 is a **176.8 kg, 1.77 m** wheeled dual-arm humanoid robot capable of up to 15 kg payload and 2 m/s chassis speed. Treat every physical bring-up with industrial safety discipline:

1. **Disabled by default**: `config/robot.example.yaml` and `config/cruzr_s2_real.yaml.example` enforce `output_enabled: false` and `chassis_output_enabled: false`.
2. **Coupled lifter protection**: `safety.py` enforces `|lifter_pitch_1 + lifter_pitch_2 + lifter_pitch_3| <= max_torso_pitch_rad` (`0.25 rad` default) so the upper torso cannot pitch dangerously out of balance.
3. **Step guard & finiteness**: Non-finite values (`NaN`/`Inf`) are rejected immediately; single-tick joint deltas are clamped (or rejected in `reject` mode).
4. **Emergency stop latch**: Calling `driver.stop()` immediately zeroes chassis/joint velocities and latches an emergency stop blocking all further commands until clean reconnection.
5. **Physical hardware gate**: Never enable `output_enabled: true` or `chassis_output_enabled: true` on a physical Cruzr S2 without a cleared cell, an operator holding the physical E-stop, and read-only telemetry verified first.
