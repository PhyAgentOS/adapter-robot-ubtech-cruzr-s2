# 02 — Standalone Dora 1.x Node Tests (`examples/02_dora_tests/`)

Implements all four handbook test scripts (`Robot接入手册 §9.2`) wired to the Forge 2 **`robots_ubtech_cruzr_s2`** Dora node (`forge_robot.run_dora_robot_node`) under **Dora 1.0.1**:

- `robot_state_publisher.py` — Runs the Forge 2 `CruzrS2Driver` Dora node publishing 26-DOF `state` (`JointState`).
- `robot_action_subscriber.py` — Subscribes to `state` and publishes full-body `action` (`JointCommand`) + `locomotion_command` (`LocomotionCommand`).
- `end_effector_test.py` — Exercises left & right PGC parallel grippers (`L/R_finger1/2_joint`) via `action/gripper`.
- `camera_topic_test.py` — Publishes synthetic `64×64×3` RGB frames over Dora Arrow `image` topic.

Run:
```bash
cd examples/02_dora_tests
dora run dataflow.yaml --stop-after 4s
```
