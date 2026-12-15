# MuJoCo MJCF Assets (`cruzr_s2_v1`)

- `cruzr_s2.xml`: Full-body MuJoCo model with `integrator="implicitfast"`, harmonic-drive `armature`/`damping` per joint scale, 56 structural/adjacent `<contact><exclude>` pairs (leaving non-adjacent arm-vs-torso/base self-collision checks active), and **26 position actuators** (2 driving wheels + 3 lifter pitch + 1 waist yaw + 2 head + 7 left arm + 2 left PGC fingers + 7 right arm + 2 right PGC fingers). `base_link` is elevated at `z = 0.133 m` so all wheels sit flush on `z = 0`.
- `scene.xml`: Studio-lit verification scene including `cruzr_s2.xml`, checker floor, RGB origin axes, `1920×1080` offscreen framebuffer, and four cameras (`front`, `angle`, `side`, `top`).
