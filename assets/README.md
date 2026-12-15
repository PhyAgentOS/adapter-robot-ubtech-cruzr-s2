# Robot Model Assets — UBTECH Cruzr S2 (`cruzr_s2_v1`)

This directory archives the verified URDF, STL visual/collision meshes, physics-tuned MuJoCo MJCF models, and glTF 2.0 visualization binary for the **UBTECH Cruzr S2** wheeled dual-arm humanoid robot.

| Subdirectory | Contents | Notes |
| --- | --- | --- |
| `urdf/` | `cruzr_s2_v1.urdf` | Portable relative mesh paths (`../meshes/cruzr_s2_v1/*.STL`) |
| `meshes/cruzr_s2_v1/` | 46 referenced `.STL` files (43.1 MB) | Pruned 13 unused bipedal leg/orphan STLs from upstream description archive |
| `mjcf/` | `cruzr_s2.xml`, `scene.xml` | 42 joints (26 actuated + 16 passive casters/protections), `implicitfast`, contact exclusions, studio scene |
| `glb/` | `cruzr_s2.glb` | Standalone glTF 2.0 Y-up visualization mesh generated from `cruzr_s2.xml` |
| `SHA256SUMS` | SHA-256 manifest | Verify via `(cd assets && sha256sum --check SHA256SUMS)` |
