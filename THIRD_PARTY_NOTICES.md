# Third-Party Notices

## UBTECH Robotics `cruzr_s2_description` (`cruzr_s2_v1`)
- **Files**: `assets/urdf/cruzr_s2_v1.urdf`, `assets/meshes/cruzr_s2_v1/*.STL` (46 referenced meshes), and base geometry in `assets/mjcf/cruzr_s2.xml`.
- **License**: Apache License 2.0 (declared in upstream `package.xml`).
- **Modifications**: Rewrote `package://cruzr_s2_description/meshes/` URDF paths to relative `../meshes/`, pruned 13 unreferenced STL files, added MuJoCo 4.x `implicitfast` solver options, armature/damping, contact exclusions, 26 actuators, studio `scene.xml`, and derived `assets/glb/cruzr_s2.glb`.
