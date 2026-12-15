# SPDX-License-Identifier: Apache-2.0
"""Asset integrity, URDF/MJCF/GLB structure, and MuJoCo load tests for UBTECH Cruzr S2."""

from __future__ import annotations

import hashlib
import struct
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path

from robots_ubtech_cruzr_s2.config import CRUZR_S2_ACTUATOR_ORDER

REPO_ROOT = Path(__file__).resolve().parents[1]
ASSETS_DIR = REPO_ROOT / "assets"


class TestCruzrS2Assets(unittest.TestCase):
    def test_sha256sums_manifest(self) -> None:
        manifest = ASSETS_DIR / "SHA256SUMS"
        self.assertTrue(manifest.is_file(), "assets/SHA256SUMS must exist")
        entries = 0
        for raw in manifest.read_text(encoding="utf-8").splitlines():
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            expected_sha, rel_path = line.split(None, 1)
            target = ASSETS_DIR / rel_path
            self.assertTrue(target.is_file(), f"Missing asset listed in SHA256SUMS: {rel_path}")
            actual_sha = hashlib.sha256(target.read_bytes()).hexdigest()
            self.assertEqual(actual_sha, expected_sha, f"SHA-256 mismatch for {rel_path}")
            entries += 1
        self.assertGreaterEqual(entries, 49)  # 46 STLs + 1 URDF + 2 MJCF + 1 GLB = 50

    def test_urdf_structure_and_46_meshes_no_orphans(self) -> None:
        urdf_path = ASSETS_DIR / "urdf" / "cruzr_s2_v1.urdf"
        self.assertTrue(urdf_path.is_file())
        root = ET.parse(urdf_path).getroot()
        actuated = [
            j.attrib["name"]
            for j in root.findall("joint")
            if j.attrib.get("type") in ("revolute", "prismatic")
        ]
        self.assertEqual(actuated, list(CRUZR_S2_ACTUATOR_ORDER))

        referenced = set()
        for mesh in root.findall(".//mesh"):
            fname = mesh.attrib["filename"]
            resolved = (urdf_path.parent / fname).resolve()
            self.assertTrue(resolved.is_file(), f"URDF mesh missing: {fname}")
            referenced.add(resolved.name)

        archived = {p.name for p in (ASSETS_DIR / "meshes" / "cruzr_s2_v1").glob("*.STL")}
        self.assertEqual(len(referenced), 46)
        self.assertEqual(archived, referenced, "Archived STLs must match URDF-referenced set with zero orphans")

    def test_mjcf_structure_and_26_actuators(self) -> None:
        xml_path = ASSETS_DIR / "mjcf" / "cruzr_s2.xml"
        self.assertTrue(xml_path.is_file())
        root = ET.parse(xml_path).getroot()
        actuators = root.findall(".//actuator/position")
        self.assertEqual(len(actuators), 26)
        self.assertEqual([a.attrib["joint"] for a in actuators], list(CRUZR_S2_ACTUATOR_ORDER))
        mesh_dir = (xml_path.parent / root.find("compiler").attrib["meshdir"]).resolve()
        for mesh in root.findall(".//asset/mesh"):
            self.assertTrue((mesh_dir / mesh.attrib["file"]).is_file())

    def test_glb_header_valid(self) -> None:
        glb_path = ASSETS_DIR / "glb" / "cruzr_s2.glb"
        self.assertTrue(glb_path.is_file())
        raw = glb_path.read_bytes()
        self.assertGreater(len(raw), 1024)
        magic, version, total_len = struct.unpack("<4sII", raw[:12])
        self.assertEqual(magic, b"glTF")
        self.assertEqual(version, 2)
        self.assertEqual(total_len, len(raw))

    def test_mujoco_load_and_zero_collision_standby(self) -> None:
        try:
            import mujoco
        except ImportError:
            self.skipTest("mujoco optional extra not installed")
        for xml_name in ("cruzr_s2.xml", "scene.xml"):
            model = mujoco.MjModel.from_xml_path(str(ASSETS_DIR / "mjcf" / xml_name))
            self.assertEqual(model.nq, 42)
            self.assertEqual(model.nu, 26)
            data = mujoco.MjData(model)
            mujoco.mj_forward(model, data)
            self.assertEqual(data.ncon, 0, f"Unexpected self-collision at standby in {xml_name}")
            for _ in range(250):
                mujoco.mj_step(model, data)
            self.assertTrue(all(abs(float(v)) < 1e3 for v in data.qpos))


if __name__ == "__main__":
    unittest.main()
