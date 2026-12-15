#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Export a standalone glTF 2.0 binary (.glb) of UBTECH Cruzr S2 from MuJoCo MJCF.

Uses MuJoCo's evaluated world transforms at the standing neutral pose and converts
from MuJoCo Z-up to glTF 2.0 Y-up via a proper right-handed rotation (det = +1).
Zero external dependencies beyond `mujoco` and `numpy`.
"""

from __future__ import annotations

import argparse
import json
import struct
from pathlib import Path

import mujoco
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[1]
DEFAULT_XML = REPO_ROOT / "assets" / "mjcf" / "cruzr_s2.xml"
DEFAULT_OUT = REPO_ROOT / "assets" / "glb" / "cruzr_s2.glb"

# Proper right-handed rotation: MuJoCo Z-up -> glTF 2.0 Y-up: (x, y, z) -> (x, z, -y)
R_ZUP_TO_YUP = np.array(
    [
        [1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0],
        [0.0, -1.0, 0.0],
    ],
    dtype=np.float64,
)


def _compute_vertex_normals(verts: np.ndarray, faces: np.ndarray) -> np.ndarray:
    v0 = verts[faces[:, 0]]
    v1 = verts[faces[:, 1]]
    v2 = verts[faces[:, 2]]
    fn = np.cross(v1 - v0, v2 - v0)
    norms = np.zeros_like(verts, dtype=np.float64)
    np.add.at(norms, faces[:, 0], fn)
    np.add.at(norms, faces[:, 1], fn)
    np.add.at(norms, faces[:, 2], fn)
    lens = np.linalg.norm(norms, axis=1, keepdims=True)
    lens = np.where(lens > 1e-12, lens, 1.0)
    return (norms / lens).astype(np.float32)


def _pad4(data: bytes, pad_byte: bytes = b"\x00") -> bytes:
    rem = len(data) % 4
    return data if rem == 0 else data + pad_byte * (4 - rem)


def export_glb(xml_path: Path, out_path: Path) -> dict[str, int]:
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)

    bin_chunks: list[bytes] = []
    buffer_views: list[dict] = []
    accessors: list[dict] = []
    materials: list[dict] = []
    mat_index: dict[tuple[float, float, float, float], int] = {}
    primitives: list[dict] = []

    offset = 0
    total_verts = 0
    total_tris = 0

    def add_chunk(raw: bytes, target: int) -> int:
        nonlocal offset
        padded = _pad4(raw, b"\x00")
        bv_idx = len(buffer_views)
        buffer_views.append(
            {
                "buffer": 0,
                "byteOffset": offset,
                "byteLength": len(raw),
                "target": target,
            }
        )
        bin_chunks.append(padded)
        offset += len(padded)
        return bv_idx

    for g in range(model.ngeom):
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        # Export visual meshes (group 1) only so collision duplicates are excluded
        if model.geom_group[g] != 1:
            continue
        mid = int(model.geom_dataid[g])
        if mid < 0:
            continue

        v_adr = int(model.mesh_vertadr[mid])
        v_num = int(model.mesh_vertnum[mid])
        f_adr = int(model.mesh_faceadr[mid])
        f_num = int(model.mesh_facenum[mid])

        local_v = model.mesh_vert[v_adr : v_adr + v_num].astype(np.float64)
        faces = model.mesh_face[f_adr : f_adr + f_num].astype(np.uint32)

        R = data.geom_xmat[g].reshape(3, 3)
        p = data.geom_xpos[g]
        world_v = (local_v @ R.T) + p
        gltf_v = (world_v @ R_ZUP_TO_YUP.T).astype(np.float32)
        normals = _compute_vertex_normals(gltf_v.astype(np.float64), faces)

        rgba = tuple(round(float(x), 4) for x in model.geom_rgba[g])
        if rgba not in mat_index:
            mat_index[rgba] = len(materials)
            materials.append(
                {
                    "name": f"mat_{len(materials)}",
                    "pbrMetallicRoughness": {
                        "baseColorFactor": list(rgba),
                        "metallicFactor": 0.20,
                        "roughnessFactor": 0.55,
                    },
                }
            )

        bv_pos = add_chunk(gltf_v.tobytes(), 34962)
        acc_pos = len(accessors)
        accessors.append(
            {
                "bufferView": bv_pos,
                "componentType": 5126,  # FLOAT
                "count": len(gltf_v),
                "type": "VEC3",
                "min": gltf_v.min(axis=0).tolist(),
                "max": gltf_v.max(axis=0).tolist(),
            }
        )

        bv_nrm = add_chunk(normals.tobytes(), 34962)
        acc_nrm = len(accessors)
        accessors.append(
            {
                "bufferView": bv_nrm,
                "componentType": 5126,
                "count": len(normals),
                "type": "VEC3",
            }
        )

        idx_flat = faces.reshape(-1)
        bv_idx = add_chunk(idx_flat.tobytes(), 34963)
        acc_idx = len(accessors)
        accessors.append(
            {
                "bufferView": bv_idx,
                "componentType": 5125,  # UNSIGNED_INT
                "count": int(idx_flat.size),
                "type": "SCALAR",
            }
        )

        primitives.append(
            {
                "attributes": {"POSITION": acc_pos, "NORMAL": acc_nrm},
                "indices": acc_idx,
                "material": mat_index[rgba],
            }
        )
        total_verts += len(gltf_v)
        total_tris += len(faces)

    bin_blob = b"".join(bin_chunks)
    gltf = {
        "asset": {
            "version": "2.0",
            "generator": "adapter-robot-ubtech-cruzr-s2 export_glb_from_mjcf.py",
        },
        "scene": 0,
        "scenes": [{"name": "CruzrS2Scene", "nodes": [0]}],
        "nodes": [{"name": "cruzr_s2_v1", "mesh": 0}],
        "meshes": [{"name": "cruzr_s2_v1_mesh", "primitives": primitives}],
        "materials": materials,
        "buffers": [{"byteLength": len(bin_blob)}],
        "bufferViews": buffer_views,
        "accessors": accessors,
    }
    json_bytes = _pad4(json.dumps(gltf, separators=(",", ":")).encode("utf-8"), b" ")
    bin_bytes = _pad4(bin_blob, b"\x00")

    total_len = 12 + 8 + len(json_bytes) + 8 + len(bin_bytes)
    header = struct.pack("<4sII", b"glTF", 2, total_len)
    json_chunk = struct.pack("<I4s", len(json_bytes), b"JSON") + json_bytes
    bin_chunk = struct.pack("<I4s", len(bin_bytes), b"BIN\x00") + bin_bytes

    out_path.parent.mkdir(parents=True, exist_ok=True)
    out_path.write_bytes(header + json_chunk + bin_chunk)
    return {
        "primitives": len(primitives),
        "vertices": total_verts,
        "triangles": total_tris,
        "bytes": total_len,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--xml", type=Path, default=DEFAULT_XML)
    parser.add_argument("--out", type=Path, default=DEFAULT_OUT)
    args = parser.parse_args()
    stats = export_glb(args.xml, args.out)
    print(json.dumps({"ok": True, "out": str(args.out), **stats}))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
