#!/usr/bin/env python3
"""Validate a character GLB against STRIDE's 21-bone runtime contract (src/character.rs).

Pure Python stdlib — requires no Blender, no trimesh, and no third-party packages.

Usage:
    python3 validate_glb_rig.py assets/models/character_rigged.glb
"""

import json
import math
import struct
import sys
from pathlib import Path

# Exact 21-bone hierarchy from src/character.rs (RigBone::ALL & RigBone::parent)
EXPECTED_PARENTS: dict[str, str | None] = {
    "Pelvis": None,
    "Spine": "Pelvis",
    "Chest": "Spine",
    "Neck": "Chest",
    "Head": "Neck",
    "LeftClavicle": "Chest",
    "LeftUpperArm": "LeftClavicle",
    "LeftForearm": "LeftUpperArm",
    "LeftHand": "LeftForearm",
    "RightClavicle": "Chest",
    "RightUpperArm": "RightClavicle",
    "RightForearm": "RightUpperArm",
    "RightHand": "RightForearm",
    "LeftThigh": "Pelvis",
    "LeftShin": "LeftThigh",
    "LeftFoot": "LeftShin",
    "LeftToe": "LeftFoot",
    "RightThigh": "Pelvis",
    "RightShin": "RightThigh",
    "RightFoot": "RightShin",
    "RightToe": "RightFoot",
}


def mat4_mul(a: list[float], b: list[float]) -> list[float]:
    """Multiply two column-major 4x4 matrices (glTF convention)."""
    out = [0.0] * 16
    for col in range(4):
        for row in range(4):
            out[col * 4 + row] = sum(a[k * 4 + row] * b[col * 4 + k] for k in range(4))
    return out


def node_local_matrix(node: dict) -> list[float]:
    if "matrix" in node:
        return [float(x) for x in node["matrix"]]
    tx, ty, tz = node.get("translation", [0.0, 0.0, 0.0])
    qx, qy, qz, qw = node.get("rotation", [0.0, 0.0, 0.0, 1.0])
    sx, sy, sz = node.get("scale", [1.0, 1.0, 1.0])
    # Rotation matrix from quaternion (column-major)
    xx, yy, zz = qx * qx, qy * qy, qz * qz
    xy, xz, yz = qx * qy, qx * qz, qy * qz
    wx, wy, wz = qw * qx, qw * qy, qw * qz
    return [
        (1.0 - 2.0 * (yy + zz)) * sx,
        (2.0 * (xy + wz)) * sx,
        (2.0 * (xz - wy)) * sx,
        0.0,
        (2.0 * (xy - wz)) * sy,
        (1.0 - 2.0 * (xx + zz)) * sy,
        (2.0 * (yz + wx)) * sy,
        0.0,
        (2.0 * (xz + wy)) * sz,
        (2.0 * (yz - wx)) * sz,
        (1.0 - 2.0 * (xx + yy)) * sz,
        0.0,
        float(tx),
        float(ty),
        float(tz),
        1.0,
    ]


def load_glb_json(path: Path) -> dict:
    raw = path.read_bytes()
    if len(raw) < 20:
        raise ValueError("file too small to be a valid GLB")
    magic, version, length = struct.unpack_from("<4sII", raw, 0)
    if magic != b"glTF" or version != 2:
        raise ValueError(f"not a glTF 2.0 binary (magic={magic!r}, version={version})")
    chunk_len, chunk_type = struct.unpack_from("<I4s", raw, 12)
    if chunk_type != b"JSON":
        raise ValueError(f"first GLB chunk is {chunk_type!r}, expected b'JSON'")
    return json.loads(raw[20 : 20 + chunk_len].decode("utf-8"))


def main() -> int:
    if len(sys.argv) != 2 or sys.argv[1] in ("-h", "--help"):
        print("Usage: python3 validate_glb_rig.py <path/to/character_rigged.glb>")
        return 2

    path = Path(sys.argv[1])
    if not path.is_file():
        print(f"FAIL: file not found: {path}")
        return 1

    try:
        gltf = load_glb_json(path)
    except Exception as exc:
        print(f"FAIL: could not parse GLB: {exc}")
        return 1

    errors: list[str] = []
    warnings: list[str] = []

    scenes = gltf.get("scenes", [])
    nodes = gltf.get("nodes", [])
    skins = gltf.get("skins", [])
    meshes = gltf.get("meshes", [])
    accessors = gltf.get("accessors", [])

    if not scenes:
        errors.append("no scenes found (Bevy loads #Scene0)")
    if not skins:
        errors.append("no skins found (mesh is not rigged)")

    # Build parent map & world transforms
    parent_idx: dict[int, int] = {}
    for idx, n in enumerate(nodes):
        for child in n.get("children", []):
            parent_idx[child] = idx

    world_mat: dict[int, list[float]] = {}

    def get_world(i: int) -> list[float]:
        if i in world_mat:
            return world_mat[i]
        local = node_local_matrix(nodes[i])
        if i in parent_idx:
            m = mat4_mul(get_world(parent_idx[i]), local)
        else:
            m = local
        world_mat[i] = m
        return m

    name_to_indices: dict[str, list[int]] = {}
    for idx, n in enumerate(nodes):
        name = n.get("name")
        if name:
            name_to_indices.setdefault(name, []).append(idx)

    skin_joints: set[int] = set()
    for skin in skins:
        skin_joints.update(skin.get("joints", []))

    # 1. Check all 21 required RigBone names, skin membership, and parent chain
    bone_idx: dict[str, int] = {}
    for bone_name in EXPECTED_PARENTS:
        hits = name_to_indices.get(bone_name, [])
        if not hits:
            errors.append(f"missing required RigBone node: {bone_name}")
            continue
        if len(hits) > 1:
            warnings.append(f"duplicate node name '{bone_name}' at indices {hits}")
        # Prefer the index inside skin_joints if multiple
        chosen = next((i for i in hits if i in skin_joints), hits[0])
        bone_idx[bone_name] = chosen
        if chosen not in skin_joints:
            errors.append(f"node '{bone_name}' (idx {chosen}) is not in any skin.joints list")

    for bone_name, exp_parent in EXPECTED_PARENTS.items():
        if bone_name not in bone_idx or exp_parent is None:
            continue
        if exp_parent not in bone_idx:
            continue
        cur = parent_idx.get(bone_idx[bone_name])
        actual_parent_name = nodes[cur].get("name") if cur is not None else None
        if actual_parent_name != exp_parent:
            errors.append(
                f"hierarchy mismatch: '{bone_name}' parent is '{actual_parent_name}', expected '{exp_parent}'"
            )

    # 2. Check skinned mesh primitives and position bounds
    skinned_prims = 0
    total_prims = 0
    min_y = math.inf
    max_y = -math.inf
    for mesh in meshes:
        for prim in mesh.get("primitives", []):
            total_prims += 1
            attrs = prim.get("attributes", {})
            if "JOINTS_0" in attrs and "WEIGHTS_0" in attrs:
                skinned_prims += 1
            pos_acc = attrs.get("POSITION")
            if pos_acc is not None and pos_acc < len(accessors):
                acc = accessors[pos_acc]
                if "min" in acc and "max" in acc and len(acc["min"]) >= 2:
                    min_y = min(min_y, float(acc["min"][1]))
                    max_y = max(max_y, float(acc["max"][1]))

    if total_prims == 0:
        errors.append("no mesh primitives found")
    elif skinned_prims == 0:
        errors.append("no mesh primitives have JOINTS_0 + WEIGHTS_0 skinning attributes")

    # 3. Check Pelvis height and overall character scale
    pelvis_y = None
    if "Pelvis" in bone_idx:
        m = get_world(bone_idx["Pelvis"])
        pelvis_y = m[13]
        if not (0.70 <= pelvis_y <= 1.15):
            warnings.append(
                f"Pelvis world Y is {pelvis_y:.3f} m (expected ~0.85–1.00 m for STRIDE's 0.92 m ragdoll)"
            )

    if math.isfinite(min_y) and math.isfinite(max_y):
        height = max_y - min_y
        if abs(min_y) > 0.08:
            warnings.append(f"mesh min_y is {min_y:.3f} m (expected feet flush near Y = 0.0)")
        if not (1.40 <= height <= 2.15):
            warnings.append(f"mesh height is {height:.3f} m (expected human scale ~1.60–1.95 m)")

    if gltf.get("animations"):
        warnings.append(
            f"GLB contains {len(gltf['animations'])} embedded animation clip(s); STRIDE ignores them and drives bones from Rust"
        )

    # Summary
    print(f"GLB: {path} ({path.stat().st_size / (1024 * 1024):.2f} MB)")
    print(f"  scenes={len(scenes)} nodes={len(nodes)} skins={len(skins)} skinned_prims={skinned_prims}/{total_prims}")
    print(f"  RigBones matched: {len(bone_idx)}/{len(EXPECTED_PARENTS)}")
    if pelvis_y is not None:
        print(f"  Pelvis world Y: {pelvis_y:.3f} m")
    if math.isfinite(min_y) and math.isfinite(max_y):
        print(f"  Mesh local Y bounds: [{min_y:.3f}, {max_y:.3f}] m (height={max_y - min_y:.3f} m)")

    for w in warnings:
        print(f"  WARN: {w}")
    for e in errors:
        print(f"  FAIL: {e}")

    if errors:
        print("RESULT: FAIL")
        return 1
    print("RESULT: PASS")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
