"""
Rig, texture-enhance, outline, and verify the TRELLIS 3D parkour character in Blender 4.0+.

Usage:
    blender -b --python scripts/rig_character.py -- \
        --input assets/models/character_raw_hq.glb \
        --output assets/models/character_rigged.glb \
        --preview-dir /tmp/rig_previews
"""

import argparse
import math
import os
import sys
import tempfile

import bmesh
import bpy
import numpy as np
from mathutils import Euler, Matrix, Vector


def parse_args():
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--input",
        default="assets/models/character_raw_hq.glb",
    )
    parser.add_argument(
        "--output",
        default="assets/models/character_rigged.glb",
    )
    parser.add_argument(
        "--preview-dir",
        default="/tmp/rig_previews",
    )
    parser.add_argument(
        "--apose-front",
        default="",
    )
    parser.add_argument(
        "--skip-previews",
        action="store_true",
    )
    return parser.parse_args(argv)


def enhance_character_textures():
    """Color-grade and crisp-sharpen the baked TRELLIS texture in pure numpy so it matches the sunlit reference board."""
    for img in list(bpy.data.images):
        if img.size[0] == 0 or img.size[1] == 0:
            continue
        w, h = img.size[0], img.size[1]
        print(f"Enhancing texture '{img.name}' ({w}x{h})...")
        px = np.empty(w * h * 4, dtype=np.float32)
        img.pixels.foreach_get(px)
        px = px.reshape((h, w, 4))
        rgb = np.clip(px[:, :, :3], 0.0, 1.0)

        # Gentle midtone lift (TRELLIS bakes slightly darker than sunlit reference)
        rgb = np.power(rgb, 0.87)

        # Saturation boost (1.24x around luminance)
        lum = (0.2126 * rgb[:, :, 0] + 0.7152 * rgb[:, :, 1] + 0.0722 * rgb[:, :, 2])[:, :, None]
        rgb = np.clip(lum + (rgb - lum) * 1.24, 0.0, 1.0)

        # Mild contrast & brightness polish
        rgb = np.clip((rgb - 0.5) * 1.08 + 0.525, 0.0, 1.0)

        # Gentle 3x3 unsharp mask for crisp cloth folds without amplifying face pixelation
        pad = np.pad(rgb, ((1, 1), (1, 1), (0, 0)), mode="edge")
        blur = (
            pad[0:-2, 0:-2] + 2.0 * pad[0:-2, 1:-1] + pad[0:-2, 2:]
            + 2.0 * pad[1:-1, 0:-2] + 4.0 * pad[1:-1, 1:-1] + 2.0 * pad[1:-1, 2:]
            + pad[2:, 0:-2] + 2.0 * pad[2:, 1:-1] + pad[2:, 2:]
        ) / 16.0
        rgb = np.clip(rgb + (rgb - blur) * 0.35, 0.0, 1.0)

        px[:, :, :3] = rgb
        px[:, :, 3] = 1.0
        img.pixels.foreach_set(px.ravel())
        img.update()

        tmp_png = os.path.join(tempfile.gettempdir(), f"enhanced_{img.name}.png")
        img.filepath_raw = tmp_png
        img.file_format = "PNG"
        img.save()
        img.pack()
        print(f"Enhanced & packed texture '{img.name}' ({img.size[0]}x{img.size[1]})")


def bake_crisp_face_and_clean_hair(mesh_obj, apose_front_path):
    """
    Bake a 2048x2048 UV texture via Cycles EMIT that:
      1. Preserves the enhanced 3D TRELLIS body/outfit texture everywhere.
      2. Cleans white background bleed off the sculpted teal hair tips.
      3. Orthographically projects the crisp illustrated eyes/brows/nose/lips from the
         studio A-pose artwork cleanly onto the front face oval.
    """
    if not os.path.exists(apose_front_path):
        print(f"Skipping face projection: {apose_front_path} not found")
        return

    mat = mesh_obj.data.materials[0]
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links

    # Find original Base Color image node
    orig_tex_node = None
    bsdf = None
    for n in nodes:
        if n.type == "BSDF_PRINCIPLED":
            bsdf = n
        elif n.type == "TEX_IMAGE":
            orig_tex_node = n
    if not orig_tex_node or not bsdf:
        print("Skipping face projection: missing BSDF or base texture node")
        return

    # Bake 3D position & normal into temporary 2048x2048 float images via Cycles EMIT,
    # then composite cleanly in pure numpy (100% exact math, zero node spaghetti, ~3s total!)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 1
    scene.cycles.use_denoising = False
    scene.render.bake.margin = 16

    bpy.ops.object.select_all(action="DESELECT")
    mesh_obj.select_set(True)
    bpy.context.view_layer.objects.active = mesh_obj

    out_node = [n for n in nodes if n.type == "OUTPUT_MATERIAL"][0]
    geom_node = nodes.new("ShaderNodeNewGeometry")
    add_node = nodes.new("ShaderNodeVectorMath")
    add_node.operation = "ADD"
    scale_node = nodes.new("ShaderNodeVectorMath")
    scale_node.operation = "SCALE"
    emit_node = nodes.new("ShaderNodeEmission")
    bake_target_node = nodes.new("ShaderNodeTexImage")

    def bake_channel(source_socket, name, offset, scale, res=2048):
        img = bpy.data.images.new(name, width=res, height=res, alpha=False, float_buffer=True)
        img.colorspace_settings.name = "Non-Color"
        bake_target_node.image = img
        nodes.active = bake_target_node

        add_node.inputs[1].default_value = (offset, offset, offset)
        scale_node.inputs["Scale"].default_value = scale

        for sock in (add_node.inputs[0], scale_node.inputs[0], emit_node.inputs["Color"], out_node.inputs["Surface"]):
            for l in list(sock.links):
                links.remove(l)

        links.new(source_socket, add_node.inputs[0])
        links.new(add_node.outputs["Vector"], scale_node.inputs[0])
        links.new(scale_node.outputs["Vector"], emit_node.inputs["Color"])
        links.new(emit_node.outputs["Emission"], out_node.inputs["Surface"])

        bpy.ops.object.bake(type="EMIT")
        arr = np.empty(res * res * 4, dtype=np.float32)
        img.pixels.foreach_get(arr)
        bpy.data.images.remove(img)
        return (arr.reshape((res, res, 4))[:, :, :3] / scale) - offset

    # Encode [-2, +2] -> [0, 1] for Position, and [-1, +1] -> [0, 1] for Normal
    pos_map = bake_channel(geom_node.outputs["Position"], "BakePos", offset=2.0, scale=0.25, res=2048)
    nrm_map = bake_channel(geom_node.outputs["Normal"], "BakeNrm", offset=1.0, scale=0.5, res=2048)

    # Restore material graph to Principled BSDF
    for l in list(out_node.inputs["Surface"].links):
        links.remove(l)
    links.new(bsdf.outputs["BSDF"], out_node.inputs["Surface"])
    for n in (geom_node, add_node, scale_node, emit_node, bake_target_node):
        nodes.remove(n)

    # Read current enhanced base texture (2048x2048, bottom-up)
    base_img = orig_tex_node.image
    w, h = base_img.size[0], base_img.size[1]
    base_px = np.empty(w * h * 4, dtype=np.float32)
    base_img.pixels.foreach_get(base_px)
    base_px = base_px.reshape((h, w, 4))
    rgb = base_px[:, :, :3].copy()

    # Load front A-pose image via Blender image API (zero PIL dependency!)
    ref_img = bpy.data.images.load(apose_front_path)
    rw, rh = ref_img.size[0], ref_img.size[1]
    ref_px = np.empty(rw * rh * 4, dtype=np.float32)
    ref_img.pixels.foreach_get(ref_px)
    # ref_px is bottom-up [rh, rw, 4], sRGB float in [0,1]
    ref_rgb = ref_px.reshape((rh, rw, 4))[:, :, :3]
    bpy.data.images.remove(ref_img)

    px3 = pos_map[:, :, 0]
    py3 = pos_map[:, :, 1]
    pz3 = pos_map[:, :, 2]
    ny3 = nrm_map[:, :, 1]

    # 1. Clean white background bleed on sculpted hair tips (z > 1.52 outside front face oval)
    in_face_core = (np.abs(px3) < 0.072) & (py3 > 0.03) & (pz3 > 1.50) & (pz3 < 1.655)
    in_hair_zone = (pz3 > 1.52) & (~in_face_core)
    cmin = rgb.min(axis=2)
    cmax = rgb.max(axis=2)
    sat = cmax - cmin
    white_bleed = in_hair_zone & (cmin > 0.56) & (sat < 0.28)
    bleed_strength = np.clip((cmin - 0.54) / 0.22, 0.0, 1.0) * white_bleed.astype(np.float32)
    teal_hair = np.array([0.11, 0.55, 0.72], dtype=np.float32)
    rgb = rgb * (1.0 - bleed_strength[:, :, None]) + teal_hair[None, None, :] * bleed_strength[:, :, None]
    print(f"Cleaned white hair-tip bleed on {int(white_bleed.sum())} texels")

    # 2. Orthographically project crisp illustrated face (eyes, brows, nose, lips, cheeks)
    # Matched to true 3D proportions (~610 px/m anchored at sculpted nose tip z=1.586 <-> y_px=189):
    #   eyes (y_px=167) -> z=1.622, nose (y_px=189) -> z=1.586, lips (y_px=206) -> z=1.558, chin (y_px=225) -> z=1.527
    scale_px = 610.0
    x_px = 415.5 - px3 * scale_px
    y_px_top = 189.0 + (1.586 - pz3) * scale_px
    v_px = (rh - 1.0) - y_px_top

    # Bilinear sample ref_rgb at (x_px, v_px)
    x0 = np.clip(np.floor(x_px).astype(np.int32), 0, rw - 2)
    y0 = np.clip(np.floor(v_px).astype(np.int32), 0, rh - 2)
    fx = np.clip(x_px - x0, 0.0, 1.0)[:, :, None]
    fy = np.clip(v_px - y0, 0.0, 1.0)[:, :, None]
    c00 = ref_rgb[y0, x0]
    c10 = ref_rgb[y0, x0 + 1]
    c01 = ref_rgb[y0 + 1, x0]
    c11 = ref_rgb[y0 + 1, x0 + 1]
    proj_rgb = (
        c00 * (1.0 - fx) * (1.0 - fy)
        + c10 * fx * (1.0 - fy)
        + c01 * (1.0 - fx) * fy
        + c11 * fx * fy
    )

    # Smooth elliptical mask over the front face (eyes + brows + nose + lips + cheeks),
    # cleanly stopping below the protruding sculpted teal bangs (py3 > 0.100 & pz3 > 1.630)
    dx = px3 / 0.058
    dz = (pz3 - 1.586) / 0.064
    r2 = dx * dx + dz * dz
    oval_mask = np.clip(1.0 - np.clip((r2 - 0.55) / 0.45, 0.0, 1.0), 0.0, 1.0)
    oval_mask = oval_mask * oval_mask * (3.0 - 2.0 * oval_mask)
    front_mask = np.clip((ny3 - 0.25) / 0.35, 0.0, 1.0) * (py3 > 0.050).astype(np.float32)

    # Keep sculpted teal hair bangs purely teal (never bleed skin onto bangs or muddy bang tips onto eyes)
    is_base_hair = (rgb[:, :, 2] > rgb[:, :, 0] + 0.04) | ((pz3 > 1.634) & (py3 > 0.098))
    is_ref_hair = proj_rgb[:, :, 2] > proj_rgb[:, :, 0] + 0.05
    is_ref_bg = (proj_rgb[:, :, 0] > 0.94) & (proj_rgb[:, :, 1] > 0.94) & (proj_rgb[:, :, 2] > 0.94)

    face_alpha = (
        oval_mask
        * front_mask
        * (~is_base_hair).astype(np.float32)
        * (~is_ref_hair).astype(np.float32)
        * (~is_ref_bg).astype(np.float32)
    )
    rgb = rgb * (1.0 - face_alpha[:, :, None]) + proj_rgb * face_alpha[:, :, None]

    # Clean muddy brown-teal transition fringes on the sculpted bang tips (py3 > 0.098, pz3 > 1.632)
    bang_tip_zone = (pz3 > 1.632) & (py3 > 0.098) & (np.abs(px3) < 0.085)
    # Any non-vibrant / muddy pixel on the overhanging bangs becomes clean teal hair
    muddy_bang = bang_tip_zone & (rgb[:, :, 2] < rgb[:, :, 0] + 0.12)
    rgb[muddy_bang] = rgb[muddy_bang] * 0.25 + np.array([0.08, 0.52, 0.70], dtype=np.float32) * 0.75
    print(f"Projected crisp A-pose face onto {int((face_alpha > 0.1).sum())} texels, cleaned {int(muddy_bang.sum())} bang-tip texels")

    base_px[:, :, :3] = np.clip(rgb, 0.0, 1.0)
    base_px[:, :, 3] = 1.0
    base_img.pixels.foreach_set(base_px.ravel())
    base_img.update()
    tmp_png = os.path.join(tempfile.gettempdir(), f"final_{base_img.name}.png")
    base_img.filepath_raw = tmp_png
    base_img.file_format = "PNG"
    base_img.save()
    base_img.pack()
    print("Saved & packed final crisp face + cleaned hair 2048px texture!")


def configure_character_material(mesh_obj):
    """Ensure clean matte painterly Principled BSDF (no plastic specular)."""
    for mat in mesh_obj.data.materials:
        if mat is None or not mat.use_nodes:
            continue
        mat.use_backface_culling = False
        for node in mat.node_tree.nodes:
            if node.type == "BSDF_PRINCIPLED":
                # Disconnect any metallic/roughness texture that causes plastic glare
                for sock_name, val in [
                    ("Metallic", 0.0),
                    ("Roughness", 0.84),
                    ("Specular IOR Level", 0.18),
                ]:
                    if sock_name in node.inputs:
                        sock = node.inputs[sock_name]
                        for link in list(sock.links):
                            mat.node_tree.links.remove(link)
                        sock.default_value = val


def import_and_normalize_mesh(filepath, target_height=1.78):
    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=filepath)

    mesh_objs = [o for o in bpy.context.scene.objects if o.type == "MESH"]
    assert mesh_objs, "No mesh objects imported from GLB!"

    # Unparent all meshes keeping world transform
    bpy.ops.object.select_all(action="DESELECT")
    for o in mesh_objs:
        mw = o.matrix_world.copy()
        o.parent = None
        o.matrix_world = mw

    # Delete leftover empties
    for o in list(bpy.context.scene.objects):
        if o.type != "MESH":
            bpy.data.objects.remove(o, do_unlink=True)

    # Join meshes if multiple
    bpy.context.view_layer.objects.active = mesh_objs[0]
    for o in mesh_objs:
        o.select_set(True)
    if len(mesh_objs) > 1:
        bpy.ops.object.join()

    obj = bpy.context.view_layer.objects.active
    obj.name = "ParkourCharacterMesh"

    # Compute world bbox
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    verts = np.array([list(v.co) for v in obj.data.vertices], dtype=np.float64)
    mn = verts.min(axis=0)
    mx = verts.max(axis=0)
    h = mx[2] - mn[2]
    scale = target_height / h
    cx = 0.5 * (mn[0] + mx[0])
    cy = 0.5 * (mn[1] + mx[1])

    # Rotate 180 deg around Z so character faces +Y in Blender -> -Z in glTF/Bevy
    # Apply directly to vertex coordinates for clean identity object transform!
    for v in obj.data.vertices:
        nx = -(v.co.x - cx) * scale
        ny = -(v.co.y - cy) * scale
        nz = (v.co.z - mn[2]) * scale
        v.co = Vector((nx, ny, nz))

    obj.data.update()

    # Merge coincident UV-seam vertices cleanly in bmesh (preserves face-corner UVs!)
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    before_v = len(bm.verts)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.0004)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(obj.data)
    bm.free()
    after_v = len(obj.data.vertices)
    print(f"Normalized mesh: {before_v} -> {after_v} verts, {len(obj.data.polygons)} polys")

    # Smooth shading
    obj.data.polygons.foreach_set("use_smooth", [True] * len(obj.data.polygons))
    obj.data.update()

    enhance_character_textures()
    configure_character_material(obj)
    return obj


def measure_skeleton_joints(obj):
    """Measure exact anatomical joint coordinates from the normalized mesh vertices."""
    verts = np.array([list(v.co) for v in obj.data.vertices], dtype=np.float64)

    def centroid(mask, fallback):
        pts = verts[mask]
        if len(pts) < 5:
            return np.array(fallback, dtype=np.float64)
        return pts.mean(axis=0)

    # Pelvis & torso center Y
    pelvis_c = centroid((verts[:, 2] > 0.88) & (verts[:, 2] < 1.00) & (np.abs(verts[:, 0]) < 0.22), [0.0, 0.0, 0.94])
    waist_c = centroid((verts[:, 2] > 1.04) & (verts[:, 2] < 1.14) & (np.abs(verts[:, 0]) < 0.20), [0.0, 0.0, 1.09])
    neck_c = centroid((verts[:, 2] > 1.46) & (verts[:, 2] < 1.54) & (np.abs(verts[:, 0]) < 0.12), [0.0, -0.01, 1.50])
    head_top_z = float(verts[:, 2].max())

    # Right arm slices (+X) -> mirrored symmetrically for Left (-X)
    sh_c = centroid((verts[:, 0] > 0.15) & (verts[:, 0] < 0.22) & (verts[:, 2] > 1.30) & (verts[:, 2] < 1.46), [0.18, -0.01, 1.38])
    el_c = centroid((verts[:, 0] > 0.32) & (verts[:, 0] < 0.39) & (verts[:, 2] > 1.04) & (verts[:, 2] < 1.30), [0.35, -0.01, 1.16])
    hand_c = centroid((verts[:, 0] > 0.48) & (verts[:, 2] > 0.82) & (verts[:, 2] < 1.05), [0.51, -0.01, 0.91])

    # Right leg slices (+X) -> mirrored symmetrically for Left (-X)
    hip_c = centroid((verts[:, 0] > 0.03) & (verts[:, 0] < 0.24) & (verts[:, 2] > 0.80) & (verts[:, 2] < 0.92), [0.13, 0.01, 0.88])
    knee_c = centroid((verts[:, 0] > 0.03) & (verts[:, 0] < 0.26) & (verts[:, 2] > 0.44) & (verts[:, 2] < 0.52), [0.14, -0.01, 0.48])
    ankle_c = centroid((verts[:, 0] > 0.04) & (verts[:, 0] < 0.22) & (verts[:, 2] > 0.10) & (verts[:, 2] < 0.20), [0.14, -0.01, 0.14])

    joints = {
        "pelvis_head": Vector((0.0, float(pelvis_c[1]), 0.95)),
        "pelvis_tail": Vector((0.0, float(waist_c[1]), 1.11)),
        "neck": Vector((0.0, float(neck_c[1]), 1.49)),
        "head_top": Vector((0.0, float(neck_c[1]), head_top_z - 0.01)),
        "r_shoulder": Vector((float(sh_c[0]), float(sh_c[1]), float(sh_c[2]))),
        "r_elbow": Vector((float(el_c[0]), float(el_c[1]), float(el_c[2]))),
        "r_hand": Vector((float(hand_c[0]), float(hand_c[1]), float(hand_c[2]))),
        "r_hip": Vector((float(hip_c[0]), float(hip_c[1]), 0.90)),
        "r_knee": Vector((float(knee_c[0]), float(knee_c[1]), 0.47)),
        "r_foot": Vector((float(ankle_c[0]), float(ankle_c[1]), 0.04)),
    }

    for k, v in joints.items():
        print(f"  Joint {k:12s}: ({v.x:+.3f}, {v.y:+.3f}, {v.z:+.3f})")

    # Compute exact A-pose upper arm angle from straight down (-Z)
    uarm_vec = joints["r_elbow"] - joints["r_shoulder"]
    farm_vec = joints["r_hand"] - joints["r_elbow"]
    uarm_deg = math.degrees(math.atan2(uarm_vec.x, -uarm_vec.z))
    farm_deg = math.degrees(math.atan2(farm_vec.x, -farm_vec.z))
    print(f"  Measured A-pose angles from -Z: upper_arm={uarm_deg:.1f} deg, forearm={farm_deg:.1f} deg")
    return joints


def mirror_x(v: Vector) -> Vector:
    return Vector((-v.x, v.y, v.z))


def build_armature(joints):
    arm_data = bpy.data.armatures.new("ParkourArmature")
    arm_obj = bpy.data.objects.new("ParkourArmature", arm_data)
    bpy.context.collection.objects.link(arm_obj)
    bpy.context.view_layer.objects.active = arm_obj
    arm_obj.select_set(True)

    bpy.ops.object.mode_set(mode="EDIT")
    eb = arm_data.edit_bones

    def add_bone(name, head, tail, parent_name=None, connect=False):
        b = eb.new(name)
        b.head = head.copy()
        b.tail = tail.copy()
        b.align_roll(Vector((0.0, 1.0, 0.0)))
        if parent_name:
            b.parent = eb[parent_name]
            b.use_connect = connect
        return b

    # Exact 11 bones matching Rust BodyPart enum!
    add_bone("Pelvis", joints["pelvis_head"], joints["pelvis_tail"])
    add_bone("Torso", joints["pelvis_tail"], joints["neck"], "Pelvis", connect=True)
    add_bone("Head", joints["neck"], joints["head_top"], "Torso", connect=True)

    # Left Arm (-X)
    add_bone("LeftUpperArm", mirror_x(joints["r_shoulder"]), mirror_x(joints["r_elbow"]), "Torso", connect=False)
    add_bone("LeftForearm", mirror_x(joints["r_elbow"]), mirror_x(joints["r_hand"]), "LeftUpperArm", connect=True)

    # Right Arm (+X)
    add_bone("RightUpperArm", joints["r_shoulder"], joints["r_elbow"], "Torso", connect=False)
    add_bone("RightForearm", joints["r_elbow"], joints["r_hand"], "RightUpperArm", connect=True)

    # Left Leg (-X)
    add_bone("LeftThigh", mirror_x(joints["r_hip"]), mirror_x(joints["r_knee"]), "Pelvis", connect=False)
    add_bone("LeftShin", mirror_x(joints["r_knee"]), mirror_x(joints["r_foot"]), "LeftThigh", connect=True)

    # Right Leg (+X)
    add_bone("RightThigh", joints["r_hip"], joints["r_knee"], "Pelvis", connect=False)
    add_bone("RightShin", joints["r_knee"], joints["r_foot"], "RightThigh", connect=True)

    bpy.ops.object.mode_set(mode="OBJECT")
    return arm_obj


def point_segment_dist(p: np.ndarray, a: np.ndarray, b: np.ndarray) -> float:
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom < 1e-8:
        return float(np.linalg.norm(p - a))
    t = max(0.0, min(1.0, float(np.dot(p - a, ab) / denom)))
    proj = a + t * ab
    return float(np.linalg.norm(p - proj))


def skin_and_clean_weights(mesh_obj, arm_obj):
    bpy.ops.object.select_all(action="DESELECT")
    mesh_obj.select_set(True)
    arm_obj.select_set(True)
    bpy.context.view_layer.objects.active = arm_obj

    bpy.ops.object.parent_set(type="ARMATURE_AUTO")

    # Collect bone segments for fallback / cleanup
    bone_segs = {}
    for b in arm_obj.data.bones:
        bone_segs[b.name] = (
            np.array(b.head_local, dtype=np.float64),
            np.array(b.tail_local, dtype=np.float64),
        )

    # Ensure vertex groups exist for all bones
    vg_by_name = {vg.name: vg for vg in mesh_obj.vertex_groups}
    for bname in bone_segs:
        if bname not in vg_by_name:
            vg_by_name[bname] = mesh_obj.vertex_groups.new(name=bname)
    idx_to_name = {vg.index: vg.name for vg in mesh_obj.vertex_groups}

    unweighted = 0
    cleaned = 0

    for v in mesh_obj.data.vertices:
        co = np.array([v.co.x, v.co.y, v.co.z], dtype=np.float64)
        weights = {}
        for g in v.groups:
            if g.weight > 1e-4:
                weights[idx_to_name[g.group]] = g.weight

        # Clean up cross-limb leakage (prevents crotch tearing & hip-to-hand pulling!)
        if co[2] < 0.78:
            # Below crotch: strictly separate Left (-X) vs Right (+X) legs, and no arm weights
            for bad in ("LeftUpperArm", "LeftForearm", "RightUpperArm", "RightForearm", "Head", "Torso"):
                if bad in weights:
                    del weights[bad]
                    cleaned += 1
            if co[0] < -0.015:
                for bad in ("RightThigh", "RightShin"):
                    if bad in weights:
                        del weights[bad]
                        cleaned += 1
            elif co[0] > 0.015:
                for bad in ("LeftThigh", "LeftShin"):
                    if bad in weights:
                        del weights[bad]
                        cleaned += 1

        # Hands & outer forearms (|x| > 0.30, z > 0.78): never pull pelvis/thighs
        if abs(co[0]) > 0.30 and co[2] > 0.75:
            for bad in ("Pelvis", "LeftThigh", "RightThigh", "LeftShin", "RightShin", "Head"):
                if bad in weights:
                    del weights[bad]
                    cleaned += 1
            if co[0] > 0.30:
                for bad in ("LeftUpperArm", "LeftForearm"):
                    weights.pop(bad, None)
            elif co[0] < -0.30:
                for bad in ("RightUpperArm", "RightForearm"):
                    weights.pop(bad, None)

        # Head region (z > 1.52): never pull arms or lower body
        if co[2] > 1.52:
            for bad in ("LeftUpperArm", "RightUpperArm", "LeftForearm", "RightForearm", "Pelvis", "LeftThigh", "RightThigh"):
                if bad in weights:
                    del weights[bad]
                    cleaned += 1

        # Fallback if bone heat missed a vertex or cleanup emptied it
        if sum(weights.values()) < 1e-3:
            unweighted += 1
            dists = []
            for bname, (a, b) in bone_segs.items():
                # Respect side separation on legs/arms
                if co[2] < 0.78 and co[0] < -0.01 and bname.startswith("Right"):
                    continue
                if co[2] < 0.78 and co[0] > 0.01 and bname.startswith("Left"):
                    continue
                d = point_segment_dist(co, a, b)
                dists.append((d, bname))
            dists.sort()
            # Smooth inverse-distance weights over top 2 bones
            top = dists[:2]
            raw = [(bname, math.exp(-((d / 0.08) ** 2))) for d, bname in top]
            s = sum(w for _, w in raw) + 1e-8
            weights = {bname: w / s for bname, w in raw}

        # Keep top 4 influences and normalize
        top4 = sorted(weights.items(), key=lambda kv: kv[1], reverse=True)[:4]
        total = sum(w for _, w in top4)
        # Clear existing and write clean normalized weights
        for g in list(v.groups):
            vg_by_name[idx_to_name[g.group]].remove([v.index])
        for bname, w in top4:
            vg_by_name[bname].add([v.index], w / total, "REPLACE")

    print(f"Skinning complete: fallback_unweighted={unweighted}, cross_limb_cleaned={cleaned}")


def add_inverted_hull_outline(mesh_obj, arm_obj):
    """Create a skinned inverted-hull stylized comic ink outline mesh child."""
    outline_data = mesh_obj.data.copy()
    outline_data.name = "ParkourCharacterOutlineMesh"
    outline_obj = bpy.data.objects.new("ParkourCharacterOutline", outline_data)
    bpy.context.collection.objects.link(outline_obj)

    # Copy vertex groups & Armature parent/modifier
    for vg in mesh_obj.vertex_groups:
        nvg = outline_obj.vertex_groups.new(name=vg.name)
    for v in mesh_obj.data.vertices:
        for g in v.groups:
            outline_obj.vertex_groups[g.group].add([v.index], g.weight, "REPLACE")

    outline_obj.parent = arm_obj
    mod = outline_obj.modifiers.new(name="Armature", type="ARMATURE")
    mod.object = arm_obj

    # Push outward along vertex normals (thinner on face so eyes/mouth stay crisp)
    bm = bmesh.new()
    bm.from_mesh(outline_data)
    bm.verts.ensure_lookup_table()
    bm.normal_update()
    for v in bm.verts:
        # Thinner outline on head/hands, crisp medium outline on jacket/pants
        if v.co.z > 1.48:
            thickness = 0.0024
        elif abs(v.co.x) > 0.44:
            thickness = 0.0022
        else:
            thickness = 0.0042
        v.co += v.normal * thickness

    # Flip normals inward for inverted-hull rendering with backface culling!
    bmesh.ops.reverse_faces(bm, faces=bm.faces)
    bm.to_mesh(outline_data)
    bm.free()

    # Assign clean unlit deep ink material with backface culling enabled
    ink_mat = bpy.data.materials.new(name="ComicInkOutline")
    ink_mat.use_nodes = True
    ink_mat.use_backface_culling = True
    nodes = ink_mat.node_tree.nodes
    links = ink_mat.node_tree.links
    nodes.clear()
    out_node = nodes.new("ShaderNodeOutputMaterial")
    bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    bsdf.inputs["Base Color"].default_value = (0.025, 0.020, 0.035, 1.0)
    bsdf.inputs["Roughness"].default_value = 1.0
    if "Specular IOR Level" in bsdf.inputs:
        bsdf.inputs["Specular IOR Level"].default_value = 0.0
    links.new(bsdf.outputs["BSDF"], out_node.inputs["Surface"])

    outline_data.materials.clear()
    outline_data.materials.append(ink_mat)
    outline_data.polygons.foreach_set("use_smooth", [True] * len(outline_data.polygons))
    outline_data.update()
    return outline_obj


def export_rigged_glb(output_path):
    os.makedirs(os.path.dirname(output_path), exist_ok=True)
    bpy.ops.object.select_all(action="SELECT")
    bpy.ops.export_scene.gltf(
        filepath=output_path,
        export_format="GLB",
        export_yup=True,
        export_apply=False,
        export_skins=True,
        export_all_influences=False,
        export_materials="EXPORT",
        export_image_format="AUTO",
        export_normals=True,
        export_texcoords=True,
    )
    print(f"Exported rigged GLB to {output_path} ({os.path.getsize(output_path)} bytes)")


def render_verification_previews(arm_obj, preview_dir):
    os.makedirs(preview_dir, exist_ok=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 24
    scene.cycles.use_denoising = False
    scene.render.resolution_x = 640
    scene.render.resolution_y = 800
    scene.view_settings.view_transform = "Standard"

    # Bright sunlit studio world
    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs[0].default_value = (0.72, 0.78, 0.80, 1.0)
        bg.inputs[1].default_value = 0.9

    # Warm sunlight key + cool fill
    key_data = bpy.data.lights.new("SunKey", type="SUN")
    key_data.energy = 3.2
    key_data.color = (1.0, 0.95, 0.86)
    key_obj = bpy.data.objects.new("SunKey", key_data)
    bpy.context.collection.objects.link(key_obj)
    key_obj.rotation_euler = Euler((math.radians(50), math.radians(-15), math.radians(-150)), "XYZ")

    cam_data = bpy.data.cameras.new("PreviewCam")
    cam_obj = bpy.data.objects.new("PreviewCam", cam_data)
    bpy.context.collection.objects.link(cam_obj)
    scene.camera = cam_obj

    def look_at(cam, pos, target, lens=55.0):
        cam.data.lens = lens
        cam.location = Vector(pos)
        direction = Vector(target) - cam.location
        cam.rotation_euler = direction.to_track_quat("-Z", "Y").to_euler()

    # 1. Rest pose full-body front-3/4 (character faces +Y in Blender)
    look_at(cam_obj, (0.75, 2.75, 1.00), (0.0, 0.0, 0.90), lens=50.0)
    scene.render.filepath = os.path.join(preview_dir, "rig_rest_front.png")
    bpy.ops.render.render(write_still=True)

    # 2. Rest pose head/jacket closeup
    look_at(cam_obj, (0.28, 1.25, 1.48), (0.0, 0.0, 1.44), lens=65.0)
    scene.render.filepath = os.path.join(preview_dir, "rig_rest_closeup.png")
    bpy.ops.render.render(write_still=True)

    # 3. Dynamic parkour pose test (verify clean skinning with arms relaxed/raised, knee bent, torso twisted!)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode="POSE")
    pb = arm_obj.pose.bones
    for b in pb:
        b.rotation_mode = "XYZ"

    pb["Torso"].rotation_euler = Euler((math.radians(15), math.radians(18), math.radians(-10)), "XYZ")
    pb["Head"].rotation_euler = Euler((math.radians(-10), math.radians(-15), 0.0), "XYZ")
    pb["LeftUpperArm"].rotation_euler = Euler((math.radians(45), 0.0, math.radians(-25)), "XYZ")
    pb["LeftForearm"].rotation_euler = Euler((math.radians(55), 0.0, 0.0), "XYZ")
    pb["RightUpperArm"].rotation_euler = Euler((math.radians(-65), 0.0, math.radians(25)), "XYZ")
    pb["RightForearm"].rotation_euler = Euler((math.radians(40), 0.0, 0.0), "XYZ")
    pb["LeftThigh"].rotation_euler = Euler((math.radians(-55), 0.0, 0.0), "XYZ")
    pb["LeftShin"].rotation_euler = Euler((math.radians(70), 0.0, 0.0), "XYZ")
    pb["RightThigh"].rotation_euler = Euler((math.radians(25), 0.0, 0.0), "XYZ")
    pb["RightShin"].rotation_euler = Euler((math.radians(20), 0.0, 0.0), "XYZ")
    bpy.ops.object.mode_set(mode="OBJECT")

    look_at(cam_obj, (1.15, 2.55, 1.05), (0.0, 0.0, 0.90), lens=50.0)
    scene.render.filepath = os.path.join(preview_dir, "rig_posed_parkour.png")
    bpy.ops.render.render(write_still=True)
    print("Rendered all 3 rig verification previews!")


def main():
    args = parse_args()
    mesh_obj = import_and_normalize_mesh(args.input)
    bake_crisp_face_and_clean_hair(mesh_obj, args.apose_front)
    joints = measure_skeleton_joints(mesh_obj)
    arm_obj = build_armature(joints)
    skin_and_clean_weights(mesh_obj, arm_obj)
    outline_obj = add_inverted_hull_outline(mesh_obj, arm_obj)
    export_rigged_glb(args.output)
    if not args.skip_previews:
        # Cycles ignores EEVEE/glTF use_backface_culling, so hide outline for Cycles texture preview
        outline_obj.hide_render = True
        render_verification_previews(arm_obj, args.preview_dir)


if __name__ == "__main__":
    main()
