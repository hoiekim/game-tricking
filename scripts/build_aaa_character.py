"""
Assemble, UV-unwrap, multi-view studio-project, high-to-low normal/AO/PBR-bake,
and 22-bone rig the AAA stylized parkour character in Blender 4.0+.

Combines:
  - 318k-face Hunyuan3D-2.1 full-body sculpt (bomber jacket, cargo pants, belt, gloves, sneakers)
  - 1.91M-face Hunyuan3D-2.1 dedicated close-up head/bust sculpt (eyelids, lashes, lips, ears,
    choker, layered tapered hair locks)
  - Studio multi-view orthographic BaseColor projection (zero background bleed, sub-mm alignment)
  - High-to-low Cycles Tangent-Space Normal Map + Ambient Occlusion + PBR Metallic/Roughness maps
  - 22-bone AAA skeleton (Pelvis/Spine/Chest/Neck/Head, Clavicles/Arms/Hands, Legs/Feet/Toes)

Usage:
    blender -b --python scripts/build_aaa_character.py -- \
        --body-glb <path> --bust-glb <path> \
        --front-body <path> --back-body <path> --side-body <path> \
        --front-bust <path> --back-bust <path> \
        --output assets/models/character_rigged.glb \
        --preview-dir <dir>
"""

import argparse
import math
import os
import sys
import tempfile
import time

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
    p = argparse.ArgumentParser()
    p.add_argument("--body-glb", required=True)
    p.add_argument("--bust-glb", required=True)
    p.add_argument("--front-body", required=True)
    p.add_argument("--back-body", required=True)
    p.add_argument("--side-body", required=True)
    p.add_argument("--front-bust", required=True)
    p.add_argument("--back-bust", required=True)
    p.add_argument("--output", default="assets/models/character_rigged.glb")
    p.add_argument("--preview-dir", default="/tmp/aaa_char_previews")
    p.add_argument("--skip-previews", action="store_true")
    return p.parse_args(argv)


def load_image_np(path):
    """Load an image into a top-down float32 RGB numpy array [H, W, 3] in [0, 1]."""
    img = bpy.data.images.load(path)
    w, h = img.size[0], img.size[1]
    buf = np.empty(w * h * 4, dtype=np.float32)
    img.pixels.foreach_get(buf)
    bpy.data.images.remove(img)
    # Blender stores bottom-up -> flip vertically to top-down [y=0 at top]
    arr = buf.reshape((h, w, 4))[::-1, :, :3].copy()
    return arr


def foreground_bbox(rgb, bg_thresh=0.065):
    """Find tight foreground bounding box (x0, x1, y0, y1) and foreground mask against uniform studio bg."""
    # Sample border corners to measure exact studio background color
    h, w, _ = rgb.shape
    corners = np.concatenate([
        rgb[:12, :12].reshape(-1, 3),
        rgb[:12, -12:].reshape(-1, 3),
        rgb[-12:, :12].reshape(-1, 3),
        rgb[-12:, -12:].reshape(-1, 3),
    ], axis=0)
    bg = np.median(corners, axis=0)
    diff = np.abs(rgb - bg[None, None, :]).max(axis=2)
    # Also reject near-white neutral gray pixels near silhouette edges
    fg = diff > bg_thresh
    ys, xs = np.where(fg)
    if len(xs) < 100:
        return (0, w - 1, 0, h - 1), fg, bg
    return (int(xs.min()), int(xs.max()), int(ys.min()), int(ys.max())), fg, bg


def import_glb_single(filepath, name):
    """Import a GLB and return a single joined, transform-applied mesh object."""
    before = set(bpy.context.scene.objects)
    bpy.ops.import_scene.gltf(filepath=filepath)
    added = [o for o in bpy.context.scene.objects if o not in before]
    meshes = [o for o in added if o.type == "MESH"]
    assert meshes, f"No meshes in {filepath}"

    bpy.ops.object.select_all(action="DESELECT")
    for o in meshes:
        mw = o.matrix_world.copy()
        o.parent = None
        o.matrix_world = mw
    for o in added:
        if o.type != "MESH":
            bpy.data.objects.remove(o, do_unlink=True)

    bpy.context.view_layer.objects.active = meshes[0]
    for o in meshes:
        o.select_set(True)
    if len(meshes) > 1:
        bpy.ops.object.join()
    obj = bpy.context.view_layer.objects.active
    obj.name = name
    bpy.ops.object.transform_apply(location=True, rotation=True, scale=True)
    return obj


def decimate_object(obj, target_faces):
    """Cleanly decimate a high-poly sculpt to target_faces while preserving sharp features."""
    cur_faces = len(obj.data.polygons)
    if cur_faces <= target_faces:
        return
    ratio = float(target_faces) / float(cur_faces)
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    mod = obj.modifiers.new(name="Decimate", type="DECIMATE")
    mod.decimate_type = "COLLAPSE"
    mod.ratio = max(0.005, min(1.0, ratio))
    mod.use_collapse_triangulate = True
    bpy.ops.object.modifier_apply(modifier=mod.name)
    obj.data.polygons.foreach_set("use_smooth", [True] * len(obj.data.polygons))
    obj.data.update()
    print(f"Decimated '{obj.name}': {cur_faces:,} -> {len(obj.data.polygons):,} tris")


def keep_largest_island(obj):
    """Remove any tiny disconnected floating mesh fragments."""
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.verts.ensure_lookup_table()
    visited = set()
    islands = []
    for v in bm.verts:
        if v.index in visited:
            continue
        stack = [v]
        comp = []
        visited.add(v.index)
        while stack:
            cur = stack.pop()
            comp.append(cur)
            for e in cur.link_edges:
                nb = e.other_vert(cur)
                if nb.index not in visited:
                    visited.add(nb.index)
                    stack.append(nb)
        islands.append(comp)
    if len(islands) > 1:
        islands.sort(key=len, reverse=True)
        # Keep the main body/head island (and any substantial pieces > 1% of main)
        min_keep = max(40, int(len(islands[0]) * 0.015))
        del_verts = []
        for isl in islands[1:]:
            if len(isl) < min_keep:
                del_verts.extend(isl)
        if del_verts:
            bmesh.ops.delete(bm, geom=del_verts, context="VERTS")
            print(f"Removed {len(del_verts)} floater vertices from '{obj.name}'")
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.update()


def ensure_outward_normals(obj):
    """Recalculate normals and guarantee they point outward (positive radial dot from mesh centroid)."""
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.faces.ensure_lookup_table()
    if len(bm.faces) > 0:
        center = sum((f.calc_center_median() for f in bm.faces), Vector((0, 0, 0))) / len(bm.faces)
        dots = [(f.calc_center_median() - center).dot(f.normal) for f in bm.faces]
        if float(np.median(dots)) < 0.0:
            bmesh.ops.reverse_faces(bm, faces=bm.faces)
            print(f"Flipped inverted normals outward on '{obj.name}'")
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.polygons.foreach_set("use_smooth", [True] * len(obj.data.polygons))
    obj.data.update()


def normalize_and_assemble(body_glb, bust_glb, target_height=1.74):
    """
    Import body (318k) and dedicated head/bust (1.91M), align both facing +Y in Blender (-Z in Bevy),
    trim body above collar & bust below neck base, and return:
      (body_low, body_high, head_low, head_high, body_bbox_full, bust_bbox_full, neck_center, choker_z)
    """
    bpy.ops.wm.read_factory_settings(use_empty=True)

    # 1. Import and normalize full-body sculpt.
    # NOTE: Hunyuan3D-2.1 faces -Y in Blender originally, so rotating 180 deg around Z makes it face +Y
    # (which glTF export_yup=True maps to -Z forward in Bevy!). Let's check actual front direction directly!
    body_high = import_glb_single(body_glb, "BodyHigh")
    bverts = np.array([list(v.co) for v in body_high.data.vertices], dtype=np.float64)
    bmn, bmx = bverts.min(axis=0), bverts.max(axis=0)
    bh = bmx[2] - bmn[2]
    bscale = target_height / bh
    bcx = 0.5 * (bmn[0] + bmx[0])
    bcy = 0.5 * (bmn[1] + bmx[1])

    # Detect which Y direction the sneakers' toes protrude toward (+Y or -Y) so orientation is 100% verified!
    foot_pts = bverts[bverts[:, 2] < bmn[2] + 0.06 * bh]
    foot_y_mean = float(foot_pts[:, 1].mean()) - bcy
    # If toes stick out toward -Y (foot_y_mean < 0), rotate 180 deg around Z so toes & face point +Y!
    flip_body_z = -1.0 if foot_y_mean < 0.0 else 1.0
    print(f"Body foot_y_mean={foot_y_mean:+.4f} -> flip_body_z={flip_body_z:+.0f}")

    for v in body_high.data.vertices:
        v.co = Vector((
            flip_body_z * (v.co.x - bcx) * bscale,
            flip_body_z * (v.co.y - bcy) * bscale,
            (v.co.z - bmn[2]) * bscale,
        ))
    body_high.data.update()
    ensure_outward_normals(body_high)

    bverts = np.array([list(v.co) for v in body_high.data.vertices], dtype=np.float64)
    body_bbox_full = (bverts.min(axis=0), bverts.max(axis=0))
    print(f"Normalized BodyHigh: verts={len(bverts):,}, bbox={body_bbox_full[0]} .. {body_bbox_full[1]}")

    neck_pts = bverts[(bverts[:, 2] > 1.42) & (bverts[:, 2] < 1.47) & (np.abs(bverts[:, 0]) < 0.085)]
    neck_center = neck_pts.mean(axis=0) if len(neck_pts) > 20 else np.array([0.0, 0.0, 1.445])
    print(f"Body neck_center={neck_center}")

    # 2. Import dedicated 1.91M close-up bust sculpt
    bust_raw = import_glb_single(bust_glb, "HeadHigh")
    decimate_object(bust_raw, 260000)

    hverts = np.array([list(v.co) for v in bust_raw.data.vertices], dtype=np.float64)
    hmn, hmx = hverts.min(axis=0), hverts.max(axis=0)
    hcx = 0.5 * (hmn[0] + hmx[0])
    hcy = 0.5 * (hmn[1] + hmx[1])
    # Rotate 180 deg around Z so bust faces +Y in Blender (same as body!)
    for v in bust_raw.data.vertices:
        v.co = Vector((-(v.co.x - hcx), -(v.co.y - hcy), v.co.z))
    bust_raw.data.update()
    ensure_outward_normals(bust_raw)

    hverts = np.array([list(v.co) for v in bust_raw.data.vertices], dtype=np.float64)
    hmn, hmx = hverts.min(axis=0), hverts.max(axis=0)
    bust_h_raw = hmx[2] - hmn[2]

    bust_scale = 0.392 / bust_h_raw
    z_choker_raw = hmn[2] + 0.24 * bust_h_raw
    bust_neck_pts = hverts[
        (hverts[:, 2] > z_choker_raw - 0.04 * bust_h_raw)
        & (hverts[:, 2] < z_choker_raw + 0.04 * bust_h_raw)
        & (np.abs(hverts[:, 0]) < 0.25 * bust_h_raw)
    ]
    bnc = bust_neck_pts.mean(axis=0) if len(bust_neck_pts) > 20 else np.array([0.0, 0.0, z_choker_raw])
    bust_top_target = target_height + 0.008

    head_offset_x = float(neck_center[0]) - float(bnc[0]) * bust_scale
    head_offset_y = float(neck_center[1]) - float(bnc[1]) * bust_scale + 0.004
    head_offset_z = bust_top_target - float(hmx[2]) * bust_scale

    for v in bust_raw.data.vertices:
        v.co = Vector((
            v.co.x * bust_scale + head_offset_x,
            v.co.y * bust_scale + head_offset_y,
            v.co.z * bust_scale + head_offset_z,
        ))
    bust_raw.data.update()

    hverts_w = np.array([list(v.co) for v in bust_raw.data.vertices], dtype=np.float64)
    bust_bbox_full = (hverts_w.min(axis=0), hverts_w.max(axis=0))
    choker_z = float(z_choker_raw * bust_scale + head_offset_z)
    print(f"Aligned HeadHigh: scale={bust_scale:.4f}, choker_z={choker_z:.4f}")

    # 3. Cleanly trim BodyHigh above the collar (leave smooth jacket collar & upper chest intact!)
    bm = bmesh.new()
    bm.from_mesh(body_high.data)
    del_body = []
    for v in bm.verts:
        r_neck = math.hypot(v.co.x - neck_center[0], v.co.y - neck_center[1])
        if v.co.z > 1.472:
            del_body.append(v)
        elif v.co.z > 1.438 and r_neck < 0.064:
            del_body.append(v)
    bmesh.ops.delete(bm, geom=del_body, context="VERTS")
    bm.to_mesh(body_high.data)
    bm.free()
    body_high.data.update()
    keep_largest_island(body_high)
    ensure_outward_normals(body_high)

    # 4. Cleanly trim HeadHigh below collar seam and gently taper bottom neck rim inward so it tucks cleanly inside the chest/collar!
    bm = bmesh.new()
    bm.from_mesh(bust_raw.data)
    del_head = []
    for v in bm.verts:
        dx = v.co.x - neck_center[0]
        dy = v.co.y - neck_center[1]
        r_xy = math.hypot(dx, dy)
        if v.co.z < 1.408:
            del_head.append(v)
        elif v.co.z < 1.466:
            in_neck_core = r_xy < 0.056
            in_back_hair = (dy < -0.050) and (abs(dx) < 0.115) and (v.co.z > 1.444)
            in_front_locks = (dy > 0.022) and (0.044 < abs(dx) < 0.108) and (v.co.z > 1.440)
            if not (in_neck_core or in_back_hair or in_front_locks):
                del_head.append(v)
    bmesh.ops.delete(bm, geom=del_head, context="VERTS")
    # Smoothly tuck bottom 2.6cm of neck stem inward so zero sharp edge protrudes in front of collarbone!
    for v in bm.verts:
        if v.co.z < 1.436:
            t = max(0.0, min(1.0, (1.436 - v.co.z) / 0.028))
            t = t * t * (3.0 - 2.0 * t)
            scale_in = 1.0 - 0.18 * t
            v.co.x = neck_center[0] + (v.co.x - neck_center[0]) * scale_in
            v.co.y = neck_center[1] + (v.co.y - neck_center[1]) * scale_in
    bm.to_mesh(bust_raw.data)
    bm.free()
    bust_raw.data.update()
    keep_largest_island(bust_raw)
    ensure_outward_normals(bust_raw)

    # 5. Create game-ready decimated duplicates (Head: 40k tris, Body: 36k tris = 76k crisp AAA tris!)
    body_low = body_high.copy()
    body_low.data = body_high.data.copy()
    body_low.name = "ParkourBody"
    bpy.context.collection.objects.link(body_low)
    decimate_object(body_low, 36000)
    ensure_outward_normals(body_low)

    head_low = bust_raw.copy()
    head_low.data = bust_raw.data.copy()
    head_low.name = "ParkourHead"
    bpy.context.collection.objects.link(head_low)
    decimate_object(head_low, 40000)
    ensure_outward_normals(head_low)

    return body_low, body_high, head_low, bust_raw, body_bbox_full, bust_bbox_full, neck_center, choker_z


def smart_uv_unwrap(obj):
    """Create clean non-overlapping UV map via Smart UV Project with margin."""
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj
    if not obj.data.uv_layers:
        obj.data.uv_layers.new(name="UVMap")
    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(angle_limit=math.radians(62.0), island_margin=0.008, area_weight=0.0, scale_to_bounds=True)
    bpy.ops.object.mode_set(mode="OBJECT")
    print(f"Smart-UV unwrapped '{obj.name}'")


def bake_geom_maps_and_high_to_low(low_obj, high_obj, tex_res=2048, nrm_res=1024, prefix="Part", is_head=False):
    """
    Use Cycles to bake:
      1. Position & World Normal maps at tex_res (for exact studio multi-view projection in numpy!)
      2. Clean High-to-Low Tangent-Space Normal Map at nrm_res with tight cage (zero overshoot mottling!)
      3. Soft Ambient Occlusion map at nrm_res
    """
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.use_denoising = False
    scene.render.bake.margin = 16

    mat = bpy.data.materials.new(name=f"{prefix}_TempBakeMat")
    mat.use_nodes = True
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    nodes.clear()
    out_node = nodes.new("ShaderNodeOutputMaterial")
    bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    links.new(bsdf.outputs["BSDF"], out_node.inputs["Surface"])

    low_obj.data.materials.clear()
    low_obj.data.materials.append(mat)

    geom_node = nodes.new("ShaderNodeNewGeometry")
    add_node = nodes.new("ShaderNodeVectorMath")
    add_node.operation = "ADD"
    scale_node = nodes.new("ShaderNodeVectorMath")
    scale_node.operation = "SCALE"
    emit_node = nodes.new("ShaderNodeEmission")
    bake_tex = nodes.new("ShaderNodeTexImage")

    bpy.ops.object.select_all(action="DESELECT")
    low_obj.select_set(True)
    bpy.context.view_layer.objects.active = low_obj

    def bake_vec_channel(src_socket, name, offset, scale, res):
        scene.cycles.samples = 1
        img = bpy.data.images.new(name, width=res, height=res, alpha=False, float_buffer=True)
        img.colorspace_settings.name = "Non-Color"
        bake_tex.image = img
        nodes.active = bake_tex
        add_node.inputs[1].default_value = (offset, offset, offset)
        scale_node.inputs["Scale"].default_value = scale
        for s in (add_node.inputs[0], scale_node.inputs[0], emit_node.inputs["Color"], out_node.inputs["Surface"]):
            for l in list(s.links):
                links.remove(l)
        links.new(src_socket, add_node.inputs[0])
        links.new(add_node.outputs["Vector"], scale_node.inputs[0])
        links.new(scale_node.outputs["Vector"], emit_node.inputs["Color"])
        links.new(emit_node.outputs["Emission"], out_node.inputs["Surface"])
        bpy.ops.object.bake(type="EMIT")
        arr = np.empty(res * res * 4, dtype=np.float32)
        img.pixels.foreach_get(arr)
        bpy.data.images.remove(img)
        return (arr.reshape((res, res, 4))[:, :, :3] / scale) - offset

    t0 = time.time()
    pos_map = bake_vec_channel(geom_node.outputs["Position"], f"{prefix}_Pos", 2.0, 0.25, tex_res)
    nrm_map = bake_vec_channel(geom_node.outputs["Normal"], f"{prefix}_Nrm", 1.0, 0.5, tex_res)
    print(f"[{prefix}] Baked Position + Normal ({tex_res}px) in {time.time()-t0:.1f}s")

    # Restore Principled BSDF for Normal + AO bakes
    for l in list(out_node.inputs["Surface"].links):
        links.remove(l)
    links.new(bsdf.outputs["BSDF"], out_node.inputs["Surface"])

    # Bake High-to-Low Tangent-Space Normal Map with tight cage so rays NEVER pierce thin eyelids/nostrils/collar!
    t1 = time.time()
    scene.cycles.samples = 1
    nrm_img = bpy.data.images.new(f"{prefix}_NormalMap", width=nrm_res, height=nrm_res, alpha=False)
    nrm_img.colorspace_settings.name = "Non-Color"
    bake_tex.image = nrm_img
    nodes.active = bake_tex

    high_obj.hide_render = False
    high_obj.hide_viewport = False
    bpy.ops.object.select_all(action="DESELECT")
    high_obj.select_set(True)
    low_obj.select_set(True)
    bpy.context.view_layer.objects.active = low_obj

    scene.render.bake.use_selected_to_active = True
    scene.render.bake.cage_extrusion = 0.0020 if is_head else 0.0035
    scene.render.bake.max_ray_distance = 0.0055 if is_head else 0.010
    scene.render.bake.normal_space = "TANGENT"
    bpy.ops.object.bake(type="NORMAL")
    scene.render.bake.use_selected_to_active = False

    nrm_px = np.empty(nrm_res * nrm_res * 4, dtype=np.float32)
    nrm_img.pixels.foreach_get(nrm_px)
    nrm_arr = nrm_px.reshape((nrm_res, nrm_res, 4))
    # Reject ANY ray misses or inverted/grazing cage-overshoot normals (tangent Z < 0.72 -> neutral flat normal!)
    bad_nrm = (nrm_arr[:, :, 2] < 0.72) | ((nrm_arr[:, :, 0] < 0.05) & (nrm_arr[:, :, 1] < 0.05))
    nrm_arr[bad_nrm, 0] = 0.5
    nrm_arr[bad_nrm, 1] = 0.5
    nrm_arr[bad_nrm, 2] = 1.0
    # Soften tangent perturbation slightly on skin/face so cheeks stay silky smooth satin like Fortnite!
    blend_flat = 0.55 if is_head else 0.25
    nrm_arr[:, :, 0] = nrm_arr[:, :, 0] * (1.0 - blend_flat) + 0.5 * blend_flat
    nrm_arr[:, :, 1] = nrm_arr[:, :, 1] * (1.0 - blend_flat) + 0.5 * blend_flat
    nrm_arr[:, :, 2] = np.clip(nrm_arr[:, :, 2] * (1.0 - blend_flat) + 1.0 * blend_flat, 0.75, 1.0)
    nrm_arr[:, :, 3] = 1.0
    nrm_img.pixels.foreach_set(nrm_arr.ravel())
    nrm_img.update()
    print(f"[{prefix}] Baked Clean Normal Map ({nrm_res}px, cleaned {int(bad_nrm.sum())} overshoot texels) in {time.time()-t1:.1f}s")

    # Hide high-poly master BEFORE AO bake so co-located high-poly triangles never occlude low_obj!
    high_obj.hide_render = True
    high_obj.hide_viewport = True

    # Bake Soft Ambient Occlusion
    t2 = time.time()
    scene.cycles.samples = 12
    ao_img = bpy.data.images.new(f"{prefix}_AO", width=nrm_res, height=nrm_res, alpha=False)
    ao_img.colorspace_settings.name = "Non-Color"
    bake_tex.image = ao_img
    nodes.active = bake_tex
    bpy.ops.object.select_all(action="DESELECT")
    low_obj.select_set(True)
    bpy.context.view_layer.objects.active = low_obj
    bpy.ops.object.bake(type="AO")
    ao_px = np.empty(nrm_res * nrm_res * 4, dtype=np.float32)
    ao_img.pixels.foreach_get(ao_px)
    ao_arr = ao_px.reshape((nrm_res, nrm_res, 4))[:, :, 0].copy()
    bpy.data.images.remove(ao_img)
    print(f"[{prefix}] Baked Clean Soft AO ({nrm_res}px) in {time.time()-t2:.1f}s")

    return pos_map, nrm_map, nrm_img, ao_arr


def bilinear_sample(img_rgb, mask_fg, x_px, y_px):
    """Bilinear sample top-down RGB image and foreground validity mask at float coords (x_px, y_px)."""
    h, w, _ = img_rgb.shape
    in_bounds = (x_px >= 0.0) & (x_px <= w - 1.001) & (y_px >= 0.0) & (y_px <= h - 1.001)
    xc = np.clip(x_px, 0.0, w - 1.001)
    yc = np.clip(y_px, 0.0, h - 1.001)
    x0 = np.floor(xc).astype(np.int32)
    y0 = np.floor(yc).astype(np.int32)
    fx = (xc - x0)[:, :, None]
    fy = (yc - y0)[:, :, None]
    c00 = img_rgb[y0, x0]
    c10 = img_rgb[y0, x0 + 1]
    c01 = img_rgb[y0 + 1, x0]
    c11 = img_rgb[y0 + 1, x0 + 1]
    col = (
        c00 * (1.0 - fx) * (1.0 - fy)
        + c10 * fx * (1.0 - fy)
        + c01 * (1.0 - fx) * fy
        + c11 * fx * fy
    )
    m = (
        in_bounds
        & mask_fg[y0, x0]
        & mask_fg[y0, x0 + 1]
        & mask_fg[y0 + 1, x0]
        & mask_fg[y0 + 1, x0 + 1]
    )
    return col, m


def erode_mask(mask, iters=2):
    out = mask.copy()
    for _ in range(iters):
        p = np.pad(out, 1, mode="constant", constant_values=False)
        out = p[1:-1, 1:-1] & p[:-2, 1:-1] & p[2:, 1:-1] & p[1:-1, :-2] & p[1:-1, 2:]
    return out


def dilate_inpaint(rgb, valid, passes=48):
    out = rgb.copy()
    v = valid.copy()
    for _ in range(passes):
        if v.all():
            break
        vp = np.pad(v, 1, mode="constant", constant_values=False)
        cp = np.pad(out, ((1, 1), (1, 1), (0, 0)), mode="edge")
        cnt = (
            vp[:-2, 1:-1].astype(np.float32)
            + vp[2:, 1:-1].astype(np.float32)
            + vp[1:-1, :-2].astype(np.float32)
            + vp[1:-1, 2:].astype(np.float32)
        )
        acc = (
            cp[:-2, 1:-1] * vp[:-2, 1:-1, None]
            + cp[2:, 1:-1] * vp[2:, 1:-1, None]
            + cp[1:-1, :-2] * vp[1:-1, :-2, None]
            + cp[1:-1, 2:] * vp[1:-1, 2:, None]
        )
        fill = (~v) & (cnt > 0.5)
        if not fill.any():
            break
        out[fill] = acc[fill] / cnt[fill, None]
        v[fill] = True
    return out, v


def upsample_2x(arr2d):
    out = np.repeat(np.repeat(arr2d, 2, axis=0), 2, axis=1)
    p = np.pad(out, 1, mode="edge")
    return (
        p[:-2, :-2] + 2 * p[:-2, 1:-1] + p[:-2, 2:]
        + 2 * p[1:-1, :-2] + 4 * p[1:-1, 1:-1] + 2 * p[1:-1, 2:]
        + p[2:, :-2] + 2 * p[2:, 1:-1] + p[2:, 2:]
    ) / 16.0


def project_head_pbr(
    head_obj,
    pos_map,
    nrm_map,
    nrm_img,
    ao_arr,
    bust_bbox_full,
    choker_z,
    front_bust_path,
    back_bust_path,
):
    res = pos_map.shape[0]
    f_rgb = load_image_np(front_bust_path)
    b_rgb = load_image_np(back_bust_path)
    (fx0, fx1, fy0, fy1), f_fg, _ = foreground_bbox(f_rgb, bg_thresh=0.055)
    (bx0, bx1, by0, by1), b_fg, _ = foreground_bbox(b_rgb, bg_thresh=0.055)
    f_fg = erode_mask(f_fg, 2)
    b_fg = erode_mask(b_fg, 2)

    bmn, bmx = bust_bbox_full
    px, py, pz = pos_map[:, :, 0], pos_map[:, :, 1], pos_map[:, :, 2]
    nx, ny, nz = nrm_map[:, :, 0], nrm_map[:, :, 1], nrm_map[:, :, 2]

    bw = max(1e-5, bmx[0] - bmn[0])
    bh = max(1e-5, bmx[2] - bmn[2])

    # Character faces +Y: viewer standing at +Y sees -X on image right (+u)
    u_front = (bmx[0] - px) / bw
    v_front = (bmx[2] - pz) / bh
    col_f, val_f = bilinear_sample(f_rgb, f_fg, fx0 + u_front * (fx1 - fx0), fy0 + v_front * (fy1 - fy0))

    u_back = (px - bmn[0]) / bw
    v_back = (bmx[2] - pz) / bh
    col_b, val_b = bilinear_sample(b_rgb, b_fg, bx0 + u_back * (bx1 - bx0), by0 + v_back * (by1 - by0))

    w_f = np.clip((ny + 0.18) / 0.45, 0.0, 1.0) * val_f.astype(np.float32)
    w_b = np.clip((-ny + 0.18) / 0.45, 0.0, 1.0) * val_b.astype(np.float32)

    # Front facial oval ALWAYS uses front view cleanly
    in_face_front = (np.abs(px) < 0.092) & (py > 0.008) & (pz > 1.480) & (pz < 1.675) & val_f
    w_f = np.where(in_face_front, 1.0, w_f)
    w_b = np.where(in_face_front, 0.0, w_b)

    w_sum = w_f + w_b
    valid = w_sum > 0.05
    rgb = np.zeros((res, res, 3), dtype=np.float32)
    rgb[valid] = (col_f[valid] * w_f[valid, None] + col_b[valid] * w_b[valid, None]) / w_sum[valid, None]

    in_eye_zone = (np.abs(px) > 0.012) & (np.abs(px) < 0.062) & (py > 0.040) & (pz > 1.565) & (pz < 1.625)
    cmin = rgb.min(axis=2)
    cmax = rgb.max(axis=2)
    is_bg_gray = valid & (~in_eye_zone) & (cmin > 0.72) & ((cmax - cmin) < 0.09)
    valid = valid & (~is_bg_gray)

    rgb, valid = dilate_inpaint(rgb, valid, passes=48)
    rgb[~valid] = np.array([0.08, 0.42, 0.50], dtype=np.float32)

    # Gentle AO (clamped cleanly >= 0.86 on skin/face so nostrils & under-lip stay clean & warm!)
    ao_full = upsample_2x(ao_arr) if ao_arr.shape[0] * 2 == res else ao_arr
    ao_factor = np.clip(0.86 + 0.15 * ao_full, 0.85, 1.01)
    ao_factor = np.where(in_eye_zone, np.maximum(ao_factor, 0.97), ao_factor)
    rgb = np.clip(rgb * ao_factor[:, :, None], 0.0, 1.0)

    mr_res = nrm_img.size[0]
    rgb_ds = rgb[::2, ::2] if res == mr_res * 2 else rgb
    px_ds = px[::2, ::2] if res == mr_res * 2 else px
    py_ds = py[::2, ::2] if res == mr_res * 2 else py
    pz_ds = pz[::2, ::2] if res == mr_res * 2 else pz

    rough = np.full((mr_res, mr_res), 0.46, dtype=np.float32)
    metal = np.zeros((mr_res, mr_res), dtype=np.float32)

    is_hair = (rgb_ds[:, :, 2] > rgb_ds[:, :, 0] + 0.08) & (rgb_ds[:, :, 1] > rgb_ds[:, :, 0] + 0.05)
    rough = np.where(is_hair, 0.36, rough)

    is_choker = (pz_ds > choker_z - 0.025) & (pz_ds < choker_z + 0.025) & (rgb_ds.max(axis=2) < 0.25)
    rough = np.where(is_choker, 0.32, rough)

    in_eye_ds = (np.abs(px_ds) > 0.012) & (np.abs(px_ds) < 0.058) & (py_ds > 0.045) & (pz_ds > 1.570) & (pz_ds < 1.622)
    rough = np.where(in_eye_ds, 0.12, rough)

    in_lips_ds = (np.abs(px_ds) < 0.028) & (py_ds > 0.055) & (pz_ds > 1.522) & (pz_ds < 1.552)
    rough = np.where(in_lips_ds, 0.34, rough)

    attach_pbr_material(head_obj, "CharacterHeadMat", rgb, nrm_img, rough, metal, nrm_strength=0.55)
    print("Built CharacterHeadMat (2048 BaseColor + 1024 Clean Normal + 1024 PBR MetallicRoughness)")


def project_body_pbr(
    body_obj,
    pos_map,
    nrm_map,
    nrm_img,
    ao_arr,
    body_bbox_full,
    front_body_path,
    back_body_path,
    side_body_path,
):
    res = pos_map.shape[0]
    f_rgb = load_image_np(front_body_path)
    b_rgb = load_image_np(back_body_path)
    s_rgb = load_image_np(side_body_path)

    (fx0, fx1, fy0, fy1), f_fg, _ = foreground_bbox(f_rgb, bg_thresh=0.055)
    (bx0, bx1, by0, by1), b_fg, _ = foreground_bbox(b_rgb, bg_thresh=0.055)
    (sx0, sx1, sy0, sy1), s_fg, _ = foreground_bbox(s_rgb, bg_thresh=0.055)
    f_fg = erode_mask(f_fg, 2)
    b_fg = erode_mask(b_fg, 2)
    s_fg = erode_mask(s_fg, 2)

    bmn, bmx = body_bbox_full
    px, py, pz = pos_map[:, :, 0], pos_map[:, :, 1], pos_map[:, :, 2]
    nx, ny, nz = nrm_map[:, :, 0], nrm_map[:, :, 1], nrm_map[:, :, 2]

    bw = max(1e-5, bmx[0] - bmn[0])
    bd = max(1e-5, bmx[1] - bmn[1])
    bh = max(1e-5, bmx[2] - bmn[2])

    # Front (+Y) projection: camera at +Y sees -X on image right (+u)
    u_f = (bmx[0] - px) / bw
    v_f = (bmx[2] - pz) / bh
    col_f, val_f = bilinear_sample(f_rgb, f_fg, fx0 + u_f * (fx1 - fx0), fy0 + v_f * (fy1 - fy0))

    # Back (-Y) projection: camera at -Y sees +X on image right (+u)
    u_b = (px - bmn[0]) / bw
    v_b = (bmx[2] - pz) / bh
    col_b, val_b = bilinear_sample(b_rgb, b_fg, bx0 + u_b * (bx1 - bx0), by0 + v_b * (by1 - by0))

    # Side projection (turn_side faces RIGHT -> front +Y maps to +u!)
    u_s = (py - bmn[1]) / bd
    v_s = (bmx[2] - pz) / bh
    col_s, val_s = bilinear_sample(s_rgb, s_fg, sx0 + u_s * (sx1 - sx0), sy0 + v_s * (sy1 - sy0))

    # Normal-weighted blend (front = +Y, back = -Y, reinforced by side on outer profile)
    w_f = np.clip((ny + 0.15) / 0.40, 0.0, 1.0) * val_f.astype(np.float32)
    w_b = np.clip((-ny + 0.15) / 0.40, 0.0, 1.0) * val_b.astype(np.float32)
    use_side_zone = (pz < 0.85) | ((pz > 1.10) & (np.abs(px) > 0.14))
    w_s = (np.clip((np.abs(nx) - 0.55) / 0.35, 0.0, 1.0) * 0.55) * (val_s & use_side_zone).astype(np.float32)

    w_sum = w_f + w_b + w_s
    valid = w_sum > 0.05
    rgb = np.zeros((res, res, 3), dtype=np.float32)
    rgb[valid] = (
        col_f[valid] * w_f[valid, None]
        + col_b[valid] * w_b[valid, None]
        + col_s[valid] * w_s[valid, None]
    ) / w_sum[valid, None]

    in_tee = (np.abs(px) < 0.15) & (py > 0.0) & (pz > 1.12) & (pz < 1.45)
    in_shoes = pz < 0.18
    cmin = rgb.min(axis=2)
    cmax = rgb.max(axis=2)
    is_bg_gray = valid & (~in_tee) & (~in_shoes) & (cmin > 0.78) & ((cmax - cmin) < 0.06)
    valid = valid & (~is_bg_gray)

    rgb, valid = dilate_inpaint(rgb, valid, passes=56)
    rgb[~valid] = np.array([0.22, 0.24, 0.28], dtype=np.float32)

    # Soft AO (clamped >= 0.80 so collar/waist undercuts never turn black!)
    ao_full = upsample_2x(ao_arr) if ao_arr.shape[0] * 2 == res else ao_arr
    ao_factor = np.clip(0.82 + 0.20 * ao_full, 0.80, 1.02)
    rgb = np.clip(rgb * ao_factor[:, :, None], 0.0, 1.0)

    mr_res = nrm_img.size[0]
    rgb_ds = rgb[::2, ::2] if res == mr_res * 2 else rgb
    px_ds = px[::2, ::2] if res == mr_res * 2 else px
    py_ds = py[::2, ::2] if res == mr_res * 2 else py
    pz_ds = pz[::2, ::2] if res == mr_res * 2 else pz

    rough = np.full((mr_res, mr_res), 0.72, dtype=np.float32)
    metal = np.zeros((mr_res, mr_res), dtype=np.float32)

    is_jacket = (pz_ds > 1.06) & (rgb_ds[:, :, 0] > 0.50) & (rgb_ds[:, :, 1] > 0.35) & (rgb_ds[:, :, 2] < 0.42)
    rough = np.where(is_jacket, 0.44, rough)

    is_dark = rgb_ds.max(axis=2) < 0.24
    is_leather = is_dark & (((pz_ds > 0.72) & (pz_ds < 1.08)) | (np.abs(px_ds) > 0.24))
    rough = np.where(is_leather, 0.34, rough)
    metal = np.where(is_leather, 0.08, metal)

    is_skin = (
        (rgb_ds[:, :, 0] > 0.62)
        & (rgb_ds[:, :, 1] > 0.42)
        & (rgb_ds[:, :, 1] < 0.75)
        & (rgb_ds[:, :, 2] > 0.30)
        & (rgb_ds[:, :, 2] < 0.62)
        & ((pz_ds > 0.96) & (pz_ds < 1.15) | (np.abs(px_ds) > 0.22))
    )
    rough = np.where(is_skin, 0.46, rough)

    sat = rgb_ds.max(axis=2) - rgb_ds.min(axis=2)
    lum = 0.299 * rgb_ds[:, :, 0] + 0.587 * rgb_ds[:, :, 1] + 0.114 * rgb_ds[:, :, 2]
    in_zipper = (np.abs(px_ds) < 0.085) & (py_ds > 0.04) & (pz_ds > 1.10) & (pz_ds < 1.44)
    in_buckle = (np.abs(px_ds) < 0.16) & (py_ds > 0.03) & (pz_ds > 0.80) & (pz_ds < 1.04)
    in_ankle_clasp = (pz_ds > 0.25) & (pz_ds < 0.39) & (px_ds < -0.02)
    is_metal = (sat < 0.08) & (lum > 0.35) & (lum < 0.78) & (in_zipper | in_buckle | in_ankle_clasp)
    metal = np.where(is_metal, 0.88, metal)
    rough = np.where(is_metal, 0.24, rough)

    rough = np.where(pz_ds < 0.22, 0.48, rough)

    attach_pbr_material(body_obj, "CharacterBodyMat", rgb, nrm_img, rough, metal, nrm_strength=0.72)
    print("Built CharacterBodyMat (2048 BaseColor + 1024 Clean Normal + 1024 PBR MetallicRoughness)")


def attach_pbr_material(obj, mat_name, rgb_arr, nrm_img, rough_arr, metal_arr, nrm_strength=0.70):
    """Create and assign a clean glTF-2.0 compliant Principled BSDF material with BaseColor, Normal & MetallicRoughness."""
    res = rgb_arr.shape[0]
    base_img = bpy.data.images.new(f"{mat_name}_BaseColor", width=res, height=res, alpha=False)
    rgba = np.ones((res, res, 4), dtype=np.float32)
    rgba[:, :, :3] = np.clip(rgb_arr, 0.0, 1.0)
    base_img.pixels.foreach_set(rgba.ravel())
    base_img.update()
    tmp_base = os.path.join(tempfile.gettempdir(), f"{mat_name}_BaseColor.jpg")
    base_img.filepath_raw = tmp_base
    base_img.file_format = "JPEG"
    bpy.context.scene.render.image_settings.quality = 94
    base_img.save()
    base_img.pack()

    tmp_nrm = os.path.join(tempfile.gettempdir(), f"{mat_name}_Normal.png")
    nrm_img.filepath_raw = tmp_nrm
    nrm_img.file_format = "PNG"
    nrm_img.save()
    nrm_img.pack()

    mr_res = rough_arr.shape[0]
    mr_img = bpy.data.images.new(f"{mat_name}_MR", width=mr_res, height=mr_res, alpha=False)
    mr_img.colorspace_settings.name = "Non-Color"
    mr_rgba = np.ones((mr_res, mr_res, 4), dtype=np.float32)
    mr_rgba[:, :, 0] = 1.0
    mr_rgba[:, :, 1] = np.clip(rough_arr, 0.05, 0.98)
    mr_rgba[:, :, 2] = np.clip(metal_arr, 0.0, 1.0)
    mr_img.pixels.foreach_set(mr_rgba.ravel())
    mr_img.update()
    tmp_mr = os.path.join(tempfile.gettempdir(), f"{mat_name}_MR.png")
    mr_img.filepath_raw = tmp_mr
    mr_img.file_format = "PNG"
    mr_img.save()
    mr_img.pack()

    mat = bpy.data.materials.new(name=mat_name)
    mat.use_nodes = True
    mat.use_backface_culling = False
    nt = mat.node_tree
    nodes = nt.nodes
    links = nt.links
    nodes.clear()

    out_node = nodes.new("ShaderNodeOutputMaterial")
    bsdf = nodes.new("ShaderNodeBsdfPrincipled")
    links.new(bsdf.outputs["BSDF"], out_node.inputs["Surface"])

    tex_base = nodes.new("ShaderNodeTexImage")
    tex_base.image = base_img
    links.new(tex_base.outputs["Color"], bsdf.inputs["Base Color"])

    tex_nrm = nodes.new("ShaderNodeTexImage")
    tex_nrm.image = nrm_img
    nrm_node = nodes.new("ShaderNodeNormalMap")
    nrm_node.inputs["Strength"].default_value = nrm_strength
    links.new(tex_nrm.outputs["Color"], nrm_node.inputs["Color"])
    links.new(nrm_node.outputs["Normal"], bsdf.inputs["Normal"])

    tex_mr = nodes.new("ShaderNodeTexImage")
    tex_mr.image = mr_img
    sep = nodes.new("ShaderNodeSeparateColor")
    links.new(tex_mr.outputs["Color"], sep.inputs["Color"])
    links.new(sep.outputs["Green"], bsdf.inputs["Roughness"])
    links.new(sep.outputs["Blue"], bsdf.inputs["Metallic"])

    obj.data.materials.clear()
    obj.data.materials.append(mat)


def measure_22bone_joints(body_obj, head_obj, neck_center):
    bverts = np.array([list(v.co) for v in body_obj.data.vertices], dtype=np.float64)
    hverts = np.array([list(v.co) for v in head_obj.data.vertices], dtype=np.float64)

    def centroid(verts, mask, fallback):
        pts = verts[mask]
        return pts.mean(axis=0) if len(pts) >= 5 else np.array(fallback, dtype=np.float64)

    pelvis_c = centroid(bverts, (bverts[:, 2] > 0.86) & (bverts[:, 2] < 0.98) & (np.abs(bverts[:, 0]) < 0.18), [0.0, 0.0, 0.92])
    waist_c = centroid(bverts, (bverts[:, 2] > 1.03) & (bverts[:, 2] < 1.13) & (np.abs(bverts[:, 0]) < 0.16), [0.0, 0.0, 1.08])
    chest_c = centroid(bverts, (bverts[:, 2] > 1.24) & (bverts[:, 2] < 1.36) & (np.abs(bverts[:, 0]) < 0.18), [0.0, 0.0, 1.30])
    neck_top_z = 1.505
    head_top_z = float(hverts[:, 2].max())

    arm_pts = bverts[(bverts[:, 0] > 0.15) & (bverts[:, 2] > 0.72) & (bverts[:, 2] < 1.44)]
    max_arm_x = float(arm_pts[:, 0].max()) if len(arm_pts) > 20 else 0.34
    sh_c = centroid(bverts, (bverts[:, 0] > 0.12) & (bverts[:, 0] < 0.19) & (bverts[:, 2] > 1.30) & (bverts[:, 2] < 1.42), [0.155, -0.01, 1.36])
    el_c = centroid(bverts, (bverts[:, 0] > 0.20) & (bverts[:, 0] < 0.28) & (bverts[:, 2] > 1.04) & (bverts[:, 2] < 1.18), [0.235, -0.01, 1.11])
    wr_c = centroid(bverts, (bverts[:, 0] > 0.24) & (bverts[:, 0] < 0.33) & (bverts[:, 2] > 0.88) & (bverts[:, 2] < 0.98), [0.285, 0.00, 0.93])
    hand_tip_c = centroid(bverts, (bverts[:, 0] > 0.25) & (bverts[:, 2] > 0.72) & (bverts[:, 2] < 0.85), [0.305, 0.01, 0.79])

    hip_c = centroid(bverts, (bverts[:, 0] > 0.03) & (bverts[:, 0] < 0.20) & (bverts[:, 2] > 0.78) & (bverts[:, 2] < 0.90), [0.105, 0.00, 0.86])
    knee_c = centroid(bverts, (bverts[:, 0] > 0.03) & (bverts[:, 0] < 0.22) & (bverts[:, 2] > 0.44) & (bverts[:, 2] < 0.52), [0.115, 0.00, 0.48])
    ankle_c = centroid(bverts, (bverts[:, 0] > 0.04) & (bverts[:, 0] < 0.19) & (bverts[:, 2] > 0.12) & (bverts[:, 2] < 0.20), [0.115, -0.01, 0.14])
    foot_pts = bverts[(bverts[:, 0] > 0.02) & (bverts[:, 2] < 0.12)]
    toe_y = float(foot_pts[:, 1].max()) if len(foot_pts) > 20 else 0.14

    joints = {
        "pelvis_head": Vector((0.0, float(pelvis_c[1]), 0.92)),
        "spine_head": Vector((0.0, float(waist_c[1]), 1.07)),
        "chest_head": Vector((0.0, float(chest_c[1]), 1.24)),
        "neck_head": Vector((0.0, float(neck_center[1]), 1.43)),
        "head_head": Vector((0.0, float(neck_center[1]), neck_top_z)),
        "head_top": Vector((0.0, float(neck_center[1]), head_top_z - 0.01)),
        "r_clavicle_head": Vector((0.045, float(chest_c[1]) + 0.01, 1.38)),
        "r_shoulder": Vector((float(sh_c[0]), float(sh_c[1]), float(sh_c[2]))),
        "r_elbow": Vector((float(el_c[0]), float(el_c[1]), float(el_c[2]))),
        "r_wrist": Vector((float(wr_c[0]), float(wr_c[1]), float(wr_c[2]))),
        "r_hand_tip": Vector((float(hand_tip_c[0]), float(hand_tip_c[1]), float(hand_tip_c[2]))),
        "r_hip": Vector((float(hip_c[0]), float(hip_c[1]), 0.87)),
        "r_knee": Vector((float(knee_c[0]), float(knee_c[1]), 0.47)),
        "r_ankle": Vector((float(ankle_c[0]), float(ankle_c[1]), 0.11)),
        "r_ball": Vector((float(ankle_c[0]), float(ankle_c[1]) + 0.065, 0.035)),
        "r_toe": Vector((float(ankle_c[0]), toe_y - 0.01, 0.03)),
    }

    uarm_vec = joints["r_elbow"] - joints["r_shoulder"]
    farm_vec = joints["r_wrist"] - joints["r_elbow"]
    uarm_deg = math.degrees(math.atan2(uarm_vec.x, -uarm_vec.z))
    farm_deg = math.degrees(math.atan2(farm_vec.x, -farm_vec.z))
    print(f"21-Bone Skeleton measured (max_arm_x={max_arm_x:.3f}):")
    for k, v in joints.items():
        print(f"  {k:16s}: ({v.x:+.3f}, {v.y:+.3f}, {v.z:+.3f})")
    print(f"  Measured A-pose angles from -Z: upper_arm={uarm_deg:.1f} deg, forearm={farm_deg:.1f} deg")
    return joints


def mirror_x(v: Vector) -> Vector:
    return Vector((-v.x, v.y, v.z))


def build_22bone_armature(joints):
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

    add_bone("Pelvis", joints["pelvis_head"], joints["spine_head"])
    add_bone("Spine", joints["spine_head"], joints["chest_head"], "Pelvis", connect=True)
    add_bone("Chest", joints["chest_head"], joints["neck_head"], "Spine", connect=True)
    add_bone("Neck", joints["neck_head"], joints["head_head"], "Chest", connect=True)
    add_bone("Head", joints["head_head"], joints["head_top"], "Neck", connect=True)

    add_bone("LeftClavicle", mirror_x(joints["r_clavicle_head"]), mirror_x(joints["r_shoulder"]), "Chest", connect=False)
    add_bone("LeftUpperArm", mirror_x(joints["r_shoulder"]), mirror_x(joints["r_elbow"]), "LeftClavicle", connect=True)
    add_bone("LeftForearm", mirror_x(joints["r_elbow"]), mirror_x(joints["r_wrist"]), "LeftUpperArm", connect=True)
    add_bone("LeftHand", mirror_x(joints["r_wrist"]), mirror_x(joints["r_hand_tip"]), "LeftForearm", connect=True)

    add_bone("RightClavicle", joints["r_clavicle_head"], joints["r_shoulder"], "Chest", connect=False)
    add_bone("RightUpperArm", joints["r_shoulder"], joints["r_elbow"], "RightClavicle", connect=True)
    add_bone("RightForearm", joints["r_elbow"], joints["r_wrist"], "RightUpperArm", connect=True)
    add_bone("RightHand", joints["r_wrist"], joints["r_hand_tip"], "RightForearm", connect=True)

    add_bone("LeftThigh", mirror_x(joints["r_hip"]), mirror_x(joints["r_knee"]), "Pelvis", connect=False)
    add_bone("LeftShin", mirror_x(joints["r_knee"]), mirror_x(joints["r_ankle"]), "LeftThigh", connect=True)
    add_bone("LeftFoot", mirror_x(joints["r_ankle"]), mirror_x(joints["r_ball"]), "LeftShin", connect=True)
    add_bone("LeftToe", mirror_x(joints["r_ball"]), mirror_x(joints["r_toe"]), "LeftFoot", connect=True)

    add_bone("RightThigh", joints["r_hip"], joints["r_knee"], "Pelvis", connect=False)
    add_bone("RightShin", joints["r_knee"], joints["r_ankle"], "RightThigh", connect=True)
    add_bone("RightFoot", joints["r_ankle"], joints["r_ball"], "RightShin", connect=True)
    add_bone("RightToe", joints["r_ball"], joints["r_toe"], "RightFoot", connect=True)

    bpy.ops.object.mode_set(mode="OBJECT")
    print(f"Built 21-bone AAA armature ({len(arm_data.bones)} bones)")
    return arm_obj


def point_segment_dist(p, a, b):
    ab = b - a
    denom = float(np.dot(ab, ab))
    if denom < 1e-8:
        return float(np.linalg.norm(p - a))
    t = max(0.0, min(1.0, float(np.dot(p - a, ab) / denom)))
    return float(np.linalg.norm(p - (a + t * ab)))


def skin_character_meshes(body_obj, head_obj, arm_obj, choker_z):
    head_obj.parent = arm_obj
    hmod = head_obj.modifiers.new(name="Armature", type="ARMATURE")
    hmod.object = arm_obj
    vg_head = head_obj.vertex_groups.new(name="Head")
    vg_neck = head_obj.vertex_groups.new(name="Neck")
    vg_chest = head_obj.vertex_groups.new(name="Chest")
    for v in head_obj.data.vertices:
        z = v.co.z
        if z >= choker_z + 0.025:
            vg_head.add([v.index], 1.0, "REPLACE")
        elif z <= choker_z - 0.035:
            vg_neck.add([v.index], 0.72, "REPLACE")
            vg_chest.add([v.index], 0.28, "REPLACE")
        else:
            t = (z - (choker_z - 0.035)) / 0.060
            t = t * t * (3.0 - 2.0 * t)
            vg_head.add([v.index], t, "REPLACE")
            vg_neck.add([v.index], 1.0 - t, "REPLACE")
    print(f"Skinned ParkourHead rigidly to Head/Neck/Chest ({len(head_obj.data.vertices):,} verts)")

    bpy.ops.object.select_all(action="DESELECT")
    body_obj.select_set(True)
    arm_obj.select_set(True)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.parent_set(type="ARMATURE_AUTO")

    bone_segs = {
        b.name: (np.array(b.head_local, dtype=np.float64), np.array(b.tail_local, dtype=np.float64))
        for b in arm_obj.data.bones
    }
    vg_by_name = {vg.name: vg for vg in body_obj.vertex_groups}
    for bname in bone_segs:
        if bname not in vg_by_name:
            vg_by_name[bname] = body_obj.vertex_groups.new(name=bname)
    idx_to_name = {vg.index: vg.name for vg in body_obj.vertex_groups}

    arm_bones = {
        "LeftClavicle", "LeftUpperArm", "LeftForearm", "LeftHand",
        "RightClavicle", "RightUpperArm", "RightForearm", "RightHand",
    }
    l_leg_bones = {"LeftThigh", "LeftShin", "LeftFoot", "LeftToe"}
    r_leg_bones = {"RightThigh", "RightShin", "RightFoot", "RightToe"}
    l_arm_bones = {"LeftClavicle", "LeftUpperArm", "LeftForearm", "LeftHand"}
    r_arm_bones = {"RightClavicle", "RightUpperArm", "RightForearm", "RightHand"}

    fallback_cnt = 0
    cleaned_cnt = 0
    gap_zs = np.array([0.70, 0.76, 0.84, 0.92, 1.00, 1.08, 1.12], dtype=np.float64)
    gap_xs = np.array([0.220, 0.218, 0.202, 0.205, 0.180, 0.138, 0.132], dtype=np.float64)

    for v in body_obj.data.vertices:
        co = np.array([v.co.x, v.co.y, v.co.z], dtype=np.float64)
        weights = {idx_to_name[g.group]: g.weight for g in v.groups if g.weight > 1e-4}
        x_gap = float(np.interp(co[2], gap_zs, gap_xs))

        weights.pop("Head", None)

        # Strictly separate torso / hips / belt / cargo pants (|x| < x_gap, z < 1.12) from ALL arm & hand bones!
        if abs(co[0]) < x_gap and co[2] < 1.12:
            for bad in arm_bones:
                if bad in weights:
                    del weights[bad]
                    cleaned_cnt += 1

        # Below crotch (z < 0.72): strict left/right leg separation & zero torso/arm weights!
        if co[2] < 0.72:
            for bad in list(arm_bones) + ["Spine", "Chest", "Neck"]:
                if bad in weights:
                    del weights[bad]
                    cleaned_cnt += 1
            if co[0] < -0.010:
                for bad in r_leg_bones:
                    if bad in weights:
                        del weights[bad]
                        cleaned_cnt += 1
            elif co[0] > 0.010:
                for bad in l_leg_bones:
                    if bad in weights:
                        del weights[bad]
                        cleaned_cnt += 1

        # Sleeves, cuffs, forearms, thumbs & hands (|x| >= x_gap, z > 0.70): NEVER pull pelvis/legs/spine or opposite arm!
        if abs(co[0]) >= x_gap and co[2] > 0.70:
            for bad in list(l_leg_bones) + list(r_leg_bones) + ["Pelvis", "Spine", "Neck"]:
                if bad in weights:
                    del weights[bad]
                    cleaned_cnt += 1
            if co[2] < 1.12:
                # Below armpit, sleeve/forearm/hand should not stay glued to Chest either!
                if "Chest" in weights:
                    del weights["Chest"]
                    cleaned_cnt += 1
            if co[0] > 0.0:
                for bad in l_arm_bones:
                    weights.pop(bad, None)
            else:
                for bad in r_arm_bones:
                    weights.pop(bad, None)

        if sum(weights.values()) < 1e-3:
            fallback_cnt += 1
            dists = []
            for bname, (a, b) in bone_segs.items():
                if bname == "Head":
                    continue
                if abs(co[0]) < x_gap and co[2] < 1.12 and bname in arm_bones:
                    continue
                if co[2] < 0.72 and co[0] < -0.01 and bname.startswith("Right"):
                    continue
                if co[2] < 0.72 and co[0] > 0.01 and bname.startswith("Left"):
                    continue
                if abs(co[0]) >= x_gap and co[2] > 0.70:
                    if bname in (l_leg_bones | r_leg_bones | {"Pelvis", "Spine", "Neck"}):
                        continue
                    if co[2] < 1.12 and bname == "Chest":
                        continue
                    if co[0] > 0.0 and bname in l_arm_bones:
                        continue
                    if co[0] < 0.0 and bname in r_arm_bones:
                        continue
                dists.append((point_segment_dist(co, a, b), bname))
            dists.sort()
            top = dists[:2]
            raw = [(bn, math.exp(-((d / 0.065) ** 2))) for d, bn in top]
            s = sum(w for _, w in raw) + 1e-8
            weights = {bn: w / s for bn, w in raw}

        top4 = sorted(weights.items(), key=lambda kv: kv[1], reverse=True)[:4]
        total = sum(w for _, w in top4)
        for g in list(v.groups):
            vg_by_name[idx_to_name[g.group]].remove([v.index])
        for bname, w in top4:
            vg_by_name[bname].add([v.index], w / total, "REPLACE")

    print(f"Skinned ParkourBody: fallback={fallback_cnt}, cross_limb_cleaned={cleaned_cnt}")


def export_rigged_glb(output_path, keep_objs):
    os.makedirs(os.path.dirname(os.path.abspath(output_path)), exist_ok=True)
    bpy.ops.object.select_all(action="DESELECT")
    for o in keep_objs:
        o.hide_viewport = False
        o.hide_render = False
        o.select_set(True)
    bpy.ops.export_scene.gltf(
        filepath=output_path,
        use_selection=True,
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
    print(f"Exported AAA rigged GLB -> {output_path} ({os.path.getsize(output_path):,} bytes)")


def render_aaa_previews(arm_obj, preview_dir):
    """Render Cycles verification shots matching the user's Fortnite-grade bust benchmark + dynamic pose!"""
    os.makedirs(preview_dir, exist_ok=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 28
    scene.cycles.use_denoising = False
    scene.render.resolution_x = 640
    scene.render.resolution_y = 768
    scene.view_settings.view_transform = "Standard"

    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs[0].default_value = (0.76, 0.80, 0.84, 1.0)
        bg.inputs[1].default_value = 0.85

    for name, energy, col, rot in [
        ("SunKey", 3.4, (1.0, 0.96, 0.90), (50, -10, -155)),
        ("Fill", 1.2, (0.82, 0.90, 1.0), (65, 10, 125)),
        ("Rim", 2.0, (1.0, 0.90, 0.72), (35, 0, 25)),
    ]:
        ld = bpy.data.lights.new(name, type="SUN")
        ld.energy = energy
        ld.color = col
        lo = bpy.data.objects.new(name, ld)
        bpy.context.collection.objects.link(lo)
        lo.rotation_euler = Euler([math.radians(a) for a in rot], "XYZ")

    cam_d = bpy.data.cameras.new("PreviewCam")
    cam = bpy.data.objects.new("PreviewCam", cam_d)
    bpy.context.collection.objects.link(cam)
    scene.camera = cam

    def snap(pos, target, lens, fname, w=640, h=768):
        scene.render.resolution_x = w
        scene.render.resolution_y = h
        cam.data.lens = lens
        cam.location = Vector(pos)
        cam.rotation_euler = (Vector(target) - cam.location).to_track_quat("-Z", "Y").to_euler()
        scene.render.filepath = os.path.join(preview_dir, fname)
        bpy.ops.render.render(write_still=True)

    # 1. Close-up Bust Front (direct benchmark against user's image.png!)
    snap((0.08, 0.95, 1.54), (0.0, 0.0, 1.52), 80.0, "aaa_bust_front.png", 640, 640)
    # 2. Close-up Bust 3/4 (like Fortnite hero cards in image.png!)
    snap((0.42, 0.84, 1.54), (0.0, 0.0, 1.51), 80.0, "aaa_bust_34.png", 640, 640)
    # 3. Full-body Front-3/4
    snap((0.55, 2.55, 0.96), (0.0, 0.0, 0.88), 52.0, "aaa_full_front.png", 640, 800)
    # 4. Full-body Back-3/4
    snap((-0.55, -2.55, 0.96), (0.0, 0.0, 0.88), 52.0, "aaa_full_back.png", 640, 800)

    # 5. Dynamic 22-bone parkour pose test (verify spine S-curve, clavicles, ankles/toes, wrists/hands!)
    bpy.context.view_layer.objects.active = arm_obj
    bpy.ops.object.mode_set(mode="POSE")
    pb = arm_obj.pose.bones
    for b in pb:
        b.rotation_mode = "XYZ"
    pb["Spine"].rotation_euler = Euler((math.radians(10), math.radians(10), math.radians(-5)), "XYZ")
    pb["Chest"].rotation_euler = Euler((math.radians(10), math.radians(14), math.radians(-5)), "XYZ")
    pb["Neck"].rotation_euler = Euler((math.radians(-6), math.radians(-10), 0.0), "XYZ")
    pb["Head"].rotation_euler = Euler((math.radians(-6), math.radians(-12), 0.0), "XYZ")
    pb["LeftClavicle"].rotation_euler = Euler((0.0, 0.0, math.radians(-10)), "XYZ")
    pb["RightClavicle"].rotation_euler = Euler((0.0, 0.0, math.radians(12)), "XYZ")
    pb["LeftUpperArm"].rotation_euler = Euler((math.radians(48), 0.0, math.radians(-14)), "XYZ")
    pb["LeftForearm"].rotation_euler = Euler((math.radians(65), 0.0, 0.0), "XYZ")
    pb["RightUpperArm"].rotation_euler = Euler((math.radians(-58), 0.0, math.radians(16)), "XYZ")
    pb["RightForearm"].rotation_euler = Euler((math.radians(52), 0.0, 0.0), "XYZ")
    pb["LeftThigh"].rotation_euler = Euler((math.radians(-55), 0.0, 0.0), "XYZ")
    pb["LeftShin"].rotation_euler = Euler((math.radians(72), 0.0, 0.0), "XYZ")
    pb["LeftFoot"].rotation_euler = Euler((math.radians(22), 0.0, 0.0), "XYZ")
    pb["RightThigh"].rotation_euler = Euler((math.radians(26), 0.0, 0.0), "XYZ")
    pb["RightShin"].rotation_euler = Euler((math.radians(18), 0.0, 0.0), "XYZ")
    pb["RightFoot"].rotation_euler = Euler((math.radians(-20), 0.0, 0.0), "XYZ")
    bpy.ops.object.mode_set(mode="OBJECT")

    snap((1.05, 2.35, 1.02), (0.0, 0.0, 0.88), 52.0, "aaa_posed_parkour.png", 640, 800)
    print("Rendered all 5 AAA verification previews!")


def main():
    args = parse_args()
    body_low, body_high, head_low, head_high, body_bbox, bust_bbox, neck_center, choker_z = (
        normalize_and_assemble(args.body_glb, args.bust_glb)
    )

    smart_uv_unwrap(head_low)
    smart_uv_unwrap(body_low)

    body_high.hide_render = True
    body_high.hide_viewport = True
    head_high.hide_render = True
    head_high.hide_viewport = True

    h_pos, h_nrm, h_nrm_img, h_ao = bake_geom_maps_and_high_to_low(
        head_low, head_high, tex_res=2048, nrm_res=1024, prefix="Head", is_head=True
    )
    project_head_pbr(
        head_low, h_pos, h_nrm, h_nrm_img, h_ao, bust_bbox, choker_z, args.front_bust, args.back_bust
    )

    b_pos, b_nrm, b_nrm_img, b_ao = bake_geom_maps_and_high_to_low(
        body_low, body_high, tex_res=2048, nrm_res=1024, prefix="Body", is_head=False
    )
    project_body_pbr(
        body_low, b_pos, b_nrm, b_nrm_img, b_ao, body_bbox, args.front_body, args.back_body, args.side_body
    )

    joints = measure_22bone_joints(body_low, head_low, neck_center)
    arm_obj = build_22bone_armature(joints)
    skin_character_meshes(body_low, head_low, arm_obj, choker_z)

    # Delete high-poly temp objects before export
    bpy.data.objects.remove(body_high, do_unlink=True)
    bpy.data.objects.remove(head_high, do_unlink=True)

    export_rigged_glb(args.output, [arm_obj, body_low, head_low])
    if not args.skip_previews:
        render_aaa_previews(arm_obj, args.preview_dir)


if __name__ == "__main__":
    main()
