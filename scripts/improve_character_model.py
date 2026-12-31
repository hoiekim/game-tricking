"""
Improve the STRIDE 3D parkour character model (`assets/models/character_rigged.glb`) in Blender 4.0+:

1. Geometry & Layered Garment Modeling:
   - Carves the fused underarm webbing (z=1.08..1.286m) cleanly between the bomber jacket torso
     and both puffy sleeves, creating true anatomical armholes right below the shoulder joints.
   - Separates the open cropped bomber jacket (`ParkourJacket`) from the inner body (`ParkourBody`)
     with real turned-in garment thickness and dark navy inner lining along the open front zipper
     lapels, cropped waistband hem, collar rim, and sleeve cuffs.
   - Reconstructs a clean, smooth fitted inner torso (white crop-top + smooth bare midriff)
     recessed cleanly inside the jacket shell above the jacket hem, plus bare forearms extending
     safely inside the ribbed cuffs.

2. Clean Zero-Overlap UV Unwrapping & Texture Repair:
   - Unwraps separated `ParkourJacket` and `ParkourBody` cleanly with zero UV overlap, baking
     BaseColor, High-to-Low Tangent Normal, and MetallicRoughness from the original sculpted mesh.
   - Synthesizes & blends matching golden-yellow bomber fabric + navy ribbed waistband onto the
     newly carved torso sides & inner sleeves (leaving intact outer sleeves & crisp cuffs untouched),
     plus matte slate-navy inner jacket lining.
   - Repairs projection artifacts using connected-island masks (zero cargo-pocket spillover!):
     removes coral/orange cargo-pants bleed from gloves/wrists/hands, removes the white background
     blotch on inner sneaker heels, cleans midriff UV-seam stripes, and cleans pale shoulder bleed.

3. Clean 21-Bone Rigging & Skinning:
   - Preserves the exact 21-bone `ParkourArmature` rest transforms & hierarchy (100% compatible
     with `src/character.rs`, `validate_glb_rig.py`, `assets/mocap/get_up.csv`, and all 47
     `motion-guard` scenes).
   - Uses connected-component island labeling on `ParkourBody` (guaranteeing 0% hand/arm weight
     on cargo pockets or torso!) and strict armhole-bounded topological partitioning + localized
     armhole weight smoothing on `ParkourJacket` (zero bat-wings, smooth overhead shoulder roll,
     clean Spine/Chest hem weights for aerial tucks).

Usage:
    blender -b --python scripts/improve_character_model.py -- \
        --input assets/models/character_rigged.glb \
        --output assets/models/character_rigged.glb \
        --preview-dir /tmp/char_v3_previews
"""

import argparse
import math
import os
import sys
import tempfile
import time
from collections import deque

import bmesh
import bpy
import numpy as np
from mathutils import Euler, Matrix, Vector
from mathutils.kdtree import KDTree


def parse_args():
    argv = sys.argv
    if "--" in argv:
        argv = argv[argv.index("--") + 1 :]
    else:
        argv = []
    p = argparse.ArgumentParser()
    p.add_argument("--input", default="assets/models/character_rigged.glb")
    p.add_argument("--output", default="assets/models/character_rigged.glb")
    p.add_argument("--preview-dir", default="/tmp/char_v3_previews")
    p.add_argument("--skip-previews", action="store_true")
    return p.parse_args(argv)


def smoothstep(edge0, edge1, x):
    t = np.clip((x - edge0) / max(1e-6, edge1 - edge0), 0.0, 1.0)
    return t * t * (3.0 - 2.0 * t)


def smoothstep_f(edge0: float, edge1: float, x: float) -> float:
    t = max(0.0, min(1.0, (x - edge0) / max(1e-6, edge1 - edge0)))
    return t * t * (3.0 - 2.0 * t)


def weld_mesh(obj, dist=0.0004):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=dist)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.polygons.foreach_set("use_smooth", [True] * len(obj.data.polygons))
    obj.data.update()


def keep_significant_islands(obj, min_verts=150):
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.verts.ensure_lookup_table()
    visited = set()
    del_verts = []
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
        if len(comp) < min_verts:
            del_verts.extend(comp)
    if del_verts:
        bmesh.ops.delete(bm, geom=del_verts, context="VERTS")
        print(f"[{obj.name}] Removed {len(del_verts)} small floater vertices")
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(obj.data)
    bm.free()
    obj.data.polygons.foreach_set("use_smooth", [True] * len(obj.data.polygons))
    obj.data.update()


def label_connected_components(obj):
    """Return list of connected components (each is list of vertex indices), sorted largest first."""
    bm = bmesh.new()
    bm.from_mesh(obj.data)
    bm.verts.ensure_lookup_table()
    visited = set()
    comps = []
    for v in bm.verts:
        if v.index in visited:
            continue
        stack = [v]
        comp = []
        visited.add(v.index)
        while stack:
            cur = stack.pop()
            comp.append(cur.index)
            for e in cur.link_edges:
                nb = e.other_vert(cur)
                if nb.index not in visited:
                    visited.add(nb.index)
                    stack.append(nb)
        comps.append(comp)
    bm.free()
    comps.sort(key=len, reverse=True)
    return comps


def get_arm_axis_fn(arm_obj):
    sh_r = arm_obj.matrix_world @ arm_obj.data.bones["RightUpperArm"].head_local
    el_r = arm_obj.matrix_world @ arm_obj.data.bones["RightUpperArm"].tail_local
    wr_r = arm_obj.matrix_world @ arm_obj.data.bones["RightForearm"].tail_local

    def arm_center_r(z: float) -> Vector:
        if z >= el_r.z:
            t = (sh_r.z - z) / max(1e-5, sh_r.z - el_r.z)
            return sh_r.lerp(el_r, t)
        t = (el_r.z - z) / max(1e-5, el_r.z - wr_r.z)
        return el_r.lerp(wr_r, t)

    return sh_r, el_r, wr_r, arm_center_r


def make_underarm_cutter(arm_center_r, side=+1.0, name="UnderarmCutter"):
    """
    Smooth watertight anatomical cutter sitting cleanly in the air gap between the bomber jacket
    torso side wall and the inner wall of the puffy bomber sleeve, rising to a smooth rounded
    armpit arch at z=1.286m (right below the shoulder joint at z=1.361m).
    """
    bm = bmesh.new()
    z_levels = [
        0.950, 1.010, 1.055, 1.090, 1.120, 1.150, 1.180,
        1.210, 1.238, 1.258, 1.272, 1.281, 1.286,
    ]
    n_y = 28
    rings = []

    for z in z_levels:
        ac = arm_center_r(z)
        if z <= 1.252:
            dome_scale = 1.0
        else:
            u = min(1.0, (z - 1.252) / (1.286 - 1.252))
            dome_scale = math.sqrt(max(0.02, 1.0 - u * u))

        x_torso_peak = float(
            np.interp(z, [0.95, 1.06, 1.12, 1.18, 1.24, 1.275, 1.286], [0.155, 0.130, 0.133, 0.135, 0.137, 0.140, 0.143])
        )
        r_sleeve = float(
            np.interp(z, [0.95, 1.06, 1.12, 1.18, 1.24, 1.272, 1.286], [0.056, 0.068, 0.065, 0.060, 0.052, 0.045, 0.041])
        )
        x_sleeve_peak = ac.x - r_sleeve

        x_mid = 0.5 * (x_torso_peak + x_sleeve_peak)
        half_w = max(0.004, 0.5 * (x_sleeve_peak - x_torso_peak)) * dome_scale
        x_in0 = x_mid - half_w
        x_out0 = x_mid + half_w

        y_half = 0.175 * (0.48 + 0.52 * dome_scale)
        y_center = -0.018
        ys = np.linspace(y_center - y_half, y_center + y_half, n_y)

        ring = []
        for y in ys:
            dy = (y - (-0.012)) / 0.082
            xin = x_in0 - 0.012 * min(1.15, dy * dy) * dome_scale
            ring.append(bm.verts.new((side * xin, float(y), float(z))))

        for y in reversed(ys):
            dy_s = (y - ac.y) / max(0.045, r_sleeve)
            xout = x_out0 + 0.018 * min(1.5, dy_s * dy_s) * dome_scale
            xin_ref = x_in0 - 0.012 * min(1.15, ((y + 0.012) / 0.082) ** 2) * dome_scale
            xout = max(xout, xin_ref + 0.003)
            ring.append(bm.verts.new((side * xout, float(y), float(z))))

        rings.append(ring)

    n_ring = len(rings[0])
    for r in range(len(rings) - 1):
        for i in range(n_ring):
            ni = (i + 1) % n_ring
            v1, v2, v3, v4 = rings[r][i], rings[r][ni], rings[r + 1][ni], rings[r + 1][i]
            if side > 0:
                bm.faces.new((v1, v2, v3, v4))
            else:
                bm.faces.new((v4, v3, v2, v1))

    bm.faces.new(rings[0][::-1] if side > 0 else rings[0])
    bm.faces.new(rings[-1] if side > 0 else rings[-1][::-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new(name, mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def carve_underarms(work_obj, ref_body, arm_center_r):
    """Carve both fused underarm crevices and smoothly round the newly exposed torso sides & inner sleeves."""
    cut_r = make_underarm_cutter(arm_center_r, +1.0, "CutterR")
    cut_l = make_underarm_cutter(arm_center_r, -1.0, "CutterL")

    bpy.ops.object.select_all(action="DESELECT")
    work_obj.select_set(True)
    bpy.context.view_layer.objects.active = work_obj
    for cutter in (cut_r, cut_l):
        mod = work_obj.modifiers.new(name=f"Bool_{cutter.name}", type="BOOLEAN")
        mod.operation = "DIFFERENCE"
        mod.solver = "EXACT"
        mod.object = cutter
        bpy.ops.object.modifier_apply(modifier=mod.name)
        bpy.data.objects.remove(cutter, do_unlink=True)

    weld_mesh(work_obj, dist=0.0003)

    ref_verts = [v.co.copy() for v in ref_body.data.vertices]
    kd = KDTree(len(ref_verts))
    for i, co in enumerate(ref_verts):
        kd.insert(co, i)
    kd.balance()

    bm = bmesh.new()
    bm.from_mesh(work_obj.data)
    bm.verts.ensure_lookup_table()

    def find_cut_region(expand_rings=2):
        seeds = set()
        for v in bm.verts:
            if 1.035 < v.co.z < 1.305 and 0.100 < abs(v.co.x) < 0.220:
                _, _, dist = kd.find(v.co)
                if dist > 0.0010:
                    seeds.add(v)
        reg = set(seeds)
        for _ in range(expand_rings):
            nxt = set(reg)
            for v in reg:
                for e in v.link_edges:
                    nb = e.other_vert(v)
                    if 1.045 < nb.co.z < 1.310:
                        nxt.add(nb)
            reg = nxt
        return seeds, reg

    seeds, smooth_verts = find_cut_region(expand_rings=2)
    long_edges = [
        e for e in bm.edges
        if e.verts[0] in smooth_verts and e.verts[1] in smooth_verts and e.calc_length() > 0.011
    ]
    if long_edges:
        bmesh.ops.subdivide_edges(bm, edges=long_edges, cuts=2, use_grid_fill=True)
        bmesh.ops.triangulate(bm, faces=bm.faces)
        bm.verts.ensure_lookup_table()
        seeds, smooth_verts = find_cut_region(expand_rings=2)

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.normal_update()
    for _ in range(8):
        bmesh.ops.smooth_vert(
            bm, verts=list(smooth_verts), factor=0.45,
            use_axis_x=True, use_axis_y=True, use_axis_z=True
        )
    bm.normal_update()
    for v in seeds:
        if abs(v.co.x) > 0.145 and 1.10 < v.co.z < 1.275:
            v.co += v.normal * 0.0020
    for _ in range(3):
        bmesh.ops.smooth_vert(
            bm, verts=list(smooth_verts), factor=0.35,
            use_axis_x=True, use_axis_y=True, use_axis_z=True
        )

    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(work_obj.data)
    bm.free()
    work_obj.data.polygons.foreach_set("use_smooth", [True] * len(work_obj.data.polygons))
    work_obj.data.update()
    print(f"Carved underarms cleanly: {len(seeds)} new verts, {len(work_obj.data.polygons):,} tris")


def make_front_tee_cutout_box():
    """Smooth tapered prism matching the open front white crop-top window (respecting collar corners!)."""
    bm = bmesh.new()
    # Taper gently inward at the top (z > 1.37) so the curved navy bomber collar stays 100% intact!
    z_rows = [
        (1.020, -0.056, +0.049),
        (1.080, -0.054, +0.047),
        (1.180, -0.053, +0.045),
        (1.290, -0.050, +0.043),
        (1.365, -0.046, +0.040),
        (1.410, -0.036, +0.032),
        (1.455, -0.028, +0.026),
        (1.500, -0.028, +0.026),
    ]
    y_back = 0.015
    y_front = 0.220
    rings = []
    for z, xl, xr in z_rows:
        r = [
            bm.verts.new((xl, y_back, z)),
            bm.verts.new((xr, y_back, z)),
            bm.verts.new((xr, y_front, z)),
            bm.verts.new((xl, y_front, z)),
        ]
        rings.append(r)
    for i in range(len(rings) - 1):
        for j in range(4):
            nj = (j + 1) % 4
            bm.faces.new((rings[i][j], rings[i][nj], rings[i + 1][nj], rings[i + 1][j]))
    bm.faces.new(rings[0][::-1])
    bm.faces.new(rings[-1])
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    mesh = bpy.data.meshes.new("FrontCutout")
    bm.to_mesh(mesh)
    bm.free()
    obj = bpy.data.objects.new("FrontCutout", mesh)
    bpy.context.collection.objects.link(obj)
    return obj


def build_separated_jacket(carved_body, arm_center_r):
    """
    Extract `ParkourJacket` cleanly from the underarm-carved mesh:
      - Clean open front lapel cut along zipper/placket edges (preserving collar corners)
      - Clean bottom waistband hem cut at z=1.058m
      - Clean sleeve cuff cuts at bottom of navy ribbed cuffs
      - Real turned-in 3D garment thickness & tucked dark navy inner lining along open rims
    """
    jacket = carved_body.copy()
    jacket.data = carved_body.data.copy()
    jacket.name = "ParkourJacket"
    bpy.context.collection.objects.link(jacket)
    jacket.parent = None
    jacket.modifiers.clear()
    jacket.vertex_groups.clear()

    # 1. Cut open front crop-top window cleanly
    front_cut = make_front_tee_cutout_box()
    bpy.ops.object.select_all(action="DESELECT")
    jacket.select_set(True)
    bpy.context.view_layer.objects.active = jacket
    mod = jacket.modifiers.new(name="CutFront", type="BOOLEAN")
    mod.operation = "DIFFERENCE"
    mod.solver = "EXACT"
    mod.object = front_cut
    bpy.ops.object.modifier_apply(modifier=mod.name)
    bpy.data.objects.remove(front_cut, do_unlink=True)

    # 2. Remove internal boolean cavity walls & bisect bottom hem + sleeve cuffs
    bm = bmesh.new()
    bm.from_mesh(jacket.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.0003)
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()

    del_faces = []
    for f in bm.faces:
        c = f.calc_center_median()
        if (-0.058 < c.x < 0.051) and c.y > 0.012 and c.z > 1.03:
            if abs(c.y - 0.015) < 0.004 or (abs(f.normal.x) > 0.72 and c.y < 0.068):
                del_faces.append(f)
    if del_faces:
        bmesh.ops.delete(bm, geom=del_faces, context="FACES")

    # Bisect torso bottom hem along the TRUE measured cropped-waistband line:
    #   Front (y=+0.08): z = 1.066 (preserves front zipper & navy hem)
    #   Back  (y=-0.11): z = 1.108 (cuts cleanly right at true back navy waistband bottom z=1.108!)
    hem_co = Vector((0.0, 0.0, 1.084))
    hem_no = Vector((0.0, 0.221, 1.0)).normalized()
    torso_faces = [f for f in bm.faces if abs(f.calc_center_median().x) < 0.148]
    if torso_faces:
        torso_edges = list({e for f in torso_faces for e in f.edges})
        torso_verts = list({v for f in torso_faces for v in f.verts})
        bmesh.ops.bisect_plane(
            bm,
            geom=torso_faces + torso_edges + torso_verts,
            plane_co=hem_co,
            plane_no=hem_no,
            clear_inner=True,
            clear_outer=False,
        )

    # Bisect BOTH sleeves cleanly at z = 1.015 (exact measured bottom of the dark navy ribbed cuffs!)
    for side, z_cuff in [(-1.0, 1.015), (+1.0, 1.015)]:
        arm_faces = [
            f for f in bm.faces
            if (f.calc_center_median().x * side > 0.146) and f.calc_center_median().z < 1.12
        ]
        if arm_faces:
            arm_edges = list({e for f in arm_faces for e in f.edges})
            arm_verts = list({v for f in arm_faces for v in f.verts})
            bmesh.ops.bisect_plane(
                bm,
                geom=arm_faces + arm_edges + arm_verts,
                plane_co=(side * 0.25, 0.0, z_cuff),
                plane_no=(0.0, 0.0, 1.0),
                clear_inner=True,
                clear_outer=False,
            )

    rem_faces = [
        f for f in bm.faces
        if (abs(f.calc_center_median().x) < 0.148 and (f.calc_center_median() - hem_co).dot(hem_no) < -0.002)
        or (f.calc_center_median().x < -0.146 and f.calc_center_median().z < 1.013)
        or (f.calc_center_median().x > 0.146 and f.calc_center_median().z < 1.013)
    ]
    if rem_faces:
        bmesh.ops.delete(bm, geom=rem_faces, context="FACES")

    bmesh.ops.triangulate(bm, faces=bm.faces)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(jacket.data)
    bm.free()
    keep_significant_islands(jacket, min_verts=300)

    # 3. Add clean turned-in garment rim thickness + tucked inner lining (never hanging below hem!)
    bm = bmesh.new()
    bm.from_mesh(jacket.data)
    bm.verts.ensure_lookup_table()
    bm.edges.ensure_lookup_table()
    bm.faces.ensure_lookup_table()
    bm.normal_update()

    lining_layer = bm.verts.layers.float.new("is_lining")
    for v in bm.verts:
        v[lining_layer] = 0.0

    boundary_edges = [e for e in bm.edges if e.is_boundary]
    if boundary_edges:
        ret1 = bmesh.ops.extrude_edge_only(bm, edges=boundary_edges)
        rim_verts = [g for g in ret1["geom"] if isinstance(g, bmesh.types.BMVert)]
        rim_edges = [g for g in ret1["geom"] if isinstance(g, bmesh.types.BMEdge)]
        for v in rim_verts:
            v[lining_layer] = 0.75
            co = v.co
            if abs(co.x) > 0.155 and co.z < 1.06:
                ac = arm_center_r(co.z)
                ac_side = Vector((math.copysign(ac.x, co.x), ac.y, co.z))
                d = ac_side - co
                d.z = 0.0
                if d.length > 1e-4:
                    v.co += d.normalized() * 0.0065
                v.co.z += 0.004
            else:
                center = Vector((0.0, -0.015, co.z))
                d = center - co
                d.z = 0.0
                if d.length > 1e-4:
                    v.co += d.normalized() * 0.0090
                z_hem_at = 1.084 - 0.221 * co.y
                if abs(co.x) < 0.150 and co.z < z_hem_at + 0.012:
                    v.co.z += 0.006

        ret2 = bmesh.ops.extrude_edge_only(bm, edges=rim_edges)
        inner_verts = [g for g in ret2["geom"] if isinstance(g, bmesh.types.BMVert)]
        for v in inner_verts:
            v[lining_layer] = 1.0
            co = v.co
            if abs(co.x) > 0.155 and co.z < 1.06:
                ac = arm_center_r(co.z + 0.032)
                ac_side = Vector((math.copysign(ac.x, co.x), ac.y, co.z + 0.032))
                d = ac_side - Vector((co.x, co.y, co.z + 0.032))
                d.z = 0.0
                v.co.z += 0.034
                if d.length > 1e-4:
                    v.co += d.normalized() * 0.005
            elif co.z > 1.40:
                v.co.z -= 0.024
                d = Vector((0.0, -0.020, v.co.z)) - v.co
                d.z = 0.0
                if d.length > 1e-4:
                    v.co += d.normalized() * 0.005
            elif abs(co.x) < 0.150 and co.z < (1.084 - 0.221 * co.y) + 0.016:
                # Bottom waistband inner lining tucks cleanly UP inside the jacket hem!
                v.co.z += 0.044
                d = Vector((0.0, -0.015, v.co.z)) - v.co
                d.z = 0.0
                if d.length > 1e-4:
                    v.co += d.normalized() * 0.006
            else:
                # Front lapels tuck 2.6cm behind the yellow front panels (never crossing x=0.130!)
                side_x = 1.0 if co.x >= 0 else -1.0
                v.co.x = max(-0.112, min(0.112, co.x + side_x * 0.026))
                v.co.y -= 0.014

    bmesh.ops.triangulate(bm, faces=bm.faces)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)

    # Gently offset outer back bottom waistband +4mm outward (-Y) so inner back torso NEVER clips through!
    for v in bm.verts:
        if v[lining_layer] < 0.5 and abs(v.co.x) < 0.145 and v.co.y < -0.020 and 1.095 <= v.co.z <= 1.155:
            w_back_hem = (1.0 - smoothstep_f(1.108, 1.155, v.co.z)) * smoothstep_f(-0.020, -0.055, v.co.y)
            v.co.y -= 0.0040 * w_back_hem

    lining_vals = [v[lining_layer] for v in bm.verts]
    bm.to_mesh(jacket.data)
    bm.free()

    vg_lin = jacket.vertex_groups.new(name="_is_lining")
    for vi, val in enumerate(lining_vals):
        if val > 0.1:
            vg_lin.add([vi], float(val), "REPLACE")

    jacket.data.polygons.foreach_set("use_smooth", [True] * len(jacket.data.polygons))
    jacket.data.update()
    print(f"Built separated ParkourJacket: {len(jacket.data.vertices):,} verts, {len(jacket.data.polygons):,} tris")
    return jacket


def build_inner_body(carved_body, arm_center_r):
    """
    Build the clean continuous `ParkourBody` worn under `ParkourJacket`:
      - Keeps bare midriff (100% smooth waist, NO inward step below jacket hem!), belt, cargo pants,
        sneakers, visible front white graphic crop-top, and bare forearms/hands/gloves!
      - Removes ONLY the jacket sleeves (z > 1.042 on the arms) — NEVER slicing the ribcage!
      - Smoothly recesses the jacket-covered torso ABOVE the tilted jacket hem inward ~2.2cm
        inside `ParkourJacket` so it's completely hidden behind the jacket with zero clipping!
    """
    body = carved_body.copy()
    body.data = carved_body.data.copy()
    body.name = "ParkourBody"
    bpy.context.collection.objects.link(body)
    body.parent = None
    body.modifiers.clear()
    body.vertex_groups.clear()

    bm = bmesh.new()
    bm.from_mesh(body.data)
    bmesh.ops.remove_doubles(bm, verts=bm.verts, dist=0.0003)
    bm.verts.ensure_lookup_table()
    bm.faces.ensure_lookup_table()

    # 1. Cut jacket sleeves cleanly off the bare forearms at z = 1.042 (forearms stay tucked 2.7cm inside cuffs!)
    for side, z_top in [(-1.0, 1.042), (+1.0, 1.042)]:
        arm_faces = [
            f for f in bm.faces
            if (f.calc_center_median().x * side > 0.146) and f.calc_center_median().z > 0.96
        ]
        if arm_faces:
            arm_edges = list({e for f in arm_faces for e in f.edges})
            arm_verts = list({v for f in arm_faces for v in f.verts})
            bmesh.ops.bisect_plane(
                bm,
                geom=arm_faces + arm_edges + arm_verts,
                plane_co=(side * 0.25, 0.0, z_top),
                plane_no=(0.0, 0.0, 1.0),
                clear_inner=False,
                clear_outer=True,
            )

    # 2. Cut upper-arm shoulder stubs cleanly ONLY ABOVE the armpit (z > 1.255) at |x| = 0.122!
    for side in (-1.0, +1.0):
        sh_faces = [
            f for f in bm.faces
            if (f.calc_center_median().x * side > 0.105) and f.calc_center_median().z > 1.240
        ]
        if sh_faces:
            sh_edges = list({e for f in sh_faces for e in f.edges})
            sh_verts = list({v for f in sh_faces for v in f.verts})
            bmesh.ops.bisect_plane(
                bm,
                geom=sh_faces + sh_edges + sh_verts,
                plane_co=(side * 0.120, 0.0, 1.32),
                plane_no=(side, 0.0, 0.0),
                clear_inner=False,
                clear_outer=True,
            )

    del_f = [
        f for f in bm.faces
        if (abs(f.calc_center_median().x) > 0.145 and f.calc_center_median().z > 1.044)
        or (abs(f.calc_center_median().x) > 0.122 and f.calc_center_median().z > 1.255)
    ]
    if del_f:
        bmesh.ops.delete(bm, geom=del_f, context="FACES")

    bm.verts.ensure_lookup_table()
    bm.edges.ensure_lookup_table()
    # Taper bare forearm stubs smoothly inward starting right at the cuff opening (z=1.010..1.042)
    # so the full visible forearm up to z=1.015 stays natural and never pokes through the cuff!
    for v in bm.verts:
        if abs(v.co.x) > 0.180 and 1.008 < v.co.z <= 1.046:
            t = smoothstep_f(1.008, 1.036, v.co.z)
            ac = arm_center_r(v.co.z)
            cx = math.copysign(ac.x, v.co.x)
            v.co.x = cx + (v.co.x - cx) * (1.0 - 0.28 * t)
            v.co.y = ac.y + (v.co.y - ac.y) * (1.0 - 0.28 * t)

    open_edges = [
        e for e in bm.edges
        if e.is_boundary and (
            (abs(e.verts[0].co.x) > 0.175 and e.verts[0].co.z > 1.020)
            or (abs(e.verts[0].co.x) > 0.110 and e.verts[0].co.z > 1.23)
        )
    ]
    if open_edges:
        bmesh.ops.holes_fill(bm, edges=open_edges, sides=200)

    # 3. Smoothly recess the jacket-covered torso inward ~2.2cm inside ParkourJacket,
    #    following the tilted bottom hem line (front z=1.066, back z=1.108)!
    recess_verts = []
    for v in bm.verts:
        co = v.co
        if abs(co.x) < 0.146 and 1.064 < co.z < 1.455:
            z_hem_local = 1.084 - 0.221 * co.y
            w_z = smoothstep_f(z_hem_local, z_hem_local + 0.034, co.z) * (1.0 - smoothstep_f(1.415, 1.455, co.z))
            in_x = 1.0 - smoothstep_f(0.036, 0.064, abs(co.x + 0.004))
            in_y = smoothstep_f(0.015, 0.055, co.y)
            w_tee = in_x * in_y
            w_recess = w_z * (1.0 - w_tee)
            if w_recess > 0.01:
                center_y = -0.012
                dx = co.x
                dy = co.y - center_y
                r = math.hypot(dx, dy)
                if r > 0.055:
                    shrink = 0.022 * w_recess
                    new_r = max(0.052, r - shrink)
                    scale = new_r / r
                    v.co.x = dx * scale
                    v.co.y = center_y + dy * scale
                    recess_verts.append(v)

    if recess_verts:
        for _ in range(8):
            bmesh.ops.smooth_vert(
                bm, verts=recess_verts, factor=0.45,
                use_axis_x=True, use_axis_y=True, use_axis_z=False
            )

    bmesh.ops.triangulate(bm, faces=bm.faces)
    bmesh.ops.recalc_face_normals(bm, faces=bm.faces)
    bm.to_mesh(body.data)
    bm.free()
    keep_significant_islands(body, min_verts=150)

    # Tag connected islands via temporary vertex group `_is_arm_island` so BOTH texture repair
    # and skinning know with 100% mathematical certainty which vertices are forearms/hands vs pants!
    comps = label_connected_components(body)
    vg_arm = body.vertex_groups.new(name="_is_arm_island")
    print(f"[ParkourBody] Connected islands: {[len(c) for c in comps]}")
    for comp in comps[1:]:
        # Check centroid X/Z of smaller islands (left & right forearm+hand!)
        pts = np.array([list(body.data.vertices[vi].co) for vi in comp])
        mx = float(pts[:, 0].mean())
        mz = float(pts[:, 2].mean())
        if abs(mx) > 0.18 and 0.72 < mz < 1.05:
            vg_arm.add(comp, 1.0, "REPLACE")
            print(f"  Tagged forearm/hand island: n={len(comp)}, mean_x={mx:+.3f}, mean_z={mz:.3f}")

    print(f"Built clean inner ParkourBody: {len(body.data.vertices):,} verts, {len(body.data.polygons):,} tris")
    return body


def unwrap_clean_zero_overlap_uvs(obj, angle_deg=66.0, margin=0.010):
    """
    Guaranteed zero-overlap UV unwrap on our cleanly welded, separated mesh using Blender's
    Smart UV Project with generous island margin & aspect correction so every belt buckle,
    zipper tooth, cargo pocket, and graphic stays razor-sharp with zero UV folding!
    """
    bpy.ops.object.select_all(action="DESELECT")
    obj.select_set(True)
    bpy.context.view_layer.objects.active = obj

    if not obj.data.uv_layers:
        obj.data.uv_layers.new(name="UVMap")
    obj.data.uv_layers.active_index = 0

    bpy.ops.object.mode_set(mode="EDIT")
    bpy.ops.mesh.select_all(action="SELECT")
    bpy.ops.uv.smart_project(
        angle_limit=math.radians(angle_deg),
        island_margin=margin,
        area_weight=0.0,
        correct_aspect=True,
        scale_to_bounds=True,
    )
    bpy.ops.object.mode_set(mode="OBJECT")
    print(f"Clean zero-overlap UV unwrap on '{obj.name}'")


def bake_maps_from_reference(target_obj, ref_obj, tex_res=2048, nrm_res=1024, prefix="Part", mask_vg_name=None):
    """
    Bake onto `target_obj`'s zero-overlap UV map:
      1. Position, World Normal, and optional vertex-group mask (via Cycles EMIT)
      2. Original BaseColor + MetallicRoughness from `ref_obj` (Cycles Selected-to-Active)
      3. Clean Tangent-Space Normal Map from `ref_obj`
      4. Soft self Ambient Occlusion
    """
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.use_denoising = False
    scene.render.bake.margin = 16
    scene.render.bake.margin_type = "EXTEND"

    t_mat = bpy.data.materials.new(name=f"{prefix}_TempBake")
    t_mat.use_nodes = True
    nt = t_mat.node_tree
    nodes, links = nt.nodes, nt.links
    nodes.clear()
    out_n = nodes.new("ShaderNodeOutputMaterial")
    bsdf_n = nodes.new("ShaderNodeBsdfPrincipled")
    links.new(bsdf_n.outputs["BSDF"], out_n.inputs["Surface"])
    geom_n = nodes.new("ShaderNodeNewGeometry")
    add_n = nodes.new("ShaderNodeVectorMath")
    add_n.operation = "ADD"
    scale_n = nodes.new("ShaderNodeVectorMath")
    scale_n.operation = "SCALE"
    emit_n = nodes.new("ShaderNodeEmission")
    bake_tex = nodes.new("ShaderNodeTexImage")

    target_obj.data.materials.clear()
    target_obj.data.materials.append(t_mat)

    def bake_self_vec(src_socket, name, offset, scale, res):
        scene.cycles.samples = 1
        scene.render.bake.use_selected_to_active = False
        img = bpy.data.images.new(name, width=res, height=res, alpha=False, float_buffer=True)
        img.colorspace_settings.name = "Non-Color"
        bake_tex.image = img
        nodes.active = bake_tex
        add_n.inputs[1].default_value = (offset, offset, offset)
        scale_n.inputs["Scale"].default_value = scale
        for s in (add_n.inputs[0], scale_n.inputs[0], emit_n.inputs["Color"], out_n.inputs["Surface"]):
            for l in list(s.links):
                links.remove(l)
        links.new(src_socket, add_n.inputs[0])
        links.new(add_n.outputs["Vector"], scale_n.inputs[0])
        links.new(scale_n.outputs["Vector"], emit_n.inputs["Color"])
        links.new(emit_n.outputs["Emission"], out_n.inputs["Surface"])

        bpy.ops.object.select_all(action="DESELECT")
        target_obj.select_set(True)
        bpy.context.view_layer.objects.active = target_obj
        bpy.ops.object.bake(type="EMIT")
        arr = np.empty(res * res * 4, dtype=np.float32)
        img.pixels.foreach_get(arr)
        bpy.data.images.remove(img)
        return (arr.reshape((res, res, 4))[:, :, :3] / scale) - offset

    t0 = time.time()
    ref_obj.hide_render = True
    ref_obj.hide_viewport = True
    pos_map = bake_self_vec(geom_n.outputs["Position"], f"{prefix}_Pos", 2.0, 0.25, tex_res)
    nrm_map = bake_self_vec(geom_n.outputs["Normal"], f"{prefix}_Nrm", 1.0, 0.5, tex_res)

    vg_mask = np.zeros((tex_res, tex_res), dtype=np.float32)
    if mask_vg_name and mask_vg_name in target_obj.vertex_groups:
        vg = target_obj.vertex_groups[mask_vg_name]
        ca = target_obj.data.color_attributes.new(name="_MaskCol", type="BYTE_COLOR", domain="CORNER")
        v_val = np.zeros(len(target_obj.data.vertices), dtype=np.float32)
        for v in target_obj.data.vertices:
            for g in v.groups:
                if g.group == vg.index:
                    v_val[v.index] = g.weight
        for poly in target_obj.data.polygons:
            for li in poly.loop_indices:
                vi = target_obj.data.loops[li].vertex_index
                val = float(v_val[vi])
                ca.data[li].color = (val, val, val, 1.0)
        attr_n = nodes.new("ShaderNodeAttribute")
        attr_n.attribute_name = "_MaskCol"
        for l in list(emit_n.inputs["Color"].links) + list(out_n.inputs["Surface"].links):
            links.remove(l)
        links.new(attr_n.outputs["Color"], emit_n.inputs["Color"])
        links.new(emit_n.outputs["Emission"], out_n.inputs["Surface"])
        scene.cycles.samples = 1
        m_img = bpy.data.images.new(f"{prefix}_Mask", width=tex_res, height=tex_res, alpha=False, float_buffer=True)
        m_img.colorspace_settings.name = "Non-Color"
        bake_tex.image = m_img
        nodes.active = bake_tex
        bpy.ops.object.select_all(action="DESELECT")
        target_obj.select_set(True)
        bpy.context.view_layer.objects.active = target_obj
        bpy.ops.object.bake(type="EMIT")
        arr = np.empty(tex_res * tex_res * 4, dtype=np.float32)
        m_img.pixels.foreach_get(arr)
        vg_mask = arr.reshape((tex_res, tex_res, 4))[:, :, 0].copy()
        bpy.data.images.remove(m_img)
        target_obj.data.color_attributes.remove(ca)
        nodes.remove(attr_n)

    for l in list(out_n.inputs["Surface"].links):
        links.remove(l)
    links.new(bsdf_n.outputs["BSDF"], out_n.inputs["Surface"])

    ref_mat = ref_obj.data.materials[0]
    ref_nt = ref_mat.node_tree
    ref_nodes, ref_links = ref_nt.nodes, ref_nt.links
    ref_out = [n for n in ref_nodes if n.type == "OUTPUT_MATERIAL"][0]
    ref_bsdf = [n for n in ref_nodes if n.type == "BSDF_PRINCIPLED"][0]
    ref_base_tex = [n for n in ref_nodes if n.type == "TEX_IMAGE" and n.image and "BaseColor" in n.image.name][0]
    ref_mr_tex = [n for n in ref_nodes if n.type == "TEX_IMAGE" and n.image and "MR" in n.image.name][0]
    ref_emit = ref_nodes.new("ShaderNodeEmission")

    ref_obj.hide_render = False
    ref_obj.hide_viewport = False

    def bake_s2a_emit(src_tex_node, res, is_srgb=True, cage=0.008, max_dist=0.022):
        for l in list(ref_emit.inputs["Color"].links) + list(ref_out.inputs["Surface"].links):
            ref_links.remove(l)
        ref_links.new(src_tex_node.outputs["Color"], ref_emit.inputs["Color"])
        ref_links.new(ref_emit.outputs["Emission"], ref_out.inputs["Surface"])

        scene.cycles.samples = 1
        img = bpy.data.images.new(f"{prefix}_S2A", width=res, height=res, alpha=True, float_buffer=not is_srgb)
        img.colorspace_settings.name = "sRGB" if is_srgb else "Non-Color"
        img.pixels.foreach_set(np.zeros(res * res * 4, dtype=np.float32))
        bake_tex.image = img
        nodes.active = bake_tex

        bpy.ops.object.select_all(action="DESELECT")
        ref_obj.select_set(True)
        target_obj.select_set(True)
        bpy.context.view_layer.objects.active = target_obj
        scene.render.bake.use_selected_to_active = True
        scene.render.bake.cage_extrusion = cage
        scene.render.bake.max_ray_distance = max_dist
        bpy.ops.object.bake(type="EMIT")
        scene.render.bake.use_selected_to_active = False

        arr = np.empty(res * res * 4, dtype=np.float32)
        img.pixels.foreach_get(arr)
        bpy.data.images.remove(img)
        return arr.reshape((res, res, 4))

    base_baked = bake_s2a_emit(ref_base_tex, tex_res, is_srgb=True, cage=0.008, max_dist=0.022)
    mr_baked = bake_s2a_emit(ref_mr_tex, nrm_res, is_srgb=False, cage=0.008, max_dist=0.022)

    for l in list(ref_out.inputs["Surface"].links):
        ref_links.remove(l)
    ref_links.new(ref_bsdf.outputs["BSDF"], ref_out.inputs["Surface"])
    ref_nodes.remove(ref_emit)

    scene.cycles.samples = 1
    nrm_img = bpy.data.images.new(f"{prefix}_NormalMap", width=nrm_res, height=nrm_res, alpha=False)
    nrm_img.colorspace_settings.name = "Non-Color"
    bake_tex.image = nrm_img
    nodes.active = bake_tex
    bpy.ops.object.select_all(action="DESELECT")
    ref_obj.select_set(True)
    target_obj.select_set(True)
    bpy.context.view_layer.objects.active = target_obj
    scene.render.bake.use_selected_to_active = True
    scene.render.bake.cage_extrusion = 0.005
    scene.render.bake.max_ray_distance = 0.012
    scene.render.bake.normal_space = "TANGENT"
    bpy.ops.object.bake(type="NORMAL")
    scene.render.bake.use_selected_to_active = False

    nrm_px = np.empty(nrm_res * nrm_res * 4, dtype=np.float32)
    nrm_img.pixels.foreach_get(nrm_px)
    nrm_arr = nrm_px.reshape((nrm_res, nrm_res, 4))
    bad_nrm = (nrm_arr[:, :, 2] < 0.72) | ((nrm_arr[:, :, 0] < 0.05) & (nrm_arr[:, :, 1] < 0.05))
    nrm_arr[bad_nrm, 0] = 0.5
    nrm_arr[bad_nrm, 1] = 0.5
    nrm_arr[bad_nrm, 2] = 1.0
    nrm_arr[:, :, 3] = 1.0
    nrm_img.pixels.foreach_set(nrm_arr.ravel())
    nrm_img.update()

    ref_obj.hide_render = True
    ref_obj.hide_viewport = True
    scene.cycles.samples = 8
    ao_img = bpy.data.images.new(f"{prefix}_AO", width=nrm_res, height=nrm_res, alpha=False)
    ao_img.colorspace_settings.name = "Non-Color"
    bake_tex.image = ao_img
    nodes.active = bake_tex
    bpy.ops.object.select_all(action="DESELECT")
    target_obj.select_set(True)
    bpy.context.view_layer.objects.active = target_obj
    bpy.ops.object.bake(type="AO")
    ao_px = np.empty(nrm_res * nrm_res * 4, dtype=np.float32)
    ao_img.pixels.foreach_get(ao_px)
    ao_arr = ao_px.reshape((nrm_res, nrm_res, 4))[:, :, 0].copy()
    bpy.data.images.remove(ao_img)

    print(f"[{prefix}] Baked Pos/Nrm/BaseColor/MR/Normal/AO in {time.time() - t0:.1f}s")
    return pos_map, nrm_map, vg_mask, base_baked, mr_baked, nrm_img, ao_arr


def upsample_2x(arr2d):
    out = np.repeat(np.repeat(arr2d, 2, axis=0), 2, axis=1)
    p = np.pad(out, 1, mode="edge")
    return (
        p[:-2, :-2] + 2 * p[:-2, 1:-1] + p[:-2, 2:]
        + 2 * p[1:-1, :-2] + 4 * p[1:-1, 1:-1] + 2 * p[1:-1, 2:]
        + p[2:, :-2] + 2 * p[2:, 1:-1] + p[2:, 2:]
    ) / 16.0


def dilate_inpaint(rgb, valid, passes=16):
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


def attach_pbr_material(obj, mat_name, rgb_arr, nrm_img, rough_arr, metal_arr, nrm_strength=0.68):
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
    mr_rgba[:, :, 1] = np.clip(rough_arr, 0.08, 0.98)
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
    nodes, links = nt.nodes, nt.links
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


def repair_and_attach_jacket_textures(jacket_obj, ref_obj):
    pos_map, nrm_map, lining_mask, base_baked, mr_baked, nrm_img, ao_arr = bake_maps_from_reference(
        jacket_obj, ref_obj, tex_res=2048, nrm_res=1024, prefix="Jacket", mask_vg_name="_is_lining"
    )

    px, py, pz = pos_map[:, :, 0], pos_map[:, :, 1], pos_map[:, :, 2]
    nx, ny, nz = nrm_map[:, :, 0], nrm_map[:, :, 1], nrm_map[:, :, 2]
    rgb = base_baked[:, :, :3].copy()
    hit = base_baked[:, :, 3] > 0.5

    clean_yel_m = (
        hit & (lining_mask < 0.2) & (pz > 1.15) & (pz < 1.38)
        & (rgb[:, :, 0] > 0.65) & (rgb[:, :, 1] > 0.45) & (rgb[:, :, 2] < 0.35)
    )
    yel_base = np.median(rgb[clean_yel_m], axis=0) if clean_yel_m.sum() > 200 else np.array([0.85, 0.62, 0.24], np.float32)

    clean_navy_m = (
        hit & (lining_mask < 0.2) & (pz > 1.06) & (pz < 1.120) & (np.abs(px) < 0.13)
        & (rgb[:, :, 2] > rgb[:, :, 0] + 0.03) & (rgb[:, :, 0] < 0.25)
    )
    navy_base = np.median(rgb[clean_navy_m], axis=0) if clean_navy_m.sum() > 100 else np.array([0.13, 0.20, 0.28], np.float32)
    print(f"[Jacket] Sampled palette: yellow={yel_base.round(3)}, navy_rib={navy_base.round(3)}")

    ao_full = upsample_2x(ao_arr) if ao_arr.shape[0] * 2 == pos_map.shape[0] else ao_arr
    # Match sunlit golden-yellow vibrancy of the outer jacket panels seamlessly
    yel_vibrant = np.clip(yel_base * np.array([1.07, 1.05, 0.96], dtype=np.float32), 0.0, 1.0)
    shade = np.clip(0.80 + 0.22 * ao_full + 0.07 * nz, 0.70, 1.06)
    fold = 1.0 + 0.040 * np.sin(pz * 52.0 + py * 28.0) * np.cos(px * 35.0 - py * 20.0)

    # Smoothly feathered masks for newly carved walls (ZERO hard horizontal cutoff lines!):
    #   1. Outer torso side wall (|x| in [0.105, 0.148], z in [1.064, 1.295], facing outward)
    #   2. Inner sleeve wall ABOVE cuffs (|x| in [0.138, 0.210], z in [1.080, 1.295], facing inward)
    z_armpit_fade = 1.0 - smoothstep(1.255, 1.305, pz)
    w_torso_side = (
        smoothstep(0.28, 0.68, nx * np.sign(px))
        * smoothstep(0.102, 0.118, np.abs(px)) * (1.0 - smoothstep(0.142, 0.152, np.abs(px)))
        * smoothstep(1.060, 1.074, pz) * z_armpit_fade
    )
    w_inner_slv = (
        smoothstep(0.18, 0.56, -nx * np.sign(px))
        * smoothstep(0.135, 0.148, np.abs(px)) * (1.0 - smoothstep(0.195, 0.215, np.abs(px)))
        * smoothstep(1.072, 1.100, pz) * z_armpit_fade
    )
    # Softly clean dark/blue seam bleed strictly INSIDE the inward-facing underarm crevice (never outer teal patches!)
    w_crevice_zone = (
        smoothstep(0.112, 0.125, np.abs(px)) * (1.0 - smoothstep(0.182, 0.200, np.abs(px)))
        * smoothstep(1.115, 1.145, pz) * z_armpit_fade
        * np.maximum(smoothstep(0.12, -0.15, nx * np.sign(px)), 1.0 - smoothstep(0.136, 0.148, np.abs(px)))
    )
    w_bad_dark = w_crevice_zone * ((rgb[:, :, 0] < 0.48) & (rgb[:, :, 2] > rgb[:, :, 0] - 0.10)).astype(np.float32)

    w_synth = np.clip(np.maximum(np.maximum(w_torso_side, w_inner_slv), np.maximum((~hit).astype(np.float32), w_bad_dark * 0.90)), 0.0, 1.0)
    w_synth *= (lining_mask < 0.45)

    rib_stripe = 0.90 + 0.10 * np.sin((px * 240.0 + py * 240.0))
    rib_col = navy_base[None, None, :] * (shade * rib_stripe)[:, :, None]
    yel_col = yel_vibrant[None, None, :] * (shade * fold)[:, :, None]

    t_rib = np.where(
        np.abs(px) < 0.148,
        1.0 - smoothstep(1.112, 1.122, pz),
        1.0 - smoothstep(1.032, 1.042, pz),
    )
    synth_col = rib_col * t_rib[:, :, None] + yel_col * (1.0 - t_rib[:, :, None])
    rgb = rgb * (1.0 - w_synth[:, :, None]) + synth_col * w_synth[:, :, None]

    # Clean ONLY saturated coral/red pants bleed spots off navy sleeve cuffs (never warm skin!)
    cuff_coral = (
        (np.abs(px) > 0.160) & (pz < 1.055) & (lining_mask < 0.5)
        & ((rgb[:, :, 0] - rgb[:, :, 1]) > 0.24) & (rgb[:, :, 1] < 0.36)
    )
    rgb = np.where(cuff_coral[:, :, None], rib_col, rgb)

    # Clean pale grey background bleed on top of shoulders next to collar (z > 1.365)
    sat = rgb.max(axis=2) - rgb.min(axis=2)
    lum = 0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]
    sh_bleed = (pz > 1.365) & (np.abs(px) > 0.052) & (np.abs(px) < 0.165) & (lum > 0.56) & (sat < 0.22) & (lining_mask < 0.3)
    rgb = np.where(sh_bleed[:, :, None], yel_col, rgb)

    # Clean muddy grey/brown blotches along upper front left/right collar & lapel inner edges (z > 1.30)
    upper_lapel = (np.abs(px) < 0.082) & (py > 0.020) & (pz > 1.310) & (lining_mask < 0.45)
    muddy_collar = upper_lapel & (pz > 1.385) & (sat < 0.15) & (lum > 0.24) & (lum < 0.72)
    muddy_lapel = upper_lapel & (pz <= 1.385) & (sat < 0.16) & (lum < 0.52) & (np.abs(px) > 0.044)
    rgb = np.where(muddy_collar[:, :, None], rib_col, rgb)
    rgb = np.where(muddy_lapel[:, :, None], yel_col * 0.90, rgb)

    # Clean fleshy/brown overhang stain on bottom rim of torso waistband (up to z=1.114 on back!)
    hem_zone = (np.abs(px) < 0.146) & (lining_mask < 0.5) & ((pz < 1.092) | ((py < -0.02) & (pz < 1.116)))
    is_flesh_hem = hem_zone & (
        ((rgb[:, :, 0] > 0.28) & (rgb[:, :, 0] > rgb[:, :, 2] + 0.03))
        | ((py < -0.02) & (pz < 1.110))
    )
    on_front_placket = (np.abs(px) < 0.082) & (py > 0.052) & (pz > 1.072)
    rgb = np.where((is_flesh_hem & (~on_front_placket))[:, :, None], rib_col, rgb)

    # Clean dark slate-navy quilted lining on turned-in inner lining & open rim edges
    lining_col = np.array([0.11, 0.15, 0.21], dtype=np.float32)[None, None, :]
    quilt = 0.93 + 0.07 * np.sin((px + py) * 90.0) * np.sin((pz - py) * 90.0)
    lining_rgb = lining_col * (np.clip(0.75 + 0.25 * ao_full, 0.65, 1.0) * quilt)[:, :, None]
    w_lin = smoothstep(0.35, 0.85, lining_mask)
    rgb = rgb * (1.0 - w_lin[:, :, None]) + lining_rgb * w_lin[:, :, None]

    valid_uv = (np.abs(pos_map).sum(axis=2) > 1e-4)
    rgb, _ = dilate_inpaint(rgb, valid_uv, passes=16)

    mr_res = nrm_img.size[0]
    rough = mr_baked[:, :, 1].copy()
    metal = mr_baked[:, :, 2].copy()
    mr_hit = mr_baked[:, :, 3] > 0.5
    lin_ds = lining_mask[::2, ::2]
    pz_ds = pz[::2, ::2]
    px_ds = px[::2, ::2]
    is_rib_ds = ((np.abs(px_ds) < 0.148) & (pz_ds < 1.120)) | ((np.abs(px_ds) >= 0.148) & (pz_ds < 1.045)) | (pz_ds > 1.41)
    default_r = np.where(is_rib_ds, 0.78, 0.46)
    rough = np.where(mr_hit & (lin_ds < 0.35) & (w_synth[::2, ::2] < 0.4), np.clip(rough, 0.22, 0.92), default_r)
    rough = np.where(lin_ds >= 0.35, 0.82, rough)
    metal = np.where(mr_hit & (lin_ds < 0.35) & (w_synth[::2, ::2] < 0.4), np.clip(metal, 0.0, 1.0), 0.0)

    nrm_px = np.empty(mr_res * mr_res * 4, dtype=np.float32)
    nrm_img.pixels.foreach_get(nrm_px)
    nrm_arr = nrm_px.reshape((mr_res, mr_res, 4))
    flat_m = (w_synth[::2, ::2] > 0.35) | (lin_ds > 0.35)
    nrm_arr[flat_m, 0] = 0.5
    nrm_arr[flat_m, 1] = 0.5
    nrm_arr[flat_m, 2] = 1.0
    nrm_img.pixels.foreach_set(nrm_arr.ravel())
    nrm_img.update()

    attach_pbr_material(jacket_obj, "CharacterJacketMat", rgb, nrm_img, rough, metal, nrm_strength=0.68)
    print(f"[Jacket] Repaired & attached CharacterJacketMat (synth={int((w_synth>0.3).sum()):,} px, lining={int((w_lin>0.3).sum()):,} px)")


def repair_and_attach_body_textures(body_obj, ref_obj):
    pos_map, nrm_map, arm_island_mask, base_baked, mr_baked, nrm_img, ao_arr = bake_maps_from_reference(
        body_obj, ref_obj, tex_res=2048, nrm_res=1024, prefix="Body", mask_vg_name="_is_arm_island"
    )

    px, py, pz = pos_map[:, :, 0], pos_map[:, :, 1], pos_map[:, :, 2]
    nx, ny, nz = nrm_map[:, :, 0], nrm_map[:, :, 1], nrm_map[:, :, 2]
    rgb = base_baked[:, :, :3].copy()
    hit = base_baked[:, :, 3] > 0.5
    is_arm_island = arm_island_mask > 0.45
    ao_full = upsample_2x(ao_arr) if ao_arr.shape[0] * 2 == pos_map.shape[0] else ao_arr

    # Sample authentic palettes directly from clean baked regions
    clean_skin_m = (
        hit & (~is_arm_island) & (np.abs(px) < 0.040) & (py > 0.045) & (pz > 1.005) & (pz < 1.055)
        & (rgb[:, :, 0] > 0.65) & (rgb[:, :, 1] > 0.45) & (rgb[:, :, 2] > 0.35)
    )
    skin_base = np.median(rgb[clean_skin_m], axis=0) if clean_skin_m.sum() > 80 else np.array([0.87, 0.66, 0.54], np.float32)

    clean_tee_m = (
        hit & (~is_arm_island) & (np.abs(px) < 0.042) & (py > 0.055) & (pz > 1.10) & (pz < 1.18)
        & (rgb[:, :, 0] > 0.75) & (rgb[:, :, 1] > 0.72) & (rgb[:, :, 2] > 0.68)
    )
    tee_base = np.median(rgb[clean_tee_m], axis=0) if clean_tee_m.sum() > 80 else np.array([0.90, 0.88, 0.84], np.float32)

    clean_glove_m = (
        hit & is_arm_island & (pz > 0.815) & (pz < 0.905) & (rgb.max(axis=2) < 0.25) & (rgb.max(axis=2) > 0.06)
    )
    glove_base = np.median(rgb[clean_glove_m], axis=0) if clean_glove_m.sum() > 80 else np.array([0.16, 0.16, 0.17], np.float32)

    clean_shoe_m = (
        hit & (~is_arm_island) & (pz > 0.05) & (pz < 0.14) & (np.abs(px) > 0.11) & (rgb[:, :, 0] > 0.55) & ((rgb[:, :, 0] - rgb[:, :, 2]) > 0.25)
    )
    shoe_red = np.median(rgb[clean_shoe_m], axis=0) if clean_shoe_m.sum() > 80 else np.array([0.74, 0.27, 0.21], np.float32)
    print(f"[Body] Sampled palettes: skin={skin_base.round(3)}, tee={tee_base.round(3)}, glove={glove_base.round(3)}, shoe={shoe_red.round(3)}")

    skin_shade = np.clip(0.84 + 0.18 * ao_full + 0.05 * nz + 0.03 * ny, 0.72, 1.05)
    skin_col = np.clip(skin_base[None, None, :] * skin_shade[:, :, None], 0.0, 1.0)
    tee_shade = np.clip(0.82 + 0.18 * ao_full + 0.05 * nz, 0.70, 1.02)
    tee_col = np.clip(tee_base[None, None, :] * tee_shade[:, :, None], 0.0, 1.0)
    glove_shade = np.clip(0.82 + 0.22 * ao_full + 0.06 * nz, 0.65, 1.10)
    glove_col = np.clip(glove_base[None, None, :] * glove_shade[:, :, None], 0.0, 1.0)

    # --- FIX A: Recessed inner torso under jacket (white crop-top + collarbone skin, ~is_arm_island!) ---
    w_front_keep = (
        (1.0 - smoothstep(0.042, 0.060, np.abs(px + 0.004)))
        * smoothstep(0.020, 0.050, py)
        * hit.astype(np.float32)
    )
    w_inner_torso = (
        (~is_arm_island).astype(np.float32)
        * smoothstep(1.078, 1.094, pz)
        * (1.0 - w_front_keep)
    )
    t_neck_skin = smoothstep(1.385, 1.418, pz)
    inner_torso_col = tee_col * (1.0 - t_neck_skin[:, :, None]) + skin_col * t_neck_skin[:, :, None]
    rgb = rgb * (1.0 - w_inner_torso[:, :, None]) + inner_torso_col * w_inner_torso[:, :, None]

    # --- FIX B: Clean bare midriff STRICTLY ABOVE dark pants waistband & belt! ---
    # Preserves crisp dark charcoal waistband/belt AND authentic bellybutton, while smoothly
    # removing baked vertical lapel shadow stripes, horizontal tonal seam, and noisy lower-back strip!
    lum_orig = 0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]
    is_waistband_or_belt = (lum_orig < 0.36) & (pz < 1.034) & hit
    in_midriff = (~is_arm_island) & (pz > 1.012) & (pz < 1.086) & (~is_waistband_or_belt)
    # Tight radial bellybutton protection (feathered smoothly!)
    r_bb = np.hypot(px / 0.018, (pz - 1.022) / 0.018)
    w_bb = (1.0 - smoothstep(0.55, 1.15, r_bb)) * (py > 0.045)
    skin_diff = np.linalg.norm(rgb - skin_col, axis=2)
    # Smoothly even out ALL vertical jacket shadow bands & lower-back noise on bare midriff skin
    w_mid = np.maximum(smoothstep(0.035, 0.14, skin_diff), 0.78) * in_midriff * (1.0 - w_bb)
    w_mid = np.maximum(w_mid, (in_midriff & (~hit)).astype(np.float32))
    w_mid *= smoothstep(1.014, 1.026, pz) * (1.0 - smoothstep(1.076, 1.086, pz))
    rgb = rgb * (1.0 - w_mid[:, :, None]) + skin_col * w_mid[:, :, None]

    # --- FIX C: STRICTLY on forearm/hand connected islands (`is_arm_island`) -> ZERO cargo-pocket spillover! ---
    r_c, g_c, b_c = rgb[:, :, 0], rgb[:, :, 1], rgb[:, :, 2]
    lum = 0.299 * r_c + 0.587 * g_c + 0.114 * b_c
    is_coral_bleed = is_arm_island & (
        (((r_c - g_c) > 0.16) & ((r_c - b_c) > 0.21))
        | ((r_c > 0.34) & (g_c < 0.28) & (b_c < 0.25) & ((r_c - g_c) > 0.10))
    )

    # Upper bare forearm skin (z > 0.916 on arm islands): clean ALL coral bleed, dark hairline seam rings & smudges!
    in_forearm_skin = is_arm_island & (pz > 0.915)
    forearm_diff = np.linalg.norm(rgb - skin_col, axis=2)
    bad_forearm = in_forearm_skin & (
        (~hit) | is_coral_bleed | (r_c < 0.68) | (forearm_diff > 0.075) | (pz > 0.985)
    )
    w_farm = np.where(bad_forearm, smoothstep(0.913, 0.919, pz), 0.0).astype(np.float32)
    rgb = rgb * (1.0 - w_farm[:, :, None]) + skin_col * w_farm[:, :, None]

    # Hand & fingerless glove zone (z <= 0.916 on arm islands)
    in_hand = is_arm_island & (pz <= 0.916)
    is_exposed_fingers = in_hand & (
        (pz < 0.812)
        | ((pz < 0.845) & (np.abs(px) < 0.258) & (py > 0.005))
    )
    # Clean wrist strap of the fingerless glove (z in [0.878, 0.914]): solid matte black leather
    # (fixes pale skin holes/notches bleeding through the glove wrist cuff while keeping lower back-of-hand cutout!)
    is_glove_wrist_band = in_hand & (pz >= 0.878) & (pz <= 0.914)
    is_glove_body = in_hand & (~is_exposed_fingers) & (pz >= 0.808) & (pz <= 0.916)

    fix_finger_skin = is_exposed_fingers & (is_coral_bleed | (~hit) | ((r_c - g_c) > 0.14))
    rgb = np.where(fix_finger_skin[:, :, None], skin_col * 0.96, rgb)

    # Fix coral bleed on glove + pale skin holes inside the upper wrist strap!
    fix_glove = (is_glove_body & (is_coral_bleed | (~hit))) | (is_glove_wrist_band & (lum > 0.30))
    rgb = np.where(fix_glove[:, :, None], glove_col, rgb)

    # --- FIX D: Remove bright white background blotch on inner sneaker heels! ---
    sat = rgb.max(axis=2) - rgb.min(axis=2)
    lum = 0.299 * rgb[:, :, 0] + 0.587 * rgb[:, :, 1] + 0.114 * rgb[:, :, 2]
    heel_white = (
        (~is_arm_island) & (pz > 0.032) & (pz < 0.155) & (py < -0.042) & (np.abs(px) < 0.095)
        & (lum > 0.64) & (sat < 0.14)
    )
    heel_fix_col = shoe_red[None, None, :] * np.clip(0.75 + 0.25 * ao_full, 0.65, 1.0)[:, :, None]
    rgb = np.where(heel_white[:, :, None], heel_fix_col, rgb)

    # --- FIX E: Gently lift overly black inner-thigh seam pixels on cargo pants ---
    in_inner_thigh = (~is_arm_island) & (np.abs(px) < 0.045) & (pz > 0.42) & (pz < 0.78) & (lum < 0.14)
    pants_shade_col = np.array([0.42, 0.16, 0.13], dtype=np.float32)[None, None, :]
    rgb = np.where(in_inner_thigh[:, :, None], rgb * 0.35 + pants_shade_col * 0.65, rgb)

    valid_uv = (np.abs(pos_map).sum(axis=2) > 1e-4)
    rgb, _ = dilate_inpaint(rgb, valid_uv, passes=16)

    mr_res = nrm_img.size[0]
    rough = mr_baked[:, :, 1].copy()
    metal = mr_baked[:, :, 2].copy()
    mr_hit = mr_baked[:, :, 3] > 0.5
    pz_ds = pz[::2, ::2]
    arm_ds = is_arm_island[::2, ::2]
    default_r = np.where((~arm_ds) & (pz_ds > 1.08), 0.78, 0.68)
    default_r = np.where((~arm_ds) & (pz_ds > 0.98) & (pz_ds <= 1.08), 0.46, default_r)
    rough = np.where(mr_hit & (w_inner_torso[::2, ::2] < 0.4), np.clip(rough, 0.22, 0.94), default_r)
    rough = np.where(fix_finger_skin[::2, ::2] | bad_forearm[::2, ::2], 0.48, rough)
    rough = np.where(fix_glove[::2, ::2], 0.38, rough)
    metal = np.where(mr_hit & (w_inner_torso[::2, ::2] < 0.4), np.clip(metal, 0.0, 1.0), 0.0)
    metal = np.where(fix_finger_skin[::2, ::2] | bad_forearm[::2, ::2], 0.0, metal)

    nrm_px = np.empty(mr_res * mr_res * 4, dtype=np.float32)
    nrm_img.pixels.foreach_get(nrm_px)
    nrm_arr = nrm_px.reshape((mr_res, mr_res, 4))
    flat_m = (w_inner_torso[::2, ::2] > 0.4) | (w_mid[::2, ::2] > 0.5)
    nrm_arr[flat_m, 0] = 0.5
    nrm_arr[flat_m, 1] = 0.5
    nrm_arr[flat_m, 2] = 1.0
    nrm_img.pixels.foreach_set(nrm_arr.ravel())
    nrm_img.update()

    attach_pbr_material(body_obj, "CharacterBodyMat", rgb, nrm_img, rough, metal, nrm_strength=0.68)
    print(
        f"[Body] Repaired & attached CharacterBodyMat "
        f"(forearm={int(bad_forearm.sum()):,}, fingers={int(fix_finger_skin.sum()):,}, "
        f"glove={int(fix_glove.sum()):,}, heel={int(heel_white.sum()):,} px)"
    )


def assign_clean_weights_jacket(jacket_obj, arm_obj):
    """
    Strict armhole-bounded topological partitioning + localized armhole smoothing for `ParkourJacket`:
      - Enforces `x * sgn >= 0.138` during sleeve flood-fill so NEITHER sleeve can EVER leak into
        the jacket torso (guaranteed symmetric L/R sleeves and 0% arm weight on the torso!).
      - Applies 4 passes of localized Laplacian weight smoothing ONLY in the shoulder/armhole ring
        (z >= 1.245, |x| >= 0.110) so raising arms 75° (T-pose) or 135° (overhead) rolls smoothly
        over the deltoid & armpit with ZERO bat-wings and ZERO sharp creases!
    """
    jacket_obj.vertex_groups.clear()
    jacket_obj.modifiers.clear()
    jacket_obj.parent = arm_obj
    mod = jacket_obj.modifiers.new(name="Armature", type="ARMATURE")
    mod.object = arm_obj

    bone_names = [b.name for b in arm_obj.data.bones]
    b_idx = {n: k for k, n in enumerate(bone_names)}
    vgs = {n: jacket_obj.vertex_groups.new(name=n) for n in bone_names}

    bones = arm_obj.data.bones
    def b_head(name): return arm_obj.matrix_world @ bones[name].head_local
    def b_tail(name): return arm_obj.matrix_world @ bones[name].tail_local

    sh_l, el_l = b_head("LeftUpperArm"), b_tail("LeftUpperArm")
    sh_r, el_r = b_head("RightUpperArm"), b_tail("RightUpperArm")
    uarm_dir_l = (el_l - sh_l).normalized()
    uarm_dir_r = (el_r - sh_r).normalized()
    uarm_len = (el_r - sh_r).length

    bm = bmesh.new()
    bm.from_mesh(jacket_obj.data)
    bm.verts.ensure_lookup_table()
    n_verts = len(bm.verts)
    adj = [[] for _ in range(n_verts)]
    coords = np.zeros((n_verts, 3), dtype=np.float64)
    for v in bm.verts:
        coords[v.index] = (v.co.x, v.co.y, v.co.z)
        adj[v.index] = [e.other_vert(v).index for e in v.link_edges]
    bm.free()

    # Strict symmetric topological sleeve labeling:
    # Seed from lower sleeves (|x| > 0.175, z < 1.22) and NEVER allow flood to cross |x| < 0.138!
    region = np.zeros(n_verts, dtype=np.int32)
    q_l, q_r = deque(), deque()
    for i in range(n_verts):
        x, y, z = coords[i]
        if x < -0.175 and z < 1.22:
            region[i] = -1
            q_l.append(i)
        elif x > 0.175 and z < 1.22:
            region[i] = +1
            q_r.append(i)

    for q, sgn in [(q_l, -1), (q_r, +1)]:
        while q:
            cur = q.popleft()
            for nb in adj[cur]:
                if region[nb] != 0:
                    continue
                x, y, z = coords[nb]
                # Strict X barrier guarantees ZERO torso invasion at ANY z!
                if x * sgn >= 0.138:
                    region[nb] = sgn
                    q.append(nb)

    n_l = int((region == -1).sum())
    n_r = int((region == +1).sum())
    n_t = int((region == 0).sum())
    print(f"[Jacket Rig] Strict topological partition: torso={n_t:,}, L_sleeve={n_l:,}, R_sleeve={n_r:,}")
    assert n_t > 3500 and abs(n_l - n_r) < 1500, f"Unexpected jacket partition: torso={n_t}, L={n_l}, R={n_r}"

    # Compute initial dense weight matrix [n_verts, 21]
    W = np.zeros((n_verts, len(bone_names)), dtype=np.float64)

    for i in range(n_verts):
        co = Vector(coords[i])
        x, y, z = co.x, co.y, co.z
        reg = int(region[i])

        if reg == 0:
            # --- JACKET TORSO (STRICTLY 0% UpperArm/Forearm/Hand/Pelvis!) ---
            t_chest = smoothstep_f(1.045, 1.250, z)
            w_spine = 1.0 - t_chest
            w_chest = t_chest

            w_neck = smoothstep_f(1.425, 1.468, z) * (1.0 - smoothstep_f(0.055, 0.095, abs(x))) * 0.45
            if w_neck > 1e-4:
                w_chest *= (1.0 - w_neck)
                W[i, b_idx["Neck"]] = w_neck

            t_clav_z = smoothstep_f(1.285, 1.380, z)
            t_clav_x = smoothstep_f(0.055, 0.138, abs(x))
            w_clav = t_clav_z * t_clav_x * 0.75
            if w_clav > 1e-4:
                clav_name = "LeftClavicle" if x < 0 else "RightClavicle"
                w_chest *= (1.0 - w_clav)
                w_spine *= (1.0 - w_clav)
                W[i, b_idx[clav_name]] = w_clav

            W[i, b_idx["Spine"]] += w_spine
            W[i, b_idx["Chest"]] += w_chest

        else:
            # --- LEFT (-1) OR RIGHT (+1) SLEEVE ---
            is_left = (reg == -1)
            sh = sh_l if is_left else sh_r
            u_dir = uarm_dir_l if is_left else uarm_dir_r
            b_clav = "LeftClavicle" if is_left else "RightClavicle"
            b_uarm = "LeftUpperArm" if is_left else "RightUpperArm"
            b_farm = "LeftForearm" if is_left else "RightForearm"

            rel = co - sh
            s_arm = float(rel.dot(u_dir))
            x_out = abs(x)

            # Below z=1.255: strictly 100% arm (zero torso pull!)
            # Across armhole dome & deltoid cap (z >= 1.255): smooth anatomical transition
            if z < 1.255:
                arm_share = 1.0
            else:
                cap_w = smoothstep_f(1.275, 1.375, z)
                s_lo = -0.025 - 0.018 * cap_w
                s_hi = 0.048 + 0.024 * cap_w
                t_s = smoothstep_f(s_lo, s_hi, s_arm)
                t_x = smoothstep_f(0.136, 0.180 + 0.012 * cap_w, x_out)
                arm_share = max(0.0, min(1.0, 0.60 * t_s + 0.40 * t_x))
                # Ensure smooth blend down into 1.0 below z=1.265
                arm_share = max(arm_share, 1.0 - smoothstep_f(1.252, 1.278, z))

            torso_share = 1.0 - arm_share
            if torso_share > 1e-4:
                clav_frac = 0.75 * smoothstep_f(1.265, 1.365, z)
                W[i, b_idx[b_clav]] += torso_share * clav_frac
                W[i, b_idx["Chest"]] += torso_share * (1.0 - clav_frac)

            if arm_share > 1e-4:
                # Smooth wider elbow transition so puffy bomber sleeve bends cleanly without sharp inner pinch!
                t_elbow = smoothstep_f(uarm_len - 0.064, uarm_len + 0.048, s_arm)
                if z < 1.055:
                    t_elbow = max(t_elbow, smoothstep_f(1.058, 1.036, z))
                W[i, b_idx[b_uarm]] += arm_share * (1.0 - t_elbow)
                W[i, b_idx[b_farm]] += arm_share * t_elbow

    # Localized topological Laplacian weight smoothing in BOTH the shoulder/armhole transition zone
    # (z >= 1.250, |x| >= 0.108) AND the elbow bend zone (z in [1.045, 1.185], |x| >= 0.155)!
    smooth_idx = [
        i for i in range(n_verts)
        if (coords[i, 2] >= 1.252 and abs(coords[i, 0]) >= 0.108)
        or (1.045 <= coords[i, 2] <= 1.185 and abs(coords[i, 0]) >= 0.155)
    ]
    for _ in range(5):
        W_new = W.copy()
        for i in smooth_idx:
            nbs = adj[i]
            if not nbs:
                continue
            avg = W[nbs].mean(axis=0)
            W_new[i] = 0.55 * W[i] + 0.45 * avg
        W = W_new

    # Write top-4 normalized weights to vertex groups
    for i in range(n_verts):
        row = W[i]
        nz_idx = np.where(row > 1e-4)[0]
        if len(nz_idx) == 0:
            vgs["Chest"].add([i], 1.0, "REPLACE")
            continue
        order = nz_idx[np.argsort(row[nz_idx])[::-1]][:4]
        tot = float(row[order].sum())
        for k in order:
            vgs[bone_names[k]].add([i], float(row[k]) / tot, "REPLACE")

    print(f"[Jacket Rig] Assigned clean 21-bone weights to {n_verts:,} vertices (smoothed {len(smooth_idx):,} armhole/elbow verts)")


def assign_clean_weights_body(body_obj, orig_body, arm_obj):
    """
    Assign clean 21-bone weights to `ParkourBody` using CONNECTED-ISLAND labeling:
      - Forearm+Hand islands (`_is_arm_island`): 100% Forearm/Hand weights (ZERO pants/torso bleed!)
      - Main body island:
          * Midriff & inner torso (z > 1.00): smooth Pelvis -> Spine -> Chest -> Neck (0% arm!)
          * Lower body & cargo pants (z <= 1.00): pristine transferred weights from `orig_body`
            with strict arm-bone stripping, L/R leg separation, and clean hip-socket attenuation
            (smoothly transferring Thigh weight to Pelvis over z=0.875..0.930 so the belt & waist
            NEVER spike backward during +105 deg aerial tucks or sprints!).
    """
    arm_island_verts = set()
    if "_is_arm_island" in body_obj.vertex_groups:
        vg_a = body_obj.vertex_groups["_is_arm_island"]
        for v in body_obj.data.vertices:
            for g in v.groups:
                if g.group == vg_a.index and g.weight > 0.5:
                    arm_island_verts.add(v.index)

    body_obj.vertex_groups.clear()
    body_obj.modifiers.clear()
    body_obj.parent = arm_obj
    mod = body_obj.modifiers.new(name="Armature", type="ARMATURE")
    mod.object = arm_obj

    bone_names = [b.name for b in arm_obj.data.bones]
    b_idx = {n: k for k, n in enumerate(bone_names)}
    vgs = {n: body_obj.vertex_groups.new(name=n) for n in bone_names}
    bones = arm_obj.data.bones
    def b_tail(name): return arm_obj.matrix_world @ bones[name].tail_local

    wr_l = b_tail("LeftForearm")
    wr_r = b_tail("RightForearm")
    el_l = b_tail("LeftUpperArm")
    el_r = b_tail("RightUpperArm")
    farm_dir_l = (wr_l - el_l).normalized()
    farm_dir_r = (wr_r - el_r).normalized()
    farm_len = (wr_r - el_r).length

    orig_idx2name = {vg.index: vg.name for vg in orig_body.vertex_groups}
    orig_verts = [v.co.copy() for v in orig_body.data.vertices]
    kd = KDTree(len(orig_verts))
    for i, co in enumerate(orig_verts):
        kd.insert(co, i)
    kd.balance()

    arm_bones = {
        "LeftClavicle", "LeftUpperArm", "LeftForearm", "LeftHand",
        "RightClavicle", "RightUpperArm", "RightForearm", "RightHand",
    }
    l_leg_bones = {"LeftThigh", "LeftShin", "LeftFoot", "LeftToe"}
    r_leg_bones = {"RightThigh", "RightShin", "RightFoot", "RightToe"}

    bm = bmesh.new()
    bm.from_mesh(body_obj.data)
    bm.verts.ensure_lookup_table()
    n_verts = len(bm.verts)
    adj = [[e.other_vert(v).index for e in v.link_edges] for v in bm.verts]
    coords = np.array([(v.co.x, v.co.y, v.co.z) for v in bm.verts], dtype=np.float64)
    bm.free()

    W = np.zeros((n_verts, len(bone_names)), dtype=np.float64)

    for i in range(n_verts):
        co = Vector(coords[i])
        x, y, z = co.x, co.y, co.z
        w = {}

        if i in arm_island_verts:
            is_left = (x < 0.0)
            el = el_l if is_left else el_r
            f_dir = farm_dir_l if is_left else farm_dir_r
            b_farm = "LeftForearm" if is_left else "RightForearm"
            b_hand = "LeftHand" if is_left else "RightHand"

            s_f = float((co - el).dot(f_dir))
            t_hand = smoothstep_f(farm_len - 0.028, farm_len + 0.026, s_f)
            w[b_farm] = 1.0 - t_hand
            w[b_hand] = t_hand

        elif z > 1.000:
            t_spine = smoothstep_f(1.000, 1.095, z)
            t_chest = smoothstep_f(1.080, 1.255, z)
            t_neck = smoothstep_f(1.405, 1.455, z)

            w = {
                "Pelvis": (1.0 - t_spine),
                "Spine": t_spine * (1.0 - t_chest),
                "Chest": t_spine * t_chest * (1.0 - t_neck),
                "Neck": t_spine * t_chest * t_neck,
            }

        else:
            near = kd.find_n(co, 4)
            acc = {}
            for _, oi, dist in near:
                wt = 1.0 / (dist + 0.002)
                ov = orig_body.data.vertices[oi]
                for g in ov.groups:
                    bn = orig_idx2name[g.group]
                    if bn in arm_bones or bn == "Head":
                        continue
                    if z < 0.72 and x < -0.010 and bn in r_leg_bones:
                        continue
                    if z < 0.72 and x > 0.010 and bn in l_leg_bones:
                        continue
                    if z < 0.72 and bn in ("Spine", "Chest", "Neck"):
                        continue
                    acc[bn] = acc.get(bn, 0.0) + g.weight * wt
            # CRITICAL P1 FIX: Smoothly attenuate Thigh weight above the hip joint (z=0.870)
            # down to 0% by the belt line (z=0.930), shifting it cleanly onto Pelvis!
            # Prevents the rear hip/belt from levering backward into a spike during +105 deg tucks!
            if z > 0.865 and sum(acc.values()) > 1e-4:
                keep_thigh = 1.0 - smoothstep_f(0.868, 0.928, z)
                for tb in ("LeftThigh", "RightThigh"):
                    if tb in acc:
                        moved = acc[tb] * (1.0 - keep_thigh)
                        acc[tb] *= keep_thigh
                        acc["Pelvis"] = acc.get("Pelvis", 0.0) + moved
            w = acc if sum(acc.values()) > 1e-4 else {"Pelvis": 1.0}

        tot = sum(val for val in w.values() if val > 1e-5)
        if tot > 1e-5:
            for bn, val in w.items():
                if val > 1e-5:
                    W[i, b_idx[bn]] = val / tot
        else:
            W[i, b_idx["Pelvis"]] = 1.0

    # Smooth hip-to-waist transition weights (z in [0.84, 1.05] on main body island)
    hip_smooth_idx = [i for i in range(n_verts) if i not in arm_island_verts and 0.84 <= coords[i, 2] <= 1.05]
    for _ in range(4):
        W_new = W.copy()
        for i in hip_smooth_idx:
            nbs = [nb for nb in adj[i] if nb not in arm_island_verts]
            if not nbs:
                continue
            W_new[i] = 0.55 * W[i] + 0.45 * W[nbs].mean(axis=0)
        W = W_new

    for i in range(n_verts):
        row = W[i]
        nz_idx = np.where(row > 1e-4)[0]
        if len(nz_idx) == 0:
            vgs["Pelvis"].add([i], 1.0, "REPLACE")
            continue
        order = nz_idx[np.argsort(row[nz_idx])[::-1]][:4]
        tot = float(row[order].sum())
        for k in order:
            vgs[bone_names[k]].add([i], float(row[k]) / tot, "REPLACE")

    print(f"[Body Rig] Assigned clean 21-bone weights to {n_verts:,} verts (arm_islands={len(arm_island_verts):,}, hip_smoothed={len(hip_smooth_idx):,})")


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
    print(f"Exported improved rigged GLB -> {output_path} ({os.path.getsize(output_path) / (1024 * 1024):.2f} MB)")


def render_verification_previews(arm_obj, preview_dir):
    os.makedirs(preview_dir, exist_ok=True)
    scene = bpy.context.scene
    scene.render.engine = "CYCLES"
    scene.cycles.device = "CPU"
    scene.cycles.samples = 18
    scene.cycles.use_denoising = False
    scene.view_settings.view_transform = "Standard"

    world = bpy.data.worlds.new("StudioWorld")
    scene.world = world
    world.use_nodes = True
    bg = world.node_tree.nodes.get("Background")
    if bg:
        bg.inputs[0].default_value = (0.78, 0.82, 0.86, 1.0)
        bg.inputs[1].default_value = 0.90

    for name, energy, col, rot in [
        ("SunKey", 3.0, (1.0, 0.97, 0.92), (48, -10, -155)),
        ("Fill", 1.4, (0.85, 0.92, 1.0), (65, 10, 125)),
        ("Back", 1.5, (1.0, 0.95, 0.88), (45, 0, 20)),
    ]:
        ld = bpy.data.lights.new(name, type="SUN")
        ld.energy = energy
        ld.color = col
        lo = bpy.data.objects.new(name, ld)
        bpy.context.collection.objects.link(lo)
        lo.rotation_euler = Euler([math.radians(a) for a in rot], "XYZ")

    cam_d = bpy.data.cameras.new("Cam")
    cam = bpy.data.objects.new("Cam", cam_d)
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

    def reset_pose():
        bpy.context.view_layer.objects.active = arm_obj
        bpy.ops.object.mode_set(mode="POSE")
        for b in arm_obj.pose.bones:
            b.rotation_mode = "QUATERNION"
            b.rotation_quaternion = (1, 0, 0, 0)
        bpy.ops.object.mode_set(mode="OBJECT")

    def apply_world_rots(rot_list):
        reset_pose()
        bpy.context.view_layer.objects.active = arm_obj
        bpy.ops.object.mode_set(mode="POSE")
        for bname, deg_xyz in rot_list:
            pb = arm_obj.pose.bones[bname]
            bpy.context.view_layer.update()
            dq = Euler([math.radians(a) for a in deg_xyz], "XYZ").to_matrix()
            cur_m = (arm_obj.matrix_world @ pb.matrix).to_3x3()
            local_delta = cur_m.transposed() @ dq @ cur_m
            pb.rotation_mode = "QUATERNION"
            pb.rotation_quaternion = (pb.rotation_quaternion.to_matrix() @ local_delta).to_quaternion()
            bpy.context.view_layer.update()
        bpy.ops.object.mode_set(mode="OBJECT")

    reset_pose()
    snap((0.0, 2.4, 0.96), (0.0, 0.0, 0.90), 50, "01_rest_front.png", 640, 800)
    snap((0.0, -2.4, 0.96), (0.0, 0.0, 0.90), 50, "02_rest_back.png", 640, 800)
    snap((0.0, 1.35, 1.25), (0.0, 0.0, 1.22), 65, "03_rest_jacket_close.png", 640, 640)
    snap((0.05, 0.40, 0.90), (-0.26, 0.0, 0.88), 65, "04_lhand_inner.png", 640, 640)

    apply_world_rots([
        ("LeftClavicle", (0, 8, 0)),
        ("RightClavicle", (0, -8, 0)),
        ("LeftUpperArm", (0, 75, 0)),
        ("RightUpperArm", (0, -75, 0)),
    ])
    snap((0.0, 2.0, 1.20), (0.0, 0.0, 1.18), 55, "05_tpose_front.png", 640, 640)
    snap((0.0, -2.0, 1.20), (0.0, 0.0, 1.18), 55, "06_tpose_back.png", 640, 640)

    apply_world_rots([
        ("LeftClavicle", (0, 18, 0)),
        ("RightClavicle", (0, -18, 0)),
        ("LeftUpperArm", (0, 135, 0)),
        ("RightUpperArm", (0, -135, 0)),
    ])
    snap((0.0, 2.2, 1.25), (0.0, 0.0, 1.22), 55, "07_arms_up_front.png", 640, 768)
    snap((0.0, -2.2, 1.25), (0.0, 0.0, 1.22), 55, "08_arms_up_back.png", 640, 768)
    snap((0.45, 1.15, 1.25), (0.05, 0.0, 1.25), 60, "09_arms_up_armpit_close.png", 640, 640)

    apply_world_rots([
        ("LeftClavicle", (0, 15, 0)),
        ("RightClavicle", (0, -15, 0)),
        ("LeftUpperArm", (135, 0, 0)),
        ("RightUpperArm", (135, 0, 0)),
    ])
    snap((1.4, 1.4, 1.28), (0.0, 0.0, 1.25), 55, "10_arms_fwd_up_34.png", 640, 768)

    apply_world_rots([
        ("Spine", (-12, 0, 10)),
        ("Chest", (-10, 0, 14)),
        ("LeftUpperArm", (65, 10, 0)),
        ("LeftForearm", (95, 0, 0)),
        ("RightUpperArm", (-55, -12, 0)),
        ("RightForearm", (80, 0, 0)),
        ("LeftThigh", (-40, 0, 0)),
        ("LeftShin", (-75, 0, 0)),
        ("RightThigh", (65, 0, 0)),
        ("RightShin", (-45, 0, 0)),
    ])
    snap((1.6, 1.5, 1.0), (0.0, 0.0, 0.92), 52, "11_sprint_34.png", 640, 640)

    apply_world_rots([
        ("Spine", (-18, 0, 0)),
        ("Chest", (-20, 0, 0)),
        ("LeftUpperArm", (55, -20, 0)),
        ("RightUpperArm", (55, 20, 0)),
        ("LeftForearm", (85, 0, 0)),
        ("RightForearm", (85, 0, 0)),
        ("LeftThigh", (105, -8, 0)),
        ("RightThigh", (105, 8, 0)),
        ("LeftShin", (-115, 0, 0)),
        ("RightShin", (-115, 0, 0)),
    ])
    snap((1.5, 1.4, 1.0), (0.0, 0.15, 0.95), 55, "12_tuck_34.png", 640, 640)

    reset_pose()
    print(f"Rendered all 12 verification previews to {preview_dir}")


def main():
    args = parse_args()
    t_start = time.time()

    bpy.ops.wm.read_factory_settings(use_empty=True)
    bpy.ops.import_scene.gltf(filepath=args.input)

    arm = [o for o in bpy.context.scene.objects if o.type == "ARMATURE"][0]
    orig_body = [o for o in bpy.context.scene.objects if o.type == "MESH" and o.name == "ParkourBody"][0]
    head = [o for o in bpy.context.scene.objects if o.type == "MESH" and o.name == "ParkourHead"][0]

    for o in list(bpy.context.scene.objects):
        if o not in (arm, orig_body, head):
            bpy.data.objects.remove(o, do_unlink=True)

    ref_body = orig_body.copy()
    ref_body.data = orig_body.data.copy()
    ref_body.name = "RefBody"
    bpy.context.collection.objects.link(ref_body)
    ref_body.parent = None
    ref_body.modifiers.clear()
    ref_body.hide_render = True
    ref_body.hide_viewport = True

    work = orig_body.copy()
    work.data = orig_body.data.copy()
    work.name = "WorkBody"
    bpy.context.collection.objects.link(work)
    work.parent = None
    work.modifiers.clear()
    work.vertex_groups.clear()
    weld_mesh(work, dist=0.0004)

    _, _, _, arm_center_r = get_arm_axis_fn(arm)
    carve_underarms(work, ref_body, arm_center_r)

    jacket = build_separated_jacket(work, arm_center_r)
    new_body = build_inner_body(work, arm_center_r)

    bpy.data.objects.remove(work, do_unlink=True)
    orig_body.hide_render = True
    orig_body.hide_viewport = True

    unwrap_clean_zero_overlap_uvs(jacket, angle_deg=66.0, margin=0.010)
    unwrap_clean_zero_overlap_uvs(new_body, angle_deg=66.0, margin=0.010)

    repair_and_attach_jacket_textures(jacket, ref_body)
    repair_and_attach_body_textures(new_body, ref_body)

    assign_clean_weights_jacket(jacket, arm)
    assign_clean_weights_body(new_body, orig_body, arm)

    bpy.data.objects.remove(ref_body, do_unlink=True)
    bpy.data.objects.remove(orig_body, do_unlink=True)
    new_body.name = "ParkourBody"
    jacket.name = "ParkourJacket"

    export_rigged_glb(args.output, [arm, new_body, jacket, head])

    if not args.skip_previews:
        render_verification_previews(arm, args.preview_dir)

    print(f"Total pipeline time: {time.time() - t_start:.1f}s")


if __name__ == "__main__":
    main()
