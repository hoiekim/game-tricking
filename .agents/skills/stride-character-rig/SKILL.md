---
name: stride-character-rig
description: Build, edit, re-rig, swap, or validate the 3D character mesh and 21-bone glTF skeleton (`assets/models/character_rigged.glb`) for STRIDE. Use when changing character art, rigging a new model in Blender or any other 3D tool, fixing skinning/clipping deformations, or refreshing `assets/mocap/get_up.csv` after changing character proportions.
---

# Character Mesh, 21-Bone Rig, and GLB Contract for STRIDE

You may sculpt, generate, or rig a character in **any tool** (Blender, Hunyuan3D/TRELLIS + Blender, Meshy, Maya, Mixamo-retargeted, etc.). STRIDE's runtime (`src/character.rs`) only requires that `assets/models/character_rigged.glb` satisfies the **21-bone glTF contract** below.

> **Important:** Do **not** author locomotion or trick keyframe animations inside the `.glb`. STRIDE drives all 21 bones at runtime from Rapier 3D physics, `subconscious.rs`, `foot_lock.rs`, `gait_profile.rs`, `run_edits.csv`, `.trick` programs, and `assets/mocap/get_up.csv`.

---

## 1. Runtime GLB Contract (`src/character.rs`)

1. **Asset path & scene**: Valid glTF 2.0 binary at `assets/models/character_rigged.glb`, loaded as `models/character_rigged.glb#Scene0`.
2. **All 21 exact `RigBone` node names & hierarchy** (`setup_rigged_character_system` waits until all 21 are found):
   - Core: `Pelvis` → `Spine` → `Chest` → `Neck` → `Head`
   - Left arm: `Chest` → `LeftClavicle` → `LeftUpperArm` → `LeftForearm` → `LeftHand`
   - Right arm: `Chest` → `RightClavicle` → `RightUpperArm` → `RightForearm` → `RightHand`
   - Left leg: `Pelvis` → `LeftThigh` → `LeftShin` → `LeftFoot` → `LeftToe`
   - Right leg: `Pelvis` → `RightThigh` → `RightShin` → `RightFoot` → `RightToe`
3. **Coordinate frame & scale**:
   - Upright, **`+Y` up**, **facing `-Z`**, feet flush at **`Y = 0.0`**, pelvis joint near **`~0.92 m`** (matching the Rapier ragdoll dimensions in `src/physics.rs`).
4. **Bind pose offset (`apose_rest_offset` in `src/character.rs`)**:
   - Currently expects a **~20° A-pose** (`±11°` upper arm, `±4°` forearm). If your new rig is exported in a T-pose or steeper A-pose, update `apose_rest_offset` so idle arms hang naturally without pinching the torso/sleeves.
5. **Skinned mesh attributes & multi-mesh garments**: Every deformed mesh primitive must carry `JOINTS_0` and `WEIGHTS_0` with normalized weights and zero unweighted vertices. Separating garments into distinct mesh primitives under `ParkourArmature` (e.g., `ParkourBody` + `ParkourJacket` + `ParkourHead`) works out of the box—`src/character.rs` automatically discovers and upgrades all skinned primitives that carry a `base_color_texture` to `CharacterSmearMaterial` + `CharacterSmearDouble`.

---

## 2. Existing Headless Blender Scripts in This Repo

- [`scripts/build_aaa_character.py`](../../../scripts/build_aaa_character.py): Full headless Blender 4.0+ assembly (body + bust sculpt fusion, multi-view UV projection, Cycles normal/AO/PBR baking, 21-bone rig, preview renders).
- [`scripts/rig_character.py`](../../../scripts/rig_character.py): Lighter single-mesh headless Blender rigging + outline + preview utility.
- [`scripts/improve_character_model.py`](../../../scripts/improve_character_model.py): Reproducible garment-separation, zero-overlap UV/PBR bake, texture cleanup, and 21-bone re-rigging pipeline (carves fused underarms, separates `ParkourJacket` with inner lining/rims from `ParkourBody`, removes cross-limb color bleed, and preserves exact `ParkourArmature` rest transforms). Run against an **unseparated** source GLB (do not double-process an already-separated output).

```bash
blender -b --python scripts/improve_character_model.py -- \
    --input /path/to/unseparated_character.glb \
    --output assets/models/character_rigged.glb \
    --preview-dir /tmp/rig_previews
```

---

## 3. Garment Separation, Weighting & UV Pitfalls (AI-Generated / Fused Meshes)

1. **Do not rely on `ARMATURE_AUTO` for jackets or tight joints:**
   - Automatic heat weights bridge narrow gaps between sleeves and torso (creating flying-squirrel underarm bat-wings and pulling jacket hems upward) and leak `LeftThigh`/`RightThigh` weights above the hip pivot onto the rear belt/waistband (creating a sharp lower-back spike in deep tucks).
   - Instead, separate sleeves/garments cleanly with smooth anatomical cutters, assign weights via **strict topological / connected-island partitioning** with localized Laplacian smoothing around the armhole, elbow, and hip, and smoothly attenuate thigh weights to `0` into `Pelvis` above the hip socket (`z ≈ 0.87..0.93 m`).
2. **Zero-overlap UVs + reference bake:**
   - Partial manual `ANGLE_BASED` seam cuts easily fold/overlap UVs on modified meshes. Prefer zero-overlap `bpy.ops.uv.smart_project` on welded separated meshes, then bake `BaseColor`, `MR`, `Normal`, and `AO` from the original unmodified reference mesh via Cycles.
3. **Scope texture repairs by island & measured Z-bounds:**
   - Measure exact garment seam heights in Blender before cutting or color-correcting (e.g., true sleeve cuff bottom vs. bare wrist, true back waistband hem vs. underside ledge).
   - Tag disconnected limbs (such as forearm+hand islands tucked inside cuffs) by connected component so color-cleanup masks never overwrite nearby cargo pockets, belts, or bare skin.
4. **Headless Linux Blender notes:**
   - Ubuntu's system `blender` uses `/usr/bin/python3` (`python3-numpy`, `python3-scipy`, `python3-pil` via `apt`) and is compiled **without OpenImageDenoiser** (`scene.cycles.use_denoising = False`).
   - For animated before/after or 360° turnaround review videos, **`BLENDER_EEVEE` under `xvfb-run`** (`taa_render_samples = 8`) produces noise-free renders much faster than low-sample CPU Cycles.

---

## 4. Automated Validation Gate (Run Before Putting Any `.glb` Into Bevy)

### Step A: Run the zero-dependency GLB contract checker
```bash
python3 .agents/skills/stride-character-rig/scripts/validate_glb_rig.py assets/models/character_rigged.glb
```
This verifies:
- glTF 2.0 binary integrity, `#Scene0`, and skinning attributes (`JOINTS_0`, `WEIGHTS_0`)
- All 21 `RigBone` names present in both the scene graph and skin `joints`
- Exact parent-child hierarchy matching `RigBone::parent`
- Mesh height, floor alignment (`min_y ≈ 0.0`), and `Pelvis` world height (`~0.80–1.05 m`)

### Step B: Extreme-Pose Deformation Check (in Bevy or Blender)
Static bind poses hide skinning bugs. Always inspect the deformed mesh across STRIDE's hardest anatomical extremes:
1. **Overhead arms** (`ARMS UP`, ~150° shoulder lift — check shoulder pinch, underarm webbing, back hem, and cuffs)
2. **Tight aerial tuck** (knees ~125°, hips ~110°, arms wrapped — check rear belt/hip spike, thigh/jacket, and elbow/chest clipping)
3. **Cart-Full hand-plant / straddle split** (inverted torso, wide leg split, wrists on floor)
4. **Deep landing squat & sprint heel-kick** (ankle roll, heel lift, knee bend, and sleeve cuff clearance)

Quickest Bevy verification (renders the actual runtime skin + painterly shader):
```bash
WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
  cargo run --release -- --capture-demo /tmp/rig_demo
WGPU_BACKEND=vulkan cargo motion-guard stand jog cart-full back-flip --out /tmp/rig_guard
```
Open `/tmp/rig_demo/00_character_front.png`, `00b_character_closeup.png`, `02_cartfull_handplant.png`, `04_corkscrew_apex.png` and inspect the 3D game panels via **`stride-visual-qa`**.

---

## 5. Refreshing `get_up.csv` When Proportions or Silhouette Change

`assets/mocap/get_up.csv` embeds the character's rest bone offsets and floor-contact skin vertices (read by `src/get_up.rs`). If you preserve the exact 21 bone rest transforms of `ParkourArmature`, `get_up.csv` and all 47 `motion-guard` scenes stay unchanged. If you change limb lengths, foot height, or character silhouette significantly:

1. Re-bake get-up mocap against the new `assets/models/character_rigged.glb`:
   ```bash
   python3 scripts/bake_mocap_get_up.py <path/to/cmu-mocap/data> assets/mocap/get_up.csv
   ```
2. Verify floor contact and smooth rise across all 3 get-up scenes:
   ```bash
   cargo test --test falling_tests -- --nocapture
   WGPU_BACKEND=vulkan cargo motion-guard getup-back getup-front getup-side
   ```
3. Visually inspect the 3D game panel (`sheets/<scene>.png` directly, or `extract_sheets.py --band game` / `--band full`—avoid `--band game-now` on `SAME` scenes, where the right half is blank) to ensure hands, knees, and feet rest on the floor without sinking or floating.
