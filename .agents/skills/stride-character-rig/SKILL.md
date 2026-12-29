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
5. **Skinned mesh attributes**: Every deformed mesh primitive must carry `JOINTS_0` and `WEIGHTS_0` with normalized weights and zero unweighted vertices.

---

## 2. Existing Headless Blender Scripts in This Repo

- [`scripts/build_aaa_character.py`](../../../scripts/build_aaa_character.py): Full headless Blender 4.0+ assembly (body + bust sculpt fusion, multi-view UV projection, Cycles normal/AO/PBR baking, 21-bone rig, preview renders).
- [`scripts/rig_character.py`](../../../scripts/rig_character.py): Lighter single-mesh headless Blender rigging + outline + preview utility.

```bash
blender -b --python scripts/rig_character.py -- \
    --input assets/models/character_raw_hq.glb \
    --output assets/models/character_rigged.glb \
    --preview-dir /tmp/rig_previews
```

---

## 3. Automated Validation Gate (Run Before Putting Any `.glb` Into Bevy)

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
1. **Overhead arms** (`ARMS UP`, ~150° shoulder lift — check shoulder pinch and armpit tear)
2. **Tight aerial tuck** (knees ~125°, hips ~110°, arms wrapped — check thigh/jacket and elbow/chest clipping)
3. **Cart-Full hand-plant / straddle split** (inverted torso, wide leg split, wrists on floor)
4. **Deep landing squat & sprint heel-kick** (ankle roll, heel lift, knee bend silhouette)

Quickest Bevy verification (renders the actual runtime skin + painterly shader):
```bash
WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
  cargo run --release -- --capture-demo /tmp/rig_demo
WGPU_BACKEND=vulkan cargo motion-guard stand jog cart-full back-flip --out /tmp/rig_guard
```
Open `/tmp/rig_demo/00_character_front.png`, `00b_character_closeup.png`, `02_cartfull_handplant.png`, `04_corkscrew_apex.png` and inspect the 3D game panels via **`stride-visual-qa`**.

---

## 4. Refreshing `get_up.csv` When Proportions or Silhouette Change

`assets/mocap/get_up.csv` embeds the character's rest bone offsets and floor-contact skin vertices (read by `src/get_up.rs`). If you change limb lengths, foot height, or character silhouette significantly:

1. Re-bake get-up mocap against the new `assets/models/character_rigged.glb`:
   ```bash
   python3 scripts/bake_mocap_get_up.py <path/to/cmu-mocap/data> assets/mocap/get_up.csv
   ```
2. Verify floor contact and smooth rise across all 3 get-up scenes:
   ```bash
   cargo test --test falling_tests -- --nocapture
   WGPU_BACKEND=vulkan cargo motion-guard getup-back getup-front getup-side
   ```
3. Visually inspect the 3D game panel (`--band game-now`) to ensure hands, knees, and feet rest on the floor without sinking or floating.
