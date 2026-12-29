---
name: stride-lookdev-and-camera
description: Edit and visually verify STRIDE's Bevy 0.15 painterly shaders, lighting, warehouse environment, kinetic VFX trails, HUD, and 3D camera systems (head-orbit, chase swing, wall/obstacle avoidance, and inversion roll). Use when tuning visuals, shaders, environment props, camera behavior, or WebAssembly WebGL2 rendering parity.
---

# Lookdev, Warehouse Environment, and Camera Visual QA in STRIDE

STRIDE renders on **Bevy 0.15** across both **native desktop (Vulkan/Metal/DX12)** and **WebAssembly (`wasm32` WebGL2 via Trunk)**. Every visual or camera change must be verified on real rendered frames—not just compilation.

---

## 1. Key Modules

- **Painterly Shader & Materials**: `assets/shaders/painterly_toon.wgsl`, `src/shaders.rs` (`PainterlyMaterial`, `character_stylized_pbr_mat`, procedural PBR textures)
- **Warehouse Geometry & Colliders**: `src/environment.rs` (visuals) & `ParkourWorld::build_environment_colliders` in `src/physics.rs` (exact 1:1 collider parity—never move an obstacle mesh without moving its collider!)
- **Character VFX & Contact Shadow**: `src/character.rs` (`ContactShadow`, `MotionTrailOrb`, `VfxParticle`, wind ribbons)
- **Camera Systems**:
  - `src/main.rs` (`camera_follow_system`, head-centered pivot, head-turn pan, presets)
  - `src/chase_camera.rs` (camera swinging behind character without steering feedback loop)
  - `src/camera_room.rs` (wall/column/container collision avoidance keeping head & chest unoccluded)
  - `src/inversion_camera.rs` (`INV CAM [V]` single-direction roll through inversions)

---

## 2. Engine Traps (Bevy 0.15 + WebGL2 WASM)

1. **No coplanar faces (anti-z-fighting)**: Mobile WebGL2 depth buffers flicker aggressively. Keep recessed bays, mullions, and floor court markings offset by at least `>= 0.01 m` (see `docs/ARCHITECTURE.md` §4).
2. **WASM WebGL2 parity**: Native enables HDR + Bloom; `wasm32` uses `Msaa::Off` and non-HDR for Safari/Chrome compatibility. Avoid WGSL features or render targets unsupported in WebGL2 (`bevy_pbr` forward path, `@group(2) @binding(100)` uniform layout). Always verify compilation with:
   ```bash
   cargo check --target wasm32-unknown-unknown
   # or: trunk build --release
   ```
3. **Never use `WGPU_BACKEND=gl` on Linux headless**: Bloom's `Rg11b10Ufloat` target requires Vulkan (`WGPU_BACKEND=vulkan` with `mesa-vulkan-drivers` + `xvfb-run`).
4. **Collider/visual 1:1 sync**: If you add or shift any warehouse ramp, crate, rail, pallet, barrel, or container in `src/environment.rs`, update `build_environment_colliders` in `src/physics.rs` and run `cargo test --test obstacle_tests --test camera_room_tests`.

---

## 3. Target-vs-Live Visual Iteration Loop

For shader, lighting, environment, or VFX changes:

1. **Capture the baseline first** so you can compare before vs after side-by-side:
   ```bash
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     cargo run --release -- --capture-demo /tmp/lookdev_before
   ```
2. **Apply the edit** to `painterly_toon.wgsl`, `src/shaders.rs`, `src/environment.rs`, or `src/character.rs`.
3. **Capture the updated hero & scenario shots**:
   ```bash
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     cargo run --release -- --capture-demo /tmp/lookdev_after
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     cargo run --release -- --capture-scenarios /tmp/lookdev_scenarios
   ```
4. **Inspect every frame directly (`view_file`)**—compare `/tmp/lookdev_before` vs `/tmp/lookdev_after` on:
   - **Figure-ground contrast**: Character silhouette pops cleanly against sunlit warehouse walls, shadows, and graffiti bays.
   - **Toon bands & rim light**: Clean cel transitions, readable facial features in `00b_character_closeup.png`, no washed-out bloom or blown highlights.
   - **Surface artifacts**: Zero z-fighting on walls/mullions/court lines, clean contact shadow grounding, no detached or oversized trail orbs.

---

## 4. Camera Verification Workflow

After editing `chase_camera.rs`, `camera_room.rs`, `inversion_camera.rs`, or `camera_follow_system`:

1. **Run all camera test suites**:
   ```bash
   cargo test --test chase_camera_tests --test camera_room_tests --test inversion_camera_tests -- --nocapture
   ```
2. **Run motion-guard camera scenes**:
   ```bash
   WGPU_BACKEND=vulkan cargo motion-guard camera-side-key
   ```
3. **Capture player-camera review clips and inspect contact sheets** (via **`stride-visual-qa`**):
   ```bash
   # Steering & chase swing
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     cargo run --release -- --capture-steer-video /tmp/cam_steer

   # Tight spaces near walls, columns & containers
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     cargo run --release -- --capture-steer-video /tmp/cam_room --obstacles

   # Inversion roll (`INV CAM`)
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     cargo run --release -- --capture-demo-video /tmp/cam_inv --inversion-review
   ```
4. **Tile frames with `extract_sheets.py png-dir` and inspect visually**: verify the head stays inside the frame, no wall/column enters the near plane, no camera pop/oscillation, and inversion roll completes one smooth turn without reversing mid-flip.
