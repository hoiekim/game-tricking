---
name: stride-lookdev-and-camera
description: Edit and visually verify STRIDE's Bevy 0.15 painterly shaders, lighting, 9-zone warehouse environment, HUD, and 3D camera systems (head-orbit, chase swing, wall/obstacle avoidance, and inversion roll). Use when tuning visuals, shaders, environment props, camera behavior, or WebAssembly WebGL2 rendering parity.
---

# Lookdev, Warehouse Environment, and Camera Visual QA in STRIDE

STRIDE renders on **Bevy 0.15** across both **native desktop (Vulkan/Metal/DX12)** and **WebAssembly (`wasm32` WebGL2 via Trunk)**. Every visual or camera change must be verified on real rendered frames—not just compilation.

> For 3D skinned-mesh wax-crayon / oil-pastel smears and 3D doubling ("multiples"), also load **`stride-stylized-vfx-smear`**.
> For GPU/shadow/draw-call budgets, FPS tuning, and responsive WebGL2/UI button scaling, also load **`stride-perf-and-webgl-ui`**.

---

## 1. Key Modules

- **Painterly World Shader, Far Shadow Map & Materials**: `assets/shaders/painterly_toon.wgsl`, `src/shaders.rs` (`PainterlyMaterial`, `FarShadowUniform` on `@group(2) @binding(101..103)`, `character_smear_pbr_mat`, procedural gouache textures), `src/far_shadow.rs` (baked coarse static far warehouse shadow map preventing shadow distance cutoff on WebGL2 & native)
- **Full-Screen Anisotropic Kuwahara Post-Process**: `assets/shaders/painterly_post.wgsl`, `src/painterly_post.rs` (21-tap `pow()`/`exp()`-free perceptual Kuwahara)
- **Character Smear & 3D Doubling Shader**: `assets/shaders/character_smear.wgsl`, `src/character.rs` (`CharacterSmearMaterial`, paired `CharacterSmearDouble`, `ContactShadow`, `VfxParticle`)
- **9-Zone 10.9× Warehouse Geometry & Colliders**: `src/environment.rs` (visuals, ~225 primary shadow casters, shared `Handle<Mesh>` pools) & `ParkourWorld::build_environment_colliders` in `src/physics.rs` (exact 1:1 collider parity—never move an obstacle mesh without moving its collider!)
- **Camera Systems**:
  - `src/main.rs` (`camera_follow_system`, head-centered pivot, head-turn pan, presets)
  - `src/chase_camera.rs` (camera swinging behind character without steering feedback loop)
  - `src/camera_room.rs` (wall/column/container collision avoidance keeping head & chest unoccluded)
  - `src/inversion_camera.rs` (`INV CAM [V]` single-direction roll through inversions)

---

## 2. Engine Traps (Bevy 0.15 + WebGL2 WASM)

1. **No coplanar faces (anti-z-fighting)**: Mobile WebGL2 depth buffers flicker aggressively. Keep recessed bays, mullions, and floor court markings offset by at least `>= 0.01 m` (see `docs/ARCHITECTURE.md` §4).
2. **Never call `set_scale_factor_override` with `fit_canvas_to_parent: true` on WASM**: In Bevy 0.15 (`bevy_winit/src/system.rs`), setting `scale_factor_override` triggers `winit_window.request_inner_size(...)`, overwriting the canvas's inline `width: 100%; height: 100%` with fixed smaller CSS pixels (shrinking the game to 50–75% of screen on Retina/mobile). Keep `fit_canvas_to_parent: true` untouched and scale HUD/buttons via `UiScale` + `ui_button_scale`.
3. **WASM WebGL2 parity**: Native enables HDR + Bloom (`2048² × 4` shadow cascades); `wasm32` uses `Msaa::Off`, non-HDR, and `1024² × 3` cascades (`62 m`) blended cleanly into the baked static far shadow map (`src/far_shadow.rs`). Keep `@group(2) @binding(100..103)` uniform/texture layouts WebGL2-safe and verify with:
   ```bash
   cargo check --target wasm32-unknown-unknown
   # or: trunk build --release
   ```
4. **Never use `WGPU_BACKEND=gl` on Linux headless**: Bloom's `Rg11b10Ufloat` target requires Vulkan (`WGPU_BACKEND=vulkan` with `mesa-vulkan-drivers` + `xvfb-run`).
5. **Direct binary capture pattern (avoids recompile overhead & timeouts)**: Always set `CARGO_MANIFEST_DIR=$PWD` when running `target/release/game_tricking` directly so Bevy locates `assets/`, and run `--capture-demo` (stills) and `--capture-demo-video` (216 frames) in separate commands.
6. **Collider/visual 1:1 sync & GPU budgets**: If you add or shift any warehouse ramp, crate, rail, pallet, barrel, or container in `src/environment.rs`, update `build_environment_colliders` in `src/physics.rs` and run:
   ```bash
   cargo test --release --test obstacle_tests --test camera_room_tests --test environment_budget_tests --test shader_contracts_tests
   ```
7. **Multi-mesh skinned character (`assets/models/character_rigged.glb`)**: The character comprises 3 skinned primitives under `ParkourArmature` (`ParkourBody`, `ParkourJacket`, `ParkourHead`) with clean charcoal fingerless gloves and warm skin hands (prior coral-red cargo-pants bleed on palms/forearms was fixed). Any red/orange tint appearing on hands or forearms now indicates a real shader or texture regression.

---

## 3. Target-vs-Live Visual Iteration Loop

For shader, lighting, environment, or VFX changes:

1. **Build once and capture the baseline first** so you can compare before vs after side-by-side:
   ```bash
   cargo build --release --bin game_tricking
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     ./target/release/game_tricking --capture-demo /tmp/lookdev_before
   ```
2. **Apply the edit** to `painterly_toon.wgsl`, `painterly_post.wgsl`, `character_smear.wgsl`, `src/shaders.rs`, `src/environment.rs`, or `src/character.rs`.
3. **Capture the updated hero & scenario shots**:
   ```bash
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     ./target/release/game_tricking --capture-demo /tmp/lookdev_after
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     ./target/release/game_tricking --capture-scenarios /tmp/lookdev_scenarios
   ```
4. **Inspect every frame directly (`view_file`)**—compare `/tmp/lookdev_before` vs `/tmp/lookdev_after` on:
   - **Figure-ground contrast**: Character silhouette pops cleanly against sunlit warehouse walls, shadows, and graffiti bays.
   - **Painterly gouache & rim light**: Clean planar value grouping, readable facial features in `00b_character_closeup.png`, zero washed-out bloom or blown highlights.
   - **Surface & shadow fidelity**: Zero z-fighting on walls/mullions/court lines, crisp diagonal structural truss & column shadows, solid grounded hands/feet, zero idle smear/double artifacts.

---

## 4. Camera Verification Workflow

After editing `chase_camera.rs`, `camera_room.rs`, `inversion_camera.rs`, or `camera_follow_system`:

1. **Run all camera test suites**:
   ```bash
   cargo test --release --test chase_camera_tests --test camera_room_tests --test inversion_camera_tests -- --nocapture
   ```
2. **Run motion-guard camera scenes**:
   ```bash
   WGPU_BACKEND=vulkan cargo motion-guard camera-side-key
   ```
3. **Capture player-camera review clips and inspect contact sheets** (via **`stride-visual-qa`**):
   ```bash
   # Steering & chase swing
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     ./target/release/game_tricking --capture-steer-video /tmp/cam_steer

   # Tight spaces near walls, columns & containers
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     ./target/release/game_tricking --capture-steer-video /tmp/cam_room --obstacles

   # Inversion roll (`INV CAM`)
   WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
     ./target/release/game_tricking --capture-demo-video /tmp/cam_inv --inversion-review
   ```
4. **Tile frames with `extract_sheets.py png-dir` and inspect visually**: verify the head stays inside the frame, no wall/column enters the near plane, no camera pop/oscillation, and inversion roll completes one smooth turn without reversing mid-flip.
