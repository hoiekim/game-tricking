---
name: stride-perf-and-webgl-ui
description: Profile and optimize STRIDE's GPU/shader/warehouse performance and maintain WebGL2 canvas auto-fit + independent responsive UI/button scaling. Use when investigating slow gameplay or FPS drops, editing `painterly_post.wgsl`, `painterly_toon.wgsl`, `src/environment.rs` lighting/shadows/meshes, `index.html`, `src/hud.rs`, or `src/touch_controls.rs`.
---

# GPU Performance Budgets & Responsive WebGL2 UI in STRIDE

STRIDE targets smooth 60 FPS on both native desktop and WebGL2 browsers (including 2× Retina laptops and 3× mobile phones) across a **9-zone, 10.9× (`78×82 m`) painterly warehouse**.

---

## 1. Hard Performance Budgets (Enforced by Automated Tests)

Run `cargo test --release --test shader_contracts_tests --test environment_budget_tests` after any shader or environment edit.

| Subsystem | Hard Budget / Rule | Where Enforced |
| :--- | :--- | :--- |
| **`assets/shaders/painterly_post.wgsl`** | **≤ 21 taps/px** (1 center + 4 bilinear central-diff + 16 2-ring 8-spoke Kuwahara), **0 `pow()`**, **0 `exp()`** (use `sqrt`, `c*c`, `x2*x2*sqrt(x)`). | `tests/shader_contracts_tests.rs` |
| **`assets/shaders/painterly_toon.wgsl`** | Skip triplanar Voronoi planes where `w < 0.05` (27 → 9 cells on flat walls/floors) and hoist `best_id` hash outside the 3×3 loop. | `tests/shader_contracts_tests.rs` |
| **`assets/shaders/character_smear.wgsl`** | Uniform idle double-pass clip (`is_double_pass && global_strength <= 0.001`) MUST execute **before** `skinning::skin_model`; skip `< 0.05` triplanar axes. | `tests/shader_contracts_tests.rs` |
| **`src/character.rs` idle gating** | Stationary character sets primary `global_strength = 0.0` and hides `CharacterSmearDouble` (`Visibility::Hidden`) for zero idle GPU cost. | `tests/smear_tests.rs` |
| **`src/environment.rs` shadow casters** | **≤ 260** shadow-casting entities. Mark floor slab, thin rims/mullions/trims, pallets, column feet, murals, silo rings, shadowed wing trusses, and down-sun West/North outer walls with `NotShadowCaster`. | `tests/environment_budget_tests.rs` |
| **`src/environment.rs` mesh buffers** | **≤ 260** unique `Assets<Mesh>` handles. Reuse shared `unit_cube` (`Transform::with_scale`), `RailMeshes`, and hoisted handles outside loops (never call `meshes.add(...)` inside repeated prop loops). | `tests/environment_budget_tests.rs` |
| **`src/environment.rs` PointLights** | **≤ 3** overlapping `PointLight`s at Central Main Hall spawn `(0, 1, 0)`; scope wing light ranges (`18–28 m`). | `tests/environment_budget_tests.rs` |
| **WASM (`wasm32`) shadows** | `DirectionalLightShadowMap { size: 1024 }` + `num_cascades: 3` (`maximum_distance: 62.0`) on `wasm32` (-81% shadow texels vs desktop `2048² × 4 / 92 m`). | `src/main.rs`, `src/environment.rs` |
| **Simulation `real_dt` clamp & telemetry** | Clamp interactive `real_dt` to `1.0 / 30.0` (max 4 Rapier 120 Hz substeps/frame to avoid low-FPS spiral). Press **`[F3]`** for live EMA-smoothed `FPS (ms)` readout. | `src/main.rs`, `src/hud.rs` |

---

## 2. Screen Auto-Fit & Independent UI Button Scaling Rules

### Never Break `fit_canvas_to_parent`
- Keep `fit_canvas_to_parent: true` in `src/main.rs` and `width: 100% !important; height: 100% !important;` on `#game-canvas` inside `#game-container` (`100vw × 100dvh`) in `index.html`.
- **NEVER call `window.resolution.set_scale_factor_override(...)` on `wasm32`.** In Bevy 0.15 (`bevy_winit/src/system.rs`), changing `scale_factor_override` calls `winit_window.request_inner_size(...)`, which overwrites `width: 100%; height: 100%` with fixed smaller CSS pixel dimensions (75% on 2× Retina, 50% on 3× phones) and breaks live window resizing.

### Keep HUD Scaling Separate from Interactive Button Scaling
- **HUD (`UiScale`)**: Driven by `compute_responsive_ui_and_button_scales(logical_w, logical_h, user_btn_scale)` in `src/hud.rs` — stays `1.0` on desktop (`>= 960×540`) and compacts smoothly down to `0.55` on narrow/short screens so top pills, center banner, and modals never overlap or clip.
- **Interactive UI Buttons (`ui_button_scale`)**: Touch limb pad, virtual thumbstick, GET UP button, and Config cog button scale **independently** via `btn_node_mult = eff_btn_css / hud_scale` in `update_responsive_ui_scale_system` (`src/touch_controls.rs`), with user-adjustable **`BTN -` / `BTN +`** (`70%–150%`) inside the Config modal.
  - Because `eff_btn_css` is compensated by `1 / hud_scale` (and safely capped so left joystick + right 3×4 limb pad never collide horizontally), shrinking HUD on mobile landscape/portrait **never** crushes touch buttons into tiny targets.
- **Hit-testing & thumbstick offset math**:
  - `GlobalTransform.translation()` and `ComputedNode.size()` are in physical pixels (`logical * scale_factor * ui_scale`), matching `cursor_position() * scale_factor` and `touch.position() * scale_factor`.
  - When converting a physical pixel offset back into a Bevy `Node` `Val::Px` (like the thumbstick knob), ALWAYS use `physical_to_ui_logical_offset(offset_phys, scale_factor, ui_scale)` (dividing by `scale_factor * ui_scale`, NOT just `scale_factor`).

---

## 3. Performance & Visual Parity Verification Workflow

1. **Automated budget, UI & WASM checks**:
   ```bash
   cargo test --release --lib hud::tests touch_controls::tests -- --nocapture
   cargo test --release --test shader_contracts_tests --test environment_budget_tests -- --nocapture
   cargo check --target wasm32-unknown-unknown
   ```
2. **Timed render & visual parity check** (compare wall-clock time and inspect frames directly via `view_file`):
   ```bash
   cargo build --release --bin game_tricking
   time env CARGO_MANIFEST_DIR=$PWD WGPU_BACKEND=vulkan xvfb-run -a \
     ./target/release/game_tricking --capture-demo /tmp/perf_verify
   ```
   Confirm `00b_character_closeup.png`, `01_warehouse_establishing.png`, and `02_cartfull_handplant.png` preserve sunlit diagonal roof-truss/column shadows, planar Kuwahara brushwork, grounded contact shadows, and clean idle/action silhouettes with zero visual regression.
