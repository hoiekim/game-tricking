---
name: stride-stylized-vfx-smear
description: Edit, tune, or audit STRIDE's 21-bone opaque 3D skinned-mesh ultra-coarse smudged wax-crayon / oil-pastel smears, asymmetric blunt crown wakes, Arcane-style 3D doubling ("multiples"), and slow-motion pose history. Use whenever modifying `assets/shaders/character_smear.wgsl`, `src/character.rs` smear/double uniforms, `src/shaders.rs` (`CharacterSmearMaterial`), or `FullBodySmearHistory` in `src/physics.rs`.
---
# Stylized 3D Skinned-Mesh Wax-Crayon Smear & Doubling ("Multiples") in STRIDE

STRIDE does **not** fake motion smears with translucent ribbons or blurry post-process overlays. It physically deforms the character's own 56.5k-vertex 21-bone skinned mesh in 3D space along each bone's curved quadratic Bezier trajectory (`P_now -> P_mid -> P_old` past wake + shorter velocity-predicted `P_now -> P_fut_mid -> P_fut_far` leading stroke) into **ultra-coarse smudged wax-crayon / oil-pastel strokes**, paired with a second `CharacterSmearDouble` mesh for crisp Fortiche/*Arcane*-style 3D doubling.

---

## 1. Non-Negotiable Art & Technical Contracts

1. **Zero transparency (`AlphaMode::Mask(0.5)`)**:
   - Both the primary character mesh and `CharacterSmearDouble` MUST stay 100% opaque matte oil pastel with hard-cutout `discard` edges (`double_sided: true`, `cull_mode: None`).
   - **Never** use `AlphaMode::Blend`, semi-transparent ghost trails, or screen-space wet-paint pixel smashing in `painterly_post.wgsl` (explicitly rejected by user art direction).
2. **Shadow-honest pastel lighting + zero-PBR fast path (zero neon shadow glitches)**:
   - **Never** overwrite Bevy's real PBR shadow output with unshadowed `true_albedo * 1.14` — doing so makes shadowed limbs flash neon orange/yellow next to dark shadowed cloth.
   - Always derive `shadow_honest_pastel` strictly from real shadow irradiance (`shadows::fetch_directional_shadow` directly on `full_pastel_fast` smear/double pixels, bypassing 27-cell Voronoi + full `apply_pbr_lighting` GGX/point-light loops for ~5× WebGL2 fillrate, and PBR `shadow_factor` on narrow root transitions).
3. **Strict interior back-face & front-face bleed guards (`!is_front` discard)**:
   - Because `cull_mode: None` (`double_sided: true`), any cutout hole on the back of the hair or jacket will otherwise reveal the hollow **inside back-face (`!is_front`) of the character's face or front graphic T-shirt** when running or spinning away from the camera.
   - Always `discard` interior back-faces (`!is_front`) on `is_face_bind`, `is_front_torso_bind`, and un-stretched core vertices (`pull_dist < 0.085`), using **`-vertex.position.z` / `-in.smear_bind.z`** because `character_rigged.glb` faces `-Z` in bind pose. Lock `is_front_head` **100%** in the primary vertex pass so the live face never smears, keep the **doubled head completely uncut** in `is_double_pass` (never discard front or back halves of the head), and shade `doubled_face_mask` with a vague, featureless smooth-ellipsoid contour (no eyes or mouth) while keeping `side_gate` disciplined (`>= 0.42` limbs, `>= 0.52` torso/head).
   - **Never use RGB `is_skin` to mask smear grain**: the yellow bomber jacket and orange-red cargo pants trip RGB skin heuristics and silently suppress 50–78% of garment crayon texture. Always use bind-pose coordinates (`in.smear_bind`) for `is_face_bind`.
4. **Texture-driven variable-width perpendicular rainbow crayon bands (uniform along motion)**:
   - Every smear streak MUST hold **one clean, unbroken crayon color along the moving direction** (never mottled 2D interior camo noise) while stepping cleanly across analogous pastel rainbow bands **perpendicular to the moving direction**.
   - Lock the perpendicular coordinate `u_origin` in `@vertex` BEFORE Bezier stretching (`dot(world_pos - view.world_position, across_ws)` packed into `@location(9) smear_bind.w` — keep custom varyings at 2 `vec4` slots) and warp it through the strictly monotonic 1D domain warp `warp_variable_bands(x)` (`d/dx ∈ [0.32, 1.68]`) for organic wide/medium/narrow band widths.
   - **Zero hardcoded body-zone colors**: derive `smudged_pastel_albedo(tex_smudged, rainbow_t)` directly from `pbr_bindings::base_color_texture` (3-tap diagonal `textureSampleLevel` UV smudge on active smear/double pixels only) rotated into analogous bands via `rotate_hue_rgb` so sneakers, teal socks, bare shins, charcoal cuffs, pants, jacket, gloves, and hair (or any future rig/texture) follow exact textures automatically.
   - Keep 2-octave ultra-coarse `cold_press_paper_tooth(in.position.xy)` (~14 px + ~6.5 px, Kuwahara-resilient) **strictly inside outer crumbling cutout branches** so solid character and inner core pixels pay 0 noise cost.
5. **Asymmetric momentum, blunt 1D limb-axis crown bars & WebGL2 perf contracts**:
   - Future velocity-predicted lead stays ~34–38% of past wake (`age_fut_far = 22 ms` vs `age_old = 64 ms`; `max_d_fut = 0.36 * max_d`) and clamps `pos_f.y >= (telem.ground_y + 0.02).min(pos_now.y)`.
   - Keep vertex crown modulation strictly along the front/back-invariant 1D `limb_axis` (`vertex.position.y` on legs/torso, radial arm axis on arms, with left/right phase offset) shaped into terraced blunt chisel-tip pastel bars with gentle radial taper (`0.24 / 0.038`).
   - Keep `vertex()` free of 4× `mat4x4` temporaries by using zero-weight-skipping `transform_delta_*` helpers, early-outing before UBO reads on slow/planted/face vertices, and lazily reading only the active hemisphere's midpoint matrix. Keep `character_smear.wgsl` 100% `pow()`-free, `sin()`-free in `hash22`, and `best_cell`-hoisted in `voronoi_brush_plane`.
   - Keep inner limb core pinhole-free (`base_cut_t = select(0.50, 0.56, is_body_or_head)`, `min_cut_dist >= 0.075 m`) and compute `u_screen` + `fwidth(u_screen)` in **uniform control flow** at the top of `@fragment` for Nyquist-safe WebGL2 Naga validation.
6. **Zero-extra-pipeline 3D doubling ("multiples") with synchronized bar phase**:
   - `CharacterSmearDouble` shares `Mesh3d` + `SkinnedMesh` + `NotShadowCaster`, strips unused normal/MR/AO textures (since it always takes `full_pastel_fast`), and activates Double-Echo mode via negative `smear_params.w < 0.0`.
   - **Never** per-vertex NDC-clip inactive vertices — only clip on the **uniform** idle condition (`is_double_pass && global_strength <= 0.001`) **above** `skinning::skin_model`, and discard slow vertices immediately at the top of `@fragment` (`is_double_pass && smear_s < 0.24`).
   - Keep `CharacterSmearDouble` on the **exact same `warp_variable_bands` phase (`+ 1.7`) and shared `screen_tooth`** as the primary pass so open dry-paper skip channels align through both passes instead of being plugged from behind.
   - Keep central torso (`Pelvis`, `Spine`, `Chest`, `Neck`, `Clavicles`) double weight `0.0` and planted hands/feet `0.0`; skip redundant UBO uploads via read-only `Assets::get` when idle/hidden.
7. **Slow-motion invariance (`FullBodySmearHistory` in `src/physics.rs`)**:
   - Smear history is indexed in **simulation time** (`sim_time`), NOT wall-clock time.
   - `record_full_body_smear_history` MUST compare `(sim_time - samples[len - 2].sim_time) >= 0.008` (against the last **committed** keyframe, NEVER against the overwritten live tip `samples[len - 1]`!).

---

## 2. Architecture Map

| File | Responsibility |
| :--- | :--- |
| `src/physics.rs` (`FullBodySmearHistory`, `record_full_body_smear_history`) | Records 24 simulation-time pose snapshots (`>= 8 ms` committed spacing + live tip), teleport guard (`> 0.85 m` clears history), `sample_at_age()` slerp/lerp. |
| `src/shaders.rs` (`CharacterSmearUniform`, `character_smear_pbr_mat`) | 6,256-byte uniform struct (`delta_mid`, `delta_old`, `delta_fut_mid`, `delta_fut`, `smear_params`, `joint_weights`) + `AlphaMode::Mask(0.5)` material constructor. |
| `src/character.rs` (`bind_character_rig`, `compute_character_smear_uniforms`, `update_motion_trails`) | Spawns paired `CharacterSmearDouble`, computes asymmetric past/future/double matrices + per-bone weights, gates idle `global_strength = 0.0` and hides idle `CharacterSmearDouble`. |
| `assets/shaders/character_smear.wgsl` | Dual-mode vertex + fragment shader (primary ultra-coarse smudged wax-crayon smear when `smear_params.w >= 0`, synchronized pastel 3D doubling echo when `smear_params.w < 0`). |

---

## 3. Verification & 11-Frame Fresh-Context Critic Workflow

1. **Run fast automated contracts first**:
   ```bash
   cargo test --release --test smear_tests --test shader_contracts_tests -- --nocapture
   cargo check --target wasm32-unknown-unknown
   ```
2. **Build once, then capture 720p stills + 216-frame live gameplay video in separate commands**:
   ```bash
   cargo build --release --bin game_tricking
   CARGO_MANIFEST_DIR=$PWD WGPU_BACKEND=vulkan xvfb-run -a ./target/release/game_tricking --capture-demo /tmp/smear_stills
   CARGO_MANIFEST_DIR=$PWD WGPU_BACKEND=vulkan xvfb-run -a ./target/release/game_tricking --capture-demo-video /tmp/smear_video
   ```
3. **Inspect all 11 canonical frames** (60% zoomed crops of `02/03/04` + full idle + 7 live motion/shadow/back-facing frames):
   - `00b_character_closeup.png` — idle baseline: zero smear, zero doubling, crisp eyes/face/jacket.
   - `crop_02_cartfull_handplant.png` — grounded hands rock-solid & single; overhead sneakers cast crisp 3D doubles (not barefoot-peach) + coarse crayon pant wake.
   - `crop_03_cartfull_twist_apex.png` — blunt stepped crayon bars on red pants, crisp dark-gloved 3D double & sneakers.
   - `crop_04_corkscrew_apex.png` — coarse golden-ochre crayon ridges on yellow jacket, readable inverted face/hair, smudged terracotta pants.
   - `frame_0028.png` — **shadowed sprint away from camera**: calm shadowed pastel tones (zero neon color fighting), clean back of hair & jacket (zero face or front white-shirt bleed).
   - `frame_0048.png` — **shadowed parkour roll**: honest shadow luminance across curled yellow jacket back and raised arms, zero fighting colors.
   - `frame_0112.png` — peak corkscrew spin: bold ultra-coarse smudged wax-crayon bars with tight leading head/shoulder vs trailing wake.
   - `frame_0125.png` — **back-facing landing arm whip**: clean back of hair/jacket with zero face/shirt bleed; grounded feet/torso strictly single while whipping left forearm/glove doubles.
   - `frame_0174.png` — **shadowed handplant beside red container**: calm shadow-honest smudged terracotta/slate wake, zero neon patches, zero interior pant pinholes, grounded hands single.
   - `frame_0185.png` — shadowed handplant scissor: coarse ragged crayon trailing edges staying faithfully inside shadow luminance.
   - `frame_0198.png` — shadowed mid-air arm/head whip: jacket, cuff, and glove smudge into cohesive pastel with crisp arm doubling and clean hair crown.
4. **Spawn a fresh-context `research` VFX critic** auditing all 11 frames on: (1) shadow honesty (zero neon glow in shadow), (2) back-facing cleanliness (zero face or front-shirt bleed), (3) ultra-coarse wax-crayon readability, (4) smudged mixed-color cohesion (without barefoot/bare-hand tints), (5) asymmetric blunt crown bars & selective 3D doubling, (6) zero transparency & clean anatomy. Always include the factual note that baked red-orange glove palms (~31% of hand verts) and green background warehouse flecks are asset features, not smear bugs.
