---
name: stride-stylized-vfx-smear
description: Edit, tune, or audit STRIDE's 21-bone opaque 3D skinned-mesh drybrush smears, asymmetric crown-shaped smear wakes, Arcane-style 3D doubling ("multiples"), and slow-motion pose history. Use whenever modifying `assets/shaders/character_smear.wgsl`, `src/character.rs` smear/double uniforms, `src/shaders.rs` (`CharacterSmearMaterial`), or `FullBodySmearHistory` in `src/physics.rs`.
---

# Stylized 3D Skinned-Mesh Smear & Doubling ("Multiples") in STRIDE

STRIDE does **not** fake motion smears with translucent ribbons or blurry post-process overlays. It physically deforms the character's own 56.5k-vertex 21-bone skinned mesh in 3D space along each bone's curved quadratic Bezier trajectory (`P_now -> P_mid -> P_old` past wake + shorter velocity-predicted `P_now -> P_fut_mid -> P_fut_far` leading stroke) and pairs it with a second `CharacterSmearDouble` mesh for crisp Fortiche/*Arcane*-style 3D doubling.

---

## 1. Non-Negotiable Art & Technical Contracts

1. **Zero transparency (`AlphaMode::Mask(0.5)`)**:
   - Both the primary character mesh and `CharacterSmearDouble` MUST stay 100% opaque matte gouache with hard-cutout `discard` edges (`double_sided: true`, `cull_mode: None`).
   - **Never** use `AlphaMode::Blend`, semi-transparent ghost trails, or screen-space wet-paint pixel smashing in `painterly_post.wgsl` (explicitly rejected by user art direction).
2. **Asymmetric momentum (shorter future than past)**:
   - Future velocity-predicted lead stays ~34–38% of past wake (`age_fut_far = 22 ms` vs `age_old = 64 ms`; `max_d_fut = 0.36 * max_d`) so motion direction reads unambiguously even in frozen frames.
   - Always clamp predicted future `pos_f.y >= (telem.ground_y + 0.02).min(pos_now.y)` so downward kicks never punch smears through the floor.
3. **Front/back-invariant 1D limb-axis crown spires (never 3D isotropic noise)**:
   - Modulating crown length with high-frequency 3D `x/y/z` noise causes peaks on the back of a cylindrical limb to visually fill in valleys on the front, collapsing fast spins into flat-ended striped pillows (`frame_0112`) or frizzy comb-teeth (`crop_03`).
   - Keep crown modulation strictly along the front/back-invariant 1D `limb_axis` (`vertex.position.y` on legs/torso, radial arm axis on arms, with left/right phase offset) at bold graphic spacing (~`9.5 m⁻¹` + `15.0 m⁻¹`, `0.06×..1.56×`).
4. **Pinhole-free inner limb core**:
   - Keep fragment drybrush cutout strictly on outer spire tips (`base_cut_t >= 0.50` limbs, `0.56` torso/head, `min_cut_dist >= 0.075 m`) so cutout never punches bright interior specks into pant legs (`frame_0174`).
   - Compute `u_screen = dot(world_position, normalize(smear_across))` and `fwidth(u_screen)` in **uniform control flow** at the top of `@fragment` for Nyquist-safe anti-aliasing across 480p/720p/1080p and WebGL2 Naga validation.
5. **Zero-extra-pipeline 3D doubling ("multiples")**:
   - `CharacterSmearDouble` shares `Mesh3d` + `SkinnedMesh` + `NotShadowCaster` and activates Double-Echo mode via negative `smear_params.w < 0.0`.
   - **Never** per-vertex NDC-clip inactive vertices (`vec4(2.0, 2.0, 2.0, 1.0)`) — triangles straddling moving/stationary joints will tear across the screen! Only use the NDC fast-path clip on a **uniform** condition (`is_double_pass && global_strength <= 0.001`), placed **above** `skinning::skin_model`, and discard slow vertices per-fragment (`double_gate < 0.24`).
   - Keep central torso (`Pelvis`, `Spine`, `Chest`, `Neck`, `Clavicles`) double weight `0.0` (prevents overlapping torso clutter), suppress front face `99%` in WGSL (eyes/mouth never double), and suppress planted hands/feet `0.0`.
   - Keep the doubled silhouette cohesive/solid across its core & leading edge (feathering only along its trailing back side) with a cool-periwinkle matte gouache glaze so the sunlit primary silhouette always pops cleanly in front.
6. **Slow-motion invariance (`FullBodySmearHistory` in `src/physics.rs`)**:
   - Smear history is indexed in **simulation time** (`sim_time`), NOT wall-clock time.
   - `record_full_body_smear_history` MUST compare `(sim_time - samples[len - 2].sim_time) >= 0.008` (against the last **committed** keyframe, NEVER against the overwritten live tip `samples[len - 1]`!). Comparing against `samples[len - 1]` starves the ring buffer whenever `sim_dt < 0.008 s` (`0.15×–0.39×` slow-mo at 60+ FPS), collapsing curved arcs and smears during slow-motion.

---

## 2. Architecture Map

| File | Responsibility |
| :--- | :--- |
| `src/physics.rs` (`FullBodySmearHistory`, `record_full_body_smear_history`) | Records 24 simulation-time pose snapshots (`>= 8 ms` committed spacing + live tip), teleport guard (`> 0.85 m` clears history), `sample_at_age()` slerp/lerp. |
| `src/shaders.rs` (`CharacterSmearUniform`, `character_smear_pbr_mat`) | 6,256-byte uniform struct (`delta_mid`, `delta_old`, `delta_fut_mid`, `delta_fut`, `smear_params`, `joint_weights`) + `AlphaMode::Mask(0.5)` material constructor. |
| `src/character.rs` (`bind_character_rig`, `compute_character_smear_uniforms`, `update_motion_trails`) | Spawns paired `CharacterSmearDouble`, computes asymmetric past/future/double matrices + per-bone weights, gates idle `global_strength = 0.0` and hides idle `CharacterSmearDouble`. |
| `assets/shaders/character_smear.wgsl` | Dual-mode vertex + fragment shader (primary crown bidirectional smear when `smear_params.w >= 0`, opaque 3D doubling echo when `smear_params.w < 0`). |

---

## 3. Verification & 10-Frame Fresh-Context Critic Workflow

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
3. **Inspect all 10 canonical frames** (60% zoomed crops of `02/03/04` + full idle + 6 live motion frames):
   - `00b_character_closeup.png` — idle baseline: zero smear, zero doubling, crisp eyes/face/jacket.
   - `crop_02_cartfull_handplant.png` — grounded hands rock-solid & single; overhead sneakers cast crisp 3D doubles + trailing crown wake.
   - `crop_03_cartfull_twist_apex.png` — irregular trailing crown spires on red pants, crisp doubled glove & sneakers, zero frizzy micro-teeth or needle slivers.
   - `crop_04_corkscrew_apex.png` — readable inverted face/hair and distinct legs (no bulbous red blob).
   - `frame_0048.png` — parkour roll: clean yellow jacket back, crisp raised hands.
   - `frame_0112.png` — peak corkscrew spin: tight leading head/shoulder vs trailing crown wake (no flat-ended 2× leg sail).
   - `frame_0125.png` — landing arm whip: grounded feet/torso/head strictly single while whipping left forearm/glove casts a textbook Caitlyn 3D double.
   - `frame_0174.png` — handplant sweep: grounded hands single, zero interior pale pinholes on red pants, crisp doubled sneakers.
   - `frame_0185.png` — handplant scissor: clean scissoring legs, jagged trailing crown edges, subtle shoe echo.
   - `frame_0198.png` — mid-air arm/head whip: crisp doubled gloved hand/forearm arc, sleek hair without giant cyan egg inflation.
4. **Spawn a fresh-context `research` VFX critic** auditing all 10 frames on: (1) shorter future vs past, (2) irregular crown spires, (3) selective 3D doubling, (4) zero transparency, (5) cleanliness & anatomy, (6) Fortiche painterly appeal. Always include the factual note that baked red-orange glove palms (~31% of hand verts) and green background warehouse flecks are asset features, not smear bugs.
