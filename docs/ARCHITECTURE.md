# STRIDE System Architecture

This document describes the codebase structure, runtime pipeline, character asset pipeline, rendering setup, and WebAssembly deployment for **STRIDE** (`game_tricking`).

---

## 1. Repository & Module Map

```text
game-tricking/
├── src/
│   ├── lib.rs                 # Library crate exports (shared by binary + 8 integration test suites)
│   ├── main.rs                # Bevy App wiring, input mapping, head-orbit camera, capture modes
│   ├── physics.rs             # Rapier 3D 11-body/10-joint ragdoll, motors, conservation laws, contacts
│   ├── subconscious.rs        # Procedural animation, dominance blending, anatomical ROM limits
│   ├── falling.rs             # Falls: emergency detection, instinct, limp body, get up
│   ├── get_up.rs              # Getting up from the floor: picks, blends in and plays motion capture
│   ├── tricks.rs              # Motion-based slow-mo detector, 12-trick classifier, XP/combo/grading
│   ├── character.rs           # 21-bone glTF skeleton binder, visual sync, trails, wind ribbons, shadows
│   ├── character_mesh.rs      # Fallback procedural capsule/mesh helpers
│   ├── environment.rs         # Sunlit graffiti warehouse geometry, volumetric sunbeams, dust motes
│   ├── shaders.rs             # Custom PainterlyMaterial WGSL extension (rim light + shadow tint)
│   ├── hud.rs                 # Clean HUD (XP/Rank, Score/Combo, INV CAM toggle, Trickbook, Telemetry)
│   ├── chase_camera.rs        # Camera swinging behind the character, heading a held control steers
│   ├── camera_room.rs         # Camera kept out of walls and obstacles, with the character in view
│   ├── collisions.rs          # Running into things: hands up, being hit, tripping
│   ├── steps.rs               # Walking onto and off low steps
│   ├── vault.rs               # Speed vault: run-up, one leg, one hand, and momentum
│   ├── walls.rs               # Standing at a wall with the hands on it, or turning along it
│   ├── obstacle_cases.rs      # Named, repeatable runs into every obstacle, for tests, report and film
│   ├── inversion_camera.rs    # INV CAM: when the camera turns upside down with the body, and which way round
│   ├── touch_controls.rs      # Virtual thumbstick, multi-touch limb pads, quick bar, camera-relative math
│   └── demo_scripts.rs        # Deterministic raw-LimbInput sequences (RunOnly, Corkscrew, CartFull)
├── assets/
│   ├── models/                # 76k-triangle dual-PBR rigged 21-bone glTF character + textures
│   ├── textures/              # Stylized brick, graffiti murals, concrete court, metal & wood PBR maps
│   └── shaders/               # WGSL custom painterly shader
├── scripts/
│   ├── build_aaa_character.py # Blender 76k dual-PBR composite sculpt + 21-bone skinning generator
│   └── rig_character.py       # Earlier character rigging utility
├── tests/                     # 8 integration test suites (50 automated tests total)
├── docs/                      # Architecture, physics/motion, testing docs & verified screenshots
├── index.html                 # Web/Mobile host page, responsive canvas & procedural Web Audio engine
├── Trunk.toml                 # Trunk WASM dev/release build config (LAN 0.0.0.0:8080)
└── .github/workflows/         # CI (50 tests) + GitHub Pages WASM auto-deploy
```

---

## 2. Runtime ECS Schedule (`src/main.rs`)

### Startup Systems
1. `setup_camera` — Spawns `Camera3d` (`MainCamera`), perspective projection (64° base FOV), linear atmospheric fog, HDR + Bloom on native (`Msaa::Off` on `wasm32` for clean WebGL2 rendering).
2. `spawn_warehouse_environment` — Builds the warehouse arena, skylights, sunbeams, dust motes, and directional sunlight with shadows.
3. `spawn_parkour_character` — Loads the rigged 21-bone glTF character asset, contact shadow disc, motion trail orbs, and wind ribbon pools.
4. `spawn_hud` — Spawns the glassmorphic HUD (Rank/XP bar, Score/Combo pill, clickable `INV CAM: OFF [V]` button, Trick Callout banner, bottom coaching pill, collapsible `[H]` Trickbook, and `[F3]` Telemetry box).
5. `spawn_touch_controls` — Spawns the translucent virtual thumbstick, multi-touch limb control buttons, and top-left quick-action bar (visible by default on `wasm32`, toggleable via `[T]` on desktop).

### Chained Update Systems (Strictly Ordered Every Frame)
1. `setup_rigged_character_system` — Binds the 21 glTF bone entities once the scene loads and upgrades character primitives with PBR normal + metallic-roughness maps.
2. `animate_dust_motes_system` — Drifts sunlit dust motes smoothly inside the warehouse sunbeams.
3. `update_touch_controls_system` — Performs physical-pixel hit-testing on the virtual thumbstick, multi-touch limb pads, and quick-action bar (`INV CAM` highlights when `HudState::follow_inversion` is active).
4. `simulation_and_input_system` — Processes hotkeys (`[H]`, `[F3]`, `[C]`, `[V]`, `[M]`, `[F1/F2]`, `[R]`, `[[ / ]]`) and clicks on `InversionCamToggleBtn`; transforms interactive keyboard/touch movement through `ChaseCamera::steer` (relative to `cam_tf.forward()`); steps `ParkourWorld::step(sim_dt, input)` where `sim_dt = real_dt * detector.time_scale`; updates `TrickDetector`; triggers Web Audio cues on `wasm32`.
5. `sync_visuals_and_hud_system` — Maps the 11 Rapier rigid bodies onto the 21 glTF character bones (`sync_character_visuals`), updates contact shadows and kinetic VFX trails, and refreshes HUD widgets.
6. `camera_follow_system` — Updates the head-centered orbit camera, its swing behind the character (`ChaseCamera::follow`), head-turn pan, dynamic FOV, landing cushion dip, and optional in-plane inversion-following roll.
7. `capture_demo_driver_system` — Deterministic headless screenshot/filmstrip/video capture state machine (no-op during interactive play).

---

## 3. Physics-to-Visual Character Bridge

### Articulated Ragdoll Topology (`src/physics.rs`)
The physics simulation represents the athlete as **11 dynamic rigid bodies** connected by **10 articulated joints**:

| BodyPart | Parent | Joint Type | Collision Group |
| :--- | :--- | :--- | :--- |
| `Pelvis` (root) | — | Free 6-DOF | `GROUP_1` (collides with env `GROUP_2` only) |
| `Torso` | `Pelvis` | `SphericalJoint` (`spine`) | `GROUP_1` |
| `Head` | `Torso` | `SphericalJoint` (`neck`) | `GROUP_1` |
| `LeftUpperArm` / `RightUpperArm` | `Torso` | `SphericalJoint` (`l_shoulder` / `r_shoulder`) | `GROUP_1` |
| `LeftForearm` / `RightForearm` | Upper Arm | `RevoluteJoint` X (`l_elbow` / `r_elbow`) | `GROUP_1` |
| `LeftThigh` / `RightThigh` | `Pelvis` | `SphericalJoint` (`l_hip` / `r_hip`) | `GROUP_1` |
| `LeftShin` / `RightShin` | Thigh | `RevoluteJoint` X (`l_knee` / `r_knee`) | `GROUP_1` |

- **Substepping**: `ParkourWorld::step` subdivides every incoming frame `dt` (clamped `<= 0.05 s`) into fixed `1/120 s` substeps (`steps = (dt / (1/120)).round().max(1)`) so both 1.0x full-speed play and 0.15x slow-motion remain numerically stable and deterministic.
- **21-Bone glTF Rig Sync (`src/character.rs`)**: `sync_character_visuals` drives the 21-bone Blender-exported glTF rig (`Hips`, `Spine`, `Spine1`, `Chest`, `Neck`, `Head`, `Left/RightShoulder`, `Arm`, `ForeArm`, `Hand`, `UpLeg`, `Leg`, `Foot`, `ToeBase`) from the 11 physics poses, splitting spine curvature smoothly across `Spine/Spine1/Chest` and orienting ankles/feet flush with the ground or pointed cleanly during aerial flips.

---

## 4. Environment Geometry & Anti-Z-Fighting Design (`src/environment.rs`)

The warehouse arena (`x ∈ [-10.2, +10.2]`, `z ∈ [-20.65, +6.65]`) shares exact collider coordinates with `ParkourWorld::build_environment_colliders` (`src/physics.rs`) so visuals and physics contacts match 1:1:

- **Perimeter Walls & Graffiti Bays (Zero Z-Fighting)**:
  - Back wall (`z = -21.0`) and front wall (`z = +7.0`) flank brick piers span `x = [-10.8, -4.4]` and `[+4.4, +10.8]` at depth `0.70 m`; the center graffiti bays span `width = 8.78 m` (`x = [-4.39, +4.39]`) recessed to depth `0.64 m` so faces are never coplanar with adjacent piers, with lintels at `depth = 0.74 m`.
  - Left/right lower graffiti walls (`x = ±10.5`) are segmented cleanly inside `z = [-20.62, +6.62]` (4 segments of `6.80 m` centered at `z = 3.21 - seg * 6.81`) so they never intersect the end walls.
  - Window mullions stagger vertical vs. horizontal depths (`0.16 m` vs. `0.12 m` on side windows; `0.22 m` vs. `0.16 m` on back/front windows) so crossings never z-fight.
  - Floor court paint markings sit at `y = 0.012 m` / `0.010 m` to eliminate WebGL2 depth-buffer flicker on mobile and desktop browsers.
- **Parkour Obstacles**:
  - Teal vault crate: `(-5.5, 0.55, -2.0)`, top `y = 1.10 m`.
  - Angled launch kicker ramp: `(-5.6, 0.42, -10.45)`, `18.5°` pitch, lip `y = 1.02 m`.
  - Red shipping container: `(6.0, 0.75, -3.5)`, top `y = 1.50 m`, paired with step-up concrete block `(6.0, 0.36, -6.25)`, top `y = 0.72 m`.
  - Low gold steel speed-vault rail: `(5.4, 0.48, 2.6)`, top `y = 0.96 m`.
  - Back concrete machinery plinth: `(0.0, 0.35, -13.0)`, top `y = 0.70 m`.

---

## 5. WebAssembly & Procedural Web Audio (`index.html`, `Trunk.toml`)

- **WASM Build**: Compiled with `trunk build --release` targeting `wasm32-unknown-unknown`. `Msaa::Off` and non-HDR camera mode are enabled on `wasm32` for glitch-free WebGL2 compatibility on iOS Safari, Android Chrome, and desktop browsers.
- **Procedural Web Audio (`window.__parkourAudio` in `index.html`)**: Zero external audio files. Synthesizes footsteps synced to `telem.gait_phase`, jump pops, airborne spin whooshes, slow-motion bass drops, landing thumps scaled by touchdown speed, wall-kick slaps, and harmonic combo chimes via Web Audio API oscillators and filtered noise bursts.
