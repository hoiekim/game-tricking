# STRIDE System Architecture

This document describes the codebase structure, runtime pipeline, character asset pipeline, rendering setup, and WebAssembly deployment for **STRIDE** (`game_tricking`).

---

## 1. Repository & Module Map

```text
game-tricking/
├── .cargo/
│   └── config.toml            # WASM getrandom_backend flag + cargo motion-editor / motion-guard aliases
├── src/
│   ├── lib.rs                 # Library crate exports (shared by binary, examples, and 26 test suites)
│   ├── main.rs                # Bevy App wiring, input mapping, head-orbit camera, capture modes
│   ├── physics.rs             # Rapier 3D 11-body/10-joint ragdoll, motors, conservation laws, ActionMode, VisualState
│   ├── cartwheel.rs           # Cartwheel & Cart-Full controller: lunge, hand-plant anchors, push off the hands
│   ├── cart_full.rs           # After recorded people: over the hands, onto both feet, jump, and then what the keys say (Cart-Full, cart-front)
│   ├── cart_roll.rs           # The roll held with that push: the cartwheel goes on over the feet into a side flip
│   ├── safety_roll.rs         # Physics-gated Parkour Forward Safety Roll controller & momentum flow
│   ├── wall_kick.rs           # The kick off a wall: the foot that goes up to it, and a leg that pushes only while its sole is on it
│   ├── subconscious.rs        # Procedural animation, dominance blending, anatomical ROM limits
│   ├── posture.rs             # Subconscious posture authority blending rendered bones & stiffening motors
│   ├── push_off.rs            # Ground-reaction jump & trick takeoff phases (Gather -> Extend -> Flight)
│   ├── flip_form.rs           # What the joints aim for in a front flip and a back flip, after real people
│   ├── balance.rs             # Landing judgment (stable/shaky/lost) & capture-point recovery stepping
│   ├── falling.rs             # Falls: emergency detection, instinct, limp body, get up
│   ├── get_up.rs              # Getting up from the floor: picks, blends in and plays motion capture
│   ├── mocap_reference.rs     # Baked 100STYLE jog cycle driving joint motors during steady jogging
│   ├── gait_profile.rs        # Speed-blended side-view gait profiles (baked jog + authored sprint)
│   ├── gait_metrics.rs        # Foot-contact, skate, duty-factor, flight-time, and assist-share scoring
│   ├── foot_lock.rs           # Visual foot planting, step clearance, and 2-bone analytical leg IK
│   ├── motion_edits.rs        # Cyclic gait curve/number offsets loaded from assets/motion/run_edits.csv
│   ├── move_edits.rs          # One-shot move joint-aim (27 channels: 22 physics + 4 visual distal + hips_height) & timing offsets
│   ├── trick_program.rs       # Data-driven 26-DOF multi-phase physics trick engine (.trick parser, in-phase curves, TrickLibrary hotkeys/combos, auto-tuner)
│   ├── tricks.rs              # Motion-based slow-mo detector, 12-trick classifier, XP/combo/grading
│   ├── character.rs           # 21-bone glTF skeleton binder, visual sync, trails, wind ribbons, shadows
│   ├── character_mesh.rs      # Fallback procedural capsule/mesh helpers
│   ├── environment.rs         # Sunlit graffiti warehouse geometry, barrels/pallets, sunbeams, dust motes
│   ├── shaders.rs             # Custom PainterlyMaterial WGSL extension & procedural PBR textures
│   ├── hud.rs                 # Clean HUD (XP/Rank, Score/Combo, INV CAM toggle, Trickbook, Telemetry)
│   ├── chase_camera.rs        # Camera swinging behind the character, heading a held control steers
│   ├── camera_room.rs         # Camera kept out of walls and obstacles, with the character in view
│   ├── collisions.rs          # Running into things: hands up, being hit, tripping
│   ├── steps.rs               # Walking onto and off low steps
│   ├── butterfly_form.rs      # Butterfly twist: key poses, one-leg push and landing
│   ├── corkscrew_form.rs      # Corkscrew: wind-up, throw and wrap taken from real people
│   ├── vault.rs               # Speed vault: run-up, one leg, one hand, and momentum
│   ├── walls.rs               # Standing at a wall with the hands on it, or turning along it
│   ├── obstacle_cases.rs      # Named, repeatable runs into every obstacle, for tests, report and film
│   ├── inversion_camera.rs    # INV CAM: when the camera turns upside down with the body, and which way round
│   ├── keyboard_controls.rs   # Keyboard bindings & input state mapping into LimbInput
│   ├── touch_controls.rs      # Virtual thumbstick, multi-touch limb pads, quick bar, camera-relative math
│   └── demo_scripts.rs        # Deterministic raw-LimbInput sequences (RunOnly, Corkscrew, CartFull, PushCases)
├── assets/
│   ├── gait/                  # Side-view gait profiles (jog.csv baked from 100STYLE, sprint.csv authored)
│   ├── mocap/                 # Baked 100STYLE jog cycle/track, CMU get-up clips, and CREDITS.md
│   ├── models/                # 3-mesh separated PBR rigged 21-bone glTF character (ParkourBody, ParkourJacket, ParkourHead) + raw sculpts
│   ├── motion/                # Hand-edited motion offsets (run_edits.csv)
│   ├── shaders/               # WGSL custom painterly shader
│   └── tricks/                # Data-driven multi-phase physics tricks (webster, aerial, gainer_flash, kong_vault, scoot .trick)
├── examples/
│   ├── motion_editor/         # Local web motion editor (`cargo motion-editor`)
│   ├── motion_guard/          # Motion regression runner & video comparator (`cargo motion-guard`)
│   ├── gait_report.rs         # Steady-run foot-skate & timing table generator
│   ├── gait_sweep.rs          # Grid sweep over shin friction, support, and propulsion tuning
│   ├── obstacle_report.rs     # Step-by-step obstacle collision report
│   └── push_report.rs         # Scripted push-off telemetry report
├── motion_guard/
│   ├── requirements.md        # Scene limits & visual review criteria
│   └── baseline/              # Approved baseline tracks and metrics
├── scripts/
│   ├── build_aaa_character.py # Blender 76k dual-PBR composite sculpt + 21-bone skinning generator
│   ├── improve_character_model.py # Separated jacket/underarms, zero-overlap UV/PBR bake, texture cleanup & 21-bone re-rigging pipeline
│   ├── rig_character.py       # Earlier character rigging utility
│   ├── bake_mocap_run.py      # Bakes 100STYLE BVH into assets/mocap/run_neutral_*.csv
│   ├── bake_mocap_get_up.py   # Bakes CMU BVH get-up clips into assets/mocap/get_up.csv
│   ├── bake_gait_profile.py   # Bakes 100STYLE jog into assets/gait/jog.csv
│   └── author_gait_profile.py # Generates hand-authored assets/gait/sprint.csv
├── tests/                     # 26 integration test suites
├── docs/                      # Architecture, physics/motion, testing, motion editor/guard docs & screenshots
├── index.html                 # Web/Mobile host page, responsive canvas & procedural Web Audio engine
├── Trunk.toml                 # Trunk WASM dev/release build config (LAN 0.0.0.0:8080)
└── .github/workflows/         # CI (`ci.yml`), Motion Guard (`motion-guard.yml`), GitHub Pages WASM deploy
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
- **21-Bone glTF Rig Sync (`src/character.rs`)**: `sync_character_visuals` / `bone_rotations` drives the 21-bone Blender-exported glTF rig (`Pelvis`, `Spine`, `Chest`, `Neck`, `Head`, `Left/RightClavicle`, `UpperArm`, `Forearm`, `Hand`, `Thigh`, `Shin`, `Foot`, `Toe`) from the 11 physics poses—layering `PostureAuthority` (`src/posture.rs`), 2-bone visual foot-locking IK (`src/foot_lock.rs`), speed-blended gait profiles (`src/gait_profile.rs`), and get-up mocap (`src/get_up.rs`) while splitting spine/neck curvature smoothly and orienting hands/feet cleanly for ground contact or aerial flips.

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
  - Industrial drums / barrels (`BARREL_SPOTS`, 5 cylindrical obstacles, radius `0.30 m`, height `0.92 m`) along the side lanes and back corners.
  - Wooden pallets (`pallets()`, `1.25 × 0.14 × 1.05 m`, in stacks of 1, 2, and 3 at `(-8.4, -6.4)`, `(-8.2, -16.8)`, and `(8.2, -16.2)`) that walkers step onto/over and runners can trip over.

---

## 5. Build Configuration, WebAssembly & Procedural Web Audio (`.cargo/config.toml`, `index.html`, `Trunk.toml`)

- **Cargo Config (`.cargo/config.toml`)**: Sets `--cfg getrandom_backend="wasm_js"` for `wasm32-unknown-unknown` and defines the `cargo motion-editor` (`examples/motion_editor`) and `cargo motion-guard` (`examples/motion_guard`) command aliases.
- **WASM Build**: Compiled with `trunk build --release` targeting `wasm32-unknown-unknown`. `Msaa::Off` and non-HDR camera mode are enabled on `wasm32` for glitch-free WebGL2 compatibility on iOS Safari, Android Chrome, and desktop browsers.
- **Procedural Web Audio (`window.__parkourAudio` in `index.html`)**: Zero external audio files. Synthesizes footsteps synced to `telem.gait_phase`, jump pops, airborne spin whooshes, slow-motion bass drops, landing thumps scaled by touchdown speed, wall-kick slaps, and harmonic combo chimes via Web Audio API oscillators and filtered noise bursts.
