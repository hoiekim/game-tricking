# STRIDE — Physics-Driven 3D Street Parkour & Tricking

**STRIDE** is a stylized, physics-driven 3D street parkour and tricking game built in **Rust** with **Bevy 0.15** and **Rapier 3D 0.22**. There are no single-button trick animations: you coordinate individual body parts while physics (gravity, inertia, angular momentum, and ground/obstacle contact) determines every vault, roll, flip, and twist.

- **Live Web & Mobile Demo**: [https://hoiekim.github.io/game-tricking/](https://hoiekim.github.io/game-tricking/)
- **Documentation**:
  - [Architecture & Asset Pipeline](docs/ARCHITECTURE.md)
  - [Physics, Subconscious Motion & Camera Design](docs/PHYSICS_AND_MOTION.md)
  - [Testing, Capture Modes & CI Verification](docs/TESTING_AND_VERIFICATION.md)
  - [Motion Guard: a video of every movement, next to the approved one](docs/MOTION_GUARD.md)
  - [Motion Editor](docs/MOTION_EDITOR.md)
  - [Agent skill: a video of a real person as a reference for the motion guard](.agents/skills/video-to-motion-reference/SKILL.md)

![Warehouse Establishing Shot](docs/screenshots/01_warehouse_establishing.png)

## Motion Model

Character movement combines a 120 Hz articulated physics ragdoll with targeted locomotion and visual-retargeting layers:

1. **Conscious (Player Input)** — Direct player controls for camera-relative movement, head turn, torso bend/arch/roll, arms up/plant, leg kicks, tuck/wrap, push-off, and get-up (`LimbInput`).
2. **Subconscious (Procedural Coordination & Mocap Reference)** — Coordinated gait (tracking a baked 100STYLE jog cycle at jogging speeds and procedural curves at higher speeds, plus optional offsets in `assets/motion/run_edits.csv`), upright balance, vestibular head-leveling, counter-movement jump preparation, landing shock absorption, wall hand-bracing, and per-body-part dominance blending (`head: 0.92 > pelvis: 0.85 > torso: 0.72 > legs: 0.65 > arms: 0.42`).
3. **Physics (Gravity, Inertia & Momentum)** — 11-body / 10-joint articulated Rapier 3D ragdoll stepped at 120 Hz substeps with strict free-fall angular momentum conservation (`dL/dt = 0`), inertia-change spin acceleration (`L = I * omega`), Fröhlich tilt-twist coupling, capture-point landing recovery, limp ragdoll falls, human anatomical ROM limits, and 3D capsule self-collision clearance.
4. **Rendered Locomotion & Get-Up (`src/posture.rs`, `src/foot_lock.rs`, `src/gait_profile.rs`, `src/get_up.rs`)** — Maps the 11 physics capsules onto the 21-bone glTF character rig. During steady standing, walking, and running, `PostureAuthority`, 2-bone analytical foot-locking IK, and speed-blended gait profiles keep feet planted and posture natural—then hand control straight back to raw physics the moment a trick, jump, vault, impact, or fall begins. Getting up from a fall blends into and plays the best-matching baked CMU mocap recording.

## Visual Showcase

| Sculpted 76k Character (Dual-PBR) | Cart-Full Hand-Plant (Slow-Mo) | Corkscrew Apex (Slow-Mo) |
| :---: | :---: | :---: |
| ![Character Front](docs/screenshots/00_character_front.png) | ![Cart-Full Hand-Plant](docs/screenshots/02_cartfull_handplant.png) | ![Corkscrew Apex](docs/screenshots/04_corkscrew_apex.png) |

## Key Features

- **Head-Centered Orbit Camera & Inversion Toggle (`src/main.rs`, `src/hud.rs`)**: Orbits around the character's **head** rather than the torso; turning the head (`Q/E`) smoothly pans the camera around the head. Press `[V]` or click/tap **`INV CAM`** to toggle whether the camera turns upside down with the body during flips, cartwheels, and handstands: once per inversion, one way round (`src/inversion_camera.rs`).
- **Camera-Relative Movement (`src/touch_controls.rs`, `src/main.rs`)**: `WASD` and the mobile thumbstick always steer relative to where the camera is currently looking, and the camera swings round to stay behind the character (`src/chase_camera.rs`), stopping at walls, columns and containers (`src/camera_room.rs`), with hip-driven propulsion (84% pelvis / 16% torso) and speed-matched subconscious gait so walking and running feel limb-driven instead of chest-pulled.
- **Singularity-Free Overhead Arm Control (`src/physics.rs`, `src/subconscious.rs`)**: Holding `U` / `ARMS UP` uses a critically-damped implicit 3D quaternion-error velocity motor with continuous outward shoulder splay—eliminating overhead joint oscillation and head/torso self-collision.
- **Motion-Based Slow Motion & Organic XP Progression (`src/tricks.rs`)**: Running, Speed Vaults, and Parkour Safety Rolls stay at `1.00x` full speed. Hand-plants and airborne acrobatics trigger smooth time dilation. Landing clean tricks builds a live **4.0 s Combo Multiplier**, awards **Style Grades (`S / A / B / C`)**, and levels up **Experience XP** (`Lv.1 Rookie -> Lv.5 Flow Master`), deepening slow-motion from `0.68x` down to `0.15x`.
- **12 Recognized Pure-Physics Tricks & Parkour Moves**: Corkscrew, Cart-Full, Wall-Kick Flip, Butterfly Twist (B-Twist), Backflip, Frontflip, Sideflip, Speed Vault, Parkour Safety Roll, Cartwheel, 360 Twist, and Freestyle.
- **Stylized Sunlit Graffiti Warehouse (`src/environment.rs`, `src/shaders.rs`)**: 76k-triangle dual-PBR sculpted 21-bone character, painterly rim/shadow shader, recessed z-fight-free brick/graffiti walls, central painted tricking court, launch kicker ramp, teal vault crate, low steel speed-vault rail, climbable step-up block + red shipping container, concrete plinth, volumetric sunbeams, dust motes, wind ribbons, and procedural Web Audio SFX.

## Quick Start

### Desktop (Native)

```bash
# Run interactive 3D game
cargo run --release

# Run all automated CI tests
cargo test -- --nocapture

# Capture 6 deterministic hero screenshots (Linux headless example)
WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" \
  cargo run --release -- --capture-demo ./docs/screenshots
```

### Editing the motion

```bash
cargo motion-editor        # then open http://127.0.0.1:7878
```

Shows every motion of the game, the jog and the sprint beside recorded runners, and saves your edits to `assets/motion/run_edits.csv`. Its "Check for regressions" button compares every movement of the game with its approved version. See [docs/MOTION_EDITOR.md](docs/MOTION_EDITOR.md).

### Web & Mobile (WebAssembly + Multi-Touch + Procedural Web Audio)

Play directly in desktop or mobile browsers via **GitHub Pages** (`https://hoiekim.github.io/game-tricking/`), or run locally on your LAN:

```bash
rustup target add wasm32-unknown-unknown
cargo install trunk

# Serve locally on LAN (binds 0.0.0.0:8080 via Trunk.toml)
trunk serve --release

# Build production static web bundle into ./dist
trunk build --release
```

## Controls & Trick Recipes

| Key | Touch / HUD Control | Action |
| :--- | :--- | :--- |
| `W / A / S / D` | `MOVE` Thumbstick | Camera-relative Walk / Run (subconscious coordinates gait & heading) |
| `Q / E` | `HEAD L / R` | Turn Head (pans head-orbit camera & initiates twist during flips) |
| `I / K` | `BEND / ARCH` | Bend Forward (combine with `Shift` Tuck for Parkour Safety Roll) / Arch Back |
| `J / L` | `ROLL L / R` | Roll Torso Left / Right |
| `U / O` | `ARMS UP / PLANT` | Raise Arms Overhead / Plant Hands (Cart-Full entry & Speed Vault) |
| `Shift` | `TUCK` | Grounded Tuck Crouch / Airborne Tight Wrap / Parkour Safety Roll (with `I` Bend) |
| `1 / 2` | `KICK L / R` | Kick Left / Right Leg |
| `Space` | `PUSH` | Push Off the ground: crouch, then extend (Jump / Kicker Launch / Speed Vault / Wall-Kick). With no foot down it only makes the body twitch |
| `G` | `GET UP` Button | Get Up after a fall (the only input that works while down; unlocks 1 to 2 s after impact) |
| `Mouse Drag` | — | Orbit Camera Around Head (it swings back behind the character 2 s later, once you steer) |
| `V` | `INV CAM` Button | Toggle Inversion-Following Camera (`OFF` = stay upright, `ON` = turn over with the body) |
| `C` | — | Cycle Camera Distance Presets (Close Chase / Low Hero / Wide Arena) |
| `H` | `?` | Toggle In-Game Trickbook & Controls Drawer |
| `M` | `SFX` Button | Mute / Unmute Procedural Web Audio |
| `F1 / F2` | `CORK / CART-FULL` | Replay Live Physics Corkscrew / Cart-Full Sequences |
| `[ / ]` | `EXP- / EXP+` | Sandbox Experience Override (`0–100`) |
| `F3` / `R` / `T` | `RESET` / `PAD` | Toggle Telemetry Overlay / Reset / Toggle Touch Controls |

### Trick Recipes (Work From Any Facing Direction)

A flip starts from a body part that is still moving when the feet push: press the bend, arch, roll, turn or kick **together with** `[Space]` (up to about 0.15 s before it), then tuck. If the bend is already finished and only held, the push gives a small hop with no rotation. Two feet, a run-up and an upright body jump highest; one foot or a folded body jump low, and a lean sends the jump that way.

- **Corkscrew**: Run `[W]` -> Swing Kick `[2]` + `[Space]` -> hold Wrap `[Shift + Q]` -> let go of both to land. With the left leg `[1]` it is `[Shift + E]`.
  - The kick takes the body over backward and nothing more. The head brings the twist: it has to turn before the foot leaves the floor, up to about half a second after `[Space]` in the game's time. Without it the jump is a back flip off one leg.
  - **Timing**: Hold `[Shift]` until just before the floor and let go about 0.94 s after `[Space]` in the game's time (0.90 to 0.98 s), from standing or out of any run. Too early and it stops short, too late and the legs are still folded when the floor comes. Both end in a fall.
  - Arch `[K]` and Arms Up `[U]` change nothing: the arms and the back swing with the kick.
- **Out of a Cartwheel**: Run `[W]` -> Plant `[O + J/L]` (triggers Hand-Plant Slow-Mo) -> Push `[Space]`, and then hold the keys for what you want until just before the landing:
  - **Cart-Full**: Head `[Q/E]` + Tuck `[Shift]` held together, a back flip with a full twist.
  - **Cart-Front**: Tap the head `[Q/E]` (up to about a quarter of a second) and let go, then Tuck `[Shift]`. It turns half way round to that side to look ahead, and only then folds into a front flip.
  - **Faster Cart-Front**: The same tap, then Bend `[I]` + Tuck `[Shift]`. The same throw in a tighter ball.
  - **Side Flip**: Keep holding the Roll `[J/L]` of the cartwheel. The legs stay apart, and the last foot down throws the body on into a side flip the same way.
  - Head `[Q/E]` held alone turns the jump around upright, without a flip. Tuck `[Shift]` alone: a jump with the knees up. No keys: just a jump.
  - The head has to turn before the feet leave the floor: without a throw from the floor, nothing flips in the air. The tuck after a tap may come up to about a quarter of a second after take-off.
- **Backflip / Frontflip / Sideflip**: Arch `[K]` / Bend `[I]` / Roll `[J/L]` pressed together with `[Space]` -> Tuck `[Shift]` in the air (without it the flip doesn't come all the way round) -> release to land. Nothing in the air is done for you: the body is folded only while `[Shift]` is held, and opens when you let go.
  - **Backflip / Frontflip timing**: Hold `[Shift]` until the head has come past straight down and is on its way up again. In the game's time that is about 0.7 s after `[Space]` in a front flip and 0.95 s in a back flip, from standing or out of any run. Too early and it stops short, too late and it goes over too far.
  - **Sideflip timing**: It needs a run. Let go too early and it stops short on its side, too late and it goes over too far. Let go when the head has just come past straight down. A slower run jumps lower and turns less, so hold on a little longer.
- **Butterfly Twist (B-Twist)**: Run `[W]` -> Dip `[I]` + Head `[Q/E]` + `[Space]` -> hold Wrap `[Shift + Q/E]` -> let go of both to land.
  - The dip and the head swing the body round level, to the side the head turns to. Without the head the same keys are a front flip. A run carries the jump further and a little higher.
  - **Timing**: Hold `[Shift]` until just before the floor and let go about 0.96 s after `[Space]` in the game's time (0.92 to 1.04 s), from standing or out of any run. Too early and it stops short, too late and the body is still wrapped when the floor comes. Both end in a fall. The tuck has to be there by about 0.8 s, or the twist doesn't get round.
  - The arms gather at the side the head turns to. With the head straight again they cross in front of the chest.
- **Wall-Kick Flip**: Run at a brick wall and jump early, about 2.5 m before it out of a jog, 3.5 m out of a run and 4 m out of a sprint -> `[Space + K]` just before the wall, near the top of the jump -> hold `[Shift]` to tuck and let go of it to land. The foot on the wall gives all the height and the turn, so a jump right in front of the wall has nothing left to flip with. `[J/L]` in place of `K` tilts the flip, `[Q/E]` with it adds a twist, and `[Space]` alone only kicks you off.
- **Speed Vault (1.0x Full Speed)**: Sprint at the teal crate or gold steel rail -> Hold `[O]` Plant + `[Space]`.
- **Parkour Safety Roll (1.0x Full Speed)**: Jump or drop moving forward -> Hold `[I]` Bend + `[Shift]` Tuck on touchdown to plant hands, tuck tightly, and roll 360° over the shoulder smoothly back into a sprint.
- **Kicker Ramp Big Air**: Sprint up the hazard-striped ramp on the left lane -> Press `[Space]` (+ flip input) at the lip.

### Falling

A landing is stable, shaky or lost, depending on where the feet are and how the body moves at touchdown. In a shaky one instinct fights for balance with quick steps, legs and arms, and may win or lose. A lost one goes straight to the floor. A landing that can't work any more in the air (upside down, on the side, or from too high) becomes a fall on the way down, never on the way up, and later the more experience you have. Instinct takes the controls away: it cancels the flip, stalls, then looks at the ground and reaches for it with hands and feet. The impact leaves the body limp. `[G]` / `GET UP` unlocks after 1 to 2 seconds and is the only way up. The character gets up the way a person does from its back, front or side (3 to 6 s), and moving as soon as it stands walks it off. A flip lands only if it comes round to the feet: hold `[Shift]` long enough to finish the rotation.

## Automated CI Suite

All tests (203 integration tests across 26 suites—198 active, 5 `#[ignore]`—plus 70 unit tests in `src/` and `examples/motion_guard`) run automatically on every push and pull request via [`.github/workflows/ci.yml`](.github/workflows/ci.yml), alongside motion-regression video checks in [`.github/workflows/motion-guard.yml`](.github/workflows/motion-guard.yml). See [docs/TESTING_AND_VERIFICATION.md](docs/TESTING_AND_VERIFICATION.md) for the full test breakdown and capture CLI reference.

| Test Suite | Tests | Scope |
| :--- | :---: | :--- |
| `tests/motion_quality_criteria_tests.rs` | 11 (1 ignored) | 3D self-collision clearance, ROM & smoothness, walk, sprint, jump, turns/braking, idle, contacts, transitions, trick flow |
| `tests/goals_scenario_tests.rs` | 10 (1 ignored) | Multi-heading human tricks, mobile single-thumb timing, wall containment, elevated obstacles, biomechanics realism |
| `tests/physical_fidelity_tests.rs` | 8 | Free-fall `dL/dt = 0`, tuck+head orthogonality, grounded tuck, inertia conservation, Fröhlich tilt-twist, ballistic flight, single-limb honesty |
| `tests/push_off_tests.rs` | 13 | Push needs ground contact and a crouch, midair and one-foot pushes, posture sets direction and height, rotation only from a limb still moving, constant angular momentum in flight |
| `tests/player_behavior_tests.rs` | 6 | Zero-bounce idle, coordinated run, subconscious dominance hierarchy, ROM adversarial stress, full session, touch merging |
| `tests/pilot_launch_criteria_tests.rs` | 6 (1 ignored) | Ramp big-air, container climb, expanded tricks, organic XP/combo/grading, safety roll |
| `tests/motion_naturalness_audit.rs` | 4 (1 ignored) | 60 Hz LDJ smoothness, sprint knee-fold phase lag, full-speed Speed Vault, compact 360° Parkour Roll, trick landing silhouettes |
| `tests/trick_playtests.rs` | 4 | Running non-slow-mo baseline, XP slow-mo scaling, Corkscrew playtest, Cart-Full playtest |
| `tests/trick_quality_tests.rs` | 6 | Feet on the floor in flips, Cart-Full and butterfly twist; cartwheel inversion; Cart-Full landing; level butterfly twist; non-sliding hand-plant; foot-based wall-kick flip |
| `tests/obstacle_tests.rs` | 23 | Walking, jogging and sprinting into every obstacle: step over, stop, bump, stumble, trip, bounce back and fall; hands on a wall or along it; nothing passed through; vaults untouched |
| `tests/vault_tests.rs` | 3 | In a vault only one hand, one leg and gravity act on the body; it comes off from nearly every run-up, on either hand; too slow or too late doesn't get over |
| `tests/awake_tests.rs` | 6 | Awake until it is down: hands reach the floor before the head, a body that comes upright after all fights on, stumbles take few low steps; on the back it lies flat with the arms beside the body; on the floor it lies still |
| `tests/falling_tests.rs` | 8 | Bad landings brace, go limp, lie still and wait for get up; getting up is smooth from any way of lying and finds room beside obstacles; opening a flip keeps its momentum; parts bounce individually; good landings aren't falls |
| `tests/landing_tests.rs` | 6 | No falling on the way up, experience, lost landings fall at once and stay down, shaky landings saved by steps with only the push of the feet, walking and running off a container |
| `tests/user_feedback_tests.rs` | 4 | 3-second `ARMS UP` stability & clearance, camera-relative `WASD`, head-turn pan & inversion orientation, natural hip-driven walk |
| `tests/chase_camera_tests.rs` | 11 | Camera ends up behind the character after a side input (both ways), no oscillation or spinning while it is held, full circle, small steers, running towards the camera, mouse and head-turn override, tricks and falls |
| `tests/camera_room_tests.rs` | 3 | Camera stays out of walls, columns and containers with the character in view, in all three presets and two tilts: wall behind, container beside, narrow gap, circles past the columns, back flip at a wall |
| `tests/inversion_camera_tests.rs` | 4 | `INV CAM` turns over once per inversion with no back and forth over 12 moves at several slow-motion levels and frame rates, wobbly handstand, still while only level, switching it off upside down |
| `tests/gait_contact_tests.rs` | 3 (1 ignored) | Runway foot contact/step detection, rendered foot planting skate gate across jog/run/sprint, and ignored physics-only sprint skate/timing gate |
| `tests/gait_shape_tests.rs` | 1 | Visible back rounds smoothly forward across lower, middle, and upper spine thirds while jogging and sprinting |
| `tests/turn_lean_tests.rs` | 1 | Both hips and planted legs lean inward together into curved runs |

## Credits

The slow-running reference motion (`assets/mocap/`) is derived from **The 100STYLE Dataset - Ian Mason** ([CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), https://www.ianxmason.com/100style/). See [assets/mocap/CREDITS.md](assets/mocap/CREDITS.md).

Getting up from the floor is derived from the CMU Graphics Lab Motion Capture Database: the data used in this project was obtained from mocap.cs.cmu.edu. The database was created with funding from NSF EIA-0196217.
