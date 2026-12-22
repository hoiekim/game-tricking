# STRIDE — Physics-Driven 3D Street Parkour & Tricking

A stylized, physics-driven 3D street parkour & tricking game built in **Rust** with **Bevy 0.15** and **Rapier 3D 0.22**, featuring a sculpted cel-shaded rigged character, an overgrown sunlit graffiti warehouse parkour arena, dynamic third-person camera, procedural Web Audio soundscape, organic XP slow-motion progression, and a 33-test automated biomechanics CI suite.

![Warehouse Establishing Shot](docs/screenshots/01_warehouse_establishing.png)

## Core Gameplay & Systems

- **Subconscious Auto-Posturing & Balance (`src/subconscious.rs`)**: Automatic upright balance (sub-millimeter idle stability, zero bounce), distinct stylish walking vs. high-knee athletic sprinting, counter-movement jump preparation (squat + arm backswing into explosive overhead extension), banked turns with head lead, wall hand-bracing, and per-body-part subconscious dominance (`head: 0.92 > pelvis: 0.85 > torso: 0.72 > legs: 0.65 > arms: 0.42`).
- **Pure-Physics Limb Control (No Single-Button Tricks)**: Coordinate individual body parts (`W/A/S/D` run, `Q/E` head turn, `I/K` torso bend/arch, `J/L` torso roll, `U/O` arms up/plant, `Shift` tuck/wrap, `1/2` kick legs, `Space` push off) within strict human anatomical ROM and real-time 3D self-collision prevention.
- **Motion-Based Slow Motion & Organic Experience Progression (`src/tricks.rs`)**: Running stays at `1.00x`. Hand-plants and airborne acrobatics trigger smooth time dilation. Landing clean tricks earns **Style Score**, builds a live **4.0 s Combo Multiplier** with **Style Grades (`S / A / B / C`)**, and organically levels up **Experience XP** (`Lv.1 Rookie -> Lv.5 Flow Master`), deepening slow-motion from `0.68x` down to `0.15x`.
- **8+ Pure-Physics Recognizable Tricks**: Corkscrew, Cart-Full, Backflip, Frontflip, Sideflip, Butterfly Twist (B-Twist), Wall-Kick Flip, Speed Vault, Cartwheel, and 360 Twist.
- **Parkour Flow Warehouse Arena (`src/environment.rs`, `src/physics.rs`)**: Central painted tricking court, angled hazard-striped launch kicker ramp, teal vault crate, low gold steel speed-vault rail, climbable concrete step-up block + red shipping container, concrete machinery plinth, volumetric feathered sunbeams with drifting dust motes, tapered curved foliage, ground contact shadow, velocity-aligned kinetic trick streaks, landing dust bursts, and wall-kick impact sparks.
- **AAA Dynamic Camera & Procedural Web Audio (`src/main.rs`, `index.html`)**: Spring-damped follow camera with mouse-drag orbit, `[C]` angle presets, dynamic sprint/slow-mo FOV, landing impact cushion dip, and zero-dependency Web Audio SFX (gait-synced footsteps, air whooshes, slow-mo bass drop, landing thumps, wall-kick slaps, escalating combo chimes).

## Visual Showcase

| Character Front 3/4 | Cart-Full Apex (Slow-Mo) | Corkscrew Apex (Slow-Mo) |
| :---: | :---: | :---: |
| ![Character](docs/screenshots/00_character_front.png) | ![Cart-Full](docs/screenshots/03_cartfull_twist_apex.png) | ![Corkscrew](docs/screenshots/04_corkscrew_apex.png) |

## Quick Start

### Desktop (Native)

```bash
# Run interactive 3D game
cargo run

# Run all 33 automated CI tests (16 pilot-launch criteria, 10 motion-quality criteria, 9 goal scenarios, 6 behavior & 4 trick tests)
cargo test -- --nocapture

# Capture 6 deterministic hero screenshots
cargo run -- --capture-demo ./docs/screenshots

# Capture 60-frame motion-quality audit filmstrips (walk, sprint, jump, turn/wall, corkscrew, cart-full)
cargo run -- --capture-motion-audit ./audit_frames
```

### Web & Mobile (WebAssembly + Multi-Touch + Procedural Web Audio)

Play directly in desktop or mobile browsers via **GitHub Pages** (`https://hoiekim.github.io/game-tricking/`), or serve locally on your Wi-Fi:

```bash
rustup target add wasm32-unknown-unknown
cargo install trunk

# Serve locally on LAN (binds 0.0.0.0:8080 via Trunk.toml)
trunk serve --release

# Build production static web bundle into ./dist
trunk build --release
```

## Controls & Trick Recipes

| Key | Touch Control | Action |
| :--- | :--- | :--- |
| `W / A / S / D` | `MOVE` Stick | Run / Strafe (Subconscious coordinates gait & persistent heading) |
| `Q / E` | `HEAD L / R` | Turn Head (initiate longitudinal twist) |
| `I / K` | `BEND / ARCH` | Bend Forward / Arch Back |
| `J / L` | `ROLL L / R` | Roll Torso Left / Right |
| `U / O` | `ARMS UP / PLANT` | Raise Arms / Plant Hands (Cart-Full entry & Speed Vault) |
| `Shift` | `TUCK` | Tuck / Wrap (accelerate airborne spin) |
| `1 / 2` | `KICK L / R` | Kick Left / Right Leg |
| `Space` | `PUSH` | Push Off (Jump / Kicker Launch / Speed Vault / Wall-Kick) |
| `Mouse Drag` / `C` | — | Orbit Camera / Cycle Camera Presets |
| `H` | `?` | Toggle In-Game Trickbook & Controls Guide |
| `M` | `SFX` Button | Mute / Unmute Procedural Web Audio |
| `F1 / F2` | `CORK / CART-FULL` | Replay Live Physics Corkscrew / Cart-Full Sequences |
| `[ / ]` | `EXP- / EXP+` | Sandbox Experience Override (0–100) |
| `F3` / `R` / `T` | `RESET` / `PAD` | Toggle Telemetry / Reset / Toggle Touch Controls |

**Trick Recipes (all work from any facing direction):**
- **Corkscrew**: Run `[W]` -> Swing Kick `[2]` + Arch `[K]`/`[U]` -> `[Space]` -> `[Shift + Q]` -> release to land.
- **Cart-Full**: Run `[W]` -> Plant `[O + I/J/L]` (triggers Hand-Plant Slow-Mo) -> Push `[Space]` -> `[Shift + Q]` -> release to land.
- **Backflip / Frontflip / Sideflip**: Arch `[K]` / Bend `[I]` / Roll `[J/L]` + `[Space]` -> Tuck `[Shift]` -> release to land.
- **Butterfly Twist (B-Twist)**: Run `[W]` -> Dip `[I]` + Head `[Q/E]` + `[Space]` -> Wrap `[Shift + Q/E]`.
- **Wall-Kick Flip**: Jump toward any brick wall -> Tap `[Space + K/Q]` on wall contact -> Tuck `[Shift]`.
- **Speed Vault**: Sprint at the teal crate or gold steel rail -> Hold `[O]` Plant + `[Space]`.
- **Kicker Ramp Big Air**: Sprint straight up the hazard-striped ramp on the left lane -> Press `[Space]` (+ flip input) at the lip!

## Automated CI Verification Suite (33 Tests)

- `tests/pilot_launch_criteria_tests.rs` — Kicker ramp big-air launch, steel speed-vault rail, container step block, Backflip, Frontflip, Sideflip, B-Twist, Wall-Kick Flip, organic XP progression, combo chaining, and Style Grading.
- `tests/motion_quality_criteria_tests.rs` — 10-criteria biomechanics gate (3D capsule self-collision clearance across 12 limb pairs, strict anatomical ROM & slew smoothness, walk, sprint, counter-movement jump, turns/braking, idle stability, wall brace/crate vault, conscious override blending, continuous trick flow).
- `tests/goals_scenario_tests.rs` — Multi-heading sequential human tricks, mobile single-thumb timing, wall containment, elevated obstacle drops & recovery.
- `tests/player_behavior_tests.rs` & `tests/trick_playtests.rs` — Subconscious dominance hierarchy, touch input merging, slow-motion scaling, and core trick playtests.
