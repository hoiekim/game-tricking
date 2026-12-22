# Street Parkour — 3D Physics Tricking Demo

A physics-driven 3D parkour & tricking game demo built in **Rust** with **Bevy 0.15** and **Rapier 3D 0.22**, featuring an AI-sculpted & Blender-rigged cel-shaded character and an overgrown sunlit graffiti warehouse environment.

![Character Front 3/4](docs/screenshots/00_character_front.png)

## Core Mechanics

- **Subconscious Auto-Posturing & Balance**: The character has a built-in **Subconscious** layer (`src/subconscious.rs`) that automatically stabilizes upright standing without active input (zero bouncing) and coordinates full-body running motion (athletic forward lean, alternating hip/knee stride, opposite-arm counter-swing, spine counter-twist, and vestibular head leveling) when you press `W/A/S/D`.
- **Per-Body-Part Subconscious Dominance**: Different parts have different subconscious authority (`head: 0.92 > pelvis: 0.85 > torso: 0.72 > legs: 0.65 > arms: 0.42`). The head stays upright and level effortlessly without conscious effort, while arms and legs yield immediately to player limb inputs.
- **Limb-Driven Conscious Physics (No Single-Button Tricks)**: Coordinate individual body parts (`W/A/S/D` run, `Q/E` head turn, `I/K` torso bend/arch, `J/L` torso roll, `U/O` raise/plant arms, `Shift` tuck/wrap, `1/2` kick legs, `Space` push off) within realistic human anatomical joint ranges of motion, and let the 11-body articulated Rapier 3D ragdoll resolve the trick.
- **Motion-Based Mid-Trick Slow Motion**: Running stays at `1.00x` speed. Bending into a hand-plant (e.g., Cart-Full entry) or launching into airborne flips/twists triggers slow-motion automatically.
- **Experience Stat Scaling**: Higher `Experience` (`0–100`, adjustable with `[` / `]`) increases slow-motion dilation (`0.68x` at EXP 0 down to `0.15x` at EXP 100).

## Demo Showcase

| Establishing Shot | Cart-Full Apex (0.23x Slow-Mo) | Corkscrew Apex (0.23x Slow-Mo) |
| :---: | :---: | :---: |
| ![Establishing](docs/screenshots/01_warehouse_establishing.png) | ![Cart-Full](docs/screenshots/03_cartfull_twist_apex.png) | ![Corkscrew](docs/screenshots/04_corkscrew_apex.png) |

## Quick Start

### Desktop (Native)

```bash
# Run interactive 3D demo
cargo run

# Run all automated CI physics, subconscious, ROM, touch, and trick playtests (10 tests)
cargo test -- --nocapture

# Capture 6 deterministic demo screenshots
cargo run -- --capture-demo ./captures
```

### Web & Mobile (WebAssembly + Multi-Touch)

Play directly in desktop or mobile browsers via **GitHub Pages** (`https://hoiekim.github.io/game-tricking/` once Pages is enabled under **Settings → Pages → Source: GitHub Actions**), or serve locally on your Wi-Fi to test on a phone:

```bash
# One-time setup
rustup target add wasm32-unknown-unknown
cargo install trunk

# Serve locally on LAN (binds 0.0.0.0:8080 via Trunk.toml)
# Desktop: http://localhost:8080
# Phone on same Wi-Fi: http://<your-computer-lan-ip>:8080
trunk serve --release

# Or build static web bundle into ./dist
trunk build --release
```

On web/mobile, the multi-touch overlay appears automatically (bottom-left analog `MOVE` thumbstick, bottom-right 3×4 simultaneous limb grid, and top-left quick actions `CORK`, `CART-FULL`, `EXP-`, `EXP+`, `RESET`, `PAD`). Press `T` or tap `PAD` to toggle touch controls at any time.

## Controls

| Key | Touch Control | Action |
| :--- | :--- | :--- |
| `W / A / S / D` | `MOVE` Stick | Run / Strafe (Subconscious coordinates full-body gait) |
| `Q / E` | `HEAD L / R` | Turn Head (initiate twist; subconscious keeps head level) |
| `I / K` | `BEND / ARCH` | Bend Forward / Arch Back |
| `J / L` | `ROLL L / R` | Roll Torso Left / Right |
| `U / O` | `ARMS UP / PLANT` | Raise Arms / Plant Hands |
| `Shift` | `TUCK` | Tuck / Wrap (accelerate spin) |
| `1 / 2` | `KICK L / R` | Kick Left / Right Leg |
| `Space` | `PUSH` | Push Off Ground |
| `[ / ]` | `EXP- / EXP+` | Decrease / Increase Experience Stat |
| `F1 / F2` | `CORK / CART-FULL` | Replay Corkscrew / Cart-Full Limb Sequences |
| `R` | `RESET` | Reset Character |
| `T` | `PAD` | Toggle On-Screen Touch Controls |

## Project Structure

- `src/subconscious.rs` — Subconscious auto-posturing weights, full-body gait coordination, and anatomical joint ROM limits
- `src/physics.rs` — 11-body articulated Rapier 3D humanoid rig, critically-damped zero-bounce balance, and top-down ROM enforcement
- `src/tricks.rs` — Motion-based mid-trick state machine, experience-scaled time dilation, trick detection
- `src/touch_controls.rs` — Multi-touch virtual thumbstick, 3×4 conscious limb pad, and keyboard/touch input merging
- `src/demo_scripts.rs` — Raw limb-input choreographies for Corkscrew, Cart-Full, and RunOnly
- `src/character.rs` — Bevy 0.15 glTF skeleton binding & Rapier-to-armature bone sync
- `src/environment.rs` — Sunlit overgrown industrial graffiti warehouse hall
- `src/shaders.rs` & `assets/shaders/painterly_toon.wgsl` — Custom sunlit painterly cel-shader
- `index.html`, `Trunk.toml`, `.cargo/config.toml` — WebAssembly / WebGL2 mobile-ready build configuration
- `.github/workflows/deploy-web.yml` — Automated Trunk WebAssembly build & GitHub Pages deployment
- `scripts/rig_character.py` — Headless Blender 4.0 pipeline (texture polish, face projection, 11-bone auto-rigging, inverted-hull ink outline)
- `tests/player_behavior_tests.rs` — CI player-input simulation tests (idle stability, subconscious W-run, dominance hierarchy, anatomical ROM, touch input, full session)
- `tests/trick_playtests.rs` — Automated trick & slow-motion verification suite
