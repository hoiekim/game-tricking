# Street Parkour — 3D Physics Tricking Demo

A physics-driven 3D parkour & tricking game demo built in **Rust** with **Bevy 0.15** and **Rapier 3D 0.22**, featuring an AI-sculpted & Blender-rigged cel-shaded character and an overgrown sunlit graffiti warehouse environment.

![Character Front 3/4](docs/screenshots/00_character_front.png)

## Core Mechanics

- **Limb-Driven Physics (No Single-Button Tricks)**: Coordinate individual body parts (`W/A/S/D` run, `Q/E` head turn, `I/K` torso bend/arch, `J/L` torso roll, `U/O` raise/plant arms, `Shift` tuck/wrap, `1/2` kick legs, `Space` push off) and let the 11-body articulated Rapier 3D ragdoll resolve the trick.
- **Motion-Based Mid-Trick Slow Motion**: Running stays at `1.00x` speed. Bending into a hand-plant (e.g., Cart-Full entry) or launching into airborne flips/twists triggers slow-motion automatically.
- **Experience Stat Scaling**: Higher `Experience` (`0–100`, adjustable with `[` / `]`) increases slow-motion dilation (`0.68x` at EXP 0 down to `0.15x` at EXP 100).

## Demo Showcase

| Establishing Shot | Cart-Full Apex (0.23x Slow-Mo) | Corkscrew Apex (0.23x Slow-Mo) |
| :---: | :---: | :---: |
| ![Establishing](docs/screenshots/01_warehouse_establishing.png) | ![Cart-Full](docs/screenshots/03_cartfull_twist_apex.png) | ![Corkscrew](docs/screenshots/04_corkscrew_apex.png) |

## Quick Start

```bash
# Run interactive 3D demo
cargo run

# Run deterministic physics trick playtests (RunOnly, SlowMo Scaling, Corkscrew, Cart-Full)
cargo test --test trick_playtests -- --nocapture

# Capture 6 deterministic demo screenshots
cargo run -- --capture-demo ./captures
```

## Controls

| Key | Action |
| :--- | :--- |
| `W / A / S / D` | Run / Strafe |
| `Q / E` | Turn Head (initiate twist) |
| `I / K` | Bend Forward / Arch Back |
| `J / L` | Roll Torso Left / Right |
| `U / O` | Raise Arms / Plant Hands |
| `Shift` | Tuck / Wrap (accelerate spin) |
| `1 / 2` | Kick Left / Right Leg |
| `Space` | Push Off Ground |
| `[ / ]` | Decrease / Increase Experience Stat |
| `F1 / F2` | Replay Corkscrew / Cart-Full Limb Sequences |
| `R` | Reset Character |

## Project Structure

- `src/physics.rs` — 11-body articulated Rapier 3D humanoid rig & acceleration-based joint motors
- `src/tricks.rs` — Motion-based mid-trick state machine, experience-scaled time dilation, trick detection
- `src/demo_scripts.rs` — Raw limb-input choreographies for Corkscrew, Cart-Full, and RunOnly
- `src/character.rs` — Bevy 0.15 glTF skeleton binding & Rapier-to-armature bone sync
- `src/environment.rs` — Sunlit overgrown industrial graffiti warehouse hall
- `src/shaders.rs` & `assets/shaders/painterly_toon.wgsl` — Custom sunlit painterly cel-shader
- `scripts/rig_character.py` — Headless Blender 4.0 pipeline (texture polish, face projection, 11-bone auto-rigging, inverted-hull ink outline)
- `tests/trick_playtests.rs` — Automated physics verification suite
