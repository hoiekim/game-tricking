---
name: stride-motion-authoring
description: Create or edit 3D character motions, tricks, gaits, landings, falls, or obstacle interactions in STRIDE (Rust + Bevy 0.15 + Rapier 3D 0.22). Use when adding a new `.trick` program, shaping poses or timing in `assets/motion/run_edits.csv`, fixing physics/biomechanics in `src/`, or tuning a motion to match a reference.
---

# Authoring and Editing Motion in STRIDE

STRIDE has **no Blender-baked trick animations**. All movement runs inside a 120 Hz Rapier 3D ragdoll mapped onto a 21-bone glTF rig. Before writing code, pick the **lowest-blast-radius layer** that can achieve the goal.

## 1. Choose the Right Authoring Layer

| What you want to do | Layer to edit | Fast test loop |
| :--- | :--- | :--- |
| **Create a new portable trick** (e.g. webster, aerial, gainer, cork variant, wall trick) | `assets/tricks/<id>.trick` (`src/trick_program.rs`) | `cargo test --test trick_program_tests -- --nocapture` or `cargo motion-editor` (Trick Studio) |
| **Tune poses, limb arcs, or timing** of an existing gait or one-shot move without changing core logic | `assets/motion/run_edits.csv` (`src/motion_edits.rs`, `src/move_edits.rs`) | **Zero-recompile loop:** `cargo motion-guard check <scene> --edits /tmp/trial.csv` |
| **Fix physics, contact honesty, balance, foot planting, or trick recognition** | Rust controllers in `src/` (table below) | `cargo motion-guard check <scene>` + targeted `cargo test --test <suite>` |
| **Compare or add real-person footage as a ground-truth reference** | Use the **`video-to-motion-reference`** skill first | `cargo motion-guard <scene>` |

### Rust Controller Map (when CSV / `.trick` isn't enough)

- **Gait & subconscious posture**: `src/subconscious.rs`, `src/mocap_reference.rs`, `src/gait_profile.rs`, `src/posture.rs`, `src/foot_lock.rs`
- **Takeoff & tricks**: `src/push_off.rs`, `src/cartwheel.rs`, `src/cart_full.rs`, `src/flip_form.rs`, `src/side_flip.rs`, `src/corkscrew_form.rs`, `src/safety_roll.rs`, `src/vault.rs`, `src/wall_kick.rs`, `src/tricks.rs`, `src/trick_program.rs`
- **Landings, falls & obstacles**: `src/balance.rs`, `src/falling.rs`, `src/get_up.rs`, `src/collisions.rs`, `src/steps.rs`, `src/walls.rs`
- **Physics core & limits**: `src/physics.rs` (11 bodies / 10 joints, `AnatomicalJointLimits`, angular-momentum conservation)

---

## 2. Physics-Honesty Invariants (Never Violate)

Every edit must pass STRIDE's physical fidelity gates (`tests/physical_fidelity_tests.rs`, `tests/push_off_tests.rs`, `motion_guard`):

1. **Zero mid-air external force or torque (`dL/dt = 0`, `off_free_fall`)**: Never add hidden uprighting torques, lift impulses, or air steering when feet and hands are off surfaces. Rotation speed increases in flight *only* via real moment-of-inertia changes (tucking/wrapping) and Fröhlich tilt-twist coupling.
2. **Contact-gated pushes only**: Impulses fire only while a limb is physically in contact with ground/wall/obstacle. In `.trick` files, `contact=none` blocks any `push` (`push_blocked_count` must stay `0`).
3. **Human anatomical ROM (`AnatomicalJointLimits`)**: Never push joints past human stops (knees never hyperextend past `0°`, elbows never hyperextend past `0°`).
4. **No self-collision or floor penetration**: Limbs must clear torso/head (`criterion_01_no_body_self_collision_across_all_motions`) and planted feet stay flush without skating (`visible_feet_stay_planted_while_running`).
5. **Never widen a limit or run `cargo motion-guard approve` on your own**: Widening limits hides regressions, and approval requires a human watching the video.

---

## 3. Layer A: Authoring a New `.trick` Program (`assets/tricks/*.trick`)

A `.trick` file defines a sequence of event-gated physical phases (`gather -> push -> tuck/shape -> open -> land`) executed by `TrickProgram` (`src/trick_program.rs`). Study `assets/tricks/aerial.trick`, `webster.trick`, and `gainer_flash.trick` as templates.

```text
# Physics trick program
id,my_trick
title,My Trick Title
description,Short biomechanical description
approach,<stand|walk|jog|sprint>,<duration_sec>,<flat|wall|crate|rail|custom:dist:h:d:w>

phase,<name>,until=<exit>,contact=<contact>,stiffness=<f32>,blend=<sec>[,blend_mode=<mode>][,pelvis_h=<m>][,yaw_turn=<deg>]
  push,up=<m/s>,fwd=<m/s>,side=<m/s>,flip=<rad/s>,twist=<rad/s>,roll=<rad/s>,duration=<sec>
  pose,<joint>=<deg>,...
  # Optional per-joint in-phase curve over normalized progress u ∈ [0, 1]
```

### Key Rules for `.trick` Files
- **Golden Poses First**: Design 3–5 clear silhouette phases (e.g., `dip/coil` -> `push/set` -> `tuck/straddle/wrap` -> `open/spot`). Apply the 12 principles: clear **anticipation** (coil + arm backswing), distinct **line of action** at apex, **overlap** (arms lead takeoff, legs open before touchdown), and cushioned **follow-through**.
- **Contact modes**: `none`, `both_feet`, `single_foot_left`, `single_foot_right`, `both_hands`, `left_hand`, `right_hand`, `wall_foot`. Only declare `push,...` on phases with `contact != none`.
- **Exit conditions (`until=`)**: `time:S`, `airborne_or:S`, `grounded_or:S`, `hand_down_or:S`, `inverted_or:S`, `upright_or:S`, `apex_or:S`, `height_below:H:S`. Always use event exits (`airborne_or`, `apex_or`, `grounded_or`) with safe timeout bounds instead of brittle pure `time:` chains.
- **Human-capped `push` limits**: `up ∈ [-2.0, 6.4]`, `fwd ∈ [-4.0, 6.2]`, `side ∈ [-4.5, 4.5]`, `flip ∈ [-10.5, 10.5]` (`+` forward, `-` back), `twist ∈ [-9.5, 9.5]` (`+` left/CCW), `roll ∈ [-10.5, 10.5]` (`+` over right), `duration ∈ [0.03, 0.14]`.
- **Auto-tune helper**: `TrickProgram::auto_tune()` searches safe push/tuck adjustments if a draft trick under-rotates or fails to land on feet; verify with a dedicated test in `tests/trick_program_tests.rs`.
- See [references/channels-and-joints.md](references/channels-and-joints.md) for all 26 `ProgramJoint` names and degree bounds.

---

## 4. Layer B: Fast Zero-Recompile Tuning via `run_edits.csv`

`assets/motion/run_edits.csv` is compiled into the game binary via `include_str!`, **but `cargo motion-guard` accepts `--edits FILE` at runtime with zero Rust recompilation**. Use this to iterate rapidly:

1. Copy the current file to `/tmp/trial.csv` and add/adjust lines:
   ```text
   curve,<walk|jog|sprint|move>,<channel>,<smooth|linear|segments|ease|step>
   key,<walk|jog|sprint>,<channel>,<phase 0..1>,<offset in deg or cm>
   number,<walk|jog|sprint>,<name>,<offset>
   joint,<move>,<channel>,<seconds since move start>,<offset in deg or cm>
   number,<move>,<name>,<offset>
   ```
   - For one-shot moves (`joint,...`), place points every **`0.05 s`** across the window you want to reshape (a single isolated point only bends its immediate neighbors; muscles also lead by `0.06 s`).
   - For cyclic gaits (`key,...`), phase `0` is that side's foot strike and `0.5` is the opposite foot's strike.
   - Remember: offsets shift **joint motor aims**, not hardcoded positions—physics still resolves collisions, inertia, and foot locks.
2. Score immediately (~1–15 s, no rebuild):
   ```bash
   cargo motion-guard check <scene> --edits /tmp/trial.csv
   ```
3. Render and visually inspect the candidate before saving:
   ```bash
   WGPU_BACKEND=vulkan cargo motion-guard <scene> --edits /tmp/trial.csv --out target/motion-guard-trial
   ```
4. Once both numbers AND pictures look right, copy `/tmp/trial.csv` into `assets/motion/run_edits.csv` and run a full `cargo motion-guard check` to confirm zero unintended side-effects on related scenes (e.g., a `jog` edit also affects turns, setting off, and trick run-ups).

See [references/channels-and-joints.md](references/channels-and-joints.md) for every valid gait channel, move id, joint name, and scalar number.

---

## 5. Layer C: Adding a New Scene or Editing Core Rust Physics

When adding a new move or fixing a root biomechanical flaw in `src/`:

1. **Snapshot the baseline first**:
   ```bash
   cargo motion-guard check
   ```
2. **If adding a new scene**, register it in both `motion_guard/requirements.md` (with `Wanted`, `Look for`, `Limits`, and optional `Like a person`) and `examples/motion_guard/scenario.rs`.
3. **Avoid common "AI-looking motion" anti-patterns**:
   - *Board-straight spine* during takeoff/flight (real athletes round forward in runs and begin hip flexion right after toe-off).
   - *Arms trailing behind the jump* instead of leading takeoff and pulling tightly in wraps.
   - *Snap-upright trunk* in the last 0.15 s before touchdown (indicates hidden torque or overly abrupt open phase).
   - *Simultaneous blocky movement* (offset hips -> torso -> head -> arms by 2–4 frames for natural overlap).
   - *Foot sliding or hovering* during stance or landing recovery.
4. **Verify regressions + visuals**:
   - Run `cargo test` (and targeted suites like `physical_fidelity_tests`, `motion_quality_criteria_tests`, `trick_quality_tests`).
   - Run `cargo motion-guard check` and visually inspect every `CHANGED` / `BROKEN` / `NEW` scene using the **`stride-visual-qa`** skill (and **`video-to-motion-reference`** Step 6 when a real-person reference exists).
