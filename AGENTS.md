# AGENTS.md — STRIDE (`game-tricking`)

**STRIDE** is a physics-driven 3D parkour & tricking game built in **Rust + Bevy 0.15 + Rapier 3D 0.22** (native desktop + WebAssembly via Trunk). Character animation is **not** played from Blender clips—it runs at 120 Hz in Rapier 3D and retargets onto a 21-bone glTF character rig (`assets/models/character_rigged.glb`).

## Project Skills (`.agents/skills/`, symlinked at `.claude/skills/`)

Load the relevant skill before making changes:

| Skill | Use when… |
| :--- | :--- |
| **`stride-motion-authoring`** | Creating a new `assets/tricks/*.trick` program, tuning poses/curves in `assets/motion/run_edits.csv` (zero-recompile via `--edits`), or editing physics/subconscious controllers in `src/`. |
| **`stride-visual-qa`** | Visually verifying **any** motion, physics, rig, or rendering change across all 47 `motion-guard` scenes (stick figures + 3D game panels) and Bevy `--capture-*` renders, including dense frame sheets and fresh-context visual critique. |
| **`video-to-motion-reference`** | Turning real footage or BVH mocap of a person doing a trick into a 3D reference under `motion_guard/person/`, checking `"Unlike a real person"`, or inspecting stick figures picture-by-picture beside real people. |
| **`stride-character-rig`** | Swapping, editing, or re-rigging `assets/models/character_rigged.glb` (21-bone `RigBone` contract, GLB validation, extreme-pose skinning checks, `assets/mocap/get_up.csv` re-bake). |
| **`stride-lookdev-and-camera`** | Editing `assets/shaders/painterly_toon.wgsl`, `assets/shaders/painterly_post.wgsl`, `src/shaders.rs`, `src/environment.rs`, camera systems (`chase_camera.rs`, `camera_room.rs`, `inversion_camera.rs`), or checking WebGL2 WASM parity. |
| **`stride-stylized-vfx-smear`** | Editing or auditing 21-bone opaque 3D skinned-mesh texture-driven variable-width rainbow wax-crayon smears, asymmetric blunt crown wakes, Arcane-style 3D doubling ("multiples"), or slow-motion `FullBodySmearHistory` (`character_smear.wgsl`, `src/character.rs`, `src/physics.rs`). |
| **`stride-perf-and-webgl-ui`** | Investigating FPS drops, enforcing GPU/shader/shadow/mesh budgets, or modifying responsive HUD scaling, independent UI button sizing, touch controls, or WebGL2 canvas auto-fit (`index.html`, `src/hud.rs`, `src/touch_controls.rs`, `src/main.rs`). |
| **`stride-showcase-doc`** | Capturing headless Vulkan stills and H.264 gameplay videos, staging media into the artifact directory, and authoring carousel-based visual showcase docs (`stride_<feature>_showcase.md`) with Before/After comparisons and verification frames. |

## Non-Negotiable Rules

1. **Exit code `0` is not visual proof.** Always inspect actual rendered contact sheets / frames (`target/motion-guard/sheets/`, dense sheets from `videos/`, or Bevy `--capture-*` PNGs) before concluding any motion or visual task.
2. **Never self-approve baselines or hide regressions.** Never run `cargo motion-guard approve` (or the motion editor Approve endpoint) on your own, never widen limits in `motion_guard/requirements.md` to make a scene pass, and never run `note-gaps` to mask a growing gap.
3. **Preserve physics honesty.** Free-fall angular momentum stays conserved (`dL/dt = 0`, `off_free_fall`); impulses occur only during real surface contact; joints stay inside `AnatomicalJointLimits`.
4. **Headless Linux rendering:** Use `WGPU_BACKEND=vulkan` (never `WGPU_BACKEND=gl`). `cargo motion-guard` runs offscreen without X11; `src/main.rs --capture-*` flags require `xvfb-run`.

## Core Commands

```bash
cargo test -- --nocapture                                   # Full test suite
cargo motion-guard check                                    # Fast numeric check across all 47 scenes
cargo motion-guard check <scene> --edits /tmp/trial.csv     # Zero-recompile curve iteration
WGPU_BACKEND=vulkan cargo motion-guard <scene>              # Render comparison video + contact sheet
cargo motion-editor                                         # Local web Motion Editor & Trick Studio (:7878)
```
