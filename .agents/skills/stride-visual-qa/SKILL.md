---
name: stride-visual-qa
description: Visually verify 3D character animations, physics changes, locomotion, tricks, obstacles, falls, and 3D renders in STRIDE. Use after ANY motion, physics, rig, or rendering change—never treat `cargo test` exit 0 or `report.md` alone as visual proof. Complements `video-to-motion-reference` by covering all 47 motion-guard scenes (including those without person files), 3D skinned-mesh game renders, Bevy headless capture modes, and fresh-context visual critique.
---

# Visual Verification and Critic Loop for STRIDE

**Core rule:** *Exit code `0` and passing numbers are not visual proof.* Numbers only check the moments and metrics somebody wrote down; stick figures hide 3D mesh clipping and sleeve pinching; spaced 8-frame contact sheets miss fast limb snaps.

Always inspect real rendered pictures before finishing a motion or visual task.

---

## 1. Choose the Right Visual Capture Path

| What changed | Command to generate visuals | What to inspect |
| :--- | :--- | :--- |
| **Any of the 47 motion-guard scenes** (gaits, turns, jumps, tricks, landings, falls, get-ups, walls, obstacles, camera) | `cargo motion-guard check` then<br>`WGPU_BACKEND=vulkan cargo motion-guard <scene1> <scene2>` | `target/motion-guard/report.md`, `sheets/<scene>.png`, AND dense sheets extracted from `videos/<scene>.mp4` (stick figures **and** 3D game panel) |
| **Tricks with real-person references** (`back-flip`, `front-flip`, `side-flip`, `cart-full`, `corkscrew`, `butterfly-twist`, or newly added `motion_guard/person/`) | Same as above + follow **`video-to-motion-reference`** Step 6 | Side-by-side real person (green) vs game (orange) across `1-take-off`, `2-air`, `3-touchdown`, `4-after` |
| **Full warehouse 3D rendering, hero tricks, foot-lock, falls, or player camera** | Headless Bevy capture (`src/main.rs`):<br>`WGPU_BACKEND=vulkan CARGO_MANIFEST_DIR=$PWD xvfb-run -a -s "-screen 0 1280x720x24" cargo run --release -- <FLAG> <DIR>` | Tiled PNG contact sheets + close-up hero frames via `scripts/extract_sheets.py png-dir` |

> **Linux headless gotcha:** Never use `WGPU_BACKEND=gl` on native Linux (Bevy Bloom's `Rg11b10Ufloat` requires Vulkan/Metal/DX12). `cargo motion-guard` runs Vulkan offscreen without X11 (`mesa-vulkan-drivers` / llvmpipe); `src/main.rs --capture-*` flags need `xvfb-run`.

### Useful `src/main.rs` Headless Capture Flags
- `--capture-demo <dir>` — 6 hero PNGs (character front/closeup, warehouse, Cart-Full hand-plant/apex, Corkscrew apex)
- `--capture-filmstrips <dir>` — 3/4 + side-view biomechanics frames for Corkscrew and Cart-Full
- `--capture-motion-audit <dir>` — 60-frame audit sets (walk, sprint, jump, turn/wall, Corkscrew, Cart-Full)
- `--capture-physics-audit <dir>` — 30-frame physics audit (grounded tuck, mid-air tuck+head, head-only `L=0`, Corkscrew, Cart-Full)
- `--capture-run-video <dir> [--no-foot-lock | --gait-review | --push-review [CASE] | --obstacle-review [CASE]]`
- `--capture-fall-video <dir> [--clip N]`
- `--capture-steer-video <dir> [--obstacles [CASE]] [--fixed-camera] [--through-walls]`
- `--capture-demo-video <dir> [--inversion-review [CASE]]`

---

## 2. Extract Dense Consecutive Sheets & 3D Game-Panel Crops

Eight evenly spaced frames miss fast arm swings, hand-plant slides, knee pops, and skin-through-jacket penetrations. Use the bundled helper script on **any** `motion-guard` video (works with or without `person` data in `report.json`) or on any Bevy `--capture-*` PNG directory:

```bash
# 1) Dense sheets from a motion-guard video (both stick figures + 3D game panel, 4 windows across the slow-mo focus)
python3 .agents/skills/stride-visual-qa/scripts/extract_sheets.py motion-guard \
    --scene jog --out target/motion-guard/qa --band both --windows 4

# 2) Tight 3D skinned-character zoom ("Now, in the game" — auto-detects centered SAME/NEW vs right-half CHANGED layouts)
python3 .agents/skills/stride-visual-qa/scripts/extract_sheets.py motion-guard \
    --scene cart-full --out target/motion-guard/qa --band game-now --windows 4 --zoom 0.65

# 3) Tile consecutive or sampled frames from any Bevy --capture-* PNG directory
python3 .agents/skills/stride-visual-qa/scripts/extract_sheets.py png-dir \
    --input /tmp/run_frames --out /tmp/run_sheet.png --cols 4 --rows 2 --zoom 0.70
```

Open every generated sheet with your image-viewing tool (`view_file`) and inspect **both**:
1. The **stick-figure overlay** (blue = approved, orange = now, green = real person), and
2. The **3D skinned character** (`In the game, now`), where jacket/limb penetration, ankle twist, and floor sink show up that stick figures hide.

---

## 3. Structured Visual Inspection Checklist

Inspect every sheet against the scene's `Wanted` and `Look for` lines in `motion_guard/requirements.md` plus these concrete checks:

| Area | Pass Criteria | Common Defects to Call Out |
| :--- | :--- | :--- |
| **Silhouette & line of action** | Readable pose at takeoff, apex, and landing from side and 3/4 views | Board-straight torso at takeoff, limbs tangled in front of chest, muddy silhouette |
| **Back & spine curve** | Rounds smoothly forward in jog/sprint; leans into turns with hips & legs together | Backward arch during run, upper-body-only lean while legs stay vertical |
| **Feet & ground contact** | Planted foot stays locked on grid/floor; toes/soles sit flush; clean swing clearance | Foot sliding/skating, sole sinking below floor, hovering heel, ankle twisting past ROM |
| **Hands & surface contact** | Palms rest flush on floor/wall/crate during hand-plant, wall-brace, vault, get-up | Hand sliding during cartwheel, wrist clipping into crate/floor, elbow hyperextending |
| **Knees, elbows & 3D mesh** | Natural hinge polarity; limbs keep clean clearance from torso/head/jacket | Knee bending forward, elbow poking behind back in tuck, arm clipping bomber jacket |
| **Timing, weight & overlap** | Clear coil/anticipation, smooth inertia-driven spin, cushioned knee bend on landing | Sudden trunk snap upright right before touchdown, weightless float, robotic simultaneous start/stop |
| **Overlay ghosting** | Only intentional changes diverge between blue (approved) and orange (now) | Unrequested drift growing over time on untouched limbs or scenes |

---

## 4. Fresh-Context Visual Critic Pass (For Major Motion or Look Changes)

When authoring a new trick, fixing a subtle biomechanical flaw, or before opening a PR:

1. **Do not grade your own homework alone.** Spawn a fresh-context read-only subagent (e.g. `research` or a separate critic turn) that receives **only**:
   - The scene's `Wanted` and `Look for` lines from `motion_guard/requirements.md` (and any real-person reference),
   - The generated contact sheets (stick-figure + 3D game-panel sheets),
   - No excuses or implementation rationale from your editing session.
2. Ask the critic for a **prioritized defect list** (`P1` physics/anatomy/clipping breaks, `P2` timing/silhouette/weight flaws, `P3` minor polish) naming exact **timestamps (`t = X.XX s`)** and **body parts**.
3. Fix all `P1` and cheap `P2` items, re-render the affected scene(s), and confirm the defect disappeared in the new sheet.

---

## 5. Mandatory Reporting & Guardrails

In your final report for every changed/checked scene, write **one concise line per scene**:
- Scene id, verdict (`SAME` / `CHANGED` / `BROKEN` / `KNOWN FAULT` / `NEW`), what a human viewer sees in the pictures (including anything numbers missed), and whether the task asked for it.
- Example: `turn-90-sprint: CHANGED — hips tilt 12° less into the curve at t=1.10s; unintended regression (fixed).`
- **Never** run `cargo motion-guard approve` or hit the motion editor's Approve endpoint on your own—baseline approval requires a human reviewing the video.
- **Never** widen a numeric limit in `motion_guard/requirements.md` or run `note-gaps` to mask a growing regression.
