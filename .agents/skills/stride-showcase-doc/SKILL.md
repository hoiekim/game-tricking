---
name: stride-showcase-doc
description: Capture headless Vulkan stills and H.264 gameplay videos, stage media into the artifact directory, and author a polished carousel-based visual showcase markdown document for STRIDE features, shaders, VFX, lighting, or environment updates. Use whenever presenting visual/rendering/motion changes to the user or when asked to create or update a visual showcase doc.
---
# Creating Visual Showcase Docs in STRIDE

Whenever you finish a visual, shader, VFX, camera, rig, or environment change in STRIDE—or when the user asks for a showcase doc—produce a self-contained, media-rich markdown artifact (`<Artifact Directory Path>/stride_<feature>_showcase.md`) with an embedded H.264 video, Before/After comparison carousel, zoomed hero stills, edge-case verification stills, and a concise technical/benchmark summary.

---

## 1. Capture Stills & Live Video (Headless Vulkan)

Build the release binary once, then run `--capture-demo` and `--capture-demo-video` as **separate commands** (on CPU `llvmpipe`, stills take ~2.5–3 min and 216-frame video takes ~5.5–6 min—combining build + stills + video in one shell invocation risks hitting command timeouts):

```bash
# 1. Build once (skip if only WGSL shaders changed and release binary is already current)
cargo build --release --bin game_tricking

# 2. Capture 720p stills + 60% centered crops of the 3 hero action frames
rm -rf /tmp/<tag>_stills
CARGO_MANIFEST_DIR=$PWD WGPU_BACKEND=vulkan xvfb-run -a \
  ./target/release/game_tricking --capture-demo /tmp/<tag>_stills

python3 -c '
from PIL import Image
for name in ["02_cartfull_handplant.png", "03_cartfull_twist_apex.png", "04_corkscrew_apex.png"]:
    im = Image.open(f"/tmp/<tag>_stills/{name}")
    w, h = im.size
    cw, ch = int(w * 0.6), int(h * 0.6)
    x0, y0 = (w - cw) // 2, (h - ch) // 2
    im.crop((x0, y0, x0 + cw, y0 + ch)).save(f"/tmp/<tag>_stills/crop_{name}")
'

# 3. Capture 216-frame live gameplay sequence and encode browser-safe H.264 MP4
rm -rf /tmp/<tag>_video
CARGO_MANIFEST_DIR=$PWD WGPU_BACKEND=vulkan xvfb-run -a \
  ./target/release/game_tricking --capture-demo-video /tmp/<tag>_video

ffmpeg -y -framerate 24 -i /tmp/<tag>_video/frame_%04d.png \
  -c:v libx264 -pix_fmt yuv420p -crf 18 /tmp/<tag>_showcase.mp4
```

### Key Flags & Capture Modes
- **Always** set `CARGO_MANIFEST_DIR=$PWD`, `WGPU_BACKEND=vulkan` (never `gl`), and wrap `game_tricking` in `xvfb-run -a`.
- **Always** encode MP4 with `-c:v libx264 -pix_fmt yuv420p -crf 18` so every browser and artifact viewer plays it reliably.
- For architectural/environment showcases, pair with `--capture-tour` / `--capture-gameplay` as appropriate; for motion/trick changes, also pull contact sheets from `target/motion-guard/sheets/`.

---

## 2. Inspect Frames & Run Fresh-Context Critique Before Publishing

Exit code `0` is never visual proof. Before staging or embedding anything:

1. **Inspect directly with `view_file`** across the canonical set:
   - Idle & establishing: `00b_character_closeup.png`, `01_warehouse_establishing.png`
   - Action crops: `crop_02_cartfull_handplant.png`, `crop_03_cartfull_twist_apex.png`, `crop_04_corkscrew_apex.png`
   - Live gameplay video frames: `frame_0028.png` (shadowed sprint away), `frame_0048.png` (shadowed parkour roll), `frame_0112.png` (mid-air slow-mo flip), `frame_0125.png` (back-facing landing), `frame_0174.png` (hand-plant slow-mo), `frame_0185.png` (hand-plant scissor), `frame_0198.png` (arm & hair whip)
2. **Spawn a fresh-context `research` critic** to audit the rendered frames against the user's request and any user-provided reference/bug screenshot. Fix real defects before publishing the showcase.

---

## 3. Stage Every Media File into the Artifact Directory

**Never embed `/tmp/...` or `/home/antigravity/upload/...` paths directly in the showcase markdown.** Artifact viewers only render files stored inside the conversation's `<Artifact Directory Path>`.

Copy every video, before-image, and selected still into `<Artifact Directory Path>` using clean, versioned names (`<feature>_v<N>_<shot>.png`):

```bash
ART="<Artifact Directory Path>"
cp /tmp/<tag>_showcase.mp4 "$ART/<feature>_v<N>_showcase.mp4"
cp /path/to/user_before_screenshot.png "$ART/<feature>_v<N>_before.png"  # when comparing a reported issue
cp /tmp/<tag>_stills/00b_character_closeup.png "$ART/<feature>_v<N>_closeup.png"
cp /tmp/<tag>_stills/01_warehouse_establishing.png "$ART/<feature>_v<N>_warehouse.png"
cp /tmp/<tag>_stills/crop_02_cartfull_handplant.png "$ART/<feature>_v<N>_handplant.png"
cp /tmp/<tag>_stills/crop_03_cartfull_twist_apex.png "$ART/<feature>_v<N>_twist_apex.png"
cp /tmp/<tag>_stills/crop_04_corkscrew_apex.png "$ART/<feature>_v<N>_corkscrew.png"
cp /tmp/<tag>_video/frame_0112.png "$ART/<feature>_v<N>_midair_flip.png"
cp /tmp/<tag>_video/frame_0174.png "$ART/<feature>_v<N>_handplant_live.png"
cp /tmp/<tag>_video/frame_0185.png "$ART/<feature>_v<N>_scissor_live.png"
cp /tmp/<tag>_video/frame_0198.png "$ART/<feature>_v<N>_arm_hair_whip.png"
cp /tmp/<tag>_video/frame_0028.png "$ART/<feature>_v<N>_shadow_sprint.png"
cp /tmp/<tag>_video/frame_0048.png "$ART/<feature>_v<N>_shadow_roll.png"
cp /tmp/<tag>_video/frame_0125.png "$ART/<feature>_v<N>_landing.png"
```

---

## 4. Author the Showcase Markdown Artifact

Write `<Artifact Directory Path>/stride_<feature>_showcase.md` with `ArtifactMetadata` (`UserFacing: true`, `RequestFeedback: false`, plus a concise `Summary`). Follow this exact section order and 4-backtick carousel format:

```markdown
# STRIDE — <Concise Feature Title> (<Version>)

<1–2 sentence overview highlighting the visible visual/functional upgrade.>

## Live Gameplay Video (<Version>)

![STRIDE <Version> Showcase](/absolute/path/to/artifact_dir/<feature>_v<N>_showcase.mp4)

## Before vs. After (<Exact Scene / Issue>)

````carousel
![Before — <specific defect or baseline behavior>](/absolute/path/to/artifact_dir/<feature>_v<N>_before.png)
<!-- slide -->
![After — <exact matching frame showing the fix>](/absolute/path/to/artifact_dir/<feature>_v<N>_after.png)
````

## Hero Stills — <Primary Visual Highlights>

````carousel
![<Shot Name> — <specific detail to notice>](/absolute/path/to/artifact_dir/<feature>_v<N>_handplant.png)
<!-- slide -->
![<Shot Name> — <specific detail to notice>](/absolute/path/to/artifact_dir/<feature>_v<N>_midair_flip.png)
````

## Idle, Environment & Edge-Case Verification

````carousel
![Idle Closeup — crisp baseline, zero stray artifacts](/absolute/path/to/artifact_dir/<feature>_v<N>_closeup.png)
<!-- slide -->
![Warehouse Establishing — intact shadows & lighting](/absolute/path/to/artifact_dir/<feature>_v<N>_warehouse.png)
<!-- slide -->
![Shadowed / Back-Facing Frame — shadow honesty & zero bleed](/absolute/path/to/artifact_dir/<feature>_v<N>_shadow_sprint.png)
````

## Technical & Performance Summary

| Change / Optimization | Visual / Runtime Impact |
| :--- | :--- |
| **`<symbol or shader pass>`** | <Concise impact, including measured `--capture-demo` timing when perf changed.> |
```

### Formatting & Quality Checklist
- Always use **absolute paths** inside `<Artifact Directory Path>` for embedded `![caption](/abs/path)` images and `.mp4` videos.
- Write **specific captions** that tell the reviewer what to look at in each frame (e.g., *"sneakers, teal sock trim, bare shins, and dark cuffs follow exact textures"* rather than *"Screenshot 1"*).
- When the user reported a bug with a screenshot, **always** include a 2-slide `Before vs. After` carousel pairing their screenshot directly with the closest matching fixed frame.
- Include idle (`00b`), establishing (`01`), shadowed (`frame_0028`/`0048`), and back-facing (`frame_0125`) frames whenever shaders, rigs, or lighting changed—proving zero regressions.
- Keep the final chat reply concise: link directly to `[stride_<feature>_showcase.md](file:///...)`, summarize only key verification/status points without repeating the full artifact prose, and wait for user confirmation before pushing to `main` unless they already asked to push.
