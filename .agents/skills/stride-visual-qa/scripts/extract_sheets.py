#!/usr/bin/env python3
"""Extract dense contact sheets from STRIDE motion-guard videos or Bevy --capture-* PNG folders.

Works on all 47 motion-guard scenes (with or without `person` data in report.json) and supports
cropping either the stick-figure panel, the 3D "in the game" render panel, both, or full frames.

Dependencies:
  - `motion-guard` subcommand: ffmpeg + ffprobe (same tools used by motion_guard CI)
  - `png-dir` subcommand: Python Pillow (PIL)

Examples:
  python3 extract_sheets.py motion-guard --scene jog --out target/motion-guard/qa --band both
  python3 extract_sheets.py motion-guard --scene cart-full --out target/motion-guard/qa --band game-now --zoom 0.65
  python3 extract_sheets.py png-dir --input /tmp/run_frames --out /tmp/run_sheet.png --cols 4 --rows 2
"""

import argparse
import glob
import json
import math
import os
import shutil
import subprocess
import sys
from pathlib import Path

# Exact pixel bands from examples/motion_guard/video.rs + game.rs
VIDEO_W = 1280
HEAD_H = 84
STICKS_H = 440
GAME_H = 360
NUMBERS_H = 118
MIN_FILMED_H = HEAD_H + STICKS_H + GAME_H + NUMBERS_H  # 1002


def probe_video(video_path: Path) -> tuple[int, int, float]:
    if not shutil.which("ffprobe") or not shutil.which("ffmpeg"):
        sys.exit("error: ffmpeg and ffprobe must be installed on PATH for motion-guard video slicing")
    cmd = [
        "ffprobe",
        "-v",
        "error",
        "-select_streams",
        "v:0",
        "-show_entries",
        "stream=width,height:format=duration",
        "-of",
        "json",
        str(video_path),
    ]
    data = json.loads(subprocess.check_output(cmd, text=True))
    stream = data["streams"][0]
    w = int(stream["width"])
    h = int(stream["height"])
    dur = float(data["format"]["duration"])
    return w, h, dur


def detect_single_game_panel(video_path: Path, w: int, h: int) -> bool:
    """Return True when motion-guard rendered a single centered 'Now, in the game' panel (x = w/4).

    In examples/motion_guard/video.rs, single-film scenes (SAME/NEW) place the 640x360 game frame
    at x = W/4 leaving the warm page background in the left margin (x = 16), whereas split scenes
    (CHANGED/BROKEN) render 'Before' at x = 0 and 'Now' at x = W/2.
    """
    if h < MIN_FILMED_H - 4:
        return False
    probe_y = HEAD_H + STICKS_H + 20
    # Sample two 1x1 RGB pixels from frame 0: header background (16, 16) vs game-band left margin (16, probe_y).
    def sample_rgb(x: int, y: int) -> tuple[float, float, float]:
        cmd = [
            "ffmpeg",
            "-v",
            "error",
            "-i",
            str(video_path),
            "-vf",
            f"format=rgb24,crop=2:2:{x}:{y}",
            "-frames:v",
            "1",
            "-f",
            "rawvideo",
            "-pix_fmt",
            "rgb24",
            "-",
        ]
        raw = subprocess.check_output(cmd)
        if len(raw) != 12:
            raise ValueError(f"unexpected sample length {len(raw)}")
        return (
            sum(raw[0::3]) / 4.0,
            sum(raw[1::3]) / 4.0,
            sum(raw[2::3]) / 4.0,
        )

    try:
        bg = sample_rgb(16, 16)
        margin = sample_rgb(16, probe_y)
        return max(abs(a - b) for a, b in zip(bg, margin)) < 12.0
    except (subprocess.CalledProcessError, ValueError):
        pass
    return False


def build_crop_filter(band: str, w: int, h: int, zoom: float, single_game_panel: bool = False) -> str:
    has_game = h >= MIN_FILMED_H - 4
    if band in ("game", "game-now") and not has_game:
        print(
            f"warning: video height is {h}px (< {MIN_FILMED_H}px, likely rendered with --no-game); "
            "falling back to sticks band",
            file=sys.stderr,
        )
        band = "sticks"

    if band == "sticks":
        cx, cy, cw, ch = 0, 55, w, HEAD_H - 55 + STICKS_H
    elif band == "game":
        cx, cy, cw, ch = 0, HEAD_H + STICKS_H, w, GAME_H
    elif band == "game-now":
        # Centered (w//4) when motion-guard filmed only once (SAME/NEW);
        # right half (w//2) when both approved & now panels exist (CHANGED/BROKEN).
        cx = w // 4 if single_game_panel else w // 2
        cy, cw, ch = HEAD_H + STICKS_H, w // 2, GAME_H
    elif band == "both":
        if has_game:
            cx, cy, cw, ch = 0, 55, w, (HEAD_H - 55) + STICKS_H + GAME_H
        else:
            cx, cy, cw, ch = 0, 55, w, (HEAD_H - 55) + STICKS_H
    else:  # full
        cx, cy, cw, ch = 0, 0, w, h

    zoom = max(0.25, min(1.0, zoom))
    if zoom < 0.999:
        new_w = max(64, int(cw * zoom))
        new_h = max(64, int(ch * zoom))
        cx = cx + (cw - new_w) // 2
        cy = cy + (ch - new_h) // 2
        cw, ch = new_w, new_h

    return f"crop={cw}:{ch}:{cx}:{cy}"


def cmd_motion_guard(args: argparse.Namespace) -> None:
    guard_dir = Path(args.guard_dir)
    video = Path(args.video) if args.video else guard_dir / "videos" / f"{args.scene}.mp4"
    if not video.is_file():
        sys.exit(f"error: video not found: {video} (run `WGPU_BACKEND=vulkan cargo motion-guard {args.scene}` first)")

    w, h, total_dur = probe_video(video)
    out_dir = Path(args.out)
    out_dir.mkdir(parents=True, exist_ok=True)

    # The motion-guard video plays normal speed (duration D_norm) followed by 4x slow-mo (duration D_slow).
    # For a standard scene where focus covers the scene, slow-mo occupies ~80% of the total duration (4 / (1 + 4)).
    # If --slow-start is not given, estimate slow-mo start cleanly from the tail (default last 78% of video).
    slow_start = args.slow_start if args.slow_start is not None else max(0.0, total_dur * 0.22)
    slow_dur = max(0.2, total_dur - slow_start)

    single_game = detect_single_game_panel(video, w, h) if args.band == "game-now" else False
    crop = build_crop_filter(args.band, w, h, args.zoom, single_game_panel=single_game)
    cols, rows = args.cols, args.rows
    tiles = cols * rows
    # In 4x slow-mo at 60 fps, every 8 video frames = 1/30 s of simulated time.
    step = max(1, args.step)
    window_video_span = (tiles * step) / 60.0

    # Determine start timestamps (in video seconds) for each output sheet
    starts: list[tuple[str, float]] = []
    if args.video_times:
        for idx, raw in enumerate(args.video_times.split(","), 1):
            t_vid = float(raw.strip())
            starts.append((f"t{idx}", max(0.0, min(t_vid, max(0.0, total_dur - window_video_span)))))
    else:
        n = max(1, args.windows)
        if n == 1:
            starts.append(("1", slow_start))
        else:
            usable = max(0.0, slow_dur - window_video_span)
            for i in range(n):
                frac = i / (n - 1)
                t_vid = slow_start + frac * usable
                starts.append((f"{i + 1}", t_vid))

    for label, t_vid in starts:
        out_path = out_dir / f"{args.scene}-{args.band}-{label}.png"
        vf = (
            f"select=not(mod(n\\,{step})),"
            f"{crop},"
            f"scale={args.tile_width}:-1,"
            f"tile={cols}x{rows}"
        )
        cmd = [
            "ffmpeg",
            "-v",
            "error",
            "-y",
            "-ss",
            f"{t_vid:.3f}",
            "-i",
            str(video),
            "-vf",
            vf,
            "-frames:v",
            "1",
            str(out_path),
        ]
        subprocess.run(cmd, check=True)
        print(out_path)


def cmd_png_dir(args: argparse.Namespace) -> None:
    try:
        from PIL import Image, ImageDraw
    except ImportError:
        sys.exit("error: Pillow is required for `png-dir` (pip install pillow)")

    in_dir = Path(args.input)
    files = sorted(glob.glob(str(in_dir / args.glob)))
    if not files:
        sys.exit(f"error: no images matching {args.glob} in {in_dir}")

    cols, rows = args.cols, args.rows
    total_slots = cols * rows

    if args.start is not None:
        end = args.start + (args.count or total_slots)
        picked = files[args.start : end][:total_slots]
    elif len(files) <= total_slots:
        picked = files
    else:
        picked = [
            files[round(i * (len(files) - 1) / (total_slots - 1))]
            for i in range(total_slots)
        ]

    zoom = max(0.25, min(1.0, args.zoom))
    imgs = []
    for p in picked:
        im = Image.open(p).convert("RGB")
        if zoom < 0.999:
            iw, ih = im.size
            nw, nh = max(32, int(iw * zoom)), max(32, int(ih * zoom))
            x0, y0 = (iw - nw) // 2, (ih - nh) // 2
            im = im.crop((x0, y0, x0 + nw, y0 + nh))
        tw = args.tile_width
        th = max(1, round(im.height * (tw / im.width)))
        im = im.resize((tw, th), Image.Resampling.LANCZOS)
        imgs.append((Path(p).name, im))

    tw, th = imgs[0][1].size
    pad = 4
    label_h = 20
    actual_rows = math.ceil(len(imgs) / cols)
    sheet = Image.new("RGB", (cols * (tw + pad) + pad, actual_rows * (th + label_h + pad) + pad), (28, 28, 32))
    draw = ImageDraw.Draw(sheet)

    for idx, (name, im) in enumerate(imgs):
        r, c = divmod(idx, cols)
        x = pad + c * (tw + pad)
        y = pad + r * (th + label_h + pad)
        draw.text((x + 4, y + 3), name, fill=(235, 235, 240))
        sheet.paste(im, (x, y + label_h))

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out_path)
    print(f"{out_path} ({len(imgs)} frames from {len(files)} total)")


def main() -> None:
    parser = argparse.ArgumentParser(description="Extract STRIDE visual QA contact sheets.")
    sub = parser.add_subparsers(dest="mode", required=True)

    mg = sub.add_parser("motion-guard", help="Slice dense sheets from a motion-guard MP4 video")
    mg.add_argument("--scene", required=True, help="Scene id (e.g. jog, cart-full, back-flip)")
    mg.add_argument("--guard-dir", default="target/motion-guard", help="motion-guard output directory")
    mg.add_argument("--video", help="Explicit path to MP4 (overrides --guard-dir/videos/<scene>.mp4)")
    mg.add_argument("--out", default="target/motion-guard/qa", help="Output directory for PNG sheets")
    mg.add_argument(
        "--band",
        choices=["sticks", "game", "game-now", "both", "full"],
        default="both",
        help="Vertical crop band of the motion-guard frame",
    )
    mg.add_argument("--windows", type=int, default=4, help="Number of sheets spanning the slow-mo section")
    mg.add_argument("--video-times", help="Comma-separated video timestamps (s) instead of auto windows")
    mg.add_argument("--slow-start", type=float, help="Override slow-mo start timestamp in video seconds")
    mg.add_argument("--step", type=int, default=8, help="Take 1 of every N video frames (8 @ 60fps 4x slow = 1/30s sim)")
    mg.add_argument("--cols", type=int, default=2, help="Grid columns per sheet")
    mg.add_argument("--rows", type=int, default=4, help="Grid rows per sheet")
    mg.add_argument("--tile-width", type=int, default=640, help="Scaled width per tile in pixels")
    mg.add_argument("--zoom", type=float, default=1.0, help="Center zoom fraction (e.g. 0.65 crops tight around character)")
    mg.set_defaults(func=cmd_motion_guard)

    pd = sub.add_parser("png-dir", help="Tile PNG frames from Bevy --capture-* output into a labeled sheet")
    pd.add_argument("--input", required=True, help="Directory of captured PNG frames")
    pd.add_argument("--out", required=True, help="Output contact sheet PNG path")
    pd.add_argument("--glob", default="*.png", help="Filename glob pattern (default: *.png)")
    pd.add_argument("--start", type=int, help="Start frame index for consecutive slice (default: evenly sampled)")
    pd.add_argument("--count", type=int, help="Number of consecutive frames when --start is set")
    pd.add_argument("--cols", type=int, default=4, help="Grid columns")
    pd.add_argument("--rows", type=int, default=2, help="Grid rows")
    pd.add_argument("--tile-width", type=int, default=480, help="Scaled width per tile in pixels")
    pd.add_argument("--zoom", type=float, default=1.0, help="Center zoom fraction (e.g. 0.70)")
    pd.set_defaults(func=cmd_png_dir)

    args = parser.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()
