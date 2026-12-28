"""
Put the film beside the motion guard's own video: the person as filmed, their 3D pose, the game's
character, and both over each other, at normal speed and then slowed 4x.

    cargo motion-guard back-flip
    python3 scripts/video_reference/film.py target/motion-guard back-flip CLIP.mp4 JOINTS.npz OUT.mp4 [--mirror]

`--mirror` turns the film round, for a person who goes left where the guard looks from the right.
Keep the result to yourself unless the film's licence, and the people in it, let you share it.
"""

import argparse, functools, json, subprocess
from pathlib import Path
import cv2, numpy as np

HEAD, STICKS, WIDE = 84, 440, 1280


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("guard", type=Path, help="folder the guard wrote its report and videos to")
    p.add_argument("scene")
    p.add_argument("clip")
    p.add_argument("joints", help="what pose.py made of the clip, for where the person is")
    p.add_argument("out")
    p.add_argument("--mirror", action="store_true")
    p.add_argument("--focus", type=float, nargs=2, required=True, help="the scene's `focus` in scenario.rs: what is slowed down (s)")
    p.add_argument("--credit", default="")
    p.add_argument("--cut", type=float, default=0.0, help="where the part starts that bake.py's --cut took (s)")
    a = p.parse_args()
    scene = next(s for s in json.loads((a.guard / "report.json").read_text())["scenes"] if s["id"] == a.scene)
    who = scene["person"]
    (off, own_off), (on, own_on) = who["take_off"], who["touchdown"]
    video = cv2.VideoCapture(str(a.guard / f"videos/{a.scene}.mp4"))
    count = int(video.get(cv2.CAP_PROP_FRAME_COUNT))
    slow = int(round((a.focus[1] - a.focus[0]) * 4 * 60)) + 1
    d = np.load(a.joints)
    film, frames = cv2.VideoCapture(a.clip), []
    while True:
        ok, f = film.read()
        if not ok:
            break
        frames.append(f)
    side = 1.25 * np.median(d["boxes"][:, 2])
    panel = 427

    def filmed(t):
        own = own_off + (t - off) if t <= off else own_on + (t - on) if t >= on else own_off + (t - off) * (own_on - own_off) / (on - off)
        return picture(int(np.argmin(abs(d["times"] - a.cut - own / who["clock"]))))

    @functools.lru_cache(None)
    def picture(i):
        x, y, _ = d["boxes"][i]
        k = STICKS / side
        M = np.float32([[k, 0, panel / 2 - k * x], [0, k, STICKS / 2 - k * y]])
        # Only the person: whoever else was in the room is blurred.
        at = d["joints"][i] @ d["K"].T
        hull = cv2.convexHull((at[:, :2] / at[:, 2:]).astype(np.float32)).astype(np.int32)
        mask = cv2.fillConvexPoly(np.zeros(frames[i].shape[:2], np.uint8), hull, 255)
        grow = int(0.13 * side) | 1
        mask = cv2.GaussianBlur(cv2.dilate(mask, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (grow, grow))), (0, 0), 0.02 * side)
        mask = mask[:, :, None] / 255.0
        frame = (frames[i] * mask + cv2.GaussianBlur(frames[i], (0, 0), 0.03 * side) * (1 - mask)).astype(np.uint8)
        out = cv2.warpAffine(frame, M, (panel, STICKS), flags=cv2.INTER_AREA, borderMode=cv2.BORDER_REPLICATE)
        return out[:, ::-1] if a.mirror else out

    h = int(video.get(cv2.CAP_PROP_FRAME_HEIGHT))
    pipe = subprocess.Popen(
        ["ffmpeg", "-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "bgr24", "-s", f"{WIDE + panel + 1}x{h}", "-r", "60", "-i", "-",
         "-c:v", "libx264", "-preset", "veryfast", "-crf", "22", "-pix_fmt", "yuv420p", "-movflags", "+faststart", a.out],
        stdin=subprocess.PIPE,
    )
    paper = (228, 235, 238)
    for i in range(count):
        ok, f = video.read()
        if not ok:
            break
        t = i / 60 if i < count - slow else a.focus[0] + (i - (count - slow)) / 240
        left = np.full((h, panel + 1, 3), paper, np.uint8)
        left[HEAD : HEAD + STICKS, :panel] = filmed(t)
        cv2.putText(left, "As filmed", (18, HEAD - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (60, 120, 40), 2, cv2.LINE_AA)
        for k, line in enumerate([a.credit[j : j + 50] for j in range(0, len(a.credit), 50)]):
            cv2.putText(left, line, (18, HEAD + STICKS + 28 + 22 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (95, 95, 95), 1, cv2.LINE_AA)
        pipe.stdin.write(np.hstack([left, f]).tobytes())
    pipe.stdin.close()
    if pipe.wait():
        raise SystemExit("ffmpeg failed")
    print(a.out)


if __name__ == "__main__":
    main()
