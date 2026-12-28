#!/usr/bin/env python3
"""Make one take out of two recordings: the way into a jump from one, the flight and landing from another.

    join.py FIRST.track SECOND.track OUT.track

For a trick that nobody on file does in one go, when one recording has its first half and the other its second.
Both have to be made by bake.py. They are joined at take-off. The second is turned about the vertical to take off the
way the first does, and over the last 0.05 s before and the first 0.05 s after it one passes into the other. The file next to
OUT.track says that it is two recordings, and the guard says it wherever it shows the take.
"""

import sys
from pathlib import Path

import numpy as np

import bake
from bake import FPS, joints, soles, track_bytes

BLEND = 3


def read(path):
    """Root, bone rotations and planted feet of a track, and the lines of its .csv."""
    b = Path(path).read_bytes()
    n = int.from_bytes(b[4:8], "little")
    planted = np.frombuffer(b[8 : 8 + n], np.uint8)
    at = 8 + n
    first = np.frombuffer(b[at : at + 12], "<f4").astype(float)
    d = np.cumsum(np.frombuffer(b[at + 12 : at + 12 + 2 * n * 87], "<i2").reshape(87, n).astype(np.int64), 1)
    root = first + d[:3].T / 1e4
    q = (((d[3:] + 32768) % 65536 - 32768).reshape(21, 4, n).transpose(2, 0, 1) / 32767.0)
    q /= np.linalg.norm(q, axis=-1, keepdims=True)
    note = dict(l.split(",", 1) for l in Path(path).with_suffix(".csv").read_text().splitlines() if "," in l and l[0] != "#")
    return root, q, np.stack([planted & 1, planted >> 1 & 1], 1) > 0, note


def times(a, b):
    """Quaternion product, x y z w."""
    v = a[..., 3:] * b[..., :3] + b[..., 3:] * a[..., :3] + np.cross(a[..., :3], b[..., :3])
    return np.concatenate([v, a[..., 3:] * b[..., 3:] - (a[..., :3] * b[..., :3]).sum(-1, keepdims=True)], -1)


def matrix(q):
    x, y, z, w = np.moveaxis(q, -1, 0)
    rows = [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w), 2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
            2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]
    return np.stack(rows, -1).reshape(q.shape[:-1] + (3, 3))


def yaw(q):
    f = -matrix(q[0])[:, 2]
    return np.arctan2(-f[0], -f[2])


def main():
    first, second, out = sys.argv[1:]
    (ra, qa, da, na), (rb, qb, db, nb) = read(first), read(second)
    a, b = (int(round(float(n["takeoff"]) * FPS)) for n in (na, nb))
    # (The hips of a take face the way they do just before take-off.)
    turn = yaw(qa[a]) - yaw(qb[b])
    h = np.array([0, np.sin(turn / 2), 0, np.cos(turn / 2)])
    qb = times(np.broadcast_to(h, qb.shape), qb)
    rb = (rb - rb[b]) @ matrix(h).T + ra[a] * [1, 0, 1] + [0, rb[b, 1], 0]
    n = a - b + len(rb)
    u = np.clip((np.arange(n) - (a - BLEND)) / (2 * BLEND), 0, 1)
    u = u * u * (3 - 2 * u)
    ia, ib = np.clip(np.arange(n), 0, len(ra) - 1), np.clip(np.arange(n) - (a - b), 0, len(rb) - 1)
    same = np.sign((qa[ia] * qb[ib]).sum(-1, keepdims=True))
    q = qa[ia] * (1 - u)[:, None, None] + qb[ib] * same * u[:, None, None]
    q /= np.linalg.norm(q, axis=-1, keepdims=True)
    root = ra[ia] * (1 - u)[:, None] + rb[ib] * u[:, None]
    down = np.where((np.arange(n) < a)[:, None], da[ia], db[ib])
    R = matrix(q)
    gap = 100 * np.linalg.norm(joints(ra[[a]], matrix(qa[[a]])) - joints(rb[[b]], matrix(qb[[b]])), axis=-1).mean()
    print(f"at take-off the joints of the two are {gap:.0f} cm apart on average; lowest sole {100 * soles(joints(root, R), R).min():.0f} cm")
    out = Path(out)
    out.write_bytes(track_bytes(root, R, down))
    touchdown = float(nb["touchdown"]) + (a - b) / FPS
    note = [
        "# Real people, for the motion guard to compare the game with. Written by scripts/video_reference/join.py.",
        "# TWO RECORDINGS: up to take-off the first one, from there on the second.",
        f"by,{na['by']}", f"source,{na['source']}; from take-off on {nb['source']}", f"model,{na['model']}",
        "joined," + " and ".join(Path(p).stem for p in (first, second)),
        f"takeoff,{a / FPS:.4f}", f"touchdown,{touchdown:.4f}", f"clock,{na['clock']}", f"size,{na['size']}",
        f"free_fall,{nb['free_fall']}", f"error,{','.join(['0.0'] * n)}",
    ]
    out.with_suffix(".csv").write_text("\n".join(note) + "\n")
    print(out, n, "frames")


if __name__ == "__main__":
    main()
