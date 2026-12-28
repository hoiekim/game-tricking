"""
Turn a person's joints, from `pose.py` (video) or a BVH recording, into a reference for the motion
guard: the same 21 bones as the game's character, in the guard's own track format.

    python3 scripts/video_reference/bake.py JOINTS.npz SCENE NAME [options]

Steps: put the camera's view upright and still, give the person a constant size, take the scale of
time and space from free fall, find take-off and touchdown, copy the bone directions onto the
character, and write `motion_guard/person/SCENE/NAME.track` with its `.csv`.
See .agents/skills/video-to-motion-reference/SKILL.md.
"""

import argparse, struct, sys
from pathlib import Path
import numpy as np

REPO = Path(__file__).resolve().parents[2]
FPS = 60
G = 9.81
NAMES = (
    "pelvis l_hip r_hip spine1 l_knee r_knee spine2 l_ankle r_ankle spine3 l_foot r_foot neck l_collar "
    "r_collar head l_shoulder r_shoulder l_elbow r_elbow l_wrist r_wrist l_hand r_hand "
    "nose l_ear r_ear l_heel r_heel l_toe r_toe"
).split()
I = {n: i for i, n in enumerate(NAMES)}
PARENT = [-1, 0, 1, 2, 3, 2, 5, 6, 7, 2, 9, 10, 11, 0, 13, 14, 15, 0, 17, 18, 19]
# Share of the body's mass between two joints (de Leva 1996, men, rounded).
MASS = [("pelvis", "neck", 0.43)] + [("neck", "head", 0.07)] + [
    (s + a, s + b, m)
    for s in ("l_", "r_")
    for a, b, m in (("shoulder", "elbow", 0.027), ("elbow", "wrist", 0.022), ("hip", "knee", 0.14), ("knee", "ankle", 0.043), ("ankle", "foot", 0.018))
]


def offsets():
    """Each bone's joint relative to its parent's, from the file the game reads."""
    out = np.zeros((21, 3))
    for line in open(REPO / "assets/mocap/get_up.csv"):
        if line.startswith("offset,"):
            v = [float(x) for x in line.split(",")[1:]]
            out[int(v[0])] = v[1:]
    return out


OFF = offsets()


def unit(v):
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-9)


def smooth(x, sigma):
    """Gaussian over time that keeps straight lines straight up to the ends."""
    if sigma <= 0:
        return x
    r = int(4 * sigma + 1)
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma) ** 2)
    k /= k.sum()
    flat = x.reshape(len(x), -1)
    pad = np.concatenate([2 * flat[:1] - flat[r:0:-1], flat, 2 * flat[-1:] - flat[-2 : -r - 2 : -1]])
    return np.stack([np.convolve(c, k, "valid") for c in pad.T], 1).reshape(x.shape)


def turn_to(a, b):
    """Shortest rotation that takes direction a to direction b."""
    a, b = unit(np.asarray(a, float)), unit(np.asarray(b, float))
    v, c = np.cross(a, b), a @ b
    if c < -0.99999:
        n = unit(np.cross(a, [1.0, 0, 0] if abs(a[0]) < 0.9 else [0, 1.0, 0]))
        return 2 * np.outer(n, n) - np.eye(3)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def frame_of(y, x):
    """Axes with +Y along y and +X as near x as that allows."""
    y = unit(y)
    x = unit(x - (x * y).sum(-1, keepdims=True) * y)
    return np.stack([x, y, np.cross(x, y)], -1)


def center_of_mass(P):
    return sum(m * 0.5 * (P[:, I[a]] + P[:, I[b]]) for a, b, m in MASS) / sum(m for *_, m in MASS)


# --- Reading ---
def read_video(path, args):
    """Joints in metres with +Y up, frame times and the model's own error per joint (m)."""
    d = np.load(path)
    P, raw, unc = d["joints"] / 1000, d["raw"] / 1000, d["unc"]
    t = d["times"] if "times" in d else np.arange(len(P)) / 60
    turned = d["camera"] if "camera" in d else np.tile(np.eye(3), (len(P), 1, 1))
    # The three views of each frame should agree: how far they don't, with the hips in one place.
    c = 0.5 * (raw[:, :, I["l_hip"]] + raw[:, :, I["r_hip"]])[:, :, None]
    apart = np.linalg.norm((raw - c) - np.median(raw - c, axis=1, keepdims=True), axis=-1).mean(1)
    # One person has one size. Moving along the line of sight changes only the size.
    bones = [(a, b) for a, b, _ in MASS]
    size = sum(np.linalg.norm(P[:, I[a]] - P[:, I[b]], axis=-1) for a, b in bones)
    P = P * (np.median(size) / smooth(size, 2.0))[:, None, None]
    # The distance to the camera is the least certain number, and nobody jitters along it.
    hip = 0.5 * (P[:, I["l_hip"]] + P[:, I["r_hip"]])
    P = P + (hip / hip[:, 2:] * (smooth(hip[:, 2:], 10.0) - hip[:, 2:]))[:, None]
    P = np.einsum("tij,tkj->tki", turned, P) * [1, -1, -1]
    keep = (t >= args.cut[0]) & (t <= args.cut[1])
    return P[keep], t[keep] - t[keep][0], apart[keep], unc.mean(1)[keep]


def read_bvh(path, args):
    sys.path.insert(0, str(REPO / "scripts"))
    names, pos, ft = bvh(path)
    # ("Spine1", "Neck" and both "Shoulder"s are one and the same spot: no direction can be taken between them.)
    m = {"pelvis": "Hips", "spine1": "LowerBack", "spine2": "Spine", "neck": "Neck1", "head": "Head", "nose": None}
    for s, S in (("l_", "Left"), ("r_", "Right")):
        m.update({s + "hip": S + "UpLeg", s + "knee": S + "Leg", s + "ankle": S + "Foot", s + "foot": S + "ToeBase",
                  s + "toe": S + "ToeBase_end", s + "collar": S + "Shoulder", s + "shoulder": S + "Arm", s + "elbow": S + "ForeArm",
                  s + "wrist": S + "Hand", s + "hand": S + "HandIndex1"})
    P = np.full((len(pos), len(NAMES), 3), np.nan)
    for k, n in m.items():
        if n and n in names:
            P[:, I[k]] = pos[:, names.index(n)]
    P[:, I["spine3"]] = P[:, I["spine2"]]
    t = np.arange(len(P)) * ft
    a, b = args.cut
    keep = (t >= a) & (t <= b)
    # (The rest pose is the file's first frame, also when only a later part of it is used.)
    rest = P[np.argmin(abs(t - (args.rest or 0)))]
    return P[keep], t[keep] - t[keep][0], np.zeros((keep.sum(), len(NAMES))), rest


def bvh(path):
    """Names, joint positions (m) and the time between frames of a CMU recording."""
    S = 0.0254 / 0.45
    head, motion = open(path).read().split("MOTION")
    names, par, off, ch, stack = [], [], [], [], []
    for line in head.splitlines():
        w = line.split()
        if not w:
            continue
        if w[0] in ("ROOT", "JOINT", "End"):
            names.append(w[1] if w[0] != "End" else names[-1] + "_end")
            par.append(stack[-1] if stack else -1)
            off.append(None)
            ch.append([])
        elif w[0] == "{":
            stack.append(len(names) - 1)
        elif w[0] == "}":
            stack.pop()
        elif w[0] == "OFFSET":
            off[-1] = np.array([float(x) * S for x in w[1:4]])
        elif w[0] == "CHANNELS":
            ch[-1] = w[2:]
    lines = motion.strip().splitlines()
    D = np.array([[float(x) for x in l.split()] for l in lines[2:]])
    n, k = len(D), 0
    R, P = np.zeros((n, len(names), 3, 3)), np.zeros((n, len(names), 3))
    for j in range(len(names)):
        r, p = np.tile(np.eye(3), (n, 1, 1)), np.tile(off[j], (n, 1))
        for c in ch[j]:
            v = D[:, k]
            k += 1
            if c.endswith("position"):
                if j == 0:
                    p[:, "XYZ".index(c[0])] = v * S
            else:
                a, i = np.radians(v), "XYZ".index(c[0])
                m = np.tile(np.eye(3), (n, 1, 1))
                u, w_ = (i + 1) % 3, (i + 2) % 3
                m[:, u, u] = m[:, w_, w_] = np.cos(a)
                m[:, u, w_], m[:, w_, u] = -np.sin(a), np.sin(a)
                r = r @ m
        q = par[j]
        R[:, j] = r if q < 0 else R[:, q] @ r
        P[:, j] = p if q < 0 else P[:, q] + np.einsum("nij,nj->ni", R[:, q], p)
    return names, P, float(lines[1].split()[-1])


# --- What happens when ---
def lowest(P, side):
    pts = [P[:, I[side + k]] for k in ("foot", "toe", "heel", "ankle") if not np.isnan(P[0, I[side + k], 1])]
    return np.min([p[:, 1] for p in pts], 0)


def flight(P, t, guess=None, seen=None):
    """Last frame on the floor, first frame back on it. Around the highest moment of the body."""
    if seen:
        low = np.minimum(lowest(P, "l_"), lowest(P, "r_"))
        a, b = (int(np.argmin(abs(t - s))) for s in seen)
        return a, b, (low[a - 1], low[b])
    com = center_of_mass(P)[:, 1]
    top = int(np.argmin(abs(t - guess))) if guess is not None else int(com.argmax())
    low = np.minimum(lowest(P, "l_"), lowest(P, "r_"))
    ground = np.percentile(low[: max(top, 2)], 10), np.percentile(low[top:], 10)
    off = [i for i in range(1, top) if low[i] < ground[0] + 0.05]
    on = [i for i in range(top, len(t)) if low[i] < ground[1] + 0.05]
    return off[-1] + 1, on[0], ground


def free_fall(com, t, a, b):
    """Acceleration (vector) of the body between frames a and b, and how well a parabola fits (m)."""
    x = t[a:b] - t[a]
    M = np.stack([np.ones_like(x), x, 0.5 * x * x], 1)
    c, *_ = np.linalg.lstsq(M, com[a:b], rcond=None)
    return c[2], np.sqrt(((M @ c - com[a:b]) ** 2).sum(1).mean())


# --- Onto the character ---
def step(x):
    x = np.clip(x, 0, 1)
    return (x * x * (3 - 2 * x))[..., None]


def trunk_frames(P):
    """Axes of hips and chest, before the resting shape of the spine is taken out."""
    hip = 0.5 * (P[:, I["l_hip"]] + P[:, I["r_hip"]])
    pelvis = frame_of(P[:, I["spine2"]] - hip, P[:, I["r_hip"]] - P[:, I["l_hip"]])
    wide = unit(P[:, I["r_shoulder"]] - P[:, I["l_shoulder"]])
    collars = P[:, I["r_collar"]] - P[:, I["l_collar"]]
    # (Recordings have both collars in one spot: that has no direction.)
    if np.median(np.linalg.norm(collars, axis=1)) > 0.03:
        wide = wide + unit(collars)
    chest = frame_of(P[:, I["neck"]] - P[:, I["spine2"]], wide)
    return pelvis, chest


def head_frame(P):
    ears = 0.5 * (P[:, I["l_ear"]] + P[:, I["r_ear"]])
    back = unit(ears - P[:, I["nose"]])
    x = unit(P[:, I["r_ear"]] - P[:, I["l_ear"]])
    x = unit(x - (x * back).sum(-1, keepdims=True) * back)
    return np.stack([x, np.cross(back, x), back], -1)


def onto_character(P, rest):
    """Rotation of every bone in the world. `rest` is the same person standing straight, facing -Z."""
    T = lambda m: np.swapaxes(m, -1, -2)
    n = len(P)
    R = np.tile(np.eye(3), (n, 21, 1, 1))
    pelvis, chest = trunk_frames(P)
    pelvis0, chest0 = trunk_frames(rest[None])
    R[:, 0], R[:, 2] = pelvis @ T(pelvis0), chest @ T(chest0)
    # The middle of the spine is halfway between.
    half = R[:, 0] + R[:, 2]
    R[:, 1] = frame_of(half[..., 1], half[..., 0])
    if np.isnan(P[0, I["nose"], 0]):
        R[:, 3] = frame_of(P[:, I["head"]] - P[:, I["neck"]], R[:, 2, :, 0]) @ T(
            frame_of((rest[I["head"]] - rest[I["neck"]])[None], np.array([[1.0, 0, 0]]))
        )
        R[:, 4] = R[:, 3]
    else:
        R[:, 4] = head_frame(P) @ T(head_frame(rest[None]))
        half = R[:, 2] + R[:, 4]
        R[:, 3] = frame_of(half[..., 1], half[..., 0])
    X = np.array([1.0, 0, 0])
    for s, clav, up, fore, hand, thigh, shin, foot in (("l_", 5, 6, 7, 8, 13, 14, 15), ("r_", 9, 10, 11, 12, 17, 18, 19)):
        out = np.einsum("nji,nj->ni", R[:, 2], P[:, I[s + "shoulder"]] - P[:, I[s + "collar"]])
        # (The rest pose holds the arms up: hanging arms lower the shoulders by about 15 degrees.)
        base = rest[I[s + "shoulder"]] - rest[I[s + "collar"]]
        base = np.array([base[0], base[1] - 0.26 * abs(base[0]), base[2]])
        for i in range(n):
            R[i, clav] = R[i, 2] @ turn_to(base, out[i])
        for a, b, c, d, i, j, k, sign, body in (
            ("shoulder", "elbow", "wrist", "hand", up, fore, hand, 1, 2),
            ("hip", "knee", "ankle", "foot", thigh, shin, foot, -1, 0),
        ):
            u, l = unit(P[:, I[s + b]] - P[:, I[s + a]]), unit(P[:, I[s + c]] - P[:, I[s + b]])
            bend = sign * np.cross(u, l)
            # A straight limb has no hinge to see: it keeps the body's own left and right.
            side = R[:, body, :, 0] if body == 0 else np.stack(
                [turn_to(R[t, 2] @ [0, -1.0, 0], u[t]) @ R[t, 2, :, 0] for t in range(n)]
            )
            w = step((np.linalg.norm(bend, axis=-1) - 0.15) / 0.35)
            x = unit(w * unit(bend) + (1 - w) * side)
            R[:, i] = frame_of(-u, x) @ T(frame_of(-OFF[j][None], X[None]))
            R[:, j] = frame_of(-l, x) @ T(frame_of(-OFF[k][None], X[None]))
            if body == 2:
                h = unit(P[:, I[s + "hand"]] - P[:, I[s + "wrist"]])
                b0 = np.array([[-0.03 if s == "l_" else 0.03, -0.18, -0.02]])
                R[:, k] = frame_of(-h, x) @ T(frame_of(-b0, X[None]))
            else:
                if np.isnan(P[0, I[s + "heel"], 0]):
                    d, d0 = P[:, I[s + "foot"]] - P[:, I[s + "ankle"]], rest[I[s + "foot"]] - rest[I[s + "ankle"]]
                else:
                    d, d0 = P[:, I[s + "toe"]] - P[:, I[s + "heel"]], rest[I[s + "toe"]] - rest[I[s + "heel"]]
                d0 = np.array([0, d0[1], -np.hypot(d0[0], d0[2])])
                R[:, k] = frame_of(-d, x) @ T(frame_of(-d0[None], X[None]))
                R[:, k + 1] = R[:, k]
    return R


def joints(root, R):
    J = np.zeros((len(root), 21, 3))
    J[:, 0] = root
    for i in range(1, 21):
        J[:, i] = J[:, PARENT[i]] + np.einsum("nij,j->ni", R[:, PARENT[i]], OFF[i])
    return J


def soles(J, R):
    """Height of the lowest point of each foot."""
    out = []
    for a in (15, 19):
        heel = J[:, a] + np.einsum("nij,j->ni", R[:, a], [0, -0.125, 0.05])
        ball = J[:, a + 1] + np.einsum("nij,j->ni", R[:, a + 1], [0, -0.05, -0.02])
        out.append(np.minimum(heel[:, 1], ball[:, 1]))
    return np.stack(out, 1)


def palms(J, R):
    """Height of the lowest point of each hand, laid flat or not."""
    out = [np.minimum(J[:, b, 1], (J[:, b] + np.einsum("nij,j->ni", R[:, b], [0, -0.17, 0]))[:, 1]) - 0.02 for b in (8, 12)]
    return np.stack(out, 1)


def quaternion(m):
    """x, y, z, w"""
    w = np.sqrt(np.maximum(0, 1 + m[0, 0] + m[1, 1] + m[2, 2])) / 2
    x = np.sqrt(np.maximum(0, 1 + m[0, 0] - m[1, 1] - m[2, 2])) / 2
    y = np.sqrt(np.maximum(0, 1 - m[0, 0] + m[1, 1] - m[2, 2])) / 2
    z = np.sqrt(np.maximum(0, 1 - m[0, 0] - m[1, 1] + m[2, 2])) / 2
    return np.array([np.copysign(x, m[2, 1] - m[1, 2]), np.copysign(y, m[0, 2] - m[2, 0]), np.copysign(z, m[1, 0] - m[0, 1]), w])


def track_bytes(root, R, planted):
    """The guard's own format: examples/motion_guard/track.rs, `Track::to_bytes`."""
    n = len(root)
    q = np.array([[quaternion(m) for m in r] for r in R])
    q /= np.linalg.norm(q, axis=-1, keepdims=True)
    for i in range(1, n):
        q[i] *= np.where((q[i] * q[i - 1]).sum(-1) < 0, -1, 1)[:, None]
    out = b"MGT1" + struct.pack("<I", n) + bytes(int(a) | int(b) << 1 for a, b in planted) + struct.pack("<3f", *root[0])
    first = np.array(struct.unpack("<3f", struct.pack("<3f", *root[0])))

    def channel(v):
        v = np.round(v).astype(np.int64)
        d = np.diff(v, prepend=0)
        return ((d + 32768) % 65536 - 32768).astype("<i2").tobytes()

    for a in range(3):
        out += channel((root[:, a] - first[a]) * 10_000)
    for b in range(21):
        for c in range(4):
            out += channel(q[:, b, c] * 32_767)
    return out


def resample(x, t, to):
    flat = x.reshape(len(x), -1)
    return np.stack([np.interp(to, t, c) for c in flat.T], 1).reshape((len(to),) + x.shape[1:])


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("joints", help="JOINTS.npz from pose.py, or a .bvh recording")
    p.add_argument("scene", help="id of the guard's scene, e.g. back-flip")
    p.add_argument("name", help="short name of this take")
    p.add_argument("--cut", type=float, nargs=2, default=(0, 1e9), help="part of a recording to use (s)")
    p.add_argument("--top", type=float, help="about when the body is highest (s), if it isn't the highest moment")
    p.add_argument("--feet", type=float, nargs=2, metavar=("OFF", "ON"), help="when the feet leave the floor and come back (s after the cut), "
                   "read off the film: for a camera that walks, whose floor seems to rise or sink")
    p.add_argument("--rest", type=float, help="a moment (s) at which the person stands straight, for recordings without a rest pose")
    p.add_argument("--clock", type=float, help="how many times slower than the file to play (default: from free fall)")
    p.add_argument("--mirror", action="store_true", help="swap left and right, for a person who goes over the other shoulder than the game")
    p.add_argument("--smooth", type=float, default=1.0, help="frames of smoothing")
    p.add_argument("--by", default="", help="whose recording it is, and its licence")
    p.add_argument("--source", default="", help="where it is")
    p.add_argument("--model", default="", help="what turned it into 3D")
    p.add_argument("--out", type=Path, default=REPO / "motion_guard/person")
    args = p.parse_args()

    if args.joints.endswith(".bvh"):
        P, t, apart, rest = read_bvh(args.joints, args)
    else:
        P, t, apart, _ = read_video(args.joints, args)
        rest = np.load(args.joints)["rest"] * [-1, 1, -1]
    if args.mirror:
        other = [I[{"l_": "r_", "r_": "l_"}.get(n[:2], n[:2]) + n[2:]] for n in NAMES]
        P, rest, apart = P[:, other] * [-1, 1, 1], rest[other] * [-1, 1, 1], apart[:, other]
    # In the character's size, and with the clock that makes the body fall at 9.81 m/s2: a smaller
    # person turns and lands sooner, and some files give the wrong frame rate.
    leg = lambda P: np.median([np.linalg.norm(P[:, I[s + a]] - P[:, I[s + b]], axis=1) for s in ("l_", "r_") for a, b in (("hip", "knee"),)]) + np.median(
        [np.linalg.norm(P[:, I[s + a]] - P[:, I[s + b]], axis=1) for s in ("l_", "r_") for a, b in (("knee", "ankle"),)]
    )
    size = (np.linalg.norm(OFF[14]) + np.linalg.norm(OFF[15])) / leg(P)
    P, rest = P * size, rest * size
    off, on, ground = flight(P, t, args.top, args.feet)
    fall, _ = free_fall(center_of_mass(smooth(P, 1.0)), t, off + 1, on - 1)
    clock = args.clock or np.sqrt(max(-fall[1], 0.1) / G)
    t = (t - t[0]) * clock
    to = np.arange(0, t[-1], 1 / FPS)
    P, apart, t = resample(P, t, to), resample(apart, t, to), to
    P = smooth(P, args.smooth)
    com = center_of_mass(P)
    off, on, ground = flight(P, t, args.top and args.top * clock, args.feet and [s * clock for s in args.feet])
    acc, miss = free_fall(com, t, off + 1, on - 1)
    turn = np.degrees(np.arctan2(np.hypot(acc[0], acc[2]), -acc[1]))
    print(f"off the floor {t[off]:.2f} s, back {t[on]:.2f} s, in the air {t[on] - t[off]:.2f} s")
    print(f"free fall: {np.linalg.norm(acc):.1f} m/s2 at {turn:.0f} deg from straight down, {100 * miss:.1f} cm off a parabola")

    # Rest pose upright and facing -Z.
    x = rest[I["r_hip"]] - rest[I["l_hip"]]
    rest = (rest - rest[0]) @ frame_of(np.array([0, 1.0, 0]), x)
    R = onto_character(P, rest)
    # Facing -Z at take-off, judged by the hips a little before it.
    k = max(off - 6, 0)
    f = -R[k, 0, :, 2]
    yaw = np.arctan2(-f[0], -f[2])
    c, s = np.cos(-yaw), np.sin(-yaw)
    Y = np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    R, P, com = Y @ R, P @ Y.T, com @ Y.T
    hip = 0.5 * (P[:, I["l_hip"]] + P[:, I["r_hip"]])
    J = joints(np.zeros((len(P), 3)), R)
    root = hip - 0.5 * (J[:, 13] + J[:, 17])
    root -= [root[0, 0], 0, root[0, 2]]
    # Feet on the floor while they carry; in the air the correction passes from one to the other.
    J = joints(root, R)
    fix = -soles(J, R).min(1)
    # A cartwheel stands on its hands while the feet are up, and on neither for a moment.
    feet = np.minimum(lowest(P, "l_"), lowest(P, "r_")) - ground[0]
    air = (feet > 0.10) & (np.arange(len(P)) < off)
    if (feet[:off] > 0.5).any():
        on_hands = air & (feet > 0.35)
        fix[on_hands] = -palms(J, R).min(1)[on_hands]
        between = air & ~on_hands
        fix[between] = np.interp(np.flatnonzero(between), np.flatnonzero(~between), fix[~between])
    fix[off:on] = np.interp(np.arange(off, on), [off - 1, on], [fix[off - 1], fix[on]])
    root[:, 1] += smooth(fix, 1.5)
    J = joints(root, R)
    down = soles(J, R) < 0.03
    down[off:on] = False
    err = 100 * size * np.nanmean(apart[:, [I[n] for n in ("neck", "l_elbow", "r_elbow", "l_wrist", "r_wrist", "l_knee", "r_knee", "l_ankle", "r_ankle")]], axis=1)

    folder = args.out / args.scene
    folder.mkdir(parents=True, exist_ok=True)
    (folder / f"{args.name}.track").write_bytes(track_bytes(root, R, down))
    note = [
        "# A real person, for the motion guard to compare the game with. Written by scripts/video_reference/bake.py.",
        f"by,{args.by}", f"source,{args.source}", f"model,{args.model}",
        *(["mirrored,left and right are swapped"] if args.mirror else []),
        f"takeoff,{t[off]:.4f}", f"touchdown,{t[on]:.4f}",
        f"clock,{clock:.3f}", f"size,{size:.3f}",
        f"free_fall,{np.linalg.norm(acc):.2f},{turn:.1f},{100 * miss:.2f}",
        "error," + ",".join(f"{e:.1f}" for e in err),
    ]
    (folder / f"{args.name}.csv").write_text("\n".join(note) + "\n")
    print(f"size of the character over the person {size:.3f}, clock {clock:.3f} times slower; views disagree by {err.mean():.1f} cm on average, {err.max():.1f} cm at worst")
    print(folder / f"{args.name}.track", len(root), "frames")


if __name__ == "__main__":
    main()
