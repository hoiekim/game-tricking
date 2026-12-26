"""
Bake motion capture of people getting up from the floor into assets/mocap/get_up.csv.

Reads recordings from the CMU Graphics Lab Motion Capture Database in Bruce Hahne's BVH conversion
(see assets/mocap/CREDITS.md) and fits them to the game's character:

1. `retarget` copies the bone directions onto the 21 bones of character_rigged.glb and finds when
   each heel, toe, knee, palm and elbow rests on the floor.
2. `step_in` adds a last short step from the recorded stance into the game's idle stance.
3. `fit` adjusts all frames together (Adam) until the skin stays out of the floor, whatever carries
   weight stays planted, and the motion stays as close and as smooth as the recording.
4. `main` resamples to 30 frames per second and writes the CSV that src/get_up.rs plays.

Usage (Python 3.9+, numpy, scipy, torch; about half an hour on four cores):

    python3 scripts/bake_mocap_get_up.py path/to/cmu-mocap/data assets/mocap/get_up.csv
"""

import json, struct, sys
from pathlib import Path
import numpy as np, torch
import scipy.ndimage as nd
from scipy.spatial.transform import Rotation as Ro, Slerp


# --- Reading the character ---
def load_glb(p):
    b = open(p, "rb").read()
    n = struct.unpack("<I", b[12:16])[0]
    j = json.loads(b[20 : 20 + n])
    bin_ = b[20 + n + 8 :]

    def acc(i):
        a = j["accessors"][i]
        v = j["bufferViews"][a["bufferView"]]
        ct = {5121: "u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}[a["componentType"]]
        c = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}[a["type"]]
        o = v.get("byteOffset", 0) + a.get("byteOffset", 0)
        s = v.get("byteStride", 0)
        it = np.dtype(ct).itemsize * c
        if s and s != it:
            return np.stack([np.frombuffer(bin_, ct, c, o + k * s) for k in range(a["count"])])
        return np.frombuffer(bin_, ct, c * a["count"], o).reshape(a["count"], c)

    return j, acc


G = Path(__file__).resolve().parent.parent / "assets/models/character_rigged.glb"
BONES = [
    "Pelvis",
    "Spine",
    "Chest",
    "Neck",
    "Head",
    "LeftClavicle",
    "LeftUpperArm",
    "LeftForearm",
    "LeftHand",
    "RightClavicle",
    "RightUpperArm",
    "RightForearm",
    "RightHand",
    "LeftThigh",
    "LeftShin",
    "LeftFoot",
    "LeftToe",
    "RightThigh",
    "RightShin",
    "RightFoot",
    "RightToe",
]
PAR = [-1, 0, 1, 2, 3, 2, 5, 6, 7, 2, 9, 10, 11, 0, 13, 14, 15, 0, 17, 18, 19]


def qm(q):
    x, y, z, w = np.asarray(q, float) / np.linalg.norm(q)
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ]
    )


j, acc = load_glb(G)
N = j["nodes"]
name = {n["name"]: i for i, n in enumerate(N)}
# Bind pose: joint positions and rotations
bp = np.zeros((21, 3))
br = np.zeros((21, 3, 3))
for i, b in enumerate(BONES):
    n = N[name[b]]
    t = np.array(n["translation"], float)
    r = qm(n["rotation"])
    if PAR[i] < 0:
        bp[i] = t
        br[i] = r
    else:
        bp[i] = bp[PAR[i]] + br[PAR[i]] @ t
        br[i] = br[PAR[i]] @ r
# Skin: vertices with the bones that move them and their weights
V = []
J = []
W = []
sk = [N[k]["name"] for k in j["skins"][0]["joints"]]
rm = np.array([BONES.index(s) for s in sk])
for m in j["meshes"]:
    a = m["primitives"][0]["attributes"]
    V.append(acc(a["POSITION"]))
    J.append(rm[acc(a["JOINTS_0"])])
    w = acc(a["WEIGHTS_0"])
    W.append(w if w.dtype.kind == "f" else w / 255.0)
V = np.concatenate(V).astype(float)
J = np.concatenate(J)
W = np.concatenate(W).astype(float)

# --- Reading a recording: names, parents, world positions and rotations ---
S = 0.0254 / 0.45  # CMU units to metres


def load_bvh(path):
    t = open(path).read().split("MOTION")
    names = []
    par = []
    off = []
    ch = []
    stack = []
    cur = None
    for ln in t[0].splitlines():
        w = ln.split()
        if not w:
            continue
        if w[0] in ("ROOT", "JOINT"):
            names.append(w[1])
            par.append(stack[-1] if stack else -1)
            off.append(None)
            ch.append([])
            cur = len(names) - 1
        elif w[0] == "End":
            names.append(names[cur] + "_end")
            par.append(stack[-1])
            off.append(None)
            ch.append([])
            cur = len(names) - 1
        elif w[0] == "{":
            stack.append(cur)
        elif w[0] == "}":
            stack.pop()
        elif w[0] == "OFFSET":
            off[cur] = [float(x) * S for x in w[1:4]]
        elif w[0] == "CHANNELS":
            ch[cur] = w[2:]
    L = t[1].strip().splitlines()
    ft = float(L[1].split()[-1])
    D = np.array([[float(x) for x in l.split()] for l in L[2:]])
    return names, par, np.array(off), ch, ft, D


def ax(a, d):
    c, s = np.cos(a), np.sin(a)
    o = np.ones_like(a)
    z = np.zeros_like(a)
    m = {
        "X": [o, z, z, z, c, -s, z, s, c],
        "Y": [c, z, s, z, o, z, -s, z, c],
        "Z": [c, -s, z, s, c, z, z, z, o],
    }[d]
    return np.stack(m, -1).reshape(-1, 3, 3)


def fk(path):
    n, p, off, ch, ft, D = load_bvh(path)
    N = len(D)
    R = np.zeros((N, len(n), 3, 3))
    P = np.zeros((N, len(n), 3))
    k = 0
    for j in range(len(n)):
        r = np.tile(np.eye(3), (N, 1, 1))
        t = np.tile(off[j], (N, 1))
        for c in ch[j]:
            v = D[:, k]
            k += 1
            if c.endswith("position"):
                t = t.copy()
                t[:, "XYZ".index(c[0])] = v * S if j == 0 else t[:, "XYZ".index(c[0])]
            else:
                r = r @ ax(np.radians(v), c[0])
        if p[j] < 0:
            R[:, j] = r
            P[:, j] = t
        else:
            R[:, j] = R[:, p[j]] @ r
            P[:, j] = P[:, p[j]] + np.einsum("nij,nj->ni", R[:, p[j]], t)
    return n, p, P, R, ft


# --- Fitting ---
torch.set_default_dtype(torch.float32)
B = {b: i for i, b in enumerate(BONES)}
FPS = 60
Y180 = np.diag([-1.0, 1, -1])


def arc(a, b):
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v = np.cross(a, b)
    c = a @ b
    if np.linalg.norm(v) < 1e-8:
        return np.eye(3)
    return Ro.from_rotvec(v / np.linalg.norm(v) * np.arctan2(np.linalg.norm(v), c)).as_matrix()


# CMU joint for each bone, and for limb bones the next joint along (bone, CMU joint)
SRC = {"Pelvis": "Hips", "Spine": "Spine", "Chest": "Spine1", "Neck": "Neck1", "Head": "Head"}
for s in ("Left", "Right"):
    SRC.update(
        {
            s + "Clavicle": s + "Shoulder",
            s + "UpperArm": s + "Arm",
            s + "Forearm": s + "ForeArm",
            s + "Hand": s + "Hand",
            s + "Thigh": s + "UpLeg",
            s + "Shin": s + "Leg",
            s + "Foot": s + "Foot",
            s + "Toe": s + "ToeBase",
        }
    )
CH = {}
for s in ("Left", "Right"):
    CH.update(
        {
            s + "UpperArm": (s + "Forearm", s + "ForeArm"),
            s + "Forearm": (s + "Hand", s + "Hand"),
            s + "Thigh": (s + "Shin", s + "Leg"),
            s + "Shin": (s + "Foot", s + "Foot"),
        }
    )
# The game's idle stance: rotation of every bone while standing still (x, y, z, w)
IDLE = Ro.from_quat(
    [
        [-0.0055, 0.0014, 0.0024, 1.0000],
        [-0.0024, 0.0116, 0.0077, 0.9999],
        [0.0136, 0.0242, 0.0139, 0.9995],
        [0.0142, 0.0162, 0.0101, 0.9997],
        [0.0030, 0.0040, 0.0051, 1.0000],
        [0.0136, 0.0209, 0.0138, 0.9996],
        [0.0332, 0.0221, -0.0572, 0.9976],
        [0.1503, 0.0152, -0.0594, 0.9867],
        [0.1798, 0.0134, -0.0598, 0.9818],
        [0.0136, 0.0261, 0.0139, 0.9995],
        [0.0219, 0.0256, 0.0740, 0.9967],
        [0.1196, 0.0327, 0.0712, 0.9897],
        [0.1492, 0.0348, 0.0701, 0.9857],
        [0.0331, 0.0006, -0.0190, 0.9993],
        [-0.0322, 0.0018, -0.0189, 0.9993],
        [-0.0322, 0.0018, -0.0189, 0.9993],
        [-0.0322, 0.0018, -0.0189, 0.9993],
        [0.0050, 0.0016, 0.0239, 0.9997],
        [-0.0298, 0.0008, 0.0239, 0.9993],
        [-0.0298, 0.0008, 0.0239, 0.9993],
        [-0.0298, 0.0008, 0.0239, 0.9993],
    ]
).as_matrix()
# Arms of the bind pose turned to hang down, as in character.rs `apose_rest_offset`
AP = np.tile(np.eye(3), (21, 1, 1))
for b, a in (("LeftUpperArm", 11), ("LeftForearm", 4), ("RightUpperArm", -11), ("RightForearm", -4)):
    AP[B[b]] = Ro.from_euler("z", a, degrees=True).as_matrix()
IDLE = IDLE @ AP
IDLE_P = np.array([-0.0071, 0.9376, -0.0171]) + IDLE[0] @ [0, bp[0, 1] - 0.94, 0]


def retarget(clip, t0, t1):
    """Times, bone rotations relative to the bind pose, pelvis path and contacts at 60 fps."""
    n, p, P, R, ft = fk(clip)
    ix = n.index
    T = np.arange(t0, t1, 1 / FPS)
    f = np.clip((T / ft).round().astype(int), 0, len(P) - 1)
    # CMU rest offsets in world (zero rotations): rebuild from bvh
    nn, pp, off, ch, _, _ = load_bvh(clip)
    rp = np.zeros((len(nn), 3))
    for i in range(1, len(nn)):
        rp[i] = rp[pp[i]] + off[i]
    Q = np.zeros((len(f), 21, 3, 3))
    for b in BONES:
        i = B[b]
        r = Y180 @ R[f][:, ix(SRC[b])] @ Y180
        A = np.eye(3)
        if b in CH:
            g = bp[B[CH[b][0]]] - bp[i]
            c = Y180 @ (rp[ix(CH[b][1])] - rp[ix(SRC[b])])
            A = arc(g, c)
        elif b.endswith("Hand"):
            s = b[:-4]
            g = np.array([(-0.03 if s == "Left" else 0.03), -0.18, -0.02])
            c = Y180 @ (rp[ix(s + "HandIndex1")] - rp[ix(s + "Hand")])
            A = arc(g, c)
        Q[:, i] = r @ A
    # In CMU's reference pose the spine is not upright: standing people read as bent forward (degrees)
    for b, bias in (
        ("Pelvis", 14),
        ("Spine", 28),
        ("Chest", 22),
        ("LeftClavicle", 22),
        ("RightClavicle", 22),
        ("Neck", 14),
        ("Head", 27),
    ):
        Q[:, B[b]] = Q[:, B[b]] @ Ro.from_euler("x", bias, degrees=True).as_matrix()
    # feet: level when standing at the end
    st = slice(int((t1 - 0.1) / ft) - 6, int((t1 - 0.1) / ft) + 6)
    for s in ("Left", "Right"):
        for b in (s + "Foot", s + "Toe"):
            r = Y180 @ R[st][:, ix(SRC[b])] @ Y180
            tv = Y180 @ (rp[ix(s + "ToeBase")] - rp[ix(s + "Foot")])
            m = Ro.from_matrix(r).mean().as_matrix()
            h = m @ (tv / np.linalg.norm(tv))
            yaw = np.arctan2(-h[0], -h[2])
            C = m.T @ Ro.from_euler("y", yaw).as_matrix()
            Q[:, B[b]] = (Y180 @ R[f][:, ix(SRC[b])] @ Y180) @ C
    k = np.linalg.norm(bp[B["LeftThigh"]] - bp[B["LeftShin"]]) + np.linalg.norm(
        bp[B["LeftShin"]] - bp[B["LeftFoot"]]
    )
    leg = np.linalg.norm(off[ix("LeftLeg")]) + np.linalg.norm(off[ix("LeftFoot")])
    root = (P[f][:, 0] @ Y180) * (k / leg)
    pts = {}
    for s in ("Left", "Right"):
        pts[s + "Heel"] = P[:, ix(s + "Foot")]
        pts[s + "Toe"] = P[:, ix(s + "ToeBase")]
        pts[s + "Knee"] = P[:, ix(s + "Leg")]
        pts[s + "Palm"] = P[:, ix(s + "HandIndex1")]
        pts[s + "Elbow"] = P[:, ix(s + "ForeArm")]
    con = {}
    w = int(0.05 / ft)
    for q, x in pts.items():
        v = np.zeros(len(x))
        v[w:-w] = np.linalg.norm(x[2 * w :] - x[: -2 * w], axis=1) / (2 * w * ft)
        a, b_ = int(t0 / ft), int(t1 / ft)
        h = x[:, 1]
        lo = np.percentile(h[a:b_], 3)
        thr = dict(Heel=0.045, Toe=0.035, Knee=0.05, Palm=0.05, Elbow=0.05)[
            q.replace("Left", "").replace("Right", "")
        ]
        c = (h < lo + thr) & (v < 0.22)
        con[q] = c[f]
    return T, Q, root, con


def patches():
    """Skin vertices that carry weight."""
    dom = J[np.arange(len(J)), W.argmax(1)]
    o = {}
    for s in ("Left", "Right"):
        ank, toe, kn, ha = bp[B[s + "Foot"]], bp[B[s + "Toe"]], bp[B[s + "Shin"]], bp[B[s + "Hand"]]
        sole = (V[:, 1] < 0.012) & (np.sign(V[:, 0]) == np.sign(ank[0]))
        o[s + "Heel"] = np.where(sole & (V[:, 2] > 0.05))[0]
        o[s + "Toe"] = np.where(sole & (V[:, 2] < -0.04))[0]
        o[s + "Knee"] = np.where(
            (np.abs(V[:, 1] - kn[1] - 0.0) < 0.05)
            & (V[:, 2] < -0.045)
            & (np.sign(V[:, 0]) == np.sign(ank[0]))
            & np.isin(dom, [B[s + "Shin"], B[s + "Thigh"]])
        )[0]
        # Only palmar vertices belong in the floor contact patch (not the back of the hand).
        h_idx = np.where(dom == B[s + "Hand"])[0]
        sgn = 1.0 if s == "Left" else -1.0
        palm_n = np.array([sgn * 0.9047, -0.1392, 0.4028])
        palm_n /= np.linalg.norm(palm_n)
        rel = V[h_idx] - ha
        o[s + "Palm"] = h_idx[(rel @ palm_n) > 0.005]
        o[s + "Elbow"] = np.where(
            (np.abs(V[:, 1] - bp[B[s + "Forearm"]][1]) < 0.04)
            & (V[:, 2] > 0.02)
            & np.isin(dom, [B[s + "Forearm"], B[s + "UpperArm"]])
        )[0]
    return o


PATCH = patches()


def clean(c, mn=6):
    """Closes short gaps in a contact track, drops short contacts, returns runs."""
    c = c.copy()
    n = len(c)

    def runs(v):
        r = []
        s = None
        for i in range(n + 1):
            if i < n and c[i] == v:
                if s is None:
                    s = i
            elif s is not None:
                r.append((s, i))
                s = None
        return r

    for a, b in runs(False):
        if b - a < 5 and a > 0 and b < n:
            c[a:b] = True
    for a, b in runs(True):
        if b - a < mn:
            c[a:b] = False
    return c, [r for r in runs(True)]


def rotm(w):
    th = (w * w).sum(-1, keepdim=True).add(1e-12).sqrt()[..., None]
    x, y, z = w.unbind(-1)
    o = torch.zeros_like(x)
    K = torch.stack([o, -z, y, z, o, -x, -y, x, o], -1).reshape(*w.shape[:-1], 3, 3)
    return torch.eye(3) + torch.sin(th) / th * K + (1 - torch.cos(th)) / th**2 * (K @ K)


bpT = torch.tensor(bp, dtype=torch.float32)


def joints(root, R):
    P = [root]
    for i in range(1, 21):
        P.append(P[PAR[i]] + (R[:, PAR[i]] @ (bpT[i] - bpT[PAR[i]])))
    return torch.stack(P, 1)


class Skin:
    def __init__(s, idx):
        s.v = torch.tensor(V[idx], dtype=torch.float32)
        s.j = torch.tensor(J[idx].astype(np.int64))
        s.w = torch.tensor(W[idx], dtype=torch.float32)
        s.l = s.v[:, None] - bpT[s.j]

    def __call__(s, P, R):
        return ((torch.einsum("tnkij,nkj->tnki", R[:, s.j], s.l) + P[:, s.j]) * s.w[None, ..., None]).sum(2)


def step_in(Q, root, con, n=44):
    """Adds the last short steps from the clip's wide stance into the game's idle stance."""
    T = len(Q)
    last = Q[-1]
    rt = root[-1]
    P = joints(torch.tensor(rt[None], dtype=torch.float32), torch.tensor(last[None], dtype=torch.float32))[
        0
    ].numpy()
    fl, fr = P[B["LeftFoot"]], P[B["RightFoot"]]
    f = last[0] @ [0, 0, -1]
    y = np.arctan2(-f[0], -f[2])
    lr = fr - fl
    y2 = np.arctan2(-lr[2], lr[0])
    # heading square to the feet
    d = (y2 - y + np.pi) % (2 * np.pi) - np.pi
    y = y + 0.5 * d
    Yr = Ro.from_euler("y", y).as_matrix()
    endR = Yr @ IDLE
    PI = joints(
        torch.tensor(IDLE_P[None], dtype=torch.float32), torch.tensor(IDLE[None], dtype=torch.float32)
    )[0].numpy()
    mid = (fl + fr) / 2
    c = (PI[B["LeftFoot"]] + PI[B["RightFoot"]]) / 2
    endp = Yr @ (IDLE_P - [c[0], 0, c[2]]) + [mid[0], 0, mid[2]]
    hold = 14
    Q2 = np.zeros((n + hold, 21, 3, 3))
    r2 = np.zeros((n + hold, 3))
    u = np.clip(np.arange(1, n + hold + 1) / n, 0, 1)
    s = u * u * u * (u * (6 * u - 15) + 10)
    for i in range(21):
        sl = Slerp([0, 1], Ro.from_matrix(np.stack([last[i], endR[i]])))
        Q2[:, i] = sl(s).as_matrix()
    r2[:] = rt + (endp - rt) * s[:, None]
    ends = joints(
        torch.tensor(endp[None], dtype=torch.float32), torch.tensor(endR[None], dtype=torch.float32)
    )[0].numpy()
    # which foot goes first: the one with less weight on it
    first = "Left" if np.linalg.norm((fl - rt)[[0, 2]]) > np.linalg.norm((fr - rt)[[0, 2]]) else "Right"
    win = {first: (0.04, 0.46), ("Right" if first == "Left" else "Left"): (0.50, 0.92)}
    foot = {}
    for sd in ("Left", "Right"):
        a, b = win[sd]
        p0 = P[B[sd + "Foot"]]
        p1 = ends[B[sd + "Foot"]]
        w = np.clip((u - a) / (b - a), 0, 1)
        sm = w * w * (3 - 2 * w)
        lift = np.sin(np.pi * w) ** 1.5 * 0.055
        foot[sd] = p0 + (p1 - p0) * sm[:, None] + np.stack([0 * w, lift, 0 * w], 1)
        foot[sd][:, 1] = p1[1] + lift
        sl = Slerp([0, 1], Ro.from_matrix(np.stack([last[B[sd + "Foot"]], endR[B[sd + "Foot"]]])))
        fr_ = (
            sl(sm).as_matrix()
            @ Ro.from_euler("x", (-0.35 * np.sin(np.pi * w) * (1 - w))[:, None]).as_matrix()
        )
        Q2[:, B[sd + "Foot"]] = fr_
        Q2[:, B[sd + "Toe"]] = sl(sm).as_matrix()
        on = (w <= 0) | (w >= 1)
        for q in ("Heel", "Toe"):
            con[sd + q] = np.concatenate([con[sd + q], on])
    for q in con:
        if len(con[q]) == T:
            con[q] = np.concatenate([con[q], np.zeros(n + hold, bool)])
    return np.concatenate([Q, Q2]), np.concatenate([root, r2]), con, foot, T


def fit(clip, t0, t1, iters=700):
    T, Q, root, con = retarget(clip, t0, t1)
    root = root - root[0] * [1, 0, 1]
    Q, root, con, foot, Tm = step_in(Q, root, con)
    N = len(Q)
    print(clip, N, {k: clean(v)[1] for k, v in con.items()})
    Rt = torch.tensor(Q, dtype=torch.float32)
    rt = torch.tensor(root, dtype=torch.float32)
    rng = np.random.default_rng(0)
    dom = J[np.arange(len(J)), W.argmax(1)]
    idx = np.concatenate(
        [rng.choice(np.where(dom == b)[0], min(70, (dom == b).sum()), False) for b in range(21)]
    )
    body = Skin(idx)
    ps = {k: Skin(v if len(v) < 60 else rng.choice(v, 60, False)) for k, v in PATCH.items()}
    w = torch.zeros(N, 21, 3, requires_grad=True)
    dr = torch.zeros(N, 3, requires_grad=True)
    with torch.no_grad():
        P = joints(rt, Rt)
        y = body(P, Rt)[..., 1].min(1)[0]
        # start above the floor
        dr[:, 1] = torch.tensor(nd.gaussian_filter1d((-y).numpy(), 6), dtype=torch.float32)
    wb = torch.ones(21)
    wb[[B[s + "Hand"] for s in ("Left", "Right")]] = 0.12
    wb[[B[s + x] for s in ("Left", "Right") for x in ("Foot", "Toe")]] = 0.25
    wb[[B[s + x] for s in ("Left", "Right") for x in ("Thigh", "Shin", "Forearm", "UpperArm")]] = 0.45
    wb[[5, 9]] = 0.6
    pin = torch.zeros(N)
    pin[-14:] = 1
    pin[-26:-14] = torch.linspace(0, 1, 12)
    C = {k: clean(v) for k, v in con.items()}
    P0 = joints(rt, Rt)
    acc0 = (P0[2:] - 2 * P0[1:-1] + P0[:-2]).detach()
    footT = {s: torch.tensor(foot[s], dtype=torch.float32) for s in foot}
    opt = torch.optim.Adam([w, dr], lr=0.01)
    for it in range(iters):
        if it == int(iters * 0.6):
            for g in opt.param_groups:
                g["lr"] = 0.003
        if it == int(iters * 0.88):
            for g in opt.param_groups:
                g["lr"] = 0.0008
        R = Rt @ rotm(w)
        r = rt + dr
        P = joints(r, R)
        v = body(P, R)
        L = (
            0.35 * ((w**2).sum(-1) * wb).sum()
            + 20 * (pin[:, None] * (w**2).sum(-1)).sum()
            + 200 * (pin[:, None] * dr[:, [1]] ** 2).sum()
        )
        L = L + 1.5 * ((dr[:, [0, 2]] ** 2).sum()) * 0.3
        L = (
            L
            + 40 * ((w[1:] - w[:-1]) ** 2).sum() * 0.5
            + 400 * ((w[2:] - 2 * w[1:-1] + w[:-2]) ** 2).sum() * 0.5
        )
        a = P[2:] - 2 * P[1:-1] + P[:-2]
        L = L + 3e3 * ((a - acc0) ** 2).sum()
        pen = torch.relu(-v[..., 1])
        L = L + 900 * (pen**2).sum()
        low = v[..., 1].min(1)[0]
        L = L + 300 * (torch.relu(low - 0.003) ** 2).sum()
        for k, (c, runs) in C.items():
            q = ps[k](P, R)
            for a_, b_ in runs:
                x = q[a_:b_]
                if k.endswith("Palm"):
                    h = x[..., 1]
                    L = L + 60 * (torch.relu(h - 0.012) ** 2).sum()
                    side = "Left" if k.startswith("Left") else "Right"
                    sgn = 1.0 if side == "Left" else -1.0
                    pn = torch.tensor([sgn * 0.9047, -0.1392, 0.4028], dtype=torch.float32)
                    pn = pn / pn.norm()
                    palm_y = (R[a_:b_, B[side + "Hand"]] @ pn)[..., 1]
                    L = L + 200 * (torch.relu(palm_y + 0.85) ** 2).sum()
                elif k.endswith(("Heel", "Toe")):
                    L = L + 14 * (x[..., 1] ** 2).sum()
                else:
                    L = L + 300 * (x[..., 1].min(1)[0] ** 2).sum()
                # planted points do not move
                m = x.mean(1)[:, [0, 2]] if not k.endswith("Palm") else x.mean(1)[:, [0, 2]]
                L = (
                    L
                    + 700 * ((m - m.mean(0, keepdim=True)) ** 2).sum()
                    + 2500 * ((m[1:] - m[:-1]) ** 2).sum()
                )
        for s in footT:
            L = L + 500 * ((P[Tm:, B[s + "Foot"]] - footT[s]) ** 2).sum()
        opt.zero_grad()
        L.backward()
        opt.step()
        if it % 175 == 0 or it == iters - 1:
            print(
                it,
                round(L.item(), 3),
                "pen max %.3f" % pen.max().item(),
                "float max %.3f" % low.max().item(),
                "dev deg mean %.1f max %.1f"
                % (
                    np.degrees(w.detach().norm(dim=-1).mean().item()),
                    np.degrees(w.detach().norm(dim=-1).max().item()),
                ),
                flush=True,
            )
    with torch.no_grad():
        R = Rt @ rotm(w)
        r = rt + dr
        P = joints(r, R)
        for k, (c, runs) in C.items():
            q = ps[k](P, R).mean(1)
            print(
                "  ",
                k,
                [
                    (
                        a,
                        b,
                        "slide %.3f"
                        % (q[a:b][:, [0, 2]] - q[a:b][:, [0, 2]].mean(0)).norm(dim=1).max().item(),
                    )
                    for a, b in runs
                ],
            )
    return dict(
        R=R.numpy(),
        P=P.numpy(),
        r=r.numpy(),
        Tm=Tm,
    )


# Recording, start and end of the get up (s)
CLIPS = {
    "front_a": ("140/140_01.bvh", 0.95, 4.75),
    "front_b": ("139/139_16.bvh", 0.85, 3.85),
    "side_a": ("140/140_03.bvh", 1.0, 6.35),
    "side_b": ("140/140_04.bvh", 1.5, 6.95),
    "back_a": ("140/140_08.bvh", 0.75, 5.6),
    "back_b": ("140/140_09.bvh", 0.6, 4.8),
}


# --- Writing the CSV ---
ELBOW_TWIST = 36  # degrees


def main():
    dom = J[np.arange(len(J)), W.argmax(1)]
    o = [
        "# Getting up from the floor, for src/get_up.rs. Made by scripts/bake_mocap_get_up.py from",
        "# motion capture by the CMU Graphics Lab (see CREDITS.md).",
        "# offset,bone,x,y,z: joint of a bone in the frame of its parent",
        "# skin,bone it belongs to,then bone,weight,x,y,z for each bone that moves it",
        "# clip,name,fps,frame that stands,last frame that lies",
        "# f,pelvis x,y,z (mm),21 bone rotations (x,y,z,w)",
    ]
    f = lambda x: ("%.4f" % x).rstrip("0").rstrip(".") if abs(x) >= 5e-5 else "0"
    row = lambda t, b, v: o.append(",".join([t, str(b)] + [f(x) for x in v]))
    for i in range(1, 21):
        row("offset", i, AP[PAR[i]] @ (bp[i] - bp[PAR[i]]))
    for i in range(21):
        n = np.where(dom == i)[0]
        q = V[n]
        if not len(q):
            continue
        k = [np.argmax(((q - q.mean(0)) ** 2).sum(1))]
        for _ in range(min(15, len(q) - 1)):
            k.append(np.argmax(((q[:, None] - q[k][None]) ** 2).sum(2).min(1)))
        for m in n[k]:
            w = np.zeros(21)
            np.add.at(w, J[m], W[m])
            bs = [b for b in np.argsort(-w) if w[b] > 0.04]
            t = w[bs].sum()
            bs = [i] + [b for b in bs if b != i]
            o.append(
                f"skin,{i},"
                + ",".join(
                    f"{b}," + ",".join(f(x) for x in [w[b] / t, *(AP[b] @ (V[m] - bp[b]))]) for b in bs
                )
            )
    OUT = 30
    STEP = 60 // OUT
    for name in sorted(CLIPS):
        z = fit(Path(sys.argv[1]) / CLIPS[name][0], *CLIPS[name][1:])
        R = z["R"] @ np.swapaxes(AP, 1, 2)[None]
        r = z["r"]
        Tm = int(z["Tm"])
        N = len(R)
        # CMU's elbows bend askew of the upper arm: turn it about its own length until they bend forwards
        twist = np.clip((np.arange(N) - Tm) / 40, 0, 1)
        twist = ELBOW_TWIST * (1 - twist**2 * (3 - 2 * twist))
        for side, sign in (("Left", 1), ("Right", -1)):
            turn = Ro.from_euler("y", sign * twist[:, None], degrees=True).as_matrix()
            R[:, B[side + "UpperArm"]] = R[:, B[side + "UpperArm"]] @ turn
        # lying: before the pelvis or the head has moved more than a hand's width
        P = z["P"]
        mv = np.linalg.norm(P[:, [0, 2, 4, 14, 18]] - P[0][[0, 2, 4, 14, 18]], axis=2).max(1)
        lies = int(np.argmax(mv > 0.05))
        end = N - 12
        idx = np.arange(0, end, STEP)
        q = np.stack([Ro.from_matrix(R[idx][:, i]).as_quat() for i in range(21)], 1)
        for t in range(1, len(q)):
            q[t] *= np.where((q[t] * q[t - 1]).sum(-1, keepdims=True) < 0, -1, 1)
        o.append(f"clip,{name},{OUT},{Tm//STEP},{max(lies//STEP,0)}")
        for t, i in enumerate(idx):
            o.append(
                "f,"
                + ",".join("%.1f" % (x * 1000) for x in r[i])
                + ","
                + ",".join(f(x) for x in q[t].ravel())
            )
        print(name, "frames", len(idx), "stands", Tm // STEP, "lies", lies // STEP)
    open(sys.argv[2], "w").write("\n".join(o) + "\n")


if __name__ == "__main__":
    main()
