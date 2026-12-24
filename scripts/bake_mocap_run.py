"""
Bake a motion-capture run (BVH) into a looping reference cycle for the ragdoll (issue #1).

Reads a BVH clip, finds the straight, steady-speed parts, cuts them into gait cycles at left-foot
strikes, averages the cycles in phase, and retargets the result onto the ragdoll's 10 joints
using the same angle conventions as `ParkourWorld::measure_joint_angles`:

- spherical joints (spine, neck, shoulders, hips): nalgebra Euler angles (roll x, pitch y, yaw z,
  R = Rz * Ry * Rx) of `q_parent^-1 * q_child`, relative to the ragdoll's rest pose (limbs hanging
  down, character facing -Z, left at -X, +Y up);
- hinges: knee flexion is negative, elbow flexion is positive (radians).

Writes two CSV files next to each other:

- `<out>_cycle.csv`: one averaged cycle resampled to N phase samples (phase 0 = left foot strike):
  joint targets, pelvis height offset and per-foot contact flags.
- `<out>_track.csv`: the steady part of the raw clip in game axes (seconds, metres) with foot and
  pelvis positions, so `gait_metrics` can score the reference with the same code as the sim.

Usage (Python 3.9+, numpy):

    python3 scripts/bake_mocap_run.py Neutral_FR.bvh assets/mocap/run_neutral \
        [--frame-cut START END] [--samples 64]

Joint names are matched against the XSens names used by 100STYLE and common alternatives; pass
`--map segment=JointName` to override one.
"""

import argparse
import math
import sys

import numpy as np

# Candidate BVH joint names for each ragdoll segment (first match wins).
SEGMENTS = {
    "pelvis": ["Hips", "Pelvis", "Root"],
    "torso": ["Chest4", "Chest3", "Spine3", "Spine2", "UpperChest", "Chest2", "Chest", "Spine1"],
    "head": ["Head"],
    "l_uarm": ["LeftShoulder", "LeftArm", "LeftUpperArm"],
    "l_farm": ["LeftElbow", "LeftForeArm", "LeftLowerArm"],
    "r_uarm": ["RightShoulder", "RightArm", "RightUpperArm"],
    "r_farm": ["RightElbow", "RightForeArm", "RightLowerArm"],
    "l_thigh": ["LeftHip", "LeftUpLeg", "LeftUpperLeg", "LeftThigh"],
    "l_shin": ["LeftKnee", "LeftLeg", "LeftLowerLeg", "LeftShin"],
    "r_thigh": ["RightHip", "RightUpLeg", "RightUpperLeg", "RightThigh"],
    "r_shin": ["RightKnee", "RightLeg", "RightLowerLeg", "RightShin"],
    "l_foot": ["LeftAnkle", "LeftFoot"],
    "r_foot": ["RightAnkle", "RightFoot"],
    "l_toe": ["LeftToe", "LeftToeBase", "LeftToes"],
    "r_toe": ["RightToe", "RightToeBase", "RightToes"],
}
# When a collar/clavicle sits between torso and upper arm, "LeftShoulder" is the clavicle in
# Mixamo-style rigs but the upper arm in XSens-style rigs (which call the clavicle "LeftCollar").
CLAVICLE_NAMES = {"LeftCollar", "RightCollar"}

CONTACT_HEIGHT = 0.05  # m, same as src/gait_metrics.rs


# ----------------------------------------------------------------------------------------------
# Quaternions (w, x, y, z)
# ----------------------------------------------------------------------------------------------
def q_mul(a, b):
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array(
        [
            aw * bw - ax * bx - ay * by - az * bz,
            aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
        ]
    )


def q_conj(q):
    return np.array([q[0], -q[1], -q[2], -q[3]])


def q_axis_angle(axis, angle):
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    s = math.sin(angle / 2.0)
    return np.array([math.cos(angle / 2.0), axis[0] * s, axis[1] * s, axis[2] * s])


def q_rotate(q, v):
    p = np.array([0.0, v[0], v[1], v[2]])
    return q_mul(q_mul(q, p), q_conj(q))[1:]


def q_from_to(a, b):
    """Shortest-arc rotation taking unit vector a to unit vector b."""
    a = np.asarray(a, float) / np.linalg.norm(a)
    b = np.asarray(b, float) / np.linalg.norm(b)
    d = float(np.dot(a, b))
    if d < -0.999999:
        perp = np.cross([1.0, 0.0, 0.0], a)
        if np.linalg.norm(perp) < 1e-6:
            perp = np.cross([0.0, 1.0, 0.0], a)
        return q_axis_angle(perp, math.pi)
    c = np.cross(a, b)
    q = np.array([1.0 + d, c[0], c[1], c[2]])
    return q / np.linalg.norm(q)


def q_from_matrix(m):
    t = m[0, 0] + m[1, 1] + m[2, 2]
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        q = [0.25 * s, (m[2, 1] - m[1, 2]) / s, (m[0, 2] - m[2, 0]) / s, (m[1, 0] - m[0, 1]) / s]
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        s = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = [(m[2, 1] - m[1, 2]) / s, 0.25 * s, (m[0, 1] + m[1, 0]) / s, (m[0, 2] + m[2, 0]) / s]
    elif m[1, 1] > m[2, 2]:
        s = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = [(m[0, 2] - m[2, 0]) / s, (m[0, 1] + m[1, 0]) / s, 0.25 * s, (m[1, 2] + m[2, 1]) / s]
    else:
        s = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = [(m[1, 0] - m[0, 1]) / s, (m[0, 2] + m[2, 0]) / s, (m[1, 2] + m[2, 1]) / s, 0.25 * s]
    q = np.array(q)
    return q / np.linalg.norm(q)


def q_to_euler_xyz(q):
    """nalgebra `UnitQuaternion::euler_angles()`: (roll, pitch, yaw) with R = Rz(yaw) Ry(pitch) Rx(roll)."""
    w, x, y, z = q
    m20 = 2 * (x * z - w * y)
    m21 = 2 * (y * z + w * x)
    m22 = 1 - 2 * (x * x + y * y)
    m10 = 2 * (x * y + w * z)
    m00 = 1 - 2 * (y * y + z * z)
    if abs(m20) < 1.0 - 1e-6:
        roll = math.atan2(m21, m22)
        pitch = -math.asin(max(-1.0, min(1.0, m20)))
        yaw = math.atan2(m10, m00)
    else:
        m01 = 2 * (x * y - w * z)
        m11 = 1 - 2 * (x * x + z * z)
        roll = 0.0
        pitch = -math.copysign(math.pi / 2.0, m20)
        yaw = math.atan2(-m01, m11)
    return roll, pitch, yaw


def q_slerp(a, b, u):
    a = np.asarray(a, dtype=float)
    b = np.asarray(b, dtype=float)
    d = float(np.dot(a, b))
    if d < 0.0:
        b, d = -b, -d
    if d > 0.9995:
        q = a + u * (b - a)
        return q / np.linalg.norm(q)
    th = math.acos(min(1.0, d))
    return (math.sin((1 - u) * th) * a + math.sin(u * th) * b) / math.sin(th)


def q_average(qs):
    """Sign-aligned normalized mean of nearby quaternions."""
    ref = qs[0]
    acc = np.zeros(4)
    for q in qs:
        acc += q if np.dot(q, ref) >= 0 else -q
    return acc / np.linalg.norm(acc)


# ----------------------------------------------------------------------------------------------
# BVH
# ----------------------------------------------------------------------------------------------
class Joint:
    def __init__(self, name, parent):
        self.name = name
        self.parent = parent
        self.offset = np.zeros(3)
        self.channels = []
        self.children = []
        self.end_offset = None


def parse_bvh(path):
    tokens = open(path).read().split()
    i = 0
    joints = []
    stack = []
    current = None
    while tokens[i] != "MOTION":
        t = tokens[i]
        if t in ("ROOT", "JOINT"):
            j = Joint(tokens[i + 1], stack[-1] if stack else None)
            if j.parent is not None:
                j.parent.children.append(j)
            joints.append(j)
            current = j
            i += 2
        elif t == "End":
            current = ("end", stack[-1])
            i += 2
        elif t == "{":
            stack.append(current)
            i += 1
        elif t == "}":
            stack.pop()
            i += 1
        elif t == "OFFSET":
            off = np.array([float(tokens[i + 1]), float(tokens[i + 2]), float(tokens[i + 3])])
            if isinstance(current, tuple):
                current[1].end_offset = off
            else:
                current.offset = off
            i += 4
        elif t == "CHANNELS":
            n = int(tokens[i + 1])
            current.channels = tokens[i + 2 : i + 2 + n]
            i += 2 + n
        else:
            i += 1
    i += 1  # MOTION
    assert tokens[i] == "Frames:"
    n_frames = int(tokens[i + 1])
    assert tokens[i + 2] == "Frame" and tokens[i + 3] == "Time:"
    frame_time = float(tokens[i + 4])
    i += 5
    n_ch = sum(len(j.channels) for j in joints)
    data = np.array(tokens[i : i + n_frames * n_ch], dtype=float).reshape(n_frames, n_ch)
    return joints, data, frame_time


def forward_kinematics(joints, data):
    """Global rotations (F, J, 4) and positions (F, J, 3) in BVH axes and units."""
    n_frames = data.shape[0]
    index = {j.name: k for k, j in enumerate(joints)}
    rot = np.zeros((n_frames, len(joints), 4))
    pos = np.zeros((n_frames, len(joints), 3))
    axes = {"X": [1, 0, 0], "Y": [0, 1, 0], "Z": [0, 0, 1]}
    col = 0
    cols = []
    for j in joints:
        cols.append(col)
        col += len(j.channels)
    for f in range(n_frames):
        for k, j in enumerate(joints):
            local_q = np.array([1.0, 0.0, 0.0, 0.0])
            trans = np.zeros(3)
            for c, ch in enumerate(j.channels):
                v = data[f, cols[k] + c]
                if ch.endswith("rotation"):
                    local_q = q_mul(local_q, q_axis_angle(axes[ch[0]], math.radians(v)))
                else:
                    trans["XYZ".index(ch[0])] = v
            if j.parent is None:
                rot[f, k] = local_q
                pos[f, k] = (trans if any(ch.endswith("position") for ch in j.channels) else 0) + j.offset
            else:
                p = index[j.parent.name]
                rot[f, k] = q_mul(rot[f, p], local_q)
                pos[f, k] = pos[f, p] + q_rotate(rot[f, p], j.offset + trans)
    return rot, pos


# ----------------------------------------------------------------------------------------------
# Baking
# ----------------------------------------------------------------------------------------------
def resolve_segments(joints, overrides):
    names = {j.name for j in joints}
    has_collar = bool(names & CLAVICLE_NAMES)
    seg = {}
    for key, cands in SEGMENTS.items():
        if key in overrides:
            seg[key] = overrides[key]
            continue
        if not has_collar and key in ("l_uarm", "r_uarm"):
            cands = [c for c in cands if not c.endswith("Shoulder")] + [c for c in cands if c.endswith("Shoulder")]
        found = next((c for c in cands if c in names), None)
        if found is None:
            sys.exit(f"no joint found for {key}; candidates {cands}; joints: {sorted(names)}")
        seg[key] = found
    return seg


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("bvh")
    ap.add_argument("out", help="output prefix, e.g. assets/mocap/run_neutral")
    ap.add_argument("--frame-cut", nargs=2, type=int, metavar=("START", "END"))
    ap.add_argument("--samples", type=int, default=64)
    ap.add_argument("--contact-height", type=float, default=0.04, help="planted height above lowest (m)")
    ap.add_argument("--contact-speed", type=float, default=0.6, help="planted max horizontal speed (m/s)")
    ap.add_argument("--symmetrize", action="store_true", help="make the cycle left/right symmetric")
    ap.add_argument("--harmonics", type=int, default=0,
                    help="low-pass each cycle column to this many harmonics of the cycle (0 = off)")
    ap.add_argument("--track", choices=["straight", "all"], default="straight",
                    help="track CSV: longest straight run of cycles, or everything between first and last cycle")
    ap.add_argument("--max-turn", type=float, default=0.35, help="max turn rate in a steady cycle (rad/s)")
    ap.add_argument("--speed-band", type=float, default=0.15, help="allowed relative speed deviation")
    ap.add_argument("--map", action="append", default=[], metavar="SEGMENT=JOINT")
    args = ap.parse_args()

    joints, data, frame_time = parse_bvh(args.bvh)
    if args.frame_cut:
        data = data[args.frame_cut[0] : args.frame_cut[1]]
    fps = 1.0 / frame_time
    seg = resolve_segments(joints, dict(m.split("=", 1) for m in args.map))
    idx = {j.name: k for k, j in enumerate(joints)}
    jx = {k: idx[v] for k, v in seg.items()}
    print(f"{len(joints)} joints, {len(data)} frames at {fps:.0f} fps; segments: {seg}", file=sys.stderr)

    rot, pos = forward_kinematics(joints, data)

    # Units: centimetres if the rest hip height is implausible in metres.
    rest_rot, rest_pos = forward_kinematics(joints, np.zeros((1, data.shape[1])))
    leg_len_raw = np.linalg.norm(rest_pos[0, jx["l_thigh"]] - rest_pos[0, jx["l_foot"]])
    scale = 0.01 if leg_len_raw > 10.0 else 1.0
    pos *= scale
    rest_pos *= scale
    leg_len = leg_len_raw * scale

    # Axes: map the mocap rest frame (left, up, forward) to the game frame (-X, +Y, -Z).
    up = np.array([0.0, 1.0, 0.0])
    left = rest_pos[0, jx["l_thigh"]] - rest_pos[0, jx["r_thigh"]]
    left -= up * np.dot(left, up)
    left /= np.linalg.norm(left)
    fwd = np.cross(left, up)
    src = np.stack([left, up, fwd], axis=1)
    dst = np.stack([[-1.0, 0, 0], [0, 1.0, 0], [0, 0, -1.0]], axis=1)
    w_mat = dst @ src.T
    w_q = q_from_matrix(w_mat)
    pos = pos @ w_mat.T

    # Per-segment constant: rotation taking the ragdoll rest direction onto the mocap rest bone.
    child_of = {
        "pelvis": None,
        "torso": None,
        "head": None,
        "l_uarm": "l_farm",
        "l_farm": "<hand>",
        "r_uarm": "r_farm",
        "r_farm": "<hand>",
        "l_thigh": "l_shin",
        "l_shin": "l_foot",
        "r_thigh": "r_shin",
        "r_shin": "r_foot",
    }

    def rest_dir(key):
        j = joints[jx[key]]
        target = child_of[key]
        if target in jx:
            d = rest_pos[0, jx[target]] - rest_pos[0, jx[key]]
        else:  # forearm: towards its first child (wrist) or its end site
            d = (j.children[0].offset if j.children else j.end_offset).copy()
            d = q_rotate(rest_rot[0, jx[key]], d)
        return w_mat @ (d / np.linalg.norm(d))

    align = {}
    for key, child in child_of.items():
        if child is None:
            align[key] = np.array([1.0, 0, 0, 0])
        else:
            align[key] = q_from_to([0.0, -1.0, 0.0], rest_dir(key))

    def seg_rot(f, key):
        m = rot[f, jx[key]]
        q = q_mul(q_mul(q_mul(w_q, m), q_conj(w_q)), align[key])
        if key == "pelvis":
            # The game holds the pelvis upright and controls lean separately, so express hips and
            # spine relative to the pelvis heading only (yaw), not its captured pitch and roll.
            f_dir = q_rotate(q, [0.0, 0.0, -1.0])
            yaw = math.atan2(-f_dir[0], -f_dir[2])
            q = q_axis_angle([0.0, 1.0, 0.0], yaw)
        return q

    n = len(data)
    pelvis = pos[:, jx["pelvis"]]
    floor = np.percentile(np.minimum(pos[:, jx["l_toe"], 1], pos[:, jx["l_foot"], 1]), 2)
    foot_h = np.stack(
        [
            np.minimum(pos[:, jx["l_toe"], 1], pos[:, jx["l_foot"], 1]) - floor,
            np.minimum(pos[:, jx["r_toe"], 1], pos[:, jx["r_foot"], 1]) - floor,
        ],
        axis=1,
    )
    # Contact labels: a foot is planted when its ankle or toe joint is both near its lowest height
    # and nearly still. Height alone is not enough: in some captures the toe joint stays within a
    # few centimetres of the floor through swing.
    def planted(ankle, toe):
        a_y, t_y = pos[:, jx[ankle], 1], pos[:, jx[toe], 1]
        a_floor = np.percentile(a_y, 2)
        a_v = np.linalg.norm(np.gradient(pos[:, jx[ankle], :][:, [0, 2]], frame_time, axis=0), axis=1)
        t_v = np.linalg.norm(np.gradient(pos[:, jx[toe], :][:, [0, 2]], frame_time, axis=0), axis=1)
        heel = (a_y - a_floor < args.contact_height) & (a_v < args.contact_speed)
        ball = (t_y - floor < args.contact_height) & (t_v < args.contact_speed)
        return heel | ball

    contact = np.stack([planted("l_foot", "l_toe"), planted("r_foot", "r_toe")], axis=1)
    contact[-1] = False
    # Sole height for the track CSV: 0 while planted, otherwise the joint height above the floor
    # (never below CONTACT_HEIGHT), so gait_metrics' height test reproduces these labels.
    foot_h = np.where(contact, 0.0, np.maximum(foot_h, CONTACT_HEIGHT + 1e-3))

    # Steady straight running: horizontal speed near the clip's typical running speed, low turn rate.
    vel = np.gradient(pelvis[:, [0, 2]], frame_time, axis=0)
    win = max(1, int(round(0.5 * fps)))
    kernel = np.ones(win) / win
    speed = np.convolve(np.linalg.norm(vel, axis=1), kernel, mode="same")
    heading = np.unwrap(np.arctan2(vel[:, 0], vel[:, 1]))
    turn = np.abs(np.convolve(np.gradient(heading, frame_time), kernel, mode="same"))
    run_speed = np.percentile(speed, 75)
    steady = (np.abs(speed - run_speed) < args.speed_band * run_speed) & (turn < args.max_turn)

    strikes = [f for f in range(1, n) if contact[f, 0] and not contact[f - 1, 0]]
    cycles = [(a, b) for a, b in zip(strikes, strikes[1:]) if steady[a:b].all() and 0.4 * fps < b - a < 1.2 * fps]
    if len(cycles) < 2:
        sys.exit(f"only {len(cycles)} steady cycles found (strikes={len(strikes)}, steady frames={steady.sum()})")
    print(f"{len(cycles)} steady cycles, run speed ~{run_speed:.2f} m/s, leg length {leg_len:.2f} m", file=sys.stderr)

    keys = ["pelvis", "torso", "head", "l_uarm", "l_farm", "r_uarm", "r_farm", "l_thigh", "l_shin", "r_thigh", "r_shin"]
    s_count = args.samples
    cyc_q = {k: [] for k in keys}
    cyc_dy = []
    cyc_contact = []
    durations, lengths = [], []
    mean_h = float(np.mean([pelvis[a:b, 1].mean() for a, b in cycles]))
    for a, b in cycles:
        durations.append((b - a) / fps)
        lengths.append(float(np.linalg.norm(pelvis[b, [0, 2]] - pelvis[a, [0, 2]])))
        qs = {k: [] for k in keys}
        dy, ct = [], []
        for s in range(s_count):
            # Interpolate between the two nearest frames (a cycle has fewer frames than samples).
            x = a + (b - a) * s / s_count
            f = int(math.floor(x))
            u = x - f
            g = min(f + 1, n - 1)
            for k in keys:
                qs[k].append(q_slerp(seg_rot(f, k), seg_rot(g, k), u))
            dy.append((1 - u) * pelvis[f, 1] + u * pelvis[g, 1] - mean_h)
            ct.append(contact[int(round(x))])
        for k in keys:
            cyc_q[k].append(qs[k])
        cyc_dy.append(dy)
        cyc_contact.append(ct)

    def avg(k, s):
        return q_average([cyc_q[k][c][s] for c in range(len(cycles))])

    def rel_euler(parent, child, s):
        return q_to_euler_xyz(q_mul(q_conj(avg(parent, s)), avg(child, s)))

    def hinge(parent, child, s, sign):
        a = q_rotate(avg(parent, s), [0.0, -1.0, 0.0])
        b = q_rotate(avg(child, s), [0.0, -1.0, 0.0])
        return sign * math.acos(max(-1.0, min(1.0, float(np.dot(a, b)))))

    cycle_time = float(np.mean(durations))
    stride = float(np.mean(lengths))
    with open(args.out + "_cycle.csv", "w") as fh:
        fh.write(f"# source={args.bvh} fps={fps:.1f} cycles={len(cycles)} cycle_time={cycle_time:.4f}\n")
        fh.write(f"# stride_length={stride:.4f} speed={stride / cycle_time:.4f} leg_length={leg_len:.4f} pelvis_height={mean_h - floor:.4f}\n")
        fh.write(
            "phase,spine_x,spine_y,spine_z,neck_x,neck_y,neck_z,"
            "l_shoulder_x,l_shoulder_y,l_shoulder_z,l_elbow_x,r_shoulder_x,r_shoulder_y,r_shoulder_z,r_elbow_x,"
            "l_hip_x,l_hip_y,l_hip_z,l_knee_x,r_hip_x,r_hip_y,r_hip_z,r_knee_x,pelvis_dy,l_contact,r_contact\n"
        )
        def rel_q(parent, child, s):
            q = q_mul(q_conj(avg(parent, s)), avg(child, s))
            return q if q[0] >= 0 else -q

        def mirror(q):
            # Reflection across the sagittal (YZ) plane swaps left and right.
            return np.array([q[0], q[1], -q[2], -q[3]])

        half = s_count // 2
        sym = args.symmetrize
        frames_out = []
        for s in range(s_count):
            o = (s + half) % s_count
            q = {
                "spine": rel_q("pelvis", "torso", s),
                "neck": rel_q("torso", "head", s),
                "l_sh": rel_q("torso", "l_uarm", s),
                "r_sh": rel_q("torso", "r_uarm", s),
                "l_hip": rel_q("pelvis", "l_thigh", s),
                "r_hip": rel_q("pelvis", "r_thigh", s),
            }
            h = {
                "l_el": hinge("l_uarm", "l_farm", s, 1.0),
                "r_el": hinge("r_uarm", "r_farm", s, 1.0),
                "l_kn": hinge("l_thigh", "l_shin", s, -1.0),
                "r_kn": hinge("r_thigh", "r_shin", s, -1.0),
            }
            dy = float(np.mean([cyc_dy[c][s] for c in range(len(cycles))]))
            lc = float(np.mean([cyc_contact[c][s][0] for c in range(len(cycles))]))
            rc = float(np.mean([cyc_contact[c][s][1] for c in range(len(cycles))]))
            frames_out.append((q, h, dy, lc, rc, o))
        if sym:
            # Make the cycle left/right symmetric: the right side at phase p is the mirrored left
            # side at p + 0.5, both averaged from the two captured sides. Removes bias from turns.
            sym_out = []
            for s, (q, h, dy, lc, rc, o) in enumerate(frames_out):
                qo, ho, dyo, lco, rco, _ = frames_out[o]
                q2 = dict(q)
                q2["spine"] = q_average([q["spine"], mirror(qo["spine"])])
                q2["neck"] = q_average([q["neck"], mirror(qo["neck"])])
                q2["l_sh"] = q_average([q["l_sh"], mirror(qo["r_sh"])])
                q2["l_hip"] = q_average([q["l_hip"], mirror(qo["r_hip"])])
                h2 = dict(h)
                h2["l_el"] = 0.5 * (h["l_el"] + ho["r_el"])
                h2["l_kn"] = 0.5 * (h["l_kn"] + ho["r_kn"])
                sym_out.append((q2, h2, 0.5 * (dy + dyo), 0.5 * (lc + rco)))
            final = []
            for s, (q2, h2, dy2, lc2) in enumerate(sym_out):
                qo2, ho2, _, lco2 = sym_out[(s + half) % s_count]
                q3 = dict(q2)
                q3["r_sh"] = mirror(qo2["l_sh"])
                q3["r_hip"] = mirror(qo2["l_hip"])
                h3 = dict(h2)
                h3["r_el"] = ho2["l_el"]
                h3["r_kn"] = ho2["l_kn"]
                final.append((q3, h3, dy2, lc2, lco2))
        else:
            final = [(q, h, dy, lc, rc) for (q, h, dy, lc, rc, _) in frames_out]
        rows = []
        for s, (q, h, dy, lc, rc) in enumerate(final):
            row = [s / s_count]
            row += q_to_euler_xyz(q["spine"])
            row += q_to_euler_xyz(q["neck"])
            row += q_to_euler_xyz(q["l_sh"])
            row.append(h["l_el"])
            row += q_to_euler_xyz(q["r_sh"])
            row.append(h["r_el"])
            row += q_to_euler_xyz(q["l_hip"])
            row.append(h["l_kn"])
            row += q_to_euler_xyz(q["r_hip"])
            row.append(h["r_kn"])
            row.append(dy)
            rows.append((row, lc, rc))
        if args.harmonics > 0:
            # Averaging cycles of slightly different shape leaves small kinks; keep only the
            # first harmonics of the cycle in every angle and the pelvis height.
            m = np.array([r for r, _, _ in rows])
            for c in range(1, m.shape[1]):
                col = np.unwrap(m[:, c])
                spec = np.fft.rfft(col)
                spec[args.harmonics + 1:] = 0.0
                m[:, c] = np.fft.irfft(spec, n=len(col))
            rows = [(list(m[i]), lc, rc) for i, (_, lc, rc) in enumerate(rows)]
        for row, lc, rc in rows:
            fh.write(",".join(f"{v:.5f}" for v in row) + f",{int(lc > 0.5)},{int(rc > 0.5)}\n")

    # Track: the longest run of back-to-back steady cycles (no turns in between).
    best, run = [cycles[0]], [cycles[0]]
    for c in cycles[1:]:
        run = run + [c] if c[0] == run[-1][1] else [c]
        if len(run) > len(best):
            best = run
    first, last = (best[0][0], best[-1][1]) if args.track == "straight" else (cycles[0][0], cycles[-1][1])
    with open(args.out + "_track.csv", "w") as fh:
        fh.write("t,lfoot_x,lfoot_y,lfoot_z,rfoot_x,rfoot_y,rfoot_z,pelvis_x,pelvis_y,pelvis_z,steady\n")
        for f in range(first, last + 1):
            # Ball of the foot: planted from foot-flat to toe-off in running.
            lf, rf, p = pos[f, jx["l_toe"]], pos[f, jx["r_toe"]], pelvis[f]
            fh.write(
                f"{(f - first) / fps:.4f},{lf[0]:.4f},{foot_h[f, 0]:.4f},{lf[2]:.4f},"
                f"{rf[0]:.4f},{foot_h[f, 1]:.4f},{rf[2]:.4f},{p[0]:.4f},{p[1] - floor:.4f},{p[2]:.4f},{int(steady[f])}\n"
            )
    print(f"cycle {cycle_time:.3f} s, stride {stride:.2f} m, speed {stride / cycle_time:.2f} m/s", file=sys.stderr)


if __name__ == "__main__":
    main()
