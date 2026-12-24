#!/usr/bin/env python3
"""Bake a gait profile (one averaged stride of side-view joint angles) from a running BVH clip.

Usage: bake_gait_profile.py CLIP.bvh OUT.csv NAME [VMIN VMAX]

Used for the jog: 100STYLE Neutral_FR.bvh (CC BY 4.0, see assets/mocap/CREDITS.md), strides
between 1.4 and 2.2 m/s. The game plays the profile on the visible character
(src/gait_profile.rs). Phase 0 is the left foot landing; every channel describes the left side
(the right side is the same half a stride later). Channels, in the side view of the direction of
travel:
  hip_height   height of the point between the hip joints above the floor, less the ankle's
               height when the foot is flat, in leg lengths (hip to ankle)
  thigh        thigh angle from straight down, + = knee forward (deg)
  knee         knee bend (deg)
  foot_pitch   ankle-to-toe line below horizontal, + = toes down (deg)
  trunk        lean of hips-to-neck from vertical, + = forward (deg)
  upper_trunk  lean of mid-back-to-neck (deg)
  head         lean of neck-to-head (deg)
  upper_arm    shoulder-to-elbow angle, + = elbow forward, measured from the upper trunk's
               downward line (deg)
  elbow        elbow bend (deg)
Header values: speed_hat (speed / sqrt(g * leg)), stride_time_hat (stride time /
sqrt(leg / g)), duty (share of the stride a foot is on the floor), step_width (ankle's
distance out from the middle, in leg lengths), flat_pitch (foot pitch with the foot flat on
the floor: the lowest pitch during the stance) and rest_trunk, rest_upper_trunk and rest_head
(those lines' lean with the actor standing still). The game plays these four channels relative
to their flat or standing values, since every skeleton places its joints differently.
"""
import sys
import numpy as np

G = 9.81
N = 40


def axrot(a, deg):
    t = np.radians(deg)
    c, s = np.cos(t), np.sin(t)
    if a == 'X':
        return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    if a == 'Y':
        return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def load(path):
    lines = open(path).read().split('\n')
    order, parent, offs, chans, stack, cur, i = [], {}, {}, {}, [], None, 0
    while not lines[i].strip().startswith('MOTION'):
        t = lines[i].split()
        if t and t[0] in ('ROOT', 'JOINT'):
            cur = t[1]
            parent[cur] = stack[-1] if stack else None
            order.append(cur)
        elif t and t[0] == 'End':
            cur = None
        elif t and t[0] == '{':
            stack.append(cur)
        elif t and t[0] == '}':
            stack.pop()
        elif t and t[0] == 'OFFSET' and cur:
            offs[cur] = np.array(list(map(float, t[1:4])))
        elif t and t[0] == 'CHANNELS':
            chans[cur] = t[2:]
        i += 1
    n = int(lines[i + 1].split()[1])
    dt = float(lines[i + 2].split()[2])
    data = np.array([list(map(float, l.split())) for l in lines[i + 3:i + 3 + n]])
    pos = {j: np.zeros((n, 3)) for j in order}
    for f, row in enumerate(data):
        k, rot = 0, {}
        for j in order:
            ch = chans[j]
            vals = row[k:k + len(ch)]
            k += len(ch)
            lr, pp = np.eye(3), np.zeros(3)
            for c, v in zip(ch, vals):
                if c.endswith('position'):
                    pp['XYZ'.index(c[0])] = v
                else:
                    lr = lr @ axrot(c[0], v)
            if parent[j] is None:
                pos[j][f], rot[j] = pp, lr
            else:
                pos[j][f] = pos[parent[j]][f] + rot[parent[j]] @ offs[j]
                rot[j] = rot[parent[j]] @ lr
    return {j: p / 100.0 for j, p in pos.items()}, dt


def sag(f, v):
    return v[..., 0] * f[..., 0] + v[..., 2] * f[..., 1], v[..., 1]


def lean(f, v):
    x, y = sag(f, v)
    return np.degrees(np.arctan2(x, y))


def wrap(a):
    return (a + 180) % 360 - 180


def angle(a, b):
    c = np.sum(a * b, -1) / np.linalg.norm(a, axis=-1) / np.linalg.norm(b, axis=-1)
    return np.degrees(np.arccos(np.clip(c, -1, 1)))


def main():
    clip, out, name = sys.argv[1:4]
    vmin, vmax = (float(sys.argv[4]), float(sys.argv[5])) if len(sys.argv) > 5 else (1.4, 2.2)
    J, dt = load(clip)
    n = len(J['Hips'])
    names = dict(hip='Hip', knee='Knee', ankle='Ankle', toe='Toe', shoulder='Shoulder', elbow='Elbow', wrist='Wrist')
    mid, neck, head = J['Chest2'], J['Neck'], J['Head']
    leg = np.mean([np.linalg.norm(J[s + 'Hip'] - J[s + 'Knee'], axis=1).mean()
                   + np.linalg.norm(J[s + 'Knee'] - J[s + 'Ankle'], axis=1).mean() for s in ('Left', 'Right')])
    hipmid = (J['LeftHip'] + J['RightHip']) / 2
    vel = np.gradient(hipmid[:, [0, 2]], dt, axis=0)
    k = 15
    vs = np.array([vel[max(0, i - k):i + k + 1].mean(0) for i in range(n)])
    speed = np.linalg.norm(vs, axis=1)
    fwd = vs / np.maximum(speed, 1e-6)[:, None]
    toe_floor = np.percentile(np.minimum(J['LeftToe'][:, 1], J['RightToe'][:, 1]), 2)
    ankle_flat = np.percentile(np.minimum(J['LeftAnkle'][:, 1], J['RightAnkle'][:, 1]), 2)
    contact = {}
    for s in ('Left', 'Right'):
        tv = np.linalg.norm(np.gradient(J[s + 'Toe'][:, [0, 2]], dt, axis=0), axis=1)
        contact[s] = (J[s + 'Toe'][:, 1] - toe_floor < 0.02) & (tv < 1.0)
    ch = {}
    for s in ('Left', 'Right'):
        c = {}
        c['hip_height'] = (hipmid[:, 1] - ankle_flat) / leg
        th = J[s + 'Knee'] - J[s + 'Hip']
        x, y = sag(fwd, th)
        c['thigh'] = np.degrees(np.arctan2(x, -y))
        c['knee'] = angle(J[s + 'Knee'] - J[s + 'Hip'], J[s + 'Ankle'] - J[s + 'Knee'])
        x, y = sag(fwd, J[s + 'Toe'] - J[s + 'Ankle'])
        c['foot_pitch'] = -np.degrees(np.arctan2(y, x))
        c['trunk'] = lean(fwd, neck - hipmid)
        c['upper_trunk'] = lean(fwd, neck - mid)
        c['head'] = lean(fwd, head - neck)
        c['upper_arm'] = wrap(lean(fwd, J[s + 'Elbow'] - J[s + 'Shoulder']) - lean(fwd, mid - neck))
        c['elbow'] = angle(J[s + 'Elbow'] - J[s + 'Shoulder'], J[s + 'Wrist'] - J[s + 'Elbow'])
        side = np.stack([fwd[:, 1], -fwd[:, 0]], 1)  # right of travel
        lat = (J[s + 'Ankle'] - hipmid)[:, [0, 2]]
        c['width'] = np.abs(np.sum(lat * side, 1)) / leg
        ch[s] = c
    keys = ['hip_height', 'thigh', 'knee', 'foot_pitch', 'trunk', 'upper_trunk', 'head', 'upper_arm', 'elbow']
    rows, times, duties, widths, speeds = [], [], [], [], []
    for s, o in (('Left', 'Right'), ('Right', 'Left')):
        td = [i for i in range(1, n) if contact[s][i] and not contact[s][i - 1]]
        for a, b in zip(td, td[1:]):
            if not (0.5 < (b - a) * dt < 1.1):
                continue
            if not (vmin <= speed[a:b].min() and speed[a:b].max() <= vmax):
                continue
            turn = np.degrees(np.arccos(np.clip(np.dot(fwd[a], fwd[b]), -1, 1)))
            if turn > 8:
                continue
            e = a
            while e < b and contact[s][e]:
                e += 1
            t = np.linspace(a, b, N, endpoint=False)
            rows.append([np.interp(t, np.arange(n), ch[s][k_]) for k_ in keys])
            times.append((b - a) * dt)
            duties.append((e - a) / (b - a))
            widths.append(ch[s]['width'][a:b].mean())
            speeds.append(np.linalg.norm((hipmid[b] - hipmid[a])[[0, 2]]) / ((b - a) * dt))
    rows = np.mean(rows, 0)
    T, v = float(np.mean(times)), float(np.mean(speeds))
    print(f'{len(times)} strides, {v:.2f} m/s, stride {T:.3f} s, duty {np.mean(duties):.3f}, leg {leg:.3f} m')
    with open(out, 'w') as f:
        f.write(f'# Gait profile "{name}", baked by scripts/bake_gait_profile.py from {clip.split("/")[-1]} '
                f'({len(times)} strides averaged). 100STYLE dataset, CC BY 4.0: see assets/mocap/CREDITS.md.\n')
        stance = rows[keys.index('foot_pitch')][:int(np.mean(duties) * N)]
        # The skeleton standing still: its trunk, upper trunk and head lines as they lean with
        # the actor upright (each skeleton places its joints differently).
        still = speed < 0.15
        side_r = J['RightHip'] - J['LeftHip']
        face = np.stack([-side_r[:, 2], side_r[:, 0]], 1)
        face /= np.linalg.norm(face, axis=1)[:, None]
        toe_dir = J['LeftToe'] - J['LeftAnkle']
        face *= np.sign(np.median(toe_dir[:, 0] * face[:, 0] + toe_dir[:, 2] * face[:, 1]))
        rest = [np.median(lean(face[still], (b - a)[still])) for a, b in ((hipmid, neck), (mid, neck), (neck, head))]
        f.write(f'speed_hat={v / np.sqrt(G * leg):.4f} stride_time_hat={T / np.sqrt(leg / G):.4f} '
                f'duty={np.mean(duties):.4f} step_width={np.mean(widths):.4f} flat_pitch={stance.min():.2f} '
                f'rest_trunk={rest[0]:.2f} rest_upper_trunk={rest[1]:.2f} rest_head={rest[2]:.2f}\n')
        f.write('phase,' + ','.join(keys) + '\n')
        for i in range(N):
            f.write(f'{i / N:.3f},' + ','.join(f'{rows[k_][i]:.3f}' for k_ in range(len(keys))) + '\n')


if __name__ == '__main__':
    main()
