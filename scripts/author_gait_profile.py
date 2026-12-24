#!/usr/bin/env python3
"""Write the hand-authored sprint gait profile (assets/gait/sprint.csv).

The sprint is authored, not taken from a recording: each channel is a smooth looping curve
through a few key values (value at a share of the stride, 0 = left foot landing), chosen from
sprinting biomechanics and checked against a recorded sprint by eye and by numbers. Channels and
units are as in scripts/bake_gait_profile.py. Usage: author_gait_profile.py [OUT.csv]
"""
import sys
import numpy as np

N = 40
# flat_pitch: the foot pitch of a typical skeleton's foot standing flat (ankle about 6 cm up,
# toe joint 15 cm ahead and 1 cm up).
# rest_*: the same skeleton's trunk, upper trunk and head lines standing upright.
HEADER = dict(speed_hat=2.05, stride_time_hat=1.77, duty=0.38, step_width=0.06, flat_pitch=19.0,
              rest_trunk=6.5, rest_upper_trunk=13.5, rest_head=13.5)
KEYS = {
    # hips lowest a third of the way into each stance, highest just before toe-off
    'hip_height': [(0.0, 0.855), (0.13, 0.842), (0.27, 0.866), (0.5, 0.855), (0.63, 0.842), (0.77, 0.866)],
    # thigh furthest back just after toe-off, knee driven high in front late in the swing
    'thigh': [(0.0, 45.0), (0.42, -34.0), (0.84, 60.0)],
    # knee takes the landing, straightens through the push, folds tight in the swing
    'knee': [(0.0, 45.0), (0.15, 57.0), (0.36, 33.0), (0.66, 128.0), (0.95, 37.0)],
    # toes point down after toe-off, foot flat to slightly toes-up just before landing
    'foot_pitch': [(0.0, 3.0), (0.55, 124.0), (0.95, -10.0)],
    # the back rounds forward: lower back near upright, the upper back leaning well forward
    'spine_low': [(0.0, -2.0), (0.5, -2.0)],
    'spine_mid': [(0.0, 34.0), (0.5, 34.0)],
    'spine_up': [(0.0, 45.0), (0.5, 45.0)],
    'head': [(0.0, 43.0), (0.5, 43.0)],
    # arms opposite the legs: left elbow furthest back as the left knee comes through
    'upper_arm': [(0.0, -2.0), (0.25, -50.0), (0.6, -5.0), (0.93, 52.0)],
    'elbow': [(0.0, 58.0), (0.32, 101.0), (0.66, 48.0)],
    # shoulders turn against the hips: right shoulder forward as the left foot lands
    'chest_turn': [(0.05, 13.0), (0.55, -13.0)],
    'pelvis_turn': [(0.18, 8.0), (0.68, -8.0)],
    # elbows held out from the body; the hand swings in across the body as it comes forward
    'arm_out': [(0.0, 27.0), (0.5, 27.0)],
    'forearm_out': [(0.0, 0.0), (0.38, -22.0), (0.65, 0.0)],
}


def loop_curve(keys):
    """Periodic Catmull-Rom curve through (phase, value) keys, sampled at N phases."""
    ks = sorted(keys)
    ph = np.array([k[0] for k in ks])
    val = np.array([k[1] for k in ks])
    m = len(ks)
    if m == 1:
        return np.full(N, val[0])
    if m == 2 and val[0] == val[1]:
        return np.full(N, val[0])
    out = np.zeros(N)
    for i in range(N):
        p = i / N
        j = np.searchsorted(ph, p, side='right') - 1
        j %= m
        p0, p1 = ph[j], ph[(j + 1) % m] + (1.0 if j + 1 >= m else 0.0)
        pp = p if p >= p0 else p + 1.0
        t = (pp - p0) / (p1 - p0)
        v0, v1, v2, v3 = val[(j - 1) % m], val[j], val[(j + 1) % m], val[(j + 2) % m]
        out[i] = 0.5 * ((2 * v1) + (-v0 + v2) * t + (2 * v0 - 5 * v1 + 4 * v2 - v3) * t * t
                        + (-v0 + 3 * v1 - 3 * v2 + v3) * t ** 3)
    return out


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else 'assets/gait/sprint.csv'
    order = ['hip_height', 'thigh', 'knee', 'foot_pitch', 'spine_low', 'spine_mid', 'spine_up', 'head', 'upper_arm',
             'elbow',
             'chest_turn', 'pelvis_turn', 'arm_out', 'forearm_out']
    cols = {k: loop_curve(KEYS[k]) for k in order}
    with open(out, 'w') as f:
        f.write('# Gait profile "sprint", authored by hand with scripts/author_gait_profile.py '
                '(smooth curves through a few key values; not taken from a recording).\n')
        f.write(' '.join(f'{k}={v}' for k, v in HEADER.items()) + '\n')
        f.write('phase,' + ','.join(order) + '\n')
        for i in range(N):
            f.write(f'{i / N:.3f},' + ','.join(f'{cols[k][i]:.3f}' for k in order) + '\n')


if __name__ == '__main__':
    main()
