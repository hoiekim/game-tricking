//! The shape of a corkscrew and a butterfly twist, taken from real people.
//!
//! Every other jump gets its posture from its keys. These two are more than the sum of their keys: what
//! turns the body is the order in which arms, chest and legs go. So they follow a person instead:
//!
//! - **Corkscrew** - `motion_guard/person/corkscrew`: the wind-up of three takes and the flight of
//!   `gym-floor`, one full corkscrew from flat ground. Both arms swing back, then up, while the back leg
//!   swings up in front. They are at their highest *before* the foot leaves the floor.
//! - **Butterfly twist** - `motion_guard/person/butterfly-twist/cmu-87_01-kick`: the butterfly kick, which
//!   is the same jump without the twist. The chest dips level over the bent standing leg, and the other
//!   leg swings up behind. The wrap in the air is not from a take: there is no footage of it on file.
//!
//! The tables only say where the muscles aim. What the body does with that is up to the simulation: the
//! push comes from a planted foot ([`ParkourWorld::apply_push_force`]) and passes no farther from the center
//! of mass than in any kicked jump, and in the air nothing adds to its height or its spin.

use rapier3d::prelude::*;

use crate::physics::{LimbInput, ParkourWorld};
use crate::push_off::PushPhase;
use crate::subconscious::{clamp_limit, CoordinatedPoseTargets};

type V = Vector<Real>;

/// When, and joint angles in degrees with the signs of [`CoordinatedPoseTargets`]:
/// spine x y z, neck x y z, left shoulder x y z and elbow, right shoulder x y z and elbow,
/// left hip x y z and knee, right hip x y z and knee, and how far the trunk leans forward.
///
/// Up to toe-off the time is in seconds, negative before it. After toe-off it is the share of the flight
/// that is over. The right leg swings and the body turns left. The other side is the mirror image.
type Row = (f32, [f32; 23]);

/// In the air the aims go past the angles that the person has, because the spin pulls the limbs outwards.
/// With them the hands come as close to the chest, and the feet as close together, as the person's.
#[rustfmt::skip]
const CORKSCREW: &[Row] = &[
    (-0.40, [-15.,   6.,  -3.,  -15.,   0.,   0.,  -40.,   0., -15.,  10.,  -40.,  -8.,  18.,  10.,   70.,  15.,   0., -55.,   -8., -10.,  12., -55.,   30.]),
    (-0.30, [-14.,   3.,  -5.,  -12.,   0.,   0.,  -45.,   0., -14.,   8.,  -45.,  -8.,  18.,   8.,   70.,  15.,   0., -52.,  -12.,  -4.,  12., -60.,   34.]),
    (-0.22, [-13.,   0.,  -5.,   -8.,   0.,   0.,  -12.,   3., -10.,  12.,  -25., -10.,  10.,   8.,   60.,  15.,   0., -55.,   -5.,   0.,  12., -40.,   30.]),
    (-0.16, [-10.,   2.,  -4.,   -3.,   0.,   0.,   25.,  -8., -12.,  28.,   25., -15.,  12.,  20.,   50.,  15.,   0., -50.,   22.,   0.,  12., -28.,    4.]),
    (-0.10, [ -5.,   0.,  -2.,    4.,   0.,   2.,   76.,  -5., -29.,  49.,   74.,  -4.,  28.,  42.,   30.,  10.,  -3., -38.,   52.,  -5.,   7., -44.,  -14.]),
    (-0.05, [ -1.,  -1.,   1.,   10.,   0.,   2.,   92.,   0., -31.,  61.,   86.,   0.,  34.,  50.,   14.,   5.,  -6., -28.,   64.,  -8.,   4., -66.,  -26.]),
    ( 0.00, [  3.,   1.,   7.,   20.,   5.,   4.,   78.,   0., -30.,  80.,   77.,   0.,  42.,  66.,    7.,   2.,  -8., -28.,   62., -10.,   1., -80.,  -30.]),
    ( 0.10, [ -4.,   6.,  12.,   30.,  15.,   6.,   40., -42., -36., 130.,   44.,  43.,  38., 118.,   24.,  15.,  20., -70.,   45., -30., -30., -90.,    0.]),
    ( 0.20, [-12.,   4.,   6.,   32.,  25.,   8.,   33., -53., -36., 130.,   26.,  45.,  34., 120.,   40.,  20.,  22., -88.,   52., -30., -30., -86.,    0.]),
    ( 0.30, [-15.,   2.,   2.,   34.,  30.,  10.,   28., -53., -32., 130.,   14.,  51.,  28., 122.,   48.,  20.,  22., -90.,   54., -30., -28., -88.,    0.]),
    ( 0.40, [-17.,  -1.,   2.,   36.,  32.,  12.,   32., -57., -32., 128.,    6.,  55.,  20., 124.,   52.,  20.,  24., -88.,   60., -28., -28., -94.,    0.]),
    ( 0.50, [-21.,  -5.,   3.,   36.,  32.,  12.,   38., -59., -34., 120.,    0.,  51.,  14., 128.,   60., -20.,  24., -80.,   72.,  12., -28., -86.,    0.]),
    ( 0.60, [-26.,  -5.,   4.,   36.,  28.,  10.,   42., -51., -34., 108.,    2.,  45.,  14., 130.,   74., -18.,  25., -84.,   76.,  12., -26., -88.,    0.]),
    ( 0.70, [-28.,  -5.,   4.,   34.,  24.,   8.,   54., -26., -36.,  68.,   14.,  20.,  22.,  98.,   80.,   4.,  -4., -82.,   80.,  -8.,   6., -84.,    0.]),
];

/// From 0.10 on the arms wrap and the legs trail, longer than the person's kick needs them.
#[rustfmt::skip]
const BUTTERFLY: &[Row] = &[
    (-0.40, [-14., -10.,   3.,   24.,   0.,   0.,   -9.,  40., -80.,  30.,  -30., -20.,  30.,   0.,   50.,  20.,   0., -60.,   45.,   0.,   8., -50.,   35.]),
    (-0.30, [-16.,  -5.,   6.,   28.,   0.,   0.,   10.,  45., -60.,  32.,   10., -15.,  10.,   8.,   90.,  20.,   0., -78.,   75.,   0.,   4., -65.,   58.]),
    (-0.20, [-12.,  -3.,  14.,   32.,   0.,   0.,    5.,  50., -50.,  34.,   65., -10.,  15.,  25.,  112.,  15.,  -8., -78.,   88.,   0.,  -8., -65.,   76.]),
    (-0.11, [ -8.,  -6.,  22.,   32.,  -5.,   5.,  -20.,  53., -60.,  32.,   50., -30.,  48.,  45.,  118.,  15., -20., -90.,   60.,   0., -15., -42.,   82.]),
    (-0.07, [  0.,  -3.,  24.,   30.,  -8.,  10.,  -36.,  57., -64.,  24.,   36., -18.,  48.,  49.,   70.,  15., -25.,   0.,   17., -10., -14., -50.,   82.]),
    ( 0.00, [  8.,   6.,  22.,   28.,  -8.,  10.,  -35.,  58., -60.,  18.,   33.,  -2.,  32.,  40.,   40.,  15., -25.,  -2.,   -4., -10.,  -8., -58.,   82.]),
    ( 0.10, [ 12.,  10.,  16.,   21.,  -6.,  10.,  -10.,  30., -61.,  60.,   24.,  10.,  40.,  60.,   36.,   5., -20.,  -3.,  -14.,  -5.,   8., -45.,    0.]),
    ( 0.22, [ 10.,   6.,   8.,   13.,  10.,   6.,   26., -45., -20., 125.,   30.,  45.,  18., 120.,   -5.,   0.,   4.,  -5.,   -5.,   0.,  -4.,  -5.,    0.]),
    ( 0.60, [  8.,   0.,   0.,    5.,  20.,   0.,   26., -45., -20., 125.,   30.,  45.,  18., 120.,   -5.,   0.,   4.,  -5.,   -5.,   0.,  -4.,  -5.,    0.]),
    ( 0.85, [  5.,   0.,   0.,    3.,  12.,   0.,   28., -26., -24.,  98.,   30.,  26.,  23.,  95.,   -3.,   0.,   2.,  -7.,   -3.,   0.,  -2.,  -7.,    0.]),
];

/// Muscles take this long to follow (s), so they get the posture that much ahead.
const LEAD: f32 = 0.05;
/// A kicked leg or a dipping chest needs its backswing before it goes (s).
const WIND_UP: f32 = 0.28;
/// About how long the leg pushes (s).
const PUSH: f32 = 0.10;
/// Shares of the flight: how far the throw carries on even if the arms are not wrapped, and between which
/// ones the body stops following the table and gets ready to land.
const THROWN: f32 = 0.30;
const CORKSCREW_LETS_GO: [f32; 2] = [0.55, 0.70];
const BUTTERFLY_LETS_GO: [f32; 2] = [0.70, 0.85];
/// The butterfly twist opens out of its wrap here. (It never goes over its head, so there is no upside
/// down to come back from that could tell when.)
const BUTTERFLY_OPENS: f32 = 0.75;

/// Angular momentum the take-off works towards, about the axis to the right (positive tips the body
/// backwards), the vertical, and the heading (kg m^2/s), for a flight of `USUAL_FLIGHT`. The person's
/// corkscrew has 49, 23, -16 with a flight of 0.57 s, and lands lower and more folded than the game can.
///
/// The butterfly twist leaves the ground lying level, head first. Turning about an axis that leans
/// forward by atan(16/25) takes the head halfway round and up at the same time, and the part of the
/// spin that runs along the body is the twist.
const CORKSCREW_SPIN: [f32; 3] = [64.0, 22.0, -28.0];
const BUTTERFLY_SPIN: [f32; 3] = [8.0, 25.0, 16.0];
/// Height of the center of mass when the feet come down from a twist (m).
const FEET_DOWN: f32 = 0.95;
/// Longer flights need less of it and shorter ones more (s).
const USUAL_FLIGHT: f32 = 0.75;
const LEAST_SPIN: f32 = 0.6;
const MOST_SPIN: f32 = 1.8;

/// Nobody jumps as high into a twist as straight up, so these two take off slower than a jump does. The
/// hips of the people rise 33 to 89 cm in a corkscrew and little in a butterfly kick. Lower than this the
/// body comes down before it is round, because the game's gravity is half as strong again as the real one.
const CORKSCREW_PUSH: f32 = 0.83;
const BUTTERFLY_PUSH: f32 = 0.91;
/// How far from the center of mass the push may pass, with a leg swinging up that brings momentum of its
/// own (m). A person's corkscrew gets by with about 0.18. The game's comes down sooner, so it has to spin
/// faster for the same turn, and with 0.20 it falls from some places.
const CORKSCREW_LEVER: f32 = 0.24;
const BUTTERFLY_LEVER: f32 = 0.165;
/// Arms close in this early in a corkscrew's flight, instead of at the person's pace (shares of the
/// flight): how far ahead in the table they aim, and when they are all the way there.
const ARMS_IN_BY: f32 = 0.16;
const ARMS_IN_EARLY: f32 = 0.05;
/// After a corkscrew's landing the arms are in front of the body, raised, spread and bent this much (rad).
const ARMS_FORWARD: f32 = 1.0;
const ARMS_OUT: f32 = 0.35;
const ELBOWS_BENT: f32 = 0.9;

/// Most that a folded trunk takes away from the push, as a share. In these two it is folded on
/// purpose and swings with the push instead of hanging from it.
const MOST_FOLDED: f32 = 0.33;
/// How far a level chest tips the push forward (tangent).
const BUTTERFLY_PUSH_TILT: f32 = 0.25;
/// Share of the usual time that the standing leg of a butterfly twist needs to straighten. The hips
/// are low and the leg is all that lifts them.
const BUTTERFLY_PUSH_TIME: f32 = 0.70;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Twist {
    Corkscrew,
    Butterfly,
}

impl Twist {
    pub(crate) fn wind_up(self) -> f32 {
        WIND_UP
    }

    /// The swing goes through the whole leg even from a shallow crouch, once there is a run-up.
    pub(crate) fn stroke(self, stroke: f32, run: f32) -> f32 {
        stroke.max((run / 1.5).min(1.0))
    }

    /// Share of the full push speed, and how far from the center of mass the push may pass (m).
    pub(crate) fn push_share(self) -> f32 {
        if self == Twist::Corkscrew { CORKSCREW_PUSH } else { BUTTERFLY_PUSH }
    }

    pub(crate) fn lever(self) -> f32 {
        if self == Twist::Corkscrew { CORKSCREW_LEVER } else { BUTTERFLY_LEVER }
    }

    pub(crate) fn folded(self, folded: f32) -> f32 {
        folded.min(MOST_FOLDED)
    }

    pub(crate) fn push_tilt(self, lean: V) -> V {
        if self == Twist::Butterfly { lean.cap_magnitude(BUTTERFLY_PUSH_TILT) } else { lean }
    }

    pub(crate) fn push_time(self, time: f32) -> f32 {
        if self == Twist::Butterfly { time * BUTTERFLY_PUSH_TIME } else { time }
    }

    fn table(self) -> &'static [Row] {
        if self == Twist::Corkscrew { CORKSCREW } else { BUTTERFLY }
    }

    fn lets_go(self) -> [f32; 2] {
        if self == Twist::Corkscrew { CORKSCREW_LETS_GO } else { BUTTERFLY_LETS_GO }
    }

    /// Posture at `at` on the table.
    fn posture(self, at: f32) -> [f32; 23] {
        let rows = self.table();
        let i = rows.iter().rposition(|r| r.0 <= at).unwrap_or(0).min(rows.len() - 2);
        let ((t0, a), (t1, b)) = (rows[i], rows[i + 1]);
        let u = ((at - t0) / (t1 - t0)).clamp(0.0, 1.0);
        std::array::from_fn(|k| a[k] + (b[k] - a[k]) * u)
    }
}

impl ParkourWorld {
    /// Where the body is on the table.
    fn twist_moment(&self) -> f32 {
        let p = &self.push;
        match p.phase {
            PushPhase::Gather => (p.time - self.planned_gather()).min(0.0) - PUSH + LEAD,
            PushPhase::Extend => LEAD - p.extend_time_left(),
            _ => {
                let (com, vel) = self.compute_com_state();
                let floor = self.sample_surface_y(com.x, com.y, com.z, 12.0);
                let age = p.launch_age();
                ((age + LEAD) / (age + self.fall_time(com.y - floor, vel.y)).max(0.2)).min(1.0)
            }
        }
    }

    pub(crate) fn butterfly_opens(&self) -> bool {
        self.twist_moment() > BUTTERFLY_OPENS
    }

    /// Time until a body this high, rising this fast, has its feet on the floor (s).
    fn fall_time(&self, height: f32, rising: f32) -> f32 {
        let g = -self.gravity.y;
        (rising + (rising * rising + 2.0 * g * (height - FEET_DOWN)).max(0.0).sqrt()) / g
    }

    /// Angular momentum that the take-off of a twist works towards.
    pub(crate) fn twist_spin(&self) -> Option<V> {
        let twist = self.push.twist()?;
        // Where the jump will come down decides how long it lasts.
        let (com, _) = self.compute_com_state();
        let v = V::from(self.push.target_vel);
        let mut flight = self.fall_time(FEET_DOWN, v.y);
        for _ in 0..3 {
            let floor = self.sample_surface_y(com.x + v.x * flight, com.y, com.z + v.z * flight, 12.0);
            flight = self.fall_time(com.y - floor, v.y);
        }
        let share = (USUAL_FLIGHT / flight.max(0.3)).clamp(LEAST_SPIN, MOST_SPIN);

        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let right = vector![self.facing_yaw.cos(), 0.0, -self.facing_yaw.sin()];
        let side = if self.push.twists_right() { -1.0 } else { 1.0 };
        let [over, up, ahead] = if twist == Twist::Corkscrew { CORKSCREW_SPIN } else { BUTTERFLY_SPIN };
        Some((right * over + (V::y() * up + fwd * ahead) * side) * share)
    }

    /// Winds up, throws and wraps the way the person does.
    pub(crate) fn shape_twist(&mut self, pose: &mut CoordinatedPoseTargets, input: &LimbInput, fwd: V) {
        let pushing = self.push.is_pushing();
        if pushing || self.push.launched {
            self.twist_flown = self.push.twist().filter(|_| self.push.launched);
        }
        if let Some((share, [left, right])) = self.twist_landing_arms() {
            for (shoulder, elbow, to) in
                [(&mut pose.l_shoulder, &mut pose.l_elbow_x, left), (&mut pose.r_shoulder, &mut pose.r_elbow_x, right)]
            {
                for (now, to) in shoulder.iter_mut().zip(to) {
                    *now += (to - *now) * share;
                }
                *elbow += (to[3] - *elbow) * share;
            }
        }
        let Some(twist) = self.push.twist().filter(|_| pushing || self.push.launched) else { return };
        let at = self.twist_moment();
        let landing = twist == Twist::Butterfly && at > BUTTERFLY_LETS_GO[0];
        if !pushing && !input.arm_tuck && at > THROWN && !landing {
            return; // Not wrapped: no more than a kicked jump.
        }
        let [from, to] = twist.lets_go();
        let share = 1.0 - ((at - from) / (to - from)).clamp(0.0, 1.0);

        let mut v = twist.posture(at);
        if twist == Twist::Corkscrew && at > 0.0 && at < ARMS_IN_BY {
            let (inward, soon) = (twist.posture(ARMS_IN_BY), (at / ARMS_IN_EARLY).min(1.0));
            for k in 6..14 {
                v[k] += (inward[k] - v[k]) * soon;
            }
        }
        let mirrored = self.push.twists_right();
        let side = if mirrored { -1.0 } else { 1.0 };
        let l = &self.joint_limits;
        let one = |old: f32, k: usize, limit| clamp_limit(old + (v[k].to_radians() - old) * share, limit);
        let three = |old: [f32; 3], k: usize, limits: [[f32; 2]; 3]| {
            std::array::from_fn(|i| {
                let aim = v[k + i].to_radians() * if i == 0 { 1.0 } else { side };
                clamp_limit(old[i] + (aim - old[i]) * share, limits[i])
            })
        };
        let [arm_l, arm_r, leg_l, leg_r] = if mirrored { [10, 6, 18, 14] } else { [6, 10, 14, 18] };
        pose.spine = three(pose.spine, 0, [l.spine_x, l.spine_y, l.spine_z]);
        pose.neck = three(pose.neck, 3, [l.neck_x, l.neck_y, l.neck_z]);
        pose.l_shoulder = three(pose.l_shoulder, arm_l, [l.l_shoulder_x, l.l_shoulder_y, l.l_shoulder_z]);
        pose.r_shoulder = three(pose.r_shoulder, arm_r, [l.r_shoulder_x, l.r_shoulder_y, l.r_shoulder_z]);
        pose.l_elbow_x = one(pose.l_elbow_x, arm_l + 3, l.elbow_x);
        pose.r_elbow_x = one(pose.r_elbow_x, arm_r + 3, l.elbow_x);
        pose.l_hip = three(pose.l_hip, leg_l, [l.l_hip_x, l.l_hip_y, l.l_hip_z]);
        pose.r_hip = three(pose.r_hip, leg_r, [l.r_hip_x, l.r_hip_y, l.r_hip_z]);
        pose.l_knee_x = one(pose.l_knee_x, leg_l + 3, l.knee_x);
        pose.r_knee_x = one(pose.r_knee_x, leg_r + 3, l.knee_x);
        if self.push.phase == PushPhase::Gather {
            let (sin, cos) = v[22].to_radians().sin_cos();
            pose.target_torso_up = (V::y() * cos + fwd * sin).into();
        }
    }

    /// Out of a corkscrew the arms come down in front of the body and stay there until it stands: how
    /// much of that applies, and shoulder x y z and elbow, left and right.
    pub(crate) fn twist_landing_arms(&self) -> Option<(f32, [[f32; 4]; 2])> {
        let landing = !self.push.launched && !self.push.is_pushing() && self.trick_landing > 0.0;
        (landing && self.twist_flown == Some(Twist::Corkscrew)).then(|| {
            let share = (self.trick_landing * 1.5).min(1.0);
            (share, [-ARMS_OUT, ARMS_OUT].map(|out| [ARMS_FORWARD, 0.0, out, ELBOWS_BENT]))
        })
    }
}
