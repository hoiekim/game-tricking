//! The shape of a corkscrew, taken from real people.
//!
//! The form of the jump is a person's (`motion_guard/person/corkscrew`): the wind-up of three takes, and the flight of
//! `gym`, one full corkscrew from flat ground. Both arms swing back, then up, while the back leg swings up in front.
//! They are at their highest *before* the foot leaves the floor.
//!
//! What becomes of the jump is up to the player. The kick takes the body over backward. A head that turns with it
//! brings the twist. The body is wrapped for as long as the tuck is held and opens when it is let go of, too early
//! or too late as well, and only an opened body has legs to land on.
//!
//! The table only says where the muscles aim. What the body does with that is up to the simulation: the
//! push comes from a planted foot ([`ParkourWorld::apply_push_force`]), and in the air nothing adds to
//! its height or its spin.

use rapier3d::prelude::*;

use crate::falling::{FallPhase, JointPose};
use crate::physics::{LimbInput, ParkourWorld};
use crate::push_off::PushPhase;
use crate::subconscious::{arms_to_the_side, clamp_limit, CoordinatedPoseTargets};

type V = Vector<Real>;

/// The way into the kick, as the person comes round into it: when (s, negative before toe-off), how far the hips
/// face to the side of the leg that kicks, and how far they lean ahead and to that side (degrees). The person
/// turns by a third more.
const COMES_ROUND: &[(f32, [f32; 3])] = &[
    (-0.30, [57., 32., 17.]),
    (-0.25, [48., 28., 12.]),
    (-0.20, [38., 19., 5.]),
    (-0.15, [21., 10., 3.]),
    (-0.10, [0., -2., 1.]),
    (-0.05, [-20., -16., 1.]),
    (0.00, [-36., -31., 1.]),
];

/// When, and joint angles in degrees with the signs of [`CoordinatedPoseTargets`]:
/// spine x y z, neck x y z, left shoulder x y z and elbow, right shoulder x y z and elbow,
/// left hip x y z and knee, right hip x y z and knee.
///
/// Up to toe-off the time is in seconds, negative before it. After toe-off it is the share of a flight from flat
/// ground (`FLIGHT`). The right leg swings and the body turns left. The other side is the mirror image.
type Row = (f32, [f32; 22]);

/// In the air the aims go past the angles that the person has, because the spin pulls the limbs outwards.
/// With them the hands come as close to the chest, and the feet as close together, as the person's.
#[rustfmt::skip]
const CORKSCREW: &[Row] = &[
    (-0.30, [ -13.,   2.,  -3.,  -16.,  -1.,  -1.,   20.,   7., -44.,  16.,  -13., -11.,   8.,  20.,   63.,  41.,   9., -57.,   12., -14.,  47., -60.]),
    (-0.25, [ -13.,   4.,  -8.,  -11.,   4.,   3.,   29.,   5., -40.,  34.,    7., -11.,   2.,  23.,   53.,  32.,   1., -58.,   24., -34.,  34., -48.]),
    (-0.20, [ -11.,   5.,  -9.,   -6.,   6.,   6.,   47.,   5., -45.,  54.,   34.,  -6.,   7.,  36.,   43.,  25.,  -1., -53.,   39., -28.,  22., -47.]),
    (-0.15, [  -7.,  -2.,  -7.,    6.,   5.,   7.,   82.,  17., -44.,  62.,   70.,  -8.,  27.,  51.,   31.,  17.,   2., -39.,   53., -17.,  26., -57.]),
    (-0.10, [  -1.,  -9.,  -3.,   10.,   2.,   6.,  109.,   8., -31.,  63.,   95., -10.,  38.,  52.,   15.,  13.,  -3., -25.,   67., -20.,  24., -86.]),
    (-0.08, [   0.,  -7.,   1.,   14.,   0.,   5.,  105.,   6., -29.,  68.,   94., -10.,  39.,  53.,   11.,  13.,  -6., -25.,   67., -20.,  22., -90.]),
    (-0.05, [   2.,  -4.,   7.,   20.,  -4.,   3.,   98.,   2., -26.,  76.,   92., -11.,  40.,  55.,    4.,  12., -11., -24.,   68., -20.,  19., -96.]),
    (-0.03, [   3.,  -1.,  11.,   28.,  -3.,   3.,   80.,   3., -25.,  85.,   81.,  -5.,  42.,  67.,    3.,   6., -13., -31.,   66., -19.,  14., -95.]),
    ( 0.00, [   4.,   3.,  17.,   40.,  -1.,   3.,   53.,   5., -24.,  98.,   65.,   4.,  44.,  84.,    2.,  -2., -15., -42.,   82., -17.,  -2., -94.]),
    ( 0.02, [   3.,   1.,   7.,   20.,   5.,   4.,   78.,   0., -30.,  80.,   77.,   0.,  42.,  66.,    7.,   2.,  -8., -28.,   52., -10.,   1.,-111.]),
    ( 0.03, [   1.,   2.,   8.,   22.,   8.,   4.,   68., -10., -32.,  92.,   69.,  11.,  41.,  81.,   11.,   5.,  -1., -38.,   58., -15.,  -7., -82.]),
    ( 0.10, [  -4.,   6.,  12.,   30.,  15.,   6.,   40., -42., -36., 130.,   44.,  43.,  38., 126.,   24.,  15.,  20., -78.,   45., -30., -30., -90.]),
    ( 0.20, [ -12.,   4.,   6.,   32.,  25.,   8.,   33., -53., -36., 130.,   26.,  45.,  34., 128.,   40.,  20.,  22., -96.,   52., -30., -30., -86.]),
    ( 0.30, [ -15.,   2.,   2.,   34.,  30.,  10.,   28., -53., -32., 130.,   14.,  51.,  28., 130.,   48.,  20.,  22., -98.,   54., -30., -28., -88.]),
    ( 0.40, [ -17.,  -1.,   2.,   36.,  32.,  12.,   32., -57., -32., 128.,    6.,  55.,  20., 132.,   52.,  20.,  24., -96.,   60., -28., -28., -94.]),
    ( 0.50, [ -21.,  -5.,   3.,   36.,  32.,  12.,   38., -59., -34., 120.,    0.,  51.,  14., 136.,   60., -20.,  24., -88.,   72.,  12., -28., -86.]),
    ( 0.60, [ -26.,  -5.,   4.,   36.,  28.,  10.,   42., -51., -34., 108.,    2.,  45.,  14., 138.,   70., -18.,  25., -84.,   72.,  12., -26., -85.]),
    ( 0.70, [ -28.,  -5.,   4.,   34.,  24.,   8.,   54., -26., -36.,  68.,   14.,  20.,  22.,  98.,   73.,   4.,  -4., -77.,   73.,  -8.,   6., -79.]),
    ( 0.80, [ -28.,  -3.,   2.,   30.,  18.,   5.,   66., -10., -38.,  60.,   32.,   4.,  32.,  92.,   81.,   6.,  -4., -63.,   81.,  -8.,   6., -67.]),
    ( 0.90, [ -29.,   0.,   0.,   20.,  10.,   2.,   72.,  10., -38.,  50.,   56., -14.,  36.,  84.,   81.,   6.,  -6., -43.,   81.,  -8.,   6., -49.]),
    ( 1.00, [ -30.,   2.,   0.,    8.,   4.,   0.,   68.,  20., -42.,  44.,   68., -24.,  38.,  70.,   69.,   6.,  -6., -31.,   69.,  -8.,   6., -35.]),
    ( 1.20, [ -26.,   0.,   0.,    0.,   0.,   0.,   50.,  10., -40.,  36.,   60., -14.,  34.,  50.,   59.,   6.,  -6., -55.,   59.,  -6.,   6., -57.]),
];

/// Muscles take this long to follow (s), so they get the posture that much ahead.
const LEAD: f32 = 0.05;
/// A kicked leg needs its backswing before it goes (s).
pub(crate) const WIND_UP: f32 = 0.52;
/// About how long the leg pushes (s).
const PUSH: f32 = 0.10;
/// Share of the flight up to which the throw carries on even if the arms are not wrapped.
const THROWN: f32 = 0.30;
/// The hips ride this high (m) over the leg that stands: a person hardly sinks into a kick.
const RIDES_AT: f32 = 0.891;
/// The last step of the run takes its speed: the legs push against the way as if to go back this fast (m/s), at most
/// this hard (N).
const BACK: f32 = 0.52;
pub(crate) const BRAKES: f32 = 691.0;
/// Out of a full run the push still leaves this much of it (m/s).
pub(crate) const TRAVELS: f32 = 1.51;
/// The standing foot comes down once the rest of the way fits over it (m), and this long before toe-off at the
/// most (s), at this share of the way ahead and this much further back (m). The step takes this long (s).
const OVER_ONE_FOOT: f32 = 0.635;
const STEPS_BY: f32 = 0.454;
const STEPS_AHEAD: f32 = 0.587;
const FOOT_BACK: f32 = 0.058;
const STEPS_IN: f32 = 0.084;
/// The hips are this high when that leg has no length left to push with (m).
pub(crate) const LEG_STRAIGHT: f32 = 0.955;
/// The middle of that push comes about this long after its start (s).
pub(crate) const HALF_A_PUSH: f32 = 0.03;
/// How far ahead of the tables the arms, the leg that kicks, and the hips and trunk aim while the body is on the
/// floor (s): it is slower to follow than a person's.
const ARMS_FIRST: f32 = 0.031;
const LEG_FIRST: f32 = 0.120;
const TRUNK_FIRST: f32 = 0.121;
/// How long it takes to turn out of the run (s), and how much harder than on a run it turns.
const TURNS_IN: f32 = 0.04;
const TURNS_HARDER: f32 = 3.57;
/// The table's row for toe-off with the kick through.
const OFF: f32 = 0.02;
/// Stiffness and damping of the hips while the leg swings up.
const LEGS_KICK: [f32; 2] = [18643.0, 273.1];
/// How quickly the shoulders turn to where they aim (per s, at most rad/s), and how hard.
const ARMS_HOLD: (f32, f32, f32) = (43.0, 17.8, 2000.0);
/// Between these shares the body stops following the table and its legs reach for the floor.
const LETS_GO: [f32; 2] = [0.7901, 1.084];

/// Angular momentum the take-off works towards, about the axis to the right (positive tips the body
/// backwards), the vertical, and the heading (kg m^2/s). The first is the kick's. The other two come from the head.
const SPIN: [f32; 3] = [71.87, 25.63, -14.5];
/// A head turned less than this throws nothing.
const HEAD_THROWS: f32 = 0.2;
/// How long the person's flight takes in the game (s).
const FLIGHT: f32 = 0.5004;
/// The tuck keeps the posture of this share of the flight for as long as it is held. Let go of, the body opens from
/// that one on, at this share of the person's pace.
const HOLDS: f32 = 0.7194;
const OPENS_FROM: f32 = 0.6611;
const OPENS: f32 = 0.946;
/// Legs that have had less time than this to open (s) are not under the body when the floor comes, and up to this far
/// from where they could catch it (m).
const READY: f32 = 0.03;
const MISSES: f32 = 1.0;

/// Nobody jumps as high into a corkscrew as straight up. The hips of the person who does a single one from the
/// floor rise 33 cm, and stay up for 0.57 s. Gravity is half as strong again in the game, so the same time takes
/// 47 cm, and so does this one.
pub(crate) const PUSH_SHARE: f32 = 0.5938;
/// How far from the center of mass the push may pass, with a leg swinging up that brings momentum of its
/// own (m). A person's corkscrew gets by with about 0.18. The game's has less time and longer legs to turn over, so
/// it needs more spin out of a smaller push.
pub(crate) const LEVER: f32 = 0.2775;
/// Stiffness and damping of the hips in the air: the spin pulls the legs outwards.
const LEGS_HELD: [f32; 2] = [23590.0, 276.5];
/// The same for the back.
const BACK_HOLDS: [f32; 2] = [4113.0, 128.3];

/// Hip pitch and roll and knee (degrees) of both legs when they reach for the floor, for a twist to the left, and how
/// far they get there.
const LANDS_ON: [[f32; 3]; 2] = [[86.4, 27.3, -1.6], [8.3, -32.9, -27.6]];
const LEGS_READY: f32 = 0.04066;
/// On the feet: how far the trunk stays folded over them (rad), without any speed over ground and out of a run, and
/// how long it takes until the legs and the back have pushed it up again (s).
const BENT: [f32; 2] = [1.15, 1.01];
const STANDS_IN: f32 = 0.4651;
/// Folded up to this share of it counts as balanced.
pub(crate) const MOST_BENT: f32 = 0.9155;
/// How much higher the hips stay for it (m), and for how long (s).
const RISES: f32 = 0.01427;
const RISES_FOR: f32 = 0.263;
const LANDED_SPINE: f32 = 0.03638;
/// How far it is folded after a long drop (rad): off the container.
const BENT_AFTER_A_DROP: f32 = 0.575;
/// Falling faster than this (m/s) is a long drop.
const LONG_DROP: f32 = 6.0;
/// The arms close in on the posture of this share of the flight at once, not at the person's pace, and take this
/// long (s) from where they were thrown.
const ARMS_IN_BY: f32 = 0.16;
const ARMS_IN: f32 = 0.025;
/// With the head turned they gather at the side it turns to: how long it takes them there, and out again once the body
/// opens (s).
const ASIDE_IN: f32 = 0.08693;
const ASIDE_OUT: f32 = 0.1209;
/// After the landing the arms are in front of the body, raised, spread and bent this much (rad).
const ARMS_FORWARD: f32 = 1.629;
const ARMS_OUT: f32 = 0.4995;
const ELBOWS_BENT: f32 = 0.000;

/// Most that a folded trunk takes away from the push, as a share. Here it is folded on
/// purpose and swings with the push instead of hanging from it.
pub(crate) const MOST_FOLDED: f32 = 0.33;
/// The swing goes through the whole leg even without a crouch, and a little more with a run-up.
pub(crate) fn stroke(stroke: f32, run: f32) -> f32 {
    stroke.max((run / 1.5).clamp(0.9, 1.0))
}

/// Posture at `at` on the table.
fn posture(at: f32) -> [f32; 22] {
    let i = CORKSCREW.iter().rposition(|r| r.0 <= at).unwrap_or(0).min(CORKSCREW.len() - 2);
    let ((t0, a), (t1, b)) = (CORKSCREW[i], CORKSCREW[i + 1]);
    let u = ((at - t0) / (t1 - t0)).clamp(0.0, 1.0);
    std::array::from_fn(|k| a[k] + (b[k] - a[k]) * u)
}

/// A corkscrew from toe-off until the body stands again.
#[derive(Debug, Clone, Copy, Default)]
pub struct Corkscrew {
    flown: bool,
    right: bool,
    /// The arms were wrapped in this flight.
    wrapped: bool,
    /// For how long the tuck has been held (s), and since when it has been let go of (s).
    tucked: f32,
    open: Option<f32>,
    /// Where the leg that doesn't kick steps to, and for how long it has been on its way there (s).
    stands: Option<(V, f32)>,
    /// Since the feet came down (s).
    down: f32,
    /// How far it folds over its feet `[0, 1]`: less after a long drop, and with no speed over ground.
    bends: f32,
    /// How much of a long drop it is `[0, 1]`.
    drops: f32,
}

impl Corkscrew {
    /// It has been wrapped and has opened in time, so its feet are where they have to land.
    fn lands(&self) -> bool {
        self.flown && self.open.is_some_and(|t| t > READY)
    }

    /// An angle at the landing: without speed over ground, out of a run, or after a long drop.
    fn between(&self, [still, run]: [f32; 2], drop: f32) -> f32 {
        let flat = still + (run - still) * self.bends;
        flat + (drop - flat) * self.drops
    }
}

impl ParkourWorld {
    /// Where the body is on the table.
    fn corkscrew_moment(&self) -> f32 {
        let p = &self.push;
        match p.phase {
            PushPhase::Gather => (p.time - self.planned_gather()).min(0.0) - PUSH + LEAD,
            PushPhase::Extend => LEAD - p.extend_time_left(),
            _ => match self.corkscrew.open {
                Some(t) => (OPENS_FROM + OPENS * t / FLIGHT).min(1.2),
                None => ((p.launch_age() + LEAD) / FLIGHT).min(HOLDS),
            },
        }
    }

    /// Angular momentum that the take-off of a corkscrew works towards. The leg that swings up takes the body over
    /// backward. Only a head that turns with it, away from that leg, brings the twist.
    pub(crate) fn corkscrew_spin(&self) -> Option<V> {
        if !self.push.is_corkscrew() {
            return None;
        }
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let right = vector![self.facing_yaw.cos(), 0.0, -self.facing_yaw.sin()];
        let side = if self.push.turns_right() { -1.0 } else { 1.0 };
        let [over, up, ahead] = SPIN;
        let twist = if self.corkscrew_twists() { side } else { 0.0 };
        Some(right * over + (V::y() * up + fwd * ahead) * twist)
    }

    /// The head turns away from the leg that swings up, which brings the twist.
    pub(crate) fn corkscrew_twists(&self) -> bool {
        let side = if self.push.turns_right() { -1.0 } else { 1.0 };
        -self.push.throws_the_head() * side > HEAD_THROWS
    }

    /// Winds up, throws and wraps the way the person does.
    pub(crate) fn shape_corkscrew(&self, pose: &mut CoordinatedPoseTargets, fwd: V) {
        let pushing = self.push.is_pushing();
        if self.stand_out_of_a_corkscrew(pose) {
            return;
        }
        if !self.push.is_corkscrew() || !(pushing || self.push.launched) {
            return;
        }
        let at = self.corkscrew_moment();
        let c = &self.corkscrew;
        if !pushing && !c.wrapped && at > THROWN {
            return; // Not wrapped: no more than a kicked jump.
        }
        let [from, to] = LETS_GO;
        let share = 1.0 - ((at - from) / (to - from)).clamp(0.0, 1.0);
        let holds = 1.0 - ((at - 1.0) / 0.12).clamp(0.0, 1.0);
        let share_of = |k: usize| if (6..14).contains(&k) { holds } else { share };

        let mut v = posture(at);
        if !pushing && c.open.is_none() {
            // The arms stay where they were thrown until the tuck pulls them in.
            let (up, inward) = (posture(OFF), posture(at.max(ARMS_IN_BY)));
            let w = (c.tucked / ARMS_IN).min(1.0);
            for k in 6..14 {
                v[k] = up[k] + (inward[k] - up[k]) * w;
            }
        }
        if !pushing && self.corkscrew_twists() {
            // The twist has both arms at the side it goes to, from the tuck on until the body opens.
            let aside = arms_to_the_side(-1.0).concat();
            let closed = (c.tucked / ASIDE_IN).min(1.0) * if c.open.is_none() { 1.0 } else { 0.0 };
            let opened = c.open.map_or(0.0, |t| (1.0 - t / ASIDE_OUT).clamp(0.0, 1.0));
            let w = closed.max(opened);
            for k in 6..14 {
                let up = if c.open.is_none() { posture(OFF)[k] } else { v[k] };
                v[k] = up + (aside[k - 6].to_degrees() - up) * w;
            }
        }
        if pushing {
            v[6..14].copy_from_slice(&posture((at + ARMS_FIRST).min(OFF))[6..14]);
            v[18..22].copy_from_slice(&posture((at + LEG_FIRST).min(OFF))[18..22]);
        }
        let mirrored = self.push.turns_right();
        let side = if mirrored { -1.0 } else { 1.0 };
        let l = &self.joint_limits;
        let one = |old: f32, k: usize, limit| clamp_limit(old + (v[k].to_radians() - old) * share_of(k), limit);
        let three = |old: [f32; 3], k: usize, limits: [[f32; 2]; 3]| {
            std::array::from_fn(|i| {
                let aim = v[k + i].to_radians() * if i == 0 { 1.0 } else { side };
                clamp_limit(old[i] + (aim - old[i]) * share_of(k), limits[i])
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
        if pushing {
            self.stand_on_one_leg(pose);
        }
        // Reaching for the floor with bent knees and the feet close together, so that both legs take the weight.
        if at > from {
            let k = LEGS_READY * (1.0 - share) * self.corkscrew.bends;
            let [last, first] = LANDS_ON.map(|leg| leg.map(f32::to_radians));
            let (l, r) = if mirrored { (first, last) } else { (last, first) };
            for (hip, knee, to) in
                [(&mut pose.l_hip, &mut pose.l_knee_x, l), (&mut pose.r_hip, &mut pose.r_knee_x, r)]
            {
                hip[0] += (to[0] - hip[0]) * k;
                hip[2] += (to[1] * side - hip[2]) * k;
                *knee += (to[2] - *knee) * k;
            }
        }
        if self.push.phase == PushPhase::Gather {
            let [_, ahead, aside] = self.corkscrew_turn(at);
            let right = vector![-fwd.z, 0.0, fwd.x];
            pose.target_torso_up = (V::y() + fwd * ahead.tan() + right * (aside.tan() * side)).normalize().into();
            pose.target_pelvis_height = RIDES_AT;
        }
    }

    /// How far the hips are turned to the side of the leg that swings, and lean ahead and to that side (rad).
    fn corkscrew_turn(&self, at: f32) -> [f32; 3] {
        let at = (at + TRUNK_FIRST).min(0.0);
        let i = COMES_ROUND.iter().rposition(|r| r.0 <= at).unwrap_or(0).min(COMES_ROUND.len() - 2);
        let ((t0, a), (t1, b)) = (COMES_ROUND[i], COMES_ROUND[i + 1]);
        let u = ((at - t0) / (t1 - t0)).clamp(0.0, 1.0);
        let from = (self.push.time / TURNS_IN).clamp(0.0, 1.0);
        std::array::from_fn(|i| (a[i] + (b[i] - a[i]) * u).to_radians() * from)
    }

    /// Which way the hips and the chest face while it winds up, how hard they turn there, and how
    /// fast the legs would go back to brake (m/s).
    pub(crate) fn corkscrew_faces(&self, fwd: V) -> Option<(V, f32, f32)> {
        if !self.push.is_corkscrew() || self.push.phase != PushPhase::Gather {
            return None;
        }
        let [turn, ..] = self.corkscrew_turn(self.corkscrew_moment());
        let side = if self.push.turns_right() { -1.0 } else { 1.0 };
        let right = vector![-fwd.z, 0.0, fwd.x];
        Some((fwd * turn.cos() + right * (turn.sin() * side), TURNS_HARDER, BACK))
    }

    /// The leg that doesn't kick comes down under the body, `left` seconds after toe-off (negative before it), and stays on
    /// its spot while the body goes over it.
    fn stand_on_one_leg(&self, pose: &mut CoordinatedPoseTargets) {
        let side = usize::from(self.push.turns_right());
        let (com, _) = self.compute_com_state();
        let Some((spot, since)) = self.corkscrew.stands else { return };
        let floor = self.sample_surface_y(spot.x, com.y, spot.z, 6.0);
        let there = (since / STEPS_IN).min(1.0);
        let (hip, knee) = self.leg_to(side, vector![spot.x, floor + 0.10 * (1.0 - there) - 0.01, spot.z]);
        let (h, k) =
            if side == 1 { (&mut pose.r_hip, &mut pose.r_knee_x) } else { (&mut pose.l_hip, &mut pose.l_knee_x) };
        for i in 0..3 {
            h[i] += (hip[i] - h[i]) * there;
        }
        *k += (knee - *k) * there;
    }

    /// Follows it from toe-off until it stands again.
    pub(crate) fn follow_corkscrew(&mut self, dt: f32, input: &LimbInput) {
        if self.push.is_pushing() {
            let stands = match self.corkscrew.stands {
                Some((spot, since)) => Some((spot, since + dt)),
                None if self.push.is_corkscrew() => {
                    // It steps as late as its way until toe-off still fits over one foot.
                    let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
                    let left = (LEAD - self.corkscrew_moment()).max(0.0);
                    let way = self.compute_com_state().1.dot(&fwd) * left * 0.75;
                    let spot = self.hip(usize::from(self.push.turns_right())) + fwd * (way * STEPS_AHEAD - FOOT_BACK).clamp(-0.1, 0.5);
                    (way < OVER_ONE_FOOT && left < STEPS_BY).then_some((spot, 0.0))
                }
                None => None,
            };
            self.corkscrew = Corkscrew { stands, ..Default::default() };
            return;
        }
        if self.push.launched && self.push.is_corkscrew() {
            let c = &mut self.corkscrew;
            (c.flown, c.right) = (true, self.push.turns_right());
            c.wrapped |= input.arm_tuck;
            if input.arm_tuck {
                (c.tucked, c.open) = (c.tucked + dt, None);
            } else if c.wrapped {
                (c.tucked, c.open) = (0.0, Some(c.open.unwrap_or(0.0) + dt));
            }
            let v = self.compute_com_state().1;
            let easy = |x: f32| x.clamp(0.0, 1.0);
            self.corkscrew.drops = 1.0 - easy(LONG_DROP + v.y);
            self.corkscrew.bends = easy(LONG_DROP + v.y).min(easy((v.xz().norm() - 0.5) / 1.0));
            return;
        }
        if !self.corkscrew.flown || (self.fall.phase == FallPhase::Recovering && !self.recovery.landed) {
            return;
        }
        self.corkscrew.down += dt;
        let over = self.corkscrew.down > STANDS_IN
            || self.fall.phase.is_down()
            || self.cartwheel.active
            || self.safety_roll.is_active()
            || self.vault.is_active();
        if over {
            self.corkscrew = Default::default();
        }
    }

    /// The arms hold on against the spin and so does the back, for as long as it is in the air.
    pub(crate) fn corkscrew_stays_wrapped(&self) -> bool {
        self.push.is_corkscrew() && (self.push.is_pushing() || self.push.launched && self.corkscrew.wrapped)
    }

    /// How the shoulders swing the arms, for the motors.
    pub(crate) fn corkscrew_arms(&self) -> Option<(f32, f32, f32)> {
        self.corkscrew_stays_wrapped().then_some(ARMS_HOLD)
    }

    /// How firmly the back holds the trunk on the legs, and its damping.
    pub(crate) fn corkscrew_back(&self) -> Option<[f32; 2]> {
        self.corkscrew_stays_wrapped().then_some(BACK_HOLDS)
    }

    /// How firmly the hips hold the legs in the air, and their damping: the spin pulls them outwards.
    pub(crate) fn corkscrew_legs(&self) -> Option<[f32; 2]> {
        let air = self.push.launched && self.push.is_corkscrew() && self.corkscrew.wrapped;
        if self.push.is_corkscrew() && self.push.is_pushing() {
            return Some(LEGS_KICK);
        }
        air.then_some(LEGS_HELD)
    }

    /// How far (m) the feet are from where they could catch the body when it comes down with arms and legs still
    /// wrapped, or only just let go of.
    pub(crate) fn corkscrew_misses_the_floor(&self) -> f32 {
        let c = &self.corkscrew;
        if !(c.flown && c.wrapped) {
            return 0.0;
        }
        MISSES * (1.0 - c.open.unwrap_or(0.0) / READY).clamp(0.0, 1.0)
    }

    /// Which way is up for the trunk after the landing, and how much lower the hips stay.
    pub(crate) fn corkscrew_landing(&self) -> Option<(V, f32)> {
        if !self.corkscrew.lands() {
            return None;
        }
        let t = self.corkscrew.down;
        let ahead = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let lean = self.corkscrew.between(BENT, BENT_AFTER_A_DROP) * fades(t, STANDS_IN);
        Some((V::y() * lean.cos() + ahead * lean.sin(), -RISES * fades(t, RISES_FOR)))
    }

    /// How far the trunk (its long axis `up`) is from where it should be (rad): from upright, or from anywhere
    /// between upright and folded over the feet when it comes down out of a corkscrew.
    pub(crate) fn leans_from_its_landing(&self, up: V) -> f32 {
        let plain = up.y.clamp(-1.0, 1.0).acos();
        let Some((folded, _)) = self.corkscrew_landing() else { return self.leans_out_of_a_butterfly(up).unwrap_or(plain) };
        let most = folded.y.clamp(-1.0, 1.0).acos() * MOST_BENT;
        let ahead = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let lean = up.dot(&ahead).atan2(up.y).clamp(0.0, most);
        up.angle(&(V::y() * lean.cos() + ahead * lean.sin())).min(plain)
    }

    /// Arms, back and head while it fights for its balance. Arms that have to save it do that.
    pub(crate) fn shape_corkscrew_landing(&self, pose: &mut JointPose, trouble: f32) -> bool {
        if !self.corkscrew.lands() {
            return false;
        }
        let (w, spine, neck, arms) = self.corkscrew_landing_pose();
        let free = w * (1.0 - 0.6 * ((trouble - 0.6) / 0.4).clamp(0.0, 1.0));
        for (i, to) in arms.into_iter().enumerate() {
            for k in 0..3 {
                pose.shoulder[i][k] += (to[k] - pose.shoulder[i][k]) * free;
            }
            pose.elbow[i] += (to[3] - pose.elbow[i]) * free;
        }
        pose.spine[0] += (spine - pose.spine[0]) * w;
        pose.neck[0] += (neck - pose.neck[0]) * w;
        true
    }

    /// The same once the fight is over. Whether it stands out of a corkscrew at all.
    fn stand_out_of_a_corkscrew(&self, pose: &mut CoordinatedPoseTargets) -> bool {
        let Some((up, low)) = self.corkscrew_landing().filter(|_| !self.push.launched) else { return false };
        if self.fall.phase != FallPhase::None {
            return true;
        }
        let (w, spine, neck, [left, right]) = self.corkscrew_landing_pose();
        let m = |a: f32, b: f32| a + (b - a) * w;
        pose.target_torso_up = up.into();
        pose.target_pelvis_height -= low;
        (pose.spine[0], pose.neck[0]) = (m(pose.spine[0], spine), m(pose.neck[0], neck));
        pose.l_shoulder = std::array::from_fn(|k| m(pose.l_shoulder[k], left[k]));
        pose.r_shoulder = std::array::from_fn(|k| m(pose.r_shoulder[k], right[k]));
        (pose.l_elbow_x, pose.r_elbow_x) = (m(pose.l_elbow_x, left[3]), m(pose.r_elbow_x, right[3]));
        true
    }

    /// How much of it applies, bend of the spine and the neck, and shoulder x y z and elbow, left and right.
    fn corkscrew_landing_pose(&self) -> (f32, f32, f32, [[f32; 4]; 2]) {
        let arm = |out: f32| [ARMS_FORWARD, 0.0, out, ELBOWS_BENT];
        let w = fades(self.corkscrew.down, STANDS_IN);
        (w, LANDED_SPINE, 0.0, [arm(-ARMS_OUT), arm(ARMS_OUT)])
    }
}

pub(crate) fn fades(t: f32, gone: f32) -> f32 {
    let u = (1.0 - t / gone).clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}
