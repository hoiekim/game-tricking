//! The shape of a corkscrew, taken from real people.
//!
//! Every other jump gets its posture from its keys. A corkscrew is more than the sum of its keys: what
//! turns the body is the order in which arms, chest and legs go. So it follows a person instead
//! (`motion_guard/person/corkscrew`): the wind-up of three takes, and the flight of `gym`, one full
//! corkscrew from flat ground. Both arms swing back, then up, while the back leg swings up in front. They
//! are at their highest *before* the foot leaves the floor.
//!
//! The table only says where the muscles aim. What the body does with that is up to the simulation: the
//! push comes from a planted foot ([`ParkourWorld::apply_push_force`]), and in the air nothing adds to
//! its height or its spin.
//!
//! The butterfly twist isn't here: only the kick it grows from is on file. Shaped after that kick its body
//! stood up halfway through the flight, or lay flat and did not come back up on its feet.

use rapier3d::prelude::*;

use crate::falling::{FallPhase, JointPose};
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
    (-0.40, [ -15.,   6.,  -3.,  -15.,   0.,   0.,  -40.,   0., -15.,  10.,  -40.,  -8.,  18.,  10.,   70.,  15.,   0., -55.,   -8., -10.,  12., -55.,   30.]),
    (-0.30, [ -14.,   3.,  -5.,  -12.,   0.,   0.,  -45.,   0., -14.,   8.,  -45.,  -8.,  18.,   8.,   70.,  15.,   0., -52.,  -12.,  -4.,  12.,-106.,   34.]),
    (-0.22, [ -13.,   0.,  -5.,   -8.,   0.,   0.,  -12.,   3., -10.,  12.,  -25., -10.,  10.,   8.,   60.,  15.,   0., -55.,   -5.,   0.,  12., -86.,   30.]),
    (-0.16, [ -10.,   2.,  -4.,   -3.,   0.,   0.,   25.,  -8., -12.,  28.,   25., -15.,  12.,  20.,   50.,  15.,   0., -50.,   22.,   0.,  12., -74.,    4.]),
    (-0.10, [  -5.,   0.,  -2.,    4.,   0.,   2.,   76.,  -5., -29.,  49.,   74.,  -4.,  28.,  42.,   30.,  10.,  -3., -38.,    9.,  -5.,   7., -67.,  -14.]),
    (-0.05, [  -1.,  -1.,   1.,   10.,   0.,   2.,   92.,   0., -31.,  61.,   86.,   0.,  34.,  50.,   14.,   5.,  -6., -28.,   21.,  -8.,   4., -89.,  -26.]),
    ( 0.00, [   3.,   1.,   7.,   20.,   5.,   4.,   78.,   0., -30.,  80.,   77.,   0.,  42.,  66.,    7.,   2.,  -8., -28.,   19., -10.,   1.,-103.,  -30.]),
    ( 0.02, [   3.,   1.,   7.,   20.,   5.,   4.,   78.,   0., -30.,  80.,   77.,   0.,  42.,  66.,    7.,   2.,  -8., -28.,   19., -10.,   1.,-103.,  -30.]),
    ( 0.03, [   1.,   2.,   8.,   22.,   8.,   4.,   68., -10., -32.,  92.,   69.,  11.,  41.,  81.,   11.,   5.,  -1., -38.,   58., -15.,  -7., -82.,  -22.]),
    ( 0.10, [  -4.,   6.,  12.,   30.,  15.,   6.,   40., -42., -36., 130.,   44.,  43.,  38., 126.,   24.,  15.,  20., -70.,   45., -30., -30., -90.,    0.]),
    ( 0.20, [ -12.,   4.,   6.,   32.,  25.,   8.,   33., -53., -36., 130.,   26.,  45.,  34., 128.,   40.,  20.,  22., -88.,   52., -30., -30., -86.,    0.]),
    ( 0.30, [ -15.,   2.,   2.,   34.,  30.,  10.,   28., -53., -32., 130.,   14.,  51.,  28., 130.,   48.,  20.,  22., -90.,   54., -30., -28., -88.,    0.]),
    ( 0.40, [ -17.,  -1.,   2.,   36.,  32.,  12.,   32., -57., -32., 128.,    6.,  55.,  20., 132.,   52.,  20.,  24., -88.,   60., -28., -28., -94.,    0.]),
    ( 0.50, [ -21.,  -5.,   3.,   36.,  32.,  12.,   38., -59., -34., 120.,    0.,  51.,  14., 136.,   60., -20.,  24., -80.,   72.,  12., -28., -86.,    0.]),
    ( 0.60, [ -26.,  -5.,   4.,   36.,  28.,  10.,   42., -51., -34., 108.,    2.,  45.,  14., 138.,   74., -18.,  25., -84.,   76.,  12., -26., -88.,    0.]),
    ( 0.70, [ -28.,  -5.,   4.,   34.,  24.,   8.,   54., -26., -36.,  68.,   14.,  20.,  22.,  98.,   80.,   4.,  -4., -82.,   80.,  -8.,   6., -84.,    0.]),
    ( 0.80, [ -28.,  -3.,   2.,   30.,  18.,   5.,   66., -10., -38.,  60.,   32.,   4.,  32.,  92.,   88.,   6.,  -4., -68.,   88.,  -8.,   6., -72.,    0.]),
    ( 0.90, [ -29.,   0.,   0.,   20.,  10.,   2.,   72.,  10., -38.,  50.,   56., -14.,  36.,  84.,   88.,   6.,  -6., -48.,   88.,  -8.,   6., -54.,    0.]),
    ( 1.00, [ -30.,   2.,   0.,    8.,   4.,   0.,   68.,  20., -42.,  44.,   68., -24.,  38.,  70.,   76.,   6.,  -6., -36.,   76.,  -8.,   6., -40.,    0.]),
    ( 1.20, [ -26.,   0.,   0.,    0.,   0.,   0.,   50.,  10., -40.,  36.,   60., -14.,  34.,  50.,   66.,   6.,  -6., -60.,   66.,  -6.,   6., -62.,    0.]),
];

/// Muscles take this long to follow (s), so they get the posture that much ahead.
const LEAD: f32 = 0.05;
/// A kicked leg needs its backswing before it goes (s).
pub(crate) const WIND_UP: f32 = 0.28;
/// About how long the leg pushes (s).
const PUSH: f32 = 0.10;
/// Share of the flight up to which the throw carries on even if the arms are not wrapped.
const THROWN: f32 = 0.30;
/// The hips ride this high (m) over the leg that stands: a person hardly sinks into a kick.
const RIDES_AT: f32 = 0.90;
/// The leg that stands steps down this long before toe-off, and takes this long for it (s).
const STEPS_DOWN: f32 = 0.41;
const STEPS_DOWN_IN: f32 = 0.114;
/// The body is right over that foot this long before toe-off (s), and the foot this far behind the hip (m).
const STANDS_BEHIND: f32 = 0.1044;
const FOOT_BACK: f32 = 0.069;
/// The hips are this high when that leg has no length left to push with (m).
pub(crate) const LEG_STRAIGHT: f32 = 0.961;
/// How far ahead of the table the arms and the trunk aim while the body is on the floor (s), and how much further
/// back the trunk aims (degrees), because it is slower to follow than a person's.
const ARMS_FIRST: f32 = 0.01;
const TRUNK_FIRST: f32 = 0.034;
const LEANS_BACK: f32 = 11.65;
/// The table's row for toe-off with the kick through.
const OFF: f32 = 0.02;
/// Stiffness and damping of the hips while the leg swings up.
const LEGS_KICK: [f32; 2] = [12490.0, 220.8];
/// Between these shares the body stops following the table and its legs reach for the floor.
const LETS_GO: [f32; 2] = [0.776, 0.926];

/// Angular momentum the take-off works towards, about the axis to the right (positive tips the body
/// backwards), the vertical, and the heading (kg m^2/s), for a flight of `USUAL_FLIGHT`.
const SPIN: [f32; 3] = [57.71, 13.54, -13.75];
/// Longer flights need less of it and shorter ones more (s).
const USUAL_FLIGHT: f32 = 0.75;
const MOST_SPIN: f32 = 1.8;
/// From this long on (s) it is a jump down from something. A body that opens to look for the floor needs all of
/// this one by the time it falls as long as off the container.
const LONG_FLIGHT: f32 = 0.6;
const FAR_FLIGHT: f32 = 0.82;
const FAR_SPIN: [f32; 3] = [75.6, 26.4, -10.2];
/// Height of the center of mass when the feet leave the floor, and when they come down with the hips bent (m).
const TOES_OFF: f32 = 0.95;
const FEET_DOWN: f32 = 0.9164;

/// Nobody jumps as high into a corkscrew as straight up. The hips of the person who does a single one from the
/// floor rise 33 cm, and stay up for 0.57 s. Gravity is half as strong again in the game, so the same time takes
/// 47 cm. This one rises 63 cm, because the hips start out lower than they come down. Much lower, and it lands
/// less surely.
pub(crate) const PUSH_SHARE: f32 = 0.687;
/// How far from the center of mass the push may pass, with a leg swinging up that brings momentum of its
/// own (m). A person's corkscrew gets by with about 0.18. The game's has less time and longer legs to turn over, so
/// it needs more spin out of a smaller push.
pub(crate) const LEVER: f32 = 0.28;
/// Stiffness and damping of the hips in the air: the spin pulls the legs outwards.
const LEGS_HELD: [f32; 2] = [23590.0, 276.5];

/// Inertia of the opened body (kg m^2), and how far short of upright it may come down (rad): after a long drop or
/// without any speed over ground, and out of a run.
const OPEN_INERTIA: f32 = 11.01;
const COMES_DOWN: [f32; 2] = [1.136, 1.058];
/// Hip pitch and roll and knee (degrees) of both legs when they reach for the floor, for a twist to the left, and how
/// far they get there.
const LANDS_ON: [[f32; 3]; 2] = [[85.4, 27.3, -11.9], [16.2, -32.9, -33.1]];
const LEGS_READY: f32 = 0.652;
/// On the feet: how far the trunk stays folded over them (rad), in the same two cases, and how long it takes
/// until the legs and the back have pushed it up again (s).
const BENT: [f32; 2] = [1.033, 1.125];
const STANDS_IN: f32 = 0.599;
/// Folded up to this share of it counts as balanced.
const MOST_BENT: f32 = 0.9155;
/// How much lower the hips stay for it (m), and for how long (s).
const GIVES: f32 = 0.108;
const GIVES_FOR: f32 = 0.31;
const LANDED_SPINE: f32 = -0.2719;
/// Falling faster than this (m/s) is a long drop.
const LONG_DROP: f32 = 6.0;
/// Arms close in this early in the flight, instead of at the person's pace (shares of the
/// flight): how far ahead in the table they aim, and when they are all the way there.
const ARMS_IN_BY: f32 = 0.16;
const ARMS_IN_EARLY: f32 = 0.05;
/// After the landing the arms are in front of the body, raised, spread and bent this much (rad).
const ARMS_FORWARD: f32 = 0.928;
const ARMS_OUT: f32 = 0.345;
const ELBOWS_BENT: f32 = 0.173;

/// Most that a folded trunk takes away from the push, as a share. Here it is folded on
/// purpose and swings with the push instead of hanging from it.
pub(crate) const MOST_FOLDED: f32 = 0.33;
/// The swing goes through the whole leg even without a crouch, and a little more with a run-up.
pub(crate) fn stroke(stroke: f32, run: f32) -> f32 {
    stroke.max((run / 1.5).clamp(0.9, 1.0))
}

/// Posture at `at` on the table.
fn posture(at: f32) -> [f32; 23] {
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
    /// Since the feet came down (s).
    down: f32,
    /// How far it folds over its feet `[0, 1]`: less after a long drop, and with no speed over ground.
    bends: f32,
}

impl Corkscrew {
    /// It has all of a corkscrew, and so its landing too.
    fn lands(&self) -> bool {
        self.flown && self.wrapped
    }
}

impl ParkourWorld {
    /// Where the body is on the table.
    fn corkscrew_moment(&self) -> f32 {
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

    /// Time until a body this high, rising this fast, has its feet on the floor (s).
    fn fall_time(&self, height: f32, rising: f32) -> f32 {
        let g = -self.gravity.y;
        (rising + (rising * rising + 2.0 * g * (height - FEET_DOWN)).max(0.0).sqrt()) / g
    }

    /// Angular momentum that the take-off of a corkscrew works towards.
    pub(crate) fn corkscrew_spin(&self) -> Option<V> {
        if !self.push.is_corkscrew() {
            return None;
        }
        // Where the jump will come down decides how long it lasts.
        let (com, _) = self.compute_com_state();
        let v = V::from(self.push.target_vel);
        let mut flight = self.fall_time(TOES_OFF, v.y);
        for _ in 0..3 {
            let floor = self.sample_surface_y(com.x + v.x * flight, com.y, com.z + v.z * flight, 12.0);
            flight = self.fall_time(com.y - floor, v.y);
        }
        let share = USUAL_FLIGHT / flight.clamp(USUAL_FLIGHT / MOST_SPIN, LONG_FLIGHT);
        let long = ((flight - LONG_FLIGHT) / (FAR_FLIGHT - LONG_FLIGHT)).clamp(0.0, 1.0);

        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let right = vector![self.facing_yaw.cos(), 0.0, -self.facing_yaw.sin()];
        let side = if self.push.turns_right() { -1.0 } else { 1.0 };
        let [over, up, ahead]: [f32; 3] = std::array::from_fn(|i| SPIN[i] * share * (1.0 - long) + FAR_SPIN[i] * long);
        Some(right * over + (V::y() * up + fwd * ahead) * side)
    }

    /// Winds up, throws and wraps the way the person does.
    pub(crate) fn shape_corkscrew(&self, pose: &mut CoordinatedPoseTargets, input: &LimbInput, fwd: V) {
        let pushing = self.push.is_pushing();
        if self.stand_out_of_a_corkscrew(pose) {
            return;
        }
        if !self.push.is_corkscrew() || !(pushing || self.push.launched) {
            return;
        }
        let at = self.corkscrew_moment();
        if !pushing && !input.arm_tuck && at > THROWN && !self.corkscrew.wrapped {
            return; // Not wrapped: no more than a kicked jump.
        }
        let [from, to] = LETS_GO;
        let share = 1.0 - ((at - from) / (to - from)).clamp(0.0, 1.0);

        let mut v = posture(at);
        if at > 0.0 && at < ARMS_IN_BY {
            let (inward, soon) = (posture(ARMS_IN_BY), (at / ARMS_IN_EARLY).min(1.0));
            for k in 6..14 {
                v[k] += (inward[k] - v[k]) * soon;
            }
        }
        if pushing {
            // The arms go a little ahead.
            v[6..14].copy_from_slice(&posture((at + ARMS_FIRST).min(OFF))[6..14]);
        }
        let mirrored = self.push.turns_right();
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
        if pushing {
            self.stand_on_one_leg(pose, at - LEAD, fwd);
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
            let (sin, cos) = (posture((at + TRUNK_FIRST).min(0.0))[22] - LEANS_BACK).to_radians().sin_cos();
            pose.target_torso_up = (V::y() * cos + fwd * sin).into();
            pose.target_pelvis_height = RIDES_AT;
        }
    }

    /// The leg that doesn't kick comes down under the body, `left` seconds after toe-off (negative before it), and stays on
    /// its spot while the body goes over it.
    fn stand_on_one_leg(&self, pose: &mut CoordinatedPoseTargets, left: f32, fwd: V) {
        let side = usize::from(self.push.turns_right());
        let (com, vel) = self.compute_com_state();
        let ahead = (vel.dot(&fwd) * (-left - STANDS_BEHIND)).clamp(-0.35, 0.35) - FOOT_BACK;
        let spot = self.hip(side) + fwd * ahead;
        let floor = self.sample_surface_y(spot.x, com.y, spot.z, 6.0);
        let there = ((left + STEPS_DOWN) / STEPS_DOWN_IN).clamp(0.0, 1.0);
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
            self.corkscrew = Default::default();
            return;
        }
        if self.push.launched && self.push.is_corkscrew() {
            let c = &mut self.corkscrew;
            (c.flown, c.right) = (true, self.push.turns_right());
            c.wrapped |= input.arm_tuck;
            let v = self.compute_com_state().1;
            let easy = |x: f32| x.clamp(0.0, 1.0);
            self.corkscrew.bends = easy(LONG_DROP + v.y).min(easy((v.xz().norm() - 0.5) / 1.0));
            return;
        }
        if !self.corkscrew.lands() || (self.fall.phase == FallPhase::Recovering && !self.recovery.landed) {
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
        self.push.launched && self.push.is_corkscrew() && self.corkscrew.wrapped
    }

    /// How firmly the hips hold the legs in the air, and their damping: the spin pulls them outwards.
    pub(crate) fn corkscrew_legs(&self) -> Option<[f32; 2]> {
        let air = self.push.launched && self.push.is_corkscrew() && self.corkscrew.wrapped;
        if self.push.is_corkscrew() && self.push.is_pushing() {
            return Some(LEGS_KICK);
        }
        air.then_some(LEGS_HELD)
    }

    /// Inertia of the opened body, and how far short of upright it may come down, for whoever times the opening.
    pub(crate) fn corkscrew_lands(&self) -> Option<(f32, f32)> {
        self.corkscrew.lands().then(|| (OPEN_INERTIA, COMES_DOWN[0] + (COMES_DOWN[1] - COMES_DOWN[0]) * self.corkscrew.bends))
    }

    /// Which way is up for the trunk after the landing, and how much lower the hips stay.
    pub(crate) fn corkscrew_landing(&self) -> Option<(V, f32)> {
        if !self.corkscrew.lands() {
            return None;
        }
        let t = self.corkscrew.down;
        let ahead = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let lean = (BENT[0] + (BENT[1] - BENT[0]) * self.corkscrew.bends) * fades(t, STANDS_IN);
        Some((V::y() * lean.cos() + ahead * lean.sin(), GIVES * fades(t, GIVES_FOR)))
    }

    /// How far the trunk (its long axis `up`) is from where it should be (rad): from upright, or from anywhere
    /// between upright and folded over the feet when it comes down out of a corkscrew.
    pub(crate) fn leans_from_its_landing(&self, up: V) -> f32 {
        let plain = up.y.clamp(-1.0, 1.0).acos();
        let Some((folded, _)) = self.corkscrew_landing() else { return plain };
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

fn fades(t: f32, gone: f32) -> f32 {
    let u = (1.0 - t / gone).clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}
