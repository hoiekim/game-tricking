//! The shape of a butterfly twist.
//!
//! Every other jump gets its posture from its keys. Like the corkscrew ([`crate::corkscrew_form`]) this one is
//! more than the sum of its keys, so it has key poses of its own, set by hand. A person takes a wide step onto
//! one leg, turned side on to the way they go. The chest dips and swings round level from the one side to the
//! other, the back leg swings up behind, and they jump off the front leg. In the air the body stays about
//! level. The arms come in, and because the trunk already leans towards the axis that the whole body turns
//! about, it twists once round by itself. They come down bent over on the leg they jumped off, the other one
//! still up behind, put that down too and turn on until the turn has run out.
//!
//! What becomes of the jump is up to the player. The dip and the turn of the head swing it round, off the floor, and a
//! run carries it further. The arms come in with the tuck, stay in for as long as it is held, and fly out when it is let
//! go of, too early or too late as well. With the arms out it doesn't twist far enough to land, and only an opened body
//! has legs to land on.
//!
//! The tables only say where the muscles aim. What the body does with that is up to the simulation: the push
//! comes from the planted foot ([`ParkourWorld::apply_push_force`]), and in the air nothing adds to its height
//! or its spin.

use rapier3d::prelude::*;

use crate::corkscrew_form::fades;
use crate::falling::{FallPhase, JointPose};
use crate::physics::{BodyPart, LimbInput, ParkourWorld};
use crate::push_off::PushPhase;
use crate::subconscious::{arms_to_the_side, clamp_limit, CoordinatedPoseTargets};

type V = Vector<Real>;

/// One key pose. When: up to toe-off in seconds, negative before it, and after it the share of the flight that is
/// over. Which way the hips point, seen from the way the jump goes: turned to the left, tipped back and rolled
/// to the left (degrees, in this order). How high they are (m). Then the joint angles in degrees with the signs
/// of [`CoordinatedPoseTargets`]: spine x y z, neck x y z, left shoulder x y z and elbow, right shoulder x y z
/// and elbow, left hip x y z and knee, right hip x y z and knee.
///
/// It jumps off the left leg and turns left. The other side is the mirror image.
type Row = (f32, [f32; 3], f32, [f32; 22]);

/// In the air nothing points or lifts the hips, so there those numbers are 0. The arms aim past what they
/// should reach: a hand that hangs lower would touch the floor.
#[rustfmt::skip]
const BUTTERFLY: &[Row] = &[
    (-0.50, [ -60.,  -15.,    0.], 0.85, [ -15.,  -10.,    0.,     0.,    5.,    0.,    30.,  -10.,  -30.,   35.,    20.,  -20.,   20.,   35.,    30.,   20.,    5.,  -50.,    40.,  -20.,    0.,  -50.]),
    (-0.35, [-100.,  -40.,   -5.], 0.74, [ -35.,  -15.,   -5.,    -5.,    5.,    0.,    65.,  -10.,  -30.,   20.,    40.,  -10.,   20.,   20.,   100.,   35.,   15.,  -80.,    95.,  -35.,    0.,  -75.]),
    (-0.25, [-104.,  -44.,   25.], 0.74, [ -35.,  -15.,   10.,     0.,   15.,    5.,    78.,   20.,  -89.,   59.,    25.,   15.,   30.,   35.,   120.,   30.,   15.,  -80.,    90.,  -30.,  -10.,  -70.]),
    (-0.15, [ -83.,  -64.,   50.], 0.82, [ -30.,  -10.,   30.,    20.,   20.,   10.,    92.,   35.,  -93.,  164.,   -20.,   30.,   15.,   10.,   115.,   25.,    0.,  -60.,    50.,  -40.,  -15.,  -30.]),
    (-0.05, [ -56.,  -52.,   75.], 0.92, [   0.,   15.,   20.,    25.,   10.,    5.,   -27.,   10., -115.,  130.,   -20.,   -5.,   60.,    0.,    85.,   30.,  -15.,  -45.,   -15.,  -40.,   15.,  -25.]),
    ( 0.02, [ -25.,  -78.,   85.], 0.98, [   0.,   20.,   15.,    15.,    0.,    0.,   -15.,   20.,  -80.,   10.,     5.,  -25.,   85.,    5.,    85.,   35.,    0.,  -25.,   -20.,  -10.,    0.,  -10.]),
    ( 0.15, [   0.,    0.,    0.], 0.00, [   0.,   20.,   10.,    15.,  -10.,    0.,    20.,   20.,  -40.,   20.,    10.,    0.,   75.,   25.,    55.,   30.,    0.,  -25.,   -10.,  -20.,    0.,  -15.]),
    ( 0.30, [   0.,    0.,    0.], 0.00, [ -20.,   15.,   10.,   -20.,   10.,   -5.,    50.,  -20.,  -40.,   40.,     5.,   10.,   55.,   65.,    65.,   50.,   15.,  -40.,    -5.,    0.,    0.,   -5.]),
    ( 0.50, [   0.,    0.,    0.], 0.00, [ -25.,    0.,    0.,   -30.,   40.,    0.,    90.,  -50.,  -70.,   85.,   -15.,   20.,   40.,  110.,   100.,   45.,   30.,  -90.,    -5.,    0.,   10.,    0.]),
    ( 0.70, [   0.,    0.,    0.], 0.00, [ -20.,  -20.,   -5.,   -10.,   25.,   -5.,    60.,    0.,  -55.,   90.,    -1.,    0.,   30.,   71.,   110.,   50.,   30.,  -85.,     0.,   -5.,   20.,  -10.]),
    ( 0.85, [   0.,    0.,    0.], 0.00, [ -15.,  -20.,  -10.,   -20.,    0.,  -10.,    65.,  -25.,  -50.,   80.,    -6.,    5.,   40.,  119.,    78.,   60.,   10.,  -80.,     0.,  -20.,   40.,  -30.]),
    ( 1.00, [   0.,    0.,    0.], 0.00, [   0.,  -20.,  -10.,   -10.,    5.,  -15.,    55.,  -45.,  -40.,   80.,   -18.,    5.,   45.,  100.,   100.,   50.,   10.,  -31.,     5.,  -25.,   50.,  -35.]),
];

/// It begins so long before the push (s).
pub(crate) const WIND_UP: f32 = 0.53;
/// The push of the leg takes about so long (s).
const PUSH: f32 = 0.10;
/// Muscles take this long to follow (s), so toe-off comes that much early in the table.
const LEAD: f32 = 0.05;
/// How far ahead of the clock the trunk aims, and the limbs on the ground (s). In the air the limbs come this
/// share of the flight later: the turn carries them along.
const TRUNK_AHEAD: f32 = 0.036;
const LIMBS_AHEAD: f32 = 0.022;
const LIMBS_LATE: f32 = 0.07;
/// Out of the run the trunk and the limbs ease into the first pose (s).
const EASES_IN: [f32; 2] = [0.12, 0.17];
/// How hard hips and chest turn into the pose: stiffness and damping (Nm per rad and per rad/s).
const TURNS_IN: [f32; 2] = [1410.0, 69.0];
/// The legs brake the run towards this speed (m/s).
const BRAKES_TO: f32 = 0.0;
/// The hips ride this much higher than in the table (m).
const RIDES_HIGHER: f32 = 0.012;
/// The front foot picks its spot when toe-off is this close (s), and is there after the second time (s).
const STEPS: [f32; 2] = [0.39, 0.15];
/// The spot is this far behind where the body will be at toe-off, at most so far ahead of it now, and this far
/// out to the side (m).
const SPOT: [f32; 3] = [0.43, 0.65, 0.1];
/// Until this moment the back foot stands, then it swings up (s).
const LIFTS: f32 = -0.27;
/// Speed that the push works towards: up, and along (m/s). Each from standing, and how much more out of a full run.
const JUMPS: [[f32; 2]; 2] = [[3.84, 0.16], [0.52, 0.70]];
/// The push lasts until the hips are this high (m), and at most this long (s).
pub(crate) const PUSHES: [f32; 2] = [0.95, 0.185];
/// Angular momentum that the push works towards (kg m²/s): over backward, round the vertical, and rolling to
/// the outside. About as much as a person has, and the same whatever the tuck does.
const SPIN: [f32; 3] = [-34.6, 35.9, 8.8];
/// The line of the push passes the center of mass at most this far off (m). The trunk is level by now, so the
/// foot stands well to the side of the center of mass and has a much longer lever than under an upright body.
pub(crate) const LEVER: f32 = 0.284;
/// Stiffness of the hips (Nm/rad). Two long legs in a fast turn need a lot.
const HIPS: f32 = 22560.0;
/// The table's row for toe-off.
const OFF: f32 = 0.02;
/// How long the person's flight takes in the game (s).
const FLIGHT: f32 = 0.616;
/// Without the tuck the legs stay as they were thrown, as at this share of the flight. The tuck takes them on to this
/// share and keeps them there for as long as it is held. Let go of, the body opens from that one on, at this share of
/// the person's pace.
const THROWN: f32 = 0.22;
const HOLDS: f32 = 0.784;
const OPENS_FROM: f32 = 0.725;
const OPENS: f32 = 1.15;
/// The arms take this long to come in and to fly out again (s), out so far from where they land towards where they were
/// thrown (1), and a bit past it.
const ARMS_IN: f32 = 0.0286;
const ARMS_OUT: f32 = 0.0252;
const ARMS_FLY_OUT: f32 = 1.026;
/// With the head straight again, the tuck holds them in front of the chest, as at this share of the flight.
const ARMS_CROSSED: f32 = 0.50;
/// The leg it jumped off folds with the tuck, the knee well below the hips and the heel close to the seat: where hip x y z
/// and knee aim (degrees, as in the table).
const NEAR_LEG_FOLDED: [f32; 4] = [55.1, 37.1, -1.4, -124.1];
/// The other leg is that much further forward than in the table while the tuck is held (degrees, back if negative).
const FAR_LEG_WRAPPED: f32 = -3.0;
/// So much further than in the table it reaches for the floor, in full so long after the tuck was let go of (s): the back
/// straightens, the leg it jumped off turns in hip x y z and knee, and the other one goes back (degrees). It puts the foot where
/// it can take the rest of the turn out of the body.
const REACHES: [f32; 6] = [9.8, -10.8, 4.0, 13.5, -36.0, -7.1];
const REACHES_IN: f32 = 0.10;
/// How long it takes to fold and to open again (s).
const LEG_IN: f32 = 0.0525;
const LEG_OUT: f32 = 0.0312;
/// Legs that have had less time than this to open (s) are not under the body when the floor comes.
const READY: f32 = 0.03;
/// After the landing the trunk may stay this far over (rad), and is up after so long (s).
const BENT: [f32; 2] = [0.496, 0.437];
/// The hips come up that much lower at first (m), for so long (s).
const SINKS: [f32; 2] = [0.024, 0.664];
/// While it comes up, the point where the body can be stopped may be this much further outside the soles (m) than after
/// another landing before it takes a step: the turn that is left still brings it back over them.
const WAITS: f32 = 0.118;
/// The first foot down is the one it jumped off. The other one comes down this long after it (s), while the body turns on
/// over the first.
const SECOND: f32 = 0.228;
/// Until then it stays so much further up behind than in the table: hip x, hip z and knee (degrees).
const BEHIND: [f32; 3] = [-13.3, 11.8, -86.9];
/// A shoe turns on the ball of the foot. It holds against the turn with this share of its friction on one foot, and on both.
const PIVOTS: [f32; 2] = [0.029, 0.054];
/// How far from under its hip the second foot may come down (m): ahead, behind, and out to its side from and to.
const STRIDE: [f32; 4] = [0.042, 0.059, 0.059, 0.153];
/// Until it stands, the hips stay within this length of leg from the soles and come up no harder than from so far below (m,
/// see `Fight::leg_reach` and `Fight::rise`). Stretched out, it would hop round.
const LEGS: [f32; 2] = [0.841, 0.352];
/// Bent over that much more is not a stumble yet.
const MORE_BENT: f32 = 1.055;
/// Arms and back let go of their pose after this long (s).
const LETS_GO: f32 = 0.59;

/// The row of the table before this moment, and how much of the way to the next one is over.
fn at_row(at: f32) -> (usize, f32) {
    let t = BUTTERFLY;
    let i = t.iter().rposition(|r| r.0 <= at).unwrap_or(0).min(t.len() - 2);
    (i, ((at - t[i].0) / (t[i + 1].0 - t[i].0)).clamp(0.0, 1.0))
}

fn joints(at: f32) -> [f32; 22] {
    let (i, u) = at_row(at);
    let (a, b) = (&BUTTERFLY[i].3, &BUTTERFLY[i + 1].3);
    std::array::from_fn(|k| a[k] + (b[k] - a[k]) * u)
}

/// Which way the hips point, and how high they are.
fn hips(at: f32) -> (Rotation<Real>, f32) {
    let (i, u) = at_row(at);
    let (a, b) = (&BUTTERFLY[i], &BUTTERFLY[i + 1]);
    (turned(a.1).slerp(&turned(b.1), u), a.2 + (b.2 - a.2) * u)
}

/// Turned to the left, tipped back and rolled to the left (degrees), in that order.
fn turned([left, back, roll]: [f32; 3]) -> Rotation<Real> {
    Rotation::new(V::y() * left.to_radians()) * Rotation::new(V::x() * back.to_radians()) * Rotation::new(V::z() * roll.to_radians())
}

/// The butterfly twist under way.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Butterfly {
    flown: bool,
    /// It turns right, off the right leg.
    right: bool,
    /// The arms were wrapped in this flight.
    wrapped: bool,
    /// For how long the tuck has been held (s), and since when it has been let go of (s).
    tucked: f32,
    open: Option<f32>,
    /// They are at the side that the head turns to.
    aside: bool,
    /// Where the front foot stands, and since when (s).
    stands: Option<(V, f32)>,
    /// Where the back foot stood last.
    behind: Option<V>,
    /// How long it has been down again (s).
    down: f32,
}

impl Butterfly {
    /// It isn't wrapped, or has opened in time, so its feet are where they have to land.
    fn lands(&self) -> bool {
        self.flown && (!self.wrapped || self.open.is_some_and(|t| t > READY))
    }
}

impl Butterfly {
    /// Where both arms aim in the air (degrees, as in the table), when it turns left. They stay where they were thrown
    /// until the tuck pulls them in, and fly out again when it lets go.
    fn arms(&self) -> [f32; 8] {
        let row = |at: f32| -> [f32; 8] { std::array::from_fn(|k| joints(at)[6 + k]) };
        let (thrown, lands) = (row(OFF), row(1.0));
        let away = |k: usize| match self.open {
            Some(_) => lands[k] + (thrown[k] - lands[k]) * ARMS_FLY_OUT,
            None => thrown[k],
        };
        let closed = self.closed(ARMS_IN, ARMS_OUT);
        let wrap = if self.aside {
            let [l, r] = arms_to_the_side(-1.0);
            std::array::from_fn(|k| if k < 4 { l[k] } else { r[k - 4] }.to_degrees())
        } else {
            row(ARMS_CROSSED)
        };
        std::array::from_fn(|k| away(k) + (wrap[k] - away(k)) * closed)
    }

    /// How far the tuck has closed something `[0, 1]` that takes so long to come in and to go out again (s).
    fn closed(&self, comes_in: f32, goes_out: f32) -> f32 {
        match self.open {
            Some(t) => 1.0 - t / goes_out,
            None if self.wrapped => self.tucked / comes_in,
            None => 0.0,
        }
        .clamp(0.0, 1.0)
    }
}

/// Speed that the push works towards, up and along (m/s), out of this much of a run `[0, 1]`.
pub(crate) fn jumps(run: f32) -> [f32; 2] {
    JUMPS.map(|[still, more]| still + more * run)
}

impl ParkourWorld {
    /// Where in the table it is.
    fn butterfly_moment(&self) -> f32 {
        let q = &self.push;
        match q.phase {
            PushPhase::Gather => (q.time - self.planned_gather()).min(0.0) - PUSH + LEAD,
            PushPhase::Extend => LEAD - q.extend_time_left(),
            _ => match self.butterfly.open {
                Some(t) => (OPENS_FROM + OPENS * t / FLIGHT).min(1.0),
                None => ((q.launch_age() + LEAD) / FLIGHT).min(if self.butterfly.wrapped { HOLDS } else { THROWN }),
            },
        }
    }

    /// +1 when it turns left, off the left leg.
    fn butterfly_side(&self) -> f32 {
        if self.push.butterfly_turns_right() { -1.0 } else { 1.0 }
    }

    /// The angular momentum that the push works towards.
    pub(crate) fn butterfly_spin(&self) -> Option<V> {
        if !self.push.is_butterfly() {
            return None;
        }
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let right = vector![self.facing_yaw.cos(), 0.0, -self.facing_yaw.sin()];
        let s = self.butterfly_side();
        let [back, round, out] = SPIN;
        Some(right * back + (V::y() * round + fwd * out) * s)
    }

    /// Where the hips and the chest should point in the wind-up, how hard, and the speed the legs brake to.
    pub(crate) fn butterfly_aims(&self) -> Option<([Rotation<Real>; 2], [f32; 2], f32)> {
        if !self.push.is_butterfly() || self.push.phase != PushPhase::Gather {
            return None;
        }
        let at = (self.butterfly_moment() + TRUNK_AHEAD).min(0.0);
        let (mut q, _) = hips(at);
        let v = joints(at);
        let mut spine = [v[0], v[1], v[2]].map(f32::to_radians);
        if self.butterfly_side() < 0.0 {
            q = mirror(q);
            spine = [spine[0], -spine[1], -spine[2]];
        }
        let base = Rotation::new(V::y() * self.facing_yaw);
        let start = (self.push.time / EASES_IN[0]).clamp(0.0, 1.0);
        let hips = base * Rotation::identity().slerp(&q, start);
        let chest = Rotation::new(V::z() * spine[2]) * Rotation::new(V::y() * spine[1]) * Rotation::new(V::x() * spine[0]);
        Some(([hips, hips * Rotation::identity().slerp(&chest, start)], TURNS_IN, BRAKES_TO))
    }

    /// Joints and height of the hips from the wind-up to the landing.
    pub(crate) fn shape_butterfly(&self, pose: &mut CoordinatedPoseTargets) {
        let pushing = self.push.is_pushing();
        if self.stand_out_of_a_butterfly(pose) || !self.push.is_butterfly() || !(pushing || self.push.launched) {
            return;
        }
        let at = self.butterfly_moment();
        let mut v = joints(if pushing { (at + LIMBS_AHEAD).min(OFF) } else { (at - LIMBS_LATE).max(OFF) });
        if !pushing {
            v[6..14].copy_from_slice(&self.butterfly.arms());
            let folded = self.butterfly.closed(LEG_IN, LEG_OUT);
            for (joint, aim) in v[14..18].iter_mut().zip(NEAR_LEG_FOLDED) {
                *joint += (aim - *joint) * folded;
            }
            v[18] += FAR_LEG_WRAPPED * folded;
            let down = (self.butterfly.open.unwrap_or(0.0) / REACHES_IN).min(1.0);
            for (joint, more) in [0, 14, 15, 16, 17, 18].into_iter().zip(REACHES) {
                v[joint] += more * down;
            }
        }
        let start = if self.push.phase == PushPhase::Gather { (self.push.time / EASES_IN[1]).min(1.0) } else { 1.0 };
        let mirrored = self.butterfly_side() < 0.0;
        self.follow_joints(pose, &v, start, mirrored);
        if pushing {
            self.stand_on_the_near_leg(pose, at);
            pose.target_pelvis_height = hips((at + TRUNK_AHEAD).min(0.0)).1 + RIDES_HIGHER;
        }
    }

    /// Aims the joints for this row, by a share, and for the other side if it is `mirrored`.
    fn follow_joints(&self, pose: &mut CoordinatedPoseTargets, v: &[f32; 22], share: f32, mirrored: bool) {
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
    }

    /// The front foot stands where it stepped, and the back one where it is until it swings up.
    fn stand_on_the_near_leg(&self, pose: &mut CoordinatedPoseTargets, at: f32) {
        let near = usize::from(self.push.butterfly_turns_right());
        let com = self.compute_com_state().0;
        let mut put = |side: usize, spot: V, lift: f32, there: f32| {
            let floor = self.sample_surface_y(spot.x, com.y, spot.z, 6.0);
            let (hip, knee) = self.leg_to(side, vector![spot.x, floor + lift - 0.01, spot.z]);
            let (h, k) =
                if side == 1 { (&mut pose.r_hip, &mut pose.r_knee_x) } else { (&mut pose.l_hip, &mut pose.l_knee_x) };
            for i in 0..3 {
                h[i] += (hip[i] - h[i]) * there;
            }
            *k += (knee - *k) * there;
        };
        if let Some((spot, since)) = self.butterfly.stands {
            let there = (since / STEPS[1]).min(1.0);
            put(near, spot, 0.10 * (1.0 - there), there);
        }
        if let Some(spot) = self.butterfly.behind {
            put(1 - near, spot, 0.0, (1.0 - (at - LIFTS) / 0.08).clamp(0.0, 1.0));
        }
    }

    /// Remembers what the trick needs from one moment to the next.
    pub(crate) fn follow_butterfly(&mut self, dt: f32, input: &LimbInput) {
        if self.push.is_pushing() {
            if !self.push.is_butterfly() {
                self.butterfly = Default::default();
                return;
            }
            let near = usize::from(self.push.butterfly_turns_right());
            let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
            let right = vector![-fwd.z, 0.0, fwd.x];
            let left = (LEAD - self.butterfly_moment()).max(0.0);
            let (com, vel) = self.compute_com_state();
            let stands = match self.butterfly.stands {
                Some((spot, since)) => Some((spot, since + dt)),
                None => (left < STEPS[0]).then(|| {
                    let way = vel.dot(&fwd) * left * 0.6;
                    let c = vector![com.x, 0.0, com.z];
                    (c + fwd * (way - SPOT[0]).clamp(0.0, SPOT[1]) - right * (SPOT[2] * self.butterfly_side()), 0.0)
                }),
            };
            let far = self.sole(1 - near);
            let behind = self.butterfly.behind.or((stands.is_some() && far.y - self.sample_surface_y(far.x, com.y, far.z, 6.0) < 0.05).then_some(far));
            self.butterfly = Butterfly { stands, behind, ..Default::default() };
            return;
        }
        if self.push.launched && self.push.is_butterfly() {
            let c = &mut self.butterfly;
            (c.flown, c.right) = (true, self.push.butterfly_turns_right());
            c.wrapped |= input.arm_tuck;
            if input.arm_tuck {
                (c.tucked, c.open) = (c.tucked + dt, None);
                c.aside = input.head_turn * if c.right { 1.0 } else { -1.0 } > 0.1;
            } else if c.wrapped {
                (c.tucked, c.open) = (0.0, Some(c.open.unwrap_or(0.0) + dt));
            }
            return;
        }
        if !self.butterfly.lands() || (self.fall.phase == FallPhase::Recovering && !self.recovery.landed) {
            return;
        }
        self.butterfly.down += dt;
        // The turn runs out on the feet, so left and right go with the hips and the feet don't cross.
        let hips = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].rotation();
        let ahead = hips * -V::z();
        if ahead.xz().norm() > 0.3 {
            self.facing_yaw = (-ahead.x).atan2(-ahead.z);
        }
        let over = self.butterfly.down > BENT[1].max(SINKS[1]).max(LETS_GO)
            || self.fall.phase.is_down()
            || self.cartwheel.active
            || self.safety_roll.is_active()
            || self.vault.is_active();
        if over {
            self.butterfly = Default::default();
        }
    }

    /// Nothing else gives the limbs a posture now.
    pub(crate) fn butterfly_stays_wrapped(&self) -> bool {
        self.push.is_butterfly() && (self.push.is_pushing() || self.push.launched)
    }

    /// Both arms are tucked to the side it turns to.
    pub(crate) fn butterfly_holds_the_arms_aside(&self) -> bool {
        self.push.launched && self.push.is_butterfly() && self.butterfly.aside && self.butterfly.open.is_none()
    }

    /// How far (m) the feet are from where they could catch the body when it comes down still wrapped.
    pub(crate) fn butterfly_misses_the_floor(&self) -> f32 {
        let c = &self.butterfly;
        if !(c.flown && c.wrapped) {
            return 0.0;
        }
        (1.0 - c.open.unwrap_or(0.0) / READY).clamp(0.0, 1.0)
    }

    /// Stiffness and damping of the shoulders and the reach of their torque (as for the corkscrew).
    pub(crate) fn butterfly_arms(&self) -> Option<(f32, f32, f32)> {
        self.butterfly_stays_wrapped().then_some((43.0, 17.8, 2000.0))
    }

    /// Stiffness and damping of the hips.
    pub(crate) fn butterfly_legs(&self) -> Option<[f32; 2]> {
        self.butterfly_stays_wrapped().then_some([HIPS, 2.0 * HIPS.sqrt()])
    }

    /// Which way is up for the trunk after the landing, over the way it already leans, and how much lower the hips stay.
    pub(crate) fn butterfly_landing(&self) -> Option<(V, f32)> {
        if !self.butterfly.lands() {
            return None;
        }
        let up = self.rigid_body_set[self.part_handle(BodyPart::Torso)].rotation() * V::y();
        let ahead = vector![up.x, 0.0, up.z].try_normalize(0.05).unwrap_or(V::zeros());
        let lean = BENT[0] * fades(self.butterfly.down, BENT[1]);
        Some((V::y() * lean.cos() + ahead * lean.sin(), SINKS[0] * fades(self.butterfly.down, SINKS[1])))
    }

    /// How much longer it waits with a step after the landing (m, see `Fight::out_of_balance`).
    pub(crate) fn butterfly_waits(&self) -> f32 {
        if self.butterfly.lands() { WAITS } else { 0.0 }
    }

    /// The first foot is down and the other one is still up behind: it is this one's turn, and it takes so long (s).
    pub(crate) fn butterfly_second_foot(&self) -> Option<(usize, f32)> {
        let far = usize::from(!self.butterfly.right);
        let r = &self.recovery;
        (self.butterfly.lands() && r.steps == 0 && r.planted(1 - far).is_some() && r.planted(far).is_none()).then_some((far, SECOND))
    }

    /// It does not stand yet while the second foot is still to come.
    pub(crate) fn butterfly_on_one_foot(&self) -> bool {
        self.butterfly.lands() && self.recovery.planted(usize::from(!self.butterfly.right)).is_none()
    }

    /// The body turns too fast for a spot on the floor: the second foot comes down where the leg gets to as it turns along,
    /// on its own side of the body.
    pub(crate) fn butterfly_within_reach(&self, side: usize, to: V) -> V {
        if !self.butterfly.lands() || self.recovery.steps > self.recovery.put_down {
            return to;
        }
        let under = self.hip(side);
        let (sin, cos) = self.facing_yaw.sin_cos();
        let (ahead, right) = (vector![-sin, 0.0, -cos], vector![cos, 0.0, -sin]);
        let out = if side == 0 { -1.0 } else { 1.0 };
        let way = to - under;
        let on = ahead * way.dot(&ahead).clamp(-STRIDE[1], STRIDE[0]) + right * out * (way.dot(&right) * out).clamp(STRIDE[2], STRIDE[3]);
        vector![under.x + on.x, to.y, under.z + on.z]
    }

    /// Hip and knee of the leg that is still up behind, as it came down (rad), if this is that leg.
    pub(crate) fn butterfly_leg_behind(&self, side: usize) -> Option<([f32; 3], f32)> {
        let far = usize::from(!self.butterfly.right);
        (self.butterfly.lands() && side == far && self.recovery.steps == self.recovery.put_down).then(|| {
            let v = joints(1.0).map(f32::to_radians);
            let out = if self.butterfly.right { -1.0 } else { 1.0 };
            ([v[18] + (REACHES[5] + BEHIND[0]).to_radians(), v[19] * out, (v[20] + BEHIND[1].to_radians()) * out], v[21] + BEHIND[2].to_radians())
        })
    }

    /// How far the legs reach after the landing, and how hard they stretch (see [`LEGS`]).
    pub(crate) fn butterfly_keeps_low(&self) -> Option<[f32; 2]> {
        self.butterfly.lands().then_some(LEGS)
    }

    /// How hard the soles hold against the turn (share of their friction), on one foot and on both.
    pub(crate) fn butterfly_pivots(&self) -> Option<[f32; 2]> {
        self.butterfly.lands().then_some(PIVOTS)
    }

    /// How far the trunk tips past the bend it lands with, whichever way that bend points.
    pub(crate) fn leans_out_of_a_butterfly(&self, up: V) -> Option<f32> {
        let (folded, _) = self.butterfly_landing()?;
        let most = folded.y.clamp(-1.0, 1.0).acos() * MORE_BENT;
        Some((up.y.clamp(-1.0, 1.0).acos() - most).max(0.0))
    }

    /// It lands on one leg. Putting the other one down next is part of the trick, not a step to catch a fall.
    pub(crate) fn butterfly_puts_down(&mut self, side: usize) {
        let far = usize::from(!self.butterfly.right);
        if self.butterfly.lands() && self.recovery.steps == 1 && side == far && self.recovery.planted(far).is_none() {
            self.recovery.put_down = 1;
        }
    }

    /// Arms and back stay as they came down, then let go. Arms that have to save the landing do that.
    pub(crate) fn shape_butterfly_landing(&self, pose: &mut JointPose, trouble: f32) -> bool {
        if !self.butterfly.lands() {
            return false;
        }
        let (w, spine, arms) = self.butterfly_landing_pose();
        let free = w * (1.0 - 0.6 * ((trouble - 0.6) / 0.4).clamp(0.0, 1.0));
        for (i, to) in arms.into_iter().enumerate() {
            for k in 0..3 {
                pose.shoulder[i][k] += (to[k] - pose.shoulder[i][k]) * free;
            }
            pose.elbow[i] += (to[3] - pose.elbow[i]) * free;
        }
        pose.spine[0] += (spine - pose.spine[0]) * w;
        true
    }

    /// The same once the fight is over. Whether it stands out of a butterfly twist at all.
    fn stand_out_of_a_butterfly(&self, pose: &mut CoordinatedPoseTargets) -> bool {
        let Some((up, _)) = self.butterfly_landing().filter(|_| !self.push.launched) else { return false };
        if self.fall.phase == FallPhase::None {
            let (w, spine, [left, right]) = self.butterfly_landing_pose();
            let m = |a: f32, b: f32| a + (b - a) * w;
            pose.target_torso_up = up.into();
            pose.spine[0] = m(pose.spine[0], spine);
            pose.l_shoulder = std::array::from_fn(|k| m(pose.l_shoulder[k], left[k]));
            pose.r_shoulder = std::array::from_fn(|k| m(pose.r_shoulder[k], right[k]));
            (pose.l_elbow_x, pose.r_elbow_x) = (m(pose.l_elbow_x, left[3]), m(pose.r_elbow_x, right[3]));
        }
        true
    }

    /// How much of it applies, the bend of the spine, and shoulder x y z and elbow, left and right.
    fn butterfly_landing_pose(&self) -> (f32, f32, [[f32; 4]; 2]) {
        let v = joints(1.0).map(f32::to_radians);
        let arm = |k: usize, side: f32| [v[k], v[k + 1] * side, v[k + 2] * side, v[k + 3]];
        let arms = if self.butterfly.right { [arm(10, -1.0), arm(6, -1.0)] } else { [arm(6, 1.0), arm(10, 1.0)] };
        (fades(self.butterfly.down, LETS_GO), v[0], arms)
    }
}

/// The same turn for the other side: the picture in a mirror that swaps left and right.
fn mirror(q: Rotation<Real>) -> Rotation<Real> {
    let a = q.scaled_axis();
    Rotation::new(vector![a.x, -a.y, -a.z])
}
