//! Visual foot planting for the rendered character (issue #1).
//!
//! The physics body is still carried by support forces, so its feet slide over the floor while
//! running. This module plans where the *rendered* feet go instead: during plain grounded running
//! each foot is planted on the floor for the stance part of its gait cycle, at the spot the hip
//! will pass over at mid-stance, and swings to the next spot along an arc in between. The visible
//! thigh and shin are then solved with two-bone IK from the physics hip. The visible pelvis dips
//! smoothly through each stance and rises through flight (a runner's bob), and settles a little
//! lower if a planted leg could not otherwise reach its foot. The simulation is unchanged;
//! `character.rs` applies the result to the skinned mesh, and the gait report scores it.
//!
//! Stance length per cycle (duty factor) follows runners' contact times (Burns et al. 2021) and the
//! 100STYLE jog, made bouncier so a jog shows a short hop between steps: about 0.42 at 1.5 m/s,
//! 0.32 from 2.3 to 3.9 m/s and 0.26 at 6.4 m/s.

use crate::motion_edits::{Channel, Number, RunEdit, RunMoment};

type V3 = [f32; 3];

fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn scale(a: V3, s: f32) -> V3 {
    [a[0] * s, a[1] * s, a[2] * s]
}
fn dot(a: V3, b: V3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn len(a: V3) -> f32 {
    dot(a, a).sqrt()
}
fn norm(a: V3) -> V3 {
    let l = len(a);
    if l > 1e-6 {
        scale(a, 1.0 / l)
    } else {
        [0.0, -1.0, 0.0]
    }
}
fn lerp(a: V3, b: V3, t: f32) -> V3 {
    add(a, scale(sub(b, a), t))
}
fn smoothstep(u: f32) -> f32 {
    let u = u.clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// Length of the rendered leg (hip to ankle) over the leg the planner solves; the rendered
/// bones take the solved directions.
pub const RENDERED_LEG_SHARE: f32 = 0.9;

/// How quickly the hips follow the feet up or down a step (1/s).
const HIPS_FOLLOW: f32 = 11.0;
/// The foot reaches this far behind and ahead of the point that is planned (m).
const FOOT_BACK: f32 = 0.07;
const FOOT_AHEAD: f32 = 0.24;
/// A swinging foot clears the edge of a step by this much (m), and starts to rise this far from it (m).
const CLEARS: f32 = 0.03;
const RISES_FROM: f32 = 0.22;
/// Put down in front of a step, a foot has this much room to swing up (m).
const ROOM: f32 = 0.06;
/// A foot this far behind the hip leaves the floor (m).
const STRETCHED: f32 = 0.47;

/// Highest floor under a foot at `at` that points along `fwd`, with what is near it counting less
/// the farther it is.
fn floor_under_foot(at: V3, fwd: V3, low: f32, floor: &dyn Fn([f32; 2]) -> f32) -> f32 {
    let mut most = low;
    for i in -9..=16 {
        let a = i as f32 * 0.03;
        let off = (a - FOOT_AHEAD).max(-FOOT_BACK - a).max(0.0);
        let h = floor([at[0] + fwd[0] * a, at[2] + fwd[2] * a]);
        most = most.max(low + (h - low) * (1.0 - smoothstep(off / RISES_FROM)));
    }
    most
}

/// How far to move a landing at `at` so that the whole foot has even floor under it (m), staying
/// near `last`.
fn off_the_edge(at: V3, fwd: V3, last: f32, floor: &dyn Fn([f32; 2]) -> f32) -> f32 {
    let even = |shift: f32| {
        let h = |a: f32| floor([at[0] + fwd[0] * (shift + a), at[2] + fwd[2] * (shift + a)]);
        let n = 8;
        let step = (FOOT_BACK + FOOT_AHEAD + ROOM) / n as f32;
        (0..n).all(|i| (h(i as f32 * step - FOOT_BACK) - h((i + 1) as f32 * step - FOOT_BACK)).abs() < 0.03)
    };
    (-12..=12)
        .map(|i| i as f32 * 0.02)
        .filter(|s| even(*s))
        .min_by(|a, b| (a.abs() + (a - last).abs()).total_cmp(&(b.abs() + (b - last).abs())))
        .unwrap_or(0.0)
}

/// Fastest the planned landing spot of a swinging foot may move over the ground (m/s).
pub const LAND_SHIFT_SPEED: f32 = 4.0;

/// Stance share of a gait cycle at running speed `v` (m/s) for a leg of `leg` m, from the gait
/// profiles (about 0.41 in the jog and 0.38 at a sprint).
pub fn duty_factor_for(v: f32, leg: f32) -> f32 {
    crate::gait_profile::duty(v, leg)
}

/// Where a leg's ankle is relative to its hip for a thigh angle `thigh` (deg from straight down,
/// + = knee forward) and knee bend `knee` (deg): `(forward, down)` in metres.
pub fn leg_fk(thigh: f32, knee: f32, thigh_len: f32, shin_len: f32) -> (f32, f32) {
    let (t, s) = (thigh.to_radians(), (thigh - knee).to_radians());
    (thigh_len * t.sin() + shin_len * s.sin(), thigh_len * t.cos() + shin_len * s.cos())
}

/// Hip height above the floor (m) at stride phase `p` (0 = left landing) for a stance share
/// `duty`: the profile's hip height channel, raised or lowered so that on average through the
/// stance the profile's stance leg (with the heel rolled up over the ball as the profile has it)
/// just reaches the floor.
pub fn profile_hip_height(v: f32, p: f32, duty: f32, thigh_len: f32, shin_len: f32, foot_len: f32) -> f32 {
    use crate::gait_profile::{pose, Channel};
    let leg = thigh_len + shin_len;
    let stance_h = |q: f32| {
        let g = pose(v, leg, q);
        let (_, down) = leg_fk(g.get(Channel::Thigh), g.get(Channel::Knee), thigh_len, shin_len);
        let pitch = crate::gait_profile::foot_lift(v, leg, q).to_radians().clamp(0.0, 1.5);
        down + foot_len * pitch.sin()
    };
    let hh = |q: f32| pose(v, leg, q).get(Channel::HipHeight) * leg;
    // Each half stride: one foot's stance, then the flight to the other foot's landing.
    let u = (2.0 * p.rem_euclid(1.0)).fract();
    let half = 0.5 * (2.0 * p.rem_euclid(1.0)).floor();
    let d = (2.0 * duty).clamp(0.05, 0.99);
    // The profile's own rise and fall, set at the height where its stance leg reaches the floor
    // on average through the stance (so the stance knee bends as the profile's does, and the
    // hips bob no more than the profile's).
    let _ = (u, half);
    let k = 8;
    let mut c = 0.0;
    for i in 0..k {
        let q = d * 0.5 * (i as f32 + 0.5) / k as f32;
        c += stance_h(q) - hh(q);
    }
    // ... and no higher than lets the leg still reach the floor at toe-off.
    (hh(p) + (c / k as f32).min(stance_h(0.97 * d / 2.0) - hh(0.97 * d / 2.0))).max(0.0)
}

/// The profile's phase at stride phase `p` when each foot stays down for `duty` of the stride
/// instead of the profile's `profile_duty`: every landing and toe-off keeps its place.
fn retime(p: f32, duty: f32, profile_duty: f32) -> f32 {
    let p = p.rem_euclid(1.0);
    let half = if p < 0.5 { 0.0 } else { 0.5 };
    let q = p - half;
    half + if q < duty {
        q * profile_duty / duty
    } else {
        profile_duty + (q - duty) * (0.5 - profile_duty) / (0.5 - duty)
    }
}

/// Share of full leg length beyond which the IK eases into extension.
pub const SOFT_IK_START: f32 = 0.97;

/// Two-bone IK: knee position that puts the ankle at `target` (or as close as the leg reaches),
/// keeping the knee on the side of `pole`. Returns `(knee, ankle)`.
pub fn two_bone_ik(hip: V3, pole: V3, target: V3, thigh: f32, shin: f32) -> (V3, V3) {
    let to_t = sub(target, hip);
    // Soft IK: near full extension the leg eases toward straight instead of snapping into it
    // when the target crosses the edge of its reach.
    let full = (thigh + shin) * 0.999;
    let soft = full * SOFT_IK_START;
    let raw = len(to_t);
    let d = if raw > soft {
        soft + (full - soft) * (1.0 - (-(raw - soft) / (full - soft)).exp())
    } else {
        raw
    }
    .clamp(1e-3, full);
    let u = norm(to_t);
    let cos_a = ((thigh * thigh + d * d - shin * shin) / (2.0 * thigh * d)).clamp(-1.0, 1.0);
    let sin_a = (1.0 - cos_a * cos_a).max(0.0).sqrt();
    let to_pole = sub(pole, hip);
    let mut p = sub(to_pole, scale(u, dot(to_pole, u)));
    if len(p) < 1e-5 {
        p = [0.0, 0.0, -1.0];
    }
    let p = norm(p);
    let knee = add(hip, add(scale(u, thigh * cos_a), scale(p, thigh * sin_a)));
    let ankle = add(hip, scale(u, d));
    (knee, ankle)
}

/// Result for one leg on one frame, in world space (m).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LegSolve {
    /// Hip after the visual pelvis drop.
    pub hip: V3,
    pub knee: V3,
    /// Sole point of the rendered foot.
    pub ankle: V3,
    /// The physics hip, knee and foot the solve replaces.
    pub phys_hip: V3,
    pub phys_knee: V3,
    pub phys_ankle: V3,
    /// The ball of the foot (blended to the ankle when the planner is off). This is the point
    /// that stays put while planted.
    pub contact: V3,
    /// Heel lift while planted (radians): the foot rolls over its ball late in stance.
    pub heel_lift: f32,
    /// How much the planner drives this leg `[0, 1]`.
    pub weight: f32,
    /// True while the planned foot is planted on the floor.
    pub planted: bool,
    /// Horizontal unit vector the rendered foot points along: kept from touchdown while
    /// planted (the body turns over the foot), the body's facing otherwise.
    pub foot_fwd: V3,
}

/// Inputs for one leg on one frame, in world space (m).
#[derive(Debug, Clone, Copy)]
pub struct LegInput {
    pub hip: V3,
    pub knee: V3,
    pub ankle: V3,
    pub thigh_len: f32,
    pub shin_len: f32,
}

/// Whole-body inputs for one frame.
#[derive(Debug, Clone, Copy)]
pub struct BodyInput {
    /// Whether plain grounded running is under way (no jump, trick, landing, roll or vault).
    pub running: bool,
    /// Gait cycle phase `[0, 1)`, 0 = left foot strike.
    pub cycle_phase: f32,
    /// Gait cycles per second.
    pub cycle_rate: f32,
    /// Horizontal pelvis velocity (m/s).
    pub velocity: V3,
    /// Floor height under the character (m).
    pub ground_y: f32,
    /// Horizontal unit vector the character faces.
    pub forward: V3,
    /// How far the visible body leans into a turn (rad, positive = leaning left); the feet land
    /// that much further out from under the hips.
    pub bank: f32,
}

#[derive(Debug, Clone, Copy, Default)]
struct FootPlan {
    planted: bool,
    plant: V3,
    /// Heading of the planted foot (horizontal unit vector), kept from touchdown.
    fwd: V3,
    /// Where the swinging foot was planned last frame (it lands there, so it doesn't jump).
    last_swing: Option<V3>,
    /// Landing spot the swinging foot is heading for (it moves no faster than LAND_SHIFT_SPEED
    /// when the predicted spot jumps, as in a sharp turn or a change of pace).
    land: Option<V3>,
    liftoff: V3,
    /// Height of the floor that the foot last stood on, and the one it lands on (m).
    floor: f32,
    lands_on: f32,
    /// How low a swinging foot already reaches for that floor (m).
    reaches: f32,
    /// Point of its cycle at which the foot left the floor before its time.
    left_early: Option<f32>,
    /// How far the landing is moved to keep the foot off the edge of a step (m).
    shift: f32,
    valid: bool,
}

/// Per-foot plan, stepped once per simulation frame.
#[derive(Debug, Clone, Copy)]
pub struct FootLockSolver {
    feet: [FootPlan; 2],
    weight: f32,
    drop: f32,
    /// Seconds to blend the planner in or out.
    pub blend_time: f32,
    /// Fraction of full leg length the IK may use; the visible pelvis drops to keep within it.
    pub max_reach: f32,
    /// Most the visible pelvis may drop (m).
    pub max_drop: f32,
    /// Ankle to ball-of-foot distance (m); the heel lifts about the ball late in stance.
    pub foot_length: f32,
    /// Most a planted foot may stay twisted from the body's facing (radians) before it pivots
    /// on its ball.
    pub max_twist: f32,
    /// Last solve per leg `[left, right]`.
    pub solves: [Option<LegSolve>; 2],
    /// Last visible pelvis drop (m, positive = lower).
    pub pelvis_drop: f32,
    residual_drop: f32,
    residual_drop_vel: f32,
    /// Slowly followed height of the simulated hips while running, which the visible hips bob
    /// about (the simulated body's own bounces are not shown).
    base_y: Option<f32>,
    /// Floor that the visible hips are above while a step is close, and how fast it moves (m, m/s).
    hips_floor: Option<[f32; 2]>,
    /// Gait cycle phase of the visible legs on the last update (0 = left foot landing).
    pub cycle_phase: f32,
    /// Horizontal speed on the last update (m/s).
    pub speed: f32,
    /// Hip-to-ankle length of the legs on the last update (m).
    pub leg_len: f32,
    /// How far ahead of its hip a foot lands (m).
    pub land_ahead: f32,
    /// Hand edits to add at the current speed (`crate::motion_edits`), set before every update.
    pub edit: RunEdit,
    /// Pelvis height offset from the single move under way (m, positive = higher).
    pub move_hip_offset: f32,
    /// Gait phase, stance share and facing of the last update, for the edits to the pose.
    moment: Option<RunMoment>,
}

impl Default for FootLockSolver {
    fn default() -> Self {
        Self {
            feet: [FootPlan::default(); 2],
            weight: 0.0,
            drop: 0.0,
            blend_time: 0.15,
            max_reach: 0.97,
            max_drop: 0.10,
            foot_length: 0.14,
            max_twist: 0.6,
            solves: [None, None],
            pelvis_drop: 0.0,
            residual_drop: 0.0,
            residual_drop_vel: 0.0,
            base_y: None,
            hips_floor: None,
            cycle_phase: 0.0,
            speed: 0.0,
            leg_len: 0.85,
            land_ahead: 0.0,
            edit: RunEdit::default(),
            move_hip_offset: 0.0,
            moment: None,
        }
    }
}

impl FootLockSolver {
    /// Clears all plans (for example after a teleport or reset).
    pub fn reset(&mut self) {
        *self = Self {
            blend_time: self.blend_time,
            max_reach: self.max_reach,
            ..Self::default()
        };
    }

    /// Floor that the hips are above while a step is close.
    pub fn hips_floor(&self) -> Option<f32> {
        self.hips_floor.map(|f| f[0])
    }

    /// Where the visible run is in its gait cycle, while the planner drives the legs.
    pub fn run_moment(&self) -> Option<RunMoment> {
        self.moment.filter(|m| m.weight > 0.0)
    }

    /// Advances the plan by `dt` and solves both legs.
    pub fn update(&mut self, dt: f32, body: BodyInput, legs: [LegInput; 2]) -> [LegSolve; 2] {
        self.update_over(dt, body, legs, None)
    }

    /// The same with a step up or down close ahead: `floor` tells its height at `[x, z]`. Each foot
    /// then lands on top of the step or in front of it, never on its edge, swings high enough to
    /// clear it, and the hips follow the feet.
    pub fn update_over(
        &mut self,
        dt: f32,
        mut body: BodyInput,
        legs: [LegInput; 2],
        floor: Option<&dyn Fn([f32; 2]) -> f32>,
    ) -> [LegSolve; 2] {
        self.hips_floor = floor.map(|_| self.hips_floor.unwrap_or([body.ground_y, 0.0]));
        if let Some([height, rate]) = &mut self.hips_floor {
            // The hips are carried by the lower foot: up once the back foot has pushed off, down as
            // the front one reaches for the floor.
            let aim = self.feet.iter().filter(|f| f.valid).map(|f| if f.planted { f.floor } else { f.reaches });
            let aim = aim.reduce(f32::min).unwrap_or(*height);
            *rate += (HIPS_FOLLOW * HIPS_FOLLOW * (aim - *height) - 2.0 * HIPS_FOLLOW * *rate) * dt;
            *height += *rate * dt;
            body.ground_y = *height;
        }
        let target_w = if body.running { 1.0 } else { 0.0 };
        let step = dt / self.blend_time.max(1e-3);
        self.weight = if target_w > self.weight {
            (self.weight + step).min(target_w)
        } else {
            (self.weight - step).max(target_w)
        };
        let w = smoothstep(self.weight);

        let v = [body.velocity[0], 0.0, body.velocity[2]];
        let speed = len(v);
        let rate = body.cycle_rate.max(0.3);
        let (thigh_len, shin_len) = (legs[0].thigh_len, legs[0].shin_len);
        let leg_len = thigh_len + shin_len;
        self.cycle_phase = body.cycle_phase;
        self.speed = speed;
        self.leg_len = leg_len;
        // Where the foot lands, ahead of its hip, as in the gait profile.
        let land_pose = crate::gait_profile::pose(speed, leg_len, 0.0);
        let (ahead, _) = leg_fk(
            land_pose.get(crate::gait_profile::Channel::Thigh),
            land_pose.get(crate::gait_profile::Channel::Knee),
            thigh_len,
            shin_len,
        );
        // Ground time from the profile (the sprint's, counted from a recording at 30 frames a
        // second, includes a little of the swing either side, so it is trimmed). The foot lands
        // far enough ahead that by toe-off the hips have carried the leg back to the profile's
        // toe-off angles (with the heel rolled up over the ball), so the swing starts from the
        // profile's pose and planted feet never slide.
        let profile_duty = duty_factor_for(speed, leg_len)
            - 0.04 * crate::gait_profile::sprint_share(speed, leg_len);
        let edit = self.edit;
        let longer = edit.number(Number::ContactTime) * rate;
        let duty = if longer == 0.0 { profile_duty } else { (profile_duty + longer).clamp(0.12, 0.49) };
        // With an edited ground time the profile's stance and swing stretch or shrink to fit it.
        let retime = |p: f32| if longer == 0.0 { p } else { retime(p, duty, profile_duty) };
        self.moment = Some(RunMoment {
            phase: body.cycle_phase,
            duty,
            weight: w,
            forward: body.forward.into(),
            ground_y: body.ground_y,
        });
        let off_pose = crate::gait_profile::pose(speed, leg_len, profile_duty);
        let (behind, _) = leg_fk(
            off_pose.get(crate::gait_profile::Channel::Thigh),
            off_pose.get(crate::gait_profile::Channel::Knee),
            thigh_len,
            shin_len,
        );
        let roll = self.foot_length
            * (1.0 - crate::gait_profile::foot_lift(speed, leg_len, profile_duty).to_radians().clamp(0.0, 1.5).cos());
        let ahead = if speed > 0.5 {
            (speed * duty / rate + behind - roll).clamp(ahead, ahead + 0.15)
        } else {
            ahead
        };
        let edited_ahead = 0.01 * edit.number(Number::LandingAhead);
        let ahead = ahead + edited_ahead;
        let fwd_h = if speed > 0.3 { norm(v) } else { body.forward };
        let half_stance = scale(fwd_h, ahead);
        self.land_ahead = ahead;
        let right = norm([-fwd_h[2], 0.0, fwd_h[0]]);
        let width = crate::gait_profile::step_width(speed, leg_len) + 0.005 * edit.number(Number::StepWidth);
        let mid = scale(add(legs[0].hip, legs[1].hip), 0.5);

        let mut planned = [[0.0_f32; 3]; 2];
        let mut planted_now = [false; 2];
        for k in 0..2 {
            let leg = &legs[k];
            // Feet land a profile's step width out from the middle (closer in than the hips).
            let sign = if k == 0 { -1.0 } else { 1.0 };
            // (The rendered leg is shorter than the solved one, so its ankle sits proportionally
            // closer in under the hip: aim the solved foot that much further out.)
            // Leaning into a turn, the feet land out from under the hips toward the outside of the
            // turn, so the leg leans with the body.
            // (Aimed short of the full lean at speed: the foot also ends up further out over the
            // stance as the hips carry on round the curve.)
            let bank_out = (leg.hip[1] - body.ground_y).max(0.0)
                * body.bank.tan()
                * (1.0 - 0.2 * crate::gait_profile::sprint_share(speed, leg_len));
            let lateral = scale(
                right,
                (sign * width - dot(sub(leg.hip, mid), right)) / RENDERED_LEG_SHARE + bank_out,
            );
            let hip_ground = add([leg.hip[0], body.ground_y, leg.hip[2]], lateral);
            let p = (body.cycle_phase + 0.5 * k as f32).rem_euclid(1.0);
            let f = &mut self.feet[k];
            if self.weight <= 0.0 {
                *f = FootPlan::default();
                planned[k] = leg.ankle;
                continue;
            }
            if !f.valid {
                // Start from where the physics foot is.
                f.valid = true;
                f.planted = false;
                f.liftoff = sub(leg.ankle, [leg.hip[0], leg.ankle[1], leg.hip[2]]);
                f.floor = body.ground_y;
                f.lands_on = body.ground_y;
                f.reaches = body.ground_y;
            }
            // A foot that was put down short of a step leaves the floor when the leg is stretched.
            let behind = dot(sub(leg.hip, f.plant), body.forward);
            let stretched = floor.is_some() && f.planted && p > 0.5 * duty && behind > STRETCHED;
            if stretched {
                f.left_early = Some(p.min(duty));
            } else if p < 0.5 * duty || floor.is_none() {
                f.left_early = None;
            }
            let in_stance = p < duty && f.left_early.is_none();
            if in_stance {
                if !f.planted {
                    f.planted = true;
                    f.plant = match f.last_swing.take() {
                        Some(p) => [p[0], if floor.is_some() { f.lands_on } else { body.ground_y }, p[2]],
                        None => add(hip_ground, half_stance),
                    };
                    f.floor = f.plant[1];
                    f.lands_on = f.floor;
                    f.fwd = body.forward;
                }
                // The body turns over the planted foot; past `max_twist` the foot pivots on
                // its ball to follow, as feet do in a turn.
                let cross_y = f.fwd[2] * body.forward[0] - f.fwd[0] * body.forward[2];
                let twist = cross_y.atan2(dot(f.fwd, body.forward));
                if twist.abs() > self.max_twist {
                    let ball = add(f.plant, scale(f.fwd, self.foot_length));
                    let r = twist - twist.signum() * self.max_twist;
                    let (sn, cs) = r.sin_cos();
                    // Rotate about +Y by `r` (same sense as `twist`).
                    let nf = norm([f.fwd[0] * cs + f.fwd[2] * sn, 0.0, -f.fwd[0] * sn + f.fwd[2] * cs]);
                    f.fwd = nf;
                    f.plant = sub(ball, scale(nf, self.foot_length));
                }
                planned[k] = f.plant;
                planted_now[k] = true;
            } else {
                if f.planted {
                    f.planted = false;
                    // Leave from where the foot was drawn last (heel up, on the ball of the foot).
                    let (from, hip_then) = match self.solves[k] {
                        Some(sv) if sv.planted => (sv.ankle, sv.hip),
                        _ => (f.plant, leg.hip),
                    };
                    // Kept relative to the hip, which carries on forward.
                    if floor.is_none() {
                        f.floor = body.ground_y;
                    }
                    f.liftoff = sub(from, [hip_then[0], f.floor, hip_then[2]]);
                    f.land = None;
                    f.shift = 0.0;
                }
                let from = f.left_early.unwrap_or(duty).min(duty);
                let s = ((p - from) / (1.0 - from)).clamp(0.0, 1.0);
                let time_to_land = (1.0 - p) / rate;
                let mut land = add(add(hip_ground, scale(v, time_to_land)), half_stance);
                land[1] = body.ground_y;
                // Where the profile itself would land (the landing spot can differ in a turn or a
                // change of pace, and moves no faster than LAND_SHIFT_SPEED).
                let profile_land = sub(land, scale(fwd_h, edited_ahead));
                if let Some(floor) = floor {
                    // (Once it is nearly there the foot goes where it was going.)
                    if s < 0.8 {
                        f.shift = off_the_edge(land, body.forward, f.shift, floor);
                    }
                    land = add(land, scale(body.forward, f.shift));
                }
                if let Some(prev) = f.land {
                    let d = sub(land, prev);
                    let n = len(d);
                    let most = LAND_SHIFT_SPEED * dt;
                    if n > most {
                        land = add(prev, scale(d, most / n));
                    }
                }
                if let Some(floor) = floor {
                    f.lands_on = floor([land[0] + 0.08 * body.forward[0], land[2] + 0.08 * body.forward[2]]);
                    land[1] = f.lands_on;
                    // (On the way up it carries nothing any more.)
                    let down = if f.lands_on < f.floor { smoothstep((s - 0.2) / 0.55) } else { 1.0 };
                    f.reaches = f.floor + (f.lands_on - f.floor) * down;
                } else {
                    f.floor = body.ground_y;
                    f.lands_on = body.ground_y;
                    f.reaches = body.ground_y;
                }
                f.land = Some(land);
                // The swing leg takes the profile's thigh angle and knee bend at this phase,
                // from the visible hip.
                let g = crate::gait_profile::pose(speed, leg_len, retime(p));
                let (fw, down) = leg_fk(
                    g.get(crate::gait_profile::Channel::Thigh),
                    g.get(crate::gait_profile::Channel::Knee),
                    thigh_len,
                    shin_len,
                );
                let hip_vis = [hip_ground[0], leg.hip[1] - self.drop, hip_ground[2]];
                let mut pos = add(add(hip_vis, scale(fwd_h, fw)), [0.0, -down, 0.0]);
                // Ease out of the toe-off pose and into the planned landing.
                let start = smoothstep(s / 0.15);
                let under = f.floor + (f.lands_on - f.floor) * smoothstep(s / 0.6);
                pos[1] += under - body.ground_y;
                pos = lerp(add(f.liftoff, [leg.hip[0], f.floor, leg.hip[2]]), pos, start);
                let end = smoothstep((s - 0.5) / 0.5);
                let mut moved = sub(land, profile_land);
                if floor.is_some() {
                    moved[1] = 0.0;
                }
                pos = add(pos, scale(moved, end));
                pos[1] = pos[1].max(under.min(f.lands_on));
                if let Some(floor) = floor {
                    let low = f.floor.min(f.lands_on);
                    let edge = floor_under_foot(pos, body.forward, low, floor);
                    let clear = edge + CLEARS * ((edge - low) / 0.1).min(1.0) * smoothstep((1.0 - s) / 0.2);
                    pos[1] += (clear - pos[1]).max(0.0) * smoothstep(s / 0.2);
                }
                if s > 0.97 {
                    pos = lerp(pos, land, (s - 0.97) / 0.03);
                }
                f.last_swing = Some(pos);
                planned[k] = pos;
            }
        }

        // The visible hips follow the profile's hip height over the floor.
        let hip_phys = 0.5 * (legs[0].hip[1] + legs[1].hip[1]);
        let bob = if w > 0.0 {
            let target = body.ground_y
                + profile_hip_height(
                    speed,
                    retime(body.cycle_phase),
                    profile_duty,
                    thigh_len,
                    shin_len,
                    self.foot_length,
                )
                + 0.01 * edit.at(Channel::HipHeight, body.cycle_phase)
                + self.move_hip_offset;
            (hip_phys - target) * w
        } else {
            0.0
        };
        self.base_y = None;
        // Lower the visible pelvis further only if a planted leg still can't reach its foot.
        let mut need = 0.0_f32;
        if w > 0.0 {
            for k in 0..2 {
                if !planted_now[k] {
                    continue;
                }
                let leg = &legs[k];
                let reach = self.max_reach * (leg.thigh_len + leg.shin_len);
                let t = planned[k];
                let rel = [t[0] - leg.hip[0], 0.0, t[2] - leg.hip[2]];
                let mut dh = len(rel);
                let mut ty = t[1];
                if dot(rel, body.forward) < 0.0 {
                    dh = (dh - self.foot_length).max(0.0);
                    ty += 0.9 * self.foot_length;
                }
                let max_h = (reach * reach - dh.min(reach) * dh.min(reach)).sqrt();
                need = need.max((leg.hip[1] - bob - ty) - max_h);
            }
        }
        let need = need.clamp(0.0, self.max_drop) * w;
        // Follow it with a critically damped spring: quickly down, and only slowly back up, so
        // the extra drop settles to a steady offset instead of a second bounce per step.
        let omega = if need > self.residual_drop { 40.0 } else { 12.0 };
        let acc = omega * omega * (need - self.residual_drop) - 2.0 * omega * self.residual_drop_vel;
        self.residual_drop_vel += acc * dt;
        self.residual_drop = (self.residual_drop + self.residual_drop_vel * dt).max(0.0);
        self.drop = (bob + self.residual_drop).clamp(-0.25, 0.30);
        self.pelvis_drop = self.drop;

        let mut out = [LegSolve {
            hip: [0.0; 3],
            knee: [0.0; 3],
            ankle: [0.0; 3],
            phys_hip: [0.0; 3],
            phys_knee: [0.0; 3],
            phys_ankle: [0.0; 3],
            contact: [0.0; 3],
            heel_lift: 0.0,
            weight: 0.0,
            planted: false,
            foot_fwd: body.forward,
        }; 2];
        for k in 0..2 {
            let leg = &legs[k];
            let foot_fwd = if planted_now[k] { self.feet[k].fwd } else { body.forward };
            let hip = [leg.hip[0], leg.hip[1] - self.drop, leg.hip[2]];
            let mut target = lerp(leg.ankle, planned[k], w);
            let mut contact = target;
            let mut heel_lift = 0.0;
            if planted_now[k] {
                // The ball of the foot stays on the plant; late in stance the heel lifts and the
                // ankle swings up and forward about it, which lengthens the leg's reach.
                let reach = self.max_reach * (leg.thigh_len + leg.shin_len);
                let ball = add(planned[k], scale(foot_fwd, self.foot_length));
                // Only a foot behind the hip rolls up onto its ball; one still ahead of the hip
                // (just after touchdown) stays heel down and the leg straightens instead.
                // The heel is as high as the profile has it at this point of the stance, and higher
                // still if the leg can't otherwise reach.
                let p = (body.cycle_phase + 0.5 * k as f32).rem_euclid(1.0);
                let pitch = crate::gait_profile::foot_lift(self.speed, self.leg_len, retime(p)).to_radians().clamp(0.0, 1.4);
                for i in 0..=16 {
                    let th = pitch + i as f32 * 0.087;
                    let ankle = add(
                        ball,
                        add(
                            scale(foot_fwd, -self.foot_length * th.cos()),
                            [0.0, self.foot_length * th.sin(), 0.0],
                        ),
                    );
                    heel_lift = th;
                    target = lerp(leg.ankle, ankle, w);
                    if len(sub(target, hip)) <= reach {
                        break;
                    }
                }
                contact = lerp(leg.ankle, ball, w);
            }
            // Keep the knee pointing forward and a little out in front of the hip.
            // (between the body's facing and a planted foot's, so the knee tracks over the foot).
            let knee_fwd = norm(add(body.forward, foot_fwd));
            let knee_fwd = if dot(knee_fwd, knee_fwd) > 0.5 && knee_fwd[1] > -0.99 { knee_fwd } else { body.forward };
            let pole = add(add(hip, scale(knee_fwd, 0.6)), [0.0, -0.3, 0.0]);
            let pole = lerp(leg.knee, pole, w);
            let (knee, ankle) = if w > 0.0 || self.drop > 0.0 {
                two_bone_ik(hip, pole, target, leg.thigh_len, leg.shin_len)
            } else {
                (leg.knee, leg.ankle)
            };
            // Off the floor, track the ball of the foot too, so the point doesn't jump at plant.
            let contact = if planted_now[k] {
                contact
            } else {
                add(ankle, scale(foot_fwd, self.foot_length * w))
            };
            out[k] = LegSolve {
                hip,
                knee,
                ankle,
                contact,
                heel_lift,
                phys_hip: leg.hip,
                phys_knee: leg.knee,
                phys_ankle: leg.ankle,
                weight: w,
                planted: planted_now[k] && w > 0.5,
                foot_fwd,
            };
        }
        self.solves = [Some(out[0]), Some(out[1])];
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ik_reaches_a_reachable_target_with_correct_lengths() {
        let hip = [0.0, 0.9, 0.0];
        let (knee, ankle) = two_bone_ik(hip, [0.0, 0.5, -0.2], [0.0, 0.1, 0.1], 0.40, 0.45);
        assert!(len(sub(ankle, [0.0, 0.1, 0.1])) < 1e-4);
        assert!((len(sub(knee, hip)) - 0.40).abs() < 1e-4);
        assert!((len(sub(ankle, knee)) - 0.45).abs() < 1e-4);
        assert!(knee[2] < 0.0, "knee stays on the pole side: {knee:?}");
    }

    #[test]
    fn duty_factor_follows_the_gait_profiles() {
        // The recorded jog keeps each foot down about 41% of the stride; the sprint about 38%.
        assert!((duty_factor_for(1.8, 0.85) - 0.41).abs() < 0.02);
        assert!((duty_factor_for(6.0, 0.85) - 0.38).abs() < 0.02);
    }

    /// Runs the planner on a body moving at `speed` and returns the max planted-foot slip (m) and
    /// whether every foot was reachable.
    fn run(speed: f32, rate: f32) -> (f32, bool) {
        let mut s = FootLockSolver::default();
        let mut max_slip = 0.0_f32;
        let mut prev: [Option<V3>; 2] = [None, None];
        let mut reachable = true;
        for i in 0..240 {
            let t = i as f32 / 60.0;
            let z = -speed * t;
            let body = BodyInput {
                running: true,
                cycle_phase: (t * rate).rem_euclid(1.0),
                cycle_rate: rate,
                velocity: [0.0, 0.0, -speed],
                ground_y: 0.0,
                forward: [0.0, 0.0, -1.0],
                bank: 0.0,
            };
            // The simulated hips run about 0.75 m up (the visible ones ride higher).
            let leg = |x: f32| LegInput {
                hip: [x, 0.75, z],
                knee: [x, 0.38, z - 0.05],
                ankle: [x, 0.0, z + 0.3],
                thigh_len: 0.40,
                shin_len: 0.45,
            };
            let out = s.update(1.0 / 60.0, body, [leg(-0.11), leg(0.11)]);
            for k in 0..2 {
                let o = out[k];
                if o.planted && o.weight >= 1.0 {
                    if let Some(p) = prev[k] {
                        max_slip = max_slip.max(len(sub(o.contact, p)));
                    }
                    prev[k] = Some(o.contact);
                    // The ankle must actually reach the rolled-over foot.
                    let ball_to_ankle = len(sub(o.ankle, o.contact));
                    reachable &= (ball_to_ankle - 0.14).abs() < 0.02;
                } else {
                    prev[k] = None;
                }
            }
        }
        (max_slip, reachable)
    }

    #[test]
    fn planted_feet_do_not_slide_at_jog_or_sprint() {
        // Cycle rates close to what the game's gait clock produces at these speeds.
        for (speed, rate) in [(1.5, 1.25), (3.8, 1.45), (5.9, 1.72)] {
            let (slip, reachable) = run(speed, rate);
            assert!(
                slip < 0.005,
                "planted foot moved {slip} m per frame at {speed} m/s"
            );
            assert!(
                reachable,
                "foot left the floor while planted at {speed} m/s"
            );
        }
    }

    /// A planted foot keeps its touchdown heading while the body turns over it, and pivots on
    /// its ball (which stays put) once the twist passes `max_twist`.
    #[test]
    fn planted_foot_keeps_heading_and_pivots_on_its_ball() {
        let mut s = FootLockSolver::default();
        let leg = |x: f32| LegInput {
            hip: [x, 0.83, 0.0],
            knee: [x, 0.43, -0.05],
            ankle: [x, 0.0, 0.1],
            thigh_len: 0.40,
            shin_len: 0.45,
        };
        let body = |yaw: f32, phase: f32| BodyInput {
            running: true,
            cycle_phase: phase,
            cycle_rate: 0.01,
            velocity: [0.0; 3],
            ground_y: 0.0,
            forward: [-yaw.sin(), 0.0, -yaw.cos()],
            bank: 0.0,
        };
        // Blend fully in while the left foot is planted (phase stays inside its stance).
        for _ in 0..20 {
            s.update(1.0 / 60.0, body(0.0, 0.1), [leg(-0.11), leg(0.11)]);
        }
        let start = s.update(1.0 / 60.0, body(0.0, 0.1), [leg(-0.11), leg(0.11)])[0];
        assert!(start.planted);
        // Turn the body 0.4 rad: under max_twist, so the foot keeps pointing down -Z.
        let o = s.update(1.0 / 60.0, body(0.4, 0.1), [leg(-0.11), leg(0.11)])[0];
        assert!((o.foot_fwd[2] + 1.0).abs() < 1e-4, "{:?}", o.foot_fwd);
        // Turn 1.2 rad: the foot pivots to 0.6 rad behind the body, about a fixed ball.
        let o2 = s.update(1.0 / 60.0, body(1.2, 0.1), [leg(-0.11), leg(0.11)])[0];
        let foot_yaw = (-o2.foot_fwd[0]).atan2(-o2.foot_fwd[2]);
        assert!((foot_yaw - 0.6).abs() < 1e-3, "foot yaw {foot_yaw}");
        assert!(len(sub(o2.contact, start.contact)) < 1e-3, "ball moved: {:?} -> {:?}", start.contact, o2.contact);
    }
}
