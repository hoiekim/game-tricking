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

/// How far ahead of the hip a foot lands while running, in leg lengths, and how far behind the
/// hip it may still be at toe-off (the foot lands further ahead only when a stance is longer
/// than that).
pub const TOUCHDOWN_AHEAD: f32 = 0.02;
pub const MAX_BEHIND: f32 = 0.68;
/// Earliest share of the swing at which the foot is furthest ahead of the hip (about 0.8 in the
/// recorded jog).
pub const SWING_ARRIVE: f32 = 0.8;
/// Fastest the planned landing spot of a swinging foot may move over the ground (m/s).
pub const LAND_SHIFT_SPEED: f32 = 4.0;
/// Late in swing the leg reaches out to this share of its length, with the foot this high.
pub const SWING_REACH: f32 = 1.0;
pub const REACH_HEIGHT: f32 = 0.025;
/// How far the swinging foot clears the floor as it comes through under the body (m).
pub const BRUSH_HEIGHT: f32 = 0.025;
/// How much higher the visible pelvis rides than the simulated one while running (m).
pub const RUN_LIFT: f32 = 0.09;

/// Rise and fall of the hips over each step while running at `v` m/s: about 9 cm in a jog (the
/// recorded jog bobs 9 cm at 1.6 m/s), flattening to 3.5 cm at a sprint (the recorded sprint,
/// LAFAN1 sprint1, bobs about 3 cm at 5.6 m/s).
pub fn bob_amplitude(v: f32) -> f32 {
    (0.09 - 0.0135 * (v - 1.8).max(0.0)).clamp(0.035, 0.09)
}

/// Shape of the hips' bob over a step, from -1 (lowest) to 1 (highest), at gait cycle phase
/// `cycle_phase` with stance share `duty` (each foot lands at phase 0 or 0.5): lowest a third of
/// the way into each stance, highest at toe-off, falling through the flight.
pub fn bob_shape(cycle_phase: f32, duty: f32) -> f32 {
    let u = (2.0 * cycle_phase).rem_euclid(1.0);
    let d = (2.0 * duty).clamp(0.2, 0.95);
    let low = 0.32 * d;
    let rise = d - low;
    if u >= low && u <= d {
        -(std::f32::consts::PI * (u - low) / rise).cos()
    } else {
        let t = (u - d).rem_euclid(1.0);
        (std::f32::consts::PI * t / (1.0 - rise)).cos()
    }
}

/// Ground contact time (s) of a runner at `v` m/s: about 0.32 s at 1.4 m/s, which with the
/// cadence leaves the short hop of the recorded jog (both feet off the ground for about 80 ms),
/// 0.30 s at 2.2 m/s, 0.20 s at 3.7 m/s and 0.15 s at a sprint (the recorded sprint spends
/// about 0.2 s on the ground and 70 ms in the air per step at 5.6 m/s, counted in 33 ms frames).
pub fn jog_contact_time(v: f32) -> f32 {
    // Faster runners spend less time on the ground: about 0.17 s at 3.7 m/s and 0.11 s at a
    // sprint, which keeps the stance short enough to stay under and behind the hips.
    if v < 2.5 {
        0.36 - 0.028 * v
    } else if v < 3.74 {
        0.29 - 0.073 * (v - 2.5)
    } else {
        (0.20 - 0.024 * (v - 3.74)).max(0.14)
    }
}

/// Stance share of a gait cycle at running speed `v` (m/s): contact time over the cycle time
/// (0.40 at 1.5 m/s, 0.26 at 3.9 m/s and 0.25 at 6.4 m/s).
pub fn duty_factor(v: f32) -> f32 {
    let cycle_hz = 1.26 + 0.10 * ((v - 1.55) / 2.35).clamp(0.0, 1.0) + 0.17 * (v - 3.9).max(0.0);
    (jog_contact_time(v) * cycle_hz).clamp(0.18, 0.55)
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
    /// Hand edits to add at the current speed (`crate::motion_edits`), set before every update.
    pub edit: RunEdit,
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
            edit: RunEdit::default(),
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

    /// Where the visible run is in its gait cycle, while the planner drives the legs.
    pub fn run_moment(&self) -> Option<RunMoment> {
        self.moment.filter(|m| m.weight > 0.0)
    }

    /// Advances the plan by `dt` and solves both legs.
    pub fn update(&mut self, dt: f32, body: BodyInput, legs: [LegInput; 2]) -> [LegSolve; 2] {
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
        let edit = self.edit;
        let duty = (duty_factor(speed) + edit.number(Number::ContactTime) * rate).clamp(0.12, 0.65);
        self.moment = Some(RunMoment {
            phase: body.cycle_phase,
            duty,
            weight: w,
            forward: body.forward.into(),
            ground_y: body.ground_y,
        });
        let stance_time = duty / rate;
        // A runner leans from the ankles: the foot lands only a little ahead of the hip and
        // most of the stance is behind it, so the line from the planted foot to the hip leans
        // forward with the trunk. Only when the stance is longer than the leg can reach behind
        // (a sprint) does the foot land further ahead.
        let leg_len = legs[0].thigh_len + legs[0].shin_len;
        let stance_len = speed * stance_time;
        let touch = TOUCHDOWN_AHEAD - 0.025 * (speed - 2.5).clamp(0.0, 3.5);
        // A sprinter's push-off reaches further behind (the stance is long at speed).
        let behind = MAX_BEHIND + 0.06 * smoothstep((speed - 3.74) / 2.1);
        let ahead = (touch * leg_len).max(stance_len - behind * leg_len)
            + 0.01 * edit.number(Number::LandingAhead);
        let half_stance = if speed > 1e-3 { scale(v, ahead / speed) } else { [0.0; 3] };
        let swing_time = (1.0 - duty) / rate;

        let mut planned = [[0.0_f32; 3]; 2];
        let mut planted_now = [false; 2];
        for k in 0..2 {
            let leg = &legs[k];
            // Feet further apart or closer together than the hips, half on each side.
            let out = if k == 0 { -0.005 } else { 0.005 } * edit.number(Number::StepWidth);
            let hip_ground = add([leg.hip[0], body.ground_y, leg.hip[2]], [-body.forward[2] * out, 0.0, body.forward[0] * out]);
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
                f.liftoff = [leg.ankle[0], body.ground_y, leg.ankle[2]];
            }
            let in_stance = p < duty;
            if in_stance {
                if !f.planted {
                    f.planted = true;
                    f.plant = match f.last_swing.take() {
                        Some(p) => [p[0], body.ground_y, p[2]],
                        None => add(hip_ground, half_stance),
                    };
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
                    f.liftoff = match self.solves[k] {
                        Some(sv) if sv.planted => sv.ankle,
                        _ => f.plant,
                    };
                    f.land = None;
                }
                let s = ((p - duty) / (1.0 - duty)).clamp(0.0, 1.0);
                let time_to_land = (1.0 - p) / rate;
                // As in the recorded jog, the foot comes through low, reaches furthest ahead of
                // the hip on a nearly straight leg about four fifths of the way through the swing
                // (while the hips are high after the other foot's push), then pulls back a little
                // over the ground and lands close under the hip as the body comes over it.
                let low = body.ground_y + REACH_HEIGHT;
                let straight = SWING_REACH * leg_len;
                // How far ahead a straight leg reaches with the foot low, given where the hips
                // will be in their bob at that moment of the swing.
                let base = self.base_y.unwrap_or(leg.hip[1]) + RUN_LIFT - self.residual_drop;
                let straight_reach_at = |arrive: f32| {
                    let p_reach = duty + arrive * (1.0 - duty);
                    let phase = (p_reach - 0.5 * k as f32).rem_euclid(1.0);
                    let hip_then = base + 0.5 * bob_amplitude(speed) * bob_shape(phase, duty);
                    let rise = (hip_then - low).clamp(0.0, straight);
                    (straight * straight - rise * rise).max(0.0).sqrt()
                };
                let arrive_for = |reach: f32| {
                    (1.0 - (reach - ahead).max(0.0) / (speed * swing_time).max(1e-3)).clamp(SWING_ARRIVE, 0.95)
                };
                let straight_reach = straight_reach_at(arrive_for(straight_reach_at(SWING_ARRIVE)));
                // It reaches its furthest point no earlier than four fifths of the way through
                // the swing, and late enough that the landing spot is within a straight leg's
                // reach by then (in a sprint the body covers a lot of ground in that time), so
                // the foot never has to be held up high out in front.
                let arrive = arrive_for(straight_reach);
                let reach = straight_reach;
                let mut land = add(add(hip_ground, scale(v, time_to_land)), half_stance);
                land[1] = low;
                if let Some(prev) = f.land {
                    let d = sub(land, prev);
                    let n = len(d);
                    let most = LAND_SHIFT_SPEED * dt;
                    if n > most {
                        land = add(prev, scale(d, most / n));
                    }
                }
                f.land = Some(land);
                // Where the foot is furthest forward: `reach` ahead of where the hip will be then,
                // which is never behind the landing spot.
                let t_reach = (time_to_land - (1.0 - arrive) * swing_time).max(0.0);
                let fwd_h = norm([v[0], 0.0, v[2]]);
                let fwd_h = if speed > 0.3 { fwd_h } else { body.forward };
                let mut reach_pt = add(add(hip_ground, scale(v, t_reach)), scale(fwd_h, reach));
                if dot(sub(reach_pt, land), fwd_h) < 0.0 {
                    reach_pt = land;
                }
                reach_pt[1] = low;
                // The heel kicks up behind early in the swing (highest about a quarter of the way
                // through, still behind the hip); the foot then comes through low, just clear of
                // the floor, as if brushing it (in the recorded jog the toe passes under the hip
                // about 1 cm up), and reaches forward low to land.
                let kick = (0.10 + 0.015 * speed).min(0.18);
                let kick_h = if s < 0.5 { kick * (2.0 * std::f32::consts::PI * s).sin().max(0.0).powf(1.5) } else { 0.0 };
                let brush = BRUSH_HEIGHT * smoothstep(s / 0.15) * (1.0 - smoothstep((s - 0.85) / 0.15));
                let mut pos;
                if s < arrive {
                    // Smootherstep: the foot leaves the floor with no horizontal speed.
                    let h = s / arrive;
                    // In a fast run the foot comes away from the floor already moving forward, so
                    // it isn't left far behind the body (where the leg could only reach it by
                    // lifting it high).
                    let slow = h * h * h * (h * (h * 6.0 - 15.0) + 10.0);
                    let quick = h;
                    let e = slow + (quick - slow) * smoothstep((speed - 2.5) / 3.0);
                    pos = lerp(f.liftoff, reach_pt, e);
                } else {
                    let u = smoothstep((s - arrive) / (1.0 - arrive));
                    pos = lerp(reach_pt, land, u);
                }
                pos[1] = body.ground_y + brush + kick_h;
                // The heel, already up at toe-off, carries on up into the kick.
                let lift0 = (f.liftoff[1] - body.ground_y).max(0.0);
                pos[1] = pos[1].max(body.ground_y + lift0 * (1.0 - smoothstep(s / 0.35)));
                f.last_swing = Some(pos);
                planned[k] = pos;
            }
        }

        // The visible hips ride a runner's bob over a slowly followed height of the simulated
        // hips, timed to the visible feet as in the recorded jog: lowest a third of the way into
        // each stance (as the knee takes the weight), rising through the push to their highest
        // at toe-off, and falling through the flight to the next landing.
        let hip_phys = 0.5 * (legs[0].hip[1] + legs[1].hip[1]);
        let base = match self.base_y {
            Some(b) if w > 0.0 => b + (hip_phys - b) * (1.0 - (-dt / 1.0).exp()),
            _ => hip_phys,
        };
        self.base_y = Some(base);
        let bob = if w > 0.0 {
            let target = base + RUN_LIFT + 0.5 * bob_amplitude(speed) * bob_shape(body.cycle_phase, duty)
                + 0.01 * edit.at(Channel::HipHeight, body.cycle_phase);
            (hip_phys - target) * w
        } else {
            0.0
        };
        // Lower the visible pelvis further only if a planted leg still can't reach its foot.
        // (A swinging foot just tucks up short of its arc; behind the hip, the heel lifts and
        // the ankle rolls up and forward over the ball of the foot, which adds reach.)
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
        let omega = if need > self.residual_drop { 40.0 } else { 3.0 };
        let acc = omega * omega * (need - self.residual_drop) - 2.0 * omega * self.residual_drop_vel;
        self.residual_drop_vel += acc * dt;
        self.residual_drop = (self.residual_drop + self.residual_drop_vel * dt).max(0.0);
        // (While running the visible pelvis rides RUN_LIFT higher than the supported body, which
        // holds itself a little low, so the legs can be nearly straight at touchdown and reach.)
        self.drop = (bob + self.residual_drop).min(self.max_drop + 0.02);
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
                let behind = dot(sub(planned[k], hip), body.forward) < 0.0;
                let steps = if behind { 14 } else { 0 };
                for i in 0..=steps {
                    let th = i as f32 * 0.087; // up to ~70 degrees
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
    fn duty_factor_matches_runner_data() {
        assert!((duty_factor(1.5) - 0.40).abs() < 0.01);
        assert!((duty_factor(3.9) - 0.26).abs() < 0.01);
        assert!((duty_factor(6.4) - 0.25).abs() < 0.01);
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
