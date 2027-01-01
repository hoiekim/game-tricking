//! The push-off (jump) as a ground reaction instead of a preset velocity.
//!
//! A push runs through three phases:
//!
//! 1. **Gather**: the subconscious coils the legs. Nothing leaves the ground yet.
//! 2. **Extend**: the legs straighten. Only while a foot really touches a surface does the ground
//!    push back, along the line from the supporting feet through the center of mass.
//! 3. **Free flight**: no outside force but gravity, so whole-body angular momentum is constant.
//!
//! The push gives no spin of its own. Its line of force passes off the center of mass only while a
//! limb is still being thrown (the torso is bending, a leg is kicking), and never by more than a
//! foot's length, because the pressure point can't leave the foot. A finished bend gives nothing.
//!
//! Pressing push with no foot on the ground makes the same leg and arm motion in the air. There is
//! nothing to push against, so the body shakes and its path doesn't change.

use rapier3d::prelude::*;

use crate::butterfly_form as butterfly;
use crate::flip_form::{Flip, SECOND_FOOT};
use crate::move_edits::Move;
use crate::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry};
use crate::corkscrew_form as corkscrew;

/// Stepping off an edge: how far ahead the next step would come down (s), how much lower the ground
/// there has to be (m), and the most that the last push may change the speed over ground (m/s).
const NEXT_STEP: f32 = 0.2;
const EDGE_DROP: f32 = 0.35;
const EDGE_PUSH: f32 = 0.35;
/// The same for the first step out of a safety roll.
const ROLL_OUT_PUSH: f32 = 0.7;

/// A foot closer than this to the surface under it can push (m).
pub const FOOT_CONTACT_HEIGHT: f32 = 0.06;
/// While the leg extends, the foot stays planted up to this clearance (m).
const FOOT_RELEASE_HEIGHT: f32 = 0.11;
/// A foot farther than this from under the hips can't carry the body (m).
const FOOT_REACH: f32 = 0.55;
/// Center-of-mass takeoff speed of a fully coiled, upright, two-footed push (m/s).
const FULL_PUSH_SPEED: f32 = 5.9;
/// Share of the takeoff speed one leg can give.
const ONE_LEG_SHARE: f32 = 0.72;
/// Same with the other leg swinging up at the same time, as in a running or kicking takeoff.
const SWING_LEG_SHARE: f32 = 0.94;
/// Farthest the push line can pass from the center of mass (m): the ankle to the ball of the foot.
const MAX_LEVER: f32 = 0.138;
/// The same with a leg swinging up, which brings momentum of its own.
const KICK_LEVER: f32 = 0.165;
/// Same for turning about the vertical, from the friction couple between two planted feet (m).
const MAX_TURN_LEVER: f32 = 0.06;
/// Leg extension of a full coil (m).
const FULL_STROKE: f32 = 0.25;
/// Joint angles where a full bend, arch and side lean end (radians).
const BEND_ANGLE: f32 = 0.95;
const ARCH_ANGLE: f32 = 0.45;
const LEAN_ANGLE: f32 = 0.45;
/// Sine of the body tilt a full head turn asks for in a flip, and how fast arms can tilt it (rad/s).
pub(crate) const TWIST_TILT: f32 = 0.42;
/// A head turned all the way asks for 1 of that. A Cart-Full, which has to come round by the floor, may ask for more.
const MOST_TILT: f32 = 1.25;
const TILT_RATE: f32 = 1.3;
/// Rotational inertia of the stretched-out body about a flip axis (kg m^2).
const OPEN_INERTIA: f32 = 10.6;
/// How long a bend or kick has to be held before it counts as finished at the press (s).
const THROW_FRESH: f32 = 0.16;
/// How far from the feet's middle the center of mass can be and still sit over the soles (m).
const SOLE_REACH: f32 = 0.10;
/// Forward lean (sine) of the torso in an ordinary squat.
const SQUAT_LEAN: f32 = 0.22;
/// Steepest sideways angle of the push (radians): beyond it the feet would slip.
const MAX_PUSH_TILT: f32 = 0.5;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PushPhase {
    #[default]
    Idle,
    Gather,
    Extend,
    /// Push pressed with nothing under the feet.
    AirAttempt,
}

/// Limb motions pressed together with the push. They are held back during the coil and thrown
/// while the legs extend, like an athlete's set.
#[derive(Debug, Clone, Copy, Default)]
struct Throw {
    pitch: f32,
    roll: f32,
    turn: f32,
    kick_left: bool,
    kick_right: bool,
    arms: f32,
}

impl Throw {
    /// The chest dips and swings round with the turn of the head.
    fn is_butterfly(&self) -> bool {
        self.pitch > 0.0 && self.turn != 0.0 && !self.kick_left && !self.kick_right && self.pitch >= self.roll.abs()
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct PushOff {
    pub phase: PushPhase,
    /// Time in the current phase (s).
    pub time: f32,
    gather_time: f32,
    /// Depth of this coil: a runner takes off from a shallower one than a stander.
    depth: f32,
    extend_time: f32,
    unsupported: f32,
    throw: Throw,
    throw_left: f32,
    /// How long each limb input has been held: pitch, roll, turn, left kick, right kick.
    held: [f32; 5],
    /// Center-of-mass velocity the push is working toward.
    pub(crate) target_vel: [f32; 3],
    /// Set at toe-off, cleared at touchdown. While set, nothing on the ground can act on the body.
    pub launched: bool,
    launch_age: f32,
    /// Whole-body angular momentum held constant in free flight.
    pub(crate) flight_l: Option<[f32; 3]>,
    /// How much of a run the push starts from `[0, 1]`.
    pub(crate) running: f32,
    /// This is the last step before a vault.
    vaulting: bool,
    /// The body has seen the floor coming and opens out of a tuck to meet it with the feet.
    pub(crate) opening: bool,
    /// How long it has been opening (s).
    reaching_for: f32,
    /// This side flip came out of a cartwheel: the body folds by itself and stays so until the floor comes into sight.
    folded: bool,
    /// Running side-flip roll direction (+1 = over right shoulder, -1 = over left, 0 = none).
    pub(crate) side_flip_dir: f32,
    /// Target 90-degree quarter-turned facing yaw for the running side-flip punch/block.
    pub(crate) side_flip_yaw: Option<f32>,
}

/// What the feet stand on right now.
#[derive(Debug, Clone, Copy)]
pub struct FootSupport {
    /// `[left, right]` foot touches a surface.
    pub touching: [bool; 2],
    /// Height of each foot above the surface under it (m).
    pub clearance: [f32; 2],
    pub feet: [[f32; 3]; 2],
}

impl FootSupport {
    pub fn count(&self) -> usize {
        self.touching.iter().filter(|t| **t).count()
    }

    /// Middle of the supporting feet, or of both feet when neither touches.
    pub fn center(&self) -> Vector<Real> {
        let pt = |i: usize| vector![self.feet[i][0], self.feet[i][1], self.feet[i][2]];
        match self.touching {
            [true, false] => pt(0),
            [false, true] => pt(1),
            _ => (pt(0) + pt(1)) * 0.5,
        }
    }
}

impl PushOff {
    pub fn is_pushing(&self) -> bool {
        matches!(self.phase, PushPhase::Gather | PushPhase::Extend)
    }

    /// In the air in a side flip off a run. What happens there is up to the keys and to the turn it left the floor with.
    pub(crate) fn side_flip_by_keys(&self) -> bool {
        self.launched && self.side_flip_dir != 0.0 && !self.folded
    }

    /// In the air in a plain front or back flip. The same goes for that.
    pub(crate) fn flip_by_keys(&self) -> bool {
        self.launched && self.sets_a_flip().is_some()
    }

    /// In the air in a corkscrew. And for that.
    pub(crate) fn corkscrew_by_keys(&self) -> bool {
        self.launched && self.is_corkscrew()
    }

    /// In the air in a butterfly twist. And for that.
    pub(crate) fn butterfly_by_keys(&self) -> bool {
        self.launched && self.is_butterfly()
    }

    /// Which way the head was thrown round with the push: -1 left, 1 right, 0 straight ahead.
    pub(crate) fn throws_the_head(&self) -> f32 {
        self.throw.turn
    }

    /// In the air in a side flip that another move has thrown, over the right shoulder (+1) or the left (-1).
    pub(crate) fn launch_side_flip(&mut self, dir: f32) {
        let throw = Throw { roll: dir, ..Default::default() };
        *self = Self { launched: true, folded: true, side_flip_dir: dir, throw, held: self.held, ..Default::default() };
    }

    /// The last step of a run-up, which takes `coil` (s) to load, this deep.
    pub(crate) fn begin_vault(&mut self, coil: f32, depth: f32) {
        *self = Self { phase: PushPhase::Gather, gather_time: coil, depth, vaulting: true, held: self.held, ..Default::default() };
    }

    pub(crate) fn extend_time_left(&self) -> f32 {
        (self.extend_time - self.time).max(0.0)
    }

    /// A leg swings up with this push, which makes the jump a corkscrew.
    pub(crate) fn is_corkscrew(&self) -> bool {
        !self.vaulting && (self.throw.kick_left || self.throw.kick_right)
    }

    /// The chest dips and swings round with this push, off one leg.
    pub(crate) fn is_butterfly(&self) -> bool {
        !self.vaulting && self.throw.is_butterfly()
    }

    pub fn butterfly_turns_right(&self) -> bool {
        self.throw.turn > 0.0
    }

    /// It is the left leg.
    pub fn turns_right(&self) -> bool {
        self.throw.kick_left
    }

    /// Coil intensity `[0, 1]` for the subconscious pose.
    pub fn coil(&self) -> f32 {
        match self.phase {
            PushPhase::Gather => {
                let u = (self.time / (self.gather_time * 0.75).max(1e-3)).clamp(0.0, 1.0);
                u * u * (3.0 - 2.0 * u) * self.depth
            }
            // A quick knee bend before kicking against nothing.
            PushPhase::AirAttempt if self.time < 0.10 => 0.8 * (self.time / 0.06).min(1.0),
            _ => 0.0,
        }
    }

    /// Leg and arm extension intensity `[0, 1]` for the subconscious pose.
    pub fn extension(&self) -> f32 {
        match self.phase {
            PushPhase::Extend => 1.0,
            PushPhase::AirAttempt if self.time >= 0.10 => {
                (1.0 - (self.time - 0.20) / 0.12).clamp(0.0, 1.0)
            }
            PushPhase::Idle if self.launched => (1.0 - self.launch_age / 0.10).clamp(0.0, 1.0),
            _ => 0.0,
        }
    }

    /// How much of the coil is done `[0, 1]`.
    pub(crate) fn gathered(&self) -> f32 {
        (self.time / self.gather_time.max(1e-3)).clamp(0.0, 1.0)
    }

    /// The plain flip, forward or backward, that this push is for.
    pub(crate) fn sets_a_flip(&self) -> Option<Flip> {
        let t = &self.throw;
        let plain =
            !self.vaulting && !t.kick_left && !t.kick_right && t.turn == 0.0 && t.roll.abs() <= t.pitch.abs();
        match t.pitch {
            p if plain && p < 0.0 => Some(Flip::Back),
            p if plain && p > 0.0 => Some(Flip::Front),
            _ => None,
        }
    }

    /// `[left, right]` leg waiting to be kicked once the coil is done.
    pub fn kick_windup(&self) -> [bool; 2] {
        let waiting = self.phase == PushPhase::Gather;
        [waiting && self.throw.kick_left, waiting && self.throw.kick_right]
    }

    /// True while a running side-flip's 90-degree quarter-turn block & asymmetric set are active.
    pub fn is_side_flip(&self) -> bool {
        self.side_flip_dir != 0.0 && (self.is_pushing() || self.throw_left > 0.0)
    }

    /// How far into the coil a side flip is `[0, 1]`, for its pose.
    pub(crate) fn coil_share(&self) -> f32 {
        crate::get_up::smootherstep(self.time / (self.gather_time * 0.8).max(1e-3))
    }

    /// Since toe-off (s).
    pub(crate) fn launch_age(&self) -> f32 {
        self.launch_age
    }

    pub(crate) fn reaching(&self) -> bool {
        self.opening
    }

    /// How long the legs have been reaching for the floor (s).
    pub(crate) fn reaching_for(&self) -> f32 {
        self.reaching_for
    }

    pub(crate) fn folded_up(&self) -> bool {
        self.folded
    }

    /// Asymmetric side-flip arm set: `(dir, phase)` where `dir` is `+1` (over right shoulder) or
    /// `-1` (over left), `phase < 0` during the quarter-turn block load, and `phase > 0` during
    /// the explosive leading-arm-down / trailing-arm-up-and-over throw.
    pub fn side_flip_set(&self) -> (f32, f32) {
        if self.side_flip_dir == 0.0 {
            return (0.0, 0.0);
        }
        match self.phase {
            PushPhase::Gather => (self.side_flip_dir, -self.coil()),
            PushPhase::Extend => (self.side_flip_dir, 1.0),
            PushPhase::Idle if self.throw_left > 0.0 => {
                (self.side_flip_dir, (self.throw_left / 0.18).clamp(0.0, 1.0))
            }
            _ => (0.0, 0.0),
        }
    }

    /// Which jump the keys pressed with this push make.
    pub fn pressed_for(&self, running: bool) -> Move {
        if self.vaulting {
            return Move::SpeedVault;
        }
        let t = &self.throw;
        if t.kick_left || t.kick_right {
            Move::Corkscrew
        } else if t.roll.abs() > t.pitch.abs() {
            Move::SideFlip
        } else if t.pitch < 0.0 {
            Move::BackFlip
        } else if t.pitch > 0.0 {
            if t.turn != 0.0 { Move::ButterflyTwist } else { Move::FrontFlip }
        } else if running {
            Move::JumpRunning
        } else {
            Move::JumpStanding
        }
    }

    fn track_holds(&mut self, dt: f32, input: &LimbInput) {
        let on = [
            input.torso_pitch.abs() > 0.2,
            input.torso_roll.abs() > 0.2,
            input.head_turn.abs() > 0.2,
            input.kick_left,
            input.kick_right,
        ];
        for (h, on) in self.held.iter_mut().zip(on) {
            *h = if on { *h + dt } else { 0.0 };
        }
    }

    /// Whether an input began close enough to the press to be thrown with the push.
    fn is_fresh(&self, i: usize) -> bool {
        self.held[i] > 0.0 && self.held[i] <= THROW_FRESH + self.time
    }

    fn collect_throw(&mut self, input: &LimbInput) {
        if self.is_fresh(0) {
            self.throw.pitch = input.torso_pitch;
        }
        if self.is_fresh(1) {
            self.throw.roll = input.torso_roll;
        }
        if self.is_fresh(2) {
            self.throw.turn = input.head_turn;
        }
        self.throw.kick_left |= self.is_fresh(3);
        self.throw.kick_right |= self.is_fresh(4);
        self.throw.arms = self.throw.arms.max(input.arm_raise);
    }

    /// The input the body follows this step: during the coil the limbs to be thrown wait, and
    /// during the extension they go even if the key was only tapped.
    pub fn shape_input(&self, mut input: LimbInput) -> LimbInput {
        if self.opening {
            input.arm_tuck = false;
        } else if self.launched && self.folded {
            // Out of a cartwheel a side flip stays folded until it sees the floor.
            input.arm_tuck = true;
            input.torso_roll = self.side_flip_dir;
        }
        let t = &self.throw;
        match self.phase {
            PushPhase::Gather => {
                if t.pitch != 0.0 {
                    input.torso_pitch = 0.0;
                }
                if t.roll != 0.0 {
                    input.torso_roll = 0.0;
                }
                if t.turn != 0.0 {
                    input.head_turn = 0.0;
                }
                input.kick_left &= !t.kick_left;
                input.kick_right &= !t.kick_right;
                input.arm_raise = input.arm_raise.min(0.0);
                input.arm_tuck = false;
            }
            _ if self.phase == PushPhase::Extend || self.throw_left > 0.0 => {
                if t.pitch != 0.0 {
                    input.torso_pitch = t.pitch;
                }
                if t.roll != 0.0 {
                    input.torso_roll = t.roll;
                }
                if t.turn != 0.0 {
                    input.head_turn = t.turn;
                }
                input.kick_left |= t.kick_left;
                input.kick_right |= t.kick_right;
                input.arm_raise = input.arm_raise.max(t.arms);
                // Off the floor, a plain flip folds at once. Other tricks finish their throw first.
                input.arm_tuck &= self.phase != PushPhase::Extend && (self.flip_by_keys() || self.side_flip_by_keys() || self.corkscrew_by_keys() || self.butterfly_by_keys());
            }
            _ => {}
        }
        input
    }
}

impl ParkourWorld {
    pub fn foot_support(&self) -> FootSupport {
        let contacts = self.foot_floor_contacts();
        let pelvis = self.distal_point(BodyPart::Pelvis, Vector::zeros());
        let mut s = FootSupport {
            touching: [false; 2],
            clearance: [0.0; 2],
            feet: [[0.0; 3]; 2],
        };
        for (i, part) in [BodyPart::LeftShin, BodyPart::RightShin].into_iter().enumerate() {
            let p = self.distal_point(part, vector![0.0, -0.24, 0.0]);
            let gy = self.sample_surface_y(p.x, p.y + 0.35, p.z, 6.0);
            s.feet[i] = [p.x, p.y, p.z];
            s.clearance[i] = p.y - gy;
            // A shin that touches with its side (kneeling, lying) is not a foot to push with.
            // Neither is one stretched out far from under the hips.
            let under_hips = (p - pelvis).xz().norm() < FOOT_REACH;
            s.touching[i] = under_hips
                && (s.clearance[i] <= FOOT_CONTACT_HEIGHT
                    || (contacts[i] && s.clearance[i] <= FOOT_RELEASE_HEIGHT));
        }
        s
    }

    /// True when any body part touches the environment.
    fn touches_anything(&self) -> bool {
        self.rig
            .colliders
            .iter()
            .any(|&ch| self.narrow_phase.contact_pairs_with(ch).any(|p| p.has_any_active_contact))
    }

    /// Advances the push state machine. `allowed` is false while another move owns the body, and
    /// `at_wall` while a push in the air would kick off a wall instead.
    pub(crate) fn update_push_off(
        &mut self,
        dt: f32,
        input: &LimbInput,
        telem: &PhysicsTelemetry,
        allowed: bool,
        at_wall: bool,
    ) {
        let pressed = input.push_off && !self.prev_push_off;
        self.push.time += dt;
        self.push.launch_age += dt;
        self.push.throw_left = (self.push.throw_left - dt).max(0.0);
        self.push.track_holds(dt, input);
        self.push.folded &= self.push.launched;
        self.push.reaching_for = if self.push.opening { self.push.reaching_for + dt } else { 0.0 };
        let support = self.foot_support();

        // Touchdown: the ground can act again once the body falls and a foot arrives.
        if self.push.launched && !self.vault.is_airborne() {
            let falling = telem.pelvis_vel[1] < 0.5 && self.push.launch_age > 0.06;
            if (falling && support.clearance.iter().any(|c| *c < 0.20))
                || (self.push.launch_age > 0.12 && self.touches_anything())
            {
                self.push.launched = false;
            }
        }

        match self.push.phase {
            PushPhase::Idle => {
                if !pressed || !allowed || at_wall {
                    return;
                }
                self.push.time = 0.0;
                // Between two running steps both feet can be a hand's width up. The coil brings one
                // down, so that is still a push from the ground. Falling past the same height isn't.
                let mid_stride = telem.feet_grounded && telem.pelvis_vel[1] > -1.2;
                if (support.count() == 0 && !mid_stride) || self.push.launched {
                    self.push.phase = PushPhase::AirAttempt;
                    self.push.throw = Throw::default();
                    return;
                }
                self.push.phase = PushPhase::Gather;
                self.push.vaulting = false;
                self.push.unsupported = 0.0;
                self.push.throw = Throw::default();
                self.push.side_flip_dir = 0.0;
                self.push.side_flip_yaw = None;
                // A leg swung or arms raised a moment ago swing back with the coil and go again.
                if self.momentum.kick_energy > 0.28 && !input.kick_left && !input.kick_right {
                    self.push.throw.kick_right = self.momentum.kick_swing > 0.0;
                    self.push.throw.kick_left = !self.push.throw.kick_right;
                    if self.momentum.arch_energy > 0.28 && input.torso_pitch.abs() < 0.2 {
                        self.push.throw.pitch = -1.0;
                    }
                }
                if self.momentum.arm_lift_energy > 0.28 {
                    self.push.throw.arms = 1.0;
                }
                // Already crouched legs need less time to load; a run loads in one step.
                let coiled = self.leg_coil(telem);
                let running = ((telem.speed_horiz - 0.5) / 2.5).clamp(0.0, 1.0);
                self.push.gather_time = 0.16 + 0.18 * (1.0 - coiled) * (1.0 - running);
                // A single leg can't sink as deep under the whole body either.
                let one_foot = support.count() == 1 && running < 0.5;
                self.push.depth = if one_foot { 0.75 } else { 1.0 - 0.40 * running };
                self.push.running = running;
                self.push.collect_throw(input);
            }
            PushPhase::Gather => {
                if !self.push.vaulting {
                    self.push.collect_throw(input);
                }
                // Real running side flip: quarter-turn 90 deg perpendicular to run-up direction
                // during the block so the leading shoulder faces the direction of travel and the
                // chest opens sideways. Standing lateral roll stays unchanged.
                if self.push.side_flip_dir == 0.0
                    && !self.push.vaulting
                    && self.push.throw.roll.abs() > self.push.throw.pitch.abs().max(0.2)
                    && !self.push.throw.kick_left
                    && !self.push.throw.kick_right
                    && telem.speed_horiz > 1.35
                {
                    let dir = self.push.throw.roll.signum();
                    let travel_yaw = (-telem.pelvis_vel[0]).atan2(-telem.pelvis_vel[2]);
                    let mut target = travel_yaw + std::f32::consts::FRAC_PI_2 * dir;
                    while target > std::f32::consts::PI {
                        target -= std::f32::consts::TAU;
                    }
                    while target < -std::f32::consts::PI {
                        target += std::f32::consts::TAU;
                    }
                    self.push.side_flip_dir = dir;
                    self.push.side_flip_yaw = Some(target);
                    self.push.depth = self.push.depth.max(0.84);
                    self.push.gather_time = self.push.gather_time.max(0.19);
                }
                let mut block_yaw_ready = true;
                if let Some(target_yaw) = self.push.side_flip_yaw {
                    let mut delta = target_yaw - self.facing_yaw;
                    while delta > std::f32::consts::PI {
                        delta -= std::f32::consts::TAU;
                    }
                    while delta < -std::f32::consts::PI {
                        delta += std::f32::consts::TAU;
                    }
                    let step = delta.clamp(-12.0 * dt, 12.0 * dt);
                    self.facing_yaw += step;
                    while self.facing_yaw > std::f32::consts::PI {
                        self.facing_yaw -= std::f32::consts::TAU;
                    }
                    while self.facing_yaw < -std::f32::consts::PI {
                        self.facing_yaw += std::f32::consts::TAU;
                    }
                    block_yaw_ready = delta.abs() < 0.35;
                }
                // A runner's feet are off the ground between steps. That is still a run-up; a drop
                // with no floor in reach isn't.
                let floor_in_reach = support.clearance.iter().any(|c| *c < 0.35);
                self.push.unsupported =
                    if floor_in_reach { 0.0 } else { self.push.unsupported + dt };
                if self.push.unsupported > 0.10 || self.push.time > 0.8 || !allowed {
                    // The ground went away (a ledge, a knockdown): there is no jump to finish.
                    self.push.phase = PushPhase::Idle;
                    self.push.time = 0.0;
                    self.push.side_flip_dir = 0.0;
                    self.push.side_flip_yaw = None;
                    return;
                }
                if let Some(crouch) = self.flip_crouch() {
                    self.push.gather_time = self.push.gather_time.max(crouch);
                }
                let gather_time = self.planned_gather();
                if self.push.time >= gather_time
                    && (block_yaw_ready || self.push.time >= gather_time + 0.06)
                    && support.count() > 0
                    && (!self.push.is_corkscrew() || support.touching[usize::from(self.push.turns_right())])
                    && (!self.push.is_butterfly() || support.touching[usize::from(self.push.butterfly_turns_right())])
                    && telem.pelvis_vel[1] > -0.6
                    && (self.push.sets_a_flip().is_none() || support.count() == 2 || self.push.time > gather_time + SECOND_FOOT)
                    && (!self.push.vaulting || self.last_foot_stands(&support) || self.push.time > gather_time + 0.12)
                {
                    self.begin_extension(telem, &support);
                }
            }
            PushPhase::Extend => {}
            PushPhase::AirAttempt => {
                if self.push.time > 0.34 {
                    self.push.phase = PushPhase::Idle;
                }
            }
        }
    }

    /// How long the coil under way takes (s).
    pub(crate) fn planned_gather(&self) -> f32 {
        let wind_up = if self.push.is_corkscrew() {
            corkscrew::WIND_UP
        } else if self.push.is_butterfly() {
            butterfly::WIND_UP
        } else {
            0.0
        };
        (self.push.gather_time.max(wind_up) + self.wind_up_change()).max(if self.push.vaulting { 0.03 } else { 0.08 })
    }

    /// How far the legs are already bent under the pelvis, `[0, 1]`.
    fn leg_coil(&self, telem: &PhysicsTelemetry) -> f32 {
        ((0.935 - telem.height_above_ground) / FULL_STROKE).clamp(0.0, 1.0)
    }

    /// Reads the posture at the end of the coil and sets how hard and where the legs push.
    fn begin_extension(&mut self, telem: &PhysicsTelemetry, support: &FootSupport) {
        let (com, com_vel) = self.compute_com_state();
        let torso_rot = self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation;
        let torso_up = torso_rot * Vector::y();
        let spine = self.measure_joint_angles().spine;

        // Legs: how much stroke is loaded, and on how many feet. Speed goes with the square root
        // of the work the legs can do.
        let running = ((telem.speed_horiz - 0.5) / 2.5).clamp(0.0, 1.0);
        let kicked = self.push.is_corkscrew();
        let stroke = self.leg_coil(telem).max(0.12 + 0.38 * running);
        let stroke = if kicked { corkscrew::stroke(stroke, telem.speed_horiz) } else { stroke };
        // On one leg, the free leg still helps if it is being swung up with the push.
        let legs = match support.count() {
            2 => 1.0,
            // (A side flip always goes off one leg, with the other one swinging up behind.)
            _ if kicked || running > 0.5 || self.push.side_flip_dir != 0.0 => SWING_LEG_SHARE,
            _ => ONE_LEG_SHARE,
        };
        // Torso: an upright trunk swings up with the push. One already folded can't, and it tips
        // the hips so the legs push from a worse angle.
        // (Into a flip it leans forward on purpose, and comes up with the arms while the legs push.)
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let swings_up = if self.push.sets_a_flip().is_some() { torso_up.dot(&fwd).max(0.0) } else { 0.0 };
        let spine = if swings_up > 0.0 { [spine[0].max(0.0), spine[1], spine[2]] } else { spine };
        let torso_up = (torso_up - fwd * swings_up).normalize();
        let folded_x = if spine[0] < 0.0 { -spine[0] / 0.75 } else { spine[0] / 0.38 };
        let folded = (folded_x + spine[2].abs() / 0.50 + torso_up.y.clamp(-1.0, 1.0).acos() / 1.1)
            .mul_add(0.62, -0.08)
            .clamp(0.0, 1.0);
        let folded = if kicked { folded.min(corkscrew::MOST_FOLDED) } else { folded };
        // (Tipping over the planted foot is how a side flip is loaded: the trunk still goes with the push.)
        let folded = if self.push.side_flip_dir != 0.0 { self.side_style.folded } else { folded };
        // A run-up planted on stiff legs turns part of its speed upward.
        let run = (telem.speed_horiz * 0.18).min(1.0) * self.run_lifts_a_flip();
        let speed = (FULL_PUSH_SPEED * stroke.sqrt() + run) * legs * (1.0 - 0.52 * folded) * self.push_effort() * self.flip_effort()[0] * if kicked { corkscrew::PUSH_SHARE } else { 1.0 };

        // Direction: from the feet through the center of mass, tipped further by the torso's lean.
        // Balanced over the soles, or leaning only as much as any squat does, it goes straight up.
        let from_feet = com - support.center();
        let still = (1.0 - telem.speed_horiz / 3.0).clamp(0.0, 1.0);
        let past = |v: Vector<Real>, free: f32| {
            let n = v.norm();
            if n > free { v * ((n - free) / n) } else { Vector::zeros() }
        };
        let off_sole = past(vector![from_feet.x, 0.0, from_feet.z], SOLE_REACH);
        let lean = past(vector![torso_up.x, 0.0, torso_up.z], SQUAT_LEAN);
        let mut tilt = off_sole / from_feet.y.max(0.4) * still + lean * 0.50;
        let t = tilt.norm();
        if t > MAX_PUSH_TILT.tan() {
            tilt *= MAX_PUSH_TILT.tan() / t;
        }
        let dir = (Vector::y() + tilt).normalize();

        self.push.target_vel = if self.push.side_flip_dir != 0.0 {
            // Sideflip punch/block: plant legs against forward momentum to redirect part of the
            // horizontal run-up speed into vertical height, lifting cleanly over the leading shoulder.
            let horiz_keep = self.side_style.keeps;
            [
                com_vel.x * horiz_keep + dir.x * speed * 0.45,
                self.side_flip_rise(),
                com_vel.z * horiz_keep + dir.z * speed * 0.45,
            ]
        } else {
            let keeps = self.flip_effort()[2];
            [
                com_vel.x * keeps + dir.x * speed,
                // Running up a slope, the body already rises. The push adds to that.
                dir.y * speed + com_vel.y.max(0.0) * 0.5,
                com_vel.z * keeps + dir.z * speed,
            ]
        };
        if self.push.vaulting {
            self.push.target_vel = self.vault_take_off(speed).into();
        }
        self.push.extend_time = (2.0 * stroke * FULL_STROKE / speed.max(1.0)).clamp(0.07, 0.16);
        if kicked {
            // The leg that stands is nearly straight, so its push ends when it has no length left.
            // A foot that stands off to a side of the hip takes some of that length.
            let foot = usize::from(self.push.turns_right());
            let aside = (self.sole(foot) - self.hip(foot) - com_vel * corkscrew::HALF_A_PUSH).xz().norm();
            let reaches = (corkscrew::LEG_STRAIGHT.powi(2) - aside.powi(2)).max(0.0).sqrt();
            let room = (reaches - telem.height_above_ground).max(0.035);
            let (from, to) = (com_vel.y.max(0.0), self.push.target_vel[1]);
            self.push.extend_time = (2.0 * room / (from + to).max(1.0)).clamp(0.035, 0.16);
            // The step takes the run's speed. The leg pushes on in the same direction, or it would jump on the spot.
            let short = corkscrew::TRAVELS * self.push.running - com_vel.dot(&fwd);
            if short > 0.0 {
                self.push.target_vel[0] += fwd.x * short;
                self.push.target_vel[2] += fwd.z * short;
            }
        }
        if self.push.is_butterfly() {
            let from = com_vel.y.max(0.0);
            let ([up, along], [high, longest]) = (butterfly::jumps(self.push.running), butterfly::PUSHES);
            self.push.target_vel = (fwd * along + Vector::y() * up).into();
            let room = (high - telem.height_above_ground).max(0.05);
            self.push.extend_time = (2.0 * room / (from + up).max(1.0)).clamp(0.05, longest);
        }
        self.push.phase = PushPhase::Extend;
        self.push.time = 0.0;
        self.push.throw_left = 0.18;
        self.landing_crouch = 0.0;
    }

    /// Applies this substep's ground reaction while the legs extend.
    pub(crate) fn apply_push_force(&mut self, dt: f32) {
        if self.push.phase != PushPhase::Extend {
            return;
        }
        let support = self.foot_support();
        let planted = support.clearance.iter().any(|c| *c <= FOOT_RELEASE_HEIGHT);
        let left = self.push.extend_time - self.push.time;
        if !planted || left <= 0.0 {
            self.toe_off();
            return;
        }

        let (_, com_vel) = self.compute_com_state();
        let l_before = self.compute_angular_momentum_com();
        let target = Vector::from(self.push.target_vel);
        // Gravity keeps pulling during the push; the legs carry that too.
        let mut dv = (target - com_vel) * (dt / left.max(dt)).min(1.0) - self.gravity * dt;
        dv.y = dv.y.max(0.0);

        // The planted foot stays down while the leg straightens above it.
        let foot_y = support.feet[0][1].min(support.feet[1][1]);
        let pelvis_y = self.part_pose(BodyPart::Pelvis).translation[1];
        let span = (pelvis_y - foot_y).max(0.3);
        let share = |rb: &RigidBody, part: BodyPart| -> f32 {
            match part {
                BodyPart::LeftThigh | BodyPart::LeftShin | BodyPart::RightThigh | BodyPart::RightShin => {
                    ((rb.center_of_mass().y - foot_y) / span).clamp(0.0, 1.0)
                }
                _ => 1.0,
            }
        };
        let (mut moved, mut mass) = (0.0_f32, 0.0_f32);
        for part in BodyPart::ALL {
            let rb = &self.rigid_body_set[self.part_handle(part)];
            moved += rb.mass() * share(rb, part);
            mass += rb.mass();
        }
        for part in BodyPart::ALL {
            let h = self.part_handle(part);
            let k = share(&self.rigid_body_set[h], part) * mass / moved.max(1.0);
            let rb = &mut self.rigid_body_set[h];
            let v = *rb.linvel() + dv * k;
            rb.set_linvel(v, true);
        }

        // The push line passes through the center of mass, except while a limb is being thrown.
        // With nothing thrown, balance uses the same small offset to leave the ground without spin.
        let impulse = mass * dv.norm();
        let lever = self.throw_moment();
        let moment = if self.push.vaulting {
            let tip = (self.vault_tips() - l_before) * (dt / left.max(dt)).min(1.0);
            tip.cap_magnitude(MAX_LEVER * impulse)
        } else if let Some(spin) = self.corkscrew_spin() {
            let turn = (spin - l_before) * (dt / left.max(dt)).min(1.0);
            turn.cap_magnitude(corkscrew::LEVER * impulse)
        } else if let Some(spin) = self.butterfly_spin() {
            let turn = (spin - l_before) * (dt / left.max(dt)).min(1.0);
            turn.cap_magnitude(butterfly::LEVER * impulse)
        } else if self.push.side_flip_dir != 0.0 {
            // The run that the planted foot stops goes on as a turn over it, and the other leg swings on top of that.
            let turn = (self.side_flip_throw() - l_before) * (dt / left.max(dt)).min(1.0);
            turn.cap_magnitude((KICK_LEVER + self.side_flip_block()) * impulse) + Vector::y() * (lever.y * impulse)
        } else if lever.norm() > 0.01 {
            lever * impulse
        } else {
            let stop = -l_before * (4.0 * dt / left.max(dt)).min(1.0);
            let most = MAX_LEVER * impulse;
            if stop.norm() > most { stop * (most / stop.norm()) } else { stop }
        };
        let l_after = self.compute_angular_momentum_com();
        self.add_angular_momentum(l_before + moment - l_after);
    }

    /// Lever arm (m) of the push about the center of mass, from limbs that are still on their way
    /// to where they are being thrown. Zero once they have arrived.
    fn throw_moment(&self) -> Vector<Real> {
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let right = vector![self.facing_yaw.cos(), 0.0, -self.facing_yaw.sin()];
        let j = self.measure_joint_angles();
        let to_go = |target: f32, now: f32, full: f32| ((target - now) / full).clamp(-1.0, 1.0);
        let t = &self.push.throw;

        // Positive spine X arches back, positive spine Z leans left.
        let bent = if t.pitch > 0.0 { -t.pitch * BEND_ANGLE } else { -t.pitch * ARCH_ANGLE };
        let mut pitch = if t.pitch != 0.0 { to_go(bent, j.spine[0], 0.25) } else { 0.0 };
        let mut roll =
            if t.roll != 0.0 { to_go(-t.roll * LEAN_ANGLE, j.spine[2], 0.25) } else { 0.0 };
        let turn = if t.turn != 0.0 { to_go(-t.turn, j.neck[1], 0.40) } else { 0.0 };
        let flat = (pitch * pitch + roll * roll).sqrt();
        if flat > 1.0 {
            pitch /= flat;
            roll /= flat;
        }
        pitch *= self.flip_effort()[1];
        // Nobody throws the body round harder than that, however hard the legs push.
        if let Some(most) = self.flip_turns_at_most() {
            let turns = self.compute_angular_momentum_com().dot(&right) * pitch.signum();
            pitch *= ((most - turns) / 6.0).clamp(0.0, 1.0);
        }
        (right * pitch - fwd * roll) * MAX_LEVER + Vector::y() * (turn * MAX_TURN_LEVER)
    }

    fn toe_off(&mut self) {
        self.push.phase = PushPhase::Idle;
        self.push.time = 0.0;
        self.push.launched = true;
        self.push.launch_age = 0.0;
        self.foot_push_cooldown = 0.25;
    }

    /// Adds `dl` of angular momentum about the center of mass as a rigid rotation of the whole
    /// body, leaving its linear momentum unchanged.
    pub(crate) fn add_angular_momentum(&mut self, dl: Vector<Real>) {
        let Some(inv) = self.inertia_about_com().try_inverse() else {
            return;
        };
        let (com, _) = self.compute_com_state();
        let dw = inv * dl;
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            let r = rb.center_of_mass().coords - com;
            let (v, w) = (*rb.linvel(), *rb.angvel());
            rb.set_linvel(v + dw.cross(&r), true);
            rb.set_angvel(w + dw, true);
        }
    }

    /// Rotational inertia of the whole body, as it is posed now, about its center of mass.
    pub(crate) fn inertia_about_com(&self) -> Matrix<Real> {
        let (com, _) = self.compute_com_state();
        let mut inertia = Matrix::<Real>::zeros();
        for &h in &self.rig.bodies {
            let rb = &self.rigid_body_set[h];
            let r = rb.center_of_mass().coords - com;
            let q = rb.position().rotation.to_rotation_matrix().into_inner();
            let local = rb.mass_properties().local_mprops.reconstruct_inertia_matrix();
            inertia += q * local * q.transpose()
                + (Matrix::identity() * r.norm_squared() - r * r.transpose()) * rb.mass();
        }
        inertia
    }

    /// In free flight nothing outside the body can turn it. Muscles only trade rotation between
    /// body parts, so whatever a step changed in the total is given back.
    pub(crate) fn hold_flight_momentum(&mut self, was_airborne: bool, dt: f32, head_turn: f32) {
        if self.vault.phase == crate::vault::VaultPhase::OnHand {
            self.push.flight_l = self.turn_with_the_hand_only();
            return;
        }
        if !was_airborne || self.touches_anything() {
            self.push.flight_l = None;
            self.push.opening = false;
            return;
        }
        if let Some(l) = self.push.flight_l {
            let l = Vector::from(l);
            // (A flip off the feet or off a wall opens when the tuck is let go of, not by itself.)
            self.push.opening |=
                !self.flip_is_the_players() && self.cart_full_opens().unwrap_or_else(|| self.should_open(l));
            let pelvis = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position();
            let nearly_up = (pelvis.rotation * Vector::y()).y > 0.3;
            let head_turn = if self.push.opening && nearly_up { 0.0 } else { head_turn };
            if !self.vault.is_airborne() {
                self.steer_twist(l, dt, head_turn);
            }
        }
        if self.push.flight_l.is_none() && !self.push.launched && self.push.phase == PushPhase::Idle {
            self.last_push_of_the_foot();
        }
        let now = self.compute_angular_momentum_com();
        match self.push.flight_l {
            None => self.push.flight_l = Some([now.x, now.y, now.z]),
            Some(l) => self.add_angular_momentum(Vector::from(l) - now),
        }
    }

    /// Swinging legs carry rotation that the next step gives back to the ground. Off an edge there is
    /// no next step, so the last push of the foot takes it out: a small sideways push at the sole.
    /// So does the first step that runs out of a safety roll, which has the roll itself to stop.
    fn last_push_of_the_foot(&mut self) {
        let (com, vel) = self.compute_com_state();
        let feet = [BodyPart::LeftShin, BodyPart::RightShin].map(|p| self.distal_point(p, vector![0.0, -0.24, 0.0]));
        let foot = if feet[0].y < feet[1].y { feet[0] } else { feet[1] };
        let next = com + vector![vel.x, 0.0, vel.z] * NEXT_STEP;
        let drop = foot.y - self.sample_surface_y(next.x, foot.y + 0.35, next.z, 8.0);
        let out_of_a_roll = self.safety_roll.just_exited();
        let most = if out_of_a_roll {
            ROLL_OUT_PUSH
        } else if drop > EDGE_DROP && !self.fall.vaulted {
            EDGE_PUSH
        } else {
            return;
        };
        if self.fall.tilt > 0.6 || vel.y > 0.6 {
            return;
        }
        let l = self.compute_angular_momentum_com();
        let mass = self.rig_mass();
        let r = foot - com;
        let h = (-r.y).max(0.5);
        let push = vector![-l.z / h, 0.0, l.x / h].cap_magnitude(most * mass);
        for &body in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[body];
            let v = *rb.linvel();
            rb.set_linvel(v + push / mass, true);
        }
        self.add_angular_momentum(r.cross(&push));
    }

    /// Spotting the landing. Opening slows a flip but can't stop it, so the time to open is when the
    /// slower, open rotation is just enough to bring the feet under the body by touchdown.
    fn should_open(&self, l: Vector<Real>) -> bool {
        let size = l.norm();
        if size < 12.0 {
            return false;
        }
        let axis = l / size;
        let pelvis = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position();
        let flat = |v: Vector<Real>| v - axis * v.dot(&axis);
        let (spine, up) = (flat(pelvis.rotation * Vector::y()), flat(Vector::y()));
        if up.norm() < 0.5 || spine.norm() < 0.3 {
            return false; // Mostly a twist: it has no upside down to come back from.
        }
        let (com, vel) = self.compute_com_state();
        if vel.y > 0.0 && spine.dot(&up) > 0.0 {
            return false; // Still on the way up and yet to go around.
        }
        let left = spine.cross(&up).dot(&axis).atan2(spine.dot(&up)).rem_euclid(std::f32::consts::TAU);
        if vel.y > 0.6 && left > 2.4 {
            return false; // Stay tucked through the rising apex before opening to spot the floor.
        }
        let g = -self.gravity.y;
        let ground = self.sample_surface_y(com.x, com.y, com.z, 8.0);
        let drop = (com.y - ground - 0.90).max(0.0);
        let time = (vel.y + (vel.y * vel.y + 2.0 * g * drop).max(0.0).sqrt()) / g;
        // Legs reach for the floor just before it arrives, even if the turn came up a little short.
        let reach = time < 0.16 && spine.dot(&up) > 0.0;
        if self.push.side_flip_dir != 0.0 && self.push.folded {
            let s = &self.side_style;
            let short = s.lands_short + s.brakes * vel.xz().norm();
            return reach || left - short.to_radians() <= size / s.reach_inertia * time;
        }
        reach || left <= size / OPEN_INERTIA * time
    }

    /// Twisting in the air. A flip turns into a twist only when the long axis of the body tilts
    /// toward the axis it is flipping around, and athletes get that tilt by dropping one arm and
    /// raising the other. This tilts the body at the pace arms can manage, toward the turn of the
    /// head, or back to square when the head looks straight. Angular momentum stays what it was,
    /// so a jump with no spin gets nothing from it.
    fn steer_twist(&mut self, l: Vector<Real>, dt: f32, head_turn: f32) {
        let size = l.norm();
        if size < 12.0 {
            return;
        }
        let axis = l / size;
        let pelvis = self.part_handle(BodyPart::Pelvis);
        let spine = self.rigid_body_set[pelvis].position().rotation * Vector::y();
        let tilt = spine.dot(&axis);
        let around = spine.cross(&axis);
        // An upright spin is already all twist: there is no flip to steer.
        if tilt.abs() > 0.75 || around.norm() < 1e-3 {
            return;
        }
        if self.push.throw.is_butterfly() {
            return;
        }
        let want = -head_turn.clamp(-MOST_TILT, MOST_TILT) * TWIST_TILT;
        let step = ((want - tilt) * 9.0 * dt).clamp(-TILT_RATE * dt, TILT_RATE * dt);
        let dq = Rotation::new(around.normalize() * step);
        let (com, com_vel) = self.compute_com_state();
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            let iso = *rb.position();
            let (v, w) = (*rb.linvel() - com_vel, *rb.angvel());
            let pos = com + dq * (iso.translation.vector - com);
            rb.set_position(Isometry::from_parts(pos.into(), dq * iso.rotation), false);
            rb.set_linvel(com_vel + dq * v, false);
            rb.set_angvel(dq * w, false);
        }
    }
}
