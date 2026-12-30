//! The kick off a wall: a leg that pushes for as long as its foot is on the wall, and nothing else.
//!
//! 1. **Approach:** who jumps at a wall swings the right foot up towards it, as anyone would who is about to hit it.
//! 2. **Push:** the player's push works the leg for a short moment ([`KickStyle::waits`], [`KickStyle::works_for`]). Only while the sole
//!    is on the wall does the wall push back, from that spot, no harder than one leg can and no steeper than a
//!    shoe grips. So the kick first has to stop the run, which presses the shoe to the wall, and the grip that this
//!    gives is what carries the body up. Out of a slow run, or while the body still rises fast, there is little of it.
//! 3. **Turn:** with the back arched (or the body leaned, or the head turned) the leg pushes past the middle of the
//!    body, by no more than [`KickStyle::lever`]. All of the turn comes from there.
//! 4. **In the air** only the player folds the body and opens it again, as in the side flip (`side_flip.rs`).

use rapier3d::prelude::*;

use crate::falling::FallPhase;
use crate::move_edits::Move;
use crate::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry};
use crate::push_off::PushPhase;
use crate::subconscious::CoordinatedPoseTargets;

/// It kicks with the right leg.
const LEG: usize = 1;
/// The sole counts as on the wall this close to it (m), and has left it from here on.
const ON_WALL: f32 = 0.05;
const OFF_WALL: f32 = 0.12;
/// From the hip to the sole of a straight leg (m).
const LEG_STRAIGHT: f32 = 0.83;
/// Twice as fast as the leg can slow the body down (m/s^2).
const STOPS: f32 = 70.0;
/// How quickly the leg brings a sole that slides back to its spot (1/s).
const HOLDS: f32 = 25.0;
/// How much of what the foot is off the spot the aim makes up for.
const AIMS: f32 = 0.7;
/// The leg gives the body its turn as early as it can: at its full push within this long (s).
const TURNS_IN: f32 = 0.03;
/// The middle of a body that has just landed is this high.
const LANDS_AT: f32 = 0.8;
/// Half the length and half the width of the part of a sole that carries (m).
const SOLE: [f32; 2] = [0.08, 0.04];
/// How far to the side of the body's middle the leg pushes to stop a spin (m per kg m^2/s).
const STEADIES: f32 = 0.02;

/// What one leg can do against a wall. Lengths in m, times in s.
#[derive(Debug, Clone, Copy)]
pub struct KickStyle {
    /// How hard the leg pushes at most (N), and how fast it stretches when it has no force left (m/s).
    pub strength: f32,
    pub fastest: f32,
    /// How much more force it bears while the run still bends it.
    pub braces: f32,
    /// How long a push of the player waits for the wall, how long the leg then pushes at most, and how long until it
    /// has its full force.
    pub waits: f32,
    pub works_for: f32,
    pub builds_in: f32,
    /// Sideways force that the shoe holds, per force into the wall.
    pub grip: f32,
    /// How far past the middle of the body the leg can push with the back arched or the body leaned, and with the
    /// head turned.
    pub lever: f32,
    pub turn_lever: f32,
    /// A push that would turn a body that is to stay upright from farther past than this isn't made.
    pub upright: f32,
    /// The foot waits for the wall this far in front of the hip, at least and at most.
    pub held_out: [f32; 2],
    /// How long before the wall the foot comes up.
    pub sees: f32,
    /// The foot goes onto the wall this far below the hip, and higher by so much for each m/s that the body still
    /// rises at, but no more than `up_to`.
    pub below: f32,
    pub ahead: f32,
    pub up_to: f32,
    /// How far the trunk curls up towards the leg then (rad).
    pub curls: f32,
    /// How firmly the leg keeps the sole on its spot (0 to 1).
    pub holds: f32,
    /// The turn that comes round once, for a second in the air (kg m^2), and the softest and the hardest turn that
    /// the player asks for (kg m^2/s).
    pub turns: f32,
    pub asks: [f32; 2],
    /// What the push adds to the rise, as the player expects it (m/s).
    pub lifts: f32,
    /// How firmly the hips pull the thighs up in the tuck, and their damping.
    pub pulls: [f32; 2],
}

impl Default for KickStyle {
    fn default() -> Self {
        Self {
            strength: 5000.0,
            fastest: 6.0,
            waits: 0.25,
            works_for: 0.24,
            builds_in: 0.03,
            grip: 1.0,
            lever: 0.30,
            turns: 47.0,
            turn_lever: 0.03,
            held_out: [0.65, 0.80],
            sees: 0.35,
            below: 0.25,
            ahead: 0.08,
            curls: 0.6,
            up_to: 0.45,
            upright: 0.12,
            holds: 0.6,
            lifts: 1.7,
            asks: [44.0, 63.0],
            braces: 1.4,
            pulls: [24000.0, 270.0],
        }
    }
}

/// High-level phase of an airborne wall-kick sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum WallKickPhase {
    #[default]
    Idle,
    /// Airborne jump approaching a tall vertical wall; lead foot rises toward the brick.
    Approach,
    /// The sole is on the wall and the leg gives way to the run.
    Planting,
    /// The leg stretches and pushes the body away from the wall.
    Extending,
}

/// The face of a wall: a spot on it and the direction out of it.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Face {
    at: [f32; 3],
    normal: [f32; 3],
}

impl Face {
    fn normal(&self) -> Vector<Real> {
        self.normal.into()
    }

    /// How far in front of the wall a spot is (m).
    fn gap(&self, p: Vector<Real>) -> f32 {
        (p - Vector::from(self.at)).dot(&self.normal())
    }

    /// The spot on the wall right in front of this one.
    fn below(&self, p: Vector<Real>) -> Vector<Real> {
        p - self.normal() * self.gap(p)
    }
}

/// Complete state of the airborne wall-kick controller.
#[derive(Debug, Clone, Copy, Default)]
pub struct WallKickState {
    pub(crate) cooldown: f32,
    /// Smooth airborne wall-approach foot-plant readiness `[0..1]`.
    pub(crate) foot_prep: f32,
    /// The wall in front of the jump.
    face: Option<Face>,
    /// Since the player's push (s).
    working: Option<f32>,
    /// Where the sole stands on the wall, and for how long (s).
    planted: Option<[f32; 3]>,
    stood: f32,
    /// The leg is stretching again.
    stretches: bool,
    /// Pitch, roll and head turn that the player has put into this kick.
    aim: [f32; 3],
    /// How hard a flip off this wall is to turn (kg m^2/s).
    asks: f32,
    /// In the air after a kick, until something catches the body.
    pub(crate) flying: bool,
    /// How long ago the sole left the wall (s).
    pub(crate) flown: f32,
}

impl WallKickState {
    /// Current phase of the wall-kick controller (matches `pose_phase` precedence).
    pub fn phase(&self) -> WallKickPhase {
        if self.planted.is_some() {
            if self.stretches { WallKickPhase::Extending } else { WallKickPhase::Planting }
        } else if self.foot_prep > 0.02 {
            WallKickPhase::Approach
        } else {
            WallKickPhase::Idle
        }
    }

    /// The leg is busy with a kick, on the wall or about to be.
    pub(crate) fn kicks(&self) -> bool {
        self.working.is_some()
    }

    /// True while the foot pushes on the wall.
    pub fn in_sequence(&self) -> bool {
        self.planted.is_some()
    }

    /// True when wall-kick readiness or active execution should suppress palm wall-bracing.
    pub fn suppresses_hand_brace(&self) -> bool {
        self.in_sequence() || self.flying || self.foot_prep > 0.05 || self.cooldown > 0.20
    }

    /// In the air in a flip off the wall. What happens there is up to the keys and to what the wall has given.
    pub(crate) fn flips_by_keys(&self) -> bool {
        self.flying && self.aim.iter().any(|a| a.abs() > 0.2)
    }

    /// Encoded phase passed into `PoseContext::wall_kick_phase` for subconscious leg/arm posture.
    pub fn pose_phase(&self) -> f32 {
        if self.planted.is_some() {
            if self.stretches { -1.0 } else { 1.0 }
        } else if self.flying && self.flown < 0.065 {
            -(1.0 - self.flown / 0.065).clamp(0.25, 1.0)
        } else if self.foot_prep > 0.02 {
            (self.foot_prep * 0.45).clamp(0.0, 0.45)
        } else {
            0.0
        }
    }

    #[cfg(test)]
    pub(crate) fn on_a_wall() -> Self {
        Self { planted: Some([0.0; 3]), ..Default::default() }
    }

    /// Advances the cooldown timer once per physics substep.
    pub(crate) fn tick_cooldown(&mut self, dt: f32) {
        self.cooldown = (self.cooldown - dt).max(0.0);
    }
}

impl ParkourWorld {
    /// A push in the air would work the leg against a wall.
    pub(crate) fn can_kick_wall(&self, telem: &PhysicsTelemetry) -> bool {
        let airborne = !telem.feet_grounded || self.push.launched;
        airborne && self.wall_kick.face.is_some() && self.wall_kick.foot_prep > 0.0
    }

    /// Updates airborne wall-approach foot-plant readiness so an airborne jumper raises their
    /// lead foot toward a tall wall ahead instead of palm-bracing it.
    pub(crate) fn update_wall_kick_prep(
        &mut self,
        dt: f32,
        input: &LimbInput,
        telem: &PhysicsTelemetry,
        pelvis_pos: Vector<Real>,
        heading_fwd: Vector<Real>,
    ) {
        // (The free leg swings up while the other one still pushes, but not before.)
        let jump_toward_wall = self.push.phase == PushPhase::Extend
            || self.push.launched
            || (!telem.feet_grounded && self.fall.air_time > 0.13);
        let free = !telem.hands_grounded
            && !telem.low_obstacle_ahead
            && !telem.obstacle_vault_ready
            && !self.vault.is_active()
            && !self.fall.vaulted
            && self.fall.phase == FallPhase::None
            // (Once the push is pressed, a tuck waits until the foot has left the wall.)
            && (!input.arm_tuck || self.wall_kick.working.is_some())
            && self.wall_kick.cooldown <= 0.0
            && jump_toward_wall;
        let seen = if free { self.wall_ahead_for_kick(pelvis_pos, heading_fwd, telem.ground_y) } else { None };
        let k = &mut self.wall_kick;
        if k.planted.is_none() {
            k.face = seen.map(|(dist, n)| {
                let dir = vector![heading_fwd.x, 0.0, heading_fwd.z].normalize();
                Face { at: (pelvis_pos + dir * dist).into(), normal: n.into() }
            });
        }
        let prep_target = if k.planted.is_some() || seen.is_some() { 1.0 } else { 0.0 };
        k.foot_prep += (prep_target - k.foot_prep) * (dt * 36.0).clamp(0.0, 1.0);
        if k.flying || (telem.feet_grounded && self.push.phase == PushPhase::Idle) {
            k.foot_prep = 0.0;
        }
    }

    fn kicking_sole(&self) -> Vector<Real> {
        self.distal_point([BodyPart::LeftShin, BodyPart::RightShin][LEG], vector![0.0, -0.24, 0.0])
    }

    /// The leg that kicks reaches for the wall, and stays on its spot while the body comes and goes.
    pub(crate) fn shape_wall_kick(&self, pose: &mut CoordinatedPoseTargets) {
        let k = &self.wall_kick;
        let Some(face) = k.face.filter(|_| k.foot_prep > 0.02 || k.planted.is_some()) else { return };
        let hip = self.hip(LEG);
        let spot = k.planted.map_or_else(
            || {
                // Held out in front, a little bent, until the wall is there.
                // In front of the middle of the body, not of the hip: a push from the side would throw it sideways.
                let (com, vel) = self.compute_com_state();
                let mut p = com + (hip - com) * 0.1;
                // A fast run needs the whole leg to stop it. Out of a slow one the leg meets the wall bent, to have
                // something left to push with.
                let [bent, straight] = self.kick_style.held_out;
                let out = (bent + vel.dot(&face.normal()).powi(2) / STOPS).min(straight);
                p -= face.normal() * (face.gap(p).min(out + face.gap(p) - face.gap(hip)));
                // (On the way up the wall runs down past the body, so the foot goes higher.)
                p.y = hip.y - self.kick_style.below + (self.kick_style.ahead * vel.y).clamp(-0.1, self.kick_style.up_to);
                p
            },
            Vector::from,
        );
        // The leg turns the hips a little as it comes up. The eyes on the wall make up for that.
        let off = spot - self.kicking_sole();
        let spot = spot + { let b = Vector::y().cross(&face.normal()); b * off.dot(&b).clamp(-0.2, 0.2) * AIMS };
        let near = if k.planted.is_some() { 1.0 } else { k.foot_prep };
        let (aim, bend) = self.kick_to(spot);
        let (hip, knee) = if LEG == 0 { (&mut pose.l_hip, &mut pose.l_knee_x) } else { (&mut pose.r_hip, &mut pose.r_knee_x) };
        for i in 0..3 {
            hip[i] += (aim[i] - hip[i]) * near;
        }
        *knee += (bend - *knee) * near;
        if k.planted.is_none() {
            // On the way up the trunk curls towards the leg as well, which brings the foot higher still.
            let vel = self.compute_com_state().1;
            let until = face.gap(self.kicking_sole()).max(0.0) / (-vel.dot(&face.normal())).max(0.5);
            let curls = self.kick_style.curls * (vel.y - 9.81 * until - 0.8).clamp(0.0, 1.0);
            pose.spine[0] += (-curls - pose.spine[0]) * near;
        }
    }

    /// Hip and knee that put the sole at `target`, which may be as high as the hip or higher.
    fn kick_to(&self, target: Vector<Real>) -> ([f32; 3], f32) {
        const THIGH: f32 = 0.40;
        const SHIN: f32 = 0.45;
        let pelvis = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation;
        let d = pelvis.inverse() * (target - self.hip(LEG));
        let len = d.norm().clamp(0.28, LEG_STRAIGHT);
        let bend = std::f32::consts::PI - ((THIGH * THIGH + SHIN * SHIN - len * len) / (2.0 * THIGH * SHIN)).clamp(-1.0, 1.0).acos();
        let back = (SHIN * bend.sin()).atan2(THIGH + SHIN * bend.cos());
        let u = d.normalize();
        let lim = &self.joint_limits;
        let [x, y] = if LEG == 0 { [lim.l_hip_x, lim.l_hip_y] } else { [lim.r_hip_x, lim.r_hip_y] };
        let up = (-u.z).atan2(-u.y);
        let aside = -(u.x / up.sin().max(0.5)).clamp(-0.6, 0.6).asin();
        ([(up + back).clamp(x[0], x[1]), aside.clamp(y[0], y[1]), 0.0], (-bend).max(lim.knee_x[0]))
    }

    /// The player's push, the foot on the wall, and what the wall gives.
    pub(crate) fn step_wall_kick(&mut self, dt: f32, input: LimbInput, telem: &PhysicsTelemetry) {
        self.follow_wall_kick(dt, telem);
        let pressed = input.push_off && !self.prev_push_off;
        let style = self.kick_style;
        if let Some(t) = &mut self.wall_kick.working {
            *t += dt;
        }
        if pressed && self.can_kick_wall(telem) && !self.push.is_pushing() && self.wall_kick.cooldown <= 0.0 {
            self.wall_kick.working = Some(0.0);
            self.wall_kick.aim = [0.0; 3];
        }
        let Some(t) = self.wall_kick.working else { return };
        // Whatever is pressed until the foot leaves the wall goes into the kick.
        for (a, now) in self.wall_kick.aim.iter_mut().zip([input.torso_pitch, input.torso_roll, input.head_turn]) {
            if now.abs() > a.abs() {
                *a = now;
            }
        }
        let spent = if self.wall_kick.planted.is_some() { self.wall_kick.stood > style.works_for } else { t > style.waits };
        let Some(face) = self.wall_kick.face.filter(|_| !spent) else {
            self.leave_wall();
            return;
        };
        let sole = self.kicking_sole();
        if self.wall_kick.planted.is_none() {
            if face.gap(sole) > ON_WALL {
                return;
            }
            self.wall_kick.planted = Some(face.below(sole).into());
            self.wall_kick.stood = 0.0;
            self.wall_kick.stretches = false;
            self.wall_kick.asks = self.turn_to_land(telem.ground_y);
            self.wall_kick.cooldown = 0.55;
            self.push.launched = false;
            self.move_clock.begin(Move::WallKick);
            self.step_wall_kicked = true;
        }
        self.wall_kick.stood += dt;
        let foot = Vector::from(self.wall_kick.planted.unwrap_or_default());
        let (com, vel) = self.compute_com_state();
        let leg = (self.hip(LEG) - foot).norm();
        if leg > LEG_STRAIGHT && (vel.dot(&(com - foot)) > 0.0 || leg > LEG_STRAIGHT + 0.08) || face.gap(sole) > OFF_WALL {
            self.leave_wall();
            return;
        }

        // Straight through the middle of the body nothing turns. Arched, leaned or turned, the leg pushes past it, as
        // far as it takes to go round and no farther than it can.
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let right = fwd.cross(&Vector::y());
        let [pitch, roll, turn] = self.wall_kick.aim;
        // Leaned, it still goes over backward too: the wall is in front, so a push that goes up turns the body that way.
        let pitch = if pitch.abs() < 0.2 { pitch - roll.abs() } else { pitch };
        let wants = (fwd * roll - right * pitch).cap_magnitude(1.0);
        // (No push can turn the body about the line from the foot to its middle. It turns about the nearest line there is.)
        let line = (com - foot).normalize();
        let wants = (wants - line * line.dot(&wants)).try_normalize(0.2).unwrap_or_default() * wants.norm();
        let spin = self.compute_angular_momentum_com();
        // (The same push has to stop the run, so the more of that is left to do, the less far past.)
        let back = self.rig_mass() * (-vel.dot(&face.normal())).max(0.0);
        let short = ((self.wall_kick.asks - spin.dot(&wants)) / back.max(style.strength * TURNS_IN)).clamp(0.0, style.lever);
        let past = wants * short - Vector::y() * (turn * style.turn_lever);

        // The weight can move to where it is needed within the sole: this far up or down, and to either side.
        let n = face.normal();
        let beside = Vector::y().cross(&n);
        let off = com - foot;
        // Arched, the player wants up and over: from this far below the middle of the body the steepest push that
        // the shoe holds turns it just as much as that.
        let steepest = off.dot(&n) * style.grip - short * (1.0 + style.grip * style.grip).sqrt();
        let foot = foot
            + beside * off.dot(&beside).clamp(-SOLE[1], SOLE[1])
            + Vector::y() * if pitch < -0.2 { (off.y - steepest).clamp(-SOLE[0], SOLE[0]) } else { 0.0 };
        let r = foot - com;
        let mut along = -r.normalize() + past.cross(&r) / r.norm_squared();
        if self.wall_kick.aim[1].abs() < 0.2 && self.wall_kick.aim[2].abs() < 0.2 {
            // The leg keeps the body from being spun about: what the sole can't take, a push to the side does.
            let straight = along - beside * along.dot(&beside);
            let spins = |v: Vector<Real>| r.cross(&v).y;
            let want = (-spin.y * STEADIES).clamp(-0.05, 0.05);
            let aside = (want - spins(straight)) / spins(beside).abs().max(0.2).copysign(spins(beside));
            along = straight + beside * aside.clamp(-0.35, 0.35);
        }
        let along = along.normalize();
        // The shoe holds only so much sideways.
        let into = along.dot(&n);
        if into < 0.15 {
            self.leave_wall();
            return;
        }
        let side = along - n * into;
        let along = (n * into + side.cap_magnitude(style.grip * into)).normalize();
        let stretching = vel.dot(&along);
        // The shoe would slip before the push goes far enough past: more of it would only turn the body back.
        // And from too far down it would throw a body over that is to stay upright.
        let turned_back = past.norm() > 0.01 && stretching > 0.3 && r.cross(&along).dot(&past) < 0.0;
        if turned_back || past.norm() <= 0.01 && r.cross(&along).norm() > style.upright {
            self.leave_wall();
            return;
        }
        self.wall_kick.stretches |= stretching > 0.3;
        let force = style.strength
            * self.push_effort()
            * (self.wall_kick.stood / style.builds_in).min(1.0)
            * if stretching < 0.0 { 1.0 + (style.braces - 1.0) * (-stretching).min(1.0) } else { (1.0 - stretching / style.fastest).max(0.0) };
        self.push_through_leg(along * (force * dt), foot);
        self.hold_the_sole(face);
    }

    /// The leg keeps its sole on its spot, not in the wall and not sliding on it. What it takes for that comes from the
    /// hips, so the body as a whole gets nothing.
    fn hold_the_sole(&mut self, face: Face) {
        let Some(spot) = self.wall_kick.planted.map(Vector::from) else { return };
        let before = self.compute_angular_momentum_com();
        let (sole, hip) = (self.kicking_sole(), self.hip(LEG));
        let n = face.normal();
        let h = self.part_handle([BodyPart::LeftShin, BodyPart::RightShin][LEG]);
        let shin = &self.rigid_body_set[h];
        let off = spot - sole;
        let mut go = off * HOLDS - shin.velocity_at_point(&sole.into());
        // (Nothing keeps it from coming off the wall.)
        if off.dot(&n) < 0.0 {
            go -= n * go.dot(&n);
        }
        let push = go.cap_magnitude(6.0) * (shin.mass() * self.kick_style.holds);
        self.rigid_body_set[h].apply_impulse_at_point(push, sole.into(), true);
        let pelvis = self.part_handle(BodyPart::Pelvis);
        self.rigid_body_set[pelvis].apply_impulse_at_point(-push, hip.into(), true);
        self.add_angular_momentum(before - self.compute_angular_momentum_com());
    }

    /// How hard a flip has to turn to come round once, by how high the jump goes from here: a player feels how long
    /// there is, and arches into a low kick harder than into a high one.
    fn turn_to_land(&self, floor: f32) -> f32 {
        let style = self.kick_style;
        let (com, vel) = self.compute_com_state();
        let up = (vel.y + style.lifts).max(0.0);
        let down = (com.y - floor - LANDS_AT).max(0.0);
        let air = (up + (up * up + 2.0 * 9.81 * down).sqrt()) / 9.81;
        (style.turns / air.max(0.1)).clamp(style.asks[0], style.asks[1])
    }

    /// The foot is off the wall, or the leg has no push left.
    fn leave_wall(&mut self) {
        let k = &mut self.wall_kick;
        k.working = None;
        if k.planted.take().is_some() {
            k.flying = true;
            k.flown = 0.0;
            k.foot_prep = 0.0;
            self.trick_flight = k.aim.iter().any(|a| a.abs() > 0.2);
        }
    }

    /// The flight after a kick, until something catches the body.
    fn follow_wall_kick(&mut self, dt: f32, telem: &PhysicsTelemetry) {
        if !self.wall_kick.flying {
            return;
        }
        self.wall_kick.flown += dt;
        // Wherever the turn leaves the body facing is the way it lands.
        if self.wall_kick.flown > 0.2 && self.compute_com_state().1.y < 0.0 {
            let pelvis = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation;
            let ahead = pelvis * -Vector::z();
            if (pelvis * Vector::y()).y > 0.35 {
                self.facing_yaw = (-ahead.x).atan2(-ahead.z);
            }
        }
        let caught = telem.feet_grounded || telem.hands_grounded || self.fall.phase != FallPhase::None;
        if caught && self.wall_kick.flown > 0.05 {
            self.wall_kick.flying = false;
        }
    }

    /// A push of the wall on the sole at `foot`, which the leg passes on to the body.
    fn push_through_leg(&mut self, impulse: Vector<Real>, foot: Vector<Real>) {
        let before = self.compute_angular_momentum_com();
        let (com, _) = self.compute_com_state();
        let hip = self.hip(LEG);
        let reach = (hip - foot).norm().max(0.2);
        let own = [[BodyPart::LeftThigh, BodyPart::LeftShin], [BodyPart::RightThigh, BodyPart::RightShin]][LEG];
        // (The foot stays, and the leg moves the more the closer it is to the hip.)
        let shares = BodyPart::ALL.map(|p| {
            let at = self.rigid_body_set[self.part_handle(p)].center_of_mass().coords;
            if own.contains(&p) { ((at - foot).norm() / reach).clamp(0.0, 1.0) } else { 1.0 }
        });
        let moved: f32 = BodyPart::ALL.iter().zip(shares).map(|(p, s)| self.rigid_body_set[self.part_handle(*p)].mass() * s).sum();
        for (p, s) in BodyPart::ALL.into_iter().zip(shares) {
            let h = self.part_handle(p);
            let rb = &mut self.rigid_body_set[h];
            let v = *rb.linvel() + impulse * (s / moved.max(1.0));
            rb.set_linvel(v, true);
        }
        let after = self.compute_angular_momentum_com();
        self.add_angular_momentum(before + (foot - com).cross(&impulse) - after);
    }

    /// How firmly the hips pull the thighs up in the tuck of a flip off the wall, and their damping.
    pub(crate) fn wall_flip_legs(&self, tuck: bool) -> Option<[f32; 2]> {
        (tuck && self.wall_kick.flips_by_keys()).then_some(self.kick_style.pulls)
    }

    /// The shin that stands on the wall. Its contact there is the push above, and doesn't count twice.
    pub(crate) fn shin_on_wall(&self) -> Option<ColliderHandle> {
        let part = [BodyPart::LeftShin, BodyPart::RightShin][LEG];
        self.wall_kick.planted.map(|_| self.rig.colliders[part as usize])
    }

    /// Returns `(distance, outward_normal)` when a tall vertical wall is close ahead
    /// along `heading_fwd`, so an airborne jumper raises their planting foot toward the wall
    /// (and keeps hands off the wall) instead of palm-bracing it.
    fn wall_ahead_for_kick(
        &self,
        pelvis_pos: Vector<Real>,
        heading_fwd: Vector<Real>,
        ground_y: f32,
    ) -> Option<(f32, Vector<Real>)> {
        let dir = vector![heading_fwd.x, 0.0, heading_fwd.z];
        let dir = if dir.norm_squared() > 1e-4 {
            dir.normalize()
        } else {
            return None;
        };
        let filter = Self::env_query_filter();
        let far = (0.8 + self.kick_style.sees * self.compute_com_state().1.dot(&dir)).max(1.65);
        let ray = Ray::new(point![pelvis_pos.x, pelvis_pos.y + 0.05, pelvis_pos.z], dir);
        let (_, hit) = self.query_pipeline.cast_ray_and_get_normal(
            &self.rigid_body_set,
            &self.collider_set,
            &ray,
            far,
            true,
            filter,
        )?;
        if hit.normal.y.abs() >= 0.35 || hit.normal.dot(&dir) > -0.50 {
            return None;
        }
        // Confirm this is genuinely a tall vertical wall (>= 1.95 m high), never a thin vault
        // rail, plinth, or crate whose top can be missed by a single downward probe.
        let high_ray = Ray::new(point![pelvis_pos.x, ground_y + 1.95, pelvis_pos.z], dir);
        let (_, high_hit) = self.query_pipeline.cast_ray_and_get_normal(
            &self.rigid_body_set,
            &self.collider_set,
            &high_ray,
            hit.time_of_impact + 0.15,
            true,
            filter,
        )?;
        if high_hit.normal.y.abs() >= 0.35 || high_hit.normal.dot(&dir) > -0.50 {
            return None;
        }
        let n = vector![hit.normal.x, 0.0, hit.normal.z];
        (n.norm_squared() > 1e-4).then(|| (hit.time_of_impact, n.normalize()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wall_kick_phases_and_pose_phase() {
        let mut wk = WallKickState::default();
        assert_eq!(wk.phase(), WallKickPhase::Idle);
        assert_eq!(wk.pose_phase(), 0.0);

        wk.foot_prep = 0.8;
        assert_eq!(wk.phase(), WallKickPhase::Approach);
        assert!(wk.pose_phase() > 0.0 && wk.pose_phase() <= 0.45);
        assert!(wk.suppresses_hand_brace());

        wk.planted = Some([0.0; 3]);
        assert_eq!(wk.phase(), WallKickPhase::Planting);
        assert_eq!(wk.pose_phase(), 1.0);
        assert!(wk.in_sequence());

        wk.stretches = true;
        assert_eq!(wk.phase(), WallKickPhase::Extending);
        assert_eq!(wk.pose_phase(), -1.0);
    }
}
