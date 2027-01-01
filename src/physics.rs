use rapier3d::prelude::*;
use serde::{Deserialize, Serialize};

use crate::cart_full::CartFullStage;
use crate::cartwheel::{CartwheelPhase, CartwheelState};
use crate::motion_edits::Number;
use crate::move_edits::Move;
use crate::push_off::PushPhase;
pub use crate::safety_roll::PARKOUR_ROLL_DURATION;
use crate::safety_roll::SafetyRollState;
use crate::subconscious::{
    compute_coordinated_pose, AnatomicalJointLimits, PoseContext, SubconsciousWeights,
};
use crate::wall_kick::{WallKickPhase, WallKickState};

/// Wraps an angle in radians to `[-PI, PI]`.
#[inline]
pub(crate) fn wrap_pi(mut a: f32) -> f32 {
    while a > std::f32::consts::PI {
        a -= std::f32::consts::TAU;
    }
    while a < -std::f32::consts::PI {
        a += std::f32::consts::TAU;
    }
    a
}

/// Decaying physical wind-up energy stored from recent limb motions (~0.40s carryover).
/// Allows natural sequential human timing (e.g. kick leg -> lift arms -> push off) instead of
/// requiring 5+ keys on the exact same frame, while still strictly requiring real limb motion.
#[derive(Debug, Clone, Copy, Default)]
pub struct LimbMomentum {
    /// Recent leg swing direction & power: -1 = left leg, +1 = right leg
    pub kick_swing: f32,
    /// Recent leg kick energy magnitude `[0..1]`
    pub kick_energy: f32,
    /// Recent upward arm-swing energy `[0..1]`
    pub arm_lift_energy: f32,
    /// Recent torso back-arch chest-lift energy `[0..1]`
    pub arch_energy: f32,
    /// Recent forward-bend readiness `[0..1]` (~0.14s carryover for smooth Parkour Roll touchdown timing)
    pub bend_fwd_energy: f32,
    /// Recent tuck readiness `[0..1]` (~0.14s carryover for smooth Parkour Roll touchdown timing)
    pub tuck_energy: f32,
    /// Recent bend-down / arm-plant readiness `[0..1]`
    pub hand_plant_energy: f32,
    /// Recent lateral roll direction (-1 = left, +1 = right)
    pub roll_dir: f32,
    /// Recent head-turn twist direction (-1 = left, +1 = right)
    pub head_twist_dir: f32,
}

impl LimbMomentum {
    pub fn update(&mut self, dt: f32, input: &LimbInput) {
        let decay = (-dt / 0.40).exp();
        self.kick_swing *= decay;
        self.kick_energy *= decay;
        self.arm_lift_energy *= decay;
        self.arch_energy *= decay;
        self.bend_fwd_energy *= (-dt / 0.14).exp();
        self.tuck_energy *= (-dt / 0.14).exp();
        self.hand_plant_energy *= (-dt / 0.48).exp();
        self.roll_dir *= (-dt / 0.45).exp();
        self.head_twist_dir *= decay;

        if input.kick_right && !input.kick_left {
            self.kick_swing = 1.0;
            self.kick_energy = 1.0;
        } else if input.kick_left && !input.kick_right {
            self.kick_swing = -1.0;
            self.kick_energy = 1.0;
        } else if input.kick_left && input.kick_right {
            self.kick_energy = 1.0;
            if self.kick_swing.abs() < 0.2 {
                self.kick_swing = 1.0;
            }
        }

        if input.arm_raise > 0.25 {
            self.arm_lift_energy = self.arm_lift_energy.max(input.arm_raise.clamp(0.0, 1.0));
        }
        if input.torso_pitch < -0.25 {
            self.arch_energy = self.arch_energy.max((-input.torso_pitch).clamp(0.0, 1.0));
        }
        if input.torso_pitch > 0.35 && input.arm_raise >= -0.25 {
            self.bend_fwd_energy = self.bend_fwd_energy.max(input.torso_pitch.clamp(0.0, 1.0));
        }
        if input.arm_tuck {
            self.tuck_energy = 1.0;
        }
        if input.arm_raise < -0.25 && (input.torso_pitch > 0.25 || input.torso_roll.abs() > 0.25) {
            self.hand_plant_energy = 1.0;
        }
        if input.torso_roll.abs() > 0.2 {
            self.roll_dir = input.torso_roll.clamp(-1.0, 1.0);
        }
        if input.head_turn.abs() > 0.2 {
            self.head_twist_dir = input.head_turn.clamp(-1.0, 1.0);
        }
    }

    pub fn cork_readiness(&self) -> f32 {
        let set_energy = self.arm_lift_energy.max(self.arch_energy);
        (self.kick_energy * set_energy).clamp(0.0, 1.0)
    }
}

/// Raw body-part inputs controlled by the player (or replay script).
/// There is NO single "do trick" button — the player coordinates individual
/// body parts and timing, and the Rapier 3D physics engine resolves the motion.
#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct LimbInput {
    /// Horizontal movement intent on ground: [right/left (-1..1), forward/back (-1..1)]
    pub move_dir: [f32; 2],
    /// Head turn: -1.0 = turn head left (initiates CCW twist), +1.0 = turn head right (CW twist)
    pub head_turn: f32,
    /// Torso pitch: +1.0 = bend forward (toward ground), -1.0 = arch backward
    pub torso_pitch: f32,
    /// Torso roll: -1.0 = lean left, +1.0 = lean right
    pub torso_roll: f32,
    /// Arms vertical drive: +1.0 = raise/swing arms up, -1.0 = reach arms down toward ground
    pub arm_raise: f32,
    /// Tuck / wrap arms & legs tight to torso (conservation of angular momentum -> faster spin)
    pub arm_tuck: bool,
    /// Kick / swing left leg upward
    pub kick_left: bool,
    /// Kick / swing right leg upward
    pub kick_right: bool,
    /// Push off ground with whichever limbs (feet or hands) are currently in contact
    pub push_off: bool,
    /// Get up after a fall. The only input that works while the character is down.
    pub get_up: bool,
}

impl LimbInput {
    /// True when the player is reaching arms down toward the floor while bending forward or
    /// rolling sideways (cartwheel / hand-plant entry intent).
    #[inline]
    pub fn wants_hand_plant(&self) -> bool {
        self.arm_raise < -0.25 && (self.torso_pitch > 0.35 || self.torso_roll.abs() > 0.35)
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum BodyPart {
    Pelvis,
    Torso,
    Head,
    LeftUpperArm,
    LeftForearm,
    RightUpperArm,
    RightForearm,
    LeftThigh,
    LeftShin,
    RightThigh,
    RightShin,
}

impl BodyPart {
    pub const ALL: [BodyPart; 11] = [
        BodyPart::Pelvis,
        BodyPart::Torso,
        BodyPart::Head,
        BodyPart::LeftUpperArm,
        BodyPart::LeftForearm,
        BodyPart::RightUpperArm,
        BodyPart::RightForearm,
        BodyPart::LeftThigh,
        BodyPart::LeftShin,
        BodyPart::RightThigh,
        BodyPart::RightShin,
    ];
}

#[derive(Debug, Clone, Copy)]
pub struct PartPose {
    pub translation: [f32; 3],
    pub rotation: [f32; 4], // xyzw
}

#[derive(Debug, Clone, Copy, Default)]
pub struct PhysicsTelemetry {
    pub pelvis_pos: [f32; 3],
    pub pelvis_vel: [f32; 3],
    pub pelvis_angvel: [f32; 3],
    /// Dot product of torso local +Y with world +Y (1.0 = upright, 0.0 = horizontal, -1.0 = upside down)
    pub torso_up_dot: f32,
    /// Dot product of head local +Y with world +Y (1.0 = head held upright & level)
    pub head_up_dot: f32,
    /// Angular speed around the body's longitudinal (spine) axis (rad/s)
    pub twist_rate: f32,
    /// Angular speed around pitch/roll flip axes (rad/s)
    pub flip_rate: f32,
    /// Total angular speed magnitude (rad/s)
    pub angular_speed: f32,
    pub feet_grounded: bool,
    pub hands_grounded: bool,
    pub left_hand_pos: [f32; 3],
    pub right_hand_pos: [f32; 3],
    pub left_foot_pos: [f32; 3],
    pub right_foot_pos: [f32; 3],
    pub torso_pos: [f32; 3],
    pub head_pos: [f32; 3],
    pub speed_horiz: f32,
    /// Supporting surface elevation directly beneath the character (0.0 floor, 0.70 plinth, 1.10 crate, 1.50 container)
    pub ground_y: f32,
    /// Pelvis elevation above the supporting surface (`pelvis_pos[1] - ground_y`)
    pub height_above_ground: f32,
    /// Persistent heading yaw (radians; 0 = -Z, +PI/2 = -X, -PI/2 = +X, PI = +Z)
    pub facing_yaw: f32,
    /// True when contacting or closely bracing against a vertical wall/obstacle
    pub wall_contact: bool,
    /// Outward horizontal normal of nearby/contacted wall `[nx, 0.0, nz]`
    pub wall_normal: [f32; 3],
    /// True when a vault over the ledge or crate ahead can be asked for (`crate::vault`)
    pub obstacle_vault_ready: bool,
    /// Something low enough to get over is right ahead
    pub low_obstacle_ahead: bool,
    /// Top Y elevation of the vaultable obstacle directly ahead (when `obstacle_vault_ready`)
    pub obstacle_top_y: f32,
    /// Active landing shock-absorption crouch intensity `[0..1]`
    pub landing_crouch: f32,
    /// Combined physical wind-up readiness `[0..1]` from recent leg kick + arm lift/arch
    pub swing_momentum: f32,
    /// Signed pitch angular velocity around character right axis (+ = backflip, - = frontflip)
    pub pitch_flip_rate: f32,
    /// Signed roll angular velocity around character forward axis (sideflip / cartwheel)
    pub roll_flip_rate: f32,
    /// Current gait cycle phase (radians) for footstep audio sync
    pub gait_phase: f32,
    /// True on the frame the hand comes down on a crate or rail in a vault
    pub just_vaulted: bool,
    /// True on the frame a vault comes down behind what it crossed
    pub just_cleared: bool,
    /// True on the frame a landing transitions into a Parkour Safety Shoulder Roll
    pub just_rolled: bool,
    /// True on the frame an airborne wall-kick fires off a vertical wall
    pub just_wall_kicked: bool,
    /// In the air with a wall close ahead that a foot is going up to.
    pub wall_to_kick: bool,
    /// Downward vertical impact speed (m/s) on the touchdown frame (0.0 otherwise)
    pub just_landed_speed: f32,
    /// True when standing/running on the angled launch kicker ramp
    pub on_ramp: bool,
    /// True during active Side-Sweep Speed Vault clearance
    pub in_speed_vault: bool,
    /// True during active Parkour Safety Shoulder Roll
    pub in_parkour_roll: bool,
    /// Total articulated whole-body angular momentum about the center of mass (kg*m^2/s)
    pub total_angular_momentum: [f32; 3],
    /// Where the character is in a fall (`falling.rs`)
    pub fall_phase: crate::falling::FallPhase,
    /// Steps taken so far to save the last shaky landing (0 for one that needed none).
    pub balance_steps: u32,
    /// True while lying down with the get up input available
    pub can_get_up: bool,
    /// True during the brief snap-down and two-foot punch connecting a cartwheel into a Cart-Full takeoff
    pub in_cartwheel_rebound: bool,
    /// True while both feet are off the floor between two steps of a run
    pub between_steps: bool,
}

/// Smooth physical push-off drive applied across a realistic ground/hand-contact window (~0.10s)
/// instead of instantaneously teleporting velocities in a single frame.
#[derive(Debug, Clone, Copy, Default)]
pub struct TakeoffDrive {
    pub remaining: f32,
    pub target_vel: [f32; 3],
    pub target_angvel: [f32; 3],
    pub drive_angvel: bool,
}

/// Measured relative joint angles (radians) using Rapier's `ang_err = q_parent^-1 * q_child` convention.
#[derive(Debug, Clone, Copy, Default)]
pub struct JointAngles {
    pub spine: [f32; 3],
    pub neck: [f32; 3],
    pub l_shoulder: [f32; 3],
    pub l_elbow_x: f32,
    pub r_shoulder: [f32; 3],
    pub r_elbow_x: f32,
    pub l_hip: [f32; 3],
    pub l_knee_x: f32,
    pub r_hip: [f32; 3],
    pub r_knee_x: f32,
}

/// Minimum 3D capsule-to-capsule clearance (meters) between non-adjacent body parts.
/// Values `< 0.0` indicate physical self-penetration between limbs or torso/head.
#[derive(Debug, Clone, Copy)]
pub struct SelfCollisionReport {
    pub worst_clearance: f32,
    pub worst_pair: &'static str,
    pub leg_clearance: f32,
    pub arm_torso_clearance: f32,
    pub arm_arm_clearance: f32,
}

/// Exact shortest Euclidean distance & closest points between two 3D line segments `[p1, q1]` and `[p2, q2]`.
fn segment_closest_points(
    p1: Vector<Real>,
    q1: Vector<Real>,
    p2: Vector<Real>,
    q2: Vector<Real>,
) -> (Vector<Real>, Vector<Real>, f32) {
    let d1 = q1 - p1;
    let d2 = q2 - p2;
    let r = p1 - p2;
    let a = d1.dot(&d1);
    let e = d2.dot(&d2);
    let f = d2.dot(&r);
    let eps = 1e-6;

    let (s, t) = if a <= eps && e <= eps {
        (0.0, 0.0)
    } else if a <= eps {
        (0.0, (f / e).clamp(0.0, 1.0))
    } else {
        let c = d1.dot(&r);
        if e <= eps {
            ((-c / a).clamp(0.0, 1.0), 0.0)
        } else {
            let b = d1.dot(&d2);
            let denom = a * e - b * b;
            let mut s = if denom != 0.0 {
                ((b * f - c * e) / denom).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let mut t = (b * s + f) / e;
            if t < 0.0 {
                t = 0.0;
                s = (-c / a).clamp(0.0, 1.0);
            } else if t > 1.0 {
                t = 1.0;
                s = ((b - c) / a).clamp(0.0, 1.0);
            }
            (s, t)
        }
    };

    let c1 = p1 + d1 * s;
    let c2 = p2 + d2 * t;
    (c1, c2, (c1 - c2).norm())
}

fn segment_distance(p1: Vector<Real>, q1: Vector<Real>, p2: Vector<Real>, q2: Vector<Real>) -> f32 {
    segment_closest_points(p1, q1, p2, q2).2
}

pub struct ArticulatedRig {
    pub bodies: [RigidBodyHandle; 11],
    pub colliders: [ColliderHandle; 11],
    /// Toes of both feet, which catch on obstacles right before a collision. Off otherwise: the
    /// feet stand and run on the ends of the shins.
    pub toes: [ColliderHandle; 2],
    pub joints: RigJoints,
}

pub struct RigJoints {
    pub spine: ImpulseJointHandle,
    pub neck: ImpulseJointHandle,
    pub l_shoulder: ImpulseJointHandle,
    pub l_elbow: ImpulseJointHandle,
    pub r_shoulder: ImpulseJointHandle,
    pub r_elbow: ImpulseJointHandle,
    pub l_hip: ImpulseJointHandle,
    pub l_knee: ImpulseJointHandle,
    pub r_hip: ImpulseJointHandle,
    pub r_knee: ImpulseJointHandle,
}

/// Rendered ground-contact hand lock used during cartwheels and hand-plants so planted palms stay
/// flat against the floor without sliding until they genuinely take off again.
#[derive(Debug, Clone, Copy)]
pub(crate) struct GroundHand {
    pub at: [f32; 3],
    pub fingers: [f32; 3],
    pub weight: f32,
    pub planted: bool,
    pub lifting: bool,
    /// Out of a run: the place on the floor that the arm reaches for, all the way down.
    pub spot: [f32; 3],
}

/// High-level movement mode currently governing the character.
///
/// Derived directly from the active subsystem state machines so callers can inspect the
/// current mode without duplicating multi-field timer negation chains.
///
/// Note: `WallKickPhase::Approach` is an airborne readiness cue rather than a committed
/// wall-kick sequence, so `ActionMode::WallKick` is only reported once the foot actually
/// plants or extends (`WallKickState::in_sequence()`). Similarly, an unqueued post-cartwheel
/// `CartwheelPhase::ReboundWindow` allows normal grounded running and therefore does not
/// shadow `Grounded`/`Airborne`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ActionMode {
    Fall(crate::falling::FallPhase),
    TrickProgram,
    Vault(crate::vault::VaultPhase),
    SafetyRoll,
    Cartwheel(CartwheelPhase),
    WallKick(WallKickPhase),
    PushOff(PushPhase),
    Airborne,
    Grounded,
}

/// Foot-planner, turn-banking, sole-hold, and rendered ground-hand adapter state carried
/// alongside the physics world.
///
/// Primarily drives visual foot planting, curve banking, sole flatness, and palm ground-IK
/// in `character.rs` and `get_up.rs`. Note that `foot_lock*` and `visible_bank` are also
/// read by `steps.rs`, `walls.rs`, `collisions.rs`, `move_edits.rs`, `posture_authority`,
/// and `compute_telemetry` (step floor height) so locomotion transitions stay synchronized
/// with the visible stride.
/// Maximum simulation-time full-body pose snapshots retained for curved 21-bone skinned-mesh smearing.
pub const SMEAR_HISTORY_CAP: usize = 24;

/// Full-body world-space snapshot of all 11 articulated physics bodies plus foot-lock & planted
/// contact flags, used to derive exact relative past-pose transforms (`W_past * W_now^-1`) for
/// every bone on the skinned character mesh (legs, arms, torso, pelvis, head & hair).
#[derive(Debug, Clone, Copy)]
pub struct BodyPoseSnapshot {
    pub sim_time: f32,
    /// World poses in `BodyPart::ALL` order.
    pub parts: [PartPose; 11],
    /// Visual foot-lock overrides `[left, right]` as `(hip, knee, ankle, weight)` while running.
    pub leg_override: [([f32; 3], [f32; 3], [f32; 3], f32); 2],
    /// Planted surface flags `[left_arm, right_arm, left_leg, right_leg]`.
    pub planted: [bool; 4],
    /// True while knocked down / lying on the ground (suppresses hero motion smears).
    pub is_down: bool,
}

impl Default for BodyPoseSnapshot {
    fn default() -> Self {
        Self {
            sim_time: 0.0,
            parts: [PartPose {
                translation: [0.0; 3],
                rotation: [0.0, 0.0, 0.0, 1.0],
            }; 11],
            leg_override: [([0.0; 3], [0.0; 3], [0.0; 3], 0.0); 2],
            planted: [true; 4],
            is_down: false,
        }
    }
}

/// Chronological ring buffer of recent full-body poses (newest at `len - 1`).
#[derive(Debug, Clone)]
pub struct FullBodySmearHistory {
    pub samples: [BodyPoseSnapshot; SMEAR_HISTORY_CAP],
    pub len: usize,
}

impl Default for FullBodySmearHistory {
    fn default() -> Self {
        Self {
            samples: [BodyPoseSnapshot::default(); SMEAR_HISTORY_CAP],
            len: 0,
        }
    }
}

impl FullBodySmearHistory {
    pub fn clear(&mut self) {
        self.len = 0;
    }

    pub fn push(&mut self, sample: BodyPoseSnapshot) {
        if self.len < SMEAR_HISTORY_CAP {
            self.samples[self.len] = sample;
            self.len += 1;
        } else {
            self.samples.copy_within(1..SMEAR_HISTORY_CAP, 0);
            self.samples[SMEAR_HISTORY_CAP - 1] = sample;
        }
    }

    pub fn latest(&self) -> Option<&BodyPoseSnapshot> {
        if self.len == 0 {
            None
        } else {
            Some(&self.samples[self.len - 1])
        }
    }

    /// Interpolates a full-body snapshot at `latest.sim_time - age` seconds ago for
    /// frame-rate-independent and slow-motion-consistent curved Bezier smearing.
    pub fn sample_at_age(&self, age: f32) -> Option<BodyPoseSnapshot> {
        if self.len == 0 {
            return None;
        }
        let newest = self.samples[self.len - 1];
        let target_t = newest.sim_time - age.max(0.0);
        if self.len == 1 || target_t <= self.samples[0].sim_time {
            return Some(self.samples[0]);
        }
        if target_t >= newest.sim_time {
            return Some(newest);
        }
        for i in (0..(self.len - 1)).rev() {
            let a = self.samples[i];
            let b = self.samples[i + 1];
            if target_t >= a.sim_time && target_t <= b.sim_time {
                let span = (b.sim_time - a.sim_time).max(1e-5);
                let u = ((target_t - a.sim_time) / span).clamp(0.0, 1.0);
                return Some(Self::lerp_snapshot(&a, &b, u));
            }
        }
        Some(self.samples[0])
    }

    fn lerp_snapshot(a: &BodyPoseSnapshot, b: &BodyPoseSnapshot, u: f32) -> BodyPoseSnapshot {
        let lerp3 = |p: [f32; 3], q: [f32; 3]| -> [f32; 3] {
            [
                p[0] + (q[0] - p[0]) * u,
                p[1] + (q[1] - p[1]) * u,
                p[2] + (q[2] - p[2]) * u,
            ]
        };
        let mut parts = a.parts;
        for k in 0..11 {
            let qa = bevy::math::Quat::from_xyzw(
                a.parts[k].rotation[0],
                a.parts[k].rotation[1],
                a.parts[k].rotation[2],
                a.parts[k].rotation[3],
            )
            .normalize();
            let qb = bevy::math::Quat::from_xyzw(
                b.parts[k].rotation[0],
                b.parts[k].rotation[1],
                b.parts[k].rotation[2],
                b.parts[k].rotation[3],
            )
            .normalize();
            let q = qa.slerp(qb, u).normalize();
            parts[k] = PartPose {
                translation: lerp3(a.parts[k].translation, b.parts[k].translation),
                rotation: [q.x, q.y, q.z, q.w],
            };
        }
        let mut leg_override = a.leg_override;
        for s in 0..2 {
            leg_override[s] = (
                lerp3(a.leg_override[s].0, b.leg_override[s].0),
                lerp3(a.leg_override[s].1, b.leg_override[s].1),
                lerp3(a.leg_override[s].2, b.leg_override[s].2),
                a.leg_override[s].3 + (b.leg_override[s].3 - a.leg_override[s].3) * u,
            );
        }
        BodyPoseSnapshot {
            sim_time: a.sim_time + (b.sim_time - a.sim_time) * u,
            parts,
            leg_override,
            planted: if u > 0.5 { b.planted } else { a.planted },
            is_down: a.is_down || b.is_down,
        }
    }
}

#[derive(Debug, Clone)]
pub struct VisualState {
    /// How far the visible body leans into the current turn as one line from the planted foot
    /// to the head (rad, positive = leaning left): `atan(v * turn_rate / g)`.
    pub visible_bank: f32,
    /// How far the facing is turned to the left of the direction of travel (rad), smoothed.
    pub travel_lead: f32,
    /// Seconds left in which the visible feet of a trick are held to the floor they are close to.
    pub(crate) sole_hold: f32,
    /// Per-leg smoothed floor-clearance lift (m) used by `stand_on_the_soles`.
    pub(crate) sole_lift: [f32; 2],
    /// Visual foot locking for the rendered legs (issue #1). Updated every `step`.
    pub foot_lock: crate::foot_lock::FootLockSolver,
    /// Turns visual foot locking on or off.
    pub foot_lock_enabled: bool,
    /// Seconds the visual foot planner keeps running after the body last counted as settled running.
    pub foot_lock_grace: f32,
    /// Floor under the last planned step, from the hips (m).
    foot_lock_floor: f32,
    /// Height of the floor in the last step (m).
    pub(crate) foot_lock_ground: f32,
    /// Rendered ground-hand locks `[left, right]` keeping planted palms flat and stationary until takeoff.
    pub(crate) ground_hands: [Option<GroundHand>; 2],
    /// Prevents a hand that has already lifted off in the current cartwheel from re-latching while rising.
    pub(crate) ground_hand_released: [bool; 2],
    /// Smooth rendered pelvis drop (m) while hands are planted so glTF arms reach the floor cleanly.
    pub(crate) ground_hand_drop: f32,
    /// Rate-limited rendered wrist orientations `[left, right]` during hand-plant approach/release.
    pub(crate) ground_hand_rot: [Option<[f32; 4]>; 2],
    /// Optional visual wrist pitch offsets `[left, right]` (rad) from move edits or trick programs.
    pub(crate) trick_wrist_pitch: [f32; 2],
    /// Optional visual ankle/toe pitch offsets `[left, right]` (rad) from move edits or trick programs.
    pub(crate) trick_ankle_pitch: [f32; 2],
    /// Cumulative simulation clock (seconds) for read-only visual smear pose timestamps.
    pub sim_time: f32,
    /// Full-body 11-part pose history driving 21-bone opaque drybrush skinned-mesh smearing.
    pub smear_history: FullBodySmearHistory,
}

impl Default for VisualState {
    fn default() -> Self {
        Self {
            visible_bank: 0.0,
            travel_lead: 0.0,
            sole_hold: 0.0,
            sole_lift: [0.0; 2],
            foot_lock: crate::foot_lock::FootLockSolver::default(),
            foot_lock_enabled: true,
            foot_lock_grace: 0.0,
            foot_lock_floor: -0.94,
            foot_lock_ground: 0.0,
            ground_hands: [None; 2],
            ground_hand_released: [false; 2],
            ground_hand_drop: 0.0,
            ground_hand_rot: [None; 2],
            trick_wrist_pitch: [0.0; 2],
            trick_ankle_pitch: [0.0; 2],
            sim_time: 0.0,
            smear_history: FullBodySmearHistory::default(),
        }
    }
}

pub struct ParkourWorld {
    pub rigid_body_set: RigidBodySet,
    pub collider_set: ColliderSet,
    pub gravity: Vector<Real>,
    pub integration_parameters: IntegrationParameters,
    pub physics_pipeline: PhysicsPipeline,
    pub island_manager: IslandManager,
    pub broad_phase: DefaultBroadPhase,
    pub narrow_phase: NarrowPhase,
    pub impulse_joint_set: ImpulseJointSet,
    pub multibody_joint_set: MultibodyJointSet,
    pub ccd_solver: CCDSolver,
    pub query_pipeline: QueryPipeline,
    pub rig: ArticulatedRig,
    /// Per-body-part subconscious dominance weights (head > pelvis > torso > legs > arms)
    pub subconscious: SubconsciousWeights,
    /// Human anatomical range-of-motion limits enforced on every joint
    pub joint_limits: AnatomicalJointLimits,
    pub sim_time: f32,
    pub gait_phase: f32,
    /// Smoothly blended locomotion intensity in `[0.0, 1.0]` for idle <-> walk <-> sprint transitions
    pub run_blend: f32,
    /// Persistent character heading yaw (radians; 0 = -Z, +PI/2 = -X, -PI/2 = +X)
    pub facing_yaw: f32,
    /// Signed yaw turn rate (rad/s) for natural turn banking and gaze anticipation
    pub turn_rate: f32,
    /// Smoothed bank into the current turn (rad, positive = turning left): the lean that the
    /// sideways acceleration of the turn calls for.
    pub turn_lean: f32,
    /// Smooth landing shock-absorption crouch intensity `[0..1]`
    pub landing_crouch: f32,
    /// True while airborne in a trick (real spin, inversion, hand-plant or wall-kick) until touchdown
    pub trick_flight: bool,
    /// Decaying trick-landing posture intensity `[0..1]` (forward spine bend + downward gaze)
    pub trick_landing: f32,
    pub prev_feet_grounded: bool,
    pub prev_push_off: bool,
    pub foot_push_cooldown: f32,
    pub vault_cooldown: f32,
    /// Cartwheel & Cart-Full controller (`crate::cartwheel`).
    pub cartwheel: CartwheelState,
    /// Airborne wall-kick controller (`crate::wall_kick`).
    pub wall_kick: WallKickState,
    /// Parkour Forward Safety Roll controller (`crate::safety_roll`).
    pub safety_roll: SafetyRollState,
    /// Foot-planner, turn-banking, sole-hold, and rendered ground-hand adapter state.
    pub visual: VisualState,
    /// Tracks whether the character recently tucked while airborne for conservation of momentum
    pub prev_tucked: bool,
    /// Decaying physical wind-up energy from recent limb inputs
    pub momentum: LimbMomentum,
    /// Active smooth ground/hand push-off drive (eliminates 1-frame velocity teleports)
    pub takeoff_drive: TakeoffDrive,
    /// Foot push-off: coil, extension against the ground, free flight
    pub push: crate::push_off::PushOff,
    /// The front or back flip under way (flip_form.rs).
    pub flip: crate::flip_form::FlipForm,
    /// The corkscrew under way (corkscrew_form.rs).
    pub(crate) corkscrew: crate::corkscrew_form::Corkscrew,
    /// The butterfly twist under way (butterfly_form.rs).
    pub(crate) butterfly: crate::butterfly_form::Butterfly,
    /// Previously applied joint targets for smooth slew-rate blending across conscious/subconscious transitions
    pub prev_pose: Option<crate::subconscious::CoordinatedPoseTargets>,
    /// Per-step tactile event flags pulsed on vault, roll, wall-kick, or touchdown
    pub step_vaulted: bool,
    pub step_cleared: bool,
    pub step_rolled: bool,
    pub step_wall_kicked: bool,
    pub step_landed_speed: f32,
    /// Vault over an obstacle: run-up, push of a leg, push of the hand
    pub vault: crate::vault::Vault,
    /// The side flip under way, and how the body moves in one (side_flip.rs).
    pub side_flip: crate::side_flip::SideFlip,
    pub side_style: crate::side_flip::SideStyle,
    pub kick_style: crate::wall_kick::KickStyle,
    /// Seconds until a vault in the air comes down (0 when there is none)
    pub speed_vault_timer: f32,
    /// Smoothly blended grounded tuck / crouch intensity `[0..1]` when holding Shift on the ground
    pub ground_tuck: f32,
    /// True once real takeoff angular momentum has been latched upon entering free fall
    pub air_momentum_latched: bool,
    /// Magnitude of conserved whole-body angular momentum ||L_CoM|| captured at takeoff (kg*m^2/s)
    pub air_conserved_l_mag: f32,
    /// Initial takeoff whole-body angular speed magnitude ||omega_0|| captured at takeoff (rad/s)
    pub air_conserved_omega_mag: f32,
    /// Total external support force (x, y, z in N) applied to pelvis + torso by grounded
    /// locomotion support during the last substep. Zero when no support was applied.
    pub ground_assist_force: [f32; 3],
    /// Mocap reference gait cycle the legs and arms track while running (issue #1). `None` keeps
    /// the procedural sine gait.
    pub run_reference: Option<crate::mocap_reference::RunCycle>,
    /// Hand edits added to the motion (`assets/motion/run_edits.csv`).
    pub run_edits: crate::motion_edits::RunEdits,
    /// The jump, trick or other single move under way, for the edits.
    pub move_clock: crate::move_edits::MoveClock,
    /// The body goes down sideways onto its hands for a cartwheel.
    cartwheeling: bool,
    /// Running support / propulsion / friction knobs (issue #1).
    pub locomotion_tuning: LocomotionTuning,
    /// Seconds of uninterrupted plain grounded running (no jumps, tricks, landings). The mocap
    /// reference is a steady-state cycle, so it only fades in once a run has settled.
    pub steady_run_time: f32,
    /// How long a run has been off the ground without a jump (a bounce in a hard cut) (s).
    pub run_bounce_time: f32,
    /// Running: should both feet leave the floor now, it is the flight between two steps.
    pub between_steps: bool,
    /// The run holds the body in such a flight as it does on the ground.
    pub run_holds: bool,
    /// How strongly the subconscious holds each body part to its pose targets over physics
    /// (`crate::posture`). Updated every `step`.
    pub posture_authority: crate::posture::PostureAuthority,
    /// Upper bound `[0, 1]` on how familiar the current motion counts as. Systems that hand the
    /// body to physics (a stumble or a fall) lower it each step they need; it resets to 1 after
    /// every `step`.
    pub familiar_motion_cap: f32,
    stepped_off: bool,
    /// A step up or down that a walker sees and takes (`crate::steps`).
    pub(crate) steps: [Option<ColliderHandle>; 2],
    /// Horizontal speed held over about a stride (m/s). Choosing between the mocap and the
    /// procedural gait by it (rather than by the speed of the moment, which rises and falls
    /// within every step) keeps the blend from flickering step to step.
    pub gait_speed: f32,
    /// Bracing, impact and getting up. While a fall runs it replaces the limb controls.
    pub fall: crate::falling::FallState,
    /// The fight for balance after a shaky landing, while one runs.
    pub recovery: crate::balance::Recovery,
    /// How practised the character is (0 to 100, the trick detector's experience). Experience
    /// keeps a body calmer in the air and saves shakier landings.
    pub experience: f32,
    /// Running into things: hands up in time, and what a hit does to balance.
    pub collisions: crate::collisions::Collisions,
    /// Walking or running up to a wall: hands on it, or along it.
    pub walls: crate::walls::Walls,
    /// The recording that brings the character back to its feet, while one plays.
    pub get_up: Option<crate::get_up::GetUp>,
    /// Data-driven multi-phase physics trick executor (`src/trick_program.rs`).
    pub trick_program: crate::trick_program::TrickProgramRunner,
}

/// Knobs for how much of grounded running the legs do versus external support forces (issue #1).
/// Defaults reproduce the original behavior.
#[derive(Debug, Clone, Copy)]
pub struct LocomotionTuning {
    /// Shin friction while running (the original lowers it to avoid shin drag).
    pub run_shin_friction: f32,
    /// Scale on the external vertical support force while running.
    pub run_support_scale: f32,
    /// Scale on the external horizontal velocity-tracking force while running.
    pub run_propulsion_scale: f32,
    /// Horizontal speed (m/s) up to which the mocap reference fully drives the gait, and the
    /// speed by which it has faded out to the procedural gait. The current clip is a jog.
    pub reference_full_speed: f32,
    pub reference_fade_speed: f32,
}

impl Default for LocomotionTuning {
    fn default() -> Self {
        Self {
            run_shin_friction: 0.03,
            run_support_scale: 1.0,
            run_propulsion_scale: 1.0,
            reference_full_speed: 1.9,
            reference_fade_speed: 2.7,
        }
    }
}

/// Hip-joint-to-foot length of the ragdoll leg (m), used to scale mocap stride length.
pub const RAGDOLL_LEG_LENGTH: f32 = 0.87;

impl ParkourWorld {
    /// Returns the single highest-precedence movement mode currently governing the character.
    pub fn action_mode(&self, telem: &PhysicsTelemetry) -> ActionMode {
        if self.fall.phase != crate::falling::FallPhase::None {
            ActionMode::Fall(self.fall.phase)
        } else if self.trick_program.is_active() {
            ActionMode::TrickProgram
        } else if self.vault.is_active() {
            ActionMode::Vault(self.vault.phase)
        } else if self.safety_roll.is_active() {
            ActionMode::SafetyRoll
        } else if self.cartwheel.is_supported()
            || (self.cartwheel.rebound_timer > 0.0 && self.cartwheel.rebound_queued)
        {
            ActionMode::Cartwheel(self.cartwheel.phase())
        } else if self.wall_kick.in_sequence() {
            ActionMode::WallKick(self.wall_kick.phase())
        } else if self.push.phase != PushPhase::Idle {
            ActionMode::PushOff(self.push.phase)
        } else if !telem.feet_grounded && !telem.hands_grounded {
            ActionMode::Airborne
        } else {
            ActionMode::Grounded
        }
    }

    pub fn new() -> Self {
        crate::get_up::load();
        Self::new_at(vector![0.0, 0.94, 0.0])
    }

    /// Spawns the warehouse and humanoid rig with Pelvis centered at `origin`.
    pub fn new_at(origin: Vector<Real>) -> Self {
        Self::new_in(origin, false)
    }

    /// Spawns the humanoid on an empty 400 m x 400 m floor (no walls or obstacles), for long
    /// steady-state locomotion measurements such as the gait report.
    pub fn new_runway_at(origin: Vector<Real>) -> Self {
        Self::new_in(origin, true)
    }

    fn new_in(origin: Vector<Real>, runway: bool) -> Self {
        let mut rigid_body_set = RigidBodySet::new();
        let mut collider_set = ColliderSet::new();
        let mut impulse_joint_set = ImpulseJointSet::new();

        if runway {
            let floor = ColliderBuilder::cuboid(200.0, 0.5, 200.0)
                .translation(vector![0.0, -0.5, 0.0])
                .friction(1.1)
                .restitution(0.0)
                .collision_groups(InteractionGroups::new(Group::GROUP_2, Group::ALL))
                .build();
            collider_set.insert(floor);
        } else {
            // Build Central Main Hall colliders first so humanoid limb handles remain stable
            Self::build_core_environment_colliders(&mut collider_set);
        }

        let joint_limits = AnatomicalJointLimits::default();

        // Spawn articulated humanoid at natural standing leg length (0.94m above surface)
        let rig = Self::spawn_humanoid(
            &mut rigid_body_set,
            &mut collider_set,
            &mut impulse_joint_set,
            origin,
            &joint_limits,
        );

        if !runway {
            // Append the 8 surrounding warehouse wings (outer walls, floor slabs, mezzanine, containers, ramps, silos)
            Self::build_outer_warehouse_colliders(&mut collider_set);
        }

        let mut integration_parameters = IntegrationParameters::default();
        integration_parameters.dt = 1.0 / 120.0;

        let mut query_pipeline = QueryPipeline::new();
        query_pipeline.update(&collider_set);

        Self {
            rigid_body_set,
            collider_set,
            gravity: vector![0.0, -14.5, 0.0],
            integration_parameters,
            physics_pipeline: PhysicsPipeline::new(),
            island_manager: IslandManager::new(),
            broad_phase: DefaultBroadPhase::new(),
            narrow_phase: NarrowPhase::new(),
            impulse_joint_set,
            multibody_joint_set: MultibodyJointSet::new(),
            ccd_solver: CCDSolver::new(),
            query_pipeline,
            rig,
            subconscious: SubconsciousWeights::default(),
            joint_limits,
            sim_time: 0.0,
            gait_phase: 0.0,
            run_blend: 0.0,
            facing_yaw: 0.0,
            turn_rate: 0.0,
            turn_lean: 0.0,
            landing_crouch: 0.0,
            trick_flight: false,
            trick_landing: 0.0,
            prev_feet_grounded: true,
            prev_push_off: false,
            foot_push_cooldown: 0.0,
            vault_cooldown: 0.0,
            cartwheel: CartwheelState::default(),
            wall_kick: WallKickState::default(),
            safety_roll: SafetyRollState::default(),
            visual: VisualState::default(),
            prev_tucked: false,
            momentum: LimbMomentum::default(),
            takeoff_drive: TakeoffDrive::default(),
            push: crate::push_off::PushOff::default(),
            flip: crate::flip_form::FlipForm::default(),
            corkscrew: Default::default(),
            butterfly: Default::default(),
            prev_pose: None,
            step_vaulted: false,
            step_cleared: false,
            vault: crate::vault::Vault::default(),
            side_flip: crate::side_flip::SideFlip::default(),
            side_style: crate::side_flip::SideStyle::default(),
            kick_style: crate::wall_kick::KickStyle::default(),
            step_rolled: false,
            step_wall_kicked: false,
            step_landed_speed: 0.0,
            speed_vault_timer: 0.0,
            ground_tuck: 0.0,
            air_momentum_latched: false,
            air_conserved_l_mag: 0.0,
            air_conserved_omega_mag: 0.0,
            ground_assist_force: [0.0; 3],
            run_reference: crate::mocap_reference::NEUTRAL_RUN_CSV
                .and_then(|csv| crate::mocap_reference::RunCycle::parse(csv).ok()),
            locomotion_tuning: LocomotionTuning::default(),
            steady_run_time: 0.0,
            run_bounce_time: 0.0,
            between_steps: false,
            run_holds: false,
            run_edits: crate::motion_edits::RunEdits::shipped().clone(),
            move_clock: Default::default(),
            cartwheeling: false,
            posture_authority: crate::posture::PostureAuthority::default(),
            familiar_motion_cap: 1.0,
            stepped_off: false,
            steps: [None; 2],
            gait_speed: 0.0,
            fall: crate::falling::FallState::default(),
            recovery: crate::balance::Recovery::default(),
            experience: 55.0,
            collisions: crate::collisions::Collisions::default(),
            walls: crate::walls::Walls::default(),
            get_up: None,
            trick_program: crate::trick_program::TrickProgramRunner::default(),
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new();
    }

    /// Swaps the empty runway for the warehouse, with the body set down unchanged so that the
    /// pelvis is over `(x, z)`.
    pub(crate) fn move_to_warehouse(&mut self, [x, z]: [f32; 2]) {
        let floor: Vec<_> =
            self.collider_set.iter().filter(|(_, c)| c.parent().is_none()).map(|(h, _)| h).collect();
        for h in floor {
            self.collider_set.remove(h, &mut self.island_manager, &mut self.rigid_body_set, true);
        }
        Self::build_environment_colliders(&mut self.collider_set);
        let from = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().translation.vector;
        let shift = vector![x - from.x, 0.0, z - from.z];
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            let t = rb.position().translation.vector + shift;
            rb.set_translation(t, true);
        }
        self.rigid_body_set.propagate_modified_body_positions_to_colliders(&mut self.collider_set);
        self.query_pipeline.update(&self.collider_set);
        self.visual.foot_lock.reset();
    }

    fn build_environment_colliders(collider_set: &mut ColliderSet) {
        Self::build_core_environment_colliders(collider_set);
        Self::build_outer_warehouse_colliders(collider_set);
    }

    fn build_core_environment_colliders(collider_set: &mut ColliderSet) {
        // Static environment uses GROUP_2 so raycasts can query environment cleanly while excluding character (GROUP_1).
        let env_groups = InteractionGroups::new(Group::GROUP_2, Group::ALL);

        // Exact original Central Hall floor slab (x in [-30,+30], z in [-30,+30], top y = 0.0)
        // kept verbatim in slot 0 so Central Hall contacts & motion-guard baselines stay deterministic.
        let floor = ColliderBuilder::cuboid(30.0, 0.5, 30.0)
            .translation(vector![0.0, -0.5, 0.0])
            .friction(1.1)
            .restitution(0.0)
            .collision_groups(env_groups)
            .build();
        collider_set.insert(floor);

        // Parkour vault crate (Central Main Hall left side, top at y = 1.10m)
        let vault1 = ColliderBuilder::cuboid(1.4, 0.55, 0.9)
            .translation(vector![-5.5, 0.55, -2.0])
            .friction(1.05)
            .restitution(0.0)
            .collision_groups(env_groups)
            .build();
        collider_set.insert(vault1);

        // Angled launch kicker ramp (left-back parkour flow line: rises toward -Z from z=-8.8 to z=-12.0, top y=1.02m)
        let ramp_pitch = 18.5_f32.to_radians();
        let kicker_slope = ColliderBuilder::cuboid(1.4, 0.12, 1.72)
            .position(Isometry::from_parts(
                Translation::new(-5.6, 0.42, -10.45),
                Rotation::from_axis_angle(&Vector::x_axis(), ramp_pitch),
            ))
            .friction(0.95)
            .restitution(0.0)
            .collision_groups(env_groups)
            .build();
        collider_set.insert(kicker_slope);
        let kicker_back = ColliderBuilder::cuboid(1.4, 0.46, 0.25)
            .translation(vector![-5.6, 0.46, -12.02])
            .friction(1.0)
            .restitution(0.0)
            .collision_groups(env_groups)
            .build();
        collider_set.insert(kicker_back);

        // Parkour red shipping container platform (Central Main Hall right side, top at y = 1.50m)
        let platform = ColliderBuilder::cuboid(2.2, 0.75, 2.2)
            .translation(vector![6.0, 0.75, -3.5])
            .friction(1.05)
            .restitution(0.0)
            .collision_groups(env_groups)
            .build();
        collider_set.insert(platform);

        // Step-up concrete block flush against -Z back face of red shipping container (top at y = 0.72m)
        let step_block = ColliderBuilder::cuboid(1.1, 0.36, 0.55)
            .translation(vector![6.0, 0.36, -6.25])
            .friction(1.05)
            .restitution(0.0)
            .collision_groups(env_groups)
            .build();
        collider_set.insert(step_block);

        // Low steel parkour speed-vault rail (right-front lane, top at y = 0.96m)
        let vault_rail = ColliderBuilder::cuboid(1.4, 0.48, 0.14)
            .translation(vector![5.4, 0.48, 2.6])
            .friction(0.95)
            .restitution(0.0)
            .collision_groups(env_groups)
            .build();
        collider_set.insert(vault_rail);

        // Concrete machinery plinth / balance ledge (back center, top at y = 0.70m)
        let ledge = ColliderBuilder::cuboid(3.5, 0.35, 0.7)
            .translation(vector![0.0, 0.35, -13.0])
            .friction(1.05)
            .restitution(0.0)
            .collision_groups(env_groups)
            .build();
        collider_set.insert(ledge);

        // Central Main Hall barrels and pallets, where `environment.rs` draws them.
        for (x, z, _) in crate::environment::BARREL_SPOTS {
            collider_set.insert(
                ColliderBuilder::cylinder(0.46, 0.30)
                    .translation(vector![x, 0.46, z])
                    .friction(0.6)
                    .restitution(0.0)
                    .collision_groups(env_groups)
                    .build(),
            );
        }
        for (x, y, z, yaw) in crate::environment::pallets() {
            collider_set.insert(
                ColliderBuilder::cuboid(0.625, 0.07, 0.525)
                    .position(Isometry::from_parts(
                        Translation::new(x, y, z),
                        Rotation::from_axis_angle(&Vector::y_axis(), yaw),
                    ))
                    .friction(0.9)
                    .restitution(0.0)
                    .collision_groups(env_groups)
                    .build(),
            );
        }

        let insert_solid_box = |collider_set: &mut ColliderSet, b: crate::environment::SolidBox| {
            let rot = Rotation::from_axis_angle(&Vector::y_axis(), b.yaw)
                * Rotation::from_axis_angle(&Vector::x_axis(), b.pitch);
            collider_set.insert(
                ColliderBuilder::cuboid(b.size[0] * 0.5, b.size[1] * 0.5, b.size[2] * 0.5)
                    .position(Isometry::from_parts(
                        Translation::new(b.center[0], b.center[1], b.center[2]),
                        rot,
                    ))
                    .friction(b.friction)
                    .restitution(0.0)
                    .collision_groups(env_groups)
                    .build(),
            );
        };

        // Insert the first 4 core partition walls before the 12 core columns (exact 35-collider
        // pre-humanoid handle layout matching original single-hall warehouse for Rapier determinism).
        let core_walls = crate::environment::core_partition_walls();
        for &b in core_walls.iter().take(4) {
            insert_solid_box(collider_set, b);
        }

        // Structural steel I-beam columns along both sides of Central Main Hall (exact match with environment.rs)
        for i in 0..6 {
            let z = 3.0 - i as f32 * 4.6;
            for cx in [-9.6_f32, 9.6] {
                let col = ColliderBuilder::cuboid(0.21, 5.8, 0.21)
                    .translation(vector![cx, 5.8, z])
                    .friction(0.35)
                    .restitution(0.0)
                    .collision_groups(env_groups)
                    .build();
                collider_set.insert(col);
            }
        }
    }

    fn build_outer_warehouse_colliders(collider_set: &mut ColliderSet) {
        let env_groups = InteractionGroups::new(Group::GROUP_2, Group::ALL);
        let insert_solid_box = |collider_set: &mut ColliderSet, b: crate::environment::SolidBox| {
            let rot = Rotation::from_axis_angle(&Vector::y_axis(), b.yaw)
                * Rotation::from_axis_angle(&Vector::x_axis(), b.pitch);
            collider_set.insert(
                ColliderBuilder::cuboid(b.size[0] * 0.5, b.size[1] * 0.5, b.size[2] * 0.5)
                    .position(Isometry::from_parts(
                        Translation::new(b.center[0], b.center[1], b.center[2]),
                        rot,
                    ))
                    .friction(b.friction)
                    .restitution(0.0)
                    .collision_groups(env_groups)
                    .build(),
            );
        };

        for &b in crate::environment::core_partition_walls().iter().skip(4) {
            insert_solid_box(collider_set, b);
        }
        for b in crate::environment::outer_perimeter_walls() {
            insert_solid_box(collider_set, b);
        }
        for b in crate::environment::wing_columns() {
            insert_solid_box(collider_set, b);
        }
        for b in crate::environment::complex_parkour_solids() {
            insert_solid_box(collider_set, b);
        }
        for c in crate::environment::complex_cylinders() {
            collider_set.insert(
                ColliderBuilder::cylinder(c.height * 0.5, c.radius)
                    .translation(vector![c.center[0], c.center[1], c.center[2]])
                    .friction(c.friction)
                    .restitution(0.0)
                    .collision_groups(env_groups)
                    .build(),
            );
        }
        // Flush non-overlapping outer wing floor slabs extending coverage to [-45,+45] x [-63,+30]
        for (cx, cz, hx, hz) in [
            (0.0_f32, -46.5_f32, 45.0_f32, 16.5_f32), // North Wing (z in [-63, -30])
            (-37.5, 0.0, 7.5, 30.0),                  // West Outer Strip (x in [-45, -30])
            (37.5, 0.0, 7.5, 30.0),                   // East Outer Strip (x in [+30, +45])
        ] {
            collider_set.insert(
                ColliderBuilder::cuboid(hx, 0.5, hz)
                    .translation(vector![cx, -0.5, cz])
                    .friction(1.1)
                    .restitution(0.0)
                    .collision_groups(env_groups)
                    .build(),
            );
        }
    }

    fn spawn_humanoid(
        bodies: &mut RigidBodySet,
        colliders: &mut ColliderSet,
        joints: &mut ImpulseJointSet,
        origin: Vector<Real>,
        limits: &AnatomicalJointLimits,
    ) -> ArticulatedRig {
        // Collision group: all character limbs share group 1 and do NOT collide with each other,
        // only with environment (group 0xFFFF_FFFE).
        let char_groups = InteractionGroups::new(Group::GROUP_1, Group::ALL ^ Group::GROUP_1);

        let make_part = |bodies: &mut RigidBodySet,
                         colliders: &mut ColliderSet,
                         offset: Vector<Real>,
                         shape: SharedShape,
                         mass: f32,
                         lin_damp: f32,
                         ang_damp: f32| {
            let rb = RigidBodyBuilder::dynamic()
                .translation(origin + offset)
                .linear_damping(lin_damp)
                .angular_damping(ang_damp)
                .can_sleep(false)
                .build();
            let h = bodies.insert(rb);
            let col = ColliderBuilder::new(shape)
                .mass(mass)
                .friction(1.1)
                .restitution(0.0)
                .collision_groups(char_groups)
                .active_hooks(ActiveHooks::FILTER_CONTACT_PAIRS)
                .build();
            let ch = colliders.insert_with_parent(col, h, bodies);
            (h, ch)
        };

        // 0: Pelvis (center of mass anchor)
        let (pelvis, pelvis_c) = make_part(
            bodies,
            colliders,
            vector![0.0, 0.0, 0.0],
            SharedShape::cuboid(0.16, 0.10, 0.11),
            14.0,
            0.08,
            0.12,
        );
        // 1: Torso
        let (torso, torso_c) = make_part(
            bodies,
            colliders,
            vector![0.0, 0.30, 0.0],
            SharedShape::cuboid(0.18, 0.21, 0.12),
            18.0,
            0.08,
            0.12,
        );
        // 2: Head
        let (head, head_c) = make_part(
            bodies,
            colliders,
            vector![0.0, 0.65, 0.0],
            SharedShape::ball(0.12),
            4.5,
            0.1,
            0.2,
        );
        // 3-4: Left Arm
        let (l_uarm, l_uarm_c) = make_part(
            bodies,
            colliders,
            vector![-0.27, 0.34, 0.0],
            SharedShape::capsule_y(0.11, 0.055),
            2.2,
            0.1,
            0.2,
        );
        let (l_farm, l_farm_c) = make_part(
            bodies,
            colliders,
            vector![-0.27, 0.06, 0.0],
            SharedShape::capsule_y(0.12, 0.05),
            1.8,
            0.1,
            0.2,
        );
        // 5-6: Right Arm
        let (r_uarm, r_uarm_c) = make_part(
            bodies,
            colliders,
            vector![0.27, 0.34, 0.0],
            SharedShape::capsule_y(0.11, 0.055),
            2.2,
            0.1,
            0.2,
        );
        let (r_farm, r_farm_c) = make_part(
            bodies,
            colliders,
            vector![0.27, 0.06, 0.0],
            SharedShape::capsule_y(0.12, 0.05),
            1.8,
            0.1,
            0.2,
        );
        // 7-8: Left Leg
        let (l_thigh, l_thigh_c) = make_part(
            bodies,
            colliders,
            vector![-0.11, -0.28, 0.0],
            SharedShape::capsule_y(0.16, 0.07),
            5.5,
            0.08,
            0.15,
        );
        let (l_shin, l_shin_c) = make_part(
            bodies,
            colliders,
            vector![-0.11, -0.72, 0.0],
            SharedShape::capsule_y(0.18, 0.06),
            4.0,
            0.08,
            0.15,
        );
        // 9-10: Right Leg
        let (r_thigh, r_thigh_c) = make_part(
            bodies,
            colliders,
            vector![0.11, -0.28, 0.0],
            SharedShape::capsule_y(0.16, 0.07),
            5.5,
            0.08,
            0.15,
        );
        let (r_shin, r_shin_c) = make_part(
            bodies,
            colliders,
            vector![0.11, -0.72, 0.0],
            SharedShape::capsule_y(0.18, 0.06),
            4.0,
            0.08,
            0.15,
        );

        let make_spherical = |a1: Point<Real>,
                              a2: Point<Real>,
                              stiffness: f32,
                              damping: f32,
                              _lim_x: [f32; 2],
                              _lim_y: [f32; 2],
                              _lim_z: [f32; 2]| {
            let mut j = SphericalJointBuilder::new()
                .local_anchor1(a1)
                .local_anchor2(a2)
                .build();
            j.set_motor_model(JointAxis::AngX, MotorModel::AccelerationBased);
            j.set_motor_model(JointAxis::AngY, MotorModel::AccelerationBased);
            j.set_motor_model(JointAxis::AngZ, MotorModel::AccelerationBased);
            j.set_motor_position(JointAxis::AngX, 0.0, stiffness, damping);
            j.set_motor_position(JointAxis::AngY, 0.0, stiffness, damping);
            j.set_motor_position(JointAxis::AngZ, 0.0, stiffness, damping);
            j
        };

        let make_hinge_x = |a1: Point<Real>,
                            a2: Point<Real>,
                            stiffness: f32,
                            damping: f32,
                            lim_x: [f32; 2]| {
            let mut j = RevoluteJointBuilder::new(Vector::x_axis())
                .local_anchor1(a1)
                .local_anchor2(a2)
                .build();
            j.set_limits(lim_x);
            j.set_motor_model(MotorModel::AccelerationBased);
            j.set_motor_position(0.0, stiffness, damping);
            j
        };

        let spine = joints.insert(
            pelvis,
            torso,
            make_spherical(
                point![0.0, 0.11, 0.0],
                point![0.0, -0.20, 0.0],
                180.0,
                32.0,
                limits.spine_x,
                limits.spine_y,
                limits.spine_z,
            ),
            true,
        );
        let neck = joints.insert(
            torso,
            head,
            make_spherical(
                point![0.0, 0.22, 0.0],
                point![0.0, -0.13, 0.0],
                160.0,
                28.0,
                limits.neck_x,
                limits.neck_y,
                limits.neck_z,
            ),
            true,
        );
        let l_shoulder = joints.insert(
            torso,
            l_uarm,
            make_spherical(
                point![-0.21, 0.16, 0.0],
                point![0.0, 0.13, 0.0],
                140.0,
                28.0,
                limits.l_shoulder_x,
                limits.l_shoulder_y,
                limits.l_shoulder_z,
            ),
            true,
        );
        let l_elbow = joints.insert(
            l_uarm,
            l_farm,
            make_hinge_x(
                point![0.0, -0.14, 0.0],
                point![0.0, 0.14, 0.0],
                130.0,
                26.0,
                limits.elbow_x,
            ),
            true,
        );
        let r_shoulder = joints.insert(
            torso,
            r_uarm,
            make_spherical(
                point![0.21, 0.16, 0.0],
                point![0.0, 0.13, 0.0],
                140.0,
                28.0,
                limits.r_shoulder_x,
                limits.r_shoulder_y,
                limits.r_shoulder_z,
            ),
            true,
        );
        let r_elbow = joints.insert(
            r_uarm,
            r_farm,
            make_hinge_x(
                point![0.0, -0.14, 0.0],
                point![0.0, 0.14, 0.0],
                130.0,
                26.0,
                limits.elbow_x,
            ),
            true,
        );
        let l_hip = joints.insert(
            pelvis,
            l_thigh,
            make_spherical(
                point![-0.11, -0.09, 0.0],
                point![0.0, 0.19, 0.0],
                160.0,
                30.0,
                limits.l_hip_x,
                limits.l_hip_y,
                limits.l_hip_z,
            ),
            true,
        );
        let l_knee = joints.insert(
            l_thigh,
            l_shin,
            make_hinge_x(
                point![0.0, -0.21, 0.0],
                point![0.0, 0.21, 0.0],
                140.0,
                28.0,
                limits.knee_x,
            ),
            true,
        );
        let r_hip = joints.insert(
            pelvis,
            r_thigh,
            make_spherical(
                point![0.11, -0.09, 0.0],
                point![0.0, 0.19, 0.0],
                160.0,
                30.0,
                limits.r_hip_x,
                limits.r_hip_y,
                limits.r_hip_z,
            ),
            true,
        );
        let r_knee = joints.insert(
            r_thigh,
            r_shin,
            make_hinge_x(
                point![0.0, -0.21, 0.0],
                point![0.0, 0.21, 0.0],
                140.0,
                28.0,
                limits.knee_x,
            ),
            true,
        );

        let toes = [l_shin, r_shin].map(|shin| {
            let toe = ColliderBuilder::ball(0.04)
                .translation(vector![0.0, -0.20, -0.13])
                .density(0.0)
                .friction(0.3)
                .restitution(0.0)
                .collision_groups(char_groups)
                .enabled(false)
                .build();
            colliders.insert_with_parent(toe, shin, bodies)
        });

        ArticulatedRig {
            toes,
            bodies: [
                pelvis, torso, head, l_uarm, l_farm, r_uarm, r_farm, l_thigh, l_shin, r_thigh,
                r_shin,
            ],
            colliders: [
                pelvis_c, torso_c, head_c, l_uarm_c, l_farm_c, r_uarm_c, r_farm_c, l_thigh_c,
                l_shin_c, r_thigh_c, r_shin_c,
            ],
            joints: RigJoints {
                spine,
                neck,
                l_shoulder,
                l_elbow,
                r_shoulder,
                r_elbow,
                l_hip,
                l_knee,
                r_hip,
                r_knee,
            },
        }
    }

    pub fn part_handle(&self, part: BodyPart) -> RigidBodyHandle {
        self.rig.bodies[part as usize]
    }

    pub fn part_pose(&self, part: BodyPart) -> PartPose {
        let rb = &self.rigid_body_set[self.part_handle(part)];
        let iso = rb.position();
        let t = iso.translation.vector;
        let q = iso.rotation.coords; // xyzw
        PartPose {
            translation: [t.x, t.y, t.z],
            rotation: [q.x, q.y, q.z, q.w],
        }
    }

    pub fn distal_point(&self, part: BodyPart, local_offset: Vector<Real>) -> Vector<Real> {
        let rb = &self.rigid_body_set[self.part_handle(part)];
        rb.position().transform_point(&Point::from(local_offset)).coords
    }

    /// Advance physics by `dt` seconds (scaled by slow-motion outside if desired)
    /// using the player's raw `LimbInput`.
    pub fn step(&mut self, dt: f32, input: LimbInput) -> PhysicsTelemetry {
        let prev_gait_phase = self.gait_phase;
        self.step_vaulted = false;
        self.step_cleared = false;
        self.step_rolled = false;
        self.step_wall_kicked = false;
        self.step_landed_speed = 0.0;

        let sub_dt = 1.0 / 120.0;
        let clamped_dt = dt.clamp(0.0, 0.05);
        let steps = ((clamped_dt / sub_dt - 1e-4).ceil() as usize).max(1);
        let actual_dt = clamped_dt / steps as f32;
        self.integration_parameters.dt = actual_dt;
        self.mind_steps(&input);
        self.meet_obstacle(clamped_dt, &input);

        for _ in 0..steps {
            self.sim_time += actual_dt;
            self.cartwheel.tick_cooldowns(actual_dt);
            self.foot_push_cooldown = (self.foot_push_cooldown - actual_dt).max(0.0);
            self.wall_kick.tick_cooldown(actual_dt);
            self.vault_cooldown = (self.vault_cooldown - actual_dt).max(0.0);

            let pre = self.compute_telemetry();
            // During a fall no conscious input gets through except get up.
            let mut input = input;
            input.move_dir = self.collisions.steer(input.move_dir, &pre);
            input.move_dir = self.mind_walls(actual_dt, input.move_dir, &input, &pre);
            let held = input;
            let input = self.update_fall(actual_dt, input, &pre);
            let mut input = self.finish_rotation(input);
            self.follow_flip(actual_dt, &input);
            self.follow_side_flip(actual_dt, input.arm_tuck);
            let pressed = input;
            // Once a vault has begun, the limbs are busy with it. Keys still held change nothing.
            if self.vault.is_active() {
                input = LimbInput {
                    move_dir: input.move_dir,
                    head_turn: input.head_turn,
                    ..Default::default()
                };
            }
            self.hold_the_twist(&mut input);
            self.follow_landing(actual_dt);
            self.follow_corkscrew(actual_dt, &input);
            self.follow_butterfly(actual_dt, &input);
            self.momentum.update(actual_dt, &input);
            if pre.hands_grounded {
                self.cartwheel.recent_hand_plant_timer = 0.22;
            }
            let velocity_before = self.compute_com_state().1;
            self.look_ahead(actual_dt, &input, &pre);
            if self.fall.phase == crate::falling::FallPhase::None {
                self.apply_limb_controls(actual_dt, input, &pre);
            } else {
                (self.between_steps, self.run_holds) = (false, false);
                self.update_fall_clock(actual_dt);
                self.apply_fall_controls(actual_dt, &held);
            }

            let hooks = self.step_hooks();
            self.physics_pipeline.step(
                &self.gravity,
                &self.integration_parameters,
                &mut self.island_manager,
                &mut self.broad_phase,
                &mut self.narrow_phase,
                &mut self.rigid_body_set,
                &mut self.collider_set,
                &mut self.impulse_joint_set,
                &mut self.multibody_joint_set,
                &mut self.ccd_solver,
                Some(&mut self.query_pipeline),
                &hooks,
                &(),
            );
            // Strictly enforce human anatomical joint ranges of motion top-down across all 10 joints
            self.enforce_anatomical_joint_limits();
            // (On the hand in a vault, in a safety roll or a cartwheel entry the body is held up by something.)
            let cartwheel_entry = !self.push.launched
                && ((pre.height_above_ground < 1.15 && input.wants_hand_plant())
                    || (self.cartwheel.is_supported()
                        && (self.cartwheel.full == CartFullStage::None || self.has_a_hold())));
            let airborne = self.takeoff_drive.remaining <= 0.0
                && !self.wall_kick.in_sequence()
                && self.fall.phase != crate::falling::FallPhase::GettingUp
                && self.vault.phase != crate::vault::VaultPhase::OnHand
                && !self.safety_roll.is_active()
                && !cartwheel_entry
                && self.push.phase != PushPhase::Extend
                && (self.push.launched
                    || matches!(self.cartwheel.full, CartFullStage::Twist(_))
                    || (!pre.feet_grounded && !pre.hands_grounded && !self.run_holds));
            // (Coming down from the hands onto the feet, nothing twists the body yet.)
            let turns_head = if self.cartwheel.full == CartFullStage::Down { 0.0 } else { input.head_turn };
            self.hold_flight_momentum(airborne, actual_dt, turns_head);
            self.step_get_up(actual_dt);
            let on_feet = pre.feet_grounded || self.visual.foot_lock_grace > 0.0;
            self.feel_collisions(actual_dt, velocity_before, on_feet);

            self.prev_feet_grounded = pre.feet_grounded;
            self.prev_push_off = pressed.push_off;
            self.prev_tucked = pressed.arm_tuck;
        }

        self.cartwheeling =
            self.is_doing(&[Move::CartFull]) || self.cartwheel.is_supported();
        if self.is_doing(&SOLES_HELD) {
            self.visual.sole_hold = SOLE_HOLD_TIME;
        } else {
            self.visual.sole_hold = (self.visual.sole_hold - clamped_dt).max(0.0);
        }
        self.update_foot_lock(clamped_dt, prev_gait_phase);
        self.place_hands(clamped_dt, &input);
        self.update_ground_hands(clamped_dt, &input);
        self.update_sole_lifts(clamped_dt);
        self.familiar_motion_cap = 1.0;
        let telem = self.compute_telemetry();
        self.record_full_body_smear_history(clamped_dt, &telem);
        telem
    }

    /// Records read-only full-body world-space pose snapshots (all 11 articulated bodies +
    /// foot-lock overrides + planted flags) for curved 21-bone opaque skinned-mesh smearing.
    fn record_full_body_smear_history(&mut self, dt: f32, telem: &PhysicsTelemetry) {
        self.visual.sim_time += dt;
        let sim_time = self.visual.sim_time;
        let is_down = telem.fall_phase.is_down();

        let mut parts = [PartPose {
            translation: [0.0; 3],
            rotation: [0.0, 0.0, 0.0, 1.0],
        }; 11];
        for (k, &part) in BodyPart::ALL.iter().enumerate() {
            parts[k] = self.part_pose(part);
        }

        // Guard against teleports / scene resets so meshes never stretch across the warehouse.
        if let Some(last) = self.visual.smear_history.latest() {
            let a = last.parts[0].translation;
            let b = parts[0].translation;
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let dz = b[2] - a[2];
            if dx * dx + dy * dy + dz * dz > 0.85 * 0.85 {
                self.visual.smear_history.clear();
            }
        }

        let mut leg_override = [([0.0; 3], [0.0; 3], [0.0; 3], 0.0_f32); 2];
        let mut foot_planted = [false; 2];
        for side in 0..2 {
            if let Some(s) = self.visual.foot_lock.solves[side] {
                let w = s.weight.clamp(0.0, 1.0);
                leg_override[side] = (s.hip, s.knee, s.ankle, w);
                if w > 0.35 && s.planted {
                    foot_planted[side] = true;
                }
            }
            let foot_y = if side == 0 {
                telem.left_foot_pos[1]
            } else {
                telem.right_foot_pos[1]
            };
            if telem.feet_grounded && (foot_y - telem.ground_y) < 0.11 {
                foot_planted[side] = true;
            }
        }

        let mut hand_planted = [false; 2];
        for side in 0..2 {
            let locked = self.visual.ground_hands[side]
                .map_or(false, |h| h.planted || h.weight > 0.45);
            let hand_y = if side == 0 {
                telem.left_hand_pos[1]
            } else {
                telem.right_hand_pos[1]
            };
            hand_planted[side] =
                locked || (telem.hands_grounded && (hand_y - telem.ground_y) < 0.14);
        }

        let snap = BodyPoseSnapshot {
            sim_time,
            parts,
            leg_override,
            planted: [
                hand_planted[0],
                hand_planted[1],
                foot_planted[0],
                foot_planted[1],
            ],
            is_down,
        };

        // Keep `samples[0..len - 1]` as immutable committed keyframes spaced >= 0.008s of sim_time
        // apart and `samples[len - 1]` as the live current tip. Comparing against `samples[len - 2]`
        // (never the overwritten live tip!) ensures slow-motion frames (`sim_dt < 0.008s`) still
        // commit keyframes every 0.008s of simulation time instead of starving the ring buffer.
        let history = &mut self.visual.smear_history;
        let should_push = if history.len < 2 {
            true
        } else {
            (sim_time - history.samples[history.len - 2].sim_time) >= 0.008
        };
        if should_push {
            history.push(snap);
        } else {
            let last_idx = history.len - 1;
            history.samples[last_idx] = snap;
        }
    }

    fn apply_limb_controls(&mut self, dt: f32, input: LimbInput, telem: &PhysicsTelemetry) {
        self.update_vault(dt, &input, telem);
        let hand_vault =
            telem.obstacle_vault_ready && input.arm_raise < -0.2 || self.vault.is_active();
        let hand_plant = input.wants_hand_plant();
        let wall_kick = self.can_kick_wall(telem);
        let push_allowed = !hand_vault
            && !hand_plant
            && !self.cartwheel.active
            && self.cartwheel.push_waits <= 0.0
            && !self.cartwheel.in_rebound_window()
            && self.takeoff_drive.remaining <= 0.0
            && !self.safety_roll.is_active()
            && self.speed_vault_timer <= 0.0
            || self.vault.phase == crate::vault::VaultPhase::LegPush;
        self.update_push_off(dt, &input, telem, push_allowed, wall_kick);
        self.update_move_clock(dt, &input, telem);
        let input = self.push.shape_input(input);
        // After toe-off nothing on the ground acts on the body until it comes back down.
        let mut telem = *telem;
        telem.feet_grounded &= !self.push.launched;
        let telem = &telem;
        self.ground_assist_force = [0.0; 3];
        // CRITICAL: Rapier's add_force / add_torque persist across steps unless reset!
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            rb.reset_forces(false);
            rb.reset_torques(false);
        }

        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);
        let pelvis_iso = *self.rigid_body_set[pelvis_h].position();
        let pelvis_linvel = *self.rigid_body_set[pelvis_h].linvel();
        let torso_iso = *self.rigid_body_set[torso_h].position();

        // Landing shock absorption & Physics-Aware Parkour Safety Roll triggers
        let wants_hand_plant = input.wants_hand_plant();
        let roll_heading_fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let (_, roll_com_vel) = self.compute_com_state();
        let roll_v_fwd = roll_com_vel.x * roll_heading_fwd.x + roll_com_vel.z * roll_heading_fwd.z;
        self.update_landing_and_roll_triggers(&input, telem, pelvis_linvel.y, roll_v_fwd);
        self.landing_crouch = (self.landing_crouch - dt * 3.1).max(0.0);
        self.update_trick_flight_and_landing(dt, &input, telem);
        self.safety_roll.tick(dt);
        self.cartwheel.tick_timers(dt, wants_hand_plant, telem);

        let move_mag = (input.move_dir[0].powi(2) + input.move_dir[1].powi(2))
            .sqrt()
            .min(1.0);
        let runs = self.run_blend > 0.05
            && self.speed_vault_timer <= 0.0
            && !self.safety_roll.is_active()
            && self.landing_crouch < 0.05
            && !input.push_off
            && !telem.low_obstacle_ahead
            && telem.pelvis_pos[1] - telem.ground_y < 1.1
            && self.takeoff_drive.remaining <= 0.0
            && !self.push.launched
            && self.push.phase == PushPhase::Idle
            && (telem.feet_grounded || self.run_bounce_time < RUN_BOUNCE_MAX);
        let bouncing = !telem.feet_grounded && runs;
        // A run's own short flight needs nothing. In a turn or a stop the simulated feet can both be
        // up for longer, although the runner is still stepping: then the run holds the body as it
        // does on the ground.
        self.between_steps = runs && !input.wants_hand_plant() && !input.arm_tuck;
        self.run_holds =
            self.between_steps && bouncing && self.run_bounce_time > RUN_FLIGHT;
        self.run_bounce_time = if telem.feet_grounded {
            0.0
        } else {
            self.run_bounce_time + dt
        };
        let mut held = *telem;
        held.feet_grounded |= self.run_holds;
        let telem = &held;
        let wants_run = (telem.feet_grounded || bouncing) && move_mag > 0.08;

        self.update_heading_and_turn(dt, &input, telem, move_mag, wants_hand_plant);

        // Heading basis vectors in world XZ plane (+Y up, right-handed: heading_right x heading_fwd = +Y)
        let heading_fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let heading_right = vector![self.facing_yaw.cos(), 0.0, -self.facing_yaw.sin()];

        // Wall hand-bracing & airborne wall-kick approach readiness
        let wall_n = vector![telem.wall_normal[0], 0.0, telem.wall_normal[2]];
        let moving_into_wall = if move_mag > 0.1 {
            let mdir = vector![input.move_dir[0], 0.0, -input.move_dir[1]].normalize();
            (-mdir.dot(&wall_n)).max(0.0)
        } else {
            0.0
        };
        let wall_blocked = telem.wall_contact && moving_into_wall > 0.35;
        self.update_wall_kick_prep(dt, &input, telem, pelvis_iso.translation.vector, heading_fwd);
        let suppress_hand_brace = self.wall_kick.suppresses_hand_brace();
        let wall_brace = if suppress_hand_brace
            || matches!(self.walls.does, crate::walls::AtWall::Along(_))
        {
            0.0
        } else if telem.wall_contact && !telem.low_obstacle_ahead {
            (0.45 + 0.55 * moving_into_wall).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let wall_brace = if suppress_hand_brace {
            0.0
        } else {
            wall_brace.max(self.collisions.brace).max(self.walls.catching)
        };

        self.update_gait_and_friction(
            dt,
            &input,
            telem,
            move_mag,
            wants_run,
            wall_blocked,
            wants_hand_plant,
        );

        let torso_up_w = torso_iso.rotation * Vector::y();
        let torso_pitch_local = torso_up_w.dot(&(-heading_fwd)).clamp(-1.0, 1.0).asin();
        let torso_roll_local = -torso_up_w.dot(&heading_right).clamp(-1.0, 1.0).asin();

        let braking = if telem.feet_grounded && move_mag < 0.08 && telem.speed_horiz > 1.0 {
            ((telem.speed_horiz - 1.0) / 4.2).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let accel_drive = if wants_run && !wall_blocked {
            ((move_mag * 6.2 - telem.speed_horiz) / 3.8).clamp(0.0, 1.0)
        } else {
            0.0
        };

        let speed_vault = self.vault.shape();
        let parkour_roll_phase = self.safety_roll.progress();
        let parkour_roll = self.safety_roll.envelope();

        let wants_ground_tuck = telem.feet_grounded
            && input.arm_tuck
            && !self.safety_roll.is_active()
            && self.speed_vault_timer <= 0.0;
        let gtuck_target = if wants_ground_tuck { 1.0 } else { 0.0 };
        self.ground_tuck += (gtuck_target - self.ground_tuck) * (dt * 14.5).clamp(0.0, 1.0);

        let airborne_neutral = self.push.phase != PushPhase::AirAttempt
            && !self.trick_program.is_active()
            && !telem.feet_grounded
            && !telem.hands_grounded
            && !self.has_real_airborne_spin()
            && telem.torso_up_dot > 0.60
            && telem.angular_speed < 2.2
            && !input.arm_tuck
            && input.head_turn.abs() < 0.2
            && input.torso_pitch.abs() < 0.2
            && input.torso_roll.abs() < 0.2;

        let (jump_prep, jump_launch) =
            if self.takeoff_drive.remaining > 0.0 && !self.takeoff_drive.drive_angvel {
                (0.0, (self.takeoff_drive.remaining / 0.12).clamp(0.0, 1.0))
            } else {
                (self.push.coil(), self.push.extension())
            };

        let at_wall = self.arms_at_wall();
        let (brace_reach, brace_elbow) = if self.walls.catching > 0.05 {
            at_wall
        } else if self.collisions.brace > 0.05 {
            (self.collisions.reach, 0.82)
        } else {
            (1.22, 0.82)
        };
        let trick_spot = if self.trick_flight
            && !telem.feet_grounded
            && !telem.hands_grounded
            && !input.arm_tuck
            && telem.pelvis_vel[1] < 0.2
            && telem.torso_up_dot > 0.35
        {
            ((telem.torso_up_dot - 0.35) / 0.50).clamp(0.0, 1.0) * 0.55
        } else {
            0.0
        };
        let trick_landing_pose = self.trick_landing;
        let takeoff_active = self.takeoff_drive.remaining > 0.0;
        let in_cartwheel_takeoff = self.cartwheel.in_takeoff_or_rebound(takeoff_active);
        let cartwheel_phase =
            self.cartwheel
                .pose_phase(wants_hand_plant, takeoff_active, telem.torso_up_dot);
        let wall_kick_phase = self.wall_kick.pose_phase();
        let in_wall_kick_seq = self.wall_kick.in_sequence();
        let mut pose_input = input;
        if in_cartwheel_takeoff || self.wall_kick.kicks() {
            pose_input.arm_tuck = false;
            pose_input.kick_left = false;
            pose_input.kick_right = false;
        }
        let l_com_vec = vector![
            telem.total_angular_momentum[0],
            telem.total_angular_momentum[1],
            telem.total_angular_momentum[2]
        ];
        let l_com_mag = l_com_vec.norm();
        let l_com_back = l_com_vec.dot(&heading_right);
        let parkour_roll_prep = !telem.feet_grounded
            && !telem.hands_grounded
            && !self.safety_roll.is_active()
            && self.speed_vault_timer <= 0.0
            && pose_input.torso_pitch > 0.35
            && pose_input.arm_tuck
            && pose_input.head_turn.abs() <= 0.1
            && pelvis_linvel.y < -0.2
            && telem.torso_up_dot > 0.15
            && l_com_back <= 5.5
            && roll_v_fwd >= 1.25
            && l_com_mag < 14.0
            && telem.height_above_ground < 8.0;
        let pose_ctx = PoseContext {
            gait_phase: self.gait_phase,
            run_blend: self.run_blend,
            torso_pitch_local,
            torso_roll_local,
            heading_fwd: [heading_fwd.x, 0.0, heading_fwd.z],
            heading_right: [heading_right.x, 0.0, heading_right.z],
            turn_rate: self.turn_rate,
            turn_lean: self.turn_lean,
            braking,
            landing_crouch: self.landing_crouch,
            jump_prep,
            jump_launch,
            kick_windup: self.push.kick_windup(),
            wall_brace,
            brace_reach,
            brace_elbow,
            airborne_neutral,
            feet_reach: (airborne_neutral && !self.fall.vaulted).then(|| self.feet_reach()),
            breath_phase: self.sim_time * 1.9,
            accel_drive,
            speed_vault,
            parkour_roll,
            parkour_roll_phase,
            parkour_roll_prep,
            ground_tuck: self.ground_tuck,
            reference: self.run_reference.as_ref().map(|r| {
                r.sample(crate::mocap_reference::cycle_phase_from_gait(
                    self.gait_phase,
                ))
            }),
            reference_weight: self.reference_weight(self.gait_speed),
            settled: self.posture_authority.motor_share(),
            trick_landing: trick_landing_pose,
            trick_spot,
            side_flip_set: self.push.side_flip_set(),
            cartwheel_phase,
            cartwheel_roll_sign: self.cartwheel.roll_sign,
            cartwheel_from_bend: self.cartwheel.from_bend,
            cartwheel_bend_turn_ready: self.cartwheel.bend_turn_ready,
            wall_kick_phase,
        };

        let mut raw_pose = compute_coordinated_pose(
            &self.subconscious,
            &self.joint_limits,
            &pose_input,
            telem,
            &pose_ctx,
        );
        self.shape_vault(&mut raw_pose);
        self.shape_corkscrew(&mut raw_pose, heading_fwd);
        self.shape_butterfly(&mut raw_pose);
        self.shape_flip(&mut raw_pose, &input, telem);
        self.shape_side_flip(&mut raw_pose, telem.feet_grounded);
        if self.push.side_flip_by_keys() && self.holds_the_arms_aside(&input) {
            let [l, r] = crate::subconscious::arms_to_the_side(input.head_turn);
            (raw_pose.l_shoulder, raw_pose.l_elbow_x) = ([l[0], l[1], l[2]], l[3]);
            (raw_pose.r_shoulder, raw_pose.r_elbow_x) = ([r[0], r[1], r[2]], r[3]);
        }
        self.shape_wall_kick(&mut raw_pose);
        self.visual.trick_wrist_pitch = [0.0; 2];
        self.visual.trick_ankle_pitch = [0.0; 2];
        self.edit_aim(&mut raw_pose);
        self.shape_cart_full(&mut raw_pose);
        self.trick_program.apply_pose(
            &mut raw_pose,
            &self.joint_limits,
            &mut self.visual.trick_wrist_pitch,
            &mut self.visual.trick_ankle_pitch,
        );

        let in_trick_pose = input.arm_tuck
            || self.safety_roll.is_active()
            || self.trick_program.is_active()
            || jump_prep > 0.05
            || jump_launch > 0.05
            || in_wall_kick_seq
            || self.wall_kick.foot_prep > 0.1
            || wants_hand_plant;
        let pose = self.slew_pose_targets(
            dt,
            raw_pose,
            &input,
            telem,
            in_trick_pose,
            jump_launch,
            airborne_neutral,
            pelvis_linvel.y,
            wall_brace,
            parkour_roll_prep,
        );
        self.prev_pose = Some(pose);

        // Update PostureAuthority for familiar grounded motion vs. raw physics tricks/falls
        let run_flight =
            !telem.feet_grounded && self.visual.foot_lock_grace > 0.0 && self.run_blend > 0.15;
        let in_cartwheel_motion = self.cartwheel.is_supported();
        let familiar = if (telem.feet_grounded || run_flight)
            && (!telem.hands_grounded || self.collisions.brace > 0.0)
            && (!airborne_neutral || run_flight)
            && !in_trick_pose
            && !in_cartwheel_motion
            && !input.arm_tuck
            && !input.kick_left
            && !input.kick_right
            && !input.push_off
            && self.push.phase == PushPhase::Idle
            && !self.push.launched
        {
            (1.0 - jump_prep)
                * (1.0 - jump_launch)
                * (1.0 - speed_vault)
                * (1.0 - parkour_roll)
                * (1.0 - self.ground_tuck.clamp(0.0, 1.0))
                * (1.0 - 0.6 * self.landing_crouch.clamp(0.0, 1.0))
                * (1.0 - input.torso_pitch.abs().min(1.0))
                * (1.0 - input.torso_roll.abs().min(1.0))
                * (1.0 - input.arm_raise.abs().min(1.0))
        } else {
            0.0
        };
        let physical = if self.collisions.physical > 0.0 { 1.0 } else { 0.0 };
        let familiar = familiar.min(self.familiar_motion_cap.clamp(0.0, 1.0)) * (1.0 - physical);
        let arm_yield =
            (pose.active_subconscious_arms / self.subconscious.arms.max(1e-3)).clamp(0.0, 1.0);
        let free = self.collisions.free_arms;
        self.posture_authority
            .step(dt, familiar, free.map(|f| arm_yield * f));

        // 1. Critically-damped implicit PD joint motors & vestibular head-up reflex
        self.apply_joint_motors(
            &pose,
            &input,
            telem,
            jump_prep,
            jump_launch,
            airborne_neutral,
            trick_landing_pose,
            physical,
            parkour_roll_prep,
        );

        let continue_cartwheel = self.cartwheel.is_continuing(telem);

        // 2. Grounded balance, height support & hip-driven locomotion
        let trick_hand_contact = self.trick_program.current_phase().is_some_and(|p| {
            matches!(
                p.contact,
                crate::trick_program::ContactMode::BothHands
                    | crate::trick_program::ContactMode::LeftHand
                    | crate::trick_program::ContactMode::RightHand
            )
        });
        if (telem.feet_grounded
            || (bouncing
                && pelvis_iso.translation.vector.y - telem.ground_y < pose.target_pelvis_height))
            && !wants_hand_plant
            && !continue_cartwheel
            && !trick_hand_contact
            && self.cartwheel.punch_timer <= 0.0
            && !self.cart_full_is_busy()
            && self.takeoff_drive.remaining <= 0.0
            && self.push.phase != PushPhase::Extend
            && !self.safety_roll.is_active()
        {
            self.apply_grounded_locomotion(
                &pose,
                &input,
                telem,
                heading_fwd,
                wall_n,
                move_mag,
            );
        }

        // 3 & 4a-4b. Cartwheel entry, hand push-off, snap-down & two-foot Cart-Full launch
        self.step_cartwheel(
            dt,
            input,
            telem,
            heading_fwd,
            heading_right,
            move_mag,
            wants_hand_plant,
            continue_cartwheel,
        );

        // 4c. Parkour Forward Safety Roll momentum flow
        self.step_safety_roll(
            telem,
            heading_fwd,
            heading_right,
            wall_n,
            moving_into_wall,
            parkour_roll_phase,
        );

        // 5. Ground-reaction foot push-off (push_off.rs) and obstacle hand vault (vault.rs)
        self.apply_push_force(dt);
        self.push_with_hand(dt);

        // 5b. Airborne Wall-Kick
        self.step_wall_kick(dt, input, telem);

        // 5b2. Data-driven multi-phase physics trick program
        self.step_trick_program(dt, telem, heading_fwd, heading_right);

        // 5c. Smooth contact-window velocity takeoff drive (cartwheel / trick program)
        self.apply_takeoff_drive(dt);

        // 6. Free-fall angular momentum latch & neutral jump stabilization
        self.apply_free_fall_physics(telem, airborne_neutral);

        // 7. Real-time soft self-collision separation
        self.apply_self_collision_repulsion();
    }

    fn update_trick_flight_and_landing(
        &mut self,
        dt: f32,
        input: &LimbInput,
        telem: &PhysicsTelemetry,
    ) {
        let initiated_trick = self.push.launched
            || self.cartwheel.full_flight
            || self.wall_kick.cooldown > 0.0
            || self.cartwheel.recent_hand_plant_timer > 0.0
            || input.arm_tuck;
        let in_air_trick = initiated_trick
            && !telem.feet_grounded
            && !telem.hands_grounded
            && !self.vault.is_active()
            && !self.fall.vaulted
            && !self.safety_roll.is_active()
            && (self.cartwheel.full_flight
                || self.wall_kick.cooldown > 0.0
                || telem.torso_up_dot < 0.45
                || (self.fall.air_time > 0.16 && self.has_real_airborne_spin()));
        if in_air_trick {
            self.trick_flight = true;
        }
        if telem.feet_grounded && !self.push.launched {
            if self.cartwheel.full_flight
                && self.takeoff_drive.remaining <= 0.0
                && !self.prev_feet_grounded
            {
                let pelvis_rot = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)]
                    .position()
                    .rotation;
                let lf = pelvis_rot * (-Vector::z());
                let lf_xz = vector![lf.x, 0.0, lf.z];
                if telem.torso_up_dot > 0.35 && lf_xz.norm_squared() > 0.04 {
                    self.facing_yaw = (-lf_xz.x).atan2(-lf_xz.z);
                }
                self.cartwheel.full_flight = false;
            }
            if self.trick_flight {
                self.trick_landing = 1.0;
                self.trick_flight = false;
            }
            if self.safety_roll.is_active() || self.push.is_pushing() {
                self.trick_landing = 0.0;
            } else {
                self.trick_landing = (self.trick_landing - dt * 1.9).max(0.0);
            }
        }
    }

    fn update_heading_and_turn(
        &mut self,
        dt: f32,
        input: &LimbInput,
        telem: &PhysicsTelemetry,
        move_mag: f32,
        wants_hand_plant: bool,
    ) {
        if move_mag > 0.12
            && telem.feet_grounded
            && !self.push.is_side_flip()
            && !wants_hand_plant
            && !self.cartwheel.is_supported()
        {
            let desired_dx = input.move_dir[0];
            let desired_dz = -input.move_dir[1];
            let target_yaw = (-desired_dx).atan2(-desired_dz);
            let delta = wrap_pi(target_yaw - self.facing_yaw);
            let fwd_now = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
            let v_fwd =
                (telem.pelvis_vel[0] * fwd_now.x + telem.pelvis_vel[2] * fwd_now.z).max(0.0);
            let sprint = ((self.gait_speed - SPRINT_TURN_FROM) / 2.0).clamp(0.0, 1.0);
            let v_turn = v_fwd + (telem.speed_horiz.max(v_fwd) - v_fwd) * sprint;
            let max_rate = turn_rate_limit(v_turn) * self.turn_edit(Number::TurnRate);
            let ease = (2.0 * TURN_DECEL * delta.abs()).sqrt();
            let wanted = (delta.signum() * ease).clamp(-max_rate, max_rate);
            let accel = TURN_ACCEL * dt;
            let rate = self.turn_rate + (wanted - self.turn_rate).clamp(-accel, accel);
            let mut step_yaw = (rate * dt).clamp(-delta.abs(), delta.abs());
            if sprint > 0.0 && telem.speed_horiz > 1.5 {
                let vel_yaw = (-telem.pelvis_vel[0]).atan2(-telem.pelvis_vel[2]);
                let max_lead =
                    SPRINT_TURN_LEAD + (std::f32::consts::PI - SPRINT_TURN_LEAD) * (1.0 - sprint);
                let lead = wrap_pi(self.facing_yaw + step_yaw - vel_yaw);
                if lead.abs() > max_lead {
                    let excess = lead - lead.signum() * max_lead;
                    step_yaw = if step_yaw * (step_yaw - excess) < 0.0 {
                        0.0
                    } else {
                        step_yaw - excess
                    };
                }
            }
            self.facing_yaw = wrap_pi(self.facing_yaw + step_yaw);
            self.turn_rate = step_yaw / dt.max(1e-4);
            let cut = ((delta.abs() - 0.35) / 0.85).clamp(0.0, 1.0);
            let cut = cut * cut * (3.0 - 2.0 * cut);
            let share = 0.6 + 0.4 * cut;
            let bank_time = TURN_BANK_TIME + (0.12 - TURN_BANK_TIME) * cut;
            let leans = self.turn_edit(Number::TurnLean);
            let bank = (share * v_turn * self.turn_rate / 9.81)
                .atan()
                .clamp(-TURN_MAX_BANK, TURN_MAX_BANK)
                * leans;
            self.turn_lean += (bank - self.turn_lean) * (1.0 - (-dt / bank_time).exp());
            let full = (v_turn * self.turn_rate / 9.81)
                .atan()
                .clamp(-VISIBLE_MAX_BANK, VISIBLE_MAX_BANK)
                * leans;
            self.visual.visible_bank +=
                (full - self.visual.visible_bank) * (1.0 - (-dt / bank_time).exp());
            let lead = if telem.speed_horiz > 0.8 {
                wrap_pi(self.facing_yaw - (-telem.pelvis_vel[0]).atan2(-telem.pelvis_vel[2]))
            } else {
                0.0
            };
            self.visual.travel_lead += (lead - self.visual.travel_lead) * (1.0 - (-dt / 0.3).exp());
        } else {
            self.turn_rate *= (-dt * 10.0).exp();
            self.turn_lean *= (-dt * 8.0).exp();
            self.visual.visible_bank *= (-dt * 8.0).exp();
            self.visual.travel_lead *= (-dt * 8.0).exp();
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn update_gait_and_friction(
        &mut self,
        dt: f32,
        input: &LimbInput,
        telem: &PhysicsTelemetry,
        move_mag: f32,
        wants_run: bool,
        wall_blocked: bool,
        wants_hand_plant: bool,
    ) {
        let effective_run_mag = if wall_blocked {
            move_mag * (telem.speed_horiz / 3.8).clamp(0.0, 1.0)
        } else {
            move_mag
        };
        let plain_run = wants_run
            && effective_run_mag > 0.08
            && self.takeoff_drive.remaining <= 0.0
            && self.push.phase == PushPhase::Idle
            && !self.safety_roll.is_active()
            && self.speed_vault_timer <= 0.0
            && self.landing_crouch < 0.05
            && !input.arm_tuck
            && !input.push_off;
        self.steady_run_time = if plain_run {
            self.steady_run_time + dt
        } else {
            0.0
        };
        let tau = if telem.speed_horiz > self.gait_speed {
            0.03
        } else {
            0.6
        };
        self.gait_speed += (telem.speed_horiz - self.gait_speed) * (1.0 - (-dt / tau).exp());
        if wants_run && effective_run_mag > 0.08 {
            self.run_blend =
                (self.run_blend + dt * 5.0 * effective_run_mag).min(effective_run_mag);
            let base = (3.0 + telem.speed_horiz * 1.32).clamp(3.2, 11.2);
            let settled = self.posture_authority.motor_share();
            let procedural = base + (base.max(jog_cadence(telem.speed_horiz)) - base) * settled;
            let w = self.reference_weight(self.gait_speed);
            let cadence = match &self.run_reference {
                Some(r) if w > 0.0 => {
                    let v = telem.speed_horiz.max(1.2 * effective_run_mag);
                    let by_distance =
                        std::f32::consts::TAU * v / r.stride_length_at(v, RAGDOLL_LEG_LENGTH);
                    procedural * (1.0 - w) + by_distance * w
                }
                _ => procedural,
            };
            let v = telem.speed_horiz.max(1.2 * effective_run_mag);
            let held = ((self.steady_run_time - 0.6) / 0.6).clamp(0.0, 1.0);
            let held = held * held * (3.0 - 2.0 * held) * settled;
            let cadence = if v < 1.2 {
                cadence
            } else {
                let profile = std::f32::consts::TAU
                    / crate::gait_profile::stride_time(v, crate::gait_profile::RUN_LEG);
                cadence + (profile - cadence) * held
            };
            let edited = self.run_edits.at_speed(self.gait_speed).number(Number::StepRate);
            let cadence = cadence + edited * std::f32::consts::PI * settled;
            let cadence = if matches!(
                self.vault.phase,
                crate::vault::VaultPhase::RunUp | crate::vault::VaultPhase::LegPush
            ) {
                cadence * self.vault.step_rate.max(0.5)
            } else {
                cadence
            };
            self.gait_phase = (self.gait_phase + dt * cadence) % (std::f32::consts::TAU);
        } else {
            self.run_blend = (self.run_blend - dt * 6.5).max(0.0);
        }

        let in_cart_grip =
            wants_hand_plant || self.cartwheel.active || self.cartwheel.punch_timer > 0.0;
        let shin_friction = if in_cart_grip {
            1.65
        } else if effective_run_mag > 0.08 || self.run_blend > 0.08 || self.safety_roll.is_active()
        {
            if self.safety_roll.is_active() {
                0.03
            } else {
                self.locomotion_tuning.run_shin_friction
            }
        } else {
            1.1
        };
        for part in [BodyPart::LeftShin, BodyPart::RightShin] {
            let ch = self.rig.colliders[part as usize];
            if let Some(col) = self.collider_set.get_mut(ch) {
                col.set_friction(shin_friction);
            }
        }
        let trunk_friction = if self.safety_roll.is_active() {
            0.12
        } else {
            1.1
        };
        for part in [BodyPart::Pelvis, BodyPart::Torso] {
            let ch = self.rig.colliders[part as usize];
            if let Some(col) = self.collider_set.get_mut(ch) {
                col.set_friction(trunk_friction);
            }
        }
        if in_cart_grip {
            for part in [BodyPart::LeftForearm, BodyPart::RightForearm] {
                let ch = self.rig.colliders[part as usize];
                if let Some(col) = self.collider_set.get_mut(ch) {
                    col.set_friction(1.55);
                }
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn slew_pose_targets(
        &self,
        dt: f32,
        raw_pose: crate::subconscious::CoordinatedPoseTargets,
        input: &LimbInput,
        telem: &PhysicsTelemetry,
        in_trick_pose: bool,
        jump_launch: f32,
        airborne_neutral: bool,
        pelvis_vy: f32,
        wall_brace: f32,
        parkour_roll_prep: bool,
    ) -> crate::subconscious::CoordinatedPoseTargets {
        let in_wall_kick_seq = self.wall_kick.in_sequence();
        let mut pose = if let Some(prev) = self.prev_pose {
            let slew = |old: f32, target: f32, max_rate: f32| -> f32 {
                let step = max_rate * dt;
                old + (target - old).clamp(-step, step)
            };
            let slew3 = |old: [f32; 3], target: [f32; 3], max_rate: f32| -> [f32; 3] {
                [
                    slew(old[0], target[0], max_rate),
                    slew(old[1], target[1], max_rate),
                    slew(old[2], target[2], max_rate),
                ]
            };
            let arm_rate = if self.safety_roll.is_active() {
                28.0
            } else if in_trick_pose {
                24.0
            } else {
                16.0
            };
            let opening_flip =
                !telem.feet_grounded && !input.arm_tuck && self.has_real_airborne_spin();
            let spine_rate = if self.safety_roll.is_active() || opening_flip {
                24.0
            } else {
                14.0
            };
            let leg_rate = if in_wall_kick_seq
                || self.safety_roll.is_active()
                || (!telem.feet_grounded && self.wall_kick.foot_prep > 0.1)
            {
                34.0
            } else if opening_flip {
                26.0
            } else {
                19.0
            };
            crate::subconscious::CoordinatedPoseTargets {
                spine: slew3(prev.spine, raw_pose.spine, spine_rate),
                neck: slew3(prev.neck, raw_pose.neck, 16.0),
                l_shoulder: slew3(prev.l_shoulder, raw_pose.l_shoulder, arm_rate),
                l_elbow_x: slew(prev.l_elbow_x, raw_pose.l_elbow_x, arm_rate * 1.15),
                r_shoulder: slew3(prev.r_shoulder, raw_pose.r_shoulder, arm_rate),
                r_elbow_x: slew(prev.r_elbow_x, raw_pose.r_elbow_x, arm_rate * 1.15),
                l_hip: slew3(prev.l_hip, raw_pose.l_hip, leg_rate),
                l_knee_x: slew(prev.l_knee_x, raw_pose.l_knee_x, leg_rate * 1.15),
                r_hip: slew3(prev.r_hip, raw_pose.r_hip, leg_rate),
                r_knee_x: slew(prev.r_knee_x, raw_pose.r_knee_x, leg_rate * 1.15),
                target_pelvis_height: raw_pose.target_pelvis_height,
                target_torso_up: raw_pose.target_torso_up,
                head_vestibular_strength: raw_pose.head_vestibular_strength,
                active_subconscious_head: raw_pose.active_subconscious_head,
                active_subconscious_arms: raw_pose.active_subconscious_arms,
            }
        } else {
            raw_pose
        };

        let symmetric_arm_raise = ((jump_launch > 0.05 && self.push.phase != PushPhase::AirAttempt)
            || (airborne_neutral && pelvis_vy > 0.4)
            || input.arm_raise > 0.1
            || self.cartwheel.punch_timer > 0.0)
            && !input.arm_tuck
            && !input.kick_left
            && !input.kick_right
            && input.head_turn.abs() <= 0.25
            && !in_wall_kick_seq
            && self.wall_kick.foot_prep <= 0.1
            && !self.safety_roll.is_active()
            && self.speed_vault_timer <= 0.0
            && self.push.side_flip_set().0 == 0.0
            && wall_brace <= 0.05;
        let roll_outward_arms = self.safety_roll.is_active() || parkour_roll_prep;
        if symmetric_arm_raise || roll_outward_arms {
            let splay = if roll_outward_arms { 0.30_f32 } else { 0.26_f32 };
            let lx = pose.l_shoulder[0];
            let rx = pose.r_shoulder[0];
            pose.l_shoulder[1] = (splay * lx.sin())
                .clamp(self.joint_limits.l_shoulder_y[0], self.joint_limits.l_shoulder_y[1]);
            pose.l_shoulder[2] = (-splay * lx.cos())
                .clamp(self.joint_limits.l_shoulder_z[0], self.joint_limits.l_shoulder_z[1]);
            pose.r_shoulder[1] = (-splay * rx.sin())
                .clamp(self.joint_limits.r_shoulder_y[0], self.joint_limits.r_shoulder_y[1]);
            pose.r_shoulder[2] = (splay * rx.cos())
                .clamp(self.joint_limits.r_shoulder_z[0], self.joint_limits.r_shoulder_z[1]);
        }
        pose
    }

    /// Whether both arms are tucked to the side the head turns to.
    fn holds_the_arms_aside(&self, input: &LimbInput) -> bool {
        if self.cartwheel.full != CartFullStage::None {
            return self.wraps_a_full();
        }
        if self.corkscrew_stays_wrapped() {
            return self.push.launched && self.corkscrew_twists();
        }
        if self.butterfly_stays_wrapped() {
            return self.butterfly_holds_the_arms_aside();
        }
        input.arm_tuck && input.head_turn.abs() > 0.1
    }

    #[allow(clippy::too_many_arguments)]
    fn apply_joint_motors(
        &mut self,
        pose: &crate::subconscious::CoordinatedPoseTargets,
        input: &LimbInput,
        telem: &PhysicsTelemetry,
        jump_prep: f32,
        jump_launch: f32,
        airborne_neutral: bool,
        trick_landing_pose: f32,
        physical: f32,
        parkour_roll_prep: bool,
    ) {
        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);
        let head_h = self.part_handle(BodyPart::Head);
        let pelvis_linvel = *self.rigid_body_set[pelvis_h].linvel();

        let auth = self.posture_authority;
        let motor_fade =
            ((4.0 - telem.speed_horiz) / 1.5).clamp(0.0, 1.0) * auth.motor_share();
        let gain = |a: f32| crate::posture::PostureAuthority::motor_gain(a * motor_fade);

        let sph_targets = |euler: [f32; 3]| -> [f32; 3] {
            let q_raw = Rotation::from_euler_angles(euler[0], euler[1], euler[2]);
            let im = if q_raw.w < 0.0 {
                -q_raw.imag()
            } else {
                q_raw.imag()
            };
            [
                2.0 * im.x.clamp(-1.0, 1.0).asin(),
                2.0 * im.y.clamp(-1.0, 1.0).asin(),
                2.0 * im.z.clamp(-1.0, 1.0).asin(),
            ]
        };

        let in_cartwheel_motor = !self.safety_roll.is_active()
            && self.speed_vault_timer <= 0.0
            && (input.wants_hand_plant()
                || (telem.hands_grounded && telem.torso_up_dot < 0.45 && !input.arm_tuck));

        let cork = self.corkscrew_back();
        let wrapped = cork.is_some() || self.butterfly_stays_wrapped();
        let tight_ball_tuck = input.arm_tuck
            && !telem.feet_grounded
            && !telem.hands_grounded
            && input.head_turn.abs() <= 0.1
            && (input.torso_pitch.abs() > 0.1 || input.torso_roll.abs() > 0.2 || self.flip_is_the_players());
        let opening_flip_motor = !telem.feet_grounded
            && !telem.hands_grounded
            && !input.arm_tuck
            && self.has_real_airborne_spin();
        let firm_trick_land = trick_landing_pose > 0.05;
        let back = self.cart_full_back();
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.spine) {
            let t = sph_targets(pose.spine);
            let g = gain(auth.torso);
            let sp_stiff = if self.safety_roll.is_active() {
                6800.0
            } else if self.trick_program.is_active() {
                2400.0 * self.trick_program.stiffness_scale()
            } else if tight_ball_tuck || opening_flip_motor {
                2600.0
            } else if in_cartwheel_motor {
                2300.0
            } else if firm_trick_land {
                2000.0
            } else {
                1450.0 * g
            };
            let sp_damp = if self.safety_roll.is_active() {
                152.0
            } else if self.trick_program.is_active() {
                96.0 * self.trick_program.stiffness_scale().sqrt()
            } else if tight_ball_tuck || opening_flip_motor {
                100.0
            } else if in_cartwheel_motor {
                94.0
            } else if firm_trick_land {
                88.0
            } else {
                78.0 * g.sqrt()
            };
            let (sp_stiff, sp_damp) = if let Some([k, d]) = cork {
                (k, d)
            } else if wrapped {
                (2534.0, 100.0)
            } else if self.vault.is_airborne() {
                (
                    crate::vault::SPINE_HOLDS,
                    2.0 * crate::vault::SPINE_HOLDS.sqrt(),
                )
            } else {
                (sp_stiff, sp_damp)
            };
            let (sp_y_stiff, sp_y_damp) = if self.safety_roll.is_active() || wrapped {
                (2400.0, 96.0)
            } else {
                (800.0, 62.0)
            };
            let back = back.map(|b| b[0]);
            let [sp_stiff, sp_damp] = back.unwrap_or([sp_stiff, sp_damp]);
            let [sp_y_stiff, sp_y_damp] = back.map_or([sp_y_stiff, sp_y_damp], |b| b.map(|x| 0.5 * x));
            j.data.set_motor_position(JointAxis::AngX, t[0], sp_stiff, sp_damp);
            j.data.set_motor_position(JointAxis::AngY, t[1], sp_y_stiff, sp_y_damp);
            j.data.set_motor_position(JointAxis::AngZ, t[2], sp_stiff, sp_damp);
        }

        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.neck) {
            let t = sph_targets(pose.neck);
            let g = gain(auth.head);
            let neck_stiff = if firm_trick_land {
                4800.0
            } else if self.safety_roll.is_active() {
                3400.0
            } else if in_cartwheel_motor {
                2600.0
            } else if tight_ball_tuck || wrapped {
                2400.0
            } else {
                (260.0 + 520.0 * self.subconscious.head) * g
            };
            let neck_damp = if firm_trick_land {
                138.0
            } else if self.safety_roll.is_active() {
                116.0
            } else if in_cartwheel_motor {
                102.0
            } else if tight_ball_tuck || wrapped {
                98.0
            } else {
                (36.0 + 30.0 * self.subconscious.head) * g.sqrt()
            };
            let (neck_y_stiff, neck_y_damp) = if self.safety_roll.is_active() || wrapped {
                (2400.0, 96.0)
            } else {
                (750.0, 58.0)
            };
            let [neck_stiff, neck_damp] = back.map_or([neck_stiff, neck_damp], |b| b[1]);
            j.data.set_motor_position(JointAxis::AngX, t[0], neck_stiff, neck_damp);
            j.data.set_motor_position(JointAxis::AngY, t[1], neck_y_stiff, neck_y_damp);
            j.data.set_motor_position(JointAxis::AngZ, t[2], neck_stiff, neck_damp);
        }

        let wall_kick_arms = self.wall_kick.in_sequence() || self.wall_kick.foot_prep > 0.10;
        let (sh_stiff, sh_damp, el_stiff, el_damp) = if self.safety_roll.is_active() {
            (4600.0, 120.0, 4400.0, 114.0)
        } else if input.arm_tuck || wrapped {
            (7200.0, 130.0, 6400.0, 120.0)
        } else if wall_kick_arms {
            (4600.0, 114.0, 3400.0, 98.0)
        } else if in_cartwheel_motor {
            (2600.0, 96.0, 4000.0, 108.0)
        } else if jump_prep > 0.05
            || jump_launch > 0.05
            || self.speed_vault_timer > 0.0
            || (airborne_neutral && pelvis_linvel.y > 0.8)
        {
            (3900.0, 104.0, 2800.0, 90.0)
        } else {
            (2200.0, 92.0, 1950.0, 86.0)
        };

        let (sh_stiff, sh_damp, el_stiff, el_damp) = if wall_kick_arms || in_cartwheel_motor {
            (sh_stiff, sh_damp, el_stiff, el_damp)
        } else if self.trick_program.is_active() {
            let s = self.trick_program.stiffness_scale();
            let d = s.sqrt();
            (3600.0 * s, 104.0 * d, 3200.0 * s, 96.0 * d)
        } else {
            let g = gain(auth.arms[0].min(auth.arms[1]));
            (sh_stiff * g, sh_damp * g.sqrt(), el_stiff * g, el_damp * g.sqrt())
        };
        let torso_rot_inv = self.rigid_body_set[torso_h].rotation().inverse();
        // An arm across the chest is turned too far for motors that hold each axis by itself: it would circle around.
        let to_the_side = self.holds_the_arms_aside(&input);
        // Without any spin they come in softly, or they would throw the body round. The faster it spins, the harder they
        // have to hold on.
        let spin = (self.rigid_body_set[torso_h].angvel().norm() / HOLDS_ON_AT).min(1.0);
        let hold = |[still, spun]: [f32; 2]| still + (spun - still) * spin;
        let [el_stiff, el_damp] = if to_the_side { ELBOWS_ASIDE.map(hold) } else { [el_stiff, el_damp] };
        let shoulders = SHOULDERS_ASIDE.map(hold);
        let firm_arms = to_the_side
            .then_some(shoulders.into())
            .or_else(|| self.cart_full_arms())
            .or_else(|| self.corkscrew_arms())
            .or_else(|| self.butterfly_arms());
        let apply_shoulder = |joint_h: ImpulseJointHandle,
                              uarm_h: RigidBodyHandle,
                              euler: [f32; 3],
                              impulse_joints: &mut ImpulseJointSet,
                              bodies: &RigidBodySet| {
            let plain_air_attempt = self.push.phase == PushPhase::AirAttempt
                && !in_cartwheel_motor
                && self.cartwheel.punch_timer <= 0.0
                && !self.safety_roll.is_active()
                && !parkour_roll_prep
                && input.arm_raise <= 0.1;
            let overhead_vel_motor = firm_arms.is_some() || euler[0] > 1.65
                && !plain_air_attempt
                && (!input.arm_tuck || self.safety_roll.is_active() || parkour_roll_prep);
            if overhead_vel_motor {
                let q_cur_rel = torso_rot_inv * (*bodies[uarm_h].rotation());
                let q_des_rel = Rotation::from_euler_angles(euler[0], euler[1], euler[2]);
                let q_err_local = q_des_rel * q_cur_rel.inverse();
                let err_axis = q_err_local.scaled_axis();
                let (sh_kp, sh_max_w, sh_factor) = if let Some(m) = firm_arms {
                    m
                } else if in_cartwheel_motor
                    || self.cartwheel.punch_timer > 0.0
                    || self.safety_roll.is_active()
                    || input.arm_raise > 0.1
                {
                    (42.0_f32, 18.0_f32, 480.0_f32)
                } else {
                    let s = ((euler[0] - 1.65) / 0.60).clamp(0.0, 1.0);
                    (20.0 + 18.0 * s, 11.0 + 6.0 * s, 130.0 + 220.0 * s)
                };
                let raw_w = err_axis * sh_kp;
                let w_norm = raw_w.norm();
                let w_target = if w_norm > sh_max_w {
                    raw_w * (sh_max_w / w_norm)
                } else {
                    raw_w
                };
                if let Some(j) = impulse_joints.get_mut(joint_h) {
                    j.data.set_motor(JointAxis::AngX, 0.0, w_target.x, 0.0, sh_factor);
                    j.data.set_motor(JointAxis::AngY, 0.0, w_target.y, 0.0, sh_factor);
                    j.data.set_motor(JointAxis::AngZ, 0.0, w_target.z, 0.0, sh_factor);
                }
            } else if let Some(j) = impulse_joints.get_mut(joint_h) {
                let t = sph_targets(euler);
                j.data.set_motor(JointAxis::AngX, t[0], 0.0, sh_stiff, sh_damp);
                j.data.set_motor(JointAxis::AngY, t[1], 0.0, sh_stiff * 0.92, sh_damp);
                j.data.set_motor(JointAxis::AngZ, t[2], 0.0, sh_stiff * 0.95, sh_damp);
            }
        };

        let now = self.measure_joint_angles();
        let in_bend_cart_reach = (self.cartwheel.active && self.cartwheel.from_bend)
            || (input.arm_raise < -0.25
                && input.torso_pitch > 0.35
                && input.torso_pitch > input.torso_roll.abs() * 0.9);
        let roll_outward_arms = self.safety_roll.is_active() || parkour_roll_prep;
        let reach = |cur: f32, mut e: [f32; 3], side: f32| {
            if !in_bend_cart_reach {
                e[0] = e[0].clamp(cur - SHOULDER_LEAD, cur + SHOULDER_LEAD);
            }
            if roll_outward_arms {
                let splay = 0.30_f32;
                let (lim_y, lim_z) = if side < 0.0 {
                    (self.joint_limits.l_shoulder_y, self.joint_limits.l_shoulder_z)
                } else {
                    (self.joint_limits.r_shoulder_y, self.joint_limits.r_shoulder_z)
                };
                e[1] = (-side * splay * e[0].sin()).clamp(lim_y[0], lim_y[1]);
                e[2] = (side * splay * e[0].cos()).clamp(lim_z[0], lim_z[1]);
            }
            e
        };
        let (l_sh_t, r_sh_t) = (
            reach(now.l_shoulder[0], pose.l_shoulder, -1.0),
            reach(now.r_shoulder[0], pose.r_shoulder, 1.0),
        );
        apply_shoulder(
            self.rig.joints.l_shoulder,
            self.part_handle(BodyPart::LeftUpperArm),
            l_sh_t,
            &mut self.impulse_joint_set,
            &self.rigid_body_set,
        );
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.l_elbow) {
            j.data
                .set_motor_position(JointAxis::AngX, pose.l_elbow_x, el_stiff, el_damp);
        }
        apply_shoulder(
            self.rig.joints.r_shoulder,
            self.part_handle(BodyPart::RightUpperArm),
            r_sh_t,
            &mut self.impulse_joint_set,
            &self.rigid_body_set,
        );
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.r_elbow) {
            j.data
                .set_motor_position(JointAxis::AngX, pose.r_elbow_x, el_stiff, el_damp);
        }

        self.reach_with_hand();

        let wall_kick_legs = self.wall_kick.in_sequence() || self.wall_kick.foot_prep > 0.10;
        let (hip_stiff, hip_damp, hip_z_stiff, knee_stiff, knee_damp) =
            if self.safety_roll.is_active() {
                (7400.0, 142.0, 5200.0, 7400.0, 140.0)
            } else if let Some([k, d]) = self.cart_full_legs().or_else(|| self.corkscrew_legs()).or_else(|| self.butterfly_legs()).or_else(|| self.side_flip_legs(input.arm_tuck)).or_else(|| self.wall_flip_legs(input.arm_tuck)) {
                (k, d, k, 5200.0, 120.0)
            } else if input.arm_tuck && !telem.feet_grounded && !telem.hands_grounded {
                (5200.0, 122.0, 4800.0, 4400.0, 110.0)
            } else if wall_kick_legs {
                (5200.0, 122.0, 3400.0, 4600.0, 114.0)
            } else if self.speed_vault_timer > 0.0 {
                let (hips, knees) = (crate::vault::HIPS_HOLD, crate::vault::KNEES_HOLD);
                (hips, 1.75 * hips.sqrt(), hips, knees, 1.75 * knees.sqrt())
            } else if self.cartwheel.snapdown_timer > 0.0 && self.cartwheel.from_bend {
                // Crisp hip adduction/pike during front-cartwheel snap-down so both legs close
                // together and aim downward toward the concrete cleanly against wheel inertia!
                (3200.0, 108.0, 3800.0, 2400.0, 98.0)
            } else if in_cartwheel_motor {
                (2100.0, 96.0, 2800.0, 1800.0, 90.0)
            } else if self.run_blend > 0.35 && telem.feet_grounded && self.landing_crouch < 0.15 {
                (2600.0, 96.0, 1800.0, 2600.0, 94.0)
            } else {
                (1900.0, 96.0, 1500.0, 1600.0, 86.0)
            };

        let (hip_stiff, hip_damp, hip_z_stiff, knee_stiff, knee_damp) = if wall_kick_legs {
            (hip_stiff, hip_damp, hip_z_stiff, knee_stiff, knee_damp)
        } else if self.trick_program.is_active() {
            let s = self.trick_program.stiffness_scale();
            let d = s.sqrt();
            (
                3200.0 * s,
                104.0 * d,
                2600.0 * s,
                2800.0 * s,
                98.0 * d,
            )
        } else {
            let g = gain(auth.legs[0].min(auth.legs[1])) * (1.0 - 0.9 * physical);
            (
                hip_stiff * g,
                hip_damp * g.sqrt(),
                hip_z_stiff * g,
                knee_stiff * g,
                knee_damp * g.sqrt(),
            )
        };
        let hip_y_stiff = if let Some([k, _]) = self.cart_full_legs().or_else(|| self.corkscrew_legs()).or_else(|| self.butterfly_legs()) {
            k
        } else if wall_kick_legs {
            4200.0
        } else if self.safety_roll.is_active() {
            3200.0
        } else {
            1400.0
        };
        let hip_y_damp = if let Some([_, d]) = self.cart_full_legs().or_else(|| self.corkscrew_legs()).or_else(|| self.butterfly_legs()) {
            d
        } else if wall_kick_legs {
            108.0
        } else if self.safety_roll.is_active() {
            96.0
        } else {
            78.0
        };
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.l_hip) {
            let t = sph_targets(pose.l_hip);
            j.data.set_motor_position(JointAxis::AngX, t[0], hip_stiff, hip_damp);
            j.data.set_motor_position(JointAxis::AngY, t[1], hip_y_stiff, hip_y_damp);
            j.data.set_motor_position(JointAxis::AngZ, t[2], hip_z_stiff, hip_damp);
        }
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.l_knee) {
            j.data
                .set_motor_position(JointAxis::AngX, pose.l_knee_x, knee_stiff, knee_damp);
        }
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.r_hip) {
            let t = sph_targets(pose.r_hip);
            j.data.set_motor_position(JointAxis::AngX, t[0], hip_stiff, hip_damp);
            j.data.set_motor_position(JointAxis::AngY, t[1], hip_y_stiff, hip_y_damp);
            j.data.set_motor_position(JointAxis::AngZ, t[2], hip_z_stiff, hip_damp);
        }
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.r_knee) {
            j.data
                .set_motor_position(JointAxis::AngX, pose.r_knee_x, knee_stiff, knee_damp);
        }

        // 1b. Vestibular Head-Up Subconscious Reflex
        if pose.head_vestibular_strength > 0.05 {
            let head_iso = *self.rigid_body_set[head_h].position();
            let head_angvel = *self.rigid_body_set[head_h].angvel();
            let head_up = head_iso.rotation * Vector::y();
            let vest_gain = 20.0 * pose.head_vestibular_strength;
            let vest_damp = 1.25 * pose.head_vestibular_strength;
            let horiz_angvel = vector![head_angvel.x, 0.0, head_angvel.z];
            let vest_torque = head_up.cross(&Vector::y()) * vest_gain - horiz_angvel * vest_damp;
            self.rigid_body_set[head_h].add_torque(vest_torque, true);
        }
    }

    fn apply_grounded_locomotion(
        &mut self,
        pose: &crate::subconscious::CoordinatedPoseTargets,
        input: &LimbInput,
        telem: &PhysicsTelemetry,
        heading_fwd: Vector<Real>,
        wall_n: Vector<Real>,
        move_mag: f32,
    ) {
        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);
        let pelvis_iso = *self.rigid_body_set[pelvis_h].position();
        let pelvis_linvel = *self.rigid_body_set[pelvis_h].linvel();
        let pelvis_angvel = *self.rigid_body_set[pelvis_h].angvel();
        let torso_iso = *self.rigid_body_set[torso_h].position();
        let torso_linvel = *self.rigid_body_set[torso_h].linvel();
        let torso_up_w = torso_iso.rotation * Vector::y();

        let target_h = telem.ground_y + pose.target_pelvis_height;
        let height_err = target_h - pelvis_iso.translation.vector.y;
        let avg_vy = pelvis_linvel.y * 0.60 + torso_linvel.y * 0.40;
        let base_support = 875.0 * (0.65 + 0.35 * self.subconscious.pelvis).clamp(0.4, 1.0);
        let rel_h = pelvis_iso.translation.vector.y - telem.ground_y;
        let deep_quad_cushion =
            if self.ground_tuck < 0.15 && avg_vy < 0.0 && rel_h > 0.35 && rel_h < 0.76 {
                (0.76 - rel_h) * 5200.0
            } else {
                0.0
            };
        let vertical_support = (base_support + height_err * 2800.0 - avg_vy * 680.0 + deep_quad_cushion)
            .clamp(0.0, 3850.0);

        let max_ground_speed = 6.2 - 3.0 * self.ground_tuck;
        let cmd = vector![input.move_dir[0], 0.0, -input.move_dir[1]] * max_ground_speed;
        let cmd_speed = cmd.norm();
        let winds_up = self.corkscrew_faces(heading_fwd);
        let bent = self.butterfly_aims();
        let mut desired_vel = if let Some((_, _, slow)) = bent {
            heading_fwd * slow
        } else if self.push.is_side_flip() && cmd_speed > 1e-3 {
            cmd * 0.72
        } else if let Some((_, _, back)) = winds_up {
            pelvis_linvel * (-back / pelvis_linvel.norm().max(back))
        } else if let Some(keeps) = self.plants_both_feet() {
            pelvis_linvel.cap_magnitude(max_ground_speed) * keeps
        } else if cmd_speed > 1e-3 {
            let align = (cmd.dot(&heading_fwd) / cmd_speed).max(0.0);
            let sprint = ((self.gait_speed - SPRINT_TURN_FROM) / 2.0).clamp(0.0, 1.0);
            let cos_d = cmd.dot(&heading_fwd) / cmd_speed;
            let curve = 1.0 - 0.15 * (1.0 - cos_d);
            let align = align + (curve - align) * sprint;
            let along = heading_fwd * (cmd_speed * align);
            let k = ((telem.speed_horiz - 0.5) / 2.5).clamp(0.0, 1.0);
            cmd * (1.0 - k) + along * k
        } else {
            cmd
        };
        let going_along = matches!(self.walls.does, crate::walls::AtWall::Along(_));
        if telem.wall_contact && wall_n.norm_squared() > 0.5 && !going_along {
            let into = desired_vel.dot(&wall_n);
            let closing = -pelvis_linvel.dot(&wall_n);
            if into < 0.0
                && (closing < crate::collisions::STOPS_IN_A_STEP || self.collisions.let_go > 0.0)
            {
                let stop = if telem.low_obstacle_ahead {
                    0.34
                } else {
                    self.arms_length()
                };
                let room = (3.0 * (self.gap_ahead(-wall_n, telem) - stop)).max(-0.6);
                desired_vel -= wall_n * (into + room).min(0.0);
            }
        }
        desired_vel += self.lean_on_wall();
        let horiz_gain = if move_mag > 0.05 {
            175.0 + 55.0 * self.run_blend
        } else {
            220.0
        };
        let (support_scale, propulsion_scale) = if move_mag > 0.05 && self.run_blend > 0.08 {
            (
                self.locomotion_tuning.run_support_scale,
                self.locomotion_tuning.run_propulsion_scale,
            )
        } else {
            (1.0, 1.0)
        };
        let vertical_support = if self.push.phase == PushPhase::Gather {
            (850.0 + height_err * 4600.0 - avg_vy * 500.0).clamp(0.0, 3850.0)
        } else {
            vertical_support * support_scale
        };
        let most = if winds_up.is_some() || bent.is_some() { crate::corkscrew_form::BRAKES } else { 560.0 };
        let fx = ((desired_vel.x - pelvis_linvel.x) * horiz_gain).clamp(-most, most)
            * propulsion_scale;
        let fz = ((desired_vel.z - pelvis_linvel.z) * horiz_gain).clamp(-most, most)
            * propulsion_scale;

        let target_up = vector![
            pose.target_torso_up[0],
            pose.target_torso_up[1],
            pose.target_torso_up[2]
        ]
        .normalize();

        let pelvis_scale = self.subconscious.pelvis;
        let local_up = pelvis_iso.rotation * Vector::y();
        let local_fwd = pelvis_iso.rotation * (-Vector::z());
        let local_fwd_xz = vector![local_fwd.x, 0.0, local_fwd.z];
        let yaw_err = if local_fwd_xz.norm_squared() > 1e-4 {
            let lf = local_fwd_xz.normalize();
            let to = winds_up.map_or(heading_fwd, |w| w.0);
            lf.cross(&to).y.atan2(lf.dot(&to)) * winds_up.map_or(1.0, |w| w.1)
        } else {
            0.0
        };
        let yaw_align = (yaw_err * 115.0 * pelvis_scale).clamp(-160.0, 160.0);
        let tilt_torque = local_up.cross(&target_up) * (340.0 * pelvis_scale)
            + vector![0.0, yaw_align, 0.0]
            - pelvis_angvel * (24.0 * pelvis_scale);

        let (pelvis_h_share, torso_h_share) = if move_mag > 0.05 {
            (0.84, 0.16)
        } else {
            (0.60, 0.40)
        };
        self.ground_assist_force = [
            fx * (pelvis_h_share + torso_h_share),
            vertical_support,
            fz * (pelvis_h_share + torso_h_share),
        ];

        let torso_angvel = *self.rigid_body_set[torso_h].angvel();
        let torso_scale = self.subconscious.torso;
        let torso_yaw = (yaw_err * 78.0 * torso_scale).clamp(-120.0, 120.0);
        let torso_tilt = torso_up_w.cross(&target_up) * (310.0 * torso_scale)
            + vector![0.0, torso_yaw, 0.0]
            - torso_angvel * (26.0 * torso_scale);
        let mut forces = [
            vector![fx * pelvis_h_share, vertical_support * 0.58, fz * pelvis_h_share],
            vector![fx * torso_h_share, vertical_support * 0.42, fz * torso_h_share],
        ];
        let mut torques = [tilt_torque, torso_tilt];
        if let Some((aims, [k, d], _)) = bent {
            for (i, (iso, w)) in [(pelvis_iso, pelvis_angvel), (torso_iso, torso_angvel)].into_iter().enumerate() {
                let turn = (aims[i] * iso.rotation.inverse()).scaled_axis();
                torques[i] = turn * k - w * d;
            }
        }
        let held = 1.0 - self.collisions.let_go;
        if held < 1.0 {
            forces = forces.map(|f| vector![f.x * held, f.y * (0.4 + 0.6 * held), f.z * held]);
            let tip = self.tipped_over_feet(forces[0].y + forces[1].y);
            torques = torques.map(|t| t * held + tip * 0.5);
        }
        if self.fall.is_landing() {
            (forces, torques) = self.limit_to_soles(forces, torques);
        } else if self.fall.crossed
            && (0..2).all(|i| self.near_floor(i, crate::vault::SOLE_AT_FLOOR).is_none())
        {
            (forces, torques) = ([Vector::zeros(); 2], [Vector::zeros(); 2]);
        }
        for (h, (f, t)) in [pelvis_h, torso_h]
            .into_iter()
            .zip(forces.into_iter().zip(torques))
        {
            let rb = &mut self.rigid_body_set[h];
            rb.add_force(f, true);
            rb.add_torque(t, true);
        }
    }

    fn apply_takeoff_drive(&mut self, dt: f32) {
        if self.takeoff_drive.remaining <= 0.0 {
            return;
        }
        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let alpha = (dt / self.takeoff_drive.remaining).clamp(0.0, 1.0);
        let tv = vector![
            self.takeoff_drive.target_vel[0],
            self.takeoff_drive.target_vel[1],
            self.takeoff_drive.target_vel[2]
        ];
        let tw = vector![
            self.takeoff_drive.target_angvel[0],
            self.takeoff_drive.target_angvel[1],
            self.takeoff_drive.target_angvel[2]
        ];
        let pelvis_pos = self.rigid_body_set[pelvis_h].position().translation.vector;
        for &part in &BodyPart::ALL {
            let h = self.part_handle(part);
            let rb = &mut self.rigid_body_set[h];
            let r = rb.position().translation.vector - pelvis_pos;
            let v = *rb.linvel();
            let desired_v = if self.takeoff_drive.drive_angvel {
                tv + tw.cross(&r)
            } else {
                tv
            };
            rb.set_linvel(v + (desired_v - v) * alpha, true);
            if self.takeoff_drive.drive_angvel {
                let w = *rb.angvel();
                rb.set_angvel(w + (tw - w) * alpha, true);
            }
        }
        self.takeoff_drive.remaining = (self.takeoff_drive.remaining - dt).max(0.0);
    }

    fn apply_free_fall_physics(&mut self, telem: &PhysicsTelemetry, airborne_neutral: bool) {
        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);
        let pelvis_angvel = *self.rigid_body_set[pelvis_h].angvel();

        if telem.feet_grounded || telem.hands_grounded || self.takeoff_drive.remaining > 0.0 {
            self.air_momentum_latched = false;
            self.air_conserved_l_mag = 0.0;
            self.air_conserved_omega_mag = 0.0;
        }

        if !telem.feet_grounded && !telem.hands_grounded && self.takeoff_drive.remaining <= 0.0 {
            if !self.air_momentum_latched {
                let l_com = self.compute_angular_momentum_com();
                self.air_conserved_l_mag = l_com.norm();
                self.air_conserved_omega_mag = pelvis_angvel.norm();
                self.air_momentum_latched = true;
            }

            let pelvis_iso = *self.rigid_body_set[pelvis_h].position();
            if airborne_neutral {
                let local_up = pelvis_iso.rotation * Vector::y();
                let p_w = *self.rigid_body_set[pelvis_h].angvel();
                let p_horiz_w = vector![p_w.x, 0.0, p_w.z];
                let up_cross = local_up.cross(&Vector::y());
                let pitch_roll_spot =
                    vector![up_cross.x, 0.0, up_cross.z] * 140.0 - p_horiz_w * 18.0;
                self.rigid_body_set[pelvis_h].add_torque(pitch_roll_spot, true);

                let torso_iso = *self.rigid_body_set[torso_h].position();
                let torso_ang = *self.rigid_body_set[torso_h].angvel();
                let t_horiz_w = vector![torso_ang.x, 0.0, torso_ang.z];
                let t_cross = (torso_iso.rotation * Vector::y()).cross(&Vector::y());
                let t_spot = vector![t_cross.x, 0.0, t_cross.z] * 115.0 - t_horiz_w * 15.0;
                self.rigid_body_set[torso_h].add_torque(t_spot, true);
            }
        }
    }

    /// Applies smooth, critically-damped separation forces between non-adjacent body capsules
    /// whenever they come within a 1.5 cm safety cushion, preventing limbs from ever intersecting.
    pub(crate) fn apply_self_collision_repulsion(&mut self) {
        let seg = |rbs: &RigidBodySet, h: RigidBodyHandle, half_len: f32| -> (Vector<Real>, Vector<Real>) {
            let iso = *rbs[h].position();
            let p = iso.translation.vector;
            let up = iso.rotation * Vector::y();
            (p - up * half_len, p + up * half_len)
        };

        let torso_h = self.part_handle(BodyPart::Torso);
        let torso_rot = self.rigid_body_set[torso_h].position().rotation;
        let torso_fwd = torso_rot * (-Vector::z());
        let torso_up = torso_rot * Vector::y();

        // (part_a, half_a, rad_a, part_b, half_b, rad_b, push_both)
        let pairs: [(BodyPart, f32, f32, BodyPart, f32, f32, bool); 10] = [
            (BodyPart::LeftForearm, 0.12, 0.052, BodyPart::Torso, 0.16, 0.125, false),
            (BodyPart::RightForearm, 0.12, 0.052, BodyPart::Torso, 0.16, 0.125, false),
            (BodyPart::LeftForearm, 0.12, 0.052, BodyPart::Head, 0.0, 0.125, false),
            (BodyPart::RightForearm, 0.12, 0.052, BodyPart::Head, 0.0, 0.125, false),
            (BodyPart::LeftForearm, 0.12, 0.052, BodyPart::RightForearm, 0.12, 0.052, true),
            (BodyPart::LeftThigh, 0.16, 0.072, BodyPart::RightThigh, 0.16, 0.072, true),
            (BodyPart::LeftShin, 0.18, 0.062, BodyPart::RightShin, 0.18, 0.062, true),
            (BodyPart::LeftForearm, 0.12, 0.052, BodyPart::LeftThigh, 0.16, 0.072, false),
            (BodyPart::RightForearm, 0.12, 0.052, BodyPart::RightThigh, 0.16, 0.072, false),
            (BodyPart::LeftUpperArm, 0.11, 0.055, BodyPart::RightUpperArm, 0.11, 0.055, true),
        ];

        let cushion = 0.014;
        for (pa, ha, ra, pb, hb, rb, push_both) in pairs {
            let ha_body = self.part_handle(pa);
            let hb_body = self.part_handle(pb);
            let (a0, a1) = seg(&self.rigid_body_set, ha_body, ha);
            let (b0, b1) = seg(&self.rigid_body_set, hb_body, hb);
            let (c1, c2, dist) = segment_closest_points(a0, a1, b0, b1);
            let min_dist = ra + rb + cushion;
            if dist < min_dist {
                let pen = min_dist - dist;
                let dir = if dist > 1e-4 {
                    (c1 - c2) / dist
                } else if pb == BodyPart::Torso || pb == BodyPart::Head {
                    torso_fwd
                } else {
                    torso_up
                };
                let va = *self.rigid_body_set[ha_body].linvel();
                let vb = *self.rigid_body_set[hb_body].linvel();
                let rel_vn = (va - vb).dot(&dir);
                let force_mag = (pen * 3800.0 - rel_vn.min(0.0) * 65.0).clamp(0.0, 220.0);
                let f = dir * force_mag;
                if push_both {
                    self.rigid_body_set[ha_body].add_force(f * 0.5, true);
                    self.rigid_body_set[hb_body].add_force(-f * 0.5, true);
                } else {
                    self.rigid_body_set[ha_body].add_force(f, true);
                    // (In a vault nothing but the hand pushes on the body as a whole.)
                    if self.vault.is_airborne() {
                        self.rigid_body_set[hb_body].add_force(-f, true);
                    }
                }
            }
        }
    }

    /// Strictly projects all 10 articulated joints top-down into realistic human anatomical
    /// range-of-motion bounds (`AnatomicalJointLimits`), preserving welded joint anchors and
    /// damping outward angular velocity whenever a hard anatomical stop is reached.
    fn enforce_anatomical_joint_limits(&mut self) {
        // Moving parts by hand would push a limp body into the floor it lies on. It has joint stops
        // of its own (`push_off_joint_stops` in falling.rs).
        if self.fall.phase == crate::falling::FallPhase::Limp {
            return;
        }
        // First clear any non-adjacent limb self-penetration by pivoting arms at 3-DOF shoulders
        // and legs at 3-DOF hips, then strictly project all 10 joints into human anatomical ROM!
        self.project_self_collision_clearances();

        let lim = self.joint_limits;
        let constraints: [(
            BodyPart,
            Vector<Real>,
            BodyPart,
            Vector<Real>,
            [f32; 2],
            [f32; 2],
            [f32; 2],
        ); 10] = [
            (
                BodyPart::Pelvis,
                vector![0.0, 0.11, 0.0],
                BodyPart::Torso,
                vector![0.0, -0.20, 0.0],
                lim.spine_x,
                lim.spine_y,
                lim.spine_z,
            ),
            (
                BodyPart::Torso,
                vector![0.0, 0.22, 0.0],
                BodyPart::Head,
                vector![0.0, -0.13, 0.0],
                lim.neck_x,
                lim.neck_y,
                lim.neck_z,
            ),
            (
                BodyPart::Torso,
                vector![-0.21, 0.16, 0.0],
                BodyPart::LeftUpperArm,
                vector![0.0, 0.13, 0.0],
                lim.l_shoulder_x,
                lim.l_shoulder_y,
                lim.l_shoulder_z,
            ),
            (
                BodyPart::LeftUpperArm,
                vector![0.0, -0.14, 0.0],
                BodyPart::LeftForearm,
                vector![0.0, 0.14, 0.0],
                lim.elbow_x,
                [0.0, 0.0],
                [0.0, 0.0],
            ),
            (
                BodyPart::Torso,
                vector![0.21, 0.16, 0.0],
                BodyPart::RightUpperArm,
                vector![0.0, 0.13, 0.0],
                lim.r_shoulder_x,
                lim.r_shoulder_y,
                lim.r_shoulder_z,
            ),
            (
                BodyPart::RightUpperArm,
                vector![0.0, -0.14, 0.0],
                BodyPart::RightForearm,
                vector![0.0, 0.14, 0.0],
                lim.elbow_x,
                [0.0, 0.0],
                [0.0, 0.0],
            ),
            (
                BodyPart::Pelvis,
                vector![-0.11, -0.09, 0.0],
                BodyPart::LeftThigh,
                vector![0.0, 0.19, 0.0],
                lim.l_hip_x,
                lim.l_hip_y,
                lim.l_hip_z,
            ),
            (
                BodyPart::LeftThigh,
                vector![0.0, -0.21, 0.0],
                BodyPart::LeftShin,
                vector![0.0, 0.21, 0.0],
                lim.knee_x,
                [0.0, 0.0],
                [0.0, 0.0],
            ),
            (
                BodyPart::Pelvis,
                vector![0.11, -0.09, 0.0],
                BodyPart::RightThigh,
                vector![0.0, 0.19, 0.0],
                lim.r_hip_x,
                lim.r_hip_y,
                lim.r_hip_z,
            ),
            (
                BodyPart::RightThigh,
                vector![0.0, -0.21, 0.0],
                BodyPart::RightShin,
                vector![0.0, 0.21, 0.0],
                lim.knee_x,
                [0.0, 0.0],
                [0.0, 0.0],
            ),
        ];

        for (p_part, p_anchor, c_part, c_anchor, lx, ly, lz) in constraints {
            let p_iso = *self.rigid_body_set[self.part_handle(p_part)].position();
            let p_angvel = *self.rigid_body_set[self.part_handle(p_part)].angvel();
            let c_h = self.part_handle(c_part);
            let c_iso = *self.rigid_body_set[c_h].position();
            let c_angvel = *self.rigid_body_set[c_h].angvel();

            let q_rel = p_iso.rotation.inverse() * c_iso.rotation;
            let (rx, ry, rz) = q_rel.euler_angles();
            // An arm that swings past straight up is stopped there, and not behind the back on the far side.
            let turn = 2.0 * std::f32::consts::PI;
            let rx = if rx < lx[0] && rx + turn - lx[1] < lx[0] - rx { rx + turn } else { rx };

            let cx = rx.clamp(lx[0], lx[1]);
            let cy = ry.clamp(ly[0], ly[1]);
            let cz = rz.clamp(lz[0], lz[1]);

            if (cx - rx).abs() > 1e-4 || (cy - ry).abs() > 1e-4 || (cz - rz).abs() > 1e-4 {
                let clamped_rel = Rotation::from_euler_angles(cx, cy, cz);
                let new_rot = p_iso.rotation * clamped_rel;
                // Keep joint anchor welded seamlessly to parent's anchor!
                let anchor_world = p_iso.translation.vector + p_iso.rotation * p_anchor;
                let new_pos = anchor_world - new_rot * c_anchor;

                // Damp relative outward angular velocity so the limb settles smoothly at the stop
                let rel_w = p_iso.rotation.inverse() * (c_angvel - p_angvel);
                let wx = if (rx < lx[0] && rel_w.x < 0.0) || (rx > lx[1] && rel_w.x > 0.0) {
                    0.0
                } else {
                    rel_w.x
                };
                let wy = if (ry < ly[0] && rel_w.y < 0.0) || (ry > ly[1] && rel_w.y > 0.0) {
                    0.0
                } else {
                    rel_w.y
                };
                let wz = if (rz < lz[0] && rel_w.z < 0.0) || (rz > lz[1] && rel_w.z > 0.0) {
                    0.0
                } else {
                    rel_w.z
                };
                let new_w = p_angvel + p_iso.rotation * vector![wx, wy, wz];

                let rb = &mut self.rigid_body_set[c_h];
                rb.set_position(Isometry::from_parts(Translation::from(new_pos), new_rot), false);
                rb.set_angvel(new_w, false);
            }

            // During a Parkour Safety Roll, never let ground contact or inertia pinch either
            // upper arm inward across its shoulder plane (keeps elbows >= shoulder width apart!).
            if self.safety_roll.is_active()
                && matches!(c_part, BodyPart::LeftUpperArm | BodyPart::RightUpperArm)
            {
                let (side, forearm_part) = if c_part == BodyPart::LeftUpperArm {
                    (-1.0_f32, BodyPart::LeftForearm)
                } else {
                    (1.0_f32, BodyPart::RightForearm)
                };
                let c_iso_now = *self.rigid_body_set[c_h].position();
                let q_rel_now = p_iso.rotation.inverse() * c_iso_now.rotation;
                let d_loc = q_rel_now * vector![0.0, -1.0, 0.0];
                let min_out = 0.08_f32;
                if side * d_loc.x < min_out {
                    let yz_sq = (d_loc.y * d_loc.y + d_loc.z * d_loc.z).max(1e-5);
                    let scale = ((1.0 - min_out * min_out).max(0.0) / yz_sq).sqrt();
                    let d_out = vector![side * min_out, d_loc.y * scale, d_loc.z * scale].normalize();
                    if let Some(swing) = Rotation::rotation_between(&d_loc, &d_out) {
                        let world_delta = p_iso.rotation * swing * p_iso.rotation.inverse();
                        let anchor_world = p_iso.translation.vector + p_iso.rotation * p_anchor;
                        for arm_part in [c_part, forearm_part] {
                            let h = self.part_handle(arm_part);
                            let iso = *self.rigid_body_set[h].position();
                            let rel_pos = iso.translation.vector - anchor_world;
                            let new_pos = anchor_world + world_delta * rel_pos;
                            let new_rot = world_delta * iso.rotation;
                            self.rigid_body_set[h].set_position(
                                Isometry::from_parts(Translation::from(new_pos), new_rot),
                                false,
                            );
                        }
                    }
                }
            }
        }
    }

    /// Anchor-preserving geometric self-collision clearance pass: pivots whole arm chains around
    /// their 3-DOF shoulder joints and whole leg chains around their 3-DOF hip joints so non-adjacent
    /// body parts glide cleanly past each other while keeping 1-DOF elbows & knees strictly valid!
    fn project_self_collision_clearances(&mut self) {
        let seg = |rbs: &RigidBodySet, h: RigidBodyHandle, half_len: f32| -> (Vector<Real>, Vector<Real>) {
            let iso = *rbs[h].position();
            let p = iso.translation.vector;
            let up = iso.rotation * Vector::y();
            (p - up * half_len, p + up * half_len)
        };

        // Rigidly rotate a 2-link limb chain (upper + lower) around its 3-DOF root joint pivot
        let nudge_chain = |rbs: &mut RigidBodySet,
                           root_h: RigidBodyHandle,
                           root_anchor: Vector<Real>,
                           upper_h: RigidBodyHandle,
                           lower_h: RigidBodyHandle,
                           contact_pt: Vector<Real>,
                           push_dir: Vector<Real>,
                           pen: f32| {
            let root_iso = *rbs[root_h].position();
            let pivot = root_iso.translation.vector + root_iso.rotation * root_anchor;
            let r = contact_pt - pivot;
            let r_len = r.norm().max(0.18);
            let axis = r.cross(&push_dir);
            let axis_n = axis.norm();
            if axis_n < 1e-4 {
                return;
            }
            let ang = ((pen + 0.005) / r_len).clamp(0.0, 0.42);
            let dq = Rotation::from_axis_angle(&nalgebra::Unit::new_normalize(axis / axis_n), ang);
            for h in [upper_h, lower_h] {
                let iso = *rbs[h].position();
                let new_pos = pivot + dq * (iso.translation.vector - pivot);
                let new_rot = dq * iso.rotation;
                rbs[h].set_position(Isometry::from_parts(Translation::from(new_pos), new_rot), false);
            }
        };

        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);
        let head_h = self.part_handle(BodyPart::Head);
        let lu_h = self.part_handle(BodyPart::LeftUpperArm);
        let lf_h = self.part_handle(BodyPart::LeftForearm);
        let ru_h = self.part_handle(BodyPart::RightUpperArm);
        let rf_h = self.part_handle(BodyPart::RightForearm);
        let lt_h = self.part_handle(BodyPart::LeftThigh);
        let ls_h = self.part_handle(BodyPart::LeftShin);
        let rt_h = self.part_handle(BodyPart::RightThigh);
        let rs_h = self.part_handle(BodyPart::RightShin);

        let torso_rot = self.rigid_body_set[torso_h].position().rotation;
        let torso_fwd = torso_rot * (-Vector::z());
        let torso_up = torso_rot * Vector::y();
        let torso_right = torso_rot * Vector::x();

        for _ in 0..2 {
            // 1. Forearms vs Torso & Head (pivot entire arm outward at 3-DOF Shoulder!)
            for (sh_anchor, u_h, f_h, side_out) in [
                (vector![-0.21, 0.16, 0.0], lu_h, lf_h, -torso_right),
                (vector![0.21, 0.16, 0.0], ru_h, rf_h, torso_right),
            ] {
                for (obs_h, obs_half, obs_rad) in [(torso_h, 0.16, 0.120), (head_h, 0.0, 0.120)] {
                    let (a0, a1) = seg(&self.rigid_body_set, f_h, 0.12);
                    let (b0, b1) = seg(&self.rigid_body_set, obs_h, obs_half);
                    let (c1, c2, d) = segment_closest_points(a0, a1, b0, b1);
                    let min_d = 0.050 + obs_rad;
                    if d < min_d {
                        let dir = if d > 1e-4 {
                            (c1 - c2) / d
                        } else {
                            (torso_fwd * 0.75 + side_out * 0.65).normalize()
                        };
                        nudge_chain(
                            &mut self.rigid_body_set,
                            torso_h,
                            sh_anchor,
                            u_h,
                            f_h,
                            c1,
                            dir,
                            min_d - d,
                        );
                    }
                }
            }

            // 2. Left Forearm vs Right Forearm (separate smoothly via 3-DOF Shoulders!)
            {
                let (a0, a1) = seg(&self.rigid_body_set, lf_h, 0.12);
                let (b0, b1) = seg(&self.rigid_body_set, rf_h, 0.12);
                let (c1, c2, d) = segment_closest_points(a0, a1, b0, b1);
                let min_d = 0.052 + 0.052;
                if d < min_d {
                    let dir = if d > 1e-4 { (c1 - c2) / d } else { torso_up };
                    let pen = (min_d - d) * 0.55;
                    nudge_chain(
                        &mut self.rigid_body_set,
                        torso_h,
                        vector![-0.21, 0.16, 0.0],
                        lu_h,
                        lf_h,
                        c1,
                        dir,
                        pen,
                    );
                    nudge_chain(
                        &mut self.rigid_body_set,
                        torso_h,
                        vector![0.21, 0.16, 0.0],
                        ru_h,
                        rf_h,
                        c2,
                        -dir,
                        pen,
                    );
                }
            }

            // 3. Left Thigh vs Right Thigh & Left Shin vs Right Shin (pivot whole legs at 3-DOF Hips!)
            for (la_h, lb_h, half_len, min_d) in [
                (lt_h, rt_h, 0.16, 0.070 + 0.070),
                (ls_h, rs_h, 0.18, 0.060 + 0.060),
            ] {
                let (a0, a1) = seg(&self.rigid_body_set, la_h, half_len);
                let (b0, b1) = seg(&self.rigid_body_set, lb_h, half_len);
                let (c1, c2, d) = segment_closest_points(a0, a1, b0, b1);
                if d < min_d {
                    let dir = if d > 1e-4 { (c1 - c2) / d } else { -torso_right };
                    let pen = (min_d - d) * 0.55;
                    nudge_chain(
                        &mut self.rigid_body_set,
                        pelvis_h,
                        vector![-0.11, -0.09, 0.0],
                        lt_h,
                        ls_h,
                        c1,
                        dir,
                        pen,
                    );
                    nudge_chain(
                        &mut self.rigid_body_set,
                        pelvis_h,
                        vector![0.11, -0.09, 0.0],
                        rt_h,
                        rs_h,
                        c2,
                        -dir,
                        pen,
                    );
                }
            }

            // 4. Forearms vs same-side Thighs (prevent hands/forearms clipping thighs on landing/tuck)
            for (sh_anchor, u_h, f_h, th_h, side_out) in [
                (vector![-0.21, 0.16, 0.0], lu_h, lf_h, lt_h, -torso_right),
                (vector![0.21, 0.16, 0.0], ru_h, rf_h, rt_h, torso_right),
            ] {
                let (a0, a1) = seg(&self.rigid_body_set, f_h, 0.12);
                let (b0, b1) = seg(&self.rigid_body_set, th_h, 0.16);
                let (c1, c2, d) = segment_closest_points(a0, a1, b0, b1);
                let min_d = 0.050 + 0.072;
                if d < min_d {
                    let dir = if d > 1e-4 {
                        (c1 - c2) / d
                    } else {
                        (side_out * 0.7 + torso_up * 0.7).normalize()
                    };
                    nudge_chain(
                        &mut self.rigid_body_set,
                        torso_h,
                        sh_anchor,
                        u_h,
                        f_h,
                        c1,
                        dir,
                        min_d - d,
                    );
                }
            }
        }
    }

    /// Measures current relative joint angles (radians) for all 10 articulated joints using
    /// `q_rel = q_parent^-1 * q_child` intrinsic XYZ Euler angles (gimbal-free across human ROM).
    pub fn measure_joint_angles(&self) -> JointAngles {
        let rel_angles = |parent: BodyPart, child: BodyPart| -> [f32; 3] {
            let r1 = self.rigid_body_set[self.part_handle(parent)].position().rotation;
            let r2 = self.rigid_body_set[self.part_handle(child)].position().rotation;
            let q = r1.inverse() * r2;
            let (rx, ry, rz) = q.euler_angles();
            [rx, ry, rz]
        };

        JointAngles {
            spine: rel_angles(BodyPart::Pelvis, BodyPart::Torso),
            neck: rel_angles(BodyPart::Torso, BodyPart::Head),
            l_shoulder: rel_angles(BodyPart::Torso, BodyPart::LeftUpperArm),
            l_elbow_x: rel_angles(BodyPart::LeftUpperArm, BodyPart::LeftForearm)[0],
            r_shoulder: rel_angles(BodyPart::Torso, BodyPart::RightUpperArm),
            r_elbow_x: rel_angles(BodyPart::RightUpperArm, BodyPart::RightForearm)[0],
            l_hip: rel_angles(BodyPart::Pelvis, BodyPart::LeftThigh),
            l_knee_x: rel_angles(BodyPart::LeftThigh, BodyPart::LeftShin)[0],
            r_hip: rel_angles(BodyPart::Pelvis, BodyPart::RightThigh),
            r_knee_x: rel_angles(BodyPart::RightThigh, BodyPart::RightShin)[0],
        }
    }

    /// Computes exact 3D capsule/segment clearances (in meters) between all non-adjacent limb pairs.
    /// Negative values indicate physical interpenetration between two body parts!
    pub fn measure_self_clearances(&self) -> SelfCollisionReport {
        // Segment endpoints (in world space) + effective collision radius per body part
        let seg = |part: BodyPart, half_len: f32| -> (Vector<Real>, Vector<Real>) {
            let iso = *self.rigid_body_set[self.part_handle(part)].position();
            let p = iso.translation.vector;
            let up = iso.rotation * Vector::y();
            (p - up * half_len, p + up * half_len)
        };

        let torso = seg(BodyPart::Torso, 0.16);
        let head = seg(BodyPart::Head, 0.0);
        let l_uarm = seg(BodyPart::LeftUpperArm, 0.11);
        let l_farm = seg(BodyPart::LeftForearm, 0.12);
        let r_uarm = seg(BodyPart::RightUpperArm, 0.11);
        let r_farm = seg(BodyPart::RightForearm, 0.12);
        let l_thigh = seg(BodyPart::LeftThigh, 0.16);
        let l_shin = seg(BodyPart::LeftShin, 0.18);
        let r_thigh = seg(BodyPart::RightThigh, 0.16);
        let r_shin = seg(BodyPart::RightShin, 0.18);

        let pairs: [(&'static str, (Vector<Real>, Vector<Real>), f32, (Vector<Real>, Vector<Real>), f32); 12] = [
            ("L_Forearm vs Torso", l_farm, 0.048, torso, 0.115),
            ("R_Forearm vs Torso", r_farm, 0.048, torso, 0.115),
            ("L_Forearm vs Head", l_farm, 0.048, head, 0.115),
            ("R_Forearm vs Head", r_farm, 0.048, head, 0.115),
            ("L_Forearm vs R_Forearm", l_farm, 0.048, r_farm, 0.048),
            ("L_UpperArm vs R_UpperArm", l_uarm, 0.052, r_uarm, 0.052),
            ("L_Thigh vs R_Thigh", l_thigh, 0.068, r_thigh, 0.068),
            ("L_Shin vs R_Shin", l_shin, 0.058, r_shin, 0.058),
            ("L_Shin vs R_Thigh", l_shin, 0.058, r_thigh, 0.068),
            ("R_Shin vs L_Thigh", r_shin, 0.058, l_thigh, 0.068),
            ("L_Forearm vs L_Thigh", l_farm, 0.048, l_thigh, 0.068),
            ("R_Forearm vs R_Thigh", r_farm, 0.048, r_thigh, 0.068),
        ];

        let mut worst_clearance = f32::MAX;
        let mut worst_pair = "none";
        let mut leg_clearance = f32::MAX;
        let mut arm_torso_clearance = f32::MAX;
        let mut arm_arm_clearance = f32::MAX;

        for (name, (a0, a1), ra, (b0, b1), rb) in pairs {
            let d = segment_distance(a0, a1, b0, b1) - (ra + rb);
            if d < worst_clearance {
                worst_clearance = d;
                worst_pair = name;
            }
            if name.contains("Thigh") && (name.contains("Shin") || name.contains("R_Thigh"))
                || name == "L_Shin vs R_Shin"
            {
                leg_clearance = leg_clearance.min(d);
            }
            if name.contains("vs Torso") || name.contains("vs Head") {
                arm_torso_clearance = arm_torso_clearance.min(d);
            }
            if name == "L_Forearm vs R_Forearm" || name == "L_UpperArm vs R_UpperArm" {
                arm_arm_clearance = arm_arm_clearance.min(d);
            }
        }

        SelfCollisionReport {
            worst_clearance,
            worst_pair,
            leg_clearance,
            arm_torso_clearance,
            arm_arm_clearance,
        }
    }

    pub(crate) fn env_query_filter() -> QueryFilter<'static> {
        QueryFilter::default().groups(InteractionGroups::new(Group::GROUP_2, Group::GROUP_2))
    }

    /// Casts a downward ray from `(x, start_y, z)` against static environment colliders only,
    /// returning the top surface elevation `y` if hit (defaults to `0.0`).
    pub(crate) fn sample_surface_y(&self, x: f32, start_y: f32, z: f32, max_dist: f32) -> f32 {
        let ray = Ray::new(point![x, start_y, z], vector![0.0, -1.0, 0.0]);
        if let Some((_, hit)) = self.query_pipeline.cast_ray_and_get_normal(
            &self.rigid_body_set,
            &self.collider_set,
            &ray,
            max_dist,
            false,
            Self::env_query_filter(),
        ) {
            if hit.normal.y > 0.45 {
                return (start_y - hit.time_of_impact).max(0.0);
            }
        }
        0.0
    }

    /// Probes for nearby vertical walls or vaultable parkour obstacles around the character.
    fn probe_walls_and_obstacles(
        &self,
        pelvis_pos: Vector<Real>,
        ground_y: f32,
        heading_fwd: Vector<Real>,
        heading_right: Vector<Real>,
    ) -> (bool, [f32; 3], bool, f32) {
        let filter = Self::env_query_filter();
        let probe_dirs = [
            heading_fwd,
            heading_right,
            -heading_right,
            -heading_fwd,
            (heading_fwd + heading_right).normalize(),
            (heading_fwd - heading_right).normalize(),
        ];

        let mut closest_dist = f32::MAX;
        let mut closest_normal = [0.0_f32, 0.0, 0.0];
        let mut wall_contact = false;
        let mut low_obstacle_ahead = false;
        let mut obstacle_top_y = ground_y;

        // Check chest & mid-shin heights so both tall walls and waist-high crates are sensed accurately
        for &probe_y in &[pelvis_pos.y + 0.12, (pelvis_pos.y - 0.32).max(ground_y + 0.25)] {
            for (dir_idx, &dir) in probe_dirs.iter().enumerate() {
                let ray = Ray::new(point![pelvis_pos.x, probe_y, pelvis_pos.z], dir);
                if let Some((_, hit)) = self.query_pipeline.cast_ray_and_get_normal(
                    &self.rigid_body_set,
                    &self.collider_set,
                    &ray,
                    0.72,
                    true,
                    filter,
                ) {
                    if hit.normal.y.abs() < 0.35 && hit.time_of_impact < closest_dist {
                        closest_dist = hit.time_of_impact;
                        let n = vector![hit.normal.x, 0.0, hit.normal.z];
                        if n.norm_squared() > 1e-4 {
                            let nu = n.normalize();
                            closest_normal = [nu.x, 0.0, nu.z];
                            wall_contact = true;
                        }
                    }

                    // Specifically check if a forward-facing obstacle is vaultable (thin rail / plinth / crate / container)
                    if dir_idx == 0 && hit.normal.y.abs() < 0.35 && hit.time_of_impact < 0.78 {
                        let top_near = self.sample_surface_y(
                            pelvis_pos.x + dir.x * (hit.time_of_impact + 0.10),
                            ground_y + 2.35,
                            pelvis_pos.z + dir.z * (hit.time_of_impact + 0.10),
                            2.6,
                        );
                        let top_far = self.sample_surface_y(
                            pelvis_pos.x + dir.x * (hit.time_of_impact + 0.32),
                            ground_y + 2.35,
                            pelvis_pos.z + dir.z * (hit.time_of_impact + 0.32),
                            2.6,
                        );
                        let top_y = top_near.max(top_far);
                        let rel_h = top_y - ground_y;
                        if rel_h >= 0.35 && rel_h <= 1.55 {
                            low_obstacle_ahead = true;
                            obstacle_top_y = obstacle_top_y.max(top_y);
                        }
                    }
                }
            }
        }

        (wall_contact, closest_normal, low_obstacle_ahead, obstacle_top_y)
    }

    /// Per-leg physical floor contact `[left, right]`: true when that shin collider has an
    /// active contact with an upward-facing surface (|normal.y| > 0.55).
    pub fn foot_floor_contacts(&self) -> [bool; 2] {
        let has = |part: BodyPart| -> bool {
            let ch = self.rig.colliders[part as usize];
            self.narrow_phase.contact_pairs_with(ch).any(|pair| {
                pair.has_any_active_contact
                    && pair
                        .manifolds
                        .iter()
                        .any(|m| !m.points.is_empty() && m.data.normal.y.abs() > 0.55)
            })
        };
        [has(BodyPart::LeftShin), has(BodyPart::RightShin)]
    }

    /// Total mass of the 11 ragdoll bodies (kg).
    pub fn rig_mass(&self) -> f32 {
        self.rig.bodies.iter().map(|&h| self.rigid_body_set[h].mass()).sum()
    }

    /// Which feet the gait clock puts in stance `[left, right]`: from the mocap reference's contact
    /// labels while it drives the gait, otherwise the procedural rule (stance while the hip sweeps
    /// back). Says nothing about actual floor contact.
    pub fn gait_phase_stance(&self, speed_horiz: f32) -> [bool; 2] {
        match &self.run_reference {
            Some(r) if self.reference_weight(speed_horiz) > 0.5 => {
                r.sample(crate::mocap_reference::cycle_phase_from_gait(self.gait_phase)).contact
            }
            _ => [
                self.gait_phase.cos() < 0.15,
                (self.gait_phase + std::f32::consts::PI).cos() < 0.15,
            ],
        }
    }

    /// The share of its usual size that a turning number has after the edits.
    fn turn_edit(&self, n: Number) -> f32 {
        1.0 + 0.01 * self.run_edits.at_speed(self.gait_speed).number(n)
    }

    /// Landing at a run is one more stride: the foot in front has just touched down, the other one
    /// swings through next.
    pub(crate) fn carry_on_the_stride(&mut self, telem: &PhysicsTelemetry) {
        let ahead = |p: [f32; 3]| -p[0] * self.facing_yaw.sin() - p[2] * self.facing_yaw.cos();
        let left_leads = ahead(telem.left_foot_pos) > ahead(telem.right_foot_pos);
        // At a sine of +1 the left foot strikes the floor, at -1 it pushes off behind.
        let struck = std::f32::consts::PI - LANDED_STRIDE;
        self.gait_phase = if left_leads { struck } else { struck + std::f32::consts::PI } % std::f32::consts::TAU;
        self.run_blend = self.run_blend.max((telem.speed_horiz / crate::falling::FULL_RUN).min(1.0));
    }

    /// Steps the visual foot planner from the current body poses.
    fn update_foot_lock(&mut self, dt: f32, prev_gait_phase: f32) {
        if !self.visual.foot_lock_enabled {
            self.visual.foot_lock.reset();
            return;
        }
        let telem = self.compute_telemetry();
        let dphi = (self.gait_phase - prev_gait_phase).rem_euclid(std::f32::consts::TAU);
        // A settled run keeps its planted feet through brief bounces of the supported body off
        // the floor (up to `FOOT_LOCK_GRACE` s), but not through jumps, rolls or vaults.
        const FOOT_LOCK_GRACE: f32 = 0.3;
        let settled = (self.steady_run_time > 0.15 || self.fall.is_running_on() && !self.fall.vaulted)
            && self.run_blend > 0.15
            && telem.feet_grounded
            && self.collisions.physical <= 0.0
            && !self.cartwheeling;
        // (A cartwheel ends it too: the hands go down and the legs over.)
        let interrupted = self.takeoff_drive.remaining > 0.0
            || self.cartwheeling
            || self.push.phase != crate::push_off::PushPhase::Idle
            || self.push.launched
            || self.safety_roll.is_active()
            || self.speed_vault_timer > 0.0
            // Off a ledge there is no floor for the next step.
            || telem.height_above_ground > 1.25
            || self.run_blend <= 0.15;
        self.visual.foot_lock_grace = if settled {
            FOOT_LOCK_GRACE
        } else if interrupted {
            0.0
        } else {
            (self.visual.foot_lock_grace - dt).max(0.0)
        };
        // Off an edge the floor is suddenly far below: the plan ends, and its floor falls along
        // with the body while it fades out, so no leg lunges down after it.
        let pelvis_y = telem.pelvis_pos[1];
        let over_the_edge = telem.ground_y < self.visual.foot_lock_ground - 0.25;
        self.visual.foot_lock_ground = telem.ground_y;
        self.stepped_off = (self.stepped_off || over_the_edge) && !telem.feet_grounded;
        if self.stepped_off {
            self.visual.foot_lock_grace = 0.0;
        } else {
            self.visual.foot_lock_floor = telem.ground_y - pelvis_y;
        }
        let ground_y = pelvis_y + self.visual.foot_lock_floor;
        let running = self.visual.foot_lock_grace > 0.0;
        let cycle_rate = if dt > 0.0 { dphi / std::f32::consts::TAU / dt } else { 0.0 };
        let at_obstacle = self.at_obstacle() && !self.stepped_off;
        if !at_obstacle {
            self.collisions.forget_shown(ground_y, cycle_rate);
        }
        // Blocked, the gait clock stops while the shown stride fades out. The feet still land where
        // that stride was going.
        let cycle_rate = if at_obstacle { self.collisions.shown_stride_rate(cycle_rate) } else { cycle_rate };
        let body = crate::foot_lock::BodyInput {
            running,
            // The visible feet run a little behind the gait clock, so each foot is furthest
            // forward just as the opposite hand peaks (the arms and the simulated legs follow
            // the clock directly).
            cycle_phase: (crate::mocap_reference::cycle_phase_from_gait(self.gait_phase)
                - visible_leg_delay(self.gait_speed) * self.posture_authority.motor_share())
            .rem_euclid(1.0),
            cycle_rate,
            velocity: [telem.pelvis_vel[0], 0.0, telem.pelvis_vel[2]],
            ground_y: if at_obstacle && !self.is_stepping() { self.collisions.shown_floor(ground_y, dt) } else { ground_y },
            forward: [-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()],
            bank: self.visual.visible_bank,
        };
        let pelvis = *self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position();
        // The visible pelvis leans into a turn with the rest of the body (character.rs), which
        // lowers the inner hip: the legs are planned from the hips where they are then drawn.
        let bank_rot = nalgebra::UnitQuaternion::from_axis_angle(
            &nalgebra::Unit::new_normalize(vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()]),
            -self.visual.visible_bank
                * crate::gait_profile::turn_lean_shares(telem.speed_horiz, self.visual.foot_lock.leg_len).0,
        );
        // Out of a stumble the legs find back into the stride more slowly.
        if self.visual.foot_lock.pelvis_drop == 0.0
            && self.visual.foot_lock.solves.iter().flatten().all(|s| s.weight <= 0.0)
        {
            self.visual.foot_lock.blend_time = if self.collisions.since_hit < 3.0 { 0.35 } else { 0.15 };
        }
        let leg = |k: usize, thigh: BodyPart, shin: BodyPart| {
            let side = if k == 0 { -0.11 } else { 0.11 };
            let centre = pelvis.translation.vector;
            let hip = centre + bank_rot * (pelvis.transform_point(&point![side, -0.09, 0.0]).coords - centre);
            let knee = self.distal_point(thigh, vector![0.0, -0.21, 0.0]);
            let ankle = self.distal_point(shin, vector![0.0, -0.24, 0.0]);
            crate::foot_lock::LegInput {
                hip: [hip.x, hip.y, hip.z],
                knee: [knee.x, knee.y, knee.z],
                ankle: [ankle.x, ankle.y, ankle.z],
                thigh_len: (knee - hip).norm(),
                shin_len: (ankle - knee).norm(),
            }
        };
        let legs = [
            leg(0, BodyPart::LeftThigh, BodyPart::LeftShin),
            leg(1, BodyPart::RightThigh, BodyPart::RightShin),
        ];
        self.visual.foot_lock.edit = self.run_edits.at_speed(self.gait_speed);
        self.visual.foot_lock.move_hip_offset = self.move_hip_height();
        let mut planner = std::mem::take(&mut self.visual.foot_lock);
        let from = telem.pelvis_pos[1] - 0.25;
        let floor = |[x, z]: [f32; 2]| self.sample_surface_y(x, from, z, 6.0);
        planner.update_over(dt, body, legs, if self.is_stepping() { Some(&floor) } else { None });
        self.visual.foot_lock = planner;
    }

    /// How much the mocap reference drives the gait at this horizontal speed `[0, 1]`
    /// (0 when there is no reference).
    pub fn reference_weight(&self, speed_horiz: f32) -> f32 {
        if self.run_reference.is_none() {
            return 0.0;
        }
        let smooth = |u: f32| {
            let u = u.clamp(0.0, 1.0);
            u * u * (3.0 - 2.0 * u)
        };
        let t = &self.locomotion_tuning;
        let span = (t.reference_fade_speed - t.reference_full_speed).max(1e-3);
        let by_speed = 1.0 - smooth((speed_horiz - t.reference_full_speed) / span);
        let settled = smooth((self.steady_run_time - 0.4) / 0.5);
        by_speed * settled
    }

    pub fn compute_telemetry(&self) -> PhysicsTelemetry {
        let pelvis_rb = &self.rigid_body_set[self.part_handle(BodyPart::Pelvis)];
        let torso_rb = &self.rigid_body_set[self.part_handle(BodyPart::Torso)];
        let head_rb = &self.rigid_body_set[self.part_handle(BodyPart::Head)];

        let p_pos = pelvis_rb.position().translation.vector;
        let p_vel = *pelvis_rb.linvel();
        let p_ang = *pelvis_rb.angvel();

        let torso_up = torso_rb.position().rotation * Vector::y();
        let torso_up_dot = torso_up.dot(&Vector::y());

        let head_up = head_rb.position().rotation * Vector::y();
        let head_up_dot = head_up.dot(&Vector::y());

        let spine_axis = pelvis_rb.position().rotation * Vector::y();
        let twist_rate = p_ang.dot(&spine_axis);
        let flip_vec = p_ang - spine_axis * twist_rate;
        let flip_rate = flip_vec.norm();
        let angular_speed = p_ang.norm();

        let l_hand = self.distal_point(BodyPart::LeftForearm, vector![0.0, -0.17, 0.0]);
        let r_hand = self.distal_point(BodyPart::RightForearm, vector![0.0, -0.17, 0.0]);
        let l_foot = self.distal_point(BodyPart::LeftShin, vector![0.0, -0.24, 0.0]);
        let r_foot = self.distal_point(BodyPart::RightShin, vector![0.0, -0.24, 0.0]);

        // Surface-aware ground height beneath pelvis & feet (floor = 0.0, plinth = 0.70, crate = 1.10, container = 1.50)
        let cast_top = p_pos.y + 0.12;
        let gy_pelvis = self.sample_surface_y(p_pos.x, cast_top, p_pos.z, 6.0);
        let gy_lfoot = self.sample_surface_y(l_foot.x, cast_top, l_foot.z, 6.0);
        let gy_rfoot = self.sample_surface_y(r_foot.x, cast_top, r_foot.z, 6.0);
        let ground_y = gy_pelvis.max(gy_lfoot).max(gy_rfoot);
        // Over a step the hips are carried by the visible feet.
        let ground_y = self.visual.foot_lock.hips_floor().filter(|_| self.is_stepping()).unwrap_or(ground_y);

        let gy_lhand = self.sample_surface_y(l_hand.x, l_hand.y + 0.35, l_hand.z, 2.0);
        let gy_rhand = self.sample_surface_y(r_hand.x, r_hand.y + 0.35, r_hand.z, 2.0);

        // Distinguish true supporting horizontal surface contacts (|normal.y| > 0.55) from vertical wall brushes!
        let has_floor_contact = |part: BodyPart| -> bool {
            let ch = self.rig.colliders[part as usize];
            self.narrow_phase.contact_pairs_with(ch).any(|pair| {
                pair.has_any_active_contact
                    && pair
                        .manifolds
                        .iter()
                        .any(|m| !m.points.is_empty() && m.data.normal.y.abs() > 0.55)
            })
        };

        let feet_grounded = !self.push.launched
            && (has_floor_contact(BodyPart::LeftShin)
                || has_floor_contact(BodyPart::RightShin)
                || (l_foot.y - gy_lfoot) <= 0.22
                || (r_foot.y - gy_rfoot) <= 0.22
                || self.stands_on_a_step());

        // Only count horizontal supporting surfaces for hands_grounded (not vertical brick wall brushes!)
        let hands_grounded = has_floor_contact(BodyPart::LeftForearm)
            || has_floor_contact(BodyPart::RightForearm)
            || (l_hand.y - gy_lhand) <= 0.18
            || (r_hand.y - gy_rhand) <= 0.18;

        let heading_fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let heading_right = vector![self.facing_yaw.cos(), 0.0, -self.facing_yaw.sin()];
        let (wall_contact, wall_normal, low_obstacle_ahead, obstacle_top_y) =
            self.probe_walls_and_obstacles(p_pos, ground_y, heading_fwd, heading_right);
        let ahead_speed = p_vel.dot(&heading_fwd).max(0.0);
        let vault = if feet_grounded { self.vault_ahead(p_pos, ground_y, ahead_speed) } else { None };
        let obstacle_top_y = vault.map_or(obstacle_top_y, |(top, ..)| top);

        let torso_pos = torso_rb.position().translation.vector;
        let head_pos = head_rb.position().translation.vector;

        // Signed flip rates projected onto the character's heading basis (+ = backflip, - = frontflip)
        let pitch_flip_rate = p_ang.dot(&heading_right);
        let roll_flip_rate = p_ang.dot(&(-heading_fwd));
        // Detect standing/running on the angled launch kicker ramp
        let on_ramp = feet_grounded
            && p_pos.x > -7.2
            && p_pos.x < -4.0
            && p_pos.z < -8.6
            && p_pos.z > -12.4
            && ground_y > 0.04;

        let l_com = self.compute_angular_momentum_com();

        PhysicsTelemetry {
            pelvis_pos: [p_pos.x, p_pos.y, p_pos.z],
            pelvis_vel: [p_vel.x, p_vel.y, p_vel.z],
            pelvis_angvel: [p_ang.x, p_ang.y, p_ang.z],
            torso_up_dot,
            head_up_dot,
            twist_rate,
            flip_rate,
            angular_speed,
            feet_grounded,
            between_steps: self.between_steps && !feet_grounded,
            hands_grounded,
            left_hand_pos: [l_hand.x, l_hand.y, l_hand.z],
            right_hand_pos: [r_hand.x, r_hand.y, r_hand.z],
            left_foot_pos: [l_foot.x, l_foot.y, l_foot.z],
            right_foot_pos: [r_foot.x, r_foot.y, r_foot.z],
            torso_pos: [torso_pos.x, torso_pos.y, torso_pos.z],
            head_pos: [head_pos.x, head_pos.y, head_pos.z],
            speed_horiz: (p_vel.x * p_vel.x + p_vel.z * p_vel.z).sqrt(),
            ground_y,
            height_above_ground: (p_pos.y - ground_y).max(0.0),
            facing_yaw: self.facing_yaw,
            wall_contact,
            wall_normal,
            obstacle_vault_ready: vault.is_some(),
            low_obstacle_ahead,
            obstacle_top_y,
            landing_crouch: self.landing_crouch,
            swing_momentum: self.momentum.cork_readiness(),
            pitch_flip_rate,
            roll_flip_rate,
            gait_phase: self.gait_phase,
            just_vaulted: self.step_vaulted,
            just_cleared: self.step_cleared,
            just_rolled: self.step_rolled,
            just_wall_kicked: self.step_wall_kicked,
            wall_to_kick: self.wall_kick.phase() == WallKickPhase::Approach,
            just_landed_speed: self.step_landed_speed,
            on_ramp,
            in_speed_vault: self.speed_vault_timer > 0.0 || self.vault.is_active(),
            in_parkour_roll: self.safety_roll.is_active(),
            total_angular_momentum: [l_com.x, l_com.y, l_com.z],
            fall_phase: self.fall.phase,
            balance_steps: self.recovery.steps - self.recovery.put_down,
            can_get_up: self.fall.get_up_ready,
            in_cartwheel_rebound: self.cartwheel.in_takeoff_or_rebound(
                self.takeoff_drive.remaining > 0.0 || pelvis_rb.linvel().y > 1.0,
            ),
        }
    }

    /// True if the athlete genuinely launched into free fall with non-trivial real rotational
    /// angular momentum generated by ground, hand, or wall push-off.
    #[inline]
    pub fn has_real_airborne_spin(&self) -> bool {
        self.air_momentum_latched
            && self.air_conserved_omega_mag > 2.0
            && self.air_conserved_l_mag > 6.0
    }

    /// Computes whole-body center-of-mass position and velocity across all 11 articulated bodies.
    pub fn compute_com_state(&self) -> (Vector<Real>, Vector<Real>) {
        let mut total_mass = 0.0_f32;
        let mut com_pos = Vector::zeros();
        let mut com_vel = Vector::zeros();
        for &h in &self.rig.bodies {
            let rb = &self.rigid_body_set[h];
            let m = rb.mass();
            total_mass += m;
            com_pos += rb.center_of_mass().coords * m;
            com_vel += *rb.linvel() * m;
        }
        if total_mass > 1e-5 {
            (com_pos / total_mass, com_vel / total_mass)
        } else {
            (Vector::zeros(), Vector::zeros())
        }
    }

    /// Computes the true articulated whole-body angular momentum vector L about the system
    /// center of mass (in kg*m^2/s): L = sum_i (r_i x m_i v_i + I_i^world * omega_i).
    pub fn compute_angular_momentum_com(&self) -> Vector<Real> {
        let (com_pos, com_vel) = self.compute_com_state();
        let mut l_total = Vector::zeros();
        for &h in &self.rig.bodies {
            let rb = &self.rigid_body_set[h];
            let m = rb.mass();
            let r = rb.center_of_mass().coords - com_pos;
            let v = *rb.linvel() - com_vel;
            let w = *rb.angvel();
            // Orbital angular momentum about system CoM
            l_total += r.cross(&(v * m));
            // Intrinsic spin angular momentum in world frame
            let i_local = rb.mass_properties().local_mprops.reconstruct_inertia_matrix();
            let q = rb.position().rotation;
            let w_local = q.inverse() * w;
            l_total += q * (i_local * w_local);
        }
        l_total
    }
}

/// Most a sprinting body faces ahead of the way it is travelling while it steers (rad).
pub const SPRINT_TURN_LEAD: f32 = 0.30;
/// Longest bounce off the ground (s) that a run carries through as part of its stride.
pub const RUN_BOUNCE_MAX: f32 = 0.3;
/// The flight between two steps of a straight run is shorter than this (s).
pub const RUN_FLIGHT: f32 = 0.13;
/// Running speed (m/s) above which turns become curves bent at the turn's sideways
/// acceleration (fully so 2 m/s faster), instead of slowing down to turn the facing.
pub const SPRINT_TURN_FROM: f32 = 3.0;
/// Sideways acceleration a runner holds through a turn (m/s^2, about 0.7 g).
pub const TURN_LATERAL_ACCEL: f32 = 7.0;
/// Fastest on-the-spot pivot (rad/s).
pub const TURN_PIVOT_RATE: f32 = 9.0;
/// How quickly a turn eases out as the heading reaches the input direction (rad/s^2).
pub const TURN_DECEL: f32 = 14.0;
/// Most the body banks into a turn (rad) and how quickly the bank builds up (s).
pub const TURN_MAX_BANK: f32 = 0.30;
pub const TURN_BANK_TIME: f32 = 0.35;
/// Most the visible body leans into a turn (rad).
pub const VISIBLE_MAX_BANK: f32 = 0.45;
/// How quickly the turn rate itself can change (rad/s^2).
pub const TURN_ACCEL: f32 = 60.0;

/// Fastest heading change at forward speed `v` (m/s): a pivot when nearly still, and a turn
/// held at `TURN_LATERAL_ACCEL` sideways when moving (about 3 rad/s at a 2.3 m/s jog).
pub fn turn_rate_limit(v: f32) -> f32 {
    (TURN_LATERAL_ACCEL / v.max(0.1)).min(TURN_PIVOT_RATE)
}

/// Gait clock rate (rad/s, one cycle = two steps) of a jogging runner at `v` m/s: 2.52 steps/s
/// at 1.55 m/s (the 100STYLE jog) rising to 2.72 at 3.9 m/s (Burns et al. 2021). Zero below a
/// walk-to-jog speed of 1.2 m/s, where the original walking cadence applies.
pub fn jog_cadence(v: f32) -> f32 {
    if v < 1.2 {
        return 0.0;
    }
    let steps = 2.52 + 0.20 * ((v - 1.55) / 2.35).clamp(0.0, 1.0);
    std::f32::consts::PI * steps
}

/// How far before mid-stance the leading foot of a landing at a run is (rad of the gait cycle).
const LANDED_STRIDE: f32 = 0.8;

/// Tricks whose visible feet stand flat on the floor they push off from and land on
/// (`ParkourWorld::sole_flatness`), and for how long after the trick (s).
const SOLES_HELD: [Move; 6] =
    [Move::CartFull, Move::FrontFlip, Move::BackFlip, Move::SideFlip, Move::ButterflyTwist, Move::WallKick];
const SOLE_HOLD_TIME: f32 = 1.2;

/// How both arms come to one side and stay there, without any spin and from this fast a spin on (rad/s): the gain, the
/// fastest turn (rad/s) and the strength of the shoulders, and the stiffness and the damping of the elbows.
const HOLDS_ON_AT: f32 = 12.0;
const SHOULDERS_ASIDE: [[f32; 2]; 3] = [[12.0, 110.0], [5.0, 50.0], [2500.0, 20000.0]];
const ELBOWS_ASIDE: [[f32; 2]; 2] = [[6400.0, 25000.0], [120.0, 240.0]];
/// Most a shoulder's forward/back target may lead the arm's actual angle (rad).
pub const SHOULDER_LEAD: f32 = 1.4;

/// How far the visible foot planner runs behind the gait clock (cycles) at running speed `v`
/// (m/s). Its swing ends early, with the foot out over its landing spot, and the arms lag their
/// targets a little, so without this each foot would be furthest forward before the opposite
/// hand peaked. Measured on the visible character.
pub fn visible_leg_delay(v: f32) -> f32 {
    const PTS: [(f32, f32); 4] = [(1.36, 0.12), (2.24, 0.16), (3.74, 0.17), (5.84, 0.13)];
    if v <= PTS[0].0 {
        return PTS[0].1 * (v / PTS[0].0).clamp(0.0, 1.0);
    }
    for w in PTS.windows(2) {
        let ((a, fa), (b, fb)) = (w[0], w[1]);
        if v <= b {
            return fa + (fb - fa) * (v - a) / (b - a);
        }
    }
    PTS[3].1
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::falling::FallPhase;

    #[test]
    fn visual_state_defaults_match_standing_floor() {
        let v = VisualState::default();
        assert!(v.foot_lock_enabled);
        assert_eq!(v.visible_bank, 0.0);
        assert_eq!(v.travel_lead, 0.0);
        assert_eq!(v.sole_hold, 0.0);
        assert_eq!(v.foot_lock_grace, 0.0);
        assert!((v.foot_lock_floor - (-0.94)).abs() < 1e-6);
        assert!(v.ground_hands.iter().all(Option::is_none));
        assert!(v.ground_hand_rot.iter().all(Option::is_none));
    }

    #[test]
    fn action_mode_reflects_subsystem_precedence() {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let grounded = w.compute_telemetry();
        assert_eq!(w.action_mode(&grounded), ActionMode::Grounded);

        let mut airborne = grounded;
        airborne.feet_grounded = false;
        airborne.hands_grounded = false;
        assert_eq!(w.action_mode(&airborne), ActionMode::Airborne);

        // Unqueued post-cartwheel rebound window allows normal grounded running.
        w.cartwheel.rebound_timer = 0.25;
        assert_eq!(w.action_mode(&grounded), ActionMode::Grounded);
        w.cartwheel.rebound_queued = true;
        assert_eq!(
            w.action_mode(&grounded),
            ActionMode::Cartwheel(CartwheelPhase::ReboundWindow)
        );
        w.cartwheel.rebound_timer = 0.0;
        w.cartwheel.rebound_queued = false;

        w.push.phase = PushPhase::Gather;
        assert_eq!(w.action_mode(&grounded), ActionMode::PushOff(PushPhase::Gather));

        w.wall_kick = WallKickState::on_a_wall();
        assert_eq!(w.action_mode(&grounded), ActionMode::WallKick(WallKickPhase::Planting));

        w.cartwheel.active = true;
        assert_eq!(w.action_mode(&grounded), ActionMode::Cartwheel(CartwheelPhase::Entry));

        w.safety_roll.timer = 0.4;
        assert_eq!(w.action_mode(&grounded), ActionMode::SafetyRoll);

        w.vault.phase = crate::vault::VaultPhase::OnHand;
        assert_eq!(
            w.action_mode(&grounded),
            ActionMode::Vault(crate::vault::VaultPhase::OnHand)
        );

        w.fall.phase = FallPhase::Bracing;
        assert_eq!(w.action_mode(&grounded), ActionMode::Fall(FallPhase::Bracing));
    }

    #[test]
    fn slow_motion_smear_history_keeps_full_density_and_displacement() {
        let mut fast = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut slow = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let run_input = LimbInput {
            move_dir: [0.0, 1.0],
            ..Default::default()
        };

        // Advance both worlds to the exact same 0.40s simulation time:
        // - `fast`: 1.0x speed at 60 FPS (24 steps of 1/60s)
        // - `slow`: 0.15x deep slow-mo at 60 FPS (160 steps of 0.0025s < 0.008s!)
        for _ in 0..24 {
            fast.step(1.0 / 60.0, run_input);
        }
        for _ in 0..160 {
            slow.step(0.0025, run_input);
        }

        // Before the fix, `slow` stayed stuck at len=1..2 forever in slow-mo; now it fills densely!
        assert!(
            slow.visual.smear_history.len >= 20,
            "Slow-motion should commit dense keyframes every ~0.008s sim_time, got len={}",
            slow.visual.smear_history.len
        );

        let f_now = fast.visual.smear_history.latest().unwrap();
        let f_old = fast.visual.smear_history.sample_at_age(0.064).unwrap();
        let s_now = slow.visual.smear_history.latest().unwrap();
        let s_old = slow.visual.smear_history.sample_at_age(0.064).unwrap();

        let dist = |a: &BodyPoseSnapshot, b: &BodyPoseSnapshot| -> f32 {
            let p = a.parts[0].translation;
            let q = b.parts[0].translation;
            ((p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2)).sqrt()
        };
        let f_disp = dist(f_now, &f_old);
        let s_disp = dist(s_now, &s_old);
        assert!(
            s_disp > 0.05 && (s_disp - f_disp).abs() < 0.05,
            "Slow-mo smear displacement ({s_disp:.4}m) should match normal-speed displacement ({f_disp:.4}m)"
        );
    }
}

