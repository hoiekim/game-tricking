//! Data-driven physics trick programs: phase-based motor programs authored as portable `.trick`
//! files (`assets/tricks/*.trick`), editable in the Motion Editor's Trick Studio, and triggerable
//! directly in live gameplay via [`TrickLibrary`].
//!
//! Unlike keyframe animations that override physics, a [`TrickProgram`] is a sequence of
//! event-gated physical phases (`gather -> push -> tuck -> open -> land`):
//! - Joint poses and optional **in-phase curves** (`smooth`, `linear`, `segments`, `ease`, `step`)
//!   drive all **22 physical ragdoll DOFs** through anatomically clamped PD motors, plus **4 visual
//!   distal style DOFs** (wrists and ankles/toes).
//! - Contact pins (planted foot, palm anchor, wall foot), contact-gated yaw turns (`yaw_turn`),
//!   and takeoff impulses are **strictly physics-honest**: an impulse or yaw turn only acts when
//!   the phase declares a real surface contact AND that limb is physically touching a surface, and
//!   all speeds/spins are clamped to human limits.
//! - Midair phases (`contact = none`) can never inject external forces or torques; rotation comes
//!   purely from conserved angular momentum and real moment-of-inertia changes (tucking/opening).

use std::fmt::Write as _;
use std::path::Path;

use bevy::math::Vec3;
use rapier3d::prelude::*;

use crate::falling::FallPhase;
use crate::get_up::BonePose;
use crate::motion_edits::{format_x, Curve, CurveMode};
use crate::physics::{wrap_pi, BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry, TakeoffDrive};
use crate::subconscious::{clamp_limit, AnatomicalJointLimits, CoordinatedPoseTargets};

/// Embedded starter tricks so both native and `wasm32` builds have live playable `.trick` assets.
const EMBEDDED_TRICKS: &[(&str, &str)] = &[
    ("webster", include_str!("../assets/tricks/webster.trick")),
    ("aerial", include_str!("../assets/tricks/aerial.trick")),
    (
        "gainer_flash",
        include_str!("../assets/tricks/gainer_flash.trick"),
    ),
    (
        "kong_vault",
        include_str!("../assets/tricks/kong_vault.trick"),
    ),
    ("scoot", include_str!("../assets/tricks/scoot.trick")),
];

/// Approach gait before the trick program begins.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ApproachKind {
    Stand,
    Walk,
    #[default]
    Jog,
    Sprint,
}

impl ApproachKind {
    pub const ALL: &'static [Self] = &[Self::Stand, Self::Walk, Self::Jog, Self::Sprint];

    pub fn name(self) -> &'static str {
        match self {
            Self::Stand => "stand",
            Self::Walk => "walk",
            Self::Jog => "jog",
            Self::Sprint => "sprint",
        }
    }

    pub fn from_name(s: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|k| k.name() == s)
    }

    /// Forward move magnitude fed to `LimbInput::move_dir[1]` during the approach.
    pub fn move_input(self) -> f32 {
        match self {
            Self::Stand => 0.0,
            Self::Walk => 0.30,
            Self::Jog => 0.62,
            Self::Sprint => 1.0,
        }
    }
}

/// Optional arena prop placed ahead of the athlete for testing obstacle/wall/rail tricks.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum ArenaKind {
    #[default]
    Flat,
    Wall,
    Crate,
    Rail,
    /// Custom cuboid prop ahead along `-Z`: distance from origin, total height, depth, width (m).
    Custom {
        dist: f32,
        height: f32,
        depth: f32,
        width: f32,
    },
}

impl ArenaKind {
    pub const PRESET_NAMES: &'static [&'static str] = &["flat", "wall", "crate", "rail", "custom"];

    pub fn kind_name(self) -> &'static str {
        match self {
            Self::Flat => "flat",
            Self::Wall => "wall",
            Self::Crate => "crate",
            Self::Rail => "rail",
            Self::Custom { .. } => "custom",
        }
    }

    pub fn format_token(self) -> String {
        match self {
            Self::Flat => "flat".into(),
            Self::Wall => "wall".into(),
            Self::Crate => "crate".into(),
            Self::Rail => "rail".into(),
            Self::Custom {
                dist,
                height,
                depth,
                width,
            } => format!(
                "custom:{:.2}:{:.2}:{:.2}:{:.2}",
                dist.clamp(1.2, 8.0),
                height.clamp(0.2, 4.0),
                depth.clamp(0.1, 3.0),
                width.clamp(0.4, 8.0),
            ),
        }
    }

    pub fn parse_token(s: &str) -> Result<Self, String> {
        match s {
            "flat" => Ok(Self::Flat),
            "wall" => Ok(Self::Wall),
            "crate" => Ok(Self::Crate),
            "rail" => Ok(Self::Rail),
            _ if s.starts_with("custom:") => {
                let parts: Vec<&str> = s.split(':').collect();
                let num = |idx: usize, lo: f32, hi: f32, def: f32| -> Result<f32, String> {
                    let Some(tok) = parts.get(idx) else {
                        return Ok(def);
                    };
                    let v: f32 = tok
                        .parse()
                        .map_err(|_| format!("bad custom arena number '{tok}'"))?;
                    if !v.is_finite() {
                        return Err("non-finite custom arena number".into());
                    }
                    Ok(v.clamp(lo, hi))
                };
                Ok(Self::Custom {
                    dist: num(1, 1.2, 8.0, 2.9)?,
                    height: num(2, 0.2, 4.0, 0.95)?,
                    depth: num(3, 0.1, 3.0, 0.60)?,
                    width: num(4, 0.4, 8.0, 2.0)?,
                })
            }
            other => Err(format!("unknown arena '{other}'")),
        }
    }
}

/// Approach configuration preceding phase 0 of a trick program.
#[derive(Debug, Clone, PartialEq)]
pub struct ApproachSpec {
    pub kind: ApproachKind,
    /// Seconds of approach locomotion before phase 0 starts (`0.10..=3.0`).
    pub duration: f32,
    pub arena: ArenaKind,
    /// Optional prior trick ID to chain out of during preview (`chain,<trick_id>`).
    pub chain_from: Option<String>,
}

impl Default for ApproachSpec {
    fn default() -> Self {
        Self {
            kind: ApproachKind::Jog,
            duration: 0.85,
            arena: ArenaKind::Flat,
            chain_from: None,
        }
    }
}

/// Starting movement state required to trigger a `.trick` in live gameplay.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TriggerFrom {
    #[default]
    Any,
    Ground,
    Run,
    Air,
    Cartwheel,
    Wall,
    Combo,
}

impl TriggerFrom {
    pub const ALL: &'static [Self] = &[
        Self::Any,
        Self::Ground,
        Self::Run,
        Self::Air,
        Self::Cartwheel,
        Self::Wall,
        Self::Combo,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Any => "any",
            Self::Ground => "ground",
            Self::Run => "run",
            Self::Air => "air",
            Self::Cartwheel => "cartwheel",
            Self::Wall => "wall",
            Self::Combo => "combo",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Any => "Any state",
            Self::Ground => "Grounded (stand or run)",
            Self::Run => "Running",
            Self::Air => "Airborne",
            Self::Cartwheel => "Out of cartwheel",
            Self::Wall => "Near wall",
            Self::Combo => "Combo window only",
        }
    }

    pub fn from_name(s: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|t| t.name() == s)
    }
}

/// Live gameplay trigger & combo-chaining binding stored inside a `.trick` file.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct TrickTrigger {
    /// Keyboard digit hotkey (`3..=9` or `0`), or `None` if not bound to a hotkey.
    pub key: Option<u8>,
    pub from: TriggerFrom,
    /// Minimum horizontal speed (m/s) when triggered from normal locomotion (`0.0..=6.5`).
    pub min_speed: f32,
    /// Optional combo predecessor (`"any"`, `"cartwheel"`, or a `.trick` id) allowing chaining
    /// immediately during the post-trick landing/rebound window.
    pub combo_from: Option<String>,
}

impl TrickTrigger {
    pub fn is_empty(&self) -> bool {
        self.key.is_none()
            && self.from == TriggerFrom::Any
            && self.min_speed <= 0.0
            && self.combo_from.is_none()
    }
}

/// Physical surface contact required/pinned during a trick phase.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ContactMode {
    /// Free flight: zero external push, yaw-turn, or anchor forces allowed.
    #[default]
    None,
    BothFeet,
    SingleFootLeft,
    SingleFootRight,
    BothHands,
    LeftHand,
    RightHand,
    WallFoot,
}

impl ContactMode {
    pub const ALL: &'static [Self] = &[
        Self::None,
        Self::BothFeet,
        Self::SingleFootLeft,
        Self::SingleFootRight,
        Self::BothHands,
        Self::LeftHand,
        Self::RightHand,
        Self::WallFoot,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::None => "none",
            Self::BothFeet => "both_feet",
            Self::SingleFootLeft => "single_foot_left",
            Self::SingleFootRight => "single_foot_right",
            Self::BothHands => "both_hands",
            Self::LeftHand => "left_hand",
            Self::RightHand => "right_hand",
            Self::WallFoot => "wall_foot",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::None => "Air (no contact)",
            Self::BothFeet => "Both feet",
            Self::SingleFootLeft => "Left foot",
            Self::SingleFootRight => "Right foot",
            Self::BothHands => "Both hands",
            Self::LeftHand => "Left hand",
            Self::RightHand => "Right hand",
            Self::WallFoot => "Wall foot",
        }
    }

    pub fn from_name(s: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|c| c.name() == s)
    }

    pub fn allows_push(self) -> bool {
        self != Self::None
    }
}

/// Event-driven exit condition for a trick phase.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PhaseExit {
    Time(f32),
    AirborneOr(f32),
    GroundedOr(f32),
    HandDownOr(f32),
    InvertedOr(f32),
    UprightOr(f32),
    ApexOr(f32),
    HeightBelow { height: f32, max_time: f32 },
}

impl Default for PhaseExit {
    fn default() -> Self {
        Self::Time(0.25)
    }
}

impl PhaseExit {
    pub fn kind_name(self) -> &'static str {
        match self {
            Self::Time(_) => "time",
            Self::AirborneOr(_) => "airborne_or",
            Self::GroundedOr(_) => "grounded_or",
            Self::HandDownOr(_) => "hand_down_or",
            Self::InvertedOr(_) => "inverted_or",
            Self::UprightOr(_) => "upright_or",
            Self::ApexOr(_) => "apex_or",
            Self::HeightBelow { .. } => "height_below",
        }
    }

    pub fn max_time(self) -> f32 {
        match self {
            Self::Time(t)
            | Self::AirborneOr(t)
            | Self::GroundedOr(t)
            | Self::HandDownOr(t)
            | Self::InvertedOr(t)
            | Self::UprightOr(t)
            | Self::ApexOr(t)
            | Self::HeightBelow { max_time: t, .. } => t,
        }
    }

    pub fn format_token(self) -> String {
        match self {
            Self::HeightBelow { height, max_time } => {
                format!("height_below:{:.2}:{:.2}", height, max_time)
            }
            _ => format!("{}:{:.2}", self.kind_name(), self.max_time()),
        }
    }

    pub fn parse_token(s: &str) -> Result<Self, String> {
        let parts: Vec<&str> = s.split(':').collect();
        let num = |idx: usize, lo: f32, hi: f32| -> Result<f32, String> {
            let v: f32 = parts
                .get(idx)
                .ok_or_else(|| format!("missing number in exit '{s}'"))?
                .parse()
                .map_err(|_| format!("bad number in exit '{s}'"))?;
            if !v.is_finite() || v < lo || v > hi {
                return Err(format!("exit value {v} out of range [{lo}, {hi}]"));
            }
            Ok(v)
        };
        match parts.first().copied().unwrap_or_default() {
            "time" => Ok(Self::Time(num(1, 0.02, 2.5)?)),
            "airborne_or" => Ok(Self::AirborneOr(num(1, 0.03, 2.0)?)),
            "grounded_or" => Ok(Self::GroundedOr(num(1, 0.05, 2.5)?)),
            "hand_down_or" => Ok(Self::HandDownOr(num(1, 0.05, 2.0)?)),
            "inverted_or" => Ok(Self::InvertedOr(num(1, 0.05, 2.0)?)),
            "upright_or" => Ok(Self::UprightOr(num(1, 0.05, 2.5)?)),
            "apex_or" => Ok(Self::ApexOr(num(1, 0.05, 2.0)?)),
            "height_below" => Ok(Self::HeightBelow {
                height: num(1, 0.10, 3.0)?,
                max_time: num(2, 0.05, 2.5)?,
            }),
            other => Err(format!("unknown phase exit '{other}'")),
        }
    }

    pub fn is_met(self, elapsed: f32, telem: &PhysicsTelemetry) -> bool {
        if elapsed >= self.max_time() {
            return true;
        }
        match self {
            Self::Time(_) => false,
            Self::AirborneOr(_) => {
                elapsed >= 0.02 && !telem.feet_grounded && !telem.hands_grounded
            }
            Self::GroundedOr(_) => elapsed >= 0.05 && telem.feet_grounded,
            Self::HandDownOr(_) => elapsed >= 0.03 && telem.hands_grounded,
            Self::InvertedOr(_) => elapsed >= 0.03 && telem.torso_up_dot < -0.35,
            Self::UprightOr(_) => {
                elapsed >= 0.10 && telem.torso_up_dot > 0.55 && telem.pelvis_vel[1] <= 0.6
            }
            Self::ApexOr(_) => {
                elapsed >= 0.04
                    && !telem.feet_grounded
                    && !telem.hands_grounded
                    && telem.pelvis_vel[1] <= 0.0
            }
            Self::HeightBelow { height, .. } => {
                elapsed >= 0.06
                    && telem.pelvis_vel[1] < 0.0
                    && telem.height_above_ground <= height
            }
        }
    }
}

/// Human-capped contact takeoff impulse applied only while the phase's contact is touching a surface.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PushSpec {
    /// Target upward takeoff velocity (m/s), clamped to `[-2.0, 6.4]`.
    pub up: f32,
    /// Target forward velocity along facing heading (m/s), clamped to `[-4.0, 6.2]`.
    pub fwd: f32,
    /// Target lateral velocity to the right of facing heading (m/s), clamped to `[-4.5, 4.5]`.
    pub side: f32,
    /// Target pitch flip angular velocity (rad/s; `+` forward flip, `-` backflip), `[-10.5, 10.5]`.
    pub flip: f32,
    /// Target vertical twist angular velocity (rad/s; `+` left / CCW), `[-9.5, 9.5]`.
    pub twist: f32,
    /// Target cartwheel / aerial roll angular velocity (rad/s; `+` over right), `[-10.5, 10.5]`.
    pub roll: f32,
    /// Contact drive window duration (s), clamped to `[0.03, 0.14]`.
    pub duration: f32,
}

impl Default for PushSpec {
    fn default() -> Self {
        Self {
            up: 4.8,
            fwd: 1.8,
            side: 0.0,
            flip: 0.0,
            twist: 0.0,
            roll: 0.0,
            duration: 0.08,
        }
    }
}

impl PushSpec {
    pub fn clamped(self) -> Self {
        Self {
            up: self.up.clamp(-2.0, 6.4),
            fwd: self.fwd.clamp(-4.0, 6.2),
            side: self.side.clamp(-4.5, 4.5),
            flip: self.flip.clamp(-10.5, 10.5),
            twist: self.twist.clamp(-9.5, 9.5),
            roll: self.roll.clamp(-10.5, 10.5),
            duration: self.duration.clamp(0.03, 0.14),
        }
    }
}

/// All **26 anatomical DOFs** controllable in every trick phase (22 physics motor DOFs + 4 visual
/// wrist/ankle style DOFs), in degrees.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum ProgramJoint {
    Bend = 0,
    SideLean,
    Twist,
    Nod,
    Look,
    HeadTilt,
    LeftArm,
    RightArm,
    LeftArmOut,
    RightArmOut,
    LeftArmRoll,
    RightArmRoll,
    LeftElbow,
    RightElbow,
    LeftWrist,
    RightWrist,
    LeftThigh,
    RightThigh,
    LeftThighOut,
    RightThighOut,
    LeftThighRoll,
    RightThighRoll,
    LeftKnee,
    RightKnee,
    LeftAnkle,
    RightAnkle,
}

pub const PROGRAM_JOINTS: usize = 26;

impl ProgramJoint {
    pub const ALL: [Self; PROGRAM_JOINTS] = [
        Self::Bend,
        Self::SideLean,
        Self::Twist,
        Self::Nod,
        Self::Look,
        Self::HeadTilt,
        Self::LeftArm,
        Self::RightArm,
        Self::LeftArmOut,
        Self::RightArmOut,
        Self::LeftArmRoll,
        Self::RightArmRoll,
        Self::LeftElbow,
        Self::RightElbow,
        Self::LeftWrist,
        Self::RightWrist,
        Self::LeftThigh,
        Self::RightThigh,
        Self::LeftThighOut,
        Self::RightThighOut,
        Self::LeftThighRoll,
        Self::RightThighRoll,
        Self::LeftKnee,
        Self::RightKnee,
        Self::LeftAnkle,
        Self::RightAnkle,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Self::Bend => "bend",
            Self::SideLean => "side_lean",
            Self::Twist => "twist",
            Self::Nod => "nod",
            Self::Look => "look",
            Self::HeadTilt => "head_tilt",
            Self::LeftArm => "l_arm",
            Self::RightArm => "r_arm",
            Self::LeftArmOut => "l_arm_out",
            Self::RightArmOut => "r_arm_out",
            Self::LeftArmRoll => "l_arm_roll",
            Self::RightArmRoll => "r_arm_roll",
            Self::LeftElbow => "l_elbow",
            Self::RightElbow => "r_elbow",
            Self::LeftWrist => "l_wrist",
            Self::RightWrist => "r_wrist",
            Self::LeftThigh => "l_thigh",
            Self::RightThigh => "r_thigh",
            Self::LeftThighOut => "l_thigh_out",
            Self::RightThighOut => "r_thigh_out",
            Self::LeftThighRoll => "l_thigh_roll",
            Self::RightThighRoll => "r_thigh_roll",
            Self::LeftKnee => "l_knee",
            Self::RightKnee => "r_knee",
            Self::LeftAnkle => "l_ankle",
            Self::RightAnkle => "r_ankle",
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Bend => "Back bend",
            Self::SideLean => "Side lean",
            Self::Twist => "Chest turn",
            Self::Nod => "Head nod",
            Self::Look => "Head turn",
            Self::HeadTilt => "Head tilt (ear)",
            Self::LeftArm => "Left arm forward/up",
            Self::RightArm => "Right arm forward/up",
            Self::LeftArmOut => "Left arm outward",
            Self::RightArmOut => "Right arm outward",
            Self::LeftArmRoll => "Left arm axial roll",
            Self::RightArmRoll => "Right arm axial roll",
            Self::LeftElbow => "Left elbow bend",
            Self::RightElbow => "Right elbow bend",
            Self::LeftWrist => "Left wrist flexion",
            Self::RightWrist => "Right wrist flexion",
            Self::LeftThigh => "Left thigh forward/up",
            Self::RightThigh => "Right thigh forward/up",
            Self::LeftThighOut => "Left thigh split",
            Self::RightThighOut => "Right thigh split",
            Self::LeftThighRoll => "Left thigh axial roll",
            Self::RightThighRoll => "Right thigh axial roll",
            Self::LeftKnee => "Left knee bend",
            Self::RightKnee => "Right knee bend",
            Self::LeftAnkle => "Left ankle / toes",
            Self::RightAnkle => "Right ankle / toes",
        }
    }

    pub fn group(self) -> &'static str {
        match self {
            Self::Bend
            | Self::SideLean
            | Self::Twist
            | Self::Nod
            | Self::Look
            | Self::HeadTilt => "Core & Head",
            Self::LeftArm
            | Self::RightArm
            | Self::LeftArmOut
            | Self::RightArmOut
            | Self::LeftArmRoll
            | Self::RightArmRoll
            | Self::LeftElbow
            | Self::RightElbow
            | Self::LeftWrist
            | Self::RightWrist => "Arms & Wrists",
            _ => "Legs & Ankles",
        }
    }

    /// Anatomical `[min_deg, max_deg]` bounds matching [`AnatomicalJointLimits`].
    pub fn range(self) -> [f32; 2] {
        match self {
            Self::Bend => [-35.0, 72.0],
            Self::SideLean => [-35.0, 35.0],
            Self::Twist => [-45.0, 45.0],
            Self::Nod => [-42.0, 38.0],
            Self::Look => [-68.0, 68.0],
            Self::HeadTilt => [-30.0, 30.0],
            Self::LeftArm | Self::RightArm => [-50.0, 165.0],
            Self::LeftArmOut | Self::RightArmOut => [-35.0, 150.0],
            Self::LeftArmRoll | Self::RightArmRoll => [-60.0, 60.0],
            Self::LeftElbow | Self::RightElbow => [0.0, 135.0],
            Self::LeftWrist | Self::RightWrist => [-75.0, 75.0],
            Self::LeftThigh | Self::RightThigh => [-35.0, 120.0],
            Self::LeftThighOut | Self::RightThighOut => [-18.0, 60.0],
            Self::LeftThighRoll | Self::RightThighRoll => [-35.0, 35.0],
            Self::LeftKnee | Self::RightKnee => [0.0, 138.0],
            Self::LeftAnkle | Self::RightAnkle => [-55.0, 45.0],
        }
    }

    pub fn from_name(s: &str) -> Option<Self> {
        Self::ALL.iter().copied().find(|j| j.name() == s)
    }
}

/// One event-gated phase of a [`TrickProgram`].
#[derive(Debug, Clone, PartialEq)]
pub struct TrickPhase {
    pub name: String,
    pub exit: PhaseExit,
    pub contact: ContactMode,
    /// Motor stiffness multiplier (`0.4..=1.8`, default `1.0`).
    pub stiffness: f32,
    /// Optional target pelvis height above floor when feet are grounded (`0.42..=1.02` m).
    pub pelvis_height: Option<f32>,
    /// Smooth blend time from the previous phase's pose (s, `0.02..=0.35`).
    pub blend: f32,
    /// Phase transition interpolation mode (`Ease` smoothstep by default; supports `Linear` & `Step`).
    pub blend_mode: CurveMode,
    /// Contact-gated horizontal yaw turn over this phase (degrees, `-180..=180`, `+` = left/CCW).
    /// Only applied when `contact` allows surface interaction and the limb is touching!
    pub yaw_turn: f32,
    /// Optional contact takeoff impulse (only fires when `contact` is physically touching!).
    pub push: Option<PushSpec>,
    /// Base target joint angles (degrees) for all [`PROGRAM_JOINTS`] DOFs.
    pub pose: [f32; PROGRAM_JOINTS],
    /// Optional per-joint in-phase curves evaluated over normalized phase progress `u ∈ [0, 1]`.
    /// When present for a joint, the curve supplies the target angle (deg) over the phase.
    pub curves: Vec<(ProgramJoint, Curve)>,
}

impl Default for TrickPhase {
    fn default() -> Self {
        let mut pose = [0.0; PROGRAM_JOINTS];
        pose[ProgramJoint::LeftElbow as usize] = 18.0;
        pose[ProgramJoint::RightElbow as usize] = 18.0;
        pose[ProgramJoint::LeftKnee as usize] = 12.0;
        pose[ProgramJoint::RightKnee as usize] = 12.0;
        Self {
            name: "phase".into(),
            exit: PhaseExit::Time(0.25),
            contact: ContactMode::None,
            stiffness: 1.0,
            pelvis_height: None,
            blend: 0.08,
            blend_mode: CurveMode::Ease,
            yaw_turn: 0.0,
            push: None,
            pose,
            curves: Vec::new(),
        }
    }
}

impl TrickPhase {
    /// Evaluates the target angle (degrees) for `joint` at normalized phase progress `u ∈ [0, 1]`.
    pub fn joint_deg_at(&self, joint: ProgramJoint, u: f32) -> f32 {
        let [lo, hi] = joint.range();
        if let Some((_, curve)) = self.curves.iter().find(|(j, _)| *j == joint) {
            if !curve.points.is_empty() {
                let v = curve.eval_open(u.clamp(0.0, 1.0), 1, 1.0);
                // In `Segments` mode, gaps return 0 so we layer cleanly on the phase's base pose.
                let deg = if curve.mode == CurveMode::Segments {
                    self.pose[joint as usize] + v
                } else {
                    v
                };
                return deg.clamp(lo, hi);
            }
        }
        self.pose[joint as usize].clamp(lo, hi)
    }

    /// Converts this phase's pose (and any in-phase curves at progress `u ∈ [0, 1]`) into
    /// anatomically clamped motor radians plus visual wrist/ankle pitch radians.
    pub fn to_pose_targets(
        &self,
        u: f32,
        base: &CoordinatedPoseTargets,
        limits: &AnatomicalJointLimits,
    ) -> (CoordinatedPoseTargets, [f32; 2], [f32; 2]) {
        let d = |j: ProgramJoint| self.joint_deg_at(j, u).to_radians();
        let mut out = *base;
        out.spine = [
            clamp_limit(-d(ProgramJoint::Bend), limits.spine_x),
            clamp_limit(d(ProgramJoint::Twist), limits.spine_y),
            clamp_limit(-d(ProgramJoint::SideLean), limits.spine_z),
        ];
        out.neck = [
            clamp_limit(-d(ProgramJoint::Nod), limits.neck_x),
            clamp_limit(d(ProgramJoint::Look), limits.neck_y),
            clamp_limit(-d(ProgramJoint::HeadTilt), limits.neck_z),
        ];
        out.l_shoulder = [
            clamp_limit(d(ProgramJoint::LeftArm), limits.l_shoulder_x),
            clamp_limit(d(ProgramJoint::LeftArmRoll), limits.l_shoulder_y),
            clamp_limit(-d(ProgramJoint::LeftArmOut), limits.l_shoulder_z),
        ];
        out.r_shoulder = [
            clamp_limit(d(ProgramJoint::RightArm), limits.r_shoulder_x),
            clamp_limit(d(ProgramJoint::RightArmRoll), limits.r_shoulder_y),
            clamp_limit(d(ProgramJoint::RightArmOut), limits.r_shoulder_z),
        ];
        out.l_elbow_x = clamp_limit(d(ProgramJoint::LeftElbow), limits.elbow_x);
        out.r_elbow_x = clamp_limit(d(ProgramJoint::RightElbow), limits.elbow_x);
        out.l_hip = [
            clamp_limit(d(ProgramJoint::LeftThigh), limits.l_hip_x),
            clamp_limit(d(ProgramJoint::LeftThighRoll), limits.l_hip_y),
            clamp_limit(-d(ProgramJoint::LeftThighOut), limits.l_hip_z),
        ];
        out.r_hip = [
            clamp_limit(d(ProgramJoint::RightThigh), limits.r_hip_x),
            clamp_limit(d(ProgramJoint::RightThighRoll), limits.r_hip_y),
            clamp_limit(d(ProgramJoint::RightThighOut), limits.r_hip_z),
        ];
        out.l_knee_x = clamp_limit(-d(ProgramJoint::LeftKnee), limits.knee_x);
        out.r_knee_x = clamp_limit(-d(ProgramJoint::RightKnee), limits.knee_x);
        if let Some(h) = self.pelvis_height {
            out.target_pelvis_height = h.clamp(0.42, 1.02);
        }
        out.head_vestibular_strength = 0.0;
        let wrists = [d(ProgramJoint::LeftWrist), d(ProgramJoint::RightWrist)];
        let ankles = [d(ProgramJoint::LeftAnkle), d(ProgramJoint::RightAnkle)];
        (out, wrists, ankles)
    }

    pub fn curve_mut(&mut self, joint: ProgramJoint) -> &mut Curve {
        if let Some(idx) = self.curves.iter().position(|(j, _)| *j == joint) {
            return &mut self.curves[idx].1;
        }
        self.curves.push((
            joint,
            Curve {
                mode: CurveMode::Linear,
                explicit: true,
                points: Vec::new(),
            },
        ));
        &mut self.curves.last_mut().unwrap().1
    }
}

/// A complete, self-contained, data-driven physics trick program.
#[derive(Debug, Clone, PartialEq)]
pub struct TrickProgram {
    pub id: String,
    pub title: String,
    pub description: String,
    pub approach: ApproachSpec,
    pub trigger: TrickTrigger,
    pub phases: Vec<TrickPhase>,
}

/// Validates a trick id for safe filenames (`[a-z0-9_-]+`, 1..=48 chars).
pub fn is_valid_trick_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= 48
        && id
            .bytes()
            .all(|b| b.is_ascii_lowercase() || b.is_ascii_digit() || b == b'_' || b == b'-')
}

impl TrickProgram {
    /// Clean landing-ready starter template for creating a new custom trick in the editor.
    pub fn blank(id: impl Into<String>, title: impl Into<String>) -> Self {
        let mut gather = TrickPhase {
            name: "gather".into(),
            exit: PhaseExit::Time(0.14),
            contact: ContactMode::BothFeet,
            stiffness: 1.1,
            pelvis_height: Some(0.76),
            blend: 0.08,
            ..Default::default()
        };
        gather.pose[ProgramJoint::Bend as usize] = 28.0;
        gather.pose[ProgramJoint::LeftThigh as usize] = 40.0;
        gather.pose[ProgramJoint::RightThigh as usize] = 40.0;
        gather.pose[ProgramJoint::LeftKnee as usize] = 62.0;
        gather.pose[ProgramJoint::RightKnee as usize] = 62.0;
        gather.pose[ProgramJoint::LeftArm as usize] = -35.0;
        gather.pose[ProgramJoint::RightArm as usize] = -35.0;

        let mut push = TrickPhase {
            name: "push".into(),
            exit: PhaseExit::AirborneOr(0.11),
            contact: ContactMode::BothFeet,
            stiffness: 1.25,
            pelvis_height: Some(0.94),
            blend: 0.05,
            push: Some(PushSpec {
                up: 4.55,
                fwd: 1.8,
                side: 0.0,
                flip: 5.20,
                twist: 0.0,
                roll: 0.0,
                duration: 0.085,
            }),
            ..Default::default()
        };
        push.pose[ProgramJoint::LeftArm as usize] = 115.0;
        push.pose[ProgramJoint::RightArm as usize] = 115.0;
        push.pose[ProgramJoint::LeftElbow as usize] = 12.0;
        push.pose[ProgramJoint::RightElbow as usize] = 12.0;

        let mut tuck = TrickPhase {
            name: "tuck".into(),
            exit: PhaseExit::Time(0.36),
            contact: ContactMode::None,
            stiffness: 1.35,
            pelvis_height: None,
            blend: 0.07,
            ..Default::default()
        };
        tuck.pose[ProgramJoint::Bend as usize] = 68.0;
        tuck.pose[ProgramJoint::Nod as usize] = 30.0;
        tuck.pose[ProgramJoint::LeftThigh as usize] = 108.0;
        tuck.pose[ProgramJoint::RightThigh as usize] = 108.0;
        tuck.pose[ProgramJoint::LeftKnee as usize] = 124.0;
        tuck.pose[ProgramJoint::RightKnee as usize] = 124.0;
        tuck.pose[ProgramJoint::LeftArm as usize] = 52.0;
        tuck.pose[ProgramJoint::RightArm as usize] = 52.0;
        tuck.pose[ProgramJoint::LeftElbow as usize] = 110.0;
        tuck.pose[ProgramJoint::RightElbow as usize] = 110.0;

        let mut open = TrickPhase {
            name: "open".into(),
            exit: PhaseExit::GroundedOr(0.55),
            contact: ContactMode::None,
            stiffness: 1.05,
            pelvis_height: None,
            blend: 0.10,
            ..Default::default()
        };
        open.pose[ProgramJoint::Bend as usize] = 10.0;
        open.pose[ProgramJoint::LeftThigh as usize] = 12.0;
        open.pose[ProgramJoint::RightThigh as usize] = 12.0;
        open.pose[ProgramJoint::LeftKnee as usize] = 18.0;
        open.pose[ProgramJoint::RightKnee as usize] = 18.0;
        open.pose[ProgramJoint::LeftArm as usize] = 28.0;
        open.pose[ProgramJoint::RightArm as usize] = 28.0;
        open.pose[ProgramJoint::LeftArmOut as usize] = 22.0;
        open.pose[ProgramJoint::RightArmOut as usize] = 22.0;

        Self {
            id: id.into(),
            title: title.into(),
            description: "Custom physics trick program".into(),
            approach: ApproachSpec::default(),
            trigger: TrickTrigger::default(),
            phases: vec![gather, push, tuck, open],
        }
    }

    /// Parses a `.trick` text file with strict validation.
    pub fn parse(text: &str) -> Result<Self, String> {
        let mut id = String::new();
        let mut title = String::new();
        let mut description = String::new();
        let mut approach = ApproachSpec::default();
        let mut trigger = TrickTrigger::default();
        let mut phases: Vec<TrickPhase> = Vec::new();

        for (line_idx, raw) in text.lines().enumerate() {
            let line_no = line_idx + 1;
            let line = raw.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let (tag, rest) = line
                .split_once(',')
                .ok_or_else(|| format!("line {line_no}: expected 'tag,value...'"))?;
            let tag = tag.trim();
            match tag {
                "id" => {
                    let v = rest.trim();
                    if !is_valid_trick_id(v) {
                        return Err(format!(
                            "line {line_no}: invalid trick id '{v}' (use lowercase a-z, 0-9, _, -)"
                        ));
                    }
                    id = v.to_string();
                }
                "title" => {
                    title = rest.trim().to_string();
                }
                "description" => {
                    description = rest.trim().to_string();
                }
                "approach" => {
                    let parts: Vec<&str> = rest.split(',').map(str::trim).collect();
                    let kind = parts
                        .first()
                        .and_then(|s| ApproachKind::from_name(s))
                        .ok_or_else(|| format!("line {line_no}: unknown approach kind"))?;
                    let duration: f32 = parts
                        .get(1)
                        .ok_or_else(|| format!("line {line_no}: missing approach duration"))?
                        .parse()
                        .map_err(|_| format!("line {line_no}: bad approach duration"))?;
                    if !duration.is_finite() || !(0.10..=3.0).contains(&duration) {
                        return Err(format!(
                            "line {line_no}: approach duration must be in [0.10, 3.0]"
                        ));
                    }
                    let arena = match parts.get(2) {
                        Some(s) if !s.is_empty() => ArenaKind::parse_token(s)
                            .map_err(|e| format!("line {line_no}: {e}"))?,
                        _ => ArenaKind::Flat,
                    };
                    let chain_from = parts
                        .get(3)
                        .filter(|s| !s.is_empty() && **s != "none")
                        .map(|s| s.to_string());
                    approach = ApproachSpec {
                        kind,
                        duration,
                        arena,
                        chain_from,
                    };
                }
                "chain" => {
                    let v = rest.trim();
                    approach.chain_from = if v.is_empty() || v == "none" {
                        None
                    } else {
                        Some(v.to_string())
                    };
                }
                "trigger" => {
                    for kv in rest.split(',').map(str::trim) {
                        if kv.is_empty() {
                            continue;
                        }
                        let (k, v) = kv
                            .split_once('=')
                            .ok_or_else(|| format!("line {line_no}: expected key=value, got '{kv}'"))?;
                        let v = v.trim();
                        match k.trim() {
                            "key" => {
                                if v.is_empty() || v == "none" {
                                    trigger.key = None;
                                } else {
                                    let d: u8 = v
                                        .parse()
                                        .map_err(|_| format!("line {line_no}: bad hotkey '{v}'"))?;
                                    if !(d == 0 || (3..=9).contains(&d)) {
                                        return Err(format!(
                                            "line {line_no}: trigger key must be 3..9, 0, or none"
                                        ));
                                    }
                                    trigger.key = Some(d);
                                }
                            }
                            "from" => {
                                trigger.from = TriggerFrom::from_name(v).ok_or_else(|| {
                                    format!("line {line_no}: unknown trigger from '{v}'")
                                })?;
                            }
                            "min_speed" => {
                                let x: f32 = v
                                    .parse()
                                    .map_err(|_| format!("line {line_no}: bad min_speed"))?;
                                trigger.min_speed = x.clamp(0.0, 6.5);
                            }
                            "combo_from" => {
                                trigger.combo_from = if v.is_empty() || v == "none" {
                                    None
                                } else {
                                    Some(v.to_string())
                                };
                            }
                            other => {
                                return Err(format!("line {line_no}: unknown trigger key '{other}'"));
                            }
                        }
                    }
                }
                "phase" => {
                    let parts: Vec<&str> = rest.split(',').map(str::trim).collect();
                    let name = parts
                        .first()
                        .filter(|s| !s.is_empty())
                        .ok_or_else(|| format!("line {line_no}: phase requires a name"))?
                        .to_string();
                    let mut phase = TrickPhase {
                        name,
                        pose: [0.0; PROGRAM_JOINTS],
                        ..Default::default()
                    };
                    for kv in parts.iter().skip(1) {
                        if kv.is_empty() {
                            continue;
                        }
                        let (k, v) = kv
                            .split_once('=')
                            .ok_or_else(|| format!("line {line_no}: expected key=value, got '{kv}'"))?;
                        match k.trim() {
                            "until" => {
                                phase.exit = PhaseExit::parse_token(v.trim())
                                    .map_err(|e| format!("line {line_no}: {e}"))?;
                            }
                            "contact" => {
                                phase.contact = ContactMode::from_name(v.trim()).ok_or_else(|| {
                                    format!("line {line_no}: unknown contact '{}'", v.trim())
                                })?;
                            }
                            "stiffness" => {
                                let x: f32 = v
                                    .trim()
                                    .parse()
                                    .map_err(|_| format!("line {line_no}: bad stiffness"))?;
                                phase.stiffness = x.clamp(0.4, 1.8);
                            }
                            "pelvis_h" => {
                                let x: f32 = v
                                    .trim()
                                    .parse()
                                    .map_err(|_| format!("line {line_no}: bad pelvis_h"))?;
                                phase.pelvis_height = Some(x.clamp(0.42, 1.02));
                            }
                            "blend" => {
                                let x: f32 = v
                                    .trim()
                                    .parse()
                                    .map_err(|_| format!("line {line_no}: bad blend"))?;
                                phase.blend = x.clamp(0.02, 0.35);
                            }
                            "blend_mode" => {
                                phase.blend_mode = CurveMode::from_name(v.trim()).ok_or_else(|| {
                                    format!("line {line_no}: unknown blend_mode '{}'", v.trim())
                                })?;
                            }
                            "yaw_turn" => {
                                let x: f32 = v
                                    .trim()
                                    .parse()
                                    .map_err(|_| format!("line {line_no}: bad yaw_turn"))?;
                                phase.yaw_turn = x.clamp(-180.0, 180.0);
                            }
                            other => {
                                return Err(format!("line {line_no}: unknown phase option '{other}'"));
                            }
                        }
                    }
                    phases.push(phase);
                }
                "push" => {
                    let phase = phases
                        .last_mut()
                        .ok_or_else(|| format!("line {line_no}: 'push' must follow a 'phase'"))?;
                    let mut p = PushSpec::default();
                    for kv in rest.split(',').map(str::trim) {
                        if kv.is_empty() {
                            continue;
                        }
                        let (k, v) = kv
                            .split_once('=')
                            .ok_or_else(|| format!("line {line_no}: expected key=value, got '{kv}'"))?;
                        let val: f32 = v
                            .trim()
                            .parse()
                            .map_err(|_| format!("line {line_no}: bad float for '{k}'"))?;
                        if !val.is_finite() {
                            return Err(format!("line {line_no}: non-finite push value"));
                        }
                        match k.trim() {
                            "up" => p.up = val,
                            "fwd" => p.fwd = val,
                            "side" => p.side = val,
                            "flip" => p.flip = val,
                            "twist" => p.twist = val,
                            "roll" => p.roll = val,
                            "duration" => p.duration = val,
                            other => {
                                return Err(format!("line {line_no}: unknown push key '{other}'"));
                            }
                        }
                    }
                    phase.push = Some(p.clamped());
                }
                "pose" => {
                    let phase = phases
                        .last_mut()
                        .ok_or_else(|| format!("line {line_no}: 'pose' must follow a 'phase'"))?;
                    for kv in rest.split(',').map(str::trim) {
                        if kv.is_empty() {
                            continue;
                        }
                        let (k, v) = kv
                            .split_once('=')
                            .ok_or_else(|| format!("line {line_no}: expected key=value, got '{kv}'"))?;
                        let joint = ProgramJoint::from_name(k.trim()).ok_or_else(|| {
                            format!("line {line_no}: unknown joint '{}'", k.trim())
                        })?;
                        let deg: f32 = v
                            .trim()
                            .parse()
                            .map_err(|_| format!("line {line_no}: bad angle for '{}'", k.trim()))?;
                        if !deg.is_finite() {
                            return Err(format!("line {line_no}: non-finite angle"));
                        }
                        let [lo, hi] = joint.range();
                        phase.pose[joint as usize] = deg.clamp(lo, hi);
                    }
                }
                "curve" => {
                    let phase = phases
                        .last_mut()
                        .ok_or_else(|| format!("line {line_no}: 'curve' must follow a 'phase'"))?;
                    let parts: Vec<&str> = rest.split(',').map(str::trim).collect();
                    let joint = parts
                        .first()
                        .and_then(|s| ProgramJoint::from_name(s))
                        .ok_or_else(|| format!("line {line_no}: unknown joint in curve"))?;
                    let mode = parts
                        .get(1)
                        .and_then(|s| CurveMode::from_name(s))
                        .ok_or_else(|| format!("line {line_no}: unknown curve mode"))?;
                    let c = phase.curve_mut(joint);
                    c.mode = mode;
                    c.explicit = true;
                }
                "key" => {
                    let phase = phases
                        .last_mut()
                        .ok_or_else(|| format!("line {line_no}: 'key' must follow a 'phase'"))?;
                    let parts: Vec<&str> = rest.split(',').map(str::trim).collect();
                    let joint = parts
                        .first()
                        .and_then(|s| ProgramJoint::from_name(s))
                        .ok_or_else(|| format!("line {line_no}: unknown joint in key"))?;
                    let u: f32 = parts
                        .get(1)
                        .ok_or_else(|| format!("line {line_no}: missing u in key"))?
                        .parse()
                        .map_err(|_| format!("line {line_no}: bad u in key"))?;
                    let deg: f32 = parts
                        .get(2)
                        .ok_or_else(|| format!("line {line_no}: missing angle in key"))?
                        .parse()
                        .map_err(|_| format!("line {line_no}: bad angle in key"))?;
                    if !u.is_finite() || !deg.is_finite() {
                        return Err(format!("line {line_no}: non-finite key value"));
                    }
                    let [lo, hi] = joint.range();
                    let c = phase.curve_mut(joint);
                    c.explicit = true;
                    c.set_point(u.clamp(0.0, 1.0), deg.clamp(lo - 120.0, hi + 120.0));
                }
                other => return Err(format!("line {line_no}: unknown record '{other}'")),
            }
        }

        if id.is_empty() {
            return Err("missing 'id,<trick_id>' header".into());
        }
        if title.is_empty() {
            title = id.clone();
        }
        if phases.is_empty() {
            return Err("trick program must have at least one phase".into());
        }
        if phases.len() > 16 {
            return Err("trick program supports at most 16 phases".into());
        }

        Ok(Self {
            id,
            title,
            description,
            approach,
            trigger,
            phases,
        })
    }

    /// Serializes this trick program into its canonical `.trick` text representation.
    pub fn to_text(&self) -> String {
        let mut s = String::new();
        let _ = writeln!(s, "# Physics trick program");
        let _ = writeln!(s, "id,{}", self.id);
        let _ = writeln!(s, "title,{}", self.title.replace('\n', " "));
        if !self.description.is_empty() {
            let _ = writeln!(s, "description,{}", self.description.replace('\n', " "));
        }
        let _ = write!(
            s,
            "approach,{},{:.2},{}",
            self.approach.kind.name(),
            self.approach.duration,
            self.approach.arena.format_token()
        );
        if let Some(chain) = &self.approach.chain_from {
            let _ = write!(s, ",{}", chain.trim());
        }
        s.push('\n');
        if !self.trigger.is_empty() {
            let mut parts = Vec::new();
            if let Some(k) = self.trigger.key {
                parts.push(format!("key={k}"));
            }
            if self.trigger.from != TriggerFrom::Any {
                parts.push(format!("from={}", self.trigger.from.name()));
            }
            if self.trigger.min_speed > 0.01 {
                parts.push(format!("min_speed={:.2}", self.trigger.min_speed));
            }
            if let Some(cf) = &self.trigger.combo_from {
                parts.push(format!("combo_from={}", cf.trim()));
            }
            if !parts.is_empty() {
                let _ = writeln!(s, "trigger,{}", parts.join(","));
            }
        }
        for ph in &self.phases {
            let _ = write!(
                s,
                "\nphase,{},until={},contact={},stiffness={:.2},blend={:.2}",
                ph.name.replace([',', '\n'], " "),
                ph.exit.format_token(),
                ph.contact.name(),
                ph.stiffness.clamp(0.4, 1.8),
                ph.blend.clamp(0.02, 0.35),
            );
            if ph.blend_mode != CurveMode::Ease {
                let _ = write!(s, ",blend_mode={}", ph.blend_mode.name());
            }
            if let Some(h) = ph.pelvis_height {
                let _ = write!(s, ",pelvis_h={:.2}", h.clamp(0.42, 1.02));
            }
            if ph.yaw_turn.abs() > 0.1 {
                let _ = write!(s, ",yaw_turn={:.1}", ph.yaw_turn.clamp(-180.0, 180.0));
            }
            s.push('\n');
            if let Some(push) = ph.push {
                let p = push.clamped();
                let _ = writeln!(
                    s,
                    "  push,up={:.2},fwd={:.2},side={:.2},flip={:.2},twist={:.2},roll={:.2},duration={:.3}",
                    p.up, p.fwd, p.side, p.flip, p.twist, p.roll, p.duration
                );
            }
            let non_zero: Vec<String> = ProgramJoint::ALL
                .iter()
                .filter_map(|&j| {
                    let v = ph.pose[j as usize];
                    if v.abs() > 0.05 {
                        Some(format!("{}={:.1}", j.name(), v))
                    } else {
                        None
                    }
                })
                .collect();
            if !non_zero.is_empty() {
                let _ = writeln!(s, "  pose,{}", non_zero.join(","));
            }
            for (j, curve) in &ph.curves {
                if curve.points.is_empty() {
                    continue;
                }
                let _ = writeln!(s, "  curve,{},{}", j.name(), curve.mode.name());
                for pt in &curve.points {
                    let _ = writeln!(s, "  key,{},{},{:.1}", j.name(), format_x(pt.x), pt.y);
                }
            }
        }
        s
    }

    /// Loads all `*.trick` files from a directory, sorted by id.
    pub fn load_dir(dir: &Path) -> Result<Vec<Self>, String> {
        if !dir.exists() {
            return Ok(Vec::new());
        }
        let mut out = Vec::new();
        let entries = std::fs::read_dir(dir).map_err(|e| format!("{}: {e}", dir.display()))?;
        for entry in entries.flatten() {
            let path = entry.path();
            if path.extension().and_then(|s| s.to_str()) != Some("trick") {
                continue;
            }
            let text =
                std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
            let prog = Self::parse(&text).map_err(|e| format!("{}: {e}", path.display()))?;
            out.push(prog);
        }
        out.sort_by(|a, b| a.id.cmp(&b.id));
        Ok(out)
    }
}

/// Runtime library of loaded `.trick` programs for live gameplay hotkeys & combo chaining.
#[derive(Debug, Clone, Default)]
pub struct TrickLibrary {
    pub tricks: Vec<TrickProgram>,
    active_id: Option<String>,
    active_title: Option<String>,
    pub last_completed_id: Option<String>,
    pub combo_window: f32,
    /// `(title, landed_cleanly)` emitted on the frame a custom trick program finishes landing.
    pub just_completed: Option<(String, bool)>,
    pending_landing_title: Option<String>,
    pending_landing_id: Option<String>,
}

impl TrickLibrary {
    /// Loads embedded starter tricks (works on WASM and native), then overlays any `assets/tricks/*.trick`
    /// found on disk so edits saved in Trick Studio take effect immediately on native builds.
    pub fn load() -> Self {
        let mut lib = Self::default();
        for (_, text) in EMBEDDED_TRICKS {
            if let Ok(p) = TrickProgram::parse(text) {
                lib.upsert(p);
            }
        }
        #[cfg(not(target_arch = "wasm32"))]
        {
            let dir = Path::new("assets/tricks");
            if let Ok(disk) = TrickProgram::load_dir(dir) {
                for p in disk {
                    lib.upsert(p);
                }
            }
        }
        lib
    }

    pub fn upsert(&mut self, prog: TrickProgram) {
        if let Some(slot) = self.tricks.iter_mut().find(|t| t.id == prog.id) {
            *slot = prog;
        } else {
            self.tricks.push(prog);
        }
        self.tricks.sort_by(|a, b| a.id.cmp(&b.id));
    }

    pub fn get(&self, id: &str) -> Option<&TrickProgram> {
        self.tricks.iter().find(|t| t.id == id)
    }

    /// Checks whether pressing hotkey `digit` (`3..=9` or `0`) should trigger a custom `.trick`
    /// given the current physical state and combo window. Starts the program if eligible.
    pub fn try_trigger_key(
        &mut self,
        digit: u8,
        world: &mut ParkourWorld,
        telem: &PhysicsTelemetry,
    ) -> Option<String> {
        if world.trick_program.is_active() || world.fall.phase != FallPhase::None {
            return None;
        }
        let in_cartwheel =
            world.cartwheel.is_supported() || world.cartwheel.rebound_timer > 0.0;
        let last_id = self.last_completed_id.as_deref();
        let combo_open = self.combo_window > 0.0 || in_cartwheel;

        let chosen = self.tricks.iter().find(|t| {
            if t.trigger.key != Some(digit) {
                return false;
            }
            let combo_match = combo_open
                && t.trigger.combo_from.as_deref().is_some_and(|cf| {
                    cf == "any"
                        || (cf == "cartwheel" && in_cartwheel)
                        || last_id.is_some_and(|lid| lid == cf)
                });
            if combo_match {
                return true;
            }
            if telem.speed_horiz + 0.05 < t.trigger.min_speed {
                return false;
            }
            match t.trigger.from {
                TriggerFrom::Any => true,
                TriggerFrom::Ground => telem.feet_grounded,
                TriggerFrom::Run => telem.feet_grounded && telem.speed_horiz >= 0.8,
                TriggerFrom::Air => !telem.feet_grounded && !telem.hands_grounded,
                TriggerFrom::Cartwheel => in_cartwheel,
                TriggerFrom::Wall => telem.wall_contact,
                TriggerFrom::Combo => false,
            }
        })?;

        let prog = chosen.clone();
        let title = prog.title.clone();
        self.active_id = Some(prog.id.clone());
        self.active_title = Some(title.clone());
        self.pending_landing_id = None;
        self.pending_landing_title = None;
        world.trick_program.start(prog);
        Some(title)
    }

    /// Updates combo window timers and detects clean landing of an active custom trick.
    pub fn tick(&mut self, dt: f32, world: &ParkourWorld, telem: &PhysicsTelemetry) {
        self.just_completed = None;
        self.combo_window = (self.combo_window - dt).max(0.0);

        if world.trick_program.is_active() {
            return;
        }
        if let (Some(id), Some(title)) = (self.active_id.take(), self.active_title.take()) {
            self.pending_landing_id = Some(id);
            self.pending_landing_title = Some(title);
        }
        if let Some(title) = self.pending_landing_title.clone() {
            if world.fall.phase != FallPhase::None {
                self.just_completed = Some((title, false));
                self.pending_landing_title = None;
                self.pending_landing_id = None;
            } else if telem.feet_grounded && telem.torso_up_dot > 0.65 {
                self.last_completed_id = self.pending_landing_id.take();
                self.pending_landing_title = None;
                self.combo_window = 1.25;
                self.just_completed = Some((title, true));
            }
        }
    }

    pub fn active_title(&self) -> Option<&str> {
        self.active_title.as_deref()
    }
}

/// Live runtime executor for a [`TrickProgram`] embedded on [`ParkourWorld`].
#[derive(Debug, Clone, Default)]
pub struct TrickProgramRunner {
    program: Option<TrickProgram>,
    phase_idx: usize,
    phase_elapsed: f32,
    total_elapsed: f32,
    push_fired: bool,
    yaw_applied_deg: f32,
    /// Counts pushes or yaw turns that were skipped because `contact == None` or limb wasn't grounded.
    pub push_blocked_count: usize,
    /// World-space hand anchors `[left, right]` held while a hand-contact phase is active.
    hand_anchor: [Option<[f32; 3]>; 2],
    /// Pose targets snapshot from the moment the current phase started, for smooth blending.
    prev_phase_pose: Option<CoordinatedPoseTargets>,
    prev_wrists: [f32; 2],
    prev_ankles: [f32; 2],
    /// Launch frame world-space direction for visualization `[px, py, pz, vx, vy, vz]`.
    pub last_launch_ray: Option<[f32; 6]>,
}

impl TrickProgramRunner {
    pub fn start(&mut self, program: TrickProgram) {
        self.program = Some(program);
        self.phase_idx = 0;
        self.phase_elapsed = 0.0;
        self.total_elapsed = 0.0;
        self.push_fired = false;
        self.yaw_applied_deg = 0.0;
        self.push_blocked_count = 0;
        self.hand_anchor = [None; 2];
        self.prev_phase_pose = None;
        self.prev_wrists = [0.0; 2];
        self.prev_ankles = [0.0; 2];
        self.last_launch_ray = None;
    }

    pub fn stop(&mut self) {
        self.program = None;
        self.hand_anchor = [None; 2];
        self.prev_phase_pose = None;
    }

    pub fn is_active(&self) -> bool {
        self.program.is_some()
    }

    pub fn active_id(&self) -> Option<&str> {
        self.program.as_ref().map(|p| p.id.as_str())
    }

    pub fn active_title(&self) -> Option<&str> {
        self.program.as_ref().map(|p| p.title.as_str())
    }

    pub fn current_phase(&self) -> Option<&TrickPhase> {
        self.program.as_ref()?.phases.get(self.phase_idx)
    }

    pub fn current_phase_idx(&self) -> Option<usize> {
        self.program.as_ref().map(|_| self.phase_idx)
    }

    pub fn current_phase_name(&self) -> Option<&str> {
        self.current_phase().map(|p| p.name.as_str())
    }

    pub fn stiffness_scale(&self) -> f32 {
        self.current_phase().map_or(1.0, |p| p.stiffness)
    }

    /// Computes smoothly blended anatomical pose targets (22 physics DOFs + 4 visual wrist/ankle DOFs)
    /// for the active phase, evaluating any in-phase joint curves at normalized progress `u ∈ [0, 1]`.
    pub fn apply_pose(
        &mut self,
        base: &mut CoordinatedPoseTargets,
        limits: &AnatomicalJointLimits,
        wrist_pitch: &mut [f32; 2],
        ankle_pitch: &mut [f32; 2],
    ) {
        let (target, t_wrists, t_ankles, blend, blend_mode) = {
            let Some(phase) = self.current_phase() else {
                return;
            };
            let phase_u = (self.phase_elapsed / phase.exit.max_time().max(0.02)).clamp(0.0, 1.0);
            let (t, tw, ta) = phase.to_pose_targets(phase_u, base, limits);
            (t, tw, ta, phase.blend.max(0.02), phase.blend_mode)
        };
        let prev = *self.prev_phase_pose.get_or_insert(*base);
        let u = (self.phase_elapsed / blend).clamp(0.0, 1.0);
        let s = match blend_mode {
            CurveMode::Step => {
                if u >= 1.0 {
                    1.0
                } else {
                    0.0
                }
            }
            CurveMode::Linear | CurveMode::Segments => u,
            CurveMode::Ease | CurveMode::Smooth => u * u * (3.0 - 2.0 * u),
        };
        let lerp = |a: f32, b: f32| a + (b - a) * s;
        let lerp3 = |a: [f32; 3], b: [f32; 3]| [lerp(a[0], b[0]), lerp(a[1], b[1]), lerp(a[2], b[2])];

        base.spine = lerp3(prev.spine, target.spine);
        base.neck = lerp3(prev.neck, target.neck);
        base.l_shoulder = lerp3(prev.l_shoulder, target.l_shoulder);
        base.r_shoulder = lerp3(prev.r_shoulder, target.r_shoulder);
        base.l_elbow_x = lerp(prev.l_elbow_x, target.l_elbow_x);
        base.r_elbow_x = lerp(prev.r_elbow_x, target.r_elbow_x);
        base.l_hip = lerp3(prev.l_hip, target.l_hip);
        base.r_hip = lerp3(prev.r_hip, target.r_hip);
        base.l_knee_x = lerp(prev.l_knee_x, target.l_knee_x);
        base.r_knee_x = lerp(prev.r_knee_x, target.r_knee_x);
        base.target_pelvis_height = lerp(prev.target_pelvis_height, target.target_pelvis_height);
        base.head_vestibular_strength = 0.0;
        *wrist_pitch = [
            lerp(self.prev_wrists[0], t_wrists[0]),
            lerp(self.prev_wrists[1], t_wrists[1]),
        ];
        *ankle_pitch = [
            lerp(self.prev_ankles[0], t_ankles[0]),
            lerp(self.prev_ankles[1], t_ankles[1]),
        ];
    }

    fn advance_phase(
        &mut self,
        current_pose: Option<CoordinatedPoseTargets>,
        cur_wrists: [f32; 2],
        cur_ankles: [f32; 2],
    ) {
        self.phase_idx += 1;
        self.phase_elapsed = 0.0;
        self.push_fired = false;
        self.yaw_applied_deg = 0.0;
        self.hand_anchor = [None; 2];
        self.prev_phase_pose = current_pose;
        self.prev_wrists = cur_wrists;
        self.prev_ankles = cur_ankles;
        let done = self
            .program
            .as_ref()
            .is_none_or(|p| self.phase_idx >= p.phases.len());
        if done {
            self.program = None;
        }
    }
}

impl ParkourWorld {
    /// Steps the active data-driven [`TrickProgram`] inside the real physics substep.
    ///
    /// Strictly enforces physical contact honesty: push-off impulses, yaw turns, and contact
    /// anchors ONLY act when the phase declares a surface contact AND the corresponding limb
    /// actually touches a surface. Midair phases (`ContactMode::None`) apply zero external forces.
    pub(crate) fn step_trick_program(
        &mut self,
        dt: f32,
        telem: &PhysicsTelemetry,
        heading_fwd: Vector<Real>,
        heading_right: Vector<Real>,
    ) {
        let Some(phase) = self.trick_program.current_phase().cloned() else {
            return;
        };

        let support = self.foot_support();
        let left_foot_touch = support.clearance[0] <= 0.12 || support.touching[0];
        let right_foot_touch = support.clearance[1] <= 0.12 || support.touching[1];
        let left_palm = self.distal_point(BodyPart::LeftForearm, vector![0.0, -0.17, 0.0]);
        let right_palm = self.distal_point(BodyPart::RightForearm, vector![0.0, -0.17, 0.0]);
        let left_gy = self.sample_surface_y(left_palm.x, left_palm.y + 0.35, left_palm.z, 2.0);
        let right_gy = self.sample_surface_y(right_palm.x, right_palm.y + 0.35, right_palm.z, 2.0);
        let left_hand_touch = (left_palm.y - left_gy) <= 0.18 || telem.hands_grounded;
        let right_hand_touch = (right_palm.y - right_gy) <= 0.18 || telem.hands_grounded;

        let contact_ok = match phase.contact {
            ContactMode::None => false,
            ContactMode::BothFeet => telem.feet_grounded || left_foot_touch || right_foot_touch,
            ContactMode::SingleFootLeft => left_foot_touch || telem.feet_grounded,
            ContactMode::SingleFootRight => right_foot_touch || telem.feet_grounded,
            ContactMode::BothHands => left_hand_touch || right_hand_touch || telem.hands_grounded,
            ContactMode::LeftHand => left_hand_touch,
            ContactMode::RightHand => right_hand_touch,
            ContactMode::WallFoot => telem.wall_contact,
        };

        // 1. Contact anchoring while physically touching a surface
        match phase.contact {
            ContactMode::SingleFootLeft | ContactMode::SingleFootRight => {
                let idx = if phase.contact == ContactMode::SingleFootLeft {
                    0
                } else {
                    1
                };
                if support.clearance[idx] <= 0.12 && self.takeoff_drive.remaining <= 0.0 {
                    let part = if idx == 0 {
                        BodyPart::LeftShin
                    } else {
                        BodyPart::RightShin
                    };
                    let sole = self.sole(idx);
                    let sh = self.part_handle(part);
                    let rb = &mut self.rigid_body_set[sh];
                    let sv = rb.velocity_at_point(&Point::from(sole));
                    let grip_f = vector![-sv.x * 780.0, 0.0, -sv.z * 780.0].cap_magnitude(950.0);
                    rb.add_force_at_point(grip_f, Point::from(sole), true);
                }
            }
            ContactMode::BothHands | ContactMode::LeftHand | ContactMode::RightHand => {
                let pelvis_h = self.part_handle(BodyPart::Pelvis);
                let torso_h = self.part_handle(BodyPart::Torso);
                for (k, part) in [BodyPart::LeftForearm, BodyPart::RightForearm]
                    .into_iter()
                    .enumerate()
                {
                    let want_k = match phase.contact {
                        ContactMode::BothHands => true,
                        ContactMode::LeftHand => k == 0,
                        ContactMode::RightHand => k == 1,
                        _ => false,
                    };
                    if !want_k || self.takeoff_drive.remaining > 0.0 {
                        self.trick_program.hand_anchor[k] = None;
                        continue;
                    }
                    let palm = self.distal_point(part, vector![0.0, -0.17, 0.0]);
                    let gy = self.sample_surface_y(palm.x, palm.y + 0.35, palm.z, 2.0);
                    let clear = palm.y - gy;
                    if clear <= 0.16 {
                        let a = *self.trick_program.hand_anchor[k]
                            .get_or_insert([palm.x, gy, palm.z]);
                        let fh = self.part_handle(part);
                        let hv = self.rigid_body_set[fh].velocity_at_point(&Point::from(palm));
                        let err = vector![a[0] - palm.x, 0.0, a[2] - palm.z];
                        let farm_f = vector![
                            err.x * 1350.0 - hv.x * 175.0,
                            0.0,
                            err.z * 1350.0 - hv.z * 175.0
                        ]
                        .cap_magnitude(1100.0);
                        self.rigid_body_set[fh].add_force_at_point(farm_f, Point::from(palm), true);
                        let core_f = vector![
                            err.x * 2600.0 - hv.x * 340.0,
                            0.0,
                            err.z * 2600.0 - hv.z * 340.0
                        ]
                        .cap_magnitude(1500.0);
                        self.rigid_body_set[torso_h].add_force(core_f * 0.55, true);
                        self.rigid_body_set[pelvis_h].add_force(core_f * 0.45, true);
                    } else {
                        self.trick_program.hand_anchor[k] = None;
                    }
                }
            }
            _ => {}
        }

        // 1b. Contact-gated yaw reorientation (for Scoot, TDR, Round-off, quarter-turn blocks)
        if phase.yaw_turn.abs() > 0.1 && phase.contact.allows_push() && contact_ok {
            let dur = phase.exit.max_time().max(0.05);
            let step_deg = (phase.yaw_turn * (dt / dur))
                .clamp(-(phase.yaw_turn.abs() - self.trick_program.yaw_applied_deg.abs()).max(0.0), (phase.yaw_turn.abs() - self.trick_program.yaw_applied_deg.abs()).max(0.0));
            if step_deg.abs() > 1e-4 {
                self.facing_yaw = wrap_pi(self.facing_yaw + step_deg.to_radians());
                self.trick_program.yaw_applied_deg += step_deg;
                // Gentle contact friction torque aligning pelvis yaw to the updated facing heading
                let pelvis_h = self.part_handle(BodyPart::Pelvis);
                let pelvis_iso = *self.rigid_body_set[pelvis_h].position();
                let pelvis_w = *self.rigid_body_set[pelvis_h].angvel();
                let want_fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
                let cur_fwd = pelvis_iso.rotation * (-Vector::z());
                let cur_h = vector![cur_fwd.x, 0.0, cur_fwd.z];
                if cur_h.norm_squared() > 0.05 {
                    let cur_n = cur_h.normalize();
                    let yaw_err = cur_n.cross(&want_fwd).y.atan2(cur_n.dot(&want_fwd));
                    let yaw_t = (yaw_err * 160.0 - pelvis_w.y * 18.0).clamp(-140.0, 140.0);
                    self.rigid_body_set[pelvis_h].add_torque(vector![0.0, yaw_t, 0.0], true);
                }
            }
        }

        // Recompute heading basis in case yaw_turn rotated facing_yaw before push
        let heading_fwd = if phase.yaw_turn.abs() > 0.1 {
            vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()]
        } else {
            heading_fwd
        };
        let heading_right = if phase.yaw_turn.abs() > 0.1 {
            vector![self.facing_yaw.cos(), 0.0, -self.facing_yaw.sin()]
        } else {
            heading_right
        };

        // 2. Physics-honest takeoff push (ONLY fires when contact != None AND limb touches surface!)
        if let Some(push) = phase.push {
            if !self.trick_program.push_fired {
                if phase.contact.allows_push() && contact_ok {
                    let p = push.clamped();
                    // Right-handed heading frame:
                    //   forward flip (+flip): around -heading_right
                    //   twist (+twist left):  around +Y
                    //   roll (+roll right):   around +heading_fwd
                    let tv = heading_fwd * p.fwd + heading_right * p.side + Vector::y() * p.up;
                    let tw = -heading_right * p.flip + Vector::y() * p.twist + heading_fwd * p.roll;
                    let has_spin = tw.norm_squared() > 0.04;
                    self.takeoff_drive = TakeoffDrive {
                        remaining: p.duration,
                        target_vel: [tv.x, tv.y, tv.z],
                        target_angvel: [tw.x, tw.y, tw.z],
                        drive_angvel: has_spin,
                    };
                    if has_spin || p.up > 2.0 {
                        self.trick_flight = true;
                    }
                    let pelvis_h = self.part_handle(BodyPart::Pelvis);
                    let pos = self.rigid_body_set[pelvis_h].position().translation.vector;
                    self.trick_program.last_launch_ray =
                        Some([pos.x, pos.y, pos.z, tv.x, tv.y, tv.z]);
                    self.trick_program.push_fired = true;
                } else if !phase.contact.allows_push() {
                    // Author attached a push to a midair (`contact=none`) phase: refuse it honestly!
                    self.trick_program.push_blocked_count += 1;
                    self.trick_program.push_fired = true;
                }
            }
        }

        // 3. Advance phase clock & evaluate event-driven exit condition
        self.trick_program.phase_elapsed += dt;
        self.trick_program.total_elapsed += dt;
        if phase.exit.is_met(self.trick_program.phase_elapsed, telem) {
            if phase.push.is_some() && !self.trick_program.push_fired {
                self.trick_program.push_blocked_count += 1;
            }
            let prev_pose = self.prev_pose;
            let cur_w = self.visual.trick_wrist_pitch;
            let cur_a = self.visual.trick_ankle_pitch;
            self.trick_program.advance_phase(prev_pose, cur_w, cur_a);
        }
    }
}

/// Optional arena obstacle box drawn by the Motion Editor alongside the athlete.
#[derive(Debug, Clone, Copy)]
pub struct ArenaBlock {
    pub at: Vec3,
    pub half: Vec3,
}

/// One 60 fps recorded frame of a simulated [`TrickProgram`].
#[derive(Debug, Clone)]
pub struct TrickSimFrame {
    pub pose: BonePose,
    pub planted: [bool; 2],
    pub air: bool,
    pub phase_idx: Option<usize>,
    pub phase_name: Option<String>,
    pub pelvis_pos: [f32; 3],
}

/// Quantitative physics evaluation metrics for an authored [`TrickProgram`].
#[derive(Debug, Clone, Copy, Default)]
pub struct TrickMetrics {
    pub apex_height: f32,
    pub air_time: f32,
    pub total_flip_deg: f32,
    pub total_twist_deg: f32,
    pub total_roll_deg: f32,
    pub landed_on_feet: bool,
    pub fell: bool,
    pub hand_touched: bool,
    pub min_head_clearance: f32,
    pub final_torso_up: f32,
    pub push_blocked_count: usize,
    pub trick_start_s: f32,
    pub trick_end_s: f32,
}

/// Complete output of simulating a [`TrickProgram`] headlessly in Rapier.
#[derive(Debug, Clone)]
pub struct TrickSimResult {
    pub frames: Vec<TrickSimFrame>,
    pub blocks: Vec<ArenaBlock>,
    pub metrics: TrickMetrics,
    pub launch_ray: Option<[f32; 6]>,
}

fn add_arena_box(
    world: &mut ParkourWorld,
    blocks: &mut Vec<ArenaBlock>,
    pos: Vector<Real>,
    half: Vector<Real>,
    friction: f32,
) {
    let c = ColliderBuilder::cuboid(half.x, half.y, half.z)
        .translation(pos)
        .friction(friction)
        .restitution(0.0)
        .collision_groups(InteractionGroups::new(Group::GROUP_2, Group::ALL))
        .build();
    world.collider_set.insert(c);
    world.query_pipeline.update(&world.collider_set);
    blocks.push(ArenaBlock {
        at: Vec3::new(pos.x, pos.y, pos.z),
        half: Vec3::new(half.x, half.y, half.z),
    });
}

impl TrickProgram {
    /// Runs this trick program end-to-end in a fresh headless [`ParkourWorld`] at 60 fps.
    pub fn simulate(&self) -> TrickSimResult {
        self.simulate_with_library(None)
    }

    /// Runs this trick program end-to-end, optionally chaining out of `approach.chain_from`
    /// resolved via `library` (or `"cartwheel"`).
    pub fn simulate_with_library(&self, library: Option<&TrickLibrary>) -> TrickSimResult {
        const FPS: f32 = 60.0;
        const DT: f32 = 1.0 / FPS;

        let mut world = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut blocks = Vec::new();
        match self.approach.arena {
            ArenaKind::Flat => {}
            ArenaKind::Wall => {
                add_arena_box(
                    &mut world,
                    &mut blocks,
                    vector![0.0, 2.0, -3.65],
                    vector![3.0, 2.0, 0.25],
                    1.1,
                );
            }
            ArenaKind::Crate => {
                add_arena_box(
                    &mut world,
                    &mut blocks,
                    vector![0.0, 0.55, -2.90],
                    vector![1.2, 0.55, 0.55],
                    1.0,
                );
            }
            ArenaKind::Rail => {
                add_arena_box(
                    &mut world,
                    &mut blocks,
                    vector![0.0, 0.90, -2.65],
                    vector![1.5, 0.06, 0.07],
                    0.95,
                );
            }
            ArenaKind::Custom {
                dist,
                height,
                depth,
                width,
            } => {
                let h = height.clamp(0.2, 4.0);
                let d = depth.clamp(0.1, 3.0);
                let w = width.clamp(0.4, 8.0);
                let z = -dist.clamp(1.2, 8.0);
                add_arena_box(
                    &mut world,
                    &mut blocks,
                    vector![0.0, h * 0.5, z],
                    vector![w * 0.5, h * 0.5, d * 0.5],
                    1.0,
                );
            }
        }

        // Brief standing warm-up so feet settle onto the floor cleanly
        for _ in 0..18 {
            world.step(DT, LimbInput::default());
        }

        let mut frames = Vec::with_capacity(280);
        let approach_steps = (self.approach.duration * FPS).round().max(1.0) as usize;
        let approach_move = self.approach.kind.move_input();
        let mut metrics = TrickMetrics {
            min_head_clearance: f32::INFINITY,
            ..Default::default()
        };

        let push_frame =
            |w: &ParkourWorld, telem: &PhysicsTelemetry, out: &mut Vec<TrickSimFrame>, in_main: bool| {
                let pose = w.rendered_bones();
                let air = !telem.feet_grounded && !telem.hands_grounded;
                out.push(TrickSimFrame {
                    pose,
                    planted: w.foot_floor_contacts(),
                    air,
                    phase_idx: if in_main {
                        w.trick_program.current_phase_idx()
                    } else {
                        None
                    },
                    phase_name: if in_main {
                        w.trick_program.current_phase_name().map(str::to_string)
                    } else {
                        w.trick_program
                            .current_phase_name()
                            .map(|n| format!("chain:{n}"))
                    },
                    pelvis_pos: telem.pelvis_pos,
                });
            };

        // 1. Approach locomotion
        let mut last_telem = world.compute_telemetry();
        for _ in 0..approach_steps {
            let input = LimbInput {
                move_dir: [0.0, approach_move],
                ..Default::default()
            };
            last_telem = world.step(DT, input);
            push_frame(&world, &last_telem, &mut frames, false);
        }

        // 1b. Optional chained predecessor trick (previewing combos like Webster -> Gainer!)
        if let Some(chain_id) = self.approach.chain_from.as_deref() {
            if let Some(prev_prog) = library.and_then(|l| l.get(chain_id)).filter(|p| p.id != self.id) {
                world.trick_program.start(prev_prog.clone());
                let mut settle = 0.0_f32;
                for _ in 0..(2.6 * FPS) as usize {
                    last_telem = world.step(DT, LimbInput::default());
                    push_frame(&world, &last_telem, &mut frames, false);
                    if !world.trick_program.is_active() {
                        settle += DT;
                        if (last_telem.feet_grounded && last_telem.torso_up_dot > 0.60)
                            || settle >= 0.45
                        {
                            break;
                        }
                    }
                }
            }
        }

        metrics.trick_start_s = frames.len() as f32 * DT;

        // 2. Execute main trick program + landing settle window
        let launch_yaw = world.facing_yaw;
        let launch_fwd = vector![-launch_yaw.sin(), 0.0, -launch_yaw.cos()];
        let launch_right = vector![launch_yaw.cos(), 0.0, -launch_yaw.sin()];
        world.trick_program.start(self.clone());

        let mut post_done_time = 0.0_f32;
        let mut cur_air_run = 0.0_f32;
        let mut flip_rad = 0.0_f32;
        let mut twist_rad = 0.0_f32;
        let mut roll_rad = 0.0_f32;
        let mut trick_ended = false;
        let max_trick_steps = (3.4 * FPS) as usize;

        for _ in 0..max_trick_steps {
            let active = world.trick_program.is_active();
            let input = LimbInput::default();
            last_telem = world.step(DT, input);
            push_frame(&world, &last_telem, &mut frames, true);

            let pelvis_h = last_telem.pelvis_pos[1] - last_telem.ground_y;
            if pelvis_h > metrics.apex_height {
                metrics.apex_height = pelvis_h;
            }
            let head_clear = last_telem.head_pos[1] - last_telem.ground_y;
            if head_clear < metrics.min_head_clearance {
                metrics.min_head_clearance = head_clear;
            }
            if last_telem.hands_grounded && (active || !trick_ended) {
                metrics.hand_touched = true;
            }

            let airborne = !last_telem.feet_grounded && !last_telem.hands_grounded;
            if airborne {
                cur_air_run += DT;
                if cur_air_run > metrics.air_time {
                    metrics.air_time = cur_air_run;
                }
            } else {
                cur_air_run = 0.0;
            }

            if active || airborne {
                let w = vector![
                    last_telem.pelvis_angvel[0],
                    last_telem.pelvis_angvel[1],
                    last_telem.pelvis_angvel[2]
                ];
                flip_rad += w.dot(&(-launch_right)) * DT;
                twist_rad += w.y * DT;
                roll_rad += w.dot(&launch_fwd) * DT;
            }

            if !world.trick_program.is_active() {
                if !trick_ended {
                    trick_ended = true;
                    metrics.trick_end_s = frames.len() as f32 * DT;
                }
                post_done_time += DT;
                if post_done_time >= 0.65 {
                    break;
                }
            }
        }

        if !trick_ended {
            metrics.trick_end_s = frames.len() as f32 * DT;
        }
        if !metrics.min_head_clearance.is_finite() {
            metrics.min_head_clearance = 1.5;
        }
        metrics.total_flip_deg = flip_rad.to_degrees();
        metrics.total_twist_deg = twist_rad.to_degrees();
        metrics.total_roll_deg = roll_rad.to_degrees();
        metrics.final_torso_up = last_telem.torso_up_dot;
        metrics.fell = world.fall.phase != FallPhase::None;
        metrics.landed_on_feet =
            !metrics.fell && last_telem.feet_grounded && last_telem.torso_up_dot > 0.65;
        metrics.push_blocked_count = world.trick_program.push_blocked_count;

        TrickSimResult {
            frames,
            blocks,
            metrics,
            launch_ray: world.trick_program.last_launch_ray,
        }
    }

    /// Fast headless physics optimizer: tunes the primary push phase's vertical takeoff speed,
    /// dominant spin axis, and subsequent air-phase timing within human athletic bounds to stick
    /// a clean upright landing on both feet.
    pub fn auto_tune(&self) -> (Self, TrickMetrics) {
        let mut best = self.clone();
        let mut best_sim = best.simulate();
        let mut best_score = score_trick(&best_sim.metrics, self);

        let Some(push_idx) = best
            .phases
            .iter()
            .position(|p| p.push.is_some() && p.contact.allows_push())
        else {
            return (best, best_sim.metrics);
        };
        let air_idx = best
            .phases
            .iter()
            .enumerate()
            .skip(push_idx + 1)
            .find(|(_, p)| p.contact == ContactMode::None)
            .map(|(i, _)| i);

        // Identify the primary rotation axis from the authored push
        let orig_push = best.phases[push_idx].push.unwrap();
        let axis = if orig_push.flip.abs() >= orig_push.roll.abs()
            && orig_push.flip.abs() >= orig_push.twist.abs()
        {
            0 // flip
        } else if orig_push.roll.abs() >= orig_push.twist.abs() {
            1 // roll
        } else {
            2 // twist
        };

        // When the starting trick fails to land, seed the optimizer with a coarse 2D (up, spin)
        // grid before 1D coordinate refinement. Moving one axis at a time from a crashing trick
        // can otherwise get trapped in a low-jump crash local minimum before spin and height align.
        let spin_sign = match axis {
            0 if orig_push.flip < 0.0 => -1.0_f32,
            1 if orig_push.roll < 0.0 => -1.0_f32,
            2 if orig_push.twist < 0.0 => -1.0_f32,
            _ => 1.0_f32,
        };
        if !best_sim.metrics.landed_on_feet {
            let base = best.clone();
            for &du in &[-0.45_f32, 0.0, 0.45, 0.90] {
                for &ds in &[-0.90_f32, 0.0, 0.90, 1.80] {
                    if du == 0.0 && ds == 0.0 {
                        continue;
                    }
                    let mut cand = base.clone();
                    if let Some(p) = &mut cand.phases[push_idx].push {
                        p.up = (p.up + du).clamp(3.0, 6.4);
                        let signed_ds = ds * spin_sign;
                        match axis {
                            0 => p.flip = (p.flip + signed_ds).clamp(-10.5, 10.5),
                            1 => p.roll = (p.roll + signed_ds).clamp(-10.5, 10.5),
                            _ => p.twist = (p.twist + signed_ds).clamp(-9.5, 9.5),
                        }
                    }
                    let sim = cand.simulate();
                    let sc = score_trick(&sim.metrics, self);
                    if sc > best_score {
                        best = cand;
                        best_sim = sim;
                        best_score = sc;
                    }
                }
            }
        }

        // Coarse-to-fine coordinate search
        let steps: &[(f32, f32, f32)] = &[(0.45, 0.90, 0.06), (0.20, 0.40, 0.03), (0.08, 0.16, 0.015)];
        for &(du, ds, dt) in steps {
            for _round in 0..2 {
                let mut improved = false;
                for delta in [-du, du] {
                    let mut cand = best.clone();
                    if let Some(p) = &mut cand.phases[push_idx].push {
                        p.up = (p.up + delta).clamp(3.0, 6.4);
                    }
                    let sim = cand.simulate();
                    let sc = score_trick(&sim.metrics, self);
                    if sc > best_score {
                        best = cand;
                        best_sim = sim;
                        best_score = sc;
                        improved = true;
                    }
                }
                for delta in [-ds, ds] {
                    let mut cand = best.clone();
                    if let Some(p) = &mut cand.phases[push_idx].push {
                        match axis {
                            0 => p.flip = (p.flip + delta).clamp(-10.5, 10.5),
                            1 => p.roll = (p.roll + delta).clamp(-10.5, 10.5),
                            _ => p.twist = (p.twist + delta).clamp(-9.5, 9.5),
                        }
                    }
                    let sim = cand.simulate();
                    let sc = score_trick(&sim.metrics, self);
                    if sc > best_score {
                        best = cand;
                        best_sim = sim;
                        best_score = sc;
                        improved = true;
                    }
                }
                if let Some(ai) = air_idx {
                    for delta in [-dt, dt] {
                        let mut cand = best.clone();
                        let exit = cand.phases[ai].exit;
                        cand.phases[ai].exit = match exit {
                            PhaseExit::Time(t) => PhaseExit::Time((t + delta).clamp(0.14, 0.75)),
                            PhaseExit::UprightOr(t) => {
                                PhaseExit::UprightOr((t + delta).clamp(0.20, 0.90))
                            }
                            other => other,
                        };
                        let sim = cand.simulate();
                        let sc = score_trick(&sim.metrics, self);
                        if sc > best_score {
                            best = cand;
                            best_sim = sim;
                            best_score = sc;
                            improved = true;
                        }
                    }
                }
                if !improved {
                    break;
                }
            }
        }

        (best, best_sim.metrics)
    }
}

fn score_trick(m: &TrickMetrics, reference: &TrickProgram) -> f32 {
    let mut s = 0.0_f32;
    if m.landed_on_feet {
        s += 120.0;
    }
    if m.fell {
        s -= 80.0;
    } else {
        s += m.final_torso_up * 35.0;
    }
    let wants_flip = reference
        .phases
        .iter()
        .any(|p| p.push.is_some_and(|u| u.flip.abs() > 2.0));
    let wants_roll = reference
        .phases
        .iter()
        .any(|p| p.push.is_some_and(|u| u.roll.abs() > 2.0));
    if wants_flip {
        let err = (m.total_flip_deg.abs() - 360.0).abs();
        s += (60.0 - err * 0.45).max(-60.0);
    }
    if wants_roll {
        let err = (m.total_roll_deg.abs() - 360.0).abs();
        s += (60.0 - err * 0.45).max(-60.0);
        let uses_hands = reference.phases.iter().any(|p| {
            matches!(
                p.contact,
                ContactMode::BothHands | ContactMode::LeftHand | ContactMode::RightHand
            )
        });
        if !uses_hands && m.hand_touched {
            s -= 45.0;
        }
    }
    if m.min_head_clearance < 0.25 {
        s -= (0.25 - m.min_head_clearance) * 200.0;
    }
    s += (m.air_time.min(0.85)) * 18.0;
    s -= m.push_blocked_count as f32 * 50.0;
    s
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn trick_program_round_trips_parse_and_serialize_with_curves_custom_arena_and_trigger() {
        let csv = "\
id,rich_trick
title,Rich Trick
description,Tests all new fields
approach,jog,0.85,custom:2.75:0.90:0.45:2.20,webster
trigger,key=8,from=run,min_speed=1.25,combo_from=webster

phase,prep,until=time:0.20,contact=both_feet,stiffness=1.15,blend=0.06,blend_mode=linear,pelvis_h=0.75,yaw_turn=90.0
  pose,bend=24.0,head_tilt=12.0,l_wrist=-40.0,r_ankle=-30.0
  curve,r_thigh,segments
  key,r_thigh,0.10,15.0
  key,r_thigh,0.40,65.0
  key,r_thigh,0.65,20.0
  key,r_thigh,0.90,5.0
";
        let parsed = TrickProgram::parse(csv).expect("parse rich trick");
        assert_eq!(parsed.trigger.key, Some(8));
        assert_eq!(parsed.trigger.from, TriggerFrom::Run);
        assert_eq!(parsed.trigger.combo_from.as_deref(), Some("webster"));
        assert_eq!(parsed.approach.chain_from.as_deref(), Some("webster"));
        assert_eq!(parsed.phases[0].blend_mode, CurveMode::Linear);
        assert!((parsed.phases[0].yaw_turn - 90.0).abs() < 1e-4);
        assert!((parsed.phases[0].joint_deg_at(ProgramJoint::HeadTilt, 0.5) - 12.0).abs() < 1e-4);
        // Segments curve: midpoint of [0.10, 0.40] is 40.0; gap at 0.50 returns base pose 0.0
        assert!((parsed.phases[0].joint_deg_at(ProgramJoint::RightThigh, 0.25) - 40.0).abs() < 1e-3);
        assert!((parsed.phases[0].joint_deg_at(ProgramJoint::RightThigh, 0.50) - 0.0).abs() < 1e-3);
        let serialized = parsed.to_text();
        let reparsed = TrickProgram::parse(&serialized).expect("round-trip rich trick");
        assert_eq!(reparsed, parsed);
    }

    #[test]
    fn trick_program_rejects_bad_ids_and_unknown_records() {
        assert!(TrickProgram::parse("id,../escape\nphase,a\n").is_err());
        assert!(TrickProgram::parse("id,ok\n").is_err());
        assert!(TrickProgram::parse("id,ok\nphase,a,until=bogus:1\n").is_err());
        assert!(TrickProgram::parse("id,ok\ntrigger,key=1\nphase,a\n").is_err());
    }

    #[test]
    fn midair_push_with_no_contact_is_strictly_blocked() {
        let text = "\
id,air_cheat
title,Air Cheat Attempt
approach,stand,0.20,flat
phase,air_push,until=time:0.20,contact=none,stiffness=1.0,yaw_turn=90.0
  push,up=6.0,fwd=3.0,side=0.0,flip=9.0,twist=0.0,roll=0.0,duration=0.08
";
        let prog = TrickProgram::parse(text).unwrap();
        let sim = prog.simulate();
        assert_eq!(sim.metrics.push_blocked_count, 1);
        assert!(
            sim.metrics.apex_height < 1.15,
            "midair push without contact must not launch the athlete (apex={})",
            sim.metrics.apex_height
        );
        assert!(
            sim.metrics.total_flip_deg.abs() < 25.0,
            "midair push without contact must not inject flip spin (flip={})",
            sim.metrics.total_flip_deg
        );
    }
}
