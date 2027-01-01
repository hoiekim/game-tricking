//! Hand edits to motions that happen once: setting off, jumps, tricks, landings, bracing for a fall
//! and getting up. They live in the same file as the edits to the running motion (`motion_edits.rs`), one line for every point:
//!
//! ```text
//! joint,<move>,<channel>,<seconds since the move began>,<offset>
//! number,<move>,<name>,<offset>
//! ```
//!
//! A point shifts what a joint aims for, not where it ends up: the muscles pull towards the new
//! aim and physics decides the rest. Nothing pushes the body from outside, so a tighter tuck turns
//! a flip faster by itself, and an arm that hits a leg stops there. That is also why how a body
//! tumbles has no curve of its own: a fall can only be edited up to the impact.
//!
//! Getting up follows a recording instead of the muscles. There an edit turns the recorded body,
//! while whatever carries it stays on its spot on the floor ([`MoveEdits::turn_recording`]).
//!
//! To make another motion editable, add it to [`Move`], start it with [`MoveClock::begin`] where
//! the game starts it, and say in [`ParkourWorld::update_move_clock`] when it is over. During a fall
//! [`ParkourWorld::update_fall_clock`] tells the moves apart.

use std::fmt::Write as _;

use bevy::math::{EulerRot, Quat, Vec3};
use rapier3d::prelude::{Rotation, Vector};

use crate::character::RigBone;
use crate::falling::{FallPhase, JointPose, LandingForecast};
use crate::get_up::BonePose;
use crate::motion_edits::{format_x, Curve, CurveMode};
use crate::physics::{LimbInput, ParkourWorld, PhysicsTelemetry};
use crate::push_off::PushPhase;
use crate::walls::{AtWall, AT_ARMS_LENGTH};
use crate::subconscious::{clamp_limit, AnatomicalJointLimits, CoordinatedPoseTargets};
/// Muscles take about this long to follow, so an edit starts to pull this much before the moment it
/// is meant for (s).
const LEAD: f32 = 0.06;
/// How quickly an edit lets go once its move is over (s).
const LET_GO: f32 = 0.2;
/// Nothing under the feet for this long is a drop and not the flight between two steps (s).
const DROP_AFTER: f32 = 0.15;
/// A landing is over this long after touchdown (s).
const LANDED: f32 = 0.8;
/// A jump from a run is one that starts faster than this (m/s).
const RUN_UP: f32 = 2.0;

macro_rules! named {
    ($(#[$doc:meta])* $enum:ident { $($id:ident $name:literal $($field:literal)*;)* } $($method:ident $at:tt)*) => {
        $(#[$doc])*
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub enum $enum { $($id),* }

        impl $enum {
            pub const ALL: &'static [$enum] = &[$($enum::$id),*];
            pub fn name(self) -> &'static str { match self { $($enum::$id => $name),* } }
            pub fn from_name(s: &str) -> Option<Self> { Self::ALL.iter().copied().find(|m| m.name() == s) }
            fn words(self) -> &'static [&'static str] { match self { $($enum::$id => &[$($field),*]),* } }
            $(pub fn $method(self) -> &'static str { self.words()[$at] })*
        }
    };
}

named! {
    /// A motion that happens once, from the moment the game starts it.
    Move {
        Stand "stand" "Standing still";
        SetOff "set-off" "Setting off";
        Stop "stop" "Stopping";
        TurnJog "turn-jog" "Turning while jogging";
        TurnSprint "turn-sprint" "Turning while sprinting";
        StepOver "step-over" "Stepping over a low obstacle";
        JumpStanding "jump-standing" "Jump from standing";
        JumpRunning "jump-running" "Jump from a run";
        PushMidair "push-midair" "Push with no ground under the feet";
        FrontFlip "front-flip" "Front flip";
        BackFlip "back-flip" "Back flip";
        SideFlip "side-flip" "Side flip";
        ButterflyTwist "butterfly-twist" "Butterfly twist";
        Corkscrew "corkscrew" "Corkscrew";
        CartFull "cart-full" "Cart-Full";
        WallKick "wall-kick-flip" "Wall kick";
        SpeedVault "speed-vault" "Speed vault";
        SafetyRoll "safety-roll" "Safety roll";
        Drop "drop" "Coming down";
        Land "land" "Landing";
        Catch "catch" "Catching a shaky landing";
        Brace "brace" "Bracing for the fall";
        AtWall "at-wall" "Hands on the wall";
        Meet "meet-obstacle" "Hands coming up";
        Stagger "stagger" "Stumbling after a hit";
        UpBackA "getup-back-a" "Getting up";
        UpBackB "getup-back-b" "Getting up";
        UpFrontA "getup-front-a" "Getting up";
        UpFrontB "getup-front-b" "Getting up";
        UpSideA "getup-side-a" "Getting up";
        UpSideB "getup-side-b" "Getting up";
    }
    label 0
}

named! {
    /// A joint that can be edited during a move. Positive offsets go the way `plus` says.
    Joint {
        HipsHeight "hips_height" "cm" "Hip height" "up";
        Bend "bend" "deg" "Back bend" "forward";
        SideLean "side_lean" "deg" "Side lean" "to the right";
        Twist "twist" "deg" "Chest turn" "left";
        Nod "nod" "deg" "Head nod" "down";
        Look "look" "deg" "Head turn" "left";
        HeadTilt "head_tilt" "deg" "Head tilt" "to the right";
        LeftArm "l_arm" "deg" "Left arm, forward and up" "forward";
        RightArm "r_arm" "deg" "Right arm, forward and up" "forward";
        LeftArmOut "l_arm_out" "deg" "Left arm, away from the body" "outward";
        RightArmOut "r_arm_out" "deg" "Right arm, away from the body" "outward";
        LeftArmRoll "l_arm_roll" "deg" "Left arm, axial twist" "outward";
        RightArmRoll "r_arm_roll" "deg" "Right arm, axial twist" "outward";
        LeftElbow "l_elbow" "deg" "Left elbow" "more bent";
        RightElbow "r_elbow" "deg" "Right elbow" "more bent";
        LeftWrist "l_wrist" "deg" "Left wrist" "bent forward";
        RightWrist "r_wrist" "deg" "Right wrist" "bent forward";
        LeftThigh "l_thigh" "deg" "Left thigh, forward and up" "forward";
        RightThigh "r_thigh" "deg" "Right thigh, forward and up" "forward";
        LeftThighOut "l_thigh_out" "deg" "Left thigh, away from the other" "outward";
        RightThighOut "r_thigh_out" "deg" "Right thigh, away from the other" "outward";
        LeftThighRoll "l_thigh_roll" "deg" "Left thigh, axial twist" "outward";
        RightThighRoll "r_thigh_roll" "deg" "Right thigh, axial twist" "outward";
        LeftKnee "l_knee" "deg" "Left knee" "more bent";
        RightKnee "r_knee" "deg" "Right knee" "more bent";
        LeftAnkle "l_ankle" "deg" "Left ankle / toes" "toes up";
        RightAnkle "r_ankle" "deg" "Right ankle / toes" "toes up";
    }
    unit 0
    label 1
    plus 2
}
const JOINTS: usize = Joint::ALL.len();

named! {
    /// A single value edited for a move.
    Effort {
        Push "push_strength" "%" "How hard the legs or hands push off";
        WindUp "wind_up" "s" "Time to wind up before the push";
        FlipAngle "flip_angle" "deg" "Cartwheel angle where push flips instead of blocking";
        ReboundWindow "rebound_window" "s" "How long after landing the cartwheel rebound lasts";
        FlipCarry "flip_carry" "%" "Momentum needed after the cartwheel to flip";
        Notice "notice" "%" "How early it sees the fall coming";
        Pace "pace" "%" "How quickly it gets up";
        Sooner "hands_early" "%" "How early the hands come up";
        HandHeight "hand_height" "cm" "Height of the hands on the wall";
        HandsApart "hands_apart" "cm" "Distance between the hands";
        Away "wall_distance" "cm" "Distance from the wall";
    }
    unit 0
    label 1
}

impl Effort {
    /// The most an edit may add or take away.
    pub fn limit(self) -> f32 {
        match self {
            Effort::Push | Effort::Notice | Effort::Pace | Effort::Sooner => 30.0,
            Effort::FlipAngle => 90.0,
            Effort::ReboundWindow => 0.35,
            Effort::FlipCarry => 35.0,
            Effort::HandHeight | Effort::HandsApart => 25.0,
            Effort::Away => 10.0,
            Effort::WindUp => 0.2,
        }
    }
}

impl Move {
    /// Getting up, which plays a recording.
    pub fn is_get_up(self) -> bool {
        use Move as M;
        matches!(self, M::UpBackA | M::UpBackB | M::UpFrontA | M::UpFrontB | M::UpSideA | M::UpSideB)
    }

    /// The values that shape this move.
    pub fn efforts(self) -> &'static [Effort] {
        use Move as M;
        match self {
            M::Stand | M::SetOff | M::Stop | M::TurnJog | M::TurnSprint | M::StepOver | M::PushMidair | M::SafetyRoll => &[],
            M::Drop | M::Land | M::Catch | M::Stagger => &[],
            M::Meet => &[Effort::Sooner],
            M::AtWall => &[Effort::HandHeight, Effort::HandsApart, Effort::Away],
            M::Brace => &[Effort::Notice],
            _ if self.is_get_up() => &[Effort::Pace],
            M::CartFull => &[Effort::Push, Effort::FlipAngle, Effort::ReboundWindow, Effort::FlipCarry],
            M::WallKick | M::SpeedVault => &[Effort::Push],
            _ => &[Effort::Push, Effort::WindUp],
        }
    }

    /// The joints that can be edited: every body part is available in every move.
    pub fn joints(self) -> impl Iterator<Item = Joint> {
        Joint::ALL.iter().copied()
    }

    /// Points on this move's curves: a pose that is simply held has one.
    pub fn slots(self) -> usize {
        match self {
            Move::Stand | Move::AtWall | Move::TurnJog | Move::TurnSprint => 1,
            Move::StepOver => 50,
            m if m.is_get_up() => 50,
            _ => 40,
        }
    }

    /// Seconds between two points. (Getting up takes longer than the rest.)
    pub fn step(self) -> f32 {
        if self.is_get_up() { 0.1 } else { 0.05 }
    }
}

impl Joint {
    fn is_arm(self) -> bool {
        use Joint as J;
        matches!(
            self,
            J::LeftArm
                | J::RightArm
                | J::LeftArmOut
                | J::RightArmOut
                | J::LeftArmRoll
                | J::RightArmRoll
                | J::LeftElbow
                | J::RightElbow
                | J::LeftWrist
                | J::RightWrist
        )
    }
}

/// The most a point may add or take away (degrees or cm).
pub const JOINT_LIMIT: f32 = 120.0;

#[derive(Debug, Clone, PartialEq)]
struct MoveEdit {
    curves: [Curve; JOINTS],
    efforts: [f32; Effort::ALL.len()],
}

impl Default for MoveEdit {
    fn default() -> Self {
        Self { curves: std::array::from_fn(|_| Curve::default()), efforts: [0.0; Effort::ALL.len()] }
    }
}

/// The edits of every move that has some.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct MoveEdits {
    moves: Vec<(Move, MoveEdit)>,
}

impl MoveEdits {
    fn get(&self, m: Move) -> Option<&MoveEdit> {
        self.moves.iter().find(|(k, _)| *k == m).map(|(_, e)| e)
    }

    fn entry(&mut self, m: Move) -> &mut MoveEdit {
        let i = self.moves.iter().position(|(k, _)| *k == m).unwrap_or_else(|| {
            self.moves.push((m, MoveEdit::default()));
            self.moves.len() - 1
        });
        &mut self.moves[i].1
    }

    pub fn effort(&self, m: Move, e: Effort) -> f32 {
        self.get(m).map_or(0.0, |x| x.efforts[e as usize])
    }

    /// Offset of a joint `time` seconds into the move (degrees or cm).
    pub fn at(&self, m: Move, j: Joint, time: f32) -> f32 {
        let Some(e) = self.get(m) else { return 0.0 };
        e.curves[j as usize].eval_open(time, m.slots(), m.step())
    }

    /// Offset of a joint during `m`, respecting mirroring and weight (degrees or cm).
    pub(crate) fn at_moment(&self, m: MoveMoment, j: Joint, lead: f32) -> f32 {
        let (j, sign) = if m.mirrored { j.mirrored() } else { (j, 1.0) };
        self.at(m.what, j, m.time + lead) * m.weight * sign
    }

    /// Reads one line of the file, split at its commas. `value` reads a number within a limit.
    pub(crate) fn read_line(
        &mut self,
        f: &[&str],
        value: &dyn Fn(&str, f32) -> Result<f32, String>,
    ) -> Result<(), String> {
        let m = f.get(1).and_then(|m| Move::from_name(m)).ok_or("unknown move")?;
        match (f[0], f.len()) {
            ("curve", 4) => {
                let j = Joint::from_name(f[2]).filter(|j| m.joints().any(|k| k == *j));
                let j = j.ok_or("unknown joint for this move")?;
                let mode = CurveMode::from_name(f[3]).ok_or("unknown curve mode")?;
                let curve = &mut self.entry(m).curves[j as usize];
                curve.mode = mode;
                curve.explicit = true;
            }
            ("joint", 5) => {
                let j = Joint::from_name(f[2]).filter(|j| m.joints().any(|k| k == *j));
                let j = j.ok_or("unknown joint for this move")?;
                let t = value(f[3], 10.0)?;
                if t < 0.0 {
                    return Err("time must be from 0 to 10".into());
                }
                let v = value(f[4], JOINT_LIMIT)?;
                let step = m.step();
                let x = t / step;
                let slot = x.round();
                let on_grid = (x - slot).abs() <= 0.01 && slot >= 0.0 && slot < m.slots() as f32;
                let curve = &mut self.entry(m).curves[j as usize];
                if !on_grid {
                    curve.explicit = true;
                }
                curve.set_point(t, v);
            }
            ("number", 4) => {
                let e = Effort::from_name(f[2]).filter(|e| m.efforts().contains(e));
                let e = e.ok_or("unknown number for this move")?;
                self.entry(m).efforts[e as usize] = value(f[3], e.limit())?;
            }
            _ => return Err("expected joint,move,channel,seconds,offset, curve,move,channel,mode, or number,move,name,offset".into()),
        }
        Ok(())
    }

    /// Drops moves that have only zeros.
    pub(crate) fn tidy(&mut self) {
        for (_, e) in &mut self.moves {
            for curve in &mut e.curves {
                if !curve.explicit {
                    curve.points.retain(|p| p.y != 0.0);
                }
                curve.sort_and_dedup();
            }
        }
        self.moves.retain(|(_, e)| {
            e.efforts.iter().any(|v| *v != 0.0) || e.curves.iter().any(|c| !c.is_empty_edit())
        });
        self.moves.sort_by_key(|(m, _)| *m as usize);
    }

    pub(crate) fn write_lines(&self, s: &mut String) {
        for (m, e) in &self.moves {
            for n in Effort::ALL.iter().filter(|n| e.efforts[**n as usize] != 0.0) {
                let _ = writeln!(s, "number,{},{},{}", m.name(), n.name(), e.efforts[*n as usize]);
            }
            for j in Joint::ALL {
                let curve = &e.curves[*j as usize];
                if curve.explicit {
                    let _ = writeln!(s, "curve,{},{},{}", m.name(), j.name(), curve.mode.name());
                    for p in &curve.points {
                        let _ = writeln!(s, "joint,{},{},{},{}", m.name(), j.name(), format_x(p.x), p.y);
                    }
                } else {
                    for p in &curve.points {
                        if p.y != 0.0 {
                            let _ = writeln!(s, "joint,{},{},{},{}", m.name(), j.name(), format_x(p.x), p.y);
                        }
                    }
                }
            }
        }
    }
}

/// Which move is under way.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoveMoment {
    pub what: Move,
    /// Since it began (s), in a recording at its usual pace: since the recording began.
    pub time: f32,
    /// How much of its edit applies `[0, 1]`: less and less once the move is over.
    pub weight: f32,
    /// A recording that plays mirrored: left in the edits is right on the body.
    pub mirrored: bool,
}

/// Follows the moves as the game starts and ends them.
#[derive(Debug, Clone, Copy, Default)]
pub struct MoveClock {
    pub now: Option<MoveMoment>,
    over: bool,
    /// Both the feet and the hands have left the ground in this move.
    flew: bool,
    /// The push came out of a run.
    running: bool,
    /// It has just landed.
    landing: bool,
    pushing: PushPhase,
}

impl MoveClock {
    pub fn begin(&mut self, what: Move) {
        self.now = Some(MoveMoment { what, time: 0.0, weight: 1.0, mirrored: false });
        (self.over, self.flew) = (false, false);
    }

    fn is(&self, what: Move) -> bool {
        self.now.is_some_and(|m| m.what == what)
    }
}

impl ParkourWorld {
    /// One of these moves is under way.
    pub(crate) fn is_doing(&self, moves: &[Move]) -> bool {
        self.move_clock.now.is_some_and(|m| !self.move_clock.over && moves.contains(&m.what))
    }

    /// The share of the usual push the legs or hands give in the move under way.
    pub(crate) fn push_effort(&self) -> f32 {
        1.0 + 0.01 * self.move_clock.now.map_or(0.0, |m| self.run_edits.moves.effort(m.what, Effort::Push))
    }

    /// Values for obstacles: how early the hands come up (share of the usual), and how much higher
    /// and farther out each hand lies on a wall and how much farther away the body stands (m).
    pub(crate) fn hands_early(&self) -> f32 {
        1.0 + 0.01 * self.run_edits.moves.effort(Move::Meet, Effort::Sooner)
    }

    pub(crate) fn hand_shift(&self) -> [f32; 2] {
        let e = |e| 0.01 * self.run_edits.moves.effort(Move::AtWall, e);
        [e(Effort::HandHeight), 0.5 * e(Effort::HandsApart)]
    }

    /// Hand height and outward shift on the wall for one side (0 = left, 1 = right), combining
    /// the wall sliders with per-side arm edits (m).
    pub(crate) fn wall_hand_shift(&self, side: usize) -> [f32; 2] {
        let [h, out] = self.hand_shift();
        let arm = self.run_edits.moves.at(Move::AtWall, [Joint::LeftArm, Joint::RightArm][side], 0.0);
        let arm_out = self.run_edits.moves.at(Move::AtWall, [Joint::LeftArmOut, Joint::RightArmOut][side], 0.0);
        [h + 0.004 * arm, out + 0.003 * arm_out]
    }

    /// Extra elbow pole shift `(outward, up)` for one arm pinned to a wall (m).
    pub(crate) fn wall_elbow_shift(&self, side: usize) -> [f32; 2] {
        let arm = self.run_edits.moves.at(Move::AtWall, [Joint::LeftArm, Joint::RightArm][side], 0.0).to_radians();
        let arm_out = self.run_edits.moves.at(Move::AtWall, [Joint::LeftArmOut, Joint::RightArmOut][side], 0.0).to_radians();
        let elbow = self.run_edits.moves.at(Move::AtWall, [Joint::LeftElbow, Joint::RightElbow][side], 0.0).to_radians();
        [0.25 * arm_out.sin() + 0.12 * elbow.sin(), 0.18 * arm.sin() + 0.10 * arm_out.sin().abs()]
    }

    pub(crate) fn arms_length(&self) -> f32 {
        let avg_elbow = 0.5
            * (self.run_edits.moves.at(Move::AtWall, Joint::LeftElbow, 0.0)
                + self.run_edits.moves.at(Move::AtWall, Joint::RightElbow, 0.0));
        let bend_in = (-0.0015 * avg_elbow).clamp(-0.08, 0.10);
        (AT_ARMS_LENGTH + 0.01 * self.run_edits.moves.effort(Move::AtWall, Effort::Away) + bend_in).max(0.24)
    }

    /// Pelvis height offset of the move under way (m).
    pub(crate) fn move_hip_height(&self) -> f32 {
        let Some(m) = self.move_clock.now else { return 0.0 };
        0.01 * self.run_edits.moves.at_moment(m, Joint::HipsHeight, 0.0)
    }

    pub(crate) fn wind_up_change(&self) -> f32 {
        self.move_clock.now.map_or(0.0, |m| self.run_edits.moves.effort(m.what, Effort::WindUp))
    }

    /// Cartwheel rotation angle (deg) from which pressing push allows flipping tricks
    /// instead of forcing a blocked jump.
    pub(crate) fn cartwheel_flip_angle(&self) -> f32 {
        (crate::cart_full::DEFAULT_FLIP_ANGLE
            + self.run_edits.moves.effort(Move::CartFull, Effort::FlipAngle))
        .clamp(90.0, 290.0)
    }

    /// How long after both feet land upright out of a cartwheel the rebound jump window stays open (s).
    pub(crate) fn cartwheel_rebound_window(&self) -> f32 {
        (crate::cart_full::DEFAULT_REBOUND_WINDOW
            + self.run_edits.moves.effort(Move::CartFull, Effort::ReboundWindow))
        .clamp(0.0, 0.50)
    }

    /// Minimum cartwheel momentum carry share `[0, 1]` required to throw a flip off both feet.
    pub(crate) fn cartwheel_flip_carry(&self) -> f32 {
        (crate::cart_full::FLIPS_WITH
            + 0.01 * self.run_edits.moves.effort(Move::CartFull, Effort::FlipCarry))
        .clamp(0.20, 0.95)
    }

    /// Which move this step belongs to. (Vaults, safety rolls and wall kicks begin where the game
    /// starts them.)
    pub(crate) fn update_move_clock(&mut self, dt: f32, input: &LimbInput, telem: &PhysicsTelemetry) {
        let phase = self.push.phase;
        let steering = input.move_dir[0].hypot(input.move_dir[1]);
        let bending_down = input.wants_hand_plant();
        let grounded = telem.feet_grounded;
        let mut c = self.move_clock;
        let entered = |p: PushPhase| phase == p && c.pushing != p;

        if entered(PushPhase::Gather) {
            c.running = telem.speed_horiz > RUN_UP;
            c.begin(self.push.pressed_for(c.running));
        } else if entered(PushPhase::AirAttempt) {
            c.begin(Move::PushMidair);
        } else if bending_down
            && (grounded || telem.hands_grounded)
            && !matches!(c.now.map(|m| m.what), Some(Move::CartFull | Move::SpeedVault | Move::SafetyRoll))
        {
            c.begin(Move::CartFull);
        }
        c.pushing = phase;
        let landing = self.fall.is_landing() || self.fall.is_running_on();
        if landing && !c.landing && !c.is(Move::Catch) && !c.is(Move::Stagger) {
            c.begin(Move::Land);
        }
        c.landing = landing;

        let idle = c.now.is_none() || c.over || c.is(Move::Stand);
        let at_wall = self.walls.does == AtWall::Stops && self.walls.catching > 0.0;
        let meets = self.collisions.brace > 0.02 && !at_wall;
        let stepping = self.stands_on_a_step();
        let turning = grounded
            && self.run_blend > 0.3
            && (self.turn_rate.abs() > 0.25 || self.visual.visible_bank.abs() > 0.04);
        let in_turn = (c.is(Move::TurnJog) || c.is(Move::TurnSprint)) && !c.over;
        if at_wall && phase == PushPhase::Idle {
            if !c.is(Move::AtWall) {
                c.begin(Move::AtWall);
                // (It eases in.)
                c.now.iter_mut().for_each(|m| m.weight = 0.0);
            }
        } else if meets
            && !c.is(Move::Meet)
            && (idle || c.is(Move::SetOff) || c.is(Move::Stop) || c.is(Move::Land) || in_turn || c.is(Move::StepOver))
        {
            c.begin(Move::Meet);
        } else if stepping && (!c.is(Move::StepOver) || c.over) && (idle || c.is(Move::SetOff) || in_turn) {
            c.begin(Move::StepOver);
        } else if idle && grounded && steering > 0.08 && telem.speed_horiz < 1.0 && self.run_blend < 0.3 {
            c.begin(Move::SetOff);
        } else if (idle || c.is(Move::SetOff) || in_turn)
            && grounded
            && steering < 0.08
            && telem.speed_horiz > 1.0
            && self.run_blend > 0.3
        {
            // (Not when it lands from a jump and slides.)
            c.begin(Move::Stop);
        } else if turning && !in_turn && (idle || c.is(Move::SetOff) && c.now.is_some_and(|m| m.time > 0.4)) {
            let what = if self.gait_speed > 3.5 { Move::TurnSprint } else { Move::TurnJog };
            let right = (if self.turn_rate.abs() > 0.05 {
                self.turn_rate
            } else {
                self.visual.visible_bank
            }) < 0.0;
            c.begin(what);
            if let Some(m) = &mut c.now {
                // (It eases in, and mirrors right turns against left turns.)
                m.weight = 0.0;
                m.mirrored = right;
            }
        } else if (idle || c.is(Move::Stop) || in_turn || c.is(Move::StepOver))
            && !grounded
            && self.fall.air_time > DROP_AFTER
        {
            c.begin(Move::Drop);
        } else if c.now.is_none() && grounded && steering < 0.08 && telem.speed_horiz < 0.3 && phase == PushPhase::Idle {
            c.begin(Move::Stand);
            // (It eases in.)
            c.now.iter_mut().for_each(|m| m.weight = 0.0);
        }

        if let Some(mut m) = c.now {
            // The keys that make a jump a flip can come a moment after the push.
            if matches!(phase, PushPhase::Gather | PushPhase::Extend) {
                m.what = self.push.pressed_for(c.running);
            }
            c.flew |= !grounded && !telem.hands_grounded;
            let pushing = matches!(phase, PushPhase::Gather | PushPhase::Extend) || self.push.launched;
            c.over |= match m.what {
                Move::Stand => !grounded || steering > 0.08 || telem.speed_horiz > 0.6 || bending_down,
                Move::SetOff => m.time > 0.9 || steering < 0.08 || (!grounded && m.time > 0.3),
                Move::Stop => steering > 0.08 || (telem.speed_horiz < 0.15 && m.time > 0.6),
                Move::TurnJog | Move::TurnSprint => {
                    !grounded
                        || self.run_blend <= 0.2
                        || (self.turn_rate.abs() < 0.12 && self.visual.visible_bank.abs() < 0.02)
                }
                Move::StepOver => !stepping,
                Move::PushMidair => phase != PushPhase::AirAttempt,
                Move::SpeedVault => self.speed_vault_timer <= 0.0,
                Move::SafetyRoll => !self.safety_roll.is_active(),
                Move::WallKick => m.time > 0.15 && (grounded || telem.hands_grounded),
                Move::Land => m.time > LANDED || (!grounded && m.time > 0.2),
                Move::Drop => grounded || telem.hands_grounded,
                // (These belong to a fall, which is over.)
                Move::Catch | Move::Brace | Move::Stagger => true,
                Move::AtWall => !at_wall,
                Move::Meet => !meets,
                g if g.is_get_up() => true,
                Move::CartFull => {
                    grounded && !bending_down && m.time > 0.2 && self.takeoff_drive.remaining <= 0.0
                }
                _ => !pushing && grounded && (c.flew || m.time > 0.5),
            };
            m.time += dt;
            m.weight = if c.over { m.weight - dt / LET_GO } else { (m.weight + dt / LET_GO).min(1.0) };
            c.now = (m.weight > 0.0).then_some(m);
        }
        self.move_clock = c;
    }

    /// The same during a fall, where instinct moves the body and not the player. Once it hits the
    /// ground the muscles let go, and there is nothing left to edit until it gets up.
    pub(crate) fn update_fall_clock(&mut self, dt: f32) {
        let what = match self.fall.phase {
            FallPhase::Bracing => Move::Brace,
            // (Thrown off balance by an obstacle, or by a landing.)
            FallPhase::Recovering if self.move_clock.is(Move::Stagger) || self.collisions.stunned > 0.0 => Move::Stagger,
            FallPhase::Recovering => Move::Catch,
            FallPhase::GettingUp => {
                self.move_clock.now = self.get_up.as_ref().map(|g| g.moment());
                return;
            }
            FallPhase::None | FallPhase::Limp => {
                self.move_clock = MoveClock::default();
                return;
            }
        };
        if !self.move_clock.is(what) {
            self.move_clock = MoveClock::default();
            self.move_clock.begin(what);
        }
        if let Some(m) = &mut self.move_clock.now {
            m.time += dt;
        }
    }

    /// The landing that instinct sees coming, a little earlier or later than usual if so edited.
    pub(crate) fn foreseen(&self, f: LandingForecast) -> LandingForecast {
        let earlier = self.run_edits.moves.effort(Move::Brace, Effort::Notice);
        LandingForecast { time_to_impact: f.time_to_impact / (1.0 + 0.01 * earlier), ..f }
    }

    /// Shifts what the joints aim for by the edits of the move under way.
    pub(crate) fn edit_aim(&mut self, pose: &mut CoordinatedPoseTargets) {
        let Some(m) = self.move_clock.now else { return };
        if self.run_edits.moves.get(m.what).is_none() {
            return;
        }
        let height = 0.01 * self.run_edits.moves.at_moment(m, Joint::HipsHeight, LEAD);
        if height != 0.0 {
            pose.target_pelvis_height = (pose.target_pelvis_height + height).clamp(0.35, 1.05);
        }
        let mut p = JointPose {
            spine: pose.spine,
            neck: pose.neck,
            shoulder: [pose.l_shoulder, pose.r_shoulder],
            elbow: [pose.l_elbow_x, pose.r_elbow_x],
            hip: [pose.l_hip, pose.r_hip],
            knee: [pose.l_knee_x, pose.r_knee_x],
        };
        let limits = self.joint_limits;
        self.edit_joints(m, &mut p, &limits);
        (pose.spine, pose.neck) = (p.spine, p.neck);
        [pose.l_shoulder, pose.r_shoulder] = p.shoulder;
        [pose.l_elbow_x, pose.r_elbow_x] = p.elbow;
        [pose.l_hip, pose.r_hip] = p.hip;
        [pose.l_knee_x, pose.r_knee_x] = p.knee;
        let lw = self.run_edits.moves.at_moment(m, Joint::LeftWrist, LEAD).clamp(-75.0, 75.0).to_radians();
        let rw = self.run_edits.moves.at_moment(m, Joint::RightWrist, LEAD).clamp(-75.0, 75.0).to_radians();
        let la = self.run_edits.moves.at_moment(m, Joint::LeftAnkle, LEAD).clamp(-55.0, 45.0).to_radians();
        let ra = self.run_edits.moves.at_moment(m, Joint::RightAnkle, LEAD).clamp(-55.0, 45.0).to_radians();
        self.visual.trick_wrist_pitch = [lw, rw];
        self.visual.trick_ankle_pitch = [la, ra];
    }

    /// The same for the pose that instinct aims for in a fall.
    pub(crate) fn edit_fall_aim(&self, pose: &JointPose) -> JointPose {
        let mut pose = *pose;
        if let Some(m) = self.move_clock.now.filter(|m| self.run_edits.moves.get(m.what).is_some()) {
            self.edit_joints(m, &mut pose, &self.joint_limits);
        }
        pose
    }

    fn edit_joints(&self, m: MoveMoment, pose: &mut JointPose, limits: &AnatomicalJointLimits) {
        let deg = |j: Joint| self.run_edits.moves.at_moment(m, j, LEAD).to_radians();
        use Joint as J;
        // (Which way each angle counts is told at `AnatomicalJointLimits`.)
        let l = limits;
        let shift = |aim: &mut f32, change: f32, range: [f32; 2]| {
            if change != 0.0 {
                *aim = clamp_limit(*aim + change, range);
            }
        };
        shift(&mut pose.spine[0], -deg(J::Bend), l.spine_x);
        shift(&mut pose.spine[1], deg(J::Twist), l.spine_y);
        shift(&mut pose.spine[2], -deg(J::SideLean), l.spine_z);
        shift(&mut pose.neck[0], -deg(J::Nod), l.neck_x);
        shift(&mut pose.neck[1], deg(J::Look), l.neck_y);
        shift(&mut pose.neck[2], -deg(J::HeadTilt), l.neck_z);
        shift(&mut pose.shoulder[0][0], deg(J::LeftArm), l.l_shoulder_x);
        shift(&mut pose.shoulder[1][0], deg(J::RightArm), l.r_shoulder_x);
        shift(&mut pose.shoulder[0][1], deg(J::LeftArmRoll), l.l_shoulder_y);
        shift(&mut pose.shoulder[1][1], deg(J::RightArmRoll), l.r_shoulder_y);
        shift(&mut pose.elbow[0], deg(J::LeftElbow), l.elbow_x);
        shift(&mut pose.elbow[1], deg(J::RightElbow), l.elbow_x);
        shift(&mut pose.hip[0][0], deg(J::LeftThigh), l.l_hip_x);
        shift(&mut pose.hip[1][0], deg(J::RightThigh), l.r_hip_x);
        shift(&mut pose.hip[0][1], deg(J::LeftThighRoll), l.l_hip_y);
        shift(&mut pose.hip[1][1], deg(J::RightThighRoll), l.r_hip_y);
        shift(&mut pose.knee[0], -deg(J::LeftKnee), l.knee_x);
        shift(&mut pose.knee[1], -deg(J::RightKnee), l.knee_x);
        let shoulders = [[l.l_shoulder_x, l.l_shoulder_y, l.l_shoulder_z], [l.r_shoulder_x, l.r_shoulder_y, l.r_shoulder_z]];
        let hips = [[l.l_hip_x, l.l_hip_y, l.l_hip_z], [l.r_hip_x, l.r_hip_y, l.r_hip_z]];
        let ([l_shoulder, r_shoulder], [l_hip, r_hip]) = (&mut pose.shoulder, &mut pose.hip);
        for (aim, change, side, range) in [
            (l_shoulder, deg(J::LeftArmOut), -1.0, shoulders[0]),
            (r_shoulder, deg(J::RightArmOut), 1.0, shoulders[1]),
            (l_hip, deg(J::LeftThighOut), -1.0, hips[0]),
            (r_hip, deg(J::RightThighOut), 1.0, hips[1]),
        ] {
            if change != 0.0 {
                *aim = outward(*aim, change, side, range);
            }
        }
    }

    /// While the character runs, its visible back, head, arms and legs come from the gait and foot
    /// planner rather than from the joints (`character.rs`), so edits turn them as they are drawn.
    /// Planted feet stay locked to the floor; only swinging legs turn.
    pub(crate) fn edit_run_pose(&self, moment: crate::motion_edits::RunMoment, pose: &mut BonePose) {
        let Some(m) = self.move_clock.now else { return };
        if self.run_edits.moves.get(m.what).is_none() {
            return;
        }
        let share = moment.weight;
        // (Hands that come up to an obstacle are the simulated ones already.)
        let arms = 1.0 - self.collisions.brace;
        turn_upper_body(pose, |j| {
            let s = if j.is_arm() { share * arms } else { share };
            (self.run_edits.moves.at_moment(m, j, 0.0) * s).to_radians()
        });
        // Swinging legs follow leg edits smoothly while planted feet stay put on the floor.
        use Joint as J;
        let leg_joints = [
            (J::LeftThigh, J::LeftThighOut, J::LeftKnee),
            (J::RightThigh, J::RightThighOut, J::RightKnee),
        ];
        for (side, (thigh_j, out_j, knee_j)) in leg_joints.into_iter().enumerate() {
            let swing = crate::motion_edits::swing_window(moment.phase + 0.5 * side as f32, moment.duty);
            let leg_share = share * swing;
            if leg_share <= 0.0 {
                continue;
            }
            let r = |j: Joint| (self.run_edits.moves.at_moment(m, j, 0.0) * leg_share).to_radians();
            let (raise, out, knee) = (r(thigh_j), r(out_j), r(knee_j));
            if raise == 0.0 && out == 0.0 && knee == 0.0 {
                continue;
            }
            let [thigh_b, shin_b, foot_b] = LEGS[side].map(|b| b as usize);
            let before = pose.joints()[foot_b];
            turn_leg(pose, side, raise, out, knee);
            let now = pose.joints();
            // Never push a swinging foot through the floor or step beneath it.
            let floor = self.sample_surface_y(now[foot_b].x, now[foot_b].y + 0.3, now[foot_b].z, 3.0) + 0.08;
            let low = before.y.min(floor);
            if now[foot_b].y < low {
                pose.reach(thigh_b, shin_b, foot_b, now[shin_b], Vec3::new(now[foot_b].x, low, now[foot_b].z));
            }
        }
    }
}

/// Upper bone, lower bone and end of the left and the right arm and leg.
const ARMS: [[RigBone; 3]; 2] = [
    [RigBone::LeftUpperArm, RigBone::LeftForearm, RigBone::LeftHand],
    [RigBone::RightUpperArm, RigBone::RightForearm, RigBone::RightHand],
];
const LEGS: [[RigBone; 3]; 2] = [
    [RigBone::LeftThigh, RigBone::LeftShin, RigBone::LeftFoot],
    [RigBone::RightThigh, RigBone::RightShin, RigBone::RightFoot],
];
const LEG_BONES: [[RigBone; 4]; 2] = [
    [RigBone::LeftThigh, RigBone::LeftShin, RigBone::LeftFoot, RigBone::LeftToe],
    [RigBone::RightThigh, RigBone::RightShin, RigBone::RightFoot, RigBone::RightToe],
];

impl MoveEdits {
    /// Turns the recorded body of a get up. What lies on the floor `floor` carries the body, so it
    /// stays on its spot, and the rest of the arm or leg bends to suit.
    pub(crate) fn turn_recording(&self, m: MoveMoment, floor: f32, pose: &mut BonePose) {
        if self.get(m.what).is_none() {
            return;
        }
        use Joint as J;
        let v = |j: Joint| self.at_moment(m, j, 0.0);
        // No joint goes past its limits, or farther past them than the recording itself.
        let angles = |from: RigBone, to: RigBone| {
            let (z, y, x) = (pose.rot[from as usize].inverse() * pose.rot[to as usize]).to_euler(EulerRot::ZYX);
            [x, y, z]
        };
        let raised = |parent: RigBone, bone: RigBone| {
            let along = pose.rot[parent as usize].inverse() * pose.rot[bone as usize] * Vec3::NEG_Y;
            (-along.z).atan2(-along.y)
        };
        let l = AnatomicalJointLimits::default();
        let (back, neck) = (angles(RigBone::Pelvis, RigBone::Chest), angles(RigBone::Chest, RigBone::Head));
        let bent_arm = ARMS.map(|[upper, fore, _]| angles(upper, fore)[0]);
        let bent_knee = LEGS.map(|[thigh, shin, _]| angles(thigh, shin)[0]);
        let within = |j: Joint, change: f32| {
            let (now, sign, limit) = match j {
                J::Bend => (back[0], -1.0, l.spine_x),
                J::Twist => (back[1], 1.0, l.spine_y),
                J::SideLean => (back[2], -1.0, l.spine_z),
                J::Nod => (neck[0], -1.0, l.neck_x),
                J::Look => (neck[1], 1.0, l.neck_y),
                J::LeftElbow => (bent_arm[0], 1.0, l.elbow_x),
                J::RightElbow => (bent_arm[1], 1.0, l.elbow_x),
                J::LeftArm => (raised(RigBone::Chest, ARMS[0][0]), 1.0, l.l_shoulder_x),
                J::RightArm => (raised(RigBone::Chest, ARMS[1][0]), 1.0, l.r_shoulder_x),
                J::LeftThigh => (raised(RigBone::Pelvis, LEGS[0][0]), 1.0, l.l_hip_x),
                J::RightThigh => (raised(RigBone::Pelvis, LEGS[1][0]), 1.0, l.r_hip_x),
                J::LeftKnee => (bent_knee[0], -1.0, l.knee_x),
                J::RightKnee => (bent_knee[1], -1.0, l.knee_x),
                _ => return change,
            };
            sign * ((now + sign * change).clamp(limit[0].min(now), limit[1].max(now)) - now)
        };
        let turns: Vec<f32> = Joint::ALL.iter().map(|&j| within(j, v(j).to_radians())).collect();
        let was = pose.joints();
        // An arm or leg is free to move once its middle and end are well off the floor.
        let clearance = |[_, mid, end]: [RigBone; 3]| {
            let low = was[mid as usize].y.min(was[end as usize].y) - floor;
            crate::get_up::smootherstep((low - 0.12) / 0.20)
        };
        let free_arms = ARMS.map(clearance);
        let free_legs = LEGS.map(clearance);
        pose.pelvis.y += 0.01 * v(J::HipsHeight);
        turn_upper_body(pose, |j| {
            turns[j as usize]
                * match j {
                    J::LeftArm | J::LeftArmOut | J::LeftElbow => free_arms[0],
                    J::RightArm | J::RightArmOut | J::RightElbow => free_arms[1],
                    _ => 1.0,
                }
        });
        let leg_joints = [
            (J::LeftThigh, J::LeftThighOut, J::LeftKnee),
            (J::RightThigh, J::RightThighOut, J::RightKnee),
        ];
        for (side, (thigh_j, out_j, knee_j)) in leg_joints.into_iter().enumerate() {
            let f = free_legs[side];
            if f > 0.0 {
                turn_leg(pose, side, turns[thigh_j as usize] * f, turns[out_j as usize] * f, turns[knee_j as usize] * f);
            }
        }
        let now = pose.joints();
        for ([root, mid, end], free) in ARMS.into_iter().zip(free_arms).chain(LEGS.into_iter().zip(free_legs)) {
            let (mid, end) = (mid as usize, end as usize);
            if free < 1.0 && now[end].distance(was[end]) > 1e-4 {
                pose.reach(root as usize, mid, end, was[mid].lerp(now[mid], free), was[end].lerp(now[end], free));
            }
        }
        pose.keep_above(floor);
    }
}

impl Joint {
    /// The joint on the other side that does the same in a mirror image, and the sign it has there.
    fn mirrored(self) -> (Joint, f32) {
        use Joint as J;
        match self {
            J::SideLean | J::Twist | J::Look | J::HeadTilt => (self, -1.0),
            J::LeftArm => (J::RightArm, 1.0),
            J::RightArm => (J::LeftArm, 1.0),
            J::LeftArmOut => (J::RightArmOut, 1.0),
            J::RightArmOut => (J::LeftArmOut, 1.0),
            J::LeftArmRoll => (J::RightArmRoll, -1.0),
            J::RightArmRoll => (J::LeftArmRoll, -1.0),
            J::LeftElbow => (J::RightElbow, 1.0),
            J::RightElbow => (J::LeftElbow, 1.0),
            J::LeftWrist => (J::RightWrist, 1.0),
            J::RightWrist => (J::LeftWrist, 1.0),
            J::LeftThigh => (J::RightThigh, 1.0),
            J::RightThigh => (J::LeftThigh, 1.0),
            J::LeftThighOut => (J::RightThighOut, 1.0),
            J::RightThighOut => (J::LeftThighOut, 1.0),
            J::LeftThighRoll => (J::RightThighRoll, -1.0),
            J::RightThighRoll => (J::LeftThighRoll, -1.0),
            J::LeftKnee => (J::RightKnee, 1.0),
            J::RightKnee => (J::LeftKnee, 1.0),
            J::LeftAnkle => (J::RightAnkle, 1.0),
            J::RightAnkle => (J::LeftAnkle, 1.0),
            _ => (self, 1.0),
        }
    }
}

/// Turns one leg of a drawn body (`side` 0 = left, 1 = right) by `(raise, out, knee)` radians.
fn turn_leg(pose: &mut BonePose, side: usize, raise: f32, out: f32, knee: f32) {
    let leg = &LEG_BONES[side];
    let turn = |pose: &mut BonePose, q: Quat, bones: &[RigBone]| {
        for &b in bones {
            pose.rot[b as usize] = (q * pose.rot[b as usize]).normalize();
        }
    };
    let hips = pose.rot[RigBone::Pelvis as usize];
    if raise != 0.0 {
        turn(pose, Quat::from_axis_angle(hips * Vec3::X, raise), leg);
    }
    if out != 0.0 {
        let sign = if side == 0 { -1.0 } else { 1.0 };
        let along = pose.rot[leg[0] as usize] * Vec3::NEG_Y;
        let about = along.cross(hips * Vec3::X * sign).normalize_or_zero();
        if about != Vec3::ZERO {
            let out = out.min(along.angle_between(hips * Vec3::X * sign));
            turn(pose, Quat::from_axis_angle(about, out), leg);
        }
    }
    if knee != 0.0 {
        let hinge = pose.rot[leg[0] as usize] * Vec3::X;
        turn(pose, Quat::from_axis_angle(hinge, -knee), &leg[1..]);
    }
}

/// Turns the back, head and arms of a drawn body by `rad` radians for each joint.
fn turn_upper_body(pose: &mut BonePose, rad: impl Fn(Joint) -> f32) {
    use {Joint as J, RigBone as B};
    let turn = |pose: &mut BonePose, q: Quat, bones: &[RigBone]| {
        for &b in bones {
            pose.rot[b as usize] = (q * pose.rot[b as usize]).normalize();
        }
    };
    let hips = pose.rot[B::Pelvis as usize];
    let back = |k: f32| {
        Quat::from_axis_angle(hips * Vec3::Y, k * rad(J::Twist))
            * Quat::from_axis_angle(hips * Vec3::Z, -k * rad(J::SideLean))
            * Quat::from_axis_angle(hips * Vec3::X, -k * rad(J::Bend))
    };
    turn(pose, back(0.5), &[B::Spine]);
    turn(pose, back(1.0), &[B::Chest, B::LeftClavicle, B::RightClavicle, B::Neck, B::Head]);
    turn(pose, back(1.0), &ARMS.concat());
    let chest = pose.rot[B::Chest as usize];
    let head = |k: f32| {
        Quat::from_axis_angle(chest * Vec3::Y, k * rad(J::Look))
            * Quat::from_axis_angle(chest * Vec3::X, -k * rad(J::Nod))
    };
    turn(pose, head(0.4), &[B::Neck]);
    turn(pose, head(1.0), &[B::Head]);
    let each = [(J::LeftArm, J::LeftArmOut, J::LeftElbow, -1.0), (J::RightArm, J::RightArmOut, J::RightElbow, 1.0)];
    for (arm, (raise, out, elbow, side)) in ARMS.iter().zip(each) {
        turn(pose, Quat::from_axis_angle(chest * Vec3::X, rad(raise)), arm);
        let along = pose.rot[arm[0] as usize] * Vec3::NEG_Y;
        let about = along.cross(chest * Vec3::X * side).normalize_or_zero();
        if about != Vec3::ZERO {
            // Not past pointing straight out.
            let out = rad(out).min(along.angle_between(chest * Vec3::X * side));
            turn(pose, Quat::from_axis_angle(about, out), arm);
        }
        let hinge = pose.rot[arm[0] as usize] * Vec3::X;
        turn(pose, Quat::from_axis_angle(hinge, rad(elbow)), &arm[1..]);
    }
}

/// Swings an arm or leg `by` radians away from the middle of the body, whichever way it points.
/// `side` is -1 on the left and 1 on the right.
fn outward(aim: [f32; 3], by: f32, side: f32, range: [[f32; 2]; 3]) -> [f32; 3] {
    let q = Rotation::from_euler_angles(aim[0], aim[1], aim[2]);
    let along = q * -Vector::y();
    let about = along.cross(&(Vector::x() * side));
    if about.norm() < 0.05 {
        return aim;
    }
    // Not past pointing straight out.
    let by = by.min(along.angle(&(Vector::x() * side)));
    let (x, y, z) = (Rotation::new(about.normalize() * by) * q).euler_angles();
    [clamp_limit(x, range[0]), clamp_limit(y, range[1]), clamp_limit(z, range[2])]
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion_edits::RunEdits;

    /// Runs a script with these edits; gives the moves in order and what `look` saw on each step.
    fn play<T>(edits: &str, seconds: f32, keys: fn(f32) -> LimbInput, look: fn(&ParkourWorld) -> T) -> (Vec<Move>, Vec<T>) {
        let mut w = ParkourWorld::new_runway_at(rapier3d::na::Vector3::new(0.0, 0.94, 0.0));
        w.run_edits = RunEdits::parse(edits).unwrap();
        let (mut moves, mut seen) = (Vec::new(), Vec::new());
        for i in 0..(60.0 * seconds) as usize {
            w.step(1.0 / 60.0, keys(i as f32 / 60.0));
            if let Some(m) = w.move_clock.now {
                if moves.last() != Some(&m.what) {
                    moves.push(m.what);
                }
            }
            seen.push(look(&w));
        }
        (moves, seen)
    }

    fn run_and_flip(t: f32) -> LimbInput {
        let run = LimbInput { move_dir: [0.0, 1.0], ..Default::default() };
        match t {
            t if t < 0.4 => run,
            t if t < 0.54 => LimbInput { torso_pitch: 1.0, push_off: true, ..run },
            t if t < 1.02 => LimbInput { torso_pitch: 1.0, arm_tuck: true, ..Default::default() },
            _ => LimbInput::default(),
        }
    }

    fn jump(t: f32) -> LimbInput {
        LimbInput { push_off: (0.3..0.4).contains(&t), ..Default::default() }
    }

    fn sprint_and_stop(t: f32) -> LimbInput {
        LimbInput { move_dir: [0.0, if (0.2..1.6).contains(&t) { 1.0 } else { 0.0 }], ..Default::default() }
    }

    #[test]
    fn the_clock_names_the_moves_of_a_scene() {
        let moves = |s, keys| play("", s, keys, |_| ()).0;
        assert_eq!(moves(2.6, jump), [Move::Stand, Move::JumpStanding, Move::Land, Move::Stand]);
        assert_eq!(moves(1.5, run_and_flip)[..2], [Move::SetOff, Move::FrontFlip]);
        assert_eq!(moves(3.4, sprint_and_stop), [Move::Stand, Move::SetOff, Move::Stop, Move::Stand]);
    }

    /// A body dropped so that it falls, which then gets up as soon as it can.
    fn fall_and_get_up<T>(edits: &str, seconds: f32, look: fn(&ParkourWorld) -> T) -> (Vec<Move>, Vec<T>) {
        let mut w = ParkourWorld::new_runway_at(Vector::new(0.0, 0.94, 0.0));
        w.run_edits = RunEdits::parse(edits).unwrap();
        let turned = Rotation::from_euler_angles(-1.1, 0.0, 0.0);
        w.launch_body(Vector::new(0.0, 2.5, 0.0), turned, Vector::new(0.0, 0.0, -2.6), Vector::new(-3.0, 0.0, 0.0));
        let (mut moves, mut seen) = (Vec::new(), Vec::new());
        for _ in 0..(60.0 * seconds) as usize {
            let t = w.compute_telemetry();
            w.step(1.0 / 60.0, LimbInput { get_up: t.can_get_up, ..Default::default() });
            if let Some(m) = w.move_clock.now {
                if moves.last() != Some(&m.what) {
                    moves.push(m.what);
                }
            }
            seen.push(look(&w));
        }
        (moves, seen)
    }

    #[test]
    fn a_fall_can_be_edited_up_to_the_impact_and_from_getting_up() {
        let (moves, down) = fall_and_get_up("", 9.0, |w| (w.fall.phase, w.move_clock.now.is_some()));
        let brace = moves.iter().position(|m| *m == Move::Brace).expect("it braces");
        assert!(moves[brace + 1].is_get_up(), "{moves:?}");
        assert!(down.iter().any(|(phase, _)| *phase == FallPhase::Limp));
        for (phase, editable) in down {
            assert!(phase != FallPhase::Limp || !editable, "nothing drives a limp body");
        }
        let phases = |edits: &str| {
            let seen = fall_and_get_up(edits, 9.0, |w| w.fall.phase).1;
            [FallPhase::Bracing, FallPhase::GettingUp].map(|p| seen.iter().filter(|s| **s == p).count())
        };
        let up = moves[brace + 1].name();
        let (usual, slow) = (phases(""), phases(&format!("number,{up},pace,-30\n")));
        assert_eq!(usual[0], slow[0]);
        assert!(slow[1] > usual[1] + 30, "{} steps to get up, {} at a slower pace", usual[1], slow[1]);
    }

    /// Whatever carries the body stays where it is when the recorded body is turned.
    #[test]
    fn getting_up_differently_keeps_hands_and_feet_on_the_floor() {
        let moves = fall_and_get_up("", 9.0, |_| ()).0;
        let up = moves.iter().find(|m| m.is_get_up()).unwrap().name();
        let mut edits = String::new();
        for i in 0..50 {
            for (joint, by) in [("bend", 12), ("hips_height", 4), ("l_arm", 40), ("r_arm", 40), ("nod", 90)] {
                edits += &format!("joint,{up},{joint},{:.1},{by}\n", i as f32 * 0.1);
            }
        }
        let look = |w: &ParkourWorld| (w.fall.phase == FallPhase::GettingUp).then(|| w.rendered_bones());
        let (was, now) = (fall_and_get_up("", 9.0, look).1, fall_and_get_up(&edits, 9.0, look).1);
        let (mut planted, mut moved) = (0, 0.0f32);
        for (a, b) in was.iter().zip(&now) {
            let (Some(a), Some(b)) = (a, b) else { continue };
            // (The edit itself takes the hips 4 cm down, off a body that lies on the floor.)
            assert!(b.lowest_skin() > -0.07, "{} m into the floor", b.lowest_skin());
            let (ja, jb) = (a.joints(), b.joints());
            // (Hands and ankles. The body as a whole may shift a little where the trunk meets the floor.)
            for end in [RigBone::LeftHand, RigBone::RightHand, RigBone::LeftFoot, RigBone::RightFoot].map(|b| b as usize) {
                if ja[end].y < 0.12 && ja[0].y > 0.35 {
                    planted += 1;
                    let off = ja[end].distance(jb[end]);
                    assert!(off < 0.06, "a planted hand or foot is {off} m from its spot");
                }
            }
            moved = moved.max(ja[RigBone::Head as usize].distance(jb[RigBone::Head as usize]));
            let neck = (b.rot[RigBone::Chest as usize].inverse() * b.rot[RigBone::Head as usize]).to_euler(EulerRot::ZYX).2;
            let before = (a.rot[RigBone::Chest as usize].inverse() * a.rot[RigBone::Head as usize]).to_euler(EulerRot::ZYX).2;
            let lowest = AnatomicalJointLimits::default().neck_x[0].min(before);
            // (The aim stops at the limit. The head itself swings a few degrees past it as the trunk comes up.)
            assert!(neck > lowest - 0.08, "the neck bends {neck} rad");
        }
        assert!(planted > 50 && moved > 0.05, "{planted} planted, head moved {moved} m");
    }

    /// A walk or run into an obstacle of `obstacle_cases.rs`.
    fn into_obstacle<T>(case: &str, edits: &str, look: fn(&ParkourWorld) -> T) -> (Vec<Move>, Vec<T>) {
        let case = crate::obstacle_cases::ObstacleCase::find(case).unwrap();
        let mut w = case.start();
        w.run_edits = RunEdits::parse(edits).unwrap();
        let (mut moves, mut seen) = (Vec::new(), Vec::new());
        for _ in 0..180 {
            w.step(1.0 / 60.0, case.input());
            if let Some(m) = w.move_clock.now {
                if moves.last() != Some(&m.what) {
                    moves.push(m.what);
                }
            }
            seen.push(look(&w));
        }
        (moves, seen)
    }

    #[test]
    fn hands_at_a_wall_go_where_the_edits_put_them() {
        let palms = |edits: &str| {
            let (moves, seen) = into_obstacle("wall-walk", edits, |w| {
                (w.walls.palms(), w.rendered_bones().joints(), w.compute_telemetry().pelvis_pos)
            });
            assert_eq!(moves, [Move::Meet, Move::AtWall]);
            let (palms, joints, hips) = seen.last().unwrap();
            let [l, r] = palms.map(|p| Vec3::from_array(p.expect("both hands are on the wall").0));
            // The visible hands are really there.
            for (palm, hand) in [(l, RigBone::LeftHand), (r, RigBone::RightHand)] {
                assert!(joints[hand as usize].distance(palm) < 0.05);
            }
            let off = Vec3::new(hips[0], 0.0, hips[2]).distance(Vec3::new(0.5 * (l.x + r.x), 0.0, 0.5 * (l.z + r.z)));
            (0.5 * (l.y + r.y), l.distance(r), off)
        };
        let usual = palms("");
        let moved = palms("number,at-wall,hand_height,15\nnumber,at-wall,hands_apart,-10\nnumber,at-wall,wall_distance,8\n");
        for (what, by, wanted) in [
            ("higher", moved.0 - usual.0, 0.15),
            ("apart", moved.1 - usual.1, -0.10),
            ("away", moved.2 - usual.2, 0.08),
        ] {
            assert!((by - wanted).abs() < 0.035, "{what}: {by} m");
        }
    }

    #[test]
    fn a_hit_can_be_edited_before_and_after() {
        let look = |w: &ParkourWorld| (w.collisions.brace > 0.5, w.fall.phase, w.measure_joint_angles().l_elbow_x);
        let (moves, usual) = into_obstacle("wall-jog", "", look);
        assert_eq!(moves[..2], [Move::Meet, Move::Stagger], "{moves:?}");
        let up = |s: &[(bool, FallPhase, f32)]| s.iter().position(|s| s.0).unwrap();
        let early = into_obstacle("wall-jog", "number,meet-obstacle,hands_early,30\n", look).1;
        assert!(up(&early) + 4 < up(&usual), "{} and {}", up(&early), up(&usual));
        let bent: String = (0..40).map(|i| format!("joint,stagger,l_elbow,{:.2},50\n", i as f32 * 0.05)).collect();
        let bent = into_obstacle("wall-jog", &bent, look).1;
        // (At first the wall folds the arm. Once it is free, the soft arm goes part of the way.)
        let stumbles = |s: &(bool, FallPhase, f32)| s.1 == FallPhase::Recovering;
        let further: Vec<f32> =
            usual.iter().zip(&bent).filter(|(a, b)| stumbles(a) && stumbles(b)).map(|(a, b)| b.2 - a.2).collect();
        let free = &further[further.len() / 2..];
        let by = free.iter().sum::<f32>() / free.len() as f32;
        assert!(by > 0.15, "the free elbow bends {by} rad further");
    }

    #[test]
    fn edits_survive_writing_and_reading() {
        let text = "joint,front-flip,l_knee,0.50,30\nnumber,jump-standing,push_strength,-20\njoint,stand,l_elbow,0.00,15\njoint,getup-side-b,bend,4.90,-7\n";
        let e = RunEdits::parse(text).unwrap();
        assert_eq!(RunEdits::parse(&e.to_csv()).unwrap(), e);
        assert!((e.moves.at(Move::FrontFlip, Joint::LeftKnee, 0.5) - 30.0).abs() < 1e-4);
        assert_eq!(e.moves.at(Move::FrontFlip, Joint::LeftKnee, 0.7), 0.0);
        assert_eq!(e.moves.at(Move::BackFlip, Joint::LeftKnee, 0.5), 0.0);
        assert_eq!(e.moves.at(Move::Stand, Joint::LeftElbow, 7.0), 15.0);
        // Zeros leave nothing behind.
        assert!(RunEdits::parse("joint,front-flip,l_knee,0.50,0\n").unwrap() == RunEdits::parse("").unwrap());
    }

    #[test]
    fn a_weaker_push_jumps_lower_and_a_held_pose_shows() {
        let height = |edits: &str| {
            let seen = play(edits, 1.6, jump, |w| w.compute_telemetry().pelvis_pos[1]).1;
            seen.into_iter().fold(0.0f32, f32::max)
        };
        let (usual, weak) = (height(""), height("number,jump-standing,push_strength,-25\n"));
        assert!(usual - weak > 0.2, "{usual} m, and {weak} m with a weaker push");
        let elbow = |edits: &str| *play(edits, 1.0, |_| LimbInput::default(), |w| w.measure_joint_angles().l_elbow_x).1.last().unwrap();
        let bent = (elbow("joint,stand,l_elbow,0.00,40\n") - elbow("")).to_degrees();
        assert!((30.0..50.0).contains(&bent), "the elbow bends {bent} degrees further");
    }

    #[test]
    fn an_arm_swings_outward_whichever_way_it_points() {
        let all = [[-3.2, 3.2]; 3];
        for raise in [0.2f32, 1.2, 2.6] {
            for side in [-1.0f32, 1.0] {
                let e = outward([raise, 0.0, 0.0], 0.5, side, all);
                let along = Rotation::from_euler_angles(e[0], e[1], e[2]) * -Vector::<f32>::y();
                assert!((along.x * side - 0.5f32.sin()).abs() < 1e-3, "{raise} {side}: {along:?}");
            }
        }
    }

    #[test]
    fn every_move_exposes_every_joint() {
        for &m in Move::ALL {
            let count = m.joints().count();
            assert_eq!(count, Joint::ALL.len(), "{} exposes {count} joints", m.name());
        }
    }

    #[test]
    fn setting_off_and_stopping_respond_to_leg_and_hip_edits() {
        let mut set_off_edits = String::new();
        let mut stop_edits = String::new();
        for i in 0..40 {
            let t = i as f32 * 0.05;
            set_off_edits += &format!(
                "joint,set-off,l_knee,{t:.2},45\njoint,set-off,r_knee,{t:.2},45\njoint,set-off,hips_height,{t:.2},-6\n"
            );
            stop_edits += &format!(
                "joint,stop,l_thigh,{t:.2},30\njoint,stop,r_thigh,{t:.2},30\njoint,stop,hips_height,{t:.2},-6\n"
            );
        }
        let look = |w: &ParkourWorld| {
            let b = w.rendered_bones();
            (
                w.move_clock.now.map(|m| m.what),
                b.pelvis.y,
                b.joints(),
                w.visual.foot_lock.solves.map(|s| s.is_some_and(|x| x.planted)),
            )
        };
        let (_, base) = play("", 3.0, sprint_and_stop, look);
        let (_, edited_set_off) = play(&set_off_edits, 3.0, sprint_and_stop, look);
        let (_, edited_stop) = play(&stop_edits, 3.0, sprint_and_stop, look);
        let (mut set_off_hip_drop, mut set_off_swing_diff) = (0.0f32, 0.0f32);
        for (a, b) in base.iter().zip(&edited_set_off) {
            if a.0 == Some(Move::SetOff) && b.0 == Some(Move::SetOff) {
                set_off_hip_drop = set_off_hip_drop.max(a.1 - b.1);
                for (side, foot) in [(0, RigBone::LeftFoot), (1, RigBone::RightFoot)] {
                    if !a.3[side] && !b.3[side] {
                        set_off_swing_diff = set_off_swing_diff.max(a.2[foot as usize].distance(b.2[foot as usize]));
                    }
                }
            }
        }
        let (mut stop_hip_drop, mut stop_swing_diff, mut stop_frames) = (0.0f32, 0.0f32, 0usize);
        for (a, b) in base.iter().zip(&edited_stop) {
            if a.0 == Some(Move::Stop) && b.0 == Some(Move::Stop) {
                stop_frames += 1;
                stop_hip_drop = stop_hip_drop.max(a.1 - b.1);
                for (side, foot) in [(0, RigBone::LeftFoot), (1, RigBone::RightFoot)] {
                    if !a.3[side] && !b.3[side] {
                        stop_swing_diff = stop_swing_diff.max(a.2[foot as usize].distance(b.2[foot as usize]));
                    }
                }
            }
        }
        assert!(set_off_hip_drop > 0.03, "set-off hips dropped by {set_off_hip_drop} m");
        assert!(set_off_swing_diff > 0.04, "set-off swinging foot moved by {set_off_swing_diff} m");
        assert!(stop_frames > 10, "only {stop_frames} stop frames");
        assert!(stop_hip_drop > 0.03, "stop hips dropped by {stop_hip_drop} m");
        assert!(stop_swing_diff > 0.03, "stop swinging foot moved by {stop_swing_diff} m");
    }

    #[test]
    fn wall_arm_edits_move_hands_and_elbows_while_keeping_palms_on_wall() {
        let sample = |edits: &str| {
            let (_, seen) = into_obstacle("wall-walk", edits, |w| (w.walls.palms(), w.rendered_bones().joints()));
            seen.into_iter().last().unwrap()
        };
        let (p0, j0) = sample("");
        let (p1, j1) = sample("joint,at-wall,l_arm,0.00,25\njoint,at-wall,r_arm_out,0.00,30\n");
        let l0 = Vec3::from_array(p0[0].expect("left palm").0);
        let l1 = Vec3::from_array(p1[0].expect("left palm").0);
        let r1 = Vec3::from_array(p1[1].expect("right palm").0);
        // Both palms stay on the wall and the visible hands stay on them.
        assert!(j1[RigBone::LeftHand as usize].distance(l1) < 0.05);
        assert!(j1[RigBone::RightHand as usize].distance(r1) < 0.05);
        assert!(l1.y - l0.y > 0.06, "left hand rose {} m", l1.y - l0.y);
        assert!(
            j1[RigBone::RightForearm as usize].distance(j0[RigBone::RightForearm as usize]) > 0.04,
            "right elbow moved by {} m",
            j1[RigBone::RightForearm as usize].distance(j0[RigBone::RightForearm as usize])
        );
    }

    #[test]
    fn turning_and_stepping_over_activate_and_respond_to_edits() {
        fn jog_turn(t: f32) -> LimbInput {
            let dir = if t < 1.2 { [0.0, 0.32] } else { [0.32, 0.0] };
            LimbInput { move_dir: dir, ..Default::default() }
        }
        let look = |w: &ParkourWorld| (w.move_clock.now, w.rendered_bones().joints());
        let (moves, base) = play("", 2.6, jog_turn, look);
        assert!(moves.contains(&Move::TurnJog), "expected TurnJog in {moves:?}");
        let (_, edited) = play("joint,turn-jog,l_arm,0.00,40\njoint,turn-jog,r_arm,0.00,40\n", 2.6, jog_turn, look);
        let mut hand_diff = 0.0f32;
        for (a, b) in base.iter().zip(&edited) {
            if a.0.is_some_and(|m| m.what == Move::TurnJog) {
                hand_diff = hand_diff.max(a.1[RigBone::LeftHand as usize].distance(b.1[RigBone::LeftHand as usize]));
            }
        }
        assert!(hand_diff > 0.05, "turn-jog hand moved {hand_diff} m");

        let (step_moves, step_base) = into_obstacle("pallet-walk", "", look);
        assert!(step_moves.contains(&Move::StepOver), "expected StepOver in {step_moves:?}");
        let mut step_edits = String::new();
        for i in 0..50 {
            let t = i as f32 * 0.05;
            step_edits += &format!("joint,step-over,l_knee,{t:.2},35\njoint,step-over,r_knee,{t:.2},35\n");
        }
        let (_, step_edited) = into_obstacle("pallet-walk", &step_edits, look);
        let mut step_foot_diff = 0.0f32;
        for (a, b) in step_base.iter().zip(&step_edited) {
            if a.0.is_some_and(|m| m.what == Move::StepOver) {
                step_foot_diff = step_foot_diff
                    .max(a.1[RigBone::LeftFoot as usize].distance(b.1[RigBone::LeftFoot as usize]))
                    .max(a.1[RigBone::RightFoot as usize].distance(b.1[RigBone::RightFoot as usize]));
            }
        }
        assert!(step_foot_diff > 0.03, "step-over swinging foot moved {step_foot_diff} m");
    }

    #[test]
    fn getting_up_leg_edits_keep_planted_feet_put() {
        let moves = fall_and_get_up("", 9.0, |_| ()).0;
        let up = moves.iter().find(|m| m.is_get_up()).unwrap().name();
        let mut edits = String::new();
        for i in 0..50 {
            for (joint, by) in [("l_thigh", 30), ("r_thigh", 30), ("l_knee", 30), ("r_knee", 30)] {
                edits += &format!("joint,{up},{joint},{:.1},{by}\n", i as f32 * 0.1);
            }
        }
        let look = |w: &ParkourWorld| (w.fall.phase == FallPhase::GettingUp).then(|| w.rendered_bones());
        let (was, now) = (fall_and_get_up("", 9.0, look).1, fall_and_get_up(&edits, 9.0, look).1);
        for (a, b) in was.iter().zip(&now) {
            let (Some(a), Some(b)) = (a, b) else { continue };
            assert!(b.lowest_skin() > -0.06, "{} m into the floor", b.lowest_skin());
            let (ja, jb) = (a.joints(), b.joints());
            for end in [RigBone::LeftFoot, RigBone::RightFoot].map(|b| b as usize) {
                if ja[end].y < 0.12 && ja[0].y > 0.35 {
                    let off = ja[end].distance(jb[end]);
                    assert!(off < 0.06, "a planted foot moved {off} m from its spot");
                }
            }
        }
    }
}
