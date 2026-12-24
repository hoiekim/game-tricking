//! Hand edits to motions that happen once: setting off, jumps, vaults and tricks. They live in the
//! same file as the edits to the running motion (`motion_edits.rs`), one line for every point:
//!
//! ```text
//! joint,<move>,<channel>,<seconds since the move began>,<offset>
//! number,<move>,<name>,<offset>
//! ```
//!
//! A point shifts what a joint aims for, not where it ends up: the muscles pull towards the new
//! aim and physics decides the rest. Nothing pushes the body from outside, so a tighter tuck turns
//! a flip faster by itself, and an arm that hits a leg stops there. That is also why how a body
//! tumbles or falls has no curve of its own.
//!
//! To make another motion editable, add it to [`Move`], start it with [`MoveClock::begin`] where
//! the game starts it, and say in [`ParkourWorld::update_move_clock`] when it is over.

use std::fmt::Write as _;

use bevy::math::{Quat, Vec3};
use rapier3d::prelude::{Rotation, Vector};

use crate::character::RigBone;
use crate::get_up::BonePose;
use crate::physics::{LimbInput, ParkourWorld, PhysicsTelemetry};
use crate::push_off::PushPhase;
use crate::subconscious::{clamp_limit, AnatomicalJointLimits, CoordinatedPoseTargets};

/// Seconds between two points of a curve, and how many there are.
pub const MOVE_STEP: f32 = 0.05;
pub const MOVE_SLOTS: usize = 40;
/// Muscles take about this long to follow, so an edit starts to pull this much before the moment it
/// is meant for (s).
const LEAD: f32 = 0.06;
/// How quickly an edit lets go once its move is over (s).
const LET_GO: f32 = 0.2;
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
        LeftArm "l_arm" "deg" "Left arm, forward and up" "forward";
        RightArm "r_arm" "deg" "Right arm, forward and up" "forward";
        LeftArmOut "l_arm_out" "deg" "Left arm, away from the body" "outward";
        RightArmOut "r_arm_out" "deg" "Right arm, away from the body" "outward";
        LeftElbow "l_elbow" "deg" "Left elbow" "more bent";
        RightElbow "r_elbow" "deg" "Right elbow" "more bent";
        LeftThigh "l_thigh" "deg" "Left thigh, forward and up" "forward";
        RightThigh "r_thigh" "deg" "Right thigh, forward and up" "forward";
        LeftThighOut "l_thigh_out" "deg" "Left thigh, away from the other" "outward";
        RightThighOut "r_thigh_out" "deg" "Right thigh, away from the other" "outward";
        LeftKnee "l_knee" "deg" "Left knee" "more bent";
        RightKnee "r_knee" "deg" "Right knee" "more bent";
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
    }
    unit 0
    label 1
}

impl Effort {
    /// The most an edit may add or take away.
    pub fn limit(self) -> f32 {
        match self {
            Effort::Push => 30.0,
            Effort::WindUp => 0.2,
        }
    }
}

impl Move {
    /// The values that shape this move.
    pub fn efforts(self) -> &'static [Effort] {
        use Move as M;
        match self {
            M::Stand | M::SetOff | M::Stop | M::PushMidair | M::SafetyRoll => &[],
            M::CartFull | M::WallKick | M::SpeedVault => &[Effort::Push],
            _ => &[Effort::Push, Effort::WindUp],
        }
    }

    /// The joints that show. While the character runs, its visible legs follow the steps instead.
    pub fn joints(self) -> impl Iterator<Item = Joint> {
        let running = matches!(self, Move::SetOff | Move::Stop);
        Joint::ALL.iter().copied().filter(move |j| !running || !j.is_leg())
    }

    /// Points on this move's curves: a pose that is simply held has one.
    pub fn slots(self) -> usize {
        if self == Move::Stand { 1 } else { MOVE_SLOTS }
    }
}

impl Joint {
    fn is_leg(self) -> bool {
        use Joint as J;
        matches!(
            self,
            J::HipsHeight | J::LeftThigh | J::RightThigh | J::LeftThighOut | J::RightThighOut | J::LeftKnee | J::RightKnee
        )
    }
}

/// The most a point may add or take away (degrees or cm).
pub const JOINT_LIMIT: f32 = 120.0;

#[derive(Debug, Clone, PartialEq)]
struct MoveEdit {
    curves: [[f32; MOVE_SLOTS]; JOINTS],
    efforts: [f32; Effort::ALL.len()],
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
            let none = MoveEdit { curves: [[0.0; MOVE_SLOTS]; JOINTS], efforts: [0.0; Effort::ALL.len()] };
            self.moves.push((m, none));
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
        let k = &e.curves[j as usize];
        if m.slots() == 1 {
            return k[0];
        }
        let x = (time / MOVE_STEP).max(0.0);
        let (i, u) = (x as usize, x.fract());
        // (Level before the first point, nothing after the last.)
        let v = |d: usize| k.get((i + d).max(1) - 1).copied().unwrap_or(0.0);
        let (a, b, c, d) = (v(0), v(1), v(2), v(3));
        b + 0.5 * u * (c - a + u * (2.0 * a - 5.0 * b + 4.0 * c - d + u * (3.0 * (b - c) + d - a)))
    }

    /// Reads one line of the file, split at its commas. `value` reads a number within a limit.
    pub(crate) fn read_line(
        &mut self,
        f: &[&str],
        value: &dyn Fn(&str, f32) -> Result<f32, String>,
    ) -> Result<(), String> {
        let m = f.get(1).and_then(|m| Move::from_name(m)).ok_or("unknown move")?;
        match (f[0], f.len()) {
            ("joint", 5) => {
                let j = Joint::from_name(f[2]).filter(|j| m.joints().any(|k| k == *j));
                let j = j.ok_or("unknown joint for this move")?;
                let x = value(f[3], MOVE_SLOTS as f32)? / MOVE_STEP;
                let slot = x.round();
                if (x - slot).abs() > 0.01 || slot < 0.0 || slot >= m.slots() as f32 {
                    let last = (m.slots() - 1) as f32 * MOVE_STEP;
                    return Err(format!("time must be a multiple of {MOVE_STEP} from 0 to {last:.2}"));
                }
                self.entry(m).curves[j as usize][slot as usize] = value(f[4], JOINT_LIMIT)?;
            }
            ("number", 4) => {
                let e = Effort::from_name(f[2]).filter(|e| m.efforts().contains(e));
                let e = e.ok_or("unknown number for this move")?;
                self.entry(m).efforts[e as usize] = value(f[3], e.limit())?;
            }
            _ => return Err("expected joint,move,channel,seconds,offset or number,move,name,offset".into()),
        }
        Ok(())
    }

    /// Drops moves that have only zeros.
    pub(crate) fn tidy(&mut self) {
        self.moves.retain(|(_, e)| e.efforts.iter().chain(e.curves.iter().flatten()).any(|v| *v != 0.0));
        self.moves.sort_by_key(|(m, _)| *m as usize);
    }

    pub(crate) fn write_lines(&self, s: &mut String) {
        for (m, e) in &self.moves {
            for n in Effort::ALL.iter().filter(|n| e.efforts[**n as usize] != 0.0) {
                let _ = writeln!(s, "number,{},{},{}", m.name(), n.name(), e.efforts[*n as usize]);
            }
            for j in Joint::ALL {
                for (i, v) in e.curves[*j as usize].iter().enumerate().filter(|(_, v)| **v != 0.0) {
                    let _ = writeln!(s, "joint,{},{},{:.2},{v}", m.name(), j.name(), i as f32 * MOVE_STEP);
                }
            }
        }
    }
}

/// Which move is under way.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MoveMoment {
    pub what: Move,
    /// Since it began (s).
    pub time: f32,
    /// How much of its edit applies `[0, 1]`: less and less once the move is over.
    pub weight: f32,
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
    pushing: PushPhase,
}

impl MoveClock {
    pub fn begin(&mut self, what: Move) {
        self.now = Some(MoveMoment { what, time: 0.0, weight: 1.0 });
        (self.over, self.flew) = (false, false);
    }

    fn is(&self, what: Move) -> bool {
        self.now.is_some_and(|m| m.what == what)
    }
}

impl ParkourWorld {
    /// The share of the usual push the legs or hands give in the move under way.
    pub(crate) fn push_effort(&self) -> f32 {
        1.0 + 0.01 * self.move_clock.now.map_or(0.0, |m| self.run_edits.moves.effort(m.what, Effort::Push))
    }

    pub(crate) fn wind_up_change(&self) -> f32 {
        self.move_clock.now.map_or(0.0, |m| self.run_edits.moves.effort(m.what, Effort::WindUp))
    }

    /// Which move this step belongs to. (Vaults, safety rolls and wall kicks begin where the game
    /// starts them.)
    pub(crate) fn update_move_clock(&mut self, dt: f32, input: &LimbInput, telem: &PhysicsTelemetry) {
        let phase = self.push.phase;
        let steering = input.move_dir[0].hypot(input.move_dir[1]);
        let bending_down =
            input.arm_raise < -0.25 && (input.torso_pitch > 0.35 || input.torso_roll.abs() > 0.35);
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

        let idle = c.now.is_none() || c.over || c.is(Move::Stand);
        if idle && grounded && steering > 0.08 && telem.speed_horiz < 1.0 && self.run_blend < 0.3 {
            c.begin(Move::SetOff);
        } else if (idle || c.is(Move::SetOff)) && grounded && steering < 0.08 && telem.speed_horiz > 1.0 && self.run_blend > 0.3
        {
            // (Not when it lands from a jump and slides.)
            c.begin(Move::Stop);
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
                Move::PushMidair => phase != PushPhase::AirAttempt,
                Move::SpeedVault => self.speed_vault_timer <= 0.0,
                Move::SafetyRoll => self.parkour_roll_timer <= 0.0,
                Move::WallKick => m.time > 0.15 && (grounded || telem.hands_grounded),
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

    /// Shifts what the joints aim for by the edits of the move under way.
    pub(crate) fn edit_aim(&self, pose: &mut CoordinatedPoseTargets, limits: &AnatomicalJointLimits) {
        let Some(m) = self.move_clock.now else { return };
        if self.run_edits.moves.get(m.what).is_none() {
            return;
        }
        let v = |j: Joint| self.run_edits.moves.at(m.what, j, m.time + LEAD) * m.weight;
        let deg = |j: Joint| v(j).to_radians();
        use Joint as J;
        // (Which way each angle counts is told at `AnatomicalJointLimits`.)
        let l = limits;
        let shift = |aim: &mut f32, change: f32, range: [f32; 2]| {
            if change != 0.0 {
                *aim = clamp_limit(*aim + change, range);
            }
        };
        shift(&mut pose.target_pelvis_height, 0.01 * v(J::HipsHeight), [0.35, 1.05]);
        shift(&mut pose.spine[0], -deg(J::Bend), l.spine_x);
        shift(&mut pose.spine[1], deg(J::Twist), l.spine_y);
        shift(&mut pose.spine[2], -deg(J::SideLean), l.spine_z);
        shift(&mut pose.neck[0], -deg(J::Nod), l.neck_x);
        shift(&mut pose.neck[1], deg(J::Look), l.neck_y);
        shift(&mut pose.l_shoulder[0], deg(J::LeftArm), l.l_shoulder_x);
        shift(&mut pose.r_shoulder[0], deg(J::RightArm), l.r_shoulder_x);
        shift(&mut pose.l_elbow_x, deg(J::LeftElbow), l.elbow_x);
        shift(&mut pose.r_elbow_x, deg(J::RightElbow), l.elbow_x);
        shift(&mut pose.l_hip[0], deg(J::LeftThigh), l.l_hip_x);
        shift(&mut pose.r_hip[0], deg(J::RightThigh), l.r_hip_x);
        shift(&mut pose.l_knee_x, -deg(J::LeftKnee), l.knee_x);
        shift(&mut pose.r_knee_x, -deg(J::RightKnee), l.knee_x);
        let shoulders = [[l.l_shoulder_x, l.l_shoulder_y, l.l_shoulder_z], [l.r_shoulder_x, l.r_shoulder_y, l.r_shoulder_z]];
        let hips = [[l.l_hip_x, l.l_hip_y, l.l_hip_z], [l.r_hip_x, l.r_hip_y, l.r_hip_z]];
        for (aim, change, side, range) in [
            (&mut pose.l_shoulder, deg(J::LeftArmOut), -1.0, shoulders[0]),
            (&mut pose.r_shoulder, deg(J::RightArmOut), 1.0, shoulders[1]),
            (&mut pose.l_hip, deg(J::LeftThighOut), -1.0, hips[0]),
            (&mut pose.r_hip, deg(J::RightThighOut), 1.0, hips[1]),
        ] {
            if change != 0.0 {
                *aim = outward(*aim, change, side, range);
            }
        }
    }

    /// While the character runs, its visible back, head and arms come from the recorded gait and
    /// not from the joints (`character.rs`), so there the edit turns them as they are drawn.
    /// `share` is how much of the running pose shows.
    pub(crate) fn edit_run_pose(&self, share: f32, pose: &mut BonePose) {
        let Some(m) = self.move_clock.now else { return };
        if self.run_edits.moves.get(m.what).is_none() {
            return;
        }
        use {Joint as J, RigBone as B};
        let rad = |j: Joint| (self.run_edits.moves.at(m.what, j, m.time) * m.weight * share).to_radians();
        let turn = |pose: &mut BonePose, q: Quat, bones: &[RigBone]| {
            for &b in bones {
                pose.rot[b as usize] = (q * pose.rot[b as usize]).normalize();
            }
        };
        let arms = [
            [B::LeftUpperArm, B::LeftForearm, B::LeftHand],
            [B::RightUpperArm, B::RightForearm, B::RightHand],
        ];
        let hips = pose.rot[B::Pelvis as usize];
        let back = |k: f32| {
            Quat::from_axis_angle(hips * Vec3::Y, k * rad(J::Twist))
                * Quat::from_axis_angle(hips * Vec3::Z, -k * rad(J::SideLean))
                * Quat::from_axis_angle(hips * Vec3::X, -k * rad(J::Bend))
        };
        turn(pose, back(0.5), &[B::Spine]);
        turn(pose, back(1.0), &[B::Chest, B::LeftClavicle, B::RightClavicle, B::Neck, B::Head]);
        turn(pose, back(1.0), &arms.concat());
        let chest = pose.rot[B::Chest as usize];
        let head = |k: f32| {
            Quat::from_axis_angle(chest * Vec3::Y, k * rad(J::Look))
                * Quat::from_axis_angle(chest * Vec3::X, -k * rad(J::Nod))
        };
        turn(pose, head(0.4), &[B::Neck]);
        turn(pose, head(1.0), &[B::Head]);
        let each = [(J::LeftArm, J::LeftArmOut, J::LeftElbow, -1.0), (J::RightArm, J::RightArmOut, J::RightElbow, 1.0)];
        for (arm, (raise, out, elbow, side)) in arms.iter().zip(each) {
            turn(pose, Quat::from_axis_angle(chest * Vec3::X, rad(raise)), arm);
            let along = pose.rot[arm[0] as usize] * Vec3::NEG_Y;
            let about = along.cross(chest * Vec3::X * side).normalize_or_zero();
            if about != Vec3::ZERO {
                turn(pose, Quat::from_axis_angle(about, rad(out)), arm);
            }
            let hinge = pose.rot[arm[0] as usize] * Vec3::X;
            turn(pose, Quat::from_axis_angle(hinge, rad(elbow)), &arm[1..]);
        }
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
        assert_eq!(moves(2.0, jump), [Move::Stand, Move::JumpStanding, Move::Stand]);
        assert_eq!(moves(1.5, run_and_flip)[..2], [Move::SetOff, Move::FrontFlip]);
        assert_eq!(moves(3.4, sprint_and_stop), [Move::Stand, Move::SetOff, Move::Stop, Move::Stand]);
    }

    #[test]
    fn edits_survive_writing_and_reading() {
        let text = "joint,front-flip,l_knee,0.50,30\nnumber,jump-standing,push_strength,-20\njoint,stand,l_elbow,0.00,15\n";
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
}
