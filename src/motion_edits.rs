//! Hand edits to the motion, kept in `assets/motion/run_edits.csv`: here to walking and running,
//! which repeat with every stride. Those to motions that happen once are in `move_edits.rs`.
//!
//! The jog and the sprint come from code (`subconscious.rs`, `foot_lock.rs`) and a mocap cycle.
//! This layer adds offsets on top of what they produce, so the motion can be shaped by hand
//! without touching that code: curves over the gait cycle (how far the heel lifts, how the trunk
//! leans, ...) and a few numbers (how long a foot stays down, how fast the steps come, ...).
//!
//! The motion editor (`cargo motion-editor`, see `docs/MOTION_EDITOR.md`) shows the result beside
//! recorded runners and writes the file. Every edited point is one line, so `git diff` shows
//! exactly what changed. With no lines the motion is what the code makes it.
//!
//! ```text
//! key,<gait>,<channel>,<phase>,<offset>
//! number,<gait>,<name>,<offset>
//! joint,... and number,<move>,...    (see `move_edits.rs`)
//! ```
//!
//! Phase 0 is the moment that side's foot lands and 1 is its next landing. Points sit every
//! [`PHASE_STEP`]; points that aren't in the file are 0, and a smooth curve runs through them.
//! Between the speeds of the walk, the jog and the sprint the neighbouring sets blend.

use std::fmt::Write as _;
use std::sync::OnceLock;

use bevy::math::{Quat, Vec3};

use crate::character::{spine_thirds, RigBone};
use crate::get_up::BonePose;
use crate::move_edits::{Move, MoveEdits};

/// Points per gait cycle (two steps) on every curve.
pub const SLOTS: usize = 20;
pub const PHASE_STEP: f32 = 1.0 / SLOTS as f32;

/// The edits shipped with the game.
pub const RUN_EDITS_CSV: &str = include_str!("../assets/motion/run_edits.csv");

/// The gaits that can be edited, from slow to fast.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Gait {
    Walk,
    Jog,
    Sprint,
}

impl Gait {
    pub const ALL: [Gait; 3] = [Gait::Walk, Gait::Jog, Gait::Sprint];

    pub fn name(self) -> &'static str {
        match self {
            Gait::Walk => "walk",
            Gait::Jog => "jog",
            Gait::Sprint => "sprint",
        }
    }

    pub fn from_name(s: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|g| g.name() == s)
    }

    /// Speed (m/s) at which this gait's edits apply in full. Slower than the walk they stay the
    /// walk's, faster than the sprint they stay the sprint's.
    pub fn speed(self) -> f32 {
        match self {
            Gait::Walk => 1.1,
            Gait::Jog => 1.8,
            Gait::Sprint => 5.8,
        }
    }

    /// Thumbstick / key input (0 to 1) that runs at that speed.
    pub fn input(self) -> f32 {
        match self {
            Gait::Walk => 0.18,
            Gait::Jog => 0.32,
            Gait::Sprint => 1.0,
        }
    }
}

/// How a curve covers both halves of the cycle, which keeps an edited run even on both sides.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Sides {
    /// Both steps are alike: the curve covers one step (phase 0 to 0.5) and repeats.
    EachStep,
    /// The second step mirrors the first (a turn to the left becomes one to the right).
    Mirrored,
    /// Each arm or leg follows the whole curve, counted from its own side's landing.
    EachLimb,
}

macro_rules! channels {
    ($($id:ident $name:literal $unit:literal $sides:ident $label:literal $plus:literal;)*) => {
        /// Something that can be edited over the gait cycle.
        #[derive(Debug, Clone, Copy, PartialEq, Eq)]
        pub enum Channel { $($id),* }

        impl Channel {
            pub const ALL: &'static [Channel] = &[$(Channel::$id),*];
            pub fn name(self) -> &'static str { match self { $(Channel::$id => $name),* } }
            /// `deg` or `cm`.
            pub fn unit(self) -> &'static str { match self { $(Channel::$id => $unit),* } }
            pub fn sides(self) -> Sides { match self { $(Channel::$id => Sides::$sides),* } }
            pub fn label(self) -> &'static str { match self { $(Channel::$id => $label),* } }
            /// Which way a positive offset goes.
            pub fn plus(self) -> &'static str { match self { $(Channel::$id => $plus),* } }
        }
    };
}

channels! {
    HipHeight "hip_height" "cm" EachStep "Hip height" "up";
    TrunkLean "trunk_lean" "deg" EachStep "Whole back, lean" "forward";
    BackLow "back_low" "deg" EachStep "Lower back" "leaning forward";
    BackMid "back_mid" "deg" EachStep "Middle back" "leaning forward";
    BackTop "back_top" "deg" EachStep "Upper back" "leaning forward";
    HeadPitch "head_pitch" "deg" EachStep "Head nod" "forward";
    ChestTurn "chest_turn" "deg" Mirrored "Chest turn" "left";
    PelvisTurn "pelvis_turn" "deg" Mirrored "Hip turn" "left";
    ShoulderSwing "shoulder_swing" "deg" EachLimb "Arm swing" "forward";
    ShoulderOut "shoulder_out" "deg" EachLimb "Arm, away from the body" "outward";
    ElbowBend "elbow_bend" "deg" EachLimb "Elbow" "more bent";
    FootForward "foot_forward" "cm" EachLimb "Swinging foot, forward" "forward of the hip";
    FootHeight "foot_height" "cm" EachLimb "Swinging foot, height" "up";
    FootPitch "foot_pitch" "deg" EachLimb "Swinging foot, tilt" "toes up";
}
const CHANNELS: usize = Channel::ALL.len();

/// A single value edited for a gait.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Number {
    ContactTime,
    StepRate,
    LandingAhead,
    StepWidth,
    /// How far the body leans into a turn, and how quickly it can turn.
    TurnLean,
    TurnRate,
}

impl Number {
    pub const ALL: [Number; 6] = [
        Number::ContactTime,
        Number::StepRate,
        Number::LandingAhead,
        Number::StepWidth,
        Number::TurnLean,
        Number::TurnRate,
    ];

    pub fn name(self) -> &'static str {
        match self {
            Number::ContactTime => "contact_time",
            Number::StepRate => "step_rate",
            Number::LandingAhead => "landing_ahead",
            Number::StepWidth => "step_width",
            Number::TurnLean => "turn_lean",
            Number::TurnRate => "turn_rate",
        }
    }

    pub fn unit(self) -> &'static str {
        match self {
            Number::ContactTime => "s",
            Number::StepRate => "steps/s",
            Number::LandingAhead | Number::StepWidth => "cm",
            Number::TurnLean | Number::TurnRate => "%",
        }
    }

    /// The most an edit may add or take away.
    pub fn limit(self) -> f32 {
        match self {
            Number::ContactTime => 0.2,
            Number::StepRate => 1.5,
            Number::LandingAhead | Number::StepWidth => 40.0,
            Number::TurnLean => 100.0,
            Number::TurnRate => 50.0,
        }
    }
}

/// The most a curve point may add or take away (degrees or cm).
pub const CURVE_LIMIT: f32 = 120.0;

/// One gait's edits, or a blend of two.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RunEdit {
    curves: [[f32; SLOTS]; CHANNELS],
    numbers: [f32; Number::ALL.len()],
}

impl Default for RunEdit {
    fn default() -> Self {
        Self { curves: [[0.0; SLOTS]; CHANNELS], numbers: [0.0; Number::ALL.len()] }
    }
}

impl RunEdit {
    pub fn number(&self, n: Number) -> f32 {
        self.numbers[n as usize]
    }

    /// Offset of a channel at `phase` (0 = landing of the foot on that side; for the body
    /// channels, of the left foot).
    pub fn at(&self, c: Channel, phase: f32) -> f32 {
        let k = &self.curves[c as usize];
        let x = phase.rem_euclid(1.0) * SLOTS as f32;
        let i = x.floor() as usize % SLOTS;
        let u = x - x.floor();
        let v = |d: usize| k[(i + SLOTS + d - 1) % SLOTS];
        let (a, b, c, d) = (v(0), v(1), v(2), v(3));
        // Catmull-Rom: smooth, and exactly on every point.
        b + 0.5 * u * (c - a + u * (2.0 * a - 5.0 * b + 4.0 * c - d + u * (3.0 * (b - c) + d - a)))
    }

    fn is_zero(&self) -> bool {
        self.numbers.iter().chain(self.curves.iter().flatten()).all(|v| *v == 0.0)
    }

    fn blend(a: &Self, b: &Self, u: f32) -> Self {
        let mix = |x: f32, y: f32| x + (y - x) * u;
        Self {
            curves: std::array::from_fn(|c| std::array::from_fn(|i| mix(a.curves[c][i], b.curves[c][i]))),
            numbers: std::array::from_fn(|i| mix(a.numbers[i], b.numbers[i])),
        }
    }
}

/// All edits: one set per [`Gait`] and one per [`Move`].
#[derive(Debug, Clone, PartialEq, Default)]
pub struct RunEdits {
    gaits: [RunEdit; Gait::ALL.len()],
    /// No gait has an edit.
    empty: bool,
    pub moves: MoveEdits,
}

impl RunEdits {
    /// The edits shipped with the game.
    pub fn shipped() -> &'static RunEdits {
        static EDITS: OnceLock<RunEdits> = OnceLock::new();
        EDITS.get_or_init(|| RunEdits::parse(RUN_EDITS_CSV).expect("assets/motion/run_edits.csv"))
    }

    pub fn gait(&self, g: Gait) -> &RunEdit {
        &self.gaits[g as usize]
    }

    /// The edit at running speed `v` (m/s).
    pub fn at_speed(&self, v: f32) -> RunEdit {
        if self.empty {
            return RunEdit::default();
        }
        let slow = if v < Gait::Jog.speed() { 0 } else { 1 };
        let (a, b) = (Gait::ALL[slow].speed(), Gait::ALL[slow + 1].speed());
        RunEdit::blend(&self.gaits[slow], &self.gaits[slow + 1], ((v - a) / (b - a)).clamp(0.0, 1.0))
    }

    pub fn parse(csv: &str) -> Result<Self, String> {
        let mut out = Self::default();
        for (n, line) in csv.lines().enumerate() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let bad = |what: &str| format!("line {}: {what}: {line}", n + 1);
            let f: Vec<&str> = line.split(',').map(str::trim).collect();
            let value = |s: &str, limit: f32| -> Result<f32, String> {
                match s.parse::<f32>() {
                    Ok(v) if v.is_finite() && v.abs() <= limit => Ok(v),
                    Ok(_) => Err(bad(&format!("offset must be within {limit}"))),
                    Err(_) => Err(bad("not a number")),
                }
            };
            if f[0] == "joint" || f.get(1).is_some_and(|m| Move::from_name(m).is_some()) {
                out.moves.read_line(&f, &value).map_err(|e| if e.starts_with("line ") { e } else { bad(&e) })?;
                continue;
            }
            let gait = f.get(1).and_then(|g| Gait::from_name(g)).ok_or_else(|| bad("unknown motion"))?;
            let edit = &mut out.gaits[gait as usize];
            match (f[0], f.len()) {
                ("key", 5) => {
                    let c = Channel::ALL.iter().copied().find(|c| c.name() == f[2]);
                    // (What the lower back was called at first.)
                    let c = c.or((f[2] == "pelvis_tilt").then_some(Channel::BackLow));
                    let c = c.ok_or_else(|| bad("unknown channel"))?;
                    let x = value(f[3], 1.0)? * SLOTS as f32;
                    let slot = x.round();
                    if (x - slot).abs() > 0.01 || slot < 0.0 || slot >= SLOTS as f32 {
                        return Err(bad(&format!("phase must be a multiple of {PHASE_STEP} from 0 to below 1")));
                    }
                    let (slot, v) = (slot as usize, value(f[4], CURVE_LIMIT)?);
                    let half = SLOTS / 2;
                    let keys = &mut edit.curves[c as usize];
                    match c.sides() {
                        Sides::EachLimb => keys[slot] = v,
                        _ if slot >= half => return Err(bad("this channel's phase runs from 0 to below 0.5")),
                        Sides::EachStep => (keys[slot], keys[slot + half]) = (v, v),
                        Sides::Mirrored => (keys[slot], keys[slot + half]) = (v, -v),
                    }
                }
                ("number", 4) => {
                    let num = Number::ALL.into_iter().find(|c| c.name() == f[2]);
                    let num = num.ok_or_else(|| bad("unknown number"))?;
                    edit.numbers[num as usize] = value(f[3], num.limit())?;
                }
                _ => return Err(bad("expected key,gait,channel,phase,offset or number,gait,name,offset")),
            }
        }
        out.empty = out.gaits.iter().all(RunEdit::is_zero);
        out.moves.tidy();
        Ok(out)
    }

    /// The file's text: always in the same order, zeros left out, so diffs stay small.
    pub fn to_csv(&self) -> String {
        let mut s = String::from(
            "# Hand edits to the motion, added on top of what the code produces.\n\
             # Written by the motion editor (cargo motion-editor), see docs/MOTION_EDITOR.md.\n\
             # key,gait,channel,phase,offset (deg or cm)   number,gait or move,name,offset\n\
             # joint,move,channel,seconds,offset (deg or cm)\n",
        );
        for g in Gait::ALL {
            let e = self.gait(g);
            for n in Number::ALL {
                if e.number(n) != 0.0 {
                    let _ = writeln!(s, "number,{},{},{}", g.name(), n.name(), e.number(n));
                }
            }
            for &c in Channel::ALL {
                let slots = if c.sides() == Sides::EachLimb { SLOTS } else { SLOTS / 2 };
                for (i, v) in e.curves[c as usize][..slots].iter().enumerate() {
                    if *v != 0.0 {
                        let phase = i as f32 * PHASE_STEP;
                        let _ = writeln!(s, "key,{},{},{phase:.2},{v}", g.name(), c.name());
                    }
                }
            }
        }
        self.moves.write_lines(&mut s);
        s
    }
}

fn smoothstep(u: f32) -> f32 {
    let u = u.clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// Share of a swinging foot's edit that applies at gait phase `p` when the foot is down for
/// `duty` of the cycle: none while it is planted, so an edit never makes a planted foot slide.
pub fn swing_window(p: f32, duty: f32) -> f32 {
    let s = (p.rem_euclid(1.0) - duty) / (1.0 - duty).max(1e-3);
    if s <= 0.0 {
        return 0.0;
    }
    smoothstep(s / 0.12) * (1.0 - smoothstep((s - 0.88) / 0.12))
}

/// Where the runner is in the gait cycle, for [`apply_to_pose`].
#[derive(Debug, Clone, Copy)]
pub struct RunMoment {
    /// Cycle phase of the visible feet, 0 = the left foot lands.
    pub phase: f32,
    /// Share of the cycle each foot is planted.
    pub duty: f32,
    /// How much running the visible pose shows `[0, 1]`.
    pub weight: f32,
    /// Horizontal unit vector the character faces.
    pub forward: Vec3,
    /// Height of the floor (m).
    pub ground_y: f32,
}

/// Height of the ankle joint over the floor when the foot is flat on it (m).
const FLAT_ANKLE: f32 = 0.08;

/// Adds the curves to the visible pose. (The hips' height and the numbers are added in
/// `foot_lock.rs` and `physics.rs`, where the steps are planned.) Planted ankles stay where they
/// are: the legs are bent again to reach them from the edited pelvis.
pub(crate) fn apply_to_pose(edit: &RunEdit, m: RunMoment, pose: &mut BonePose) {
    if m.weight <= 0.0 || edit.is_zero() {
        return;
    }
    use RigBone as B;
    let right = m.forward.cross(Vec3::Y).normalize_or(Vec3::X);
    // Offset in radians at this moment, for the body or for one side (0 = left, 1 = right).
    let body = |c: Channel| edit.at(c, m.phase).to_radians() * m.weight;
    let limb = |c: Channel, side: usize| edit.at(c, m.phase + 0.5 * side as f32).to_radians() * m.weight;
    let turn = |pose: &mut BonePose, q: Quat, bones: &[RigBone]| {
        for &b in bones {
            pose.rot[b as usize] = (q * pose.rot[b as usize]).normalize();
        }
    };

    let before = pose.joints();
    turn(pose, Quat::from_rotation_y(body(Channel::PelvisTurn)), &[B::Pelvis]);

    let about_right = |a: f32| Quat::from_axis_angle(right, a);
    // The whole trunk leans as one; on top of that each third of the back takes its own lean,
    // which sets how the back curves. The thirds don't end at the joints, so close in on them.
    let whole = body(Channel::TrunkLean);
    let thirds = [Channel::BackLow, Channel::BackMid, Channel::BackTop].map(|c| whole + body(c));
    if thirds.iter().any(|v| *v != 0.0) {
        let lean = |d: Vec3| d.dot(m.forward).atan2(d.y);
        let start = spine_thirds(&pose.joints(), lean);
        for _ in 0..5 {
            let now = spine_thirds(&pose.joints(), lean);
            let left = |k: usize| start[k] + thirds[k] - now[k];
            let (low, mid, top) = (left(0), left(1), left(2));
            turn(pose, about_right(-low), &[B::Pelvis]);
            turn(pose, about_right(-mid), &[B::Spine]);
            turn(pose, about_right(-top), &[B::Chest, B::LeftClavicle, B::RightClavicle]);
        }
    }
    let chest = body(Channel::ChestTurn);
    turn(pose, Quat::from_rotation_y(0.5 * chest), &[B::Spine]);
    turn(
        pose,
        Quat::from_rotation_y(chest),
        &[
            B::Chest,
            B::LeftClavicle,
            B::RightClavicle,
            B::LeftUpperArm,
            B::LeftForearm,
            B::LeftHand,
            B::RightUpperArm,
            B::RightForearm,
            B::RightHand,
        ],
    );
    let nod = body(Channel::HeadPitch);
    turn(pose, about_right(-nod), &[B::Neck, B::Head]);

    let arms = [
        [B::LeftUpperArm, B::LeftForearm, B::LeftHand],
        [B::RightUpperArm, B::RightForearm, B::RightHand],
    ];
    let legs = [
        [B::LeftThigh, B::LeftShin, B::LeftFoot, B::LeftToe],
        [B::RightThigh, B::RightShin, B::RightFoot, B::RightToe],
    ];
    for side in 0..2 {
        let out = if side == 0 { 1.0 } else { -1.0 };
        let arm = arms[side];
        let swing = about_right(limb(Channel::ShoulderSwing, side))
            * Quat::from_axis_angle(m.forward, out * limb(Channel::ShoulderOut, side));
        turn(pose, swing, &arm);
        // The elbow bends about the upper arm's own sideways axis.
        let hinge = pose.rot[arm[0] as usize] * Vec3::X;
        turn(pose, Quat::from_axis_angle(hinge, limb(Channel::ElbowBend, side)), &arm[1..]);

        let leg = legs[side];
        let [thigh, shin, foot, toe] = leg.map(|b| b as usize);
        let p = m.phase + 0.5 * side as f32;
        let swinging = swing_window(p, m.duty);
        let cm = |c: Channel| 0.01 * edit.at(c, p) * m.weight * swinging;
        let mut ankle = before[foot] + m.forward * cm(Channel::FootForward);
        // An edit may bring the foot down to the floor, not through it.
        ankle.y = (ankle.y + cm(Channel::FootHeight)).max(ankle.y.min(m.ground_y + FLAT_ANKLE));
        pose.reach(thigh, shin, foot, before[shin], ankle);
        let pitch = limb(Channel::FootPitch, side) * swinging;
        turn(pose, about_right(pitch), &[RigBone::ALL[foot], RigBone::ALL[toe]]);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::physics::{LimbInput, ParkourWorld};

    const SAMPLE: &str = "key,sprint,foot_height,0.60,12.5\nkey,jog,trunk_lean,0.10,-3\n\
                          key,jog,chest_turn,0.20,4\nnumber,sprint,contact_time,0.05\n";

    #[test]
    fn shipped_file_is_valid_and_written_the_way_the_editor_writes_it() {
        let shipped = RunEdits::shipped();
        assert_eq!(shipped.to_csv(), RUN_EDITS_CSV.replace("\r\n", "\n"));
    }

    #[test]
    fn edits_survive_writing_and_reading() {
        let e = RunEdits::parse(SAMPLE).unwrap();
        assert_eq!(RunEdits::parse(&e.to_csv()).unwrap(), e);
        assert_eq!(e.to_csv().lines().filter(|l| !l.starts_with('#')).count(), 4);
        let sprint = e.at_speed(6.0);
        assert!((sprint.at(Channel::FootHeight, 0.6) - 12.5).abs() < 1e-4);
        assert_eq!(sprint.at(Channel::FootHeight, 0.2), 0.0);
        assert!((sprint.number(Number::ContactTime) - 0.05).abs() < 1e-6);
        let jog = e.at_speed(1.5);
        assert!((jog.at(Channel::TrunkLean, 0.1) - jog.at(Channel::TrunkLean, 0.6)).abs() < 1e-6);
        assert!((jog.at(Channel::ChestTurn, 0.2) + jog.at(Channel::ChestTurn, 0.7)).abs() < 1e-6);
        // Halfway in speed, half of each.
        let half = e.at_speed(0.5 * (Gait::Jog.speed() + Gait::Sprint.speed()));
        assert!((half.at(Channel::FootHeight, 0.6) - 6.25).abs() < 1e-3);
    }

    #[test]
    fn bad_lines_are_refused_with_their_line_number() {
        for bad in [
            "key,crawl,foot_height,0.6,1",
            "joint,front-flip,l_knee,0.52,1",
            "joint,front-flip,nose,0.5,1",
            "joint,stop,l_knee,0.5,1",
            "number,stand,push_strength,5",
            "key,jog,nose,0.6,1",
            "key,jog,foot_height,0.61,1",
            "key,jog,foot_height,1.0,1",
            "key,jog,trunk_lean,0.6,1",
            "key,jog,foot_height,0.6,NaN",
            "key,jog,foot_height,0.6,500",
            "number,jog,contact_time,3",
            "jog",
        ] {
            let e = RunEdits::parse(&format!("# note\n{bad}\n")).unwrap_err();
            assert!(e.starts_with("line 2"), "{e}");
        }
    }

    /// Visible ankle height range and mean trunk lean of a steady run with these edits.
    fn run(edits: &str, gait: Gait) -> (f32, f32) {
        let mut w = ParkourWorld::new_runway_at(rapier3d::na::Vector3::new(0.0, 0.94, 0.0));
        w.run_edits = RunEdits::parse(edits).unwrap();
        let input = LimbInput { move_dir: [0.0, gait.input()], ..Default::default() };
        let (mut top, mut lean, mut n) = (0.0f32, 0.0, 0);
        for i in 0..420 {
            w.step(1.0 / 60.0, input);
            if i >= 240 {
                let j = w.rendered_bones().joints();
                top = top.max(j[RigBone::LeftFoot as usize].y);
                let t = j[RigBone::Neck as usize] - j[RigBone::Pelvis as usize];
                lean += (-t.z).atan2(t.y).to_degrees();
                n += 1;
            }
        }
        (top, lean / n as f32)
    }

    #[test]
    fn an_edit_changes_the_visible_run() {
        let lift: String = (8..18).map(|i| format!("key,sprint,foot_height,{:.2},15\n", i as f32 * 0.05)).collect();
        let lean: String = (0..10).map(|i| format!("key,sprint,trunk_lean,{:.2},8\n", i as f32 * 0.05)).collect();
        let (top0, lean0) = run("", Gait::Sprint);
        let (top1, lean1) = run(&(lift + &lean), Gait::Sprint);
        assert!((0.12..0.18).contains(&(top1 - top0)), "ankle lifts {top0} -> {top1} m");
        assert!((6.0..10.0).contains(&(lean1 - lean0)), "trunk leans {lean0} -> {lean1} deg");
        // Each third of the back takes its own offset.
        let thirds = |edits: &str| {
            let mut w = ParkourWorld::new_runway_at(rapier3d::na::Vector3::new(0.0, 0.94, 0.0));
            w.run_edits = RunEdits::parse(edits).unwrap();
            let input = LimbInput { move_dir: [0.0, 0.32], ..Default::default() };
            for _ in 0..300 {
                w.step(1.0 / 60.0, input);
            }
            spine_thirds(&w.rendered_bones().joints(), |d| (-d.z).atan2(d.y).to_degrees())
        };
        let curl: String = (0..10)
            .map(|i| format!("key,jog,back_low,{0:.2},-6\nkey,jog,back_top,{0:.2},10\n", i as f32 * 0.05))
            .collect();
        let (a, b) = (thirds(""), thirds(&curl));
        for (k, want) in [(0, -6.0), (1, 0.0), (2, 10.0)] {
            assert!((b[k] - a[k] - want).abs() < 0.7, "third {k}: {} -> {}, wanted {want}", a[k], b[k]);
        }
        // The sprint's edits leave the jog alone.
        let only_sprint = run("key,sprint,foot_height,0.60,15\n", Gait::Jog);
        let plain = run("", Gait::Jog);
        assert!((only_sprint.0 - plain.0).abs() < 0.005, "{only_sprint:?} {plain:?}");
    }
}
