//! The fixed scenes that show each requirement: where the character starts, which keys are held
//! when, and from where the scene is watched. The words and limits are in
//! `motion_guard/requirements.md`, under the same id.

use bevy::math::{Quat, Vec3};
use game_tricking::demo_scripts::{self, DemoSequence};
use game_tricking::obstacle_cases::ObstacleCase;
use game_tricking::motion_edits::RunEdits;
use game_tricking::move_edits::MoveMoment;
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry};
use game_tricking::tricks::{RecognizedTrick, TrickDetector};
use rapier3d::prelude::{Rotation, Vector};

use super::game::Block;
use super::player_view::PlayerView;
use super::track::{phase_code, Frame, Track, FPS, GETTING_UP};

const DT: f32 = 1.0 / FPS;
/// Experience of the character in every scene.
const EXPERIENCE: f32 = 55.0;

/// What a scene's keys may depend on.
pub struct Moment<'a> {
    /// Time since the first recorded frame (s), negative while warming up.
    pub t: f32,
    pub before: &'a PhysicsTelemetry,
    pub world: &'a ParkourWorld,
    /// A number the scene can keep from frame to frame, 0 at first.
    pub memory: &'a mut f32,
}

type Keys = fn(Moment) -> LimbInput;

#[derive(Clone, Copy)]
pub enum Place {
    /// The warehouse of the game, with the hips above this spot of the floor (or this high).
    Warehouse([f32; 3]),
    /// An endless empty floor, for steady running.
    Runway,
    /// In full stride on the way to an obstacle: a name from `obstacle_cases`.
    RunUp(&'static str),
}

/// The body thrown into the air: hips, turn (rad about x, y, z), speed and spin.
#[derive(Clone, Copy)]
pub struct Throw {
    pub at: [f32; 3],
    pub turned: [f32; 3],
    pub speed: [f32; 3],
    pub spin: [f32; 3],
}

/// Which numbers describe the scene.
#[derive(Clone, Copy, PartialEq)]
pub enum Kind {
    Stand,
    /// Steady running straight ahead.
    Gait,
    /// Speeding up and stopping.
    StartStop,
    /// A new direction at time `at`, `degrees` to the right.
    Turn { at: f32, degrees: f32 },
    /// Steady running round a curve, `rate` rad/s to the left.
    Curve { rate: f32 },
    Jump,
    Landing,
    Fall,
    GetUp,
    Trick(Name),
    /// Walking, jogging or sprinting into something.
    Obstacle,
    /// The player's camera, which turns over with the body if `turns_over`. The keys are relative
    /// to the picture. `at` is when the player steers to the side (s).
    Camera { turns_over: bool, at: f32 },
}

/// The trick the game must recognise.
#[derive(Clone, Copy, PartialEq, Debug)]
pub enum Name {
    CartFull,
    CartFront,
    Cartwheel,
    Corkscrew,
    Frontflip,
    Backflip,
    Sideflip,
    ButterflyTwist,
    WallKickFlip,
    SpeedVault,
    ParkourRoll,
}

impl Name {
    pub fn is(self, t: &RecognizedTrick) -> bool {
        format!("{self:?}") == format!("{t:?}")
    }
}

/// From where the scene is watched: the compass angle of the viewer (0 behind a character that
/// runs along -Z, 90 on its right, 180 in front) and how far they look down (deg).
#[derive(Clone, Copy)]
pub struct View {
    pub around: f32,
    pub down: f32,
    /// Height of the visible space (m).
    pub tall: f32,
    /// How fast the viewer goes round, to stay behind a run in a circle (deg/s).
    pub turning: f32,
}

const fn view(around: f32, down: f32, tall: f32) -> View {
    View { around, down, tall, turning: 0.0 }
}

impl View {
    /// The view at time `t` (s).
    pub fn at(self, t: f32) -> View {
        View { around: self.around + self.turning * t, ..self }
    }
}

pub struct Scenario {
    pub id: &'static str,
    pub place: Place,
    pub throw: Option<Throw>,
    /// Seconds played before the first recorded frame.
    pub warm: f32,
    pub seconds: f32,
    pub keys: Keys,
    pub kind: Kind,
    pub view: View,
    /// The part shown in slow motion and on the contact sheet (s).
    pub focus: (f32, f32),
}

/// What the simulation said on one recorded frame, for the numbers.
pub struct Live {
    pub telemetry: PhysicsTelemetry,
    pub facing: f32,
    /// Speed of the fastest body part (m/s).
    pub fastest_part: f32,
    /// Deepest visible part inside a wall or an obstacle (m).
    pub in_obstacle: f32,
    /// The jump, trick or other single move under way, for the motion editor.
    pub moment: Option<MoveMoment>,
}

pub struct Played {
    pub track: Track,
    pub live: Vec<Live>,
    /// Tricks the game recognised, with their flip and twist (deg) and peak height (m).
    pub tricks: Vec<(RecognizedTrick, f32, f32, f32)>,
    /// The running edits it was played with.
    pub edits: RunEdits,
}

fn none() -> LimbInput {
    LimbInput::default()
}

fn go(x: f32, ahead: f32) -> LimbInput {
    LimbInput { move_dir: [x, ahead], ..none() }
}

/// `mag` in the direction `deg` to the right of straight ahead.
fn heading(deg: f32, mag: f32) -> LimbInput {
    let (s, c) = deg.to_radians().sin_cos();
    go(mag * s, mag * c)
}

/// Lying after a fall: waits, then presses get up once, and lets go of everything.
fn get_up(m: Moment) -> LimbInput {
    LimbInput { get_up: m.t >= 0.0 && m.before.can_get_up, ..none() }
}

const JOG: f32 = 0.32;
/// The warehouse's clear lane, seen from its start.
const LANE: Place = Place::Warehouse([0.0, 0.94, 2.5]);
const MIDDLE: Place = Place::Warehouse([0.0, 0.94, 0.0]);
const SIDE: View = view(90.0, 0.0, 2.25);
const TRICK_SIDE: View = view(65.0, 6.0, 2.8);

const fn throw(at: [f32; 3], turned: [f32; 3], speed: [f32; 3], spin: [f32; 3]) -> Option<Throw> {
    Some(Throw { at, turned, speed, spin })
}

pub const SCENARIOS: &[Scenario] = &[
    // --- Standing and running ---
    Scenario {
        id: "stand",
        place: MIDDLE,
        throw: None,
        warm: 1.0,
        seconds: 2.0,
        keys: |_| none(),
        kind: Kind::Stand,
        view: view(135.0, 0.0, 2.25),
        focus: (0.0, 1.0),
    },
    Scenario {
        id: "jog",
        place: Place::Runway,
        throw: None,
        warm: 4.0,
        seconds: 4.0,
        keys: |_| go(0.0, JOG),
        kind: Kind::Gait,
        view: SIDE,
        focus: (0.0, 1.5),
    },
    Scenario {
        id: "sprint",
        place: Place::Runway,
        throw: None,
        warm: 4.0,
        seconds: 3.0,
        keys: |_| go(0.0, 1.0),
        kind: Kind::Gait,
        view: SIDE,
        focus: (0.0, 1.1),
    },
    Scenario {
        id: "start-stop",
        place: Place::Warehouse([0.0, 0.94, 5.0]),
        throw: None,
        warm: 0.5,
        seconds: 3.2,
        keys: |m| if (0.2..1.6).contains(&m.t) { go(0.0, 1.0) } else { none() },
        kind: Kind::StartStop,
        view: SIDE,
        focus: (1.4, 2.6),
    },
    // --- Turning ---
    Scenario {
        id: "turn-small-jog",
        place: Place::Runway,
        throw: None,
        warm: 3.0,
        seconds: 2.2,
        keys: |m| if m.t < 0.5 { go(0.0, JOG) } else { heading(-20.0, JOG) },
        kind: Kind::Turn { at: 0.5, degrees: -20.0 },
        view: view(0.0, 8.0, 2.25),
        focus: (0.4, 1.6),
    },
    Scenario {
        id: "turn-90-jog",
        place: Place::Runway,
        throw: None,
        warm: 3.0,
        seconds: 2.4,
        keys: |m| if m.t < 0.5 { go(0.0, JOG) } else { go(JOG, 0.0) },
        kind: Kind::Turn { at: 0.5, degrees: 90.0 },
        view: view(-30.0, 15.0, 2.25),
        focus: (0.4, 1.6),
    },
    Scenario {
        id: "turn-180-jog",
        place: Place::Runway,
        throw: None,
        warm: 3.0,
        seconds: 2.8,
        keys: |m| if m.t < 0.5 { go(0.0, JOG) } else { go(0.0, -JOG) },
        kind: Kind::Turn { at: 0.5, degrees: 180.0 },
        view: view(50.0, 15.0, 2.25),
        focus: (0.4, 1.9),
    },
    Scenario {
        id: "turn-90-sprint",
        place: Place::Runway,
        throw: None,
        warm: 3.0,
        seconds: 2.8,
        keys: |m| if m.t < 0.4 { go(0.0, 1.0) } else { go(1.0, 0.0) },
        kind: Kind::Turn { at: 0.4, degrees: 90.0 },
        view: view(-30.0, 15.0, 2.25),
        focus: (0.3, 1.8),
    },
    Scenario {
        id: "turn-180-sprint",
        place: Place::Runway,
        throw: None,
        warm: 3.0,
        seconds: 3.2,
        keys: |m| if m.t < 0.4 { go(0.0, 1.0) } else { go(0.0, -1.0) },
        kind: Kind::Turn { at: 0.4, degrees: 180.0 },
        view: view(50.0, 15.0, 2.25),
        focus: (0.3, 2.1),
    },
    Scenario {
        id: "curve-jog",
        place: Place::Runway,
        throw: None,
        warm: 5.0,
        seconds: 3.0,
        // (The curve starts two seconds before the first recorded frame.)
        keys: |m| heading(-(0.8 * (m.t + 2.0).max(0.0)).to_degrees(), JOG),
        kind: Kind::Curve { rate: 0.8 },
        view: View { around: 82.0, down: 5.0, tall: 2.25, turning: 45.8 },
        focus: (0.0, 1.5),
    },
    Scenario {
        id: "curve-sprint",
        place: Place::Runway,
        throw: None,
        warm: 5.0,
        seconds: 3.0,
        keys: |m| heading(-(0.6 * (m.t + 2.0).max(0.0)).to_degrees(), 1.0),
        kind: Kind::Curve { rate: 0.6 },
        view: View { around: 57.0, down: 5.0, tall: 2.25, turning: 34.4 },
        focus: (0.0, 1.2),
    },
    // --- Jumping ---
    Scenario {
        id: "jump-standing",
        place: MIDDLE,
        throw: None,
        warm: 0.7,
        seconds: 2.0,
        keys: |m| LimbInput { push_off: (0.2..0.3).contains(&m.t), ..none() },
        kind: Kind::Jump,
        view: view(90.0, 0.0, 3.0),
        focus: (0.2, 1.4),
    },
    Scenario {
        id: "jump-running",
        place: Place::Warehouse([0.0, 0.94, 4.5]),
        throw: None,
        warm: 0.6,
        seconds: 2.0,
        keys: |m| LimbInput { push_off: (0.1..0.2).contains(&m.t), ..go(0.0, 1.0) },
        kind: Kind::Jump,
        view: view(90.0, 0.0, 3.0),
        focus: (0.1, 1.2),
    },
    Scenario {
        id: "push-midair",
        place: Place::Warehouse([0.0, 3.0, 0.0]),
        throw: None,
        warm: 0.0,
        seconds: 1.8,
        keys: |m| LimbInput { push_off: (0.2..0.3).contains(&m.t), ..none() },
        kind: Kind::Jump,
        view: view(90.0, 0.0, 4.0),
        focus: (0.0, 1.0),
    },
    Scenario {
        id: "push-after-bend",
        place: MIDDLE,
        throw: None,
        warm: 0.4,
        seconds: 2.2,
        keys: |m| LimbInput {
            torso_pitch: if m.t < 0.85 { 1.0 } else { 0.0 },
            push_off: (0.5..0.6).contains(&m.t),
            ..none()
        },
        kind: Kind::Jump,
        view: view(90.0, 0.0, 3.0),
        focus: (0.4, 1.5),
    },
    // --- Landing ---
    Scenario {
        id: "landing-clean",
        place: Place::Warehouse([5.0, 2.44, -3.5]),
        throw: None,
        warm: 0.3,
        seconds: 2.2,
        keys: |m| if m.t < 0.8 { go(-0.6, 0.0) } else { none() },
        kind: Kind::Landing,
        view: view(0.0, 4.0, 3.6),
        focus: (0.35, 1.45),
    },
    Scenario {
        id: "landing-shaky",
        place: MIDDLE,
        throw: throw([0.0, 1.5, 0.0], [-0.42, 0.0, 0.0], [0.0, 0.0, -1.2], [0.0; 3]),
        warm: 0.0,
        seconds: 2.4,
        keys: |_| none(),
        kind: Kind::Landing,
        view: view(90.0, 0.0, 2.6),
        focus: (0.0, 1.4),
    },
    Scenario {
        id: "landing-failed",
        place: MIDDLE,
        throw: throw([0.0, 1.6, 0.0], [0.95, 0.0, 0.0], [0.0, 0.5, 1.0], [0.0; 3]),
        warm: 0.0,
        seconds: 2.4,
        keys: |_| none(),
        kind: Kind::Landing,
        view: view(90.0, 0.0, 2.6),
        focus: (0.0, 1.2),
    },
    // --- Falling and getting up ---
    Scenario {
        id: "fall-short-backflip",
        place: MIDDLE,
        throw: throw([0.0, 1.9, 0.0], [0.5, 0.0, 0.0], [0.0, 2.6, 0.8], [5.0, 0.0, 0.0]),
        warm: 0.0,
        seconds: 2.4,
        keys: |_| LimbInput { arm_tuck: true, ..none() },
        kind: Kind::Fall,
        view: view(90.0, 4.0, 3.4),
        focus: (0.0, 1.4),
    },
    Scenario {
        id: "fall-trip",
        place: MIDDLE,
        throw: throw([0.0, 2.5, 0.0], [-1.1, 0.0, 0.0], [0.0, 0.0, -2.6], [-3.0, 0.0, 0.0]),
        warm: 0.0,
        seconds: 2.4,
        keys: |_| go(0.0, 1.0),
        kind: Kind::Fall,
        view: view(90.0, 4.0, 3.4),
        focus: (0.0, 1.3),
    },
    Scenario {
        id: "fall-high",
        place: MIDDLE,
        throw: throw([0.0, 6.0, 0.0], [-0.05, 0.0, 0.0], [0.0, 0.0, -0.8], [0.0; 3]),
        warm: 0.0,
        seconds: 2.6,
        keys: |_| go(0.0, 1.0),
        kind: Kind::Fall,
        view: view(90.0, 0.0, 6.6),
        focus: (0.4, 1.7),
    },
    Scenario {
        id: "getup-back",
        place: MIDDLE,
        throw: throw([0.0, 0.5, 0.0], [1.5, 0.0, 0.0], [0.0; 3], [0.0; 3]),
        warm: 3.6,
        seconds: 5.5,
        keys: get_up,
        kind: Kind::GetUp,
        view: view(90.0, 6.0, 2.25),
        focus: (0.0, 3.6),
    },
    Scenario {
        id: "getup-front",
        place: MIDDLE,
        throw: throw([0.0, 0.5, 0.0], [-1.5, 0.0, 0.0], [0.0; 3], [0.0; 3]),
        warm: 3.6,
        seconds: 5.5,
        keys: get_up,
        kind: Kind::GetUp,
        view: view(90.0, 6.0, 2.25),
        focus: (0.0, 3.6),
    },
    Scenario {
        id: "getup-side",
        place: MIDDLE,
        throw: throw([0.0, 1.0, 0.0], [0.15, 0.0, 1.5], [0.0; 3], [0.0; 3]),
        warm: 3.6,
        seconds: 5.5,
        keys: get_up,
        kind: Kind::GetUp,
        view: view(150.0, 6.0, 2.25),
        focus: (0.0, 3.6),
    },
    // --- Tricks ---
    Scenario {
        id: "cart-full",
        place: MIDDLE,
        throw: None,
        warm: 0.0,
        seconds: 3.6,
        keys: |m| DemoSequence::CartFull.sample_input(m.t),
        kind: Kind::Trick(Name::CartFull),
        view: TRICK_SIDE,
        focus: (0.35, 2.6),
    },
    Scenario {
        id: "cart-front",
        place: MIDDLE,
        throw: None,
        warm: 0.0,
        seconds: 3.6,
        keys: |m| demo_scripts::cart_front(m.t),
        kind: Kind::Trick(Name::CartFront),
        view: TRICK_SIDE,
        focus: (0.35, 2.6),
    },
    Scenario {
        id: "cart-front-bent",
        place: MIDDLE,
        throw: None,
        warm: 0.0,
        seconds: 3.6,
        keys: |m| demo_scripts::cart_front_bent(m.t),
        kind: Kind::Trick(Name::CartFront),
        view: TRICK_SIDE,
        focus: (0.35, 2.6),
    },
    Scenario {
        id: "cartwheel-jump",
        place: MIDDLE,
        throw: None,
        warm: 0.0,
        seconds: 3.6,
        keys: |m| demo_scripts::cartwheel_and_jump(m.t),
        kind: Kind::Trick(Name::Cartwheel),
        view: TRICK_SIDE,
        focus: (0.35, 2.6),
    },
    Scenario {
        id: "corkscrew",
        place: MIDDLE,
        throw: None,
        warm: 0.0,
        seconds: 2.9,
        keys: |m| DemoSequence::Corkscrew.sample_input(m.t),
        kind: Kind::Trick(Name::Corkscrew),
        view: TRICK_SIDE,
        focus: (0.4, 1.8),
    },
    Scenario {
        id: "front-flip",
        place: LANE,
        throw: None,
        warm: 0.0,
        seconds: 2.7,
        keys: |m| match m.t {
            t if t < 0.40 => go(0.0, 1.0),
            t if t < 0.54 => LimbInput { torso_pitch: 1.0, push_off: true, ..go(0.0, 1.0) },
            t if t < 1.02 => LimbInput { torso_pitch: 1.0, arm_tuck: true, ..none() },
            _ => none(),
        },
        kind: Kind::Trick(Name::Frontflip),
        view: TRICK_SIDE,
        focus: (0.4, 1.7),
    },
    Scenario {
        id: "back-flip",
        place: MIDDLE,
        throw: None,
        warm: 0.0,
        seconds: 2.4,
        keys: |m| match m.t {
            t if t < 0.14 => LimbInput { torso_pitch: -1.0, arm_raise: 1.0, push_off: true, ..none() },
            t if t < 0.84 => LimbInput { torso_pitch: -1.0, arm_tuck: true, ..none() },
            _ => none(),
        },
        kind: Kind::Trick(Name::Backflip),
        view: TRICK_SIDE,
        focus: (0.0, 1.5),
    },
    Scenario {
        id: "side-flip",
        place: LANE,
        throw: None,
        warm: 0.0,
        seconds: 2.7,
        keys: |m| match m.t {
            t if t < 0.40 => go(0.0, 1.0),
            t if t < 0.54 => LimbInput { torso_roll: 1.0, push_off: true, ..go(0.0, 1.0) },
            t if t < 1.16 => LimbInput { torso_roll: 1.0, arm_tuck: true, ..none() },
            _ => none(),
        },
        kind: Kind::Trick(Name::Sideflip),
        view: TRICK_SIDE,
        focus: (0.4, 1.7),
    },
    Scenario {
        id: "butterfly-twist",
        place: LANE,
        throw: None,
        warm: 0.0,
        seconds: 2.8,
        keys: |m| match m.t {
            t if t < 0.40 => go(0.0, 1.0),
            t if t < 0.54 => LimbInput { torso_pitch: 0.75, head_turn: -1.0, push_off: true, ..go(0.0, 1.0) },
            t if t < 1.20 => LimbInput { head_turn: -1.0, arm_tuck: true, ..none() },
            _ => none(),
        },
        kind: Kind::Trick(Name::ButterflyTwist),
        view: TRICK_SIDE,
        focus: (0.4, 1.7),
    },
    Scenario {
        id: "wall-kick-flip",
        place: Place::Warehouse([-5.2, 0.94, 2.0]),
        throw: None,
        warm: 0.0,
        seconds: 3.4,
        keys: |m| {
            // (When the jump and then the kick were pressed.)
            let x = m.before.pelvis_pos[0];
            if *m.memory == 0.0 && x < -6.7 {
                *m.memory = m.t;
            }
            if *m.memory > 0.0 && m.t > *m.memory + 0.14 && !m.before.feet_grounded && x < -9.2 {
                *m.memory = -m.t;
            }
            let since = m.t - m.memory.abs();
            match *m.memory {
                j if j == 0.0 => go(-1.0, 0.0),
                j if j > 0.0 && since < 0.12 => LimbInput { push_off: true, ..go(-1.0, 0.0) },
                k if k < 0.0 && since < 0.55 => {
                    LimbInput { torso_pitch: -1.0, push_off: since < 0.10, arm_tuck: since >= 0.10, ..none() }
                }
                _ => none(),
            }
        },
        kind: Kind::Trick(Name::WallKickFlip),
        view: view(0.0, 6.0, 3.6),
        focus: (0.3, 1.9),
    },
    Scenario {
        id: "speed-vault",
        place: Place::Warehouse([-5.5, 0.94, 1.4]),
        throw: None,
        warm: 0.0,
        seconds: 2.2,
        keys: |m| {
            if m.before.obstacle_vault_ready && m.world.vault_cooldown <= 0.0 {
                LimbInput { arm_raise: -1.0, push_off: true, ..go(0.0, 1.0) }
            } else {
                go(0.0, 1.0)
            }
        },
        kind: Kind::Trick(Name::SpeedVault),
        view: view(90.0, 6.0, 3.0),
        focus: (0.3, 1.5),
    },
    Scenario {
        id: "safety-roll",
        place: Place::Warehouse([0.0, 0.94, 4.5]),
        throw: None,
        warm: 0.0,
        seconds: 2.8,
        keys: |m| {
            if m.before.just_rolled || m.world.safety_roll.is_active() {
                *m.memory = 1.0;
            }
            let rolled = *m.memory > 0.0;
            let down = !rolled && !m.before.feet_grounded && m.before.pelvis_vel[1] < -0.5;
            match m.t {
                t if t < 0.35 => go(0.0, 1.0),
                t if t < 0.48 => LimbInput { push_off: true, ..go(0.0, 1.0) },
                _ if down || m.world.safety_roll.is_active() => {
                    LimbInput { torso_pitch: 0.9, arm_tuck: true, ..go(0.0, 1.0) }
                }
                _ => go(0.0, 1.0),
            }
        },
        kind: Kind::Trick(Name::ParkourRoll),
        view: view(90.0, 6.0, 3.0),
        focus: (0.4, 2.0),
    },
    // --- Obstacles ---
    Scenario {
        id: "wall-walk",
        place: Place::RunUp("wall-walk"),
        throw: None,
        warm: 0.0,
        seconds: 3.0,
        keys: |_| run_up("wall-walk").input(),
        kind: Kind::Obstacle,
        view: view(270.0, 6.0, 3.0),
        focus: (0.6, 2.4),
    },
    Scenario {
        id: "wall-slant-walk",
        place: Place::RunUp("wall_slant-walk"),
        throw: None,
        warm: 0.0,
        seconds: 3.0,
        keys: |_| run_up("wall_slant-walk").input(),
        kind: Kind::Obstacle,
        view: view(270.0, 6.0, 3.0),
        focus: (0.6, 2.4),
    },
    Scenario {
        id: "wall-along-jog",
        place: Place::RunUp("wall_angled-jog"),
        throw: None,
        warm: 0.0,
        seconds: 3.0,
        keys: |_| run_up("wall_angled-jog").input(),
        kind: Kind::Obstacle,
        view: view(225.0, 6.0, 3.0),
        focus: (0.2, 2.0),
    },
    Scenario {
        id: "wall-hit-jog",
        place: Place::RunUp("wall-jog"),
        throw: None,
        warm: 0.0,
        seconds: 3.0,
        keys: |_| run_up("wall-jog").input(),
        kind: Kind::Obstacle,
        view: view(270.0, 6.0, 3.0),
        focus: (0.3, 1.9),
    },
    Scenario {
        id: "wall-hit-sprint",
        place: Place::RunUp("wall-sprint"),
        throw: None,
        warm: 0.0,
        seconds: 3.0,
        keys: |_| run_up("wall-sprint").input(),
        kind: Kind::Obstacle,
        view: view(270.0, 6.0, 3.0),
        focus: (0.4, 2.0),
    },
    Scenario {
        id: "crate-hit-sprint",
        place: Place::RunUp("crate-sprint"),
        throw: None,
        warm: 0.0,
        seconds: 3.0,
        keys: |_| run_up("crate-sprint").input(),
        kind: Kind::Obstacle,
        view: view(90.0, 6.0, 3.0),
        focus: (0.4, 2.0),
    },
    Scenario {
        id: "trip-pallets-jog",
        place: Place::RunUp("pallets-jog"),
        throw: None,
        warm: 0.0,
        seconds: 3.0,
        keys: |_| run_up("pallets-jog").input(),
        kind: Kind::Obstacle,
        view: view(180.0, 6.0, 3.0),
        focus: (0.4, 2.0),
    },
    Scenario {
        id: "step-pallet-walk",
        place: Place::RunUp("pallet-walk"),
        throw: None,
        warm: 0.0,
        seconds: 3.0,
        keys: |_| run_up("pallet-walk").input(),
        kind: Kind::Obstacle,
        view: view(90.0, 6.0, 3.0),
        focus: (0.8, 2.2),
    },
    // --- Camera ---
    Scenario {
        id: "camera-side-key",
        place: Place::Runway,
        throw: None,
        warm: 1.5,
        seconds: 4.6,
        keys: |m| if (0.6..3.2).contains(&m.t) { go(1.0, 0.0) } else { go(0.0, 1.0) },
        kind: Kind::Camera { turns_over: false, at: 0.6 },
        view: view(0.0, 62.0, 8.6),
        focus: (0.5, 3.3),
    },
    Scenario {
        id: "camera-inverted-back-flip",
        place: MIDDLE,
        throw: None,
        warm: 0.0,
        seconds: 2.4,
        keys: |m| match m.t {
            t if t < 0.14 => LimbInput { torso_pitch: -1.0, arm_raise: 1.0, push_off: true, ..none() },
            t if t < 0.84 => LimbInput { torso_pitch: -1.0, arm_tuck: true, ..none() },
            _ => none(),
        },
        kind: Kind::Camera { turns_over: true, at: 0.0 },
        view: view(0.0, 0.0, 3.4),
        focus: (0.4, 1.9),
    },
    Scenario {
        id: "camera-inverted-cart-full",
        place: MIDDLE,
        throw: None,
        warm: 0.0,
        seconds: 3.0,
        keys: |m| DemoSequence::CartFull.sample_input(m.t),
        kind: Kind::Camera { turns_over: true, at: 0.0 },
        view: view(0.0, 0.0, 3.4),
        focus: (0.4, 2.0),
    },
];

fn run_up(case: &str) -> ObstacleCase {
    ObstacleCase::find(case).expect("a case of obstacle_cases")
}

pub fn find(id: &str) -> Option<&'static Scenario> {
    SCENARIOS.iter().find(|s| s.id == id)
}

impl Scenario {
    /// The warehouse's blocks, ramps and walls that the character comes near.
    pub fn blocks(&self, track: &Track) -> Vec<Block> {
        let world = self.world();
        let solid = world.collider_set.iter().filter(|(_, c)| c.parent().is_none());
        solid
            .filter_map(|(_, c)| {
                let half = c.shape().as_cuboid()?.half_extents;
                let (at, q) = (c.position().translation.vector, c.position().rotation);
                let turned = Quat::from_xyzw(q.i, q.j, q.k, q.w);
                Some(Block { at: Vec3::new(at.x, at.y, at.z), half: Vec3::new(half.x, half.y, half.z), turned })
            })
            // (Not the floor.)
            .filter(|b| b.at.y + b.half.y > 0.01)
            .filter(|b| {
                track.frames.iter().any(|f| {
                    let p = b.turned.inverse() * (f.pose.pelvis - b.at);
                    (p.abs() - b.half).max(Vec3::ZERO).length() < 0.9
                })
            })
            .collect()
    }

    pub fn world(&self) -> ParkourWorld {
        match self.place {
            Place::Warehouse(p) => ParkourWorld::new_at(Vector::from(p)),
            Place::Runway => ParkourWorld::new_runway_at(Vector::new(0.0, 0.94, 0.0)),
            Place::RunUp(case) => run_up(case).start(),
        }
    }

    /// Plays the scene. `nudge` (0 for the scene as it is) gives the trunk a push of so many mm/s
    /// at the start: how much the motion then differs shows how much a difference means.
    /// The running motion gets `edits` on top.
    pub fn play(&self, nudge: f32, edits: &RunEdits) -> Played {
        let mut world = self.world();
        world.run_edits = edits.clone();
        let mut detector = TrickDetector::new(EXPERIENCE);
        if let Some(t) = self.throw {
            for _ in 0..10 {
                world.step(DT, none());
            }
            world.launch_body(
                Vector::from(t.at),
                Rotation::from_euler_angles(t.turned[0], t.turned[1], t.turned[2]),
                Vector::from(t.speed),
                Vector::from(t.spin),
            );
        }
        let trunk = world.part_handle(BodyPart::Torso);
        let v = *world.rigid_body_set[trunk].linvel() + Vector::new(0.6, 0.2, 1.0) * (0.001 * nudge);
        world.rigid_body_set[trunk].set_linvel(v, true);

        let mut out = Played { track: Track::default(), live: Vec::new(), tricks: Vec::new(), edits: edits.clone() };
        let mut memory = 0.0;
        let mut view = match self.kind {
            Kind::Camera { turns_over, .. } => Some(PlayerView::new(turns_over)),
            _ => None,
        };
        let mut before = world.compute_telemetry();
        let warm = (self.warm * FPS).round() as i32;
        for i in -warm..(self.seconds * FPS).round() as i32 {
            let mut keys = (self.keys)(Moment { t: i as f32 * DT, before: &before, world: &world, memory: &mut memory });
            if let Some(v) = &mut view {
                keys = v.steer(keys, DT);
            }
            let now = world.step(DT, keys);
            detector.update(DT, DT, &now, &keys);
            let eye = view.as_mut().map(|v| v.follow(&world, &now, &keys, detector.is_mid_trick(), DT));
            if i >= 0 {
                let feet = world.visual.foot_lock.solves;
                let running = feet.iter().all(|s| s.is_some());
                out.track.frames.push(Frame {
                    pose: world.rendered_bones(),
                    planted: std::array::from_fn(|k| running && feet[k].is_some_and(|s| s.planted)),
                    phase: phase_code(now.fall_phase),
                });
                out.track.eyes.extend(eye);
                let fastest = |h: &rapier3d::prelude::RigidBodyHandle| world.rigid_body_set[*h].linvel().norm();
                out.live.push(Live {
                    telemetry: now.clone(),
                    facing: world.facing_yaw,
                    in_obstacle: if self.kind == Kind::Obstacle { world.visible_depth_in_obstacles() } else { 0.0 },
                    fastest_part: world.rig.bodies.iter().map(fastest).fold(0.0, f32::max),
                    moment: world.move_clock.now,
                });
            }
            before = now;
        }
        let done = detector.completed_history.iter();
        out.tricks = done.map(|c| (c.trick.clone(), c.flip_deg, c.twist_deg, c.peak_height)).collect();
        // A get up starts from lying down.
        debug_assert!(self.kind != Kind::GetUp || out.track.frames.iter().any(|f| f.phase == GETTING_UP));
        out
    }
}
