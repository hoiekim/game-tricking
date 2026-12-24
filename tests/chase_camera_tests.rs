//! The camera swings round behind the character when the player steers to the side, and settles
//! there: the steering is relative to the camera, so the two must never chase each other.

use game_tricking::{
    chase_camera::{wrap, ChaseCamera, Motion, CURVE_RATE, HAND_HOLD, SWING_MAX_RATE},
    falling::FallPhase,
    physics::{LimbInput, ParkourWorld},
};

const DT: f32 = 1.0 / 60.0;
const FORWARD: [f32; 2] = [0.0, 1.0];
const LEFT: [f32; 2] = [-1.0, 0.0];
const RIGHT: [f32; 2] = [1.0, 0.0];
const BACK: [f32; 2] = [0.0, -1.0];

/// The real character on an open floor, with the camera's yaw as the game works it out.
struct Play {
    world: ParkourWorld,
    chase: ChaseCamera,
    orbit: f32,
    /// Direction of the picture on screen, which trails the orbit and the head-turn pan a little.
    view: f32,
    motion: Motion,
}

/// One frame: camera orbit, facing and how far the picture is from right behind (all rad).
#[derive(Clone, Copy)]
struct Frame {
    orbit: f32,
    facing: f32,
    view: f32,
    off: f32,
    speed: f32,
}

impl Play {
    fn new() -> Self {
        let world = ParkourWorld::new_runway_at(rapier3d::prelude::Vector::new(0.0, 0.94, 0.0));
        Self { world, chase: ChaseCamera::default(), orbit: 0.0, view: 0.0, motion: Motion { grounded: true, ..Default::default() } }
    }

    fn step(&mut self, raw: [f32; 2], extra: LimbInput) -> Frame {
        let move_dir = self.chase.steer(raw, self.view, self.orbit, self.motion, DT);
        let t = self.world.step(DT, LimbInput { move_dir, ..extra });
        self.motion = Motion {
            facing_yaw: t.facing_yaw,
            speed: t.speed_horiz,
            grounded: t.feet_grounded,
            in_trick: false,
            fallen: t.fall_phase != FallPhase::None,
        };
        let neck = self.world.measure_joint_angles().neck[1];
        let pan = self.chase.head_panned(neck, extra.head_turn != 0.0, DT);
        self.orbit = self.chase.follow(self.orbit, self.motion, DT);
        self.view += wrap(self.orbit + pan - self.view) * (1.0 - (-DT * 8.5f32).exp());
        Frame { orbit: self.orbit, facing: t.facing_yaw, view: self.view, off: wrap(t.facing_yaw - self.view), speed: t.speed_horiz }
    }

    fn hold(&mut self, raw: [f32; 2], seconds: f32) -> Vec<Frame> {
        (0..(seconds / DT) as usize).map(|_| self.step(raw, LimbInput::default())).collect()
    }
}

/// Total turn over the frames (rad), counting whole circles.
fn turned(frames: &[Frame], of: fn(&Frame) -> f32) -> f32 {
    frames.windows(2).map(|w| wrap(of(&w[1]) - of(&w[0]))).sum()
}

#[test]
fn camera_ends_up_behind_after_a_side_input() {
    for (raw, side) in [(LEFT, 1.0), (RIGHT, -1.0)] {
        for warm in [0.0, 1.5] {
            let mut play = Play::new();
            play.hold(FORWARD, warm);
            let run = play.hold(raw, 2.5);
            let end = run.last().unwrap();
            println!("side {side}, after {warm} s forward: camera {:.0} deg, facing {:.0}, off by {:.0}",
                end.orbit.to_degrees(), end.facing.to_degrees(), end.off.to_degrees());
            assert!(side * end.orbit > 80f32.to_radians(), "the camera hardly moved: {:.0}", end.orbit.to_degrees());
            assert!(end.off.abs() < 15f32.to_radians(), "camera is {:.0} deg from behind", end.off.to_degrees());

            // Letting go or going forward leaves it right behind, still.
            let on = play.hold(FORWARD, 1.0);
            assert!(on.last().unwrap().off.abs() < 3f32.to_radians());
            assert!(turned(&on[30..], |f| f.orbit).abs() < 3f32.to_radians(), "forward must run straight");
        }
    }
}

#[test]
fn forward_carries_on_from_a_turn() {
    // Going from sideways to forward half way through a sprinting turn, with the camera still
    // coming round: the runner carries on instead of turning back.
    for (raw, side) in [(LEFT, 1.0), (RIGHT, -1.0)] {
        for held in [0.6, 1.0, 1.6] {
            let mut play = Play::new();
            play.hold(FORWARD, 1.5);
            play.hold(raw, held);
            let on = play.hold(FORWARD, 2.0);
            let back = on.windows(2).map(|w| side * wrap(w[1].facing - w[0].facing)).filter(|d| *d < 0.0).sum::<f32>();
            assert!(back > -2f32.to_radians(), "after {held} s: turned back {:.0} degrees", -back.to_degrees());
            assert!(on.last().unwrap().off.abs() < 3f32.to_radians());
        }
    }
}

#[test]
fn a_tap_to_the_side_finishes_the_swing() {
    for raw in [LEFT, RIGHT] {
        let mut play = Play::new();
        play.hold(raw, 0.3);
        let rest = play.hold([0.0, 0.0], 2.0);
        assert!(rest.last().unwrap().off.abs() < 3f32.to_radians(), "off by {:.0}", rest.last().unwrap().off.to_degrees());
    }
}

#[test]
fn held_side_input_never_oscillates_or_spins() {
    // Full keys, both keys together, and a thumbstick at walking and jogging strength.
    for raw in [LEFT, RIGHT, [-0.707, 0.707], [0.707, 0.707], [-0.25, 0.0], [0.5, 0.0], [0.3, -0.3]] {
        for warm in [0.0, 1.5] {
            let mut play = Play::new();
            play.hold(FORWARD, warm);
            let run = play.hold(raw, 12.0);
            let side = -raw[0].signum();
            for w in run.windows(2) {
                let cam = side * wrap(w[1].orbit - w[0].orbit) / DT;
                assert!(cam > -0.02, "{raw:?}: the camera swung back at {cam:.2} rad/s");
                assert!(cam < SWING_MAX_RATE + 0.01, "{raw:?}: the camera swung at {cam:.2} rad/s");
            }
            // Settled: a steady curve, no faster than intended, with the camera behind.
            let settled = &run[6 * 60..];
            let rate = side * turned(settled, |f| f.facing) / 6.0;
            assert!(rate > 0.0 && rate < CURVE_RATE * 1.05, "{raw:?}: curving at {rate:.2} rad/s");
            for f in settled {
                assert!(f.off.abs() < 15f32.to_radians(), "{raw:?}: camera {:.0} deg from behind", f.off.to_degrees());
            }
            let rates: Vec<f32> = settled.windows(31).step_by(30).map(|w| turned(w, |f| f.orbit) / 0.5).collect();
            let spread = rates.iter().cloned().fold(f32::MIN, f32::max) - rates.iter().cloned().fold(f32::MAX, f32::min);
            assert!(spread < 0.12, "{raw:?}: the curve wavers by {spread:.2} rad/s");
        }
    }
}

#[test]
fn a_held_side_key_goes_all_the_way_round() {
    let mut play = Play::new();
    let run = play.hold(LEFT, 11.0);
    let round = turned(&run, |f| f.orbit).to_degrees();
    assert!(round > 360.0, "only {round:.0} degrees in 11 s");
}

#[test]
fn a_small_steer_stays_small_and_a_sprint_curves_gradually() {
    // A thumb 10 degrees off forward: the run bends 10 degrees, then very slowly.
    let a = 10f32.to_radians();
    let mut play = Play::new();
    play.hold(FORWARD, 2.0);
    let run = play.hold([a.sin(), a.cos()], 3.0);
    let bend = -turned(&run, |f| f.facing).to_degrees();
    assert!(bend > 8.0 && bend < 40.0, "10 degree steer bent the run {bend:.0} degrees in 3 s");

    // A quarter turn at a sprint takes the runner over a second, whatever the camera does.
    let mut play = Play::new();
    play.hold(FORWARD, 2.5);
    let run = play.hold(RIGHT, 3.0);
    let quarter = run.iter().position(|f| f.facing < -80f32.to_radians()).expect("no quarter turn") as f32 * DT;
    assert!(quarter > 0.9, "quarter turn in {quarter:.2} s");
    assert!(run.iter().all(|f| f.speed > 3.5), "the sprint braked to turn");
}

#[test]
fn wobbling_the_stick_does_not_turn_the_run() {
    let mut play = Play::new();
    play.hold(FORWARD, 2.0);
    let mut run = Vec::new();
    for i in 0..300 {
        let a = 0.09 * (i as f32 * 0.7).sin();
        run.push(play.step([a.sin(), a.cos()], LimbInput::default()));
    }
    let drift = turned(&run, |f| f.facing).to_degrees();
    assert!(drift.abs() < 3.0, "drifted {drift:.1} degrees");
}

#[test]
fn running_towards_the_camera_leaves_it_alone() {
    let mut play = Play::new();
    play.hold(FORWARD, 1.5);
    let run = play.hold(BACK, 3.0);
    assert!(turned(&run, |f| f.orbit).abs() < 1f32.to_radians(), "the camera moved");
    assert!(run.last().unwrap().off.abs() > 170f32.to_radians(), "the character should face the camera");
    // Turning away from the camera again must not swing it either.
    let on = play.hold(FORWARD, 4.0);
    assert!(on.iter().all(|f| f.orbit.abs() < 5f32.to_radians()));
    assert!(on.last().unwrap().off.abs() < 5f32.to_radians());
}

#[test]
fn moving_the_camera_by_hand_wins_for_a_while() {
    let mut play = Play::new();
    play.hold(RIGHT, 2.5);
    // Drag the view 60 degrees left while still running.
    for _ in 0..20 {
        play.orbit += 3f32.to_radians();
        play.chase.moved_by_hand(3f32.to_radians());
        play.step(RIGHT, LimbInput::default());
    }
    let put = play.orbit;
    let held = play.hold(RIGHT, HAND_HOLD - 0.1);
    assert!(wrap(held.last().unwrap().orbit - put).abs() < 1f32.to_radians(), "the camera left where it was put");
    let after = play.hold(RIGHT, 2.5);
    assert!(after.last().unwrap().off.abs() < 15f32.to_radians(), "the camera never came back behind");

    // Standing still, the player can look round for as long as they like.
    let mut play = Play::new();
    play.hold([0.0, 0.0], 0.5);
    play.orbit = 2.0;
    play.chase.moved_by_hand(2.0);
    let look = play.hold([0.0, 0.0], 6.0);
    assert!(look.iter().all(|f| (f.orbit - 2.0).abs() < 1e-3));
}

#[test]
fn turning_the_head_does_not_set_the_camera_chasing() {
    // Q/E pans the view off the orbit by the neck's own turn. The run follows the view and
    // straightens again; it must not go round and round.
    let mut play = Play::new();
    play.hold(FORWARD, 1.5);
    let mut frames = Vec::new();
    for i in 0..(6 * 60) {
        let turn = if i < 3 * 60 { 1.0 } else { 0.0 };
        frames.push(play.step(FORWARD, LimbInput { head_turn: turn, ..Default::default() }));
    }
    let out = turned(&frames[..3 * 60], |f| f.facing).to_degrees();
    let panned = frames[2 * 60].view.to_degrees();
    assert!(panned < -40.0, "the view should pan with the head, panned {panned:.0}");
    let back = turned(&frames, |f| f.facing).to_degrees();
    println!("head turned: run bent {out:.0} degrees, {back:.0} after");
    assert!(out < -40.0 && out > -90.0, "the run should turn with the view, turned {out:.0}");
    assert!(back.abs() < 20.0, "and come back, still {back:.0} off");
}

#[test]
fn a_trick_or_a_fall_holds_the_camera_still() {
    let turned_away = Motion { facing_yaw: 1.5, grounded: true, ..Default::default() };
    for m in [Motion { in_trick: true, ..turned_away }, Motion { fallen: true, ..turned_away }, Motion { grounded: false, ..turned_away }] {
        let mut chase = ChaseCamera::default();
        let mut orbit = 0.0;
        chase.steer(LEFT, 0.0, 0.0, turned_away, DT);
        for i in 0..120 {
            chase.steer(LEFT, orbit, orbit, m, DT);
            let next = chase.follow(orbit, m, DT);
            if i > 60 {
                assert!((next - orbit).abs() < 1e-4, "{m:?}: the camera moved");
            }
            orbit = next;
        }
    }
}
