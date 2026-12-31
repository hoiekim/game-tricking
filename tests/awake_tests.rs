//! Nobody is ever knocked out: a body that falls reaches for the floor and then holds itself (`src/awake.rs`).

use game_tricking::{
    falling::FallPhase,
    physics::{BodyPart, LimbInput, ParkourWorld},
    tricks::TrickDetector,
};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;
const TRIES: usize = 24;
const HEAD: usize = 4;

/// A number between -0.5 and 0.5 that differs from try to try.
fn some(i: usize, k: f32) -> f32 {
    (i as f32 * k).fract() - 0.5
}

fn standing() -> ParkourWorld {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    for _ in 0..15 {
        w.step(DT, LimbInput::default());
    }
    w
}

/// Dropped with this pitch and roll, a little different each time.
fn dropped(i: usize, height: f32, pitch: f32, roll: f32) -> ParkourWorld {
    let mut w = standing();
    w.launch_body(
        vector![0.0, height + 0.4 * some(i, 0.618), 0.0],
        Rotation::from_euler_angles(pitch + 0.5 * some(i, 0.414), 0.0, roll + 0.3 * some(i, 0.732)),
        vector![0.0, 0.0, -1.5 * (some(i, 0.271) + 0.5)],
        Vector::zeros(),
    );
    w
}

/// Goes on without keys until this long after the body came down.
fn lie(w: &mut ParkourWorld, seconds: f32) {
    let mut down = 0.0;
    for _ in 0..600 {
        if w.step(DT, LimbInput::default()).fall_phase == FallPhase::Limp {
            down += DT;
        }
        if down >= seconds {
            return;
        }
    }
    panic!("it never came down");
}

#[test]
fn whoever_is_down_keeps_the_head_off_the_floor_and_stays_down() {
    for (name, pitch, roll) in [("front", -1.5, 0.0), ("back", 1.5, 0.0), ("side", 0.0, 1.5), ("other side", 0.0, -1.5)] {
        let mut on_the_floor = 0;
        for i in 0..TRIES {
            let mut w = dropped(i, 1.8, pitch, roll);
            lie(&mut w, 2.0);
            // (The skin of the head, and the hips: propped up it still lies or sits.)
            on_the_floor += (w.rendered_bones().skin_heights()[HEAD] < 0.03) as usize;
            let t = w.step(DT, LimbInput::default());
            assert!(t.fall_phase == FallPhase::Limp, "{name} {i}: nothing but a get up ends a fall");
            assert!(t.pelvis_pos[1] < 0.35, "{name} {i}: the hips stay down, not at {:.2} m", t.pelvis_pos[1]);
        }
        println!("[awake] on the {name}: head on the floor in {on_the_floor} of {TRIES}");
        assert!(on_the_floor <= 1, "on the {name} the head lies on the floor in {on_the_floor} of {TRIES}");
    }
}

/// The arms used to hang where they were in every fall with the head ahead.
#[test]
fn hands_arrive_before_the_head_when_it_comes_first() {
    let mut late = vec![];
    for i in 0..TRIES {
        let mut w = dropped(i, 2.6, -2.5, 0.0);
        while !BodyPart::ALL.iter().any(|&p| w.part_pose(p).translation[1] < 0.20) {
            w.step(DT, LimbInput::default());
        }
        let hand = [BodyPart::LeftForearm, BodyPart::RightForearm]
            .map(|p| w.distal_point(p, vector![0.0, -0.17, 0.0]).y)
            .into_iter()
            .fold(f32::MAX, f32::min);
        let head = w.part_pose(BodyPart::Head).translation[1] - 0.11;
        if hand > head {
            late.push(i);
        }
    }
    println!("[awake] the head comes before the hands in {late:?} of {TRIES}");
    assert!(late.len() <= 3, "the head comes before the hands in {late:?} of {TRIES}");
}

/// An arm that swung past straight up used to jump to behind the back.
#[test]
fn an_arm_that_swings_past_straight_up_stops_there() {
    for i in 0..TRIES {
        let mut w = dropped(i, 3.0, -2.9, 0.0);
        let mut before = w.measure_joint_angles();
        while w.step(DT, LimbInput::default()).fall_phase != FallPhase::Limp {
            let now = w.measure_joint_angles();
            for (a, b) in [(before.l_shoulder[0], now.l_shoulder[0]), (before.r_shoulder[0], now.r_shoulder[0])] {
                assert!(!(a > 2.0 && b < 0.0), "{i}: from {:.0} to {:.0} degrees in one frame", a.to_degrees(), b.to_degrees());
            }
            before = now;
        }
    }
}

/// Hoie's second recording of Dec 30: down out of a cartwheel from standing, the body came upright over its
/// feet and the legs gave way all the same, because the landing had been judged lost on the way.
#[test]
fn a_body_that_comes_upright_over_its_feet_fights_on() {
    // Seconds as the player counts them. (A trick plays in slow motion.)
    let keys = |jitter: &dyn Fn(usize) -> f32, t: f32| {
        let held = |n: usize, from: f32, to: f32| (from + jitter(2 * n)..to + jitter(2 * n + 1)).contains(&t);
        LimbInput {
            torso_pitch: if held(0, 0.0, 0.10) || held(1, 0.13, 2.07) { 1.0 } else { 0.0 },
            arm_raise: if held(2, 0.13, 0.60) || held(3, 0.63, 2.03) { -1.0 } else { 0.0 },
            head_turn: if held(4, 2.90, 3.50) { -1.0 } else { 0.0 },
            push_off: held(5, 3.43, 3.50),
            ..Default::default()
        }
    };
    let mut falls = 0;
    for i in 0..TRIES {
        let jitter = |n: usize| 0.1 * some(i * 12 + n, 0.618);
        let mut w = standing();
        w.experience = 100.0;
        let mut tricks = TrickDetector::new(w.experience);
        let mut fell = false;
        for f in 0..220 {
            let (held, frame) = (keys(&jitter, f as f32 / 30.0), 1.0 / 30.0);
            let dt = frame * tricks.time_scale;
            let t = w.step(dt, held);
            tricks.update(frame, dt, &t, &held);
            fell |= t.fall_phase == FallPhase::Limp;
        }
        falls += fell as usize;
    }
    println!("[awake] the cartwheel of the second recording ends on the floor in {falls} of {TRIES}");
    assert!(falls <= TRIES / 2, "it ends on the floor in {falls} of {TRIES}, most of them used to");
}
