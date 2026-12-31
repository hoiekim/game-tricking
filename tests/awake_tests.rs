//! Nobody is unconscious before they are down: a body that stumbles steps like a person, and one that falls
//! reaches for the floor. Once it is down it lies there.

use game_tricking::{
    falling::FallPhase,
    physics::{BodyPart, LimbInput, ParkourWorld},
};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;
const TRIES: usize = 24;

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
fn whoever_is_down_lies_still_until_the_get_up() {
    let mut restless = vec![];
    for (name, pitch, roll) in [("front", -1.5, 0.0), ("back", 1.5, 0.0), ("side", 0.0, 1.5), ("other side", 0.0, -1.5)] {
        for i in 0..TRIES {
            let mut w = dropped(i, 1.8, pitch, roll);
            lie(&mut w, 2.5);
            let before = BodyPart::ALL.map(|p| w.part_pose(p).translation);
            lie(&mut w, 1.0);
            let t = w.step(DT, LimbInput::default());
            assert!(t.fall_phase == FallPhase::Limp, "{name} {i}: nothing but a get up ends a fall");
            for (p, a) in BodyPart::ALL.into_iter().zip(before) {
                let b = w.part_pose(p).translation;
                let moved = (0..3).map(|k| (a[k] - b[k]).powi(2)).sum::<f32>().sqrt();
                if moved > 0.05 {
                    restless.push(format!("{name} {i}: {p:?} by {moved:.2} m"));
                }
            }
        }
    }
    println!("[awake] on the floor these still move: {restless:?}");
    assert!(restless.len() <= 3, "on the floor these still move: {restless:?}");
}

/// Shoved to a side, it used to march on in place of the shove: seven steps, 27 cm high, a third of the time with both
/// feet in the air, and down in the end every other time.
#[test]
fn a_stumble_takes_a_few_low_steps() {
    let (mut falls, mut steps, mut off, mut high) = (0, 0, 0.0, 0.0f32);
    for i in 0..TRIES {
        let mut w = standing();
        let speed = 2.6 + 1.6 * some(i, 0.618);
        let side = if i % 2 == 0 { 1.0 } else { -1.0 };
        let way = vector![side * speed, 0.0, speed * 0.6 * some(i, 0.414)];
        for p in BodyPart::ALL {
            let h = w.part_handle(p);
            // The higher a part is, the more of the shove it gets.
            let share = 0.3 + 0.7 * ((w.rigid_body_set[h].translation().y - w.fall.floor) / 0.95).min(1.5);
            let mass = w.rigid_body_set[h].mass();
            w.rigid_body_set[h].apply_impulse(way * share * mass, true);
        }
        w.react_to_knock(true);
        let mut taken = 0;
        for _ in 0..180 {
            let t = w.step(DT, LimbInput::default());
            falls += (t.fall_phase == FallPhase::Limp) as usize;
            if t.fall_phase != FallPhase::Recovering {
                break;
            }
            taken = t.balance_steps;
            let soles = [BodyPart::LeftShin, BodyPart::RightShin]
                .map(|p| w.distal_point(p, vector![0.0, -0.24, 0.0]).y - w.fall.floor);
            off += if soles[0].min(soles[1]) > 0.06 { DT } else { 0.0 };
            high = high.max(soles[0].max(soles[1]));
        }
        steps += taken;
    }
    let n = TRIES as f32;
    println!("[awake] shoved to a side: {falls} of {TRIES} fall, {:.1} steps, both feet off for {:.2} s, up to {high:.2} m", steps as f32 / n, off / n);
    assert!(falls <= 2, "{falls} of {TRIES} fall");
    assert!(steps as f32 / n < 4.0, "{:.1} steps on average", steps as f32 / n);
    assert!(off / n < 0.15, "both feet off the floor for {:.2} s on average", off / n);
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

/// Coming down crooked on one foot, but turning up over it. The landing is judged lost at touchdown, and the legs used
/// to give way although the body was upright by then.
#[test]
fn a_body_that_comes_upright_over_its_feet_fights_on() {
    let mut falls = 0;
    for i in 0..TRIES {
        let mut w = standing();
        let side = if i % 2 == 0 { 1.0 } else { -1.0 };
        w.launch_body(
            vector![0.0, 1.0, 0.0],
            Rotation::from_euler_angles(0.0, 0.0, side * (1.2 + 0.2 * some(i, 0.414))),
            vector![0.0, -1.0, 0.0],
            vector![0.0, 0.0, -side * (5.0 + 1.0 * some(i, 0.618))],
        );
        falls += (0..180).any(|_| w.step(DT, LimbInput::default()).fall_phase == FallPhase::Limp) as usize;
    }
    println!("[awake] turning up over its feet it ends on the floor in {falls} of {TRIES}");
    assert!(falls <= TRIES / 3, "it ends on the floor in {falls} of {TRIES}");
}

/// A back flip with the tuck held too long comes down seated. The hands go to the floor beside the body from there, and
/// don't swing out overhead or behind it.
#[test]
fn whoever_sits_down_keeps_the_hands_beside_the_body() {
    let (mut seated, mut up) = (0, 0);
    for i in 0..TRIES {
        let mut w = standing();
        let (mut since, mut highest) = (0.0, f32::MIN);
        let held = 1.25 + 0.6 * some(i, 0.618);
        for f in 0..150 {
            let t = f as f32 * DT;
            let back = if t < held { -1.0 } else { 0.0 };
            let push = t < 0.14;
            let keys = LimbInput {
                push_off: push,
                torso_pitch: back,
                arm_raise: if push { 1.0 } else { 0.0 },
                arm_tuck: !push && t < held,
                ..Default::default()
            };
            w.step(DT, keys);
            if w.fall.sits_down && since < 0.3 {
                seated += (since == 0.0) as usize;
                since += DT;
                let shoulders = w.part_pose(BodyPart::Torso).translation[1] + 0.2;
                for arm in [BodyPart::LeftForearm, BodyPart::RightForearm] {
                    let hand = w.distal_point(arm, vector![0.0, -0.17, 0.0]).y;
                    highest = highest.max(hand - shoulders);
                }
            }
        }
        up += (highest > 0.10) as usize;
    }
    println!("[awake] {seated} of {TRIES} sit down, {up} of them with a hand over the shoulders");
    // (Builds differ a little in how a single try comes down.)
    assert!(up <= seated / 4, "{up} of {seated} have a hand over the shoulders");
    assert!(seated >= TRIES / 3, "only {seated} of {TRIES} sit down");
}
