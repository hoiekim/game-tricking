//! Head and tuck together: in every trick both arms fold close to the body, with the hands together at the side of the
//! trunk that the head turns to.
use game_tricking::demo_scripts::DemoSequence;
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld};
use rapier3d::prelude::*;

/// Half the width, the height and the depth of the chest, and half the thickness of an arm (m).
const CHEST: [f32; 3] = [0.18, 0.21, 0.12];
const ARM: f32 = 0.05;

fn within(t: f32, from: f32, to: f32) -> bool {
    (from..to).contains(&t)
}

/// The keys at `t` (s) for a head that turns to `head` (-1 left, 1 right).
type Keys = fn(f32, f32) -> LimbInput;

/// A jump `t` seconds after the push was pressed, head and tuck held from and until then.
fn jump(t: f32, pace: f32, head: f32, turns: [f32; 2], tucks: [f32; 2]) -> LimbInput {
    LimbInput {
        move_dir: [0.0, if t < 0.14 { pace } else { 0.0 }],
        push_off: within(t, 0.0, 0.14),
        head_turn: if within(t, turns[0], turns[1]) { head } else { 0.0 },
        arm_tuck: within(t, tucks[0], tucks[1]),
        ..Default::default()
    }
}

const TRICKS: [(&str, Keys); 7] = [
    ("corkscrew", |t, head| {
        let t = t - 0.5;
        LimbInput {
            kick_right: head < 0.0 && within(t, 0.0, 0.16),
            kick_left: head > 0.0 && within(t, 0.0, 0.16),
            ..jump(t, 1.0, head, [0.2, 0.94], [0.2, 0.94])
        }
    }),
    ("butterfly twist", |t, head| {
        let t = t - 0.5;
        LimbInput { torso_pitch: if within(t, 0.0, 0.14) { 1.0 } else { 0.0 }, ..jump(t, 1.0, head, [0.0, 0.96], [0.14, 0.96]) }
    }),
    ("full twist out of a run", |t, head| {
        let keys = DemoSequence::CartFull.sample_input(t);
        LimbInput { head_turn: -keys.head_turn * head, torso_roll: -keys.torso_roll * head, ..keys }
    }),
    ("full twist from standing", |t, head| {
        let t = t - 0.5;
        LimbInput {
            torso_pitch: if within(t, 0.0, 0.615) { 1.0 } else { 0.0 },
            arm_raise: if within(t, 0.033, 0.865) { -1.0 } else { 0.0 },
            head_turn: if within(t, 0.69, 1.59) { head } else { 0.0 },
            push_off: within(t, 0.85, 0.90),
            arm_tuck: within(t, 0.85, 1.59),
            ..Default::default()
        }
    }),
    ("turn in a jump", |t, head| jump(t - 0.5, 0.0, head, [0.0, 1.0], [0.35, 1.0])),
    ("turn in a jump out of a run", |t, head| jump(t - 0.8, 0.6, head, [0.0, 1.0], [0.35, 1.0])),
    ("side flip", |t, head| {
        let t = t - 1.0;
        let roll = if within(t, 0.0, 0.5) { head } else { 0.0 };
        LimbInput { torso_roll: roll, ..jump(t, 1.0, head, [0.55, 0.78], [0.35, 0.78]) }
    }),
];

/// How far a point of an arm is from the chest, skin to skin (m).
fn gap(p: Vector<f32>) -> f32 {
    let out: [f32; 3] = std::array::from_fn(|i| (p[i].abs() - CHEST[i]).max(0.0));
    Vector::from(out).norm() - ARM
}

#[test]
fn head_and_tuck_gather_both_arms_at_that_side_of_the_trunk() {
    for (name, keys) in TRICKS {
        for head in [-1.0f32, 1.0] {
            let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
            let (mut n, mut since) = (0.0f32, 0);
            // Hand and elbow of the arm on that side, then of the other: how far to that side, and from the chest.
            let (mut aside, mut off, mut apart) = ([0.0f32; 4], [0.0f32; 4], 0.0f32);
            for f in 0..180 {
                let i = keys(f as f32 / 60.0, head);
                let now = w.step(1.0 / 60.0, i);
                let both = i.arm_tuck && i.head_turn != 0.0 && !now.feet_grounded && !now.hands_grounded;
                since = if both { since + 1 } else { 0 };
                // (The arms need a moment to get there.)
                if since <= 9 {
                    continue;
                }
                let chest = *w.rigid_body_set[w.part_handle(BodyPart::Torso)].position();
                let at = |arm, y: f32| chest.inverse_transform_point(&Point::from(w.distal_point(arm, vector![0.0, y, 0.0]))).coords;
                let (near, far) = if head < 0.0 {
                    (BodyPart::LeftForearm, BodyPart::RightForearm)
                } else {
                    (BodyPart::RightForearm, BodyPart::LeftForearm)
                };
                let p = [at(near, -0.17), at(near, 0.14), at(far, -0.17), at(far, 0.14)];
                n += 1.0;
                apart += (p[0] - p[2]).norm();
                for k in 0..4 {
                    aside[k] += p[k].x * head;
                    off[k] += gap(p[k]);
                }
            }
            let [aside, off] = [aside, off].map(|v| v.map(|x| x / n));
            let apart = apart / n;
            println!("{name}, head {head}: to that side {aside:.2?} m, off the chest {off:.3?} m, hands {apart:.2} m apart, {n} pictures");
            assert!(n >= 4.0, "{name}, head {head}: never in the air with both for long");
            assert!(aside[0] > 0.18 && aside[2] > 0.07, "{name}, head {head}: hands to that side {aside:.2?}");
            assert!(aside[1] < 0.27 && aside[3] > -0.24, "{name}, head {head}: elbows out {aside:.2?}");
            assert!(off.iter().all(|x| *x < 0.08), "{name}, head {head}: arms off the chest {off:.3?}");
            assert!(apart < 0.19, "{name}, head {head}: hands {apart:.2} m apart");
        }
    }
}
