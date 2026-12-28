//! The corkscrew and the butterfly twist take off the way a person does, and land from either side.

use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld};
use game_tricking::tricks::{RecognizedTrick, TrickDetector};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

fn run(forward: f32) -> LimbInput {
    LimbInput { move_dir: [0.0, forward], ..Default::default() }
}

/// Arms wrapped, looking to one side.
fn wrap(side: f32) -> LimbInput {
    LimbInput { arm_tuck: true, head_turn: side, ..Default::default() }
}

/// `left` is the leg that swings.
fn corkscrew(t: f32, left: bool) -> LimbInput {
    let kicked = if left { 0.62 } else { 0.587 };
    match t {
        t if t < 0.45 => run(1.0),
        t if t < kicked => LimbInput { kick_left: left, kick_right: !left, arm_raise: 1.0, ..run(1.0) },
        t if t < kicked + 0.1 => LimbInput { push_off: true, ..Default::default() },
        t if t < kicked + 0.93 => wrap(if left { 1.0 } else { -1.0 }),
        _ => LimbInput::default(),
    }
}

/// `side` is where the head turns: -1 left, 1 right.
fn butterfly(t: f32, side: f32, speed: f32) -> LimbInput {
    match t {
        t if t < 0.40 => run(speed),
        t if t < 0.54 => LimbInput { torso_pitch: 0.75, head_turn: side, push_off: true, ..run(speed) },
        t if t < 1.20 => wrap(side),
        _ => LimbInput::default(),
    }
}

/// Plays it with a nudge at the start (m/s). `watch` gets the time since toe-off, once it is known.
fn play(keys: &dyn Fn(f32) -> LimbInput, nudge: f32, watch: &mut dyn FnMut(Option<f32>, &ParkourWorld)) -> (Vec<RecognizedTrick>, f32) {
    let mut world = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let trunk = world.part_handle(BodyPart::Torso);
    let v = *world.rigid_body_set[trunk].linvel() + vector![0.6, 0.2, 1.0] * nudge;
    world.rigid_body_set[trunk].set_linvel(v, true);
    let mut detector = TrickDetector::new(80.0);
    let mut off = None;
    for f in 0..190 {
        let t = f as f32 * DT;
        let input = keys(t);
        let telem = world.step(DT, input);
        detector.update(DT, DT, &telem, &input);
        if world.push.launched && off.is_none() {
            off = Some(t);
        }
        watch(off.map(|o| t - o), &world);
    }
    let names = detector.completed_history.iter().map(|c| c.trick.clone()).collect();
    (names, world.compute_telemetry().torso_up_dot)
}

#[test]
fn both_twists_land_on_their_feet_from_either_side() {
    let cases: [(&str, Box<dyn Fn(f32) -> LimbInput>); 5] = [
        ("corkscrew, right leg", Box::new(|t| corkscrew(t, false))),
        ("corkscrew, left leg", Box::new(|t| corkscrew(t, true))),
        ("butterfly twist to the left", Box::new(|t| butterfly(t, -1.0, 1.0))),
        ("butterfly twist to the right", Box::new(|t| butterfly(t, 1.0, 1.0))),
        ("butterfly twist out of a jog", Box::new(|t| butterfly(t, -1.0, 0.4))),
    ];
    // (How a landing goes on after it depends on hairs. One of five may stumble.)
    for (name, keys) in &cases {
        let stands = [-0.006, -0.002, 0.0, 0.003, 0.006].map(|nudge| {
            let mut fell = false;
            let (_, up) = play(keys, nudge, &mut |_, w| fell |= w.fall.phase.is_down());
            !fell && up > 0.9
        });
        assert!(stands[2] && stands.iter().filter(|s| **s).count() >= 4, "{name}: stands after {stands:?}");
    }
}

/// People throw first and leave the floor after it. Arms and leg that only rise in the air have
/// nothing to push against.
#[test]
fn a_corkscrew_throws_arms_and_leg_before_its_foot_leaves_the_floor() {
    let (mut arms, mut leg) = (0.0f32, 0.0f32);
    let (names, _) = play(&|t| corkscrew(t, false), 0.0, &mut |since, w| {
        if since.is_none_or(|s| s <= 0.0) {
            let j = w.measure_joint_angles();
            arms = arms.max(0.5 * (j.l_shoulder[0] + j.r_shoulder[0]).to_degrees());
            leg = leg.max(j.r_hip[0].to_degrees());
        }
    });
    assert_eq!(names, [RecognizedTrick::Corkscrew]);
    assert!(arms > 80.0, "arms only {arms:.0} degrees up at toe-off");
    assert!(leg > 35.0, "the swinging leg only {leg:.0} degrees up at toe-off");
}

/// A butterfly twist starts from a level chest, not from a jump that tips over later.
#[test]
fn a_butterfly_twist_leaves_the_floor_with_a_level_chest() {
    for side in [-1.0, 1.0] {
        let mut tilt = None;
        play(&|t| butterfly(t, side, 1.0), 0.0, &mut |since, w| {
            if since == Some(0.0) {
                tilt = Some(w.compute_telemetry().torso_up_dot.clamp(-1.0, 1.0).acos().to_degrees());
            }
        });
        let tilt = tilt.expect("it jumps");
        assert!((60.0..110.0).contains(&tilt), "chest {tilt:.0} degrees from upright at toe-off");
    }
}
