//! The corkscrew takes off the way a person does, and lands from either side.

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
fn a_corkscrew_lands_on_its_feet_from_either_side() {
    let cases: [(&str, Box<dyn Fn(f32) -> LimbInput>); 2] = [
        ("right leg", Box::new(|t| corkscrew(t, false))),
        ("left leg", Box::new(|t| corkscrew(t, true))),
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

/// No higher than people jump into one, and the arms stay in front while the legs give way.
#[test]
fn a_corkscrew_stays_low_and_lands_with_its_arms_in_front() {
    let (mut high, mut down, mut back) = (0.0f32, None, 0.0f32);
    let mut frame = 0;
    play(&|t| corkscrew(t, false), 0.0, &mut |since, w| {
        frame += 1;
        let Some(since) = since else { return };
        let telem = w.compute_telemetry();
        high = high.max(telem.pelvis_pos[1]);
        if since > 0.3 && telem.feet_grounded && down.is_none() {
            down = Some(frame);
        }
        if down.is_some_and(|d| frame - d <= 24) {
            let j = w.measure_joint_angles();
            back = back.min(0.5 * (j.l_shoulder[0] + j.r_shoulder[0]).to_degrees());
        }
    });
    assert!(down.is_some(), "it lands");
    assert!((1.4..1.7).contains(&high), "hips {high:.2} m high");
    assert!(back > -30.0, "arms swing {back:.0} degrees behind the body after the landing");
}

/// It comes down folded over its feet, stays bent while the legs take the weight, and then stands up.
#[test]
fn a_corkscrew_lands_bent_over_and_then_stands_up() {
    for left in [false, true] {
        let mut leans = Vec::new();
        play(&|t| corkscrew(t, left), 0.0, &mut |since, w| {
            let contact = w.foot_floor_contacts();
            if !leans.is_empty() || (since.is_some_and(|s| s > 0.3) && (contact[0] || contact[1])) {
                leans.push(w.compute_telemetry().torso_up_dot.clamp(-1.0, 1.0).acos().to_degrees());
            }
        });
        let (down, after) = (leans[0], leans[12]);
        assert!(down > 35.0, "only {down:.0} degrees forward at touchdown");
        assert!(after > 25.0, "upright again after 0.2 s: {after:.0} degrees");
        assert!(leans[70] < 15.0, "still {:.0} degrees forward 1.2 s later", leans[70]);
    }
}
