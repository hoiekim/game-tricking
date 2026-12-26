//! What a player sees of the Cart-Full, the flips and the butterfly twist: feet that stand on the
//! floor, a cartwheel that shows, landings on the feet, and the right name.

use bevy::math::Vec3;
use game_tricking::{
    demo_scripts::DemoSequence,
    physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry},
    tricks::{RecognizedTrick, TrickDetector},
};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

fn run() -> LimbInput {
    LimbInput { move_dir: [0.0, 1.0], ..Default::default() }
}

/// Out of a run: these keys with the push, then these in the air until `open`.
fn running_trick(t: f32, throw: LimbInput, air: LimbInput, open: f32) -> LimbInput {
    match t {
        t if t < 0.40 => run(),
        t if t < 0.54 => LimbInput { move_dir: [0.0, 1.0], push_off: true, ..throw },
        t if t < open => LimbInput { arm_tuck: true, ..air },
        _ => LimbInput::default(),
    }
}

fn front_flip(t: f32) -> LimbInput {
    let bend = LimbInput { torso_pitch: 1.0, ..Default::default() };
    running_trick(t, bend, bend, 1.02)
}

fn side_flip(t: f32) -> LimbInput {
    let lean = LimbInput { torso_roll: 1.0, ..Default::default() };
    running_trick(t, lean, lean, 1.02)
}

fn butterfly_twist(t: f32) -> LimbInput {
    let head = LimbInput { head_turn: -1.0, ..Default::default() };
    running_trick(t, LimbInput { torso_pitch: 0.75, ..head }, head, 1.20)
}

fn back_flip(t: f32) -> LimbInput {
    let arch = LimbInput { torso_pitch: -1.0, ..Default::default() };
    match t {
        t if t < 0.14 => LimbInput { arm_raise: 1.0, push_off: true, ..arch },
        t if t < 0.84 => LimbInput { arm_tuck: true, ..arch },
        _ => LimbInput::default(),
    }
}

fn cart_full(t: f32) -> LimbInput {
    DemoSequence::CartFull.sample_input(t)
}

/// Plays a trick and shows every frame to `look`. Returns the tricks that the game named.
fn play(keys: fn(f32) -> LimbInput, mut look: impl FnMut(f32, &ParkourWorld, &PhysicsTelemetry)) -> Vec<RecognizedTrick> {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let mut d = TrickDetector::new(55.0);
    for i in 0..170 {
        let t = i as f32 * DT;
        let now = w.step(DT, keys(t));
        d.update(DT, DT, &now, &keys(t));
        look(t, &w, &now);
    }
    d.completed_history.iter().map(|c| c.trick.clone()).collect()
}

/// The visible trunk, from the hips to the neck.
fn visible_trunk(w: &ParkourWorld) -> Vec3 {
    let j = w.rendered_bones().joints();
    (j[3] - 0.5 * (j[13] + j[17])).normalize()
}

#[test]
fn feet_stand_on_the_floor_in_every_trick() {
    let tricks: [(&str, fn(f32) -> LimbInput, RecognizedTrick); 5] = [
        ("Cart-Full", cart_full, RecognizedTrick::CartFull),
        ("back flip", back_flip, RecognizedTrick::Backflip),
        ("front flip", front_flip, RecognizedTrick::Frontflip),
        ("side flip", side_flip, RecognizedTrick::Sideflip),
        ("butterfly twist", butterfly_twist, RecognizedTrick::ButterflyTwist),
    ];
    for (name, keys, trick) in tricks {
        let mut deepest = 0.0f32;
        let named = play(keys, |t, w, now| {
            assert!(!now.fall_phase.is_down(), "{name} falls at {t:.2} s");
            deepest = deepest.max(-w.rendered_bones().lowest_skin());
        });
        println!("[floor] {name}: {:.1} cm below the floor at most, named {named:?}", 100.0 * deepest);
        assert!(deepest < 0.065, "{name}: a foot is {:.1} cm below the floor", 100.0 * deepest);
        assert_eq!(named, [trick], "{name}");
    }
}

#[test]
fn the_cartwheel_shows() {
    let (mut worst, mut upside_down) = (0.0f32, false);
    play(cart_full, |t, w, _| {
        if !(0.56..0.95).contains(&t) {
            return;
        }
        let up = |p: BodyPart| w.rigid_body_set[w.part_handle(p)].position().rotation * Vector::y();
        let trunk = up(BodyPart::Pelvis) + up(BodyPart::Torso);
        worst = worst.max(visible_trunk(w).angle_between(Vec3::new(trunk.x, trunk.y, trunk.z)).to_degrees());
        upside_down |= visible_trunk(w).y < -0.6;
    });
    println!("[cartwheel] visible and simulated trunk at most {worst:.0} degrees apart");
    assert!(upside_down, "the cartwheel must be seen");
    assert!(worst < 25.0, "the visible trunk is {worst:.0} degrees off the simulated one");
}

/// The twist and the turn over have to be done when the feet come down, or the ground would have to
/// pull the body upright.
#[test]
fn a_cart_full_comes_round_to_its_feet() {
    let (mut flown, mut lean) = (0, None);
    play(cart_full, |t, w, now| {
        if t > 1.0 && !now.feet_grounded && !now.hands_grounded {
            flown += 1;
        } else if flown > 10 && lean.is_none() {
            lean = Some(visible_trunk(w).angle_between(Vec3::Y).to_degrees());
        }
    });
    let lean = lean.expect("it lands");
    println!("[landing] the Cart-Full touches down leaning {lean:.0} degrees");
    assert!(lean < 35.0, "touches down leaning {lean:.0} degrees");
}

#[test]
fn a_butterfly_twist_stays_level() {
    let mut lowest = 1.0f32;
    let mut near_level = 0;
    let named = play(butterfly_twist, |_, _, now| {
        if !now.feet_grounded {
            lowest = lowest.min(now.torso_up_dot);
            near_level += (now.torso_up_dot.abs() < std::f32::consts::FRAC_1_SQRT_2) as u32;
        }
    });
    println!("[level] head {:.0} degrees below level at most, {near_level} frames within 45", lowest.asin().to_degrees());
    assert_eq!(named, [RecognizedTrick::ButterflyTwist]);
    assert!(lowest > -std::f32::consts::FRAC_1_SQRT_2, "goes over head first: {lowest:.2}");
    assert!(near_level > 20, "only {near_level} frames near level");
}

#[test]
fn hand_plant_while_rolling_or_bending_moves_in_direction_without_foot_slide() {
    let cases: [(&str, LimbInput, [f32; 2]); 3] = [
        (
            "stand_roll_right_plant",
            LimbInput { arm_raise: -1.0, torso_roll: 1.0, ..Default::default() },
            [1.0, 0.0],
        ),
        (
            "stand_roll_left_plant",
            LimbInput { arm_raise: -1.0, torso_roll: -1.0, ..Default::default() },
            [-1.0, 0.0],
        ),
        (
            "stand_bend_fwd_plant",
            LimbInput { arm_raise: -1.0, torso_pitch: 1.0, ..Default::default() },
            [0.0, -1.0],
        ),
    ];

    for (name, inp, expected_dir) in cases {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        for _ in 0..10 {
            w.step(DT, LimbInput::default());
        }
        let start = w.compute_telemetry().pelvis_pos;
        let mut hands_touched = false;
        let mut max_foot_slide = 0.0f32;
        let mut anchored: [Option<[f32; 2]>; 2] = [None, None];
        let mut max_along = 0.0f32;

        for i in 0..60 {
            let t = i as f32 * DT;
            let now = w.step(DT, if t < 0.65 { inp } else { LimbInput::default() });
            if now.hands_grounded {
                hands_touched = true;
            }
            let disp = [now.pelvis_pos[0] - start[0], now.pelvis_pos[2] - start[2]];
            let along = disp[0] * expected_dir[0] + disp[1] * expected_dir[1];
            max_along = max_along.max(along);

            if !hands_touched && now.feet_grounded && now.torso_up_dot > 0.35 {
                let soles = [now.left_foot_pos, now.right_foot_pos];
                for s in 0..2 {
                    if soles[s][1] - now.ground_y <= 0.11 {
                        let p = [soles[s][0], soles[s][2]];
                        if let Some(a) = anchored[s] {
                            let d = ((p[0] - a[0]).powi(2) + (p[1] - a[1]).powi(2)).sqrt();
                            max_foot_slide = max_foot_slide.max(d);
                        } else {
                            anchored[s] = Some(p);
                        }
                    } else {
                        anchored[s] = None;
                    }
                }
            }
        }
        println!(
            "[plant] {name}: hands_touched={hands_touched}, travel_along={max_along:.2}m, max_planted_foot_slide={:.2}cm",
            max_foot_slide * 100.0
        );
        assert!(hands_touched, "{name}: hands must reach and plant on the ground");
        assert!(
            max_along > 0.35,
            "{name}: must move toward rolling/bending direction (only moved {max_along:.2}m)"
        );
        assert!(
            max_foot_slide < 0.18,
            "{name}: planted foot slid {:.1} cm during hand-plant entry",
            max_foot_slide * 100.0
        );
    }
}

/// Real parkour Wall-Kick Flip:
/// - Jump at the wall with hands clear (NO wall palm flip).
/// - Plant the kicking foot onto the vertical wall (`x = -10.2`) closer than either hand.
/// - Push off the wall with the foot and flip backward away from the wall (`pitch_back`),
///   landing cleanly on both feet and registering `WallKickFlip`.
#[test]
fn wall_kick_flip_uses_foot_not_hands_and_flips_backward() {
    use game_tricking::falling::FallPhase;
    use game_tricking::tricks::{RecognizedTrick, TrickDetector};
    use rapier3d::prelude::vector;

    let mut world = ParkourWorld::new_at(vector![-8.2, 0.94, 2.0]);
    let mut detector = TrickDetector::new(80.0);
    let wall_x = -10.2_f32;
    let mut kicked = false;
    let mut kick_t = -1.0_f32;
    let mut min_foot_gap = f32::INFINITY;
    let mut min_hand_gap = f32::INFINITY;
    let mut braced_going_up_frames = 0usize;
    let mut fell = false;

    for i in 0..190 {
        let t = i as f32 * DT;
        let pre = world.compute_telemetry();
        let input = if t < 0.28 {
            LimbInput { move_dir: [-1.0, 0.0], ..Default::default() }
        } else if t < 0.40 {
            LimbInput { move_dir: [-1.0, 0.0], push_off: true, ..Default::default() }
        } else if !kicked && !pre.feet_grounded && pre.wall_contact {
            kicked = true;
            kick_t = t;
            LimbInput { torso_pitch: -1.0, push_off: true, ..Default::default() }
        } else if kicked && !pre.feet_grounded && pre.pelvis_vel[1] > -2.0 {
            LimbInput { torso_pitch: -1.0, arm_tuck: true, ..Default::default() }
        } else {
            LimbInput::default()
        };
        let telem = world.step(DT, input);
        detector.update(DT, DT, &telem, &input);

        if telem.fall_phase == FallPhase::Bracing && telem.pelvis_vel[1] > 0.0 {
            braced_going_up_frames += 1;
        }
        if telem.fall_phase == FallPhase::Limp {
            fell = true;
        }
        // Track foot vs hand clearance to wall during the airborne approach & kick window
        if !telem.feet_grounded && t >= 0.45 && (kick_t < 0.0 || t <= kick_t + 0.18) {
            let f_gap = (telem.right_foot_pos[0] - wall_x).min(telem.left_foot_pos[0] - wall_x);
            let h_gap = (telem.right_hand_pos[0] - wall_x).min(telem.left_hand_pos[0] - wall_x);
            min_foot_gap = min_foot_gap.min(f_gap);
            min_hand_gap = min_hand_gap.min(h_gap);
        }
    }

    let tricks: Vec<_> = detector.completed_history.iter().map(|c| c.trick.clone()).collect();
    println!(
        "[wall-kick-flip] kick_t={kick_t:.2}s min_foot_gap={min_foot_gap:.2}m min_hand_gap={min_hand_gap:.2}m braced_up={braced_going_up_frames} fell={fell} tricks={tricks:?}"
    );
    assert!(kicked, "Must trigger airborne wall-kick");
    assert!(!fell, "Wall-kick flip must stick the landing without falling");
    assert_eq!(braced_going_up_frames, 0, "Must never enter Bracing while moving upward");
    assert!(
        min_foot_gap < 0.22,
        "Planting foot must reach the vertical wall (min_foot_gap={min_foot_gap:.2}m)"
    );
    assert!(
        min_foot_gap + 0.12 < min_hand_gap,
        "Wall-kick must use the foot, NOT hands (min_foot_gap={min_foot_gap:.2}m vs min_hand_gap={min_hand_gap:.2}m)"
    );
    assert!(
        tricks.contains(&RecognizedTrick::WallKickFlip),
        "Must recognize WallKickFlip (got {tricks:?})"
    );
}


