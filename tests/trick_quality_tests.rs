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
    for i in 0..210 {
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
/// pull the body upright. The chest comes down bent forward over them, as it does in people (a recorded one
/// has it lower than the hips), and never leans back.
#[test]
fn a_cart_full_comes_round_to_its_feet() {
    let (mut flown, mut lean, mut ahead) = (0, None, 0.0);
    play(cart_full, |t, w, now| {
        if t > 1.0 && !now.feet_grounded && !now.hands_grounded {
            flown += 1;
        } else if flown > 10 && lean.is_none() {
            lean = Some(visible_trunk(w).angle_between(Vec3::Y).to_degrees());
            ahead = visible_trunk(w).dot(Vec3::new(-w.facing_yaw.sin(), 0.0, -w.facing_yaw.cos()));
        }
    });
    let lean = lean.expect("it lands");
    println!("[landing] the Cart-Full touches down leaning {lean:.0} degrees");
    assert!((15.0..50.0).contains(&lean) && ahead > 0.0, "touches down leaning {lean:.0} degrees, {ahead:.2} forward");
}

/// The jump is no higher than a person's, so there is little time to spare. It still has to come round on slow
/// and fast screens, and with the slow motion that more or less experience brings.
#[test]
fn a_cart_full_lands_at_any_frame_rate() {
    for experience in [0.0, 55.0, 100.0] {
        for rate in [24.0, 30.0, 45.0, 60.0, 75.0, 120.0, 144.0f32] {
            let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
            let mut d = TrickDetector::new(experience);
            let mut t = 0.0f32;
            let mut quiet = true;
            while t < 4.8 {
                let dt = d.time_scale / rate;
                let now = w.step(dt, cart_full(t));
                d.update(1.0 / rate, dt, &now, &cart_full(t));
                assert!(!now.fall_phase.is_down(), "falls at {t:.2} s, {rate} fps, experience {experience}");
                quiet &= d.completed_history.is_empty() || now.fall_phase == game_tricking::falling::FallPhase::None;
                t += dt;
            }
            let named = d.completed_history.iter().any(|c| c.trick == RecognizedTrick::CartFull && c.clean_landing);
            assert!(named, "{rate} fps, experience {experience}");
            assert!(quiet, "has to catch itself again after it stood, {rate} fps, experience {experience}");
        }
    }
}

/// A last hand that comes up for a moment and down again must not cost the jump its height: with the keys a little
/// earlier or later, the Cart-Full jumps as high every time.
#[test]
fn a_cart_full_jumps_as_high_every_time() {
    let highest = |shift: f32| {
        let mut w = ParkourWorld::new_at(vector![0.0, 0.94, 0.0]);
        let (mut top, mut t) = (0.0f32, 0.0f32);
        while t < 1.95 {
            w.step(DT, cart_full((t + shift).max(0.0)));
            top = top.max(w.compute_com_state().0.y);
            t += DT;
        }
        top
    };
    let tops: Vec<f32> = (-12..=12).map(|i| highest(0.004 * i as f32)).collect();
    let (low, high) = tops.iter().fold((9.0f32, 0.0f32), |(a, b), &h| (a.min(h), b.max(h)));
    println!("[Cart-Full] the middle of the body rises to {low:.2} to {high:.2} m");
    assert!(low > 1.55 && high < 1.72, "the jumps differ too much: {tops:?}");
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

/// During Cart-Full's cartwheel hand-plant, forward pelvis speed must stay synced with wheel
/// rotation (`v ≈ ω * L`) so planted hands stay anchored on the ground without sliding backward.
#[test]
fn cartwheel_hands_stay_planted_without_sliding() {
    let mut anchored: [Option<[f32; 2]>; 2] = [None, None];
    let mut max_hand_slide = 0.0f32;
    let mut hand_frames = 0usize;

    let mut min_hy = f32::MAX;
    let named = play(cart_full, |t, _w, now| {
        if !(0.42..=0.95).contains(&t) {
            return;
        }
        let hands = [now.left_hand_pos, now.right_hand_pos];
        for h in 0..2 {
            let hy = hands[h][1] - now.ground_y;
            min_hy = min_hy.min(hy);
            if now.hands_grounded && hy <= 0.16 {
                hand_frames += 1;
                let p = [hands[h][0], hands[h][2]];
                if let Some(a) = anchored[h] {
                    let d = ((p[0] - a[0]).powi(2) + (p[1] - a[1]).powi(2)).sqrt();
                    max_hand_slide = max_hand_slide.max(d);
                } else {
                    anchored[h] = Some(p);
                }
            } else {
                anchored[h] = None;
            }
        }
    });
    println!(
        "[cartwheel-hands] hand_frames={hand_frames}, min_hand_y={:.2}m, max_hand_slide={:.1} cm, named={named:?}",
        min_hy,
        max_hand_slide * 100.0
    );
    assert!(hand_frames >= 3 && min_hy <= 0.10, "Cartwheel must plant hands on the ground");
    assert!(
        max_hand_slide < 0.16,
        "Cartwheel hands slid {:.1} cm on the ground (expected < 16 cm)",
        max_hand_slide * 100.0
    );
    assert_eq!(named, [RecognizedTrick::CartFull]);
}

/// During any jump push arm-raise, elbows must stay in front of the shoulders or slightly outside
/// the torso (never pinched together in the center of the body).
#[test]
fn push_arm_raise_keeps_elbows_outside_shoulders() {
    let cases: [(&str, fn(f32) -> LimbInput, f32, f32); 3] = [
        ("standing jump", |t| {
            if t < 0.16 {
                LimbInput { push_off: true, ..Default::default() }
            } else {
                LimbInput::default()
            }
        }, 0.16, 0.72),
        ("running jump", |t| {
            if t < 0.38 {
                run()
            } else if t < 0.54 {
                LimbInput { move_dir: [0.0, 1.0], push_off: true, ..Default::default() }
            } else {
                run()
            }
        }, 0.45, 0.90),
        ("arms-up backflip push", |t| {
            if t < 0.65 {
                LimbInput { arm_raise: 1.0, torso_pitch: -1.0, push_off: t < 0.16, ..Default::default() }
            } else {
                LimbInput::default()
            }
        }, 0.10, 0.70),
    ];

    for (name, keys, t_from, t_to) in cases {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut worst_l_x = f32::NEG_INFINITY; // left elbow local X (should stay <= -0.17)
        let mut worst_r_x = f32::INFINITY; // right elbow local X (should stay >= +0.17)
        let mut min_elbow_gap = f32::INFINITY;
        let mut samples = 0usize;

        for i in 0..80 {
            let t = i as f32 * DT;
            let _now = w.step(DT, keys(t));
            if !(t_from..=t_to).contains(&t) {
                continue;
            }
            let t_iso = *w.rigid_body_set[w.part_handle(BodyPart::Torso)].position();
            let l_uarm = *w.rigid_body_set[w.part_handle(BodyPart::LeftUpperArm)].position();
            let r_uarm = *w.rigid_body_set[w.part_handle(BodyPart::RightUpperArm)].position();
            let l_el_w = l_uarm.transform_point(&point![0.0, -0.14, 0.0]);
            let r_el_w = r_uarm.transform_point(&point![0.0, -0.14, 0.0]);
            let l_el_local = t_iso.inverse_transform_point(&l_el_w);
            let r_el_local = t_iso.inverse_transform_point(&r_el_w);
            // Inspect frames where arms are actually swinging forward/overhead (elbow above mid-torso or in front)
            if l_el_local.z > -0.10 && r_el_local.z > -0.10 && l_el_local.y < 0.05 && r_el_local.y < 0.05 {
                continue;
            }
            samples += 1;
            worst_l_x = worst_l_x.max(l_el_local.x);
            worst_r_x = worst_r_x.min(r_el_local.x);
            min_elbow_gap = min_elbow_gap.min(r_el_local.x - l_el_local.x);
        }
        println!(
            "[push-elbows] {name}: samples={samples}, worst_l_x={worst_l_x:+.3}m, worst_r_x={worst_r_x:+.3}m, min_gap={min_elbow_gap:.3}m"
        );
        assert!(samples >= 3, "{name}: expected upward arm raise samples");
        assert!(
            worst_l_x <= -0.18 && worst_r_x >= 0.18 && min_elbow_gap >= 0.38,
            "{name}: elbows pinched inward toward center (l_x={worst_l_x:+.3}m, r_x={worst_r_x:+.3}m, gap={min_elbow_gap:.3}m)"
        );
    }
}

/// Rolling (J/L) or bending (I) while planting (O) — from standing or a run — must perform a clean
/// Cartwheel with palms facing the ground and stationary hands until takeoff.
#[test]
fn rolling_or_bending_while_planting_performs_clean_cartwheel_with_grounded_palms() {
    type Case = (&'static str, Box<dyn Fn(f32) -> LimbInput>);
    let cases: Vec<Case> = vec![
        (
            "stand_roll_right_plant",
            Box::new(|t| {
                if t < 0.80 {
                    LimbInput { torso_roll: 1.0, arm_raise: -1.0, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
        (
            "stand_roll_left_plant",
            Box::new(|t| {
                if t < 0.80 {
                    LimbInput { torso_roll: -1.0, arm_raise: -1.0, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
        (
            "stand_bend_fwd_plant",
            Box::new(|t| {
                if t < 0.85 {
                    LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
        (
            "run_roll_left_plant",
            Box::new(|t| {
                if t < 0.40 {
                    run()
                } else if t < 1.05 {
                    LimbInput { move_dir: [0.0, 1.0], torso_roll: -1.0, arm_raise: -1.0, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
        (
            "run_bend_fwd_plant",
            Box::new(|t| {
                if t < 0.40 {
                    run()
                } else if t < 1.05 {
                    LimbInput { move_dir: [0.0, 1.0], torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
    ];

    for (name, input_fn) in cases {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut d = TrickDetector::new(55.0);
        let mut vis_anchor: [Option<Vec3>; 2] = [None; 2];
        let mut phys_anchor: [Option<[f32; 2]>; 2] = [None; 2];
        let mut max_vis_slide = 0.0_f32;
        let mut max_phys_slide = 0.0_f32;
        let mut min_palm_down = 1.0_f32;
        let mut planted_samples = 0usize;
        let mut deepest = 0.0_f32;
        let mut fell = false;

        for i in 0..170 {
            let t = i as f32 * DT;
            let inp = input_fn(t);
            let now = w.step(DT, inp);
            d.update(DT, DT, &now, &inp);
            fell |= now.fall_phase.is_down();

            let pose = w.rendered_bones();
            deepest = deepest.max(-pose.lowest_skin());
            let joints = pose.joints();
            let phys_hands = [now.left_hand_pos, now.right_hand_pos];

            for (k, hand_bone) in [8usize, 12usize].into_iter().enumerate() {
                let p = joints[hand_bone];
                let palm_local = if k == 0 { Vec3::X } else { Vec3::NEG_X };
                let palm_world = pose.rot[hand_bone] * palm_local;
                if p.y < 0.095 {
                    planted_samples += 1;
                    min_palm_down = min_palm_down.min(palm_world.dot(Vec3::NEG_Y));
                    // Coming down and lifting off it still moves, on the floor it stands.
                    if p.y > 0.06 {
                        vis_anchor[k] = None;
                    } else if let Some(a) = vis_anchor[k] {
                        max_vis_slide = max_vis_slide.max((p.x - a.x).hypot(p.z - a.z));
                    } else {
                        vis_anchor[k] = Some(p);
                    }
                } else {
                    vis_anchor[k] = None;
                }

                let ph = phys_hands[k];
                if ph[1] - now.ground_y < 0.095 {
                    if let Some(a) = phys_anchor[k] {
                        max_phys_slide = max_phys_slide.max((ph[0] - a[0]).hypot(ph[2] - a[1]));
                    } else {
                        phys_anchor[k] = Some([ph[0], ph[2]]);
                    }
                } else {
                    phys_anchor[k] = None;
                }
            }
        }

        let end_up = w.compute_telemetry().torso_up_dot;
        let tricks: Vec<_> = d.completed_history.iter().map(|c| c.trick.clone()).collect();
        println!(
            "[cartwheel-plant] {name}: samples={planted_samples}, palm_down={min_palm_down:+.2}, vis_slide={:.1}cm, phys_slide={:.1}cm, deep={:.1}cm, end_up={end_up:+.2}, tricks={tricks:?}",
            max_vis_slide * 100.0,
            max_phys_slide * 100.0,
            deepest * 100.0,
        );
        assert!(!fell && end_up > 0.85, "{name}: must finish upright without falling (fell={fell}, end_up={end_up:.2})");
        assert!(
            tricks.contains(&RecognizedTrick::Cartwheel),
            "{name}: must perform a recognized Cartwheel (got {tricks:?})"
        );
        assert!(planted_samples >= 4, "{name}: hands must visibly plant on the ground");
        assert!(
            min_palm_down >= 0.90,
            "{name}: planted palm must face the ground (min palm·(-Y) = {min_palm_down:+.2})"
        );
        assert!(
            max_vis_slide < 0.045,
            "{name}: rendered planted hands slid {:.1} cm (expected < 4.5 cm)",
            max_vis_slide * 100.0
        );
        assert!(
            max_phys_slide < 0.16,
            "{name}: physics planted hands slid {:.1} cm (expected < 16 cm)",
            max_phys_slide * 100.0
        );
        assert!(
            deepest < 0.065,
            "{name}: skin sank {:.1} cm below the floor",
            deepest * 100.0
        );
    }
}

/// Bending cartwheels (`I + O`) and Cart-Full from bending must place hands straight front-and-back
/// along the center travel line (left hand close in front in the center, right hand ~1 foot straight
/// forward from it) with flat downward, non-sliding palms.
#[test]
fn bending_cartwheel_places_hands_front_and_back_with_flat_stationary_palms() {
    // 1. Standing & running forward-bend cartwheels: left hand plants first close to center,
    //    right hand plants ~1 foot straight forward along -Z (inline front-and-back, <= 22 deg from travel).
    let bend_cases: [(&str, Box<dyn Fn(f32) -> LimbInput>); 2] = [
        (
            "stand_bend_fwd",
            Box::new(|t| {
                if t < 0.85 {
                    LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
        (
            "run_bend_fwd",
            Box::new(|t| {
                if t < 0.40 {
                    run()
                } else if t < 1.05 {
                    LimbInput { move_dir: [0.0, 1.0], torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
    ];
    for (name, input_fn) in bend_cases {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut first_plant: [Option<(f32, Vec3)>; 2] = [None; 2];
        for i in 0..130 {
            let t = i as f32 * DT;
            w.step(DT, input_fn(t));
            let joints = w.rendered_bones().joints();
            for (k, hand_bone) in [8usize, 12usize].into_iter().enumerate() {
                if first_plant[k].is_none() && joints[hand_bone].y < 0.095 {
                    first_plant[k] = Some((t, joints[hand_bone]));
                }
            }
        }
        let (tl, l) = first_plant[0].unwrap_or_else(|| panic!("{name}: left hand must plant"));
        let (tr, r) = first_plant[1].unwrap_or_else(|| panic!("{name}: right hand must plant"));
        let dx = (r.x - l.x).abs();
        let fwd_sep = l.z - r.z; // travel is along -Z, so right hand is further negative in Z
        let hand_line = Vec3::new(r.x - l.x, 0.0, r.z - l.z).normalize();
        let angle_deg = hand_line.dot(Vec3::NEG_Z).abs().clamp(0.0, 1.0).acos().to_degrees();
        println!(
            "[bend-inline] {name}: tL={tl:.2}s L=({:+.2},{:+.2}), tR={tr:.2}s R=({:+.2},{:+.2}) | dx={dx:.2}m fwd={fwd_sep:.2}m ang={angle_deg:.1} deg",
            l.x, l.z, r.x, r.z
        );
        assert!(tl <= tr + 0.02, "{name}: left hand must plant first before right hand (tL={tl:.2}, tR={tr:.2})");
        assert!(l.x.abs() < 0.22, "{name}: left hand should plant close to center line (L.x={:+.2}m)", l.x);
        // In a run the body turns on the way down, so the hands land as in a sideways one.
        let (nearest, apart, off_line) = if name == "run_bend_fwd" { (0.28, 0.28, 38.0) } else { (0.36, 0.14, 22.0) };
        assert!(
            (nearest..=0.55).contains(&fwd_sep),
            "{name}: right hand should plant clearly further forward of left hand (fwd={fwd_sep:.2}m)"
        );
        assert!(
            dx < apart && angle_deg <= off_line,
            "{name}: hands must be inline front-and-back, not side-by-side (dx={dx:.2}m, angle={angle_deg:.1} deg)"
        );
    }

    // 2. Sequential Cart-Full from forward bending (W -> I+O -> 2+Space -> Q+Shift):
    //    lead left hand plants close to center and the right hand not behind it, as sideways,
    //    both with flat downward palms and zero slide.
    {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut d = TrickDetector::new(80.0);
        let mut vis_anchor: [Option<Vec3>; 2] = [None; 2];
        let mut on_floor = [0; 2];
        let mut max_vis_slide = 0.0_f32;
        let mut min_palm_down = 1.0_f32;
        let mut lead_plant: Option<Vec3> = None;
        let mut trail_plant: Option<Vec3> = None;

        for i in 0..210 {
            let t = i as f32 * DT;
            let inp = if t < 0.57 {
                run()
            } else if t < 0.93 {
                LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() }
            } else if t < 1.15 {
                LimbInput { kick_right: true, push_off: true, ..Default::default() }
            } else if t < 1.95 {
                LimbInput { head_turn: -1.0, arm_tuck: true, ..Default::default() }
            } else {
                LimbInput::default()
            };
            let now = w.step(DT, inp);
            d.update(DT, DT, &now, &inp);
            let pose = w.rendered_bones();
            let joints = pose.joints();
            for (k, hand_bone) in [8usize, 12usize].into_iter().enumerate() {
                let p = joints[hand_bone];
                if p.y < 0.095 {
                    let palm_local = if k == 0 { Vec3::X } else { Vec3::NEG_X };
                    let palm_world = pose.rot[hand_bone] * palm_local;
                    min_palm_down = min_palm_down.min(palm_world.dot(Vec3::NEG_Y));
                    if lead_plant.is_none() && k == 0 {
                        lead_plant = Some(p);
                    }
                    if trail_plant.is_none() && k == 1 {
                        trail_plant = Some(p);
                    }
                    // It stands once it has been down for three pictures, and rolls off over the fingers.
                    on_floor[k] += 1;
                    if on_floor[k] < 4 {
                        continue;
                    }
                    if let Some(a) = vis_anchor[k] {
                        max_vis_slide = max_vis_slide.max((p.x - a.x).hypot(p.z - a.z));
                    } else {
                        vis_anchor[k] = Some(p);
                    }
                } else {
                    (vis_anchor[k], on_floor[k]) = (None, 0);
                }
            }
        }

        let tricks: Vec<_> = d.completed_history.iter().map(|c| c.trick.clone()).collect();
        let end_up = w.compute_telemetry().torso_up_dot;
        let lp = lead_plant.expect("lead left hand must plant in Cart-Full from bending");
        let rp = trail_plant.expect("trailing right hand must plant in Cart-Full from bending");
        let fwd_sep = lp.z - rp.z;
        let dx = (rp.x - lp.x).abs();
        println!(
            "[bend-cartfull] tricks={tricks:?}, end_up={end_up:+.2}, palm_down={min_palm_down:+.2}, vis_slide={:.1}cm, lead_L=({:+.2},{:+.2}), trail_R=({:+.2},{:+.2}), fwd={fwd_sep:.2}m, dx={dx:.2}m",
            max_vis_slide * 100.0, lp.x, lp.z, rp.x, rp.z
        );
        assert!(tricks.contains(&RecognizedTrick::CartFull), "must recognize CartFull (got {tricks:?})");
        assert!(end_up > 0.85, "must stick upright landing (end_up={end_up:.2})");
        assert!(min_palm_down >= 0.90, "planted palm must face the ground ({min_palm_down:+.2})");
        assert!(max_vis_slide < 0.07, "planted hand must not slide ({:.1} cm)", max_vis_slide * 100.0);
        assert!(lp.x.abs() < 0.16, "lead left hand must plant near the center line (L.x={:+.2}m)", lp.x);
        assert!(
            (0.0..=0.55).contains(&fwd_sep) && dx < 0.42,
            "trailing right hand must not plant behind the left one (fwd={fwd_sep:.2}m, dx={dx:.2}m)"
        );
    }
}

#[test]
fn safety_roll_requires_bend_and_tuck_is_physics_aware_and_plants_hands() {
    use game_tricking::falling::FallPhase;

    // 1. Holding ONLY Bend (I) without Tuck (Shift) keeps legs straight -> save roll MUST FAIL!
    {
        let mut world = ParkourWorld::new_at(vector![0.0, 0.94, 4.5]);
        let mut detector = TrickDetector::new(55.0);
        let mut rolled = false;
        for i in 0..180 {
            let t = i as f32 * DT;
            let pre = world.compute_telemetry();
            let input = if t < 0.35 {
                run()
            } else if t < 0.48 {
                LimbInput { move_dir: [0.0, 1.0], push_off: true, ..Default::default() }
            } else if !pre.feet_grounded && pre.pelvis_vel[1] < -0.5 {
                // Bend ONLY (no arm_tuck!)
                LimbInput { move_dir: [0.0, 1.0], torso_pitch: 0.9, ..Default::default() }
            } else {
                run()
            };
            let telem = world.step(DT, input);
            detector.update(DT, DT, &telem, &input);
            if telem.just_rolled || world.safety_roll.is_active() {
                rolled = true;
            }
        }
        let tricks: Vec<_> = detector.completed_history.iter().map(|c| c.trick.clone()).collect();
        assert!(!rolled, "Holding Bend alone without Tuck must NOT execute a safety roll");
        assert!(
            !tricks.contains(&RecognizedTrick::ParkourRoll),
            "Bend alone without Tuck must NOT award ParkourRoll (got {tricks:?})"
        );
    }

    // 2. Falling BACKWARD (under-rotated backflip) while holding Bend + Tuck MUST NOT trigger a
    //    save roll and MUST NOT magically pull the character forward!
    {
        let mut world = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        for _ in 0..10 {
            world.step(DT, LimbInput::default());
        }
        world.launch_body(
            vector![0.0, 1.9, 0.0],
            Rotation::from_euler_angles(0.5, 0.0, 0.0),
            vector![0.0, 2.6, 0.8], // moving backward (+Z while facing -Z)
            // Pitching backward, too slowly to come round. (With 5 rad/s it lands 15 degrees off upright.)
            vector![3.0, 0.0, 0.0],
        );
        let mut rolled = false;
        let mut fell = false;
        let mut touched_ground = false;
        let mut max_air_fwd_com = f32::NEG_INFINITY;
        for _ in 0..160 {
            let input = LimbInput {
                move_dir: [0.0, 1.0],
                torso_pitch: 1.0,
                arm_tuck: true,
                ..Default::default()
            };
            let telem = world.step(DT, input);
            if telem.just_rolled || world.safety_roll.is_active() {
                rolled = true;
            }
            if telem.fall_phase == FallPhase::Limp {
                fell = true;
            }
            if telem.feet_grounded || telem.hands_grounded || telem.height_above_ground < 0.65 || fell {
                touched_ground = true;
            }
            if !touched_ground {
                // Facing -Z, so forward CoM speed is -com_vel.z (must stay negative/backward in flight!)
                let (_, com_vel) = world.compute_com_state();
                max_air_fwd_com = max_air_fwd_com.max(-com_vel.z);
            }
        }
        let (end_com, _) = world.compute_com_state();
        assert!(!rolled, "Under-rotated backward fall must NEVER trigger a forward safety roll");
        assert!(fell, "Under-rotated backward fall must still end in a fall even when holding Bend+Tuck");
        assert!(
            max_air_fwd_com < -0.5 && end_com.z > 0.15,
            "Backward fall must stay moving backward and land behind start (max_air_fwd={max_air_fwd_com:+.2}m/s, end_z={:+.2}m)",
            end_com.z
        );
    }

    // 3. Backward-leaning drop moving backward while holding Bend + Tuck MUST NOT trigger a save roll!
    {
        let mut world = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        for _ in 0..10 {
            world.step(DT, LimbInput::default());
        }
        world.launch_body(
            vector![0.0, 1.5, 0.0],
            Rotation::from_euler_angles(0.32, 0.0, 0.0), // leaning backward ~18 deg
            vector![0.0, -1.8, 1.0],                     // moving backward (+Z)
            vector![1.8, 0.0, 0.0],                      // tipping backward
        );
        let mut rolled = false;
        let mut fell = false;
        for _ in 0..140 {
            let input = LimbInput {
                move_dir: [0.0, 1.0],
                torso_pitch: 1.0,
                arm_tuck: true,
                ..Default::default()
            };
            let telem = world.step(DT, input);
            if telem.just_rolled || world.safety_roll.is_active() {
                rolled = true;
            }
            if telem.fall_phase.is_down() || telem.fall_phase == FallPhase::Bracing {
                fell = true;
            }
        }
        assert!(!rolled, "Backward-leaning fall must NOT trigger a safety roll");
        assert!(fell, "Backward-leaning fall must fall honestly instead of being magically saved");
    }

    // 4. Stationary vertical drop (zero forward momentum) holding Bend + Tuck MUST NOT magically
    //    pull the character forward into a safety roll!
    {
        let mut world = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        for _ in 0..10 {
            world.step(DT, LimbInput::default());
        }
        world.launch_body(
            vector![0.0, 2.2, 0.0],
            Rotation::identity(),
            vector![0.0, -1.5, 0.0],
            vector![0.0, 0.0, 0.0],
        );
        let mut rolled = false;
        for _ in 0..120 {
            let input = LimbInput {
                torso_pitch: 1.0,
                arm_tuck: true,
                ..Default::default()
            };
            let telem = world.step(DT, input);
            if telem.just_rolled || world.safety_roll.is_active() {
                rolled = true;
            }
        }
        assert!(!rolled, "Stationary vertical drop with zero forward momentum must NOT trigger a forward safety roll");
    }

    // 5. Valid forward running jump + Bend AND Tuck SUCCEEDS with tucked legs, grounded palms,
    //    head protected off the floor, and clean upright sprint exit!
    {
        let mut world = ParkourWorld::new_at(vector![0.0, 0.94, 4.5]);
        let mut detector = TrickDetector::new(55.0);
        let mut rolled = false;
        let mut min_hand_y = f32::MAX;
        let mut min_palm_y = 1.0_f32;
        let mut min_vis_head_y = f32::MAX;
        let mut min_roll_torso_y = f32::MAX;
        let mut min_roll_pelvis_y = f32::MAX;
        let mut peak_spine_bend_deg = 0.0_f32;
        let mut peak_hip_deg = 0.0_f32;
        let mut peak_neck_bend_deg = 0.0_f32;
        let mut peak_knee_deg = 0.0_f32;
        let mut worst_clear = f32::MAX;

        let mut roll_start_z: Option<f32> = None;
        let mut roll_end_z = 0.0_f32;
        let mut max_spine_yaw_deg = 0.0_f32;
        let mut max_spine_side_deg = 0.0_f32;
        let mut max_neck_yaw_deg = 0.0_f32;
        let mut mid_max_sh_deg = 0.0_f32;
        let mut mid_max_el_deg = 0.0_f32;
        let mut end_max_sh_deg = 0.0_f32;
        let mut end_max_torso_yaw_deg = 0.0_f32;
        let mut min_elbow_minus_shoulder_m = f32::INFINITY;
        let mut min_phys_elbow_minus_shoulder_m = f32::INFINITY;

        for i in 0..200 {
            let t = i as f32 * DT;
            let pre = world.compute_telemetry();
            let input = if t < 0.35 {
                run()
            } else if t < 0.48 {
                LimbInput { move_dir: [0.0, 1.0], push_off: true, ..Default::default() }
            } else if (!rolled && !pre.feet_grounded && pre.pelvis_vel[1] < -0.5)
                || (rolled && world.safety_roll.is_active())
            {
                LimbInput {
                    move_dir: [0.0, 1.0],
                    torso_pitch: 0.9,
                    arm_tuck: true,
                    ..Default::default()
                }
            } else {
                run()
            };
            let telem = world.step(DT, input);
            detector.update(DT, DT, &telem, &input);
            if telem.just_rolled {
                rolled = true;
                roll_start_z = Some(telem.pelvis_pos[2]);
            }
            if world.safety_roll.is_active() {
                let u = world.safety_roll.progress();
                roll_end_z = telem.pelvis_pos[2];
                let ja = world.measure_joint_angles();
                peak_knee_deg = peak_knee_deg.max((-ja.l_knee_x).max(-ja.r_knee_x).to_degrees());
                peak_hip_deg = peak_hip_deg.max(ja.l_hip[0].max(ja.r_hip[0]).to_degrees());
                if (0.15..=0.65).contains(&u) {
                    peak_spine_bend_deg = peak_spine_bend_deg.max((-ja.spine[0]).to_degrees());
                    peak_neck_bend_deg = peak_neck_bend_deg.max((-ja.neck[0]).to_degrees());
                    let tor_h = world.part_handle(BodyPart::Torso);
                    let tor_y = world.rigid_body_set[tor_h].position().translation.vector.y;
                    min_roll_torso_y = min_roll_torso_y.min(tor_y);
                    min_roll_pelvis_y = min_roll_pelvis_y.min(telem.pelvis_pos[1]);
                }
                if u < 0.88 {
                    max_spine_yaw_deg = max_spine_yaw_deg.max(ja.spine[1].abs().to_degrees());
                    max_spine_side_deg = max_spine_side_deg.max(ja.spine[2].abs().to_degrees());
                    max_neck_yaw_deg = max_neck_yaw_deg.max(ja.neck[1].abs().to_degrees());
                }
                let sh_deg = ja.l_shoulder[0].min(ja.r_shoulder[0]).to_degrees();
                let el_deg = ja.l_elbow_x.min(ja.r_elbow_x).to_degrees();
                if (0.20..=0.50).contains(&u) {
                    mid_max_sh_deg = mid_max_sh_deg.max(sh_deg);
                    mid_max_el_deg = mid_max_el_deg.max(el_deg);
                }
                let sc = world.measure_self_clearances();
                worst_clear = worst_clear.min(sc.worst_clearance);
                let pose = world.rendered_bones();
                let joints = pose.joints();
                let chest_r = pose.rot[2] * Vec3::X;
                let sh_w = (joints[10] - joints[6]).length();
                let el_w = (joints[11] - joints[7]).length();
                let el_x = (joints[11] - joints[7]).dot(chest_r);
                min_elbow_minus_shoulder_m = min_elbow_minus_shoulder_m.min(el_w.min(el_x) - sh_w);
                let t_iso = *world.rigid_body_set[world.part_handle(BodyPart::Torso)].position();
                let l_ua = *world.rigid_body_set[world.part_handle(BodyPart::LeftUpperArm)].position();
                let r_ua = *world.rigid_body_set[world.part_handle(BodyPart::RightUpperArm)].position();
                let l_el_p = t_iso.inverse_transform_point(&l_ua.transform_point(&point![0.0, -0.14, 0.0]));
                let r_el_p = t_iso.inverse_transform_point(&r_ua.transform_point(&point![0.0, -0.14, 0.0]));
                min_phys_elbow_minus_shoulder_m = min_phys_elbow_minus_shoulder_m.min((r_el_p.x - l_el_p.x) - 0.42);
                min_vis_head_y = min_vis_head_y.min(joints[4].y);
                min_hand_y = min_hand_y.min(joints[8].y).min(joints[12].y);
                if joints[8].y < 0.14 {
                    min_palm_y = min_palm_y.min(pose.palm_normal(false).y);
                }
                if joints[12].y < 0.14 {
                    min_palm_y = min_palm_y.min(pose.palm_normal(true).y);
                }
                if (0.72..=0.90).contains(&u) {
                    end_max_sh_deg = end_max_sh_deg.max(sh_deg);
                    let fwd = pose.rot[2] * Vec3::NEG_Z;
                    let tyaw = (-fwd.x).atan2(-fwd.z).abs().to_degrees();
                    end_max_torso_yaw_deg = end_max_torso_yaw_deg.max(tyaw);
                }
            }
        }
        let roll_travel_m = roll_start_z.map(|sz| sz - roll_end_z).unwrap_or(0.0);
        let end = world.compute_telemetry();
        let tricks: Vec<_> = detector.completed_history.iter().map(|c| c.trick.clone()).collect();
        println!(
            "[safety-roll] rolled={rolled}, tricks={tricks:?}, sp_x={peak_spine_bend_deg:.1}deg, hip_x={peak_hip_deg:.1}deg, neck_x={peak_neck_bend_deg:.1}deg, knee={peak_knee_deg:.1}deg, back_y=({min_roll_torso_y:.2}m,{min_roll_pelvis_y:.2}m), el_gap=({min_elbow_minus_shoulder_m:+.3}m,{min_phys_elbow_minus_shoulder_m:+.3}m), hand_y={min_hand_y:.3}m, palm_y={min_palm_y:+.2}, head_y={min_vis_head_y:.3}m, clear={worst_clear:+.3}m, spine_y={max_spine_yaw_deg:.1}deg, spine_z={max_spine_side_deg:.1}deg, neck_y={max_neck_yaw_deg:.1}deg, mid_sh={mid_max_sh_deg:.0}deg, mid_el={mid_max_el_deg:.0}deg, end_sh={end_max_sh_deg:.0}deg, end_tyaw={end_max_torso_yaw_deg:.1}deg, travel={roll_travel_m:.2}m, end_up={:.2}",
            end.torso_up_dot
        );
        assert!(rolled && tricks.contains(&RecognizedTrick::ParkourRoll), "Bend+Tuck forward landing must execute ParkourRoll");
        assert!(game_tricking::physics::PARKOUR_ROLL_DURATION >= 0.75, "Roll duration must be natural and unhurried (>= 0.75 s)");
        assert!(roll_travel_m >= 2.6, "Safety roll must travel smoothly forward across ground without rolling in place (travel={roll_travel_m:.2}m)");
        assert!(
            min_roll_torso_y <= 0.34 && min_roll_pelvis_y <= 0.36,
            "After hands touch, the rounded back must actually touch and roll on the floor instead of hopping like a handspring (tor_y={min_roll_torso_y:.2}m, pel_y={min_roll_pelvis_y:.2}m)"
        );
        assert!(
            min_elbow_minus_shoulder_m >= 0.0 && min_phys_elbow_minus_shoulder_m >= 0.0,
            "Elbows must ALWAYS stay equal or wider than shoulder width throughout the safety roll (vis_diff={min_elbow_minus_shoulder_m:+.3}m, phys_diff={min_phys_elbow_minus_shoulder_m:+.3}m)"
        );
        assert!(
            peak_spine_bend_deg >= 58.0 && peak_hip_deg >= 105.0 && peak_neck_bend_deg >= 32.0,
            "Torso, hips, and neck must curl deeply forward in the roll (spine={peak_spine_bend_deg:.1}deg, hip={peak_hip_deg:.1}deg, neck={peak_neck_bend_deg:.1}deg)"
        );
        assert!(max_spine_yaw_deg <= 10.0 && max_spine_side_deg <= 10.0, "Spine must stay straight centered (yaw={max_spine_yaw_deg:.1}deg, side={max_spine_side_deg:.1}deg)");
        assert!(max_neck_yaw_deg <= 10.0 && end_max_torso_yaw_deg <= 12.0, "Head & torso must look straight forward, never twisted left (neck_y={max_neck_yaw_deg:.1}deg, end_tyaw={end_max_torso_yaw_deg:.1}deg)");
        assert!(mid_max_sh_deg >= 130.0 && mid_max_el_deg >= 30.0, "Mid-roll arms must be raised overhead and somewhat bent (sh={mid_max_sh_deg:.0}deg, el={mid_max_el_deg:.0}deg)");
        assert!(end_max_sh_deg >= 135.0, "End-of-roll arms must be raised next to the ears (end_sh={end_max_sh_deg:.0}deg)");
        assert!(peak_knee_deg >= 105.0, "Safety roll legs must tuck tightly (got {peak_knee_deg:.1}deg)");
        assert!(min_hand_y <= 0.14 && min_palm_y <= -0.70, "Hands must plant palm-down on floor (y={min_hand_y:.3}m, palm={min_palm_y:+.2})");
        assert!(min_vis_head_y >= 0.25, "Head must stay safely off the floor (y={min_vis_head_y:.3}m)");
        assert!(worst_clear >= -0.005, "Safety roll must avoid limb self-collision (worst={worst_clear:+.3}m)");
        assert!(end.torso_up_dot >= 0.85, "Must exit cleanly upright into sprint (end_up={:.2})", end.torso_up_dot);
    }
}

/// Every cartwheel (standing/running, rolling/bending) and Cart-Full must transition smoothly
/// through hand approach, floor plant, lift-off, and run-to-cartwheel entry without single-frame
/// hand/leg teleports or forearm/wrist flips.
#[test]
fn cartwheel_and_cartfull_motions_have_no_limb_teleports_or_wrist_flips() {
    let run = || LimbInput { move_dir: [0.0, 1.0], ..Default::default() };
    let cases: [(&str, usize, Box<dyn Fn(f32) -> LimbInput>); 6] = [
        (
            "stand_bend_fwd",
            140,
            Box::new(|t| {
                if t < 0.85 { LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
        (
            "run_bend_fwd",
            150,
            Box::new(move |t| {
                if t < 0.40 { run() }
                else if t < 1.05 { LimbInput { move_dir: [0.0, 1.0], torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
        (
            "stand_roll_right",
            140,
            Box::new(|t| {
                if t < 0.80 { LimbInput { torso_roll: 1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
        (
            "run_roll_left",
            150,
            Box::new(move |t| {
                if t < 0.40 { run() }
                else if t < 1.05 { LimbInput { move_dir: [0.0, 1.0], torso_roll: -1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
        (
            "cartfull_bend_2key",
            200,
            Box::new(move |t| {
                if t < 0.57 { run() }
                else if t < 0.877 { LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() } }
                else if t < 1.097 { LimbInput { kick_right: true, push_off: true, ..Default::default() } }
                else if t < 1.95 { LimbInput { head_turn: -1.0, arm_tuck: true, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
        (
            "demo_cartfull",
            170,
            Box::new(|t| DemoSequence::CartFull.sample_input(t)),
        ),
    ];

    for (name, frames, input_fn) in cases {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut prev_j: Option<[Vec3; 21]> = None;
        let mut prev_rot: Option<[bevy::math::Quat; 21]> = None;
        let mut max_hand_jump = 0.0_f32;
        let mut max_foot_jump = 0.0_f32;
        let mut max_arm_rot = 0.0_f32;
        let mut max_wrist_rot = 0.0_f32;

        let mut max_hand_f = 0usize;
        let mut max_arm_f = 0usize;
        for i in 0..frames {
            let t = i as f32 * DT;
            let _ = w.step(DT, input_fn(t));
            let pose = w.rendered_bones();
            let j = pose.joints();
            if let (Some(pj), Some(pr)) = (prev_j, prev_rot) {
                for b in [8usize, 12usize] {
                    let dj = (j[b] - pj[b]).length();
                    if dj > max_hand_jump {
                        max_hand_jump = dj;
                        max_hand_f = i;
                    }
                    max_wrist_rot = max_wrist_rot.max(pr[b].angle_between(pose.rot[b]).to_degrees());
                }
                for b in [6usize, 7, 10, 11] {
                    let da = pr[b].angle_between(pose.rot[b]).to_degrees();
                    if da > max_arm_rot {
                        max_arm_rot = da;
                        max_arm_f = i;
                    }
                }
                for b in [15usize, 16, 19, 20] {
                    max_foot_jump = max_foot_jump.max((j[b] - pj[b]).length());
                }
            }
            prev_j = Some(j);
            prev_rot = Some(pose.rot);
        }

        println!(
            "[continuity] {name}: hand_jump={:.1}cm@f{max_hand_f}, foot_jump={:.1}cm, arm_rot={:.1}deg@f{max_arm_f}, wrist_rot={:.1}deg",
            max_hand_jump * 100.0,
            max_foot_jump * 100.0,
            max_arm_rot,
            max_wrist_rot,
        );
        assert!(
            max_hand_jump < 0.28,
            "{name}: rendered hand teleported {:.1}cm in 1 frame (expected < 28cm)",
            max_hand_jump * 100.0
        );
        assert!(
            max_foot_jump < 0.42,
            "{name}: rendered foot teleported {:.1}cm in 1 frame (expected < 42cm)",
            max_foot_jump * 100.0
        );
        assert!(
            max_arm_rot < 78.0,
            "{name}: arm bone snapped {:.1}deg in 1 frame (expected < 78deg)",
            max_arm_rot
        );
        assert!(
            max_wrist_rot < 60.0,
            "{name}: wrist bone flipped {:.1}deg in 1 frame (expected < 60deg)",
            max_wrist_rot
        );
    }
}

/// During an inverted cartwheel handstand, the lower body must stack vertically over or slightly
/// in front of the hands (never trailing far behind the back), the planted arms must carry a
/// slight athletic bend, and the head must rotate to look down at the ground between the hands.
#[test]
fn cartwheel_stacks_hips_over_hands_with_bent_arms_and_ground_gaze() {
    let run = || LimbInput { move_dir: [0.0, 1.0], ..Default::default() };
    let cases: [(&str, usize, Box<dyn Fn(f32) -> LimbInput>); 4] = [
        (
            "stand_bend_fwd",
            120,
            Box::new(|t| {
                if t < 0.85 { LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
        (
            "run_bend_fwd",
            130,
            Box::new(move |t| {
                if t < 0.40 { run() }
                else if t < 1.05 { LimbInput { move_dir: [0.0, 1.0], torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
        (
            "stand_roll_right",
            120,
            Box::new(|t| {
                if t < 0.80 { LimbInput { torso_roll: 1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
        (
            "run_roll_left",
            130,
            Box::new(move |t| {
                if t < 0.40 { run() }
                else if t < 1.05 { LimbInput { move_dir: [0.0, 1.0], torso_roll: -1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
    ];

    for (name, frames, input_fn) in cases {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut best_pel_vs_sh = f32::NEG_INFINITY;
        let mut best_feet_vs_hand = f32::NEG_INFINITY;
        let mut peak_gaze_down = -1.0_f32;
        let mut planted_elbow_bends = Vec::new();
        let mut min_head_y = f32::INFINITY;

        for i in 0..frames {
            let t = i as f32 * DT;
            let telem = w.step(DT, input_fn(t));
            if telem.torso_up_dot < -0.80 {
                let pose = w.rendered_bones();
                let j = pose.joints();
                let chest_fwd = {
                    let c = pose.rot[2] * Vec3::NEG_Z;
                    Vec3::new(c.x, 0.0, c.z).normalize_or(Vec3::X)
                };
                let hands_mid = 0.5 * (j[8] + j[12]);
                let sh_mid = 0.5 * (j[6] + j[10]);
                let feet_mid = 0.5 * (j[15] + j[19]);
                best_pel_vs_sh = best_pel_vs_sh.max((j[0] - sh_mid).dot(chest_fwd));
                best_feet_vs_hand = best_feet_vs_hand.max((feet_mid - hands_mid).dot(chest_fwd));
                let gaze_down = (pose.rot[4] * Vec3::NEG_Z).dot(Vec3::NEG_Y);
                peak_gaze_down = peak_gaze_down.max(gaze_down);
                min_head_y = min_head_y.min(j[4].y);
                for (r, m, e) in [(6usize, 7usize, 8usize), (10, 11, 12)] {
                    if j[e].y < 0.095 {
                        let u = (j[m] - j[r]).normalize_or(Vec3::NEG_Y);
                        let l = (j[e] - j[m]).normalize_or(Vec3::NEG_Y);
                        planted_elbow_bends.push(u.dot(l).clamp(-1.0, 1.0).acos().to_degrees());
                    }
                }
            }
        }
        let max_elbow_bend = planted_elbow_bends.iter().copied().fold(0.0_f32, f32::max);
        println!(
            "[cart-posture] {name}: pel_vs_sh={best_pel_vs_sh:+.2}m, feet_vs_hand={best_feet_vs_hand:+.2}m, gaze_down={peak_gaze_down:+.2}, max_el={max_elbow_bend:.1}deg, min_head_y={min_head_y:.2}m"
        );
        assert!(
            best_pel_vs_sh >= -0.02,
            "{name}: hips must stack vertically over or slightly in front of shoulders (got {best_pel_vs_sh:+.2}m)"
        );
        assert!(
            best_feet_vs_hand >= -0.02,
            "{name}: legs must reach straight vertically over or in front of hands (got {best_feet_vs_hand:+.2}m)"
        );
        assert!(
            peak_gaze_down >= 0.80,
            "{name}: head must rotate to look down at the ground (gaze_down={peak_gaze_down:+.2}, expected >= 0.80)"
        );
        assert!(
            (18.0..=85.0).contains(&max_elbow_bend),
            "{name}: planted arms must have a slight athletic bend (got {max_elbow_bend:.1}deg)"
        );
        assert!(
            min_head_y >= 0.28,
            "{name}: head must stay safely clear of the floor (got {min_head_y:.2}m)"
        );
    }
}

#[test]
fn safety_roll_triggers_reliably_across_walk_jog_sprint_drops_and_late_timing() {
    let run_roll = |label: &str, mut w: ParkourWorld, steps: usize, f: &dyn Fn(f32, &PhysicsTelemetry) -> LimbInput| {
        let mut rolled = false;
        let mut peak_knee_deg = 0.0_f32;
        let mut min_el_minus_sh = f32::INFINITY;
        let mut worst_info = String::new();
        for i in 0..steps {
            let t = i as f32 * DT;
            let pre = w.compute_telemetry();
            let input = f(t, &pre);
            let now = w.step(DT, input);
            if now.just_rolled {
                rolled = true;
            }
            if w.safety_roll.is_active() {
                let ja = w.measure_joint_angles();
                peak_knee_deg = peak_knee_deg.max((-ja.l_knee_x).max(-ja.r_knee_x).to_degrees());
                let pose = w.rendered_bones();
                let j = pose.joints();
                let sh_w = (j[10] - j[6]).length();
                let el_w = (j[11] - j[7]).length();
                let chest_r = pose.rot[2] * Vec3::X;
                let el_x = (j[11] - j[7]).dot(chest_r);
                let sh_x = (j[10] - j[6]).dot(chest_r);
                let d = el_w.min(el_x) - sh_w.max(sh_x);
                if d < min_el_minus_sh {
                    min_el_minus_sh = d;
                    let u = w.safety_roll.progress();
                    worst_info = format!(
                        "u={u:.2} sh_w={sh_w:.3} el_w={el_w:.3} el_x={el_x:.3} l_sh=({:.2},{:.2},{:.2}) r_sh=({:.2},{:.2},{:.2})",
                        ja.l_shoulder[0], ja.l_shoulder[1], ja.l_shoulder[2],
                        ja.r_shoulder[0], ja.r_shoulder[1], ja.r_shoulder[2],
                    );
                }
            }
        }
        let end = w.compute_telemetry();
        println!("[roll-trigger {label:<32}] rolled={rolled}, knee={peak_knee_deg:.1}deg, end_up={:.2}, min_el_diff={min_el_minus_sh:+.3}m ({worst_info})", end.torso_up_dot);
        assert!(rolled, "{label}: must trigger Parkour Safety Roll");
        assert!(peak_knee_deg >= 100.0, "{label}: must tuck knees tightly (got {peak_knee_deg:.1}deg)");
        assert!(
            min_el_minus_sh >= 0.0,
            "{label}: elbows pinched narrower than shoulder width during roll (min_el_diff={min_el_minus_sh:+.3}m, {worst_info})"
        );
        assert!(end.torso_up_dot >= 0.80, "{label}: must recover upright cleanly (end_up={:.2})", end.torso_up_dot);
    };

    // 1. Flat sprint + jump + hold I+Shift through whole air
    run_roll("flat sprint whole-air I+Sh", ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]), 190, &|t, pre| {
        if t < 0.60 { LimbInput { move_dir: [0.0, 1.0], ..Default::default() } }
        else if t < 0.72 { LimbInput { move_dir: [0.0, 1.0], push_off: true, ..Default::default() } }
        else if !pre.feet_grounded { LimbInput { move_dir: [0.0, 1.0], torso_pitch: 1.0, arm_tuck: true, ..Default::default() } }
        else { LimbInput { move_dir: [0.0, 1.0], ..Default::default() } }
    });

    // 2. Flat jog + jump + hold I+Shift on descent (pelvis Newton-3rd-law recoil must NOT block it)
    run_roll("flat jog descent I+Sh", ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]), 210, &|t, pre| {
        if t < 0.80 { LimbInput { move_dir: [0.0, 0.40], ..Default::default() } }
        else if t < 0.92 { LimbInput { move_dir: [0.0, 0.40], push_off: true, ..Default::default() } }
        else if !pre.feet_grounded && pre.pelvis_vel[1] < -0.5 { LimbInput { move_dir: [0.0, 0.40], torso_pitch: 1.0, arm_tuck: true, ..Default::default() } }
        else { LimbInput { move_dir: [0.0, 0.40], ..Default::default() } }
    });

    // 3. Flat walk + jump + hold I+Shift on descent
    run_roll("flat walk descent I+Sh", ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]), 220, &|t, pre| {
        if t < 0.80 { LimbInput { move_dir: [0.0, 0.25], ..Default::default() } }
        else if t < 0.92 { LimbInput { move_dir: [0.0, 0.25], push_off: true, ..Default::default() } }
        else if !pre.feet_grounded && pre.pelvis_vel[1] < -0.5 { LimbInput { move_dir: [0.0, 0.25], torso_pitch: 1.0, arm_tuck: true, ..Default::default() } }
        else { LimbInput { move_dir: [0.0, 0.25], ..Default::default() } }
    });

    // 4. High container drop (3.0 m, v=3.5 m/s) holding I+Shift from top of drop
    let mut w4 = ParkourWorld::new_runway_at(vector![0.0, 3.0, 0.0]);
    for &h in &w4.rig.bodies { w4.rigid_body_set[h].set_linvel(vector![0.0, 0.0, -3.5], true); }
    run_roll("3m drop v=3.5 whole-fall I+Sh", w4, 150, &|_t, pre| {
        if !pre.feet_grounded { LimbInput { torso_pitch: 1.0, arm_tuck: true, ..Default::default() } }
        else { LimbInput { move_dir: [0.0, 1.0], ..Default::default() } }
    });

    // 5. High container drop (3.0 m, v=3.5 m/s) pressing I+Shift LATE after Bracing/Recovering starts
    let mut w5 = ParkourWorld::new_runway_at(vector![0.0, 3.0, 0.0]);
    for &h in &w5.rig.bodies { w5.rigid_body_set[h].set_linvel(vector![0.0, 0.0, -3.5], true); }
    run_roll("3m drop v=3.5 late I+Sh", w5, 150, &|_t, pre| {
        if !pre.feet_grounded && pre.pelvis_pos[1] < 1.8 { LimbInput { torso_pitch: 1.0, arm_tuck: true, ..Default::default() } }
        else { LimbInput { move_dir: [0.0, 1.0], ..Default::default() } }
    });

    // 6. Walk-off drop (2.2 m, v=1.5 m/s) holding I+Shift
    let mut w6 = ParkourWorld::new_runway_at(vector![0.0, 2.2, 0.0]);
    for &h in &w6.rig.bodies { w6.rigid_body_set[h].set_linvel(vector![0.0, 0.0, -1.5], true); }
    run_roll("2.2m walk-off v=1.5 I+Sh", w6, 150, &|_t, pre| {
        if !pre.feet_grounded { LimbInput { torso_pitch: 1.0, arm_tuck: true, ..Default::default() } }
        else { LimbInput { move_dir: [0.0, 0.4], ..Default::default() } }
    });

    // 7. Flat sprint + jump releasing W while pressing late I+Shift
    run_roll("flat sprint late no-W I+Sh", ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]), 190, &|t, pre| {
        if t < 0.60 { LimbInput { move_dir: [0.0, 1.0], ..Default::default() } }
        else if t < 0.72 { LimbInput { move_dir: [0.0, 1.0], push_off: true, ..Default::default() } }
        else if !pre.feet_grounded && pre.pelvis_vel[1] < -1.5 { LimbInput { torso_pitch: 1.0, arm_tuck: true, ..Default::default() } }
        else { LimbInput::default() }
    });

    // 8. 3m drop holding I+Shift continuously through the fall AND the entire roll
    let mut w8 = ParkourWorld::new_runway_at(vector![0.0, 3.0, 0.0]);
    for &h in &w8.rig.bodies { w8.rigid_body_set[h].set_linvel(vector![0.0, 0.0, -3.5], true); }
    run_roll("3m drop continuous I+Sh roll", w8, 170, &|t, _pre| {
        if t < 1.55 { LimbInput { move_dir: [0.0, 1.0], torso_pitch: 1.0, arm_tuck: true, ..Default::default() } }
        else { LimbInput { move_dir: [0.0, 1.0], ..Default::default() } }
    });
}

#[test]
fn cart_full_completes_reliably_across_41_perturbed_starts() {
    let mut passed = 0usize;
    let total = 41usize;
    for i in -20..=20 {
        let nudge = i as f32 * 0.25;
        let mut w = ParkourWorld::new_at(vector![0.0, 0.94, 0.0]);
        let trunk = w.part_handle(BodyPart::Torso);
        let v = *w.rigid_body_set[trunk].linvel() + vector![0.6, 0.2, 1.0] * (0.001 * nudge);
        w.rigid_body_set[trunk].set_linvel(v, true);
        let mut d = TrickDetector::new(55.0);
        let mut punched = false;
        let mut snap_started = false;
        let mut inverted = false;
        let mut peak_y = 0.0_f32;
        for f in 0..210 {
            let t = f as f32 * DT;
            let inp = DemoSequence::CartFull.sample_input(t);
            let now = w.step(DT, inp);
            d.update(DT, DT, &now, &inp);
            inverted |= w.cartwheel.inverted;
            snap_started |= w.cartwheel.snapdown_timer > 0.0;
            punched |= w.cartwheel.full_flight;
            peak_y = peak_y.max(now.pelvis_pos[1]);
        }
        let named: Vec<_> = d.completed_history.iter().map(|c| c.trick.clone()).collect();
        let ok = named.contains(&RecognizedTrick::CartFull);
        if ok {
            passed += 1;
        } else {
            let last = d.completed_history.last();
            println!(
                "[CartFull FAIL] nudge={nudge:+.2} inv={inverted} snap={snap_started} punch={punched} peak={peak_y:.2} named={named:?} last={:?}",
                last.map(|c| (&c.trick, c.flip_deg as i32, c.twist_deg as i32))
            );
        }
    }
    println!("[CartFull 41 starts] {passed}/{total} passed");
    assert_eq!(passed, total, "Cart-Full must be recognised in all 41 perturbed starts ({passed}/{total})");
}

#[test]
fn cartwheel_elbows_bend_forward_only_after_planting_and_body_tilts_forward() {
    let cases: [(&str, usize, Box<dyn Fn(f32) -> LimbInput>); 3] = [
        (
            "stand_roll_left",
            100,
            Box::new(|t| {
                if t < 0.75 { LimbInput { torso_roll: -1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
        (
            "stand_bend_fwd",
            100,
            Box::new(|t| {
                if t < 0.80 { LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
        (
            "run_roll_left",
            110,
            Box::new(|t| {
                if t < 0.35 { LimbInput { move_dir: [0.0, 1.0], ..Default::default() } }
                else if t < 0.85 { LimbInput { move_dir: [0.0, 1.0], torso_roll: -1.0, arm_raise: -1.0, ..Default::default() } }
                else { LimbInput::default() }
            }),
        ),
    ];

    for (name, frames, input_fn) in cases {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut elbow_fwd_dots = Vec::new();
        let mut max_pre_plant_bend = 0.0_f32;
        let mut ever_planted = [false; 2];
        let mut best_pel_fwd = f32::NEG_INFINITY;
        let mut best_feet_fwd = f32::NEG_INFINITY;

        for i in 0..frames {
            let t = i as f32 * DT;
            let telem = w.step(DT, input_fn(t));
            let pose = w.rendered_bones();
            let j = pose.joints();
            let chest_fwd = pose.rot[2] * Vec3::NEG_Z;
            let chest_fwd_h = Vec3::new(chest_fwd.x, 0.0, chest_fwd.z).normalize_or(Vec3::X);

            if w.cartwheel.active && telem.torso_up_dot < 0.15 {
                for (k, (r, m, e)) in [(6usize, 7usize, 8usize), (10, 11, 12)].into_iter().enumerate() {
                    let u = (j[m] - j[r]).normalize_or(Vec3::NEG_Y);
                    let l = (j[e] - j[m]).normalize_or(Vec3::NEG_Y);
                    let bend = u.dot(l).clamp(-1.0, 1.0).acos().to_degrees();
                    if j[e].y < 0.095 {
                        ever_planted[k] = true;
                        if bend > 12.0 {
                            let off = (j[m] - 0.5 * (j[r] + j[e])).normalize_or_zero();
                            elbow_fwd_dots.push(off.dot(chest_fwd));
                        }
                    } else if !ever_planted[k] && j[e].y > 0.18 && telem.torso_up_dot < -0.10 {
                        max_pre_plant_bend = max_pre_plant_bend.max(bend);
                    }
                }
            }
            if telem.torso_up_dot < -0.55 {
                let sh_mid = 0.5 * (j[6] + j[10]);
                let feet_mid = 0.5 * (j[15] + j[19]);
                best_pel_fwd = best_pel_fwd.max((j[0] - sh_mid).dot(chest_fwd_h));
                best_feet_fwd = best_feet_fwd.max((feet_mid - sh_mid).dot(chest_fwd_h));
            }
        }
        assert!(!elbow_fwd_dots.is_empty(), "{name}: expected planted bent elbow samples");
        let avg_fwd_dot = elbow_fwd_dots.iter().sum::<f32>() / elbow_fwd_dots.len() as f32;
        println!(
            "[cart-arm-tilt] {name}: pre_bend={max_pre_plant_bend:.1}deg, elbow_fwd_dot={avg_fwd_dot:+.2}, pel_fwd={best_pel_fwd:+.2}m, feet_fwd={best_feet_fwd:+.2}m"
        );
        assert!(
            avg_fwd_dot >= 0.35,
            "{name}: planted elbows must bend forward-outward toward +chest_fwd (got {avg_fwd_dot:+.2})"
        );
        assert!(
            max_pre_plant_bend < 25.0,
            "{name}: arms must stay straight while reaching down before touchdown (got {max_pre_plant_bend:.1}deg)"
        );
        assert!(
            best_pel_fwd >= 0.03 && best_feet_fwd >= 0.15,
            "{name}: shoulder->hips->legs line must tilt positively toward +chest_fwd (pel={best_pel_fwd:+.2}m, feet={best_feet_fwd:+.2}m)"
        );
    }
}

#[test]
fn cartwheel_exit_legs_never_glitch_or_bend_backward_in_slow_motion() {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let mut det = TrickDetector::new(100.0);
    let mut t = 0.0_f32;
    let mut prev_lk = 0.0_f32;
    let mut prev_rk = 0.0_f32;
    let mut max_slowmo_dlk = 0.0_f32;
    let mut max_slowmo_drk = 0.0_f32;
    let mut min_knee_fwd = f32::INFINITY;

    for i in 0..450 {
        let sim_dt = DT * det.time_scale;
        let inp = if t < 0.60 {
            LimbInput { torso_roll: -1.0, arm_raise: -1.0, head_turn: -1.0, kick_left: true, ..Default::default() }
        } else {
            LimbInput { torso_roll: -1.0, head_turn: -1.0, kick_left: true, ..Default::default() }
        };
        let telem = w.step(sim_dt, inp);
        det.update(DT, sim_dt, &telem, &inp);
        t += sim_dt;
        let pose = w.rendered_bones();
        let j = pose.joints();
        let knee_deg = |r: usize, m: usize, e: usize| {
            let u = (j[m] - j[r]).normalize_or(Vec3::NEG_Y);
            let l = (j[e] - j[m]).normalize_or(Vec3::NEG_Y);
            u.dot(l).clamp(-1.0, 1.0).acos().to_degrees()
        };
        let lk = knee_deg(13, 14, 15);
        let rk = knee_deg(17, 18, 19);
        if i > 10 && det.time_scale < 0.5 {
            max_slowmo_dlk = max_slowmo_dlk.max((lk - prev_lk).abs());
            max_slowmo_drk = max_slowmo_drk.max((rk - prev_rk).abs());
            for (r, m, e, deg) in [(13, 14, 15, lk), (17, 18, 19, rk)] {
                if deg > 15.0 {
                    let fwd = (j[m] - 0.5 * (j[r] + j[e])).dot(pose.rot[r] * Vec3::NEG_Z);
                    min_knee_fwd = min_knee_fwd.min(fwd);
                }
            }
        }
        prev_lk = lk;
        prev_rk = rk;
    }
    println!(
        "[slowmo-leg] max_dlk={max_slowmo_dlk:.2}deg, max_drk={max_slowmo_drk:.2}deg, min_knee_fwd={min_knee_fwd:+.4}m"
    );
    assert!(
        max_slowmo_dlk < 12.0 && max_slowmo_drk < 12.0,
        "slow-motion cartwheel exit legs must not snap straight<->bent (dlk={max_slowmo_dlk:.1}deg, drk={max_slowmo_drk:.1}deg)"
    );
    assert!(
        min_knee_fwd > 0.01,
        "bent landing knee must bend anatomically forward, never sideways/backward (min_fwd={min_knee_fwd:+.4}m)"
    );
}

#[test]
fn cartwheel_push_off_plants_both_feet_on_ground_before_jumping() {
    let cases: [(&str, usize, Box<dyn Fn(f32) -> LimbInput>); 2] = [
        ("demo_cartfull", 150, Box::new(|t| DemoSequence::CartFull.sample_input(t))),
        (
            "bend_cartfull",
            160,
            Box::new(|t| {
                if t < 0.57 {
                    LimbInput { move_dir: [0.0, 1.0], ..Default::default() }
                } else if t < 0.877 {
                    LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() }
                } else if t < 1.097 {
                    LimbInput { kick_right: true, push_off: true, ..Default::default() }
                } else if t < 1.72 {
                    LimbInput { head_turn: -1.0, arm_tuck: true, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
    ];

    for (name, frames, input_fn) in cases {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut saw_punch = false;
        let mut punch_start_max_foot_y = f32::INFINITY;
        let mut both_feet_grounded_push_frames = 0usize;

        for i in 0..frames {
            let t = i as f32 * DT;
            let telem = w.step(DT, input_fn(t));
            let lf = telem.left_foot_pos[1] - telem.ground_y;
            let rf = telem.right_foot_pos[1] - telem.ground_y;
            if w.cartwheel.phase() == game_tricking::cartwheel::CartwheelPhase::Punch && !saw_punch {
                saw_punch = true;
                punch_start_max_foot_y = lf.max(rf);
            }
            if saw_punch && telem.in_cartwheel_rebound && telem.feet_grounded && lf <= 0.05 && rf <= 0.05 {
                both_feet_grounded_push_frames += 1;
            }
        }
        println!(
            "[cart-punch] {name}: start_max_foot_y={punch_start_max_foot_y:.3}m, grounded_push_frames={both_feet_grounded_push_frames}"
        );
        assert!(saw_punch, "{name}: must enter two-foot cartwheel punch before jumping");
        assert!(
            punch_start_max_foot_y <= 0.08,
            "{name}: both feet must reach the floor before punch starts (got {punch_start_max_foot_y:.3}m)"
        );
        assert!(
            both_feet_grounded_push_frames >= 4,
            "{name}: both feet must stay planted on the floor pushing off for >= 4 frames (got {both_feet_grounded_push_frames})"
        );
    }
}

/// Regression test for three cartwheel form requirements:
/// 1. Planted hands keep flat downward palms while fingers point away from `+chest_fwd` (opposite
///    the forward elbow bend, natural dorsal wrist extension).
/// 2. Side cartwheels (`stand_roll_left`, `run_roll_left`, `DemoSequence::CartFull`) keep the head
///    well clear of the concrete floor and planted hands stationary without slipping.
/// 3. Front/bending cartwheels (`stand_bend_fwd`, `run_bend_fwd`) keep the torso facing square
///    without early sideways rotation until the second hand is put down, then rotate cleanly sideways.
#[test]
fn cartwheel_fingers_face_opposite_bend_head_clears_ground_and_bend_delays_turn() {
    // 1 & 2: Planted finger direction + side cartwheel head clearance and non-slip hands
    let side_cases: [(&str, usize, Box<dyn Fn(f32) -> LimbInput>); 3] = [
        (
            "stand_roll_left",
            100,
            Box::new(|t| {
                if t < 0.75 {
                    LimbInput { torso_roll: -1.0, arm_raise: -1.0, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
        (
            "run_roll_left",
            110,
            Box::new(|t| {
                if t < 0.35 {
                    run()
                } else if t < 0.85 {
                    LimbInput { move_dir: [0.0, 1.0], torso_roll: -1.0, arm_raise: -1.0, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
        (
            "demo_cartfull",
            160,
            Box::new(|t| DemoSequence::CartFull.sample_input(t)),
        ),
    ];

    for (name, frames, input_fn) in side_cases {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut min_head_y = f32::INFINITY;
        let mut min_palm_down = 1.0_f32;
        let mut finger_back_dots = Vec::new();
        let mut vis_anchor: [Option<Vec3>; 2] = [None; 2];
        let mut max_vis_slide = 0.0_f32;

        for i in 0..frames {
            let t = i as f32 * DT;
            let telem = w.step(DT, input_fn(t));
            let pose = w.rendered_bones();
            let j = pose.joints();
            if telem.torso_up_dot < -0.25 {
                min_head_y = min_head_y.min(j[4].y);
            }
            let chest_back = pose.rot[2] * Vec3::Z;
            let chest_back_h = Vec3::new(chest_back.x, 0.0, chest_back.z).normalize_or_zero();
            for (k, hb) in [8usize, 12usize].into_iter().enumerate() {
                let p = j[hb];
                if p.y < 0.095 {
                    let palm_local = if k == 0 { Vec3::X } else { Vec3::NEG_X };
                    let palm_w = pose.rot[hb] * palm_local;
                    let fingers_w = pose.rot[hb] * Vec3::NEG_Y;
                    min_palm_down = min_palm_down.min(palm_w.dot(Vec3::NEG_Y));
                    if chest_back_h.length_squared() > 0.5 {
                        finger_back_dots.push(fingers_w.dot(chest_back_h));
                    }
                    // Coming down and lifting off it still moves, on the floor it stands.
                    if p.y > 0.06 {
                        vis_anchor[k] = None;
                    } else if let Some(a) = vis_anchor[k] {
                        max_vis_slide = max_vis_slide.max((p.x - a.x).hypot(p.z - a.z));
                    } else {
                        vis_anchor[k] = Some(p);
                    }
                } else {
                    vis_anchor[k] = None;
                }
            }
        }
        assert!(!finger_back_dots.is_empty(), "{name}: expected planted hand samples");
        let avg_finger_back = finger_back_dots.iter().sum::<f32>() / finger_back_dots.len() as f32;
        println!(
            "[cart-finger-head] {name}: palm_down={min_palm_down:+.2}, finger_back={avg_finger_back:+.2}, min_head_y={min_head_y:.3}m, vis_slide={:.1}cm",
            max_vis_slide * 100.0
        );
        assert!(min_palm_down >= 0.90, "{name}: palm must stay flat downward ({min_palm_down:+.2})");
        assert!(
            avg_finger_back >= 0.45,
            "{name}: planted fingers must point away from +chest_fwd (got {avg_finger_back:+.2})"
        );
        assert!(
            min_head_y >= 0.315,
            "{name}: side cartwheel head must stay well clear of floor (got {min_head_y:.3}m)"
        );
        assert!(
            max_vis_slide < 0.045,
            "{name}: side cartwheel planted hands must not slip (got {:.1}cm)",
            max_vis_slide * 100.0
        );
    }

    // 3: Front/bending cartwheel delays torso rotation until the second hand is put down
    // (from standing; in a run it turns on the way down)
    let bend_cases: [(&str, usize, Box<dyn Fn(f32) -> LimbInput>); 1] = [
        (
            "stand_bend_fwd",
            110,
            Box::new(|t| {
                if t < 0.85 {
                    LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() }
                } else {
                    LimbInput::default()
                }
            }),
        ),
    ];

    for (name, frames, input_fn) in bend_cases {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut max_pre_turn_deg = 0.0_f32;
        let mut saw_pre_turn_frames = 0usize;
        let mut max_post_turn_side = 0.0_f32;
        let mut finger_back_dots = Vec::new();

        for i in 0..frames {
            let t = i as f32 * DT;
            let telem = w.step(DT, input_fn(t));
            let pose = w.rendered_bones();
            let j = pose.joints();
            let travel = Vec3::from_array(w.cartwheel.travel_dir()).normalize_or(Vec3::NEG_Z);
            let side_dir = Vec3::new(-w.cartwheel.chest_yaw().sin(), 0.0, -w.cartwheel.chest_yaw().cos());
            if w.cartwheel.active && w.cartwheel.from_bend {
                if !w.cartwheel.bend_turn_ready {
                    saw_pre_turn_frames += 1;
                    // Right-shoulder axis (+X) stays perpendicular to travel (-Z) throughout forward bend
                    let right_axis = pose.rot[2] * Vec3::X;
                    let right_h = Vec3::new(right_axis.x, 0.0, right_axis.z).normalize_or(Vec3::X);
                    let turn_deg = right_h.dot(travel).abs().clamp(0.0, 1.0).asin().to_degrees();
                    max_pre_turn_deg = max_pre_turn_deg.max(turn_deg);
                } else if telem.torso_up_dot < 0.55 {
                    let chest_fwd = pose.rot[2] * Vec3::NEG_Z;
                    let chest_h = Vec3::new(chest_fwd.x, 0.0, chest_fwd.z).normalize_or_zero();
                    if chest_h.length_squared() > 0.5 {
                        max_post_turn_side = max_post_turn_side.max(chest_h.dot(side_dir));
                    }
                }
            }
            if w.cartwheel.bend_turn_ready {
                let chest_back = pose.rot[2] * Vec3::Z;
                let chest_back_h = Vec3::new(chest_back.x, 0.0, chest_back.z).normalize_or_zero();
                for hb in [8usize, 12usize] {
                    if j[hb].y < 0.095 && chest_back_h.length_squared() > 0.5 {
                        finger_back_dots.push((pose.rot[hb] * Vec3::NEG_Y).dot(chest_back_h));
                    }
                }
            }
        }
        let avg_finger_back = if finger_back_dots.is_empty() {
            0.0
        } else {
            finger_back_dots.iter().sum::<f32>() / finger_back_dots.len() as f32
        };
        println!(
            "[bend-delay-turn] {name}: pre_frames={saw_pre_turn_frames}, max_pre_turn={max_pre_turn_deg:.1}deg, post_side_dot={max_post_turn_side:+.2}, finger_back={avg_finger_back:+.2}"
        );
        assert!(saw_pre_turn_frames >= 10, "{name}: must spend pre-turn frames waiting for second hand");
        assert!(
            max_pre_turn_deg <= 20.0,
            "{name}: torso must not rotate sideways before the second hand is put down (got {max_pre_turn_deg:.1}deg)"
        );
        assert!(
            max_post_turn_side >= 0.85,
            "{name}: torso must rotate cleanly sideways once the second hand plants (got {max_post_turn_side:+.2})"
        );
        assert!(
            avg_finger_back >= 0.45,
            "{name}: planted fingers must point away from +chest_fwd (got {avg_finger_back:+.2})"
        );
    }
}

/// Front (bending) cartwheel Cart-Full biomechanics across all three key phases:
/// 1. Entry: trailing right arm sweeps around the right side of the body (never cutting left
///    across chest/head), and the trailing right leg rises higher than the lead left leg.
/// 2. Mid-cartwheel: pelvis, torso, and head turn together toward the right side of travel (+X),
///    putting the right leg in front (further along -Z) and the left leg behind.
/// 3. End of cartwheel: head stays looking at the ground, trailing right arm stays raised
///    overhead above the ground, and the torso bends downward toward the floor.
#[test]
fn front_cartwheel_entry_mid_and_exit_biomechanics() {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);

    let mut min_entry_rw_x = f32::MAX;
    let mut min_entry_re_x = f32::MAX;
    let mut max_entry_leg_diff = f32::MIN;
    let mut mid_pel_x = 0.0_f32;
    let mut mid_tor_x = 0.0_f32;
    let mut mid_head_x = 0.0_f32;
    let mut mid_leg_lead_z = 0.0_f32;
    let mut exit_min_head_y_dot = 1.0_f32;
    let mut exit_right_arm_overhead = false;

    for i in 0..100 {
        let t = i as f32 * DT;
        // From standing: in a run the chest turns on the way down (`a_run_turns_into_the_cartwheel_on_the_way_down`).
        let inp = if t < 0.62 {
            LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() }
        } else if t < 0.84 {
            LimbInput { kick_right: true, push_off: true, ..Default::default() }
        } else {
            LimbInput::default()
        };
        let telem = w.step(DT, inp);
        let pose = w.rendered_bones();
        let j = pose.joints();

        // Phase 1: Entry pre-turn while bending forward into hands (before 2nd hand plants)
        if w.cartwheel.active && w.cartwheel.from_bend && !w.cartwheel.bend_turn_ready && telem.torso_up_dot < 0.50 {
            let r_w_loc = pose.rot[2].inverse() * (j[12] - j[2]);
            let r_e_loc = pose.rot[2].inverse() * (j[11] - j[2]);
            min_entry_rw_x = min_entry_rw_x.min(r_w_loc.x);
            min_entry_re_x = min_entry_re_x.min(r_e_loc.x);
            max_entry_leg_diff = max_entry_leg_diff.max(j[19].y - j[15].y);
        }

        // Phase 2: Mid-cartwheel apex (inverted over hands)
        if t >= 0.62 && telem.torso_up_dot < -0.90 {
            let pel_fwd = pose.rot[0] * Vec3::NEG_Z;
            let tor_fwd = pose.rot[2] * Vec3::NEG_Z;
            let head_fwd = pose.rot[4] * Vec3::NEG_Z;
            mid_pel_x = mid_pel_x.max(pel_fwd.x);
            mid_tor_x = mid_tor_x.max(tor_fwd.x);
            mid_head_x = mid_head_x.max(head_fwd.x);
            // Traveling along -Z, so right leg in front means j[15].z - j[19].z > 0
            mid_leg_lead_z = mid_leg_lead_z.max(j[15].z - j[19].z);
        }

        // Phase 3: End of cartwheel snap-down (descending from inverted to ~horizontal)
        if t >= 0.62 && telem.torso_up_dot > -0.60 && telem.torso_up_dot < 0.30 {
            let head_fwd = pose.rot[4] * Vec3::NEG_Z;
            exit_min_head_y_dot = exit_min_head_y_dot.min(head_fwd.y);
            let r_arm_dir = (j[12] - j[10]).normalize_or_zero();
            let chest_up = pose.rot[2] * Vec3::Y;
            if r_arm_dir.dot(chest_up) > 0.35 && j[12].y < 0.70 {
                exit_right_arm_overhead = true;
            }
        }
    }

    println!(
        "[front-cw-bio] entry RwX={min_entry_rw_x:+.2} ReX={min_entry_re_x:+.2} legDiff={max_entry_leg_diff:+.2}m | mid pelX={mid_pel_x:+.2} torX={mid_tor_x:+.2} hdX={mid_head_x:+.2} rLead={mid_leg_lead_z:+.2}m | exit hdY={exit_min_head_y_dot:+.2} rOverhead={exit_right_arm_overhead}"
    );
    assert!(
        min_entry_rw_x >= -0.04 && min_entry_re_x >= 0.05,
        "Front cartwheel entry right arm must sweep outside right side without crossing chest/head (RwX={min_entry_rw_x:+.2}, ReX={min_entry_re_x:+.2})"
    );
    assert!(
        max_entry_leg_diff >= 0.25,
        "Front cartwheel entry right leg must rise clearly higher than lead left leg (diff={max_entry_leg_diff:+.2}m)"
    );
    assert!(
        mid_pel_x >= 0.88 && mid_tor_x >= 0.72 && mid_head_x >= 0.55,
        "Mid-cartwheel hips, torso, and head must all turn together toward right side of travel (pelX={mid_pel_x:+.2}, torX={mid_tor_x:+.2}, hdX={mid_head_x:+.2})"
    );
    assert!(
        mid_leg_lead_z >= 0.50,
        "Mid-cartwheel right leg must be clearly in front of left leg along travel direction (lead={mid_leg_lead_z:+.2}m)"
    );
    assert!(
        exit_min_head_y_dot <= -0.50,
        "End of cartwheel head must still look down at the ground (hdY={exit_min_head_y_dot:+.2})"
    );
    assert!(
        exit_right_arm_overhead,
        "End of cartwheel right arm must stay raised overhead right above the ground"
    );
}


