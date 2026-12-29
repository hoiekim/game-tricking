//! What a cartwheel turns into after the push on the hands: only what the player holds, thrown from the floor.
use game_tricking::demo_scripts::{cart_front, cart_front_bent, cartwheel_and_jump};
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld};
use game_tricking::tricks::{RecognizedTrick, TrickDetector};
use rapier3d::prelude::*;

/// The keys after the push.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Held {
    head: f32,
    tuck: bool,
    bend: bool,
    /// Pressed this long after the push, and let go of 1.15 s after it (s).
    from: f32,
    /// The head let go of again after this long (s), and the tuck pressed this long after that. Without it both stay.
    tap: Option<(f32, f32)>,
}

const NOTHING: Held = Held { head: 0.0, tuck: false, bend: false, from: 0.25, tap: None };
const TAP: Held = Held { tap: Some((0.12, 0.12)), tuck: true, ..NOTHING };
const PUSHED: f32 = 0.75;

/// A run into a cartwheel to one side (-1 `J`, 1 `L`), a tap on `Space`, and then the keys.
fn keys(t: f32, side: f32, held: Held) -> LimbInput {
    let on_hands = (0.38..PUSHED + 0.02).contains(&t);
    let since = t - PUSHED;
    let (head, after) = match held.tap {
        Some((long, gap)) => (held.from..held.from + long, held.from + long + gap..1.15),
        None => (held.from..1.15, held.from..1.15),
    };
    let after = after.contains(&since);
    LimbInput {
        move_dir: [0.0, if t < 0.72 { 1.0 } else { 0.0 }],
        torso_roll: if on_hands { side } else { 0.0 },
        arm_raise: if on_hands { -1.0 } else { 0.0 },
        push_off: (PUSHED..PUSHED + 0.12).contains(&t),
        head_turn: if head.contains(&since) { held.head } else { 0.0 },
        arm_tuck: after && held.tuck,
        torso_pitch: if after && held.bend { 1.0 } else { 0.0 },
        ..Default::default()
    }
}

#[derive(Debug)]
struct Flight {
    /// Whole-body rotation about the way it goes over (positive: on in the way of the run) and about its own long axis (deg).
    over: f32,
    around: f32,
    /// The least and the most angular momentum in the air (kg m2/s), and the smallest inertia (kg m2).
    momentum: [f32; 2],
    inertia: f32,
    /// Which way it faces when it stands again: 1 on the way of the run, -1 back.
    faces: f32,
    named: Vec<(RecognizedTrick, bool)>,
    fell: bool,
    /// The smallest angle between trunk and thighs in the air, and the smallest in the knees after it (deg; 180 is straight).
    fold: f32,
    knees: f32,
    /// How far the chest looks down (-1) or up (1) when the hips have folded half way.
    ahead: f32,
}

fn inertia(w: &ParkourWorld, axis: Vector<f32>) -> f32 {
    let com = w.compute_com_state().0;
    let of = |p: &BodyPart| {
        let rb = &w.rigid_body_set[w.part_handle(*p)];
        let r = rb.center_of_mass().coords - com;
        let n = rb.position().rotation.inverse() * axis;
        n.dot(&(rb.mass_properties().local_mprops.reconstruct_inertia_matrix() * n)) + rb.mass() * r.cross(&axis).norm_squared()
    };
    BodyPart::ALL.iter().map(of).sum()
}

/// The angle between trunk and thighs, and the one in the knees (deg).
fn folds(w: &ParkourWorld) -> (f32, f32) {
    let part = |p| {
        let at = w.rigid_body_set[w.part_handle(p)].position();
        (at.translation.vector, at.rotation * Vector::y())
    };
    let (chest, up) = part(BodyPart::Torso);
    let neck = chest + up * 0.2;
    let legs = [(BodyPart::LeftThigh, BodyPart::LeftShin), (BodyPart::RightThigh, BodyPart::RightShin)].map(|(thigh, shin)| {
        let ((at, thigh), (_, shin)) = (part(thigh), part(shin));
        ((neck - at - thigh * 0.2).angle(&-thigh).to_degrees(), 180.0 - thigh.angle(&shin).to_degrees())
    });
    ((legs[0].0 + legs[1].0) / 2.0, (legs[0].1 + legs[1].1) / 2.0)
}

fn fly(input: impl Fn(f32) -> LimbInput, rate: f32, experience: f32) -> Flight {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let mut d = TrickDetector::new(experience);
    let mut f = Flight { over: 0.0, around: 0.0, momentum: [f32::MAX, 0.0], inertia: f32::MAX, faces: 0.0, named: vec![], fell: false, fold: 180.0, knees: 180.0, ahead: 0.0 };
    let (mut t, mut jumped, mut landed) = (0.0f32, None, false);
    while t < 4.6 {
        let dt = d.time_scale / rate;
        let now = w.step(dt, input(t));
        d.update(1.0 / rate, dt, &now, &input(t));
        t += dt;
        f.fell |= now.fall_phase.is_down();
        let air = !now.feet_grounded && !now.hands_grounded;
        let pelvis = &w.rigid_body_set[w.part_handle(BodyPart::Pelvis)];
        let up = pelvis.position().rotation * Vector::y();
        f.faces = (pelvis.position().rotation * -Vector::z()).dot(&-Vector::z());
        if air && t > 1.3 && !landed {
            let since = t - *jumped.get_or_insert(t);
            f.over -= pelvis.angvel().x.to_degrees() * dt;
            f.around += pelvis.angvel().dot(&up).to_degrees() * dt;
            if since > 0.08 {
                let l = w.compute_angular_momentum_com();
                f.momentum = [f.momentum[0].min(l.norm()), f.momentum[1].max(l.norm())];
                if l.norm() > 12.0 {
                    f.inertia = f.inertia.min(inertia(&w, l.normalize()));
                }
            }
            if f.fold > 110.0 && folds(&w).0 <= 110.0 {
                f.ahead = (w.rigid_body_set[w.part_handle(BodyPart::Torso)].position().rotation * -Vector::z()).y;
            }
            f.fold = f.fold.min(folds(&w).0);
        } else if jumped.is_some_and(|j| t > j + 0.3 && t < j + 1.2) {
            f.knees = f.knees.min(folds(&w).1);
            landed = true;
        } else if jumped.is_some_and(|j| t > j + 0.3) {
            landed = true;
        }
    }
    f.named = d.completed_history.iter().map(|c| (c.trick.clone(), c.clean_landing)).collect();
    f
}

fn after(side: f32, held: Held) -> Flight {
    let f = fly(|t| keys(t, side, held), 60.0, 55.0);
    println!("[after the hands] {side:+} {held:?}: {f:.0?}");
    f
}

fn names(f: &Flight) -> Vec<RecognizedTrick> {
    f.named.iter().map(|n| n.0.clone()).collect()
}

#[test]
fn the_push_alone_only_jumps() {
    for side in [-1.0, 1.0] {
        let f = after(side, NOTHING);
        assert!(f.over.abs() < 45.0 && f.around.abs() < 45.0, "{f:?}");
        assert!(!f.fell && f.faces < -0.7, "{f:?}");
        assert_eq!(names(&f), [RecognizedTrick::Cartwheel]);
    }
}

/// A tap of the head and then a tuck: half way round to the side of the head, and over forward.
#[test]
fn a_tap_of_the_head_and_a_tuck_make_it_a_cart_front() {
    for side in [-1.0, 1.0] {
        for head in [-1.0, 1.0] {
            for bend in [false, true] {
                let f = after(side, Held { head, bend, ..TAP });
                assert!((290.0..420.0).contains(&f.over), "{f:?}");
                assert!((110.0..250.0).contains(&(f.around * -head)), "{f:?}");
                assert!(!f.fell && f.faces > 0.7, "{f:?}");
                assert_eq!(names(&f), [RecognizedTrick::CartFront]);
            }
        }
    }
}

/// Short or long, early or late, and with the tuck a little before the head is let go of or well after it.
#[test]
fn the_tap_and_the_tuck_need_no_exact_timing() {
    for head in [-1.0, 1.0] {
        for from in [0.02, 0.2, 0.35, 0.5] {
            for long in [0.03, 0.1, 0.16] {
                for gap in [-0.1, 0.0, 0.1, 0.2] {
                    let f = fly(|t| keys(t, -1.0, Held { head, from, tap: Some((long, gap)), ..TAP }), 60.0, 55.0);
                    assert!(!f.fell && f.faces > 0.7, "tap {from} for {long}, tuck {gap} after: {f:?}");
                    assert_eq!(names(&f), [RecognizedTrick::CartFront], "tap {from} for {long}, tuck {gap} after");
                }
            }
        }
    }
}

/// The body faces the way it goes over before it folds.
#[test]
fn a_cart_front_looks_ahead_before_the_tuck_closes() {
    for script in [cart_front as fn(f32) -> LimbInput, cart_front_bent] {
        let f = fly(script, 60.0, 55.0);
        assert!(f.ahead < -0.8, "chest to the floor when the hips fold: {f:?}");
    }
}

/// Without the head there is no turn and no flip: a jump with the knees up.
#[test]
fn a_tuck_alone_is_a_jump_with_the_knees_up() {
    for side in [-1.0, 1.0] {
        for bend in [false, true] {
            let f = after(side, Held { tuck: true, bend, ..NOTHING });
            assert!(f.over.abs() < 90.0 && f.around.abs() < 45.0 && f.fold < 60.0, "{f:?}");
            assert!(!f.fell && f.faces < -0.7, "{f:?}");
            assert_eq!(names(&f), [RecognizedTrick::Cartwheel]);
        }
    }
}

/// The same throw, only folded tighter.
#[test]
fn bending_makes_the_cart_front_faster() {
    let tuck = fly(cart_front, 60.0, 55.0);
    let bent = fly(cart_front_bent, 60.0, 55.0);
    let (tucks, bends) = (tuck.momentum[1] / tuck.inertia, bent.momentum[1] / bent.inertia);
    println!("[bent] turns at most {:.0} deg/s with a tuck, {:.0} bent as well", tucks.to_degrees(), bends.to_degrees());
    assert!((bent.momentum[1] / tuck.momentum[1] - 1.0).abs() < 0.03, "no more is thrown: {tuck:?} {bent:?}");
    assert!(bends > tucks * 1.12, "{tucks} {bends}");
}

#[test]
fn head_and_tuck_make_it_a_cart_full() {
    for side in [-1.0, 1.0] {
        for head in [-1.0, 1.0] {
            let f = after(side, Held { head, tuck: true, ..NOTHING });
            assert!(f.around * -head > 330.0, "turns to the side of the head: {f:?}");
            assert!(!f.fell && f.faces < -0.7, "{f:?}");
            assert_eq!(names(&f), [RecognizedTrick::CartFull]);
        }
    }
}

#[test]
fn the_head_alone_turns_without_a_flip() {
    for side in [-1.0, 1.0] {
        for head in [-1.0, 1.0] {
            let f = after(side, Held { head, ..NOTHING });
            assert!(f.around * -head > 200.0 && f.over.abs() < 120.0, "{f:?}");
            assert!(!f.fell, "{f:?}");
            assert_eq!(names(&f), [RecognizedTrick::Cartwheel]);
        }
    }
}

/// Once the feet have left the floor there is nothing to throw a flip from: folding up only makes the little
/// that a plain jump turns a little more.
#[test]
fn too_late_a_key_flips_nothing() {
    for (head, tuck) in [(0.0, true), (-1.0, true)] {
        let f = after(-1.0, Held { head, tuck, from: 0.74, ..NOTHING });
        assert!(!f.fell && f.over.abs() < 90.0 && f.momentum[1] < 12.0, "{f:?}");
        assert!(!names(&f).iter().any(|n| matches!(n, RecognizedTrick::CartFull | RecognizedTrick::CartFront)), "{f:?}");
    }
}

/// Nothing pushes or turns the body in the air.
#[test]
fn what_the_floor_gave_stays_the_same_in_the_air() {
    for held in [Held { head: 1.0, ..TAP }, Held { head: -1.0, tuck: true, ..NOTHING }, Held { head: 1.0, ..NOTHING }] {
        let [least, most] = after(1.0, held).momentum;
        assert!(most - least < 0.02 * most, "{held:?}: {least} to {most}");
    }
}

#[test]
fn a_cart_front_lands_at_any_frame_rate() {
    for (name, script) in [("tuck", cart_front as fn(f32) -> LimbInput), ("bent", cart_front_bent)] {
        for experience in [0.0, 55.0, 100.0] {
            for rate in [24.0, 30.0, 45.0, 60.0, 75.0, 120.0, 144.0f32] {
                let f = fly(script, rate, experience);
                assert!(!f.fell, "{name}: falls, {rate} fps, experience {experience}");
                assert_eq!(names(&f), [RecognizedTrick::CartFront], "{name}, {rate} fps, experience {experience}");
            }
        }
    }
}

/// The knees give way about as far as a person's do from this high, and the feet stay where they came down.
#[test]
fn a_plain_jump_lands_deep_in_the_knees() {
    for rate in [30.0, 60.0, 120.0, 144.0] {
        let f = fly(cartwheel_and_jump, rate, 55.0);
        assert!(!f.fell && (80.0..115.0).contains(&f.knees), "{rate} fps: {f:?}");
    }
}

/// A recorded person folds to 54 degrees between trunk and thighs.
#[test]
fn a_cart_front_folds_like_a_person() {
    let (tuck, bent) = (fly(cart_front, 60.0, 55.0), fly(cart_front_bent, 60.0, 55.0));
    assert!(tuck.fold < 74.0, "{tuck:?}");
    assert!(bent.fold < tuck.fold - 8.0, "{bent:?}");
}

/// Whichever hand went down first and whichever way the head turns.
#[test]
fn a_cart_full_lands_to_both_sides_at_any_frame_rate() {
    for side in [-1.0, 1.0] {
        for head in [-1.0, 1.0] {
            for experience in [0.0, 55.0, 100.0] {
                for rate in [24.0, 30.0, 45.0, 60.0, 75.0, 120.0, 144.0f32] {
                    let f = fly(|t| keys(t, side, Held { head, tuck: true, ..NOTHING }), rate, experience);
                    let what = format!("side {side}, head {head}, {rate} fps, experience {experience}");
                    assert!(!f.fell, "{what}: falls");
                    assert_eq!(names(&f), [RecognizedTrick::CartFull], "{what}");
                }
            }
        }
    }
}
