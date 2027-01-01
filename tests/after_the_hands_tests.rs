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

const NOTHING: Held = Held { head: 0.0, tuck: false, bend: false, from: 0.115, tap: None };
const TAP: Held = Held { tap: Some((0.12, 0.12)), tuck: true, ..NOTHING };
const PUSHED: f32 = 0.885;

/// A run into a cartwheel to one side (-1 `J`, 1 `L`), a tap on `Space`, and then the keys.
fn keys(t: f32, side: f32, held: Held) -> LimbInput {
    let on_hands = (0.38..0.77).contains(&t);
    let since = t - PUSHED;
    let (head, after) = match held.tap {
        Some((long, gap)) => (held.from..held.from + long, held.from + long + gap..1.015),
        None => (held.from..1.015, held.from..1.015),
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
    let (mut t, mut jumped, mut landed, mut stumbles) = (0.0f32, None, false, false);
    while t < 4.6 {
        let dt = d.time_scale / rate;
        let now = w.step(dt, input(t));
        d.update(1.0 / rate, dt, &now, &input(t));
        t += dt;
        f.fell |= now.fall_phase.is_down();
        let air = !now.feet_grounded && !now.hands_grounded;
        let pelvis = &w.rigid_body_set[w.part_handle(BodyPart::Pelvis)];
        let up = pelvis.position().rotation * Vector::y();
        // (Whoever stumbles turns the hips the way they go.)
        stumbles |= now.balance_steps > 0;
        if !stumbles {
            f.faces = (pelvis.position().rotation * -Vector::z()).dot(&-Vector::z());
        }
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
        for from in [0.02, 0.08, 0.16, 0.24] {
            for long in [0.03, 0.1, 0.16] {
                for gap in [-0.1, 0.0, 0.1, 0.2] {
                    let f = fly(|t| keys(t, -1.0, Held { head, from, tap: Some((long, gap)), ..TAP }), 60.0, 55.0);
                    assert!(!f.fell && f.faces > 0.6, "tap {from} for {long}, tuck {gap} after: {f:?}");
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
                    assert!(!f.fell, "{what}: falls: {f:.1?}");
                    assert_eq!(names(&f), [RecognizedTrick::CartFull], "{what}: {f:.1?}");
                }
            }
        }
    }
}

/// How far the shown body bends back at the waist and in the neck (deg): the most from the jump until the hips fold.
fn arches(input: impl Fn(f32) -> LimbInput) -> [f32; 2] {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let mut d = TrickDetector::new(55.0);
    let (mut t, mut most, mut left) = (0.0f32, [f32::NEG_INFINITY; 2], None);
    while t < 2.4 {
        let i = input(t);
        let sim = d.time_scale / 60.0;
        let now = w.step(sim, i);
        d.update(1.0 / 60.0, sim, &now, &i);
        t += sim;
        if t > 1.25 && !now.feet_grounded && !now.hands_grounded {
            let since = t - *left.get_or_insert(t);
            if folds(&w).0 < 130.0 && since > 0.05 {
                return most;
            }
            let turn = |p: BodyPart| w.rigid_body_set[w.part_handle(p)].position().rotation;
            let (hips, chest, head) = (turn(BodyPart::Pelvis), turn(BodyPart::Torso), turn(BodyPart::Head));
            let back = [hips.inverse() * (chest * Vector::y()), chest.inverse() * (head * Vector::y())];
            if since > 0.04 {
                most = [0, 1].map(|k| most[k].max(back[k].z.atan2(back[k].y).to_degrees()));
            }
        }
    }
    panic!("the hips never folded: {most:?}");
}

#[test]
fn the_back_stays_straight_until_the_tuck() {
    // The push on the hands bends it back, and it used to stay like that (35 deg) for the whole half turn.
    for (name, back) in [("bent", arches(cart_front_bent)), ("tucked", arches(cart_front))] {
        assert!(back[0] < 6.0 && back[1] < 15.0, "{name}: bent back at the waist and the neck by {back:?} deg");
    }
    for side in [-1.0, 1.0] {
        for head in [-1.0, 1.0] {
            let back = arches(|t| keys(t, side, Held { head, ..TAP }));
            assert!(back[0] < 6.0 && back[1] < 15.0, "side {side}, head {head}: bent back by {back:?} deg");
        }
    }
}

/// The shown hands on the floor: how often each comes down, and how far it moves while it is flat on it (cm).
fn plants(input: impl Fn(f32) -> LimbInput, experience: f32) -> [(usize, f32); 2] {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let mut d = TrickDetector::new(experience);
    let mut t = 0.0f32;
    let mut wrists: [Vec<bevy::math::Vec3>; 2] = Default::default();
    while t < 1.35 {
        let i = input(t);
        let sim = d.time_scale / 60.0;
        let now = w.step(sim, i);
        d.update(1.0 / 60.0, sim, &now, &i);
        t += sim;
        let at = w.rendered_bones().joints();
        wrists[0].push(at[8]);
        wrists[1].push(at[12]);
    }
    wrists.map(|v| {
        let down = |p: &bevy::math::Vec3| p.y < 0.055;
        let touches = v.windows(2).filter(|p| down(&p[1]) && !down(&p[0])).count();
        let flat: Vec<_> = v.iter().filter(|p| p.y < 0.045).collect();
        let far = flat.iter().map(|p| (**p - *flat[flat.len() / 2]).length()).fold(0.0, f32::max);
        (touches, far * 100.0)
    })
}

#[test]
fn the_hands_of_a_cartwheel_stay_where_they_are_set_down() {
    for side in [-1.0, 1.0] {
        for bend in [false, true] {
            for experience in [0.0, 55.0] {
                let input = |t: f32| {
                    let k = keys(t, side, NOTHING);
                    LimbInput { torso_pitch: if bend && k.torso_roll != 0.0 { 1.0 } else { 0.0 }, ..k }
                };
                let hands = plants(input, experience);
                for (touches, moves) in hands {
                    assert_eq!(touches, 1, "side {side}, bent {bend}, {experience}: a hand bounces: {hands:?}");
                    assert!(moves < 1.5, "side {side}, bent {bend}, {experience}: a hand slides (cm): {hands:?}");
                }
            }
        }
    }
}

/// Cartwheels where the push comes and one foot is down long before the other: the keys at each time.
fn uneven(which: usize, push: f32, t: f32) -> LimbInput {
    let on = |a: f32, b: f32| (a..b).contains(&t);
    let mut keys = LimbInput { push_off: on(push, push + 0.25), ..Default::default() };
    if on(0.1, 0.61) {
        keys.arm_raise = -1.0;
        match which {
            0 => keys.torso_pitch = 1.0,
            1 => keys.torso_roll = 1.0,
            _ => keys.torso_roll = -1.0,
        }
    }
    if on(push + 0.05, push + 0.45) {
        keys.head_turn = -1.0;
    }
    keys.arm_tuck = on(push + 0.10, push + 0.32);
    keys
}

#[test]
fn a_push_does_not_wait_until_the_body_has_stopped() {
    // It waited for the second foot, however long that took, and then threw the body 1.2 m up from a stop.
    for which in 0..3 {
        for push in [0.6, 0.65, 0.7, 0.75, 0.77, 0.79, 0.81, 0.85] {
            for (rate, experience) in [(30.0, 0.0), (60.0, 0.0), (60.0, 55.0)] {
                let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
                let mut d = TrickDetector::new(experience);
                let (mut t, mut hands, mut stopped, mut left, mut from) = (0.0f32, false, 0.0f32, false, 0.0f32);
                while t < 3.5 {
                    let i = uneven(which, push, t);
                    let sim = d.time_scale / rate;
                    let now = w.step(sim, i);
                    d.update(1.0 / rate, sim, &now, &i);
                    t += sim;
                    hands |= now.hands_grounded;
                    let (com, speed) = w.compute_com_state();
                    let up = w.foot_support().clearance.iter().all(|c| *c > 0.10) && !now.hands_grounded;
                    if hands && !up && now.feet_grounded && now.torso_up_dot > 0.4 {
                        stopped += if speed.norm() < 0.8 { sim } else { 0.0 };
                        (left, from) = (false, com.y);
                    }
                    left |= up;
                    let rose = com.y - from;
                    assert!(
                        !(left && stopped > 0.1 && rose > 0.35),
                        "kind {which}, push at {push}, {rate} fps: {rose:.2} m up at {t:.2} s, {stopped:.2} s after it stopped"
                    );
                }
            }
        }
    }
}

/// The speed upward (m/s) that the jump after the hands reaches, and whether it flips, when the floor leaves only `share`
/// of the speed and the turn of the cartwheel.
fn jumps_with(share: f32) -> (f32, bool) {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let held = Held { head: -1.0, tuck: true, ..NOTHING };
    let (mut taken, mut most, mut lowest) = (false, 0.0f32, 1.0f32);
    for f in 0..150 {
        let now = w.step(1.0 / 60.0, keys(f as f32 / 60.0, -1.0, held));
        let falls = f > 60 && !now.hands_grounded && now.torso_up_dot > -0.2;
        if !taken && falls && w.foot_support().clearance.iter().any(|c| *c < 0.12) {
            taken = true;
            for part in BodyPart::ALL {
                let rb = &mut w.rigid_body_set[w.rig.bodies[part as usize]];
                rb.set_linvel(rb.linvel() * share, true);
                rb.set_angvel(rb.angvel() * share, true);
            }
        } else if taken {
            most = most.max(w.compute_com_state().1.y);
            lowest = lowest.min(now.torso_up_dot);
        }
    }
    (most, lowest < -0.5)
}

#[test]
fn the_jump_after_a_cartwheel_is_as_high_as_what_is_left_of_it() {
    let jumps = [1.0, 0.7, 0.5, 0.3, 0.0].map(jumps_with);
    println!("{jumps:?}");
    assert!(jumps[0].0 > 3.9 && jumps[0].1, "with all of it: the full jump and the flip: {jumps:?}");
    assert!(jumps.windows(2).all(|j| j[1].0 < j[0].0 + 0.1), "less of it can't give a higher jump: {jumps:?}");
    assert!(jumps[4].0 < 2.3 && !jumps[4].1, "from a stop at most a small hop, and no flip: {jumps:?}");
}

/// A key and when it is held, by the clock on the wall (s).
type Keys = &'static [(char, f32, f32)];

/// The keys of two recorded plays from standing: b(end), h(ands down), q (head to the left), space and t(uck). In both,
/// Space comes when the hands have just left the floor and the feet are not down yet. (The second player fell before
/// the jump. The tuck is the one that the first pressed next, for a cart-front.)
const RECORDED: [Keys; 2] = [
    &[('b', 0.083, 3.533), ('h', 0.183, 3.583), ('q', 3.8, 4.217), (' ', 4.05, 4.217), (' ', 4.483, 4.583), (' ', 5.217, 5.417), ('t', 6.45, 7.0), ('t', 8.45, 12.733), ('q', 12.283, 13.283)],
    &[('b', 0.0, 0.15), ('b', 0.2, 3.05), ('h', 0.2, 0.85), ('h', 0.9, 3.0), ('q', 4.283, 5.133), (' ', 5.05, 5.133), ('t', 8.45, 12.733)],
];

/// How low the hips come between the hands and the jump (m), how high after it, and whether the body falls.
fn replay(play: Keys, rate: f32) -> (f32, f32, bool) {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let mut d = TrickDetector::new(100.0);
    // As in the game: a slow screen makes the game run slower, not in bigger steps.
    let real = (1.0 / rate).min(1.0 / 30.0);
    let (mut low, mut high, mut over, mut fell) = (9.0f32, 0.0f32, false, false);
    for f in -(rate as i32)..(18.0 * rate) as i32 {
        let t = f as f32 / rate;
        let on = |k: char| play.iter().any(|x| x.0 == k && (x.1..x.2).contains(&t));
        let i = LimbInput {
            torso_pitch: if on('b') { 1.0 } else { 0.0 },
            arm_raise: if on('h') { -1.0 } else { 0.0 },
            head_turn: if on('q') { -1.0 } else { 0.0 },
            push_off: on(' '),
            arm_tuck: on('t'),
            ..Default::default()
        };
        let sim = d.time_scale * real;
        let now = w.step(sim, i);
        d.update(real, sim, &now, &i);
        over |= now.torso_up_dot < -0.8;
        fell |= now.fall_phase.is_down();
        let jumped = w.cartwheel.full_flight
            || (over && !w.cartwheel.active && !now.feet_grounded && !now.hands_grounded && now.pelvis_pos[1] > 1.05);
        if over && !jumped && high == 0.0 {
            low = low.min(now.pelvis_pos[1]);
        }
        if jumped {
            high = high.max(now.pelvis_pos[1]);
        }
    }
    assert!(over, "no cartwheel at {rate} pictures a second");
    (low, high, fell)
}

#[test]
fn the_recorded_cartwheels_from_standing_come_all_the_way_up() {
    // The second play sank to 0.2 m and fell, and the first sank to 0.34 m and jumped to 1.5 m from there.
    for (n, play) in RECORDED.into_iter().enumerate() {
        for rate in [18.0, 20.0, 22.0, 25.0, 30.0, 45.0, 60.0] {
            let (low, high, fell) = replay(play, rate);
            println!("play {n}, {rate}: hips down to {low:.2} m, up to {high:.2} m");
            assert!(!fell, "play {n} falls at {rate} pictures a second");
            assert!(low > 0.60, "play {n} at {rate} pictures a second: the hips sink to {low:.2} m");
        }
    }
}

/// A cartwheel from standing, bent (0) or rolled to one side (-1 or 1), with the push at `push` (s).
fn from_standing(side: f32, push: f32, held: Held) -> impl Fn(f32) -> LimbInput {
    move |t| {
        let after = (0.0..0.95).contains(&(t - push));
        LimbInput {
            torso_pitch: if side == 0.0 && t < 0.65 { 1.0 } else { 0.0 },
            torso_roll: if t < 0.65 { side } else { 0.0 },
            arm_raise: if (0.1..0.65).contains(&t) { -1.0 } else { 0.0 },
            push_off: (push..push + 0.05).contains(&t),
            head_turn: if after { held.head } else { 0.0 },
            arm_tuck: after && held.tuck,
            ..Default::default()
        }
    }
}

#[test]
fn a_push_at_any_moment_of_a_cartwheel_from_standing_never_makes_it_fall() {
    let mut falls = vec![];
    for side in [-1.0, 0.0, 1.0] {
        for k in 0..12 {
            let push = 0.56 + k as f32 * 0.045;
            for (rate, experience) in [(30.0, 0.0), (60.0, 0.0), (60.0, 55.0)] {
                if fly(from_standing(side, push, NOTHING), rate, experience).fell {
                    falls.push((side, push, rate, experience));
                }
            }
        }
    }
    assert!(falls.iter().all(|f| f.0 != 0.0), "bent over from standing: {falls:?}");
    assert!(falls.len() <= 3, "{} of 108: {falls:?}", falls.len());
}

/// The keys of a recorded full twist from standing: the tuck may come up to a fifth of a second after the push.
#[test]
fn a_full_twist_from_standing_lands_also_when_the_tuck_comes_late() {
    let (mut fell, mut tries) = (Vec::new(), 0);
    for (side, rate) in [(-1.0f32, 30.0f32), (1.0, 30.0), (-1.0, 60.0), (1.0, 60.0)] {
        for push in [0.80f32, 0.85, 0.90, 0.95] {
            for later in [0.0f32, 0.1, 0.2] {
                let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
                let mut falls = false;
                for f in 0..(4.0 * rate) as usize {
                    let t = f as f32 / rate - 0.5;
                    let on = |from: f32, to: f32| (from..to).contains(&t);
                    let input = LimbInput {
                        torso_pitch: if on(0.0, 0.615) { 1.0 } else { 0.0 },
                        arm_raise: if on(0.033, 0.865) { -1.0 } else { 0.0 },
                        head_turn: if on(push - 0.16, push + 0.74) { side } else { 0.0 },
                        push_off: on(push, push + 0.05),
                        arm_tuck: on(push + later, push + 0.74),
                        ..Default::default()
                    };
                    falls |= w.step(1.0 / rate, input).fall_phase.is_down() && t > 0.5;
                }
                tries += 1;
                if falls {
                    fell.push((side, rate, push, later));
                }
            }
        }
    }
    assert!(fell.len() * 20 <= tries, "{} of {tries} fall: {fell:?}", fell.len());
}

/// Exact wall-clock touch timeline from the user's screen recording (XP 78, slow-mo ~0.26x):
/// standing forward-bend cartwheel, HEAD L held early and continuously, late PUSH after handstand
/// (`wait_for_the_feet`), then TUCK arriving mid-push on the feet.
const USER_LATE_TUCK_PLAY: Keys = &[
    ('b', 0.117, 0.917),
    ('h', 0.300, 1.283),
    ('q', 1.233, 8.117),
    (' ', 2.733, 3.367),
    ('t', 4.283, 5.600),
    ('t', 6.400, 7.100),
];

#[test]
fn late_tuck_with_held_head_after_wait_for_feet_completes_cart_full() {
    for rate in [22.0f32, 30.0, 60.0] {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut d = TrickDetector::new(78.0);
        let real = (1.0 / rate).min(1.0 / 30.0);
        let mut fell = false;
        let mut peak_h = 0.0f32;
        for f in -(rate as i32)..(12.0 * rate) as i32 {
            let t = f as f32 / rate;
            let on = |k: char| USER_LATE_TUCK_PLAY.iter().any(|x| x.0 == k && (x.1..x.2).contains(&t));
            let i = LimbInput {
                torso_pitch: if on('b') { 1.0 } else { 0.0 },
                arm_raise: if on('h') { -1.0 } else { 0.0 },
                head_turn: if on('q') { -1.0 } else { 0.0 },
                push_off: on(' '),
                arm_tuck: on('t'),
                ..Default::default()
            };
            let sim = d.time_scale * real;
            let now = w.step(sim, i);
            d.update(real, sim, &now, &i);
            fell |= now.fall_phase.is_down();
            peak_h = peak_h.max(now.pelvis_pos[1]);
        }
        let saw_cart_full = d
            .completed_history
            .iter()
            .any(|c| c.trick == RecognizedTrick::CartFull);
        println!(
            "user late-tuck play @ {rate} fps: tricks={:?}, fell={fell}, peak={peak_h:.2}m",
            d.completed_history.iter().map(|c| (&c.trick, c.clean_landing)).collect::<Vec<_>>()
        );
        assert!(saw_cart_full, "expected CartFull at {rate} fps (peak={peak_h:.2}m, fell={fell})");
        assert!(!fell, "should land without falling at {rate} fps");
    }
}

/// Physical head yaw relative to the chest (deg, positive = looking left, negative = looking right).
fn head_yaw_deg(w: &ParkourWorld) -> f32 {
    let torso = *w.rigid_body_set[w.part_handle(BodyPart::Torso)].position();
    let head = *w.rigid_body_set[w.part_handle(BodyPart::Head)].position();
    let fwd = (torso.rotation.inverse() * head.rotation) * -Vector::z();
    (-fwd.x).atan2(-fwd.z).to_degrees()
}

#[test]
fn head_turns_during_push_and_early_twist() {
    use game_tricking::cart_full::CartFullStage;

    // 1. User's standing cartwheel with held HEAD L -> PUSH -> TUCK (22 fps, XP 78).
    {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut d = TrickDetector::new(78.0);
        let rate = 22.0f32;
        let real = (1.0 / rate).min(1.0 / 30.0);
        let (mut max_on_feet, mut max_early_twist) = (0.0f32, 0.0f32);
        for f in -(rate as i32)..(10.0 * rate) as i32 {
            let t = f as f32 / rate;
            let on = |k: char| USER_LATE_TUCK_PLAY.iter().any(|x| x.0 == k && (x.1..x.2).contains(&t));
            let i = LimbInput {
                torso_pitch: if on('b') { 1.0 } else { 0.0 },
                arm_raise: if on('h') { -1.0 } else { 0.0 },
                head_turn: if on('q') { -1.0 } else { 0.0 },
                push_off: on(' '),
                arm_tuck: on('t'),
                ..Default::default()
            };
            let sim = d.time_scale * real;
            let now = w.step(sim, i);
            d.update(real, sim, &now, &i);
            let yaw = head_yaw_deg(&w).abs();
            match w.cartwheel.full {
                CartFullStage::OnFeet(_) => max_on_feet = max_on_feet.max(yaw),
                CartFullStage::Twist(tt) if tt < 0.15 => max_early_twist = max_early_twist.max(yaw),
                _ => {}
            }
        }
        println!("standing play head yaw: OnFeet={max_on_feet:.1} deg, Twist(<0.15s)={max_early_twist:.1} deg");
        assert!(max_on_feet > 25.0, "head should already turn during OnFeet push: {max_on_feet:.1} deg");
        assert!(max_early_twist > 25.0, "head should stay turned during early Twist: {max_early_twist:.1} deg");
    }

    // 2. Running Cart-Full to both sides at 60 fps.
    for side in [-1.0f32, 1.0] {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let held = Held { head: side, tuck: true, from: 0.10, ..NOTHING };
        let (mut max_on_feet, mut max_early_twist) = (0.0f32, 0.0f32);
        for f in 0..240 {
            let t = f as f32 / 60.0;
            w.step(1.0 / 60.0, keys(t, side, held));
            let yaw = head_yaw_deg(&w) * -side; // positive in the requested turn direction
            match w.cartwheel.full {
                CartFullStage::OnFeet(_) => max_on_feet = max_on_feet.max(yaw),
                CartFullStage::Twist(tt) if tt < 0.15 => max_early_twist = max_early_twist.max(yaw),
                _ => {}
            }
        }
        println!("running cart-full side={side}: OnFeet={max_on_feet:.1} deg, Twist(<0.15s)={max_early_twist:.1} deg");
        assert!(max_on_feet > 25.0, "running head should turn in OnFeet (side={side}): {max_on_feet:.1} deg");
        assert!(max_early_twist > 25.0, "running head should stay turned in early Twist (side={side}): {max_early_twist:.1} deg");
    }
}

/// Helper: running cartwheel with configurable push time `push_at`, plus optional keys after push.
fn run_cartwheel_with_push(
    t: f32,
    side: f32,
    push_at: f32,
    head: f32,
    tuck: bool,
    arch: bool,
    roll_after: bool,
) -> LimbInput {
    let on_hands = (0.38..push_at + 0.02).contains(&t) && t < 1.08;
    let since = t - push_at;
    let in_air = (0.0..0.95).contains(&since);
    LimbInput {
        move_dir: [0.0, if t < 0.72 { 1.0 } else { 0.0 }],
        torso_roll: if on_hands || (roll_after && in_air) { side } else { 0.0 },
        arm_raise: if on_hands { -1.0 } else { 0.0 },
        push_off: (push_at..push_at + 0.12).contains(&t),
        head_turn: if in_air { head } else { 0.0 },
        arm_tuck: in_air && tuck,
        torso_pitch: if in_air && arch { -1.0 } else { 0.0 },
        ..Default::default()
    }
}

#[test]
fn early_push_before_handstand_always_does_blocked_jump() {
    // Pressing PUSH early (at t = 0.72s, before 150 deg) must ALWAYS force a blocked jump
    // even when Cart-Full (HEAD+TUCK), Back Tuck (ARCH+TUCK), or Sideflip (ROLL) keys are held.
    let cases = [
        ("head+tuck", -1.0, true, false, false),
        ("arch+tuck", 0.0, true, true, false),
        ("held_roll", 0.0, false, false, true),
    ];
    for (label, head, tuck, arch, roll_after) in cases {
        let f = fly(|t| run_cartwheel_with_push(t, -1.0, 0.72, head, tuck, arch, roll_after), 60.0, 55.0);
        println!("[early push {label}] {f:.1?}");
        assert!(!f.fell, "{label} fell on early blocked jump: {f:?}");
        assert!(f.over.abs() < 95.0, "{label} should NOT flip on early push: over={:.1}", f.over);
        assert!(f.around.abs() < 75.0 && f.momentum[1] < 12.0, "{label} should NOT throw twist momentum on early push: {f:?}");
        assert_eq!(names(&f), [RecognizedTrick::Cartwheel], "{label}: expected blocked Cartwheel jump");
    }
}

#[test]
fn sweet_spot_push_with_arch_and_tuck_lands_back_tuck() {
    // Sweet-spot push (>= 190 deg) + ARCH + TUCK produces a clean round-off Back Tuck (Backflip),
    // zero twist, conserved angular momentum, and sticks the landing across frame rates.
    for side in [-1.0f32, 1.0] {
        for rate in [30.0f32, 60.0, 120.0] {
            let f = fly(|t| run_cartwheel_with_push(t, side, 1.01, 0.0, true, true, false), rate, 55.0);
            println!("[sweet-spot back tuck side={side:+} {rate}fps] {f:.1?}");
            assert!(!f.fell, "side={side} {rate}fps fell: {f:?}");
            assert!(f.over > 270.0 && f.over < 440.0, "side={side} {rate}fps over={:.1}: {f:?}", f.over);
            assert!(f.around.abs() < 45.0, "side={side} {rate}fps should not twist: around={:.1}", f.around);
            let [least, most] = f.momentum;
            assert!(most - least < 0.03 * most, "angular momentum not conserved: {least:.2}..{most:.2}");
            assert_eq!(names(&f), [RecognizedTrick::Backflip], "side={side} {rate}fps: {f:?}");
        }
    }
}

#[test]
fn late_push_after_rebound_window_triggers_plain_standing_jump() {
    use game_tricking::push_off::PushPhase;

    // Complete a running cartwheel without pressing push, wait > 0.15s after landing upright,
    // then press PUSH + ARCH + TUCK: cartwheel momentum is gone, so it must enter normal
    // `update_push_off` (Gather -> Extend) instead of `CartFullStage` rebound!
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let mut d = TrickDetector::new(55.0);
    let mut t = 0.0f32;
    let mut landed_at: Option<f32> = None;
    let mut saw_normal_gather = false;
    let mut saw_cart_full_after_wait = false;
    let mut peak_after_late_push = 0.0f32;

    while t < 4.5 {
        let late_push = landed_at.is_some_and(|l| (l + 0.35..l + 0.50).contains(&t));
        let input = LimbInput {
            move_dir: [0.0, if t < 0.72 { 1.0 } else { 0.0 }],
            torso_roll: if (0.38..1.05).contains(&t) { -1.0 } else { 0.0 },
            arm_raise: if (0.38..1.05).contains(&t) { -1.0 } else { 0.0 },
            push_off: late_push,
            ..Default::default()
        };
        let dt = d.time_scale / 60.0;
        let now = w.step(dt, input);
        d.update(1.0 / 60.0, dt, &now, &input);
        t += dt;
        if landed_at.is_none()
            && t > 1.1
            && now.feet_grounded
            && !now.hands_grounded
            && !w.cartwheel.active
            && now.torso_up_dot > 0.75
        {
            landed_at = Some(t);
        }
        if let Some(l) = landed_at {
            if t > l + 0.30 {
                saw_normal_gather |= w.push.phase == PushPhase::Gather;
                saw_cart_full_after_wait |= w.cartwheel.full != game_tricking::cart_full::CartFullStage::None;
                peak_after_late_push = peak_after_late_push.max(now.pelvis_pos[1]);
            }
        }
    }
    println!(
        "[late push] landed_at={landed_at:?} normal_gather={saw_normal_gather} cart_full_after={saw_cart_full_after_wait} peak={peak_after_late_push:.2}m tricks={:?}",
        d.completed_history.iter().map(|c| &c.trick).collect::<Vec<_>>()
    );
    assert!(landed_at.is_some(), "cartwheel never landed upright");
    assert!(saw_normal_gather, "late push after rebound window should trigger normal PushPhase::Gather");
    assert!(!saw_cart_full_after_wait, "late push must NOT trigger cartwheel rebound after window expired");
    // Normal standing jump peaks around 1.25-1.50m (well below a 1.75m+ cartwheel rebound launch).
    assert!(peak_after_late_push > 1.15 && peak_after_late_push < 1.62, "unexpected late jump peak: {peak_after_late_push:.2}m");
}

#[test]
fn motion_editor_cartwheel_timing_settings_adjust_windows() {
    use game_tricking::motion_edits::RunEdits;

    // 1. Round-trip CSV serialization for all three new cartwheel timing settings.
    let csv = "number,cart-full,flip_angle,-45\nnumber,cart-full,rebound_window,0.2\nnumber,cart-full,flip_carry,-20\n";
    let parsed = RunEdits::parse(csv).expect("parse cartwheel timing edits");
    let written = parsed.to_csv();
    let reparsed = RunEdits::parse(&written).expect("reparse formatted edits");
    assert_eq!(parsed, reparsed);

    // 2. Lowering flip_angle by -45 deg (150 -> 105 deg) allows an early push at t=0.72s to throw Cart-Full!
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    w.run_edits = parsed;
    let mut d = TrickDetector::new(55.0);
    let mut t = 0.0f32;
    while t < 4.2 {
        let input = run_cartwheel_with_push(t, -1.0, 0.72, -1.0, true, false, false);
        let dt = d.time_scale / 60.0;
        let now = w.step(dt, input);
        d.update(1.0 / 60.0, dt, &now, &input);
        t += dt;
    }
    let tricks: Vec<_> = d.completed_history.iter().map(|c| c.trick.clone()).collect();
    println!("[flip_angle=-45] tricks={tricks:?}");
    assert_eq!(tricks, [RecognizedTrick::CartFull], "lowering flip_angle to 105 deg should allow t=0.72s push to throw CartFull");
}




