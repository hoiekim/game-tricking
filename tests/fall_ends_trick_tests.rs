//! A fall ends whatever was under way. Nothing that was pressed or begun before it goes on once the body stands again.
use game_tricking::demo_scripts::{cart_front, DemoSequence, INVERSION_CASES};
use game_tricking::falling::FallPhase;
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;
/// A shove lasts this many frames.
const SHOVED: i32 = 14;

type Keys = Box<dyn Fn(f32, &PhysicsTelemetry) -> LimbInput + Send + Sync>;

/// A floor with nothing on it.
fn flat() -> ParkourWorld {
    ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0])
}

/// A shove toward one of four sides (0 to 3) that hardly anybody stays on their feet after.
fn shove(w: &mut ParkourWorld, side: i32) {
    let com = w.compute_com_state().0;
    let (z, x) = (side as f32 * std::f32::consts::FRAC_PI_2).sin_cos();
    let to = vector![x, 0.0, z];
    let spin = Vector::y().cross(&to) * 2.5;
    for part in BodyPart::ALL {
        let h = w.part_handle(part);
        let rb = &mut w.rigid_body_set[h];
        let r = rb.center_of_mass().coords - com;
        rb.set_linvel(rb.linvel() + spin.cross(&r) + to * 1.2, true);
        rb.set_angvel(rb.angvel() + spin, true);
    }
}

/// Plays the keys, shoves the body at `at` (s), lets it get up, and watches what it does then without any key: the
/// highest the hips go, and the longest time off the floor (s). None if it never fell.
fn after_a_fall(mut w: ParkourWorld, keys: &Keys, at: f32, side: i32) -> Option<(f32, f32)> {
    let mut now = w.compute_telemetry();
    let (mut fell, mut stands) = (false, None);
    let (mut hips, mut air, mut longest) = (0.0f32, 0.0f32, 0.0f32);
    for f in 0..1500 {
        let t = f as f32 * DT;
        if !fell && (0..SHOVED).contains(&(f - (at / DT) as i32)) {
            shove(&mut w, side);
        }
        let down = now.fall_phase.is_down();
        fell |= down;
        let input = match (fell, now.can_get_up) {
            (false, _) => keys(t, &now),
            (_, get_up) => LimbInput { get_up, ..Default::default() },
        };
        now = w.step(DT, input);
        if !fell && t > at + 3.0 {
            return None;
        }
        if fell && now.fall_phase == FallPhase::None {
            let since = *stands.get_or_insert(t);
            hips = hips.max(now.pelvis_pos[1] - now.ground_y);
            air = if now.feet_grounded { 0.0 } else { air + DT };
            longest = longest.max(air);
            if t > since + 3.0 {
                return Some((hips, longest));
            }
        } else if stands.is_some() && now.fall_phase.is_down() {
            return Some((9.0, 9.0));
        }
    }
    panic!("does not get up");
}

fn none_goes_on(name: &str, start: impl Fn() -> ParkourWorld + Sync, keys: Keys) {
    let shoves: Vec<(f32, i32)> = (8..72).map(|i| (i as f32 * 0.025, i / 2 % 4)).collect();
    let went: Vec<_> = std::thread::scope(|s| {
        let parts: Vec<_> = shoves
            .chunks(16)
            .map(|c| {
                let (start, keys) = (&start, &keys);
                s.spawn(move || c.iter().map(|&(at, side)| (at, after_a_fall(start(), keys, at, side))).collect::<Vec<_>>())
            })
            .collect();
        parts.into_iter().flat_map(|p| p.join().unwrap()).collect()
    });
    let fell = went.iter().filter(|w| w.1.is_some()).count();
    let bad: Vec<_> = went.iter().filter(|w| w.1.is_some_and(|(hips, air)| hips > 1.12 || air > 0.12)).collect();
    println!("[fall ends it] {name}: {fell} falls, goes on after {}: {bad:.2?}", bad.len());
    assert!(fell >= 20, "{name}: only {fell} falls");
    assert!(bad.is_empty(), "{name}: goes on after getting up: {bad:.2?}");
}

fn scripted(name: &'static str) {
    let case = INVERSION_CASES.iter().find(|c| c.name == name).unwrap();
    let script = case.script;
    none_goes_on(name, flat, Box::new(move |t, _| script(t)));
}

#[test]
fn cart_full() {
    none_goes_on("cart-full", flat, Box::new(|t, _| DemoSequence::CartFull.sample_input(t)));
}

#[test]
fn cart_front_too() {
    none_goes_on("cart-front", flat, Box::new(|t, _| cart_front(t)));
}

#[test]
fn cartwheel() {
    scripted("cartwheel");
}

#[test]
fn front_flip() {
    scripted("front_flip");
}

#[test]
fn back_flip() {
    scripted("back_flip");
}

#[test]
fn side_flip() {
    scripted("side_flip");
}

#[test]
fn corkscrew() {
    scripted("corkscrew");
}

#[test]
fn butterfly_twist() {
    scripted("b_twist");
}

#[test]
fn wall_kick_flip() {
    let keys = |t: f32, now: &PhysicsTelemetry| match t {
        t if t < 0.60 => LimbInput { move_dir: [-1.0, 0.0], ..Default::default() },
        t if t < 0.72 => LimbInput { move_dir: [-1.0, 0.0], push_off: true, ..Default::default() },
        t if t < 1.20 || now.feet_grounded => LimbInput::default(),
        t if t < 1.75 => LimbInput { torso_pitch: -1.0, push_off: t < 1.30, arm_tuck: t >= 1.30, ..Default::default() },
        _ => LimbInput::default(),
    };
    // (Clear of the crate at z = 1.4: who gets up on its edge steps off it, which isn't the kick going on.)
    none_goes_on("wall kick", || ParkourWorld::new_at(vector![-5.2, 0.94, 3.0]), Box::new(keys));
}
