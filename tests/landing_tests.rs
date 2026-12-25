//! Landings (`src/balance.rs`): stable ones carry on, shaky ones are fought for with the legs, lost
//! ones fall straight away, and nothing but a get up stands a fallen body up.

use game_tricking::{
    falling::FallPhase,
    physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry},
};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

/// Drops the standing body onto its feet: height of the pelvis, tilt forward and to the side (rad),
/// velocity and spin.
fn drop_on_feet(height: f32, tilt: [f32; 2], vel: [f32; 3], spin: [f32; 3]) -> ParkourWorld {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    for _ in 0..20 {
        w.step(DT, LimbInput::default());
    }
    w.launch_body(
        vector![0.0, height, 0.0],
        Rotation::from_euler_angles(-tilt[0], 0.0, tilt[1]),
        Vector::from(vel),
        Vector::from(spin),
    );
    w
}

fn com(w: &ParkourWorld) -> (Vector<Real>, Vector<Real>) {
    let (mut p, mut v, mut m) = (Vector::zeros(), Vector::zeros(), 0.0);
    for part in BodyPart::ALL {
        let rb = &w.rigid_body_set[w.part_handle(part)];
        p += rb.center_of_mass().coords * rb.mass();
        v += rb.linvel() * rb.mass();
        m += rb.mass();
    }
    (p / m, v / m)
}

fn lowest_foot(w: &ParkourWorld) -> f32 {
    [BodyPart::LeftShin, BodyPart::RightShin]
        .map(|p| w.distal_point(p, vector![0.0, -0.24, 0.0]).y)
        .into_iter()
        .fold(f32::MAX, f32::min)
}

fn standing(t: &PhysicsTelemetry) -> bool {
    t.fall_phase == FallPhase::None && t.torso_up_dot > 0.95 && t.pelvis_pos[1] - t.ground_y > 0.82
}

#[test]
fn falling_never_starts_on_the_way_up() {
    type Script = fn(f32) -> LimbInput;
    let scripts: [(&str, Script); 6] = [
        ("jump", |t| LimbInput { push_off: (0.3..0.45).contains(&t), ..Default::default() }),
        ("running jump", |t| LimbInput {
            move_dir: [0.0, 1.0],
            push_off: (0.6..0.75).contains(&t),
            ..Default::default()
        }),
        ("backflip", |t| LimbInput {
            torso_pitch: if t < 1.2 { -1.0 } else { 0.0 },
            arm_raise: if t < 0.14 { 1.0 } else { 0.0 },
            push_off: t < 0.14,
            arm_tuck: (0.14..1.2).contains(&t),
            ..Default::default()
        }),
        ("frontflip, never opened", |t| LimbInput {
            move_dir: [0.0, if t < 0.54 { 1.0 } else { 0.0 }],
            torso_pitch: if t > 0.4 { 1.0 } else { 0.0 },
            push_off: (0.4..0.54).contains(&t),
            arm_tuck: t > 0.54,
            ..Default::default()
        }),
        ("sideways push without a plan", |t| LimbInput {
            torso_roll: 1.0,
            push_off: (0.3..0.5).contains(&t),
            ..Default::default()
        }),
        ("twist thrown off balance", |t| LimbInput {
            move_dir: [0.0, if t < 0.5 { 1.0 } else { 0.0 }],
            torso_pitch: if t > 0.4 { 0.8 } else { 0.0 },
            head_turn: if t > 0.4 { -1.0 } else { 0.0 },
            push_off: (0.4..0.55).contains(&t),
            ..Default::default()
        }),
    ];
    for (name, script) in scripts {
        for experience in [0.0, 55.0, 100.0] {
            let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
            w.experience = experience;
            let (mut last, mut peak) = (FallPhase::None, 0.0_f32);
            for f in 0..200 {
                let rising = com(&w).1.y > 0.05;
                let t = w.step(DT, script(f as f32 * DT));
                peak = peak.max(t.pelvis_pos[1]);
                if t.fall_phase != FallPhase::None && last == FallPhase::None {
                    assert!(!rising, "{name}, experience {experience}: fall mode while rising at {f}");
                }
                last = t.fall_phase;
                if t.fall_phase.is_down() {
                    break;
                }
            }
            assert!(peak > 1.05, "{name}: must leave the floor ({peak:.2} m)");
        }
    }
}

#[test]
fn plain_jumps_never_fall_or_stumble() {
    for (start, stop) in [(0.3, 0.0), (0.7, 0.8), (0.8, 3.0), (0.9, 0.9)] {
        for experience in [0.0, 100.0] {
            let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
            w.experience = experience;
            for f in 0..220 {
                let t = f as f32 * DT;
                let t = w.step(DT, LimbInput {
                    move_dir: [0.0, if t < stop { 1.0 } else { 0.0 }],
                    push_off: (start..start + 0.12).contains(&t),
                    ..Default::default()
                });
                assert_eq!(t.fall_phase, FallPhase::None, "jump at {start}, frame {f}");
            }
        }
    }
}

/// How long before the impact instinct takes over in a fall from high up.
#[test]
fn experience_keeps_the_head_cool() {
    let notice = |experience: f32| {
        let mut w = drop_on_feet(4.5, [0.9, 0.0], [0.0, 1.0, 0.0], [-1.5, 0.0, 0.0]);
        w.experience = experience;
        let mut started = None;
        for f in 0..240 {
            let t = w.step(DT, LimbInput::default());
            if t.fall_phase != FallPhase::None && started.is_none() {
                started = Some(f);
                assert!(com(&w).1.y < -0.9, "only once really coming down");
            }
            if t.fall_phase == FallPhase::Limp {
                return (f - started.unwrap()) as f32 * DT;
            }
        }
        panic!("must hit the floor");
    };
    let (novice, trained) = (notice(0.0), notice(100.0));
    println!("[notice] novice {novice:.2} s, trained {trained:.2} s before the impact");
    assert!(novice > trained + 0.1);
}

#[test]
fn an_unstable_landing_falls_at_once_and_stays_down() {
    for (name, tilt, vel) in [
        ("far forward", [1.05, 0.0], [0.0, -2.5, -1.0]),
        ("far back", [-1.0, 0.0], [0.0, -2.5, 1.0]),
        ("far to the side", [0.0, 1.0], [-1.0, -2.5, 0.0]),
        ("feet left behind", [0.85, 0.0], [0.0, -3.0, -2.2]),
    ] {
        let mut w = drop_on_feet(1.15, tilt, vel, [0.0; 3]);
        let mut touched = None;
        let mut down = None;
        let mut up_after = 0.0_f32;
        for f in 0..300 {
            let t = w.step(DT, LimbInput::default());
            if touched.is_none() && lowest_foot(&w) < 0.05 {
                touched = Some(f);
            }
            if let Some(at) = touched {
                assert!(
                    f < at + 6 || matches!(t.fall_phase, FallPhase::Bracing | FallPhase::Limp),
                    "{name}: {:?} {} frames after touchdown",
                    t.fall_phase,
                    f - at
                );
            }
            if t.fall_phase == FallPhase::Limp && down.is_none() {
                down = Some(f);
            }
            // From the moment the landing is lost, nothing outside the body holds or lifts it.
            if matches!(t.fall_phase, FallPhase::Bracing | FallPhase::Limp) {
                assert_eq!(w.ground_assist_force, [0.0; 3], "{name}: support at frame {f}");
            }
            if down.is_some_and(|d| f > d + 40) {
                up_after = up_after.max(t.pelvis_pos[1] - t.ground_y);
            }
        }
        let down = down.unwrap_or_else(|| panic!("{name}: must end on the floor"));
        println!("[lost] {name}: on the floor {:.2} s after touchdown", (down - touched.unwrap()) as f32 * DT);
        assert!(down < touched.unwrap() + 70, "{name}: hovers");
        assert!(up_after < 0.40, "{name}: raised to {up_after:.2} m without a get up");
        // Only the get up brings it back.
        for _ in 0..500 {
            w.step(DT, LimbInput { get_up: true, ..Default::default() });
        }
        assert!(standing(&w.compute_telemetry()), "{name}: get up must work");
    }
}

#[test]
fn a_shaky_landing_is_saved_by_the_legs() {
    let (mut saved, mut stepped) = (0, 0);
    let cases = [
        ("tipping forward", [0.20, 0.0], [0.0, -1.0, -1.6], [0.0; 3]),
        ("tipping back", [-0.20, 0.0], [0.0, -1.0, 0.9], [0.0; 3]),
        ("tipping left", [0.0, 0.15], [-0.9, -1.0, 0.0], [0.0; 3]),
        ("tipping right", [0.0, -0.15], [0.9, -1.0, 0.0], [0.0; 3]),
        ("rotation left over", [0.2, 0.0], [0.0, -2.0, -0.8], [-2.5, 0.0, 0.0]),
        ("drifting sideways", [0.05, 0.05], [-1.4, -1.5, 0.0], [0.0; 3]),
    ];
    for (name, tilt, vel, spin) in cases {
        let mut w = drop_on_feet(1.6, tilt, vel, spin);
        let (mut fought, mut steps, mut fell) = (0, 0, false);
        for f in 0..240 {
            let t = w.step(DT, LimbInput::default());
            fell |= t.fall_phase.is_down();
            if t.fall_phase != FallPhase::Recovering {
                continue;
            }
            fought += 1;
            steps = steps.max(w.recovery.steps);
            // Whatever pushes the body comes from the ground through a foot that stands on it.
            let [x, y, z] = w.ground_assist_force;
            assert!((0.0..=6000.0).contains(&y), "{name}: {y:.0} N at frame {f}");
            assert!(x.hypot(z) <= y * 1.01 + 1.0, "{name}: more grip than shoes have");
            assert!(y == 0.0 || lowest_foot(&w) < 0.12, "{name}: pushed with no foot on the floor");
        }
        let t = w.compute_telemetry();
        println!("[shaky] {name}: fought {:.2} s, {steps} steps, standing {}", fought as f32 * DT, standing(&t));
        assert!(fought > 0, "{name}: must be fought for");
        if standing(&t) && !fell {
            saved += 1;
            stepped += (steps > 0) as usize;
        }
    }
    assert!(stepped >= 3, "only {stepped} landings saved with a step");
    assert!(saved >= cases.len() - 1, "only {saved} of {} shaky landings saved", cases.len());
}

#[test]
fn coming_down_from_a_container_stays_on_the_feet() {
    for stick in [0.5, 0.75, 1.0] {
        for held in [true, false] {
            let mut w = ParkourWorld::new_at(vector![6.0, 2.44, -3.5]);
            let mut off = false;
            for f in 0..240 {
                off |= w.compute_telemetry().ground_y < 0.5;
                // Stops short of the column across the yard.
                let go = f < 170 && (held || !off);
                let t = w.step(DT, LimbInput { move_dir: [if go { -stick } else { 0.0 }, 0.0], ..Default::default() });
                assert!(!t.fall_phase.is_down(), "stick {stick}, held {held}: {:?} at frame {f}", t.fall_phase);
            }
            assert!(off && standing(&w.compute_telemetry()), "stick {stick}, held {held}: must end standing on the floor");
        }
    }
}
