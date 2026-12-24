//! Falls: emergency detection, impact, lying down and getting up (`src/falling.rs`).

use game_tricking::{
    demo_scripts::DemoSequence,
    falling::{get_up_delay, FallPhase},
    physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry},
};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

struct Drop {
    name: &'static str,
    height: f32,
    rot: [f32; 3],
    vel: [f32; 3],
    spin: [f32; 3],
    held: LimbInput,
}

fn drops() -> Vec<Drop> {
    let tuck = LimbInput { arm_tuck: true, ..Default::default() };
    let run = LimbInput { move_dir: [0.0, 1.0], ..Default::default() };
    let none = LimbInput::default();
    let d = |name, height, rot, vel, spin, held| Drop { name, height, rot, vel, spin, held };
    vec![
        d("backflip under-rotated", 1.9, [0.5, 0.0, 0.0], [0.0, 2.6, 0.8], [5.0, 0.0, 0.0], tuck),
        d("frontflip under-rotated", 1.9, [-0.5, 0.0, 0.0], [0.0, 2.6, -1.5], [-4.0, 0.0, 0.0], tuck),
        d("off-axis flip", 2.0, [0.0, 0.3, 0.7], [0.8, 2.4, 0.0], [1.0, 0.8, 4.2], tuck),
        d("trip off a ledge", 2.5, [-1.1, 0.0, 0.0], [0.0, 0.0, -2.6], [-3.0, 0.0, 0.0], run),
        d("flat on the back", 2.0, [1.5, 0.0, 0.0], [0.0; 3], [0.0; 3], none),
        d("flat on the front", 2.0, [-1.5, 0.0, 0.0], [0.0; 3], [0.0; 3], none),
        d("on the side", 2.0, [0.0, 0.0, 1.5], [0.0; 3], [0.0; 3], none),
        d("head first", 2.4, [-2.9, 0.0, 0.0], [0.0; 3], [0.0; 3], none),
        d("upright from 6 m", 6.0, [-0.05, 0.0, 0.0], [0.0, 0.0, -0.8], [0.0; 3], run),
    ]
}

fn start(d: &Drop) -> ParkourWorld {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    for _ in 0..10 {
        w.step(DT, LimbInput::default());
    }
    w.launch_body(
        vector![0.0, d.height, 0.0],
        Rotation::from_euler_angles(d.rot[0], d.rot[1], d.rot[2]),
        Vector::from(d.vel),
        Vector::from(d.spin),
    );
    w
}

/// Steps until `phase`, or panics after `limit` seconds.
fn run_until(w: &mut ParkourWorld, inp: LimbInput, phase: FallPhase, limit: f32, name: &str) -> PhysicsTelemetry {
    for _ in 0..(limit / DT) as usize {
        let t = w.step(DT, inp);
        if t.fall_phase == phase {
            return t;
        }
    }
    panic!("{name}: never reached {phase:?} within {limit} s");
}

fn lowest_part(w: &ParkourWorld) -> f32 {
    BodyPart::ALL
        .iter()
        .map(|&p| w.part_pose(p).translation[1])
        .fold(f32::MAX, f32::min)
}

fn fastest_part(w: &ParkourWorld) -> f32 {
    w.rig.bodies.iter().map(|&h| w.rigid_body_set[h].linvel().norm()).fold(0.0, f32::max)
}

#[test]
fn bad_landings_brace_then_go_limp_then_wait_for_get_up() {
    let mut reach = Vec::new();
    for d in drops() {
        let mut w = start(&d);
        let mut braced = 0.0;
        let mut t = w.step(DT, d.held);
        let mut elapsed = 0.0;
        let mut arms_down = 0.0;
        while t.fall_phase != FallPhase::Limp {
            arms_down = arm_toward_floor(&w);
            if t.fall_phase == FallPhase::Bracing {
                braced += DT;
            }
            assert!(elapsed < 2.0, "{}: never hit the ground", d.name);
            t = w.step(DT, d.held);
            elapsed += DT;
        }
        let impact = w.fall.impact_speed;
        reach.push((d.name, arms_down));
        assert!(braced > 0.05, "{}: no time bracing", d.name);

        // Everything mashed at once does nothing until get up unlocks.
        let mash = LimbInput {
            move_dir: [0.0, 1.0],
            head_turn: 1.0,
            torso_pitch: -1.0,
            arm_raise: 1.0,
            push_off: true,
            kick_left: true,
            get_up: true,
            ..Default::default()
        };
        let mut down = 0.0;
        while !t.can_get_up {
            t = w.step(DT, LimbInput { get_up: down < 0.9, ..mash });
            down += DT;
            assert_eq!(t.fall_phase, FallPhase::Limp, "{}: left the floor early", d.name);
            assert!(down < 2.1, "{}: get up never unlocked", d.name);
        }
        assert!((down - get_up_delay(impact)).abs() < 0.05, "{}: unlocked after {down}", d.name);
        assert!((0.95..=2.05).contains(&down));

        // Still nothing but get up works, however long the player waits.
        for _ in 0..120 {
            t = w.step(DT, LimbInput { get_up: false, ..mash });
        }
        println!(
            "[fall {:<24}] braced {braced:.2}s, impact {impact:.1} m/s, down {down:.2}s, pelvis {:.2} m, up {:.2}, fastest {:.2} m/s, lowest {:.3}",
            d.name, t.pelvis_pos[1], t.torso_up_dot, fastest_part(&w), lowest_part(&w)
        );
        assert!(t.can_get_up && t.fall_phase == FallPhase::Limp);
        assert!(t.pelvis_pos[1] < 0.30 && t.torso_up_dot.abs() < 0.6, "{}: not lying down", d.name);
        assert!(fastest_part(&w) < 0.45, "{}: still moving", d.name);
        assert!(lowest_part(&w) > 0.035, "{}: sank into the floor", d.name);

        // Get up, then normal control is back.
        w.step(DT, LimbInput { get_up: true, ..Default::default() });
        let t = run_until(&mut w, LimbInput::default(), FallPhase::None, 2.8, d.name);
        assert!(t.torso_up_dot > 0.9 && t.pelvis_pos[1] > 0.8, "{}: not standing", d.name);
        for _ in 0..90 {
            w.step(DT, LimbInput { move_dir: [0.0, 1.0], ..Default::default() });
        }
        let t = w.compute_telemetry();
        assert!(t.speed_horiz > 3.0 && t.torso_up_dot > 0.8, "{}: can't run after getting up", d.name);
    }
    println!("[arms toward the floor at impact] {reach:.2?}");
    // Nobody can reach straight behind the back, so only most falls get an arm down first.
    assert!(reach.iter().filter(|r| r.1 > 0.7).count() >= 6, "Arms must reach: {reach:?}");
}

/// How much the arm nearer to vertical points at the floor (1 = straight down).
fn arm_toward_floor(w: &ParkourWorld) -> f32 {
    [BodyPart::LeftUpperArm, BodyPart::RightUpperArm]
        .iter()
        .map(|&p| (w.rigid_body_set[w.part_handle(p)].rotation() * Vector::y()).y)
        .fold(-1.0, f32::max)
}

#[test]
fn instinct_opens_out_of_a_flip_without_outside_help() {
    let d = &drops()[0];
    let mut w = start(d);
    let run = |w: &mut ParkourWorld| run_until(w, d.held, FallPhase::Bracing, 1.0, d.name);
    run(&mut w);
    let l0 = w.compute_angular_momentum_com();
    let spread0 = w.measure_joint_angles().l_shoulder[2].abs();
    let mut spread = spread0;
    let mut l1 = l0;
    while w.fall.phase == FallPhase::Bracing {
        l1 = w.compute_angular_momentum_com();
        w.step(DT, d.held);
        spread = spread.max(w.measure_joint_angles().l_shoulder[2].abs());
    }
    println!("[cancel flip] L {:.1} -> {:.1}, shoulder spread {spread0:.2} -> {spread:.2}", l0.norm(), l1.norm());
    assert!(spread > spread0 + 0.4, "Arms must fly open");
    assert!((l1 - l0).norm() < 0.25 * l0.norm(), "Nothing outside the body may stop the rotation");
}

#[test]
fn body_parts_bounce_individually() {
    let d = &drops()[4];
    let mut w = start(d);
    run_until(&mut w, d.held, FallPhase::Limp, 1.0, d.name);
    let mut rise = [0.0_f32; 11];
    let mut opposite = 0;
    for _ in 0..60 {
        w.step(DT, LimbInput::default());
        let speeds: Vec<f32> =
            w.rig.bodies.iter().map(|&h| w.rigid_body_set[h].linvel().y).collect();
        for (r, &v) in rise.iter_mut().zip(&speeds) {
            *r = r.max(v);
        }
        if speeds.iter().any(|&v| v > 0.25) && speeds.iter().any(|&v| v < -0.25) {
            opposite += 1;
        }
    }
    println!("[bounce] peak upward speed {rise:.2?}, {opposite} frames with parts moving opposite ways");
    assert!(rise.iter().filter(|&&v| v > 0.25).count() >= 5, "Parts must bounce: {rise:?}");
    assert!(rise.iter().all(|&v| v < 5.0), "Bounce must stay slight: {rise:?}");
    assert!(opposite >= 5, "Parts must not bounce as one block ({opposite} frames)");
}

#[test]
fn good_landings_are_not_emergencies() {
    for seq in [DemoSequence::Corkscrew, DemoSequence::CartFull] {
        let mut w = ParkourWorld::new();
        for f in 0..200 {
            let t = w.step(DT, seq.sample_input(f as f32 * DT));
            assert_eq!(t.fall_phase, FallPhase::None, "{} at frame {f}", seq.name());
        }
    }
    // Walking off the 1.5 m container and landing on the feet.
    let mut w = ParkourWorld::new_at(vector![6.0, 2.44, -3.5]);
    for f in 0..180 {
        let mv = if f < 60 { -1.0 } else { 0.0 };
        let t = w.step(DT, LimbInput { move_dir: [mv, 0.0], ..Default::default() });
        assert_eq!(t.fall_phase, FallPhase::None, "container drop at frame {f}");
    }
}

/// Every fall ends differently, so slightly changed starts must all end lying still on the floor.
#[test]
fn nudged_falls_all_come_to_rest() {
    for d in drops() {
        for k in 1..=8 {
            let e = k as f32 * 0.02;
            let mut n = Drop { ..d };
            n.rot = [d.rot[0] + e, d.rot[1], d.rot[2] - 0.5 * e];
            let mut w = start(&n);
            run_until(&mut w, n.held, FallPhase::Limp, 2.0, d.name);
            for _ in 0..210 {
                w.step(DT, LimbInput::default());
            }
            let (fast, low) = (fastest_part(&w), lowest_part(&w));
            let overlap = w.measure_self_clearances().worst_clearance;
            assert!(fast < 0.45, "{} nudge {k}: still moving at {fast:.2} m/s", d.name);
            assert!(low > 0.035, "{} nudge {k}: a part sank into the floor ({low:.3} m)", d.name);
            assert!(overlap > -0.04, "{} nudge {k}: parts overlap by {overlap:.3} m", d.name);
        }
    }
}
