//! Falls go down the way people do, nothing but "get up" stands a fallen body up again, and whoever
//! fights for balance keeps the head up. From Hoie's recordings of Dec 29, 2026.
use game_tricking::falling::FallPhase;
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry};
use game_tricking::tricks::TrickDetector;
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

fn runway() -> ParkourWorld {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    for _ in 0..30 {
        w.step(DT, LimbInput::default());
    }
    w
}

/// Runs the cases on four threads.
fn all<T: Send>(count: usize, run: impl Fn(usize) -> T + Sync) -> Vec<T> {
    let run = &run;
    std::thread::scope(|s| {
        let threads: Vec<_> = (0..4)
            .map(|k| s.spawn(move || (k..count).step_by(4).map(run).collect::<Vec<_>>()))
            .collect();
        threads.into_iter().flat_map(|t| t.join().unwrap()).collect()
    })
}

/// Plays keys the way the game does, with its slow motion, for `seconds` of the player's time.
fn play(seconds: f32, keys: impl Fn(f32) -> LimbInput, mut each: impl FnMut(&ParkourWorld, &PhysicsTelemetry, f32)) -> TrickDetector {
    let mut w = runway();
    let mut d = TrickDetector::new(100.0);
    let mut t = 0.0;
    while t < seconds {
        t += DT;
        let dt = DT * d.time_scale;
        w.experience = d.experience;
        let input = keys(t);
        let now = w.step(dt, input);
        d.update(DT, dt, &now, &input);
        each(&w, &now, dt);
    }
    d
}

/// The hips, the back or the head lie on the floor.
fn lies(w: &ParkourWorld) -> bool {
    let y = |p: BodyPart| w.part_pose(p).translation[1];
    y(BodyPart::Pelvis) < 0.20 || y(BodyPart::Torso) < 0.22 || y(BodyPart::Head) < 0.13
}

#[test]
fn a_body_that_went_down_stays_down() {
    // The keys of the recording: a cartwheel from standing, the head turned, then roll and push held to the end.
    let keys = |t: f32| LimbInput {
        torso_roll: if (0.17..1.60).contains(&t) || t > 3.88 { 1.0 } else { 0.0 },
        arm_raise: if (0.33..1.93).contains(&t) { -1.0 } else { 0.0 },
        head_turn: if (1.77..3.58).contains(&t) { 1.0 } else { 0.0 },
        push_off: (2.62..10.77).contains(&t),
        ..Default::default()
    };
    let (mut fell, mut stood_up) = (false, false);
    let d = play(11.0, keys, |_, now, _| {
        fell |= now.fall_phase == FallPhase::Limp;
        stood_up |= fell && now.fall_phase != FallPhase::Limp;
    });
    assert!(fell, "it goes over its feet, which is a fall");
    assert!(!stood_up, "nothing but get up stands it up");
    assert!(d.completed_history.is_empty(), "a fall is no trick");
}

#[test]
fn no_keys_lift_a_fallen_body() {
    // Any keys at any time, mostly around a cartwheel or a jump.
    let lifted = all(400, |seed| {
        let mut z = seed as u64 ^ 0x9E37_79B9;
        let mut r = || {
            z = z.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (z >> 33) as f32 / (1u64 << 31) as f32
        };
        let go = if r() < 0.5 { 0.3 } else { 0.1 };
        let long = 0.3 + r();
        let mut held = vec![(0, 0.0, if go > 0.2 { 0.8 } else { 0.0 })];
        match (r() * 5.0) as u32 {
            0..=2 => {
                let hands = go + 0.1;
                let push = go + 0.3 + r();
                held.extend([([1, 2, 3][seed % 3], go, go + long), (5, hands, hands + long), (9, push, push + 0.12 + r())]);
            }
            _ => held.extend([(9, go, go + 0.14), (1 + (r() * 4.0) as u32, go, go + 0.5), (8, go + 0.1, go + 0.2 + r())]),
        }
        for _ in 0..(2.0 + r() * 5.0) as u32 {
            let t = r() * 2.6;
            held.push(((r() * 11.0) as u32, t, t + 0.1 + r() * r() * 2.0));
        }
        let mut w = runway();
        let mut down = 0.0;
        for f in 0..270 {
            let t = f as f32 * DT;
            let mut i = LimbInput::default();
            for &(key, a, b) in &held {
                if !(a..b).contains(&t) {
                    continue;
                }
                match key {
                    0 => i.move_dir = [0.0, 1.0],
                    1 => i.torso_pitch = 1.0,
                    2 => i.torso_roll = 1.0,
                    3 => i.torso_roll = -1.0,
                    4 => i.torso_pitch = -1.0,
                    5 => i.arm_raise = -1.0,
                    6 => i.head_turn = 1.0,
                    7 => i.head_turn = -1.0,
                    8 => i.arm_tuck = true,
                    9 => i.push_off = true,
                    _ => i.arm_raise = 1.0,
                }
            }
            let now = w.step(DT, i);
            if now.fall_phase.is_down() || w.safety_roll.is_active() {
                down = 0.0;
            } else if lies(&w) {
                down += DT;
            } else if down > 0.06 && now.pelvis_pos[1] > 0.62 && now.torso_up_dot > 0.5 {
                return Some(seed);
            }
        }
        None
    });
    let lifted: Vec<_> = lifted.into_iter().flatten().collect();
    println!("[lifted] {lifted:?}");
    assert!(lifted.len() <= 1, "pulled up without a get up: {lifted:?}");
}

#[test]
fn whoever_stumbles_after_a_trick_keeps_the_head_up() {
    // The recording: a cartwheel and a jump off the hands that comes down hard, and may take steps to save. With the
    // keys a little earlier or later it does so in some tries and not in others.
    let (mut stumbles, mut fights, mut hangs) = (0, 0.0, 0.0);
    for i in 0..24 {
        let shift = |n: usize| 0.24 * ((((i * 4 + n) as f32) * 0.618).fract() - 0.5);
        let keys = |t: f32| LimbInput {
            torso_roll: if (0.15..7.4).contains(&t) { 1.0 } else { 0.0 },
            arm_raise: if (0.28 + shift(0)..1.12 + shift(1)).contains(&t) { -1.0 } else { 0.0 },
            push_off: (1.28 + shift(2)..6.68).contains(&t),
            ..Default::default()
        };
        let mut steps = 0;
        play(11.0, keys, |w, now, dt| {
            steps = steps.max(now.balance_steps);
            if now.fall_phase == FallPhase::Recovering && now.balance_steps > 1 {
                fights += dt;
                let head = w.rigid_body_set[w.rig.bodies[BodyPart::Head as usize]].position().rotation;
                if (head * Vector::y()).y < 0.82 {
                    hangs += dt;
                }
            }
        });
        stumbles += (steps > 1) as u32;
    }
    println!("[head up] {stumbles} of 24 stumble, {fights:.2} s, head hangs for {hangs:.2} s");
    assert!(stumbles > 2 && fights > 0.6, "some have to stumble");
    assert!(hangs < 0.15 * fights + 0.1, "the head hangs for {hangs:.2} of {fights:.2} s");
}

/// Nobody ends up standing on the head: a body that comes down head first falls over, and the legs
/// go down with it.
#[test]
fn a_body_that_lands_head_first_falls_over() {
    let lifted = all(24, |i| {
        let some = |k: f32| (i as f32 * k).fract() - 0.5;
        let mut w = runway();
        w.launch_body(
            vector![0.0, 2.5 + 0.4 * some(0.618), 0.0],
            Rotation::from_euler_angles(-1.1 + 0.5 * some(0.414), 0.0, 0.3 * some(0.732)),
            vector![0.0, 0.0, -2.6],
            vector![-3.0, 0.0, 0.0],
        );
        let (mut limp, mut lowest, mut up) = (0.0, f32::MAX, 0.0f32);
        for _ in 0..180 {
            if w.step(DT, LimbInput::default()).fall_phase == FallPhase::Limp {
                limp += DT;
            }
            if limp > 0.25 {
                let shin = [BodyPart::LeftShin, BodyPart::RightShin].map(|p| w.part_pose(p).translation[1]);
                let feet = shin[0].min(shin[1]);
                lowest = lowest.min(feet);
                up = up.max(feet - lowest);
            }
        }
        up
    });
    let many = lifted.iter().filter(|up| **up > 0.15).count();
    println!("[head first] the legs go up again in {many} of {}", lifted.len());
    assert!(many <= 2, "the legs go up again in {many} of {}: {lifted:.2?}", lifted.len());
}

#[test]
fn arms_and_neck_soften_a_fall() {
    for (name, pitch) in [("on the front", -1.5), ("on the back", 1.5)] {
        let hits = all(24, |i| {
            let some = |k: f32| (i as f32 * k).fract() - 0.5;
            let mut w = runway();
            w.launch_body(
                vector![0.0, 2.0 + 0.4 * some(0.618), 0.0],
                Rotation::from_euler_angles(pitch + 0.5 * some(0.414), 0.0, 0.3 * some(0.732)),
                Vector::zeros(),
                Vector::zeros(),
            );
            let head = w.part_handle(BodyPart::Head);
            for _ in 0..180 {
                let speed = -w.rigid_body_set[head].linvel().y;
                w.step(DT, LimbInput::default());
                if w.rigid_body_set[head].translation().y < 0.20 {
                    return speed;
                }
            }
            0.0
        });
        let mean = hits.iter().sum::<f32>() / hits.len() as f32;
        println!("[head] {name}: reaches the floor at {mean:.1} m/s");
        assert!(mean < 2.5, "{name}: the head hits the floor at {mean:.1} m/s");
    }
}

/// (Whoever comes out of a deep squat fast and stays on the feet is fine.)
#[test]
fn a_leg_that_steps_in_vain_does_not_throw_the_body_up() {
    let jumps = all(132, |i| {
        let hands = 0.50 + 0.09 * (i % 6) as f32;
        let push = 0.55 + 0.04 * (i / 6 % 11) as f32;
        let (mut w, mut on_hands, mut air, mut up, mut fell) = (runway(), false, false, 0.0f32, false);
        for f in 0..240 {
            let t = f as f32 * DT;
            let mut keys = LimbInput { push_off: (push..push + 0.12).contains(&t), ..Default::default() };
            if (0.1..hands).contains(&t) {
                keys.arm_raise = -1.0;
                if i < 66 { keys.torso_pitch = 1.0 } else { keys.torso_roll = 1.0 }
            }
            let now = w.step(DT, keys);
            on_hands |= now.hands_grounded;
            air |= on_hands && !now.hands_grounded && !now.feet_grounded;
            fell |= now.fall_phase == FallPhase::Limp;
            if air && now.fall_phase == FallPhase::Recovering {
                up = up.max(w.compute_com_state().1.y);
            }
        }
        up > 1.5 && fell
    });
    let thrown = jumps.iter().filter(|up_and_down| **up_and_down).count();
    println!("[thrown up] {thrown} of {}", jumps.len());
    assert!(thrown <= 4, "{thrown} of {} are thrown up while they fight for balance, and fall", jumps.len());
}

#[test]
fn getting_up_on_a_ramp_ends_on_the_ramp() {
    let gaps = all(24, |i| {
        let some = |k: f32| (i as f32 * k).fract() - 0.5;
        let mut w = ParkourWorld::new_at(vector![-8.2, 0.94, 2.0]);
        w.step(DT, LimbInput::default());
        w.launch_body(
            vector![-5.6 + 1.6 * some(0.618), 2.4, -10.6 + 1.6 * some(0.414)],
            Rotation::from_euler_angles(if i % 2 == 0 { 1.4 } else { -1.4 }, 6.28 * some(0.732), 0.0),
            Vector::zeros(),
            Vector::zeros(),
        );
        let mut gap = 0.0;
        for _ in 0..720 {
            let now = w.step(DT, LimbInput { get_up: true, ..Default::default() });
            if now.fall_phase == FallPhase::GettingUp {
                gap = w.foot_support().clearance.iter().fold(f32::MAX, |a, b| a.min(*b));
            }
        }
        gap
    });
    println!("[ramp] {gaps:.2?}");
    assert!(gaps.iter().all(|g| *g < 0.08), "stands in the air above the ramp: {gaps:.2?}");
}
