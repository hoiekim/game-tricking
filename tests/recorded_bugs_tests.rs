//! Bugs that Hoie recorded while playing on 2026-12-28, each kept as a test.

use game_tricking::{
    falling::FallPhase,
    physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry},
    tricks::TrickDetector,
};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

/// The same numbers every time, spread over 0 to 1.
struct Dice(u32);

impl Dice {
    fn roll(&mut self) -> f32 {
        self.0 = self.0.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
        (self.0 >> 8) as f32 / (1u32 << 24) as f32
    }
}

fn standing() -> ParkourWorld {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    for _ in 0..30 {
        w.step(DT, LimbInput::default());
    }
    w
}

/// In a turn or a stop both simulated feet can leave the floor for a moment. The runner used to lose
/// the balance there and fall over, or start the slow motion of a trick.
#[test]
fn a_run_with_only_the_stick_never_falls_and_never_counts_as_a_trick() {
    let mut dice = Dice(7);
    let mut falls = 0;
    let mut tricks = 0;
    for _ in 0..60 {
        let mut w = standing();
        let mut det = TrickDetector::new(0.0);
        let (mut k, mut left) = (LimbInput::default(), 0.0);
        let (mut fell, mut trick) = (false, false);
        for _ in 0..(5.0 / DT) as usize {
            left -= DT;
            if left <= 0.0 {
                left = 0.15 + 0.9 * dice.roll();
                let (way, push) = (std::f32::consts::TAU * dice.roll(), dice.roll());
                let push = if push < 0.15 { 0.0 } else { (0.3 + push).min(1.0) };
                k.move_dir = [push * way.cos(), push * way.sin()];
            }
            let n = w.step(DT * det.time_scale, k);
            det.update(DT, DT * det.time_scale, &n, &k);
            fell |= n.fall_phase != FallPhase::None;
            trick |= det.is_mid_trick();
        }
        falls += fell as i32;
        tricks += trick as i32;
    }
    assert_eq!((falls, tricks), (0, 0), "fights for balance and false tricks in 60 runs");
}

/// From standing the hands that one sees used to hover 15 to 30 cm above the floor all the way through
/// a cartwheel: a planted hand let go as soon as its arm was 1.5 cm too short.
#[test]
fn both_hands_stand_on_the_floor_in_a_cartwheel_from_standing() {
    for (name, torso_roll, torso_pitch) in [("left", -1.0, 0.0), ("right", 1.0, 0.0), ("bent over", 0.0, 1.0)] {
        let mut w = standing();
        let mut det = TrickDetector::new(100.0);
        let (mut on_floor, mut moved) = ([0.0f32; 2], [0.0f32; 2]);
        let mut spot = [None; 2];
        for i in 0..240 {
            let held = i < 114;
            let k = LimbInput {
                torso_roll: if held { torso_roll } else { 0.0 },
                torso_pitch: if held { torso_pitch } else { 0.0 },
                arm_raise: if held { -1.0 } else { 0.0 },
                ..Default::default()
            };
            let dt = DT * det.time_scale;
            let n = w.step(dt, k);
            det.update(DT, dt, &n, &k);
            let joints = w.rendered_bones().joints();
            for (side, wrist) in [joints[8], joints[12]].into_iter().enumerate() {
                if wrist.y < 0.05 {
                    on_floor[side] += dt;
                    let at = *spot[side].get_or_insert(wrist);
                    moved[side] = moved[side].max((wrist.x - at.x).hypot(wrist.z - at.z));
                }
            }
        }
        assert!(on_floor.iter().all(|&t| t > 0.09), "{name}: hands on the floor for {on_floor:?} s");
        assert!(moved.iter().all(|&m| m < 0.05), "{name}: the planted hands slid {moved:?} m");
    }
}

/// A landing with this lean (rad) and turn (rad/s): how far the head tilts (rad) in each step of the
/// fight for balance, and whether that was lost.
fn land(seed: u32, lean: f32, turn: f32) -> (Vec<f32>, bool) {
    let mut d = Dice(seed.wrapping_mul(2_654_435_761) ^ 0x5bd1_e995);
    d.roll();
    let mut r = || d.roll() * 2.0 - 1.0;
    let mut w = standing();
    let way = r() * std::f32::consts::PI;
    let axis = vector![way.sin(), 0.0, way.cos()];
    w.launch_body(
        vector![0.0, 1.45 + 0.25 * r(), 0.0],
        Rotation::new(axis * lean),
        vector![0.8 * r(), r(), 0.8 * r()],
        axis * turn,
    );
    let mut tilts = vec![];
    for _ in 0..300 {
        let n = w.step(DT, LimbInput::default());
        if n.fall_phase == FallPhase::Recovering && n.height_above_ground < 1.05 {
            let head = w.rigid_body_set[w.part_handle(BodyPart::Head)].position().rotation;
            tilts.push((head * Vector::y()).y.clamp(-1.0, 1.0).acos());
        }
        if n.fall_phase == FallPhase::Limp {
            return (tilts, true);
        }
    }
    (tilts, false)
}

/// Stumbles that looked easy to save used to end on the floor, with the head flopping about.
#[test]
fn small_leans_are_saved_with_the_head_up_and_lost_ones_still_fall() {
    let small: Vec<_> = (0..200).map(|i| land(i, 0.3, 1.2)).collect();
    let lost = small.iter().filter(|s| s.1).count();
    let lasts: Vec<f32> = small.iter().map(|s| s.0.len() as f32 * DT).collect();
    let longest = lasts.iter().copied().fold(0.0, f32::max);
    let long = lasts.iter().filter(|t| **t > 2.4).count();
    let mut tilts: Vec<f32> = small.into_iter().filter(|s| !s.1).flat_map(|s| s.0).collect();
    tilts.sort_by(f32::total_cmp);
    let (usual, most) = (tilts[tilts.len() / 2].to_degrees(), tilts[tilts.len() * 95 / 100].to_degrees());
    println!("[stumble] {lost} of 200 lost, {longest:.1} s at most, head tilted {usual:.0} degrees, {most:.0} at the 95th percentile");
    assert!(lost <= 30, "{lost} of 200 small leans were lost, 38 before the fix");
    assert!(usual < 14.0 && most < 32.0, "The head flops: {usual:.0} and {most:.0} degrees");
    // Upright after 2 s it walks off, instead of starting the next fight at once. (1 in 1000 takes longer.)
    assert!(long <= 1 && longest < 3.0, "one fight for balance after the other, {long} times, for {longest:.1} s");
    let far = (0..30).filter(|&i| land(i, 0.9, 5.0).1).count();
    assert!(far >= 28, "Only {far} of 30 hopeless landings fell");
}

/// A front flip from standing came down seated in three of four tries. With the tuck let go in time it lands, also when
/// the bend and the tuck come a little after the push.
#[test]
fn a_front_flip_from_standing_lands_on_the_feet() {
    let mut fell = vec![];
    // (Each time with the chest a few mm/s faster, because a single try may end either way.)
    for nudge in 0..12 {
        for bend in [0.02, 0.06, 0.10] {
            for tuck in [0.27, 0.37, 0.44] {
                for open in [0.72, 0.75] {
                    let mut w = standing();
                    let chest = w.part_handle(BodyPart::Torso);
                    let v = *w.rigid_body_set[chest].linvel() + vector![0.6, 0.2, 1.0] * 0.001 * nudge as f32;
                    w.rigid_body_set[chest].set_linvel(v, true);
                    let mut det = TrickDetector::new(100.0);
                    // Since the push, in the game's time, which runs slower during the trick.
                    let mut t = -0.28f32;
                    for _ in 0..360 {
                        let k = LimbInput {
                            push_off: (0.0..tuck).contains(&t),
                            torso_pitch: if (bend..open).contains(&t) { 1.0 } else { 0.0 },
                            arm_tuck: (tuck..open).contains(&t),
                            ..Default::default()
                        };
                        let dt = DT * det.time_scale;
                        let n = w.step(dt, k);
                        det.update(DT, dt, &n, &k);
                        t += dt;
                        if n.fall_phase == FallPhase::Limp {
                            fell.push((bend, tuck, open));
                            break;
                        }
                    }
                }
            }
        }
    }
    println!("[front flip] {} of 216 fall", fell.len());
    assert!(fell.len() <= 30, "{} of 216 fell when bending, tucking and opening at {fell:?} s", fell.len());
}

/// A flip that braced for a fall and still came down on the feet did not count. One that fell never does.
#[test]
fn a_flip_saved_after_bracing_counts_and_a_fallen_one_does_not() {
    for (end, counted) in [(FallPhase::Recovering, 1), (FallPhase::Limp, 0)] {
        let mut det = TrickDetector::new(100.0);
        let mut play = |phase: FallPhase, on_feet: bool, up: f32, spin: f32, seconds: f32| {
            let n = PhysicsTelemetry {
                fall_phase: phase,
                feet_grounded: on_feet,
                torso_up_dot: up,
                angular_speed: spin,
                flip_rate: -spin,
                pitch_flip_rate: -spin,
                height_above_ground: if on_feet { 0.95 } else { 1.4 },
                ..Default::default()
            };
            for _ in 0..(seconds / DT).round() as i32 {
                det.update(DT, DT, &n, &LimbInput::default());
            }
            det.completed_history.len()
        };
        play(FallPhase::None, false, -0.8, 11.0, 0.45);
        play(FallPhase::Bracing, false, 0.3, 5.0, 0.15);
        play(end, true, 0.8, 0.5, 0.4);
        assert_eq!(play(FallPhase::None, true, 1.0, 0.2, 0.3), counted, "after {end:?}");
    }
}

/// Out of a deep split, face down, the body used to flip over onto its back to get up from there.
#[test]
fn whoever_lies_face_down_pushes_up_from_the_front() {
    let mut d = Dice(4242);
    let (mut lying, mut rolled) = (0, vec![]);
    for i in 0..90 {
        let mut r = || d.roll() * 2.0 - 1.0;
        let keys = LimbInput {
            torso_pitch: r(),
            kick_left: r() > 0.0,
            kick_right: r() > 0.0,
            ..Default::default()
        };
        let mut w = standing();
        w.launch_body(
            vector![0.0, 1.7 + 0.5 * r(), 0.0],
            Rotation::from_euler_angles(1.4 * r(), 0.5 * r(), r()),
            vector![1.5 * r(), 2.0 * r(), 3.0 * r()],
            vector![7.0 * r(), 3.0 * r(), 3.0 * r()],
        );
        let falls = (0..400).any(|f| w.step(DT, if f < 60 { keys } else { LimbInput::default() }).can_get_up);
        let chest = w.rendered_bones().rot[2];
        if !falls || (chest * bevy::math::Vec3::NEG_Z).y > -0.45 {
            continue;
        }
        lying += 1;
        w.step(DT, LimbInput { get_up: true, ..Default::default() });
        let how = w.get_up.map(|g| g.describe()).unwrap_or_default();
        if !how.starts_with("front") {
            rolled.push((i, how));
        }
    }
    println!("[face down] {lying} falls, {} got up another way", rolled.len());
    assert!(lying > 15 && rolled.is_empty(), "of {lying} falls: {rolled:?}");
}

/// Bent over at a run, the body used to face forward until the second hand was down. There is no time
/// for that: the second hand never got down, and most pushes off the hands ended in a fall.
#[test]
fn a_run_turns_into_the_cartwheel_on_the_way_down() {
    const TRIES: usize = 96;
    let mut fell = vec![];
    for i in 0..TRIES {
        let (run, push) = (0.5 + 0.05 * (i % 6) as f32, 0.30 + 0.06 * (i / 6 % 4) as f32);
        // Each from four starts a hair apart: about one landing in a hundred is lost, and which one differs between processors.
        let mut w = ParkourWorld::new_runway_at(vector![0.0004 * (i / 24) as f32, 0.94, 0.0]);
        for _ in 0..30 {
            w.step(DT, LimbInput::default());
        }
        let mut hands = [0.0f32; 2];
        let mut turned = [0.0f32; 2];
        let mut fall = false;
        for f in 0..200 {
            let t = f as f32 * DT;
            let keys = if t < run {
                LimbInput { move_dir: [0.0, 1.0], ..Default::default() }
            } else if t < run + push {
                LimbInput { torso_pitch: 1.0, arm_raise: -1.0, ..Default::default() }
            } else if t < run + push + 0.2 {
                LimbInput { kick_right: true, push_off: true, ..Default::default() }
            } else {
                LimbInput::default()
            };
            let now = w.step(DT, keys);
            fall |= now.fall_phase == FallPhase::Limp;
            let bones = w.rendered_bones();
            let joints = bones.joints();
            let on_floor = [8, 12].map(|b| joints[b].y < 0.065);
            let right = bones.rot[2] * bevy::math::Vec3::X;
            let away = right.z.abs().atan2(right.x.abs()).to_degrees();
            if t > run && hands == [0.0; 2] && !on_floor[0] && !on_floor[1] && now.torso_up_dot > 0.3 {
                turned[0] = turned[0].max(away);
            }
            if now.torso_up_dot < -0.8 {
                turned[1] = turned[1].max(away);
            }
            if t < run + push + 0.4 {
                (0..2).for_each(|h| hands[h] += on_floor[h] as i32 as f32 * DT);
            }
        }
        println!("[bent run] {i}: hands {hands:.2?} s, chest turned {turned:.0?} degrees, fell {fall}");
        assert!(hands.iter().all(|h| *h >= 0.05), "{i}: a hand never stood on the floor: {hands:.2?} s");
        assert!(turned[0] < 65.0 && turned[1] > 60.0, "{i}: not turned on the way down: {turned:.0?}");
        if fall {
            fell.push(i);
        }
    }
    assert!(fell.len() * 24 <= TRIES, "pushing off the hands ends in a fall: {fell:?}");
}
