//! Bugs that Hoie recorded while playing on 2026-12-28, each kept as a test.

use game_tricking::{
    falling::FallPhase,
    physics::{LimbInput, ParkourWorld},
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
