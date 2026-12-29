//! The butterfly twist: off one leg, about level, once round, and down on the same leg.

use game_tricking::physics::{LimbInput, ParkourWorld};
use game_tricking::tricks::{RecognizedTrick, TrickDetector};
use rapier3d::prelude::*;

/// Runs until `go`, then dips, turns the head and pushes. The arms come in at the end of that until `out`.
#[derive(Clone, Copy)]
struct Keys {
    run: [f32; 2],
    go: f32,
    head: f32,
    tuck: bool,
    out: f32,
}

const KEYS: Keys = Keys { run: [0.0, 1.0], go: 0.40, head: -1.0, tuck: true, out: 1.20 };

impl Keys {
    fn at(&self, t: f32) -> LimbInput {
        let run = LimbInput { move_dir: self.run, ..Default::default() };
        let head = LimbInput { head_turn: self.head, ..Default::default() };
        match t {
            t if t < self.go => run,
            t if t < self.go + 0.14 => LimbInput { torso_pitch: 0.75, push_off: true, move_dir: self.run, ..head },
            t if t < self.out => LimbInput { arm_tuck: self.tuck, ..head },
            _ => LimbInput::default(),
        }
    }
}

#[derive(Debug, Default)]
struct Seen {
    named: Vec<RecognizedTrick>,
    fell: bool,
    ends_up: f32,
    /// How much the hips rise after toe-off (m).
    rise: f32,
    /// The last feet on the floor before toe-off, and the first ones after it.
    leaves: [bool; 2],
    lands: [bool; 2],
    hand_down_first: bool,
}

fn play(mut w: ParkourWorld, keys: Keys, rate: f32) -> Seen {
    let mut d = TrickDetector::new(80.0);
    let mut seen = Seen::default();
    let (mut t, mut off, mut on, mut hips) = (0.0, None, false, 0.0);
    while t < keys.go + 2.4 {
        // As in the game: slow motion makes the steps shorter.
        let dt = d.time_scale / rate;
        let now = w.step(dt, keys.at(t));
        d.update(1.0 / rate, dt, &now, &keys.at(t));
        t += dt;
        match off {
            None if w.push.launched => (off, hips) = (Some(t), now.pelvis_pos[1]),
            None => {
                let feet = w.foot_floor_contacts();
                if feet[0] || feet[1] {
                    seen.leaves = feet;
                }
                seen.hand_down_first |= t > keys.go && now.hands_grounded;
            }
            Some(o) if !on => {
                seen.rise = seen.rise.max(now.pelvis_pos[1] - hips);
                let feet = w.foot_floor_contacts();
                if t > o + 0.25 && (feet[0] || feet[1]) {
                    (on, seen.lands) = (true, feet);
                }
            }
            _ => {}
        }
        seen.fell |= now.fall_phase.is_down();
        seen.ends_up = now.torso_up_dot;
    }
    seen.named = d.completed_history.iter().map(|c| c.trick.clone()).collect();
    seen
}

fn lane() -> ParkourWorld {
    ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0])
}

#[test]
fn it_lands_from_every_start() {
    let cases = [
        ("a run", KEYS),
        ("a run, to the right", Keys { head: 1.0, ..KEYS }),
        ("standing", Keys { run: [0.0, 0.0], ..KEYS }),
        ("a jog", Keys { run: [0.0, 0.4], go: 0.60, out: 1.40, ..KEYS }),
        ("a long run", Keys { go: 1.20, out: 2.0, ..KEYS }),
        ("a run, keys held on", Keys { out: 2.2, ..KEYS }),
    ];
    for (name, keys) in cases {
        for rate in [30.0, 60.0, 120.0] {
            let seen = play(lane(), keys, rate);
            assert!(!seen.fell && seen.ends_up > 0.85, "{name}, {rate} fps: {seen:?}");
            assert_eq!(seen.named, [RecognizedTrick::ButterflyTwist], "{name}, {rate} fps: {seen:?}");
        }
    }
}

#[test]
fn it_lands_off_the_container() {
    let keys = Keys { run: [-1.0, 0.0], go: 0.42, out: 1.5, ..KEYS };
    for rate in [30.0, 60.0, 120.0] {
        let seen = play(ParkourWorld::new_at(vector![7.2, 2.44, -3.5]), keys, rate);
        assert!(!seen.fell && seen.ends_up > 0.85, "{rate} fps: {seen:?}");
    }
}

#[test]
fn it_goes_off_one_leg_and_down_on_the_same_one() {
    for (head, side) in [(-1.0, [true, false]), (1.0, [false, true])] {
        let seen = play(lane(), Keys { head, ..KEYS }, 120.0);
        assert_eq!((seen.leaves, seen.lands), (side, side), "{seen:?}");
        assert!(!seen.hand_down_first, "a hand touches the floor before the jump: {seen:?}");
        assert!((0.35..0.70).contains(&seen.rise), "a person's hips rise 35 cm: {seen:?}");
    }
}

/// The twist comes from the arms that come in. Without them it is a jump that ends on the feet.
#[test]
fn without_the_tuck_it_does_not_twist() {
    for rate in [30.0, 60.0, 120.0] {
        let seen = play(lane(), Keys { tuck: false, ..KEYS }, rate);
        assert!(!seen.fell && seen.ends_up > 0.85, "{rate} fps: {seen:?}");
        assert!(!seen.named.contains(&RecognizedTrick::ButterflyTwist), "{rate} fps: {seen:?}");
    }
}
