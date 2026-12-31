//! The corkscrew: the kick takes the body over, the head brings the twist, the tuck wraps and opens it, at any speed of
//! the run-up, and nothing else does.
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld};
use game_tricking::tricks::{RecognizedTrick, TrickDetector};
use rapier3d::prelude::*;

#[derive(Clone, Copy, Debug)]
struct Play {
    /// The stick, and how long the run-up is (s).
    pace: f32,
    run_up: f32,
    /// The head and the tuck, from and until so long after the push was pressed (s).
    head: [f32; 2],
    tuck: [f32; 2],
    rate: f32,
    experience: f32,
}

#[derive(Debug, Default)]
struct Seen {
    fell: bool,
    named: bool,
    /// How far the middle of the body rises after the foot has left the floor (m).
    rise: f32,
    /// The rotation it leaves the floor with (kg m^2/s): over backward, and about the vertical. How much changes in the air.
    over: f32,
    twist: f32,
    drift: f32,
}

const NEVER: [f32; 2] = [0.0, 0.0];
const LETS_GO: f32 = 0.94;
const IN_TIME: Play =
    Play { pace: 1.0, run_up: 0.4, head: [0.2, LETS_GO], tuck: [0.2, LETS_GO], rate: 60.0, experience: 55.0 };
/// Standing, a walk, a jog, a run, a sprint and one at full speed.
const PACES: [(&str, f32, f32); 6] =
    [("standing", 0.0, 0.5), ("walk", 0.25, 1.0), ("jog", 0.4, 1.0), ("run", 0.7, 0.9), ("sprint", 1.0, 0.4), ("long sprint", 1.0, 1.2)];

impl Play {
    fn keys(&self, since: f32) -> LimbInput {
        let on = |k: [f32; 2]| (k[0]..k[1]).contains(&since);
        LimbInput {
            move_dir: [0.0, if since < 0.14 { self.pace } else { 0.0 }],
            kick_right: on([0.0, 0.16]),
            push_off: on([0.0, 0.14]),
            head_turn: if on(self.head) { -1.0 } else { 0.0 },
            arm_tuck: on(self.tuck),
            ..Default::default()
        }
    }

    fn run(&self) -> Seen {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut d = TrickDetector::new(self.experience);
        let (mut seen, mut t) = (Seen::default(), 0.0f32);
        let mut off: Option<(f32, Vector<f32>)> = None;
        while t < self.run_up + 3.6 && !seen.fell {
            let since = t - self.run_up;
            let input = self.keys(since);
            let dt = d.time_scale / self.rate;
            let now = w.step(dt, input);
            d.update(1.0 / self.rate, dt, &now, &input);
            t += dt;
            seen.fell |= now.fall_phase.is_down();
            if w.push.launched && since > 0.0 {
                let (y, l) = (w.compute_com_state().0.y, w.compute_angular_momentum_com());
                let (from, turn) = *off.get_or_insert((y, l));
                let right = vector![w.facing_yaw.cos(), 0.0, -w.facing_yaw.sin()];
                seen.rise = seen.rise.max(y - from);
                (seen.over, seen.twist) = (turn.dot(&right), turn.y);
                seen.drift = seen.drift.max((l - turn).norm());
            }
        }
        seen.named = d.completed_history.iter().any(|c| c.trick == RecognizedTrick::Corkscrew);
        seen
    }
}

/// Slow and fast screens, less and more slow motion, and the foot that comes down at any point of its step.
fn tries(play: Play) -> Vec<(Play, Seen)> {
    let mut out = vec![];
    for (experience, rate) in [(0.0, 60.0), (55.0, 60.0), (100.0, 60.0), (55.0, 30.0), (55.0, 144.0)] {
        for later in [0.0, 0.11, 0.22, 0.33, 0.44, 0.55] {
            let p = Play { experience, rate, run_up: play.run_up + later, ..play };
            out.push((p, p.run()));
        }
    }
    out
}

fn fallen(tries: &[(Play, Seen)]) -> usize {
    tries.iter().filter(|(_, s)| s.fell).count()
}

#[test]
fn a_tuck_let_go_of_in_time_lands_at_any_speed() {
    for (pace, stick, run_up) in PACES {
        let t = tries(Play { pace: stick, run_up, ..IN_TIME });
        let named = t.iter().filter(|(_, s)| s.named).count();
        println!("[corkscrew] {pace}: {} of {} fall, {named} named", fallen(&t), t.len());
        assert!(fallen(&t) * 5 <= t.len(), "{pace}: {:?}", t.iter().filter(|(_, s)| s.fell).collect::<Vec<_>>());
        assert!(named * 5 >= t.len() * 4, "{pace}: only {named} of {} are named", t.len());
    }
}

#[test]
fn nobody_wraps_or_opens_the_body_for_the_player() {
    for (pace, stick, run_up) in [PACES[0], PACES[2], PACES[4]] {
        for (how, tuck) in [("never pressed", NEVER), ("tapped", [0.2, 0.66]), ("held into the floor", [0.2, 9.0])] {
            let t = tries(Play { pace: stick, run_up, tuck, ..IN_TIME });
            println!("[corkscrew] {pace}, tuck {how}: {} of {} fall", fallen(&t), t.len());
            assert!(fallen(&t) * 3 >= t.len() * 2, "{pace}, tuck {how}: only {} of {} fall", fallen(&t), t.len());
        }
    }
}

/// The kick alone goes over backward and doesn't twist. A head that turns once the foot is off the floor has nothing to
/// push against.
#[test]
fn only_a_head_that_turns_with_the_kick_brings_the_twist() {
    let with = |head: [f32; 2]| Play { pace: 0.4, run_up: 1.0, head, ..IN_TIME }.run();
    let [turned, straight, late] = [IN_TIME.head, NEVER, [0.65, LETS_GO]].map(with);
    println!("[corkscrew] head turned {turned:?}, straight {straight:?}, late {late:?}");
    assert!(turned.named && turned.twist > 20.0, "{turned:?}");
    for s in [&straight, &late] {
        assert!(!s.named && s.twist.abs() < 5.0, "it twists by itself: {s:?}");
        assert!((s.over - turned.over).abs() < 5.0, "the kick takes it over all the same: {s:?}");
    }
}

/// Only the foot on the floor gives height and rotation.
#[test]
fn the_floor_gives_the_height_and_the_turn() {
    for (pace, stick, run_up) in PACES {
        let s = Play { pace: stick, run_up, ..IN_TIME }.run();
        println!("[corkscrew] {pace}: {s:?}");
        assert!(s.rise > 0.25 && s.rise < 0.55, "{pace}: rises {:.2} m", s.rise);
        assert!(s.over > 60.0 && s.drift < 0.02 * s.over, "{pace}: turn {:.1}, changes by {:.2}", s.over, s.drift);
    }
}

/// How far the hands are from the chest (m, on average), so long after the push.
fn arms_out(play: Play, at: f32) -> f32 {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let mut now = w.compute_telemetry();
    for i in 0..((play.run_up + at) * 60.0) as usize {
        now = w.step(1.0 / 60.0, play.keys(i as f32 / 60.0 - play.run_up));
    }
    let chest = w.rigid_body_set[w.part_handle(BodyPart::Torso)].translation();
    [now.left_hand_pos, now.right_hand_pos].map(|h| (Vector::from(h) - chest).norm()).iter().sum::<f32>() / 2.0
}

#[test]
fn the_arms_are_wrapped_only_while_the_tuck_is_held() {
    let [never, held, let_go] = [NEVER, [0.2, 9.0], [0.2, 0.80]].map(|tuck| arms_out(Play { tuck, ..IN_TIME }, 0.95));
    println!("[corkscrew] hands from the chest: {never:.2} m without a tuck, {held:.2} m held, {let_go:.2} m let go of");
    assert!(held + 0.1 < never && held + 0.1 < let_go, "{never:.2} {held:.2} {let_go:.2}");
}
