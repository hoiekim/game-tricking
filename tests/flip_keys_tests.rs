//! The front and the back flip: the tuck key folds and opens the body, at any speed of the run-up, and nothing else does.
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld};
use game_tricking::tricks::{RecognizedTrick, TrickDetector};
use rapier3d::prelude::*;

#[derive(Clone, Copy, Debug)]
struct Play {
    /// +1 for a front flip, -1 for a back flip.
    flip: f32,
    /// The stick, and how long the run-up is (s).
    pace: f32,
    run_up: f32,
    /// The tuck, from and until so long after the push was pressed (s).
    tuck: [f32; 2],
    rate: f32,
    experience: f32,
}

#[derive(Debug, Default)]
struct Seen {
    fell: bool,
    named: bool,
    /// How far the middle of the body rises after the feet have left the floor (m).
    rise: f32,
    /// The rotation it leaves the floor with (kg m^2/s), and how much of that changes in the air.
    turn: f32,
    drift: f32,
}

const FRONT: Play = Play { flip: 1.0, pace: 1.0, run_up: 0.7, tuck: [0.14, 0.72], rate: 60.0, experience: 55.0 };
const BACK: Play = Play { flip: -1.0, pace: 0.0, run_up: 0.5, tuck: [0.14, 0.98], ..FRONT };
/// Standing, a walk, a jog, a run and a sprint.
const PACES: [(&str, f32, f32); 5] =
    [("standing", 0.0, 0.5), ("walk", 0.25, 1.0), ("jog", 0.4, 1.0), ("run", 0.7, 0.9), ("sprint", 1.0, 0.7)];

impl Play {
    fn keys(&self, since: f32) -> LimbInput {
        LimbInput {
            move_dir: [0.0, if since < 0.14 { self.pace } else { 0.0 }],
            torso_pitch: if (0.0..self.tuck[1].max(0.2)).contains(&since) { self.flip } else { 0.0 },
            push_off: (0.0..0.14).contains(&since),
            arm_tuck: (self.tuck[0]..self.tuck[1]).contains(&since),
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
                seen.rise = seen.rise.max(y - from);
                seen.turn = turn.norm();
                seen.drift = seen.drift.max((l - turn).norm());
            }
        }
        let trick = if self.flip > 0.0 { RecognizedTrick::Frontflip } else { RecognizedTrick::Backflip };
        seen.named = d.completed_history.iter().any(|c| c.trick == trick);
        seen
    }
}

/// Slow and fast screens, less and more slow motion, and the foot that comes down at any point of its step.
fn tries(play: Play) -> Vec<(Play, Seen)> {
    let mut out = vec![];
    for (experience, rate) in [(0.0, 60.0), (55.0, 60.0), (100.0, 60.0), (55.0, 30.0), (55.0, 144.0)] {
        for later in [0.0, 0.04, 0.08, 0.12, 0.16, 0.20] {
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
    for (what, flip, open) in [("front flip", FRONT, 0.72), ("back flip", BACK, 0.96)] {
        for (pace, stick, run_up) in PACES {
            let t = tries(Play { pace: stick, run_up, tuck: [0.14, open], ..flip });
            let named = t.iter().filter(|(_, s)| s.named).count();
            println!("[{what}] {pace}: {} of {} fall, {named} named", fallen(&t), t.len());
            assert!(fallen(&t) * 5 <= t.len(), "{what}, {pace}: {:?}", t.iter().filter(|(_, s)| s.fell).collect::<Vec<_>>());
            assert!(named * 5 >= t.len() * 4, "{what}, {pace}: only {named} of {} are named", t.len());
        }
    }
}

#[test]
fn nobody_holds_or_opens_the_tuck_for_the_player() {
    for (what, flip, tapped) in [("front flip", FRONT, 0.50), ("back flip", BACK, 0.70)] {
        for (how, tuck) in [("never pressed", [0.0, 0.0]), ("tapped", [0.14, tapped]), ("held into the floor", [0.14, 9.0])] {
            let t = tries(Play { tuck, ..flip });
            println!("[{what}] tuck {how}: {} of {} fall", fallen(&t), t.len());
            assert!(fallen(&t) * 10 >= t.len() * 9, "{what}, tuck {how}: only {} of {} fall", fallen(&t), t.len());
        }
    }
}

/// Only the feet on the floor give height and rotation. A front flip stays about as high as a person's.
#[test]
fn the_floor_gives_the_height_and_the_turn() {
    for (what, flip, highest) in [("front flip", FRONT, 0.55), ("back flip", BACK, 1.0)] {
        for (pace, stick, run_up) in PACES {
            let s = Play { pace: stick, run_up, ..flip }.run();
            println!("[{what}] {pace}: {s:?}");
            assert!(s.rise > 0.25 && s.rise < highest, "{what}, {pace}: rises {:.2} m", s.rise);
            assert!(s.turn > 35.0 && s.drift < 0.02 * s.turn, "{what}, {pace}: turn {:.1}, changes by {:.2}", s.turn, s.drift);
        }
    }
}

/// How far the thighs are up toward the chest on average (degrees), so long after the push.
fn folded(play: Play, at: f32) -> f32 {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    for i in 0..((play.run_up + at) * 60.0) as usize {
        w.step(1.0 / 60.0, play.keys(i as f32 / 60.0 - play.run_up));
    }
    let up = |p: BodyPart| w.rigid_body_set[w.part_handle(p)].position().rotation * Vector::y();
    let trunk = up(BodyPart::Torso);
    [BodyPart::LeftThigh, BodyPart::RightThigh].map(|p| trunk.angle(&up(p)).to_degrees()).iter().sum::<f32>() / 2.0
}

#[test]
fn the_body_folds_only_while_the_tuck_is_held() {
    for (what, flip, open, at) in [("front flip", FRONT, 0.60, 0.76), ("back flip", BACK, 0.78, 1.0)] {
        let [never, held, let_go] = [[0.0, 0.0], [0.14, 9.0], [0.14, open]].map(|tuck| folded(Play { tuck, ..flip }, at));
        println!("[{what}] {at} s after the push the thighs are up by {never:.0} without a tuck, {held:.0} held, {let_go:.0} let go of");
        assert!(held > never + 40.0 && held > let_go + 20.0, "{what}: {never:.0} {held:.0} {let_go:.0}");
    }
}
