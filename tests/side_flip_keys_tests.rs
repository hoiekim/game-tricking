//! The side flip off a run: the tuck key folds and opens the body, and the run gives the height and the turn.
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld};
use game_tricking::tricks::{RecognizedTrick, TrickDetector};
use rapier3d::prelude::*;

#[derive(Clone, Copy, Debug)]
struct Play {
    /// The stick, and how long the run-up is (s).
    pace: f32,
    run_up: f32,
    side: f32,
    /// The tuck, from and until so long after the push was pressed (s).
    tuck: [f32; 2],
    rate: f32,
    experience: f32,
}

#[derive(Debug, Default)]
struct Seen {
    fell: bool,
    named: bool,
    /// How far the middle of the body rises after the feet have left the floor (m), and its turn there (kg m^2/s).
    rise: f32,
    turn: f32,
}

const SPRINT: Play = Play { pace: 1.0, run_up: 0.7, side: 1.0, tuck: [0.14, 0.76], rate: 60.0, experience: 55.0 };

impl Play {
    fn run(&self) -> Seen {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut d = TrickDetector::new(self.experience);
        let (mut seen, mut t, mut from) = (Seen::default(), 0.0f32, None);
        while t < self.run_up + 3.6 && !seen.fell {
            let since = t - self.run_up;
            let input = LimbInput {
                move_dir: [0.0, if since < 0.14 { self.pace } else { 0.0 }],
                torso_roll: if (0.0..self.tuck[1].max(0.2)).contains(&since) { self.side } else { 0.0 },
                push_off: (0.0..0.14).contains(&since),
                arm_tuck: (self.tuck[0]..self.tuck[1]).contains(&since),
                ..Default::default()
            };
            let dt = d.time_scale / self.rate;
            let now = w.step(dt, input);
            d.update(1.0 / self.rate, dt, &now, &input);
            t += dt;
            seen.fell |= now.fall_phase.is_down();
            if w.push.launched && since > 0.0 {
                let y = w.compute_com_state().0.y;
                let from = *from.get_or_insert(y);
                seen.rise = seen.rise.max(y - from);
                seen.turn = Vector::from(now.total_angular_momentum).norm();
            }
        }
        seen.named = d.completed_history.iter().any(|c| c.trick == RecognizedTrick::Sideflip);
        seen
    }
}

/// Both sides, slow and fast screens, less and more slow motion, and the foot that comes down at any point of its step.
fn tries(play: Play) -> Vec<(Play, Seen)> {
    let mut out = vec![];
    for side in [-1.0, 1.0] {
        for (experience, rate) in [(0.0, 60.0), (55.0, 60.0), (100.0, 60.0), (55.0, 30.0), (55.0, 144.0)] {
            for later in [0.0, 0.05, 0.10, 0.15] {
                let p = Play { side, experience, rate, run_up: play.run_up + later, ..play };
                out.push((p, p.run()));
            }
        }
    }
    out
}

fn fallen(tries: &[(Play, Seen)]) -> usize {
    tries.iter().filter(|(_, s)| s.fell).count()
}

#[test]
fn a_tuck_let_go_of_in_time_lands() {
    for (what, play) in [("sprint", SPRINT), ("jog", Play { pace: 0.4, run_up: 1.0, tuck: [0.14, 0.85], ..SPRINT })] {
        let t = tries(play);
        let named = t.iter().filter(|(_, s)| s.named).count();
        println!("[side flip] {what}: {} of {} fall, {named} named", fallen(&t), t.len());
        assert!(fallen(&t) * 12 <= t.len(), "{what}: {:?}", t.iter().filter(|(_, s)| s.fell).collect::<Vec<_>>());
        assert!(named * 10 >= t.len() * 9, "{what}: only {named} of {} are named", t.len());
    }
}

#[test]
fn nobody_holds_or_opens_the_tuck_for_the_player() {
    for (what, tuck) in [("never pressed", [0.0, 0.0]), ("tapped", [0.14, 0.50]), ("held into the floor", [0.14, 9.0])] {
        let t = tries(Play { tuck, ..SPRINT });
        println!("[side flip] tuck {what}: {} of {} fall", fallen(&t), t.len());
        assert!(fallen(&t) * 10 >= t.len() * 9, "tuck {what}: only {} of {} fall", fallen(&t), t.len());
    }
}

#[test]
fn a_faster_run_jumps_higher_and_turns_faster() {
    let [walk, jog, sprint] = [(0.25, 0.9), (0.4, 1.0), (1.0, 0.7)].map(|(pace, run_up)| Play { pace, run_up, ..SPRINT }.run());
    println!("[side flip] walk {walk:?}, jog {jog:?}, sprint {sprint:?}");
    assert!(walk.rise + 0.05 < sprint.rise && jog.rise + 0.05 < sprint.rise && walk.rise <= jog.rise + 0.01);
    assert!(walk.turn < jog.turn && jog.turn < sprint.turn);
}

/// How far the thighs are up toward the chest on average (degrees), so long after the push.
fn folded(tuck: [f32; 2], at: f32) -> f32 {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let p = Play { tuck, ..SPRINT };
    for i in 0..((p.run_up + at) * 60.0) as usize {
        let since = i as f32 / 60.0 - p.run_up;
        w.step(1.0 / 60.0, LimbInput {
            move_dir: [0.0, if since < 0.14 { 1.0 } else { 0.0 }],
            torso_roll: if since >= 0.0 { 1.0 } else { 0.0 },
            push_off: (0.0..0.14).contains(&since),
            arm_tuck: (tuck[0]..tuck[1]).contains(&since),
            ..Default::default()
        });
    }
    let up = |p: BodyPart| w.rigid_body_set[w.part_handle(p)].position().rotation * Vector::y();
    let trunk = up(BodyPart::Torso);
    [BodyPart::LeftThigh, BodyPart::RightThigh].map(|p| trunk.angle(&up(p)).to_degrees()).iter().sum::<f32>() / 2.0
}

#[test]
fn the_body_folds_only_while_the_tuck_is_held() {
    let [never, held, let_go] = [[0.0, 0.0], [0.14, 9.0], [0.14, 0.62]].map(|t| folded(t, 0.76));
    println!("[side flip] 0.76 s after the push the thighs are up by {never:.0} without a tuck, {held:.0} held, {let_go:.0} let go of");
    assert!(held > never + 40.0 && held > let_go + 25.0, "{never:.0} {held:.0} {let_go:.0}");
}

/// An earlier jump out of a sprint lends nothing to a flip out of a jog.
#[test]
fn the_run_that_counts_is_this_one() {
    let play = |sprints: bool| {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut up = 0.0f32;
        for i in 0..420 {
            let t = i as f32 / 60.0;
            let pace = if sprints && t < 1.5 { 1.0 } else if (3.5..5.14).contains(&t) { 0.4 } else { 0.0 };
            w.step(1.0 / 60.0, LimbInput {
                move_dir: [0.0, pace],
                push_off: sprints && (1.4..1.5).contains(&t) || (5.0..5.14).contains(&t),
                torso_roll: if (5.0..5.7).contains(&t) { 1.0 } else { 0.0 },
                ..Default::default()
            });
            if t > 5.1 && w.push.launched {
                up = up.max(w.compute_com_state().1.y);
            }
        }
        up
    };
    let [after, alone] = [play(true), play(false)];
    println!("[side flip] a jog leaves the floor at {alone:.2} m/s, after a sprint and a jump at {after:.2} m/s");
    assert!(alone > 3.0 && (after - alone).abs() < 0.12, "{alone} {after}");
}
