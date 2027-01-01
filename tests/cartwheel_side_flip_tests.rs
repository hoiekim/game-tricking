//! The legs in a cartwheel with a push on the hands, and the side flip that a held roll makes of it.
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld};
use game_tricking::tricks::{RecognizedTrick, TrickDetector};
use rapier3d::prelude::*;

#[derive(Clone, Copy, Debug, PartialEq)]
enum From {
    Standing,
    Run,
    /// A run, bent over instead of rolling to a side.
    RunBent,
}

#[derive(Clone, Copy, Debug)]
struct Play {
    from: From,
    side: f32,
    /// When the push is pressed (s), and whether the roll is held from there until the landing.
    push: f32,
    rolls: bool,
    /// A tap of the head this long after the push (s), and then a tuck.
    taps: Option<f32>,
}

#[derive(Debug, Default)]
struct Seen {
    fell: bool,
    /// Upside down: the least distance between the feet (m). Until the jump: how far the right foot got to the left of the left one (m).
    apart: f32,
    crossed: f32,
    /// How far the trunk turned over in the air (deg), and the fastest it went up (m/s).
    over: f32,
    up: f32,
    named: Vec<RecognizedTrick>,
}

impl Play {
    fn keys(&self, t: f32, down: bool) -> LimbInput {
        let start = if self.from == From::Standing { 0.10 } else { 0.38 };
        let pushed = t >= self.push;
        let on_hands = t >= start && !pushed;
        let rolls = on_hands && self.from != From::RunBent || pushed && self.rolls && !down;
        let since = t - self.push;
        let tap = |from: f32, long: f32| self.taps.is_some_and(|at| (at + from..at + from + long).contains(&since));
        LimbInput {
            move_dir: [0.0, if self.from != From::Standing && t < 0.72 { 1.0 } else { 0.0 }],
            torso_roll: if rolls { self.side } else { 0.0 },
            torso_pitch: if on_hands && self.from == From::RunBent { 1.0 } else { 0.0 },
            arm_raise: if on_hands { -1.0 } else { 0.0 },
            push_off: pushed && !down,
            head_turn: if tap(0.0, 0.12) { -1.0 } else { 0.0 },
            arm_tuck: tap(0.24, 0.7),
            ..Default::default()
        }
    }

    fn run(&self, rate: f32, experience: f32, shift: f32) -> Seen {
        let mut w = ParkourWorld::new_runway_at(vector![shift, 0.94, 0.0]);
        let mut d = TrickDetector::new(experience);
        let mut seen = Seen { apart: 9.0, ..Default::default() };
        let (mut t, mut air, mut down) = (0.0f32, 0.0f32, false);
        while t < 4.6 {
            let input = self.keys(t, down);
            let dt = d.time_scale / rate;
            let now = w.step(dt, input);
            d.update(1.0 / rate, dt, &now, &input);
            t += dt;
            seen.fell |= now.fall_phase.is_down();
            let hips = *w.rigid_body_set[w.part_handle(BodyPart::Pelvis)].position();
            let up = (hips.rotation * Vector::y()).y;
            if t > self.push && air == 0.0 && up < 0.6 {
                let [l, r] = [BodyPart::LeftShin, BodyPart::RightShin].map(|p| hips.inverse() * Point::from(w.distal_point(p, vector![0.0, -0.24, 0.0])));
                seen.crossed = seen.crossed.max(l.x - r.x);
                if up < -0.9 {
                    seen.apart = seen.apart.min((l - r).norm());
                }
            }
            let flies = w.foot_support().clearance.iter().all(|c| *c > 0.10) && !now.hands_grounded && t > self.push + 0.4;
            if flies && !down {
                air += dt;
                seen.over += w.rigid_body_set[w.part_handle(BodyPart::Pelvis)].angvel().norm().to_degrees() * dt;
                seen.up = seen.up.max(w.compute_com_state().1.y);
            }
            down |= air > 0.3 && !flies;
        }
        seen.named = d.completed_history.iter().map(|c| c.trick.clone()).collect();
        seen
    }
}

const PLAYS: [From; 3] = [From::Standing, From::Run, From::RunBent];

fn play(from: From, side: f32, later: f32) -> Play {
    let push = if from == From::Standing { 0.83 } else { 0.99 } + later;
    Play { from, side, push, rolls: false, taps: None }
}

#[test]
fn the_legs_stay_apart_on_the_hands_and_never_cross() {
    for from in PLAYS {
        for side in [-1.0, 1.0] {
            for later in [0.0, 0.06, 0.12, 0.18, 0.24, 0.30] {
                for rolls in [false, true] {
                    let base = if from == From::Standing { 0.62 } else { 0.66 } + later;
                    let p = Play { from, side, push: base, rolls, taps: None };
                    let s = p.run(60.0, 55.0, 0.0);
                    assert!(s.crossed < 0.06, "{p:?}: {s:?}");
                    assert!(s.apart > if from == From::Standing { 1.0 } else { 0.35 }, "{p:?}: {s:?}");
                }
            }
        }
    }
}

#[test]
fn roll_held_with_the_push_makes_a_side_flip() {
    let (mut tries, mut fell, mut named) = (0, vec![], 0);
    for from in PLAYS {
        for side in [-1.0, 1.0] {
            for later in [0.0, 0.03, 0.06] {
                for (experience, rate) in [(0.0, 60.0), (55.0, 60.0), (100.0, 60.0), (55.0, 30.0), (55.0, 144.0)] {
                    let p = Play { rolls: true, ..play(from, side, later) };
                    let s = p.run(rate, experience, 0.0);
                    tries += 1;
                    assert!(s.over > 270.0 && s.up > 3.5 && s.up < 4.3, "{p:?} at {rate} fps, {experience}: {s:?}");
                    named += s.named.contains(&RecognizedTrick::Sideflip) as usize;
                    if s.fell {
                        fell.push((p, rate, experience));
                    }
                }
            }
        }
    }
    println!("[roll and push] {tries} tries, named {named}, fell {fell:?}");
    assert!(fell.len() * 20 <= tries, "{} of {tries} fall: {fell:?}", fell.len());
    assert!(named * 10 >= tries * 9, "only {named} of {tries} are named a side flip");
}

#[test]
fn without_the_roll_the_push_only_jumps() {
    for from in PLAYS {
        for side in [-1.0, 1.0] {
            let p = play(from, side, 0.04);
            let s = p.run(60.0, 55.0, 0.0);
            assert!(s.over < 120.0 && !s.named.contains(&RecognizedTrick::Sideflip), "{p:?}: {s:?}");
        }
    }
}

#[test]
fn an_early_turn_of_the_head_wins_over_a_held_roll() {
    for side in [-1.0, 1.0] {
        for at in [0.02, 0.05] {
            let p = Play { rolls: true, taps: Some(at), ..play(From::Run, side, 0.0) };
            let s = p.run(60.0, 55.0, 0.0);
            assert!(s.named.contains(&RecognizedTrick::CartFront) && !s.fell, "{p:?}: {s:?}");
        }
    }
}

/// How far the body turns over after the last foot has come down with only `share` of the speed and turn left (deg).
fn turns_over_with(share: f32) -> f32 {
    let p = Play { rolls: true, ..play(From::Run, 1.0, 0.0) };
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let (mut taken, mut over) = (false, 0.0f32);
    for f in 0..200 {
        let now = w.step(1.0 / 60.0, p.keys(f as f32 / 60.0, false));
        let up = now.torso_up_dot;
        if !taken && f > 60 && !now.hands_grounded && up > 0.1 {
            taken = true;
            for part in BodyPart::ALL {
                let rb = &mut w.rigid_body_set[w.rig.bodies[part as usize]];
                rb.set_linvel(rb.linvel() * share, true);
                rb.set_angvel(rb.angvel() * share, true);
            }
        } else if taken && !now.feet_grounded && !now.hands_grounded && !now.fall_phase.is_down() {
            over += w.rigid_body_set[w.part_handle(BodyPart::Pelvis)].angvel().norm().to_degrees() / 60.0;
        }
    }
    over
}

#[test]
fn a_cartwheel_that_has_stopped_has_no_flip_left() {
    let turns = [1.0, 0.0].map(turns_over_with);
    println!("[roll and push] turns over by {turns:?}");
    assert!(turns[0] > 270.0 && turns[1] < 150.0, "{turns:?}");
}
