//! The kick off a wall: the leg pushes only while its foot is on the wall, the keys decide where it pushes, and the
//! tuck key folds and opens the body.
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld};
use game_tricking::tricks::{RecognizedTrick, TrickDetector};
use rapier3d::prelude::*;

/// The face of the brick wall at the left of the warehouse.
const WALL: f32 = -10.2;

#[derive(Clone, Copy, Debug)]
struct Play {
    /// How far from the wall the run starts, the jump is pressed and the kick is pressed (m).
    from: f32,
    jump: f32,
    kick: f32,
    pitch: f32,
    roll: f32,
    turn: f32,
    /// The tuck, from and until so long after the kick was pressed (s).
    tuck: [f32; 2],
    rate: f32,
    experience: f32,
}

#[derive(Debug, Default)]
struct Seen {
    kicked: bool,
    fell: bool,
    named: bool,
    /// How far the sole is from the wall when it kicks (m).
    gap: f32,
    /// How fast the body comes off the wall, and how far it still rises (m/s, m).
    out: f32,
    rise: f32,
    /// The most that the momentum and the turn changed in a moment without a foot on the wall (kg m/s, kg m^2/s).
    unheld: [f32; 2],
    /// How far the thighs are up toward the chest 0.65 s after the kick was pressed (degrees).
    folded: f32,
}

const RUN: Play =
    Play { from: 5.0, jump: 3.5, kick: 1.0, pitch: -1.0, roll: 0.0, turn: 0.0, tuck: [0.1, 0.55], rate: 60.0, experience: 55.0 };
const SPRINT: Play = Play { from: 7.0, jump: 4.2, tuck: [0.1, 0.42], ..RUN };

impl Play {
    fn run(&self) -> Seen {
        let mut w = ParkourWorld::new_at(vector![WALL + self.from, 0.94, 2.0]);
        let mut d = TrickDetector::new(self.experience);
        let (mut seen, mut t) = (Seen::default(), 0.0f32);
        let (mut jumped, mut pressed, mut left, mut end) = (None, None, None, 9.0f32);
        while t < end && !seen.fell {
            let now = w.compute_telemetry();
            let away = now.pelvis_pos[0] - WALL;
            if jumped.is_none() && away <= self.jump {
                jumped = Some(t);
            }
            let up = jumped.map_or(-1.0, |j: f32| t - j);
            if pressed.is_none() && up > 0.14 && !now.feet_grounded && away <= self.kick {
                pressed = Some(t);
            }
            let since = pressed.map_or(-1.0, |k: f32| t - k);
            let arched = (0.0..0.5).contains(&since) as u8 as f32;
            let input = LimbInput {
                move_dir: [if up < 0.12 { -1.0 } else { 0.0 }, 0.0],
                push_off: (0.0..0.12).contains(&up) || (0.0..0.12).contains(&since),
                torso_pitch: self.pitch * arched,
                torso_roll: self.roll * arched,
                head_turn: self.turn * arched,
                arm_tuck: (self.tuck[0]..self.tuck[1]).contains(&since),
                ..Default::default()
            };
            let dt = d.time_scale / self.rate;
            let (com, vel) = w.compute_com_state();
            let spin = Vector::from(now.total_angular_momentum);
            let on_wall = w.wall_kick.in_sequence();
            let now = w.step(dt, input);
            d.update(1.0 / self.rate, dt, &now, &input);
            t += dt;
            seen.fell |= now.fall_phase.is_down();
            let (after, v) = w.compute_com_state();
            if now.just_wall_kicked {
                seen.kicked = true;
                let shin = w.rigid_body_set[w.part_handle(BodyPart::RightShin)].position();
                seen.gap = (shin * point![0.0, -0.24, 0.0]).x - WALL;
            }
            if seen.kicked && !w.wall_kick.in_sequence() {
                let (_, y) = *left.get_or_insert((t, com.y));
                if t < left.unwrap().0 + 0.05 {
                    seen.out = v.x;
                }
                seen.rise = seen.rise.max(after.y - y);
            }
            // In the air after it, only gravity.
            if !on_wall && !w.wall_kick.in_sequence() && left.is_some_and(|(l, _)| (l + 0.03..l + 0.30).contains(&t)) && !now.feet_grounded && away > 0.8 {
                let push = (v - vel + vector![0.0, 9.81 * dt, 0.0]).norm() * w.rig_mass();
                let turn = (Vector::from(now.total_angular_momentum) - spin).norm();
                seen.unheld = [seen.unheld[0].max(push), seen.unheld[1].max(turn)];
            }
            if since >= 0.65 && seen.folded == 0.0 {
                let up = |p: BodyPart| w.rigid_body_set[w.part_handle(p)].position().rotation * Vector::y();
                let trunk = up(BodyPart::Torso);
                seen.folded = [BodyPart::LeftThigh, BodyPart::RightThigh].map(|p| trunk.angle(&up(p)).to_degrees()).iter().sum::<f32>() / 2.0;
            }
            if end > 8.0 && up > 1.0 && now.feet_grounded {
                end = t + 1.6;
            }
        }
        seen.named = d.completed_history.iter().any(|c| c.trick == RecognizedTrick::WallKickFlip);
        seen
    }
}

/// Slow and fast screens, less and more slow motion, and a run-up that is a little shorter or longer.
fn tries(play: Play) -> Vec<Seen> {
    let mut plays = vec![];
    for (experience, rate) in [(0.0, 60.0), (55.0, 60.0), (100.0, 60.0), (55.0, 30.0), (55.0, 144.0)] {
        for more in [0.0, 0.04, 0.08, 0.12] {
            plays.push(Play { experience, rate, from: play.from + more, ..play });
        }
    }
    std::thread::scope(|s| plays.iter().map(|p| s.spawn(|| p.run())).collect::<Vec<_>>().into_iter().map(|h| h.join().unwrap()).collect())
}

fn count(tries: &[Seen], what: impl Fn(&Seen) -> bool) -> usize {
    tries.iter().filter(|s| what(s)).count()
}

#[test]
fn a_tuck_let_go_of_in_time_lands() {
    // (Leaned it turns about a slanted axis, which is harder to land.)
    let leaned = Play { pitch: 0.0, roll: -1.0, tuck: [0.1, 0.6], ..RUN };
    for (what, play, most) in [("run", RUN, 0.2), ("sprint", SPRINT, 0.2), ("leaned", leaned, 0.4)] {
        let t = tries(play);
        let (fell, named) = (count(&t, |s| s.fell), count(&t, |s| s.named));
        println!("[wall kick] {what}: {fell} of {} fall, {named} named", t.len());
        assert!(fell as f32 <= t.len() as f32 * most, "{what}: {t:#?}");
        assert!(named as f32 >= t.len() as f32 * (0.95 - most), "{what}: only {named} of {} are named", t.len());
    }
}

#[test]
fn nobody_holds_or_opens_the_tuck_for_the_player() {
    for (what, tuck) in [("never pressed", [0.0, 0.0]), ("tapped", [0.1, 0.25]), ("held into the floor", [0.1, 9.0])] {
        let t = tries(Play { tuck, ..RUN });
        let fell = count(&t, |s| s.fell);
        println!("[wall kick] tuck {what}: {fell} of {} fall", t.len());
        assert!(fell * 10 >= t.len() * 7, "tuck {what}: only {fell} of {} fall", t.len());
    }
}

#[test]
fn the_body_folds_only_while_the_tuck_is_held() {
    let [never, held, let_go] = [[0.0, 0.0], [0.1, 9.0], [0.1, 0.45]].map(|tuck| Play { tuck, ..RUN }.run().folded);
    println!("[wall kick] 0.65 s after the press the thighs are up by {never:.0} without a tuck, {held:.0} held, {let_go:.0} let go of");
    assert!(held > never + 40.0 && held > let_go + 25.0, "{never:.0} {held:.0} {let_go:.0}");
}

/// The wall is all that pushes: with the foot on it, and never before or after.
#[test]
fn only_a_foot_on_the_wall_kicks() {
    for (what, play) in [("flip", RUN), ("sprint", SPRINT), ("no keys", Play { pitch: 0.0, tuck: [0.0, 0.0], ..RUN })] {
        let t = tries(play);
        let gap = t.iter().map(|s| s.gap).fold(f32::MIN, f32::max);
        let [push, turn] = [0, 1].map(|i| t.iter().map(|s| s.unheld[i]).fold(0.0, f32::max));
        println!("[wall kick] {what}: the sole is {gap:.3} m off when it kicks, then at most {push:.1} kg m/s and {turn:.2} kg m^2/s from nowhere");
        assert_eq!(count(&t, |s| s.kicked), t.len(), "{what}");
        assert!(gap <= 0.06, "{what}: kicks {gap:.2} m in front of the wall");
        assert!(push < 12.0 && turn < 2.0, "{what}: {push:.1} kg m/s, {turn:.2} kg m^2/s in the air");
    }
}

/// Pressed when the jump is already over, the leg finds no wall to push at in time.
#[test]
fn a_kick_out_of_reach_does_nothing() {
    let t = tries(Play { from: 6.5, jump: 5.5, kick: 2.6, ..RUN });
    println!("[wall kick] jumped 5.5 m away: {} of {} kick", count(&t, |s| s.kicked), t.len());
    assert_eq!(count(&t, |s| s.kicked), 0);
}

/// Without a direction the leg pushes through the middle of the body, which stays upright.
#[test]
fn a_plain_kick_turns_nothing() {
    let t = tries(Play { pitch: 0.0, tuck: [0.0, 0.0], ..RUN });
    let out = t.iter().map(|s| s.out).fold(f32::MAX, f32::min);
    println!("[wall kick] plain: {} of {} fall, off the wall at {out:.1} m/s at least", count(&t, |s| s.fell), t.len());
    assert!(count(&t, |s| s.fell) <= 4 && count(&t, |s| s.named) == 0 && out > 1.0);
}
