//! The butterfly twist: the dip and the head swing the body round level, the tuck wraps and opens it, at any speed of the
//! run-up, and nothing else does.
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
    /// The speed over ground it leaves the floor with (m/s).
    travels: f32,
    /// The rotation it leaves the floor with (kg m^2/s), and how much of that changes in the air.
    turn: [f32; 3],
    drift: f32,
    /// How far the trunk has twisted about its own length when the feet come down (degrees).
    twisted: f32,
}

const NEVER: [f32; 2] = [0.0, 0.0];
const LETS_GO: f32 = 0.96;
const IN_TIME: Play =
    Play { pace: 1.0, run_up: 0.4, head: [0.0, LETS_GO], tuck: [0.14, LETS_GO], rate: 60.0, experience: 55.0 };
/// Standing, a walk, a jog, a run, a sprint and one at full speed.
const PACES: [(&str, f32, f32); 6] =
    [("standing", 0.0, 0.5), ("walk", 0.25, 1.0), ("jog", 0.4, 1.0), ("run", 0.7, 0.9), ("sprint", 1.0, 0.4), ("long sprint", 1.0, 1.2)];

impl Play {
    fn keys(&self, since: f32) -> LimbInput {
        let on = |k: [f32; 2]| (k[0]..k[1]).contains(&since);
        LimbInput {
            move_dir: [0.0, if since < 0.14 { self.pace } else { 0.0 }],
            torso_pitch: if on([0.0, 0.14]) { 1.0 } else { 0.0 },
            push_off: on([0.0, 0.14]),
            head_turn: if on(self.head) { -1.0 } else { 0.0 },
            arm_tuck: on(self.tuck),
            ..Default::default()
        }
    }

    fn run(&self) -> Seen {
        self.run_with(|k| k)
    }

    fn run_with(&self, change: impl Fn(LimbInput) -> LimbInput) -> Seen {
        let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
        let mut d = TrickDetector::new(self.experience);
        let (mut seen, mut t) = (Seen::default(), 0.0f32);
        let mut off: Option<(f32, Vector<f32>)> = None;
        let trunk = |w: &ParkourWorld| *w.rigid_body_set[w.part_handle(BodyPart::Torso)].rotation();
        let mut before = trunk(&w);
        while t < self.run_up + 3.6 && !seen.fell {
            let since = t - self.run_up;
            let input = change(self.keys(since));
            let dt = d.time_scale / self.rate;
            let now = w.step(dt, input);
            d.update(1.0 / self.rate, dt, &now, &input);
            t += dt;
            seen.fell |= now.fall_phase.is_down();
            let q = trunk(&w);
            if w.push.launched && since > 0.0 {
                let (c, l) = (w.compute_com_state(), w.compute_angular_momentum_com());
                if off.is_none() {
                    (seen.travels, seen.turn) = (c.1.xz().norm(), l.into());
                }
                let (from, turn) = *off.get_or_insert((c.0.y, l));
                seen.rise = seen.rise.max(c.0.y - from);
                seen.drift = seen.drift.max((l - turn).norm());
                seen.twisted += (q * before.inverse()).scaled_axis().dot(&(q * Vector::y())).to_degrees();
            }
            before = q;
        }
        seen.named = d.completed_history.iter().any(|c| c.trick == RecognizedTrick::ButterflyTwist);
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
        println!("[butterfly twist] {pace}: {} of {} fall, {named} named", fallen(&t), t.len());
        assert!(fallen(&t) * 5 <= t.len(), "{pace}: {:?}", t.iter().filter(|(_, s)| s.fell).collect::<Vec<_>>());
        assert!(named * 5 >= t.len() * 4, "{pace}: only {named} of {} are named", t.len());
    }
}

#[test]
fn nobody_wraps_or_opens_the_body_for_the_player() {
    for (pace, stick, run_up) in [PACES[0], PACES[2], PACES[4]] {
        for (how, tuck) in [("never pressed", NEVER), ("let go of too early", [0.14, 0.72]), ("held into the floor", [0.14, 9.0])] {
            let t = tries(Play { pace: stick, run_up, tuck, ..IN_TIME });
            println!("[butterfly twist] {pace}, tuck {how}: {} of {} fall", fallen(&t), t.len());
            assert!(fallen(&t) * 3 >= t.len() * 2, "{pace}, tuck {how}: only {} of {} fall", fallen(&t), t.len());
        }
    }
}

/// The head turns the jump, to its own side. Without it the same keys are a front flip. And the longer the arms are in,
/// the further it twists.
#[test]
fn the_head_gives_the_side_and_the_tuck_the_twist() {
    let with = |head: f32, tuck: [f32; 2]| {
        let p = Play { pace: 0.4, run_up: 1.0, tuck, ..IN_TIME };
        p.run_with(|k| LimbInput { head_turn: -k.head_turn * head, ..k })
    };
    let [left, right] = [-1.0, 1.0].map(|head| with(head, IN_TIME.tuck));
    println!("[butterfly twist] to the left {left:?}, to the right {right:?}");
    assert!(left.named && right.named && left.twisted > 220.0 && right.twisted < -220.0);
    assert!((left.turn[1] + right.turn[1]).abs() < 2.0, "the other side is the mirror image");
    assert!(!with(0.0, IN_TIME.tuck).named, "it turns without the head");
    let [late, never] = [[0.80, LETS_GO], NEVER].map(|tuck| with(-1.0, tuck));
    println!("[butterfly twist] tucked late {late:?}, never {never:?}");
    assert!(left.twisted > late.twisted + 15.0 && late.twisted > never.twisted + 15.0, "{} {} {}", left.twisted, late.twisted, never.twisted);
}

/// Only the foot on the floor gives height and rotation, and the run is what it travels with.
#[test]
fn the_floor_gives_the_height_and_the_turn() {
    let all = PACES.map(|(pace, stick, run_up)| (pace, Play { pace: stick, run_up, ..IN_TIME }.run()));
    for (pace, s) in &all {
        println!("[butterfly twist] {pace}: {s:?}");
        let turn = Vector::from(s.turn).norm();
        assert!(s.rise > 0.25 && s.rise < 0.70, "{pace}: rises {:.2} m", s.rise);
        assert!(turn > 40.0 && turn < 60.0 && s.drift < 0.02 * turn, "{pace}: turn {turn:.1}, changes by {:.2}", s.drift);
    }
    let [standing, .., sprint, _] = &all;
    assert!(sprint.1.travels > standing.1.travels + 0.4, "{} {}", standing.1.travels, sprint.1.travels);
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
    let [never, held, let_go] = [NEVER, [0.14, 9.0], [0.14, 0.80]].map(|tuck| arms_out(Play { tuck, ..IN_TIME }, 0.98));
    println!("[butterfly twist] hands from the chest: {never:.2} m without a tuck, {held:.2} m held, {let_go:.2} m let go of");
    assert!(held + 0.1 < never && held + 0.1 < let_go, "{never:.2} {held:.2} {let_go:.2}");
}

/// The leg it jumps off, while the tuck is held: the angle at the knee (degrees), how far the knee is below the hip and
/// the ankle from the seat (m), along the trunk.
fn near_leg(play: Play, right: bool, at: f32) -> [f32; 3] {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    for i in 0..((play.run_up + at) * 60.0) as usize {
        let k = play.keys(i as f32 / 60.0 - play.run_up);
        w.step(1.0 / 60.0, LimbInput { head_turn: if right { -k.head_turn } else { k.head_turn }, ..k });
    }
    let (thigh, shin) = if right { (BodyPart::RightThigh, BodyPart::RightShin) } else { (BodyPart::LeftThigh, BodyPart::LeftShin) };
    let hips = *w.rigid_body_set[w.part_handle(BodyPart::Pelvis)].position();
    let [hip, knee, ankle] = [(thigh, 0.19), (thigh, -0.21), (shin, -0.21)]
        .map(|(part, y)| hips.inverse_transform_point(&Point::from(w.distal_point(part, vector![0.0, y, 0.0]))).coords);
    let seat = vector![hip.x, -0.13, 0.11];
    [(hip - knee).angle(&(ankle - knee)).to_degrees(), hip.y - knee.y, (ankle - seat).norm()]
}

/// The knee stays well below the hips and the foot comes close to the seat, on the left leg when it turns left and on the
/// right leg when it turns right.
#[test]
fn the_leg_it_jumped_off_folds_under_the_hips() {
    for (pace, stick, run_up) in PACES {
        for right in [false, true] {
            let play = Play { pace: stick, run_up, ..IN_TIME };
            for at in [0.80, 0.86, 0.92] {
                let [knee, below, seat] = near_leg(play, right, at);
                println!("[butterfly twist] {pace}, right {right}, {at:.2} s: knee {knee:.0} degrees, {below:.2} m below the hip, ankle {seat:.2} m from the seat");
                assert!((50.0..=82.0).contains(&knee), "{pace}, right {right}: the knee is at {knee:.0} degrees");
                assert!(below > 0.10 && seat < 0.55, "{pace}, right {right}: knee {below:.2} m below the hip, ankle {seat:.2} m from the seat");
            }
        }
    }
    let [_, below, seat] = near_leg(Play { tuck: NEVER, ..IN_TIME }, false, 0.84);
    assert!(below < 0.10 || seat > 0.55, "it folds without the tuck");
}

/// How often a foot comes off the floor again after both have been down (`None` when it falls).
fn steps_after_landing(play: Play) -> Option<u32> {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let (mut down, mut steps) = ([false; 2], 0);
    for i in 0..((play.run_up + 3.2) * play.rate) as usize {
        let since = i as f32 / play.rate - play.run_up;
        let now = w.step(1.0 / play.rate, play.keys(since));
        if now.fall_phase.is_down() {
            return None;
        }
        if w.push.launched || since < 0.9 {
            continue;
        }
        for (down, foot) in down.iter_mut().zip([now.left_foot_pos, now.right_foot_pos]) {
            let gap = foot[1] - now.ground_y;
            steps += u32::from(*down && gap > 0.13);
            *down = if *down { gap <= 0.13 } else { gap < 0.07 };
        }
    }
    Some(steps)
}

/// Opened at the right moment the body lands on its feet and stays there. Opened too soon it still has to step after
/// itself or falls.
#[test]
fn good_timing_lands_without_a_stumble() {
    let steady = |open: f32| {
        let all: Vec<_> = PACES
            .iter()
            .flat_map(|&(_, pace, run_up)| [0.0, 0.11, 0.22, 0.33, 0.44].map(|later| Play { pace, run_up: run_up + later, head: [0.0, open], tuck: [0.14, open], ..IN_TIME }))
            .map(steps_after_landing)
            .collect();
        let steady = all.iter().filter(|s| **s == Some(0)).count() as f32 / all.len() as f32;
        println!("[butterfly twist] let go at {open:.2} s: {:.0}% stand where they landed", 100.0 * steady);
        steady
    };
    let [soon, good] = [0.86, 0.97].map(steady);
    assert!(good > 0.85 && soon < good - 0.3, "{soon:.2} {good:.2}");
}

/// The landing foot by foot: how long after the first one the second foot is down (s), how far the chest has turned on by then
/// (degrees), the share of the turn round the vertical that the body still has then, and the share a second after the landing.
fn turns_on(play: Play, right: bool) -> Option<[f32; 4]> {
    let side = if right { -1.0 } else { 1.0 };
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let (mut first, mut second) = (None::<(f32, usize, f32)>, None);
    let (mut line, mut turned) = (None::<Vector<Real>>, 0.0);
    for i in 0..((play.run_up + 3.2) * play.rate) as usize {
        let since = i as f32 / play.rate - play.run_up;
        let k = play.keys(since);
        let now = w.step(1.0 / play.rate, LimbInput { head_turn: -side * k.head_turn.abs(), ..k });
        if now.fall_phase.is_down() {
            return None;
        }
        if w.push.launched || since < 0.9 {
            continue;
        }
        let spin = now.total_angular_momentum[1] * side;
        let down = [now.left_foot_pos, now.right_foot_pos].map(|f| f[1] - now.ground_y < 0.05);
        let Some((at, foot, had)) = first else {
            first = down.iter().position(|d| *d).map(|foot| (since, foot, spin));
            continue;
        };
        let chest = rapier3d::na::UnitQuaternion::from_quaternion(rapier3d::na::Quaternion::from(w.part_pose(BodyPart::Torso).rotation)) * Vector::x();
        let chest = vector![chest.x, 0.0, chest.z];
        if let Some(last) = line.replace(chest) {
            turned += last.cross(&chest).y.atan2(last.dot(&chest)).to_degrees() * side;
        }
        if second.is_none() && down[1 - foot] {
            second = Some([since - at, turned, spin / had]);
        }
        if let (Some([late, turned, share]), true) = (second, since > at + 1.0) {
            return Some([late, turned, share, spin.abs() / had]);
        }
    }
    None
}

/// The foot it jumped off comes down first, and the body turns on over it until the second foot is down. The floor takes the
/// rest of the turn out through both.
#[test]
fn the_body_turns_on_from_the_first_foot_to_the_second() {
    for right in [false, true] {
        for (pace, stick, run_up) in PACES {
            let play = Play { pace: stick, run_up, head: [0.0, 0.97], tuck: [0.14, 0.97], ..IN_TIME };
            let [late, turned, share, left] = turns_on(play, right).expect("it falls");
            println!("[butterfly twist] {pace}, right {right}: second foot {late:.2} s later, {turned:.0} degrees on, with {share:.2} of the turn, {left:.2} a second later");
            assert!((0.13..0.30).contains(&late), "{pace}, right {right}: the second foot is down {late:.2} s later");
            assert!(turned > 50.0, "{pace}, right {right}: it has turned on by {turned:.0} degrees");
            assert!(share > 0.4 && left < 0.15, "{pace}, right {right}: {share:.2} of the turn is left, then {left:.2}");
        }
    }
}
