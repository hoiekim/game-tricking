//! The parts of a cartwheel into a flip that a plain flip doesn't have: the time on the hands, the way
//! from there onto the feet, and the twist after the jump.

use bevy::math::Vec3;

use super::person::{bend, folded, trunk, Flight, LIFTED};
use super::track::*;

/// Lower than this, a hand is on the floor (m).
const TOUCHES: f32 = 0.05;

/// When the first hand touches the floor, the last one leaves it, and the second foot is back on it (s).
#[derive(Clone, Copy, Debug)]
pub struct Hands {
    pub down: f32,
    pub up: f32,
    pub feet: f32,
    /// How long the first foot was there before the second.
    pub alone: f32,
}

/// A hand on the floor, with the body upside down above it.
pub fn holds(f: &Frame) -> bool {
    let j = f.pose.joints();
    trunk(&j).y < 0.0 && {
        let skin = f.pose.skin_heights();
        WRIST.iter().any(|&w| skin[w] < TOUCHES)
    }
}

/// The hands on the floor before a take-off at `off`, if it comes out of a cartwheel.
pub fn before(track: &Track, off: f32) -> Option<Hands> {
    let end = ((off * FPS) as usize).min(track.frames.len());
    let from = end.saturating_sub((1.6 * FPS) as usize);
    let held: Vec<usize> = (from..end).filter(|&i| holds(&track.frames[i])).collect();
    let (&down, &last) = (held.first()?, held.last()?);
    // (A hand that only brushes the floor carries nobody.)
    if held.len() < 4 {
        return None;
    }
    let lands = |s: usize| {
        (last + 1..end).find(|&i| {
            let skin = track.frames[i].pose.skin_heights();
            skin[ANKLE[s]].min(skin[TOE[s]]) < LIFTED
        })
    };
    let (a, b) = (lands(0).unwrap_or(end), lands(1).unwrap_or(end));
    let s = |i: usize| i as f32 / FPS;
    Some(Hands { down: s(down), up: s(last + 1), feet: s(a.max(b)), alone: s(a.abs_diff(b)) })
}

/// The angle between the legs, hip to ankle (deg).
fn split(j: &[Vec3; N]) -> f32 {
    (j[ANKLE[0]] - j[HIP[0]]).angle_between(j[ANKLE[1]] - j[HIP[1]]).to_degrees()
}

/// How far the chest has turned about the body's own length by each frame from `a` to `b` (deg).
fn twisted(track: &Track, a: f32, b: f32) -> Vec<f32> {
    let n = ((b - a) * FPS).round().max(1.0) as usize;
    let mut sum = vec![0.0];
    for i in 0..n {
        let [p, q] = [i, i + 1].map(|k| track.pose(a + k as f32 / FPS).rot[2]);
        let step = p.inverse() * q;
        let step = if step.w < 0.0 { -step } else { step };
        sum.push(sum[i] + 2.0 * step.y.atan2(step.w).to_degrees());
    }
    sum
}

pub fn traits(track: &Track, f: Flight, h: Hands) -> Vec<(&'static str, f32)> {
    let over = |a: f32, b: f32| {
        let n = ((b - a) * FPS).round().max(0.0) as usize;
        (0..=n).map(move |i| track.pose(a + i as f32 / FPS).joints())
    };
    let most = |v: &mut dyn Iterator<Item = f32>| v.fold(f32::MIN, f32::max);
    let elbows = |j: [Vec3; N]| 0.5 * (0..2).map(|s| bend(&j, SHOULDER[s], ELBOW[s], WRIST[s])).sum::<f32>();
    let part = |share: f32| f.off + share * (f.on - f.off);
    let wrap: Vec<f32> = over(part(0.3), part(0.6))
        .map(|j| {
            let chest = 0.5 * (j[SHOULDER[0]] + j[SHOULDER[1]]) - 0.15 * trunk(&j).normalize_or(Vec3::Y);
            50.0 * WRIST.iter().map(|&w| (j[w] - chest).length()).sum::<f32>()
        })
        .collect();
    let twist = twisted(track, f.off, f.on);
    let twist = |share: f32| twist[((twist.len() - 1) as f32 * share).round() as usize] * twist[twist.len() - 1].signum();
    vec![
        ("hands_time", h.up - h.down),
        ("split", most(&mut over(h.down, h.up).map(|j| split(&j)))),
        ("elbows_give", most(&mut over(h.down, h.up).map(elbows))),
        ("legs_down", most(&mut over(h.up - 0.1, h.feet - 0.02).map(|j| split(&j)))),
        ("snap_time", h.feet - h.up),
        ("snap_fold", most(&mut over(h.up, h.feet).map(|j| folded(&j)))),
        ("one_foot_first", h.alone),
        ("both_feet_time", f.off - h.feet),
        ("legs_apart", most(&mut over(part(0.1), part(0.85)).map(|j| split(&j)))),
        ("hands_to_chest", wrap.iter().sum::<f32>() / wrap.len() as f32),
        ("twisted_quarter", twist(0.25)),
        ("twisted_half", twist(0.5)),
        ("twisted_three_quarters", twist(0.75)),
        ("twisted_whole", twist(1.0)),
    ]
}

#[cfg(test)]
mod tests {
    use std::path::Path;

    use bevy::math::Quat;
    use game_tricking::get_up::BonePose;

    use super::super::person::{compare, flight, folder, load, Gaps, Take};
    use super::super::scenes;
    use super::*;

    fn person() -> Vec<Take> {
        load(&folder(Path::new(env!("CARGO_MANIFEST_DIR"))), "cart-full").unwrap()
    }

    #[test]
    fn a_cartwheel_has_hands_and_a_flip_has_none() {
        let all = person();
        let (f, h) = (all[0].flight, all[0].flight.hands.unwrap());
        assert!(h.down < h.up && h.up < h.feet && h.feet < f.off && f.off < f.on, "{f:?}");
        assert!((0.4..0.9).contains(&(h.up - h.down)) && h.feet - h.up < 0.25, "{h:?}");
        let flip = load(&folder(Path::new(env!("CARGO_MANIFEST_DIR"))), "back-flip").unwrap();
        assert!(flip.iter().all(|t| t.flight.hands.is_none()));
    }

    /// What was wrong with the game's Cart-Full, put into the people's: the number for it finds it.
    #[test]
    fn each_fault_of_the_old_cart_full_has_its_number() {
        let req = &scenes(&["cart-full".into()]).unwrap()[0].0;
        let all = person();
        let (f, h) = (all[0].flight, all[0].flight.hands.unwrap());
        let found = |from: f32, to: f32, spoil: &dyn Fn(&mut BonePose, f32)| {
            let mut track = all[0].track.clone();
            for (i, frame) in track.frames.iter_mut().enumerate() {
                let t = i as f32 / FPS;
                if (from..=to).contains(&t) {
                    spoil(&mut frame.pose, (t - from) / (to - from));
                }
            }
            assert!(flight(&track).is_some());
            let off = compare(req, &track, &all, &Gaps::default()).unwrap();
            off.iter().filter(|l| l.worse()).map(|l| l.key).collect::<Vec<_>>()
        };
        assert!(found(0.0, 0.0, &|_, _| {}).is_empty());
        let mid = 0.5 * (f.off + f.on);
        // One leg stretched forward and one back, in the middle of the twist.
        let scissor = found(mid - 0.1, mid + 0.1, &|p, _| {
            (13..=16).for_each(|b| p.rot[b] = p.rot[0] * Quat::from_rotation_x(0.9));
            (17..=20).for_each(|b| p.rot[b] = p.rot[0] * Quat::from_rotation_x(-0.9));
        });
        assert!(scissor.contains(&"legs_apart"), "{scissor:?}");
        let arms = found(f.off, f.on, &|p, _| {
            (6..=8).for_each(|b| p.rot[b] = p.rot[2] * Quat::from_rotation_z(-1.5));
            (10..=12).for_each(|b| p.rot[b] = p.rot[2] * Quat::from_rotation_z(1.5));
        });
        assert!(arms.contains(&"hands_to_chest"), "{arms:?}");
        // Only half round by the end.
        let half = found(f.off, f.on, &|p, u| {
            let back = Quat::from_axis_angle(p.rot[2] * Vec3::Y, 0.75 * std::f32::consts::TAU * u);
            p.rot.iter_mut().for_each(|r| *r = back * *r);
        });
        assert!(half.iter().any(|k| k.starts_with("twisted_")), "twist {half:?}");
        // Straight as a board between the hands and the feet.
        let board = found(h.up - 0.03, h.feet + 0.12, &|p, _| (13..=20).for_each(|b| p.rot[b] = p.rot[0]));
        assert!(board.contains(&"snap_fold"), "board {board:?}");
    }
}
