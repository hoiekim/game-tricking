//! Motions that happen once: one of the motion guard's scenes, played by the game with the edits
//! on screen and handed to the page frame by frame.

use std::fmt::Write as _;

use bevy::math::Vec3;
use game_tricking::character::RigBone;
use game_tricking::motion_edits::{Gait, RunEdits};
use game_tricking::move_edits::{Effort, Joint, Move};

use crate::guard::scenario::{Kind, Scenario, Throw};
use crate::guard::{measure, scenario, scenes};
use crate::quote;

/// Bones whose axes the page needs to turn a drag into angles.
const TURNED: [RigBone; 7] = [
    RigBone::Pelvis,
    RigBone::Chest,
    RigBone::Head,
    RigBone::LeftUpperArm,
    RigBone::RightUpperArm,
    RigBone::LeftThigh,
    RigBone::RightThigh,
];

/// The guard's scenes don't show every recording of a get up, so these lie differently: a scene to
/// take the rest from, its id, its title, and how the body is dropped.
const OTHER_WAYS_UP: [(&str, &str, &str, [f32; 3], f32); 3] = [
    ("getup-back", "getup-back-2", "Getting up from the back, second way", [1.5, 0.0, -1.0], 1.0),
    ("getup-side", "getup-side-2", "Getting up from the side, second way", [0.9, 0.0, -0.5], 0.8),
    ("getup-side", "getup-side-3", "Getting up from the side, third way", [0.0, 0.0, 1.0], 0.5),
];

fn find(id: &str) -> Option<Scenario> {
    if let Some(s) = scenario::find(id) {
        return Some(Scenario { ..*s });
    }
    let (like, id, _, turned, high) = OTHER_WAYS_UP.into_iter().find(|w| w.1 == id)?;
    let throw = Throw { at: [0.0, high, 0.0], turned, speed: [0.0; 3], spin: [0.0; 3] };
    Some(Scenario { id, throw: Some(throw), ..*scenario::find(like)? })
}

/// The recording that a get up plays without edits. The page follows it when edits change it.
fn way_up(s: &Scenario) -> Vec<Move> {
    let short = Scenario { seconds: 0.2, ..*s };
    let played = short.play(0.0, &RunEdits::default());
    let up = played.live.iter().filter_map(|l| l.moment).find(|m| m.what.is_get_up());
    up.map(|m| m.what).into_iter().collect()
}

/// What a scene lets you edit: its moves, or the turning numbers of a gait.
fn moves(s: &Scenario) -> Vec<Move> {
    match s.id {
        "start-stop" => vec![Move::SetOff, Move::Stop],
        "push-after-bend" => vec![Move::JumpStanding],
        "landing-clean" => vec![Move::Drop, Move::Land],
        "landing-shaky" => vec![Move::Catch],
        "landing-failed" => vec![Move::Catch, Move::Brace],
        _ if s.kind == Kind::Fall => vec![Move::Brace],
        "wall-walk" | "wall-slant-walk" => vec![Move::Meet, Move::AtWall],
        "wall-along-jog" => vec![Move::TurnJog],
        "wall-hit-jog" | "wall-hit-sprint" | "crate-hit-sprint" => vec![Move::Meet, Move::Stagger],
        "trip-pallets-jog" => vec![Move::Stagger, Move::Brace],
        "step-pallet-walk" => vec![Move::StepOver],
        "camera-side-key" => vec![Move::TurnSprint],
        "camera-inverted-back-flip" => vec![Move::BackFlip],
        "cart-front" | "cart-front-bent" | "cartwheel-jump" | "camera-inverted-cart-full" => vec![Move::CartFull],
        _ if matches!(s.kind, Kind::Turn { .. } | Kind::Curve { .. }) => {
            vec![if s.id.ends_with("sprint") { Move::TurnSprint } else { Move::TurnJog }]
        }
        _ if s.kind == Kind::GetUp => way_up(s),
        id => Move::from_name(id).into_iter().collect(),
    }
}

fn gait(s: &Scenario) -> Option<Gait> {
    match s.kind {
        Kind::Turn { .. } | Kind::Curve { .. } if s.id.ends_with("sprint") => Some(Gait::Sprint),
        Kind::Turn { .. } | Kind::Curve { .. } => Some(Gait::Jog),
        Kind::Obstacle if s.id == "wall-along-jog" => Some(Gait::Jog),
        Kind::Camera { .. } if s.id == "camera-side-key" => Some(Gait::Sprint),
        _ => None,
    }
}

/// What to know about editing this one, in the page's words.
fn note(s: &Scenario) -> &'static str {
    let moves = moves(s);
    match s.kind {
        Kind::Turn { .. } | Kind::Curve { .. } => {
            "The steps are the run's own (edit those under Jogging or Sprinting). Here you set how the body takes the turn and its pose through it; planted feet stay locked to the floor while swinging legs follow your edits."
        }
        Kind::Obstacle if gait(s).is_some() => "The steps are the jog's own (edit those under Jogging). Here you set how the body takes the turn and its pose through it, shared with other jog turns.",
        _ if moves.contains(&Move::AtWall) => "The hands come up, and then one pose is held while the character stands at the wall. Palms stay on the wall: sliders and arm edits move them along it and shape the elbows.",
        _ if moves.contains(&Move::Meet) => "You set how the hands come up before the hit, and every body part while stumbling after it. The hit itself is up to physics.",
        _ if moves == [Move::Stagger, Move::Brace] => "You set every body part while stumbling, and where the body reaches in the fall. The hit and the tumble are up to physics.",
        _ if moves == [Move::StepOver] => "The steps are the walk's own, lifted over the pallet. Here you can edit every body part while stepping over it; planted feet stay put while swinging legs follow your edits.",
        _ if moves.contains(&Move::Brace) => "You set how the body braces: where arms, legs, head and back reach before the impact, and how early. After impact the muscles let go and physics does the rest. Every fall shares these edits.",
        _ if moves == [Move::Catch] => "You set what every body part aims for while catching the landing; shifting the legs changes where they step to recover balance.",
        Kind::Landing => "You set what the joints aim for while the body comes down and lands. Every plain landing shares these edits, also those of jumps and tricks.",
        Kind::GetUp => "This follows a recording. Hands and feet on the floor stay on their spots, and lifted arms and legs move with your edits. The game picks the recording by how the body lies.",
        Kind::Camera { .. } => "This scene checks the camera; edits here adjust the underlying motion itself (shared with Turning or Tricks).",
        _ if moves.is_empty() => "You can watch and check this one, but not edit it yet.",
        Kind::Stand => "One pose, held while the character stands.",
        Kind::StartStop => "Edits here also reach the run-up of jumps and tricks. Planted feet stay locked to the floor while swinging legs follow your edits.",
        _ => "You set what the joints aim for. Physics decides the flight, so a tighter tuck turns faster, and a joint can stop short of its aim.",
    }
}

/// Everything the page can show, in the order of the guard's list.
pub fn list_json() -> Result<String, String> {
    let mut out: Vec<String> = Vec::new();
    let mut add = |id: &str, title: &str, group: &str, wanted: &str, gait: Option<Gait>, cycle: bool, moves: &[Move], note: &str| {
        let moves: Vec<String> = moves.iter().map(|m| quote(m.name())).collect();
        out.push(format!(
            "{{\"id\":{},\"title\":{},\"group\":{},\"wanted\":{},\"gait\":{},\"cycle\":{cycle},\"moves\":[{}],\"note\":{}}}",
            quote(id),
            quote(title),
            quote(group),
            quote(wanted),
            gait.map_or("null".into(), |g| quote(g.name())),
            moves.join(","),
            quote(note)
        ));
    };
    for (r, s) in scenes(&[])? {
        match Gait::from_name(&r.id).filter(|_| s.kind == Kind::Gait) {
            Some(g) => {
                // (The guard has no scene for the walk.)
                if g == Gait::Jog {
                    add("walk", "Walking straight ahead", &r.group, "", Some(Gait::Walk), true, &[], "");
                }
                add(&r.id, &r.title, &r.group, &r.wanted, Some(g), true, &[], "");
            }
            None => add(&r.id, &r.title, &r.group, &r.wanted, gait(s), false, &moves(s), note(s)),
        }
        for (_, id, title, ..) in OTHER_WAYS_UP.into_iter().filter(|_| r.id == "getup-side") {
            let s = find(id).ok_or("no such scene")?;
            let note = format!("{} The check for regressions has no scene of its own for this one.", note(&s));
            add(id, title, &r.group, &r.wanted, None, false, &moves(&s), &note);
        }
    }
    Ok(out.join(","))
}

/// The moves with the joints and values that shape them.
pub fn moves_json() -> String {
    let each = Move::ALL.iter().map(|m| {
        let joints: Vec<String> = m.joints().map(|j| quote(j.name())).collect();
        let efforts: Vec<String> = m.efforts().iter().map(|e| quote(e.name())).collect();
        format!(
            "{{\"name\":{},\"label\":{},\"slots\":{},\"step\":{},\"joints\":[{}],\"efforts\":[{}]}}",
            quote(m.name()),
            quote(m.label()),
            m.slots(),
            m.step(),
            joints.join(","),
            efforts.join(",")
        )
    });
    let joints = Joint::ALL.iter().map(|j| {
        format!(
            "{{\"name\":{},\"unit\":{},\"label\":{},\"plus\":{}}}",
            quote(j.name()),
            quote(j.unit()),
            quote(j.label()),
            quote(j.plus())
        )
    });
    let efforts = Effort::ALL.iter().map(|e| {
        format!("{{\"name\":{},\"unit\":{},\"label\":{},\"limit\":{}}}", quote(e.name()), quote(e.unit()), quote(e.label()), e.limit())
    });
    format!(
        "\"moves\":[{}],\"move_joints\":[{}],\"efforts\":[{}]",
        each.collect::<Vec<_>>().join(","),
        joints.collect::<Vec<_>>().join(","),
        efforts.collect::<Vec<_>>().join(",")
    )
}

fn list<T: std::fmt::Display>(v: impl IntoIterator<Item = T>) -> String {
    let mut s = String::new();
    for x in v {
        let _ = write!(s, "{}{x}", if s.is_empty() { "" } else { "," });
    }
    s
}

/// Plays a scene of the guard with these edits.
pub fn play_json(id: &str, edits: &RunEdits) -> Result<String, String> {
    let s = find(id).ok_or("no such scene")?;
    let p = s.play(0.0, edits);
    let mm = |v: Vec3| v.to_array().map(|x| (1000.0 * x).round() as i32);
    let small = |v: Vec3| v.to_array().map(|x| (1000.0 * x).round() / 1000.0);
    let frames = p.track.frames.iter().zip(&p.live).map(|(f, live)| {
        let joints = list(f.pose.joints().iter().flat_map(|j| mm(*j)));
        let axes = list(TURNED.iter().flat_map(|b| {
            let q = f.pose.rot[*b as usize];
            small(q * Vec3::X).into_iter().chain(small(q * Vec3::Z))
        }));
        let moment = live.moment.map_or("null".into(), |m| format!("[{},{:.4},{:.3},{}]", quote(m.what.name()), m.time, m.weight, m.mirrored));
        let air = !live.telemetry.feet_grounded && !live.telemetry.hands_grounded;
        format!("{{\"j\":[{joints}],\"a\":[{axes}],\"down\":[{},{}],\"air\":{air},\"move\":{moment}}}", f.planted[0], f.planted[1])
    });
    let frames: Vec<String> = frames.collect();
    let blocks: Vec<String> = s
        .blocks(&p.track)
        .iter()
        .map(|b| {
            let corner = |k: usize| {
                let sign = |bit: usize| if k >> bit & 1 == 1 { 1.0 } else { -1.0 };
                list(mm(b.at + b.turned * (b.half * Vec3::new(sign(0), sign(1), sign(2)))))
            };
            format!("[{}]", list((0..8).map(corner)))
        })
        .collect();
    let numbers: Vec<String> = measure::measure(&s, &p)
        .iter()
        .filter_map(|(key, value)| Some((measure::number(key)?, value)))
        .map(|(n, v)| format!("[{},{},{},{},{}]", quote(n.key), quote(n.name), quote(n.unit), n.decimals, if v.is_finite() { *v } else { 0.0 }))
        .collect();
    Ok(format!(
        "{{\"view\":[{},{},{},{}],\"focus\":[{},{}],\"blocks\":[{}],\"numbers\":[{}],\"frames\":[{}]}}",
        s.view.around,
        s.view.down,
        s.view.tall,
        s.view.turning,
        s.focus.0,
        s.focus.1,
        blocks.join(","),
        numbers.join(","),
        frames.join(",")
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// What the page offers for a scene is really under way in it at some moment.
    #[test]
    fn every_scene_plays_the_moves_that_can_be_edited_in_it() {
        let started = std::time::Instant::now();
        let list = list_json().unwrap();
        println!("[the list took] {:.2} s", started.elapsed().as_secs_f32());
        let ids = scenes(&[]).unwrap().into_iter().map(|(r, _)| r.id).chain(OTHER_WAYS_UP.map(|w| w.1.to_string()));
        for id in ids {
            assert!(list.contains(&format!("\"id\":{}", quote(&id))), "{id} is missing from the list");
            let s = find(&id).unwrap();
            let ms = moves(&s);
            if s.kind != Kind::Gait {
                assert!(!ms.is_empty(), "{id} has no editable moves");
            }
            let played = s.play(0.0, &RunEdits::default());
            for m in ms {
                assert_eq!(m.joints().count(), Joint::ALL.len(), "{} misses joints", m.name());
                let seen = played.live.iter().filter_map(|l| l.moment).any(|now| now.what == m);
                assert!(seen, "{id} never gets to {}", m.name());
            }
        }
    }
}
