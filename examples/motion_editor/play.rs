//! Motions that happen once: one of the motion guard's scenes, played by the game with the edits
//! on screen and handed to the page frame by frame.

use std::fmt::Write as _;

use bevy::math::Vec3;
use game_tricking::character::RigBone;
use game_tricking::motion_edits::{Gait, RunEdits};
use game_tricking::move_edits::{Effort, Joint, Move, MOVE_STEP};

use crate::guard::scenario::{Kind, Scenario};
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

/// What a scene lets you edit: its moves, or the turning numbers of a gait.
fn moves(s: &Scenario) -> Vec<Move> {
    match s.id {
        "start-stop" => vec![Move::SetOff, Move::Stop],
        "push-after-bend" => vec![Move::JumpStanding],
        id => Move::from_name(id).into_iter().collect(),
    }
}

fn gait(s: &Scenario) -> Option<Gait> {
    match s.kind {
        Kind::Turn { .. } | Kind::Curve { .. } if s.id.ends_with("sprint") => Some(Gait::Sprint),
        Kind::Turn { .. } | Kind::Curve { .. } => Some(Gait::Jog),
        _ => None,
    }
}

/// What to know about editing this one, in the page's words.
fn note(s: &Scenario) -> &'static str {
    match s.kind {
        Kind::Turn { .. } | Kind::Curve { .. } => {
            "The steps are the run's own: edit those under Jogging or Sprinting. Here you set how the body takes the turn."
        }
        Kind::Fall => "You can watch and check this one, but not edit it yet. How a body tumbles is up to physics, so there will be no pose to drag, only how it braces.",
        Kind::Landing | Kind::GetUp => "You can watch and check this one, but not edit it yet.",
        Kind::Camera { .. } => "This one is about the camera. Edit the motion itself under Running or Tricks.",
        _ if moves(s).is_empty() => "You can watch and check this one, but not edit it yet.",
        Kind::Stand => "One pose, held while the character stands.",
        Kind::StartStop => "Edits here also reach the run-up of jumps and tricks.",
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
    }
    Ok(out.join(","))
}

/// The moves with the joints and values that shape them.
pub fn moves_json() -> String {
    let each = Move::ALL.iter().map(|m| {
        let joints: Vec<String> = m.joints().map(|j| quote(j.name())).collect();
        let efforts: Vec<String> = m.efforts().iter().map(|e| quote(e.name())).collect();
        format!(
            "{{\"name\":{},\"label\":{},\"slots\":{},\"joints\":[{}],\"efforts\":[{}]}}",
            quote(m.name()),
            quote(m.label()),
            m.slots(),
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
        "\"step\":{MOVE_STEP},\"moves\":[{}],\"move_joints\":[{}],\"efforts\":[{}]",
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
    let s = scenario::find(id).ok_or("no such scene")?;
    let p = s.play(0.0, edits);
    let mm = |v: Vec3| v.to_array().map(|x| (1000.0 * x).round() as i32);
    let small = |v: Vec3| v.to_array().map(|x| (1000.0 * x).round() / 1000.0);
    let frames = p.track.frames.iter().zip(&p.live).map(|(f, live)| {
        let joints = list(f.pose.joints().iter().flat_map(|j| mm(*j)));
        let axes = list(TURNED.iter().flat_map(|b| {
            let q = f.pose.rot[*b as usize];
            small(q * Vec3::X).into_iter().chain(small(q * Vec3::Z))
        }));
        let moment = live.moment.map_or("null".into(), |m| format!("[{},{:.4},{:.3}]", quote(m.what.name()), m.time, m.weight));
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
    let numbers: Vec<String> = measure::measure(s, &p)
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
