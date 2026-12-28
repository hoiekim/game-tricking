//! Trick Studio endpoints for the motion editor: lists, simulates, auto-tunes, saves, and deletes
//! data-driven `.trick` files under `assets/tricks/`.

use std::fmt::Write as _;
use std::path::Path;

use bevy::math::Vec3;
use game_tricking::motion_edits::CurveMode;
use game_tricking::trick_program::{
    is_valid_trick_id, ApproachKind, ArenaKind, ContactMode, ProgramJoint, TrickLibrary,
    TrickProgram, TrickSimResult, TriggerFrom,
};

use crate::quote;

pub const TRICKS_DIR: &str = "assets/tricks";

fn list_fmt<T: std::fmt::Display>(v: impl IntoIterator<Item = T>) -> String {
    let mut s = String::new();
    for x in v {
        let _ = write!(s, "{}{x}", if s.is_empty() { "" } else { "," });
    }
    s
}

/// JSON description of all Trick Studio schemas (26 joints, contacts, approaches, arenas, triggers,
/// curve modes) plus every `.trick` program currently stored in `assets/tricks/`.
pub fn list_json(repo: &Path) -> Result<String, String> {
    let dir = repo.join(TRICKS_DIR);
    let programs = TrickProgram::load_dir(&dir)?;

    let tricks: Vec<String> = programs
        .iter()
        .map(|p| {
            format!(
                "{{\"id\":{},\"title\":{},\"description\":{},\"text\":{}}}",
                quote(&p.id),
                quote(&p.title),
                quote(&p.description),
                quote(&p.to_text())
            )
        })
        .collect();

    let joints: Vec<String> = ProgramJoint::ALL
        .iter()
        .map(|&j| {
            let [lo, hi] = j.range();
            format!(
                "{{\"name\":{},\"label\":{},\"group\":{},\"min\":{lo},\"max\":{hi}}}",
                quote(j.name()),
                quote(j.label()),
                quote(j.group())
            )
        })
        .collect();

    let contacts: Vec<String> = ContactMode::ALL
        .iter()
        .map(|&c| {
            format!(
                "{{\"name\":{},\"label\":{},\"allows_push\":{}}}",
                quote(c.name()),
                quote(c.label()),
                c.allows_push()
            )
        })
        .collect();

    let approaches: Vec<String> = ApproachKind::ALL
        .iter()
        .map(|&a| quote(a.name()))
        .collect();

    let arenas: Vec<String> = ArenaKind::PRESET_NAMES
        .iter()
        .map(|&a| quote(a))
        .collect();

    let trigger_froms: Vec<String> = TriggerFrom::ALL
        .iter()
        .map(|&t| format!("{{\"name\":{},\"label\":{}}}", quote(t.name()), quote(t.label())))
        .collect();

    let curve_modes: Vec<String> = CurveMode::ALL
        .iter()
        .map(|&m| format!("{{\"name\":{},\"label\":{}}}", quote(m.name()), quote(m.label())))
        .collect();

    let template = TrickProgram::blank("custom_trick", "New Custom Trick").to_text();

    Ok(format!(
        "{{\"dir\":{},\"tricks\":[{}],\"joints\":[{}],\"contacts\":[{}],\"approaches\":[{}],\"arenas\":[{}],\"trigger_froms\":[{}],\"curve_modes\":[{}],\"template\":{}}}",
        quote(TRICKS_DIR),
        tricks.join(","),
        joints.join(","),
        contacts.join(","),
        approaches.join(","),
        arenas.join(","),
        trigger_froms.join(","),
        curve_modes.join(","),
        quote(&template),
    ))
}

fn sim_to_json(prog: &TrickProgram, sim: &TrickSimResult) -> String {
    let mm = |v: Vec3| v.to_array().map(|x| (1000.0 * x).round() as i32);
    let frames: Vec<String> = sim
        .frames
        .iter()
        .map(|f| {
            let joints = list_fmt(f.pose.joints().iter().flat_map(|j| mm(*j)));
            let phase_idx = f
                .phase_idx
                .map_or_else(|| "null".into(), |i| i.to_string());
            let phase_name = f
                .phase_name
                .as_deref()
                .map_or_else(|| "null".into(), quote);
            let p = [
                (f.pelvis_pos[0] * 1000.0).round() as i32,
                (f.pelvis_pos[1] * 1000.0).round() as i32,
                (f.pelvis_pos[2] * 1000.0).round() as i32,
            ];
            format!(
                "{{\"j\":[{joints}],\"down\":[{},{}],\"air\":{},\"pi\":{phase_idx},\"pn\":{phase_name},\"p\":[{},{},{}]}}",
                f.planted[0], f.planted[1], f.air, p[0], p[1], p[2]
            )
        })
        .collect();

    let blocks: Vec<String> = sim
        .blocks
        .iter()
        .map(|b| {
            let corner = |k: usize| {
                let sign = |bit: usize| if k >> bit & 1 == 1 { 1.0 } else { -1.0 };
                list_fmt(mm(
                    b.at + b.half * Vec3::new(sign(0), sign(1), sign(2)),
                ))
            };
            format!("[{}]", list_fmt((0..8).map(corner)))
        })
        .collect();

    let launch = sim.launch_ray.map_or_else(
        || "null".into(),
        |r| {
            format!(
                "[{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}]",
                r[0], r[1], r[2], r[3], r[4], r[5]
            )
        },
    );

    let m = sim.metrics;
    format!(
        "{{\"text\":{},\"blocks\":[{}],\"launch\":{launch},\"metrics\":{{\"apex_height\":{:.3},\"air_time\":{:.3},\"total_flip_deg\":{:.1},\"total_twist_deg\":{:.1},\"total_roll_deg\":{:.1},\"landed_on_feet\":{},\"fell\":{},\"hand_touched\":{},\"min_head_clearance\":{:.3},\"final_torso_up\":{:.3},\"push_blocked_count\":{},\"trick_start_s\":{:.3},\"trick_end_s\":{:.3}}},\"frames\":[{}]}}",
        quote(&prog.to_text()),
        blocks.join(","),
        m.apex_height,
        m.air_time,
        m.total_flip_deg,
        m.total_twist_deg,
        m.total_roll_deg,
        m.landed_on_feet,
        m.fell,
        m.hand_touched,
        m.min_head_clearance,
        m.final_torso_up,
        m.push_blocked_count,
        m.trick_start_s,
        m.trick_end_s,
        frames.join(","),
    )
}

/// Parses and simulates a draft `.trick` text in Rapier (resolving any `chain_from` trick from
/// `assets/tricks/`) and returns frame-by-frame JSON.
pub fn play_json(repo: &Path, text: &str) -> Result<String, String> {
    let prog = TrickProgram::parse(text)?;
    let mut lib = TrickLibrary::default();
    if let Ok(all) = TrickProgram::load_dir(&repo.join(TRICKS_DIR)) {
        for t in all {
            lib.upsert(t);
        }
    }
    let sim = prog.simulate_with_library(Some(&lib));
    Ok(sim_to_json(&prog, &sim))
}

/// Runs the fast headless physics landing auto-tuner and returns the tuned `.trick` + simulation.
pub fn autotune_json(text: &str) -> Result<String, String> {
    let prog = TrickProgram::parse(text)?;
    let (tuned, _) = prog.auto_tune();
    let sim = tuned.simulate();
    Ok(sim_to_json(&tuned, &sim))
}

/// Validates and atomically writes `assets/tricks/<id>.trick`.
pub fn save(repo: &Path, text: &str) -> Result<String, String> {
    let prog = TrickProgram::parse(text)?;
    if !is_valid_trick_id(&prog.id) {
        return Err(format!("invalid trick id '{}'", prog.id));
    }
    let dir = repo.join(TRICKS_DIR);
    std::fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    let path = dir.join(format!("{}.trick", prog.id));
    let part = dir.join(format!("{}.trick.part", prog.id));
    let canonical = prog.to_text();
    std::fs::write(&part, &canonical)
        .and_then(|()| std::fs::rename(&part, &path))
        .map_err(|e| format!("can't write {}: {e}", path.display()))?;
    list_json(repo)
}

/// Deletes `assets/tricks/<id>.trick` if it exists.
pub fn delete(repo: &Path, id: &str) -> Result<String, String> {
    let id = id.trim();
    if !is_valid_trick_id(id) {
        return Err(format!("invalid trick id '{id}'"));
    }
    let path = repo.join(TRICKS_DIR).join(format!("{id}.trick"));
    if path.exists() {
        std::fs::remove_file(&path).map_err(|e| format!("can't remove {}: {e}", path.display()))?;
    }
    list_json(repo)
}
