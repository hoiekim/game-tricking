//! Headless obstacle report: runs into every obstacle of `obstacle_cases` and prints what
//! happened to the body.
//!
//! ```text
//! cargo run --release --example obstacle_report [-- CASE]
//! ```
//!
//! Without a case it prints one row per case. With a case name it prints every fourth step.

use game_tricking::falling::FallPhase;
use game_tricking::obstacle_cases::{ObstacleCase, DT};
use game_tricking::physics::BodyPart;

fn main() {
    let only = std::env::args().nth(1);
    println!("| case | speed in | hit at s | first part | speed after 0.1 s | rebound m/s | max lean deg | max trunk pitch | lowest hips | highest rise | into obstacle cm | fall | end up | end speed | end xz |");
    println!("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|");
    for case in ObstacleCase::all() {
        let name = case.name();
        if only.as_deref().is_some_and(|o| !name.starts_with(o)) {
            continue;
        }
        let single = only.as_deref() == Some(name.as_str());
        let mut w = case.start();
        let d = case.course.dir;
        let n = case.course.normal;
        let (mut v_in, mut hit, mut part, mut v_after) = (0.0, None::<f32>, None, None);
        let (mut rebound, mut lean, mut low, mut rise, mut inside) = (0.0_f32, 0.0_f32, 9.0_f32, 0.0_f32, 0.0_f32);
        let mut pitch = 0.0_f32;
        let mut phase = FallPhase::None;
        let mut last = phase;
        let mut fall_at = 0.0;
        let steps = (case.seconds() / DT) as usize;
        let mut tel = w.compute_telemetry();
        for k in 0..steps {
            let t = k as f32 * DT;
            let v_before = w.compute_com_state().1;
            tel = w.step(DT, case.input());
            let (_, v) = w.compute_com_state();
            if hit.is_none() {
                if let Some(p) = w.touches_obstacle() {
                    hit = Some(t);
                    part = Some(p);
                    v_in = v_before.x * d[0] + v_before.z * d[1];
                }
            }
            if let Some(h) = hit {
                if v_after.is_none() && t > h + 0.1 {
                    v_after = Some(v.x * d[0] + v.z * d[1]);
                }
                rebound = rebound.max(v.x * n[0] + v.z * n[1]);
                lean = lean.max(tel.torso_up_dot.clamp(-1.0, 1.0).acos().to_degrees());
                low = low.min(tel.pelvis_pos[1]);
                rise = rise.max(tel.pelvis_pos[1]);
                let torso = w.part_pose(BodyPart::Torso).rotation;
                let up = bevy::prelude::Quat::from_array(torso) * bevy::prelude::Vec3::Y;
                let p = (up.x * d[0] + up.z * d[1]).atan2(up.y).to_degrees();
                if p.abs() > pitch.abs() {
                    pitch = p;
                }
            }
            inside = inside.max(w.visible_depth_in_obstacles());
            if tel.fall_phase != last && single {
                println!("t={t:.2} {last:?} -> {:?}", tel.fall_phase);
            }
            last = tel.fall_phase;
            if tel.fall_phase != FallPhase::None && phase == FallPhase::None {
                fall_at = t;
            }
            if phase == FallPhase::None || tel.fall_phase != FallPhase::None {
                phase = tel.fall_phase;
            }
            if single && k % 4 == 0 {
                println!(
                    "t={t:.2} x={:.2} y={:.2} z={:.2} v=({:+.2},{:+.2},{:+.2}) up={:.2} touch={:?} gnd={} wall={} vault={} rb={:.2} gy={:.2} depth={:.0}cm {:?}",
                    tel.pelvis_pos[0], tel.pelvis_pos[1], tel.pelvis_pos[2], v.x, v.y, v.z, tel.torso_up_dot,
                    w.touches_obstacle(), tel.feet_grounded as u8, tel.wall_contact as u8, tel.obstacle_vault_ready as u8,
                    w.run_blend, tel.ground_y, 100.0 * w.visible_depth_in_obstacles(), tel.fall_phase,
                );
            }
        }
        println!(
            "| {name} | {v_in:.2} | {} | {} | {} | {rebound:.2} | {lean:.0} | {pitch:+.0} | {low:.2} | {rise:.2} | {:.0} | {} | {:.2} | {:.2} | {:.1},{:.1} |",
            hit.map_or("none".into(), |t| format!("{t:.2}")),
            part.map_or("-".into(), |p| format!("{p:?}")),
            v_after.map_or("-".into(), |v| format!("{v:.2}")),
            100.0 * inside,
            if phase == FallPhase::None { "no".into() } else { format!("{phase:?} {fall_at:.2}") },
            tel.torso_up_dot,
            tel.speed_horiz,
            tel.pelvis_pos[0],
            tel.pelvis_pos[2],
        );
    }
}
