//! Headless push report: runs scripted push-offs and prints what the body really does, so an
//! unprepared jump or a rotation that no motion explains shows up as numbers.
//!
//! ```text
//! cargo run --release --example push_report [-- CASE]
//! ```
//!
//! Without a case it prints one summary row per case. With a case name it prints every frame.

use game_tricking::demo_scripts::PUSH_CASES;
use game_tricking::physics::ParkourWorld;
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

fn main() {
    let only = std::env::args().nth(1);
    println!("| case | takeoff after push s | dip m | peak rise m | travel m | L takeoff | L drift in air | air turn deg | min up | landing up |");
    println!("|---|---|---|---|---|---|---|---|---|---|");
    for (name, height, script) in PUSH_CASES {
        if only.as_deref().is_some_and(|o| o != name) {
            continue;
        }
        let start = if height > 0.0 { vector![0.0, 0.94 + height, 0.0] } else { vector![0.0, 0.94, 0.0] };
        let mut w = ParkourWorld::new_runway_at(start);
        let mut push_t = None;
        let mut takeoff: Option<f32> = None;
        let mut l0 = vector![0.0, 0.0, 0.0];
        let (mut drift, mut turn) = (0.0_f32, 0.0_f32);
        let (mut dip, mut peak, mut min_up) = (9.0_f32, 0.0_f32, 1.0_f32);
        let mut com0 = vector![0.0, 0.0, 0.0];
        let mut com_push = vector![0.0, 0.0, 0.0];
        let mut landed = false;
        let mut landing_up = 1.0_f32;
        for f in 0..150 {
            let t = f as f32 * DT;
            let inp = script(t);
            if inp.push_off && push_t.is_none() {
                push_t = Some(t);
                com_push = w.compute_com_state().0;
            }
            let tel = w.step(DT, inp);
            let (com, vel) = w.compute_com_state();
            let l = w.compute_angular_momentum_com();
            let clear = tel.left_foot_pos[1].min(tel.right_foot_pos[1]) - tel.ground_y;
            let contact = w.foot_floor_contacts();
            if let Some(pt) = push_t {
                if !landed {
                    peak = peak.max(com.y - com_push.y);
                    if takeoff.is_none() {
                        dip = dip.min(com.y - com_push.y);
                    }
                }
                if takeoff.is_none() && clear > 0.07 && !contact[0] && !contact[1] && vel.y > 0.3 {
                    takeoff = Some(t - pt);
                    l0 = l;
                    com0 = com;
                } else if takeoff.is_some() && !landed {
                    if clear < 0.05 || contact[0] || contact[1] {
                        landed = true;
                        landing_up = tel.torso_up_dot;
                    } else {
                        drift = drift.max((l - l0).norm());
                        turn += tel.angular_speed.to_degrees() * DT;
                        min_up = min_up.min(tel.torso_up_dot);
                    }
                }
            }
            if only.is_some() {
                let j = w.measure_joint_angles();
                println!(
                    "t={t:.3} push={} gnd={} contact={contact:?} clear={clear:+.3} pelvis_y={:.3} com_y={:.3} v=({:+.2},{:+.2},{:+.2}) L=({:+.1},{:+.1},{:+.1}) spine=({:+.0},{:+.0},{:+.0}) knees=({:+.0},{:+.0}) hips=({:+.0},{:+.0}) up={:+.2} w={:.1}",
                    inp.push_off as u8, tel.feet_grounded as u8, tel.pelvis_pos[1], com.y, vel.x, vel.y, vel.z, l.x, l.y, l.z,
                    j.spine[0].to_degrees(), j.spine[1].to_degrees(), j.spine[2].to_degrees(),
                    j.l_knee_x.to_degrees(), j.r_knee_x.to_degrees(),
                    j.l_hip[0].to_degrees(), j.r_hip[0].to_degrees(), tel.torso_up_dot, tel.angular_speed,
                );
            }
        }
        let end = w.compute_com_state().0;
        let travel = if takeoff.is_some() { ((end.x - com0.x).powi(2) + (end.z - com0.z).powi(2)).sqrt() } else { 0.0 };
        println!(
            "| {name} | {} | {:.2} | {:.2} | {:.2} | {:.1} | {:.1} | {:.0} | {:.2} | {:+.2} |",
            takeoff.map_or("none".into(), |t| format!("{t:.2}")),
            dip, peak, travel, l0.norm(), drift, turn, min_up, landing_up,
        );
    }
}
