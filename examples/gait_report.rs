//! Headless gait report (issue #1): runs the ragdoll straight ahead at three input speeds on an
//! empty floor and scores foot skate, contact timing, step frequency/length, pelvis drop and
//! assist force. No rendering.
//!
//! ```text
//! cargo run --release --example gait_report [-- OUTPUT_DIR] [--reference CYCLE_CSV] [--procedural] [--visible]
//!     [--track TRACK_CSV]
//! ```
//!
//! `--reference` makes the ragdoll track a baked mocap cycle (`scripts/bake_mocap_run.py`);
//! `--procedural` forces the old sine gait; `--track` also scores the mocap clip itself;
//! `--visible` adds a row per speed scoring the rendered feet after visual foot locking.
//!
//! Writes one per-frame CSV per speed to OUTPUT_DIR (default `target/gait_report`) and prints a
//! Markdown table. Reference values for trained runners (Burns et al. 2021, Sci. Rep.,
//! https://pmc.ncbi.nlm.nih.gov/articles/PMC8131362) are printed below the table.

use game_tricking::gait_metrics::{analyze, parse_track_csv, record_steady_run_in, GaitStats};
use game_tricking::mocap_reference::RunCycle;
use game_tricking::physics::ParkourWorld;
use std::path::PathBuf;

const SPEEDS: [(&str, f32); 4] = [
    ("slow jog", 0.25),
    ("jog", 0.40),
    ("run", 0.65),
    ("sprint", 1.00),
];

fn row(name: &str, st: &GaitStats, shin: Option<f32>) {
    println!(
        "| {name} | {:.2} | {:.2} | {:.0}% | {:.0} | {:.0} | {:.2} | {:.2} | {:.2} | {:.1} | {:.2} | {:.0}% | {:.0}% | {:.2} | {:.2} | {} |",
        st.speed,
        st.skate_mean,
        st.skate_ratio * 100.0,
        st.contact_time * 1000.0,
        st.flight_time * 1000.0,
        st.duty_factor,
        st.step_freq,
        st.step_length,
        st.pelvis_drop * 100.0,
        st.pelvis_low_point,
        st.double_support * 100.0,
        st.flight_share * 100.0,
        st.assist_share,
        st.assist_horiz_share,
        shin.map_or("-".to_string(), |s| format!("{:.0}%", s * 100.0)),
    );
}

fn main() {
    let mut args = std::env::args().skip(1);
    let mut out_dir = PathBuf::from("target/gait_report");
    let mut reference: Option<String> = None;
    let mut track: Option<String> = None;
    let mut procedural = false;
    let mut show_visible = false;
    while let Some(a) = args.next() {
        match a.as_str() {
            "--reference" => reference = args.next(),
            "--track" => track = args.next(),
            "--procedural" => procedural = true,
            "--visible" => show_visible = true,
            _ => out_dir = PathBuf::from(a),
        }
    }
    std::fs::create_dir_all(&out_dir).expect("create output dir");
    let cycle = reference.map(|p| {
        RunCycle::parse(&std::fs::read_to_string(&p).expect("read reference"))
            .expect("parse reference")
    });

    println!(
        "| input | speed m/s | skate mean m/s | skating frames | contact ms | flight ms | duty | steps/s | step m | pelvis drop cm | low point | double support | flight share | assist/BW | horiz assist/BW | shin contact share |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|");
    if let Some(path) = track {
        let frames = parse_track_csv(&std::fs::read_to_string(&path).expect("read track"))
            .expect("parse track");
        row("mocap clip", &analyze(&frames, 0.0), None);
    }
    for (name, mag) in SPEEDS {
        let mut world = ParkourWorld::new_runway_at(rapier3d::na::Vector3::new(0.0, 0.94, 0.0));
        if procedural {
            world.run_reference = None;
        } else if let Some(c) = &cycle {
            world.run_reference = Some(c.clone());
        }
        let rec = record_steady_run_in(world, mag, 3.0, 10.0);
        let st = analyze(&rec.frames, rec.body_weight);
        std::fs::write(out_dir.join(format!("{name}.csv")), rec.to_csv()).expect("write csv");
        row(
            &format!("{name} ({mag:.2})"),
            &st,
            Some(rec.physics_contact_share()),
        );
        if show_visible {
            let vis = analyze(&rec.visible_frames(), rec.body_weight);
            row(&format!("{name}, visible feet"), &vis, None);
        }
    }
    println!();
    println!("Reference (Burns et al. 2021; 5.0 and 6.4 m/s rows are linear estimates):");
    println!("| speed m/s | contact ms | flight ms | duty | steps/s | step m | pelvis drop cm |");
    println!("|---|---|---|---|---|---|---|");
    println!("| 3.9 | 237 | 132 | 0.32 | 2.72 | 1.42 | 6.7 |");
    println!("| 5.0 | ~205 | ~144 | ~0.29 | ~2.88 | ~1.70 | ~5.9 |");
    println!("| 6.4 | ~165 | ~159 | ~0.26 | ~3.08 | ~2.05 | ~4.9 |");
    println!();
    println!("CSV files: {}", out_dir.display());
}
