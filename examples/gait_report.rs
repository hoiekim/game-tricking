//! Headless gait report (issue #1): runs the ragdoll straight ahead at three input speeds on an
//! empty floor and scores foot skate, contact timing, step frequency/length, pelvis drop and
//! assist force. No rendering.
//!
//! ```text
//! cargo run --release --example gait_report [-- OUTPUT_DIR]
//! ```
//!
//! Writes one per-frame CSV per speed to OUTPUT_DIR (default `target/gait_report`) and prints a
//! Markdown table. Reference values for trained runners (Burns et al. 2021, Sci. Rep.,
//! https://pmc.ncbi.nlm.nih.gov/articles/PMC8131362) are printed below the table.

use game_tricking::gait_metrics::{analyze, record_steady_run};
use std::path::PathBuf;

const SPEEDS: [(&str, f32); 3] = [("jog", 0.40), ("run", 0.65), ("sprint", 1.00)];

fn main() {
    let out_dir = std::env::args()
        .nth(1)
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("target/gait_report"));
    std::fs::create_dir_all(&out_dir).expect("create output dir");

    println!(
        "| input | speed m/s | skate mean m/s | skating frames | contact ms | flight ms | duty | steps/s | step m | pelvis drop cm | low point | double support | flight share | assist/BW | horiz assist/BW | shin contact share |"
    );
    println!("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|");
    for (name, mag) in SPEEDS {
        let rec = record_steady_run(mag, 3.0, 10.0);
        let st = analyze(&rec.frames, rec.body_weight);
        let path = out_dir.join(format!("{name}.csv"));
        std::fs::write(&path, rec.to_csv()).expect("write csv");
        println!(
            "| {name} ({mag:.2}) | {:.2} | {:.2} | {:.0}% | {:.0} | {:.0} | {:.2} | {:.2} | {:.2} | {:.1} | {:.2} | {:.0}% | {:.0}% | {:.2} | {:.2} | {:.0}% |",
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
            rec.physics_contact_share() * 100.0,
        );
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
