//! Grid sweep over running support/propulsion/friction knobs (issue #1).
//! cargo run --release --example gait_sweep [-- --reference CYCLE_CSV]
//! (without --reference the embedded mocap jog is used)
use game_tricking::gait_metrics::{analyze, record_steady_run_in};
use game_tricking::mocap_reference::RunCycle;
use game_tricking::physics::{LocomotionTuning, ParkourWorld};

fn main() {
    let mut args = std::env::args().skip(1);
    let mut reference = None;
    while let Some(a) = args.next() {
        if a == "--reference" {
            reference = args
                .next()
                .map(|p| RunCycle::parse(&std::fs::read_to_string(p).unwrap()).unwrap());
        }
    }
    println!("| friction | support | propulsion | input | speed | skate | skating | steps/s | step m | flight ms | duty | drop cm | assist/BW | min pelvis m |");
    println!("|---|---|---|---|---|---|---|---|---|---|---|---|---|---|");
    for fr in [0.03_f32, 0.6, 1.1] {
        for sup in [1.0_f32, 0.6, 0.3] {
            for prop in [1.0_f32, 0.5, 0.2] {
                for mag in [0.65_f32, 1.0] {
                    let mut w =
                        ParkourWorld::new_runway_at(rapier3d::na::Vector3::new(0.0, 0.94, 0.0));
                    if reference.is_some() {
                        w.run_reference = reference.clone();
                    }
                    w.locomotion_tuning = LocomotionTuning {
                        run_shin_friction: fr,
                        run_support_scale: sup,
                        run_propulsion_scale: prop,
                        ..Default::default()
                    };
                    let rec = record_steady_run_in(w, mag, 3.0, 6.0);
                    let st = analyze(&rec.frames, rec.body_weight);
                    let up = rec
                        .frames
                        .iter()
                        .map(|f| f.pelvis_pos[1])
                        .fold(f32::MAX, f32::min);
                    println!("| {fr} | {sup} | {prop} | {mag} | {:.2} | {:.2} | {:.0}% | {:.2} | {:.2} | {:.0} | {:.2} | {:.1} | {:.2} | {:.2} |",
                        st.speed, st.skate_mean, st.skate_ratio*100.0, st.step_freq, st.step_length, st.flight_time*1000.0, st.duty_factor, st.pelvis_drop*100.0, st.assist_share, up);
                }
            }
        }
    }
}
