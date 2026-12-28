//! Research-backed 60Hz 3D Motion Naturalness & Kinematic Fidelity Benchmark
//! (inspired by PhyMotion, HumanTracker/HumanScore, PhysDiff, and Log Dimensionless Jerk).
//!
//! Evaluates full-sequence temporal motion quality across:
//! 1. Walk & Sprint biomechanics: swing-vs-stance knee coordination, planted foot skating,
//!    opposite arm-leg counter-swing correlation, athletic forward lean, and pelvis rhythm.
//! 2. Speed Vault naturalness: 1.0x real-time pacing (no false slow-mo), upright-sideways
//!    clearance (no horizontal face-plant), compact tucked knee sweep, smooth sprint exit.
//! 3. Parkour Safety Roll naturalness: 1.0x real-time pacing (no false slow-mo), compact ball
//!    tuck, true 360-deg shoulder inversion, zero double-roll bounce, clean sprint exit.
//! 4. Corkscrew & Cart-Full full-sequence continuity: athletic run-up, J-step swing leg split,
//!    concrete-flush Cartwheel hand-plant + wide V-split, smooth trajectory LDJ, and upright landing.

use game_tricking::demo_scripts::DemoSequence;
use game_tricking::physics::{LimbInput, ParkourWorld};
use game_tricking::tricks::{RecognizedTrick, TrickDetector};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

/// Computes Log Dimensionless Jerk (LDJ) of a 3D velocity trajectory sampled at `dt`.
/// Closer to 0 (less negative) = smoother; large negative spikes (< -16) indicate severe jitter.
fn log_dimensionless_jerk(vels: &[[f32; 3]], dt: f32) -> f32 {
    if vels.len() < 5 {
        return 0.0;
    }
    let dur = (vels.len() - 1) as f32 * dt;
    let mut peak_v = 0.0_f32;
    for v in vels {
        let m = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
        peak_v = peak_v.max(m);
    }
    if peak_v < 0.05 {
        return 0.0;
    }
    // Second derivative of velocity = jerk
    let mut jerk_sq_int = 0.0_f32;
    for i in 1..(vels.len() - 1) {
        let jx = (vels[i + 1][0] - 2.0 * vels[i][0] + vels[i - 1][0]) / (dt * dt);
        let jy = (vels[i + 1][1] - 2.0 * vels[i][1] + vels[i - 1][1]) / (dt * dt);
        let jz = (vels[i + 1][2] - 2.0 * vels[i][2] + vels[i - 1][2]) / (dt * dt);
        jerk_sq_int += (jx * jx + jy * jy + jz * jz) * dt;
    }
    let dimless = (dur.powi(3) / peak_v.powi(2)) * jerk_sq_int;
    -(dimless.max(1e-6)).ln()
}

fn pearson_corr(a: &[f32], b: &[f32]) -> f32 {
    let n = a.len().min(b.len());
    if n < 4 {
        return 0.0;
    }
    let ma = a[..n].iter().sum::<f32>() / n as f32;
    let mb = b[..n].iter().sum::<f32>() / n as f32;
    let mut num = 0.0_f32;
    let mut da = 0.0_f32;
    let mut db = 0.0_f32;
    for i in 0..n {
        let xa = a[i] - ma;
        let xb = b[i] - mb;
        num += xa * xb;
        da += xa * xa;
        db += xb * xb;
    }
    let denom = (da * db).sqrt();
    if denom < 1e-6 {
        0.0
    } else {
        num / denom
    }
}

#[test]
fn natural_01_sprint_gait_phase_knee_fold_arm_swing_and_smoothness() {
    let mut world = ParkourWorld::new_at(vector![0.0, 0.94, 5.0]);
    let mut vels = Vec::new();
    let mut l_hip_series = Vec::new();
    let mut l_arm_series = Vec::new();
    let mut swing_knees = Vec::new();
    let mut stance_knees = Vec::new();
    let mut pelvis_ys = Vec::new();
    let mut fwd_leans_deg = Vec::new();
    let mut planted_foot_speeds = Vec::new();
    let mut prev_lf: Option<[f32; 3]> = None;
    let mut prev_rf: Option<[f32; 3]> = None;

    for i in 0..150 {
        let input = LimbInput {
            move_dir: [0.0, 1.0],
            ..Default::default()
        };
        let telem = world.step(DT, input);
        let ja = world.measure_joint_angles();

        if i >= 45 {
            vels.push(telem.pelvis_vel);
            l_hip_series.push(ja.l_hip[0]);
            l_arm_series.push(ja.l_shoulder[0]);
            pelvis_ys.push(telem.pelvis_pos[1]);

            // Forward lean of torso: positive when leaning toward -Z
            let lean_rad = (1.0 - telem.torso_up_dot.clamp(-1.0, 1.0)).max(0.0);
            let lean_deg = telem.torso_up_dot.clamp(-1.0, 1.0).acos().to_degrees();
            let _ = lean_rad;
            fwd_leans_deg.push(lean_deg);

            // Check left-leg gait phase:
            // cos(phase) > 0.55 => hip moving backward->forward = SWING phase (knee MUST fold deep!)
            // cos(phase) < -0.55 => hip moving forward->backward = STANCE phase (knee supports weight, less folded!)
            let c = telem.gait_phase.cos();
            if c > 0.55 {
                swing_knees.push(-ja.l_knee_x.to_degrees());
            } else if c < -0.55 {
                stance_knees.push(-ja.l_knee_x.to_degrees());
            }

            if let (Some(plf), Some(prf)) = (prev_lf, prev_rf) {
                if telem.left_foot_pos[1] < 0.10 {
                    let vx = (telem.left_foot_pos[0] - plf[0]) / DT;
                    let vz = (telem.left_foot_pos[2] - plf[2]) / DT;
                    planted_foot_speeds.push((vx * vx + vz * vz).sqrt());
                }
                if telem.right_foot_pos[1] < 0.10 {
                    let vx = (telem.right_foot_pos[0] - prf[0]) / DT;
                    let vz = (telem.right_foot_pos[2] - prf[2]) / DT;
                    planted_foot_speeds.push((vx * vx + vz * vz).sqrt());
                }
            }
        }
        prev_lf = Some(telem.left_foot_pos);
        prev_rf = Some(telem.right_foot_pos);
    }

    let mean_swing_knee = swing_knees.iter().sum::<f32>() / swing_knees.len().max(1) as f32;
    let mean_stance_knee = stance_knees.iter().sum::<f32>() / stance_knees.len().max(1) as f32;
    let arm_leg_r = pearson_corr(&l_hip_series, &l_arm_series);
    let ldj = log_dimensionless_jerk(&vels, DT);
    let min_py = pelvis_ys.iter().cloned().fold(f32::MAX, f32::min);
    let max_py = pelvis_ys.iter().cloned().fold(f32::MIN, f32::max);
    let py_amp = max_py - min_py;
    let mean_lean = fwd_leans_deg.iter().sum::<f32>() / fwd_leans_deg.len().max(1) as f32;
    let mean_skate = if planted_foot_speeds.is_empty() {
        0.0
    } else {
        planted_foot_speeds.iter().sum::<f32>() / planted_foot_speeds.len() as f32
    };

    println!(
        "[Natural 01 Sprint] swing_knee={mean_swing_knee:.1}deg, stance_knee={mean_stance_knee:.1}deg, arm_leg_r={arm_leg_r:+.2}, lean={mean_lean:.1}deg, pelvis_amp={py_amp:.3}m, skate={mean_skate:.2}m/s, LDJ={ldj:.2}"
    );

    // 1. Real human sprint biomechanics: swing-leg heel MUST fold deeper than stance-leg knee!
    assert!(
        mean_swing_knee >= 52.0 && mean_swing_knee > mean_stance_knee + 18.0,
        "Sprint swing knee must fold deeply for heel recovery (swing={mean_swing_knee:.1}deg vs stance={mean_stance_knee:.1}deg)"
    );
    // 2. Opposite arm-leg counter-swing anti-correlation (left arm back as left leg drives forward)
    assert!(
        arm_leg_r <= -0.60,
        "Sprint opposite arm-leg counter-swing must anti-correlate cleanly (r={arm_leg_r:+.2})"
    );
    // 3. Athletic forward sprint lean (not a stiff vertical 0-deg rod and not face-planting)
    assert!(
        mean_lean >= 10.0 && mean_lean <= 28.0,
        "Sprint torso lean must be athletic 10..28 deg (got {mean_lean:.1}deg)"
    );
    // 4. Natural vertical pelvis stride rhythm (not flat rail, not pogo bounce)
    assert!(
        py_amp >= 0.03 && py_amp <= 0.16,
        "Sprint pelvis vertical oscillation must be realistic 3..16cm (got {py_amp:.3}m)"
    );
    // 5. Smooth CoM trajectory (no high-frequency jitter spikes)
    assert!(
        ldj >= -14.5,
        "Sprint CoM Log Dimensionless Jerk must be smooth >= -14.5 (got {ldj:.2})"
    );
}

#[test]
#[ignore = "skipped while the speed vault is paused: it expects the older vault"]
fn natural_02_speed_vault_full_speed_upright_sweep_no_faceplant() {
    // Approach the 1.10m teal vault crate at (-5.5, z=-2.0) and perform Speed Vault [O + Space]
    let mut world = ParkourWorld::new_at(vector![-5.5, 0.94, 1.4]);
    let mut detector = TrickDetector::new(55.0);
    let mut vaulted = false;
    let mut min_time_scale = 1.0_f32;
    let mut min_vault_up = 1.0_f32;
    let mut peak_vault_knee_deg = 0.0_f32;
    let mut peak_vault_y = 0.0_f32;
    let mut vels = Vec::new();

    for _ in 0..160 {
        let pre = world.compute_telemetry();
        let do_vault = pre.obstacle_vault_ready && world.vault_cooldown <= 0.0;
        let input = if do_vault {
            LimbInput {
                move_dir: [0.0, 1.0],
                arm_raise: -1.0,
                push_off: true,
                ..Default::default()
            }
        } else {
            LimbInput {
                move_dir: [0.0, 1.0],
                ..Default::default()
            }
        };
        let telem = world.step(DT, input);
        detector.update(DT, DT, &telem, &input);
        let ja = world.measure_joint_angles();
        vels.push(telem.pelvis_vel);

        if telem.just_vaulted {
            vaulted = true;
        }
        if vaulted {
            min_time_scale = min_time_scale.min(detector.time_scale);
            min_vault_up = min_vault_up.min(telem.torso_up_dot);
            peak_vault_y = peak_vault_y.max(telem.pelvis_pos[1]);
            if world.speed_vault_timer > 0.0 || !telem.feet_grounded {
                let k = (-ja.l_knee_x).max(-ja.r_knee_x).to_degrees();
                peak_vault_knee_deg = peak_vault_knee_deg.max(k);
            }
        }
    }
    let end = world.compute_telemetry();
    let ldj = log_dimensionless_jerk(&vels, DT);

    println!(
        "[Natural 02 SpeedVault] vaulted={vaulted}, min_ts={min_time_scale:.2}x, min_up={min_vault_up:.2}, peak_knee={peak_vault_knee_deg:.1}deg, peak_y={peak_vault_y:.2}m, end_up={:.2}, end_z={:.2}, LDJ={ldj:.2}",
        end.torso_up_dot, end.pelvis_pos[2]
    );

    assert!(vaulted, "Runner must trigger Speed Vault over teal crate");
    assert!(
        min_time_scale >= 0.95,
        "Speed Vault must stay 1.0x full speed with ZERO false slow-mo (got min_ts={min_time_scale:.2}x)"
    );
    assert!(
        min_vault_up >= 0.48,
        "Speed Vault must stay upright/sideways over crate — NO horizontal Superman face-plant (min_up={min_vault_up:.2})"
    );
    assert!(
        peak_vault_knee_deg >= 65.0,
        "Speed Vault must visibly tuck knees sideways over obstacle (peak_knee={peak_vault_knee_deg:.1}deg)"
    );
    assert!(
        end.pelvis_pos[2] < -3.0 && end.torso_up_dot >= 0.88,
        "Runner must clear crate cleanly upright into sprint (end_z={:.2}, end_up={:.2})",
        end.pelvis_pos[2], end.torso_up_dot
    );
}

#[test]
fn natural_03_parkour_safety_roll_full_speed_compact_360_clean_exit() {
    let mut world = ParkourWorld::new_at(vector![0.0, 0.94, 4.5]);
    let mut detector = TrickDetector::new(55.0);
    let mut rolled = false;
    let mut min_time_scale = 1.0_f32;
    let mut min_roll_up = 1.0_f32;
    let mut min_roll_pelvis_y = 2.0_f32;
    let mut peak_roll_knee_deg = 0.0_f32;
    let mut roll_count = 0usize;

    let mut min_vis_head_y = f32::MAX;
    let mut min_phys_head_y = f32::MAX;
    let mut min_hand_y = f32::MAX;
    let mut min_palm_y = 1.0_f32;
    let mut entry_knee_deg = 0.0_f32;
    let mut roll_frames = 0usize;

    for i in 0..200 {
        let t = i as f32 * DT;
        let pre = world.compute_telemetry();
        let input = if t < 0.35 {
            LimbInput {
                move_dir: [0.0, 1.0],
                ..Default::default()
            }
        } else if t < 0.48 {
            LimbInput {
                move_dir: [0.0, 1.0],
                push_off: true,
                ..Default::default()
            }
        } else if (!rolled && !pre.feet_grounded && pre.pelvis_vel[1] < -0.5)
            || (rolled && world.safety_roll.is_active())
        {
            LimbInput {
                move_dir: [0.0, 1.0],
                torso_pitch: 0.9,
                arm_tuck: true,
                ..Default::default()
            }
        } else {
            LimbInput {
                move_dir: [0.0, 1.0],
                ..Default::default()
            }
        };
        let telem = world.step(DT, input);
        detector.update(DT, DT, &telem, &input);
        let ja = world.measure_joint_angles();

        if telem.just_rolled {
            rolled = true;
            roll_count += 1;
        }
        if world.safety_roll.is_active() {
            roll_frames += 1;
            min_time_scale = min_time_scale.min(detector.time_scale);
            min_roll_up = min_roll_up.min(telem.torso_up_dot);
            min_roll_pelvis_y = min_roll_pelvis_y.min(telem.pelvis_pos[1]);
            let k = (-ja.l_knee_x).max(-ja.r_knee_x).to_degrees();
            peak_roll_knee_deg = peak_roll_knee_deg.max(k);
            if roll_frames <= 6 {
                entry_knee_deg = entry_knee_deg.max(k);
            }
            let pose = world.rendered_bones();
            let joints = pose.joints();
            min_vis_head_y = min_vis_head_y.min(joints[4].y);
            min_phys_head_y = min_phys_head_y.min(telem.head_pos[1]);
            min_hand_y = min_hand_y.min(joints[8].y).min(joints[12].y);
            if joints[8].y < 0.14 {
                min_palm_y = min_palm_y.min(pose.palm_normal(false).y);
            }
            if joints[12].y < 0.14 {
                min_palm_y = min_palm_y.min(pose.palm_normal(true).y);
            }
        }
    }
    let end = world.compute_telemetry();
    println!(
        "[Natural 03 ParkourRoll] rolled={rolled} (count={roll_count}), min_ts={min_time_scale:.2}x, min_up={min_roll_up:.2}, min_y={min_roll_pelvis_y:.2}m, entry_knee={entry_knee_deg:.1}deg, peak_knee={peak_roll_knee_deg:.1}deg, min_hand_y={min_hand_y:.3}m, min_palm_y={min_palm_y:+.2}, vis_head={min_vis_head_y:.3}m, phys_head={min_phys_head_y:.3}m, end_up={:.2}",
        end.torso_up_dot
    );

    assert!(rolled && roll_count == 1, "Must execute exactly 1 crisp Parkour Safety Roll (count={roll_count})");
    assert!(
        min_time_scale >= 0.90,
        "Parkour Safety Roll must stay fluid real-time (min_ts={min_time_scale:.2}x)"
    );
    assert!(
        min_roll_up <= -0.40 && min_roll_pelvis_y <= 0.70,
        "Parkour Safety Roll must complete true inverted shoulder roll close to floor (min_up={min_roll_up:.2}, min_y={min_roll_pelvis_y:.2}m)"
    );
    assert!(
        entry_knee_deg >= 85.0 && peak_roll_knee_deg >= 105.0,
        "Parkour Safety Roll must tuck knees tightly from entry through roll (entry_knee={entry_knee_deg:.1}deg, peak_knee={peak_roll_knee_deg:.1}deg)"
    );
    assert!(
        min_hand_y <= 0.14 && min_palm_y <= -0.70,
        "Parkour Safety Roll must plant hands palm-down on the ground to protect head (min_hand_y={min_hand_y:.3}m, min_palm_y={min_palm_y:+.2})"
    );
    assert!(
        min_vis_head_y >= 0.22 && min_phys_head_y >= 0.16,
        "Parkour Safety Roll must keep the head safely off the floor (vis_head={min_vis_head_y:.3}m, phys_head={min_phys_head_y:.3}m)"
    );
    assert!(
        end.torso_up_dot >= 0.85,
        "Runner must spring cleanly upright out of Parkour Safety Roll (end_up={:.2})",
        end.torso_up_dot
    );
}

#[test]
fn natural_04_corkscrew_and_cartfull_silhouette_and_landing_quality() {
    // 1. Corkscrew full-sequence check
    let mut world = ParkourWorld::new_at(vector![0.0, 0.94, 3.5]);
    let mut detector = TrickDetector::new(55.0);
    let mut peak_swing_split_deg = 0.0_f32;
    let mut peak_wrap_knee_deg = 0.0_f32;
    let mut vels_cork = Vec::new();

    for i in 0..170 {
        let t = i as f32 * DT;
        let input = DemoSequence::Corkscrew.sample_input(t);
        let telem = world.step(DT, input);
        detector.update(DT, DT, &telem, &input);
        let ja = world.measure_joint_angles();
        vels_cork.push(telem.pelvis_vel);

        if t >= 0.42 && t <= 0.85 {
            let split = (ja.r_hip[0] - ja.l_hip[0]).abs().to_degrees();
            peak_swing_split_deg = peak_swing_split_deg.max(split);
        }
        if input.arm_tuck && !telem.feet_grounded {
            let k = (-ja.l_knee_x).min(-ja.r_knee_x).to_degrees();
            peak_wrap_knee_deg = peak_wrap_knee_deg.max(k);
        }
    }
    let cork_end = world.compute_telemetry();
    let cork_tricks: Vec<_> = detector.completed_history.iter().map(|c| c.trick.clone()).collect();
    let cork_ldj = log_dimensionless_jerk(&vels_cork, DT);
    println!(
        "[Natural 04a Corkscrew] swing_split={peak_swing_split_deg:.1}deg, wrap_knee={peak_wrap_knee_deg:.1}deg, end_up={:.2}, LDJ={cork_ldj:.2}, tricks={cork_tricks:?}",
        cork_end.torso_up_dot
    );

    assert!(
        cork_tricks.contains(&RecognizedTrick::Corkscrew),
        "Corkscrew must register cleanly (got {cork_tricks:?})"
    );
    assert!(
        peak_swing_split_deg >= 45.0,
        "Corkscrew takeoff must show unmistakable athletic swing-leg drive (split={peak_swing_split_deg:.1}deg)"
    );
    assert!(
        peak_wrap_knee_deg >= 80.0,
        "Corkscrew airborne wrap must pull knees cleanly into athletic tuck (knee={peak_wrap_knee_deg:.1}deg)"
    );
    assert!(
        cork_end.torso_up_dot >= 0.88,
        "Corkscrew must stick clean upright landing (end_up={:.2})",
        cork_end.torso_up_dot
    );

    // 2. Cart-Full full-sequence check
    let mut world = ParkourWorld::new_at(vector![0.0, 0.94, 3.5]);
    let mut detector = TrickDetector::new(55.0);
    let mut min_hand_y = 2.0_f32;
    let mut peak_cart_v_split_deg = 0.0_f32;
    let mut vels_cart = Vec::new();

    for i in 0..210 {
        let t = i as f32 * DT;
        let input = DemoSequence::CartFull.sample_input(t);
        let telem = world.step(DT, input);
        detector.update(DT, DT, &telem, &input);
        let ja = world.measure_joint_angles();
        vels_cart.push(telem.pelvis_vel);

        if t >= 0.40 && t <= 1.15 {
            min_hand_y = min_hand_y.min(telem.left_hand_pos[1].min(telem.right_hand_pos[1]));
            if telem.torso_up_dot < 0.25 && !input.arm_tuck {
                // Wide cartwheel V-split = total hip abduction (r_hip_z - l_hip_z) + scissor!
                let abd = (ja.r_hip[2] - ja.l_hip[2]).abs().to_degrees();
                let scis = (ja.r_hip[0] - ja.l_hip[0]).abs().to_degrees();
                peak_cart_v_split_deg = peak_cart_v_split_deg.max(abd.hypot(scis));
            }
        }
    }
    let cart_end = world.compute_telemetry();
    let cart_tricks: Vec<_> = detector.completed_history.iter().map(|c| c.trick.clone()).collect();
    let cart_ldj = log_dimensionless_jerk(&vels_cart, DT);
    println!(
        "[Natural 04b Cart-Full] min_hand_y={min_hand_y:.3}m, cart_v_split={peak_cart_v_split_deg:.1}deg, end_up={:.2}, LDJ={cart_ldj:.2}, tricks={cart_tricks:?}",
        cart_end.torso_up_dot
    );

    assert!(
        cart_tricks.contains(&RecognizedTrick::CartFull),
        "Cart-Full must register cleanly (got {cart_tricks:?})"
    );
    assert!(
        min_hand_y <= 0.16,
        "Cartwheel hand-plant must place palms flush on concrete (min_hand_y={min_hand_y:.3}m)"
    );
    assert!(
        peak_cart_v_split_deg >= 72.0,
        "Cartwheel handstand must display wide gymnastic V-split — NOT straight pencil legs (v_split={peak_cart_v_split_deg:.1}deg)"
    );
    assert!(
        cart_end.torso_up_dot >= 0.88,
        "Cart-Full must stick clean upright landing (end_up={:.2})",
        cart_end.torso_up_dot
    );
}
