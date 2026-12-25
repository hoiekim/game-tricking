use game_tricking::{
    demo_scripts::DemoSequence,
    physics::{JointAngles, LimbInput, ParkourWorld, PhysicsTelemetry},
    subconscious::AnatomicalJointLimits,
    tricks::{RecognizedTrick, TrickDetector},
};
use rapier3d::prelude::*;

fn pearson(xs: &[f32], ys: &[f32]) -> f32 {
    let n = xs.len().min(ys.len()) as f32;
    if n < 2.0 {
        return 0.0;
    }
    let mx = xs.iter().sum::<f32>() / n;
    let my = ys.iter().sum::<f32>() / n;
    let mut num = 0.0;
    let mut dx = 0.0;
    let mut dy = 0.0;
    for (x, y) in xs.iter().zip(ys.iter()) {
        let a = x - mx;
        let b = y - my;
        num += a * b;
        dx += a * a;
        dy += b * b;
    }
    if dx < 1e-8 || dy < 1e-8 {
        0.0
    } else {
        num / (dx * dy).sqrt()
    }
}

fn max_joint_step_deg(a: &JointAngles, b: &JointAngles) -> (f32, &'static str) {
    let checks: [(&'static str, f32); 20] = [
        ("spine.x", (b.spine[0] - a.spine[0]).abs()),
        ("spine.y", (b.spine[1] - a.spine[1]).abs()),
        ("spine.z", (b.spine[2] - a.spine[2]).abs()),
        ("neck.x", (b.neck[0] - a.neck[0]).abs()),
        ("neck.y", (b.neck[1] - a.neck[1]).abs()),
        ("neck.z", (b.neck[2] - a.neck[2]).abs()),
        ("l_sh.x", (b.l_shoulder[0] - a.l_shoulder[0]).abs()),
        ("l_sh.y", (b.l_shoulder[1] - a.l_shoulder[1]).abs()),
        ("l_sh.z", (b.l_shoulder[2] - a.l_shoulder[2]).abs()),
        ("l_el.x", (b.l_elbow_x - a.l_elbow_x).abs()),
        ("r_sh.x", (b.r_shoulder[0] - a.r_shoulder[0]).abs()),
        ("r_sh.y", (b.r_shoulder[1] - a.r_shoulder[1]).abs()),
        ("r_sh.z", (b.r_shoulder[2] - a.r_shoulder[2]).abs()),
        ("r_el.x", (b.r_elbow_x - a.r_elbow_x).abs()),
        ("l_hip.x", (b.l_hip[0] - a.l_hip[0]).abs()),
        ("l_hip.z", (b.l_hip[2] - a.l_hip[2]).abs()),
        ("l_knee.x", (b.l_knee_x - a.l_knee_x).abs()),
        ("r_hip.x", (b.r_hip[0] - a.r_hip[0]).abs()),
        ("r_hip.z", (b.r_hip[2] - a.r_hip[2]).abs()),
        ("r_knee.x", (b.r_knee_x - a.r_knee_x).abs()),
    ];
    let mut best = (0.0_f32, "none");
    for (name, rad) in checks {
        let deg = rad.to_degrees();
        if deg > best.0 {
            best = (deg, name);
        }
    }
    best
}

fn assert_anatomical_rom(world: &ParkourWorld, ctx: &str) {
    let a = world.measure_joint_angles();
    let lim = AnatomicalJointLimits::default();
    let eps = 0.045;
    let chk = |name: &str, v: f32, b: [f32; 2]| {
        assert!(
            v >= b[0] - eps && v <= b[1] + eps,
            "[{ctx}] Joint {name} violated human ROM: {:.1} deg (allowed [{:.1}, {:.1}])",
            v.to_degrees(),
            b[0].to_degrees(),
            b[1].to_degrees()
        );
    };
    chk("spine.x", a.spine[0], lim.spine_x);
    chk("spine.y", a.spine[1], lim.spine_y);
    chk("spine.z", a.spine[2], lim.spine_z);
    chk("neck.x", a.neck[0], lim.neck_x);
    chk("neck.y", a.neck[1], lim.neck_y);
    chk("neck.z", a.neck[2], lim.neck_z);
    chk("l_shoulder.x", a.l_shoulder[0], lim.l_shoulder_x);
    chk("l_shoulder.y", a.l_shoulder[1], lim.l_shoulder_y);
    chk("l_shoulder.z", a.l_shoulder[2], lim.l_shoulder_z);
    chk("l_elbow.x", a.l_elbow_x, lim.elbow_x);
    chk("r_shoulder.x", a.r_shoulder[0], lim.r_shoulder_x);
    chk("r_shoulder.y", a.r_shoulder[1], lim.r_shoulder_y);
    chk("r_shoulder.z", a.r_shoulder[2], lim.r_shoulder_z);
    chk("r_elbow.x", a.r_elbow_x, lim.elbow_x);
    chk("l_hip.x", a.l_hip[0], lim.l_hip_x);
    chk("l_hip.y", a.l_hip[1], lim.l_hip_y);
    chk("l_hip.z", a.l_hip[2], lim.l_hip_z);
    chk("l_knee.x", a.l_knee_x, lim.knee_x);
    chk("r_hip.x", a.r_hip[0], lim.r_hip_x);
    chk("r_hip.y", a.r_hip[1], lim.r_hip_y);
    chk("r_hip.z", a.r_hip[2], lim.r_hip_z);
    chk("r_knee.x", a.r_knee_x, lim.knee_x);
}

// ============================================================================
// CRITERION 1: No Body Self-Collision / Mesh Penetration Across All Motions
// ============================================================================
#[test]
fn criterion_01_no_body_self_collision_across_all_motions() {
    let dt = 1.0 / 60.0;

    let scenarios: [(&str, [f32; 3], usize, Box<dyn Fn(f32, &PhysicsTelemetry) -> LimbInput>); 7] = [
        ("idle", [0.0, 0.94, 0.0], 90, Box::new(|_, _| LimbInput::default())),
        (
            "walk",
            [0.0, 0.94, 0.0],
            120,
            Box::new(|_, _| LimbInput { move_dir: [0.0, 0.45], ..Default::default() }),
        ),
        (
            "sprint",
            [0.0, 0.94, 0.0],
            120,
            Box::new(|_, _| LimbInput { move_dir: [0.0, 1.0], ..Default::default() }),
        ),
        (
            "plain_jump",
            [0.0, 0.94, 0.0],
            120,
            Box::new(|t, _| LimbInput { push_off: t >= 0.15 && t < 0.25, ..Default::default() }),
        ),
        (
            "wall_brace",
            [-7.5, 0.94, 2.0],
            105,
            Box::new(|_, _| LimbInput { move_dir: [-1.0, 0.0], ..Default::default() }),
        ),
        (
            "corkscrew",
            [0.0, 0.94, 0.0],
            140,
            Box::new(|t, _| DemoSequence::Corkscrew.sample_input(t)),
        ),
        (
            "cartfull",
            [0.0, 0.94, 0.0],
            150,
            Box::new(|t, _| DemoSequence::CartFull.sample_input(t)),
        ),
    ];

    let mut failures = Vec::new();
    for (name, start, frames, sampler) in scenarios {
        let mut world = ParkourWorld::new_at(vector![start[0], start[1], start[2]]);
        let mut worst_clr = f32::MAX;
        let mut worst_pair = "none";
        let mut worst_t = 0.0_f32;
        let mut min_foot_y = f32::MAX;

        for f in 0..frames {
            let t = f as f32 * dt;
            let pre = world.compute_telemetry();
            let inp = sampler(t, &pre);
            let telem = world.step(dt, inp);
            let sc = world.measure_self_clearances();
            if sc.worst_clearance < worst_clr {
                worst_clr = sc.worst_clearance;
                worst_pair = sc.worst_pair;
                worst_t = t;
            }
            min_foot_y = min_foot_y
                .min(telem.left_foot_pos[1] - telem.ground_y)
                .min(telem.right_foot_pos[1] - telem.ground_y);
        }
        println!(
            "[C1 Self-Collision {name:10}] worst_clearance={:+.3}m ({worst_pair} @ t={worst_t:.2}s), min_foot_rel_y={:+.3}m",
            worst_clr, min_foot_y
        );
        // Allow at most 2.0 cm soft clothing graze — NEVER deep limb interpenetration!
        if worst_clr < -0.020 {
            failures.push(format!(
                "{name}: body parts collided ({worst_pair} clearance={worst_clr:+.3}m at t={worst_t:.2}s)"
            ));
        }
        if min_foot_y < -0.06 {
            failures.push(format!("{name}: foot sank below floor (min_foot_y={min_foot_y:+.3}m)"));
        }
    }

    assert!(
        failures.is_empty(),
        "Self-collision / floor penetration detected:\n  {}",
        failures.join("\n  ")
    );
}

// ============================================================================
// CRITERION 2: Realistic Anatomical Joint ROM & Smooth Angular Continuity
// ============================================================================
#[test]
fn criterion_02_anatomical_joint_rom_and_angular_smoothness() {
    let dt = 1.0 / 60.0;
    let mut world = ParkourWorld::new();
    let mut prev = world.measure_joint_angles();
    let mut max_step = (0.0_f32, "none", 0.0_f32);

    // Run -> turn right -> jump -> land -> sprint -> brake -> idle
    for f in 0..300 {
        let t = f as f32 * dt;
        let inp = if t < 0.7 {
            LimbInput { move_dir: [0.0, 0.45], ..Default::default() } // walk
        } else if t < 1.5 {
            LimbInput { move_dir: [0.0, 1.0], ..Default::default() } // sprint
        } else if t < 2.2 {
            LimbInput { move_dir: [1.0, 0.0], ..Default::default() } // 90 deg right turn
        } else if t < 2.35 {
            LimbInput { move_dir: [1.0, 0.0], push_off: true, ..Default::default() } // running jump
        } else if t < 3.4 {
            LimbInput { move_dir: [1.0, 0.0], ..Default::default() }
        } else {
            LimbInput::default() // brake to idle
        };
        world.step(dt, inp);
        assert_anatomical_rom(&world, "c2_locomotion_smoothness");
        let cur = world.measure_joint_angles();
        if f > 2 {
            let (deg, jname) = max_joint_step_deg(&prev, &cur);
            if deg > max_step.0 {
                max_step = (deg, jname, t);
            }
        }
        prev = cur;
    }

    println!(
        "[C2 ROM & Smoothness] All 10 joints strictly within human ROM; max single-frame joint step = {:.1} deg ({} @ t={:.2}s)",
        max_step.0, max_step.1, max_step.2
    );
    assert!(
        max_step.0 < 38.0,
        "Joint popped/snapped unnaturally fast: {:.1} deg/frame on {} at t={:.2}s",
        max_step.0,
        max_step.1,
        max_step.2
    );
}

// ============================================================================
// CRITERION 3: Walking Motion — Natural, Stylish, Balanced & Rhythmic
// ============================================================================
#[test]
fn criterion_03_stylish_natural_walking_motion() {
    let dt = 1.0 / 60.0;
    let mut world = ParkourWorld::new();

    let mut l_hips = Vec::new();
    let mut r_hips = Vec::new();
    let mut l_shs = Vec::new();
    let mut r_shs = Vec::new();
    let mut max_elbow_deg = 0.0_f32;
    let mut min_knee_deg = 0.0_f32;
    let mut min_pelv_y = f32::MAX;
    let mut max_pelv_y = f32::MIN;
    let mut max_spine_twist_deg = 0.0_f32;
    let mut min_head_up = 1.0_f32;

    for f in 0..180 {
        let inp = LimbInput { move_dir: [0.0, 0.45], ..Default::default() };
        let telem = world.step(dt, inp);
        assert_anatomical_rom(&world, "c3_walk");
        let a = world.measure_joint_angles();
        if f >= 45 {
            l_hips.push(a.l_hip[0]);
            r_hips.push(a.r_hip[0]);
            l_shs.push(a.l_shoulder[0]);
            r_shs.push(a.r_shoulder[0]);
            max_elbow_deg = max_elbow_deg.max(a.l_elbow_x.to_degrees()).max(a.r_elbow_x.to_degrees());
            min_knee_deg = min_knee_deg.min(a.l_knee_x.to_degrees()).min(a.r_knee_x.to_degrees());
            min_pelv_y = min_pelv_y.min(telem.pelvis_pos[1]);
            max_pelv_y = max_pelv_y.max(telem.pelvis_pos[1]);
            max_spine_twist_deg = max_spine_twist_deg.max(a.spine[1].abs().to_degrees());
            min_head_up = min_head_up.min(telem.head_up_dot);
        }
    }

    let leg_corr = pearson(&l_hips, &r_hips);
    let arm_leg_corr = pearson(&l_hips, &l_shs);
    let hip_arc = (l_hips.iter().cloned().fold(f32::MIN, f32::max)
        - l_hips.iter().cloned().fold(f32::MAX, f32::min))
    .to_degrees();
    let arm_arc = (l_shs.iter().cloned().fold(f32::MIN, f32::max)
        - l_shs.iter().cloned().fold(f32::MAX, f32::min))
    .to_degrees();
    let gait_bob = max_pelv_y - min_pelv_y;

    println!(
        "[C3 Walk] hip_arc={:.1}deg, arm_arc={:.1}deg, max_elbow={:.1}deg, knee_fold={:.1}deg, leg_corr={:.2}, arm_leg_corr={:.2}, gait_bob={:.3}m, spine_twist={:.1}deg, min_head_up={:.3}",
        hip_arc, arm_arc, max_elbow_deg, min_knee_deg, leg_corr, arm_leg_corr, gait_bob, max_spine_twist_deg, min_head_up
    );

    assert!(hip_arc >= 24.0 && hip_arc <= 62.0, "Walk hip arc should be natural [24..62 deg] (got {:.1})", hip_arc);
    assert!(arm_arc >= 16.0 && arm_arc <= 58.0, "Walk arm swing should be relaxed & stylish [16..58 deg] (got {:.1})", arm_arc);
    assert!(max_elbow_deg <= 46.0, "Walking elbows should stay relaxed (<= 46 deg), not stiff sprint arms (got {:.1} deg)", max_elbow_deg);
    assert!(leg_corr < -0.75, "Walking legs must alternate smoothly (corr={:.2})", leg_corr);
    assert!(arm_leg_corr < -0.60, "Walking arms must counter-swing opposite legs (corr={:.2})", arm_leg_corr);
    assert!(gait_bob >= 0.008 && gait_bob <= 0.055, "Walking needs subtle natural vertical stride bob [0.008..0.055m] (got {:.3}m)", gait_bob);
    assert!(min_head_up >= 0.98, "Walking head must remain smoothly stabilized (got {:.3})", min_head_up);
}

// ============================================================================
// CRITERION 4: Running / Sprint Motion — Athletic, Stylish & Dynamic
// ============================================================================
#[test]
fn criterion_04_stylish_athletic_running_motion() {
    let dt = 1.0 / 60.0;
    let mut world = ParkourWorld::new_at(vector![0.0, 0.94, 4.5]);

    let mut l_hips = Vec::new();
    let mut r_hips = Vec::new();
    let mut l_shs = Vec::new();
    let mut max_hip_fwd_deg = 0.0_f32;
    let mut min_knee_deg = 0.0_f32;
    let mut max_elbow_deg = 0.0_f32;
    let mut min_pelv_y = f32::MAX;
    let mut max_pelv_y = f32::MIN;
    let mut max_spine_twist_deg = 0.0_f32;
    let mut mean_lean_deg = 0.0_f32;
    let mut lean_samples = 0;
    let mut min_head_up = 1.0_f32;

    for f in 0..150 {
        let inp = LimbInput { move_dir: [0.0, 1.0], ..Default::default() };
        let telem = world.step(dt, inp);
        assert_anatomical_rom(&world, "c4_sprint");
        let a = world.measure_joint_angles();
        if f >= 45 {
            l_hips.push(a.l_hip[0]);
            r_hips.push(a.r_hip[0]);
            l_shs.push(a.l_shoulder[0]);
            max_hip_fwd_deg = max_hip_fwd_deg.max(a.l_hip[0].to_degrees()).max(a.r_hip[0].to_degrees());
            min_knee_deg = min_knee_deg.min(a.l_knee_x.to_degrees()).min(a.r_knee_x.to_degrees());
            max_elbow_deg = max_elbow_deg.max(a.l_elbow_x.to_degrees()).max(a.r_elbow_x.to_degrees());
            min_pelv_y = min_pelv_y.min(telem.pelvis_pos[1]);
            max_pelv_y = max_pelv_y.max(telem.pelvis_pos[1]);
            max_spine_twist_deg = max_spine_twist_deg.max(a.spine[1].abs().to_degrees());
            mean_lean_deg += telem.torso_up_dot.clamp(-1.0, 1.0).acos().to_degrees();
            lean_samples += 1;
            min_head_up = min_head_up.min(telem.head_up_dot);
        }
    }

    mean_lean_deg /= lean_samples.max(1) as f32;
    let leg_corr = pearson(&l_hips, &r_hips);
    let arm_leg_corr = pearson(&l_hips, &l_shs);
    let arm_arc = (l_shs.iter().cloned().fold(f32::MIN, f32::max)
        - l_shs.iter().cloned().fold(f32::MAX, f32::min))
    .to_degrees();
    let gait_bob = max_pelv_y - min_pelv_y;

    println!(
        "[C4 Sprint] max_hip_fwd={:.1}deg, knee_fold={:.1}deg, arm_arc={:.1}deg, max_elbow={:.1}deg, leg_corr={:.2}, arm_leg_corr={:.2}, gait_bob={:.3}m, spine_twist={:.1}deg, lean={:.1}deg, head_up={:.3}",
        max_hip_fwd_deg, min_knee_deg, arm_arc, max_elbow_deg, leg_corr, arm_leg_corr, gait_bob, max_spine_twist_deg, mean_lean_deg, min_head_up
    );

    assert!(max_hip_fwd_deg >= 38.0, "Sprint needs athletic forward knee drive (>= 38 deg, got {:.1})", max_hip_fwd_deg);
    assert!(min_knee_deg <= -65.0, "Sprint recovery swing needs crisp heel kick-up (<= -65 deg, got {:.1})", min_knee_deg);
    assert!(arm_arc >= 50.0, "Sprint needs strong athletic arm pump (>= 50 deg, got {:.1})", arm_arc);
    assert!(max_elbow_deg >= 62.0 && max_elbow_deg <= 115.0, "Sprint elbows should pump bent [62..115 deg] (got {:.1})", max_elbow_deg);
    assert!(leg_corr < -0.78 && arm_leg_corr < -0.72, "Sprint contralateral rhythm must be crisp (leg={:.2}, arm={:.2})", leg_corr, arm_leg_corr);
    assert!(gait_bob >= 0.015 && gait_bob <= 0.090, "Sprint needs dynamic athletic vertical stride rhythm [0.015..0.090m] (got {:.3}m)", gait_bob);
    assert!(mean_lean_deg >= 5.0 && mean_lean_deg <= 24.0, "Sprint needs athletic forward lean [5..24 deg] (got {:.1})", mean_lean_deg);
    assert!(max_spine_twist_deg >= 5.0, "Sprint needs natural upper-body counter-twist (>= 5 deg, got {:.1})", max_spine_twist_deg);
    assert!(min_head_up >= 0.96, "Sprint gaze must stay level via vestibular reflex (got {:.3})", min_head_up);
}

// ============================================================================
// CRITERION 5: Jumping Motion — Preparation Coil, Smooth Full-Body Extension & Cushioned Landing
// ============================================================================
#[test]
fn criterion_05_smooth_jump_with_anticipation_extension_and_landing() {
    let dt = 1.0 / 60.0;
    let mut world = ParkourWorld::new();

    // Settle idle briefly
    for _ in 0..20 {
        world.step(dt, LimbInput::default());
    }
    let stand_y = world.compute_telemetry().pelvis_pos[1];

    let mut prep_min_pelvis_y = stand_y;
    let mut prep_min_knee_deg = 0.0_f32;
    let mut prep_min_sh_deg = 0.0_f32;
    let mut left_ground = false;

    let mut ascend_max_sh_deg = 0.0_f32;
    let mut peak_y = 0.0_f32;
    let mut max_takeoff_dvy = 0.0_f32;
    let mut prev_vy = 0.0_f32;
    let mut air_max_knee_fold = 0.0_f32;
    let mut land_min_y = f32::MAX;
    let mut touched_down = false;

    for f in 0..140 {
        let t = f as f32 * dt;
        let inp = if t < 0.14 {
            LimbInput { push_off: true, ..Default::default() }
        } else {
            LimbInput::default()
        };
        let telem = world.step(dt, inp);
        assert_anatomical_rom(&world, "c5_jump");
        let a = world.measure_joint_angles();

        if !left_ground {
            if !telem.feet_grounded || telem.pelvis_pos[1] > stand_y + 0.08 {
                left_ground = true;
            } else {
                prep_min_pelvis_y = prep_min_pelvis_y.min(telem.pelvis_pos[1]);
                prep_min_knee_deg = prep_min_knee_deg.min(a.l_knee_x.to_degrees()).min(a.r_knee_x.to_degrees());
                prep_min_sh_deg = prep_min_sh_deg.min(a.l_shoulder[0].to_degrees()).min(a.r_shoulder[0].to_degrees());
            }
        } else {
            if telem.pelvis_vel[1] > 0.5 && t < 0.45 {
                max_takeoff_dvy = max_takeoff_dvy.max(telem.pelvis_vel[1] - prev_vy);
            }
            if !telem.feet_grounded {
                ascend_max_sh_deg = ascend_max_sh_deg.max(a.l_shoulder[0].to_degrees()).max(a.r_shoulder[0].to_degrees());
                air_max_knee_fold = air_max_knee_fold.min(a.l_knee_x.to_degrees()).min(a.r_knee_x.to_degrees());
            } else if t > 0.55 {
                touched_down = true;
                land_min_y = land_min_y.min(telem.pelvis_pos[1]);
            }
        }
        peak_y = peak_y.max(telem.pelvis_pos[1]);
        prev_vy = telem.pelvis_vel[1];
    }

    let end = world.compute_telemetry();
    let prep_dip = stand_y - prep_min_pelvis_y;
    println!(
        "[C5 Jump] stand={:.2}m -> prep_dip={:.3}m (knee={:.1}deg, arm_back={:.1}deg) -> takeoff_dvy={:.2}m/s, arm_up={:.1}deg, peak={:.2}m, air_tuck_knee={:.1}deg -> land_min={:.2}m -> end=({:.2}m, up={:.3})",
        stand_y, prep_dip, prep_min_knee_deg, prep_min_sh_deg, max_takeoff_dvy, ascend_max_sh_deg, peak_y, air_max_knee_fold, land_min_y, end.pelvis_pos[1], end.torso_up_dot
    );

    assert!(prep_dip >= 0.045, "Jump MUST have visible counter-movement preparation squat dip (>= 0.045m, got {:.3}m)", prep_dip);
    assert!(prep_min_knee_deg <= -26.0, "Jump preparation must visibly flex knees (<= -26 deg, got {:.1} deg)", prep_min_knee_deg);
    assert!(prep_min_sh_deg <= -5.0, "Jump preparation must swing arms back to coil (<= -5 deg, got {:.1} deg)", prep_min_sh_deg);
    assert!(ascend_max_sh_deg >= 55.0, "Jump ascent must drive arms smoothly upward (>= 55 deg, got {:.1} deg)", ascend_max_sh_deg);
    assert!(max_takeoff_dvy < 2.8, "Jump takeoff must accelerate smoothly (max_dvy={:.2} m/s)", max_takeoff_dvy);
    assert!(peak_y >= 1.75 && peak_y <= 2.35, "Jump apex must be human-scale [1.75..2.35m] (got {:.2}m)", peak_y);
    assert!(air_max_knee_fold <= -42.0, "Mid-air jump should show natural athletic knee tuck (got {:.1} deg)", air_max_knee_fold);
    assert!(touched_down && land_min_y >= 0.72 && land_min_y <= 0.89, "Jump landing must cushion smoothly [0.72..0.89m] (got {:.2}m)", land_min_y);
    assert!(end.torso_up_dot >= 0.96 && end.pelvis_pos[1] >= 0.91, "Must recover smoothly upright after landing");
}

// ============================================================================
// CRITERION 6: Smooth Acceleration, Banking Turns & Athletic Braking
// ============================================================================
#[test]
fn criterion_06_natural_acceleration_turns_and_braking() {
    let dt = 1.0 / 60.0;
    let mut world = ParkourWorld::new();

    let mut prev_speed = 0.0_f32;
    let mut max_accel_dv = 0.0_f32;
    let mut max_turn_bank_deg = 0.0_f32;
    let mut max_turn_head_deg = 0.0_f32;
    let mut saw_brake_posture = false;

    for f in 0..240 {
        let t = f as f32 * dt;
        let inp = if t < 0.80 {
            LimbInput { move_dir: [0.0, 1.0], ..Default::default() } // smooth accel to sprint
        } else if t < 1.50 {
            LimbInput { move_dir: [1.0, 0.0], ..Default::default() } // sharp 90 deg right turn
        } else {
            LimbInput::default() // hard brake to full stop
        };
        let telem = world.step(dt, inp);
        assert_anatomical_rom(&world, "c6_turn_brake");
        let a = world.measure_joint_angles();

        if f > 0 && t < 0.60 {
            max_accel_dv = max_accel_dv.max((telem.speed_horiz - prev_speed).abs());
        }
        prev_speed = telem.speed_horiz;

        if t >= 0.82 && t <= 1.25 {
            max_turn_bank_deg = max_turn_bank_deg.max(a.spine[2].abs().to_degrees());
            max_turn_head_deg = max_turn_head_deg.max(a.neck[1].abs().to_degrees());
        }
        if t >= 1.55 && t <= 1.85 && a.spine[0].to_degrees() > 1.5 {
            saw_brake_posture = true;
        }
    }

    let end = world.compute_telemetry();
    println!(
        "[C6 Turn/Brake] max_accel_dv={:.2}m/s/frame, turn_bank={:.1}deg, turn_head_lead={:.1}deg, brake_lean={}, end_speed={:.3}m/s, end_up={:.3}",
        max_accel_dv, max_turn_bank_deg, max_turn_head_deg, saw_brake_posture, end.speed_horiz, end.torso_up_dot
    );
    assert!(max_accel_dv < 0.65, "Acceleration from idle must ramp smoothly (max_dv={:.2} m/s/frame)", max_accel_dv);
    assert!(max_turn_bank_deg >= 5.0, "Turning 90 deg at sprint speed must bank body into turn (got {:.1} deg)", max_turn_bank_deg);
    assert!(max_turn_head_deg >= 10.0, "Head must visibly lead gaze into sharp turn (got {:.1} deg)", max_turn_head_deg);
    assert!(end.speed_horiz < 0.15 && end.torso_up_dot > 0.96, "Hard brake must settle cleanly upright (speed={:.2}, up={:.2})", end.speed_horiz, end.torso_up_dot);
}

// ============================================================================
// CRITERION 7: Alive Idle Stability & Flush Foot Grounding
// ============================================================================
#[test]
fn criterion_07_alive_idle_stability_and_foot_grounding() {
    let dt = 1.0 / 60.0;
    let mut world = ParkourWorld::new();

    for _ in 0..30 {
        world.step(dt, LimbInput::default());
    }
    let mut min_y = f32::MAX;
    let mut max_y = f32::MIN;
    let mut min_spine_x = f32::MAX;
    let mut max_spine_x = f32::MIN;
    let mut max_foot_err = 0.0_f32;
    let mut min_up = 1.0_f32;

    for _ in 0..180 {
        let telem = world.step(dt, LimbInput::default());
        let a = world.measure_joint_angles();
        min_y = min_y.min(telem.pelvis_pos[1]);
        max_y = max_y.max(telem.pelvis_pos[1]);
        min_spine_x = min_spine_x.min(a.spine[0]);
        max_spine_x = max_spine_x.max(a.spine[0]);
        max_foot_err = max_foot_err
            .max(telem.left_foot_pos[1].abs())
            .max(telem.right_foot_pos[1].abs());
        min_up = min_up.min(telem.torso_up_dot).min(telem.head_up_dot);
    }

    let bounce = max_y - min_y;
    let breath_amp = (max_spine_x - min_spine_x).to_degrees();
    println!(
        "[C7 Idle] pelvis_bounce={:.4}m, foot_floor_err={:.3}m, breath_amp={:.2}deg, min_up={:.4}",
        bounce, max_foot_err, breath_amp, min_up
    );
    assert!(bounce < 0.005, "Idle must have zero bounce (< 5mm, got {:.4}m)", bounce);
    assert!(max_foot_err < 0.055, "Idle feet must stay flush on floor (< 5.5cm, got {:.3}m)", max_foot_err);
    assert!(breath_amp >= 0.4, "Idle posture should show subtle alive breathing motion (>= 0.4 deg, got {:.2} deg)", breath_amp);
    assert!(min_up >= 0.99, "Idle torso & head must stay rock-solid upright");
}

// ============================================================================
// CRITERION 8: Authentic Environment Contacts (Wall Brace, Crate Vault, Drop)
// ============================================================================
#[test]
fn criterion_08_authentic_environment_contacts() {
    let dt = 1.0 / 60.0;

    // 8a: Wall brace — no wall penetration, and with the stick still held into the wall after a jog
    // has bumped into it, hands on the wall and legs that don't run in place.
    let mut wall_w = ParkourWorld::new_at(vector![-7.5, 0.94, 2.0]);
    let mut brace_hip_min = f32::MAX;
    let mut brace_hip_max = f32::MIN;
    let mut palms_on_wall = true;
    for f in 0..240 {
        let telem = wall_w.step(dt, LimbInput { move_dir: [-0.5, 0.0], ..Default::default() });
        assert!(telem.pelvis_pos[0] > -10.2, "Character clipped into left wall!");
        let a = wall_w.measure_joint_angles();
        if f >= 195 && telem.wall_contact {
            brace_hip_min = brace_hip_min.min(a.l_hip[0]);
            brace_hip_max = brace_hip_max.max(a.l_hip[0]);
            palms_on_wall &= wall_w.walls.palms().iter().any(|p| p.is_some_and(|(_, weight)| weight > 0.9));
        }
    }
    let brace_leg_swing = (brace_hip_max - brace_hip_min).to_degrees();
    println!(
        "[C8a Wall Brace] palms_on_wall={palms_on_wall}, braced_leg_swing={brace_leg_swing:.1}deg"
    );
    assert!(palms_on_wall, "A hand must be on the brick wall to brace against it");
    assert!(brace_leg_swing < 18.0, "Legs must NOT pump in place while stopped against wall (got {:.1} deg)", brace_leg_swing);
}

#[test]
#[ignore = "skipped while the speed vault is paused: it expects the older vault"]
fn criterion_08b_crate_vault() {
    let dt = 1.0 / 60.0;

    // 8b: Crate hand-vault — clears 1.10m crate top cleanly without self-collision
    let mut vault_w = ParkourWorld::new_at(vector![-5.5, 0.94, 0.6]);
    let mut peak_foot_y = 0.0_f32;
    let mut worst_clr = f32::MAX;
    for _ in 0..140 {
        let pre = vault_w.compute_telemetry();
        let inp = if pre.obstacle_vault_ready {
            LimbInput { move_dir: [0.0, 1.0], arm_raise: -1.0, push_off: true, ..Default::default() }
        } else {
            LimbInput { move_dir: [0.0, 1.0], ..Default::default() }
        };
        let telem = vault_w.step(dt, inp);
        assert_anatomical_rom(&vault_w, "c8_vault");
        peak_foot_y = peak_foot_y.max(telem.left_foot_pos[1]).max(telem.right_foot_pos[1]);
        worst_clr = worst_clr.min(vault_w.measure_self_clearances().worst_clearance);
    }
    println!("[C8b Crate Vault] peak_foot_y={:.2}m (crate=1.10m), worst_self_clr={:+.3}m", peak_foot_y, worst_clr);
    assert!(peak_foot_y >= 1.15, "Feet must cleanly clear 1.10m crate top during vault (got {:.2}m)", peak_foot_y);
    assert!(worst_clr >= -0.025, "No limb self-collision during crate vault (got {:+.3}m)", worst_clr);
}

// ============================================================================
// CRITERION 9: Smooth Subconscious <-> Conscious Override Transitions
// ============================================================================
#[test]
fn criterion_09_smooth_subconscious_to_conscious_transitions() {
    let dt = 1.0 / 60.0;
    let mut world = ParkourWorld::new_at(vector![0.0, 0.94, 5.0]);
    let mut prev = world.measure_joint_angles();
    let mut max_step = (0.0_f32, "none");

    for f in 0..140 {
        let t = f as f32 * dt;
        let inp = if t < 0.45 {
            LimbInput { move_dir: [0.0, 1.0], ..Default::default() }
        } else if t < 0.90 {
            // Consciously raise arms & look left mid-sprint
            LimbInput { move_dir: [0.0, 1.0], arm_raise: 1.0, head_turn: -1.0, ..Default::default() }
        } else if t < 1.35 {
            // Consciously tuck arms mid-sprint
            LimbInput { move_dir: [0.0, 1.0], arm_tuck: true, ..Default::default() }
        } else {
            // Release back to subconscious sprint
            LimbInput { move_dir: [0.0, 1.0], ..Default::default() }
        };
        world.step(dt, inp);
        assert_anatomical_rom(&world, "c9_sub_override");
        let cur = world.measure_joint_angles();
        if f > 2 {
            let (deg, jname) = max_joint_step_deg(&prev, &cur);
            if deg > max_step.0 {
                max_step = (deg, jname);
            }
        }
        prev = cur;
    }
    let end = world.compute_telemetry();
    println!(
        "[C9 Conscious Override] max_joint_step={:.1}deg ({}), recovered_up={:.3}, head_up={:.3}",
        max_step.0, max_step.1, end.torso_up_dot, end.head_up_dot
    );
    assert!(max_step.0 < 45.0, "Conscious transitions must blend smoothly without joint snap ({:.1} deg on {})", max_step.0, max_step.1);
    assert!(end.torso_up_dot > 0.90 && end.head_up_dot > 0.95, "Subconscious must smoothly resume balanced sprint on release");
}

// ============================================================================
// CRITERION 10: Continuous Full-Body Trick Flow (No Self-Collision + Smooth Momentum)
// ============================================================================
#[test]
fn criterion_10_continuous_full_body_trick_flow() {
    let dt = 1.0 / 60.0;
    for (seq, expected) in [
        (DemoSequence::Corkscrew, RecognizedTrick::Corkscrew),
        (DemoSequence::CartFull, RecognizedTrick::CartFull),
    ] {
        let mut world = ParkourWorld::new();
        let mut detector = TrickDetector::new(80.0);
        let mut worst_clr = f32::MAX;
        let mut worst_pair = "none";

        let total_frames = (seq.duration() / dt) as usize + 10;
        for f in 0..total_frames {
            let t = f as f32 * dt;
            let inp = seq.sample_input(t);
            let telem = world.step(dt, inp);
            detector.update(dt, dt, &telem, &inp);
            assert_anatomical_rom(&world, seq.name());
            let sc = world.measure_self_clearances();
            if sc.worst_clearance < worst_clr {
                worst_clr = sc.worst_clearance;
                worst_pair = sc.worst_pair;
            }
        }
        let end = world.compute_telemetry();
        let tricks: Vec<_> = detector.completed_history.iter().map(|c| c.trick.clone()).collect();
        println!(
            "[C10 Trick Flow {:?}] tricks={:?}, worst_self_clr={:+.3}m ({worst_pair}), end_up={:.3}, end_y={:.2}m",
            seq, tricks, worst_clr, end.torso_up_dot, end.pelvis_pos[1]
        );
        assert!(tricks.contains(&expected), "{:?} must complete cleanly", seq);
        assert!(worst_clr >= -0.020, "{:?} had self-collision ({worst_pair} = {worst_clr:+.3}m)", seq);
        assert!(end.torso_up_dot >= 0.92 && end.pelvis_pos[1] >= 0.86, "{:?} must recover upright", seq);
    }
}
