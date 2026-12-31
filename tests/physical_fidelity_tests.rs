use game_tricking::{
    physics::{BodyPart, LimbInput, ParkourWorld},
    subconscious::AnatomicalJointLimits,
    tricks::TrickDetector,
};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

fn deg(rad: f32) -> f32 {
    rad.to_degrees()
}

/// Extracts signed world heading yaw of the pelvis (radians, 0 = facing -Z, + = turned left / CCW).
fn pelvis_world_yaw(world: &ParkourWorld) -> f32 {
    let p = world.part_pose(BodyPart::Pelvis);
    let q = nalgebra::UnitQuaternion::from_quaternion(nalgebra::Quaternion::new(
        p.rotation[3],
        p.rotation[0],
        p.rotation[1],
        p.rotation[2],
    ));
    let fwd = q * vector![0.0, 0.0, -1.0];
    (-fwd.x).atan2(-fwd.z)
}

fn wrap_pi(a: f32) -> f32 {
    let mut r = (a + std::f32::consts::PI) % std::f32::consts::TAU;
    if r < 0.0 {
        r += std::f32::consts::TAU;
    }
    r - std::f32::consts::PI
}

fn vec3_norm(v: [f32; 3]) -> f32 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn assert_strict_rom(world: &ParkourWorld, ctx: &str) {
    let lim = AnatomicalJointLimits::default();
    let j = world.measure_joint_angles();
    let tol = 0.06; // ~3.4 deg solver tolerance
    let checks = [
        ("spine_x", j.spine[0], lim.spine_x),
        ("spine_y", j.spine[1], lim.spine_y),
        ("spine_z", j.spine[2], lim.spine_z),
        ("neck_x", j.neck[0], lim.neck_x),
        ("neck_y", j.neck[1], lim.neck_y),
        ("neck_z", j.neck[2], lim.neck_z),
        ("l_elbow_x", j.l_elbow_x, lim.elbow_x),
        ("r_elbow_x", j.r_elbow_x, lim.elbow_x),
        ("l_knee_x", j.l_knee_x, lim.knee_x),
        ("r_knee_x", j.r_knee_x, lim.knee_x),
    ];
    for (name, val, bounds) in checks {
        assert!(
            val >= bounds[0] - tol && val <= bounds[1] + tol,
            "[{ctx}] Joint {name} violated human ROM: {:.1} deg outside [{:.1}..{:.1}] deg",
            deg(val),
            deg(bounds[0]),
            deg(bounds[1])
        );
    }
}

/// Runs a plain standing vertical jump until cleanly airborne (height > 1.25m and upward/apex),
/// then returns the world ready for mid-air experiments.
fn launch_plain_vertical_jump() -> ParkourWorld {
    let mut world = ParkourWorld::new();
    // Settle idle briefly
    for _ in 0..20 {
        world.step(DT, LimbInput::default());
    }
    // Press Space to trigger counter-movement vertical jump
    for f in 0..60 {
        let inp = if f < 6 {
            LimbInput {
                push_off: true,
                ..Default::default()
            }
        } else {
            LimbInput::default()
        };
        let telem = world.step(DT, inp);
        if !telem.feet_grounded && telem.height_above_ground > 1.25 && world.takeoff_drive.remaining <= 0.0 {
            return world;
        }
    }
    panic!("Plain vertical jump failed to become cleanly airborne!");
}

// ============================================================================
// F1: Conservation of Angular Momentum in Free Fall (dL/dt = 0 when L_0 ≈ 0)
// ============================================================================
#[test]
fn fidelity_f1_conservation_of_angular_momentum_in_free_fall() {
    // F1a & F1b: Turning head left (Q) or right (E) during a plain vertical jump
    // MUST rotate the head on the neck WITHOUT rotating the whole character like a helicopter!
    for (label, head_turn) in [("Mid-Air Head Left (Q)", -1.0_f32), ("Mid-Air Head Right (E)", 1.0_f32)] {
        let mut world = launch_plain_vertical_jump();
        let start_yaw = pelvis_world_yaw(&world);
        let mut peak_neck_y = 0.0_f32;
        let mut max_abs_pelvis_dyaw = 0.0_f32;
        let mut max_l_mag = 0.0_f32;
        let mut max_same_dir_twist = 0.0_f32;

        for _ in 0..38 {
            let inp = LimbInput {
                head_turn,
                ..Default::default()
            };
            let telem = world.step(DT, inp);
            assert_strict_rom(&world, label);
            if telem.feet_grounded {
                break;
            }
            let j = world.measure_joint_angles();
            if head_turn < 0.0 {
                peak_neck_y = peak_neck_y.max(deg(j.neck[1]));
            } else {
                peak_neck_y = peak_neck_y.min(deg(j.neck[1]));
            }
            let dyaw = deg(wrap_pi(pelvis_world_yaw(&world) - start_yaw));
            max_abs_pelvis_dyaw = max_abs_pelvis_dyaw.max(dyaw.abs());
            max_l_mag = max_l_mag.max(vec3_norm(telem.total_angular_momentum));
            // Same-direction twist as head turn (Q = -1 => +Y yaw, E = +1 => -Y yaw)
            let same_dir = telem.twist_rate * (-head_turn.signum());
            max_same_dir_twist = max_same_dir_twist.max(same_dir);
        }

        println!(
            "[F1 {label}] peak_neck_y={peak_neck_y:+.1}deg, max_|pelvis_dyaw|={max_abs_pelvis_dyaw:.1}deg, max_same_dir_twist={max_same_dir_twist:+.2}rad/s, max_||L||={max_l_mag:.2}"
        );
        assert!(
            peak_neck_y.abs() >= 38.0,
            "{label}: head MUST visibly turn on the neck (got {peak_neck_y:.1}deg)"
        );
        assert!(
            max_abs_pelvis_dyaw < 15.0,
            "{label}: turning head in free fall with L=0 MUST NOT rotate whole body (got {max_abs_pelvis_dyaw:.1}deg)"
        );
        assert!(
            max_same_dir_twist < 1.2,
            "{label}: body MUST NOT accelerate in the head-turn direction in mid-air (got {max_same_dir_twist:.2} rad/s)"
        );
        assert!(
            max_l_mag < 3.5,
            "{label}: total angular momentum ||L_CoM|| must stay near zero in free fall (got {max_l_mag:.2})"
        );
    }

    // F1c: Turning head + Tucking (Shift + Q) in a plain vertical jump -> ZERO phantom spin!
    {
        let mut world = launch_plain_vertical_jump();
        let start_yaw = pelvis_world_yaw(&world);
        let mut max_abs_dyaw = 0.0_f32;
        let mut max_l_mag = 0.0_f32;
        let mut max_twist_rate = 0.0_f32;
        for _ in 0..38 {
            let telem = world.step(
                DT,
                LimbInput {
                    head_turn: -1.0,
                    arm_tuck: true,
                    ..Default::default()
                },
            );
            assert_strict_rom(&world, "F1c_plain_jump_tuck_head");
            if telem.feet_grounded {
                break;
            }
            let dyaw = deg(wrap_pi(pelvis_world_yaw(&world) - start_yaw)).abs();
            max_abs_dyaw = max_abs_dyaw.max(dyaw);
            max_l_mag = max_l_mag.max(vec3_norm(telem.total_angular_momentum));
            max_twist_rate = max_twist_rate.max(telem.twist_rate.abs());
        }
        println!(
            "[F1c Plain Jump + Tuck + Q] max_|pelvis_dyaw|={max_abs_dyaw:.1}deg, max_|twist|={max_twist_rate:.2}rad/s, max_||L||={max_l_mag:.2}"
        );
        assert!(
            max_abs_dyaw < 18.0 && max_twist_rate < 2.2,
            "Plain jump + Shift + Q MUST NOT create phantom mid-air helicopter spin (dyaw={max_abs_dyaw:.1}deg, twist={max_twist_rate:.2}rad/s)"
        );
    }

    // F1d: Holding Torso Pitch (I / K) or Roll (J / L) mid-air during plain jump MUST bend spine
    //      internally WITHOUT creating phantom whole-body flips!
    for (label, pitch, roll) in [
        ("Mid-Air Pike (I)", 1.0_f32, 0.0_f32),
        ("Mid-Air Arch (K)", -1.0_f32, 0.0_f32),
        ("Mid-Air Roll (J)", 0.0_f32, -1.0_f32),
    ] {
        let mut world = launch_plain_vertical_jump();
        let mut min_up = 1.0_f32;
        let mut max_l = 0.0_f32;
        for _ in 0..36 {
            let telem = world.step(
                DT,
                LimbInput {
                    torso_pitch: pitch,
                    torso_roll: roll,
                    ..Default::default()
                },
            );
            assert_strict_rom(&world, label);
            if telem.feet_grounded {
                break;
            }
            min_up = min_up.min(telem.torso_up_dot);
            max_l = max_l.max(vec3_norm(telem.total_angular_momentum));
        }
        println!("[F1d {label}] min_torso_up={min_up:.2}, max_||L||={max_l:.2}");
        assert!(
            min_up > 0.25,
            "{label}: mid-air spine input with L=0 MUST NOT cause phantom inversion/flip (min_up={min_up:.2})"
        );
        assert!(
            max_l < 4.0,
            "{label}: mid-air spine input MUST NOT inject external angular momentum (max_||L||={max_l:.2})"
        );
    }

    // F1e: Real Ground-Push-Off Contrast — pressing Q + Space ON THE GROUND generates genuine
    //      ground-reaction yaw angular momentum so the athlete DOES spin!
    {
        let mut world = ParkourWorld::new();
        for _ in 0..15 {
            world.step(DT, LimbInput::default());
        }
        let mut total_twist_deg = 0.0_f32;
        let mut peak_twist_rate = 0.0_f32;
        for f in 0..75 {
            let inp = if f < 10 {
                // Wind head/shoulders while pushing off concrete!
                LimbInput {
                    head_turn: -1.0,
                    push_off: true,
                    ..Default::default()
                }
            } else if f < 45 {
                LimbInput {
                    head_turn: -1.0,
                    arm_tuck: true,
                    ..Default::default()
                }
            } else {
                LimbInput::default()
            };
            let telem = world.step(DT, inp);
            if !telem.feet_grounded {
                total_twist_deg += deg(telem.twist_rate.abs() * DT);
                peak_twist_rate = peak_twist_rate.max(telem.twist_rate.abs());
            }
        }
        println!(
            "[F1e Ground Push-Off Q+Space] peak_twist={peak_twist_rate:.2}rad/s, total_twist={total_twist_deg:.1}deg"
        );
        assert!(
            peak_twist_rate >= 4.5 && total_twist_deg >= 180.0,
            "Pushing off the ground with Q+Space MUST generate real rotational spin (peak={peak_twist_rate:.2}rad/s, total={total_twist_deg:.1}deg)"
        );
    }
}

// ============================================================================
// F2: Input Orthogonality — Tuck + Turn Head MUST NEVER Untuck Legs or Arms!
// ============================================================================
#[test]
fn fidelity_f2_mid_air_tuck_plus_head_turn_never_untucks() {
    for (label, head_dir) in [("Tuck + Head Left (Shift+Q)", -1.0_f32), ("Tuck + Head Right (Shift+E)", 1.0_f32)] {
        let mut world = launch_plain_vertical_jump();
        let mut det = TrickDetector::new(80.0);

        // Phase A (16 frames): Hold Shift ONLY to establish tight tucked knees & arms
        for _ in 0..16 {
            let inp = LimbInput {
                arm_tuck: true,
                ..Default::default()
            };
            let telem = world.step(DT, inp);
            det.update(DT, DT, &telem, &inp);
            assert_strict_rom(&world, "F2_tuck_only");
            assert!(!telem.feet_grounded, "Should still be airborne during tuck phase");
        }
        let before = world.measure_joint_angles();
        let before_l_knee = deg(before.l_knee_x);
        let before_r_knee = deg(before.r_knee_x);
        let before_l_hip = deg(before.l_hip[0]);
        let before_r_hip = deg(before.r_hip[0]);

        // Phase B (18 frames): KEEP holding Shift AND ADD Q or E (Head Turn)!
        let mut worst_l_knee = -180.0_f32; // least-bent (closest to 0) knee angle
        let mut worst_r_knee = -180.0_f32;
        let mut min_l_hip = 180.0_f32;
        let mut min_r_hip = 180.0_f32;
        let mut min_l_el = 180.0_f32;
        let mut min_r_el = 180.0_f32;
        let mut peak_neck = 0.0_f32;
        let mut worst_clr = f32::MAX;

        for _ in 0..18 {
            let inp = LimbInput {
                arm_tuck: true,
                head_turn: head_dir,
                ..Default::default()
            };
            let telem = world.step(DT, inp);
            det.update(DT, DT, &telem, &inp);
            assert_strict_rom(&world, label);
            if telem.feet_grounded {
                break;
            }
            let j = world.measure_joint_angles();
            worst_l_knee = worst_l_knee.max(deg(j.l_knee_x));
            worst_r_knee = worst_r_knee.max(deg(j.r_knee_x));
            min_l_hip = min_l_hip.min(deg(j.l_hip[0]));
            min_r_hip = min_r_hip.min(deg(j.r_hip[0]));
            min_l_el = min_l_el.min(deg(j.l_elbow_x));
            min_r_el = min_r_el.min(deg(j.r_elbow_x));
            peak_neck = peak_neck.max(deg(j.neck[1]).abs());
            worst_clr = worst_clr.min(world.measure_self_clearances().worst_clearance);
        }

        println!(
            "[F2 {label}] before_knees=({before_l_knee:.1},{before_r_knee:.1})deg -> during_worst_knees=({worst_l_knee:.1},{worst_r_knee:.1})deg, hips=({before_l_hip:.1},{before_r_hip:.1})->min({min_l_hip:.1},{min_r_hip:.1})deg, min_elbows=({min_l_el:.1},{min_r_el:.1})deg, neck={peak_neck:.1}deg, clr={worst_clr:+.3}m"
        );

        assert!(
            before_l_knee <= -80.0 && before_r_knee <= -80.0,
            "{label}: Shift alone must tightly tuck knees (got L={before_l_knee:.1}, R={before_r_knee:.1})"
        );
        assert!(
            worst_l_knee <= -80.0 && worst_r_knee <= -80.0,
            "{label}: adding head turn while tucking MUST NOT untuck knees! (worst L={worst_l_knee:.1}, R={worst_r_knee:.1})"
        );
        assert!(
            (worst_l_knee - before_l_knee).abs() < 16.0 && (worst_r_knee - before_r_knee).abs() < 16.0,
            "{label}: knee tuck angle must remain rock-steady when head turns (before=({before_l_knee:.1},{before_r_knee:.1}), worst=({worst_l_knee:.1},{worst_r_knee:.1}))"
        );
        assert!(
            min_l_hip >= 48.0 && min_r_hip >= 48.0,
            "{label}: hips MUST remain tucked while turning head (min L={min_l_hip:.1}, R={min_r_hip:.1})"
        );
        assert!(
            // (The arm that comes across the chest is bent less: its hand meets the other one.)
            min_l_el >= 70.0 && min_r_el >= 70.0 && min_l_el.max(min_r_el) >= 90.0,
            "{label}: arms MUST remain tucked while turning head (min L={min_l_el:.1}, R={min_r_el:.1})"
        );
        assert!(
            peak_neck >= 38.0,
            "{label}: neck MUST still turn cleanly while tucked (got {peak_neck:.1}deg)"
        );
        assert!(
            worst_clr >= -0.015,
            "{label}: tucked + head-turned pose must stay self-collision-free (worst={worst_clr:+.3}m)"
        );
        assert!(
            !det.is_mid_trick(),
            "{label}: plain vertical jump + tuck + head turn (L=0, no flip/twist) must NOT falsely engage mid-trick slow-mo!"
        );
    }
}

// ============================================================================
// F3: Grounded Tuck / Crouch Completeness, Recovery, Crouch-Walk & Head Turn
// ============================================================================
#[test]
fn fidelity_f3_grounded_tuck_bends_legs_crouches_and_recovers() {
    let mut world = ParkourWorld::new();
    let mut detector = TrickDetector::new(80.0);

    // 1. Settle standing baseline
    for _ in 0..30 {
        world.step(DT, LimbInput::default());
    }
    let stand_y = world.compute_telemetry().pelvis_pos[1];

    // 2. Hold Shift on ground for 1.2s (72 frames) -> must deeply bend knees, flex hips, drop pelvis smoothly & hold steady!
    let mut worst_clr = f32::MAX;
    let mut settled_min_y = f32::MAX;
    let mut settled_max_y = f32::MIN;
    for f in 0..72 {
        let inp = LimbInput {
            arm_tuck: true,
            ..Default::default()
        };
        let telem = world.step(DT, inp);
        detector.update(DT, DT, &telem, &inp);
        assert_strict_rom(&world, "F3_ground_tuck");
        worst_clr = worst_clr.min(world.measure_self_clearances().worst_clearance);
        if f >= 36 {
            settled_min_y = settled_min_y.min(telem.pelvis_pos[1]);
            settled_max_y = settled_max_y.max(telem.pelvis_pos[1]);
        }
    }
    let tuck_t = world.compute_telemetry();
    let tuck_j = world.measure_joint_angles();
    let tuck_bounce = settled_max_y - settled_min_y;
    println!(
        "[F3a Ground Tuck] stand_y={stand_y:.2}m -> tuck_y={:.2}m (steady_bounce={tuck_bounce:.4}m), knees=({:.1},{:.1})deg, hips=({:.1},{:.1})deg, elbows=({:.1},{:.1})deg, up={:.2}, head_up={:.2}, clr={worst_clr:+.3}m",
        tuck_t.pelvis_pos[1],
        deg(tuck_j.l_knee_x),
        deg(tuck_j.r_knee_x),
        deg(tuck_j.l_hip[0]),
        deg(tuck_j.r_hip[0]),
        deg(tuck_j.l_elbow_x),
        deg(tuck_j.r_elbow_x),
        tuck_t.torso_up_dot,
        tuck_t.head_up_dot
    );
    assert!(tuck_t.feet_grounded, "Grounded tuck must keep feet firmly on floor");
    assert!(
        deg(tuck_j.l_knee_x) <= -65.0 && deg(tuck_j.r_knee_x) <= -65.0,
        "Grounded tuck MUST bend both knees deeply (got L={:.1}, R={:.1} deg)",
        deg(tuck_j.l_knee_x),
        deg(tuck_j.r_knee_x)
    );
    assert!(
        deg(tuck_j.l_hip[0]) >= 40.0 && deg(tuck_j.r_hip[0]) >= 40.0,
        "Grounded tuck MUST flex both hips cleanly (got L={:.1}, R={:.1} deg)",
        deg(tuck_j.l_hip[0]),
        deg(tuck_j.r_hip[0])
    );
    assert!(
        tuck_t.pelvis_pos[1] <= stand_y - 0.16 && tuck_t.pelvis_pos[1] >= 0.58,
        "Grounded tuck MUST smoothly lower pelvis into athletic crouch (stand={stand_y:.2}m, tuck={:.2}m)",
        tuck_t.pelvis_pos[1]
    );
    assert!(
        deg(tuck_j.l_elbow_x) >= 90.0 && deg(tuck_j.r_elbow_x) >= 90.0,
        "Grounded tuck must also tuck arms cleanly"
    );
    assert!(
        tuck_bounce < 0.015,
        "Settled grounded tuck must be rock-steady with zero bouncing (bounce={tuck_bounce:.4}m)"
    );
    assert!(
        tuck_t.torso_up_dot >= 0.80 && tuck_t.head_up_dot >= 0.90,
        "Grounded tuck must keep torso balanced and head level"
    );
    assert!(
        worst_clr >= -0.012,
        "Grounded tuck must have zero self-collision (worst={worst_clr:+.3}m)"
    );
    assert!(
        !detector.is_mid_trick(),
        "Simply tucking/crouching on the ground must NOT falsely trigger mid-trick slow-mo"
    );

    // 3. F3d: Add Head Turn (Shift + Q) while grounded -> legs STAY deeply bent & head turns!
    for _ in 0..24 {
        world.step(
            DT,
            LimbInput {
                arm_tuck: true,
                head_turn: -1.0,
                ..Default::default()
            },
        );
        assert_strict_rom(&world, "F3d_ground_tuck_head");
    }
    let gt_head = world.measure_joint_angles();
    println!(
        "[F3d Ground Tuck+Q] knees=({:.1},{:.1})deg, neck_y={:.1}deg, y={:.2}m",
        deg(gt_head.l_knee_x),
        deg(gt_head.r_knee_x),
        deg(gt_head.neck[1]),
        world.compute_telemetry().pelvis_pos[1]
    );
    assert!(
        deg(gt_head.l_knee_x) <= -65.0 && deg(gt_head.r_knee_x) <= -65.0 && deg(gt_head.neck[1]) >= 38.0,
        "Grounded Shift+Q must keep legs crouched AND turn head cleanly!"
    );

    // 4. F3c: Grounded Crouch-Walk (Shift + W) -> moves forward while staying low!
    let start_z = world.compute_telemetry().pelvis_pos[2];
    let mut max_crouch_y = 0.0_f32;
    let mut max_crouch_speed = 0.0_f32;
    for _ in 0..50 {
        let telem = world.step(
            DT,
            LimbInput {
                move_dir: [0.0, 1.0],
                arm_tuck: true,
                ..Default::default()
            },
        );
        assert_strict_rom(&world, "F3c_crouch_walk");
        max_crouch_y = max_crouch_y.max(telem.pelvis_pos[1]);
        max_crouch_speed = max_crouch_speed.max(telem.speed_horiz);
    }
    let dist_z = start_z - world.compute_telemetry().pelvis_pos[2];
    println!(
        "[F3c Crouch-Walk Shift+W] dist={dist_z:.2}m, max_speed={max_crouch_speed:.2}m/s, max_y={max_crouch_y:.2}m"
    );
    assert!(
        dist_z >= 1.2 && max_crouch_speed <= 4.3 && max_crouch_y <= 0.78,
        "Shift+W must move forward smoothly in a low crouch (dist={dist_z:.2}m, speed={max_crouch_speed:.2}m/s, max_y={max_crouch_y:.2}m)"
    );

    // 5. F3b: Release Shift -> smoothly stand back upright to normal height!
    for _ in 0..50 {
        world.step(DT, LimbInput::default());
        assert_strict_rom(&world, "F3b_stand_recovery");
    }
    let rec = world.compute_telemetry();
    let rec_j = world.measure_joint_angles();
    println!(
        "[F3b Recovery] y={:.2}m, knees=({:.1},{:.1})deg, up={:.3}",
        rec.pelvis_pos[1],
        deg(rec_j.l_knee_x),
        deg(rec_j.r_knee_x),
        rec.torso_up_dot
    );
    assert!(
        rec.pelvis_pos[1] >= 0.90 && rec.pelvis_pos[1] <= 0.98 && rec.torso_up_dot >= 0.95,
        "Releasing Shift must smoothly recover upright standing height (y={:.2}m, up={:.3})",
        rec.pelvis_pos[1],
        rec.torso_up_dot
    );
    assert!(
        deg(rec_j.l_knee_x) > -20.0 && deg(rec_j.r_knee_x) > -20.0,
        "Releasing Shift must smoothly unbend knees (got L={:.1}, R={:.1} deg)",
        deg(rec_j.l_knee_x),
        deg(rec_j.r_knee_x)
    );
}

// ============================================================================
// F4: Moment of Inertia Conservation (L = I * omega) During Real Flips
// ============================================================================
#[test]
fn fidelity_f4_inertia_conservation_accelerates_existing_spin_only() {
    // Launch two identical Backflips (K + Space): one stays OPEN (layout), one TUCKS (Shift)!
    let run_backflip = |tuck_midair: bool| -> (f32, f32) {
        let mut world = ParkourWorld::new();
        for _ in 0..15 {
            world.step(DT, LimbInput::default());
        }
        let mut peak_w_tuck_window = 0.0_f32;
        let mut w_after_open = 0.0_f32;
        for f in 0..72 {
            let t = f as f32 * DT;
            let inp = if t < 0.14 {
                LimbInput {
                    torso_pitch: -1.0,
                    arm_raise: 1.0,
                    push_off: true,
                    ..Default::default()
                }
            } else if t < 0.95 {
                // (The legs coil first, so the feet leave the ground at about 0.45 s.)
                LimbInput {
                    arm_tuck: tuck_midair,
                    ..Default::default()
                }
            } else {
                LimbInput::default()
            };
            let telem = world.step(DT, inp);
            if t >= 0.60 && t <= 0.90 && !telem.feet_grounded {
                peak_w_tuck_window = peak_w_tuck_window.max(telem.pitch_flip_rate.abs());
            }
            // (Instinct holds a tuck let go too early a little longer.)
            if t >= 1.03 && !telem.feet_grounded {
                w_after_open = telem.pitch_flip_rate.abs();
            }
        }
        (peak_w_tuck_window, w_after_open)
    };

    let (w_open, _) = run_backflip(false);
    let (w_tuck, w_after_open) = run_backflip(true);
    println!(
        "[F4 Inertia L=I*w] backflip open_peak={w_open:.2}rad/s vs tucked_peak={w_tuck:.2}rad/s (ratio={:.2}x), after_open={w_after_open:.2}rad/s",
        w_tuck / w_open.max(0.01)
    );
    assert!(
        w_open >= 3.0,
        "Open layout backflip must keep the flip speed it took off with (got {w_open:.2} rad/s)"
    );
    assert!(
        w_tuck >= w_open * 1.28,
        "Tucking (Shift) during a real flip MUST accelerate angular velocity via L = I*w (open={w_open:.2}, tuck={w_tuck:.2})"
    );
    assert!(
        w_after_open < w_tuck * 0.85,
        "Opening out (releasing Shift) MUST slow spin back down via increased moment of inertia (tuck={w_tuck:.2}, after_open={w_after_open:.2})"
    );
}

// ============================================================================
// F5: Frohlich Tilt-Twist Coupling (Existing Flip -> Twist vs. Zero Flip -> Zero Twist)
// ============================================================================
#[test]
fn fidelity_f5_frohlich_tilt_twist_requires_existing_flip_momentum() {
    // Launch a pure Backflip (K + Space, ZERO initial yaw!), then hold Shift + Q in mid-air ->
    // real Frohlich tilt-twist coupling redirects flip angular momentum into a Full twist!
    let mut world = ParkourWorld::new();
    for _ in 0..15 {
        world.step(DT, LimbInput::default());
    }
    let mut peak_twist = 0.0_f32;
    let mut total_twist_deg = 0.0_f32;
    for f in 0..85 {
        let t = f as f32 * DT;
        let inp = if t < 0.14 {
            LimbInput {
                torso_pitch: -1.0,
                arm_raise: 1.0,
                push_off: true,
                ..Default::default()
            }
        } else if t < 0.62 {
            LimbInput {
                arm_tuck: true,
                head_turn: -1.0,
                ..Default::default()
            }
        } else {
            LimbInput::default()
        };
        let telem = world.step(DT, inp);
        if !telem.feet_grounded && t >= 0.16 {
            peak_twist = peak_twist.max(telem.twist_rate.abs());
            total_twist_deg += deg(telem.twist_rate.abs() * DT);
        }
    }
    println!(
        "[F5 Frohlich Backflip->Full] peak_twist={peak_twist:.2}rad/s, total_twist={total_twist_deg:.1}deg"
    );
    assert!(
        peak_twist >= 4.5 && total_twist_deg >= 180.0,
        "Turning head + tucking DURING an active flip must couple flip momentum into twist (peak={peak_twist:.2}rad/s, total={total_twist_deg:.1}deg)"
    );
}

// ============================================================================
// F6: Ballistic Horizontal Trajectory (Zero Phantom Mid-Air Linear Thrust)
// ============================================================================
#[test]
fn fidelity_f6_ballistic_horizontal_trajectory_no_air_steering() {
    // Part A: Straight vertical jump (vx=0, vz=0) + holding full forward W mid-air -> zero phantom thrust!
    let mut world = launch_plain_vertical_jump();
    let (start_com, _) = world.compute_com_state();
    let mut max_com_horiz_speed = 0.0_f32;
    for _ in 0..45 {
        let telem = world.step(
            DT,
            LimbInput {
                move_dir: [0.0, 1.0],
                ..Default::default()
            },
        );
        if telem.feet_grounded {
            break;
        }
        let (_, com_v) = world.compute_com_state();
        max_com_horiz_speed = max_com_horiz_speed.max((com_v.x * com_v.x + com_v.z * com_v.z).sqrt());
    }
    let (end_com, _) = world.compute_com_state();
    let horiz_drift = ((end_com.x - start_com.x).powi(2) + (end_com.z - start_com.z).powi(2)).sqrt();
    println!(
        "[F6a Vertical Jump + Mid-Air W] com_horiz_drift={horiz_drift:.3}m, max_com_speed={max_com_horiz_speed:.2}m/s"
    );
    assert!(
        horiz_drift < 0.25 && max_com_horiz_speed < 0.45,
        "Holding W mid-air during a straight vertical jump MUST NOT create phantom horizontal flight (drift={horiz_drift:.3}m, com_speed={max_com_horiz_speed:.2}m/s)"
    );

    // Part B: Running forward jump (W + Space) + holding full reverse S mid-air -> stays ballistic forward!
    let mut run_w = ParkourWorld::new();
    for f in 0..38 {
        let inp = if f < 26 {
            LimbInput {
                move_dir: [0.0, 1.0],
                ..Default::default()
            }
        } else {
            LimbInput {
                move_dir: [0.0, 1.0],
                push_off: true,
                ..Default::default()
            }
        };
        let t = run_w.step(DT, inp);
        if !t.feet_grounded && run_w.takeoff_drive.remaining <= 0.0 && f >= 32 {
            break;
        }
    }
    let takeoff_vz = run_w.compute_telemetry().pelvis_vel[2]; // negative (-Z forward)
    let mut worst_vz = takeoff_vz;
    for _ in 0..35 {
        let telem = run_w.step(
            DT,
            LimbInput {
                move_dir: [0.0, -1.0], // Try to brake/reverse in thin air!
                ..Default::default()
            },
        );
        if telem.feet_grounded {
            break;
        }
        worst_vz = worst_vz.max(telem.pelvis_vel[2]);
    }
    println!(
        "[F6b Running Jump + Mid-Air S] takeoff_vz={takeoff_vz:.2}m/s -> worst_vz={worst_vz:.2}m/s"
    );
    assert!(
        takeoff_vz < -3.0 && worst_vz < takeoff_vz * 0.75,
        "Holding S mid-air MUST NOT magically cancel forward ballistic momentum (takeoff_vz={takeoff_vz:.2}, worst_vz={worst_vz:.2})"
    );
}

// ============================================================================
// F7: Honest Non-Teleporting Landing Spot (No Upside-Down Magic Righting)
// ============================================================================
#[test]
fn fidelity_f7_no_magic_upside_down_midair_righting() {
    // Launch a slow open backflip and verify that when the athlete is upside-down (torso_up_dot < -0.4),
    // releasing all keys does NOT magically snap them right-side-up against angular momentum!
    let mut world = ParkourWorld::new();
    for _ in 0..15 {
        world.step(DT, LimbInput::default());
    }
    let mut saw_upside_down = false;
    let mut instant_jump_up = false;
    let mut prev_up = 1.0_f32;
    for f in 0..60 {
        let t = f as f32 * DT;
        let inp = if t < 0.10 {
            LimbInput {
                torso_pitch: -0.65,
                push_off: true,
                ..Default::default()
            }
        } else {
            LimbInput::default()
        };
        let telem = world.step(DT, inp);
        if !telem.feet_grounded && telem.torso_up_dot < -0.35 {
            saw_upside_down = true;
            if telem.torso_up_dot - prev_up > 0.35 {
                instant_jump_up = true;
            }
        }
        prev_up = telem.torso_up_dot;
    }
    println!("[F7 Honest Spot] saw_upside_down={saw_upside_down}, instant_jump_up={instant_jump_up}");
    assert!(!instant_jump_up, "Being upside-down must NEVER magically teleport upright in one frame");
}

// ============================================================================
// F8: Complete Grounded & Airborne Single-Limb Honesty Matrix
// ============================================================================
#[test]
fn fidelity_f8_single_limb_honesty_matrix_ground_and_air() {
    type CheckFn = fn(&game_tricking::physics::JointAngles) -> f32;
    let cases: [(&str, LimbInput, CheckFn, f32); 8] = [
        (
            "Head Left (Q)",
            LimbInput { head_turn: -1.0, ..Default::default() },
            |j| deg(j.neck[1]),
            38.0,
        ),
        (
            "Head Right (E)",
            LimbInput { head_turn: 1.0, ..Default::default() },
            |j| -deg(j.neck[1]),
            38.0,
        ),
        (
            "Arms Up (U)",
            LimbInput { arm_raise: 1.0, ..Default::default() },
            |j| deg(j.l_shoulder[0]).min(deg(j.r_shoulder[0])),
            85.0,
        ),
        (
            "Tuck Arms+Legs (Shift)",
            LimbInput { arm_tuck: true, ..Default::default() },
            |j| (-deg(j.l_knee_x)).min(-deg(j.r_knee_x)),
            65.0,
        ),
        (
            "Kick Left (1)",
            LimbInput { kick_left: true, ..Default::default() },
            |j| deg(j.l_hip[0]),
            55.0,
        ),
        (
            "Kick Right (2)",
            LimbInput { kick_right: true, ..Default::default() },
            |j| deg(j.r_hip[0]),
            55.0,
        ),
        (
            "Bend Forward (I)",
            LimbInput { torso_pitch: 1.0, ..Default::default() },
            |j| -deg(j.spine[0]),
            25.0,
        ),
        (
            "Roll Left (J)",
            LimbInput { torso_roll: -1.0, ..Default::default() },
            |j| deg(j.spine[2]),
            16.0,
        ),
    ];

    for (name, inp, metric, min_deg) in cases {
        // Grounded check
        let mut g_world = ParkourWorld::new();
        let mut det = TrickDetector::new(80.0);
        for _ in 0..20 {
            g_world.step(DT, LimbInput::default());
        }
        let mut peak_g = f32::MIN;
        let mut worst_clr_g = f32::MAX;
        for _ in 0..32 {
            let t = g_world.step(DT, inp);
            det.update(DT, DT, &t, &inp);
            assert_strict_rom(&g_world, &format!("F8_ground_{name}"));
            peak_g = peak_g.max(metric(&g_world.measure_joint_angles()));
            worst_clr_g = worst_clr_g.min(g_world.measure_self_clearances().worst_clearance);
        }

        // Airborne check
        let mut a_world = launch_plain_vertical_jump();
        let mut peak_a = f32::MIN;
        let mut worst_clr_a = f32::MAX;
        for _ in 0..24 {
            let t = a_world.step(DT, inp);
            assert_strict_rom(&a_world, &format!("F8_air_{name}"));
            if t.feet_grounded {
                break;
            }
            peak_a = peak_a.max(metric(&a_world.measure_joint_angles()));
            worst_clr_a = worst_clr_a.min(a_world.measure_self_clearances().worst_clearance);
        }

        println!(
            "[F8 {name:<22}] ground={peak_g:5.1}deg (clr={worst_clr_g:+.3}m, slowmo={}) | air={peak_a:5.1}deg (clr={worst_clr_a:+.3}m)",
            det.is_mid_trick()
        );
        assert!(
            peak_g >= min_deg,
            "F8 Grounded {name}: expected >= {min_deg:.1}deg response, got {peak_g:.1}deg"
        );
        assert!(
            peak_a >= min_deg,
            "F8 Airborne {name}: expected >= {min_deg:.1}deg response, got {peak_a:.1}deg"
        );
        assert!(
            worst_clr_g >= -0.015 && worst_clr_a >= -0.015,
            "F8 {name}: self-collision detected (ground={worst_clr_g:+.3}m, air={worst_clr_a:+.3}m)"
        );
        assert!(
            !det.is_mid_trick(),
            "F8 Grounded {name}: single-limb motion on ground must NOT falsely trigger mid-trick!"
        );
    }
}
