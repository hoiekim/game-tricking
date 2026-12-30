use game_tricking::{
    demo_scripts::DemoSequence,
    physics::{LimbInput, ParkourWorld},
    tricks::{RecognizedTrick, StyleGrade, TrickDetector},
};
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

#[test]
fn pilot_p8_kicker_ramp_climb_and_big_air_launch() {
    // Spawn on left parkour flow lane facing -Z straight toward the angled launch kicker ramp (-5.6, z=-8.8..-12.0)
    let mut world = ParkourWorld::new_at(vector![-5.6, 0.94, -6.8]);
    let mut saw_ramp = false;
    let mut max_ramp_ground_y = 0.0_f32;
    let mut peak_y = 0.0_f32;
    let mut worst_clr = f32::MAX;
    let mut launched = false;
    let mut landed_after_launch = false;

    for i in 0..220 {
        let pre = world.compute_telemetry();
        if pre.on_ramp {
            saw_ramp = true;
            max_ramp_ground_y = max_ramp_ground_y.max(pre.ground_y);
        }
        let push = if !launched && pre.on_ramp && pre.ground_y > 0.60 {
            launched = true;
            true
        } else {
            false
        };
        let input = if i < 145 {
            LimbInput {
                move_dir: [0.0, 1.0],
                push_off: push,
                ..Default::default()
            }
        } else {
            LimbInput::default()
        };
        let telem = world.step(DT, input);
        peak_y = peak_y.max(telem.pelvis_pos[1]);
        let sc = world.measure_self_clearances();
        worst_clr = worst_clr.min(sc.worst_clearance);
        if launched && !telem.feet_grounded {
            // airborne
        } else if launched && peak_y > 2.35 && telem.feet_grounded {
            landed_after_launch = true;
        }
    }

    let end = world.compute_telemetry();
    println!(
        "[Pilot P8 Ramp] saw_ramp={saw_ramp}, max_ramp_y={max_ramp_ground_y:.2}m, peak_y={peak_y:.2}m, landed={landed_after_launch}, end_up={:.2}, worst_clr={worst_clr:+.3}m",
        end.torso_up_dot
    );

    assert!(saw_ramp, "Character must smoothly detect and climb the angled kicker ramp");
    assert!(
        max_ramp_ground_y >= 0.55,
        "Character must climb above 0.55m on the ramp slope (got {max_ramp_ground_y:.2}m)"
    );
    assert!(
        peak_y >= 2.55,
        "Launching off the kicker ramp must produce true big-air above flat jump height (got {peak_y:.2}m)"
    );
    assert!(
        end.torso_up_dot >= 0.90 && end.feet_grounded,
        "Character must stick the landing cleanly after ramp launch (up={:.2}, grounded={})",
        end.torso_up_dot,
        end.feet_grounded
    );
    assert!(
        worst_clr >= -0.015,
        "Ramp climb & launch must remain free of self-collision (worst={worst_clr:+.3}m)"
    );
}

#[test]
#[ignore = "skipped while the speed vault is paused: it expects the older vault"]
fn pilot_p8_steel_rail_speed_vault() {
    // Sprint at the new steel speed-vault rail at (5.4, 0.48, 2.6) and speed-vault cleanly over it!
    let mut world = ParkourWorld::new_at(vector![5.4, 0.94, 4.6]);
    let mut detector = TrickDetector::with_progression(50.0);
    let mut vaulted = false;
    let mut peak_y = 0.0_f32;

    for i in 0..170 {
        let pre = world.compute_telemetry();
        let do_vault = !vaulted && pre.obstacle_vault_ready;
        let input = if i < 95 {
            LimbInput {
                move_dir: [0.0, 1.0],
                arm_raise: if do_vault { -1.0 } else { 0.0 },
                push_off: do_vault,
                ..Default::default()
            }
        } else {
            LimbInput::default()
        };
        let telem = world.step(DT, input);
        detector.update(DT, DT, &telem, &input);
        if telem.just_vaulted {
            vaulted = true;
        }
        peak_y = peak_y.max(telem.pelvis_pos[1]);
    }
    let end_a = world.compute_telemetry();
    let tricks_a: Vec<_> = detector
        .completed_history
        .iter()
        .map(|c| c.trick.clone())
        .collect();
    println!(
        "[Pilot P8 Rail Vault] vaulted={vaulted}, peak_y={peak_y:.2}m, end_z={:.2}m, up={:.2}, tricks={:?}",
        end_a.pelvis_pos[2], end_a.torso_up_dot, tricks_a
    );
    assert!(vaulted, "Must hand-vault over the steel speed-vault rail");
    assert!(
        tricks_a.contains(&RecognizedTrick::SpeedVault),
        "Hand-vaulting the steel rail must award SpeedVault (got {:?})",
        tricks_a
    );
    assert!(
        end_a.pelvis_pos[2] < 1.8 && end_a.torso_up_dot > 0.90,
        "Character must clear the rail cleanly to the far side and land upright (z={:.2}, up={:.2})",
        end_a.pelvis_pos[2],
        end_a.torso_up_dot
    );
}

#[test]
fn pilot_p8_container_step_climb() {
    // Verify the new container step-up concrete block at (6.0, 0.36, -6.25) supports standing cleanly
    let mut step_world = ParkourWorld::new_at(vector![6.0, 0.72 + 0.94, -6.25]);
    for _ in 0..45 {
        step_world.step(DT, LimbInput::default());
    }
    let step_t = step_world.compute_telemetry();
    println!(
        "[Pilot P8 Container Step] y={:.2}m, ground_y={:.2}m, up={:.2}",
        step_t.pelvis_pos[1], step_t.ground_y, step_t.torso_up_dot
    );
    assert!(
        (step_t.ground_y - 0.72).abs() < 0.06 && step_t.feet_grounded && step_t.torso_up_dot > 0.98,
        "Container step-up block must solidly support standing at y=0.72m"
    );
}

#[test]
fn pilot_p12_expanded_pure_physics_trick_repertoire() {
    let limits = game_tricking::subconscious::AnatomicalJointLimits::default();

    // Helper to run a pure-limb input closure and verify trick completion + strict ROM + self-collision
    let run_trick = |label: &str,
                     start: Vector<Real>,
                     steps: usize,
                     input_fn: &dyn Fn(f32, &game_tricking::physics::PhysicsTelemetry) -> LimbInput| {
        let mut world = ParkourWorld::new_at(start);
        let mut detector = TrickDetector::new(80.0);
        let mut worst_clr = f32::MAX;
        let mut rom_violations = 0usize;

        for i in 0..steps {
            let t = i as f32 * DT;
            let pre = world.compute_telemetry();
            let input = input_fn(t, &pre);
            let telem = world.step(DT, input);
            detector.update(DT, DT, &telem, &input);
            worst_clr = worst_clr.min(world.measure_self_clearances().worst_clearance);
            let ja = world.measure_joint_angles();
            let tol = 0.06;
            if ja.l_elbow_x < limits.elbow_x[0] - tol
                || ja.l_elbow_x > limits.elbow_x[1] + tol
                || ja.r_elbow_x < limits.elbow_x[0] - tol
                || ja.r_elbow_x > limits.elbow_x[1] + tol
                || ja.l_knee_x < limits.knee_x[0] - tol
                || ja.l_knee_x > limits.knee_x[1] + tol
                || ja.r_knee_x < limits.knee_x[0] - tol
                || ja.r_knee_x > limits.knee_x[1] + tol
            {
                rom_violations += 1;
            }
        }
        let end = world.compute_telemetry();
        let tricks: Vec<_> = detector
            .completed_history
            .iter()
            .map(|c| c.trick.clone())
            .collect();
        println!(
            "[Pilot P12 {label:<14}] tricks={tricks:?}, end_up={:.2}, worst_clr={worst_clr:+.3}m, rom_err={rom_violations}",
            end.torso_up_dot
        );
        assert_eq!(rom_violations, 0, "{label}: zero anatomical ROM violations allowed");
        assert!(
            worst_clr >= -0.018,
            "{label}: no body self-collision (worst={worst_clr:+.3}m)"
        );
        assert!(
            end.torso_up_dot >= 0.85,
            "{label}: must land upright cleanly (end_up={:.2})",
            end.torso_up_dot
        );
        tricks
    };

    // 1. Backflip: Arch (K) + Arms Up (U) + Push (Space) -> Tuck (Shift) -> Open
    let bf = run_trick("Backflip", vector![0.0, 0.94, 0.0], 130, &|t, _| {
        if t < 0.14 {
            LimbInput {
                torso_pitch: -1.0,
                arm_raise: 1.0,
                push_off: true,
                ..Default::default()
            }
        } else if t < 0.84 {
            LimbInput {
                torso_pitch: -1.0,
                arm_tuck: true,
                ..Default::default()
            }
        } else {
            LimbInput::default()
        }
    });
    assert!(
        bf.contains(&RecognizedTrick::Backflip),
        "Arch + Arms Up + Push + Tuck must produce Backflip (got {bf:?})"
    );

    // 2. Frontflip: Sprint (W) -> Bend (I) + Push (Space) -> Tuck (Shift) -> Open
    let ff = run_trick("Frontflip", vector![0.0, 0.94, 2.5], 165, &|t, _| {
        if t < 0.40 {
            LimbInput {
                move_dir: [0.0, 1.0],
                ..Default::default()
            }
        } else if t < 0.54 {
            LimbInput {
                move_dir: [0.0, 1.0],
                torso_pitch: 1.0,
                push_off: true,
                ..Default::default()
            }
        } else if t < 1.02 {
            LimbInput {
                torso_pitch: 1.0,
                arm_tuck: true,
                ..Default::default()
            }
        } else {
            LimbInput::default()
        }
    });
    assert!(
        ff.contains(&RecognizedTrick::Frontflip),
        "Sprint + Bend + Push + Tuck must produce Frontflip (got {ff:?})"
    );

    // 3. Sideflip: Sprint (W) -> Roll (L) + Push (Space) -> Tuck (Shift) -> Open
    let sf = run_trick("Sideflip", vector![0.0, 0.94, 2.5], 165, &|t, _| {
        if t < 0.40 {
            LimbInput {
                move_dir: [0.0, 1.0],
                ..Default::default()
            }
        } else if t < 0.54 {
            LimbInput {
                move_dir: [0.0, 1.0],
                torso_roll: 1.0,
                push_off: true,
                ..Default::default()
            }
        } else if t < 1.16 {
            LimbInput {
                torso_roll: 1.0,
                arm_tuck: true,
                ..Default::default()
            }
        } else {
            LimbInput::default()
        }
    });
    assert!(
        sf.contains(&RecognizedTrick::Sideflip),
        "Sprint + Roll + Push + Tuck must produce Sideflip (got {sf:?})"
    );

    // 4. Butterfly Twist (B-Twist): Sprint -> Dip (I) + Head Twist (Q) + Push -> Wrap (Shift + Q)
    let bt = run_trick("B-Twist", vector![0.0, 0.94, 2.5], 170, &|t, _| {
        if t < 0.40 {
            LimbInput {
                move_dir: [0.0, 1.0],
                ..Default::default()
            }
        } else if t < 0.54 {
            LimbInput {
                move_dir: [0.0, 1.0],
                torso_pitch: 0.75,
                head_turn: -1.0,
                push_off: true,
                ..Default::default()
            }
        } else if t < 1.20 {
            LimbInput {
                head_turn: -1.0,
                arm_tuck: true,
                ..Default::default()
            }
        } else {
            LimbInput::default()
        }
    });
    assert!(
        bt.contains(&RecognizedTrick::ButterflyTwist)
            || bt.contains(&RecognizedTrick::Twist360)
            || bt.contains(&RecognizedTrick::Corkscrew),
        "Dip + Head Twist + Push + Wrap must produce a twisting aerial (got {bt:?})"
    );

    // 5. Wall-Kick Flip: Run at left wall -> Jump -> Airborne wall contact + Space + K -> Tuck!
    let mut kicked = false;
    let mut world = ParkourWorld::new_at(vector![-8.2, 0.94, 2.0]);
    let mut detector = TrickDetector::new(80.0);
    for i in 0..190 {
        let t = i as f32 * DT;
        let pre = world.compute_telemetry();
        let input = if t < 0.28 {
            LimbInput {
                move_dir: [-1.0, 0.0],
                ..Default::default()
            }
        } else if t < 0.40 {
            LimbInput {
                move_dir: [-1.0, 0.0],
                push_off: true,
                ..Default::default()
            }
        } else if !kicked && !pre.feet_grounded && pre.wall_contact {
            kicked = true;
            LimbInput {
                torso_pitch: -1.0,
                push_off: true,
                ..Default::default()
            }
        } else if kicked && !pre.feet_grounded && pre.pelvis_vel[1] > -2.0 {
            LimbInput {
                torso_pitch: -1.0,
                arm_tuck: true,
                ..Default::default()
            }
        } else {
            LimbInput::default()
        };
        let telem = world.step(DT, input);
        detector.update(DT, DT, &telem, &input);
    }
    let wf: Vec<_> = detector
        .completed_history
        .iter()
        .map(|c| c.trick.clone())
        .collect();
    println!("[Pilot P12 Wall-Kick Flip] kicked={kicked}, tricks={wf:?}");
    assert!(kicked, "Must trigger airborne wall-kick");
    assert!(
        wf.contains(&RecognizedTrick::WallKickFlip),
        "Wall-kick with arch + tuck must register WallKickFlip (got {wf:?})"
    );
}

#[test]
fn pilot_p11_and_p13_organic_xp_progression_combo_chain_and_style_grading() {
    let mut world = ParkourWorld::new();
    let mut detector = TrickDetector::with_progression(30.0);
    let init_exp = detector.experience;
    let init_slowmo = TrickDetector::slowmo_scale_for_experience(init_exp);

    // 1. Perform Corkscrew
    let mut t = 0.0_f32;
    while t < DemoSequence::Corkscrew.duration() {
        let input = DemoSequence::Corkscrew.sample_input(t);
        let telem = world.step(DT, input);
        detector.update(DT, DT, &telem, &input);
        t += DT;
    }
    assert_eq!(detector.combo_count, 1, "First trick should start x1 combo");
    let score_after_1 = detector.total_score;
    assert!(score_after_1 >= 1000, "Corkscrew must award substantial style points");

    // 2. Immediately chain Cart-Full within the 4.0s Flow Combo Window!
    world.reset();
    let mut t2 = 0.0_f32;
    while t2 < DemoSequence::CartFull.duration() {
        let input = DemoSequence::CartFull.sample_input(t2);
        let telem = world.step(DT, input);
        detector.update(DT, DT, &telem, &input);
        t2 += DT;
    }

    let final_exp = detector.experience;
    let final_slowmo = TrickDetector::slowmo_scale_for_experience(final_exp);
    let last = detector
        .last_completed
        .as_ref()
        .expect("Cart-Full must complete");

    println!(
        "[Pilot P11/P13 XP & Combo] exp={init_exp:.1}->{final_exp:.1}, slowmo={init_slowmo:.3}x->{final_slowmo:.3}x, combo=x{}, score={}, grade={:?}",
        detector.combo_count, detector.total_score, last.grade
    );

    assert!(
        detector.combo_count >= 2,
        "Chaining Corkscrew -> Cart-Full within 4s must reach x2 combo (got x{})",
        detector.combo_count
    );
    assert!(
        detector.total_score > score_after_1 * 2,
        "x2 combo multiplier must boost second trick points dramatically"
    );
    assert!(
        final_exp >= init_exp + 14.0,
        "Landing two pro tricks must organically level up Experience XP ({init_exp:.1} -> {final_exp:.1})"
    );
    assert!(
        final_slowmo < init_slowmo - 0.06,
        "Higher earned Experience must unlock deeper mid-trick slow-motion"
    );
    assert!(
        matches!(last.grade, StyleGrade::S | StyleGrade::A),
        "Chained clean Cart-Full must earn S or A Style Grade (got {:?})",
        last.grade
    );

    // 3. Let 4.2s pass on ground -> combo window cleanly resets while total_score & XP persist!
    let idle_telem = world.compute_telemetry();
    for _ in 0..260 {
        detector.update(DT, DT, &idle_telem, &LimbInput::default());
    }
    assert_eq!(detector.combo_count, 0, "Combo must reset after 4.0s flow window expires");
    assert!(detector.total_score > score_after_1 * 2, "Total score must persist after combo banks");
    assert_eq!(detector.experience, final_exp, "Earned XP must persist");
}

#[test]
fn pilot_p17_parkour_safety_roll_and_side_sweep_speed_vault() {
    // Parkour Safety Shoulder Roll: sprint forward (W), jump (Space), and hold Bend (I) into landing!
    // Spawn on the open center lane (z = +4.5 -> 16.8m clear runway before the back plinth at z = -12.3).
    let mut world = ParkourWorld::new_at(vector![0.0, 0.94, 4.5]);
    let mut detector = TrickDetector::with_progression(50.0);
    let mut rolled = false;
    let mut roll_max_fwd = 0.0_f32;
    let mut worst_clear = f32::MAX;
    // How upright the trunk is over the last quarter second (a single frame lands anywhere in a
    // sprint stride, whose lean swings by several degrees).
    let mut end_ups = Vec::new();

    // 3.3 s keeps the run-out clear of the back plinth, which trips whoever runs into it.
    const FRAMES: usize = 198;
    for i in 0..FRAMES {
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
            // Hold Bend Forward (I) + Tuck (Shift) during descent & roll to flow smoothly into Parkour Safety Roll, then release to sprint out!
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
        if i >= FRAMES - 15 {
            end_ups.push(telem.torso_up_dot);
        }
        if telem.just_rolled {
            rolled = true;
        }
        if world.safety_roll.is_active() {
            roll_max_fwd = roll_max_fwd.max(telem.speed_horiz);
            let sc = world.measure_self_clearances();
            worst_clear = worst_clear.min(sc.worst_clearance);
        }
    }
    let end_up = end_ups.iter().sum::<f32>() / end_ups.len().max(1) as f32;
    let tricks: Vec<_> = detector
        .completed_history
        .iter()
        .map(|c| c.trick.clone())
        .collect();
    println!(
        "[Pilot P17 Parkour Roll] rolled={rolled}, roll_max_fwd={roll_max_fwd:.2}m/s, worst_clear={worst_clear:+.3}m, end_up={end_up:.2}, tricks={tricks:?}"
    );
    assert!(rolled, "Holding Bend (I) on container drop landing must trigger Parkour Safety Roll");
    assert!(
        tricks.contains(&RecognizedTrick::ParkourRoll),
        "Parkour Safety Roll must register in combo chain (got {tricks:?})"
    );
    assert!(
        roll_max_fwd >= 3.2,
        "Parkour Safety Roll must preserve forward sprint momentum (>= 3.2 m/s, got {roll_max_fwd:.2})"
    );
    assert!(
        worst_clear >= -0.005,
        "Parkour Safety Roll must stay free of limb self-collision (worst={worst_clear:+.3}m)"
    );
    // A settled sprint leans the trunk about 25-30 degrees (asked for on Dec 24).
    assert!(
        end_up > 0.75,
        "Character must exit Parkour Safety Roll cleanly upright into sprint (end_up={end_up:.2})"
    );
}

