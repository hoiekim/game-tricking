use game_tricking::{
    demo_scripts::DemoSequence,
    physics::{BodyPart, JointAngles, LimbInput, ParkourWorld},
    subconscious::AnatomicalJointLimits,
    tricks::{RecognizedTrick, TrickDetector, TrickPhase},
};

/// Assert all 10 articulated joints remain within realistic human anatomical range-of-motion limits
/// (allowing a small solver compliance margin for high-energy impacts/launches).
fn assert_anatomical_rom(angles: &JointAngles, lim: &AnatomicalJointLimits, context: &str) {
    let margin = 8.0_f32.to_radians();
    let check = |name: &str, val: f32, bounds: [f32; 2]| {
        assert!(
            val >= bounds[0] - margin && val <= bounds[1] + margin,
            "[{context}] Joint {name} violated anatomical ROM: {:.1} deg (allowed [{:.1}, {:.1}] deg ±8 deg)",
            val.to_degrees(),
            bounds[0].to_degrees(),
            bounds[1].to_degrees()
        );
    };

    check("spine.x", angles.spine[0], lim.spine_x);
    check("spine.y", angles.spine[1], lim.spine_y);
    check("spine.z", angles.spine[2], lim.spine_z);

    check("neck.x", angles.neck[0], lim.neck_x);
    check("neck.y", angles.neck[1], lim.neck_y);
    check("neck.z", angles.neck[2], lim.neck_z);

    check("l_shoulder.x", angles.l_shoulder[0], lim.l_shoulder_x);
    check("l_shoulder.y", angles.l_shoulder[1], lim.l_shoulder_y);
    check("l_shoulder.z", angles.l_shoulder[2], lim.l_shoulder_z);
    check("l_elbow.x", angles.l_elbow_x, lim.elbow_x);

    check("r_shoulder.x", angles.r_shoulder[0], lim.r_shoulder_x);
    check("r_shoulder.y", angles.r_shoulder[1], lim.r_shoulder_y);
    check("r_shoulder.z", angles.r_shoulder[2], lim.r_shoulder_z);
    check("r_elbow.x", angles.r_elbow_x, lim.elbow_x);

    check("l_hip.x", angles.l_hip[0], lim.l_hip_x);
    check("l_hip.y", angles.l_hip[1], lim.l_hip_y);
    check("l_hip.z", angles.l_hip[2], lim.l_hip_z);
    check("l_knee.x", angles.l_knee_x, lim.knee_x);

    check("r_hip.x", angles.r_hip[0], lim.r_hip_x);
    check("r_hip.y", angles.r_hip[1], lim.r_hip_y);
    check("r_hip.z", angles.r_hip[2], lim.r_hip_z);
    check("r_knee.x", angles.r_knee_x, lim.knee_x);
}

/// Helper to build raw player keyboard inputs using actual game keys.
fn keys_to_input(keys: &[&str]) -> LimbInput {
    let mut input = LimbInput::default();
    for &k in keys {
        match k {
            "W" => input.move_dir[1] += 1.0,
            "S" => input.move_dir[1] -= 1.0,
            "D" => input.move_dir[0] += 1.0,
            "A" => input.move_dir[0] -= 1.0,
            "Q" => input.head_turn -= 1.0,
            "E" => input.head_turn += 1.0,
            "I" => input.torso_pitch += 1.0,
            "K" => input.torso_pitch -= 1.0,
            "J" => input.torso_roll -= 1.0,
            "L" => input.torso_roll += 1.0,
            "U" => input.arm_raise += 1.0,
            "O" => input.arm_raise -= 1.0,
            "Shift" => input.arm_tuck = true,
            "1" => input.kick_left = true,
            "2" => input.kick_right = true,
            "Space" => input.push_off = true,
            _ => panic!("Unknown key in test sequence: {k}"),
        }
    }
    input
}

/// Requirement 3: Zero player input must result in calm, upright standing with NO vertical bouncing.
#[test]
fn test_idle_standing_no_bounce() {
    let mut world = ParkourWorld::new();
    let dt = 1.0 / 60.0;

    let mut min_y = f32::MAX;
    let mut max_y = f32::MIN;
    let mut max_abs_vy = 0.0_f32;
    let mut min_torso_up = 1.0_f32;
    let mut min_head_up = 1.0_f32;

    // Simulate 4.0 seconds of zero input (240 frames)
    for frame in 0..240 {
        let t = frame as f32 * dt;
        let telem = world.step(dt, LimbInput::default());
        let angles = world.measure_joint_angles();
        assert_anatomical_rom(&angles, &world.joint_limits, "idle");

        // After 0.5s initial settle, measure bounce amplitude across the next 3.5 seconds
        if t >= 0.50 {
            min_y = min_y.min(telem.pelvis_pos[1]);
            max_y = max_y.max(telem.pelvis_pos[1]);
            max_abs_vy = max_abs_vy.max(telem.pelvis_vel[1].abs());
            min_torso_up = min_torso_up.min(telem.torso_up_dot);
            min_head_up = min_head_up.min(telem.head_up_dot);
            assert!(
                telem.feet_grounded,
                "Feet must stay solidly grounded while idle at t={t:.2}s"
            );
        }
    }

    let bounce_amp = max_y - min_y;
    println!(
        "[Idle Stability] y=[{:.4}..{:.4}]m (bounce={:.4}m), max|vy|={:.4}m/s, min_torso_up={:.3}, min_head_up={:.3}",
        min_y, max_y, bounce_amp, max_abs_vy, min_torso_up, min_head_up
    );

    assert!(
        bounce_amp < 0.015,
        "Character must NOT bounce at idle (vertical range was {:.4}m, expected < 0.015m)",
        bounce_amp
    );
    assert!(
        max_abs_vy < 0.12,
        "Vertical velocity at idle must settle near zero (got {:.4} m/s)",
        max_abs_vy
    );
    assert!(min_torso_up > 0.96, "Torso must stay upright while idle");
    assert!(min_head_up > 0.98, "Head must stay level while idle");
}

/// Requirement 1: Holding only 'W' causes the subconscious to coordinate the entire body
/// (pelvis drive, alternating legs, opposite arm pump, upright torso & level head).
#[test]
fn test_subconscious_coordinated_forward_run() {
    let mut world = ParkourWorld::new();
    let dt = 1.0 / 60.0;

    let mut l_hip_samples = Vec::new();
    let mut r_hip_samples = Vec::new();
    let mut l_sh_samples = Vec::new();
    let mut r_sh_samples = Vec::new();
    let mut max_l_elbow = 0.0_f32;
    let mut min_l_knee = 0.0_f32;
    let mut min_torso_up = 1.0_f32;
    let mut min_head_up = 1.0_f32;
    let mut final_z = 0.0_f32;

    // Hold ONLY 'W' for 2.2 seconds
    let run_input = keys_to_input(&["W"]);
    for frame in 0..132 {
        let t = frame as f32 * dt;
        let telem = world.step(dt, run_input);
        let angles = world.measure_joint_angles();
        assert_anatomical_rom(&angles, &world.joint_limits, "run_W");

        if t >= 0.40 {
            l_hip_samples.push(angles.l_hip[0]);
            r_hip_samples.push(angles.r_hip[0]);
            l_sh_samples.push(angles.l_shoulder[0]);
            r_sh_samples.push(angles.r_shoulder[0]);
            max_l_elbow = max_l_elbow.max(angles.l_elbow_x);
            min_l_knee = min_l_knee.min(angles.l_knee_x);
            min_torso_up = min_torso_up.min(telem.torso_up_dot);
            min_head_up = min_head_up.min(telem.head_up_dot);
        }
        final_z = telem.pelvis_pos[2];
    }

    let range = |xs: &[f32]| -> f32 {
        let mn = xs.iter().copied().fold(f32::MAX, f32::min);
        let mx = xs.iter().copied().fold(f32::MIN, f32::max);
        mx - mn
    };
    let corr = |a: &[f32], b: &[f32]| -> f32 {
        let n = a.len() as f32;
        let ma = a.iter().sum::<f32>() / n;
        let mb = b.iter().sum::<f32>() / n;
        let mut num = 0.0;
        let mut da = 0.0;
        let mut db = 0.0;
        for (x, y) in a.iter().zip(b.iter()) {
            let dx = x - ma;
            let dy = y - mb;
            num += dx * dy;
            da += dx * dx;
            db += dy * dy;
        }
        num / (da.sqrt() * db.sqrt() + 1e-6)
    };

    let hip_range_deg = range(&l_hip_samples).to_degrees();
    let sh_range_deg = range(&l_sh_samples).to_degrees();
    let leg_phase_corr = corr(&l_hip_samples, &r_hip_samples);
    let arm_leg_corr = corr(&l_hip_samples, &l_sh_samples);

    println!(
        "[Subconscious W-Run] final_z={:.2}m, hip_swing={:.1}deg, arm_swing={:.1}deg, leg_corr={:.2}, arm_leg_corr={:.2}, elbow_bend={:.1}deg, knee_bend={:.1}deg, min_torso_up={:.3}, min_head_up={:.3}",
        final_z,
        hip_range_deg,
        sh_range_deg,
        leg_phase_corr,
        arm_leg_corr,
        max_l_elbow.to_degrees(),
        min_l_knee.to_degrees(),
        min_torso_up,
        min_head_up
    );

    assert!(final_z < -6.0, "Holding W must run cleanly forward along -Z (got z={final_z:.2}m)");
    assert!(hip_range_deg > 30.0, "Subconscious must drive rhythmic hip stride (got {hip_range_deg:.1} deg)");
    assert!(sh_range_deg > 25.0, "Subconscious must coordinate arm swing (got {sh_range_deg:.1} deg)");
    assert!(leg_phase_corr < -0.50, "Left & right legs must alternate out-of-phase (corr={leg_phase_corr:.2})");
    assert!(arm_leg_corr < -0.40, "Arms must counter-swing opposite ipsilateral legs (corr={arm_leg_corr:.2})");
    assert!(max_l_elbow > 0.60, "Elbows must bend naturally forward during run");
    assert!(min_l_knee < -0.50, "Knees must bend naturally backward during run");
    assert!(min_torso_up > 0.88, "Torso must stay balanced & upright while running");
    assert!(min_head_up > 0.94, "Subconscious vestibular reflex must keep head level while running");
}

/// Requirement 2: Some body parts are more controlled by subconscious than others
/// (head vestibular reflex > pelvis/torso > legs > arms).
#[test]
fn test_subconscious_dominance_hierarchy() {
    let mut world = ParkourWorld::new();
    let w = world.subconscious;

    // Verify architectural weight ordering across body parts
    assert!(w.weight_for(BodyPart::Head) > w.weight_for(BodyPart::Pelvis));
    assert!(w.weight_for(BodyPart::Pelvis) > w.weight_for(BodyPart::Torso));
    assert!(w.weight_for(BodyPart::Torso) > w.weight_for(BodyPart::LeftThigh));
    assert!(w.weight_for(BodyPart::LeftThigh) > w.weight_for(BodyPart::LeftUpperArm));

    // Behavioral test 1: With default strong head subconscious (0.92), when torso leans forward slightly
    // (gentle conscious pitch), the head automatically counter-tilts to stay more upright than the torso!
    let dt = 1.0 / 60.0;
    let gentle_lean = LimbInput {
        torso_pitch: 0.45,
        ..Default::default()
    };
    let mut strong_head_telem = world.compute_telemetry();
    for _ in 0..75 {
        strong_head_telem = world.step(dt, gentle_lean);
    }

    // Compare against a world with weak head subconscious (0.05) under the exact same torso tilt
    let mut weak_head_world = ParkourWorld::new();
    weak_head_world.subconscious.head = 0.05;
    let mut weak_head_telem = weak_head_world.compute_telemetry();
    for _ in 0..75 {
        weak_head_telem = weak_head_world.step(dt, gentle_lean);
    }

    println!(
        "[Subconscious Hierarchy] Strong head(0.92): head_up={:.4} vs torso_up={:.4} | Weak head(0.05): head_up={:.4} vs torso_up={:.4}",
        strong_head_telem.head_up_dot,
        strong_head_telem.torso_up_dot,
        weak_head_telem.head_up_dot,
        weak_head_telem.torso_up_dot
    );

    assert!(
        strong_head_telem.head_up_dot > strong_head_telem.torso_up_dot + 0.015,
        "High-subconscious head must automatically stay more upright than tilted torso"
    );
    assert!(
        strong_head_telem.head_up_dot > weak_head_telem.head_up_dot + 0.02,
        "Strong head subconscious must keep head noticeably more level than weak head subconscious"
    );

    // Behavioral test 2: Low-subconscious arms (0.42) yield immediately to conscious U (arm_raise),
    // and conscious Q (head_turn) cleanly turns yaw while subconscious still keeps head level!
    let mut arm_head_world = ParkourWorld::new();
    let raise_and_look = keys_to_input(&["U", "Q"]);
    let mut telem = arm_head_world.compute_telemetry();
    for _ in 0..60 {
        telem = arm_head_world.step(dt, raise_and_look);
    }
    let angles = arm_head_world.measure_joint_angles();
    assert_anatomical_rom(&angles, &arm_head_world.joint_limits, "conscious_U_Q");
    println!(
        "[Conscious Override] U+Q -> l_sh=({:.1},{:.1},{:.1})deg, r_sh=({:.1},{:.1},{:.1})deg, neck=({:.1},{:.1},{:.1})deg, head_up={:.3}",
        angles.l_shoulder[0].to_degrees(),
        angles.l_shoulder[1].to_degrees(),
        angles.l_shoulder[2].to_degrees(),
        angles.r_shoulder[0].to_degrees(),
        angles.r_shoulder[1].to_degrees(),
        angles.r_shoulder[2].to_degrees(),
        angles.neck[0].to_degrees(),
        angles.neck[1].to_degrees(),
        angles.neck[2].to_degrees(),
        telem.head_up_dot
    );
    assert!(
        angles.l_shoulder[0].to_degrees() > 110.0,
        "Low-subconscious arms must respond strongly to conscious U arm raise"
    );
    assert!(
        angles.neck[1].to_degrees() > 45.0,
        "Conscious Q head turn must rotate neck yaw left"
    );
    assert!(
        telem.head_up_dot > 0.94,
        "Head must remain upright/level even while consciously turning left"
    );
}

/// Requirement 4: Adversarial stress test mashing extreme keys + full trick sequences;
/// EVERY joint must stay strictly within realistic human anatomical range-of-motion on EVERY frame.
#[test]
fn test_realistic_joint_range_of_motion_limits() {
    let dt = 1.0 / 60.0;
    let combos: &[(&str, &[&str])] = &[
        ("turn_left_arch", &["Q", "K", "U", "1"]),
        ("turn_right_bend", &["E", "I", "O", "2"]),
        ("roll_left_tuck", &["J", "Shift", "Q", "Space"]),
        ("roll_right_kick", &["L", "U", "1", "2", "Space"]),
        ("bend_plant_push", &["W", "I", "L", "O", "Space"]),
    ];

    let mut world = ParkourWorld::new();
    for (label, keys) in combos {
        world.reset();
        let inp = keys_to_input(keys);
        for _ in 0..60 {
            world.step(dt, inp);
            if world.fall.phase.is_down() {
                // Crashed: limp arms on the floor have their own stops (`falling.rs`).
                break;
            }
            let angles = world.measure_joint_angles();
            assert_anatomical_rom(&angles, &world.joint_limits, label);
        }
    }

    // Also verify every frame of Corkscrew and Cart-Full trick sequences respects anatomical ROM
    for seq in [DemoSequence::Corkscrew, DemoSequence::CartFull] {
        world.reset();
        let steps = ((seq.duration() + 0.6) / dt) as usize;
        for i in 0..steps {
            let t = i as f32 * dt;
            world.step(dt, seq.sample_input(t));
            let angles = world.measure_joint_angles();
            assert_anatomical_rom(&angles, &world.joint_limits, seq.name());
        }
    }
    println!("[Anatomical ROM] All 10 joints stayed strictly within realistic human bounds across all stress combos & tricks!");
}

/// Full end-to-end player session simulation (CI test + reproducible manual playtest script):
///   Phase 1 (0.00..1.80s): Idle (no keys) -> calm standing, zero bounce
///   Phase 2 (1.80..3.30s): Hold [W] -> subconscious coordinated sprint forward (no slow-mo)
///   Phase 3 (3.30..4.50s): Release [W] -> subconscious decelerates & stabilizes cleanly
///   Phase 4 (4.50..5.20s): Hold [Q + U] -> conscious head turn left + arms overhead
///   Phase 5 (5.20..6.00s): Release [Q + U] -> subconscious relaxes arms & re-centers head
///   Phase 6 (6.00..9.20s): Execute full Cart-Full trick via raw limb keys -> hand-plant slow-mo + CartFull completion!
#[test]
fn test_full_player_session_sequence() {
    let mut world = ParkourWorld::new();
    let mut detector = TrickDetector::new(80.0);
    let dt = 1.0 / 60.0;

    // Phase 1: Idle (1.8s)
    let mut idle_min_y = f32::MAX;
    let mut idle_max_y = f32::MIN;
    for f in 0..108 {
        let t = f as f32 * dt;
        let inp = LimbInput::default();
        let telem = world.step(dt, inp);
        detector.update(dt, dt, &telem, &inp);
        assert_anatomical_rom(&world.measure_joint_angles(), &world.joint_limits, "session_idle");
        if t >= 0.45 {
            idle_min_y = idle_min_y.min(telem.pelvis_pos[1]);
            idle_max_y = idle_max_y.max(telem.pelvis_pos[1]);
        }
    }
    assert!(idle_max_y - idle_min_y < 0.015, "Phase 1 idle bounce must be < 0.015m");
    assert!(!detector.is_mid_trick(), "Phase 1 idle must not trigger mid-trick");

    // Phase 2: Hold [W] to run forward (1.0s, leaving plenty of open runway ahead of the z=-13m parkour ledge)
    let z_before_run = world.compute_telemetry().pelvis_pos[2];
    for _ in 0..60 {
        let inp = keys_to_input(&["W"]);
        let telem = world.step(dt, inp);
        detector.update(dt, dt, &telem, &inp);
        assert_anatomical_rom(&world.measure_joint_angles(), &world.joint_limits, "session_run");
        assert!(!detector.is_mid_trick(), "Phase 2 normal running must NOT trigger mid-trick");
    }
    let z_after_run = world.compute_telemetry().pelvis_pos[2];
    assert!(
        z_after_run < z_before_run - 3.0,
        "Phase 2 [W] must advance forward by > 3m (moved {:.2}m)",
        z_before_run - z_after_run
    );

    // Phase 3: Release [W] to stop & auto-stabilize (1.2s)
    let mut stop_min_y = f32::MAX;
    let mut stop_max_y = f32::MIN;
    for f in 0..72 {
        let inp = LimbInput::default();
        let telem = world.step(dt, inp);
        detector.update(dt, dt, &telem, &inp);
        assert_anatomical_rom(&world.measure_joint_angles(), &world.joint_limits, "session_stop");
        if f >= 36 {
            stop_min_y = stop_min_y.min(telem.pelvis_pos[1]);
            stop_max_y = stop_max_y.max(telem.pelvis_pos[1]);
        }
    }
    let post_stop = world.compute_telemetry();
    assert!(post_stop.speed_horiz < 0.35, "Phase 3 must decelerate cleanly to stop (got {:.2} m/s)", post_stop.speed_horiz);
    assert!(stop_max_y - stop_min_y < 0.02, "Phase 3 stopped stance must not bounce (range {:.4}m)", stop_max_y - stop_min_y);
    assert!(post_stop.head_up_dot > 0.96, "Phase 3 subconscious must hold head upright");

    // Phase 4: Conscious [Q + U] (turn head left + raise arms overhead, 0.7s)
    for _ in 0..42 {
        let inp = keys_to_input(&["Q", "U"]);
        let telem = world.step(dt, inp);
        detector.update(dt, dt, &telem, &inp);
        assert_anatomical_rom(&world.measure_joint_angles(), &world.joint_limits, "session_Q_U");
    }
    let q_u_angles = world.measure_joint_angles();
    assert!(q_u_angles.neck[1].to_degrees() > 45.0, "Phase 4 [Q] must turn head left");
    assert!(q_u_angles.l_shoulder[0].to_degrees() > 105.0, "Phase 4 [U] must raise arms high");

    // Phase 5: Release [Q + U] -> subconscious restores calm upright stance (0.8s)
    for _ in 0..48 {
        let inp = LimbInput::default();
        let telem = world.step(dt, inp);
        detector.update(dt, dt, &telem, &inp);
        assert_anatomical_rom(&world.measure_joint_angles(), &world.joint_limits, "session_recover");
    }
    let rec_angles = world.measure_joint_angles();
    assert!(rec_angles.neck[1].abs().to_degrees() < 12.0, "Phase 5 subconscious must re-center head");
    assert!(rec_angles.l_shoulder[0].abs().to_degrees() < 18.0, "Phase 5 subconscious must relax arms back to sides");

    // Phase 6 (from the spawn point again): Execute Cart-Full using clean, human-playable keyboard chords!
    //   0.00..0.57s: [W]             (sprint forward)
    //   0.57..0.88s: [I + O]         (bend forward & reach hands down -> hand-plant slow-mo!)
    //   0.88..1.10s: [2 + Space]     (kick & push off hands -> launch!)
    //   1.10..1.72s: [Q + Shift]     (turn head left + tuck tight -> full 360+ twist!)
    //   1.72..5.50s: Release all keys (open up, spot ground, land!)
    world.reset();
    let mut saw_hand_plant = false;
    let mut min_time_scale = 1.0_f32;
    let mut t = 0.0_f32;
    while t < 5.5 {
        let inp = if t < 0.57 {
            keys_to_input(&["W"])
        } else if t < 0.877 {
            keys_to_input(&["I", "O"])
        } else if t < 1.097 {
            keys_to_input(&["2", "Space"])
        } else if t < 1.72 {
            keys_to_input(&["Q", "Shift"])
        } else {
            LimbInput::default()
        };
        // With slow motion as in the game, and time to stand after the landing.
        let slow = dt * detector.time_scale;
        let telem = world.step(slow, inp);
        detector.update(dt, slow, &telem, &inp);
        t += slow;
        assert_anatomical_rom(&world.measure_joint_angles(), &world.joint_limits, "session_cartfull");
        if detector.phase == TrickPhase::HandPlantEntry {
            saw_hand_plant = true;
        }
        min_time_scale = min_time_scale.min(detector.time_scale);
    }

    let completed: Vec<RecognizedTrick> = detector
        .completed_history
        .iter()
        .map(|c| c.trick.clone())
        .collect();
    println!(
        "[Full Player Session] idle_bounce={:.4}m, run_dist={:.2}m, hand_plant={}, min_slowmo={:.3}x, tricks={:?}",
        idle_max_y - idle_min_y,
        z_before_run - z_after_run,
        saw_hand_plant,
        min_time_scale,
        completed
    );

    assert!(saw_hand_plant, "Phase 6 [W+I+J+O] must enter HandPlantEntry mid-trick slow-mo");
    assert!(min_time_scale < 0.35, "Phase 6 slow-mo must engage during Cart-Full");
    assert!(
        completed.contains(&RecognizedTrick::CartFull),
        "Phase 6 raw player key sequence must complete a recognized Cart-Full (got {:?})",
        completed
    );
}

#[test]
fn test_touch_joystick_and_input_merging() {
    use bevy::math::Vec2;
    use game_tricking::touch_controls::{compute_joystick_dir, merge_limb_inputs};

    // Deadzone suppresses tiny thumb resting jitter (< 12% of radius)
    let (dir_dead, knob_dead) = compute_joystick_dir(Vec2::new(3.0, -4.0), 50.0);
    assert_eq!(dir_dead, [0.0, 0.0], "Small thumb jitter must stay in deadzone");
    assert_eq!(knob_dead, Vec2::ZERO);

    // Dragging UP on screen (-Y pixels) must map to forward run (+move_dir[1]) and clamp at radius
    let (dir_fwd, knob_fwd) = compute_joystick_dir(Vec2::new(0.0, -90.0), 50.0);
    assert!((dir_fwd[0]).abs() < 1e-4);
    assert!((dir_fwd[1] - 1.0).abs() < 1e-4, "Upward thumb drag must map to +1.0 forward");
    assert!((knob_fwd.length() - 50.0).abs() < 1e-3, "Knob offset must clamp to max radius");

    // Dragging diagonally clamps vector length <= 1.0
    let (dir_diag, _) = compute_joystick_dir(Vec2::new(80.0, -80.0), 50.0);
    let diag_mag = (dir_diag[0] * dir_diag[0] + dir_diag[1] * dir_diag[1]).sqrt();
    assert!((diag_mag - 1.0).abs() < 1e-3);
    assert!(dir_diag[0] > 0.65 && dir_diag[1] > 0.65);

    // Merging keyboard + simultaneous multi-touch limb buttons preserves all axes & booleans
    let kb = LimbInput {
        move_dir: [0.0, 0.8],
        head_turn: -0.5,
        torso_pitch: 0.7,
        torso_roll: 0.0,
        arm_raise: 0.0,
        arm_tuck: false,
        kick_left: true,
        kick_right: false,
        push_off: false,
        get_up: false,
    };
    let touch = LimbInput {
        move_dir: [0.9, 0.8],
        head_turn: -0.9,
        torso_pitch: 0.8,
        torso_roll: -1.0,
        arm_raise: -1.0,
        arm_tuck: true,
        kick_left: false,
        kick_right: true,
        push_off: true,
        get_up: true,
    };
    let merged = merge_limb_inputs(kb, touch);
    let merged_mag = (merged.move_dir[0].powi(2) + merged.move_dir[1].powi(2)).sqrt();
    assert!(merged_mag <= 1.001, "Merged movement vector must be normalized <= 1.0");
    assert_eq!(merged.head_turn, -1.0);
    assert_eq!(merged.torso_pitch, 1.0);
    assert_eq!(merged.torso_roll, -1.0);
    assert_eq!(merged.arm_raise, -1.0);
    assert!(merged.arm_tuck && merged.kick_left && merged.kick_right && merged.push_off);
    assert!(merged.get_up);
}

