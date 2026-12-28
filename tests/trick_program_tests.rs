use std::path::Path;

use game_tricking::motion_edits::CurveMode;
use game_tricking::move_edits::Joint as MoveJoint;
use game_tricking::physics::{LimbInput, ParkourWorld};
use game_tricking::trick_program::{
    ArenaKind, ProgramJoint, TrickLibrary, TrickProgram, PROGRAM_JOINTS,
};

fn load_trick(name: &str) -> TrickProgram {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("assets/tricks")
        .join(format!("{name}.trick"));
    let text = std::fs::read_to_string(&path).expect("read starter trick");
    TrickProgram::parse(&text).expect("parse starter trick")
}

#[test]
fn starter_tricks_load_roundtrip_and_execute_cleanly() {
    let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join("assets/tricks");
    let tricks = TrickProgram::load_dir(&dir).expect("load assets/tricks");
    assert!(tricks.len() >= 5, "expected at least 5 starter tricks");
    for t in &tricks {
        let reparsed = TrickProgram::parse(&t.to_text()).expect("roundtrip parse");
        assert_eq!(reparsed.id, t.id);
        assert_eq!(reparsed.phases.len(), t.phases.len());
        assert_eq!(reparsed.approach, t.approach);
        assert_eq!(reparsed.trigger, t.trigger);
    }
}

#[test]
fn webster_executes_one_foot_front_flip_and_sticks_landing() {
    let prog = load_trick("webster");
    let sim = prog.simulate();
    let m = sim.metrics;
    println!("webster: {m:?}");
    assert_eq!(m.push_blocked_count, 0);
    assert!(m.air_time >= 0.45, "webster air_time={:.2}", m.air_time);
    assert!(
        m.total_flip_deg >= 290.0,
        "webster flip_deg={:.1}",
        m.total_flip_deg
    );
    assert!(
        m.min_head_clearance >= 0.25,
        "webster min_head_clearance={:.2}",
        m.min_head_clearance
    );
    assert!(
        m.landed_on_feet,
        "webster did not stick landing (fell={}, torso_up={:.2}, flip={:.1})",
        m.fell, m.final_torso_up, m.total_flip_deg
    );
}

#[test]
fn aerial_executes_no_hands_cartwheel_and_sticks_landing() {
    let prog = load_trick("aerial");
    let sim = prog.simulate();
    let m = sim.metrics;
    println!("aerial: {m:?}");
    assert_eq!(m.push_blocked_count, 0);
    assert!(m.air_time >= 0.40, "aerial air_time={:.2}", m.air_time);
    assert!(
        m.total_roll_deg.abs() >= 280.0,
        "aerial roll_deg={:.1}",
        m.total_roll_deg
    );
    assert!(
        !m.hand_touched,
        "aerial must stay no-hands (hand_touched=true)"
    );
    assert!(
        m.landed_on_feet,
        "aerial did not stick landing (fell={}, torso_up={:.2}, roll={:.1})",
        m.fell, m.final_torso_up, m.total_roll_deg
    );
}

#[test]
fn gainer_flash_executes_running_backflip_and_sticks_landing() {
    let prog = load_trick("gainer_flash");
    let sim = prog.simulate();
    let m = sim.metrics;
    println!("gainer_flash: {m:?}");
    assert_eq!(m.push_blocked_count, 0);
    assert!(m.air_time >= 0.45, "gainer air_time={:.2}", m.air_time);
    assert!(
        m.total_flip_deg <= -280.0,
        "gainer flip_deg={:.1}",
        m.total_flip_deg
    );
    assert!(
        m.landed_on_feet,
        "gainer did not stick landing (fell={}, torso_up={:.2}, flip={:.1})",
        m.fell, m.final_torso_up, m.total_flip_deg
    );
}

#[test]
fn kong_vault_clears_custom_obstacle_and_lands_on_feet() {
    let prog = load_trick("kong_vault");
    assert!(
        matches!(prog.approach.arena, ArenaKind::Custom { .. }),
        "kong_vault should use a custom obstacle arena"
    );
    let sim = prog.simulate();
    let m = sim.metrics;
    println!("kong_vault: {m:?}");
    assert_eq!(m.push_blocked_count, 0);
    assert!(!sim.blocks.is_empty(), "custom obstacle block should spawn");
    assert!(m.apex_height >= 1.15, "kong_vault apex={:.2}", m.apex_height);
    assert!(
        m.landed_on_feet,
        "kong_vault did not stick landing (fell={}, torso_up={:.2})",
        m.fell, m.final_torso_up
    );
}

#[test]
fn scoot_executes_contact_yaw_turn_and_in_phase_curve_and_lands() {
    let prog = load_trick("scoot");
    assert!(
        prog.phases.iter().any(|p| p.yaw_turn.abs() >= 45.0),
        "scoot should use contact-gated yaw_turn"
    );
    assert!(
        prog.phases.iter().any(|p| !p.curves.is_empty()),
        "scoot should exercise in-phase joint curves"
    );
    let sim = prog.simulate();
    let m = sim.metrics;
    println!("scoot: {m:?}");
    assert_eq!(m.push_blocked_count, 0);
    assert!(
        m.landed_on_feet,
        "scoot did not stick landing (fell={}, torso_up={:.2})",
        m.fell, m.final_torso_up
    );
}

#[test]
fn combo_chain_preview_chains_webster_into_aerial() {
    let lib = TrickLibrary::load();
    let mut aerial = load_trick("aerial");
    aerial.approach.chain_from = Some("webster".into());
    let solo = load_trick("aerial").simulate_with_library(Some(&lib));
    let chained = aerial.simulate_with_library(Some(&lib));
    println!(
        "chained aerial: frames={} (solo={}), trick_start_s={:.2} (solo={:.2}), landed={}",
        chained.frames.len(),
        solo.frames.len(),
        chained.metrics.trick_start_s,
        solo.metrics.trick_start_s,
        chained.metrics.landed_on_feet
    );
    assert!(
        chained.metrics.trick_start_s > solo.metrics.trick_start_s + 0.3,
        "chained preview should include preceding webster execution"
    );
    assert_eq!(chained.metrics.push_blocked_count, 0);
}

#[test]
fn trick_library_fires_live_hotkey_and_combo_window() {
    let mut lib = TrickLibrary::load();
    assert!(lib.tricks.len() >= 5, "embedded/loaded trick library should have >= 5 tricks");

    let mut world = ParkourWorld::new();
    let dt = 1.0 / 60.0;
    let mut telem = world.step(dt, LimbInput::default());
    // Jog forward to satisfy min_speed >= 1.0 m/s
    let run_in = LimbInput {
        move_dir: [0.0, 1.0],
        ..Default::default()
    };
    for _ in 0..50 {
        telem = world.step(dt, run_in);
        lib.tick(dt, &world, &telem);
    }

    // Trigger key 3 (webster)
    let fired = lib.try_trigger_key(3, &mut world, &telem);
    assert_eq!(fired.as_deref(), Some("Webster (One-Foot Front Flip)"));
    assert!(world.trick_program.is_active());

    // Step until webster completes
    let mut finished = None;
    for _ in 0..180 {
        telem = world.step(dt, run_in);
        lib.tick(dt, &world, &telem);
        if let Some(done) = lib.just_completed.take() {
            finished = Some(done);
            break;
        }
    }
    let (title, landed) = finished.expect("webster should finish within 3s");
    assert_eq!(title, "Webster (One-Foot Front Flip)");
    assert!(landed, "live-triggered webster should land cleanly");
    assert!(lib.combo_window > 0.2, "landing should open combo chain window");
    assert_eq!(lib.last_completed_id.as_deref(), Some("webster"));

    // Chain key 4 (aerial) inside the combo window!
    let chained = lib.try_trigger_key(4, &mut world, &telem);
    assert_eq!(chained.as_deref(), Some("Aerial (No-Hands Cartwheel)"));
}

#[test]
fn all_26_program_dofs_and_new_move_edit_joints_roundtrip() {
    assert_eq!(ProgramJoint::ALL.len(), PROGRAM_JOINTS);
    assert_eq!(PROGRAM_JOINTS, 26);
    for &j in &ProgramJoint::ALL {
        assert_eq!(ProgramJoint::from_name(j.name()), Some(j));
    }

    // Verify new single-move edit joints (axial rolls, head_tilt, wrists, ankles)
    assert_eq!(MoveJoint::ALL.len(), 27);
    let new_joints = [
        MoveJoint::HeadTilt,
        MoveJoint::LeftArmRoll,
        MoveJoint::RightArmRoll,
        MoveJoint::LeftWrist,
        MoveJoint::RightWrist,
        MoveJoint::LeftThighRoll,
        MoveJoint::RightThighRoll,
        MoveJoint::LeftAnkle,
        MoveJoint::RightAnkle,
    ];
    for j in new_joints {
        assert_eq!(MoveJoint::from_name(j.name()), Some(j));
    }

    // Segments mode in-phase curve layers cleanly over base pose
    let mut prog = load_trick("scoot");
    let ph = &mut prog.phases[0];
    ph.pose[ProgramJoint::HeadTilt as usize] = 10.0;
    let c = ph.curve_mut(ProgramJoint::HeadTilt);
    c.mode = CurveMode::Segments;
    c.set_point(0.2, 0.0);
    c.set_point(0.6, 15.0);
    assert!((ph.joint_deg_at(ProgramJoint::HeadTilt, 0.1) - 10.0).abs() < 1e-4);
    assert!((ph.joint_deg_at(ProgramJoint::HeadTilt, 0.4) - 17.5).abs() < 1e-4);
    assert!((ph.joint_deg_at(ProgramJoint::HeadTilt, 0.8) - 10.0).abs() < 1e-4);
}

#[test]
fn auto_tune_recovers_mistuned_front_flip_to_stick_landing() {
    let mut bad = load_trick("webster");
    // Deliberately under-rotate and under-jump so it fails to land
    bad.phases[1].push.as_mut().unwrap().up = 4.0;
    bad.phases[1].push.as_mut().unwrap().flip = 4.6;
    let before = bad.simulate().metrics;
    let (tuned, after) = bad.auto_tune();
    println!("auto_tune before={before:?}\nafter={after:?}\ntuned:\n{}", tuned.to_text());
    assert!(
        after.landed_on_feet && after.total_flip_deg >= 290.0,
        "auto_tune should land cleanly (before_land={}, after={after:?})",
        before.landed_on_feet
    );
}
