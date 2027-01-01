use bevy::prelude::*;
use game_tricking::{
    character::{compute_character_smear_uniforms, RigBone},
    demo_scripts::DemoSequence,
    physics::{BodyPoseSnapshot, LimbInput, ParkourWorld},
    shaders::character_smear_pbr_mat,
    tricks::TrickDetector,
};
use rapier3d::na::Vector3;

fn canonical_skin_map() -> [Option<RigBone>; 24] {
    let mut map = [None; 24];
    for (i, &bone) in RigBone::ALL.iter().enumerate() {
        map[i] = Some(bone);
    }
    map
}

fn joint_weight(weights: &[Vec4; 6], idx: usize) -> f32 {
    let v = weights[idx / 4];
    match idx % 4 {
        0 => v.x,
        1 => v.y,
        2 => v.z,
        _ => v.w,
    }
}

#[test]
fn character_smear_material_is_strictly_opaque_mask_zero_transparency() {
    let mat = character_smear_pbr_mat(StandardMaterial::default());
    assert!(
        matches!(mat.base.alpha_mode, AlphaMode::Mask(_)),
        "Character smear must use AlphaMode::Mask (zero alpha blending!), got {:?}",
        mat.base.alpha_mode
    );
    assert!(mat.base.double_sided);
    assert!(mat.base.cull_mode.is_none());
}

#[test]
fn idle_character_gates_primary_smear_and_3d_doubling_to_zero() {
    let mut world = ParkourWorld::new_runway_at(Vector3::new(0.0, 0.94, 0.0));
    let detector = TrickDetector::new(1.0);
    let mut telem = world.compute_telemetry();
    for _ in 0..20 {
        telem = world.step(1.0 / 60.0, LimbInput::default());
    }

    let map = canonical_skin_map();
    let (primary, double, double_active) =
        compute_character_smear_uniforms(&map, &world, &detector, &telem)
            .expect("smear history should be populated");

    assert_eq!(
        primary.smear_params.x, 0.0,
        "Idle character must gate primary smear strength to 0.0"
    );
    assert_eq!(
        double.smear_params.x, 0.0,
        "Idle character must gate 3D doubling strength to 0.0"
    );
    assert!(!double_active, "Idle character must hide CharacterSmearDouble");
    assert!(
        double.smear_params.w < 0.0,
        "Double material must signal Double-Echo mode via negative smear_params.w"
    );
}

#[test]
fn slow_motion_corkscrew_spin_matches_normal_speed_smear_and_doubling() {
    let seq = DemoSequence::Corkscrew;
    let map = canonical_skin_map();
    let launch_t = 0.85_f32; // just after corkscrew toe-off, entering airborne spin
    let target_t = 1.15_f32; // 0.30s later (~37 keyframes > 24-slot ring capacity)

    let run_branch = |slow_step_dt: f32| {
        let mut world = ParkourWorld::new_runway_at(Vector3::new(0.0, 0.94, 0.0));
        let mut detector = TrickDetector::new(1.0);
        let mut telem = world.compute_telemetry();
        let mut t = 0.0_f32;
        // Identical runway & takeoff at 60 FPS up to airborne launch
        while t + 1e-5 < launch_t {
            let dt = (1.0 / 60.0_f32).min(launch_t - t);
            let input = seq.sample_input(t);
            telem = world.step(dt, input);
            detector.update(1.0 / 60.0, dt, &telem, &input);
            t += dt;
        }
        // Now compare 1.0x (1/60s) vs 0.15x slow-mo (0.0025s) across the mid-air spin
        while t + 1e-5 < target_t {
            let dt = slow_step_dt.min(target_t - t);
            let input = seq.sample_input(t);
            telem = world.step(dt, input);
            detector.update(1.0 / 60.0, dt, &telem, &input);
            t += dt;
        }
        (world, detector, telem)
    };

    let (fast_w, fast_d, fast_t) = run_branch(1.0 / 60.0); // 1.0x at 60 FPS
    let (slow_w, slow_d, slow_t) = run_branch(0.0025); // 0.15x deep slow-mo at 60 FPS

    assert!(
        slow_w.visual.smear_history.len >= 20,
        "0.15x slow-mo must keep committing dense keyframes, got len={}",
        slow_w.visual.smear_history.len
    );
    assert!(
        slow_w.visual.smear_history.samples[0].sim_time > launch_t,
        "Entire smear ring buffer should be refilled purely during 0.15x slow-mo (oldest sim_time={:.3}s <= {launch_t:.3}s)",
        slow_w.visual.smear_history.samples[0].sim_time
    );

    let (f_pri, f_dbl, f_dbl_on) =
        compute_character_smear_uniforms(&map, &fast_w, &fast_d, &fast_t).unwrap();
    let (s_pri, s_dbl, s_dbl_on) =
        compute_character_smear_uniforms(&map, &slow_w, &slow_d, &slow_t).unwrap();

    assert!(
        s_pri.smear_params.x > 0.5,
        "Slow-mo mid-air corkscrew must keep full smear strength, got {}",
        s_pri.smear_params.x
    );
    assert!(
        f_dbl_on && s_dbl_on,
        "Both 1.0x ({f_dbl_on}) and 0.15x ({s_dbl_on}) mid-air spins must keep 3D doubling active"
    );

    // Probe each world at its actual world-space right foot position (zero lever-arm error!)
    let foot_idx = RigBone::RightFoot as usize;
    let f_probe = Vec3::from_array(fast_t.right_foot_pos);
    let s_probe = Vec3::from_array(slow_t.right_foot_pos);

    let f_past = (f_pri.delta_old[foot_idx].transform_point3(f_probe) - f_probe).length();
    let s_past = (s_pri.delta_old[foot_idx].transform_point3(s_probe) - s_probe).length();
    let f_fut = (f_pri.delta_fut[foot_idx].transform_point3(f_probe) - f_probe).length();
    let s_fut = (s_pri.delta_fut[foot_idx].transform_point3(s_probe) - s_probe).length();
    let f_echo = (f_dbl.delta_old[foot_idx].transform_point3(f_probe) - f_probe).length();
    let s_echo = (s_dbl.delta_old[foot_idx].transform_point3(s_probe) - s_probe).length();

    assert!(
        s_past > 0.30 && (s_past - f_past).abs() <= f_past * 0.20,
        "Past wake mismatch: 0.15x={s_past:.3}m vs 1.0x={f_past:.3}m"
    );
    assert!(
        s_fut > 0.05 && s_fut < s_past * 0.65,
        "Future lead ({s_fut:.3}m) must be active yet clearly shorter than past wake ({s_past:.3}m)"
    );
    assert!(
        (s_fut - f_fut).abs() <= f_fut.max(0.10) * 0.25,
        "Future lead mismatch: 0.15x={s_fut:.3}m vs 1.0x={f_fut:.3}m"
    );
    assert!(
        s_echo > 0.25 && (s_echo - f_echo).abs() <= f_echo * 0.20,
        "3D doubling offset mismatch: 0.15x={s_echo:.3}m vs 1.0x={f_echo:.3}m"
    );
}

#[test]
fn planted_limbs_and_knockdown_suppress_smear_and_doubling() {
    let mut world = ParkourWorld::new_runway_at(Vector3::new(0.0, 0.94, 0.0));
    let detector = TrickDetector::new(1.0);
    let run_input = LimbInput {
        move_dir: [0.0, 1.0],
        ..Default::default()
    };
    let mut telem = world.compute_telemetry();
    for _ in 0..30 {
        telem = world.step(1.0 / 60.0, run_input);
    }

    let map = canonical_skin_map();

    // 1. Force left hand planted & right foot swinging on latest snapshot
    let last_idx = world.visual.smear_history.len - 1;
    world.visual.smear_history.samples[last_idx].planted = [true, false, false, false];
    let (pri, dbl, _) = compute_character_smear_uniforms(&map, &world, &detector, &telem).unwrap();

    assert_eq!(joint_weight(&pri.joint_weights, RigBone::LeftForearm as usize), 0.0);
    assert_eq!(joint_weight(&pri.joint_weights, RigBone::LeftHand as usize), 0.0);
    assert_eq!(joint_weight(&dbl.joint_weights, RigBone::LeftForearm as usize), 0.0);
    assert_eq!(joint_weight(&dbl.joint_weights, RigBone::LeftHand as usize), 0.0);
    // Grounded running keeps torso/jacket, upper sleeves, and upper cargo pants 100% solid
    // so normal running strides never paint alternating smear colors across the character's clothes
    for &solid_bone in &[
        RigBone::Pelvis,
        RigBone::Spine,
        RigBone::Chest,
        RigBone::LeftUpperArm,
        RigBone::RightUpperArm,
        RigBone::LeftThigh,
        RigBone::RightThigh,
    ] {
        assert_eq!(
            joint_weight(&pri.joint_weights, solid_bone as usize),
            0.0,
            "Grounded running must keep {:?} primary smear at 0.0",
            solid_bone
        );
        assert_eq!(
            joint_weight(&dbl.joint_weights, solid_bone as usize),
            0.0,
            "Grounded running must keep {:?} 3D doubling at 0.0",
            solid_bone
        );
    }
    // Unplanted swinging extremity stays active
    assert!(joint_weight(&pri.joint_weights, RigBone::RightShin as usize) > 0.8);
    assert!(joint_weight(&dbl.joint_weights, RigBone::RightFoot as usize) > 0.8);

    // Airborne / mid-trick re-enables full-body jacket & thigh smears cleanly
    let mut air_telem = telem.clone();
    air_telem.feet_grounded = false;
    let (pri_air, _, _) =
        compute_character_smear_uniforms(&map, &world, &detector, &air_telem).unwrap();
    assert!(joint_weight(&pri_air.joint_weights, RigBone::Chest as usize) > 0.4);
    assert!(joint_weight(&pri_air.joint_weights, RigBone::RightThigh as usize) > 0.5);

    // 2. Knocked down suppresses both primary smear and 3D doubling
    world.visual.smear_history.samples[last_idx].is_down = true;
    let (pri_down, dbl_down, dbl_down_active) =
        compute_character_smear_uniforms(&map, &world, &detector, &telem).unwrap();
    assert_eq!(pri_down.smear_params.x, 0.0);
    assert_eq!(dbl_down.smear_params.x, 0.0);
    assert!(!dbl_down_active);
}

#[test]
fn teleport_or_reset_clears_smear_history_so_mesh_never_stretches() {
    let mut world = ParkourWorld::new_runway_at(Vector3::new(0.0, 0.94, 0.0));
    let run_input = LimbInput {
        move_dir: [0.0, 1.0],
        ..Default::default()
    };
    for _ in 0..25 {
        world.step(1.0 / 60.0, run_input);
    }
    assert!(world.visual.smear_history.len >= 10);

    // Simulate a large teleport (> 0.85m) by moving the recorded latest pelvis far away
    let last_idx = world.visual.smear_history.len - 1;
    world.visual.smear_history.samples[last_idx].parts[0].translation[0] += 5.0;
    world.step(1.0 / 60.0, LimbInput::default());

    assert_eq!(
        world.visual.smear_history.len, 1,
        "A >0.85m teleport must reset smear_history to 1 fresh sample so the mesh never stretches across the room"
    );

    // Also verify future ground-clamp never predicts below ground_y + 0.02
    let mut snap_a = BodyPoseSnapshot::default();
    snap_a.sim_time = 1.0;
    snap_a.parts[0].translation = [0.0, 0.50, 0.0];
    let mut snap_b = BodyPoseSnapshot::default();
    snap_b.sim_time = 1.016;
    snap_b.parts[0].translation = [0.0, 0.05, 0.0]; // plunging straight toward floor
    world.visual.smear_history.clear();
    world.visual.smear_history.push(snap_a);
    world.visual.smear_history.push(snap_b);

    let mut telem = world.compute_telemetry();
    telem.ground_y = 0.0;
    telem.feet_grounded = false;
    let map = canonical_skin_map();
    let (pri, _, _) =
        compute_character_smear_uniforms(&map, &world, &TrickDetector::new(1.0), &telem).unwrap();
    let pred_pelvis = pri.delta_fut[RigBone::Pelvis as usize].transform_point3(Vec3::new(0.0, 0.05, 0.0));
    assert!(
        pred_pelvis.y >= telem.ground_y + 0.019,
        "Predicted future smear must clamp above ground_y + 0.02, got y={:.4}",
        pred_pelvis.y
    );
}
