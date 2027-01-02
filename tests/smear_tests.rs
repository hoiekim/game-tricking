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
fn smear_and_doubling_weights_are_purely_velocity_derived_with_zero_body_part_constants() {
    let map = canonical_skin_map();

    // 1. Synthetic equal-velocity invariance test:
    // Move EVERY rigid body forward by the exact same translation (8.0 m/s over 64 ms = 0.512 m).
    // If there are zero hardcoded per-body-part constants, EVERY bone (Pelvis, Chest, Head,
    // Hands, Feet, Shins, Toes, Thighs, Arms) must receive the EXACT same primary & doubling weight!
    let mut world = ParkourWorld::new_runway_at(Vector3::new(0.0, 0.94, 0.0));
    let mut snap_a = BodyPoseSnapshot::default();
    snap_a.sim_time = 1.000;
    snap_a.planted = [false; 4];
    let mut snap_b = BodyPoseSnapshot::default();
    snap_b.sim_time = 1.064;
    snap_b.planted = [false; 4];
    for p in &mut snap_b.parts {
        p.translation[2] = -0.512; // 8.0 m/s uniform velocity on every body part
    }
    world.visual.smear_history.clear();
    world.visual.smear_history.push(snap_a);
    world.visual.smear_history.push(snap_b);

    let detector = TrickDetector::new(1.0);
    let telem = world.compute_telemetry();
    let (pri_eq, dbl_eq, dbl_eq_on) =
        compute_character_smear_uniforms(&map, &world, &detector, &telem).unwrap();
    assert!(pri_eq.smear_params.x > 0.5, "8 m/s motion must enable primary smear");
    assert!(dbl_eq_on, "8 m/s motion must enable 3D doubling");

    let ref_w = joint_weight(&pri_eq.joint_weights, RigBone::Pelvis as usize);
    let ref_dw = joint_weight(&dbl_eq.joint_weights, RigBone::Pelvis as usize);
    assert!(ref_w > 0.75, "8 m/s should produce strong primary weight, got {ref_w}");
    assert!(ref_dw > 0.85, "8 m/s should produce strong doubling weight, got {ref_dw}");

    for &bone in RigBone::ALL.iter() {
        let w = joint_weight(&pri_eq.joint_weights, bone as usize);
        let dw = joint_weight(&dbl_eq.joint_weights, bone as usize);
        assert!(
            (w - ref_w).abs() < 1e-4,
            "Bone {:?} primary weight ({w}) differed from Pelvis ({ref_w}) at identical 8 m/s velocity!",
            bone
        );
        assert!(
            (dw - ref_dw).abs() < 1e-4,
            "Bone {:?} double weight ({dw}) differed from Pelvis ({ref_dw}) at identical 8 m/s velocity!",
            bone
        );
    }

    // 2. Real physics CartFull handplant: planted hands have low physical velocity (< 4.2 m/s) -> 0.0,
    // while whipping overhead RightShin/RightFoot have high physical velocity (> 9.5 m/s) -> > 0.85!
    let mut cart_world = ParkourWorld::new_runway_at(Vector3::new(0.0, 0.94, 0.0));
    let mut cart_det = TrickDetector::new(1.0);
    let mut cart_telem = cart_world.compute_telemetry();
    let mut t = 0.0_f32;
    while t + 1e-5 < 0.85 {
        let dt = (1.0 / 60.0_f32).min(0.85 - t);
        let input = DemoSequence::CartFull.sample_input(t);
        cart_telem = cart_world.step(dt, input);
        cart_det.update(1.0 / 60.0, dt, &cart_telem, &input);
        t += dt;
    }
    let (pri, dbl, _) =
        compute_character_smear_uniforms(&map, &cart_world, &cart_det, &cart_telem).unwrap();
    assert_eq!(
        joint_weight(&pri.joint_weights, RigBone::LeftHand as usize),
        0.0,
        "Planted LeftHand has low physical velocity and must stay 0.0 purely from velocity"
    );
    assert_eq!(
        joint_weight(&dbl.joint_weights, RigBone::LeftHand as usize),
        0.0,
        "Planted LeftHand must stay 0.0 in 3D doubling purely from velocity"
    );
    assert!(
        joint_weight(&pri.joint_weights, RigBone::RightShin as usize) > 0.85,
        "Fast-whipping overhead RightShin must reach high primary weight from velocity"
    );
    assert!(
        joint_weight(&dbl.joint_weights, RigBone::RightFoot as usize) > 0.85,
        "Fast-whipping overhead RightFoot must reach high 3D doubling weight from velocity"
    );

    // 3. Knocked down suppresses both primary smear and 3D doubling
    let last_idx = cart_world.visual.smear_history.len - 1;
    cart_world.visual.smear_history.samples[last_idx].is_down = true;
    let (pri_down, dbl_down, dbl_down_active) =
        compute_character_smear_uniforms(&map, &cart_world, &cart_det, &cart_telem).unwrap();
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

#[test]
fn env_temporal_smear_thresholds_framerate_invariance_slowmo_and_cut_flush() {
    use game_tricking::environment_smear::{
        EnvSmearInput, EnvSmearMode, EnvSmearTracker, ENV_SMEAR_MAX_TAU_SECS,
    };

    let mut tracker = EnvSmearTracker::default();

    let aspect_ratio = 16.0 / 9.0;
    let proj = Mat4::perspective_infinite_reverse_rh(64.0_f32.to_radians(), aspect_ratio, 0.1);
    let make_vp = |p: Vec3, r: Quat| proj * Transform::from_translation(p).with_rotation(r).compute_matrix().inverse();

    // 1. Stationary / calm walk (< 2.2 m/s slow-scene threshold) stays strictly reset with 0 retention
    let mut pos = Vec3::new(0.0, 2.0, 4.0);
    for _ in 0..12 {
        pos.z -= 1.4 * (1.0 / 60.0);
        let s = tracker.step(EnvSmearInput {
            cam_pos: pos,
            cam_rot: Quat::IDENTITY,
            clip_from_world: make_vp(pos, Quat::IDENTITY),
            aspect_ratio,
            real_dt: 1.0 / 60.0,
            sim_time_scale: 1.0,
            is_mid_trick: false,
            is_airborne: false,
            is_manual_orbit: false,
            force_reset: false,
            mode: EnvSmearMode::ChromaOkLab,
        });
        assert_eq!(
            s.params0.x, 0.0,
            "Slow-changing scene (< ENV_SMEAR_SPEED_MIN) must keep history retention strictly 0.0"
        );
        assert_eq!(
            s.params0.y, 0.0,
            "Slow-changing scene must keep display mix strictly 0.0"
        );
        assert!(
            s.params1.z > 0.5,
            "Slow-changing scene must keep reset_flag=1.0 so history stays fresh"
        );
        assert_eq!(s.prev_clip_from_curr_clip, Mat4::IDENTITY);
    }

    // 2. Fast sprint (~6.5 m/s) activates strong O(N) temporal retention & parallax-accurate reprojection
    let mut sprint_s = Default::default();
    for _ in 0..25 {
        pos.z -= 6.5 * (1.0 / 60.0);
        sprint_s = tracker.step(EnvSmearInput {
            cam_pos: pos,
            cam_rot: Quat::IDENTITY,
            clip_from_world: make_vp(pos, Quat::IDENTITY),
            aspect_ratio,
            real_dt: 1.0 / 60.0,
            sim_time_scale: 1.0,
            is_mid_trick: false,
            is_airborne: false,
            is_manual_orbit: false,
            force_reset: false,
            mode: EnvSmearMode::ChromaOkLab,
        });
    }
    assert!(
        sprint_s.params0.x > 0.65 && sprint_s.params0.y > 0.42 && sprint_s.params1.z == 0.0,
        "Full sprint must drive strong O(N) temporal smear, got params0={:?}, params1={:?}",
        sprint_s.params0,
        sprint_s.params1
    );
    // Verify true 3D depth parallax: a close off-center point (z=2.5m, d=0.1/2.5=0.04) must move
    // MUCH faster in screen NDC than a far point at the same NDC (z=25m, d=0.1/25=0.004)!
    let near_curr = Vec4::new(0.5, 0.0, 0.1 / 2.5, 1.0);
    let near_prev = sprint_s.prev_clip_from_curr_clip * near_curr;
    let near_vel = (0.5 - near_prev.x / near_prev.w).abs();
    let far_curr = Vec4::new(0.5, 0.0, 0.1 / 25.0, 1.0);
    let far_prev = sprint_s.prev_clip_from_curr_clip * far_curr;
    let far_vel = (0.5 - far_prev.x / far_prev.w).abs();
    assert!(
        near_vel > far_vel * 5.0 && near_vel > 0.01,
        "Reprojection must produce true 3D parallax (near_vel={near_vel:.5} >> far_vel={far_vel:.5})"
    );

    // 3. Continuous-time framerate independence: 60 fps vs 24 fps retention matches exp(-dt / tau)
    let mut t24 = EnvSmearTracker::default();
    let mut p24 = Vec3::new(0.0, 2.0, 4.0);
    let mut s24 = Default::default();
    for _ in 0..16 {
        p24.z -= 6.5 * (1.0 / 24.0);
        s24 = t24.step(EnvSmearInput {
            cam_pos: p24,
            cam_rot: Quat::IDENTITY,
            clip_from_world: make_vp(p24, Quat::IDENTITY),
            aspect_ratio,
            real_dt: 1.0 / 24.0,
            sim_time_scale: 1.0,
            is_mid_trick: false,
            is_airborne: false,
            is_manual_orbit: false,
            force_reset: false,
            mode: EnvSmearMode::ChromaOkLab,
        });
    }
    let expected_60 = (-(1.0 / 60.0) / ENV_SMEAR_MAX_TAU_SECS).exp();
    let expected_24 = (-(1.0 / 24.0) / ENV_SMEAR_MAX_TAU_SECS).exp();
    assert!(
        (sprint_s.params0.x - expected_60).abs() < 0.05 && (s24.params0.x - expected_24).abs() < 0.05,
        "Continuous-time decay must stay framerate-independent: 60fps={:.3} (exp {:.3}), 24fps={:.3} (exp {:.3})",
        sprint_s.params0.x,
        expected_60,
        s24.params0.x,
        expected_24
    );
    assert_eq!(s24.params0.w, EnvSmearMode::ChromaOkLab.as_f32());

    // 4. Slow-motion mid-trick invariance: 0.25x slow-mo tracking preserves strong coherent smear
    let mut slow_tracker = EnvSmearTracker::default();
    let mut slow_pos = Vec3::new(0.0, 2.0, 4.0);
    let mut slow_s = Default::default();
    for _ in 0..25 {
        slow_pos.z -= 6.0 * 0.25 * (1.0 / 60.0);
        slow_s = slow_tracker.step(EnvSmearInput {
            cam_pos: slow_pos,
            cam_rot: Quat::IDENTITY,
            clip_from_world: make_vp(slow_pos, Quat::IDENTITY),
            aspect_ratio,
            real_dt: 1.0 / 60.0,
            sim_time_scale: 0.25,
            is_mid_trick: true,
            is_airborne: true,
            is_manual_orbit: false,
            force_reset: false,
            mode: EnvSmearMode::OkLabEma,
        });
    }
    assert!(
        slow_s.params0.x > 0.78 && slow_s.params0.y > 0.42 && slow_s.params1.z == 0.0,
        "0.25x slow-mo mid-trick tracking must preserve cohesive temporal smear, got {:?} {:?}",
        slow_s.params0,
        slow_s.params1
    );

    // 5. Camera cut / teleport (> 1.8m jump) flushes history immediately
    let cut_pos = pos + Vec3::new(12.0, 0.0, 0.0);
    let cut_s = tracker.step(EnvSmearInput {
        cam_pos: cut_pos,
        cam_rot: Quat::IDENTITY,
        clip_from_world: make_vp(cut_pos, Quat::IDENTITY),
        aspect_ratio,
        real_dt: 1.0 / 60.0,
        sim_time_scale: 1.0,
        is_mid_trick: false,
        is_airborne: false,
        is_manual_orbit: false,
        force_reset: false,
        mode: EnvSmearMode::LinearEma,
    });
    assert_eq!(cut_s.params0.x, 0.0, "Camera cut must zero retention");
    assert!(cut_s.params1.z > 0.5, "Camera cut must set reset_flag=1.0 to flush history");

    // 6. Gentle camera drift (< 0.30 rad/s) stays zeroed, while fast whip-pan (~2.2 rad/s) triggers smear
    let mut rot_tracker = EnvSmearTracker::default();
    let mut yaw = 0.0_f32;
    let mut gentle_s = Default::default();
    for _ in 0..15 {
        yaw += 0.22 * (1.0 / 60.0);
        let rot = Quat::from_rotation_y(yaw);
        gentle_s = rot_tracker.step(EnvSmearInput {
            cam_pos: Vec3::new(0.0, 2.0, 4.0),
            cam_rot: rot,
            clip_from_world: make_vp(Vec3::new(0.0, 2.0, 4.0), rot),
            aspect_ratio,
            real_dt: 1.0 / 60.0,
            sim_time_scale: 1.0,
            is_mid_trick: false,
            is_airborne: false,
            is_manual_orbit: false,
            force_reset: false,
            mode: EnvSmearMode::ChromaOkLab,
        });
    }
    assert_eq!(
        gentle_s.params0.x, 0.0,
        "Gentle rotation (< 0.30 rad/s) must stay below slow-scene threshold"
    );

    let mut whip_s = Default::default();
    for _ in 0..20 {
        yaw += 2.2 * (1.0 / 60.0);
        let rot = Quat::from_rotation_y(yaw);
        whip_s = rot_tracker.step(EnvSmearInput {
            cam_pos: Vec3::new(0.0, 2.0, 4.0),
            cam_rot: rot,
            clip_from_world: make_vp(Vec3::new(0.0, 2.0, 4.0), rot),
            aspect_ratio,
            real_dt: 1.0 / 60.0,
            sim_time_scale: 1.0,
            is_mid_trick: false,
            is_airborne: false,
            is_manual_orbit: true,
            force_reset: false,
            mode: EnvSmearMode::ChromaOkLab,
        });
    }
    assert!(
        whip_s.params0.x > 0.58 && whip_s.params0.y > 0.35 && whip_s.params1.z == 0.0,
        "Fast whip-pan must activate rotational temporal smear, got {:?} {:?}",
        whip_s.params0,
        whip_s.params1
    );
    // Even infinite sky (depth_z = 0.0) reprojects cleanly under camera rotation with finite velocity!
    let sky_prev = whip_s.prev_clip_from_curr_clip * Vec4::new(0.0, 0.0, 0.0, 1.0);
    assert!(
        sky_prev.w > 0.5 && (sky_prev.x / sky_prev.w).abs() > 0.02,
        "Whip-pan reprojection must rotate infinite sky cleanly, got {:?}",
        sky_prev
    );
}



