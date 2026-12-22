use std::path::PathBuf;

use bevy::{
    asset::AssetMetaCheck,
    pbr::MaterialPlugin,
    prelude::*,
    render::view::screenshot::{save_to_disk, Screenshot},
};
#[cfg(not(target_arch = "wasm32"))]
use bevy::core_pipeline::bloom::Bloom;

use game_tricking::{
    character::{
        setup_rigged_character_system, spawn_parkour_character, sync_character_visuals,
        update_motion_trails, CharacterSkeletonRig, MotionTrailOrb, TrailAssets,
    },
    demo_scripts::DemoSequence,
    environment::spawn_warehouse_environment,
    hud::{spawn_hud, update_hud, ActiveLimbsText, SlowMoBorder, StatusText, TelemetryText},
    physics::{LimbInput, ParkourWorld, PhysicsTelemetry},
    shaders::PainterlyMaterial,
    touch_controls::{
        merge_limb_inputs, spawn_touch_controls, update_touch_controls_system, QuickAction,
        TouchControlState,
    },
    tricks::TrickDetector,
};

#[derive(Resource)]
struct SimState {
    world: ParkourWorld,
    detector: TrickDetector,
    telemetry: PhysicsTelemetry,
    last_input: LimbInput,
    active_demo: Option<(DemoSequence, f32)>,
}

#[derive(Resource, Default)]
struct CaptureDemoConfig {
    output_dir: Option<PathBuf>,
    stage: usize,
    stage_frames: u32,
    sim_elapsed: f32,
    shot_taken: bool,
}

#[derive(Component)]
struct MainCamera;

fn main() {
    #[cfg(not(target_arch = "wasm32"))]
    let capture_dir = {
        let args: Vec<String> = std::env::args().collect();
        let dir = args
            .windows(2)
            .find(|w| w[0] == "--capture-demo")
            .map(|w| PathBuf::from(&w[1]));
        if let Some(ref d) = dir {
            let _ = std::fs::create_dir_all(d);
        }
        dir
    };
    #[cfg(target_arch = "wasm32")]
    let capture_dir: Option<PathBuf> = None;

    let world = ParkourWorld::new();
    let telemetry = world.compute_telemetry();

    App::new()
        .insert_resource(ClearColor(Color::srgb(0.76, 0.85, 0.88)))
        .insert_resource(SimState {
            world,
            detector: TrickDetector::new(80.0),
            telemetry,
            last_input: LimbInput::default(),
            active_demo: None,
        })
        .insert_resource(CaptureDemoConfig {
            output_dir: capture_dir,
            ..default()
        })
        .add_plugins((
            DefaultPlugins
                .set(AssetPlugin {
                    meta_check: AssetMetaCheck::Never,
                    ..default()
                })
                .set(WindowPlugin {
                    primary_window: Some(Window {
                        title: "Street Parkour — Physics Tricking Demo (Rust / Bevy + Rapier 3D)"
                            .into(),
                        resolution: (1280.0_f32, 720.0_f32).into(),
                        canvas: Some("#game-canvas".into()),
                        fit_canvas_to_parent: true,
                        prevent_default_event_handling: true,
                        ..default()
                    }),
                    ..default()
                }),
            MaterialPlugin::<PainterlyMaterial>::default(),
        ))
        .add_systems(
            Startup,
            (
                setup_camera,
                spawn_warehouse_environment,
                spawn_parkour_character,
                spawn_hud,
                spawn_touch_controls,
            ),
        )
        .add_systems(
            Update,
            (
                setup_rigged_character_system,
                update_touch_controls_system,
                simulation_and_input_system,
                sync_visuals_and_hud_system,
                camera_follow_system,
                capture_demo_driver_system,
            )
                .chain(),
        )
        .run();
}

fn setup_camera(mut commands: Commands) {
    let cam = commands
        .spawn((
            Camera3d::default(),
            Camera {
                hdr: !cfg!(target_arch = "wasm32"),
                ..default()
            },
            DistanceFog {
                color: Color::srgb(0.62, 0.70, 0.72),
                falloff: FogFalloff::Linear {
                    start: 18.0,
                    end: 65.0,
                },
                ..default()
            },
            Transform::from_xyz(3.2, 2.2, 4.8).looking_at(Vec3::new(0.0, 2.2, -10.0), Vec3::Y),
            MainCamera,
        ))
        .id();

    #[cfg(not(target_arch = "wasm32"))]
    commands.entity(cam).insert(Bloom {
        intensity: 0.14,
        ..default()
    });

    // Disable MSAA on WebGL2 for crisp, glitch-free rendering across mobile Safari & Android Chrome
    #[cfg(target_arch = "wasm32")]
    commands.entity(cam).insert(Msaa::Off);
}

fn read_keyboard_limb_input(keys: &ButtonInput<KeyCode>) -> LimbInput {
    let mut input = LimbInput::default();
    if keys.pressed(KeyCode::KeyW) {
        input.move_dir[1] += 1.0;
    }
    if keys.pressed(KeyCode::KeyS) {
        input.move_dir[1] -= 1.0;
    }
    if keys.pressed(KeyCode::KeyD) {
        input.move_dir[0] += 1.0;
    }
    if keys.pressed(KeyCode::KeyA) {
        input.move_dir[0] -= 1.0;
    }
    if keys.pressed(KeyCode::KeyQ) {
        input.head_turn -= 1.0;
    }
    if keys.pressed(KeyCode::KeyE) {
        input.head_turn += 1.0;
    }
    if keys.pressed(KeyCode::KeyI) {
        input.torso_pitch += 1.0;
    }
    if keys.pressed(KeyCode::KeyK) {
        input.torso_pitch -= 1.0;
    }
    if keys.pressed(KeyCode::KeyJ) {
        input.torso_roll -= 1.0;
    }
    if keys.pressed(KeyCode::KeyL) {
        input.torso_roll += 1.0;
    }
    if keys.pressed(KeyCode::KeyU) {
        input.arm_raise += 1.0;
    }
    if keys.pressed(KeyCode::KeyO) {
        input.arm_raise -= 1.0;
    }
    input.arm_tuck = keys.pressed(KeyCode::ShiftLeft) || keys.pressed(KeyCode::ShiftRight);
    input.kick_left = keys.pressed(KeyCode::Digit1);
    input.kick_right = keys.pressed(KeyCode::Digit2);
    input.push_off = keys.pressed(KeyCode::Space);
    input
}

fn simulation_and_input_system(
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    touch: Res<TouchControlState>,
    capture: Res<CaptureDemoConfig>,
    mut sim: ResMut<SimState>,
) {
    // Capture mode drives simulation deterministically in capture_demo_driver_system
    if capture.output_dir.is_some() {
        return;
    }

    let exp_down = keys.just_pressed(KeyCode::BracketLeft)
        || touch.pending_action == Some(QuickAction::ExpDown);
    let exp_up = keys.just_pressed(KeyCode::BracketRight)
        || touch.pending_action == Some(QuickAction::ExpUp);
    let do_reset =
        keys.just_pressed(KeyCode::KeyR) || touch.pending_action == Some(QuickAction::Reset);
    let do_cork = keys.just_pressed(KeyCode::F1)
        || touch.pending_action == Some(QuickAction::DemoCorkscrew);
    let do_cartfull = keys.just_pressed(KeyCode::F2)
        || touch.pending_action == Some(QuickAction::DemoCartFull);

    if exp_down {
        sim.detector.experience = (sim.detector.experience - 10.0).clamp(0.0, 100.0);
    }
    if exp_up {
        sim.detector.experience = (sim.detector.experience + 10.0).clamp(0.0, 100.0);
    }
    if do_reset {
        sim.world.reset();
        sim.detector.reset_active();
        sim.active_demo = None;
    }
    if do_cork {
        sim.world.reset();
        sim.detector.reset_active();
        sim.active_demo = Some((DemoSequence::Corkscrew, 0.0));
    }
    if do_cartfull {
        sim.world.reset();
        sim.detector.reset_active();
        sim.active_demo = Some((DemoSequence::CartFull, 0.0));
    }

    let real_dt = time.delta_secs().clamp(0.001, 0.05);
    let sim_dt = real_dt * sim.detector.time_scale;

    let input = if let Some((seq, ref mut t)) = sim.active_demo {
        let inp = seq.sample_input(*t);
        *t += sim_dt;
        if *t >= seq.duration() {
            sim.active_demo = None;
        }
        inp
    } else {
        merge_limb_inputs(read_keyboard_limb_input(&keys), touch.limb_input)
    };

    let telem = sim.world.step(sim_dt, input);
    sim.detector.update(real_dt, sim_dt, &telem, &input);
    sim.telemetry = telem;
    sim.last_input = input;
}

fn sync_visuals_and_hud_system(
    commands: Commands,
    time: Res<Time>,
    trail_assets: ResMut<TrailAssets>,
    rig: Res<CharacterSkeletonRig>,
    sim: Res<SimState>,
    transform_q: Query<&mut Transform, Without<MotionTrailOrb>>,
    orb_q: Query<(Entity, &mut MotionTrailOrb, &mut Transform)>,
    status_q: Query<&mut Text, (With<StatusText>, Without<TelemetryText>, Without<ActiveLimbsText>)>,
    telem_q: Query<&mut Text, (With<TelemetryText>, Without<StatusText>, Without<ActiveLimbsText>)>,
    limbs_q: Query<&mut Text, (With<ActiveLimbsText>, Without<StatusText>, Without<TelemetryText>)>,
    border_q: Query<(&mut Node, &mut BorderColor), With<SlowMoBorder>>,
) {
    sync_character_visuals(&sim.world, &rig, transform_q);
    update_motion_trails(
        commands,
        time,
        trail_assets,
        &sim.detector,
        &sim.telemetry,
        orb_q,
    );

    let mode_label = match sim.active_demo {
        Some((seq, _)) => seq.name(),
        None => "Interactive Limb Control",
    };
    update_hud(
        &sim.detector,
        &sim.telemetry,
        &sim.last_input,
        mode_label,
        status_q,
        telem_q,
        limbs_q,
        border_q,
    );
}

fn camera_follow_system(
    sim: Res<SimState>,
    capture: Res<CaptureDemoConfig>,
    mut cam_q: Query<&mut Transform, With<MainCamera>>,
) {
    if let Ok(mut cam) = cam_q.get_single_mut() {
        let p = Vec3::from_array(sim.telemetry.pelvis_pos);
        if capture.output_dir.is_some() {
            // Dramatic cinematic camera angles showcasing full-body front-3/4, close-up portrait, warehouse, and tricks
            let (offset, look_offset) = match capture.stage {
                0 => (Vec3::new(0.85, 0.08, -2.55), Vec3::new(0.0, -0.06, 0.0)), // Full-body front-3/4 silhouette
                1 => (Vec3::new(0.32, 0.56, -1.10), Vec3::new(0.0, 0.48, 0.0)),  // Head/face/hair & bomber close-up
                2 => (Vec3::new(2.2, 1.25, 4.3), Vec3::new(-0.3, 1.45, -10.0)),  // Warehouse cathedral establishing
                3 => (Vec3::new(2.3, 0.70, 2.1), Vec3::new(0.0, 0.10, -0.3)),    // Cart-Full hand-plant (hero centered)
                4 => (Vec3::new(2.8, 0.45, 2.7), Vec3::new(0.0, 0.0, -0.4)),     // Cart-Full twist apex (hero centered)
                _ => (Vec3::new(2.7, 0.40, 2.6), Vec3::new(0.0, 0.0, -0.4)),     // Corkscrew apex (hero centered)
            };
            cam.translation = p + offset;
            cam.look_at(p + look_offset, Vec3::Y);
        } else {
            let target_pos = p + Vec3::new(3.6, 1.65, 4.4);
            cam.translation = cam.translation.lerp(target_pos, 0.12);
            cam.look_at(p + Vec3::new(0.0, 0.2, -0.6), Vec3::Y);
        }
    }
}

/// Automated deterministic screenshot capture driver for `--capture-demo <dir>`.
/// Plays through the full-body showcase, close-up portrait, establishing shot,
/// Cart-Full (hand-plant + twist apex), and Corkscrew apex.
fn capture_demo_driver_system(
    mut commands: Commands,
    mut exit: EventWriter<AppExit>,
    rig: Res<CharacterSkeletonRig>,
    mut sim: ResMut<SimState>,
    mut cap: ResMut<CaptureDemoConfig>,
) {
    let Some(dir) = cap.output_dir.clone() else {
        return;
    };

    // Wait for the asynchronous glTF rigged character scene and materials to finish loading
    if !rig.ready || !rig.materials_upgraded {
        return;
    }

    cap.stage_frames += 1;

    // Stage definitions: (filename, optional demo sequence, target sim time to reach)
    let stages: [(&str, Option<DemoSequence>, f32); 6] = [
        ("00_character_front.png", None, 0.05),
        ("00b_character_closeup.png", None, 0.05),
        ("01_warehouse_establishing.png", None, 0.05),
        ("02_cartfull_handplant.png", Some(DemoSequence::CartFull), 0.78),
        ("03_cartfull_twist_apex.png", Some(DemoSequence::CartFull), 1.36),
        ("04_corkscrew_apex.png", Some(DemoSequence::Corkscrew), 1.06),
    ];

    if cap.stage >= stages.len() {
        if cap.stage_frames > 15 {
            exit.send(AppExit::Success);
        }
        return;
    }

    let (filename, seq_opt, target_t) = stages[cap.stage];

    // On first frame of a stage, reset world & run physics deterministically up to target_t
    if cap.stage_frames == 1 {
        sim.world.reset();
        sim.detector = TrickDetector::new(85.0);
        cap.sim_elapsed = 0.0;
        cap.shot_taken = false;
        sim.active_demo = seq_opt.map(|s| (s, 0.0));
    }

    // Advance physics smoothly a few steps per frame so motion trails populate naturally
    let fixed_real_dt = 1.0 / 60.0;
    if cap.sim_elapsed < target_t {
        let sub_steps = if target_t - cap.sim_elapsed > 0.25 { 8 } else { 1 };
        for _ in 0..sub_steps {
            if cap.sim_elapsed >= target_t {
                break;
            }
            let input = seq_opt
                .map(|s| s.sample_input(cap.sim_elapsed))
                .unwrap_or_default();
            let sim_dt = 1.0 / 60.0;
            let telem = sim.world.step(sim_dt, input);
            sim.detector.update(fixed_real_dt, sim_dt, &telem, &input);
            sim.telemetry = telem;
            sim.last_input = input;
            cap.sim_elapsed += sim_dt;
            if let Some((s, _)) = sim.active_demo {
                sim.active_demo = Some((s, cap.sim_elapsed));
            }
        }
        return;
    }

    // Wait 6 rendered frames after reaching target_t so meshes, HUD, and lighting settle, then capture
    if !cap.shot_taken && cap.stage_frames >= 12 {
        let out_path = dir.join(filename);
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(out_path));
        cap.shot_taken = true;
        cap.stage_frames = 0;
        cap.stage += 1;
    }
}
