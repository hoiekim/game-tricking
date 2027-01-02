use std::path::PathBuf;

use bevy::{
    asset::AssetMetaCheck,
    core_pipeline::{core_3d::Camera3dDepthLoadOp, tonemapping::Tonemapping},
    input::mouse::MouseMotion,
    pbr::{DirectionalLightShadowMap, MaterialPlugin},
    prelude::*,
    render::{
        camera::{CameraOutputMode, CameraProjection, ClearColorConfig},
        render_resource::TextureUsages,
        view::{
            screenshot::{save_to_disk, Screenshot},
            RenderLayers,
        },
    },
};
#[cfg(not(target_arch = "wasm32"))]
use bevy::core_pipeline::bloom::Bloom;

use game_tricking::{
    character::{
        setup_rigged_character_system, spawn_parkour_character, sync_character_visuals,
        update_motion_trails, CharacterSkeletonRig, ContactShadow, MotionTrailOrb, TrailAssets,
        VfxParticle,
    },
    camera_room::{look_lead, CameraRoom, CAMERA_PRESETS},
    chase_camera::{ChaseCamera, Motion, PAN_PER_NECK},
    demo_scripts::{DemoSequence, INVERSION_CASES, PushScript, RoomCase, PUSH_CASES, ROOM_CASES},
    environment::{animate_dust_motes_system, spawn_warehouse_environment},
    environment_smear::{
        EnvSmearInput, EnvSmearTracker, EnvTemporalSmearPlugin, EnvTemporalSmearSettings,
        CHARACTER_RENDER_LAYER, ENV_RENDER_LAYER,
    },
    falling::FallPhase,
    far_shadow::bake_static_far_shadow_system,
    hud::{
        spawn_hud, update_config_modal_input_system, update_hud, ConfigAction, HudQueries, HudState,
    },
    inversion_camera::{trunk_up, InversionCamera},
    keyboard_controls::KeyboardMoveState,
    obstacle_cases::{self, ObstacleCase},
    physics::{LimbInput, ParkourWorld, PhysicsTelemetry},
    shaders::{CharacterSmearMaterial, PainterlyMaterial},
    touch_controls::{
        camera_relative_move_dir, merge_limb_inputs, spawn_touch_controls,
        update_get_up_button_system, update_responsive_ui_scale_system,
        update_touch_controls_system, TouchControlState,
    },
    tricks::TrickDetector,
};

#[cfg(target_arch = "wasm32")]
mod web_audio {
    use wasm_bindgen::prelude::*;

    #[wasm_bindgen]
    extern "C" {
        #[wasm_bindgen(js_namespace = ["window", "__parkourAudio"], js_name = footstep)]
        pub fn footstep(intensity: f32);
        #[wasm_bindgen(js_namespace = ["window", "__parkourAudio"], js_name = jump)]
        pub fn jump();
        #[wasm_bindgen(js_namespace = ["window", "__parkourAudio"], js_name = whoosh)]
        pub fn whoosh(intensity: f32);
        #[wasm_bindgen(js_namespace = ["window", "__parkourAudio"], js_name = slowmoEnter)]
        pub fn slowmo_enter();
        #[wasm_bindgen(js_namespace = ["window", "__parkourAudio"], js_name = land)]
        pub fn land(speed: f32);
        #[wasm_bindgen(js_namespace = ["window", "__parkourAudio"], js_name = wallkick)]
        pub fn wallkick();
        #[wasm_bindgen(js_namespace = ["window", "__parkourAudio"], js_name = trickComplete)]
        pub fn trick_complete(combo: u32, grade_idx: u32);
        #[wasm_bindgen(js_namespace = ["window", "__parkourAudio"], js_name = setMuted)]
        pub fn set_muted(muted: bool);
    }
}

#[derive(Resource)]
struct SimState {
    world: ParkourWorld,
    detector: TrickDetector,
    telemetry: PhysicsTelemetry,
    last_input: LimbInput,
    active_demo: Option<(DemoSequence, f32)>,
    prev_gait_half: i32,
    whoosh_cooldown: f32,
    prev_feet_grounded: bool,
    trick_library: game_tricking::trick_program::TrickLibrary,
}

/// Dynamic head-centered third-person camera state: orbit angles, head-turn pan, inversion toggle, dynamic FOV & landing cushion.
#[derive(Resource)]
struct CameraRigState {
    preset: usize,
    orbit_yaw: f32,
    orbit_pitch: f32,
    smoothed_neck_yaw: f32,
    follow_inversion: bool,
    /// Roll of the camera while it follows the body upside down.
    inversion: InversionCamera,
    current_look: Vec3,
    current_fov_deg: f32,
    current_roll: f32,
    impact_dip: f32,
    chase: ChaseCamera,
    /// `--fixed-camera`: the camera only moves by hand, as it used to (for before/after videos).
    fixed: bool,
    /// Keeps the camera out of walls and obstacles.
    room: CameraRoom,
    /// `--through-walls`: it goes through them, as it used to (for before/after videos).
    through_walls: bool,
}

impl Default for CameraRigState {
    fn default() -> Self {
        Self {
            preset: 0,
            orbit_yaw: 0.16,
            orbit_pitch: 0.06,
            smoothed_neck_yaw: 0.0,
            follow_inversion: false,
            inversion: InversionCamera::default(),
            current_look: Vec3::new(0.0, 1.50, -0.4),
            current_fov_deg: 64.0,
            current_roll: 0.0,
            impact_dip: 0.0,
            chase: ChaseCamera::default(),
            fixed: false,
            room: CameraRoom::default(),
            through_walls: false,
        }
    }
}

#[allow(dead_code)]
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
enum CaptureMode {
    #[default]
    Demo,
    Scenarios,
    Filmstrips,
    MotionAudit,
    PhysicsAudit,
    DemoVideo,
    /// Side-view 24 fps frames of straight-line jog, run and sprint (issue #1).
    RunVideo,
    /// 24 fps frames of falls from several heights and orientations, each ending in get up.
    FallVideo,
    /// The player's own camera at 30 fps while scripted keys steer (`STEER_CLIPS`).
    SteerVideo,
    /// Six wide architectural vista stills across the 9-zone 10x warehouse complex.
    Vistas,
    /// 24 fps architectural tour fly-through video showcasing all 9 warehouse wings.
    TourVideo,
}

#[derive(Resource, Default)]
struct CaptureDemoConfig {
    output_dir: Option<PathBuf>,
    /// `--no-foot-lock`: render the run without visual foot planting (for before/after videos).
    no_foot_lock: bool,
    /// `--gait-review` (with `--capture-run-video`): jog clips from the side, the front and
    /// through 180 and 90 degree turns, for reviewing locomotion frame by frame.
    gait_review: bool,
    /// `--push-review [CASE,CASE...]` (with `--capture-run-video`): the scripted push-offs of
    /// `PUSH_CASES`, 48 frames per simulated second (so 24 fps playback is half speed).
    push_review: Option<Vec<usize>>,
    /// `--obstacle-review [CASE,CASE...]` (with `--capture-run-video`): the runs into obstacles of
    /// `obstacle_cases`, 30 pictures per simulated second and 120 around the contact. A picture's
    /// number is its simulation step.
    obstacle_review: Option<Vec<usize>>,
    /// `--inversion-review [CASE,CASE...]` (with `--capture-demo-video`): `INVERSION_CASES` from the
    /// player's own camera with inversion following on, 30 frames per second of play.
    inversion_review: Option<Vec<usize>>,
    /// `--obstacles [CASE,CASE...]` (with `--capture-steer-video`): `ROOM_CASES`, near walls and
    /// containers.
    obstacles: Option<Vec<usize>>,
    mode: CaptureMode,
    stage: usize,
    stage_frames: u32,
    /// Frames of the current `--inversion-review` clip so far.
    clip_frame: u32,
    sim_elapsed: f32,
    shot_taken: bool,
    filmstrip_log: Vec<String>,
}

#[derive(Component)]
struct MainCamera;

#[derive(Component)]
struct CharacterCamera;

fn main() {
    #[cfg(not(target_arch = "wasm32"))]
    let (capture_dir, capture_mode) = {
        let args: Vec<String> = std::env::args().collect();
        let demo_vid = args
            .windows(2)
            .find(|w| w[0] == "--capture-demo-video")
            .map(|w| PathBuf::from(&w[1]));
        let run_vid = args
            .windows(2)
            .find(|w| w[0] == "--capture-run-video")
            .map(|w| PathBuf::from(&w[1]));
        let fall_vid = args
            .windows(2)
            .find(|w| w[0] == "--capture-fall-video")
            .map(|w| PathBuf::from(&w[1]));
        let steer_vid = args
            .windows(2)
            .find(|w| w[0] == "--capture-steer-video")
            .map(|w| PathBuf::from(&w[1]));
        let phys_audit = args
            .windows(2)
            .find(|w| w[0] == "--capture-physics-audit")
            .map(|w| PathBuf::from(&w[1]));
        let audit = args
            .windows(2)
            .find(|w| w[0] == "--capture-motion-audit")
            .map(|w| PathBuf::from(&w[1]));
        let film = args
            .windows(2)
            .find(|w| w[0] == "--capture-filmstrips")
            .map(|w| PathBuf::from(&w[1]));
        let scen = args
            .windows(2)
            .find(|w| w[0] == "--capture-scenarios")
            .map(|w| PathBuf::from(&w[1]));
        let vistas = args
            .windows(2)
            .find(|w| w[0] == "--capture-vistas")
            .map(|w| PathBuf::from(&w[1]));
        let tour_vid = args
            .windows(2)
            .find(|w| w[0] == "--capture-tour-video")
            .map(|w| PathBuf::from(&w[1]));
        let demo = args
            .windows(2)
            .find(|w| w[0] == "--capture-demo")
            .map(|w| PathBuf::from(&w[1]));
        let (dir, mode) = if let Some(d) = run_vid {
            (Some(d), CaptureMode::RunVideo)
        } else if let Some(d) = fall_vid {
            (Some(d), CaptureMode::FallVideo)
        } else if let Some(d) = steer_vid {
            (Some(d), CaptureMode::SteerVideo)
        } else if let Some(d) = tour_vid {
            (Some(d), CaptureMode::TourVideo)
        } else if let Some(d) = demo_vid {
            (Some(d), CaptureMode::DemoVideo)
        } else if let Some(d) = vistas {
            (Some(d), CaptureMode::Vistas)
        } else if let Some(d) = phys_audit {
            (Some(d), CaptureMode::PhysicsAudit)
        } else if let Some(d) = audit {
            (Some(d), CaptureMode::MotionAudit)
        } else if let Some(d) = film {
            (Some(d), CaptureMode::Filmstrips)
        } else if let Some(d) = scen {
            (Some(d), CaptureMode::Scenarios)
        } else {
            (demo, CaptureMode::Demo)
        };
        if let Some(ref d) = dir {
            let _ = std::fs::create_dir_all(d);
        }
        (dir, mode)
    };
    #[cfg(target_arch = "wasm32")]
    let (capture_dir, capture_mode): (Option<PathBuf>, CaptureMode) = (None, CaptureMode::Demo);

    let win_res = if matches!(
        capture_mode,
        CaptureMode::DemoVideo
            | CaptureMode::RunVideo
            | CaptureMode::FallVideo
            | CaptureMode::SteerVideo
            | CaptureMode::TourVideo
    ) {
        if std::env::args().any(|a| a == "--obstacle-review") {
            (560.0_f32, 420.0_f32)
        } else {
            (854.0_f32, 480.0_f32)
        }
    } else {
        (1280.0_f32, 720.0_f32)
    };

    let world = ParkourWorld::new();
    let telemetry = world.compute_telemetry();

    App::new()
        .insert_resource(ClearColor(Color::srgb(0.45, 0.76, 0.95)))
        .insert_resource(DirectionalLightShadowMap {
            #[cfg(target_arch = "wasm32")]
            size: 1024,
            #[cfg(not(target_arch = "wasm32"))]
            size: 2048,
        })
        .insert_resource(SimState {
            world,
            detector: TrickDetector::with_progression(55.0),
            telemetry,
            last_input: LimbInput::default(),
            active_demo: None,
            prev_gait_half: 0,
            whoosh_cooldown: 0.0,
            prev_feet_grounded: true,
            trick_library: game_tricking::trick_program::TrickLibrary::load(),
        })
        .insert_resource(CameraRigState {
            fixed: std::env::args().any(|a| a == "--fixed-camera"),
            through_walls: std::env::args().any(|a| a == "--through-walls" || a == "--fixed-camera"),
            ..default()
        })
        .insert_resource(CaptureDemoConfig {
            output_dir: capture_dir,
            mode: capture_mode,
            no_foot_lock: std::env::args().any(|a| a == "--no-foot-lock"),
            gait_review: std::env::args().any(|a| a == "--gait-review"),
            obstacles: named_cases("--obstacles", &ROOM_CASES.map(|c| c.name)),
            push_review: named_cases("--push-review", &PUSH_CASES.map(|c| c.0)),
            obstacle_review: named_cases(
                "--obstacle-review",
                &ObstacleCase::all().iter().map(|c| c.name()).collect::<Vec<_>>(),
            ),
            inversion_review: named_cases("--inversion-review", &INVERSION_CASES.map(|c| c.name))
                .filter(|_| capture_mode == CaptureMode::DemoVideo),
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
                        title: "STRIDE // Physics Street Parkour & Tricking".into(),
                        resolution: win_res.into(),
                        canvas: Some("#game-canvas".into()),
                        fit_canvas_to_parent: true,
                        prevent_default_event_handling: true,
                        ..default()
                    }),
                    ..default()
                }),
            MaterialPlugin::<PainterlyMaterial>::default(),
            MaterialPlugin::<CharacterSmearMaterial>::default(),
            EnvTemporalSmearPlugin,
            game_tricking::painterly_post::PainterlyPostPlugin,
        ))
        .init_resource::<KeyboardMoveState>()
        .init_resource::<EnvSmearTracker>()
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
                bake_static_far_shadow_system,
                update_responsive_ui_scale_system,
                setup_rigged_character_system,
                animate_dust_motes_system,
                update_config_modal_input_system,
                update_touch_controls_system,
                update_get_up_button_system,
                simulation_and_input_system,
                sync_visuals_and_hud_system,
                camera_follow_system,
                update_environment_smear_system,
                capture_demo_driver_system,
            )
                .chain(),
        )
        .run();
}

fn setup_camera(mut commands: Commands) {
    let initial_tf =
        Transform::from_xyz(3.2, 2.2, 4.8).looking_at(Vec3::new(0.0, 1.3, -1.0), Vec3::Y);
    let initial_proj = Projection::Perspective(PerspectiveProjection {
        fov: 64.0_f32.to_radians(),
        ..default()
    });
    let fog = DistanceFog {
        color: Color::srgb(0.68, 0.75, 0.84),
        falloff: FogFalloff::Linear {
            start: 46.0,
            end: 150.0,
        },
        ..default()
    };
    let use_hdr = !cfg!(target_arch = "wasm32");

    // Camera 0 (EnvCamera): renders ONLY warehouse environment (layer 0), applies the O(N)
    // screen-space temporal smear pass into the shared ViewTarget, and preserves depth for
    // Camera 1 without double-tonemapping or upscaling. On native/WebGPU, bind hardware depth
    // directly for exact per-pixel reprojection; on WebGL2 (`DEPTH_TEXTURE_SAMPLING_SUPPORTED`
    // is false in Bevy 0.15/Naga), keep standard RENDER_ATTACHMENT and reproject via the
    // perspective depth proxy in `env_temporal_smear.wgsl`.
    let env_depth_usages = if bevy::core_pipeline::core_3d::DEPTH_TEXTURE_SAMPLING_SUPPORTED {
        TextureUsages::RENDER_ATTACHMENT | TextureUsages::TEXTURE_BINDING
    } else {
        TextureUsages::RENDER_ATTACHMENT
    };
    commands.spawn((
        Camera3d {
            depth_texture_usages: env_depth_usages.into(),
            ..default()
        },
        initial_proj.clone(),
        Camera {
            order: 0,
            hdr: use_hdr,
            clear_color: ClearColorConfig::Default,
            output_mode: CameraOutputMode::Skip,
            ..default()
        },
        Tonemapping::None,
        Msaa::Off,
        RenderLayers::layer(ENV_RENDER_LAYER),
        EnvTemporalSmearSettings::default(),
        fog.clone(),
        initial_tf,
        MainCamera,
    ));

    // Camera 1 (CharacterCamera): shares the exact ViewTarget (ClearColorConfig::None) and
    // ViewDepthTexture (Camera3dDepthLoadOp::Load) so the character + 21-bone 3D wax-crayon
    // smear + 3D doubling draw cleanly ON TOP of the smeared environment with full 3D depth
    // occlusion, followed by Bloom, Tonemapping, PainterlyPost (Kuwahara), and crisp 2D HUD.
    #[allow(unused_variables)]
    let char_cam = commands
        .spawn((
            Camera3d {
                depth_load_op: Camera3dDepthLoadOp::Load,
                ..default()
            },
            initial_proj,
            Camera {
                order: 1,
                hdr: use_hdr,
                clear_color: ClearColorConfig::None,
                ..default()
            },
            Msaa::Off,
            RenderLayers::layer(CHARACTER_RENDER_LAYER),
            IsDefaultUiCamera,
            game_tricking::painterly_post::PainterlyPostSettings::default(),
            fog,
            initial_tf,
            CharacterCamera,
        ))
        .id();

    #[cfg(not(target_arch = "wasm32"))]
    commands.entity(char_cam).insert(Bloom {
        intensity: 0.07,
        ..default()
    });
}

fn read_keyboard_limb_input(
    keys: &ButtonInput<KeyCode>,
    kb_move: &mut KeyboardMoveState,
    real_dt: f32,
) -> LimbInput {
    let mut input = LimbInput::default();
    input.move_dir = kb_move.update(keys, real_dt);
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
    input.get_up = keys.pressed(KeyCode::KeyG);
    input
}

fn simulation_and_input_system(
    time: Res<Time>,
    keys: Res<ButtonInput<KeyCode>>,
    mut touch: ResMut<TouchControlState>,
    capture: Res<CaptureDemoConfig>,
    mut hud_state: ResMut<HudState>,
    mut cam_rig: ResMut<CameraRigState>,
    mut kb_move: ResMut<KeyboardMoveState>,
    mut sim: ResMut<SimState>,
    cam_q: Query<&Transform, With<MainCamera>>,
) {
    // Capture mode drives simulation deterministically in capture_demo_driver_system
    if capture.output_dir.is_some() {
        cam_rig.follow_inversion = capture.inversion_review.is_some();
        hud_state.follow_inversion = cam_rig.follow_inversion;
        return;
    }

    let config_action = hud_state.pending_config_action.take();

    if keys.just_pressed(KeyCode::KeyH) || config_action == Some(ConfigAction::ToggleHelp) {
        hud_state.show_trickbook = !hud_state.show_trickbook;
        if config_action == Some(ConfigAction::ToggleHelp) && hud_state.show_trickbook {
            hud_state.show_config_modal = false;
        }
    }
    if keys.just_pressed(KeyCode::F3) || config_action == Some(ConfigAction::ToggleTelemetry) {
        hud_state.show_debug_telemetry = !hud_state.show_debug_telemetry;
    }
    if keys.just_pressed(KeyCode::KeyC) || config_action == Some(ConfigAction::CycleCameraPreset) {
        cam_rig.preset = (cam_rig.preset + 1) % 3;
    }
    if keys.just_pressed(KeyCode::KeyV) || config_action == Some(ConfigAction::ToggleInversionCam) {
        cam_rig.follow_inversion = !cam_rig.follow_inversion;
    }
    if config_action == Some(ConfigAction::ToggleTouchPad) {
        touch.visible = !touch.visible;
    }
    if config_action == Some(ConfigAction::UiButtonsDown) {
        hud_state.ui_button_scale =
            ((hud_state.ui_button_scale - 0.15) * 100.0).round() / 100.0;
        hud_state.ui_button_scale = hud_state.ui_button_scale.clamp(0.70, 1.50);
    }
    if config_action == Some(ConfigAction::UiButtonsUp) {
        hud_state.ui_button_scale =
            ((hud_state.ui_button_scale + 0.15) * 100.0).round() / 100.0;
        hud_state.ui_button_scale = hud_state.ui_button_scale.clamp(0.70, 1.50);
    }
    if keys.just_pressed(KeyCode::KeyM) || config_action == Some(ConfigAction::ToggleSfx) {
        hud_state.sfx_muted = !hud_state.sfx_muted;
        #[cfg(target_arch = "wasm32")]
        web_audio::set_muted(hud_state.sfx_muted);
    }

    hud_state.follow_inversion = cam_rig.follow_inversion;
    hud_state.camera_preset = cam_rig.preset;
    hud_state.touch_pad_visible = touch.visible;

    let exp_down =
        keys.just_pressed(KeyCode::BracketLeft) || config_action == Some(ConfigAction::ExpDown);
    let exp_up =
        keys.just_pressed(KeyCode::BracketRight) || config_action == Some(ConfigAction::ExpUp);
    let do_reset = keys.just_pressed(KeyCode::KeyR) || config_action == Some(ConfigAction::Reset);
    let do_cork =
        keys.just_pressed(KeyCode::F1) || config_action == Some(ConfigAction::DemoCorkscrew);
    let do_cartfull =
        keys.just_pressed(KeyCode::F2) || config_action == Some(ConfigAction::DemoCartFull);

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
        kb_move.reset();
        if config_action == Some(ConfigAction::Reset) {
            hud_state.show_config_modal = false;
        }
    }
    if do_cork {
        sim.world.reset();
        sim.detector.reset_active();
        sim.active_demo = Some((DemoSequence::Corkscrew, 0.0));
        kb_move.reset();
        if config_action == Some(ConfigAction::DemoCorkscrew) {
            hud_state.show_config_modal = false;
        }
    }
    if do_cartfull {
        sim.world.reset();
        sim.detector.reset_active();
        sim.active_demo = Some((DemoSequence::CartFull, 0.0));
        kb_move.reset();
        if config_action == Some(ConfigAction::DemoCartFull) {
            hud_state.show_config_modal = false;
        }
    }

    let real_dt = time.delta_secs().clamp(0.001, 1.0 / 30.0);
    let sim_dt = real_dt * sim.detector.time_scale;

    let input = if let Some((seq, ref mut t)) = sim.active_demo {
        let inp = seq.sample_input(*t);
        *t += sim_dt;
        if *t >= seq.duration() {
            sim.active_demo = None;
        }
        inp
    } else {
        let mut raw = merge_limb_inputs(
            read_keyboard_limb_input(&keys, &mut kb_move, real_dt),
            touch.limb_input,
        );
        let cam_fwd = cam_q
            .get_single()
            .map(|tf| *tf.forward())
            .unwrap_or(Vec3::NEG_Z);
        raw.move_dir = steer_with_camera(&mut cam_rig, &sim, raw.move_dir, cam_fwd, sim_dt);
        raw.get_up |= touch.get_up;
        raw
    };

    if keys.just_pressed(KeyCode::F5) {
        sim.trick_library = game_tricking::trick_program::TrickLibrary::load();
        hud_state.custom_trick_banner = Some((
            format!("RELOADED {} CUSTOM TRICKS", sim.trick_library.tricks.len()),
            2.0,
        ));
    }

    if sim.active_demo.is_none() {
        const HOTKEYS: [(KeyCode, u8); 8] = [
            (KeyCode::Digit3, 3),
            (KeyCode::Digit4, 4),
            (KeyCode::Digit5, 5),
            (KeyCode::Digit6, 6),
            (KeyCode::Digit7, 7),
            (KeyCode::Digit8, 8),
            (KeyCode::Digit9, 9),
            (KeyCode::Digit0, 0),
        ];
        let sim_ref = &mut *sim;
        for (code, digit) in HOTKEYS {
            if keys.just_pressed(code) {
                if let Some(title) =
                    sim_ref
                        .trick_library
                        .try_trigger_key(digit, &mut sim_ref.world, &sim_ref.telemetry)
                {
                    hud_state.custom_trick_banner = Some((title.to_uppercase(), 2.2));
                    break;
                }
            }
        }
    }

    if let Some((_, rem)) = &mut hud_state.custom_trick_banner {
        *rem -= real_dt;
        if *rem <= 0.0 {
            hud_state.custom_trick_banner = None;
        }
    }

    let sim_ref = &mut *sim;
    sim_ref.world.experience = sim_ref.detector.experience;
    let telem = sim_ref.world.step(sim_dt, input);
    sim_ref.detector.update(real_dt, sim_dt, &telem, &input);
    sim_ref.trick_library.tick(sim_dt, &sim_ref.world, &telem);
    if let Some((title, landed)) = sim_ref.trick_library.just_completed.take() {
        let msg = if landed {
            format!("{} — LANDED!", title.to_uppercase())
        } else {
            format!("{} — BAILED", title.to_uppercase())
        };
        hud_state.custom_trick_banner = Some((msg, 2.4));
    }

    // Trigger camera impact cushion dip on hard landings
    if telem.just_landed_speed > 2.8 {
        let dip = ((telem.just_landed_speed - 2.5) * 0.055).clamp(0.05, 0.28);
        cam_rig.impact_dip = cam_rig.impact_dip.max(dip);
    }

    // Trigger Procedural Web Audio cues synced to physical gait, jumps, slow-mo & tricks!
    sim.whoosh_cooldown = (sim.whoosh_cooldown - real_dt).max(0.0);
    let gait_half = (telem.gait_phase / std::f32::consts::PI).floor() as i32;
    #[cfg(target_arch = "wasm32")]
    {
        if telem.feet_grounded && telem.speed_horiz > 1.2 && gait_half != sim.prev_gait_half {
            web_audio::footstep((telem.speed_horiz / 6.2).clamp(0.25, 1.0));
        }
        if sim.prev_feet_grounded && !telem.feet_grounded && telem.pelvis_vel[1] > 1.8 {
            web_audio::jump();
        }
        if telem.just_landed_speed > 2.2 {
            web_audio::land(telem.just_landed_speed);
        }
        if telem.just_wall_kicked {
            web_audio::wallkick();
        }
        if sim.detector.just_entered_slowmo {
            web_audio::slowmo_enter();
        }
        if !telem.feet_grounded && telem.angular_speed > 5.0 && sim.whoosh_cooldown <= 0.0 {
            web_audio::whoosh((telem.angular_speed / 12.0).clamp(0.3, 1.0));
            sim.whoosh_cooldown = 0.28;
        }
        if sim.detector.just_completed_trick {
            if let Some(last) = &sim.detector.last_completed {
                let g = match last.grade {
                    game_tricking::tricks::StyleGrade::S => 3,
                    game_tricking::tricks::StyleGrade::A => 2,
                    game_tricking::tricks::StyleGrade::B => 1,
                    game_tricking::tricks::StyleGrade::C => 0,
                };
                web_audio::trick_complete(last.combo_index, g);
            }
        }
    }
    sim.prev_gait_half = gait_half;
    sim.prev_feet_grounded = telem.feet_grounded;

    sim.telemetry = telem;
    sim.last_input = input;
}

/// What the camera and the steering need to know about the character right now.
fn chase_motion(sim: &SimState) -> Motion {
    Motion {
        facing_yaw: sim.telemetry.facing_yaw,
        speed: sim.telemetry.speed_horiz,
        grounded: sim.telemetry.feet_grounded,
        in_trick: sim.detector.is_mid_trick(),
        fallen: sim.telemetry.fall_phase != FallPhase::None,
    }
}

/// The player's `[right, forward]` control as `LimbInput::move_dir`, relative to the view.
fn steer_with_camera(rig: &mut CameraRigState, sim: &SimState, raw: [f32; 2], cam_fwd: Vec3, dt: f32) -> [f32; 2] {
    if rig.fixed {
        return camera_relative_move_dir(raw, cam_fwd);
    }
    let view_yaw = (-cam_fwd.x).atan2(-cam_fwd.z);
    let orbit_yaw = rig.orbit_yaw;
    rig.chase.steer(raw, view_yaw, orbit_yaw, chase_motion(sim), dt)
}

fn sync_visuals_and_hud_system(
    commands: Commands,
    time: Res<Time>,
    trail_assets: ResMut<TrailAssets>,
    smear_materials: ResMut<Assets<CharacterSmearMaterial>>,
    rig: Res<CharacterSkeletonRig>,
    sim: Res<SimState>,
    mut hud_state: ResMut<HudState>,
    mut touch: ResMut<TouchControlState>,
    transform_q: Query<
        &mut Transform,
        (Without<MotionTrailOrb>, Without<VfxParticle>, Without<ContactShadow>),
    >,
    orb_q: Query<
        (Entity, &mut MotionTrailOrb, &mut Transform),
        (Without<VfxParticle>, Without<ContactShadow>),
    >,
    particle_q: Query<
        (Entity, &mut VfxParticle, &mut Transform),
        (Without<MotionTrailOrb>, Without<ContactShadow>),
    >,
    shadow_q: Query<
        &mut Transform,
        (With<ContactShadow>, Without<MotionTrailOrb>, Without<VfxParticle>),
    >,
    hud_q: HudQueries,
) {
    let raw_ms = time.delta_secs() * 1000.0;
    if raw_ms > 0.0 {
        hud_state.smoothed_frame_ms = if hud_state.smoothed_frame_ms <= 0.0 {
            raw_ms
        } else {
            hud_state.smoothed_frame_ms * 0.88 + raw_ms * 0.12
        };
    }
    touch.can_get_up = sim.telemetry.can_get_up;
    touch.limbs_disabled = sim.telemetry.fall_phase != FallPhase::None;
    let _ = sync_character_visuals(&sim.world, &rig, transform_q);
    update_motion_trails(
        commands,
        time,
        trail_assets,
        &rig,
        smear_materials,
        &sim.world,
        &sim.detector,
        &sim.telemetry,
        orb_q,
        particle_q,
        shadow_q,
    );

    let mode_label = match sim.active_demo {
        Some((seq, _)) => seq.name(),
        None => "Interactive",
    };
    update_hud(
        &sim.detector,
        &sim.telemetry,
        &sim.last_input,
        &hud_state,
        mode_label,
        hud_q,
    );
}

fn camera_follow_system(
    time: Res<Time>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    mut mouse_motion: EventReader<MouseMotion>,
    touch: Res<TouchControlState>,
    hud_state: Res<HudState>,
    sim: Res<SimState>,
    capture: Res<CaptureDemoConfig>,
    mut rig: ResMut<CameraRigState>,
    mut cam_q: Query<(&mut Transform, &mut Projection), With<MainCamera>>,
) {
    let Ok((mut cam, mut proj)) = cam_q.get_single_mut() else {
        return;
    };
    let p = Vec3::from_array(sim.telemetry.pelvis_pos);

    let is_steer_video = capture.output_dir.is_some() && capture.mode == CaptureMode::SteerVideo;
    if capture.output_dir.is_some() && capture.mode != CaptureMode::DemoVideo && !is_steer_video {
        let (cam_pos, look_target) = match capture.mode {
            CaptureMode::RunVideo if capture.push_review.is_some() => {
                let look = Vec3::new(p.x, 0.55 + 0.5 * p.y, p.z);
                let name = capture
                    .push_review
                    .as_ref()
                    .and_then(|c| c.get(capture.stage / PUSH_REVIEW_FRAMES))
                    .map_or("", |&i| PUSH_CASES[i].0);
                // Sideways motion is seen from the front, everything else from the side.
                if name.starts_with("roll") || name.starts_with("turn") {
                    (Vec3::new(p.x + 0.4, look.y + 0.2, p.z - 3.9), look)
                } else {
                    (Vec3::new(p.x - 3.9, look.y + 0.2, p.z + 0.3), look)
                }
            }
            CaptureMode::RunVideo if capture.obstacle_review.is_some() => {
                let case = capture.obstacle_review.as_ref().and_then(|c| c.get(capture.stage)).copied();
                let (eye, look) = ObstacleCase::all()[case.unwrap_or(0)].camera(sim.telemetry.pelvis_pos);
                (Vec3::from_array(eye), Vec3::from_array(look))
            }
            CaptureMode::RunVideo if capture.gait_review => {
                match gait_review_clip(capture.stage).0 {
                    // Side view tracking the runner.
                    0 => (Vec3::new(p.x - 2.8, 1.0, p.z + 0.2), Vec3::new(p.x, 0.8, p.z)),
                    // Front view: camera ahead of the runner, looking back at them.
                    1 => (Vec3::new(p.x + 0.3, 1.1, p.z - 2.8), Vec3::new(p.x, 0.85, p.z)),
                    // Turns: a high 3/4 camera that follows the runner without turning with them.
                    2 | 3 => (Vec3::new(p.x + 2.3, 1.7, p.z + 2.0), Vec3::new(p.x, 0.7, p.z)),
                    // Small turns and wobble: from behind, where a torso bend shows.
                    4 | 5 => (Vec3::new(p.x + 0.4, 1.3, p.z + 3.0), Vec3::new(p.x, 0.9, p.z)),
                    // Full-speed turns: high and wide, so the curve of the path shows.
                    7..=9 => (Vec3::new(p.x - 1.6, 2.6, p.z + 3.6), Vec3::new(p.x, 0.7, p.z - 0.3)),
                    _ => (Vec3::new(p.x - 3.4, 1.0, p.z + 0.2), Vec3::new(p.x, 0.8, p.z)),
                }
            }
            CaptureMode::RunVideo => (
                // Fixed-height side view that tracks the runner, low enough to see the floor.
                Vec3::new(p.x - 3.6, 1.05, p.z + 0.2),
                Vec3::new(p.x, 0.7, p.z),
            ),
            // Coming down from a container: from the side, above its edge.
            CaptureMode::FallVideo if std::env::args().skip_while(|a| a != "--clip").nth(1).as_deref() == Some("14") => (
                Vec3::new(p.x - 1.0, 2.0, p.z + 4.2),
                Vec3::new(p.x, (p.y * 0.62 + 0.30).max(0.45), p.z),
            ),
            CaptureMode::FallVideo => (
                // Fixed-height 3/4 side view, wide enough for the drop and low enough for the floor.
                Vec3::new(p.x - 2.6 - (p.y - 1.3).max(0.0), 1.15, p.z - 1.3),
                Vec3::new(p.x, (p.y * 0.62 + 0.30).max(0.45), p.z),
            ),
            CaptureMode::PhysicsAudit | CaptureMode::DemoVideo | CaptureMode::SteerVideo => {
                let pass = capture.stage / 6;
                let cam_y = (p.y * 0.45 + 0.95).clamp(1.05, 2.35);
                let look_y = (p.y * 0.65 + 0.25).clamp(0.72, 1.95);
                match pass {
                    // Ground tuck & Mid-air Tuck+Head: Front-Left 3/4 so BOTH bent knees & turned face are unmistakably clear!
                    0 | 1 => (
                        Vec3::new(p.x - 1.95, cam_y, p.z - 2.25),
                        Vec3::new(p.x, look_y, p.z),
                    ),
                    // Mid-air Head Turn (L=0): Straight Front-3/4 so zero body yaw vs 62-deg neck turn is crystal clear!
                    2 => (
                        Vec3::new(p.x + 0.55, cam_y, p.z - 2.85),
                        Vec3::new(p.x, look_y, p.z),
                    ),
                    // Updated Corkscrew & Cart-Full
                    _ => (
                        Vec3::new(p.x + 2.85, cam_y + 0.25, p.z + 2.45),
                        Vec3::new(p.x, look_y + 0.10, p.z - 0.15),
                    ),
                }
            }
            CaptureMode::MotionAudit => {
                let pass = capture.stage / 10;
                let cam_y = (p.y * 0.35 + 1.15).clamp(1.15, 2.30);
                let look_y = (p.y * 0.55 + 0.45).clamp(0.88, 1.90);
                match pass {
                    0 | 1 => (
                        Vec3::new(p.x - 2.65, cam_y, p.z - 1.35),
                        Vec3::new(p.x, look_y, p.z - 0.15),
                    ),
                    2 => (
                        Vec3::new(p.x - 3.65, (p.y * 0.55 + 1.05).clamp(1.25, 2.45), p.z + 0.65),
                        Vec3::new(p.x, (p.y * 0.72 + 0.32).clamp(0.92, 2.05), p.z),
                    ),
                    3 => (
                        Vec3::new(p.x + 2.45, cam_y + 0.25, p.z + 2.45),
                        Vec3::new(p.x - 0.15, look_y, p.z),
                    ),
                    _ => (
                        Vec3::new(p.x + 2.95, cam_y + 0.15, p.z + 2.55),
                        Vec3::new(p.x, look_y, p.z - 0.20),
                    ),
                }
            }
            CaptureMode::Filmstrips => {
                let pass = capture.stage / 10;
                let is_side = pass % 2 == 1;
                let cam_y = (p.y * 0.35 + 1.25).clamp(1.25, 2.35);
                let look_y = (p.y * 0.55 + 0.55).clamp(0.95, 1.95);
                if is_side {
                    (
                        Vec3::new(p.x - 3.35, cam_y, p.z - 0.15),
                        Vec3::new(p.x, look_y, p.z - 0.15),
                    )
                } else {
                    (
                        Vec3::new(p.x + 2.95, cam_y + 0.15, p.z + 2.55),
                        Vec3::new(p.x, look_y, p.z - 0.20),
                    )
                }
            }
            CaptureMode::Scenarios => {
                let (offset, look_offset) = match capture.stage {
                    0 => (Vec3::new(2.7, 0.55, 1.4), Vec3::new(0.0, 0.15, -0.3)),
                    1 => (Vec3::new(2.5, 0.35, 1.8), Vec3::new(0.0, -0.05, 0.0)),
                    2 => (Vec3::new(2.8, 0.55, 2.6), Vec3::new(0.0, 0.0, 0.0)),
                    3 => (Vec3::new(2.6, 0.55, 2.2), Vec3::new(-0.3, 0.15, 0.0)),
                    4 => (Vec3::new(2.9, 0.45, 2.3), Vec3::new(0.0, -0.2, -0.4)),
                    _ => (Vec3::new(0.6, 0.75, 4.2), Vec3::new(-0.6, -0.2, 0.0)),
                };
                (p + offset, p + look_offset)
            }
            CaptureMode::Demo => {
                let (offset, look_offset) = match capture.stage {
                    0 => (Vec3::new(0.85, 0.08, -2.55), Vec3::new(0.0, -0.06, 0.0)),
                    1 => (Vec3::new(0.32, 0.56, -1.10), Vec3::new(0.0, 0.48, 0.0)),
                    2 => (Vec3::new(2.4, 1.45, 4.6), Vec3::new(-0.4, 1.35, -9.5)),
                    3 => (Vec3::new(2.4, 0.65, 2.1), Vec3::new(0.0, 0.05, -0.2)),
                    4 => (Vec3::new(2.8, 0.45, 2.6), Vec3::new(0.0, 0.0, -0.3)),
                    _ => (Vec3::new(2.7, 0.40, 2.6), Vec3::new(0.0, 0.0, -0.3)),
                };
                (p + offset, p + look_offset)
            }
            CaptureMode::Vistas => match capture.stage {
                0 => (Vec3::new(6.8, 4.8, -22.5), Vec3::new(-1.0, 4.0, -46.0)),
                1 => (Vec3::new(13.2, 4.8, -18.5), Vec3::new(28.5, 2.2, -4.5)),
                2 => (Vec3::new(-13.2, 4.4, 4.5), Vec3::new(-26.5, 1.8, -14.5)),
                3 => (Vec3::new(-15.5, 3.8, -23.5), Vec3::new(-27.5, 2.0, -44.5)),
                4 => (Vec3::new(15.2, 3.8, -24.0), Vec3::new(27.5, 1.2, -44.0)),
                _ => (Vec3::new(-11.8, 4.2, 10.2), Vec3::new(14.5, 2.2, 19.2)),
            },
            CaptureMode::TourVideo => {
                // 6 sweeping architectural camera glides (28 frames each = 168 frames @ 24fps = 7.0s)
                let seg = (capture.stage / 28).min(5);
                let u = ((capture.stage % 28) as f32 / 27.0).clamp(0.0, 1.0);
                let s = u * u * (3.0 - 2.0 * u);
                let (e0, e1, l0, l1) = match seg {
                    // 0: Central Main Hall glide toward North portals & soaring yellow bridge crane
                    0 => (
                        Vec3::new(3.2, 2.6, 5.2),
                        Vec3::new(4.8, 4.4, -18.5),
                        Vec3::new(-0.5, 2.4, -16.0),
                        Vec3::new(0.0, 5.2, -44.0),
                    ),
                    // 1: North High-Bay Crane Nave sweeping past Raised Tricking Stage & Bridge Crane
                    1 => (
                        Vec3::new(9.5, 5.4, -24.0),
                        Vec3::new(-8.5, 4.6, -42.0),
                        Vec3::new(-1.0, 3.8, -42.0),
                        Vec3::new(4.0, 4.2, -52.0),
                    ),
                    // 2: Northwest Foundry Brick Wall-Kick Alley & Stepped Concrete Terraces
                    2 => (
                        Vec3::new(-16.0, 4.0, -24.0),
                        Vec3::new(-25.0, 3.4, -39.0),
                        Vec3::new(-26.5, 2.0, -37.0),
                        Vec3::new(-32.0, 1.8, -50.0),
                    ),
                    // 3: West Shipping Container Canyon, Ramp & Timber Skybridge
                    3 => (
                        Vec3::new(-13.5, 4.4, 4.2),
                        Vec3::new(-23.0, 4.0, -18.0),
                        Vec3::new(-26.0, 1.8, -11.0),
                        Vec3::new(-29.0, 2.2, -4.0),
                    ),
                    // 4: East Two-Level Mezzanine Gallery, Walkable Ramps & Machine Shop
                    4 => (
                        Vec3::new(13.5, 4.6, -18.5),
                        Vec3::new(18.5, 4.8, 4.5),
                        Vec3::new(29.0, 2.5, -6.5),
                        Vec3::new(30.5, 2.8, -12.0),
                    ),
                    // 5: South Covered Loading Dock, Drive-Up Ramps & SE Boiler Silos
                    _ => (
                        Vec3::new(-11.8, 4.2, 10.2),
                        Vec3::new(16.0, 4.6, 11.4),
                        Vec3::new(6.0, 1.6, 20.0),
                        Vec3::new(31.5, 3.2, 18.0),
                    ),
                };
                (e0.lerp(e1, s), l0.lerp(l1, s))
            }
        };
        let mut cam_pos = cam_pos;
        cam_pos.x = cam_pos.x.clamp(-37.8, 37.8);
        cam_pos.z = cam_pos.z.clamp(-54.8, 24.8);
        cam.translation = cam_pos;
        cam.look_at(look_target, Vec3::Y);
        return;
    }

    // --- Interactive Head-Centered Dynamic Camera ---
    let is_review = capture.inversion_review.is_some();
    let is_demo_video =
        capture.output_dir.is_some() && capture.mode == CaptureMode::DemoVideo && !is_review;
    let dt = if is_review {
        1.0 / INVERSION_REVIEW_FPS
    } else if is_demo_video {
        1.0 / 24.0
    } else if is_steer_video {
        1.0 / STEER_FPS
    } else {
        time.delta_secs().clamp(0.001, 1.0 / 30.0)
    };

    // Mouse-drag orbit around the head (Right/Middle drag anywhere, or Left drag when touch pad is hidden)
    let allow_orbit = !hud_state.show_config_modal
        && (mouse_buttons.pressed(MouseButton::Right)
            || mouse_buttons.pressed(MouseButton::Middle)
            || (!touch.visible
                && !hud_state.pointer_over_ui
                && mouse_buttons.pressed(MouseButton::Left)));
    let mut delta = Vec2::ZERO;
    for ev in mouse_motion.read() {
        delta += ev.delta;
    }
    if allow_orbit && delta.length_squared() > 0.0 {
        let turned = -delta.x * 0.0055;
        rig.orbit_yaw += turned;
        rig.chase.moved_by_hand(turned);
        rig.orbit_pitch = (rig.orbit_pitch + delta.y * 0.0045).clamp(-0.18, 0.78);
    } else if allow_orbit {
        rig.chase.moved_by_hand(0.0);
    }

    // Decay subtle landing impact cushion dip
    rig.impact_dip *= (-dt * 8.5).exp();

    // Scripted demos/videos: chase the runner from a fixed angle off their back.
    if (is_demo_video || sim.active_demo.is_some())
        && !allow_orbit
        && sim.telemetry.speed_horiz > 1.8
        && sim.telemetry.feet_grounded
    {
        let desired_yaw = sim.telemetry.facing_yaw + 0.30;
        let mut dy = (desired_yaw - rig.orbit_yaw) % std::f32::consts::TAU;
        if dy > std::f32::consts::PI {
            dy -= std::f32::consts::TAU;
        } else if dy < -std::f32::consts::PI {
            dy += std::f32::consts::TAU;
        }
        rig.orbit_yaw += dy * (dt * 2.4).clamp(0.0, 0.25);
    }

    // Measure Head world pose + relative neck yaw so turning the head (Q/E) smoothly pans the camera!
    let head_pos = Vec3::from_array(sim.world.head_for_camera());
    let neck_yaw = sim.world.measure_joint_angles().neck[1];
    let neck_alpha = (1.0 - (-dt * 9.0).exp()).clamp(0.05, 0.45);
    rig.smoothed_neck_yaw += (neck_yaw - rig.smoothed_neck_yaw) * neck_alpha;

    // Swing round behind the character (in demos the chase above does it).
    let head_pan = if rig.fixed || is_demo_video || sim.active_demo.is_some() {
        rig.chase.release();
        rig.smoothed_neck_yaw * PAN_PER_NECK
    } else {
        let orbit_yaw = rig.orbit_yaw;
        rig.orbit_yaw = rig.chase.follow(orbit_yaw, chase_motion(&sim), dt);
        rig.chase.head_panned(neck_yaw, sim.last_input.head_turn.abs() > 0.05, dt)
    };

    // Head pivot (with floor clearance so handstands/rolls never push pivot below the concrete)
    let head_pivot = Vec3::new(head_pos.x, head_pos.y.max(0.42), head_pos.z);

    let (base_dist, pitch_bias, height_bias) = CAMERA_PRESETS[rig.preset % CAMERA_PRESETS.len()];

    // Slight dramatic pull-in during mid-trick slow-motion
    let slowmo_t = if sim.detector.is_mid_trick() {
        ((1.0 - sim.detector.time_scale) / 0.75).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let speed_norm = (sim.telemetry.speed_horiz / 6.2).clamp(0.0, 1.0);
    let dist = base_dist * (1.0 - 0.14 * slowmo_t + 0.08 * speed_norm);
    let pitch = (rig.orbit_pitch + pitch_bias - 0.04 * slowmo_t).clamp(-0.18, 0.78);
    // Turning the head smoothly orbits the camera around the head!
    let yaw = rig.orbit_yaw + head_pan;

    // Subtle athletic stride camera breath/sway when sprinting
    let stride_w = if sim.telemetry.feet_grounded {
        sim.world.run_blend * speed_norm
    } else {
        0.0
    };
    let stride_bob_y = (sim.telemetry.gait_phase * 2.0).sin() * 0.020 * stride_w;
    let stride_sway_x = sim.telemetry.gait_phase.sin() * 0.014 * stride_w;

    let orbit_offset = Vec3::new(
        dist * yaw.sin() * pitch.cos() + stride_sway_x,
        height_bias + dist * pitch.sin() - rig.impact_dip * 1.05 + stride_bob_y,
        dist * yaw.cos() * pitch.cos(),
    );

    // Look directly around the head with subtle velocity lead
    let vel = Vec3::from_array(sim.telemetry.pelvis_vel);
    let mut desired_look = head_pivot + Vec3::new(0.0, -0.08 - rig.impact_dip * 0.35, 0.0);

    let snap_demo_clip = if is_review {
        capture.clip_frame < 2
    } else {
        (is_demo_video && matches!(capture.stage, 0 | 1 | 70 | 71 | 144 | 145))
            || (is_steer_video && steer_clip(capture.stage, capture.obstacles.as_deref()).1 <= 1)
    };
    let follow_alpha = if snap_demo_clip { 1.0 } else { (1.0 - (-dt * 8.5).exp()).clamp(0.05, 0.40) };
    if rig.through_walls {
        let mut target_pos = head_pivot + orbit_offset;
        target_pos.x = target_pos.x.clamp(-37.8, 37.8);
        target_pos.y = target_pos.y.clamp(0.68, 15.0);
        target_pos.z = target_pos.z.clamp(-54.8, 24.8);
        cam.translation = cam.translation.lerp(target_pos, follow_alpha);
    } else {
        let pelvis = Vec3::from_array(sim.telemetry.pelvis_pos);
        let (at, ahead) =
            rig.room.place(&sim.world, head_pivot, pelvis, orbit_offset, cam.translation, follow_alpha, dt);
        cam.translation = at;
        desired_look += ahead;
    }
    desired_look += look_lead(vel, head_pivot, cam.translation);
    if snap_demo_clip {
        rig.current_look = desired_look;
        rig.current_roll = 0.0;
        rig.inversion.reset();
    } else {
        rig.current_look = rig
            .current_look
            .lerp(desired_look, (1.0 - (-dt * 12.5).exp()).clamp(0.06, 0.50));
    }

    // Inversion-following toggle: when enabled, the camera turns over with the body. It goes by the
    // trunk, which doesn't bob the way the head does.
    let view_dir = (rig.current_look - cam.translation).normalize_or(Vec3::NEG_Z);
    let following = rig.follow_inversion;
    let camera_up = rig.inversion.update(dt, trunk_up(&sim.world), view_dir, following);

    // Dynamic subtle Dutch-angle roll tilt when NOT in inversion-follow mode
    let target_roll = if rig.follow_inversion {
        0.0
    } else {
        // (To the side of the hand that carries the body.)
        let vault_roll = if sim.world.speed_vault_timer > 0.0 {
            if sim.world.vault.hand_used() == 0 { 0.105 } else { -0.105 }
        } else {
            0.0
        };
        let trick_roll = if sim.detector.is_mid_trick() {
            (sim.telemetry.roll_flip_rate * 0.018 + sim.telemetry.twist_rate * 0.014)
                .clamp(-0.14, 0.14)
        } else {
            0.0
        };
        let turn_roll = (-sim.world.turn_rate * 0.018).clamp(-0.08, 0.08);
        (vault_roll + trick_roll + turn_roll).clamp(-0.15, 0.15)
    };
    rig.current_roll += (target_roll - rig.current_roll) * (dt * 7.5).clamp(0.0, 1.0);

    cam.look_at(rig.current_look, camera_up);
    if rig.current_roll.abs() > 1e-4 {
        cam.rotate_local_z(rig.current_roll);
    }

    // Dynamic adrenaline FOV: 62 deg idle -> 73 deg sprint surge -> 55 deg slow-mo focus!
    let target_fov = 62.0 + speed_norm * 11.0 - slowmo_t * 9.5;
    rig.current_fov_deg += (target_fov - rig.current_fov_deg) * (dt * 6.5).clamp(0.0, 1.0);
    if let Projection::Perspective(ref mut p_proj) = *proj {
        p_proj.fov = rig.current_fov_deg.to_radians();
    }
}

fn update_environment_smear_system(
    time: Res<Time>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    touch: Res<TouchControlState>,
    hud_state: Res<HudState>,
    sim: Res<SimState>,
    capture: Res<CaptureDemoConfig>,
    mut tracker: ResMut<EnvSmearTracker>,
    mut env_cam_q: Query<(&Transform, &Projection, &mut EnvTemporalSmearSettings), With<MainCamera>>,
    mut char_cam_q: Query<(&mut Transform, &mut Projection), (With<CharacterCamera>, Without<MainCamera>)>,
) {
    let Ok((env_tf, env_proj, mut smear_settings)) = env_cam_q.get_single_mut() else {
        return;
    };

    // Keep CharacterCamera 100% locked to EnvCamera's Transform and dynamic FOV Projection
    // so layer-1 character + smear composites with pixel-exact 3D depth occlusion over layer 0.
    if let Ok((mut char_tf, mut char_proj)) = char_cam_q.get_single_mut() {
        *char_tf = *env_tf;
        *char_proj = env_proj.clone();
    }

    let is_capturing = capture.output_dir.is_some();
    let is_review = capture.inversion_review.is_some();
    let is_demo_video = is_capturing && capture.mode == CaptureMode::DemoVideo && !is_review;
    let is_steer_video = is_capturing && capture.mode == CaptureMode::SteerVideo;
    let is_tour_video = is_capturing && capture.mode == CaptureMode::TourVideo;
    let is_frozen_still_capture =
        is_capturing && matches!(capture.mode, CaptureMode::Demo | CaptureMode::Scenarios);

    let real_dt = if is_review {
        1.0 / INVERSION_REVIEW_FPS
    } else if is_demo_video || is_tour_video {
        1.0 / 24.0
    } else if is_steer_video {
        1.0 / STEER_FPS
    } else {
        time.delta_secs().clamp(0.001, 1.0 / 30.0)
    };

    let force_reset = if is_frozen_still_capture {
        true
    } else if is_review {
        capture.clip_frame < 2
    } else if is_demo_video {
        matches!(capture.stage, 0 | 1 | 70 | 71 | 144 | 145)
    } else if is_steer_video {
        steer_clip(capture.stage, capture.obstacles.as_deref()).1 <= 1
    } else if is_tour_video {
        capture.stage % 28 == 0
    } else {
        false
    };

    let is_manual_orbit = !hud_state.show_config_modal
        && (mouse_buttons.pressed(MouseButton::Right)
            || mouse_buttons.pressed(MouseButton::Middle)
            || (!touch.visible
                && !hud_state.pointer_over_ui
                && mouse_buttons.pressed(MouseButton::Left)));

    let aspect_ratio = match env_proj {
        Projection::Perspective(p) => p.aspect_ratio,
        _ => 16.0 / 9.0,
    };
    let clip_from_world = env_proj.get_clip_from_view() * env_tf.compute_matrix().inverse();
    let mode = tracker.mode();
    *smear_settings = tracker.step(EnvSmearInput {
        cam_pos: env_tf.translation,
        cam_rot: env_tf.rotation,
        clip_from_world,
        aspect_ratio,
        real_dt,
        sim_time_scale: sim.detector.time_scale,
        is_mid_trick: sim.detector.is_mid_trick(),
        is_airborne: !sim.telemetry.feet_grounded,
        is_manual_orbit,
        force_reset,
        mode,
    });
}

fn sample_scenario_stage_input(stage: usize, t: f32, pre: &PhysicsTelemetry) -> LimbInput {
    match stage {
        // 0: Mid-sprint stride (W)
        0 => LimbInput {
            move_dir: [0.0, 1.0],
            ..Default::default()
        },
        // 1: Jump -> cushioned touchdown crouch
        1 => {
            if t < 0.10 {
                LimbInput {
                    push_off: true,
                    ..Default::default()
                }
            } else {
                LimbInput::default()
            }
        }
        // 2: Jump onto 0.70m back concrete plinth & stand upright
        2 => {
            if t < 0.28 {
                LimbInput {
                    move_dir: [0.0, 1.0],
                    ..Default::default()
                }
            } else if t < 0.38 {
                LimbInput {
                    move_dir: [0.0, 1.0],
                    push_off: true,
                    ..Default::default()
                }
            } else if t < 0.54 {
                LimbInput {
                    move_dir: [0.0, 1.0],
                    ..Default::default()
                }
            } else {
                LimbInput::default()
            }
        }
        // 3: Run into left brick wall -> upright wall brace
        3 => LimbInput {
            move_dir: [-1.0, 0.0],
            ..Default::default()
        },
        // 4: Run up to 1.10m teal crate -> hand-plant vault [O + Space]
        4 => {
            if pre.obstacle_vault_ready {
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
            }
        }
        // 5: Corkscrew off the 1.50m red container (2-key sequential human inputs!)
        _ => {
            if t < 0.42 {
                LimbInput {
                    move_dir: [-1.0, 0.0],
                    ..Default::default()
                }
            } else if t < 0.56 {
                LimbInput {
                    move_dir: [-1.0, 0.0],
                    kick_right: true,
                    arm_raise: 1.0,
                    ..Default::default()
                }
            } else if t < 0.66 {
                LimbInput {
                    push_off: true,
                    ..Default::default()
                }
            } else {
                LimbInput {
                    head_turn: -1.0,
                    arm_tuck: true,
                    ..Default::default()
                }
            }
        }
    }
}

/// Gait-review clip schedule: `(clip index, first frame of that clip, total frames)`. Clip 0 is a
/// side-view jog, 1 a front-view jog, 2 a 180 degree reversal, 3 a 90 degree right turn, 4 a
/// 20 degree left turn and 5 a jog with a wobbling thumbstick (plus or minus 10 degrees), both
/// seen from behind, 6 a full-speed run from the side, and 7, 8 and 9 full-speed turns of 45, 90
/// and 180 degrees, the keys switched at once as on a keyboard, seen from high above and behind.
/// `total` is 0 once every clip has been captured.
fn gait_review_clip(stage: usize) -> (usize, usize, usize) {
    const CLIPS: [usize; 10] = [60, 60, 72, 60, 60, 60, 48, 62, 72, 84];
    let mut first = 0;
    for (i, n) in CLIPS.iter().enumerate() {
        if stage < first + n {
            return (i, first, CLIPS.iter().sum());
        }
        first += n;
    }
    (CLIPS.len(), first, 0)
}

/// Frames per second of play in `--inversion-review`.
const INVERSION_REVIEW_FPS: f32 = 30.0;

/// Frames per clip of the push review: 1.75 simulated seconds.
const PUSH_REVIEW_FRAMES: usize = 84;

/// Frame rate of `--capture-steer-video`: the game's 60 Hz step, every second picture kept.
const STEER_FPS: f32 = 30.0;
/// Clips of `--capture-steer-video`. The script's `move_dir` is the `[right, forward]` control the
/// player holds. With `--obstacles` the clips are `ROOM_CASES` instead.
const STEER_CLIPS: [RoomCase; 4] = [
    // Keyboard: run forward, hold D, let go of it and run on forward.
    steer_case("side_right", [-2.5, 1.5], 4.0, |t| {
        steer(if (1.0..2.6).contains(&t) { [1.0, 0.0] } else { [0.0, 1.0] })
    }),
    // The same to the left.
    steer_case("side_left", [2.5, 4.5], 4.0, |t| {
        steer(if (1.0..2.6).contains(&t) { [-1.0, 0.0] } else { [0.0, 1.0] })
    }),
    // Thumbstick held part way to the left until the run has gone all the way round.
    steer_case("full_turn", [2.0, -1.2], 10.5, |_| steer([-0.4, 0.0])),
    // Sprint, then forward and left together.
    steer_case("sprint_curve", [2.5, 4.0], 4.0, |t| {
        steer(if t < 0.8 { [0.0, 1.0] } else { [-0.707, 0.707] })
    }),
];

const fn steer_case(name: &'static str, start: [f32; 2], seconds: f32, script: PushScript) -> RoomCase {
    RoomCase { name, start, seconds, preset: 0, tilt: 0.06, script }
}

fn steer(move_dir: [f32; 2]) -> LimbInput {
    LimbInput { move_dir, ..Default::default() }
}

/// The clip and the frame in it that picture number `stage` belongs to.
fn steer_clip(stage: usize, obstacles: Option<&[usize]>) -> (Option<&'static RoomCase>, usize) {
    let clips: Vec<&'static RoomCase> = match obstacles {
        Some(cases) => cases.iter().map(|&i| &ROOM_CASES[i]).collect(),
        None => STEER_CLIPS.iter().collect(),
    };
    let mut left = stage;
    for clip in clips {
        let frames = (clip.seconds * STEER_FPS) as usize;
        if left < frames {
            return (Some(clip), left);
        }
        left -= frames;
    }
    (None, left)
}

/// Indices of the review cases named after `flag` on the command line, all of them when none is named.
fn named_cases(flag: &str, names: &[impl AsRef<str>]) -> Option<Vec<usize>> {
    let args: Vec<String> = std::env::args().collect();
    let at = args.iter().position(|a| a == flag)?;
    let named: Vec<usize> = args
        .get(at + 1)
        .map(|list| list.split(',').filter_map(|n| names.iter().position(|c| c.as_ref() == n)).collect())
        .unwrap_or_default();
    Some(if named.is_empty() { (0..names.len()).collect() } else { named })
}

/// Start of one clip of `--capture-fall-video`: the body in the air and the keys held.
struct FallScene {
    pos: rapier3d::prelude::Vector<f32>,
    rot: rapier3d::prelude::Rotation<f32>,
    vel: rapier3d::prelude::Vector<f32>,
    spin: rapier3d::prelude::Vector<f32>,
    held: LimbInput,
    /// Instead of dropping the body: plays these keys from a standstill.
    script: Option<fn(f32) -> LimbInput>,
}

fn fall_scenes() -> Vec<FallScene> {
    use rapier3d::prelude::{Rotation, Vector};
    let scene = |pos: [f32; 3], rot: [f32; 3], vel: [f32; 3], spin: [f32; 3], held: LimbInput| FallScene {
        pos: Vector::from(pos),
        rot: Rotation::from_euler_angles(rot[0], rot[1], rot[2]),
        vel: Vector::from(vel),
        spin: Vector::from(spin),
        held,
        script: None,
    };
    let play = |z: f32, script: fn(f32) -> LimbInput| FallScene {
        script: Some(script),
        ..scene([0.0, 0.94, z], [0.0; 3], [0.0; 3], [0.0; 3], LimbInput::default())
    };
    let tuck = LimbInput { arm_tuck: true, ..Default::default() };
    let run = LimbInput { move_dir: [0.0, 1.0], ..Default::default() };
    vec![
        // Backflip that runs out of height
        scene([0.0, 1.9, 0.0], [0.5, 0.0, 0.0], [0.0, 2.6, 0.8], [5.0, 0.0, 0.0], tuck),
        // Tripping forward off the container
        scene([0.0, 2.5, 0.0], [-1.1, 0.0, 0.0], [0.0, 0.0, -2.6], [-3.0, 0.0, 0.0], run),
        // Off-axis side flip
        scene([0.0, 2.0, 0.0], [0.0, 0.3, 0.7], [0.8, 2.4, 0.0], [1.0, 0.8, 4.2], tuck),
        // Upright drop from far too high
        scene([0.0, 6.0, 0.0], [-0.05, 0.0, 0.0], [0.0, 0.0, -0.8], [0.0; 3], run),
        // Flat on the back, front and side
        scene([-1.2, 1.6, -1.0], [1.5, 0.0, 0.0], [0.0; 3], [0.0; 3], LimbInput::default()),
        scene([-1.2, 1.6, -1.0], [-1.5, 0.0, 0.0], [0.0; 3], [0.0; 3], LimbInput::default()),
        scene([-1.2, 1.6, -1.0], [0.0, 0.0, 1.5], [0.0; 3], [0.0; 3], LimbInput::default()),
        // Landings from here on. 7: plain jump, 8 to 10: a backflip opened in time, a corkscrew,
        // and a backflip opened far too early
        play(0.0, |t| LimbInput { push_off: (0.3..0.42).contains(&t), ..Default::default() }),
        play(0.0, |t| backflip(t, 0.82)),
        play(0.0, |t| DemoSequence::Corkscrew.sample_input(t)),
        play(0.0, |t| backflip(t, 0.30)),
        // 11 and 12: tipping over backward and sideways, but not beyond saving
        scene([0.0, 1.6, 0.0], [0.20, 0.0, 0.0], [0.0, -1.0, 0.9], [0.0; 3], LimbInput::default()),
        scene([0.0, 1.6, 0.0], [0.0, 0.0, 0.15], [-0.9, -1.0, 0.0], [0.0; 3], LimbInput::default()),
        // 13: the feet come down far behind the body
        scene([0.0, 1.15, 0.0], [-0.85, 0.0, 0.0], [0.0, -3.0, -2.2], [0.0; 3], LimbInput::default()),
        // 14: running off a container
        FallScene {
            pos: Vector::new(6.0, 2.44, -3.5),
            ..play(0.0, |t| LimbInput { move_dir: [if t < 0.85 { -1.0 } else { 0.0 }, 0.0], ..Default::default() })
        },
    ]
}

/// Standing backflip with the tuck held for `tuck` seconds.
fn backflip(t: f32, tuck: f32) -> LimbInput {
    let t = t - 0.4;
    if (0.0..0.14).contains(&t) {
        LimbInput { torso_pitch: -1.0, arm_raise: 1.0, push_off: true, ..Default::default() }
    } else if (0.14..0.14 + tuck).contains(&t) {
        LimbInput { torso_pitch: -1.0, arm_tuck: true, ..Default::default() }
    } else {
        LimbInput::default()
    }
}

/// Automated deterministic screenshot capture driver for `--capture-demo <dir>` and `--capture-scenarios <dir>`.
fn capture_demo_driver_system(
    mut commands: Commands,
    mut exit: EventWriter<AppExit>,
    rig: Res<CharacterSkeletonRig>,
    mut sim: ResMut<SimState>,
    mut cap: ResMut<CaptureDemoConfig>,
    mut cam_rig: ResMut<CameraRigState>,
    cam_q: Query<&Transform, With<MainCamera>>,
    mut hud_q: Query<&mut Visibility, (With<Node>, Without<Parent>)>,
) {
    let Some(dir) = cap.output_dir.clone() else {
        return;
    };

    // Wait for the asynchronous glTF rigged character scene and materials to finish loading
    if !rig.ready || !rig.materials_upgraded {
        return;
    }

    if cap.mode == CaptureMode::SteerVideo {
        let (Some(case), frame) = steer_clip(cap.stage, cap.obstacles.as_deref()) else {
            cap.stage_frames += 1;
            if cap.stage_frames > 12 {
                exit.send(AppExit::Success);
            }
            return;
        };
        if frame == 0 {
            sim.world = ParkourWorld::new_at(rapier3d::prelude::Vector::new(case.start[0], 0.94, case.start[1]));
            sim.detector = TrickDetector::new(55.0);
            sim.active_demo = None;
            sim.telemetry = sim.world.compute_telemetry();
            *cam_rig = CameraRigState {
                preset: case.preset,
                orbit_yaw: 0.0,
                orbit_pitch: case.tilt,
                fixed: cam_rig.fixed,
                through_walls: cam_rig.through_walls,
                ..default()
            };
        }
        let cam_fwd = cam_q.get_single().map_or(Vec3::NEG_Z, |tf| if frame == 0 { Vec3::NEG_Z } else { *tf.forward() });
        for i in 0..2 {
            let raw = (case.script)((frame as f32 + 0.5 * i as f32) / STEER_FPS);
            let dt = 0.5 / STEER_FPS;
            let move_dir = steer_with_camera(&mut cam_rig, &sim, raw.move_dir, cam_fwd, dt);
            let input = LimbInput { move_dir, ..raw };
            // At full speed throughout: no slow motion, so both videos keep in step.
            sim.telemetry = sim.world.step(dt, input);
            let telem = sim.telemetry.clone();
            sim.detector.update(dt, dt, &telem, &input);
            sim.last_input = input;
        }
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(dir.join(format!("{}_{frame:04}.png", case.name))));
        cap.stage += 1;
        cap.stage_frames = 0;
        return;
    }

    // Runs into obstacles. `stage` counts the clips and `clip_frame` the simulation steps.
    if let (CaptureMode::RunVideo, Some(cases)) = (cap.mode, cap.obstacle_review.clone()) {
        let Some(case) = cases.get(cap.stage).map(|&i| ObstacleCase::all()[i]) else {
            cap.stage_frames += 1;
            if cap.stage_frames > 12 {
                exit.send(AppExit::Success);
            }
            return;
        };
        for mut hud in &mut hud_q {
            *hud = Visibility::Hidden;
        }
        if cap.clip_frame == 0 {
            sim.world = case.start();
            sim.detector = TrickDetector::new(55.0);
            sim.active_demo = None;
            sim.telemetry = sim.world.compute_telemetry();
        }
        let near = |step: u32| {
            let t = step as f32 * obstacle_cases::DT - case.arrival();
            (-0.25..0.95).contains(&t)
        };
        // The camera system runs before this one: it needs a picture's pose one update ahead, so
        // the first one of a clip is dropped.
        if cap.clip_frame > 0 {
            commands
                .spawn(Screenshot::primary_window())
                .observe(save_to_disk(dir.join(format!("{}_{:04}.png", case.name(), cap.clip_frame))));
        }
        let steps = if near(cap.clip_frame) { 1 } else { 4 - cap.clip_frame % 4 };
        for _ in 0..steps {
            let input = case.input();
            sim.last_input = input;
            sim.telemetry = sim.world.step(obstacle_cases::DT, input);
        }
        cap.clip_frame += steps;
        if cap.clip_frame as f32 * obstacle_cases::DT >= case.seconds() {
            cap.stage += 1;
            cap.clip_frame = 0;
            cap.stage_frames = 0;
        }
        return;
    }

    if let (CaptureMode::RunVideo, Some(cases)) = (cap.mode, cap.push_review.clone()) {
        let Some(&case) = cases.get(cap.stage / PUSH_REVIEW_FRAMES) else {
            cap.stage_frames += 1;
            if cap.stage_frames > 12 {
                exit.send(AppExit::Success);
            }
            return;
        };
        let (name, height, script) = PUSH_CASES[case];
        let frame = cap.stage % PUSH_REVIEW_FRAMES;
        if frame == 0 {
            sim.world = ParkourWorld::new_at(rapier3d::prelude::Vector::new(0.0, 0.94 + height, 4.0));
            sim.detector = TrickDetector::new(55.0);
            sim.active_demo = None;
            cap.sim_elapsed = 0.0;
        }
        // Clips with a long lead-in start closer to the push.
        let skip = if name.ends_with("_done") || name.starts_with("lean") { 24 } else { 0 };
        for _ in 0..if frame == 0 { skip + 1 } else { 1 } {
            let input = script(cap.sim_elapsed);
            sim.telemetry = sim.world.step(1.0 / 48.0, input);
            sim.last_input = input;
            cap.sim_elapsed += 1.0 / 48.0;
        }
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(dir.join(format!("{name}_{frame:04}.png"))));
        cap.stage += 1;
        cap.stage_frames = 0;
        return;
    }

    // Straight-line running at three speeds, 24 fps side view (issue #1). Each clip restarts at
    // the front of the warehouse so the run stays clear of obstacles.
    if cap.mode == CaptureMode::RunVideo && cap.gait_review {
        const FPS: f32 = 24.0;
        let (clip, first, total) = gait_review_clip(cap.stage);
        if total == 0 {
            cap.stage_frames += 1;
            if cap.stage_frames > 12 {
                exit.send(AppExit::Success);
            }
            return;
        }
        if cap.stage == first {
            // The full-speed turns start where the floor is clear all the way round the turn.
            let start = match clip {
                7 => rapier3d::prelude::Vector::new(-1.0, 0.94, 5.0),
                8 => rapier3d::prelude::Vector::new(6.0, 0.94, 4.0),
                9 => rapier3d::prelude::Vector::new(-1.0, 0.94, 5.0),
                _ => rapier3d::prelude::Vector::new(0.0, 0.94, 5.0),
            };
            sim.world = ParkourWorld::new_at(start);
            sim.world.visual.foot_lock_enabled = !cap.no_foot_lock;
            sim.detector = TrickDetector::new(55.0);
            sim.active_demo = None;
            cap.sim_elapsed = 0.0;
            let mag = if clip >= 6 { 1.0 } else { 0.4 };
            // Clip 8 sets off along -X (so its right turn has clear floor), the rest along -Z.
            let warm_dir = if clip == 8 { [-mag, 0.0] } else { [0.0, mag] };
            let warm = LimbInput { move_dir: warm_dir, ..Default::default() };
            // Long enough for the run to settle (the subconscious takes over after about 1.4 s).
            for _ in 0..(if clip >= 7 { 80 } else { 100 }) {
                sim.world.step(1.0 / 60.0, warm);
            }
        }
        for _ in 0..2 {
            let t = cap.sim_elapsed;
            // Jog forward (-Z); clip 2 reverses at 0.8 s, clip 3 turns right at 0.8 s, clip 4
            // turns 20 degrees left at 0.8 s, clip 5 wobbles 10 degrees either way, clip 6 runs
            // at full speed.
            let dir = |deg: f32, mag: f32| {
                let a = deg.to_radians();
                [mag * a.sin(), mag * a.cos()]
            };
            let move_dir = match clip {
                2 if t > 0.8 => [0.0, -0.4],
                3 if t > 0.8 => [0.4, 0.0],
                4 if t > 0.8 => dir(-20.0, 0.4),
                5 => dir(10.0 * (std::f32::consts::TAU * 1.3 * t).sin(), 0.4),
                7 if t > 0.4 => dir(45.0, 1.0),
                8 if t > 0.4 => [0.0, 1.0],
                8 => [-1.0, 0.0],
                9 if t > 0.4 => [0.0, -1.0],
                6..=9 => [0.0, 1.0],
                _ => [0.0, 0.4],
            };
            let input = LimbInput { move_dir, ..Default::default() };
            let telem = sim.world.step(0.5 / FPS, input);
            sim.telemetry = telem;
            sim.last_input = input;
            cap.sim_elapsed += 0.5 / FPS;
        }
        let out_path = dir.join(format!("frame_{:04}.png", cap.stage));
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(out_path));
        cap.stage += 1;
        cap.stage_frames = 0;
        return;
    }

    if cap.mode == CaptureMode::RunVideo {
        const FPS: f32 = 24.0;
        // (first frame, input magnitude)
        const CLIPS: [(usize, f32); 3] = [(0, 0.25), (72, 0.65), (156, 1.0)];
        const TOTAL: usize = 216;
        if cap.stage >= TOTAL {
            cap.stage_frames += 1;
            if cap.stage_frames > 12 {
                exit.send(AppExit::Success);
            }
            return;
        }
        let mag = CLIPS.iter().rev().find(|c| cap.stage >= c.0).map_or(0.25, |c| c.1);
        if CLIPS.iter().any(|c| c.0 == cap.stage) {
            sim.world = ParkourWorld::new_at(rapier3d::prelude::Vector::new(0.0, 0.94, 5.5));
            sim.world.visual.foot_lock_enabled = !cap.no_foot_lock;
            sim.detector = TrickDetector::new(55.0);
            sim.active_demo = None;
            cap.sim_elapsed = 0.0;
            // Settle into the run off-camera before the first frame of the clip.
            let warm = LimbInput { move_dir: [0.0, mag], ..Default::default() };
            for _ in 0..30 {
                sim.world.step(1.0 / 60.0, warm);
            }
        }
        let input = LimbInput { move_dir: [0.0, mag], ..Default::default() };
        for _ in 0..2 {
            let telem = sim.world.step(0.5 / FPS, input);
            sim.telemetry = telem;
            sim.last_input = input;
            cap.sim_elapsed += 0.5 / FPS;
        }
        let out_path = dir.join(format!("frame_{:04}.png", cap.stage));
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(out_path));
        cap.stage += 1;
        cap.stage_frames = 0;
        return;
    }

    // Falls in real time at 24 fps. The player keeps holding keys all the way down; get up is
    // pressed half a second after it unlocks.
    if cap.mode == CaptureMode::FallVideo {
        const FPS: f32 = 24.0;
        const CLIP: usize = 228;
        // `--clip N` records only that fall.
        let only = std::env::args().skip_while(|a| a != "--clip").nth(1).and_then(|n| n.parse().ok());
        let mut scenes = fall_scenes();
        if let Some(n) = only.filter(|&n: &usize| n < scenes.len()) {
            scenes = vec![scenes.swap_remove(n)];
        }
        if cap.stage >= CLIP * scenes.len() {
            cap.stage_frames += 1;
            if cap.stage_frames > 12 {
                exit.send(AppExit::Success);
            }
            return;
        }
        let (scene, frame) = (&scenes[cap.stage / CLIP], cap.stage % CLIP);
        if frame == 0 {
            let start = rapier3d::prelude::Vector::new(0.0, 0.94, 0.0);
            sim.world = ParkourWorld::new_at(if scene.script.is_some() { scene.pos } else { start });
            for _ in 0..10 {
                sim.world.step(1.0 / 60.0, scene.held);
            }
            if scene.script.is_none() {
                sim.world.launch_body(scene.pos, scene.rot, scene.vel, scene.spin);
            }
            sim.detector = TrickDetector::new(55.0);
            sim.active_demo = None;
            cap.sim_elapsed = 0.0;
        }
        for half in 0..2 {
            let time = (frame as f32 + 0.5 * half as f32) / FPS;
            let mut input = scene.script.map_or(scene.held, |keys| keys(time));
            // `sim_elapsed` counts the time since get up unlocked.
            input.get_up = cap.sim_elapsed > 0.5;
            if sim.world.fall.get_up_ready {
                cap.sim_elapsed += 0.5 / FPS;
            } else if sim.telemetry.fall_phase == FallPhase::GettingUp {
                cap.sim_elapsed = -100.0;
            }
            if cap.sim_elapsed < 0.0 {
                input = LimbInput::default();
            }
            let telem = sim.world.step(0.5 / FPS, input);
            sim.telemetry = telem;
            sim.last_input = input;
        }
        let out_path = dir.join(format!("frame_{}{:04}.png", only.unwrap_or(0), cap.stage));
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(out_path));
        cap.stage += 1;
        cap.stage_frames = 0;
        return;
    }

    // The moves of `INVERSION_CASES` as the player sees them, slow motion included. `stage` counts
    // the clips here.
    if let (CaptureMode::DemoVideo, Some(cases)) = (cap.mode, cap.inversion_review.clone()) {
        let Some(case) = cases.get(cap.stage).map(|&i| &INVERSION_CASES[i]) else {
            cap.stage_frames += 1;
            if cap.stage_frames > 12 {
                exit.send(AppExit::Success);
            }
            return;
        };
        if cap.clip_frame == 0 {
            sim.world = case.start();
            sim.detector = TrickDetector::new(55.0);
            sim.active_demo = None;
            cap.sim_elapsed = 0.0;
        }
        let real_dt = 0.5 / INVERSION_REVIEW_FPS;
        for _ in 0..2 {
            let input = (case.script)(cap.sim_elapsed);
            let sim_dt = real_dt * sim.detector.time_scale;
            let telem = sim.world.step(sim_dt, input);
            sim.detector.update(real_dt, sim_dt, &telem, &input);
            sim.telemetry = telem;
            sim.last_input = input;
            cap.sim_elapsed += sim_dt;
        }
        // The camera system runs before this one, so the first picture has the previous scene.
        if cap.clip_frame > 0 {
            commands
                .spawn(Screenshot::primary_window())
                .observe(save_to_disk(dir.join(format!("{}_{:04}.png", case.name, cap.clip_frame))));
            if let Ok(cam) = cam_q.get_single() {
                // Roll of the camera (degrees, positive = its up tips to the right of the picture).
                let level = cam.forward().cross(Vec3::Y).normalize_or(Vec3::X);
                let roll = cam.up().dot(level).atan2(cam.up().dot(level.cross(*cam.forward())));
                println!("camera_roll {} {} {:.1}", case.name, cap.clip_frame, roll.to_degrees());
            }
        }
        cap.clip_frame += 1;
        if cap.sim_elapsed >= case.seconds {
            cap.stage += 1;
            cap.clip_frame = 0;
            cap.stage_frames = 0;
        }
        return;
    }

    // Continuous 24fps real-gameplay MP4 frame recorder (3 showcase lines: Vault+Roll, Corkscrew, Cart-Full)
    if cap.mode == CaptureMode::DemoVideo {
        const TOTAL_VIDEO_FRAMES: usize = 216; // 9.0 seconds @ 24fps
        const FPS: f32 = 24.0;
        let real_dt = 1.0 / FPS;

        if cap.stage >= TOTAL_VIDEO_FRAMES {
            cap.stage_frames += 1;
            if cap.stage_frames > 12 {
                exit.send(AppExit::Success);
            }
            return;
        }

        // Clip transitions: 0 = Crate Speed Vault + Concrete Safety Roll + Sprint, 70 = Corkscrew (slow-mo), 144 = Cart-Full (slow-mo)
        if cap.stage == 0 {
            sim.world = ParkourWorld::new_at(rapier3d::prelude::Vector::new(-5.5, 0.94, 1.4));
            sim.detector = TrickDetector::new(55.0);
            sim.active_demo = None;
            cap.sim_elapsed = 0.0;
        } else if cap.stage == 70 {
            sim.world = ParkourWorld::new_at(rapier3d::prelude::Vector::new(0.0, 0.94, 2.4));
            sim.detector = TrickDetector::new(55.0);
            sim.active_demo = Some((DemoSequence::Corkscrew, 0.0));
            cap.sim_elapsed = 0.0;
        } else if cap.stage == 144 {
            sim.world = ParkourWorld::new_at(rapier3d::prelude::Vector::new(0.0, 0.94, 2.4));
            sim.detector = TrickDetector::new(55.0);
            sim.active_demo = Some((DemoSequence::CartFull, 0.0));
            cap.sim_elapsed = 0.0;
        }

        // Advance 2 crisp physics sub-ticks per 24fps video frame using REAL slow-mo time dilation!
        let sub_real_dt = real_dt * 0.5;
        for _ in 0..2 {
            let pre = sim.world.compute_telemetry();
            let input = if cap.stage < 70 {
                // Clip 1: Sprint at teal vault crate -> Side-Sweep Speed Vault -> Safety Roll on open concrete -> Sprint to ramp!
                let already_rolled = sim
                    .detector
                    .completed_history
                    .iter()
                    .any(|c| c.trick == game_tricking::tricks::RecognizedTrick::ParkourRoll);
                let do_vault = pre.obstacle_vault_ready && sim.world.vault_cooldown <= 0.0;
                if do_vault {
                    LimbInput {
                        move_dir: [0.0, 1.0],
                        arm_raise: -1.0,
                        push_off: true,
                        ..Default::default()
                    }
                } else if (!already_rolled && !pre.feet_grounded && pre.pelvis_vel[1] < -0.5)
                    || sim.world.safety_roll.is_active()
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
                }
            } else if cap.stage < 144 {
                DemoSequence::Corkscrew.sample_input(cap.sim_elapsed)
            } else {
                DemoSequence::CartFull.sample_input(cap.sim_elapsed)
            };

            let sim_dt = sub_real_dt * sim.detector.time_scale;
            let telem = sim.world.step(sim_dt, input);
            sim.detector.update(sub_real_dt, sim_dt, &telem, &input);
            sim.telemetry = telem;
            sim.last_input = input;
            cap.sim_elapsed += sim_dt;
            if let Some((s, _)) = sim.active_demo {
                sim.active_demo = Some((s, cap.sim_elapsed));
            }
        }

        let out_path = dir.join(format!("frame_{:04}.png", cap.stage));
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(out_path));
        cap.stage += 1;
        cap.stage_frames = 0;
        return;
    }

    if cap.mode == CaptureMode::TourVideo {
        let total_frames = 168usize;
        if cap.stage >= total_frames {
            cap.stage_frames += 1;
            if cap.stage_frames > 10 {
                exit.send(AppExit::Success);
            }
            return;
        }
        cap.stage_frames += 1;
        if cap.stage_frames < 2 {
            return;
        }
        let out_path = dir.join(format!("frame_{:04}.png", cap.stage));
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(out_path));
        cap.stage += 1;
        cap.stage_frames = 0;
        return;
    }

    cap.stage_frames += 1;

    let demo_stages: [(&str, Option<DemoSequence>, f32); 6] = [
        ("00_character_front.png", None, 0.05),
        ("00b_character_closeup.png", None, 0.05),
        ("01_warehouse_establishing.png", None, 0.05),
        ("02_cartfull_handplant.png", Some(DemoSequence::CartFull), 0.85),
        ("03_cartfull_twist_apex.png", Some(DemoSequence::CartFull), 1.17),
        ("04_corkscrew_apex.png", Some(DemoSequence::Corkscrew), 1.08),
    ];

    let vista_stages: [&str; 6] = [
        "v01_north_crane_nave.png",
        "v02_east_mezzanine.png",
        "v03_west_container_canyon.png",
        "v04_nw_foundry_wallkick.png",
        "v05_ne_rail_garden.png",
        "v06_south_loading_dock.png",
    ];

    let scenario_stages: [(&str, [f32; 3], f32); 6] = [
        ("s01_sprint_stride.png", [0.0, 0.94, 0.0], 0.66),
        ("s02_landing_cushion.png", [0.0, 0.94, 0.0], 0.96),
        ("s03_on_plinth.png", [0.0, 0.94, -10.6], 1.70),
        ("s04_wall_brace.png", [-7.5, 0.94, 2.0], 1.15),
        ("s05_crate_vault.png", [-5.5, 0.94, 0.6], 0.68),
        ("s06_container_drop_cork.png", [6.8, 2.44, -3.5], 1.05),
    ];

    // 10-frame keyframe schedules spanning setup -> launch -> apex/wrap -> open -> landing
    const CART_TIMES: [f32; 10] = [0.36, 0.48, 0.60, 0.72, 0.84, 1.00, 1.16, 1.34, 1.56, 1.84];
    const CORK_TIMES: [f32; 10] = [0.38, 0.50, 0.60, 0.70, 0.82, 0.96, 1.10, 1.26, 1.46, 1.75];
    const WALK_TIMES: [f32; 10] = [0.60, 0.72, 0.84, 0.96, 1.08, 1.20, 1.32, 1.44, 1.56, 1.68];
    const SPRINT_TIMES: [f32; 10] = [0.55, 0.63, 0.71, 0.79, 0.87, 0.95, 1.03, 1.11, 1.19, 1.27];
    const JUMP_TIMES: [f32; 10] = [0.16, 0.25, 0.33, 0.40, 0.49, 0.60, 0.76, 0.92, 1.09, 1.32];
    const TURN_WALL_TIMES: [f32; 10] = [0.35, 0.60, 0.82, 0.98, 1.18, 1.42, 1.70, 2.05, 2.40, 2.75];

    const PHYS_GROUND_TUCK_TIMES: [f32; 6] = [0.15, 0.45, 0.85, 1.25, 1.75, 2.40];
    const PHYS_AIR_TUCK_HEAD_TIMES: [f32; 6] = [0.35, 0.56, 0.66, 0.78, 0.90, 1.22];
    const PHYS_AIR_HEAD_ONLY_TIMES: [f32; 6] = [0.35, 0.54, 0.68, 0.80, 0.94, 1.22];
    const PHYS_CORK_TIMES: [f32; 6] = [0.55, 0.72, 0.92, 1.12, 1.32, 1.65];
    const PHYS_CART_TIMES: [f32; 6] = [0.58, 0.76, 0.96, 1.16, 1.34, 1.70];

    let total_stages = match cap.mode {
        CaptureMode::Demo => demo_stages.len(),
        CaptureMode::Vistas => vista_stages.len(),
        CaptureMode::Scenarios => scenario_stages.len(),
        CaptureMode::Filmstrips => 40,
        CaptureMode::MotionAudit => 60,
        CaptureMode::PhysicsAudit
        | CaptureMode::DemoVideo
        | CaptureMode::RunVideo
        | CaptureMode::FallVideo
        | CaptureMode::SteerVideo
        | CaptureMode::TourVideo => 30,
    };

    if cap.stage >= total_stages {
        if (cap.mode == CaptureMode::Filmstrips
            || cap.mode == CaptureMode::MotionAudit
            || cap.mode == CaptureMode::PhysicsAudit)
            && cap.stage_frames == 1
        {
            let meta_name = match cap.mode {
                CaptureMode::MotionAudit => "audit_meta.tsv",
                CaptureMode::PhysicsAudit => "physics_audit_meta.tsv",
                _ => "filmstrip_meta.tsv",
            };
            let meta_path = dir.join(meta_name);
            let header = "file\tseq\tview\tt\tpelvis_y\thead_y\tup_dot\twrap_l\twrap_r\tself_clr\tself_pair\tknee_deg\tsh_deg\tneck_y_deg\tpelvis_yaw_deg\n";
            let body = format!("{}{}", header, cap.filmstrip_log.join("\n"));
            let _ = std::fs::write(meta_path, body);
        }
        if cap.stage_frames > 15 {
            exit.send(AppExit::Success);
        }
        return;
    }

    let (filename, target_t, film_seq, is_new_pass) = match cap.mode {
        CaptureMode::Vistas => (vista_stages[cap.stage].to_string(), 0.05, None, cap.stage == 0),
        CaptureMode::PhysicsAudit
        | CaptureMode::DemoVideo
        | CaptureMode::RunVideo
        | CaptureMode::FallVideo
        | CaptureMode::SteerVideo
        | CaptureMode::TourVideo => {
            let pass = cap.stage / 6;
            let idx = cap.stage % 6;
            let (prefix, seq, times) = match pass {
                0 => ("phys_ground_tuck", None, PHYS_GROUND_TUCK_TIMES),
                1 => ("phys_air_tuck_head", None, PHYS_AIR_TUCK_HEAD_TIMES),
                2 => ("phys_air_head_only", None, PHYS_AIR_HEAD_ONLY_TIMES),
                3 => ("phys_corkscrew", Some(DemoSequence::Corkscrew), PHYS_CORK_TIMES),
                _ => ("phys_cartfull", Some(DemoSequence::CartFull), PHYS_CART_TIMES),
            };
            (
                format!("{}_{:02}.png", prefix, idx),
                times[idx],
                seq,
                idx == 0,
            )
        }
        CaptureMode::MotionAudit => {
            let pass = cap.stage / 10;
            let idx = cap.stage % 10;
            let (prefix, seq, times) = match pass {
                0 => ("audit_walk", None, WALK_TIMES),
                1 => ("audit_sprint", None, SPRINT_TIMES),
                2 => ("audit_jump", None, JUMP_TIMES),
                3 => ("audit_turn_wall", None, TURN_WALL_TIMES),
                4 => ("audit_cork", Some(DemoSequence::Corkscrew), CORK_TIMES),
                _ => ("audit_cartfull", Some(DemoSequence::CartFull), CART_TIMES),
            };
            (
                format!("{}_{:02}.png", prefix, idx),
                times[idx],
                seq,
                idx == 0,
            )
        }
        CaptureMode::Filmstrips => {
            let pass = cap.stage / 10;
            let idx = cap.stage % 10;
            let (prefix, seq, times) = match pass {
                0 => ("cartfull_34", DemoSequence::CartFull, CART_TIMES),
                1 => ("cartfull_side", DemoSequence::CartFull, CART_TIMES),
                2 => ("cork_34", DemoSequence::Corkscrew, CORK_TIMES),
                _ => ("cork_side", DemoSequence::Corkscrew, CORK_TIMES),
            };
            (
                format!("{}_{:02}.png", prefix, idx),
                times[idx],
                Some(seq),
                idx == 0,
            )
        }
        CaptureMode::Scenarios => (
            scenario_stages[cap.stage].0.to_string(),
            scenario_stages[cap.stage].2,
            None,
            true,
        ),
        CaptureMode::Demo => (
            demo_stages[cap.stage].0.to_string(),
            demo_stages[cap.stage].2,
            demo_stages[cap.stage].1,
            true,
        ),
    };

    // On first frame of a new pass/stage, reset world & detector
    if cap.stage_frames == 1 && is_new_pass {
        match cap.mode {
            CaptureMode::Scenarios => {
                let p = scenario_stages[cap.stage].1;
                sim.world = ParkourWorld::new_at(rapier3d::prelude::Vector::new(p[0], p[1], p[2]));
                sim.active_demo = None;
            }
            CaptureMode::MotionAudit => {
                let pass = cap.stage / 10;
                let start = match pass {
                    0 | 1 => [0.0, 0.94, 4.5],
                    3 => [-5.5, 0.94, 3.5],
                    _ => [0.0, 0.94, 0.0],
                };
                sim.world = ParkourWorld::new_at(rapier3d::prelude::Vector::new(
                    start[0], start[1], start[2],
                ));
                sim.active_demo = film_seq.map(|s| (s, 0.0));
            }
            CaptureMode::Demo
            | CaptureMode::Vistas
            | CaptureMode::Filmstrips
            | CaptureMode::PhysicsAudit
            | CaptureMode::DemoVideo
            | CaptureMode::RunVideo
            | CaptureMode::FallVideo
            | CaptureMode::SteerVideo
            | CaptureMode::TourVideo => {
                sim.world.reset();
                sim.active_demo = film_seq.map(|s| (s, 0.0));
            }
        }
        sim.detector = TrickDetector::new(85.0);
        cap.sim_elapsed = 0.0;
        cap.shot_taken = false;
    } else if cap.stage_frames == 1 {
        cap.shot_taken = false;
    }

    // Advance physics smoothly up to target_t
    let fixed_real_dt = 1.0 / 60.0;
    if cap.sim_elapsed < target_t - 1e-4 {
        let sub_steps = if cap.mode == CaptureMode::Filmstrips
            || cap.mode == CaptureMode::MotionAudit
            || cap.mode == CaptureMode::PhysicsAudit
        {
            64
        } else if target_t - cap.sim_elapsed > 0.20 {
            8
        } else {
            2
        };
        for _ in 0..sub_steps {
            if cap.sim_elapsed >= target_t - 1e-4 {
                break;
            }
            let pre = sim.world.compute_telemetry();
            let input = match cap.mode {
                CaptureMode::Scenarios => {
                    sample_scenario_stage_input(cap.stage, cap.sim_elapsed, &pre)
                }
                CaptureMode::PhysicsAudit
                | CaptureMode::DemoVideo
                | CaptureMode::RunVideo
                | CaptureMode::FallVideo
                | CaptureMode::SteerVideo
                | CaptureMode::TourVideo => {
                    let pass = cap.stage / 6;
                    let t = cap.sim_elapsed;
                    match pass {
                        // Pass 0: Grounded Tuck (Shift -> Shift+Q -> Shift+W -> Stand Recovery)
                        0 => {
                            if t < 0.25 {
                                LimbInput::default()
                            } else if t < 1.00 {
                                LimbInput { arm_tuck: true, ..Default::default() }
                            } else if t < 1.40 {
                                LimbInput { arm_tuck: true, head_turn: -1.0, ..Default::default() }
                            } else if t < 2.00 {
                                LimbInput { arm_tuck: true, move_dir: [0.0, 1.0], ..Default::default() }
                            } else {
                                LimbInput::default()
                            }
                        }
                        // Pass 1: Plain Jump -> Mid-Air Tuck (Shift) -> Add Head Turn (Shift+Q) -> Land!
                        1 => {
                            if t >= 0.15 && t < 0.25 {
                                LimbInput { push_off: true, ..Default::default() }
                            } else if t >= 0.42 && t < 0.68 {
                                LimbInput { arm_tuck: true, ..Default::default() }
                            } else if t >= 0.68 && t < 1.00 {
                                LimbInput { arm_tuck: true, head_turn: -1.0, ..Default::default() }
                            } else {
                                LimbInput::default()
                            }
                        }
                        // Pass 2: Plain Jump -> Mid-Air Head Turn ONLY (Q) -> ZERO whole-body spin!
                        2 => {
                            if t >= 0.15 && t < 0.25 {
                                LimbInput { push_off: true, ..Default::default() }
                            } else if t >= 0.44 && t < 1.00 {
                                LimbInput { head_turn: -1.0, ..Default::default() }
                            } else {
                                LimbInput::default()
                            }
                        }
                        _ => film_seq.map(|s| s.sample_input(t)).unwrap_or_default(),
                    }
                }
                CaptureMode::MotionAudit => {
                    let pass = cap.stage / 10;
                    let t = cap.sim_elapsed;
                    match pass {
                        0 => LimbInput { move_dir: [0.0, 0.45], ..Default::default() },
                        1 => LimbInput { move_dir: [0.0, 1.0], ..Default::default() },
                        2 => LimbInput { push_off: t >= 0.18 && t < 0.28, ..Default::default() },
                        3 => {
                            if t < 0.70 {
                                LimbInput { move_dir: [0.0, 1.0], ..Default::default() }
                            } else if t < 1.35 {
                                // Sharp 90 deg left turn toward the left brick wall!
                                LimbInput { move_dir: [-1.0, 0.0], ..Default::default() }
                            } else if t < 1.95 {
                                // Hard brake to full stop
                                LimbInput::default()
                            } else {
                                // Approach & brace hands upright against the left brick wall
                                LimbInput { move_dir: [-1.0, 0.0], ..Default::default() }
                            }
                        }
                        _ => film_seq
                            .map(|s| s.sample_input(t))
                            .unwrap_or_default(),
                    }
                }
                CaptureMode::Demo | CaptureMode::Vistas | CaptureMode::Filmstrips => film_seq
                    .map(|s| s.sample_input(cap.sim_elapsed))
                    .unwrap_or_default(),
            };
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

    let settle_frames = if cap.mode == CaptureMode::Filmstrips
        || cap.mode == CaptureMode::MotionAudit
        || cap.mode == CaptureMode::PhysicsAudit
    {
        2
    } else {
        12
    };
    if !cap.shot_taken && cap.stage_frames >= settle_frames {
        if cap.mode == CaptureMode::Filmstrips
            || cap.mode == CaptureMode::MotionAudit
            || cap.mode == CaptureMode::PhysicsAudit
        {
            let t = &sim.telemetry;
            let sc = sim.world.measure_self_clearances();
            let ang = sim.world.measure_joint_angles();
            let d3 = |a: [f32; 3], b: [f32; 3]| {
                ((a[0] - b[0]).powi(2) + (a[1] - b[1]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
            };
            let p_pose = sim.world.part_pose(game_tricking::physics::BodyPart::Pelvis);
            let pq = Quat::from_xyzw(
                p_pose.rotation[0],
                p_pose.rotation[1],
                p_pose.rotation[2],
                p_pose.rotation[3],
            )
            .normalize();
            let pfwd = pq * Vec3::NEG_Z;
            let pelvis_yaw_deg = (-pfwd.x).atan2(-pfwd.z).to_degrees();

            let (seq_name, view_name) = if cap.mode == CaptureMode::PhysicsAudit {
                match cap.stage / 6 {
                    0 => ("Ground Tuck", "Front-3/4"),
                    1 => ("Air Tuck+Head", "Front-3/4"),
                    2 => ("Air Head (L=0)", "Front"),
                    3 => ("Corkscrew", "3/4"),
                    _ => ("Cart-Full", "3/4"),
                }
            } else if cap.mode == CaptureMode::MotionAudit {
                match cap.stage / 10 {
                    0 => ("Walk", "Side-3/4"),
                    1 => ("Sprint", "Side-3/4"),
                    2 => ("Jump+Prep", "Side"),
                    3 => ("Turn/Brake/Wall", "3/4"),
                    4 => ("Corkscrew", "3/4"),
                    _ => ("Cart-Full", "3/4"),
                }
            } else {
                match cap.stage / 10 {
                    0 => ("Cart-Full", "3/4"),
                    1 => ("Cart-Full", "Side"),
                    2 => ("Corkscrew", "3/4"),
                    _ => ("Corkscrew", "Side"),
                }
            };
            let elapsed = cap.sim_elapsed;
            let row = format!(
                "{}\t{}\t{}\t{:.2}\t{:.2}\t{:.2}\t{:.2}\t{:.2}\t{:.2}\t{:+.3}\t{}\t{:.0}\t{:.0}\t{:.0}\t{:+.0}",
                filename,
                seq_name,
                view_name,
                elapsed,
                t.pelvis_pos[1],
                t.head_pos[1],
                t.torso_up_dot,
                d3(t.left_hand_pos, t.torso_pos),
                d3(t.right_hand_pos, t.torso_pos),
                sc.worst_clearance,
                sc.worst_pair,
                ang.l_knee_x.min(ang.r_knee_x).to_degrees(),
                ang.l_shoulder[0].max(ang.r_shoulder[0]).to_degrees(),
                ang.neck[1].to_degrees(),
                pelvis_yaw_deg,
            );
            cap.filmstrip_log.push(row);
        }
        let out_path = dir.join(&filename);
        commands
            .spawn(Screenshot::primary_window())
            .observe(save_to_disk(out_path));
        cap.shot_taken = true;
        cap.stage_frames = 0;
        cap.stage += 1;
    }
}
