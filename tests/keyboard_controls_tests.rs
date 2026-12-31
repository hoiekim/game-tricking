use bevy::prelude::*;
use game_tricking::{
    hud::{
        spawn_hud, update_config_modal_input_system, update_hud, ComboBadge, ConfigAction,
        ConfigActionButton, ConfigModalBackdrop, ConfigToggleBtn, HudQueries, HudState,
    },
    keyboard_controls::{KeyboardMoveState, KeyboardPace, DOUBLE_TAP_WINDOW_SECS},
    physics::{LimbInput, ParkourWorld},
    touch_controls::{spawn_touch_controls, update_touch_controls_system, TouchControlState},
    tricks::TrickDetector,
};

const DT: f32 = 1.0 / 60.0;

#[test]
fn keyboard_wasd_walk_jog_sprint_and_direction_change_in_physics() {
    let mut world = ParkourWorld::new_runway_at(rapier3d::prelude::Vector::new(0.0, 0.94, 0.0));
    let mut kb = KeyboardMoveState::default();
    let mut prev = [false; 4];

    let mut step_keys = |now: [bool; 4], frames: usize| -> (f32, KeyboardPace) {
        let mut last_speed = 0.0;
        for _ in 0..frames {
            let jp = std::array::from_fn(|i| now[i] && !prev[i]);
            let jr = std::array::from_fn(|i| !now[i] && prev[i]);
            prev = now;
            let move_dir = kb.update_raw(now, jp, jr, DT);
            let telem = world.step(
                DT,
                LimbInput {
                    move_dir,
                    ..Default::default()
                },
            );
            last_speed = telem.speed_horiz;
        }
        (last_speed, kb.pace())
    };

    // 1. Single press W -> Walk (~1.4 m/s)
    let (walk_speed, pace) = step_keys([true, false, false, false], 90);
    assert_eq!(pace, KeyboardPace::Walk);
    assert!(
        (0.9..=1.8).contains(&walk_speed),
        "Single-press W should walk (got {walk_speed:.2} m/s)"
    );

    // 2. Release W briefly (< DOUBLE_TAP_WINDOW_SECS) and press W -> Jog (~2.2 m/s)
    step_keys([false; 4], 6); // 0.10 s gap
    let (jog_speed, pace) = step_keys([true, false, false, false], 90);
    assert_eq!(pace, KeyboardPace::Jog);
    assert!(
        jog_speed > walk_speed + 0.4 && jog_speed < 3.4,
        "Double-tap W should jog faster than walk ({walk_speed:.2} -> {jog_speed:.2} m/s)"
    );

    // 3. While holding W (Jog), press D then release W -> keeps Jog speed while turning right
    step_keys([true, false, false, true], 10);
    let (jog_turned_speed, pace) = step_keys([false, false, false, true], 60);
    assert_eq!(pace, KeyboardPace::Jog);
    assert!(
        jog_turned_speed > 1.7 && jog_turned_speed < 3.4,
        "Switching direction while holding a key must preserve Jog speed (got {jog_turned_speed:.2} m/s)"
    );

    // 4. Release D briefly and press D -> Sprint (> 4.5 m/s)
    step_keys([false; 4], 6); // 0.10 s gap
    let (sprint_speed, pace) = step_keys([false, false, false, true], 110);
    assert_eq!(pace, KeyboardPace::Sprint);
    assert!(
        sprint_speed > 4.5,
        "Releasing and quickly re-pressing D while jogging must sprint (got {sprint_speed:.2} m/s)"
    );

    // 5. While holding D (Sprint), press W then release D -> keeps Sprint speed
    step_keys([true, false, false, true], 10);
    let (_, pace) = step_keys([true, false, false, false], 20);
    assert_eq!(pace, KeyboardPace::Sprint);

    // 6. Release all keys longer than DOUBLE_TAP_WINDOW_SECS -> next press starts at Walk again
    let pause_frames = ((DOUBLE_TAP_WINDOW_SECS + 0.15) / DT).ceil() as usize;
    step_keys([false; 4], pause_frames);
    let (_, pace) = step_keys([true, false, false, false], 1);
    assert_eq!(pace, KeyboardPace::Walk);
}

#[test]
fn hud_and_config_modal_systems_run_without_query_conflicts() {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins);
    app.init_resource::<Assets<Image>>();
    app.init_resource::<ButtonInput<KeyCode>>();
    app.init_resource::<ButtonInput<MouseButton>>();
    app.init_resource::<Touches>();
    // The UI plugin of the game brings this one.
    app.init_resource::<UiScale>();

    #[derive(Resource)]
    struct TestSim {
        detector: TrickDetector,
        world: ParkourWorld,
    }
    app.insert_resource(TestSim {
        detector: TrickDetector::with_progression(55.0),
        world: ParkourWorld::new(),
    });

    fn run_update_hud(sim: Res<TestSim>, hud_state: Res<HudState>, hud_q: HudQueries) {
        let telem = sim.world.compute_telemetry();
        update_hud(
            &sim.detector,
            &telem,
            &LimbInput::default(),
            &hud_state,
            "Test",
            hud_q,
        );
    }

    app.add_systems(Startup, (spawn_hud, spawn_touch_controls));
    app.add_systems(
        Update,
        (
            update_config_modal_input_system,
            update_touch_controls_system,
            run_update_hud,
        )
            .chain(),
    );

    // Step 1: initial startup + closed modal + no combo
    app.update();

    // Verify cog button, config modal backdrop, SFX & dev action buttons exist
    assert_eq!(
        app.world_mut().query::<&ConfigToggleBtn>().iter(app.world()).count(),
        1,
        "Exactly one cog toggle button should be spawned"
    );
    let modal_display = app
        .world_mut()
        .query_filtered::<&Node, With<ConfigModalBackdrop>>()
        .single(app.world())
        .display;
    assert_eq!(modal_display, Display::None, "Config modal starts hidden");

    let combo_display = app
        .world_mut()
        .query_filtered::<&Node, With<ComboBadge>>()
        .single(app.world())
        .display;
    assert_eq!(
        combo_display,
        Display::None,
        "ComboBadge should collapse with Display::None when combo == 0"
    );

    let actions: Vec<ConfigAction> = app
        .world_mut()
        .query::<&ConfigActionButton>()
        .iter(app.world())
        .map(|b| b.0)
        .collect();
    for expected in [
        ConfigAction::ToggleSfx,
        ConfigAction::ToggleInversionCam,
        ConfigAction::ToggleTouchPad,
        ConfigAction::ToggleTelemetry,
        ConfigAction::CycleCameraPreset,
        ConfigAction::ToggleHelp,
        ConfigAction::DemoCorkscrew,
        ConfigAction::DemoCartFull,
        ConfigAction::ExpDown,
        ConfigAction::ExpUp,
        ConfigAction::Reset,
        ConfigAction::CloseModal,
    ] {
        assert!(
            actions.contains(&expected),
            "Config modal must contain button for {expected:?}"
        );
    }

    // Step 2: open Config modal and run update_hud -> backdrop becomes Display::Flex
    app.world_mut().resource_mut::<HudState>().show_config_modal = true;
    app.world_mut().resource_mut::<HudState>().sfx_muted = true;
    app.world_mut().resource_mut::<TouchControlState>().visible = true;
    app.update();

    let modal_display = app
        .world_mut()
        .query_filtered::<&Node, With<ConfigModalBackdrop>>()
        .single(app.world())
        .display;
    assert_eq!(
        modal_display,
        Display::Flex,
        "Config modal becomes visible when show_config_modal is true"
    );
}
