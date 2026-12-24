use bevy::prelude::*;

use crate::physics::LimbInput;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LimbAction {
    HeadLeft,
    HeadRight,
    TorsoBend,
    TorsoArch,
    RollLeft,
    RollRight,
    ArmsUp,
    ArmsPlant,
    KickLeft,
    KickRight,
    TuckWrap,
    PushOff,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum QuickAction {
    DemoCorkscrew,
    DemoCartFull,
    ExpDown,
    ExpUp,
    Reset,
    ToggleInversionCam,
    ToggleHelp,
    TogglePad,
}

#[derive(Component)]
pub struct TouchControlsRoot;

#[derive(Component)]
pub struct TouchPadContainer;

#[derive(Component)]
pub struct TouchJoystickBase;

#[derive(Component)]
pub struct TouchJoystickKnob;

#[derive(Component)]
pub struct TouchLimbButton(pub LimbAction);

#[derive(Component)]
pub struct TouchQuickButton(pub QuickAction);

/// Big GET UP button. Shown only while the character is down and can get up, with or without the
/// touch pad, so it doubles as the prompt for keyboard players.
#[derive(Component)]
pub struct GetUpButton;

#[derive(Resource)]
pub struct TouchControlState {
    pub visible: bool,
    pub limb_input: LimbInput,
    pub pending_action: Option<QuickAction>,
    pub stick_touch_id: Option<u64>,
    pub stick_mouse_active: bool,
    /// Set by the simulation: the character is down and get up works now.
    pub can_get_up: bool,
    /// Set by the simulation: a fall is running, so the limb buttons do nothing.
    pub limbs_disabled: bool,
    /// The GET UP button is held.
    pub get_up: bool,
}

impl Default for TouchControlState {
    fn default() -> Self {
        Self {
            // Show touch controls automatically on web/mobile builds; toggleable with [T] on desktop
            visible: cfg!(target_arch = "wasm32"),
            limb_input: LimbInput::default(),
            pending_action: None,
            stick_touch_id: None,
            stick_mouse_active: false,
            can_get_up: false,
            limbs_disabled: false,
            get_up: false,
        }
    }
}

/// Combines keyboard and touch/on-screen `LimbInput` cleanly so desktop & mobile inputs work seamlessly together.
pub fn merge_limb_inputs(kb: LimbInput, touch: LimbInput) -> LimbInput {
    let mx = (kb.move_dir[0] + touch.move_dir[0]).clamp(-1.0, 1.0);
    let my = (kb.move_dir[1] + touch.move_dir[1]).clamp(-1.0, 1.0);
    let mag = (mx * mx + my * my).sqrt();
    let move_dir = if mag > 1.0 {
        [mx / mag, my / mag]
    } else {
        [mx, my]
    };

    LimbInput {
        move_dir,
        head_turn: (kb.head_turn + touch.head_turn).clamp(-1.0, 1.0),
        torso_pitch: (kb.torso_pitch + touch.torso_pitch).clamp(-1.0, 1.0),
        torso_roll: (kb.torso_roll + touch.torso_roll).clamp(-1.0, 1.0),
        arm_raise: (kb.arm_raise + touch.arm_raise).clamp(-1.0, 1.0),
        arm_tuck: kb.arm_tuck || touch.arm_tuck,
        kick_left: kb.kick_left || touch.kick_left,
        kick_right: kb.kick_right || touch.kick_right,
        push_off: kb.push_off || touch.push_off,
        get_up: kb.get_up || touch.get_up,
    }
}

/// Transforms raw player movement `[right, forward]` (WASD / virtual thumbstick) into world-space
/// `LimbInput::move_dir` (`[world_x, -world_z]`) relative to the camera's horizontal forward direction.
pub fn camera_relative_move_dir(raw_move: [f32; 2], cam_forward: Vec3) -> [f32; 2] {
    let mag_sq = raw_move[0] * raw_move[0] + raw_move[1] * raw_move[1];
    if mag_sq < 1e-6 {
        return [0.0, 0.0];
    }
    let fwd = Vec3::new(cam_forward.x, 0.0, cam_forward.z).normalize_or(Vec3::NEG_Z);
    // Right-handed horizontal right vector: fwd x +Y = (-fwd.z, 0, fwd.x)
    let right = Vec3::new(-fwd.z, 0.0, fwd.x);
    let world = right * raw_move[0] + fwd * raw_move[1];
    let len = world.length();
    let clamp_mag = mag_sq.sqrt().min(1.0);
    let scaled = if len > 1e-5 {
        world * (clamp_mag / len)
    } else {
        Vec3::ZERO
    };
    // ParkourWorld interprets move_dir = [world_x, -world_z]
    [scaled.x, -scaled.z]
}

/// Computes normalized analog joystick output `[right/left, forward/back]` from a pointer offset
/// relative to the joystick center in screen pixels (`+Y` down -> `-Y` forward).
pub fn compute_joystick_dir(delta_px: Vec2, max_radius_px: f32) -> ([f32; 2], Vec2) {
    let r = max_radius_px.max(1.0);
    let dist = delta_px.length();
    let clamped = if dist > r {
        delta_px * (r / dist)
    } else {
        delta_px
    };
    let norm = clamped / r;
    // Deadzone of 12% prevents accidental drift when resting a thumb on the pad
    if norm.length() < 0.12 {
        ([0.0, 0.0], Vec2::ZERO)
    } else {
        // Screen +X = right, screen -Y = up/forward (+move_dir[1])
        ([norm.x.clamp(-1.0, 1.0), (-norm.y).clamp(-1.0, 1.0)], clamped)
    }
}

fn apply_limb_action(input: &mut LimbInput, action: LimbAction) {
    match action {
        LimbAction::HeadLeft => input.head_turn = (input.head_turn - 1.0).clamp(-1.0, 1.0),
        LimbAction::HeadRight => input.head_turn = (input.head_turn + 1.0).clamp(-1.0, 1.0),
        LimbAction::TorsoBend => input.torso_pitch = (input.torso_pitch + 1.0).clamp(-1.0, 1.0),
        LimbAction::TorsoArch => input.torso_pitch = (input.torso_pitch - 1.0).clamp(-1.0, 1.0),
        LimbAction::RollLeft => input.torso_roll = (input.torso_roll - 1.0).clamp(-1.0, 1.0),
        LimbAction::RollRight => input.torso_roll = (input.torso_roll + 1.0).clamp(-1.0, 1.0),
        LimbAction::ArmsUp => input.arm_raise = (input.arm_raise + 1.0).clamp(-1.0, 1.0),
        LimbAction::ArmsPlant => input.arm_raise = (input.arm_raise - 1.0).clamp(-1.0, 1.0),
        LimbAction::KickLeft => input.kick_left = true,
        LimbAction::KickRight => input.kick_right = true,
        LimbAction::TuckWrap => input.arm_tuck = true,
        LimbAction::PushOff => input.push_off = true,
    }
}

pub fn spawn_touch_controls(mut commands: Commands) {
    let initial_state = TouchControlState::default();
    let pad_vis = if initial_state.visible {
        Visibility::Visible
    } else {
        Visibility::Hidden
    };
    commands.insert_resource(initial_state);

    let bg_idle = Color::srgba(0.08, 0.10, 0.12, 0.72);
    let border_ochre = Color::srgba(0.95, 0.68, 0.22, 0.85);
    let border_coral = Color::srgba(0.92, 0.34, 0.22, 0.88);
    let text_light = Color::srgb(0.96, 0.94, 0.88);

    commands
        .spawn((
            Node {
                width: Val::Percent(100.0),
                height: Val::Percent(100.0),
                position_type: PositionType::Absolute,
                ..default()
            },
            TouchControlsRoot,
        ))
        .with_children(|root| {
            spawn_get_up_button(root);

            // Compact quick-action bar tucked cleanly below the top-left Rank pill
            root.spawn((
                Node {
                    position_type: PositionType::Absolute,
                    top: Val::Px(80.0),
                    left: Val::Px(16.0),
                    column_gap: Val::Px(5.0),
                    flex_direction: FlexDirection::Row,
                    align_items: AlignItems::Center,
                    ..default()
                },
                pad_vis,
                TouchPadContainer,
            ))
            .with_children(|bar| {
                let quick_buttons: [(&str, QuickAction, Color); 8] = [
                    ("CORK", QuickAction::DemoCorkscrew, border_ochre),
                    ("CART-FULL", QuickAction::DemoCartFull, border_coral),
                    ("EXP-", QuickAction::ExpDown, border_ochre),
                    ("EXP+", QuickAction::ExpUp, border_ochre),
                    ("INV CAM", QuickAction::ToggleInversionCam, Color::srgba(0.32, 0.90, 0.98, 0.92)),
                    ("RESET", QuickAction::Reset, border_coral),
                    ("?", QuickAction::ToggleHelp, Color::srgba(0.32, 0.90, 0.98, 0.90)),
                    ("PAD", QuickAction::TogglePad, Color::srgba(0.55, 0.72, 0.78, 0.85)),
                ];
                for (label, action, bcol) in quick_buttons {
                    bar.spawn((
                        Node {
                            padding: UiRect::axes(Val::Px(7.0), Val::Px(4.0)),
                            border: UiRect::all(Val::Px(1.5)),
                            justify_content: JustifyContent::Center,
                            align_items: AlignItems::Center,
                            ..default()
                        },
                        BackgroundColor(Color::srgba(0.06, 0.08, 0.11, 0.68)),
                        BorderColor(bcol),
                        BorderRadius::all(Val::Px(5.0)),
                        TouchQuickButton(action),
                    ))
                    .with_children(|btn| {
                        btn.spawn((
                            Text::new(label),
                            TextFont {
                                font_size: 10.5,
                                ..default()
                            },
                            TextColor(text_light),
                        ));
                    });
                }
            });

            // Bottom-left virtual thumbstick (sleek translucent analog joystick)
            root.spawn((
                Node {
                    position_type: PositionType::Absolute,
                    left: Val::Px(20.0),
                    bottom: Val::Px(20.0),
                    width: Val::Px(116.0),
                    height: Val::Px(116.0),
                    border: UiRect::all(Val::Px(2.0)),
                    justify_content: JustifyContent::Center,
                    align_items: AlignItems::Center,
                    ..default()
                },
                BackgroundColor(Color::srgba(0.06, 0.08, 0.11, 0.44)),
                BorderColor(Color::srgba(0.96, 0.72, 0.22, 0.72)),
                BorderRadius::all(Val::Px(58.0)),
                pad_vis,
                TouchPadContainer,
                TouchJoystickBase,
            ))
            .with_children(|stick| {
                stick
                    .spawn((
                        Node {
                            width: Val::Px(48.0),
                            height: Val::Px(48.0),
                            border: UiRect::all(Val::Px(2.0)),
                            justify_content: JustifyContent::Center,
                            align_items: AlignItems::Center,
                            ..default()
                        },
                        BackgroundColor(Color::srgba(0.95, 0.68, 0.22, 0.72)),
                        BorderColor(Color::srgb(0.98, 0.94, 0.84)),
                        BorderRadius::all(Val::Px(24.0)),
                        TouchJoystickKnob,
                    ))
                    .with_children(|knob| {
                        knob.spawn((
                            Text::new("MOVE"),
                            TextFont {
                                font_size: 10.0,
                                ..default()
                            },
                            TextColor(Color::srgb(0.08, 0.09, 0.11)),
                        ));
                    });
            });

            // Bottom-right multi-touch conscious limb pad (sleek translucent 3x4 cluster)
            root.spawn((
                Node {
                    position_type: PositionType::Absolute,
                    right: Val::Px(16.0),
                    bottom: Val::Px(16.0),
                    flex_direction: FlexDirection::Column,
                    row_gap: Val::Px(5.0),
                    ..default()
                },
                pad_vis,
                TouchPadContainer,
            ))
            .with_children(|pad| {
                let rows: [[(&str, LimbAction, Color); 4]; 3] = [
                    [
                        ("HEAD L", LimbAction::HeadLeft, border_ochre),
                        ("HEAD R", LimbAction::HeadRight, border_ochre),
                        ("BEND", LimbAction::TorsoBend, border_ochre),
                        ("ARCH", LimbAction::TorsoArch, border_ochre),
                    ],
                    [
                        ("ROLL L", LimbAction::RollLeft, border_ochre),
                        ("ROLL R", LimbAction::RollRight, border_ochre),
                        ("ARMS UP", LimbAction::ArmsUp, border_coral),
                        ("PLANT", LimbAction::ArmsPlant, border_coral),
                    ],
                    [
                        ("KICK L", LimbAction::KickLeft, border_ochre),
                        ("KICK R", LimbAction::KickRight, border_ochre),
                        ("TUCK", LimbAction::TuckWrap, border_coral),
                        ("PUSH", LimbAction::PushOff, border_coral),
                    ],
                ];

                for row in rows {
                    pad.spawn(Node {
                        flex_direction: FlexDirection::Row,
                        column_gap: Val::Px(5.0),
                        ..default()
                    })
                    .with_children(|rnode| {
                        for (label, action, bcol) in row {
                            rnode
                                .spawn((
                                    Node {
                                        width: Val::Px(60.0),
                                        height: Val::Px(40.0),
                                        border: UiRect::all(Val::Px(1.5)),
                                        justify_content: JustifyContent::Center,
                                        align_items: AlignItems::Center,
                                        ..default()
                                    },
                                    BackgroundColor(bg_idle),
                                    BorderColor(bcol),
                                    BorderRadius::all(Val::Px(7.0)),
                                    TouchLimbButton(action),
                                ))
                                .with_children(|btn| {
                                    btn.spawn((
                                        Text::new(label),
                                        TextFont {
                                            font_size: 11.5,
                                            ..default()
                                        },
                                        TextColor(text_light),
                                    ));
                                });
                        }
                    });
                }
            });
        });
}

fn spawn_get_up_button(root: &mut ChildBuilder) {
    root.spawn((
        Node {
            position_type: PositionType::Absolute,
            bottom: Val::Percent(17.0),
            left: Val::Percent(50.0),
            margin: UiRect::left(Val::Px(-95.0)),
            width: Val::Px(190.0),
            height: Val::Px(58.0),
            border: UiRect::all(Val::Px(2.5)),
            justify_content: JustifyContent::Center,
            align_items: AlignItems::Center,
            ..default()
        },
        BackgroundColor(GET_UP_IDLE),
        BorderColor(Color::srgb(0.98, 0.94, 0.84)),
        BorderRadius::all(Val::Px(12.0)),
        ZIndex(15),
        Visibility::Hidden,
        GetUpButton,
    ))
    .with_children(|btn| {
        btn.spawn((
            Text::new("GET UP  [G]"),
            TextFont {
                font_size: 21.0,
                ..default()
            },
            TextColor(Color::srgb(0.08, 0.09, 0.11)),
        ));
    });
}

const GET_UP_IDLE: Color = Color::srgba(0.95, 0.68, 0.22, 0.94);
const GET_UP_HELD: Color = Color::srgba(1.0, 0.86, 0.52, 1.0);

/// Shows the GET UP button while it works and reads touches and clicks on it.
pub fn update_get_up_button_system(
    touches: Res<Touches>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    windows: Query<&Window>,
    mut state: ResMut<TouchControlState>,
    mut button: Query<
        (&GlobalTransform, &ComputedNode, &mut Visibility, &mut BackgroundColor),
        With<GetUpButton>,
    >,
) {
    state.get_up = false;
    let Ok((gtf, computed, mut vis, mut bg)) = button.get_single_mut() else {
        return;
    };
    if !state.can_get_up {
        *vis = Visibility::Hidden;
        return;
    }
    *vis = Visibility::Visible;
    let window = windows.get_single().ok();
    let scale = window.map_or(1.0, |w| w.scale_factor());
    let clicked = window
        .and_then(|w| w.cursor_position())
        .filter(|_| mouse_buttons.pressed(MouseButton::Left));
    state.get_up = touches
        .iter()
        .map(|t| t.position())
        .chain(clicked)
        .any(|p| point_in_node(p * scale, gtf, computed));
    bg.0 = if state.get_up { GET_UP_HELD } else { GET_UP_IDLE };
}

fn point_in_node(pos: Vec2, gtf: &GlobalTransform, computed: &ComputedNode) -> bool {
    let center = gtf.translation().truncate();
    let half = computed.size() * 0.5;
    (pos.x - center.x).abs() <= half.x && (pos.y - center.y).abs() <= half.y
}

/// Multi-touch + mouse hit-testing system for the virtual movement joystick, limb control buttons,
/// and quick demo bar. Supports holding multiple limb buttons + joystick simultaneously on mobile.
pub fn update_touch_controls_system(
    keys: Res<ButtonInput<KeyCode>>,
    touches: Res<Touches>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    windows: Query<&Window>,
    hud_state: Res<crate::hud::HudState>,
    mut state: ResMut<TouchControlState>,
    mut containers: Query<&mut Visibility, (With<TouchPadContainer>, Without<crate::hud::DesktopControlsLegend>)>,
    mut desktop_legends: Query<&mut Visibility, (With<crate::hud::DesktopControlsLegend>, Without<TouchPadContainer>)>,
    joystick_base_q: Query<(&GlobalTransform, &ComputedNode), With<TouchJoystickBase>>,
    mut joystick_knob_q: Query<&mut Node, With<TouchJoystickKnob>>,
    mut limb_btns: Query<(
        &TouchLimbButton,
        &GlobalTransform,
        &ComputedNode,
        &mut BackgroundColor,
    ), Without<TouchQuickButton>>,
    mut quick_btns: Query<(
        &TouchQuickButton,
        &GlobalTransform,
        &ComputedNode,
        &mut BackgroundColor,
    ), Without<TouchLimbButton>>,
) {
    // Allow toggling touch overlay with [T] on desktop, or automatically reveal on first touch!
    if keys.just_pressed(KeyCode::KeyT) {
        state.visible = !state.visible;
    }
    if touches.any_just_pressed() && !state.visible {
        state.visible = true;
    }

    let target_vis = if state.visible {
        Visibility::Visible
    } else {
        Visibility::Hidden
    };
    let legend_vis = if state.visible {
        Visibility::Hidden
    } else {
        Visibility::Visible
    };
    for mut vis in &mut containers {
        *vis = target_vis;
    }
    for mut vis in &mut desktop_legends {
        *vis = legend_vis;
    }

    state.limb_input = LimbInput::default();
    state.pending_action = None;

    if !state.visible {
        state.stick_touch_id = None;
        state.stick_mouse_active = false;
        return;
    }

    let scale_factor = windows
        .get_single()
        .map(|w| w.scale_factor())
        .unwrap_or(1.0);
    let cursor_phys = windows
        .get_single()
        .ok()
        .and_then(|w| w.cursor_position())
        .map(|p| p * scale_factor);

    // Collect all currently active pointer positions in physical pixels (matching Bevy 0.15 UI GlobalTransform)
    let mut active_points: Vec<(Option<u64>, Vec2, bool)> = Vec::new();
    for touch in touches.iter() {
        let pos = touch.position() * scale_factor;
        let just_pressed = touches.just_pressed(touch.id());
        active_points.push((Some(touch.id()), pos, just_pressed));
    }
    if let Some(cpos) = cursor_phys {
        if mouse_buttons.pressed(MouseButton::Left) {
            active_points.push((None, cpos, mouse_buttons.just_pressed(MouseButton::Left)));
        }
    }

    // 1. Virtual Left Thumbstick (dedicated finger tracking so thumb can drag freely)
    if let Ok((base_gtf, base_node)) = joystick_base_q.get_single() {
        let base_center = base_gtf.translation().truncate();
        let max_radius = (base_node.size().x * 0.42).max(20.0);

        // Release stick if tracked touch ended
        if let Some(tid) = state.stick_touch_id {
            if touches.get_pressed(tid).is_none() {
                state.stick_touch_id = None;
            }
        }
        if !mouse_buttons.pressed(MouseButton::Left) {
            state.stick_mouse_active = false;
        }

        // Claim stick if a new touch or click starts inside the joystick ring
        if state.stick_touch_id.is_none() && !state.stick_mouse_active {
            for &(tid_opt, pos, just_pressed) in &active_points {
                if just_pressed && (pos - base_center).length() <= max_radius * 1.45 {
                    if let Some(tid) = tid_opt {
                        state.stick_touch_id = Some(tid);
                    } else {
                        state.stick_mouse_active = true;
                    }
                    break;
                }
            }
        }

        let stick_pos = if let Some(tid) = state.stick_touch_id {
            touches.get_pressed(tid).map(|t| t.position() * scale_factor)
        } else if state.stick_mouse_active {
            cursor_phys
        } else {
            None
        };

        let (move_dir, knob_px) = if let Some(p) = stick_pos {
            compute_joystick_dir(p - base_center, max_radius)
        } else {
            ([0.0, 0.0], Vec2::ZERO)
        };
        state.limb_input.move_dir = move_dir;

        if let Ok(mut knob_node) = joystick_knob_q.get_single_mut() {
            // Convert physical pixel offset back to logical CSS px for UI margin
            let logical = knob_px / scale_factor.max(0.01);
            knob_node.left = Val::Px(logical.x);
            knob_node.top = Val::Px(logical.y);
        }
    }

    // 2. Multi-Touch Limb Control Buttons
    let bg_idle = Color::srgba(0.08, 0.10, 0.12, 0.72);
    let bg_active = Color::srgba(0.95, 0.52, 0.16, 0.90);

    for (btn, gtf, computed, mut bg) in &mut limb_btns {
        let mut pressed = false;
        for &(tid_opt, pos, _) in &active_points {
            // Ignore the finger currently dragging the left thumbstick
            if tid_opt.is_some() && tid_opt == state.stick_touch_id {
                continue;
            }
            if point_in_node(pos, gtf, computed) {
                pressed = true;
                break;
            }
        }
        if state.limbs_disabled {
            // Greyed out during a fall: only GET UP works.
            *bg = BackgroundColor(Color::srgba(0.08, 0.10, 0.12, 0.28));
        } else if pressed {
            apply_limb_action(&mut state.limb_input, btn.0);
            *bg = BackgroundColor(bg_active);
        } else {
            *bg = BackgroundColor(bg_idle);
        }
    }

    // 3. Quick-Action Top Bar (Corkscrew, Cart-Full, EXP +/-, INV CAM, Reset, Toggle Pad)
    let bg_toggle_on = Color::srgba(0.14, 0.52, 0.64, 0.90);
    for (btn, gtf, computed, mut bg) in &mut quick_btns {
        let mut hit_now = false;
        let mut held = false;
        for &(_, pos, just_pressed) in &active_points {
            if point_in_node(pos, gtf, computed) {
                held = true;
                if just_pressed {
                    hit_now = true;
                }
            }
        }
        let is_on = btn.0 == QuickAction::ToggleInversionCam && hud_state.follow_inversion;
        *bg = BackgroundColor(if held {
            bg_active
        } else if is_on {
            bg_toggle_on
        } else {
            bg_idle
        });
        if hit_now {
            if btn.0 == QuickAction::TogglePad {
                state.visible = !state.visible;
            } else {
                state.pending_action = Some(btn.0);
            }
        }
    }
}
