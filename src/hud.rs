use bevy::prelude::*;

use crate::{
    falling::FallPhase,
    physics::{LimbInput, PhysicsTelemetry},
    tricks::{StyleGrade, TrickDetector, TrickPhase},
};

/// Toggleable UI state for the clean Pilot-Launch HUD.
#[derive(Resource, Default)]
pub struct HudState {
    /// Shows the graphic-novel Trickbook & Controls reference drawer (`[H]` or `?` button).
    pub show_trickbook: bool,
    /// Shows the compact engineering physics telemetry readout (`[F3]`). Hidden by default for clean visuals.
    pub show_debug_telemetry: bool,
    /// Whether the head-orbit camera rolls/inverts upside-down with the character's head (`[V]` / `INV CAM`).
    pub follow_inversion: bool,
}

#[derive(Component)]
pub struct RankLabelText;

#[derive(Component)]
pub struct XpBarFill;

#[derive(Component)]
pub struct FocusLabelText;

#[derive(Component)]
pub struct ScoreText;

#[derive(Component)]
pub struct ComboBadge;

#[derive(Component)]
pub struct ComboText;

#[derive(Component)]
pub struct ComboTimerFill;

#[derive(Component)]
pub struct CalloutBanner;

#[derive(Component)]
pub struct CalloutTitleText;

#[derive(Component)]
pub struct CalloutSubText;

#[derive(Component)]
pub struct FlowHintPill;

#[derive(Component)]
pub struct FlowHintText;

#[derive(Component)]
pub struct TrickbookModal;

#[derive(Component)]
pub struct DebugTelemetryPanel;

#[derive(Component)]
pub struct DebugTelemetryText;

#[derive(Component)]
pub struct SlowMoBorder;

/// Kept for touch_controls visibility compatibility (hides desktop keyboard hint strip when touch pad is active).
#[derive(Component)]
pub struct DesktopControlsLegend;

/// Clickable HUD toggle button for the head-inversion-following camera (`[V]`).
#[derive(Component)]
pub struct InversionCamToggleBtn;

#[derive(Component)]
pub struct InversionCamText;

pub fn spawn_hud(mut commands: Commands) {
    commands.insert_resource(HudState::default());

    let glass_dark = Color::srgba(0.06, 0.08, 0.11, 0.46);
    let glass_deep = Color::srgba(0.05, 0.07, 0.10, 0.72);
    let ochre = Color::srgb(0.96, 0.72, 0.22);
    let coral = Color::srgb(0.94, 0.34, 0.22);
    let cream = Color::srgb(0.96, 0.94, 0.89);
    let muted = Color::srgb(0.74, 0.77, 0.80);

    // 1. Dynamic warm golden-amber slow-motion focus frame (invisible during normal motion)
    commands.spawn((
        Node {
            position_type: PositionType::Absolute,
            left: Val::Px(0.0),
            right: Val::Px(0.0),
            top: Val::Px(0.0),
            bottom: Val::Px(0.0),
            border: UiRect::all(Val::Px(0.0)),
            ..default()
        },
        BorderColor(Color::srgba(0.96, 0.72, 0.22, 0.0)),
        SlowMoBorder,
    ));

    // 2. Top-Left Compact Rank, XP Progress Bar & Flow Slow-Mo Pill
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                left: Val::Px(16.0),
                top: Val::Px(14.0),
                width: Val::Px(256.0),
                padding: UiRect::axes(Val::Px(12.0), Val::Px(8.0)),
                border: UiRect::left(Val::Px(4.0)),
                flex_direction: FlexDirection::Column,
                row_gap: Val::Px(4.0),
                ..default()
            },
            BackgroundColor(glass_dark),
            BorderColor(ochre),
            BorderRadius::all(Val::Px(6.0)),
        ))
        .with_children(|p| {
            p.spawn((
                Text::new("LV.3 STREET ACE | XP 55"),
                TextFont {
                    font_size: 12.5,
                    ..default()
                },
                TextColor(ochre),
                RankLabelText,
            ));

            // Sleek XP progress bar track + fill
            p.spawn((
                Node {
                    width: Val::Percent(100.0),
                    height: Val::Px(5.0),
                    ..default()
                },
                BackgroundColor(Color::srgba(1.0, 1.0, 1.0, 0.14)),
                BorderRadius::all(Val::Px(3.0)),
            ))
            .with_children(|track| {
                track.spawn((
                    Node {
                        width: Val::Percent(55.0),
                        height: Val::Percent(100.0),
                        ..default()
                    },
                    BackgroundColor(ochre),
                    BorderRadius::all(Val::Px(3.0)),
                    XpBarFill,
                ));
            });

            p.spawn((
                Text::new("FLOW READY | SLOW-MO 0.39x"),
                TextFont {
                    font_size: 11.0,
                    ..default()
                },
                TextColor(cream),
                FocusLabelText,
            ));
        });

    // 3. Top-Right Compact Score & Live Combo Multiplier Pill
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                right: Val::Px(16.0),
                top: Val::Px(14.0),
                width: Val::Px(192.0),
                padding: UiRect::axes(Val::Px(12.0), Val::Px(8.0)),
                border: UiRect::right(Val::Px(4.0)),
                flex_direction: FlexDirection::Column,
                align_items: AlignItems::FlexEnd,
                row_gap: Val::Px(4.0),
                ..default()
            },
            BackgroundColor(glass_dark),
            BorderColor(coral),
            BorderRadius::all(Val::Px(6.0)),
        ))
        .with_children(|p| {
            p.spawn((
                Text::new("0 PTS"),
                TextFont {
                    font_size: 16.0,
                    ..default()
                },
                TextColor(cream),
                ScoreText,
            ));

            // Combo multiplier pill + live flow window bar (hidden when combo == 0)
            p.spawn((
                Node {
                    width: Val::Percent(100.0),
                    flex_direction: FlexDirection::Column,
                    align_items: AlignItems::FlexEnd,
                    row_gap: Val::Px(3.0),
                    ..default()
                },
                Visibility::Hidden,
                ComboBadge,
            ))
            .with_children(|cb| {
                cb.spawn((
                    Text::new("x2 COMBO | +2800"),
                    TextFont {
                        font_size: 12.0,
                        ..default()
                    },
                    TextColor(ochre),
                    ComboText,
                ));
                cb.spawn((
                    Node {
                        width: Val::Percent(100.0),
                        height: Val::Px(4.0),
                        ..default()
                    },
                    BackgroundColor(Color::srgba(1.0, 1.0, 1.0, 0.14)),
                    BorderRadius::all(Val::Px(2.0)),
                ))
                .with_children(|track| {
                    track.spawn((
                        Node {
                            width: Val::Percent(100.0),
                            height: Val::Percent(100.0),
                            ..default()
                        },
                        BackgroundColor(coral),
                        BorderRadius::all(Val::Px(2.0)),
                        ComboTimerFill,
                    ));
                });
            });
            // Clickable Inversion-Following Camera toggle (also bound to [V] and touch INV CAM)
            p.spawn((
                Button,
                Node {
                    margin: UiRect::top(Val::Px(3.0)),
                    padding: UiRect::axes(Val::Px(8.0), Val::Px(3.0)),
                    border: UiRect::all(Val::Px(1.5)),
                    justify_content: JustifyContent::Center,
                    align_items: AlignItems::Center,
                    ..default()
                },
                BackgroundColor(Color::srgba(0.06, 0.08, 0.11, 0.72)),
                BorderColor(Color::srgba(0.45, 0.65, 0.72, 0.75)),
                BorderRadius::all(Val::Px(5.0)),
                InversionCamToggleBtn,
            ))
            .with_children(|btn| {
                btn.spawn((
                    Text::new("INV CAM: OFF [V]"),
                    TextFont {
                        font_size: 10.0,
                        ..default()
                    },
                    TextColor(muted),
                    InversionCamText,
                ));
            });
        });

    // 4. Top-Center Dynamic Animated Trick Callout Banner (ONLY visible mid-trick or on landing!)
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                top: Val::Px(14.0),
                left: Val::Percent(50.0),
                margin: UiRect::left(Val::Px(-166.0)),
                width: Val::Px(332.0),
                padding: UiRect::axes(Val::Px(12.0), Val::Px(7.0)),
                border: UiRect::all(Val::Px(2.0)),
                flex_direction: FlexDirection::Column,
                align_items: AlignItems::Center,
                row_gap: Val::Px(2.0),
                ..default()
            },
            BackgroundColor(glass_deep),
            BorderColor(ochre),
            BorderRadius::all(Val::Px(8.0)),
            ZIndex(10),
            Visibility::Hidden,
            CalloutBanner,
        ))
        .with_children(|p| {
            p.spawn((
                Text::new("CORKSCREW!"),
                TextFont {
                    font_size: 15.5,
                    ..default()
                },
                TextColor(ochre),
                CalloutTitleText,
            ));
            p.spawn((
                Text::new("+1850 PTS | FLIP 360 deg | TWIST 410 deg"),
                TextFont {
                    font_size: 10.5,
                    ..default()
                },
                TextColor(cream),
                CalloutSubText,
            ));
        });

    // 5. Bottom-Center Compact Contextual Body-Flow Coaching Pill
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                bottom: Val::Px(14.0),
                left: Val::Percent(50.0),
                margin: UiRect::left(Val::Px(-345.0)),
                width: Val::Px(690.0),
                padding: UiRect::axes(Val::Px(14.0), Val::Px(6.0)),
                border: UiRect::all(Val::Px(1.5)),
                justify_content: JustifyContent::Center,
                align_items: AlignItems::Center,
                ..default()
            },
            BackgroundColor(glass_dark),
            BorderColor(Color::srgba(0.96, 0.72, 0.22, 0.55)),
            BorderRadius::all(Val::Px(20.0)),
            DesktopControlsLegend,
            FlowHintPill,
        ))
        .with_children(|p| {
            p.spawn((
                Text::new(
                    "[WASD] Cam-Move | [Q/E] Head-Pan | [Space] Jump | [V] Inv Cam | [C] Preset | [H] Help",
                ),
                TextFont {
                    font_size: 11.0,
                    ..default()
                },
                TextColor(cream),
                FlowHintText,
            ));
        });

    // 6. Collapsible Graphic-Novel Trickbook & Limb Controls Drawer (Toggle with [H] or ? button)
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                top: Val::Px(16.0),
                left: Val::Percent(50.0),
                margin: UiRect::left(Val::Px(-285.0)),
                width: Val::Px(570.0),
                padding: UiRect::all(Val::Px(13.0)),
                border: UiRect::all(Val::Px(2.0)),
                flex_direction: FlexDirection::Column,
                row_gap: Val::Px(5.0),
                ..default()
            },
            BackgroundColor(Color::srgba(0.04, 0.06, 0.09, 0.94)),
            BorderColor(ochre),
            BorderRadius::all(Val::Px(10.0)),
            ZIndex(25),
            Visibility::Hidden,
            TrickbookModal,
        ))
        .with_children(|p| {
            p.spawn((
                Text::new("TRICKBOOK // PURE PHYSICS BODY CONTROLS  ([H] or [?] to close)"),
                TextFont {
                    font_size: 13.0,
                    ..default()
                },
                TextColor(ochre),
            ));
            p.spawn((
                Text::new(
                    "NO SINGLE-BUTTON TRICKS - Move individual body parts; physics creates every trick!\n\
                     Landing tricks earns Experience XP and deepens your Slow-Motion mastery.",
                ),
                TextFont {
                    font_size: 10.5,
                    ..default()
                },
                TextColor(muted),
            ));
            p.spawn((
                Text::new(
                    "BODY CONTROLS:\n\
                     [W/A/S/D] Camera-Relative Move   [Space] Push Off (Jump / Vault / Wall-Kick)\n\
                     [Q / E] Turn Head (+Cam Pan)     [I / K] Torso Bend / Arch   [J / L] Torso Roll\n\
                     [U / O] Arms Up / Plant          [Shift] Tuck & Wrap         [1 / 2] Kick L / R Leg\n\
                     [G] Get Up (after a fall)\n\
                     [Mouse Drag] Head-Orbit Cam      [V] Inversion Cam Toggle    [C] Preset  [F3] Telemetry",
                ),
                TextFont {
                    font_size: 10.5,
                    ..default()
                },
                TextColor(cream),
            ));
            p.spawn((
                Text::new(
                    "TRICK RECIPES (Combine timing & momentum):\n\
                     - CORKSCREW:     Run [W] -> Kick [2] + Arch [K]/[U] + [Space] -> [Shift + Q]\n\
                     - CART-FULL:     Run [W] -> Plant [O + J/L] -> Push [Space] -> [Shift + Q]\n\
                     - BACKFLIP:      [K] + [U] + [Space] together -> Tuck [Shift]\n\
                     - FRONTFLIP:     Run [W] -> [I] + [Space] together -> Tuck [Shift]\n\
                     - SIDEFLIP:      Run [W] -> [J/L] + [Space] together -> Tuck [Shift]\n\
                     - B-TWIST:       Run [W] -> Dip [I] + Head [Q/E] + [Space] -> Wrap [Shift + Q/E]\n\
                     - WALL-KICK FLIP:Jump at Wall -> [Space + K/Q] -> Tuck [Shift]\n\
                     - SPEED VAULT:   Sprint at Crate or Gold Rail -> Hold [O] + [Space]",
                ),
                TextFont {
                    font_size: 10.2,
                    ..default()
                },
                TextColor(Color::srgb(0.98, 0.88, 0.66)),
            ));
        });

    // 7. Toggleable Engineering Telemetry Box ([F3] - hidden by default for clean AAA game view!)
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                right: Val::Px(16.0),
                bottom: Val::Px(54.0),
                padding: UiRect::all(Val::Px(9.0)),
                border: UiRect::all(Val::Px(1.5)),
                ..default()
            },
            BackgroundColor(glass_deep),
            BorderColor(Color::srgba(0.45, 0.78, 0.86, 0.75)),
            BorderRadius::all(Val::Px(6.0)),
            Visibility::Hidden,
            DebugTelemetryPanel,
        ))
        .with_children(|p| {
            p.spawn((
                Text::new("TELEMETRY [F3]"),
                TextFont {
                    font_size: 11.0,
                    ..default()
                },
                TextColor(Color::srgb(0.75, 0.92, 0.96)),
                DebugTelemetryText,
            ));
        });
}

use bevy::ecs::system::SystemParam;

#[derive(SystemParam)]
pub struct HudQueries<'w, 's> {
    pub texts: ParamSet<
        'w,
        's,
        (
            Query<'w, 's, &'static mut Text, With<RankLabelText>>,
            Query<'w, 's, (&'static mut Text, &'static mut TextColor), With<FocusLabelText>>,
            Query<'w, 's, &'static mut Text, With<ScoreText>>,
            Query<'w, 's, &'static mut Text, With<ComboText>>,
            Query<'w, 's, (&'static mut Text, &'static mut TextColor), With<CalloutTitleText>>,
            Query<'w, 's, &'static mut Text, With<CalloutSubText>>,
            Query<'w, 's, &'static mut Text, With<FlowHintText>>,
            Query<'w, 's, &'static mut Text, With<DebugTelemetryText>>,
        ),
    >,
    pub panels: ParamSet<
        'w,
        's,
        (
            Query<'w, 's, &'static mut Visibility, With<ComboBadge>>,
            Query<'w, 's, (&'static mut Visibility, &'static mut BorderColor), With<CalloutBanner>>,
            Query<'w, 's, &'static mut Visibility, With<TrickbookModal>>,
            Query<'w, 's, &'static mut Visibility, With<DebugTelemetryPanel>>,
        ),
    >,
    pub bars: ParamSet<
        'w,
        's,
        (
            Query<'w, 's, &'static mut Node, With<XpBarFill>>,
            Query<'w, 's, &'static mut Node, With<ComboTimerFill>>,
            Query<
                'w,
                's,
                (&'static mut Node, &'static mut BorderColor),
                (With<SlowMoBorder>, Without<CalloutBanner>, Without<InversionCamToggleBtn>),
            >,
            Query<
                'w,
                's,
                (&'static mut BackgroundColor, &'static mut BorderColor),
                (With<InversionCamToggleBtn>, Without<CalloutBanner>, Without<SlowMoBorder>),
            >,
        ),
    >,
    pub inv_cam_text: Query<
        'w,
        's,
        (&'static mut Text, &'static mut TextColor),
        (
            With<InversionCamText>,
            Without<RankLabelText>,
            Without<FocusLabelText>,
            Without<ScoreText>,
            Without<ComboText>,
            Without<CalloutTitleText>,
            Without<CalloutSubText>,
            Without<FlowHintText>,
            Without<DebugTelemetryText>,
        ),
    >,
}

pub fn update_hud(
    detector: &TrickDetector,
    telem: &PhysicsTelemetry,
    input: &LimbInput,
    hud_state: &HudState,
    mode_label: &str,
    mut q: HudQueries,
) {
    // 1. Top-Left Rank, XP Bar & Focus Slow-Mo
    let (lv, title) = detector.rank_info();
    if let Ok(mut text) = q.texts.p0().get_single_mut() {
        **text = format!("LV.{lv} {title} | XP {:.0}", detector.experience);
    }
    if let Ok(mut bar) = q.bars.p0().get_single_mut() {
        bar.width = Val::Percent(detector.experience.clamp(2.0, 100.0));
    }
    if let Ok((mut text, mut col)) = q.texts.p1().get_single_mut() {
        let target_sm = TrickDetector::slowmo_scale_for_experience(detector.experience);
        if detector.is_mid_trick() {
            **text = format!("SLOW-MO ACTIVE | {:.2}x", detector.time_scale);
            col.0 = Color::srgb(0.98, 0.78, 0.28);
        } else {
            **text = format!("FLOW READY | SLOW-MO {:.2}x", target_sm);
            col.0 = Color::srgb(0.86, 0.88, 0.85);
        }
    }

    // 2. Top-Right Score, Live Combo Multiplier & Inversion-Camera Toggle Pill
    if let Ok(mut text) = q.texts.p2().get_single_mut() {
        **text = format!("{} PTS", detector.total_score);
    }
    if let Ok((mut bg, mut border)) = q.bars.p3().get_single_mut() {
        if hud_state.follow_inversion {
            bg.0 = Color::srgba(0.10, 0.44, 0.56, 0.88);
            border.0 = Color::srgba(0.32, 0.92, 1.0, 0.96);
        } else {
            bg.0 = Color::srgba(0.06, 0.08, 0.11, 0.72);
            border.0 = Color::srgba(0.45, 0.65, 0.72, 0.65);
        }
    }
    if let Ok((mut text, mut col)) = q.inv_cam_text.get_single_mut() {
        if hud_state.follow_inversion {
            **text = "INV CAM: ON [V]".to_string();
            col.0 = Color::srgb(0.96, 0.98, 1.0);
        } else {
            **text = "INV CAM: OFF [V]".to_string();
            col.0 = Color::srgb(0.74, 0.78, 0.82);
        }
    }
    if let Ok(mut vis) = q.panels.p0().get_single_mut() {
        *vis = if detector.combo_count > 0 {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
    }
    if detector.combo_count > 0 {
        if let Ok(mut text) = q.texts.p3().get_single_mut() {
            **text = format!("x{} COMBO | +{}", detector.combo_count, detector.combo_score);
        }
        if let Ok(mut fill) = q.bars.p1().get_single_mut() {
            let pct = ((detector.combo_timer / 4.0) * 100.0).clamp(0.0, 100.0);
            fill.width = Val::Percent(pct);
        }
    }

    // 3. Top-Center Dynamic Trick Callout Banner (mid-trick live arc OR landed trick celebration!)
    if detector.is_mid_trick() {
        if let Ok((mut vis, mut border)) = q.panels.p1().get_single_mut() {
            *vis = Visibility::Visible;
            border.0 = Color::srgb(0.96, 0.72, 0.22);
        }
        let label = match detector.phase {
            TrickPhase::HandPlantEntry => "HAND-PLANT SLOW-MO",
            TrickPhase::AirborneTrick => "MID-AIR FLOW",
            TrickPhase::Normal => "",
        };
        if let Ok((mut t, mut c)) = q.texts.p4().get_single_mut() {
            **t = format!("{label}  {:.2}x", detector.time_scale);
            c.0 = Color::srgb(0.98, 0.78, 0.28);
        }
        if let Ok(mut s) = q.texts.p5().get_single_mut() {
            **s = format!(
                "FLIP {:.0} deg  |  TWIST {:.0} deg  |  ALT {:.1}m",
                detector.flip_deg,
                detector.twist_deg,
                telem.height_above_ground
            );
        }
    } else if detector.callout_timer > 0.0 {
        if let Some(last) = &detector.last_completed {
            let grade_color = match last.grade {
                StyleGrade::S => Color::srgb(0.32, 0.92, 1.0),
                StyleGrade::A => Color::srgb(0.98, 0.76, 0.24),
                StyleGrade::B => Color::srgb(0.94, 0.42, 0.24),
                StyleGrade::C => Color::srgb(0.86, 0.88, 0.85),
            };
            if let Ok((mut vis, mut border)) = q.panels.p1().get_single_mut() {
                *vis = Visibility::Visible;
                border.0 = grade_color;
            }
            if let Ok((mut t, mut c)) = q.texts.p4().get_single_mut() {
                **t = format!("{}  -  {}!", last.grade.label(), last.trick.display_name());
                c.0 = grade_color;
            }
            if let Ok(mut s) = q.texts.p5().get_single_mut() {
                let combo_str = if last.combo_index > 1 {
                    format!(" | x{} COMBO", last.combo_index)
                } else {
                    String::new()
                };
                **s = format!(
                    "+{} PTS{} | FLIP {:.0} deg | TWIST {:.0} deg",
                    last.points, combo_str, last.flip_deg, last.twist_deg
                );
            }
        }
    } else if let Ok((mut vis, _)) = q.panels.p1().get_single_mut() {
        *vis = Visibility::Hidden;
    }

    // 4. Contextual Body-Flow Coaching Pill
    if let Ok(mut text) = q.texts.p6().get_single_mut() {
        let hint = if telem.can_get_up {
            "DOWN  ->  Press [G] to GET UP".to_string()
        } else if telem.fall_phase == FallPhase::Bracing {
            "FALLING!  Instinct has taken over".to_string()
        } else if telem.fall_phase == FallPhase::Recovering {
            "SHAKY LANDING!  Fighting for balance".to_string()
        } else if telem.fall_phase == FallPhase::Limp {
            "DOWN  ->  Catching your breath...".to_string()
        } else if telem.fall_phase == FallPhase::GettingUp {
            "GETTING UP...".to_string()
        } else if detector.phase == TrickPhase::HandPlantEntry {
            "HAND-PLANT!  ->  Push [Space]  ->  Wrap [Shift + Q/E] for CART-FULL".to_string()
        } else if detector.phase == TrickPhase::AirborneTrick {
            if input.arm_tuck {
                "WRAPPED!  Release [Shift] before touchdown to open & stick landing".to_string()
            } else {
                "MID-AIR!  Hold [Shift] Tuck + [Q/E] Twist to accelerate spin".to_string()
            }
        } else if telem.obstacle_vault_ready {
            "OBSTACLE AHEAD  ->  Hold [O] Plant + [Space] for SPEED VAULT!".to_string()
        } else if telem.on_ramp {
            "KICKER RAMP  ->  Press [Space] + [K/I/J/L] at lip for BIG AIR FLIP!".to_string()
        } else if telem.wall_contact && !telem.feet_grounded {
            "WALL CONTACT  ->  Tap [Space] (+ [K/Q]) for WALL-KICK FLIP!".to_string()
        } else if telem.swing_momentum > 0.30 && telem.feet_grounded {
            "SWING SET READY  ->  [Space] Launch  ->  [Shift + Q] CORKSCREW!".to_string()
        } else {
            let inv_str = if hud_state.follow_inversion { "ON" } else { "OFF" };
            format!(
                "[WASD] Cam-Move | [Q/E] Head-Pan | [Space] Jump | [V] Inv Cam:{inv_str} | [C] Cam | [H] Help"
            )
        };
        **text = hint;
    }

    // 5. Collapsible Trickbook & Optional Engineering Telemetry
    if let Ok(mut vis) = q.panels.p2().get_single_mut() {
        *vis = if hud_state.show_trickbook {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
    }
    if let Ok(mut vis) = q.panels.p3().get_single_mut() {
        *vis = if hud_state.show_debug_telemetry {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
    }
    if hud_state.show_debug_telemetry {
        if let Ok(mut text) = q.texts.p7().get_single_mut() {
            **text = format!(
                "MODE: {mode_label}\n\
                 FLIP: {:5.1} deg  TWIST: {:5.1} deg  SPEED: {:.2}m/s\n\
                 FEET: {}  HANDS: {}  RAMP: {}  WALL: {}\n\
                 Y: {:.2}m (SURF {:.2}m)  UP: {:+.2}  HEAD: {:+.2}",
                detector.flip_deg,
                detector.twist_deg,
                telem.speed_horiz,
                if telem.feet_grounded { "GND" } else { "AIR" },
                if telem.hands_grounded { "PLT" } else { "FREE" },
                if telem.on_ramp { "YES" } else { "NO" },
                if telem.wall_contact { "YES" } else { "NO" },
                telem.pelvis_pos[1],
                telem.ground_y,
                telem.torso_up_dot,
                telem.head_up_dot
            );
        }
    }

    // 6. Sleek subtle slow-motion focus rim (never obscures the action!)
    if let Ok((mut node, mut border)) = q.bars.p2().get_single_mut() {
        if detector.is_mid_trick() {
            let intensity = ((1.0 - detector.time_scale) / 0.85).clamp(0.15, 1.0);
            node.border = UiRect::all(Val::Px(2.0 + intensity * 2.5));
            border.0 = Color::srgba(0.96, 0.76, 0.28, 0.22 + intensity * 0.30);
        } else {
            node.border = UiRect::all(Val::Px(0.0));
            border.0 = Color::srgba(0.96, 0.76, 0.28, 0.0);
        }
    }
}
