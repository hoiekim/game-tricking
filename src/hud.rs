use bevy::{
    ecs::system::SystemParam,
    prelude::*,
    render::{
        render_asset::RenderAssetUsages,
        render_resource::{Extent3d, TextureDimension, TextureFormat},
    },
};

use crate::{
    falling::FallPhase,
    physics::{LimbInput, PhysicsTelemetry},
    tricks::{StyleGrade, TrickDetector, TrickPhase},
};

/// Actions triggered by buttons inside the Config modal.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConfigAction {
    ToggleSfx,
    ToggleInversionCam,
    ToggleTouchPad,
    ToggleTelemetry,
    CycleCameraPreset,
    ToggleHelp,
    UiButtonsDown,
    UiButtonsUp,
    DemoCorkscrew,
    DemoCartFull,
    ExpDown,
    ExpUp,
    Reset,
    CloseModal,
}

/// Toggleable UI state for the clean Pilot-Launch HUD.
#[derive(Resource)]
pub struct HudState {
    /// Shows the graphic-novel Trickbook & Controls reference drawer (`[H]` or Config -> Trickbook).
    pub show_trickbook: bool,
    /// Shows the compact engineering physics telemetry readout (`[F3]`). Hidden by default for clean visuals.
    pub show_debug_telemetry: bool,
    /// Whether the head-orbit camera rolls/inverts upside-down with the character's head (`[V]` / Config).
    pub follow_inversion: bool,
    /// Shows the Config modal opened by clicking the top-left cog icon button.
    pub show_config_modal: bool,
    /// Whether procedural Web Audio SFX is muted (`[M]` / Config -> SFX).
    pub sfx_muted: bool,
    /// Active camera preset index (`0..3`) mirrored for display inside the Config modal.
    pub camera_preset: usize,
    /// Active touch-pad visibility mirrored for display inside the Config modal.
    pub touch_pad_visible: bool,
    /// Independent UI button size multiplier (`0.70..=1.50`, default `1.0`), decoupled from screen/HUD `UiScale`.
    pub ui_button_scale: f32,
    /// Single-frame action queued by clicking a button inside the Config modal.
    pub pending_config_action: Option<ConfigAction>,
    /// True while the Config modal is open or the pointer hovers the cog button (blocks camera drag).
    pub pointer_over_ui: bool,
    /// Temporary banner `(message, remaining_seconds)` for live custom `.trick` triggers & landings.
    pub custom_trick_banner: Option<(String, f32)>,
    /// EMA-smoothed wall-clock frame time (ms) for F3 FPS telemetry readout.
    pub smoothed_frame_ms: f32,
}

impl Default for HudState {
    fn default() -> Self {
        Self {
            show_trickbook: false,
            show_debug_telemetry: false,
            follow_inversion: false,
            show_config_modal: false,
            sfx_muted: false,
            camera_preset: 0,
            touch_pad_visible: false,
            ui_button_scale: 1.0,
            pending_config_action: None,
            pointer_over_ui: false,
            custom_trick_banner: None,
            smoothed_frame_ms: 0.0,
        }
    }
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

/// Always-visible cog icon button in the top-left corner that opens the Config modal.
#[derive(Component)]
pub struct ConfigToggleBtn;

#[derive(Component)]
pub struct ConfigToggleIcon;

/// Full-screen translucent scrim that centers and hosts the Config modal.
#[derive(Component)]
pub struct ConfigModalBackdrop;

/// Inner card of the Config modal (taps outside this card close the modal).
#[derive(Component)]
pub struct ConfigModalCard;

/// Interactive button inside the Config modal.
#[derive(Component)]
pub struct ConfigActionButton(pub ConfigAction);

/// Dynamic text label inside a Config modal button.
#[derive(Component)]
pub struct ConfigActionLabel(pub ConfigAction);

/// Generates a crisp 64×64 anti-aliased white SDF cog/gear icon texture (tinted via `ImageNode::color`).
fn make_cog_icon_image() -> Image {
    const SIZE: usize = 64;
    let mut data = vec![0u8; SIZE * SIZE * 4];
    let aa = 2.2 / SIZE as f32;
    let teeth = 8.0_f32;
    let r_root = 0.56_f32;
    let r_tip = 0.84_f32;
    let r_hole = 0.27_f32;

    for py in 0..SIZE {
        let y = ((py as f32 + 0.5) / SIZE as f32) * 2.0 - 1.0;
        for px in 0..SIZE {
            let x = ((px as f32 + 0.5) / SIZE as f32) * 2.0 - 1.0;
            let r = (x * x + y * y).sqrt();
            let a = y.atan2(x);
            // Smooth flat-topped trapezoid teeth around the circumference
            let tooth = ((teeth * a).cos() * 2.3 + 0.15).clamp(-1.0, 1.0) * 0.5 + 0.5;
            let r_outer = r_root + (r_tip - r_root) * tooth;

            let outer_cov = ((r_outer - r) / aa + 0.5).clamp(0.0, 1.0);
            let hole_cov = ((r - r_hole) / aa + 0.5).clamp(0.0, 1.0);
            let alpha = (outer_cov * hole_cov * 255.0).round() as u8;

            let idx = (py * SIZE + px) * 4;
            data[idx] = 255;
            data[idx + 1] = 255;
            data[idx + 2] = 255;
            data[idx + 3] = alpha;
        }
    }

    Image::new(
        Extent3d {
            width: SIZE as u32,
            height: SIZE as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    )
}

pub fn spawn_hud(mut commands: Commands, mut images: ResMut<Assets<Image>>) {
    commands.insert_resource(HudState::default());

    let cog_handle = images.add(make_cog_icon_image());

    let glass_dark = Color::srgba(0.11, 0.11, 0.16, 0.56);
    let glass_deep = Color::srgba(0.10, 0.10, 0.15, 0.78);
    let ochre = Color::srgb(0.95, 0.76, 0.34);
    let coral = Color::srgb(0.86, 0.42, 0.28);
    let cream = Color::srgb(0.98, 0.94, 0.86);
    let muted = Color::srgb(0.82, 0.79, 0.73);
    let cyan = Color::srgba(0.45, 0.78, 0.94, 0.92);
    let btn_idle_bg = Color::srgba(0.14, 0.14, 0.21, 0.86);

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

    // 2b. Top-Left Cog Icon Button (opens the Config modal for settings, SFX & dev buttons)
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                left: Val::Px(16.0),
                top: Val::Px(78.0),
                width: Val::Px(34.0),
                height: Val::Px(34.0),
                border: UiRect::all(Val::Px(1.5)),
                justify_content: JustifyContent::Center,
                align_items: AlignItems::Center,
                ..default()
            },
            BackgroundColor(glass_dark),
            BorderColor(Color::srgba(0.96, 0.72, 0.22, 0.72)),
            BorderRadius::all(Val::Px(6.0)),
            ZIndex(20),
            ConfigToggleBtn,
        ))
        .with_children(|btn| {
            btn.spawn((
                Node {
                    width: Val::Px(20.0),
                    height: Val::Px(20.0),
                    ..default()
                },
                ImageNode::new(cog_handle).with_color(cream),
                ConfigToggleIcon,
            ));
        });

    // 3. Top-Right Compact Trick Status & Score Pill (sized to match top-left character stat pill)
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                right: Val::Px(16.0),
                top: Val::Px(14.0),
                width: Val::Px(176.0),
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
                    font_size: 12.5,
                    ..default()
                },
                TextColor(cream),
                ScoreText,
            ));

            // Combo timer bar + multiplier label (collapsed via Display::None when combo == 0)
            p.spawn((
                Node {
                    display: Display::None,
                    width: Val::Percent(100.0),
                    flex_direction: FlexDirection::Column,
                    align_items: AlignItems::FlexEnd,
                    row_gap: Val::Px(4.0),
                    ..default()
                },
                ComboBadge,
            ))
            .with_children(|cb| {
                cb.spawn((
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
                            width: Val::Percent(100.0),
                            height: Val::Percent(100.0),
                            ..default()
                        },
                        BackgroundColor(coral),
                        BorderRadius::all(Val::Px(3.0)),
                        ComboTimerFill,
                    ));
                });
                cb.spawn((
                    Text::new("x2 COMBO | +2800"),
                    TextFont {
                        font_size: 11.0,
                        ..default()
                    },
                    TextColor(ochre),
                    ComboText,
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
                    "[WASD] Walk (2x Jog / 3x Sprint) | [Q/E] Head-Pan | [Space] Jump | [H] Help",
                ),
                TextFont {
                    font_size: 11.0,
                    ..default()
                },
                TextColor(cream),
                FlowHintText,
            ));
        });

    // 6. Collapsible Graphic-Novel Trickbook & Limb Controls Drawer (Toggle with [H] or Config modal)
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
                Text::new("TRICKBOOK // PURE PHYSICS BODY CONTROLS  ([H] or [Esc] to close)"),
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
                     [W/A/S/D] Walk (Release+Tap same key -> Jog -> Sprint; hold + switch key keeps speed)\n\
                     [Space] Push Off (Jump / Vault / Wall-Kick)   [G] Get Up (after a fall)\n\
                     [Q / E] Turn Head (+Cam Pan)     [I / K] Torso Bend / Arch   [J / L] Torso Roll\n\
                     [U / O] Arms Up / Plant          [Shift] Tuck & Wrap         [1 / 2] Kick L / R Leg\n\
                     [Mouse Drag] Head-Orbit Cam      [V] Inv Cam  [C] Preset  [M] SFX  [F3] Telemetry",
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
                     - CORKSCREW:     Run [W] -> Kick [2] + [Space] -> Hold [Shift + Q], let go to land\n\
                     - CART-FULL:     Run [W] -> Plant [O + J/L] -> Push [Space] -> [Shift + Q/E]\n\
                     - CART-FRONT:    The same, but tap [Q/E], let go, then [Shift] (+ [I]: faster)\n\
                     - BACKFLIP:      [K] + [Space] together -> Hold Tuck [Shift], let go to land\n\
                     - FRONTFLIP:     Run [W] -> [I] + [Space] together -> Hold Tuck [Shift], let go to land\n\
                     - SIDEFLIP:      Run [W] -> [J/L] + [Space] together -> Hold Tuck [Shift], let go to land\n\
                     - B-TWIST:       Run [W] -> Dip [I] + Head [Q/E] + [Space] -> Hold [Shift + Q/E], let go to land\n\
                     - WALL-KICK FLIP:Run, jump early at a wall -> [Space + K] just before it -> hold [Shift], let go to land\n\
                     - SPEED VAULT:   Sprint at Crate or Gold Rail -> Hold [O] + [Space]\n\
                     - SAFETY ROLL:   Drop moving forward -> Hold Bend [I] + Tuck [Shift]",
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

    // 8. Config Modal (opened by clicking the top-left cog icon button)
    commands
        .spawn((
            Node {
                display: Display::None,
                position_type: PositionType::Absolute,
                left: Val::Px(0.0),
                right: Val::Px(0.0),
                top: Val::Px(0.0),
                bottom: Val::Px(0.0),
                justify_content: JustifyContent::Center,
                align_items: AlignItems::Center,
                ..default()
            },
            BackgroundColor(Color::srgba(0.02, 0.03, 0.05, 0.56)),
            ZIndex(30),
            ConfigModalBackdrop,
        ))
        .with_children(|backdrop| {
            backdrop
                .spawn((
                    Node {
                        width: Val::Px(368.0),
                        padding: UiRect::all(Val::Px(14.0)),
                        border: UiRect::all(Val::Px(2.0)),
                        flex_direction: FlexDirection::Column,
                        row_gap: Val::Px(10.0),
                        ..default()
                    },
                    BackgroundColor(Color::srgba(0.05, 0.07, 0.10, 0.96)),
                    BorderColor(ochre),
                    BorderRadius::all(Val::Px(10.0)),
                    ConfigModalCard,
                ))
                .with_children(|card| {
                    // Header row: CONFIG title + close button
                    card.spawn(Node {
                        width: Val::Percent(100.0),
                        flex_direction: FlexDirection::Row,
                        justify_content: JustifyContent::SpaceBetween,
                        align_items: AlignItems::Center,
                        ..default()
                    })
                    .with_children(|hdr| {
                        hdr.spawn((
                            Text::new("CONFIG"),
                            TextFont {
                                font_size: 14.0,
                                ..default()
                            },
                            TextColor(ochre),
                        ));
                        hdr.spawn((
                            Node {
                                width: Val::Px(28.0),
                                height: Val::Px(26.0),
                                border: UiRect::all(Val::Px(1.5)),
                                justify_content: JustifyContent::Center,
                                align_items: AlignItems::Center,
                                ..default()
                            },
                            BackgroundColor(btn_idle_bg),
                            BorderColor(coral),
                            BorderRadius::all(Val::Px(5.0)),
                            ConfigActionButton(ConfigAction::CloseModal),
                        ))
                        .with_children(|btn| {
                            btn.spawn((
                                Text::new("X"),
                                TextFont {
                                    font_size: 11.5,
                                    ..default()
                                },
                                TextColor(cream),
                                ConfigActionLabel(ConfigAction::CloseModal),
                            ));
                        });
                    });

                    // Section 1: Settings (SFX, INV CAM, Touch Pad, Telemetry, Camera Preset, Trickbook)
                    card.spawn((
                        Text::new("SETTINGS"),
                        TextFont {
                            font_size: 10.5,
                            ..default()
                        },
                        TextColor(muted),
                    ));

                    let settings_rows: [[(&str, ConfigAction, Color); 2]; 4] = [
                        [
                            ("SFX: ON [M]", ConfigAction::ToggleSfx, ochre),
                            ("INV CAM: OFF [V]", ConfigAction::ToggleInversionCam, cyan),
                        ],
                        [
                            ("TOUCH PAD: OFF [T]", ConfigAction::ToggleTouchPad, cyan),
                            ("TELEMETRY: OFF [F3]", ConfigAction::ToggleTelemetry, cyan),
                        ],
                        [
                            ("CAM: 1/3 [C]", ConfigAction::CycleCameraPreset, ochre),
                            ("TRICKBOOK [H]", ConfigAction::ToggleHelp, cyan),
                        ],
                        [
                            ("BTN SIZE - (100%)", ConfigAction::UiButtonsDown, ochre),
                            ("BTN SIZE +", ConfigAction::UiButtonsUp, ochre),
                        ],
                    ];
                    spawn_config_button_rows(card, &settings_rows, btn_idle_bg, cream);

                    // Subtle divider
                    card.spawn((
                        Node {
                            width: Val::Percent(100.0),
                            height: Val::Px(1.0),
                            margin: UiRect::vertical(Val::Px(2.0)),
                            ..default()
                        },
                        BackgroundColor(Color::srgba(0.96, 0.72, 0.22, 0.25)),
                    ));

                    // Section 2: Dev & Demo Tools (formerly the top-left quick-action bar)
                    card.spawn((
                        Text::new("DEV TOOLS"),
                        TextFont {
                            font_size: 10.5,
                            ..default()
                        },
                        TextColor(muted),
                    ));

                    let dev_rows: [[(&str, ConfigAction, Color); 2]; 2] = [
                        [
                            ("CORK [F1]", ConfigAction::DemoCorkscrew, ochre),
                            ("CART-FULL [F2]", ConfigAction::DemoCartFull, coral),
                        ],
                        [
                            ("EXP -10", ConfigAction::ExpDown, ochre),
                            ("EXP +10", ConfigAction::ExpUp, ochre),
                        ],
                    ];
                    spawn_config_button_rows(card, &dev_rows, btn_idle_bg, cream);

                    // Full-width Reset button at bottom of Dev Tools
                    card.spawn((
                        Node {
                            width: Val::Percent(100.0),
                            height: Val::Px(32.0),
                            border: UiRect::all(Val::Px(1.5)),
                            justify_content: JustifyContent::Center,
                            align_items: AlignItems::Center,
                            ..default()
                        },
                        BackgroundColor(btn_idle_bg),
                        BorderColor(coral),
                        BorderRadius::all(Val::Px(6.0)),
                        ConfigActionButton(ConfigAction::Reset),
                    ))
                    .with_children(|btn| {
                        btn.spawn((
                            Text::new("RESET [R]"),
                            TextFont {
                                font_size: 11.5,
                                ..default()
                            },
                            TextColor(cream),
                            ConfigActionLabel(ConfigAction::Reset),
                        ));
                    });
                });
        });
}

fn spawn_config_button_rows(
    parent: &mut ChildBuilder,
    rows: &[[(&str, ConfigAction, Color); 2]],
    btn_bg: Color,
    text_color: Color,
) {
    for row in rows {
        parent
            .spawn(Node {
                width: Val::Percent(100.0),
                flex_direction: FlexDirection::Row,
                column_gap: Val::Px(8.0),
                ..default()
            })
            .with_children(|rnode| {
                for &(label, action, border_col) in row {
                    rnode
                        .spawn((
                            Node {
                                flex_grow: 1.0,
                                flex_basis: Val::Px(0.0),
                                height: Val::Px(32.0),
                                padding: UiRect::axes(Val::Px(6.0), Val::Px(4.0)),
                                border: UiRect::all(Val::Px(1.5)),
                                justify_content: JustifyContent::Center,
                                align_items: AlignItems::Center,
                                ..default()
                            },
                            BackgroundColor(btn_bg),
                            BorderColor(border_col),
                            BorderRadius::all(Val::Px(6.0)),
                            ConfigActionButton(action),
                        ))
                        .with_children(|btn| {
                            btn.spawn((
                                Text::new(label),
                                TextFont {
                                    font_size: 11.0,
                                    ..default()
                                },
                                TextColor(text_color),
                                ConfigActionLabel(action),
                            ));
                        });
                }
            });
    }
}

fn point_in_node(pos: Vec2, gtf: &GlobalTransform, computed: &ComputedNode) -> bool {
    let center = gtf.translation().truncate();
    let half = computed.size() * 0.5;
    (pos.x - center.x).abs() <= half.x && (pos.y - center.y).abs() <= half.y
}

/// Handles clicks, taps, hover styling, and `[Esc]` dismissal for the top-left cog button
/// and the Config modal across both desktop mouse and mobile touchscreens.
pub fn update_config_modal_input_system(
    keys: Res<ButtonInput<KeyCode>>,
    touches: Res<Touches>,
    mouse_buttons: Res<ButtonInput<MouseButton>>,
    windows: Query<&Window>,
    mut hud_state: ResMut<HudState>,
    mut cog_btn_q: Query<
        (&GlobalTransform, &ComputedNode, &mut BackgroundColor, &mut BorderColor),
        (With<ConfigToggleBtn>, Without<ConfigActionButton>),
    >,
    mut cog_icon_q: Query<&mut ImageNode, With<ConfigToggleIcon>>,
    card_q: Query<(&GlobalTransform, &ComputedNode), With<ConfigModalCard>>,
    action_btns_q: Query<
        (&ConfigActionButton, &GlobalTransform, &ComputedNode),
        Without<ConfigToggleBtn>,
    >,
) {
    hud_state.pending_config_action = None;

    if keys.just_pressed(KeyCode::Escape) {
        if hud_state.show_config_modal {
            hud_state.show_config_modal = false;
        } else if hud_state.show_trickbook {
            hud_state.show_trickbook = false;
        }
    }

    let window = windows.get_single().ok();
    let scale = window.map_or(1.0, |w| w.scale_factor());
    let cursor_phys = window.and_then(|w| w.cursor_position()).map(|p| p * scale);

    let mut taps: Vec<Vec2> = Vec::new();
    for touch in touches.iter() {
        if touches.just_pressed(touch.id()) {
            taps.push(touch.position() * scale);
        }
    }
    if mouse_buttons.just_pressed(MouseButton::Left) {
        if let Some(cpos) = cursor_phys {
            taps.push(cpos);
        }
    }

    let mut cog_hovered = false;
    let mut cog_tapped = false;
    if let Ok((gtf, computed, mut bg, mut border)) = cog_btn_q.get_single_mut() {
        if let Some(cpos) = cursor_phys {
            cog_hovered = point_in_node(cpos, gtf, computed);
        }
        cog_tapped = taps.iter().any(|&p| point_in_node(p, gtf, computed));
        if cog_tapped {
            hud_state.show_config_modal = !hud_state.show_config_modal;
        }

        let active = hud_state.show_config_modal;
        bg.0 = if active {
            Color::srgba(0.96, 0.72, 0.22, 0.28)
        } else if cog_hovered {
            Color::srgba(0.14, 0.18, 0.24, 0.78)
        } else {
            Color::srgba(0.06, 0.08, 0.11, 0.46)
        };
        border.0 = if active || cog_hovered {
            Color::srgb(0.96, 0.72, 0.22)
        } else {
            Color::srgba(0.96, 0.72, 0.22, 0.72)
        };
        if let Ok(mut icon) = cog_icon_q.get_single_mut() {
            icon.color = if active || cog_hovered {
                Color::srgb(0.96, 0.72, 0.22)
            } else {
                Color::srgb(0.96, 0.94, 0.89)
            };
        }
    }

    // If modal was already open before this frame (i.e. not just toggled by cog click), handle modal taps
    if hud_state.show_config_modal && !cog_tapped && !taps.is_empty() {
        let mut matched_action = None;
        for (btn, gtf, computed) in &action_btns_q {
            if taps.iter().any(|&p| point_in_node(p, gtf, computed)) {
                matched_action = Some(btn.0);
                break;
            }
        }
        if let Some(action) = matched_action {
            if action == ConfigAction::CloseModal {
                hud_state.show_config_modal = false;
            } else {
                hud_state.pending_config_action = Some(action);
            }
        } else if let Ok((card_gtf, card_computed)) = card_q.get_single() {
            // Clicking/tapping the backdrop outside the modal card dismisses it cleanly
            let inside_card = taps
                .iter()
                .any(|&p| point_in_node(p, card_gtf, card_computed));
            if !inside_card {
                hud_state.show_config_modal = false;
            }
        }
    }

    hud_state.pointer_over_ui = hud_state.show_config_modal || cog_hovered || cog_tapped;
}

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
                (With<SlowMoBorder>, Without<CalloutBanner>, Without<ConfigActionButton>),
            >,
            Query<
                'w,
                's,
                (&'static ConfigActionButton, &'static mut BackgroundColor, &'static mut BorderColor),
                (Without<CalloutBanner>, Without<SlowMoBorder>),
            >,
            Query<'w, 's, &'static mut Node, With<ComboBadge>>,
            Query<'w, 's, &'static mut Node, With<ConfigModalBackdrop>>,
        ),
    >,
    pub config_labels: Query<
        'w,
        's,
        (&'static ConfigActionLabel, &'static mut Text, &'static mut TextColor),
        (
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

    // 2. Top-Right Compact Score & Live Combo Multiplier Pill
    if let Ok(mut text) = q.texts.p2().get_single_mut() {
        **text = format!("{} PTS", detector.total_score);
    }
    if let Ok(mut combo_node) = q.bars.p4().get_single_mut() {
        combo_node.display = if detector.combo_count > 0 {
            Display::Flex
        } else {
            Display::None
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

    // 2b. Config Modal Visibility & Dynamic Toggle Labels/Colors
    if let Ok(mut modal_node) = q.bars.p5().get_single_mut() {
        modal_node.display = if hud_state.show_config_modal {
            Display::Flex
        } else {
            Display::None
        };
    }
    if hud_state.show_config_modal {
        let bg_idle = Color::srgba(0.09, 0.12, 0.16, 0.85);
        let bg_on_cyan = Color::srgba(0.10, 0.44, 0.56, 0.88);
        let bg_on_ochre = Color::srgba(0.55, 0.38, 0.10, 0.88);
        let border_on_cyan = Color::srgba(0.32, 0.92, 1.0, 0.96);
        let border_off_cyan = Color::srgba(0.45, 0.65, 0.72, 0.65);
        let border_ochre = Color::srgba(0.96, 0.72, 0.22, 0.85);
        let border_muted = Color::srgba(0.52, 0.56, 0.62, 0.55);

        for (btn, mut bg, mut border) in &mut q.bars.p3() {
            match btn.0 {
                ConfigAction::ToggleSfx => {
                    if !hud_state.sfx_muted {
                        bg.0 = bg_on_ochre;
                        border.0 = border_ochre;
                    } else {
                        bg.0 = bg_idle;
                        border.0 = border_muted;
                    }
                }
                ConfigAction::ToggleInversionCam => {
                    if hud_state.follow_inversion {
                        bg.0 = bg_on_cyan;
                        border.0 = border_on_cyan;
                    } else {
                        bg.0 = bg_idle;
                        border.0 = border_off_cyan;
                    }
                }
                ConfigAction::ToggleTouchPad => {
                    if hud_state.touch_pad_visible {
                        bg.0 = bg_on_cyan;
                        border.0 = border_on_cyan;
                    } else {
                        bg.0 = bg_idle;
                        border.0 = border_off_cyan;
                    }
                }
                ConfigAction::ToggleTelemetry => {
                    if hud_state.show_debug_telemetry {
                        bg.0 = bg_on_cyan;
                        border.0 = border_on_cyan;
                    } else {
                        bg.0 = bg_idle;
                        border.0 = border_off_cyan;
                    }
                }
                _ => {}
            }
        }

        let cream = Color::srgb(0.96, 0.94, 0.89);
        let dim = Color::srgb(0.72, 0.76, 0.80);
        for (lbl, mut text, mut col) in &mut q.config_labels {
            match lbl.0 {
                ConfigAction::ToggleSfx => {
                    if !hud_state.sfx_muted {
                        **text = "SFX: ON [M]".to_string();
                        col.0 = cream;
                    } else {
                        **text = "SFX: OFF [M]".to_string();
                        col.0 = dim;
                    }
                }
                ConfigAction::ToggleInversionCam => {
                    if hud_state.follow_inversion {
                        **text = "INV CAM: ON [V]".to_string();
                        col.0 = cream;
                    } else {
                        **text = "INV CAM: OFF [V]".to_string();
                        col.0 = dim;
                    }
                }
                ConfigAction::ToggleTouchPad => {
                    if hud_state.touch_pad_visible {
                        **text = "TOUCH PAD: ON [T]".to_string();
                        col.0 = cream;
                    } else {
                        **text = "TOUCH PAD: OFF [T]".to_string();
                        col.0 = dim;
                    }
                }
                ConfigAction::ToggleTelemetry => {
                    if hud_state.show_debug_telemetry {
                        **text = "TELEMETRY: ON [F3]".to_string();
                        col.0 = cream;
                    } else {
                        **text = "TELEMETRY: OFF [F3]".to_string();
                        col.0 = dim;
                    }
                }
                ConfigAction::CycleCameraPreset => {
                    let num = (hud_state.camera_preset % 3) + 1;
                    **text = format!("CAM: {num}/3 [C]");
                    col.0 = cream;
                }
                ConfigAction::UiButtonsDown => {
                    let pct = (hud_state.ui_button_scale * 100.0).round() as i32;
                    **text = format!("BTN - ({pct}%)");
                    col.0 = if hud_state.ui_button_scale <= 0.71 { dim } else { cream };
                }
                ConfigAction::UiButtonsUp => {
                    **text = "BTN +".to_string();
                    col.0 = if hud_state.ui_button_scale >= 1.49 { dim } else { cream };
                }
                _ => {}
            }
        }
    }

    // 3. Top-Center Dynamic Trick Callout Banner (mid-trick live arc OR landed trick celebration!)
    if detector.is_mid_trick() {
        if let Ok((mut vis, mut border)) = q.panels.p0().get_single_mut() {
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
            if let Ok((mut vis, mut border)) = q.panels.p0().get_single_mut() {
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
    } else if let Some((title, _)) = &hud_state.custom_trick_banner {
        let accent = Color::srgb(0.32, 0.92, 1.0);
        if let Ok((mut vis, mut border)) = q.panels.p0().get_single_mut() {
            *vis = Visibility::Visible;
            border.0 = accent;
        }
        if let Ok((mut t, mut c)) = q.texts.p4().get_single_mut() {
            **t = title.clone();
            c.0 = accent;
        }
        if let Ok(mut s) = q.texts.p5().get_single_mut() {
            **s = format!(
                "CUSTOM TRICK  |  ALT {:.1}m  |  [3-9/0] Trigger  |  [F5] Reload .trick",
                telem.height_above_ground
            );
        }
    } else if let Ok((mut vis, _)) = q.panels.p0().get_single_mut() {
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
            "HAND-PLANT!  ->  Push [Space]  ->  Tap [Q/E], then [Shift]: CART-FRONT  or  hold [Shift + Q/E]: CART-FULL".to_string()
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
        } else if (telem.wall_to_kick || telem.wall_contact) && !telem.feet_grounded {
            "WALL AHEAD  ->  [Space + K] now, then hold [Shift] and let go in time: WALL-KICK FLIP!".to_string()
        } else if telem.swing_momentum > 0.30 && telem.feet_grounded {
            "SWING SET READY  ->  [Space] Launch  ->  [Shift + Q] CORKSCREW!".to_string()
        } else {
            "[WASD] Walk (2x Jog / 3x Sprint) | [Q/E] Head-Pan | [Space] Jump | [H] Help".to_string()
        };
        **text = hint;
    }

    // 5. Collapsible Trickbook & Optional Engineering Telemetry
    if let Ok(mut vis) = q.panels.p1().get_single_mut() {
        *vis = if hud_state.show_trickbook {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
    }
    if let Ok(mut vis) = q.panels.p2().get_single_mut() {
        *vis = if hud_state.show_debug_telemetry {
            Visibility::Visible
        } else {
            Visibility::Hidden
        };
    }
    if hud_state.show_debug_telemetry {
        if let Ok(mut text) = q.texts.p7().get_single_mut() {
            let ms = hud_state.smoothed_frame_ms;
            let fps = if ms > 0.01 { 1000.0 / ms } else { 0.0 };
            **text = format!(
                "MODE: {mode_label}  |  FPS: {:4.1} ({:4.1}ms)\n\
                 FLIP: {:5.1} deg  TWIST: {:5.1} deg  SPEED: {:.2}m/s\n\
                 FEET: {}  HANDS: {}  RAMP: {}  WALL: {}\n\
                 Y: {:.2}m (SURF {:.2}m)  UP: {:+.2}  HEAD: {:+.2}",
                fps,
                ms,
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

    // 6. Subtle warm atmospheric slow-motion edge accent (keeps painterly composition clean)
    if let Ok((mut node, mut border)) = q.bars.p2().get_single_mut() {
        node.border = UiRect::all(Val::Px(0.0));
        border.0 = Color::srgba(0.96, 0.76, 0.28, 0.0);
    }
}

/// Computes separate responsive scaling factors from the window's logical viewport size:
/// - `hud_scale`: applied to Bevy's `UiScale` so top HUD pills, banners, and modals fit cleanly
///   on narrow/short screens while staying `1.0` on standard desktop (`>= 960x540`).
/// - `btn_node_mult`: applied to interactive UI buttons (touch limb pad, joystick, GET UP, cog)
///   as `eff_btn_css / hud_scale`, decoupling button size from HUD/screen scaling while guaranteeing
///   left thumbstick + right limb pad never collide on narrow phones.
pub fn compute_responsive_ui_and_button_scales(
    logical_w: f32,
    logical_h: f32,
    user_btn_scale: f32,
) -> (f32, f32) {
    let w = logical_w.max(240.0);
    let h = logical_h.max(240.0);
    let hud_scale = (w / 960.0).min(h / 540.0).clamp(0.55, 1.0);

    // Total CSS footprint of bottom touch controls at 1.0x:
    // left joystick (20 + 116) + safe center gap (20) + right 3x4 limb pad (16 + 4*60 + 3*5) = 427px
    // right limb pad height (16 + 3*40 + 2*5 = 146px) capped to <= 52% of viewport height
    let max_safe_btn_css = (w / 427.0).min((h * 0.52) / 146.0).clamp(0.55, 1.50);
    let eff_btn_css = user_btn_scale.clamp(0.70, 1.50).min(max_safe_btn_css);
    let btn_node_mult = eff_btn_css / hud_scale;
    (hud_scale, btn_node_mult)
}

#[cfg(test)]
mod tests {
    use super::compute_responsive_ui_and_button_scales;

    #[test]
    fn desktop_keeps_hud_at_one_and_scales_buttons_independently() {
        let (hud_1, btn_1) = compute_responsive_ui_and_button_scales(1280.0, 720.0, 1.0);
        assert!((hud_1 - 1.0).abs() < 1e-4);
        assert!((btn_1 - 1.0).abs() < 1e-4);

        let (hud_big, btn_big) = compute_responsive_ui_and_button_scales(1280.0, 720.0, 1.35);
        assert!((hud_big - 1.0).abs() < 1e-4);
        assert!((btn_big - 1.35).abs() < 1e-4);
    }

    #[test]
    fn mobile_landscape_scales_hud_down_without_shrinking_buttons() {
        let (hud, btn_mult) = compute_responsive_ui_and_button_scales(844.0, 390.0, 1.0);
        assert!(hud < 0.75, "HUD should shrink to fit 390px height, got {hud}");
        let eff_btn_css = hud * btn_mult;
        assert!(
            (eff_btn_css - 1.0).abs() < 1e-3,
            "Buttons should keep full 1.0x CSS touch size on mobile landscape, got {eff_btn_css}"
        );
    }

    #[test]
    fn mobile_portrait_prevents_hud_and_button_overlap() {
        let (hud, btn_mult) = compute_responsive_ui_and_button_scales(390.0, 844.0, 1.0);
        assert!(hud <= 0.56, "HUD should compact on 390px portrait width, got {hud}");
        let eff_btn_css = hud * btn_mult;
        assert!(
            eff_btn_css >= 0.85 && eff_btn_css * 427.0 <= 390.5,
            "Buttons should stay thumb-sized yet never overlap horizontally: eff_btn_css={eff_btn_css}"
        );
    }

    #[test]
    fn extreme_viewports_and_button_scales_stay_finite_and_non_overlapping() {
        let viewports = [
            (2560.0_f32, 1080.0_f32), // ultrawide
            (3840.0, 2160.0),         // 4K
            (768.0, 1024.0),          // tablet portrait
            (1024.0, 768.0),          // tablet landscape
            (320.0, 480.0),           // tiny split-screen / small phone
            (480.0, 320.0),           // tiny landscape
        ];
        for &(w, h) in &viewports {
            for &user_scale in &[0.50_f32, 0.70, 1.0, 1.30, 1.50, 2.0] {
                let (hud, btn_mult) = compute_responsive_ui_and_button_scales(w, h, user_scale);
                assert!(hud.is_finite() && (0.55..=1.0).contains(&hud));
                assert!(btn_mult.is_finite() && btn_mult > 0.0);
                let eff_btn_css = hud * btn_mult;
                // Left joystick + right 3x4 limb pad must never collide horizontally (except at hard floor 0.55)
                if w >= 427.0 * 0.55 {
                    assert!(
                        eff_btn_css * 427.0 <= w + 0.5,
                        "Buttons overlapped horizontally at {w}x{h} (user={user_scale}): eff_css={eff_btn_css}"
                    );
                }
            }
        }
    }
}

