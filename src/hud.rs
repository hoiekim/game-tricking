use bevy::prelude::*;

use crate::{
    physics::{LimbInput, PhysicsTelemetry},
    tricks::{TrickDetector, TrickPhase},
};

#[derive(Component)]
pub struct StatusText;

#[derive(Component)]
pub struct TelemetryText;

#[derive(Component)]
pub struct ActiveLimbsText;

#[derive(Component)]
pub struct SlowMoBorder;

#[derive(Component)]
pub struct DesktopControlsLegend;

pub fn spawn_hud(mut commands: Commands) {
    let panel_bg = Color::srgba(0.09, 0.10, 0.12, 0.78);
    let ochre_border = Color::srgb(0.92, 0.68, 0.22);
    let vermilion_border = Color::srgb(0.88, 0.28, 0.18);

    // Subtle warm sunlit amber slow-motion vignette border (only visible during mid-trick)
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
        BorderColor(Color::srgba(0.95, 0.68, 0.22, 0.0)),
        SlowMoBorder,
    ));

    // Top-Left Panel: Experience Stat, Time Dilation & Mid-Trick Status
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                left: Val::Px(18.0),
                top: Val::Px(18.0),
                padding: UiRect::all(Val::Px(11.0)),
                border: UiRect::all(Val::Px(2.0)),
                flex_direction: FlexDirection::Column,
                row_gap: Val::Px(4.0),
                ..default()
            },
            BackgroundColor(panel_bg),
            BorderColor(ochre_border),
        ))
        .with_children(|p| {
            p.spawn((
                Text::new("STREET PARKOUR // PHYSICS TRICKING"),
                TextFont {
                    font_size: 15.0,
                    ..default()
                },
                TextColor(Color::srgb(0.96, 0.74, 0.24)),
            ));
            p.spawn((
                Text::new("STATE: NORMAL\nTIME SCALE: 1.00x\nEXPERIENCE: 85 / 100"),
                TextFont {
                    font_size: 13.5,
                    ..default()
                },
                TextColor(Color::srgb(0.94, 0.92, 0.87)),
                StatusText,
            ));
        });

    // Top-Right Panel: Real-Time Physics Telemetry & Last Landed Trick
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                right: Val::Px(18.0),
                top: Val::Px(18.0),
                padding: UiRect::all(Val::Px(11.0)),
                border: UiRect::all(Val::Px(2.0)),
                flex_direction: FlexDirection::Column,
                ..default()
            },
            BackgroundColor(panel_bg),
            BorderColor(vermilion_border),
        ))
        .with_children(|p| {
            p.spawn((
                Text::new("TELEMETRY"),
                TextFont {
                    font_size: 13.5,
                    ..default()
                },
                TextColor(Color::srgb(0.94, 0.92, 0.87)),
                TelemetryText,
            ));
        });

    // Bottom-Left Panel: Body-Part Controls Cheat Sheet (hidden when touch pad is active)
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                left: Val::Px(18.0),
                bottom: Val::Px(18.0),
                padding: UiRect::all(Val::Px(10.0)),
                border: UiRect::all(Val::Px(1.5)),
                ..default()
            },
            BackgroundColor(panel_bg),
            BorderColor(Color::srgba(0.92, 0.68, 0.22, 0.7)),
            DesktopControlsLegend,
        ))
        .with_children(|p| {
            p.spawn((
                Text::new(
                    "LIMB CONTROLS (No Single-Button Tricks)\n\
                     [W/A/S/D] Run   [Q/E] Turn Head (Twist)\n\
                     [I/K] Torso Bend/Arch   [J/L] Torso Roll\n\
                     [U/O] Arms Up / Plant   [Shift] Tuck/Wrap\n\
                     [1/2] Kick L/R Leg      [Space] Push Off\n\
                     [ [ / ] ] Exp Stat   [F1] Cork  [F2] Cart-Full  [R] Reset  [T] Touch",
                ),
                TextFont {
                    font_size: 12.0,
                    ..default()
                },
                TextColor(Color::srgb(0.88, 0.86, 0.82)),
            ));
        });

    // Bottom-Right Panel: Active Limb Inputs (hidden when touch pad is active)
    commands
        .spawn((
            Node {
                position_type: PositionType::Absolute,
                right: Val::Px(18.0),
                bottom: Val::Px(18.0),
                padding: UiRect::all(Val::Px(10.0)),
                border: UiRect::all(Val::Px(1.5)),
                ..default()
            },
            BackgroundColor(panel_bg),
            BorderColor(Color::srgba(0.88, 0.28, 0.18, 0.85)),
            DesktopControlsLegend,
        ))
        .with_children(|p| {
            p.spawn((
                Text::new("ACTIVE LIMBS: Idle"),
                TextFont {
                    font_size: 12.5,
                    ..default()
                },
                TextColor(Color::srgb(0.96, 0.74, 0.24)),
                ActiveLimbsText,
            ));
        });
}

pub fn update_hud(
    detector: &TrickDetector,
    telem: &PhysicsTelemetry,
    input: &LimbInput,
    mode_label: &str,
    mut status_q: Query<&mut Text, (With<StatusText>, Without<TelemetryText>, Without<ActiveLimbsText>)>,
    mut telem_q: Query<&mut Text, (With<TelemetryText>, Without<StatusText>, Without<ActiveLimbsText>)>,
    mut limbs_q: Query<&mut Text, (With<ActiveLimbsText>, Without<StatusText>, Without<TelemetryText>)>,
    mut border_q: Query<(&mut Node, &mut BorderColor), With<SlowMoBorder>>,
) {
    let phase_str = match detector.phase {
        TrickPhase::Normal => "NORMAL (Running / Grounded)",
        TrickPhase::HandPlantEntry => "MID-TRICK: HAND-PLANT SLOW-MO",
        TrickPhase::AirborneTrick => "MID-TRICK: AIRBORNE SLOW-MO",
    };

    if let Ok(mut text) = status_q.get_single_mut() {
        **text = format!(
            "MODE: {mode_label}\n\
             STATE: {phase_str}\n\
             TIME SCALE: {:.2}x  (Target Slow-Mo: {:.2}x)\n\
             EXPERIENCE: {:.0} / 100",
            detector.time_scale,
            TrickDetector::slowmo_scale_for_experience(detector.experience),
            detector.experience
        );
    }

    let last_str = match &detector.last_completed {
        Some(c) => format!(
            "{} (Flip {:.0} deg | Twist {:.0} deg)",
            c.trick.display_name(),
            c.flip_deg,
            c.twist_deg
        ),
        None => "None yet".to_string(),
    };

    let cue = if telem.obstacle_vault_ready {
        "VAULT [O+Space]"
    } else if telem.wall_contact {
        if telem.feet_grounded {
            "WALL BRACE"
        } else {
            "WALL-KICK [Space]"
        }
    } else if telem.swing_momentum > 0.35 && telem.feet_grounded {
        "SWING SET [Space]"
    } else if telem.ground_y > 0.25 {
        "ELEVATED"
    } else {
        "OPEN FLOOR"
    };

    if let Ok(mut text) = telem_q.get_single_mut() {
        **text = format!(
            "FLIP: {:5.1} deg   TWIST: {:5.1} deg\n\
             FEET: {}   HANDS: {}   ENV: {}\n\
             HEIGHT: {:.2}m (SURF {:.2}m)  UP: {:+.2}\n\
             LAST TRICK: {}",
            detector.flip_deg,
            detector.twist_deg,
            if telem.feet_grounded { "GROUND" } else { "AIR" },
            if telem.hands_grounded { "PLANTED" } else { "FREE" },
            cue,
            telem.pelvis_pos[1],
            telem.ground_y,
            telem.torso_up_dot,
            last_str
        );
    }

    let mut active = Vec::new();
    if input.move_dir[0].abs() > 0.1 || input.move_dir[1].abs() > 0.1 {
        active.push("RUN");
    }
    if input.head_turn < -0.1 {
        active.push("HEAD-L");
    } else if input.head_turn > 0.1 {
        active.push("HEAD-R");
    }
    if input.torso_pitch > 0.1 {
        active.push("BEND-FWD");
    } else if input.torso_pitch < -0.1 {
        active.push("ARCH-BACK");
    }
    if input.torso_roll < -0.1 {
        active.push("ROLL-L");
    } else if input.torso_roll > 0.1 {
        active.push("ROLL-R");
    }
    if input.arm_raise > 0.1 {
        active.push("ARMS-UP");
    } else if input.arm_raise < -0.1 {
        active.push("ARMS-PLANT");
    }
    if input.arm_tuck {
        active.push("TUCK-WRAP");
    }
    if input.kick_left {
        active.push("KICK-L");
    }
    if input.kick_right {
        active.push("KICK-R");
    }
    if input.push_off {
        active.push("PUSH-OFF");
    }

    if let Ok(mut text) = limbs_q.get_single_mut() {
        let joined = if active.is_empty() {
            "Idle".to_string()
        } else {
            active.join(" + ")
        };
        **text = format!("ACTIVE LIMBS:\n{joined}");
    }

    if let Ok((mut node, mut border)) = border_q.get_single_mut() {
        if detector.is_mid_trick() {
            let intensity = ((1.0 - detector.time_scale) / 0.85).clamp(0.15, 1.0);
            node.border = UiRect::all(Val::Px(5.0 + intensity * 5.0));
            border.0 = Color::srgba(0.95, 0.68, 0.22, 0.35 + intensity * 0.45);
        } else {
            node.border = UiRect::all(Val::Px(0.0));
            border.0 = Color::srgba(0.95, 0.68, 0.22, 0.0);
        }
    }
}
