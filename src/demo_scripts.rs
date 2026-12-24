use crate::physics::LimbInput;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DemoSequence {
    RunOnly,
    Corkscrew,
    CartFull,
}

impl DemoSequence {
    pub fn name(&self) -> &'static str {
        match self {
            DemoSequence::RunOnly => "Running Baseline (No Slow-Mo)",
            DemoSequence::Corkscrew => "Corkscrew (Limb-Driven Playtest)",
            DemoSequence::CartFull => "Cart-Full (Hand-Plant -> Full Twist)",
        }
    }

    pub fn duration(&self) -> f32 {
        match self {
            DemoSequence::RunOnly => 1.5,
            DemoSequence::Corkscrew => 2.1,
            DemoSequence::CartFull => 2.4,
        }
    }

    /// Returns the exact raw `LimbInput` a player presses at simulation time `t` (seconds).
    pub fn sample_input(&self, t: f32) -> LimbInput {
        match self {
            DemoSequence::RunOnly => LimbInput {
                move_dir: [0.0, 1.0],
                ..Default::default()
            },
            DemoSequence::Corkscrew => {
                // Phase 1 (0.00..0.44s): Sprint forward to build momentum
                if t < 0.44 {
                    LimbInput {
                        move_dir: [0.0, 1.0],
                        ..Default::default()
                    }
                }
                // Phase 2 (0.44..0.60s): Push with the kick, the arch and the arms together. The legs
                // coil first and the limbs are thrown as they extend, which is where the spin comes from.
                else if t < 0.60 {
                    LimbInput {
                        move_dir: [-0.15, 0.85],
                        torso_pitch: -0.80,
                        torso_roll: -0.20,
                        arm_raise: 1.0,
                        kick_right: true,
                        head_turn: -0.75,
                        push_off: true,
                        ..Default::default()
                    }
                }
                // Phase 3 (0.60..1.40s): Toe-off at about 0.75 s, then airborne slow-mo! Turn head left + tight pencil wrap (arms across chest, legs pinched)
                else if t < 1.40 {
                    LimbInput {
                        head_turn: -1.0,
                        arm_tuck: true,
                        torso_pitch: -0.15,
                        torso_roll: -0.20,
                        ..Default::default()
                    }
                }
                // Phase 4 (1.40..2.10s): Open arms, spot floor, absorb impact in cushioned landing
                else {
                    LimbInput {
                        move_dir: [0.0, 0.15],
                        ..Default::default()
                    }
                }
            }
            DemoSequence::CartFull => {
                // Phase 1 (0.00..0.38s): Sprint forward to build horizontal speed
                if t < 0.38 {
                    LimbInput {
                        move_dir: [0.0, 1.0],
                        ..Default::default()
                    }
                }
                // Phase 2 (0.38..0.78s): Brisk straight-arm weight-bearing cartwheel through handstand -> Hand-Plant Slow-Mo!
                else if t < 0.78 {
                    LimbInput {
                        move_dir: [0.0, 0.9],
                        torso_pitch: 0.65,
                        torso_roll: -1.0,
                        arm_raise: -1.0,
                        ..Default::default()
                    }
                }
                // Phase 3 (0.78..0.90s): Legs whip over past vertical & hands push off floor -> rising Full launch!
                else if t < 0.90 {
                    LimbInput {
                        move_dir: [0.0, 0.6],
                        torso_pitch: 0.20,
                        torso_roll: -1.0,
                        arm_raise: -0.5,
                        kick_left: true,
                        kick_right: true,
                        head_turn: -0.90,
                        push_off: true,
                        ..Default::default()
                    }
                }
                // Phase 4 (0.90..1.38s): Airborne slow-mo! Tight chest-wrap + pinched straight legs + 360+ Full twist
                else if t < 1.38 {
                    LimbInput {
                        head_turn: -1.0,
                        arm_tuck: true,
                        torso_pitch: -0.15,
                        torso_roll: -0.25,
                        ..Default::default()
                    }
                }
                // Phase 5 (1.38..2.20s): Open early, spot concrete tiles, absorb impact & stick upright landing!
                else {
                    LimbInput {
                        move_dir: [0.0, 0.15],
                        ..Default::default()
                    }
                }
            }
        }
    }
}

/// Input over time (s) of one scripted push-off.
pub type PushScript = fn(f32) -> LimbInput;

fn bend(pitch: f32, roll: f32, push: bool) -> LimbInput {
    LimbInput { torso_pitch: pitch, torso_roll: roll, push_off: push, ..Default::default() }
}

/// Scripted push-offs for `examples/push_report.rs` and `--capture-run-video DIR --push-review`:
/// (name, start height above the floor, script). The push is pressed in each, from different
/// stances and at different moments of a bend.
pub const PUSH_CASES: [(&str, f32, PushScript); 17] = [
    ("stand", 0.0, |t| bend(0.0, 0.0, (0.5..0.6).contains(&t))),
    ("crouched", 0.0, |t| LimbInput {
        arm_tuck: t < 0.62,
        push_off: (0.6..0.7).contains(&t),
        ..Default::default()
    }),
    ("run", 0.0, |t| LimbInput {
        move_dir: [0.0, if t < 1.0 { 1.0 } else { 0.0 }],
        push_off: (0.7..0.8).contains(&t),
        ..Default::default()
    }),
    ("midair", 0.0, |t| bend(0.0, 0.0, (0.3..0.4).contains(&t) || (0.85..0.95).contains(&t))),
    ("drop_push_in_air", 1.5, |t| bend(0.0, 0.0, (0.15..0.25).contains(&t))),
    ("drop_push_at_landing", 1.5, |t| bend(0.0, 0.0, (0.50..0.60).contains(&t))),
    ("one_foot", 0.0, |t| LimbInput {
        kick_right: (0.2..1.0).contains(&t),
        push_off: (0.6..0.7).contains(&t),
        ..Default::default()
    }),
    ("bend_done", 0.0, |t| bend(if (0.2..1.6).contains(&t) { 1.0 } else { 0.0 }, 0.0, (1.0..1.1).contains(&t))),
    ("arch_done", 0.0, |t| bend(if (0.2..1.6).contains(&t) { -1.0 } else { 0.0 }, 0.0, (1.0..1.1).contains(&t))),
    ("roll_done", 0.0, |t| bend(0.0, if (0.2..1.6).contains(&t) { 1.0 } else { 0.0 }, (1.0..1.1).contains(&t))),
    ("bend_during", 0.0, |t| bend(if (0.5..0.8).contains(&t) { 1.0 } else { 0.0 }, 0.0, (0.5..0.6).contains(&t))),
    ("arch_during", 0.0, |t| bend(if (0.5..0.8).contains(&t) { -1.0 } else { 0.0 }, 0.0, (0.5..0.6).contains(&t))),
    ("roll_during", 0.0, |t| bend(0.0, if (0.5..0.8).contains(&t) { 1.0 } else { 0.0 }, (0.5..0.6).contains(&t))),
    ("arch_flip_tuck", 0.0, |t| LimbInput {
        torso_pitch: if (0.5..1.2).contains(&t) { -1.0 } else { 0.0 },
        arm_raise: if (0.5..0.85).contains(&t) { 1.0 } else { 0.0 },
        push_off: (0.5..0.6).contains(&t),
        arm_tuck: (0.88..1.75).contains(&t),
        ..Default::default()
    }),
    ("bend_flip_tuck", 0.0, |t| LimbInput {
        torso_pitch: if (0.5..1.2).contains(&t) { 1.0 } else { 0.0 },
        push_off: (0.5..0.6).contains(&t),
        arm_tuck: (0.88..1.75).contains(&t),
        ..Default::default()
    }),
    ("lean_forward", 0.0, |t| LimbInput {
        torso_pitch: if (0.2..1.6).contains(&t) { 0.3 } else { 0.0 },
        push_off: (1.0..1.1).contains(&t),
        ..Default::default()
    }),
    ("turn_during", 0.0, |t| LimbInput {
        head_turn: if (0.5..1.2).contains(&t) { -1.0 } else { 0.0 },
        push_off: (0.5..0.6).contains(&t),
        ..Default::default()
    }),
];
