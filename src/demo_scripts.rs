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
            DemoSequence::Corkscrew => 2.2,
            DemoSequence::CartFull => 2.6,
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
                // Phase 1 (0.00..0.55s): Sprint forward to build momentum
                if t < 0.55 {
                    LimbInput {
                        move_dir: [0.0, 1.0],
                        ..Default::default()
                    }
                }
                // Phase 2 (0.55..0.72s): J-step plant + kick right leg up + swing arms up + arch back-left + push off!
                else if t < 0.72 {
                    LimbInput {
                        move_dir: [-0.25, 0.8],
                        torso_pitch: -0.85,
                        torso_roll: -0.45,
                        arm_raise: 1.0,
                        kick_right: true,
                        head_turn: -0.6,
                        push_off: true,
                        ..Default::default()
                    }
                }
                // Phase 3 (0.72..1.45s): Airborne! Turn head left sharply + wrap/tuck arms tight to accelerate corkscrew twist
                else if t < 1.45 {
                    LimbInput {
                        head_turn: -1.0,
                        arm_tuck: true,
                        torso_pitch: -0.35,
                        torso_roll: -0.25,
                        ..Default::default()
                    }
                }
                // Phase 4 (1.45..2.20s): Open arms (untuck) to slow spin, spot ground, and stick the landing
                else {
                    LimbInput {
                        move_dir: [0.0, 0.2],
                        ..Default::default()
                    }
                }
            }
            DemoSequence::CartFull => {
                // Phase 1 (0.00..0.48s): Sprint forward to build horizontal speed
                if t < 0.48 {
                    LimbInput {
                        move_dir: [0.0, 1.0],
                        ..Default::default()
                    }
                }
                // Phase 2 (0.48..0.84s): Bend torso forward/left and reach hands down to plant on ground -> triggers MID-TRICK!
                else if t < 0.84 {
                    LimbInput {
                        move_dir: [0.0, 0.9],
                        torso_pitch: 1.0,
                        torso_roll: -0.85,
                        arm_raise: -1.0,
                        ..Default::default()
                    }
                }
                // Phase 3 (0.84..1.05s): Kick both legs up & over while pushing off planted hands -> Cartwheel snap into Full launch!
                else if t < 1.05 {
                    LimbInput {
                        move_dir: [0.0, 0.6],
                        torso_pitch: 0.4,
                        torso_roll: -0.9,
                        arm_raise: -0.5,
                        kick_left: true,
                        kick_right: true,
                        head_turn: -0.75,
                        push_off: true,
                        ..Default::default()
                    }
                }
                // Phase 4 (1.05..1.85s): Airborne! Swing arms in -> wrap tight (tuck) + turn head sharply for full 360+ twist
                else if t < 1.85 {
                    LimbInput {
                        head_turn: -1.0,
                        arm_tuck: true,
                        torso_pitch: -0.2,
                        torso_roll: -0.35,
                        ..Default::default()
                    }
                }
                // Phase 5 (1.85..2.60s): Untuck to spot ground and land cleanly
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
