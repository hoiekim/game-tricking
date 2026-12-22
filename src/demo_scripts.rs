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
                // Phase 2 (0.44..0.60s): J-step plant + visible right swing-leg kick & arms rising BEFORE toe-off!
                else if t < 0.60 {
                    LimbInput {
                        move_dir: [-0.15, 0.85],
                        torso_pitch: -0.75,
                        torso_roll: -0.35,
                        arm_raise: 1.0,
                        kick_right: true,
                        head_turn: -0.45,
                        ..Default::default()
                    }
                }
                // Phase 3 (0.60..0.72s): Single-leg ground push-off into diagonal back-off-axis corkscrew launch!
                else if t < 0.72 {
                    LimbInput {
                        move_dir: [-0.20, 0.75],
                        torso_pitch: -0.80,
                        torso_roll: -0.45,
                        arm_raise: 1.0,
                        kick_right: true,
                        head_turn: -0.75,
                        push_off: true,
                        ..Default::default()
                    }
                }
                // Phase 4 (0.72..1.34s): Airborne slow-mo! Turn head left + tight pencil wrap (arms across chest, legs pinched)
                else if t < 1.34 {
                    LimbInput {
                        head_turn: -1.0,
                        arm_tuck: true,
                        torso_pitch: -0.15,
                        torso_roll: -0.20,
                        ..Default::default()
                    }
                }
                // Phase 5 (1.34..2.10s): Open arms, spot floor, absorb impact in cushioned landing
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
