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
            DemoSequence::CartFull => 3.3,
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
                // Phase 1 (0.00..0.23s): Sprint forward to build momentum
                if t < 0.234 {
                    LimbInput {
                        move_dir: [0.0, 1.0],
                        ..Default::default()
                    }
                }
                // Phase 2 (0.23..0.60s): Push with the kick, the arch and the arms together. The legs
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
                // Phase 3 (0.60..1.18s): Toe-off at about 0.80 s, then airborne slow-mo! Turn head left + tight pencil wrap (arms across chest, legs pinched)
                else if t < 1.177 {
                    LimbInput {
                        head_turn: -1.0,
                        arm_tuck: true,
                        torso_pitch: -0.15,
                        torso_roll: -0.20,
                        ..Default::default()
                    }
                }
                // Phase 4 (1.18..2.10s): Let go of the tuck and the head just before the floor: open arms, spot floor, absorb impact in cushioned landing
                else {
                    LimbInput {
                        move_dir: [0.0, 0.15],
                        ..Default::default()
                    }
                }
            }
            DemoSequence::CartFull => {
                // Phase 1 (0.00..0.38s): Sprint forward to build horizontal speed
                if t < 0.380 {
                    LimbInput {
                        move_dir: [0.0, 1.0],
                        ..Default::default()
                    }
                }
                // Phase 2 (0.38..0.72s): Grounded lunge (no foot slide!) -> straight-arm cartwheel handstand
                else if t < 0.720 {
                    LimbInput {
                        move_dir: [0.0, 0.9],
                        torso_pitch: 0.65,
                        torso_roll: -1.0,
                        arm_raise: -1.0,
                        ..Default::default()
                    }
                }
                // Phase 3 (0.72..1.01s): Pass through handstand and press sweet-spot push (at vertical 180 deg, t=0.92s)
                else if t < 1.010 {
                    LimbInput {
                        move_dir: [0.0, 0.5],
                        torso_pitch: if t >= 0.920 { 0.15 } else { 0.0 },
                        torso_roll: -0.6,
                        kick_left: t >= 0.920,
                        kick_right: t >= 0.920,
                        head_turn: if t >= 0.920 { -0.90 } else { 0.0 },
                        push_off: t >= 0.920,
                        ..Default::default()
                    }
                }
                // Phase 4 (1.01..1.90s): Turn the head and tuck for the Full Twist
                else if t < 1.900 {
                    LimbInput {
                        head_turn: -1.0,
                        arm_tuck: true,
                        torso_pitch: -0.15,
                        torso_roll: -0.20,
                        ..Default::default()
                    }
                }
                // Phase 5 (1.90..3.30s): Open, look for the floor, land and stand
                else {
                    LimbInput::default()
                }
            }
        }
    }
}

/// The cartwheel of the Cart-Full with a sweet-spot push, and then `keys` alone until opening.
fn after_the_hands(t: f32, keys: LimbInput) -> LimbInput {
    let input = DemoSequence::CartFull.sample_input(t);
    match t {
        t if t < 0.720 => input,
        t if t < 1.010 => LimbInput { head_turn: 0.0, torso_roll: if t >= 0.920 { 0.0 } else { input.torso_roll }, ..input },
        t if t < 1.900 => keys,
        _ => LimbInput::default(),
    }
}

/// A tap of the head after the push, and then a tuck: a cart-front.
pub fn cart_front(t: f32) -> LimbInput {
    let head = if t < 1.130 { -1.0 } else { 0.0 };
    after_the_hands(t, LimbInput { head_turn: head, arm_tuck: t > 1.250, ..Default::default() })
}

/// The same with the back bent as well: a tighter ball.
pub fn cart_front_bent(t: f32) -> LimbInput {
    let keys = cart_front(t);
    LimbInput { torso_pitch: if keys.arm_tuck && t > 1.010 { 1.0 } else { keys.torso_pitch }, ..keys }
}

/// Sweet-spot push + ARCH + TUCK: a round-off back tuck out of a cartwheel.
pub fn cart_back_tuck(t: f32) -> LimbInput {
    after_the_hands(t, LimbInput { torso_pitch: -1.0, arm_tuck: true, ..Default::default() })
}

/// Tuck alone after the push: a jump with the knees up.
pub fn cartwheel_and_tuck(t: f32) -> LimbInput {
    after_the_hands(t, LimbInput { arm_tuck: true, ..Default::default() })
}

/// Early push before handstand: a clean blocked jump out of a cartwheel.
pub fn cartwheel_and_jump(t: f32) -> LimbInput {
    if t < 0.380 {
        LimbInput {
            move_dir: [0.0, 1.0],
            ..Default::default()
        }
    } else if t < 0.720 {
        LimbInput {
            move_dir: [0.0, 0.9],
            torso_pitch: 0.65,
            torso_roll: -1.0,
            arm_raise: -1.0,
            ..Default::default()
        }
    } else if t < 1.010 {
        LimbInput {
            move_dir: [0.0, 0.5],
            torso_pitch: 0.15,
            torso_roll: -0.6,
            kick_left: true,
            kick_right: true,
            push_off: true,
            ..Default::default()
        }
    } else {
        LimbInput::default()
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

/// How a case of `INVERSION_CASES` starts when it doesn't start on its feet: in the air at `height`
/// above the floor, turned by the Euler angles `rot` and spinning at `spin` (rad/s).
#[derive(Clone, Copy)]
pub struct ThrownStart {
    pub height: f32,
    pub rot: [f32; 3],
    pub vel: [f32; 3],
    pub spin: [f32; 3],
}

/// One move that turns the body over, or nearly does, for checking the inversion-following camera.
pub struct InversionCase {
    pub name: &'static str,
    /// Length in simulated seconds.
    pub seconds: f32,
    /// How often the camera has to turn over and back.
    pub inversions: usize,
    pub thrown: Option<ThrownStart>,
    pub script: PushScript,
}

fn sprint() -> LimbInput {
    LimbInput { move_dir: [0.0, 1.0], ..Default::default() }
}

/// Sprint, then `launch` with the push, then `air` until `open`, then nothing.
fn running_trick(t: f32, launch: LimbInput, air: LimbInput, open: f32) -> LimbInput {
    match t {
        t if t < 0.40 => sprint(),
        t if t < 0.54 => LimbInput { move_dir: [0.0, 1.0], push_off: true, ..launch },
        t if t < open => LimbInput { arm_tuck: true, ..air },
        _ => LimbInput::default(),
    }
}

/// Moves for `tests/inversion_camera_tests.rs` and `--capture-demo-video DIR --inversion-review`.
pub const INVERSION_CASES: [InversionCase; 12] = [
    InversionCase {
        name: "front_flip",
        seconds: 2.0,
        inversions: 1,
        thrown: None,
        script: |t| running_trick(t, bend(1.0, 0.0, false), bend(1.0, 0.0, false), 1.12),
    },
    InversionCase {
        name: "back_flip",
        seconds: 2.0,
        inversions: 1,
        thrown: None,
        script: |t| match t {
            t if t < 0.3 => LimbInput::default(),
            t if t < 0.44 => LimbInput { arm_raise: 1.0, ..bend(-1.0, 0.0, true) },
            t if t < 1.26 => LimbInput { arm_tuck: true, ..bend(-1.0, 0.0, false) },
            _ => LimbInput::default(),
        },
    },
    InversionCase {
        name: "side_flip",
        seconds: 2.0,
        inversions: 1,
        thrown: None,
        script: |t| running_trick(t, bend(0.0, 1.0, false), bend(0.0, 1.0, false), 1.16),
    },
    InversionCase {
        name: "cartwheel",
        seconds: 2.0,
        inversions: 1,
        thrown: None,
        script: |t| match t {
            t if t < 0.38 => sprint(),
            t if t < 1.0 => LimbInput {
                move_dir: [0.0, 0.9],
                arm_raise: -1.0,
                ..bend(0.65, -1.0, false)
            },
            _ => LimbInput::default(),
        },
    },
    InversionCase {
        name: "corkscrew",
        seconds: 2.1,
        inversions: 1,
        thrown: None,
        script: |t| DemoSequence::Corkscrew.sample_input(t),
    },
    InversionCase {
        name: "cart_full",
        seconds: 2.4,
        inversions: 2,
        thrown: None,
        script: |t| DemoSequence::CartFull.sample_input(t),
    },
    InversionCase {
        // Swings round level with the floor and never goes over its head.
        name: "b_twist",
        seconds: 2.0,
        inversions: 0,
        thrown: None,
        script: |t| {
            let head = LimbInput { head_turn: -1.0, ..Default::default() };
            running_trick(t, LimbInput { torso_pitch: 0.75, ..head }, head, 1.36)
        },
    },
    InversionCase {
        name: "safety_roll",
        seconds: 2.2,
        inversions: 0,
        thrown: Some(ThrownStart { height: 2.2, rot: [0.0; 3], vel: [0.0, 0.0, -4.0], spin: [0.0; 3] }),
        script: |t| LimbInput { torso_pitch: if t < 0.9 { 0.9 } else { 0.0 }, ..sprint() },
    },
    InversionCase {
        name: "two_cartwheels",
        seconds: 3.0,
        inversions: 2,
        thrown: None,
        script: |t| match t {
            t if t < 0.3 => LimbInput::default(),
            t if t < 1.8 => LimbInput { arm_raise: -1.0, kick_right: t < 0.8, ..bend(1.0, 0.0, false) },
            _ => LimbInput::default(),
        },
    },
    InversionCase {
        name: "off_axis_fall",
        seconds: 3.0,
        inversions: 1,
        thrown: Some(ThrownStart {
            height: 2.0,
            rot: [0.0, 0.3, 0.7],
            vel: [0.8, 2.4, 0.0],
            spin: [1.0, 0.8, 4.2],
        }),
        script: |_| LimbInput { arm_tuck: true, ..Default::default() },
    },
    InversionCase {
        name: "head_first_fall",
        seconds: 3.0,
        inversions: 1,
        thrown: Some(ThrownStart { height: 2.4, rot: [-2.9, 0.0, 0.0], vel: [0.0; 3], spin: [0.0; 3] }),
        script: |_| LimbInput::default(),
    },
    InversionCase {
        name: "bends_and_leans",
        seconds: 3.0,
        inversions: 0,
        thrown: None,
        script: |t| match t {
            t if t < 0.3 => LimbInput::default(),
            t if t < 1.2 => bend(1.0, 0.0, false),
            t if t < 2.0 => bend(-1.0, 1.0, false),
            _ => bend(0.0, -1.0, false),
        },
    },
];

impl InversionCase {
    /// The world at the start of the case.
    pub fn start(&self) -> crate::physics::ParkourWorld {
        use rapier3d::prelude::{Rotation, Vector};
        let mut world = crate::physics::ParkourWorld::new_at(Vector::new(0.0, 0.94, 2.5));
        if let Some(s) = self.thrown {
            for _ in 0..10 {
                world.step(1.0 / 60.0, LimbInput::default());
            }
            world.launch_body(
                Vector::new(0.0, s.height, 2.5),
                Rotation::from_euler_angles(s.rot[0], s.rot[1], s.rot[2]),
                Vector::from(s.vel),
                Vector::from(s.spin),
            );
        }
        world
    }
}

/// One scene for checking the camera near walls and obstacles. The script's `move_dir` is the
/// player's own `[right, forward]`, relative to the camera.
pub struct RoomCase {
    pub name: &'static str,
    /// Where on the warehouse floor (x, z) the character starts, facing -Z.
    pub start: [f32; 2],
    pub seconds: f32,
    /// Camera preset and tilt for the video (the tests go through all of them).
    pub preset: usize,
    pub tilt: f32,
    pub script: PushScript,
}

fn steer(right: f32, forward: f32) -> LimbInput {
    LimbInput { move_dir: [right, forward], ..Default::default() }
}

/// Scenes for `tests/camera_room_tests.rs` and `--capture-steer-video DIR --obstacles`.
pub const ROOM_CASES: [RoomCase; 6] = [
    // A wall right behind the character, who then runs away from it.
    RoomCase {
        name: "wall_behind",
        start: [-1.0, 6.2],
        seconds: 3.0,
        preset: 0,
        tilt: 0.06,
        script: |t| if t < 1.2 { LimbInput::default() } else { steer(0.0, 1.0) },
    },
    // Setting off away from the container beside them: the camera swings to the container's side.
    RoomCase {
        name: "container_beside",
        start: [2.9, -3.5],
        seconds: 3.5,
        preset: 0,
        tilt: -0.18,
        script: |t| if t < 0.5 { LimbInput::default() } else { steer(-1.0, 0.0) },
    },
    // Down the gap between the container and the wall with its columns, then round the corner.
    RoomCase {
        name: "container_gap",
        start: [8.8, 2.0],
        seconds: 4.5,
        preset: 1,
        tilt: 0.06,
        script: |t| if t < 1.7 { steer(0.0, 1.0) } else { steer(-1.0, 0.0) },
    },
    // All the way round close to the columns, and too close, ending up among them.
    RoomCase { name: "columns", start: [-3.2, -0.2], seconds: 8.5, preset: 0, tilt: 0.06, script: |_| steer(-0.4, 0.0) },
    RoomCase { name: "columns_wide", start: [-4.6, -0.2], seconds: 5.5, preset: 2, tilt: 0.06, script: |_| steer(-0.4, 0.0) },
    // A back flip towards a wall.
    RoomCase {
        name: "flip_at_wall",
        start: [-1.0, 5.2],
        seconds: 3.0,
        preset: 0,
        tilt: 0.06,
        script: |t| match t {
            t if t < 0.3 => LimbInput::default(),
            t if t < 0.44 => LimbInput { arm_raise: 1.0, ..bend(-1.0, 0.0, true) },
            t if t < 1.26 => LimbInput { arm_tuck: true, ..bend(-1.0, 0.0, false) },
            _ => LimbInput::default(),
        },
    },
];
