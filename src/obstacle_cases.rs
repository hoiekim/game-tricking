//! Named, repeatable runs into every kind of obstacle in the warehouse, for
//! `examples/obstacle_report.rs`, `tests/obstacle_tests.rs` and `--capture-run-video DIR --obstacle-review`.
//!
//! Each case comes in already running at a steady pace (`start`), then keeps its input held, as a
//! player who doesn't react would. Step the world by `DT` to repeat a case exactly.

use rapier3d::prelude::*;

use crate::physics::{BodyPart, LimbInput, ParkourWorld};

/// Time step that every case is played with (s).
pub const DT: f32 = 1.0 / 120.0;

/// How fast the character comes in: thumbstick deflection.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Pace {
    /// About 1.4 m/s.
    Walk,
    /// About 2.2 m/s.
    Jog,
    /// About 5.8 m/s, what the keyboard gives.
    Sprint,
}

impl Pace {
    pub const ALL: [Pace; 3] = [Pace::Walk, Pace::Jog, Pace::Sprint];

    pub fn stick(self) -> f32 {
        match self {
            Pace::Walk => 0.25,
            Pace::Jog => 0.4,
            Pace::Sprint => 1.0,
        }
    }

    pub fn speed(self) -> f32 {
        match self {
            Pace::Walk => 1.4,
            Pace::Jog => 2.2,
            Pace::Sprint => 5.8,
        }
    }

    pub fn name(self) -> &'static str {
        match self {
            Pace::Walk => "walk",
            Pace::Jog => "jog",
            Pace::Sprint => "sprint",
        }
    }
}

/// An obstacle and the line on which the character comes at it.
#[derive(Debug, Clone, Copy)]
pub struct Course {
    pub name: &'static str,
    pub title: &'static str,
    /// Where the line of travel meets the obstacle (x, z).
    pub at: [f32; 2],
    /// Direction of travel (x, z), unit length.
    pub dir: [f32; 2],
    /// Direction from which the obstacle faces the character (x, z), unit length.
    pub normal: [f32; 2],
    /// Which side of the line the camera stands on (+1 = to the right of the direction of travel).
    pub camera_side: f32,
}

const D45: f32 = std::f32::consts::FRAC_1_SQRT_2;

/// Every obstacle, lowest first.
pub const COURSES: [Course; 14] = [
    Course { name: "pallet", title: "One pallet (15 cm)", at: [-8.4, -5.77], dir: [0.0, -1.0], normal: [0.0, 1.0], camera_side: 1.0 },
    Course { name: "ramp_side", title: "Side of the ramp (about 30 cm)", at: [-4.2, -9.62], dir: [-1.0, 0.0], normal: [1.0, 0.0], camera_side: -1.0 },
    Course { name: "pallets", title: "Three pallets (45 cm)", at: [7.5, -16.2], dir: [1.0, 0.0], normal: [-1.0, 0.0], camera_side: 1.0 },
    Course { name: "plinth", title: "Concrete plinth (70 cm)", at: [1.0, -12.3], dir: [0.0, -1.0], normal: [0.0, 1.0], camera_side: 1.0 },
    Course { name: "barrel", title: "Barrel (92 cm)", at: [8.4, -10.8], dir: [1.0, 0.0], normal: [-1.0, 0.0], camera_side: -1.0 },
    Course { name: "rail", title: "Steel rail (96 cm)", at: [5.4, 2.46], dir: [0.0, 1.0], normal: [0.0, -1.0], camera_side: 1.0 },
    Course { name: "crate", title: "Crate (1.1 m)", at: [-5.5, -1.1], dir: [0.0, -1.0], normal: [0.0, 1.0], camera_side: 1.0 },
    Course { name: "crate_angled", title: "Crate at 45 degrees", at: [-5.5, -1.1], dir: [-D45, -D45], normal: [0.0, 1.0], camera_side: -1.0 },
    Course { name: "container", title: "Container (1.5 m)", at: [3.8, -3.5], dir: [1.0, 0.0], normal: [-1.0, 0.0], camera_side: 1.0 },
    Course { name: "wall", title: "Brick wall", at: [-2.0, 6.65], dir: [0.0, 1.0], normal: [0.0, -1.0], camera_side: -1.0 },
    Course { name: "wall_slant", title: "Brick wall at 20 degrees", at: [-2.0, 6.65], dir: [0.34202, 0.93969], normal: [0.0, -1.0], camera_side: -1.0 },
    Course { name: "wall_angled", title: "Brick wall at 45 degrees", at: [-2.0, 6.65], dir: [D45, D45], normal: [0.0, -1.0], camera_side: -1.0 },
    Course { name: "column", title: "Steel column, head-on", at: [-9.39, -15.4], dir: [-1.0, 0.0], normal: [1.0, 0.0], camera_side: -1.0 },
    Course { name: "column_glancing", title: "Steel column with one shoulder", at: [-9.39, -15.02], dir: [-1.0, 0.0], normal: [1.0, 0.0], camera_side: -1.0 },
];

/// One course at one pace.
#[derive(Debug, Clone, Copy)]
pub struct ObstacleCase {
    pub course: &'static Course,
    pub pace: Pace,
}

impl ObstacleCase {
    pub fn all() -> Vec<ObstacleCase> {
        COURSES.iter().flat_map(|course| Pace::ALL.map(|pace| ObstacleCase { course, pace })).collect()
    }

    pub fn find(name: &str) -> Option<ObstacleCase> {
        Self::all().into_iter().find(|c| c.name() == name)
    }

    /// For example `rail-sprint`.
    pub fn name(&self) -> String {
        format!("{}-{}", self.course.name, self.pace.name())
    }

    /// Seconds from the start until the body's center would reach the obstacle's face.
    pub fn arrival(&self) -> f32 {
        match self.pace {
            Pace::Walk => 1.0,
            // The container stands behind the start of this one.
            Pace::Sprint if self.course.name == "rail" => 0.5,
            _ => 0.8,
        }
    }

    /// Length of the case (s).
    pub fn seconds(&self) -> f32 {
        self.arrival() + 2.4
    }

    /// Camera position and target for filming it from close by, slightly from behind.
    pub fn camera(&self, pelvis: [f32; 3]) -> ([f32; 3], [f32; 3]) {
        let c = self.course;
        let along = (pelvis[0] - c.at[0]) * c.dir[0] + (pelvis[2] - c.at[1]) * c.dir[1];
        let across = (pelvis[2] - c.at[1]) * c.dir[0] - (pelvis[0] - c.at[0]) * c.dir[1];
        let (s, a) = (along.clamp(-3.2, 2.5), across.clamp(-1.5, 1.5));
        let right = [-c.dir[1], c.dir[0]];
        let look = [
            c.at[0] + c.dir[0] * s + right[0] * a,
            0.75,
            c.at[1] + c.dir[1] * s + right[1] * a,
        ];
        let (back, side) = (0.9, 2.7 * c.camera_side);
        let eye = [
            look[0] - c.dir[0] * back + right[0] * side,
            1.25,
            look[2] - c.dir[1] * back + right[1] * side,
        ];
        (eye, look)
    }

    /// The input held all the way through.
    pub fn input(&self) -> LimbInput {
        let s = self.pace.stick();
        LimbInput { move_dir: [self.course.dir[0] * s, -self.course.dir[1] * s], ..Default::default() }
    }

    /// The character in its stride, on its way to the obstacle.
    pub fn start(&self) -> ParkourWorld {
        let back = self.pace.speed() * self.arrival();
        let c = self.course;
        ParkourWorld::with_running_start(
            [c.at[0] - c.dir[0] * back, c.at[1] - c.dir[1] * back],
            self.input(),
            2.5,
        )
    }
}

impl ParkourWorld {
    /// The warehouse with the character already in a settled run at `(x, z)`: it runs with
    /// `input` for `seconds` on open floor first, and is then set down here in mid-stride.
    pub fn with_running_start(at: [f32; 2], input: LimbInput, seconds: f32) -> Self {
        let mut w = Self::new_runway_at(vector![0.0, 0.94, 0.0]);
        w.facing_yaw = (-input.move_dir[0]).atan2(input.move_dir[1]);
        let turn = Rotation::new(vector![0.0, w.facing_yaw, 0.0]);
        w.launch_body(vector![0.0, 0.94, 0.0], turn, Vector::zeros(), Vector::zeros());
        w.prev_feet_grounded = true;
        for _ in 0..(seconds / DT) as usize {
            w.step(DT, input);
        }
        w.move_to_warehouse(at);
        w
    }

    /// The first body part that touches an upright face of something (a wall, a crate, a rail).
    pub fn touches_obstacle(&self) -> Option<BodyPart> {
        let toes = [BodyPart::LeftShin, BodyPart::RightShin].into_iter().zip(self.rig.toes);
        let mut parts = BodyPart::ALL.into_iter().zip(self.rig.colliders).chain(toes);
        let touches = |collider: ColliderHandle| {
            self.narrow_phase.contact_pairs_with(collider).any(|pair| {
                pair.has_any_active_contact
                    && pair.manifolds.iter().any(|m| {
                        m.data.normal.y.abs() < 0.55 && m.points.iter().any(|p| p.dist < 0.005)
                    })
            })
        };
        parts.find(|&(_, collider)| touches(collider)).map(|(part, _)| part)
    }

    /// How deep the bones of the visible body are inside something solid other than the floor (m).
    pub fn visible_depth_in_obstacles(&self) -> f32 {
        use crate::character::RigBone as B;
        let j = self.rendered_bones().joints();
        // Joints and the middles of the long bones.
        let mids = [
            (B::Pelvis, B::Chest),
            (B::Neck, B::Head),
            (B::LeftUpperArm, B::LeftForearm),
            (B::LeftForearm, B::LeftHand),
            (B::RightUpperArm, B::RightForearm),
            (B::RightForearm, B::RightHand),
            (B::LeftThigh, B::LeftShin),
            (B::LeftShin, B::LeftFoot),
            (B::LeftFoot, B::LeftToe),
            (B::RightThigh, B::RightShin),
            (B::RightShin, B::RightFoot),
            (B::RightFoot, B::RightToe),
        ]
        .map(|(a, b)| (j[a as usize] + j[b as usize]) * 0.5);
        let mut worst = 0.0_f32;
        for p in j.iter().chain(&mids) {
            let q = point![p.x, p.y, p.z];
            for (_, c) in self.collider_set.iter().filter(|(_, c)| c.parent().is_none()) {
                // The floor is the only solid that lies wholly below zero.
                if c.compute_aabb().maxs.y < 0.01 {
                    continue;
                }
                let proj = c.shape().project_point(c.position(), &q, false);
                if proj.is_inside {
                    worst = worst.max((proj.point - q).norm());
                }
            }
        }
        worst
    }
}
