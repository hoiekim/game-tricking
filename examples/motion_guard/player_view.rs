//! The player's own camera, for the scenes about it. The swing round behind the character, the
//! steering relative to the view and the turning over come from the game's modules; the distance
//! and the easing around them repeat `camera_follow_system` in `src/main.rs`, without the small
//! extras (sway, slow motion, field of view).

use bevy::math::{Mat3, Quat, Vec3};
use game_tricking::chase_camera::{ChaseCamera, Motion};
use game_tricking::falling::FallPhase;
use game_tricking::inversion_camera::{trunk_up, InversionCamera};
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry};

const DISTANCE: f32 = 3.45;
const HEIGHT: f32 = 0.32;
const PITCH: f32 = 0.08;

pub struct PlayerView {
    chase: ChaseCamera,
    inversion: InversionCamera,
    /// Whether the picture turns over with the body (`INV CAM`).
    turns_over: bool,
    orbit: f32,
    eye: Vec3,
    look: Vec3,
    motion: Motion,
    started: bool,
}

/// Where a camera is and how it is turned (looking along its -Z, with +Y up).
#[derive(Clone, Copy, Debug)]
pub struct Eye {
    pub at: Vec3,
    pub turned: Quat,
}

impl Eye {
    pub fn ahead(&self) -> Vec3 {
        self.turned * Vec3::NEG_Z
    }

    /// Compass direction the camera looks in, like `facing_yaw` (rad).
    pub fn yaw(&self) -> f32 {
        let d = self.ahead();
        (-d.x).atan2(-d.z)
    }
}

impl PlayerView {
    pub fn new(turns_over: bool) -> Self {
        Self {
            chase: ChaseCamera::default(),
            inversion: InversionCamera::default(),
            turns_over,
            orbit: 0.0,
            eye: Vec3::ZERO,
            look: Vec3::NEG_Z,
            motion: Motion { grounded: true, ..Default::default() },
            started: false,
        }
    }

    /// The player's keys, held relative to the picture, as the simulation takes them.
    pub fn steer(&mut self, mut keys: LimbInput, dt: f32) -> LimbInput {
        let d = (self.look - self.eye).normalize_or(Vec3::NEG_Z);
        keys.move_dir = self.chase.steer(keys.move_dir, (-d.x).atan2(-d.z), self.orbit, self.motion, dt);
        keys
    }

    pub fn follow(&mut self, world: &ParkourWorld, now: &PhysicsTelemetry, keys: &LimbInput, in_trick: bool, dt: f32) -> Eye {
        self.motion = Motion {
            facing_yaw: now.facing_yaw,
            speed: now.speed_horiz,
            grounded: now.feet_grounded,
            in_trick,
            fallen: now.fall_phase != FallPhase::None,
        };
        self.orbit = self.chase.follow(self.orbit, self.motion, dt);
        let neck = world.measure_joint_angles().neck[1];
        let yaw = self.orbit + self.chase.head_panned(neck, keys.head_turn.abs() > 0.05, dt);
        let head = Vec3::from_array(world.part_pose(BodyPart::Head).translation);
        let pivot = Vec3::new(head.x, head.y.max(0.42), head.z);
        let v = now.pelvis_vel;
        let look = pivot + Vec3::new(0.18 * v[0], (0.08 * v[1]).clamp(-0.18, 0.35) - 0.08, 0.18 * v[2]);
        let away = Vec3::new(yaw.sin() * PITCH.cos(), PITCH.sin(), yaw.cos() * PITCH.cos());
        let mut eye = pivot + DISTANCE * away + HEIGHT * Vec3::Y;
        eye.y = eye.y.max(0.68);
        if std::mem::replace(&mut self.started, true) {
            self.eye = self.eye.lerp(eye, 1.0 - (-dt * 8.5).exp());
            self.look = self.look.lerp(look, 1.0 - (-dt * 12.5).exp());
        } else {
            (self.eye, self.look) = (eye, look);
        }
        let ahead = (self.look - self.eye).normalize_or(Vec3::NEG_Z);
        let up = self.inversion.update(dt, trunk_up(world), ahead, self.turns_over);
        let right = ahead.cross(up).normalize_or(Vec3::X);
        let turned = Quat::from_mat3(&Mat3::from_cols(right, right.cross(ahead), -ahead));
        Eye { at: self.eye, turned }
    }
}
