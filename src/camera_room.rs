//! Keeps the camera out of walls, columns and containers, and the character in its view.
//!
//! The orbit says where the camera would like to be. From there:
//!
//! - It slides along the inside of the hall instead of going through the outer walls.
//! - When something solid stands between it and the character's head or trunk, it comes in front of
//!   that. It looks a little to both sides too, so it is already drawing in when a swing brings a
//!   container into the way, and it eases back out only once the way has been clear for a moment.
//! - With no room behind (a wall at the character's back) it goes up and looks down over them,
//!   rather than into them.
//! - Columns and rails are too thin to hide the character for long. The camera goes round them but
//!   doesn't draw in for them unless one stays in the way.

use bevy::math::{Quat, Vec3};
use rapier3d::parry::query::ShapeCastOptions;
use rapier3d::prelude::*;

use crate::physics::ParkourWorld;

/// Camera presets around the head: distance, pitch added to the orbit's, height added.
/// Close parkour chase, low hero skate-style, wide arena.
pub const CAMERA_PRESETS: [(f32, f32, f32); 3] = [(3.45, 0.02, 0.32), (2.85, -0.06, 0.14), (6.6, 0.22, 1.75)];

/// Room kept round the camera: the corner of the picture's near edge is 0.18 m from its centre.
pub const CAMERA_RADIUS: f32 = 0.20;
/// Room kept beside the line from the character to the camera.
const SIGHT_RADIUS: f32 = 0.26;
/// How far to the sides (rad) the camera looks for things about to come in the way.
const LOOK_ASIDE: f32 = 0.90;
const LOOKS_PER_SIDE: i32 = 8;
/// Coming in (1/s, and at most m/s), going out again (1/s), and how long the way must be clear
/// before going out (s).
const DRAW_IN: f32 = 10.0;
const DRAW_IN_MAX: f32 = 9.0;
const EASE_OUT: f32 = 2.5;
const CLEAR_WAIT: f32 = 0.5;
/// How long a column may stay in the way (s).
const POST_PATIENCE: f32 = 0.6;
/// Nearest the camera follows level behind the character (m). With less room than that it moves
/// over to looking down past them from `CLOSE_UP` above the head, all the way over once there is
/// only `CLOSEST_LEVEL` left. It then looks as far ahead as keeps the head `HEAD_LOW` and the feet
/// `FEET_LOW` (rad) below the middle of the picture at most; its bottom edge is at 0.54.
const NEAREST_LEVEL: f32 = 1.7;
const CLOSEST_LEVEL: f32 = 0.4;
const CLOSE_UP: f32 = 1.4;
const HEAD_LOW: f32 = 0.33;
const FEET_LOW: f32 = 0.45;
/// Nearer than this (m) the camera looks more and more at the middle of the body than at the head.
const WHOLE_BODY_FROM: f32 = 2.6;

#[derive(Debug, Clone, Copy)]
pub struct CameraRoom {
    /// Share of the way out to where the orbit wants the camera (0..1).
    reach: f32,
    clear_for: f32,
    behind_post: f32,
    /// How far the camera has gone over to looking from close above (0..1).
    close: f32,
}

impl Default for CameraRoom {
    fn default() -> Self {
        Self { reach: 1.0, clear_for: 0.0, behind_post: 0.0, close: 0.0 }
    }
}

/// Columns and rails: things one can see past.
fn is_post(collider: &Collider) -> bool {
    collider.shape().as_cuboid().is_some_and(|c| c.half_extents.x.min(c.half_extents.z) < 0.22)
}

/// Share of the way from `from` to `to` (0..1) that a ball of `radius` gets before something solid
/// stops it, counting only posts or only everything else.
fn clear_share(world: &ParkourWorld, from: Vec3, to: Vec3, radius: f32, posts: bool) -> f32 {
    let wanted = |_: ColliderHandle, c: &Collider| is_post(c) == posts;
    let way = to - from;
    world
        .query_pipeline
        .cast_shape(
            &world.rigid_body_set,
            &world.collider_set,
            &Isometry::translation(from.x, from.y, from.z),
            &vector![way.x, way.y, way.z],
            &Ball::new(radius),
            ShapeCastOptions::with_max_time_of_impact(1.0),
            ParkourWorld::env_query_filter().predicate(&wanted),
        )
        .map_or(1.0, |(_, hit)| hit.time_of_impact.clamp(0.0, 1.0))
}

/// `p` moved out of anything solid nearer than `radius`.
fn moved_clear(world: &ParkourWorld, mut p: Vec3, radius: f32) -> Vec3 {
    for _ in 0..4 {
        let Some((_, near)) = world.query_pipeline.project_point(
            &world.rigid_body_set,
            &world.collider_set,
            &point![p.x, p.y, p.z],
            false,
            ParkourWorld::env_query_filter(),
        ) else {
            break;
        };
        let out = p - Vec3::new(near.point.x, near.point.y, near.point.z);
        let gap = if near.is_inside { -out.length() } else { out.length() };
        if gap >= radius - 1e-3 {
            break;
        }
        let dir = (if near.is_inside { -out } else { out }).normalize_or(Vec3::Y);
        p += dir * (radius - gap);
    }
    p
}

/// `to` slid to the inside of the hall. The camera stays inside the line of the columns, except
/// that with the character in among them it can still get behind.
fn inside_hall(from: Vec3, to: Vec3) -> Vec3 {
    let side = (from.x.abs() + 0.3).clamp(9.1, 9.9);
    Vec3::new(
        to.x.clamp(-side, side),
        to.y.clamp(0.68, 9.2),
        to.z.clamp((from.z - 0.3).clamp(-20.3, -19.4), (from.z + 0.3).clamp(5.9, 6.3)),
    )
}

impl CameraRoom {
    /// Moves the camera from `camera` towards `offset` from the character's `head`, as far as there
    /// is room. `follow` is how much of the way it goes this frame (1 to jump there). Returns the
    /// camera's new place and how far to shift the point it looks at.
    pub fn place(
        &mut self,
        world: &ParkourWorld,
        head: Vec3,
        pelvis: Vec3,
        offset: Vec3,
        camera: Vec3,
        follow: f32,
        dt: f32,
    ) -> (Vec3, Vec3) {
        let from = moved_clear(world, head, SIGHT_RADIUS + 0.01);
        let chest = moved_clear(world, head.lerp(pelvis, 0.5), 0.11);
        let want = inside_hall(from, from + offset);

        let mut share = 1.0f32;
        for i in -LOOKS_PER_SIDE..=LOOKS_PER_SIDE {
            let aside = i as f32 / LOOKS_PER_SIDE as f32;
            let to = inside_hall(from, from + Quat::from_rotation_y(aside * LOOK_ASIDE) * offset);
            let clear = clear_share(world, from, to, SIGHT_RADIUS, false).min(clear_share(world, chest, to, 0.10, false));
            share = share.min(clear + (1.0 - clear) * aside.abs());
        }
        let post = clear_share(world, from, want, 0.05, true);
        self.behind_post = if post < 1.0 { self.behind_post + dt } else { (self.behind_post - 2.0 * dt).max(0.0) };
        if post < 1.0 && self.behind_post > POST_PATIENCE {
            share = share.min(clear_share(world, from, want, SIGHT_RADIUS, true));
        }

        if follow >= 1.0 {
            *self = Self { reach: share, ..Self::default() };
        } else if share < self.reach {
            if share < self.reach - 0.01 {
                self.clear_for = 0.0;
            }
            let step = (self.reach - share) * (1.0 - (-dt * DRAW_IN).exp());
            self.reach -= step.min(DRAW_IN_MAX * dt / offset.length().max(0.1));
        } else {
            self.clear_for += dt;
            if self.clear_for > CLEAR_WAIT {
                self.reach += (share - self.reach) * (1.0 - (-dt * EASE_OUT).exp());
            }
        }

        let mut out = (want - from) * self.reach;
        // The nearer of the head and the hips counts: in a flip the hips lead.
        let level = |p: Vec3| Vec3::new(from.x + out.x - p.x, 0.0, from.z + out.z - p.z).length();
        let level = level(head).min(level(pelvis));
        let close = ((NEAREST_LEVEL - level) / (NEAREST_LEVEL - CLOSEST_LEVEL)).clamp(0.0, 1.0);
        let rate = if close > self.close { DRAW_IN } else { EASE_OUT };
        self.close += (close - self.close) * if follow >= 1.0 { 1.0 } else { 1.0 - (-dt * rate).exp() };
        let close = self.close;
        // Upside down the head is the low end: go up over the rest of the body.
        let up = CLOSE_UP + (pelvis.y + 0.55 - head.y).max(0.0);
        out.y += (up - out.y) * close;
        let camera = moved_clear(world, camera.lerp(from + out, follow.min(1.0)), CAMERA_RADIUS);

        let level = Vec3::new(camera.x - head.x, 0.0, camera.z - head.z).length();
        let above = (camera.y - head.y).max(0.1);
        let above_feet = camera.y - (pelvis.y - 0.8).min(head.y);
        let down = (above.atan2(level) - HEAD_LOW).max(above_feet.atan2(level) - FEET_LOW).max(0.2);
        let ahead = (above / down.tan() - level).clamp(0.0, 1.0) * close;
        // From nearby the head alone at the middle would leave the rest of a cartwheel outside.
        let near = (1.0 - level / WHOLE_BODY_FROM).clamp(0.0, 1.0);
        let body = Vec3::new(pelvis.x - head.x, 0.0, pelvis.z - head.z) * (0.5 * near);
        (camera, body - Vec3::new(offset.x, 0.0, offset.z).normalize_or_zero() * ahead)
    }
}

/// How far the camera looks ahead of a body moving at `vel` (m). From nearby the same distance would
/// turn it away from the character, above all in slow motion, where the speed lasts.
pub fn look_lead(vel: Vec3, head: Vec3, camera: Vec3) -> Vec3 {
    let level = Vec3::new(camera.x - head.x, 0.0, camera.z - head.z).length();
    let share = 0.18 * (level / CAMERA_PRESETS[0].0).min(1.0);
    Vec3::new(vel.x * share, (vel.y * 0.08).clamp(-0.18, 0.35), vel.z * share)
}

/// How near the closest solid thing is to `p` (m, negative inside it), for tests and reviews.
pub fn gap_to_solid(world: &ParkourWorld, p: Vec3) -> f32 {
    world
        .query_pipeline
        .project_point(
            &world.rigid_body_set,
            &world.collider_set,
            &point![p.x, p.y, p.z],
            false,
            ParkourWorld::env_query_filter(),
        )
        .map_or(f32::MAX, |(_, near)| {
            let d = (p - Vec3::new(near.point.x, near.point.y, near.point.z)).length();
            if near.is_inside { -d } else { d }
        })
}

/// Whether anything solid, posts included, is between `a` and `b`.
pub fn in_sight(world: &ParkourWorld, a: Vec3, b: Vec3) -> bool {
    clear_share(world, a, b, 0.02, false) >= 1.0 && clear_share(world, a, b, 0.02, true) >= 1.0
}
