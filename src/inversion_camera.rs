//! Roll of the inversion-following camera (`[V]` / `INV CAM`).
//!
//! The camera used to chase the head's up direction as it appears on screen. Seen from behind, that
//! direction passes straight through the view axis in every flip, so on screen it shrinks to nothing
//! and comes out on the other side, and near upside down the shortest way round changes sign from one
//! frame to the next. Together with the head bobbing on the neck, that made the camera swing back and
//! forth.
//!
//! Here the camera makes one decision at a time instead. It asks only how far the trunk is tipped
//! over in the world, which doesn't depend on the view, and with a wide gap between "now upside down"
//! and "now upright". When the trunk goes over, the camera picks a way round, once, and turns half a
//! turn. When the trunk comes back up it turns on the same way to upright, or back if the body came
//! down the way it went up (a handstand).

use bevy::math::{Quat, Vec3};
use std::f32::consts::{PI, TAU};

use crate::physics::{BodyPart, ParkourWorld};

/// The camera turns over when the trunk is past level and about to go below this up component (40
/// degrees past level: a butterfly twist, which stays within 25 of level, isn't upside down)...
const TURN_OVER_BELOW: f32 = -0.65;
/// ...and upright again when it is rising through the second of these and about to pass the first, in
/// time to be upright for the landing.
const TURN_BACK_ABOVE: f32 = 0.10;
const TURN_BACK_FROM: f32 = -0.25;
/// Upside down, but no further than this for `LYING_TIME`, is lying down and not a handstand.
const LYING_ABOVE: f32 = -0.60;
const LYING_TIME: f32 = 0.45;
/// How far ahead (s) the tipping is looked at, so that the camera sets off with the body.
const LOOK_AHEAD: f32 = 0.10;
/// Fastest roll (rad/s) and how quickly it builds up and dies away (rad/s^2).
const MAX_RATE: f32 = 7.0;
const MAX_ACCEL: f32 = 40.0;

/// Up direction of the trunk in the world: the mean of the hips' and the chest's, so that bending at
/// the waist counts for half.
///
/// Straight up while the character is down after a fall, however the limp body tumbles, and through a
/// safety roll. The roll takes a third of a second at full speed: a camera that turned over with it
/// would still be upside down when the character is running again.
pub fn trunk_up(world: &ParkourWorld) -> Vec3 {
    if world.fall.phase.is_down() || world.safety_roll.is_active() {
        return Vec3::Y;
    }
    let up = |part| Quat::from_array(world.part_pose(part).rotation) * Vec3::Y;
    (up(BodyPart::Pelvis) + up(BodyPart::Torso)).normalize_or(Vec3::Y)
}

/// Roll of the camera about its view direction, and the turn it has committed to.
#[derive(Debug, Clone, Default)]
pub struct InversionCamera {
    /// Current roll in radians, 0 = upright, positive = the camera's up tips to the right of the
    /// picture. Runs on past a half turn, so a flip takes it from 0 to a full turn.
    pub roll: f32,
    /// Speed of the roll (rad/s).
    pub rate: f32,
    /// Roll the camera is on its way to: a whole number of half turns.
    pub goal: f32,
    /// True from turning over until turning upright.
    pub inverted: bool,
    /// Way round chosen for this inversion (+1 or -1).
    way: f32,
    /// Horizontal direction the trunk was leaning in when it went over.
    went_over: Vec3,
    lying: f32,
    last_up_y: Option<f32>,
    tipping: f32,
}

impl InversionCamera {
    /// Advances by `dt` real seconds and returns the camera's up vector. `trunk_up` is where
    /// the trunk's up points (see [`trunk_up`]); `view` the unit direction the camera looks in, which must
    /// not be vertical. With `following` off the camera returns to upright and stays there.
    pub fn update(&mut self, dt: f32, trunk_up: Vec3, view: Vec3, following: bool) -> Vec3 {
        let right = view.cross(Vec3::Y).normalize_or(Vec3::X);
        if following {
            self.decide(dt, trunk_up, right);
        } else {
            self.inverted = false;
            self.last_up_y = None;
            self.goal = (self.roll / TAU).round() * TAU;
        }
        self.turn(dt);
        Quat::from_axis_angle(view, self.roll) * right.cross(view)
    }

    /// Upright at once, for a cut to another scene.
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    fn decide(&mut self, dt: f32, trunk_up: Vec3, right: Vec3) {
        let up_y = trunk_up.y;
        let tipping = (up_y - self.last_up_y.unwrap_or(up_y)) / dt.max(1e-4);
        self.last_up_y = Some(up_y);
        self.tipping += (tipping - self.tipping) * (1.0 - (-dt * 25.0).exp());
        let soon = up_y + self.tipping * LOOK_AHEAD;
        let lean = Vec3::new(trunk_up.x, 0.0, trunk_up.z);

        if !self.inverted {
            // Past level already, and going on over.
            if up_y < 0.0 && soon < TURN_OVER_BELOW {
                self.inverted = true;
                self.lying = 0.0;
                let last = std::mem::replace(&mut self.went_over, lean.normalize_or_zero());
                let sideways = self.went_over.dot(right);
                self.way = if self.goal != self.roll && self.rate.abs() > 0.5 {
                    // Still finishing the last turn (a double flip): keep going the same way.
                    self.rate.signum()
                } else if self.way != 0.0 && self.went_over.dot(last) > 0.7 && sideways.abs() < 0.6 {
                    // Over the way it went the last time (a cartwheel into a flip): so does the camera.
                    self.way
                } else if sideways < -0.35 {
                    -1.0
                } else {
                    1.0
                };
                self.goal += self.way * PI;
            }
            return;
        }

        self.lying = if up_y > LYING_ABOVE { self.lying + dt } else { 0.0 };
        if (up_y > TURN_BACK_FROM && soon > TURN_BACK_ABOVE) || self.lying > LYING_TIME {
            self.inverted = false;
            // Down on the side it went up from, with the camera at rest: go back the same way.
            let came_back = lean.normalize_or_zero().dot(self.went_over) > 0.6;
            let at_rest = (self.goal - self.roll).abs() < 0.3;
            self.goal += if came_back && at_rest { -self.way * PI } else { self.way * PI };
            // Flips one after another can leave the camera more than a turn behind: skip that turn.
            if (self.goal - self.roll).abs() > 1.25 * TAU {
                self.roll += self.way * TAU;
            }
        }
    }

    /// Moves the roll towards the goal, speeding up and slowing down smoothly.
    fn turn(&mut self, dt: f32) {
        let left = self.goal - self.roll;
        // Speed from which it can still stop at the goal.
        let wanted = left.signum() * (2.0 * 0.7 * MAX_ACCEL * left.abs()).sqrt().min(MAX_RATE);
        self.rate += (wanted - self.rate).clamp(-MAX_ACCEL * dt, MAX_ACCEL * dt);
        let step = self.rate * dt;
        if step.abs() >= left.abs() && step * left >= 0.0 {
            self.roll = self.goal;
            self.rate = 0.0;
        } else {
            self.roll += step;
        }
        // Whole turns are upright again.
        if self.roll == self.goal && !self.inverted {
            self.roll = 0.0;
            self.goal = 0.0;
        }
    }
}
