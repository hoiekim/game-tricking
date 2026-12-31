//! Walking over low steps.
//!
//! Someone who walks sees a pallet in the way and lifts the feet onto it, and a jogger does over a
//! small one; someone who runs doesn't get to and trips ([`crate::collisions`]). While a step up or
//! down is close ([`ParkourWorld::mind_steps`]), the planner of the visible feet
//! ([`crate::foot_lock::FootLockSolver::update_over`]) lands each foot on top of the step or in front
//! of it and swings it clear of the edge. The simulated legs swing lower than that, so their contact
//! with the step doesn't count for as long.

use rapier3d::prelude::*;

use crate::falling::FallPhase;
use crate::physics::{BodyPart, LimbInput, ParkourWorld};

/// Fastest walk (m/s) in which a step is seen in time, and fastest jog that still lifts the feet
/// over one that is no higher than this (m).
const SEEN_BELOW: f32 = 1.9;
const JOGS_BELOW: f32 = 3.0;
const SMALL: f32 = 0.20;
/// Highest step (m) that is taken like this, and the lowest that counts as one.
const HIGHEST: f32 = 0.50;
const LOWEST: f32 = 0.05;
/// The feet mind a step this far ahead (m) and this much time ahead (s), and until it is this far
/// behind (m).
const AHEAD: f32 = 0.45;
const AHEAD_TIME: f32 = 0.7;
const BEHIND: f32 = 0.75;

/// Keeps the simulated legs from catching on a step that the visible ones clear.
pub(crate) struct StepHooks {
    legs: [ColliderHandle; 4],
    /// What the walker steps onto or off, seen from the left and the right foot.
    steps: [Option<ColliderHandle>; 2],
    /// The shin that pushes on a wall (`wall_kick.rs`).
    on_wall: Option<ColliderHandle>,
}

impl PhysicsHooks for StepHooks {
    fn filter_contact_pair(&self, pair: &PairFilterContext) -> Option<SolverFlags> {
        let all = Some(SolverFlags::COMPUTE_IMPULSES);
        let other = if self.legs.contains(&pair.collider1) {
            pair.collider2
        } else if self.legs.contains(&pair.collider2) {
            pair.collider1
        } else {
            return all;
        };
        if self.on_wall.is_some_and(|s| s == pair.collider1 || s == pair.collider2) {
            return None;
        }
        // (And what lies under that, like the lower pallets of a stack.)
        let under = |on: ColliderHandle| {
            let [on, other] = [on, other].map(|c| pair.colliders[c].compute_aabb());
            other.maxs.y < on.maxs.y && other.maxs.y > on.mins.y - HIGHEST + LOWEST && other.intersects(&on.loosened(HIGHEST))
        };
        if self.steps.iter().flatten().any(|on| *on == other || under(*on)) { None } else { all }
    }
}

impl ParkourWorld {
    pub(crate) fn step_hooks(&self) -> StepHooks {
        let legs = [BodyPart::LeftThigh, BodyPart::RightThigh, BodyPart::LeftShin, BodyPart::RightShin];
        StepHooks {
            legs: legs.map(|p| self.rig.colliders[p as usize]),
            steps: self.steps,
            on_wall: self.shin_on_wall(),
        }
    }

    /// A step up or down is close, and the feet mind it.
    pub fn is_stepping(&self) -> bool {
        self.steps.iter().any(Option::is_some)
    }

    /// The visible feet walk over the step, wherever the simulated ones are.
    pub(crate) fn stands_on_a_step(&self) -> bool {
        self.is_stepping() && self.visual.foot_lock_grace > 0.0
    }

    /// What is at `at` is low enough to step onto.
    pub(crate) fn is_a_step(&self, at: Vector<Real>) -> bool {
        let floor = self.visual.foot_lock_ground;
        self.sample_surface_y(at.x, floor + 2.0, at.z, 3.0) < floor + self.highest_step()
    }

    /// Highest step that is taken at this speed (m), 0 for a run.
    fn highest_step(&self) -> f32 {
        let [vx, _, vz] = self.compute_telemetry().pelvis_vel;
        let speed = vx.hypot(vz) / if self.is_stepping() { 1.3 } else { 1.0 };
        if speed < SEEN_BELOW {
            HIGHEST
        } else if speed < JOGS_BELOW {
            SMALL
        } else {
            0.0
        }
    }

    /// Looks for a step close ahead or right behind that a walk goes over.
    pub(crate) fn mind_steps(&mut self, input: &LimbInput) {
        let telem = self.compute_telemetry();
        let [vx, _, vz] = telem.pelvis_vel;
        let speed = vx.hypot(vz);
        let walks = self.fall.phase == FallPhase::None
            && self.collisions.physical <= 0.0
            && !input.push_off
            && !self.in_deliberate_move()
            && self.visual.foot_lock_grace > 0.0
            && speed > 0.3;
        let highest = self.highest_step();
        if !walks || highest == 0.0 {
            self.steps = [None; 2];
            return;
        }
        let [x, y, z] = telem.pelvis_pos;
        let dir = [vx / speed, vz / speed];
        let right = [-dir[1], dir[0]];
        let far = AHEAD + AHEAD_TIME * speed;
        let near = if self.is_stepping() { -BEHIND } else { 0.0 };
        // Each foot has its own line, a hand's width out from the middle.
        self.steps = [-0.10, 0.10].map(|side| {
            let at = |a: f32| {
                let [px, pz] = [0, 1].map(|i| dir[i] * a + right[i] * side);
                let ray = Ray::new(point![x + px, y - 0.1, z + pz], -Vector::y());
                let filter = Self::env_query_filter();
                let hit = self.query_pipeline.cast_ray(&self.rigid_body_set, &self.collider_set, &ray, 3.0, true, filter);
                hit.map(|(on, down)| (y - 0.1 - down, on))
            };
            let n = ((far - near) / 0.05).ceil() as usize;
            let mut last = at(near);
            (1..=n).find_map(|i| {
                let next = at(near + i as f32 * 0.05);
                let (a, b) = (std::mem::replace(&mut last, next)?, next?);
                if !(LOWEST..highest).contains(&(a.0 - b.0).abs()) {
                    return None;
                }
                // A jogger doesn't take the ledge of something that goes on up or down close by.
                let goes_on = highest == SMALL
                    && (-8..=8).filter_map(|j| at(near + (i as i32 + j) as f32 * 0.05)).any(|c| (c.0 - a.0.min(b.0)).abs() > highest);
                (!goes_on).then_some(if a.0 > b.0 { a.1 } else { b.1 })
            })
        });
    }
}
