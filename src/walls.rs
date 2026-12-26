//! Walking or running up to a wall under control.
//!
//! With the stick held into a wall there are two things to do, depending on how squarely the
//! movement points at it:
//!
//! - **Square on** (within `SQUARE_ON` of straight at it): there is nowhere to go. The body stops
//!   within reach, stands still and catches itself with its hands on the wall.
//! - **At a slant**: it turns and carries on along the wall, the way it was already heading, so
//!   body, legs and movement agree.
//!
//! `ParkourWorld::mind_walls` turns the player's stick into the one that the legs follow. Whoever
//! comes in too fast to stop still hits the wall (`collisions.rs`).
//!
//! Corners and ends: along one wall into another, the second one is judged by the same rule, and
//! two walls that leave no way on stop the body too. Past the end of a wall the stick counts again
//! as it is held, once the whole body is past.

use bevy::math::{Mat3, Quat, Vec3};
use rapier3d::prelude::*;

use crate::collisions::STOPS_IN_A_STEP;
use crate::falling::FallPhase;
use crate::get_up::{smootherstep, BonePose};
use crate::physics::{turn_rate_limit, LimbInput, ParkourWorld, PhysicsTelemetry};

type V = Vector<Real>;

/// Movement within this angle of straight at the wall is square on (rad), and how far past it the
/// movement has to turn before the character changes its mind.
pub const SQUARE_ON: f32 = 30.0 * std::f32::consts::PI / 180.0;
const SLACK: f32 = 4.0 * std::f32::consts::PI / 180.0;
/// Heights above the floor at which something counts as a wall (m).
const LOOK_HEIGHTS: [f32; 3] = [0.65, 1.0, 1.35];
/// Anything lower than this can be vaulted, so the character only turns away right in front of it (m).
const VAULTABLE: f32 = 1.55;
/// From the middle of the hips to the wall, running along it and standing at it (m).
const ALONGSIDE: f32 = 0.55;
pub const AT_ARMS_LENGTH: f32 = 0.34;
/// The turn along a wall is seen coming no longer than this ahead (s).
const SEEN_BEFORE: f32 = 0.60;
/// The body is this long along its way (half, m): so far past its end the wall still counts.
const HALF_BODY: f32 = 0.35;
/// Wrist to palm (m).
const PALM: f32 = 0.03;
/// Obstacles between these heights are leaned on from above (m).
const LEAN_ON: std::ops::Range<f32> = 0.80..1.20;
/// Time for a hand to come up onto the wall, and to leave it (s).
const HAND_UP: f32 = 0.16;
const HAND_DOWN: f32 = 0.22;

/// What the character does about the wall in front of it.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum AtWall {
    #[default]
    Free,
    /// Square on: stands at it with its hands on it.
    Stops,
    /// Goes along it in this direction (x, z).
    Along([f32; 2]),
}

#[derive(Debug, Clone, Copy)]
struct Hand {
    /// Where the palm lies, which way it faces, and which way the fingers point.
    at: Vec3,
    palm: Vec3,
    fingers: Vec3,
    weight: f32,
    lifting: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Walls {
    pub does: AtWall,
    /// Direction out of the wall.
    normal: [f32; 3],
    /// Height of its top above the floor (m), and how far away it is (m).
    top: f32,
    pub gap: f32,
    /// Stands still, until there is clearly room again.
    arrived: bool,
    /// How far the arms are up against it, 0 to 1.
    pub catching: f32,
    hands: [Option<Hand>; 2],
}

struct Wall {
    gap: f32,
    normal: V,
    top: f32,
}

fn dir2(v: V) -> [f32; 2] {
    [v.x, v.z]
}

impl Walls {
    /// Palms on the wall: position and how firmly, 0 to 1.
    pub fn palms(&self) -> [Option<([f32; 3], f32)>; 2] {
        self.hands.map(|h| h.map(|h| (h.at.to_array(), h.weight)))
    }
}

impl ParkourWorld {
    /// The nearest wall from `(x, z)` in this direction.
    fn wall_towards(&self, x: f32, z: f32, floor: f32, dir: V, far: f32) -> Option<Wall> {
        let (gap, normal) = LOOK_HEIGHTS
            .into_iter()
            .filter_map(|h| {
                let ray = Ray::new(point![x, floor + h, z], dir);
                let filter = Self::env_query_filter();
                self.query_pipeline
                    .cast_ray_and_get_normal(&self.rigid_body_set, &self.collider_set, &ray, far, true, filter)
                    .filter(|(_, hit)| hit.normal.y.abs() < 0.4 && hit.time_of_impact > 0.0)
                    .map(|(_, hit)| (hit.time_of_impact, hit.normal))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))?;
        let normal = vector![normal.x, 0.0, normal.z].try_normalize(1e-3)?;
        let past = vector![x, 0.0, z] + dir * (gap + 0.08);
        let top = self.sample_surface_y(past.x, floor + 2.2, past.z, 2.3) - floor;
        // Nothing to be found from above means that it goes up higher than that.
        Some(Wall { gap, normal, top: if top < LOOK_HEIGHTS[0] { 3.0 } else { top } })
    }

    /// What the legs do with the player's stick near a wall. Runs once per substep.
    pub(crate) fn mind_walls(&mut self, dt: f32, stick: [f32; 2], input: &LimbInput, telem: &PhysicsTelemetry) -> [f32; 2] {
        let size = stick[0].hypot(stick[1]);
        let on_feet = telem.feet_grounded || self.foot_lock_grace > 0.0;
        let mine = self.fall.phase == FallPhase::None
            && self.collisions.physical <= 0.0
            && !input.push_off
            && input.arm_raise > -0.2
            && !self.in_deliberate_move();
        let out = if size > 0.05 && on_feet && mine {
            self.judge_wall(vector![stick[0], 0.0, -stick[1]] / size, size, telem)
        } else {
            if size <= 0.05 || !mine {
                self.walls.does = AtWall::Free;
                self.walls.arrived = false;
            }
            None
        };
        let near = self.walls.does == AtWall::Stops && self.walls.gap < self.arms_length() + 0.45;
        let (want, rate) = if near { (1.0, 1.0 / 0.15) } else { (0.0, 1.0 / 0.30) };
        self.walls.catching += (want - self.walls.catching).clamp(-rate * dt, rate * dt);
        out.map_or(stick, |v| [v.x, -v.z])
    }

    /// `d` is where the stick points, `size` how far.
    fn judge_wall(&mut self, d: V, size: f32, telem: &PhysicsTelemetry) -> Option<V> {
        let [x, _, z] = telem.pelvis_pos;
        let floor = telem.ground_y;
        let v = vector![telem.pelvis_vel[0], 0.0, telem.pelvis_vel[2]];
        let look = 0.75 + v.norm() * SEEN_BEFORE;
        let was = self.walls.does;
        // Alongside a wall it counts until the whole body is past its end.
        let beside = match was {
            AtWall::Free => None,
            AtWall::Stops => self.wall_towards(x, z, floor, -V::from(self.walls.normal), 1.0),
            AtWall::Along(t) => {
                let n = -V::from(self.walls.normal);
                [0.0, HALF_BODY, -HALF_BODY]
                    .into_iter()
                    .find_map(|b| self.wall_towards(x - t[0] * b, z - t[1] * b, floor, n, 1.3))
            }
        };
        // Found along the stick, the way there is longer than the gap.
        // (A wall at a very flat slant is beside the body rather than ahead of it.)
        let side = vector![-d.z, 0.0, d.x];
        let ahead = || {
            [(d, look), ((d + side) * 0.7071, 1.0), ((d - side) * 0.7071, 1.0)]
                .into_iter()
                .filter_map(|(way, far)| {
                    let w = self.wall_towards(x, z, floor, way, far)?;
                    (d.dot(&w.normal) < -0.03).then(|| Wall { gap: w.gap * -way.dot(&w.normal), ..w })
                })
                .min_by(|a, b| a.gap.total_cmp(&b.gap))
        };
        let Some(wall) = beside.or_else(ahead) else {
            self.walls = Walls { catching: self.walls.catching, hands: self.walls.hands, ..Default::default() };
            return None;
        };
        let n = wall.normal;
        let into = -d.dot(&n);
        if into < 0.03 {
            self.walls.does = AtWall::Free;
            self.walls.arrived = false;
            return None;
        }
        let along = (d + n * into).try_normalize(1e-4).unwrap_or_else(V::zeros);
        let mut gap = wall.gap;
        let slack = match was {
            AtWall::Free => 0.0,
            AtWall::Stops => SLACK,
            AtWall::Along(_) => -SLACK,
        };
        let mut stops = into.min(1.0).acos() < SQUARE_ON + slack;
        let (mut n, mut top) = (n, wall.top);
        if !stops {
            // Is there a way on along it?
            let next = self.wall_towards(x, z, floor, along, 0.75 + v.norm() * SEEN_BEFORE);
            if let Some(next) = next.filter(|w| w.normal.dot(&n) < 0.9) {
                let into_next = -along.dot(&next.normal);
                let way = along + next.normal * into_next;
                if into_next > (SQUARE_ON - slack).cos() || way.dot(&n) < -0.1 {
                    // A corner: stop at the wall across the way.
                    if next.gap < 0.75 + v.norm() * 0.2 {
                        (stops, n, gap, top) = (true, next.normal, next.gap, next.top);
                    }
                }
            }
        }
        self.walls.normal = [n.x, 0.0, n.z];
        self.walls.top = top;
        self.walls.gap = gap;
        let closing = -v.dot(&n);
        if stops {
            if closing > STOPS_IN_A_STEP && gap > 0.25 {
                // Too fast to stop: this will be a hit.
                self.walls.does = AtWall::Free;
                return None;
            }
            self.walls.does = AtWall::Stops;
            let room = gap - self.arms_length() - (closing.max(0.0) * 0.10).min(0.15);
            self.walls.arrived = if self.walls.arrived { room < 0.25 } else { room < 0.09 };
            let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
            if self.walls.arrived {
                // Turns to the wall with a few steps on the spot, if it didn't come that way.
                let turned = fwd.dot(&-n) > (SQUARE_ON + 2.0 * SLACK).cos();
                return Some(if turned { V::zeros() } else { -n * 0.13 });
            }
            return Some(d * size.min(0.08 + 0.7 * room.max(0.0)));
        }
        // How far out from the wall the turn has to begin.
        let speed = v.norm();
        let bend = into.clamp(0.0, 1.0).asin();
        let turn = speed / turn_rate_limit(speed).max(0.1) * (1.0 - bend.cos());
        let from = if top < VAULTABLE {
            ALONGSIDE
        } else {
            ALONGSIDE + (1.5 * turn + 0.15 * closing.max(0.0)).min(SEEN_BEFORE * closing.max(0.0))
        };
        if gap > from + if matches!(was, AtWall::Along(_)) { 0.35 } else { 0.0 } {
            self.walls.does = AtWall::Free;
            return None;
        }
        self.walls.does = AtWall::Along(dir2(along));
        self.walls.arrived = false;
        // Keeps clear of it with the shoulder, also when it still drifts towards it.
        let clear = ((ALONGSIDE - 0.10 - gap + 0.2 * closing.max(0.0)) * 2.0).clamp(0.0, 0.6);
        Some((along + n * clear).normalize() * size)
    }

    /// The body sways onto its hands instead of being pushed out of their reach (m/s).
    pub(crate) fn lean_on_wall(&self) -> V {
        let w = &self.walls;
        if w.does == AtWall::Stops && w.arrived {
            -V::from(w.normal) * ((w.gap - self.arms_length() - 0.03) * 6.0).clamp(0.0, 0.25)
        } else {
            V::zeros()
        }
    }

    /// Shoulder and elbow angles (rad) with which the simulated hands come up to the wall without
    /// pushing the body off it.
    pub(crate) fn arms_at_wall(&self) -> (f32, f32) {
        let (upper, lower) = (0.268, 0.24);
        let c = (self.walls.gap - 0.10).clamp(0.18, 0.47);
        let angle = |a: f32, b: f32, opposite: f32| {
            ((a * a + b * b - opposite * opposite) / (2.0 * a * b)).clamp(-1.0, 1.0).acos()
        };
        let raise = std::f32::consts::FRAC_PI_2 - 0.1 - angle(upper, c, lower);
        (raise.max(0.2), std::f32::consts::PI - angle(upper, lower, c))
    }

    /// Puts the hands on the wall, keeps them there, and takes them off. Runs once per frame.
    pub(crate) fn place_hands(&mut self, dt: f32, input: &LimbInput) {
        let w = self.walls;
        let calm = self.fall.phase == FallPhase::None
            && self.collisions.physical <= 0.0
            && input.arm_raise.abs() < 0.1
            && !input.arm_tuck
            && !self.in_deliberate_move();
        let wanted = w.does == AtWall::Stops && calm;
        if !wanted && w.hands.iter().all(Option::is_none) {
            return;
        }
        let joints = self.bones_without_hands().joints();
        let n = V::from(w.normal);
        let normal = Vec3::new(n.x, 0.0, n.z);
        let floor = self.fall.floor;
        for (k, shoulder) in [6, 10].into_iter().enumerate() {
            let s = joints[shoulder];
            let reach = (joints[shoulder + 1] - s).length() + (joints[shoulder + 2] - joints[shoulder + 1]).length();
            let place = if wanted { self.hand_place(s, k, normal, w.top + floor) } else { None };
            let wrist = |h: &Hand| h.at - h.palm * PALM;
            let place = place.map(|(at, palm, fingers)| Hand { at, palm, fingers, weight: 0.0, lifting: false });
            let hand = &mut self.walls.hands[k];
            match hand {
                None => {
                    *hand = place.filter(|h| (wrist(h) - s).length() < reach - 0.01);
                }
                Some(h) => {
                    let moved = place.is_none_or(|p| (p.at - h.at).length() > 0.20);
                    h.lifting |= !wanted || moved || (wrist(h) - s).length() > reach + 0.025;
                    if h.lifting {
                        h.weight -= dt / HAND_DOWN;
                        if h.weight <= 0.0 {
                            *hand = None;
                        }
                    } else {
                        h.weight = (h.weight + dt / HAND_UP).min(1.0);
                    }
                }
            }
        }
    }

    /// Where a hand goes from this shoulder: palm, the way it faces, and the way the fingers point.
    fn hand_place(&self, shoulder: Vec3, side: usize, normal: Vec3, top: f32) -> Option<(Vec3, Vec3, Vec3)> {
        let [higher, out] = self.wall_hand_shift(side);
        let s = shoulder + (-normal).cross(Vec3::Y) * if side == 0 { -out } else { out };
        let floor = self.fall.floor;
        let filter = Self::env_query_filter();
        let ray = |y: f32| Ray::new(point![s.x, y, s.z], vector![-normal.x, 0.0, -normal.z]);
        let cast = |y: f32| self.query_pipeline.cast_ray(&self.rigid_body_set, &self.collider_set, &ray(y), 0.9, true, filter);
        if LEAN_ON.contains(&(top - floor)) {
            let (_, d) = cast(top - 0.06)?;
            let at = Vec3::new(s.x, top, s.z) - normal * (d + 0.03);
            return Some((at, Vec3::NEG_Y, (-normal + Vec3::NEG_Y * 0.15).normalize()));
        }
        if top < s.y + higher.max(0.0) {
            return None;
        }
        let y = s.y - 0.06 + higher;
        let (_, d) = cast(y)?;
        Some((Vec3::new(s.x, y, s.z) - normal * d, -normal, Vec3::Y))
    }

    /// Bends the arms so that the palms lie where `place_hands` put them.
    /// While they hold the weight the feet stand on the floor.
    pub(crate) fn hands_on_wall(&self, pose: &mut BonePose) {
        if self.walls.catching > 0.0 && self.fall.phase == FallPhase::None {
            let joints = pose.joints();
            let floors = [15, 19].map(|b: usize| self.sample_surface_y(joints[b].x, joints[b].y + 0.35, joints[b].z, 2.0));
            pose.keep_feet_above(floors, smootherstep(self.walls.catching));
        }
        for (k, (root, mid, end)) in [(6, 7, 8), (10, 11, 12)].into_iter().enumerate() {
            let Some(h) = self.walls.hands[k] else { continue };
            let u = smootherstep(h.weight);
            let mut there = *pose;
            let s = pose.joints()[root];
            let out = pose.rot[2] * Vec3::X * if k == 0 { -1.0 } else { 1.0 };
            let [extra_out, extra_up] = self.wall_elbow_shift(k);
            let hint = s + Vec3::new(0.0, -0.30 + extra_up, 0.0) + out * (0.14 + extra_out);
            there.reach(root, mid, end, hint, h.at - h.palm * PALM);
            // The palm faces the middle of the body on a hanging arm, the fingers point down.
            let y = -h.fingers;
            let x = h.palm.reject_from_normalized(y).normalize() * if k == 0 { 1.0 } else { -1.0 };
            there.rot[end] = Quat::from_mat3(&Mat3::from_cols(x, y, x.cross(y)));
            for b in [root, mid, end] {
                pose.rot[b] = pose.rot[b].slerp(there.rot[b], u).normalize();
            }
        }
    }
}
