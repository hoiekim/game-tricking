//! How the body moves in a side flip out of a run: shaped after recorded people, see
//! `motion_guard/person/side-flip/`.
//!
//! The leading foot plants and the trunk tips over it, the way the run goes. While that leg pushes, the
//! other one swings up behind and both arms are flung. In the air the body folds up, hugs its shins and
//! stays that way until the floor comes into sight. Then the legs reach for it, together.
//!
//! These are only aims for the muscles. How high and how fast the flip goes is up to the push
//! (`push_off.rs`), and nothing turns the body in the air but its own tuck.

use rapier3d::prelude::{Real, Vector};

use crate::falling::FallPhase;
use crate::get_up::smootherstep;
use crate::physics::ParkourWorld;
use crate::push_off::PushPhase;
use crate::subconscious::CoordinatedPoseTargets;

/// A side flip that has been down this long is over (s).
const STANDS_AGAIN: f32 = 1.2;

/// A pose (degrees), for a flip over whichever shoulder leads. `[lead, trail]` for the limbs.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SidePose {
    /// Back bent forward, and to the leading side.
    pub bend: f32,
    pub side: f32,
    /// Chin to the chest, and the face turned the way the flip goes.
    pub nod: f32,
    pub look: f32,
    /// Upper arms forward and up, away from the body, and the elbows.
    pub arm: [f32; 2],
    pub arm_out: [f32; 2],
    pub elbow: [f32; 2],
    /// Thighs forward and up, away from each other (for a straight leg, for a raised one), and the knees.
    pub thigh: [f32; 2],
    pub thigh_out: [f32; 2],
    pub thigh_spread: [f32; 2],
    pub knee: [f32; 2],
}

/// The poses a side flip goes through, and when.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SideStyle {
    /// Over the planted foot, before the push.
    pub load: SidePose,
    /// Pushing off, with the other leg on its way up.
    pub fling: SidePose,
    pub tuck: SidePose,
    /// Reaching for the floor.
    pub reach: SidePose,
    /// How far the trunk tips the way the run goes before the push, and how far forward (tangent).
    pub tip: f32,
    pub stoop: f32,
    /// From toe-off until it folds up, and how long that takes (s).
    pub fold_after: f32,
    pub fold_time: f32,
    /// How long it takes to stretch for the floor (s).
    pub reach_time: f32,
    /// Rotational inertia of the body reaching for the floor (kg m^2), and how far short of upright it means
    /// to come down (degrees): the feet arrive first, and the trunk follows over them.
    pub reach_inertia: f32,
    pub lands_short: f32,
    /// How much farther short for each m/s over the ground: leaning back against the way it travels, it can stop.
    pub brakes: f32,
    /// Where the feet look for the floor: this far ahead of the hips for each m/s (s), this far below them (m),
    /// and how much of the legs' aim that is.
    pub feet_ahead: f32,
    pub feet_below: f32,
    pub finds_floor: f32,
    /// How much of the push the tipped trunk costs, as `folded` in `push_off.rs`.
    pub folded: f32,
    /// The leg pushes no harder up than this, out of a slow run or a fast one (m/s): just high enough to come round.
    pub rise: f32,
    /// On the feet: how much lower the hips sink and for how long, and the lean forward over the feet (tangent)
    /// and how long until it is gone.
    pub gives: f32,
    pub gives_for: f32,
    pub stands_lean: f32,
    pub stands_in: f32,
    /// How hard the body throws itself round: this much rotation in the flight it is about to have (kg m^2).
    pub turn: f32,
}

impl Default for SideStyle {
    fn default() -> Self {
        Self {
            load: SidePose {
                bend: 31.0,
                side: 10.0,
                nod: 35.0,
                look: 14.0,
                arm: [40.0, -7.0],
                arm_out: [25.0, 28.0],
                elbow: [14.0, 53.0],
                thigh: [41.0, 1.0],
                thigh_out: [20.0, 0.0],
                thigh_spread: [21.0, -9.0],
                knee: [53.0, 87.0],
            },
            fling: SidePose {
                bend: 25.0,
                side: 34.0,
                nod: 20.0,
                look: -39.0,
                arm: [18.0, -28.0],
                arm_out: [50.0, 60.0],
                elbow: [5.0, 36.0],
                thigh: [50.0, 17.0],
                thigh_out: [34.0, 21.0],
                thigh_spread: [13.0, -6.0],
                knee: [25.0, 94.0],
            },
            tuck: SidePose {
                bend: 52.0,
                side: 5.0,
                nod: 3.0,
                look: -42.0,
                arm: [7.0, -11.0],
                arm_out: [15.0, -4.0],
                elbow: [47.0, 60.0],
                thigh: [110.0, 99.0],
                thigh_out: [-15.0, -15.0],
                thigh_spread: [33.0, 4.0],
                knee: [118.0, 127.0],
            },
            reach: SidePose {
                bend: 24.0,
                side: 4.0,
                nod: 15.0,
                look: 37.0,
                arm: [-31.0, -12.0],
                arm_out: [13.0, 11.0],
                elbow: [104.0, 23.0],
                thigh: [56.0, 17.0],
                thigh_out: [20.0, 17.0],
                thigh_spread: [13.0, 5.0],
                knee: [50.0, 120.0],
            },
            tip: 0.44,
            stoop: 0.0,
            fold_after: 0.02,
            fold_time: 0.1,
            reach_time: 0.07,
            reach_inertia: 7.6,
            lands_short: 12.6,
            brakes: 2.4,
            feet_ahead: 0.11,
            feet_below: 0.73,
            finds_floor: 0.91,
            folded: 0.14,
            rise: 4.1,
            gives: 0.25,
            gives_for: 0.4,
            stands_lean: 1.21,
            stands_in: 0.6,
            turn: 38.0,
        }
    }
}

/// The side flip under way, from its tuck until the body stands again.
#[derive(Debug, Clone, Copy, Default)]
pub struct SideFlip {
    /// It has been a ball in this flight.
    tucked: bool,
    /// Since the feet came back to the floor (s).
    standing: Option<f32>,
}

impl SideStyle {
    /// Out of a cartwheel, over the last foot: `t` goes from the load to the fling.
    pub(crate) fn off_one_foot(&self, pose: &mut CoordinatedPoseTargets, dir: f32, t: f32) {
        self.load.mix(&self.fling, smootherstep(t)).aim(pose, dir, 1.0);
    }
}

impl SidePose {
    fn mix(&self, to: &SidePose, t: f32) -> SidePose {
        let m = |a: f32, b: f32| a + (b - a) * t;
        let m2 = |a: [f32; 2], b: [f32; 2]| [m(a[0], b[0]), m(a[1], b[1])];
        SidePose {
            bend: m(self.bend, to.bend),
            side: m(self.side, to.side),
            nod: m(self.nod, to.nod),
            look: m(self.look, to.look),
            arm: m2(self.arm, to.arm),
            arm_out: m2(self.arm_out, to.arm_out),
            elbow: m2(self.elbow, to.elbow),
            thigh: m2(self.thigh, to.thigh),
            thigh_out: m2(self.thigh_out, to.thigh_out),
            thigh_spread: m2(self.thigh_spread, to.thigh_spread),
            knee: m2(self.knee, to.knee),
        }
    }

    /// Moves the muscles' aim this pose's way, by `share`. `dir` is +1 over the right shoulder, -1 over the left.
    fn aim(&self, pose: &mut CoordinatedPoseTargets, dir: f32, share: f32) {
        let to = |aim: &mut f32, deg: f32| *aim += (deg.to_radians() - *aim) * share;
        to(&mut pose.spine[0], -self.bend);
        to(&mut pose.spine[1], 0.0);
        to(&mut pose.spine[2], -dir * self.side);
        to(&mut pose.neck[0], -self.nod);
        to(&mut pose.neck[1], -dir * self.look);
        to(&mut pose.neck[2], 0.0);
        // Which of `[lead, trail]` each side is.
        let (l, r) = if dir > 0.0 { (1, 0) } else { (0, 1) };
        for (k, side, shoulder, elbow, hip, knee) in [
            (l, -1.0, &mut pose.l_shoulder, &mut pose.l_elbow_x, &mut pose.l_hip, &mut pose.l_knee_x),
            (r, 1.0, &mut pose.r_shoulder, &mut pose.r_elbow_x, &mut pose.r_hip, &mut pose.r_knee_x),
        ] {
            to(&mut shoulder[0], self.arm[k]);
            to(&mut shoulder[1], 0.0);
            to(&mut shoulder[2], side * self.arm_out[k]);
            to(elbow, self.elbow[k]);
            to(&mut hip[0], self.thigh[k]);
            to(&mut hip[1], -side * self.thigh_spread[k]);
            to(&mut hip[2], side * self.thigh_out[k]);
            to(knee, -self.knee[k]);
        }
    }
}

impl ParkourWorld {
    /// Poses the side flip under way. Everything else keeps the pose it has.
    pub(crate) fn shape_side_flip(&self, pose: &mut CoordinatedPoseTargets, grounded: bool) {
        if let Some((up, low)) = self.side_flip_landing() {
            pose.target_torso_up = [up.x, up.y, up.z];
            pose.target_pelvis_height -= low;
            return;
        }
        let p = &self.push;
        let dir = p.side_flip_dir;
        if dir == 0.0 {
            return;
        }
        let s = &self.side_style;
        match p.phase {
            PushPhase::Gather => {
                let share = p.coil_share();
                s.load.aim(pose, dir, share);
                // The run goes to the side that leads.
                let ahead = Vector::<Real>::new(-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos());
                let lead = Vector::<Real>::new(self.facing_yaw.cos(), 0.0, -self.facing_yaw.sin()) * dir;
                let up = (Vector::y() + (lead * s.tip + ahead * s.stoop) * share).normalize();
                pose.target_torso_up = [up.x, up.y, up.z];
            }
            PushPhase::Extend => s.fling.aim(pose, dir, 1.0),
            PushPhase::Idle if p.launched && !grounded => {
                let age = p.launch_age();
                if p.reaching() {
                    let t = smootherstep(p.reaching_for() / s.reach_time);
                    s.tuck.mix(&s.reach, t).aim(pose, dir, 1.0);
                    self.find_floor(pose, t * s.finds_floor);
                } else if p.folded_up() {
                    let t = smootherstep((age - s.fold_after) / s.fold_time);
                    s.fling.mix(&s.tuck, t).aim(pose, dir, 1.0);
                } else {
                    s.fling.aim(pose, dir, 1.0 - smootherstep((age - s.fold_after) / 0.25));
                }
            }
            _ => {}
        }
    }

    /// Whether a side flip is in the air or back on its feet, step by step.
    pub(crate) fn follow_side_flip(&mut self, dt: f32) {
        let down = self.fall.phase.is_down() || self.vault.is_active() || self.safety_roll.is_active();
        let fighting = self.fall.phase == FallPhase::Recovering;
        let in_the_air = if fighting { !self.recovery.landed } else { self.push.launched };
        let f = &mut self.side_flip;
        if self.push.is_pushing() || down {
            *f = SideFlip::default();
        } else if in_the_air {
            f.tucked |= self.push.folded_up();
        } else if f.tucked {
            let t = f.standing.map_or(0.0, |t| t + dt);
            *f = if t < STANDS_AGAIN { SideFlip { tucked: true, standing: Some(t) } } else { SideFlip::default() };
        }
    }

    /// Down on the feet, for the fight for balance: which way is up for the trunk, and how much lower the hips stay.
    pub(crate) fn side_flip_landing(&self) -> Option<(Vector<Real>, f32)> {
        let t = self.side_flip.standing.filter(|_| self.push.phase == PushPhase::Idle)?;
        let s = &self.side_style;
        let ahead = Vector::new(-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos());
        let lean = s.stands_lean * (1.0 - smootherstep(t / s.stands_in));
        Some(((Vector::y() + ahead * lean).normalize(), s.gives * (1.0 - smootherstep(t / s.gives_for))))
    }

    /// The rotation (kg m^2/s) that a side flip leaving the floor at `rise` m/s needs to come round: less for
    /// a high one, which has more time.
    pub(crate) fn side_flip_turn(&self, rise: f32) -> Vector<Real> {
        let ahead = Vector::new(-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos());
        ahead * (self.push.side_flip_dir * self.side_flip_turn_size(rise))
    }

    pub(crate) fn side_flip_turn_size(&self, rise: f32) -> f32 {
        self.side_style.turn * -self.gravity.y / (2.0 * rise.max(1.0))
    }

    /// Turns the legs' aim toward the spot on the floor where the feet can stop the body, by `share`.
    fn find_floor(&self, pose: &mut CoordinatedPoseTargets, share: f32) {
        let s = &self.side_style;
        let (com, vel) = self.compute_com_state();
        let spot = com + Vector::new(vel.x, 0.0, vel.z) * s.feet_ahead;
        let legs = [(&mut pose.l_hip, &mut pose.l_knee_x), (&mut pose.r_hip, &mut pose.r_knee_x)];
        for (side, (hip, knee)) in legs.into_iter().enumerate() {
            let from = self.hip(side);
            // Each foot keeps to its own side of the body.
            let apart = (from - self.hip(1 - side)) * 0.5;
            let target = Vector::new(spot.x + apart.x, from.y - s.feet_below, spot.z + apart.z);
            let (aim, bend) = self.leg_to(side, target);
            for i in 0..3 {
                hip[i] += (aim[i] - hip[i]) * share;
            }
            *knee += (bend - *knee) * share;
        }
    }
}
