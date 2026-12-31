//! The form of the front flip and the back flip: what the joints aim for from the crouch to the landing,
//! after real people (`motion_guard/person/`, `.agents/skills/video-to-motion-reference`).
//!
//! It only sets aims for the muscles. The push of the feet still makes the jump and its spin
//! (`push_off.rs`), nothing outside the body touches it in the air, and the soles catch it
//! (`balance.rs`). In the air the player folds and opens the body: it is a ball for as long as the tuck is
//! held and opens when it is let go of, too early or too late as well. What people do, and a stiff figure doesn't:
//!
//! 1. **Crouch:** the trunk leans well forward over the feet while the arms are behind, and comes up
//!    again as they swing. The arms lead the jump: they are up before the feet leave the floor. Out of a run
//!    into a front flip they stay up in front all the way.
//! 2. **Take-off:** the hips fold at once. Nobody flies like a plank first.
//! 3. **Tuck:** hands at the shins, elbows close to the body.
//! 4. **Opening:** when the tuck is let go of, and only as far as the landing needs. The feet come down ahead of a body that is still folded.
//! 5. **Landing:** hips and knees give way deeply, the trunk stays forward over the feet, the arms ahead,
//!    and only then does the body stand up.

use rapier3d::prelude::*;

use crate::falling::{FallPhase, JointPose};
use crate::physics::{LimbInput, ParkourWorld, PhysicsTelemetry};
use crate::push_off::PushPhase;
use crate::subconscious::CoordinatedPoseTargets;

/// Angles in radians, lengths in meters, times in seconds. Arms, hips and knees: 0 hangs straight down,
/// more is further forward or more bent. The spine bends forward.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Form {
    /// The trunk's lean over the feet at its deepest, when in the crouch that is, and at the push.
    pub lean: f32,
    pub lean_at: f32,
    pub lean_out: f32,
    /// The crouch takes at least this long.
    pub crouch: f32,
    /// How much deeper than for a plain jump.
    pub deeper: f32,
    /// Out of a run.
    pub run_in: Option<RunIn>,
    /// Arms behind first, forward from this share of the crouch on, and up at the push.
    pub arms_back: f32,
    pub arms_go: f32,
    pub arms_up: f32,
    pub elbows_up: f32,
    /// Share of the legs' full push.
    pub push: f32,
    /// Share of what a run-up adds to a plain jump.
    pub run_lifts: f32,
    /// Share of the spin that a foot's length can give while the trunk is thrown.
    pub spin: f32,
    /// The most rotation that the throw gives the body (kg m^2/s).
    pub turns: f32,
    /// While the legs push: spine and hips.
    pub push_spine: f32,
    pub push_hip: f32,
    /// Off the floor, this long before the ball: spine, hips, knees, arms.
    pub rise: f32,
    pub rise_spine: f32,
    pub rise_hip: f32,
    pub rise_knee: f32,
    pub rise_arm: f32,
    /// The ball.
    pub tuck_spine: f32,
    pub tuck_hip: f32,
    pub tuck_knee: f32,
    pub tuck_arm: f32,
    pub tuck_out: f32,
    pub tuck_elbow: f32,
    /// Opening for the landing.
    pub open_spine: f32,
    pub open_hip: f32,
    pub open_knee: f32,
    pub open_arm: f32,
    pub open_out: f32,
    pub open_elbow: f32,
    /// On the feet: lean and how long until it is gone, how far the legs give way and for how long.
    pub stands_lean: f32,
    pub stands_in: f32,
    pub gives: f32,
    pub gives_for: f32,
    pub land_spine: f32,
    pub land_arm: f32,
    pub land_out: f32,
    pub land_elbow: f32,
    pub arms_down_in: f32,
}

/// Both feet swing forward together out of the last step and are put down in front of the body, from this
/// share of the crouch on. There they brake the run, and this share of it goes on through the push.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RunIn {
    pub swing_hip: f32,
    pub swing_knee: f32,
    pub plant_hip: f32,
    pub plant_knee: f32,
    pub plant_at: f32,
    pub keeps: f32,
}

pub const BACK: Form = Form {
    lean: 1.47, lean_at: 0.02, lean_out: -0.67, crouch: 0.25, deeper: 0.13, run_in: None,
    arms_back: -1.14, arms_go: 0.24, arms_up: 1.98, elbows_up: 1.00,
    push: 0.82, run_lifts: 1.0, spin: 1.0, turns: 46.0, push_spine: 1.46, push_hip: 0.08,
    rise: 0.19, rise_spine: -0.36, rise_hip: 1.35, rise_knee: 1.66, rise_arm: 1.17,
    tuck_spine: 1.07, tuck_hip: 2.00, tuck_knee: 2.11, tuck_arm: 0.62, tuck_out: 0.12, tuck_elbow: 0.60,
    open_spine: 1.53, open_hip: 1.36, open_knee: 1.20, open_arm: 0.54, open_out: 0.59, open_elbow: 0.80,
    stands_lean: 1.48, stands_in: 0.62, gives: 0.34, gives_for: 0.51, land_spine: -0.06,
    land_arm: 1.03, land_out: 0.08, land_elbow: 1.80, arms_down_in: 0.59,
};

pub const FRONT: Form = Form {
    lean: 1.57, lean_at: 1.10, lean_out: 1.59, crouch: 0.31, deeper: 0.04,
    run_in: Some(RunIn { swing_hip: 1.50, swing_knee: 0.42, plant_hip: 0.99, plant_knee: 0.99, plant_at: 0.13, keeps: 0.41 }),
    arms_back: 2.31, arms_go: -0.43, arms_up: 1.71, elbows_up: 0.71,
    push: 0.76, run_lifts: 0.1, spin: 1.0, turns: 52.0, push_spine: 0.88, push_hip: 1.61,
    rise: 0.04, rise_spine: 1.08, rise_hip: 2.34, rise_knee: -0.04, rise_arm: -0.27,
    tuck_spine: 1.57, tuck_hip: 2.26, tuck_knee: 2.19, tuck_arm: 0.35, tuck_out: -0.20, tuck_elbow: 1.20,
    open_spine: -0.14, open_hip: 1.51, open_knee: 1.82, open_arm: 0.69, open_out: 0.69, open_elbow: 0.27,
    stands_lean: 0.47, stands_in: 1.10, gives: 0.36, gives_for: 0.47, land_spine: -0.55,
    land_arm: 0.26, land_out: 0.51, land_elbow: 0.91, arms_down_in: 1.26,
};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Flip {
    Back,
    Front,
}

impl Flip {
    /// The form, for a push that starts from this much of a run `[0, 1]`.
    fn form(self, running: f32) -> Form {
        match self {
            Flip::Front => FRONT,
            Flip::Back => {
                // Moving, there is no time to sink with the trunk down. The legs brake the run and throw the
                // body back over them, which takes more than from standing.
                let r = ease(running / RUNS_BACK);
                Form {
                    lean: BACK.lean * (1.0 - 0.8 * r),
                    crouch: mix(BACK.crouch, 0.2, r),
                    deeper: BACK.deeper * (1.0 - r),
                    push: mix(BACK.push, 0.86, r),
                    turns: mix(BACK.turns, 50.0, r),
                    ..BACK
                }
            }
        }
    }
}

/// From this much of a run on, a back flip is thrown out of the stride.
const RUNS_BACK: f32 = 0.3;
/// From this much of a run on, both feet are put down together ahead of the body.
const WALKS_IN: f32 = 0.15;
/// The push waits this long for the second foot (s).
pub(crate) const SECOND_FOOT: f32 = 0.1;

/// The flip under way, from the crouch until the body stands again.
#[derive(Debug, Clone, Copy, Default)]
pub struct FlipForm {
    pub now: Option<Flip>,
    /// It has been a ball in this flight.
    tucked: bool,
    /// Since the feet left the floor, and since they came back (s).
    flying: f32,
    standing: Option<f32>,
}

fn ease(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn mix(a: f32, b: f32, t: f32) -> f32 {
    a + (b - a) * t
}

/// A shoulder raised by `x` with the elbow `out` to the side: left and right.
fn shoulders(x: f32, out: f32) -> [[f32; 3]; 2] {
    [-1.0, 1.0].map(|side| [x, -side * out * x.sin().max(0.0), side * out * x.cos().abs().max(0.35)])
}

impl ParkourWorld {
    /// Which flip the body is in, step by step.
    pub(crate) fn follow_flip(&mut self, dt: f32, input: &LimbInput) {
        let pushing = self.push.is_pushing();
        let f = &mut self.flip;
        if self.push.phase == PushPhase::Gather {
            *f = FlipForm { now: self.push.sets_a_flip(), ..Default::default() };
            return;
        }
        if f.now.is_none() || pushing {
            return;
        }
        let fighting = self.fall.phase == FallPhase::Recovering;
        let in_the_air = if fighting { !self.recovery.landed } else { self.push.launched };
        if in_the_air {
            f.flying += dt;
            f.tucked |= input.arm_tuck;
            return;
        }
        let t = f.standing.unwrap_or(0.0) + dt;
        f.standing = Some(t);
        if t > 1.2 || !f.tucked || self.vault.is_active() || self.safety_roll.is_active() || self.fall.phase.is_down() {
            f.now = None;
        }
    }

    /// Share of the legs' push, of the spin and of the speed of the run for the flip being set.
    pub(crate) fn flip_effort(&self) -> [f32; 3] {
        let Some(form) = self.push.sets_a_flip().map(|f| f.form(self.push.running)) else { return [1.0; 3] };
        // Even out of a slow start the feet are a little ahead.
        [form.push, form.spin, form.run_in.map_or(1.0, |r| r.keeps)]
    }

    /// Share of what a run-up adds to a jump that goes into the one being set.
    pub(crate) fn run_lifts_a_flip(&self) -> f32 {
        self.push.sets_a_flip().map_or(1.0, |f| f.form(self.push.running).run_lifts)
    }

    /// The most angular momentum (kg m^2/s) that the body gets from the throw into the flip being set.
    pub(crate) fn flip_turns_at_most(&self) -> Option<f32> {
        self.push.sets_a_flip().map(|f| f.form(self.push.running).turns)
    }

    /// The last step of a run into a flip: both feet are down in front and leave this share of the speed.
    pub(crate) fn plants_both_feet(&self) -> Option<f32> {
        let gathers = self.push.running > WALKS_IN && self.push.phase == PushPhase::Gather;
        let run_in = self.push.sets_a_flip().filter(|_| gathers)?.form(self.push.running).run_in?;
        (self.push.gathered() > run_in.plant_at).then_some(run_in.keeps)
    }

    /// How long the crouch into the flip being set takes at least (s).
    pub(crate) fn flip_crouch(&self) -> Option<f32> {
        self.push.sets_a_flip().map(|f| f.form(self.push.running).crouch)
    }

    /// The flip in the air, once it has been a ball.
    fn opening_flip(&self) -> Option<Form> {
        self.flip.now.filter(|_| self.flip.tucked).map(|f| f.form(self.push.running))
    }

    /// Aims of the muscles while the body has them under control.
    pub(crate) fn shape_flip(&self, pose: &mut CoordinatedPoseTargets, input: &LimbInput, telem: &PhysicsTelemetry) {
        let Some(flip) = self.flip.now else { return };
        let k = flip.form(self.push.running);
        let push = &self.push;
        let twisting = input.head_turn.abs() > 0.1;
        match push.phase {
            PushPhase::Gather => {
                let u = push.gathered();
                // The trunk goes down over the feet and comes up again.
                let w = if u < k.lean_at {
                    ease(u / k.lean_at)
                } else {
                    mix(1.0, k.lean_out / k.lean, ease((u - k.lean_at) / (1.0 - k.lean_at)))
                };
                self.lean_forward(pose, k.lean * w);
                pose.target_pelvis_height -= k.deeper * w;
                let up = ease((u - k.arms_go) / (0.95 - k.arms_go));
                let back = ease(u / 0.3);
                let x = mix(k.arms_back * back, k.arms_up, up);
                set_arms(pose, shoulders(x, 0.24), mix(0.25, k.elbows_up, up), 1.0);
                if let Some(r) = k.run_in.filter(|_| push.running > WALKS_IN) {
                    let down = ease((u - r.plant_at) / 0.3);
                    let (hip, knee) = (mix(r.swing_hip, r.plant_hip, down), mix(r.swing_knee, r.plant_knee, down));
                    set_legs(pose, mix(0.4, hip, back), mix(0.6, knee, back));
                }
            }
            PushPhase::Extend => {
                pose.spine[0] = -k.push_spine;
                set_arms(pose, shoulders(k.arms_up, 0.24), k.elbows_up, 1.0);
                pose.l_hip[0] = k.push_hip;
                pose.r_hip[0] = k.push_hip;
            }
            _ if self.flip.standing.is_some() => {
                let t = self.flip.standing.unwrap_or(0.0);
                let w = 1.0 - ease(t / k.arms_down_in);
                set_arms(pose, shoulders(k.land_arm, k.land_out), k.land_elbow, w);
                self.lean_forward(pose, k.stands_lean * (1.0 - ease(t / k.stands_in)));
                pose.target_pelvis_height -= k.gives * (1.0 - ease(t / k.gives_for));
            }
            _ if twisting || telem.feet_grounded => {}
            _ if input.arm_tuck => {
                let ball = ease((self.flip.flying - k.rise) / 0.05);
                pose.spine[0] = -mix(k.rise_spine, k.tuck_spine, ball);
                set_arms(pose, shoulders(mix(k.rise_arm, k.tuck_arm, ball), k.tuck_out), k.tuck_elbow, 1.0);
                set_legs(pose, mix(k.rise_hip, k.tuck_hip, ball), mix(k.rise_knee, k.tuck_knee, ball));
            }
            _ if self.flip.tucked => {
                pose.spine[0] = -k.open_spine;
                set_arms(pose, shoulders(k.open_arm, k.open_out), k.open_elbow, 1.0);
                set_legs(pose, k.open_hip, k.open_knee);
            }
            _ => {}
        }
    }

    fn lean_forward(&self, pose: &mut CoordinatedPoseTargets, lean: f32) {
        let fwd = [-self.facing_yaw.sin(), -self.facing_yaw.cos()];
        let up = &mut pose.target_torso_up;
        let y = up[1].max(0.2);
        let v = vector![up[0] / y + fwd[0] * lean, 1.0, up[2] / y + fwd[1] * lean].normalize();
        *up = [v.x, v.y, v.z];
    }

    /// The landing of a flip, for the fight for balance: which way is up for the trunk, how much lower the
    /// hips stay, and how much of the pose below applies.
    pub(crate) fn flip_landing(&self) -> Option<(Vector<Real>, f32)> {
        let k = self.opening_flip()?;
        if self.fall.phase != FallPhase::Recovering {
            return None;
        }
        let t = self.flip.standing.unwrap_or(0.0);
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let lean = k.stands_lean * (1.0 - ease(t / k.stands_in));
        Some(((Vector::y() + fwd * lean).normalize(), k.gives * (1.0 - ease(t / k.gives_for))))
    }

    /// Its arms and back.
    pub(crate) fn shape_flip_landing(&self, pose: &mut JointPose, trouble: f32) -> bool {
        let Some(k) = self.opening_flip().filter(|_| self.fall.phase == FallPhase::Recovering) else { return false };
        let t = self.flip.standing.unwrap_or(0.0);
        // Arms that have to save the balance do that.
        let w = (1.0 - ease(t / k.arms_down_in)) * (1.0 - 0.6 * ease((trouble - 0.6) / 0.4));
        let on = if self.flip.standing.is_some() { 1.0 } else { 0.0 };
        let x = mix(k.open_arm, k.land_arm, on);
        let arms = shoulders(x, mix(k.open_out, k.land_out, on));
        for side in 0..2 {
            for i in 0..3 {
                pose.shoulder[side][i] = mix(pose.shoulder[side][i], arms[side][i], w);
            }
            pose.elbow[side] = mix(pose.elbow[side], mix(k.open_elbow, k.land_elbow, on), w);
        }
        let bent = -mix(k.open_spine, k.land_spine, on);
        pose.spine[0] = mix(pose.spine[0], bent, 1.0 - ease(t / k.stands_in));
        true
    }
}

fn set_arms(pose: &mut CoordinatedPoseTargets, to: [[f32; 3]; 2], elbow: f32, w: f32) {
    for (s, to) in [(&mut pose.l_shoulder, to[0]), (&mut pose.r_shoulder, to[1])] {
        for i in 0..3 {
            s[i] = mix(s[i], to[i], w);
        }
    }
    pose.l_elbow_x = mix(pose.l_elbow_x, elbow, w);
    pose.r_elbow_x = mix(pose.r_elbow_x, elbow, w);
}

fn set_legs(pose: &mut CoordinatedPoseTargets, hip: f32, knee: f32) {
    // Knees a little apart, for the chest between them.
    let apart = 0.10 + 0.10 * (hip - 1.0).max(0.0);
    pose.l_hip = [hip, apart, -0.04];
    pose.r_hip = [hip, -apart, 0.04];
    pose.l_knee_x = -knee;
    pose.r_knee_x = -knee;
}
