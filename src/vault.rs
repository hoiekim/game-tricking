//! Vaulting over an obstacle with one hand on it.
//!
//! What gets the body over is what a person has, one after the other:
//!
//! 1. **Run-up** - the vault is asked for while the obstacle is still a few steps away. The run goes on
//!    until the right spot to push off from. Asked for too late, it pushes off too close.
//! 2. **Push of a leg** - the ordinary push-off (`push_off.rs`), no harder than in a jump and only
//!    while a foot stands. It passes a little beside the center of mass, which tips the body towards
//!    the hand.
//! 3. **Flight** - nothing but gravity acts. The legs swing up at the side.
//! 4. **Hand** - only while a hand is on the obstacle, that hand pushes ([`ParkourWorld::push_with_hand`]): one arm's strength
//!    at most, never a pull, no more sideways than its grip holds. What turns the body is that force
//!    beside the center of mass and nothing else.
//! 5. **Flight and landing** - judged like any other landing.
//!
//! Nothing holds the height of the body or turns it upright. Too slow, too close or too high, it comes
//! down on the obstacle or runs into it.

use rapier3d::prelude::*;

use crate::balance::Landing;
use crate::falling::FallPhase;
use crate::move_edits::Move;
use crate::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry};
use crate::push_off::PushPhase;
use crate::subconscious::CoordinatedPoseTargets;

type V = Vector<Real>;

/// Highest and lowest obstacle that is vaulted (m).
pub const HIGHEST: f32 = 1.30;
const LOWEST: f32 = 0.35;
/// A vault can be asked for this close to the obstacle (m), and this much earlier at speed (s).
const IN_REACH: f32 = 0.78;
const IN_REACH_TIME: f32 = 0.50;
/// The runner heads for the obstacle at least this straight (cosine).
const STRAIGHT: f32 = 0.80;
/// Share of the speed over ground that the last step keeps.
const KEEPS: f32 = 0.96;
/// About how long the leg pushes (s).
const LEG_PUSHES: f32 = 0.08;
/// Height of the hips above the floor when the foot leaves it (m).
const OFF_AT: f32 = 1.12;
/// A rail takes at least as much room as this (m).
const THINNEST: f32 = 0.30;
/// Height of the center of mass above the floor when the feet come down (m), and how far past the
/// obstacle that has to be (m).
const LANDS_AT: f32 = 0.95;
const LANDS_PAST: f32 = 0.40;
/// Rotational inertia of the body about the way it goes (kg m^2), roughly.
const INERTIA: f32 = 9.0;
/// Straight arm from the shoulder to the palm (m).
const ARM: f32 = 0.63;
const UPPER_ARM: f32 = 0.27;
const FOREARM: f32 = 0.36;
/// Most that one arm pushes, in body weights. Standing one-handed vaults over a bar measured 0.3 to
/// 0.6 (LAAS Parkour MoCap); at a run it is a short, harder push.
const ARM_FORCE: f32 = 0.80;
/// Skin on wood or steel.
const GRIP: f32 = 0.55;
/// A hand this far off its spot (m) pushes on nothing.
const HAND_SLIPS: f32 = 0.10;
/// The arm goes for the obstacle on its own from here on.
const ARM_TAKES_OVER: f32 = 0.25;
/// How fast it turns towards it (1/s) and at most (rad/s).
const ARM_AIMS: f32 = 30.0;
const ARM_FASTEST: f32 = 18.0;
/// The hand is on the obstacle this close to its top (m).
const TOUCHES: f32 = 0.05;
/// Legs that rest on the obstacle this long (s) end the vault there.
const BRUSHES: f32 = 0.05;
/// Stiffness of spine, hips and knees while the body is folded in the air (N m/rad).
pub(crate) const SPINE_HOLDS: f32 = 7100.0;
pub(crate) const HIPS_HOLD: f32 = 4000.0;
pub(crate) const KNEES_HOLD: f32 = 5300.0;
/// Coming down behind the obstacle, nothing holds the body before a sole is this close to the floor (m).
pub(crate) const SOLE_AT_FLOOR: f32 = 0.06;
/// Speed (m/s) that the styles are for.
const USUAL_SPEED: f32 = 5.4;

/// A way to vault: numbers that are picked for the obstacle and the speed. They say when to push, how
/// to lean and how to fold, never what holds the body up. Found by trying many run-ups at each kind of
/// obstacle and keeping what gets over cleanly.
macro_rules! style {
    ($($(#[$doc:meta])* $name:ident,)*) => {
        #[derive(Debug, Clone, Copy, Default)]
        struct Style { $($(#[$doc])* $name: f32,)* }

        const SAME: Style = Style { $($name: 0.0,)* };

        impl Style {
            fn mix(&self, other: &Self, t: f32) -> Self {
                Self { $($name: self.$name + (other.$name - self.$name) * t,)* }
            }

            fn add(&self, other: &Self, times: f32) -> Self {
                Self { $($name: self.$name + other.$name * times,)* }
            }
        }
    };
}

style! {
    /// The hips cross this far over the top (m).
    hips_over,
    /// and are still that high this far past either edge (m).
    passes,
    /// The last foot leaves the floor this much farther from the obstacle than an even flight asks for (m).
    off_earlier,
    /// The last foot stands this far through its stride (rad), from
    step_from,
    /// ... to.
    step_to,
    /// A runner who is still getting faster is taken to gain this much (m/s^2 at a standstill, nothing at a sprint).
    gains,
    /// The last steps get at most this much slower
    shortest_step,
    /// or quicker.
    longest_step,
    /// An overlong step counts this much more than a quick one, before it takes one step more.
    spares_long,
    /// Upward speed (m/s) that the last step is planned to give. (`push_off.rs` says what the leg can really do.)
    leg_gives,
    /// Coil of the last step (s),
    last_step,
    /// and how deep it is.
    coils,
    /// Upward speed (m/s) that the leg leaves to the hand.
    hand_helps,
    /// The body leans until the shoulder is this high over the top (m),
    shoulder_over,
    /// this much ahead rather than to the side (rad),
    leans_ahead,
    /// and between this far
    leans_least,
    /// and this far (rad).
    leans_most,
    /// It takes at least this long (s),
    leans_in,
    /// and is there this long before the shoulder gets to the obstacle (s).
    leans_early,
    /// How firmly the last step tips it to the side
    tips_side,
    /// and ahead,
    tips_ahead,
    /// there with at most this much angular momentum (N m s).
    tips_most,
    /// The hand goes onto the obstacle this far ahead of the shoulder
    hand_ahead,
    /// and out to the side (m),
    hand_out,
    /// aimed this long ahead (s).
    hand_leads,
    /// The hand turns the body so that it comes down leaning this far to the side
    lands_side,
    /// and ahead (rad),
    lands_ahead,
    /// as if it were this hard to turn to the side
    heavy_side,
    /// and ahead (kg m^2).
    heavy_ahead,
    /// It is used to give the body at most this much angular momentum (N m s).
    turns_most,
    /// What turning wrongly to the side
    minds_side,
    /// and missing height count, next to turning wrongly ahead.
    minds_height,
    /// The leg on the side of the hand folds up like this: hip,
    near_hip,
    /// across,
    near_out,
    /// knee (rad).
    near_knee,
    /// And the other one.
    far_hip,
    far_out,
    far_knee,
    /// The spine bends ahead and to the side (rad).
    spine_bends,
    spine_side,
    /// The arm goes out in this time,
    arm_in,
    /// the first leg swings up,
    swing_in,
    /// the rest of the body folds (s).
    shape_in,
    /// The legs open once hips and feet are this far past the far edge (m),
    opens,
    /// in this time (s),
    opens_in,
    /// to this length (m),
    leg_length,
    /// and come down this far ahead of the hips (m).
    near_lands,
    far_lands,
    /// The arm folds up like this once its hand is off (rad).
    arm_folds,
    arm_out,
}

/// Over a block as deep as the runner is tall.
const DEEP: Style = Style {
    hips_over: 1.022,
    passes: 0.142,
    off_earlier: -0.179,
    step_from: 0.647,
    step_to: 1.220,
    gains: 5.52,
    shortest_step: 0.791,
    longest_step: 1.580,
    spares_long: 2.000,
    leg_gives: 4.708,
    last_step: 0.123,
    coils: 0.184,
    hand_helps: 0.257,
    shoulder_over: 0.427,
    leans_ahead: 1.219,
    leans_least: 0.848,
    leans_most: 1.258,
    leans_in: 0.280,
    leans_early: 0.038,
    tips_side: 2.325,
    tips_ahead: 1.874,
    tips_most: 35.29,
    hand_ahead: 0.015,
    hand_out: 0.011,
    hand_leads: 0.093,
    lands_side: -1.502,
    lands_ahead: -0.216,
    heavy_side: 5.11,
    heavy_ahead: 10.78,
    turns_most: 33.57,
    minds_side: 0.362,
    minds_height: 0.332,
    near_hip: -0.054,
    near_out: 1.246,
    near_knee: -2.474,
    far_hip: 1.800,
    far_out: 0.118,
    far_knee: -2.479,
    spine_bends: 0.396,
    spine_side: 0.560,
    arm_in: 0.065,
    swing_in: 0.220,
    shape_in: 0.021,
    opens: -0.058,
    opens_in: 0.229,
    leg_length: 0.715,
    near_lands: 0.036,
    far_lands: 0.472,
    arm_folds: 0.417,
    arm_out: -1.058,
};

/// Over a rail.
const THIN: Style = Style {
    hips_over: 0.685,
    passes: 0.215,
    off_earlier: -0.006,
    step_from: 0.823,
    step_to: 1.116,
    gains: 9.49,
    shortest_step: 0.805,
    longest_step: 1.485,
    spares_long: 1.000,
    leg_gives: 4.716,
    last_step: 0.090,
    coils: 0.275,
    hand_helps: 1.142,
    shoulder_over: 0.667,
    leans_ahead: 0.519,
    leans_least: 0.350,
    leans_most: 1.226,
    leans_in: 0.249,
    leans_early: 0.021,
    tips_side: 1.340,
    tips_ahead: 1.635,
    tips_most: 99.00,
    hand_ahead: 0.145,
    hand_out: -0.019,
    hand_leads: 0.071,
    lands_side: -1.022,
    lands_ahead: 1.027,
    heavy_side: 6.85,
    heavy_ahead: 4.37,
    turns_most: 24.02,
    minds_side: 2.934,
    minds_height: 0.789,
    near_hip: 1.955,
    near_out: 0.400,
    near_knee: -2.618,
    far_hip: 1.520,
    far_out: 0.453,
    far_knee: -2.557,
    spine_bends: -0.750,
    spine_side: 0.317,
    arm_in: 0.065,
    swing_in: 0.220,
    shape_in: 0.021,
    opens: 0.150,
    opens_in: 0.277,
    leg_length: 0.851,
    near_lands: 0.676,
    far_lands: 0.056,
    arm_folds: -0.400,
    arm_out: -0.848,
};

/// Over a block below the hips.
const LOW: Style = Style {
    hips_over: 0.553,
    passes: 0.275,
    off_earlier: 0.141,
    step_from: 0.603,
    step_to: 1.127,
    gains: 9.49,
    shortest_step: 0.805,
    longest_step: 1.485,
    spares_long: 1.000,
    leg_gives: 4.716,
    last_step: 0.036,
    coils: 0.275,
    hand_helps: 1.447,
    shoulder_over: 0.660,
    leans_ahead: 0.870,
    leans_least: 0.683,
    leans_most: 1.226,
    leans_in: 0.099,
    leans_early: 0.021,
    tips_side: 1.800,
    tips_ahead: 0.854,
    tips_most: 99.00,
    hand_ahead: 0.599,
    hand_out: -0.005,
    hand_leads: -0.033,
    lands_side: -0.557,
    lands_ahead: 0.230,
    heavy_side: 13.76,
    heavy_ahead: 14.60,
    turns_most: 24.02,
    minds_side: 0.480,
    minds_height: 1.959,
    near_hip: 2.147,
    near_out: 0.215,
    near_knee: -3.029,
    far_hip: 2.474,
    far_out: 0.641,
    far_knee: -2.798,
    spine_bends: -0.750,
    spine_side: -0.162,
    arm_in: 0.060,
    swing_in: 0.054,
    shape_in: 0.010,
    opens: -0.220,
    opens_in: 0.217,
    leg_length: 0.911,
    near_lands: -0.060,
    far_lands: 0.496,
    arm_folds: -0.182,
    arm_out: -0.360,
};

/// What changes for each m/s of run-up above [`USUAL_SPEED`].
const DEEP_FASTER: Style = Style {
    hips_over: 0.161,
    shoulder_over: 0.247,
    tips_side: 0.173,
    tips_ahead: -0.095,
    tips_most: -2.81,
    hand_ahead: -0.072,
    lands_side: 0.416,
    lands_ahead: 0.288,
    ..SAME
};

/// The same.
const THIN_FASTER: Style = Style {
    tips_side: 0.172,
    tips_ahead: 1.017,
    lands_side: 0.007,
    lands_ahead: -0.002,
    ..SAME
};

/// The same.
const LOW_FASTER: Style = Style {
    hips_over: 0.076,
    shoulder_over: 0.064,
    tips_side: 0.037,
    tips_ahead: -0.922,
    hand_ahead: 0.017,
    lands_side: 0.812,
    lands_ahead: 0.705,
    ..SAME
};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum VaultPhase {
    #[default]
    None,
    /// Running up to the spot to push off from.
    RunUp,
    /// The last foot pushes.
    LegPush,
    /// In the air, with the hand on its way to the obstacle.
    Reaching,
    /// The hand is on the obstacle.
    OnHand,
    /// Off the hand and on the way down.
    Leaving,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Vault {
    pub phase: VaultPhase,
    /// Time in this phase, and since the foot left the floor (s).
    time: f32,
    flight: f32,
    /// A point at the foot of the obstacle's near face, the way across it, and how deep it is (m).
    front: [f32; 3],
    way: [f32; 3],
    depth: f32,
    /// How it is done, for this obstacle and speed.
    style: Style,
    /// Height of its top.
    pub top: f32,
    /// Where the hand is planted.
    pub plant: [f32; 3],
    /// How far legs and trunk, and the arm, have taken on the shape of a vault `[0, 1]`.
    shape: f32,
    arm: f32,
    /// The hand that goes onto the obstacle, 0 left and 1 right: the one across from the foot that
    /// pushes off, as in running. The leg on its side swings up first, this far `[0, 1]`.
    hand: usize,
    /// The foot that pushes off, 0 left and 1 right.
    foot: usize,
    swing: f32,
    /// How much quicker the last steps of the run-up go.
    pub(crate) step_rate: f32,
    /// How long the legs or the trunk have rested on the obstacle (s).
    rests: f32,
    /// Angular momentum that the body has once the hand has pushed (N m s).
    turning: [f32; 3],
    /// The push of the hand in the last step (N), for reports and tests.
    pub hand_force: [f32; 3],
}

impl Vault {
    pub fn is_active(&self) -> bool {
        self.phase != VaultPhase::None
    }

    /// Which hand it is, 0 left and 1 right.
    pub fn hand_used(&self) -> usize {
        self.hand
    }

    /// +1 for a vault on the left hand, -1 for its mirror image on the right.
    fn mirror(&self) -> f32 {
        if self.hand == 0 { 1.0 } else { -1.0 }
    }

    fn forearm(&self) -> BodyPart {
        [BodyPart::LeftForearm, BodyPart::RightForearm][self.hand]
    }

    /// Off the floor.
    pub fn is_airborne(&self) -> bool {
        matches!(self.phase, VaultPhase::Reaching | VaultPhase::OnHand | VaultPhase::Leaving)
    }

    pub(crate) fn shape(&self) -> f32 {
        self.shape
    }

    /// Picks how to do it, for the obstacle and a run-up at `speed`.
    fn run_up_at(&mut self, speed: f32) {
        let thin = ((1.6 - self.depth) / 1.2).clamp(0.0, 1.0);
        let low = ((0.95 - (self.top - self.front[1])) / 0.20).clamp(0.0, 1.0);
        let of = |deep: Style, rail: Style, block: Style| deep.mix(&rail, thin).mix(&block, low);
        self.style = of(DEEP, THIN, LOW).add(&of(DEEP_FASTER, THIN_FASTER, LOW_FASTER), speed - USUAL_SPEED);
    }

    /// How far past the near face `at` is, along the way across (m).
    fn along(&self, at: V) -> f32 {
        (at - V::from(self.front)).dot(&V::from(self.way))
    }

    fn enter(&mut self, phase: VaultPhase) {
        self.phase = phase;
        self.time = 0.0;
    }
}

fn smooth(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn flat(v: V) -> V {
    vector![v.x, 0.0, v.z]
}

/// To the right of the way `d`.
fn right_of(d: V) -> V {
    vector![-d.z, 0.0, d.x]
}

impl ParkourWorld {
    /// The top of something ahead that a runner going at `speed` could vault from here, and the
    /// distance to it.
    pub(crate) fn vault_ahead(&self, hips: V, ground: f32, speed: f32) -> Option<(f32, f32, V)> {
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let far = IN_REACH + IN_REACH_TIME * speed;
        [hips.y + 0.12, (hips.y - 0.32).max(ground + 0.25)].into_iter().find_map(|h| {
            let ray = Ray::new(point![hips.x, h, hips.z], fwd);
            let (_, hit) = self.query_pipeline.cast_ray_and_get_normal(
                &self.rigid_body_set,
                &self.collider_set,
                &ray,
                far,
                true,
                Self::env_query_filter(),
            )?;
            if hit.normal.y.abs() > 0.35 || -hit.normal.dot(&fwd) < STRAIGHT {
                return None;
            }
            let at = |past: f32| {
                let p = hips + fwd * (hit.time_of_impact + past);
                self.sample_surface_y(p.x, ground + 2.35, p.z, 2.6)
            };
            let top = at(0.10).max(at(0.32));
            (LOWEST..=HIGHEST).contains(&(top - ground)).then_some((top, hit.time_of_impact, -flat(hit.normal).normalize()))
        })
    }

    /// Starts and follows a vault. Runs before the other moves of a step.
    pub(crate) fn update_vault(&mut self, dt: f32, input: &LimbInput, telem: &PhysicsTelemetry) {
        self.vault.time += dt;
        self.vault.hand_force = [0.0; 3];
        let hips = V::from(telem.pelvis_pos);
        let (com, vel) = self.compute_com_state();
        match self.vault.phase {
            VaultPhase::None => {
                self.vault.shape = (self.vault.shape - dt / 0.15).max(0.0);
                self.vault.arm = (self.vault.arm - dt / 0.12).max(0.0);
                let asked = input.push_off
                    && input.arm_raise < -0.2
                    && telem.obstacle_vault_ready
                    && self.vault_cooldown <= 0.0
                    && self.foot_push_cooldown <= 0.0
                    && self.push.phase == PushPhase::Idle;
                if !asked || !telem.feet_grounded {
                    return;
                }
                let Some((top, gap, way)) = self.vault_ahead(hips, telem.ground_y, telem.speed_horiz) else { return };
                let front = hips + flat(vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()]) * gap;
                let mut depth = 0.1;
                while depth < 5.0 {
                    let p = front + way * depth;
                    if self.sample_surface_y(p.x, top + 0.5, p.z, 1.0) < top - 0.15 {
                        break;
                    }
                    depth += 0.05;
                }
                self.vault = Vault {
                    top,
                    front: [front.x, telem.ground_y, front.z],
                    way: way.into(),
                    depth,
                    ..Default::default()
                };
                self.vault.run_up_at(telem.speed_horiz);
                self.vault.enter(VaultPhase::RunUp);
                self.vault_cooldown = 0.55;
            }
            VaultPhase::RunUp => {
                let closing = vel.dot(&V::from(self.vault.way)).max(0.0);
                let to_edge = -self.vault.along(com);
                // (A runner who is still getting faster arrives sooner.)
                let gains = (self.vault.style.gains * (1.0 - closing / 5.4)).max(0.0);
                let arrives = |d: f32| {
                    let d = d.max(0.0);
                    2.0 * d / (closing + (closing * closing + 2.0 * gains * d).sqrt()).max(0.5)
                };
                let speed = closing + gains * arrives(to_edge - 1.0);
                self.vault.run_up_at(speed);
                let (_, off_at) = self.planned_flight(speed * KEEPS, self.vault.style.leg_gives);
                let left = arrives(to_edge - off_at.max(0.45)) - LEG_PUSHES;
                // The last strides get longer or shorter, so that a foot stands on the spot.
                let pi = std::f32::consts::PI;
                let (from, to) = (self.vault.style.step_from, self.vault.style.step_to);
                let into = (self.gait_phase - 0.5 * pi).rem_euclid(pi);
                let rate = 3.0 + 1.32 * (closing + speed) * 0.5;
                let then = into + rate * left.max(0.0);
                let miss = |k: f32| { let x = then - k * pi; if x < from { from - x } else if x > to { to - x } else { 0.0 } };
                // (An extra step rather than overlong ones.)
                let long = self.vault.style.spares_long;
                let cost = |c: f32| if c < 0.0 { -c * long } else { c };
                let change = (0..5).map(|k| miss(k as f32)).min_by(|a, b| cost(*a).total_cmp(&cost(*b))).unwrap_or(0.0);
                self.vault.step_rate = (1.0 + change / (rate * left.max(0.03))).clamp(self.vault.style.shortest_step, self.vault.style.longest_step);
                // Which stance of the stride that will be says which foot it is.
                let at = self.gait_phase - 0.5 * pi + self.vault.step_rate * rate * left.max(0.0);
                self.vault.foot = (at / pi).floor().rem_euclid(2.0) as usize;
                if left <= self.vault.style.last_step && telem.feet_grounded {
                    self.push.begin_vault(self.vault.style.last_step, self.vault.style.coils);
                    self.move_clock.begin(Move::SpeedVault);
                    self.vault.run_up_at(closing);
                    self.vault.enter(VaultPhase::LegPush);
                } else if self.vault.time > 0.8 || self.vault.along(hips) > -0.2 {
                    self.vault = Vault::default();
                }
            }
            VaultPhase::LegPush => {
                self.vault.arm = (self.vault.arm + dt / self.vault.style.arm_in).min(1.0);
                if self.push.phase == PushPhase::Gather {
                    let [l, r] = self.foot_support().clearance;
                    let hand = if l > r { 0 } else { 1 };
                    if hand != self.vault.hand {
                        (self.vault.hand, self.vault.arm) = (hand, 0.0);
                    }
                } else {
                    self.vault.swing = (self.vault.swing + dt / self.vault.style.swing_in).min(1.0);
                }
                if self.push.launched {
                    self.vault.flight = 0.0;
                    self.vault.enter(VaultPhase::Reaching);
                } else if self.push.phase == PushPhase::Idle {
                    // The floor went away under the last step.
                    self.vault = Vault::default();
                }
            }
            _ => self.fly_over(dt, com, vel, hips),
        }
        self.speed_vault_timer = if self.vault.is_airborne() { self.time_to_land(com, vel).max(dt) } else { 0.0 };
    }

    fn fly_over(&mut self, dt: f32, com: V, vel: V, hips: V) {
        self.vault.flight += dt;
        // Once the hand is off, the arm folds up out of the way of the obstacle.
        self.vault.arm = if self.vault.phase == VaultPhase::Leaving {
            (self.vault.arm - dt / 0.06).max(0.0)
        } else {
            (self.vault.arm + dt / self.vault.style.arm_in).min(1.0)
        };
        self.vault.swing = (self.vault.swing + dt / self.vault.style.swing_in).min(1.0);
        let past = self.vault.along(hips) - self.vault.depth;
        let soles = self.foot_support().feet;
        let feet_past = soles.iter().map(|f| self.vault.along(V::from(*f))).fold(f32::MAX, f32::min) - self.vault.depth;
        let shape_in = self.vault.style.shape_in;
        let (opens, open_in) = (self.vault.style.opens, self.vault.style.opens_in);
        let v = &mut self.vault;
        // The legs open once the feet are over the far edge, too.
        if v.phase == VaultPhase::Leaving && past.min(feet_past) > opens {
            v.shape = (v.shape - dt / open_in).max(0.0);
        } else {
            v.shape = (v.shape + dt / shape_in).min(1.0);
        }
        match v.phase {
            VaultPhase::Reaching => {
                let hand = self.hand();
                let way = V::from(self.vault.way);
                let on_top = (0.02..self.vault.depth - 0.02).contains(&self.vault.along(hand));
                let reached = on_top && hand.y - self.vault.top < TOUCHES && (self.shoulder() - hand).y > 0.15;
                if reached {
                    self.vault.plant = [hand.x, self.vault.top, hand.z];
                    self.vault.enter(VaultPhase::OnHand);
                    self.step_vaulted = true;
                } else if (self.shoulder() - com).dot(&way) + self.vault.along(com) > self.vault.depth + 0.2 {
                    // Over it without ever touching it.
                    self.vault.enter(VaultPhase::Leaving);
                }
            }
            VaultPhase::OnHand => {
                let arm = self.shoulder() - V::from(self.vault.plant);
                if arm.norm() > ARM + 0.03 || arm.y < 0.10 {
                    self.vault.enter(VaultPhase::Leaving);
                }
            }
            _ => {}
        }
        // Whatever comes down on the obstacle has not made it over.
        let rests = [BodyPart::LeftShin, BodyPart::RightShin, BodyPart::LeftThigh, BodyPart::RightThigh, BodyPart::Pelvis, BodyPart::Torso]
            .into_iter()
            .any(|p| self.touches_something(p));
        self.vault.rests = if rests { self.vault.rests + dt } else { (self.vault.rests - dt).max(0.0) };
        let support = self.foot_support();
        let beyond = past > 0.0;
        // (Feet that trail over the obstacle are above it, not at the floor behind it.)
        let at_floor = |i: usize| support.clearance[i] < 0.20 && support.feet[i][1] < self.vault.top - 0.10;
        if beyond && vel.y < 0.5 && (at_floor(0) || at_floor(1)) {
            self.push.launched = false;
            self.vault.shape = 0.0;
            self.vault.phase = VaultPhase::None;
            self.step_cleared = true;
        } else if self.vault.rests > BRUSHES {
            self.come_down_on_it();
        }
    }

    /// The vault ends on the obstacle, or against it: nothing carries the body on, and it fights for
    /// its balance or falls like after any other knock.
    fn come_down_on_it(&mut self) {
        self.vault = Vault { shape: self.vault.shape, arm: self.vault.arm, style: self.vault.style, ..Default::default() };
        self.push.launched = false;
        self.speed_vault_timer = 0.0;
        self.lose_the_vault();
    }

    fn touches_something(&self, part: BodyPart) -> bool {
        let ch = self.rig.colliders[part as usize];
        self.narrow_phase.contact_pairs_with(ch).any(|p| p.has_any_active_contact)
    }

    /// Seconds until the feet would come down behind the obstacle, falling as now.
    fn time_to_land(&self, com: V, vel: V) -> f32 {
        let g = -self.gravity.y;
        let drop = (com.y - self.vault.front[1] - LANDS_AT).max(0.0);
        (vel.y + (vel.y * vel.y + 2.0 * g * drop).sqrt()) / g
    }

    /// The flight that clears the obstacle evenly at `speed`: speed upward at toe-off (m/s) and how far
    /// before the obstacle that is (m).
    fn planned_flight(&self, speed: f32, most: f32) -> (f32, f32) {
        let g = -self.gravity.y;
        let half = self.vault.depth.max(THINNEST) * 0.5;
        let s = speed.max(1.5);
        let across = (half + self.vault.style.passes) / s;
        let rise = (self.vault.top + self.vault.style.hips_over - self.vault.front[1] - OFF_AT).max(0.1);
        let up = (2.0 * g * rise + (g * across).powi(2)).sqrt().min(most);
        (up, s * up / g - half + self.vault.style.off_earlier)
    }

    /// Speed upward (m/s) with which the body at `com` clears the rest of the obstacle and comes down behind it.
    fn rise_needed(&self, com: V, vel: V) -> f32 {
        let g = -self.gravity.y;
        let ahead = flat(vel).dot(&V::from(self.vault.way)).max(1.0);
        let at = self.vault.along(com);
        // Up over the near edge, still up over the far one, and down behind it.
        let over = |to: f32, height: f32| {
            let t = ((to - at) / ahead).max(0.02);
            if to < at { f32::MIN } else { (height - com.y) / t + 0.5 * g * t }
        };
        let hips = self.vault.top + self.vault.style.hips_over;
        over(self.vault.depth, hips - 0.10).max(over(self.vault.depth + LANDS_PAST, self.vault.front[1] + LANDS_AT))
    }

    /// Upward speed of the last step. The hand is going to help with the rest.
    pub(crate) fn vault_take_off(&self, most: f32) -> V {
        let (com, vel) = self.compute_com_state();
        let planned = self.planned_flight(flat(vel).norm() * KEEPS, 9.0).0;
        let up = planned.max(self.rise_needed(com, vel)) - self.vault.style.hand_helps;
        let up = up.clamp(1.5, 9.0).min(most);
        let v = flat(vel) * KEEPS;
        vector![v.x, up, v.z]
    }

    /// The foot that the last step is meant for is on the floor.
    pub(crate) fn last_foot_stands(&self, support: &crate::push_off::FootSupport) -> bool {
        support.touching[self.vault.foot]
    }

    /// Angular momentum that the last step gives the body, so that it leans over to the hand.
    pub(crate) fn vault_tips(&self) -> V {
        let way = V::from(self.vault.way);
        let (com, vel) = self.compute_com_state();
        let v = flat(vel).norm().max(1.0);
        // The lean has to be there when the shoulder gets to the obstacle.
        let after = (-self.vault.along(com) / v - self.vault.style.leans_early).max(self.vault.style.leans_in);
        let (side, ahead) = self.lean_to_reach(com, self.push.target_vel[1], after);
        let trunk = self.trunk_up();
        let side_now = -trunk.dot(&right_of(way)).clamp(-1.0, 1.0).asin() * self.vault.mirror();
        let ahead_now = trunk.dot(&way).clamp(-1.0, 1.0).asin();
        // (Turning about the way ahead tips it to the right.)
        (-way * self.vault.mirror() * (side - side_now) / after * self.vault.style.tips_side + Vector::y().cross(&way) * ((ahead - ahead_now) / after * self.vault.style.tips_ahead).min(self.vault.style.tips_most / INERTIA)) * INERTIA
    }

    /// How far to lean to the side and ahead (rad) so that the hand reaches the top of the obstacle
    /// `after` seconds from now, going up at `up`.
    fn lean_to_reach(&self, com: V, up: f32, after: f32) -> (f32, f32) {
        let air = (after - 0.5 * LEG_PUSHES).max(0.0);
        let height = com.y + up * air + 0.5 * self.gravity.y * air * air;
        let wanted = self.vault.top + self.vault.style.shoulder_over - height;
        let (s, c) = self.vault.style.leans_ahead.sin_cos();
        let most = self.vault.style.leans_most;
        let mut lean = self.vault.style.leans_least;
        while lean < most && 0.38 * lean.cos() - 0.21 * (lean * c).sin() > wanted {
            lean += 0.05;
        }
        (lean * c, lean * s)
    }

    fn shoulder(&self) -> V {
        self.distal_point(BodyPart::Torso, vector![-0.21 * self.vault.mirror(), 0.16, 0.0])
    }

    /// The palm, on the skin of the forearm's end.
    fn hand(&self) -> V {
        self.distal_point(self.vault.forearm(), vector![0.0, -0.22, 0.0])
    }

    /// The push of the planted hand. Everything it does to the body is this one force at this one
    /// point, so it can turn the body only as far as it passes beside the center of mass.
    pub(crate) fn push_with_hand(&mut self, dt: f32) {
        if self.vault.phase != VaultPhase::OnHand {
            return;
        }
        let (com, vel) = self.compute_com_state();
        let (mass, g) = (self.rig_mass(), -self.gravity.y);
        let plant = V::from(self.vault.plant);
        let hand = self.hand();
        let r = hand - com;
        // A hand that has come off its spot pushes on nothing.
        let on = smooth((HAND_SLIPS - (hand - plant).norm()) / (HAND_SLIPS - 0.5 * HAND_SLIPS));
        // The arm takes up the load, and lets go of it as it gets to its full length.
        let length = (self.shoulder() - plant).norm();
        let loads = on * smooth(self.vault.time / 0.05) * smooth((ARM + 0.03 - length) / 0.06);
        let most = ARM_FORCE * mass * g * self.push_effort() * loads;
        let need = self.rise_needed(com, vel);
        let need_up = (mass * ((need - vel.y) / 0.08 + g)).clamp(0.0, most);
        // How the body should turn from here on: over to the hand first, and once the hips are past
        // it, back so that it is upright when the feet come down.
        let way = V::from(self.vault.way);
        let trunk = self.trunk_up();
        let side_now = -trunk.dot(&right_of(way)).clamp(-1.0, 1.0).asin() * self.vault.mirror();
        let ahead_now = trunk.dot(&way).atan2(trunk.y);
        let time = self.time_to_land(com, vel).clamp(0.15, 0.7);
        // The turn that is left over at the end of the push goes on until the feet come down.
        let back = (self.vault.style.lands_ahead - ahead_now) * self.vault.style.heavy_ahead / time;
        let over = (self.vault.style.lands_side - side_now) * self.vault.style.heavy_side / time;
        let l = self.compute_angular_momentum_com();
        // (Turning about the way ahead tips the body to the right.)
        let wanted = (-way * self.vault.mirror() * over + Vector::y().cross(&way) * back).cap_magnitude(self.vault.style.turns_most);
        let moment = (wanted - l) / 0.08;
        // r x F = moment, for the two axes that a force through this point can serve. How hard to push
        // is a choice between the height that is still needed and turning the body the right way.
        let h = r.y.min(-0.2);
        let push = |up: f32| {
            let side = vector![(r.x * up - moment.z) / h, 0.0, (moment.x + r.z * up) / h].cap_magnitude(GRIP * up);
            side + Vector::y() * up
        };
        let costs = |up: f32| {
            let wrong = (r.cross(&push(up)) - moment) * 0.08 / 10.0;
            (wrong.dot(&right_of(way))).powi(2) + self.vault.style.minds_side * wrong.dot(&way).powi(2) + (self.vault.style.minds_height * (up - need_up) / most.max(1.0)).powi(2)
        };
        let up = (0..=10).map(|i| most * i as f32 * 0.1).min_by(|a, b| costs(*a).total_cmp(&costs(*b))).unwrap_or(0.0);
        let force = push(up);
        self.vault.hand_force = force.into();
        self.vault.turning = (l + r.cross(&force) * dt).into();
        // The solver's own contact of the hand is part of that push.
        let felt = self.push_on(self.vault.forearm());
        let force = vector![force.x, (force.y - felt).max(0.0), force.z];
        let (v_after, l_after) = (vel + force * (dt / mass), l + r.cross(&force) * dt);
        // The grip holds the palm where it is, while the elbow goes on with the body.
        self.hold_palm(plant, dt);
        let (_, now) = self.compute_com_state();
        let forearm = self.rigid_body_set[self.part_handle(self.vault.forearm())].mass();
        let dv = (v_after - now) * (mass / (mass - forearm));
        for part in BodyPart::ALL.into_iter().filter(|p| *p != self.vault.forearm()) {
            let h = self.part_handle(part);
            let rb = &mut self.rigid_body_set[h];
            let v = *rb.linvel() + dv;
            rb.set_linvel(v, true);
        }
        let now = self.compute_angular_momentum_com();
        self.add_angular_momentum(l_after - now);
    }

    /// The joints of a body on one hand give and take a little rotation of their own in every step. That
    /// is given back, as in free flight: only the push of the hand turns the body.
    pub(crate) fn turn_with_the_hand_only(&mut self) -> Option<[f32; 3]> {
        let forearm = self.vault.forearm();
        if BodyPart::ALL.into_iter().any(|p| p != forearm && self.touches_something(p)) {
            return None;
        }
        let now = self.compute_angular_momentum_com();
        self.add_angular_momentum(V::from(self.vault.turning) - now);
        Some(self.vault.turning)
    }

    /// Turns the forearm about the elbow so that the palm stays at `spot`.
    fn hold_palm(&mut self, spot: V, dt: f32) {
        let h = self.part_handle(self.vault.forearm());
        let palm = self.hand();
        let rb = &mut self.rigid_body_set[h];
        let elbow = (rb.position() * point![0.0, FOREARM - 0.22, 0.0]).coords;
        let v_elbow = rb.velocity_at_point(&elbow.into());
        let v_palm = (spot - palm) * (0.4 / dt);
        let along = palm - elbow;
        let w = along.cross(&(v_palm - v_elbow)) / along.norm_squared();
        let v = v_elbow + w.cross(&(rb.center_of_mass().coords - elbow));
        rb.set_angvel(w, true);
        rb.set_linvel(v, true);
    }

    fn trunk_up(&self) -> V {
        let up = |p: BodyPart| self.rigid_body_set[self.part_handle(p)].position().rotation * Vector::y();
        (up(BodyPart::Pelvis) + up(BodyPart::Torso)).normalize()
    }

    /// Upward force of the solver's contacts on one part in the last step (N).
    fn push_on(&self, part: BodyPart) -> f32 {
        let ch = self.rig.colliders[part as usize];
        let mut sum = 0.0;
        for pair in self.narrow_phase.contact_pairs_with(ch).filter(|p| p.has_any_active_contact) {
            let away = if pair.collider1 == ch { -1.0 } else { 1.0 };
            for m in &pair.manifolds {
                sum += m.data.normal.y * away * m.points.iter().map(|p| p.data.impulse).sum::<f32>();
            }
        }
        (sum / self.integration_parameters.dt.max(1e-4)).max(0.0)
    }

    /// Arm on its way to the obstacle or on it, legs swung up at the side.
    pub(crate) fn shape_vault(&self, pose: &mut CoordinatedPoseTargets) {
        let v = &self.vault;
        if v.arm <= 0.0 && v.shape <= 0.0 && v.swing <= 0.0 {
            return;
        }
        let way = V::from(v.way);
        if way.norm_squared() < 0.5 {
            return;
        }
        let mix = |a: f32, b: f32, t: f32| a + (b - a) * t;
        let mix3 = |a: [f32; 3], b: [f32; 3], t: f32| [mix(a[0], b[0], t), mix(a[1], b[1], t), mix(a[2], b[2], t)];
        // (The arm has motors of its own, see `reach_with_hand`.)
        if v.arm > ARM_TAKES_OVER {
            let now = self.measure_joint_angles();
            if v.hand == 0 {
                (pose.l_shoulder, pose.l_elbow_x) = (now.l_shoulder, now.l_elbow_x);
            } else {
                (pose.r_shoulder, pose.r_elbow_x) = (now.r_shoulder, now.r_elbow_x);
            }
        }

        // Legs folded up, the right one to the side and ahead. They open again for the landing.
        let s = smooth(v.shape);
        let open = if v.phase == VaultPhase::Leaving { 1.0 - s } else { 0.0 };
        let s = if open > 0.0 { 1.0 } else { s };
        let legs = |fold: [f32; 3], land: [f32; 3]| mix3(fold, land, open);
        // For the landing the feet go under the body, one ahead of the other, wherever the hips point.
        let under = |i: usize, ahead: f32| {
            let hip = self.distal_point(BodyPart::Pelvis, vector![if i == 0 { -0.10 } else { 0.10 }, -0.09, 0.0]);
            let (h, k) = self.leg_to(i, hip + way * ahead - Vector::y() * self.vault.style.leg_length);
            [h[0], h[2], k]
        };
        let (m, near, far) = (v.mirror(), v.hand, 1 - v.hand);
        let mut leg = [[0.0; 3]; 2];
        leg[near] = legs([self.vault.style.near_hip, self.vault.style.near_out * m, self.vault.style.near_knee], under(near, self.vault.style.near_lands));
        leg[far] = legs([self.vault.style.far_hip, self.vault.style.far_out * m, self.vault.style.far_knee], under(far, self.vault.style.far_lands));
        let first = if v.phase == VaultPhase::None { s } else { s.max(smooth(v.swing)) };
        let mut share = [s; 2];
        share[near] = first;
        pose.spine = mix3(pose.spine, mix3([self.vault.style.spine_bends, 0.0, self.vault.style.spine_side * m], [-0.1, 0.0, 0.0], open), s);
        pose.l_hip = mix3(pose.l_hip, [leg[0][0], 0.0, leg[0][1]], share[0]);
        pose.l_knee_x = mix(pose.l_knee_x, leg[0][2], share[0]);
        pose.r_hip = mix3(pose.r_hip, [leg[1][0], 0.0, leg[1][1]], share[1]);
        pose.r_knee_x = mix(pose.r_knee_x, leg[1][2], share[1]);
        let out = smooth(v.shape);
        if v.phase == VaultPhase::Leaving && v.arm <= ARM_TAKES_OVER {
            let up = out * (1.0 - v.arm / ARM_TAKES_OVER);
            let (shoulder, elbow) = if v.hand == 0 { (&mut pose.l_shoulder, &mut pose.l_elbow_x) } else { (&mut pose.r_shoulder, &mut pose.r_elbow_x) };
            *shoulder = mix3(*shoulder, [self.vault.style.arm_folds, 0.0, self.vault.style.arm_out * m], up);
            *elbow = mix(*elbow, 1.5, up);
        }
        // The free arm goes out to its side.
        let (shoulder, elbow) = if v.hand == 0 { (&mut pose.r_shoulder, &mut pose.r_elbow_x) } else { (&mut pose.l_shoulder, &mut pose.l_elbow_x) };
        *shoulder = mix3(*shoulder, [0.72, 0.0, 0.85 * m], out);
        *elbow = mix(*elbow, 0.42, out);
        if v.is_airborne() {
            pose.head_vestibular_strength = 0.0;
        }
    }

    /// Muscles of the arm that reaches for the obstacle, or holds the hand where it is planted. They
    /// turn the upper arm the shortest way.
    pub(crate) fn reach_with_hand(&mut self) {
        let v = &self.vault;
        if v.arm <= ARM_TAKES_OVER || !v.is_active() {
            return;
        }
        let way = V::from(v.way);
        let shoulder = self.shoulder();
        let (_, vel) = self.compute_com_state();
        let target = if v.phase == VaultPhase::OnHand {
            V::from(v.plant) - Vector::y() * 0.02
        } else {
            // Where the shoulder is going to pass, on the obstacle.
            let p = shoulder + flat(vel) * self.vault.style.hand_leads + way * self.vault.style.hand_ahead - right_of(way) * self.vault.style.hand_out * v.mirror();
            let edge = 0.10_f32.min(v.depth * 0.5);
            let on = v.along(p).clamp(edge, v.depth - edge);
            let p = p + way * (on - v.along(p));
            vector![p.x, v.top - 0.02, p.z]
        };
        // The arm also moves along with where the body carries the shoulder in the next instant.
        const SOON: f32 = 1.0 / 120.0;
        let trunk = &self.rigid_body_set[self.part_handle(BodyPart::Torso)];
        let torso = trunk.position().rotation;
        let carried = trunk.velocity_at_point(&shoulder.into());
        let turned = Rotation::from_scaled_axis(trunk.angvel() * SOON) * torso;
        let (to, bend) = self.arm_to(torso, target - shoulder);
        let (then, bend_then) = self.arm_to(turned, target - shoulder - carried * SOON);
        let arm = self.rigid_body_set[self.part_handle([BodyPart::LeftUpperArm, BodyPart::RightUpperArm][v.hand])].position().rotation;
        let turn = to * (torso.inverse() * arm).inverse();
        let speed = (turn.scaled_axis() * ARM_AIMS + (then * to.inverse()).scaled_axis() * (1.0 / SOON)).cap_magnitude(ARM_FASTEST);
        let bends = ((bend_then - bend) / SOON).clamp(-ARM_FASTEST, ARM_FASTEST);
        let j = &self.rig.joints;
        let (at_shoulder, at_elbow) = if v.hand == 0 { (j.l_shoulder, j.l_elbow) } else { (j.r_shoulder, j.r_elbow) };
        if let Some(j) = self.impulse_joint_set.get_mut(at_shoulder) {
            for (axis, w) in [(JointAxis::AngX, speed.x), (JointAxis::AngY, speed.y), (JointAxis::AngZ, speed.z)] {
                j.data.set_motor(axis, 0.0, w, 0.0, 480.0);
            }
        }
        if let Some(j) = self.impulse_joint_set.get_mut(at_elbow) {
            j.data.set_motor(JointAxis::AngX, bend, bends, 3900.0, 104.0);
        }
    }

    /// Shoulder rotation in the frame of the trunk and elbow bend that put the palm `d` away from the
    /// shoulder.
    fn arm_to(&self, torso: Rotation<Real>, d: V) -> (Rotation<Real>, f32) {
        let len = d.norm().clamp(0.20, ARM - 0.002);
        let inner = ((UPPER_ARM.powi(2) + FOREARM.powi(2) - len * len) / (2.0 * UPPER_ARM * FOREARM)).clamp(-1.0, 1.0);
        let bend = std::f32::consts::PI - inner.acos();
        let back = (FOREARM * bend.sin()).atan2(UPPER_ARM + FOREARM * bend.cos());
        // Swung forward by `swing` and out to the side by `out`, which is shared between two axes so
        // that it stays smooth when the arm points straight ahead. (The elbow brings the hand forward.)
        let u = torso.inverse() * d.normalize();
        let (swing, out) = ((-u.z).atan2(-u.y), u.x.clamp(-0.95, 0.95).asin());
        let l = &self.joint_limits;
        let [lx, ly, lz] = if self.vault.hand == 0 { [l.l_shoulder_x, l.l_shoulder_y, l.l_shoulder_z] } else { [l.r_shoulder_x, l.r_shoulder_y, l.r_shoulder_z] };
        let to = Rotation::from_euler_angles(
            (swing - back).clamp(lx[0], lx[1]),
            (-out * swing.sin()).clamp(ly[0], ly[1]),
            (out * swing.cos()).clamp(lz[0], lz[1]),
        );
        (to, bend)
    }

    /// Knocked off its feet by the obstacle it wanted to cross.
    fn lose_the_vault(&mut self) {
        if self.fall.phase != FallPhase::None {
            return;
        }
        let lies = [BodyPart::Pelvis, BodyPart::Torso].into_iter().any(|p| self.touches_something(p));
        if lies || self.is_kneeling() {
            self.leave_the_feet(Landing::Lost);
        } else {
            self.react_to_knock(true);
        }
    }
}
