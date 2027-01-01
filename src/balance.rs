//! Landing judgement and the fight for balance after a shaky landing.
//!
//! At touchdown the body's own motion decides how the landing ends ([`judge_landing`]):
//!
//! * **Stable** - the feet are under the center of mass and the trunk is close to upright. Normal
//!   control absorbs the landing.
//! * **Shaky** - the body is tipping, but a step or two can still catch it. Instinct takes over
//!   (`FallPhase::Recovering`): the legs give and push, the feet step under the falling body, the
//!   arms swing. It ends standing, or in a fall.
//! * **Lost** - the feet are too far from where the body is going. Nothing holds it up, so it
//!   topples straight away.
//!
//! While balance is being fought for, the only outside force on the body is one its feet can really
//! get from the ground ([`ground_reaction`]): it pushes and never pulls, stays inside the friction
//! cone, and acts at a point under a planted sole. A body leaning too far for that keeps falling,
//! however hard the legs push. That is also what limits the balance torque of a normal landing.

use rapier3d::prelude::*;

use crate::falling::{FallPhase, JointPose, Tone, RUNNING, STUMBLES_WITHIN, TOO_FAST_TO_LAND};
use crate::physics::{BodyPart, LimbInput, ParkourWorld};

type V = Vector<Real>;

/// Every threshold that decides how a landing ends. Tune landings here.
pub mod tuning {
    /// Trunk lean (rad), and distance from the feet to where the body is heading (m), that each
    /// alone make a landing `1.0` unstable.
    pub const LEAN_SCALE: f32 = 1.15;
    pub const REACH_SCALE: f32 = 0.79;
    /// How far ahead the lean is judged with the current rotation (s).
    pub const LOOK_AHEAD: f32 = 0.0687;
    /// This long before a shaky landing the legs start reaching for the right spot (s), if the body
    /// won't lean more than `PREPARE_LEAN` (rad) by then.
    pub const PREPARE_TIME: f32 = 0.173;
    /// And this much longer for every meter that the feet are away from it (s/m).
    pub const PREPARE_PER_M: f32 = 0.0722;
    pub const PREPARE_LEAN: f32 = 1.55;
    /// Below this instability a landing is stable, above `LOST` it can't be saved.
    pub const STABLE: f32 = 0.42;
    pub const LOST: f32 = 1.02;
    /// Vertical speed (m/s) from which hard landings get less forgiving, and at which legs fold.
    pub const HARD_LANDING: f32 = 6.5;
    /// Horizontal speed (m/s) that legs can simply carry on running out of, by direction.
    pub const RUN_OUT_FORWARD: f32 = 6.0;
    pub const RUN_OUT_OTHER: f32 = 1.6;
    /// An experienced body saves landings a novice can't: `LOST` at 0 and at 100 experience.
    pub const LOST_BY_EXPERIENCE: [f32; 2] = [0.88, 1.10];

    /// The legs also start reaching when more rotation than this is left (rad/s).
    pub const PREPARE_SPIN: f32 = 1.71;
    /// The feet come down where the landing takes `ROTATION_TAKEN` of the rotation and
    /// `BRAKE_ON_LANDING` of the speed over ground out of the body, while the legs drive it up at
    /// `LEG_DRIVE` (m/s). They reach up to `REACH_LIMIT` (m) from the hips, and go `REACH_SHARE` of the way from where they are now. Legs that swing far in the
    /// air turn the trunk the other way.
    pub const ROTATION_TAKEN: f32 = 1.42;
    pub const BRAKE_ON_LANDING: f32 = 0.54;
    pub const LEG_DRIVE: f32 = 3.81;
    pub const REACH_LIMIT: f32 = 0.583;
    pub const REACH_SHARE: f32 = 0.856;

    /// A tuck let go early is held on while the open body, with this inertia (kg m^2), would come
    /// to the floor more than `SHORT_OF_UPRIGHT` (rad) short of upright. The center of mass is
    /// `LANDING_HEIGHT` (m) up at touchdown.
    pub const OPEN_INERTIA: f32 = 7.98;
    pub const SHORT_OF_UPRIGHT: f32 = -0.6;
    pub const LANDING_HEIGHT: f32 = 1.01;

    /// Strongest push of both legs and of one (N), for a body of 64 kg.
    pub const LEGS_FORCE: f32 = 6000.0;
    pub const LEG_FORCE: f32 = 4200.0;
    /// Power (W) that legs can put into the speed over ground.
    pub const LEG_POWER: f32 = 3500.0;
    /// Push (N) of a leg that isn't under the body, while still coming down fast. More would only
    /// throw the body farther away. `Fight::throw_force` holds after that.
    pub const THROW_FALLING: f32 = 4030.0;
    /// After a trick the legs drive the body up to this fast (m/s), see `Fight::catch_up_speed`.
    pub const CATCH_UP_AFTER_A_TRICK: f32 = 2.8;
    /// The legs can't save a body that would need a foot farther than this from under it (m) ...
    pub const BEYOND_SAVING: f32 = 0.5;
    /// ... and never turn it over faster than this (rad/s^2), nor hold on harder than this (N m).
    pub const TOPPLES: f32 = 20.0;
    pub const KNEE_GIVES: f32 = 80.0;
    pub const HIP_GIVES: f32 = 150.0;
    /// Shoe on concrete.
    pub const FRICTION: f32 = 1.0;
    /// Sole from the ankle: toes, heel and half the width (m).
    pub const TOES: f32 = 0.21;
    pub const HEEL: f32 = 0.12;
    pub const HALF_WIDTH: f32 = 0.08;
    /// Stiffness (1/s^2) and damping (1/s) with which the legs right the trunk and lift the hips to
    /// `STAND_HEIGHT` (m).
    pub const RIGHTING: [f32; 2] = [180.0, 17.7];
    pub const STAND_UP: [f32; 2] = [135.0, 18.4];
    /// Trunk upright less than this (cosine) after a trip, the hands go for the floor.
    pub const REACHES_BELOW: f32 = 0.90;
    pub const STAND_HEIGHT: f32 = 0.954;
    /// It counts as upright and calm well below this lean (rad) and rotation (rad/s).
    pub const UPRIGHT_LEAN: f32 = 0.175;
    pub const UPRIGHT_SPIN: f32 = 2.1;
    /// How hard the legs brake the speed over ground (1/s).
    pub const BRAKE: f32 = 1.0;
    /// Share of the sideways push that goes into righting the body, the rest brakes it.
    pub const RIGHTING_SHARE: f32 = 1.0;
    /// Share that goes over to braking once the body is upright and calm.
    pub const BRAKE_UPRIGHT: f32 = 0.126;
    /// The floor holds a planted sole with this stiffness (N/m) and damping (N s/m), up to friction.
    pub const HOLD: [f32; 2] = [3080.0, 102.0];
    pub const LEG_STIFFNESS: f32 = 7500.0;

    /// A step waits until the legs have slowed the drop to this (m/s).
    pub const ABSORBED: f32 = -0.309;
    /// How many balance steps.
    pub const MAX_STEPS: u32 = 7;
    /// How much of a step's speed the leg motors are told.
    pub const SWING_LEAD: f32 = 0.971;
    /// A planted leg longer than this comes off (m).
    pub const LEG_LET_GO: f32 = 1.0;
    /// A foot that has pushed off trails no farther than this from under its hip (m).
    pub const TRAILS: f32 = 0.50;
    /// Stumbling to a side faster than this (m/s), the hips turn this fast (rad/s), with up to this grip (N m).
    pub const TURNS: [f32; 3] = [1.26, 6.3, 40.0];
    /// A trick may take its first step leaning no more than this from the way it lands (rad), and still has landed
    /// well. So has any other landing with a first step at no more than this speed (m/s).
    /// With the hips no higher than `DEEP` (m) the legs still take the landing, however it leans.
    pub const STRAIGHT: f32 = 0.4;
    pub const DEEP: f32 = 0.65;
    pub const SETTLES: f32 = 0.6;
    /// Speed of the arms that wheel for balance (rad/s).
    pub const ARMS_WHEEL: f32 = 6.0;

    /// A lean (rad) that grows faster than this (rad/s) after a landing calls for the fight.
    pub const TIPPING: [f32; 2] = [0.25, 0.3];
    /// So does a stopping point this far beyond the soles (m).
    pub const STEP_NOW: f32 = 0.25;
    /// In a plain drop the feet come down at most this far from under the body (m), with the hips
    /// this high above them (m).
    pub const FEET_OFF_CENTER: f32 = 0.15;
    pub const LEG_LENGTH_DOWN: f32 = 0.82;
    /// Rotation (rad/s) up to which a landing at a run is run out of, and the speed (m/s) from
    /// which the body runs on even with the stick let go.
    pub const RUNNER_SPIN: f32 = 3.5;
    pub const RUNS_ON_ALONE: f32 = 2.0;
    /// Lean (rad) that a landing at a run still runs out of, forward and any other way.
    pub const RUNNER_LEAN: [f32; 2] = [0.85, 0.45];
    /// Faster ahead than this (m/s), leaning less (rad) and rotating slower (rad/s), a saved
    /// landing carries on as a run.
    pub const RUN_ON: [f32; 3] = [1.0, 0.3, 2.0];
    /// The fight is lost beyond this lean (rad) or below this pelvis height (m). It ends after
    /// `GIVE_UP_TIME` (s) or `MAX_STEPS`, saved if the body leans less than `UPRIGHT_ENOUGH` (rad).
    pub const GIVE_UP_LEAN: f32 = 1.10;
    pub const GIVE_UP_HEIGHT: f32 = 0.40;
    pub const GIVE_UP_TIME: f32 = 2.0;
    pub const UPRIGHT_ENOUGH: f32 = 0.35;
    /// The landing of a trick has become a fight for balance once the trunk tips this far from where it is held
    /// (cosine), or with the second step, or when it takes longer than this (s).
    pub const TRUNK_TIPS: f32 = 0.70;
    pub const LANDED_BY: f32 = 0.8;
    /// Or with the hips this low (m) and still on the way down.
    pub const SINKS_TO: f32 = 0.50;
    /// Stiffness of the back (N m/rad). A slack one folds over the legs that try to save the body.
    pub const TRUNK_STIFFNESS: f32 = 5000.0;
    /// And of the neck that keeps the head level.
    pub const NECK_STIFFNESS: f32 = 16000.0;
}
use tuning::*;

/// How the legs save the body.
#[derive(Clone, Copy)]
struct Fight {
    /// How long a step takes (s), how much longer per meter, and the most.
    step_time: [f32; 3],
    /// The foot goes this far past the stopping point (m), as reckoned this long after it lands (s).
    step_margin: f32,
    step_delay: f32,
    /// Lift of a step: `lift * (at_least + length).min(1.2)` (m), and the part of the step in which the foot comes up.
    step_lift: [f32; 2],
    comes_up: f32,
    /// The part of a step spent moving across.
    swing_across: f32,
    /// A foot reaches this far from under the hips (m), as far as the leg goes from hips that sink to this height (m).
    step_reach: f32,
    sinks_for_it: f32,
    /// The feet stay this far apart sideways (m). Stepping twice with one foot counts as this much
    /// farther from the goal (m).
    feet_apart: f32,
    same_foot: f32,
    /// How close to its goal the foot may land early (m), and the part of a step after which the only foot on
    /// the floor holds.
    arrived: f32,
    only_foot_holds: f32,
    /// The stopping point this far outside the soles (m) calls for a step.
    out_of_balance: f32,
    /// A step keeps the hips within this length of leg from a sole ahead, which comes down on the heel, and from one
    /// that trails on its toes, and this much lower (m).
    leg_reach: [f32; 2],
    crouch: f32,
    /// Between steps the hips come up no harder than from this far below (m), with this damping (1/s).
    rise: f32,
    rise_damping: f32,
    /// Lever (s) with which a rotation moves the stopping point.
    spin_lever: f32,
    /// The legs never drive the body faster over ground than it came down, or than this (m/s).
    catch_up_speed: f32,
    /// How far beyond the stopping point the soles press.
    press: f32,
    /// Push (N) of a leg that isn't under the body, but at least this share of the weight.
    throw_force: f32,
    least_push: f32,
}

/// Thrown back by a wall, and while the legs take the landing of a trick.
const THROWN: Fight = Fight {
    step_time: [0.164, 0.0725, 0.32],
    step_margin: 0.0488,
    step_delay: 0.0848,
    step_lift: [0.164, 0.5],
    comes_up: 0.3,
    swing_across: 0.815,
    step_reach: 0.70,
    sinks_for_it: 2.0,
    feet_apart: 0.184,
    same_foot: 0.000443,
    arrived: 0.03,
    only_foot_holds: 0.78,
    out_of_balance: 0.135,
    leg_reach: [1.11, 1.11],
    crouch: 0.011,
    rise: 0.35,
    rise_damping: STAND_UP[1],
    spin_lever: 0.177,
    catch_up_speed: 2.19,
    press: 1.26,
    throw_force: 1860.0,
    least_push: 0.311,
};

/// While the legs take the landing, up to the step that may belong to that of a trick.
const LEGS_TAKE_IT: Fight = Fight {
    step_time: [0.16, 0.0532, 0.32],
    step_margin: 0.0,
    step_delay: 0.12,
    step_lift: [0.187, 0.5],
    swing_across: 0.773,
    catch_up_speed: 3.6,
    press: 1.49,
    throw_force: 3500.0,
    least_push: 0.272,
    ..THROWN
};

/// After a landing. Picked by a search over thousands of stumbles for few falls and for steps like those of people
/// who catch themselves: few, low (5 to 15 cm) and long enough to brake, with hips that sink for them and a foot
/// on the floor nearly all the time.
const LANDED: Fight = Fight {
    step_time: [0.17, 0.036, 0.346],
    step_margin: 0.0,
    step_delay: 0.09,
    step_lift: [0.14, 0.2],
    comes_up: 0.47,
    swing_across: 0.773,
    step_reach: 0.50,
    sinks_for_it: 0.854,
    feet_apart: 0.239,
    same_foot: 0.042,
    arrived: 0.027,
    only_foot_holds: 0.587,
    out_of_balance: 0.162,
    leg_reach: [0.88, 0.926],
    crouch: 0.018,
    rise: 0.202,
    rise_damping: 28.6,
    spin_lever: 0.155,
    catch_up_speed: 4.0,
    press: 1.49,
    throw_force: 3500.0,
    least_push: 0.272,
};

/// Stumbling backward. A hip lets the leg reach less far that way, so the steps are shorter and quicker.
const BACKWARD: Fight = Fight { step_lift: [0.13, 0.5], comes_up: 0.47, ..LEGS_TAKE_IT };

/// After running into something.
const HIT: Fight = Fight { throw_force: 1860.0, least_push: 0.311, ..LANDED };

/// How a landing ends.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Landing {
    Stable,
    Shaky,
    Lost,
}

/// The body at touchdown, reduced to what decides whether it stays up.
#[derive(Debug, Clone, Copy)]
pub struct Touchdown {
    /// Lean of the trunk a moment from now (rad from upright).
    pub lean: f32,
    /// Distance from the feet to the point where a foot would have to stand to stop the body (m).
    pub reach: f32,
    /// Vertical speed (m/s, positive down).
    pub speed: f32,
    /// Speed along the way the body faces (m/s). A runner's next steps catch what a standing
    /// body has to catch on the spot.
    pub run: f32,
    /// 0 to 100.
    pub experience: f32,
}

impl Touchdown {
    /// 0 = perfectly over the feet.
    pub fn instability(&self) -> f32 {
        (self.lean / LEAN_SCALE).hypot(self.reach / REACH_SCALE)
    }
}

/// Decides how a landing ends from the physics at touchdown alone.
pub fn judge_landing(t: &Touchdown) -> Landing {
    let too_fast = TOO_FAST_TO_LAND;
    if t.speed > too_fast {
        return Landing::Lost;
    }
    let hard = ((t.speed - HARD_LANDING) / (too_fast - HARD_LANDING)).clamp(0.0, 1.0);
    let forgiving = 1.0 - 0.35 * hard;
    let e = (t.experience / 100.0).clamp(0.0, 1.0);
    let lost = LOST * (LOST_BY_EXPERIENCE[0] + (LOST_BY_EXPERIENCE[1] - LOST_BY_EXPERIENCE[0]) * e);
    let running = ((t.run - 2.0) / 1.5).clamp(0.0, 1.0);
    let stable = STABLE + (0.5 - STABLE) * running;
    match t.instability() {
        i if i < stable * forgiving => Landing::Stable,
        i if i < lost * forgiving => Landing::Shaky,
        _ => Landing::Lost,
    }
}

/// The leg motors trail their target by this long (s), so targets lead by it. The hip moves on
/// over a foot that stands, so its target moves back.
const MOTOR_LAG: f32 = 0.035;

/// While an obstacle pushes harder than this (N), the push of the floor can't be told from it.
const JOLT: f32 = 500.0;

/// From the heel, which `sole` gives, to the ball of the foot (m).
const BALL_OF_FOOT: f32 = 0.18;

/// Tripped at a run, the body runs on from this lean (rad) and hip height (m).
const AFTER_A_TRIP: (f32, f32) = (0.55, 0.55);

/// Force and torque about the center of mass that the ground gives through a point under the
/// soles. `r` goes from the center of mass to that point, `up_force` is what the legs push with,
/// `want_torque` what would right the body and `want_brake` the horizontal force that would stop it.
pub fn ground_reaction(r: V, up_force: f32, want_torque: V, want_brake: V, righting: f32, vel: V, top_speed: f32) -> (V, V) {
    let fy = up_force.max(0.0);
    let h = (-r.y).max(0.25);
    // The torque of a ground force is r x F, so its horizontal part sets the torque.
    let for_torque = vector![
        (want_torque.z - r.x * fy) / h,
        0.0,
        -(want_torque.x + r.z * fy) / h
    ];
    let side = for_torque * righting + want_brake * (1.0 - righting);
    let side = vector![side.x, 0.0, side.z].cap_magnitude(FRICTION * fy);
    // Legs can't push a body on that already moves fast.
    let speed = flat(vel).norm();
    let power = side.dot(&flat(vel));
    let tired = if power > LEG_POWER { LEG_POWER / power } else { 1.0 };
    let side = if speed > top_speed && power > 0.0 {
        // Faster than it came down, the body can't be caught by running after it even faster.
        side - flat(vel) * (power / speed.powi(2))
    } else {
        side * tired
    };
    let force = vector![side.x, fy, side.z];
    (force, r.cross(&force))
}

/// A leg that can't get under the body any more gives way. Pushing on would turn the body over far
/// faster than it topples by itself, and throw it head first at the floor.
fn gives_way(force: V, r: V, up: V, spin: V, inertia: f32) -> (V, V) {
    // Where the head is going: the way the body leans, and the way it turns.
    let goes_to = flat(up) + flat(spin.cross(&Vector::y())) * 0.15;
    let tips = goes_to.try_normalize(0.05).map_or(0.0, |way| r.cross(&force).dot(&Vector::y().cross(&way)));
    let force = if tips > inertia * TOPPLES { V::zeros() } else { force };
    (force, r.cross(&force))
}

/// One foot during the fight for balance.
#[derive(Debug, Clone, Copy, Default)]
enum Foot {
    /// Standing on this spot.
    Planted(V),
    /// On its way to a new spot: from, to, progress 0..1, duration (s).
    Swinging(V, V, f32, f32),
    #[default]
    Loose,
}

impl Foot {
    /// By how much of its duration a step is overdue.
    fn late(&self) -> f32 {
        if let Foot::Swinging(_, _, t, _) = self { (t - 0.9).max(0.0) } else { 0.0 }
    }
}

/// State of the fight for balance.
#[derive(Debug, Clone, Copy, Default)]
pub struct Recovery {
    feet: [Foot; 2],
    /// Balance steps taken so far.
    pub steps: u32,
    /// Of these, the leg that comes down second after a landing on one leg: no step to catch a fall.
    pub(crate) put_down: u32,
    /// Foot to move the weight to before the other one lifts.
    shift_to: Option<V>,
    /// Foot that is being brought next to the other one, which needs no balance step.
    gathering: Option<usize>,
    /// A foot has touched the floor.
    pub(crate) landed: bool,
    /// The first step was taken standing up straight, so it still belongs to the landing.
    tidy: bool,
    /// It stumbles backward.
    back: bool,
    /// The landing seemed lost, and then the body came up over its feet after all: no trick's landing any more.
    pub(crate) second_chance: bool,
    /// How long it has been on its feet, and how long it has been plain that this is a fight for balance and no
    /// landing any more (s).
    stood: f32,
    since: f32,
    /// The legs can't save the body any more, and give way.
    lost: bool,
    /// Speed over ground (m/s) up to which the legs may drive the body to catch it.
    top_speed: f32,
    /// Balance came back at speed, so the body carries on running.
    pub(crate) runs_on: bool,
    /// Saved because it stands up straight by now, though it is still moving: ordinary steps do the rest.
    pub(crate) walks_off: bool,
    /// Hip and knee targets of the last substep.
    leg_targets: Option<[[f32; 3]; 2]>,
    /// Smoothed speed of those targets (rad/s).
    leg_speeds: [[f32; 3]; 2],
    /// Foot that took the last step.
    stepped: usize,
    /// Seconds spent balanced, and seconds spent upright on whatever feet are down.
    settled: f32,
    upright: f32,
    /// How far out of balance the body is, smoothed, for the arms.
    trouble: f32,
    /// Velocity, angular momentum, force, torque, and substep dt of the last substep.
    last: Option<(V, V, V, V, f32)>,
    /// Smoothed force and torque of the solver's own floor contacts.
    contact: (V, V),
    /// Largest upward force of the ground so far (N), for reports and tests.
    pub peak_push: f32,
}

impl Recovery {
    /// The landing of a trick keeps its own shape, until it turns into a fight for balance: then
    /// eyes and neck do what they do for anyone who stumbles.
    pub(crate) fn landing_left(&self) -> f32 {
        1.0 - smooth(self.since / 0.15)
    }

    pub(crate) fn planted(&self, side: usize) -> Option<V> {
        if let Foot::Planted(p) = self.feet[side] { Some(p) } else { None }
    }
}

/// Where the body is and is heading, relative to its feet.
struct Motion {
    com: V,
    vel: V,
    /// Trunk axis and the whole body's rotation (rad/s).
    up: V,
    spin: V,
    /// Point on the floor where a foot would stop the body.
    catch: V,
    floor: f32,
}

fn smooth(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn flat(v: V) -> V {
    vector![v.x, 0.0, v.z]
}

impl ParkourWorld {
    /// How it steps.
    fn fight(&self) -> &'static Fight {
        if self.collisions.thrown {
            &THROWN
        } else if self.recovery.back {
            &BACKWARD
        } else if self.by_a_hit() && !self.collisions.catches_itself() {
            &HIT
        } else if self.steps_to_its_landing() || self.recovery.steps == 0 && !self.recovery.second_chance {
            &LEGS_TAKE_IT
        } else {
            &LANDED
        }
    }

    /// How the standing legs push.
    fn legs(&self) -> &'static Fight {
        if self.lands_a_trick() { &THROWN } else { self.fight() }
    }

    /// Until the first step that catches a fall.
    fn steps_to_its_landing(&self) -> bool {
        let trick = self.trick_flight || self.trick_landing > 0.0;
        self.recovery.steps <= self.recovery.tidy as u32 && !self.recovery.second_chance && (trick || self.recovery.tidy)
    }

    /// The legs still take the landing of a trick, before any step.
    fn lands_a_trick(&self) -> bool {
        self.recovery.steps == 0 && self.steps_to_its_landing()
    }

    /// An obstacle, not a landing, cost the balance.
    pub(crate) fn by_a_hit(&self) -> bool {
        self.collisions.stunned > 0.0 || self.collisions.thrown
    }

    fn balance_motion(&self) -> Motion {
        let (com, vel) = self.compute_com_state();
        let up = |p: BodyPart| {
            self.rigid_body_set[self.part_handle(p)].position().rotation * Vector::y()
        };
        let l = self.compute_angular_momentum_com();
        // Turning over, the body is a rod with its length across the axis.
        let across: f32 = BodyPart::ALL
            .iter()
            .map(|&p| {
                let rb = &self.rigid_body_set[self.part_handle(p)];
                let d = rb.center_of_mass().coords - com;
                rb.mass() * (d.y * d.y + 0.5 * (d.x * d.x + d.z * d.z) + 0.01)
            })
            .sum();
        let spin = flat(l) / across.max(1.0);
        let floor = self.floor_stood_on(self.sample_surface_y(com.x, com.y, com.z, 6.0));
        let h = (com.y - floor).clamp(0.4, 1.1);
        let catch = com
            + flat(vel) * (h / -self.gravity.y).sqrt()
            + spin.cross(&Vector::y()) * (h * self.legs().spin_lever);
        Motion {
            com,
            vel,
            up: (up(BodyPart::Pelvis) + up(BodyPart::Torso)).normalize(),
            spin,
            catch: vector![catch.x, floor, catch.z],
            floor,
        }
    }

    /// Where the feet have to come down so that the push of the landing takes the rotation out of the
    /// body and `BRAKE_ON_LANDING` of its speed over ground.
    fn landing_spot(&self, m: &Motion) -> V {
        let l = self.compute_angular_momentum_com();
        let mass = self.rig_mass();
        let h = (m.com.y - m.floor).clamp(0.4, 1.0);
        let up = mass * ((m.vel.y * m.vel.y - 2.0 * self.gravity.y * (m.com.y - m.floor - 0.95).max(0.0)).sqrt() + LEG_DRIVE);
        let brake = -flat(m.vel) * (mass * BRAKE_ON_LANDING);
        let share = ROTATION_TAKEN;
        m.com + vector![-(l.z * share + h * brake.x), 0.0, l.x * share - h * brake.z] / up
    }

    pub(crate) fn sole(&self, side: usize) -> V {
        let shin = [BodyPart::LeftShin, BodyPart::RightShin][side];
        self.distal_point(shin, vector![0.0, -0.24, 0.0])
    }

    /// The landing as physics has it right now.
    pub fn touchdown(&self) -> Touchdown {
        let m = self.balance_motion();
        let feet = [self.sole(0), self.sole(1)];
        // The lower foot carries most of a landing, and both share it when they arrive together.
        let share = (0.5 + (feet[1].y - feet[0].y) / 0.24).clamp(0.0, 1.0);
        let stand = feet[0] * share + feet[1] * (1.0 - share);
        // Speed that the legs can run out of needs no catching.
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let v = flat(m.vel);
        let ahead = v.dot(&fwd);
        let side = v - fwd * ahead;
        let over = |x: f32, free: f32| x.signum() * (x.abs() - free).max(0.0);
        let ahead = over(ahead, if ahead > 0.0 { RUN_OUT_FORWARD } else { RUN_OUT_OTHER });
        let excess = fwd * ahead + side * ((side.norm() - RUN_OUT_OTHER).max(0.0) / side.norm().max(1e-3));
        let offset = flat(m.com - stand);
        // Feet planted ahead of a moving body brake it. They are where they should be.
        let braking = v.norm() > 1.0 && offset.dot(&v) < 0.0;
        let offset = if braking {
            let dir = v.normalize();
            let back = -offset.dot(&dir);
            offset + dir * back.min(0.10 * v.norm())
        } else {
            offset
        };
        let h = (m.com.y - m.floor).clamp(0.4, 1.1);
        let turned = Rotation::new(m.spin * LOOK_AHEAD) * m.up;
        // The feet of a runner pass from ahead of the body to behind it with every step.
        let run = v.dot(&fwd).max(0.0);
        let striding = ((run - 2.0) / 1.5).clamp(0.0, 1.0);
        Touchdown {
            lean: self.leans_from_its_landing(turned),
            reach: (offset * (1.0 - 0.7 * striding) + excess * (h / -self.gravity.y).sqrt()).norm() + self.corkscrew_misses_the_floor() + self.butterfly_misses_the_floor(),
            speed: (-m.vel.y).max(0.0),
            run,
            experience: self.experience,
        }
    }

    /// Trained flippers watch the floor come and stay tucked until the rotation will just bring them
    /// round. Letting go of the tuck early, instinct holds it that little longer.
    pub(crate) fn finish_rotation(&mut self, input: LimbInput) -> LimbInput {
        let airborne = self.fall.phase == FallPhase::None && self.fall.air_time > 0.0;
        if !airborne {
            self.fall.held_tuck = None;
            return input;
        }
        if input.arm_tuck {
            self.fall.held_tuck = Some(input);
            return input;
        }
        // (A flip off the feet or off a wall is the player's to finish.)
        let Some(tucked) = self.fall.held_tuck.filter(|_| !self.flip_is_the_players()) else { return input };
        let (com, vel) = self.compute_com_state();
        let g = -self.gravity.y;
        let floor = self.sample_surface_y(com.x, com.y, com.z, 12.0);
        let drop = (com.y - floor - LANDING_HEIGHT).max(0.0);
        let time = (vel.y + (vel.y * vel.y + 2.0 * g * drop).sqrt()) / g;
        let turn = flat(self.compute_angular_momentum_com()).norm() / OPEN_INERTIA;
        let left = if self.fall.tilt_rate > 0.0 {
            2.0 * std::f32::consts::PI - self.fall.tilt
        } else {
            self.fall.tilt
        };
        let short = left - turn * time;
        if turn * OPEN_INERTIA > 12.0 && short > SHORT_OF_UPRIGHT && short < 1.5 {
            return LimbInput {
                arm_tuck: true,
                torso_pitch: tucked.torso_pitch,
                torso_roll: tucked.torso_roll,
                head_turn: tucked.head_turn,
                ..input
            };
        }
        self.fall.held_tuck = None;
        input
    }

    /// In the air in a flip that nothing folds, opens or finishes but the player's keys.
    pub(crate) fn flip_is_the_players(&self) -> bool {
        self.push.flip_by_keys()
            || self.push.side_flip_by_keys()
            || self.push.corkscrew_by_keys()
            || self.push.butterfly_by_keys()
            || self.wall_kick.flips_by_keys()
    }

    /// Seconds until the lower foot touches the floor, falling as now.
    pub fn time_to_touchdown(&self) -> f32 {
        let (_, vel) = self.compute_com_state();
        let gap = (0..2)
            .map(|i| {
                let p = self.sole(i);
                p.y - self.sample_surface_y(p.x, p.y + 0.35, p.z, 6.0)
            })
            .fold(f32::MAX, f32::min);
        if vel.y > -0.5 { f32::MAX } else { gap.max(0.0) / -vel.y }
    }

    /// Hip pitch and knee of each leg that let a drop come down on the right spot, one foot a
    /// little ahead of the other when the body moves on.
    pub(crate) fn feet_reach(&self) -> [[f32; 2]; 2] {
        let m = self.balance_motion();
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let spot = (flat(self.landing_spot(&m) - m.com)).cap_magnitude(FEET_OFF_CENTER);
        [0, 1].map(|i| {
            let hip = self.hip(i);
            let along = (m.com + spot - hip).dot(&fwd);
            let (hip, knee) = self.leg_to(i, hip + fwd * along - Vector::y() * LEG_LENGTH_DOWN);
            [hip[0], knee]
        })
    }

    /// The body has landed and moves on beyond its feet, faster than they can stop it on the spot.
    pub(crate) fn needs_a_step(&self, input: &LimbInput) -> bool {
        let m = self.balance_motion();
        let soles: Vec<V> = (0..2).filter_map(|i| self.near_floor(i, 0.09)).collect();
        if soles.is_empty() || m.vel.y < -0.6 || !self.fall.is_landing() {
            return false;
        }
        let stop = m.catch - flat(self.recovery_velocity(input)) * 0.3;
        self.under(&soles, stop).1 > STEP_NOW
    }

    /// The stick points on along the way the body faces.
    pub(crate) fn wants_to_run(&self, input: &LimbInput) -> bool {
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        vector![input.move_dir[0], 0.0, -input.move_dir[1]].dot(&fwd) > 0.2
    }

    /// The trunk leans and goes on leaning farther.
    pub(crate) fn is_tipping_over(&self) -> bool {
        let m = self.balance_motion();
        m.up.y < TIPPING[0].cos() && m.spin.cross(&m.up).y < -TIPPING[1]
    }

    pub(crate) fn begin_recovery(&mut self) {
        if self.cartwheel.full_flight {
            let pelvis_rot = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)]
                .position()
                .rotation;
            let lf = pelvis_rot * (-Vector::z());
            let lf_xz = vector![lf.x, 0.0, lf.z];
            if (pelvis_rot * Vector::y()).y > 0.50 && lf_xz.norm_squared() > 0.04 {
                self.facing_yaw = (-lf_xz.x).atan2(-lf_xz.z);
            }
        }
        let mut r = Recovery::default();
        for i in 0..2 {
            r.feet[i] = self.planted_now(i).map_or(Foot::Loose, Foot::Planted);
        }
        self.recovery = r;
    }

    /// The spot a foot stands on, if it is on the floor.
    fn planted_now(&self, side: usize) -> Option<V> {
        self.near_floor(side, crate::push_off::FOOT_CONTACT_HEIGHT)
    }

    /// The spot below a sole that is within `gap` of the floor.
    pub(crate) fn near_floor(&self, side: usize, gap: f32) -> Option<V> {
        let p = self.sole(side);
        let mut floor = self.sample_surface_y(p.x, p.y + 0.35, p.z, 6.0);
        // On the edge of what it tripped over, the ball of the foot carries as well as the heel.
        if self.collisions.catches_itself() {
            let shin = self.rigid_body_set[self.part_handle([BodyPart::LeftShin, BodyPart::RightShin][side])].position().rotation;
            let ball = p + flat(shin * -Vector::z()).try_normalize(1e-3).unwrap_or_default() * BALL_OF_FOOT;
            let under = self.sample_surface_y(ball.x, p.y + 0.10, ball.z, 6.0);
            if p.y - under < gap {
                floor = floor.max(under);
            }
        }
        (p.y - floor < gap).then_some(vector![p.x, floor, p.z])
    }

    /// Hip joint of one leg in the world.
    pub(crate) fn hip(&self, side: usize) -> V {
        let x = if side == 0 { -0.11 } else { 0.11 };
        (self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position()
            * point![x, -0.09, 0.0])
        .coords
    }

    fn hip_velocity(&self, side: usize) -> V {
        let rb = &self.rigid_body_set[self.part_handle(BodyPart::Pelvis)];
        *rb.linvel() + rb.angvel().cross(&(self.hip(side) - rb.translation()))
    }

    /// Hip and knee angles that put the sole at `target`.
    pub(crate) fn leg_to(&self, side: usize, target: V) -> ([f32; 3], f32) {
        const THIGH: f32 = 0.40;
        const SHIN: f32 = 0.45;
        let rot = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation;
        let d = rot.inverse() * (target - self.hip(side));
        let len = d.norm().clamp(0.28, THIGH + SHIN - 0.004);
        let inner = ((THIGH * THIGH + SHIN * SHIN - len * len) / (2.0 * THIGH * SHIN)).clamp(-1.0, 1.0);
        let bend = std::f32::consts::PI - inner.acos();
        let back = (SHIN * bend.sin()).atan2(THIGH + SHIN * bend.cos());
        let u = d.normalize();
        let lim = &self.joint_limits;
        let (lx, lz) =
            if side == 0 { (lim.l_hip_x, lim.l_hip_z) } else { (lim.r_hip_x, lim.r_hip_z) };
        let pitch = (-u.z).clamp(-1.0, 1.0).asin() + back;
        let out = u.x.atan2(-u.y);
        ([pitch.clamp(lx[0], lx[1]), 0.0, out.clamp(lz[0], lz[1])], (-bend).max(lim.knee_x[0]))
    }

    /// Point under the planted soles closest to `want`, and how far `want` is outside them.
    fn under_soles(&self, want: V, without: Option<usize>) -> Option<(V, f32)> {
        let spots: Vec<V> = (0..2)
            .filter(|&i| Some(i) != without)
            .filter_map(|i| self.recovery.planted(i))
            .collect();
        (!spots.is_empty()).then(|| self.under(&spots, want))
    }

    fn under(&self, spots: &[V], want: V) -> (V, f32) {
        let (a, b) = (spots[0], spots[spots.len() - 1]);
        let ab = b - a;
        let s = if ab.norm() > 0.02 {
            (flat(want - a).dot(&flat(ab)) / flat(ab).norm_squared()).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let line = a + ab * s;
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let right = vector![-fwd.z, 0.0, fwd.x];
        let off = flat(want - line);
        let p = line
            + fwd * off.dot(&fwd).clamp(-HEEL, TOES)
            + right * off.dot(&right).clamp(-HALF_WIDTH, HALF_WIDTH);
        (p, flat(want - p).norm())
    }

    /// Force and torque that the solver's own floor contacts gave the whole body in the last
    /// substep: everything that changed its momentum, less gravity and the push applied here. The
    /// legs then only add what is missing, so the ground never pushes twice.
    fn measure_contact(&mut self, m: &Motion, mass: f32, dt: f32) -> (V, V) {
        let spin = self.compute_angular_momentum_com();
        // What the body ran into holds it back, but gives the soles nothing to push off from: legs
        // that push against it as well only throw the body over it.
        let held = if self.collisions.catches_itself() { self.held_by_obstacles(m.com, dt) } else { Default::default() };
        let r = &mut self.recovery;
        // (The jolt of a blow says nothing about the floor.)
        let jolted = held.0.norm() > JOLT;
        if let Some((vel, l, push, twist, prev_dt)) = r.last.filter(|_| !jolted) {
            let step_dt = prev_dt.max(1e-4);
            let force = (m.vel - vel) * (mass / step_dt) - self.gravity * mass - push - held.0;
            let torque = (spin - l) / step_dt - twist - held.1;
            r.contact.0 += (force.cap_magnitude(2.0 * LEGS_FORCE) - r.contact.0) * 0.4;
            r.contact.1 += (torque.cap_magnitude(LEGS_FORCE) - r.contact.1) * 0.4;
        }
        r.last = Some((m.vel, spin, Vector::zeros(), Vector::zeros(), dt));
        r.contact
    }

    /// One substep of the fight for balance. Returns how it stands: still going, or over.
    pub(crate) fn update_recovery(&mut self, dt: f32, input: &LimbInput) -> Option<bool> {
        let m = self.balance_motion();
        let pelvis_y = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].translation().y;
        let lean = self.leans_from_its_landing(m.up);
        let time = self.fall.time;
        self.recovery.back = self.recovery.steps > 0 && !self.steps_to_its_landing() && self.stumbles_back(&m);
        // Until the feet are down there is nothing to win or lose. The landing counts as it is.
        if !self.recovery.landed {
            if !(0..2).any(|i| self.planted_now(i).is_some()) {
                return (time > 0.8).then_some(false);
            }
            self.recovery.landed = true;
            // Arresting a flip's angular momentum L through the soles at lever h transfers
            // horizontal velocity (Y x L) / (m * h); give trick landings headroom to finish arrest.
            let flip_runout = if (self.trick_flight || self.trick_landing > 0.05)
                && !self.collisions.thrown
                && !self.collisions.tripped()
            {
                let l = self.compute_angular_momentum_com();
                let h = (m.com.y - m.floor).clamp(0.5, 1.1);
                let dv = vector![l.z, 0.0, -l.x] / (self.rig_mass() * h) * 0.5;
                (flat(m.vel) + dv).norm()
            } else {
                0.0
            };
            // More would make a good landing of a corkscrew take a step.
            let catch_up = if self.lands_a_trick() { CATCH_UP_AFTER_A_TRICK } else { self.fight().catch_up_speed };
            self.recovery.top_speed = flat(m.vel).norm().max(flip_runout).max(catch_up);
            if !self.collisions.thrown && judge_landing(&self.touchdown()) == Landing::Lost {
                return Some(false);
            }
        }
        let lost = if self.collisions.thrown {
            lean > STUMBLES_WITHIN || pelvis_y - m.floor < self.lost_below(GIVE_UP_HEIGHT)
        } else {
            lean > GIVE_UP_LEAN || pelvis_y - m.floor < self.lost_below(GIVE_UP_HEIGHT) || self.staggers_on(m.vel)
        };
        if lost {
            return Some(false);
        }

        // Long enough. Whoever stands up straight by now takes ordinary steps from here on.
        let upright = lean < UPRIGHT_ENOUGH && pelvis_y - m.floor > 0.75 && m.spin.norm() < 2.5;
        if time > GIVE_UP_TIME && !self.collisions.thrown {
            self.recovery.walks_off = upright;
            return Some(upright && !self.by_a_hit());
        }

        // Feet on the way down take hold of the floor, and a foot whose leg is too short lets go.
        for i in 0..2 {
            self.recovery.feet[i] = match self.recovery.feet[i] {
                Foot::Planted(p) if (p - self.hip(i)).norm() > LEG_LET_GO => Foot::Loose,
                // Only a sole that really is on the floor carries anything.
                // It holds its spot, unless it has really slipped.
                // During hard downward impact absorption, tolerate a brief elastic shin rebound
                // so a supporting leg isn't dropped to half-force mid-squat.
                Foot::Planted(p) => {
                    let bounce_gap = if self.fall.impact_speed > HARD_LANDING
                        && m.vel.y < -1.5
                        && self.recovery.steps == 0
                    {
                        0.14
                    } else {
                        0.09
                    };
                    match self.near_floor(i, bounce_gap) {
                        None => Foot::Loose,
                        Some(now) if flat(now - p).norm() > 0.10 => Foot::Planted(now),
                        _ => Foot::Planted(p),
                    }
                },
                Foot::Swinging(a, b, t, d) => {
                    let t = t + dt / d;
                    // With nothing else under the body, a foot that is down stays down, wherever it is.
                    let alone = (!self.by_a_hit() || self.collisions.catches_itself()) && !matches!(self.recovery.feet[1 - i], Foot::Planted(_));
                    match self.planted_now(i) {
                        Some(p) if t > 1.0 || (t > 0.5 && flat(p - b).norm() < self.fight().arrived) => Foot::Planted(p),
                        Some(p) if alone && t > self.fight().only_foot_holds => Foot::Planted(p),
                        _ if t > 1.6 => Foot::Loose,
                        _ => Foot::Swinging(a, b, t, d),
                    }
                }
                Foot::Loose => self.planted_now(i).map_or(Foot::Loose, Foot::Planted),
            };
        }

        let want_vel = self.recovery_velocity(input);
        let stop = m.catch - flat(want_vel) * 0.3;
        // The spot to stop at moves while the foot is on its way, and the foot follows it.
        for i in 0..2 {
            if let (Foot::Swinging(a, _, t, d), None) = (self.recovery.feet[i], self.recovery.gathering) {
                if t < 0.85 || self.butterfly_on_one_foot() {
                    let (to, ..) = self.plan_step(&m, stop, i, Some((1.0 - t).max(0.0) * d));
                    let to = self.butterfly_within_reach(i, to);
                    self.recovery.feet[i] = Foot::Swinging(a, to, t, d);
                }
            }
        }
        // Out of a butterfly twist the second foot comes down while the body turns on over the first.
        if let Some((side, time)) = self.butterfly_second_foot() {
            let (to, ..) = self.plan_step(&m, stop, side, Some(time));
            let to = self.butterfly_within_reach(side, to);
            self.recovery.steps = 1;
            self.butterfly_puts_down(side);
            self.recovery.tidy = true;
            self.recovery.stepped = side;
            self.start_swing(side, to, time);
        }
        let out = self.under_soles(stop, None).map_or(0.5, |u| u.1);
        let out_of_balance = self.fight().out_of_balance + self.butterfly_waits();
        let r = &mut self.recovery;
        let k = (dt / 0.10).min(1.0);
        r.trouble += ((out * 4.0 + lean * 1.2 + m.spin.norm() * 0.2).min(1.0) - r.trouble) * k;
        let swinging = r.feet.iter().any(|f| matches!(f, Foot::Swinging(..)));
        let planted = r.feet.iter().filter(|f| matches!(f, Foot::Planted(_))).count();

        // Both legs take the impact before one lifts for a step.
        let absorbing = m.vel.y < ABSORBED && r.steps == 0 && self.collisions.stunned <= 0.0;
        if !swinging && planted > 0 && out > out_of_balance && !absorbing {
            if r.steps >= MAX_STEPS {
                self.recovery.walks_off = upright;
                return Some(upright && !self.by_a_hit());
            }
            self.balance_step(&m, stop);
        }
        // Balanced on feet spread wide: move over one foot and bring the other next to it.
        self.recovery.shift_to = None;
        let feet = (self.recovery.planted(0), self.recovery.planted(1));
        let mut spread = false;
        if let (Some(l), Some(r)) = feet {
            let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
            let right = vector![-fwd.z, 0.0, fwd.x];
            let (along, across) = ((r - l).dot(&fwd), (r - l).dot(&right));
            spread = along.abs() > 0.24 || !(0.12..0.46).contains(&across);
            if spread && lean < 0.3 && m.vel.norm() < 0.9 {
                let side = (flat(r - stop).norm() < flat(l - stop).norm()) as usize;
                let on = [l, r][side];
                self.recovery.shift_to = Some(on);
                if flat(stop - on).norm() < 0.09 {
                    let beside = if side == 0 { 0.24 } else { -0.24 };
                    self.start_swing(1 - side, on + right * beside, 0.24);
                    self.recovery.gathering = Some(1 - side);
                }
            }
        }

        // Upright again but still moving fast, the body simply runs on.
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let ahead = m.vel.dot(&fwd);
        // Whoever has tripped at a run and taken the rotation out with the next step runs it off.
        let (most_lean, least_height) = if self.collisions.catches_itself() { AFTER_A_TRIP } else { (RUN_ON[1], 0.68) };
        if planted > 0
            && !self.butterfly_on_one_foot()
            && ahead > RUN_ON[0]
            && self.way_is_clear(&m)
            && ahead > 0.6 * flat(m.vel).norm()
            && lean < most_lean
            && m.spin.norm() < RUN_ON[2]
            && pelvis_y - m.floor > least_height
        {
            self.recovery.runs_on = true;
            return Some(true);
        }

        let still = lean < 0.17
            && planted > 0
            && m.vel.y.abs() < 0.5
            && pelvis_y - m.floor > 0.80;
        // Feet side by side, or standing long enough that the last short steps are ordinary ones.
        let calm = still && out < 0.02 && planted == 2 && !spread && m.spin.norm() < 1.2 && (flat(m.vel) - want_vel).norm() < 0.7;
        let standing = still && !self.butterfly_on_one_foot() && out < out_of_balance && m.spin.norm() < 0.8 && (flat(m.vel) - want_vel).norm() < 0.9;
        let after_hit = self.stands_after_all(time, still, m.spin.norm(), flat(m.vel).norm());
        let standing = standing || after_hit;
        self.recovery.upright = if standing { self.recovery.upright + dt } else { 0.0 };
        self.recovery.settled = if calm { self.recovery.settled + dt } else { 0.0 };
        (self.recovery.settled > 0.06 || self.recovery.upright > if after_hit { 0.10 } else { 0.20 }).then_some(true)
    }

    /// Whatever a leg has caught on no longer stands in the way of the next strides.
    fn way_is_clear(&self, m: &Motion) -> bool {
        let Some(way) = flat(m.vel).try_normalize(0.3).filter(|_| self.collisions.catches_itself()) else { return true };
        // From the foot that trails to just ahead of the body.
        let from = [0, 1].map(|i| (self.sole(i) - m.com).dot(&way)).into_iter().fold(0.0, f32::min);
        (0..=8).all(|i| {
            let p = m.com + way * (from + (0.35 - from) * i as f32 / 8.0);
            self.sample_surface_y(p.x, m.com.y, p.z, 6.0) < m.floor + 0.10
        })
    }

    /// The player can lean on the way the body stumbles, nothing more. Thrown back by a wall, it
    /// goes the way it was thrown.
    fn recovery_velocity(&self, input: &LimbInput) -> V {
        if let Some(vel) = self.collisions.thrown_at() {
            return vel * self.throw().map_or(1.0, |t| t.goes_with_it);
        }
        vector![input.move_dir[0], 0.0, -input.move_dir[1]].cap_magnitude(1.0) * 1.2
    }

    fn start_swing(&mut self, side: usize, to: V, time: f32) {
        let from = self.sole(side);
        self.recovery.feet[side] = Foot::Swinging(from, to, 0.0, time);
    }

    /// Throws one foot to where it can stop the body.
    fn balance_step(&mut self, m: &Motion, stop: V) {
        let choices = match (self.recovery.planted(0), self.recovery.planted(1)) {
            // Only a foot in the air can step when the other one stands alone.
            (Some(_), None) => vec![1],
            (None, Some(_)) => vec![0],
            _ => vec![0, 1],
        };
        let best = choices
            .into_iter()
            .map(|side| (side, self.plan_step(m, stop, side, None)))
            .min_by(|a, b| a.1 .2.total_cmp(&b.1 .2));
        if let Some((side, (to, time, _))) = best {
            self.recovery.steps += 1;
            self.butterfly_puts_down(side);
            if self.recovery.steps == 1 {
                let settles = self.trick_landing > 0.0 || flat(m.vel).norm() < SETTLES;
                let deep = self.trick_landing > 0.0 && self.hip(side).y + 0.09 - m.floor < DEEP;
                self.recovery.tidy =
                    settles && self.leans_from_its_landing(m.up) < STRAIGHT || deep || self.recovery.put_down > 0;
            }
            self.recovery.stepped = side;
            self.recovery.gathering = None;
                self.start_swing(side, to, time);
        }
    }

    /// Where a step with this foot would land, how long it takes, and how badly it would stop the
    /// body there.
    fn plan_step(&self, m: &Motion, stop: V, side: usize, left: Option<f32>) -> (V, f32, f32) {
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let right = vector![-fwd.z, 0.0, fwd.x];
        let hips = self.hip(side);
        let sole = self.sole(side);
        // Until the foot lands the body falls on, away from the sole that holds it now.
        let hold = self.under_soles(stop, Some(side)).map_or(stop, |u| u.0);
        let h = (m.com.y - m.floor).clamp(0.5, 1.1);
        let pace = (-self.gravity.y / h).sqrt();
        let out = if side == 0 { -1.0 } else { 1.0 };
        let fight = self.fight();
        let mut time = left.unwrap_or(fight.step_time[0]);
        let (mut to, mut there) = (sole, stop);
        // A longer step takes longer, and the longer it takes the farther it has to go.
        for _ in 0..3 {
            there = hold + flat(stop - hold) * ((time + fight.step_delay) * pace).exp();
            let ahead = flat(there - hold);
            let past = if ahead.norm() > 1e-3 { ahead.normalize() } else { fwd };
            to = there + past * self.step_margin(fight.step_margin);
            // Keep the feet from crossing.
            let apart = (to - self.sole(1 - side)).dot(&right) * out;
            to += right * (out * (fight.feet_apart - apart).max(0.0));
            // No farther than the leg is long.
            let later = hips + flat(m.vel) * time;
            let reach = (0.84_f32.powi(2) - (hips.y - m.floor).min(fight.sinks_for_it).powi(2)).max(0.0).sqrt();
            to = later + flat(to - later).cap_magnitude(reach.clamp(0.22, fight.step_reach));
            time = left.unwrap_or((fight.step_time[0] + flat(to - sole).norm() * fight.step_time[1]).min(fight.step_time[2]));
        }
        to.y = self.sample_surface_y(to.x, m.com.y, to.z, 6.0);
        // The foot that has just landed carries the weight, so the other one goes if it can.
        let again = self.recovery.steps > 0 && self.recovery.stepped == side;
        let miss = flat(to - there).norm() + if again { fight.same_foot } else { 0.0 };
        (to, time, miss)
    }

    /// Nobody runs sideways: stumbling to a side, the hips turn until the next steps go ahead or back.
    /// Gives how fast (rad/s).
    fn turns_to_step(&mut self, m: &Motion) -> f32 {
        let [faster_than, turns, _] = TURNS;
        let v = flat(m.vel);
        if self.recovery.steps == 0 || self.steps_to_its_landing() || self.collisions.thrown || v.norm() < faster_than || m.up.y < 0.7 {
            return 0.0;
        }
        let hips = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation * -Vector::z();
        let Some(ahead) = flat(hips).try_normalize(0.2) else { return 0.0 };
        let way = v.normalize() * if ahead.dot(&v) < -0.35 * v.norm() { -1.0 } else { 1.0 };
        let left = ahead.cross(&way).y.atan2(ahead.dot(&way));
        if left.abs() < 0.6 {
            return 0.0;
        }
        // (The hips of a body that has just landed a twist may only lag behind the way it faces.)
        let faces = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        if faces.dot(&v).abs() < 0.82 * v.norm() {
            self.facing_yaw = (-ahead.x).atan2(-ahead.z);
        }
        (left * 8.0).clamp(-turns, turns)
    }

    /// Goes back, and not because something threw it there.
    fn stumbles_back(&self, m: &Motion) -> bool {
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        m.vel.dot(&fwd) < -0.5 && !self.collisions.thrown
    }

    /// Legs, arms and trunk while fighting for balance.
    pub(crate) fn apply_recovery(&mut self, dt: f32, input: &LimbInput) {
        let m = self.balance_motion();
        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);
        let hips = *self.rigid_body_set[pelvis_h].translation();
        let mass = self.rig_mass();
        let g = -self.gravity.y;
        let time = self.fall.time;

        // Knocked back, the body stays low and leans against the way it is thrown.
        let (toward, low) = self.leans_into_knock(m.vel);
        // Out of a flip or a twist it comes down folded over the feet, sinks, and only then stands up.
        let (toward, low) = self
            .flip_landing()
            .or_else(|| self.side_flip_landing())
            .or_else(|| self.cart_full_landing())
            .or_else(|| self.corkscrew_landing())
            .or_else(|| self.butterfly_landing())
            .unwrap_or((toward, low));

        // Push of the ground through the planted soles.
        let planted =
            self.recovery.feet.iter().filter(|f| matches!(f, Foot::Planted(_))).count();
        let contact = self.measure_contact(&m, mass, dt);
        if planted > 0 {
            let height = hips.y - m.floor;
            // The legs give under the impact, then straighten.
            // No higher than a standing leg reaches, and lower while a foot is off for a step.
            // A leg that trails stands on its toes, one that comes down ahead on its heel.
            let way = flat(m.vel).try_normalize(0.3).unwrap_or_default();
            let Fight { leg_reach, crouch, .. } = *self.legs();
            let hips_reach = (0..2)
                .filter_map(|i| {
                    let gone = match self.recovery.feet[i] {
                        Foot::Planted(p) => flat(p - self.hip(i)),
                        Foot::Swinging(_, to, t, d) => flat(to - self.hip(i) - m.vel * ((1.0 - t).max(0.0) * d)),
                        Foot::Loose => return None,
                    };
                    let long = leg_reach[(gone.dot(&way) <= 0.0 && self.recovery.steps > 0) as usize];
                    let long = self.butterfly_keeps_low().map_or(long, |[reach, _]| long.min(reach));
                    Some((long.powi(2) - gone.norm_squared()).max(0.09).sqrt())
                })
                .fold(9.0, f32::min);
            let stepping = planted < 2;
            // Knocked back, it stays lower.
            let target = (STAND_HEIGHT - low + self.move_hip_height())
                .clamp(0.45, 1.05)
                .min(0.09 + hips_reach - if stepping { crouch } else { 0.0 });
            let squat_share = 0.55 + 0.45 * ((height - 0.42) / 0.25).clamp(0.0, 1.0);
            // Eccentric braking during a hard upright drop (e.g. tricking off an elevated container):
            // legs keep their full absorbing capacity into the deep squat instead of throttling to 55%
            // mid-impact while still descending rapidly.
            let eccentric_brake = if self.fall.impact_speed > HARD_LANDING
                && m.vel.y < -1.2
                && m.up.y > 0.78
                && self.recovery.steps == 0
                && !self.collisions.thrown
            {
                ((-m.vel.y - 1.2) / 1.5).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let strength = if planted == 2 { LEGS_FORCE } else { LEG_FORCE }
                * (squat_share + (1.0 - squat_share) * eccentric_brake);
            // Right after a trip the legs have little to push with.
            let strength = strength * self.collisions.tense();
            // (A leg that springs up under a step would lift both feet off the floor.)
            let Fight { rise, rise_damping, .. } = if self.recovery.steps > 0 { *self.fight() } else { THROWN };
            let rise = self.butterfly_keeps_low().map_or(rise, |[_, gently]| rise.min(gently));
            let rise = (target - height).clamp(-0.1, rise);
            let push = (mass * (g + STAND_UP[0] * rise - rise_damping * m.vel.y)).clamp(0.0, strength);
            // Pressing beyond the point to stop at brings the body back.
            let want_vel = self.recovery_velocity(input);
            let stop = m.catch - flat(want_vel) * 0.3;
            let middle = self.recovery.shift_to.unwrap_or_else(|| {
                let c = (0..2).filter_map(|i| self.recovery.planted(i));
                c.sum::<V>() / planted as f32
            });
            let want = stop + flat(stop - middle) * self.legs().press;
            if let Some((cop, _)) = self.under_soles(want, None) {
                // Pushing hard off a foot far behind would only throw the body further away.
                let away = flat(m.com - cop).norm();
                let throw = if m.vel.y < -1.0 { THROW_FALLING } else { self.legs().throw_force };
                let push = push.min((throw * (m.com.y - cop.y).max(0.3) / away.max(1e-3)).max(self.legs().least_push * mass * g));
                let inertia = 9.0;
                let upright = m.up.cross(&toward);
                let righting = inertia * RIGHTING[0];
                let torque = upright * righting - m.spin * (inertia * RIGHTING[1]);
                let brake = (want_vel - flat(m.vel)) * (mass * BRAKE);
                // Upright again, the legs brake the drift.
                let tipping = (m.up.y.clamp(-1.0, 1.0).acos() / UPRIGHT_LEAN).max(m.spin.norm() / UPRIGHT_SPIN);
                let righting = RIGHTING_SHARE - BRAKE_UPRIGHT * smooth(1.0 - tipping);
                // While arresting a trick landing on both feet or during a recovery step, allow
                // bounded speed headroom for the remaining (Y x L)/(m * h) angular-momentum arrest;
                // once L vanishes or reverses, (vel + dv).norm() drops back smoothly below vel.
                let arrest_top = if (planted == 2 || self.recovery.steps > 0)
                    && (self.trick_flight || self.trick_landing > 0.05)
                    && !self.collisions.thrown
                    && !self.collisions.tripped()
                {
                    let l = self.compute_angular_momentum_com();
                    let h = (m.com.y - m.floor).clamp(0.5, 1.1);
                    let dv = vector![l.z, 0.0, -l.x] / (mass * h);
                    self.recovery
                        .top_speed
                        .max((flat(m.vel) + dv).norm().min(self.recovery.top_speed + 0.90))
                } else {
                    self.recovery.top_speed
                };
                // Once the drop is absorbed (vy > -0.15), pushing hard upward off a trailing foot
                // while speed > arrest_top strips forward shear only vaults the body airborne with
                // uncompensated forward-pitching torque (-behind * fy).
                let r_cop = cop - m.com;
                let push = if !self.by_a_hit()
                    && !self.collisions.tripped()
                    && m.vel.y > -0.15
                {
                    let v_flat = flat(m.vel);
                    let speed = v_flat.norm();
                    if speed > arrest_top && speed > 1e-3 {
                        let vel_hat = v_flat / speed;
                        let behind = -r_cop.dot(&vel_hat);
                        if behind > 0.04 {
                            let pitch_axis = vel_hat.cross(&Vector::y());
                            let want_fwd = (-torque.dot(&pitch_axis)).max(0.0);
                            let up_blend = smooth((m.vel.y + 0.15) / 0.30);
                            let min_push = mass * g * (1.0 - up_blend);
                            let safe_push = ((want_fwd + 120.0 * (1.0 - up_blend)) / behind).max(min_push);
                            push.min(safe_push)
                        } else {
                            push
                        }
                    } else {
                        push
                    }
                } else {
                    push
                };
                // Whoever has tripped runs on as fast as before, but no faster.
                let arrest_top = if self.collisions.catches_itself() {
                    arrest_top.max(self.collisions.speed_before())
                } else {
                    arrest_top
                };
                let (force, torque) = ground_reaction(r_cop, push, torque, brake, righting, m.vel, arrest_top);
                // (A trick's landing takes all the legs have, see `Fight::catch_up_speed`.)
                let lost = flat(m.catch - m.com).norm() > BEYOND_SAVING && !self.lands_a_trick() && !self.collisions.thrown;
                self.recovery.lost = lost && !self.by_a_hit() && !self.collisions.tripped();
                let (force, torque) = if lost { gives_way(force, r_cop, m.up, m.spin, inertia) } else { (force, torque) };
                let slower = self.no_faster_than_knocked(force, m.vel);
                let torque = torque + (cop - m.com).cross(&(slower - force));
                let force = slower;
                self.recovery.peak_push = self.recovery.peak_push.max(force.y);
                let mut missing = force - contact.0;
                missing.y = missing.y.max(0.0);
                let twist = flat(torque - contact.1);
                self.push_through_hips(missing, twist, m.com);
                if let Some(last) = &mut self.recovery.last {
                    (last.2, last.3) = (missing, twist);
                }
                self.ground_assist_force = [force.x, force.y, force.z];
            }
        }
        // Shoes don't slide under a leg that swings the other one: the floor holds a planted sole.
        for i in 0..2 {
            let Some(spot) = self.recovery.planted(i) else { continue };
            let sole = self.sole(i);
            let shin = self.part_handle([BodyPart::LeftShin, BodyPart::RightShin][i]);
            let rb = &mut self.rigid_body_set[shin];
            let vel = rb.velocity_at_point(&Point::from(sole));
            let hold = flat(spot - sole) * HOLD[0] - flat(vel) * HOLD[1];
            let grip = FRICTION * self.ground_assist_force[1] / planted as f32;
            rb.add_force_at_point(hold.cap_magnitude(grip), Point::from(sole), true);
        }
        // Soles grip a little against turning on the spot.
        if planted > 0 {
            // Two feet apart hold much more than one.
            let [one, both] = self.butterfly_pivots().unwrap_or([0.05, 0.12]);
            let grip = FRICTION * self.ground_assist_force[1] * if planted == 2 { both } else { one };
            let turn = self.cart_full_turns_back();
            let faces = self.turns_to_step(&m);
            let grip = if faces != 0.0 { grip.max(TURNS[2]) } else { grip };
            for h in [pelvis_h, torso_h] {
                let rb = &mut self.rigid_body_set[h];
                let w = rb.angvel().y;
                rb.add_torque(vector![0.0, (turn - (w - faces) * 12.0).clamp(-0.5 * grip, 0.5 * grip), 0.0], true);
            }
        }

        // Keep facing_yaw synced to the pelvis's actual heading through the final airborne twist
        // of a Cart-Full until the feet plant, so left/right foot placement never crosses the hips.
        if self.cartwheel.full_flight {
            let p_rot = self.rigid_body_set[pelvis_h].position().rotation;
            let lf = p_rot * (-Vector::z());
            let lf_xz = vector![lf.x, 0.0, lf.z];
            if (p_rot * Vector::y()).y > 0.35 && lf_xz.norm_squared() > 0.04 {
                self.facing_yaw = (-lf_xz.x).atan2(-lf_xz.z);
            }
            if self.recovery.landed {
                self.cartwheel.full_flight = false;
            }
        }

        // Pose.
        let right = vector![self.facing_yaw.cos(), 0.0, -self.facing_yaw.sin()];
        let mut hip = [[0.0; 3]; 2];
        let mut knee = [0.0; 2];
        for i in 0..2 {
            let target = match self.recovery.feet[i] {
                Foot::Planted(p) => p,
                Foot::Swinging(a, b, t, d) => {
                    // Quick across, then down: a foot that comes down on the way stops short.
                    let t = (t + MOTOR_LAG / d).min(1.0);
                    let s = smooth(t / self.fight().swing_across);
                    let p = a + (b - a) * s;
                    let [lift, at_least] = self.fight().step_lift;
                    let height = lift * (at_least + flat(b - a).norm()).min(1.2);
                    let lift = height * smooth(t / self.fight().comes_up) * (1.0 - smooth((t - 0.62) / 0.38));
                    let late = self.reaches_down(self.recovery.feet[i].late());
                    p + vector![0.0, lift - 0.02 * s - late, 0.0]
                }
                // Not down yet: reach for where the body needs it.
                // Pushed off behind the body, it trails until its own turn comes.
                Foot::Loose if !self.collisions.thrown && !self.steps_to_its_landing() && !self.stumbles_back(&m) && self.recovery.steps > 0 && matches!(self.recovery.feet[1 - i], Foot::Swinging(..)) => {
                    let now = self.sole(i);
                    let back = self.hip(i) + flat(now - self.hip(i)).cap_magnitude(TRAILS);
                    vector![back.x, (m.floor + 0.08).max(hips.y - 0.93), back.z]
                }
                Foot::Loose => {
                    let out = right * if i == 0 { -0.13 } else { 0.13 };
                    let spot = self.landing_spot(&m) - hips;
                    let under = hips + flat(spot).cap_magnitude(REACH_LIMIT) + out;
                    let now = self.sole(i);
                    let under = now + (under - now) * REACH_SHARE;
                    vector![under.x, (hips.y - 0.88).max(m.floor - 0.03), under.z]
                }
            };
            // The hip moves on over a foot that stands or swings to a spot on the floor.
            let lead = match self.recovery.feet[i] {
                Foot::Loose => Vector::zeros(),
                _ => self.hip_velocity(i) * MOTOR_LAG,
            };
            (hip[i], knee[i]) = self.leg_to(i, target - lead);
            // The second foot out of a butterfly twist swings round with the body, from up behind down to its spot.
            if let Some((up, bent)) = self.butterfly_leg_behind(i) {
                let (to, t) = match self.recovery.feet[i] {
                    Foot::Swinging(_, to, t, _) => (to, t),
                    Foot::Loose => (target, self.recovery.steps.min(1) as f32),
                    Foot::Planted(_) => (target, 1.0),
                };
                let (down, straight) = self.leg_to(i, to - lead);
                let s = smooth(t.min(1.0));
                hip[i] = std::array::from_fn(|k| up[k] + (down[k] - up[k]) * s);
                knee[i] = bent + (straight - bent) * s;
            }
        }
        let rot = self.rigid_body_set[torso_h].position().rotation;
        let up = rot.inverse() * toward;
        // Trunk and head work against the lean.
        let (tip_x, tip_z) = (-up.z, up.x);
        let trouble = self.recovery.trouble;
        let t = trouble.clamp(0.0, 1.0);
        // Arms fly out and wheel the way the body tips, like someone on a ledge.
        let turn = if self.collisions.thrown || self.steps_to_its_landing() { 9.5 } else { ARMS_WHEEL } * time;
        let wheel = if tip_x > 0.0 { 1.0 } else { -1.0 };
        let swing = |phase: f32| (0.35 + 0.65 * (turn + phase).sin() * wheel) * t;
        if self.recovery.landed {
            self.recovery.stood += dt;
            let tips = m.up.dot(&toward) < TRUNK_TIPS && self.flip_landing().is_none() && self.side_flip_landing().is_none();
            // (Nor is it one any more once the hips sink to the heels.)
            let sinks = hips.y - m.floor < SINKS_TO && m.vel.y < -0.5;
            if self.recovery.steps > self.recovery.tidy as u32 || self.recovery.stood > LANDED_BY || tips || sinks {
                self.recovery.since += dt;
            }
        }
        let landing = self.trick_landing * self.recovery.landing_left();
        let tl = if self.recovery.landed { landing.clamp(0.0, 1.0) } else { 0.0 };
        let tl_spine = tl * (1.0 - (time / 0.30).clamp(0.0, 1.0));
        // Positive tip_x (backward lean) already adds forward spine flexion (-0.5 * tip_x);
        // fade extra tl_bend so flexion doesn't stack, while keeping spine bent forward (<= 0.08).
        let backward_lean = tip_x.max(0.0);
        let tl_bend = tl_spine * (1.0 - (backward_lean / 0.20).clamp(0.0, 1.0));
        let spine = self.throw().map_or(-0.12 - 0.22 * tl_bend, |t| t.spine);
        let spine_x = if tl > 0.05 && self.throw().is_none() {
            (spine - 0.5 * tip_x).clamp(-0.48, 0.08)
        } else {
            (spine - 0.5 * tip_x).clamp(-0.85, 0.35)
        };
        let neck_x = if tl > 0.05 && self.throw().is_none() {
            ((-0.35 * t) * (1.0 - tl) + (-0.58) * tl).clamp(-0.66, 0.5)
        } else if landing > 0.05 && self.throw().is_none() {
            (-0.45 * landing).clamp(-0.66, 0.5)
        } else {
            (-0.35 * t).clamp(-0.6, 0.5)
        };
        let pose = JointPose {
            spine: [spine_x, 0.0, (0.5 * tip_z).clamp(-0.4, 0.4)],
            neck: [neck_x, 0.0, (0.4 * tip_z * (1.0 - 0.8 * tl)).clamp(-0.4, 0.4)],
            shoulder: [
                [0.25 + swing(0.0), 0.0, -0.25 - (0.95 + 0.4 * tip_z) * t],
                [0.25 + swing(2.2), 0.0, 0.25 + (0.95 - 0.4 * tip_z) * t],
            ],
            elbow: [0.35 + 0.25 * t, 0.40 + 0.25 * t],
            hip,
            knee,
        };
        let mut pose = pose;
        let out_of_a_flip = self.shape_flip_landing(&mut pose, trouble) || self.shape_cart_full_landing(&mut pose, trouble)
            || self.shape_corkscrew_landing(&mut pose, trouble)
            || self.shape_butterfly_landing(&mut pose, trouble);
        // Tripped and going over, they reach for where the chest is going to land instead.
        if self.collisions.tripped() {
            let over = smooth((REACHES_BELOW - m.up.y) / 0.25);
            let reach = pose.lerp(&self.reaching_pose(), over);
            (pose.shoulder, pose.elbow) = (reach.shoulder, reach.elbow);
        }
        let level = if self.collisions.thrown {
            0.0
        } else if self.by_a_hit() {
            // The blow itself still snaps the head, and then the neck catches it.
            smooth(self.fall.time / 0.15)
        } else {
            1.0 - tl.max(landing)
        };
        if level > 0.0 {
            let neck = self.level_head();
            for n in 0..3 {
                pose.neck[n] += (neck[n] - pose.neck[n]) * level;
            }
        }
        // After a trick the neck tightens as the head comes up.
        let head_comes_up = self.trick_landing > 0.05 && self.recovery.since > 0.0 && !self.by_a_hit();
        let neck_tone = if level > 0.5 && !head_comes_up {
            [NECK_STIFFNESS, 2.0 * NECK_STIFFNESS.sqrt()]
        } else if head_comes_up && level > 0.02 {
            let k = 9000.0 + (NECK_STIFFNESS - 9000.0) * level;
            [k, 2.0 * k.sqrt()]
        } else if tl > 0.05 && self.throw().is_none() {
            [4800.0, 138.0]
        } else if landing > 0.05 && self.throw().is_none() {
            [1800.0, 85.0]
        } else {
            [500.0, 44.0]
        };
        let trunk_tone = if (!self.by_a_hit() || self.collisions.catches_itself()) && !self.lands_a_trick() {
            [TRUNK_STIFFNESS, 2.0 * TRUNK_STIFFNESS.sqrt()]
        } else if tl_spine > 0.05 && self.throw().is_none() && backward_lean < 0.12 {
            [2400.0, 98.0]
        } else {
            [900.0, 60.0]
        };
        self.drive_joints(
            &pose,
            &Tone {
                trunk: trunk_tone,
                neck: neck_tone,
                arms: if out_of_a_flip { [2200.0, 92.0] } else { [420.0, 40.0] },
                legs: [LEG_STIFFNESS, 1.92 * LEG_STIFFNESS.sqrt()],
            },
        );
        self.drive_legs_along(hip, knee, [LEG_STIFFNESS, 1.92 * LEG_STIFFNESS.sqrt()], dt);
    }

    /// Neck that keeps the head level and looking ahead while the trunk sways under it, as the eyes
    /// and the inner ear do for anyone who stumbles.
    pub(crate) fn level_head(&self) -> [f32; 3] {
        const DOWN: f32 = 0.12;
        let trunk = self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation;
        // Bent over so far that the chest faces the floor, the crown of the head shows the way.
        let chest = trunk * -Vector::z();
        let ahead = flat(chest + trunk * Vector::y() * -chest.y);
        let yaw = (-ahead.x).atan2(-ahead.z);
        let head = Rotation::from_axis_angle(&Vector::y_axis(), yaw) * Rotation::from_axis_angle(&Vector::x_axis(), -DOWN);
        let (x, y, z) = (trunk.inverse() * head).euler_angles();
        let lim = &self.joint_limits;
        [(x, lim.neck_x), (y, lim.neck_y), (z, lim.neck_z)].map(|(a, l)| a.clamp(0.85 * l[0], 0.85 * l[1]))
    }

    /// Coming down with a rotation left, or tilted, the legs already reach for the spot where they
    /// can stop it. True when that is due and there is something to save.
    pub(crate) fn should_prepare_landing(&self) -> bool {
        let time = self.time_to_touchdown();
        // (As long as the tuck of such a flip is held, no leg reaches for the floor.)
        if self.flip_is_the_players() && self.prev_tucked {
            return false;
        }
        if time > 0.45 || self.lands_running() || (self.cartwheel.full_flight && time > 0.10) {
            return false;
        }
        let m = self.balance_motion();
        // Feet far from where they are needed start on their way earlier.
        let far = flat(self.landing_spot(&m) - (self.sole(0) + self.sole(1)) * 0.5).norm();
        if time > PREPARE_TIME + PREPARE_PER_M * if m.spin.norm() < 2.0 { far } else { 0.0 } {
            return false;
        }
        let turned = Rotation::new(m.spin * (time + 0.04)) * m.up;
        let lean = turned.y.clamp(-1.0, 1.0).acos();
        let t = self.touchdown();
        (m.spin.norm() > PREPARE_SPIN || (t.run < RUNNING && (lean > 0.35 || t.instability() > STABLE))) && lean < PREPARE_LEAN
    }

    /// A body that lands facing the way it travels carries on running.
    pub(crate) fn lands_running(&self) -> bool {
        let m = self.balance_motion();
        let t = self.touchdown();
        t.run > RUNNING && t.speed < TOO_FAST_TO_LAND && m.spin.norm() < RUNNER_SPIN && self.leans_like_a_runner()
    }

    /// A runner catches a lean the way they run with the next strides, but none to the side or back.
    pub(crate) fn leans_like_a_runner(&self) -> bool {
        let up = self.balance_motion().up;
        let lean = up.y.clamp(-1.0, 1.0).acos();
        let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        // Legs that swept over an obstacle beside the hands leave a lean to the side as well.
        let cone = if self.fall.vaulted { 0.5 } else { 0.85 };
        let ahead = up.dot(&fwd) > cone * flat(up).norm();
        lean < if ahead { RUNNER_LEAN[0] } else { RUNNER_LEAN[1] }
    }

    /// Cuts the support of a landing down to what the ground can give through the feet: nothing
    /// before they touch, no pull, no more grip than shoes have, and a torque that fits a point
    /// under the soles. Takes and returns forces and torques on the pelvis and the torso.
    pub(crate) fn limit_to_soles(&self, [fp, ft]: [V; 2], [tp, tt]: [V; 2]) -> ([V; 2], [V; 2]) {
        let zero = [Vector::zeros(); 2];
        let feet: Vec<V> = (0..2).filter_map(|i| self.near_floor(i, 0.10)).collect();
        let (Some(&a), Some(&b)) = (feet.first(), feet.last()) else { return (zero, zero) };
        let total = fp + ft;
        if total.y < 1.0 {
            return (zero, zero);
        }
        let grip = (FRICTION * total.y / flat(total).norm().max(1e-3)).min(1.0);
        let hold = |f: V| vector![f.x * grip, f.y, f.z * grip];
        let (fp, ft) = (hold(fp), hold(ft));
        let force = fp + ft;
        let (com, _) = self.compute_com_state();
        let at = |p: BodyPart| self.rigid_body_set[self.part_handle(p)].center_of_mass().coords - com;
        let lever = at(BodyPart::Pelvis).cross(&fp) + at(BodyPart::Torso).cross(&ft);
        let want = lever + flat(tp) + flat(tt);
        // The point on the floor through which this force would have that torque.
        let floor = a.y.min(b.y);
        let h = com.y - floor;
        let cop = com
            + vector![(want.z - h * force.x) / force.y, -h, -(want.x + h * force.z) / force.y];
        let (cop, _) = self.under(&[a, b], cop);
        let give = flat((cop - com).cross(&force) - want);
        ([fp, ft], [tp + give * 0.55, tt + give * 0.45])
    }

    /// Puts an outside force and torque about the center of mass on the hips and trunk, where the
    /// legs pass it on.
    fn push_through_hips(&mut self, force: V, torque: V, com: V) {
        let parts = [(BodyPart::Pelvis, 0.6), (BodyPart::Torso, 0.4)];
        let mut left = torque;
        for (p, share) in parts {
            let rb = &mut self.rigid_body_set[self.rig.bodies[p as usize]];
            let f = force * share;
            left -= (rb.center_of_mass().coords - com).cross(&f);
            rb.add_force(f, true);
        }
        for (p, share) in parts {
            self.rigid_body_set[self.rig.bodies[p as usize]].add_torque(left * share, true);
        }
    }

    /// Gives the motors of a swinging leg the speed of their targets too, so quick steps arrive on
    /// time.
    fn drive_legs_along(&mut self, hip: [[f32; 3]; 2], knee: [f32; 2], stiffness: [f32; 2], dt: f32) {
        const FASTEST: f32 = 14.0;
        let now = [0, 1].map(|i| [hip[i][0], hip[i][2], knee[i]]);
        let last = self.recovery.leg_targets.replace(now).unwrap_or(now);
        let tense = self.collisions.tense();
        let (k, d) = (stiffness[0] * tense, stiffness[1] * tense.sqrt());
        let j = &self.rig.joints;
        for (i, (hj, kj)) in [(j.l_hip, j.l_knee), (j.r_hip, j.r_knee)].into_iter().enumerate() {
            let swinging = matches!(self.recovery.feet[i], Foot::Swinging(..));
            let speeds = &mut self.recovery.leg_speeds[i];
            for n in 0..3 {
                let v = if swinging { (now[i][n] - last[i][n]) / dt } else { 0.0 };
                speeds[n] += (v.clamp(-FASTEST, FASTEST) - speeds[n]) * (dt / 0.02).min(1.0);
            }
            let share = SWING_LEAD;
            for (joint, axis, n) in
                [(hj, JointAxis::AngX, 0), (hj, JointAxis::AngZ, 1), (kj, JointAxis::AngX, 2)]
            {
                if let Some(j) = self.impulse_joint_set.get_mut(joint) {
                    let to = j.data.motor(axis).map_or(0.0, |m| m.target_pos);
                    j.data.set_motor(axis, to, speeds[n] * share, k, d);
                    // One that gets stuck on the floor would spring open and throw the body up again.
                    let most = match (self.recovery.lost, n, swinging) {
                        (true, 2, _) => KNEE_GIVES,
                        (true, _, false) => HIP_GIVES,
                        _ => Real::MAX,
                    };
                    j.data.set_motor_max_force(axis, most);
                }
            }
        }
    }

    /// True while the body fights for its balance.
    pub fn is_recovering(&self) -> bool {
        self.fall.phase == FallPhase::Recovering
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn at(lean: f32, reach: f32, speed: f32) -> Landing {
        judge_landing(&Touchdown { lean, reach, speed, run: 0.0, experience: 55.0 })
    }

    #[test]
    fn landings_are_judged_by_lean_reach_and_speed() {
        assert_eq!(at(0.05, 0.05, 4.0), Landing::Stable);
        assert_eq!(at(0.5, 0.35, 4.0), Landing::Shaky);
        assert_eq!(at(0.9, 0.7, 4.0), Landing::Lost);
        assert_eq!(at(0.2, 1.1, 4.0), Landing::Lost, "feet far from under the body");
        assert_eq!(at(0.0, 0.0, 11.0), Landing::Lost, "too fast for any legs");
        assert_ne!(at(0.75, 0.42, 4.0), at(0.75, 0.42, 10.0), "hard landings forgive less");
    }

    #[test]
    fn the_ground_only_pushes_through_the_soles() {
        let r = vector![0.10, -0.9, 0.05];
        let (f, t) = ground_reaction(r, 900.0, vector![400.0, 0.0, -300.0], Vector::zeros(), 1.0, Vector::zeros(), 9.0);
        assert!(f.y == 900.0 && flat(f).norm() <= FRICTION * f.y + 0.1);
        assert!((r.cross(&f) - t).norm() < 1e-3, "torque must come from the force alone");
        let (f, t) = ground_reaction(r, -50.0, vector![400.0, 0.0, 0.0], vector![90.0, 0.0, 0.0], 0.5, Vector::zeros(), 9.0);
        assert!(f.norm() < 1e-6 && t.norm() < 1e-6, "no push, no help");
    }
}
