//! Falling, impact and getting up.
//!
//! While a fall is running, the usual conscious/subconscious control in `physics.rs` is switched
//! off and this module drives the joints instead:
//!
//! 1. **Bracing** - an unavoidable bad landing is close. Conscious input is dropped and instinct
//!    takes over, with the reactions people really have: opening out of a flip, freezing, then
//!    throwing the arms at the ground. Only joint motors act, so nothing external saves the body.
//! 2. **Limp** - from the first impact the muscles that took the blow let go within a fraction of a
//!    second and the body parts bounce and settle as physics decides. Then it lies there.
//! 3. **Getting up** - one to two seconds after the impact the only input that works is
//!    `LimbInput::get_up`, which brings the character back to standing.

use rapier3d::prelude::*;

use crate::balance::{judge_landing, Landing};
use crate::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry, TakeoffDrive};
use crate::push_off::PushPhase;

/// Where the character is in a fall.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FallPhase {
    /// Not falling: normal conscious + subconscious control.
    #[default]
    None,
    /// In the air with a bad landing coming: instinct has the body, conscious input is ignored.
    Bracing,
    /// On the feet after a shaky landing: instinct fights for balance (`balance.rs`).
    Recovering,
    /// Hit the ground: mostly physics, then lying there until the get up input.
    Limp,
    /// Standing back up after the get up input.
    GettingUp,
}

impl FallPhase {
    /// True from impact until the character stands again.
    pub fn is_down(self) -> bool {
        matches!(self, FallPhase::Limp | FallPhase::GettingUp)
    }
}

/// First instinctive reaction to an emergency, before the arms reach for the ground.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Reaction {
    /// Panic out of a rotation: arms and legs fly open, which slows the flip half way round.
    CancelFlip,
    /// Freeze in whatever pose the body is in.
    Stall,
    /// Throw the arms at the ground straight away.
    #[default]
    Reach,
}

/// Instinct notices a bad landing this long before touchdown (s). Shorter while the player still
/// holds a tuck, because opening it in time can save the landing.
const NOTICE_TIME: f32 = 0.38;
const NOTICE_TIME_TUCKED: f32 = 0.26;
/// A tuck let go this recently is still opening, and the body may yet come round to its feet.
const OPENING_TIME: f32 = 0.45;
/// Instinct notices a drop that is too high to land this long before touchdown (s).
const NOTICE_TIME_HIGH: f32 = 0.60;
/// Vertical touchdown speed (m/s) that legs can't absorb, even in an upright landing.
pub const TOO_FAST_TO_LAND: f32 = 10.6;
/// The trunk must be at least this upright (dot with +Y) at touchdown to be landable.
const LANDABLE_UP: f32 = 0.45;
/// Instinct never takes over before the body comes down from the peak at this speed (m/s), at 0
/// and at 100 experience. A novice panics as soon as the ground comes closer.
const FALLING_SPEED: [f32; 2] = [1.0, 3.0];
/// Notice times are stretched by this at 0 and at 100 experience: trained tricksters trust a
/// rotation for longer.
const NOTICE_BY_EXPERIENCE: [f32; 2] = [1.35, 0.68];
/// A body toppling over its feet that hasn't reached the ground after this long lets go (s).
const TOPPLE_TIME: f32 = 1.1;
/// Hips this high above the lower foot (m) are those of somebody who stands, or steps up on something
/// with one foot, and not of somebody who sits or lies.
const STILL_STANDS: f32 = 0.50;
/// A body that leans less than this (rad) and leans no farther is worth fighting for.
const SAVED_WITHIN: f32 = 0.75;
/// How far ahead the hands reach after a trip: where the body gets in this time (s).
const REACHES_AHEAD: f32 = 0.45;
/// Muscles that carry the falling body's weight: how hard they pull toward the pose (N m/rad), how
/// hard they brake (N m s/rad) and the most they can do (N m). See `muscles_carry`.
const SHOULDER: [f32; 3] = [150.0, 14.0, 100.0];
const ELBOW: [f32; 3] = [145.0, 10.0, 80.0];
const HIP: [f32; 3] = [60.0, 20.0, 185.0];
const KNEE: [f32; 3] = [14.0, 20.0, 160.0];
const BACK: [f32; 3] = [300.0, 30.0, 200.0];
/// How fast arms, legs and back let go of the weight once the body is down (s).
const ARMS_LET_GO: f32 = 0.10;
const LEGS_LET_GO: f32 = 0.35;
const BACK_LETS_GO: f32 = 0.3;
/// An arm on its way overhead is aimed no farther ahead of where it is than this (rad).
const BY_THE_FRONT: f32 = 2.2;
/// Arms that go for the floor: how fast for how far they still have to go (1/s), the fastest (rad/s), the
/// brake (N m s/rad) and the most a shoulder and an elbow can do (N m).
const ARMS_REACH: [f32; 5] = [22.0, 15.0, 12.0, 90.0, 40.0];
/// The nod that brings the chin to the chest of a body that comes down head first (rad).
const CHIN_IN: f32 = -0.7;
/// The bend of knees that give way, and of elbows that brake a fall (rad).
const KNEES_BUCKLE: f32 = -0.6;
const KNEES_HOLD: f32 = -0.3;
/// An arm of a body on the floor that points up like this (sine of the angle) is laid down, with this much from the
/// shoulder and from the elbow (N m).
const STANDS_UP: f32 = 0.25;
const LAID_DOWN: [f32; 2] = [5.0, 1.2];
/// On the back the arms come to rest this far from the side (rad), at no more than this speed (rad/s) and with this
/// brake (N m s/rad) and strength (N m).
const BESIDE: [f32; 4] = [0.35, 3.5, 12.0, 25.0];
const SLIDES: f32 = 0.1;
const ELBOWS_GIVE: f32 = 0.4;
/// Below this height the neck keeps the head away from the floor (m).
const HEAD_NEAR_FLOOR: f32 = 0.9;
/// An upside down body with the middle of its head this low lies on it, arms that gave way or not (m).
const HEAD_DOWN: f32 = 0.135;
/// How long it rests there before that counts as a fall (s).
const ON_HEAD: f32 = 0.08;
/// And hips this low sit on it (m).
const HIPS_DOWN: f32 = 0.20;
/// Whoever leans on what it tripped over goes limp once the trunk is down past this (cosine of the
/// tilt), or after this long (s). The arms give way slowly until then, from the first time on.
const STILL_UP: f32 = 0.45;
const HANGS_ON: [f32; 2] = [0.4, 1.6];
/// How much a body bounces that nothing has hit.
const BOUNCE: f32 = 0.5;
/// A landing can still go wrong for this long after touchdown (s).
pub(crate) const LANDING_WATCH: f32 = 0.5;
/// Deepest squat of a landing at a run, as a share of a full one.
pub(crate) const RUNNING_CROUCH: f32 = 0.45;
/// Speed of a run with the stick all the way (m/s).
pub(crate) const FULL_RUN: f32 = 5.5;
/// Coming up out of a safety roll into the run takes this long (s).
const ROLL_CARRIES: f32 = 0.75;
/// A landing that keeps going forward faster than this (m/s) runs on.
pub(crate) const RUNNING: f32 = 2.5;
/// Stiffness and damping of a neck tensed for a blow.
const STIFF_NECK: [f32; 2] = [900.0, 150.0];
/// How far short of its limit a neck stays before such a blow (rad).
const NECK_SPARE: f32 = 0.35;
/// Nobody stands leaning farther than this (rad), however they got there.
const UPRIGHT_ON_FEET: f32 = 0.85;
/// Instability at which a landing that began stable is given up.
const STILL_STANDING: f32 = 0.62;
/// Touching down slower than this (m/s) is no emergency at any angle.
const HARMLESS_SPEED: f32 = 4.0;
/// How long the first reaction lasts before the arms reach (s).
const REACTION_TIME: f32 = 0.07;
/// Height of the body's center of mass above the floor when a tilted body touches down (m).
const TOUCHDOWN_COM_HEIGHT: f32 = 0.55;

/// What the emergency check looks at, separated from the physics so it can be tested alone.
#[derive(Debug, Clone, Copy)]
pub struct LandingForecast {
    /// Time until touchdown (s).
    pub time_to_impact: f32,
    /// Vertical speed at touchdown (m/s, positive down).
    pub impact_speed: f32,
    /// How upright the trunk is (dot with +Y) now, and at touchdown in the best case: opening up
    /// slows a rotation, so anything from half the current rate to all of it can happen.
    pub up_now: f32,
    pub up_at_impact: f32,
    /// Current spin (rad/s).
    pub spin: f32,
    /// The player holds a tuck.
    pub tucked: bool,
    /// Speed at which the body comes down now (m/s, negative while it still rises).
    pub fall_speed: f32,
    /// How practised the character is, 0 to 100.
    pub experience: f32,
}

fn by_experience(range: [f32; 2], experience: f32) -> f32 {
    range[0] + (range[1] - range[0]) * (experience / 100.0).clamp(0.0, 1.0)
}

/// Decides whether a landing is an emergency, and which reaction it triggers.
pub fn detect_emergency(f: &LandingForecast) -> Option<Reaction> {
    // Jumping off and rising are never a fall. Only coming down from the peak is.
    if f.fall_speed < by_experience(FALLING_SPEED, f.experience) {
        return None;
    }
    let calm = by_experience(NOTICE_BY_EXPERIENCE, f.experience);
    let too_fast = f.impact_speed > TOO_FAST_TO_LAND && f.time_to_impact < NOTICE_TIME_HIGH * calm;
    let notice = calm * if f.tucked { NOTICE_TIME_TUCKED } else { NOTICE_TIME };
    let bad_angle = f.time_to_impact < notice
        && f.impact_speed > HARMLESS_SPEED
        && f.up_at_impact < LANDABLE_UP
        // Close to the ground only the pose right now counts: a body coming round to its feet
        // can still open up and land.
        && f.up_now < 0.45;
    if !too_fast && !bad_angle {
        return None;
    }
    Some(if f.spin > 4.0 {
        Reaction::CancelFlip
    } else if f.time_to_impact > 0.30 {
        Reaction::Stall
    } else {
        Reaction::Reach
    })
}

/// Seconds after the impact until get up works: 1 s for a light fall, up to 2 s for a heavy one.
pub fn get_up_delay(impact_speed: f32) -> f32 {
    1.0 + ((impact_speed - 3.5) / 6.0).clamp(0.0, 1.0)
}

/// State of the current fall.
#[derive(Debug, Clone, Copy, Default)]
pub struct FallState {
    pub phase: FallPhase,
    /// Seconds in the current phase.
    pub time: f32,
    pub reaction: Reaction,
    /// Fastest downward center-of-mass speed of this fall (m/s).
    pub impact_speed: f32,
    /// True when the get up input works.
    pub get_up_ready: bool,
    /// Seconds since the character last had support.
    pub(crate) air_time: f32,
    /// Seconds left in which a tuck is still held or opening.
    tuck_time: f32,
    /// The tuck that was held last in this flight, until the body has opened out of it.
    pub(crate) held_tuck: Option<LimbInput>,
    /// Tilt of the trunk away from upright (rad) and its smoothed rate of change (rad/s).
    pub(crate) tilt: f32,
    pub(crate) tilt_rate: f32,
    /// Seconds the trunk has been lying on something without a fall running.
    lying_time: f32,
    /// How long the head has been on the floor under the body (s).
    on_head: f32,
    /// Seconds left in which the last landing can still go wrong.
    pub(crate) landing_watch: f32,
    /// Seconds left in which a safety roll still carries the body, or a vault is under way.
    vault_time: f32,
    /// This flight began with a speed vault.
    pub(crate) vaulted: bool,
    /// It is coming down from a vault over an obstacle, not out of a roll.
    pub(crate) crossed: bool,
    /// The last landing was that of a runner, who carries on in stride.
    runs_on: bool,
    /// The last landing had to be fought for, so its support stays limited to what feet can give.
    pub(crate) just_saved: bool,
    /// The feet are down but don't hold the body, which is going over.
    pub toppling: bool,
    /// Height of the floor below the body.
    pub floor: f32,
    /// Joint pose when the current phase began.
    start_pose: JointPose,
}

impl FallState {
    /// The body has just come down at a run and carries on.
    pub(crate) fn is_running_on(&self) -> bool {
        self.phase == FallPhase::None && self.landing_watch > 0.0 && self.runs_on
    }

    /// The body has just come down on its feet and isn't standing safely yet.
    pub(crate) fn is_landing(&self) -> bool {
        self.phase == FallPhase::None && self.landing_watch > 0.0 && (self.just_saved || !self.runs_on)
    }
}

/// Joint targets (radians), in the same convention as `CoordinatedPoseTargets`.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct JointPose {
    pub spine: [f32; 3],
    pub neck: [f32; 3],
    pub shoulder: [[f32; 3]; 2],
    pub elbow: [f32; 2],
    pub hip: [[f32; 3]; 2],
    pub knee: [f32; 2],
}

impl JointPose {
    /// Left-right symmetric pose; `out` is positive away from the body.
    fn symmetric(
        spine_x: f32,
        neck_x: f32,
        shoulder_x: f32,
        shoulder_out: f32,
        elbow: f32,
        hip_x: f32,
        hip_out: f32,
        knee: f32,
    ) -> Self {
        Self {
            spine: [spine_x, 0.0, 0.0],
            neck: [neck_x, 0.0, 0.0],
            shoulder: [[shoulder_x, 0.0, -shoulder_out], [shoulder_x, 0.0, shoulder_out]],
            elbow: [elbow; 2],
            hip: [[hip_x, 0.0, -hip_out], [hip_x, 0.0, hip_out]],
            knee: [knee; 2],
        }
    }

    pub(crate) fn lerp(&self, to: &Self, t: f32) -> Self {
        let m = |a: f32, b: f32| a + (b - a) * t;
        let m3 = |a: [f32; 3], b: [f32; 3]| [m(a[0], b[0]), m(a[1], b[1]), m(a[2], b[2])];
        Self {
            spine: m3(self.spine, to.spine),
            neck: m3(self.neck, to.neck),
            shoulder: [
                m3(self.shoulder[0], to.shoulder[0]),
                m3(self.shoulder[1], to.shoulder[1]),
            ],
            elbow: [m(self.elbow[0], to.elbow[0]), m(self.elbow[1], to.elbow[1])],
            hip: [m3(self.hip[0], to.hip[0]), m3(self.hip[1], to.hip[1])],
            knee: [m(self.knee[0], to.knee[0]), m(self.knee[1], to.knee[1])],
        }
    }
}

/// Stiffness (1/s^2) and damping (1/s) of the joint motors per body region.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Tone {
    pub trunk: [f32; 2],
    pub neck: [f32; 2],
    pub arms: [f32; 2],
    pub legs: [f32; 2],
}

fn smoothstep(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// What trunk and legs of a body that is thrown back are drawn to (radians, + bends forward), and
/// how hard, as [stiffness, damping]. Found by a search over sprints from many distances and angles
/// for the falls that go back farthest and end on the back.
#[derive(Clone, Copy)]
struct Works {
    spine: f32,
    hip: f32,
    /// How far the hip of the leg that was in front is ahead of the middle.
    ahead: f32,
    knee: f32,
    /// How much more the knee of that leg bends.
    front: f32,
    /// How much the hips bend for the trunk tipping back.
    sits: f32,
    trunk: [f32; 2],
    legs: [f32; 2],
}

impl Works {
    fn to(self, b: Works, t: f32) -> Works {
        let mix = |a: f32, b: f32| a + (b - a) * t.clamp(0.0, 1.0);
        let both = |a: [f32; 2], b: [f32; 2]| [mix(a[0], b[0]), mix(a[1], b[1])];
        Works {
            spine: mix(self.spine, b.spine),
            hip: mix(self.hip, b.hip),
            ahead: mix(self.ahead, b.ahead),
            knee: mix(self.knee, b.knee),
            front: mix(self.front, b.front),
            sits: mix(self.sits, b.sits),
            trunk: both(self.trunk, b.trunk),
            legs: both(self.legs, b.legs),
        }
    }
}

/// How a body goes limp: how fast (s) trunk and arms let go, how far out the arms come to lie (rad),
/// and what little stiffness and drag is left in them.
#[derive(Clone, Copy)]
struct Limp {
    trunk_fades: f32,
    arms_fade: f32,
    arms_out: f32,
    arms_hold: f32,
    arms_drag: f32,
}

const LIMP: Limp = Limp { trunk_fades: 0.25, arms_fade: 0.25, arms_out: 0.45, arms_hold: 1.0, arms_drag: 1.0 };
/// An arm that the body lands on would jerk without some drag in its joints.
const LIMP_AND_THROWN: Limp = Limp { trunk_fades: 0.05, arms_fade: 0.10, arms_drag: 20.0, ..LIMP };

/// How something chest high throws the body back.
pub(crate) struct Throw {
    /// While it is struck hips and knees give, ...
    struck: Works,
    /// ... the arms shove, this far up over their reach, with the elbows this far bent, ...
    shove: [f32; 2],
    shoves_up: f32,
    elbows: f32,
    /// ... and the body bounces in the contact. (The floor and the walls have no bounce, and a contact
    /// uses the average.)
    bounce: f32,
    /// It is off again once it moves away this fast (m/s), or after this long (s).
    off_at: f32,
    off_by: f32,
    /// How long it stumbles back then (s), how far it leans against the throw, and how much faster than
    /// it was thrown it tries to go. How much of their usual give the knees have, and the bend of the
    /// back (rad).
    stumbles_for: f32,
    pub(crate) leans_in: f32,
    pub(crate) goes_with_it: f32,
    pub(crate) gives: f32,
    pub(crate) spine: f32,
    /// After that the knees give way and it goes down backwards, ...
    goes_down: Works,
    /// ... with the chin on the chest (rad), or else looking for the floor behind, ...
    chin: Option<f32>,
    /// ... and the arms reaching for the floor, this much farther back (rad) and this hard.
    hands_back: f32,
    reach: [f32; 2],
    /// Muscles stop elbows and knees softly before they are quite straight: [bend, stiffness, damping].
    soft_stops: Option<[[f32; 3]; 2]>,
    limp: Limp,
    /// Friction of the feet once the body is down.
    feet_slide: f32,
}

/// A wall: it stops the whole body.
const BY_A_WALL: Throw = Throw {
    struck: Works {
        spine: -0.35,
        hip: -0.29,
        ahead: -0.03,
        knee: 0.68,
        front: 0.09,
        sits: 0.00,
        trunk: [240.0, 54.0],
        legs: [2380.0, 59.0],
    },
    shove: [1840.0, 40.0],
    shoves_up: 0.51,
    elbows: 0.15,
    bounce: 0.54,
    off_at: 0.38,
    off_by: 0.30,
    stumbles_for: 0.48,
    leans_in: 0.22,
    goes_with_it: 1.31,
    gives: 1.0,
    spine: -0.12,
    goes_down: Works {
        spine: 0.01,
        hip: 0.11,
        ahead: 0.10,
        knee: 1.43,
        front: -0.10,
        sits: 0.49,
        trunk: [53.0, 100.0],
        legs: [1190.0, 120.0],
    },
    chin: None,
    hands_back: 0.0,
    reach: [150.0, 49.0],
    soft_stops: None,
    limp: LIMP_AND_THROWN,
    feet_slide: 0.14,
};

/// A crate stops the hips, and the shoulders go on over it, so the arms and the hips first have to bring
/// the trunk up again. The chin stays on the chest: a head that turns to look for the floor behind
/// would roll the body onto its side.
const BY_A_CRATE: Throw = Throw {
    struck: Works {
        spine: -0.570,
        hip: -0.265,
        ahead: -0.024,
        knee: 0.752,
        front: 0.344,
        sits: 0.482,
        trunk: [58.9, 72.4],
        legs: [2453.0, 45.4],
    },
    shove: [1619.6, 16.5],
    shoves_up: -0.129,
    elbows: 0.0,
    bounce: 0.007,
    off_at: 0.607,
    off_by: 0.309,
    stumbles_for: 0.350,
    leans_in: -0.184,
    goes_with_it: 1.310,
    gives: 0.567,
    spine: -0.414,
    goes_down: Works {
        spine: 0.155,
        hip: -0.349,
        ahead: 0.261,
        knee: 0.371,
        front: 0.467,
        sits: -0.376,
        trunk: [123.9, 25.4],
        legs: [3000.0, 70.7],
    },
    chin: Some(0.228),
    hands_back: 0.022,
    reach: [40.0, 49.0],
    soft_stops: Some([[0.250, 1500.0, 60.0], [0.100, 3000.0, 120.0]]),
    limp: Limp { trunk_fades: 0.030, arms_fade: 0.057, arms_out: 1.132, arms_hold: 3.1, arms_drag: 20.0 },
    feet_slide: 0.402,
};

/// Against something that stops only the hips, a barrel or a rail: the knees fold, ...
const FOLDS: Works = Works {
    spine: -0.16,
    hip: -0.02,
    ahead: 0.47,
    knee: 1.44,
    front: 0.45,
    sits: -0.04,
    trunk: [51.0, 150.0],
    legs: [1170.0, 42.0],
};

/// ... the legs push off, ...
const PUSHES: Works = Works {
    spine: 0.20,
    hip: -0.51,
    ahead: -0.59,
    knee: 1.45,
    front: 0.33,
    sits: -0.04,
    trunk: [51.0, 150.0],
    legs: [2220.0, 130.0],
};

/// ... and it goes over backwards.
const GOES_OVER: Works = Works {
    spine: -0.12,
    hip: -0.04,
    ahead: 0.24,
    knee: 1.75,
    front: 0.02,
    sits: -0.04,
    trunk: [51.0, 150.0],
    legs: [2220.0, 130.0],
};
/// When it pushes, over how long, and when it goes over (s after the hit).
const PUSHES_FROM: f32 = 0.02;
const PUSHES_OVER: f32 = 0.14;
const GOES_OVER_FROM: f32 = 0.30;
/// Arms reaching for the floor after a barrel or a rail, and friction of the feet then.
const REACH: [f32; 2] = [150.0, 49.0];
const FEET_SLIDE: f32 = 0.85;
/// The lean (rad) that ends the stumble back sooner.
pub(crate) const STUMBLES_WITHIN: f32 = 0.95;

/// Shoulder angles that point a straight arm along `dir` (unit vector in the torso frame).
pub(crate) fn aim_arm(dir: Vector<Real>) -> [f32; 3] {
    let s = (-dir.z).clamp(-1.0, 1.0).asin();
    if dir.y <= 0.0 {
        [s, 0.0, dir.x.atan2(-dir.y)]
    } else {
        [std::f32::consts::PI - s, 0.0, (-dir.x).atan2(dir.y)]
    }
}

impl ParkourWorld {
    /// Moves the whole ragdoll, keeping its pose, so that the pelvis is at `pelvis_pos` with the
    /// body turned by `rot`, and gives it a rigid-body velocity. For tests and capture scenes.
    pub fn launch_body(
        &mut self,
        pelvis_pos: Vector<Real>,
        rot: Rotation<Real>,
        linvel: Vector<Real>,
        angvel: Vector<Real>,
    ) {
        let origin = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)]
            .position()
            .translation
            .vector;
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            let iso = *rb.position();
            let r = rot * (iso.translation.vector - origin);
            rb.set_position(
                Isometry::from_parts(Translation::from(pelvis_pos + r), rot * iso.rotation),
                true,
            );
            rb.set_linvel(linvel + angvel.cross(&r), true);
            rb.set_angvel(angvel, true);
        }
        self.prev_feet_grounded = false;
    }

    /// Advances the fall state by one physics substep and returns the input that is still allowed
    /// through: all of it normally, only get up during a fall.
    pub(crate) fn update_fall(
        &mut self,
        dt: f32,
        input: LimbInput,
        telem: &PhysicsTelemetry,
    ) -> LimbInput {
        self.fall.time += dt;
        let (com_pos, com_vel) = self.compute_com_state();
        self.track_tilt(dt);
        self.fall.floor = telem.ground_y;
        match self.fall.phase {
            FallPhase::None => {
                let launched = self.push.launched;
                let feet = telem.feet_grounded && !launched;
                let supported = feet || telem.hands_grounded || telem.between_steps;
                let landed_after = if supported { self.fall.air_time } else { 0.0 };
                if supported || self.takeoff_drive.remaining > 0.0 {
                    self.fall.air_time = 0.0;
                } else {
                    self.fall.air_time += dt;
                }
                self.fall.tuck_time = if input.arm_tuck { OPENING_TIME } else { self.fall.tuck_time - dt };
                self.fall.landing_watch -= dt;
                let pushing_off = matches!(self.push.phase, PushPhase::Gather | PushPhase::Extend)
                    || (launched && com_vel.y > 0.0);
                self.fall.vault_time =
                    if self.speed_vault_timer > 0.0 {
                        dt
                    } else if self.safety_roll.is_active() {
                        ROLL_CARRIES
                    } else {
                        self.fall.vault_time - dt
                    };
                self.fall.vaulted = self.fall.vault_time > 0.0
                    || (self.fall.vaulted && (self.fall.air_time + landed_after > 0.0 || self.fall.landing_watch > 0.0));
                self.fall.crossed = self.speed_vault_timer > 0.0
                    || (self.fall.crossed && self.fall.vaulted && !self.safety_roll.is_active());
                // Whoever lies on the hips, the back or the head has fallen, whatever keys are held and whatever
                // move was under way. Only getting up leads back onto the feet.
                let rolls = self.fall.vault_time > 0.0 || self.safety_roll.is_active();
                let moving = pushing_off || self.in_controlled_ground_move(&input, telem);
                // (Hips against a rail at their own height don't count.)
                let low = telem.height_above_ground < 0.45;
                // (A head that only brushes the floor in a low cartwheel doesn't either.)
                let on_head = telem.torso_up_dot < 0.0 && self.head_height() < HEAD_DOWN;
                self.fall.on_head = if on_head { self.fall.on_head + dt } else { 0.0 };
                let floored = self.trunk_on_floor() && (low || telem.torso_up_dot < 0.45)
                    || self.fall.on_head > ON_HEAD
                    || telem.height_above_ground < HIPS_DOWN;
                if rolls || moving && !floored {
                    self.fall.lying_time = 0.0;
                    self.fall.landing_watch = 0.0;
                    return input;
                }
                // On the way up nobody feels like falling, however crooked the push was.
                if com_vel.y > 0.25 && !floored && !self.trunk_on_floor() {
                    return input;
                }
                let rolls_out = self.can_safety_roll(&input, telem, false);
                if self.fall.air_time > 0.12 {
                    if let Some(forecast) = self.forecast_landing(com_pos, com_vel, self.fall.tuck_time > 0.0) {
                        let rollable_drop = rolls_out && forecast.impact_speed <= 12.0;
                        if !rollable_drop {
                            if let Some(reaction) = detect_emergency(&self.foreseen(forecast)) {
                                self.fall.reaction = reaction;
                                self.begin_fall_phase(FallPhase::Bracing);
                                self.fall.impact_speed = (-com_vel.y).max(0.0);
                                return LimbInput::default();
                            }
                        }
                    }
                }
                let tipped = self.fall.tilt.cos() < LANDABLE_UP;
                let came_down = landed_after > 0.10 && com_vel.y < -1.0;
                if came_down {
                    self.fall.landing_watch = LANDING_WATCH;
                    self.fall.runs_on = self.lands_running() && (self.fall.vaulted || self.wants_to_run(&input) || com_vel.xz().norm() > crate::balance::tuning::RUNS_ON_ALONE);
                    self.fall.just_saved = false;
                }
                // A shaky landing is close: the feet already reach for where the body needs them.
                if self.fall.air_time > 0.25 && !rolls_out && self.should_prepare_landing() {
                    self.leave_the_feet(Landing::Shaky);
                    return LimbInput::default();
                }
                // The feet arrive, or a landing that looked fine tips over after all.
                if feet && !rolls_out && !(self.fall.runs_on && self.leans_like_a_runner()) && (self.fall.landing_watch > 0.0 || self.fall.tilt > UPRIGHT_ON_FEET) {
                    let t = self.touchdown();
                    match judge_landing(&t) {
                        Landing::Stable if came_down || !self.needs_a_step(&input) => {}
                        // Straightening up from a landing takes a moment, so a steady one gets it.
                        Landing::Shaky if !came_down && t.instability() < STILL_STANDING && !self.is_tipping_over() && !self.needs_a_step(&input) => {}
                        landing => {
                            self.fall.reaction = Reaction::Reach;
                            self.fall.impact_speed = t.speed;
                            self.leave_the_feet(if landing == Landing::Lost { landing } else { Landing::Shaky });
                            return LimbInput::default();
                        }
                    }
                }
                // Coming down tipped over onto the hands.
                if tipped && landed_after > 0.25 && com_vel.y < -HARMLESS_SPEED {
                    self.fall.reaction = Reaction::Reach;
                    self.begin_fall_phase(FallPhase::Bracing);
                    self.fall.impact_speed = -com_vel.y;
                    return LimbInput::default();
                }
                // Knocked over or slumped to the floor is a fall too.
                let watched = self.trunk_on_floor() && self.fall.landing_watch > 0.0;
                if (tipped && low) || floored && (moving || telem.torso_up_dot < 0.45) || watched {
                    self.fall.lying_time += dt;
                    if self.fall.lying_time > 0.03 {
                        self.fall.impact_speed = (-com_vel.y).max(0.0);
                        self.hit_the_ground();
                        return LimbInput::default();
                    }
                } else {
                    self.fall.lying_time = 0.0;
                }
                self.run_out(input)
            }
            FallPhase::Bracing => {
                self.fall.impact_speed = self.fall.impact_speed.max(-com_vel.y);
                let feet = self.foot_floor_contacts();
                let thrown = self.collisions.thrown;
                if self.off_the_wall(com_vel) {
                    // Off the wall again it stumbles back, and nothing slows it down.
                    self.collisions.staggers(com_vel);
                    self.set_bounce(0.0);
                    self.begin_fall_phase(FallPhase::Recovering);
                    self.begin_recovery();
                    return LimbInput::default();
                }
                if !thrown
                    && !self.fall.toppling
                    && !self.collisions.tripped()
                    && !self.floor_contact_except_shins()
                    && -com_vel.y <= 12.0
                    && self.can_safety_roll(&input, telem, false)
                {
                    self.end_fall();
                    return input;
                }
                let down = if thrown { self.thrown_to_the_floor() } else { self.floor_contact_except_shins() };
                let caught = self.collisions.tripped() || !thrown && self.hands_on_floor();
                let still = caught && self.fall.time > 0.25 && com_vel.norm() < 0.25;
                let stands = telem.torso_up_dot > 0.8 && (feet[0] || feet[1]) && {
                    let lowest = telem.left_foot_pos[1].min(telem.right_foot_pos[1]);
                    telem.pelvis_pos[1] - lowest > STILL_STANDS
                };
                if still && stands && !down {
                    // The hands on what it tripped over have stopped the fall while it was still up.
                    self.end_fall();
                    self.fall.just_saved = true;
                    self.fall.landing_watch = LANDING_WATCH;
                    return input;
                }
                if !thrown && !down && self.can_still_be_saved() && !self.collisions.tripped() {
                    self.leave_the_feet(Landing::Shaky);
                    self.recovery.second_chance = true;
                    return LimbInput::default();
                }
                // Caught on the hands, or over what it tripped on, it slumps.
                // (Leaning on that with the trunk still up, the arms go on working.)
                let leans = self.collisions.tripped() && !thrown && telem.torso_up_dot > STILL_UP && self.fall.time < HANGS_ON[1];
                if down || still || (self.fall.toppling && self.fall.time > TOPPLE_TIME) {
                    if !leans {
                        self.hit_the_ground();
                    }
                } else if (feet[0] || feet[1]) && !self.fall.toppling {
                    // Opening up may have brought the feet round in time.
                    let landing = judge_landing(&self.touchdown());
                    self.leave_the_feet(landing);
                }
                LimbInput::default()
            }
            FallPhase::Recovering => {
                self.fall.impact_speed = self.fall.impact_speed.max(-com_vel.y);
                if !self.collisions.thrown
                    && !self.trunk_on_floor()
                    && !self.is_kneeling()
                    && self.can_safety_roll(&input, telem, false)
                {
                    self.end_fall();
                    return input;
                }
                // Hips against a rail or an edge don't end it while the trunk is upright.
                if self.trunk_on_floor() && telem.torso_up_dot < 0.70 {
                    self.hit_the_ground();
                } else if self.throw().is_some_and(|t| self.fall.time > t.stumbles_for) {
                    self.leave_the_feet(Landing::Lost);
                } else if self.is_kneeling() && !self.collisions.thrown {
                    // Down on a knee the fight is lost: standing up from there takes a get up.
                    self.leave_the_feet(Landing::Lost);
                } else {
                    match self.update_recovery(dt, &input) {
                        // Nobody who is thrown back stays up.
                        Some(true) if self.collisions.thrown => {}
                        Some(true) => {
                            let (runs_on, walks_off) = (self.recovery.runs_on, self.recovery.walks_off);
                            // The fight has taken the place of the trick's landing.
                            self.trick_landing *= self.recovery.landing_left();
                            self.end_fall();
                            self.fall.runs_on = runs_on;
                            self.fall.just_saved = !runs_on;
                            // (One fight straight after the other would go on for seconds.)
                            self.fall.landing_watch = if walks_off { 0.0 } else { LANDING_WATCH };
                            return input;
                        }
                        Some(false) => self.leave_the_feet(Landing::Lost),
                        None => {}
                    }
                }
                LimbInput::default()
            }
            FallPhase::Limp => {
                self.fall.get_up_ready = self.fall.time >= get_up_delay(self.fall.impact_speed);
                if self.fall.get_up_ready && input.get_up {
                    self.start_getting_up();
                }
                LimbInput::default()
            }
            FallPhase::GettingUp => {
                if self.get_up_done(&input) {
                    self.end_fall();
                    return input;
                }
                LimbInput::default()
            }
        }
    }

    /// Moves that put hands or back on the floor on purpose, so they never count as a fall.
    fn in_controlled_ground_move(&self, input: &LimbInput, telem: &PhysicsTelemetry) -> bool {
        let planting_hands = input.wants_hand_plant() && self.fall.air_time < 0.25;
        // Hands that just pushed the body off the floor have thrown it into its trick.
        let off_the_hands =
            self.cartwheel.recent_hand_plant_timer > 0.0 && self.compute_com_state().1.y > -1.5;
        planting_hands
            || off_the_hands
            || (self.cartwheel.active && !self.trunk_on_floor())
            || self.cartwheel.in_takeoff_or_rebound(self.takeoff_drive.remaining > 0.0)
            || self.wall_kick.in_sequence()
            || self.safety_roll.is_active()
            || self.speed_vault_timer > 0.0
            || self.takeoff_drive.remaining > 0.0
            || (self.cartwheel.recent_hand_plant_timer > 0.0
                && telem.torso_up_dot < 0.0
                && telem.angular_speed > 3.0
                && self.fall.air_time <= 0.0
                && !self.trunk_on_floor())
    }

    /// Ballistic look-ahead to touchdown with the current velocity and rotation.
    fn forecast_landing(
        &self,
        com_pos: Vector<Real>,
        com_vel: Vector<Real>,
        tucked: bool,
    ) -> Option<LandingForecast> {
        if com_vel.y > 0.0 {
            return None;
        }
        let g = -self.gravity.y;
        let height_over = |ground: f32| (com_pos.y - ground - TOUCHDOWN_COM_HEIGHT).max(0.0);
        let time_for = |h: f32| (com_vel.y + (com_vel.y * com_vel.y + 2.0 * g * h).sqrt()) / g;
        // Where it lands can be higher or lower than what is underneath now.
        let below = self.sample_surface_y(com_pos.x, com_pos.y, com_pos.z, 12.0);
        let t0 = time_for(height_over(below)).min(1.0);
        let ground =
            self.sample_surface_y(com_pos.x + com_vel.x * t0, com_pos.y, com_pos.z + com_vel.z * t0, 12.0);
        let t = time_for(height_over(ground));

        let pelvis = &self.rigid_body_set[self.part_handle(BodyPart::Pelvis)];
        let spin = *pelvis.angvel();
        Some(LandingForecast {
            time_to_impact: t,
            impact_speed: g * t - com_vel.y,
            up_now: self.fall.tilt.cos(),
            // Past upside down the cosine keeps going round, like the body does.
            // A twisting body wobbles, so its rotation is carried on as a whole too. That guess is
            // the rougher one and has to clear the bar by more.
            up_at_impact: [0.5, 0.75, 1.0]
                .map(|f| {
                    let turned = Rotation::new(spin * (t * f)) * pelvis.position().rotation;
                    (self.fall.tilt + self.fall.tilt_rate * t * f).cos().max((turned * Vector::y()).y - 0.2)
                })
                .into_iter()
                .fold(self.cart_full_comes_round(t).unwrap_or(-1.0), f32::max),
            tucked,
            spin: spin.norm(),
            fall_speed: -com_vel.y,
            experience: self.experience,
        })
    }

    /// Follows how fast the trunk really tilts. Its spin alone doesn't tell: a twist spins the
    /// body without bringing the feet round.
    fn track_tilt(&mut self, dt: f32) {
        let up = |part: BodyPart| {
            self.rigid_body_set[self.part_handle(part)].position().rotation * Vector::y()
        };
        let trunk = (up(BodyPart::Pelvis) + up(BodyPart::Torso)).normalize();
        let tilt = trunk.y.clamp(-1.0, 1.0).acos();
        let rate = (tilt - self.fall.tilt) / dt.max(1e-4);
        self.fall.tilt_rate += (rate - self.fall.tilt_rate) * (dt / 0.03).min(1.0);
        self.fall.tilt = tilt;
    }

    fn part_on_floor(&self, part: BodyPart) -> bool {
        let ch = self.rig.colliders[part as usize];
        self.narrow_phase.contact_pairs_with(ch).any(|pair| {
            pair.has_any_active_contact
                && pair
                    .manifolds
                    .iter()
                    .any(|m| !m.points.is_empty() && m.data.normal.y.abs() > 0.55)
        })
    }

    /// How far the visible feet of a trick are held to the floor `[0, 1]`: as far as they don't run,
    /// and just after a vault.
    pub(crate) fn sole_hold(&self) -> f32 {
        let run = self.visual.foot_lock.run_moment().map_or(0.0, |m| m.weight);
        let landed = if self.fall.crossed { (self.fall.landing_watch / 0.15).min(1.0) } else { 0.0 };
        ((self.visual.sole_hold / 0.3).min(1.0) * (1.0 - run)).max(landed)
    }

    /// How flat a foot this far above the floor is held to it (0 to 1): coming down, for a moment
    /// after a landing, and in the crouch and the push of a trick, when the shin tips over the
    /// foot. A run rolls its feet its own way.
    pub(crate) fn sole_flatness(&self, height: f32) -> f32 {
        if self.fall.phase != FallPhase::None {
            return 0.0;
        }
        let trick = self.sole_hold();
        if self.visual.foot_lock.run_moment().is_some() {
            return trick * smoothstep((0.35 - height) / 0.25);
        }
        let (_, vel) = self.compute_com_state();
        let air_w = smoothstep((self.fall.air_time - 0.12) / 0.16);
        let coming_down = air_w * (-vel.y - 0.5).clamp(0.0, 1.0);
        let landed = (self.fall.landing_watch / 0.15).min(1.0);
        coming_down.max(landed).max(trick) * smoothstep((0.55 - height) / 0.45)
    }

    /// Nobody stops dead on landing at a run. With the stick let go, the legs take the speed out of
    /// the body with a few more, ever shorter strides.
    fn run_out(&self, mut input: LimbInput) -> LimbInput {
        let watch = self.fall.landing_watch;
        if watch <= 0.0 || !self.fall.runs_on || self.fall.vaulted || input.move_dir[0].hypot(input.move_dir[1]) > 0.1 {
            return input;
        }
        let fwd = [-self.facing_yaw.sin(), -self.facing_yaw.cos()];
        let (_, v) = self.compute_com_state();
        let speed = (v.x * fwd[0] + v.z * fwd[1]).max(0.0);
        let share = (watch / LANDING_WATCH) * (speed / FULL_RUN).min(1.0);
        input.move_dir = [fwd[0] * share, -fwd[1] * share];
        input
    }

    pub(crate) fn trunk_on_floor(&self) -> bool {
        [BodyPart::Pelvis, BodyPart::Torso, BodyPart::Head]
            .into_iter()
            .any(|p| self.part_on_floor(p))
    }

    /// Middle of the head above the floor (m).
    fn head_height(&self) -> f32 {
        self.rigid_body_set[self.part_handle(BodyPart::Head)].translation().y - self.fall.floor
    }

    /// A knee is on the floor.
    pub(crate) fn is_kneeling(&self) -> bool {
        [BodyPart::LeftThigh, BodyPart::RightThigh].into_iter().any(|thigh| {
            let knee = self.distal_point(thigh, vector![0.0, -0.21, 0.0]);
            let under = self.sample_surface_y(knee.x, knee.y + 0.2, knee.z, 2.0);
            // (A shin that stands in front of a stack of pallets has its knee over the top.)
            knee.y - under < 0.10 && self.floor_stood_on(under) > under - 0.10
        })
    }

    fn hands_on_floor(&self) -> bool {
        [BodyPart::LeftForearm, BodyPart::RightForearm].into_iter().any(|p| self.part_on_floor(p))
    }

    pub(crate) fn floor_contact_except_shins(&self) -> bool {
        BodyPart::ALL
            .into_iter()
            .filter(|p| !matches!(p, BodyPart::LeftShin | BodyPart::RightShin))
            // Whoever trips lands on knees and hands first, and the arms go on holding the chest off
            // the floor.
            .filter(|p| !self.collisions.tripped() || matches!(p, BodyPart::Torso | BodyPart::Head))
            // In any other fall too the hands come first, and the arms brake the body on its way down.
            .filter(|p| self.collisions.thrown || !matches!(p, BodyPart::LeftForearm | BodyPart::RightForearm))
            .any(|p| self.part_on_floor(p))
    }

    fn begin_fall_phase(&mut self, phase: FallPhase) {
        if self.fall.phase == FallPhase::None {
            // Drop whatever conscious move was running.
            self.takeoff_drive = TakeoffDrive::default();
            self.push = Default::default();
            self.safety_roll.cancel();
            self.speed_vault_timer = 0.0;
            self.vault = Default::default();
            self.landing_crouch = 0.0;
            if phase == FallPhase::Recovering && self.trick_flight {
                self.trick_landing = 1.0;
            }
            if matches!(phase, FallPhase::Limp | FallPhase::GettingUp | FallPhase::Bracing) {
                self.trick_landing = 0.0;
            }
            self.trick_flight = false;
            self.ground_tuck = 0.0;
            self.run_blend = 0.0;
            self.steady_run_time = 0.0;
            self.turn_rate = 0.0;
        }
        if phase.is_down() {
            // Whatever waited for the feet or the floor waits no more, also when a shaky landing ends in a fall.
            self.cartwheel = Default::default();
            self.wall_kick = Default::default();
            self.flip = Default::default();
            self.side_flip = Default::default();
            self.momentum = Default::default();
        }
        self.muscles_aim();
        self.fall.phase = phase;
        self.fall.time = 0.0;
        self.fall.get_up_ready = false;
        self.fall.toppling = false;
        self.fall.start_pose = self.current_joint_pose();
    }

    /// For anything that knocks a body on its feet off balance: a collision, a shove, a trip. Call
    /// it after the knock has changed the velocities. Judges the body as it moves now, like a
    /// landing, and starts the fight for balance or the fall that this calls for. Does nothing
    /// while a fall or a fight is already running. A rough enough knock always costs balance.
    pub fn react_to_knock(&mut self, rough: bool) -> Landing {
        if self.fall.phase != FallPhase::None {
            return Landing::Stable;
        }
        let landing = match judge_landing(&self.touchdown()) {
            Landing::Stable if rough => Landing::Shaky,
            landing => landing,
        };
        if landing != Landing::Stable {
            self.fall.reaction = Reaction::Reach;
            self.fall.impact_speed = 0.0;
            self.leave_the_feet(landing);
        }
        landing
    }

    /// Thrown back by a wall, the body has left it.
    fn off_the_wall(&self, vel: Vector<Real>) -> bool {
        let c = &self.collisions;
        let away = c.hit.map_or(0.0, |h| vel.x * h.normal[0] + vel.z * h.normal[2]);
        !c.staggered && self.throw().is_some_and(|t| away > t.off_at || self.fall.time > t.off_by)
    }

    /// What throws the body back right now, if it is chest high.
    pub(crate) fn throw(&self) -> Option<&'static Throw> {
        let c = &self.collisions;
        (c.thrown && c.by_the_chest).then_some(if c.over_the_top { &BY_A_CRATE } else { &BY_A_WALL })
    }

    /// Thrown back by something that ends below the shoulders.
    pub(crate) fn fell_off_a_crate(&self) -> bool {
        self.throw().is_some() && self.collisions.over_the_top
    }

    /// A hard hit has just begun that nobody stays up from.
    pub(crate) fn thrown_off_the_feet(&mut self) {
        self.fall.reaction = Reaction::Reach;
        self.fall.impact_speed = 0.0;
        self.set_bounce(self.throw().map_or(0.0, |t| t.bounce));
        self.leave_the_feet(Landing::Lost);
    }

    /// Carries on from a landing on the feet that isn't simply stable. A shaky one is fought for.
    /// In a lost one nothing holds the body up: it goes over, reaching for the ground.
    pub(crate) fn leave_the_feet(&mut self, landing: Landing) {
        self.step_landed_speed = self.step_landed_speed.max(self.fall.impact_speed);
        if landing == Landing::Lost {
            self.begin_fall_phase(FallPhase::Bracing);
            self.fall.reaction = Reaction::Reach;
            self.fall.toppling = true;
        } else {
            self.begin_fall_phase(FallPhase::Recovering);
            self.begin_recovery();
        }
    }

    fn hit_the_ground(&mut self) {
        self.step_landed_speed = self.step_landed_speed.max(self.fall.impact_speed);
        self.begin_fall_phase(FallPhase::Limp);
        self.set_limp_contacts(true);
        // The floor has no bounce of its own, and contacts use the average of both.
        // Flesh gives back less of a hard hit, or the whole body jumps up like a ball.
        let hard = if self.by_a_hit() { 0.0 } else { ((self.fall.impact_speed - 4.0) / 2.0).clamp(0.0, 1.0) };
        let bounce = if self.by_a_hit() { 0.80 } else { BOUNCE };
        self.set_body_surface(bounce * (1.0 - 0.56 * hard), 0.75);
        if self.collisions.thrown {
            // Feet that end up under the body slide out from there, and the hips settle on the floor.
            let slide = self.throw().map_or(FEET_SLIDE, |t| t.feet_slide);
            for part in [BodyPart::LeftShin, BodyPart::RightShin] {
                if let Some(c) = self.collider_set.get_mut(self.rig.colliders[part as usize]) {
                    c.set_friction(slide);
                    c.set_friction_combine_rule(CoefficientCombineRule::Min);
                }
            }
        }
    }

    fn start_getting_up(&mut self) {
        self.start_get_up();
        self.collisions.thrown = false;
        self.begin_fall_phase(FallPhase::GettingUp);
        self.set_limp_contacts(false);
        self.set_body_surface(0.0, 1.1);
    }

    pub(crate) fn end_fall(&mut self) {
        self.collisions.thrown = false;
        self.muscles_aim();
        self.set_body_surface(0.0, 1.1);
        // Nor does a jump that waited for the feet still follow, once the body has caught itself.
        self.cartwheel.drop_the_jump();
        self.fall = FallState::default();
        self.prev_pose = None;
        self.prev_feet_grounded = true;
        self.air_momentum_latched = false;
        self.foot_push_cooldown = 0.25;
    }

    /// A limp body gets its self-collision from the solver, which moves both
    /// sides and respects the floor.
    fn set_limp_contacts(&mut self, limp: bool) {
        let j = &self.rig.joints;
        for jh in [j.neck, j.l_knee, j.r_knee] {
            if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                j.data.set_contacts_enabled(!limp);
            }
        }
        // Upper arms and pelvis overlap their neighbours by design, so they stay out of this.
        for part in [
            BodyPart::Torso,
            BodyPart::Head,
            BodyPart::LeftForearm,
            BodyPart::RightForearm,
            BodyPart::LeftThigh,
            BodyPart::RightThigh,
            BodyPart::LeftShin,
            BodyPart::RightShin,
        ] {
            if let Some(col) = self.collider_set.get_mut(self.rig.colliders[part as usize]) {
                let limb = if limp { Group::GROUP_3 } else { Group::empty() };
                col.set_collision_groups(InteractionGroups::new(
                    Group::GROUP_1 | limb,
                    Group::ALL ^ Group::GROUP_1,
                ));
            }
        }
    }

    fn set_body_surface(&mut self, restitution: f32, friction: f32) {
        for &ch in &self.rig.colliders {
            if let Some(col) = self.collider_set.get_mut(ch) {
                col.set_restitution(restitution);
                col.set_friction(friction);
                col.set_friction_combine_rule(CoefficientCombineRule::Average);
            }
        }
    }

    pub(crate) fn current_joint_pose(&self) -> JointPose {
        let a = self.measure_joint_angles();
        JointPose {
            spine: a.spine,
            neck: a.neck,
            shoulder: [a.l_shoulder, a.r_shoulder],
            elbow: [a.l_elbow_x, a.r_elbow_x],
            hip: [a.l_hip, a.r_hip],
            knee: [a.l_knee_x, a.r_knee_x],
        }
    }

    /// Joint motors and forces for one substep of a fall. Replaces `apply_limb_controls`.
    pub(crate) fn apply_fall_controls(&mut self, dt: f32, held: &LimbInput) {
        // Nothing about a fall is familiar: what the player sees is the simulated body.
        self.posture_authority.step(dt, 0.0, [1.0; 2]);
        self.ground_assist_force = [0.0; 3];
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            rb.reset_forces(false);
            rb.reset_torques(false);
        }
        match self.fall.phase {
            FallPhase::Bracing => self.apply_bracing(),
            FallPhase::Recovering => self.apply_recovery(dt, held),
            FallPhase::Limp => self.apply_limp(),
            // The recording poses the bodies after the solver (`step_get_up`).
            FallPhase::GettingUp => return,
            FallPhase::None => {}
        }
        if self.fall.phase != FallPhase::Limp {
            self.apply_self_collision_repulsion();
        }
    }

    /// Thrown back by something hard, the body goes over backwards with the hands reaching for the
    /// floor behind it. Only its joints work here: what carries it back are the contacts with what
    /// it hit and with the floor.
    fn apply_thrown(&mut self) {
        let time = self.fall.time;
        let c = &self.collisions;
        let throw = self.throw();
        let shoves = throw.filter(|_| !c.staggered);
        let works = match throw {
            Some(t) if c.staggered => t.goes_down,
            Some(t) => t.struck,
            None => FOLDS.to(PUSHES, (time - PUSHES_FROM) / PUSHES_OVER).to(GOES_OVER, (time - GOES_OVER_FROM) / 0.15),
        };
        // 1 when the left leg was in front.
        let left = (self.fall.start_pose.hip[0][0] - self.fall.start_pose.hip[1][0]).signum();
        let trunk = self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation;
        let (up, ahead) = (trunk * Vector::y(), trunk * -Vector::z());
        let tips_back = -(up.x * ahead.x + up.z * ahead.z).clamp(-1.0, 1.0);
        let hip = works.hip + works.sits * tips_back;
        let mut pose = JointPose {
            spine: [works.spine, 0.0, 0.0],
            hip: [[hip + works.ahead * left, 0.0, -0.15], [hip - works.ahead * left, 0.0, 0.15]],
            knee: [1.0, -1.0].map(|side| (-works.knee - works.front * left * side).min(0.0)),
            ..self.reaching_pose()
        };
        if let Some(t) = throw {
            pose.shoulder = pose.shoulder.map(|[x, y, z]| [x - t.hands_back, y, z]);
            pose.neck = t.chin.map_or(pose.neck, |x| [x, 0.0, 0.0]);
        }
        if let Some(t) = shoves {
            pose.shoulder = [-1.0, 1.0].map(|side: f32| aim_arm(vector![0.2 * side, t.shoves_up, -1.0].normalize()));
            pose.elbow = [t.elbows; 2];
        }
        let arms = shoves.map_or(throw.map_or(REACH, |t| t.reach), |t| t.shove);
        self.drive_joints(&pose, &Tone { trunk: works.trunk, neck: STIFF_NECK, arms, legs: works.legs });
        // Calf against thigh stops a knee softly, well before the joint does.
        let a = self.measure_joint_angles();
        for (jh, knee) in [(self.rig.joints.l_knee, a.l_knee_x), (self.rig.joints.r_knee, a.r_knee_x)] {
            if knee < -2.0 {
                if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                    j.data.set_motor(JointAxis::AngX, -2.0, 0.0, 6000.0, 120.0);
                }
            }
        }
        self.keep_limbs_bent();
    }

    /// An arm or a leg that locks straight between the body and the floor would be a strut.
    fn keep_limbs_bent(&mut self) {
        let Some([elbow, knee]) = self.throw().and_then(|t| t.soft_stops) else { return };
        let a = self.measure_joint_angles();
        let j = &self.rig.joints;
        let limbs = [(j.l_elbow, a.l_elbow_x, elbow, 1.0), (j.r_elbow, a.r_elbow_x, elbow, 1.0), (j.l_knee, a.l_knee_x, knee, -1.0), (j.r_knee, a.r_knee_x, knee, -1.0)];
        for (jh, angle, [bend, k, d], way) in limbs {
            if angle * way < bend {
                if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                    j.data.set_motor(JointAxis::AngX, bend * way, 0.0, k, d);
                }
            }
        }
    }

    /// The trunk or the head has reached the floor (not just the thing that was hit).
    fn thrown_to_the_floor(&self) -> bool {
        let low = |p: &BodyPart| self.rigid_body_set[self.part_handle(*p)].translation().y < self.fall.floor + 0.45;
        [BodyPart::Pelvis, BodyPart::Torso, BodyPart::Head].iter().any(|p| low(p) && self.part_on_floor(*p))
    }

    fn apply_bracing(&mut self) {
        if self.collisions.thrown {
            return self.apply_thrown();
        }
        // Hands that land first slide along with the body instead of staying behind it.
        if self.collisions.tripped() {
            for part in [BodyPart::LeftForearm, BodyPart::RightForearm] {
                if let Some(c) = self.collider_set.get_mut(self.rig.colliders[part as usize]) {
                    c.set_friction(0.1);
                    c.set_friction_combine_rule(CoefficientCombineRule::Min);
                }
            }
        }
        let t = self.fall.time;
        let react = match self.fall.reaction {
            // Fling everything open.
            Reaction::CancelFlip => JointPose::symmetric(0.18, 0.25, 0.55, 1.15, 0.45, 0.30, 0.30, -0.55),
            Reaction::Stall => self.fall.start_pose,
            Reaction::Reach => self.reaching_pose(),
        };
        let reach = self.reaching_pose();
        let mut pose = react.lerp(&reach, smoothstep((t - REACTION_TIME) / 0.06));
        pose.neck = self.keeps_head_off(pose.neck);
        self.drive_joints(
            &pose,
            &Tone {
                trunk: [900.0, 60.0],
                neck: [700.0, 52.0],
                arms: [2600.0, 100.0],
                legs: [700.0, 53.0],
            },
        );
        let hands_down = self.hands_on_floor();
        self.throw_arms(&pose);
        if self.fall.toppling || hands_down {
            // Going over the feet the legs buckle, so the body folds down instead of pivoting like
            // a plank. As long as it still comes upright they hold it.
            if self.fall.toppling {
                pose.knee = [if self.comes_upright() { KNEES_HOLD } else { KNEES_BUCKLE }; 2];
            }
            // Head down the legs don't carry: they would leave the body standing on its head. The arms
            // always do, once the hands are down.
            let tires = if self.collisions.tripped() { smoothstep((t - HANGS_ON[0]) / 0.6) } else { 0.0 };
            let holds = 1.0 - self.upside_down();
            self.muscles_carry(&pose, [hands_down.then_some(1.0 - 0.9 * tires), Some(holds)]);
        }
    }

    /// Throws the arms out with all that the shoulders can do. (The other motors only know the upper arm, and
    /// are slow with a whole straight one.)
    fn throw_arms(&mut self, pose: &JointPose) {
        let [fast, fastest, brake, shoulder, elbow] = ARMS_REACH;
        let trunk = self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation.inverse();
        let j = &self.rig.joints;
        let arms = [(j.l_shoulder, j.l_elbow, BodyPart::LeftUpperArm), (j.r_shoulder, j.r_elbow, BodyPart::RightUpperArm)];
        for (side, (joint, hinge, part)) in arms.into_iter().enumerate() {
            let now = trunk * self.rigid_body_set[self.part_handle(part)].position().rotation;
            let [x, y, z] = pose.shoulder[side];
            let left = (Rotation::from_euler_angles(x, y, z) * now.inverse()).scaled_axis();
            let w = (left * fast).cap_magnitude(fastest);
            if let Some(j) = self.impulse_joint_set.get_mut(joint) {
                for (axis, w) in [(JointAxis::AngX, w.x), (JointAxis::AngY, w.y), (JointAxis::AngZ, w.z)] {
                    j.data.set_motor_model(axis, MotorModel::ForceBased);
                    j.data.set_motor(axis, 0.0, w, 0.0, brake);
                    j.data.set_motor_max_force(axis, shoulder);
                }
            }
            if let Some(j) = self.impulse_joint_set.get_mut(hinge) {
                j.data.set_motor_model(JointAxis::AngX, MotorModel::ForceBased);
                j.data.set_motor(JointAxis::AngX, pose.elbow[side], 0.0, 0.5 * brake * fast, 0.5 * brake);
                j.data.set_motor_max_force(JointAxis::AngX, elbow);
            }
        }
    }

    /// The feet are on the floor and the body still turns up over them.
    fn comes_upright(&self) -> bool {
        self.fall.tilt_rate < -0.4 && self.fall.tilt < 1.7
    }

    /// A body that seemed lost at touchdown has come up over its feet after all, so it fights on.
    fn can_still_be_saved(&self) -> bool {
        let t = self.touchdown();
        self.fall.toppling
            && self.fall.time > 0.05
            && self.fall.tilt < SAVED_WITHIN
            && self.fall.tilt_rate < 0.3
            && self.stands_high()
            && judge_landing(&t) != Landing::Lost
    }

    /// The hips are as high above the lower foot as those of somebody who stands.
    fn stands_high(&self) -> bool {
        let hips = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].translation().y;
        hips - self.sole(0).y.min(self.sole(1).y) > STILL_STANDS + 0.10
    }

    /// Eyes on the ground, arms and legs thrown at it along the fall.
    pub(crate) fn reaching_pose(&self) -> JointPose {
        let torso = &self.rigid_body_set[self.part_handle(BodyPart::Torso)];
        let rot = torso.position().rotation;
        let v = *torso.linvel();
        let down = (vector![v.x * 0.10, -1.0, v.z * 0.10]).normalize();
        // After a trip the hands go farther ahead, where the chest is going to land.
        // So do those of a body that goes over its feet, and they come out to the sides.
        let topples = self.fall.toppling && !self.collisions.thrown;
        let ahead = if self.collisions.tripped() || topples { REACHES_AHEAD } else { 0.10 };
        let wide = if topples { 0.30 + 0.45 * (rot * Vector::y()).y.max(0.0) + 0.5 * smoothstep((rot * Vector::z()).dot(&v) / 1.5) } else { 0.30 };
        let hands = rot.inverse() * vector![v.x * ahead, -1.0, v.z * ahead].normalize();
        let local_down = rot.inverse() * down;
        let up = local_down.y; // > 0 when the head points down
        let chest_down = -local_down.z; // > 0 when falling on the front

        // Arms come up overhead by the front, also from behind the back.
        let now = self.measure_joint_angles();
        let arm = |side: f32| {
            // Hands land a bit wider than the shoulders.
            let d = (hands + vector![side * wide, 0.0, 0.0]).normalize();
            let mut a = aim_arm(d);
            let lim = &self.joint_limits;
            let (lx, lz) = if side < 0.0 {
                (lim.l_shoulder_x, lim.l_shoulder_z)
            } else {
                (lim.r_shoulder_x, lim.r_shoulder_z)
            };
            a[0] = a[0].clamp(lx[0], lx[1]);
            a[2] = a[2].clamp(lz[0], lz[1]);
            let x = if side < 0.0 { now.l_shoulder[0] } else { now.r_shoulder[0] };
            a[0] = a[0].min((x + BY_THE_FRONT).max(0.0));
            a
        };
        // The feet reach for the ground too, as far as the hips go: straight down when it comes
        // feet first, in under the body when falling on the front, planted behind on the back.
        let feet_first = smoothstep((-up + 0.1) / 0.7);
        let lim = &self.joint_limits;
        let leg = |side: f32| {
            let lz = if side < 0.0 { lim.l_hip_z } else { lim.r_hip_z };
            let d = vector![local_down.x, local_down.y.min(-0.25), local_down.z];
            let a = aim_arm((d + vector![side * 0.22, 0.0, 0.0]).normalize());
            // One leg leads.
            [(a[0] + 0.12 * side).clamp(-0.45, 1.25), 0.0, a[2].clamp(lz[0], lz[1])]
        };
        let knee = -0.55 + 0.25 * feet_first - 0.75 * (-chest_down).max(0.0);
        // Eyes on the spot where the body will hit.
        let (mut gaze, trunk_turn) = self.look_at_ground(local_down);
        // Thrown headlong, it stops short of the neck's limit: the head is about to hit something.
        if self.collisions.since_hit < 5.0 {
            gaze[0] = gaze[0].clamp(lim.neck_x[0] + NECK_SPARE, lim.neck_x[1] - NECK_SPARE);
        }
        JointPose {
            spine: [-0.10 - 0.25 * (-chest_down).max(0.0), trunk_turn, 0.0],
            neck: gaze,
            shoulder: [arm(-1.0), arm(1.0)],
            elbow: [0.30, 0.36],
            hip: [leg(-1.0), leg(1.0)],
            knee: [knee - 0.12, knee + 0.12],
        }
    }

    /// Neck angles that point the face at the ground below, and how far the trunk turns along
    /// when it lies behind the back.
    fn look_at_ground(&self, local_down: Vector<Real>) -> ([f32; 3], f32) {
        // A little ahead of straight down, where the body is going to land.
        let d = local_down;
        let lim = &self.joint_limits;
        // Over the shoulder that is already closer to the ground.
        let side = if d.x > 0.02 { -1.0 } else { 1.0 };
        let level = (d.x * d.x + d.z * d.z).sqrt();
        // Behind the back the head turns as far as it goes. Looking down past the own feet it
        // needs no turn at all.
        let behind = smoothstep((d.z + 0.1) / 0.5) * smoothstep(level / 0.5);
        let sideways = (-d.x).atan2((-d.z).max(0.2)) * (1.0 - behind);
        let yaw = (sideways + side * 1.15 * behind).clamp(lim.neck_y[0], lim.neck_y[1]);
        let pitch = d.y.clamp(-1.0, 1.0).asin().clamp(lim.neck_x[0], lim.neck_x[1]);
        ([pitch, yaw, 0.0], side * 0.45 * behind)
    }

    /// The neck keeps the head away from the floor while that is close: up from lying on the front, chin
    /// on the chest over the back, and off the shoulder it falls on.
    fn keeps_head_off(&self, neck: [f32; 3]) -> [f32; 3] {
        let torso = self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation;
        let near = smoothstep((HEAD_NEAR_FLOOR - self.head_height()) / 0.4);
        let up = torso.inverse() * Vector::y();
        let away = vector![up.x, up.z].cap_magnitude(1.0) * 0.45;
        let lim = &self.joint_limits;
        let off = [away.y.asin().clamp(lim.neck_x[0] + 0.05, lim.neck_x[1] - 0.05), 0.0, (-away.x).asin().clamp(lim.neck_z[0] + 0.05, lim.neck_z[1] - 0.05)];
        let mut n: [f32; 3] = std::array::from_fn(|i| neck[i] + (off[i] - neck[i]) * near);
        n[0] += (CHIN_IN.max(lim.neck_x[0] + 0.05) - n[0]) * near * self.upside_down();
        n
    }

    /// How far the trunk hangs head down (0 to 1).
    fn upside_down(&self) -> f32 {
        let torso = self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation;
        smoothstep((-(torso * Vector::y()).y - 0.4) / 0.3)
    }

    fn apply_limp(&mut self) {
        // Muscles give way over the first moments on the floor: the arms take the weight, the neck holds
        // the head off it, and the legs are laid down.
        let t = self.fall.time;
        let fade = |tau: f32| (-t / tau).exp();
        let thrown = self.collisions.thrown;
        let limp = self.throw().map_or(if thrown { LIMP_AND_THROWN } else { LIMP }, |t| t.limp);
        let (body, arms) = (fade(limp.trunk_fades), fade(limp.arms_fade));
        let chin = self.throw().and_then(|t| t.chin).unwrap_or(-0.05);
        let relaxed = JointPose::symmetric(-0.12, chin, 0.25, limp.arms_out, 0.45, 0.25, 0.14, -0.40);
        let mut pose = self.fall.start_pose.lerp(&relaxed, smoothstep(t / 0.5));
        let mix = |rest: f32, tense: f32, f: f32| rest + (tense - rest) * f;
        let mut tone = Tone {
            trunk: [mix(26.0, 700.0, body), mix(7.0, 55.0, body)],
            neck: [mix(60.0, 700.0, body), mix(11.0, 52.0, body)],
            arms: [mix(limp.arms_hold, 900.0, arms), mix(limp.arms_drag, 60.0, arms)],
            legs: [mix(1.0, 500.0, body), mix(1.0, 46.0, body)],
        };
        if !thrown {
            // The hands go on pushing at the floor until the trunk is down.
            let push = 1.0 - smoothstep((t - 0.06) / 0.25);
            pose.shoulder = pose.lerp(&self.reaching_pose(), push).shoulder;
            for elbow in &mut pose.elbow {
                *elbow += (ELBOWS_GIVE - *elbow) * push;
            }
            pose.neck = self.keeps_head_off(pose.neck);
            tone.neck = [mix(60.0, 600.0, fade(0.5)), mix(11.0, 60.0, fade(0.5))];
        }
        self.drive_joints(&pose, &tone);
        if !thrown {
            // (One that hangs head down is let go: legs and back that hold on would leave it standing
            // on its head instead of falling over.)
            let holds = 1.0 - self.upside_down();
            self.muscles_carry(&pose, [Some(fade(ARMS_LET_GO)), Some(fade(LEGS_LET_GO) * holds)]);
            self.back_carries(fade(BACK_LETS_GO) * holds);
        }
        self.push_off_joint_stops();
        self.keep_limbs_bent();

        // Bounces die out and the body comes to rest.
        // (One that comes to rest curled up on its neck topples over first.)
        let hips = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].translation().y - self.fall.floor;
        let topples = if thrown || t > 1.4 { 0.0 } else { smoothstep((hips - 0.2) / 0.1) };
        let settle = smoothstep((t - 0.50) / 0.6) * (1.0 - topples);
        // Later the limbs come to a full stop instead of trembling on the floor.
        let still = smoothstep((t - 1.1) / 0.9) * (1.0 - topples);
        if settle > 0.5 {
            self.set_body_surface(0.0, 0.9);
        }
        // (An arm left standing in the air is laid down at once. It must not sink in slow motion later.)
        let raised = if thrown { [false; 2] } else { self.lay_arms_down(smoothstep((t - 0.3) / 0.4)) };
        let moved = if thrown { [false; 2] } else { self.lay_arms_beside(smoothstep((t - 0.15) / 0.35) * (1.0 - smoothstep((t - 1.6) / 0.4))) };
        let raised = [0, 1].map(|i| raised[i] || moved[i]);
        let arms_of = [[BodyPart::LeftUpperArm, BodyPart::LeftForearm], [BodyPart::RightUpperArm, BodyPart::RightForearm]].map(|arm| arm.map(|p| self.part_handle(p)));
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            let m = rb.mass();
            let (v, w) = (*rb.linvel(), *rb.angvel());
            let falls = (0..2).any(|i| raised[i] && arms_of[i].contains(&h));
            let (settle, still) = if falls { (0.0, 0.0) } else { (settle, still) };
            rb.add_force(-v * (m * (3.0 * settle + 12.0 * still)), true);
            rb.set_angvel(w * (1.0 - 0.035 * settle - 0.12 * still), true);
        }
    }

    /// Lays down an arm that stands in the air: the shoulder and the elbow tip it over, out to its side or in front
    /// of the chest. Tells which arms do.
    fn lay_arms_down(&mut self, strength: f32) -> [bool; 2] {
        let torso = self.part_handle(BodyPart::Torso);
        let turned = self.rigid_body_set[torso].position().rotation;
        let (out, chest) = (turned * Vector::x(), turned * -Vector::z());
        let arms = [(BodyPart::LeftUpperArm, BodyPart::LeftForearm, -1.0), (BodyPart::RightUpperArm, BodyPart::RightForearm, 1.0)];
        arms.map(|(upper, fore, side)| {
            let (upper, fore) = (self.part_handle(upper), self.part_handle(fore));
            let hand = self.rigid_body_set[fore].position().rotation * -Vector::y();
            let arm = self.rigid_body_set[upper].position().rotation * -Vector::y();
            // (Not behind the back, where the shoulder doesn't go.)
            let to = out * ((0.5 + 2.0 * chest.y.abs()) * side) + chest * 2.0;
            let way = |d: Vector<Real>| vector![d.x + to.x, 0.0, d.z + to.z].try_normalize(1e-3).unwrap_or(Vector::x());
            let [on_shoulder, on_elbow] = LAID_DOWN.map(|most| most * strength);
            let mut raised = false;
            for (points, parent, child, most) in [(arm, torso, upper, on_shoulder), (hand, upper, fore, on_elbow)] {
                if points.y > STANDS_UP {
                    let tips = Vector::y().cross(&way(points)) * most;
                    self.rigid_body_set[child].add_torque(tips, true);
                    self.rigid_body_set[parent].add_torque(-tips, true);
                    raised = true;
                }
            }
            raised
        })
    }

    /// How much the trunk lies on its back (0 to 1).
    pub(crate) fn lies_on_the_back(&self) -> f32 {
        let turned = self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation;
        let (chest, up) = ((turned * -Vector::z()).y, (turned * Vector::y()).y);
        smoothstep((chest - 0.65) / 0.2) * (1.0 - smoothstep((up.abs() - 0.6) / 0.2))
    }

    /// On the back the arms come down to the sides of the body, out from under it or from overhead, along the floor.
    /// Tells which arms are still on their way.
    fn lay_arms_beside(&mut self, strength: f32) -> [bool; 2] {
        let torso = self.part_handle(BodyPart::Torso);
        let turned = self.rigid_body_set[torso].position().rotation;
        let (out, up) = (turned * Vector::x(), turned * Vector::y());
        let lies = strength * self.lies_on_the_back();
        if lies <= 0.0 {
            return [false; 2];
        }
        let [beside, fastest, brake, most] = BESIDE;
        let arms = [(BodyPart::LeftUpperArm, BodyPart::LeftForearm, -1.0), (BodyPart::RightUpperArm, BodyPart::RightForearm, 1.0)];
        arms.map(|(upper, fore, side)| {
            let (upper, fore) = (self.part_handle(upper), self.part_handle(fore));
            // Where the arm points along the floor, from the feet (0) out to the side.
            let points = self.rigid_body_set[upper].position().rotation * -Vector::y();
            let mut at = (points.dot(&out) * side).atan2(-points.dot(&up));
            if at < -2.4 {
                at += 2.0 * std::f32::consts::PI;
            }
            let left = beside - at;
            let axis = out.cross(&up) * side;
            let w = (left * 6.0).clamp(-fastest, fastest);
            let turns = (self.rigid_body_set[upper].angvel() - self.rigid_body_set[torso].angvel()).dot(&axis);
            let push = ((w - turns) * brake).clamp(-most, most) * lies;
            self.rigid_body_set[upper].add_torque(axis * push, true);
            self.rigid_body_set[torso].add_torque(-axis * push, true);
            // (It slides out from under the body.)
            let moves = left.abs() > 0.12 && lies > 0.1;
            for part in [upper, fore] {
                for &c in self.rigid_body_set[part].colliders() {
                    if let Some(c) = self.collider_set.get_mut(c).filter(|_| moves) {
                        c.set_friction(SLIDES);
                        c.set_friction_combine_rule(CoefficientCombineRule::Min);
                    }
                }
            }
            moves
        })
    }

    /// Joint motors that push back just inside the anatomical limits. They act on parent and child
    /// alike, so a limp limb rolls the body over instead of hanging in the air at its limit. The
    /// hard limits in `physics.rs` move only the child, which makes a lying body creep and tremble.
    fn push_off_joint_stops(&mut self) {
        const MARGIN: f32 = 0.10;
        let l = self.joint_limits;
        // Relaxed hips fall open and turn out farther than trained ones move by themselves.
        // Without that a leg lying at its limit would hold itself up in the air.
        let loose = |lim: [f32; 2], extra: f32| {
            if lim[1] > -lim[0] { [lim[0], lim[1] + extra] } else { [lim[0] - extra, lim[1]] }
        };
        let turn = |lim: [f32; 2]| [lim[0] - 0.45, lim[1] + 0.45];
        let j = &self.rig.joints;
        let joints = [
            (j.spine, BodyPart::Pelvis, BodyPart::Torso, [l.spine_x, l.spine_y, l.spine_z]),
            (j.neck, BodyPart::Torso, BodyPart::Head, [l.neck_x, l.neck_y, l.neck_z]),
            (j.l_hip, BodyPart::Pelvis, BodyPart::LeftThigh, [l.l_hip_x, turn(l.l_hip_y), loose(l.l_hip_z, 0.45)]),
            (j.r_hip, BodyPart::Pelvis, BodyPart::RightThigh, [l.r_hip_x, turn(l.r_hip_y), loose(l.r_hip_z, 0.45)]),
        ];
        for (joint, parent, child, lim) in joints {
            let rp = self.rigid_body_set[self.part_handle(parent)].position().rotation;
            let q_rel =
                rp.inverse() * self.rigid_body_set[self.part_handle(child)].position().rotation;
            let (x, y, z) = q_rel.euler_angles();
            let inside = |v: f32, lim: [f32; 2]| v.clamp(lim[0] + MARGIN, lim[1] - MARGIN);
            let inner =
                Rotation::from_euler_angles(inside(x, lim[0]), inside(y, lim[1]), inside(z, lim[2]));
            let err = (inner * q_rel.inverse()).scaled_axis();
            if err.norm() > 1e-3 {
                // Thrown headlong by an obstacle, the neck has to hold the weight of the whole body.
                let hold =
                    if child == BodyPart::Head && self.collisions.since_hit < 5.0 { [200000.0, 1500.0] } else { [3000.0, 120.0] };
                self.set_rotation_motor(joint, err, hold);
            }
        }

        // Shoulders: an arm can lie in any direction except far behind the back or across the
        // chest. The Euler box of the trick poses has corners where a limp arm would get stuck.
        let torso_inv =
            self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation.inverse();
        for (joint, arm, out) in [
            (self.rig.joints.l_shoulder, BodyPart::LeftUpperArm, -1.0),
            (self.rig.joints.r_shoulder, BodyPart::RightUpperArm, 1.0),
        ] {
            let rot = self.rigid_body_set[self.part_handle(arm)].position().rotation;
            let dir = torso_inv * (rot * -Vector::y());
            let inner = vector![out * (dir.x * out).max(-0.65), dir.y, dir.z.min(0.75)];
            if (inner - dir).norm() > 1e-3 {
                if let Some(q) = Rotation::rotation_between(&dir, &inner) {
                    self.set_rotation_motor(joint, q.scaled_axis(), [420.0, 38.0]);
                }
            }
        }
    }

    /// Arms and legs that carry the weight of the falling body: real torques (N m) with a limit, like
    /// muscles have, in place of motors that only know the limb itself. They yield under the load and
    /// brake it. `strength` is what is left of them.
    fn muscles_carry(&mut self, pose: &JointPose, strength: [Option<f32>; 2]) {
        let j = &self.rig.joints;
        let hinges = [(j.l_elbow, pose.elbow[0], 0), (j.r_elbow, pose.elbow[1], 0), (j.l_knee, pose.knee[0], 1), (j.r_knee, pose.knee[1], 1)];
        for (jh, x, leg) in hinges {
            let [k, d, most] = [ELBOW, KNEE][leg];
            let Some(strength) = strength[leg] else { continue };
            if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                j.data.set_motor_model(JointAxis::AngX, MotorModel::ForceBased);
                j.data.set_motor(JointAxis::AngX, x, 0.0, k * strength, d * strength + 0.3);
                j.data.set_motor_max_force(JointAxis::AngX, most * strength + 1.0);
            }
        }
        let torso_inv = self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation.inverse();
        let pelvis_inv = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation.inverse();
        for (jh, limb, parent, euler, [k, d, most], strength) in [
            (self.rig.joints.l_shoulder, BodyPart::LeftUpperArm, torso_inv, pose.shoulder[0], SHOULDER, strength[0]),
            (self.rig.joints.r_shoulder, BodyPart::RightUpperArm, torso_inv, pose.shoulder[1], SHOULDER, strength[0]),
            (self.rig.joints.l_hip, BodyPart::LeftThigh, pelvis_inv, pose.hip[0], HIP, strength[1]),
            (self.rig.joints.r_hip, BodyPart::RightThigh, pelvis_inv, pose.hip[1], HIP, strength[1]),
        ] {
            let Some(strength) = strength else { continue };
            let q_rel = parent * self.rigid_body_set[self.part_handle(limb)].position().rotation;
            let err = (Rotation::from_euler_angles(euler[0], euler[1], euler[2]) * q_rel.inverse()).scaled_axis();
            let w = (err * (k / d)).cap_magnitude(12.0);
            if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                for (axis, wi) in [(JointAxis::AngX, w.x), (JointAxis::AngY, w.y), (JointAxis::AngZ, w.z)] {
                    j.data.set_motor_model(axis, MotorModel::ForceBased);
                    j.data.set_motor(axis, 0.0, wi * strength, 0.0, d * strength + 0.5);
                    j.data.set_motor_max_force(axis, most * strength + 1.0);
                }
            }
        }
    }

    /// The same for the back, which would fold double under a body that comes down head first.
    fn back_carries(&mut self, strength: f32) {
        let [k, d, most] = BACK.map(|x| x * strength);
        if let Some(j) = self.impulse_joint_set.get_mut(self.rig.joints.spine) {
            for (axis, x) in [(JointAxis::AngX, -0.12), (JointAxis::AngY, 0.0), (JointAxis::AngZ, 0.0)] {
                j.data.set_motor_model(axis, MotorModel::ForceBased);
                j.data.set_motor(axis, x, 0.0, k, d + 1.0);
                j.data.set_motor_max_force(axis, most + 2.0);
            }
        }
    }

    /// Back to motors that aim limbs without regard to loads.
    fn muscles_aim(&mut self) {
        let j = &self.rig.joints;
        for jh in [j.spine, j.l_elbow, j.r_elbow, j.l_knee, j.r_knee, j.l_shoulder, j.r_shoulder, j.l_hip, j.r_hip] {
            if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                for axis in [JointAxis::AngX, JointAxis::AngY, JointAxis::AngZ] {
                    j.data.set_motor_model(axis, MotorModel::AccelerationBased);
                    j.data.set_motor_max_force(axis, Real::MAX);
                }
            }
        }
    }

    /// Drives a spherical joint along its full 3D rotation error (in the parent's frame).
    fn set_rotation_motor(&mut self, joint: ImpulseJointHandle, err: Vector<Real>, [k, d]: [f32; 2]) {
        let w = (err * (k / d)).cap_magnitude(24.0);
        if let Some(j) = self.impulse_joint_set.get_mut(joint) {
            for (axis, wi) in [
                (JointAxis::AngX, w.x),
                (JointAxis::AngY, w.y),
                (JointAxis::AngZ, w.z),
            ] {
                j.data.set_motor(axis, 0.0, wi, 0.0, d);
                // (An arm or leg may have been driven by `muscles_carry` just before.)
                j.data.set_motor_model(axis, MotorModel::AccelerationBased);
                j.data.set_motor_max_force(axis, Real::MAX);
            }
        }
    }

    pub(crate) fn drive_joints(&mut self, pose: &JointPose, tone: &Tone) {
        let pose = self.edit_fall_aim(pose);
        // Spherical position motors compare 2*asin(q.imag) per axis (see physics.rs).
        let per_axis = |e: [f32; 3]| {
            let q = Rotation::from_euler_angles(e[0], e[1], e[2]);
            let im = if q.w < 0.0 { -q.imag() } else { q.imag() };
            [im.x, im.y, im.z].map(|c| 2.0 * c.clamp(-1.0, 1.0).asin())
        };
        let axes = [JointAxis::AngX, JointAxis::AngY, JointAxis::AngZ];
        let tense = self.collisions.tense();
        // Whoever is thrown to the floor by an obstacle tenses the neck, or the first knock of the
        // head would whip it past its limit.
        let thrown = self.collisions.since_hit < 5.0 && matches!(self.fall.phase, FallPhase::Limp | FallPhase::Bracing);
        let neck = if thrown { STIFF_NECK } else { tone.neck };
        let joints = [
            (self.rig.joints.spine, pose.spine, tone.trunk),
            (self.rig.joints.neck, pose.neck, neck),
            (self.rig.joints.l_hip, pose.hip[0], tone.legs),
            (self.rig.joints.r_hip, pose.hip[1], tone.legs),
        ];
        for (jh, euler, [k, d]) in joints {
            let (k, d) = (k * tense, d * tense.sqrt());
            if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                for (axis, x) in axes.into_iter().zip(per_axis(euler)) {
                    j.data.set_motor(axis, x, 0.0, k, d);
                }
            }
        }

        // Shoulders use the full 3D rotation error, because the per-axis position motors spiral
        // with the arms overhead (see the ARMS UP notes in physics.rs).
        let torso_inv = self.rigid_body_set[self.part_handle(BodyPart::Torso)]
            .position()
            .rotation
            .inverse();
        for (jh, uarm, euler) in [
            (self.rig.joints.l_shoulder, BodyPart::LeftUpperArm, pose.shoulder[0]),
            (self.rig.joints.r_shoulder, BodyPart::RightUpperArm, pose.shoulder[1]),
        ] {
            let q_rel = torso_inv * self.rigid_body_set[self.part_handle(uarm)].position().rotation;
            let err = (Rotation::from_euler_angles(euler[0], euler[1], euler[2]) * q_rel.inverse())
                .scaled_axis();
            self.set_rotation_motor(jh, err, tone.arms);
        }

        for (jh, x, [k, d]) in [
            (self.rig.joints.l_elbow, pose.elbow[0], tone.arms),
            (self.rig.joints.r_elbow, pose.elbow[1], tone.arms),
            (self.rig.joints.l_knee, pose.knee[0], tone.legs),
            (self.rig.joints.r_knee, pose.knee[1], tone.legs),
        ] {
            if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                j.data.set_motor(JointAxis::AngX, x, 0.0, k, d);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arm_aim_points_the_arm_along_the_direction() {
        for d in [
            vector![0.0, -1.0, 0.0],
            vector![0.0, 0.0, -1.0],
            vector![0.3, -0.5, -0.8],
            vector![-0.3, 0.9, -0.2],
            vector![0.2, -0.4, 0.9],
        ] {
            let d = d.normalize();
            let e = aim_arm(d);
            let arm = Rotation::from_euler_angles(e[0], e[1], e[2]) * -Vector::y();
            assert!((arm - d).norm() < 1e-3, "aimed {arm:?} for {d:?}");
        }
    }

    #[test]
    fn emergency_needs_a_bad_landing_that_is_close() {
        let good = LandingForecast {
            time_to_impact: 0.25,
            impact_speed: 5.5,
            up_now: 0.95,
            up_at_impact: 0.9,
            spin: 0.5,
            tucked: false,
            fall_speed: 4.0,
            experience: 55.0,
        };
        assert_eq!(detect_emergency(&good), None);
        let inverted = LandingForecast { up_now: -0.8, up_at_impact: -0.6, spin: 6.0, ..good };
        assert_eq!(detect_emergency(&inverted), Some(Reaction::CancelFlip));
        // The same flip high up still has time to come round.
        assert_eq!(detect_emergency(&LandingForecast { time_to_impact: 0.6, ..inverted }), None);
        // A tuck can still be opened a little later than that.
        let tucked = LandingForecast { tucked: true, time_to_impact: 0.30, ..inverted };
        assert_eq!(detect_emergency(&tucked), None);
        assert!(detect_emergency(&LandingForecast { time_to_impact: 0.2, ..tucked }).is_some());
        let high_drop = LandingForecast { time_to_impact: 0.5, impact_speed: 12.0, ..good };
        assert_eq!(detect_emergency(&high_drop), Some(Reaction::Stall));
        let tipped = LandingForecast { up_now: 0.1, up_at_impact: -0.1, spin: 1.0, ..good };
        assert_eq!(detect_emergency(&tipped), Some(Reaction::Reach));
    }

    #[test]
    fn get_up_unlocks_one_to_two_seconds_after_impact() {
        assert_eq!(get_up_delay(0.0), 1.0);
        assert_eq!(get_up_delay(20.0), 2.0);
        assert!(get_up_delay(5.0) < get_up_delay(8.0));
    }
}
