//! The Cart-Full after the hands: down onto both feet, a jump off them, and a full twist.
//!
//! The way the limbs move follows two recorded people (CMU motion capture, trials 88_05: a cartwheel
//! straight into a back flip off both feet, and 88_02: a back flip with a full twist). Between the
//! hands and the feet, and after the jump, nothing touches the floor, and so nothing here pushes the
//! body then: it folds and opens, and gravity does the rest.

use rapier3d::prelude::*;

use crate::falling::{FallPhase, JointPose};
use crate::flip_form::FRONT;
use crate::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry};
use crate::subconscious::{arms_to_the_side, CoordinatedPoseTargets};

type V = Vector<Real>;

/// How long both feet push at the floor (s). The recorded pushes last 0.15 to 0.17 s.
const PUSH_TIME: f32 = 0.16;
/// Between these (deg) the body comes down from the hands onto the feet, and a push that comes then waits this long at
/// the most (s).
const GOES_DOWN: f32 = 245.0;
/// (Slow as it is out of a stand, the last hand has nothing left to push with even while it still touches.)
const GOES_DOWN_STANDING: f32 = 203.0;
const UPRIGHT: f32 = 345.0;
const PUSH_WAITS: f32 = 0.7;
/// Speed the jump leaves the floor with, up and along the run (m/s).
const JUMP: f32 = 4.32;
/// That much takes the speed and the turn of a cartwheel that goes on without a pause: this much energy (J/kg). With less
/// the jump is lower, down to what the legs give from a stop (m/s).
const FULL_ENERGY: f32 = 6.5;
const HOP: f32 = 2.0;
/// How high the body's middle is over the floor when the legs can use all of that, and none of it (m).
const STANDS: f32 = 0.58;
const SUNK: f32 = 0.46;
/// With less than this share left there is no flip in it. A body that has stopped (s) is done with the push.
pub(crate) const FLIPS_WITH: f32 = 0.60;
/// Default cartwheel rotation angle (deg) where pressing push starts allowing flips instead of forcing a blocked jump.
pub(crate) const DEFAULT_FLIP_ANGLE: f32 = 140.0;
/// Default duration (s) after landing upright out of a cartwheel during which push still rebounds.
pub(crate) const DEFAULT_REBOUND_WINDOW: f32 = 0.15;
const STOPPED: f32 = 0.12;
const NOTHING_LEFT: f32 = 0.35;
/// The longest that one foot stands and waits for the other (s).
const WAITS: f32 = 0.25;
/// How far the trunk may sink again meanwhile (cosine of its lean).
const TIPS_BACK: f32 = 0.10;
const JUMP_ALONG: f32 = 0.59;
/// The same for a cart-front, and how far the trunk has turned over by then (deg) and leans to the side it turns to (rad).
const FRONT_ALONG: f32 = 0.212;
/// A plain jump goes nearly straight up, so that it can come down deep in the knees and stay there.
const PLAIN_ALONG: f32 = 0.305;
const FRONT_LEAN: f32 = 343.0;
const LEANS_ASIDE: f32 = 0.256;
/// The toes leave the floor this long after the legs are straight (s), and reach this far below the soles (m).
const TOES_LEAVE: f32 = 0.01;
const TOES_REACH: f32 = 0.09;
/// How much of a turn over and of a twist the feet get out of the floor.
const TURN_OVER: f32 = 0.1403;
/// The same for a back tuck out of a cartwheel (tighter ball earlier, zero twist, vertical block).
const TURN_OVER_BACK: f32 = 0.102;
const BACK_ALONG: f32 = 0.25;
/// Target trunk angle (deg) at touchdown when opening out of a cartwheel back tuck, rise time before tucking (s),
/// and minimum time before touchdown (s) to begin opening so the legs fully extend before impact.
const BACK_LANDS: f32 = 330.0;
const BACK_FOLDS_AT: f32 = 0.03;
const BACK_OPENS_BEFORE: f32 = 0.16;
/// The same out of a cartwheel with the back bent, which leaves the floor leaning further, and folds sooner.
const TURN_OVER_BENT: f32 = 0.151;
const TURNS_LESS: f32 = 8.0;
const TURN_ROUND: f32 = 19.5;
const TURN_ROUND_BENT: f32 = 20.0;
/// The same with the arms out and no flip.
const TURN_ALONE: f32 = 24.0;
/// How far the arms and head steer the twist on in the air: 1 is a head turned all the way, and with the arms in at the
/// side as well there is a little more to it. (Out of a bent start the body leaves the floor turning faster, and needs no more.)
const STEER: f32 = 1.285;
/// How far the hips twist before the floor comes (deg), and how long before that they should be round (s): then the
/// arms bring the body back in line, and it comes down square to the way it goes.
const TWISTS: f32 = 366.6;
const TWISTS_BENT: f32 = 387.0;
/// After a tap of the head: the arms end the turn once the body faces the way it runs, half way round (deg, and as a
/// share of the flight).
const HALF: f32 = 180.0;
const HALF_BY: f32 = 0.225;
/// What the feet give that half turn for every radian that is left of it (kg m2/s), and how far they have turned the
/// body themselves when they leave the floor (rad), over this long (s).
const TURN_HALF: f32 = 10.26;
const PIVOT: f32 = 0.749;
const TURNS_ON_FEET: f32 = 0.068;
/// A turn of the head that is not over when the feet leave counts as a tap up to this long (s).
const BRIEF: f32 = 0.26;
/// The head and the tuck held together this long and then both let go of were no tap (s).
const BOTH: f32 = 0.15;
/// What the feet give a cart-front to turn over with.
const TURN_OVER_FRONT: f32 = 0.1401;
/// The jump throws a flip when a key for one is held this long before the feet leave the floor (s), and takes this
/// long to change its mind (s).
const DECIDES: f32 = 0.05;
const THROWS_IN: f32 = 0.06;
/// A turn of the head that got the feet less far than this (0 to 1) comes too late: it stays a plain jump.
const AT_LEAST: f32 = 0.90;
/// A front flip pulls its legs in once the body has turned this far around (deg), and takes this long for it (s).
const FOLDS_FROM: f32 = 150.8;
const FOLDS_IN: f32 = 0.1096;
/// It opens in time to come down with the trunk turned over this far (deg), as well as the eyes can tell: how fast it
/// opens or pulls in again for a turn that will be too much or too little. The inertia when open (kg m2), the time in
/// which it still turns like a ball (s), and from how far over it can see the floor (deg).
const FRONT_LANDS: f32 = 370.6;
const SEES: f32 = 7.71;
const OPEN_FRONT: f32 = 10.668;
const HALF_OPEN: f32 = 0.075;
const OPENS_PAST: f32 = 100.0;
/// The legs reach for the floor for this long (s), and give up a long kick this long before it (s). They reach out
/// this much less for every degree that the trunk will hang back more than this (deg).
const REACHES_AT: f32 = 0.08;
const KICKS_UNTIL: f32 = 0.086;
const FRONT_REACHES: f32 = -0.218;
const FRONT_REACHES_FROM: f32 = -8.15;
/// Folded up in a jump without a flip, the legs come down again this long before the floor (s).
const UNFOLDS_BEFORE: f32 = 0.22;
/// Trunk at the end of a jump that throws no flip (deg).
const STRAIGHT_UP: f32 = 397.3;
/// How fast a plain jump leaves the floor still turning over, in radians per second times the
/// body's inertia: enough to bring it from that lean to upright by the time it lands.
const UPRIGHT_AGAIN: f32 = 2.40;
/// The same with the knees up, which turns faster.
const UPRIGHT_FOLDED: f32 = 0.8;
/// Arms and legs take this long to wrap up or let go (s).
const WRAPS_IN: f32 = 0.06655;
const TWISTED_BY: f32 = 0.1427;
/// How far the trunk has turned over when the feet leave the floor (deg).
const TAKEOFF_LEAN: f32 = 344.7;
/// The hands leave the floor when the trunk has turned over this far (deg)...
const HANDS_LEAVE: f32 = 242.0;
/// ...or from here on when the last palm has come up this far (deg, m)...
const LAST_PALM: f32 = 215.0;
const PALM_LIFTS: f32 = 0.06;
/// ...this fast, or this far (m/s, m): one that only wobbles comes down again...
const GOES_UP: f32 = 2.5;
const PALM_GONE: f32 = 0.075;
/// ...with a push that sends the shoulders up at no more than this (m/s).
const HAND_PUSH: f32 = 0.3;
/// A palm that lets go before this and has come down again by then pushes again (deg).
const TOUCHES_AGAIN: f32 = 238.0;
/// The body stays wrapped until this long before the feet come down, the middle of it this high (s, m), and then takes
/// this long to open (s). What it turns over with then is held against the inertia of the opened body (kg m2).
const OPENS_BEFORE: f32 = 0.08623;
const LANDS_AT: f32 = 0.85;
const OPEN_INERTIA: f32 = 7.508;
const OPENING_TIME: f32 = 0.2127;
const OPENING_BENT: f32 = 0.124;
/// Down from a jump without a flip it gets ready this long before (s).
const READY_BEFORE: f32 = 0.09;
/// A cart-front, which sees the floor coming, opens faster.
const OPENING_FRONT: f32 = 0.12;
/// How fast a run tips into the hands before the table starts (deg/s).
const DIVE_RATE: f32 = 330.0;
/// The game's gravity is stronger than ours, and everything on the hands goes this much faster.
const QUICK: f32 = 1.35;
/// Speed over the hands (m/s).
const RUN_OVER: f32 = 2.4;
/// The character's arms are long for its height: its hips go over this much higher (m).
const HIPS_UP: f32 = 0.08;
/// The pushing foot stays where it is until the hip is this far from it (m), its heel coming up from here on.
const LEG_REACH: f32 = 0.90;
const HEEL_RISES: f32 = 0.80;
/// How far the elbows bend under the weight (rad), and from how far over (deg).
const ELBOWS_GIVE: f32 = 1.2;
const ELBOWS_GIVE_FROM: f32 = 135.0;
/// Out of a cartwheel from standing the legs close from here on, and over this much of the turn (deg).
const CLOSES_FROM: f32 = 196.0;
const CLOSES_IN: f32 = 30.0;
/// Out of a run the pose of `WHEEL` closes them, from here on (deg).
const RUN_CLOSES_FROM: f32 = 173.5;
/// Each leg closes this fast at most (rad/s) and slows down by this much (rad/s2) to stop this far out (rad, out of a run
/// and from standing), so that the legs come together side by side and don't swing past each other.
const CLOSING: f32 = 9.0;
const CLOSING_STOPS: f32 = 103.0;
const CLOSED: [f32; 2] = [0.09, 0.2];
/// A body that wheels on over its feet turns no faster than this on the hands (deg/s).
const ROLLS_AT: f32 = 400.0;
/// Hip and knee that reach for the floor at the end.
const LANDING_HIP: f32 = 1.497;
/// The legs reach further ahead by this much for every degree the hips will lean more than this (deg) at touchdown,
/// so the feet come down under the body.
const REACHES: f32 = 1.34;
const REACHES_FROM: f32 = 20.0;
const LANDING_KNEE: f32 = -0.2475;
/// Spine and neck on the way down to the floor: the chest comes over the thighs and the eyes find the spot.
const LANDING_SPINE: f32 = -0.5;
const LANDING_NECK: f32 = -0.10;
/// How firmly the soles hold the hips in line with the way the body faces (Nm/rad).
const TURNS_BACK: f32 = 160.0;
/// On the feet: how far the trunk leans over them (rad) and how much lower the hips go (m), and how long it takes
/// until the legs and back have pushed the body up again (s).
const STANDS_LEAN: f32 = 0.64;
const LEAN_GONE: f32 = 0.75;
const GIVES: f32 = 0.48;
const GIVES_GONE: f32 = 1.05;
const LANDED_SPINE: f32 = -0.82;
/// Arms ahead of the chest for it: up and out from hanging along the trunk, and the elbow (rad).
const LANDED_ARM: f32 = 0.49;
const LANDED_OUT: f32 = 0.35;
const LANDED_ELBOW: f32 = 0.70;
/// How hard the floor turns the trunk through a palm or a sole: its inertia (kg m2), the time to match the rate (s) and the most it can do (Nm).
const TRUNK_INERTIA: f32 = 9.0;
const RATE_IN: f32 = 0.04;
const MOST_TORQUE: f32 = 700.0;
/// Time to come back to the table: angle, height and speed up (s), and the most lift, in body weights.
const ANGLE_IN: f32 = 0.07;
const HEIGHT_IN: f32 = 0.08;
const LIFT_IN: f32 = 0.05;
const MOST_LIFT: f32 = 3.0;
/// Time in which the floor takes out what would tip or spin the body off the hands (s).
const SQUARE_IN: f32 = 0.04;
/// Up to here (deg) a run into a cartwheel goes by the table, also without the push.
pub(crate) const OVER_THE_HANDS: f32 = 210.0;

/// Where the character is in a Cart-Full whose push has been pressed.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum CartFullStage {
    #[default]
    None,
    /// On the hands, legs closing, until the hips are far enough past them.
    OnHands,
    /// Off the hands, folded at the hips, feet on their way down.
    Down,
    /// Both feet on the floor: the trunk comes up and the legs push. Holds the time since the feet landed (s).
    OnFeet(f32),
    /// In the air with the twist. Holds the time since the jump (s).
    Twist(f32),
    /// The roll is held: the legs stay apart and the cartwheel goes on over the feet (`crate::cart_roll`).
    Rolls,
    /// On the last foot, which pushes for a side flip. Holds the time since the push began (s).
    OffOneFoot(f32),
}

/// A pose of the whole body: spine and neck bend, both arms and both legs alike.
#[derive(Clone, Copy)]
struct Shape {
    spine: f32,
    neck: f32,
    /// Shoulder forward and up, and out to the side; elbow.
    arm: [f32; 3],
    /// Hip and knee.
    leg: [f32; 2],
}

const fn s(spine: f32, neck: f32, arm: [f32; 3], leg: [f32; 2]) -> Shape {
    Shape { spine, neck, arm, leg }
}

impl Shape {
    fn mix(self, b: Shape, u: f32) -> Shape {
        let m = |a: f32, b: f32| a + (b - a) * u;
        Shape {
            spine: m(self.spine, b.spine),
            neck: m(self.neck, b.neck),
            arm: std::array::from_fn(|i| m(self.arm[i], b.arm[i])),
            leg: std::array::from_fn(|i| m(self.leg[i], b.leg[i])),
        }
    }

    /// The shape at `x` between the rows of a table.
    fn at(table: &[(f32, Shape)], x: f32) -> Shape {
        let k = table.partition_point(|r| r.0 <= x);
        if k == 0 {
            return table[0].1;
        }
        if k == table.len() {
            return table[k - 1].1;
        }
        let (a, b) = (table[k - 1], table[k]);
        a.1.mix(b.1, (x - a.0) / (b.0 - a.0))
    }

    fn put(self, p: &mut CoordinatedPoseTargets, w: f32) {
        let m = |a: f32, b: f32| a + (b - a) * w;
        let [up, out, bend] = self.arm;
        let arm = |now: [f32; 3], side: f32| {
            let to = crate::falling::aim_arm(vector![side * out.sin(), -up.cos() * out.cos(), -up.sin() * out.cos()]);
            std::array::from_fn(|i| m(now[i], to[i]))
        };
        p.spine = [m(p.spine[0], self.spine), m(p.spine[1], 0.0), m(p.spine[2], 0.0)];
        p.neck = [m(p.neck[0], self.neck), m(p.neck[1], 0.0), m(p.neck[2], 0.0)];
        p.l_shoulder = arm(p.l_shoulder, -1.0);
        p.r_shoulder = arm(p.r_shoulder, 1.0);
        (p.l_elbow_x, p.r_elbow_x) = (m(p.l_elbow_x, bend), m(p.r_elbow_x, bend));
        p.l_hip = [m(p.l_hip[0], self.leg[0]), m(p.l_hip[1], 0.0), m(p.l_hip[2], -0.04)];
        p.r_hip = [m(p.r_hip[0], self.leg[0]), m(p.r_hip[1], 0.0), m(p.r_hip[2], 0.04)];
        (p.l_knee_x, p.r_knee_x) = (m(p.l_knee_x, self.leg[1]), m(p.r_knee_x, self.leg[1]));
    }
}

/// Coming over the hands and down, by how far the trunk has turned (deg; 180 is upside down).
const OVER: &[(f32, Shape)] = &[
    (175.0, s(0.05, 0.60, [2.6, 0.15, 0.10], [0.10, -0.20])),
    (205.0, s(0.05, 0.60, [2.6, 0.15, 0.10], [0.45, -0.40])),
    (225.0, s(-0.10, 0.50, [2.5, 0.20, 0.35], [1.15, -0.45])),
    (255.0, s(-0.28, 0.35, [1.9, 0.25, 0.80], [1.40, -0.60])),
];

/// On the feet, by the share of the time there.
const PUSH: &[(f32, Shape)] = &[
    (0.0, s(-0.28, 0.35, [1.6, 0.30, 0.90], [1.30, -0.75])),
    (0.40, s(-0.18, 0.30, [1.8, 0.30, 0.90], [0.95, -1.05])),
    (0.75, s(-0.16, 0.10, [2.4, 0.30, 0.70], [0.45, -0.80])),
    (1.0, s(-0.10, 0.00, [2.7, 0.25, 0.45], [0.05, -0.10])),
];

/// The body on its way over the hands, by how far the trunk has turned (deg): height of the hips over
/// the floor, turn of the chest from the way of the run (deg, sideways is -90 and backward -180), how
/// fast the body turns over (deg/s), spine, neck, and hip and knee of the leg that swings up first and
/// of the leg that pushes. Written for the left hand first; the other side is its mirror image.
struct Wheel {
    turned: f32,
    hips: f32,
    chest: f32,
    rate: f32,
    spine: [f32; 3],
    neck: [f32; 3],
    kick: [f32; 4],
    drive: [f32; 4],
}

#[allow(clippy::too_many_arguments)]
const fn w(turned: f32, hips: f32, chest: f32, rate: f32, spine: [f32; 3], neck: [f32; 3], kick: [f32; 4], drive: [f32; 4]) -> Wheel {
    Wheel {
        turned,
        hips,
        chest,
        rate,
        spine,
        neck,
        kick,
        drive,
    }
}

const WHEEL: &[Wheel] = &[
    w(
        51.0,
        0.83,
        -30.0,
        290.0,
        [-0.29, -0.11, 0.15],
        [0.40, -0.04, 0.08],
        [-0.20, -0.02, -0.15, -1.01],
        [1.69, 0.08, 0.10, -1.10],
    ),
    w(
        60.0,
        0.83,
        -31.0,
        290.0,
        [-0.30, -0.12, 0.17],
        [0.48, -0.04, 0.07],
        [-0.15, 0.00, -0.20, -0.92],
        [2.01, 0.06, 0.17, -1.11],
    ),
    w(
        72.0,
        0.84,
        -33.0,
        285.0,
        [-0.22, -0.12, 0.20],
        [0.55, -0.03, 0.04],
        [-0.05, -0.03, -0.28, -0.70],
        [2.18, 0.14, 0.13, -1.19],
    ),
    w(
        84.0,
        0.87,
        -37.0,
        280.0,
        [-0.13, -0.12, 0.24],
        [0.59, -0.03, 0.04],
        [0.02, -0.07, -0.30, -0.50],
        [2.19, 0.29, 0.02, -1.22],
    ),
    w(
        96.0,
        0.89,
        -42.0,
        275.0,
        [-0.06, -0.10, 0.30],
        [0.67, -0.07, 0.08],
        [0.06, -0.20, -0.22, -0.47],
        [1.98, 0.51, -0.15, -1.10],
    ),
    w(
        108.0,
        0.91,
        -48.0,
        260.0,
        [-0.01, -0.11, 0.31],
        [0.72, -0.08, 0.09],
        [0.05, -0.30, -0.10, -0.47],
        [1.51, 0.69, -0.49, -0.69],
    ),
    w(
        120.0,
        0.92,
        -54.0,
        278.0,
        [0.04, -0.08, 0.33],
        [0.72, -0.08, 0.09],
        [-0.01, -0.30, 0.00, -0.46],
        [1.38, 0.95, -0.16, -0.13],
    ),
    w(
        132.0,
        0.92,
        -58.0,
        290.0,
        [0.08, -0.06, 0.37],
        [0.72, -0.09, 0.10],
        [-0.12, -0.26, 0.03, -0.51],
        [0.38, 0.70, -1.02, -0.01],
    ),
    w(
        144.0,
        0.90,
        -61.0,
        305.0,
        [0.11, -0.09, 0.37],
        [0.70, -0.10, 0.11],
        [-0.20, -0.29, 0.02, -0.54],
        [0.11, 0.21, -1.06, 0.05],
    ),
    w(
        156.0,
        0.88,
        -68.0,
        319.0,
        [0.16, -0.07, 0.33],
        [0.69, -0.11, 0.12],
        [-0.26, -0.36, 0.08, -0.53],
        [-0.05, -0.06, -1.02, 0.04],
    ),
    w(
        168.0,
        0.86,
        -76.0,
        319.0,
        [0.22, -0.04, 0.24],
        [0.66, -0.10, 0.12],
        [-0.29, -0.37, 0.22, -0.48],
        [-0.22, -0.16, -0.98, 0.01],
    ),
    w(
        180.0,
        0.85,
        -86.0,
        299.0,
        [0.28, -0.03, 0.12],
        [0.64, -0.08, 0.10],
        [-0.27, -0.36, 0.36, -0.45],
        [-0.28, -0.11, -0.86, -0.05],
    ),
    w(
        192.0,
        0.85,
        -100.0,
        276.0,
        [0.30, -0.02, -0.03],
        [0.65, -0.06, 0.07],
        [-0.11, -0.36, 0.36, -0.46],
        [-0.14, -0.02, -0.62, -0.20],
    ),
    w(
        204.0,
        0.85,
        -117.0,
        267.0,
        [0.22, -0.01, -0.16],
        [0.65, -0.02, 0.02],
        [0.25, -0.33, 0.17, -0.52],
        [0.22, -0.05, -0.28, -0.36],
    ),
    w(
        216.0,
        0.84,
        -135.0,
        287.0,
        [0.07, -0.05, -0.19],
        [0.59, 0.02, -0.02],
        [0.68, -0.31, 0.07, -0.55],
        [0.62, -0.15, -0.11, -0.40],
    ),
    w(
        228.0,
        0.82,
        -148.0,
        345.0,
        [-0.07, -0.08, -0.12],
        [0.52, 0.02, -0.04],
        [1.03, -0.30, 0.03, -0.58],
        [0.91, -0.12, -0.05, -0.44],
    ),
    w(
        240.0,
        0.79,
        -156.0,
        408.0,
        [-0.17, -0.06, -0.07],
        [0.49, 0.01, -0.02],
        [1.24, -0.26, 0.00, -0.64],
        [1.08, -0.08, -0.02, -0.50],
    ),
    w(
        255.0,
        0.78,
        -160.0,
        477.0,
        [-0.26, -0.01, -0.04],
        [0.44, -0.00, 0.01],
        [1.38, -0.28, -0.09, -0.73],
        [1.20, -0.11, 0.02, -0.56],
    ),
    w(
        270.0,
        0.81,
        -162.0,
        518.0,
        [-0.29, 0.03, -0.03],
        [0.39, -0.00, 0.01],
        [1.41, -0.31, -0.09, -0.76],
        [1.24, -0.12, 0.03, -0.63],
    ),
    w(
        288.0,
        0.84,
        -167.0,
        514.0,
        [-0.28, 0.06, -0.05],
        [0.35, 0.00, -0.00],
        [1.30, -0.33, -0.13, -0.75],
        [1.17, -0.09, 0.03, -0.71],
    ),
];

impl Wheel {
    /// The same for a body that stays sideways and wheels on over its feet.
    fn over(turned: f32, sideways: bool) -> Wheel {
        let mut row = Wheel::at(turned);
        if sideways {
            row.chest = row.chest.max(-90.0);
            row.rate = row.rate.min(ROLLS_AT);
        }
        row
    }

    fn at(turned: f32) -> Wheel {
        let k = WHEEL.partition_point(|r| r.turned <= turned).clamp(1, WHEEL.len() - 1);
        let (a, b) = (&WHEEL[k - 1], &WHEEL[k]);
        let u = ((turned - a.turned) / (b.turned - a.turned)).clamp(0.0, 1.0);
        fn m<const N: usize>(a: [f32; N], b: [f32; N], u: f32) -> [f32; N] {
            std::array::from_fn(|i| a[i] + (b[i] - a[i]) * u)
        }
        let f = |a: f32, b: f32| a + (b - a) * u;
        w(
            turned,
            f(a.hips, b.hips),
            f(a.chest, b.chest),
            f(a.rate, b.rate),
            m(a.spine, b.spine, u),
            m(a.neck, b.neck, u),
            m(a.kick, b.kick, u),
            m(a.drive, b.drive, u),
        )
    }
}

/// In the air with the twist, by the share of the flight: both legs alike all the way.
const AIR: &[(f32, [f32; 2])] = &[
    (0.0, [0.05, -0.10]),
    (0.37, [0.21, -1.18]),
    (0.42, [0.30, -1.86]),
    (0.73, [1.48, -2.27]),
    (1.0, [1.48, -2.27]),
];
/// The same out of a cartwheel with the back bent.
const AIR_BENT: &[(f32, [f32; 2])] = &[
    (0.0, [0.05, -0.10]),
    (0.14, [0.20, -1.10]),
    (0.29, [0.55, -1.80]),
    (0.69, [0.95, -1.95]),
    (1.0, [0.95, -1.95]),
];

/// Long and with the arms in, for as long as the body turns around on its own.
const LONG: Shape = s(-0.201, -0.214, [0.100, 0.400, 1.894], [0.000, -0.151]);
/// The tuck, and the same with the back bent over the legs: less inertia, so it turns over about a sixth faster.
/// A recorded person folds the hips to 54 deg between trunk and thigh; these reach about 51 and 40.
const BALL: Shape = s(-0.341, 0.1, [0.871, -0.026, 0.837], [1.972, -2.334]);
const BENT: Shape = s(-0.985, 0.1, [-0.072, -0.20, 0.761], [2.193, -2.300]);
/// Legs ahead for the floor. With time left before it they kick out long, and the arms go up: that turns the slowest.
const OPENED: Shape = s(0.254, 0.0, [FRONT.open_arm, FRONT.open_out, FRONT.open_elbow], [1.000, -1.911]);
const KICKED: Shape = s(0.0, 0.0, [2.4, 0.4, 0.4], [0.35, -0.45]);
/// How firmly the trunk and the head keep that line, and their damping.
const BACK_HOLDS: f32 = 20000.0;
const BACK_DAMPS: f32 = 280.0;
const HEAD_HOLDS: f32 = 9000.0;
const HEAD_DAMPS: f32 = 190.0;
/// Around its own axis without a flip the body turns like a top: long, over its feet.
const TOP: Shape = s(-0.2, 0.05, [0.5, 0.7, 0.4], [0.3, -0.12]);


/// The trunk turned over by `turned`, with its chest turned by `chest` from the way of the run (deg).
pub(crate) fn facing(turned: f32, chest: f32, way: V, wheel: V) -> Rotation<Real> {
    let (s, c) = turned.to_radians().sin_cos();
    let up = V::y() * c + way * s;
    let front = way * c - V::y() * s;
    let (s, c) = chest.to_radians().sin_cos();
    let chest = front * c + wheel * s;
    Rotation::from_matrix(&nalgebra::Matrix3::from_columns(&[up.cross(&-chest), up, -chest]))
}

impl ParkourWorld {
    /// How far the body has turned over since standing, along the way of the cartwheel (deg, 0 to 360).
    pub(crate) fn cartwheel_turned(&self) -> f32 {
        let up = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation * V::y();
        let way = V::from(self.cartwheel.travel_dir);
        up.dot(&way).atan2(up.y).to_degrees().rem_euclid(360.0)
    }

    /// Height of the palms and soles over the floor.
    fn palms_and_soles(&self) -> ([f32; 2], [f32; 2]) {
        let palm = |part| {
            let p = self.distal_point(part, vector![0.0, -0.17, 0.0]);
            p.y - self.sample_surface_y(p.x, p.y + 0.35, p.z, 2.0)
        };
        (
            [palm(BodyPart::LeftForearm), palm(BodyPart::RightForearm)],
            self.foot_support().clearance,
        )
    }

    /// A light push off the hands: the floor stops the fall of the shoulders, no more.
    fn push_off_the_hands(&mut self) {
        let v = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].linvel().y;
        for &h in self.rig.bodies.iter().filter(|_| v < HAND_PUSH) {
            let rb = &mut self.rigid_body_set[h];
            let lv = *rb.linvel();
            rb.set_linvel(lv + V::y() * (HAND_PUSH - v), true);
        }
    }

    /// How fast a palm goes up (m/s).
    fn palm_rises(&self, side: usize) -> f32 {
        let part = [BodyPart::LeftForearm, BodyPart::RightForearm][side];
        let at = self.distal_point(part, vector![0.0, -0.17, 0.0]);
        self.rigid_body_set[self.part_handle(part)].velocity_at_point(&Point::from(at)).y
    }

    /// The floor can push at the body only through a palm or a sole.
    pub(crate) fn has_a_hold(&self) -> bool {
        let (palms, soles) = self.palms_and_soles();
        self.cartwheel.stance.is_some() || palms.iter().any(|c| *c < 0.075) || soles.iter().any(|c| *c < 0.05)
    }

    /// Where the sole of the pushing foot belongs: the heel comes up as the body moves on over the toes.
    fn stance_sole(&self, side: usize, spot: [f32; 3]) -> V {
        let spot = V::from(spot);
        let far = (spot - self.hip(side)).norm();
        let heel_up = ((far - HEEL_RISES) / 0.16).clamp(0.0, 1.0);
        spot + (V::y() * 0.14 + V::from(self.cartwheel.travel_dir) * 0.09) * heel_up
    }

    fn step_stance(&mut self, turned: f32) {
        let clear = self.foot_support().clearance;
        let first = if self.cartwheel.roll_sign > 0.0 { 0 } else { 1 };
        if self.cartwheel.stance.is_none() && !(40.0..320.0).contains(&turned) && !self.cartwheel.inverted {
            let on = |i: usize| clear[i] < 0.06;
            let side = if on(first) {
                Some(first)
            } else if on(1 - first) {
                Some(1 - first)
            } else {
                None
            };
            if let Some(i) = side {
                let sole = self.sole(i);
                let y = self.sample_surface_y(sole.x, sole.y + 0.35, sole.z, 2.0);
                self.cartwheel.stance = Some((i, [sole.x, y, sole.z]));
            }
        }
        let Some((i, spot)) = self.cartwheel.stance else { return };
        let want = self.stance_sole(i, spot);
        let sole = self.sole(i);
        let palm_down = self.palms_and_soles().0.iter().any(|c| *c < 0.04);
        if (want - self.hip(i)).norm() > LEG_REACH || (palm_down && turned > 118.0) || (sole - want).norm() > 0.20 {
            self.cartwheel.stance = None;
            return;
        }
        let h = self.part_handle([BodyPart::LeftShin, BodyPart::RightShin][i]);
        let v = self.rigid_body_set[h].velocity_at_point(&Point::from(sole));
        let err = want - sole;
        let grip = vector![err.x * 1500.0 - v.x * 220.0, 0.0, err.z * 1500.0 - v.z * 220.0].cap_magnitude(600.0);
        self.rigid_body_set[h].add_force_at_point(grip, Point::from(sole), true);
    }

    /// Nothing but this moves the body now, not even the legs that keep it standing.
    pub(crate) fn cart_full_is_busy(&self) -> bool {
        match self.cartwheel.full {
            CartFullStage::None => false,
            CartFullStage::Twist(t) => t < 0.20,
            _ => true,
        }
    }

    /// In the air after the hands, with a flip to finish. How long since the jump (s).
    fn flips_off_both_feet(&self) -> Option<f32> {
        match self.cartwheel.full {
            CartFullStage::Twist(t) if self.cartwheel.thrown > 0.5 => Some(t),
            _ => None,
        }
    }

    /// The body stays as the keys have it until just before the feet come down.
    pub(crate) fn cart_full_opens(&self) -> Option<bool> {
        let t = self.flips_off_both_feet()?;
        let left = self.time_to_the_feet();
        let open_lead = if self.cartwheel.back_tuck { BACK_OPENS_BEFORE } else { OPENS_BEFORE };
        if t > 0.4 * self.cartwheel.flight && left < open_lead {
            return Some(true);
        }
        let turned = self.cartwheel_turned();
        let front = self.comes_down_in_front() && (OPENS_PAST..340.0).contains(&turned) && t > 0.1;
        let back = self.cartwheel.back_tuck && (240.0..340.0).contains(&turned) && t > 0.16;
        // While it opens it still turns over about as fast as the ball does.
        let opening = HALF_OPEN.min(left);
        let covers = self.turns_now() * opening + self.turns_over() * (left - opening);
        let target_land = if back { BACK_LANDS } else { FRONT_LANDS };
        Some((front || back) && (target_land - turned).to_radians() < covers)
    }

    pub(crate) fn cart_full_comes_round(&self, time: f32) -> Option<f32> {
        self.flips_off_both_feet().map(|_| {
            let turns = if self.cartwheel.back_tuck && !self.push.opening {
                let open_time = time.min(BACK_OPENS_BEFORE);
                self.turns_now() * (time - open_time) + self.turns_over() * open_time
            } else {
                self.turns_over() * time
            };
            (self.cartwheel_turned().to_radians() + turns).cos()
        })
    }

    /// Time until the feet come down (s).
    fn time_to_the_feet(&self) -> f32 {
        let (com, vel) = self.compute_com_state();
        let g = self.gravity.norm();
        let drop = (com.y - self.sample_surface_y(com.x, com.y, com.z, 8.0) - LANDS_AT).max(0.0);
        (vel.y + (vel.y * vel.y + 2.0 * g * drop).max(0.0).sqrt()) / g
    }

    /// Which way the hips face around the long axis of the body, from the way of the run (rad).
    fn hips_face(&self) -> f32 {
        let q = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation;
        let way = V::from(self.cartwheel.travel_dir);
        let (up, front) = (q * V::y(), q * -V::z());
        let ahead = facing(self.cartwheel_turned(), 0.0, way, V::y().cross(&way)) * -V::z();
        up.dot(&ahead.cross(&front)).atan2(front.dot(&ahead))
    }

    /// How far the hips have turned to the side of `head` from facing back (rad).
    fn turned_from_back(&self, head: f32) -> f32 {
        crate::physics::wrap_pi(self.hips_face() - std::f32::consts::PI) * -head.signum()
    }

    /// How far the arms tilt the body for the twist (1 is all the way) while the head is turned: as far as it takes to
    /// come round in time, and back in line after that.
    fn steers_the_twist(&self, to: f32, by: f32) -> (f32, f32) {
        let l = self.compute_angular_momentum_com();
        let rb = &self.rigid_body_set[self.part_handle(BodyPart::Pelvis)];
        let up = rb.position().rotation * V::y();
        let around = -self.cartwheel.queued_twist.signum();
        let rate = (rb.angvel().dot(&up) * around).max(1.0);
        let left = to.to_radians() - self.cartwheel.twist[1];
        let need = left / by.max(0.02);
        let tilt = up.dot(&l) / l.norm().max(1.0) * around / crate::push_off::TWIST_TILT;
        ((tilt.max(0.05) * need / rate).clamp(0.0, STEER), tilt)
    }

    /// Out of a front flip the body comes down facing the way it runs. (Not out of a full twist let go of half way.)
    fn comes_down_in_front(&self) -> bool {
        self.cartwheel.keys.0 == 0.0 && self.cartwheel.tap != 0.0 && self.hips_face().cos() > 0.3
    }

    /// Out of a front flip the eyes see the floor come, and the body opens as fast as it takes to be over the feet then:
    /// 1 is as fast as it can, and below 0 it pulls in again.
    fn opens_by(&self) -> f32 {
        let time = self.time_to_the_feet();
        if !self.cartwheel.front || time < REACHES_AT {
            return 1.0;
        }
        let rate = self.turns_now();
        let left = (FRONT_LANDS - self.cartwheel_turned()).rem_euclid(360.0).to_radians();
        if left > 4.5 {
            return 1.0;
        }
        ((rate * time / left.max(0.05) - 1.0) * SEES).clamp(-1.0, 1.0)
    }

    /// How fast the body turns over as it is folded now (rad/s).
    fn turns_now(&self) -> f32 {
        let l = self.compute_angular_momentum_com();
        let axis = l / l.norm().max(1.0);
        l.norm() / axis.dot(&(self.inertia_about_com() * axis)).max(1.0)
    }

    /// How fast the opened body turns over (rad/s).
    fn turns_over(&self) -> f32 {
        let wheel = V::y().cross(&V::from(self.cartwheel.travel_dir));
        self.compute_angular_momentum_com().dot(&wheel)
            / if self.comes_down_in_front() || self.cartwheel.back_tuck { OPEN_FRONT } else { OPEN_INERTIA }
    }

    /// How firmly the hips hold the legs, and their damping. In the twist they have to hold them together.
    pub(crate) fn cart_full_legs(&self) -> Option<[f32; 2]> {
        match self.cartwheel.full {
            CartFullStage::None
                if self.cartwheel.active
                    && self.cartwheel.running
                    && !self.cartwheel.any_roll
                    && (125.0..180.0).contains(&self.cartwheel_turned()) =>
            {
                Some([26000.0, 270.0])
            }
            CartFullStage::None | CartFullStage::Rolls | CartFullStage::OffOneFoot(_) => None,
            CartFullStage::Twist(_) => Some([24000.0, 280.0]),
            CartFullStage::OnHands if self.cartwheel_turned() < CLOSES_FROM => Some([26000.0, 270.0]),
            CartFullStage::Down if self.cartwheel.running => Some([14000.0, 500.0]),
            CartFullStage::OnHands if self.cartwheel.running => Some([26000.0, 270.0]),
            CartFullStage::Down | CartFullStage::OnHands => Some([14000.0, 1300.0]),
            _ => Some([26000.0, 270.0]),
        }
    }

    /// How firmly the trunk and the head hold their line for a front flip, and their damping: from the push of the feet,
    /// which would bend them back, until the body opens again.
    pub(crate) fn cart_full_back(&self) -> Option<[[f32; 2]; 2]> {
        let holds = match self.cartwheel.full {
            CartFullStage::OnFeet(_) => self.half_turn() != 0.0,
            CartFullStage::Twist(_) => self.cartwheel.tap != 0.0,
            _ => false,
        };
        (holds && self.cartwheel.thrown > 0.5).then_some([[BACK_HOLDS, BACK_DAMPS], [HEAD_HOLDS, HEAD_DAMPS]])
    }

    /// Both arms are at the side for a full twist.
    pub(crate) fn wraps_a_full(&self) -> bool {
        self.cartwheel.wrap > 0.5 && matches!(self.cartwheel.full, CartFullStage::Twist(_))
    }

    /// How the shoulders swing the arms after the hands: gain, fastest turn (rad/s) and strength.
    pub(crate) fn cart_full_arms(&self) -> Option<(f32, f32, f32)> {
        matches!(
            self.cartwheel.full,
            CartFullStage::Down | CartFullStage::OnFeet(_) | CartFullStage::Twist(_)
        )
        .then_some((42.0, 20.0, 2500.0))
    }

    /// The keys for the twist may come early. Until the jump they only say which way it will go.
    pub(crate) fn hold_the_twist(&mut self, input: &mut LimbInput) {
        self.cartwheel.side_flight &= self.push.launched;
        if self.cartwheel.side_flight {
            // It has its turn from the floor. A head that is still held from the way down would tip it over.
            input.head_turn = 0.0;
        }
        self.cartwheel.roll_key = if input.torso_roll.abs() > 0.2 { input.torso_roll } else { 0.0 };
        let before_the_jump = matches!(
            self.cartwheel.full,
            CartFullStage::OnHands
                | CartFullStage::Down
                | CartFullStage::OnFeet(_)
                | CartFullStage::Rolls
                | CartFullStage::OffOneFoot(_)
        );
        if before_the_jump || self.cartwheel.push_waits > 0.0 {
            let head = if input.head_turn.abs() > 0.1 { input.head_turn } else { 0.0 };
            // (With the feet about to leave the floor it is too late to throw anything else.)
            if !self.is_decided() {
                self.follow_the_head(head, input.arm_tuck);
                self.cartwheel.keys = (head, input.arm_tuck);
                self.cartwheel.arches = input.torso_pitch < -0.35;
            }
            self.cartwheel.bends = input.torso_pitch > 0.35;
            (input.head_turn, input.arm_tuck, input.torso_pitch) = (0.0, false, 0.0);
        } else if let CartFullStage::Twist(t) = self.cartwheel.full {
            // The arms tilt the body for as long as the head is turned, and the twist lasts as long as the tilt.
            let turning = !self.cartwheel.early_block && !self.cartwheel.back_tuck && input.head_turn.abs() > 0.1;
            if !turning
                && !self.cartwheel.early_block
                && !self.cartwheel.back_tuck
                && self.cartwheel.keys.0 != 0.0
                && self.cartwheel.twist[1] < FOLDS_FROM.to_radians()
                && (input.arm_tuck || self.cartwheel.both_for < BOTH)
            {
                // Let go of before it is half round: that was a tap.
                self.cartwheel.tap = self.cartwheel.keys.0;
            }
            input.arm_tuck &= !self.push.opening;
            if self.cartwheel.thrown < 0.5 && self.time_to_the_feet() < UNFOLDS_BEFORE {
                input.arm_tuck = false;
            }
            self.cartwheel.bends = input.torso_pitch > 0.35;
            input.torso_pitch = if self.cartwheel.back_tuck { 0.0 } else { input.torso_pitch.min(0.0) };
            if turning {
                if input.head_turn * self.cartwheel.queued_twist < 0.0 {
                    self.cartwheel.twist[1] *= -1.0;
                }
                self.cartwheel.queued_twist = input.head_turn;
                let by = self.time_to_the_feet() - TWISTED_BY;
                let (twists, most) = match self.cartwheel.any_roll {
                    true => (TWISTS_BENT, 1.0),
                    false => (TWISTS, if input.arm_tuck { STEER } else { 1.0 }),
                };
                input.head_turn = input.head_turn.signum() * self.steers_the_twist(twists, by).0.min(most);
            } else if !self.cartwheel.early_block
                && !self.cartwheel.back_tuck
                && self.cartwheel.thrown > 0.5
                && self.cartwheel.tap != 0.0
                && self.cartwheel.twist[1] < FOLDS_FROM.to_radians()
            {
                // Nobody asks for a turn: the arms let go on what there is, and never add to it.
                let (want, has) = self.steers_the_twist(HALF, self.cartwheel.flight * HALF_BY - t);
                input.head_turn = self.cartwheel.queued_twist.signum() * want.min(has.max(0.0)).min(1.0);
            } else {
                input.head_turn = 0.0;
            }
            self.cartwheel.keys = (if turning { self.cartwheel.queued_twist } else { 0.0 }, input.arm_tuck);
        }
    }

    /// Current outward thigh angles (left, right) in pelvis frame (rad).
    fn thighs_out(&self) -> [f32; 2] {
        let hips = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation.inverse();
        [(BodyPart::LeftThigh, -1.0), (BodyPart::RightThigh, 1.0)].map(|(thigh, side)| {
            let along = hips * (self.rigid_body_set[self.part_handle(thigh)].position().rotation * -V::y());
            (along.x * side).clamp(-1.0, 1.0).asin()
        })
    }

    /// The push was pressed on the hands in the flip-capable window.
    pub(crate) fn begin_cart_full(&mut self) {
        self.cartwheel.full = CartFullStage::OnHands;
        self.cartwheel.early_block = false;
        self.cartwheel.back_tuck = false;
        self.cartwheel.arches = false;
        self.cartwheel.apart = self.thighs_out();
        self.cartwheel.thrown = 0.0;
        self.cartwheel.queued_twist = 0.0;
        (self.cartwheel.stood, self.cartwheel.carry) = (0.0, 1.0);
        (self.cartwheel.tap, self.cartwheel.head_for, self.cartwheel.both_for) = (0.0, 0.0, 0.0);
        self.cartwheel.keys = (0.0, false);
        if self.rolls_on() {
            self.cartwheel.full = CartFullStage::Rolls;
        }
    }

    /// Same as `begin_cart_full`, seeding the current frame's head/tuck/arch keys before deciding
    /// whether to stay on hands or roll into a sideflip.
    pub(crate) fn begin_cart_full_with_input(&mut self, input: LimbInput) {
        self.begin_cart_full();
        let head = if input.head_turn.abs() > 0.1 { input.head_turn } else { 0.0 };
        self.cartwheel.keys = (head, input.arm_tuck);
        self.cartwheel.arches = input.torso_pitch < -0.35;
        self.cartwheel.bends = input.torso_pitch > 0.35;
        self.cartwheel.full = if self.rolls_on() {
            CartFullStage::Rolls
        } else {
            CartFullStage::OnHands
        };
    }

    /// The push arrived early before `cartwheel_flip_angle()`: lock in a clean blocked jump off both feet.
    pub(crate) fn begin_cart_full_early_block(&mut self) {
        self.begin_cart_full();
        self.cartwheel.early_block = true;
        self.cartwheel.full = CartFullStage::OnHands;
    }

    /// Past the handstand with both palms up, there is nothing left for the arms to push at.
    pub(crate) fn hands_are_gone(&self) -> bool {
        let turned = self.cartwheel_turned();
        let from = if self.cartwheel.from_stand { GOES_DOWN_STANDING } else { GOES_DOWN };
        let gone = self.cartwheel.from_stand || self.palms_and_soles().0.iter().all(|c| *c > PALM_GONE);
        let past_hands = (from..UPRIGHT).contains(&turned)
            || (self.cartwheel.inverted && (turned >= UPRIGHT || turned < 30.0));
        gone && past_hands && !self.rolls_on()
    }

    /// The push came in between the hands and the feet. The cartwheel goes on as it would without it, over one foot and
    /// then the other, and the legs jump once both are down.
    pub(crate) fn wait_for_the_feet(&mut self) {
        self.begin_cart_full();
        self.cartwheel.full = CartFullStage::None;
        self.cartwheel.push_waits = PUSH_WAITS;
    }

    /// Until then the keys count as they do on the hands. A fall ends the wait.
    pub(crate) fn follow_the_wait(&mut self, dt: f32) {
        let c = &mut self.cartwheel;
        if c.push_waits <= 0.0 {
            return;
        }
        c.push_waits = if self.fall.phase.is_down() { 0.0 } else { (c.push_waits - dt).max(0.0) };
        c.head_for += if c.keys.0 != 0.0 { dt } else { 0.0 };
        c.both_for += if c.keys.0 != 0.0 && c.keys.1 { dt } else { 0.0 };
    }

    /// Both feet are down, and the push comes now or has waited for them.
    pub(crate) fn jump_out_of_a_cartwheel(&mut self) {
        let c = &self.cartwheel;
        let (waited, keys) = (c.push_waits > 0.0, (c.keys, c.tap, c.head_for, c.both_for, c.arches));
        self.begin_cart_full();
        if waited {
            let c = &mut self.cartwheel;
            (c.keys, c.tap, c.head_for, c.both_for, c.arches) = keys;
            c.push_waits = 0.0;
        }
        self.cartwheel.active = false;
        self.cartwheel.landed_rebound = true;
        self.cartwheel.carry = self.momentum_left() * self.stands_over_the_feet();
        self.cartwheel.punch_timer = PUSH_TIME;
        self.cartwheel.full = CartFullStage::OnFeet(0.0);
        self.cartwheel.thrown = if self.throws_a_flip() { 1.0 } else { 0.0 };
    }

    /// Nothing comes of the push any more: the body stands up out of the cartwheel.
    pub(crate) fn end_cart_full(&mut self) {
        let c = &mut self.cartwheel;
        c.full = CartFullStage::None;
        c.early_block = false;
        c.back_tuck = false;
        (c.rebound_timer, c.snapdown_timer, c.punch_timer, c.rebound_queued) = (0.0, 0.0, 0.0, false);
    }

    /// A turn of the head that is let go of again is a tap, until the head turns again.
    /// Both let go of after the head and the tuck were held together is not a tap and then a tuck.
    fn follow_the_head(&mut self, head: f32, tuck: bool) {
        let c = &mut self.cartwheel;
        if head != 0.0 {
            c.both_for = if c.keys.0 == 0.0 { 0.0 } else { c.both_for };
            c.tap = 0.0;
        } else if c.head_for > 0.0 {
            (c.tap, c.head_for) = (c.keys.0, 0.0);
        }
        if head == 0.0 && !tuck && c.both_for >= BOTH {
            c.tap = 0.0;
        }
    }

    /// Back tuck out of a cartwheel: `ARCH + TUCK` without head turn, inside the flip window.
    fn wants_back_tuck(&self) -> bool {
        let c = &self.cartwheel;
        !c.early_block
            && c.carry >= self.cartwheel_flip_carry()
            && c.arches
            && c.keys.1
            && c.keys.0 == 0.0
            && self.half_turn() == 0.0
    }

    /// The feet throw a flip in the sweet-spot window for a head turn (full twist or front flip)
    /// or `ARCH + TUCK` (back tuck). An early push or tuck alone stays a blocked/plain jump.
    fn throws_a_flip(&self) -> bool {
        !self.cartwheel.early_block
            && self.cartwheel.carry >= self.cartwheel_flip_carry()
            && (self.half_turn() != 0.0
                || self.cartwheel.keys.0 != 0.0 && self.cartwheel.keys.1
                || self.wants_back_tuck())
    }

    /// What is left of a cartwheel out of a run to jump with: its speed and its turn, as a share of their energy when
    /// the feet come down without a pause (0 to 1).
    pub(crate) fn momentum_left(&self) -> f32 {
        let way = V::from(self.cartwheel.travel_dir);
        let wheel = V::y().cross(&way);
        let mass: f32 = self.rig.bodies.iter().map(|&h| self.rigid_body_set[h].mass()).sum();
        let speed = self.compute_com_state().1.dot(&way).max(0.0);
        let turn = self.compute_angular_momentum_com().dot(&wheel).max(0.0);
        let inertia = wheel.dot(&(self.inertia_about_com() * wheel)).max(1.0);
        let energy = 0.5 * speed * speed + 0.5 * turn * turn / (inertia * mass);
        (energy / FULL_ENERGY).min(1.0)
    }

    /// How much of that the legs can turn into a jump, by how the body comes to stand on them: all of it with the hips
    /// up over the feet, nothing once it has sunk between bent legs (0 to 1).
    pub(crate) fn stands_over_the_feet(&self) -> f32 {
        let com = self.compute_com_state().0;
        let height = com.y - self.sample_surface_y(com.x, com.y, com.z, 2.0);
        ((height - SUNK) / (STANDS - SUNK)).clamp(0.0, 1.0)
    }

    /// How fast the legs send the body up with this much momentum left (m/s).
    pub(crate) fn jump_with(&self, carry: f32) -> f32 {
        (HOP * HOP + (JUMP * JUMP - HOP * HOP) * carry).sqrt() * self.push_effort()
    }

    /// The last moment before the feet leave the floor.
    fn is_decided(&self) -> bool {
        matches!(self.cartwheel.full, CartFullStage::OnFeet(t) if t >= PUSH_TIME - DECIDES)
    }

    /// Which way the jump is to turn half round into a front flip: after a tap of the head, or one that is not over yet.
    fn half_turn(&self) -> f32 {
        let c = &self.cartwheel;
        if c.tap == 0.0 && !c.keys.1 && c.keys.0 != 0.0 && c.head_for < BRIEF {
            c.keys.0
        } else {
            c.tap
        }
    }

    /// A run into a cartwheel: the pushing foot, and then the hands, carry the body over. With neither on
    /// the floor nothing pushes at it.
    pub(crate) fn carry_over_hands(&mut self, dt: f32) {
        let turned = self.cartwheel_turned();
        self.step_stance(turned);
        if !self.has_a_hold() {
            return;
        }
        let sideways = self.cartwheel.full == CartFullStage::Rolls && self.cartwheel.from_bend;
        let row = Wheel::over(turned, sideways);
        let side = self.cartwheel.roll_sign;
        let way = V::from(self.cartwheel.travel_dir);
        let wheel = V::y().cross(&way);
        let pace = (self.cartwheel.speed / 2.9).clamp(0.9, 1.4);
        let rate = (if turned < 51.0 || turned > 330.0 {
            DIVE_RATE
        } else {
            row.rate * QUICK
        })
        .to_radians()
            * pace;
        let ahead = Wheel::over(turned + 6.0, sideways);
        let per_rad = |a: f32, b: f32| (b - a) / 6.0_f32.to_radians();
        let want = facing(turned, row.chest * side, way, wheel);
        let up = want * V::y();
        let mass: f32 = self.rig.bodies.iter().map(|&h| self.rigid_body_set[h].mass()).sum();
        let pelvis = self.part_handle(BodyPart::Pelvis);
        let torso = self.part_handle(BodyPart::Torso);
        let rb = &self.rigid_body_set[pelvis];
        let p = rb.position().translation.vector;
        let hips = p.y - self.sample_surface_y(p.x, p.y, p.z, 2.5);
        let v = *rb.linvel();
        let chest_rate = per_rad(row.chest, ahead.chest).to_radians() * side * rate;
        let off = (want * rb.position().rotation.inverse()).scaled_axis();
        let want_w = wheel * rate + up * chest_rate + off.cap_magnitude(0.8) / ANGLE_IN;
        let tq = ((want_w - rb.angvel()) * (TRUNK_INERTIA / RATE_IN)).cap_magnitude(MOST_TORQUE);
        let rise = per_rad(row.hips, ahead.hips) * rate + (row.hips + HIPS_UP - hips) / HEIGHT_IN;
        let gravity = self.gravity.norm();
        let lift = (mass * (gravity + (rise - v.y) / LIFT_IN)).clamp(0.0, mass * gravity * MOST_LIFT);
        let along = way * (mass * (RUN_OVER * pace - v.dot(&way)) / 0.10);
        let across = wheel * (-mass * v.dot(&wheel) / 0.10);
        let push = V::y() * lift + (along + across).cap_magnitude(mass * gravity * 0.8);
        self.rigid_body_set[pelvis].add_force(push * 0.6, true);
        self.rigid_body_set[torso].add_force(push * 0.4, true);
        self.rigid_body_set[pelvis].add_torque(tq * 0.6, true);
        self.rigid_body_set[torso].add_torque(tq * 0.4, true);
        if turned > 210.0 {
            // Off the hands the body only turns over: the floor takes out what would tip or spin it.
            let l = self.compute_angular_momentum_com();
            self.add_angular_momentum((wheel * l.dot(&wheel) - l) * (dt / SQUARE_IN).min(1.0));
        }
    }

    /// Rubber on concrete: a sole on the floor stays where it is.
    pub(crate) fn grip_soles(&mut self) {
        let clear = self.foot_support().clearance;
        for (i, part) in [BodyPart::LeftShin, BodyPart::RightShin].into_iter().enumerate() {
            if clear[i] > 0.05 {
                continue;
            }
            let sole = self.sole(i);
            let h = self.part_handle(part);
            let v = self.rigid_body_set[h].velocity_at_point(&Point::from(sole));
            let grip = vector![-v.x * 260.0, 0.0, -v.z * 260.0].cap_magnitude(420.0);
            self.rigid_body_set[h].add_force_at_point(grip, Point::from(sole), true);
        }
    }

    pub(crate) fn step_cart_full(&mut self, dt: f32, telem: &PhysicsTelemetry) {
        if self.cartwheel.full == CartFullStage::None {
            return;
        }
        let turned = self.cartwheel_turned();
        let way = V::from(self.cartwheel.travel_dir);
        let wheel = V::y().cross(&way);
        let (palms, soles) = self.palms_and_soles();
        if self.cartwheel.keys.0 != 0.0 && !self.is_decided() {
            self.cartwheel.head_for += dt;
        }
        if self.cartwheel.keys.0 != 0.0 && self.cartwheel.keys.1 {
            self.cartwheel.both_for += dt;
        }
        self.choose_the_way_down(turned);
        self.close_the_legs(dt);
        match self.cartwheel.full {
            CartFullStage::None => {}
            CartFullStage::Rolls => self.wheel_on(dt, turned),
            CartFullStage::OffOneFoot(t) => self.push_off_one_foot(dt, t, turned, way, wheel),
            CartFullStage::OnHands => {
                let off = palms.iter().all(|c| *c > 0.10);
                // The last palm on its way up has to push now: from the air it can't any more.
                let goes = |i: usize| palms[i] > PALM_LIFTS && (palms[i] > PALM_GONE || self.palm_rises(i) > GOES_UP);
                let last = turned > LAST_PALM && goes(0) && goes(1);
                if (turned > HANDS_LEAVE || last || off && turned > 195.0) && turned < 330.0 {
                    self.cartwheel.full = CartFullStage::Down;
                    self.cartwheel.clear_entry();
                    self.cartwheel.hand_push_cooldown = 0.60;
                    self.cartwheel.recent_hand_plant_timer = 0.0;
                    if !off {
                        self.push_off_the_hands();
                    }
                    self.cartwheel.touches_again = turned < TOUCHES_AGAIN;
                }
                self.cartwheel.rebound_timer = 0.78;
                self.cartwheel.snapdown_timer = 0.0;
            }
            CartFullStage::Down => {
                if self.cartwheel.touches_again && turned > TOUCHES_AGAIN {
                    // A palm that had only come up for a moment is back on the floor, and holds the body up once more.
                    self.cartwheel.touches_again = false;
                    if palms.iter().any(|c| *c < PALM_LIFTS) {
                        self.push_off_the_hands();
                    }
                }
                if soles.iter().any(|c| *c < 0.03) {
                    self.cartwheel.stood += dt;
                }
                let stood = self.cartwheel.stood;
                self.cartwheel.carry = self.momentum_left();
                // Standing on one foot the body came upright and now tips over again: nothing left to jump with either.
                let up = telem.torso_up_dot;
                self.cartwheel.upright = if stood > 0.0 { self.cartwheel.upright.max(up) } else { up };
                let tips = up < self.cartwheel.upright - TIPS_BACK;
                if tips || stood > WAITS || stood > STOPPED && self.cartwheel.carry < NOTHING_LEFT {
                    // It came down on one foot and stopped there. The push is spent, and does not wait for the other foot.
                    self.end_cart_full();
                    // From here it is a landing like any other, and may turn out to be none.
                    self.fall.landing_watch = crate::falling::LANDING_WATCH;
                    return;
                }
                self.cartwheel.rebound_timer = 0.78;
                self.cartwheel.rebound_queued = true;
                self.cartwheel.snapdown_timer = 0.30;
                self.turn_facing_back(dt);
                let near = |far: f32| soles.iter().all(|c| *c < far);
                // (Both, or one that carries already and the other just about to.)
                if turned > 235.0 && (near(0.06) || near(0.12) && soles.iter().any(|c| *c < 0.015)) {
                    self.cartwheel.snapdown_timer = 0.0;
                    self.cartwheel.punch_timer = PUSH_TIME;
                    self.cartwheel.full = CartFullStage::OnFeet(0.0);
                    self.cartwheel.carry *= self.stands_over_the_feet();
                    let throws = self.throws_a_flip();
                    self.cartwheel.thrown = if throws { 1.0 } else { 0.0 };
                }
            }
            CartFullStage::OnFeet(t) => {
                self.turn_facing_back(dt);
                let (head, tuck) = self.cartwheel.keys;
                let half = self.half_turn();
                if t < PUSH_TIME - DECIDES {
                    let to = if self.throws_a_flip() { 1.0 } else { 0.0 };
                    if to > 0.5 && tuck && self.cartwheel.head_for >= THROWS_IN {
                        // The head was already turning into the jump before the tuck arrived;
                        // commit immediately so a mid-push tuck before DECIDES isn't aborted.
                        self.cartwheel.thrown = 1.0;
                    } else {
                        let step = dt / THROWS_IN;
                        self.cartwheel.thrown += (to - self.cartwheel.thrown).clamp(-step, step);
                    }
                } else {
                    if self.cartwheel.thrown < AT_LEAST && self.throws_a_flip() {
                        // A turn of the head so late that the feet can't throw a flip any more: it stays a plain jump.
                        // Never discard a head turn that was already held well before the decision cutoff.
                        if self.cartwheel.head_for < THROWS_IN * AT_LEAST {
                            self.cartwheel.keys.0 = 0.0;
                        }
                        (self.cartwheel.tap, self.cartwheel.thrown) = (0.0, 0.0);
                    }
                    self.cartwheel.thrown = self.cartwheel.thrown.round();
                }
                self.push_off_both_feet(dt, t, turned, way, wheel, telem);
                let t = t + dt;
                self.cartwheel.punch_timer = (PUSH_TIME - t).max(0.0);
                self.cartwheel.rebound_queued = true;
                self.cartwheel.full = CartFullStage::OnFeet(t);
                if t >= PUSH_TIME {
                    self.trick_flight = true;
                    self.cartwheel.full_flight = true;
                    self.cartwheel.rebound_timer = 0.0;
                    self.cartwheel.rebound_queued = false;
                    self.foot_push_cooldown = 0.35;
                    self.cartwheel.hand_push_cooldown = 0.55;
                    self.cartwheel.recent_hand_plant_timer = 0.25;
                    self.cartwheel.full = CartFullStage::Twist(0.0);
                    (self.cartwheel.open, self.cartwheel.kicked) = (0.0, 0.0);
                    // The hips go on the way they turned on the hands, unless the head says otherwise.
                    self.cartwheel.queued_twist = [half, head, self.cartwheel.roll_sign].into_iter().find(|h| *h != 0.0).unwrap();
                    self.cartwheel.front = false;
                    self.cartwheel.back_tuck = self.cartwheel.thrown > 0.5 && self.wants_back_tuck();
                    (self.cartwheel.ball, self.cartwheel.bent) = (0.0, 0.0);
                    self.cartwheel.wrap = if !self.cartwheel.early_block && !self.cartwheel.back_tuck && head != 0.0 && tuck { 1.0 } else { 0.0 };
                    let half = if self.cartwheel.thrown > 0.5 && !self.cartwheel.back_tuck { half } else { 0.0 };
                    let face = self.hips_face();
                    // (The feet have turned it part of the way by now.)
                    let from = if half != 0.0 { self.turned_from_back(half) } else { 0.0 };
                    self.cartwheel.twist = [face, from];
                    self.cartwheel.tap = half;
                    self.cartwheel.flight = self.jump_time(self.compute_com_state().1.y);
                }
            }
            CartFullStage::Twist(t) => {
                let landed = t > 0.25 && telem.feet_grounded;
                // (A full twist let go of half way stays folded as it is until it has to open for the floor.)
                let let_go = !self.cartwheel.back_tuck
                    && !self.cartwheel.early_block
                    && self.cartwheel.keys.0 == 0.0
                    && self.cartwheel.tap == 0.0
                    && self.cartwheel.thrown > 0.5;
                let wraps = if let_go
                    || (!self.cartwheel.back_tuck
                        && !self.cartwheel.early_block
                        && self.cartwheel.keys.0 != 0.0
                        && self.cartwheel.keys.1)
                {
                    1.0
                } else {
                    0.0
                };
                if !self.push.opening {
                    self.cartwheel.wrap += (wraps - self.cartwheel.wrap).clamp(-dt / WRAPS_IN, dt / WRAPS_IN);
                    let folds = if self.cartwheel.back_tuck {
                        if self.cartwheel.keys.1 && t >= BACK_FOLDS_AT { 1.0 } else { 0.0 }
                    } else {
                        match self.cartwheel.keys {
                            (_, false) => 0.0,
                            (head, _) if head == 0.0 && self.cartwheel.twist[1] < FOLDS_FROM.to_radians() => 0.0,
                            _ => 1.0,
                        }
                    };
                    let bent = if self.cartwheel.bends { folds } else { 0.0 };
                    let step = dt / FOLDS_IN;
                    self.cartwheel.ball += (folds - self.cartwheel.ball).clamp(-step, step);
                    self.cartwheel.bent += (bent - self.cartwheel.bent).clamp(-step, step);
                }
                if t < TOES_LEAVE && soles.iter().any(|c| *c < TOES_REACH) {
                    // The toes are the last to leave the floor, and what they do there still counts.
                    let short = V::from(self.cartwheel.spin) - self.compute_angular_momentum_com();
                    self.add_angular_momentum(short);
                    self.push.flight_l = None;
                }
                let reaches = self.time_to_the_feet() < KICKS_UNTIL;
                let (face, [was, twisted]) = (self.hips_face(), self.cartwheel.twist);
                let around = -self.cartwheel.queued_twist.signum();
                self.cartwheel.twist = [face, twisted + crate::physics::wrap_pi(face - was) * around];
                if self.push.opening && self.cartwheel.thrown > 0.5 && self.cartwheel.landing.is_none() {
                    self.cartwheel.front = self.comes_down_in_front();
                    if self.cartwheel.front {
                        self.facing_yaw = (-way.x).atan2(-way.z);
                    }
                    self.cartwheel.landing = Some(0.0);
                }
                if self.cartwheel.thrown < 0.5 && t > 0.25 && self.cartwheel.landing.is_none() {
                    // Down from a jump without a flip: it will face where it still turns to until then.
                    let left = self.time_to_the_feet();
                    if left < READY_BEFORE {
                        let rb = &self.rigid_body_set[self.part_handle(BodyPart::Pelvis)];
                        let front = rb.position().rotation * -V::z();
                        self.facing_yaw = crate::physics::wrap_pi((-front.x).atan2(-front.z) + rb.angvel().y * left);
                        self.cartwheel.landing = Some(0.0);
                    }
                }
                self.cartwheel.full = if self.cartwheel.full_flight && !landed {
                    CartFullStage::Twist(t + dt)
                } else {
                    CartFullStage::None
                };
                if self.push.opening {
                    let step = dt / match (self.cartwheel.front || self.cartwheel.back_tuck, self.cartwheel.any_roll) {
                        (true, _) => OPENING_FRONT,
                        (_, true) => OPENING_BENT,
                        _ => OPENING_TIME,
                    };
                    let by = self.opens_by();
                    let c = &mut self.cartwheel;
                    if by < 0.0 && c.kicked > 0.0 {
                        c.kicked = (c.kicked + step * by).max(0.0);
                    } else if c.front && c.open >= 1.0 {
                        c.kicked = (c.kicked + step * if reaches { -1.0 } else { by }).clamp(0.0, 1.0);
                    } else {
                        c.open = (c.open + step * by).clamp(0.0, 1.0);
                    }
                }
            }
        }
    }

    fn turn_facing_back(&mut self, dt: f32) {
        let way = self.cartwheel.travel_dir;
        let d = crate::physics::wrap_pi(way[0].atan2(way[2]) - self.facing_yaw);
        self.facing_yaw = crate::physics::wrap_pi(self.facing_yaw + d.clamp(-14.0 * dt, 14.0 * dt));
    }

    /// How long a jump up at `speed` (m/s) will last, from where the body is now (s).
    fn jump_time(&self, speed: f32) -> f32 {
        let com = self.compute_com_state().0;
        let g = self.gravity.norm();
        let drop = com.y - self.sample_surface_y(com.x, com.y, com.z, 3.0) - 0.88;
        (speed + (speed * speed + 2.0 * g * drop.max(0.0)).sqrt()) / g
    }

    /// The floor pushes back at both feet while the trunk comes up over them and the legs open.
    fn push_off_both_feet(&mut self, dt: f32, t: f32, turned: f32, way: V, wheel: V, telem: &PhysicsTelemetry) {
        // Leaning back past upright already is a little more than all the way round, and not the start of a turn.
        let turned = if turned < 90.0 { turned + 360.0 } else { turned };
        let left = (PUSH_TIME - t).max(dt);
        let share = (dt / left).clamp(0.0, 1.0);
        let carry = self.cartwheel.carry;
        let up = self.jump_with(carry);
        let back = self.cartwheel.thrown > 0.5 && self.wants_back_tuck();
        let half = if self.cartwheel.thrown > 0.5 && !back { self.half_turn() } else { 0.0 };
        let front = half != 0.0;
        let along = if front {
            FRONT_ALONG
        } else if back {
            BACK_ALONG
        } else if self.cartwheel.keys.0 == 0.0 || self.cartwheel.early_block {
            PLAIN_ALONG + (JUMP_ALONG - PLAIN_ALONG) * self.cartwheel.thrown
        } else {
            JUMP_ALONG
        };
        let want_v = way * (along + (telem.speed_horiz * 0.016).min(0.06)) + V::y() * up;
        let trunk = [BodyPart::Pelvis, BodyPart::Torso, BodyPart::Head];
        // The trunk comes up over the feet and square to the run.
        let thrown = self.cartwheel.thrown;
        let flips = if front { FRONT_LEAN } else { TAKEOFF_LEAN };
        let lean = STRAIGHT_UP + (flips - STRAIGHT_UP) * thrown;
        let rate = ((lean - turned).to_radians() / left).clamp(-2.0, 14.0);
        let mut want = facing(turned, 180.0 * self.cartwheel.roll_sign, way, wheel);
        if front {
            // The feet start the half turn, and the body leans into it.
            let u = (1.0 - (left - dt) / TURNS_ON_FEET).clamp(0.0, 1.0);
            want = Rotation::new(V::y() * (-half.signum() * PIVOT * u))
                * Rotation::new(way * (half.signum() * LEANS_ASIDE * thrown))
                * want;
        }
        let legs = [BodyPart::LeftShin, BodyPart::RightShin, BodyPart::LeftThigh, BodyPart::RightThigh];
        let weight = |parts: &[BodyPart]| parts.iter().map(|&p| self.rigid_body_set[self.part_handle(p)].mass()).sum::<f32>();
        let all = weight(&BodyPart::ALL);
        // (Whatever the push has to give by the end, spread over the time that is left. The legs stay
        // on the floor and are pulled up last, so the rest of the body carries their share.)
        let gain = (want_v - self.compute_com_state().1) * (share * all / (all - weight(&legs)));
        let off = (want
            * self.rigid_body_set[self.part_handle(BodyPart::Pelvis)]
                .position()
                .rotation
                .inverse())
        .scaled_axis();
        let square = (off - wheel * off.dot(&wheel)).cap_magnitude(0.8) / 0.06;
        for part in BodyPart::ALL {
            if legs.contains(&part) {
                continue;
            }
            let h = self.part_handle(part);
            let rb = &mut self.rigid_body_set[h];
            let lv = *rb.linvel();
            rb.set_linvel(lv + gain, true);
            if trunk.contains(&part) {
                let w = wheel * rate + square;
                let wv = *rb.angvel();
                rb.set_angvel(wv + (w - wv) * (dt / 0.030).min(1.0), true);
            }
        }
        // What turns the body in the air has to come from the floor too.
        let now = self.compute_angular_momentum_com();
        let turn = if self.cartwheel.early_block || back {
            0.0
        } else if half != 0.0 {
            // As hard as it takes: a body that the cartwheel left further round has less to go.
            -half.signum() * TURN_HALF * (std::f32::consts::PI - self.turned_from_back(half))
        } else if self.cartwheel.keys.0 != 0.0 {
            -self.cartwheel.keys.0 * (TURN_ALONE + (if self.cartwheel.any_roll { TURN_ROUND_BENT } else { TURN_ROUND } - TURN_ALONE) * thrown)
        } else {
            0.0
        };
        let over = match (front, back) {
            (true, _) => TURN_OVER_FRONT,
            (_, true) => TURN_OVER_BACK,
            _ if self.cartwheel.any_roll => TURN_OVER_BENT,
            _ => TURN_OVER,
        };
        // Enough to come round once, and to land a little short of upright, chest over the feet.
        let around = 340.0 + (360.0 - turned).clamp(TURNS_LESS, 20.0);
        // (Folded up, the same turns the body further.)
        let rights = if self.cartwheel.early_block {
            if self.cartwheel.keys.1 { UPRIGHT_FOLDED } else { UPRIGHT_AGAIN }
        } else {
            match self.cartwheel.keys {
                (0.0, false) => UPRIGHT_AGAIN * (1.0 - thrown),
                (0.0, true) => UPRIGHT_FOLDED * (1.0 - thrown),
                _ => 0.0,
            }
        };
        let spin = wheel * (over * around / self.jump_time(up) * thrown + rights) + V::y() * turn;
        self.add_angular_momentum((spin - now) * share);
        self.cartwheel.spin = [spin.x, spin.y, spin.z];
        self.grip_soles();
    }

    /// Closing legs slow down before they meet, or they would swing past each other.
    fn close_the_legs(&mut self, dt: f32) {
        let hips = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation.inverse();
        let out = [(BodyPart::LeftThigh, -1.0), (BodyPart::RightThigh, 1.0)].map(|(thigh, side)| {
            let along = hips * (self.rigid_body_set[self.part_handle(thigh)].position().rotation * -V::y());
            (along.x * side).clamp(-1.0, 1.0).asin()
        });
        let free = match self.cartwheel.full {
            CartFullStage::OnHands => self.cartwheel_turned() < if self.cartwheel.running { RUN_CLOSES_FROM } else { CLOSES_FROM },
            CartFullStage::Rolls => true,
            CartFullStage::Down => false,
            _ => return,
        };
        let stops = if self.cartwheel.running { CLOSED[0] } else { CLOSED[1] };
        for (apart, out) in self.cartwheel.apart.iter_mut().zip(out) {
            let left = (*apart - stops).max(0.0);
            let rate = (2.0 * CLOSING_STOPS * left).sqrt().min(CLOSING);
            *apart = if free { out } else { *apart - rate * dt };
        }
    }

    fn keep_apart(&self, pose: &mut CoordinatedPoseTargets) {
        let [l, r] = self.cartwheel.apart;
        (pose.l_hip[2], pose.r_hip[2]) = (pose.l_hip[2].min(-l), pose.r_hip[2].max(r));
    }

    /// The limbs of a Cart-Full, over what they would do otherwise.
    pub(crate) fn shape_cart_full(&self, pose: &mut CoordinatedPoseTargets) {
        let head_yaw = |dir: f32, weight: f32| -> f32 {
            let y = -dir.signum() * 1.12 * weight;
            y.clamp(self.joint_limits.neck_y[0], self.joint_limits.neck_y[1])
        };
        match self.cartwheel.full {
            CartFullStage::None if self.cartwheel.landing.is_some() => self.stand_out_of_it(pose),
            CartFullStage::None
                if !self.cartwheel.running
                    || !self.cartwheel.active
                    || self.cartwheel.inverted && self.cartwheel_turned() > OVER_THE_HANDS =>
            {
                if self.cartwheel.push_waits > 0.0 && !self.cartwheel.early_block && self.cartwheel.keys.0 != 0.0 {
                    let turned = self.cartwheel_turned();
                    let w = if turned < 90.0 {
                        1.0
                    } else {
                        ((turned - 240.0) / 70.0).clamp(0.0, 1.0)
                    };
                    if w > 0.0 {
                        pose.neck[1] = head_yaw(self.cartwheel.keys.0, 0.85 * w);
                    }
                }
            }
            CartFullStage::Rolls if !self.cartwheel.running || self.cartwheel_turned() > OVER_THE_HANDS => {}
            CartFullStage::OffOneFoot(t) => self.shape_off_one_foot(t, pose),
            CartFullStage::None | CartFullStage::OnHands | CartFullStage::Rolls => {
                let turned = self.cartwheel_turned();
                let row = Wheel::at(turned);
                let side = self.cartwheel.roll_sign;
                let mut p = *pose;
                let m = |a: [f32; 3]| [a[0], a[1] * side, a[2] * side];
                p.spine = m([row.spine[0], row.spine[1], row.spine[2]]);
                let (kick, drive) = (
                    m([row.kick[0], row.kick[1], row.kick[2]]),
                    m([row.drive[0], row.drive[1], row.drive[2]]),
                );
                if side > 0.0 {
                    (p.r_hip, p.r_knee_x, p.l_hip, p.l_knee_x) = (kick, row.kick[3], drive, row.drive[3]);
                } else {
                    (p.l_hip, p.l_knee_x, p.r_hip, p.r_knee_x) = (kick, row.kick[3], drive, row.drive[3]);
                }
                if !self.cartwheel.running {
                    // From standing the body is sideways all the way, and its legs stay as wide as they swung up.
                    let u = 1.0 - ((turned - CLOSES_FROM) / CLOSES_IN).clamp(0.0, 1.0);
                    let wide = blend(&p, pose, u);
                    (p.l_hip, p.l_knee_x, p.r_hip, p.r_knee_x) = (wide.l_hip, wide.l_knee_x, wide.r_hip, wide.r_knee_x);
                }
                if self.cartwheel.full == CartFullStage::OnHands {
                    self.keep_apart(&mut p);
                }
                // The elbows give under the weight, as everyone's do.
                let give = ELBOWS_GIVE * ((turned - ELBOWS_GIVE_FROM) / 25.0).clamp(0.0, 1.0);
                (p.l_elbow_x, p.r_elbow_x) = (p.l_elbow_x.max(give), p.r_elbow_x.max(give));
                if let Some((i, spot)) = self.cartwheel.stance {
                    let (hip, knee) = self.leg_to(i, self.stance_sole(i, spot));
                    if i == 0 {
                        (p.l_hip, p.l_knee_x) = (hip, knee)
                    } else {
                        (p.r_hip, p.r_knee_x) = (hip, knee)
                    }
                }
                *pose = blend(pose, &p, if turned > 330.0 { 0.3 } else { (0.3 + turned / 60.0).min(1.0) });
            }
            CartFullStage::Down => {
                let turned = self.cartwheel_turned();
                Shape::at(OVER, turned).put(pose, 1.0);
                self.keep_apart(pose);
                if !self.cartwheel.early_block && self.cartwheel.keys.0 != 0.0 {
                    let w = if turned < 90.0 {
                        1.0
                    } else {
                        ((turned - 240.0) / 70.0).clamp(0.0, 1.0)
                    };
                    if w > 0.0 {
                        pose.neck[1] = head_yaw(self.cartwheel.keys.0, 0.85 * w);
                    }
                }
            }
            CartFullStage::OnFeet(t) => {
                Shape::at(PUSH, (t + 0.03) / PUSH_TIME).put(pose, 1.0);
                if !self.cartwheel.early_block && self.cartwheel.keys.0 != 0.0 {
                    pose.neck[1] = head_yaw(self.cartwheel.keys.0, 0.94);
                }
            }
            CartFullStage::Twist(t) => {
                let u = t / self.cartwheel.flight.max(0.3);
                let folds = if self.cartwheel.any_roll { AIR_BENT } else { AIR };
                let k = folds.partition_point(|r| r.0 <= u).clamp(1, folds.len() - 1);
                let (a, b) = (folds[k - 1], folds[k]);
                let share = ((u - a.0) / (b.0 - a.0)).clamp(0.0, 1.0);
                let open = self.cartwheel.open;
                let lean = (360.0 - self.cartwheel_turned()).to_radians() - self.turns_over() * self.time_to_the_feet();
                let ahead = REACHES * (lean - REACHES_FROM.to_radians()).clamp(-0.7, 0.7);
                let land = [LANDING_HIP + ahead, LANDING_KNEE];
                let leg: [f32; 2] = std::array::from_fn(|i| {
                    let tucked = a.1[i] + (b.1[i] - a.1[i]) * share;
                    tucked + (land[i] - tucked) * open
                });
                // Without a flip the body does what it does in any jump, and with a tuck what it does in a front flip.
                let mut before = *pose;
                if self.cartwheel.thrown > 0.5 {
                    let ball = BALL.mix(BENT, self.cartwheel.bent);
                    LONG.mix(ball, self.cartwheel.ball).put(&mut before, 1.0);
                }
                if self.cartwheel.thrown < 0.5 && !self.cartwheel.early_block && self.cartwheel.keys.0 != 0.0 && self.cartwheel.landing.is_none() {
                    TOP.put(&mut before, 1.0);
                }
                if self.cartwheel.front {
                    *pose = blend(&before, pose, self.cartwheel.wrap);
                    let mut land = *pose;
                    let mut opened = OPENED;
                    opened.leg[0] -= FRONT_REACHES * (lean - FRONT_REACHES_FROM.to_radians()).clamp(-0.7, 0.7);
                    opened.mix(KICKED, self.cartwheel.kicked).put(&mut land, 1.0);
                    *pose = blend(pose, &land, open);
                    return;
                }
                if self.cartwheel.back_tuck {
                    let mut land = *pose;
                    let back_open = s(-0.45, -0.10, [0.54, 0.59, 0.80], [0.85, -0.85]);
                    back_open.put(&mut land, 1.0);
                    let open_s = open * open * (3.0 - 2.0 * open);
                    *pose = blend(&before, &land, open_s);
                    return;
                }
                (
                    p_leg(&mut pose.l_hip, &mut pose.l_knee_x, leg, -0.03),
                    p_leg(&mut pose.r_hip, &mut pose.r_knee_x, leg, 0.03),
                );
                // Arms in for the twist, out again to stop it (symmetric landing reach for back tuck).
                let open = self.cartwheel.open;
                let open = open * open * (3.0 - 2.0 * open);
                let ready = [-1.0, 1.0].map(|side: f32| {
                    let [x, y, z] = landed_arm(OUT_OF_A_FULL.arm, side);
                    [x, y, z, LANDED_ELBOW]
                });
                let wrap = if self.cartwheel.back_tuck { ready } else { arms_to_the_side(self.cartwheel.queued_twist) };
                let m = |i: usize, j: usize| wrap[i][j] + (ready[i][j] - wrap[i][j]) * open;
                (pose.l_shoulder, pose.l_elbow_x) = ([m(0, 0), m(0, 1), m(0, 2)], m(0, 3));
                (pose.r_shoulder, pose.r_elbow_x) = ([m(1, 0), m(1, 1), m(1, 2)], m(1, 3));
                pose.spine = [-0.08 + (LANDING_SPINE + 0.08) * open, 0.0, 0.0];
                pose.neck[0] = 0.15 + (LANDING_NECK - 0.15) * open;
                let on = self.cartwheel.wrap.max(if self.cartwheel.thrown > 0.5 { open } else { 0.0 });
                *pose = blend(&before, pose, on);
                if !self.cartwheel.early_block && !self.cartwheel.back_tuck && self.cartwheel.keys.0 != 0.0 {
                    pose.neck[1] = head_yaw(self.cartwheel.keys.0, 1.0 - open);
                }
            }
        }
    }
}

/// 1 at touchdown, 0 once `gone` (s) has passed.
fn fades(t: f32, gone: f32) -> f32 {
    let u = (1.0 - t / gone).clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u)
}

/// The landing: chest over the thighs, eyes on the floor, hips and knees give way, and then the legs and the back
/// push the body up. It only sets aims. Whoever keeps the body on its feet does the pushing, through the soles.
impl ParkourWorld {
    fn lands_as(&self) -> &'static Landing {
        if self.cartwheel.thrown < 0.5 && self.cartwheel.twist[1].abs() > 1.5 {
            &OUT_OF_A_TURN
        } else if self.cartwheel.thrown < 0.5 {
            &OUT_OF_A_JUMP
        } else if self.cartwheel.front {
            &OUT_OF_A_FRONT
        } else if self.cartwheel.back_tuck {
            &OUT_OF_A_BACK
        } else {
            &OUT_OF_A_FULL
        }
    }

    pub(crate) fn follow_landing(&mut self, dt: f32) {
        let Some(t) = self.cartwheel.landing else {
            let down = self.foot_support().clearance.iter().any(|c| *c < 0.02);
            if down && self.fall.phase == FallPhase::Recovering && matches!(self.cartwheel.full, CartFullStage::Twist(_)) {
                (self.cartwheel.full, self.cartwheel.full_flight) = (CartFullStage::None, false);
            }
            return;
        };
        let k = self.lands_as();
        let over = t > k.lean[1].max(k.gives[1])
            || self.fall.phase.is_down()
            || self.push.is_pushing()
            || self.cartwheel.active
            || self.safety_roll.is_active()
            || self.vault.is_active();
        let landed = t > 0.0 || self.foot_support().clearance.iter().any(|c| *c < 0.02);
        if landed && self.fall.phase == FallPhase::Recovering {
            // The flight is over, also for whoever takes the body back once it stands.
            (self.cartwheel.full, self.cartwheel.full_flight) = (CartFullStage::None, false);
        }
        self.cartwheel.landing = (!over).then_some(if landed { t + dt } else { 0.0 });
    }

    /// Which way is up for the trunk, and how much lower the hips stay.
    pub(crate) fn cart_full_landing(&self) -> Option<(V, f32)> {
        let t = self.cartwheel.landing?;
        let ahead = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
        let k = self.lands_as();
        let lean = k.lean[0] * fades(t, k.lean[1]);
        Some((V::y() * lean.cos() + ahead * lean.sin(), k.gives[0] * fades(t, k.gives[1])))
    }

    /// What is left of the twist at touchdown would turn the hips on over the feet. The soles turn them back in line (Nm).
    pub(crate) fn cart_full_turns_back(&self) -> f32 {
        if self.cartwheel.landing.is_none() {
            return 0.0;
        }
        let front = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation * -V::z();
        let off = crate::physics::wrap_pi(self.facing_yaw - (-front.x).atan2(-front.z));
        off * TURNS_BACK
    }

    /// Arms, back and head while it fights for its balance. Arms that have to save it do that.
    pub(crate) fn shape_cart_full_landing(&self, pose: &mut JointPose, trouble: f32) -> bool {
        let Some(t) = self.cartwheel.landing else { return false };
        let k = self.lands_as();
        let w = fades(t, k.lean[1]);
        let arms = w * (1.0 - 0.6 * ((trouble - 0.6) / 0.4).clamp(0.0, 1.0));
        let m = |a: f32, b: f32, w: f32| a + (b - a) * w;
        for (i, side) in [-1.0, 1.0].into_iter().enumerate() {
            let to = landed_arm(k.arm, side);
            pose.shoulder[i] = std::array::from_fn(|a| m(pose.shoulder[i][a], to[a], arms));
            pose.elbow[i] = m(pose.elbow[i], k.elbow, arms);
        }
        pose.spine[0] = m(pose.spine[0], k.spine, w);
        pose.neck[0] = m(pose.neck[0], LANDING_NECK, w);
        true
    }

    /// The same, when nothing had to be saved.
    fn stand_out_of_it(&self, pose: &mut CoordinatedPoseTargets) {
        let (Some(t), Some((up, low))) = (self.cartwheel.landing, self.cart_full_landing()) else {
            return;
        };
        if self.fall.phase != FallPhase::None {
            return;
        }
        let k = self.lands_as();
        let w = fades(t, k.lean[1]);
        let m = |a: f32, b: f32| a + (b - a) * w;
        pose.target_torso_up = [up.x, up.y, up.z];
        pose.target_pelvis_height -= low;
        if self.cartwheel.thrown < 0.5 {
            let squat = (low / 0.55).clamp(0.0, 1.0) * (t / 0.16).clamp(0.0, 1.0);
            pose.l_hip[0] = pose.l_hip[0].max(0.30 * squat);
            pose.r_hip[0] = pose.r_hip[0].max(0.30 * squat);
            pose.l_knee_x = pose.l_knee_x.min(-0.40 * squat);
            pose.r_knee_x = pose.r_knee_x.min(-0.40 * squat);
        }
        (pose.spine[0], pose.neck[0]) = (m(pose.spine[0], k.spine), m(pose.neck[0], LANDING_NECK));
        let (l, r) = (landed_arm(k.arm, -1.0), landed_arm(k.arm, 1.0));
        pose.l_shoulder = std::array::from_fn(|a| m(pose.l_shoulder[a], l[a]));
        pose.r_shoulder = std::array::from_fn(|a| m(pose.r_shoulder[a], r[a]));
        (pose.l_elbow_x, pose.r_elbow_x) = (m(pose.l_elbow_x, k.elbow), m(pose.r_elbow_x, k.elbow));
    }
}

/// How the body stands out of the flight: lean, how much the legs give, and the pose.
struct Landing {
    lean: [f32; 2],
    gives: [f32; 2],
    spine: f32,
    arm: [f32; 2],
    elbow: f32,
}

const OUT_OF_A_FULL: Landing = Landing {
    lean: [STANDS_LEAN, LEAN_GONE],
    gives: [GIVES, GIVES_GONE],
    spine: LANDED_SPINE,
    arm: [LANDED_ARM, LANDED_OUT],
    elbow: LANDED_ELBOW,
};

/// Out of a round-off back tuck: less squat than a twisting full so the hips stay upright over the feet.
const OUT_OF_A_BACK: Landing = Landing {
    lean: [0.42, 0.70],
    gives: [0.30, 0.65],
    spine: -0.52,
    arm: [LANDED_ARM, LANDED_OUT],
    elbow: LANDED_ELBOW,
};

/// As out of any front flip.
const OUT_OF_A_FRONT: Landing = Landing {
    lean: [0.213, 1.151],
    gives: [0.295, 0.515],
    spine: -FRONT.land_spine,
    arm: [FRONT.land_arm, FRONT.land_out],
    elbow: FRONT.land_elbow,
};

/// Turned around by the head alone: some of that turn is still there, and a deep squat would tip over with it.
const OUT_OF_A_TURN: Landing = Landing { lean: [0.580, 0.437], gives: [0.292, 0.400], spine: -0.446, arm: [0.812, 0.45], elbow: 0.7 };

/// The knees bend to about a right angle, as they do under anyone who comes down from this high.
const OUT_OF_A_JUMP: Landing = Landing { lean: [0.553, 0.972], gives: [0.597, 0.577], spine: -0.484, arm: [0.949, 0.45], elbow: 0.7 };

fn landed_arm([up, out]: [f32; 2], side: f32) -> [f32; 3] {
    crate::falling::aim_arm(vector![side * out.sin(), -up.cos() * out.cos(), -up.sin() * out.cos()])
}

fn p_leg(hip: &mut [f32; 3], knee: &mut f32, leg: [f32; 2], out: f32) {
    (*hip, *knee) = ([leg[0], 0.0, out], leg[1]);
}

fn blend(a: &CoordinatedPoseTargets, b: &CoordinatedPoseTargets, u: f32) -> CoordinatedPoseTargets {
    let m = |a: f32, b: f32| a + (b - a) * u;
    let m3 = |a: [f32; 3], b: [f32; 3]| std::array::from_fn(|i| m(a[i], b[i]));
    CoordinatedPoseTargets {
        spine: m3(a.spine, b.spine),
        neck: m3(a.neck, b.neck),
        l_shoulder: m3(a.l_shoulder, b.l_shoulder),
        r_shoulder: m3(a.r_shoulder, b.r_shoulder),
        l_elbow_x: m(a.l_elbow_x, b.l_elbow_x),
        r_elbow_x: m(a.r_elbow_x, b.r_elbow_x),
        l_hip: m3(a.l_hip, b.l_hip),
        r_hip: m3(a.r_hip, b.r_hip),
        l_knee_x: m(a.l_knee_x, b.l_knee_x),
        r_knee_x: m(a.r_knee_x, b.r_knee_x),
        ..*a
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_body_that_has_sunk_low_can_not_jump_high() {
        let speed = |lower: f32| {
            let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
            for h in w.rig.bodies {
                let rb = &mut w.rigid_body_set[h];
                let at = rb.translation() - V::y() * lower;
                rb.set_translation(at, true);
            }
            w.jump_with(w.stands_over_the_feet())
        };
        let (stands, half, lies) = (speed(0.20), speed(0.44), speed(0.55));
        assert!((stands - JUMP).abs() < 0.01, "hips up over the feet: the whole jump, {stands} m/s");
        assert!(half < stands - 0.5 && half > lies, "half way down: {half} m/s");
        assert!((lies - HOP).abs() < 0.01, "sunk between bent legs: a hop, {lies} m/s");
    }
}
