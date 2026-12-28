//! The Cart-Full after the hands: down onto both feet, a jump off them, and a full twist.
//!
//! The way the limbs move follows two recorded people (CMU motion capture, trials 88_05: a cartwheel
//! straight into a back flip off both feet, and 88_02: a back flip with a full twist). Between the
//! hands and the feet, and after the jump, nothing touches the floor, and so nothing here pushes the
//! body then: it folds and opens, and gravity does the rest.

use rapier3d::prelude::*;

use crate::falling::{FallPhase, JointPose};
use crate::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry};
use crate::subconscious::CoordinatedPoseTargets;

type V = Vector<Real>;

/// How long both feet push at the floor (s). The recorded pushes last 0.15 to 0.17 s.
const PUSH_TIME: f32 = 0.16;
/// Speed the jump leaves the floor with, up and along the run (m/s).
const JUMP: f32 = 4.22;
const JUMP_ALONG: f32 = 0.59;
/// The toes leave the floor this long after the legs are straight (s), and reach this far below the soles (m).
const TOES_LEAVE: f32 = 0.01;
const TOES_REACH: f32 = 0.09;
/// How much of a turn over and of a twist the feet get out of the floor.
const TURN_OVER: f32 = 0.1434;
const TURN_ROUND: f32 = 23.0;
/// How far the arms and head steer the twist on in the air (1 is all the way).
const STEER: f32 = 1.0;
/// How far the hips twist before the floor comes (deg), and how long before that they should be round (s): then the
/// arms bring the body back in line, and it comes down square to the way it goes.
const TWISTS: f32 = 380.0;
const TWISTED_BY: f32 = 0.2;
/// How far the trunk has turned over when the feet leave the floor (deg).
const TAKEOFF_LEAN: f32 = 342.7;
/// The hands leave the floor when the trunk has turned over this far (deg)...
const HANDS_LEAVE: f32 = 242.0;
/// ...with a push that sends the shoulders up at no more than this (m/s).
const HAND_PUSH: f32 = 0.3;
/// The body stays wrapped until this long before the feet come down, the middle of it this high (s, m), and then takes
/// this long to open (s). What it turns over with then is held against the inertia of the opened body (kg m2).
const OPENS_BEFORE: f32 = 0.10;
const LANDS_AT: f32 = 0.85;
const OPEN_INERTIA: f32 = 9.0;
const OPENING_TIME: f32 = 0.12;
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
/// Hip and knee that reach for the floor at the end.
const LANDING_HIP: f32 = 1.77;
/// The legs reach further ahead by this much for every degree the hips will lean more than this (deg) at touchdown,
/// so the feet come down under the body.
const REACHES: f32 = 1.29;
const REACHES_FROM: f32 = 20.0;
const LANDING_KNEE: f32 = -0.5;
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
pub(crate) const OVER_THE_HANDS: f32 = 190.0;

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
        [-0.26, -0.36, 0.02, -0.53],
        [-0.05, -0.06, -0.88, 0.04],
    ),
    w(
        168.0,
        0.86,
        -76.0,
        319.0,
        [0.22, -0.04, 0.24],
        [0.66, -0.10, 0.12],
        [-0.29, -0.37, 0.03, -0.48],
        [-0.22, -0.16, -0.63, 0.01],
    ),
    w(
        180.0,
        0.85,
        -86.0,
        299.0,
        [0.28, -0.03, 0.12],
        [0.64, -0.08, 0.10],
        [-0.27, -0.36, 0.08, -0.45],
        [-0.28, -0.11, -0.37, -0.05],
    ),
    w(
        192.0,
        0.85,
        -100.0,
        276.0,
        [0.30, -0.02, -0.03],
        [0.65, -0.06, 0.07],
        [-0.11, -0.36, 0.19, -0.46],
        [-0.14, -0.02, -0.06, -0.20],
    ),
    w(
        204.0,
        0.85,
        -117.0,
        267.0,
        [0.22, -0.01, -0.16],
        [0.65, -0.02, 0.02],
        [0.25, -0.33, 0.22, -0.52],
        [0.22, -0.05, 0.16, -0.36],
    ),
    w(
        216.0,
        0.84,
        -135.0,
        287.0,
        [0.07, -0.05, -0.19],
        [0.59, 0.02, -0.02],
        [0.68, -0.31, 0.14, -0.55],
        [0.62, -0.15, 0.16, -0.40],
    ),
    w(
        228.0,
        0.82,
        -148.0,
        345.0,
        [-0.07, -0.08, -0.12],
        [0.52, 0.02, -0.04],
        [1.03, -0.30, -0.02, -0.58],
        [0.91, -0.12, 0.07, -0.44],
    ),
    w(
        240.0,
        0.79,
        -156.0,
        408.0,
        [-0.17, -0.06, -0.07],
        [0.49, 0.01, -0.02],
        [1.24, -0.26, -0.09, -0.64],
        [1.08, -0.08, 0.02, -0.50],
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
    (0.12, [0.20, -1.10]),
    (0.25, [0.55, -1.80]),
    (0.60, [0.95, -1.95]),
    (1.0, [0.95, -1.95]),
];
/// Arms wrapped around the chest: left and right shoulder and elbow.
const WRAP: [[f32; 4]; 2] = [[0.20, -0.62, -0.34, 2.14], [0.04, 0.72, 0.30, 2.18]];

/// The trunk turned over by `turned`, with its chest turned by `chest` from the way of the run (deg).
fn facing(turned: f32, chest: f32, way: V, wheel: V) -> Rotation<Real> {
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

    /// A Cart-Full stays wrapped until just before the feet come down.
    pub(crate) fn cart_full_opens(&self) -> Option<bool> {
        let CartFullStage::Twist(t) = self.cartwheel.full else {
            return None;
        };
        Some(t > 0.4 * self.cartwheel.flight && self.time_to_the_feet() < OPENS_BEFORE)
    }

    pub(crate) fn cart_full_comes_round(&self, time: f32) -> Option<f32> {
        matches!(self.cartwheel.full, CartFullStage::Twist(_)).then(|| {
            let turns = self.turns_over() * time;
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

    /// How far the arms tilt the body for the twist (1 is all the way): as far as it takes to come round in time, and
    /// back in line after that.
    fn steers_the_twist(&self) -> f32 {
        let l = self.compute_angular_momentum_com();
        let rb = &self.rigid_body_set[self.part_handle(BodyPart::Pelvis)];
        let up = rb.position().rotation * V::y();
        let around = -self.cartwheel.queued_twist.signum();
        let rate = (rb.angvel().dot(&up) * around).max(1.0);
        let left = TWISTS.to_radians() - self.cartwheel.twist[1];
        let need = left / (self.time_to_the_feet() - TWISTED_BY).max(0.02);
        let tilt = up.dot(&l) / l.norm().max(1.0) * around / crate::push_off::TWIST_TILT;
        (tilt.max(0.05) * need / rate).clamp(0.0, STEER)
    }

    /// How fast the opened body turns over (rad/s).
    fn turns_over(&self) -> f32 {
        let wheel = V::y().cross(&V::from(self.cartwheel.travel_dir));
        self.compute_angular_momentum_com().dot(&wheel) / OPEN_INERTIA
    }

    /// How firmly the hips hold the legs, and their damping. In the twist they have to hold them together.
    pub(crate) fn cart_full_legs(&self) -> Option<[f32; 2]> {
        match self.cartwheel.full {
            CartFullStage::None => None,
            CartFullStage::Twist(_) => Some([24000.0, 280.0]),
            CartFullStage::Down => Some([14000.0, 200.0]),
            _ => Some([26000.0, 270.0]),
        }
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
        if matches!(
            self.cartwheel.full,
            CartFullStage::OnHands | CartFullStage::Down | CartFullStage::OnFeet(_)
        ) {
            if input.head_turn.abs() > 0.1 {
                self.cartwheel.queued_twist = input.head_turn;
            }
            (input.head_turn, input.arm_tuck) = (0.0, false);
        } else if let CartFullStage::Twist(_) = self.cartwheel.full {
            // From then on it takes a set time, however long the keys are held.
            let turning = !self.push.opening;
            input.head_turn = self.cartwheel.queued_twist.signum() * self.steers_the_twist();
            input.arm_tuck = turning;
        }
    }

    /// The push was pressed on the hands.
    pub(crate) fn begin_cart_full(&mut self) {
        self.cartwheel.full = CartFullStage::OnHands;
    }

    /// A run into a cartwheel: the pushing foot, and then the hands, carry the body over. With neither on
    /// the floor nothing pushes at it.
    pub(crate) fn carry_over_hands(&mut self, dt: f32) {
        let turned = self.cartwheel_turned();
        self.step_stance(turned);
        if !self.has_a_hold() {
            return;
        }
        let row = Wheel::at(turned);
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
        let ahead = Wheel::at(turned + 6.0);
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
    fn grip_soles(&mut self) {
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
        match self.cartwheel.full {
            CartFullStage::None => {}
            CartFullStage::OnHands => {
                let off = palms.iter().all(|c| *c > 0.10);
                if (turned > HANDS_LEAVE && turned < 330.0) || (off && turned > 195.0 && turned < 330.0) {
                    self.cartwheel.full = CartFullStage::Down;
                    self.cartwheel.clear_entry();
                    self.cartwheel.hand_push_cooldown = 0.60;
                    self.cartwheel.recent_hand_plant_timer = 0.0;
                    // A light push off the hands: the floor stops the fall of the shoulders, no more.
                    let v = *self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].linvel();
                    let up = HAND_PUSH;
                    if !off && v.y < up {
                        for &h in &self.rig.bodies {
                            let rb = &mut self.rigid_body_set[h];
                            let lv = *rb.linvel();
                            rb.set_linvel(lv + V::y() * (up - v.y), true);
                        }
                    }
                }
                self.cartwheel.rebound_timer = 0.78;
                self.cartwheel.snapdown_timer = 0.0;
            }
            CartFullStage::Down => {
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
                }
            }
            CartFullStage::OnFeet(t) => {
                self.turn_facing_back(dt);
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
                    self.cartwheel.open = 0.0;
                    self.cartwheel.twist = [self.hips_face(), 0.0];
                    self.cartwheel.flight = self.jump_time(self.compute_com_state().1.y);
                }
            }
            CartFullStage::Twist(t) => {
                let landed = t > 0.25 && telem.feet_grounded;
                if t < TOES_LEAVE && soles.iter().any(|c| *c < TOES_REACH) {
                    // The toes are the last to leave the floor, and what they do there still counts.
                    let short = V::from(self.cartwheel.spin) - self.compute_angular_momentum_com();
                    self.add_angular_momentum(short);
                    self.push.flight_l = None;
                }
                let (face, [was, twisted]) = (self.hips_face(), self.cartwheel.twist);
                let around = -self.cartwheel.queued_twist.signum();
                self.cartwheel.twist = [face, twisted + crate::physics::wrap_pi(face - was) * around];
                if self.push.opening && self.cartwheel.landing.is_none() {
                    self.cartwheel.landing = Some(0.0);
                }
                self.cartwheel.full = if self.cartwheel.full_flight && !landed {
                    CartFullStage::Twist(t + dt)
                } else {
                    CartFullStage::None
                };
                if self.push.opening {
                    self.cartwheel.open = (self.cartwheel.open + dt / OPENING_TIME).min(1.0);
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
        let left = (PUSH_TIME - t).max(dt);
        let share = (dt / left).clamp(0.0, 1.0);
        let up = JUMP * self.push_effort();
        let want_v = way * (JUMP_ALONG + (telem.speed_horiz * 0.016).min(0.06)) + V::y() * up;
        let trunk = [BodyPart::Pelvis, BodyPart::Torso, BodyPart::Head];
        // The trunk comes up over the feet and square to the run.
        let rate = ((TAKEOFF_LEAN - turned).to_radians() / left).clamp(-2.0, 14.0);
        let want = facing(turned, 180.0 * self.cartwheel.roll_sign, way, wheel);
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
        let twist = if self.cartwheel.queued_twist.abs() > 0.1 {
            -self.cartwheel.queued_twist.signum()
        } else {
            self.cartwheel.roll_sign
        };
        // Enough to come round once, and to land a little short of upright, chest over the feet.
        let around = 340.0 + (360.0 - turned).clamp(-20.0, 20.0);
        let spin = wheel * (TURN_OVER * around / self.jump_time(up)) + V::y() * (twist * TURN_ROUND);
        self.add_angular_momentum((spin - now) * share);
        self.cartwheel.spin = [spin.x, spin.y, spin.z];
        self.grip_soles();
    }

    /// The limbs of a Cart-Full, over what they would do otherwise.
    pub(crate) fn shape_cart_full(&self, pose: &mut CoordinatedPoseTargets) {
        match self.cartwheel.full {
            CartFullStage::None if self.cartwheel.landing.is_some() => self.stand_out_of_it(pose),
            CartFullStage::None
                if !self.cartwheel.running
                    || !self.cartwheel.active
                    || self.cartwheel.inverted && self.cartwheel_turned() > OVER_THE_HANDS => {}
            CartFullStage::None | CartFullStage::OnHands => {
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
            CartFullStage::Down => Shape::at(OVER, self.cartwheel_turned()).put(pose, 1.0),
            CartFullStage::OnFeet(t) => Shape::at(PUSH, (t + 0.03) / PUSH_TIME).put(pose, 1.0),
            CartFullStage::Twist(t) => {
                let u = t / self.cartwheel.flight.max(0.3);
                let k = AIR.partition_point(|r| r.0 <= u).clamp(1, AIR.len() - 1);
                let (a, b) = (AIR[k - 1], AIR[k]);
                let s = ((u - a.0) / (b.0 - a.0)).clamp(0.0, 1.0);
                let open = self.cartwheel.open;
                let lean = (360.0 - self.cartwheel_turned()).to_radians() - self.turns_over() * self.time_to_the_feet();
                let ahead = REACHES * (lean - REACHES_FROM.to_radians()).clamp(-0.7, 0.7);
                let land = [LANDING_HIP + ahead, LANDING_KNEE];
                let leg: [f32; 2] = std::array::from_fn(|i| {
                    let tucked = a.1[i] + (b.1[i] - a.1[i]) * s;
                    tucked + (land[i] - tucked) * open
                });
                (
                    p_leg(&mut pose.l_hip, &mut pose.l_knee_x, leg, -0.03),
                    p_leg(&mut pose.r_hip, &mut pose.r_knee_x, leg, 0.03),
                );
                // Arms in for the twist, out again to stop it.
                let open = self.cartwheel.open;
                let open = open * open * (3.0 - 2.0 * open);
                let ready = [-1.0, 1.0].map(|side: f32| {
                    let [x, y, z] = landed_arm(side);
                    [x, y, z, LANDED_ELBOW]
                });
                let m = |i: usize, j: usize| WRAP[i][j] + (ready[i][j] - WRAP[i][j]) * open;
                (pose.l_shoulder, pose.l_elbow_x) = ([m(0, 0), m(0, 1), m(0, 2)], m(0, 3));
                (pose.r_shoulder, pose.r_elbow_x) = ([m(1, 0), m(1, 1), m(1, 2)], m(1, 3));
                pose.spine = [-0.08 + (LANDING_SPINE + 0.08) * open, 0.0, 0.0];
                pose.neck[0] = 0.15 + (LANDING_NECK - 0.15) * open;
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
    pub(crate) fn follow_landing(&mut self, dt: f32) {
        let Some(t) = self.cartwheel.landing else { return };
        let over = t > LEAN_GONE.max(GIVES_GONE)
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
        let lean = STANDS_LEAN * fades(t, LEAN_GONE);
        Some((V::y() * lean.cos() + ahead * lean.sin(), GIVES * fades(t, GIVES_GONE)))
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
        let w = fades(t, LEAN_GONE);
        let arms = w * (1.0 - 0.6 * ((trouble - 0.6) / 0.4).clamp(0.0, 1.0));
        let m = |a: f32, b: f32, w: f32| a + (b - a) * w;
        for (i, side) in [-1.0, 1.0].into_iter().enumerate() {
            let to = landed_arm(side);
            pose.shoulder[i] = std::array::from_fn(|k| m(pose.shoulder[i][k], to[k], arms));
            pose.elbow[i] = m(pose.elbow[i], LANDED_ELBOW, arms);
        }
        pose.spine[0] = m(pose.spine[0], LANDED_SPINE, w);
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
        let w = fades(t, LEAN_GONE);
        let m = |a: f32, b: f32| a + (b - a) * w;
        pose.target_torso_up = [up.x, up.y, up.z];
        pose.target_pelvis_height -= low;
        (pose.spine[0], pose.neck[0]) = (m(pose.spine[0], LANDED_SPINE), m(pose.neck[0], LANDING_NECK));
        let (l, r) = (landed_arm(-1.0), landed_arm(1.0));
        pose.l_shoulder = std::array::from_fn(|k| m(pose.l_shoulder[k], l[k]));
        pose.r_shoulder = std::array::from_fn(|k| m(pose.r_shoulder[k], r[k]));
        (pose.l_elbow_x, pose.r_elbow_x) = (m(pose.l_elbow_x, LANDED_ELBOW), m(pose.r_elbow_x, LANDED_ELBOW));
    }
}

fn landed_arm(side: f32) -> [f32; 3] {
    let (up, out) = (LANDED_ARM, LANDED_OUT);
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
