//! What a body on the floor does until it gets up.
//!
//! Nobody here is ever knocked out. A body that is down first takes the blow with its arms and legs
//! (`falling.rs`), and then holds itself: the chest comes up onto the elbows or the hands, the head off the
//! floor to look around, and the legs come in under it. Only joints work here, against the floor under
//! elbows, hands, hips and feet. Standing up still takes the get up input.

use rapier3d::prelude::*;

use crate::falling::JointPose;
use crate::physics::{BodyPart, ParkourWorld};

type V = Vector<Real>;

/// The body gathers itself this long after it came down (s), this much later after a hard fall, and takes
/// this long to do it.
const FROM: f32 = 0.12;
const HARDER: f32 = 0.20;
const OVER: f32 = 0.45;
/// How far the trunk comes up from lying (rad above the floor): on the front, on the back, on a side, and at
/// most when it sits.
const ON_FRONT: f32 = 0.45;
const ON_BACK: f32 = 0.70;
const ON_SIDE: f32 = 0.55;
const SITS: f32 = 0.88;
/// How far below the floor an elbow is aimed that props the chest up (m).
const PUSHES: f32 = 0.07;
/// Twist of the waist (rad) that brings the chest from a side over to the front.
const ROLLS: f32 = 0.55;
/// Muscles: how hard they pull (N m/rad), how hard they brake (N m s/rad), the most they can do (N m).
const WAIST: [f32; 3] = [420.0, 38.0, 190.0];
const SHOULDER: [f32; 3] = [300.0, 22.0, 130.0];
const ELBOW: [f32; 3] = [120.0, 8.0, 60.0];
const HIP: [f32; 3] = [130.0, 12.0, 110.0];
const KNEE: [f32; 3] = [70.0, 6.0, 60.0];
/// What is left of them right after the blow, and how fast they move a limb at most (rad/s).
const STILL_TENSE: f32 = 0.35;
const QUICKEST: f32 = 6.0;

fn smooth(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

fn flat(v: V) -> V {
    vector![v.x, 0.0, v.z]
}

/// How the body lies, from 0 to 1 each: on the front, on the back, on a side, sitting.
#[derive(Debug, Clone, Copy)]
struct Lies {
    front: f32,
    back: f32,
    side: f32,
    sits: f32,
}

impl ParkourWorld {
    /// How far a body that is down holds itself again (0 to 1).
    pub(crate) fn gathers_itself(&self) -> f32 {
        let hard = smooth((self.fall.impact_speed - 5.0) / 5.0);
        let later = smooth((self.fall.time - FROM - HARDER * hard) / OVER);
        // Whoever comes down sitting stays sitting, with the hands going back for the floor at once.
        let sits = self.lies().sits * smooth(self.fall.time / 0.12);
        later.max(if self.collisions.thrown { 0.0 } else { sits })
    }

    fn turned(&self, part: BodyPart) -> Rotation<Real> {
        self.rigid_body_set[self.part_handle(part)].position().rotation
    }

    fn lies(&self) -> Lies {
        let trunk = self.turned(BodyPart::Torso);
        let (up, chest) = ((trunk * Vector::y()).y, (trunk * -Vector::z()).y);
        let sits = smooth((up - 0.45) / 0.25);
        let front = smooth((-chest - 0.15) / 0.45);
        let back = smooth((chest - 0.15) / 0.45);
        Lies { front: front * (1.0 - sits), back: back * (1.0 - sits), side: (1.0 - front - back).max(0.0) * (1.0 - sits), sits }
    }

    /// Joint targets of a body that is awake on the floor.
    pub(crate) fn floor_pose(&self) -> JointPose {
        let lies = self.lies();
        let time = self.fall.time;
        let floor = self.fall.floor;
        let (hips, trunk) = (self.turned(BodyPart::Pelvis), self.turned(BodyPart::Torso));
        let (up, chest, right) = (trunk * Vector::y(), trunk * -Vector::z(), trunk * Vector::x());
        // Along the floor: toward the head, and ahead of the chest.
        let ahead = flat(chest).try_normalize(0.15);
        let headward = flat(up).try_normalize(0.15).or(ahead.map(|a| -a)).unwrap_or(-Vector::z());
        let ahead = ahead.unwrap_or(-headward);
        // It breathes, and looks around.
        let breath = 0.025 * (time * 2.2).sin();

        // The trunk comes up toward the head's end.
        let above = up.y.clamp(-1.0, 1.0).asin();
        let want = lies.front * ON_FRONT + lies.back * ON_BACK + lies.side * ON_SIDE + lies.sits * above.min(SITS) + breath;
        let lift = up.cross(&Vector::y()).try_normalize(1e-3).unwrap_or(right) * (want - above).clamp(-0.6, 0.9);
        let spine = hips.inverse() * (Rotation::new(lift) * trunk);
        let l = self.joint_limits;
        let (x, y, z) = spine.euler_angles();
        let within = |a: f32, l: [f32; 2]| a.clamp(l[0] + 0.12, l[1] - 0.12);
        let over = ROLLS * lies.side * right.y.signum();
        let spine = [within(x, l.spine_x), within(0.4 * y + over, l.spine_y), within(z, l.spine_z)];

        let mut pose = JointPose { spine, ..Default::default() };

        // Arms: the elbows go under the shoulders and the forearms lie down, or the hands stand behind a body
        // that sits.
        for side in 0..2 {
            let out = [-1.0, 1.0][side];
            let aside = flat(right * out).try_normalize(0.15).unwrap_or(ahead * 0.0);
            // On a side the lower arm comes out from under the chest and the other one reaches over in front of it,
            // which rolls the body onto its front.
            let lower = smooth(0.5 - right.y * out / 0.5);
            let down = -Vector::y();
            let elbow_side = (ahead + headward * 0.6 + down * 0.3) * lower + (ahead + down * 0.7) * (1.0 - lower);
            let bend_side = (headward + ahead * 0.3) * lower + (down + headward * 0.3) * (1.0 - lower);
            let behind = -ahead;
            // An elbow goes under its shoulder as far as there is room, and pushes.
            let shoulder = self.distal_point(BodyPart::Torso, vector![0.21 * out, 0.16, 0.0]).y - floor;
            let under = ((shoulder - 0.05 + PUSHES) / 0.27).clamp(0.0, 0.98);
            let beside = (1.0 - under * under).sqrt();
            let elbow = |along: V| (down * under + (along + aside).try_normalize(1e-3).unwrap_or(along) * beside).normalize();
            let upper = elbow(headward) * lies.front
                + elbow(-headward) * lies.back
                + elbow_side.normalize() * lies.side
                + (down + behind * 0.45 + aside * 0.35).normalize() * lies.sits;
            let fore = (headward - aside * 0.35).normalize() * lies.front
                + (aside * 0.25 - headward).normalize() * lies.back
                + bend_side.normalize() * lies.side
                + (down + behind * 0.25).normalize() * lies.sits;
            let upper = upper.try_normalize(1e-3).unwrap_or(down);
            // An arm that lies under the body or over the head comes round by the side.
            let arm = self.turned([BodyPart::LeftUpperArm, BodyPart::RightUpperArm][side]);
            let now = -(arm * Vector::y());
            let far = smooth((0.35 - now.dot(&upper)) / 0.4) * (1.0 - lies.side);
            let upper = (upper * (1.0 - far) + (aside + Vector::y() * 0.1) * far).try_normalize(1e-3).unwrap_or(upper);
            let fore = fore * (1.0 - far) + (arm * -Vector::z()) * far;
            let across = fore - upper * fore.dot(&upper);
            let front = across.try_normalize(1e-3).unwrap_or(ahead);
            let straight = fore.try_normalize(1e-3).map_or(1.0, |f| f.dot(&upper)).clamp(-1.0, 1.0);
            // Upper arm down its own -y, elbow bending toward its -z.
            let (y, z) = (-upper, -front);
            let turn = Rotation::from_basis_unchecked(&[y.cross(&z), y, z]);
            let (x, y, z) = (trunk.inverse() * turn).euler_angles();
            pose.shoulder[side] = [x, y, z];
            pose.elbow[side] = straight.acos().clamp(0.10, 2.2);
        }

        // Legs: one knee drawn up on the front, both feet on the floor on the back and sitting, both knees
        // bent on a side.
        let lead = if right.y > 0.0 { 1.0 } else { -1.0 };
        for side in 0..2 {
            let out = [-1.0, 1.0][side];
            let first = if out == lead { 1.0 } else { 0.0 };
            let hip = self.hip(side);
            let wide = flat(hips * Vector::x() * out).try_normalize(0.15).unwrap_or(Vector::zeros());
            // On the floor this far from the hip. (Feet that lie under the hips come out from there first, or
            // they would only push them up.)
            let raised = smooth((hip.y - floor - 0.17) / 0.10);
            let on = |away: f32| {
                let spot = hip - headward * away + wide * 0.08;
                let under = self.sample_surface_y(spot.x, hip.y + 0.15, spot.z, 3.0);
                self.leg_to(side, vector![spot.x, under + 0.06, spot.z])
            };
            let (stands, bent) = on(0.42 + 0.14 * first + 0.38 * raised);
            let (lies_down, straight) = on(0.84);
            let on_back = lies.back + lies.sits;
            let mix = |front: f32, back: f32, aside: f32| front * lies.front + back * on_back + aside * lies.side;
            // The hips keep the pelvis of a body that sits from rolling on backward.
            let rolls_back = lies.sits * (SITS - (hips * Vector::y()).y.clamp(-1.0, 1.0).asin()).clamp(-0.3, 0.7);
            pose.hip[side] = [
                1.2 * rolls_back + mix(lies_down[0], stands[0], 0.10 + 1.25 * first),
                0.0,
                mix(lies_down[2], stands[2], out * (0.10 - 0.35 * first)),
            ];
            pose.knee[side] = mix(straight, bent, -0.30 - 0.90 * first);
        }

        // Eyes ahead, and now and then to a side.
        let mut neck = self.level_head();
        let look = 0.35 * smooth((time - 1.2) / 0.8) * (time * 0.9).sin();
        neck[1] = (neck[1] + look).clamp(0.85 * l.neck_y[0], 0.85 * l.neck_y[1]);
        pose.neck = neck;
        pose
    }

    /// Muscles of a body that holds itself on the floor, on top of what still takes the blow.
    pub(crate) fn hold_on_the_floor(&mut self, pose: &JointPose, awake: f32) {
        let strength = STILL_TENSE + (1.0 - STILL_TENSE) * awake;
        let j = &self.rig.joints;
        use BodyPart as P;
        if std::env::var("DBG").is_ok() && (self.fall.time * 8.0).fract() < 0.07 {
            let a = self.measure_joint_angles();
            let r = |v: [f32; 3]| v.map(|x| (x.to_degrees()) as i32);
            let t = self.turned(P::Torso);
            println!("t {:.2} up {:.2} chest {:.2} right {:.2} {:?}\n   spine {:?}->{:?} neck {:?}->{:?}\n   Lsh {:?}->{:?} el {}->{} Rsh {:?}->{:?} el {}->{}\n   Lhip {:?}->{:?} kn {}->{} Rhip {:?}->{:?} kn {}->{}", self.fall.time, (t * Vector::y()).y, (t * -Vector::z()).y, (t * Vector::x()).y, self.lies(),
                r(a.spine), r(pose.spine), r(a.neck), r(pose.neck), r(a.l_shoulder), r(pose.shoulder[0]), a.l_elbow_x.to_degrees() as i32, pose.elbow[0].to_degrees() as i32, r(a.r_shoulder), r(pose.shoulder[1]), a.r_elbow_x.to_degrees() as i32, pose.elbow[1].to_degrees() as i32,
                r(a.l_hip), r(pose.hip[0]), a.l_knee_x.to_degrees() as i32, pose.knee[0].to_degrees() as i32, r(a.r_hip), r(pose.hip[1]), a.r_knee_x.to_degrees() as i32, pose.knee[1].to_degrees() as i32);
        }
        let balls = [
            (j.spine, P::Pelvis, P::Torso, pose.spine, WAIST),
            (j.l_shoulder, P::Torso, P::LeftUpperArm, pose.shoulder[0], SHOULDER),
            (j.r_shoulder, P::Torso, P::RightUpperArm, pose.shoulder[1], SHOULDER),
            (j.l_hip, P::Pelvis, P::LeftThigh, pose.hip[0], HIP),
            (j.r_hip, P::Pelvis, P::RightThigh, pose.hip[1], HIP),
        ];
        let hinges = [
            (j.l_elbow, pose.elbow[0], ELBOW),
            (j.r_elbow, pose.elbow[1], ELBOW),
            (j.l_knee, pose.knee[0], KNEE),
            (j.r_knee, pose.knee[1], KNEE),
        ];
        for (joint, parent, child, to, muscle) in balls {
            let now = self.turned(parent).inverse() * self.turned(child);
            let left = (Rotation::from_euler_angles(to[0], to[1], to[2]) * now.inverse()).scaled_axis();
            let [_, d, most] = muscle.map(|m| m * strength);
            let speed = (left * (muscle[0] / muscle[1])).cap_magnitude(QUICKEST * awake);
            let Some(joint) = self.impulse_joint_set.get_mut(joint) else { continue };
            for (axis, v) in [(JointAxis::AngX, speed.x), (JointAxis::AngY, speed.y), (JointAxis::AngZ, speed.z)] {
                joint.data.set_motor_model(axis, MotorModel::ForceBased);
                joint.data.set_motor(axis, 0.0, v, 0.0, d + 0.5);
                joint.data.set_motor_max_force(axis, most + 1.0);
            }
        }
        for (joint, to, muscle) in hinges {
            let [k, d, most] = muscle.map(|m| m * strength);
            let Some(joint) = self.impulse_joint_set.get_mut(joint) else { continue };
            joint.data.set_motor_model(JointAxis::AngX, MotorModel::ForceBased);
            joint.data.set_motor(JointAxis::AngX, to, 0.0, k, d + 0.3);
            joint.data.set_motor_max_force(JointAxis::AngX, most + 1.0);
        }
    }
}
