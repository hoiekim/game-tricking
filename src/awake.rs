//! What a body on the floor does until it gets up.
//!
//! Nobody here is ever knocked out. A body that is down first takes the blow with its arms and legs
//! (`falling.rs`), and then holds itself: the chest comes up onto the elbows or the hands, the head off the
//! floor to look around, and the legs come in under it. Only joints work here, against the floor under
//! elbows, hands, hips and feet. Standing up still takes the get up input.

use rapier3d::prelude::*;

use crate::falling::JointPose;
use crate::foot_lock::two_bone_ik;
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
/// Lengths of an arm, and how far down the forearm its hand is (m).
const UPPER_ARM: f32 = 0.27;
const FOREARM: f32 = 0.30;
const HAND: f32 = 0.16;
/// Twist of the waist (rad) that brings the chest from a side over to the front.
const ROLLS: f32 = 0.55;
/// Muscles: how hard they pull (N m/rad), how hard they brake (N m s/rad), the most they can do (N m).
const WAIST: [f32; 3] = [420.0, 38.0, 190.0];
const SHOULDER: [f32; 3] = [650.0, 36.0, 130.0];
const ELBOW: [f32; 3] = [280.0, 14.0, 80.0];
const HIP: [f32; 3] = [130.0, 12.0, 110.0];
const KNEE: [f32; 3] = [70.0, 6.0, 60.0];
/// Arms that bear the chest: how hard they push (N m/rad), the most a shoulder and an elbow can do (N m), and the
/// speed at which they no longer push (rad/s).
const BEARS: [f32; 4] = [240.0, 90.0, 55.0, 5.0];
/// What is left of them right after the blow, and how fast they move a limb at most (rad/s).
const STILL_TENSE: f32 = 0.35;
const QUICKEST: f32 = 5.0;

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
        // (Up on its hands with the belly on the floor it doesn't sit.)
        let belly = (self.turned(BodyPart::Pelvis) * -Vector::z()).y;
        let sits = smooth((up - 0.45) / 0.25) * smooth((belly + 0.65) / 0.35);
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
        let breath = 0.04 * (time * 2.2).sin();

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
            // Hands of a body that sits stand on the side it leans to.
            let leans_back = smooth((chest.y + 0.20) / 0.30);
            let behind = ahead * (1.0 - 2.0 * leans_back);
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
            // A hand that lies beside the chest or the hips can't get past the elbow. It pushes from there.
            let forearm = [BodyPart::LeftForearm, BodyPart::RightForearm][side];
            let points = -(self.turned(forearm) * Vector::y());
            let pushes_up = lies.front * smooth((0.1 - points.dot(&headward)) / 0.3);
            let (hand, root) = (self.distal_point(forearm, vector![0.0, -HAND, 0.0]), self.distal_point(BodyPart::Torso, vector![0.21 * out, 0.16, 0.0]));
            // (First it comes up beside the ribs, with the elbow in the air.)
            let along = (hand - root).dot(&headward);
            let draws = smooth((-along - 0.32) / 0.12);
            // Over something that holds the seat up, the hands go right under the shoulders and lift the chest.
            let seat = self.hip(side).y - root.y;
            let hangs = lies.front * smooth((seat - 0.05) / 0.15);
            let pushes_up = pushes_up.max(hangs);
            let draws = draws * (1.0 - hangs);
            let raised = root + Vector::y() * (0.12 + 0.70 * (want - above).clamp(0.0, 0.3)) * (1.0 - draws);
            let elbow_up = root + (now * 0.3 + Vector::y() * (0.5 + draws) + aside * (0.2 + 0.4 * draws) - headward * 0.7 * (1.0 - draws)) * UPPER_ARM;
            let spot = hand + (headward * 0.25 + aside * (0.10 - (hand - root).dot(&aside)).max(0.0)) * draws;
            let spot = spot * (1.0 - hangs) + (root + headward * 0.10 + aside * 0.08) * hangs;
            let spot = vector![spot.x, floor + 0.02 + 0.05 * draws, spot.z];
            let (elbow_to, hand_to) = two_bone_ik(raised.into(), elbow_up.into(), spot.into(), UPPER_ARM, FOREARM);
            let (elbow_to, hand_to): (V, V) = (elbow_to.into(), hand_to.into());
            let upper = (upper * (1.0 - pushes_up) + (elbow_to - raised) / UPPER_ARM * pushes_up).try_normalize(1e-3).unwrap_or(upper);
            let fore = fore * (1.0 - pushes_up) + (hand_to - elbow_to) / FOREARM * pushes_up;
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
            let rolls_back = lies.sits * smooth(((hips * Vector::y()).y - 0.15) / 0.25) * (SITS - (hips * Vector::y()).y.clamp(-1.0, 1.0).asin()).clamp(-0.3, 0.7);
            // And on the front they push the seat down, so that the chest can come up.
            let seat_up = lies.front * (-0.05 - (hips * Vector::y()).y.clamp(-1.0, 1.0).asin()).clamp(0.0, 0.5);
            pose.hip[side] = [
                1.2 * (rolls_back - seat_up) + mix(lies_down[0], stands[0], 0.10 + 1.25 * first),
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
        // The joints alone give in under the weight of the chest: the arms bear it.
        let arms = [(P::LeftUpperArm, P::LeftForearm), (P::RightUpperArm, P::RightForearm)];
        for (side, (upper, fore)) in arms.into_iter().enumerate() {
            let (trunk, arm, forearm) = (self.turned(P::Torso), self.turned(upper), self.turned(fore));
            let to = pose.shoulder[side];
            let left = (Rotation::from_euler_angles(to[0], to[1], to[2]) * (trunk.inverse() * arm).inverse()).scaled_axis();
            // (The faster it moves already, the less it pushes: an arm that comes free doesn't lash out.)
            let spin = |p: P| *self.rigid_body_set[self.part_handle(p)].angvel();
            let eases = |way: V, turns: V| (1.0 - way.try_normalize(1e-3).map_or(0.0, |w| w.dot(&turns)) / BEARS[3]).clamp(0.0, 1.0);
            // (Not about the arm's own length: there is next to nothing to turn there.)
            let along = arm * Vector::y();
            let shoulder = trunk * left;
            let shoulder = ((shoulder - along * shoulder.dot(&along)) * BEARS[0]).cap_magnitude(BEARS[1]) * awake;
            let shoulder = shoulder * eases(shoulder, spin(upper) - spin(P::Torso));
            let bend = (arm.inverse() * forearm).scaled_axis().x;
            let elbow = arm * Vector::x() * ((pose.elbow[side] - bend) * BEARS[0]).clamp(-BEARS[2], BEARS[2]) * awake;
            let elbow = elbow * eases(elbow, spin(fore) - spin(upper));
            for (part, torque) in [(P::Torso, -shoulder), (upper, shoulder - elbow), (fore, elbow)] {
                let body = self.part_handle(part);
                self.rigid_body_set[body].add_torque(torque, true);
            }
        }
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
