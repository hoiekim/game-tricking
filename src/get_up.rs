//! Getting up from the floor, from motion capture.
//!
//! Six recordings of a person getting up from the back, the front and the side
//! (`assets/mocap/get_up.csv`, see `assets/mocap/CREDITS.md`) were fitted to this character offline
//! by `scripts/bake_mocap_get_up.py`: its proportions, its hands, knees and feet planted while they
//! carry weight, and a last short step into its idle stance.
//!
//! At runtime a get up:
//!
//! 1. picks the recording (or its mirror image) that starts closest to the way the body lies, and
//!    lays it over the body, clear of walls and ledges;
//! 2. gathers the limbs from the limp pose into the recording, slower the further they have to go,
//!    without passing through the floor;
//! 3. plays it. The bones the player sees and the simulated bodies both follow it exactly, so
//!    nothing slides or wobbles, and control returns once the character stands.

use std::sync::OnceLock;

use bevy::math::{Quat, Vec3};
use rapier3d::prelude::*;

use crate::character::{bone_rotations, RigBone};
use crate::falling::FallPhase;
use crate::move_edits::{Effort, Move, MoveEdits, MoveMoment};
use crate::physics::{BodyPart, LimbInput, ParkourWorld};

const N: usize = RigBone::COUNT;
/// The recordings were made at an unhurried pace. Someone who wants to go on is a bit quicker.
const PACE: f32 = 1.25;
/// Seconds in which the rendered pose passes from the end of the recording to normal control.
const RELEASE_TIME: f32 = 0.30;
/// How fast the trunk and the limbs move while the body gathers itself (rad/s, average).
const TRUNK_RATE: f32 = 1.9;
const LIMB_RATE: f32 = 3.0;
/// No joint turns faster than this while the body gathers itself (rad/s).
const TOP_RATE: f32 = 8.0;
/// No joint ever turns faster than this in a get up (rad/s).
const WHIP_RATE: f32 = 11.0;
/// Skin that carries weight flattens this much (m).
const SKIN_GIVE: f32 = 0.015;

/// Bones and pelvis position of the whole character at one moment. Rotations are in the world and
/// relative to standing upright with the arms hanging, like `bone_rotations`.
#[derive(Debug, Clone, Copy)]
pub struct BonePose {
    pub pelvis: Vec3,
    pub rot: [Quat; N],
}

struct Clip {
    name: &'static str,
    /// What the motion editor calls it.
    what: Move,
    fps: f32,
    /// Frame at which the recording stands, before the last short steps.
    stands: f32,
    /// Last frame at which the body is still lying, so a get up may start up to here.
    lies_until: usize,
    frames: Vec<BonePose>,
}

struct Library {
    clips: Vec<Clip>,
    /// Joint position of each bone relative to its parent's joint, in the parent's frame.
    offset: [Vec3; N],
    /// Points on the skin that can touch the floor: the bone they belong to, and every bone that
    /// moves them with its weight and their position in its frame.
    skin: Vec<(usize, Vec<(usize, f32, Vec3)>)>,
}

fn library() -> &'static Library {
    static LIB: OnceLock<Library> = OnceLock::new();
    LIB.get_or_init(|| parse(include_str!("../assets/mocap/get_up.csv")))
}

/// Reads the recordings, so that the first get up doesn't have to.
pub(crate) fn load() {
    library();
}

fn parse(text: &'static str) -> Library {
    let mut lib = Library { clips: Vec::new(), offset: [Vec3::ZERO; N], skin: Vec::new() };
    let nums = |s: &str| -> Vec<f32> { s.split(',').filter_map(|v| v.trim().parse().ok()).collect() };
    for line in text.lines() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let (tag, rest) = line.split_once(',').expect("tagged line");
        match tag {
            "offset" => {
                let v = nums(rest);
                lib.offset[v[0] as usize] = Vec3::new(v[1], v[2], v[3]);
            }
            "skin" => {
                let v = nums(rest);
                let moved_by = v[1..].chunks(5).map(|c| (c[0] as usize, c[1], Vec3::new(c[2], c[3], c[4])));
                lib.skin.push((v[0] as usize, moved_by.collect()));
            }
            "clip" => {
                let (name, rest) = rest.split_once(',').expect("clip name");
                let v = nums(rest);
                lib.clips.push(Clip {
                    name,
                    what: Move::from_name(&format!("getup-{}", name.replace('_', "-"))).expect("a known clip"),
                    fps: v[0],
                    stands: v[1],
                    lies_until: v[2] as usize,
                    frames: Vec::new(),
                });
            }
            "f" => {
                let v = nums(rest);
                assert_eq!(v.len(), 3 + 4 * N, "get up frame");
                let rot = std::array::from_fn(|i| {
                    let q = &v[3 + 4 * i..7 + 4 * i];
                    Quat::from_xyzw(q[0], q[1], q[2], q[3]).normalize()
                });
                let pelvis = Vec3::new(v[0], v[1], v[2]) * 0.001;
                lib.clips.last_mut().expect("clip").frames.push(BonePose { pelvis, rot });
            }
            _ => panic!("unknown line in get_up.csv: {tag}"),
        }
    }
    lib
}

/// Upper bone, lower bone and hand or foot of each limb.
const LIMBS: [(usize, usize, usize); 4] = [(6, 7, 8), (10, 11, 12), (13, 14, 15), (17, 18, 19)];

/// The bone on the other side of the body.
fn mirrored(bone: usize) -> usize {
    match bone {
        5..=8 => bone + 4,
        9..=12 => bone - 4,
        13..=16 => bone + 4,
        17..=20 => bone - 4,
        _ => bone,
    }
}

fn parent(bone: usize) -> usize {
    RigBone::ALL[bone].parent().map_or(0, |p| p as usize)
}

impl BonePose {
    fn mirror(&self) -> Self {
        let rot = std::array::from_fn(|i| {
            let q = self.rot[mirrored(i)];
            Quat::from_xyzw(q.x, -q.y, -q.z, q.w)
        });
        Self { pelvis: self.pelvis * Vec3::new(-1.0, 1.0, 1.0), rot }
    }

    /// Turned by `yaw` about the vertical through the origin, then moved.
    fn placed(&self, yaw: f32, shift: Vec3) -> Self {
        let q = Quat::from_rotation_y(yaw);
        Self { pelvis: q * self.pelvis + shift, rot: self.rot.map(|r| (q * r).normalize()) }
    }

    fn lerp(&self, other: &Self, u: f32) -> Self {
        let rot = std::array::from_fn(|i| self.rot[i].slerp(other.rot[i], u));
        Self { pelvis: self.pelvis.lerp(other.pelvis, u), rot }
    }

    /// Rotations relative to the parent bone (the pelvis stays in the world).
    fn local(&self) -> [Quat; N] {
        std::array::from_fn(|i| {
            if i == 0 { self.rot[0] } else { (self.rot[parent(i)].inverse() * self.rot[i]).normalize() }
        })
    }

    fn from_local(pelvis: Vec3, local: &[Quat; N]) -> Self {
        let mut rot = *local;
        for i in 1..N {
            rot[i] = (rot[parent(i)] * local[i]).normalize();
        }
        Self { pelvis, rot }
    }

    /// Position of every bone's joint.
    pub fn joints(&self) -> [Vec3; N] {
        let lib = library();
        let mut p = [self.pelvis; N];
        for i in 1..N {
            p[i] = p[parent(i)] + self.rot[parent(i)] * lib.offset[i];
        }
        p
    }

    /// Lowest skin point of the bones in `of`, as (height, position, bone).
    fn lowest(&self, joints: &[Vec3; N], of: &[usize]) -> (f32, Vec3) {
        let mut low = (f32::MAX, Vec3::ZERO);
        for (_, moved_by) in library().skin.iter().filter(|(b, _)| of.contains(b)) {
            let p: Vec3 = moved_by.iter().map(|&(b, w, v)| (joints[b] + self.rot[b] * v) * w).sum();
            if p.y < low.0 {
                low = (p.y, p);
            }
        }
        low
    }

    /// Bends a limb so that its end joint comes to `target`, with the middle joint towards `hint`.
    /// The hand or foot keeps its rotation in the world.
    pub(crate) fn reach(&mut self, root: usize, mid: usize, end: usize, hint: Vec3, target: Vec3) {
        let j = self.joints();
        let (l1, l2) = ((j[mid] - j[root]).length(), (j[end] - j[mid]).length());
        let to = target - j[root];
        let d = to.length().clamp((l1 - l2).abs() + 0.02, l1 + l2 - 0.002);
        let axis = to.normalize_or(Vec3::NEG_Y);
        let side = (hint - j[root]).reject_from_normalized(axis);
        let side = if side.length() > 1e-3 {
            side.normalize()
        } else {
            (j[mid] - j[root]).reject_from_normalized(axis).normalize_or(axis.any_orthonormal_vector())
        };
        let along = (l1 * l1 - l2 * l2 + d * d) / (2.0 * d);
        let knee = j[root] + axis * along + side * (l1 * l1 - along * along).max(0.0).sqrt();
        let foot = j[root] + axis * d;
        let turn = |from: Vec3, to: Vec3| Quat::from_rotation_arc(from.normalize(), to.normalize());
        self.rot[root] = (turn(j[mid] - j[root], knee - j[root]) * self.rot[root]).normalize();
        self.rot[mid] = (turn(j[end] - j[mid], foot - knee) * self.rot[mid]).normalize();
    }

    /// Turns the upper bone of a limb about its own length, so that elbows bend forwards and knees
    /// backwards instead of askew. A nearly straight limb is left as it is. `twist` is the turn of the lower
    /// bone about its length, relative to the upper one.
    fn turn_to_bend(&mut self, root: usize, mid: usize, twist: f32, weight: f32) {
        let along = self.rot[mid] * Vec3::NEG_Y;
        let lower = self.rot[root].inverse() * along;
        let forwards = if root < 13 { -1.0 } else { 1.0 };
        let askew = (lower.x * forwards).atan2(lower.z * forwards);
        let bent = smootherstep((lower.x.hypot(lower.z) - 0.10) / 0.35);
        self.rot[root] = (self.rot[root] * Quat::from_rotation_y(askew * bent * weight)).normalize();
        let swing = Quat::from_rotation_arc(Vec3::NEG_Y, (self.rot[root].inverse() * along).normalize());
        let turned = (self.rot[root] * swing * Quat::from_rotation_y(twist)).normalize();
        self.rot[mid] = self.rot[mid].slerp(turned, weight);
    }

    /// Lowest skin point of each bone.
    pub fn skin_heights(&self) -> [f32; N] {
        let joints = self.joints();
        std::array::from_fn(|b| self.lowest(&joints, &[b]).0)
    }

    /// Height of the lowest point of the skin.
    pub fn lowest_skin(&self) -> f32 {
        self.lowest(&self.joints(), &std::array::from_fn::<usize, N, _>(|i| i)).0
    }

    /// Outward palm normal in world space for the left (`right == false`) or right hand.
    pub fn palm_normal(&self, right: bool) -> Vec3 {
        let (bone, sign) = if right { (12, -1.0) } else { (8, 1.0) };
        let local = Vec3::new(sign * 0.9047, -0.1392, 0.4028).normalize();
        self.rot[bone] * local
    }

    /// Lifts whatever is below the floor: the trunk as a whole, a limb by bending it.
    pub(crate) fn keep_above(&mut self, floor: f32) {
        self.keep_each_above(floor, [floor; 4]);
    }

    /// Bends the legs as far as it takes to keep the feet out of the floor, `share` of the way.
    pub(crate) fn keep_feet_above(&mut self, floors: [f32; 2], share: f32) {
        for ((root, mid, end), floor) in LIMBS[2..].iter().copied().zip(floors) {
            let joints = self.joints();
            let depth = floor - SKIN_GIVE - self.lowest(&joints, &[end, end + 1]).0;
            if depth > 0.0 {
                let ahead = joints[mid] + self.rot[0] * Vec3::NEG_Z * 0.05;
                self.reach(root, mid, end, ahead, joints[end] + Vec3::Y * depth * share);
            }
        }
    }

    /// Raises the chest over elbows and hands that prop it up and would be in the floor. (The visible back is
    /// rounder than the simulated one, and its shoulders lie lower.)
    fn rest_on_the_arms(&mut self, floors: [f32; 2], share: f32) {
        let joints = self.joints();
        let mut deep = 0.0f32;
        for ((root, mid, end), floor) in LIMBS[..2].iter().copied().zip(floors) {
            let (low, at) = self.lowest(&joints, &[root, mid, end]);
            let points_down = (joints[root] - at).normalize_or_zero().y;
            // (Soft skin gives a little.)
            deep = deep.max((floor - low - 0.015) * smootherstep((points_down - 0.35) / 0.35));
        }
        let mut lever = joints[LIMBS[0].0].lerp(joints[LIMBS[1].0], 0.5) - joints[0];
        lever.y = 0.0;
        if deep * share > 0.0 && lever.length() > 0.12 {
            let up = Quat::from_axis_angle(lever.normalize().cross(Vec3::Y), (deep * share / lever.length()).min(0.40));
            for bone in &mut self.rot[1..=2] {
                *bone = (up * *bone).normalize();
            }
        }
    }

    /// `keep_above` with a floor of its own for each limb.
    fn keep_each_above(&mut self, floor: f32, limb_floors: [f32; 4]) {
        let (low, _) = self.lowest(&self.joints(), &[0, 1, 2, 3, 4]);
        self.pelvis.y += (floor - low).max(0.0);
        for ((root, mid, end), floor) in LIMBS.into_iter().zip(limb_floors) {
            let toe = if end > 12 { end + 1 } else { end };
            // Swing the whole limb up, first for the elbow or knee, then for the rest.
            for skin in [&[root][..], &[mid, end, toe][..]] {
                let joints = self.joints();
                let (low, at) = self.lowest(&joints, skin);
                let axis = (at - joints[root]).cross(Vec3::Y);
                let depth = floor - low;
                if depth > 0.0 && axis.length() > 1e-3 {
                    let flat = smootherstep(axis.length() / 0.30);
                    let up = Quat::from_axis_angle(axis.normalize(), flat * depth / axis.length().max(0.2));
                    for bone in &mut self.rot[root..=toe] {
                        *bone = (up * *bone).normalize();
                    }
                }
            }
            // A limb that points down has to bend instead.
            let joints = self.joints();
            let (low, _) = self.lowest(&joints, &[mid, end, toe]);
            if low < floor {
                let hint = if end > 12 {
                    joints[mid] + self.rot[root] * Vec3::NEG_Z * 0.18
                } else {
                    joints[mid]
                };
                self.reach(root, mid, end, hint, joints[end] + Vec3::Y * (floor - low));
            }
        }
    }
}

/// How far a bone is turned about its own length relative to its parent (rad).
fn length_twist(local: Quat) -> f32 {
    let swing = Quat::from_rotation_arc(Vec3::NEG_Y, (local * Vec3::NEG_Y).normalize());
    let twist = swing.inverse() * local;
    let angle = 2.0 * twist.y.atan2(twist.w);
    (angle + std::f32::consts::PI).rem_euclid(std::f32::consts::TAU) - std::f32::consts::PI
}

impl Clip {
    fn at(&self, frame: f32) -> BonePose {
        let last = self.frames.len() - 1;
        let f = frame.clamp(0.0, last as f32);
        let i = (f as usize).min(last.saturating_sub(1));
        self.frames[i].lerp(&self.frames[(i + 1).min(last)], f - i as f32)
    }
}

/// A get up in progress, and the moment after it while the pose passes back to normal control.
#[derive(Debug, Clone, Copy)]
pub struct GetUp {
    clip: usize,
    mirror: bool,
    yaw: f32,
    shift: Vec3,
    floor: f32,
    frame: f32,
    /// Pose when the get up started, as offsets from the recording that fade out.
    from_pelvis: Vec3,
    from_local: [Quat; N],
    from_joints: [Vec3; N],
    gather_time: f32,
    /// The gathering limbs, which follow the way into the recording at a human speed.
    followed: [Quat; N],
    time: f32,
    /// How deep the limp body's skin lay in the floor. Fades out, so that nothing pops up.
    sunk: f32,
    bodies: [Isometry<Real>; 11],
    /// What the player sees now.
    pub pose: BonePose,
    /// 1 while getting up, then falls to 0 as normal control takes over.
    pub weight: f32,
}

pub(crate) fn smootherstep(x: f32) -> f32 {
    let x = x.clamp(0.0, 1.0);
    x * x * x * (x * (6.0 * x - 15.0) + 10.0)
}

/// Sets off sooner than it arrives.
fn ease(x: f32) -> f32 {
    smootherstep(x.max(0.0).powf(0.75))
}

fn v3(v: Vector<Real>) -> Vec3 {
    Vec3::new(v.x, v.y, v.z)
}

impl GetUp {
    /// Which recording plays, for tests and reviews.
    pub fn describe(&self) -> String {
        format!("{}{}", library().clips[self.clip].name, if self.mirror { " mirrored" } else { "" })
    }

    /// Frame of the recording.
    pub fn frame(&self) -> f32 {
        self.frame
    }

    /// Seconds until the limbs have joined the recording.
    pub fn gather_time(&self) -> f32 {
        self.gather_time
    }

    fn recorded(&self, frame: f32) -> BonePose {
        let pose = library().clips[self.clip].at(frame);
        let pose = if self.mirror { pose.mirror() } else { pose };
        pose.placed(self.yaw, self.shift)
    }

    /// Standing on both feet, with only the last short steps left.
    pub fn stands(&self) -> bool {
        self.frame >= library().clips[self.clip].stands
    }

    pub fn finished(&self) -> bool {
        self.frame >= (library().clips[self.clip].frames.len() - 1) as f32
    }

    /// Where in the recording it is, for the motion editor.
    pub(crate) fn moment(&self) -> MoveMoment {
        let clip = &library().clips[self.clip];
        let left = (clip.frames.len() - 1) as f32 - self.frame;
        // Edits let go before the recording ends.
        let weight = (left / clip.fps / 0.3).min(1.0);
        MoveMoment { what: clip.what, time: self.frame / (clip.fps * PACE), weight, mirrored: self.mirror }
    }

    fn advance(&mut self, dt: f32, edits: &MoveEdits) {
        let clip = &library().clips[self.clip];
        self.time += dt;
        // The recording starts moving while the limbs are still gathering, but not at full pace.
        let gathered = ease(self.time / self.gather_time);
        let pace = PACE * (1.0 + 0.01 * edits.effort(clip.what, Effort::Pace));
        self.frame = (self.frame + dt * clip.fps * pace * (0.25 + 0.75 * gathered))
            .min((clip.frames.len() - 1) as f32);
        let mut pose = self.recorded(self.frame);
        if self.time < self.gather_time {
            let recorded_local = pose.local();
            let mut local = recorded_local;
            // The trunk leads and the limbs follow a little later.
            for (i, q) in local.iter_mut().enumerate() {
                let delay = if i < 5 { 0.0 } else { 0.08 };
                let u = ease((self.time / self.gather_time - delay) / (1.0 - delay));
                *q = self.from_local[i].slerp(*q, u);
            }
            let pelvis = pose.pelvis + self.from_pelvis * (1.0 - gathered);
            let recorded = pose.joints();
            pose = BonePose::from_local(pelvis, &local);
            // Hands and feet go straight from where they lie to where the recording has them. Both
            // ends are above the floor, so the way there is too.
            let u = ease((self.time / self.gather_time - 0.08) / 0.92);
            for (root, mid, end) in LIMBS {
                let way = |b: usize| self.from_joints[b].lerp(recorded[b], u);
                // A leg that has far to go passes with the knee out to the side, not under the body.
                let far = self.from_local[root].angle_between(recorded_local[root]) / 1.2 - 0.5;
                let out = match root {
                    13 => Vec3::NEG_X,
                    17 => Vec3::X,
                    _ => Vec3::ZERO,
                } * (0.45 * far.clamp(0.0, 1.0) * (std::f32::consts::PI * u).sin());
                let hint = way(mid) + pose.rot[0] * out;
                pose.reach(root, mid, end, hint, way(end));
                let (a, b) = (length_twist(self.from_local[mid]), length_twist(recorded_local[mid]));
                pose.turn_to_bend(root, mid, a + (b - a) * u, smootherstep(3.0 * u));
            }
        }
        // No limb jerks while it gathers, however it has to go round.
        let behind = 1.0 - smootherstep((self.time - self.gather_time - 0.10) / 0.45);
        if behind > 0.0 {
            let recorded = pose.local();
            let rate = TOP_RATE + 14.0 * (self.time - self.gather_time).max(0.0);
            let mut now = recorded;
            for (was, now) in self.followed.iter().zip(&mut now).skip(5) {
                let gap = was.angle_between(*now);
                let step = (gap * (1.0 - (-dt / 0.06).exp())).min(rate * dt);
                if gap > 1e-5 {
                    *now = was.slerp(*now, step / gap);
                }
            }
            let mut kept = BonePose::from_local(pose.pelvis, &now);
            kept.keep_above(self.floor - SKIN_GIVE.max(self.sunk * (1.0 - gathered)));
            let kept_local = kept.local();
            // Half of a push from the floor stays, so a limb feels its way along it but never hangs.
            self.followed = std::array::from_fn(|i| now[i].slerp(kept_local[i], 0.5));
            pose.pelvis = pose.pelvis.lerp(kept.pelvis, behind);
            let blended: [Quat; N] =
                std::array::from_fn(|i| recorded[i].slerp(kept_local[i], behind).normalize());
            pose = BonePose::from_local(pose.pelvis, &blended);
            pose.keep_above(self.floor - SKIN_GIVE.max(self.sunk * (1.0 - gathered)) - 0.01 * (1.0 - behind));
        }
        edits.turn_recording(self.moment(), self.floor - SKIN_GIVE.max(self.sunk * (1.0 - gathered)), &mut pose);
        // Being pushed off the floor may not whip a limb round either.
        let was = self.pose.local();
        let mut now = pose.local();
        let mut whipped = false;
        for i in 5..N {
            let gap = was[i].angle_between(now[i]);
            if gap > WHIP_RATE * dt {
                now[i] = was[i].slerp(now[i], WHIP_RATE * dt / gap);
                whipped = true;
            }
        }
        self.pose = if whipped { BonePose::from_local(pose.pelvis, &now) } else { pose };
    }
}

/// The points by which a lying body and a recording are compared, and how much each counts.
const LANDMARKS: [(usize, f32); 11] = [
    (0, 3.0),
    (2, 3.0),
    (4, 2.5),
    (7, 0.6),
    (8, 0.5),
    (11, 0.6),
    (12, 0.5),
    (14, 1.2),
    (15, 1.0),
    (18, 1.2),
    (19, 1.0),
];

/// In a cartwheel the body is still on its way over the hands until it has turned this far (deg).
const GOES_OVER: f32 = 200.0;

impl ParkourWorld {
    /// The bones as rendered right now. The simulated body is a set of capsules, so in a fall
    /// whatever the skin has below the floor is lifted out of it.
    pub fn rendered_bones(&self) -> BonePose {
        let mut pose = self.bones_without_hands();
        self.hands_on_wall(&mut pose);
        self.hands_on_ground(&mut pose);
        pose
    }

    /// Guides each rendered hand smoothly onto its floor contact spot during a cartwheel /
    /// hand-plant, locks it stationary with a flat downward palm while weight-bearing, and
    /// releases it smoothly on takeoff without position snaps or forearm flips.
    pub(crate) fn update_ground_hands(&mut self, dt: f32, input: &LimbInput) {
        const GROUND_PALM_H: f32 = 0.036;
        /// The body sinks this much at most to bring the shorter arms that are drawn to the floor,
        /// and a planted hand holds on while its arm is up to this much too short.
        const MAX_DROP: f32 = 0.14;
        const HOLDS_ON: f32 = 0.07;
        /// (Out of a run the arms are led by `carry_over_hands`, which needs less.)
        const RUNNING: [f32; 2] = [0.145, 0.015];
        /// Out of a run the palm goes down at most this far ahead and aside of where the shoulder will be by then (m),
        /// which is this high (m), and the arm turns toward that place within this time (s).
        const FIRST_HAND: [f32; 2] = [0.19, 0.04];
        const SECOND_HAND: [f32; 2] = [0.22, 0.03];
        const SHOULDER_AT: f32 = 0.42;
        const TURNS_IN: f32 = 0.07;
        /// How fast it comes down the last bit (1/s, and at least 1 m/s), and how high it waits for the shoulder (m).
        const SETTLES: f32 = 30.0;
        const WAITS_AT: f32 = 0.06;
        let [max_drop, holds_on] = if self.cartwheel.running { RUNNING } else { [MAX_DROP, HOLDS_ON] };
        let telem = self.compute_telemetry();
        let wants_plant = input.wants_hand_plant();
        let roll_u = self.safety_roll.progress();
        let in_roll_plant = self.fall.phase == FallPhase::None
            && !self.vault.is_active()
            && self.safety_roll.is_active()
            && roll_u < 0.70
            && !telem.wall_contact;
        let in_cart_plant = self.fall.phase == FallPhase::None
            && !self.vault.is_active()
            && !self.safety_roll.is_active()
            && !telem.wall_contact
            && (self.cartwheel.active || self.cartwheel.snapdown_timer > 0.0 || wants_plant);
        let in_plant = in_cart_plant || in_roll_plant;
        if !in_plant
            && self.visual.ground_hands.iter().all(Option::is_none)
            && self.visual.ground_hand_rot.iter().all(Option::is_none)
        {
            self.visual.ground_hand_drop = (self.visual.ground_hand_drop - dt * 1.45).max(0.0);
            self.visual.ground_hand_released = [false; 2];
            return;
        }
        // Reset per-hand release lock once the body returns upright so continuous cartwheels re-latch cleanly.
        if !in_roll_plant && telem.torso_up_dot > 0.35 && !telem.hands_grounded {
            self.visual.ground_hand_released = [false; 2];
        }
        // Compute un-dropped base joints first so pelvis drop is derived cleanly from raw reach.
        let prev_drop = self.visual.ground_hand_drop;
        self.visual.ground_hand_drop = 0.0;
        let raw_base = self.bones_without_hands();
        let raw_joints = raw_base.joints();
        let pushing_off = self.takeoff_drive.remaining > 0.0 && self.takeoff_drive.target_vel[1] > 2.5;
        let upright_lunge = telem.feet_grounded && telem.torso_up_dot > 0.35;
        let fallback_dir = Vec3::from_array(self.cartwheel.travel_dir);
        let snap_rising = self.cartwheel.snapdown_timer > 0.0 && telem.torso_up_dot > -0.25;
        let can_latch = if in_roll_plant {
            roll_u < 0.62 && !pushing_off
        } else {
            in_cart_plant
                && !pushing_off
                && !upright_lunge
                && !snap_rising
                && (self.cartwheel.snapdown_timer <= 0.0
                    || self.cartwheel.snapdown_timer > 0.32
                    || telem.torso_up_dot < -0.55)
                && !(self.cartwheel.inverted && telem.torso_up_dot > 0.05)
        };

        // Compute how much the rendered pelvis must seat down so the glTF arm (0.46 m) matches
        // the physics arm's floor contact while a hand is bearing weight on the ground, while
        // strictly preserving head/hair clearance above the concrete floor and easing smoothly
        // with zero single-frame vertical body jolts!
        let mut target_drop = 0.0_f32;
        let min_foot_clear = telem.left_foot_pos[1].min(telem.right_foot_pos[1]) - telem.ground_y;
        // (Out of a run it is on the way over the hands for longer than that, with a foot still near the floor.)
        let runs = self.cartwheel.running && !in_roll_plant;
        let going_over = runs && self.cartwheel_turned() < GOES_OVER;
        let exit_drop_w = if self.cartwheel.inverted && !going_over {
            if telem.feet_grounded {
                0.0
            } else {
                smootherstep((min_foot_clear - 0.14) / 0.34)
            }
        } else {
            1.0
        };
        let snap_drop_w = if self.cartwheel.snapdown_timer > 0.0 {
            smootherstep((-0.15 - telem.torso_up_dot) / 0.50)
        } else {
            1.0
        };
        let up_drop_w = smootherstep((0.30 - telem.torso_up_dot) / 0.38);
        let drop_env = if in_cart_plant && !pushing_off {
            exit_drop_w * snap_drop_w * up_drop_w
        } else {
            0.0
        };
        let raw_head_floor = self.sample_surface_y(raw_joints[4].x, raw_joints[4].y + 0.35, raw_joints[4].z, 2.0);
        let raw_head_clear = raw_joints[4].y - raw_head_floor;
        let head_safe_drop = (raw_head_clear - 0.330).clamp(0.0, max_drop);
        if drop_env > 1e-3 {
            for (k, (root, mid, end)) in [(6usize, 7usize, 8usize), (10, 11, 12)].into_iter().enumerate() {
                let s = raw_joints[root];
                let w = raw_joints[end];
                let reach = (raw_joints[mid] - s).length() + (w - raw_joints[mid]).length();
                let floor = self.sample_surface_y(w.x, w.y + 0.35, w.z, 2.0);
                let phys_pos = if k == 0 { telem.left_hand_pos } else { telem.right_hand_pos };
                let phys_clear = phys_pos[1] - floor;
                let clear = phys_clear.min(w.y - floor);
                let locked = self.visual.ground_hands[k].is_some_and(|h| h.planted && !h.lifting);
                let near_contact =
                    can_latch && !self.visual.ground_hand_released[k] && clear <= 0.36;
                if locked || near_contact {
                    let target_xz = self.visual.ground_hands[k]
                        .map(|h| if runs { h.spot } else { h.at })
                        .map(|at| Vec3::new(at[0], floor + GROUND_PALM_H, at[2]))
                        .unwrap_or(Vec3::new(w.x, floor + GROUND_PALM_H, w.z));
                    let horiz = (target_xz.x - s.x).hypot(target_xz.z - s.z);
                    // Stay straight (~99.6% reach) while approaching the floor; once planted,
                    // seat pelvis to ~95.5% reach so planted elbows take a slight, natural bend.
                    let (reach_frac, horiz_frac) = if locked { (0.955, 0.925) } else { (0.996, 0.985) };
                    let max_vert =
                        ((reach * reach_frac).powi(2) - horiz.min(reach * horiz_frac).powi(2)).max(0.0).sqrt();
                    let need = (s.y - (floor + GROUND_PALM_H) - max_vert).clamp(0.0, head_safe_drop);
                    let ramp = if locked {
                        1.0
                    } else {
                        smootherstep((0.36 - clear) / 0.26)
                    };
                    target_drop = target_drop.max(need * ramp * drop_env);
                }
            }
        }
        let drop_alpha = 1.0 - (if runs { -40.0 } else { -22.0 } * dt).exp();
        let drop_cap = if target_drop > prev_drop { 2.45 * dt } else { 1.85 * dt };
        let drop_step = ((target_drop - prev_drop) * drop_alpha).clamp(-drop_cap, drop_cap);
        self.visual.ground_hand_drop = (prev_drop + drop_step).clamp(0.0, max_drop);

        let roll_fwd = Vec3::new(-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos());

        // Shift raw joints by the updated drop to evaluate reach and latch spots accurately.
        let drop_vec = Vec3::Y * self.visual.ground_hand_drop;
        let tdir = Vec3::new(fallback_dir.x, 0.0, fallback_dir.z).normalize_or_zero();
        let tside = Vec3::new(-tdir.z, 0.0, tdir.x);
        // Compute centered landing XZ for a given hand (aligning bend cartwheels front-and-back).
        // Keep the trailing hand sweeping around the outside of its own side while high so it
        // never cuts across the chest or head before curving onto the centerline at touchdown.
        let compute_land_xz = |k: usize, w: Vec3, floor: f32, other: Option<crate::physics::GroundHand>| -> Vec3 {
            let mut land = Vec3::new(w.x, 0.0, w.z);
            if in_cart_plant && self.cartwheel.from_bend && tdir.length_squared() > 0.5 {
                let is_trailing = (self.cartwheel.roll_sign >= 0.0 && k == 1)
                    || (self.cartwheel.roll_sign < 0.0 && k == 0);
                let pel_xz = Vec3::new(raw_joints[0].x, 0.0, raw_joints[0].z);
                if is_trailing {
                    // Smoothly blend reference from pelvis-ahead into lead-hand + 0.45 m as the
                    // lead hand descends and plants (zero single-frame target jump!).
                    let other_w = other.map_or(0.0, |oh| {
                        if oh.planted { 1.0 } else { smootherstep(oh.weight) }
                    });
                    let base_from_pel = pel_xz + tdir * 0.46;
                    let target_xz = if let Some(oh) = other {
                        let oh_xz = Vec3::new(oh.at[0], 0.0, oh.at[2]);
                        base_from_pel.lerp(oh_xz + tdir * 0.41, other_w)
                    } else {
                        base_from_pel
                    };
                    let trail_side = if self.cartwheel.roll_sign >= 0.0 { 1.0 } else { -1.0 };
                    let sweep_out = smootherstep((w.y - floor - 0.26) / 0.26);
                    let lat_center = trail_side * 0.26 * sweep_out;
                    let lat_half = 0.03 + 0.02 * sweep_out;
                    let along = (land - target_xz).dot(tdir).max(0.0);
                    let lat = (land - target_xz).dot(tside).clamp(lat_center - lat_half, lat_center + lat_half);
                    land = target_xz + tdir * along + tside * lat;
                } else {
                    let rel = land - pel_xz;
                    let along = rel.dot(tdir);
                    let lat = rel.dot(tside).clamp(-0.03, 0.03);
                    land = pel_xz + tdir * along + tside * lat;
                }
            }
            land
        };
        // Out of a run: under the palm that carries the body, as near as the arm that is seen can hold on to it for as
        // long as the shoulder passes over it.
        let torso = &self.rigid_body_set[self.part_handle(BodyPart::Torso)];
        let aim = |k: usize, s: Vec3, floor: f32, w: Vec3| -> Vec3 {
            let v = torso.velocity_at_point(&point![s.x, s.y, s.z]);
            let time = ((s.y - floor - SHOULDER_AT) / (-v.y).max(0.5)).clamp(0.0, 0.25);
            let then = Vec3::new(s.x + v.x * time, 0.0, s.z + v.z * time);
            let palm = match self.cartwheel.hand_anchor[k] {
                Some(a) => Vec3::new(a[0], 0.0, a[2]),
                None if runs => {
                    let p = if k == 0 { telem.left_hand_pos } else { telem.right_hand_pos };
                    Vec3::new(p[0], 0.0, p[2])
                }
                None => Vec3::new(w.x, 0.0, w.z),
            };
            let off = palm - then;
            let [ahead, aside] = if (k == 0) == (self.cartwheel.roll_sign < 0.0) { FIRST_HAND } else { SECOND_HAND };
            then + tdir * off.dot(tdir).clamp(-0.05, ahead)
                + tside * off.dot(tside).clamp(-aside, aside)
                + Vec3::Y * (floor + GROUND_PALM_H)
        };
        let cw_back = Vec3::new(self.cartwheel.chest_yaw.sin(), 0.0, self.cartwheel.chest_yaw.cos());
        let compute_fingers = |k: usize, mid: usize| -> Vec3 {
            if in_roll_plant {
                // Straight-forward symmetric palm-down hand plant!
                roll_fwd
            } else {
                crate::character::ground_hand_fingers(
                    k,
                    raw_base.rot[mid],
                    raw_base.rot[2],
                    fallback_dir,
                    Some(cw_back),
                )
            }
        };

        for (k, (root, mid, end)) in [(6usize, 7usize, 8usize), (10, 11, 12)].into_iter().enumerate() {
            let s = raw_joints[root] - drop_vec;
            let e = raw_joints[mid] - drop_vec;
            let w = raw_joints[end] - drop_vec;
            let reach = (e - s).length() + (w - e).length();
            let floor = self.sample_surface_y(w.x, w.y + 0.35, w.z, 2.0);
            let phys_pos = if k == 0 { telem.left_hand_pos } else { telem.right_hand_pos };
            let phys_clear = phys_pos[1] - floor;
            let vis_clear = w.y - floor;
            let clear = vis_clear.min(phys_clear);
            let other = self.visual.ground_hands[1 - k];

            let clamp_reach = |target: Vec3| -> Vec3 {
                let to = target - s;
                let max_r = (reach - 0.004).max(0.05);
                if to.length() > max_r {
                    s + to.normalize() * max_r
                } else {
                    target
                }
            };

            match &mut self.visual.ground_hands[k] {
                None => {
                    if in_roll_plant {
                        let latch_near = (vis_clear <= 0.16 || phys_clear <= 0.15)
                            && (w - s).dot(roll_fwd) >= -0.25;
                        if can_latch && !self.visual.ground_hand_released[k] && latch_near {
                            let mut at = Vec3::new(w.x, floor + GROUND_PALM_H, w.z);
                            // Keep planted hands at least slightly wider than shoulder width so
                            // elbows never collapse inward toward the center while bearing load.
                            let sh_mid = 0.5 * (raw_joints[6] + raw_joints[10]);
                            let right_xz = roll_fwd.cross(Vec3::Y).normalize_or(Vec3::X);
                            let side = if k == 0 { -1.0 } else { 1.0 };
                            let min_lat = 0.5 * (raw_joints[10] - raw_joints[6]).length() + 0.03;
                            let lat = (at - sh_mid).dot(right_xz);
                            if side * lat < min_lat {
                                at += right_xz * (side * min_lat - lat);
                            }
                            // Plant hands directly under the shoulders (not stretched far forward)
                            // so straight reaching arms bend visibly as soon as weight loads them!
                            let fwd_off = (at - sh_mid).dot(roll_fwd);
                            if fwd_off > 0.04 {
                                at -= roll_fwd * (fwd_off - 0.04);
                            }
                            if (at - s).length() <= reach + 0.06 {
                                let fingers = compute_fingers(k, mid);
                                self.visual.ground_hands[k] = Some(crate::physics::GroundHand {
                                    at: at.to_array(),
                                    fingers: fingers.to_array(),
                                    weight: 1.0,
                                    planted: true,
                                    lifting: false,
                                    spot: at.to_array(),
                                });
                            }
                        }
                    } else {
                        let start_approach = can_latch
                            && self.cartwheel.snapdown_timer <= 0.0
                            && !self.visual.ground_hand_released[k]
                            && (clear < 0.62
                                || (self.cartwheel.from_bend
                                    && telem.torso_up_dot < 0.65
                                    && clear < 1.05));
                        if start_approach {
                            let fingers = compute_fingers(k, mid);
                            self.visual.ground_hands[k] = Some(crate::physics::GroundHand {
                                at: w.to_array(),
                                fingers: fingers.to_array(),
                                weight: if self.cartwheel.from_bend { 0.06 } else { 0.02 },
                                planted: false,
                                lifting: false,
                                spot: aim(k, s, floor, w).to_array(),
                            });
                        }
                    }
                }
                Some(h) if !h.planted && !h.lifting => {
                    // Pre-contact approach: guide the descending hand onto its center-line landing
                    // spot at full straight-arm extension so the elbow stays straight until touchdown!
                    if !can_latch || self.visual.ground_hand_released[k] || clear > 1.15 {
                        h.lifting = true;
                    } else if runs {
                        // The straight arm points at its place on the floor, and comes down right there.
                        let straight_r = (reach - 0.005).max(0.05);
                        let spot = Vec3::from_array(h.spot);
                        let near = smootherstep((h.at[1] - floor - 0.10) / 0.20);
                        let spot = spot + (aim(k, s, floor, w) - spot).clamp_length_max(4.0 * dt * near);
                        let to = spot - s;
                        h.weight = (h.weight + dt / TURNS_IN).min(1.0);
                        h.spot = spot.to_array();
                        let mut at = s + to.clamp_length_max(straight_r);
                        // Slower near the floor, and not all the way down before the arm is long enough: then it comes
                        // down once and never goes up again.
                        let high = h.at[1] - spot.y;
                        let short = smootherstep((to.length() - reach - 0.005) / 0.03);
                        at.y = at
                            .y
                            .max(h.at[1] - (high * (1.0 - (-SETTLES * dt).exp())).max(dt))
                            .max(spot.y + WAITS_AT * short);
                        h.at = at.to_array();
                        let desired_f = compute_fingers(k, mid);
                        let prev_f = Vec3::from_array(h.fingers);
                        h.fingers = prev_f.lerp(desired_f, (dt * 18.0).min(1.0)).normalize_or(desired_f).to_array();
                        if to.length() <= reach + 0.012 && at.y - spot.y < 0.012 && h.weight >= 1.0 {
                            h.at = spot.to_array();
                            h.planted = true;
                        }
                    } else {
                        let ramp_hi = if self.cartwheel.from_bend { 1.00 } else { 0.58 };
                        let ramp_lo = if self.cartwheel.from_bend { 0.24 } else { 0.15 };
                        let desired_w = smootherstep((ramp_hi - clear) / (ramp_hi - ramp_lo));
                        let max_step = if self.cartwheel.from_bend { dt / 0.045 } else { dt / 0.088 };
                        h.weight = (h.weight + (desired_w - h.weight).clamp(-max_step, max_step)).clamp(0.0, 1.0);

                        let mut land_xz = compute_land_xz(k, w, floor, other);
                        if self.cartwheel.running && !in_roll_plant {
                            // Out of a run the arm reaches far ahead: no further than it can touch the floor.
                            let shoulder = Vec3::new(s.x, 0.0, s.z);
                            let far = (reach * reach - (s.y - floor - GROUND_PALM_H).powi(2)).max(0.0).sqrt() * 0.95;
                            land_xz = shoulder + (land_xz - shoulder).clamp_length_max(far.max(0.05));
                        }
                        let straight_r = (reach - 0.005).max(0.05);
                        let horiz = (land_xz.x - s.x).hypot(land_xz.z - s.z).min(straight_r);
                        let y_straight = s.y - (straight_r * straight_r - horiz * horiz).max(0.0).sqrt();
                        // Keep approaching hand above 0.105 m until centering completes (`h.weight >= 0.76`),
                        // then set straight down and lock with zero floor slide.
                        let settle_u = smootherstep((h.weight - 0.72) / 0.14);
                        let mut hover = (1.0 - settle_u) * 0.075;
                        if self.cartwheel.running && (h.at[0] - land_xz.x).hypot(h.at[2] - land_xz.z) > 0.03 {
                            hover = hover.max(0.075);
                        }
                        let target_y = y_straight.max(floor + GROUND_PALM_H + hover);
                        let target = clamp_reach(Vec3::new(land_xz.x, target_y, land_xz.z));
                        let prev_at = Vec3::from_array(h.at);
                        let next_at = if h.weight < 0.02 {
                            target
                        } else {
                            // Track smoothly without single-frame teleports
                            let delta = target - prev_at;
                            let max_move = if self.cartwheel.from_bend { 9.6 * dt } else { 8.0 * dt };
                            if delta.length() > max_move {
                                prev_at + delta.normalize() * max_move
                            } else {
                                prev_at.lerp(target, (dt * 26.0).min(1.0))
                            }
                        };
                        // Prevent smoothing lag from pulling an airborne approaching hand inside
                        // straight-arm reach (which would prematurely bend the elbow before plant).
                        let next_at = {
                            let to = next_at - s;
                            let d = to.length();
                            if d > 1e-4 && d < straight_r {
                                let ext = s + (to / d) * straight_r;
                                if ext.y >= floor + GROUND_PALM_H + hover {
                                    ext
                                } else {
                                    next_at
                                }
                            } else {
                                next_at
                            }
                        };
                        h.at = next_at.to_array();
                        let desired_f = compute_fingers(k, mid);
                        let prev_f = Vec3::from_array(h.fingers);
                        h.fingers = prev_f.lerp(desired_f, (dt * 18.0).min(1.0)).normalize_or(desired_f).to_array();

                        let arrived_y = next_at.y - floor;
                        if (vis_clear <= 0.13 || phys_clear <= 0.115 || arrived_y <= 0.105)
                            && arrived_y <= 0.115
                            && h.weight >= 0.76
                        {
                            // Touchdown: lock stationary strictly at the arrived XZ spot (zero lateral jump!).
                            let lock_spot = Vec3::new(next_at.x, floor + GROUND_PALM_H, next_at.z);
                            // (Out of a run the body still comes toward the hand: it waits until the arm is
                            // long enough, or it would have to let go again at once.)
                            let spare = if self.cartwheel.running && !in_roll_plant { 0.010 } else { 0.055 };
                            if (lock_spot - s).length() <= reach + spare {
                                h.at = lock_spot.to_array();
                                h.weight = (h.weight + dt / 0.06).min(1.0);
                                h.planted = true;
                            }
                        }
                    }
                }
                Some(h) if !h.lifting => {
                    // Planted & weight-bearing: keep `h.at` and `h.fingers` completely stationary!
                    h.weight = (h.weight + dt / 0.06).min(1.0);
                    let at = Vec3::from_array(h.at);
                    let dist = (at - s).length();
                    let should_lift = if in_roll_plant {
                        dist > reach - 0.04 || roll_u >= 0.33 || (at - s).dot(roll_fwd) < -0.14
                    } else if !in_plant {
                        true
                    } else {
                        // The palm that carries the body is still down: the one that is seen stays, too.
                        let carries = self.cartwheel.hand_anchor[k].is_some() && phys_clear < 0.12;
                        let phys_lifted =
                            phys_clear > 0.175 && self.cartwheel.hand_anchor[k].is_none();
                        pushing_off
                            || snap_rising
                            || phys_lifted
                            || dist > reach + if carries { holds_on } else { RUNNING[1] }
                            || (self.cartwheel.inverted
                                && telem.torso_up_dot > 0.10
                                && vis_clear > 0.13)
                    };
                    if should_lift {
                        h.lifting = true;
                        self.visual.ground_hand_released[k] = true;
                    }
                }
                Some(h) => {
                    // Smooth lift-off release (~0.16 s = ~10 frames) so the arm peels cleanly off
                    // the floor and blends back to the raw pose with zero 1-frame snap.
                    let release_dur = if h.planted { 0.16 } else { 0.10 };
                    h.weight -= dt / release_dur;
                    if h.weight <= 0.0 {
                        self.visual.ground_hands[k] = None;
                    }
                }
            }
        }

        // Smoothly rate-limit rendered wrist rotations across approach, plant, and release so a
        // wrist blending between raw physics and flat-palm orientation never flips 180 deg in 1 frame.
        let mut target_pose = self.bones_without_hands();
        self.hands_on_wall(&mut target_pose);
        self.apply_ground_hands_ik(&mut target_pose);
        for (k, end) in [(0usize, 8usize), (1usize, 12usize)] {
            let target_q = target_pose.rot[end];
            let active = in_plant || self.visual.ground_hands[k].is_some();
            let planted = self.visual.ground_hands[k].is_some_and(|h| h.planted && !h.lifting);
            let approaching = self.visual.ground_hands[k].is_some_and(|h| !h.lifting);
            match self.visual.ground_hand_rot[k] {
                None => {
                    if active {
                        self.visual.ground_hand_rot[k] = Some(target_q.to_array());
                    }
                }
                Some(prev_arr) => {
                    let prev_q = Quat::from_array(prev_arr).normalize();
                    let gap = prev_q.angle_between(target_q);
                    let max_rate = if planted {
                        36.0
                    } else if approaching {
                        28.0
                    } else {
                        18.0
                    };
                    let step = max_rate * dt;
                    let next_q = if gap > step {
                        prev_q.slerp(target_q, step / gap).normalize()
                    } else {
                        target_q
                    };
                    if !active && gap <= step + 0.02 {
                        self.visual.ground_hand_rot[k] = None;
                    } else {
                        self.visual.ground_hand_rot[k] = Some(next_q.to_array());
                    }
                }
            }
        }
    }

    /// Applies 2-bone arm IK and flat downward palm orientation for each locked ground hand
    /// (without the final rate-limited wrist override).
    fn apply_ground_hands_ik(&self, pose: &mut BonePose) {
        if self.visual.ground_hands.iter().all(Option::is_none) {
            return;
        }
        let j = pose.joints();
        for (k, (root, mid, end)) in [(6usize, 7usize, 8usize), (10, 11, 12)].into_iter().enumerate() {
            let Some(h) = self.visual.ground_hands[k] else { continue };
            let u = smootherstep(h.weight);
            if u <= 1e-4 {
                continue;
            }
            let mut there = *pose;
            // Lift vertically off the anchored spot immediately on release before blending back
            // horizontally so the hand clears concrete cleanly with zero takeoff slide or snap.
            let peel_up = if h.lifting {
                (1.0 - h.weight).clamp(0.0, 1.0) * 0.68 + if h.planted { 0.0 } else { 0.08 }
            } else {
                0.0
            };
            let at = Vec3::from_array(h.at) + Vec3::Y * peel_up;
            let fingers = Vec3::from_array(h.fingers);
            let (elbow_dir, target_at) = if self.safety_roll.is_active() {
                // Flare elbows cleanly outside shoulder width during a Parkour Safety Roll.
                let elbow_local = Vec3::new(if k == 0 { -0.72 } else { 0.72 }, 0.0, 0.80);
                ((pose.rot[2] * elbow_local).normalize_or(Vec3::Z), at)
            } else {
                // Stable chest-frame anterior-inferior-lateral elbow hint (-Z = chest front, -Y = hips,
                // +/-X = outward): never collinear with the reaching arm during bending entry, and
                // projects cleanly onto forward-outward (-Z, +/-X) during overhead handstand. While the
                // trailing arm of a bend-entry cartwheel is still high, smoothly bias the elbow hint
                // outward so it arcs around the trailing side instead of crossing the chest/head.
                let is_trailing = self.cartwheel.from_bend
                    && ((self.cartwheel.roll_sign >= 0.0 && k == 1)
                        || (self.cartwheel.roll_sign < 0.0 && k == 0));
                let base_hint = Vec3::new(if k == 0 { -0.52 } else { 0.52 }, -0.52, -0.76);
                let local_hint = if is_trailing && !h.planted && !h.lifting {
                    let floor = self.sample_surface_y(at.x, at.y + 0.35, at.z, 2.0);
                    let out_u = smootherstep((at.y - floor - 0.16) / 0.34);
                    let out_hint = Vec3::new(if k == 0 { -0.88 } else { 0.88 }, -0.18, -0.44);
                    base_hint.lerp(out_hint, out_u)
                } else {
                    base_hint
                };
                let elbow_dir = (pose.rot[2] * local_hint).normalize_or(Vec3::NEG_Z);
                let reach = (j[mid] - j[root]).length() + (j[end] - j[mid]).length();
                let target_at = if !h.planted && !h.lifting {
                    let raw_blend = j[end].lerp(at, u);
                    let to = raw_blend - j[root];
                    let d = to.length();
                    let straight_r = (reach - 0.002).max(0.05);
                    if d > 1e-4 && d < straight_r {
                        let ext = j[root] + (to / d) * straight_r;
                        if ext.y < 0.04 {
                            raw_blend
                        } else if self.cartwheel.running {
                            ext.lerp(raw_blend, u)
                        } else {
                            ext
                        }
                    } else {
                        raw_blend
                    }
                } else {
                    at
                };
                (elbow_dir, target_at)
            };
            let hint = (j[root] + target_at) * 0.5 + elbow_dir * 0.35;
            there.reach(root, mid, end, hint, target_at);
            let flat_hand = crate::character::palm_orientation(k, Vec3::NEG_Y, fingers);
            if (h.planted || self.cartwheel.running) && !self.safety_roll.is_active() {
                // Turning the forearm for the palm moves the wrist a little: once more, for it to stay where it is.
                for _ in 0..3 {
                    let mut turned = there;
                    turned.rot[mid] = crate::character::pronate_forearm(there.rot[mid], flat_hand, 0.85 * u);
                    let off = target_at - turned.joints()[end];
                    let goal = there.joints()[end] + off;
                    there.reach(root, mid, end, hint, goal);
                }
            }
            there.rot[mid] = crate::character::pronate_forearm(there.rot[mid], flat_hand, 0.85 * u);
            there.rot[end] = flat_hand;
            for b in [root, mid, end] {
                pose.rot[b] = pose.rot[b].slerp(there.rot[b], u).normalize();
            }
        }
    }

    /// Applies 2-bone arm IK, flat downward palm orientation, and rate-limited wrist smoothing.
    fn hands_on_ground(&self, pose: &mut BonePose) {
        self.apply_ground_hands_ik(pose);
        for (k, end) in [(0usize, 8usize), (1usize, 12usize)] {
            if let Some(q) = self.visual.ground_hand_rot[k] {
                pose.rot[end] = Quat::from_array(q).normalize();
            }
        }
    }

    /// `rendered_bones` before the hands are put on a wall.
    pub(crate) fn bones_without_hands(&self) -> BonePose {
        let rot = bone_rotations(self);
        let p = Vec3::from_array(self.part_pose(BodyPart::Pelvis).translation);
        let pelvis = p
            + rot[0] * Vec3::new(0.0, -0.02, 0.0)
            - Vec3::Y * (self.visual.foot_lock.pelvis_drop + self.visual.ground_hand_drop);
        let mut pose = BonePose { pelvis, rot };
        if let Some(moment) = self.visual.foot_lock.run_moment() {
            crate::motion_edits::apply_to_pose(&self.visual.foot_lock.edit, moment, &mut pose);
            self.edit_run_pose(moment, &mut pose);
        }
        if self.cartwheel.running
            && self.visual.ground_hand_drop > 0.0
            && self.fall.phase == FallPhase::None
            && self.cartwheel_turned() < GOES_OVER
        {
            // The hips sink for the arms, and the knee of a leg that is still near the floor gives way for it.
            let j = pose.joints();
            let floors = [15, 19].map(|b: usize| self.sample_surface_y(j[b].x, j[b].y + 0.35, j[b].z, 2.0));
            pose.keep_feet_above(floors, 1.0);
        }
        if matches!(self.fall.phase, FallPhase::Bracing | FallPhase::Limp) && p.y < 3.0 + self.fall.floor {
            let joints = pose.joints();
            // The trunk may hang over the edge of what the legs lie on.
            let under = [0, 2, 4]
                .map(|b| self.sample_surface_y(joints[b].x, joints[b].y + 0.1, joints[b].z, 6.0))
                .into_iter()
                .fold(0.0, f32::max);
            let floor = self.fall.floor.min(under) - SKIN_GIVE;
            // An arm or leg that hangs over an edge stays there.
            let limb_floors = LIMBS.map(|(_, _, end)| {
                let p = joints[end];
                floor.min(self.sample_surface_y(p.x, floor + 0.4, p.z, 6.0) - SKIN_GIVE)
            });
            if self.fall.phase == FallPhase::Limp && !self.collisions.thrown {
                // (On the back only until they come out from under it, so that it ends up flat.)
                let props = 1.0 - self.lies_on_the_back() * smootherstep((self.fall.time - 0.3) / 0.6);
                for _ in 0..2 {
                    pose.rest_on_the_arms([limb_floors[0], limb_floors[1]], props);
                }
            }
            pose.keep_each_above(floor, limb_floors);
            if self.fell_off_a_crate() {
                // An arm right below its shoulder swings aside only a little each time.
                for _ in 0..3 {
                    pose.keep_each_above(floor, limb_floors);
                }
            }
        } else {
            self.stand_on_the_soles(&mut pose);
            let catches_itself = self.fall.phase == FallPhase::Recovering && self.collisions.catches_itself();
            if self.cartwheel.landing.is_some_and(|t| t > 0.0) || catches_itself {
                // In the deep squat out of a Cart-Full, or stepping on after a trip, the shins lean far over the
                // toes, which would go into the floor.
                let j = pose.joints();
                let floors = [15, 19].map(|b: usize| self.sample_surface_y(j[b].x, j[b].y + 0.35, j[b].z, 2.0));
                pose.keep_feet_above(floors, 1.0);
            }
        }
        pose
    }

    /// Updates per-leg smoothed sole-floor lift so `stand_on_the_soles` keeps landing soles above
    /// concrete without single-frame straight<->bent knee snaps in slow motion.
    pub(crate) fn update_sole_lifts(&mut self, dt: f32) {
        let hold = self.sole_hold();
        if hold <= 0.0 || matches!(self.fall.phase, FallPhase::Bracing | FallPhase::Limp) {
            let decay = 2.0 * dt;
            for l in &mut self.visual.sole_lift {
                *l = (*l - decay).max(0.0);
            }
            return;
        }
        let prev = self.visual.sole_lift;
        self.visual.sole_lift = [0.0; 2];
        let base = self.bones_without_hands();
        let joints = base.joints();
        let mut next = [0.0_f32; 2];
        for (k, (root, _mid, end)) in LIMBS.into_iter().filter(|l| l.2 > 12).enumerate() {
            let (low, at) = base.lowest(&joints, &[end, end + 1]);
            let floor = self.sample_surface_y(at.x, joints[root].y, at.z, 6.0) - SKIN_GIVE;
            let want = if low < floor { ((floor - low) * hold).min(0.28) } else { 0.0 };
            let rate = if want > prev[k] { 2.2 } else { 1.6 };
            next[k] = prev[k] + (want - prev[k]).clamp(-rate * dt, rate * dt);
        }
        self.visual.sole_lift = next;
    }

    /// The simulated legs end in a rounded tip without a foot. Where a deep crouch needs more bend
    /// than an ankle has, the heel of the visible foot comes up and the ball stays on the floor; and
    /// legs that are placed by posture bend as far as the hips are still low after a landing.
    fn stand_on_the_soles(&self, pose: &mut BonePose) {
        for (k, (root, mid, end)) in LIMBS.into_iter().filter(|l| l.2 > 12).enumerate() {
            let lift = self.visual.sole_lift[k];
            if lift <= 1e-4 {
                continue;
            }
            let joints = pose.joints();
            // Always bias the knee hint in the thigh's anatomical forward direction (-Z) so a
            // straight landing leg never hits a collinear singularity or flips sideways/backward.
            let hint = joints[mid] + pose.rot[root] * Vec3::NEG_Z * 0.18;
            pose.reach(root, mid, end, hint, joints[end] + Vec3::Y * lift);
        }
    }

    /// Chooses the recording for the way the body lies and starts it.
    pub(crate) fn start_get_up(&mut self) {
        let now = self.rendered_bones();
        let joints = now.joints();
        let floor = self.sample_surface_y(now.pelvis.x, now.pelvis.y + 0.05, now.pelvis.z, 4.0);
        let lib = library();
        let total: f32 = LANDMARKS.iter().map(|l| l.1).sum();
        let center = |j: &[Vec3; N]| {
            LANDMARKS.iter().map(|&(b, w)| j[b] * w).sum::<Vec3>() / total
        };
        let here = center(&joints);
        let sunk = (floor - now.lowest_skin()).clamp(0.0, 0.2);
        let bodies = self.rig.bodies.map(|h| *self.rigid_body_set[h].position());
        let mut best: Option<(f32, GetUp)> = None;
        for (c, clip) in lib.clips.iter().enumerate() {
            for mirror in [false, true] {
                for frame in (0..=clip.lies_until).step_by(3) {
                    let pose = clip.frames[frame];
                    let pose = if mirror { pose.mirror() } else { pose };
                    let there_j = pose.joints();
                    let there = center(&there_j);
                    // Best turn about the vertical that lays the recording over the body.
                    let (mut s, mut k) = (0.0, 0.0);
                    for &(b, w) in &LANDMARKS {
                        let (a, b) = (there_j[b] - there, joints[b] - here);
                        s += w * (a.z * b.x - a.x * b.z);
                        k += w * (a.x * b.x + a.z * b.z);
                    }
                    let yaw = s.atan2(k);
                    let turn = Quat::from_rotation_y(yaw);
                    let mut shift = here - turn * there;
                    shift.y = floor;
                    let mut cost = 0.0;
                    for &(b, w) in &LANDMARKS {
                        cost += w * (turn * there_j[b] + shift - joints[b]).length_squared();
                    }
                    cost /= total;
                    // Which way the chest and the hips face matters more than where they are.
                    for b in [0, 2] {
                        cost += 0.06 * (turn * pose.rot[b]).angle_between(now.rot[b]).powi(2);
                    }
                    // Lying on the chest, legs split or folded under it, people push up from there. The
                    // recordings from the side would first throw the whole body over onto its back.
                    let faces_down = |chest: Quat| (chest * Vec3::NEG_Z).y < -0.4;
                    if faces_down(now.rot[2]) && !faces_down(pose.rot[2]) {
                        cost += 1.0;
                    }
                    cost += 0.004 * frame as f32 / clip.fps;
                    if best.as_ref().is_some_and(|b| b.0 <= cost) {
                        continue;
                    }
                    let mut g = GetUp {
                        clip: c,
                        mirror,
                        yaw,
                        shift,
                        floor,
                        frame: frame as f32,
                        from_pelvis: Vec3::ZERO,
                        from_local: now.local(),
                        from_joints: joints,
                        gather_time: 0.0,
                        followed: now.local(),
                        time: 0.0,
                        sunk,
                        bodies,
                        pose: now,
                        weight: 1.0,
                    };
                    let (moved, blocked) = self.make_room(&g);
                    g.shift += moved;
                    cost += 0.5 * moved.length_squared() + if blocked { 4.0 } else { 0.0 };
                    if best.as_ref().is_none_or(|b| cost < b.0) {
                        best = Some((cost, g));
                    }
                }
            }
        }
        let Some((_, mut g)) = best else { return };
        let first = g.recorded(g.frame);
        g.from_pelvis = now.pelvis - first.pelvis;
        let local = first.local();
        let turn = |range: std::ops::Range<usize>| {
            range.map(|i| g.from_local[i].angle_between(local[i])).fold(0.0, f32::max)
        };
        g.gather_time = (0.20 + (turn(0..5) / TRUNK_RATE).max(turn(5..N) / LIMB_RATE))
            .max(0.20 + g.from_pelvis.length() / 0.5)
            .clamp(0.45, 1.5);
        self.get_up = Some(g);
        let end = g.recorded(f32::MAX);
        let fwd = end.rot[0] * -Vec3::Z;
        self.facing_yaw = (-fwd.x).atan2(-fwd.z);
    }

    /// How far a get up has to move to stay clear of walls and obstacles, and whether it would
    /// still run into one or step off a ledge there.
    fn make_room(&self, g: &GetUp) -> (Vec3, bool) {
        let clip = &library().clips[g.clip];
        let last = (clip.frames.len() - 1) as f32;
        let filter = Self::env_query_filter();
        let probes: Vec<(Vec3, f32)> = [0.0, 0.3, 0.5, 0.65, 0.8, 1.0]
            .iter()
            .flat_map(|t| {
                let pose = g.recorded(g.frame + (last - g.frame) * t);
                let j = pose.joints();
                [(j[0], 0.17), (j[2], 0.17), (j[4], 0.15), (j[14], 0.07), (j[18], 0.07), (j[15], 0.05), (j[19], 0.05)]
            })
            .filter(|(p, r)| p.y > g.floor + r + 0.02)
            .collect();
        let hit = |p: Vec3, r: f32| -> Option<Vec3> {
            let (_, proj) = self.query_pipeline.project_point(
                &self.rigid_body_set,
                &self.collider_set,
                &point![p.x, p.y, p.z],
                false,
                filter,
            )?;
            let to = p - v3(proj.point.coords);
            let gap = if proj.is_inside { -to.length() } else { to.length() };
            let mut out = if proj.is_inside { -to } else { to };
            // Floors are handled by height, only push sideways.
            if out.y.abs() > out.length() * 0.8 {
                return None;
            }
            out.y = 0.0;
            (gap < r).then(|| out.normalize_or_zero() * (r - gap))
        };
        let mut moved = Vec3::ZERO;
        for _ in 0..6 {
            let mut push = Vec3::ZERO;
            for &(p, r) in &probes {
                if let Some(d) = hit(p + moved, r + 0.03) {
                    if d.length_squared() > push.length_squared() {
                        push = d;
                    }
                }
            }
            if push.length() < 0.005 {
                break;
            }
            moved += push;
        }
        let into_wall = probes.iter().any(|&(p, r)| hit(p + moved, r - 0.02).is_some());
        let off_ledge = [0.6, 1.0].iter().any(|t| {
            let j = g.recorded(g.frame + (last - g.frame) * t).joints();
            [15, 19].iter().any(|&b| {
                let p = j[b] + moved;
                (self.sample_surface_y(p.x, g.floor + 0.5, p.z, 4.0) - g.floor).abs() > 0.05
            })
        });
        (moved, into_wall || off_ledge)
    }

    /// Moves the get up on by one step and poses the simulated bodies. Runs after the solver, so
    /// what the recording says is what happens.
    pub(crate) fn step_get_up(&mut self, dt: f32) {
        let Some(mut g) = self.get_up else { return };
        if self.fall.phase != FallPhase::GettingUp {
            g.weight -= dt / RELEASE_TIME;
            self.get_up = (g.weight > 0.0).then_some(g);
            return;
        }
        if g.time > g.gather_time {
            // On a ramp the feet come to stand higher or lower than the hips have lain.
            let j = g.pose.joints();
            let under = [15, 19].map(|b: usize| self.sample_surface_y(j[b].x, g.pose.pelvis.y, j[b].z, 2.0));
            let to = (under[0].max(under[1]) - g.floor).clamp(-0.35 * dt, 0.35 * dt);
            g.floor += to;
            g.shift.y += to;
        }
        g.advance(dt, &self.run_edits.moves);
        g.bodies = self.pose_bodies(&g.pose, g.bodies, dt);
        self.get_up = Some(g);
    }

    /// Where the simulated bodies are when the character is posed like this.
    pub(crate) fn bodies_of_pose(pose: &BonePose) -> [Isometry<Real>; 11] {
        use RigBone as B;
        let na_q = |b: RigBone| {
            let q = pose.rot[b as usize];
            Rotation::from_quaternion(rapier3d::na::Quaternion::new(q.w, q.x, q.y, q.z))
        };
        let up = pose.rot[0] * Vec3::new(0.0, 0.02, 0.0) + pose.pelvis;
        let mut placed = [Isometry::identity(); 11];
        placed[0] = Isometry::from_parts(vector![up.x, up.y, up.z].into(), na_q(B::Pelvis));
        // (part, bone, parent part, anchor on the parent, anchor on the part), as in `spawn_humanoid`
        let chain = [
            (1, B::Chest, 0, [0.0, 0.11], 0.20),
            (2, B::Head, 1, [0.0, 0.22], 0.13),
            (3, B::LeftUpperArm, 1, [-0.21, 0.16], -0.13),
            (4, B::LeftForearm, 3, [0.0, -0.14], -0.14),
            (5, B::RightUpperArm, 1, [0.21, 0.16], -0.13),
            (6, B::RightForearm, 5, [0.0, -0.14], -0.14),
            (7, B::LeftThigh, 0, [-0.11, -0.09], -0.19),
            (8, B::LeftShin, 7, [0.0, -0.21], -0.21),
            (9, B::RightThigh, 0, [0.11, -0.09], -0.19),
            (10, B::RightShin, 9, [0.0, -0.21], -0.21),
        ];
        for (part, bone, parent, on_parent, to_center) in chain {
            let q = na_q(bone);
            let at = placed[parent] * point![on_parent[0], on_parent[1], 0.0];
            placed[part] = Isometry::from_parts((at.coords + q * vector![0.0, to_center, 0.0]).into(), q);
        }
        placed
    }

    fn pose_bodies(&mut self, pose: &BonePose, before: [Isometry<Real>; 11], dt: f32) -> [Isometry<Real>; 11] {
        let placed = Self::bodies_of_pose(pose);
        for ((h, iso), was) in self.rig.bodies.into_iter().zip(placed).zip(before) {
            let rb = &mut self.rigid_body_set[h];
            let v = (iso.translation.vector - was.translation.vector) / dt.max(1e-4);
            let w = (iso.rotation * was.rotation.inverse()).scaled_axis() / dt.max(1e-4);
            rb.set_position(iso, true);
            rb.set_linvel(v.cap_magnitude(6.0), true);
            rb.set_angvel(w.cap_magnitude(15.0), true);
        }
        placed
    }

    /// True when the player may take over: the character stands, or stands well enough to walk off.
    pub(crate) fn get_up_done(&self, input: &LimbInput) -> bool {
        let wants_to_go = input.move_dir[0].hypot(input.move_dir[1]) > 0.2 || input.push_off;
        self.get_up.as_ref().is_none_or(|g| g.finished() || (g.stands() && wants_to_go))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn planted_hands_in_all_recordings_use_palms_not_backs() {
        let lib = library();
        let mut total_planted = 0usize;
        for clip in &lib.clips {
            for mirror in [false, true] {
                for (fi, &raw) in clip.frames.iter().enumerate() {
                    let pose = if mirror { raw.mirror() } else { raw };
                    let j = pose.joints();
                    for (right, elbow, wrist) in [(false, 7usize, 8usize), (true, 11, 12)] {
                        let wy = j[wrist].y;
                        let ey = j[elbow].y;
                        // Weight-bearing push-off: wrist near the floor with elbow above it.
                        if wy < 0.11 && (ey - wy) > 0.10 {
                            total_planted += 1;
                            let palm_y = pose.palm_normal(right).y;
                            assert!(
                                palm_y < -0.75,
                                "{} (mirror={mirror}) frame {fi} {} hand planted with palm.y={palm_y:+.2} (expected palm down < -0.75)",
                                clip.name,
                                if right { "right" } else { "left" }
                            );
                        }
                    }
                }
            }
        }
        assert!(total_planted >= 400, "Expected substantial planted-hand frames across recordings, got {total_planted}");
    }
}
