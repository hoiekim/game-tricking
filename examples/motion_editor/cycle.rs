//! One averaged gait cycle as a stick figure, from the game or from a recording.

use std::fmt::Write as _;

use game_tricking::character::RigBone;
use game_tricking::motion_edits::{Gait, RunEdits};
use game_tricking::physics::{LimbInput, ParkourWorld};
use rapier3d::na::Vector3;

/// Samples per cycle: three between neighbouring edit points.
pub const SAMPLES: usize = 60;

/// Joints of the stick figure, in order.
pub const JOINTS: [&str; 19] = [
    "hips", "back_1", "back_2", "neck", "head", "l_shoulder", "l_elbow", "l_wrist", "l_hip", "l_knee",
    "l_ankle", "l_toe", "r_shoulder", "r_elbow", "r_wrist", "r_hip", "r_knee", "r_ankle", "r_toe",
];
pub const N: usize = JOINTS.len();
const L_HIP: usize = 8;
const R_HIP: usize = 15;

pub type Figure = [[f32; 3]; N];

/// Joints are `[right, up, forward]` in metres, from the floor under the middle of the hips.
/// Sample 0 is the left foot's landing, sample 30 the right foot's.
#[derive(Debug, Clone)]
pub struct Cycle {
    pub speed: f32,
    pub cycle_time: f32,
    /// Time one foot stays down (s), and time from its lift to the other foot's landing.
    pub ground_time: f32,
    pub air_time: f32,
    /// Hip to ankle (m).
    pub leg: f32,
    pub joints: Vec<Figure>,
    pub contact: Vec<[bool; 2]>,
}

pub fn dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    (0..3).map(|i| (a[i] - b[i]).powi(2)).sum::<f32>().sqrt()
}

pub fn mix(a: &Figure, b: &Figure, u: f32) -> Figure {
    std::array::from_fn(|j| std::array::from_fn(|i| a[j][i] + (b[j][i] - a[j][i]) * u))
}

/// World joints (+Y up) to `[right, up, forward]` about the hips. `fwd` is the horizontal
/// direction of travel `[x, z]`.
pub fn localize(world: &Figure, fwd: [f32; 2], ground: f32) -> Figure {
    let mid = |i: usize| 0.5 * (world[L_HIP][i] + world[R_HIP][i]);
    let (ox, oz) = (mid(0), mid(2));
    std::array::from_fn(|j| {
        let [x, y, z] = world[j];
        let (x, z) = (x - ox, z - oz);
        [z * fwd[0] - x * fwd[1], y - ground, x * fwd[0] + z * fwd[1]].map(|v| if v == 0.0 { 0.0 } else { v })
    })
}

/// Fills in the hips (the middle between the hip joints) and the two points a third and two thirds
/// of the way along the spine joints from there to the neck, so that every skeleton's back is drawn
/// and measured alike, however many spine joints it has.
pub fn with_back(mut f: Figure, spine: &[[f32; 3]]) -> Figure {
    let blend = |a: [f32; 3], b: [f32; 3], u: f32| -> [f32; 3] { std::array::from_fn(|i| a[i] + (b[i] - a[i]) * u) };
    let hips = blend(f[L_HIP], f[R_HIP], 0.5);
    let line: Vec<[f32; 3]> = [hips].iter().chain(spine).chain([&f[3]]).copied().collect();
    let total: f32 = line.windows(2).map(|w| dist(w[0], w[1])).sum();
    let along = |t: f32| {
        let mut left = t * total;
        for w in line.windows(2) {
            let d = dist(w[0], w[1]);
            if left <= d {
                return blend(w[0], w[1], left / d.max(1e-6));
            }
            left -= d;
        }
        line[line.len() - 1]
    };
    (f[0], f[1], f[2]) = (hips, along(1.0 / 3.0), along(2.0 / 3.0));
    f
}

pub fn leg_length(f: &Figure) -> f32 {
    let side = |h: usize| dist(f[h], f[h + 1]) + dist(f[h + 1], f[h + 2]);
    0.5 * (side(L_HIP) + side(R_HIP))
}

impl Cycle {
    /// Runs the game's own simulation in a straight line with these edits and averages the
    /// character the player sees over several strides.
    pub fn of_game(gait: Gait, edits: &RunEdits) -> Result<Self, String> {
        const DT: f32 = 1.0 / 60.0;
        const WARM_UP: usize = 240;
        const FRAMES: usize = 300;
        let mut w = ParkourWorld::new_runway_at(Vector3::new(0.0, 0.94, 0.0));
        w.run_edits = edits.clone();
        let input = LimbInput { move_dir: [0.0, gait.input()], ..Default::default() };
        // (unwrapped cycle phase, joints, stance share)
        let mut frames: Vec<(f32, Figure, f32)> = Vec::new();
        let (mut from, mut to) = ([0.0; 3], [0.0; 3]);
        for i in 0..WARM_UP + FRAMES {
            let t = w.step(DT, input);
            if i < WARM_UP {
                continue;
            }
            let m = w.foot_lock.run_moment().ok_or("the character stopped running")?;
            let j = w.rendered_bones().joints();
            let at = |b: RigBone| j[b as usize].to_array();
            use RigBone as B;
            let world: Figure = [
                [0.0; 3], [0.0; 3], [0.0; 3], at(B::Neck), at(B::Head),
                at(B::LeftUpperArm), at(B::LeftForearm), at(B::LeftHand),
                at(B::LeftThigh), at(B::LeftShin), at(B::LeftFoot), at(B::LeftToe),
                at(B::RightUpperArm), at(B::RightForearm), at(B::RightHand),
                at(B::RightThigh), at(B::RightShin), at(B::RightFoot), at(B::RightToe),
            ];
            let world = with_back(world, &[at(B::Spine), at(B::Chest)]);
            let phase = match frames.last() {
                // (Small steps back happen while the leg timing settles.)
                Some(&(p, ..)) => p + (m.phase - p + 0.5).rem_euclid(1.0) - 0.5,
                None => m.phase,
            };
            if i == WARM_UP {
                from = t.pelvis_pos;
            }
            to = t.pelvis_pos;
            frames.push((phase, localize(&world, [m.forward.x, m.forward.z], t.ground_y), m.duty));
        }
        let (first, last) = (frames[0].0, frames[frames.len() - 1].0);
        let (start, strides) = (first.ceil(), (last - first.ceil()).floor() as usize);
        if strides < 2 {
            return Err("the character didn't complete two strides".into());
        }
        let duration = (frames.len() - 1) as f32 * DT;
        let cycle_time = duration / (last - first);
        let duty = frames.iter().map(|f| f.2).sum::<f32>() / frames.len() as f32;
        let mut joints = vec![[[0.0; 3]; N]; SAMPLES];
        let mut k = 0;
        for i in 0..strides * SAMPLES {
            let p = start + i as f32 / SAMPLES as f32;
            while k + 2 < frames.len() && frames[k + 1].0 < p {
                k += 1;
            }
            let (a, b) = (&frames[k], &frames[k + 1]);
            let f = mix(&a.1, &b.1, ((p - a.0) / (b.0 - a.0).max(1e-6)).clamp(0.0, 1.0));
            for (sum, v) in joints[i % SAMPLES].iter_mut().flatten().zip(f.iter().flatten()) {
                *sum += v / strides as f32;
            }
        }
        let down = |i: usize, side: usize| (i as f32 / SAMPLES as f32 + 0.5 * side as f32) % 1.0 < duty;
        Ok(Self {
            speed: ((to[0] - from[0]).powi(2) + (to[2] - from[2]).powi(2)).sqrt() / duration,
            cycle_time,
            ground_time: duty * cycle_time,
            air_time: (0.5 - duty) * cycle_time,
            leg: joints.iter().map(leg_length).sum::<f32>() / SAMPLES as f32,
            contact: (0..SAMPLES).map(|i| [down(i, 0), down(i, 1)]).collect(),
            joints,
        })
    }

    pub fn to_json(&self) -> String {
        let mut s = format!(
            "{{\"speed\":{:.4},\"cycle_time\":{:.4},\"ground_time\":{:.4},\"air_time\":{:.4},\"leg\":{:.4},\"joints\":[",
            self.speed, self.cycle_time, self.ground_time, self.air_time, self.leg
        );
        for (i, f) in self.joints.iter().enumerate() {
            s.push_str(if i > 0 { ",[" } else { "[" });
            for (j, [x, y, z]) in f.iter().enumerate() {
                let _ = write!(s, "{}[{x:.4},{y:.4},{z:.4}]", if j > 0 { "," } else { "" });
            }
            s.push(']');
        }
        s.push_str("],\"contact\":[");
        for (i, [l, r]) in self.contact.iter().enumerate() {
            let _ = write!(s, "{}[{l},{r}]", if i > 0 { "," } else { "" });
        }
        s.push_str("]}");
        s
    }

    /// A recording's cycle as a small text file (`jog_recording.csv`).
    pub fn to_csv(&self, note: &str) -> String {
        let mut s: String = note.lines().map(|l| format!("# {l}\n")).collect();
        let _ = writeln!(
            s,
            "cycle,{:.4},{:.4},{:.4},{:.4},{:.4}",
            self.speed, self.cycle_time, self.ground_time, self.air_time, self.leg
        );
        for (f, c) in self.joints.iter().zip(&self.contact) {
            let _ = write!(s, "f,{},{}", c[0] as u8, c[1] as u8);
            for v in f.iter().flatten() {
                let _ = write!(s, ",{v:.4}");
            }
            s.push('\n');
        }
        s
    }

    pub fn parse(csv: &str) -> Result<Self, String> {
        let mut out: Option<Self> = None;
        for line in csv.lines().filter(|l| !l.is_empty() && !l.starts_with('#')) {
            let (tag, rest) = line.split_once(',').ok_or("bad line")?;
            let v: Vec<f32> = rest.split(',').map(str::parse).collect::<Result<_, _>>().map_err(|e| format!("{e}"))?;
            match (tag, &mut out) {
                ("cycle", None) if v.len() == 5 => {
                    out = Some(Self {
                        speed: v[0],
                        cycle_time: v[1],
                        ground_time: v[2],
                        air_time: v[3],
                        leg: v[4],
                        joints: Vec::new(),
                        contact: Vec::new(),
                    })
                }
                ("f", Some(c)) if v.len() == 2 + 3 * N => {
                    c.contact.push([v[0] > 0.5, v[1] > 0.5]);
                    c.joints.push(std::array::from_fn(|j| std::array::from_fn(|i| v[2 + 3 * j + i])));
                }
                _ => return Err(format!("unexpected line {tag}")),
            }
        }
        out.filter(|c| c.joints.len() == SAMPLES).ok_or_else(|| "incomplete cycle".into())
    }
}
