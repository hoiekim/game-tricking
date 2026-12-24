//! The recorded runners: which file, which frames, and how to read them (BVH).

use std::path::{Path, PathBuf};

use game_tricking::motion_edits::Gait;

use super::cycle::{leg_length, localize, mix, with_back, Cycle, Figure, N, SAMPLES};

/// Folder for recordings that must not be committed (ignored by git).
pub const FOLDER: &str = "motion_references";

pub struct Recording {
    pub gait: Gait,
    pub file: &'static str,
    /// First and past-the-last frame of the steady strides used.
    frames: (usize, usize),
    /// The file's joint names from the neck on, in the order of `cycle::JOINTS`.
    joints: [&'static str; N - 3],
    /// The file's spine joints from the hips up to below the neck.
    spine: &'static [&'static str],
    /// Whether a planted foot is told by standing still, or by its height alone.
    contact_by_stillness: bool,
    pub credit: &'static str,
    pub page: &'static str,
    /// Whether its licence lets edits copied from it be committed to the game.
    pub may_copy: bool,
    /// The averaged cycle that ships with the tool, if its licence allows.
    shipped: Option<&'static str>,
}

pub const RECORDINGS: [Recording; 2] = [
    Recording {
        gait: Gait::Jog,
        file: "Neutral_FR.bvh",
        frames: (455, 585),
        joints: [
            "Neck", "Head", "LeftShoulder", "LeftElbow", "LeftWrist", "LeftHip",
            "LeftKnee", "LeftAnkle", "LeftToe", "RightShoulder", "RightElbow", "RightWrist", "RightHip",
            "RightKnee", "RightAnkle", "RightToe",
        ],
        spine: &["Chest", "Chest2", "Chest3", "Chest4"],
        contact_by_stillness: true,
        credit: "The 100STYLE Dataset - Ian Mason, Neutral_FR, CC BY 4.0",
        page: "https://www.ianxmason.com/100style/",
        may_copy: true,
        shipped: Some(include_str!("jog_recording.csv")),
    },
    Recording {
        gait: Gait::Sprint,
        file: "sprint1_subject4.bvh",
        frames: (3120, 3162),
        joints: [
            "Neck", "Head", "LeftArm", "LeftForeArm", "LeftHand", "LeftUpLeg",
            "LeftLeg", "LeftFoot", "LeftToe", "RightArm", "RightForeArm", "RightHand", "RightUpLeg",
            "RightLeg", "RightFoot", "RightToe",
        ],
        spine: &["Spine", "Spine1", "Spine2"],
        contact_by_stillness: false,
        credit: "Ubisoft La Forge Animation Dataset (LAFAN1), sprint1_subject4, CC BY-NC-ND 4.0",
        page: "https://github.com/ubisoft/ubisoft-laforge-animation-dataset",
        may_copy: false,
        shipped: None,
    },
];

impl Recording {
    /// The recording of this gait. (There is none of the walk.)
    pub fn find(gait: Gait) -> Option<&'static Recording> {
        RECORDINGS.iter().find(|r| r.gait == gait)
    }

    pub fn of(gait: Gait) -> &'static Recording {
        Self::find(gait).expect("a recording of this gait")
    }

    pub fn path(&self, repo: &Path) -> PathBuf {
        repo.join(FOLDER).join(self.file)
    }

    /// The recording's cycle: from the local file if there is one, else the shipped one.
    pub fn load(&self, repo: &Path) -> Result<Option<Cycle>, String> {
        match std::fs::read_to_string(self.path(repo)) {
            Ok(text) => self.read(&text).map(Some),
            Err(_) => self.shipped.map(Cycle::parse).transpose(),
        }
    }

    /// Averages the strides in the chosen frames of a BVH file.
    pub fn read(&self, bvh: &str) -> Result<Cycle, String> {
        let (figures, dt) = read_bvh(bvh, self.frames, &[&self.joints, self.spine].concat())?;
        let figures: Vec<Figure> = figures
            .iter()
            .map(|p| {
                let from_neck = std::array::from_fn(|j| if j < 3 { [0.0; 3] } else { p[j - 3] });
                with_back(from_neck, &p[N - 3..])
            })
            .collect();
        let n = figures.len();
        let horizontal = |a: [f32; 3], b: [f32; 3]| [b[0] - a[0], b[2] - a[2]];
        let len2 = |v: [f32; 2]| (v[0] * v[0] + v[1] * v[1]).sqrt();
        let travel = horizontal(figures[0][0], figures[n - 1][0]);
        let travel_len = len2(travel);
        if travel_len < 0.5 {
            return Err("the runner doesn't move in the expected frames: is it the right file?".into());
        }
        let fwd = [travel[0] / travel_len, travel[1] / travel_len];

        const ANKLE: [usize; 2] = [10, 17];
        const TOE: [usize; 2] = [11, 18];
        let low = |mut v: Vec<f32>| {
            v.sort_by(f32::total_cmp);
            v[(0.03 * (v.len() - 1) as f32).round() as usize]
        };
        let ground = low(figures.iter().map(|f| f[TOE[0]][1].min(f[TOE[1]][1])).collect());
        let down: Vec<[bool; 2]> = {
            let ankle_low = ANKLE.map(|a| low(figures.iter().map(|f| f[a][1]).collect()));
            (0..n)
                .map(|i| {
                    std::array::from_fn(|s| {
                        let toe = figures[i][TOE[s]][1] - ground;
                        if self.contact_by_stillness {
                            let (a, b) = (i.saturating_sub(1), (i + 1).min(n - 1));
                            let moved = len2(horizontal(figures[a][TOE[s]], figures[b][TOE[s]]));
                            toe < 0.02 && moved / ((b - a) as f32 * dt) < 1.0
                        } else {
                            toe < 0.035 || figures[i][ANKLE[s]][1] - ankle_low[s] < 0.03
                        }
                    })
                })
                .collect()
        };
        let landings: [Vec<usize>; 2] =
            [0, 1].map(|s| (1..n).filter(|&i| down[i][s] && !down[i - 1][s]).collect());
        // Strides from one left landing to the next, with the right landing between them.
        let strides: Vec<(usize, usize, usize)> = landings[0]
            .windows(2)
            .filter_map(|w| Some((w[0], *landings[1].iter().find(|&&r| r > w[0] && r < w[1])?, w[1])))
            .collect();
        if strides.is_empty() {
            return Err("no complete stride in the expected frames: is it the right file?".into());
        }

        let local: Vec<Figure> = figures.iter().map(|f| localize(f, fwd, ground)).collect();
        let mut joints = vec![[[0.0; 3]; N]; SAMPLES];
        for &(a, r, b) in &strides {
            // Lined up at both landings, and closed: what differs between the stride's start and
            // end is spread over it.
            let at = |x: f32| {
                let i = (x.floor() as usize).min(n - 2);
                mix(&local[i], &local[i + 1], x - i as f32)
            };
            for (k, sum) in joints.iter_mut().enumerate() {
                let u = k as f32 / SAMPLES as f32;
                let (from, to, v) = if u < 0.5 { (a, r, 2.0 * u) } else { (r, b, 2.0 * u - 1.0) };
                let f = at(from as f32 + (to - from) as f32 * v);
                for j in 0..N {
                    for i in 0..3 {
                        let gap = local[b][j][i] - local[a][j][i];
                        sum[j][i] += (f[j][i] - gap * (u - 0.5)) / strides.len() as f32;
                    }
                }
            }
        }

        let mut ground_times = Vec::new();
        let mut air_times = Vec::new();
        for s in 0..2 {
            for &start in &landings[s] {
                let Some(lift) = (start..n).find(|&i| !down[i][s]) else { continue };
                let Some(next) = (lift..n).find(|&i| down[i][1 - s]) else { continue };
                ground_times.push((lift - start) as f32 * dt);
                air_times.push((next - lift) as f32 * dt);
            }
        }
        if ground_times.is_empty() {
            return Err("no complete step in the expected frames: is it the right file?".into());
        }
        let mean = |v: &[f32]| v.iter().sum::<f32>() / v.len() as f32;
        let (a, b) = (strides[0].0, strides[strides.len() - 1].2);
        let cycle_time = (b - a) as f32 * dt / strides.len() as f32;
        let ground_time = mean(&ground_times);
        let duty = ground_time / cycle_time;
        let contact = (0..SAMPLES)
            .map(|i| [0.0, 0.5].map(|o| (i as f32 / SAMPLES as f32 + o) % 1.0 < duty))
            .collect();
        Ok(Cycle {
            speed: len2(horizontal(figures[a][0], figures[b][0])) / ((b - a) as f32 * dt),
            cycle_time,
            ground_time,
            air_time: mean(&air_times),
            leg: figures.iter().map(leg_length).sum::<f32>() / n as f32,
            joints,
            contact,
        })
    }
}

type M3 = [[f32; 3]; 3];

fn mul(a: &M3, b: &M3) -> M3 {
    std::array::from_fn(|r| std::array::from_fn(|c| (0..3).map(|k| a[r][k] * b[k][c]).sum()))
}

fn turn(axis: u8, deg: f32) -> Option<M3> {
    let (s, c) = deg.to_radians().sin_cos();
    Some(match axis {
        b'X' => [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]],
        b'Y' => [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]],
        b'Z' => [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]],
        _ => return None,
    })
}

struct Bone<'a> {
    name: &'a str,
    parent: Option<usize>,
    offset: [f32; 3],
    channels: Vec<&'a str>,
}

/// Positions (m) of the wanted joints in each of the wanted frames, and the frame time (s).
fn read_bvh(text: &str, frames: (usize, usize), wanted: &[&str]) -> Result<(Vec<Vec<[f32; 3]>>, f32), String> {
    let (head, motion) = text.split_once("MOTION").ok_or("not a BVH file (no MOTION part)")?;
    let mut bones: Vec<Bone> = Vec::new();
    let mut open: Vec<Option<usize>> = Vec::new();
    let mut current: Option<usize> = None;
    for line in head.lines() {
        let t: Vec<&str> = line.split_whitespace().collect();
        match t.first().copied() {
            Some("ROOT" | "JOINT") => {
                let name = t.get(1).ok_or("a joint without a name")?;
                let parent = open.last().copied().flatten();
                bones.push(Bone { name, parent, offset: [0.0; 3], channels: Vec::new() });
                current = Some(bones.len() - 1);
            }
            Some("End") => current = None,
            Some("{") => open.push(current),
            Some("}") => {
                open.pop();
            }
            Some("OFFSET") => {
                if let (Some(b), 4) = (current, t.len()) {
                    for i in 0..3 {
                        bones[b].offset[i] = t[i + 1].parse().map_err(|_| "a bad OFFSET")?;
                    }
                }
            }
            Some("CHANNELS") => {
                let b = current.ok_or("CHANNELS outside a joint")?;
                bones[b].channels = t.iter().skip(2).copied().collect();
            }
            _ => {}
        }
    }
    let index: Vec<usize> = wanted
        .iter()
        .map(|w| bones.iter().position(|b| b.name == *w).ok_or(format!("no joint called {w} in the file")))
        .collect::<Result<_, _>>()?;
    let mut lines = motion.lines().map(str::trim).filter(|l| !l.is_empty());
    lines.next().filter(|l| l.starts_with("Frames:")).ok_or("no frame count")?;
    let dt: f32 = lines
        .next()
        .and_then(|l| l.strip_prefix("Frame Time:")?.trim().parse().ok())
        .filter(|dt| *dt > 0.0)
        .ok_or("no frame time")?;
    let width: usize = bones.iter().map(|b| b.channels.len()).sum();
    let mut out = Vec::new();
    for line in lines.skip(frames.0).take(frames.1 - frames.0) {
        let v: Vec<f32> = line.split_whitespace().filter_map(|x| x.parse().ok()).collect();
        if v.len() != width {
            return Err("a frame with the wrong number of values".into());
        }
        let mut next = v.into_iter();
        let mut world: Vec<(M3, [f32; 3])> = Vec::with_capacity(bones.len());
        for b in &bones {
            let mut rot: M3 = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            let mut pos = [0.0; 3];
            for (c, v) in b.channels.iter().zip(next.by_ref()) {
                let axis = c.as_bytes()[0];
                if c.ends_with("position") {
                    pos[(axis.wrapping_sub(b'X') as usize).min(2)] = v;
                } else {
                    rot = mul(&rot, &turn(axis, v).ok_or("an unknown channel")?);
                }
            }
            world.push(match b.parent {
                None => (rot, pos),
                Some(p) => {
                    let (pr, pp) = &world[p];
                    let at = std::array::from_fn(|r| pp[r] + (0..3).map(|k| pr[r][k] * b.offset[k]).sum::<f32>());
                    (mul(pr, &rot), at)
                }
            });
        }
        // Centimetres to metres.
        out.push(index.iter().map(|&i| world[i].1.map(|v| 0.01 * v)).collect());
    }
    if out.len() < frames.1 - frames.0 {
        return Err("the recording is shorter than expected: is it the right file?".into());
    }
    Ok((out, dt))
}
