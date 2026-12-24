//! Gait profiles the visible character plays while running (issue #1).
//!
//! A profile is one stride of side-view joint angles and timing for one gait, phase 0 = the left
//! foot landing, every channel describing the left side (the right side is the same half a
//! stride later). The jog is baked from the 100STYLE jog (`scripts/bake_gait_profile.py`); the
//! sprint is authored by hand (`scripts/author_gait_profile.py`). Between the two the game blends
//! by speed relative to leg length (`v / sqrt(g * leg)`), so a runner of any size moves alike at
//! the same relative speed.
//!
//! `foot_lock` takes the step rate, ground time, landing distance, swing leg angles and hip
//! height from here; `character.rs` takes the trunk, head, arm and foot angles.

use std::sync::OnceLock;

pub const G: f32 = 9.81;
/// Hip-to-ankle length of the character's legs as the foot planner solves them (m).
pub const RUN_LEG: f32 = 0.85;
/// Samples per stride in a profile file.
pub const SAMPLES: usize = 40;

/// Channels of a profile, in file column order.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(usize)]
pub enum Channel {
    /// Height of the point between the hip joints above the floor, less the ankle's height when
    /// the foot is flat, in leg lengths.
    HipHeight = 0,
    /// Thigh angle from straight down, + = knee forward (deg).
    Thigh,
    /// Knee bend (deg).
    Knee,
    /// Ankle-to-toe line below horizontal, + = toes down (deg).
    FootPitch,
    /// Lean from vertical (+ = forward, deg) of the lowest third of the back: from the point
    /// between the hip joints, along the spine joints, a third of the way to the neck.
    SpineLow,
    /// Lean of the middle third of the back (deg).
    SpineMid,
    /// Lean of the top third of the back, up to the neck (deg).
    SpineUp,
    /// Lean of neck to head (deg).
    Head,
    /// Shoulder-to-elbow angle from the downward line of the top third of the back, + = elbow
    /// forward (deg).
    UpperArm,
    /// Elbow bend (deg).
    Elbow,
    /// Turn of the shoulder line about the vertical, + = right shoulder forward (deg).
    ChestTurn,
    /// Turn of the hip line, + = right hip forward (deg).
    PelvisTurn,
    /// Upper arm's angle out to the side (seen from the front), + = elbow out (deg).
    ArmOut,
    /// Forearm's angle out to the side, + = hand out from the elbow (deg).
    ForearmOut,
}
pub const CHANNELS: usize = 14;
const NAMES: [&str; CHANNELS] = [
    "hip_height",
    "thigh",
    "knee",
    "foot_pitch",
    "spine_low",
    "spine_mid",
    "spine_up",
    "head",
    "upper_arm",
    "elbow",
    "chest_turn",
    "pelvis_turn",
    "arm_out",
    "forearm_out",
];

#[derive(Debug, Clone)]
pub struct GaitProfile {
    /// Running speed over sqrt(g * leg).
    pub speed_hat: f32,
    /// Stride time (two steps) over sqrt(leg / g).
    pub stride_time_hat: f32,
    /// Share of the stride each foot is on the floor.
    pub duty: f32,
    /// Ankle's distance out from the middle, in leg lengths.
    pub step_width: f32,
    /// Foot pitch (deg) of the recorded skeleton's foot standing flat on the floor; pitches are
    /// played relative to it, since each skeleton's ankle-to-toe line slopes differently.
    pub flat_pitch: f32,
    /// Lean (deg) of the recorded skeleton's trunk, upper trunk and head lines with the actor
    /// standing still (for reference; the game plays those lines as seen).
    pub rest: [f32; 3],
    pub samples: Vec<[f32; CHANNELS]>,
}

/// One phase of a (blended) profile for one side.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct GaitPose {
    pub ch: [f32; CHANNELS],
}

impl GaitPose {
    pub fn get(&self, c: Channel) -> f32 {
        self.ch[c as usize]
    }
}

impl GaitProfile {
    pub fn parse(text: &str) -> Result<Self, String> {
        let mut header = None;
        let mut cols: Option<Vec<usize>> = None;
        let mut samples = Vec::new();
        for line in text.lines().map(str::trim).filter(|l| !l.is_empty() && !l.starts_with('#')) {
            if header.is_none() {
                let v = |k: &str| {
                    line.split_whitespace()
                        .find_map(|kv| kv.strip_prefix(k)?.strip_prefix('=')?.parse::<f32>().ok())
                        .ok_or(format!("missing {k}"))
                };
                header = Some((
                    v("speed_hat")?,
                    v("stride_time_hat")?,
                    v("duty")?,
                    v("step_width")?,
                    v("flat_pitch")?,
                    [v("rest_trunk")?, v("rest_upper_trunk")?, v("rest_head")?],
                ));
                continue;
            }
            if cols.is_none() {
                let names: Vec<&str> = line.split(',').map(str::trim).collect();
                let mut idx = Vec::new();
                for n in NAMES {
                    idx.push(names.iter().position(|c| *c == n).ok_or(format!("missing column {n}"))?);
                }
                cols = Some(idx);
                continue;
            }
            let vals: Vec<f32> = line
                .split(',')
                .map(|x| x.trim().parse::<f32>().map_err(|e| e.to_string()))
                .collect::<Result<_, _>>()?;
            let idx = cols.as_ref().unwrap();
            let mut s = [0.0; CHANNELS];
            for (c, &i) in idx.iter().enumerate() {
                s[c] = *vals.get(i).ok_or("short row")?;
            }
            samples.push(s);
        }
        let (speed_hat, stride_time_hat, duty, step_width, flat_pitch, rest) = header.ok_or("empty profile")?;
        if samples.len() < 4 {
            return Err("too few samples".into());
        }
        Ok(Self { speed_hat, stride_time_hat, duty, step_width, flat_pitch, rest, samples })
    }

    /// Channels at stride phase `p` (looping, linear between samples).
    pub fn at(&self, p: f32) -> [f32; CHANNELS] {
        let n = self.samples.len();
        let x = p.rem_euclid(1.0) * n as f32;
        let i = (x.floor() as usize) % n;
        let u = x - x.floor();
        let (a, b) = (self.samples[i], self.samples[(i + 1) % n]);
        std::array::from_fn(|c| a[c] + (b[c] - a[c]) * u)
    }
}

pub fn jog() -> &'static GaitProfile {
    static P: OnceLock<GaitProfile> = OnceLock::new();
    P.get_or_init(|| GaitProfile::parse(include_str!("../assets/gait/jog.csv")).expect("jog profile"))
}

pub fn sprint() -> &'static GaitProfile {
    static P: OnceLock<GaitProfile> = OnceLock::new();
    P.get_or_init(|| GaitProfile::parse(include_str!("../assets/gait/sprint.csv")).expect("sprint profile"))
}

/// Share of the sprint profile at speed `v` (m/s) for a leg of `leg` m.
pub fn sprint_share(v: f32, leg: f32) -> f32 {
    let vh = v / (G * leg).sqrt();
    let (a, b) = (jog().speed_hat, sprint().speed_hat);
    ((vh - a) / (b - a)).clamp(0.0, 1.0)
}

/// How far the hip line and the back lean into a turn, as shares of the legs' lean (the lean
/// that balances the turn), at speed `v` for a leg of `leg` m: `(hips, back)`. On the 100STYLE
/// jog's curves, seen along the path, the hips lean 0.6 as far as the legs and the back 0.9;
/// the back's share here is set lower (0.75) because the drawn back also gains some lean from
/// the forward lean of the chest turned into the curve, and with it the back seen along the path
/// comes to about 0.9 again (checked on video). The sprint's are set by hand, nearer the legs
/// at the hips and more upright in the back.
pub fn turn_lean_shares(v: f32, leg: f32) -> (f32, f32) {
    let s = sprint_share(v, leg);
    (0.6 + (0.75 - 0.6) * s, 0.75 + (0.5 - 0.75) * s)
}

/// Stride time (s, two steps) at speed `v` for a leg of `leg` m. Below the jog and above the
/// sprint the stride length grows with speed at the profile's step rate.
pub fn stride_time(v: f32, leg: f32) -> f32 {
    let s = sprint_share(v, leg);
    let t_hat = jog().stride_time_hat + (sprint().stride_time_hat - jog().stride_time_hat) * s;
    t_hat * (leg / G).sqrt()
}

/// Share of the stride a foot is on the floor at speed `v`.
pub fn duty(v: f32, leg: f32) -> f32 {
    let s = sprint_share(v, leg);
    jog().duty + (sprint().duty - jog().duty) * s
}

/// Ankle's distance out from the middle (m).
pub fn step_width(v: f32, leg: f32) -> f32 {
    let s = sprint_share(v, leg);
    (jog().step_width + (sprint().step_width - jog().step_width) * s) * leg
}

/// Foot pitch above the foot's flat pitch (deg, + = heel up / toes down) at stride phase `p`.
pub fn foot_lift(v: f32, leg: f32, p: f32) -> f32 {
    let s = sprint_share(v, leg);
    let flat = jog().flat_pitch + (sprint().flat_pitch - jog().flat_pitch) * s;
    pose(v, leg, p).get(Channel::FootPitch) - flat
}

/// The blended pose of the left side at stride phase `p` (use `p + 0.5` for the right side).
pub fn pose(v: f32, leg: f32, p: f32) -> GaitPose {
    let s = sprint_share(v, leg);
    let (a, b) = (jog().at(p), sprint().at(p));
    GaitPose { ch: std::array::from_fn(|c| a[c] + (b[c] - a[c]) * s) }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn profiles_parse_and_loop() {
        for p in [jog(), sprint()] {
            assert_eq!(p.samples.len(), SAMPLES);
            assert!(p.duty > 0.2 && p.duty < 0.6);
            let a = p.at(0.0);
            let b = p.at(1.0);
            assert_eq!(a, b);
        }
        // A sprint takes more steps per second than a jog, relative to leg length.
        assert!(stride_time(6.0, 0.85) < stride_time(1.8, 0.85));
    }
}
