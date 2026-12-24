//! What the character did in one scenario, frame by frame: the pose the player sees.

use bevy::math::{Quat, Vec3};
use game_tricking::character::RigBone;
use game_tricking::falling::FallPhase;
use game_tricking::get_up::BonePose;

use super::player_view::Eye;

pub const FPS: f32 = 60.0;
pub const N: usize = RigBone::COUNT;
const MAGIC: &[u8; 4] = b"MGT1";
/// The same, followed by the player's camera.
const MAGIC_WITH_EYES: &[u8; 4] = b"MGE1";
/// Pelvis positions are kept to a tenth of a millimetre.
const POS: f32 = 10_000.0;
/// The camera starts up to 16 m away.
const POS_EYE: f32 = 2_000.0;
const ROT: f32 = 32_767.0;

/// Joints by their place in `BonePose::joints`.
pub const NECK: usize = 3;
pub const HEAD: usize = 4;
pub const SHOULDER: [usize; 2] = [6, 10];
pub const ELBOW: [usize; 2] = [7, 11];
pub const WRIST: [usize; 2] = [8, 12];
pub const HIP: [usize; 2] = [13, 17];
pub const KNEE: [usize; 2] = [14, 18];
pub const ANKLE: [usize; 2] = [15, 19];
pub const TOE: [usize; 2] = [16, 20];

/// Phase of a fall as stored in a track.
pub const NOT_FALLING: u8 = 0;
pub const BRACING: u8 = 1;
pub const LIMP: u8 = 2;
pub const GETTING_UP: u8 = 3;
/// Catching its balance after a shaky landing, in versions of the game that do that.
pub const RECOVERING: u8 = 4;

pub fn phase_code(p: FallPhase) -> u8 {
    // By name, so that the guard also builds against versions of the game with other phases.
    match format!("{p:?}").as_str() {
        "None" => NOT_FALLING,
        "Bracing" => BRACING,
        "Limp" => LIMP,
        "GettingUp" => GETTING_UP,
        _ => RECOVERING,
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Frame {
    pub pose: BonePose,
    /// Whether the runner's left and right foot is planted.
    pub planted: [bool; 2],
    pub phase: u8,
}

#[derive(Debug, Clone, Default)]
pub struct Track {
    pub frames: Vec<Frame>,
    /// The player's camera on every frame, in scenes about the camera; otherwise empty.
    pub eyes: Vec<Eye>,
}

pub fn blend(a: &BonePose, b: &BonePose, u: f32) -> BonePose {
    BonePose {
        pelvis: a.pelvis.lerp(b.pelvis, u),
        rot: std::array::from_fn(|i| a.rot[i].slerp(b.rot[i], u)),
    }
}

impl Track {
    pub fn seconds(&self) -> f32 {
        self.frames.len().saturating_sub(1) as f32 / FPS
    }

    /// The frame nearest to time `t` (s).
    pub fn frame(&self, t: f32) -> &Frame {
        let i = (t * FPS).round().max(0.0) as usize;
        &self.frames[i.min(self.frames.len() - 1)]
    }

    /// The pose at time `t` (s), between frames if need be.
    pub fn pose(&self, t: f32) -> BonePose {
        let x = (t * FPS).clamp(0.0, (self.frames.len() - 1) as f32);
        let i = (x as usize).min(self.frames.len().saturating_sub(2));
        let j = (i + 1).min(self.frames.len() - 1);
        blend(&self.frames[i].pose, &self.frames[j].pose, x - i as f32)
    }

    /// The player's camera at time `t` (s), if the scene is about it.
    pub fn eye(&self, t: f32) -> Option<Eye> {
        let x = (t * FPS).clamp(0.0, self.eyes.len().checked_sub(1)? as f32);
        let (a, b) = (self.eyes[x as usize], self.eyes[(x as usize + 1).min(self.eyes.len() - 1)]);
        Some(Eye { at: a.at.lerp(b.at, x.fract()), turned: a.turned.slerp(b.turned, x.fract()) })
    }

    /// Times (s) at which a foot lands while running, with the foot (0 left, 1 right).
    pub fn landings(&self) -> Vec<(f32, usize)> {
        let mut out = Vec::new();
        for i in 1..self.frames.len() {
            for s in 0..2 {
                if self.frames[i].planted[s] && !self.frames[i - 1].planted[s] {
                    out.push((i as f32 / FPS, s));
                }
            }
        }
        out
    }

    /// One value after the other per channel, as differences from frame to frame: small numbers
    /// that git packs well.
    pub fn to_bytes(&self) -> Vec<u8> {
        let n = self.frames.len();
        let eyes = self.eyes.len() == n && n > 0;
        let mut out = if eyes { MAGIC_WITH_EYES } else { MAGIC }.to_vec();
        out.extend((n as u32).to_le_bytes());
        out.extend(self.frames.iter().map(|f| f.planted[0] as u8 | (f.planted[1] as u8) << 1 | f.phase << 4));
        let first = self.frames.first().map_or(Vec3::ZERO, |f| f.pose.pelvis);
        first.to_array().iter().for_each(|v| out.extend(v.to_le_bytes()));
        let mut channel = |value: &dyn Fn(usize) -> i32| {
            let mut last = 0i32;
            for i in 0..n {
                let v = value(i);
                out.extend((v.wrapping_sub(last) as i16).to_le_bytes());
                last = v;
            }
        };
        for axis in 0..3 {
            channel(&|i| ((self.frames[i].pose.pelvis[axis] - first[axis]) * POS).round() as i32);
        }
        for b in 0..N {
            // One of the two quaternions of each rotation, without flips from frame to frame.
            let mut signs = vec![1.0f32; n];
            for i in 1..n {
                let (p, q) = (self.frames[i - 1].pose.rot[b], self.frames[i].pose.rot[b]);
                signs[i] = signs[i - 1] * if p.dot(q) < 0.0 { -1.0 } else { 1.0 };
            }
            for c in 0..4 {
                channel(&|i| (self.frames[i].pose.rot[b].to_array()[c] * signs[i] * ROT).round() as i32);
            }
        }
        if eyes {
            for axis in 0..3 {
                channel(&|i| ((self.eyes[i].at[axis] - first[axis]) * POS_EYE).round() as i32);
            }
            for c in 0..4 {
                // (A sign that flips only costs a larger step, which wraps round.)
                channel(&|i| (self.eyes[i].turned.to_array()[c] * ROT).round() as i32);
            }
        }
        out
    }

    pub fn from_bytes(bytes: &[u8]) -> Result<Self, String> {
        let short = || "the track file is cut short".to_string();
        let magic = bytes.get(..4).ok_or_else(short)?;
        if magic != MAGIC && magic != MAGIC_WITH_EYES {
            return Err("not a motion guard track".into());
        }
        let n = u32::from_le_bytes(bytes.get(4..8).ok_or_else(short)?.try_into().unwrap()) as usize;
        let flags = bytes.get(8..8 + n).ok_or_else(short)?;
        let mut at = 8 + n;
        let mut first = Vec3::ZERO;
        for axis in 0..3 {
            first[axis] = f32::from_le_bytes(bytes.get(at..at + 4).ok_or_else(short)?.try_into().unwrap());
            at += 4;
        }
        let mut channel = || -> Result<Vec<i32>, String> {
            let raw = bytes.get(at..at + 2 * n).ok_or_else(short)?;
            at += 2 * n;
            let mut last = 0i32;
            Ok(raw
                .chunks_exact(2)
                .map(|b| {
                    last = last.wrapping_add(i16::from_le_bytes([b[0], b[1]]) as i32);
                    last
                })
                .collect())
        };
        let pos = [channel()?, channel()?, channel()?];
        let mut rot = Vec::with_capacity(4 * N);
        for _ in 0..4 * N {
            // (A step that doesn't fit 16 bits wrapped round, and the sum wraps back.)
            rot.push(channel()?.into_iter().map(|v| v as i16 as f32 / ROT).collect::<Vec<_>>());
        }
        let mut eyes = Vec::new();
        if magic == MAGIC_WITH_EYES {
            let at = [channel()?, channel()?, channel()?];
            let mut turned = Vec::with_capacity(4);
            for _ in 0..4 {
                turned.push(channel()?.into_iter().map(|v| v as i16 as f32 / ROT).collect::<Vec<_>>());
            }
            eyes = (0..n)
                .map(|i| Eye {
                    at: first + Vec3::new(at[0][i] as f32, at[1][i] as f32, at[2][i] as f32) / POS_EYE,
                    turned: Quat::from_xyzw(turned[0][i], turned[1][i], turned[2][i], turned[3][i]).normalize(),
                })
                .collect();
        }
        let frames = (0..n)
            .map(|i| Frame {
                pose: BonePose {
                    pelvis: first + Vec3::new(pos[0][i] as f32, pos[1][i] as f32, pos[2][i] as f32) / POS,
                    rot: std::array::from_fn(|b| {
                        Quat::from_xyzw(rot[4 * b][i], rot[4 * b + 1][i], rot[4 * b + 2][i], rot[4 * b + 3][i])
                            .normalize()
                    }),
                },
                planted: [flags[i] & 1 != 0, flags[i] & 2 != 0],
                phase: flags[i] >> 4,
            })
            .collect();
        Ok(Self { frames, eyes })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_track_survives_being_stored() {
        let frames = (0..90)
            .map(|i| {
                let a = i as f32 * 0.31;
                Frame {
                    pose: BonePose {
                        pelvis: Vec3::new(5.0 - 0.1 * i as f32, 0.9 + 0.1 * a.sin(), 40.0 + 0.1 * i as f32),
                        rot: std::array::from_fn(|b| Quat::from_rotation_x(a * (b as f32 - 7.0)) * Quat::from_rotation_y(a)),
                    },
                    planted: [i % 3 == 0, i % 5 == 0],
                    phase: (i / 20) as u8,
                }
            })
            .collect();
        let eyes = (0..90)
            .map(|i| Eye { at: Vec3::new(5.0 - 0.1 * i as f32, 1.5, 43.4 + 0.1 * i as f32), turned: Quat::from_rotation_z(i as f32 * 0.2) })
            .collect();
        let track = Track { frames, eyes };
        let back = Track::from_bytes(&track.to_bytes()).unwrap();
        for (a, b) in track.frames.iter().zip(&back.frames) {
            assert_eq!((a.planted, a.phase), (b.planted, b.phase));
            for (p, q) in a.pose.joints().iter().zip(b.pose.joints()) {
                assert!((*p - q).length() < 5e-4, "{p} became {q}");
            }
        }
        for (a, b) in track.eyes.iter().zip(&back.eyes) {
            assert!((a.at - b.at).length() < 5e-4 && a.turned.angle_between(b.turned) < 2e-3);
        }
        assert_eq!(back.eyes.len(), 90);
        assert!(Track::from_bytes(&track.to_bytes()[..400]).is_err());
    }
}
