//! How strongly the subconscious holds each body part to its posture targets, over physics.
//!
//! Walking and jogging are familiar actions: people do them without thinking, and the
//! subconscious places every limb instead of letting it be swung, dropped or bounced by physics.
//! `PostureAuthority` says, per body part, how much of the motion comes from the subconscious
//! pose targets (`1.0`) rather than from the simulated bodies (`0.0`). It is high during plain
//! grounded locomotion and standing, and drops to zero at once for anything the body has not
//! rehearsed (tricks, vaults, rolls, airborne phases, hand plants).
//!
//! It acts in two places:
//! - the joint motors get stiffer as authority rises, so the simulated body follows the targets
//!   more closely (`motor_gain`);
//! - the rendered skeleton blends each bone from its simulated orientation toward its target
//!   orientation relative to its parent (`character.rs`), so what the player sees is the
//!   subconscious motion even where the simulated limb lags or wobbles.
//!
//! Other systems that hand the body back to physics (a stumble or a fall, for example) lower
//! `ParkourWorld::familiar_motion_cap` for as long as they need; authority then falls with it.

use serde::{Deserialize, Serialize};

/// Per-part subconscious authority over physics, each in `[0, 1]`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct PostureAuthority {
    /// Spine (torso relative to pelvis).
    pub torso: f32,
    /// Neck and head.
    pub head: f32,
    /// Shoulders and elbows `[left, right]`.
    pub arms: [f32; 2],
    /// Hips and knees `[left, right]`.
    pub legs: [f32; 2],
    /// Seconds the motion has stayed familiar without a break.
    pub familiar_time: f32,
}

/// Authority each part reaches during fully familiar motion. Arms and legs keep a little physics
/// so contact and momentum still show through.
pub const FAMILIAR_AUTHORITY: PostureAuthority = PostureAuthority {
    torso: 0.9,
    head: 0.9,
    arms: [0.85, 0.85],
    legs: [0.85, 0.85],
    familiar_time: 0.0,
};

/// Seconds for authority to build up once motion becomes familiar again.
pub const RISE_TIME: f32 = 0.25;
/// Seconds of familiar motion before the joint motors start to stiffen, and to fully stiffen.
pub const MOTOR_DELAY: f32 = 0.8;
pub const MOTOR_RAMP: f32 = 0.6;
/// Seconds for authority to let go when the motion stops being familiar.
pub const FALL_TIME: f32 = 0.06;

impl PostureAuthority {
    /// Moves every part toward `familiar * FAMILIAR_AUTHORITY` (arms also scaled by how much
    /// the player is consciously moving each arm, `arm_yield`, 1 = not at all), rising slowly
    /// and falling fast.
    pub fn step(&mut self, dt: f32, familiar: f32, arm_yield: [f32; 2]) {
        let f = familiar.clamp(0.0, 1.0);
        self.familiar_time = if f > 0.5 {
            self.familiar_time + dt
        } else {
            0.0
        };
        let go = |cur: &mut f32, target: f32| {
            let rate = if target > *cur {
                1.0 / RISE_TIME
            } else {
                1.0 / FALL_TIME
            };
            let step = rate * dt;
            *cur += (target - *cur).clamp(-step, step);
        };
        go(&mut self.torso, f * FAMILIAR_AUTHORITY.torso);
        go(&mut self.head, f * FAMILIAR_AUTHORITY.head);
        for k in 0..2 {
            go(
                &mut self.arms[k],
                f * FAMILIAR_AUTHORITY.arms[k] * arm_yield[k].clamp(0.0, 1.0),
            );
            go(&mut self.legs[k], f * FAMILIAR_AUTHORITY.legs[k]);
        }
    }

    /// How far the joint motors stiffen `[0, 1]`: only once the motion has been familiar for a
    /// while (settled standing, walking or jogging), so the start of a run-up into a trick
    /// keeps the body's original dynamics.
    pub fn motor_share(&self) -> f32 {
        let u = ((self.familiar_time - MOTOR_DELAY) / MOTOR_RAMP).clamp(0.0, 1.0);
        u * u * (3.0 - 2.0 * u)
    }

    /// Multiplier for a joint motor's stiffness at authority `a`; damping should use its square
    /// root so the motor stays close to critically damped.
    pub fn motor_gain(a: f32) -> f32 {
        1.0 + 1.2 * a.clamp(0.0, 1.0)
    }
}

/// Child-relative-to-parent rotation `[x, y, z, w]` that a joint motor converges to for the
/// Euler target `e` (the convention of `CoordinatedPoseTargets`: `from_euler_angles(x, y, z)`).
pub fn joint_rotation(e: [f32; 3]) -> [f32; 4] {
    let q = rapier3d::na::UnitQuaternion::from_euler_angles(e[0], e[1], e[2]);
    let q = if q.w < 0.0 {
        -q.into_inner()
    } else {
        q.into_inner()
    };
    [q.i, q.j, q.k, q.w]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn authority_rises_slowly_and_falls_fast() {
        let mut a = PostureAuthority::default();
        for _ in 0..6 {
            a.step(1.0 / 60.0, 1.0, [1.0, 1.0]);
        }
        assert!(a.torso > 0.3 && a.torso < 0.6, "torso {}", a.torso);
        for _ in 0..60 {
            a.step(1.0 / 60.0, 1.0, [1.0, 0.0]);
        }
        assert!((a.torso - 0.9).abs() < 1e-4);
        assert!(a.arms[1] < 1e-4 && (a.arms[0] - 0.85).abs() < 1e-4);
        for _ in 0..4 {
            a.step(1.0 / 60.0, 0.0, [1.0, 1.0]);
        }
        assert!(a.torso < 1e-4 && a.legs[0] < 1e-4);
    }

    #[test]
    fn joint_rotation_matches_motor_convention() {
        let e = [0.3, -0.2, 0.15];
        let q = joint_rotation(e);
        let n = rapier3d::na::UnitQuaternion::from_quaternion(rapier3d::na::Quaternion::new(
            q[3], q[0], q[1], q[2],
        ));
        let (x, y, z) = n.euler_angles();
        assert!((x - e[0]).abs() < 1e-5 && (y - e[1]).abs() < 1e-5 && (z - e[2]).abs() < 1e-5);
    }
}
