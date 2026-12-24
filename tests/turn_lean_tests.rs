//! Running round a curve, the visible runner leans into it from the feet up, as runners do:
//! the planted leg and the hips lean in, not only the upper body.

use bevy::math::Vec3;
use game_tricking::physics::{LimbInput, ParkourWorld};

/// Mean lean into the turn (deg) of the hip line and of the planted leg (when its foot is under
/// the hip), on a steady curve turning `omega` rad/s.
fn lean_in_curve(input: f32, omega: f32) -> (f32, f32) {
    let mut w = ParkourWorld::new_runway_at(rapier3d::prelude::Vector::new(0.0, 0.94, 0.0));
    let mut th = 0.0f32;
    let (mut hips, mut nh, mut leg, mut nl) = (0.0, 0.0, 0.0, 0.0);
    for i in 0..(8 * 60) {
        let t = i as f32 / 60.0;
        if t > 3.0 {
            th += omega / 60.0;
        }
        w.step(1.0 / 60.0, LimbInput { move_dir: [-th.sin() * input, th.cos() * input], ..Default::default() });
        if t < 5.5 {
            continue;
        }
        let j = w.rendered_bones().joints();
        let f = Vec3::new(-w.facing_yaw.sin(), 0.0, -w.facing_yaw.cos());
        let inward = -Vec3::new(-f.z, 0.0, f.x) * omega.signum();
        let into = |d: Vec3| d.dot(inward).atan2(d.y).to_degrees();
        let (inner, outer) = if omega > 0.0 { (j[13], j[17]) } else { (j[17], j[13]) };
        let hl = inner - outer;
        hips += (-hl.y).atan2(hl.dot(inward)).to_degrees();
        nh += 1.0;
        for (k, (h, a)) in [(13usize, 15usize), (17, 19)].into_iter().enumerate() {
            let planted = w.foot_lock.solves[k].map_or(false, |s| s.planted);
            if planted && (j[h] - j[a]).dot(f).abs() < 0.06 {
                leg += into(j[h] - j[a]);
                nl += 1.0;
            }
        }
    }
    (hips / nh, leg / nl)
}

#[test]
fn legs_and_hips_lean_into_curves() {
    // (input, turn rate, lean that balances the turn at that speed, roughly)
    for (input, omega, balance) in [(0.32, 0.8, 8.0), (0.32, -0.8, 8.0), (1.0, 0.6, 20.0), (1.0, -0.6, 20.0)] {
        let (hips, leg) = lean_in_curve(input, omega);
        assert!(
            (leg - balance).abs() < 4.0,
            "input {input}, turn {omega}: planted leg leans {leg:.1} degrees into the turn, not about {balance}"
        );
        assert!(
            hips > 0.4 * balance && hips < leg + 1.0,
            "input {input}, turn {omega}: hips lean {hips:.1} degrees into the turn (legs {leg:.1})"
        );
    }
}
