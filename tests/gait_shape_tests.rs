//! The visible character's back rounds forward while running, as runners' backs do: going up
//! the back from the hips to the neck, each part leans at least as far forward as the part
//! below it (it never arches backward).

use game_tricking::character::spine_thirds;
use game_tricking::physics::{LimbInput, ParkourWorld};

/// Lean of the lowest, middle and top thirds of the back on every frame of a steady run.
fn back_leans(input: f32) -> Vec<[f32; 3]> {
    let mut w = ParkourWorld::new_runway_at(rapier3d::prelude::Vector::new(0.0, 0.94, 0.0));
    let run = LimbInput { move_dir: [0.0, input], ..Default::default() };
    let mut out = Vec::new();
    for i in 0..(6 * 60) {
        w.step(1.0 / 60.0, run);
        if i < 4 * 60 {
            continue;
        }
        let f = bevy::math::Vec3::new(-w.facing_yaw.sin(), 0.0, -w.facing_yaw.cos());
        let j = w.rendered_bones().joints();
        out.push(spine_thirds(&j, |d| d.dot(f).atan2(d.y).to_degrees()));
    }
    out
}

#[test]
fn back_rounds_forward_while_jogging_and_sprinting() {
    for (name, input) in [("jog", 0.32), ("sprint", 1.0)] {
        let leans = back_leans(input);
        let n = leans.len() as f32;
        let mean: [f32; 3] = std::array::from_fn(|k| leans.iter().map(|l| l[k]).sum::<f32>() / n);
        assert!(
            mean[1] >= mean[0] - 1.0 && mean[2] >= mean[1] - 1.0,
            "{name}: back arches backward on average (lean of lower, middle, upper thirds {mean:?})"
        );
        // No moment where the top of the back leans clearly further back than its bottom.
        let worst = leans.iter().map(|l| l[2] - l[0]).fold(f32::INFINITY, f32::min);
        assert!(worst > -3.0, "{name}: back arches backward by {:.1} degrees at one moment", -worst);
    }
}
