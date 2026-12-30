//! (Trial branch only.) Writes out one cart-front step by step, and counts falls with the keys shifted.
use game_tricking::{demo_scripts::*, physics::*, tricks::*};
use rapier3d::prelude::*;

fn play(rate: f32, experience: f32, shift: f32, bent: bool, say: bool) -> bool {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    let mut d = TrickDetector::new(experience);
    let (mut t, mut fell) = (0.0f32, false);
    while t < 4.6 {
        let dt = d.time_scale / rate;
        let at = (t + shift).max(0.0);
        let keys = if bent { cart_front_bent(at) } else { cart_front(at) };
        let now = w.step(dt, keys);
        d.update(1.0 / rate, dt, &now, &keys);
        t += dt;
        fell |= now.fall_phase.is_down();
        if say {
            let p = now.pelvis_pos;
            println!(
                "{t:.5} dt {dt:.5} pelvis {:.5} {:.5} {:.5} up {:.4} feet {} hands {} push {} head {:.1} tuck {} {:?} {:?} thrown {:.3} tap {} com {:?}",
                p[0], p[1], p[2], now.torso_up_dot, now.feet_grounded as u8, now.hands_grounded as u8, keys.push_off as u8, keys.head_turn, keys.arm_tuck as u8, now.fall_phase, w.cartwheel.full, w.cartwheel.thrown, w.cartwheel.tap, w.compute_com_state().1
            );
        }
    }
    fell
}

fn main() {
    println!("falls: {}", play(24.0, 0.0, 0.0, false, true));
}
