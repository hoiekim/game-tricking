//! A push-off is a push against the ground: it needs a foot on something, legs that have coiled,
//! and it only turns the body while a limb is still being thrown. After that, nothing in the air
//! can change the total rotation.

use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld};
use game_tricking::push_off::PushPhase;
use rapier3d::prelude::*;

const DT: f32 = 1.0 / 60.0;

fn on_floor() -> ParkourWorld {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 0.94, 0.0]);
    for _ in 0..20 {
        w.step(DT, LimbInput::default());
    }
    w
}

fn push() -> LimbInput {
    LimbInput { push_off: true, ..Default::default() }
}

fn bend(pitch: f32, roll: f32) -> LimbInput {
    LimbInput { torso_pitch: pitch, torso_roll: roll, ..Default::default() }
}

fn and_push(mut i: LimbInput) -> LimbInput {
    i.push_off = true;
    i
}

struct Jump {
    /// Seconds from the press to toe-off, if the feet left the ground.
    takeoff: Option<f32>,
    /// Lowest and highest center of mass relative to the press (m).
    dip: f32,
    rise: f32,
    /// Center-of-mass velocity and angular momentum at toe-off.
    vel: Vector<Real>,
    l: Vector<Real>,
    /// Largest change of angular momentum while airborne.
    drift: f32,
    lowest_up: f32,
    /// Torso up at touchdown.
    landing_up: f32,
}

/// Holds `during` with the push for 0.1 s, then `after` until touchdown.
fn jump(w: &mut ParkourWorld, during: LimbInput, after: impl Fn(f32) -> LimbInput) -> Jump {
    let y0 = w.compute_com_state().0.y;
    let mut j = Jump {
        takeoff: None,
        dip: 0.0,
        rise: 0.0,
        vel: Vector::zeros(),
        l: Vector::zeros(),
        drift: 0.0,
        lowest_up: 1.0,
        landing_up: 0.0,
    };
    for f in 0..120 {
        let t = f as f32 * DT;
        let tel = w.step(DT, if t < 0.1 { and_push(during) } else { after(t) });
        let (com, vel) = w.compute_com_state();
        let l = w.compute_angular_momentum_com();
        match j.takeoff {
            None => {
                j.dip = j.dip.min(com.y - y0);
                if w.push.launched {
                    j.takeoff = Some(t);
                    j.vel = vel;
                    j.l = l;
                }
            }
            Some(_) if w.push.launched => {
                j.rise = j.rise.max(com.y - y0);
                j.drift = j.drift.max((l - j.l).norm());
                j.lowest_up = j.lowest_up.min(tel.torso_up_dot);
                j.landing_up = tel.torso_up_dot;
            }
            Some(_) => break,
        }
    }
    j
}

#[test]
fn a_standing_jump_coils_before_it_leaves_the_ground() {
    let j = jump(&mut on_floor(), LimbInput::default(), |_| LimbInput::default());
    let t = j.takeoff.expect("a standing push must jump");
    println!("[stand] takeoff={t:.2}s dip={:.2}m rise={:.2}m L={:.1}", j.dip, j.rise, j.l.norm());
    assert!(t > 0.25, "the jump must be prepared (left the ground after {t:.2} s)");
    assert!(j.dip < -0.10, "the body must sink into the coil (dip {:.2} m)", j.dip);
    assert!(j.rise > 0.6 && j.rise < 1.1, "rise {:.2} m", j.rise);
    assert!(j.vel.xz().norm() < 0.6, "an upright push goes up (drifts {:.2} m/s)", j.vel.xz().norm());
    assert!(j.l.norm() < 2.0 && j.lowest_up > 0.85, "a plain jump must not rotate");
}

#[test]
fn a_push_in_midair_shakes_the_body_and_moves_it_nowhere() {
    // Two identical drops. One pushes on the way down.
    let mut still = ParkourWorld::new_runway_at(vector![0.0, 3.2, 0.0]);
    let mut pushed = ParkourWorld::new_runway_at(vector![0.0, 3.2, 0.0]);
    let (mut off_path, mut shake, mut l) = (0.0_f32, 0.0_f32, 0.0_f32);
    for f in 0..34 {
        let a = still.step(DT, LimbInput::default());
        let b = pushed.step(DT, if (6..14).contains(&f) { push() } else { LimbInput::default() });
        if a.feet_grounded || b.feet_grounded {
            break;
        }
        off_path = off_path.max((still.compute_com_state().0 - pushed.compute_com_state().0).norm());
        l = l.max(pushed.compute_angular_momentum_com().norm());
        let (ja, jb) = (still.measure_joint_angles(), pushed.measure_joint_angles());
        shake = shake.max((ja.l_knee_x - jb.l_knee_x).abs().to_degrees());
    }
    println!("[midair] off_path={off_path:.3}m shake={shake:.0}deg L={l:.2}");
    assert!(shake > 12.0, "the legs must visibly try to jump (knee moved {shake:.0} deg)");
    assert!(off_path < 0.03, "nothing to push on, so the path must not change ({off_path:.3} m)");
    assert!(l < 1.0, "and nothing may start a spin (L {l:.2})");
}

#[test]
fn holding_push_through_a_landing_does_not_jump() {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 2.4, 0.0]);
    let mut landed = false;
    for f in 0..100 {
        let tel = w.step(DT, if f >= 6 { push() } else { LimbInput::default() });
        landed |= tel.feet_grounded;
        assert!(!(landed && w.push.launched), "jumped off the floor from a push made in the air");
    }
    assert!(landed);
}

#[test]
fn a_jump_right_after_a_drop_is_prepared_too() {
    let mut w = ParkourWorld::new_runway_at(vector![0.0, 2.4, 0.0]);
    while !w.step(DT, LimbInput::default()).feet_grounded {}
    while w.foot_support().count() == 0 {
        w.step(DT, LimbInput::default());
    }
    let j = jump(&mut w, LimbInput::default(), |_| LimbInput::default());
    let t = j.takeoff.expect("both feet are down, so this push must jump");
    println!("[after drop] takeoff={t:.2}s rise={:.2}m", j.rise);
    assert!(t >= 0.18, "left the ground {t:.2} s after the press, without preparing");
}

#[test]
fn one_foot_gives_a_smaller_jump_than_two() {
    let two = jump(&mut on_floor(), LimbInput::default(), |_| LimbInput::default());
    let kick = LimbInput { kick_right: true, ..Default::default() };
    let mut w = on_floor();
    for _ in 0..30 {
        w.step(DT, kick);
    }
    assert_eq!(w.foot_support().count(), 1, "the kicking foot must be off the ground");
    let one = jump(&mut w, kick, move |_| kick);
    let t = one.takeoff.expect("one planted foot can still push");
    println!("[one foot] takeoff={t:.2}s rise={:.2}m, two feet {:.2}m", one.rise, two.rise);
    assert!(t > 0.25, "one foot needs preparation as well ({t:.2} s)");
    assert!(one.rise < two.rise * 0.65, "one foot {:.2} m, two feet {:.2} m", one.rise, two.rise);
    assert!(one.l.norm() < 3.0, "a leg already held up gives no swing (L {:.1})", one.l.norm());
}

#[test]
fn a_finished_bend_gives_a_small_hop_and_no_rotation() {
    let full = jump(&mut on_floor(), LimbInput::default(), |_| LimbInput::default());
    for (name, hold) in [
        ("bend", bend(1.0, 0.0)),
        ("arch", bend(-1.0, 0.0)),
        ("roll left", bend(0.0, -1.0)),
        ("roll right", bend(0.0, 1.0)),
    ] {
        let mut w = on_floor();
        for _ in 0..48 {
            w.step(DT, hold);
        }
        let j = jump(&mut w, hold, move |_| hold);
        println!(
            "[{name} finished] takeoff={:?} rise={:.2}m L={:.1} drift={:.2} lowest_up={:+.2}",
            j.takeoff, j.rise, j.l.norm(), j.drift, j.lowest_up
        );
        assert!(j.takeoff.is_some(), "{name}: the legs can still push");
        assert!(j.rise > 0.05 && j.rise < full.rise * 0.55, "{name}: rose {:.2} m", j.rise);
        assert!(j.l.norm() < 3.0, "{name}: took off spinning (L {:.1})", j.l.norm());
        assert!(j.lowest_up > 0.0, "{name}: went over (up {:+.2})", j.lowest_up);
    }
}

#[test]
fn a_bend_thrown_with_the_push_turns_the_body_its_own_way() {
    // Facing -Z: a bend turns about -X, an arch about +X, a lean to the right about -Z.
    for (name, throw, axis) in [
        ("bend", bend(1.0, 0.0), vector![-1.0, 0.0, 0.0]),
        ("arch", bend(-1.0, 0.0), vector![1.0, 0.0, 0.0]),
        ("roll right", bend(0.0, 1.0), vector![0.0, 0.0, -1.0]),
        ("roll left", bend(0.0, -1.0), vector![0.0, 0.0, 1.0]),
    ] {
        let j = jump(&mut on_floor(), throw, move |_| throw);
        println!("[{name} thrown] L=({:+.0},{:+.0},{:+.0}) drift={:.2}", j.l.x, j.l.y, j.l.z, j.drift);
        assert!(j.l.dot(&axis) > 25.0, "{name}: L {:?}", j.l);
        assert!(j.l.dot(&axis) > 0.95 * j.l.norm(), "{name}: turned off axis, L {:?}", j.l);
    }
}

#[test]
fn angular_momentum_stays_constant_in_the_air() {
    // The hardest case: arch, tuck, turn the head, open again.
    let j = jump(&mut on_floor(), LimbInput { arm_raise: 1.0, ..bend(-1.0, 0.0) }, |t| LimbInput {
        torso_pitch: if t < 0.4 { -1.0 } else { 0.0 },
        arm_tuck: (0.45..0.85).contains(&t),
        head_turn: if t > 0.6 { -1.0 } else { 0.0 },
        ..Default::default()
    });
    println!("[air] L={:.1} drift={:.3}", j.l.norm(), j.drift);
    assert!(j.l.norm() > 25.0);
    assert!(j.drift < 0.01 * j.l.norm(), "drifted {:.2} of {:.1}", j.drift, j.l.norm());
}

#[test]
fn a_flip_needs_a_tuck_to_come_around() {
    let arch = LimbInput { arm_raise: 1.0, ..bend(-1.0, 0.0) };
    // People come out of a back flip with the trunk still well forward, over feet that are down already.
    // So what counts is who stands a second later, not who is upright in the air.
    let flip = |after: fn(f32) -> LimbInput| {
        let mut w = on_floor();
        let j = jump(&mut w, arch, after);
        let mut upright = false;
        for _ in 0..60 {
            let tel = w.step(DT, LimbInput::default());
            upright = tel.torso_up_dot > 0.9 && tel.head_pos[1] - tel.ground_y > 1.3 && !tel.fall_phase.is_down();
        }
        (j, upright)
    };
    let (open, open_stands) = flip(|_| LimbInput::default());
    let (tucked, tucked_stands) = flip(|t| LimbInput { arm_tuck: t < 0.96, ..Default::default() });
    println!("[flip] landing up: open {:+.2}, tucked {:+.2}", open.landing_up, tucked.landing_up);
    assert!(tucked.lowest_up < -0.8 && tucked_stands, "a tucked backflip must come around");
    assert!(open.landing_up < tucked.landing_up - 0.3 && !open_stands, "a stretched one must come up short");
}

#[test]
fn the_lean_sets_the_direction() {
    for (name, lean, dir) in [
        ("forward", bend(0.6, 0.0), vector![0.0, 0.0, -1.0]),
        ("back", bend(-0.8, 0.0), vector![0.0, 0.0, 1.0]),
        ("right", bend(0.0, 0.8), vector![1.0, 0.0, 0.0]),
        ("left", bend(0.0, -0.8), vector![-1.0, 0.0, 0.0]),
    ] {
        let mut w = on_floor();
        for _ in 0..48 {
            w.step(DT, lean);
        }
        let j = jump(&mut w, lean, move |_| lean);
        println!("[lean {name}] v=({:+.2},{:+.2},{:+.2})", j.vel.x, j.vel.y, j.vel.z);
        assert!(j.vel.dot(&dir) > 0.25, "leaning {name} must send the jump {name}: {:?}", j.vel);
    }
}

#[test]
fn crouching_first_saves_the_coil() {
    let mut w = on_floor();
    let tuck = LimbInput { arm_tuck: true, ..Default::default() };
    for _ in 0..40 {
        w.step(DT, tuck);
    }
    let from_crouch = jump(&mut w, tuck, |_| LimbInput::default());
    let standing = jump(&mut on_floor(), LimbInput::default(), |_| LimbInput::default());
    let (a, b) = (from_crouch.takeoff.unwrap(), standing.takeoff.unwrap());
    assert!(a < b - 0.05, "crouched {a:.2} s, standing {b:.2} s");
}

#[test]
fn a_runner_can_jump_from_any_part_of_the_stride() {
    let run = LimbInput { move_dir: [0.0, 1.0], ..Default::default() };
    for wait in 0..24 {
        let mut w = on_floor();
        for _ in 0..50 + wait {
            w.step(DT, run);
        }
        let j = jump(&mut w, run, move |_| run);
        let t = j.takeoff.unwrap_or_else(|| panic!("press {wait} was lost"));
        assert!(t >= 0.16, "press {wait}: no gathering step ({t:.2} s)");
        assert!(j.rise > 0.35, "press {wait}: rose only {:.2} m", j.rise);
        assert!(j.l.norm() < 6.0, "press {wait}: took off spinning (L {:.1})", j.l.norm());
        assert!(j.vel.z < -3.0, "press {wait}: lost its run-up ({:.1} m/s)", j.vel.z);
    }
}

#[test]
fn walking_off_a_ledge_mid_coil_cancels_the_jump() {
    let mut w = on_floor();
    w.step(DT, push());
    assert_eq!(w.push.phase, PushPhase::Gather);
    // Take the floor away by lifting the whole body.
    for part in BodyPart::ALL {
        let h = w.part_handle(part);
        let rb = &mut w.rigid_body_set[h];
        let up = rb.translation() + vector![0.0, 3.0, 0.0];
        rb.set_translation(up, true);
    }
    let y0 = w.compute_com_state().0.y;
    for _ in 0..30 {
        w.step(DT, LimbInput::default());
        assert!(!w.push.launched, "pushed off from nothing");
        assert!(w.compute_com_state().0.y < y0 + 0.02);
    }
}
