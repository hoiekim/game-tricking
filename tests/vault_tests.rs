//! The speed vault has to come from the run-up, one leg, one hand and momentum. Here every push on the
//! body is accounted for, and it is tried from many slightly different run-ups.

use game_tricking::falling::FallPhase;
use game_tricking::physics::{BodyPart, LimbInput, ParkourWorld};
use game_tricking::vault::VaultPhase;
use rapier3d::prelude::*;

type V = Vector<Real>;
const DT: f32 = 1.0 / 60.0;
const HALF: f32 = 0.5 * DT;

/// The crate's far edge and top, and the lane that it stands in.
const CRATE_ENDS: f32 = -2.9;
const CRATE_TOP: f32 = 1.10;
const LANE: f32 = -5.5;

fn runner(x: f32, z: f32, nudge: f32) -> ParkourWorld {
    let mut w = ParkourWorld::new_at(vector![x, 0.94, z]);
    let h = w.part_handle(BodyPart::Torso);
    let v = *w.rigid_body_set[h].linvel() + vector![0.6, 0.2, 1.0] * 0.001 * nudge;
    w.rigid_body_set[h].set_linvel(v, true);
    w
}

/// Runs ahead and asks for a vault once the hips are closer than `from` to the near face at `face`.
fn keys(w: &ParkourWorld, stick: f32, face: f32, from: f32, hold: bool) -> LimbInput {
    let t = w.compute_telemetry();
    let ask = t.obstacle_vault_ready && w.vault_cooldown <= 0.0 && t.pelvis_pos[2] - face < from;
    // (Some hold the keys on until they are over.)
    let ask = ask || hold && w.vault.is_active();
    LimbInput { move_dir: [0.0, stick], arm_raise: if ask { -1.0 } else { 0.0 }, push_off: ask, ..Default::default() }
}

/// Something of the body other than `hand` touches something.
fn touches(w: &ParkourWorld, hand: Option<BodyPart>) -> bool {
    BodyPart::ALL.into_iter().filter(|p| Some(*p) != hand).map(|p| w.rig.colliders[p as usize]).any(|ch| w.narrow_phase.contact_pairs_with(ch).any(|p| p.has_any_active_contact))
}

#[test]
fn in_a_vault_only_the_hand_and_gravity_act_on_the_body() {
    for (x, z, face) in [(LANE, 1.4, -1.1), (LANE, 3.4, -1.1), (5.4, 6.0, 2.74)] {
        let mut w = runner(x, z, 0.0);
        let (mass, g) = (w.rig_mass(), w.gravity);
        let weight = -g.y * mass;
        let (mut free, mut brushes, mut on_hand, mut hand_most, mut carried) = (0, 0, 0, 0.0f32, 0.0);
        let mut input = LimbInput::default();
        let mut brushed = false;
        for i in 0..400 {
            if i % 2 == 0 {
                input = keys(&w, 1.0, face, 9.0, false);
            }
            let flies = w.vault.is_airborne();
            let (_, v0) = w.compute_com_state();
            let l0 = w.compute_angular_momentum_com();
            w.step(HALF, input);
            if !flies || !w.vault.is_airborne() {
                continue;
            }
            let (com, v1) = w.compute_com_state();
            let turns = (w.compute_angular_momentum_com() - l0) / HALF;
            let hand = V::from(w.vault.hand_force);
            if hand.norm() > 1.0 {
                on_hand += 1;
                hand_most = hand_most.max(hand.y);
                carried += hand.y * HALF;
                // One arm, pushing, with a palm that holds only so much sideways.
                assert!(hand.y > 0.0 && hand.y <= 0.81 * weight, "a hand pushes with {hand:?} N");
                assert!(hand.xz().norm() <= 0.56 * hand.y, "a palm can't hold {hand:?} N");
                let forearm = [BodyPart::LeftForearm, BodyPart::RightForearm][w.vault.hand_used()];
                let palm = w.distal_point(forearm, vector![0.0, -0.22, 0.0]);
                let off = (palm - V::from(w.vault.plant)).norm();
                assert!(off < 0.12, "the hand pushes {:.0} cm off its spot", 100.0 * off);
                // It turns the body only by passing beside the center of mass.
                let by_hand = (palm - com).cross(&hand);
                assert!(touches(&w, Some(forearm)) || (turns - by_hand).norm() < 20.0 + 0.15 * by_hand.norm(), "{turns:?} N m, {by_hand:?} of them by the hand");
            } else if touches(&w, None) || brushed {
                // (A touch also counts for the step after it.)
                brushes += touches(&w, None) as usize;
            } else {
                free += 1;
                // (Air drag is allowed for, and a hand that has just come down or is about to leave.)
                let from_nothing = (v1 - v0) * (mass / HALF) - g * mass;
                let most = if w.vault.phase == VaultPhase::OnHand { 0.2 } else { 0.06 };
                assert!(from_nothing.norm() < most * weight, "{:?}: {from_nothing:?} N from nothing", w.vault.phase);
                assert!(turns.norm() < 5.0, "{:?}: {turns:?} N m from nothing", w.vault.phase);
            }
            brushed = touches(&w, None);
        }
        println!("z {z}: {free} steps free in the air, {brushes} brushing something, {on_hand} on the hand, at most {hand_most:.0} N, {carried:.0} N s");
        assert!(free > 40 && on_hand > 6 && brushes < 8, "{free} steps free, {brushes} brushing, {on_hand} on the hand");
    }
}

#[derive(Debug, Default)]
struct Run {
    clean: bool,
    vaulted: bool,
    fell: bool,
    hand: usize,
    slowest: f32,
    /// How far the hips rose again after the top of the leap.
    second_rise: f32,
    /// Longest time standing on the crate without having fallen first.
    stood_up_there: f32,
    end: [f32; 3],
}

fn run(mut w: ParkourWorld, stick: f32, face: f32, ends: f32, from: f32, hold: bool) -> Run {
    let mut r = Run { slowest: f32::MAX, ..Default::default() };
    let (mut top, mut low) = (0.0f32, None::<f32>);
    let mut up = 1.0;
    for i in 0..220 {
        let input = keys(&w, stick, face, from, hold);
        let t = w.step(DT, input);
        r.vaulted |= t.just_vaulted;
        r.fell |= t.fall_phase != FallPhase::None;
        if w.vault.phase == VaultPhase::OnHand {
            r.hand = w.vault.hand_used();
        }
        if i > 26 {
            r.slowest = r.slowest.min(t.speed_horiz);
        }
        let y = t.pelvis_pos[1];
        if y > 1.2 && !r.fell {
            if low.is_none() && y > top - 0.005 {
                top = top.max(y);
            } else {
                let l = low.map_or(y, |l| l.min(y));
                low = Some(l);
                r.second_rise = r.second_rise.max(y - l);
            }
        }
        if t.ground_y > 0.5 && t.feet_grounded && t.torso_up_dot > 0.9 && !r.fell {
            r.stood_up_there += DT;
        }
        (r.end, up) = (t.pelvis_pos, t.torso_up_dot);
        if r.end[2] < ends - 2.8 {
            break;
        }
    }
    r.clean = r.vaulted && !r.fell && up > 0.8 && r.end[2] < ends - 0.2 && r.slowest > 1.5;
    r
}

#[test]
fn a_vault_comes_off_from_nearly_every_run_up() {
    for (name, x, face, ends, lo, hi) in [("crate", LANE, -1.1, CRATE_ENDS, 1.4, 5.6), ("rail", 5.4, 2.74, 2.46, 5.0, 7.0)] {
        let (mut clean, mut n, mut hands) = (0, 0, [0; 2]);
        let mut z = lo;
        while z <= hi {
            let r = run(runner(x, z, (n % 7) as f32 - 3.0), 1.0, face, ends, 9.0, n % 2 == 1);
            assert!(r.second_rise < 0.05, "{name} from {z:.2}: the hips rise by {:.2} m once more", r.second_rise);
            assert!(r.stood_up_there < 0.1, "{name} from {z:.2}: stood up on top, {r:?}");
            if r.clean {
                clean += 1;
                hands[r.hand] += 1;
            }
            n += 1;
            z += 0.1;
        }
        println!("{name}: {clean} of {n} clean, left hand {}, right hand {}", hands[0], hands[1]);
        assert!(clean as f32 >= 0.8 * n as f32, "{name}: only {clean} of {n} run-ups get over");
        // The hand is the one across from the foot that pushes off, so it is not always the same.
        assert!(hands[0] > 0 && hands[1] > 0, "{name}: {hands:?}");
    }
}

#[test]
fn too_slow_or_too_late_does_not_get_over_the_crate() {
    // (stick, how close the vault is asked for)
    for (stick, from) in [(0.35, 9.0), (0.6, 9.0), (1.0, 0.6)] {
        for nudge in [-3.0, 0.0, 3.0] {
            let r = run(runner(LANE, 1.4, nudge), stick, -1.1, CRATE_ENDS, from, false);
            assert!(!r.clean, "stick {stick}, asked at {from} m: {r:?}");
            assert!(r.stood_up_there < 0.1, "stick {stick}, asked at {from} m: nothing stands it up there, {r:?}");
            assert!(r.end[1] < CRATE_TOP + 0.75, "{r:?}");
        }
    }
}
