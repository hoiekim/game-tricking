//! A side flip straight out of a cartwheel: the roll is held while the push is pressed on the hands.
//!
//! The body stays sideways and wheels on over its feet, one after the other, as it does without a push. The foot
//! that comes down last pushes, with the other leg swinging up behind, and the speed and turn of the cartwheel go
//! into the flip. In the air it is the side flip of `side_flip.rs`. With too little momentum left there is no flip.

use rapier3d::prelude::*;

use crate::cart_full::{facing, CartFullStage};
use crate::physics::{BodyPart, ParkourWorld};
use crate::subconscious::CoordinatedPoseTargets;

type V = Vector<Real>;

/// How long the last foot pushes (s).
const PUSH_TIME: f32 = 0.13;
/// It pushes once the trunk has come round this far (deg), and gives up once it is past this.
const PUSHES_FROM: f32 = 296.0;
const TOO_FAR: f32 = 390.0;
/// How far the trunk has turned when the foot leaves the floor (deg).
const LEAVES_AT: f32 = 382.0;
/// It has further to go round than a side flip out of a run, which tips over its foot before the push: this many times the
/// turn from just past upright, and so much less for every degree further.
const TURNS_MORE: f32 = 1.45;
const LESS_TO_GO: f32 = 0.013;
/// Speed along the way that is left then (m/s).
const ALONG: f32 = 1.0;
/// A roll that is let go of up to here (deg), or a turn of the head, leaves time to close the legs for a jump off both
/// feet. After that the flip is on its way.
const MAY_CHANGE: f32 = 245.0;
/// The longest that the last foot stands without the body coming round over it (s).
const WAITS: f32 = 0.08;
/// The push of one leg can add this much to the turn that the cartwheel has left (kg m2/s; a side flip off one leg gets
/// 67 out of a run), and the trunk turns this far meanwhile (deg).
const LEG_ADDS: f32 = 60.0;
const PUSH_GAINS: f32 = 25.0;

impl ParkourWorld {
    /// The roll that the cartwheel goes with is held, and the head does not ask for anything else.
    /// (A cartwheel begun without a roll goes on with either.)
    pub(crate) fn rolls_on(&self) -> bool {
        let c = &self.cartwheel;
        !c.early_block
            && c.roll_key != 0.0
            && (c.any_roll || c.roll_key * c.roll_sign < 0.0)
            && c.keys.0 == 0.0
            && c.tap == 0.0
            && !(c.arches && c.keys.1)
    }

    /// Whether the cartwheel changes between closing the legs for a jump off both feet and wheeling on.
    pub(crate) fn choose_the_way_down(&mut self, turned: f32) {
        // (Which way a push so late goes is settled as it comes.)
        let c = self.cartwheel.full;
        if !(30.0..MAY_CHANGE).contains(&turned) {
            return;
        }
        if c == CartFullStage::OnHands && self.rolls_on() {
            self.cartwheel.full = CartFullStage::Rolls;
        } else if c == CartFullStage::Rolls && !self.rolls_on() {
            self.cartwheel.full = CartFullStage::OnHands;
        }
    }

    /// Down onto one foot and then the other. The last one takes the flip off.
    pub(crate) fn wheel_on(&mut self, dt: f32, turned: f32) {
        let last = if self.cartwheel.roll_sign > 0.0 { 0 } else { 1 };
        self.cartwheel.rebound_timer = 0.78;
        if turned < PUSHES_FROM && turned > 90.0 || self.foot_support().clearance[last] > 0.05 {
            return;
        }
        self.cartwheel.stood += dt;
        self.cartwheel.carry = self.momentum_left();
        let turned = if turned < 90.0 { turned + 360.0 } else { turned };
        let wheel = V::y().cross(&V::from(self.cartwheel.travel_dir));
        let has = self.compute_angular_momentum_com().dot(&wheel);
        let enough = has + LEG_ADDS >= self.spin_to_come_round(turned + PUSH_GAINS);
        if enough && turned < TOO_FAR {
            self.cartwheel.punch_timer = PUSH_TIME;
            self.cartwheel.full = CartFullStage::OffOneFoot(0.0);
        } else if self.cartwheel.stood > WAITS || turned >= TOO_FAR {
            // Too slow for a flip. What is left goes into a jump off both feet.
            self.cartwheel.clear_entry();
            self.cartwheel.stood = 0.0;
            self.cartwheel.full = CartFullStage::Down;
        }
    }

    /// What the body has to turn with (kg m2/s) to come round once and land on its feet, if it leaves the floor with
    /// the trunk turned this far (deg).
    fn spin_to_come_round(&self, turned: f32) -> f32 {
        let up = self.jump_with(self.cartwheel.carry).min(self.side_style.rise);
        self.side_flip_turn_size(up) * (TURNS_MORE - LESS_TO_GO * (turned - 363.0)).clamp(1.20, 1.55)
    }

    /// The leg straightens under the body, which goes on turning over it.
    pub(crate) fn push_off_one_foot(&mut self, dt: f32, t: f32, turned: f32, way: V, wheel: V) {
        let turned = if turned < 90.0 { turned + 360.0 } else { turned };
        let side = self.cartwheel.roll_sign;
        self.facing_yaw = self.cartwheel.chest_yaw;
        let left = (PUSH_TIME - t).max(dt);
        let share = (dt / left).clamp(0.0, 1.0);
        let up = self.jump_with(self.cartwheel.carry).min(self.side_style.rise);
        let want_v = way * ALONG + V::y() * up;
        let rate = ((LEAVES_AT - turned).to_radians() / left).clamp(0.0, 12.0);
        let want = facing(turned, -90.0 * side, way, wheel);
        let trunk = [BodyPart::Pelvis, BodyPart::Torso, BodyPart::Head];
        let legs = [BodyPart::LeftShin, BodyPart::RightShin, BodyPart::LeftThigh, BodyPart::RightThigh];
        let standing = if side > 0.0 { [0, 2] } else { [1, 3] }.map(|i: usize| legs[i]);
        let mass = |parts: &[BodyPart]| parts.iter().map(|&p| self.rigid_body_set[self.part_handle(p)].mass()).sum::<f32>();
        let all = mass(&BodyPart::ALL);
        let gain = (want_v - self.compute_com_state().1) * (share * all / (all - mass(&standing)));
        let off = (want * self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation.inverse()).scaled_axis();
        let square = (off - wheel * off.dot(&wheel)).cap_magnitude(0.8) / 0.06;
        for part in BodyPart::ALL {
            if standing.contains(&part) {
                continue;
            }
            let h = self.part_handle(part);
            let rb = &mut self.rigid_body_set[h];
            let v = *rb.linvel() + gain;
            rb.set_linvel(v, true);
            if trunk.contains(&part) {
                let w = *rb.angvel();
                rb.set_angvel(w + (wheel * rate + square - w) * (dt / 0.030).min(1.0), true);
            }
        }
        let spin = wheel * self.spin_to_come_round(turned);
        let now = self.compute_angular_momentum_com();
        self.add_angular_momentum((spin - now) * share);
        self.grip_soles();
        let t = t + dt;
        self.cartwheel.punch_timer = (PUSH_TIME - t).max(0.0);
        self.cartwheel.full = CartFullStage::OffOneFoot(t);
        if t >= PUSH_TIME {
            self.end_cart_full();
            self.cartwheel.clear_entry();
            self.cartwheel.inverted = false;
            self.cartwheel.recent_hand_plant_timer = 0.0;
            self.cartwheel.hand_push_cooldown = 0.55;
            self.trick_flight = true;
            self.push.launch_side_flip(-side);
            self.cartwheel.side_flight = true;
            self.foot_push_cooldown = 0.35;
        }
    }

    /// The limbs on the last foot.
    pub(crate) fn shape_off_one_foot(&self, t: f32, pose: &mut CoordinatedPoseTargets) {
        self.side_style.off_one_foot(pose, -self.cartwheel.roll_sign, (t / PUSH_TIME * 1.6).min(1.0));
    }
}
