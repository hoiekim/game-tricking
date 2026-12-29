//! Cartwheel and Cart-Full physics controller: grounded lunge -> straight-arm handstand ->
//! hand-plant snap-down -> two-foot rebound punch into conserved-momentum Full Twist flight.
//!
//! Extracted from `src/physics.rs` so the cartwheel/Cart-Full state machine, palm anchors,
//! and launch mechanics live in a single cohesive module rather than loose fields on
//! `ParkourWorld`.

use rapier3d::prelude::*;

use crate::cart_full::CartFullStage;
use crate::physics::{wrap_pi, BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry, TakeoffDrive};

/// High-level phase of an active cartwheel / Cart-Full sequence.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum CartwheelPhase {
    #[default]
    Idle,
    /// Grounded lunge into straight-arm inverted cartwheel handstand.
    Entry,
    /// Post-hand-push snap-down whipping both legs cleanly onto the floor.
    SnapDown,
    /// Brief two-foot rebound window after passing through handstand.
    ReboundWindow,
    /// Short two-foot squat absorption immediately preceding the explosive Full Twist launch.
    Punch,
}

/// Complete state of the cartwheel / Cart-Full controller.
#[derive(Debug, Clone, Copy)]
pub struct CartwheelState {
    /// Active grounded-lunge -> handstand cartwheel entry state.
    pub active: bool,
    /// True once the current cartwheel passed through inverted handstand.
    pub inverted: bool,
    /// True when the active cartwheel was initiated primarily from forward bending (`I + O`).
    pub from_bend: bool,
    /// True when the active cartwheel began from a standing start (not a run).
    pub from_stand: bool,
    /// True once the second hand has been put down during a forward-bend cartwheel, unlocking sideways torso rotation.
    pub bend_turn_ready: bool,
    /// Locked horizontal travel direction of the current cartwheel (follows roll/bend or run direction).
    pub(crate) travel_dir: [f32; 3],
    /// Target chest-facing yaw (sideways or diagonal to travel) for the current cartwheel.
    pub(crate) chest_yaw: f32,
    /// Wheeling side (+1 = left hand first, -1 = right hand first).
    pub(crate) roll_sign: f32,
    /// World-space physics palm contact anchors `[left, right]` held until each hand lifts off.
    pub(crate) hand_anchor: [Option<[f32; 3]>; 2],
    /// Timer guiding legs smoothly down together onto both feet after the small hand push.
    pub snapdown_timer: f32,
    /// Window after a cartwheel snap-down during which both feet on the ground can launch a Full Twist.
    pub(crate) rebound_timer: f32,
    /// Queued two-foot Full Twist launch (when push_off was pressed on hands or during snap-down).
    pub(crate) rebound_queued: bool,
    /// Brief two-foot punch/block timer on the floor immediately before the explosive Full Twist takeoff.
    pub(crate) punch_timer: f32,
    /// Queued head-turn twist direction for the two-foot Cart-Full launch.
    pub(crate) queued_twist: f32,
    /// True while airborne from a two-foot Cart-Full punch launch (syncs landed yaw cleanly).
    pub full_flight: bool,
    /// Brief coyote grace timer (~0.22s) after hands touch ground so hand-plant snaps connect crisply.
    pub(crate) recent_hand_plant_timer: f32,
    /// Cooldown between consecutive hand-plant push-offs.
    pub(crate) hand_push_cooldown: f32,
    /// What comes after the push is pressed on the hands (`crate::cart_full`).
    pub full: CartFullStage,
    /// Run into sideways, and how fast (m/s).
    pub running: bool,
    pub speed: f32,
    /// How long the jump of a Cart-Full will last (s).
    pub flight: f32,
    /// How far it has opened for the landing, 0 to 1.
    pub open: f32,
    /// Keys held since the push on the hands: turn of the head, and tuck.
    pub keys: (f32, bool),
    /// The side of a turn of the head that was let go of again since the push, and how long the head has been
    /// turned by now (s).
    pub tap: f32,
    pub head_for: f32,
    /// How long the head and the tuck have been held together (s).
    pub both_for: f32,
    /// The back is bent forward.
    pub bends: bool,
    /// How much of a flip the jump off both feet throws, 0 (just up) to 1.
    pub thrown: f32,
    /// How far the body is wrapped up for a twist, 0 to 1.
    pub wrap: f32,
    /// How far the body is folded up, 0 (long) to 1 (a ball), and bent over the legs too.
    pub ball: f32,
    pub bent: f32,
    /// How far the legs are kicked out again, with time left before the floor.
    pub kicked: f32,
    /// It comes down facing the way it runs, out of a front flip.
    pub front: bool,
    /// What the jump off both feet is to turn the body with (kg m2/s).
    pub spin: [f32; 3],
    /// Which way the hips face in the twist, and how far they have twisted since the jump (rad).
    pub twist: [f32; 2],
    /// Since the feet came down out of the twist (s), until the body stands again.
    pub landing: Option<f32>,
    /// The pushing foot, while it stays on the floor: which one, and where its sole is.
    pub stance: Option<(usize, [f32; 3])>,
}

impl Default for CartwheelState {
    fn default() -> Self {
        Self {
            active: false,
            inverted: false,
            from_bend: false,
            from_stand: false,
            bend_turn_ready: false,
            travel_dir: [0.0, 0.0, -1.0],
            chest_yaw: 0.0,
            roll_sign: 1.0,
            hand_anchor: [None; 2],
            snapdown_timer: 0.0,
            rebound_timer: 0.0,
            rebound_queued: false,
            punch_timer: 0.0,
            queued_twist: 0.0,
            full_flight: false,
            recent_hand_plant_timer: 0.0,
            hand_push_cooldown: 0.0,
            full: CartFullStage::None,
            running: false,
            speed: 0.0,
            flight: 0.0,
            open: 0.0,
            keys: (0.0, false),
            tap: 0.0,
            head_for: 0.0,
            both_for: 0.0,
            bends: false,
            thrown: 0.0,
            wrap: 0.0,
            ball: 0.0,
            bent: 0.0,
            kicked: 0.0,
            front: false,
            spin: [0.0; 3],
            twist: [0.0; 2],
            landing: None,
            stance: None,
        }
    }
}

impl CartwheelState {
    /// Locked horizontal travel direction of the current cartwheel.
    pub fn travel_dir(&self) -> [f32; 3] {
        self.travel_dir
    }

    /// Target chest-facing yaw (sideways to travel) for the current cartwheel.
    pub fn chest_yaw(&self) -> f32 {
        self.chest_yaw
    }

    /// Current phase of the cartwheel / Cart-Full state machine.
    pub fn phase(&self) -> CartwheelPhase {
        if self.punch_timer > 0.0 {
            CartwheelPhase::Punch
        } else if self.snapdown_timer > 0.0 {
            CartwheelPhase::SnapDown
        } else if self.active {
            CartwheelPhase::Entry
        } else if self.rebound_timer > 0.0 {
            CartwheelPhase::ReboundWindow
        } else {
            CartwheelPhase::Idle
        }
    }

    /// True during snap-down, punch, or the rebound window (blocks plain foot push-off).
    pub fn in_rebound_window(&self) -> bool {
        self.snapdown_timer > 0.0 || self.punch_timer > 0.0 || self.rebound_timer > 0.0
    }

    /// True while actively taking off through snap-down, punch, queued rebound, or Cart-Full launch drive.
    pub fn in_takeoff_or_rebound(&self, takeoff_active: bool) -> bool {
        self.snapdown_timer > 0.0
            || self.punch_timer > 0.0
            || (self.rebound_timer > 0.0 && self.rebound_queued)
            || (takeoff_active && self.full_flight)
            || matches!(self.full, CartFullStage::Twist(t) if t < 0.20)
    }

    /// True while the cartwheel holds ground/hand contact support (entry, snap-down, or punch).
    pub fn is_supported(&self) -> bool {
        self.active || self.snapdown_timer > 0.0 || self.punch_timer > 0.0
    }

    /// True when an active cartwheel should keep wheeling through handstand even if bend/plant keys relax.
    pub fn is_continuing(&self, telem: &PhysicsTelemetry) -> bool {
        self.active && (telem.hands_grounded || telem.torso_up_dot < 0.45)
    }

    /// Encoded phase passed into `PoseContext::cartwheel_phase` for subconscious posture shaping.
    pub fn pose_phase(&self, wants_hand_plant: bool, takeoff_active: bool, torso_up_dot: f32) -> f32 {
        if self.in_takeoff_or_rebound(takeoff_active) {
            -1.0
        } else if self.active || wants_hand_plant {
            ((0.95 - torso_up_dot) / 1.35).clamp(0.05, 1.0)
        } else {
            0.0
        }
    }

    /// Advances per-substep cooldowns (called at the top of each physics substep).
    pub(crate) fn tick_cooldowns(&mut self, dt: f32) {
        self.hand_push_cooldown = (self.hand_push_cooldown - dt).max(0.0);
        self.recent_hand_plant_timer = (self.recent_hand_plant_timer - dt).max(0.0);
    }

    /// Advances snap-down and rebound timers and clears entry state once upright without hand-plant input.
    pub(crate) fn tick_timers(&mut self, dt: f32, wants_hand_plant: bool, telem: &PhysicsTelemetry) {
        self.snapdown_timer = (self.snapdown_timer - dt).max(0.0);
        self.rebound_timer = (self.rebound_timer - dt).max(0.0);
        if self.rebound_timer <= 0.0 && self.punch_timer <= 0.0 {
            self.rebound_queued = false;
        }
        if !wants_hand_plant && !telem.hands_grounded && telem.torso_up_dot > 0.55 {
            self.clear_entry();
        }
    }

    /// Forgets the push off the hands and the jump that was to follow it.
    pub(crate) fn drop_the_jump(&mut self) {
        self.full = CartFullStage::None;
        (self.snapdown_timer, self.rebound_timer, self.punch_timer) = (0.0, 0.0, 0.0);
        self.rebound_queued = false;
    }

    /// Clears entry-phase state and physics palm anchors.
    pub(crate) fn clear_entry(&mut self) {
        self.active = false;
        self.from_bend = false;
        self.from_stand = false;
        self.bend_turn_ready = false;
        self.hand_anchor = [None; 2];
    }
}

impl ParkourWorld {
    /// Steps the cartwheel entry, hand-plant push, snap-down, rebound window, and two-foot
    /// Full Twist punch controller.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn step_cartwheel(
        &mut self,
        dt: f32,
        input: LimbInput,
        telem: &PhysicsTelemetry,
        heading_fwd: Vector<Real>,
        heading_right: Vector<Real>,
        move_mag: f32,
        wants_bend_down: bool,
        continue_cartwheel: bool,
    ) {
        let push_triggered =
            input.push_off && (!self.prev_push_off || self.cartwheel.hand_push_cooldown <= 0.0);

        self.step_cartwheel_entry(
            dt,
            input,
            telem,
            heading_fwd,
            heading_right,
            move_mag,
            wants_bend_down,
            continue_cartwheel,
        );
        if self.cartwheel.full == CartFullStage::None {
            self.step_cartwheel_hand_push(input, telem, heading_fwd, push_triggered);
        }
        if self.cartwheel.full == CartFullStage::None {
            self.step_cartwheel_snapdown_and_rebound(dt, input, telem, push_triggered);
            self.step_cartwheel_punch(dt, input, telem);
        } else {
            self.step_cart_full(dt, telem);
        }
    }

    /// Phase 1: Grounded-Lunge -> Straight-Arm Cartwheel Entry (zero foot/hand slide).
    #[allow(clippy::too_many_arguments)]
    fn step_cartwheel_entry(
        &mut self,
        dt: f32,
        input: LimbInput,
        telem: &PhysicsTelemetry,
        heading_fwd: Vector<Real>,
        heading_right: Vector<Real>,
        move_mag: f32,
        wants_bend_down: bool,
        continue_cartwheel: bool,
    ) {
        if !((wants_bend_down || continue_cartwheel || self.cartwheel.full == CartFullStage::OnHands)
            && !self.vault.is_active()
            && self.takeoff_drive.remaining <= 0.0
            && self.cartwheel.snapdown_timer <= 0.0
            && self.cartwheel.punch_timer <= 0.0
            && (telem.feet_grounded || telem.hands_grounded || telem.height_above_ground < 1.15))
        {
            return;
        }

        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);
        let head_h = self.part_handle(BodyPart::Head);
        let pelvis_iso = *self.rigid_body_set[pelvis_h].position();
        let pelvis_linvel = *self.rigid_body_set[pelvis_h].linvel();
        let pelvis_angvel = *self.rigid_body_set[pelvis_h].angvel();
        let torso_iso = *self.rigid_body_set[torso_h].position();
        let torso_linvel = *self.rigid_body_set[torso_h].linvel();

        if !self.cartwheel.active {
            let roll_sign = if input.torso_roll.abs() > 0.1 {
                -input.torso_roll.signum()
            } else if input.head_turn.abs() > 0.15 {
                -input.head_turn.signum()
            } else if self.momentum.roll_dir.abs() > 0.15 {
                -self.momentum.roll_dir.signum()
            } else {
                1.0
            };
            let from_stand = !(move_mag > 0.30 || telem.speed_horiz > 1.4);
            // In a run there is no time to turn sideways over both hands: bent over or not, the
            // body turns into the cartwheel on the way down, or the second hand never gets there.
            let from_bend = from_stand
                && input.torso_pitch > 0.35
                && input.torso_pitch > input.torso_roll.abs() * 0.9;
            // True travel direction: along the run if running; otherwise toward the rolling or bending direction!
            let cart_dir = if !from_stand {
                if move_mag > 0.30 {
                    vector![input.move_dir[0], 0.0, -input.move_dir[1]].normalize()
                } else {
                    heading_fwd
                }
            } else if input.torso_roll.abs() > input.torso_pitch.abs() {
                heading_right * input.torso_roll.signum()
            } else {
                heading_fwd
            };
            // Full 90-deg sideways chest (`side_dir`) puts the shoulders strictly in-line
            // front-and-back along the center travel line (and is invariant under wheeling
            // around `wheel_axis`), so the lead hand plants close in front on the center line
            // and the trailing hand plants ~1 foot straight forward from it.
            let side_dir = cart_dir.cross(&Vector::y()) * roll_sign;
            let chest_dir = side_dir;
            self.cartwheel.roll_sign = roll_sign;
            self.cartwheel.from_bend = from_bend;
            self.cartwheel.from_stand = from_stand;
            self.cartwheel.bend_turn_ready = false;
            self.cartwheel.travel_dir = [cart_dir.x, 0.0, cart_dir.z];
            self.cartwheel.chest_yaw = (-chest_dir.x).atan2(-chest_dir.z);
            self.cartwheel.active = true;
            self.cartwheel.running = !from_stand && !from_bend;
            self.cartwheel.speed = telem.speed_horiz;
            self.cartwheel.stance = None;
            self.cartwheel.inverted = false;
            self.cartwheel.hand_anchor = [None; 2];
            self.visual.ground_hand_released = [false; 2];
        }

        let cart_dir = Vector::from(self.cartwheel.travel_dir);
        let wheel_axis = Vector::y().cross(&cart_dir);
        let avg_vy = pelvis_linvel.y * 0.55 + torso_linvel.y * 0.45;
        let pelvis_h_above = pelvis_iso.translation.vector.y - telem.ground_y;
        let head_h_above =
            self.rigid_body_set[head_h].position().translation.vector.y - telem.ground_y;
        let grounded_lunge =
            telem.feet_grounded && !telem.hands_grounded && telem.torso_up_dot > 0.35;

        let from_run = move_mag > 0.30 || telem.speed_horiz > 1.4;
        let hands_on_floor = telem.hands_grounded && !grounded_lunge;

        // Zero foot slide on standing lunge entry: anchor each grounded sole at its floor
        // contact point (just like rubber shoes on concrete) so the planted foot pivots cleanly
        // in place while the shin and torso lean toward the rolling/bending direction.
        if grounded_lunge && !from_run {
            let support = self.foot_support();
            for (i, part) in [BodyPart::LeftShin, BodyPart::RightShin]
                .into_iter()
                .enumerate()
            {
                if support.clearance[i] <= 0.11 {
                    let sole = self.sole(i);
                    let sh = self.part_handle(part);
                    let rb = &mut self.rigid_body_set[sh];
                    let sv = rb.velocity_at_point(&Point::from(sole));
                    let grip_f = vector![-sv.x * 900.0, 0.0, -sv.z * 900.0].cap_magnitude(1050.0);
                    rb.add_force_at_point(grip_f, Point::from(sole), true);
                }
            }
        }

        // Positional palm anchors during cartwheel handstand: latch each palm at its floor
        // contact point and hold it stationary until that specific hand actually lifts off!
        let running_cartwheel = move_mag > 0.30;
        let mut any_hand_anchored = false;
        let mut anchor_y_sum = 0.0_f32;
        let mut anchor_count = 0_usize;
        let mut hand_clears = [1.0_f32; 2];
        for (k, part) in [BodyPart::LeftForearm, BodyPart::RightForearm]
            .into_iter()
            .enumerate()
        {
            let palm = self.distal_point(part, vector![0.0, -0.17, 0.0]);
            let gy = self.sample_surface_y(palm.x, palm.y + 0.35, palm.z, 2.0);
            let clear = palm.y - gy;
            hand_clears[k] = clear;
            let sh_local = point![if k == 0 { -0.21 } else { 0.21 }, 0.16, 0.0];
            let sh_world = torso_iso.transform_point(&sh_local).coords;
            let fh = self.part_handle(part);
            let palm_vel = self.rigid_body_set[fh].velocity_at_point(&Point::from(palm));
            let taking_off = self.cartwheel.inverted
                && telem.torso_up_dot > -0.25
                && palm_vel.y > 0.45
                && clear > 0.07;

            if let Some(a) = self.cartwheel.hand_anchor[k] {
                let sh_dist = (sh_world - vector![a[0], a[1], a[2]]).norm();
                let max_sh_dist = if self.cartwheel.from_bend && self.cartwheel.from_stand {
                    0.78
                } else {
                    0.64
                };
                if clear > 0.16 || sh_dist > max_sh_dist || taking_off {
                    self.cartwheel.hand_anchor[k] = None;
                }
            } else if !grounded_lunge && clear <= 0.135 && !taking_off {
                self.cartwheel.hand_anchor[k] = Some([palm.x, gy, palm.z]);
            }

            if let Some(a) = self.cartwheel.hand_anchor[k] {
                any_hand_anchored = true;
                anchor_y_sum += a[1];
                anchor_count += 1;
                let hv = self.rigid_body_set[fh].velocity_at_point(&Point::from(palm));
                let err = vector![a[0] - palm.x, 0.0, a[2] - palm.z];
                // Stable explicit spring-damper on the light 1.8 kg forearm (c*dt/m < 0.8 -> zero chatter!)
                // Standing forward-bend cartwheels pivot 90 deg after both hands touch while the
                // lead forearm can still hover ~2-3 cm above floor contact friction; ramp palm
                // grip progressively past 3 cm so the anchored hand stays planted through the turn.
                let err_len = err.norm();
                let (grip_k, grip_d, grip_cap) =
                    if self.cartwheel.from_bend && self.cartwheel.from_stand {
                        let k = if err_len > 0.03 {
                            1350.0 + ((err_len - 0.03) / 0.05).clamp(0.0, 1.0) * 3200.0
                        } else {
                            1350.0
                        };
                        (k, 180.0, 1500.0)
                    } else {
                        (1350.0, 175.0, 1100.0)
                    };
                let farm_f = vector![
                    err.x * grip_k - hv.x * grip_d,
                    0.0,
                    err.z * grip_k - hv.z * grip_d
                ]
                .cap_magnitude(grip_cap);
                self.rigid_body_set[fh].add_force_at_point(farm_f, Point::from(palm), true);
                // Strong reaction force carried through the straight arm into the heavy torso+pelvis (32 kg)
                let core_f = vector![
                    err.x * 3200.0 - hv.x * 420.0,
                    0.0,
                    err.z * 3200.0 - hv.z * 420.0
                ]
                .cap_magnitude(1750.0);
                self.rigid_body_set[torso_h].add_force(core_f * 0.55, true);
                self.rigid_body_set[pelvis_h].add_force(core_f * 0.45, true);
            }
        }

        // Front cartwheel (bending): keep torso facing straight forward until the SECOND hand
        // is put down on the ground, then rotate smoothly sideways into the cartwheel plane!
        if self.cartwheel.from_bend && !self.cartwheel.bend_turn_ready {
            let lead_k = if self.cartwheel.roll_sign >= 0.0 { 0 } else { 1 };
            let second_k = 1 - lead_k;
            let lead_down = self.visual.ground_hands[lead_k].is_some_and(|h| h.planted)
                || self.cartwheel.hand_anchor[lead_k].is_some()
                || hand_clears[lead_k] <= 0.14;
            let second_down = lead_down
                && (self.visual.ground_hands[second_k].is_some_and(|h| h.planted)
                    || (self.cartwheel.hand_anchor[second_k].is_some() && telem.torso_up_dot < -0.65)
                    || (hand_clears[second_k] <= 0.13 && telem.torso_up_dot < -0.70));
            if second_down {
                self.cartwheel.bend_turn_ready = true;
            }
        }
        let bend_pre_turn = self.cartwheel.from_bend && !self.cartwheel.bend_turn_ready;

        let travel_yaw = (-cart_dir.x).atan2(-cart_dir.z);
        let own_way = self.cartwheel.running && self.cartwheel_turned() < crate::cart_full::OVER_THE_HANDS
            || self.cartwheel.full == CartFullStage::OnHands;
        let target_facing_yaw = if bend_pre_turn {
            travel_yaw
        } else {
            self.cartwheel.chest_yaw
        };
        let yaw_rate = if self.cartwheel.from_bend {
            if bend_pre_turn { 16.0 } else { 24.0 }
        } else if move_mag > 0.30 || telem.speed_horiz > 1.4 {
            20.0
        } else {
            16.0
        };
        let yaw_delta = wrap_pi(target_facing_yaw - self.facing_yaw);
        self.facing_yaw = wrap_pi(self.facing_yaw + yaw_delta.clamp(-yaw_rate * dt, yaw_rate * dt));
        if telem.torso_up_dot < -0.72 {
            self.cartwheel.inverted = true;
        }

        if own_way {
            self.carry_over_hands(dt);
            return;
        }

        // Realistic cartwheel CoM trajectory: keep 0.81m on standing lunge entry so feet don't
        // slide, and stack cleanly to 0.86-0.89m in handstand so both palms plant firmly with
        // slight bend while keeping the head/hair clearly off the concrete floor!
        let stacked_handstand = hands_on_floor || any_hand_anchored || telem.torso_up_dot <= -0.35;
        let target_cart_h = if grounded_lunge && !from_run {
            0.81
        } else if from_run {
            if self.cartwheel.from_bend {
                if stacked_handstand { 0.85 } else { 0.79 }
            } else if stacked_handstand {
                0.89
            } else {
                0.83
            }
        } else if stacked_handstand {
            0.87
        } else {
            0.84
        };
        let cart_support =
            (870.0 + (target_cart_h - pelvis_h_above) * 3200.0 - avg_vy * 480.0).clamp(0.0, 2350.0);

        let head_clear_thresh = if stacked_handstand { 0.51 } else { 0.47 };
        let head_clearance_push = if head_h_above < head_clear_thresh {
            ((head_clear_thresh - head_h_above) * 3800.0 - torso_linvel.y * 230.0)
                .clamp(0.0, 1950.0)
        } else {
            0.0
        };

        // Singularity-free chest alignment around the spine axis (`local_up`):
        // - During `bend_pre_turn` (before the second hand is put down), align the RIGHT-SHOULDER
        //   axis (`rot * +X`) to `cart_dir x Y`, which stays strictly orthogonal to `local_up`
        //   through the entire 0 -> 180 deg forward bend with ZERO 180-deg pole flip at up.y = 0!
        // - Once the second hand touches down (`!bend_pre_turn`), align chest front (`rot * -Z`)
        //   to `side_chest_fwd` so the torso and hips smoothly pivot 90 deg sideways over the hands!
        let local_up = pelvis_iso.rotation * Vector::y();
        let side_chest_fwd = vector![
            -self.cartwheel.chest_yaw.sin(),
            0.0,
            -self.cartwheel.chest_yaw.cos()
        ];
        let initial_right = cart_dir.cross(&Vector::y());
        let allow_spin_while_planted = self.cartwheel.from_bend;
        let align_spin = |rot: &Rotation<Real>,
                          up: Vector<Real>,
                          angvel: Vector<Real>,
                          yk: f32,
                          ycap: f32,
                          kd: f32|
         -> Vector<Real> {
            let (want_vec, local_axis) = if bend_pre_turn {
                (initial_right, Vector::x())
            } else {
                (side_chest_fwd, -Vector::z())
            };
            let want_raw = want_vec - up * want_vec.dot(&up);
            let spin_rate = angvel.dot(&up);
            if (allow_spin_while_planted || (!any_hand_anchored && !hands_on_floor))
                && want_raw.norm_squared() > 0.04
            {
                let want = want_raw.normalize();
                let now = rot * local_axis;
                let err = now.cross(&want).dot(&up).atan2(now.dot(&want));
                up * (err * yk - spin_rate * kd).clamp(-ycap, ycap)
            } else if any_hand_anchored || hands_on_floor {
                up * (-spin_rate * 95.0).clamp(-240.0, 240.0)
            } else {
                Vector::zeros()
            }
        };
        let torso_up = torso_iso.rotation * Vector::y();
        let torso_angvel = *self.rigid_body_set[torso_h].angvel();
        let (pelvis_yaw_t, torso_yaw_t) = if self.cartwheel.from_bend {
            if bend_pre_turn {
                let (yk, ycap, kd) = (380.0, 380.0, 30.0);
                (
                    align_spin(
                        &pelvis_iso.rotation,
                        local_up,
                        pelvis_angvel,
                        yk * 0.72,
                        ycap * 0.72,
                        kd,
                    ),
                    align_spin(
                        &torso_iso.rotation,
                        torso_up,
                        torso_angvel,
                        yk * 0.40,
                        ycap * 0.40,
                        kd,
                    ),
                )
            } else {
                let (yk, ycap, kd) = (640.0, 640.0, 26.0);
                let (ps, ts) = if any_hand_anchored {
                    (0.85, 0.25)
                } else {
                    (0.78, 0.48)
                };
                (
                    align_spin(
                        &pelvis_iso.rotation,
                        local_up,
                        pelvis_angvel,
                        yk * ps,
                        ycap * ps,
                        kd,
                    ),
                    align_spin(
                        &torso_iso.rotation,
                        torso_up,
                        torso_angvel,
                        yk * ts,
                        ycap * ts,
                        kd,
                    ),
                )
            }
        } else if from_run {
            let (yk, ycap) = (440.0, 460.0);
            (
                align_spin(
                    &pelvis_iso.rotation,
                    local_up,
                    pelvis_angvel,
                    yk * 0.70,
                    ycap * 0.70,
                    34.0,
                ),
                align_spin(
                    &torso_iso.rotation,
                    torso_up,
                    torso_angvel,
                    yk * 0.44,
                    ycap * 0.44,
                    34.0,
                ),
            )
        } else {
            let (yk, ycap) = (160.0, 180.0);
            let t = align_spin(&pelvis_iso.rotation, local_up, pelvis_angvel, yk, ycap, 24.0);
            (t * 0.65, t * 0.35)
        };

        // Once a running cartwheel (or released-key cartwheel) has passed handstand and returned
        // onto its feet, actively stand upright instead of tumbling into a second cartwheel.
        let should_finish = self.cartwheel.inverted && (running_cartwheel || !wants_bend_down);
        let finishing_cartwheel = should_finish
            && !telem.hands_grounded
            && !any_hand_anchored
            && telem.torso_up_dot > 0.16;
        let step_out = finishing_cartwheel
            || (should_finish
                && !hands_on_floor
                && !any_hand_anchored
                && telem.torso_up_dot > -0.10);

        // No-slip rolling kinematics: keep `v ≈ ω * L_eff` both on grounded foot lunge AND while
        // palms are anchored on the floor, so hands pivot cleanly in place without sliding!
        let cur_speed = pelvis_linvel.dot(&cart_dir);
        let floor_ref_y = if anchor_count > 0 {
            anchor_y_sum / anchor_count as f32
        } else {
            telem.ground_y
        };
        let hand_lever = (pelvis_iso.translation.vector.y - floor_ref_y - 0.04).clamp(0.68, 0.88);
        let desired_wheel_w = if finishing_cartwheel {
            0.0
        } else if grounded_lunge && !from_run {
            if self.cartwheel.from_bend {
                (cur_speed.max(0.0) / 0.84 + 2.0).clamp(3.0, 5.8)
            } else {
                (cur_speed.max(0.0) / 0.84 + 1.4).clamp(2.2, 5.2)
            }
        } else if any_hand_anchored || hands_on_floor {
            if should_finish && telem.torso_up_dot > -0.78 {
                (cur_speed.max(2.4) / hand_lever + 1.6).clamp(7.4, 9.8)
            } else if from_run {
                (cur_speed.max(3.0) / hand_lever + 0.5).clamp(6.2, 9.0)
            } else {
                (cur_speed.max(1.8) / hand_lever + 1.1).clamp(5.4, 8.0)
            }
        } else if grounded_lunge {
            (cur_speed.max(2.5) / 0.82 + 4.0).clamp(8.5, 11.4)
        } else if from_run {
            (cur_speed.max(3.0) / hand_lever + 4.0).clamp(9.8, 12.2)
        } else {
            (cur_speed.max(2.0) / hand_lever + 2.6).clamp(7.0, 9.8)
        };

        let desired_speed = if step_out {
            if running_cartwheel { 2.4 } else { 0.4 }
        } else if any_hand_anchored || hands_on_floor {
            // Match pelvis horizontal travel strictly to `ω * L_eff` so anchored palms see ~0 shear!
            let cur_w = pelvis_angvel.dot(&wheel_axis).max(2.5);
            let synced = cur_w * hand_lever;
            if from_run {
                synced.clamp(3.0, 6.0)
            } else {
                synced.clamp(2.0, 4.4)
            }
        } else if grounded_lunge {
            if from_run { 5.8 } else { 2.35 }
        } else if from_run {
            5.8
        } else {
            3.0
        };
        // While palms are anchored on the floor, let the palm reaction force + wheel torque
        // carry the hips cleanly over the stationary hands instead of pushing horizontally against them!
        let gain = if step_out && !running_cartwheel {
            260.0
        } else if grounded_lunge {
            if from_run { 240.0 } else { 115.0 }
        } else if any_hand_anchored {
            90.0
        } else if hands_on_floor {
            180.0
        } else if from_run {
            280.0
        } else {
            185.0
        };
        let cap = if step_out && !running_cartwheel {
            520.0
        } else if grounded_lunge {
            if from_run { 540.0 } else { 260.0 }
        } else if any_hand_anchored {
            240.0
        } else if hands_on_floor {
            420.0
        } else if from_run {
            600.0
        } else {
            420.0
        };
        let travel_force = cart_dir * ((desired_speed - cur_speed) * gain).clamp(-cap, cap);
        // Damp lateral drift perpendicular to cart_dir so the wheel tracks straight along cart_dir!
        let cart_side = cart_dir.cross(&Vector::y());
        let side_v = pelvis_linvel.dot(&cart_side);
        let side_damp = cart_side
            * (-side_v
                * if any_hand_anchored || hands_on_floor || self.cartwheel.from_bend {
                    200.0
                } else {
                    100.0
                })
            .clamp(-360.0, 360.0);
        let horiz_force = travel_force + side_damp;

        let cur_wheel_w = pelvis_angvel.dot(&wheel_axis);
        let w_cap = if !hands_on_floor && from_run {
            480.0
        } else {
            420.0
        };
        let wheel_torque = if finishing_cartwheel {
            (local_up.cross(&Vector::y()) * 340.0 - pelvis_angvel * 32.0).cap_magnitude(440.0)
        } else {
            wheel_axis * ((desired_wheel_w - cur_wheel_w) * 170.0).clamp(-w_cap, w_cap)
        };

        // Stack and tilt the shoulder->hips->legs line slightly forward toward the chest side
        // (+chest_fwd, right in side view) once in the sideways cartwheel plane!
        let inv_w = ((0.35 - local_up.y) / 1.15).clamp(0.0, 1.0);
        let target_plane_dot = if bend_pre_turn {
            0.0
        } else if self.cartwheel.from_bend {
            -0.21 * inv_w
        } else {
            -0.22 * inv_w
        };
        let plane_err = target_plane_dot - local_up.dot(&side_chest_fwd);
        let tilt_axis = local_up.cross(&side_chest_fwd);
        let plane_t = if !finishing_cartwheel
            && !bend_pre_turn
            && tilt_axis.norm_squared() > 0.16
            && telem.torso_up_dot < 0.55
        {
            let ax = tilt_axis.normalize();
            let tw = pelvis_angvel.dot(&ax);
            let gain_p = if any_hand_anchored || hands_on_floor || inv_w > 0.30 {
                if self.cartwheel.from_bend { 380.0 } else { 320.0 }
            } else {
                210.0
            };
            ax * (plane_err * gain_p - tw * 32.0).clamp(-400.0, 400.0)
        } else {
            Vector::zeros()
        };

        // Lead horizontal push through the moving end (torso on foot lunge, pelvis/hips on
        // handstand) so the anchored contact pivots cleanly instead of dragging!
        let (p_h_share, t_h_share) = if grounded_lunge && !from_run {
            (0.30, 0.70)
        } else if any_hand_anchored || hands_on_floor {
            (0.80, 0.20)
        } else {
            (0.60, 0.40)
        };
        let pelvis_rb = &mut self.rigid_body_set[pelvis_h];
        pelvis_rb.add_force(
            vector![
                horiz_force.x * p_h_share,
                cart_support,
                horiz_force.z * p_h_share
            ],
            true,
        );
        pelvis_rb.add_torque(wheel_torque * 0.65 + pelvis_yaw_t + plane_t * 0.65, true);

        let torso_rb = &mut self.rigid_body_set[torso_h];
        torso_rb.add_force(
            vector![
                horiz_force.x * t_h_share,
                head_clearance_push * 0.55,
                horiz_force.z * t_h_share
            ],
            true,
        );
        torso_rb.add_torque(wheel_torque * 0.35 + torso_yaw_t + plane_t * 0.35, true);
        if head_clearance_push > 0.0 {
            self.rigid_body_set[head_h]
                .add_force(vector![0.0, head_clearance_push * 0.45, 0.0], true);
        }

        // Once the cartwheel passes vertical handstand and comes back down toward the feet,
        // open a short rebound window so pressing push_off on two feet launches a Full Twist!
        if self.cartwheel.inverted && telem.torso_up_dot > 0.25 && !telem.hands_grounded {
            self.cartwheel.rebound_timer = self.cartwheel.rebound_timer.max(0.45);
            if finishing_cartwheel && telem.feet_grounded && telem.torso_up_dot > 0.60 {
                self.cartwheel.clear_entry();
            }
        }
    }

    /// Phase 2: Small Hand-Plant Push -> Snap-Down onto Both Feet (Cart-Full Phase 1).
    fn step_cartwheel_hand_push(
        &mut self,
        input: LimbInput,
        telem: &PhysicsTelemetry,
        heading_fwd: Vector<Real>,
        push_triggered: bool,
    ) {
        let hands_in_contact_window = telem.hands_grounded
            || self.cartwheel.recent_hand_plant_timer > 0.0
            || (self.cartwheel.active
                && telem.torso_up_dot < -0.35
                && telem.height_above_ground < 1.12);
        let has_hand_kick_intent = input.kick_left
            || input.kick_right
            || self.momentum.kick_energy > 0.25
            || (input.push_off && telem.torso_up_dot < 0.35);

        if !(hands_in_contact_window
            && !self.vault.is_active()
            && !self.fall.crossed
            && self.takeoff_drive.remaining <= 0.0
            && self.cartwheel.snapdown_timer <= 0.0
            && self.cartwheel.punch_timer <= 0.0
            && (input.kick_left || input.kick_right || input.push_off))
        {
            return;
        }

        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let pelvis_iso = *self.rigid_body_set[pelvis_h].position();
        let pelvis_linvel = *self.rigid_body_set[pelvis_h].linvel();

        let cart_dir = if self.cartwheel.active {
            Vector::from(self.cartwheel.travel_dir)
        } else {
            heading_fwd
        };
        let wheel_axis = Vector::y().cross(&cart_dir);
        let leg_kick_boost = if input.kick_left && input.kick_right {
            1.20
        } else if input.kick_left || input.kick_right || self.momentum.kick_energy > 0.35 {
            1.05
        } else {
            0.55
        };

        if !push_triggered {
            let cart_torque = wheel_axis * (135.0 * leg_kick_boost);
            let cart_fwd = cart_dir * 80.0;
            self.rigid_body_set[pelvis_h].add_torque(cart_torque, true);
            self.rigid_body_set[pelvis_h].add_force(
                vector![cart_fwd.x, 340.0 * leg_kick_boost, cart_fwd.z],
                true,
            );
        }

        if push_triggered && has_hand_kick_intent && self.cartwheel.hand_push_cooldown <= 0.0 && self.cartwheel.active && !self.cartwheel.from_bend {
            self.begin_cart_full();
            return;
        }
        if push_triggered && has_hand_kick_intent && self.cartwheel.hand_push_cooldown <= 0.0 {
            // Light shoulder-block pop off the hands: match `ω = v / L_eff` using the actual
            // vertical distance to the lowest palm so palms lift off upward with zero skid!
            let hand_lever =
                (pelvis_iso.translation.vector.y - telem.ground_y - 0.06).clamp(0.70, 0.88);
            let cur_fwd = pelvis_linvel.dot(&cart_dir).clamp(4.8, 6.4);
            let snap_v = cart_dir * cur_fwd + Vector::y() * 1.50;
            let snap_w = wheel_axis * (cur_fwd / hand_lever).clamp(6.4, 8.8);
            self.takeoff_drive = TakeoffDrive {
                remaining: 0.044,
                target_vel: [snap_v.x, snap_v.y, snap_v.z],
                target_angvel: [snap_w.x, snap_w.y, snap_w.z],
                drive_angvel: true,
            };
            self.cartwheel.active = false;
            self.cartwheel.from_stand = false;
            self.cartwheel.bend_turn_ready = false;
            self.cartwheel.snapdown_timer = 0.48;
            self.cartwheel.rebound_timer = 0.78;
            self.cartwheel.rebound_queued = true;
            self.cartwheel.queued_twist = if input.head_turn.abs() > 0.1 { input.head_turn } else { 0.0 };
            self.cartwheel.hand_push_cooldown = 0.60;
            self.cartwheel.recent_hand_plant_timer = 0.0;
        }
    }

    /// Phase 3: Cartwheel Snap-Down & Rebound Window waiting for both feet to plant.
    fn step_cartwheel_snapdown_and_rebound(
        &mut self,
        dt: f32,
        input: LimbInput,
        telem: &PhysicsTelemetry,
        push_triggered: bool,
    ) {
        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);
        let head_h = self.part_handle(BodyPart::Head);
        let pelvis_iso = *self.rigid_body_set[pelvis_h].position();
        let pelvis_linvel = *self.rigid_body_set[pelvis_h].linvel();
        let pelvis_angvel = *self.rigid_body_set[pelvis_h].angvel();
        let torso_iso = *self.rigid_body_set[torso_h].position();
        let torso_linvel = *self.rigid_body_set[torso_h].linvel();
        let torso_angvel = *self.rigid_body_set[torso_h].angvel();

        if self.cartwheel.snapdown_timer > 0.0 && self.takeoff_drive.remaining <= 0.0 {
            if input.head_turn.abs() > 0.1 {
                self.cartwheel.queued_twist = input.head_turn;
            }
            let cart_dir = Vector::from(self.cartwheel.travel_dir);
            let wheel_axis = Vector::y().cross(&cart_dir);
            // Turn hips a quarter-turn during snap-down so the athlete faces back toward the run-up
            // (classic Cart-Full round-off punch position) ready to launch backward into the Full Twist!
            let punch_yaw = cart_dir.x.atan2(cart_dir.z); // facing -cart_dir
            let yd = wrap_pi(punch_yaw - self.facing_yaw);
            self.facing_yaw = wrap_pi(self.facing_yaw + yd.clamp(-12.0 * dt, 12.0 * dt));

            // Snap both legs briskly down onto concrete once palms clear 9 cm (and hold stationary
            // positional palm anchors during the initial hand push-off window so palms lift cleanly
            // without sliding, while never stalling a late grazing hand).
            let local_up = pelvis_iso.rotation * Vector::y();
            let torso_up = torso_iso.rotation * Vector::y();
            let side_chest_fwd = vector![
                -self.cartwheel.chest_yaw.sin(),
                0.0,
                -self.cartwheel.chest_yaw.cos()
            ];
            let snap_yaw_t = |rot: &Rotation<Real>,
                              up: Vector<Real>,
                              angvel: Vector<Real>,
                              yk: f32,
                              ycap: f32|
             -> Vector<Real> {
                let want_raw = side_chest_fwd - up * side_chest_fwd.dot(&up);
                if want_raw.norm_squared() > 0.04 {
                    let want = want_raw.normalize();
                    let now = rot * (-Vector::z());
                    let err = now.cross(&want).dot(&up).atan2(now.dot(&want));
                    let spin_rate = angvel.dot(&up);
                    up * (err * yk - spin_rate * 26.0).clamp(-ycap, ycap)
                } else {
                    Vector::zeros()
                }
            };
            let min_palm_clear =
                telem.left_hand_pos[1].min(telem.right_hand_pos[1]) - telem.ground_y;
            if telem.hands_grounded && min_palm_clear <= 0.09 && self.cartwheel.snapdown_timer > 0.37
            {
                for (k, part) in [BodyPart::LeftForearm, BodyPart::RightForearm]
                    .into_iter()
                    .enumerate()
                {
                    let palm = self.distal_point(part, vector![0.0, -0.17, 0.0]);
                    let gy = self.sample_surface_y(palm.x, palm.y + 0.35, palm.z, 2.0);
                    if palm.y - gy <= 0.12 {
                        let a = *self.cartwheel.hand_anchor[k].get_or_insert([palm.x, gy, palm.z]);
                        let fh = self.part_handle(part);
                        let hv = self.rigid_body_set[fh].velocity_at_point(&Point::from(palm));
                        let err = vector![a[0] - palm.x, 0.0, a[2] - palm.z];
                        let farm_f = vector![
                            err.x * 650.0 - hv.x * 145.0,
                            0.0,
                            err.z * 650.0 - hv.z * 145.0
                        ]
                        .cap_magnitude(650.0);
                        self.rigid_body_set[fh].add_force_at_point(
                            farm_f,
                            Point::from(palm),
                            true,
                        );
                        let core_f = vector![
                            err.x * 1200.0 - hv.x * 200.0,
                            0.0,
                            err.z * 1200.0 - hv.z * 200.0
                        ]
                        .cap_magnitude(850.0);
                        self.rigid_body_set[torso_h].add_force(core_f * 0.55, true);
                        self.rigid_body_set[pelvis_h].add_force(core_f * 0.45, true);
                    } else {
                        self.cartwheel.hand_anchor[k] = None;
                    }
                }
                let hand_lever =
                    (pelvis_iso.translation.vector.y - telem.ground_y - 0.06).clamp(0.70, 0.88);
                let cur_fwd = pelvis_linvel.dot(&cart_dir).max(3.0);
                let desired_w = (cur_fwd / hand_lever).clamp(6.0, 8.6);
                let cur_w = pelvis_angvel.dot(&wheel_axis);
                let wt = wheel_axis * ((desired_w - cur_w) * 155.0).clamp(-380.0, 380.0);
                let (py_k, ty_k) = if self.cartwheel.from_bend {
                    (460.0, 340.0)
                } else {
                    (0.0, 0.0)
                };
                let py_t = snap_yaw_t(&pelvis_iso.rotation, local_up, pelvis_angvel, py_k, py_k);
                let ty_t = snap_yaw_t(&torso_iso.rotation, torso_up, torso_angvel, ty_k, ty_k);
                let fwd_f = cart_dir * ((5.8 - cur_fwd) * 240.0).clamp(-200.0, 520.0);
                let head_h_above =
                    self.rigid_body_set[head_h].position().translation.vector.y - telem.ground_y;
                let head_clear_y = if head_h_above < 0.52 {
                    ((0.52 - head_h_above) * 3400.0 - torso_linvel.y * 220.0).clamp(0.0, 1600.0)
                } else {
                    0.0
                };
                self.rigid_body_set[pelvis_h].add_force(
                    vector![fwd_f.x * 0.78, head_clear_y * 0.30, fwd_f.z * 0.78],
                    true,
                );
                self.rigid_body_set[torso_h].add_force(
                    vector![fwd_f.x * 0.22, head_clear_y * 0.70, fwd_f.z * 0.22],
                    true,
                );
                self.rigid_body_set[pelvis_h].add_torque(wt * 0.65 + py_t, true);
                self.rigid_body_set[torso_h].add_torque(wt * 0.35 + ty_t, true);
            } else {
                self.cartwheel.hand_anchor = [None; 2];
                // Complete sideways chest alignment around spine axis during snap-down so bend-entry
                // cartwheels finish their quarter-turn into the Cart-Full punch without flipping front-facing.
                let (py_k, ty_k) = if self.cartwheel.from_bend {
                    (185.0, 105.0)
                } else {
                    (135.0, 55.0)
                };
                let py_t = snap_yaw_t(&pelvis_iso.rotation, local_up, pelvis_angvel, py_k, py_k);
                let ty_t = snap_yaw_t(&torso_iso.rotation, torso_up, torso_angvel, ty_k, ty_k);
                if telem.torso_up_dot < 0.65 {
                    let desired_w = if telem.torso_up_dot > 0.25 {
                        (17.4 - (telem.torso_up_dot - 0.25) * 18.0).max(8.5)
                    } else {
                        17.4
                    };
                    let cur_w = pelvis_angvel.dot(&wheel_axis);
                    let wt = wheel_axis * ((desired_w - cur_w) * 205.0).clamp(-505.0, 505.0);
                    self.rigid_body_set[pelvis_h].add_torque(wt * 0.65 + py_t, true);
                    self.rigid_body_set[torso_h].add_torque(wt * 0.35 + ty_t, true);
                } else {
                    // Feet approaching concrete: stabilize upright so both soles plant solidly together
                    let align_t = local_up.cross(&Vector::y()) * 320.0 - pelvis_angvel * 42.0;
                    self.rigid_body_set[pelvis_h].add_torque(align_t * 0.65 + py_t, true);
                    self.rigid_body_set[torso_h].add_torque(align_t * 0.35 + ty_t, true);
                }
            }

            let support = self.foot_support();
            let both_feet_planted = telem.feet_grounded
                && support.clearance[0] <= 0.08
                && support.clearance[1] <= 0.08;
            let late_single_catch = self.cartwheel.snapdown_timer <= 0.06
                && telem.feet_grounded
                && support.clearance[0].min(support.clearance[1]) <= 0.045
                && support.clearance[0].max(support.clearance[1]) <= 0.14
                && telem.torso_up_dot > 0.65;
            if (both_feet_planted && telem.torso_up_dot > 0.40) || late_single_catch {
                self.cartwheel.snapdown_timer = 0.0;
                if self.cartwheel.rebound_queued || input.push_off {
                    self.cartwheel.punch_timer = 0.050;
                } else {
                    self.cartwheel.from_bend = false;
                    self.cartwheel.from_stand = false;
                }
            }
        } else if self.cartwheel.rebound_timer > 0.0
            && self.cartwheel.punch_timer <= 0.0
            && self.takeoff_drive.remaining <= 0.0
        {
            // Player waited until both feet hit the ground to press Space (or queued rebound just landed)
            if input.head_turn.abs() > 0.1 {
                self.cartwheel.queued_twist = input.head_turn;
            }
            let support = self.foot_support();
            let both_feet_planted = telem.feet_grounded
                && support.clearance[0] <= 0.08
                && support.clearance[1] <= 0.08;
            if both_feet_planted
                && telem.torso_up_dot > 0.40
                && (self.cartwheel.rebound_queued || push_triggered)
            {
                self.cartwheel.punch_timer = 0.050;
                self.cartwheel.rebound_queued = true;
            }
        }
    }

    /// Phase 4: Two-foot squat absorption -> Explosive Full Twist takeoff.
    fn step_cartwheel_punch(&mut self, dt: f32, input: LimbInput, telem: &PhysicsTelemetry) {
        if !(self.cartwheel.punch_timer > 0.0 && self.takeoff_drive.remaining <= 0.0) {
            return;
        }

        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);
        let pelvis_iso = *self.rigid_body_set[pelvis_h].position();
        let pelvis_linvel = *self.rigid_body_set[pelvis_h].linvel();
        let pelvis_angvel = *self.rigid_body_set[pelvis_h].angvel();
        let torso_linvel = *self.rigid_body_set[torso_h].linvel();

        if input.head_turn.abs() > 0.1 {
            self.cartwheel.queued_twist = input.head_turn;
        }
        self.cartwheel.punch_timer = (self.cartwheel.punch_timer - dt).max(0.0);
        let cart_dir = Vector::from(self.cartwheel.travel_dir);
        let punch_yaw = cart_dir.x.atan2(cart_dir.z);
        let yd = wrap_pi(punch_yaw - self.facing_yaw);
        self.facing_yaw = wrap_pi(self.facing_yaw + yd.clamp(-14.0 * dt, 14.0 * dt));

        // Absorb on BOTH planted feet (zero slide, athletic squat ~0.78m) then extend upward
        // against the floor (~0.90m) right before explosive takeoff!
        let extending = self.cartwheel.punch_timer <= 0.018;
        let target_h = if extending { 0.90 } else { 0.78 };
        let pelvis_h_above = pelvis_iso.translation.vector.y - telem.ground_y;
        let avg_vy = pelvis_linvel.y * 0.6 + torso_linvel.y * 0.4;
        let punch_support =
            (920.0 + (target_h - pelvis_h_above) * 3200.0 - avg_vy * 620.0).clamp(0.0, 3800.0);
        let local_up = pelvis_iso.rotation * Vector::y();
        let punch_up_t = local_up.cross(&Vector::y()) * 340.0 - pelvis_angvel * 28.0;
        self.rigid_body_set[pelvis_h].add_force(vector![0.0, punch_support * 0.6, 0.0], true);
        self.rigid_body_set[pelvis_h].add_torque(punch_up_t * 0.6, true);
        self.rigid_body_set[torso_h].add_force(vector![0.0, punch_support * 0.4, 0.0], true);
        self.rigid_body_set[torso_h].add_torque(punch_up_t * 0.4, true);

        for part in [BodyPart::LeftShin, BodyPart::RightShin] {
            let sh = self.part_handle(part);
            let v = *self.rigid_body_set[sh].linvel();
            let grip_f = vector![-v.x * 160.0, 0.0, -v.z * 160.0].cap_magnitude(260.0);
            self.rigid_body_set[sh].add_force(grip_f, true);
        }

        // Punch finished -> EXPLOSIVE TWO-FOOT FULL TWIST JUMP!
        if self.cartwheel.punch_timer <= 0.0 {
            let wheel_axis = Vector::y().cross(&cart_dir);
            let chest_dir = cart_dir.cross(&Vector::y()) * self.cartwheel.roll_sign;
            let speed_bonus = (telem.speed_horiz * 0.08).min(0.30);
            // Human-scale explosive two-foot block jump: converts cartwheel travel into height (~2.14m)
            // so the athlete rises vertically into the Full Twist and sticks the landing on the spot!
            let launch_vy = (5.30 + speed_bonus) * self.push_effort();
            let fwd_launch = 1.08 + speed_bonus * 0.20;
            let twist_sign = if self.cartwheel.queued_twist.abs() > 0.1 {
                -self.cartwheel.queued_twist.signum()
            } else {
                0.0
            };
            // Launch with strong flip momentum around wheel_axis and modest world-Y spin so
            // the engine's real Fröhlich tilt-twist (steer_twist) drives the Full Twist during
            // the wrap and stops the twist cleanly the moment the athlete opens for landing!
            let launch_angvel =
                wheel_axis * 5.58 + Vector::y() * (twist_sign * 2.48) + chest_dir * 0.14;
            let target_v = cart_dir * fwd_launch + Vector::y() * launch_vy;

            self.takeoff_drive = TakeoffDrive {
                remaining: 0.075,
                target_vel: [target_v.x, target_v.y, target_v.z],
                target_angvel: [launch_angvel.x, launch_angvel.y, launch_angvel.z],
                drive_angvel: true,
            };
            self.trick_flight = true;
            self.cartwheel.full_flight = true;
            self.cartwheel.from_bend = false;
            self.cartwheel.from_stand = false;
            self.cartwheel.rebound_timer = 0.0;
            self.cartwheel.rebound_queued = false;
            self.foot_push_cooldown = 0.35;
            self.cartwheel.hand_push_cooldown = 0.55;
            self.cartwheel.recent_hand_plant_timer = 0.25;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cartwheel_phase_precedence_and_pose_phase() {
        let mut cw = CartwheelState::default();
        assert_eq!(cw.phase(), CartwheelPhase::Idle);
        assert_eq!(cw.pose_phase(false, false, 1.0), 0.0);

        cw.active = true;
        assert_eq!(cw.phase(), CartwheelPhase::Entry);
        assert!(cw.pose_phase(true, false, -0.5) > 0.9);

        cw.snapdown_timer = 0.2;
        assert_eq!(cw.phase(), CartwheelPhase::SnapDown);
        assert_eq!(cw.pose_phase(false, false, 0.0), -1.0);

        cw.punch_timer = 0.04;
        assert_eq!(cw.phase(), CartwheelPhase::Punch);
        assert!(cw.in_rebound_window());
        assert!(cw.is_supported());

        cw.active = false;
        cw.snapdown_timer = 0.0;
        cw.punch_timer = 0.0;
        cw.rebound_timer = 0.25;
        assert_eq!(cw.phase(), CartwheelPhase::ReboundWindow);
        assert!(cw.in_rebound_window());
        assert!(!cw.in_takeoff_or_rebound(false));
        cw.rebound_queued = true;
        assert!(cw.in_takeoff_or_rebound(false));

        cw.rebound_timer = 0.0;
        cw.rebound_queued = false;
        cw.full_flight = true;
        assert!(!cw.in_takeoff_or_rebound(false));
        assert!(cw.in_takeoff_or_rebound(true));
        assert_eq!(cw.pose_phase(false, true, 0.0), -1.0);
    }

    #[test]
    fn cartwheel_tick_timers_clears_entry_when_upright() {
        let mut cw = CartwheelState::default();
        cw.active = true;
        cw.from_bend = true;
        cw.snapdown_timer = 0.01;
        cw.rebound_timer = 0.01;
        cw.rebound_queued = true;

        let telem = PhysicsTelemetry {
            torso_up_dot: 0.9,
            hands_grounded: false,
            ..Default::default()
        };
        cw.tick_timers(0.02, false, &telem);
        assert!(!cw.active);
        assert!(!cw.from_bend);
        assert!(!cw.rebound_queued);
        assert_eq!(cw.phase(), CartwheelPhase::Idle);
    }
}
