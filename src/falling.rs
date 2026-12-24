//! Falling, impact and getting up.
//!
//! While a fall is running, the usual conscious/subconscious control in `physics.rs` is switched
//! off and this module drives the joints instead:
//!
//! 1. **Bracing** - an unavoidable bad landing is close. Conscious input is dropped and instinct
//!    takes over, with the reactions people really have: opening out of a flip, freezing, then
//!    throwing the arms at the ground. Only joint motors act, so nothing external saves the body.
//! 2. **Limp** - from the first impact the muscles let go within a fraction of a second and the
//!    body parts bounce and settle as physics decides.
//! 3. **Getting up** - one to two seconds after the impact the only input that works is
//!    `LimbInput::get_up`, which brings the character back to standing.

use rapier3d::prelude::*;

use crate::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry, TakeoffDrive};

/// Where the character is in a fall.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FallPhase {
    /// Not falling: normal conscious + subconscious control.
    #[default]
    None,
    /// In the air with a bad landing coming: instinct has the body, conscious input is ignored.
    Bracing,
    /// Hit the ground: mostly physics, then lying there until the get up input.
    Limp,
    /// Standing back up after the get up input.
    GettingUp,
}

impl FallPhase {
    /// True from impact until the character stands again.
    pub fn is_down(self) -> bool {
        matches!(self, FallPhase::Limp | FallPhase::GettingUp)
    }
}

/// First instinctive reaction to an emergency, before the arms reach for the ground.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum Reaction {
    /// Panic out of a rotation: arms and legs fly open, which slows the flip half way round.
    CancelFlip,
    /// Freeze in whatever pose the body is in.
    Stall,
    /// Throw the arms at the ground straight away.
    #[default]
    Reach,
}

/// Instinct notices a bad landing this long before touchdown (s). Shorter while the player still
/// holds a tuck, because opening it in time can save the landing.
const NOTICE_TIME: f32 = 0.38;
const NOTICE_TIME_TUCKED: f32 = 0.26;
/// A tuck let go this recently is still opening, and the body may yet come round to its feet.
const OPENING_TIME: f32 = 0.45;
/// Instinct notices a drop that is too high to land this long before touchdown (s).
const NOTICE_TIME_HIGH: f32 = 0.60;
/// Vertical touchdown speed (m/s) that legs can't absorb, even in an upright landing.
pub const TOO_FAST_TO_LAND: f32 = 10.6;
/// The trunk must be at least this upright (dot with +Y) at touchdown to be landable.
const LANDABLE_UP: f32 = 0.45;
/// Touching down slower than this (m/s) is no emergency at any angle.
const HARMLESS_SPEED: f32 = 4.0;
/// How long the first reaction lasts before the arms reach (s).
const REACTION_TIME: f32 = 0.07;
/// Height of the body's center of mass above the floor when a tilted body touches down (m).
const TOUCHDOWN_COM_HEIGHT: f32 = 0.55;
/// Length of the get up motion (s), and the time after which control returns whatever happened.
const GET_UP_TIME: f32 = 1.55;
const GET_UP_TIMEOUT: f32 = 2.6;

/// What the emergency check looks at, separated from the physics so it can be tested alone.
#[derive(Debug, Clone, Copy)]
pub struct LandingForecast {
    /// Time until touchdown (s).
    pub time_to_impact: f32,
    /// Vertical speed at touchdown (m/s, positive down).
    pub impact_speed: f32,
    /// How upright the trunk is (dot with +Y) now, and at touchdown in the best case: opening up
    /// slows a rotation, so anything from half the current rate to all of it can happen.
    pub up_now: f32,
    pub up_at_impact: f32,
    /// Current spin (rad/s).
    pub spin: f32,
    /// The player holds a tuck.
    pub tucked: bool,
}

/// Decides whether a landing is an emergency, and which reaction it triggers.
pub fn detect_emergency(f: &LandingForecast) -> Option<Reaction> {
    let too_fast = f.impact_speed > TOO_FAST_TO_LAND && f.time_to_impact < NOTICE_TIME_HIGH;
    let notice = if f.tucked { NOTICE_TIME_TUCKED } else { NOTICE_TIME };
    let bad_angle = f.time_to_impact < notice
        && f.impact_speed > HARMLESS_SPEED
        && f.up_at_impact < LANDABLE_UP
        // Close to the ground only the pose right now counts: a body coming round to its feet
        // can still open up and land.
        && f.up_now < 0.45;
    if !too_fast && !bad_angle {
        return None;
    }
    Some(if f.spin > 4.0 {
        Reaction::CancelFlip
    } else if f.time_to_impact > 0.30 {
        Reaction::Stall
    } else {
        Reaction::Reach
    })
}

/// Seconds after the impact until get up works: 1 s for a light fall, up to 2 s for a heavy one.
pub fn get_up_delay(impact_speed: f32) -> f32 {
    1.0 + ((impact_speed - 3.5) / 6.0).clamp(0.0, 1.0)
}

/// State of the current fall.
#[derive(Debug, Clone, Copy, Default)]
pub struct FallState {
    pub phase: FallPhase,
    /// Seconds in the current phase.
    pub time: f32,
    pub reaction: Reaction,
    /// Fastest downward center-of-mass speed of this fall (m/s).
    pub impact_speed: f32,
    /// True when the get up input works.
    pub get_up_ready: bool,
    /// Seconds since the character last had support.
    air_time: f32,
    /// Seconds left in which a tuck is still held or opening.
    tuck_time: f32,
    /// Tilt of the trunk away from upright (rad) and its smoothed rate of change (rad/s).
    tilt: f32,
    tilt_rate: f32,
    /// Seconds the trunk has been lying on something without a fall running.
    lying_time: f32,
    /// Seconds left in which sitting or rolling onto the floor belongs to a hard landing.
    hard_landing: f32,
    /// Joint pose when the current phase began.
    start_pose: JointPose,
    start_pelvis: Rotation<Real>,
    start_torso: Rotation<Real>,
    start_height: f32,
    on_back: bool,
}

/// Joint targets (radians), in the same convention as `CoordinatedPoseTargets`.
#[derive(Debug, Clone, Copy, Default)]
struct JointPose {
    spine: [f32; 3],
    neck: [f32; 3],
    shoulder: [[f32; 3]; 2],
    elbow: [f32; 2],
    hip: [[f32; 3]; 2],
    knee: [f32; 2],
}

impl JointPose {
    /// Left-right symmetric pose; `out` is positive away from the body.
    fn symmetric(
        spine_x: f32,
        neck_x: f32,
        shoulder_x: f32,
        shoulder_out: f32,
        elbow: f32,
        hip_x: f32,
        hip_out: f32,
        knee: f32,
    ) -> Self {
        Self {
            spine: [spine_x, 0.0, 0.0],
            neck: [neck_x, 0.0, 0.0],
            shoulder: [[shoulder_x, 0.0, -shoulder_out], [shoulder_x, 0.0, shoulder_out]],
            elbow: [elbow; 2],
            hip: [[hip_x, 0.0, -hip_out], [hip_x, 0.0, hip_out]],
            knee: [knee; 2],
        }
    }

    fn lerp(&self, to: &Self, t: f32) -> Self {
        let m = |a: f32, b: f32| a + (b - a) * t;
        let m3 = |a: [f32; 3], b: [f32; 3]| [m(a[0], b[0]), m(a[1], b[1]), m(a[2], b[2])];
        Self {
            spine: m3(self.spine, to.spine),
            neck: m3(self.neck, to.neck),
            shoulder: [
                m3(self.shoulder[0], to.shoulder[0]),
                m3(self.shoulder[1], to.shoulder[1]),
            ],
            elbow: [m(self.elbow[0], to.elbow[0]), m(self.elbow[1], to.elbow[1])],
            hip: [m3(self.hip[0], to.hip[0]), m3(self.hip[1], to.hip[1])],
            knee: [m(self.knee[0], to.knee[0]), m(self.knee[1], to.knee[1])],
        }
    }
}

/// Stiffness (1/s^2) and damping (1/s) of the joint motors per body region.
#[derive(Debug, Clone, Copy)]
struct Tone {
    trunk: [f32; 2],
    neck: [f32; 2],
    arms: [f32; 2],
    legs: [f32; 2],
}

fn smoothstep(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

/// Shoulder angles that point a straight arm along `dir` (unit vector in the torso frame).
fn aim_arm(dir: Vector<Real>) -> [f32; 3] {
    let s = (-dir.z).clamp(-1.0, 1.0).asin();
    if dir.y <= 0.0 {
        [s, 0.0, dir.x.atan2(-dir.y)]
    } else {
        [std::f32::consts::PI - s, 0.0, (-dir.x).atan2(dir.y)]
    }
}

impl ParkourWorld {
    /// Moves the whole ragdoll, keeping its pose, so that the pelvis is at `pelvis_pos` with the
    /// body turned by `rot`, and gives it a rigid-body velocity. For tests and capture scenes.
    pub fn launch_body(
        &mut self,
        pelvis_pos: Vector<Real>,
        rot: Rotation<Real>,
        linvel: Vector<Real>,
        angvel: Vector<Real>,
    ) {
        let origin = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)]
            .position()
            .translation
            .vector;
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            let iso = *rb.position();
            let r = rot * (iso.translation.vector - origin);
            rb.set_position(
                Isometry::from_parts(Translation::from(pelvis_pos + r), rot * iso.rotation),
                true,
            );
            rb.set_linvel(linvel + angvel.cross(&r), true);
            rb.set_angvel(angvel, true);
        }
        self.prev_feet_grounded = false;
    }

    /// Advances the fall state by one physics substep and returns the input that is still allowed
    /// through: all of it normally, only get up during a fall.
    pub(crate) fn update_fall(
        &mut self,
        dt: f32,
        input: LimbInput,
        telem: &PhysicsTelemetry,
    ) -> LimbInput {
        self.fall.time += dt;
        let (com_pos, com_vel) = self.compute_com_state();
        self.track_tilt(dt);
        match self.fall.phase {
            FallPhase::None => {
                let supported =
                    (telem.feet_grounded && !self.push.launched) || telem.hands_grounded;
                let landed_after = if supported { self.fall.air_time } else { 0.0 };
                if supported || self.takeoff_drive.remaining > 0.0 {
                    self.fall.air_time = 0.0;
                } else {
                    self.fall.air_time += dt;
                }
                self.fall.tuck_time = if input.arm_tuck { OPENING_TIME } else { self.fall.tuck_time - dt };
                if self.in_controlled_ground_move(&input, telem) {
                    self.fall.lying_time = 0.0;
                    return input;
                }
                if self.fall.air_time > 0.12 {
                    if let Some(reaction) =
                        self.forecast_landing(com_pos, com_vel, self.fall.tuck_time > 0.0).and_then(|f| detect_emergency(&f))
                    {
                        self.fall.reaction = reaction;
                        self.begin_fall_phase(FallPhase::Bracing);
                        self.fall.impact_speed = (-com_vel.y).max(0.0);
                        return LimbInput::default();
                    }
                }
                let tipped = self.fall.tilt.cos() < LANDABLE_UP;
                self.fall.hard_landing -= dt;
                if landed_after > 0.25 && com_vel.y < -HARMLESS_SPEED {
                    self.fall.hard_landing = 0.35;
                }
                // Coming down tipped over, noticed only at the last moment.
                if tipped && landed_after > 0.25 && com_vel.y < -HARMLESS_SPEED {
                    self.fall.reaction = Reaction::Reach;
                    self.begin_fall_phase(FallPhase::Bracing);
                    self.fall.impact_speed = -com_vel.y;
                    return LimbInput::default();
                }
                // Knocked over or slumped to the floor is a fall too.
                let low = telem.height_above_ground < 0.45;
                if (tipped && low) || (self.trunk_on_floor() && (telem.torso_up_dot < 0.45 || self.fall.hard_landing > 0.0)) {
                    self.fall.lying_time += dt;
                    if self.fall.lying_time > 0.03 {
                        self.fall.impact_speed = (-com_vel.y).max(0.0);
                        self.hit_the_ground();
                        return LimbInput::default();
                    }
                } else {
                    self.fall.lying_time = 0.0;
                }
                input
            }
            FallPhase::Bracing => {
                self.fall.impact_speed = self.fall.impact_speed.max(-com_vel.y);
                let feet = self.foot_floor_contacts();
                let on_feet = feet[0] || feet[1];
                let on_other = self.floor_contact_except_shins();
                let upright = self.trunk_up().min(telem.torso_up_dot) > 0.62;
                if on_other || (on_feet && (!upright || self.fall.impact_speed > TOO_FAST_TO_LAND)) {
                    self.hit_the_ground();
                } else if on_feet {
                    // Saved it: opening up brought the feet round in time.
                    self.end_fall();
                    self.landing_crouch = 1.0;
                }
                LimbInput::default()
            }
            FallPhase::Limp => {
                self.fall.get_up_ready = self.fall.time >= get_up_delay(self.fall.impact_speed);
                if self.fall.get_up_ready && input.get_up {
                    self.start_getting_up();
                }
                LimbInput::default()
            }
            FallPhase::GettingUp => {
                let p = &self.rigid_body_set[self.part_handle(BodyPart::Pelvis)];
                let standing = telem.torso_up_dot > 0.9
                    && p.position().translation.vector.y - telem.ground_y > 0.80;
                if (self.fall.time >= GET_UP_TIME && standing) || self.fall.time >= GET_UP_TIMEOUT {
                    self.end_fall();
                }
                LimbInput::default()
            }
        }
    }

    /// Moves that put hands or back on the floor on purpose, so they never count as a fall.
    fn in_controlled_ground_move(&self, input: &LimbInput, telem: &PhysicsTelemetry) -> bool {
        let planting_hands = input.arm_raise < -0.25
            && (input.torso_pitch > 0.35 || input.torso_roll.abs() > 0.35)
            && self.fall.air_time < 0.25;
        planting_hands
            || self.parkour_roll_timer > 0.0
            || self.speed_vault_timer > 0.0
            || self.takeoff_drive.remaining > 0.0
            || (self.recent_hand_plant_timer > 0.0
                && telem.torso_up_dot < 0.0
                && telem.angular_speed > 3.0
                && self.fall.air_time <= 0.0
                && !self.trunk_on_floor())
    }

    /// Ballistic look-ahead to touchdown with the current velocity and rotation.
    fn forecast_landing(
        &self,
        com_pos: Vector<Real>,
        com_vel: Vector<Real>,
        tucked: bool,
    ) -> Option<LandingForecast> {
        if com_vel.y > 0.5 {
            return None;
        }
        let g = -self.gravity.y;
        let height_over = |ground: f32| (com_pos.y - ground - TOUCHDOWN_COM_HEIGHT).max(0.0);
        let time_for = |h: f32| (com_vel.y + (com_vel.y * com_vel.y + 2.0 * g * h).sqrt()) / g;
        // Where it lands can be higher or lower than what is underneath now.
        let below = self.sample_surface_y(com_pos.x, com_pos.y, com_pos.z, 12.0);
        let t0 = time_for(height_over(below)).min(1.0);
        let ground =
            self.sample_surface_y(com_pos.x + com_vel.x * t0, com_pos.y, com_pos.z + com_vel.z * t0, 12.0);
        let t = time_for(height_over(ground));

        let pelvis = &self.rigid_body_set[self.part_handle(BodyPart::Pelvis)];
        let spin = *pelvis.angvel();
        Some(LandingForecast {
            time_to_impact: t,
            impact_speed: g * t - com_vel.y,
            up_now: self.fall.tilt.cos(),
            // Past upside down the cosine keeps going round, like the body does.
            // A twisting body wobbles, so its rotation is carried on as a whole too. That guess is
            // the rougher one and has to clear the bar by more.
            up_at_impact: [0.5, 0.75, 1.0]
                .map(|f| {
                    let turned = Rotation::new(spin * (t * f)) * pelvis.position().rotation;
                    (self.fall.tilt + self.fall.tilt_rate * t * f).cos().max((turned * Vector::y()).y - 0.2)
                })
                .into_iter()
                .fold(-1.0, f32::max),
            tucked,
            spin: spin.norm(),
        })
    }

    /// Follows how fast the trunk really tilts. Its spin alone doesn't tell: a twist spins the
    /// body without bringing the feet round.
    fn track_tilt(&mut self, dt: f32) {
        let up = |part: BodyPart| {
            self.rigid_body_set[self.part_handle(part)].position().rotation * Vector::y()
        };
        let trunk = (up(BodyPart::Pelvis) + up(BodyPart::Torso)).normalize();
        let tilt = trunk.y.clamp(-1.0, 1.0).acos();
        let rate = (tilt - self.fall.tilt) / dt.max(1e-4);
        self.fall.tilt_rate += (rate - self.fall.tilt_rate) * (dt / 0.03).min(1.0);
        self.fall.tilt = tilt;
    }

    fn trunk_up(&self) -> f32 {
        let rot = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation;
        (rot * Vector::y()).y
    }

    fn part_on_floor(&self, part: BodyPart) -> bool {
        let ch = self.rig.colliders[part as usize];
        self.narrow_phase.contact_pairs_with(ch).any(|pair| {
            pair.has_any_active_contact
                && pair
                    .manifolds
                    .iter()
                    .any(|m| !m.points.is_empty() && m.data.normal.y.abs() > 0.55)
        })
    }

    fn trunk_on_floor(&self) -> bool {
        [BodyPart::Pelvis, BodyPart::Torso, BodyPart::Head]
            .into_iter()
            .any(|p| self.part_on_floor(p))
    }

    fn floor_contact_except_shins(&self) -> bool {
        BodyPart::ALL
            .into_iter()
            .filter(|p| !matches!(p, BodyPart::LeftShin | BodyPart::RightShin))
            .any(|p| self.part_on_floor(p))
    }

    fn begin_fall_phase(&mut self, phase: FallPhase) {
        if self.fall.phase == FallPhase::None {
            // Drop whatever conscious move was running.
            self.takeoff_drive = TakeoffDrive::default();
            self.push = Default::default();
            self.parkour_roll_timer = 0.0;
            self.speed_vault_timer = 0.0;
            self.landing_crouch = 0.0;
            self.ground_tuck = 0.0;
            self.run_blend = 0.0;
            self.steady_run_time = 0.0;
            self.turn_rate = 0.0;
        }
        self.fall.phase = phase;
        self.fall.time = 0.0;
        self.fall.get_up_ready = false;
        self.fall.start_pose = self.current_joint_pose();
    }

    fn hit_the_ground(&mut self) {
        self.step_landed_speed = self.step_landed_speed.max(self.fall.impact_speed);
        self.begin_fall_phase(FallPhase::Limp);
        self.set_limp_contacts(true);
        // The floor has no bounce of its own, and contacts use the average of both.
        self.set_body_surface(0.80, 0.75);
    }

    fn start_getting_up(&mut self) {
        let telem = self.compute_telemetry();
        let pelvis = *self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position();
        let torso = *self.rigid_body_set[self.part_handle(BodyPart::Torso)].position();
        self.begin_fall_phase(FallPhase::GettingUp);
        self.set_limp_contacts(false);
        self.set_body_surface(0.0, 1.1);
        self.fall.start_pelvis = pelvis.rotation;
        self.fall.start_torso = torso.rotation;
        self.fall.start_height = pelvis.translation.vector.y - telem.ground_y;
        let chest = torso.rotation * (-Vector::z());
        self.fall.on_back = chest.y > 0.0;
        // Sitting up from the back ends up facing the feet, pushing up from the front faces the
        // way the head points.
        let toward_head = torso.rotation * Vector::y();
        let fwd = if self.fall.on_back { -toward_head } else { toward_head };
        if fwd.x * fwd.x + fwd.z * fwd.z > 0.04 {
            self.facing_yaw = (-fwd.x).atan2(-fwd.z);
        }
    }

    fn end_fall(&mut self) {
        self.set_body_surface(0.0, 1.1);
        self.fall = FallState::default();
        self.prev_pose = None;
        self.prev_feet_grounded = true;
        self.air_momentum_latched = false;
        self.foot_push_cooldown = 0.25;
    }

    /// A limp body gets its hinge stops and its self-collision from the solver, which moves both
    /// sides and respects the floor.
    fn set_limp_contacts(&mut self, limp: bool) {
        let (elbow, knee) = (self.joint_limits.elbow_x, self.joint_limits.knee_x);
        let j = &self.rig.joints;
        for (jh, limits) in
            [(j.l_elbow, elbow), (j.r_elbow, elbow), (j.l_knee, knee), (j.r_knee, knee)]
        {
            if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                if limp {
                    j.data.set_limits(JointAxis::AngX, limits);
                } else {
                    j.data.limit_axes.remove(JointAxesMask::ANG_X);
                }
            }
        }
        for jh in [j.neck, j.l_knee, j.r_knee] {
            if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                j.data.set_contacts_enabled(!limp);
            }
        }
        // Upper arms and pelvis overlap their neighbours by design, so they stay out of this.
        for part in [
            BodyPart::Torso,
            BodyPart::Head,
            BodyPart::LeftForearm,
            BodyPart::RightForearm,
            BodyPart::LeftThigh,
            BodyPart::RightThigh,
            BodyPart::LeftShin,
            BodyPart::RightShin,
        ] {
            if let Some(col) = self.collider_set.get_mut(self.rig.colliders[part as usize]) {
                let limb = if limp { Group::GROUP_3 } else { Group::empty() };
                col.set_collision_groups(InteractionGroups::new(
                    Group::GROUP_1 | limb,
                    Group::ALL ^ Group::GROUP_1,
                ));
            }
        }
    }

    fn set_body_surface(&mut self, restitution: f32, friction: f32) {
        for &ch in &self.rig.colliders {
            if let Some(col) = self.collider_set.get_mut(ch) {
                col.set_restitution(restitution);
                col.set_friction(friction);
            }
        }
    }

    fn current_joint_pose(&self) -> JointPose {
        let a = self.measure_joint_angles();
        JointPose {
            spine: a.spine,
            neck: a.neck,
            shoulder: [a.l_shoulder, a.r_shoulder],
            elbow: [a.l_elbow_x, a.r_elbow_x],
            hip: [a.l_hip, a.r_hip],
            knee: [a.l_knee_x, a.r_knee_x],
        }
    }

    /// Joint motors and forces for one substep of a fall. Replaces `apply_limb_controls`.
    pub(crate) fn apply_fall_controls(&mut self, dt: f32, telem: &PhysicsTelemetry) {
        // Nothing about a fall is familiar: what the player sees is the simulated body.
        self.posture_authority.step(dt, 0.0, [1.0; 2]);
        self.ground_assist_force = [0.0; 3];
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            rb.reset_forces(false);
            rb.reset_torques(false);
        }
        match self.fall.phase {
            FallPhase::Bracing => self.apply_bracing(),
            FallPhase::Limp => self.apply_limp(),
            FallPhase::GettingUp => self.apply_getting_up(telem),
            FallPhase::None => {}
        }
        if self.fall.phase != FallPhase::Limp {
            self.apply_self_collision_repulsion();
        }
    }

    fn apply_bracing(&mut self) {
        let t = self.fall.time;
        let react = match self.fall.reaction {
            // Fling everything open.
            Reaction::CancelFlip => JointPose::symmetric(0.18, 0.25, 0.55, 1.15, 0.45, 0.30, 0.30, -0.55),
            Reaction::Stall => self.fall.start_pose,
            Reaction::Reach => self.reaching_pose(),
        };
        let reach = self.reaching_pose();
        let pose = react.lerp(&reach, smoothstep((t - REACTION_TIME) / 0.06));
        self.drive_joints(
            &pose,
            &Tone {
                trunk: [900.0, 60.0],
                neck: [700.0, 52.0],
                arms: [2600.0, 100.0],
                legs: [700.0, 53.0],
            },
        );
    }

    /// Arms thrown at the ground along the fall, legs scrambling for it, head pulled away.
    fn reaching_pose(&self) -> JointPose {
        let torso = &self.rigid_body_set[self.part_handle(BodyPart::Torso)];
        let rot = torso.position().rotation;
        let v = *torso.linvel();
        let down = (vector![v.x * 0.10, -1.0, v.z * 0.10]).normalize();
        let local_down = rot.inverse() * down;
        let up = local_down.y; // > 0 when the head points down
        let chest_down = -local_down.z; // > 0 when falling on the front

        let arm = |side: f32| {
            // Hands land a bit wider than the shoulders.
            let d = (local_down + vector![side * 0.30, 0.0, 0.0]).normalize();
            let mut a = aim_arm(d);
            let lim = &self.joint_limits;
            let (lx, lz) = if side < 0.0 {
                (lim.l_shoulder_x, lim.l_shoulder_z)
            } else {
                (lim.r_shoulder_x, lim.r_shoulder_z)
            };
            a[0] = a[0].clamp(lx[0], lx[1]);
            a[2] = a[2].clamp(lz[0], lz[1]);
            a
        };
        // Feet first: stretch the legs down. Otherwise pull the knees in, unevenly.
        let feet_first = smoothstep((-up + 0.1) / 0.7);
        let hip = 0.95 - 0.65 * feet_first;
        let knee = -1.25 + 0.75 * feet_first;
        JointPose {
            spine: [-0.10 - 0.30 * (-chest_down).max(0.0), 0.0, 0.0],
            // Chin to the chest falling backward, face pulled up and away falling forward.
            neck: [if chest_down < 0.0 { -0.60 } else { 0.50 * chest_down }, 0.0, 0.0],
            shoulder: [arm(-1.0), arm(1.0)],
            elbow: [0.30, 0.36],
            hip: [[hip + 0.15, 0.0, -0.16], [hip - 0.15, 0.0, 0.16]],
            knee: [knee - 0.15, knee + 0.15],
        }
    }

    fn apply_limp(&mut self) {
        // Muscles let go fast; the arms hold out a little longer to protect the head.
        let t = self.fall.time;
        let fade = |tau: f32| (-t / tau).exp();
        let (body, arms) = (fade(0.05), fade(0.10));
        let relaxed = JointPose::symmetric(-0.12, -0.05, 0.25, 0.45, 0.45, 0.25, 0.14, -0.40);
        let pose = self.fall.start_pose.lerp(&relaxed, smoothstep(t / 0.5));
        let mix = |rest: f32, tense: f32, f: f32| rest + (tense - rest) * f;
        self.drive_joints(
            &pose,
            &Tone {
                trunk: [mix(26.0, 700.0, body), mix(7.0, 55.0, body)],
                neck: [mix(60.0, 700.0, body), mix(11.0, 52.0, body)],
                arms: [mix(1.0, 900.0, arms), mix(1.0, 60.0, arms)],
                legs: [mix(1.0, 500.0, body), mix(1.0, 46.0, body)],
            },
        );
        self.push_off_joint_stops();

        // Bounces die out and the body comes to rest.
        let settle = smoothstep((t - 0.50) / 0.6);
        // Later the limbs come to a full stop instead of trembling on the floor.
        let still = smoothstep((t - 1.1) / 0.9);
        for &h in &self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            let m = rb.mass();
            let (v, w) = (*rb.linvel(), *rb.angvel());
            rb.add_force(-v * (m * (3.0 * settle + 12.0 * still)), true);
            rb.set_angvel(w * (1.0 - 0.035 * settle - 0.12 * still), true);
        }
        if settle > 0.5 {
            self.set_body_surface(0.0, 0.9);
        }
    }

    /// Joint motors that push back just inside the anatomical limits. They act on parent and child
    /// alike, so a limp limb rolls the body over instead of hanging in the air at its limit. The
    /// hard limits in `physics.rs` move only the child, which makes a lying body creep and tremble.
    fn push_off_joint_stops(&mut self) {
        const MARGIN: f32 = 0.10;
        let l = self.joint_limits;
        // Relaxed hips fall open and turn out farther than trained ones move by themselves.
        // Without that a leg lying at its limit would hold itself up in the air.
        let loose = |lim: [f32; 2], extra: f32| {
            if lim[1] > -lim[0] { [lim[0], lim[1] + extra] } else { [lim[0] - extra, lim[1]] }
        };
        let turn = |lim: [f32; 2]| [lim[0] - 0.45, lim[1] + 0.45];
        let j = &self.rig.joints;
        let joints = [
            (j.spine, BodyPart::Pelvis, BodyPart::Torso, [l.spine_x, l.spine_y, l.spine_z]),
            (j.neck, BodyPart::Torso, BodyPart::Head, [l.neck_x, l.neck_y, l.neck_z]),
            (j.l_hip, BodyPart::Pelvis, BodyPart::LeftThigh, [l.l_hip_x, turn(l.l_hip_y), loose(l.l_hip_z, 0.45)]),
            (j.r_hip, BodyPart::Pelvis, BodyPart::RightThigh, [l.r_hip_x, turn(l.r_hip_y), loose(l.r_hip_z, 0.45)]),
        ];
        for (joint, parent, child, lim) in joints {
            let rp = self.rigid_body_set[self.part_handle(parent)].position().rotation;
            let q_rel =
                rp.inverse() * self.rigid_body_set[self.part_handle(child)].position().rotation;
            let (x, y, z) = q_rel.euler_angles();
            let inside = |v: f32, lim: [f32; 2]| v.clamp(lim[0] + MARGIN, lim[1] - MARGIN);
            let inner =
                Rotation::from_euler_angles(inside(x, lim[0]), inside(y, lim[1]), inside(z, lim[2]));
            let err = (inner * q_rel.inverse()).scaled_axis();
            if err.norm() > 1e-3 {
                self.set_rotation_motor(joint, err, [3000.0, 120.0]);
            }
        }

        // Shoulders: an arm can lie in any direction except far behind the back or across the
        // chest. The Euler box of the trick poses has corners where a limp arm would get stuck.
        let torso_inv =
            self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation.inverse();
        for (joint, arm, out) in [
            (self.rig.joints.l_shoulder, BodyPart::LeftUpperArm, -1.0),
            (self.rig.joints.r_shoulder, BodyPart::RightUpperArm, 1.0),
        ] {
            let rot = self.rigid_body_set[self.part_handle(arm)].position().rotation;
            let dir = torso_inv * (rot * -Vector::y());
            let inner = vector![out * (dir.x * out).max(-0.65), dir.y, dir.z.min(0.75)];
            if (inner - dir).norm() > 1e-3 {
                if let Some(q) = Rotation::rotation_between(&dir, &inner) {
                    self.set_rotation_motor(joint, q.scaled_axis(), [420.0, 38.0]);
                }
            }
        }
    }

    /// Drives a spherical joint along its full 3D rotation error (in the parent's frame).
    fn set_rotation_motor(&mut self, joint: ImpulseJointHandle, err: Vector<Real>, [k, d]: [f32; 2]) {
        let w = (err * (k / d)).cap_magnitude(24.0);
        if let Some(j) = self.impulse_joint_set.get_mut(joint) {
            for (axis, wi) in [
                (JointAxis::AngX, w.x),
                (JointAxis::AngY, w.y),
                (JointAxis::AngZ, w.z),
            ] {
                j.data.set_motor(axis, 0.0, wi, 0.0, d);
            }
        }
    }

    fn apply_getting_up(&mut self, telem: &PhysicsTelemetry) {
        let s = (self.fall.time / GET_UP_TIME).clamp(0.0, 1.0);
        // Feet slide under the body while the hands still carry it, then grip to stand.
        let grip = if s < 0.62 { 0.15 } else { 1.1 };
        for shin in [BodyPart::LeftShin, BodyPart::RightShin] {
            if let Some(col) = self.collider_set.get_mut(self.rig.colliders[shin as usize]) {
                col.set_friction(grip);
            }
        }
        // (time, joint pose, pelvis height, pelvis lean forward, torso lean forward)
        let start = (0.0, self.fall.start_pose, self.fall.start_height, 0.0, 0.0);
        let crouch = JointPose::symmetric(-0.45, 0.25, 0.75, 0.22, 0.55, 1.75, 0.14, -2.15);
        let stand = JointPose::symmetric(0.0, 0.0, 0.05, 0.13, 0.22, 0.05, 0.05, -0.10);
        let keys = if self.fall.on_back {
            // Knees up, sit up off the hands, rock forward over the feet, stand.
            let sit = JointPose::symmetric(-0.55, -0.35, -0.65, 0.30, 0.35, 1.45, 0.14, -1.95);
            [
                start,
                (0.36, sit, 0.17, -0.35, -0.05),
                (0.62, crouch, 0.40, 0.25, 0.65),
                (1.0, stand, 0.935, 0.0, 0.03),
            ]
        } else {
            // Hands under the shoulders, push the chest up, knees under, stand.
            let push = JointPose::symmetric(0.05, 0.35, 1.25, 0.18, 0.45, 0.85, 0.10, -1.35);
            [
                start,
                (0.34, push, 0.36, 1.15, 1.05),
                (0.62, crouch, 0.42, 0.35, 0.75),
                (1.0, stand, 0.935, 0.0, 0.03),
            ]
        };
        let i = keys.windows(2).position(|w| s <= w[1].0).unwrap_or(keys.len() - 2);
        let (a, b) = (keys[i], keys[i + 1]);
        let u = smoothstep((s - a.0) / (b.0 - a.0));
        let pose = a.1.lerp(&b.1, u);
        let height = a.2 + (b.2 - a.2) * u;

        let ease_in = smoothstep(self.fall.time / 0.30);
        let k = 0.35 + 0.65 * ease_in;
        self.drive_joints(
            &pose,
            &Tone {
                trunk: [1100.0 * k, 72.0],
                neck: [500.0 * k, 44.0],
                arms: [700.0 * k, 52.0],
                legs: [1300.0 * k, 78.0],
            },
        );

        // Trunk orientation: from how the body lies, through the lean of each key, to upright.
        let yaw = Rotation::from_axis_angle(&Vector::y_axis(), self.facing_yaw);
        let leaning =
            |lean: f32| yaw * Rotation::from_axis_angle(&Vector::x_axis(), -lean);
        let target = |from: Rotation<Real>, la: f32, lb: f32| {
            let qa = if i == 0 { from } else { leaning(la) };
            qa.slerp(&leaning(lb), u)
        };
        let (q_pelvis, q_torso) = (
            target(self.fall.start_pelvis, a.3, b.3),
            target(self.fall.start_torso, a.4, b.4),
        );
        for (part, q, kp, kd) in [
            (BodyPart::Pelvis, q_pelvis, 420.0, 34.0),
            (BodyPart::Torso, q_torso, 420.0, 34.0),
        ] {
            let h = self.part_handle(part);
            let rb = &mut self.rigid_body_set[h];
            let err = (q * rb.position().rotation.inverse()).scaled_axis();
            let torque = (err * kp).cap_magnitude(260.0) * ease_in - *rb.angvel() * kd;
            rb.add_torque(torque, true);
        }

        // Support that stands in for the hands and legs pushing off the floor.
        let pelvis_h = self.part_handle(BodyPart::Pelvis);
        let torso_h = self.part_handle(BodyPart::Torso);
        let p = *self.rigid_body_set[pelvis_h].position();
        let v = *self.rigid_body_set[pelvis_h].linvel();
        let height_err = telem.ground_y + height - p.translation.vector.y;
        let carried = smoothstep((height - 0.15) / 0.35);
        let lift = (900.0 * carried + height_err * 2800.0 - v.y * 520.0).clamp(0.0, 2400.0) * ease_in;
        let hold = vector![-v.x, 0.0, -v.z] * 190.0 * ease_in;
        self.ground_assist_force = [hold.x, lift, hold.z];
        for (h, share) in [(pelvis_h, 0.60), (torso_h, 0.40)] {
            self.rigid_body_set[h]
                .add_force(vector![hold.x * share, lift * share, hold.z * share], true);
        }
    }

    fn drive_joints(&mut self, pose: &JointPose, tone: &Tone) {
        // Spherical position motors compare 2*asin(q.imag) per axis (see physics.rs).
        let per_axis = |e: [f32; 3]| {
            let q = Rotation::from_euler_angles(e[0], e[1], e[2]);
            let im = if q.w < 0.0 { -q.imag() } else { q.imag() };
            [im.x, im.y, im.z].map(|c| 2.0 * c.clamp(-1.0, 1.0).asin())
        };
        let axes = [JointAxis::AngX, JointAxis::AngY, JointAxis::AngZ];
        let joints = [
            (self.rig.joints.spine, pose.spine, tone.trunk),
            (self.rig.joints.neck, pose.neck, tone.neck),
            (self.rig.joints.l_hip, pose.hip[0], tone.legs),
            (self.rig.joints.r_hip, pose.hip[1], tone.legs),
        ];
        for (jh, euler, [k, d]) in joints {
            if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                for (axis, x) in axes.into_iter().zip(per_axis(euler)) {
                    j.data.set_motor(axis, x, 0.0, k, d);
                }
            }
        }

        // Shoulders use the full 3D rotation error, because the per-axis position motors spiral
        // with the arms overhead (see the ARMS UP notes in physics.rs).
        let torso_inv = self.rigid_body_set[self.part_handle(BodyPart::Torso)]
            .position()
            .rotation
            .inverse();
        for (jh, uarm, euler) in [
            (self.rig.joints.l_shoulder, BodyPart::LeftUpperArm, pose.shoulder[0]),
            (self.rig.joints.r_shoulder, BodyPart::RightUpperArm, pose.shoulder[1]),
        ] {
            let q_rel = torso_inv * self.rigid_body_set[self.part_handle(uarm)].position().rotation;
            let err = (Rotation::from_euler_angles(euler[0], euler[1], euler[2]) * q_rel.inverse())
                .scaled_axis();
            self.set_rotation_motor(jh, err, tone.arms);
        }

        for (jh, x, [k, d]) in [
            (self.rig.joints.l_elbow, pose.elbow[0], tone.arms),
            (self.rig.joints.r_elbow, pose.elbow[1], tone.arms),
            (self.rig.joints.l_knee, pose.knee[0], tone.legs),
            (self.rig.joints.r_knee, pose.knee[1], tone.legs),
        ] {
            if let Some(j) = self.impulse_joint_set.get_mut(jh) {
                j.data.set_motor(JointAxis::AngX, x, 0.0, k, d);
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn arm_aim_points_the_arm_along_the_direction() {
        for d in [
            vector![0.0, -1.0, 0.0],
            vector![0.0, 0.0, -1.0],
            vector![0.3, -0.5, -0.8],
            vector![-0.3, 0.9, -0.2],
            vector![0.2, -0.4, 0.9],
        ] {
            let d = d.normalize();
            let e = aim_arm(d);
            let arm = Rotation::from_euler_angles(e[0], e[1], e[2]) * -Vector::y();
            assert!((arm - d).norm() < 1e-3, "aimed {arm:?} for {d:?}");
        }
    }

    #[test]
    fn emergency_needs_a_bad_landing_that_is_close() {
        let good = LandingForecast {
            time_to_impact: 0.25,
            impact_speed: 5.5,
            up_now: 0.95,
            up_at_impact: 0.9,
            spin: 0.5,
            tucked: false,
        };
        assert_eq!(detect_emergency(&good), None);
        let inverted = LandingForecast { up_now: -0.8, up_at_impact: -0.6, spin: 6.0, ..good };
        assert_eq!(detect_emergency(&inverted), Some(Reaction::CancelFlip));
        // The same flip high up still has time to come round.
        assert_eq!(detect_emergency(&LandingForecast { time_to_impact: 0.6, ..inverted }), None);
        // A tuck can still be opened a little later than that.
        let tucked = LandingForecast { tucked: true, time_to_impact: 0.30, ..inverted };
        assert_eq!(detect_emergency(&tucked), None);
        assert!(detect_emergency(&LandingForecast { time_to_impact: 0.2, ..tucked }).is_some());
        let high_drop = LandingForecast { time_to_impact: 0.5, impact_speed: 12.0, ..good };
        assert_eq!(detect_emergency(&high_drop), Some(Reaction::Stall));
        let tipped = LandingForecast { up_now: 0.1, up_at_impact: -0.1, spin: 1.0, ..good };
        assert_eq!(detect_emergency(&tipped), Some(Reaction::Reach));
    }

    #[test]
    fn get_up_unlocks_one_to_two_seconds_after_impact() {
        assert_eq!(get_up_delay(0.0), 1.0);
        assert_eq!(get_up_delay(20.0), 2.0);
        assert!(get_up_delay(5.0) < get_up_delay(8.0));
    }
}
