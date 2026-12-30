//! Running into things.
//!
//! The solver's own contacts decide what a collision does to the body. What this module adds is
//! what a person does about one:
//!
//! 1. **Seeing it come** ([`ParkourWorld::look_ahead`]) - with something tall in the way the hands
//!    come up before the body gets there. A low obstacle goes unnoticed, so it trips.
//! 2. **Becoming one body** ([`ParkourWorld::meet_obstacle`]) - while running, the visible limbs follow
//!    the gait and not the simulated ones. Just before anything visible touches the obstacle the
//!    simulated body takes on the visible pose and motion, and from then on it is what is shown.
//!    So what is seen to hit is what hits.
//! 3. **Being hit** ([`ParkourWorld::feel_collisions`]) - the drive of the run and the standing
//!    balance let go in proportion to how hard the body is stopped, so the impact throws it back,
//!    round or over instead of being held upright against it.
//! 4. **What's left** - once the hit is over, the body as it moves then goes to
//!    `react_to_knock` (`falling.rs`), which carries on, fights for balance or falls.
//!
//! A deliberate vault, wall kick or roll is none of this.

use rapier3d::prelude::*;

use crate::falling::FallPhase;
use crate::get_up::BonePose;
use crate::physics::{BodyPart, LimbInput, ParkourWorld, PhysicsTelemetry};
use crate::push_off::PushPhase;

type V = Vector<Real>;

/// The hands start to come up this long before the body arrives, and are up this much later (s).
const SEEN_BEFORE: f32 = 0.42;
const HANDS_UP_TIME: f32 = 0.16;
/// Lower than this above the floor an obstacle isn't met with the hands (m).
const HANDS_FROM: f32 = 0.60;
/// Walking into something slower than this (m/s), a step stops the body before it touches.
pub const STOPS_IN_A_STEP: f32 = 1.7;
/// After a trip trunk and legs are back at full strength this much later (s).
const TENSE_AFTER: f32 = 0.16;
/// Tripping, the trunk this far over (cosine), or a knee on the floor, is a loss of balance whatever the hit did.
const TIPPING: f32 = 0.70;
/// Fastest that a caught leg tips the trunk over (rad/s).
const TIPS_AT: f32 = 4.5;
/// Speed (m/s) from which on it tips it at all, and at which it does so fully.
const TRIPS_FROM: [f32; 2] = [1.6, 3.0];
/// Fighting for balance may leave the body this much faster than the hit did (m/s), after a trip
/// and after being knocked back.
const FASTER: f32 = 2.0;
const FASTER_BACK: f32 = 1.7;
/// Steps after a hit land this far past the stopping point (m), and a foot that is late reaches
/// down this much farther (m).
const PAST_STOP: f32 = 0.08;
const REACHES_DOWN: f32 = 0.16;
/// Lean (as a slope) and drop of the hips (m) while stepping back from a bump at speed.
const LEANS_IN: f32 = 0.22;
const KNEES_GIVE: f32 = 0.18;
/// The knees stay bent until this long after the hit, and straighten over this long before (s).
const STAYS_LOW: f32 = 0.80;
const RISES_OVER: f32 = 0.5;
/// Thrown back between this slowly and this fast (m/s) right at the hit, the body stays low for
/// this much longer (s) and rises this much sooner at the end (s). Once the first step is made (s),
/// the knees also give this much more (m).
const THROWN_BACK: [f32; 2] = [0.35, 0.6];
const STAYS_LONGER: f32 = 0.4;
const RISES_FASTER: f32 = 0.2;
const FIRST_STEP: f32 = 0.4;
const GIVES_MORE: f32 = 0.05;
/// Still faster than this (m/s) after so long (s), the fight for balance is lost.
const STAGGERS_FOR: f32 = 1.0;
const STAGGERS_AT: f32 = 1.5;
/// After this long (s) a body that is upright and slower than this (m/s) for a moment has its balance.
const STEADY_AFTER: f32 = 0.4;
const STEADY_AT: f32 = 0.6;
/// And that limit comes down this fast (m/s^2).
const STAGGERS_LESS: f32 = 1.25;
/// A trip at this speed that takes this much out of it (m/s) can't be caught.
const SPRINTS: f32 = 5.0;
const HELD_FAST: f32 = 1.5;
/// ... or that takes more than this out of it (m/s) within this long (s).
const STOPPED_DEAD: f32 = 2.5;
const STOPS_WITHIN: f32 = 0.35;
const SQUAT: f32 = 0.52;
/// Share of the weight that such a leg goes on carrying.
const KEEPS_UP: f32 = 0.6;
/// Balance and drive let go from this closing speed on, and entirely this much faster (m/s).
const LETS_GO_FROM: f32 = 1.0;
const LETS_GO_OVER: f32 = 0.8;
/// Legs take this much speed out of a body that is stopping (m/s^2), and a trunk is this deep from
/// the middle of the hips to its front (m).
const LEGS_STOP: f32 = 9.0;
const TRUNK_DEEP: f32 = 0.15;
/// A hit that changes the body's speed by this much (m/s) costs balance.
const KNOCK: f32 = 1.5;
/// So does one this strong (m/s) that catches a leg below `SHIN_HEIGHT` (m) at a run.
const TRIP: f32 = 0.25;
const SHIN_HEIGHT: f32 = 0.55;
const TRIPS_BELOW: f32 = 0.75;
/// A hit is over when the body no longer closes in, or after this long (s): then the legs start to
/// fight for balance. Whoever has caught a foot feels it at once.
const HIT_TIME: f32 = 0.30;
const BRUSH_TIME: f32 = 0.10;
const TRIP_TIME: f32 = 0.02;
/// This long after catching a foot, a knee on the floor is still part of it (s).
const KNEES_WITHIN: f32 = 0.8;
/// Without contact for this long (s), the next touch is a new hit.
const NEW_HIT_AFTER: f32 = 0.25;
/// The visible body becomes the simulated one this long before it touches (s), and stays it for
/// this long if nothing comes of it (s).
const MEET_BEFORE: f32 = 0.045;
/// Before a vault can start, only this long before (s).
const MEET_AT_LEAST: f32 = 0.022;
const MEET_FOR: f32 = 0.40;
/// After losing balance to a hit the player's stick does nothing until it stands again, and
/// this long after (s).
const STUNNED: f32 = 0.5;
/// Thumbstick deflection of a careful walk.
const WARY_STICK: f32 = 0.25;
/// How much flesh and bent arms throw back of a hard hit.
const BOUNCE: f32 = 0.8;
/// Nobody who runs into something at this speed (m/s) or faster stays up, if it is at least this
/// high (m) and faces them within this angle (cosine).
const THROWN_FROM: f32 = 4.0;
const THROWN_BY: f32 = 0.80;
const THROWN_WITHIN: f32 = 0.86;
/// Whatever is this high (m) stops the chest as well as the hips.
const CHEST_HIGH: f32 = 1.0;
/// ... and whatever is this high the shoulders and the head too.
const SHOULDER_HIGH: f32 = 1.3;

/// A hit against something upright.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hit {
    /// Part that touched first.
    pub part: BodyPart,
    /// Direction in which the obstacle pushes (horizontal, unit length).
    pub normal: [f32; 3],
    /// Speed at which the body closed in (m/s).
    pub speed: f32,
    /// Height of the contact above the floor (m).
    pub height: f32,
    /// The obstacle ends below the hips, so the body can go over it.
    pub low: bool,
    /// How far the hit has changed the speed of the body so far (m/s).
    pub change: f32,
}

/// The body of the run as it was when the visible one took its place. A vault or jump that still
/// comes in time starts from here, as it does without anything in the way.
#[derive(Debug, Clone)]
struct RunningBody {
    vel: V,
    bodies: [(Isometry<Real>, V, V); 11],
    posture_authority: crate::posture::PostureAuthority,
    foot_lock: crate::foot_lock::FootLockSolver,
    foot_lock_grace: f32,
    steady_run_time: f32,
    prev_pose: Option<crate::subconscious::CoordinatedPoseTargets>,
}

/// What the character sees and feels of the obstacles around it.
#[derive(Debug, Clone)]
pub struct Collisions {
    /// How far the hands are up against what is coming, 0 to 1, and how high they reach (shoulder
    /// angle, rad).
    pub brace: f32,
    pub reach: f32,
    /// How far balance and drive have let go, 0 to 1.
    pub let_go: f32,
    /// Seconds left in which the simulated body itself is shown, not the gait.
    pub physical: f32,
    /// The stick is let go: the legs are taking the speed out of the body.
    stopping: bool,
    /// Only the hands have met the obstacle, of a body that is stopping.
    eased: bool,
    /// Seconds left in which the body can't follow the player's stick.
    pub stunned: f32,
    /// Velocity over ground that the hit left the body with, which now fights for balance.
    knocked: V,
    /// Knocked back by something the player still steers into: it goes at it with care now.
    wary: bool,
    /// Seconds for which the body has stood still against a wall while fighting for balance.
    resting: f32,
    /// How far each arm is clear of obstacles, 0 to 1.
    pub free_arms: [f32; 2],
    /// Seconds since the simulated body last took over.
    pub since_hit: f32,
    /// Seconds since a hit last cost balance.
    since_knock: f32,
    /// Floor under the visible feet, which steps up and down with the floor but not all at once.
    floor: Option<f32>,
    /// Strides per second of the visible run, kept while the gait clock stands still.
    stride_rate: f32,
    running: Option<RunningBody>,
    /// How far the head of the simulated body has just jumped back, which the camera catches up on.
    head_shift: V,
    /// The visible body a step ago.
    last_pose: Option<BonePose>,
    /// The current hit, or the last one.
    pub hit: Option<Hit>,
    /// Where the body was then (x, z), and its velocity before the hit.
    at: [f32; 2],
    before: V,
    time: f32,
    since_touch: f32,
    reacted: bool,
    /// The hit throws the body back off its feet.
    pub(crate) thrown: bool,
    /// What did it is as high as the chest: a wall, not a barrel that stops only the hips.
    pub(crate) by_the_chest: bool,
    /// It ends below the shoulders, like a crate, and the head goes on over it.
    pub(crate) over_the_top: bool,
    /// Thrown back, it has come off the wall and stumbles or falls.
    pub(crate) staggered: bool,
}

impl Collisions {
    /// How far trunk and legs have tensed again after a trip, 0.6 to 1. Muscles don't jump from
    /// giving way to full strength.
    pub(crate) fn tense(&self) -> f32 {
        if !self.hit.is_some_and(|h| h.low) {
            return 1.0;
        }
        let t = (self.since_knock / TENSE_AFTER).clamp(0.0, 1.0);
        0.6 + 0.4 * t * t * (3.0 - 2.0 * t)
    }

    /// Tripped over something low, or past something tall at a run with one side only: it steps on
    /// and catches itself. Whoever is bumped back or thrown back does not.
    pub(crate) fn catches_itself(&self) -> bool {
        self.stunned > 0.0 && !self.thrown && self.hit.is_some_and(|h| h.low || self.speed_before() >= THROWN_FROM)
    }

    /// Speed over ground before the hit (m/s).
    pub(crate) fn speed_before(&self) -> f32 {
        flat(self.before).norm()
    }

    /// Thrown back, the body comes off the wall with this velocity.
    pub(crate) fn staggers(&mut self, vel: V) {
        (self.staggered, self.knocked, self.since_knock) = (true, flat(vel), 0.0);
    }

    /// Velocity that the hit left the body with, once it is thrown back.
    pub(crate) fn thrown_at(&self) -> Option<V> {
        self.thrown.then_some(self.knocked)
    }

    /// Something low cost the body its balance a moment ago.
    pub(crate) fn tripped(&self) -> bool {
        self.since_knock < 1.5 && self.hit.is_some_and(|h| h.low)
    }

    /// A leg is caught by something low right now.
    pub fn tripping(&self) -> bool {
        self.let_go > 0.5 && self.hit.is_some_and(|h| h.low)
    }
}

impl Default for Collisions {
    fn default() -> Self {
        Self {
            brace: 0.0,
            reach: 1.22,
            let_go: 0.0,
            physical: 0.0,
            stopping: false,
            eased: false,
            stunned: 0.0,
            knocked: V::zeros(),
            wary: false,
            resting: 0.0,
            free_arms: [1.0; 2],
            since_hit: f32::MAX,
            since_knock: f32::MAX,
            floor: None,
            stride_rate: 1.0,
            running: None,
            head_shift: V::zeros(),
            last_pose: None,
            hit: None,
            at: [0.0; 2],
            before: V::zeros(),
            time: 0.0,
            since_touch: 0.0,
            reacted: false,
            thrown: false,
            by_the_chest: false,
            over_the_top: false,
            staggered: false,
        }
    }
}

impl Collisions {
    /// Away from obstacles the visible feet follow floor and gait clock as they are.
    pub(crate) fn forget_shown(&mut self, floor: f32, rate: f32) {
        self.floor = Some(floor);
        self.stride_rate = rate;
    }

    /// Height of the floor for the visible feet: onto a pallet or off it again it changes at the
    /// speed of a step, not in one frame.
    pub(crate) fn shown_floor(&mut self, floor: f32, dt: f32) -> f32 {
        let last = self.floor.unwrap_or(floor);
        let now = last + (floor - last).clamp(-3.5 * dt, 3.5 * dt);
        self.floor = Some(now);
        now
    }

    /// What becomes of the player's stick after a hit: nothing at first, and then no more than a
    /// walk into what knocked the body back, until the stick lets go of it or it is out of reach.
    pub(crate) fn steer(&mut self, stick: [f32; 2], telem: &PhysicsTelemetry) -> [f32; 2] {
        let size = stick[0].hypot(stick[1]);
        self.stopping = size < 0.1;
        if let (true, Some(hit)) = (self.wary, self.hit) {
            let into = -(stick[0] * hit.normal[0] - stick[1] * hit.normal[2]);
            let [x, _, z] = telem.pelvis_pos;
            let away = (x - self.at[0]) * hit.normal[0] + (z - self.at[1]) * hit.normal[2];
            self.wary = into > 0.5 * size && size > 0.1 && (-0.3..2.5).contains(&away);
        }
        if self.stunned > 0.0 {
            [0.0; 2]
        } else if self.wary && size > WARY_STICK {
            stick.map(|s| s * WARY_STICK / size)
        } else {
            stick
        }
    }

    pub(crate) fn shown_stride_rate(&mut self, rate: f32) -> f32 {
        if rate > 0.3 {
            self.stride_rate = rate;
        }
        self.stride_rate
    }
}

fn flat(v: V) -> V {
    vector![v.x, 0.0, v.z]
}

fn smooth(t: f32) -> f32 {
    let t = t.clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}

impl ParkourWorld {
    /// Something is in the way right now, or was a moment ago.
    pub(crate) fn at_obstacle(&self) -> bool {
        self.collisions.physical > 0.0 || self.collisions.since_hit < 1.5 || self.walls.does != crate::walls::AtWall::Free
    }

    /// Brings the hands up in time for something tall in the way.
    pub(crate) fn look_ahead(&mut self, dt: f32, input: &LimbInput, telem: &PhysicsTelemetry) {
        let (com, vel) = self.compute_com_state();
        let v = flat(vel);
        let speed = v.norm();
        let mut wanted = 0.0;
        let seen_before = SEEN_BEFORE * self.hands_early();
        let on_feet = telem.feet_grounded || self.visual.foot_lock_grace > 0.0;
        if on_feet && speed > 1.0 && !input.push_off && self.speed_vault_timer <= 0.0 {
            let dir = v / speed;
            let fwd = vector![-self.facing_yaw.sin(), 0.0, -self.facing_yaw.cos()];
            let far = speed * seen_before + 0.4;
            let seen = [0.65, 1.0, 1.35]
                .into_iter()
                .filter_map(|h| {
                    let ray = Ray::new(point![com.x, telem.ground_y + h, com.z], dir);
                    self.query_pipeline
                        .cast_ray_and_get_normal(
                            &self.rigid_body_set,
                            &self.collider_set,
                            &ray,
                            far,
                            true,
                            Self::env_query_filter(),
                        )
                        .filter(|(_, hit)| hit.normal.dot(&dir) < -0.4)
                        .map(|(_, hit)| hit.time_of_impact)
                })
                .min_by(f32::total_cmp);
            if let (Some(dist), true) = (seen, dir.dot(&fwd) > 0.3) {
                let past = com + dir * (dist + 0.08);
                let top = self.sample_surface_y(past.x, telem.ground_y + 2.2, past.z, 2.3) - telem.ground_y;
                // Nothing to be found from above means that it goes up higher than that.
                let top = if top < HANDS_FROM { 2.2 } else { top };
                let eta = (dist - 0.4) / speed;
                wanted = smooth((seen_before - eta) / HANDS_UP_TIME);
                self.collisions.reach = 0.72 + 0.50 * ((top - 0.9) / 0.5).clamp(0.0, 1.0);
            }
        }
        // A vault or a jump needs the hands for itself at once.
        let own_move = self.in_deliberate_move();
        let c = &mut self.collisions;
        let rate = if own_move {
            1.0 / 0.04
        } else if wanted > c.brace {
            1.0 / 0.08
        } else {
            1.0 / 0.35
        };
        c.brace += (wanted - c.brace).clamp(-rate * dt, rate * dt);
    }

    /// Close to an obstacle, lets the simulated body take over from the visible gait right before
    /// contact. Runs once per frame.
    pub(crate) fn meet_obstacle(&mut self, dt: f32, input: &LimbInput) {
        // Whoever still fights for balance after a hit can't walk back into the obstacle.
        self.collisions.stunned = match self.fall.phase {
            FallPhase::Recovering if self.collisions.stunned > 0.0 => {
                STUNNED
            }
            _ => self.collisions.stunned - dt,
        };
        self.steadied_by_wall(dt);
        self.collisions.physical -= dt;
        if self.collisions.physical <= 0.0 || self.fall.phase != FallPhase::None {
            self.set_toes(false);
        }
        self.collisions.since_hit += dt;
        self.collisions.since_knock += dt;
        self.collisions.head_shift *= (-dt / 0.15).exp();
        // A vault or a jump in time has the body for itself.
        let own_move = input.push_off || input.arm_raise < -0.2 || self.in_deliberate_move();
        if own_move {
            let in_time = self.collisions.physical > 0.0
                && (!self.collisions.reacted || self.collisions.since_hit < self.collisions.since_touch);
            if let (true, Some(run)) = (in_time && input.push_off, self.collisions.running.take()) {
                self.run_on(run);
            }
            self.collisions.physical = 0.0;
        }
        let shown = self.visual.foot_lock.solves.iter().flatten().any(|s| s.weight > 0.05);
        let (com, vel) = self.compute_com_state();
        let v = flat(vel);
        if self.collisions.physical > 0.0
            || !shown
            || self.walls.does == crate::walls::AtWall::Stops
            || own_move
            || self.fall.phase != FallPhase::None
            || v.norm() < LETS_GO_FROM
            || !self.is_near_obstacle(com, 0.6 + v.norm() * 0.15)
        {
            self.collisions.last_pose = None;
            return;
        }
        let pose = self.rendered_bones();
        let Some(last) = self.collisions.last_pose.replace(pose) else { return };
        let (now, was) = (pose.joints(), last.joints());
        let filter = Self::env_query_filter();
        let vault_ready = self.compute_telemetry().low_obstacle_ahead;
        let touches = (0..now.len()).any(|i| {
            let way = (now[i] - was[i]) / dt;
            let (p, speed) = (now[i], way.length());
            if speed < 0.5 {
                return false;
            }
            let way = way / speed;
            // Joints of the trunk and head lie this deep in the body.
            let skin = if i <= 5 || i == 9 { 0.13 } else { 0.06 };
            let ray = Ray::new(point![p.x, p.y, p.z], vector![way.x, way.y, way.z]);
            let hit = self.query_pipeline.cast_ray_and_get_normal(
                &self.rigid_body_set,
                &self.collider_set,
                &ray,
                speed * MEET_BEFORE + skin,
                true,
                filter,
            );
            let Some((_, hit)) = hit else { return false };
            if hit.normal.y.abs() > 0.55 || -v.dot(&hit.normal) < 0.5 * LETS_GO_FROM {
                return false;
            }
            let at = p + way * hit.time_of_impact;
            // A step that the walker sees is stepped onto.
            if self.is_stepping() && self.is_a_step(vector![at.x, at.y, at.z] - hit.normal * 0.05) {
                return false;
            }
            // In front of something that can be vaulted, the run goes on until a vault can start.
            let [x, z] = [at.x - hit.normal.x * 0.08, at.z - hit.normal.z * 0.08];
            let too_early = !vault_ready && self.can_be_vaulted([x, z]);
            !too_early || hit.time_of_impact < speed * MEET_AT_LEAST + skin
        });
        if !touches {
            return;
        }
        self.collisions.running = Some(RunningBody {
            vel,
            bodies: self.rig.bodies.map(|h| {
                let rb = &self.rigid_body_set[h];
                (*rb.position(), *rb.linvel(), *rb.angvel())
            }),
            posture_authority: self.posture_authority,
            foot_lock: self.visual.foot_lock.clone(),
            foot_lock_grace: self.visual.foot_lock_grace,
            steady_run_time: self.steady_run_time,
            prev_pose: self.prev_pose,
        });
        let head = self.part_position(BodyPart::Head);
        let (bodies, before) = (Self::bodies_of_pose(&pose), Self::bodies_of_pose(&last));
        for ((h, iso), was) in self.rig.bodies.into_iter().zip(bodies).zip(before) {
            let rb = &mut self.rigid_body_set[h];
            let v = (iso.translation.vector - was.translation.vector) / dt;
            let w = (iso.rotation * was.rotation.inverse()).scaled_axis() / dt;
            rb.set_position(iso, true);
            rb.set_linvel(v.cap_magnitude(14.0), true);
            rb.set_angvel(w.cap_magnitude(20.0), true);
        }
        // The same momentum as before, whatever the change of pose did to it.
        let change = vel - self.compute_com_state().1;
        for h in self.rig.bodies {
            let rb = &mut self.rigid_body_set[h];
            let v = rb.linvel() + change;
            rb.set_linvel(v, true);
        }
        self.rigid_body_set.propagate_modified_body_positions_to_colliders(&mut self.collider_set);
        self.collisions.head_shift += head - self.part_position(BodyPart::Head);
        self.set_toes(true);
        self.collisions.physical = MEET_FOR;
        self.collisions.since_hit = 0.0;
        self.collisions.last_pose = None;
        self.posture_authority = Default::default();
        self.visual.foot_lock.reset();
        self.visual.foot_lock_grace = 0.0;
        self.steady_run_time = 0.0;
        self.prev_pose = None;
    }

    /// Someone who has come to rest upright against a wall has found their balance, wherever the
    /// feet are.
    fn steadied_by_wall(&mut self, dt: f32) {
        let telem = self.compute_telemetry();
        let rests = self.fall.phase == FallPhase::Recovering
            && telem.wall_contact
            && telem.feet_grounded
            && telem.torso_up_dot > 0.985
            && telem.speed_horiz < 0.2
            && telem.pelvis_pos[1] - telem.ground_y > 0.80;
        self.collisions.resting = if rests { self.collisions.resting + dt } else { 0.0 };
        if self.collisions.resting > 0.35 {
            self.collisions.resting = 0.0;
            self.end_fall();
            self.fall.just_saved = true;
        }
    }

    /// What stands at `[x, z]` is low enough to vault over.
    fn can_be_vaulted(&self, [x, z]: [f32; 2]) -> bool {
        let floor = self.fall.floor;
        let top = self.sample_surface_y(x, floor + 2.2, z, 2.3) - floor;
        (0.35..1.55).contains(&top)
    }

    /// Puts the body of the run back where the body is now.
    fn run_on(&mut self, run: RunningBody) {
        let head = self.part_position(BodyPart::Head);
        let vel = self.compute_com_state().1;
        let hips = BodyPart::Pelvis as usize;
        let at = self.rigid_body_set[self.rig.bodies[hips]].translation() - run.bodies[hips].0.translation.vector;
        for (h, (iso, v, w)) in self.rig.bodies.into_iter().zip(run.bodies) {
            let rb = &mut self.rigid_body_set[h];
            let mut iso = iso;
            iso.translation.vector += flat(at);
            rb.set_position(iso, true);
            rb.set_linvel(v + flat(vel - run.vel), true);
            rb.set_angvel(w, true);
        }
        self.rigid_body_set.propagate_modified_body_positions_to_colliders(&mut self.collider_set);
        self.collisions.head_shift += head - self.part_position(BodyPart::Head);
        self.set_toes(false);
        self.collisions.let_go = 0.0;
        self.posture_authority = run.posture_authority;
        self.visual.foot_lock = run.foot_lock;
        self.visual.foot_lock_grace = run.foot_lock_grace;
        self.steady_run_time = run.steady_run_time;
        self.prev_pose = run.prev_pose;
    }

    fn part_position(&self, part: BodyPart) -> V {
        *self.rigid_body_set[self.part_handle(part)].translation()
    }

    /// Where the camera takes the head to be: the simulated one, without the jump it makes when it
    /// takes on the visible pose right before a hit.
    pub fn head_for_camera(&self) -> [f32; 3] {
        (self.part_position(BodyPart::Head) + self.collisions.head_shift).into()
    }

    pub(crate) fn in_deliberate_move(&self) -> bool {
        self.vault.is_active()
            || self.safety_roll.is_active()
            || self.wall_kick.in_sequence()
            || self.takeoff_drive.remaining > 0.0
            || self.push.phase != PushPhase::Idle
            || self.push.launched
            || self.fall.vaulted
    }

    fn is_near_obstacle(&self, at: V, distance: f32) -> bool {
        let around = Ball::new(distance);
        let mut near = false;
        self.query_pipeline.intersections_with_shape(
            &self.rigid_body_set,
            &self.collider_set,
            &Isometry::translation(at.x, at.y, at.z),
            &around,
            Self::env_query_filter(),
            |h| {
                near = self.collider_set[h].compute_aabb().maxs.y > self.fall.floor + 0.05;
                !near
            },
        );
        near
    }

    /// Distance from the middle of the hips to the next upright face in this direction (m).
    pub(crate) fn gap_ahead(&self, dir: V, telem: &PhysicsTelemetry) -> f32 {
        let [x, y, z] = telem.pelvis_pos;
        [y + 0.12, (y - 0.32).max(telem.ground_y + 0.25)]
            .into_iter()
            .filter_map(|h| {
                let ray = Ray::new(point![x, h, z], dir);
                let filter = Self::env_query_filter();
                self.query_pipeline.cast_ray(&self.rigid_body_set, &self.collider_set, &ray, 1.0, true, filter)
            })
            .map(|(_, d)| d)
            .fold(1.0, f32::min)
    }

    fn touches_upright(&self, part: BodyPart) -> bool {
        let ch = self.rig.colliders[part as usize];
        self.narrow_phase.contact_pairs_with(ch).filter(|p| p.has_any_active_contact).any(|pair| {
            let other = if pair.collider1 == ch { pair.collider2 } else { pair.collider1 };
            self.collider_set.get(other).is_some_and(|c| c.parent().is_none())
                && pair.manifolds.iter().any(|m| !m.points.is_empty() && m.data.normal.y.abs() < 0.55)
        })
    }

    /// Push of everything upright against the body in the last substep (N s), the height above the
    /// floor at which it acts, and the part that takes most of it.
    fn obstacle_push(&self) -> Option<(V, f32, BodyPart)> {
        let (mut sum, mut height, mut most) = (V::zeros(), 0.0, (0.0, BodyPart::Pelvis));
        let mut total = 0.0;
        let toes = [BodyPart::LeftShin, BodyPart::RightShin].into_iter().zip(self.rig.toes);
        for (part, ch) in BodyPart::ALL.into_iter().zip(self.rig.colliders).chain(toes) {
            let mut on_part = 0.0;
            for pair in self.narrow_phase.contact_pairs_with(ch).filter(|p| p.has_any_active_contact) {
                let other = if pair.collider1 == ch { pair.collider2 } else { pair.collider1 };
                // (Nor the floor it stands on: a toe that is pressed in can get a push to the side from that.)
                let stands_on = |c: &Collider| c.compute_aabb().maxs.y <= self.fall.floor + 0.02;
                if self.collider_set.get(other).is_some_and(|c| c.parent().is_some() || stands_on(c)) {
                    continue;
                }
                // Manifold normals point from the first collider to the second.
                let away = if pair.collider1 == ch { -1.0 } else { 1.0 };
                for m in &pair.manifolds {
                    if m.data.normal.y.abs() > 0.55 {
                        continue;
                    }
                    let push: f32 = m.points.iter().map(|p| p.data.impulse).sum();
                    sum += m.data.normal * (push * away);
                    on_part += push;
                }
            }
            if on_part > 0.0 {
                height += on_part * self.rigid_body_set[self.part_handle(part)].translation().y;
                total += on_part;
                if on_part > most.0 {
                    most = (on_part, part);
                }
            }
        }
        (total > 1e-3).then(|| (sum, height / total - self.fall.floor, most.1))
    }

    /// Force (N) of everything upright on the body in the last substep of `dt`, and its torque about
    /// `com` (N m).
    pub(crate) fn held_by_obstacles(&self, com: V, dt: f32) -> (V, V) {
        let (mut force, mut torque) = (V::zeros(), V::zeros());
        for ch in self.rig.colliders.into_iter().chain(self.rig.toes) {
            for pair in self.narrow_phase.contact_pairs_with(ch).filter(|p| p.has_any_active_contact) {
                let first = pair.collider1 == ch;
                let other = if first { pair.collider2 } else { pair.collider1 };
                if self.collider_set.get(other).is_some_and(|c| c.parent().is_some()) {
                    continue;
                }
                let Some(at) = self.collider_set.get(pair.collider1).map(|c| *c.position()) else { continue };
                for m in pair.manifolds.iter().filter(|m| m.data.normal.y.abs() <= 0.55) {
                    let at = m.subshape_pos1.map_or(at, |p| at * p);
                    for p in &m.points {
                        let f = m.data.normal * (p.data.impulse * if first { -1.0 } else { 1.0 } / dt);
                        force += f;
                        torque += ((at * p.local_p1).coords - com).cross(&f);
                    }
                }
            }
        }
        (force, torque)
    }

    /// Follows the hits of the last substep and hands the body over when one costs its balance.
    /// `before` is the body's velocity before that substep.
    pub(crate) fn feel_collisions(&mut self, dt: f32, before: V, on_feet: bool) {
        let c = &mut self.collisions;
        c.since_touch += dt;
        c.time += dt;
        let arms = [[BodyPart::LeftUpperArm, BodyPart::LeftForearm], [BodyPart::RightUpperArm, BodyPart::RightForearm]];
        let held = arms.map(|arm| arm.into_iter().any(|p| self.touches_upright(p)));
        for (free, held) in self.collisions.free_arms.iter_mut().zip(held) {
            *free = if held { (*free - dt / 0.05).max(0.0) } else { (*free + dt / 0.5).min(1.0) };
        }
        let deliberate = self.in_deliberate_move();
        let c = &mut self.collisions;
        // A hit that takes the feet off the floor is still a hit.
        let under_way = c.hit.is_some() && !c.reacted;
        if self.fall.phase != FallPhase::None || deliberate || !(on_feet || under_way) {
            c.let_go = 0.0;
            c.reacted = true;
            // Whoever is turned by a blow faces that way afterwards.
            if self.fall.phase == FallPhase::Recovering && c.stunned > 0.0 {
                self.face_where_turned(dt);
            }
            return;
        }
        let push = self.obstacle_push();
        let (com, vel) = self.compute_com_state();
        let mass = self.rig_mass();
        if let Some((p, height, part)) = push {
            let n = flat(p);
            if n.norm() > 1e-3 {
                let n = n.normalize();
                let mut speed = -flat(before).dot(&n);
                let mut eased = false;
                // Hands on the wall while the legs are already stopping the body: what counts is
                // the speed that would be left when the trunk gets there.
                let hands = arms.iter().flatten().any(|p| *p == part);
                if hands && self.collisions.stopping && self.collisions.physical <= 0.0 && speed > 0.0 {
                    let left = (self.gap_ahead(-n, &self.compute_telemetry()) - TRUNK_DEEP).max(0.0);
                    speed = (speed * speed - 2.0 * LEGS_STOP * left).max(0.0).sqrt();
                    eased = true;
                }
                // Something tall may be met with one shoulder only, past the middle of the body.
                let at = *self.rigid_body_set[self.part_handle(part)].translation();
                let low = [com, at].iter().all(|p| {
                    let ray = Ray::new(point![p.x, self.fall.floor + TRIPS_BELOW, p.z], -n);
                    let filter = Self::env_query_filter();
                    self.query_pipeline.cast_ray(&self.rigid_body_set, &self.collider_set, &ray, 1.1, true, filter).is_none()
                });
                let c = &mut self.collisions;
                if c.since_touch > NEW_HIT_AFTER || c.hit.is_none() || (c.reacted && speed > LETS_GO_FROM) {
                    c.hit = Some(Hit { part, normal: [n.x, n.y, n.z], speed, height, low, change: 0.0 });
                    c.at = [com.x, com.z];
                    c.before = before;
                    c.eased = eased;
                    c.time = 0.0;
                    c.reacted = false;
                }
                c.since_touch = 0.0;
                if let Some(hit) = &mut c.hit {
                    if c.eased && !c.reacted {
                        hit.speed = hit.speed.max(speed);
                    }
                    // The hands meet a wall first and the trunk right after: the harder blow counts.
                    if p.norm() / mass > 0.2 && c.time < HIT_TIME {
                        hit.normal = [n.x, n.y, n.z];
                        hit.height = hit.height.min(height);
                    }
                }
            }
        }
        let c = &mut self.collisions;
        let Some(hit) = &mut c.hit else { return };
        if c.reacted {
            c.let_go = (c.let_go - dt / 0.25).max(0.0);
            // Legs that fold a moment later still are a trip: nobody rises from the knees unaided.
            let late = hit.low && c.time < KNEES_WITHIN && c.stunned <= 0.0;
            if late && self.is_kneeling() {
                self.lose_balance(true, vel);
            }
            return;
        }
        let n = V::from(hit.normal);
        hit.change = hit.change.max((vel - c.before).dot(&n));
        if !c.eased {
            hit.speed = hit.speed.max(-flat(c.before).dot(&n));
        }
        c.let_go = c.let_go.max(((hit.speed - LETS_GO_FROM) / LETS_GO_OVER).clamp(0.0, 1.0));
        let hit = *hit;
        if self.throws_back(THROWN_BY) {
            let by_the_chest = self.throws_back(CHEST_HIGH);
            let over_the_top = !self.throws_back(SHOULDER_HIGH);
            let c = &mut self.collisions;
            (c.by_the_chest, c.over_the_top, c.staggered) = (by_the_chest, over_the_top, false);
            (c.reacted, c.thrown, c.wary) = (true, true, true);
            c.hit = Some(Hit { low: false, ..hit });
            (c.stunned, c.since_knock, c.knocked) = (STUNNED, 0.0, flat(vel));
            self.thrown_off_the_feet();
            return;
        }
        let c = &mut self.collisions;
        let time = c.time;
        let trips = hit.low && hit.height < SHIN_HEIGHT && hit.speed > LETS_GO_FROM;
        // Who trips over something knows at once and throws the hands forward.
        let trunk = self.rigid_body_set[self.part_handle(BodyPart::Torso)].position().rotation * Vector::y();
        // At a run past something tall, with one side only (or it would be thrown back).
        let brushes = !hit.low && flat(self.collisions.before).norm() >= THROWN_FROM;
        let tipping = trips && (trunk.y < TIPPING || self.is_kneeling());
        let over = tipping || -vel.dot(&n) < 0.1 || time > if trips && hit.speed > TRIPS_FROM[0] { TRIP_TIME } else if hit.low || brushes { BRUSH_TIME } else { HIT_TIME };
        if hit.speed > LETS_GO_FROM {
            self.set_bounce(BOUNCE);
            self.face_where_turned(dt);
        }
        if over {
            self.collisions.reacted = true;
            self.set_bounce(0.0);
            if hit.change > KNOCK || (trips && (hit.change > TRIP || tipping)) {
                self.lose_balance(trips, vel);
            }
        }
    }

    /// Hard into something at least `height` high, face on: that throws anybody back.
    fn throws_back(&self, height: f32) -> bool {
        let before = flat(self.collisions.before);
        let speed = before.norm();
        if speed < THROWN_FROM {
            return false;
        }
        // An arm may meet the side of a barrel first: what counts is what is ahead of the body.
        let [x, z] = self.collisions.at;
        let ray = Ray::new(point![x, self.fall.floor + height, z], before / speed);
        self.query_pipeline
            .cast_ray_and_get_normal(&self.rigid_body_set, &self.collider_set, &ray, 1.2, true, Self::env_query_filter())
            .is_some_and(|(_, ahead)| -flat(ahead.normal).dot(&before) > THROWN_WITHIN * speed)
    }

    fn lose_balance(&mut self, trips: bool, vel: V) {
        let c = &mut self.collisions;
        c.stunned = STUNNED;
        c.since_knock = 0.0;
        c.knocked = flat(vel);
        // Something low is tripped over, not walked into again.
        c.wary = !trips;
        c.thrown = false;
        self.react_to_knock(true);
    }

    /// Whoever stumbles pushes off to stay up, and never to go faster than the hit left them:
    /// without this a leg caught behind the body throws it on. `force` is the ground's on the soles.
    pub(crate) fn no_faster_than_knocked(&self, force: V, vel: V) -> V {
        let speed = flat(vel).norm();
        if self.collisions.stunned <= 0.0 || speed < 0.3 {
            return force;
        }
        let way = flat(vel) / speed;
        // Tripping, the leg that is caught behind keeps carrying some weight. Knocked back, a leg
        // gives way as a whole: only throwing less far would throw the body over.
        let keeps_up = if self.collisions.hit.is_some_and(|h| h.low) { KEEPS_UP } else { 0.0 };
        let most = self.collisions.knocked.dot(&way).max(0.0) + if keeps_up > 0.0 { FASTER } else { FASTER_BACK };
        let most = self.rig_mass() * ((most - speed) / 0.10).max(0.0);
        let thrust = force.dot(&way);
        if thrust <= most {
            return force;
        }
        let part = most / thrust;
        vector![force.x * part, force.y * part.max(keeps_up), force.z * part]
    }

    /// Hips lower than this above the floor (m) end the fight for balance. Nobody who is thrown back
    /// comes up again from a deep squat.
    pub(crate) fn lost_below(&self, usual: f32) -> f32 {
        if self.collisions.stunned > 0.0 { SQUAT } else { usual }
    }

    /// The floor that the body stands on, where `under` is the height of what is below it. Leaning
    /// over what it ran into, that is still the floor in front, until a foot gets up there.
    pub fn floor_stood_on(&self, under: f32) -> f32 {
        if !self.collisions.hit.is_some_and(|h| h.low) || self.collisions.since_hit > 1.5 {
            return under;
        }
        let soles = [0, 1].map(|i| {
            let p = self.sole(i);
            (p.y, self.sample_surface_y(p.x, p.y + 0.15, p.z, 2.0))
        });
        let stands = soles.iter().filter(|(y, floor)| y - floor < 0.12).map(|(_, floor)| *floor).reduce(f32::max);
        let floor = stands.unwrap_or(soles[0].1.min(soles[1].1));
        // (A knee gets down on anything lower than this.)
        if floor > under - 0.30 { under } else { floor }
    }

    /// How far past the stopping point a step lands, `usual` when nothing was hit.
    pub(crate) fn step_margin(&self, usual: f32) -> f32 {
        if self.collisions.stunned > 0.0 { PAST_STOP } else { usual }
    }

    /// A foot that hasn't found the floor by the end of its step (`late` in shares of the step)
    /// reaches down for it. Returns how much lower it aims (m).
    pub(crate) fn reaches_down(&self, late: f32) -> f32 {
        if self.collisions.stunned > 0.0 { REACHES_DOWN * (late / 0.3).clamp(0.0, 1.0) } else { 0.0 }
    }

    /// Knocked back a while ago, upright and slow, nobody goes on stepping to and fro.
    pub(crate) fn stands_after_all(&self, time: f32, upright: bool, spin: f32, speed: f32) -> bool {
        self.collisions.stunned > 0.0 && upright && time > STEADY_AFTER && spin < 1.5 && speed < STEADY_AT
            && (self.thrown_back() == 0.0 || self.collisions.since_knock > self.stays_low() - 0.1)
    }

    /// How much slower than before the hit the body is now (m/s).
    fn speed_lost(&self, vel: V) -> f32 {
        self.collisions.speed_before() - flat(vel).norm()
    }

    /// Steps that haven't slowed the body down by now won't: it goes over. Nor does anyone stay up who
    /// trips and then hits the thing with hips or chest.
    pub(crate) fn staggers_on(&self, vel: V) -> bool {
        let late = self.collisions.since_knock - STAGGERS_FOR - if self.collisions.catches_itself() { 1.0 } else { 0.0 };
        let struck = || {
            self.collisions.hit.is_some_and(|h| h.low && h.speed > TRIPS_FROM[1])
                && [BodyPart::Pelvis, BodyPart::Torso].into_iter().any(|p| self.touches_upright(p))
        };
        // Legs that were stopped dead at a sprint are too far behind to catch the body.
        let stopped = || self.collisions.since_knock < STOPS_WITHIN && self.speed_lost(vel) > STOPPED_DEAD;
        let held_fast = self.collisions.hit.is_some_and(|h| h.low && h.speed > SPRINTS && (h.change > HELD_FAST || stopped()));
        self.collisions.stunned > 0.0
            && (held_fast || late > 0.0 && flat(vel).norm() > (STAGGERS_AT - STAGGERS_LESS * late).max(0.4) || struck())
    }

    /// How hard the hit threw the body back, from 0 to 1.
    fn thrown_back(&self) -> f32 {
        if self.collisions.hit.is_none_or(|h| h.low) {
            return 0.0;
        }
        ((self.collisions.knocked.norm() - THROWN_BACK[0]) / (THROWN_BACK[1] - THROWN_BACK[0])).clamp(0.0, 1.0)
    }

    /// How long after a bump the knees stay bent (s).
    fn stays_low(&self) -> f32 {
        STAYS_LOW + STAYS_LONGER * self.thrown_back()
    }

    /// Way up for the trunk, and how much lower the hips go (m), while stepping back from a bump.
    /// Recorded people bend their knees and lean against the way they are thrown.
    pub(crate) fn leans_into_knock(&self, vel: V) -> (V, f32) {
        let c = &self.collisions;
        let speed = flat(vel).norm();
        if c.stunned <= 0.0 || c.hit.is_none_or(|h| h.low) || speed < 0.05 {
            return (Vector::y(), 0.0);
        }
        let much = ((speed - 0.05) / 0.95).clamp(0.0, 1.0) * (c.since_knock / 0.15).min(1.0);
        let hard = self.thrown_back();
        let rises = (self.stays_low() - c.since_knock) / (RISES_OVER - RISES_FASTER * hard);
        let low = (c.since_knock / 0.08).min(1.0) * rises.clamp(0.0, 1.0);
        let give = KNEES_GIVE + GIVES_MORE * hard * ((c.since_knock - FIRST_STEP) / 0.15).clamp(0.0, 1.0);
        let (leans, gives) = self.throw().map_or((LEANS_IN, 1.0), |t| (t.leans_in, t.gives));
        ((Vector::y() - flat(vel) / speed * (leans * much)).normalize(), gives * give * much.max(low))
    }

    /// With a leg caught by something low, the floor holds the body up from behind and tips it over:
    /// torque of this much support (N) through the soles about the center of mass.
    pub(crate) fn tipped_over_feet(&self, support: f32) -> V {
        if !self.collisions.tripping() {
            return V::zeros();
        }
        let (com, vel) = self.compute_com_state();
        let Some(way) = flat(vel).try_normalize(0.3) else { return V::zeros() };
        let behind = [BodyPart::LeftShin, BodyPart::RightShin]
            .map(|p| (com - self.rigid_body_set[self.part_handle(p)].center_of_mass().coords).dot(&way));
        let behind = behind[0].max(behind[1]).clamp(0.0, 0.40);
        let tip = (-way * behind).cross(&(Vector::y() * support));
        // Hips and back give, so the trunk tips only so fast.
        let axis = Vector::y().cross(&way);
        let spin = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].angvel().dot(&axis);
        let hard = self.collisions.hit.map_or(0.0, |h| (h.speed - TRIPS_FROM[0]) / (TRIPS_FROM[1] - TRIPS_FROM[0]));
        tip * (hard.clamp(0.0, 1.0) - spin / TIPS_AT).clamp(0.0, 1.0)
    }

    fn face_where_turned(&mut self, dt: f32) {
        let pelvis = self.rigid_body_set[self.part_handle(BodyPart::Pelvis)].position().rotation;
        let f = pelvis * -Vector::z();
        if f.x.hypot(f.z) > 0.5 {
            let gap = (-f.x).atan2(-f.z) - self.facing_yaw;
            let gap = gap.sin().atan2(gap.cos());
            self.facing_yaw += gap * (dt / 0.05).min(1.0);
        }
    }

    fn set_toes(&mut self, on: bool) {
        for h in self.rig.toes {
            if let Some(c) = self.collider_set.get_mut(h).filter(|c| c.is_enabled() != on) {
                c.set_enabled(on);
            }
        }
    }

    /// Bounce of everything but the legs, whose contacts are mostly with the floor.
    pub(crate) fn set_bounce(&mut self, bounce: f32) {
        for part in BodyPart::ALL.into_iter().filter(|p| !matches!(p, BodyPart::LeftShin | BodyPart::RightShin)) {
            if let Some(c) = self.collider_set.get_mut(self.rig.colliders[part as usize]) {
                c.set_restitution(bounce);
            }
        }
    }
}
