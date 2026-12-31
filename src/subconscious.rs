use serde::{Deserialize, Serialize};

use crate::physics::{BodyPart, LimbInput, PhysicsTelemetry};

/// Per-body-part subconscious dominance weights in `[0.0, 1.0]`.
///
/// Reflects human biomechanics: vestibular head-leveling and core standing balance are
/// strongly governed by the subconscious without requiring conscious player focus, whereas
/// limbs like arms have lower subconscious dominance so conscious player inputs respond
/// immediately and directly.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct SubconsciousWeights {
    /// Vestibular head-leveling & gaze stabilization (highest subconscious dominance)
    pub head: f32,
    /// Upright core balance & ground-contact stability
    pub pelvis: f32,
    /// Spine posture & athletic running lean
    pub torso: f32,
    /// Standing stance, landing cushion & coordinated gait stride
    pub legs: f32,
    /// Relaxed idle hang & opposite-arm running counter-swing (lowest — yields readily to conscious input)
    pub arms: f32,
}

impl Default for SubconsciousWeights {
    fn default() -> Self {
        Self {
            head: 0.92,
            pelvis: 0.85,
            torso: 0.72,
            legs: 0.65,
            arms: 0.42,
        }
    }
}

impl SubconsciousWeights {
    /// Base subconscious authority for any articulated body part.
    pub fn weight_for(&self, part: BodyPart) -> f32 {
        match part {
            BodyPart::Head => self.head,
            BodyPart::Pelvis => self.pelvis,
            BodyPart::Torso => self.torso,
            BodyPart::LeftThigh
            | BodyPart::LeftShin
            | BodyPart::RightThigh
            | BodyPart::RightShin => self.legs,
            BodyPart::LeftUpperArm
            | BodyPart::LeftForearm
            | BodyPart::RightUpperArm
            | BodyPart::RightForearm => self.arms,
        }
    }

    /// Blends a subconscious target angle with a conscious player target angle.
    ///
    /// When `conscious_demand == 0.0`, the subconscious has full control.
    /// When `conscious_demand > 0.0`, parts with lower subconscious weights yield much more
    /// readily to conscious intent, while parts with high subconscious weights (like the head's
    /// vestibular pitch/roll reflex) retain stabilizing postural authority.
    pub fn blend_angle(
        sub_weight: f32,
        sub_target: f32,
        conscious_target: f32,
        conscious_demand: f32,
        yield_sensitivity: f32,
    ) -> f32 {
        let demand = conscious_demand.clamp(0.0, 1.0);
        if demand <= 1e-4 {
            return sub_target;
        }
        // Higher subconscious weight resists casual drift; higher yield_sensitivity lets explicit
        // conscious commands (e.g. Q/E head turn or U/O arms) override cleanly when pressed.
        let sub_retain = (sub_weight * (1.0 - demand * yield_sensitivity)).clamp(0.0, 0.95);
        let conscious_share = (1.0 - sub_retain) * demand;
        let total = sub_retain + conscious_share;
        if total <= 1e-5 {
            sub_target
        } else {
            (sub_target * sub_retain + conscious_target * conscious_share) / total
        }
    }
}

/// Realistic human anatomical joint range-of-motion limits (radians) in Rapier's local
/// `ang_err = q_parent^-1 * q_child` convention (`+X` Right, `+Y` Up, `-Z` Forward):
/// - Positive `AngX` on upward segments (Spine, Neck): tilt back (arch / look up)
/// - Negative `AngX` on upward segments (Spine, Neck): tilt forward (bend / look down)
/// - Positive `AngX` on downward segments (Shoulders, Elbows, Hips, Knees): swing forward (elbow flex, high kick, arm raise)
/// - Negative `AngX` on downward segments: swing backward (knee flex, leg extension)
/// - Positive `AngY`: turn left (CCW from above); Negative `AngY`: turn right
/// - Positive `AngZ`: upward limbs lean left (`-X`), downward limbs swing right (`+X`)
#[derive(Debug, Clone, Copy)]
pub struct AnatomicalJointLimits {
    pub spine_x: [f32; 2],
    pub spine_y: [f32; 2],
    pub spine_z: [f32; 2],

    pub neck_x: [f32; 2],
    pub neck_y: [f32; 2],
    pub neck_z: [f32; 2],

    pub l_shoulder_x: [f32; 2],
    pub l_shoulder_y: [f32; 2],
    pub l_shoulder_z: [f32; 2],

    pub r_shoulder_x: [f32; 2],
    pub r_shoulder_y: [f32; 2],
    pub r_shoulder_z: [f32; 2],

    pub elbow_x: [f32; 2],

    pub l_hip_x: [f32; 2],
    pub l_hip_y: [f32; 2],
    pub l_hip_z: [f32; 2],

    pub r_hip_x: [f32; 2],
    pub r_hip_y: [f32; 2],
    pub r_hip_z: [f32; 2],

    pub knee_x: [f32; 2],
}

impl Default for AnatomicalJointLimits {
    fn default() -> Self {
        let deg = |d: f32| d.to_radians();
        Self {
            // Spine: forward bend -72 deg, back arch +35 deg, twist ±45 deg, side lean ±35 deg
            spine_x: [deg(-72.0), deg(35.0)],
            spine_y: [deg(-45.0), deg(45.0)],
            spine_z: [deg(-35.0), deg(35.0)],

            // Neck: look down -38 deg, look up +42 deg, head turn ±68 deg, ear tilt ±30 deg
            neck_x: [deg(-38.0), deg(42.0)],
            neck_y: [deg(-68.0), deg(68.0)],
            neck_z: [deg(-30.0), deg(30.0)],

            // Shoulders: back extension -50 deg, forward/overhead raise +165 deg
            l_shoulder_x: [deg(-50.0), deg(165.0)],
            l_shoulder_y: [deg(-60.0), deg(60.0)],
            l_shoulder_z: [deg(-150.0), deg(35.0)],

            r_shoulder_x: [deg(-50.0), deg(165.0)],
            r_shoulder_y: [deg(-60.0), deg(60.0)],
            r_shoulder_z: [deg(-35.0), deg(150.0)],

            // Elbows: forward flexion ONLY [0 deg straight .. +135 deg bent] (no backward hyperextension)
            elbow_x: [deg(0.0), deg(135.0)],

            // Hips: back extension -35 deg, forward high kick +120 deg, athletic abduction 60 deg
            l_hip_x: [deg(-35.0), deg(120.0)],
            l_hip_y: [deg(-35.0), deg(35.0)],
            l_hip_z: [deg(-60.0), deg(18.0)],

            r_hip_x: [deg(-35.0), deg(120.0)],
            r_hip_y: [deg(-35.0), deg(35.0)],
            r_hip_z: [deg(-18.0), deg(60.0)],

            // Knees: backward flexion ONLY [-138 deg bent .. 0 deg straight] (no forward hyperextension)
            knee_x: [deg(-138.0), deg(0.0)],
        }
    }
}

#[inline]
pub fn clamp_limit(val: f32, lim: [f32; 2]) -> f32 {
    val.clamp(lim[0], lim[1])
}

/// Desired per-joint motor targets (in radians, already clamped inside `AnatomicalJointLimits`)
/// plus pelvis/torso/head balance posture parameters produced by combining the Subconscious
/// auto-posturing layer with the player's Conscious `LimbInput`.
#[derive(Debug, Clone, Copy)]
pub struct CoordinatedPoseTargets {
    pub spine: [f32; 3],
    pub neck: [f32; 3],
    pub l_shoulder: [f32; 3],
    pub l_elbow_x: f32,
    pub r_shoulder: [f32; 3],
    pub r_elbow_x: f32,
    pub l_hip: [f32; 3],
    pub l_knee_x: f32,
    pub r_hip: [f32; 3],
    pub r_knee_x: f32,

    /// Target standing/running pelvis height above ground (meters)
    pub target_pelvis_height: f32,
    /// Target torso upright direction (unit vector in world space)
    pub target_torso_up: [f32; 3],
    /// Strength of world-space vestibular head-leveling reflex (0..1)
    pub head_vestibular_strength: f32,
    /// Effective active subconscious blend per group for telemetry/debugging
    pub active_subconscious_head: f32,
    pub active_subconscious_arms: f32,
}

/// Dynamic motion and environmental context consumed by the Subconscious auto-posturing layer.
#[derive(Debug, Clone, Copy)]
pub struct PoseContext {
    pub gait_phase: f32,
    /// Smoothly blended locomotion intensity `[0.0, 1.0]` (0 = idle, 0.45 = walk, 1.0 = sprint)
    pub run_blend: f32,
    /// Current torso forward/back pitch in heading frame (radians, negative = leaning forward)
    pub torso_pitch_local: f32,
    /// Current torso side roll in heading frame (radians, positive = leaning left)
    pub torso_roll_local: f32,
    /// Horizontal unit forward vector of the character's current facing heading
    pub heading_fwd: [f32; 3],
    /// Horizontal unit right vector of the character's current facing heading
    pub heading_right: [f32; 3],
    /// Signed yaw turning speed (rad/s, positive = turning left / CCW)
    pub turn_rate: f32,
    /// Smoothed bank into the current turn (rad, positive = turning left).
    pub turn_lean: f32,
    /// Deceleration / braking intensity `[0.0, 1.0]` when coming to a stop from speed
    pub braking: f32,
    /// Smooth landing shock-absorption crouch `[0.0, 1.0]` triggered on touchdown
    pub landing_crouch: f32,
    /// Counter-movement jump anticipation coil `[0.0, 1.0]` right before vertical push-off
    pub jump_prep: f32,
    /// Explosive full-body upward extension `[0.0, 1.0]` during toe-off launch
    pub jump_launch: f32,
    /// `[left, right]` leg draws back during the coil because it is about to be kicked
    pub kick_windup: [bool; 2],
    /// Proximity brace intensity `[0.0, 1.0]` when running directly into a wall/tall obstacle
    pub wall_brace: f32,
    /// Shoulder angle at which bracing hands meet the obstacle (rad)
    pub brace_reach: f32,
    /// And how far their elbows are bent (rad)
    pub brace_elbow: f32,
    /// True when airborne in a normal jump/drop (not actively twisting/flipping in a trick)
    pub airborne_neutral: bool,
    /// Hip pitch and knee of each leg that bring the feet to where a landing needs them.
    pub feet_reach: Option<[[f32; 2]; 2]>,
    /// Subtle continuous breathing phase (radians) for relaxed idle micro-motion
    pub breath_phase: f32,
    /// Explosive forward sprint-acceleration drive `[0.0, 1.0]` when bursting into speed
    pub accel_drive: f32,
    /// Active side-sweep Speed Vault shaping `[0.0, 1.0]` while vaulting over a crate/rail
    pub speed_vault: f32,
    /// Active tucked Parkour Safety Shoulder Roll shaping `[0.0, 1.0]` on cushioned roll landings
    pub parkour_roll: f32,
    /// Normalized progress `[0.0, 1.0]` through an active Parkour Safety Roll (`0.0` when inactive)
    pub parkour_roll_phase: f32,
    /// True while descending with Bend+Tuck into a physically valid (non-flipping) Parkour Safety Roll
    pub parkour_roll_prep: bool,
    /// Smoothly blended grounded tuck / crouch intensity `[0.0, 1.0]` when holding Shift on the ground
    pub ground_tuck: f32,
    /// Mocap reference joint targets at the current gait phase (issue #1). When present, the
    /// locomotion part of the leg and arm targets follows it instead of the sine gait.
    pub reference: Option<crate::mocap_reference::RefPose>,
    /// How much `reference` drives the gait `[0, 1]` (fades out at speeds the clip doesn't cover).
    pub reference_weight: f32,
    /// How settled the familiar motion is `[0, 1]` (`PostureAuthority::motor_share`): 0 in a
    /// run-up, 1 once standing, walking or jogging has gone on for a while.
    pub settled: f32,
    /// Active trick-landing posture `[0, 1]` (grounded touchdown absorption after a trick):
    /// bends spine forward and keeps eyes firmly looking down at the ground instead of head dangling.
    pub trick_landing: f32,
    /// Pre-touchdown airborne ground-spotting `[0, 1]`: pitches neck down toward the floor without
    /// altering trunk tilt before touchdown.
    pub trick_spot: f32,
    /// Running side-flip asymmetric arm set: `(dir, phase)` where `dir` is +1 (over right shoulder)
    /// or -1 (over left), `phase < 0` during quarter-turn block load, `phase > 0` during throw.
    pub side_flip_set: (f32, f32),
    /// Staged cartwheel pose phase: `0.0` = inactive, `0.01..0.45` = grounded lunge reaching lead
    /// hand down (zero foot slide), `0.45..1.0` = inverted V-split handstand, `-1.0..-0.01` =
    /// snap-down bringing legs together into two-foot punch/takeoff.
    pub cartwheel_phase: f32,
    /// Cartwheel wheeling side (`+1.0` = left hand first, `-1.0` = right hand first).
    pub cartwheel_roll_sign: f32,
    /// True when the active cartwheel was entered from a forward bend (`Bend + Plant`).
    pub cartwheel_from_bend: bool,
    /// True once the second hand has been put down during a forward-bend cartwheel, unlocking torso rotation.
    pub cartwheel_bend_turn_ready: bool,
    /// Wall-kick foot-plant & push-off phase: `0.0` = inactive, `0.01..1.0` = airborne approach /
    /// foot planted squarely on the wall (hands clear of wall), `-1.0..-0.01` = explosive leg
    /// extension pushing off the wall with opposite knee drive and double-uppercut arm throw.
    pub wall_kick_phase: f32,
}

impl Default for PoseContext {
    fn default() -> Self {
        Self {
            gait_phase: 0.0,
            run_blend: 0.0,
            torso_pitch_local: 0.0,
            torso_roll_local: 0.0,
            heading_fwd: [0.0, 0.0, -1.0],
            heading_right: [1.0, 0.0, 0.0],
            turn_rate: 0.0,
            turn_lean: 0.0,
            braking: 0.0,
            landing_crouch: 0.0,
            jump_prep: 0.0,
            jump_launch: 0.0,
            kick_windup: [false; 2],
            wall_brace: 0.0,
            brace_reach: 1.22,
            brace_elbow: 0.82,
            airborne_neutral: false,
            feet_reach: None,
            breath_phase: 0.0,
            accel_drive: 0.0,
            speed_vault: 0.0,
            parkour_roll: 0.0,
            parkour_roll_phase: 0.0,
            parkour_roll_prep: false,
            ground_tuck: 0.0,
            reference: None,
            reference_weight: 0.0,
            settled: 0.0,
            trick_landing: 0.0,
            trick_spot: 0.0,
            side_flip_set: (0.0, 0.0),
            cartwheel_phase: 0.0,
            cartwheel_roll_sign: 1.0,
            cartwheel_from_bend: false,
            cartwheel_bend_turn_ready: false,
            wall_kick_phase: 0.0,
        }
    }
}

/// Combines the character's subconscious auto-posturing with the player's conscious `LimbInput`.
///
/// Handles all movement & environment scenarios naturally in the character's local heading frame:
/// - Alive asymmetrical freerunning idle with subtle ribcage breathing and zero pelvis bounce
/// - Explosive sprint acceleration drive -> stylish walk vs. athletic sprint with crisp stride weight
/// - Counter-movement jump anticipation coil -> full-body upward extension -> airborne tuck -> cushion
/// - Authentic side-sweep Speed Vault & momentum-preserving Parkour Safety Shoulder Roll
/// - Athletic braking, turn banking, and subconscious wall hand-bracing (`wall_brace`)
/// - Per-body-part dominance blending whenever conscious limb controls are pressed
pub fn compute_coordinated_pose(
    weights: &SubconsciousWeights,
    limits: &AnatomicalJointLimits,
    input: &LimbInput,
    telem: &PhysicsTelemetry,
    ctx: &PoseContext,
) -> CoordinatedPoseTargets {
    let f = PoseFactors::from_context(input, telem, ctx);
    let spine = compute_spine_targets(weights, limits, input, telem, ctx, &f);
    let (neck, head_vestibular_strength, head_yaw_demand) =
        compute_neck_targets(weights, limits, input, telem, ctx, &f);
    let (l_shoulder, l_elbow_x, r_shoulder, r_elbow_x, effective_arm_demand) =
        compute_arm_targets(weights, limits, input, telem, ctx, &f);
    let (l_hip, l_knee_x, r_hip, r_knee_x) =
        compute_leg_targets(weights, limits, input, telem, ctx, &f);
    let (target_pelvis_height, target_torso_up) = compute_pelvis_targets(input, ctx, &f);

    CoordinatedPoseTargets {
        spine,
        neck,
        l_shoulder,
        l_elbow_x,
        r_shoulder,
        r_elbow_x,
        l_hip,
        l_knee_x,
        r_hip,
        r_knee_x,
        target_pelvis_height,
        target_torso_up,
        head_vestibular_strength,
        active_subconscious_head: weights.head * (1.0 - head_yaw_demand * 0.35),
        active_subconscious_arms: weights.arms * (1.0 - effective_arm_demand * 0.95),
    }
}

/// Shared clamped blend weights and phase flags derived once per pose evaluation and passed
/// to each body-region solver.
struct PoseFactors {
    rb: f32,
    walk_f: f32,
    sprint_f: f32,
    crouch: f32,
    jprep: f32,
    jlaunch: f32,
    brake: f32,
    brace: f32,
    svault: f32,
    proll: f32,
    proll_u: f32,
    gtuck: f32,
    tland: f32,
    cart_ph: f32,
    cart_snap: f32,
    wants_bend_down: bool,
    in_cartwheel_plant: bool,
    cart_from_bend: bool,
    bend_pre_turn: bool,
    idle_w: f32,
    breath: f32,
    ref_w: f32,
    stride_sin: f32,
    jog_lean: f32,
    run_lean: f32,
    air_tuck: bool,
    twist_tuck: bool,
    deep_bend_tuck: bool,
    prep_roll_air: bool,
    back_ball_tuck: bool,
    side_ball_tuck: bool,
    wk_plant: f32,
    wk_push: f32,
}

impl PoseFactors {
    fn from_context(input: &LimbInput, telem: &PhysicsTelemetry, ctx: &PoseContext) -> Self {
        let rb = ctx.run_blend.clamp(0.0, 1.0);
        // Stylish walk intensity (confident stride even at rb=0.45 -> walk_f=0.67) vs sprint boost (rb>0.40)
        let walk_f = rb.sqrt();
        let sprint_f = ((rb - 0.40) / 0.60).clamp(0.0, 1.0);
        let crouch = ctx.landing_crouch.clamp(0.0, 1.0);
        let jprep = ctx.jump_prep.clamp(0.0, 1.0);
        let jlaunch = ctx.jump_launch.clamp(0.0, 1.0);
        let brake = ctx.braking.clamp(0.0, 1.0);
        let brace = ctx.wall_brace.clamp(0.0, 1.0);
        let svault = ctx.speed_vault.clamp(0.0, 1.0);
        let proll = ctx.parkour_roll.clamp(0.0, 1.0);
        let proll_u = ctx.parkour_roll_phase.clamp(0.0, 1.0);
        let gtuck = ctx.ground_tuck.clamp(0.0, 1.0);
        let tland = ctx.trick_landing.clamp(0.0, 1.0);
        let cart_ph = ctx.cartwheel_phase;
        let cart_snap = if cart_ph < -0.02 { (-cart_ph).clamp(0.0, 1.0) } else { 0.0 };
        let wants_bend_down = input.wants_hand_plant();
        let in_cartwheel_plant = proll < 0.15
            && svault < 0.15
            && cart_snap < 0.05
            && ((cart_ph > 0.02)
                || wants_bend_down
                || (telem.hands_grounded && telem.torso_up_dot < 0.45 && !input.arm_tuck));
        let cart_from_bend = ctx.cartwheel_from_bend
            || (input.torso_pitch > 0.35 && input.torso_pitch > input.torso_roll.abs() * 0.9);
        let bend_pre_turn = cart_from_bend && !ctx.cartwheel_bend_turn_ready;
        let idle_w = (1.0 - rb)
            * (1.0 - crouch)
            * (1.0 - jprep)
            * (1.0 - proll)
            * (1.0 - svault)
            * (1.0 - gtuck)
            * (1.0 - tland);
        let breath = ctx.breath_phase.sin() * idle_w;
        // Mocap reference drives plain grounded locomotion only: not landings, jumps, vaults, rolls,
        // tucks, braking or airborne phases, which keep their own procedural shaping.
        let ref_w = if telem.feet_grounded && !ctx.airborne_neutral {
            ctx.reference_weight.clamp(0.0, 1.0)
                * walk_f
                * (1.0 - crouch)
                * (1.0 - jprep)
                * (1.0 - jlaunch)
                * (1.0 - svault)
                * (1.0 - proll)
                * (1.0 - gtuck)
                * (1.0 - brake)
                * (1.0 - tland)
        } else {
            0.0
        };
        let stride_sin = ctx.gait_phase.sin();
        // Runners lean the trunk forward with speed: about 11 deg at a slow jog and 13 deg at a jog
        // (pelvis tilt plus spine). The original sprint lean already covers faster running, so this
        // extra lean fades out above 3 m/s.
        let jog_lean = jog_lean_share(telem.speed_horiz)
            * ctx.settled.clamp(0.0, 1.0)
            * (1.0 - crouch)
            * (1.0 - gtuck);
        // On top of that, the faster the run the further the whole trunk pitches forward (Dec 24:
        // "lean way more when sprinting"): about 6 degrees more at a slow jog, 7 at a jog, 10 at a
        // run and 14 at a sprint, split between pelvis tilt and spine.
        let run_lean = run_lean_extra(telem.speed_horiz)
            * ctx.settled.clamp(0.0, 1.0)
            * (1.0 - crouch)
            * (1.0 - gtuck);

        let air_tuck = input.arm_tuck && !telem.feet_grounded && proll < 0.1 && svault < 0.1;
        let twist_tuck = air_tuck && input.head_turn.abs() > 0.1;
        let deep_bend_tuck = air_tuck && !twist_tuck && input.torso_pitch > 0.1;
        let prep_roll_air = deep_bend_tuck && ctx.parkour_roll_prep;
        let back_ball_tuck = air_tuck && !twist_tuck && input.torso_pitch < -0.1;
        let side_ball_tuck = air_tuck
            && !twist_tuck
            && !deep_bend_tuck
            && !back_ball_tuck
            && input.torso_roll.abs() > 0.2;

        let wk_ph = ctx.wall_kick_phase;
        let wk_plant = if wk_ph > 0.02 { wk_ph.clamp(0.0, 1.0) } else { 0.0 };
        let wk_push = if wk_ph < -0.02 { (-wk_ph).clamp(0.0, 1.0) } else { 0.0 };

        Self {
            rb,
            walk_f,
            sprint_f,
            crouch,
            jprep,
            jlaunch,
            brake,
            brace,
            svault,
            proll,
            proll_u,
            gtuck,
            tland,
            cart_ph,
            cart_snap,
            wants_bend_down,
            in_cartwheel_plant,
            cart_from_bend,
            bend_pre_turn,
            idle_w,
            breath,
            ref_w,
            stride_sin,
            jog_lean,
            run_lean,
            air_tuck,
            twist_tuck,
            deep_bend_tuck,
            prep_roll_air,
            back_ball_tuck,
            side_ball_tuck,
            wk_plant,
            wk_push,
        }
    }
}

/// Arms for a twist, gathered at the side that the head turns to (negative is left): that elbow goes back along the
/// flank with its hand at the chest, and the other arm comes across the chest until the hands meet there. Both stay as
/// close to the trunk as their thickness lets them. Left and right: shoulder and elbow.
pub(crate) fn arms_to_the_side(head_turn: f32) -> [[f32; 4]; 2] {
    let near = [-0.62, 0.02, -0.11, 2.50];
    let far = [1.67, 0.81, 1.57, 1.53];
    let mirrored = |[x, y, z, elbow]: [f32; 4]| [x, -y, -z, elbow];
    if head_turn <= 0.0 { [near, far] } else { [mirrored(far), mirrored(near)] }
}

/// Continuous outward shoulder `(y, z)` angles keeping elbows in front of the shoulders or
/// slightly outside the torso at every elevation `rx` (0 = hanging, π/2 = forward, π = overhead):
/// `side = -1.0` for left arm (-X outward), `+1.0` for right arm (+X outward).
#[inline]
fn outward_shoulder_yz(rx: f32, splay: f32, side: f32) -> (f32, f32) {
    (-side * splay * rx.sin(), side * splay * rx.cos())
}

/// 1. SPINE (Torso relative to Pelvis)
fn compute_spine_targets(
    weights: &SubconsciousWeights,
    limits: &AnatomicalJointLimits,
    input: &LimbInput,
    telem: &PhysicsTelemetry,
    ctx: &PoseContext,
    f: &PoseFactors,
) -> [f32; 3] {
    // Banking into a turn follows the turn's built-up lean (`turn_lean`), so a brief correction
    // or a thumbstick wobble hardly bends the trunk while a held, hard turn does. The spine
    // takes most of it and the pelvis the rest (below).
    let bank_z = (ctx.turn_lean * 1.15).clamp(-0.32, 0.32);
    // Relaxed upright walking posture easing naturally into athletic forward sprint lean (no chest-pull jerk)
    let gait_lean_x = -0.035 * f.walk_f - 0.115 * f.sprint_f;
    let roll_spine_unfold = ((f.proll_u - 0.70) / 0.28).clamp(0.0, 1.0);
    let roll_spine_unfold_s = roll_spine_unfold * roll_spine_unfold * (3.0 - 2.0 * roll_spine_unfold);
    let roll_spine_x = -1.25 + 1.10 * roll_spine_unfold_s;
    let base_spine_x = gait_lean_x - 0.075 * f.jog_lean - 0.45 * f.run_lean
        - 0.24 * f.crouch
        - 0.22 * f.gtuck
        - 0.34 * f.jprep
        + 0.16 * f.jlaunch
        + 0.20 * f.brake
        + 0.016 * f.breath;
    let sub_spine_x = (base_spine_x * (1.0 - f.proll) + roll_spine_x * f.proll)
        .min(if f.tland > 0.02 { -0.34 * f.tland } else { f32::INFINITY });
    // Expressive shoulder/hip counter-rotation during walk (~8 deg swagger) & sprint (~14 deg athletic drive)
    // During a safety roll, keep the spine dead-straight centered (zero yaw twist or crooked side lean!).
    let sub_spine_y = (-f.stride_sin * (0.14 * f.walk_f + 0.11 * f.sprint_f)
        + 0.045 * f.idle_w)
        * (1.0 - f.proll);
    let sub_spine_z = (f.stride_sin * (0.055 * f.walk_f + 0.030 * f.sprint_f)
        + bank_z
        + 0.025 * f.idle_w)
        * (1.0 - f.proll);

    let cart_invert_w = ((f.cart_ph - 0.12) / 0.35).clamp(0.0, 1.0);
    let standing_roll = f.rb < 0.25 && !f.cart_from_bend && input.torso_roll.abs() > 0.25;
    let con_spine_x = if f.in_cartwheel_plant {
        // Slightly hollow straight-body alignment so hips and legs stack vertically over or
        // slightly in front of the hands instead of arching backward behind the shoulders.
        let entry_x = if f.bend_pre_turn {
            -0.22
        } else if standing_roll || f.cart_from_bend {
            -0.16
        } else {
            -0.24
        };
        let hs_x = if f.cart_from_bend && !f.bend_pre_turn && telem.torso_up_dot > -0.75 {
            -0.42
        } else {
            -0.18
        };
        entry_x * (1.0 - cart_invert_w) + hs_x * cart_invert_w
    } else if f.cart_snap > 0.05 && f.cart_from_bend && !input.arm_tuck {
        // End of front cartwheel / round-off snap-down: hollow forward + lateral downward bend
        // so the torso clearly bends and aims both legs downward toward the ground, easing back
        // upright as the feet reach the floor for the explosive two-foot Cart-Full punch!
        let bend_w = crate::get_up::smootherstep((0.55 - telem.torso_up_dot) / 0.38);
        -0.44 * bend_w
    } else if input.torso_pitch >= 0.0 {
        -input.torso_pitch * 1.05
    } else {
        -input.torso_pitch * 0.55
    };
    let con_spine_z = if f.in_cartwheel_plant {
        if f.bend_pre_turn {
            // Stay squarely straight forward (no early sideways lean) until the second hand plants
            0.0
        } else {
            // Natural side-lunge dip on standing rolling entry, opening straight once inverted
            let entry_z = if standing_roll {
                -input.torso_roll * 0.48
            } else {
                ctx.cartwheel_roll_sign * 0.16
            };
            entry_z * (1.0 - cart_invert_w)
        }
    } else if f.cart_snap > 0.05 && f.cart_from_bend && !input.arm_tuck {
        // Bend torso laterally toward the ground side (-roll_sign) during sideways snap-down
        // so the hips & legs angle downward toward the concrete instead of flying flat!
        let bend_w = crate::get_up::smootherstep((0.55 - telem.torso_up_dot) / 0.38);
        -0.52 * bend_w * ctx.cartwheel_roll_sign
    } else {
        -input.torso_roll * 0.55
    };
    // Turning the head naturally recruits slight upper-spine follow-through on ground,
    // and lighter internal neck-dominant turn in mid-air (minimizing Newton's-3rd-Law hip counter-yaw).
    let con_spine_y = if (f.in_cartwheel_plant && !standing_roll)
        || (f.cart_snap > 0.05 && f.cart_from_bend && !input.arm_tuck)
    {
        if f.cart_from_bend {
            // Keep shoulders squarely aligned with pelvis so hips & torso turn together as one unit
            0.0
        } else {
            -ctx.cartwheel_roll_sign * 0.18 * (1.0 - cart_invert_w)
        }
    } else if telem.feet_grounded {
        -input.head_turn * 0.26
    } else {
        -input.head_turn * 0.14
    };

    // Balling up in the air rounds the back over the knees. A tight ball is what speeds a flip up,
    // so the tuck wins over a bend or arch that is still held. When tucking while bending (and not
    // turning the head to twist), curl even harder so the knees pull onto the chest and the head
    // tucks down between the knees.
    let sub_spine_x = if f.prep_roll_air {
        -0.92
    } else if f.deep_bend_tuck {
        -1.18
    } else if f.side_ball_tuck {
        -0.92
    } else if f.back_ball_tuck {
        -0.76
    } else if f.air_tuck {
        -0.34
    } else {
        sub_spine_x
    };
    let torso_pitch_demand =
        if f.proll > 0.1 || f.svault > 0.1 || f.deep_bend_tuck || f.side_ball_tuck || f.back_ball_tuck {
            0.0
        } else if f.in_cartwheel_plant || (f.cart_snap > 0.05 && f.cart_from_bend && !input.arm_tuck) {
            1.0
        } else if f.air_tuck {
            input.torso_pitch.abs() * 0.15
        } else {
            input.torso_pitch.abs()
        };
    let torso_roll_demand = if f.proll > 0.1 {
        0.0
    } else if f.in_cartwheel_plant || (f.cart_snap > 0.05 && f.cart_from_bend && !input.arm_tuck) {
        1.0
    } else {
        input.torso_roll.abs()
    };
    let torso_yaw_demand = if f.proll > 0.1 {
        0.0
    } else if (f.in_cartwheel_plant && !standing_roll)
        || (f.cart_snap > 0.05 && f.cart_from_bend && !input.arm_tuck)
    {
        0.85
    } else {
        input.head_turn.abs() * if telem.feet_grounded { 0.65 } else { 0.40 }
    };

    let spine_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.torso, sub_spine_x, con_spine_x, torso_pitch_demand, 0.92),
        limits.spine_x,
    );
    let spine_y = clamp_limit(
        SubconsciousWeights::blend_angle(weights.torso, sub_spine_y, con_spine_y, torso_yaw_demand, 0.85),
        limits.spine_y,
    );
    let spine_z = clamp_limit(
        SubconsciousWeights::blend_angle(weights.torso, sub_spine_z, con_spine_z, torso_roll_demand, 0.92),
        limits.spine_z,
    );
    [spine_x, spine_y, spine_z]
}

/// 2. NECK / HEAD (Highest subconscious dominance: vestibular head-up reflex!)
/// Returns `(neck_xyz, head_vestibular_strength, head_yaw_demand)`.
fn compute_neck_targets(
    weights: &SubconsciousWeights,
    limits: &AnatomicalJointLimits,
    input: &LimbInput,
    telem: &PhysicsTelemetry,
    ctx: &PoseContext,
    f: &PoseFactors,
) -> ([f32; 3], f32, f32) {
    let tgaze = f.tland.max(ctx.trick_spot.clamp(0.0, 1.0));
    let sub_neck_x = if f.proll > 0.08 {
        // Tuck chin firmly onto chest through entry & back-roll, then lift smoothly to look straight forward at exit!
        let look_fwd = ((f.proll_u - 0.68) / 0.24).clamp(0.0, 1.0);
        let look_s = look_fwd * look_fwd * (3.0 - 2.0 * look_fwd);
        clamp_limit(-0.66 * (1.0 - look_s) * f.proll, limits.neck_x)
    } else if f.deep_bend_tuck {
        // Bury chin deeply between the raised knees during hard forward bend-tuck
        clamp_limit(-0.64, limits.neck_x)
    } else if f.side_ball_tuck || f.back_ball_tuck {
        // Keep chin tucked compactly into the ball during side/back-flip tucks
        clamp_limit(-0.40, limits.neck_x)
    } else if f.in_cartwheel_plant {
        // Watch the concrete directly between the hands during cartwheel handstand
        let cart_gaze_w = ((f.cart_ph - 0.05) / 0.26).clamp(0.0, 1.0);
        clamp_limit(0.73 * cart_gaze_w, limits.neck_x)
    } else if f.cart_snap > 0.05 {
        // Keep watching the ground through the end of the cartwheel / snap-down: extend neck
        // while inverted (up < 0) and smoothly tuck chin downward as the torso rises past horizontal.
        let inv_w = crate::get_up::smootherstep((0.15 - telem.torso_up_dot) / 0.50);
        let up_w = crate::get_up::smootherstep((telem.torso_up_dot + 0.10) / 0.45)
            * crate::get_up::smootherstep((0.75 - telem.torso_up_dot) / 0.30);
        clamp_limit(0.68 * inv_w - 0.48 * up_w, limits.neck_x)
    } else if tgaze > 0.02 {
        // Spotting & landing a trick: eyes firmly on the ground, never dangling or looking at the sky!
        let level = clamp_limit(-ctx.torso_pitch_local * weights.head, limits.neck_x);
        clamp_limit(level * (1.0 - tgaze) + (-0.56) * tgaze, limits.neck_x)
    } else {
        clamp_limit(-ctx.torso_pitch_local * weights.head, limits.neck_x)
    };
    let sub_neck_z = if f.proll > 0.08 {
        // Keep head straight centered during the safety roll (no sideways tilt!)
        0.0
    } else if (f.air_tuck && !f.twist_tuck) || f.tland > 0.05 || f.in_cartwheel_plant || f.cart_snap > 0.05 {
        clamp_limit(
            -ctx.torso_roll_local
                * weights.head
                * (1.0 - f.tland)
                * if f.in_cartwheel_plant || f.cart_snap > 0.05 { 0.25 } else { 1.0 },
            limits.neck_z,
        )
    } else {
        clamp_limit(-ctx.torso_roll_local * weights.head, limits.neck_z)
    };
    // Look smoothly into turns + gentle idle head poise + look over leading shoulder during side-flip block
    let (sf_dir, sf_phase) = ctx.side_flip_set;
    let sf_look = if sf_dir != 0.0 && sf_phase < 0.0 {
        -sf_dir * 0.45 * (-sf_phase).clamp(0.0, 1.0)
    } else {
        0.0
    };
    let sub_neck_y = if (f.in_cartwheel_plant && f.cart_from_bend) || f.cart_snap > 0.05 {
        // Keep head aligned squarely with the turning torso (facing the right side of travel)
        0.0
    } else {
        clamp_limit(
            ((ctx.turn_lean * 0.9).clamp(-0.30, 0.30) - 0.04 * f.idle_w + sf_look) * (1.0 - f.proll),
            limits.neck_y,
        )
    };

    let head_yaw_demand = if f.proll > 0.08
        || (f.in_cartwheel_plant && f.cart_from_bend)
        || (f.cart_snap > 0.05 && telem.hands_grounded)
    {
        0.0
    } else {
        input.head_turn.abs()
    };
    let con_neck_y = -input.head_turn * 1.12;

    // External vestibular head-stabilization only acts while physically supported by ground/hands;
    // in free fall the head stabilizes solely via internal neck muscles (zero external torque!).
    // During trick landings, cartwheels, and safety rolls, suppress upward vestibular righting so
    // the neck muscles cleanly spot the floor between the hands.
    let head_vestibular_strength = if f.proll > 0.08 || f.in_cartwheel_plant || f.cart_snap > 0.05 {
        0.0
    } else if !telem.feet_grounded && !telem.hands_grounded {
        0.0
    } else if f.tland > 0.05 {
        weights.head * (1.0 - 0.90 * f.tland)
    } else if f.wants_bend_down {
        weights.head * 0.12
    } else {
        weights.head
    };

    let neck_x = clamp_limit(sub_neck_x, limits.neck_x);
    let neck_z = clamp_limit(sub_neck_z, limits.neck_z);
    let neck_y = clamp_limit(
        SubconsciousWeights::blend_angle(weights.head, sub_neck_y, con_neck_y, head_yaw_demand, 0.96),
        limits.neck_y,
    );
    ([neck_x, neck_y, neck_z], head_vestibular_strength, head_yaw_demand)
}

/// 3. ARMS (Lowest subconscious dominance: yields immediately to conscious U/O/Shift)
/// Returns `(l_shoulder, l_elbow_x, r_shoulder, r_elbow_x, effective_arm_demand)`.
fn compute_arm_targets(
    weights: &SubconsciousWeights,
    limits: &AnatomicalJointLimits,
    input: &LimbInput,
    telem: &PhysicsTelemetry,
    ctx: &PoseContext,
    f: &PoseFactors,
) -> ([f32; 3], f32, [f32; 3], f32, f32) {
    let l_arm_phase = ctx.gait_phase + std::f32::consts::PI;
    let r_arm_phase = ctx.gait_phase;
    let l_arm_s = l_arm_phase.sin();
    let r_arm_s = r_arm_phase.sin();

    // Stylish walk (~50 deg arc, relaxed elbows) opening smoothly into athletic sprint pump
    let arm_swing_amp = 0.56 * f.walk_f + 0.28 * f.sprint_f;
    let mut sub_l_sh_x = 0.07 * f.idle_w + (0.06 * f.walk_f + 0.16 * f.sprint_f + arm_swing_amp * l_arm_s);
    let mut sub_r_sh_x = 0.04 * f.idle_w + (0.06 * f.walk_f + 0.16 * f.sprint_f + arm_swing_amp * r_arm_s);
    let mut sub_l_sh_y = -0.15 * f.sprint_f * l_arm_s.max(0.0);
    let mut sub_r_sh_y = 0.15 * f.sprint_f * r_arm_s.max(0.0);
    // Keep resting/swinging arms comfortably clear of hips/thighs (zero forearm-vs-thigh clipping!)
    let mut sub_l_sh_z = -0.13 * f.idle_w - (0.14 + 0.06 * f.sprint_f) * f.walk_f - 0.015 * f.breath;
    let mut sub_r_sh_z = 0.11 * f.idle_w + (0.14 + 0.06 * f.sprint_f) * f.walk_f + 0.015 * f.breath;
    let mut sub_l_el_x =
        0.24 * f.idle_w + (0.36 * f.walk_f + 0.88 * f.sprint_f + 0.34 * f.sprint_f * l_arm_s.max(0.0));
    let mut sub_r_el_x =
        0.20 * f.idle_w + (0.36 * f.walk_f + 0.88 * f.sprint_f + 0.34 * f.sprint_f * r_arm_s.max(0.0));

    // Mocap reference: arms follow the recorded run in proportion to locomotion intensity.
    if let Some(r) = ctx.reference {
        let w = f.ref_w;
        let mix = |a: f32, b: f32| a * (1.0 - w) + b * w;
        sub_l_sh_x = mix(sub_l_sh_x, r.l_shoulder[0]);
        sub_l_sh_y = mix(sub_l_sh_y, r.l_shoulder[1]);
        sub_l_sh_z = mix(sub_l_sh_z, r.l_shoulder[2]);
        sub_r_sh_x = mix(sub_r_sh_x, r.r_shoulder[0]);
        sub_r_sh_y = mix(sub_r_sh_y, r.r_shoulder[1]);
        sub_r_sh_z = mix(sub_r_sh_z, r.r_shoulder[2]);
        sub_l_el_x = mix(sub_l_el_x, r.l_elbow_x);
        sub_r_el_x = mix(sub_r_el_x, r.r_elbow_x);
    }

    // Landing cushion & braking: spread arms forward/outward for athletic balance
    if f.crouch > 0.02 || f.brake > 0.05 {
        let bal = f.crouch.max(f.brake * 0.65);
        sub_l_sh_x = sub_l_sh_x * (1.0 - bal) + 0.56 * bal;
        sub_r_sh_x = sub_r_sh_x * (1.0 - bal) + 0.56 * bal;
        sub_l_sh_y *= 1.0 - bal;
        sub_r_sh_y *= 1.0 - bal;
        sub_l_sh_z -= 0.34 * bal;
        sub_r_sh_z += 0.34 * bal;
        sub_l_el_x = sub_l_el_x * (1.0 - bal) + 0.72 * bal;
        sub_r_el_x = sub_r_el_x * (1.0 - bal) + 0.72 * bal;
    }

    // Counter-movement Jump Preparation: swing BOTH arms crisply BACK behind hips to load momentum!
    if f.jprep > 0.01 {
        sub_l_sh_x = sub_l_sh_x * (1.0 - f.jprep) - 0.84 * f.jprep;
        sub_r_sh_x = sub_r_sh_x * (1.0 - f.jprep) - 0.84 * f.jprep;
        sub_l_sh_y *= 1.0 - f.jprep;
        sub_r_sh_y *= 1.0 - f.jprep;
        sub_l_sh_z = sub_l_sh_z * (1.0 - f.jprep) - 0.24 * f.jprep;
        sub_r_sh_z = sub_r_sh_z * (1.0 - f.jprep) + 0.24 * f.jprep;
        sub_l_el_x = sub_l_el_x * (1.0 - f.jprep) + 0.45 * f.jprep;
        sub_r_el_x = sub_r_el_x * (1.0 - f.jprep) + 0.45 * f.jprep;
    }

    // Explosive Jump Launch: whip BOTH arms forward and UP overhead right through toe-off,
    // keeping elbows cleanly in front of / slightly outside the shoulders (never pinched inward)!
    if f.jlaunch > 0.01 {
        let launch_x = 2.06;
        let real_launch = telem.feet_grounded || telem.pelvis_vel[1] > -0.5;
        let (ly, lz, ry, rz) = if real_launch {
            let (ly, lz) = outward_shoulder_yz(launch_x, 0.24, -1.0);
            let (ry, rz) = outward_shoulder_yz(launch_x, 0.24, 1.0);
            (ly, lz, ry, rz)
        } else {
            (0.0, -0.22, 0.0, 0.22)
        };
        sub_l_sh_x = sub_l_sh_x * (1.0 - f.jlaunch) + launch_x * f.jlaunch;
        sub_r_sh_x = sub_r_sh_x * (1.0 - f.jlaunch) + launch_x * f.jlaunch;
        sub_l_sh_y = sub_l_sh_y * (1.0 - f.jlaunch) + ly * f.jlaunch;
        sub_r_sh_y = sub_r_sh_y * (1.0 - f.jlaunch) + ry * f.jlaunch;
        sub_l_sh_z = sub_l_sh_z * (1.0 - f.jlaunch) + lz * f.jlaunch;
        sub_r_sh_z = sub_r_sh_z * (1.0 - f.jlaunch) + rz * f.jlaunch;
        sub_l_el_x = sub_l_el_x * (1.0 - f.jlaunch) + 0.34 * f.jlaunch;
        sub_r_el_x = sub_r_el_x * (1.0 - f.jlaunch) + 0.34 * f.jlaunch;
    }

    // Real Side Flip asymmetric arm set (quarter-turn block -> punch & throw):
    // During Gather (sf_phase < 0): leading arm reaches out-up toward travel direction, trailing arm loads low.
    // During Extend (sf_phase > 0): leading arm throws down/in toward leading hip/shin, trailing arm whips high up & over!
    let (sf_dir, sf_phase) = ctx.side_flip_set;
    if sf_dir != 0.0 && sf_phase.abs() > 0.02 {
        let w = sf_phase.abs().clamp(0.0, 1.0);
        let (lead_x, lead_z, lead_el, trail_x, trail_z, trail_el) = if sf_phase < 0.0 {
            (0.72, 1.12, 0.45, -0.45, 0.36, 0.65)
        } else {
            (0.22, 0.28, 1.10, 1.32, 1.12, 0.46)
        };
        let (tx_l, tz_l, te_l, tx_r, tz_r, te_r) = if sf_dir > 0.0 {
            // Flipping over RIGHT shoulder: right arm leads, left arm trails
            (trail_x, -trail_z, trail_el, lead_x, lead_z, lead_el)
        } else {
            // Flipping over LEFT shoulder: left arm leads, right arm trails
            (lead_x, -lead_z, lead_el, trail_x, trail_z, trail_el)
        };
        sub_l_sh_x = sub_l_sh_x * (1.0 - w) + tx_l * w;
        sub_r_sh_x = sub_r_sh_x * (1.0 - w) + tx_r * w;
        sub_l_sh_y *= 1.0 - w;
        sub_r_sh_y *= 1.0 - w;
        sub_l_sh_z = sub_l_sh_z * (1.0 - w) + tz_l * w;
        sub_r_sh_z = sub_r_sh_z * (1.0 - w) + tz_r * w;
        sub_l_el_x = sub_l_el_x * (1.0 - w) + te_l * w;
        sub_r_el_x = sub_r_el_x * (1.0 - w) + te_r * w;
    }

    // Parkour Forward Safety Roll (straight-forward, symmetric):
    // 1. Entry (proll_u < 0.24): reach both arms straight forward-overhead toward the ground.
    // 2. Middle (0.24..0.66): arms raised overhead, somewhat bent (~40 deg), palms planted firmly
    //    on the floor supporting the shoulders well above the tucked head.
    // 3. Exit (0.66..1.00): keep both arms raised cleanly next to the ears as the character rises
    //    looking straight forward!
    if f.proll > 0.02 {
        let mid_t = (f.proll_u / 0.16).clamp(0.0, 1.0);
        let mid_s = mid_t * mid_t * (3.0 - 2.0 * mid_t);
        // Keep arms straight while reaching toward the ground (u <= 0.12), then bend elbows
        // immediately on touchdown (0.12..0.26) to cushion smoothly onto the upper back!
        let cushion_t = ((f.proll_u - 0.12) / 0.14).clamp(0.0, 1.0);
        let cushion_s = 1.0 - (1.0 - cushion_t) * (1.0 - cushion_t);
        let exit_t = ((f.proll_u - 0.56) / 0.26).clamp(0.0, 1.0);
        let exit_s = exit_t * exit_t * (3.0 - 2.0 * exit_t);

        let mix = |a: f32, b: f32, t: f32| a + (b - a) * t;
        let sh_x = mix(mix(2.05, 2.66, mid_s), 2.76, exit_s);
        let splay = mix(mix(0.28, 0.32, mid_s), 0.22, exit_s);
        let el_x = mix(mix(0.10, 1.52, cushion_s), 0.20, exit_s);
        let (l_sy, l_sz) = outward_shoulder_yz(sh_x, splay, -1.0);
        let (r_sy, r_sz) = outward_shoulder_yz(sh_x, splay, 1.0);

        sub_l_sh_x = sub_l_sh_x * (1.0 - f.proll) + sh_x * f.proll;
        sub_r_sh_x = sub_r_sh_x * (1.0 - f.proll) + sh_x * f.proll;
        sub_l_sh_y = sub_l_sh_y * (1.0 - f.proll) + l_sy * f.proll;
        sub_r_sh_y = sub_r_sh_y * (1.0 - f.proll) + r_sy * f.proll;
        sub_l_sh_z = sub_l_sh_z * (1.0 - f.proll) + l_sz * f.proll;
        sub_r_sh_z = sub_r_sh_z * (1.0 - f.proll) + r_sz * f.proll;
        sub_l_el_x = sub_l_el_x * (1.0 - f.proll) + el_x * f.proll;
        sub_r_el_x = sub_r_el_x * (1.0 - f.proll) + el_x * f.proll;
    }

    // Neutral airborne jump / ledge drop: arms carry upward momentum on ascent, ease into apex & balance wide on descent
    if ctx.airborne_neutral && f.svault < 0.05 && f.proll < 0.05 {
        let vy = telem.pelvis_vel[1];
        if vy > 0.4 {
            let rise = ((vy - 0.4) / 3.2).clamp(0.0, 1.0);
            let sh_x = 1.25 + 0.65 * rise;
            let (ly, lz) = outward_shoulder_yz(sh_x, 0.26, -1.0);
            let (ry, rz) = outward_shoulder_yz(sh_x, 0.26, 1.0);
            sub_l_sh_x = sh_x;
            sub_r_sh_x = sh_x;
            sub_l_sh_y = ly;
            sub_r_sh_y = ry;
            sub_l_sh_z = lz;
            sub_r_sh_z = rz;
            sub_l_el_x = 0.48 - 0.10 * rise;
            sub_r_el_x = 0.48 - 0.10 * rise;
        } else {
            sub_l_sh_x = 0.52;
            sub_r_sh_x = 0.52;
            sub_l_sh_y = 0.0;
            sub_r_sh_y = 0.0;
            sub_l_sh_z = -0.36;
            sub_r_sh_z = 0.36;
            sub_l_el_x = 0.44;
            sub_r_el_x = 0.44;
        }
    }

    // Wall bracing: reach both hands clearly forward at chest height outside torso (zero chest clip!)
    if f.brace > 0.05 && f.wk_plant < 0.05 && f.wk_push < 0.05 {
        sub_l_sh_x = sub_l_sh_x * (1.0 - f.brace) + ctx.brace_reach * f.brace;
        sub_r_sh_x = sub_r_sh_x * (1.0 - f.brace) + ctx.brace_reach * f.brace;
        sub_l_sh_y *= 1.0 - f.brace;
        sub_r_sh_y *= 1.0 - f.brace;
        sub_l_sh_z = sub_l_sh_z * (1.0 - f.brace) - 0.22 * f.brace;
        sub_r_sh_z = sub_r_sh_z * (1.0 - f.brace) + 0.22 * f.brace;
        sub_l_el_x = sub_l_el_x * (1.0 - f.brace) + ctx.brace_elbow * f.brace;
        sub_r_el_x = sub_r_el_x * (1.0 - f.brace) + ctx.brace_elbow * f.brace;
    }

    // Wall-kick arm mechanics: keep hands completely OFF the wall (this is a foot wall-kick, NOT
    // a wall palm flip!). Hold arms back alongside the hips during approach/foot-plant so both
    // hands stay well clear of the wall, then pull elbows compactly upward on leg push-off!
    if f.wk_plant > 0.02 {
        let arm_w = (f.wk_plant * 2.2).clamp(0.0, 1.0);
        sub_l_sh_x = sub_l_sh_x * (1.0 - arm_w) + (-0.62) * arm_w;
        sub_r_sh_x = sub_r_sh_x * (1.0 - arm_w) + (-0.62) * arm_w;
        sub_l_sh_y *= 1.0 - arm_w;
        sub_r_sh_y *= 1.0 - arm_w;
        sub_l_sh_z = sub_l_sh_z * (1.0 - arm_w) - 0.14 * arm_w;
        sub_r_sh_z = sub_r_sh_z * (1.0 - arm_w) + 0.14 * arm_w;
        sub_l_el_x = sub_l_el_x * (1.0 - arm_w) + 0.38 * arm_w;
        sub_r_el_x = sub_r_el_x * (1.0 - arm_w) + 0.38 * arm_w;
    } else if f.wk_push > 0.02 {
        sub_l_sh_x = sub_l_sh_x * (1.0 - f.wk_push) + (-0.32) * f.wk_push;
        sub_r_sh_x = sub_r_sh_x * (1.0 - f.wk_push) + (-0.32) * f.wk_push;
        sub_l_sh_y *= 1.0 - f.wk_push;
        sub_r_sh_y *= 1.0 - f.wk_push;
        sub_l_sh_z = sub_l_sh_z * (1.0 - f.wk_push) - 0.20 * f.wk_push;
        sub_r_sh_z = sub_r_sh_z * (1.0 - f.wk_push) + 0.20 * f.wk_push;
        sub_l_el_x = sub_l_el_x * (1.0 - f.wk_push) + 1.15 * f.wk_push;
        sub_r_el_x = sub_r_el_x * (1.0 - f.wk_push) + 1.15 * f.wk_push;
    }

    let arm_demand = if f.proll > 0.01 || f.svault > 0.15 {
        0.0
    } else if input.arm_tuck {
        1.0
    } else {
        input.arm_raise.abs()
    };

    let (
        con_l_sh_x,
        con_l_sh_y,
        con_l_sh_z,
        con_l_el_x,
        con_r_sh_x,
        con_r_sh_y,
        con_r_sh_z,
        con_r_el_x,
    ) = if input.arm_tuck {
        // Keep elbows tucked cleanly along the sides of the torso (small shoulder pitch, outward
        // lateral abduction) rather than poking out in front of the body.
        // Turning the head takes both arms to that side. That tilts the body, and the tilt is what lets
        // a flip twist. Without it the arms stay even, hugging outside the knees/shins.
        if input.head_turn.abs() > 0.1 {
            let [l, r] = arms_to_the_side(input.head_turn);
            (l[0], l[1], l[2], l[3], r[0], r[1], r[2], r[3])
        } else if telem.feet_grounded {
            (0.20, -0.62, -0.34, 2.14, 0.04, 0.72, 0.30, 2.18)
        } else if f.prep_roll_air {
            // Descending into a Bend+Tuck Safety Roll: bring both hands symmetrically forward-down
            // ready to meet the concrete and protect the head on touchdown!
            let rx = 1.78;
            let (ly, lz) = outward_shoulder_yz(rx, 0.28, -1.0);
            let (ry, rz) = outward_shoulder_yz(rx, 0.28, 1.0);
            (rx, ly, lz, 0.14, rx, ry, rz, 0.14)
        } else if f.deep_bend_tuck {
            // Hard bend-tuck: elbows on the sides of the body, forearms outside the thighs hugging the shins
            (0.06, 0.06, -0.46, 2.04, 0.06, -0.06, 0.46, 2.04)
        } else {
            // General somersault tuck (backflip/sideflip): elbows on the sides, forearms hugging outside knees/shins
            (0.08, 0.04, -0.42, 2.06, 0.08, -0.04, 0.42, 2.06)
        }
    } else if f.cart_snap > 0.05 {
        // End of cartwheel / snap-down onto both feet:
        // - In front/bend cartwheel, keep the trailing push-off arm (right arm when roll_sign >= 0)
        //   raised overhead right above the ground through the end of the cartwheel while the lead
        //   arm lifts ahead, then bring both smoothly together for the two-foot punch.
        // - In side/roll cartwheel, preserve the crisp classic Cart-Full arm swing into the punch.
        let up_u = crate::get_up::smootherstep((telem.torso_up_dot - 0.65) / 0.30);
        if f.cart_from_bend {
            let bend_up_u = crate::get_up::smootherstep((telem.torso_up_dot - 0.65) / 0.30);
            let lead_rx = 1.98;
            let lead_el = 0.58;
            let trail_rx = 2.55 + (1.92 - 2.55) * bend_up_u;
            let trail_el = 0.22 + (0.46 - 0.22) * bend_up_u;
            let (l_rx, l_el, r_rx, r_el) = if ctx.cartwheel_roll_sign >= 0.0 {
                (lead_rx, lead_el, trail_rx, trail_el)
            } else {
                (trail_rx, trail_el, lead_rx, lead_el)
            };
            let (ly, lz) = outward_shoulder_yz(l_rx, 0.26, -1.0);
            let (ry, rz) = outward_shoulder_yz(r_rx, 0.26, 1.0);
            (l_rx, ly, lz, l_el, r_rx, ry, rz, r_el)
        } else {
            let rx = 0.85 + (2.05 - 0.85) * up_u;
            let el = 1.32 + (0.44 - 1.32) * up_u;
            let (ly, lz) = outward_shoulder_yz(rx, 0.26, -1.0);
            let (ry, rz) = outward_shoulder_yz(rx, 0.26, 1.0);
            (rx, ly, lz, el, rx, ry, rz, el)
        }
    } else if f.in_cartwheel_plant {
        // Keep each arm straight while reaching toward the floor; once a hand actually plants on
        // concrete, take a slight athletic elbow bend (~10-12 deg motor target, ~22-30 deg loaded).
        let invert_w = ((f.cart_ph - 0.15) / 0.35).clamp(0.0, 1.0);
        let l_clear = telem.left_hand_pos[1] - telem.ground_y;
        let r_clear = telem.right_hand_pos[1] - telem.ground_y;
        let l_plant_w = if telem.hands_grounded {
            crate::get_up::smootherstep((0.18 - l_clear) / 0.08)
        } else {
            0.0
        };
        let r_plant_w = if telem.hands_grounded {
            crate::get_up::smootherstep((0.18 - r_clear) / 0.08)
        } else {
            0.0
        };
        let l_bend = 0.02 + (0.14 + 0.05 * invert_w) * l_plant_w;
        let r_bend = 0.02 + (0.14 + 0.05 * invert_w) * r_plant_w;
        if f.bend_pre_turn {
            // Forward-bending cartwheel before 2nd hand touches down: lead arm reaches straight
            // down closer in front of the body to plant first, while trailing arm sweeps OUTWARD
            // around its own side of the body (never crossing across the chest or head!) overhead!
            let lead_x = 2.26 + 0.42 * invert_w;
            let trail_x = 2.86 + 0.04 * invert_w;
            let lead_splay = 0.14;
            let trail_splay = 0.42 * (1.0 - 0.50 * invert_w);
            if ctx.cartwheel_roll_sign >= 0.0 {
                let (ly, lz) = outward_shoulder_yz(lead_x, lead_splay, -1.0);
                let (ry, rz) = outward_shoulder_yz(trail_x, trail_splay, 1.0);
                (lead_x, ly, lz, l_bend, trail_x, ry, rz, r_bend)
            } else {
                let (ly, lz) = outward_shoulder_yz(trail_x, trail_splay, -1.0);
                let (ry, rz) = outward_shoulder_yz(lead_x, lead_splay, 1.0);
                (trail_x, ly, lz, l_bend, lead_x, ry, rz, r_bend)
            }
        } else {
            // Side cartwheel & inverted handstand: sequential overhead reach (~141-162 deg)
            let lead_x = 2.78 + 0.05 * invert_w;
            let trail_x = 2.46 + 0.37 * invert_w;
            let splay = 0.15;
            if ctx.cartwheel_roll_sign >= 0.0 {
                (lead_x, 0.0, splay, l_bend, trail_x, 0.0, -splay, r_bend)
            } else {
                (trail_x, 0.0, splay, l_bend, lead_x, 0.0, -splay, r_bend)
            }
        }
    } else if input.arm_raise > 0.1 {
        let lift = input.arm_raise * 2.48;
        if input.kick_left || input.kick_right || input.head_turn.abs() > 0.25 {
            // Asymmetric kick/twist launch (e.g. Corkscrew): preserve tight rotational inertia
            // while keeping continuous outward Z clearance at every angle.
            let outward_z = -0.26 * lift.cos();
            (lift, 0.0, outward_z, 0.18, lift, 0.0, -outward_z, 0.18)
        } else {
            // Continuous outward splay at every angle from hanging through forward to overhead:
            // elbows stay in front of / slightly outside the shoulders (zero inward pinching!).
            let (ly, lz) = outward_shoulder_yz(lift, 0.28, -1.0);
            let (ry, rz) = outward_shoulder_yz(lift, 0.28, 1.0);
            (lift, ly, lz, 0.18, lift, ry, rz, 0.18)
        }
    } else if input.arm_raise < -0.1 {
        (1.48, 0.0, -0.26, 0.16, 1.48, 0.0, 0.26, 0.16)
    } else {
        (sub_l_sh_x, sub_l_sh_y, sub_l_sh_z, sub_l_el_x, sub_r_sh_x, sub_r_sh_y, sub_r_sh_z, sub_r_el_x)
    };

    let effective_arm_demand = if f.in_cartwheel_plant || f.cart_snap > 0.05 { 1.0 } else { arm_demand };
    let l_sh_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_l_sh_x, con_l_sh_x, effective_arm_demand, 0.98),
        limits.l_shoulder_x,
    );
    let l_sh_y = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_l_sh_y, con_l_sh_y, effective_arm_demand, 0.98),
        limits.l_shoulder_y,
    );
    let l_sh_z = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_l_sh_z, con_l_sh_z, effective_arm_demand, 0.98),
        limits.l_shoulder_z,
    );
    let l_el_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_l_el_x, con_l_el_x, effective_arm_demand, 0.98),
        limits.elbow_x,
    );
    let r_sh_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_r_sh_x, con_r_sh_x, effective_arm_demand, 0.98),
        limits.r_shoulder_x,
    );
    let r_sh_y = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_r_sh_y, con_r_sh_y, effective_arm_demand, 0.98),
        limits.r_shoulder_y,
    );
    let r_sh_z = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_r_sh_z, con_r_sh_z, effective_arm_demand, 0.98),
        limits.r_shoulder_z,
    );
    let r_el_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_r_el_x, con_r_el_x, effective_arm_demand, 0.98),
        limits.elbow_x,
    );
    ([l_sh_x, l_sh_y, l_sh_z], l_el_x, [r_sh_x, r_sh_y, r_sh_z], r_el_x, effective_arm_demand)
}

/// 4. LEGS (Asymmetrical idle, stylish walk/sprint, jump coil, speed vault, roll & tricks)
/// Returns `(l_hip, l_knee_x, r_hip, r_knee_x)`.
fn compute_leg_targets(
    weights: &SubconsciousWeights,
    limits: &AnatomicalJointLimits,
    input: &LimbInput,
    telem: &PhysicsTelemetry,
    ctx: &PoseContext,
    f: &PoseFactors,
) -> ([f32; 3], f32, [f32; 3], f32) {
    let l_leg_phase = ctx.gait_phase;
    let r_leg_phase = ctx.gait_phase + std::f32::consts::PI;

    let leg_stride = |phase: f32, hip_idle: f32, knee_idle: f32| -> (f32, f32) {
        let s = phase.sin();
        let c = phase.cos();
        // True human running/walking biomechanics:
        // - c > 0 (d(hip)/dt > 0): SWING RECOVERY -> fold heel high toward glute (~85-103 deg)!
        // - s > 0, c ~ 0: FRONT FOOT STRIKE -> extend smoothly to ~20 deg ready to strike concrete!
        // - c < 0 (d(hip)/dt < 0): STANCE PUSH-OFF -> gentle ~22 deg weight-bearing bend, extending into toe-off!
        let fwd_amp = 0.72 + 0.30 * f.sprint_f;
        let back_amp = 0.52 + 0.22 * f.sprint_f;
        let hip_run = if s >= 0.0 { s * fwd_amp } else { s * back_amp };
        let swing_fold = c.max(0.0) * (1.02 + 0.76 * f.sprint_f);
        let stance_cushion = (-c).max(0.0) * (0.34 + 0.22 * f.sprint_f);
        let reach_bend = s.max(0.0) * (0.16 + 0.12 * f.sprint_f);
        let knee_run = -(0.14 + swing_fold + stance_cushion + reach_bend).min(1.85);

        (
            hip_idle * (1.0 - f.walk_f) + hip_run * f.walk_f,
            knee_idle * (1.0 - f.walk_f) + knee_run * f.walk_f,
        )
    };

    // Subtle asymmetrical freerunning ready stance + natural stance-leg hip tracking under center of mass
    let (mut sub_l_hip_x, mut sub_l_knee_x) = leg_stride(l_leg_phase, 0.08, -0.13);
    let (mut sub_r_hip_x, mut sub_r_knee_x) = leg_stride(r_leg_phase, 0.02, -0.07);
    let mut sub_l_hip_z = -0.05 + f.stride_sin * 0.03 * f.walk_f;
    let mut sub_r_hip_z = 0.05 + f.stride_sin * 0.03 * f.walk_f;
    let (mut sub_l_hip_y, mut sub_r_hip_y) = (0.0_f32, 0.0_f32);
    // Mocap reference: legs follow the recorded run in proportion to locomotion intensity.
    if let Some(r) = ctx.reference {
        let w = f.ref_w;
        let mix = |a: f32, b: f32| a * (1.0 - w) + b * w;
        sub_l_hip_x = mix(sub_l_hip_x, r.l_hip[0]);
        sub_l_hip_y = r.l_hip[1] * w;
        sub_l_hip_z = mix(sub_l_hip_z, r.l_hip[2]);
        sub_l_knee_x = mix(sub_l_knee_x, r.l_knee_x);
        sub_r_hip_x = mix(sub_r_hip_x, r.r_hip[0]);
        sub_r_hip_y = r.r_hip[1] * w;
        sub_r_hip_z = mix(sub_r_hip_z, r.r_hip[2]);
        sub_r_knee_x = mix(sub_r_knee_x, r.r_knee_x);
    }

    // Wall-bracing staggered stance when planted against a wall (stops running in place!)
    if f.brace > 0.25 && f.rb < 0.25 {
        let w = ((f.brace - 0.25) / 0.75).clamp(0.0, 1.0);
        sub_l_hip_x = sub_l_hip_x * (1.0 - w) + 0.22 * w;
        sub_l_knee_x = sub_l_knee_x * (1.0 - w) - 0.34 * w;
        sub_r_hip_x = sub_r_hip_x * (1.0 - w) - 0.18 * w;
        sub_r_knee_x = sub_r_knee_x * (1.0 - w) - 0.16 * w;
    }

    // Landing shock absorption & athletic braking bend knees & hips cleanly
    if f.crouch > 0.02 || f.brake > 0.08 {
        let bend = f.crouch.max(f.brake * 0.42);
        sub_l_hip_x = sub_l_hip_x * (1.0 - bend) + 0.58 * bend;
        sub_r_hip_x = sub_r_hip_x * (1.0 - bend) + 0.58 * bend;
        sub_l_knee_x = sub_l_knee_x * (1.0 - bend) - 0.98 * bend;
        sub_r_knee_x = sub_r_knee_x * (1.0 - bend) - 0.98 * bend;
        sub_l_hip_z -= 0.05 * bend;
        sub_r_hip_z += 0.05 * bend;
    }

    // Counter-movement Jump Preparation: crisp deep athletic knee & hip coil before explosive takeoff!
    if f.jprep > 0.01 {
        // A leg about to be kicked draws back first, so it has a swing to give.
        let coil = |windup: bool| if windup { (-0.45, -0.95) } else { (0.80, -1.18) };
        let (l_hip, l_knee) = coil(ctx.kick_windup[0]);
        let (r_hip, r_knee) = coil(ctx.kick_windup[1]);
        sub_l_hip_x = sub_l_hip_x * (1.0 - f.jprep) + l_hip * f.jprep;
        sub_r_hip_x = sub_r_hip_x * (1.0 - f.jprep) + r_hip * f.jprep;
        sub_l_knee_x = sub_l_knee_x * (1.0 - f.jprep) + l_knee * f.jprep;
        sub_r_knee_x = sub_r_knee_x * (1.0 - f.jprep) + r_knee * f.jprep;
        sub_l_hip_z -= 0.06 * f.jprep;
        sub_r_hip_z += 0.06 * f.jprep;
    }

    // Explosive Jump Launch: full athletic leg extension through toe-off!
    if f.jlaunch > 0.01 {
        sub_l_hip_x = sub_l_hip_x * (1.0 - f.jlaunch) - 0.08 * f.jlaunch;
        sub_r_hip_x = sub_r_hip_x * (1.0 - f.jlaunch) - 0.08 * f.jlaunch;
        sub_l_knee_x = sub_l_knee_x * (1.0 - f.jlaunch) - 0.10 * f.jlaunch;
        sub_r_knee_x = sub_r_knee_x * (1.0 - f.jlaunch) - 0.10 * f.jlaunch;
    }

    // Parkour Forward Safety Roll: deep tight tucked ball (hips +116 deg, knees -136 deg,
    // outward hip_y clearance for zero chest-thigh clip!), unfolding cleanly onto both feet!
    let mut roll_l_hip_y = 0.0_f32;
    let mut roll_r_hip_y = 0.0_f32;
    if f.proll > 0.02 {
        let unfold = ((f.proll_u - 0.66) / 0.30).clamp(0.0, 1.0);
        let u_s = unfold * unfold * (3.0 - 2.0 * unfold);
        let mix = |a: f32, b: f32, t: f32| a + (b - a) * t;
        let hx = mix(2.06, 0.58, u_s);
        let kx = mix(-2.38, -0.74, u_s);
        let hz = mix(0.0, 0.06, u_s);
        let spread_y = mix(0.36, 0.0, u_s);

        sub_l_hip_x = sub_l_hip_x * (1.0 - f.proll) + hx * f.proll;
        sub_r_hip_x = sub_r_hip_x * (1.0 - f.proll) + hx * f.proll;
        sub_l_knee_x = sub_l_knee_x * (1.0 - f.proll) + kx * f.proll;
        sub_r_knee_x = sub_r_knee_x * (1.0 - f.proll) + kx * f.proll;
        sub_l_hip_z = sub_l_hip_z * (1.0 - f.proll) - hz * f.proll;
        sub_r_hip_z = sub_r_hip_z * (1.0 - f.proll) + hz * f.proll;
        roll_l_hip_y = spread_y * f.proll;
        roll_r_hip_y = -spread_y * f.proll;
    }

    // Neutral airborne jump / landing-ready descent
    if ctx.airborne_neutral && f.svault < 0.05 && f.proll < 0.05 {
        let vy = telem.pelvis_vel[1];
        if vy > -0.6 {
            sub_l_hip_x = 0.68;
            sub_r_hip_x = 0.42;
            sub_l_knee_x = -0.98;
            sub_r_knee_x = -0.70;
        } else {
            // The feet go where the landing needs them.
            let [l, r] = ctx.feet_reach.unwrap_or([[0.24, -0.34], [0.18, -0.28]]);
            [sub_l_hip_x, sub_l_knee_x] = l;
            [sub_r_hip_x, sub_r_knee_x] = r;
        }
    }

    // Wall-kick foot plant & leg push-off:
    // - Approach (wk_plant ~ 0.45): moderate knee lift (avoids mid-air forward pelvis pitch recoil).
    // - Plant (wk_plant = 1.0): extend right foot squarely onto the vertical wall at hip height!
    // - Push-off (wk_push > 0): straighten right leg off the wall while driving left knee upward!
    if !telem.feet_grounded && f.wk_plant > 0.02 {
        let plant_full = ((f.wk_plant - 0.50) / 0.50).clamp(0.0, 1.0);
        let approach = (f.wk_plant / 0.50).clamp(0.0, 1.0);
        let r_hip_t = 1.08 * (1.0 - plant_full) + 1.58 * plant_full;
        let r_knee_t = -0.78 * (1.0 - plant_full) + (-0.30) * plant_full;
        let l_hip_t = 0.20 * (1.0 - plant_full) + 0.72 * plant_full;
        let l_knee_t = -0.68 * (1.0 - plant_full) + (-1.35) * plant_full;
        sub_r_hip_x = sub_r_hip_x * (1.0 - approach) + r_hip_t * approach;
        sub_r_hip_y *= 1.0 - approach;
        sub_r_hip_z = sub_r_hip_z * (1.0 - approach) + 0.04 * approach;
        sub_r_knee_x = sub_r_knee_x * (1.0 - approach) + r_knee_t * approach;
        sub_l_hip_x = sub_l_hip_x * (1.0 - approach) + l_hip_t * approach;
        sub_l_hip_y *= 1.0 - approach;
        sub_l_hip_z = sub_l_hip_z * (1.0 - approach) + (-0.06) * approach;
        sub_l_knee_x = sub_l_knee_x * (1.0 - approach) + l_knee_t * approach;
    } else if !telem.feet_grounded && f.wk_push > 0.02 {
        sub_r_hip_x = sub_r_hip_x * (1.0 - f.wk_push) + 1.25 * f.wk_push;
        sub_r_hip_y *= 1.0 - f.wk_push;
        sub_r_hip_z = sub_r_hip_z * (1.0 - f.wk_push) + 0.04 * f.wk_push;
        sub_r_knee_x = sub_r_knee_x * (1.0 - f.wk_push) + (-0.05) * f.wk_push;
        sub_l_hip_x = sub_l_hip_x * (1.0 - f.wk_push) + 1.85 * f.wk_push;
        sub_l_hip_y *= 1.0 - f.wk_push;
        sub_l_hip_z = sub_l_hip_z * (1.0 - f.wk_push) + (-0.08) * f.wk_push;
        sub_l_knee_x = sub_l_knee_x * (1.0 - f.wk_push) + (-1.95) * f.wk_push;
    }

    let l_leg_demand = if f.proll > 0.08 || f.svault > 0.15 {
        0.0
    } else if input.kick_left || input.arm_tuck || f.in_cartwheel_plant || f.cart_snap > 0.05 {
        1.0
    } else {
        0.0
    };
    let r_leg_demand = if f.proll > 0.08 || f.svault > 0.15 {
        0.0
    } else if input.kick_right || input.arm_tuck || f.in_cartwheel_plant || f.cart_snap > 0.05 {
        1.0
    } else {
        0.0
    };

    // Grounded crouch-walk stride modulation when holding Shift + WASD on the ground
    let ground_tuck_leg = |phase: f32, hip_z: f32| -> (f32, f32, f32) {
        let s = phase.sin();
        let c = phase.cos();
        let hip_x = 1.02 + 0.24 * s * f.walk_f;
        let knee_x = -1.56 - 0.16 * c.max(0.0) * f.walk_f;
        (hip_x, hip_z, knee_x)
    };

    // Crossed arms need some room above the knees. When tucking while bending (no head turn),
    // pull knees all the way up to the chest with a shoulder-width cowboy-tuck opening so the
    // head can tuck down between the knees cleanly without self-collision.
    // Note: above 90 deg hip flexion (cos(hip_x) < 0), hip_z flips inward/outward, so outward
    // knee spread uses hip_y (+Y on left -> -X outward, -Y on right -> +X outward)!
    let (air_tuck_hip, air_tuck_hip_y, air_tuck_hip_z, air_tuck_knee) = if input.head_turn.abs() > 0.1 {
        (1.42, 0.06, -0.04, -2.25)
    } else if f.prep_roll_air {
        // Descending with Bend+Tuck to prepare a Safety Roll: landing-ready bent knees (~50 deg)
        // with feet clearly below the pelvis so feet catch impact before folding into the tight ball.
        (0.62, 0.08, -0.05, -0.88)
    } else if f.deep_bend_tuck {
        (2.08, 0.34, 0.0, -2.39)
    } else if f.side_ball_tuck {
        (2.00, 0.24, 0.0, -2.35)
    } else if f.back_ball_tuck {
        (1.88, 0.22, 0.0, -2.34)
    } else {
        (1.66, 0.0, -0.05, -2.28)
    };

    // Cartwheel leg staging: smoothly blend from grounded lunge into wide gymnastic V-split
    // (~88 deg) as the body inverts, and smoothly back as it exits upright (zero 1-frame leg snaps!).
    let cart_v = if f.in_cartwheel_plant {
        crate::get_up::smootherstep((0.72 - telem.torso_up_dot) / 0.55)
    } else {
        0.0
    };
    let min_foot_clear = telem.left_foot_pos[1].min(telem.right_foot_pos[1]) - telem.ground_y;
    let snap_land_u = crate::get_up::smootherstep((0.28 - min_foot_clear) / 0.22);
    let run_entry_u = crate::get_up::smootherstep((telem.speed_horiz - 1.0) / 0.9);
    // During front/bend cartwheel snap-down: keep staggered cartwheel split briefly while inverted
    // at apex (right leg in front, left leg behind), then close and angle BOTH legs downward
    // toward the ground side (+hip_z * roll_sign) before cushioning into the two-foot punch!
    let snap_close_u = if f.cart_from_bend {
        crate::get_up::smootherstep((telem.torso_up_dot - (-0.97)) / 0.36)
    } else {
        1.0
    };
    let snap_pike_u = if f.cart_from_bend {
        crate::get_up::smootherstep((telem.torso_up_dot - (-0.88)) / 0.40)
            * crate::get_up::smootherstep((0.56 - telem.torso_up_dot) / 0.34)
    } else {
        0.0
    };
    let bend_theta = telem.torso_up_dot.clamp(-1.0, 1.0).acos();
    let bend_inv_late = crate::get_up::smootherstep((-telem.torso_up_dot - 0.25) / 0.45);
    let (con_l_hip_x, con_l_hip_y, con_l_hip_z, con_l_knee_x) = if f.cart_snap > 0.05 && !input.arm_tuck {
        let air_hx = if f.cart_from_bend { 0.22 + 0.34 * snap_pike_u } else { 0.14 };
        let air_kx = if f.cart_from_bend { -0.14 } else { -0.18 };
        let hx = air_hx + (0.42 - air_hx) * snap_land_u;
        let kx = air_kx + (-0.64 - air_kx) * snap_land_u;
        let hz = if f.cart_from_bend {
            let air_hz = if ctx.cartwheel_roll_sign >= 0.0 {
                -0.52 * (1.0 - snap_close_u) + 0.22 * snap_close_u
            } else {
                -0.56 * (1.0 - snap_close_u) + (-0.26) * snap_close_u
            };
            air_hz + (-0.09 - air_hz) * snap_land_u
        } else {
            -0.09
        };
        (hx, 0.0, hz, kx)
    } else if f.in_cartwheel_plant {
        // Running cartwheel enters through a sagittal hurdle-lunge before turning sideways;
        // standing roll/bend plant stays in the coronal plane so planted soles never scissor-slide.
        // In front/bending cartwheel entry (`bend_pre_turn`), the lead push-off leg hinges vertical
        // (`hx ≈ bend_theta`) so its foot stays planted and takes off LATER, while the trailing leg
        // kicks straight back & HIGH UP first (`hx = -0.60`)!
        let lead_left = ctx.cartwheel_roll_sign >= 0.0;
        let (stand_hx, stand_hz, stand_kx) = if lead_left { (0.10, -0.22, -0.20) } else { (0.04, -0.34, -0.12) };
        let (run_hx, run_hz, run_kx) = if lead_left { (0.46, -0.16, -0.44) } else { (-0.22, -0.22, -0.14) };
        let lunge_hx = stand_hx + (run_hx - stand_hx) * run_entry_u;
        let lunge_hz = stand_hz + (run_hz - stand_hz) * run_entry_u;
        let lunge_kx = stand_kx + (run_kx - stand_kx) * run_entry_u;
        if f.bend_pre_turn {
            let (hx, hz, kx) = if lead_left {
                ((bend_theta * 0.68).clamp(0.20, 0.96) * (1.0 - 0.55 * bend_inv_late), -0.14, -0.08)
            } else {
                (-0.60, -0.14, -0.04)
            };
            (hx, 0.0, hz, kx)
        } else {
            let whip = 0.30;
            (
                lunge_hx * (1.0 - cart_v) + whip * cart_v,
                0.0,
                lunge_hz * (1.0 - cart_v) + (-0.79) * cart_v,
                lunge_kx * (1.0 - cart_v) + (-0.08) * cart_v,
            )
        }
    } else if input.kick_left {
        (1.66, 0.0, -0.26, -0.18)
    } else if input.arm_tuck {
        if telem.feet_grounded {
            let (hx, hz, kx) = ground_tuck_leg(l_leg_phase, -0.10);
            (hx, 0.0, hz, kx)
        } else {
            // Honest tight airborne tuck — NEVER untucks when turning head (Q/E)!
            (air_tuck_hip, air_tuck_hip_y, air_tuck_hip_z, air_tuck_knee)
        }
    } else {
        (sub_l_hip_x, 0.0, sub_l_hip_z, sub_l_knee_x)
    };

    let (con_r_hip_x, con_r_hip_y, con_r_hip_z, con_r_knee_x) = if f.cart_snap > 0.05 && !input.arm_tuck {
        let air_hx = if f.cart_from_bend { 0.22 + 0.34 * snap_pike_u } else { 0.14 };
        let air_kx = if f.cart_from_bend { -0.14 } else { -0.18 };
        let hx = air_hx + (0.42 - air_hx) * snap_land_u;
        let kx = air_kx + (-0.64 - air_kx) * snap_land_u;
        let hz = if f.cart_from_bend {
            let air_hz = if ctx.cartwheel_roll_sign >= 0.0 {
                0.56 * (1.0 - snap_close_u) + 0.26 * snap_close_u
            } else {
                0.52 * (1.0 - snap_close_u) + (-0.22) * snap_close_u
            };
            air_hz + (0.09 - air_hz) * snap_land_u
        } else {
            0.09
        };
        (hx, 0.0, hz, kx)
    } else if f.in_cartwheel_plant {
        let lead_right = ctx.cartwheel_roll_sign < 0.0;
        let (stand_hx, stand_hz, stand_kx) = if lead_right { (0.10, 0.22, -0.20) } else { (0.04, 0.34, -0.12) };
        let (run_hx, run_hz, run_kx) = if lead_right { (0.46, 0.16, -0.44) } else { (-0.22, 0.22, -0.14) };
        let lunge_hx = stand_hx + (run_hx - stand_hx) * run_entry_u;
        let lunge_hz = stand_hz + (run_hz - stand_hz) * run_entry_u;
        let lunge_kx = stand_kx + (run_kx - stand_kx) * run_entry_u;
        if f.bend_pre_turn {
            let (hx, hz, kx) = if lead_right {
                ((bend_theta * 0.68).clamp(0.20, 0.96) * (1.0 - 0.55 * bend_inv_late), 0.14, -0.08)
            } else {
                (-0.60, 0.14, -0.04)
            };
            (hx, 0.0, hz, kx)
        } else {
            let whip = if input.kick_right { -0.16 } else { 0.30 };
            (
                lunge_hx * (1.0 - cart_v) + whip * cart_v,
                0.0,
                lunge_hz * (1.0 - cart_v) + 0.79 * cart_v,
                lunge_kx * (1.0 - cart_v) + (-0.08) * cart_v,
            )
        }
    } else if input.kick_right {
        (1.66, 0.0, 0.26, -0.18)
    } else if input.arm_tuck {
        if telem.feet_grounded {
            let (hx, hz, kx) = ground_tuck_leg(r_leg_phase, 0.10);
            (hx, 0.0, hz, kx)
        } else {
            // Honest tight airborne tuck — NEVER untucks when turning head (Q/E)!
            (air_tuck_hip, -air_tuck_hip_y, -air_tuck_hip_z, air_tuck_knee)
        }
    } else {
        (sub_r_hip_x, 0.0, sub_r_hip_z, sub_r_knee_x)
    };

    // Hip twist (about the thigh) comes from the mocap reference during plain locomotion,
    // and spreads raised knees cleanly outward during deep airborne tucks & safety rolls.
    let plain_gait =
        (1.0 - f.crouch) * (1.0 - f.jprep) * (1.0 - f.svault) * (1.0 - f.proll) * (1.0 - f.gtuck);
    let l_hip_y = clamp_limit(
        SubconsciousWeights::blend_angle(
            weights.legs,
            sub_l_hip_y * plain_gait + roll_l_hip_y,
            con_l_hip_y,
            l_leg_demand,
            0.96,
        ),
        limits.l_hip_y,
    );
    let r_hip_y = clamp_limit(
        SubconsciousWeights::blend_angle(
            weights.legs,
            sub_r_hip_y * plain_gait + roll_r_hip_y,
            con_r_hip_y,
            r_leg_demand,
            0.96,
        ),
        limits.r_hip_y,
    );
    let l_hip_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.legs, sub_l_hip_x, con_l_hip_x, l_leg_demand, 0.96),
        limits.l_hip_x,
    );
    let l_hip_z = clamp_limit(
        SubconsciousWeights::blend_angle(weights.legs, sub_l_hip_z, con_l_hip_z, l_leg_demand, 0.96),
        limits.l_hip_z,
    );
    let l_knee_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.legs, sub_l_knee_x, con_l_knee_x, l_leg_demand, 0.96),
        limits.knee_x,
    );

    let r_hip_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.legs, sub_r_hip_x, con_r_hip_x, r_leg_demand, 0.96),
        limits.r_hip_x,
    );
    let r_hip_z = clamp_limit(
        SubconsciousWeights::blend_angle(weights.legs, sub_r_hip_z, con_r_hip_z, r_leg_demand, 0.96),
        limits.r_hip_z,
    );
    let r_knee_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.legs, sub_r_knee_x, con_r_knee_x, r_leg_demand, 0.96),
        limits.knee_x,
    );
    ([l_hip_x, l_hip_y, l_hip_z], l_knee_x, [r_hip_x, r_hip_y, r_hip_z], r_knee_x)
}

/// 5. CORE BALANCE & PELVIS HEIGHT TARGET (in character's heading frame!)
/// Returns `(target_pelvis_height, target_torso_up)`.
fn compute_pelvis_targets(input: &LimbInput, ctx: &PoseContext, f: &PoseFactors) -> (f32, [f32; 3]) {
    let gait_bob = -(2.0 * ctx.gait_phase).cos()
        * (0.040 * f.walk_f)
        * (1.0 - f.jprep)
        * (1.0 - f.crouch)
        * (1.0 - f.proll)
        * (1.0 - f.gtuck * 0.75);
    let target_pelvis_height = 0.935
        - (0.042 * f.walk_f + 0.022 * f.sprint_f) * (1.0 - f.gtuck) * (1.0 - f.crouch)
        + gait_bob
        - 0.19 * f.crouch * (1.0 - f.gtuck * 0.5)
        - 0.255 * f.gtuck
        - 0.28 * f.jprep * (1.0 - f.gtuck * 0.5)
        - 0.05 * f.brake
        - 0.34 * f.proll;

    let lean_fwd = input.torso_pitch * 0.48
        + 0.07 * f.jog_lean
        + (0.55 * f.run_lean).tan()
        + (0.045 * f.rb + 0.105 * f.sprint_f) * (1.0 - f.gtuck * 0.5)
        + 0.10 * f.crouch
        + 0.12 * f.gtuck
        + 0.16 * f.jprep
        - 0.20 * f.brake;
    let lean_right = input.torso_roll * 0.42 - (0.5 * ctx.turn_lean.tan()).clamp(-0.15, 0.15);

    let ux = ctx.heading_fwd[0] * lean_fwd + ctx.heading_right[0] * lean_right;
    let uy = 1.0;
    let uz = ctx.heading_fwd[2] * lean_fwd + ctx.heading_right[2] * lean_right;
    let len = (ux * ux + uy * uy + uz * uz).sqrt();
    (target_pelvis_height, [ux / len, uy / len, uz / len])
}

/// How much of the extra jogging trunk lean applies at horizontal speed `v` (m/s) `[0, 1]`:
/// building up to 1.4 m/s, held through 3 m/s, gone by 5 m/s.
pub fn jog_lean_share(v: f32) -> f32 {
    let up = (v / 1.4).clamp(0.0, 1.0);
    let down = (1.0 - (v - 3.0) / 2.0).clamp(0.0, 1.0);
    let s = up.min(down);
    s * s * (3.0 - 2.0 * s)
}

/// Extra forward trunk lean (rad) a runner settles into at horizontal speed `v` (m/s).
pub fn run_lean_extra(v: f32) -> f32 {
    let u = (v / 1.4).clamp(0.0, 1.0);
    u * u * (3.0 - 2.0 * u) * (0.07 + 0.026 * v).min(0.25)
}
