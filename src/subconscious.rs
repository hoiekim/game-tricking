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
            ground_tuck: 0.0,
            reference: None,
            reference_weight: 0.0,
            settled: 0.0,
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
    let rb = ctx.run_blend.clamp(0.0, 1.0);
    // Stylish walk intensity (confident stride even at rb=0.45 -> walk_f=0.67) vs sprint boost (rb>0.40)
    let walk_f = rb.sqrt();
    let sprint_f = ((rb - 0.40) / 0.60).clamp(0.0, 1.0);
    let crouch = ctx.landing_crouch.clamp(0.0, 1.0);
    let jprep = ctx.jump_prep.clamp(0.0, 1.0);
    let jlaunch = ctx.jump_launch.clamp(0.0, 1.0);
    let brake = ctx.braking.clamp(0.0, 1.0);
    let brace = ctx.wall_brace.clamp(0.0, 1.0);
    let _accel = ctx.accel_drive.clamp(0.0, 1.0);
    let svault = ctx.speed_vault.clamp(0.0, 1.0);
    let proll = ctx.parkour_roll.clamp(0.0, 1.0);
    let gtuck = ctx.ground_tuck.clamp(0.0, 1.0);
    let wants_bend_down = input.torso_pitch > 0.35 && input.arm_raise < -0.25;
    let idle_w =
        (1.0 - rb) * (1.0 - crouch) * (1.0 - jprep) * (1.0 - proll) * (1.0 - svault) * (1.0 - gtuck);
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
    } else {
        0.0
    };

    // -------------------------------------------------------------------------
    // 1. SPINE (Torso relative to Pelvis)
    // -------------------------------------------------------------------------
    let stride_sin = ctx.gait_phase.sin();
    // Banking into a turn follows the turn's built-up lean (`turn_lean`), so a brief correction
    // or a thumbstick wobble hardly bends the trunk while a held, hard turn does. The spine
    // takes most of it and the pelvis the rest (below).
    let bank_z = (ctx.turn_lean * 1.15).clamp(-0.32, 0.32);
    // Relaxed upright walking posture easing naturally into athletic forward sprint lean (no chest-pull jerk)
    let gait_lean_x = -0.035 * walk_f - 0.115 * sprint_f;
    // Runners lean the trunk forward with speed: about 11 deg at a slow jog and 13 deg at a jog
    // (pelvis tilt plus spine). The original sprint lean already covers faster running, so this
    // extra lean fades out above 3 m/s.
    let jog_lean =
        jog_lean_share(telem.speed_horiz) * ctx.settled.clamp(0.0, 1.0) * (1.0 - crouch) * (1.0 - gtuck);
    // On top of that, the faster the run the further the whole trunk pitches forward (Dec 24:
    // "lean way more when sprinting"): about 6 degrees more at a slow jog, 7 at a jog, 10 at a
    // run and 14 at a sprint, split between pelvis tilt and spine.
    let run_lean = run_lean_extra(telem.speed_horiz) * ctx.settled.clamp(0.0, 1.0) * (1.0 - crouch) * (1.0 - gtuck);
    let sub_spine_x = gait_lean_x - 0.075 * jog_lean - 0.45 * run_lean
        - 0.24 * crouch
        - 0.22 * gtuck
        - 0.34 * jprep
        + 0.16 * jlaunch
        + 0.20 * brake
        - 0.24 * svault
        - 0.96 * proll
        + 0.016 * breath;
    // Expressive shoulder/hip counter-rotation during walk (~8 deg swagger) & sprint (~14 deg athletic drive)
    let sub_spine_y = -stride_sin * (0.14 * walk_f + 0.11 * sprint_f)
        + 0.30 * svault
        - 0.30 * proll
        + 0.045 * idle_w; // Subtle relaxed athletic idle shoulder turn
    let sub_spine_z = stride_sin * (0.055 * walk_f + 0.030 * sprint_f)
        + bank_z
        - 0.32 * svault
        - 0.26 * proll
        + 0.025 * idle_w;

    let con_spine_x = if input.torso_pitch >= 0.0 {
        -input.torso_pitch * 1.05
    } else {
        -input.torso_pitch * 0.55
    };
    let con_spine_z = -input.torso_roll * 0.55;
    // Turning the head naturally recruits slight upper-spine follow-through on ground,
    // and lighter internal neck-dominant turn in mid-air (minimizing Newton's-3rd-Law hip counter-yaw).
    let con_spine_y = if telem.feet_grounded {
        -input.head_turn * 0.26
    } else {
        -input.head_turn * 0.14
    };

    // Balling up in the air rounds the back over the knees. A tight ball is what speeds a flip up,
    // so the tuck wins over a bend or arch that is still held.
    let air_tuck = input.arm_tuck && !telem.feet_grounded && proll < 0.1 && svault < 0.1;
    let sub_spine_x = if air_tuck { -0.34 } else { sub_spine_x };
    let torso_pitch_demand = if proll > 0.1 || svault > 0.1 {
        0.0
    } else if air_tuck {
        input.torso_pitch.abs() * 0.15
    } else {
        input.torso_pitch.abs()
    };
    let torso_roll_demand = input.torso_roll.abs();
    let torso_yaw_demand = input.head_turn.abs() * if telem.feet_grounded { 0.65 } else { 0.40 };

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

    // -------------------------------------------------------------------------
    // 2. NECK / HEAD (Highest subconscious dominance: vestibular head-up reflex!)
    // -------------------------------------------------------------------------
    let sub_neck_x = if proll > 0.15 {
        // Tuck chin safely toward chest during Parkour Safety Roll!
        clamp_limit(-0.56 * proll, limits.neck_x)
    } else {
        clamp_limit(-ctx.torso_pitch_local * weights.head, limits.neck_x)
    };
    let sub_neck_z = clamp_limit(-ctx.torso_roll_local * weights.head, limits.neck_z);
    // Look smoothly into turns + gentle idle head poise
    let sub_neck_y = clamp_limit(
        (ctx.turn_lean * 0.9).clamp(-0.30, 0.30) - 0.04 * idle_w + 0.18 * proll,
        limits.neck_y,
    );

    let head_yaw_demand = input.head_turn.abs();
    let con_neck_y = -input.head_turn * 1.12;

    // External vestibular head-stabilization only acts while physically supported by ground/hands;
    // in free fall the head stabilizes solely via internal neck muscles (zero external torque!).
    let head_vestibular_strength = if proll > 0.15 {
        0.08
    } else if !telem.feet_grounded && !telem.hands_grounded {
        0.0
    } else if wants_bend_down {
        weights.head * 0.35
    } else {
        weights.head
    };

    let neck_x = clamp_limit(sub_neck_x, limits.neck_x);
    let neck_z = clamp_limit(sub_neck_z, limits.neck_z);
    let neck_y = clamp_limit(
        SubconsciousWeights::blend_angle(weights.head, sub_neck_y, con_neck_y, head_yaw_demand, 0.96),
        limits.neck_y,
    );

    // -------------------------------------------------------------------------
    // 3. ARMS (Lowest subconscious dominance: yields immediately to conscious U/O/Shift)
    // -------------------------------------------------------------------------
    let l_arm_phase = ctx.gait_phase + std::f32::consts::PI;
    let r_arm_phase = ctx.gait_phase;
    let l_arm_s = l_arm_phase.sin();
    let r_arm_s = r_arm_phase.sin();

    // Stylish walk (~50 deg arc, relaxed elbows) opening smoothly into athletic sprint pump
    let arm_swing_amp = 0.56 * walk_f + 0.28 * sprint_f;
    let mut sub_l_sh_x = 0.07 * idle_w + (0.06 * walk_f + 0.16 * sprint_f + arm_swing_amp * l_arm_s);
    let mut sub_r_sh_x = 0.04 * idle_w + (0.06 * walk_f + 0.16 * sprint_f + arm_swing_amp * r_arm_s);
    let mut sub_l_sh_y = -0.15 * sprint_f * l_arm_s.max(0.0);
    let mut sub_r_sh_y = 0.15 * sprint_f * r_arm_s.max(0.0);
    // Keep resting/swinging arms comfortably clear of hips/thighs (zero forearm-vs-thigh clipping!)
    let mut sub_l_sh_z = -0.13 * idle_w - (0.14 + 0.06 * sprint_f) * walk_f - 0.015 * breath;
    let mut sub_r_sh_z = 0.11 * idle_w + (0.14 + 0.06 * sprint_f) * walk_f + 0.015 * breath;
    let mut sub_l_el_x =
        0.24 * idle_w + (0.36 * walk_f + 0.88 * sprint_f + 0.34 * sprint_f * l_arm_s.max(0.0));
    let mut sub_r_el_x =
        0.20 * idle_w + (0.36 * walk_f + 0.88 * sprint_f + 0.34 * sprint_f * r_arm_s.max(0.0));

    // Mocap reference: arms follow the recorded run in proportion to locomotion intensity.
    if let Some(r) = ctx.reference {
        let w = ref_w;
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
    if crouch > 0.02 || brake > 0.05 {
        let bal = crouch.max(brake * 0.65);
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
    if jprep > 0.01 {
        sub_l_sh_x = sub_l_sh_x * (1.0 - jprep) - 0.84 * jprep;
        sub_r_sh_x = sub_r_sh_x * (1.0 - jprep) - 0.84 * jprep;
        sub_l_sh_y *= 1.0 - jprep;
        sub_r_sh_y *= 1.0 - jprep;
        sub_l_sh_z = sub_l_sh_z * (1.0 - jprep) - 0.24 * jprep;
        sub_r_sh_z = sub_r_sh_z * (1.0 - jprep) + 0.24 * jprep;
        sub_l_el_x = sub_l_el_x * (1.0 - jprep) + 0.45 * jprep;
        sub_r_el_x = sub_r_el_x * (1.0 - jprep) + 0.45 * jprep;
    }

    // Explosive Jump Launch: whip BOTH arms forward and UP overhead right through toe-off!
    if jlaunch > 0.01 {
        sub_l_sh_x = sub_l_sh_x * (1.0 - jlaunch) + 2.06 * jlaunch;
        sub_r_sh_x = sub_r_sh_x * (1.0 - jlaunch) + 2.06 * jlaunch;
        sub_l_sh_y *= 1.0 - jlaunch;
        sub_r_sh_y *= 1.0 - jlaunch;
        sub_l_sh_z = sub_l_sh_z * (1.0 - jlaunch) - 0.22 * jlaunch;
        sub_r_sh_z = sub_r_sh_z * (1.0 - jlaunch) + 0.22 * jlaunch;
        sub_l_el_x = sub_l_el_x * (1.0 - jlaunch) + 0.34 * jlaunch;
        sub_r_el_x = sub_r_el_x * (1.0 - jlaunch) + 0.34 * jlaunch;
    }

    // Authentic Side-Sweep Speed Vault: left hand pushes down/back off obstacle, right arm flares out for balance!
    if svault > 0.02 {
        sub_l_sh_x = sub_l_sh_x * (1.0 - svault) + 1.05 * svault;
        sub_l_sh_z = sub_l_sh_z * (1.0 - svault) - 0.28 * svault;
        sub_l_el_x = sub_l_el_x * (1.0 - svault) + 0.16 * svault;
        sub_r_sh_x = sub_r_sh_x * (1.0 - svault) + 0.72 * svault;
        sub_r_sh_z = sub_r_sh_z * (1.0 - svault) + 0.85 * svault;
        sub_r_el_x = sub_r_el_x * (1.0 - svault) + 0.42 * svault;
    }

    // Parkour Safety Shoulder Roll: protective tucked arms cleanly clear of chest (zero self-collision!)
    if proll > 0.02 {
        sub_l_sh_x = sub_l_sh_x * (1.0 - proll) + 0.72 * proll;
        sub_r_sh_x = sub_r_sh_x * (1.0 - proll) + 0.92 * proll;
        sub_l_sh_y = sub_l_sh_y * (1.0 - proll) - 0.35 * proll;
        sub_r_sh_y = sub_r_sh_y * (1.0 - proll) + 0.35 * proll;
        sub_l_sh_z = sub_l_sh_z * (1.0 - proll) - 0.26 * proll;
        sub_r_sh_z = sub_r_sh_z * (1.0 - proll) + 0.26 * proll;
        sub_l_el_x = sub_l_el_x * (1.0 - proll) + 1.65 * proll;
        sub_r_el_x = sub_r_el_x * (1.0 - proll) + 1.72 * proll;
    }

    // Neutral airborne jump / ledge drop: arms carry upward momentum on ascent, ease into apex & balance wide on descent
    if ctx.airborne_neutral && svault < 0.05 && proll < 0.05 {
        let vy = telem.pelvis_vel[1];
        if vy > 0.4 {
            let rise = ((vy - 0.4) / 3.2).clamp(0.0, 1.0);
            let sh_x = 1.25 + 0.65 * rise;
            sub_l_sh_x = sh_x;
            sub_r_sh_x = sh_x;
            sub_l_sh_y = 0.0;
            sub_r_sh_y = 0.0;
            sub_l_sh_z = -0.26;
            sub_r_sh_z = 0.26;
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
    if brace > 0.05 {
        sub_l_sh_x = sub_l_sh_x * (1.0 - brace) + ctx.brace_reach * brace;
        sub_r_sh_x = sub_r_sh_x * (1.0 - brace) + ctx.brace_reach * brace;
        sub_l_sh_y *= 1.0 - brace;
        sub_r_sh_y *= 1.0 - brace;
        sub_l_sh_z = sub_l_sh_z * (1.0 - brace) - 0.22 * brace;
        sub_r_sh_z = sub_r_sh_z * (1.0 - brace) + 0.22 * brace;
        sub_l_el_x = sub_l_el_x * (1.0 - brace) + ctx.brace_elbow * brace;
        sub_r_el_x = sub_r_el_x * (1.0 - brace) + ctx.brace_elbow * brace;
    }

    let arm_demand = if proll > 0.15 || svault > 0.15 {
        0.0
    } else if input.arm_tuck {
        1.0
    } else {
        input.arm_raise.abs()
    };

    // Detect cartwheel hand-plant posture (bending/rolling with hands reaching for floor, or bearing weight on hands)
    let in_cartwheel_plant = proll < 0.15
        && svault < 0.15
        && ((input.arm_raise < -0.25 && (input.torso_pitch > 0.35 || input.torso_roll.abs() > 0.35))
            || (telem.hands_grounded && telem.torso_up_dot < 0.45 && !input.arm_tuck));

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
        // Tight upper-chest wrap: hands snug across chest and cleanly clear of raised tucked knees & thighs
        // Turning the head crosses the arms, one over the other. That tilts the body, and the tilt is
        // what lets a flip twist. Without it the arms stay even, so a flip stays a flip.
        if input.head_turn.abs() > 0.1 || telem.feet_grounded {
            (0.58, -0.76, -0.22, 2.08, 0.26, 0.88, 0.16, 2.14)
        } else {
            (0.66, -0.42, -0.26, 2.02, 0.66, 0.42, 0.26, 2.02)
        }
    } else if in_cartwheel_plant {
        // Overhead straight-arm hand-plant: positive Z on left / negative Z on right splays arms OUTWARD past ears!
        (2.74, 0.0, 0.22, 0.08, 2.74, 0.0, -0.22, 0.08)
    } else if input.arm_raise > 0.1 {
        let lift = input.arm_raise * 2.48;
        // Continuous outward splay at every angle from hanging (cos>0) through overhead (cos<0): ZERO head collision!
        let outward_z = -0.26 * lift.cos();
        (lift, 0.0, outward_z, 0.18, lift, 0.0, -outward_z, 0.18)
    } else if input.arm_raise < -0.1 {
        (1.48, 0.0, -0.26, 0.16, 1.48, 0.0, 0.26, 0.16)
    } else {
        (sub_l_sh_x, sub_l_sh_y, sub_l_sh_z, sub_l_el_x, sub_r_sh_x, sub_r_sh_y, sub_r_sh_z, sub_r_el_x)
    };

    let effective_arm_demand = if in_cartwheel_plant { 1.0 } else { arm_demand };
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

    // -------------------------------------------------------------------------
    // 4. LEGS (Asymmetrical idle, stylish walk/sprint, jump coil, speed vault, roll & tricks)
    // -------------------------------------------------------------------------
    let l_leg_phase = ctx.gait_phase;
    let r_leg_phase = ctx.gait_phase + std::f32::consts::PI;

    let leg_stride = |phase: f32, hip_idle: f32, knee_idle: f32| -> (f32, f32) {
        let s = phase.sin();
        let c = phase.cos();
        // True human running/walking biomechanics:
        // - c > 0 (d(hip)/dt > 0): SWING RECOVERY -> fold heel high toward glute (~85-103 deg)!
        // - s > 0, c ~ 0: FRONT FOOT STRIKE -> extend smoothly to ~20 deg ready to strike concrete!
        // - c < 0 (d(hip)/dt < 0): STANCE PUSH-OFF -> gentle ~22 deg weight-bearing bend, extending into toe-off!
        let fwd_amp = 0.72 + 0.30 * sprint_f;
        let back_amp = 0.52 + 0.22 * sprint_f;
        let hip_run = if s >= 0.0 { s * fwd_amp } else { s * back_amp };
        let swing_fold = c.max(0.0) * (1.02 + 0.76 * sprint_f);
        let stance_cushion = (-c).max(0.0) * (0.34 + 0.22 * sprint_f);
        let reach_bend = s.max(0.0) * (0.16 + 0.12 * sprint_f);
        let knee_run = -(0.14 + swing_fold + stance_cushion + reach_bend).min(1.85);

        (
            hip_idle * (1.0 - walk_f) + hip_run * walk_f,
            knee_idle * (1.0 - walk_f) + knee_run * walk_f,
        )
    };

    // Subtle asymmetrical freerunning ready stance + natural stance-leg hip tracking under center of mass
    let (mut sub_l_hip_x, mut sub_l_knee_x) = leg_stride(l_leg_phase, 0.08, -0.13);
    let (mut sub_r_hip_x, mut sub_r_knee_x) = leg_stride(r_leg_phase, 0.02, -0.07);
    let mut sub_l_hip_z = -0.05 + stride_sin * 0.03 * walk_f;
    let mut sub_r_hip_z = 0.05 + stride_sin * 0.03 * walk_f;
    let (mut sub_l_hip_y, mut sub_r_hip_y) = (0.0_f32, 0.0_f32);
    // Mocap reference: legs follow the recorded run in proportion to locomotion intensity.
    if let Some(r) = ctx.reference {
        let w = ref_w;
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
    if brace > 0.25 && rb < 0.25 {
        let w = ((brace - 0.25) / 0.75).clamp(0.0, 1.0);
        sub_l_hip_x = sub_l_hip_x * (1.0 - w) + 0.22 * w;
        sub_l_knee_x = sub_l_knee_x * (1.0 - w) - 0.34 * w;
        sub_r_hip_x = sub_r_hip_x * (1.0 - w) - 0.18 * w;
        sub_r_knee_x = sub_r_knee_x * (1.0 - w) - 0.16 * w;
    }

    // Landing shock absorption & athletic braking bend knees & hips cleanly
    if crouch > 0.02 || brake > 0.08 {
        let bend = crouch.max(brake * 0.42);
        sub_l_hip_x = sub_l_hip_x * (1.0 - bend) + 0.58 * bend;
        sub_r_hip_x = sub_r_hip_x * (1.0 - bend) + 0.58 * bend;
        sub_l_knee_x = sub_l_knee_x * (1.0 - bend) - 0.98 * bend;
        sub_r_knee_x = sub_r_knee_x * (1.0 - bend) - 0.98 * bend;
        sub_l_hip_z -= 0.05 * bend;
        sub_r_hip_z += 0.05 * bend;
    }

    // Counter-movement Jump Preparation: crisp deep athletic knee & hip coil before explosive takeoff!
    if jprep > 0.01 {
        // A leg about to be kicked draws back first, so it has a swing to give.
        let coil = |windup: bool| if windup { (-0.45, -0.95) } else { (0.80, -1.18) };
        let (l_hip, l_knee) = coil(ctx.kick_windup[0]);
        let (r_hip, r_knee) = coil(ctx.kick_windup[1]);
        sub_l_hip_x = sub_l_hip_x * (1.0 - jprep) + l_hip * jprep;
        sub_r_hip_x = sub_r_hip_x * (1.0 - jprep) + r_hip * jprep;
        sub_l_knee_x = sub_l_knee_x * (1.0 - jprep) + l_knee * jprep;
        sub_r_knee_x = sub_r_knee_x * (1.0 - jprep) + r_knee * jprep;
        sub_l_hip_z -= 0.06 * jprep;
        sub_r_hip_z += 0.06 * jprep;
    }

    // Explosive Jump Launch: full athletic leg extension through toe-off!
    if jlaunch > 0.01 {
        sub_l_hip_x = sub_l_hip_x * (1.0 - jlaunch) - 0.08 * jlaunch;
        sub_r_hip_x = sub_r_hip_x * (1.0 - jlaunch) - 0.08 * jlaunch;
        sub_l_knee_x = sub_l_knee_x * (1.0 - jlaunch) - 0.10 * jlaunch;
        sub_r_knee_x = sub_r_knee_x * (1.0 - jlaunch) - 0.10 * jlaunch;
    }

    // Authentic Side-Sweep Speed Vault: compact tucked knees sweeping stylishly sideways over obstacle!
    if svault > 0.02 {
        sub_l_hip_x = sub_l_hip_x * (1.0 - svault) + 1.02 * svault;
        sub_r_hip_x = sub_r_hip_x * (1.0 - svault) + 1.20 * svault;
        sub_l_knee_x = sub_l_knee_x * (1.0 - svault) - 1.55 * svault;
        sub_r_knee_x = sub_r_knee_x * (1.0 - svault) - 1.75 * svault;
        sub_l_hip_z = sub_l_hip_z * (1.0 - svault) + 0.18 * svault;
        sub_r_hip_z = sub_r_hip_z * (1.0 - svault) + 0.50 * svault;
    }

    // Parkour Safety Shoulder Roll: compact tight tucked ball (zero leg-to-leg clip!)
    if proll > 0.02 {
        sub_l_hip_x = sub_l_hip_x * (1.0 - proll) + 1.38 * proll;
        sub_r_hip_x = sub_r_hip_x * (1.0 - proll) + 1.32 * proll;
        sub_l_knee_x = sub_l_knee_x * (1.0 - proll) - 2.02 * proll;
        sub_r_knee_x = sub_r_knee_x * (1.0 - proll) - 1.98 * proll;
        sub_l_hip_z = sub_l_hip_z * (1.0 - proll) - 0.11 * proll;
        sub_r_hip_z = sub_r_hip_z * (1.0 - proll) + 0.11 * proll;
    }

    // Neutral airborne jump / landing-ready descent
    if ctx.airborne_neutral && svault < 0.05 && proll < 0.05 {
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

    let l_leg_demand = if proll > 0.15 || svault > 0.15 {
        0.0
    } else if input.kick_left || input.arm_tuck || in_cartwheel_plant {
        1.0
    } else {
        0.0
    };
    let r_leg_demand = if proll > 0.15 || svault > 0.15 {
        0.0
    } else if input.kick_right || input.arm_tuck || in_cartwheel_plant {
        1.0
    } else {
        0.0
    };

    // Grounded crouch-walk stride modulation when holding Shift + WASD on the ground
    let ground_tuck_leg = |phase: f32, hip_z: f32| -> (f32, f32, f32) {
        let s = phase.sin();
        let c = phase.cos();
        let hip_x = 1.02 + 0.24 * s * walk_f;
        let knee_x = -1.56 - 0.16 * c.max(0.0) * walk_f;
        (hip_x, hip_z, knee_x)
    };

    // Crossed arms need some room above the knees.
    let air_tuck_hip = if input.head_turn.abs() > 0.1 { 1.42 } else { 1.72 };
    let (con_l_hip_x, con_l_hip_z, con_l_knee_x) = if in_cartwheel_plant {
        // Wide symmetric athletic gymnastic cartwheel V-split (~88 deg straddle!) with zero asymmetric reaction torque
        let whip = if input.kick_left { 0.24 } else { 0.08 };
        (whip, -0.77, -0.08)
    } else if input.kick_left {
        (1.66, -0.26, -0.18)
    } else if input.arm_tuck {
        if telem.feet_grounded {
            ground_tuck_leg(l_leg_phase, -0.10)
        } else {
            // Honest tight airborne tuck — NEVER untucks when turning head (Q/E)!
            (air_tuck_hip, -0.08, -2.25)
        }
    } else {
        (sub_l_hip_x, sub_l_hip_z, sub_l_knee_x)
    };

    let (con_r_hip_x, con_r_hip_z, con_r_knee_x) = if in_cartwheel_plant {
        let whip = if input.kick_right { -0.18 } else { 0.08 };
        (whip, 0.77, -0.08)
    } else if input.kick_right {
        (1.66, 0.26, -0.18)
    } else if input.arm_tuck {
        if telem.feet_grounded {
            ground_tuck_leg(r_leg_phase, 0.10)
        } else {
            // Honest tight airborne tuck — NEVER untucks when turning head (Q/E)!
            (air_tuck_hip, 0.08, -2.25)
        }
    } else {
        (sub_r_hip_x, sub_r_hip_z, sub_r_knee_x)
    };

    // Hip twist (about the thigh) only comes from the mocap reference during plain locomotion.
    let plain_gait =
        (1.0 - crouch) * (1.0 - jprep) * (1.0 - svault) * (1.0 - proll) * (1.0 - gtuck);
    let l_hip_y = clamp_limit(sub_l_hip_y * plain_gait * (1.0 - l_leg_demand), limits.l_hip_y);
    let r_hip_y = clamp_limit(sub_r_hip_y * plain_gait * (1.0 - r_leg_demand), limits.r_hip_y);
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

    // -------------------------------------------------------------------------
    // 5. CORE BALANCE & PELVIS HEIGHT TARGET (in character's heading frame!)
    // -------------------------------------------------------------------------
    let gait_bob = -(2.0 * ctx.gait_phase).cos()
        * (0.040 * walk_f)
        * (1.0 - jprep)
        * (1.0 - crouch)
        * (1.0 - proll)
        * (1.0 - gtuck * 0.75);
    let target_pelvis_height = 0.935
        - (0.042 * walk_f + 0.022 * sprint_f) * (1.0 - gtuck) * (1.0 - crouch)
        + gait_bob
        - 0.19 * crouch * (1.0 - gtuck * 0.5)
        - 0.255 * gtuck
        - 0.28 * jprep * (1.0 - gtuck * 0.5)
        - 0.05 * brake
        - 0.34 * proll;

    let lean_fwd = input.torso_pitch * 0.48
        + 0.07 * jog_lean
        + (0.55 * run_lean).tan()
        + (0.045 * rb + 0.105 * sprint_f) * (1.0 - gtuck * 0.5)
        + 0.10 * crouch
        + 0.12 * gtuck
        + 0.16 * jprep
        - 0.20 * brake;
    let lean_right = input.torso_roll * 0.42 - (0.5 * ctx.turn_lean.tan()).clamp(-0.15, 0.15);

    let ux = ctx.heading_fwd[0] * lean_fwd + ctx.heading_right[0] * lean_right;
    let uy = 1.0;
    let uz = ctx.heading_fwd[2] * lean_fwd + ctx.heading_right[2] * lean_right;
    let len = (ux * ux + uy * uy + uz * uz).sqrt();
    let target_torso_up = [ux / len, uy / len, uz / len];

    CoordinatedPoseTargets {
        spine: [spine_x, spine_y, spine_z],
        neck: [neck_x, neck_y, neck_z],
        l_shoulder: [l_sh_x, l_sh_y, l_sh_z],
        l_elbow_x: l_el_x,
        r_shoulder: [r_sh_x, r_sh_y, r_sh_z],
        r_elbow_x: r_el_x,
        l_hip: [l_hip_x, l_hip_y, l_hip_z],
        l_knee_x,
        r_hip: [r_hip_x, r_hip_y, r_hip_z],
        r_knee_x,
        target_pelvis_height,
        target_torso_up,
        head_vestibular_strength,
        active_subconscious_head: weights.head * (1.0 - head_yaw_demand * 0.35),
        active_subconscious_arms: weights.arms * (1.0 - effective_arm_demand * 0.95),
    }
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
