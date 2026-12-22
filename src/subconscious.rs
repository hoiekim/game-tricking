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

            // Hips: back extension -35 deg, forward high kick +120 deg
            l_hip_x: [deg(-35.0), deg(120.0)],
            l_hip_y: [deg(-35.0), deg(35.0)],
            l_hip_z: [deg(-48.0), deg(18.0)],

            r_hip_x: [deg(-35.0), deg(120.0)],
            r_hip_y: [deg(-35.0), deg(35.0)],
            r_hip_z: [deg(-18.0), deg(48.0)],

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
    /// Deceleration / braking intensity `[0.0, 1.0]` when coming to a stop from speed
    pub braking: f32,
    /// Smooth landing shock-absorption crouch `[0.0, 1.0]` triggered on touchdown
    pub landing_crouch: f32,
    /// Counter-movement jump anticipation coil `[0.0, 1.0]` right before vertical push-off
    pub jump_prep: f32,
    /// Explosive full-body upward extension `[0.0, 1.0]` during toe-off launch
    pub jump_launch: f32,
    /// Proximity brace intensity `[0.0, 1.0]` when running directly into a wall/tall obstacle
    pub wall_brace: f32,
    /// True when airborne in a normal jump/drop (not actively twisting/flipping in a trick)
    pub airborne_neutral: bool,
    /// Subtle continuous breathing phase (radians) for relaxed idle micro-motion
    pub breath_phase: f32,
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
            braking: 0.0,
            landing_crouch: 0.0,
            jump_prep: 0.0,
            jump_launch: 0.0,
            wall_brace: 0.0,
            airborne_neutral: false,
            breath_phase: 0.0,
        }
    }
}

/// Combines the character's subconscious auto-posturing with the player's conscious `LimbInput`.
///
/// Handles all movement & environment scenarios naturally in the character's local heading frame:
/// - Calm idle standing with subtle upper-body breathing and zero pelvis bounce
/// - Distinct stylish walk vs. athletic sprint with rhythmic stride bob, heel kick-up & arm pump
/// - Counter-movement jump anticipation coil -> full-body upward extension -> airborne tuck -> cushion
/// - Athletic braking & turn banking
/// - Subconscious hand-bracing when approaching/contacting a wall (`wall_brace`)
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
    let wants_bend_down = input.torso_pitch > 0.35 && input.arm_raise < -0.25;
    let breath = ctx.breath_phase.sin() * (1.0 - rb) * (1.0 - crouch) * (1.0 - jprep);

    // -------------------------------------------------------------------------
    // 1. SPINE (Torso relative to Pelvis)
    // -------------------------------------------------------------------------
    let stride_sin = ctx.gait_phase.sin();
    let bank_z = (ctx.turn_rate * 0.068).clamp(-0.22, 0.22);
    let gait_lean_x = -0.07 * walk_f - 0.14 * sprint_f;
    let sub_spine_x = gait_lean_x
        - 0.22 * crouch
        - 0.34 * jprep
        + 0.14 * jlaunch
        + 0.12 * brake
        + 0.014 * breath;
    // Stylish shoulder/hip counter-rotation during both walk (~7 deg swagger) and sprint (~12 deg)
    let sub_spine_y = -stride_sin * (0.12 * walk_f + 0.08 * sprint_f);
    let sub_spine_z = stride_sin * (0.050 * walk_f + 0.025 * sprint_f) + bank_z;

    let con_spine_x = if input.torso_pitch >= 0.0 {
        -input.torso_pitch * 1.05
    } else {
        -input.torso_pitch * 0.55
    };
    let con_spine_z = -input.torso_roll * 0.55;
    let con_spine_y = -input.head_turn * 0.32;

    let torso_pitch_demand = input.torso_pitch.abs();
    let torso_roll_demand = input.torso_roll.abs();
    let torso_yaw_demand = input.head_turn.abs() * 0.65;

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
    let sub_neck_x = clamp_limit(-ctx.torso_pitch_local * weights.head, limits.neck_x);
    let sub_neck_z = clamp_limit(-ctx.torso_roll_local * weights.head, limits.neck_z);
    // Look smoothly into turns when steering without conscious Q/E input
    let sub_neck_y = clamp_limit((ctx.turn_rate * 0.14).clamp(-0.34, 0.34), limits.neck_y);

    let head_yaw_demand = input.head_turn.abs();
    let con_neck_y = -input.head_turn * 1.12;

    let head_vestibular_strength = if !telem.feet_grounded || wants_bend_down {
        if ctx.airborne_neutral {
            weights.head * 0.72
        } else {
            weights.head * 0.35
        }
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

    // Stylish walk (confident ~46 deg arc, relaxed ~26 deg elbows) vs sprint (athletic ~95 deg pump, ~90 deg elbows)
    let arm_swing_amp = 0.56 * walk_f + 0.20 * sprint_f;
    let mut sub_l_sh_x = 0.05 * (1.0 - walk_f) + (0.06 * walk_f + 0.14 * sprint_f + arm_swing_amp * l_arm_s);
    let mut sub_r_sh_x = 0.05 * (1.0 - walk_f) + (0.06 * walk_f + 0.14 * sprint_f + arm_swing_amp * r_arm_s);
    let mut sub_l_sh_y = -0.14 * sprint_f * l_arm_s.max(0.0);
    let mut sub_r_sh_y = 0.14 * sprint_f * r_arm_s.max(0.0);
    // Keep resting/swinging arms comfortably clear of hips/thighs (zero forearm-vs-thigh clipping!)
    let mut sub_l_sh_z = -0.12 * (1.0 - walk_f) - (0.14 + 0.06 * sprint_f) * walk_f - 0.015 * breath;
    let mut sub_r_sh_z = 0.12 * (1.0 - walk_f) + (0.14 + 0.06 * sprint_f) * walk_f + 0.015 * breath;
    let mut sub_l_el_x =
        0.18 * (1.0 - walk_f) + (0.34 * walk_f + 0.84 * sprint_f + 0.34 * sprint_f * l_arm_s.max(0.0));
    let mut sub_r_el_x =
        0.18 * (1.0 - walk_f) + (0.34 * walk_f + 0.84 * sprint_f + 0.34 * sprint_f * r_arm_s.max(0.0));

    // Landing cushion & braking: spread arms forward/outward for athletic balance
    if crouch > 0.02 || brake > 0.05 {
        let bal = crouch.max(brake * 0.65);
        sub_l_sh_x = sub_l_sh_x * (1.0 - bal) + 0.56 * bal;
        sub_r_sh_x = sub_r_sh_x * (1.0 - bal) + 0.56 * bal;
        sub_l_sh_y *= 1.0 - bal;
        sub_r_sh_y *= 1.0 - bal;
        sub_l_sh_z -= 0.32 * bal;
        sub_r_sh_z += 0.32 * bal;
        sub_l_el_x = sub_l_el_x * (1.0 - bal) + 0.72 * bal;
        sub_r_el_x = sub_r_el_x * (1.0 - bal) + 0.72 * bal;
    }

    // Counter-movement Jump Preparation: swing BOTH arms crisply BACK behind hips to load momentum!
    if jprep > 0.01 {
        sub_l_sh_x = sub_l_sh_x * (1.0 - jprep) - 0.82 * jprep;
        sub_r_sh_x = sub_r_sh_x * (1.0 - jprep) - 0.82 * jprep;
        sub_l_sh_y *= 1.0 - jprep;
        sub_r_sh_y *= 1.0 - jprep;
        sub_l_sh_z = sub_l_sh_z * (1.0 - jprep) - 0.24 * jprep;
        sub_r_sh_z = sub_r_sh_z * (1.0 - jprep) + 0.24 * jprep;
        sub_l_el_x = sub_l_el_x * (1.0 - jprep) + 0.45 * jprep;
        sub_r_el_x = sub_r_el_x * (1.0 - jprep) + 0.45 * jprep;
    }

    // Explosive Jump Launch: whip BOTH arms forward and UP overhead right through toe-off!
    if jlaunch > 0.01 {
        sub_l_sh_x = sub_l_sh_x * (1.0 - jlaunch) + 2.02 * jlaunch;
        sub_r_sh_x = sub_r_sh_x * (1.0 - jlaunch) + 2.02 * jlaunch;
        sub_l_sh_y *= 1.0 - jlaunch;
        sub_r_sh_y *= 1.0 - jlaunch;
        sub_l_sh_z = sub_l_sh_z * (1.0 - jlaunch) - 0.22 * jlaunch;
        sub_r_sh_z = sub_r_sh_z * (1.0 - jlaunch) + 0.22 * jlaunch;
        sub_l_el_x = sub_l_el_x * (1.0 - jlaunch) + 0.36 * jlaunch;
        sub_r_el_x = sub_r_el_x * (1.0 - jlaunch) + 0.36 * jlaunch;
    }

    // Neutral airborne jump / ledge drop: arms carry upward momentum on ascent, ease into apex & balance wide on descent
    if ctx.airborne_neutral {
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
        sub_l_sh_x = sub_l_sh_x * (1.0 - brace) + 1.22 * brace;
        sub_r_sh_x = sub_r_sh_x * (1.0 - brace) + 1.22 * brace;
        sub_l_sh_y *= 1.0 - brace;
        sub_r_sh_y *= 1.0 - brace;
        sub_l_sh_z = sub_l_sh_z * (1.0 - brace) - 0.22 * brace;
        sub_r_sh_z = sub_r_sh_z * (1.0 - brace) + 0.22 * brace;
        sub_l_el_x = sub_l_el_x * (1.0 - brace) + 0.82 * brace;
        sub_r_el_x = sub_r_el_x * (1.0 - brace) + 0.82 * brace;
    }

    let arm_demand = if input.arm_tuck {
        1.0
    } else {
        input.arm_raise.abs()
    };

    // Detect cartwheel hand-plant posture (bending/rolling with hands reaching for floor, or bearing weight on hands)
    let in_cartwheel_plant = (input.arm_raise < -0.25 && (input.torso_pitch > 0.35 || input.torso_roll.abs() > 0.35))
        || (telem.hands_grounded && telem.torso_up_dot < 0.45 && !input.arm_tuck);

    // Detect airborne twisting wrap (Corkscrew / Cart-Full) vs pure tucked somersault
    let airborne_twisting_wrap = !telem.feet_grounded
        && !telem.hands_grounded
        && input.arm_tuck
        && (input.head_turn.abs() > 0.1 || telem.twist_rate.abs() > 2.2);

    // (l_sh_x, l_sh_y, l_sh_z, l_el_x, r_sh_x, r_sh_y, r_sh_z, r_el_x)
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
        // Mathematically solved zero-self-collision tricker wrap: Left forearm stacked cleanly above
        // Right forearm across the front of the chest (+3.2cm clear of Torso & +3.3cm clear of each
        // other) while pulling both hands tight (0.24-0.28m) for crisp rotational inertia!
        (0.55, -0.70, -0.25, 2.00, 0.25, 0.70, 0.25, 2.00)
    } else if in_cartwheel_plant {
        // Straight weight-bearing overhead cartwheel arms (~159 deg overhead, straight elbows, V-spread)
        (2.76, 0.0, -0.24, 0.08, 2.76, 0.0, 0.24, 0.08)
    } else if input.arm_raise > 0.1 {
        let lift = input.arm_raise * 2.52;
        (lift, 0.0, -0.24, 0.22, lift, 0.0, 0.24, 0.22)
    } else if input.arm_raise < -0.1 {
        // Forward/down reach for crate hand-vault (clear of thighs)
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
    // 4. LEGS (Standing stance, stylish walk/sprint gait, jump coil, cartwheel, wrap & cushion)
    // -------------------------------------------------------------------------
    let l_leg_phase = ctx.gait_phase;
    let r_leg_phase = ctx.gait_phase + std::f32::consts::PI;

    let leg_stride = |phase: f32| -> (f32, f32) {
        let s = phase.sin();
        let c = phase.cos();
        // Stylish confident walk stride (walk_f ~ 0.67 -> ~48 deg hip arc & -46 deg swing knee!)
        // vs full athletic sprint (sprint_f = 1.0 -> high-knee forward drive & -82 deg heel kick-up!)
        let fwd_amp = 0.62 + 0.28 * sprint_f;
        let back_amp = 0.42 + 0.14 * sprint_f;
        let hip_run = if s >= 0.0 { s * fwd_amp } else { s * back_amp };
        let swing_fold = ((-c).max(0.0) * (0.98 + 0.68 * sprint_f)
            + s.max(0.0) * (0.34 + 0.30 * sprint_f))
            .min(1.62);
        let knee_run = -(0.12 + swing_fold);

        let hip_idle = 0.05;
        let knee_idle = -0.10;
        (
            hip_idle * (1.0 - walk_f) + hip_run * walk_f,
            knee_idle * (1.0 - walk_f) + knee_run * walk_f,
        )
    };

    let (mut sub_l_hip_x, mut sub_l_knee_x) = leg_stride(l_leg_phase);
    let (mut sub_r_hip_x, mut sub_r_knee_x) = leg_stride(r_leg_phase);
    let mut sub_l_hip_z = -0.04;
    let mut sub_r_hip_z = 0.04;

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
        sub_l_hip_x = sub_l_hip_x * (1.0 - bend) + 0.56 * bend;
        sub_r_hip_x = sub_r_hip_x * (1.0 - bend) + 0.56 * bend;
        sub_l_knee_x = sub_l_knee_x * (1.0 - bend) - 0.96 * bend;
        sub_r_knee_x = sub_r_knee_x * (1.0 - bend) - 0.96 * bend;
        sub_l_hip_z -= 0.05 * bend;
        sub_r_hip_z += 0.05 * bend;
    }

    // Counter-movement Jump Preparation: crisp deep athletic knee & hip coil before explosive takeoff!
    if jprep > 0.01 {
        sub_l_hip_x = sub_l_hip_x * (1.0 - jprep) + 0.80 * jprep;
        sub_r_hip_x = sub_r_hip_x * (1.0 - jprep) + 0.80 * jprep;
        sub_l_knee_x = sub_l_knee_x * (1.0 - jprep) - 1.18 * jprep;
        sub_r_knee_x = sub_r_knee_x * (1.0 - jprep) - 1.18 * jprep;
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

    // Neutral airborne jump / landing-ready descent
    if ctx.airborne_neutral {
        let vy = telem.pelvis_vel[1];
        if vy > -0.6 {
            sub_l_hip_x = 0.66;
            sub_r_hip_x = 0.42;
            sub_l_knee_x = -0.96;
            sub_r_knee_x = -0.70;
        } else {
            sub_l_hip_x = 0.24;
            sub_r_hip_x = 0.18;
            sub_l_knee_x = -0.34;
            sub_r_knee_x = -0.28;
        }
    }

    let l_leg_demand = if input.kick_left
        || (input.arm_tuck && !telem.feet_grounded)
        || in_cartwheel_plant
    {
        1.0
    } else {
        0.0
    };
    let r_leg_demand = if input.kick_right
        || (input.arm_tuck && !telem.feet_grounded)
        || in_cartwheel_plant
    {
        1.0
    } else {
        0.0
    };

    let (con_l_hip_x, con_l_hip_z, con_l_knee_x) = if airborne_twisting_wrap {
        // Sleek streamlined Corkscrew / Full-twist legs pinched neatly side-by-side (zero shin overlap!)
        (0.08, 0.06, -0.14)
    } else if in_cartwheel_plant {
        // Athletic straight-leg cartwheel straddle / scissor whip overhead (never curled into a pike!)
        let whip = if input.kick_left { 0.35 } else { 0.08 };
        (whip, -0.52, -0.10)
    } else if input.kick_left {
        (1.66, -0.26, -0.18)
    } else if input.arm_tuck && !telem.feet_grounded {
        (1.18, -0.06, -1.92)
    } else {
        (sub_l_hip_x, sub_l_hip_z, sub_l_knee_x)
    };

    let (con_r_hip_x, con_r_hip_z, con_r_knee_x) = if airborne_twisting_wrap {
        (0.12, -0.06, -0.18)
    } else if in_cartwheel_plant {
        let whip = if input.kick_right { -0.22 } else { 0.08 };
        (whip, 0.52, -0.10)
    } else if input.kick_right {
        (1.66, 0.26, -0.18)
    } else if input.arm_tuck && !telem.feet_grounded {
        (1.18, 0.06, -1.92)
    } else {
        (sub_r_hip_x, sub_r_hip_z, sub_r_knee_x)
    };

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
    // Subtle rhythmic double-frequency stride rise & fall during walk (~1.5cm) and sprint (~6cm)
    let gait_bob = -(2.0 * ctx.gait_phase).cos() * (0.052 * walk_f) * (1.0 - jprep) * (1.0 - crouch);
    let target_pelvis_height = 0.935 + 0.016 * rb + gait_bob - 0.19 * crouch - 0.28 * jprep - 0.05 * brake;

    let lean_fwd = input.torso_pitch * 0.48
        + (0.09 * rb + 0.11 * sprint_f)
        + 0.10 * crouch
        + 0.16 * jprep
        - 0.14 * brake;
    let lean_right = input.torso_roll * 0.42 - (ctx.turn_rate * 0.048).clamp(-0.15, 0.15);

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
        l_hip: [l_hip_x, 0.0, l_hip_z],
        l_knee_x,
        r_hip: [r_hip_x, 0.0, r_hip_z],
        r_knee_x,
        target_pelvis_height,
        target_torso_up,
        head_vestibular_strength,
        active_subconscious_head: weights.head * (1.0 - head_yaw_demand * 0.35),
        active_subconscious_arms: weights.arms * (1.0 - effective_arm_demand * 0.95),
    }
}
