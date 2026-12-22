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

/// Combines the character's subconscious auto-posturing with the player's conscious `LimbInput`.
///
/// - When the player provides no input, the subconscious holds a calm, relaxed, balanced standing
///   stance with zero oscillation.
/// - When the player inputs movement (`W/A/S/D`), the subconscious automatically coordinates the
///   entire body: athletic forward lean, alternating hip/knee running stride, opposite-arm pump,
///   spine counter-twist, and vestibular head stabilization.
/// - When the player consciously controls specific body parts (`Q/E`, `I/K`, `J/L`, `U/O`,
///   `Shift`, `1/2`), each part blends according to its `SubconsciousWeights` dominance.
pub fn compute_coordinated_pose(
    weights: &SubconsciousWeights,
    limits: &AnatomicalJointLimits,
    input: &LimbInput,
    telem: &PhysicsTelemetry,
    gait_phase: f32,
    run_blend: f32,
    torso_pitch_world: f32,
    torso_roll_world: f32,
) -> CoordinatedPoseTargets {
    let rb = run_blend.clamp(0.0, 1.0);
    let wants_bend_down = input.torso_pitch > 0.35 && input.arm_raise < -0.25;

    // -------------------------------------------------------------------------
    // 1. SPINE (Torso relative to Pelvis)
    // -------------------------------------------------------------------------
    // Subconscious: calm upright at idle; gentle athletic forward lean (~10 deg),
    // counter-rotation yaw opposite hip swing, and subtle lateral shift when running.
    let stride_sin = gait_phase.sin();
    let sub_spine_x = -0.17 * rb; // slight forward run lean
    let sub_spine_y = -stride_sin * 0.14 * rb; // counter-rotate shoulders against hips
    let sub_spine_z = stride_sin * 0.05 * rb;

    // Conscious: I/K pitch (+1 = bend forward -> -AngX, -1 = arch back -> +AngX),
    // J/L roll (-1 = lean left -> +AngZ, +1 = lean right -> -AngZ),
    // Q/E head turn subtly pre-twists spine yaw.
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
    // Subconscious actively cancels torso pitch & roll so the head stays upright and level
    // in world space without any player input!
    let sub_neck_x = clamp_limit(-torso_pitch_world * weights.head, limits.neck_x);
    let sub_neck_z = clamp_limit(-torso_roll_world * weights.head, limits.neck_z);
    // Look gently into strafe/turn direction when running without conscious head_turn
    let sub_neck_y = clamp_limit(-input.move_dir[0] * 0.22 * rb, limits.neck_y);

    // Conscious Q/E head turn directly commands yaw (-1 = turn left -> +AngY, +1 = turn right -> -AngY)
    let head_yaw_demand = input.head_turn.abs();
    let con_neck_y = -input.head_turn * 1.12; // ~64 deg, cleanly within ±68 deg ROM

    // Notice: head pitch & roll stay strongly subconscious (vestibular reflex keeps head up!),
    // only relaxing during intentional full-body hand-plant/inversion.
    let head_vestibular_strength = if !telem.feet_grounded || wants_bend_down {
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
    // Subconscious idle: relaxed arms hanging naturally with slight 10 deg elbow bend.
    // Subconscious run: natural opposite-arm pump (left arm swings forward when right leg swings forward).
    let l_arm_phase = gait_phase + std::f32::consts::PI;
    let r_arm_phase = gait_phase;

    let sub_l_sh_x = 0.04 * (1.0 - rb) + (0.14 + 0.58 * l_arm_phase.sin()) * rb;
    let sub_r_sh_x = 0.04 * (1.0 - rb) + (0.14 + 0.58 * r_arm_phase.sin()) * rb;
    let sub_l_sh_z = -0.05 * (1.0 - rb) - 0.08 * rb;
    let sub_r_sh_z = 0.05 * (1.0 - rb) + 0.08 * rb;
    // Elbows bend FORWARD (+AngX): soft 10 deg at idle, athletic 68 deg pump while running!
    let sub_l_el_x = 0.16 * (1.0 - rb) + (1.10 + 0.22 * l_arm_phase.sin().max(0.0)) * rb;
    let sub_r_el_x = 0.16 * (1.0 - rb) + (1.10 + 0.22 * r_arm_phase.sin().max(0.0)) * rb;

    let arm_demand = if input.arm_tuck {
        1.0
    } else {
        input.arm_raise.abs()
    };

    let (con_l_sh_x, con_l_sh_z, con_l_el_x, con_r_sh_x, con_r_sh_z, con_r_el_x) = if input.arm_tuck {
        // Tight acrobatic tuck/wrap across chest (anatomically valid forward shoulder + inward Z + 112 deg elbow flex!)
        (0.88, 0.48, 1.95, 0.88, -0.48, 1.95)
    } else if input.arm_raise > 0.1 {
        // Swing arms forward & overhead (up to +145 deg, well inside +165 deg shoulder ROM!)
        let lift = input.arm_raise * 2.52;
        (lift, -0.22, 0.22, lift, 0.22, 0.22)
    } else if input.arm_raise < -0.1 {
        // Reach forward/down toward floor for cartwheel/hand-plant (arms nearly straight)
        (1.52, -0.18, 0.12, 1.52, 0.18, 0.12)
    } else {
        (sub_l_sh_x, sub_l_sh_z, sub_l_el_x, sub_r_sh_x, sub_r_sh_z, sub_r_el_x)
    };

    // Arms have low subconscious weight (0.42) & high yield sensitivity (0.98) so conscious input wins crisply!
    let l_sh_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_l_sh_x, con_l_sh_x, arm_demand, 0.98),
        limits.l_shoulder_x,
    );
    let l_sh_z = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_l_sh_z, con_l_sh_z, arm_demand, 0.98),
        limits.l_shoulder_z,
    );
    let l_el_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_l_el_x, con_l_el_x, arm_demand, 0.98),
        limits.elbow_x,
    );
    let r_sh_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_r_sh_x, con_r_sh_x, arm_demand, 0.98),
        limits.r_shoulder_x,
    );
    let r_sh_z = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_r_sh_z, con_r_sh_z, arm_demand, 0.98),
        limits.r_shoulder_z,
    );
    let r_el_x = clamp_limit(
        SubconsciousWeights::blend_angle(weights.arms, sub_r_el_x, con_r_el_x, arm_demand, 0.98),
        limits.elbow_x,
    );

    // -------------------------------------------------------------------------
    // 4. LEGS (Standing stance + coordinated biomechanical running gait)
    // -------------------------------------------------------------------------
    // Idle: soft athletic standing knees (hip +3 deg, knee -6 deg) for zero rigid bounce.
    // Run: alternating hip flexion (+AngX forward) / extension (-AngX back) paired with
    // natural backward knee fold (-AngX) during the swing-recovery phase!
    let l_leg_phase = gait_phase;
    let r_leg_phase = gait_phase + std::f32::consts::PI;

    let leg_stride = |phase: f32| -> (f32, f32) {
        let s = phase.sin();
        let c = phase.cos();
        // Forward thigh swing up to +42 deg (+0.74 rad), back extension to -28 deg (-0.49 rad)
        let hip_run = if s >= 0.0 { s * 0.74 } else { s * 0.49 };
        // Knee flexes backward (-AngX): deep bend during recovery/swing (~-68 deg), soft -10 deg at stance
        let swing_fold = ((-c).max(0.0) * 0.85 + s.max(0.0) * 0.45).min(1.18);
        let knee_run = -(0.16 + swing_fold);

        let hip_idle = 0.05;
        let knee_idle = -0.10;
        (
            hip_idle * (1.0 - rb) + hip_run * rb,
            knee_idle * (1.0 - rb) + knee_run * rb,
        )
    };

    let (sub_l_hip_x, sub_l_knee_x) = leg_stride(l_leg_phase);
    let (sub_r_hip_x, sub_r_knee_x) = leg_stride(r_leg_phase);
    let sub_l_hip_z = -0.03;
    let sub_r_hip_z = 0.03;

    let l_leg_demand = if input.kick_left || input.arm_tuck { 1.0 } else { 0.0 };
    let r_leg_demand = if input.kick_right || input.arm_tuck { 1.0 } else { 0.0 };

    let (con_l_hip_x, con_l_hip_z, con_l_knee_x) = if input.kick_left {
        // High forward parkour kick (+95 deg hip flexion, nearly straight knee -10 deg)
        (1.66, -0.26, -0.18)
    } else if input.arm_tuck {
        // Acrobatic mid-air tuck (+68 deg hips, -110 deg knees bent cleanly backward!)
        (1.18, -0.05, -1.92)
    } else {
        (sub_l_hip_x, sub_l_hip_z, sub_l_knee_x)
    };

    let (con_r_hip_x, con_r_hip_z, con_r_knee_x) = if input.kick_right {
        (1.66, 0.26, -0.18)
    } else if input.arm_tuck {
        (1.18, 0.05, -1.92)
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
    // 5. CORE BALANCE & PELVIS HEIGHT TARGET
    // -------------------------------------------------------------------------
    // Natural grounded leg length with soft knees = ~0.935m; lift ~1.8cm during running stride
    // so the flexing swing leg clears the warehouse floor cleanly without dragging!
    let target_pelvis_height = 0.935 + 0.018 * rb;

    // Combine subconscious athletic forward run lean with conscious torso roll/pitch balance intent
    let lean_x = input.torso_roll * 0.42 + input.move_dir[0] * 0.08 * rb;
    let lean_z = -input.torso_pitch * 0.48 - input.move_dir[1] * 0.14 * rb;
    let len = (lean_x * lean_x + 1.0 + lean_z * lean_z).sqrt();
    let target_torso_up = [lean_x / len, 1.0 / len, lean_z / len];

    CoordinatedPoseTargets {
        spine: [spine_x, spine_y, spine_z],
        neck: [neck_x, neck_y, neck_z],
        l_shoulder: [l_sh_x, 0.0, l_sh_z],
        l_elbow_x: l_el_x,
        r_shoulder: [r_sh_x, 0.0, r_sh_z],
        r_elbow_x: r_el_x,
        l_hip: [l_hip_x, 0.0, l_hip_z],
        l_knee_x,
        r_hip: [r_hip_x, 0.0, r_hip_z],
        r_knee_x,
        target_pelvis_height,
        target_torso_up,
        head_vestibular_strength,
        active_subconscious_head: weights.head * (1.0 - head_yaw_demand * 0.35),
        active_subconscious_arms: weights.arms * (1.0 - arm_demand * 0.95),
    }
}
