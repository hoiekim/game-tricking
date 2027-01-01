use crate::falling::FallPhase;
use crate::physics::{LimbInput, PhysicsTelemetry};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrickPhase {
    Normal,
    HandPlantEntry,
    AirborneTrick,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StyleGrade {
    S,
    A,
    B,
    C,
}

impl StyleGrade {
    pub fn label(&self) -> &'static str {
        match self {
            StyleGrade::S => "S-RANK",
            StyleGrade::A => "A-RANK",
            StyleGrade::B => "B-RANK",
            StyleGrade::C => "CLEAN",
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RecognizedTrick {
    Corkscrew,
    CartFull,
    CartFront,
    WallKickFlip,
    ButterflyTwist,
    Backflip,
    Frontflip,
    Sideflip,
    SpeedVault,
    ParkourRoll,
    Cartwheel,
    Twist360,
    FreestyleTrick,
}

impl RecognizedTrick {
    pub fn display_name(&self) -> &'static str {
        match self {
            RecognizedTrick::Corkscrew => "CORKSCREW",
            RecognizedTrick::CartFull => "CART-FULL",
            RecognizedTrick::CartFront => "CART-FRONT",
            RecognizedTrick::WallKickFlip => "WALL-KICK FLIP",
            RecognizedTrick::ButterflyTwist => "B-TWIST",
            RecognizedTrick::Backflip => "BACKFLIP",
            RecognizedTrick::Frontflip => "FRONTFLIP",
            RecognizedTrick::Sideflip => "SIDEFLIP",
            RecognizedTrick::SpeedVault => "SPEED VAULT",
            RecognizedTrick::ParkourRoll => "PARKOUR ROLL",
            RecognizedTrick::Cartwheel => "CARTWHEEL",
            RecognizedTrick::Twist360 => "360 TWIST",
            RecognizedTrick::FreestyleTrick => "FREESTYLE",
        }
    }

    pub fn base_points(&self) -> u32 {
        match self {
            RecognizedTrick::CartFull => 1500,
            RecognizedTrick::Corkscrew => 1400,
            RecognizedTrick::WallKickFlip => 1250,
            RecognizedTrick::CartFront => 1200,
            RecognizedTrick::ButterflyTwist => 1150,
            RecognizedTrick::Backflip => 900,
            RecognizedTrick::Frontflip => 900,
            RecognizedTrick::Sideflip => 900,
            RecognizedTrick::Twist360 => 650,
            RecognizedTrick::Cartwheel => 550,
            RecognizedTrick::ParkourRoll => 500,
            RecognizedTrick::SpeedVault => 450,
            RecognizedTrick::FreestyleTrick => 400,
        }
    }

    pub fn xp_reward(&self) -> f32 {
        match self {
            RecognizedTrick::CartFull => 9.0,
            RecognizedTrick::Corkscrew => 8.5,
            RecognizedTrick::WallKickFlip => 7.5,
            RecognizedTrick::CartFront => 7.0,
            RecognizedTrick::ButterflyTwist => 7.0,
            RecognizedTrick::Backflip | RecognizedTrick::Frontflip | RecognizedTrick::Sideflip => 5.5,
            RecognizedTrick::Twist360 | RecognizedTrick::Cartwheel => 4.0,
            RecognizedTrick::ParkourRoll => 3.5,
            RecognizedTrick::SpeedVault => 3.0,
            RecognizedTrick::FreestyleTrick => 2.5,
        }
    }
}

#[derive(Debug, Clone)]
pub struct CompletedTrick {
    pub trick: RecognizedTrick,
    pub flip_deg: f32,
    pub twist_deg: f32,
    pub had_hand_plant: bool,
    pub peak_height: f32,
    pub min_torso_up_dot: f32,
    pub clean_landing: bool,
    pub points: u32,
    pub combo_index: u32,
    pub grade: StyleGrade,
}

pub struct TrickDetector {
    /// Player Experience stat (0.0 to 100.0). Higher experience => stronger slow-motion in mid-trick.
    pub experience: f32,
    /// When enabled (live interactive mode), landing tricks organically grants Experience XP!
    pub auto_xp_progression: bool,
    pub phase: TrickPhase,
    pub time_scale: f32,
    pub flip_deg: f32,
    pub twist_deg: f32,
    pub pitch_back_deg: f32,
    pub pitch_fwd_deg: f32,
    pub roll_deg: f32,
    pub had_hand_plant: bool,
    /// Flip, twist and how much more of the flip went backward than forward (deg) since the body last left the floor.
    /// Then the same for the flight that turned over the most.
    flight: [f32; 4],
    best_flight: [f32; 4],
    in_flight: bool,
    pub had_swing_kick_takeoff: bool,
    pub had_wall_kick: bool,
    pub had_vault: bool,
    pub had_ramp_launch: bool,
    /// Balance steps were needed to save the landing, so it isn't a clean one.
    shaky_landing: bool,
    /// The feet are down but balance is still being fought for.
    landed_shaky: bool,
    pub peak_height: f32,
    pub min_torso_up_dot: f32,
    pub trick_duration: f32,
    pub air_time: f32,
    pub grounded_settle_time: f32,
    pub last_completed: Option<CompletedTrick>,
    pub completed_history: Vec<CompletedTrick>,
    /// Score, combo multiplier & animated callout state
    pub total_score: u32,
    pub combo_count: u32,
    pub combo_score: u32,
    pub combo_timer: f32,
    pub best_combo: u32,
    pub callout_timer: f32,
    /// True on the exact update tick a trick finishes (for audio chime / VFX flash)
    pub just_completed_trick: bool,
    /// True on the exact update tick mid-trick slow-mo starts (for time-warp bass drop)
    pub just_entered_slowmo: bool,
}

/// Air rotation about the long axis that counts as a full twist. Only the airborne part is counted,
/// and the takeoff and the landing each turn the body a little more.
const FULL_TWIST_DEG: f32 = 220.0;
/// Same in the flight after a hand-plant: a Cart-Full turns 400 deg and more, a cart-front with a late half turn 280 at most,
const FULL_AFTER_HANDS_DEG: f32 = 330.0;
/// ...and a Cart-Full with this much more of the flip backward than forward (deg).
const MOSTLY_BACKWARD: f32 = 200.0;
/// The half turn of a cart-front, in the flight after the hands.
const HALF_AFTER_HANDS_DEG: f32 = 100.0;

/// Sine of the furthest that the head may dip below level in a butterfly twist: 45 degrees, as in
/// gymnastics (FIG aerobic code of points, element B457).
const MOST_BELOW_LEVEL: f32 = std::f32::consts::FRAC_1_SQRT_2;

impl TrickDetector {
    /// Deterministic constructor (fixed `experience`, used by automated tests & benchmarks).
    pub fn new(experience: f32) -> Self {
        Self {
            experience: experience.clamp(0.0, 100.0),
            auto_xp_progression: false,
            phase: TrickPhase::Normal,
            time_scale: 1.0,
            flip_deg: 0.0,
            twist_deg: 0.0,
            pitch_back_deg: 0.0,
            pitch_fwd_deg: 0.0,
            roll_deg: 0.0,
            had_hand_plant: false,
            flight: [0.0; 4],
            best_flight: [0.0; 4],
            in_flight: false,
            had_swing_kick_takeoff: false,
            had_wall_kick: false,
            had_vault: false,
            had_ramp_launch: false,
            shaky_landing: false,
            landed_shaky: false,
            peak_height: 0.0,
            min_torso_up_dot: 1.0,
            trick_duration: 0.0,
            air_time: 0.0,
            grounded_settle_time: 0.0,
            last_completed: None,
            completed_history: Vec::new(),
            total_score: 0,
            combo_count: 0,
            combo_score: 0,
            combo_timer: 0.0,
            best_combo: 0,
            callout_timer: 0.0,
            just_completed_trick: false,
            just_entered_slowmo: false,
        }
    }

    /// Interactive gameplay constructor: landing tricks organically levels up Experience & Slow-Mo mastery!
    pub fn with_progression(initial_experience: f32) -> Self {
        let mut d = Self::new(initial_experience);
        d.auto_xp_progression = true;
        d
    }

    /// Human-readable mastery rank for HUD display (`Lv.1 Rookie` -> `Lv.5 Flow Master`).
    pub fn rank_info(&self) -> (u32, &'static str) {
        if self.experience >= 90.0 {
            (5, "FLOW MASTER")
        } else if self.experience >= 70.0 {
            (4, "PRO TRICKER")
        } else if self.experience >= 50.0 {
            (3, "STREET ACE")
        } else if self.experience >= 30.0 {
            (2, "FREERUNNER")
        } else {
            (1, "ROOKIE")
        }
    }

    pub fn reset_active(&mut self) {
        self.phase = TrickPhase::Normal;
        self.time_scale = 1.0;
        self.flip_deg = 0.0;
        self.twist_deg = 0.0;
        self.pitch_back_deg = 0.0;
        self.pitch_fwd_deg = 0.0;
        self.roll_deg = 0.0;
        self.had_hand_plant = false;
        self.had_swing_kick_takeoff = false;
        self.had_wall_kick = false;
        self.had_vault = false;
        self.had_ramp_launch = false;
        self.shaky_landing = false;
        self.landed_shaky = false;
        self.peak_height = 0.0;
        self.min_torso_up_dot = 1.0;
        self.trick_duration = 0.0;
        self.air_time = 0.0;
        self.grounded_settle_time = 0.0;
        self.just_completed_trick = false;
        self.just_entered_slowmo = false;
    }

    /// Computes the target slow-motion time scale for a given experience level (0..=100).
    /// Higher experience gives greater time dilation (slower time) during mid-trick.
    pub fn slowmo_scale_for_experience(experience: f32) -> f32 {
        let exp_norm = (experience / 100.0).clamp(0.0, 1.0);
        // Exp 0 -> 0.68x, Exp 50 -> 0.415x, Exp 100 -> 0.15x
        (0.68 - 0.53 * exp_norm).clamp(0.15, 0.70)
    }

    pub fn is_mid_trick(&self) -> bool {
        self.phase != TrickPhase::Normal
    }

    /// Update trick detection from real physics telemetry.
    /// `real_dt` is unscaled wall-clock delta; `sim_dt` is the physics step delta.
    pub fn update(&mut self, real_dt: f32, sim_dt: f32, telem: &PhysicsTelemetry, input: &LimbInput) {
        self.just_completed_trick = false;
        self.just_entered_slowmo = false;

        // Tick callout banner & combo chain timer (combo pauses cleanly while mid-trick!)
        self.callout_timer = (self.callout_timer - real_dt).max(0.0);
        if !self.is_mid_trick() && self.combo_timer > 0.0 {
            self.combo_timer = (self.combo_timer - real_dt).max(0.0);
            if self.combo_timer <= 0.0 {
                self.combo_count = 0;
                self.combo_score = 0;
            }
        }

        // A fall ends the trick without a score, and nothing counts until standing again.
        // Fighting for balance isn't a fall yet, nor is bracing for one: a landing that is saved still counts.
        let bracing = telem.fall_phase == FallPhase::Bracing && self.is_mid_trick();
        let fighting = telem.fall_phase == FallPhase::Recovering || bracing;
        if telem.fall_phase != FallPhase::None && !fighting {
            self.reset_active();
            return;
        }
        self.shaky_landing |= fighting && telem.balance_steps > 0;
        self.landed_shaky = fighting && (self.landed_shaky || telem.feet_grounded);
        self.shaky_landing |= bracing;

        // Track tactile parkour events (vaults, safety rolls, wall-kicks, ramp launches)
        if telem.just_vaulted {
            self.had_vault = true;
        }
        if telem.just_cleared && self.had_vault && self.phase == TrickPhase::Normal {
            // It counts once the body is over.
            self.award_trick(RecognizedTrick::SpeedVault, true, telem);
        }
        if telem.just_rolled {
            // Award smooth Parkour Safety Roll in the combo chain (even if pre-landing forward lean briefly tilted torso!)
            if self.phase == TrickPhase::Normal || (self.flip_deg < 120.0 && self.twist_deg < 120.0) {
                self.reset_active();
                self.award_trick(RecognizedTrick::ParkourRoll, true, telem);
            }
        }
        if telem.just_wall_kicked {
            self.had_wall_kick = true;
        }
        if telem.on_ramp && telem.ground_y > 0.35 {
            self.had_ramp_launch = true;
        }

        // Motion-based detection:
        // 1. Weight-bearing hand-plant on floor or obstacle top (cartwheel / cart-full entry).
        //    Excludes upright wall-bracing, Speed Vaults, and Parkour Safety Rolls so fluid traversal stays 1.0x!
        let hand_plant_motion = telem.hands_grounded
            && !telem.wall_contact
            && !telem.in_speed_vault
            && !telem.in_parkour_roll
            && !self.had_vault
            && telem.torso_up_dot < 0.72;

        // 2. Airborne acrobatic state (off feet + inverted/tilted or genuine airborne rotational momentum or already in trick).
        //    Plain Speed Vaults & Parkour Safety Rolls stay 100% full-speed so obstacle traversal feels snappy & explosive!
        let l_com = telem.total_angular_momentum;
        let l_com_mag = (l_com[0] * l_com[0] + l_com[1] * l_com[1] + l_com[2] * l_com[2]).sqrt();
        let airborne = !telem.feet_grounded && !telem.hands_grounded;
        let no_trick_input = !input.arm_tuck
            && input.torso_pitch.abs() < 0.25
            && input.torso_roll.abs() < 0.25
            && input.head_turn.abs() < 0.25;
        let in_plain_vault = telem.in_speed_vault
            || (self.had_vault
                && telem.torso_up_dot > 0.20
                && (l_com_mag < 14.0 || (telem.torso_up_dot > 0.45 && no_trick_input)));
        // Holding Bend (I) + Tuck (Shift) without hands-down while descending from a plain jump
        // to prepare a Safety Roll should NOT trigger false slow-mo before touchdown!
        let preparing_roll = input.torso_pitch > 0.35
            && input.arm_raise >= -0.25
            && l_com_mag < 7.5
            && telem.torso_up_dot > 0.25
            && self.flip_deg < 45.0;
        let acrobatic_air = airborne
            && !telem.between_steps
            && !in_plain_vault
            && !telem.in_parkour_roll
            && !preparing_roll
            && (telem.torso_up_dot < 0.52
                || (telem.angular_speed > 3.4 && l_com_mag > 8.0)
                || self.flip_deg > 48.0
                || self.twist_deg > 48.0
                || self.had_hand_plant);

        // 3. Running / standing normally: upright, feet on ground, no hands on ground, low spin
        let upright_grounded = !fighting
            && telem.feet_grounded
            && !telem.hands_grounded
            && telem.torso_up_dot > 0.58
            && telem.angular_speed < 3.4;

        match self.phase {
            TrickPhase::Normal if fighting => {}
            TrickPhase::Normal => {
                if hand_plant_motion {
                    self.start_trick(TrickPhase::HandPlantEntry, telem, input);
                    self.had_hand_plant = true;
                    self.just_entered_slowmo = true;
                } else if acrobatic_air {
                    self.start_trick(TrickPhase::AirborneTrick, telem, input);
                    self.just_entered_slowmo = true;
                } else if upright_grounded {
                    // Clear stale wall-kick/ramp/vault flags once back on flat ground
                    if !telem.on_ramp {
                        self.had_ramp_launch = false;
                    }
                    self.had_wall_kick = false;
                    if !telem.in_speed_vault && telem.ground_y < 0.25 {
                        self.had_vault = false;
                    }
                }
            }
            TrickPhase::HandPlantEntry | TrickPhase::AirborneTrick => {
                self.trick_duration += sim_dt;
                if telem.hands_grounded && !telem.wall_contact && self.air_time < 0.35 && self.flip_deg < 240.0 {
                    self.had_hand_plant = true;
                    self.phase = TrickPhase::HandPlantEntry;
                } else if airborne {
                    self.air_time += sim_dt;
                    self.phase = TrickPhase::AirborneTrick;
                }

                // Integrate observed physical rotation angles along all 3 biomechanical axes
                // (Wobble while the feet absorb the landing isn't part of the trick.)
                if (!telem.feet_grounded && !self.landed_shaky) || telem.hands_grounded {
                    self.flip_deg += telem.flip_rate.abs().to_degrees() * sim_dt;
                    self.twist_deg += telem.twist_rate.abs().to_degrees() * sim_dt;
                    if telem.pitch_flip_rate > 0.0 {
                        self.pitch_back_deg += telem.pitch_flip_rate.to_degrees() * sim_dt;
                    } else {
                        self.pitch_fwd_deg += (-telem.pitch_flip_rate).to_degrees() * sim_dt;
                    }
                    self.roll_deg += telem.roll_flip_rate.abs().to_degrees() * sim_dt;
                }
                // Off the hands and the feet: only that is a second trick after a cartwheel.
                if airborne && !self.landed_shaky {
                    if !self.in_flight {
                        self.flight = [0.0; 4];
                    }
                    self.flight[0] += telem.flip_rate.abs().to_degrees() * sim_dt;
                    self.flight[1] += telem.twist_rate.abs().to_degrees() * sim_dt;
                    self.flight[2] += telem.pitch_flip_rate.to_degrees() * sim_dt;
                    self.flight[3] += telem.roll_flip_rate.abs().to_degrees() * sim_dt;
                    if self.flight[0] > self.best_flight[0] {
                        self.best_flight = self.flight;
                    }
                }
                self.in_flight = airborne;
                self.peak_height = self.peak_height.max(telem.pelvis_pos[1]);
                self.min_torso_up_dot = self.min_torso_up_dot.min(telem.torso_up_dot);

                if upright_grounded && !telem.in_cartwheel_rebound {
                    self.grounded_settle_time += sim_dt;
                    // Instant crisp touchdown snap-back so sneakers hit concrete at explosive 1.0x speed!
                    if self.grounded_settle_time >= 0.015 {
                        self.finish_trick(telem);
                    }
                } else {
                    self.grounded_settle_time = 0.0;
                    // Safety timeout if character falls flat on ground and stops moving
                    if self.trick_duration > 4.0 && telem.angular_speed < 0.4 && telem.speed_horiz < 0.4 {
                        self.finish_trick(telem);
                    }
                }
            }
        }

        // Smooth entry into slow-mo, punchy explosive snap-back to 1.0x on touchdown!
        // Upright on the feet the trick is over for the eye, also while the body still turns too fast to count it.
        let back_on_feet = telem.feet_grounded
            && !telem.hands_grounded
            && telem.torso_up_dot > 0.58
            && !telem.in_cartwheel_rebound;
        let target_scale = if self.is_mid_trick() && !self.landed_shaky && !bracing && !back_on_feet {
            Self::slowmo_scale_for_experience(self.experience)
        } else {
            1.0
        };
        let blend_rate = if self.is_mid_trick() { 13.0 } else { 34.0 };
        let blend = (real_dt * blend_rate).clamp(0.0, 1.0);
        self.time_scale += (target_scale - self.time_scale) * blend;
    }

    fn start_trick(&mut self, phase: TrickPhase, telem: &PhysicsTelemetry, input: &LimbInput) {
        self.phase = phase;
        self.flip_deg = 0.0;
        self.twist_deg = 0.0;
        self.pitch_back_deg = 0.0;
        self.pitch_fwd_deg = 0.0;
        self.roll_deg = 0.0;
        (self.flight, self.best_flight) = ([0.0; 4], [0.0; 4]);
        self.in_flight = false;
        self.had_hand_plant = phase == TrickPhase::HandPlantEntry;
        self.had_swing_kick_takeoff = (input.kick_left || input.kick_right) && !self.had_hand_plant;
        self.peak_height = telem.pelvis_pos[1];
        self.min_torso_up_dot = telem.torso_up_dot;
        self.shaky_landing = false;
        self.trick_duration = 0.0;
        self.air_time = 0.0;
        self.grounded_settle_time = 0.0;
    }

    fn finish_trick(&mut self, telem: &PhysicsTelemetry) {
        let clean_landing =
            telem.feet_grounded && telem.torso_up_dot > 0.45 && !self.shaky_landing;
        let inverted = self.min_torso_up_dot < 0.25;

        // Forward into the twist with the body never far from level is a butterfly twist. Head first
        // over, or backward, it is a corkscrew. (A level body circles round while it twists, which
        // adds up to as many degrees as a flip.)
        let level = self.min_torso_up_dot > -MOST_BELOW_LEVEL && self.pitch_fwd_deg > self.pitch_back_deg;

        let [flip, twist, backward, sideways] = self.best_flight;
        // (With a full twist it goes over backward. In a cart-front the half turn comes first, and then it goes forward.)
        let full = backward > MOSTLY_BACKWARD && twist >= FULL_AFTER_HANDS_DEG;
        let back_tuck = backward > MOSTLY_BACKWARD && backward > flip * 0.75 && twist < 130.0;
        let recognized = if self.had_hand_plant && flip >= 210.0 && full {
            Some(RecognizedTrick::CartFull)
        } else if self.had_hand_plant && flip >= 210.0 && back_tuck {
            // Round-off back tuck out of a cartwheel (backward somersault without twist).
            Some(RecognizedTrick::Backflip)
        } else if self.had_hand_plant && flip >= 210.0 && twist >= HALF_AFTER_HANDS_DEG {
            Some(RecognizedTrick::CartFront)
        } else if self.had_hand_plant && flip >= 210.0 && sideways > backward.abs() * 1.15 {
            // Straight out of a cartwheel, with the body sideways all the way.
            Some(RecognizedTrick::Sideflip)
        } else if self.had_wall_kick && (self.flip_deg >= 165.0 || self.twist_deg >= 220.0) {
            Some(RecognizedTrick::WallKickFlip)
        } else if !self.had_hand_plant
            && inverted
            && !level
            && self.flip_deg >= 200.0
            && self.twist_deg >= FULL_TWIST_DEG
        {
            Some(RecognizedTrick::Corkscrew)
        } else if !self.had_hand_plant
            && self.twist_deg >= FULL_TWIST_DEG
            && self.min_torso_up_dot < 0.55
            && (level || self.flip_deg < 200.0)
        {
            Some(RecognizedTrick::ButterflyTwist)
        } else if self.had_hand_plant
            && (self.flip_deg >= 140.0 || (self.min_torso_up_dot < -0.70 && self.flip_deg >= 115.0))
        {
            Some(RecognizedTrick::Cartwheel)
        } else if inverted && self.flip_deg >= 210.0 {
            if self.roll_deg > self.pitch_back_deg.max(self.pitch_fwd_deg) * 1.15 {
                Some(RecognizedTrick::Sideflip)
            } else if self.pitch_fwd_deg > self.pitch_back_deg * 1.15 {
                Some(RecognizedTrick::Frontflip)
            } else {
                Some(RecognizedTrick::Backflip)
            }
        } else if self.twist_deg >= FULL_TWIST_DEG {
            Some(RecognizedTrick::Twist360)
        } else if self.flip_deg >= 110.0 || self.twist_deg >= 150.0 {
            Some(RecognizedTrick::FreestyleTrick)
        } else {
            None
        };

        if let Some(trick) = recognized {
            self.award_trick(trick, clean_landing, telem);
        }

        self.phase = TrickPhase::Normal;
        self.had_hand_plant = false;
        self.had_swing_kick_takeoff = false;
        self.had_wall_kick = false;
        self.had_vault = false;
        self.had_ramp_launch = false;
        self.grounded_settle_time = 0.0;
    }

    fn award_trick(&mut self, trick: RecognizedTrick, clean_landing: bool, telem: &PhysicsTelemetry) {
        self.combo_count = self.combo_count.saturating_add(1);
        self.best_combo = self.best_combo.max(self.combo_count);
        self.combo_timer = 4.0;

        // Height, rotation, and ramp-air bonuses
        let height_bonus = ((self.peak_height.max(telem.pelvis_pos[1]) - 1.5).max(0.0) * 220.0) as u32;
        let rot_bonus = ((self.flip_deg + self.twist_deg) * 0.45) as u32;
        let ramp_bonus = if self.had_ramp_launch { 250 } else { 0 };
        let clean_mult = if clean_landing { 1.0 } else { 0.65 };

        let raw_pts = ((trick.base_points() + height_bonus + rot_bonus + ramp_bonus) as f32 * clean_mult) as u32;
        let pts = raw_pts.saturating_mul(self.combo_count.min(10));

        self.combo_score = self.combo_score.saturating_add(pts);
        self.total_score = self.total_score.saturating_add(pts);

        let grade = if clean_landing && (pts >= 1800 || self.combo_count >= 3 || (self.flip_deg >= 300.0 && self.twist_deg >= 320.0)) {
            StyleGrade::S
        } else if clean_landing && (pts >= 1000 || self.combo_count >= 2) {
            StyleGrade::A
        } else if clean_landing {
            StyleGrade::B
        } else {
            StyleGrade::C
        };

        if self.auto_xp_progression {
            let xp_gain = trick.xp_reward() * if clean_landing { 1.0 } else { 0.4 };
            self.experience = (self.experience + xp_gain).clamp(0.0, 100.0);
        }

        let completed = CompletedTrick {
            trick,
            flip_deg: self.flip_deg,
            twist_deg: self.twist_deg,
            had_hand_plant: self.had_hand_plant,
            peak_height: self.peak_height.max(telem.pelvis_pos[1]),
            min_torso_up_dot: self.min_torso_up_dot,
            clean_landing,
            points: pts,
            combo_index: self.combo_count,
            grade,
        };
        self.last_completed = Some(completed.clone());
        self.completed_history.push(completed);
        self.callout_timer = 2.8;
        self.just_completed_trick = true;
    }
}
