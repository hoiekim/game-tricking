use crate::physics::{LimbInput, PhysicsTelemetry};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TrickPhase {
    Normal,
    HandPlantEntry,
    AirborneTrick,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RecognizedTrick {
    Corkscrew,
    CartFull,
    Cartwheel,
    Backflip,
    Twist360,
    FreestyleTrick,
}

impl RecognizedTrick {
    pub fn display_name(&self) -> &'static str {
        match self {
            RecognizedTrick::Corkscrew => "CORKSCREW",
            RecognizedTrick::CartFull => "CART-FULL",
            RecognizedTrick::Cartwheel => "CARTWHEEL",
            RecognizedTrick::Backflip => "AERIAL FLIP",
            RecognizedTrick::Twist360 => "360 TWIST",
            RecognizedTrick::FreestyleTrick => "FREESTYLE TRICK",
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
}

pub struct TrickDetector {
    /// Player Experience stat (0.0 to 100.0). Higher experience => stronger slow-motion in mid-trick.
    pub experience: f32,
    pub phase: TrickPhase,
    pub time_scale: f32,
    pub flip_deg: f32,
    pub twist_deg: f32,
    pub had_hand_plant: bool,
    pub had_swing_kick_takeoff: bool,
    pub peak_height: f32,
    pub min_torso_up_dot: f32,
    pub trick_duration: f32,
    pub air_time: f32,
    pub grounded_settle_time: f32,
    pub last_completed: Option<CompletedTrick>,
    pub completed_history: Vec<CompletedTrick>,
}

impl TrickDetector {
    pub fn new(experience: f32) -> Self {
        Self {
            experience: experience.clamp(0.0, 100.0),
            phase: TrickPhase::Normal,
            time_scale: 1.0,
            flip_deg: 0.0,
            twist_deg: 0.0,
            had_hand_plant: false,
            had_swing_kick_takeoff: false,
            peak_height: 0.0,
            min_torso_up_dot: 1.0,
            trick_duration: 0.0,
            air_time: 0.0,
            grounded_settle_time: 0.0,
            last_completed: None,
            completed_history: Vec::new(),
        }
    }

    pub fn reset_active(&mut self) {
        self.phase = TrickPhase::Normal;
        self.time_scale = 1.0;
        self.flip_deg = 0.0;
        self.twist_deg = 0.0;
        self.had_hand_plant = false;
        self.had_swing_kick_takeoff = false;
        self.peak_height = 0.0;
        self.min_torso_up_dot = 1.0;
        self.trick_duration = 0.0;
        self.air_time = 0.0;
        self.grounded_settle_time = 0.0;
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
        // Motion-based detection:
        // 1. Bending over to plant hands on the floor or an obstacle top (cartwheel / cart-full entry).
        //    Excludes upright wall-bracing so running into a wall doesn't falsely trigger slow-mo.
        let hand_plant_motion = telem.hands_grounded
            && (telem.torso_up_dot < 0.68
                || (!telem.wall_contact
                    && telem.speed_horiz > 1.0
                    && telem.height_above_ground < 0.88));

        // 2. Airborne acrobatic state (off feet + inverted/tilted or rotating fast or already in trick)
        let airborne = !telem.feet_grounded && !telem.hands_grounded;
        let acrobatic_air = airborne
            && (telem.torso_up_dot < 0.65
                || telem.angular_speed > 2.6
                || self.flip_deg > 35.0
                || self.twist_deg > 45.0
                || self.had_hand_plant);

        // 3. Running / standing normally: upright, feet on ground, no hands on ground, low spin
        let upright_grounded = telem.feet_grounded
            && !telem.hands_grounded
            && telem.torso_up_dot > 0.62
            && telem.angular_speed < 3.0;

        match self.phase {
            TrickPhase::Normal => {
                if hand_plant_motion {
                    self.start_trick(TrickPhase::HandPlantEntry, telem, input);
                    self.had_hand_plant = true;
                } else if acrobatic_air {
                    self.start_trick(TrickPhase::AirborneTrick, telem, input);
                }
            }
            TrickPhase::HandPlantEntry | TrickPhase::AirborneTrick => {
                self.trick_duration += sim_dt;
                if telem.hands_grounded && self.air_time < 0.15 {
                    self.had_hand_plant = true;
                    self.phase = TrickPhase::HandPlantEntry;
                } else if airborne {
                    self.air_time += sim_dt;
                    self.phase = TrickPhase::AirborneTrick;
                }

                // Integrate observed physical rotation angles
                self.flip_deg += telem.flip_rate.abs().to_degrees() * sim_dt;
                self.twist_deg += telem.twist_rate.abs().to_degrees() * sim_dt;
                self.peak_height = self.peak_height.max(telem.pelvis_pos[1]);
                self.min_torso_up_dot = self.min_torso_up_dot.min(telem.torso_up_dot);

                if upright_grounded {
                    self.grounded_settle_time += sim_dt;
                    if self.grounded_settle_time >= 0.08 {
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

        // Smoothly interpolate time_scale toward target based on mid-trick status & experience
        let target_scale = if self.is_mid_trick() {
            Self::slowmo_scale_for_experience(self.experience)
        } else {
            1.0
        };
        let blend = (real_dt * 12.0).clamp(0.0, 1.0);
        self.time_scale += (target_scale - self.time_scale) * blend;
    }

    fn start_trick(&mut self, phase: TrickPhase, telem: &PhysicsTelemetry, input: &LimbInput) {
        self.phase = phase;
        self.flip_deg = 0.0;
        self.twist_deg = 0.0;
        self.had_hand_plant = phase == TrickPhase::HandPlantEntry;
        self.had_swing_kick_takeoff = (input.kick_left || input.kick_right) && !self.had_hand_plant;
        self.peak_height = telem.pelvis_pos[1];
        self.min_torso_up_dot = telem.torso_up_dot;
        self.trick_duration = 0.0;
        self.air_time = 0.0;
        self.grounded_settle_time = 0.0;
    }

    fn finish_trick(&mut self, telem: &PhysicsTelemetry) {
        let clean_landing = telem.feet_grounded && telem.torso_up_dot > 0.45;
        let inverted = self.min_torso_up_dot < 0.25;

        let recognized = if self.had_hand_plant && self.flip_deg >= 210.0 && self.twist_deg >= 260.0 {
            Some(RecognizedTrick::CartFull)
        } else if !self.had_hand_plant
            && inverted
            && self.flip_deg >= 200.0
            && self.twist_deg >= 260.0
        {
            Some(RecognizedTrick::Corkscrew)
        } else if self.had_hand_plant && self.flip_deg >= 140.0 {
            Some(RecognizedTrick::Cartwheel)
        } else if inverted && self.flip_deg >= 220.0 {
            Some(RecognizedTrick::Backflip)
        } else if self.twist_deg >= 270.0 {
            Some(RecognizedTrick::Twist360)
        } else if self.flip_deg >= 110.0 || self.twist_deg >= 150.0 {
            Some(RecognizedTrick::FreestyleTrick)
        } else {
            None
        };

        if let Some(trick) = recognized {
            let completed = CompletedTrick {
                trick,
                flip_deg: self.flip_deg,
                twist_deg: self.twist_deg,
                had_hand_plant: self.had_hand_plant,
                peak_height: self.peak_height,
                min_torso_up_dot: self.min_torso_up_dot,
                clean_landing,
            };
            self.last_completed = Some(completed.clone());
            self.completed_history.push(completed);
        }

        self.phase = TrickPhase::Normal;
        self.had_hand_plant = false;
        self.had_swing_kick_takeoff = false;
        self.grounded_settle_time = 0.0;
    }
}
