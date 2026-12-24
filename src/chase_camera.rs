//! How the camera and the movement control work together during play.
//!
//! The camera swings round to stay behind the character, and the movement control is read relative
//! to the camera. Feeding one straight into the other would be a loop: a key held to the side
//! turns the character, which turns the camera, which turns the character again, faster and faster
//! at low speed. So the two are kept apart:
//!
//! - **Heading** (`steer`): pressing or moving the control picks a heading relative to the current
//!   view, exactly as before. While the control is then held still, the heading no longer depends
//!   on the camera. It stays put for forward and back, and turns at a gentle fixed rate for a
//!   control held to the side, so the run becomes a wide curve.
//! - **Camera** (`follow`): the orbit eases round behind the character and never feeds back.
//!
//! Angles are yaws in radians as in `ParkourWorld::facing_yaw`: 0 looks along -Z, positive turns
//! left. The orbit yaw is the direction the camera looks, so "behind" is orbit yaw = facing yaw.

use std::f32::consts::PI;

/// How fast a control held fully to the side keeps curving the run, once the camera is behind
/// (rad/s). At a sprint that is a circle of about 8 m radius, well inside what the runner's turn
/// limit allows.
pub const CURVE_RATE: f32 = 0.75;
/// Speed (m/s) from which the held curve reaches `CURVE_RATE`; nothing turns on the spot.
pub const CURVE_FULL_SPEED: f32 = 2.0;
/// How quickly the curve builds up and dies away (s).
pub const CURVE_EASE: f32 = 0.4;
/// Fastest camera swing (rad/s).
pub const SWING_MAX_RATE: f32 = 2.2;
/// Camera swing speed per radian still to go (1/s), and how quickly the swing speeds up (s).
pub const SWING_GAIN: f32 = 3.0;
pub const SWING_EASE: f32 = 0.10;
/// After moving the camera by hand, how long it stays where it was put (s).
pub const HAND_HOLD: f32 = 2.0;
/// Time off the ground (s) after which the camera stops swinging: a stride or a bump is shorter.
pub const AIR_GRACE: f32 = 0.15;
/// Wobble of the thumb on the stick that doesn't count as a new direction (rad).
pub const STICK_SLACK: f32 = 0.10;
/// Change of direction from one frame to the next that must be a new key or a flick (rad).
pub const STICK_JUMP: f32 = 0.35;
/// How far (rad) the picture may still be from behind for forward to mean straight on.
pub const FORWARD_ON: f32 = 0.7;
/// How far the view pans per radian the player turns the head.
pub const PAN_PER_NECK: f32 = 1.15;
/// How quickly (s) the view pans with the head, and the pan (rad) left when the
/// head counts as looking ahead again.
pub const PAN_EASE: f32 = 0.11;
pub const PAN_DONE: f32 = 0.05;

/// Wraps an angle to -PI..PI.
pub fn wrap(a: f32) -> f32 {
    let r = (a + PI).rem_euclid(2.0 * PI) - PI;
    if r.is_finite() { r } else { 0.0 }
}

/// What the character is doing, as far as the camera and the steering care.
#[derive(Debug, Clone, Copy, Default)]
pub struct Motion {
    pub facing_yaw: f32,
    /// Horizontal speed (m/s).
    pub speed: f32,
    pub grounded: bool,
    /// In a trick: the camera and the heading hold still.
    pub in_trick: bool,
    /// Falling, lying or getting up: the control does nothing and is read afresh afterwards.
    pub fallen: bool,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct ChaseCamera {
    /// Where the held control sends the character. `None` while it is released.
    heading: Option<f32>,
    /// Direction of the control (0 forward, positive left) that `heading` was picked for.
    stick: f32,
    /// Rate at which a held side input is curving the run now (rad/s).
    curve: f32,
    /// How strongly the camera follows (0..1), set by the control. It outlasts a release, so a
    /// swing that has begun is finished.
    pull: f32,
    /// Speed of the camera's swing (rad/s).
    swing_rate: f32,
    hand_hold: f32,
    air_time: f32,
    head_pan: f32,
}

impl ChaseCamera {
    /// The player moved the camera by hand by `delta_yaw` (0 while only holding the button).
    /// The heading goes with it, as steering with the mouse always did.
    pub fn moved_by_hand(&mut self, delta_yaw: f32) {
        if let Some(h) = &mut self.heading {
            *h = wrap(*h + delta_yaw);
        }
        self.hand_hold = HAND_HOLD;
        self.pull = 0.0;
        self.swing_rate = 0.0;
    }

    /// `neck_yaw` is how far the head is turned on the body; returns how far to pan the view off
    /// the orbit. While the player turns the head (`by_player`, Q/E) the view pans with it, a run
    /// turns with the view, and the camera doesn't chase: the pan is measured from the body, so
    /// chasing would spin both. A runner also looks into a turn by themselves; that would only
    /// pull the camera off their back, so it doesn't count.
    pub fn head_panned(&mut self, neck_yaw: f32, by_player: bool, dt: f32) -> f32 {
        let before = self.head_pan;
        let target = if by_player { neck_yaw * PAN_PER_NECK } else { 0.0 };
        self.head_pan += (target - before) * (1.0 - (-dt / PAN_EASE).exp());
        if !by_player && self.head_pan.abs() < PAN_DONE {
            self.head_pan = 0.0;
        }
        if let Some(h) = &mut self.heading {
            *h = wrap(*h + self.head_pan - before);
        }
        self.head_pan
    }

    fn held_by_player(&self) -> bool {
        self.hand_hold > 0.0 || self.head_pan != 0.0
    }

    /// Forget the control and any swing under way (scripted demos).
    pub fn release(&mut self) {
        *self = Self { head_pan: self.head_pan, ..Self::default() };
    }

    /// Turns the player's `[right, forward]` control into `LimbInput::move_dir`
    /// (`[world_x, -world_z]`). `view_yaw` is the direction the picture on screen looks and
    /// `orbit_yaw` the one the camera is heading for.
    pub fn steer(&mut self, raw: [f32; 2], view_yaw: f32, orbit_yaw: f32, m: Motion, dt: f32) -> [f32; 2] {
        let mag = (raw[0] * raw[0] + raw[1] * raw[1]).sqrt().min(1.0);
        if mag < 1e-3 {
            self.heading = None;
            self.curve = 0.0;
            return [0.0, 0.0];
        }
        let stick = (-raw[0]).atan2(raw[1]);
        if m.fallen {
            self.heading = None;
        }
        // Forward means on along the way the character faces while the camera is still coming round
        // behind them; the picture's own forward would turn the run back a little.
        let off = wrap(m.facing_yaw - view_yaw);
        let coming = self.pull > 0.0 && !self.held_by_player() && off.abs() < FORWARD_ON;
        let view_yaw = if stick.abs() < STICK_SLACK && coming { view_yaw + off } else { view_yaw };
        let mut h = match self.heading {
            None => {
                self.stick = stick;
                self.curve = 0.0;
                wrap(view_yaw + stick)
            }
            Some(h) => self.restick(h, stick, view_yaw),
        };

        // Forward and back run straight. Sideways keeps curving, once the camera has come round
        // so that "sideways" on the screen is still the way the run is bending.
        self.pull = follow_strength(self.stick);
        let steady = m.grounded && !m.in_trick && !self.held_by_player();
        let behind = (1.0 - wrap(m.facing_yaw - orbit_yaw).abs()).clamp(0.0, 1.0);
        // Nor before the character has made the turn it was asked for: a sprinter takes over a
        // second to come round, and the heading must not run away from them.
        let turned = (1.0 - 2.0 * wrap(h - m.facing_yaw).abs()).clamp(0.0, 1.0);
        let want = if steady {
            let speed = (m.speed / CURVE_FULL_SPEED).min(1.0);
            CURVE_RATE * self.stick.sin() * self.pull * behind * turned * speed
        } else {
            0.0
        };
        self.curve += (want - self.curve) * (1.0 - (-dt / CURVE_EASE).exp());
        if steady {
            h = wrap(h + self.curve * dt);
        }
        self.heading = Some(h);
        [-h.sin() * mag, h.cos() * mag]
    }

    /// The heading after the control moved to `stick`.
    fn restick(&mut self, h: f32, stick: f32, view_yaw: f32) -> f32 {
        let moved = wrap(stick - self.stick);
        let turn = wrap(view_yaw + stick - h);
        // Easing off a held curve (from right towards forward, say) must not turn the character
        // further the way it was already curving. A half turn has no such side.
        let agrees = moved * turn > 0.0 || moved.abs() > 1.75 || turn.abs() > 2.6;
        if moved.abs() > STICK_JUMP {
            self.stick = stick;
            return if agrees { wrap(h + turn) } else { h };
        }
        let past = moved.abs() - STICK_SLACK;
        if past <= 0.0 {
            return h;
        }
        self.stick = wrap(self.stick + past * moved.signum());
        if agrees { wrap(h + turn.clamp(-2.0 * past, 2.0 * past)) } else { h }
    }

    /// The new orbit yaw: swings the camera round behind the character.
    pub fn follow(&mut self, orbit_yaw: f32, m: Motion, dt: f32) -> f32 {
        self.hand_hold = (self.hand_hold - dt).max(0.0);
        self.air_time = if m.grounded { 0.0 } else { self.air_time + dt };
        if m.fallen || m.in_trick || self.air_time > AIR_GRACE {
            // Wait for the next steps: a trick or a get up can leave the character facing any way.
            self.pull = 0.0;
        }
        let to_facing = wrap(m.facing_yaw - orbit_yaw);
        // Follow the turn the character is making, never past where it is going.
        let to_go = match self.heading.map(|h| wrap(h - orbit_yaw)) {
            Some(to_heading) if to_heading * to_facing <= 0.0 => 0.0,
            Some(to_heading) if to_heading.abs() < to_facing.abs() => to_heading,
            _ => to_facing,
        };
        let want = if self.held_by_player() {
            0.0
        } else {
            self.pull * (SWING_GAIN * to_go + self.curve).clamp(-SWING_MAX_RATE, SWING_MAX_RATE)
        };
        self.swing_rate += (want - self.swing_rate) * (1.0 - (-dt / SWING_EASE).exp());
        orbit_yaw + self.swing_rate * dt
    }
}

/// How strongly the camera follows for a control pointing `stick` from forward: fully for forward
/// and sideways, not at all straight back, so the player can run towards the camera.
pub fn follow_strength(stick: f32) -> f32 {
    let t = ((170f32.to_radians() - stick.abs()) / 60f32.to_radians()).clamp(0.0, 1.0);
    t * t * (3.0 - 2.0 * t)
}
