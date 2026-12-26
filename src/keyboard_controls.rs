//! Keyboard `WASD` locomotion speed-stepping state machine:
//!
//! - Pressing any direction key from idle starts at **Walk**.
//! - Releasing and pressing the **same** direction key within [`DOUBLE_TAP_WINDOW_SECS`]
//!   steps up one pace: `Walk -> Jog`, `Jog -> Sprint` (and stays at `Sprint`).
//! - While holding any `WASD` key, pressing or releasing other direction keys keeps the
//!   current speed tier while smoothly changing direction (normalized so diagonals move
//!   at the same speed as cardinal directions).

use bevy::prelude::*;

/// Maximum interval (seconds, real time) between releasing a direction key and pressing it
/// again to step up from Walk -> Jog or Jog -> Sprint.
pub const DOUBLE_TAP_WINDOW_SECS: f32 = 0.30;

/// Grace window (seconds) for releasing a diagonal chord (`W+D`) across adjacent frames so
/// both keys in the chord count as the direction that just stopped.
const CHORD_RELEASE_WINDOW_SECS: f32 = 0.06;

/// Movement pace selected by keyboard `WASD` input.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum KeyboardPace {
    #[default]
    Walk,
    Jog,
    Sprint,
}

impl KeyboardPace {
    /// Movement input magnitude (`LimbInput::move_dir` length), matching `obstacle_cases::Pace`.
    pub fn stick(self) -> f32 {
        match self {
            KeyboardPace::Walk => 0.25,
            KeyboardPace::Jog => 0.40,
            KeyboardPace::Sprint => 1.0,
        }
    }

    /// Next faster pace when double-tapping the same direction key.
    pub fn step_up(self) -> Self {
        match self {
            KeyboardPace::Walk => KeyboardPace::Jog,
            KeyboardPace::Jog => KeyboardPace::Sprint,
            KeyboardPace::Sprint => KeyboardPace::Sprint,
        }
    }

    pub fn label(self) -> &'static str {
        match self {
            KeyboardPace::Walk => "WALK",
            KeyboardPace::Jog => "JOG",
            KeyboardPace::Sprint => "SPRINT",
        }
    }
}

/// Tracks `WASD` press/release timing to step smoothly between Walk, Jog, and Sprint.
#[derive(Resource, Debug, Clone)]
pub struct KeyboardMoveState {
    pace: KeyboardPace,
    was_holding_any: bool,
    pace_before_idle: KeyboardPace,
    idle_elapsed: f32,
    /// Keys that were active right before transitioning to idle (for same-key double-tap).
    stopped_keys: [bool; 4],
    /// Seconds since each key `[W, A, S, D]` was last released (`INFINITY` when held or cleared).
    last_released_elapsed: [f32; 4],
}

impl Default for KeyboardMoveState {
    fn default() -> Self {
        Self {
            pace: KeyboardPace::Walk,
            was_holding_any: false,
            pace_before_idle: KeyboardPace::Walk,
            idle_elapsed: f32::INFINITY,
            stopped_keys: [false; 4],
            last_released_elapsed: [f32::INFINITY; 4],
        }
    }
}

impl KeyboardMoveState {
    /// Resets pace and tap timers back to idle/walk (e.g. after world reset or demo playback).
    pub fn reset(&mut self) {
        *self = Self::default();
    }

    /// Current active pace tier (meaningful while moving, defaults to `Walk`).
    pub fn pace(&self) -> KeyboardPace {
        self.pace
    }

    /// Reads Bevy's keyboard `ButtonInput<KeyCode>` and returns camera-relative `[right, forward]`
    /// movement scaled to the current Walk / Jog / Sprint magnitude.
    pub fn update(&mut self, keys: &ButtonInput<KeyCode>, dt: f32) -> [f32; 2] {
        const CODES: [KeyCode; 4] = [KeyCode::KeyW, KeyCode::KeyA, KeyCode::KeyS, KeyCode::KeyD];
        let pressed = CODES.map(|k| keys.pressed(k));
        let just_pressed = CODES.map(|k| keys.just_pressed(k));
        let just_released = CODES.map(|k| keys.just_released(k));
        self.update_raw(pressed, just_pressed, just_released, dt)
    }

    /// Pure frame update for `[W, A, S, D]` key states. `dt` should be real-time frame delta so
    /// mid-trick slow-motion does not stretch or distort keyboard tap intervals.
    pub fn update_raw(
        &mut self,
        pressed: [bool; 4],
        just_pressed: [bool; 4],
        just_released: [bool; 4],
        dt: f32,
    ) -> [f32; 2] {
        let dt = dt.max(0.0);

        for k in 0..4 {
            if just_released[k] {
                self.last_released_elapsed[k] = 0.0;
            } else if !pressed[k] && self.last_released_elapsed[k].is_finite() {
                self.last_released_elapsed[k] += dt;
            }
        }

        let holding_any = pressed.iter().any(|&p| p);

        if !holding_any {
            if self.was_holding_any {
                self.pace_before_idle = self.pace;
                self.idle_elapsed = 0.0;
                self.stopped_keys = std::array::from_fn(|k| {
                    just_released[k]
                        || self.last_released_elapsed[k] <= CHORD_RELEASE_WINDOW_SECS
                });
            } else if self.idle_elapsed.is_finite() {
                self.idle_elapsed += dt;
            }
            self.was_holding_any = false;
            return [0.0, 0.0];
        }

        if !self.was_holding_any {
            // Starting to move from idle: upgrade pace only if a newly pressed key matches the
            // same direction key released within the short double-tap interval.
            let same_key_quick_repress = self.idle_elapsed <= DOUBLE_TAP_WINDOW_SECS
                && (0..4).any(|k| {
                    (just_pressed[k] || pressed[k])
                        && self.stopped_keys[k]
                        && self.last_released_elapsed[k] <= DOUBLE_TAP_WINDOW_SECS
                });
            self.pace = if same_key_quick_repress {
                self.pace_before_idle.step_up()
            } else {
                KeyboardPace::Walk
            };
            self.idle_elapsed = f32::INFINITY;
            self.stopped_keys = [false; 4];
        }
        // When `self.was_holding_any` is already true, pressing or releasing additional WASD keys
        // preserves `self.pace` while changing direction.

        for k in 0..4 {
            if pressed[k] {
                self.last_released_elapsed[k] = f32::INFINITY;
            }
        }
        self.was_holding_any = true;

        let mut dx = 0.0_f32;
        let mut dy = 0.0_f32;
        if pressed[0] {
            dy += 1.0; // W
        }
        if pressed[2] {
            dy -= 1.0; // S
        }
        if pressed[3] {
            dx += 1.0; // D
        }
        if pressed[1] {
            dx -= 1.0; // A
        }

        let len = (dx * dx + dy * dy).sqrt();
        if len < 1e-5 {
            [0.0, 0.0]
        } else {
            let scale = self.pace.stick() / len;
            [dx * scale, dy * scale]
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const W: usize = 0;
    const A: usize = 1;
    const S: usize = 2;
    const D: usize = 3;

    fn step(
        st: &mut KeyboardMoveState,
        prev: &mut [bool; 4],
        now: [bool; 4],
        dt: f32,
    ) -> [f32; 2] {
        let jp = std::array::from_fn(|i| now[i] && !prev[i]);
        let jr = std::array::from_fn(|i| !now[i] && prev[i]);
        *prev = now;
        st.update_raw(now, jp, jr, dt)
    }

    fn key(idx: usize) -> [bool; 4] {
        let mut arr = [false; 4];
        arr[idx] = true;
        arr
    }

    fn mag(v: [f32; 2]) -> f32 {
        (v[0] * v[0] + v[1] * v[1]).sqrt()
    }

    #[test]
    fn first_press_walks_then_quick_same_key_steps_up_to_jog_and_sprint() {
        let mut st = KeyboardMoveState::default();
        let mut prev = [false; 4];

        // Single press W -> Walk
        let out = step(&mut st, &mut prev, key(W), 0.016);
        assert_eq!(st.pace(), KeyboardPace::Walk);
        assert!((mag(out) - KeyboardPace::Walk.stick()).abs() < 1e-5);
        assert!(out[1] > 0.0);

        // Hold W for 1 second -> stays Walk
        for _ in 0..60 {
            let out = step(&mut st, &mut prev, key(W), 1.0 / 60.0);
            assert_eq!(st.pace(), KeyboardPace::Walk);
            assert!((mag(out) - KeyboardPace::Walk.stick()).abs() < 1e-5);
        }

        // Release W, wait 0.12s, press W -> Jog
        let out = step(&mut st, &mut prev, [false; 4], 0.016);
        assert_eq!(out, [0.0, 0.0]);
        step(&mut st, &mut prev, [false; 4], 0.12);
        let out = step(&mut st, &mut prev, key(W), 0.016);
        assert_eq!(st.pace(), KeyboardPace::Jog);
        assert!((mag(out) - KeyboardPace::Jog.stick()).abs() < 1e-5);

        // Release W, wait 0.12s, press W -> Sprint
        step(&mut st, &mut prev, [false; 4], 0.016);
        step(&mut st, &mut prev, [false; 4], 0.12);
        let out = step(&mut st, &mut prev, key(W), 0.016);
        assert_eq!(st.pace(), KeyboardPace::Sprint);
        assert!((mag(out) - KeyboardPace::Sprint.stick()).abs() < 1e-5);

        // Quick release + re-press while sprinting stays at Sprint
        step(&mut st, &mut prev, [false; 4], 0.016);
        step(&mut st, &mut prev, [false; 4], 0.10);
        let out = step(&mut st, &mut prev, key(W), 0.016);
        assert_eq!(st.pace(), KeyboardPace::Sprint);
        assert!((mag(out) - KeyboardPace::Sprint.stick()).abs() < 1e-5);
    }

    #[test]
    fn long_pause_or_different_key_after_release_resets_to_walk() {
        let mut st = KeyboardMoveState::default();
        let mut prev = [false; 4];

        // Walk -> release -> quick repress -> Jog
        step(&mut st, &mut prev, key(W), 0.016);
        step(&mut st, &mut prev, [false; 4], 0.016);
        step(&mut st, &mut prev, key(W), 0.10);
        assert_eq!(st.pace(), KeyboardPace::Jog);

        // Release W, pause longer than DOUBLE_TAP_WINDOW_SECS -> back to Walk
        step(&mut st, &mut prev, [false; 4], 0.016);
        step(&mut st, &mut prev, [false; 4], DOUBLE_TAP_WINDOW_SECS + 0.05);
        step(&mut st, &mut prev, key(W), 0.016);
        assert_eq!(st.pace(), KeyboardPace::Walk);

        // Release W, immediately press D (different key) -> stays Walk (does NOT jog)
        step(&mut st, &mut prev, [false; 4], 0.016);
        let out = step(&mut st, &mut prev, key(D), 0.05);
        assert_eq!(st.pace(), KeyboardPace::Walk);
        assert!((out[0] - KeyboardPace::Walk.stick()).abs() < 1e-5);
    }

    #[test]
    fn holding_any_key_while_pressing_another_keeps_speed_and_changes_direction() {
        let mut st = KeyboardMoveState::default();
        let mut prev = [false; 4];

        // Ramp to Jog on W
        step(&mut st, &mut prev, key(W), 0.016);
        step(&mut st, &mut prev, [false; 4], 0.016);
        step(&mut st, &mut prev, key(W), 0.08);
        assert_eq!(st.pace(), KeyboardPace::Jog);

        // Press D while still holding W -> diagonal Jog (normalized!)
        let out = step(&mut st, &mut prev, [true, false, false, true], 0.016);
        assert_eq!(st.pace(), KeyboardPace::Jog);
        assert!((mag(out) - KeyboardPace::Jog.stick()).abs() < 1e-5);
        assert!(out[0] > 0.0 && out[1] > 0.0);

        // Release W while holding D -> right Jog
        let out = step(&mut st, &mut prev, key(D), 0.016);
        assert_eq!(st.pace(), KeyboardPace::Jog);
        assert!((out[0] - KeyboardPace::Jog.stick()).abs() < 1e-5);
        assert!(out[1].abs() < 1e-5);

        // Press S while holding D, then release D -> back Jog
        step(&mut st, &mut prev, [false, false, true, true], 0.016);
        let out = step(&mut st, &mut prev, key(S), 0.016);
        assert_eq!(st.pace(), KeyboardPace::Jog);
        assert!((out[1] + KeyboardPace::Jog.stick()).abs() < 1e-5);

        // Now double-tap S to step up from Jog -> Sprint
        step(&mut st, &mut prev, [false; 4], 0.016);
        let out = step(&mut st, &mut prev, key(S), 0.10);
        assert_eq!(st.pace(), KeyboardPace::Sprint);
        assert!((out[1] + KeyboardPace::Sprint.stick()).abs() < 1e-5);

        // Feathering A while holding S keeps Sprint and changes direction without side-effects
        step(&mut st, &mut prev, [false, true, true, false], 0.016);
        step(&mut st, &mut prev, key(S), 0.016);
        let out = step(&mut st, &mut prev, [false, true, true, false], 0.05);
        assert_eq!(st.pace(), KeyboardPace::Sprint);
        assert!((mag(out) - KeyboardPace::Sprint.stick()).abs() < 1e-5);
    }

    #[test]
    fn steering_taps_while_walking_do_not_accidentally_jog() {
        let mut st = KeyboardMoveState::default();
        let mut prev = [false; 4];

        // Walk forward holding W, tap A twice quickly to steer left
        step(&mut st, &mut prev, key(W), 0.016);
        step(&mut st, &mut prev, [true, true, false, false], 0.05);
        step(&mut st, &mut prev, key(W), 0.05);
        step(&mut st, &mut prev, [true, true, false, false], 0.05);
        assert_eq!(st.pace(), KeyboardPace::Walk);

        // Release A, walk 0.15s on W alone, then release W and quickly press A -> must NOT jog
        step(&mut st, &mut prev, key(W), 0.016);
        step(&mut st, &mut prev, key(W), 0.15);
        step(&mut st, &mut prev, [false; 4], 0.016);
        step(&mut st, &mut prev, key(A), 0.08);
        assert_eq!(st.pace(), KeyboardPace::Walk);
    }

    #[test]
    fn diagonal_chord_double_tap_steps_up() {
        let mut st = KeyboardMoveState::default();
        let mut prev = [false; 4];

        // Walk diagonally (W + D)
        step(&mut st, &mut prev, [true, false, false, true], 0.016);
        assert_eq!(st.pace(), KeyboardPace::Walk);
        // Release W one frame before D
        step(&mut st, &mut prev, key(D), 0.016);
        step(&mut st, &mut prev, [false; 4], 0.016);
        // Quickly re-press W then D
        step(&mut st, &mut prev, key(W), 0.10);
        let out = step(&mut st, &mut prev, [true, false, false, true], 0.016);
        assert_eq!(st.pace(), KeyboardPace::Jog);
        assert!((mag(out) - KeyboardPace::Jog.stick()).abs() < 1e-5);
    }
}
