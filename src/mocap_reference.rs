//! Motion-capture reference cycle for grounded locomotion (issue #1).
//!
//! A reference cycle is one averaged gait cycle baked offline from a mocap clip by
//! `scripts/bake_mocap_run.py`. It stores, per phase sample, the ragdoll joint targets in the
//! same conventions as `ParkourWorld::measure_joint_angles` (nalgebra Euler roll/pitch/yaw of
//! `q_parent^-1 * q_child`; knee flexion negative, elbow flexion positive), plus pelvis height
//! offset and foot contact flags. Phase 0 is the left foot strike.
//!
//! The subconscious layer samples it by gait phase and uses the result as joint motor targets,
//! so the ragdoll's motors track recorded human motion instead of hand-written sine curves.

/// Number of numeric columns after `phase` in a baked cycle CSV.
const COLS: usize = 23;

/// Ragdoll joint targets at one phase of the reference cycle.
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct RefPose {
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
    /// Pelvis height relative to the clip's mean running pelvis height (m).
    pub pelvis_dy: f32,
    /// Whether each foot is on the ground at this phase `[left, right]`.
    pub contact: [bool; 2],
}

/// One baked, looping gait cycle.
#[derive(Debug, Clone)]
pub struct RunCycle {
    samples: Vec<([f32; COLS], [bool; 2])>,
    /// Duration of one cycle (two steps) in the clip (s).
    pub cycle_time: f32,
    /// Distance covered in one cycle in the clip (m).
    pub stride_length: f32,
    /// Running speed of the clip (m/s).
    pub speed: f32,
    /// Hip-to-ankle length of the captured actor (m).
    pub leg_length: f32,
    /// Mean pelvis height above the floor in the clip (m).
    pub pelvis_height: f32,
}

/// Baked 100STYLE neutral forward run (a ~1.5 m/s jog), CC BY 4.0: see `assets/mocap/CREDITS.md`.
pub const NEUTRAL_RUN_CSV: Option<&str> =
    Some(include_str!("../assets/mocap/run_neutral_cycle.csv"));

fn header_value(line: &str, key: &str) -> Option<f32> {
    line.split_whitespace()
        .find_map(|kv| kv.strip_prefix(key)?.strip_prefix('=')?.parse().ok())
}

impl RunCycle {
    /// Parses a `*_cycle.csv` written by `scripts/bake_mocap_run.py`.
    pub fn parse(csv: &str) -> Result<Self, String> {
        let mut cycle = RunCycle {
            samples: Vec::new(),
            cycle_time: 0.0,
            stride_length: 0.0,
            speed: 0.0,
            leg_length: 0.0,
            pelvis_height: 0.0,
        };
        let mut saw_header = false;
        for (n, line) in csv.lines().enumerate() {
            let line = line.trim();
            if line.is_empty() {
                continue;
            }
            if let Some(meta) = line.strip_prefix('#') {
                cycle.cycle_time = header_value(meta, "cycle_time").unwrap_or(cycle.cycle_time);
                cycle.stride_length =
                    header_value(meta, "stride_length").unwrap_or(cycle.stride_length);
                cycle.speed = header_value(meta, "speed").unwrap_or(cycle.speed);
                cycle.leg_length = header_value(meta, "leg_length").unwrap_or(cycle.leg_length);
                cycle.pelvis_height =
                    header_value(meta, "pelvis_height").unwrap_or(cycle.pelvis_height);
                continue;
            }
            if !saw_header {
                saw_header = true;
                if line.starts_with("phase") {
                    continue;
                }
            }
            let fields: Vec<&str> = line.split(',').collect();
            if fields.len() != COLS + 3 {
                return Err(format!(
                    "line {}: expected {} fields, got {}",
                    n + 1,
                    COLS + 3,
                    fields.len()
                ));
            }
            let mut vals = [0.0_f32; COLS];
            for (k, v) in vals.iter_mut().enumerate() {
                *v = fields[k + 1]
                    .trim()
                    .parse()
                    .map_err(|e| format!("line {}: {e}", n + 1))?;
            }
            let flag = |s: &str| s.trim() == "1";
            cycle
                .samples
                .push((vals, [flag(fields[COLS + 1]), flag(fields[COLS + 2])]));
        }
        if cycle.samples.len() < 4 {
            return Err("reference cycle needs at least 4 samples".into());
        }
        if cycle.stride_length <= 0.0 || cycle.cycle_time <= 0.0 {
            return Err("reference cycle header lacks stride_length / cycle_time".into());
        }
        Ok(cycle)
    }

    /// Joint targets at cycle phase `p` (wraps; 0 = left foot strike), linearly interpolated.
    pub fn sample(&self, p: f32) -> RefPose {
        let n = self.samples.len();
        let x = p.rem_euclid(1.0) * n as f32;
        let i0 = (x.floor() as usize) % n;
        let i1 = (i0 + 1) % n;
        let u = x - x.floor();
        let (a, ca) = &self.samples[i0];
        let (b, cb) = &self.samples[i1];
        let mut v = [0.0_f32; COLS];
        for k in 0..COLS {
            v[k] = a[k] + (b[k] - a[k]) * u;
        }
        let c = if u < 0.5 { *ca } else { *cb };
        RefPose {
            spine: [v[0], v[1], v[2]],
            neck: [v[3], v[4], v[5]],
            l_shoulder: [v[6], v[7], v[8]],
            l_elbow_x: v[9],
            r_shoulder: [v[10], v[11], v[12]],
            r_elbow_x: v[13],
            l_hip: [v[14], v[15], v[16]],
            l_knee_x: v[17],
            r_hip: [v[18], v[19], v[20]],
            r_knee_x: v[21],
            pelvis_dy: v[22],
            contact: c,
        }
    }

    /// Stride length (m, one full cycle) the ragdoll should use at `speed` (m/s), scaled from the
    /// clip by leg length and by speed with the exponent measured for trained runners
    /// (stride length grows roughly as speed^0.74 between 3.9 and 6.4 m/s, Burns et al. 2021).
    pub fn stride_length_at(&self, speed: f32, leg_length: f32) -> f32 {
        let leg_scale = if self.leg_length > 0.0 {
            leg_length / self.leg_length
        } else {
            1.0
        };
        let speed_ratio = (speed / self.speed.max(0.1)).clamp(0.25, 2.5);
        self.stride_length * leg_scale * speed_ratio.powf(0.74)
    }
}

/// Converts the game's gait clock (radians; left hip furthest forward at pi/2) to a reference
/// cycle phase in `[0, 1)` with 0 at the left foot strike.
pub fn cycle_phase_from_gait(gait_phase: f32) -> f32 {
    ((gait_phase - std::f32::consts::FRAC_PI_2) / std::f32::consts::TAU).rem_euclid(1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_neutral_run_parses() {
        let c = RunCycle::parse(NEUTRAL_RUN_CSV.unwrap()).unwrap();
        assert!(c.speed > 1.0 && c.speed < 3.0, "{c:?}");
        let p = c.sample(0.0);
        assert!(
            p.contact[0] && !p.contact[1],
            "left foot strikes at phase 0: {p:?}"
        );
        assert!(p.l_knee_x < 0.0 && p.l_elbow_x > 0.0);
    }

    fn tiny() -> String {
        let mut s = String::from("# source=test fps=60 cycles=3 cycle_time=0.7000\n");
        s.push_str("# stride_length=2.8000 speed=4.0000 leg_length=0.9000 pelvis_height=0.9500\n");
        s.push_str("phase,a\n");
        for i in 0..4 {
            let mut row = vec![format!("{}", i as f32 / 4.0)];
            for k in 0..COLS {
                row.push(format!("{}", if k == 14 { i as f32 * 0.1 } else { 0.0 }));
            }
            row.push(if i < 2 { "1".into() } else { "0".into() });
            row.push(if i >= 2 { "1".into() } else { "0".into() });
            s.push_str(&row.join(","));
            s.push('\n');
        }
        s
    }

    #[test]
    fn parses_header_and_interpolates_with_wraparound() {
        let c = RunCycle::parse(&tiny()).unwrap();
        assert_eq!(c.stride_length, 2.8);
        assert_eq!(c.speed, 4.0);
        assert!((c.sample(0.125).l_hip[0] - 0.05).abs() < 1e-6);
        // Between the last sample (0.3) and the first (0.0) again.
        assert!((c.sample(0.875).l_hip[0] - 0.15).abs() < 1e-6);
        assert_eq!(c.sample(0.1).contact, [true, false]);
        assert_eq!(c.sample(0.6).contact, [false, true]);
    }

    #[test]
    fn stride_scales_with_leg_and_speed() {
        let c = RunCycle::parse(&tiny()).unwrap();
        assert!((c.stride_length_at(4.0, 0.9) - 2.8).abs() < 1e-5);
        assert!(c.stride_length_at(6.0, 0.9) > 2.8);
        assert!((c.stride_length_at(4.0, 0.45) - 1.4).abs() < 1e-5);
    }

    #[test]
    fn gait_clock_maps_left_reach_to_strike() {
        assert!(cycle_phase_from_gait(std::f32::consts::FRAC_PI_2).abs() < 1e-6);
        assert!((cycle_phase_from_gait(std::f32::consts::PI * 1.5) - 0.5).abs() < 1e-6);
    }
}
