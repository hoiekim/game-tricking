//! Gait metrics for steady-state locomotion, computed from per-frame samples.
//!
//! These are the numeric checks from issue #1: foot skate during contact, contact/flight timing,
//! step frequency and length, pelvis drop during stance, and how much external "assist" force
//! carries the body. They are deliberately engine-agnostic (plain arrays), so the same code can
//! score a simulated run and a motion-capture reference clip.
//!
//! Definitions:
//! - **Contact** follows NVIDIA Kimodo's foot-skate benchmark: a foot is in contact on frame `i`
//!   when its height above the ground is below [`CONTACT_HEIGHT`] on frame `i` and frame `i + 1`.
//! - **Skate** is the horizontal foot speed on contact frames; a frame "skates" when that speed is
//!   above [`SKATE_SPEED`].
//! - **Duty factor** is contact time divided by stride time (two steps).

/// Foot height (m) above the ground below which the foot counts as touching it.
pub const CONTACT_HEIGHT: f32 = 0.05;
/// Horizontal foot speed (m/s) during contact above which a frame counts as skating.
pub const SKATE_SPEED: f32 = 0.2;

/// One sample of a locomotion recording.
#[derive(Debug, Clone, Copy, Default)]
pub struct GaitFrame {
    /// Time of the sample (s).
    pub t: f32,
    /// World position of the left and right foot (m, +Y up).
    pub foot_pos: [[f32; 3]; 2],
    /// Ground height beneath each foot (m).
    pub ground_y: [f32; 2],
    /// World position of the pelvis (m).
    pub pelvis_pos: [f32; 3],
    /// External support force applied to the body this frame (N). Zero for mocap.
    pub assist_force: [f32; 3],
}

/// One continuous ground contact of one foot.
#[derive(Debug, Clone, Copy)]
pub struct ContactSegment {
    pub foot: usize,
    /// First and last frame index of the contact (inclusive).
    pub start: usize,
    pub end: usize,
}

/// Summary of a steady-state run.
#[derive(Debug, Clone, Copy, Default)]
pub struct GaitStats {
    /// Mean horizontal speed of the pelvis (m/s).
    pub speed: f32,
    /// Mean horizontal foot speed on contact frames (m/s).
    pub skate_mean: f32,
    /// Share of contact frames whose horizontal foot speed is above [`SKATE_SPEED`].
    pub skate_ratio: f32,
    /// Mean duration of one foot contact (s).
    pub contact_time: f32,
    /// Mean time between one foot leaving the ground and the other foot striking (s).
    /// Negative values mean the feet overlap (double support, i.e. walking).
    pub flight_time: f32,
    /// Contact time / stride time.
    pub duty_factor: f32,
    /// Foot strikes per second, both feet counted.
    pub step_freq: f32,
    /// Mean distance between consecutive foot strikes along the direction of travel (m).
    pub step_length: f32,
    /// Mean pelvis drop from foot strike to its lowest point during that contact (m).
    pub pelvis_drop: f32,
    /// Mean position of the pelvis low point within stance, 0 = strike, 1 = toe-off.
    pub pelvis_low_point: f32,
    /// Share of frames where both feet are in contact.
    pub double_support: f32,
    /// Share of frames where neither foot is in contact.
    pub flight_share: f32,
    /// Mean magnitude of the external assist force as a share of body weight.
    pub assist_share: f32,
    /// Mean magnitude of the horizontal part of the assist force as a share of body weight.
    pub assist_horiz_share: f32,
    /// Number of complete contact segments used for the timing metrics.
    pub contacts: usize,
}

/// Per-frame contact flags `[left, right]` using the two-frame height test.
pub fn contact_flags(frames: &[GaitFrame]) -> Vec<[bool; 2]> {
    let low = |f: &GaitFrame, k: usize| f.foot_pos[k][1] - f.ground_y[k] < CONTACT_HEIGHT;
    (0..frames.len())
        .map(|i| {
            let mut c = [false; 2];
            for (k, ck) in c.iter_mut().enumerate() {
                *ck = low(&frames[i], k) && frames.get(i + 1).map_or(false, |n| low(n, k));
            }
            c
        })
        .collect()
}

/// Maximal runs of contact frames for each foot, excluding runs that touch either end of the
/// recording (their true duration is unknown).
pub fn contact_segments(flags: &[[bool; 2]]) -> Vec<ContactSegment> {
    let mut segs = Vec::new();
    let n = flags.len();
    for foot in 0..2 {
        let mut i = 0;
        while i < n {
            if flags[i][foot] {
                let start = i;
                while i + 1 < n && flags[i + 1][foot] {
                    i += 1;
                }
                if start > 0 && i + 1 < n {
                    segs.push(ContactSegment {
                        foot,
                        start,
                        end: i,
                    });
                }
            }
            i += 1;
        }
    }
    segs.sort_by_key(|s| s.start);
    segs
}

fn horiz_dist(a: [f32; 3], b: [f32; 3]) -> f32 {
    ((a[0] - b[0]).powi(2) + (a[2] - b[2]).powi(2)).sqrt()
}

/// Scores a steady-state locomotion recording. `body_weight` is mass x |gravity| (N).
pub fn analyze(frames: &[GaitFrame], body_weight: f32) -> GaitStats {
    let mut st = GaitStats::default();
    let n = frames.len();
    if n < 3 {
        return st;
    }
    let flags = contact_flags(frames);
    let dur = frames[n - 1].t - frames[0].t;

    // Speed and direction of travel.
    let travel = [
        frames[n - 1].pelvis_pos[0] - frames[0].pelvis_pos[0],
        frames[n - 1].pelvis_pos[2] - frames[0].pelvis_pos[2],
    ];
    let travel_len = (travel[0].powi(2) + travel[1].powi(2)).sqrt();
    st.speed = if dur > 0.0 { travel_len / dur } else { 0.0 };
    let dir = if travel_len > 1e-4 {
        [travel[0] / travel_len, travel[1] / travel_len]
    } else {
        [0.0, 0.0]
    };

    // Skate on contact frames.
    let (mut skate_sum, mut skate_n, mut skating) = (0.0_f32, 0usize, 0usize);
    for i in 0..n - 1 {
        let dt = frames[i + 1].t - frames[i].t;
        if dt <= 0.0 {
            continue;
        }
        for foot in 0..2 {
            if flags[i][foot] {
                let v = horiz_dist(frames[i + 1].foot_pos[foot], frames[i].foot_pos[foot]) / dt;
                skate_sum += v;
                skate_n += 1;
                if v > SKATE_SPEED {
                    skating += 1;
                }
            }
        }
    }
    if skate_n > 0 {
        st.skate_mean = skate_sum / skate_n as f32;
        st.skate_ratio = skating as f32 / skate_n as f32;
    }

    // Support shares.
    let both = flags.iter().filter(|c| c[0] && c[1]).count();
    let none = flags.iter().filter(|c| !c[0] && !c[1]).count();
    st.double_support = both as f32 / n as f32;
    st.flight_share = none as f32 / n as f32;

    // Assist force while any foot is in contact.
    if body_weight > 0.0 {
        let (mut a, mut ah, mut an) = (0.0_f32, 0.0_f32, 0usize);
        for (f, c) in frames.iter().zip(&flags) {
            if c[0] || c[1] {
                let [x, y, z] = f.assist_force;
                a += (x * x + y * y + z * z).sqrt();
                ah += (x * x + z * z).sqrt();
                an += 1;
            }
        }
        if an > 0 {
            st.assist_share = a / an as f32 / body_weight;
            st.assist_horiz_share = ah / an as f32 / body_weight;
        }
    }

    // Timing from contact segments.
    let segs = contact_segments(&flags);
    st.contacts = segs.len();
    if segs.len() < 2 {
        return st;
    }
    let seg_time = |s: &ContactSegment| {
        // A contact on frames start..=end lasts until the foot lifts on frame end + 1.
        frames[(s.end + 1).min(n - 1)].t - frames[s.start].t
    };
    st.contact_time = segs.iter().map(seg_time).sum::<f32>() / segs.len() as f32;

    let strikes: Vec<&ContactSegment> = segs.iter().collect();
    let first_t = frames[strikes[0].start].t;
    let last_t = frames[strikes[strikes.len() - 1].start].t;
    if last_t > first_t {
        st.step_freq = (strikes.len() - 1) as f32 / (last_t - first_t);
    }
    st.duty_factor = st.contact_time * st.step_freq / 2.0;

    let (mut len_sum, mut len_n, mut fl_sum, mut fl_n) = (0.0_f32, 0usize, 0.0_f32, 0usize);
    for w in strikes.windows(2) {
        let (a, b) = (w[0], w[1]);
        if a.foot != b.foot {
            let pa = frames[a.start].foot_pos[a.foot];
            let pb = frames[b.start].foot_pos[b.foot];
            len_sum += (pb[0] - pa[0]) * dir[0] + (pb[2] - pa[2]) * dir[1];
            len_n += 1;
            fl_sum += frames[b.start].t - frames[(a.end + 1).min(n - 1)].t;
            fl_n += 1;
        }
    }
    if len_n > 0 {
        st.step_length = len_sum / len_n as f32;
    }
    if fl_n > 0 {
        st.flight_time = fl_sum / fl_n as f32;
    }

    let (mut drop_sum, mut low_sum) = (0.0_f32, 0.0_f32);
    for s in &segs {
        let y0 = frames[s.start].pelvis_pos[1];
        let (mut min_y, mut min_i) = (y0, s.start);
        for i in s.start..=s.end {
            if frames[i].pelvis_pos[1] < min_y {
                min_y = frames[i].pelvis_pos[1];
                min_i = i;
            }
        }
        drop_sum += y0 - min_y;
        let span = (s.end - s.start).max(1) as f32;
        low_sum += (min_i - s.start) as f32 / span;
    }
    st.pelvis_drop = drop_sum / segs.len() as f32;
    st.pelvis_low_point = low_sum / segs.len() as f32;

    st
}

/// A steady straight-line run recorded from the physics simulation.
pub struct SimRecording {
    pub frames: Vec<GaitFrame>,
    /// Rapier shin-floor contact per frame `[left, right]`.
    pub physics_contact: Vec<[bool; 2]>,
    /// Joint angles per frame: l_hip_x, l_knee_x, r_hip_x, r_knee_x, l_shoulder_x, r_shoulder_x (rad).
    pub joints: Vec<[f32; 6]>,
    /// Gait clock phase per frame (rad).
    pub gait_phase: Vec<f32>,
    /// Ragdoll mass x |gravity| (N).
    pub body_weight: f32,
    /// Rendered foot contact points (ball of the foot while planted, else ankle) after visual
    /// foot planting `[left, right]` per frame.
    pub visible_feet: Vec<[[f32; 3]; 2]>,
    /// Whether the visual foot planner has each rendered foot planted `[left, right]` per frame.
    pub visible_planted: Vec<[bool; 2]>,
}

/// Runs the ragdoll straight ahead on an empty floor with `move_dir = [0, move_mag]` and records
/// every 1/60 s frame after `warmup_s` seconds, for `seconds` seconds.
pub fn record_steady_run(move_mag: f32, warmup_s: f32, seconds: f32) -> SimRecording {
    let world =
        crate::physics::ParkourWorld::new_runway_at(rapier3d::na::Vector3::new(0.0, 0.94, 0.0));
    record_steady_run_in(world, move_mag, warmup_s, seconds)
}

/// Same as [`record_steady_run`] but in a world you set up (for example with a different
/// `run_reference`). The world should be a runway (`ParkourWorld::new_runway_at`).
pub fn record_steady_run_in(
    mut world: crate::physics::ParkourWorld,
    move_mag: f32,
    warmup_s: f32,
    seconds: f32,
) -> SimRecording {
    use crate::physics::LimbInput;

    const DT: f32 = 1.0 / 60.0;
    let body_weight = world.rig_mass() * world.gravity.norm();
    let input = LimbInput {
        move_dir: [0.0, move_mag],
        ..Default::default()
    };
    let warm = (warmup_s / DT).round() as usize;
    let total = warm + (seconds / DT).round() as usize;
    let mut rec = SimRecording {
        frames: Vec::new(),
        physics_contact: Vec::new(),
        joints: Vec::new(),
        gait_phase: Vec::new(),
        body_weight,
        visible_feet: Vec::new(),
        visible_planted: Vec::new(),
    };
    for i in 0..total {
        let telem = world.step(DT, input);
        if i < warm {
            continue;
        }
        let ja = world.measure_joint_angles();
        rec.frames.push(GaitFrame {
            t: (i - warm) as f32 * DT,
            foot_pos: [telem.left_foot_pos, telem.right_foot_pos],
            // The runway floor is flat at y = 0.
            ground_y: [0.0, 0.0],
            pelvis_pos: telem.pelvis_pos,
            assist_force: world.ground_assist_force,
        });
        rec.physics_contact.push(world.foot_floor_contacts());
        rec.joints.push([
            ja.l_hip[0],
            ja.l_knee_x,
            ja.r_hip[0],
            ja.r_knee_x,
            ja.l_shoulder[0],
            ja.r_shoulder[0],
        ]);
        rec.gait_phase.push(telem.gait_phase);
        rec.visible_feet.push(match world.foot_lock.solves {
            [Some(l), Some(r)] => [l.contact, r.contact],
            _ => [telem.left_foot_pos, telem.right_foot_pos],
        });
        rec.visible_planted.push(match world.foot_lock.solves {
            [Some(l), Some(r)] => [l.planted, r.planted],
            _ => [false, false],
        });
    }
    rec
}

impl SimRecording {
    /// Per-frame CSV with a header row.
    pub fn to_csv(&self) -> String {
        let mut out = String::from(
            "t,lfoot_x,lfoot_y,lfoot_z,rfoot_x,rfoot_y,rfoot_z,pelvis_x,pelvis_y,pelvis_z,\
             assist_x,assist_y,assist_z,l_phys_contact,r_phys_contact,gait_phase,\
             l_hip_x,l_knee_x,r_hip_x,r_knee_x,l_shoulder_x,r_shoulder_x\n",
        );
        for (i, f) in self.frames.iter().enumerate() {
            let [l, r] = f.foot_pos;
            let p = f.pelvis_pos;
            let a = f.assist_force;
            let c = self.physics_contact[i];
            let j = self.joints[i];
            out.push_str(&format!(
                "{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.1},{:.1},{:.1},{},{},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}\n",
                f.t, l[0], l[1], l[2], r[0], r[1], r[2], p[0], p[1], p[2], a[0], a[1], a[2],
                c[0] as u8, c[1] as u8, self.gait_phase[i], j[0], j[1], j[2], j[3], j[4], j[5]
            ));
        }
        out
    }

    /// The same frames with the feet replaced by the rendered (foot-locked) ankles, so the
    /// visible foot skate can be scored with [`analyze`].
    pub fn visible_frames(&self) -> Vec<GaitFrame> {
        self.frames
            .iter()
            .zip(&self.visible_feet)
            .map(|(f, v)| GaitFrame { foot_pos: *v, ..*f })
            .collect()
    }

    /// Skate of the rendered feet while the visual planner has them planted: mean horizontal
    /// speed (m/s) and share of planted frames faster than [`SKATE_SPEED`]. (The swinging foot
    /// brushes past within [`CONTACT_HEIGHT`] of the floor, so height alone can't tell a planted
    /// rendered foot from one swinging through.)
    pub fn visible_planted_skate(&self) -> (f32, f32) {
        const DT: f32 = 1.0 / 60.0;
        let (mut sum, mut n, mut fast) = (0.0_f32, 0usize, 0usize);
        for i in 1..self.visible_feet.len() {
            for k in 0..2 {
                if self.visible_planted[i][k] && self.visible_planted[i - 1][k] {
                    let (a, b) = (self.visible_feet[i - 1][k], self.visible_feet[i][k]);
                    let v = ((b[0] - a[0]).powi(2) + (b[2] - a[2]).powi(2)).sqrt() / DT;
                    sum += v;
                    n += 1;
                    fast += (v > SKATE_SPEED) as usize;
                }
            }
        }
        if n == 0 {
            return (0.0, 0.0);
        }
        (sum / n as f32, fast as f32 / n as f32)
    }

    /// Share of frames where each shin has a Rapier floor contact, averaged over both legs.
    pub fn physics_contact_share(&self) -> f32 {
        let n = self.physics_contact.len().max(1) as f32;
        self.physics_contact
            .iter()
            .map(|c| c[0] as u8 as f32 + c[1] as u8 as f32)
            .sum::<f32>()
            / (2.0 * n)
    }
}

/// Reads a `*_track.csv` written by `scripts/bake_mocap_run.py` (foot heights already relative
/// to the floor) into gait frames, so a mocap clip can be scored with [`analyze`].
pub fn parse_track_csv(csv: &str) -> Result<Vec<GaitFrame>, String> {
    let mut frames = Vec::new();
    for (n, line) in csv.lines().enumerate() {
        let line = line.trim();
        if line.is_empty() || line.starts_with('#') || line.starts_with('t') {
            continue;
        }
        let v: Vec<f32> = line
            .split(',')
            .map(|x| x.trim().parse::<f32>())
            .collect::<Result<_, _>>()
            .map_err(|e| format!("line {}: {e}", n + 1))?;
        if v.len() < 10 {
            return Err(format!("line {}: expected at least 10 fields", n + 1));
        }
        frames.push(GaitFrame {
            t: v[0],
            foot_pos: [[v[1], v[2], v[3]], [v[4], v[5], v[6]]],
            ground_y: [0.0; 2],
            pelvis_pos: [v[7], v[8], v[9]],
            assist_force: [0.0; 3],
        });
    }
    Ok(frames)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Synthetic ideal run: feet planted still during contact, alternating, with flight between.
    fn ideal_run(speed: f32, step_freq: f32, duty: f32, slide: f32) -> Vec<GaitFrame> {
        let dt = 1.0 / 120.0;
        let step_t = 1.0 / step_freq;
        let contact_t = duty * 2.0 * step_t;
        let step_len = speed * step_t;
        (0..1200)
            .map(|i| {
                let t = i as f32 * dt;
                let mut fp = [[0.0; 3]; 2];
                for foot in 0..2 {
                    // Foot `foot` strikes at t = (2k + foot) * step_t.
                    let local = (t - foot as f32 * step_t).rem_euclid(2.0 * step_t);
                    let k = ((t - foot as f32 * step_t) / (2.0 * step_t)).floor();
                    let strike_x = (2.0 * k + foot as f32) * step_len;
                    if local < contact_t {
                        fp[foot] = [strike_x + slide * local, 0.0, 0.0];
                    } else {
                        let u = (local - contact_t) / (2.0 * step_t - contact_t);
                        fp[foot] = [strike_x + slide * contact_t + u * 2.0 * step_len, 0.3, 0.0];
                    }
                }
                GaitFrame {
                    t,
                    foot_pos: fp,
                    ground_y: [0.0; 2],
                    pelvis_pos: [speed * t, 0.9, 0.0],
                    assist_force: [0.0; 3],
                }
            })
            .collect()
    }

    #[test]
    fn ideal_run_matches_its_parameters() {
        let st = analyze(&ideal_run(3.9, 2.72, 0.32, 0.0), 700.0);
        assert!((st.speed - 3.9).abs() < 0.05, "{st:?}");
        assert!(st.skate_mean < 1e-3, "{st:?}");
        assert!((st.step_freq - 2.72).abs() < 0.03, "{st:?}");
        assert!((st.step_length - 3.9 / 2.72).abs() < 0.03, "{st:?}");
        assert!((st.contact_time - 0.235).abs() < 0.02, "{st:?}");
        assert!((st.duty_factor - 0.32).abs() < 0.03, "{st:?}");
        assert!(st.flight_time > 0.1 && st.double_support == 0.0, "{st:?}");
    }

    #[test]
    fn sliding_feet_are_flagged() {
        let st = analyze(&ideal_run(3.9, 2.72, 0.32, 0.8), 700.0);
        assert!((st.skate_mean - 0.8).abs() < 0.05, "{st:?}");
        assert!(st.skate_ratio > 0.95, "{st:?}");
    }
}
