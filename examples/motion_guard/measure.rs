//! The numbers that describe a scene, measured on the character the player sees.

use bevy::math::Vec3;
use game_tricking::character::spine_thirds;

use super::scenario::{Kind, Name, Played, Scenario};
use super::track::*;

/// A number: its key, name, unit, decimals, and how much it may differ before it counts as a
/// change even when the scene repeats exactly.
pub struct Number {
    pub key: &'static str,
    pub name: &'static str,
    pub unit: &'static str,
    pub decimals: usize,
    pub slack: f32,
}

const fn n(key: &'static str, name: &'static str, unit: &'static str, decimals: usize, slack: f32) -> Number {
    Number { key, name, unit, decimals, slack }
}

pub const NUMBERS: &[Number] = &[
    n("speed", "Speed", "m/s", 2, 0.05),
    n("steps_per_s", "Steps per second", "", 2, 0.04),
    n("ground_time", "On the ground per step", "s", 3, 0.008),
    n("air_time", "In the air per step", "s", 3, 0.008),
    n("trunk_lean", "Trunk lean forward", "°", 1, 0.7),
    n("back_curve", "Back rounds forward by", "°", 1, 0.8),
    n("worst_back_curve", "Back curve at its worst moment", "°", 1, 1.2),
    n("leg_lean", "Planted leg's lean forward", "°", 1, 0.8),
    n("knee_at_reach", "Knee bend at the furthest reach", "°", 1, 1.5),
    n("ankle_lift", "Highest ankle lift", "cm", 1, 1.0),
    n("hip_bounce", "Hip rise and fall", "cm", 1, 0.5),
    n("foot_slide", "Planted foot's toes move at", "cm/s", 1, 2.0),
    n("arm_leg_sync", "Arms swing with the opposite leg", "of 1", 2, 0.03),
    n("sway", "Hips wander", "cm", 1, 0.3),
    n("top_speed", "Top speed", "m/s", 2, 0.08),
    n("time_to_run", "Time to 4 m/s", "s", 2, 0.05),
    n("stop_time", "Time to stop", "s", 2, 0.06),
    n("turn_time", "Time to face the new way", "s", 2, 0.05),
    n("path_time", "Time to move the new way", "s", 2, 0.05),
    n("fastest_foot", "Fastest foot", "m/s", 1, 0.5),
    n("lowest_speed", "Slowest moment", "m/s", 2, 0.10),
    n("trunk_bend", "Most the trunk tips", "°", 1, 1.5),
    n("legs_lean_in", "Planted leg leans into the turn", "°", 1, 0.8),
    n("hips_lean_in", "Hips lean into the turn", "°", 1, 0.8),
    n("back_lean_in", "Back leans into the turn", "°", 1, 0.8),
    n("crouch", "Crouch before the jump", "cm", 1, 1.0),
    n("rise", "Hips rise", "cm", 1, 1.5),
    n("flight", "Time in the air", "s", 2, 0.03),
    n("most_tilt", "Furthest from upright", "°", 1, 2.0),
    n("braced_going_up", "Falling mode while going up", "s", 2, 0.01),
    n("landing_tilt", "Tilt at touchdown", "°", 1, 1.5),
    n("fell", "It falls", "", 0, 0.5),
    n("balance_time", "Time catching its balance", "s", 2, 0.05),
    n("righted_from", "Stood up without a get up from a tilt of", "°", 1, 3.0),
    n("end_tilt", "Tilt at the end", "°", 1, 1.5),
    n("brace_time", "Bracing before the impact", "s", 2, 0.02),
    n("impact", "Impact speed", "m/s", 1, 0.2),
    n("hand_height", "Lowest hand at the impact", "cm", 1, 3.0),
    n("face_to_ground", "Face turned from the landing spot", "°", 1, 4.0),
    n("rest_speed", "Fastest part at the end", "m/s", 2, 0.15),
    n("lying_height", "Hips at the end", "cm", 1, 2.0),
    n("get_up_time", "Time to stand up", "s", 2, 0.10),
    n("recognised", "Game names the trick", "", 0, 0.5),
    n("flip", "Flip", "°", 0, 8.0),
    n("twist", "Twist", "°", 0, 10.0),
    n("peak", "Highest hips", "m", 2, 0.03),
    n("second_rise", "Hips rise again in the air by", "cm", 1, 1.0),
    n("lowest_head", "Lowest head", "cm", 0, 3.0),
    n("camera_time", "Time until the camera is behind", "s", 2, 0.05),
    n("camera_off", "Camera off from behind at the end", "°", 1, 1.0),
    n("camera_back", "Camera swings back by", "°", 1, 0.5),
    n("camera_reversals", "Times the picture turns back", "", 0, 0.5),
    n("camera_rolled", "Picture turns round by", "°", 0, 3.0),
    n("camera_rate", "Fastest turn of the picture", "°/s", 0, 15.0),
    n("limb_gap", "Limbs' closest gap (negative: inside)", "cm", 1, 1.0),
    n("into_obstacle", "Deepest inside the obstacle", "cm", 1, 1.5),
    n("sideways", "Goes sideways to where it faces", "°", 1, 2.0),
    n("thrown_back", "Hips come back from the obstacle", "cm", 1, 3.0),
    n("back_speed", "Fastest the hips come back", "m/s", 1, 0.3),
    n("head_back", "Head lands this far behind the hips", "cm", 1, 3.0),
    n("chest_from_up", "Chest turned from straight up at the end", "°", 0, 8.0),
    n("end_speed", "Speed at the end", "m/s", 2, 0.05),
    n("into_floor", "Skin below the floor", "cm", 1, 0.7),
    n("worst_jolt", "Sharpest jolt of a joint", "m/s", 1, 1.0),
];

pub fn number(key: &str) -> Option<&'static Number> {
    NUMBERS.iter().find(|x| x.key == key)
}

pub type Values = Vec<(&'static str, f32)>;

/// Tilt of the line from hips to neck away from upright (deg).
fn tilt(j: &[Vec3; N]) -> f32 {
    (j[NECK] - hips(j)).angle_between(Vec3::Y).to_degrees()
}

pub fn hips(j: &[Vec3; N]) -> Vec3 {
    0.5 * (j[HIP[0]] + j[HIP[1]])
}

fn flat(v: Vec3) -> Vec3 {
    Vec3::new(v.x, 0.0, v.z)
}

fn ahead(yaw: f32) -> Vec3 {
    Vec3::new(-yaw.sin(), 0.0, -yaw.cos())
}

fn mean(v: &[f32]) -> f32 {
    if v.is_empty() { 0.0 } else { v.iter().sum::<f32>() / v.len() as f32 }
}

fn top(v: impl Iterator<Item = f32>) -> f32 {
    v.fold(f32::MIN, f32::max)
}

fn low(v: impl Iterator<Item = f32>) -> f32 {
    v.fold(f32::MAX, f32::min)
}

/// How far (m) the hips go up again after the first top of a leap, until they are back down at `floor`.
/// Free flight has one top. What rises a second time is pushed, by a hand or by nothing.
fn second_rise(height: &[f32], floor: f32) -> f32 {
    let up = height.iter().skip_while(|y| **y < floor).take_while(|y| **y >= floor);
    let (mut highest, mut lowest, mut rise) = (f32::MIN, None::<f32>, 0.0f32);
    for &y in up {
        // (Half a centimeter tells a top from the noise around it.)
        if lowest.is_none() && y > highest - 0.005 {
            highest = highest.max(y);
            continue;
        }
        let low = lowest.map_or(y, |l| l.min(y));
        lowest = Some(low);
        rise = rise.max(y - low);
    }
    rise
}

/// Shortest distance between the lines a-b and c-d.
fn gap(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> f32 {
    let (u, v, w) = (b - a, d - c, a - c);
    let (uu, uv, vv, uw, vw) = (u.dot(u), u.dot(v), v.dot(v), u.dot(w), v.dot(w));
    let den = uu * vv - uv * uv;
    let mut s = if den > 1e-9 { ((uv * vw - vv * uw) / den).clamp(0.0, 1.0) } else { 0.0 };
    let t = ((uv * s + vw) / vv.max(1e-9)).clamp(0.0, 1.0);
    s = ((uv * t - uw) / uu.max(1e-9)).clamp(0.0, 1.0);
    (a + u * s - c - v * t).length()
}

/// Closest gap (m) between a forearm and the trunk or head, the two forearms, and the two legs.
fn limb_gap(j: &[Vec3; N]) -> f32 {
    const FOREARM: f32 = 0.040;
    const SHIN: f32 = 0.050;
    const THIGH: f32 = 0.070;
    let belly = hips(j).lerp(j[NECK], 0.15);
    let chest = hips(j).lerp(j[NECK], 0.80);
    let head = j[HEAD] + (j[HEAD] - j[NECK]).normalize_or_zero() * 0.09;
    let mut g = f32::MAX;
    for s in 0..2 {
        // (From a little below the elbow, which touches the ribs when the arm hangs.)
        let from = j[ELBOW[s]].lerp(j[WRIST[s]], 0.3);
        g = g.min(gap(from, j[WRIST[s]], belly, chest) - FOREARM - 0.105);
        g = g.min(gap(from, j[WRIST[s]], j[HEAD], head) - FOREARM - 0.095);
    }
    g = g.min(gap(j[ELBOW[0]], j[WRIST[0]], j[ELBOW[1]], j[WRIST[1]]) - 2.0 * FOREARM);
    g = g.min(gap(j[KNEE[0]], j[ANKLE[0]], j[KNEE[1]], j[ANKLE[1]]) - 2.0 * SHIN);
    let thigh = |s: usize| (j[HIP[s]].lerp(j[KNEE[s]], 0.5), j[KNEE[s]]);
    let ((a, b), (c, d)) = (thigh(0), thigh(1));
    g.min(gap(a, b, c, d) - 2.0 * THIGH)
}

pub fn measure(scene: &Scenario, played: &Played) -> Values {
    let frames = &played.track.frames;
    let live = &played.live;
    let joints: Vec<[Vec3; N]> = frames.iter().map(|f| f.pose.joints()).collect();
    let count = frames.len();
    let last = count - 1;
    let mut out: Values = Vec::new();
    let mut put = |key: &'static str, value: f32| {
        debug_assert!(number(key).is_some(), "{key} isn't in the list of numbers");
        out.push((key, value));
    };
    let time = |i: usize| i as f32 / FPS;
    let speed = |i: usize| live[i].telemetry.speed_horiz;
    let falling = |i: usize| frames[i].phase != NOT_FALLING;

    match scene.kind {
        Kind::Stand => {
            let h: Vec<Vec3> = joints.iter().map(hips).collect();
            let span = |axis: usize| top(h.iter().map(|p| p[axis])) - low(h.iter().map(|p| p[axis]));
            put("sway", 100.0 * span(0).max(span(1)).max(span(2)));
            put("most_tilt", top(joints.iter().map(tilt)));
            put("hip_bounce", 100.0 * span(1));
        }
        Kind::Gait | Kind::Curve { .. } => {
            put("speed", mean(&(0..count).map(speed).collect::<Vec<_>>()));
            running(scene, played, &joints, &mut put);
        }
        Kind::StartStop => {
            put("top_speed", top((0..count).map(speed)));
            let from = (0..count).find(|&i| speed(i) > 0.3).unwrap_or(0);
            let run = (from..count).find(|&i| speed(i) > 4.0).unwrap_or(last);
            put("time_to_run", time(run - from));
            let fastest = (0..count).rev().find(|&i| speed(i) > 0.95 * top((0..count).map(speed))).unwrap_or(0);
            let still = (fastest..count).find(|&i| speed(i) < 0.3).unwrap_or(last);
            put("stop_time", time(still - fastest));
            put("trunk_bend", top(joints.iter().map(tilt)));
            put("end_tilt", tilt(&joints[last]));
            put("fell", (0..count).any(falling) as u8 as f32);
        }
        Kind::Turn { at, degrees } => {
            let start = (at * FPS) as usize;
            // Turning right lowers the yaw.
            let goal = live[start].facing - degrees.to_radians();
            let off = |yaw: f32| {
                let d = (yaw - goal).rem_euclid(std::f32::consts::TAU);
                d.min(std::f32::consts::TAU - d).to_degrees()
            };
            let near = 10.0f32.min(0.4 * degrees.abs());
            // From here on it stays near the new direction.
            let settled = |angle: &dyn Fn(usize) -> f32| {
                (start..count).rev().find(|&i| angle(i) > near).map_or(0.0, |i| time(i + 1 - start))
            };
            put("turn_time", settled(&|i| off(live[i].facing)));
            put("path_time", settled(&|i| {
                let v = live[i].telemetry.pelvis_vel;
                if speed(i) < 0.3 { 180.0 } else { off((-v[0]).atan2(-v[2])) }
            }));
            put("lowest_speed", low((start..count).map(speed)));
            let foot = |i: usize, s: usize| (joints[i][ANKLE[s]] - joints[i - 1][ANKLE[s]]).length() * FPS;
            put("fastest_foot", top((start.max(1)..count).flat_map(|i| [foot(i, 0), foot(i, 1)])));
            put("trunk_bend", top((start..count).map(|i| tilt(&joints[i]))));
            put("foot_slide", foot_slide(played, &joints));
            put("fell", (0..count).any(falling) as u8 as f32);
        }
        Kind::Jump | Kind::Trick(_) => {
            // (A vault and a roll never leave the ground for long enough to measure a jump.)
            if matches!(scene.kind, Kind::Trick(Name::SpeedVault | Name::ParkourRoll)) {
                put("most_tilt", top(joints.iter().map(tilt)));
                put("end_tilt", tilt(&joints[last]));
                put("fell", (0..count).any(falling) as u8 as f32);
                put("lowest_speed", low((count / 5..count).map(speed)));
                if matches!(scene.kind, Kind::Trick(Name::SpeedVault)) {
                    // (No stride lifts the hips this high.)
                    let height: Vec<f32> = joints.iter().map(|j| hips(j).y).collect();
                    put("second_rise", 100.0 * second_rise(&height, 1.20));
                }
            } else {
                airborne(played, &joints, &mut put);
            }
            if let Kind::Trick(name) = scene.kind {
                let hit = played.tricks.iter().find(|t| name.is(&t.0));
                put("recognised", hit.is_some() as u8 as f32);
                let best = hit.or(played.tricks.first());
                put("flip", best.map_or(0.0, |t| t.1));
                put("twist", best.map_or(0.0, |t| t.2));
                put("peak", top(joints.iter().map(|j| hips(j).y)));
                put("lowest_head", 100.0 * low(joints.iter().map(|j| j[HEAD].y)));
            }
        }
        Kind::Landing => {
            airborne(played, &joints, &mut put);
        }
        Kind::Fall => {
            let hit = (0..count).find(|&i| frames[i].phase == LIMP);
            put("fell", hit.is_some() as u8 as f32);
            put("braced_going_up", braced_going_up(played));
            put("brace_time", time(frames.iter().filter(|f| f.phase == BRACING).count()));
            let i = hit.unwrap_or(last).max(1) - 1;
            put("impact", -live[i].telemetry.pelvis_vel[1]);
            put("hand_height", 100.0 * joints[i][WRIST[0]].y.min(joints[i][WRIST[1]].y));
            put("face_to_ground", face_off(&frames[i], &joints[i], live[i].telemetry.pelvis_vel));
            put("rest_speed", live[last].fastest_part);
            put("lying_height", 100.0 * hips(&joints[last]).y);
        }
        Kind::Obstacle => {
            put("fell", frames.iter().any(|f| f.phase == LIMP) as u8 as f32);
            // Along the way it came.
            let [x, _, z] = live[0].telemetry.pelvis_vel;
            let way = Vec3::new(x, 0.0, z).normalize_or_zero();
            let along = |i: usize| hips(&joints[i]).dot(way);
            put("thrown_back", 100.0 * (top((0..count).map(along)) - along(last)));
            put("back_speed", top(live.iter().map(|l| -Vec3::from_array(l.telemetry.pelvis_vel).dot(way))).max(0.0));
            put("balance_time", time(frames.iter().filter(|f| f.phase == RECOVERING).count()));
            put("into_obstacle", 100.0 * top(live.iter().map(|l| l.in_obstacle)));
            let off = (0..count).filter(|&i| frames[i].phase == NOT_FALLING).filter_map(|i| {
                let [x, _, z] = live[i].telemetry.pelvis_vel;
                let way = Vec3::new(x, 0.0, z);
                (way.length() > 0.35).then(|| way.angle_between(ahead(live[i].facing)).to_degrees())
            });
            put("sideways", mean(&off.collect::<Vec<_>>()));
            // 0 flat on the back, 180 on the face.
            let j = &joints[last];
            let chest = (j[NECK] - hips(j)).cross(j[SHOULDER[1]] - j[SHOULDER[0]]);
            put("chest_from_up", chest.angle_between(Vec3::Y).to_degrees());
            put("head_back", 100.0 * (hips(&joints[last]) - joints[last][HEAD]).dot(way));
            put("end_speed", live[last].telemetry.speed_horiz);
            put("end_tilt", tilt(&joints[last]));
        }
        Kind::Camera { turns_over, at } => camera(played, turns_over, at, &mut put),
        Kind::GetUp => {
            let from = (0..count).find(|&i| frames[i].phase == GETTING_UP).unwrap_or(0);
            let up = (from..count).find(|&i| frames[i].phase == NOT_FALLING).unwrap_or(last);
            put("get_up_time", time(up - from));
            put("end_tilt", tilt(&joints[last]));
            put("lying_height", 100.0 * hips(&joints[last]).y);
        }
    }

    put("limb_gap", 100.0 * low(joints.iter().map(limb_gap)));
    put("into_floor", 100.0 * top(frames.iter().map(|f| -f.pose.lowest_skin())).max(0.0));
    let step = |i: usize, b: usize| (joints[i][b] - joints[i - 1][b]) * FPS;
    let jolt = (2..count).flat_map(|i| (0..N).map(move |b| (i, b))).map(|(i, b)| (step(i, b) - step(i - 1, b)).length());
    put("worst_jolt", top(jolt));
    out
}

/// Strides: steps, lean, the shape of the back, feet and arms.
fn running(scene: &Scenario, played: &Played, joints: &[[Vec3; N]], put: &mut dyn FnMut(&'static str, f32)) {
    let (frames, live) = (&played.track.frames, &played.live);
    let count = frames.len();
    let f = |i: usize| ahead(live[i].facing);
    let lean = |i: usize, d: Vec3| d.dot(f(i)).atan2(d.y).to_degrees();
    let landings = played.track.landings();
    if landings.len() >= 3 {
        let (a, b) = (landings[0].0, landings[landings.len() - 1].0);
        put("steps_per_s", (landings.len() - 1) as f32 / (b - a));
    }
    // Every contact that begins and ends in the scene, and the flight after it.
    let (mut down, mut air) = (Vec::new(), Vec::new());
    for &(t, s) in &landings {
        let i = (t * FPS).round() as usize;
        let Some(lift) = (i..count).find(|&k| !frames[k].planted[s]) else { continue };
        down.push((lift - i) as f32 / FPS);
        let Some(next) = (lift..count).find(|&k| frames[k].planted[1 - s]) else { continue };
        air.push((next - lift) as f32 / FPS);
    }
    put("ground_time", mean(&down));
    put("air_time", mean(&air));

    let thirds: Vec<[f32; 3]> = (0..count).map(|i| spine_thirds(&joints[i], |d| lean(i, d))).collect();
    put("trunk_lean", mean(&(0..count).map(|i| lean(i, joints[i][NECK] - hips(&joints[i]))).collect::<Vec<_>>()));
    put("back_curve", mean(&thirds.iter().map(|t| t[2] - t[0]).collect::<Vec<_>>()));
    put("worst_back_curve", low(thirds.iter().map(|t| t[2] - t[0])));

    // The planted leg from ankle to hip, as an average over the time it stands.
    let mut leg = Vec::new();
    let (mut knee, mut reach) = (Vec::new(), [f32::MIN; 2]);
    let mut knee_then = [0.0f32; 2];
    for i in 0..count {
        for s in 0..2 {
            let j = &joints[i];
            if frames[i].planted[s] {
                leg.push(lean(i, j[HIP[s]] - j[ANKLE[s]]));
                if reach[s] > f32::MIN && i > 0 && !frames[i - 1].planted[s] {
                    knee.push(knee_then[s]);
                }
                reach[s] = f32::MIN;
            } else {
                let r = (j[ANKLE[s]] - j[HIP[s]]).dot(f(i));
                if r > reach[s] {
                    reach[s] = r;
                    knee_then[s] = (j[KNEE[s]] - j[HIP[s]]).angle_between(j[ANKLE[s]] - j[KNEE[s]]).to_degrees();
                }
            }
        }
    }
    put("leg_lean", mean(&leg));
    put("knee_at_reach", mean(&knee));
    put("ankle_lift", 100.0 * top(joints.iter().flat_map(|j| [j[ANKLE[0]].y, j[ANKLE[1]].y])));
    let height = |j: &[Vec3; N]| hips(j).y;
    put("hip_bounce", 100.0 * (top(joints.iter().map(height)) - low(joints.iter().map(height))));
    put("foot_slide", foot_slide(played, joints));

    // How the hand of one side and the foot of the other move forward and back together.
    let swing = |b: usize, root: usize| -> Vec<f32> {
        let v: Vec<f32> = (0..count).map(|i| (joints[i][b] - joints[i][root]).dot(f(i))).collect();
        let m = mean(&v);
        v.iter().map(|x| x - m).collect()
    };
    let same = |a: &[f32], b: &[f32]| {
        let dot = |a: &[f32], b: &[f32]| a.iter().zip(b).map(|(x, y)| x * y).sum::<f32>();
        dot(a, b) / (dot(a, a) * dot(b, b)).sqrt().max(1e-9)
    };
    let sync = [0, 1].map(|s| same(&swing(WRIST[s], SHOULDER[s]), &swing(ANKLE[1 - s], HIP[1 - s])));
    put("arm_leg_sync", sync[0].min(sync[1]));

    if let Kind::Curve { rate } = scene.kind {
        let (mut legs, mut hip, mut back) = (Vec::new(), Vec::new(), Vec::new());
        for i in 0..count {
            let j = &joints[i];
            let inward = f(i).cross(Vec3::Y) * -rate.signum();
            let into = |d: Vec3| d.dot(inward).atan2(d.y).to_degrees();
            let (inner, outer) = if rate > 0.0 { (HIP[0], HIP[1]) } else { (HIP[1], HIP[0]) };
            let line = j[inner] - j[outer];
            hip.push((-line.y).atan2(line.dot(inward)).to_degrees());
            back.push(into(j[NECK] - hips(j)));
            for s in 0..2 {
                let d = j[HIP[s]] - j[ANKLE[s]];
                // (While the foot passes under the hip.)
                if frames[i].planted[s] && d.dot(f(i)).abs() < 0.06 {
                    legs.push(into(d));
                }
            }
        }
        put("legs_lean_in", mean(&legs));
        put("hips_lean_in", mean(&hip));
        put("back_lean_in", mean(&back));
    }
}

/// The player's camera: how it comes round behind the character, or turns over with the body.
fn camera(played: &Played, turns_over: bool, at: f32, put: &mut dyn FnMut(&'static str, f32)) {
    let eyes = &played.track.eyes;
    let last = eyes.len() - 1;
    let wrap = |a: f32| (a + 180.0).rem_euclid(360.0) - 180.0;
    // The angle that turns, frame by frame, joined up.
    let angle = |i: usize| {
        let e = &eyes[i];
        if turns_over {
            let right = e.ahead().cross(Vec3::Y).normalize_or(Vec3::X);
            let up = e.turned * Vec3::Y;
            up.dot(right).atan2(up.dot(right.cross(e.ahead()))).to_degrees()
        } else {
            e.yaw().to_degrees()
        }
    };
    let steps: Vec<f32> = (1..=last).map(|i| wrap(angle(i) - angle(i - 1))).collect();
    put("camera_rate", top(steps.iter().map(|s| s.abs())) * FPS);
    let total: f32 = steps.iter().sum();
    // Every stretch in the other direction than the whole turn.
    let back: f32 = steps.iter().filter(|s| *s * total < 0.0).map(|s| s.abs()).sum();
    if turns_over {
        put("camera_rolled", total.abs());
        let (mut way, mut moved, mut reversals) = (0.0f32, 0.0f32, 0);
        for s in &steps {
            // (Movements of less than 2 degrees don't show.)
            moved = if moved * s < 0.0 { *s } else { moved + s };
            if moved.abs() > 2.0 && moved.signum() != way {
                reversals += (way != 0.0) as u32;
                way = moved.signum();
            }
        }
        put("camera_reversals", reversals as f32);
    } else {
        let off = |i: usize| wrap(played.live[i].facing.to_degrees() - angle(i)).abs();
        let from = (at * FPS) as usize;
        // From here on the camera stays within 20 degrees of right behind, the first moment aside
        // in which the character hasn't turned yet.
        let worst = (from..=last).max_by(|&a, &b| off(a).total_cmp(&off(b))).unwrap_or(from);
        let there = (worst..=last).find(|&i| off(i) < 20.0).unwrap_or(last);
        put("camera_time", (there - from) as f32 / FPS);
        put("camera_off", off(last));
        put("camera_back", back);
    }
}

/// How fast the toe joint of planted feet moves over the floor on average (cm/s). It moves a little
/// even without sliding, as the heel lifts.
fn foot_slide(played: &Played, joints: &[[Vec3; N]]) -> f32 {
    let frames = &played.track.frames;
    let mut v = Vec::new();
    for i in 1..frames.len() {
        for s in 0..2 {
            if frames[i].planted[s] && frames[i - 1].planted[s] {
                v.push(100.0 * flat(joints[i][TOE[s]] - joints[i - 1][TOE[s]]).length() * FPS);
            }
        }
    }
    mean(&v)
}

/// How long the character braces for a fall while it still goes up (s). Falling mode may start only
/// on the way down.
fn braced_going_up(played: &Played) -> f32 {
    let both = played.track.frames.iter().zip(&played.live);
    both.filter(|(f, l)| f.phase == BRACING && l.telemetry.pelvis_vel[1] > 0.0).count() as f32 / FPS
}

/// Taking off, flying and landing.
fn airborne(played: &Played, joints: &[[Vec3; N]], put: &mut dyn FnMut(&'static str, f32)) {
    let (frames, live) = (&played.track.frames, &played.live);
    let count = frames.len();
    let last = count - 1;
    let up = |i: usize| !live[i].telemetry.feet_grounded && !live[i].telemetry.hands_grounded;
    // The longest time without a hand or foot on anything.
    let (mut from, mut to) = (0, 0);
    let mut i = 0;
    while i < count {
        let mut k = i;
        while k < count && up(k) {
            k += 1;
        }
        if k - i > to - from {
            (from, to) = (i, k);
        }
        i = k.max(i + 1);
    }
    let height: Vec<f32> = joints.iter().map(|j| hips(j).y).collect();
    let stand = height[0];
    let before = &height[..(from + 1).min(count)];
    put("crouch", 100.0 * (stand - low(before.iter().copied())).max(0.0));
    put("rise", 100.0 * (top(height[from..to.max(from + 1)].iter().copied()) - stand).max(0.0));
    put("flight", (to - from) as f32 / FPS);
    put("most_tilt", top(joints.iter().map(tilt)));
    put("braced_going_up", braced_going_up(played));
    let touch = to.min(last);
    put("landing_tilt", tilt(&joints[touch]));
    put("fell", frames.iter().any(|f| f.phase == LIMP) as u8 as f32);
    put("balance_time", frames.iter().filter(|f| f.phase == RECOVERING).count() as f32 / FPS);
    // The furthest tilt with the feet down and the body slow to turn, from which it came upright
    // without a get up and without catching its balance.
    let mut righted = 0.0f32;
    if let Some(end) = (touch..count).rev().find(|&i| tilt(&joints[i]) < 15.0) {
        let helped = |i: usize| frames[i].phase != NOT_FALLING;
        let start = (touch..end).rev().find(|&i| helped(i)).map_or(touch, |i| i + 1);
        righted = top((start..=end).map(|i| tilt(&joints[i])));
    }
    put("righted_from", righted);
    put("end_tilt", tilt(&joints[last]));
}

/// Angle between where the face points and the way from the head to the spot under the body where
/// it is about to come down (deg).
fn face_off(frame: &Frame, j: &[Vec3; N], velocity: [f32; 3]) -> f32 {
    let face = frame.pose.rot[HEAD] * Vec3::NEG_Z;
    let h = hips(j);
    // Where the hips reach the floor at this speed (0.1 s ahead at most).
    let t = (h.y / (-velocity[1]).max(0.5)).min(0.1);
    let spot = flat(h + Vec3::from_array(velocity) * t);
    face.angle_between(spot - j[HEAD]).to_degrees()
}
