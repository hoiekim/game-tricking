//! Real people doing the same movement, and how far outside what they do the game is.
//!
//! `motion_guard/person/SCENE/` holds one or more takes, each a track of the game's own bones with
//! a `.csv` that says whose it is. `scripts/video_reference/` makes them from videos and
//! recordings. A requirement's line "Like a person" says how far a number may be outside what the
//! people on file do. `motion_guard/person/gaps.csv` keeps how far each number was off when that
//! was last noted: a gap that is known is only reported, a gap that grows breaks the scene.

use std::path::{Path, PathBuf};

use bevy::math::{Mat3, Quat, Vec3};
use game_tricking::get_up::BonePose;

use super::list::Requirement;
use super::measure::hips;
use super::on_hands::{self, Hands};
use super::track::*;

/// A number that both a person's and the game's flight give: key, name, unit, decimals.
pub struct Trait {
    pub key: &'static str,
    pub name: &'static str,
    pub unit: &'static str,
    pub decimals: usize,
}

const fn t(key: &'static str, name: &'static str, unit: &'static str, decimals: usize) -> Trait {
    Trait { key, name, unit, decimals }
}

pub const TRAITS: &[Trait] = &[
    t("wind_up_knee", "Deepest knee bend before take-off", "°", 0),
    t("arms_back", "Arms furthest back (negative: kept in front)", "°", 0),
    t("arms_up", "Arms raised at take-off (180 is overhead)", "°", 0),
    t("take_off_lean", "Trunk leans forward at take-off", "°", 0),
    t("take_off_tip", "Trunk tipped from upright at take-off, whichever way", "°", 0),
    t("feet_apart", "Feet apart just after take-off", "cm", 0),
    t("kick_from", "Leg that kicks reaches back behind the hips in the wind-up", "cm", 0),
    t("kick_arm", "Arm on that side reaches back behind the shoulder in the wind-up", "cm", 0),
    t("lean_in", "Trunk leans in, whichever way, in the wind-up", "°", 0),
    t("sinks", "Hips lower in the last 0.3 s than at take-off", "cm", 0),
    t("kick_knee", "Higher knee at take-off, above the hips (negative: below)", "cm", 0),
    t("kick_foot", "Free foot above the standing one in the last 0.1 s before take-off", "cm", 0),
    t("air_time", "Time in the air", "s", 2),
    t("hips_rise", "Hips rise after take-off", "cm", 0),
    t("early_fold", "Hips folded 0.1 s after take-off (negative: arched)", "°", 0),
    t("tuck_hips", "Tightest fold at the hips", "°", 0),
    t("tuck_knees", "Tightest knee bend in the air", "°", 0),
    t("elbows_out", "Elbows away from the trunk while upside down (90 is shoulder height)", "°", 0),
    t("turned_quarter", "Body turned after 1/4 of the flight", "°", 0),
    t("turned_half", "Body turned after 1/2 of the flight", "°", 0),
    t("turned_three_quarters", "Body turned after 3/4 of the flight", "°", 0),
    t("flipped_quarter", "Body turned about the flip's own axis after 1/4 of the flight", "°", 0),
    t("flipped_half", "Body turned about the flip's own axis after 1/2 of the flight", "°", 0),
    t("flipped_three_quarters", "Body turned about the flip's own axis after 3/4 of the flight", "°", 0),
    t("stays_folded", "Hips folded after 2/3 of the flight", "°", 0),
    t("late_unfold", "Hips open in the last 0.15 s before touchdown", "°", 0),
    t("touchdown_lean", "Trunk leans forward at touchdown", "°", 0),
    t("landing_knee", "Deepest knee bend after touchdown", "°", 0),
    t("arms_after", "Arms swing back after touchdown (0: stay in front)", "°", 0),
    t("pose_wind_up", "Joints off the nearest person's before take-off", "cm", 1),
    t("pose_start", "Joints off the nearest person's when the wind-up starts", "cm", 1),
    t("pose_air", "Joints off the nearest person's in the air", "cm", 1),
    t("pose_landing", "Joints off the nearest person's after touchdown", "cm", 1),
    // Out of a cartwheel (on_hands.rs).
    t("hands_time", "Time on the hands", "s", 2),
    t("split", "Legs furthest apart over the hands", "°", 0),
    t("elbows_give", "Elbows bent the most under the weight", "°", 0),
    t("legs_down", "Legs furthest apart on the way down from the hands", "°", 0),
    t("snap_time", "Time from the hands onto both feet", "s", 2),
    t("snap_fold", "Hips folded the most on the way from the hands to the feet", "°", 0),
    t("one_foot_first", "One foot lands before the other", "s", 2),
    t("both_feet_time", "Time on both feet before the jump", "s", 2),
    t("legs_apart", "Legs furthest apart in the twist", "°", 0),
    t("hands_to_chest", "Hands away from the chest in the middle of the twist", "cm", 0),
    t("twisted_quarter", "Chest twisted after 1/4 of the flight", "°", 0),
    t("twisted_half", "Chest twisted after 1/2 of the flight", "°", 0),
    t("twisted_three_quarters", "Chest twisted after 3/4 of the flight", "°", 0),
    t("twisted_whole", "Chest twisted by touchdown", "°", 0),
    t("pose_hands", "Joints off the nearest person's over the hands and onto the feet", "cm", 1),
];

pub fn find(key: &str) -> Option<&'static Trait> {
    TRAITS.iter().find(|t| t.key == key)
}

/// How much before take-off and after touchdown belongs to the trick (s).
const WIND_UP: f32 = 0.7;
const SETTLE: f32 = 0.4;
/// The step into a kick, before the leg comes through (s before take-off).
const STEP: [f32; 2] = [0.35, 0.15];
/// Feet higher than this are in the air (m): the skin's lowest point, so a toe that still drags isn't.
pub const LIFTED: f32 = 0.04;

/// Take-off and touchdown (s): the longest time both feet are off the floor, and not over a hand on it.
#[derive(Clone, Copy, Debug)]
pub struct Flight {
    pub off: f32,
    pub on: f32,
    /// On the hands before it, out of a cartwheel.
    pub hands: Option<Hands>,
}

impl Flight {
    pub fn new(off: f32, on: f32) -> Self {
        Self { off, on, hands: None }
    }
}

pub fn flight(track: &Track) -> Option<Flight> {
    let up: Vec<bool> = track
        .frames
        .iter()
        .map(|f| {
            let skin = f.pose.skin_heights();
            [ANKLE[0], TOE[0], ANKLE[1], TOE[1]].iter().all(|&b| skin[b] > LIFTED) && !on_hands::holds(f)
        })
        .collect();
    let (mut best, mut from) = ((0, 0), None);
    for i in 0..=up.len() {
        match (up.get(i).copied().unwrap_or(false), from) {
            (true, None) => from = Some(i),
            (false, Some(a)) => {
                if i - a > best.1 - best.0 {
                    best = (a, i);
                }
                from = None;
            }
            _ => {}
        }
    }
    // (Shorter ones are strides.)
    (best.1 - best.0 >= 15 && best.1 < up.len()).then(|| {
        let f = Flight::new(best.0 as f32 / FPS, best.1 as f32 / FPS);
        Flight { hands: on_hands::before(track, f.off), ..f }
    })
}

/// One recorded take.
#[derive(Clone)]
pub struct Take {
    pub name: String,
    pub track: Track,
    pub flight: Flight,
    pub by: String,
    pub source: String,
    /// What made 3D out of a video; empty for motion capture.
    pub model: String,
    /// The first half comes from one recording and the second from another.
    pub joined: bool,
    /// How many times slower than the file the take plays.
    pub clock: f32,
    /// How far different views of the same frame disagree, on average (cm).
    pub error: f32,
}

pub fn folder(repo: &Path) -> PathBuf {
    repo.join("motion_guard/person")
}

/// The takes of a scene, those from a video first.
pub fn load(dir: &Path, scene: &str) -> Result<Vec<Take>, String> {
    let Ok(files) = std::fs::read_dir(dir.join(scene)) else { return Ok(Vec::new()) };
    let mut out = Vec::new();
    for path in files.filter_map(|f| f.ok().map(|f| f.path())).filter(|p| p.extension().is_some_and(|e| e == "track")) {
        let fail = |e: String| format!("{}: {e}", path.display());
        let track = Track::from_bytes(&std::fs::read(&path).map_err(|e| fail(e.to_string()))?).map_err(fail)?;
        let text = std::fs::read_to_string(path.with_extension("csv")).map_err(|e| fail(e.to_string()))?;
        let line = |key: &str| {
            text.lines().find_map(|l| l.strip_prefix(key)?.strip_prefix(',')).unwrap_or_default().to_string()
        };
        let errors: Vec<f32> = line("error").split(',').filter_map(|v| v.parse().ok()).collect();
        out.push(Take {
            name: path.file_stem().unwrap_or_default().to_string_lossy().into(),
            flight: flight(&track).ok_or_else(|| fail("no jump in it".into()))?,
            track,
            by: line("by"),
            source: line("source"),
            model: line("model"),
            joined: !line("joined").is_empty(),
            clock: line("clock").parse().unwrap_or(1.0),
            error: errors.iter().sum::<f32>() / errors.len().max(1) as f32,
        });
    }
    out.sort_by_key(|t| (t.model.is_empty(), t.name.clone()));
    Ok(out)
}

pub fn bend(j: &[Vec3; N], a: usize, b: usize, c: usize) -> f32 {
    (j[b] - j[a]).angle_between(j[c] - j[b]).to_degrees()
}

/// Forward, seen from above, for a body whose left and right hip are known.
fn ahead(j: &[Vec3; N]) -> Vec3 {
    let side = j[HIP[1]] - j[HIP[0]];
    Vec3::Y.cross(side).normalize_or(Vec3::NEG_Z)
}

/// The body's own right.
fn right(j: &[Vec3; N]) -> Vec3 {
    (j[HIP[1]] - j[HIP[0]] + j[SHOULDER[1]] - j[SHOULDER[0]]).normalize_or(Vec3::X)
}

/// The upper arms in the body's side view: 0 hanging along the trunk, 90 ahead, 180 overhead, -90 behind.
fn arms(j: &[Vec3; N]) -> f32 {
    let up = (j[NECK] - hips(j)).normalize_or(Vec3::Y);
    let front = up.cross(right(j)).normalize_or(Vec3::NEG_Z);
    let each = [0, 1].map(|s| {
        let d = j[ELBOW[s]] - j[SHOULDER[s]];
        let a = d.dot(front).atan2(-d.dot(up)).to_degrees();
        // (Nobody's arm goes back further than this: beyond it has gone up in front.)
        if a < -120.0 { a + 360.0 } else { a }
    });
    0.5 * (each[0] + each[1])
}

/// How far the hips are folded, both together: 0 standing straight, 90 sitting, below 0 arched.
pub fn folded(j: &[Vec3; N]) -> f32 {
    let up = trunk(j).normalize_or(Vec3::Y);
    let front = up.cross(right(j)).normalize_or(Vec3::NEG_Z);
    let each = [0, 1].map(|s| {
        let d = j[KNEE[s]] - j[HIP[s]];
        d.dot(front).atan2(-d.dot(up)).to_degrees()
    });
    0.5 * (each[0] + each[1])
}

/// The upper arms away from the trunk, to whichever side: 0 along it, 90 at shoulder height.
fn elbows(j: &[Vec3; N]) -> f32 {
    let down = -trunk(j);
    0.5 * [0, 1].iter().map(|&s| down.angle_between(j[ELBOW[s]] - j[SHOULDER[s]]).to_degrees()).sum::<f32>()
}

pub fn trunk(j: &[Vec3; N]) -> Vec3 {
    j[NECK] - hips(j)
}

/// Share of the body's mass between two joints (de Leva 1996, men, rounded). The hips stand for 0.
const MASSES: [(usize, usize, f32); 12] = [
    (0, NECK, 0.43),
    (NECK, HEAD, 0.07),
    (SHOULDER[0], ELBOW[0], 0.027),
    (SHOULDER[1], ELBOW[1], 0.027),
    (ELBOW[0], WRIST[0], 0.022),
    (ELBOW[1], WRIST[1], 0.022),
    (HIP[0], KNEE[0], 0.14),
    (HIP[1], KNEE[1], 0.14),
    (KNEE[0], ANKLE[0], 0.043),
    (KNEE[1], ANKLE[1], 0.043),
    (ANKLE[0], TOE[0], 0.018),
    (ANKLE[1], TOE[1], 0.018),
];

fn masses(j: &[Vec3; N]) -> [(Vec3, f32); 12] {
    let at = |k: usize| if k == 0 { hips(j) } else { j[k] };
    MASSES.map(|(a, b, m)| (0.5 * (at(a) + at(b)), m))
}

fn center_of_mass(j: &[Vec3; N]) -> Vec3 {
    let all = masses(j);
    all.iter().map(|(p, m)| *p * *m).sum::<Vec3>() / all.iter().map(|x| x.1).sum::<f32>()
}

/// How far the body as a whole turned about `axis` through its middle (rad).
fn turn_between(a: &[Vec3; N], b: &[Vec3; N], axis: Vec3) -> f32 {
    let (ca, cb) = (center_of_mass(a), center_of_mass(b));
    let (mut turned, mut inertia) = (0.0, 0.0);
    for ((p, m), (q, _)) in masses(a).into_iter().zip(masses(b)) {
        let (p, q) = ((p - ca).reject_from(axis), (q - cb).reject_from(axis));
        turned += m * p.cross(q).dot(axis);
        inertia += m * p.dot(q);
    }
    turned.atan2(inertia)
}

/// The level line that the body turns about on its way from `a` to `b`, whichever way it faces. A side flip's
/// lies along the chest, and a quarter turn on the way doesn't change it.
fn flip_axis(path: &[[Vec3; N]]) -> Vec3 {
    let turned = |j: &[Vec3; N]| {
        let up = trunk(j).normalize_or(Vec3::Y);
        let side = right(j).reject_from(up).normalize_or(up.any_orthonormal_vector());
        Quat::from_mat3(&Mat3::from_cols(side, up, side.cross(up)))
    };
    let all = path.windows(2).map(|w| {
        let q = turned(&w[1]) * turned(&w[0]).inverse();
        if q.w < 0.0 { (-q).to_scaled_axis() } else { q.to_scaled_axis() }
    });
    (all.sum::<Vec3>() * Vec3::new(1.0, 0.0, 1.0)).normalize_or(Vec3::X)
}

/// The body in the air: how fast it falls (m/s2), and how far its middle strays from the curve of
/// something thrown (cm). Only the floor can change that curve.
pub fn free_fall(track: &Track, f: Flight) -> (f32, f32) {
    // (Not the first and last moments, in which a toe may still push.)
    let n = ((f.on - f.off) * FPS) as usize;
    let y: Vec<Vec3> = (2..n.saturating_sub(1)).map(|i| center_of_mass(&track.pose(f.off + i as f32 / FPS).joints())).collect();
    if y.len() < 8 {
        return (0.0, 0.0);
    }
    // The best parabola through the points, with time running from -1 to 1.
    let u = |i: usize| 2.0 * i as f32 / (y.len() - 1) as f32 - 1.0;
    let sum = |g: &dyn Fn(usize) -> Vec3| (0..y.len()).map(g).sum::<Vec3>() / y.len() as f32;
    let power = |k: i32| (0..y.len()).map(|i| u(i).powi(k)).sum::<f32>() / y.len() as f32;
    let (m0, m1, m2) = (sum(&|i| y[i]), sum(&|i| y[i] * u(i)), sum(&|i| y[i] * u(i) * u(i)));
    let c2 = (m2 - m0 * power(2)) / (power(4) - power(2) * power(2));
    let (c0, c1) = (m0 - c2 * power(2), m1 / power(2));
    let off = (0..y.len()).map(|i| (c0 + c1 * u(i) + c2 * u(i) * u(i) - y[i]).length_squared()).sum::<f32>();
    let seconds = 0.5 * (y.len() - 1) as f32 / FPS;
    (-2.0 * c2.y / (seconds * seconds), 100.0 * (off / y.len() as f32).sqrt())
}

/// Every number but the poses, which need somebody to compare with.
pub fn traits(track: &Track, f: Flight) -> Vec<(&'static str, f32)> {
    let at = |t: f32| track.pose(t).joints();
    let over = |a: f32, b: f32| {
        let n = ((b - a) * FPS).round().max(0.0) as usize;
        (0..=n).map(move |i| a + i as f32 / FPS).filter(|t| *t >= 0.0).map(at)
    };
    let most = |v: &mut dyn Iterator<Item = f32>| v.fold(f32::MIN, f32::max);
    let least = |v: &mut dyn Iterator<Item = f32>| v.fold(f32::MAX, f32::min);
    let knees = |j: [Vec3; N]| 0.5 * (bend(&j, HIP[0], KNEE[0], ANKLE[0]) + bend(&j, HIP[1], KNEE[1], ANKLE[1]));
    let fold = |j: [Vec3; N]| {
        let d = trunk(&j);
        0.5 * [0, 1].iter().map(|&s| d.angle_between(j[HIP[s]] - j[KNEE[s]]).to_degrees()).sum::<f32>()
    };
    let start = at(f.off);
    let front = ahead(&at((f.off - 0.1).max(0.0)));
    let lean = |j: &[Vec3; N]| trunk(j).dot(front).atan2(trunk(j).y).to_degrees();
    // How far the whole body has turned forward or backward. The trunk alone turns the other way while the
    // body folds.
    let axis = front.cross(Vec3::Y);
    // (Up to that very moment: half of 37 pictures rounds to 18 or to 19 by chance, and that is 7 degrees.)
    let part_way = |share: f32| {
        let n = share * (f.on - f.off) * FPS;
        let whole = (n + 0.01).floor();
        let end = (n - whole > 0.01).then_some(n);
        (0..=whole as usize).map(|i| i as f32).chain(end).map(|i| at((f.off + i / FPS).max(0.0))).collect::<Vec<_>>()
    };
    let turned = |share: f32| {
        let path = part_way(share);
        path.windows(2).map(|w| turn_between(&w[0], &w[1], axis)).sum::<f32>().to_degrees()
    };
    let whole = turned(1.0);
    // The leg that kicks is the one whose knee is up at take-off.
    let kicks = usize::from(start[KNEE[1]].y > start[KNEE[0]].y);
    let steps = || over(f.off - STEP[0], f.off - STEP[1]);
    let own = flip_axis(&over(f.off, f.on).collect::<Vec<_>>());
    let flipped = |share: f32| {
        let path = part_way(share);
        path.windows(2).map(|w| turn_between(&w[0], &w[1], own)).sum::<f32>().to_degrees()
    };
    let part = |share: f32| f.off + share * (f.on - f.off);
    let mut all = vec![
        ("wind_up_knee", most(&mut over(f.off - WIND_UP, f.off).map(knees))),
        ("arms_back", most(&mut over(f.off - WIND_UP, f.off).map(|j| -arms(&j)))),
        ("arms_up", most(&mut over(f.off - 0.1, f.off + 0.1).map(|j| arms(&j)))),
        ("take_off_lean", lean(&start)),
        ("take_off_tip", trunk(&start).angle_between(Vec3::Y).to_degrees()),
        ("feet_apart", { let j = at(f.off + 0.07); 100.0 * j[ANKLE[0]].distance(j[ANKLE[1]]) }),
        ("kick_from", 100.0 * most(&mut steps().map(|j| (hips(&j) - j[ANKLE[kicks]]).dot(front)))),
        ("kick_arm", 100.0 * most(&mut steps().map(|j| (j[SHOULDER[kicks]] - j[WRIST[kicks]]).dot(front)))),
        ("lean_in", most(&mut steps().map(|j| trunk(&j).angle_between(Vec3::Y).to_degrees()))),
        ("sinks", 100.0 * (hips(&start).y - least(&mut over(f.off - 0.3, f.off).map(|j| hips(&j).y)))),
        ("kick_knee", 100.0 * (start[KNEE[0]].y.max(start[KNEE[1]].y) - hips(&start).y)),
        ("kick_foot", 100.0 * least(&mut over(f.off - 0.1, f.off).map(|j| (j[ANKLE[0]].y - j[ANKLE[1]].y).abs()))),
        ("air_time", f.on - f.off),
        ("hips_rise", 100.0 * (most(&mut over(f.off, f.on).map(|j| hips(&j).y)) - hips(&start).y)),
        ("early_fold", folded(&at(f.off + 0.1))),
        ("tuck_hips", most(&mut over(f.off, f.on).map(fold))),
        ("tuck_knees", most(&mut over(f.off, f.on).map(knees))),
        ("elbows_out", most(&mut over(part(0.45), part(0.65)).map(|j| elbows(&j)))),
        ("turned_quarter", turned(0.25) * whole.signum()),
        ("turned_half", turned(0.5) * whole.signum()),
        ("turned_three_quarters", turned(0.75) * whole.signum()),
        ("flipped_quarter", flipped(0.25)),
        ("flipped_half", flipped(0.5)),
        ("flipped_three_quarters", flipped(0.75)),
        ("stays_folded", fold(at(part(2.0 / 3.0)))),
        ("late_unfold", folded(&at(f.on - 0.15)) - folded(&at(f.on))),
        ("touchdown_lean", lean(&at(f.on))),
        ("landing_knee", most(&mut over(f.on, f.on + SETTLE).map(knees))),
        ("arms_after", most(&mut over(f.on, f.on + SETTLE).map(|j| -arms(&j))).max(0.0)),
    ];
    if let Some(h) = f.hands {
        all.extend(on_hands::traits(track, f, h));
    }
    all
}

/// The person's time that belongs to time `t` of the game: the wind-up and the landing by the
/// clock, the flight in step from take-off to touchdown. So is a cartwheel before it, from hand to hand to foot.
pub fn matching(t: f32, game: Flight, person: Flight) -> f32 {
    let steps = |f: Flight, h: Hands| [h.down, h.up, h.feet, f.off];
    if let (Some(a), Some(b), true) = (game.hands, person.hands, t <= game.off) {
        let (a, b) = (steps(game, a), steps(person, b));
        let Some(k) = (0..3).find(|&k| t >= a[k] && t <= a[k + 1]) else { return b[0] + (t - a[0]) };
        return b[k] + (t - a[k]) * (b[k + 1] - b[k]) / (a[k + 1] - a[k]).max(1e-3);
    }
    if t <= game.off {
        person.off + (t - game.off)
    } else if t >= game.on {
        person.on + (t - game.on)
    } else {
        person.off + (t - game.off) * (person.on - person.off) / (game.on - game.off).max(1e-3)
    }
}

/// How far to turn the person about the vertical to take off the way the game's character does.
pub fn facing(game: &Track, g: Flight, person: &Track, p: Flight) -> Quat {
    let yaw = |track: &Track, t: f32| {
        let f = ahead(&track.pose((t - 0.1).max(0.0)).joints());
        (-f.x).atan2(-f.z)
    };
    Quat::from_rotation_y(yaw(game, g.off) - yaw(person, p.off))
}

/// The person's pose at time `t` of the game, turned the same way, with the hips over `spot`.
pub fn beside(take: &Take, game: Flight, turn: Quat, t: f32, spot: Vec3) -> (BonePose, [bool; 2]) {
    let own = matching(t, game, take.flight).clamp(0.0, take.track.seconds());
    let p = take.track.pose(own);
    let pose = BonePose { pelvis: Vec3::new(spot.x, p.pelvis.y, spot.z), rot: p.rot.map(|r| turn * r) };
    (pose, take.track.frame(own).planted)
}

/// Average distance between the joints from time `a` to `b` of the game (cm), with the hips in one place.
fn apart(track: &Track, g: Flight, take: &Take, turn: Quat, a: f32, b: f32) -> f32 {
    let (mut sum, mut n) = (0.0, 0);
    let mut t = a.max(0.0);
    while t <= b.min(track.seconds()) {
        let own = matching(t, g, take.flight);
        if (0.0..=take.track.seconds()).contains(&own) {
            let (p, q) = (track.pose(t).joints(), take.track.pose(own).joints());
            let (hp, hq) = (hips(&p), hips(&q));
            sum += (0..N).map(|k| ((p[k] - hp) - turn * (q[k] - hq)).length()).sum::<f32>() / N as f32;
            n += 1;
        }
        t += 1.0 / FPS;
    }
    100.0 * sum / n.max(1) as f32
}

/// One number beside the people's.
#[derive(Clone, Debug)]
pub struct Likeness {
    pub key: &'static str,
    pub now: f32,
    /// The least and the most of any take.
    pub people: (f32, f32),
    /// How far outside that it is, and how far it may be.
    pub gap: f32,
    pub margin: f32,
    /// The gap when it was last noted.
    pub noted: Option<f32>,
}

impl Likeness {
    pub fn unlike(&self) -> bool {
        self.gap > self.margin
    }

    /// Clearly further off than noted, or off and never noted. (Two computers don't play a trick
    /// exactly alike: half a margin is within that.)
    pub fn worse(&self) -> bool {
        self.unlike() && self.noted.is_none_or(|n| self.gap > n.max(0.5 * self.margin) + 0.5 * self.margin)
    }

    pub fn better(&self) -> bool {
        self.noted.is_some_and(|n| n > self.margin && self.gap < n - 0.5 * self.margin)
    }

    pub fn words(&self, v: f32) -> String {
        let t = find(self.key).expect("a trait");
        let gap = if t.unit == "°" { "" } else { " " };
        let v = if v.abs() < 0.5 * 10f32.powi(-(t.decimals as i32)) { 0.0 } else { v };
        format!("{v:.*}{gap}{}", t.decimals, t.unit)
    }

    /// What the people do: "95° to 112°".
    pub fn range(&self) -> String {
        let (a, b) = (self.words(self.people.0), self.words(self.people.1));
        if a == b { a } else { format!("{a} to {b}") }
    }

    pub fn line(&self) -> String {
        let name = find(self.key).expect("a trait").name;
        let who = if self.key.starts_with("pose_") {
            format!("{} (at most {})", self.words(self.now), self.words(self.margin))
        } else {
            format!("{}, a real person {}", self.words(self.now), self.range())
        };
        match self.noted {
            Some(n) if self.worse() => format!("{name}: {who}. Further off than noted: by {} now, {} before", self.words(self.gap), self.words(n)),
            _ => format!("{name}: {who}"),
        }
    }
}

/// The scene beside the people on file, for each number the requirement asks about.
pub fn compare(req: &Requirement, track: &Track, takes: &[Take], gaps: &Gaps) -> Result<Vec<Likeness>, String> {
    if takes.is_empty() || req.like.is_empty() {
        return Ok(Vec::new());
    }
    let Some(game) = flight(track) else { return Err("It never leaves the floor for long, and a real person does".into()) };
    let now = traits(track, game);
    let people: Vec<_> = takes.iter().map(|k| traits(&k.track, k.flight)).collect();
    let turns: Vec<Quat> = takes.iter().map(|k| facing(track, game, &k.track, k.flight)).collect();
    let value = |v: &[(&'static str, f32)], key: &str| v.iter().find(|x| x.0 == key).map_or(0.0, |x| x.1);
    Ok(req
        .like
        .iter()
        .map(|&(key, margin)| {
            let part = match key {
                "pose_wind_up" => Some((game.off - WIND_UP, game.off)),
                "pose_start" => Some((game.off - STEP[0], game.off - STEP[1])),
                "pose_air" => Some((game.off, game.on)),
                "pose_landing" => Some((game.on, game.on + SETTLE)),
                "pose_hands" => Some(game.hands.map_or((0.0, 0.0), |h| (h.down - 0.2, game.off))),
                _ => None,
            };
            let noted = gaps.of(&req.id, key);
            if let Some((a, b)) = part {
                let near = takes.iter().zip(&turns).map(|(k, &turn)| apart(track, game, k, turn, a, b)).fold(f32::MAX, f32::min);
                return Likeness { key, now: near, people: (0.0, 0.0), gap: near, margin, noted };
            }
            let v = value(&now, key);
            let all = || people.iter().map(|p| value(p, key));
            let range = (all().fold(f32::MAX, f32::min), all().fold(f32::MIN, f32::max));
            Likeness { key, now: v, people: range, gap: (range.0 - v).max(v - range.1).max(0.0), margin, noted }
        })
        .collect())
}

/// How far off each number was when it was last noted.
#[derive(Clone, Default)]
pub struct Gaps(Vec<(String, String, f32)>);

const GAPS_HEAD: &str = "# How far each scene was outside what real people do when this was last noted: scene, number, gap.\n# Written by `cargo motion-guard note-gaps`. It approves nothing: it only lets the guard tell a gap\n# that grows from one that is known.\n";

impl Gaps {
    fn path(dir: &Path) -> PathBuf {
        dir.join("gaps.csv")
    }

    pub fn load(dir: &Path) -> Self {
        let text = std::fs::read_to_string(Self::path(dir)).unwrap_or_default();
        let row = |l: &str| {
            let mut p = l.split(',');
            Some((p.next()?.to_string(), p.next()?.to_string(), p.next()?.trim().parse().ok()?))
        };
        Self(text.lines().filter(|l| !l.starts_with('#')).filter_map(row).collect())
    }

    pub fn of(&self, scene: &str, key: &str) -> Option<f32> {
        self.0.iter().find(|g| g.0 == scene && g.1 == key).map(|g| g.2)
    }

    /// Replaces what is noted about a scene with its present gaps.
    pub fn note(&mut self, scene: &str, now: &[Likeness]) {
        self.0.retain(|g| g.0 != scene);
        self.0.extend(now.iter().filter(|l| l.unlike()).map(|l| (scene.to_string(), l.key.to_string(), l.gap)));
    }

    pub fn save(&self, dir: &Path) -> std::io::Result<()> {
        let rows: String = self.0.iter().map(|(s, k, g)| format!("{s},{k},{g:.2}\n")).collect();
        std::fs::write(Self::path(dir), format!("{GAPS_HEAD}{rows}"))
    }
}

#[cfg(test)]
mod tests {
    use super::super::scenes;
    use super::*;

    fn people(scene: &str) -> Vec<Take> {
        load(&folder(Path::new(env!("CARGO_MANIFEST_DIR"))), scene).unwrap()
    }

    /// The margins have to leave room for how people differ: beside the others, each real person may
    /// stand alone in one number at most.
    #[test]
    fn a_real_back_flip_is_like_the_other_real_ones() {
        let req = &scenes(&["back-flip".into()]).unwrap()[0].0;
        let all = people("back-flip");
        assert!(all.len() >= 4);
        for one in &all {
            let others: Vec<Take> = all.iter().filter(|t| t.name != one.name).cloned().collect();
            let off = compare(req, &one.track, &others, &Gaps::default()).unwrap();
            let off: Vec<String> = off.iter().filter(|l| l.unlike()).map(Likeness::line).collect();
            // The one in the gym raises the arms less and jumps higher than all the others.
            assert!(off.len() <= 2, "{}: {off:#?}", one.name);
        }
    }

    /// The back flip of a real person, played by the game's character, passes. The same flip with the
    /// arms left hanging, or with straight legs, doesn't.
    #[test]
    fn a_good_flip_passes_and_a_spoiled_one_does_not() {
        let req = &scenes(&["back-flip".into()]).unwrap()[0].0;
        let all = people("back-flip");
        let off = |spoil: &dyn Fn(&mut BonePose)| {
            let mut track = all[0].track.clone();
            track.frames.iter_mut().for_each(|f| spoil(&mut f.pose));
            let found = compare(req, &track, &all, &Gaps::default()).unwrap();
            found.iter().filter(|l| l.worse()).map(|l| l.key).collect::<Vec<_>>()
        };
        assert!(off(&|_| {}).is_empty());
        let arms = off(&|p| (6..=8).chain(10..=12).for_each(|b| p.rot[b] = p.rot[2]));
        assert!(arms.contains(&"arms_up"), "{arms:?}");
        let legs = off(&|p| [14, 15, 16, 18, 19, 20].into_iter().for_each(|b| p.rot[b] = p.rot[if b < 17 { 13 } else { 17 }]));
        assert!(legs.contains(&"tuck_knees") && legs.contains(&"wind_up_knee"), "{legs:?}");
    }

    /// A corkscrew goes off one leg while the other one swings up. Off both feet it is found.
    #[test]
    fn a_corkscrew_off_both_feet_is_found() {
        let req = &scenes(&["corkscrew".into()]).unwrap()[0].0;
        let all = people("corkscrew");
        let one = all.iter().find(|t| t.name == "gym").unwrap();
        let worse = |track: &Track| {
            let found = compare(req, track, &all, &Gaps::default()).unwrap();
            found.iter().filter(|l| l.worse()).map(|l| l.key).collect::<Vec<_>>()
        };
        assert!(worse(&one.track).is_empty());
        let mut track = one.track.clone();
        let off = (one.flight.off * FPS) as usize;
        for f in &mut track.frames[..=off] {
            (0..4).for_each(|b| f.pose.rot[17 + b] = f.pose.rot[13 + b]);
        }
        let found = worse(&track);
        assert!(found.contains(&"kick_knee") && found.contains(&"kick_foot"), "{found:?}");
    }

    /// Before the kick a person steps in: that leg far behind, the trunk leaning, the arm on that side back.
    /// Upright on closed legs with the arms in front, as the game's character used to stand there, it is found.
    #[test]
    fn a_corkscrew_without_a_step_into_it_is_found() {
        let req = &scenes(&["corkscrew".into()]).unwrap()[0].0;
        let all = people("corkscrew");
        let one = all.iter().find(|t| t.name == "gym").unwrap();
        let mut track = one.track.clone();
        for f in &mut track.frames[..((one.flight.off - STEP[1]) * FPS) as usize + 1] {
            let level = Quat::from_rotation_arc((f.pose.rot[2] * Vec3::Y).normalize(), Vec3::Y);
            f.pose.rot = f.pose.rot.map(|r| level * r);
            (0..4).for_each(|b| f.pose.rot[17 + b] = f.pose.rot[13 + b]);
            (0..3).for_each(|b| f.pose.rot[10 + b] = f.pose.rot[2] * Quat::from_rotation_x(0.6));
        }
        let found = compare(req, &track, &all, &Gaps::default()).unwrap();
        let found: Vec<_> = found.iter().filter(|l| l.unlike()).map(|l| l.key).collect();
        for key in ["kick_from", "kick_arm", "lean_in"] {
            assert!(found.contains(&key), "{key}: {found:?}");
        }
    }

    /// The faults that the pictures of the game's back flip showed, put into a real one: the number
    /// that is named after each finds it.
    #[test]
    fn each_fault_seen_in_the_pictures_has_its_number() {
        let req = &scenes(&["back-flip".into()]).unwrap()[0].0;
        let all = people("back-flip");
        let f = all[0].flight;
        let found = |from: f32, to: f32, spoil: &dyn Fn(&mut BonePose)| {
            let mut track = all[0].track.clone();
            for (_, frame) in track.frames.iter_mut().enumerate().filter(|(i, _)| (from..=to).contains(&(*i as f32 / FPS))) {
                spoil(&mut frame.pose);
            }
            let g = flight(&track).unwrap();
            assert!((g.off - f.off).abs() < 0.03 && (g.on - f.on).abs() < 0.03);
            let off = compare(req, &track, &all, &Gaps::default()).unwrap();
            off.iter().filter(|l| l.worse()).map(|l| l.key).collect::<Vec<_>>()
        };
        // Bones turned like the chest point straight down along it.
        let (left, right, legs) = (6..=8, 10..=12, 13..=20);
        let arms = |p: &mut BonePose, l: Quat, r: Quat| {
            left.clone().for_each(|b| p.rot[b] = p.rot[2] * l);
            right.clone().for_each(|b| p.rot[b] = p.rot[2] * r);
        };
        let quarter = std::f32::consts::FRAC_PI_2;
        let mid = 0.5 * (f.off + f.on);
        for (key, got) in [
            ("early_fold", found(f.off + 0.07, f.off + 0.13, &|p| legs.clone().for_each(|b| p.rot[b] = p.rot[0]))),
            ("elbows_out", found(mid - 0.05, mid + 0.1, &|p| arms(p, Quat::from_rotation_z(-quarter), Quat::from_rotation_z(quarter)))),
            // The upper body stands up over the legs.
            ("late_unfold", found(f.on - 0.05, f.on + 0.05, &|p| {
                let up = Quat::from_axis_angle(p.rot[0] * Vec3::X, 0.8 * quarter);
                (0..=12).for_each(|b| p.rot[b] = up * p.rot[b]);
            })),
            ("arms_after", found(f.on + 0.1, f.on + 0.4, &|p| arms(p, Quat::from_rotation_x(-0.9 * quarter), Quat::from_rotation_x(-0.9 * quarter)))),
        ] {
            assert!(got.contains(&key), "{key}: {got:?}");
        }
    }

    /// The same for what was wrong with the side flip: it left the floor standing upright on both feet, and
    /// stretched out like a star halfway round.
    #[test]
    fn each_fault_of_the_side_flip_has_its_number() {
        let req = &scenes(&["side-flip".into()]).unwrap()[0].0;
        let all = people("side-flip");
        for take in &all {
            let f = take.flight;
            let found = |from: f32, to: f32, spoil: &dyn Fn(&mut BonePose)| {
                let mut track = take.track.clone();
                for (_, frame) in track.frames.iter_mut().enumerate().filter(|(i, _)| (from..=to).contains(&(*i as f32 / FPS))) {
                    spoil(&mut frame.pose);
                }
                let off = compare(req, &track, &all, &Gaps::default()).unwrap();
                off.iter().filter(|l| l.worse()).map(|l| l.key).collect::<Vec<_>>()
            };
            assert!(found(0.0, 0.0, &|_| {}).is_empty());
            let third = (f.on - f.off) / 3.0;
            for (key, got) in [
                ("take_off_tip", found(f.off - 0.02, f.off + 0.02, &|p| {
                    let up = Quat::from_rotation_arc(p.rot[2] * Vec3::Y, Vec3::Y);
                    (0..=12).for_each(|b| p.rot[b] = up * p.rot[b]);
                })),
                ("feet_apart", found(f.off + 0.05, f.off + 0.09, &|p| (17..=20).for_each(|b| p.rot[b] = p.rot[b - 4]))),
                ("stays_folded", found(f.on - 1.2 * third, f.on - 0.8 * third, &|p| (13..=20).for_each(|b| p.rot[b] = p.rot[0]))),
            ] {
                assert!(got.contains(&key), "{} {key}: {got:?}", take.name);
            }
        }
    }

    #[test]
    fn a_known_gap_is_reported_and_a_growing_one_breaks() {
        let l = |gap: f32, noted: Option<f32>| Likeness { key: "arms_up", now: 0.0, people: (0.0, 0.0), gap, margin: 30.0, noted };
        assert!(!l(29.0, None).unlike());
        assert!(l(31.0, None).worse());
        assert!(l(60.0, Some(60.0)).unlike() && !l(60.0, Some(60.0)).worse());
        assert!(l(80.0, Some(60.0)).worse());
        assert!(l(40.0, Some(60.0)).better());
    }

    /// Nothing in the air pulls on a thrown body but gravity, which the numbers find again.
    #[test]
    fn free_fall_is_told_from_a_pull() {
        let pose = people("back-flip")[0].track.frames[0].pose;
        let play = |pull: f32| {
            let height = |t: f32| 3.0 * t - 0.5 * 9.81 * t * t + if t > 0.3 { 0.5 * pull * (t - 0.3) * (t - 0.3) } else { 0.0 };
            let frame = |i: usize| Frame { pose: BonePose { pelvis: Vec3::Y * height(i as f32 / FPS), ..pose }, planted: [false; 2], phase: 0 };
            let track = Track { frames: (0..40).map(frame).collect(), eyes: Vec::new() };
            free_fall(&track, Flight::new(0.0, 39.0 / FPS))
        };
        let (fall, off) = play(0.0);
        assert!((fall - 9.81).abs() < 0.05 && off < 0.05, "{fall} {off}");
        assert!(play(9.0).1 > 1.5);
    }
}
