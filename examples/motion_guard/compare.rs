//! The approved version of every scene, and how the current one differs from it.

use std::path::{Path, PathBuf};

use bevy::math::Vec3;
use game_tricking::motion_edits::RunEdits;

use super::list::Requirement;
use super::measure::{self, measure, Values};
use super::person::Likeness;
use super::scenario::{Kind, Played, Scenario};
use super::starts::{clearly_more, Share, Starts};
use super::track::{Track, FPS, N};

/// How many slightly different starts show how much the scene varies by itself.
const NUDGES: usize = 6;
/// Joints further apart than this on average (m) count as a different motion, however exactly the
/// scene repeats, and so does a tenth of a second further apart than `MOMENT_SLACK`.
const POSE_SLACK: f32 = 0.006;
const MOMENT_SLACK: f32 = 0.025;
const PATH_SLACK: f32 = 0.05;
/// Frames in a tenth of a second.
const WINDOW: usize = 6;

/// A stored version of a scene.
#[derive(Clone)]
pub struct Baseline {
    pub track: Track,
    /// Key, value, and how far it moved when the start was nudged.
    pub numbers: Vec<(String, f32, f32)>,
    /// The same for the joints in each tenth of a second (m): after an impact a fall ends a
    /// little differently every time, before it nothing varies.
    pub wobble: Vec<f32>,
    /// The same for the path (m).
    pub path_wobble: f32,
    /// The scene from many starts, if it varies.
    pub starts: Option<Starts>,
    /// Whether a person approved it; otherwise it only records how things were.
    pub approved: bool,
    /// Whether it was played just now with earlier edits, for want of a kept version.
    pub stand_in: bool,
    pub by: String,
    pub date: String,
    pub commit: String,
    pub note: String,
}

/// How far two versions of a scene are apart (m).
#[derive(Clone, Default, Debug)]
pub struct Distance {
    /// All joints on average, with the hips over the same spot, in each tenth of a second.
    pub tenths: Vec<f32>,
    /// Time of the first of them (s).
    pub from: f32,
    /// Furthest distance between the spots the hips are over.
    pub path: f32,
}

impl Distance {
    pub fn mean(&self) -> f32 {
        self.tenths.iter().sum::<f32>() / self.tenths.len().max(1) as f32
    }

    /// The worst tenth of a second, and when it is.
    pub fn worst(&self) -> (f32, f32) {
        let worst = self.tenths.iter().enumerate().fold((0, 0.0f32), |b, (i, &d)| if d > b.1 { (i, d) } else { b });
        (worst.1, self.from + (worst.0 as f32 + 0.5) * WINDOW as f32 / FPS)
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Verdict {
    /// Moves as approved.
    Same,
    /// Moves differently, within all limits.
    Changed,
    /// Breaks a limit that the approved version keeps, or that has no version to go by.
    Broken,
    /// Moves as recorded, and as recorded breaks a limit: known, not new.
    KnownFault,
    /// Nothing to compare with yet.
    New,
}

impl Verdict {
    pub fn word(self) -> &'static str {
        match self {
            Verdict::Same => "SAME",
            Verdict::Changed => "CHANGED",
            Verdict::Broken => "BROKEN",
            Verdict::KnownFault => "KNOWN FAULT",
            Verdict::New => "NEW",
        }
    }

    pub fn needs_a_look(self) -> bool {
        matches!(self, Verdict::Changed | Verdict::Broken)
    }
}

pub struct Row {
    pub key: &'static str,
    pub now: f32,
    pub approved: Option<f32>,
    pub changed: bool,
    pub limit: Option<String>,
    pub breaks: bool,
    /// In how many of the many starts it breaks the limit, or falls: now, and in the kept version.
    pub starts: Option<(Share, Option<Share>)>,
}

pub struct Outcome {
    pub verdict: Verdict,
    pub rows: Vec<Row>,
    pub distance: Option<Distance>,
    /// In plain words, the most important first.
    pub reasons: Vec<String>,
    /// The scene beside real people doing the same.
    pub people: Vec<Likeness>,
}

impl Outcome {
    /// Adds the comparison with real people. A gap that grew breaks the scene. One that was noted
    /// is a known fault, unless a person approved the motion as it is.
    pub fn beside_people(&mut self, people: Result<Vec<Likeness>, String>, approved: bool) {
        let people = match people {
            Ok(p) => p,
            Err(e) => {
                self.verdict = Verdict::Broken;
                self.reasons.insert(0, e);
                return;
            }
        };
        let line = |l: &Likeness| format!("Unlike a real person. {}", l.line());
        let worse: Vec<String> = people.iter().filter(|l| l.worse()).map(line).collect();
        if !worse.is_empty() {
            self.verdict = Verdict::Broken;
            self.reasons.splice(0..0, worse);
        }
        let known: Vec<&Likeness> = people.iter().filter(|l| l.unlike() && !l.worse()).collect();
        if !known.is_empty() && self.verdict == Verdict::New && !approved {
            self.verdict = Verdict::KnownFault;
        }
        self.reasons.extend(known.into_iter().map(line));
        let closer = people.iter().filter(|l| l.better());
        self.reasons.extend(closer.map(|l| {
            format!("Closer to a real person than noted. {} (`cargo motion-guard note-gaps` keeps it)", l.line())
        }));
        self.people = people;
    }
}

/// Matching times in two versions of a scene: steady runs are lined up at every landing, as steps
/// drift apart otherwise; everything else runs by the clock.
pub struct Align {
    marks: Vec<(f32, f32)>,
}

impl Align {
    pub fn new(scene: &Scenario, from: &Track, to: &Track) -> Self {
        let mut marks = Vec::new();
        if matches!(scene.kind, Kind::Gait | Kind::Curve { .. }) {
            let (a, b) = (from.landings(), to.landings());
            // Both start at the first landing of the same foot.
            if let Some(&(_, foot)) = a.first() {
                let b: Vec<_> = b.into_iter().skip_while(|l| l.1 != foot).collect();
                marks = a.iter().zip(&b).take_while(|(x, y)| x.1 == y.1).map(|(x, y)| (x.0, y.0)).collect();
            }
            if marks.len() < 2 {
                marks.clear();
            }
        }
        Self { marks }
    }

    pub fn lined_up(&self) -> bool {
        !self.marks.is_empty()
    }

    /// The time in the other version that belongs to `t` in the first.
    pub fn map(&self, t: f32) -> f32 {
        if self.marks.is_empty() {
            return t;
        }
        let k = self.marks.partition_point(|m| m.0 <= t).clamp(1, self.marks.len() - 1);
        let ((a0, b0), (a1, b1)) = (self.marks[k - 1], self.marks[k]);
        b0 + (t - a0) * (b1 - b0) / (a1 - a0).max(1e-3)
    }

    /// The part of the first version that has a counterpart (s).
    pub fn range(&self, from: &Track) -> (f32, f32) {
        match (self.marks.first(), self.marks.last()) {
            (Some(a), Some(b)) => (a.0, b.0),
            _ => (0.0, from.seconds()),
        }
    }
}

pub fn distance(scene: &Scenario, now: &Track, then: &Track) -> Distance {
    let align = Align::new(scene, now, then);
    let (a, b) = align.range(now);
    let spot = |v: Vec3| Vec3::new(v.x, 0.0, v.z);
    let (now0, then0) = (spot(now.pose(a).pelvis), spot(then.pose(align.map(a)).pelvis));
    let mut each = Vec::new();
    let mut path = 0.0f32;
    let mut t = a;
    while t <= b + 1e-4 {
        let (p, q) = (now.pose(t), then.pose(align.map(t)));
        let (jp, jq) = (p.joints(), q.joints());
        let shift = spot(p.pelvis) - spot(q.pelvis);
        let mut apart = (0..N).map(|k| (jp[k] - jq[k] - shift).length()).sum::<f32>() / N as f32;
        if let (Some(e), Some(f)) = (now.eye(t), then.eye(align.map(t))) {
            // The camera counts like a body of its own: where it is and what it looks at.
            let (x, y) = ((e.at - f.at - shift).length(), (e.turned * Vec3::ONE - f.turned * Vec3::ONE).length());
            apart = apart.max(0.5 * (x + y));
        }
        each.push(apart);
        path = path.max((shift - (now0 - then0)).length());
        t += 1.0 / FPS;
    }
    if !align.marks.is_empty() {
        // Steps line up, so a longer or shorter way is in the speed, not here.
        path = 0.0;
    }
    Distance {
        tenths: each.chunks(WINDOW).map(|w| w.iter().sum::<f32>() / w.len() as f32).collect(),
        from: a,
        path,
    }
}

pub fn folder(repo: &Path) -> PathBuf {
    repo.join("motion_guard/baseline")
}

impl Baseline {
    /// The scene as it is now, with how much it varies when its start is nudged, but without the many
    /// starts.
    pub fn of_now(scene: &Scenario, played: &Played, values: &Values) -> Self {
        let mut numbers: Vec<(String, f32, f32)> = values.iter().map(|v| (v.0.to_string(), v.1, 0.0)).collect();
        let (mut wobble, mut path_wobble) = (Vec::new(), 0.0f32);
        for k in 0..NUDGES {
            let side = if k % 2 == 0 { 1.0 } else { -1.0 };
            let other = scene.play(side * (1 + k / 2) as f32, &played.edits);
            for (n, v) in numbers.iter_mut().zip(measure(scene, &other)) {
                n.2 = n.2.max((v.1 - n.1).abs());
            }
            let d = distance(scene, &other.track, &played.track);
            wobble.resize(d.tenths.len().max(wobble.len()), 0.0);
            wobble.iter_mut().zip(&d.tenths).for_each(|(w, d): (&mut f32, &f32)| *w = w.max(*d));
            path_wobble = path_wobble.max(d.path);
        }
        Self {
            track: played.track.clone(),
            numbers,
            wobble,
            path_wobble,
            starts: None,
            approved: false,
            stand_in: false,
            by: String::new(),
            date: String::new(),
            commit: String::new(),
            note: String::new(),
        }
    }

    /// The scene with other running edits, for one that has no kept version.
    pub fn stand_in(scene: &Scenario, edits: &RunEdits) -> Self {
        let played = scene.play(0.0, edits);
        let values = measure(scene, &played);
        let starts = Some(Starts::play(scene, edits)).filter(Starts::vary);
        Self { stand_in: true, starts, ..Self::of_now(scene, &played, &values) }
    }

    pub fn load(dir: &Path, id: &str) -> Result<Option<Self>, String> {
        let path = dir.join(format!("{id}.csv"));
        let Ok(text) = std::fs::read_to_string(&path) else { return Ok(None) };
        let track = std::fs::read(dir.join(format!("{id}.track"))).map_err(|e| format!("{id}.track: {e}"))?;
        let mut out = Self {
            track: Track::from_bytes(&track).map_err(|e| format!("{id}.track: {e}"))?,
            numbers: Vec::new(),
            wobble: Vec::new(),
            path_wobble: 0.0,
            starts: None,
            approved: false,
            stand_in: false,
            by: String::new(),
            date: String::new(),
            commit: String::new(),
            note: String::new(),
        };
        if let Ok(b) = std::fs::read(dir.join(format!("{id}.starts"))) {
            out.starts = Some(Starts::from_bytes(&b).map_err(|e| format!("{id}.starts: {e}"))?);
        }
        for line in text.lines().filter(|l| !l.starts_with('#') && !l.is_empty()) {
            let (tag, rest) = line.split_once(',').ok_or(format!("{id}.csv: {line}"))?;
            let nums = || -> Vec<f32> { rest.split(',').filter_map(|v| v.parse().ok()).collect() };
            match tag {
                "status" => out.approved = rest == "approved",
                "by" => out.by = rest.into(),
                "date" => out.date = rest.into(),
                "commit" => out.commit = rest.into(),
                "note" => out.note = rest.into(),
                "wobble" => out.wobble = nums(),
                "path_wobble" => out.path_wobble = nums().first().copied().unwrap_or(0.0),
                key => {
                    let v = nums();
                    if let [value, by] = v[..] {
                        out.numbers.push((key.into(), value, by));
                    }
                }
            }
        }
        Ok(Some(out))
    }

    pub fn save(&self, dir: &Path, id: &str) -> std::io::Result<()> {
        std::fs::create_dir_all(dir)?;
        std::fs::write(dir.join(format!("{id}.track")), self.track.to_bytes())?;
        let starts = dir.join(format!("{id}.starts"));
        match &self.starts {
            Some(s) => std::fs::write(starts, s.to_bytes())?,
            // (An earlier version may have varied.)
            None if starts.exists() => std::fs::remove_file(starts)?,
            None => {}
        }
        let mut s = String::from("# Written by `cargo motion-guard approve` or `record`. Number, value, and how far it moves\n# when the start of the scene is nudged by a few mm/s.\n");
        s += &format!("status,{}\n", if self.approved { "approved" } else { "recorded" });
        for (k, v) in [("by", &self.by), ("date", &self.date), ("commit", &self.commit), ("note", &self.note)] {
            if !v.is_empty() {
                s += &format!("{k},{}\n", v.replace('\n', " "));
            }
        }
        let wobble: Vec<String> = self.wobble.iter().map(|w| format!("{w:.4}")).collect();
        s += &format!("wobble,{}\npath_wobble,{:.4}\n", wobble.join(","), self.path_wobble);
        for (key, value, by) in &self.numbers {
            s += &format!("{key},{value:.4},{by:.4}\n");
        }
        std::fs::write(dir.join(format!("{id}.csv")), s)
    }

    fn number(&self, key: &str) -> Option<(f32, f32)> {
        self.numbers.iter().find(|n| n.0 == key).map(|n| (n.1, n.2))
    }
}

fn shown(key: &str, v: f32) -> String {
    let (d, unit) = measure::number(key).map_or((2, ""), |n| (n.decimals, n.unit));
    let v = if v.abs() < 0.5 * 10f32.powi(-(d as i32)) { 0.0 } else { v };
    let gap = if unit.is_empty() || unit == "°" { "" } else { " " };
    format!("{v:.d$}{gap}{unit}")
}

/// A number the way people read it: "12.3°", and yes or no for what either happens or doesn't.
pub fn words(key: &str, v: f32) -> String {
    match key {
        "fell" | "recognised" => if v > 0.5 { "yes" } else { "no" }.into(),
        _ => shown(key, v),
    }
}

/// A limit next to its number.
pub fn limit_words(key: &str, limit: &str) -> String {
    match (key, limit) {
        ("fell" | "recognised", "0") => "should be no".into(),
        ("fell" | "recognised", "1") => "should be yes".into(),
        _ => limit.into(),
    }
}

/// What a broken limit means, as a sentence.
fn broken(key: &str, name: &str, now: f32, limit: &str) -> String {
    match (key, now > 0.5) {
        ("fell", true) => "It falls, and shouldn't".into(),
        ("fell", false) => "It doesn't fall, and should".into(),
        ("recognised", _) => "The game doesn't recognise the trick as this one".into(),
        ("righted_from", _) => format!("It is stood up from a tilt of {} without a get up (limit: {limit})", words(key, now)),
        _ => format!("{name}: {} (limit: {limit})", words(key, now)),
    }
}

/// The many starts to compare with `base`: of a scene that varied, that is new, or that now varies.
pub fn starts(scene: &Scenario, played: &Played, base: Option<&Baseline>) -> Option<Starts> {
    match base {
        Some(b) if b.starts.is_none() => Starts::play_if_it_varies(scene, played),
        _ => Some(Starts::play(scene, &played.edits)).filter(|s| base.is_some() || s.vary()),
    }
}

/// `starts` are the ones from `starts`.
pub fn judge(
    scene: &Scenario,
    req: &Requirement,
    played: &Played,
    values: &Values,
    starts: Option<&Starts>,
    base: Option<&Baseline>,
) -> Outcome {
    let mut reasons = Vec::new();
    let mut later = Vec::new();
    let mut rows = Vec::new();
    let (mut broke, mut known) = (false, false);
    // What the starts did in the kept version, which all did the same if none are kept.
    let before = base.filter(|_| starts.is_some()).map(|b| match &b.starts {
        Some(s) => s.clone(),
        None => Starts::alike(&b.track, &b.numbers),
    });
    let mut other_ways = false;
    for &(key, now) in values {
        let name = measure::number(key).map_or(key, |n| n.name);
        let then = base.and_then(|b| b.number(key));
        let slack = measure::number(key).map_or(0.0, |n| n.slack);
        // (A scene that varies is one of many in the kept version, and another machine plays another
        // one of them: no change as long as the kept starts did that too.)
        let usual = base.and_then(|b| b.starts.as_ref()).and_then(|s| s.range(key));
        let changed = then.is_some_and(|(v, by)| (now - v).abs() > slack.max(2.0 * by))
            && usual.is_none_or(|(low, high)| now < low - slack || now > high + slack);
        let limit = req.limits.iter().find(|l| l.key == key);
        let breaks = limit.is_some_and(|l| !l.holds(now));
        if breaks {
            let before = then.is_some_and(|(v, _)| !limit.unwrap().holds(v));
            let line = broken(key, name, now, &limit.unwrap().text());
            if before {
                known = true;
                later.push(match then {
                    Some((v, _)) if changed => format!("{line}, {} before", words(key, v)),
                    _ => format!("{line}, as before"),
                });
            } else {
                broke = true;
                reasons.push(line);
            }
        } else if changed {
            later.push(format!("{name}: {} before, {} now", words(key, then.unwrap().0), words(key, now)));
        }
        let count = |s: &Starts| match limit {
            Some(l) => s.breaking(l),
            None if key == "fell" => s.count(key, |v| v > 0.5),
            None => None,
        };
        let often = starts.and_then(count).map(|n| (n, before.as_ref().and_then(count)));
        if let Some((n, then)) = often {
            let since = then.map_or(String::new(), |t| format!(", {t} before"));
            let what = match limit {
                Some(l) if key == "fell" => format!("{} in {n} starts", if l.max < 0.5 { "It falls" } else { "It doesn't fall" }),
                Some(l) => format!("{name}: breaks its limit in {n} starts (limit: {})", limit_words(key, &l.text())),
                None => format!("It falls in {n} starts"),
            };
            let t = then.unwrap_or(n);
            if limit.is_some() && clearly_more(n, t) {
                broke = true;
                reasons.push(format!("{what}{since}"));
            } else if limit.is_none() && (clearly_more(n, t) || clearly_more(t, n)) {
                other_ways = true;
                later.push(format!("{what}{since}"));
            } else if n.n > 0 && (limit.is_some() || base.is_none() && n.n < n.of) && !(breaks && n.n == n.of) {
                // One odd start can be another machine's rounding, but should be known.
                later.push(format!("{what}{since}"));
            }
        }
        rows.push(Row {
            key,
            now,
            approved: then.map(|t| t.0),
            changed,
            limit: limit.map(Limit::text),
            breaks,
            starts: often,
        });
    }
    use super::list::Limit;
    let Some(base) = base else {
        reasons.append(&mut later);
        // (A limit is a requirement whether or not a version is kept.)
        let verdict = if broke { Verdict::Broken } else { Verdict::New };
        return Outcome { verdict, rows, distance: None, reasons, people: Vec::new() };
    };
    let d = distance(scene, &played.track, &base.track);
    // Tenths of a second further apart than nudged or kept starts ever are, and the average over those
    // that hardly vary.
    let wobble = |i: usize| base.wobble.get(i).or(base.wobble.last()).copied().unwrap_or(0.0);
    let spread = base.starts.as_ref().map(Starts::spread).unwrap_or_default();
    // (A tenth of a second lies between two looks.)
    let apart_at = |i: usize| spread.get(i).or(spread.last()).copied().unwrap_or(0.0);
    let usual = |i: usize| (3.0 * wobble(i)).max(1.5 * apart_at(i).max(apart_at(i + 1)));
    let far = d.tenths.iter().enumerate().any(|(i, &x)| x > MOMENT_SLACK.max(usual(i)));
    let calm: Vec<f32> = (0..d.tenths.len()).filter(|&i| wobble(i) < POSE_SLACK).map(|i| d.tenths[i]).collect();
    let off = !calm.is_empty() && calm.iter().sum::<f32>() / calm.len() as f32 > POSE_SLACK;
    let strayed = d.path > PATH_SLACK.max(3.0 * base.path_wobble);
    let moved = far || off || strayed;
    if moved {
        let (worst, at) = d.worst();
        later.insert(
            0,
            format!(
                "The joints are {:.1} cm apart on average, most at {at:.1} s ({:.1} cm)",
                100.0 * d.mean(),
                100.0 * worst
            ),
        );
        if strayed {
            later.insert(1, format!("It is up to {:.0} cm from where it was", 100.0 * d.path));
        }
    }
    let apart = starts.zip(before.as_ref()).map(|(now, then)| now.apart(then)).filter(|a| a.changed);
    if let Some(a) = apart {
        let line = format!(
            "From many slightly different starts it moves differently: {:.1} cm apart at {:.1} s, beyond what varies by itself",
            100.0 * a.by,
            a.at
        );
        later.insert(moved as usize, line);
    }
    let changed = moved || apart.is_some() || other_ways || rows.iter().any(|r| r.changed);
    reasons.append(&mut later);
    let verdict = if broke {
        Verdict::Broken
    } else if changed {
        Verdict::Changed
    } else if known {
        Verdict::KnownFault
    } else {
        Verdict::Same
    };
    Outcome { verdict, rows, distance: Some(d), reasons, people: Vec::new() }
}
