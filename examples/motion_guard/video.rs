//! Puts a scene's video and contact sheet together: the approved and the current character as
//! stick figures side by side and over each other, both in the game's own graphics, and the
//! numbers underneath. Once at normal speed, then slowed down.

use std::io::Write;
use std::path::{Path, PathBuf};
use std::process::{Command, Stdio};

use bevy::math::{Quat, Vec3};
use game_tricking::get_up::BonePose;

use super::compare::{limit_words, words, Align, Baseline, Outcome, Row, Verdict};
use super::cycle::Cycle;
use super::draw::{fit, text_width, Area, Canvas, Color};
use super::game::{self, Block};
use super::list::Requirement;
use super::measure::{self, hips};
use super::person::{self, Flight, Likeness, Take};
use super::player_view::Eye;
use super::scenario::{Kind, Scenario, View};
use super::track::*;

const W: usize = 1280;
const HEAD: usize = 84;
const STICKS: usize = 440;
const NUMBERS: usize = 118;
const VIDEO_FPS: f32 = 60.0;
const SLOW: f32 = 4.0;

const PAPER: Color = [238, 235, 228];
const INK: Color = [30, 30, 30];
const SOFT: Color = [95, 95, 95];
const FAINT: Color = [205, 200, 190];
/// Right side of the body, left side, and the middle.
type Ink = [Color; 3];
const APPROVED: Ink = [[150, 175, 225], [30, 70, 170], [60, 90, 160]];
const NOW: Ink = [[245, 185, 120], [215, 95, 20], [170, 80, 30]];
const RECORDED: Ink = [[165, 200, 165], [40, 120, 60], [70, 120, 80]];
const RED: Color = [190, 30, 30];

pub fn verdict_color(v: Verdict) -> Color {
    match v {
        Verdict::Same => [45, 130, 70],
        Verdict::Changed => [190, 110, 0],
        Verdict::Broken => RED,
        Verdict::KnownFault => [120, 70, 150],
        Verdict::New => [90, 100, 115],
    }
}

/// A figure to draw, in metres, with +Y up.
struct Stick {
    /// Hips, spine, neck and head.
    back: Vec<Vec3>,
    face: Option<Vec3>,
    /// Left and right: shoulder, elbow, wrist.
    arms: [[Vec3; 3]; 2],
    /// Left and right: hip, knee, ankle, toe.
    legs: [[Vec3; 4]; 2],
    planted: [bool; 2],
}

impl Stick {
    fn of(pose: &BonePose, planted: [bool; 2]) -> Self {
        let j = pose.joints();
        Self {
            back: vec![hips(&j), j[1], j[2], j[NECK], j[HEAD_JOINT]],
            face: Some(pose.rot[HEAD_JOINT] * Vec3::NEG_Z),
            arms: [0, 1].map(|s| [j[SHOULDER[s]], j[ELBOW[s]], j[WRIST[s]]]),
            legs: [0, 1].map(|s| [j[HIP[s]], j[KNEE[s]], j[ANKLE[s]], j[TOE[s]]]),
            planted,
        }
    }

    /// A recorded runner at `phase` of the stride, as tall as a leg of `leg` metres makes them.
    fn recorded(c: &Cycle, phase: f32, leg: f32) -> Self {
        let n = c.joints.len();
        let x = phase.rem_euclid(1.0) * n as f32;
        let i = x as usize % n;
        let f = super::cycle::mix(&c.joints[i], &c.joints[(i + 1) % n], x.fract());
        // Right, up and forward, where the scene runs along -Z.
        let p = |k: usize| Vec3::new(f[k][0], f[k][1], -f[k][2]) * (leg / c.leg);
        Self {
            back: vec![p(0), p(1), p(2), p(3), p(4)],
            face: None,
            arms: [[p(5), p(6), p(7)], [p(12), p(13), p(14)]],
            legs: [[p(8), p(9), p(10), p(11)], [p(15), p(16), p(17), p(18)]],
            planted: c.contact[i],
        }
    }
}

const HEAD_JOINT: usize = super::track::HEAD;

/// Where a point in the scene lands in a panel.
struct Lens {
    right: Vec3,
    up: Vec3,
    back: Vec3,
    scale: f32,
    /// The point drawn at `at`.
    center: Vec3,
    at: [f32; 2],
}

impl Lens {
    fn new(view: View, center: Vec3, a: Area) -> Self {
        let turned = Quat::from_rotation_y(view.around.to_radians()) * Quat::from_rotation_x(-view.down.to_radians());
        Self {
            right: turned * Vec3::X,
            up: turned * Vec3::Y,
            back: turned * Vec3::Z,
            scale: 0.86 * (a.y1 - a.y0) / view.tall,
            center: Vec3::new(center.x, 0.0, center.z),
            at: [0.5 * (a.x0 + a.x1), a.y1 - (0.06 + 0.16 * view.down.to_radians().sin()) * (a.y1 - a.y0)],
        }
    }

    fn see(&self, p: Vec3) -> [f32; 2] {
        let p = p - self.center;
        [self.at[0] + p.dot(self.right) * self.scale, self.at[1] - p.dot(self.up) * self.scale]
    }

    /// As the player's camera sees it, with the middle of the scene in the middle of the panel.
    fn through(eye: Eye, view: View, center: Vec3, a: Area) -> Self {
        Self {
            right: eye.turned * Vec3::X,
            up: eye.turned * Vec3::Y,
            back: eye.turned * Vec3::Z,
            scale: 0.86 * (a.y1 - a.y0) / view.tall,
            center: Vec3::new(center.x, 1.1, center.z),
            at: [0.5 * (a.x0 + a.x1), 0.5 * (a.y0 + a.y1)],
        }
    }
}

fn floor(c: &mut Canvas, lens: &Lens, flat: bool, a: Area) {
    let grey = [176, 171, 162];
    if flat {
        let y = lens.at[1];
        c.line([a.x0 + 10.0, y], [a.x1 - 10.0, y], 3.0, [110, 110, 110]);
        // A mark every half metre shows how the floor passes by.
        let along = lens.center.dot(lens.right);
        for k in (2.0 * (along - 3.0)) as i32..=(2.0 * (along + 3.0)) as i32 {
            let x = lens.at[0] + (0.5 * k as f32 - along) * lens.scale;
            if x > a.x0 + 12.0 && x < a.x1 - 6.0 {
                c.line([x, y], [x - 9.0, y + 12.0], 1.5, grey);
            }
        }
        return;
    }
    // Squares of half a metre within a circle around the character.
    const R: f32 = 1.6;
    let m = Vec3::new(lens.center.x, 0.0, lens.center.z);
    for k in -4..=4 {
        for along_x in [false, true] {
            let mid = if along_x { m.z } else { m.x };
            let at = ((2.0 * mid).round() + k as f32) * 0.5;
            let off = at - mid;
            if off.abs() >= R {
                continue;
            }
            let half = (R * R - off * off).sqrt();
            let (p, q) = if along_x {
                (Vec3::new(m.x - half, 0.0, at), Vec3::new(m.x + half, 0.0, at))
            } else {
                (Vec3::new(at, 0.0, m.z - half), Vec3::new(at, 0.0, m.z + half))
            };
            c.line(lens.see(p), lens.see(q), 1.0, grey);
        }
    }
}

fn block(c: &mut Canvas, lens: &Lens, b: &Block) {
    let corner = |i: usize| {
        let s = |k: usize| if i >> k & 1 == 1 { 1.0 } else { -1.0 };
        lens.see(b.at + b.turned * (b.half * Vec3::new(s(0), s(1), s(2))))
    };
    for i in 0..8 {
        for k in 0..3 {
            if i >> k & 1 == 0 {
                c.line(corner(i), corner(i | 1 << k), 2.0, [120, 140, 150]);
            }
        }
    }
}

fn figure(c: &mut Canvas, lens: &Lens, s: &Stick, ink: Ink, width: f32) {
    let chain = |c: &mut Canvas, p: &[Vec3], col: Color| {
        for w in p.windows(2) {
            c.line(lens.see(w[0]), lens.see(w[1]), width, col);
        }
    };
    let side = |c: &mut Canvas, k: usize| {
        // (The left side is dark, the right side light.)
        let col = ink[1 - k];
        chain(c, &s.legs[k], col);
        let neck = s.back[3];
        chain(c, &[neck, s.arms[k][0], s.arms[k][1], s.arms[k][2]], col);
        if s.planted[k] {
            c.disc(lens.see(s.legs[k][3]), 0.95 * width, col);
        }
    };
    // The side away from the viewer first.
    let depth = |k: usize| (s.legs[k][0] + s.arms[k][0]).dot(lens.back);
    let far = if (depth(0) - depth(1)).abs() < 0.05 || depth(0) > depth(1) { 1 } else { 0 };
    side(c, far);
    chain(c, &[s.legs[0][0], s.back[0], s.legs[1][0]], ink[2]);
    chain(c, &s.back, ink[2]);
    let (neck, head) = (s.back[3], s.back[4]);
    let up = (head - neck).normalize_or(Vec3::Y);
    let middle = head + 0.10 * up;
    c.ring(lens.see(middle), 0.11 * lens.scale, width, ink[2]);
    if let Some(face) = s.face {
        // A short line where the nose points.
        chain(c, &[middle + 0.11 * face, middle + 0.19 * face], ink[2]);
    }
    side(c, 1 - far);
}

/// 2026-12-24 as "Dec 24".
fn short_date(date: &str) -> String {
    const MONTHS: [&str; 12] =
        ["Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"];
    let mut parts = date.split('-').skip(1).filter_map(|p| p.parse::<usize>().ok());
    match (parts.next(), parts.next()) {
        (Some(m @ 1..=12), Some(d)) => format!("{} {d}", MONTHS[m - 1]),
        _ => String::new(),
    }
}

/// Everything the pictures of one scene need.
pub struct Material<'a> {
    pub scene: &'a Scenario,
    pub req: &'a Requirement,
    pub now: &'a Track,
    pub base: Option<&'a Baseline>,
    pub outcome: &'a Outcome,
    pub recorded: Option<&'a Cycle>,
    /// A real person doing the scene's trick.
    pub person: Option<&'a Take>,
    pub blocks: Vec<Block>,
    /// Raw pictures of the current and the approved character in the game.
    pub film: [Option<PathBuf>; 2],
}

struct Film {
    data: Vec<u8>,
}

impl Film {
    fn open(p: &Option<PathBuf>) -> Option<Self> {
        std::fs::read(p.as_ref()?).ok().filter(|d| !d.is_empty()).map(|data| Self { data })
    }

    fn at(&self, t: f32) -> &[u8] {
        let size = 3 * game::W * game::H;
        let last = self.data.len() / size - 1;
        let i = ((t * game::FPS).round().max(0.0) as usize).min(last);
        &self.data[i * size..(i + 1) * size]
    }
}

pub fn film_poses(track: &Track) -> Vec<BonePose> {
    let n = (track.seconds() * game::FPS) as usize + 1;
    (0..n).map(|i| track.pose(i as f32 / game::FPS)).collect()
}

pub fn film_eyes(track: &Track) -> Vec<Eye> {
    let n = (track.seconds() * game::FPS) as usize + 1;
    (0..n).filter_map(|i| track.eye(i as f32 / game::FPS)).collect()
}

/// Direction from the character to the camera for each picture. The game's picture looks down a
/// little more.
pub fn toward(view: View, track: &Track) -> Vec<Vec3> {
    let e = (view.down + 5.0).to_radians();
    let n = (track.seconds() * game::FPS) as usize + 1;
    let around = |i: usize| view.at(i as f32 / game::FPS).around.to_radians();
    (0..n).map(|i| Quat::from_rotation_y(around(i)) * Vec3::new(0.0, e.sin(), e.cos())).collect()
}

/// One picture of stick figures.
struct Panel {
    name: String,
    /// The time it shows (s).
    t: f32,
    color: Color,
    center: Vec3,
    eyes: Vec<(Eye, Ink)>,
    figures: Vec<(Stick, Ink, f32)>,
}

struct Scene<'a> {
    m: &'a Material<'a>,
    align: Align,
    start: f32,
    end: f32,
    leg: f32,
    /// The person, the game's own flight, and how far to turn the person to face the same way.
    person: Option<(&'a Take, Flight, Quat)>,
}

impl<'a> Scene<'a> {
    fn new(m: &'a Material<'a>) -> Self {
        let align = match m.base {
            Some(b) => Align::new(m.scene, m.now, &b.track),
            None => Align::new(m.scene, m.now, m.now),
        };
        // Steady runs start at a landing of the left foot, so that both start alike.
        let (mut start, end) = align.range(m.now);
        if let Some(l) = m.now.landings().iter().find(|l| l.1 == 0 && l.0 >= start && end > l.0 + 1.0) {
            if start > 0.0 {
                start = l.0;
            }
        }
        let j = m.now.frames[0].pose.joints();
        let leg = (j[HIP[0]] - j[KNEE[0]]).length() + (j[KNEE[0]] - j[ANKLE[0]]).length();
        let person = m.person.and_then(|p| {
            let f = person::flight(m.now)?;
            Some((p, f, person::facing(m.now, f, &p.track, p.flight)))
        });
        Self { m, align, start, end, leg, person }
    }

    /// The approved version's own time when the current one is at `t`.
    fn then(&self, t: f32) -> f32 {
        self.align.map(self.start) + (t - self.start)
    }

    fn stick(track: &Track, t: f32) -> Stick {
        Stick::of(&track.pose(t), track.frame(t).planted)
    }

    fn center(track: &Track, t: f32) -> Vec3 {
        track.pose(t).pelvis
    }

    /// The recorded runner at the time `t` of the scene, at their own pace.
    fn recorded(&self, c: &Cycle, t: f32) -> (Stick, Vec3) {
        let phase = (t - self.start) / c.cycle_time;
        let ahead = Vec3::NEG_Z * (c.speed * (self.leg / c.leg) * (t - self.start));
        let mut s = Stick::recorded(c, phase, self.leg);
        for p in s.back.iter_mut().chain(s.arms.iter_mut().flatten()).chain(s.legs.iter_mut().flatten()) {
            *p += ahead;
        }
        (s, ahead)
    }

    fn panel(&self, c: &mut Canvas, a: Area, p: &Panel) {
        c.clip = a;
        let Panel { center, eyes, figures, .. } = p;
        let (view, center) = (self.m.scene.view.at(p.t), *center);
        let turns_over = matches!(self.m.scene.kind, Kind::Camera { turns_over: true, .. });
        let lens = match &eyes[..] {
            // (With both versions in one panel, the current one's camera.)
            [.., (eye, _)] if turns_over => Lens::through(*eye, view, center, a),
            [] => Lens::new(view, center, a),
            // Room all round for the camera, which comes from every side.
            _ => Lens { at: [0.5 * (a.x0 + a.x1), 0.5 * (a.y0 + a.y1)], ..Lens::new(view, center, a) },
        };
        floor(c, &lens, view.down < 0.5 && !turns_over, a);
        for (eye, ink) in eyes.iter().filter(|_| !turns_over) {
            // The camera from above, and how wide it sees.
            let side = eye.turned * Vec3::X;
            for s in [-1.0, 1.0] {
                let edge = eye.at + 1.3 * (eye.ahead() + 0.6 * s * side);
                c.line(lens.see(eye.at), lens.see(edge), 3.0, ink[1]);
            }
            c.disc(lens.see(eye.at), 7.0, ink[1]);
        }
        for b in &self.m.blocks {
            block(c, &lens, b);
        }
        for (s, ink, width) in figures {
            figure(c, &lens, s, *ink, *width);
        }
        c.clip = c.whole();
    }

    /// The panels of the scene at time `t`.
    fn panels(&self, t: f32, thin: f32) -> Vec<Panel> {
        let mut out = Vec::new();
        if let Some(r) = self.m.recorded {
            let (s, at) = self.recorded(r, t);
            let name = format!("Real person, {:.1} m/s", r.speed);
            out.push(Panel { name, t, color: RECORDED[1], center: at, eyes: vec![], figures: vec![(s, RECORDED, thin)] });
        }
        if let Some((take, flight, turn)) = self.person {
            let (pose, planted) = person::beside(take, flight, turn, t, Self::center(self.m.now, t));
            let figures = vec![(Stick::of(&pose, planted), RECORDED, thin)];
            let name = if take.joined { "Real people, two recordings" } else { "Real person" };
            out.push(Panel { name: name.into(), t, color: RECORDED[1], center: pose.pelvis, eyes: vec![], figures });
        }
        let now = Self::stick(self.m.now, t);
        let here = Self::center(self.m.now, t);
        let eye = self.m.now.eye(t).map(|e| (e, NOW));
        let now = Panel {
            name: "Now".into(),
            t,
            color: NOW[1],
            center: here,
            eyes: eye.into_iter().collect(),
            figures: vec![(now, NOW, thin)],
        };
        if let Some(b) = self.m.base {
            let own = self.then(t);
            let name = match (b.approved, b.stand_in) {
                (true, _) => format!("Approved {}", short_date(&b.date)),
                (_, true) => "Before the edits".into(),
                _ => format!("Before, {}", short_date(&b.date)),
            };
            let s = Self::stick(&b.track, own);
            let eyes = b.track.eye(own).map(|e| (e, APPROVED)).into_iter().collect();
            let center = Self::center(&b.track, own);
            out.push(Panel { name, t: own, color: APPROVED[1], center, eyes, figures: vec![(s, APPROVED, thin)] });
            out.push(now);
            // Over each other, with the hips above the same spot.
            let same = self.align.map(t);
            let mut other = b.track.pose(same);
            let shift = here - other.pelvis;
            other.pelvis += Vec3::new(shift.x, 0.0, shift.z);
            let theirs = b.track.eye(same).map(|e| (Eye { at: e.at + Vec3::new(shift.x, 0.0, shift.z), ..e }, APPROVED));
            let other = Stick::of(&other, b.track.frame(same).planted);
            let both = vec![(other, APPROVED, 0.85 * thin), (Self::stick(self.m.now, t), NOW, 0.55 * thin)];
            let eyes = theirs.into_iter().chain(eye).collect();
            out.push(Panel { name: "Both".into(), t, color: INK, center: here, eyes, figures: both });
        } else {
            out.push(now);
            if let Some((take, flight, turn)) = self.person {
                let (pose, planted) = person::beside(take, flight, turn, t, here);
                let person = (Stick::of(&pose, planted), RECORDED, 0.85 * thin);
                let figures = vec![person, (Self::stick(self.m.now, t), NOW, 0.55 * thin)];
                out.push(Panel { name: "Both".into(), t, color: INK, center: here, eyes: vec![], figures });
            }
        }
        out
    }

    fn frame(&self, t: f32, slow: bool, films: &[Option<Film>; 2]) -> Canvas {
        let filmed = films.iter().any(Option::is_some);
        let h = HEAD + STICKS + if filmed { game::H } else { 0 } + NUMBERS;
        let mut c = Canvas::new(W, h, PAPER);
        let o = self.m.outcome;
        let badge = o.verdict.word();
        let wide = text_width(badge, 22.0, true) + 28.0;
        let color = verdict_color(o.verdict);
        c.fill(Area { x0: W as f32 - wide - 20.0, y0: 14.0, x1: W as f32 - 20.0, y1: 48.0 }, color);
        c.text(W as f32 - wide - 6.0, 39.0, badge, 22.0, true, [255; 3]);
        c.text(22.0, 38.0, &fit(&self.m.req.title, 26.0, true, W as f32 - wide - 60.0), 26.0, true, INK);
        let speed = if slow { "Slowed 4x" } else { "Normal speed" };
        let x = c.text(22.0, 70.0, speed, 18.0, true, if slow { [170, 60, 40] } else { SOFT });
        let x = c.text(x + 14.0, 70.0, &format!("{t:.2} s"), 18.0, false, SOFT);
        let why = match (o.verdict, o.reasons.first()) {
            (Verdict::Same, _) | (_, None) => self.m.req.wanted.clone(),
            (_, Some(r)) => r.clone(),
        };
        c.text(x + 22.0, 70.0, &fit(&why, 17.0, false, W as f32 - x - 44.0), 17.0, false, INK);

        let panels = self.panels(t, 7.0);
        let wide = W as f32 / panels.len() as f32;
        for (i, p) in panels.iter().enumerate() {
            let x0 = i as f32 * wide;
            let a = Area { x0, y0: HEAD as f32 + 4.0, x1: x0 + wide, y1: (HEAD + STICKS) as f32 };
            self.panel(&mut c, a, p);
            let label = if p.name == "Both" {
                match self.align.lined_up() {
                    true if wide > 400.0 => "Both, lined up at every landing",
                    true => "Both, lined up by step",
                    false if self.m.base.is_none() => "Both, lined up at take-off",
                    false => "Both, at the same moment",
                }
            } else {
                &p.name
            };
            c.text(x0 + 18.0, HEAD as f32 + 24.0, &fit(label, 18.0, true, wide - 30.0), 18.0, true, p.color);
            if i > 0 {
                c.line([x0, HEAD as f32 + 8.0], [x0, (HEAD + STICKS) as f32 - 8.0], 1.5, FAINT);
            }
        }
        let mut y = HEAD + STICKS;
        if filmed {
            let approved = self.m.base.is_none_or(|b| b.approved);
            let names = [if approved { "Approved, in the game" } else { "Before, in the game" }, "Now, in the game"];
            match films {
                // (The same motion was filmed only once.)
                [Some(now), None] => {
                    c.picture(W / 4, y, now.at(t), game::W, 1);
                    c.text(W as f32 * 0.25 + 18.0, y as f32 + 26.0, names[1], 17.0, true, [255; 3]);
                }
                _ => {
                    for (i, (film, when)) in [(&films[1], self.then(t)), (&films[0], t)].into_iter().enumerate() {
                        let Some(f) = film else { continue };
                        c.picture(i * W / 2, y, f.at(when), game::W, 1);
                        c.text((i * W / 2) as f32 + 18.0, y as f32 + 26.0, names[i], 17.0, true, [255; 3]);
                    }
                }
            }
            y += game::H;
        }
        self.numbers(&mut c, y as f32);
        c
    }

    fn numbers(&self, c: &mut Canvas, y0: f32) {
        // What broke or changed first, then what has a limit, then the rest.
        let mut rows: Vec<&Row> = self.m.outcome.rows.iter().collect();
        rows.sort_by_key(|r| (!r.breaks, !r.changed, r.limit.is_none()));
        let wide = (W as f32 - 32.0) / 4.0;
        let cell = |i: usize| (22.0 + (i % 4) as f32 * wide, y0 + 22.0 + (i / 4) as f32 * 50.0);
        // Where it isn't like a real person, then the guard's own numbers.
        let mut people: Vec<&Likeness> = self.m.outcome.people.iter().filter(|l| l.unlike()).collect();
        people.sort_by_key(|l| !l.worse());
        people.truncate(6);
        for (i, l) in people.iter().enumerate() {
            let (x, y) = cell(i);
            c.text(x, y, &fit(person::find(l.key).map_or(l.key, |t| t.name), 14.0, false, wide - 16.0), 14.0, false, SOFT);
            let col = if l.worse() { RED } else { verdict_color(Verdict::KnownFault) };
            let x = c.text(x, y + 21.0, &l.words(l.now), 18.0, true, col);
            let who = if l.key.starts_with("pose_") { format!("at most {}", l.words(l.margin)) } else { format!("person {}", l.range()) };
            c.text(x + 10.0, y + 20.0, &format!("({who})"), 13.0, false, RECORDED[1]);
        }
        for (i, r) in rows.iter().take(8 - people.len()).enumerate().map(|(i, r)| (i + people.len(), r)) {
            let x = 22.0 + (i % 4) as f32 * wide;
            let y = y0 + 22.0 + (i / 4) as f32 * 50.0;
            let name = measure::number(r.key).map_or(r.key, |n| n.name);
            c.text(x, y, &fit(name, 14.0, false, wide - 16.0), 14.0, false, SOFT);
            let col = if r.breaks { RED } else if r.changed { [170, 95, 0] } else { INK };
            let x = match r.approved {
                Some(v) if r.changed => {
                    let x = c.text(x, y + 21.0, &words(r.key, v), 18.0, false, APPROVED[1]);
                    c.text(x + 7.0, y + 21.0, "→", 18.0, false, SOFT) + 7.0
                }
                _ => x,
            };
            let x = c.text(x, y + 21.0, &words(r.key, r.now), 18.0, true, col);
            if let Some(l) = &r.limit {
                c.text(x + 10.0, y + 20.0, &format!("({})", limit_words(r.key, l)), 13.0, false, if r.breaks { RED } else { SOFT });
            }
        }
    }
}

/// Whether the program that packs the videos is there.
pub fn ffmpeg_starts() -> Result<(), String> {
    let quiet = Command::new("ffmpeg").arg("-version").stdout(Stdio::null()).stderr(Stdio::null()).status();
    match quiet {
        Ok(s) if s.success() => Ok(()),
        _ => Err("ffmpeg, which makes them, isn't installed or doesn't start".into()),
    }
}

/// Writes the scene's video.
pub fn video(m: &Material, path: &Path) -> Result<(), String> {
    let s = Scene::new(m);
    let films = [Film::open(&m.film[0]), Film::open(&m.film[1])];
    let mut times: Vec<(f32, bool)> = Vec::new();
    let normal = ((s.end - s.start) * VIDEO_FPS) as usize;
    times.extend((0..=normal).map(|i| (s.start + i as f32 / VIDEO_FPS, false)));
    let (a, b) = (s.start + m.scene.focus.0, (s.start + m.scene.focus.1).min(s.end));
    let slow = ((b - a) * SLOW * VIDEO_FPS) as usize;
    times.extend((0..=slow).map(|i| (a + i as f32 / VIDEO_FPS / SLOW, true)));

    let first = s.frame(times[0].0, false, &films);
    let size = format!("{}x{}", first.w, first.h);
    let mut encoder = Command::new("ffmpeg")
        .args(["-v", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", &size, "-r", "60", "-i", "-"])
        .args(["-c:v", "libx264", "-preset", "veryfast", "-crf", "23", "-pix_fmt", "yuv420p"])
        .args(["-threads", "2", "-movflags", "+faststart"])
        .arg(path)
        .stdin(Stdio::piped())
        .spawn()
        .map_err(|e| format!("can't start ffmpeg, which makes the videos ({e}); is it installed?"))?;
    let mut pipe = encoder.stdin.take().expect("a pipe to ffmpeg");
    for &(t, slow) in &times {
        pipe.write_all(&s.frame(t, slow, &films).rgb).map_err(|e| format!("ffmpeg stopped: {e}"))?;
    }
    drop(pipe);
    let status = encoder.wait().map_err(|e| e.to_string())?;
    if status.success() { Ok(()) } else { Err(format!("ffmpeg failed on {}", path.display())) }
}

/// Moments on a contact sheet.
const MOMENTS: usize = 8;

/// One picture with the scene's key moments from left to right, for whoever can't play a video.
pub fn sheet(m: &Material, path: &Path) -> Result<(), String> {
    const CELL: usize = 208;
    const LEFT: usize = 104;
    let s = Scene::new(m);
    let films = [Film::open(&m.film[0]), Film::open(&m.film[1])];
    let (a, b) = (s.start + m.scene.focus.0, (s.start + m.scene.focus.1).min(s.end));
    let rows = s.panels(a, 4.0).len();
    let shots: Vec<(&Film, &str, bool)> = [
        films[1].as_ref().map(|f| (f, if m.base.is_some_and(|b| b.approved) { "In the game, approved" } else { "In the game, before" }, true)),
        films[0].as_ref().map(|f| (f, "In the game, now", false)),
    ]
    .into_iter()
    .flatten()
    .collect();
    let picture = 180;
    let h = 74 + rows * CELL + shots.len() * (picture + 4);
    let mut c = Canvas::new(LEFT + MOMENTS * CELL, h, PAPER);
    let o = m.outcome;
    let x = c.text(16.0, 32.0, &format!("{}: {}", m.req.id, m.req.title), 22.0, true, INK);
    c.text(x + 18.0, 32.0, o.verdict.word(), 22.0, true, verdict_color(o.verdict));
    for k in 0..MOMENTS {
        let t = a + (b - a) * k as f32 / (MOMENTS - 1) as f32;
        let x0 = (LEFT + k * CELL) as f32;
        c.text(x0 + 8.0, 62.0, &format!("{t:.2} s"), 15.0, true, SOFT);
        for (r, p) in s.panels(t, 4.0).iter().enumerate() {
            let y0 = (74 + r * CELL) as f32;
            let a = Area { x0, y0, x1: x0 + CELL as f32, y1: y0 + CELL as f32 };
            s.panel(&mut c, a, p);
            if k == 0 {
                label(&mut c, y0 + 0.5 * CELL as f32, &p.name, p.color);
            }
        }
        for (r, (film, name, before)) in shots.iter().enumerate() {
            let y0 = 74 + rows * CELL + r * (picture + 4);
            let whole = film.at(if *before { s.then(t) } else { t });
            // The middle of the picture, where the character is.
            let (w, x) = (2 * CELL - 8, (game::W - (2 * CELL - 8)) / 2);
            let cut: Vec<u8> =
                (0..game::H).flat_map(|y| &whole[3 * (y * game::W + x)..3 * (y * game::W + x + w)]).copied().collect();
            c.picture(LEFT + k * CELL + 2, y0, &cut, w, 2);
            if k == 0 {
                label(&mut c, (y0 + picture / 2) as f32, name, if *before { APPROVED[1] } else { NOW[1] });
            }
        }
    }
    c.save_png(path)
}

/// A row's name in the left margin, one word group per line.
fn label(c: &mut Canvas, y: f32, name: &str, col: Color) {
    let mut lines: Vec<String> = Vec::new();
    for word in name.split(' ') {
        match lines.last_mut() {
            Some(l) if text_width(&format!("{l} {word}"), 14.0, true) < 90.0 => *l = format!("{l} {word}"),
            _ => lines.push(word.into()),
        }
    }
    for (i, l) in lines.iter().enumerate() {
        c.text(10.0, y + i as f32 * 18.0, l, 14.0, true, col);
    }
}
