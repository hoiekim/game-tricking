//! What a run leaves behind: `index.html` for people, `report.md` and `report.json` for agents
//! and for CI.

use std::fmt::Write as _;
use std::path::Path;

use super::compare::{limit_words, words, Baseline, Outcome, Verdict};
use super::list::Requirement;
use super::measure;
use super::starts::Share;
use super::video::verdict_color;

/// One scene's result.
pub struct Entry {
    pub req: Requirement,
    pub base: Option<Baseline>,
    pub outcome: Outcome,
    pub video: bool,
    pub sheet: bool,
}

const ORDER: [Verdict; 5] =
    [Verdict::Broken, Verdict::Changed, Verdict::New, Verdict::KnownFault, Verdict::Same];

fn meaning(v: Verdict) -> &'static str {
    match v {
        Verdict::Broken => "breaks a limit that the approved version keeps",
        Verdict::Changed => "moves differently from the approved version, within the limits",
        Verdict::New => "has nothing to compare with yet",
        Verdict::KnownFault => "breaks a limit, as it did when it was recorded",
        Verdict::Same => "moves as before",
    }
}

pub fn summary(entries: &[Entry]) -> String {
    let count = |v: Verdict| entries.iter().filter(|e| e.outcome.verdict == v).count();
    let parts: Vec<String> = ORDER
        .iter()
        .filter(|&&v| count(v) > 0)
        .map(|&v| format!("{} {}", count(v), v.word().to_lowercase()))
        .collect();
    parts.join(", ")
}

fn esc(s: &str) -> String {
    s.replace('&', "&amp;").replace('<', "&lt;").replace('>', "&gt;").replace('"', "&quot;")
}

fn approval(b: &Option<Baseline>) -> String {
    match b {
        None => "Nothing recorded to compare with yet.".into(),
        Some(b) if b.stand_in => "No version is kept yet, so this compares with the same game before the edits.".into(),
        Some(b) => {
            let who = if b.approved { format!("Approved by {}", b.by) } else { "Recorded as it was, not approved".into() };
            let note = if b.note.is_empty() { String::new() } else { format!(" {}", b.note) };
            format!("{who}, {} ({}).{note}", b.date, b.commit)
        }
    }
}

pub fn markdown(entries: &[Entry], commit: &str) -> String {
    let mut s = format!("# Motion guard: {}\n\nVersion {commit}. ", summary(entries));
    s += "How to read and judge this: `docs/MOTION_GUARD.md`.\n\n";
    s += "| Scene | Result | Why |\n|---|---|---|\n";
    for v in ORDER {
        for e in entries.iter().filter(|e| e.outcome.verdict == v) {
            let why = e.outcome.reasons.first().map_or("", String::as_str);
            let _ = writeln!(s, "| {}: {} | {} | {} |", e.req.id, e.req.title, v.word(), why.replace('|', "/"));
        }
    }
    for e in entries.iter().filter(|e| e.outcome.verdict != Verdict::Same) {
        let _ = write!(s, "\n## {}: {}\n\n{} ({}).\n\n", e.req.id, e.req.title, e.outcome.verdict.word(), meaning(e.outcome.verdict));
        let _ = writeln!(s, "- Wanted: {}\n- Look for: {}\n- {}", e.req.wanted, e.req.look_for, approval(&e.base));
        for r in &e.outcome.reasons {
            let _ = writeln!(s, "- {r}");
        }
        if e.sheet {
            let _ = writeln!(s, "- Pictures: `sheets/{0}.png`, video: `videos/{0}.mp4`", e.req.id);
        }
    }
    s
}

pub fn json(entries: &[Entry], commit: &str) -> String {
    let q = |s: &str| format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\"").replace('\n', " "));
    let num = |v: f32| if v.is_finite() { format!("{v:.4}") } else { "null".into() };
    let scenes: Vec<String> = entries
        .iter()
        .map(|e| {
            let numbers: Vec<String> = e
                .outcome
                .rows
                .iter()
                .map(|r| {
                    format!(
                        "{{\"key\":{},\"name\":{},\"unit\":{},\"approved\":{},\"now\":{},\"limit\":{},\"changed\":{},\"breaks_limit\":{},\"starts\":{}}}",
                        q(r.key),
                        q(measure::number(r.key).map_or("", |n| n.name)),
                        q(measure::number(r.key).map_or("", |n| n.unit)),
                        r.approved.map_or("null".into(), num),
                        num(r.now),
                        r.limit.as_ref().map_or("null".into(), |l| q(l)),
                        r.changed,
                        r.breaks,
                        r.starts.map_or("null".into(), |(now, then)| {
                            let share = |s: Share| format!("{{\"n\":{},\"of\":{}}}", s.n, s.of);
                            format!("{{\"now\":{},\"approved\":{}}}", share(now), then.map_or("null".into(), share))
                        })
                    )
                })
                .collect();
            let reasons: Vec<String> = e.outcome.reasons.iter().map(|r| q(r)).collect();
            let apart = e.outcome.distance.as_ref().map_or("null".into(), |d| {
                let (worst, at) = d.worst();
                format!("{{\"mean\":{},\"worst\":{},\"worst_at_s\":{},\"path\":{}}}", num(100.0 * d.mean()), num(100.0 * worst), num(at), num(100.0 * d.path))
            });
            format!(
                "{{\"id\":{},\"title\":{},\"group\":{},\"result\":{},\"approved\":{},\"kept\":{},\"compared_with\":{},\"wanted\":{},\"look_for\":{},\"reasons\":[{}],\"joints_apart_cm\":{apart},\"sheet\":{},\"video\":{},\"numbers\":[\n    {}\n  ]}}",
                q(&e.req.id),
                q(&e.req.title),
                q(&e.req.group),
                q(e.outcome.verdict.word()),
                e.base.as_ref().is_some_and(|b| b.approved),
                e.base.as_ref().is_some_and(|b| !b.stand_in),
                q(&approval(&e.base)),
                q(&e.req.wanted),
                q(&e.req.look_for),
                reasons.join(","),
                if e.sheet { q(&format!("sheets/{}.png", e.req.id)) } else { "null".into() },
                if e.video { q(&format!("videos/{}.mp4", e.req.id)) } else { "null".into() },
                numbers.join(",\n    ")
            )
        })
        .collect();
    format!("{{\"version\":{},\"scenes\":[\n  {}\n]}}\n", q(commit), scenes.join(",\n  "))
}

pub fn html(entries: &[Entry], commit: &str) -> String {
    let color = |v: Verdict| {
        let [r, g, b] = verdict_color(v);
        format!("rgb({r},{g},{b})")
    };
    let mut s = String::from(include_str!("page_head.html"));
    let _ = write!(s, "<h1>Motion guard</h1><p class=lead>{}. Version {}.</p>", esc(&summary(entries)), esc(commit));
    s += "<div class=keys><button data-v=all aria-pressed=true>All</button>";
    for v in ORDER.into_iter().filter(|&v| entries.iter().any(|e| e.outcome.verdict == v)) {
        let n = entries.iter().filter(|e| e.outcome.verdict == v).count();
        let _ = write!(
            s,
            "<button data-v=\"{0}\" aria-pressed=false><b style=\"background:{1}\">{0}</b> {n}, {2}</button>",
            v.word(), color(v), meaning(v)
        );
    }
    s += "</div>";
    s += "<p class=hint>In every video: blue is the approved character, orange the current one, green a real person's recorded motion. The left side of the body is dark, the right side light, and a dot is a planted foot. Each scene plays at normal speed and then slowed 4x. The recorded jog is from <a href=\"https://www.ianxmason.com/100style/\">The 100STYLE Dataset by Ian Mason</a> (<a href=\"https://creativecommons.org/licenses/by/4.0/\">CC BY 4.0</a>), fitted to this skeleton.</p>";
    let mut group = "";
    for e in entries {
        if e.req.group != group {
            group = &e.req.group;
            let _ = write!(s, "<h2>{}</h2>", esc(group));
        }
        let v = e.outcome.verdict;
        let _ = write!(
            s,
            "<article id=\"{0}\" data-v=\"{1}\"><header><h3>{2}</h3><b style=\"background:{3}\">{1}</b></header>",
            esc(&e.req.id), v.word(), esc(&e.req.title), color(v)
        );
        if e.video {
            let _ = write!(
                s,
                "<video controls loop muted playsinline preload=none poster=\"sheets/{0}.png\" src=\"videos/{0}.mp4\"></video>",
                esc(&e.req.id)
            );
        }
        if !e.outcome.reasons.is_empty() {
            s += "<ul class=why>";
            for r in &e.outcome.reasons {
                let _ = write!(s, "<li>{}</li>", esc(r));
            }
            s += "</ul>";
        }
        let _ = write!(
            s,
            "<p><b>Wanted:</b> {}</p><p><b>Look for:</b> {}</p><p class=small>{} Asked: {}</p>",
            esc(&e.req.wanted), esc(&e.req.look_for), esc(&approval(&e.base)), esc(&e.req.asked)
        );
        s += "<details><summary>All numbers";
        if e.sheet {
            let _ = write!(s, "</summary><p><a href=\"sheets/{0}.png\">Contact sheet</a> &middot; <code>{0}</code></p>", esc(&e.req.id));
        } else {
            s += "</summary>";
        }
        let varies = e.outcome.rows.iter().any(|r| r.starts.is_some());
        let often = if varies { "<th>Starts that break it, or fall" } else { "" };
        let _ = write!(s, "<table><tr><th>Number<th>Approved<th>Now<th>Limit{often}</tr>");
        for r in &e.outcome.rows {
            let class = if r.breaks { "breaks" } else if r.changed { "changed" } else { "" };
            let _ = write!(
                s,
                "<tr class=\"{class}\"><td>{}<td>{}<td>{}<td>{}{}</tr>",
                esc(measure::number(r.key).map_or(r.key, |n| n.name)),
                r.approved.map_or("".into(), |a| words(r.key, a)),
                words(r.key, r.now),
                esc(&r.limit.as_deref().map_or(String::new(), |l| limit_words(r.key, l))),
                match r.starts {
                    Some((n, Some(t))) => format!("<td>{n}, {t} before"),
                    Some((n, None)) => format!("<td>{n}"),
                    None => String::new(),
                }
            );
        }
        s += "</table></details></article>";
    }
    s += include_str!("page_foot.html");
    s
}

pub fn write(dir: &Path, entries: &[Entry], commit: &str) -> std::io::Result<()> {
    std::fs::write(dir.join("report.md"), markdown(entries, commit))?;
    std::fs::write(dir.join("report.json"), json(entries, commit))?;
    std::fs::write(dir.join("index.html"), html(entries, commit))
}
