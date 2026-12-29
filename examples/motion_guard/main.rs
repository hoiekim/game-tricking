//! Motion guard: plays every movement requirement of `motion_guard/requirements.md` as a fixed
//! scene, compares it with the approved version, and makes a video, a contact sheet and a page
//! that show the difference. See `docs/MOTION_GUARD.md`.
//!
//! ```text
//! cargo motion-guard                         everything, into target/motion-guard/index.html
//! cargo motion-guard jog cart-full           only these scenes
//! cargo motion-guard check                   only the numbers, in seconds
//! cargo motion-guard approve jog --by NAME [--note TEXT]
//! cargo motion-guard record fall-trip        keep the motion to compare with, without approval
//! cargo motion-guard note-gaps               note how far each scene is from real people
//! cargo motion-guard list
//! ```
//!
//! Options: `--no-game` leaves out the pictures in the game's graphics, `--changed` makes videos
//! only of scenes that changed or broke, `--baseline DIR` compares with another folder, `--people
//! DIR` with other people than those in `motion_guard/person/`, `--out DIR` writes elsewhere, `--edits FILE` plays with the running edits in FILE instead of the saved
//! ones, and `--before FILE` compares scenes that have no kept version with the same game under the
//! edits in FILE. Exits with 1 when a scene changed or broke.
//!
//! The motion editor holds this whole file as a module, for its "Check for regressions" button.

use std::path::{Path, PathBuf};
use std::process::ExitCode;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Mutex;

mod compare;
#[allow(dead_code)]
#[path = "../motion_editor/cycle.rs"]
mod cycle;
mod draw;
pub mod game;
pub mod list;
pub mod measure;
mod on_hands;
mod page;
pub mod person;
mod player_view;
#[allow(dead_code)]
#[path = "../motion_editor/recording.rs"]
mod recording;
pub mod scenario;
mod starts;
pub mod track;
mod video;

use compare::Baseline;
use game_tricking::motion_edits::{Gait, RunEdits};
use list::Requirement;
use page::Entry;
use scenario::{Played, Scenario};

const REPO: &str = env!("CARGO_MANIFEST_DIR");

struct Options {
    command: String,
    ids: Vec<String>,
    out: PathBuf,
    baseline: PathBuf,
    people: PathBuf,
    game: bool,
    only_changed: bool,
    by: String,
    note: String,
    edits: RunEdits,
    before: Option<RunEdits>,
}

fn read_edits(file: &str) -> Result<RunEdits, String> {
    let text = std::fs::read_to_string(file).map_err(|e| format!("{file}: {e}"))?;
    RunEdits::parse(&text).map_err(|e| format!("{file}: {e}"))
}

fn options(args: Vec<String>) -> Result<Options, String> {
    let repo = Path::new(REPO);
    let mut o = Options {
        command: "run".into(),
        ids: Vec::new(),
        out: repo.join("target/motion-guard"),
        baseline: compare::folder(repo),
        people: person::folder(repo),
        game: true,
        only_changed: false,
        by: String::new(),
        note: String::new(),
        edits: RunEdits::shipped().clone(),
        before: None,
    };
    let mut args = args.into_iter().peekable();
    if let Some(first) = args.peek() {
        if ["run", "check", "approve", "record", "note-gaps", "list", "help"].contains(&first.as_str()) {
            o.command = args.next().unwrap();
        }
    }
    while let Some(a) = args.next() {
        let mut value = || args.next().ok_or(format!("{a} needs a value"));
        match a.as_str() {
            "--out" => o.out = value()?.into(),
            "--baseline" => o.baseline = value()?.into(),
            "--people" => o.people = value()?.into(),
            "--by" => o.by = value()?,
            "--note" => o.note = value()?,
            "--edits" => o.edits = read_edits(&value()?)?,
            "--before" => o.before = Some(read_edits(&value()?)?),
            "--no-game" => o.game = false,
            "--changed" => o.only_changed = true,
            "--help" | "-h" => o.command = "help".into(),
            _ if a.starts_with('-') => return Err(format!("unknown option {a}")),
            _ => o.ids.push(a),
        }
    }
    Ok(o)
}

/// Runs `work` on every item, on several threads, and keeps the order.
fn side_by_side<T: Sync, R: Send>(items: &[T], threads: usize, work: impl Fn(&T) -> R + Sync) -> Vec<R> {
    let next = AtomicUsize::new(0);
    let out: Mutex<Vec<Option<R>>> = Mutex::new(items.iter().map(|_| None).collect());
    std::thread::scope(|s| {
        for _ in 0..threads.clamp(1, items.len().max(1)) {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed);
                let Some(item) = items.get(i) else { break };
                let r = work(item);
                out.lock().unwrap()[i] = Some(r);
            });
        }
    });
    out.into_inner().unwrap().into_iter().map(|r| r.expect("every item was worked on")).collect()
}

fn cores() -> usize {
    std::thread::available_parallelism().map_or(2, |n| n.get())
}

/// The requirements in the order of the list, each with its scene.
pub fn scenes(ids: &[String]) -> Result<Vec<(Requirement, &'static Scenario)>, String> {
    let path = Path::new(REPO).join("motion_guard/requirements.md");
    let text = std::fs::read_to_string(&path).map_err(|e| format!("{}: {e}", path.display()))?;
    let all = list::parse(&text)?;
    let all_ids = ids.is_empty() || ids == ["all"];
    for id in ids.iter().filter(|_| !all_ids) {
        if !all.iter().any(|r| r.id == *id) {
            return Err(format!("no scene is called {id}; `cargo motion-guard list` shows them all"));
        }
    }
    all.into_iter()
        .filter(|r| all_ids || ids.contains(&r.id))
        .map(|r| {
            let s = scenario::find(&r.id).ok_or(format!("{} is in requirements.md but has no scene", r.id))?;
            Ok((r, s))
        })
        .collect()
}

fn git(args: &[&str]) -> String {
    let out = std::process::Command::new("git").arg("-C").arg(REPO).args(args).output();
    out.ok().filter(|o| o.status.success()).map_or(String::new(), |o| String::from_utf8_lossy(&o.stdout).trim().into())
}

/// The commit, with "+" when the code differs from it.
fn version() -> String {
    let commit = git(&["rev-parse", "--short=7", "HEAD"]);
    let changed = !git(&["status", "--porcelain", "--", "src", "assets", "Cargo.lock"]).is_empty();
    if commit.is_empty() { "unknown version".into() } else { format!("{commit}{}", if changed { "+" } else { "" }) }
}

/// Today as year-month-day (UTC).
fn today() -> String {
    let now = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map_or(0, |d| d.as_secs());
    // Days to a date, after Howard Hinnant's `civil_from_days`.
    let z = (now / 86_400) as i64 + 719_468;
    let era = z / 146_097;
    let doe = z - era * 146_097;
    let yoe = (doe - doe / 1460 + doe / 36_524 - doe / 146_096) / 365;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let day = doy - (153 * mp + 2) / 5 + 1;
    let month = if mp < 10 { mp + 3 } else { mp - 9 };
    let year = yoe + era * 400 + (month <= 2) as i64;
    format!("{year}-{month:02}-{day:02}")
}

fn store(o: &Options, approve: bool) -> Result<ExitCode, String> {
    if o.ids.is_empty() {
        return Err("name the scenes, or `all`".into());
    }
    if approve && o.by.trim().is_empty() {
        return Err("say who approves it: --by NAME (a person who watched the videos)".into());
    }
    let list = scenes(&o.ids)?;
    let (date, commit) = (today(), version());
    let stored = side_by_side(&list, cores(), |(r, s)| -> Result<String, String> {
        let played = s.play(0.0, &o.edits);
        let values = measure::measure(s, &played);
        let mut b = Baseline::of_now(s, &played, &values);
        b.starts = starts::Starts::play_to_keep(s, &o.edits);
        b.approved = approve;
        b.by = o.by.trim().into();
        b.date = date.clone();
        b.commit = commit.clone();
        b.note = o.note.clone();
        b.save(&o.baseline, &r.id).map_err(|e| format!("{}: {e}", r.id))?;
        let faults: Vec<String> = r
            .limits
            .iter()
            .filter(|l| l.broken_in(&values))
            .map(|l| measure::number(l.key).map_or(l.key, |n| n.name).to_lowercase())
            .collect();
        let faults = if faults.is_empty() { String::new() } else { format!("  (outside its limits: {})", faults.join(", ")) };
        Ok(format!("{} {}{faults}", if approve { "approved" } else { "recorded" }, r.id))
    });
    for line in stored {
        println!("{}", line?);
    }
    println!("\nThe files are in {}. Commit them with the change they belong to.", o.baseline.display());
    Ok(ExitCode::SUCCESS)
}

/// Keeps how far the scenes are from real people now, so that the guard can tell when it gets worse.
fn note_gaps(o: &Options) -> Result<ExitCode, String> {
    let mut gaps = person::Gaps::load(&o.people);
    for (r, s) in scenes(&o.ids)?.iter().filter(|(r, _)| !r.like.is_empty()) {
        let takes = person::load(&o.people, &r.id)?;
        let now = person::compare(r, &s.play(0.0, &o.edits).track, &takes, &gaps).map_err(|e| format!("{}: {e}", r.id))?;
        gaps.note(&r.id, &now);
        println!("{}: {} of {} numbers are unlike a real person", r.id, now.iter().filter(|l| l.unlike()).count(), now.len());
        for l in now.iter().filter(|l| l.unlike()) {
            println!("  {}", l.line());
        }
    }
    gaps.save(&o.people).map_err(|e| format!("{}: {e}", o.people.display()))?;
    println!("\nNoted in {}. This approves nothing.", o.people.join("gaps.csv").display());
    Ok(ExitCode::SUCCESS)
}

fn guard(o: &Options, pictures: bool) -> Result<ExitCode, String> {
    let list = scenes(&o.ids)?;
    let gaps = person::Gaps::load(&o.people);
    let played: Vec<(Played, Result<(Option<Baseline>, Vec<person::Take>, compare::Outcome), String>)> =
        side_by_side(&list, cores(), |(r, s)| {
            let p = s.play(0.0, &o.edits);
            let values = measure::measure(s, &p);
            let judged = Baseline::load(&o.baseline, &r.id).map(|b| {
                let b = b.or_else(|| o.before.as_ref().map(|edits| Baseline::stand_in(s, edits)));
                let starts = compare::starts(s, &p, b.as_ref());
                let mut outcome = compare::judge(s, r, &p, &values, starts.as_ref(), b.as_ref());
                let takes = person::load(&o.people, &r.id)?;
                let approved = b.as_ref().is_some_and(|b| b.approved);
                outcome.beside_people(person::compare(r, &p.track, &takes, &gaps), approved);
                Ok((b, takes, outcome))
            });
            let judged = judged.and_then(|j: Result<_, String>| j);
            (p, judged)
        });
    let mut entries = Vec::new();
    let mut tracks = Vec::new();
    let mut scenes = Vec::new();
    for ((req, scene), (p, judged)) in list.into_iter().zip(played) {
        let (base, takes, outcome) = judged?;
        println!("{:<12} {:<20} {}", outcome.verdict.word(), req.id, outcome.reasons.first().map_or("", String::as_str));
        let flight = if takes.is_empty() { None } else { person::flight(&p.track) };
        entries.push(Entry { req, base, takes, flight, outcome, video: false, sheet: false });
        tracks.push(p.track);
        scenes.push(scene);
    }
    std::fs::create_dir_all(&o.out).map_err(|e| format!("{}: {e}", o.out.display()))?;
    if pictures {
        draw(o, &mut entries, &tracks, &scenes)?;
    }
    page::write(&o.out, &entries, &version()).map_err(|e| format!("{}: {e}", o.out.display()))?;
    println!("\n{}.", page::summary(&entries));
    println!("{}", o.out.join(if pictures { "index.html" } else { "report.md" }).display());
    let look = entries.iter().any(|e| e.outcome.verdict.needs_a_look());
    Ok(if look { ExitCode::from(1) } else { ExitCode::SUCCESS })
}

fn draw(o: &Options, entries: &mut [Entry], tracks: &[track::Track], scenes: &[&Scenario]) -> Result<(), String> {
    for sub in ["videos", "sheets", "film"] {
        std::fs::create_dir_all(o.out.join(sub)).map_err(|e| format!("{}: {e}", o.out.display()))?;
    }
    let wanted: Vec<usize> =
        (0..entries.len()).filter(|&i| !o.only_changed || entries[i].outcome.verdict.needs_a_look()).collect();
    let film = |i: usize, now: bool| {
        o.out.join("film").join(format!("{}-{}.rgb", entries[i].req.id, if now { "now" } else { "approved" }))
    };
    let mut shots = Vec::new();
    for &i in wanted.iter().filter(|_| o.game) {
        let shot = |track: &track::Track, now: bool| game::Shot {
            file: film(i, now),
            poses: video::film_poses(track),
            eyes: video::film_eyes(track),
            toward: video::toward(scenes[i].view, track),
            tall: scenes[i].view.tall,
            blocks: scenes[i].blocks(track),
        };
        shots.push(shot(&tracks[i], true));
        // The same motion needs filming only once.
        if let (Some(b), true) = (&entries[i].base, entries[i].outcome.verdict.needs_a_look()) {
            shots.push(shot(&b.track, false));
        }
    }
    let mut filmed = false;
    if !shots.is_empty() {
        let n: usize = shots.iter().map(|s| s.poses.len()).sum();
        println!("\nFilming {n} pictures in the game's graphics ...");
        match game::film_all(shots, Path::new(REPO)) {
            Ok(()) => filmed = true,
            Err(e) => println!("The game's graphics are left out: {e}"),
        }
    }
    let videos = video::ffmpeg_starts();
    match &videos {
        Ok(()) => println!("Making {} videos ...", wanted.len()),
        Err(e) => println!("The videos are left out: {e}"),
    }
    let made = side_by_side(&wanted, (cores() / 2).max(1), |&i| -> Result<(), String> {
        let e = &entries[i];
        let recorded = match e.req.id.as_str() {
            "jog" => recording::Recording::of(Gait::Jog).load(Path::new(REPO)).unwrap_or(None),
            "sprint" => recording::Recording::of(Gait::Sprint).load(Path::new(REPO)).unwrap_or(None),
            _ => None,
        };
        let there = |now: bool| Some(film(i, now)).filter(|f| filmed && f.exists());
        let m = video::Material {
            scene: scenes[i],
            req: &e.req,
            now: &tracks[i],
            base: e.base.as_ref(),
            outcome: &e.outcome,
            recorded: recorded.as_ref(),
            person: e.takes.first(),
            blocks: scenes[i].blocks(&tracks[i]),
            film: [there(true), there(false).filter(|_| e.outcome.verdict.needs_a_look())],
        };
        video::sheet(&m, &o.out.join("sheets").join(format!("{}.png", e.req.id)))?;
        if videos.is_ok() {
            video::video(&m, &o.out.join("videos").join(format!("{}.mp4", e.req.id)))?;
        }
        Ok(())
    });
    for (k, r) in made.into_iter().enumerate() {
        r?;
        entries[wanted[k]].video = videos.is_ok();
        entries[wanted[k]].sheet = true;
    }
    // The raw pictures are large, and are in the videos now.
    let _ = std::fs::remove_dir_all(o.out.join("film"));
    Ok(())
}

fn main() -> ExitCode {
    command(std::env::args().skip(1).collect())
}

/// Does what the arguments say, and tells the exit code.
pub fn command(args: Vec<String>) -> ExitCode {
    let result = options(args).and_then(|o| match o.command.as_str() {
        "run" => guard(&o, true),
        "check" => guard(&o, false),
        "approve" => store(&o, true),
        "record" => store(&o, false),
        "note-gaps" => note_gaps(&o),
        "list" => {
            for (r, _) in scenes(&o.ids)? {
                println!("{:<20} {}", r.id, r.title);
            }
            Ok(ExitCode::SUCCESS)
        }
        _ => {
            println!("cargo motion-guard [run | check | approve | record | note-gaps | list] [scene ...] [options]\nSee docs/MOTION_GUARD.md.");
            Ok(ExitCode::SUCCESS)
        }
    });
    result.unwrap_or_else(|e| {
        eprintln!("motion guard: {e}");
        ExitCode::from(2)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use compare::Verdict;

    #[test]
    fn every_requirement_has_a_scene_and_every_scene_a_requirement() {
        let list = scenes(&[]).unwrap();
        for s in scenario::SCENARIOS {
            assert_eq!(list.iter().filter(|(r, _)| r.id == s.id).count(), 1, "{}", s.id);
        }
        for (r, s) in &list {
            assert!(!r.wanted.is_empty() && !r.look_for.is_empty() && !r.asked.is_empty(), "{}", r.id);
            assert!(!r.limits.is_empty(), "{} has no limit", r.id);
            assert!(s.focus.0 < s.focus.1 && s.focus.1 <= s.seconds, "{}", r.id);
        }
    }

    #[test]
    fn limits_name_numbers_that_the_scene_measures() {
        for (r, s) in scenes(&[]).unwrap() {
            let values = measure::measure(s, &s.play(0.0, RunEdits::shipped()));
            for l in &r.limits {
                assert!(values.iter().any(|v| v.0 == l.key), "{}: {} isn't measured", r.id, l.key);
            }
        }
    }

    #[test]
    fn without_a_kept_version_an_edit_is_compared_with_the_game_before_it() {
        let (list, before) = (scenes(&["speed-vault".into()]).unwrap(), RunEdits::shipped());
        let (req, vault) = &list[0];
        let base = Baseline::stand_in(vault, before);
        let verdict = |edits: &RunEdits| {
            let played = vault.play(0.0, edits);
            let values = measure::measure(vault, &played);
            let starts = compare::starts(vault, &played, Some(&base));
            compare::judge(vault, req, &played, &values, starts.as_ref(), Some(&base)).verdict
        };
        assert_eq!(verdict(before), Verdict::Same);
        let back: String = (0..10).map(|i| format!("key,sprint,trunk_lean,{:.2},-20\n", i as f32 / 20.0)).collect();
        assert!(verdict(&RunEdits::parse(&back).unwrap()).needs_a_look());
    }

    /// GitHub's machine rounds differently, so that it plays another of the falls in the kept version.
    #[test]
    fn another_of_the_kept_falls_is_no_change_but_another_motion_is() {
        let kept = Path::new(env!("CARGO_MANIFEST_DIR")).join("motion_guard/baseline");
        let verdicts = |id: &str, edits: &RunEdits, nudges: &[f32]| -> Vec<Verdict> {
            let list = scenes(&[id.into()]).unwrap();
            let (req, scene) = &list[0];
            let base = Baseline::load(&kept, id).unwrap().unwrap();
            let starts = compare::starts(scene, &scene.play(0.0, edits), Some(&base));
            side_by_side(nudges, cores(), |&n| {
                let played = scene.play(n, edits);
                let values = measure::measure(scene, &played);
                compare::judge(scene, req, &played, &values, starts.as_ref(), Some(&base)).verdict
            })
        };
        let others: Vec<f32> = (-20..20).map(|i| (i as f32 + 0.5) * 0.23).collect();
        for id in ["trip-pallets-jog", "wall-hit-jog", "wall-hit-sprint"] {
            let odd = verdicts(id, RunEdits::shipped(), &others).iter().filter(|v| **v == Verdict::Changed).count();
            println!("[another machine] {id}: {odd} of {} read as changed", others.len());
            assert!(odd <= 1, "{id}: {odd}");
        }
        let less: String = (0..10).map(|i| format!("key,sprint,trunk_lean,{:.2},-6\n", i as f32 / 20.0)).collect();
        let less = verdicts("wall-hit-sprint", &RunEdits::parse(&less).unwrap(), &others[..8]);
        assert!(less.iter().all(|v| v.needs_a_look()), "{less:?}");
    }

    #[test]
    fn the_same_motion_is_the_same_and_another_one_is_not() {
        let (list, other) = (scenes(&["jog".into()]).unwrap(), scenario::find("sprint").unwrap());
        let (req, jog) = &list[0];
        let played = jog.play(0.0, RunEdits::shipped());
        let values = measure::measure(jog, &played);
        let base = Baseline::of_now(jog, &played, &values);
        assert_eq!(compare::judge(jog, req, &played, &values, None, Some(&base)).verdict, Verdict::Same);
        let played = other.play(0.0, RunEdits::shipped());
        let values = measure::measure(jog, &played);
        assert_eq!(compare::judge(jog, req, &played, &values, None, Some(&base)).verdict, Verdict::Broken);
    }
}
