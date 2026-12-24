//! "Check for regressions": runs the motion guard on the edits on screen, first the numbers of
//! every scene, then a video of each one that moves differently.
//!
//! The guard runs as a process of its own, which is this same program started with `GUARD` as its
//! first argument: it can then be stopped at any time, and a computer without a graphics driver
//! costs the pictures and not the editor.

use std::collections::VecDeque;
use std::fmt::Write as _;
use std::io::{BufRead, BufReader};
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::SystemTime;

use game_tricking::motion_edits::RunEdits;

use crate::{quote, EDITS_FILE};

/// The first argument that makes this program the motion guard.
pub const GUARD: &str = "guard";
pub const VIDEO: &str = "video/mp4";

#[derive(Clone, Copy, PartialEq)]
enum Stage {
    /// Nothing was checked yet.
    None,
    Numbers,
    Videos,
    Done,
    Stopped,
    Failed,
}

/// Where a scene's video stands.
#[derive(Clone, Copy, PartialEq)]
enum Picture {
    None,
    Waiting,
    Making,
    Video,
    /// Only the contact sheet, for want of ffmpeg.
    Sheet,
    Failed,
}

struct Scene {
    id: String,
    /// The guard's word for the result.
    result: String,
    picture: Picture,
}

struct Job {
    number: u64,
    /// Changes with every start and stop, so that a thread that worked for an earlier one ends.
    run: u64,
    stage: Stage,
    /// The edits that are checked, as the file would hold them.
    edits: String,
    folder: PathBuf,
    /// The guard's `report.json`.
    report: String,
    scenes: Vec<Scene>,
    queue: VecDeque<String>,
    child: Option<Child>,
    error: String,
    /// Why the videos show no pictures of the game, or why there are no videos at all.
    no_game: String,
    no_video: String,
}

pub struct Check {
    repo: PathBuf,
    /// This program, and when it was built.
    program: PathBuf,
    built: SystemTime,
    /// Everything the checks write, inside the build folder that git ignores.
    folder: PathBuf,
    job: Mutex<Job>,
}

/// The newest change below `path`, without the edits themselves.
fn newest(path: &Path) -> Option<SystemTime> {
    if path.is_dir() {
        return std::fs::read_dir(path).ok()?.flatten().filter_map(|e| newest(&e.path())).max();
    }
    if path.ends_with(EDITS_FILE) || path.extension().is_some_and(|e| e == "part") {
        return None;
    }
    path.metadata().ok()?.modified().ok()
}

fn different(result: &str) -> bool {
    matches!(result, "CHANGED" | "BROKEN")
}

impl Check {
    pub fn new(repo: &Path, port: u16) -> Result<Self, String> {
        let program = std::env::current_exe().map_err(|e| e.to_string())?;
        let built = program.metadata().and_then(|m| m.modified()).map_err(|e| e.to_string())?;
        let folder = repo.join("target/motion-editor").join(port.to_string());
        // (What an earlier start of the editor left there.)
        let _ = std::fs::remove_dir_all(&folder);
        let job = Job {
            number: 0,
            run: 0,
            stage: Stage::None,
            edits: String::new(),
            folder: folder.clone(),
            report: "null".into(),
            scenes: Vec::new(),
            queue: VecDeque::new(),
            child: None,
            error: String::new(),
            no_game: String::new(),
            no_video: String::new(),
        };
        Ok(Self { repo: repo.into(), program, built, folder, job: Mutex::new(job) })
    }

    fn job(&self) -> MutexGuard<'_, Job> {
        self.job.lock().unwrap_or_else(|e| e.into_inner())
    }

    /// The job, unless another check or a stop came in between.
    fn still(&self, run: u64) -> Option<MutexGuard<'_, Job>> {
        Some(self.job()).filter(|j| j.run == run)
    }

    /// This program knows the game as it was when it was built. After a change to the code it
    /// would judge, and approve, a motion that the game no longer has.
    fn up_to_date(&self) -> Result<(), String> {
        let rebuilt = self.program.metadata().and_then(|m| m.modified()).map_or(true, |t| t != self.built);
        let parts = ["src", "assets/motion", "examples/motion_guard", "Cargo.lock"];
        if rebuilt || parts.iter().filter_map(|p| newest(&self.repo.join(p))).any(|t| t > self.built) {
            return Err("The game's code changed since the editor was started. Stop it with Ctrl+C in the terminal \
                        and start it again with: cargo motion-editor"
                .into());
        }
        Ok(())
    }

    /// The edits in the last commit, or none.
    fn committed(&self) -> RunEdits {
        let out = Command::new("git").args(["show", &format!("HEAD:{EDITS_FILE}")]).current_dir(&self.repo).output();
        let text = out.ok().filter(|o| o.status.success()).and_then(|o| String::from_utf8(o.stdout).ok());
        text.and_then(|t| RunEdits::parse(&t).ok()).unwrap_or_default()
    }

    /// Starts a new check and drops the one before.
    pub fn start(this: &Arc<Self>, edits: &RunEdits) -> Result<(), String> {
        this.up_to_date()?;
        let mut job = this.job();
        if let Some(mut c) = job.child.take() {
            let _ = c.kill().and_then(|()| c.wait());
        }
        let old = std::mem::replace(&mut job.folder, PathBuf::new());
        if job.number > 0 {
            let _ = std::fs::remove_dir_all(old);
        }
        let (number, run) = (job.number + 1, job.run + 1);
        let folder = this.folder.join(number.to_string());
        let written = std::fs::create_dir_all(&folder)
            .and_then(|()| std::fs::write(folder.join("edits.csv"), edits.to_csv()))
            .and_then(|()| std::fs::write(folder.join("before.csv"), this.committed().to_csv()));
        *job = Job {
            number,
            run,
            stage: Stage::Numbers,
            edits: edits.to_csv(),
            folder,
            report: "null".into(),
            scenes: Vec::new(),
            queue: VecDeque::new(),
            child: None,
            error: String::new(),
            no_game: String::new(),
            no_video: String::new(),
        };
        if let Err(e) = written {
            job.stage = Stage::Failed;
            job.error = format!("can't write to {}: {e}", this.folder.display());
            return Ok(());
        }
        drop(job);
        let this = this.clone();
        std::thread::spawn(move || {
            if let Err(e) = this.numbers(run) {
                if let Some(mut job) = this.still(run) {
                    job.stage = Stage::Failed;
                    job.error = e;
                }
                return;
            }
            this.videos(run);
        });
        Ok(())
    }

    pub fn stop(&self) {
        let mut job = self.job();
        if let Some(mut c) = job.child.take() {
            let _ = c.kill().and_then(|()| c.wait());
        }
        job.run += 1;
        if matches!(job.stage, Stage::Numbers | Stage::Videos) {
            job.stage = Stage::Stopped;
        }
        job.queue.clear();
        let Job { scenes, folder, .. } = &mut *job;
        for s in scenes.iter_mut().filter(|s| matches!(s.picture, Picture::Waiting | Picture::Making)) {
            // (A film cut short is large and of no use.)
            let _ = std::fs::remove_dir_all(folder.join(&s.id));
            s.picture = Picture::None;
        }
    }

    /// Runs the guard for this run and hands over each line it prints. `Ok(false)` when the
    /// job was stopped meanwhile.
    fn guard(&self, run: u64, args: &[String], mut line: impl FnMut(&str)) -> Result<bool, String> {
        let Some(mut job) = self.still(run) else { return Ok(false) };
        let log = job.folder.join("errors.txt");
        let errors = std::fs::File::create(&log).map_err(|e| format!("{}: {e}", log.display()))?;
        let file = |name: &str| job.folder.join(name).to_string_lossy().into_owned();
        let mut child = Command::new(&self.program)
            .arg(GUARD)
            .args(args)
            .args(["--edits", &file("edits.csv"), "--before", &file("before.csv")])
            .current_dir(&self.repo)
            .stdin(Stdio::null())
            .stdout(Stdio::piped())
            .stderr(errors)
            .spawn()
            .map_err(|e| format!("can't start the motion guard: {e}"))?;
        let said = child.stdout.take().expect("the guard's output");
        job.child = Some(child);
        drop(job);
        for l in BufReader::new(said).lines().map_while(Result::ok) {
            line(&l);
        }
        let Some(mut job) = self.still(run) else { return Ok(false) };
        let Some(mut child) = job.child.take() else { return Ok(false) };
        drop(job);
        // 0: all the same. 1: something moved differently.
        match child.wait().map_err(|e| e.to_string())?.code() {
            Some(0 | 1) => Ok(true),
            _ => {
                let text = std::fs::read_to_string(&log).unwrap_or_default();
                let own = text.lines().rev().find_map(|l| l.strip_prefix("motion guard: "));
                Err(own.or(text.lines().last()).unwrap_or("the motion guard stopped without saying why").into())
            }
        }
    }

    fn numbers(&self, run: u64) -> Result<(), String> {
        let Some(out) = self.still(run).map(|j| j.folder.clone()) else { return Ok(()) };
        let mut scenes = Vec::new();
        let args = ["check".into(), "--out".into(), out.to_string_lossy().into_owned()];
        let whole = self.guard(run, &args, |l| {
            // "BROKEN       turn-90-sprint       why"
            let (Some(result), Some(rest)) = (l.get(..12), l.get(13..)) else { return };
            let Some(id) = rest.split_whitespace().next() else { return };
            // (The lines after the list are for people.)
            if ["SAME", "CHANGED", "BROKEN", "KNOWN FAULT", "NEW"].contains(&result.trim()) {
                scenes.push(Scene { id: id.into(), result: result.trim().into(), picture: Picture::None });
            }
        })?;
        if !whole {
            return Ok(());
        }
        let report = std::fs::read_to_string(out.join("report.json")).map_err(|e| format!("the guard's report: {e}"))?;
        let Some(mut job) = self.still(run) else { return Ok(()) };
        // The worst first.
        for result in ["BROKEN", "CHANGED"] {
            for s in scenes.iter_mut().filter(|s| s.result == result) {
                s.picture = Picture::Waiting;
                job.queue.push_back(s.id.clone());
            }
        }
        job.scenes = scenes;
        job.report = report;
        job.stage = Stage::Videos;
        Ok(())
    }

    /// Makes the videos that are asked for, one after the other.
    fn videos(&self, run: u64) {
        loop {
            let (id, folder, no_game) = {
                let Some(mut job) = self.still(run) else { return };
                let Some(id) = job.queue.pop_front() else {
                    if job.stage == Stage::Videos {
                        job.stage = Stage::Done;
                    }
                    return;
                };
                set(&mut job, &id, Picture::Making);
                (id, job.folder.clone(), !job.no_game.is_empty())
            };
            let out = folder.join(&id);
            let mut args = vec!["run".into(), id.clone(), "--out".into(), out.to_string_lossy().into_owned()];
            if no_game {
                args.push("--no-game".into());
            }
            let made = self.guard(run, &args, |l| {
                let Some(mut job) = self.still(run) else { return };
                if let Some(why) = l.strip_prefix("The game's graphics are left out: ") {
                    job.no_game = why.into();
                } else if let Some(why) = l.strip_prefix("The videos are left out: ") {
                    job.no_video = why.into();
                }
            });
            let Some(mut job) = self.still(run) else { return };
            let picture = match made {
                Ok(false) => return,
                Ok(true) if out.join(format!("videos/{id}.mp4")).exists() => Picture::Video,
                Ok(true) if out.join(format!("sheets/{id}.png")).exists() => Picture::Sheet,
                Ok(true) => Picture::Failed,
                Err(e) => {
                    job.error = format!("{id}: {e}");
                    Picture::Failed
                }
            };
            set(&mut job, &id, picture);
        }
    }

    /// Makes a video of a scene that didn't get one by itself.
    pub fn ask_for_video(this: &Arc<Self>, id: &str) -> Result<(), String> {
        let mut job = this.job();
        if !matches!(job.stage, Stage::Videos | Stage::Done | Stage::Stopped) || !job.scenes.iter().any(|s| s.id == id) {
            return Err("Check for regressions first.".into());
        }
        if job.scenes.iter().any(|s| s.id == id && matches!(s.picture, Picture::Waiting | Picture::Making)) {
            return Ok(());
        }
        // Somebody waits for this one.
        job.queue.push_front(id.into());
        set(&mut job, id, Picture::Waiting);
        if job.stage != Stage::Videos {
            job.stage = Stage::Videos;
            let (this, run) = (this.clone(), job.run);
            std::thread::spawn(move || this.videos(run));
        }
        Ok(())
    }

    /// Keeps the motion of these scenes as the approved one, in the name of the person who asked.
    /// `saved` is what the edits file holds now.
    pub fn approve(&self, by: &str, note: &str, ids: &[&str], saved: &str) -> Result<(), String> {
        if by.is_empty() {
            return Err("Say who approves it.".into());
        }
        if ids.is_empty() {
            return Err("Choose the scenes to approve.".into());
        }
        self.up_to_date()?;
        let job = self.job();
        if job.edits != saved || !matches!(job.stage, Stage::Videos | Stage::Done | Stage::Stopped) {
            // Otherwise the approved motion and the committed one could differ.
            return Err("Only saved edits can be approved, as they were checked. Save them and check again.".into());
        }
        if let Some(id) = ids.iter().find(|id| !job.scenes.iter().any(|s| s.id == **id && different(&s.result))) {
            return Err(format!("{id} didn't change in the last check."));
        }
        let edits = job.folder.join("edits.csv");
        drop(job);
        let out = Command::new(&self.program)
            .args([GUARD, "approve"])
            .args(ids)
            .args(["--by", by, "--note", note, "--edits", &edits.to_string_lossy()])
            .current_dir(&self.repo)
            .stdin(Stdio::null())
            .output()
            .map_err(|e| format!("can't start the motion guard: {e}"))?;
        if out.status.success() { Ok(()) } else { Err(String::from_utf8_lossy(&out.stderr).trim().into()) }
    }

    /// The file behind `/check/<number>/<scene>.mp4` or `.png`.
    pub fn file(&self, name: &str) -> Option<(PathBuf, &'static str)> {
        let (number, file) = name.split_once('/')?;
        let (id, kind) = file.rsplit_once('.')?;
        let job = self.job();
        // (Only names from the list, so that nothing else can be read.)
        let known = number.parse() == Ok(job.number) && job.scenes.iter().any(|s| s.id == id);
        let (sub, kind) = match kind {
            "mp4" => ("videos", VIDEO),
            "png" => ("sheets", "image/png"),
            _ => return None,
        };
        known.then(|| (job.folder.join(id).join(sub).join(file), kind))
    }

    pub fn to_json(&self) -> String {
        let job = self.job();
        let stage = match job.stage {
            Stage::None => "none",
            Stage::Numbers => "numbers",
            Stage::Videos => "videos",
            Stage::Done => "done",
            Stage::Stopped => "stopped",
            Stage::Failed => "failed",
        };
        let mut pictures = String::new();
        for s in &job.scenes {
            let p = match s.picture {
                Picture::None => "none",
                Picture::Waiting => "waiting",
                Picture::Making => "making",
                Picture::Video => "video",
                Picture::Sheet => "sheet",
                Picture::Failed => "failed",
            };
            let _ = write!(pictures, "{}{}:\"{p}\"", if pictures.is_empty() { "" } else { "," }, quote(&s.id));
        }
        format!(
            "{{\"number\":{},\"stage\":\"{stage}\",\"edits\":{},\"error\":{},\"no_game\":{},\"no_video\":{},\"pictures\":{{{pictures}}},\"report\":{}}}",
            job.number,
            quote(&job.edits),
            quote(&job.error),
            quote(&job.no_game),
            quote(&job.no_video),
            job.report
        )
    }
}

fn set(job: &mut Job, id: &str, picture: Picture) {
    if let Some(s) = job.scenes.iter_mut().find(|s| s.id == id) {
        s.picture = picture;
    }
}
