//! The motion editor: a local web page that shows the game's jog and sprint beside recorded
//! runners, and edits them. Start it with `cargo motion-editor` (see `docs/MOTION_EDITOR.md`).
//!
//! The page asks this program to run the game's own simulation with the edits on screen, so what
//! it draws is what the game will show. Saving writes `assets/motion/run_edits.csv` in this
//! checkout and nothing else.

mod cycle;
mod recording;

use std::fmt::Write as _;
use std::io::{BufRead, BufReader, Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::process::Command;
use std::sync::{Arc, Mutex};
use std::time::Duration;

use cycle::{Cycle, JOINTS};
use game_tricking::motion_edits::{Channel, Gait, Number, RunEdits, Sides, CURVE_LIMIT, SLOTS};
use recording::Recording;

const EDITS_FILE: &str = "assets/motion/run_edits.csv";
const PAGE_DIR: &str = "examples/motion_editor/page";
/// Largest request taken (a recording is about 6 MB).
const MAX_BODY: usize = 64 * 1024 * 1024;

struct Editor {
    repo: PathBuf,
    port: u16,
    /// The motion without edits, per gait: it only changes when the game's code does.
    base: Vec<(Gait, Cycle)>,
    saving: Mutex<()>,
}

struct Reply {
    status: &'static str,
    kind: &'static str,
    body: Vec<u8>,
}

fn json(body: String) -> Reply {
    Reply { status: "200 OK", kind: "application/json", body: body.into_bytes() }
}

fn refuse(status: &'static str, why: &str) -> Reply {
    Reply { status, kind: "application/json", body: format!("{{\"error\":{}}}", quote(why)).into_bytes() }
}

/// A JSON string.
fn quote(s: &str) -> String {
    let mut out = String::from("\"");
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

/// Tells whether the file on disk is still the one the page started from.
fn version(text: &str) -> String {
    let hash = text.bytes().fold(0xcbf29ce484222325u64, |h, b| (h ^ b as u64).wrapping_mul(0x100000001b3));
    format!("{hash:016x}")
}

impl Editor {
    fn read_edits(&self) -> Result<String, String> {
        std::fs::read_to_string(self.repo.join(EDITS_FILE)).map_err(|e| format!("can't read {EDITS_FILE}: {e}"))
    }

    fn git_diff(&self) -> String {
        let out = Command::new("git")
            .args(["diff", "--no-color", "--no-ext-diff", "HEAD", "--", EDITS_FILE])
            .current_dir(&self.repo)
            .output();
        out.map(|o| String::from_utf8_lossy(&o.stdout).into_owned()).unwrap_or_default()
    }

    /// The saved file, its version and how it differs from the last commit.
    fn saved(&self) -> Result<String, String> {
        let text = self.read_edits()?;
        RunEdits::parse(&text).map_err(|e| format!("{EDITS_FILE}: {e}"))?;
        Ok(format!(
            "{{\"text\":{},\"version\":{},\"diff\":{}}}",
            quote(&text),
            quote(&version(&text)),
            quote(&self.git_diff())
        ))
    }

    fn recording_json(&self, gait: Gait) -> String {
        let r = Recording::of(gait);
        let (cycle, error) = match r.load(&self.repo) {
            Ok(c) => (c.map_or("null".into(), |c| c.to_json()), String::new()),
            Err(e) => ("null".into(), e),
        };
        format!(
            "{{\"cycle\":{cycle},\"error\":{},\"file\":{},\"folder\":{},\"credit\":{},\"page\":{},\"may_copy\":{}}}",
            quote(&error),
            quote(r.file),
            quote(recording::FOLDER),
            quote(r.credit),
            quote(r.page),
            r.may_copy
        )
    }

    fn setup(&self) -> Result<String, String> {
        let list = |v: Vec<String>| v.join(",");
        let channels = Channel::ALL.iter().map(|c| {
            let sides = match c.sides() {
                Sides::EachStep => "step",
                Sides::Mirrored => "mirror",
                Sides::EachLimb => "limb",
            };
            format!("{{\"name\":\"{}\",\"unit\":\"{}\",\"sides\":\"{sides}\",\"label\":\"{}\",\"plus\":\"{}\"}}", c.name(), c.unit(), c.label(), c.plus())
        });
        let numbers = Number::ALL
            .iter()
            .map(|n| format!("{{\"name\":\"{}\",\"unit\":\"{}\",\"limit\":{}}}", n.name(), n.unit(), n.limit()));
        let gaits = self.base.iter().map(|(g, base)| {
            format!("{{\"name\":\"{}\",\"base\":{},\"recording\":{}}}", g.name(), base.to_json(), self.recording_json(*g))
        });
        Ok(format!(
            "{{\"slots\":{SLOTS},\"limit\":{CURVE_LIMIT},\"file\":\"{EDITS_FILE}\",\"joints\":[{}],\"channels\":[{}],\"numbers\":[{}],\"gaits\":[{}],\"saved\":{}}}",
            list(JOINTS.iter().map(|j| format!("\"{j}\"")).collect()),
            list(channels.collect()),
            list(numbers.collect()),
            list(gaits.collect()),
            self.saved()?
        ))
    }

    fn save(&self, text: &str, started_from: &str) -> Reply {
        let edits = match RunEdits::parse(text) {
            Ok(e) => e,
            Err(e) => return refuse("400 Bad Request", &e),
        };
        let _one_at_a_time = self.saving.lock().unwrap_or_else(|e| e.into_inner());
        match self.read_edits() {
            Ok(now) if version(&now) != started_from => {
                return refuse("409 Conflict", "The file changed on disk since this page loaded it.")
            }
            Err(e) => return refuse("500 Internal Server Error", &e),
            Ok(_) => {}
        }
        // Written beside it first, so the file is never left half written.
        let (path, part) = (self.repo.join(EDITS_FILE), self.repo.join(format!("{EDITS_FILE}.part")));
        if let Err(e) = std::fs::write(&part, edits.to_csv()).and_then(|()| std::fs::rename(&part, &path)) {
            return refuse("500 Internal Server Error", &format!("can't write {EDITS_FILE}: {e}"));
        }
        self.saved().map_or_else(|e| refuse("500 Internal Server Error", &e), json)
    }

    fn add_recording(&self, gait: Gait, bvh: &str) -> Reply {
        let r = Recording::of(gait);
        if let Err(e) = r.read(bvh) {
            return refuse("400 Bad Request", &e);
        }
        let path = r.path(&self.repo);
        let written = std::fs::create_dir_all(self.repo.join(recording::FOLDER)).and_then(|()| std::fs::write(path, bvh));
        match written {
            Ok(()) => json(self.recording_json(gait)),
            Err(e) => refuse("500 Internal Server Error", &format!("can't write the recording: {e}")),
        }
    }

    fn page_file(&self, name: &str, kind: &'static str) -> Reply {
        match std::fs::read(self.repo.join(PAGE_DIR).join(name)) {
            Ok(body) => Reply { status: "200 OK", kind, body },
            Err(e) => refuse("500 Internal Server Error", &format!("{PAGE_DIR}/{name}: {e}")),
        }
    }

    fn answer(&self, r: &Request) -> Reply {
        let (path, query) = r.target.split_once('?').unwrap_or((&r.target, ""));
        let gait = query.strip_prefix("gait=").and_then(Gait::from_name);
        // Only this page may talk to the editor: another site open in the same browser can send
        // requests here too, but not under this address or with this header.
        let here = ["127.0.0.1", "localhost"].map(|h| format!("{h}:{}", self.port));
        if !here.iter().any(|h| *h == r.host) || (r.method == "POST" && !r.from_page) {
            return refuse("403 Forbidden", "Only the editor's own page can do that.");
        }
        let body = || std::str::from_utf8(&r.body).map_err(|_| "not text");
        match (r.method.as_str(), path, gait) {
            ("GET", "/", _) => self.page_file("index.html", "text/html; charset=utf-8"),
            ("GET", "/editor.js", _) => self.page_file("editor.js", "text/javascript; charset=utf-8"),
            ("GET", "/style.css", _) => self.page_file("style.css", "text/css; charset=utf-8"),
            ("GET", "/api/setup", _) => self.setup().map_or_else(|e| refuse("500 Internal Server Error", &e), json),
            ("GET", "/api/saved", _) => self.saved().map_or_else(|e| refuse("500 Internal Server Error", &e), json),
            ("POST", "/api/preview", Some(g)) => {
                let cycle = body().map_err(String::from).and_then(RunEdits::parse).and_then(|e| Cycle::of_game(g, &e));
                cycle.map_or_else(|e| refuse("400 Bad Request", &e), |c| json(c.to_json()))
            }
            ("POST", "/api/save", _) => {
                body().map_or_else(|e| refuse("400 Bad Request", e), |t| self.save(t, &r.started_from))
            }
            ("POST", "/api/recording", Some(g)) => {
                body().map_or_else(|e| refuse("400 Bad Request", e), |t| self.add_recording(g, t))
            }
            _ => refuse("404 Not Found", "No such page."),
        }
    }
}

#[derive(Default)]
struct Request {
    method: String,
    target: String,
    host: String,
    from_page: bool,
    started_from: String,
    body: Vec<u8>,
}

fn read_request(stream: &TcpStream) -> std::io::Result<Request> {
    let bad = |why: &str| std::io::Error::new(std::io::ErrorKind::InvalidData, why.to_string());
    let mut from = BufReader::new(stream);
    // The head may not be longer than this; the body is read by its stated length.
    let mut head = from.by_ref().take(64 * 1024);
    let mut line = String::new();
    head.read_line(&mut line)?;
    let mut parts = line.split_whitespace();
    let mut r = Request {
        method: parts.next().unwrap_or_default().into(),
        target: parts.next().unwrap_or_default().into(),
        ..Default::default()
    };
    let mut length = 0;
    loop {
        line.clear();
        if head.read_line(&mut line)? == 0 {
            return Err(bad("unfinished request"));
        }
        let Some((name, value)) = line.trim_end().split_once(':') else { break };
        let value = value.trim();
        match name.to_ascii_lowercase().as_str() {
            "host" => r.host = value.into(),
            "x-motion-editor" => r.from_page = true,
            "x-started-from" => r.started_from = value.into(),
            "content-length" => length = value.parse().map_err(|_| bad("bad length"))?,
            _ => {}
        }
    }
    if length > MAX_BODY {
        return Err(bad("too long"));
    }
    r.body = vec![0; length];
    from.read_exact(&mut r.body)?;
    Ok(r)
}

fn serve(editor: &Editor, mut stream: TcpStream) -> std::io::Result<()> {
    stream.set_read_timeout(Some(Duration::from_secs(30)))?;
    let request = read_request(&stream)?;
    let reply = editor.answer(&request);
    write!(
        stream,
        "HTTP/1.1 {}\r\nContent-Type: {}\r\nContent-Length: {}\r\nCache-Control: no-store\r\n\
         X-Content-Type-Options: nosniff\r\nX-Frame-Options: DENY\r\nConnection: close\r\n\r\n",
        reply.status,
        reply.kind,
        reply.body.len()
    )?;
    stream.write_all(&reply.body)
}

const USAGE: &str = "Usage: cargo motion-editor [--port PORT]
       cargo motion-editor --bake-jog Neutral_FR.bvh   (rewrites the jog recording shipped with the tool)";

fn bake_jog(repo: &Path, bvh: &str) -> Result<(), String> {
    let r = Recording::of(Gait::Jog);
    let text = std::fs::read_to_string(bvh).map_err(|e| format!("{bvh}: {e}"))?;
    let note = format!(
        "Averaged stride of a recorded jog, derived from {}\n{}\nlicensed under https://creativecommons.org/licenses/by/4.0/\n\
         Changes: joint positions of the steadiest strides, averaged and resampled to 60 per stride.\n\
         cycle,speed,cycle_time,ground_time,air_time,leg   f,left_down,right_down,(right,up,forward in m) x {}",
        r.credit,
        r.page,
        JOINTS.join(" ")
    );
    let out = repo.join("examples/motion_editor/jog_recording.csv");
    std::fs::write(&out, r.read(&text)?.to_csv(&note)).map_err(|e| format!("{}: {e}", out.display()))
}

fn main() -> Result<(), String> {
    let repo = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let args: Vec<String> = std::env::args().skip(1).collect();
    let port = match args.iter().map(String::as_str).collect::<Vec<_>>()[..] {
        [] => 7878,
        ["--port", p] => p.parse().map_err(|_| USAGE)?,
        ["--bake-jog", bvh] => return bake_jog(&repo, bvh),
        _ => return Err(USAGE.into()),
    };
    // Only this computer can reach it.
    let listener = TcpListener::bind(("127.0.0.1", port))
        .map_err(|e| format!("can't use port {port} ({e}); try another with --port"))?;
    let port = listener.local_addr().map_err(|e| e.to_string())?.port();

    let base = Gait::ALL
        .into_iter()
        .map(|g| Ok((g, Cycle::of_game(g, &RunEdits::default())?)))
        .collect::<Result<_, String>>()?;
    let editor = Arc::new(Editor { repo, port, base, saving: Mutex::new(()) });
    println!("Motion editor: http://127.0.0.1:{port}  (Ctrl+C stops it)");
    println!("Saves to {}", editor.repo.join(EDITS_FILE).display());
    for stream in listener.incoming().flatten() {
        let editor = editor.clone();
        std::thread::spawn(move || {
            // A browser that hangs up early is no problem of ours.
            let _ = serve(&editor, stream);
        });
    }
    Ok(())
}
