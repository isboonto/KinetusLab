//! Bridge to a Julia process running `KinetusLab.serve()` from the KinetusLab.jl package: the Control
//! tab's controllers in the loop. The app simulates; Julia computes `u = controller(t, y)`.
//!
//! The protocol is one text line per message (see `KinetusLab.jl/src/server.jl`). Several controllers
//! live in one process, each in a named slot (the script page uses "main", the PID page "pid"):
//! `SETUP@slot <xml>\t<script>\tTs=<s>` → `READY@slot k=v\t…` | `ERR@slot msg`;
//! `STEP@slot t q… | v… | a… | r… | k dy …` → `U u… | y…` | `ERR msg`.

use std::io::{BufRead, BufReader, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, ChildStdin, Command, Stdio};
use std::sync::mpsc::{self, Receiver, RecvTimeoutError, TryRecvError};
use std::sync::{Arc, Mutex};
use std::time::Duration;

/// How to start Julia.
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct JuliaConfig {
    /// the Julia executable (a name on PATH or a full path)
    pub julia: String,
    /// a Julia project (environment) in which `KinetusLab` (and ideally ControlSystemsBase) is installed
    pub project: String,
}

/// The Julia shipped with the installed app: `<exe dir>/julia` (with `bin/julia.exe` and `depot/`)
/// plus `<exe dir>/KinetusLab.jl`.
pub fn bundled() -> Option<(PathBuf, PathBuf)> {
    let dir = std::env::current_exe().ok()?.parent()?.to_path_buf();
    let exe = dir.join("julia").join("bin").join(if cfg!(windows) { "julia.exe" } else { "julia" });
    let project = dir.join("KinetusLab.jl").join("examples");
    (exe.is_file() && project.join("Project.toml").is_file()).then(|| (normalize(&exe), normalize(&project)))
}

/// Depot path for the bundled Julia: a writable per-user folder first (anything Julia compiles goes
/// there), then the read-only depot installed with the app (packages, artifacts, precompiled caches).
fn bundled_depot_path(julia_exe: &Path) -> Option<String> {
    let julia_dir = julia_exe.parent()?.parent()?;
    let shipped = julia_dir.join("depot");
    if !shipped.is_dir() {
        return None;
    }
    let user = crate::app_folder(&std::env::var_os("APPDATA").map(PathBuf::from).unwrap_or_else(std::env::temp_dir), true)
        .join("julia_depot");
    let sep = if cfg!(windows) { ";" } else { ":" };
    Some(format!("{}{sep}{}", user.display(), shipped.display()))
}

/// A Julia command line set up like the app's own Julia: the project (when given), the app's MuJoCo
/// library, the bundled depot, no colours, no startup file and no console window.
pub fn command(cfg: &JuliaConfig, project: Option<&str>) -> Command {
    let mut cmd = Command::new(cfg.julia.trim());
    cmd.arg("--startup-file=no").arg("--color=no");
    if let Some(p) = project.map(str::trim).filter(|p| !p.is_empty()) {
        cmd.arg(format!("--project={p}"));
    }
    if let Some(lib) = mujoco_lib() {
        cmd.env("MUJOCO_LIB", lib);
    }
    // KinetusLab.jl's lab_model(name; params…) runs this app's --export (WP53)
    if let Some(exe) = std::env::current_exe().ok().and_then(|p| p.parent().map(|d| d.join("kinetuslab.exe"))).filter(|e| e.is_file()) {
        cmd.env("MUJOCO_LAB_EXE", exe);
    }
    // the bundled Julia uses its own depot (and never the user's ~/.julia)
    if let Some(dp) = bundled().filter(|(exe, _)| Path::new(cfg.julia.trim()) == exe.as_path())
        .and_then(|(exe, _)| bundled_depot_path(&exe)) {
        cmd.env("JULIA_DEPOT_PATH", dp);
    }
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        cmd.creation_flags(0x0800_0000); // CREATE_NO_WINDOW: no console window pops up
    }
    cmd
}

/// Stop process `pid` and everything it started (Windows).
pub fn kill_pid(pid: u32) {
    #[cfg(windows)]
    {
        use std::os::windows::process::CommandExt;
        let _ = Command::new("taskkill").args(["/PID", &pid.to_string(), "/T", "/F"])
            .stdout(Stdio::null()).stderr(Stdio::null()).creation_flags(0x0800_0000).status();
    }
    #[cfg(not(windows))]
    let _ = pid;
}

/// Stop a Julia process and everything it started: `julia` from juliaup is a launcher whose child is
/// the real Julia, and Pluto runs its notebooks in worker processes.
pub fn kill_tree(child: &mut Child) {
    kill_pid(child.id());
    let _ = child.kill();
    let _ = child.wait();
}

impl JuliaConfig {
    /// Defaults: the Julia bundled with the installed app if there is one; otherwise `julia` from
    /// PATH, with the project from `MUJOCO_LAB_JULIA_PROJECT`, else the KinetusLab.jl examples
    /// environment next to this source tree.
    pub fn detect() -> JuliaConfig {
        if let Some((exe, project)) = bundled() {
            return JuliaConfig { julia: exe.display().to_string(), project: project.display().to_string() };
        }
        let project = std::env::var("MUJOCO_LAB_JULIA_PROJECT").ok().or_else(|| {
            let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("KinetusLab.jl").join("examples");
            let exe = std::env::current_exe().ok().and_then(|e| e.parent().map(|d| d.join("KinetusLab.jl").join("examples")));
            [Some(src), exe].into_iter().flatten().find(|p| p.join("Project.toml").is_file())
                .map(|p| normalize(&p).display().to_string())
        }).unwrap_or_default();
        JuliaConfig { julia: "julia".into(), project }
    }
}

fn normalize(p: &Path) -> PathBuf {
    std::fs::canonicalize(p).map(|c| {
        // drop Windows' verbatim prefix (\\?\), which Julia's --project does not like
        let s = c.display().to_string();
        PathBuf::from(s.strip_prefix(r"\\?\").unwrap_or(&s))
    }).unwrap_or_else(|_| p.to_path_buf())
}

/// The KinetusLab.jl manual (one HTML file, built by `KinetusLab.jl/docs/make.jl`): installed with
/// the app in `<exe dir>/KinetusLab.jl/docs`, else next to this source tree.
pub fn manual_path() -> Option<PathBuf> {
    const FILE: &str = "KinetusLab.jl-manual.html";
    let exe = std::env::current_exe().ok().and_then(|e| e.parent().map(|d| d.join("KinetusLab.jl").join("docs").join(FILE)));
    let src = Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join("KinetusLab.jl").join("docs").join(FILE);
    [exe, Some(src)].into_iter().flatten().find(|p| p.is_file()).map(|p| normalize(&p))
}

#[cfg(test)]
mod manual_tests {
    #[test]
    fn manual_is_found_in_the_source_tree() {
        let p = super::manual_path().expect("KinetusLab.jl/docs/KinetusLab.jl-manual.html (run docs/make.jl)");
        assert!(std::fs::read_to_string(p).unwrap().contains("KinetusLab.jl manual"));
    }
}

/// Open the KinetusLab.jl manual in the default browser; the message says what happened.
pub fn open_manual() -> Result<String, String> {
    let path = manual_path().ok_or("The KinetusLab.jl manual was not found (reinstall KinetusLab, or build it with docs/make.jl)")?;
    // testing: print the path instead of opening a browser
    if std::env::var_os("MUJOCO_LAB_NO_BROWSER").is_some() {
        eprintln!("OPEN {}", path.display());
        return Ok(format!("Opened {}", path.display()));
    }
    #[cfg(windows)]
    let r = Command::new("rundll32").arg("url.dll,FileProtocolHandler").arg(&path).spawn();
    #[cfg(not(windows))]
    let r = Command::new("xdg-open").arg(&path).spawn();
    r.map(|_| format!("Opened the KinetusLab.jl manual in your browser ({})", path.display()))
        .map_err(|e| format!("Could not open the manual: {e}"))
}

/// The MuJoCo library this app uses, so Julia loads the very same version.
pub fn mujoco_lib() -> Option<PathBuf> {
    let exe = std::env::current_exe().ok().and_then(|e| e.parent().map(|d| d.join("mujoco.dll")));
    let vendored = PathBuf::from(concat!(env!("MUJOCO_DIR"), "/bin/mujoco.dll"));
    [exe, Some(vendored)].into_iter().flatten().find(|p| p.is_file()).map(|p| normalize(&p))
}

/// What the script set up (the `READY` reply).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Setup {
    pub ts: f64,
    /// 0-based actuator indices driven by the controller
    pub inputs: Vec<usize>,
    pub input_names: Vec<String>,
    pub outputs: Vec<String>,
    /// initial state requested by the script (empty = the model's qpos0 / zero velocity)
    pub qpos0: Vec<f64>,
    pub qvel0: Vec<f64>,
}

impl Setup {
    pub fn parse(line: &str) -> Result<Setup, String> {
        let body = line.strip_prefix("READY ").ok_or_else(|| reply_error(line))?;
        let mut s = Setup::default();
        let nums = |v: &str| -> Result<Vec<f64>, String> {
            v.split(',').filter(|x| !x.is_empty()).map(|x| parse_f64(x)).collect()
        };
        let names = |v: &str| v.split(';').filter(|x| !x.is_empty()).map(String::from).collect::<Vec<_>>();
        for kv in body.split('\t') {
            let (k, v) = kv.split_once('=').unwrap_or((kv, ""));
            match k {
                "Ts" => s.ts = parse_f64(v)?,
                "inputs" => s.inputs = v.split(',').filter(|x| !x.is_empty())
                    .map(|x| x.parse::<usize>().map_err(|e| e.to_string())).collect::<Result<_, _>>()?,
                "input_names" => s.input_names = names(v),
                "outputs" => s.outputs = names(v),
                "qpos0" => s.qpos0 = nums(v)?,
                "qvel0" => s.qvel0 = nums(v)?,
                _ => {}
            }
        }
        Ok(s)
    }
}

fn parse_f64(s: &str) -> Result<f64, String> {
    s.trim().parse::<f64>().map_err(|_| format!("bad number '{s}' from Julia"))
}

/// The error text of an `ERR …` reply (or the unexpected line itself).
fn reply_error(line: &str) -> String {
    match line.strip_prefix("ERR ") {
        Some(m) => m.replace("\\n", "\n"),
        None => format!("unexpected reply from Julia: {line}"),
    }
}

/// What the app's block diagram feeds the controller at one sample.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Signals {
    /// the references r₁…rₙ (`references()` in the script)
    pub refs: Vec<f64>,
    /// output disturbances: (output, 1-based, value added to it before the controller sees y)
    pub dist: Vec<(usize, f64)>,
}

/// A SETUP reply tagged with its slot: ("pid", "READY …") from "READY@pid …".
fn split_setup_reply(line: &str) -> Option<(String, String)> {
    for head in ["READY@", "ERR@"] {
        if let Some(rest) = line.strip_prefix(head) {
            let (slot, body) = rest.split_once(' ').unwrap_or((rest, ""));
            return Some((slot.to_string(), format!("{} {body}", &head[..head.len() - 1])));
        }
    }
    None
}

fn nums_str(v: &[f64]) -> String {
    v.iter().map(|x| if x.is_finite() { format!("{x:e}") } else { format!("{x}") }).collect::<Vec<_>>().join(" ")
}

/// A running Julia controller server.
pub struct Julia {
    child: Child,
    stdin: ChildStdin,
    rx: Receiver<String>,
    console: Arc<Mutex<Vec<String>>>,
    /// it did not answer in time and was stopped
    gave_up: bool,
    /// the HELLO line once Julia is up (package and MuJoCo versions)
    pub hello: Option<String>,
    /// SETUP replies that arrived while waiting for another reply, by slot
    setup_replies: std::collections::HashMap<String, String>,
}

impl Julia {
    /// Start Julia (returns at once; poll [`Julia::poll_hello`] until it is up — loading the
    /// packages takes a few seconds, the first time much longer).
    pub fn spawn(cfg: &JuliaConfig) -> Result<Julia, String> {
        let mut cmd = command(cfg, Some(&cfg.project));
        cmd.arg("-e").arg("using KinetusLab; KinetusLab.serve()");
        cmd.stdin(Stdio::piped()).stdout(Stdio::piped()).stderr(Stdio::piped());
        let mut child = cmd.spawn().map_err(|e| format!("could not start '{}': {e}. Is Julia installed and on PATH? \
                                                       Set the Julia executable in the tab's settings.", cfg.julia))?;
        let stdin = child.stdin.take().ok_or("no stdin")?;
        let stdout = child.stdout.take().ok_or("no stdout")?;
        let stderr = child.stderr.take().ok_or("no stderr")?;
        let (tx, rx) = mpsc::channel();
        std::thread::spawn(move || {
            for line in BufReader::new(stdout).lines().map_while(Result::ok) {
                if tx.send(line).is_err() {
                    break;
                }
            }
        });
        let console = Arc::new(Mutex::new(Vec::new()));
        let c2 = console.clone();
        std::thread::spawn(move || {
            for line in BufReader::new(stderr).lines().map_while(Result::ok) {
                if let Ok(mut c) = c2.lock() {
                    c.push(line);
                }
            }
        });
        Ok(Julia { child, stdin, rx, console, gave_up: false, hello: None, setup_replies: Default::default() })
    }

    /// Non-blocking: Ok(true) once Julia has said HELLO, Err if it exited.
    pub fn poll_hello(&mut self) -> Result<bool, String> {
        if self.hello.is_some() {
            return Ok(true);
        }
        match self.rx.try_recv() {
            Ok(l) if l.starts_with("HELLO ") => {
                self.hello = Some(l[6..].to_string());
                Ok(true)
            }
            Ok(l) => Err(format!("unexpected output from Julia: {l}")),
            Err(TryRecvError::Empty) => Ok(false),
            Err(TryRecvError::Disconnected) => Err(self.exit_message()),
        }
    }

    fn exit_message(&mut self) -> String {
        let code = self.child.wait().ok().and_then(|s| s.code());
        let tail: Vec<String> = self.console.lock().map(|c| c.iter().rev().take(12).rev().cloned().collect()).unwrap_or_default();
        format!("Julia exited (code {}).\n{}", code.map(|c| c.to_string()).unwrap_or("?".into()), tail.join("\n"))
    }

    pub fn send(&mut self, line: &str) -> Result<(), String> {
        writeln!(self.stdin, "{line}").and_then(|_| self.stdin.flush()).map_err(|e| format!("Julia is not running ({e})"))
    }

    /// Non-blocking read of one reply line.
    pub fn try_reply(&mut self) -> Result<Option<String>, String> {
        if self.gave_up {
            return Err(self.exit_message());
        }
        match self.rx.try_recv() {
            Ok(l) => Ok(Some(l)),
            Err(TryRecvError::Empty) => Ok(None),
            Err(TryRecvError::Disconnected) => Err(self.exit_message()),
        }
    }

    /// Blocking read of the reply to a STEP/RESET/PING (a SETUP reply of any slot that arrives
    /// first is kept for [`Julia::poll_setup`]).
    pub fn reply(&mut self, timeout: Duration) -> Result<String, String> {
        loop {
            let l = match self.rx.recv_timeout(timeout) {
                Ok(l) => l,
                Err(RecvTimeoutError::Timeout) => {
                    // its late answer would be read as the answer to the next question: this Julia is stopped
                    self.gave_up = true;
                    kill_tree(&mut self.child);
                    return Err(format!("Julia did not answer within {:.0} s", timeout.as_secs_f64()));
                }
                Err(RecvTimeoutError::Disconnected) => return Err(self.exit_message()),
            };
            match split_setup_reply(&l) {
                Some((slot, body)) => {
                    self.setup_replies.insert(slot, body);
                }
                None => return Ok(l),
            }
        }
    }

    /// Load the model and script into `slot`; `ts` is the app's sampling time (it wins over the
    /// script's). The READY/ERR reply arrives later (see [`Julia::poll_setup`]).
    pub fn begin_setup(&mut self, slot: &str, xml: &Path, script: &Path, ts: Option<f64>) -> Result<(), String> {
        self.setup_replies.remove(slot);
        let ts = ts.map(|t| format!("\tTs={t:e}")).unwrap_or_default();
        self.send(&format!("SETUP@{slot} {}\t{}{ts}", xml.display(), script.display()))
    }

    /// Non-blocking: the reply to `slot`'s SETUP once it is there ("READY …" or "ERR …").
    pub fn poll_setup(&mut self, slot: &str) -> Result<Option<String>, String> {
        loop {
            if let Some(r) = self.setup_replies.remove(slot) {
                return Ok(Some(r));
            }
            match self.rx.try_recv() {
                Ok(l) => match split_setup_reply(&l) {
                    Some((s, body)) => {
                        self.setup_replies.insert(s, body);
                    }
                    None => return Err(format!("unexpected reply from Julia: {l}")),
                },
                Err(TryRecvError::Empty) => return Ok(None),
                Err(TryRecvError::Disconnected) => return Err(self.exit_message()),
            }
        }
    }

    /// One controller sample of `slot`: returns (u for the plant's inputs, y = the plant's outputs as
    /// the controller saw them). `signals`: the block diagram's references and output disturbances.
    #[allow(clippy::too_many_arguments)]
    pub fn step(&mut self, slot: &str, t: f64, qpos: &[f64], qvel: &[f64], act: &[f64], signals: Option<&Signals>,
                timeout: Duration) -> Result<(Vec<f64>, Vec<f64>), String> {
        let sig = signals.map(|s| {
            let dist: Vec<f64> = s.dist.iter().flat_map(|&(k, v)| [k as f64, v]).collect();
            format!(" | {} | {}", nums_str(&s.refs), nums_str(&dist))
        }).unwrap_or_default();
        self.send(&format!("STEP@{slot} {t:e} {} | {} | {}{sig}", nums_str(qpos), nums_str(qvel), nums_str(act)))?;
        let line = self.reply(timeout)?;
        let body = line.strip_prefix("U ").ok_or_else(|| reply_error(&line))?;
        let (u, y) = body.split_once('|').unwrap_or((body, ""));
        let p = |s: &str| s.split_whitespace().map(parse_f64).collect::<Result<Vec<_>, _>>();
        Ok((p(u)?, p(y)?))
    }

    /// Reset `slot`'s controller state (integrators, modes) before a new run.
    pub fn reset(&mut self, slot: &str, timeout: Duration) -> Result<(), String> {
        self.send(&format!("RESET@{slot}"))?;
        let l = self.reply(timeout)?;
        if l == "OK" { Ok(()) } else { Err(reply_error(&l)) }
    }

    /// Everything Julia printed (stderr) since the last call.
    pub fn take_console(&self) -> Vec<String> {
        self.console.lock().map(|mut c| std::mem::take(&mut *c)).unwrap_or_default()
    }
}

impl Drop for Julia {
    fn drop(&mut self) {
        let _ = self.send("QUIT");
        // give it a moment to exit cleanly, then make sure it is gone
        for _ in 0..20 {
            if matches!(self.child.try_wait(), Ok(Some(_))) {
                return;
            }
            std::thread::sleep(Duration::from_millis(10));
        }
        kill_tree(&mut self.child);
        let _ = self.child.wait();
    }
}

/// Parse an `ERR` line (exposed for the GUI).
pub fn error_text(line: &str) -> String {
    reply_error(line)
}
