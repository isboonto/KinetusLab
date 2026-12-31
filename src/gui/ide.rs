//! Julia Editor: KinetusLab's MATLAB-style Julia IDE (its own program, `julia_editor.exe`).
//!
//! * left: the current folder and the workspace (the variables Julia holds);
//! * centre: the editor (tabs, `##` sections) above the Command Window (Julia's own REPL in a terminal, `ide_term`);
//! * two modes: ✎ Edit, and 📓 Pluto notebook (a Pluto server; notebooks open in the browser).
//!
//! `assets/julia_ide_server.jl` runs beside the REPL: over a local socket it puts ▶ Run's code at the prompt,
//! says when a command starts and ends, and sends the workspace. Julia drives the KinetusLab app through
//! KinetusLab.jl's `connect_lab()` (see `crate::link`).

use std::collections::VecDeque;
use std::io::{BufRead, BufReader, Read, Write};
use std::path::{Path, PathBuf};
use std::process::{Child, Stdio};
use std::sync::mpsc::{self, Receiver, TryRecvError};
use std::time::{Duration, Instant};

use eframe::egui::{self, Color32, RichText, Ui, vec2};

use super::ide_term::{self, Ev, Session, TermView};
use super::jl_syntax;
use super::theme::{self, pal};
use crate::julia::{self as jl, JuliaConfig};

const SERVER: &str = include_str!("../../assets/julia_ide_server.jl");
const DEBUGGER: &str = include_str!("../../assets/julia_ide_debug.jl");
const EXAMPLES: [(&str, &str); 4] = [
    ("01_pid_with_the_app.jl", include_str!("../../assets/ide_examples/01_pid_with_the_app.jl")),
    ("02_lqr_cartpole.jl", include_str!("../../assets/ide_examples/02_lqr_cartpole.jl")),
    // Makie figures (GLMakie windows, CairoMakie PDF): the same file as KinetusLab.jl's examples/06_plots.jl
    ("06_plots.jl", include_str!("../../../KinetusLab.jl/examples/06_plots.jl")),
    // identification (multisine, PRBS, frf) and parameter / noise / delay studies, CSV export
    ("07_identification.jl", include_str!("../../../KinetusLab.jl/examples/07_identification.jl")),
];
const PLUTO_HEADER: &str = "### A Pluto.jl notebook ###";

/// Escape code so it fits on one protocol line (read back with Julia's `unescape_string`).
fn escape(code: &str) -> String {
    code.replace('\r', "").replace('\\', "\\\\").replace('\n', "\\n").replace('\t', "\\t")
}

/// A Julia string literal.
fn jl_str(s: &str) -> String {
    format!("\"{}\"", s.replace('\\', "\\\\").replace('"', "\\\"").replace('$', "\\$"))
}

fn plain(p: &Path) -> String {
    let s = p.display().to_string();
    s.strip_prefix(r"\\?\").unwrap_or(&s).to_string()
}

// ---------------------------------------------------------------------------
// Editor documents, workspace, Pluto
// ---------------------------------------------------------------------------

struct Doc {
    path: Option<PathBuf>,
    text: String,
    saved: String,
    /// the file has Windows line ends (\r\n): it is written with them again
    crlf: bool,
    untitled: usize,
    /// cursor / selection (character indices)
    cursor: Option<(usize, usize)>,
    /// breakpoints (red dots): lines from 1, in order
    dots: Vec<usize>,
}

/// What the debugger can do while it is paused, as the keys its prompt understands
/// (`julia_ide_debug.jl`).
#[derive(Clone, Copy)]
enum Step { Continue, Over, In, Out, Quit }

impl Step {
    fn keys(self) -> &'static [u8] {
        match self {
            Step::Continue => b"\x1b[15~",
            Step::Over => b"\x1b[21~",
            Step::In => b"\x1b[23~",
            Step::Out => b"\x1b[23;2~",
            Step::Quit => b"\x1b[15;2~",
        }
    }
}

/// Lines a breakpoint can stop at: the first from `line` on with code of its own.
fn code_line(text: &str, line: usize) -> Option<usize> {
    let code = |l: &str| !matches!(l.trim(), "" | "end" | "else" | "end)" | ")" | "]") && !l.trim_start().starts_with('#');
    text.split('\n').enumerate().skip(line.saturating_sub(1)).find(|(_, l)| code(l)).map(|(i, _)| i + 1)
}

/// The breakpoints after an edit: those below it move with their lines.
fn moved_dots(old: &str, new: &str, dots: &[usize]) -> Vec<usize> {
    let (a, b): (Vec<&str>, Vec<&str>) = (old.split('\n').collect(), new.split('\n').collect());
    let top = a.iter().zip(&b).take_while(|(x, y)| x == y).count();
    let end = a.iter().rev().zip(b.iter().rev()).take(a.len().min(b.len()) - top).take_while(|(x, y)| x == y).count();
    let mut v: Vec<usize> = dots.iter().filter_map(|&n| {
        if n <= top {
            Some(n)
        } else if n > a.len() - end {
            Some(n + b.len() - a.len())
        } else {
            // in the edited lines: it stays while its line does
            (n <= b.len() - end).then_some(n)
        }
    }).collect();
    v.dedup();
    v
}

impl Doc {
    fn name(&self) -> String {
        match &self.path {
            Some(p) => p.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default(),
            None => format!("Untitled-{}", self.untitled),
        }
    }

    fn dirty(&self) -> bool {
        self.text != self.saved
    }

    /// The text as it is written to the file.
    fn for_disk(&self) -> String {
        if self.crlf { self.text.replace('\n', "\r\n") } else { self.text.clone() }
    }

    /// The text on disk when another program changed the file since it was read or saved here.
    fn changed_outside(&self) -> Option<String> {
        let t = std::fs::read_to_string(self.path.as_ref()?).ok()?.replace("\r\n", "\n");
        (t != self.saved.replace("\r\n", "\n")).then_some(t)
    }

    /// Take over a change made outside when there are no edits here to lose. True when it did.
    fn follow_disk(&mut self) -> bool {
        if self.dirty() {
            return false;
        }
        let Some(t) = self.changed_outside() else { return false };
        self.saved = t.clone();
        self.text = t;
        true
    }

    fn file_label(&self) -> String {
        self.path.as_deref().map(plain).unwrap_or_else(|| self.name())
    }
}

/// The editor's Find / Replace bar (Ctrl+F, Ctrl+H).
#[derive(Default)]
struct Find {
    open: bool,
    replace: bool,
    query: String,
    with: String,
    case: bool,
    word: bool,
    /// the current match (index into the matches)
    cur: Option<usize>,
    /// the query the current match was found for
    last: String,
    /// give the Find field the keyboard focus
    focus: bool,
}

/// The character ranges where `q` occurs in `text` (`case`: match case; `word`: whole words only).
/// The first match at or after `from`; after the last one, the first of the text.
fn next_match(hits: &[(usize, usize)], from: usize) -> Option<usize> {
    (!hits.is_empty()).then(|| hits.iter().position(|h| h.0 >= from).unwrap_or(0))
}

fn find_matches(text: &str, q: &str, case: bool, word: bool) -> Vec<(usize, usize)> {
    if q.is_empty() {
        return vec![];
    }
    let norm = |c: char| if case { c } else { c.to_lowercase().next().unwrap_or(c) };
    let t: Vec<char> = text.chars().map(norm).collect();
    let p: Vec<char> = q.chars().map(norm).collect();
    let is_w = |c: char| c.is_alphanumeric() || c == '_';
    let mut out = vec![];
    let mut i = 0;
    while i + p.len() <= t.len() {
        let end = i + p.len();
        if t[i..end] == p[..] && (!word || ((i == 0 || !is_w(t[i - 1])) && (end == t.len() || !is_w(t[end])))) {
            out.push((i, end));
            i = end;
        } else {
            i += 1;
        }
    }
    out
}

/// The byte offset of character `ch` in `text`.
fn byte_of(text: &str, ch: usize) -> usize {
    text.char_indices().nth(ch).map_or(text.len(), |(b, _)| b)
}

/// A variable in the variable viewer: a table (vectors and matrices) or its printed text.
/// One axis of the current Makie figure in the Edit figure window.
#[derive(Clone, Debug, PartialEq)]
struct FigAxis {
    title: String,
    xlabel: String,
    ylabel: String,
    x: [f64; 2],
    y: [f64; 2],
    xfix: bool,
    yfix: bool,
    grid: bool,
    /// the first line's width (0: no line); changed: every line of the axis
    lw: f64,
}

/// Figure ▸ Edit figure…: the current figure's size, legend place and axes, as Julia sent them
/// (a FIG line), and as edited.
#[derive(Clone, Debug, PartialEq)]
struct FigEdit {
    w: f64,
    h: f64,
    /// "none" (no legend), "hidden", or "<halign>/<valign>" (right/top …)
    legend: String,
    axes: Vec<FigAxis>,
    /// as Julia sent it (Apply sends only the line width when changed)
    sent: Option<Box<FigEdit>>,
}

impl FigEdit {
    fn parse(rest: &str) -> Option<FigEdit> {
        let mut parts = rest.split('\x02');
        let head: Vec<&str> = parts.next()?.split('\x03').collect();
        let num = |s: &str| s.trim().parse::<f64>().unwrap_or(0.0);
        let mut f = FigEdit { w: num(head.first()?), h: num(head.get(1)?), legend: head.get(2)?.to_string(), axes: vec![], sent: None };
        for a in parts {
            let v: Vec<&str> = a.split('\x03').collect();
            if v.len() < 11 {
                continue;
            }
            f.axes.push(FigAxis { title: v[0].into(), xlabel: v[1].into(), ylabel: v[2].into(), x: [num(v[3]), num(v[4])],
                                  y: [num(v[5]), num(v[6])], xfix: v[7] == "true", yfix: v[8] == "true", grid: v[9] == "true", lw: num(v[10]) });
        }
        f.sent = Some(Box::new(f.clone()));
        Some(f)
    }

    /// The Julia call that applies the window to the figure.
    fn apply_code(&self) -> String {
        use crate::plotfig::jl_str;
        let lim = |on: bool, l: [f64; 2]| if on && l[1] > l[0] { format!("({:?}, {:?})", l[0], l[1]) } else { "nothing".into() };
        let old = self.sent.as_deref();
        let axes: Vec<String> = self.axes.iter().enumerate().map(|(k, a)| {
            let lw = if old.and_then(|o| o.axes.get(k)).is_some_and(|o| o.lw == a.lw) { 0.0 } else { a.lw };
            format!("({}, {}, {}, {}, {}, {}, {:?})", jl_str(&a.title), jl_str(&a.xlabel), jl_str(&a.ylabel),
                    lim(a.xfix, a.x), lim(a.yfix, a.y), a.grid, lw)
        }).collect();
        let legend = if old.is_some_and(|o| o.legend == self.legend) || self.legend == "none" { "keep" } else { self.legend.as_str() };
        format!("Main.JuliaLabServer.fig_apply(({}, {}), {}, [{}])", self.w.round(), self.h.round(), jl_str(legend), axes.join(", "))
    }
}

struct Viewer {
    name: String,
    typ: String,
    size: String,
    /// only the first rows/columns are shown
    cut: bool,
    rows: Vec<Vec<String>>,
    text: Vec<String>,
    open: bool,
}

struct Warm {
    step: usize,
    steps: usize,
    label: String,
    t0: Instant,
}

struct Var {
    name: String,
    typ: String,
    size: String,
    value: String,
}

/// A job for the Julia session.
struct Job {
    line: String,
}

#[derive(PartialEq)]
enum PlutoState {
    Off,
    Starting,
    Running,
}

struct Pluto {
    child: Option<Child>,
    rx: Option<Receiver<String>>,
    log: Vec<String>,
    url: Option<String>,
    state: PlutoState,
    /// notebooks to open once the server is up
    pending: Vec<PathBuf>,
}

impl Drop for Pluto {
    fn drop(&mut self) {
        if let Some(c) = &mut self.child {
            jl::kill_tree(c);
        }
    }
}

#[derive(Clone, Copy, PartialEq)]
enum Mode {
    Edit,
    Pluto,
}

// ---------------------------------------------------------------------------
// The IDE
// ---------------------------------------------------------------------------

struct Ide {
    cfg: JuliaConfig,
    session: Option<Session>,
    ready: bool,
    julia_version: String,
    queue: VecDeque<Job>,
    busy: Option<(u64, Instant)>,
    next_id: u64,
    /// the Command Window: Julia's REPL
    view: TermView,
    /// the terminal row where the last command started, when it ended with an error
    failed: Option<usize>,
    /// the terminal row where the last command started
    started: usize,
    /// where the debugger is paused: file and line
    paused: Option<(String, usize)>,
    /// scroll to it in the next frame
    paused_show: bool,
    /// the red dots Julia has
    dots_sent: String,
    /// ■ Stop sent Ctrl+C then; true: restart Julia when the code has not stopped a few seconds later
    stopping: Option<(Instant, bool)>,
    workspace: Vec<Var>,
    docs: Vec<Doc>,
    cur: usize,
    untitled: usize,
    folder: PathBuf,
    entries: Vec<(String, bool)>,
    listed: Option<Instant>,
    mode: Mode,
    pluto: Pluto,
    status: String,
    confirm_close: Option<usize>,
    /// a file to save that another program changed since it was read: ask before writing over it
    outside: Option<usize>,
    /// when the shown file was last compared with the disk
    disk_seen: std::time::Instant,
    /// closing with unsaved files: ask first (true: because KinetusLab closed)
    quit_ask: Option<bool>,
    /// the close is decided: let it through
    quitting: bool,
    /// Figure ▸ Edit figure…: the window's content once Julia has sent the figure's settings
    fig: Option<FigEdit>,
    /// waiting for them (a screenshot test waits too)
    fig_wait: bool,
    /// test hook MUJOCO_LAB_IDE_FIG=edit | save:<file>: done once the test code has run
    fig_hook: Option<String>,
    show_settings: bool,
    /// the interface size last saved (setting "ide_zoom")
    saved_zoom: f32,
    show_help: bool,
    show_about: bool,
    /// Help ▸ Updates…
    updates: super::updates::Updates,
    show_keys: bool,
    cfg_edit: JuliaConfig,
    ctx: egui::Context,
    /// screenshot test: MUJOCO_LAB_SCREENSHOT=<file> saves the window once Julia is idle, then exits
    shot: Option<(PathBuf, u32, bool)>,
    /// MUJOCO_LAB_IDE_RUN=<code>: run once Julia is ready (testing; also `julia_lab --run file`)
    test_code: Option<String>,
    /// the start-up warm-up (loading KinetusLab and the plot packages): its job id once sent, the step
    /// (i of n, label) and when it began
    warm: Option<Warm>,
    /// Julia is precompiling packages during the current job: how many are done so far
    precompiling: Option<usize>,
    /// the editor's Find / Replace bar
    find: Find,
    /// scroll to and select the current match this frame
    find_jump: bool,
    /// the editor / command-window divider while we place it: (the height it was placed in, the panel size
    /// that gave). None once the user drags it: their size stays for this run; nothing is saved, so every
    /// start begins at 3/4 editor : 1/4 Command Window
    split_auto: Option<(f32, f32)>,
    view_hook_done: bool,
    /// variables open in the variable viewer
    viewers: Vec<Viewer>,
    /// File ▸ Recent (most recent first)
    recent: Vec<PathBuf>,
    /// the open files and the current tab, as last saved in the settings
    last_tabs: String,
    /// commands from KinetusLab (open / run / stop a script), see `ide_link`
    link: Option<super::ide_link::IdeServer>,
    /// the splash screen shown while Julia starts: since when, the window size after it, and
    /// whether it stays (MUJOCO_LAB_IDE_SPLASH=hold, screenshots)
    splash: Option<Splash>,
    /// when Julia Editor started KinetusLab, and the window to show once it listens
    app_start: Option<Instant>,
    app_pending: Option<String>,
    /// the programs' icons (toolbar and Apps menu), as `PROGRAMS`
    icons: Vec<Option<egui::TextureHandle>>,
}

/// Julia Editor's splash and the window size after it.
struct Splash {
    sp: super::splash::Splash,
    size: [f32; 2],
}

/// The programs Julia Editor opens (toolbar and Apps menu): name for `SHOW`, label, tooltip, icon.
const PROGRAMS: [(&str, &str, &str, super::Icon); 4] = [
    ("main", "KinetusLab", "KinetusLab, the main window: build and simulate the model from MuJoCo and Control \
      blocks (Julia drives it with connect_lab())", super::Icon::KinetusLab),
    ("analysis", "Analysis", "KinetusLab's Analysis window: 3-D view, step and frequency response, linearisation \
      and control pages", super::Icon::Analysis),
    ("editor", "Model Editor", "Write or load an MJCF model, in its own window", super::Icon::Editor),
    ("scopes", "Scopes", "The model's Scopes in their own window", super::Icon::Scopes),
];

/// The main-window pages the Apps menu opens directly.
const PAGES: [(&str, &str); 4] = [
    ("time", "Response"),
    ("freq", "Frequency response"),
    ("linear", "Linearisation"),
    ("julia", "Control (Julia): plots of connect_lab runs"),
];

fn default_folder() -> PathBuf {
    let docs = std::env::var_os("USERPROFILE").map(|h| PathBuf::from(h).join("Documents")).unwrap_or_else(std::env::temp_dir);
    crate::app_folder(&docs, false)
}

pub(crate) fn open_url(url: &str) -> Result<(), String> {
    // testing: print the address instead of opening a browser
    if std::env::var_os("MUJOCO_LAB_NO_BROWSER").is_some() {
        eprintln!("OPEN {url}");
        return Ok(());
    }
    #[cfg(windows)]
    let r = std::process::Command::new("rundll32").args(["url.dll,FileProtocolHandler", url]).spawn();
    #[cfg(not(windows))]
    let r = std::process::Command::new("xdg-open").arg(url).spawn();
    r.map(|_| ()).map_err(|e| e.to_string())
}

fn url_encode(s: &str) -> String {
    s.bytes().map(|b| match b {
        b'A'..=b'Z' | b'a'..=b'z' | b'0'..=b'9' | b'-' | b'_' | b'.' | b'~' => (b as char).to_string(),
        _ => format!("%{b:02X}"),
    }).collect()
}

fn is_notebook(p: &Path) -> bool {
    p.extension().is_some_and(|e| e == "jl")
        && std::fs::File::open(p).ok().and_then(|f| BufReader::new(f).lines().next()?.ok())
            .is_some_and(|l| l.trim_start_matches('\u{feff}').starts_with(PLUTO_HEADER))
}

/// Pseudo-random v4 UUIDs for the cells of a new notebook.
fn uuids(n: usize) -> Vec<String> {
    use std::hash::{BuildHasher, Hasher};
    let seed = std::time::SystemTime::now().duration_since(std::time::UNIX_EPOCH).map(|d| d.as_nanos()).unwrap_or(0);
    (0..n).map(|i| {
        let mut words = [0u64; 2];
        for (k, w) in words.iter_mut().enumerate() {
            let mut h = std::collections::hash_map::RandomState::new().build_hasher();
            h.write_u128(seed);
            h.write_usize(i * 2 + k);
            *w = h.finish();
        }
        let b: Vec<u8> = words.iter().flat_map(|w| w.to_le_bytes()).collect();
        let hex: String = b.iter().enumerate().map(|(j, x)| match j {
            6 => format!("{:02x}", (x & 0x0f) | 0x40),
            8 => format!("{:02x}", (x & 0x3f) | 0x80),
            _ => format!("{x:02x}"),
        }).collect();
        format!("{}-{}-{}-{}-{}", &hex[0..8], &hex[8..12], &hex[12..16], &hex[16..20], &hex[20..32])
    }).collect()
}

/// A new Pluto notebook that uses KinetusLab.jl's environment and drives KinetusLab.
fn notebook_template(project: &str) -> String {
    let cells: Vec<(bool, String)> = vec![
        (false, "md\"\"\"\n# KinetusLab notebook\nStart KinetusLab first. Change a value and every cell that uses it runs again —\ntry another `kp` and watch the app.\n\"\"\"".into()),
        (true, format!("begin\n\timport Pkg\n\t# KinetusLab.jl's environment (this turns Pluto's own package manager off)\n\tPkg.activate({})\n\tusing KinetusLab\nend", jl_str(project))),
        (true, "lab = connect_lab()".into()),
        (true, "m = lab_model(lab)".into()),
        (true, "kp = 100".into()),
        (true, "r = animate!(lab, Plant(m), PID(kp = kp, ki = 150, kd = 8, r = 0.1, Ts = 0.001); T = 5, Ts = 0.001)".into()),
        (true, "overshoot = (maximum(r.y[:, 1]) - r.y[end, 1]) / r.y[end, 1]".into()),
    ];
    let ids = uuids(cells.len());
    let mut s = format!("{PLUTO_HEADER}\n# v0.20.4\n\nusing Markdown\nusing InteractiveUtils\n\n");
    for (id, (_, code)) in ids.iter().zip(&cells) {
        s += &format!("# ╔═╡ {id}\n{code}\n\n");
    }
    s += "# ╔═╡ Cell order:\n";
    for (id, (shown, _)) in ids.iter().zip(&cells) {
        s += &format!("# {}{id}\n", if *shown { "╠═" } else { "╟─" });
    }
    s
}

impl Ide {
    fn new(cc: &eframe::CreationContext<'_>, splash: Option<([f32; 2], bool)>) -> Ide {
        super::setup_fonts(&cc.egui_ctx);
        let t = std::env::var("MUJOCO_LAB_THEME").ok().and_then(|t| theme::Theme::from_key(&t))
            .or_else(super::load_theme).unwrap_or(theme::Theme::Light);
        theme::apply(&cc.egui_ctx, t);
        // font size and interface size (View ▸ Font size; also Ctrl + / Ctrl − / Ctrl 0)
        let settings = super::read_settings();
        jl_syntax::set_code_size(settings.get("ide_code_size").and_then(|v| v.as_f64()).map(|v| v as f32)
            .unwrap_or(jl_syntax::DEFAULT_CODE_SIZE));
        let zoom = std::env::var("MUJOCO_LAB_IDE_ZOOM").ok().and_then(|v| v.parse::<f32>().ok())
            .or_else(|| settings.get("ide_zoom").and_then(|v| v.as_f64()).map(|v| v as f32)).unwrap_or(1.0).clamp(0.6, 2.5);
        if let Some(fs) = std::env::var("MUJOCO_LAB_IDE_FONT").ok().and_then(|v| v.parse::<f32>().ok()) {
            jl_syntax::set_code_size(fs);
        }
        // the code font (View ▸ Font size ▸ Code font): a name or a font file; MUJOCO_LAB_IDE_CODE_FONT for tests
        if let Some(f) = std::env::var("MUJOCO_LAB_IDE_CODE_FONT").ok()
            .or_else(|| settings.get("ide_code_font").and_then(|v| v.as_str()).map(String::from)) {
            choose_code_font(&cc.egui_ctx, &f, false);
        }
        cc.egui_ctx.set_zoom_factor(zoom);
        let cfg = super::read_settings().get("julia").and_then(|v| serde_json::from_value(v.clone()).ok())
            .filter(|c: &JuliaConfig| !c.project.is_empty()).unwrap_or_else(JuliaConfig::detect);
        let folder = std::env::var_os("MUJOCO_LAB_IDE_FOLDER").map(PathBuf::from)
            .or_else(|| super::read_settings().get("ide_folder")?.as_str().map(PathBuf::from))
            .filter(|p| p.is_dir()).unwrap_or_else(|| {
                let d = default_folder();
                let fresh = !d.exists();
                let _ = std::fs::create_dir_all(&d);
                if fresh {
                    for (name, text) in EXAMPLES {
                        let _ = std::fs::write(d.join(name), text);
                    }
                }
                d
            });
        let shot = std::env::var_os("MUJOCO_LAB_SCREENSHOT").map(|p| (PathBuf::from(p), 0, false));
        let mut ide = Ide {
            cfg_edit: cfg.clone(),
            cfg,
            session: None,
            ready: false,
            julia_version: String::new(),
            queue: VecDeque::new(),
            busy: None,
            next_id: 1,
            view: TermView::new(),
            failed: None,
            started: 0,
            stopping: None,
            paused: None,
            paused_show: false,
            dots_sent: String::new(),
            workspace: vec![],
            docs: vec![],
            cur: 0,
            untitled: 0,
            folder,
            entries: vec![],
            listed: None,
            mode: if std::env::var("MUJOCO_LAB_IDE_MODE").as_deref() == Ok("pluto") { Mode::Pluto } else { Mode::Edit },
            pluto: Pluto { child: None, rx: None, log: vec![], url: None, state: PlutoState::Off, pending: vec![] },
            status: "Starting Julia…".into(),
            confirm_close: None,
            outside: None,
            disk_seen: std::time::Instant::now(),
            quit_ask: None,
            quitting: false,
            fig: None,
            fig_wait: false,
            fig_hook: std::env::var("MUJOCO_LAB_IDE_FIG").ok(),
            show_settings: false,
            saved_zoom: zoom,
            show_help: std::env::var_os("MUJOCO_LAB_IDE_HELP").is_some(),
            show_about: std::env::var_os("MUJOCO_LAB_ABOUT").is_some(),
            updates: super::updates::Updates::new(crate::update::Part::Editor),
            show_keys: false,
            ctx: cc.egui_ctx.clone(),
            shot,
            test_code: std::env::var("MUJOCO_LAB_IDE_RUN").ok(),
            warm: None,
            precompiling: None,
            find: Find::default(),
            find_jump: false,
            split_auto: Some((0.0, 0.0)),
            view_hook_done: false,
            viewers: vec![],
            recent: super::read_settings().get("ide_recent").and_then(|v| serde_json::from_value(v.clone()).ok()).unwrap_or_default(),
            last_tabs: String::new(),
            link: {
                let ctx = cc.egui_ctx.clone();
                super::ide_link::IdeServer::start(move || ctx.request_repaint()).ok()
            },
            splash: splash.map(|(size, hold)| Splash {
                sp: super::splash::Splash::new(&cc.egui_ctx, &super::splash::JULIA_LAB, super::Icon::JuliaLab, hold),
                size,
            }),
            app_start: None,
            app_pending: None,
            icons: PROGRAMS.iter().map(|p| super::icon_texture(&cc.egui_ctx, p.3)).collect(),
        };
        // `julia_editor [--run] file.jl` opens the file (and runs it once Julia is ready)
        let (run_arg, arg) = args();
        match arg {
            Some(p) => {
                ide.open_file(&p);
                if run_arg {
                    ide.test_code = Some("F5".into());
                }
            }
            // the files open last time (not in tests), else the first example
            // (MUJOCO_LAB_IDE_RESTORE=1: also in a screenshot test)
            None if (ide.shot.is_none() || std::env::var_os("MUJOCO_LAB_IDE_RESTORE").is_some())
                && ide.test_code.is_none() && ide.restore_tabs() => {}
            None => {
                let ex = ide.folder.join(EXAMPLES[0].0);
                if ex.is_file() { ide.open_file(&ex) } else { ide.new_doc(String::new()) }
            }
        }
        if std::env::var("MUJOCO_LAB_IDE_MODE").as_deref() == Ok("pluto") {
            ide.mode = Mode::Pluto;
        }
        // test hooks: MUJOCO_LAB_IDE_FIND=<text> opens the Find bar with it (…|<replacement> also Replace)
        if let Ok(q) = std::env::var("MUJOCO_LAB_IDE_FIND") {
            let (q, w) = q.split_once('|').map_or((q.clone(), None), |(a, b)| (a.to_string(), Some(b.to_string())));
            ide.find = Find { open: true, replace: w.is_some(), query: q, with: w.unwrap_or_default(), ..Default::default() };
        }
        ide.start_julia();
        ide
    }

    // ----- Julia session -----

    fn start_julia(&mut self) {
        self.session = None;
        self.ready = false;
        self.busy = None;
        self.failed = None;
        self.stopping = None;
        self.paused = None;
        self.dots_sent.clear();
        self.queue.clear();
        self.workspace.clear();
        self.view.term.fresh();
        let script = std::env::temp_dir().join(format!("julia_lab_server_{}.jl", std::process::id()));
        let debugger = script.with_file_name(format!("julia_lab_server_{}_debug.jl", std::process::id()));
        if let Err(e) = std::fs::write(&script, SERVER).and_then(|_| std::fs::write(&debugger, DEBUGGER)) {
            self.view.term.note(&format!("Could not write the Julia server script: {e}"));
            return;
        }
        let base = jl::command(&self.cfg, Some(&self.cfg.project));
        let mut cmd = std::process::Command::new(base.get_program());
        cmd.args(base.get_args().filter(|a| *a != "--color=no")).args(["--color=yes", "--threads=1,1", "--banner=no", "-i"]).arg(&script);
        cmd.envs(base.get_envs().filter_map(|(k, v)| Some((k, v?)))).current_dir(&self.folder);
        // Julia Editor's own ↑ history (Ctrl+R searches it)
        cmd.env("JULIA_HISTORY", super::settings_dir().join("julia_history.jl"));
        let ctx = self.ctx.clone();
        match Session::start(&mut cmd, self.view.term.size(), move || ctx.request_repaint()) {
            Ok(s) => {
                self.session = Some(s);
                self.status = "Starting Julia…".into();
                // the server script loads KinetusLab (like a MATLAB toolbox on the path) before the first
                // prompt and the plot packages after it, on Julia's second thread (the status bar shows it)
                self.warm = Some(Warm { step: 0, steps: 0, label: "Starting Julia".into(), t0: Instant::now() });
                self.precompiling = None;
            }
            Err(e) => {
                self.view.term.note(&format!("Could not start Julia ('{}'): {e}. Set the Julia executable in Julia ▸ Settings.", self.cfg.julia));
                self.status = "Julia is not running".into();
            }
        }
    }

    /// The start-up warm-up and package precompiling as a progress bar in the status bar, with the
    /// time so far and what happens to code run meanwhile. False when there is nothing to show.
    fn progress_bar(&mut self, ui: &mut Ui) -> bool {
        if self.session.is_none() {
            self.warm = None;
            return false;
        }
        let waiting = if self.queue.iter().any(|j| ["PUT", "FILE", "PART"].iter().any(|c| j.line.starts_with(c))) {
            " · your code runs next"
        } else {
            ""
        };
        if let Some(n) = self.precompiling {
            let t = self.busy.map_or(0.0, |(_, t)| t.elapsed().as_secs_f32());
            ui.add(egui::Spinner::new());
            ui.label(RichText::new(format!("Julia is precompiling packages: {n} done · {t:.0} s{waiting}")).color(pal().warn))
                .on_hover_text("Julia compiles its packages once after an install or an update; this can take several minutes. \
                                Later starts are quick.");
            ui.ctx().request_repaint_after(Duration::from_millis(250));
            return true;
        }
        let Some(w) = &self.warm else { return false };
        let t = w.t0.elapsed().as_secs_f32();
        let (frac, text) = if w.steps == 0 {
            (0.02, format!("Starting Julia · {t:.0} s{waiting}"))
        } else if self.ready {
            // beside the status text: Julia can be used meanwhile
            ui.add(egui::Spinner::new());
            ui.label(RichText::new(format!("{} in the background ({} of {})", w.label, w.step, w.steps)).weak())
                .on_hover_text("The plot packages load while you work. Code that plots waits until they are there.");
            ui.ctx().request_repaint_after(Duration::from_millis(250));
            ui.separator();
            return false;
        } else {
            ((w.step as f32 - 0.5) / w.steps as f32, format!("{} ({} of {}) · {t:.0} s{waiting}", w.label, w.step, w.steps))
        };
        ui.add(egui::ProgressBar::new(frac.clamp(0.0, 1.0)).desired_width(380.0).text(text).animate(true))
            .on_hover_text("Julia starts and loads KinetusLab. You can type meanwhile: code you run waits until this is done.");
        ui.ctx().request_repaint_after(Duration::from_millis(250));
        true
    }

    fn restart_julia(&mut self) {
        self.start_julia();
    }

    /// Go on from where the debugger is paused.
    fn step(&mut self, what: Step) {
        if let (Some(s), Some(_)) = (&self.session, &self.paused) {
            s.keys(what.keys());
        }
    }

    /// Tell Julia about the red dots when they have changed.
    fn send_dots(&mut self) {
        if self.session.is_none() || !self.ready {
            return;
        }
        let all: Vec<String> = self.docs.iter().filter(|d| !d.dots.is_empty())
            .map(|d| format!("{}\x02{}", d.file_label(), d.dots.iter().map(|n| n.to_string()).collect::<Vec<_>>().join(","))).collect();
        let all = all.join("\x03");
        if all == self.dots_sent {
            return;
        }
        self.dots_sent = all.clone();
        let line = format!("BREAKS {{id}}\t{all}");
        match &self.session {
            Some(s) if self.paused.is_some() => { s.send(&line.replace("{id}", "0")); }
            _ => self.queue.push_back(Job { line }),
        }
    }

    /// F12 or a click in the margin: a red dot on or off at `line` of the file being edited.
    fn toggle_dot(&mut self, line: usize) {
        let Some(d) = self.docs.get_mut(self.cur) else { return };
        if let Some(k) = d.dots.iter().position(|&n| n == line) {
            d.dots.remove(k);
        } else if let Some(n) = code_line(&d.text, line) {
            if !d.dots.contains(&n) {
                d.dots.push(n);
                d.dots.sort_unstable();
                self.status = format!("Red dot at line {n}: Run pauses there");
            }
        }
        self.send_dots();
    }

    fn cursor_line(&self) -> usize {
        self.docs.get(self.cur).map_or(1, |d| 1 + d.text.chars().take(d.cursor.map_or(0, |c| c.0)).filter(|&c| c == '\n').count())
    }

    /// The debugger paused: show the line.
    fn show_paused(&mut self, file: &str, line: usize) {
        let same = |a: &str, b: &str| a.replace('\\', "/").eq_ignore_ascii_case(&b.replace('\\', "/"));
        if let Some(k) = self.docs.iter().position(|d| same(&d.file_label(), file)) {
            self.cur = k;
        } else if Path::new(file).is_file() {
            self.open_file(Path::new(file));
        }
        self.status = format!("Paused at {} line {line}", Path::new(file).file_name().unwrap_or_default().to_string_lossy());
        self.paused = Some((file.to_string(), line));
        self.paused_show = true;
    }

    /// ■ Stop: Ctrl+C in the terminal; the workspace stays. `or_restart`: Julia is restarted when the code
    /// does not stop within a few seconds.
    fn interrupt(&mut self, or_restart: bool) {
        if self.paused.is_some() {
            self.step(Step::Quit);
        } else if let Some(s) = &self.session {
            s.keys(&[3]);
            self.stopping = Some((Instant::now(), or_restart));
            self.status = "Stopping… (■ again restarts Julia)".into();
        }
    }

    fn poll_julia(&mut self) {
        let events: Vec<Ev> = self.session.as_ref().map(|s| s.rx.try_iter().collect()).unwrap_or_default();
        let mut exited = None;
        for ev in events {
            match ev {
                Ev::Text(b) => {
                    // Julia precompiling packages (first start after an install or an update): count them
                    if self.warm.is_some() || self.precompiling.is_some() {
                        let t = String::from_utf8_lossy(&b);
                        if t.contains("Precompiling") {
                            self.precompiling.get_or_insert(0);
                        }
                        if let Some(n) = &mut self.precompiling {
                            *n += t.matches('✓').count();
                        }
                    }
                    self.view.feed(&b);
                    let r = std::mem::take(&mut self.view.term.reply);
                    if let Some(s) = self.session.as_ref().filter(|_| !r.is_empty()) {
                        s.keys(&r);
                    }
                }
                Ev::Exit(c) => exited = Some(c),
                Ev::Ctrl(c) => {
                    let (head, rest) = c.split_once(' ').unwrap_or((&c, ""));
                    let ended = |ide: &mut Ide| {
                        if ide.paused.is_some() {
                            return; // the red dots or the viewer, while paused
                        }
                        ide.precompiling = None;
                        ide.busy = None;
                        if !ide.viewers.is_empty() {
                            ide.refresh_viewers();
                        }
                        ide.status = if rest.starts_with("err") || rest.ends_with(" err") || rest.contains(" err ") {
                            "Error (see the Command Window)".into()
                        } else {
                            "Ready".into()
                        };
                    };
                    match head {
                            "READY" => {
                                self.ready = true;
                                self.precompiling = None;
                                self.julia_version = rest.to_string();
                                let t = self.warm.as_ref().map_or(0.0, |w| w.t0.elapsed().as_secs_f32());
                                self.status = format!("Julia {rest} ready ({t:.1} s)");
                            }
                            "WARM" => {
                                self.warm = None;
                                self.precompiling = None;
                            }
                            // the code is at the prompt: press Enter
                            "SET" => if let Some(s) = &self.session {
                                s.keys(b"\r");
                            },
                            "BUSY" => {
                                self.failed = None;
                                self.started = self.view.term.screen_top() + self.view.term.cy;
                                self.busy.get_or_insert((0, Instant::now()));
                                self.status = "Busy…".into();
                            }
                            "PAUSE" => if let Some((l, f)) = rest.split_once('\t') {
                                self.show_paused(f, l.parse().unwrap_or(1));
                                if !self.viewers.is_empty() {
                                    self.refresh_viewers();
                                }
                            },
                            "RESUME" => {
                                self.paused = None;
                                self.status = "Busy…".into();
                            }
                            "IDLE" => {
                                self.paused = None;
                                self.stopping = None;
                                self.failed = rest.starts_with("err").then_some(self.started);
                                ended(self);
                                if let Some(m) = rest.strip_prefix("err ").filter(|m| !m.is_empty()) {
                                    self.status = format!("Error: {m}");
                                }
                            }
                            "FIG" => {
                                self.fig_wait = false;
                                if rest == "NONE" {
                                    self.status = "No figure yet: draw one first (using GLMakie, then for example lines(1:10) or plot(res))".into();
                                } else {
                                    self.fig = FigEdit::parse(rest);
                                }
                            }
                            "VIEW" => {
                                self.busy = None;
                                self.status = "Ready".into();
                                let mut it = rest.splitn(3, ' ');
                                let _id = it.next();
                                let kind = it.next().unwrap_or("");
                                let mut f = it.next().unwrap_or("").split('\x02');
                                let name = f.next().unwrap_or("").to_string();
                                let typ = f.next().unwrap_or("").to_string();
                                if let Some(v) = self.viewers.iter_mut().find(|v| v.name == name) {
                                    v.typ = typ;
                                    if kind == "TABLE" {
                                        v.size = f.next().unwrap_or("").to_string();
                                        v.cut = f.next() == Some("true");
                                        v.rows = f.map(|r| r.split('\x03').map(String::from).collect()).collect();
                                        v.text.clear();
                                    } else {
                                        v.size.clear();
                                        v.cut = false;
                                        v.rows.clear();
                                        v.text = f.map(String::from).collect();
                                    }
                                }
                            }
                            "PROG" => {
                                let mut it = rest.splitn(3, ' ');
                                let a = it.next().and_then(|v| v.parse().ok()).unwrap_or(0);
                                let b = it.next().and_then(|v| v.parse().ok()).unwrap_or(0);
                                if let Some(w) = &mut self.warm {
                                    (w.step, w.steps, w.label) = (a, b, it.next().unwrap_or("").to_string());
                                }
                            }
                            "DONE" => {
                                ended(self);
                                // "DONE <id> err <message>": the message in the status bar as well
                                if let Some((_, m)) = rest.split_once(" err ").filter(|(_, m)| !m.trim().is_empty()) {
                                    if self.paused.is_none() {
                                        self.status = format!("Error: {}", m.trim());
                                    }
                                }
                            }
                            "WS" => {
                                self.workspace = rest.split('\x02').filter(|e| !e.is_empty()).map(|e| {
                                    let f: Vec<&str> = e.split('\x03').collect();
                                    let g = |i: usize| f.get(i).copied().unwrap_or("").to_string();
                                    Var { name: g(0), typ: g(1), size: g(2), value: g(3) }
                                }).collect();
                                self.workspace.sort_by_key(|v| v.name.to_lowercase());
                            }
                            _ => {}
                    }
                }
            }
        }
        if let Some(code) = exited {
            self.session = None;
            self.ready = false;
            self.busy = None;
            self.warm = None;
            self.stopping = None;
            self.queue.clear();
            self.view.term.fresh();
            self.view.term.note(&format!("— Julia stopped (exit code {}). Press Enter to start it again.", code as i32));
            self.status = "Julia is not running".into();
        }
        if self.stopping.is_some_and(|(t, or)| or && t.elapsed() > Duration::from_secs(4)) {
            self.restart_julia();
        }
        self.send_dots(); // (also after a file with dots was closed, or saved under another name)
        // send the next job
        if self.ready && self.busy.is_none() {
            if let Some(job) = self.queue.pop_front() {
                let id = self.next_id;
                self.next_id += 1;
                let line = job.line.replacen("{id}", &id.to_string(), 1);
                if self.session.as_ref().is_some_and(|s| s.send(&line)) {
                    self.busy = Some((id, Instant::now()));
                    self.status = "Busy…".into();
                }
            }
        }
        // test hook: MUJOCO_LAB_IDE_VIEW=<name> opens that variable in the viewer once Julia is idle
        if self.ready && self.busy.is_none() && self.queue.is_empty() && self.test_code.is_none() && self.warm.is_none() {
            // MUJOCO_LAB_IDE_FIG=edit opens Edit figure, save:<file> exports the figure
            match self.fig_hook.take() {
                Some(h) if h == "edit" => self.edit_figure(),
                Some(h) => if let Some(f) = h.strip_prefix("save:") { self.export_figure(Some(PathBuf::from(f))) },
                None => {}
            }
            if let Some(n) = std::env::var("MUJOCO_LAB_IDE_VIEW").ok().filter(|_| !self.view_hook_done) {
                self.view_hook_done = true;
                self.open_viewer(&n);
            }
        }
        if self.ready && self.busy.is_none() && self.queue.is_empty() {
            if let Some(code) = self.test_code.take() {
                // "F5": run the open file like the ▶ Run button; "NOTEBOOK:<path>": a new notebook, opened in Pluto
                if code == "F5" {
                    // MUJOCO_LAB_IDE_DOTS=3,7: red dots at these lines first
                    for n in std::env::var("MUJOCO_LAB_IDE_DOTS").iter().flat_map(|v| v.split(',')).filter_map(|n| n.parse().ok()) {
                        self.toggle_dot(n);
                    }
                    self.run_file()
                } else if let Some(p) = code.strip_prefix("NOTEBOOK:") {
                    let _ = std::fs::write(p, notebook_template(&self.cfg.project));
                    self.listed = None;
                    self.open_notebook(PathBuf::from(p));
                } else {
                    self.submit(code)
                }
            }
        }
    }

    fn enqueue(&mut self, line: String) {
        if self.session.is_none() {
            self.status = "Julia is not running: press Enter in the Command Window, or Julia ▸ Restart".into();
            return;
        }
        self.send_dots();
        match &self.session {
            Some(s) if self.paused.is_some() && line.starts_with("VIEW") => { s.send(&line.replacen("{id}", "0", 1)); }
            _ => self.queue.push_back(Job { line }),
        }
        self.ctx.request_repaint();
    }

    /// Code for the julia> prompt, run as if typed there (a selection, a variable's name).
    fn submit(&mut self, code: String) {
        self.enqueue(format!("PUT {{id}}\t{}", escape(code.trim_end())));
    }

    /// Run the file `p` at the prompt: include("…").
    fn include(&mut self, p: &Path) {
        self.enqueue(format!("FILE {{id}}\t{}", plain(p)));
    }

    /// Run code while the prompt waits; `prints`: it prints something, which goes above the prompt.
    fn aside(&mut self, code: &str, prints: bool) {
        self.enqueue(format!("DO {{id}}\t{}\t{}", prints as u8, escape(code)));
    }

    // ----- editor -----

    fn new_doc(&mut self, text: String) {
        self.untitled += 1;
        self.docs.push(Doc { path: None, saved: String::new(), crlf: false, text, untitled: self.untitled, cursor: None, dots: vec![] });
        self.cur = self.docs.len() - 1;
    }

    fn open_file(&mut self, p: &Path) {
        if let Some(i) = self.docs.iter().position(|d| d.path.as_deref() == Some(p)) {
            self.cur = i;
            self.docs[i].follow_disk();
            return;
        }
        match std::fs::read_to_string(p) {
            Ok(text) => {
                let crlf = text.contains("\r\n");
                let text = text.replace("\r\n", "\n");
                // replace an untouched empty Untitled tab
                if self.docs.len() == 1 && self.docs[0].path.is_none() && self.docs[0].text.is_empty() {
                    self.docs.clear();
                }
                self.docs.push(Doc { path: Some(p.to_path_buf()), saved: text.clone(), crlf, text, untitled: 0, cursor: None, dots: vec![] });
                self.cur = self.docs.len() - 1;
                self.mode = Mode::Edit;
                self.push_recent(p);
            }
            Err(e) => self.status = format!("Could not open {}: {e}", plain(p)),
        }
    }

    fn open_dialog(&mut self) {
        if let Some(p) = rfd::FileDialog::new().set_directory(&self.folder).add_filter("Julia", &["jl"])
            .add_filter("All files", &["*"]).pick_file() {
            if self.mode == Mode::Pluto && is_notebook(&p) {
                self.open_notebook(p);
            } else {
                self.open_file(&p);
            }
        }
    }

    /// Save the current document (asks for a name when it has none). Returns false if cancelled.
    fn save(&mut self, as_new: bool) -> bool {
        let Some(d) = self.docs.get_mut(self.cur) else { return false };
        let fresh = as_new || d.path.is_none();
        // changed by another program too (OneDrive, VS Code, KinetusLab): never write over it unasked
        if !fresh && d.changed_outside().is_some_and(|t| t != d.text) {
            self.outside = Some(self.cur);
            self.status = format!("{} was changed outside Julia Editor: not saved yet", d.name());
            return false;
        }
        let path = match (&d.path, as_new) {
            (Some(p), false) => p.clone(),
            _ => match rfd::FileDialog::new().set_directory(&self.folder).set_file_name(format!("{}.jl", d.name().trim_end_matches(".jl")))
                .add_filter("Julia", &["jl"]).save_file() {
                Some(p) => p,
                None => return false,
            },
        };
        match std::fs::write(&path, d.for_disk()) {
            Ok(()) => {
                d.saved = d.text.clone();
                d.path = Some(path.clone());
                self.status = format!("Saved {}", plain(&path));
                self.listed = None;
                if fresh {
                    self.push_recent(&path);
                }
                true
            }
            Err(e) => {
                self.status = format!("Could not save {}: {e}", plain(&path));
                false
            }
        }
    }

    fn close_doc(&mut self, i: usize, force: bool) {
        if i >= self.docs.len() {
            return;
        }
        if self.docs[i].dirty() && !force {
            self.confirm_close = Some(i);
            return;
        }
        self.docs.remove(i);
        self.outside = None;
        if self.docs.is_empty() {
            self.new_doc(String::new());
        }
        self.cur = self.cur.min(self.docs.len() - 1);
    }

    /// F5: run the whole file (saved first, like MATLAB).
    fn run_file(&mut self) {
        if self.paused.is_some() {
            return self.step(Step::Continue);
        }
        let Some(d) = self.docs.get_mut(self.cur) else { return };
        // what runs is what the tab shows
        d.follow_disk();
        if d.path.is_some() && d.dirty() && !self.save(false) {
            return;
        }
        let d = &self.docs[self.cur];
        match &d.path {
            Some(p) => {
                let p = p.clone();
                self.include(&p);
            }
            None => {
                let (code, name) = (d.text.clone(), d.name());
                self.enqueue(format!("PART {{id}}\t0\t{name}\trun {name}\t{}", escape(&code)));
            }
        }
    }

    /// Ctrl+Enter: run the `##` section the cursor is in (line numbers in errors stay right).
    fn run_section(&mut self) {
        if self.paused.is_some() {
            self.status = "Paused: Continue (F5) or ■ Stop first".into();
            return;
        }
        let Some(d) = self.docs.get(self.cur) else { return };
        let lines: Vec<&str> = d.text.split('\n').collect();
        let at = d.cursor.map(|c| c.0).unwrap_or(0);
        let line_no = d.text.chars().take(at).filter(|&c| c == '\n').count();
        let header = |l: &str| l.trim_start().starts_with("##");
        let start = (0..=line_no.min(lines.len().saturating_sub(1))).rev().find(|&i| header(lines[i])).unwrap_or(0);
        let end = (line_no + 1..lines.len()).find(|&i| header(lines[i])).unwrap_or(lines.len());
        let code = "\n".repeat(start) + &lines[start..end].join("\n");
        let title = lines.get(start).filter(|l| header(l)).map(|l| l.trim_start().trim_start_matches('#').trim().to_string())
            .filter(|t| !t.is_empty()).unwrap_or_else(|| format!("lines {}–{}", start + 1, end));
        let file = d.file_label();
        let name = d.name();
        self.enqueue(format!("PART {{id}}\t1\t{file}\t{} · section of {name}\t{}", title.replace('\t', " "), escape(&code)));
    }

    /// F9: run the selection (or the current line).
    fn run_selection(&mut self) {
        let Some(d) = self.docs.get(self.cur) else { return };
        let (a, b) = d.cursor.unwrap_or((0, 0));
        let code: String = if b > a {
            d.text.chars().skip(a).take(b - a).collect()
        } else {
            let line_no = d.text.chars().take(a).filter(|&c| c == '\n').count();
            d.text.split('\n').nth(line_no).unwrap_or("").to_string()
        };
        if let (Some(s), Some(_)) = (&self.session, &self.paused) {
            // into the debug> prompt
            s.keys(&super::ide_term::prompt_keys(&code));
        } else if !code.trim().is_empty() {
            self.submit(code);
        }
    }

    // ----- folder -----

    fn set_folder(&mut self, p: PathBuf) {
        let p = std::fs::canonicalize(&p).map(|c| PathBuf::from(plain(&c))).unwrap_or(p);
        self.folder = p.clone();
        self.listed = None;
        super::write_setting("ide_folder", serde_json::Value::from(plain(&p)));
        if self.session.is_some() {
            self.aside(&format!("cd({})", jl_str(&plain(&p))), false);
        }
    }

    fn list_folder(&mut self) {
        if self.listed.is_some_and(|t| t.elapsed() < Duration::from_secs(2)) {
            return;
        }
        self.listed = Some(Instant::now());
        let mut v: Vec<(String, bool)> = std::fs::read_dir(&self.folder).map(|rd| rd.flatten().filter_map(|e| {
            let name = e.file_name().to_string_lossy().to_string();
            (!name.starts_with('.')).then(|| (name, e.path().is_dir()))
        }).collect()).unwrap_or_default();
        v.sort_by(|a, b| b.1.cmp(&a.1).then(a.0.to_lowercase().cmp(&b.0.to_lowercase())));
        self.entries = v;
    }

    // ----- Pluto -----

    fn pluto_env(&self) -> PathBuf {
        Path::new(&self.cfg.project).parent().map(|p| p.join("pluto")).unwrap_or_else(|| PathBuf::from("pluto"))
    }

    fn pluto_installed(&self) -> bool {
        std::fs::read_to_string(self.pluto_env().join("Manifest.toml")).is_ok_and(|m| m.contains("[[deps.Pluto]]"))
    }

    fn start_pluto(&mut self) {
        if self.pluto.state != PlutoState::Off {
            return;
        }
        let env = plain(&self.pluto_env());
        let mut cmd = jl::command(&self.cfg, Some(&env));
        cmd.arg("-e").arg("import Pluto; Pluto.run(host = \"127.0.0.1\", launch_browser = false, \
                           dismiss_update_notification = true, auto_reload_from_file = true)");
        cmd.current_dir(&self.folder).stdin(Stdio::null()).stdout(Stdio::piped()).stderr(Stdio::piped());
        match cmd.spawn() {
            Ok(mut child) => {
                let (tx, rx) = mpsc::channel();
                for out in [Box::new(child.stdout.take().unwrap()) as Box<dyn Read + Send>, Box::new(child.stderr.take().unwrap())] {
                    let (tx, ctx) = (tx.clone(), self.ctx.clone());
                    std::thread::spawn(move || {
                        for l in BufReader::new(out).lines().map_while(Result::ok) {
                            if tx.send(l).is_err() {
                                break;
                            }
                            ctx.request_repaint();
                        }
                    });
                }
                self.pluto.child = Some(child);
                self.pluto.rx = Some(rx);
                self.pluto.state = PlutoState::Starting;
                self.pluto.log.push("— starting Pluto (the first start can take a minute)".into());
            }
            Err(e) => self.pluto.log.push(format!("Could not start Julia for Pluto: {e}")),
        }
    }

    fn stop_pluto(&mut self) {
        if let Some(mut c) = self.pluto.child.take() {
            jl::kill_tree(&mut c);
        }
        self.pluto.rx = None;
        self.pluto.url = None;
        self.pluto.state = PlutoState::Off;
        self.pluto.log.push("— Pluto stopped".into());
    }

    fn poll_pluto(&mut self) {
        let Some(rx) = &self.pluto.rx else { return };
        let mut lines = vec![];
        let mut gone = false;
        loop {
            match rx.try_recv() {
                Ok(l) => lines.push(l),
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    gone = true;
                    break;
                }
            }
        }
        for l in lines {
            if self.pluto.url.is_none() {
                if let Some(i) = l.find("http://") {
                    let url: String = l[i..].chars().take_while(|c| !c.is_whitespace()).collect();
                    self.pluto.url = Some(url);
                    self.pluto.state = PlutoState::Running;
                }
            }
            self.pluto.log.push(l);
        }
        if self.pluto.log.len() > 2000 {
            let n = self.pluto.log.len() - 2000;
            self.pluto.log.drain(..n);
        }
        if gone {
            self.pluto.child = None;
            self.pluto.rx = None;
            self.pluto.url = None;
            self.pluto.state = PlutoState::Off;
            self.pluto.log.push("— Pluto exited".into());
        }
        if self.pluto.state == PlutoState::Running {
            for p in std::mem::take(&mut self.pluto.pending) {
                self.open_notebook(p);
            }
        }
    }

    /// `(base, secret)` of the running server's URL.
    fn pluto_base(&self) -> Option<(String, String)> {
        let url = self.pluto.url.as_ref()?;
        let rest = url.strip_prefix("http://")?;
        let host = rest.split('/').next()?;
        let secret = url.split("secret=").nth(1).map(|s| s.split('&').next().unwrap_or("").to_string()).unwrap_or_default();
        Some((format!("http://{host}/"), secret))
    }

    fn open_notebook(&mut self, p: PathBuf) {
        self.mode = Mode::Pluto;
        if self.pluto.state != PlutoState::Running {
            self.pluto.pending.push(p);
            self.start_pluto();
            return;
        }
        if let Some((base, secret)) = self.pluto_base() {
            // opening a notebook here is the student's own choice, like Pluto's "open file" box: let it
            // run (Pluto would otherwise show a "Safe preview" first)
            let url = format!("{base}open?path={}&execution_allowed=true&secret={secret}", url_encode(&plain(&p)));
            self.status = match open_url(&url) {
                Ok(()) => format!("Opened {} in Pluto (browser)", plain(&p)),
                Err(e) => format!("Could not open the browser: {e}"),
            };
        }
    }

    fn new_notebook(&mut self) {
        if let Some(p) = rfd::FileDialog::new().set_directory(&self.folder).set_file_name("notebook.jl")
            .add_filter("Pluto notebook", &["jl"]).save_file() {
            match std::fs::write(&p, notebook_template(&self.cfg.project)) {
                Ok(()) => {
                    self.listed = None;
                    self.open_notebook(p);
                }
                Err(e) => self.status = format!("Could not write {}: {e}", plain(&p)),
            }
        }
    }

    // ----- KinetusLab -----

    /// Show a window of KinetusLab (`PROGRAMS`, `PAGES`): ask the running app over its link, or
    /// start it with `--show <what>`.
    fn open_program(&mut self, what: &str) {
        let name = PROGRAMS.iter().map(|p| (p.0, p.1)).chain(PAGES.iter().copied())
            .find(|p| p.0 == what).map_or(what.to_string(), |p| p.1.trim_start_matches(|c: char| !c.is_alphanumeric()).to_string());
        match app_show(what) {
            Ok(()) => {
                self.status = format!("{name} is in front (KinetusLab; in Julia: lab = connect_lab())");
                return;
            }
            Err(e) if !e.is_empty() => {
                self.status = format!("KinetusLab: {e}");
                return;
            }
            Err(_) => {}
        }
        // started a moment ago and not listening yet: show it when it is
        if self.app_start.is_some_and(|t| t.elapsed() < Duration::from_secs(30)) {
            self.app_pending = Some(what.to_string());
            self.status = format!("KinetusLab is starting; {name} opens when it is ready…");
            return;
        }
        let exe = std::env::current_exe().ok().and_then(|p| p.parent().map(|d| d.join("kinetuslab.exe")));
        let spawn = |e: PathBuf| {
            let mut c = std::process::Command::new(e);
            if what != "main" {
                c.args(["--show", what]);
            }
            c.spawn()
        };
        self.status = match exe.filter(|e| e.is_file()).map(spawn) {
            Some(Ok(_)) => {
                self.app_start = Some(Instant::now());
                format!("Starting KinetusLab ({name}); in Julia: lab = connect_lab()")
            }
            Some(Err(e)) => format!("Could not start KinetusLab: {e}"),
            None => "KinetusLab (kinetuslab.exe) was not found next to Julia Editor".into(),
        };
    }

    /// A window asked for while KinetusLab was starting: show it once the app listens.
    fn poll_app(&mut self) {
        let Some(w) = self.app_pending.clone() else { return };
        if self.app_start.is_none_or(|t| t.elapsed() > Duration::from_secs(60)) {
            self.app_pending = None;
            return;
        }
        if app_show(&w).is_ok() {
            self.app_pending = None;
            self.status = "KinetusLab is ready; in Julia: lab = connect_lab()".into();
        } else {
            self.ctx.request_repaint_after(Duration::from_millis(500));
        }
    }

    /// The splash screen (old style, while Julia starts). Ends when Julia is ready (at least 1.5 s
    /// shown), after 30 s, or on a click or Esc; then the window becomes Julia Editor.
    fn splash_ui(&mut self, ui: &mut Ui) -> bool {
        use super::splash::{self as sp, State};
        let Some(s) = &self.splash else { return false };
        let t = s.sp.secs();
        let failed = self.session.is_none();
        if !s.sp.hold && ((self.ready && t > 1.5) || t > 30.0 || sp::Splash::skipped(ui) || failed) {
            let size = s.size;
            self.splash = None;
            // N3: full screen unless a test sets the size
            sp::finish(ui.ctx(), size, [800.0, 520.0], None, std::env::var_os("MUJOCO_LAB_SIZE").is_none());
            return false;
        }
        let (status, state) = if failed {
            ("Julia did not start (see the command window)".to_string(), State::Failed)
        } else if self.ready {
            (format!("Julia {} ready", self.julia_version), State::Ready)
        } else {
            (sp::dots("Starting Julia", t), State::Busy)
        };
        s.sp.draw(ui, &status, state);
        true
    }

    // ----- UI -----

    fn shortcuts(&mut self, ui: &Ui) {
        use egui::{Key, Modifiers as M};
        let act = |m: M, k: Key| ui.input_mut(|i| i.consume_key(m, k));
        // (the keys with Shift first: without it they would match too)
        for (m, k, s) in [(M::SHIFT, Key::F5, Step::Quit), (M::SHIFT, Key::F11, Step::Out), (M::NONE, Key::F10, Step::Over), (M::NONE, Key::F11, Step::In)] {
            if act(m, k) {
                self.step(s);
            }
        }
        if act(M::NONE, Key::F12) {
            self.toggle_dot(self.cursor_line());
        }
        if act(M::NONE, Key::F5) {
            self.run_file();
        }
        if act(M::CTRL, Key::Enter) {
            self.run_section();
        }
        if act(M::NONE, Key::F9) {
            self.run_selection();
        }
        if act(M::CTRL, Key::S) {
            self.save(false);
        }
        if act(M::CTRL, Key::N) {
            self.new_doc(String::new());
        }
        if act(M::CTRL, Key::O) {
            self.open_dialog();
        }
        // the REPL uses these itself while the keys go to it (delete a word, Backspace)
        let typing = ui.memory(|m| m.has_focus(ide_term::view_id()));
        if !typing && act(M::CTRL, Key::W) {
            self.close_doc(self.cur, false);
        }
        if self.mode == Mode::Edit {
            if act(M::CTRL, Key::F) {
                self.open_find(false);
            }
            if !typing && act(M::CTRL, Key::H) {
                self.open_find(true);
            }
            if self.find.open && act(M::NONE, Key::F3) {
                self.find_step(1);
            }
            if self.find.open && act(M::SHIFT, Key::F3) {
                self.find_step(-1);
            }
        }
    }

    /// Ctrl+F / Ctrl+H: the Find bar, with the selected text (one line) as the query.
    fn open_find(&mut self, replace: bool) {
        if let Some(d) = self.docs.get(self.cur) {
            if let Some((a, b)) = d.cursor.filter(|(a, b)| b > a) {
                let s: String = d.text.chars().skip(a).take(b - a).collect();
                if !s.contains('\n') {
                    self.find.query = s;
                }
            }
        }
        self.find.open = true;
        self.find.replace |= replace;
        self.find.focus = true;
        self.find.last.clear();
    }

    /// The next (+1) or previous (−1) match.
    fn find_step(&mut self, dir: i32) {
        let Some(d) = self.docs.get(self.cur) else { return };
        let n = find_matches(&d.text, &self.find.query, self.find.case, self.find.word).len();
        if n == 0 {
            return;
        }
        let c = self.find.cur.map_or(0, |c| ((c as i32 + dir).rem_euclid(n as i32)) as usize);
        self.find.cur = Some(c);
        self.find.last = self.find.query.clone();
        self.find_jump = true;
    }

    /// The Find / Replace bar above the editor; returns the selection to show (a match) and
    /// whether the editor takes the focus (the bar was closed).
    fn find_bar(&mut self, ui: &mut Ui, found: usize) -> bool {
        let mut close = false;
        let mut repl_one = false;
        let mut repl_all = false;
        egui::Frame::new().fill(ui.visuals().faint_bg_color).corner_radius(4.0).inner_margin(egui::Margin::symmetric(6, 4)).show(ui, |ui| {
            ui.horizontal(|ui| {
                ui.label("Find");
                let r = ui.add(egui::TextEdit::singleline(&mut self.find.query).desired_width(220.0).hint_text("text to find"));
                if std::mem::take(&mut self.find.focus) {
                    r.request_focus();
                }
                if r.lost_focus() && ui.input(|i| i.key_pressed(egui::Key::Enter)) {
                    let back = ui.input(|i| i.modifiers.shift);
                    self.find_step(if back { -1 } else { 1 });
                    r.request_focus();
                }
                if r.has_focus() && ui.input_mut(|i| i.consume_key(egui::Modifiers::NONE, egui::Key::Escape)) {
                    close = true;
                }
                let count = match (found, self.find.cur) {
                    (0, _) if self.find.query.is_empty() => String::new(),
                    (0, _) => "no match".into(),
                    (n, Some(c)) => format!("{} of {n}", c + 1),
                    (n, None) => format!("{n} found"),
                };
                ui.label(RichText::new(count).color(if found == 0 { pal().warn } else { ui.visuals().text_color() }));
                if ui.add_enabled(found > 0, egui::Button::new("▲")).on_hover_text("Previous (Shift+F3, Shift+Enter)").clicked() {
                    self.find_step(-1);
                }
                if ui.add_enabled(found > 0, egui::Button::new("▼")).on_hover_text("Next (F3, Enter)").clicked() {
                    self.find_step(1);
                }
                ui.checkbox(&mut self.find.case, "Match case");
                ui.checkbox(&mut self.find.word, "Whole word");
                ui.toggle_value(&mut self.find.replace, "Replace…").on_hover_text("Ctrl+H");
                if ui.button("×").on_hover_text("Close (Esc)").clicked() {
                    close = true;
                }
            });
            if self.find.replace {
                ui.horizontal(|ui| {
                    ui.label("Replace");
                    ui.add(egui::TextEdit::singleline(&mut self.find.with).desired_width(220.0).hint_text("replace with"));
                    repl_one = ui.add_enabled(self.find.cur.is_some() && found > 0, egui::Button::new("Replace"))
                        .on_hover_text("Replace this match and go to the next").clicked();
                    repl_all = ui.add_enabled(found > 0, egui::Button::new(format!("Replace all ({found})"))).clicked();
                });
            }
        });
        let Some(d) = self.docs.get_mut(self.cur) else { return close };
        let hits = find_matches(&d.text, &self.find.query, self.find.case, self.find.word);
        if repl_one {
            if let Some(&(a, b)) = self.find.cur.and_then(|c| hits.get(c)) {
                let (ba, bb) = (byte_of(&d.text, a), byte_of(&d.text, b));
                d.text.replace_range(ba..bb, &self.find.with);
                let next = find_matches(&d.text, &self.find.query, self.find.case, self.find.word);
                self.find.cur = next_match(&next, a + self.find.with.chars().count());
                self.find_jump = self.find.cur.is_some();
            }
        }
        if repl_all {
            for &(a, b) in hits.iter().rev() {
                let (ba, bb) = (byte_of(&d.text, a), byte_of(&d.text, b));
                d.text.replace_range(ba..bb, &self.find.with);
            }
            self.status = format!("Replaced {} × '{}' (Ctrl+Z undoes it)", hits.len(), self.find.query);
            self.find.cur = None;
        }
        if close {
            self.find.open = false;
        }
        close
    }

    fn menu(&mut self, ui: &mut Ui) {
        // a menu entry with its shortcut right-aligned (F219)
        fn mi(ui: &mut Ui, label: &str, shortcut: &str) -> bool {
            ui.add(egui::Button::new(label).shortcut_text(RichText::new(shortcut).weak())).clicked()
        }
        egui::MenuBar::new().ui(ui, |ui| {
            ui.menu_button("File", |ui| {
                if mi(ui, "New script", "Ctrl+N") {
                    ui.close();
                    self.new_doc(String::new());
                }
                if mi(ui, "Open…", "Ctrl+O") {
                    ui.close();
                    self.open_dialog();
                }
                if mi(ui, "Save", "Ctrl+S") {
                    ui.close();
                    self.save(false);
                }
                if mi(ui, "Save as…", "") {
                    ui.close();
                    self.save(true);
                }
                if mi(ui, "Close tab", "Ctrl+W") {
                    ui.close();
                    self.close_doc(self.cur, false);
                }
                ui.menu_button("Recent", |ui| {
                    if self.recent.is_empty() {
                        ui.label(RichText::new("No files yet").weak());
                    }
                    let mut open = None;
                    for p in &self.recent {
                        let name = p.file_name().map(|n| n.to_string_lossy().to_string()).unwrap_or_default();
                        if ui.add_enabled(p.is_file(), egui::Button::new(name)).on_hover_text(plain(p)).clicked() {
                            open = Some(p.clone());
                        }
                    }
                    if !self.recent.is_empty() {
                        ui.separator();
                        if ui.button("Clear the list").clicked() {
                            self.recent.clear();
                            super::write_setting("ide_recent", serde_json::json!([]));
                        }
                    }
                    if let Some(p) = open {
                        ui.close();
                        self.open_file(&p);
                    }
                });
                if mi(ui, "Find / Replace…", "Ctrl+F") {
                    ui.close();
                    self.open_find(false);
                }
                ui.separator();
                ui.menu_button("Examples", |ui| {
                    for (name, text) in EXAMPLES {
                        if ui.button(name).clicked() {
                            ui.close();
                            let p = self.folder.join(name);
                            if !p.exists() {
                                let _ = std::fs::write(&p, text);
                                self.listed = None;
                            }
                            self.open_file(&p);
                        }
                    }
                });
                ui.separator();
                // Julia Editor is its own program: this closes it only, not KinetusLab
                if ui.button("Close Julia Editor").on_hover_text("KinetusLab keeps running").clicked() {
                    ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                }
            });
            ui.menu_button("Run", |ui| {
                if mi(ui, "▶ Run file", "F5") {
                    ui.close();
                    self.run_file();
                }
                if mi(ui, "▶ Run section", "Ctrl+Enter") {
                    ui.close();
                    self.run_section();
                }
                if mi(ui, "▶ Run selection / line", "F9") {
                    ui.close();
                    self.run_selection();
                }
                ui.separator();
                if mi(ui, "● Red dot on / off", "F12") {
                    ui.close();
                    self.toggle_dot(self.cursor_line());
                }
                let any = self.docs.iter().any(|d| !d.dots.is_empty());
                if ui.add_enabled(any, egui::Button::new("Clear all red dots")).clicked() {
                    ui.close();
                    self.docs.iter_mut().for_each(|d| d.dots.clear());
                    self.send_dots();
                }
                ui.add_enabled_ui(self.paused.is_some(), |ui| {
                    for (t, k, s) in [("▶ Continue", "F5", Step::Continue), ("→ Step", "F10", Step::Over), ("↓ Step in", "F11", Step::In),
                                      ("↑ Step out", "Shift+F11", Step::Out), ("■ Stop debugging", "Shift+F5", Step::Quit)] {
                        if mi(ui, t, k) {
                            ui.close();
                            self.step(s);
                        }
                    }
                });
            });
            ui.menu_button("Julia", |ui| {
                if ui.button("⟲ Restart Julia (clears the workspace)").clicked() {
                    ui.close();
                    self.restart_julia();
                }
                if ui.button("🗙 Close figures (GLMakie windows)").clicked() {
                    ui.close();
                    self.aside("Main.JuliaLabServer.close_figures()", true);
                }
                ui.separator();
                if ui.button("✎ Edit figure…").on_hover_text("Title, axis labels and limits, grid, line width, legend and size of the current Makie figure").clicked() {
                    ui.close();
                    self.edit_figure();
                }
                if ui.button("💾 Export figure (PDF, SVG, PNG)…").on_hover_text("Save the current Makie figure: PDF or SVG (vector, for a report or a paper) or PNG (300 dpi)").clicked() {
                    ui.close();
                    self.export_figure(None);
                }
                ui.separator();
                if ui.button("Clear the Command Window").clicked() {
                    ui.close();
                    self.clear_terminal();
                }
                if ui.button("⚙ Settings…").clicked() {
                    ui.close();
                    self.cfg_edit = self.cfg.clone();
                    self.show_settings = true;
                }
            });
            ui.menu_button("Apps", |ui| {
                for (k, (what, label, _, _)) in PROGRAMS.into_iter().enumerate() {
                    let btn = match &self.icons[k] {
                        Some(t) => egui::Button::image_and_text(egui::Image::new(t).fit_to_exact_size(vec2(16.0, 16.0)), label),
                        None => egui::Button::new(label),
                    };
                    if ui.add(btn).clicked() {
                        ui.close();
                        self.open_program(what);
                    }
                }
                ui.separator();
                ui.label(RichText::new("Analysis pages").weak());
                for (what, label) in PAGES {
                    if ui.button(format!("   {label}")).clicked() {
                        ui.close();
                        self.open_program(what);
                    }
                }
                ui.separator();
                if ui.button("📓 Pluto notebook (this window)").clicked() {
                    ui.close();
                    self.mode = Mode::Pluto;
                }
            });
            let r = ui.menu_button("View", |ui| {
                appearance(ui);
                ui.separator();
                let mut on = splash_on();
                if ui.checkbox(&mut on, "Show the splash screen at start").changed() {
                    super::write_setting("ide_splash", serde_json::Value::from(on));
                }
            });
            // MUJOCO_LAB_IDE_MENU=View keeps it open (screenshots)
            if std::env::var("MUJOCO_LAB_IDE_MENU").ok().as_deref() == Some("View") {
                let id = egui::Popup::default_response_id(&r.response);
                if !egui::Popup::is_id_open(ui.ctx(), id) {
                    egui::Popup::open_id(ui.ctx(), id);
                }
            }
            ui.menu_button("Help", |ui| {
                if ui.button("Julia Editor help").clicked() {
                    ui.close();
                    self.show_help = true;
                }
                if ui.button("Keyboard shortcuts").clicked() {
                    ui.close();
                    self.show_keys = true;
                }
                if ui.button("KinetusLab.jl manual").on_hover_text(super::MANUAL_TIP).clicked() {
                    ui.close();
                    self.status = crate::julia::open_manual().unwrap_or_else(|e| e);
                }
                ui.separator();
                if ui.button("Updates…").on_hover_text(super::UPDATES_TIP).clicked() {
                    ui.close();
                    self.updates.open = true;
                }
                if ui.button(super::SPONSOR_LABEL).on_hover_text(super::SPONSOR_TIP).clicked() {
                    ui.close();
                    self.status = super::open_sponsor();
                }
                if ui.button("About Julia Editor").clicked() {
                    ui.close();
                    self.show_about = true;
                }
            });
        });
    }

    fn toolbar(&mut self, ui: &mut Ui) {
        ui.horizontal(|ui| {
            super::common::toolbar_style(ui);
            let b = |ui: &mut Ui, t: &str, tip: &str| ui.add(egui::Button::new(RichText::new(t).size(15.0)).min_size(vec2(0.0, 30.0))).on_hover_text(tip).clicked();
            if self.mode == Mode::Edit {
                if b(ui, "+ New", "New script (Ctrl+N)") {
                    self.new_doc(String::new());
                }
                if b(ui, "📂 Open", "Open a file (Ctrl+O)") {
                    self.open_dialog();
                }
                if b(ui, "💾 Save", "Save (Ctrl+S)") {
                    self.save(false);
                }
                ui.separator();
                let run = RichText::new("▶ Run").size(15.0).strong().color(pal().ok);
                if ui.add(egui::Button::new(run).min_size(vec2(0.0, 30.0))).on_hover_text("Run the whole file (F5)").clicked() {
                    self.run_file();
                }
                // Run section and Run selection in a drop-down beside ▶ Run (user note 2026-12-13)
                ui.menu_button(RichText::new("▾").size(15.0), |ui| {
                    if ui.add(egui::Button::new("▶ Run section").shortcut_text("Ctrl+Enter"))
                        .on_hover_text("Run the ## section the cursor is in").clicked() {
                        self.run_section();
                        ui.close();
                    }
                    if ui.add(egui::Button::new("▶ Run selection / line").shortcut_text("F9"))
                        .on_hover_text("Run the selected code, or the current line").clicked() {
                        self.run_selection();
                        ui.close();
                    }
                }).response.on_hover_text("Run a section (Ctrl+Enter) or the selection (F9)");
            } else {
                if b(ui, "+ New notebook", "A new Pluto notebook that drives KinetusLab") {
                    self.new_notebook();
                }
                if b(ui, "📂 Open notebook", "Open a Pluto notebook (.jl)") {
                    self.open_dialog();
                }
            }
            ui.separator();
            ui.menu_button(RichText::new("Aa").size(15.0).strong(), |ui| appearance(ui))
                .response.on_hover_text("Font size and theme");
            if self.paused.is_some() {
                for (t, tip, s) in [
                    ("▶ Continue", "Run on to the next red dot (F5)", Step::Continue),
                    ("→ Step", "Run this line, and pause at the next (F10)", Step::Over),
                    ("↓ Step in", "Pause at the first line of your function that this line calls (F11)", Step::In),
                    ("↑ Step out", "Run to the end of this function (Shift+F11)", Step::Out),
                    ("■ Stop", "Stop debugging (Shift+F5); the variables of the workspace stay", Step::Quit)] {
                    if b(ui, t, tip) {
                        self.step(s);
                    }
                }
            } else if self.busy.is_some() && b(ui, "■ Stop", "Stop the running code (Ctrl+C); the variables stay. Press it again if the code does not \
                                                      stop: that restarts Julia and clears the workspace") {
                if self.stopping.is_some() { self.restart_julia() } else { self.interrupt(false) }
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                for (m, label, tip) in [
                    (Mode::Pluto, "📓 Pluto notebook", "Reactive notebooks in the browser (Pluto.jl)"),
                    (Mode::Edit, "✎ Edit", "Editor and Command Window"),
                ] {
                    let sel = self.mode == m;
                    let t = RichText::new(label).size(14.5);
                    let t = if sel { t.strong().color(pal().heading) } else { t };
                    if ui.add(egui::Button::selectable(sel, t).min_size(vec2(0.0, 30.0))).on_hover_text(tip).clicked() {
                        self.mode = m;
                    }
                }
                ui.label(RichText::new("Mode").weak());
            });
        });
    }

    fn folder_pane(&mut self, ui: &mut Ui) {
        self.list_folder();
        ui.horizontal(|ui| {
            ui.label(RichText::new("Current folder").strong());
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                if ui.small_button("⟳").on_hover_text("Refresh").clicked() {
                    self.listed = None;
                }
                if ui.small_button("📂").on_hover_text("Choose the current folder").clicked() {
                    if let Some(p) = rfd::FileDialog::new().set_directory(&self.folder).pick_folder() {
                        self.set_folder(p);
                    }
                }
                if ui.small_button("⬆").on_hover_text("Up one folder").clicked() {
                    if let Some(p) = self.folder.parent().map(Path::to_path_buf) {
                        self.set_folder(p);
                    }
                }
            });
        });
        ui.label(RichText::new(plain(&self.folder)).small().weak()).on_hover_text("Julia's working directory (pwd())");
        let h = ui.available_height() * 0.5;
        let mut open: Option<PathBuf> = None;
        let mut cd: Option<PathBuf> = None;
        let mut run: Option<PathBuf> = None;
        egui::ScrollArea::vertical().id_salt("files").max_height(h).auto_shrink([false, true]).show(ui, |ui| {
            for (name, dir) in &self.entries {
                let p = self.folder.join(name);
                let jl = name.ends_with(".jl");
                let icon = if *dir { "📁" } else if jl { "⨍" } else { "📄" };
                let mut t = RichText::new(format!("{icon} {name}")).size(13.5);
                if jl {
                    t = t.color(pal().heading);
                }
                let r = ui.add(egui::Label::new(t).sense(egui::Sense::click()).truncate());
                let r = r.on_hover_text(if *dir { "Double-click: make it the current folder" } else { "Double-click: open" });
                if r.double_clicked() {
                    if *dir { cd = Some(p.clone()) } else { open = Some(p.clone()) }
                }
                r.context_menu(|ui| {
                    if !*dir && ui.button("Open").clicked() {
                        open = Some(p.clone());
                        ui.close();
                    }
                    if jl && ui.button("▶ Run").clicked() {
                        run = Some(p.clone());
                        ui.close();
                    }
                    if *dir && ui.button("Make current folder").clicked() {
                        cd = Some(p.clone());
                        ui.close();
                    }
                });
            }
        });
        if let Some(p) = cd {
            self.set_folder(p);
        }
        if let Some(p) = open {
            if is_notebook(&p) && self.mode == Mode::Pluto { self.open_notebook(p) } else { self.open_file(&p) }
        }
        if let Some(p) = run {
            self.include(&p);
        }
    }

    fn workspace_pane(&mut self, ui: &mut Ui) {
        ui.separator();
        ui.horizontal(|ui| {
            ui.label(RichText::new("Workspace").strong());
            ui.label(RichText::new(format!("{} variables", self.workspace.len())).small().weak());
        });
        let mut show: Option<String> = None;
        let mut view: Option<String> = None;
        // one font size in every column; Name, Size and Type fixed, Value takes the rest of the width
        // and is cut with "…" (hover: the whole value) (F219)
        egui::ScrollArea::vertical().id_salt("ws").auto_shrink(false).show(ui, |ui| {
            let fid = egui::TextStyle::Monospace.resolve(ui.style());
            let row_h = ui.fonts_mut(|f| f.row_height(&fid)) + 4.0;
            let gap = 8.0;
            // Name and Size as wide as their longest entry (within limits), Type at most 80, Value the rest
            let text_w = |ui: &Ui, t: &str| ui.fonts_mut(|f| f.layout_no_wrap(t.to_string(), fid.clone(), egui::Color32::WHITE).size().x);
            let widest = |ui: &Ui, h: &str, it: &mut dyn Iterator<Item = &String>| {
                it.fold(text_w(ui, h), |a, t| a.max(text_w(ui, t))) + 2.0
            };
            let wn = widest(ui, "Name", &mut self.workspace.iter().map(|v| &v.name)).clamp(36.0, 110.0);
            let ws = widest(ui, "Size", &mut self.workspace.iter().map(|v| &v.size)).clamp(30.0, 70.0);
            let wt = widest(ui, "Type", &mut self.workspace.iter().map(|v| &v.typ)).clamp(36.0, 80.0);
            let wv = (ui.available_width() - wn - ws - wt - 3.0 * gap).max(60.0);
            let cell = |ui: &mut Ui, w: f32, t: RichText, sense: egui::Sense| {
                ui.allocate_ui_with_layout(vec2(w, row_h), egui::Layout::left_to_right(egui::Align::Center), |ui| {
                    ui.set_width(w);
                    ui.add(egui::Label::new(t).truncate().sense(sense))
                }).inner
            };
            ui.horizontal(|ui| {
                ui.spacing_mut().item_spacing.x = gap;
                for (h, w) in [("Name", wn), ("Value", wv), ("Size", ws), ("Type", wt)] {
                    cell(ui, w, RichText::new(h).monospace().strong(), egui::Sense::hover());
                }
            });
            for (k, v) in self.workspace.iter().enumerate() {
                let r = ui.horizontal(|ui| {
                    ui.spacing_mut().item_spacing.x = gap;
                    let r = cell(ui, wn, RichText::new(&v.name).monospace().color(pal().heading), egui::Sense::click())
                        .on_hover_text("Double-click: open it in the variable viewer · right-click: more");
                    if r.double_clicked() {
                        view = Some(v.name.clone());
                    }
                    r.context_menu(|ui| {
                        if ui.button("Open in the variable viewer").clicked() {
                            view = Some(v.name.clone());
                        }
                        if ui.button("Show in the command window").clicked() {
                            show = Some(v.name.clone());
                        }
                    });
                    let one: String = v.value.lines().next().unwrap_or("").to_string();
                    let one = if v.value.lines().count() > 1 { format!("{one} …") } else { one };
                    cell(ui, wv, RichText::new(one).monospace(), egui::Sense::hover()).on_hover_text(RichText::new(&v.value).monospace());
                    cell(ui, ws, RichText::new(&v.size).monospace(), egui::Sense::hover());
                    cell(ui, wt, RichText::new(&v.typ).monospace().weak(), egui::Sense::hover()).on_hover_text(&v.typ);
                }).response;
                if k % 2 == 1 {
                    ui.painter().rect_filled(r.rect.expand2(vec2(2.0, 0.0)), 0.0, ui.visuals().faint_bg_color.gamma_multiply(0.6));
                }
            }
        });
        if let Some(n) = show {
            self.submit(n);
        }
        if let Some(n) = view {
            self.open_viewer(&n);
        }
    }

    /// Open `name` in the variable viewer (or bring its window back) and ask Julia for its values.
    fn open_viewer(&mut self, name: &str) {
        match self.viewers.iter_mut().find(|v| v.name == name) {
            Some(v) => v.open = true,
            None => self.viewers.push(Viewer { name: name.to_string(), typ: String::new(), size: String::new(), cut: false,
                                               rows: vec![], text: vec!["…".into()], open: true }),
        }
        self.enqueue(format!("VIEW {{id}}\t{name}"));
    }

    /// The variable viewer windows: a vector or matrix as a table (row and column numbers), any
    /// other value as Julia prints it. They follow the variable after each run.
    fn viewer_windows(&mut self, ctx: &egui::Context) {
        let mut refresh = None;
        for v in &mut self.viewers {
            egui::Window::new(format!("Variable: {}", v.name)).id(egui::Id::new(("viewer", &v.name)))
                .open(&mut v.open).default_size([560.0, 420.0]).resizable(true).show(ctx, |ui| {
                ui.horizontal(|ui| {
                    let what = if v.size.is_empty() { v.typ.clone() } else { format!("{} · {}", v.size, v.typ) };
                    ui.label(RichText::new(what).weak());
                    if v.cut {
                        ui.label(RichText::new("(the first 1000 rows × 100 columns)").weak());
                    }
                    if ui.small_button("↻").on_hover_text("Read it again").clicked() {
                        refresh = Some(v.name.clone());
                    }
                });
                ui.separator();
                let fid = egui::TextStyle::Monospace.resolve(ui.style());
                let cw = ui.fonts_mut(|f| f.glyph_width(&fid, '0'));
                let row_h = ui.fonts_mut(|f| f.row_height(&fid)) + 4.0;
                if v.rows.is_empty() {
                    egui::ScrollArea::both().id_salt("view_text").auto_shrink(false).show(ui, |ui| {
                        for l in &v.text {
                            ui.add(egui::Label::new(RichText::new(l).monospace()).wrap_mode(egui::TextWrapMode::Extend));
                        }
                    });
                    return;
                }
                // column widths from the longest entry; the rows drawn only where visible
                let nc = v.rows.iter().map(|r| r.len()).max().unwrap_or(0);
                let widths: Vec<f32> = (0..nc).map(|j| {
                    let n = v.rows.iter().filter_map(|r| r.get(j)).map(|s| s.chars().count()).max().unwrap_or(1)
                        .max((j + 1).to_string().len());
                    (n as f32 + 2.0) * cw
                }).collect();
                let wi = ((v.rows.len().to_string().len() as f32) + 2.0) * cw;
                let cell = |ui: &mut Ui, w: f32, t: RichText| {
                    ui.add_sized([w, row_h], egui::Label::new(t).wrap_mode(egui::TextWrapMode::Truncate));
                };
                egui::ScrollArea::horizontal().id_salt("view_h").auto_shrink(false).show(ui, |ui| {
                    ui.vertical(|ui| {
                        ui.horizontal(|ui| {
                            ui.spacing_mut().item_spacing.x = 0.0;
                            cell(ui, wi, RichText::new(""));
                            for (j, w) in widths.iter().enumerate() {
                                cell(ui, *w, RichText::new((j + 1).to_string()).monospace().strong());
                            }
                        });
                        egui::ScrollArea::vertical().id_salt("view_v").auto_shrink(false)
                            .show_rows(ui, row_h, v.rows.len(), |ui, range| {
                            for i in range {
                                let r = ui.horizontal(|ui| {
                                    ui.spacing_mut().item_spacing.x = 0.0;
                                    cell(ui, wi, RichText::new((i + 1).to_string()).monospace().weak());
                                    for (j, w) in widths.iter().enumerate() {
                                        let s = v.rows[i].get(j).map(String::as_str).unwrap_or("");
                                        cell(ui, *w, RichText::new(s).monospace());
                                    }
                                }).response;
                                if i % 2 == 1 {
                                    ui.painter().rect_filled(r.rect, 0.0, ui.visuals().faint_bg_color.gamma_multiply(0.6));
                                }
                            }
                        });
                    });
                });
            });
        }
        self.viewers.retain(|v| v.open);
        if let Some(n) = refresh {
            self.open_viewer(&n);
        }
    }

    /// After a run: the open viewers read their variables again (a variable that is gone says so).
    fn refresh_viewers(&mut self) {
        let names: Vec<String> = self.viewers.iter().map(|v| v.name.clone()).collect();
        for n in names {
            self.enqueue(format!("VIEW {{id}}\t{n}"));
        }
    }

    /// The open files and the current tab are kept in the settings (opened again at the next start).
    fn remember_tabs(&mut self) {
        if self.shot.is_some() {
            return;
        }
        let files: Vec<String> = self.docs.iter().filter_map(|d| d.path.as_deref().map(plain)).collect();
        let sig = format!("{}|{}", files.join("\n"), self.cur);
        if sig == self.last_tabs {
            return;
        }
        self.last_tabs = sig;
        let cur = self.docs.get(self.cur).and_then(|d| d.path.as_deref().map(plain));
        super::write_setting("ide_open_files", serde_json::json!(files));
        super::write_setting("ide_current", serde_json::json!(cur));
    }

    /// `p` to the top of File ▸ Recent (10 files).
    fn push_recent(&mut self, p: &Path) {
        if self.shot.is_some() {
            return;
        }
        self.recent.retain(|r| r != p);
        self.recent.insert(0, p.to_path_buf());
        self.recent.truncate(10);
        super::write_setting("ide_recent", serde_json::json!(self.recent.iter().map(|p| plain(p)).collect::<Vec<_>>()));
    }

    /// The files open when Julia Editor last closed; false when none of them is there any more.
    fn restore_tabs(&mut self) -> bool {
        let s = super::read_settings();
        let files: Vec<String> = s.get("ide_open_files").and_then(|v| serde_json::from_value(v.clone()).ok()).unwrap_or_default();
        let cur: Option<String> = s.get("ide_current").and_then(|v| serde_json::from_value(v.clone()).ok()).flatten();
        let mut any = false;
        for f in files.iter().map(PathBuf::from).filter(|p| p.is_file()) {
            self.open_file(&f);
            any = true;
        }
        if let Some(i) = cur.and_then(|c| self.docs.iter().position(|d| d.path.as_deref().map(plain).as_deref() == Some(c.as_str()))) {
            self.cur = i;
        }
        any
    }

    fn editor(&mut self, ui: &mut Ui) {
        // tabs
        let mut close = None;
        ui.horizontal_wrapped(|ui| {
            for (i, d) in self.docs.iter().enumerate() {
                let label = format!("{}{}", d.name(), if d.dirty() { " ●" } else { "" });
                let sel = i == self.cur;
                let t = RichText::new(label).size(13.5);
                if ui.add(egui::Button::selectable(sel, if sel { t.strong() } else { t })).on_hover_text(d.file_label()).clicked() {
                    self.cur = i;
                }
                if ui.add_sized([24.0, 24.0], egui::Button::new("×").frame(false)).on_hover_text("Close (Ctrl+W)").clicked() {
                    close = Some(i);
                }
            }
            if ui.add_sized([24.0, 24.0], egui::Button::new("+")).on_hover_text("New script").clicked() {
                self.new_doc(String::new());
            }
        });
        if let Some(i) = close {
            self.close_doc(i, false);
        }
        // Find / Replace (Ctrl+F, Ctrl+H)
        let mut marks = jl_syntax::Marks::default();
        if self.find.open {
            let n = self.docs.get(self.cur).map_or(0, |d| find_matches(&d.text, &self.find.query, self.find.case, self.find.word).len());
            let closed = self.find_bar(ui, n);
            if let Some(d) = self.docs.get(self.cur) {
                let hits = find_matches(&d.text, &self.find.query, self.find.case, self.find.word);
                // a new query: the first match from the cursor on
                if self.find.query != self.find.last {
                    let from = d.cursor.map_or(0, |c| c.0);
                    self.find.cur = next_match(&hits, from);
                    self.find.last = self.find.query.clone();
                    self.find_jump = self.find.cur.is_some();
                }
                self.find.cur = self.find.cur.filter(|&c| c < hits.len());
                if std::mem::take(&mut self.find_jump) || closed {
                    marks.select = self.find.cur.map(|c| hits[c]);
                    marks.focus = closed;
                }
                if !closed {
                    marks.current = self.find.cur;
                    marks.found = hits;
                }
            }
            ui.add_space(2.0);
        }
        let cur = self.cur;
        // the line the last error's stack trace points at in this file is tinted (F110)
        let mark = self.docs.get(cur).filter(|d| d.path.is_some()).and_then(|d| self.error_line(&d.name()));
        let scroll = std::mem::take(&mut self.paused_show);
        let mut clicked = None;
        if let Some(d) = self.docs.get_mut(cur) {
            marks.dots = Some(d.dots.clone());
            marks.paused = self.paused.as_ref().filter(|(f, _)| f.replace('\\', "/").eq_ignore_ascii_case(&d.file_label().replace('\\', "/")))
                .map(|p| (p.1, scroll));
            let before = (!d.dots.is_empty()).then(|| d.text.clone());
            let id = format!("doc{}{}", d.untitled, d.path.as_deref().map(plain).unwrap_or_default());
            let size = jl_syntax::code_size();
            let empty = d.text.is_empty() && d.path.is_none();
            let area = ui.available_rect_before_wrap();
            let (_, cursor) = jl_syntax::code_editor_ex(ui, &mut d.text, &id, size, &|s: &str| jl_syntax::highlight(s, size), mark, &marks);
            // an empty new script says how to start (audit 2026-12-11)
            if empty && d.text.is_empty() {
                ui.painter().text(area.center(), egui::Align2::CENTER_CENTER,
                                  "Type Julia here, open a script from the Current folder, or File ▸ Examples",
                                  egui::FontId::proportional(14.0), ui.visuals().weak_text_color());
            }
            if cursor.is_some() {
                d.cursor = cursor;
            }
            if let Some(old) = before.filter(|o| *o != d.text) {
                d.dots = moved_dots(&old, &d.text, &d.dots);
            }
            clicked = marks.clicked.take();
        }
        if let Some(n) = clicked {
            self.toggle_dot(n);
        }
    }

    /// The line of `file` the last error points at (`file.jl:n` in what the last command printed), for
    /// the editor's tint (F110).
    fn error_line(&self, file: &str) -> Option<usize> {
        let t = &self.view.term;
        let from = self.failed?.max(t.end().saturating_sub(1000));
        let lines = t.lines_from(from);
        let e = lines.iter().position(|l| l.contains("ERROR"))?;
        lines[e..].iter().find_map(|l| super::common::error_line(l, Some(file)))
    }

    fn clear_terminal(&mut self) {
        self.view.term.clear_all();
        match &self.session {
            // Ctrl+L: the REPL draws its prompt again
            Some(s) if self.ready && self.busy.is_none() => s.keys(b"\x0c"),
            // a program that writes, or debug>: the row it is in stays
            Some(_) => self.view.term.clear_above(),
            None => self.view.term.feed(b"\x1b[H\x1b[2J"),
        }
        self.view.focus = true;
    }

    fn command_window(&mut self, ui: &mut Ui) {
        let mut clear = false;
        ui.horizontal(|ui| {
            ui.label(RichText::new("Command Window").strong());
            if !self.ready && self.session.is_some() {
                ui.spinner();
                ui.label(RichText::new("starting Julia…").weak());
            } else if let Some((f, n)) = &self.paused {
                let f = Path::new(f).file_name().unwrap_or_default().to_string_lossy().to_string();
                ui.label(RichText::new(format!("paused at {f} line {n}")).color(pal().warn));
                ui.label(RichText::new("· type a variable or any Julia at debug>").weak());
            } else if let Some((_, t0)) = self.busy.filter(|b| b.1.elapsed().as_millis() > 300) {
                ui.spinner();
                ui.label(RichText::new(format!("running… {:.0} s", t0.elapsed().as_secs_f64())).color(pal().warn));
            }
            ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
                clear = ui.small_button("clear").on_hover_text("Clear the Command Window (clc does it too)").clicked();
                if ui.small_button("📋 copy all").clicked() {
                    ui.ctx().copy_text(self.view.term.lines_from(0).join("\n"));
                }
            });
        });
        let font = egui::FontId::monospace(jl_syntax::code_size());
        let asked = egui::Frame::new().fill(console_fill(ui.visuals())).corner_radius(4.0).inner_margin(4)
            .show(ui, |ui| self.view.show(ui, &font, self.session.as_ref())).inner;
        if clear || asked.clear {
            self.clear_terminal();
        }
        match &self.session {
            Some(s) => {
                if !asked.keys.is_empty() {
                    s.keys(&asked.keys);
                }
                if let Some(t) = asked.paste {
                    // several lines go in as one piece, to be looked at before Enter runs them
                    if !(self.ready && self.busy.is_none() && s.send(&format!("PASTE {}", escape(&t)))) {
                        s.keys(t.replace('\n', "\r").as_bytes());
                    }
                }
            }
            None if asked.keys.contains(&b'\r') => self.start_julia(),
            None => {}
        }
    }

    fn pluto_pane(&mut self, ui: &mut Ui) {
        ui.add_space(4.0);
        ui.heading("📓 Pluto notebook mode");
        ui.label("Reactive Julia notebooks in your web browser: change a value and every cell that uses it runs again. \
                  Notebooks are plain .jl files in the current folder; they drive KinetusLab with connect_lab() like scripts do.");
        ui.add_space(6.0);
        if !self.pluto_installed() && self.pluto.state == PlutoState::Off {
            egui::Frame::new().fill(pal().warn.gamma_multiply(0.15)).corner_radius(6.0).inner_margin(10).show(ui, |ui| {
                ui.label(RichText::new("Pluto.jl is not installed").strong().color(pal().warn));
                ui.label(format!("Julia Editor looks for it in the Julia environment {}.", plain(&self.pluto_env())));
                ui.label("It comes with the KinetusLab installer. To install it yourself, run in the command window:");
                let code = format!("import Pkg; Pkg.activate({}); Pkg.add(\"Pluto\")", jl_str(&plain(&self.pluto_env())));
                ui.label(RichText::new(&code).monospace());
                if ui.button("📋 Copy").clicked() {
                    ui.ctx().copy_text(code);
                }
            });
            ui.add_space(6.0);
        }
        ui.horizontal(|ui| {
            match self.pluto.state {
                PlutoState::Off => {
                    ui.label(RichText::new("● Pluto is not running").color(pal().muted));
                    if ui.button(RichText::new("▶ Start Pluto").strong()).clicked() {
                        self.start_pluto();
                    }
                }
                PlutoState::Starting => {
                    ui.spinner();
                    ui.label("Starting Pluto…");
                    if ui.button("■ Stop").clicked() {
                        self.stop_pluto();
                    }
                }
                PlutoState::Running => {
                    ui.label(RichText::new("● Pluto is running").color(pal().ok));
                    if ui.button("🌐 Open Pluto in the browser").clicked() {
                        if let Some(u) = self.pluto.url.clone() {
                            if let Err(e) = open_url(&u) {
                                self.status = format!("Could not open the browser: {e}");
                            }
                        }
                    }
                    if ui.button("■ Stop Pluto").clicked() {
                        self.stop_pluto();
                    }
                }
            }
        });
        ui.add_space(6.0);
        ui.label(RichText::new("Notebooks in the current folder").strong());
        let notebooks: Vec<PathBuf> = self.entries.iter().filter(|(n, d)| !*d && n.ends_with(".jl"))
            .map(|(n, _)| self.folder.join(n)).filter(|p| is_notebook(p)).collect();
        if notebooks.is_empty() {
            ui.label(RichText::new("None yet: + New notebook makes one that drives KinetusLab.").weak());
        }
        let mut open = None;
        for p in notebooks {
            ui.horizontal(|ui| {
                ui.label(RichText::new(format!("📓 {}", p.file_name().unwrap_or_default().to_string_lossy())).size(14.0));
                if ui.small_button("Open in Pluto").clicked() {
                    open = Some(p.clone());
                }
            });
        }
        if let Some(p) = open {
            self.open_notebook(p);
        }
        ui.add_space(6.0);
        egui::CollapsingHeader::new("Pluto server output").default_open(false).show(ui, |ui| {
            egui::ScrollArea::vertical().id_salt("pluto_log").max_height(160.0).stick_to_bottom(true).show(ui, |ui| {
                for l in &self.pluto.log {
                    ui.label(RichText::new(l).monospace().small());
                }
            });
        });
    }

    /// Figure ▸ Edit figure…: ask Julia for the current figure's settings (the window opens when
    /// they come, as a FIG line).
    fn edit_figure(&mut self) {
        if self.session.is_none() {
            self.status = "Julia is not running: Julia ▸ Restart".into();
            return;
        }
        self.fig_wait = true;
        self.aside("Main.JuliaLabServer.fig_props()", false);
    }

    /// Figure ▸ Export figure…: ask where (PDF, SVG or PNG), then save the current figure with CairoMakie.
    fn export_figure(&mut self, to: Option<PathBuf>) {
        let dir = self.docs.get(self.cur).and_then(|d| d.path.as_ref()).and_then(|p| p.parent().map(Path::to_path_buf));
        let path = to.or_else(|| {
            let mut d = rfd::FileDialog::new().set_file_name("figure.pdf")
                .add_filter("PDF (vector)", &["pdf"]).add_filter("SVG (vector)", &["svg"]).add_filter("PNG (300 dpi)", &["png"]);
            if let Some(dir) = dir {
                d = d.set_directory(dir);
            }
            d.save_file()
        });
        let Some(mut path) = path else { return };
        if !matches!(path.extension().and_then(|e| e.to_str()).map(str::to_lowercase).as_deref(), Some("pdf" | "svg" | "png")) {
            path.set_extension("pdf");
        }
        let code = format!("Main.JuliaLabServer.fig_save({})", crate::plotfig::jl_str(&path.display().to_string()));
        self.aside(&code, true);
    }

    /// The Edit figure window (as MATLAB's figure Property Editor): the current Makie figure's
    /// title, labels, limits, grid, line width, legend place and size; Apply sends them to Julia.
    fn figure_window(&mut self, ctx: &egui::Context) {
        let Some(mut f) = self.fig.take() else { return };
        let mut open = true;
        let (mut apply, mut close, mut export) = (false, false, false);
        egui::Window::new("✎ Edit figure").id(egui::Id::new("ide_fig_edit")).open(&mut open).collapsible(false).resizable(false)
            .default_pos(ctx.content_rect().center() - vec2(230.0, 240.0)).show(ctx, |ui| {
            ui.label(RichText::new("The current Makie figure (the last one drawn). Labels with $…$ are LaTeX: $\\omega$ [rad/s].").small().weak());
            egui::Grid::new("ide_fig_grid").num_columns(2).spacing([12.0, 6.0]).show(ui, |ui| {
                ui.label("Size");
                ui.horizontal(|ui| {
                    ui.add(egui::DragValue::new(&mut f.w).range(100.0..=4000.0).speed(2.0));
                    ui.label("×");
                    ui.add(egui::DragValue::new(&mut f.h).range(100.0..=4000.0).speed(2.0));
                    ui.label(RichText::new("(Makie units: px on screen, pt in a PDF)").small().weak());
                });
                ui.end_row();
                if f.legend != "none" {
                    ui.label("Legend");
                    const PLACES: [(&str, &str); 5] = [("right/top", "Top right"), ("left/top", "Top left"), ("right/bottom", "Bottom right"),
                                                       ("left/bottom", "Bottom left"), ("hidden", "Hidden")];
                    let shown = PLACES.iter().find(|p| p.0 == f.legend).map_or("As placed", |p| p.1);
                    egui::ComboBox::from_id_salt("ide_fig_legend").selected_text(shown).show_ui(ui, |ui| {
                        for (k, t) in PLACES {
                            ui.selectable_value(&mut f.legend, k.to_string(), t);
                        }
                    });
                    ui.end_row();
                }
            });
            let n = f.axes.len();
            if n == 0 {
                ui.label(RichText::new("This figure has no Axis (e.g. only a 3-D scene): only its size can change.").weak());
            }
            for (k, a) in f.axes.iter_mut().enumerate() {
                ui.separator();
                if n > 1 {
                    ui.label(RichText::new(format!("Axis {} of {n}{}", k + 1, if a.title.is_empty() { String::new() } else { format!(": {}", a.title) })).strong());
                }
                egui::Grid::new(("ide_fig_axis", k)).num_columns(2).spacing([12.0, 5.0]).show(ui, |ui| {
                    for (label, v) in [("Title", &mut a.title), ("x label", &mut a.xlabel), ("y label", &mut a.ylabel)] {
                        ui.label(label);
                        ui.add(egui::TextEdit::singleline(v).desired_width(260.0));
                        ui.end_row();
                    }
                    for (label, on, l) in [("x limits", &mut a.xfix, &mut a.x), ("y limits", &mut a.yfix, &mut a.y)] {
                        ui.label(label);
                        ui.horizontal(|ui| {
                            ui.checkbox(on, "Fixed").on_hover_text("Off: the axis fits its data");
                            ui.add_enabled_ui(*on, |ui| {
                                let sp = ((l[1] - l[0]).abs() / 200.0).max(1e-6);
                                ui.label("from");
                                ui.add(egui::DragValue::new(&mut l[0]).speed(sp).max_decimals(6));
                                ui.label("to");
                                ui.add(egui::DragValue::new(&mut l[1]).speed(sp).max_decimals(6));
                            });
                            if *on && l[1] <= l[0] {
                                ui.label(RichText::new("⚠ 'to' must be above 'from'").small().color(pal().warn));
                            }
                        });
                        ui.end_row();
                    }
                    ui.label("Grid");
                    ui.checkbox(&mut a.grid, "Show the grid");
                    ui.end_row();
                    if a.lw > 0.0 {
                        ui.label("Line width");
                        ui.add(egui::DragValue::new(&mut a.lw).range(0.25..=12.0).speed(0.05).max_decimals(2))
                            .on_hover_text("Every line of this axis");
                        ui.end_row();
                    }
                });
            }
            ui.separator();
            ui.horizontal(|ui| {
                apply = ui.button("Apply").on_hover_text("Change the figure (its window updates)").clicked();
                if ui.button("Apply and close").clicked() {
                    (apply, close) = (true, true);
                }
                export = ui.button("💾 Export…").on_hover_text("Apply, then save the figure as PDF, SVG or PNG").clicked();
                if ui.button("Close").clicked() {
                    close = true;
                }
            });
            ui.label(RichText::new("The script is not changed: to keep the changes, copy them into it (Figure ▸ Edit figure is for a quick fix).")
                .small().weak());
        });
        if apply || export {
            let code = f.apply_code();
            self.aside(&code, true);
            let mut sent = f.clone();
            sent.sent = None;
            f.sent = Some(Box::new(sent));
        }
        if export {
            self.export_figure(None);
        }
        if open && !close {
            self.fig = Some(f);
        }
    }

    fn dialogs(&mut self, ctx: &egui::Context) {
        self.figure_window(ctx);
        if let Some(from_lab) = self.quit_ask {
            let names: Vec<String> = self.docs.iter().filter(|d| d.dirty() && !(d.path.is_none() && d.text.trim().is_empty()))
                .map(|d| d.name()).collect();
            egui::Window::new("Close Julia Editor").collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    if from_lab {
                        ui.label("KinetusLab has closed, so Julia Editor closes too.");
                    }
                    ui.label(format!("Save the changes to {}?", names.join(", ")));
                    ui.horizontal(|ui| {
                        if ui.button("Save all and close").clicked() {
                            let mut ok = true;
                            for i in 0..self.docs.len() {
                                if self.docs[i].dirty() && !(self.docs[i].path.is_none() && self.docs[i].text.trim().is_empty()) {
                                    self.cur = i;
                                    if !self.save(false) {
                                        ok = false;
                                        break;
                                    }
                                }
                            }
                            if ok {
                                self.remember_tabs();
                                self.quit_ask = None;
                                self.quitting = true;
                                ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                            }
                        }
                        if ui.button("Close without saving").clicked() {
                            self.quit_ask = None;
                            self.quitting = true;
                            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
                        }
                        if ui.button("Keep Julia Editor open").clicked() {
                            self.quit_ask = None;
                        }
                    });
                });
        }
        if let Some(i) = self.outside {
            let name = self.docs.get(i).map(|d| d.name()).unwrap_or_default();
            egui::Window::new("The file was changed outside").collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    ui.label(format!("Another program changed {name} after it was opened here, and you changed it here too."));
                    ui.horizontal(|ui| {
                        if ui.button("Save mine as…").on_hover_text("Keep both: your text goes to another file").clicked() {
                            self.outside = None;
                            self.cur = i;
                            self.save(true);
                        }
                        if ui.button("Overwrite the file").on_hover_text("Your text replaces the other program's changes").clicked() {
                            self.outside = None;
                            self.cur = i;
                            // the changes on disk are known now
                            if let Some(t) = self.docs.get(i).and_then(|d| d.changed_outside()) {
                                self.docs[i].saved = t;
                            }
                            self.save(false);
                        }
                        if ui.button("Load the file").on_hover_text("Your changes in this tab are lost").clicked() {
                            self.outside = None;
                            if let Some(d) = self.docs.get_mut(i) {
                                d.text = d.saved.clone();
                                d.follow_disk();
                            }
                        }
                        if ui.button("Cancel").clicked() {
                            self.outside = None;
                        }
                    });
                });
        }
        if let Some(i) = self.confirm_close {
            let name = self.docs.get(i).map(|d| d.name()).unwrap_or_default();
            egui::Window::new("Unsaved changes").collapsible(false).resizable(false).anchor(egui::Align2::CENTER_CENTER, [0.0, 0.0])
                .show(ctx, |ui| {
                    ui.label(format!("Save the changes to {name}?"));
                    ui.horizontal(|ui| {
                        if ui.button("Save").clicked() {
                            self.cur = i;
                            if self.save(false) {
                                self.close_doc(i, true);
                            }
                            self.confirm_close = None;
                        }
                        if ui.button("Don't save").clicked() {
                            self.close_doc(i, true);
                            self.confirm_close = None;
                        }
                        if ui.button("Cancel").clicked() {
                            self.confirm_close = None;
                        }
                    });
                });
        }
        if self.show_settings {
            let mut open = true;
            let mut apply = false;
            egui::Window::new("Julia settings").open(&mut open).resizable(false).show(ctx, |ui| {
                ui.label("Julia executable");
                ui.text_edit_singleline(&mut self.cfg_edit.julia);
                ui.label("Julia project (an environment with KinetusLab installed)");
                ui.text_edit_singleline(&mut self.cfg_edit.project);
                ui.horizontal(|ui| {
                    if ui.button("Defaults").clicked() {
                        self.cfg_edit = JuliaConfig::detect();
                    }
                    if ui.button(RichText::new("Apply and restart Julia").strong()).clicked() {
                        apply = true;
                    }
                });
                ui.label(RichText::new("The same setting as the Analysis window's Control (Julia) page.").small().weak());
            });
            if apply {
                self.cfg = self.cfg_edit.clone();
                if let Ok(v) = serde_json::to_value(&self.cfg) {
                    super::write_setting("julia", v);
                }
                self.restart_julia();
                open = false;
            }
            self.show_settings = open;
        }
        if self.show_keys {
            egui::Window::new("Keyboard shortcuts").open(&mut self.show_keys).default_size([560.0, 560.0]).vscroll(true)
                .show(ctx, super::common::shortcuts_ui);
        }
        if self.show_about {
            super::about::window(ctx, &mut self.show_about, &super::about::JULIA_EDITOR, "", &self.julia_version);
        }
        self.updates.show(ctx);
        if self.show_help {
            egui::Window::new("Julia Editor help").open(&mut self.show_help).default_size([720.0, 680.0]).vscroll(true).show(ctx, |ui| {
                for (h, b) in HELP {
                    ui.label(RichText::new(*h).strong().size(15.0));
                    ui.label(*b);
                    if *h == "For MATLAB users" {
                        matlab_table(ui);
                    }
                    ui.add_space(6.0);
                }
            });
        }
    }

    fn screenshot(&mut self, ui: &mut Ui) {
        let Some((path, frames, requested)) = &mut self.shot else { return };
        ui.ctx().request_repaint();
        let img = ui.input(|i| i.raw.events.iter().find_map(|e| match e {
            egui::Event::Screenshot { image, .. } => Some(image.clone()),
            _ => None,
        }));
        if let Some(img) = img {
            if let Ok(f) = std::fs::File::create(&*path) {
                let mut enc = png::Encoder::new(std::io::BufWriter::new(f), img.size[0] as u32, img.size[1] as u32);
                enc.set_color(png::ColorType::Rgba);
                enc.set_depth(png::BitDepth::Eight);
                if let Ok(mut w) = enc.write_header() {
                    let _ = w.write_image_data(img.as_raw());
                }
            }
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Close);
            return;
        }
        // count the frames Julia has been idle (the workspace arrives just after the run ends)
        let idle = self.ready && (self.busy.is_none() || self.paused.is_some()) && self.queue.is_empty() && self.test_code.is_none() && self.warm.is_none()
            && self.pluto.state != PlutoState::Starting && !self.fig_wait && self.fig_hook.is_none();
        // MUJOCO_LAB_SHOT_WARM=1: the shot during the warm-up (its progress bar), from step 2 on
        let idle = idle || (std::env::var_os("MUJOCO_LAB_SHOT_WARM").is_some()
            && self.ready && self.warm.is_some());
        *frames = if idle { *frames + 1 } else { 0 };
        if *frames > 60 && !*requested && super::has_size(ui.ctx(), ui.ctx().viewport_id()) {
            *requested = true;
            ui.ctx().send_viewport_cmd(egui::ViewportCommand::Screenshot(Default::default()));
        }
    }
}

impl Ide {
    /// Commands from KinetusLab (see `ide_link`).
    fn poll_link(&mut self, ctx: &egui::Context) {
        use super::ide_link::{BUSY, IDLE, IdeCmd, STARTING};
        let Some(l) = &self.link else { return };
        let st = if !self.ready { STARTING } else if self.busy.is_some() || !self.queue.is_empty() { BUSY } else { IDLE };
        l.state.store(st, std::sync::atomic::Ordering::Relaxed);
        let cmds: Vec<IdeCmd> = l.rx.try_iter().collect();
        for c in cmds {
            match c {
                IdeCmd::Open(p) | IdeCmd::Run(Some(p)) if !Path::new(&p).is_file() => {
                    self.status = format!("KinetusLab asked for {p}, which does not exist");
                }
                IdeCmd::Open(p) => {
                    self.open_or_reload(Path::new(&p));
                    self.status = format!("Opened {} from KinetusLab", plain(Path::new(&p)));
                    focus(ctx);
                }
                IdeCmd::Run(p) => {
                    if let Some(p) = p {
                        self.open_or_reload(Path::new(&p));
                    }
                    self.mode = Mode::Edit;
                    self.run_file();
                }
                IdeCmd::Stop => {
                    if self.busy.is_some() {
                        self.interrupt(true);
                    }
                }
                IdeCmd::Focus => focus(ctx),
                IdeCmd::Quit => self.request_quit(ctx, true),
            }
        }
    }

    /// Close Julia Editor (its window's ✕, File ▸ Close Julia Editor, or KinetusLab closing): at once
    /// when every file is saved, otherwise after asking about the unsaved ones.
    /// A file with unsaved changes (an empty Untitled tab does not count).
    fn unsaved(&self) -> bool {
        self.docs.iter().any(|d| d.dirty() && !(d.path.is_none() && d.text.trim().is_empty()))
    }

    fn request_quit(&mut self, ctx: &egui::Context, from_lab: bool) {
        if self.quitting {
            return;
        }
        if self.unsaved() {
            self.quit_ask = Some(from_lab);
            focus(ctx);
        } else {
            self.quitting = true;
            ctx.send_viewport_cmd(egui::ViewportCommand::Close);
        }
    }

    /// Open `p` in a tab; a tab that already shows it (with no unsaved edits) is reloaded from disk.
    fn open_or_reload(&mut self, p: &Path) {
        if let Some(i) = self.docs.iter().position(|d| d.path.as_deref() == Some(p)) {
            self.docs[i].follow_disk();
            self.cur = i;
            self.mode = Mode::Edit;
        } else {
            self.open_file(p);
        }
    }
}

fn focus(ctx: &egui::Context) {
    ctx.send_viewport_cmd(egui::ViewportCommand::Minimized(false));
    ctx.send_viewport_cmd(egui::ViewportCommand::Focus);
}

/// Command line: `julia_editor [--run] [file.jl]`.
fn args() -> (bool, Option<PathBuf>) {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let run = a.iter().any(|x| x == "--run");
    let file = a.iter().find(|x| !x.starts_with("--")).map(PathBuf::from).filter(|p| p.is_file())
        // the whole path: Julia works in the editor's folder, not in the terminal's
        .map(|p| std::fs::canonicalize(&p).map(|c| PathBuf::from(plain(&c))).unwrap_or(p));
    (run, file)
}

impl eframe::App for Ide {
    fn ui(&mut self, ui: &mut Ui, _frame: &mut eframe::Frame) {
        super::taskbar::tag("Julia Editor — ", None, super::taskbar::ICON_JULIA_LAB);
        let ctx0 = ui.ctx().clone();
        self.poll_link(&ctx0);
        // the window's ✕ (or File ▸ Close Julia Editor) with unsaved files: ask first
        if ui.input(|i| i.viewport().close_requested()) && !self.quitting && self.shot.is_none() {
            if self.unsaved() {
                ctx0.send_viewport_cmd(egui::ViewportCommand::CancelClose);
                self.quit_ask = Some(false);
            }
        }
        self.poll_julia();
        self.poll_pluto();
        // the tab shown follows a file changed by another program, as long as it has no edits
        if self.disk_seen.elapsed().as_secs_f32() > 2.0 {
            self.disk_seen = std::time::Instant::now();
            if let Some(d) = self.docs.get_mut(self.cur) {
                if d.follow_disk() {
                    self.status = format!("{} was changed outside Julia Editor: loaded again", d.name());
                }
            }
        }
        self.screenshot(ui);
        self.poll_app();
        if self.splash.is_some() {
            let mut drawn = false;
            egui::CentralPanel::default().frame(egui::Frame::NONE).show(ui, |ui| drawn = self.splash_ui(ui));
            if drawn {
                return;
            }
        }
        self.shortcuts(ui);
        let ctx = ui.ctx().clone();
        // remember the interface size (Ctrl + / Ctrl − / Ctrl 0 or View ▸ Font size)
        let z = ctx.zoom_factor();
        if (z - self.saved_zoom).abs() > 1e-3 && !ctx.input(|i| i.pointer.any_down()) {
            self.saved_zoom = z;
            if self.shot.is_none() {
                super::write_setting("ide_zoom", serde_json::Value::from(z as f64));
            }
        }
        egui::Panel::top("ide_menu").show(ui, |ui| {
            self.menu(ui);
            // the window strip on its own row, as in KinetusLab's windows (N11: in the toolbar's row it
            // ran under the Mode buttons on a laptop); Julia Editor is the filled chip
            ui.add_space(2.0);
            if let Some(what) = super::window_strip(ui, "julia", &[]) {
                self.open_program(what);
            }
            ui.add_space(1.0);
            ui.separator();
            self.toolbar(ui);
            ui.add_space(2.0);
        });
        egui::Panel::bottom("ide_status").show(ui, |ui| {
            ui.horizontal(|ui| {
                let (txt, col) = match (&self.session, self.ready, self.busy.is_some()) {
                    (None, _, _) => ("● Julia stopped".to_string(), pal().bad),
                    (Some(_), false, _) => ("● Julia starting".to_string(), pal().warn),
                    (Some(_), true, true) => (format!("● Julia {} {}", self.julia_version, if self.paused.is_some() { "paused" } else { "busy" }), pal().warn),
                    (Some(_), true, false) => (format!("● Julia {}", self.julia_version), pal().ok),
                };
                ui.label(RichText::new(txt).color(col).strong());
                ui.separator();
                if !self.progress_bar(ui) {
                    ui.label(&self.status);
                }
            });
        });
        let w = ui.available_width();
        egui::Panel::left("ide_left").resizable(true).default_size((w * 0.22).clamp(240.0, 340.0)).min_size(200.0).show(ui, |ui| {
            ui.add_space(4.0);
            self.folder_pane(ui);
            self.workspace_pane(ui);
        });
        egui::CentralPanel::default().show(ui, |ui| {
            let h = ui.available_height();
            // the Command Window starts at 1/4 of the height (also while the window grows to full size);
            // once the user drags the divider their size is kept for this run
            let top_default = h * 0.75;
            let top_id = egui::Id::new("ide_top");
            if self.split_auto.is_some() {
                ui.ctx().data_mut(|d| d.remove::<egui::containers::panel::PanelState>(top_id));
            }
            egui::Panel::top(top_id).resizable(true).default_size(top_default).min_size(120.0).max_size(h - 140.0)
                .show(ui, |ui| match self.mode {
                    Mode::Edit => self.editor(ui),
                    Mode::Pluto => {
                        egui::ScrollArea::vertical().id_salt("pluto_pane").auto_shrink(false).show(ui, |ui| self.pluto_pane(ui));
                    }
                });
            if let Some((h0, size0)) = self.split_auto {
                let now = egui::containers::panel::PanelState::load(ui.ctx(), top_id).map_or(0.0, |s| s.size().y);
                // the same height to share but another panel size: the user is dragging the divider
                self.split_auto = if (h - h0).abs() < 0.5 && size0 > 0.0 && (now - size0).abs() > 0.5 { None } else { Some((h, now)) };
            }
            ui.add_space(4.0);
            self.command_window(ui);
        });
        self.dialogs(&ctx);
        self.viewer_windows(&ctx);
        self.remember_tabs();
        if self.busy.is_some() {
            ctx.request_repaint_after(Duration::from_millis(250));
        }
    }
}

/// The code font in use (a name from `CODE_FONTS` or a file path; empty = Consolas) and the last
/// font that could not be used, with the reason.
static CODE_FONT: std::sync::Mutex<(String, String)> = std::sync::Mutex::new((String::new(), String::new()));

/// Use a code font (a name from `CODE_FONTS` or a .ttf / .otf path); `save` writes it to the settings.
/// A font that cannot be used leaves the current one and keeps the reason for the menu.
fn choose_code_font(ctx: &egui::Context, setting: &str, save: bool) {
    let res = match super::code_font_path(setting) {
        Some(p) => super::set_code_font(ctx, Some(&p)),
        None => Err(format!("{setting}: not found")),
    };
    let mut cf = CODE_FONT.lock().unwrap();
    match res {
        Ok(()) => {
            *cf = (setting.to_string(), String::new());
            if save {
                super::write_setting("ide_code_font", serde_json::Value::from(setting));
            }
        }
        Err(e) => cf.1 = e,
    }
}

/// The code font menu: the monospace fonts installed here and "Other font file…".
fn code_font_ui(ui: &mut Ui) {
    let (cur, err) = CODE_FONT.lock().unwrap().clone();
    let shown = if cur.is_empty() { "Consolas".to_string() } else {
        std::path::Path::new(&cur).file_name().and_then(|s| s.to_str()).filter(|_| cur.contains(['/', '\\'])).unwrap_or(&cur).to_string()
    };
    let mut pick: Option<String> = None;
    // a drop-down that works inside the View / Aa menus: a sub-menu drawn as a combo box (an
    // egui ComboBox cannot open inside a menu: it showed only Consolas)
    let fonts = super::code_fonts();
    let btn = egui::Button::new(RichText::new(&shown).family(egui::FontFamily::Monospace)).right_text("⏷")
        .frame(true).min_size(vec2(230.0, 26.0));
    // framed like a combo box (menus draw their buttons without a frame)
    let v = ui.visuals().clone();
    let (fill, line) = (v.extreme_bg_color, v.widgets.noninteractive.bg_stroke.color);
    let ws = &mut ui.visuals_mut().widgets;
    for w in [&mut ws.inactive, &mut ws.hovered, &mut ws.open] {
        w.weak_bg_fill = fill;
        w.bg_stroke = egui::Stroke::new(1.0, line);
    }
    let r = egui::containers::menu::SubMenuButton::from_button(btn).ui(ui, |ui| {
        *ui.visuals_mut() = v.clone();
        ui.set_min_width(230.0);
        for (name, _) in &fonts {
            if ui.add(egui::Button::selectable(shown == *name, *name)).clicked() {
                pick = Some(name.to_string());
            }
        }
        if !fonts.iter().any(|(n, _)| *n == shown) {
            let _ = ui.add(egui::Button::selectable(true, format!("{shown} (font file)")));
        }
        ui.separator();
        if ui.button("Other font file…").on_hover_text("A monospace .ttf or .otf file, e.g. JuliaMono").clicked() {
            pick = rfd::FileDialog::new().add_filter("Font", &["ttf", "otf"]).set_title("Code font").pick_file()
                .map(|p| p.display().to_string());
        }
    });
    *ui.visuals_mut() = v;
    r.0.on_hover_text("Choose the font of the editor and command window");
    if let Some(p) = pick {
        choose_code_font(ui.ctx(), &p, true);
    }
    if !err.is_empty() {
        ui.label(RichText::new(format!("Not used: {err}")).small().color(theme::pal().bad));
    }
    ui.label(RichText::new("Symbols the font lacks (θ, ∈, ≈ …) come from Segoe UI Symbol").small().weak());
}

/// View ▸ Font size and theme (also the toolbar's Aa menu): the code font of the editor and the
/// command window, the size of the whole interface, and the colour theme. Saved for the next start.
fn appearance(ui: &mut Ui) {
    ui.set_min_width(250.0);
    ui.label(RichText::new("Code font (editor and command window)").strong());
    code_font_ui(ui);
    ui.add_space(4.0);
    ui.label(RichText::new("Font size (editor and command window)").strong());
    let mut fs = jl_syntax::code_size();
    let mut changed = false;
    ui.horizontal(|ui| {
        if ui.button("A−").on_hover_text("Smaller").clicked() {
            fs -= 1.0;
            changed = true;
        }
        changed |= ui.add(egui::Slider::new(&mut fs, 8.0..=36.0).step_by(0.5).suffix(" pt")).changed();
        if ui.button("A+").on_hover_text("Larger").clicked() {
            fs += 1.0;
            changed = true;
        }
    });
    if changed {
        jl_syntax::set_code_size(fs);
        super::write_setting("ide_code_size", serde_json::Value::from(jl_syntax::code_size() as f64));
    }
    ui.add_space(4.0);
    ui.label(RichText::new("Interface size (menus, panes, everything)").strong());
    let mut z = ui.ctx().zoom_factor() * 100.0;
    ui.horizontal(|ui| {
        if ui.add(egui::Slider::new(&mut z, 60.0..=250.0).step_by(5.0).suffix(" %")).changed() {
            ui.ctx().set_zoom_factor(z / 100.0);
        }
    });
    ui.label(RichText::new("Also Ctrl + / Ctrl − / Ctrl 0").small().weak());
    if ui.button("Reset sizes").clicked() {
        jl_syntax::set_code_size(jl_syntax::DEFAULT_CODE_SIZE);
        super::write_setting("ide_code_size", serde_json::Value::from(jl_syntax::DEFAULT_CODE_SIZE as f64));
        ui.ctx().set_zoom_factor(1.0);
    }
    ui.separator();
    ui.label(RichText::new("Theme").strong());
    let cur = theme::current();
    for t in theme::Theme::ALL {
        if ui.radio(cur == t, t.label()).clicked() {
            theme::apply(ui.ctx(), t);
            super::save_theme(t);
        }
    }
    ui.label(RichText::new("The theme is shared with KinetusLab (it applies there at its next start).").small().weak());
}

const HELP: &[(&str, &str)] = &[
    ("Julia Editor",
     "KinetusLab's Julia editor and command window, laid out like MATLAB: the current folder and the workspace on the left, the editor \
      above the command window. The command window is Julia's own REPL in a terminal (the KinetusLab toolbox is loaded for \
      you): type Julia and press Enter; Shift+Enter starts a new line, Tab completes names (\\alpha Tab types α), ↑/↓ recall \
      earlier commands and Ctrl+R searches them, ? opens help, ] the package manager and ; a shell (Backspace leaves them), \
      clc clears the window. Ctrl+C stops the running code, or copies when text is selected; Ctrl+V pastes. GLMakie \
      loads in the background while you work (the status bar shows it). Aa (toolbar) or View sets the font size, the interface size and the \
      theme; they are kept for the next start."),
    ("Running code",
     "▶ Run (F5) saves and runs the whole file. Split a script into sections with lines that start with ## and \
      run the section the cursor is in with Ctrl+Enter — change a gain and run only that part. F9 runs the selected \
      code or the current line. Results and errors appear in the command window; variables appear in the workspace \
      (click a name to show its value). ■ Stop (or Ctrl+C in the command window) stops \
      the code and keeps the variables; press ■ again if the code does not stop: that restarts Julia and clears the workspace."),
    ("Finding a mistake: red dots",
     "Click left of a line number (or press F12) to set a red dot, then ▶ Run. Julia pauses before that line runs: the line is \
      highlighted, the workspace shows the variables of the function it is in, and the command window asks debug> — type a variable \
      or any Julia there; b = 3 changes b. Go on with → Step (F10, the next line), ↓ Step in (F11, into your function that \
      the line calls), ↑ Step out (Shift+F11), ▶ Continue (F5, to the next red dot) or ■ Stop (Shift+F5). A red dot inside a controller \
      also pauses when simulate(plant, controller) calls it. While red dots are set, long loops in your own code run slower \
      (about 20 times): Run ▸ Clear all red dots when you are done. MATLAB's dbstep, dbstep in, dbstep out, dbcont, dbstack \
      and dbquit work at debug> too."),
    ("Driving KinetusLab",
     "The toolbar (and the Apps menu) opens the other programs, each with its own icon — \
      KinetusLab (the block diagram), Analysis, Model Editor and Scopes; it starts KinetusLab when it is not \
      running. In Julia, lab = connect_lab() connects to it, m = lab_model(lab) loads the \
      model the app shows, show_model!(lab, m) makes the app show another model, animate!(lab, plant, controller; T) \
      runs a simulation live in the app's 3-D view and plots it there, show!(lab, simulate(…)) sends a result, \
      lab_plot!(lab, t, v) plots any signal and status!(lab, text) writes in the app's status bar. The examples \
      (File ▸ Examples) show the whole workflow."),
    ("For MATLAB users",
     "using ControlSystemsBase gives the Control System Toolbox names. Results are matrices (1×N, 1×1×N): \
      wrap them in vec(…) to plot. Figures need using GLMakie first. The table of commands is in the KinetusLab.jl manual (Help menu), chapter 9."),
    ("📈 Figures (Makie)",
     "using GLMakie (once per session: it takes a few seconds) draws figures in their own windows, like MATLAB \
      figures: scroll to zoom, right-drag to pan, Ctrl+click to reset. Typed in the command window, bodeplot(G) or \
      plot(res) opens a window by itself; a script calls display(fig). Julia ▸ Close figures closes them all. \
      Every figure uses LaTeX (Computer Modern) fonts: set_theme!(theme_latexfonts()). For a report or a paper, \
      using CairoMakie; CairoMakie.activate!(); set_theme!(paper_theme()); save(\"fig.pdf\", fig) writes a vector \
      PDF one journal column wide (save(\"fig.svg\", fig) and .png too). On a PC without OpenGL (Remote Desktop, \
      a virtual machine) the command window saves the figure as figure_1.pdf and .png with CairoMakie instead. \
      Julia ▸ Edit figure… changes the current figure's title, labels ($…$ is LaTeX), limits, grid, line width, \
      legend and size; Julia ▸ Export figure… saves it as PDF, SVG (vector) or PNG (300 dpi). \
      File ▸ Examples ▸ 06_plots.jl shows them all."),
    ("🔬 Identification and studies",
     "Excitation signals for simulate(p, u; T): multisine((1:30) .* 0.1; amplitude = 0.5) (Schroeder phases, low \
      peak), prbs(8; Ts = 0.02) (maximum-length sequence) and chirp(f0 = 0.1, f1 = 5, T = 20). frf(res; freqs = u) \
      measures the frequency response over whole periods (H.f, H.mag_db, H.phase_deg): compare it with \
      bode(ss(linearize(p))). Parameters: KinetusLab.field(m, :body_mass) reads a copy, set_param!(m, :body_mass, \"pole\", 0.2) \
      changes the model, with_params(p; dof_damping = \"x\" => 0.5) returns a changed copy. A real loop: \
      simulate(…; noise = 0.002, rng = Xoshiro(1)) adds sensor noise (res.ym is what the controller measured), \
      delay = 1 applies u one sample later. write_csv(res, \"run.csv\") saves a run with a # header naming the \
      model (and the SHA-1 of its file), h, Ts and the integrator. File ▸ Examples ▸ 07_identification.jl."),
    ("📓 Pluto notebook mode",
     "Pluto notebooks run in your web browser and are reactive: change a value and every cell that uses it runs \
      again. + New notebook writes a notebook that uses KinetusLab.jl and drives KinetusLab; double-click a notebook \
      in the current folder (or Open notebook) to open it in Pluto. Notebooks are .jl files you can keep and hand in. \
      Every notebook uses the examples environment (KinetusLab, ControlSystemsBase, the Makie packages): there is no \
      environment per notebook, so Pluto's package manager is off."),
];

/// MATLAB → Julia, one row per function (the Help's "For MATLAB users", F219 / UX #10).
pub const MATLAB_ROWS: &[(&str, &str)] = &[
    ("s = tf('s'); G = 1/(s^2+2*s+5)", "s = tf(\"s\"); G = 1/(s^2 + 2s + 5)"),
    ("tf(num, den), ss(A, B, C, D)", "tf(num, den), ss(A, B, C, D)"),
    ("pid(Kp, Ki, Kd, Tf)", "C = Kp + Ki/s + Kd*s/(Tf*s + 1)"),
    ("feedback(G*C, 1)", "feedback(G*C)"),
    ("[y, t] = step(G, 5)", "y, t, x = step(G, 5); vec(y)"),
    ("[y, t] = impulse(G, 5)", "y, t, x = impulse(G, 5; method = :zoh); vec(y)  (or C·exp(A·t)·B)"),
    ("stepinfo(G)", "stepinfo(step(G, 5))  (final value = last sample: compare dcgain(G))"),
    ("[Gm, Pm, Wcg, Wcp] = margin(L)", "mg = margin(L); mg.gm[1], mg.pm[1], mg.wgm[1], mg.wpm[1]"),
    ("allmargin(L)", "margin(L; allMargins = true)"),
    ("[mag, ph, w] = bode(G, w)", "mag, ph, w = bode(G, w); vec(mag)"),
    ("pole(G), zero(G)", "poles(G), tzeros(G)"),
    ("damp(G)", "damp(G); dampreport(G) prints the table"),
    ("dcgain, lqr, place, ctrb, obsv", "the same names"),
    ("c2d(G, Ts, 'zoh')", "c2d(G, Ts, :zoh)"),
    ("bandwidth(G)", "none (KinetusLab's Frequency page gives it)"),
    ("linearize (Simulink)", "lin = linearize(Plant(m)); ss(lin)"),
    ("minreal(tf(linsys))", "tf(lin)  (not tf(ss(lin)): that keeps 1e-14 terms, PM = 414°)"),
    ("bode(G), margin(L) (plot)", "bodeplot(G), marginplot(L)"),
    ("step, impulse, nyquist, rlocus, pzmap", "stepplot(G, 5), impulseplot(G), nyquistplot(L), rlocusplot(L), pzmap(G)"),
    ("hold on", "bodeplot([G1, G2])"),
    ("nichols, sigma", "not available (the figures are Makie, not Plots)"),
];

fn matlab_table(ui: &mut Ui) {
    egui::Grid::new("help_matlab").striped(true).num_columns(2).spacing(vec2(14.0, 4.0)).show(ui, |ui| {
        ui.label(RichText::new("MATLAB").strong());
        ui.label(RichText::new("Julia (ControlSystemsBase, KinetusLab)").strong());
        ui.end_row();
        for (m, j) in MATLAB_ROWS {
            ui.label(RichText::new(*m).monospace());
            ui.add(egui::Label::new(RichText::new(*j).monospace()).wrap());
            ui.end_row();
        }
    });
}

/// Is the splash screen on (setting "ide_splash", on unless turned off)?
fn splash_on() -> bool {
    super::splash::setting_on("ide_splash")
}

/// Ask a running KinetusLab to show a window (`SHOW <what>` on its link). Err("") when no app
/// listens, Err(reason) when it answered with an error.
fn app_show(what: &str) -> Result<(), String> {
    let port: u16 = std::env::var("MUJOCO_LAB_LINK_PORT").ok().and_then(|v| v.parse().ok()).unwrap_or(crate::link::DEFAULT_PORT);
    let addr = std::net::SocketAddr::from(([127, 0, 0, 1], port));
    let mut s = std::net::TcpStream::connect_timeout(&addr, Duration::from_millis(200)).map_err(|_| String::new())?;
    let _ = s.set_read_timeout(Some(Duration::from_secs(3)));
    super::allow_foreground();
    writeln!(s, "SHOW {what}").map_err(|_| String::new())?;
    let mut reply = String::new();
    BufReader::new(s).read_line(&mut reply).map_err(|_| String::new())?;
    match reply.trim().strip_prefix("ERR") {
        Some(e) => Err(e.trim().to_string()),
        None => Ok(()),
    }
}

/// The command window's background: set apart from the editor's (between the editor's and the
/// panel's colour, tinted towards the theme's heading colour), so the two read as different places.
fn console_fill(v: &egui::Visuals) -> Color32 {
    let mix = |a: Color32, b: Color32, t: f32| {
        let l = |x: u8, y: u8| (x as f32 + (y as f32 - x as f32) * t).round() as u8;
        Color32::from_rgb(l(a.r(), b.r()), l(a.g(), b.g()), l(a.b(), b.b()))
    };
    mix(mix(v.extreme_bg_color, v.panel_fill, 0.55), pal().heading, 0.07)
}

/// Another Julia Editor of this port is starting (its window is up, but it does not listen yet): a named
/// mutex per port, held for the life of the process. True when one was already held.
fn another_starting() -> bool {
    #[cfg(windows)]
    {
        #[link(name = "kernel32")]
        unsafe extern "system" {
            fn CreateMutexW(attr: *const std::ffi::c_void, owner: i32, name: *const u16) -> isize;
            fn GetLastError() -> u32;
        }
        let name: Vec<u16> = format!("Local\\KinetusLab.JuliaLab.{}", super::ide_link::port()).encode_utf16().chain(Some(0)).collect();
        let h = unsafe { CreateMutexW(std::ptr::null(), 0, name.as_ptr()) };
        // ERROR_ALREADY_EXISTS; the handle stays open (released when this process ends)
        h != 0 && unsafe { GetLastError() } == 183
    }
    #[cfg(not(windows))]
    false
}

pub fn run() {
    // one Julia Editor: when one already runs, hand it the file and stop here. One that is still
    // starting (the first second or two, before it listens) is waited for, not doubled.
    let solo = std::env::var_os("MUJOCO_LAB_SCREENSHOT").is_some();
    if !solo && another_starting() {
        let t0 = std::time::Instant::now();
        while super::ide_link::send("PING").is_err() && t0.elapsed() < Duration::from_secs(20) {
            std::thread::sleep(Duration::from_millis(250));
        }
    }
    if !solo && super::ide_link::send("PING").is_ok() {
        let (run, file) = args();
        let file = file.map(|p| plain(&p));
        let cmd = match (run, file) {
            (true, Some(f)) => format!("RUN {f}"),
            (false, Some(f)) => format!("OPEN {f}"),
            _ => "FOCUS".into(),
        };
        if super::ide_link::send(&cmd).is_ok() {
            return;
        }
    }
    let mut viewport = egui::ViewportBuilder::default();
    if let Some(icon) = super::program_icon(super::Icon::JuliaLab) {
        viewport = viewport.with_icon(icon);
    }
    let size = std::env::var("MUJOCO_LAB_SIZE").ok()
        .and_then(|v| v.split_once('x').and_then(|(w, h)| Some([w.trim().parse::<f32>().ok()?, h.trim().parse::<f32>().ok()?])))
        .unwrap_or([1500.0, 920.0]);
    // the splash screen (View ▸ Show the splash screen at start; MUJOCO_LAB_IDE_SPLASH=0/1/hold for tests)
    let (splash, hold) = super::splash::wanted("MUJOCO_LAB_IDE_SPLASH", "ide_splash");
    let viewport = viewport.with_title("Julia Editor — KinetusLab");
    let viewport = if splash {
        viewport.with_inner_size(super::splash::SIZE).with_decorations(false).with_resizable(false)
    } else {
        // N3: full screen (maximized) unless a test sets the size or takes a screenshot
        let full = std::env::var_os("MUJOCO_LAB_SIZE").is_none() && std::env::var_os("MUJOCO_LAB_SCREENSHOT").is_none();
        viewport.with_inner_size(size).with_min_inner_size([800.0, 520.0]).with_maximized(full)
    };
    let opts = eframe::NativeOptions { viewport, centered: true, ..Default::default() };
    let sp = splash.then_some((size, hold));
    super::updates::at_start(crate::update::Part::Editor, crate::update::EDITOR_VERSION);
    let r = eframe::run_native("Julia Editor", opts, Box::new(move |cc| Ok(Box::new(Ide::new(cc, sp)))));
    super::updates::restart_if_asked();
    if let Err(e) = r {
        eprintln!("Julia Editor failed to start: {e}");
        let _ = rfd::MessageDialog::new().set_level(rfd::MessageLevel::Error).set_title("Julia Editor")
            .set_description(format!("Julia Editor could not start:\n\n{e}")).show();
    }
}

#[cfg(test)]
mod dot_tests {
    use super::{Doc, code_line, moved_dots};

    /// A file with Windows line ends keeps them; a new one has \n.
    #[test]
    fn line_ends_stay() {
        let mut d = Doc { path: None, text: "a\nb\n".into(), saved: String::new(), crlf: true, untitled: 0, cursor: None, dots: vec![] };
        assert_eq!(d.for_disk(), "a\r\nb\r\n");
        d.crlf = false;
        assert_eq!(d.for_disk(), "a\nb\n");
    }

    /// Replace goes to the next match after the text put in, also when that text contains the word looked for.
    #[test]
    fn replace_goes_on_after_its_own_text() {
        let (mut t, with) = ("kp = 1; y = kp * e; kp".to_string(), "kp2");
        let mut cur = Some(0);
        for want in ["kp2 = 1; y = kp * e; kp", "kp2 = 1; y = kp2 * e; kp", "kp2 = 1; y = kp2 * e; kp2"] {
            let (a, b) = super::find_matches(&t, "kp", true, false)[cur.unwrap()];
            t.replace_range(a..b, with);
            assert_eq!(t, want);
            cur = super::next_match(&super::find_matches(&t, "kp", true, false), a + with.len());
        }
        assert_eq!((cur, super::next_match(&[], 0)), (Some(0), None));
    }

    /// A file another program changes: a tab without edits follows it, a tab with edits notices.
    #[test]
    fn a_file_changed_outside() {
        let p = std::env::temp_dir().join(format!("kl_outside_{}.jl", std::process::id()));
        std::fs::write(&p, "x = 1\r\n").unwrap();
        let mut d = Doc { path: Some(p.clone()), text: "x = 1\n".into(), saved: "x = 1\n".into(), crlf: true, untitled: 0, cursor: None, dots: vec![] };
        assert!(d.changed_outside().is_none() && !d.follow_disk(), "line ends are no change");
        std::fs::write(&p, "x = 2\n").unwrap();
        assert!(d.follow_disk());
        assert_eq!((d.text.as_str(), d.dirty()), ("x = 2\n", false));
        d.text = "x = 3\n".into();
        std::fs::write(&p, "x = 4\n").unwrap();
        assert!(!d.follow_disk(), "edits here are not lost");
        assert_eq!(d.changed_outside().as_deref(), Some("x = 4\n"));
        std::fs::remove_file(&p).unwrap();
        assert!(d.changed_outside().is_none(), "a deleted file is written again");
    }

    #[test]
    fn a_red_dot_goes_to_the_next_line_with_code() {
        let t = "# title\n\nx = 1\nfor i in 1:2\n    f(i)\nend\n";
        assert_eq!(code_line(t, 1), Some(3));
        assert_eq!(code_line(t, 4), Some(4));
        assert_eq!(code_line(t, 6), None);
    }

    #[test]
    fn red_dots_move_with_their_lines() {
        let old = "a\nb\nc\nd";
        assert_eq!(moved_dots(old, "a\nnew\nb\nc\nd", &[1, 3]), [1, 4], "a line put in above");
        assert_eq!(moved_dots(old, "a\nc\nd", &[1, 4]), [1, 3], "a line taken out");
        assert_eq!(moved_dots(old, "a\nb\nc2\nd", &[3]), [3], "the line itself edited");
        assert_eq!(moved_dots(old, "a\nd", &[2, 3]), [] as [usize; 0], "its line deleted");
        assert_eq!(moved_dots(old, "", &[1, 4]), [1], "everything deleted");
        assert_eq!(moved_dots("a\na\na", "a\na", &[1, 3]), [1], "equal lines");
    }
}
