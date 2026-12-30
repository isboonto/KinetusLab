//! Julia Editor's Command Window against a real Julia: keys go in as a student types them, and the
//! screen and the link beside it are read back. Skipped when Julia or the project is missing.

use kinetuslab::gui::ide_term::{Ev, Session, prompt_keys};
use kinetuslab::julia as jl;
use kinetuslab::term::Term;
use std::time::{Duration, Instant};

struct Rig {
    s: Session,
    t: Term,
    ctrl: Vec<String>,
    /// the plot packages are loaded
    warm: bool,
}

impl Rig {
    fn pump(&mut self) {
        while let Ok(e) = self.s.rx.try_recv() {
            match e {
                Ev::Text(b) => {
                    self.t.feed(&b);
                    let r = std::mem::take(&mut self.t.reply);
                    if !r.is_empty() { self.s.keys(&r) }
                }
                Ev::Ctrl(l) => {
                    // as the editor does: the code is at the prompt, press Enter
                    if l.starts_with("SET") { self.s.keys(b"\r") }
                    self.warm |= l == "WARM";
                    self.ctrl.push(l);
                }
                Ev::Exit(c) => panic!("Julia ended ({c}):\n{}", self.screen()),
            }
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    fn screen(&self) -> String {
        self.t.lines_from(0).join("\n")
    }
    #[track_caller]
    fn until(&mut self, what: &str, secs: u64, f: impl Fn(&Rig) -> bool) {
        let t0 = Instant::now();
        while !f(self) {
            self.pump();
            assert!(t0.elapsed() < Duration::from_secs(secs), "no {what} after {secs} s:\n{}\n{:?}", self.screen(), self.ctrl);
        }
    }
    /// Type `keys`, wait for the command to end, and give (what the screen gained, the IDLE line).
    #[track_caller]
    fn run(&mut self, keys: &str) -> (String, String) {
        self.s.keys(keys.as_bytes());
        self.ended()
    }
    #[track_caller]
    fn ended(&mut self) -> (String, String) {
        self.ctrl.retain(|l| !l.starts_with("IDLE"));
        self.until("end of the command", 90, |r| r.ctrl.iter().any(|l| l.starts_with("IDLE")));
        // (the link is quicker than the terminal: wait for the output and the prompt after it)
        self.until("prompt", 20, |r| r.screen().trim().contains('\n') && r.screen().trim_end().ends_with("\njulia>"));
        let idle = self.ctrl.iter().find(|l| l.starts_with("IDLE")).unwrap().clone();
        let s = self.screen();
        self.s.keys(b"\x0c");
        self.until("cleared screen", 20, |r| r.t.cy == 0);
        self.t.clear_all();
        (s, idle)
    }
    fn send(&mut self, l: &str) {
        assert!(self.s.send(l));
    }
}

/// A Julia Editor session in a new folder, at its first prompt; `None` without Julia.
fn rig(name: &str) -> Option<(Rig, std::path::PathBuf)> {
    let cfg = jl::JuliaConfig::detect();
    if std::process::Command::new(&cfg.julia).arg("--version").output().is_err() || cfg.project.is_empty() {
        eprintln!("skipped: no Julia");
        return None;
    }
    let dir = std::env::temp_dir().join(format!("kinetus {name} {}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("bad.jl"), "x = 1\nfunction g(a)\n    sqrt(a)\nend\ng(-x)\n").unwrap();
    let script = dir.join("server.jl");
    std::fs::write(&script, include_str!("../assets/julia_ide_server.jl")).unwrap();
    std::fs::write(dir.join("server_debug.jl"), include_str!("../assets/julia_ide_debug.jl")).unwrap();
    let base = jl::command(&cfg, Some(&cfg.project));
    // KINETUS_JULIA=<exe>, KINETUS_PROJECT=<folder>, KINETUS_DEPOT=<path>: another Julia, e.g. an installer's
    let mut cmd = std::process::Command::new(std::env::var_os("KINETUS_JULIA").unwrap_or(base.get_program().into()));
    cmd.args(base.get_args().filter(|a| *a != "--color=no")).args(std::env::var("KINETUS_PROJECT").map(|p| format!("--project={p}"))).args(["--color=yes", "--threads=1,1", "--banner=no", "-i"]).arg(&script);
    cmd.envs(base.get_envs().filter_map(|(k, v)| Some((k, v?)))).current_dir(&dir).env("JULIA_HISTORY", dir.join("history.jl"));
    if let Ok(d) = std::env::var("KINETUS_DEPOT") {
        cmd.env("JULIA_DEPOT_PATH", d);
    }
    let s = Session::start(&mut cmd, (110, 30), || {}).unwrap();
    let mut r = Rig { s, t: Term::new(110, 30), ctrl: vec![], warm: false };
    r.until("READY", 600, |r| r.ctrl.iter().any(|l| l.starts_with("READY")));
    if name != "atonce" {
        r.until("prompt", 20, |r| r.screen().trim_end().ends_with("julia>"));
    }
    Some((r, dir))
}

#[test]
fn the_command_window_is_julias_repl() {
    let Some((mut r, dir)) = rig("term") else { return };

    // a value, and it is in the workspace; before the plot packages are loaded
    let (s, idle) = r.run("θ = 20 + 22\r");
    assert!(s.contains("\n42"), "{s}");
    assert_eq!(idle, "IDLE ok");
    assert!(r.ctrl.iter().any(|l| l.starts_with("WS") && l.contains("θ")), "{:?}", r.ctrl);
    assert!(!r.warm, "the prompt waited for the plot packages");
    // a secret that is not left in the environment
    let (s, _) = r.run("haskey(ENV, \"JULIA_EDITOR_LINK\")\r");
    assert!(s.contains("false"), "{s}");
    // an error: red on screen, its message on the link
    let (s, idle) = r.run("sqrt(-1)\r");
    assert!(s.contains("ERROR: DomainError"), "{s}");
    assert!(idle.starts_with("IDLE err DomainError"), "{idle}");
    // history and Tab: ↑ twice is the first of the last two lines
    let (s, _) = r.run("7 * 6\r");
    assert!(s.contains("42"), "{s}");
    let (s, _) = r.run("\x1b[A\x7f1\r");
    assert!(s.contains("7 * 1") && s.contains("\n7\n"), "{s}");
    r.s.keys(b"\\alpha\t");
    r.until("α", 20, |r| r.screen().contains('α'));
    let (s, _) = r.run(" = 3\r");
    assert!(s.contains("α = 3"), "{s}");
    // readline() reads from the keyboard
    r.ctrl.clear();
    r.s.keys(b"name = readline()\r");
    r.until("BUSY", 20, |r| r.ctrl.iter().any(|l| l == "BUSY"));
    std::thread::sleep(Duration::from_millis(500));
    let (s, _) = r.run("Ada\r");
    assert!(s.contains("\"Ada\""), "{s}");
    // Ctrl+C stops a loop, with and without a pause in it, and the variables stay
    for code in ["while true; sleep(0.05); end\r", "let n = 0; while true; n += 1; n % 1000 == 0 && yield(); end; end\r"] {
        r.ctrl.clear();
        r.s.keys(code.as_bytes());
        r.until("BUSY", 20, |r| r.ctrl.iter().any(|l| l == "BUSY"));
        std::thread::sleep(Duration::from_millis(1500));
        let (s, idle) = r.run("\x03");
        assert!(s.contains("InterruptException"), "{s}");
        assert!(idle.starts_with("IDLE err"), "{idle}");
    }
    let (s, _) = r.run("θ\r");
    assert!(s.contains("\n42"), "{s}");
    // help, shell and package modes
    r.ctrl.clear();
    let (s, _) = r.run("?deg2rad\r");
    assert!(s.contains("degrees"), "{s}");
    let (_, _) = r.run("θ\r");
    assert!(!r.ctrl.iter().any(|l| l.contains("docs\u{3}")), "the help text is in the workspace");
    r.s.keys(b"]");
    r.until("pkg>", 60, |r| r.screen().contains("pkg>"));
    r.s.keys(b"\x7f");
    r.until("julia>", 20, |r| r.screen().trim_end().ends_with("julia>"));
    // ▶ Run while something is being typed: it runs, and what was typed comes back
    r.s.keys(b"half typed");
    r.until("typing", 20, |r| r.screen().contains("half typed"));
    r.ctrl.clear();
    r.send(&format!("FILE 1\t{}", dir.join("bad.jl").display()));
    r.until("IDLE", 60, |r| r.ctrl.iter().any(|l| l.starts_with("IDLE")));
    r.until("typed text", 20, |r| r.screen().trim_end().ends_with("julia> half typed"));
    let s = r.screen();
    assert!(s.contains("include(\"bad.jl\")") && s.contains("bad.jl:3"), "{s}");
    r.s.keys(b"\x15\x0c");
    r.until("cleared screen", 20, |r| r.t.cy == 0);
    // a section keeps the file's line numbers and shows its value
    r.ctrl.clear();
    r.send("PART 2\t1\tbad.jl\tPart two · section of bad.jl\t\\n\\n\\nz = 5\\nz + 1");
    let (s, _) = r.ended();
    assert!(s.contains("# Part two") && s.contains("\n6"), "{s}");
    // a selection of several lines
    r.ctrl.clear();
    r.send("PUT 3\tfor i in 1:2\\n    println(\"line \", i)\\nend");
    let (s, _) = r.ended();
    assert!(s.contains("\nline 1\nline 2"), "{s}");
    // a paste copied from a REPL loses its prompts; Enter runs it
    r.ctrl.clear();
    r.send("PASTE julia> a1 = 4\\n4\\n\\njulia> a1 + 5");
    r.until("paste", 20, |r| r.screen().contains("a1 + 5"));
    let (s, _) = r.run("\r");
    assert!(s.contains("\n9") && !s.contains("julia> julia>"), "{s}");
    // clc empties the window
    r.s.keys(b"1 + 1\r");
    r.ended();
    r.s.keys(b"println(\"old text\")\r");
    r.until("old text", 20, |r| r.screen().contains("\nold text"));
    r.s.keys(b"clc\r");
    r.until("empty window", 20, |r| !r.screen().contains("old text"));
    // the plot packages arrive, with nothing printed over the prompt
    r.until("WARM", 90, |r| r.warm);
    let (s, _) = r.run("isdefined(Main, :GLMakie)\r");
    assert!(s.contains("true") && !s.contains("failed"), "{s}");
    drop(r);
    let _ = std::fs::remove_dir_all(&dir);
}

/// The debugger paused at `line`: wait for it and its prompt.
#[track_caller]
fn paused(r: &mut Rig, line: usize) {
    let want = format!("PAUSE {line}\t");
    r.until(&want, 90, |r| r.ctrl.iter().any(|l| l.starts_with("PAUSE")));
    let got = r.ctrl.iter().find(|l| l.starts_with("PAUSE")).unwrap().clone();
    assert!(got.starts_with(&want), "{got}, not line {line}:\n{}", r.screen());
    r.until("debug>", 20, |r| r.screen().trim_end().ends_with("debug>"));
    r.until("WS", 20, |r| r.ctrl.iter().skip_while(|l| !l.starts_with("PAUSE")).any(|l| l.starts_with("WS")));
}

#[test]
fn red_dots_pause_the_code() {
    let Some((mut r, dir)) = rig("debug") else { return };
    let file = dir.join("d.jl");
    std::fs::write(&file, "x = 3\nfunction g(a; k = 2)\n    b = a * k\n    c = b + 1\n    return c\nend\ny = g(x)\nz = map(v -> v + y, [1, 2])\n").unwrap();
    let f = file.display().to_string();
    let (over, into, out, go, quit) = ("\x1b[21~", "\x1b[23~", "\x1b[23;2~", "\x1b[15~", "\x1b[15;2~");
    r.send(&format!("BREAKS 1\t{f}\x024"));
    r.until("the red dot", 120, |r| r.ctrl.iter().any(|l| l == "DONE 1 ok"));
    // the prompt knows both spellings of the step keys (Windows' own, for a key that comes too early)
    let keys = "let D = JuliaLabServer.DEBUGGER[], L = D.LineEdit; k = L.keymap(Dict{Any,Any}[Dict{Any,Any}(a => (s, o...) -> b for (a, b) in \
                D.KEYS), L.default_keymap, L.escape_defaults]); println(join([L.match_input(k, nothing, IOBuffer(a))(nothing, \
                nothing) for (a, _) in D.KEYS], ' ')) end\r";
    let (s, _) = r.run(keys);
    assert!(s.contains("n s finish c quit finish c quit"), "{s}");
    // in a function: its own variables are the workspace
    r.ctrl.clear();
    r.send(&format!("FILE 2\t{f}"));
    paused(&mut r, 4);
    let ws = r.ctrl.iter().rfind(|l| l.starts_with("WS")).unwrap().clone();
    assert!(ws.contains("b\u{3}Int64\u{3}1×1\u{3}6") && !ws.contains("x\u{3}"), "{ws}");
    assert!(r.screen().contains("Paused in g at d.jl:4   c = b + 1"), "{}", r.screen());
    // the viewer sees them; the prompt too, and can change them
    r.send("VIEW 3\tb");
    r.until("VIEW", 20, |r| r.ctrl.iter().any(|l| l.starts_with("VIEW 3 TEXT b") && l.ends_with('6')));
    r.s.keys(b"b + k\r");
    r.until("value", 60, |r| r.screen().contains("\n8\n"));
    r.s.keys(b"nonsense\r");
    r.until("error", 60, |r| r.screen().contains("UndefVarError"));
    r.s.keys(b"b = 100\r");
    r.until("new value", 20, |r| r.screen().contains("\n100\n"));
    // F9 on several lines: a comment ends with its line, an open bracket goes on, every statement runs
    r.s.keys(&prompt_keys("b = 1  # gain\nb = max(b,\n\t  40)\nk2 = b + 2\nb = k2 + 58\n"));
    r.until("several lines", 20, |r| r.screen().contains("\n100\n\n") && r.screen().matches("\n100\n").count() == 2);
    // step, step out, and on
    r.ctrl.clear();
    r.s.keys(over.as_bytes());
    paused(&mut r, 5);
    r.ctrl.clear();
    r.s.keys(out.as_bytes());
    paused(&mut r, 7);
    r.s.keys(go.as_bytes());
    let (_, idle) = r.ended();
    assert_eq!(idle, "IDLE ok");
    let (s, _) = r.run("(y, z)\r");
    assert!(s.contains("(101, [102, 103])"), "{s}");
    // a variable made by this very run is in the workspace at a pause in the script
    std::fs::write(dir.join("n.jl"), "fresh = 1\nfresh2 = 2\n").unwrap();
    r.send(&format!("BREAKS 8\t{}\x022", dir.join("n.jl").display()));
    r.ctrl.clear();
    r.send(&format!("FILE 9\t{}", dir.join("n.jl").display()));
    paused(&mut r, 2);
    assert!(r.ctrl.iter().any(|l| l.starts_with("WS") && l.contains("fresh\u{3}Int64")), "{:?}", r.ctrl);
    r.s.keys(go.as_bytes());
    r.ended();
    r.send(&format!("BREAKS 10\t{f}\x024"));
    r.until("the red dot", 20, |r| r.ctrl.iter().any(|l| l == "DONE 10 ok"));
    // a command typed at the prompt stops too; stop debugging ends it without an error
    r.ctrl.clear();
    r.s.keys(b"g(5)\r");
    paused(&mut r, 4);
    r.s.keys(quit.as_bytes());
    let (s, idle) = r.ended();
    assert!(s.contains("Debugging stopped") && idle == "IDLE ok", "{idle}\n{s}");
    // step in, with MATLAB's words
    r.ctrl.clear();
    r.send(&format!("BREAKS 4\t{f}\x027"));
    r.until("the red dot", 20, |r| r.ctrl.iter().any(|l| l == "DONE 4 ok"));
    r.ctrl.clear();
    r.send(&format!("FILE 5\t{f}"));
    paused(&mut r, 7);
    // in the script itself: the workspace's variables, x from this run too
    let ws = r.ctrl.iter().rfind(|l| l.starts_with("WS")).unwrap().clone();
    assert!(ws.contains("x\u{3}Int64"), "{ws}");
    r.ctrl.clear();
    r.s.keys(into.as_bytes());
    paused(&mut r, 3);
    r.ctrl.clear();
    r.s.keys(b"dbstep\r");
    paused(&mut r, 4);
    r.s.keys(b"dbcont\r");
    r.ended();
    // an error in debugged code: the student's line, and no interpreter in the stack trace
    let (s, idle) = r.run("sqrt(g(-5))\r");
    assert!(idle.starts_with("IDLE err DomainError"), "{idle}");
    assert!(!s.contains("JuliaInterpreter"), "{s}");
    // without red dots: not in the debugger
    r.ctrl.clear();
    r.send("BREAKS 6\t");
    r.until("no red dots", 20, |r| r.ctrl.iter().any(|l| l == "DONE 6 ok"));
    let (s, _) = r.run("g(5)\r");
    assert!(s.contains("\n11"), "{s}");
    assert!(!r.ctrl.iter().any(|l| l.starts_with("PAUSE")), "{:?}", r.ctrl);
    drop(r);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Long lines, accents and a changing window size: no line is lost or written over. (The Command Window waits for a
/// pause in the output before it resizes, as here.)
#[test]
fn resizing_keeps_every_line() {
    let Some((mut r, dir)) = rig("resize") else { return };
    r.s.keys("for i in 1:120; println(\"line \", i, \" x\u{302} = \", \"θ\u{307}abc \"^(i % 23), \"end\", i); end\r".as_bytes());
    r.until("the last line", 60, |r| r.screen().contains("end120\n"));
    r.until("prompt", 20, |r| r.screen().trim_end().ends_with("\njulia>"));
    let want: Vec<String> = (1..=120).map(|i| format!("line {i} x\u{302} = {}end{i}", "θ\u{307}abc ".repeat(i % 23))).collect();
    for (c, h) in [(60, 24), (133, 40), (47, 30), (100, 24), (81, 51), (110, 24)] {
        r.t.resize(c, h);
        r.s.resize(c, h);
        let t0 = Instant::now();
        while t0.elapsed() < Duration::from_millis(400) {
            r.pump();
        }
        let got: Vec<String> = r.t.lines_from(0).join("").split("line ").skip(1).map(|l| format!("line {}", l.trim_end_matches("julia> ").trim_end())).collect();
        // (a line across the top of the screen is in two parts: the text is compared, not the rows)
        let lost: Vec<&String> = want.iter().filter(|w| !got.iter().any(|g| g.starts_with(w.as_str()))).collect();
        assert!(lost.is_empty() && got.len() >= want.len(), "at {c}×{h}: {} lines, lost {lost:?}\n{}", got.len(), r.screen());
    }
    r.s.keys(b"6 * 7\r");
    r.until("value", 20, |r| r.screen().contains("\n42"));
    drop(r);
    let _ = std::fs::remove_dir_all(&dir);
}

/// Plotting at once, while the packages are still being loaded (and perhaps compiled) in the background.
#[test]
fn plotting_before_the_packages_are_loaded() {
    let Some((mut r, dir)) = rig("early") else { return };
    // KINETUS_WAIT: longer for an empty cache, when Julia compiles every package
    let wait = std::env::var("KINETUS_WAIT").ok().and_then(|v| v.parse().ok()).unwrap_or(150);
    r.send("PUT 1\tusing GLMakie; f = lines(0:0.1:6, sin); 6 * 7");
    r.until("value", wait, |r| r.screen().contains("\n42"));
    r.until("IDLE", 20, |r| r.ctrl.iter().any(|l| l == "IDLE ok"));
    r.until("WARM", wait, |r| r.warm);
    r.until("prompt", 20, |r| r.screen().trim_end().ends_with("\njulia>"));
    drop(r);
    let _ = std::fs::remove_dir_all(&dir);
}

/// ▶ Run pressed before Julia is ready: the code is sent the moment it is, and must run.
#[test]
fn code_sent_at_once_runs() {
    for _ in 0..std::env::var("KINETUS_TIMES").ok().and_then(|v| v.parse().ok()).unwrap_or(3) {
        let Some((mut r, dir)) = rig("atonce") else { return };
        r.send("PUT 1\t6 * 7");
        r.until("IDLE", 30, |r| r.ctrl.iter().any(|l| l == "IDLE ok"));
        r.until("value", 20, |r| r.screen().contains("\n42"));
        drop(r);
        let _ = std::fs::remove_dir_all(&dir);
    }
}

/// C6: F9 on the first line of a block (not complete) is not run and says why; Julia stays ready and keeps
/// its variables.
#[test]
fn incomplete_code_does_not_hang() {
    let Some((mut r, dir)) = rig("incomplete") else { return };
    r.send("PUT 1\tkept = 41");
    r.until("IDLE", 30, |r| r.ctrl.iter().any(|l| l == "IDLE ok"));
    for (i, code) in ["for i in 1:3", "function f(x)", "A = [1 2;", "x = \\\"abc"].iter().enumerate() {
        r.ctrl.clear();
        r.send(&format!("PUT {}\t{code}", i + 2));
        let id = format!("DONE {} err", i + 2);
        r.until("a reason", 20, |r| r.ctrl.iter().any(|l| l.starts_with(&id) && l.contains("not complete")));
        assert!(!r.ctrl.iter().any(|l| l.starts_with("SET") || l.starts_with("BUSY")), "{:?}", r.ctrl);
    }
    r.until("the message", 20, |r| r.screen().contains("Not run: this code is not complete"));
    r.ctrl.clear();
    r.send("PUT 9\tprintln(kept + 1)");
    r.until("IDLE", 30, |r| r.ctrl.iter().any(|l| l == "IDLE ok"));
    r.until("value", 20, |r| r.screen().contains("\n42"));
    // code that is wrong, not incomplete, still runs and gives Julia's own error
    r.ctrl.clear();
    r.send("PUT 10\t1 +* 2");
    r.until("an error", 30, |r| r.ctrl.iter().any(|l| l.starts_with("IDLE err")));
    drop(r);
    let _ = std::fs::remove_dir_all(&dir);
}
