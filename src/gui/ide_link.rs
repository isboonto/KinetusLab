//! KinetusLab ⇄ Julia Editor: Julia Editor (the IDE) listens on a local TCP port so that only one IDE
//! window runs and KinetusLab can drive it — open a script in a new tab, run it, stop it.
//!
//! One text line per command, answered with one line:
//!   PING              → OK idle | OK busy | OK starting      (Julia's state in the IDE)
//!   OPEN <path>       → OK      open the file in a tab (reloaded from disk if open and unchanged)
//!   RUN [<path>]      → OK      open the file (if given) and run it like ▶ Run (F5)
//!   STOP              → OK      stop the running code (Ctrl+C; Julia restarts when that does not stop it)
//!   FOCUS             → OK      bring the IDE window to the front
//!   QUIT              → OK      KinetusLab closed: close Julia Editor too (it asks first about unsaved files)
//! A second `julia_editor` started while one runs hands its file over (OPEN / RUN) and exits.

use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicU8, Ordering};
use std::sync::mpsc::{self, Receiver};
use std::sync::Arc;
use std::time::Duration;

pub const DEFAULT_PORT: u16 = 47802;

pub fn port() -> u16 {
    std::env::var("MUJOCO_LAB_IDE_PORT").ok().and_then(|v| v.parse().ok()).unwrap_or(DEFAULT_PORT)
}

#[derive(Clone, Debug, PartialEq)]
pub enum IdeCmd {
    Open(String),
    Run(Option<String>),
    Stop,
    Focus,
    Quit,
}

pub fn parse(line: &str) -> Result<Option<IdeCmd>, String> {
    let line = line.trim_end_matches(['\r', '\n']);
    let (cmd, rest) = line.split_once(' ').unwrap_or((line, ""));
    let rest = rest.trim();
    match cmd {
        "PING" => Ok(None),
        "OPEN" if !rest.is_empty() => Ok(Some(IdeCmd::Open(rest.to_string()))),
        "OPEN" => Err("OPEN needs a path".into()),
        "RUN" => Ok(Some(IdeCmd::Run((!rest.is_empty()).then(|| rest.to_string())))),
        "STOP" => Ok(Some(IdeCmd::Stop)),
        "FOCUS" => Ok(Some(IdeCmd::Focus)),
        "QUIT" => Ok(Some(IdeCmd::Quit)),
        c => Err(format!("unknown command '{c}'")),
    }
}

/// Julia's state in the IDE, for PING answers.
pub const STARTING: u8 = 0;
pub const IDLE: u8 = 1;
pub const BUSY: u8 = 2;

/// The IDE's listening side. Commands are answered at once by the listener thread (so a busy or
/// minimised window never makes KinetusLab wait) and queued for the GUI.
pub struct IdeServer {
    pub rx: Receiver<IdeCmd>,
    pub state: Arc<AtomicU8>,
}

impl IdeServer {
    /// Listen on 127.0.0.1:[`port`]. Fails when another Julia Editor already listens there.
    pub fn start(wake: impl Fn() + Send + Sync + 'static) -> std::io::Result<IdeServer> {
        let listener = TcpListener::bind(("127.0.0.1", port()))?;
        let (tx, rx) = mpsc::channel();
        let state = Arc::new(AtomicU8::new(STARTING));
        let st = state.clone();
        let wake = Arc::new(wake);
        std::thread::spawn(move || {
            for stream in listener.incoming().flatten() {
                let (tx, st, wake) = (tx.clone(), st.clone(), wake.clone());
                std::thread::spawn(move || {
                    let Ok(mut out) = stream.try_clone() else { return };
                    for line in BufReader::new(stream).lines() {
                        let Ok(line) = line else { break };
                        let reply = match parse(&line) {
                            Ok(None) => format!("OK {}", match st.load(Ordering::Relaxed) { IDLE => "idle", BUSY => "busy", _ => "starting" }),
                            Ok(Some(c)) => {
                                let _ = tx.send(c);
                                wake();
                                "OK".to_string()
                            }
                            Err(e) => format!("ERR {e}"),
                        };
                        if writeln!(out, "{reply}").is_err() {
                            break;
                        }
                    }
                });
            }
        });
        Ok(IdeServer { rx, state })
    }
}

/// Send one command to a running Julia Editor; Err when none is running (or it did not answer).
pub fn send(line: &str) -> Result<String, String> {
    // Julia Editor may come to the front for this (OPEN, RUN, FOCUS)
    super::allow_foreground();
    let addr = std::net::SocketAddr::from(([127, 0, 0, 1], port()));
    let mut s = TcpStream::connect_timeout(&addr, Duration::from_millis(400)).map_err(|e| e.to_string())?;
    let _ = s.set_read_timeout(Some(Duration::from_secs(3)));
    writeln!(s, "{line}").map_err(|e| e.to_string())?;
    let mut reply = String::new();
    BufReader::new(s).read_line(&mut reply).map_err(|e| e.to_string())?;
    let reply = reply.trim();
    match reply.strip_prefix("OK") {
        Some(r) => Ok(r.trim().to_string()),
        None => Err(reply.strip_prefix("ERR").unwrap_or(reply).trim().to_string()),
    }
}
