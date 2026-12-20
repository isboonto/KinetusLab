//! The Julia link: KinetusLab listens on a local TCP port and Julia (an IDE, the REPL or a Pluto
//! notebook, through KinetusLab.jl's `connect_lab`) drives it — asks for the current model, makes the
//! app show another one, streams states to the 3-D view, sends trajectories and plots.
//!
//! One text line per command; the app answers `OK …` or `ERR …`, except `FRAME` (no answer, so it
//! can be sent at video rate). See KinetusLab.jl/src/link.jl for the commands.

use std::io::{BufRead, BufReader, Write};
use std::net::{TcpListener, TcpStream};
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::Arc;
use std::time::Duration;

pub const DEFAULT_PORT: u16 = 47801;

/// A command from Julia.
#[derive(Clone, Debug, PartialEq)]
pub enum LinkCmd {
    Hello,
    /// the app's current model: answer its MJCF file and name
    Model,
    /// show this MJCF file as the app's model; `keep`: the Julia page keeps its plotted series
    Load { name: String, path: String, keep: bool },
    /// show this state in 3-D (no answer)
    Frame { t: f64, qpos: Vec<f64> },
    /// a trajectory for the 3-D view's player (qpos row by row); `play`: start replaying now
    Traj { t: Vec<f64>, qpos: Vec<f64>, play: bool },
    SeriesClear,
    /// a plotted signal: in the input (u) plot or the output (y) plot, with an optional style
    Series { input: bool, name: String, t: Vec<f64>, v: Vec<f64>, style: SeriesStyle },
    Status(String),
    /// the simulation time and sampling time set in the app: answer `<T> <Ts>`
    Timing,
    /// asked while Julia animates: answer `stop` when the app's ■ Stop was pressed, else `run`
    Poll,
    /// a live run starts: its output (y) and input (u) signal names, and the inner controller
    /// signals it reports (probes: a Model Builder controller's Scope signals); the plots restart empty
    LiveBegin { y: Vec<String>, u: Vec<String>, p: Vec<String>, yu: Vec<String>, uu: Vec<String> },
    /// samples of the live run (no answer): times, then y, u and probes row by row (one row per time)
    Live { t: Vec<f64>, y: Vec<f64>, u: Vec<f64>, p: Vec<f64> },
    /// bring a window of the app to the front (Julia Editor's program buttons): main, builder, editor,
    /// scopes, or a page of the main window (time, freq, linear, pid, julia)
    Show(String),
}

/// Line style of a plotted series.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum Dash {
    #[default]
    Solid,
    Dash,
    Dot,
}

/// How Julia wants a series drawn (SERIES' optional fifth field `color=#1f77b4;dash=dot;width=2;unit=rad`);
/// what is not given is chosen by the app.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct SeriesStyle {
    pub color: Option<[u8; 3]>,
    pub dash: Dash,
    pub width: Option<f32>,
    pub unit: Option<String>,
}

/// Parse a style field; unknown keys are left out (a newer KinetusLab.jl may send more).
pub fn parse_style(s: &str) -> Result<SeriesStyle, String> {
    let mut st = SeriesStyle::default();
    for part in s.split(';').map(str::trim).filter(|p| !p.is_empty()) {
        let (k, v) = part.split_once('=').ok_or_else(|| format!("style '{part}' is not key=value"))?;
        let v = v.trim();
        match k.trim() {
            "color" => {
                let h = v.strip_prefix('#').filter(|h| h.len() == 6 && h.chars().all(|c| c.is_ascii_hexdigit()))
                    .ok_or_else(|| format!("color '{v}' is not #rrggbb"))?;
                let b = |i: usize| u8::from_str_radix(&h[i..i + 2], 16).unwrap();
                st.color = Some([b(0), b(2), b(4)]);
            }
            "dash" => {
                st.dash = match v {
                    "solid" => Dash::Solid,
                    "dash" => Dash::Dash,
                    "dot" => Dash::Dot,
                    _ => return Err(format!("dash '{v}' is not solid, dash or dot")),
                }
            }
            "width" => st.width = Some(v.parse::<f32>().ok().filter(|w| *w > 0.0 && *w <= 20.0).ok_or_else(|| format!("width '{v}'"))?),
            "unit" => st.unit = (!v.is_empty()).then(|| v.to_string()),
            _ => {}
        }
    }
    Ok(st)
}

impl LinkCmd {
    /// Does Julia wait for an answer?
    pub fn wants_reply(&self) -> bool {
        !matches!(self, LinkCmd::Frame { .. } | LinkCmd::Live { .. })
    }
}

fn nums(s: &str) -> Result<Vec<f64>, String> {
    s.split_whitespace().map(|x| x.parse::<f64>().map_err(|_| format!("not a number: {x}"))).collect()
}

/// Parse one line of the protocol.
pub fn parse(line: &str) -> Result<LinkCmd, String> {
    let line = line.trim_end_matches(['\r', '\n']);
    let (cmd, rest) = line.split_once(' ').unwrap_or((line, ""));
    let fields: Vec<&str> = rest.split('\t').collect();
    match cmd {
        "HELLO" => Ok(LinkCmd::Hello),
        "MODEL" => Ok(LinkCmd::Model),
        "LOAD" => match fields.as_slice() {
            [name, path, flag @ ..] if !path.is_empty() && flag.len() <= 1 => Ok(LinkCmd::Load {
                name: name.to_string(),
                path: path.to_string(),
                keep: flag.first().is_some_and(|f| f.trim() == "keep"),
            }),
            _ => Err("LOAD needs <name>\\t<path>[\\tkeep]".into()),
        },
        "FRAME" => match fields.as_slice() {
            [t, q] => Ok(LinkCmd::Frame { t: t.trim().parse().map_err(|_| "bad time")?, qpos: nums(q)? }),
            _ => Err("FRAME needs <t>\\t<qpos>".into()),
        },
        "TRAJ" => match fields.as_slice() {
            [t, q, flag @ ..] if flag.len() <= 1 => {
                let (t, qpos) = (nums(t)?, nums(q)?);
                if t.is_empty() || qpos.len() % t.len() != 0 {
                    return Err(format!("TRAJ: {} values of qpos do not fit {} times", qpos.len(), t.len()));
                }
                Ok(LinkCmd::Traj { t, qpos, play: flag.first().is_none_or(|f| f.trim() != "paused") })
            }
            _ => Err("TRAJ needs <t…>\\t<qpos…>[\\tpaused]".into()),
        },
        "SERIES" if rest.trim() == "clear" => Ok(LinkCmd::SeriesClear),
        "SERIES" => match fields.as_slice() {
            [panel, name, t, v, style @ ..] if style.len() <= 1 => {
                let (t, v) = (nums(t)?, nums(v)?);
                if t.len() != v.len() {
                    return Err(format!("SERIES '{name}': {} times but {} values", t.len(), v.len()));
                }
                let style = parse_style(style.first().copied().unwrap_or(""))?;
                Ok(LinkCmd::Series { input: *panel == "u", name: name.to_string(), t, v, style })
            }
            _ => Err("SERIES needs <y|u>\\t<name>\\t<t…>\\t<v…>[\\t<style>] or 'clear'".into()),
        },
        "LIVE" if fields.first() == Some(&"begin") => {
            let names = |s: Option<&&str>| -> Vec<String> {
                s.map(|s| s.split(';').map(str::trim).filter(|n| !n.is_empty()).map(String::from).collect()).unwrap_or_default()
            };
            // units (WP51): one per name, empty when unknown (kept in place, unlike empty names)
            let units = |s: Option<&&str>| -> Vec<String> {
                s.map(|s| s.split(';').map(|u| u.trim().to_string()).collect()).unwrap_or_default()
            };
            Ok(LinkCmd::LiveBegin { y: names(fields.get(1)), u: names(fields.get(2)), p: names(fields.get(3)),
                                    yu: units(fields.get(4)), uu: units(fields.get(5)) })
        }
        "LIVE" => match fields.as_slice() {
            [t, y, u, rest @ ..] if rest.len() <= 1 => Ok(LinkCmd::Live {
                t: nums(t)?, y: nums(y)?, u: nums(u)?, p: rest.first().map(|p| nums(p)).transpose()?.unwrap_or_default(),
            }),
            _ => Err("LIVE needs <t…>\\t<y…>\\t<u…> or begin\\t<y names>\\t<u names>".into()),
        },
        "STATUS" => Ok(LinkCmd::Status(rest.to_string())),
        "TIMING" => Ok(LinkCmd::Timing),
        "POLL" => Ok(LinkCmd::Poll),
        "SHOW" => Ok(LinkCmd::Show(rest.trim().to_lowercase())),
        "" => Err("empty command".into()),
        c => Err(format!("unknown command '{c}'")),
    }
}

/// A command waiting for the app; answer it through `reply` (when Julia waits for one).
pub struct LinkReq {
    pub cmd: LinkCmd,
    pub reply: Option<Sender<Result<String, String>>>,
}

impl LinkReq {
    pub fn answer(self, r: Result<String, String>) {
        if let Some(tx) = self.reply {
            let _ = tx.send(r);
        }
    }
}

/// The listening side, owned by the app. Commands arrive on a channel the GUI drains every frame.
pub struct LinkServer {
    rx: Receiver<LinkReq>,
    pub port: u16,
    pub error: Option<String>,
    clients: Arc<AtomicUsize>,
    /// Julia sessions that have ended (disconnected) so far
    ended: Arc<AtomicUsize>,
}

impl LinkServer {
    /// Listen on 127.0.0.1:`port` (0: any free port). `wake` is called whenever a command arrives
    /// (the GUI requests a repaint).
    pub fn start(port: u16, wake: impl Fn() + Send + Sync + 'static) -> LinkServer {
        let (tx, rx) = mpsc::channel();
        let clients = Arc::new(AtomicUsize::new(0));
        let ended = Arc::new(AtomicUsize::new(0));
        match TcpListener::bind(("127.0.0.1", port)) {
            Ok(listener) => {
                let port = listener.local_addr().map(|a| a.port()).unwrap_or(port);
                let wake = Arc::new(wake);
                let (c, en) = (clients.clone(), ended.clone());
                std::thread::spawn(move || {
                    for stream in listener.incoming().flatten() {
                        let (tx, wake, c, en) = (tx.clone(), wake.clone(), c.clone(), en.clone());
                        std::thread::spawn(move || {
                            serve_client(stream, tx, &*wake, &c);
                            en.fetch_add(1, Ordering::Relaxed);
                            wake();
                        });
                    }
                });
                LinkServer { rx, port, error: None, clients, ended }
            }
            Err(e) => LinkServer { rx, port, error: Some(bind_error(port, &e)), clients, ended },
        }
    }

    /// The commands that arrived since the last call.
    pub fn poll(&self) -> Vec<LinkReq> {
        self.rx.try_iter().collect()
    }

    /// Number of connected Julia sessions.
    pub fn clients(&self) -> usize {
        self.clients.load(Ordering::Relaxed)
    }

    /// Number of Julia sessions that have ended.
    pub fn ended(&self) -> usize {
        self.ended.load(Ordering::Relaxed)
    }
}

/// Why the link could not listen, in words a student can act on (F203): a port in use (os error
/// 10048 on Windows) is almost always another copy of KinetusLab, which Julia then talks to.
pub fn bind_error(port: u16, e: &std::io::Error) -> String {
    if e.kind() == std::io::ErrorKind::AddrInUse {
        format!("Julia works with the KinetusLab window you opened first (port {port}). Close that one and this one \
                 takes over, or open this model there.")
    } else {
        format!("cannot listen on port {port}: {e}")
    }
}

fn serve_client(stream: TcpStream, tx: Sender<LinkReq>, wake: &(dyn Fn() + Send + Sync), clients: &AtomicUsize) {
    clients.fetch_add(1, Ordering::Relaxed);
    wake();
    let _ = stream.set_nodelay(true);
    if let Ok(mut out) = stream.try_clone() {
        let reader = BufReader::new(stream);
        for line in reader.lines() {
            let Ok(line) = line else { break };
            let (reply, answer) = match parse(&line) {
                Ok(cmd) => {
                    let wants = cmd.wants_reply();
                    let (rtx, rrx) = mpsc::channel();
                    if tx.send(LinkReq { cmd, reply: wants.then_some(rtx) }).is_err() {
                        break;
                    }
                    wake();
                    if !wants {
                        continue;
                    }
                    (true, rrx.recv_timeout(Duration::from_secs(60)).unwrap_or_else(|_| Err("the app did not answer".into())))
                }
                Err(e) => (true, Err(e)),
            };
            if reply {
                let text = match answer {
                    Ok(s) if s.is_empty() => "OK\n".to_string(),
                    Ok(s) => format!("OK {}\n", s.replace('\n', " ")),
                    Err(e) => format!("ERR {}\n", e.replace('\n', " | ")),
                };
                if out.write_all(text.as_bytes()).is_err() {
                    break;
                }
            }
        }
    }
    clients.fetch_sub(1, Ordering::Relaxed);
    wake();
}
