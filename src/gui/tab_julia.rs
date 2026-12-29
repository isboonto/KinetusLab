//! Control ▸ Julia (IDE): Julia drives this page. A Julia session (the Julia IDE, the REPL or a
//! Pluto notebook) connects with KinetusLab.jl's `connect_lab()` and sends states, trajectories and
//! plots; the page shows them in 3-D and in its graphs (see `crate::link`).

use std::path::{Path, PathBuf};
use std::time::Instant;

use eframe::egui::{self, RichText, Ui};
use egui_plot::{Line, Plot};

use super::Shared;
use super::common::*;
use super::view3d::View3D;
use super::ide_link;
use crate::core::{OutKind, Plant};
use crate::link::{Dash, LinkCmd, SeriesStyle};
use super::loop_diagram::{Signal, Wave};

/// What the Julia page shows about the link (kept up to date by the app).
#[derive(Clone, Default)]
pub struct LinkInfo {
    pub port: u16,
    pub clients: usize,
    pub error: Option<String>,
    /// when the last Julia session ended (local time hh:mm:ss)
    pub last_end: Option<String>,
    /// Julia has sent something since the app started
    pub received: bool,
}

/// A signal Julia sent for plotting.
#[derive(Clone)]
struct Series {
    input: bool,
    name: String,
    t: Vec<f64>,
    v: Vec<f64>,
    /// colour, dash, width and unit Julia asked for (lab_plot!, show!(…; color))
    style: SeriesStyle,
}

/// The PID page's loop, for the "Try it in Julia" snippet (F200): which inputs and outputs it uses
/// (the app's indices), its gains, N, saturation, references and initial state.
#[derive(Clone, Debug, PartialEq)]
pub struct TrySpec {
    pub model: String,
    pub ins: Vec<usize>,
    pub outs: Vec<usize>,
    /// (Kp, Ki, Kd) per loop
    pub gains: Vec<[f64; 3]>,
    /// derivative filter N (0: none)
    pub nf: f64,
    /// saturation ±umax (0: none)
    pub umax: f64,
    /// set-point per loop
    pub refs: Vec<Signal>,
    /// the page adds input or output disturbances (not in the snippet)
    pub disturbed: bool,
    /// the page's initial conditions: offsets from the model's qpos0 per joint, and velocities
    pub ic_q: Vec<f64>,
    pub ic_v: Vec<f64>,
}

/// The PID page's loop for `p` before anything is changed on it: the default loop, the preset
/// gains, set-point and initial tilt (what the page shows when the system is picked).
pub fn pid_page_defaults(p: &Plant) -> TrySpec {
    let mut spec = super::loop_diagram::LoopSpec::new();
    spec.sync_ports(p);
    spec.plant_preset(&plant_key(p), setpoint_preset(p, false));
    let nl = spec.outs.len().min(spec.ins.len());
    let (g, tilt) = gain_preset(p, None).unwrap_or((DEFAULT_GAINS, None));
    let mut ic_q = vec![0.0; p.joints.len()];
    if let Some((j, a)) = tilt {
        if let Some(i) = p.joints.iter().position(|x| x.name == j) {
            ic_q[i] = a;
        }
    }
    TrySpec { model: p.name.clone(), ins: spec.ins[..nl].to_vec(), outs: spec.outs[..nl].to_vec(), gains: vec![g; nl],
              nf: 100.0, umax: 0.0, refs: spec.refs.iter().take(nl).copied().collect(), disturbed: false,
              ic_v: vec![0.0; p.joints.len()], ic_q }
}

/// A set-point as Julia: a number when constant, else a function of t.
fn julia_ref(r: &Signal) -> String {
    let n = crate::export::fmt_num;
    match r.wave {
        Wave::Off => n(r.base),
        Wave::Step if r.base == 0.0 => format!("t -> t >= {} ? {} : 0.0", n(r.t0), n(r.amp)),
        _ => format!("t -> {}", r.julia()),
    }
}

/// The "Try it in Julia" snippet for the PID page's loop on `p` (F200): the same gains with their
/// signs, N, saturation, the controlled output (by index, its name in a comment), the reference and
/// the initial state, so the two pages give the same curve. Short lines so the box fits the panel.
pub fn try_snippet(p: &Plant, s: &TrySpec) -> String {
    let n = crate::export::fmt_num;
    let title = p.sysdef.map(|d| d.name.to_string()).unwrap_or_else(|| p.name.clone());
    let nl = s.outs.len().min(s.ins.len());
    let mut t = String::new();
    if p.nu() == 0 || nl == 0 {
        t += &format!("# {title}: no actuators, so no loop\n");
        t += "using KinetusLab\nlab = connect_lab()   # this app\nm = lab_model(lab)    # its model\np = Plant(m)\n";
        t += "# the free response, live in 3-D\nres = animate!(lab, p)";
        return t;
    }
    // Julia's outputs: Plant(m) measures every sensor (or, without sensors, every joint position),
    // which is the app's output list; otherwise name them
    let all: Vec<usize> = (0..p.outputs.len()).collect();
    let Some((bases, pos)) = jl_outputs(p, &all) else {
        return format!("# {title}: this model's outputs cannot be named in Julia");
    };
    use crate::core::OutKind;
    let default_out = p.outputs.iter().all(|o| o.kind == OutKind::Sensor)
        || p.outputs.iter().all(|o| o.kind == OutKind::Qpos);
    let ins: Vec<usize> = s.ins[..nl].to_vec();
    let mut kw = vec![];
    if ins != (0..p.nu()).collect::<Vec<_>>() {
        kw.push(format!("inputs = [{}]", ins.iter().map(|i| (i + 1).to_string()).collect::<Vec<_>>().join(", ")));
    }
    if !default_out {
        kw.push(format!("outputs = [{}]", bases.iter().map(|b| format!("\"{b}\"")).collect::<Vec<_>>().join(", ")));
    }
    let uname = |i: usize| p.inputs[ins[i]].as_str();
    let yname = |i: usize| p.outputs[s.outs[i]].name.as_str();
    t += &format!("# a PID loop for {title}\n");
    for i in 0..nl {
        t += &format!("# u = {}, measured y = {}\n", uname(i), yname(i));
    }
    t += "using KinetusLab\nlab = connect_lab()   # this app\nm = lab_model(lab)    # its model\n";
    t += &if kw.is_empty() { "p = Plant(m)\n".to_string() } else { format!("p = Plant(m;\n    {})\n", kw.join(",\n    ")) };
    t += "T, Ts = lab_timing(lab)  # this page\n";
    let nkw = if s.nf == 100.0 { String::new() } else { format!("N = {}, ", n(if s.nf > 0.0 { s.nf } else { 1e6 })) };
    let sat = if s.umax > 0.0 { format!(",\n    umin = {}, umax = {}", n(-s.umax), n(s.umax)) } else { String::new() };
    let g = |i: usize| s.gains.get(i).copied().unwrap_or(s.gains[0]);
    if nl == 1 {
        let r = s.refs.first().copied().unwrap_or_else(Signal::off);
        let [kp, ki, kd] = g(0);
        t += &format!("# reference: {}\nr = {}\n", r.summary(true), julia_ref(&r));
        t += &format!("pid = PID(kp = {}, ki = {},\n    kd = {}, {nkw}r = r,\n    output = {},  # {}\n    Ts = Ts{sat})\n",
                      n(kp), n(ki), n(kd), pos[s.outs[0]] + 1, yname(0));
    } else {
        t += "# one PID per loop, commands added\npid = Decentralized(\n";
        for i in 0..nl {
            let [kp, ki, kd] = g(i);
            let r = s.refs.get(i).copied().unwrap_or_else(Signal::off);
            t += &format!("  # u = {}, measured y = {}: {}\n", uname(i), yname(i), r.summary(true));
            t += &format!("  PID(kp = {}, ki = {}, kd = {},\n    {nkw}r = {}, output = {}, input = {},\n    ninputs = {nl}, Ts = Ts{sat}){}\n",
                          n(kp), n(ki), n(kd), julia_ref(&r), pos[s.outs[i]] + 1, i + 1, if i + 1 < nl { "," } else { ")" });
        }
    }
    if s.disturbed {
        t += "# (the page's disturbances are not here)\n";
    }
    let moved = s.ic_q.iter().chain(&s.ic_v).any(|v| *v != 0.0);
    t += "# live in 3-D, then plotted here\n";
    if moved {
        let mut d = crate::mj::Data::new(&p.model);
        d.set_state(&p.make_state(&s.ic_q, &s.ic_v), crate::mj::STATE_FULL);
        let vec = |v: &[f64]| v.iter().map(|x| n(*x)).collect::<Vec<_>>().join(", ");
        t += "# from the initial state\n";
        t += &format!("res = animate!(lab, p, pid;\n    qpos = [{}]", vec(d.qpos()));
        if s.ic_v.iter().any(|v| *v != 0.0) {
            t += &format!(",\n    qvel = [{}]", vec(d.qvel()));
        }
        t += ")";
    } else {
        t += "res = animate!(lab, p, pid)";
    }
    t += "\n# to compare runs: tick Keep previous runs on this page,\n# or show!(lab, res; label = \"kp = 300\", clear = false)";
    t
}

/// "Try it in Julia" for a Model Builder model: its controller is the diagram's signal blocks,
/// written as `<name>_controller.jl` in the scripts folder.
pub fn builder_snippet(name: &str) -> String {
    let dir = script_folder().display().to_string().replace('\\', "/");
    format!("# KinetusLab's loop for {name}:
# its controller is {name}_controller.jl,
# which the app rewrites as you edit
using KinetusLab
lab = connect_lab()   # this app
m = lab_model(lab)    # its model
p = Plant(m)
T, Ts = lab_timing(lab)  # KinetusLab's stop time and time step
dir = \"{dir}\"
make = include(joinpath(dir,
    \"{name}_controller.jl\"))
ctrl, qpos0, qvel0 = make(p, Ts)
# live in 3-D, then plotted here
res = animate!(lab, p, ctrl;
    qpos = qpos0, qvel = qvel0)")
}

/// A controlled output that runs far away from its reference: "check the sign of the gains".
/// Far = beyond 10× the largest |r| (at least 1 in the output's unit, e.g. 1 rad or 1 m).
fn divergence_note(series: &[Series]) -> Option<String> {
    for s in series {
        let Some(target) = ref_target(&s.name) else { continue };
        let Some(y) = series.iter().find(|o| !o.input && o.name == target) else { continue };
        let rmax = s.v.iter().fold(0.0f64, |a, v| a.max(v.abs()));
        let limit = (10.0 * rmax).max(1.0);
        if let Some(i) = y.v.iter().position(|v| !v.is_finite() || v.abs() > limit) {
            let t = y.t.get(i).copied().unwrap_or(0.0);
            // one short line, the explanation after "\n" (shown on hover)
            return Some(format!("⚠ {target} went beyond ±{} at t = {} s: the loop looks unstable. Check the sign of the gains.\n\
                                 {target} ran far from its reference. A plant with a negative gain (e.g. the cart-pole or \
                                 Furuta pendulum angle) needs negative kp, ki, kd.", crate::core::fmt(limit), crate::core::fmt(t)));
        }
    }
    None
}

pub struct JuliaTab {
    pub(super) sys: SystemPanel,
    view: View3D,
    seen_gen: u64,
    series: Vec<Series>,
    /// when the last live state arrived, and its time
    last_frame: Option<(Instant, f64)>,
    /// the model Julia's frames are for has this many qpos
    nq: usize,
    /// the page's Julia script (▶ Run in Julia runs it in Julia Editor)
    pub(super) script: Option<PathBuf>,
    /// ■ Stop was pressed: the next POLL from Julia's animate! answers `stop`
    stop_at: Option<Instant>,
    /// Julia Editor's state from the last PING (None: not running) and when it was asked
    ide: (Option<Instant>, Option<String>),
    /// a live run is streaming samples: (number of y series, number of u series), in `series` order
    live_plot: Option<(usize, usize)>,
    /// where the live run's series start in `series` (the kept runs come before them)
    live_base: usize,
    /// "Keep previous runs" (F291): a new run from Julia keeps the runs before it, as "x (run 1)", …
    keep_runs: bool,
    /// fit the plots' axes to the data again on the next frame (a new run)
    reset_plot: bool,
    /// ▶ Run in Julia was pressed and no data has come yet
    pending: bool,
    /// the user just picked this page (Controller ▸ Julia Editor script): run the script once the model
    /// is ready, unless something is already plotted or running
    pub(super) start_on_show: bool,
    /// set while Julia's LOAD …	keep is handled: the new model keeps the plotted series
    pub(super) keep_series: bool,
    /// the PID page's loop (the app sets it before drawing the page) and the snippet made from it
    pub(super) try_spec: Option<TrySpec>,
    snippet: (Option<(Option<TrySpec>, u64, bool)>, String),
}

impl JuliaTab {
    pub fn new() -> Self {
        JuliaTab { sys: SystemPanel::new("julia", "msd"), view: View3D::new("julia3d"), seen_gen: 0, series: vec![],
                   last_frame: None, nq: 0, script: None, stop_at: None, ide: (None, None),
                   live_plot: None, live_base: 0, keep_runs: false, reset_plot: false, pending: false, start_on_show: false,
                   keep_series: false, try_spec: None,
                   snippet: (None, String::new()) }
    }

    pub fn csv(&self) -> (String, Vec<(String, Vec<f64>)>) {
        let mut cols = vec![];
        for s in &self.series {
            let tag = if s.input { "u" } else { "y" };
            cols.push((format!("t:{}", s.name), s.t.clone()));
            cols.push((format!("{tag}:{}", s.name), s.v.clone()));
        }
        ("julia.csv".into(), cols)
    }

    pub(super) fn view_mut(&mut self) -> &mut View3D {
        &mut self.view
    }

    /// Julia is streaming states right now.
    pub(super) fn live(&self) -> bool {
        self.last_frame.is_some_and(|(i, _)| i.elapsed().as_secs_f64() < 0.5)
    }

    /// POLL from Julia's animate!: stop when ■ Stop was pressed in the last few seconds.
    pub(super) fn poll(&mut self) -> String {
        match self.stop_at.take() {
            Some(t) if t.elapsed().as_secs_f64() < 5.0 => "stop".into(),
            _ => "run".into(),
        }
    }

    /// Write a new control script for the current model (a fresh file: earlier scripts are kept)
    /// and open it in Julia Editor in a new tab. Returns a status message.
    pub(super) fn new_script(&mut self) -> String {
        let Some(p) = self.sys.plant.clone() else { return "No valid model to write a script for".into() };
        let path = new_script_path(&p.name);
        let text = if self.sys.sel == SysSel::Builder { builder_script(&p.name) } else { control_script(&p) };
        if let Err(e) = std::fs::write(&path, text) {
            return format!("Could not write {}: {e}", path.display());
        }
        self.script = Some(path.clone());
        self.ide.0 = None;
        ide_open(&path)
    }

    pub(super) fn run_script(&mut self, link_error: Option<&str>) -> String {
        // another KinetusLab window has the link: the script would run with that one's model
        if let Some(e) = link_error {
            return format!("Not run: {e}");
        }
        // a Builder model runs the Builder's controller: a script written for another model, or one
        // that does not use the Builder's controller file, is replaced by a new one
        if self.sys.sel == SysSel::Builder {
            let name = self.sys.plant.as_ref().map(|p| p.name.clone()).unwrap_or_default();
            let wanted = format!("{name}_controller.jl");
            if self.script.as_ref().is_some_and(|p| std::fs::read_to_string(p).map_or(true, |s| !s.contains(&wanted))) {
                self.script = None;
            }
        }
        if self.script.as_ref().is_none_or(|p| !p.is_file()) {
            let m = self.new_script();
            if self.script.as_ref().is_none_or(|p| !p.is_file()) {
                return m;
            }
        }
        self.stop_at = None;
        self.ide.0 = None;
        // a re-run starts on clean plots (or keeps the runs before it)
        self.new_run();
        self.live_plot = None;
        self.reset_plot = true;
        self.pending = true;
        let path = self.script.clone().unwrap();
        match ide_link::send(&format!("RUN {}", path.display())) {
            Ok(_) => format!("Running {} in Julia Editor", file_name(&path)),
            Err(_) => super::launch_ide_args(&["--run"], Some(&path)),
        }
    }

    pub(super) fn stop(&mut self) -> String {
        self.stop_at = Some(Instant::now());
        self.ide.0 = None;
        if self.live() {
            return "Stopping the Julia simulation…".into();
        }
        // not animating: stop whatever Julia Editor is running (Ctrl+C, then a restart if needed)
        match ide_link::send("PING") {
            Ok(s) if s == "busy" => match ide_link::send("STOP") {
                Ok(_) => "Stopped the code running in Julia Editor (Julia restarts)".into(),
                Err(e) => format!("Could not stop Julia Editor: {e}"),
            },
            Ok(_) => "Julia is not running anything".into(),
            Err(_) => "Julia Editor is not running".into(),
        }
    }

    /// A command from Julia for this page (states, trajectories, plots).
    pub(super) fn on_link(&mut self, cmd: LinkCmd) -> Result<String, String> {
        match cmd {
            LinkCmd::Frame { t, qpos } => {
                if qpos.len() == self.nq {
                    if !self.live() {
                        self.view.stop();
                    }
                    self.view.show_qpos(&qpos);
                    self.last_frame = Some((Instant::now(), t));
                }
                Ok(String::new())
            }
            LinkCmd::Traj { t, qpos, play } => {
                if qpos.len() != t.len() * self.nq {
                    return Err(format!("the trajectory has {} values per sample; the app's model has nq = {}",
                                       qpos.len() / t.len().max(1), self.nq));
                }
                self.view.set_trajectory(t, qpos, play);
                // the run is over: fit the whole run
                self.reset_plot = true;
                Ok(String::new())
            }
            LinkCmd::SeriesClear => {
                self.new_run();
                self.live_plot = None;
                Ok(String::new())
            }
            LinkCmd::LiveBegin { y, u, yu, uu, .. } => {
                self.new_run();
                self.reset_plot = true;
                self.pending = false;
                self.live_plot = Some((y.len(), u.len()));
                self.live_base = self.series.len();
                // the units Julia sent (WP51: also for outputs = :state) split the panels
                for (input, names, units) in [(false, y, yu), (true, u, uu)] {
                    for (k, name) in names.into_iter().enumerate() {
                        let unit = units.get(k).filter(|u| !u.is_empty()).cloned();
                        self.series.push(Series { input, name, t: vec![], v: vec![], style: SeriesStyle { unit, ..SeriesStyle::default() } });
                    }
                }
                Ok(String::new())
            }
            LinkCmd::Live { t, y, u, .. } => {
                let Some((ny, nu)) = self.live_plot else { return Ok(String::new()) };
                let n = t.len();
                let b = self.live_base;
                if y.len() != n * ny || u.len() != n * nu || self.series.len() != b + ny + nu {
                    return Ok(String::new()); // samples for another run: ignore
                }
                for k in 0..n {
                    for j in 0..ny {
                        self.series[b + j].t.push(t[k]);
                        self.series[b + j].v.push(y[k * ny + j]);
                    }
                    for j in 0..nu {
                        self.series[b + ny + j].t.push(t[k]);
                        self.series[b + ny + j].v.push(u[k * nu + j]);
                    }
                }
                Ok(String::new())
            }
            LinkCmd::Series { input, name, t, v, style } => {
                self.live_plot = None;
                self.reset_plot = true;
                self.pending = false;
                self.series.retain(|s| !(s.input == input && s.name == name));
                self.series.push(Series { input, name, t, v, style });
                Ok(String::new())
            }
            _ => Err("not for the Julia page".into()),
        }
    }

    /// A new run from Julia starts: clean plots, or with "Keep previous runs" the current run's
    /// series are kept as "x (run N)" (at most 4 kept runs, the oldest dropped).
    fn new_run(&mut self) {
        if !self.keep_runs {
            self.series.clear();
            return;
        }
        self.series.retain(|s| !s.t.is_empty());
        let n = self.series.iter().filter_map(|s| run_no(&s.name)).max().unwrap_or(0) + 1;
        if self.series.iter().any(|s| run_of(&s.name).is_empty()) {
            for s in self.series.iter_mut().filter(|s| run_of(&s.name).is_empty()) {
                s.name = with_run(&s.name, n);
            }
            let mut kept: Vec<usize> = self.series.iter().filter_map(|s| run_no(&s.name)).collect();
            kept.sort_unstable();
            kept.dedup();
            if kept.len() > 4 {
                let cut = kept[kept.len() - 4];
                self.series.retain(|s| run_no(&s.name).is_none_or(|k| k >= cut));
            }
        }
    }

    /// The "Try it in Julia" text for the current model (made again when the PID page's loop or the
    /// model changes).
    fn snippet_text(&mut self, builder: bool) -> &str {
        let key = Some((self.try_spec.clone(), self.sys.generation, builder));
        if key != self.snippet.0 || self.snippet.1.is_empty() {
            self.snippet.1 = match (&self.sys.plant, &self.try_spec) {
                (Some(p), _) if builder => builder_snippet(&p.name),
                (Some(p), Some(s)) => try_snippet(p, s),
                (Some(p), None) => try_snippet(p, &pid_page_defaults(p)),
                (None, _) => "# no valid model".into(),
            };
            self.snippet.0 = key;
        }
        &self.snippet.1
    }

    /// Keep up with the shared model (also while another page is shown: Julia may send to this one).
    pub(super) fn sync(&mut self, shared: &mut Shared) {
        self.sys.sync(&shared.registry, &mut shared.model);
        if self.sys.generation != self.seen_gen {
            self.seen_gen = self.sys.generation;
            if let Some(p) = self.sys.plant.clone() {
                self.view.set_plant(&p);
                self.nq = p.nq();
            }
            // a new model: clean plots (unless Julia's show_model!(…; clear = false) keeps them)
            if !self.keep_series {
                self.series.clear();
            }
            self.live_plot = None;
            self.last_frame = None;
        }
    }

    /// `deco` draws the workspace's shared parts: the header at the top of the controls and the
    /// graph-tab strip above the plots.
    pub fn ui(&mut self, ui: &mut Ui, shared: &mut Shared, deco: &mut dyn FnMut(&mut Ui, Slot)) {
        self.sync(shared);
        let live = self.live();
        let mut action: Option<Act> = None;
        let builder = self.sys.sel == SysSel::Builder;
        let snippet = self.snippet_text(builder).to_string();
        controls_panel(ui, "work_controls", |ui| {
            deco(ui, Slot::Header);
            self.sys.ui(ui, &shared.registry, &mut shared.model);
            shared.pick.picture(ui, super::pick::PageUse::Controller);
            ui.heading("⨍ Julia Editor script");
            small_hint(ui, "Run a Julia script that calls connect_lab(). Its runs appear here: in 3-D and in the plots below.");
            ui.add_space(4.0);
            // F202: connected / the last session ended / waiting (only when nothing came yet)
            let (txt, col) = link_status(&shared.link, &self.series);
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("●").color(col));
                ui.label(RichText::new(txt).strong());
            });
            if shared.link.error.is_none() && shared.link.clients == 0 && shared.link.last_end.is_some() {
                ui.label(RichText::new(format!("Waiting for the next one on port {}", shared.link.port)).small().weak());
            }
            if live {
                let t = self.last_frame.map(|f| f.1).unwrap_or(0.0);
                ui.label(RichText::new(format!("Live from Julia: t = {t:.2} s (plots update as it runs)")).color(pal().ok));
            }
            ui.separator();
            ui.label(RichText::new("Timing (Julia uses these)").strong());
            egui::Grid::new("jl_timing").num_columns(2).spacing([8.0, 4.0]).show(ui, |ui| {
                ui.label("Simulation time");
                ui.add(super::common::time_drag(&mut shared.loop_spec.duration).range(0.01..=600.0))
                    .on_hover_text("T in Julia (lab_timing)");
                ui.end_row();
                ui.label("Sampling time Ts");
                ui.add(super::common::time_drag(&mut shared.loop_spec.ts).range(0.0001..=1.0))
                    .on_hover_text("The controller's sampling time (zero-order hold). The time step h is in KinetusLab's toolbar (Step h).");
                ui.end_row();
            });
            ui.label(RichText::new("Used by animate! when your script sets no T or Ts.").small().weak())
                .on_hover_text("animate!(lab, p, controller) runs for T with the controller sampled every Ts when the script \
                                gives no T / Ts of its own (a PID uses its own Ts); T, Ts = lab_timing(lab) reads them.");
            ui.separator();
            ui.label(RichText::new("Script").strong());
            if self.ide.0.is_none_or(|t| t.elapsed().as_secs_f64() > 1.0) {
                self.ide = (Some(Instant::now()), ide_link::send("PING").ok());
            }
            ui.ctx().request_repaint_after(std::time::Duration::from_millis(1100));
            let (ide_txt, ide_col) = match self.ide.1.as_deref() {
                None => ("Julia Editor is not running", pal().muted),
                Some("busy") => ("Julia Editor: running code", pal().warn),
                Some("starting") => ("Julia Editor: starting Julia", pal().warn),
                Some(_) => ("Julia Editor: ready", pal().ok),
            };
            ui.horizontal_wrapped(|ui| {
                ui.label(RichText::new("●").color(ide_col));
                ui.label(ide_txt);
            });
            match &self.script {
                Some(p) => {
                    ui.label(RichText::new(format!("📄 {}", file_name(p))).monospace()).on_hover_text(p.display().to_string());
                }
                None => small_hint(ui, "No script yet: ▶ Run writes one for this model (or + New script)."),
            }
            ui.horizontal_wrapped(|ui| {
                let run = egui::Button::new(RichText::new("▶ Run in Julia").strong().color(super::theme::on_fill(pal().ok))).fill(pal().ok);
                if ui.add(run).on_hover_text("Run the script in Julia Editor; starts Julia Editor if needed  ·  F5").clicked() || super::common::take_run_key(ui) {
                    action = Some(Act::Run);
                }
                if ui.button("■ Stop").on_hover_text("Stop the Julia run: animate! ends early and the result so far is \
                                                       shown. Other running code is stopped by restarting Julia.").clicked() {
                    action = Some(Act::Stop);
                }
            });
            ui.horizontal_wrapped(|ui| {
                if ui.button("✎ Open in Julia Editor").on_hover_text("Show the script in Julia Editor (starts it if needed)").clicked() {
                    action = Some(Act::Open);
                }
                if ui.button("+ New script").on_hover_text("Write a new control script for the current model and open it \
                                                            in a new tab in Julia Editor").clicked() {
                    action = Some(Act::New);
                }
            });
            let mut ask = super::read_settings().get("ask_julia_script").and_then(|v| v.as_bool()).unwrap_or(true);
            if ui.checkbox(&mut ask, "Offer a new script when the model changes").changed() {
                super::write_setting("ask_julia_script", serde_json::Value::from(ask));
            }
            ui.separator();
            // F291: as on the other pages
            if ui.checkbox(&mut self.keep_runs, "Keep previous runs")
                .on_hover_text("A new run from Julia keeps the runs before it (up to 4), named \"x (run 1)\", \"x (run 2)\", …, \
                                to compare (e.g. two gains). In a script: show!(lab, res; label = \"kp = 300\", clear = false).")
                .changed() && !self.keep_runs {
                self.series.retain(|s| run_no(&s.name).is_none());
            }
            if !self.series.is_empty() {
                ui.horizontal(|ui| {
                    ui.label(RichText::new(format!("{} plotted signals", self.series.len())).strong());
                    if ui.small_button("clear").clicked() {
                        self.series.clear();
                    }
                });
                // with plots shown, the Try-it code folds away here (F292: without plots it fills
                // the plot area)
                ui.separator();
                egui::CollapsingHeader::new(RichText::new("Try it: this model's loop in Julia").strong())
                    .id_salt("jl_try_head").default_open(false).show(ui, |ui| try_it_ui(ui, &snippet, builder, "jl_try"));
            }
        });
        // Controller ▸ Julia Editor script was just picked: run the page's script (written for this model the
        // first time) unless something is plotted, running, or Julia Editor is busy with other code
        // (kept until the page has its model: the first frame after a switch may not have it yet)
        if self.start_on_show && action.is_none() && self.sys.plant.is_some() {
            self.start_on_show = false;
            let idle = self.series.is_empty() && !self.pending && !live && self.ide.1.as_deref() != Some("busy");
            if idle {
                action = Some(Act::Run);
            }
        }
        if let Some(a) = action {
            shared.status = match a {
                Act::Run => self.run_script(shared.link.error.as_deref()),
                Act::Stop => self.stop(),
                Act::New => self.new_script(),
                Act::Open => match self.script.clone() {
                    Some(p) if p.is_file() => ide_open(&p),
                    _ => match ide_link::send("FOCUS") {
                        Ok(_) => "Julia Editor is open".into(),
                        Err(_) => super::launch_ide(None),
                    },
                },
            };
        }

        egui::CentralPanel::default().show(ui, |ui| {
            let view = &mut self.view;
            let sys = &mut self.sys;
            top_split_w(ui, "work_ctrl", 0.45, 0.4, |ui, h| view.ui(ui, h, !live), |ui| {
                ui.label(RichText::new("The model Julia uses").size(15.0).strong().color(pal().heading));
                small_hint(ui, "Julia uses this model: lab_model(lab) reads it, show_model!(lab, m) replaces it.");
                // this column is about the model, so the ∑ section stays here in full (WP3)
                sys.math_ui(ui);
            });
            if self.series.is_empty() {
                ui.add_space(12.0);
                let msg = if self.pending {
                    "Running in Julia… the plots start again from t = 0 when the simulation does."
                } else {
                    "Nothing plotted yet: run a simulation from Julia with animate!(lab, …) or show!(lab, result)."
                };
                ui.label(RichText::new(msg).weak());
                // F292 (UX N16): the empty plot area holds the Try-it code at full width
                ui.add_space(6.0);
                egui::ScrollArea::vertical().id_salt("jl_empty").auto_shrink([false, false])
                    .show(ui, |ui| try_it_ui(ui, &snippet, builder, "jl_try_big"));
                return;
            }
            let reset = std::mem::take(&mut self.reset_plot);
            let cursor = if live { None } else { self.view.time() };
            // while samples stream in, keep the time axis at 0…T so the curves grow in place
            let t_end = (live && self.live_plot.is_some()).then_some(shared.loop_spec.duration);
            // F218: its own row above the plots (it ran into the first plot's y label)
            if let Some(w) = divergence_note(&self.series) {
                let (short, why) = w.split_once('\n').unwrap_or((w.as_str(), ""));
                ui.add(egui::Label::new(RichText::new(short).color(pal().warn)).wrap()).on_hover_text(why);
                ui.add_space(6.0);
            }
            let groups = panel_groups(&self.series, self.sys.plant.as_deref());
            // up to 6 panels share the height (F201): each at least 80 px; more scroll (RS N3)
            let n = groups.len().max(1) as f32;
            let h = ((ui.available_height() - 12.0 * (n - 1.0)) / n).max(80.0);
            egui::ScrollArea::vertical().id_salt("jl_plots").auto_shrink([false, false]).show(ui, |ui| {
            for (gi, g) in groups.iter().enumerate() {
                // a short panel: the y axis shows only the unit (its legend names the signals), so the
                // titles do not run into the next panel; "t [s]" under the last panel only
                // (also when the label is longer than the panel is high: a rotated label would run out of it)
                let long = g.label.chars().count() as f32 * 7.5 > h - 8.0;
                let ylab = if h < 170.0 || long { g.label.rfind(" [").map_or(g.label.clone(), |i| g.label[i + 1..].to_string()) } else { g.label.clone() };
                let mut plot = Plot::new(("jl_panel", gi)).height(h).link_axis("jl_link", [true, false])
                    .link_cursor("jl_link", [true, false]).axes().y_axis_label(ylab);
                if gi + 1 == groups.len() || h >= 170.0 {
                    plot = plot.x_axis_label("t [s]");
                }
                // F201: more than 3 entries: the legend goes into a gutter right of the plot
                let mut lines = panel_lines(&self.series, g);
                // F277: a Builder input that also carries a disturbance says so ("Car_f (controller +
                // disturbance)"), so a step in it is not read as the controller's doing
                if self.sys.sel == SysSel::Builder {
                    for l in lines.iter_mut().filter(|l| l.s.input) {
                        let base = l.name.split(" (").next().unwrap_or("").to_string();
                        if let Some((_, note)) = shared.registry.live_input_notes.iter().find(|(a, _)| *a == base) {
                            l.name = l.name.replacen(&base, &format!("{base} ({note})"), 1);
                        }
                    }
                }
                let gutter = lines.len() > 3;
                if gutter {
                    plot = plot.width((ui.available_width() - GUTTER_W).max(200.0));
                } else {
                    plot = plot.legend(plot_legend());
                }
                let ys: Vec<&[f64]> = g.series.iter().map(|s| s.v.as_slice()).collect();
                plot = plot.pad_flat(&ys);
                if let Some(te) = t_end {
                    plot = plot.include_x(0.0).include_x(te).reset();
                } else {
                    // the time axis spans the samples exactly: it starts at the first one (not before 0)
                    let (t0, t1) = self.series.iter().filter_map(|s| Some((*s.t.first()?, *s.t.last()?)))
                        .fold((f64::INFINITY, f64::NEG_INFINITY), |(a, b), (x, y)| (a.min(x), b.max(y)));
                    if t0 < t1 {
                        plot = plot.include_x(t0).include_x(t1).set_margin_fraction(egui::vec2(0.0, 0.05));
                    }
                    if reset {
                        plot = plot.reset();
                    }
                }
                let show = |ui: &mut Ui| {
                    plot.show(ui, |pu| {
                        if let Some(c) = cursor {
                            pu.vline(egui_plot::VLine::new("", c).color(pal().cursor));
                        }
                        for l in &lines {
                            pu.line(Line::new(l.name.clone(), pts(&l.s.t, &l.s.v)).color(l.color).width(l.width).style(l.style));
                        }
                    });
                };
                if gutter {
                    ui.horizontal_top(|ui| {
                        show(ui);
                        ui.vertical(|ui| {
                            ui.set_max_width(GUTTER_W - 12.0);
                            for l in &lines {
                                legend_row(ui, l);
                            }
                        });
                    });
                } else {
                    show(ui);
                }
                ui.add_space(4.0);
            }
            });
        });
        if live {
            ui.ctx().request_repaint();
        }
    }
}

/// "Try it": the code that runs this model's loop from Julia, with 📋 Copy above it.
fn try_it_ui(ui: &mut Ui, snippet: &str, builder: bool, salt: &str) {
    ui.horizontal_wrapped(|ui| {
        ui.label(RichText::new("Try it in Julia Editor").strong());
        small_hint(ui, if builder { "KinetusLab's controller, run from Julia:" }
                       else { "a PID loop for this model (preset gains, output and reference), run from Julia:" });
    });
    if ui.button("📋 Copy").on_hover_text("Copy the code; paste it into Julia Editor and run it").clicked() {
        ui.ctx().copy_text(snippet.to_string());
    }
    egui::ScrollArea::horizontal().id_salt(salt).show(ui, |ui| {
        egui::Frame::new().fill(ui.visuals().extreme_bg_color).corner_radius(4.0).inner_margin(6).show(ui, |ui| {
            ui.add(egui::Label::new(super::jl_syntax::highlight(snippet, 12.5)).wrap_mode(egui::TextWrapMode::Extend));
        });
    });
    small_hint(ui, "Also: show_model!(lab, m) shows another model on every page, show!(lab, simulate(…)) \
                    replays and plots a result, lab_plot!(lab, t, v) plots any signal, frame!(lab, data) shows one state.");
}

/// The link's status line and colour (F202): "Connected" while a Julia session is attached, else
/// when the last one ended and what it left on the page, and "Waiting for Julia" only when nothing
/// has come yet.
fn link_status(link: &LinkInfo, series: &[Series]) -> (String, egui::Color32) {
    match (&link.error, link.clients, &link.last_end) {
        (Some(e), _, _) => (format!("Link off: {e}"), pal().bad),
        (None, 1, _) => (format!("Connected to Julia (port {})", link.port), pal().ok),
        (None, n, _) if n > 1 => (format!("Connected to {n} Julia sessions (port {})", link.port), pal().ok),
        (None, _, Some(t)) => {
            let mut runs: Vec<&str> = series.iter().map(|s| run_of(&s.name)).collect();
            runs.dedup();
            runs.sort_unstable();
            runs.dedup();
            let shown = match runs.len() {
                0 => "nothing plotted".to_string(),
                1 => "1 run shown".to_string(),
                n => format!("{n} runs shown"),
            };
            (format!("Last Julia session ended {t} ({shown})"), pal().muted)
        }
        (None, _, None) if link.received => (format!("Julia is not connected (port {})", link.port), pal().muted),
        (None, _, None) => (format!("Waiting for Julia on port {}", link.port), pal().muted),
    }
}

/// "reference r (y)" → "y": the output a reference belongs to.
fn ref_target(name: &str) -> Option<&str> {
    name.strip_prefix("reference r (").and_then(|r| r.strip_suffix(')'))
}

/// A signal's colour, as on the other pages: Julia's own colour if it sent one, the MuJoCo colour for
/// the only output, the input colour for the only input, else one colour per signal name.
fn series_color(all: &[Series], s: &Series) -> egui::Color32 {
    if let Some([r, g, b]) = s.style.color {
        return egui::Color32::from_rgb(r, g, b);
    }
    let plain = |o: &&Series| o.input == s.input && ref_target(&o.name).is_none();
    let n = all.iter().filter(plain).count();
    match (n, s.input) {
        (1, false) => pal().mj,
        (1, true) => pal().u,
        // with a reference on the page, the signals never take its orange (F275): the k-th
        // signal name gets the k-th colour of the run palette without it
        _ if all.iter().any(|o| ref_target(&o.name).is_some()) => {
            let mut names: Vec<&str> = vec![];
            for o in all.iter().filter(plain) {
                if !names.contains(&o.name.as_str()) {
                    names.push(&o.name);
                }
            }
            let k = names.iter().position(|x| *x == s.name).unwrap_or(0);
            let pool: Vec<egui::Color32> = pal().runs.iter().copied().filter(|c| *c != pal().runs[1] && *c != pal().reference).collect();
            pool[k % pool.len()]
        }
        _ => signal_color(&s.name),
    }
}

/// Width of the legend gutter right of a plot with more than 3 entries.
const GUTTER_W: f32 = 190.0;

/// One plot panel of the Julia page: its label and its signals.
struct Panel<'a> {
    label: String,
    series: Vec<&'a Series>,
}

/// The most panels the Julia page shows; inputs and outputs never share one.
const MAX_PANELS: usize = 6;

/// "x (run 2)" → "run 2", "x (kd = 3)" → "kd = 3": the run a signal belongs to, from the label
/// show!(…; label) or "Keep previous runs" gave it ("" for an unlabelled one). F278: every
/// labelled run counts in the link status.
fn run_of(name: &str) -> &str {
    let base = ref_target(name).unwrap_or(name);
    base.strip_suffix(')').and_then(|b| b.rsplit_once(" (")).map(|(_, r)| r).unwrap_or("")
}

/// "x (run 3)" → 3.
fn run_no(name: &str) -> Option<usize> {
    run_of(name).strip_prefix("run ")?.trim().parse().ok()
}

/// "x" → "x (run n)"; a reference "reference r (x)" → "reference r (x (run n))", so it still
/// belongs to its output.
fn with_run(name: &str, n: usize) -> String {
    match ref_target(name) {
        Some(t) => format!("reference r ({t} (run {n}))"),
        None => format!("{name} (run {n})"),
    }
}

/// The Julia page's panels (F201): one per physical unit, outputs first (the panel with a reference
/// on top), then the inputs, at most 6 panels and never inputs with outputs. When more units remain,
/// they share the last panel of their kind, which is labelled with all its units
/// ("outputs y [m/s, rad/s]").
fn panel_groups<'a>(series: &'a [Series], plant: Option<&crate::core::Plant>) -> Vec<Panel<'a>> {
    // the unit Julia sent, else the plant's for the signal's name; a run label "x (run 2)" is looked
    // up as "x" (show!(…; label))
    let unit = |s: &Series| -> Option<String> {
        if let Some(u) = &s.style.unit {
            return Some(u.clone());
        }
        let p = plant?;
        let lookup = |name: &str| -> Option<&'static str> {
            if s.input {
                p.inputs.iter().position(|n| n == name).and_then(|i| p.input_unit(i))
            } else {
                p.output_index(name).and_then(|i| p.output_unit(i))
            }
        };
        let base = ref_target(&s.name).unwrap_or(&s.name);
        lookup(base).or_else(|| base.rsplit_once(" (").filter(|_| base.ends_with(')')).and_then(|(b, _)| lookup(b))).map(String::from)
    };
    // F275: the controlled output (one with a reference) and its reference get their own panel
    let controlled = |s: &Series| !s.input && (ref_target(&s.name).is_some()
        || series.iter().any(|o| ref_target(&o.name) == Some(s.name.as_str())));
    let key = |s: &Series| (controlled(s), unit(s));
    let keys_of = |input: bool| -> Vec<(bool, Option<String>)> {
        let mut k: Vec<(bool, Option<String>)> = vec![];
        for s in series.iter().filter(|s| s.input == input) {
            let u = key(s);
            if !k.contains(&u) {
                k.push(u);
            }
        }
        k
    };
    let (ko, ki) = (keys_of(false), keys_of(true));
    let out_slots = ko.len().min(MAX_PANELS - ki.len().min(1));
    let in_slots = ki.len().min(MAX_PANELS - out_slots);
    let mut out: Vec<(Panel, bool)> = vec![];
    for (input, keys, slots) in [(false, &ko, out_slots), (true, &ki, in_slots)] {
        let first = out.len();
        for _ in 0..slots {
            out.push((Panel { label: String::new(), series: vec![] }, input));
        }
        for s in series.iter().filter(|s| s.input == input) {
            let k = keys.iter().position(|k| *k == key(s)).unwrap_or(0).min(slots.saturating_sub(1));
            out[first + k].0.series.push(s);
        }
    }
    // the controlled output (the one with a reference) on top
    out.sort_by_key(|(p, input)| (*input, !p.series.iter().any(|s| ref_target(&s.name).is_some())));
    for (p, input) in out.iter_mut() {
        let plain: Vec<&str> = p.series.iter().filter(|s| ref_target(&s.name).is_none()).map(|s| s.name.as_str()).collect();
        let what = if plain.len() == 1 { plain[0].to_string() } else if *input { "inputs u".into() } else { "outputs y".into() };
        let mut units: Vec<String> = vec![];
        for s in &p.series {
            if let Some(u) = unit(s) {
                if !units.contains(&u) {
                    units.push(u);
                }
            }
        }
        p.label = match units.len() {
            0 => what,
            1 => crate::core::with_unit(&what, Some(&units[0])),
            _ => format!("{what} [{}]", units.join(", ")),
        };
    }
    out.into_iter().map(|(p, _)| p).filter(|p| !p.series.is_empty()).collect()
}

/// The k-th signal of one run in a panel: solid, dashed, dotted, long-dashed (F201; egui_plot has
/// no dash-dot, the long dash stands in for it).
fn kth_style(k: usize) -> egui_plot::LineStyle {
    use egui_plot::LineStyle;
    match k % 4 {
        0 => LineStyle::Solid,
        1 => LineStyle::Dashed { length: 7.0 },
        2 => LineStyle::Dotted { spacing: 4.0 },
        _ => LineStyle::Dashed { length: 16.0 },
    }
}

/// A line of a panel as drawn (plot and gutter legend).
struct PanelLine<'a> {
    s: &'a Series,
    name: String,
    color: egui::Color32,
    width: f32,
    style: egui_plot::LineStyle,
}

/// The panel's lines: signals first, references on top (dashed, in the reference colour: F275). Within
/// one run the k-th signal gets line style k, also when Julia chose its colour; a dash Julia asked
/// for is kept.
fn panel_lines<'a>(all: &'a [Series], g: &Panel<'a>) -> Vec<PanelLine<'a>> {
    let mut v = vec![];
    let mut per_run: Vec<(&str, usize)> = vec![];
    for s in g.series.iter().filter(|s| ref_target(&s.name).is_none()) {
        let run = run_of(&s.name);
        let k = match per_run.iter_mut().find(|(r, _)| *r == run) {
            Some((_, n)) => {
                *n += 1;
                *n - 1
            }
            None => {
                per_run.push((run, 1));
                0
            }
        };
        let style = match s.style.dash {
            Dash::Solid => kth_style(k),
            Dash::Dash => egui_plot::LineStyle::dashed_loose(),
            Dash::Dot => egui_plot::LineStyle::dotted_dense(),
        };
        // a dotted line drawn thin, so it reads as a dot pattern, not a row of beads (F218)
        let width = s.style.width.unwrap_or(2.0);
        let width = if matches!(style, egui_plot::LineStyle::Dotted { .. }) { width.min(1.4) } else { width };
        v.push(PanelLine { s, name: s.name.clone(), color: series_color(all, s), width, style });
    }
    for s in g.series.iter() {
        if let Some(target) = ref_target(&s.name) {
            let _ = target;
            let color = pal().reference;
            let style = if s.style.dash == Dash::Dot { egui_plot::LineStyle::dotted_dense() } else { egui_plot::LineStyle::dashed_loose() };
            v.push(PanelLine { s, name: s.name.clone(), color, width: s.style.width.unwrap_or(2.0), style });
        }
    }
    v
}

/// One row of a gutter legend: a sample of the line and its name.
fn legend_row(ui: &mut Ui, l: &PanelLine) {
    ui.horizontal(|ui| {
        let (r, _) = ui.allocate_exact_size(egui::vec2(30.0, 14.0), egui::Sense::hover());
        let path = [r.left_center(), r.right_center()];
        let stroke = egui::Stroke::new(l.width, l.color);
        let p = ui.painter();
        match l.style {
            egui_plot::LineStyle::Solid => {
                p.line_segment(path, stroke);
            }
            egui_plot::LineStyle::Dashed { length } => {
                p.extend(egui::Shape::dashed_line(&path, stroke, length.min(12.0), length.min(12.0) * 0.6));
            }
            egui_plot::LineStyle::Dotted { spacing } => {
                p.extend(egui::Shape::dotted_line(&path, l.color, spacing, l.width * 0.6));
            }
        }
        ui.add(egui::Label::new(RichText::new(&l.name).small()).wrap());
    });
}

enum Act {
    Run,
    Stop,
    Open,
    New,
}

fn file_name(p: &Path) -> String {
    p.file_name().map(|f| f.to_string_lossy().into_owned()).unwrap_or_default()
}

/// Where new scripts go: Julia Editor's current folder (Documents\KinetusLab by default; next to the
/// settings when MUJOCO_LAB_MODELS points elsewhere, as in tests).
pub(super) fn script_folder() -> PathBuf {
    let d = super::read_settings().get("ide_folder").and_then(|v| v.as_str().map(PathBuf::from)).filter(|p| p.is_dir())
        .unwrap_or_else(|| {
            if std::env::var_os("MUJOCO_LAB_MODELS").is_some() {
                return super::settings_dir();
            }
            crate::app_folder(&std::env::var_os("USERPROFILE").map(|h| PathBuf::from(h).join("Documents"))
                .unwrap_or_else(std::env::temp_dir), false)
        });
    let _ = std::fs::create_dir_all(&d);
    d
}

/// A file name not used yet: control_<model>.jl, control_<model>_2.jl, …
pub(super) fn new_script_path(model: &str) -> PathBuf {
    let dir = script_folder();
    let base = format!("control_{}", super::sanitize(model).to_lowercase());
    (1..).map(|i| dir.join(if i == 1 { format!("{base}.jl") } else { format!("{base}_{i}.jl") }))
        .find(|f| !f.exists()).unwrap()
}

/// Open `path` in Julia Editor (a new tab), starting Julia Editor if it is not running.
pub(super) fn ide_open(path: &Path) -> String {
    match ide_link::send(&format!("OPEN {}", path.display())) {
        Ok(_) => format!("Opened {} in Julia Editor", file_name(path)),
        Err(_) => super::launch_ide(Some(path)),
    }
}

/// A control script for a Model Builder model: its controller is the diagram's signal blocks
/// (`<name>_controller.jl`, which the app rewrites whenever the diagram changes).
pub fn builder_script(name: &str) -> String {
    let mut s = format!("# Control script for KinetusLab model \"{name}\", written by KinetusLab.\n");
    s += "# The controller is KinetusLab's signal blocks: KinetusLab writes them to\n";
    s += &format!("# {name}_controller.jl (next to this script) and rewrites it whenever you edit the diagram,\n");
    s += "# so this run matches ▶ Run in KinetusLab. T and Ts follow its stop time and time step.\n";
    s += "# Run it with F5 here or with \"Run in Julia\" in KinetusLab; \"Stop\" there ends the run.\n\n";
    s += "## Connect to KinetusLab and take its model\nusing KinetusLab\nlab = connect_lab()\nm = lab_model(lab)\np = Plant(m)\n";
    s += "T, Ts = lab_timing(lab)\n";
    s += "println(\"inputs: \", input_labels(p), \"   outputs: \", output_labels(p), \"   T = $T s, Ts = $Ts s\")\n\n";
    s += "## KinetusLab's controller (its signal blocks) and initial state\n";
    s += &format!("make = include(joinpath(@__DIR__, \"{name}_controller.jl\"))\n");
    s += "ctrl, qpos0, qvel0 = make(p, Ts)\n\n";
    s += "## Run it live in KinetusLab (3-D view and plots as it runs)\n";
    s += "r = animate!(lab, p, ctrl; qpos = qpos0, qvel = qvel0)\n";
    s += "\n## Look at the result here\nprintln(\"y(end) = \", round.(r.y[end, :], digits = 4))\n";
    s
}

/// A control script for the model `p`: connect, read the app's timing, a PID per loop, animate!.
///
/// A built-in system gets the gains, output and start of the page's "Try it" box: one generic PID on
/// output 1 let the cart-pole fall (review 2026-12-18).
pub fn control_script(p: &Plant) -> String {
    let nu = p.inputs.len();
    let sensors: Vec<String> = p.outputs.iter().filter(|o| matches!(o.kind, crate::core::OutKind::Sensor))
        .map(|o| o.name.clone()).collect();
    let mut s = format!("# Control script for the model \"{}\", written by KinetusLab.\n", p.name);
    s += &format!("# Inputs u (actuators): {}\n", if nu == 0 { "none".to_string() } else { p.inputs.join(", ") });
    s += &format!("# Sensors: {}\n",
                  if sensors.is_empty() { "none (the outputs are the joint positions)".to_string() } else { sensors.join(", ") });
    s += "# KinetusLab sets the simulation time T and the sampling time Ts (Control > Julia page).\n";
    s += "# Run it with F5 here or with \"Run in Julia\" in KinetusLab; \"Stop\" there ends the run.\n";
    s += "# Ctrl+Enter runs only the section (between ## lines) the cursor is in.\n\n";
    s += "## Connect to KinetusLab and take its model\nusing KinetusLab\nlab = connect_lab()\nm = lab_model(lab)\np = Plant(m)\n";
    s += "T, Ts = lab_timing(lab)\n";
    s += "println(\"inputs: \", input_labels(p), \"   outputs: \", output_labels(p), \"   T = $T s, Ts = $Ts s\")\n\n";
    if nu == 0 {
        s += "## No actuators: the free response (no controller)\nr = animate!(lab, p)\n";
    } else if let (1, Some((tune, out, start))) = (nu, tuned_pid(p)) {
        s += &tune;
        s += "\n## Run it live in KinetusLab (3-D view, then plots)\n";
        s += &match start {
            Some(q) => format!("# from a small tilt, so that the controller has something to do ({out})\nr = animate!(lab, p, ctrl; qpos = [{q}])\n"),
            None => "r = animate!(lab, p, ctrl)\n".to_string(),
        };
    } else if nu == 1 {
        s += "## Controller: a PID from output 1 to the input (tune the gains, or write (t, y) -> u yourself)\n";
        s += "r = t -> t >= 0.5 ? 0.1 : 0.0   # reference: step 0.1 at t = 0.5 s \n";
        s += "ctrl = PID(kp = 10.0, ki = 1.0, kd = 1.0, r = r, Ts = Ts)\n\n";
        s += "## Run it live in KinetusLab (3-D view, then plots)\nr = animate!(lab, p, ctrl)\n";
    } else {
        s += &format!("## Controller: one PID per loop (output i -> input i), {nu} inputs\n");
        s += "n = length(input_labels(p))\nloops = min(n, length(output_labels(p)))\n";
        let [kp, ki, kd] = gain_preset(p, None).map_or([10.0, 1.0, 1.0], |g| g.0).map(crate::export::fmt_num);
        s += &format!("ctrl = Decentralized((PID(kp = {kp}, ki = {ki}, kd = {kd}, r = 0.1, output = i, input = i, ninputs = n, Ts = Ts)\n");
        s += "                      for i in 1:loops)...)\n\n";
        s += "## Run it live in KinetusLab (3-D view, then plots)\nr = animate!(lab, p, ctrl)\n";
    }
    s += "\n## Look at the result here\nprintln(\"y(end) = \", round.(r.y[end, :], digits = 4))\n";
    s
}


/// The tuned PID of a built-in system with one input, for [`control_script`]: the controller
/// section, the controlled output's name, and the start positions when it starts tilted. None for
/// other models, or when the outputs are not Julia's default ones.
fn tuned_pid(p: &Plant) -> Option<(String, String, Option<String>)> {
    gain_preset(p, None)?;
    let d = pid_page_defaults(p);
    let all: Vec<usize> = (0..p.outputs.len()).collect();
    let (_, pos) = jl_outputs(p, &all)?;
    if !(p.outputs.iter().all(|o| o.kind == OutKind::Sensor) || p.outputs.iter().all(|o| o.kind == OutKind::Qpos)) {
        return None;
    }
    let n = crate::export::fmt_num;
    let o = *d.outs.first()?;
    let name = p.outputs.get(o)?.name.clone();
    let [kp, ki, kd] = *d.gains.first()?;
    let r = d.refs.first().copied().unwrap_or_else(Signal::off);
    let mut s = format!("## Controller: a PID from {name} to the input (change the gains and compare, or write (t, y) -> u yourself)\n");
    if kp < 0.0 {
        s += &format!("# The gains are negative: a positive input pushes {name} the negative way, so the loop needs the minus sign.\n");
    }
    s += &format!("r = {}   # reference for {name}\n", julia_ref(&r));
    s += &format!("ctrl = PID(kp = {}, ki = {}, kd = {}, r = r, output = {}, Ts = Ts)   # output {}: {name}\n",
                  n(kp), n(ki), n(kd), pos[o] + 1, pos[o] + 1);
    let start = d.ic_q.iter().any(|v| *v != 0.0).then(|| {
        let mut x = crate::mj::Data::new(&p.model);
        x.set_state(&p.make_state(&d.ic_q, &d.ic_v), crate::mj::STATE_FULL);
        x.qpos().iter().map(|v| n(*v)).collect::<Vec<_>>().join(", ")
    });
    Some((s, name, start))
}

// ---- presets for a plant and KinetusLab.jl output names (from the PID page, removed 2026-12-14) ----

fn preset(key: &str) -> Option<(f64, f64, f64, f64)> {
    Some(match key {
        "mass_damper" => (20.0, 10.0, 0.0, 0.5),
        "msd" => (100.0, 150.0, 8.0, 0.1),
        "pendulum" => (40.0, 20.0, 8.0, 0.5),
        "two_mass" => (40.0, 30.0, 5.0, 0.1),
        "cartpole" => (-60.0, -20.0, -8.0, 0.0),
        "furuta" => (-2.0, -2.0, -0.15, 0.0),
        "dc_motor" => (2.0, 4.0, 0.0, 10.0),
        "masses" => (80.0, 100.0, 10.0, 0.1),
        _ => return None,
    })
}

/// The PID page's preset for a plant: its gains and an initial tilt (joint name, angle) for the
/// pendulums it balances. `furuta_joint`: the pendulum joint of a Furuta pendulum built in the
/// System Builder.
pub(crate) fn gain_preset(p: &Plant, furuta_joint: Option<&str>) -> Option<([f64; 3], Option<(String, f64)>)> {
    if let Some((kp, ki, kd, _)) = p.sysdef.and_then(|s| preset(s.key)) {
        let tilt = matches!(p.sysdef.unwrap().key, "cartpole" | "furuta").then(|| ("theta".to_string(), 0.1));
        return Some(([kp, ki, kd], tilt));
    }
    // balance the pendulum (output θ, the default output of such designs) from a 0.1 rad tilt
    furuta_joint.map(|j| ([-2.0, -2.0, -0.15], Some((j.to_string(), 0.1))))
}

/// The PID page's gains when it has not been tuned: the preset, else the page's start values.
pub(crate) const DEFAULT_GAINS: [f64; 3] = [100.0, 150.0, 8.0];

/// Key of a plant for presets: its name and outputs (presets apply when it changes).
pub(super) fn plant_key(p: &Plant) -> String {
    format!("{}|{}", p.name, p.output_names().join(","))
}

/// The closed-loop set-point that suits a plant: a step of this size, 0 to hold a pendulum upright,
/// None when there is no preset. `furuta_design`: a Furuta pendulum built in the System Builder.
pub(super) fn setpoint_preset(p: &Plant, furuta_design: bool) -> Option<f64> {
    match p.sysdef.map(|s| s.key) {
        Some("cartpole" | "furuta") => Some(0.0),
        Some(k) => preset(k).map(|g| g.3),
        None if furuta_design => Some(0.0),
        None => None,
    }
}

/// KinetusLab.jl's name of an app output: (signal for `Plant(…; outputs)`, element of it, 1-based).
fn jl_output(p: &Plant, i: usize) -> Option<(String, usize)> {
    let o = p.outputs.get(i)?;
    Some(match o.kind {
        OutKind::Qpos => (format!("qpos:{}", p.joints.iter().find(|j| j.qposadr == o.qposadr)?.name), 1),
        OutKind::Qvel => (format!("qvel:{}", p.joints.iter().find(|j| j.dofadr == o.index)?.name), 1),
        OutKind::Sensor => match o.name.strip_suffix(']').and_then(|s| s.rsplit_once('[')) {
            Some((base, k)) => (base.to_string(), k.parse::<usize>().ok()?),
            None => (o.name.clone(), 1),
        },
    })
}

/// How the loop's outputs appear in Julia: the `outputs` list of the script's plant and, per loop
/// output, its (0-based) index in the plant's measurements y (a vector sensor gives all its elements).
pub(crate) fn jl_outputs(p: &Plant, outs: &[usize]) -> Option<(Vec<String>, Vec<usize>)> {
    let mut bases: Vec<String> = vec![];
    let mut sel = vec![];
    for &o in outs {
        let (b, k) = jl_output(p, o)?;
        if !bases.contains(&b) {
            bases.push(b.clone());
        }
        sel.push((b, k));
    }
    // size of each signal in y: the app's outputs that belong to it
    let dims = |b: &str| -> usize {
        (0..p.outputs.len()).filter(|&i| jl_output(p, i).is_some_and(|(x, _)| x == b)).count().max(1)
    };
    let mut offset = std::collections::HashMap::new();
    let mut off = 0;
    for b in &bases {
        offset.insert(b.clone(), off);
        off += dims(b);
    }
    Some((bases, sel.into_iter().map(|(b, k)| offset[&b] + k - 1).collect()))
}


#[cfg(test)]
mod tests {
    use super::{JuliaTab, LinkInfo, Series, divergence_note, link_status, panel_groups, panel_lines, ref_target, run_no, series_color};
    use crate::gui::theme::pal;

    fn s(input: bool, name: &str, v: Vec<f64>) -> Series {
        Series { input, name: name.into(), t: (0..v.len()).map(|i| i as f64 * 0.1).collect(), v, style: Default::default() }
    }

    #[test]
    fn divergence_is_noticed() {
        // tracking well: no note
        let ok = vec![s(false, "y", vec![0.0, 0.05, 0.11, 0.1]), s(false, "reference r (y)", vec![0.1; 4])];
        assert!(divergence_note(&ok).is_none());
        // the angle runs away from r = 0: beyond ±1 at t = 0.2 s
        let bad = vec![s(false, "pole_angle", vec![0.0, 0.5, 1.5, 3.0]), s(false, "reference r (pole_angle)", vec![0.0; 4]),
                       s(true, "force", vec![0.0, 5.0, 9.0, 9.0])];
        let n = divergence_note(&bad).unwrap();
        assert!(n.contains("pole_angle went beyond ±1 at t = 0.2 s") && n.contains("sign of the gains"), "{n}");
        // a large reference scales the limit (10×): y = 30 for r = 5 is fine, 60 is not
        assert!(divergence_note(&[s(false, "y", vec![30.0]), s(false, "reference r (y)", vec![5.0])]).is_none());
        assert!(divergence_note(&[s(false, "y", vec![60.0]), s(false, "reference r (y)", vec![5.0])]).is_some());
        // signals without a reference are not judged
        assert!(divergence_note(&[s(false, "cart", vec![300.0])]).is_none());
    }

    /// A signal with a unit (as Julia's show!/animate! send them).
    fn u(input: bool, name: &str, unit: &str) -> Series {
        let mut x = s(input, name, vec![0.0, 1.0]);
        x.style.unit = Some(unit.into());
        x
    }

    /// F201: the cart-pole's run: the force has its own "force [N]" panel, pole_rate its own.
    #[test]
    fn panels_keep_inputs_apart() {
        let v = vec![u(false, "cart_position", "m"), u(false, "pole_angle", "rad"), u(false, "cart_velocity", "m/s"),
                     u(false, "pole_rate", "rad/s"), u(false, "reference r (pole_angle)", "rad"), u(true, "force", "N")];
        let g = panel_groups(&v, None);
        let labels: Vec<&str> = g.iter().map(|p| p.label.as_str()).collect();
        assert_eq!(labels, ["pole_angle [rad]", "cart_position [m]", "cart_velocity [m/s]", "pole_rate [rad/s]", "force [N]"]);
        // 7 output units and an input: 5 output panels, the last one with all its units, the input apart
        let mut w: Vec<Series> = (0..7).map(|i| u(false, &format!("y{i}"), &format!("u{i}"))).collect();
        w.push(u(true, "F", "N"));
        let g = panel_groups(&w, None);
        let labels: Vec<&str> = g.iter().map(|p| p.label.as_str()).collect();
        assert_eq!(labels, ["y0 [u0]", "y1 [u1]", "y2 [u2]", "y3 [u3]", "outputs y [u4, u5, u6]", "F [N]"]);
        assert!(g.iter().all(|p| p.series.iter().all(|s| s.input) || p.series.iter().all(|s| !s.input)));
    }

    /// F275: the Furuta run: the controlled pendulum angle and its reference get their own top panel
    /// (the arm angle, also in rad, goes below); the reference is orange and dashed, and no signal
    /// takes its colour.
    #[test]
    fn controlled_output_gets_its_own_panel() {
        let v = vec![u(false, "arm_angle", "rad"), u(false, "pendulum_angle", "rad"),
                     u(false, "reference r (pendulum_angle)", "rad"), u(true, "torque", "N·m")];
        let g = panel_groups(&v, None);
        let labels: Vec<&str> = g.iter().map(|p| p.label.as_str()).collect();
        assert_eq!(labels, ["pendulum_angle [rad]", "arm_angle [rad]", "torque [N·m]"]);
        let lines = panel_lines(&v, &g[0]);
        let r = lines.iter().find(|l| ref_target(&l.name).is_some()).unwrap();
        assert_eq!(r.color, pal().reference);
        assert!(matches!(r.style, egui_plot::LineStyle::Dashed { .. }));
        for x in v.iter().filter(|x| ref_target(&x.name).is_none() && !x.input) {
            assert_ne!(series_color(&v, x), pal().reference, "{}", x.name);
        }
        // a reference Julia coloured is still drawn in the reference colour
        let mut w = v.clone();
        w[2].style.color = Some([1, 2, 3]);
        let g = panel_groups(&w, None);
        assert!(panel_lines(&w, &g[0]).iter().any(|l| l.color == pal().reference));
    }

    /// F291: "Keep previous runs" names the runs before ("x (run 1)", its reference with it) and
    /// keeps at most 4 of them; without it a new run clears the plots.
    #[test]
    fn keep_previous_runs() {
        let mut tab = JuliaTab::new();
        tab.series = vec![u(false, "x", "m"), u(false, "reference r (x)", "m")];
        tab.new_run();
        assert!(tab.series.is_empty());
        tab.keep_runs = true;
        for _ in 0..6 {
            tab.series.push(u(false, "x", "m"));
            tab.series.push(u(false, "reference r (x)", "m"));
            tab.new_run();
        }
        let names: Vec<&str> = tab.series.iter().map(|s| s.name.as_str()).collect();
        assert_eq!(names.len(), 8);
        assert!(names.contains(&"x (run 6)") && names.contains(&"reference r (x (run 6))") && !names.contains(&"x (run 2)"));
        assert_eq!(ref_target("reference r (x (run 6))"), Some("x (run 6)"));
        assert_eq!(run_no("reference r (x (run 6))"), Some(6));
    }

    /// F201: within one run the k-th signal of a panel gets line style k, also with Julia's colour.
    #[test]
    fn kth_signal_of_a_run_gets_style_k() {
        use egui_plot::LineStyle;
        let mut v = vec![u(false, "a", "m"), u(false, "b", "m"), u(false, "a (run 2)", "m"), u(false, "b (run 2)", "m")];
        for x in v.iter_mut() {
            x.style.color = Some([10, 20, 30]);
        }
        let g = panel_groups(&v, None);
        assert_eq!(g.len(), 1);
        let st: Vec<LineStyle> = panel_lines(&v, &g[0]).iter().map(|l| l.style).collect();
        assert_eq!(st, [LineStyle::Solid, LineStyle::Dashed { length: 7.0 }, LineStyle::Solid, LineStyle::Dashed { length: 7.0 }]);
    }

    /// F202: "Connected" while attached; after the session, when it ended and what is shown.
    #[test]
    fn link_status_after_the_session() {
        let mut l = LinkInfo { port: 47821, ..Default::default() };
        assert_eq!(link_status(&l, &[]).0, "Waiting for Julia on port 47821");
        l.clients = 1;
        assert_eq!(link_status(&l, &[]).0, "Connected to Julia (port 47821)");
        l.clients = 0;
        l.received = true;
        l.last_end = Some("14:03:07".into());
        let v = vec![u(false, "x", "m"), u(true, "F", "N"), u(false, "x (run 2)", "m")];
        assert_eq!(link_status(&l, &v).0, "Last Julia session ended 14:03:07 (2 runs shown)");
        // F278 (RS N8): runs labelled by show!(…; label) count too
        let w = vec![u(false, "x (PID)", "m"), u(false, "x (LQR)", "m"), u(false, "reference r (x (LQR))", "m"),
                     u(false, "x (SMC, pole ×3)", "m"), u(true, "F (PID)", "N")];
        assert_eq!(link_status(&l, &w).0, "Last Julia session ended 14:03:07 (3 runs shown)");
        l.error = Some(crate::link::bind_error(47821, &std::io::Error::from(std::io::ErrorKind::AddrInUse)));
        let e = link_status(&l, &v).0;
        assert!(e.contains("Julia works with the KinetusLab window you opened first (port 47821)"), "{e}");
    }
}
