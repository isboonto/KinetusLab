//! The Control tab's controllers in Julia. One Julia process ([`JuliaHost`], shared by the pages)
//! holds a controller slot per page ([`JuliaLoop`]): the script page's "main" and the PID page's
//! "pid". The app simulates the plant (and shows it in 3-D); every sampling time Ts it sends the
//! state to Julia and applies the `u` it gets back.

use std::path::PathBuf;
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui::{self, Color32};

use super::loop_diagram::LoopSpec;
use super::theme::pal;
use crate::core::Plant;
use crate::julia::{Julia, JuliaConfig, Setup, Signals};
use crate::mj::Data;

pub const STEP_TIMEOUT: Duration = Duration::from_secs(20);
/// A run without an end (PID live mode) keeps this much history [s].
const WINDOW: f64 = 10.0;
/// A fast (batch) run computes this long per frame, so the window stays responsive.
const FAST_BUDGET: Duration = Duration::from_millis(30);

#[derive(Clone, Copy, PartialEq)]
enum HostState {
    Off,
    Starting(Instant),
    Up,
}

/// The Julia process the Control tab's pages share.
pub struct JuliaHost {
    pub cfg: JuliaConfig,
    proc: Option<Julia>,
    state: HostState,
    /// why Julia is not running (failed to start, or exited)
    pub error: Option<String>,
    /// everything Julia printed, plus the pages' notes (the script page shows it)
    pub console: Vec<String>,
    /// increments on every (re)start: the slots must load their scripts again
    pub epoch: u64,
}

impl JuliaHost {
    pub fn new() -> Self {
        let cfg = super::read_settings().get("julia").and_then(|v| serde_json::from_value(v.clone()).ok())
            .filter(|c: &JuliaConfig| !c.project.is_empty()).unwrap_or_else(JuliaConfig::detect);
        JuliaHost { cfg, proc: None, state: HostState::Off, error: None, console: vec![], epoch: 0 }
    }

    pub fn log(&mut self, s: impl Into<String>) {
        for l in s.into().lines() {
            self.console.push(l.to_string());
        }
        let n = self.console.len();
        if n > 600 {
            self.console.drain(..n - 600);
        }
    }

    /// (Re)start Julia.
    pub fn start(&mut self) {
        self.proc = None;
        self.error = None;
        self.epoch += 1;
        match Julia::spawn(&self.cfg) {
            Ok(j) => {
                self.proc = Some(j);
                self.state = HostState::Starting(Instant::now());
                let project = if self.cfg.project.is_empty() { "default".to_string() } else { self.cfg.project.clone() };
                self.log(format!("— starting Julia ({}, project {project})", self.cfg.julia));
            }
            Err(e) => {
                self.state = HostState::Off;
                self.error = Some(e.clone());
                self.log(e);
            }
        }
    }

    pub fn stop(&mut self) {
        if self.proc.is_some() {
            self.proc = None;
            self.state = HostState::Off;
            self.epoch += 1;
            self.log("— Julia stopped");
        }
    }

    /// Start Julia unless it is running.
    pub fn ensure(&mut self) {
        if self.proc.is_none() {
            self.start();
        }
    }

    pub fn running(&self) -> bool {
        self.proc.is_some()
    }

    pub fn up(&self) -> bool {
        self.state == HostState::Up && self.proc.is_some()
    }

    pub fn starting(&self) -> bool {
        matches!(self.state, HostState::Starting(_))
    }

    /// The process died (or failed): forget it.
    pub fn died(&mut self, e: String) {
        self.log(format!("ERROR: {e}"));
        self.error = Some("Julia stopped — see the console on the Julia script page".into());
        self.proc = None;
        self.state = HostState::Off;
        self.epoch += 1;
    }

    fn proc_mut(&mut self) -> Option<&mut Julia> {
        if self.state == HostState::Up { self.proc.as_mut() } else { None }
    }

    /// Collect what Julia printed and notice when it is up (call every frame).
    pub fn poll(&mut self, ctx: &egui::Context) {
        let Some(j) = &mut self.proc else { return };
        let out = j.take_console();
        let hello = match self.state {
            HostState::Starting(_) => Some(j.poll_hello()),
            _ => None,
        };
        let version = j.hello.clone();
        for l in out {
            self.log(l);
        }
        match hello {
            Some(Ok(true)) => {
                let v: Vec<String> = version.unwrap_or_default().split_whitespace().map(String::from).collect();
                self.log(format!("— Julia ready: KinetusLab.jl {}, MuJoCo {}", v.first().map(|s| s.as_str()).unwrap_or("?"),
                                 v.get(1).map(|s| s.as_str()).unwrap_or("?")));
                self.state = HostState::Up;
            }
            Some(Ok(false)) => ctx.request_repaint_after(Duration::from_millis(50)),
            Some(Err(e)) => self.died(e),
            None => {}
        }
    }

    /// (text, colour) of the process state, or None when it is up.
    pub fn status(&self) -> Option<(String, Color32)> {
        match self.state {
            HostState::Off if self.error.is_some() => Some(("Julia is not running (it failed — see the console)".into(), pal().bad)),
            HostState::Off => Some(("Julia is not running".into(), pal().muted)),
            HostState::Starting(t0) => Some((format!("Starting Julia… {:.0} s (the first start compiles packages and can take a minute)",
                                                     t0.elapsed().as_secs_f64()), pal().warn)),
            HostState::Up => None,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum RunMode {
    /// paced by the wall clock: the 3-D view shows the run as it happens
    RealTime,
    /// as fast as possible (a batch simulation), a slice per frame
    Fast,
}

/// Which of the controller's inputs and outputs the block diagram's channels act on: d_in[j] is
/// added to input `ins[j]`, reference r[i] and d_out[i] belong to output `outs[i]` (indices into
/// the script's `plant` inputs / outputs).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Channels {
    pub ins: Vec<usize>,
    pub outs: Vec<usize>,
}

/// What a run recorded (every `record` interval).
#[derive(Clone, Default)]
pub struct RunTrace {
    pub t: Vec<f64>,
    /// per controller output (the script's `plant` outputs), as the controller saw them
    pub y: Vec<Vec<f64>>,
    /// per controller input, as applied (clamped to the actuator range)
    pub u: Vec<Vec<f64>>,
    /// per channel: references and input disturbances
    pub r: Vec<Vec<f64>>,
    pub d: Vec<Vec<f64>>,
    pub y_names: Vec<String>,
    pub u_names: Vec<String>,
    /// the channels' outputs / inputs (indices into y / u)
    pub outs: Vec<usize>,
    pub ins: Vec<usize>,
    /// joint positions every physics step, for replaying the run in 3-D
    pub tq: Vec<f64>,
    pub qpos: Vec<f64>,
}

/// A run in progress.
pub struct LoopRun {
    pub plant: Arc<Plant>,
    pub data: Data,
    pub setup: Setup,
    pub mode: RunMode,
    /// None: until stopped (keeps the last WINDOW s)
    pub t_end: Option<f64>,
    every: usize,
    rec_every: usize,
    k: usize,
    ncalls: usize,
    u: Vec<f64>,
    range: Vec<(f64, f64)>,
    pub trace: RunTrace,
    wall0: Instant,
    sim0: f64,
    pub kick_steps: usize,
    pub kick_mag: f64,
    pub calls: usize,
    pub call_time: f64,
}

impl LoopRun {
    /// The effective sampling time (a whole number of physics steps).
    pub fn ts(&self) -> f64 {
        self.every as f64 * self.plant.dt
    }

    /// Start a 50 ms generalised-force pulse on the last DoF (the pendulum of a cart-pole/Furuta).
    pub fn kick(&mut self, mag: f64) {
        self.kick_mag = mag;
        self.kick_steps = ((0.05 / self.plant.dt) as usize).max(1);
    }
}

#[derive(Clone)]
struct Want {
    script: String,
    plant: Arc<Plant>,
    version: u64,
    ts: f64,
    record_dt: f64,
    mode: RunMode,
    t_end: Option<f64>,
    /// keep the running state (a new controller takes over mid-run)
    resume: bool,
}

#[derive(Clone, Copy, PartialEq)]
enum SlotPhase {
    Idle,
    Loading(Instant),
    Ready,
}

/// How a call to [`JuliaLoop::tick`] ended.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Tick {
    Idle,
    Running,
    Finished,
    Failed,
}

/// One page's controller in Julia.
pub struct JuliaLoop {
    slot: &'static str,
    script_file: PathBuf,
    phase: SlotPhase,
    /// what is loaded: (script, model version, Ts bits, host epoch)
    loaded: Option<(String, u64, u64, u64)>,
    pub setup: Option<Setup>,
    /// increments with every successful load (pages re-map their channels on it)
    pub setup_ver: u64,
    pub error: Option<String>,
    want: Option<Want>,
    pub run: Option<LoopRun>,
    /// the last finished (or stopped) run
    pub last: Option<RunTrace>,
    /// increments whenever `last` changes
    pub last_ver: u64,
    /// the 3-D trajectory of a run that failed (e.g. diverged), up to the failure
    pub failed_traj: Option<(Vec<f64>, Vec<f64>)>,
}

/// Where the app writes the model for Julia (per slot: the slots may load different versions).
fn model_path(p: &Plant, slot: &str) -> PathBuf {
    // models with mesh/texture files must sit next to them; others go to the settings folder
    match &p.base_dir {
        Some(d) if d.is_dir() => d.join(format!(".kinetuslab_julia_model_{slot}.xml")),
        _ => super::settings_dir().join(format!("julia_model_{slot}.xml")),
    }
}

impl JuliaLoop {
    pub fn new(slot: &'static str, script_file: PathBuf) -> Self {
        JuliaLoop { slot, script_file, phase: SlotPhase::Idle, loaded: None, setup: None, setup_ver: 0, error: None,
                    want: None, run: None, last: None, last_ver: 0, failed_traj: None }
    }

    /// The script the slot runs (the page may keep its own copy elsewhere too).
    pub fn script_file(&self) -> &PathBuf {
        &self.script_file
    }

    /// Is `script` loaded for this model and Ts?
    pub fn is_loaded(&self, script: &str, version: u64, host: &JuliaHost) -> bool {
        self.phase == SlotPhase::Ready && self.loaded.as_ref().is_some_and(|(s, v, _, e)| s == script && *v == version && *e == host.epoch)
    }

    /// The model version the loaded script (its `setup`) belongs to.
    pub fn loaded_model(&self, host: &JuliaHost) -> Option<u64> {
        self.loaded.as_ref().filter(|l| l.3 == host.epoch && self.setup.is_some()).map(|l| l.1)
    }

    /// The latest joint positions of the run (for the 3-D view).
    pub fn qpos_now(&self) -> Option<&[f64]> {
        let r = self.run.as_ref()?;
        let nq = r.plant.model.nq();
        let q = &r.trace.qpos;
        (nq > 0 && q.len() >= nq).then(|| &q[q.len() - nq..])
    }

    pub fn loading(&self) -> bool {
        matches!(self.phase, SlotPhase::Loading(_))
    }

    /// Something is going on: loading, a requested run waiting, or running.
    pub fn busy(&self) -> bool {
        self.loading() || self.want.is_some() || self.run.is_some()
    }

    /// Run `script` on `plant` (Julia is started and the script loaded first when needed). `ts`: the
    /// sampling time; `record_dt`: how often to record; `t_end`: None runs until stopped.
    #[allow(clippy::too_many_arguments)]
    pub fn request(&mut self, host: &mut JuliaHost, script: String, plant: Arc<Plant>, version: u64, ts: f64,
                   record_dt: f64, mode: RunMode, t_end: Option<f64>, resume: bool) {
        self.error = None;
        // the controller is called every whole number of physics steps
        let ts = ((ts / plant.dt).round().max(1.0)) * plant.dt;
        self.want = Some(Want { script, plant, version, ts, record_dt, mode, t_end, resume });
        if !resume {
            if self.run.as_ref().is_some_and(|r| r.mode == RunMode::Fast) {
                // an unfinished batch run is superseded: keep the last complete result
                self.run = None;
            } else {
                self.stop();
            }
        }
        host.ensure();
        self.reconcile(host);
    }

    /// Forget a requested run that has not started.
    pub fn cancel(&mut self) {
        self.want = None;
    }

    /// Stop the run; it can then be replayed. Returns its (time, qpos) trajectory for the 3-D view.
    pub fn stop(&mut self) -> Option<(Vec<f64>, Vec<f64>)> {
        let mut r = self.run.take()?;
        let traj = (std::mem::take(&mut r.trace.tq), std::mem::take(&mut r.trace.qpos));
        self.last = Some(r.trace);
        self.last_ver += 1;
        (!traj.0.is_empty()).then_some(traj)
    }

    /// A new model: forget the run and the last result (their plots belong to the old model).
    pub fn clear(&mut self) {
        self.run = None;
        self.want = None;
        if self.last.take().is_some() {
            self.last_ver += 1;
        }
    }

    /// The running trace, else the last one.
    pub fn trace(&self) -> Option<&RunTrace> {
        self.run.as_ref().map(|r| &r.trace).or(self.last.as_ref())
    }

    fn reconcile(&mut self, host: &mut JuliaHost) {
        if self.loaded.as_ref().is_some_and(|l| l.3 != host.epoch) {
            // Julia was restarted: nothing is loaded any more
            self.loaded = None;
            self.setup = None;
            self.phase = SlotPhase::Idle;
        }
        let Some(w) = self.want.clone() else { return };
        if !host.up() || self.loading() {
            return;
        }
        let key = (w.script.clone(), w.version, w.ts.to_bits(), host.epoch);
        if self.phase == SlotPhase::Ready && self.loaded.as_ref() == Some(&key) {
            self.want = None;
            self.start_run(host, w);
            return;
        }
        // load the script: write it and the model where Julia reads them
        let xml = model_path(&w.plant, self.slot);
        let write = || -> Result<(), String> {
            let _ = std::fs::create_dir_all(super::settings_dir());
            std::fs::create_dir_all(xml.parent().unwrap()).map_err(|e| e.to_string())?;
            std::fs::write(&xml, &w.plant.xml).map_err(|e| format!("could not write {}: {e}", xml.display()))?;
            std::fs::write(&self.script_file, &w.script).map_err(|e| format!("could not write {}: {e}", self.script_file.display()))
        };
        if let Err(e) = write() {
            self.error = Some(e);
            self.want = None;
            return;
        }
        let Some(j) = host.proc_mut() else { return };
        match j.begin_setup(self.slot, &xml, &self.script_file, Some(w.ts)) {
            Ok(()) => {
                self.phase = SlotPhase::Loading(Instant::now());
                self.loaded = Some(key);
                self.setup = None;
                if self.slot == "main" {
                    host.log(format!("— running the script on '{}'", w.plant.name));
                }
            }
            Err(e) => host.died(e),
        }
    }

    /// Handle Julia's replies (call every frame, before `tick`).
    pub fn poll(&mut self, host: &mut JuliaHost, ctx: &egui::Context) {
        if self.loading() {
            let reply = match host.proc_mut() {
                Some(j) => j.poll_setup(self.slot),
                None => Ok(None),
            };
            match reply {
                Ok(Some(l)) => match Setup::parse(&l) {
                    Ok(s) => {
                        if self.slot == "main" {
                            host.log(format!("— script loaded: Ts = {} s, inputs [{}], outputs [{}]", crate::core::fmt(s.ts),
                                             s.input_names.join(", "), s.outputs.join(", ")));
                        }
                        self.setup = Some(s);
                        self.setup_ver += 1;
                        self.phase = SlotPhase::Ready;
                    }
                    Err(e) => {
                        let who = if self.slot == "main" { "the script" } else { "the PID's Julia script" };
                        host.log(format!("ERROR in {who}:\n{e}"));
                        self.error = Some(if self.slot == "main" { "the script failed — see the console".into() } else { e });
                        self.loaded = None;
                        self.setup = None;
                        self.want = None;
                        self.phase = SlotPhase::Idle;
                    }
                },
                Ok(None) => ctx.request_repaint_after(Duration::from_millis(30)),
                Err(e) => {
                    host.died(e);
                    self.phase = SlotPhase::Idle;
                }
            }
        }
        if self.want.is_some() || self.loaded.is_some() {
            self.reconcile(host);
        }
        if self.want.is_some() && !host.running() && host.error.is_some() {
            // Julia could not start: give up on the run
            self.want = None;
            self.error = host.error.clone();
        }
    }

    fn start_run(&mut self, host: &mut JuliaHost, w: Want) {
        let Some(setup) = self.setup.clone() else { return };
        if let Some(j) = host.proc_mut() {
            if let Err(e) = j.reset(self.slot, STEP_TIMEOUT) {
                self.fail(host, e);
                return;
            }
        }
        let p = w.plant.clone();
        let every = ((w.ts / p.dt).round() as usize).max(1);
        let rec_every = ((w.record_dt / (every as f64 * p.dt)).round() as usize).max(1);
        let names_same = |r: &LoopRun| r.setup.outputs == setup.outputs && r.setup.input_names == setup.input_names;
        let old = self.run.take().filter(|r| w.resume && Arc::ptr_eq(&r.plant, &p) && names_same(r));
        let (data, trace, k, ncalls, u) = match old {
            Some(r) => (r.data, r.trace, r.k, r.ncalls, r.u),
            None => {
                let mut data = Data::new(&p.model);
                if setup.qpos0.len() == p.model.nq() {
                    data.qpos().copy_from_slice(&setup.qpos0);
                }
                if setup.qvel0.len() == p.model.nv() {
                    data.qvel().copy_from_slice(&setup.qvel0);
                }
                data.forward();
                let trace = RunTrace {
                    y: vec![vec![]; setup.outputs.len()],
                    u: vec![vec![]; setup.inputs.len()],
                    y_names: setup.outputs.clone(),
                    u_names: setup.input_names.clone(),
                    ..Default::default()
                };
                (data, trace, 0, 0, vec![0.0; setup.inputs.len()])
            }
        };
        let range = p.model.ctrl_range();
        self.run = Some(LoopRun { plant: p, data, setup, mode: w.mode, t_end: w.t_end, every, rec_every, k, ncalls, u, range,
                                  trace, wall0: Instant::now(), sim0: 0.0, kick_steps: 0, kick_mag: 0.0, calls: 0, call_time: 0.0 });
        if let Some(r) = &mut self.run {
            r.sim0 = r.data.time();
        }
    }

    fn fail(&mut self, host: &mut JuliaHost, e: String) {
        host.log(format!("ERROR: {e}"));
        self.error = Some(e);
        self.failed_traj = self.stop();
        // a dead process cannot be reused
        if let Some(j) = &mut host.proc {
            if j.try_reply().is_err() {
                host.died("Julia exited".into());
            }
        }
    }

    /// Advance the run: in real time, or a slice of a fast run. `ch`: the channels the block
    /// diagram's signals act on.
    pub fn tick(&mut self, host: &mut JuliaHost, spec: &LoopSpec, ch: &Channels, ctx: &egui::Context) -> Tick {
        let slot = self.slot;
        if self.run.is_none() {
            return Tick::Idle;
        }
        if !host.up() {
            self.fail(host, "Julia is not running".into());
            return Tick::Failed;
        }
        if self.loading() {
            // a new controller is loading and takes over the running state: pause meanwhile
            if let Some(l) = &mut self.run {
                l.sim0 = l.data.time();
                l.wall0 = Instant::now();
            }
            return Tick::Running;
        }
        let (Some(l), Some(j)) = (&mut self.run, host.proc_mut()) else { return Tick::Idle };
        let dt = l.plant.dt;
        let t_end = l.t_end.unwrap_or(f64::INFINITY);
        let n = match l.mode {
            RunMode::RealTime => {
                let mut target = l.sim0 + l.wall0.elapsed().as_secs_f64();
                if target - l.data.time() > 0.25 {
                    // fell behind (slow controller or hidden window): resynchronise instead of fast-forwarding
                    l.sim0 = l.data.time();
                    l.wall0 = Instant::now();
                    target = l.sim0 + 1.0 / 60.0;
                }
                (((target.min(t_end) - l.data.time()) / dt).floor().max(0.0) as usize).min(20_000)
            }
            RunMode::Fast => (((t_end - l.data.time()) / dt).round().max(0.0) as usize).min(10_000_000),
        };
        let started = Instant::now();
        let nu = l.plant.nu();
        let mut err = None;
        let mut sig = Signals::default();
        for _ in 0..n {
            if l.k % l.every == 0 {
                let t = l.data.time();
                let (q, v, a) = (l.data.qpos().to_vec(), l.data.qvel().to_vec(), l.data.act().to_vec());
                sig.refs = (0..ch.outs.len()).map(|i| spec.refs.get(i).map(|s| s.value(t)).unwrap_or(0.0)).collect();
                sig.dist = ch.outs.iter().enumerate()
                    .map(|(i, &o)| (o + 1, spec.d_out.get(i).map(|s| s.value(t)).unwrap_or(0.0)))
                    .filter(|(_, v)| *v != 0.0).collect();
                let c0 = Instant::now();
                match j.step(slot, t, &q, &v, &a, Some(&sig), STEP_TIMEOUT) {
                    Ok((u, y)) if u.len() == l.setup.inputs.len() => {
                        l.call_time += c0.elapsed().as_secs_f64();
                        l.calls += 1;
                        l.u = u.iter().zip(&l.setup.inputs).map(|(x, &i)| {
                            let (lo, hi) = l.range.get(i).copied().unwrap_or((f64::NEG_INFINITY, f64::INFINITY));
                            x.clamp(lo, hi)
                        }).collect();
                        if l.ncalls % l.rec_every == 0 {
                            let tr = &mut l.trace;
                            tr.outs.clone_from(&ch.outs);
                            tr.ins.clone_from(&ch.ins);
                            tr.t.push(t);
                            for (k, col) in tr.y.iter_mut().enumerate() {
                                col.push(y.get(k).copied().unwrap_or(f64::NAN));
                            }
                            for (k, col) in tr.u.iter_mut().enumerate() {
                                col.push(l.u[k]);
                            }
                            let n_rec = tr.t.len() - 1;
                            let push = |cols: &mut Vec<Vec<f64>>, n: usize, val: &dyn Fn(usize) -> f64| {
                                cols.resize(n, vec![]);
                                for (i, col) in cols.iter_mut().enumerate() {
                                    // a channel added mid-run starts with NaN (not drawn)
                                    col.resize(n_rec, f64::NAN);
                                    col.push(val(i));
                                }
                            };
                            push(&mut tr.r, ch.outs.len(), &|i| sig.refs[i]);
                            push(&mut tr.d, ch.ins.len(), &|i| spec.d_in.get(i).map(|s| s.value(t)).unwrap_or(0.0));
                        }
                        l.ncalls += 1;
                    }
                    Ok((u, _)) => {
                        err = Some(format!("the controller returned {} values; the plant has {} inputs", u.len(), l.setup.inputs.len()));
                        break;
                    }
                    Err(e) => {
                        err = Some(e);
                        break;
                    }
                }
            }
            if nu > 0 {
                let t = l.data.time();
                let ctrl = l.data.ctrl();
                ctrl.fill(0.0);
                for (k, &i) in l.setup.inputs.iter().enumerate() {
                    if i < nu {
                        ctrl[i] = l.u[k];
                    }
                }
                // the block diagram's input disturbances act on the loop inputs
                for (jj, &k) in ch.ins.iter().enumerate() {
                    if let (Some(&i), Some(s)) = (l.setup.inputs.get(k), spec.d_in.get(jj)) {
                        if i < nu {
                            ctrl[i] += s.value(t);
                        }
                    }
                }
            }
            if l.plant.model.nv() > 0 {
                let kick = if l.kick_steps > 0 { l.kick_steps -= 1; true } else { false };
                let qf = l.data.qfrc_applied();
                qf.fill(0.0);
                if kick {
                    let last = qf.len() - 1;
                    qf[last] = l.kick_mag;
                }
            }
            let t_prev = l.data.time();
            let q_prev = l.data.qpos().to_vec();
            // F171: MuJoCo zeroes a non-finite or huge control and runs on: the loop is no longer closed
            if l.data.ctrl().iter().any(|v| !v.is_finite() || v.abs() > crate::core::BADCTRL_MAX) {
                err = Some(format!("MuJoCo ignored the control from t = {} s (non-finite or huge u): the loop is no longer \
                                    closed; the run was stopped there. Lower the gains, or check their sign",
                                   crate::core::fmt(t_prev)));
                break;
            }
            l.data.step();
            // MuJoCo resets the data (its clock jumps back to 0) when the accelerations blow up: the
            // run is over, or it would never reach t_end (F131)
            if l.data.time() < t_prev + 0.5 * dt || !l.data.qpos().iter().all(|v| v.is_finite()) {
                err = Some(format!("the simulation became unstable at t = {} s (MuJoCo stopped it: NaN/Inf or huge                                     accelerations): lower the gains, or the physics step", crate::core::fmt(t_prev)));
                break;
            }
            if let Some(tr) = l.plant.track_end(&q_prev, l.data.qpos()) {
                err = Some(tr.text(l.data.qpos(), t_prev + dt));
                break;
            }
            l.k += 1;
            l.trace.tq.push(l.data.time());
            l.trace.qpos.extend_from_slice(l.data.qpos());
            if l.mode == RunMode::Fast && l.k % 64 == 0 && started.elapsed() > FAST_BUDGET {
                break;
            }
        }
        if l.t_end.is_none() {
            trim(&mut l.trace, l.data.time() - WINDOW, l.plant.model.nq());
        }
        let finished = l.data.time() >= t_end - 0.5 * dt;
        if let Some(e) = err {
            self.fail(host, e);
            return Tick::Failed;
        }
        ctx.request_repaint();
        if finished { Tick::Finished } else { Tick::Running }
    }

    /// (text, colour) for the page's status line.
    pub fn status(&self, host: &JuliaHost, what: &str) -> (String, Color32) {
        if let Some(s) = host.status() {
            return s;
        }
        match self.phase {
            SlotPhase::Loading(t0) => (format!("Loading {what}… {:.0} s", t0.elapsed().as_secs_f64()), pal().warn),
            _ if self.run.is_some() => ("Running: Julia controls the plant".into(), pal().ok),
            SlotPhase::Ready => ("Script loaded".into(), pal().ok),
            SlotPhase::Idle => ("Julia ready — no script loaded".into(), pal().heading),
        }
    }
}

/// Drop what is older than `t0` (live runs keep a window).
fn trim(tr: &mut RunTrace, t0: f64, nq: usize) {
    let cut = tr.t.partition_point(|&x| x < t0);
    if cut > 0 {
        tr.t.drain(..cut);
        for c in tr.y.iter_mut().chain(tr.u.iter_mut()).chain(tr.r.iter_mut()).chain(tr.d.iter_mut()) {
            c.drain(..cut.min(c.len()));
        }
    }
    let cq = tr.tq.partition_point(|&x| x < t0);
    if cq > 0 {
        tr.tq.drain(..cq);
        tr.qpos.drain(..(cq * nq).min(tr.qpos.len()));
    }
}

/// A run's columns for the CSV export: t, the outputs, the inputs, the references and input
/// disturbances.
pub fn csv_cols(tr: &RunTrace) -> Vec<(String, Vec<f64>)> {
    if tr.t.is_empty() {
        return vec![];
    }
    let mut cols = vec![("t".to_string(), tr.t.clone())];
    cols.extend(tr.y_names.iter().zip(&tr.y).map(|(n, v)| (n.clone(), v.clone())));
    cols.extend(tr.u_names.iter().zip(&tr.u).map(|(n, v)| (format!("u:{n}"), v.clone())));
    for (i, (&k, r)) in tr.outs.iter().zip(&tr.r).enumerate() {
        let n = tr.y_names.get(k).map(|s| s.as_str()).unwrap_or("y");
        cols.push((format!("r{}:{n}", i + 1), r.clone()));
    }
    for (&k, d) in tr.ins.iter().zip(&tr.d) {
        let n = tr.u_names.get(k).map(|s| s.as_str()).unwrap_or("u");
        cols.push((format!("d_in:{n}"), d.clone()));
    }
    cols
}
