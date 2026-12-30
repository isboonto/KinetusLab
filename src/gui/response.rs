//! WP2 (2026-12-14): the response of the whole KinetusLab diagram, plant and controller blocks together
//! (the closed loop), from its source blocks to the signals on its Scopes. The window's choice
//! (`super::pick::Pick`) says which of them; one [`DiagramResponse`] serves two pages.
//!
//! * Response ([`DiagramResponse::time_page`]): each chosen source in turn becomes a test step, the
//!   other sources hold their values at t = 0 (`scape::Diagram::with_test_step`); a step array when
//!   several inputs and outputs are chosen.
//! * Frequency response ([`DiagramResponse::freq_page`]): a stepped sine on each chosen source
//!   (`scape::Diagram::sine_point`) over the curve of the linearised loop
//!   (`scape::Diagram::linear_loop`); for several inputs or outputs the Bode array (rows = outputs,
//!   columns = inputs) beside the σ plot (the singular values of G(jω)).
//!
//! The runs are KinetusLab's own simulation, on worker threads. The pages also show the Julia
//! commands that do the same (user, 2026-12-14: each analysis shows its Julia commands).

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicUsize, Ordering};
use std::sync::{mpsc, Arc, Mutex};

use eframe::egui::{self, RichText, Ui};
use egui_plot::{Line, LineStyle, MarkerShape, Plot, Points, VLine};
use num_complex::Complex64;

use super::Shared;
use super::common::*;
use super::last_run::{self, Compare, LastRun, Test};
use super::pick::{PageUse, Pick};
use super::view3d::View3D;
use crate::core::{self, fmt};
use crate::scape::{Diagram, LoopLinear};

/// An array larger than this (rows or columns) shows σ and one chosen entry.
const ARRAY_MAX: usize = 3;

/// The diagram's choices: the flat diagram, its source blocks and its Scope signals.
#[derive(Clone)]
struct Setup {
    name: String,
    flat: Diagram,
    /// (block id in `flat`, name)
    inputs: Vec<(u32, String)>,
    /// (name shown, name in the flat diagram, unit, a reference signal) of each Scope signal
    outputs: Vec<(String, String, String, bool)>,
    stop_time: f64,
    /// where the diagram settles with the sources held (WP55): the step starts from there
    /// (None while it is searched for)
    settle: Option<crate::scape::Settle>,
}

/// A source block as an input of the page: ticked or not, its test step and its sine amplitude.
#[derive(Clone)]
struct InSel {
    name: String,
    id: u32,
    on: bool,
    amp: f64,
    t0: f64,
    sine: f64,
    /// typed on the page (amp, t0, sine): kept when the diagram changes; the others follow it
    typed: [bool; 3],
}

/// One step run.
struct Res {
    input: String,
    amp: f64,
    t0: f64,
    v0: f64,
    t: Vec<f64>,
    /// (name shown, unit, samples) of every Scope signal
    traces: Vec<(String, String, Vec<f64>)>,
    /// each signal's value just before the step (one that depends on the input directly, as an error or a
    /// controller's output, jumps with the step)
    before: Vec<f64>,
    unstable_at: Option<f64>,
    /// the run ended early, and why: (t, "Cart: it reached the end of its track (±0.59 m)")
    stopped: Option<(f64, String)>,
    /// the joint positions at every sample (the 3-D view replays them)
    qpos: Vec<f64>,
    /// controller blocks that reached an output limit during the run: (name, lo, hi) (review F3)
    limited: Vec<(String, f64, f64)>,
}

struct Job {
    rx: mpsc::Receiver<Vec<Result<(Res, String), String>>>,
    cancel: Arc<AtomicBool>,
    done: Arc<AtomicU32>,
    n: usize,
    /// the Julia controller of each run (None when it could not be written)
    files: Vec<Option<String>>,
}

/// One measured Bode frequency of one input: (gain, phase [deg], R²) per Scope signal (all of
/// them, in [`Setup::outputs`] order), or why the point failed.
struct BodePt {
    w: f64,
    res: Result<Vec<(f64, f64, f64)>, String>,
}

/// The sweep of one input.
struct Sweep {
    input: String,
    amp: f64,
    points: Vec<BodePt>,
}

struct BodeJob {
    rx: mpsc::Receiver<Vec<Sweep>>,
    cancel: Arc<AtomicBool>,
    done: Arc<AtomicU32>,
    n: usize,
    files: Vec<(String, Option<String>)>,
}

/// The Bode view's state.
struct Bode {
    lo: f64,
    hi: f64,
    n: usize,
    settle: f64,
    /// the range and settle time follow the linearised loop's poles
    auto_range: bool,
    /// the linearised loop of each input (to all Scope signals), for the diagram version `lin_seen`
    lin: HashMap<String, Result<LoopLinear, String>>,
    lin_seen: u64,
    sweeps: Vec<Sweep>,
    /// the controllers of the sweeps, for the Julia files
    files: Vec<(String, Option<String>)>,
    job: Option<BodeJob>,
    summary: Vec<Item>,
    julia: String,
    julia_file: Option<std::path::PathBuf>,
    /// the array shows the phase instead of the magnitude
    array_phase: bool,
    /// the entry shown beside σ for an array above 3 × 3: (output, input) names
    entry: (String, String),
    /// the inputs or outputs chosen changed: write the summary again
    stale: bool,
}

pub struct DiagramResponse {
    setup: Option<Setup>,
    seen: u64,
    /// the search for the operating point while it runs
    search: Option<crate::scape::SettleRun>,
    /// the simulation time was typed on the page
    typed_duration: bool,
    /// the plant and the controllers of the runs shown, for the Julia files
    ran: Option<(String, Vec<Option<String>>)>,
    ins: Vec<InSel>,
    outputs: Vec<String>,
    duration: f64,
    auto: bool,
    job: Option<Job>,
    res: Vec<Res>,
    summary: Vec<Item>,
    julia: String,
    /// the Julia commands as a file (`<name>_response.jl`), for *Open in Julia Editor*
    julia_file: Option<std::path::PathBuf>,
    error: Option<String>,
    rerun: bool,
    bode: Bode,
    /// the page (0 Response, 1 Frequency response) whose 3-D view was set up last, and for which plant
    entered: (u8, u64),
    /// counts the finished step runs
    done_no: u64,
    /// KinetusLab's last ▶ Run beside this page's
    cmp: Compare,
}

fn bode_hook() -> bool {
    std::env::var("MUJOCO_LAB_RESPONSE_VIEW").is_ok_and(|v| v == "bode")
}

impl DiagramResponse {
    pub fn new() -> Self {
        DiagramResponse {
            setup: None, seen: u64::MAX, search: None, typed_duration: false, ran: None, ins: vec![], outputs: vec![], duration: 5.0, auto: true,
            job: None, res: vec![], summary: vec![], julia: String::new(), julia_file: None, error: None, rerun: false,
            entered: (u8::MAX, u64::MAX), done_no: 0, cmp: Compare::default(),
            bode: Bode { lo: 0.1, hi: 100.0, n: 15, settle: 10.0, auto_range: true, lin: HashMap::new(), lin_seen: u64::MAX,
                         sweeps: vec![], files: vec![], job: None, summary: vec![], julia: String::new(), julia_file: None, array_phase: false,
                         entry: (String::new(), String::new()), stale: false },
        }
    }

    /// The ticked inputs.
    fn on(&self) -> Vec<InSel> {
        self.ins.iter().filter(|i| i.on).cloned().collect()
    }

    #[cfg(test)]
    pub fn chosen(&self) -> (Vec<String>, Vec<String>) {
        (self.on().into_iter().map(|i| i.name).collect(), self.outputs.clone())
    }

    /// The ticked outputs as indices into `Setup::outputs`.
    fn shown(&self) -> Vec<usize> {
        let Some(s) = &self.setup else { return vec![] };
        s.outputs.iter().enumerate().filter(|(_, o)| self.outputs.contains(&o.0)).map(|(k, _)| k).collect()
    }

    /// Keep up with the KinetusLab diagram and with the inputs and outputs chosen.
    pub fn follow(&mut self, pick: &Pick) {
        let new = pick.version != self.seen;
        if new {
            self.seen = pick.version;
            // the measured points (and a sweep still running) belong to the diagram before
            if let Some(j) = self.bode.job.take() {
                j.cancel.store(true, Ordering::Relaxed);
            }
            self.bode.sweeps.clear();
            let old = self.setup.take();
            self.setup = pick.diagram.as_ref().map(|d| Setup {
                name: d.name.clone(), flat: d.flat.clone(), inputs: d.inputs.clone(), outputs: d.outputs.clone(),
                stop_time: d.stop_time, settle: None,
            });
            self.search = None;
            if let Some(s) = &self.setup {
                // what was typed on the page stays for the inputs that still exist; the rest follows the diagram
                let same = old.as_ref().is_some_and(|o| o.name == s.name);
                let before = std::mem::take(&mut self.ins);
                for (id, n) in &s.inputs {
                    let keep = before.iter().find(|i| same && i.name == *n);
                    let (amp, t0) = s.flat.default_test_step(*id);
                    let sine = if matches!(s.flat.block(*id).map(|b| &b.kind), Some(crate::scape::BKind::Step { .. })) { 0.1 * amp } else { amp };
                    self.ins.push(match keep {
                        Some(k) => InSel { id: *id, amp: if k.typed[0] { k.amp } else { amp }, t0: if k.typed[1] { k.t0 } else { t0 },
                                           sine: if k.typed[2] { k.sine } else { sine }, ..k.clone() },
                        None => InSel { name: n.clone(), id: *id, on: false, amp, t0, sine, typed: [false; 3] },
                    });
                }
                self.typed_duration &= same && old.is_some_and(|o| o.stop_time == s.stop_time);
                if !self.typed_duration {
                    self.duration = s.stop_time;
                }
            }
        }
        // the window's choice
        let mut ch_in = false;
        for i in self.ins.iter_mut() {
            let on = pick.ins.contains(&i.name);
            ch_in |= on != i.on;
            i.on = on;
        }
        let ch_out = self.outputs != pick.outs;
        if ch_out {
            self.outputs = pick.outs.clone();
        }
        if new && self.setup.is_some() {
            self.find_settle(super::linear_model::settle_wait());
        } else if ch_in || ch_out {
            self.rerun |= ch_in && self.auto;
            self.bode.stale = true;
            self.summary = self.summary_items();
            // the Julia texts name the outputs
            if ch_out && self.job.is_none() {
                if let Some((x, f)) = self.ran.clone() {
                    self.write_time_julia(&x, f);
                }
            }
            if ch_out && self.bode.job.is_none() && !self.bode.sweeps.is_empty() {
                self.write_bode_julia(self.bode.files.clone());
            }
        }
        if let Some(s) = self.search.as_ref().and_then(|r| r.poll(std::time::Duration::ZERO)) {
            self.settled(s);
        }
    }

    /// The page's 3-D view shows the plant; on Response, the last run too.
    fn enter(&mut self, page: u8, sys: &SystemPanel, view: &mut View3D) {
        if self.entered == (page, sys.generation) {
            return;
        }
        self.entered = (page, sys.generation);
        if let Some(p) = &sys.plant {
            view.set_plant(p);
        }
        if let Some(r) = self.res.first().filter(|_| page == 0) {
            view.set_trajectory(r.t.clone(), r.qpos.clone(), true);
        }
    }

    /// Another page's own plant analysis is shown: set the 3-D view up again next time.
    pub fn leave(&mut self) {
        self.entered = (u8::MAX, u64::MAX);
    }

    /// Response as CSV columns: t, then every chosen input → output.
    pub fn csv_time(&self) -> (String, Vec<(String, Vec<f64>)>) {
        let mut cols: Vec<(String, Vec<f64>)> = vec![];
        for r in &self.res {
            // (a run that ended early is shorter: its columns get their own t)
            if !cols.iter().any(|c| c.1 == r.t) {
                cols.push((if cols.is_empty() { "t".into() } else { format!("t[{}]", r.input) }, r.t.clone()));
            }
            cols.push((format!("step[{}]", r.input), r.t.iter().map(|&t| if t >= r.t0 { r.v0 + r.amp } else { r.v0 }).collect()));
            for o in &self.outputs {
                if let Some((n, _, y)) = r.traces.iter().find(|t| t.0 == *o) {
                    cols.push((format!("{n}[from {}]", r.input), y.clone()));
                }
            }
        }
        ("diagram_response.csv".into(), cols)
    }

    /// Frequency response as CSV columns: the measured points, or the linearised loop's curve before a sweep.
    pub fn csv_bode(&self) -> (String, Vec<(String, Vec<f64>)>) {
        let mut cols: Vec<(String, Vec<f64>)> = vec![];
        let Some(s) = &self.setup else { return ("diagram_bode.csv".into(), cols) };
        let measured = self.on().iter().any(|i| self.shown().iter().any(|&k| !self.measured(&i.name, k).is_empty()));
        for i in self.on() {
            for k in self.shown() {
                let (w, g, p): (Vec<f64>, Vec<f64>, Vec<f64>) = if measured {
                    let mut last = None;
                    let pts = self.measured(&i.name, k);
                    (pts.iter().map(|p| p.0).collect(), pts.iter().map(|p| db(p.1)).collect(),
                     pts.iter().map(|p| { let u = core::unwrap_deg(last, p.2); last = Some(u); u }).collect())
                } else {
                    let Some(c) = self.lin_curve(&i.name, k) else { continue };
                    c
                };
                if w.is_empty() {
                    continue;
                }
                let pair = format!("{} -> {}", i.name, s.outputs[k].0);
                if !cols.iter().any(|c| c.1 == w) {
                    cols.push((if cols.is_empty() { "omega_rad_s".into() } else { format!("omega_rad_s[{pair}]") }, w));
                }
                let how = if measured { "measured" } else { "linear" };
                cols.push((format!("gain_dB_{how}[{pair}]"), g));
                cols.push((format!("phase_deg_{how}[{pair}]"), p));
            }
        }
        ("diagram_bode.csv".into(), cols)
    }

    /// Search for the operating point; the page goes on without it after `wait`.
    fn find_settle(&mut self, wait: std::time::Duration) {
        let Some(s) = &mut self.setup else { return };
        s.settle = None;
        let run = crate::scape::SettleRun::start(&s.flat, &s.name, super::linear_model::settle_limit());
        match run.poll(wait) {
            Some(s) => self.settled(s),
            None => self.search = Some(run),
        }
    }

    /// The operating point is known. WP55 (F314): a diagram that is not at rest at t = 0 settles first; the
    /// step comes after that, and the run is longer by that time.
    fn settled(&mut self, settle: crate::scape::Settle) {
        self.search = None;
        let Some(s) = &mut self.setup else { return };
        if let crate::scape::Settle::Settled { t, .. } = &settle {
            let ts = ((t * 1.1) / 0.5).ceil() * 0.5;
            for i in self.ins.iter_mut().filter(|i| !i.typed[1]) {
                i.t0 = s.flat.default_test_step(i.id).1.max(ts);
            }
            if !self.typed_duration || self.duration <= ts {
                (self.duration, self.typed_duration) = (s.stop_time + ts, false);
            }
        }
        s.settle = Some(settle);
        self.bode.lin.clear();
        self.rerun = true;
    }

    /// The search ran out of time.
    fn timed_out(&self) -> Option<Item> {
        let s = self.setup.as_ref()?.settle.as_ref().filter(|s| matches!(s, crate::scape::Settle::TimeOut { .. }))?;
        Some(Item::Bad(Diagram::settle_text(s, &|_| String::new())))
    }

    // ------------------------------------------------------------------ the step runs (⏱ Time)

    /// Start the step runs of the ticked inputs (a run in progress is stopped).
    fn start(&mut self) {
        let Some(s) = self.setup.clone() else { return };
        let on = self.on();
        if on.is_empty() {
            return;
        }
        if let Some(j) = self.job.take() {
            j.cancel.store(true, Ordering::Relaxed);
        }
        let diagrams: Vec<Diagram> = on.iter().map(|i| {
            let mut d = s.flat.with_test_step(i.id, i.amp, i.t0);
            d.stop_time = self.duration;
            d
        }).collect();
        // the run copies carry a hidden Scope on the limited blocks (the Julia files use the plain diagrams)
        let probed: Vec<(Diagram, u32, Vec<(String, String, f64, f64, bool)>)> = diagrams.iter().map(|d| d.with_limit_probes()).collect();
        let files = diagrams.iter().map(|d| d.julia_controller(&s.name).ok()).collect();
        let (tx, rx) = mpsc::channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let done = Arc::new(AtomicU32::new(0));
        let (c2, d2, name, n) = (cancel.clone(), done.clone(), s.name.clone(), on.len());
        std::thread::spawn(move || {
            let slots: Vec<Mutex<Option<Result<(Res, String), String>>>> = on.iter().map(|_| Mutex::new(None)).collect();
            std::thread::scope(|sc| {
                for (k, ((d, probe, taps), i)) in probed.iter().zip(&on).enumerate() {
                    let (c2, d2, name, slots, s) = (&c2, &d2, &name, &slots, &s);
                    sc.spawn(move || {
                        let v0 = s.flat.block(i.id).and_then(|b| crate::scape::source_value(&b.kind)).unwrap_or(0.0);
                        let r = d.simulate_with(name, c2, &AtomicU32::new(0))
                            .map_err(|e| e.into_iter().filter(|i| i.error).map(|i| i.msg).collect::<Vec<_>>().join("; "))
                            .map(|out| {
                                let mut limited = vec![];
                                if let Some(sd) = out.scopes.iter().find(|sd| sd.block == *probe) {
                                    for (name, sig, lo, hi, pid) in taps {
                                        let Some(v) = sd.traces.iter().find(|t| t.0 == *sig).map(|t| &t.2) else { continue };
                                        let tol = 1e-6 * lo.abs().max(hi.abs()).max(1e-9);
                                        // from the test step on: the start-up before it may well reach a limit
                                        let k0 = out.t.iter().position(|&t| t >= i.t0 - 1e-12).unwrap_or(0).min(v.len());
                                        let hit = v[k0..].iter().any(|&x| if *pid { x >= hi - tol || x <= lo + tol } else { x > hi + tol || x < lo - tol });
                                        if hit && !limited.iter().any(|l: &(String, f64, f64)| l.0 == *name) {
                                            limited.push((name.clone(), *lo, *hi));
                                        }
                                    }
                                }
                                let mut traces: Vec<(String, String, Vec<f64>)> = vec![];
                                for (n, unit, v) in out.scopes.iter().filter(|sc| sc.block != *probe).flat_map(|sc| &sc.traces) {
                                    let shown = s.outputs.iter().find(|o| o.1 == *n).map(|o| o.0.clone()).unwrap_or_else(|| n.clone());
                                    if !traces.iter().any(|t| t.0 == shown) {
                                        traces.push((shown, unit.clone(), v.clone()));
                                    }
                                }
                                // a step at t = 0 has no sample before it: the same start without the step
                                let k0 = out.t.iter().position(|&t| t >= i.t0 - 1e-12).unwrap_or(0);
                                let rest = if k0 > 0 { None } else {
                                    let mut d = s.flat.with_test_step(i.id, 0.0, 0.0);
                                    d.stop_time = 3.0 * d.timestep;
                                    d.simulate_with(name, c2, &AtomicU32::new(0)).ok()
                                };
                                let before = traces.iter().map(|(n, _, y)| {
                                    let flat = s.outputs.iter().find(|o| o.0 == *n).map_or(n, |o| &o.1);
                                    rest.as_ref().and_then(|r| r.scopes.iter().flat_map(|sc| &sc.traces).find(|t| t.0 == *flat)).and_then(|t| t.2.first())
                                        .or(y.get(k0.saturating_sub(1))).copied().unwrap_or(0.0)
                                }).collect();
                                (Res { before, input: i.name.clone(), amp: i.amp, t0: i.t0, v0, t: out.t.clone(), traces, unstable_at: out.unstable_at, stopped: out.stopped_at.zip(out.stopped_by.clone()),
                                       qpos: out.qpos.clone(), limited },
                                 out.xml)
                            });
                        *slots[k].lock().unwrap() = Some(r);
                        d2.fetch_add(1, Ordering::Relaxed);
                    });
                }
            });
            if !c2.load(Ordering::Relaxed) {
                let _ = tx.send(slots.into_iter().map(|m| m.into_inner().unwrap().unwrap_or(Err("not run".into()))).collect());
            }
        });
        self.job = Some(Job { rx, cancel, done, n, files });
        self.error = None;
    }

    /// Collect finished runs.
    fn poll(&mut self, ctx: &egui::Context, view: &mut View3D) {
        let Some(job) = &self.job else { return };
        let rs = match job.rx.try_recv() {
            Ok(r) => r,
            Err(mpsc::TryRecvError::Empty) => {
                ctx.request_repaint_after(std::time::Duration::from_millis(50));
                return;
            }
            Err(_) => {
                self.job = None;
                return;
            }
        };
        let job = self.job.take().unwrap();
        let mut errs = vec![];
        let mut xml = None;
        self.res.clear();
        for r in rs {
            match r {
                Ok((res, x)) => {
                    xml.get_or_insert(x);
                    self.res.push(res);
                }
                Err(e) => errs.push(e),
            }
        }
        self.done_no += 1;
        self.error = (!errs.is_empty()).then(|| errs.join("; "));
        // the 3-D view replays the first input's run
        if let Some(r) = self.res.first() {
            view.set_trajectory(r.t.clone(), r.qpos.clone(), true);
        }
        self.ran = xml.map(|x| (x, job.files));
        if let Some((x, f)) = self.ran.clone() {
            self.write_time_julia(&x, f);
        }
        self.summary = self.summary_items();
    }

    /// Why KinetusLab's last ▶ Run differs from the step response shown (worked out once for each of them).
    fn compare(&mut self, pick: &Pick, run: Option<&LastRun>, run_no: u64) {
        let on: u64 = self.outputs.iter().fold(7, |h, o| o.bytes().fold(h * 31 % 1_000_000_007, |h, b| (h * 257 + b as u64) % 1_000_000_007));
        let key = vec![run_no, self.done_no, self.seen, on];
        if self.cmp.key == key {
            return;
        }
        self.cmp = Compare { key, ..Default::default() };
        let (Some(run), Some(d)) = (run, &pick.diagram) else { return };
        if self.res.is_empty() {
            return;
        }
        let tests: Vec<Test> = self.res.iter().map(|r| Test { input: r.input.clone(), v0: r.v0, amp: r.amp, t0: r.t0 }).collect();
        let end = self.res.iter().filter_map(|r| r.t.last()).fold(0.0f64, |a, t| a.max(*t));
        self.cmp.why = run.why_whole(&d.model, &tests, end);
        let outs: Vec<(&str, &[f64], &[f64])> = self.res.iter().flat_map(|r| r.traces.iter().filter(|t| self.outputs.contains(&t.0))
            .map(|t| (t.0.as_str(), r.t.as_slice(), t.2.as_slice()))).collect();
        self.cmp.measure(run, &outs);
    }

    fn summary_items(&self) -> Vec<Item> {
        if self.res.is_empty() {
            return vec![];
        }
        let mut it = vec![];
        if let Some(i) = self.timed_out() {
            it.push(i);
            it.push(Item::Warn("The step may come before the diagram has settled: set its time (at t [s]) yourself.".into()));
        }
        for r in &self.res {
            if let Some(t) = r.unstable_at {
                it.push(Item::Bad(format!("Step on {}: the simulation became unstable at t = {} s; the results stop there.", r.input, fmt(t))));
            }
            if let Some((t, why)) = &r.stopped {
                it.push(Item::Warn(format!("Step on {}: the run ended at t = {} s. {why}.", r.input, fmt(*t))));
            }
            // review F3: a limit reached makes the run nonlinear; the Linearisation page's step (no limits) then differs
            if !r.limited.is_empty() {
                let what: Vec<String> = r.limited.iter().map(|(n, lo, hi)| format!("{n} [{}, {}]", fmt(*lo), fmt(*hi))).collect();
                it.push(Item::Warn(format!("Step on {}: {} reached {} output limit, so this response is not linear: it is slower and \
                    differs from the linear model's step (Linearisation page). For the small-signal numbers, make the step smaller \
                    until no limit is reached.", r.input, what.join(", "), if what.len() > 1 { "their" } else { "its" })));
            }
        }
        let f = |v: Option<f64>| v.filter(|x| x.is_finite()).map(fmt).unwrap_or_else(|| "—".into());
        let many = self.res.len() > 1;
        let mut rows = vec![];
        let mut unsettled = false;
        let mut moving = vec![];
        let mut returns = vec![];
        for r in &self.res {
            for o in &self.outputs {
                let Some(((_, unit, y), &y0)) = r.traces.iter().zip(&r.before).find(|t| t.0.0 == *o) else { continue };
                let n = y.len().min(r.t.len());
                if n < 3 {
                    continue;
                }
                let i0 = r.t[..n].iter().position(|&x| x >= r.t0 - 1e-12).unwrap_or(0);
                let m = core::step_metrics(&r.t[..n], &y[..n], Some(y0), None, r.t0);
                let pair = if many { format!("{} → {o}", r.input) } else { o.clone() };
                let u = if unit.is_empty() { String::new() } else { format!(" {unit}") };
                // a response that comes back to its start (a coupling, a disturbance rejected): the
                // step numbers mean nothing; its largest deviation does
                let (ip, dev) = (i0..n).map(|i| (i, y[i] - y0)).fold((i0, 0.0f64), |b, (i, d)| if d.abs() > b.1.abs() { (i, d) } else { b });
                if (y[n - 1] - y0).abs() < 0.1 * dev.abs() || dev.abs() < 1e-12 {
                    returns.push(format!("{pair}: {}{u} at t = {} s", fmt(dev), fmt(r.t[ip])));
                    rows.push(vec![Cell::from(pair), Cell::from(format!("{}{u}", fmt(y0))), Cell::from(format!("{}{u}", fmt(y[n - 1]))),
                                   Cell::from("returns".to_string()), Cell::from("—".to_string()), Cell::from("—".to_string())]);
                    continue;
                }
                let still = core::still_moving(&r.t[..n], &y[..n], r.t0);
                if still {
                    moving.push(pair.clone());
                }
                let settled = m.settle == core::Settle::Settled && !still;
                unsettled |= !settled;
                rows.push(vec![
                    Cell::from(pair),
                    Cell::from(format!("{}{u}", f(m.initial))),
                    Cell::from(format!("{}{u}", f(m.final_value))),
                    Cell::from(if settled { format!("{} %", f(m.overshoot_pct)) } else { "—".into() }),
                    Cell::from(if settled { format!("{} s", f(m.rise_time)) } else { "—".into() }),
                    Cell::from(if settled { format!("{} s", f(m.settling_time)) } else { "—".into() }),
                ]);
            }
        }
        let steps: Vec<String> = self.res.iter().map(|r| format!("{} by {} at t = {} s (from {})", r.input, fmt(r.amp), fmt(r.t0), fmt(r.v0))).collect();
        let rest = self.setup.as_ref().and_then(|s| match &s.settle { Some(crate::scape::Settle::Settled { t, .. }) => Some(*t), _ => None });
        let early: Vec<&str> = self.res.iter().filter(|r| rest.is_some_and(|t| r.t0 < t)).map(|r| r.input.as_str()).collect();
        it.push(Item::P(format!("{}: {}; the other sources held at their values at t = 0{}.",
                                if many { "One run per input, a step on" } else { "Step on" }, steps.join("; "),
                                if rest.is_some() && early.is_empty() { ". The step comes after the diagram settled (it was not at rest at t = 0)" } else { "" })));
        if let Some(t) = rest.filter(|_| !early.is_empty()) {
            it.push(Item::Warn(format!("The diagram is not at rest when the step comes ({}): it settles only at t = {} s, and that motion is in \
                                        these numbers too. Set the step's time (at t [s]) later.", early.join(", "), fmt(t))));
        }
        it.push(num_table(&[if many { "Input → output" } else { "Output" }, "before step", "end", "overshoot",
                            "rise 10–90 %", "settle 2 %"], rows));
        if !returns.is_empty() {
            it.push(Item::Note(format!("Returns to its start (a coupling or a rejected disturbance), largest deviation: {}.", returns.join("; "))));
        }
        // a longer run cannot help when the cart ran out of track
        let longer = if self.res.iter().any(|r| r.stopped.is_some()) {
            "use a smaller step, or a longer track (Track ends at ±)"
        } else {
            "lengthen the simulation time"
        };
        if self.res.iter().any(|r| r.unstable_at.is_some()) {
            it.push(Item::Note("An unstable loop does not settle, however long it runs. First check the signs in the loop (a wrong sign on a \
                                gain or at a Sum drives the output away from its reference), then try smaller gains or a smaller time step.".into()));
        } else if !moving.is_empty() {
            it.push(Item::Warn(format!("Still moving at the end of the run: {}. The end value is not the final value yet, \
                                        so overshoot and settling cannot be read: {longer}.", moving.join(", "))));
        } else if unsettled {
            it.push(Item::Note(format!("— : not settled in the 2 % band by the end of the run ({longer}).")));
        }
        it
    }

    /// The Response page for the whole diagram.
    pub fn time_page(&mut self, ui: &mut Ui, shared: &mut Shared, deco: &mut dyn FnMut(&mut Ui, Slot), sys: &mut SystemPanel,
                     view: &mut View3D) {
        self.follow(&shared.pick);
        self.enter(0, sys, view);
        self.poll(ui.ctx(), view);
        let run = shared.registry.last_run.clone();
        self.compare(&shared.pick, run.as_deref(), shared.registry.last_run_no);
        let mut changed = false;
        controls_panel(ui, "resp_controls", |ui| {
            deco(ui, Slot::Header);
            sys.ui(ui, &shared.registry, &mut shared.model);
            shared.pick.picture(ui, PageUse::All);
            ui.separator();
            ui.heading("Test step");
            small_hint(ui, "Each input chosen above becomes a step, one after the other; the other sources keep their value at t = 0. \
                            Keep the step small: the response is about the operating point.");
            egui::Grid::new("resp_inputs").num_columns(3).show(ui, |ui| {
                ui.label("");
                ui.label(RichText::new("step").small());
                ui.label(RichText::new("at t [s]").small());
                ui.end_row();
                for i in self.ins.iter_mut().filter(|i| i.on) {
                    ui.label(i.name.as_str());
                    let a = ui.add(egui::DragValue::new(&mut i.amp).speed(0.01)).changed();
                    let t = ui.add(egui::DragValue::new(&mut i.t0).speed(0.01).range(0.0..=self.duration)).changed();
                    i.typed = [i.typed[0] | a, i.typed[1] | t, i.typed[2]];
                    changed |= a | t;
                    ui.end_row();
                }
            });
            ui.checkbox(&mut self.auto, "Re-run on every change");
            ui.separator();
            self.cmp.ui(ui, run.as_deref(), &mut shared.pick.show_run);
        });
        let run = run.filter(|_| shared.pick.show_run);
        let mut go = false;
        egui::CentralPanel::default().show(ui, |ui| {
            let right = |ui: &mut Ui| {
                let plant_dt = sys.plant.as_ref().map(|p| p.dt).unwrap_or(0.0);
                let length = self.duration;
                let (ch, g) = super::loop_diagram::header_run(ui, Some(("Run the diagram with the test step", true)),
                    "⏱ Step response of the whole diagram", "The KinetusLab diagram with its controller blocks (closed loop)",
                    &mut self.duration, "Length of the simulation", None, &mut shared.timing, plant_dt);
                self.typed_duration |= self.duration != length;
                changed |= ch;
                go |= g;
                if let Some(j) = &self.job {
                    let k = j.done.load(Ordering::Relaxed) as usize;
                    ui.add(egui::ProgressBar::new(k as f32 / j.n.max(1) as f32).text(format!("Running the diagram… {k} of {}", j.n)));
                }
                self.settle_ui(ui);
                if let Some(e) = &self.error {
                    ui.colored_label(pal().bad, format!("The diagram cannot run: {e}"));
                }
                results_box(ui, &self.summary, "resp_summary");
                math_link_row(ui);
                if let Some(msg) = julia_box(ui, &self.julia, self.julia_file.as_deref(), "resp_julia") {
                    shared.status = msg;
                }
            };
            top_split_w(ui, "resp", 0.45, 0.4, |ui, h| view.ui(ui, h, true), right);
            if !self.res.is_empty() {
                self.cmp.line(ui, run.as_deref());
            }
            self.plots(ui, view.time(), run.as_deref());
        });
        if (changed && self.auto) || go || std::mem::take(&mut self.rerun) {
            self.start();
        }
    }

    /// The search for the operating point: how far it is, or *Try again*.
    fn settle_ui(&mut self, ui: &mut Ui) {
        if let Some(r) = &self.search {
            super::linear_model::settle_progress(ui, r);
        } else if super::linear_model::settle_again(ui, self.setup.as_ref().and_then(|s| s.settle.as_ref())) {
            self.find_settle(std::time::Duration::ZERO);
        }
    }

    fn plots(&self, ui: &mut Ui, cursor: Option<f64>, run: Option<&LastRun>) {
        if self.res.is_empty() {
            if self.job.is_none() && self.error.is_none() && self.search.is_none() {
                ui.label("Choose an input at the top and press ▶ Run.");
            }
            return;
        }
        let Some(s) = &self.setup else { return };
        let shown = self.shown();
        if shown.is_empty() {
            ui.label("Choose an output at the top.");
            return;
        }
        if self.res.len() == 1 {
            return self.plots_siso(ui, cursor, &self.res[0], &shown, run);
        }
        // the step array: rows = outputs, columns = inputs
        let ncol = self.res.len();
        let h = (plot_height(ui, shown.len()) * 1.05).max(90.0);
        let w = (ui.available_width() - 8.0 * ncol as f32) / ncol as f32;
        for (row, &k) in shown.iter().enumerate() {
            let (name, _, unit, _) = &s.outputs[k];
            ui.horizontal(|ui| {
                for (col, r) in self.res.iter().enumerate() {
                    let Some((_, _, y)) = r.traces.iter().find(|t| t.0 == *name) else { continue };
                    let n = y.len().min(r.t.len());
                    let mut p = Plot::new(("resp_arr", row, col)).height(h).width(w).link_axis("resp_arr", [true, false])
                        .link_cursor("resp_arr", [true, false]).axes().pad_flat(&[&y[..n]]);
                    if col == 0 {
                        p = p.y_axis_label(y_name(name, &if unit.is_empty() { String::new() } else { format!(" [{unit}]") }, h));
                    }
                    if row + 1 == shown.len() {
                        p = p.x_axis_label(format!("t [s] · step on {}", r.input));
                    } else if row == 0 {
                        p = p.x_axis_label(format!("from {}", r.input));
                    }
                    p.show(ui, |pu| {
                        if let Some(o) = run.and_then(|x| x.signal(name)) {
                            last_run::draw(pu, o, &y[..n], r.t[n - 1]);
                        }
                        pu.line(Line::new(format!("{} → {name}", r.input), pts(&r.t[..n], &y[..n])).color(pal().mj).width(2.0));
                        pu.vline(VLine::new("step", r.t0).color(pal().reference).style(LineStyle::dashed_loose()).width(1.0));
                        if let Some(t) = cursor {
                            pu.vline(VLine::new("", t).color(pal().cursor).width(1.0));
                        }
                    });
                }
            });
            ui.add_space(3.0);
        }
    }

    fn plots_siso(&self, ui: &mut Ui, cursor: Option<f64>, r: &Res, shown: &[usize], run: Option<&LastRun>) {
        let end = r.t.last().copied().unwrap_or(0.0);
        let Some(s) = &self.setup else { return };
        let h = plot_height(ui, shown.len() + 1);
        for (k, &oi) in shown.iter().enumerate() {
            let (name, _, unit, _) = &s.outputs[oi];
            let Some((_, _, y)) = r.traces.iter().find(|t| t.0 == *name) else { continue };
            let n = y.len().min(r.t.len());
            let label = y_name(name, &if unit.is_empty() { String::new() } else { format!(" [{unit}]") }, h);
            Plot::new(("resp_y", k)).height(h * 1.1).legend(plot_legend()).link_axis("resp_link", [true, false])
                .link_cursor("resp_link", [true, false]).axes().pad_flat(&[&y[..n]])
                .x_axis_label("t [s]").y_axis_label(label)
                .show(ui, |pu| {
                    if let Some(o) = run.and_then(|x| x.signal(name)) {
                        last_run::draw(pu, o, &y[..n], end);
                    }
                    pu.line(Line::new(format!("{name} (MuJoCo, whole diagram)"), pts(&r.t[..n], &y[..n])).color(pal().mj).width(2.2));
                    pu.vline(VLine::new("step", r.t0).color(pal().reference).style(LineStyle::dashed_loose()).width(1.0));
                    if let Some(t) = cursor {
                        pu.vline(VLine::new("", t).color(pal().cursor).width(1.0));
                    }
                });
            ui.add_space(3.0);
        }
        let u: Vec<f64> = r.t.iter().map(|&t| if t >= r.t0 { r.v0 + r.amp } else { r.v0 }).collect();
        // (the legend has the whole name)
        let label = Some(format!("input: {}", r.input)).filter(|l| *l == y_name(l, "", h * 0.8)).unwrap_or("input".into());
        Plot::new("resp_u").height(h * 0.8).legend(plot_legend()).link_axis("resp_link", [true, false])
            .link_cursor("resp_link", [true, false]).axes().pad_flat(&[&u])
            .x_axis_label("t [s]").y_axis_label(label)
            .show(ui, |pu| {
                if let Some((t, y)) = run.and_then(|x| x.source(&r.input)) {
                    last_run::draw(pu, (&t, &y), &u, end);
                }
                pu.line(Line::new(format!("test step on {}", r.input), pts(&r.t, &u)).color(pal().u).width(1.8));
                if let Some(t) = cursor {
                    pu.vline(VLine::new("", t).color(pal().cursor).width(1.0));
                }
            });
    }

    /// The Julia files and commands of the step runs, next to the Julia scripts.
    fn write_time_julia(&mut self, xml_text: &str, files: Vec<Option<String>>) {
        let Some(s) = &self.setup else { return };
        let dir = super::tab_julia::script_folder();
        let xml = format!("{}_response.xml", s.name);
        let mut ok = std::fs::create_dir_all(&dir).is_ok() && std::fs::write(dir.join(&xml), xml_text).is_ok();
        let mut ctrls = vec![];
        for (k, c) in files.iter().enumerate() {
            let f = format!("{}_response_controller_{}.jl", s.name, k + 1);
            ok &= c.as_ref().is_some_and(|c| std::fs::write(dir.join(&f), c).is_ok());
            ctrls.push(f);
        }
        if !ok || ctrls.len() != self.res.len() {
            self.julia = "# (the Julia files of this run could not be written)".into();
            self.julia_file = None;
            return;
        }
        let flat = |shown: &str| s.outputs.iter().find(|o| o.0 == shown).map(|o| o.1.clone()).unwrap_or_else(|| shown.to_string());
        let mut j = format!("# Step response of the KinetusLab diagram \"{}\" (Analysis ▸ Response ▸ Whole diagram ▸ Time)\n", s.name);
        j += "# Each controller file is the diagram's signal blocks with one source replaced by the test step\n";
        j += "# and the other sources held at their values at t = 0:\n";
        for (r, f) in self.res.iter().zip(&ctrls) {
            j += &format!("#   {f}: {} from {} to {} at t = {} s\n", r.input, fmt(r.v0), fmt(r.v0 + r.amp), fmt(r.t0));
        }
        j += "using KinetusLab\n";
        j += &format!("dir = raw{}\n", jstr(&dir.display().to_string()));
        j += &format!("m = load_model(joinpath(dir, {}))\np = Plant(m)\n", jstr(&xml));
        j += &format!("T = {:?}\n", self.duration);
        j += &format!("steps = [{}]   # (input, controller file, step time)\n",
                      self.res.iter().zip(&ctrls).map(|(r, f)| format!("({}, {}, {:?})", jstr(&r.input), jstr(f), r.t0)).collect::<Vec<_>>().join(", "));
        j += &format!("names = [{}]   # the Scope signals\n", self.outputs.iter().map(|o| jstr(&flat(o))).collect::<Vec<_>>().join(", "));
        // (a signal that depends on the input directly jumps with the step)
        let start = |r: &Res| self.outputs.iter().map(|o| r.traces.iter().zip(&r.before).find(|t| t.0.0 == *o).map_or("NaN".into(), |t| format!("{:?}", t.1)))
            .collect::<Vec<_>>().join(", ");
        j += &format!("before = [{}]   # their values just before the step, for each input\n",
                      self.res.iter().map(|r| format!("[{}]", start(r))).collect::<Vec<_>>().join(", "));
        j += "\n# one run per input: the controller runs every physics step, as in KinetusLab\n";
        j += "makes = [include(joinpath(dir, f)) for (_, f, _) in steps]   # (loaded here, before the functions that call them)\n";
        j += "function run(make)\n";
        j += "    ctrl, qpos0, qvel0 = make(p, m.timestep)\n";
        j += "    rec = Vector{Float64}[]\n";
        j += "    r = simulate(p, ctrl; T = T, Ts = m.timestep, qpos = qpos0, qvel = qvel0, record = (t, y, u) -> push!(rec, copy(ctrl.probes)))\n";
        j += "    S = permutedims(reduce(hcat, rec))\n";
        j += "    (t = r.t[1:length(rec)], sig = n -> S[:, findfirst(==(n), ctrl.probe_names)])\n";
        j += "end\n\n";
        j += "# the page's step numbers (as MATLAB's stepinfo: from y0, the value just before the step, to the last sample)\n";
        j += "function stepnumbers(t, y, t0, y0)\n";
        j += "    k = findfirst(>=(t0 - 1e-12), t); ts, ys = t[k:end] .- t0, y[k:end]\n";
        j += "    d = ys .- y0; kd = argmax(abs.(d))   # comes back to its start (a coupling)? then its largest deviation\n";
        j += "    abs(ys[end] - y0) < 0.1 * abs(d[kd]) && return (returns = true, deviation = d[kd], at = ts[kd] + t0)\n";
        j += "    yf = ys[end]; yn = (ys .- y0) ./ (yf - y0)\n";
        j += "    i10, i90 = findfirst(>=(0.1), yn), findfirst(>=(0.9), yn)\n";
        j += "    out = findlast(v -> abs(v - 1) > 0.02, yn)\n";
        j += "    k90 = findfirst(>=(0.9 * ts[end]), ts)   # still moving over the last 10 % of the run?\n";
        j += "    (final = yf, moving = abs(ys[end] - ys[k90]) > 0.005 * abs(yf - y0), overshoot = max((maximum(yn) - 1) * 100, 0),\n";
        j += "     rise = i10 === nothing || i90 === nothing ? NaN : ts[i90] - ts[i10],\n";
        j += "     settling = out === nothing ? 0.0 : out < length(ts) ? ts[out + 1] : NaN)\n";
        j += "end\n";
        j += "R = [run(make) for make in makes]\n";
        j += "for ((inp, _, t0), r, b) in zip(steps, R, before), (n, y0) in zip(names, b)\n";
        j += "    println(inp, \" → \", n, \": \", stepnumbers(r.t, r.sig(n), t0, y0))\n";
        j += "end\n";
        j += "\nusing GLMakie\nset_theme!(theme_latexfonts())\nfig = Figure()\n";
        j += "for (c, ((inp, _, t0), r)) in enumerate(zip(steps, R)), (i, n) in enumerate(names)   # rows: outputs, columns: inputs\n";
        j += "    ax = Axis(fig[i, c], xlabel = \"t [s]\", ylabel = n, title = i == 1 ? \"step on $inp\" : \"\")\n";
        j += "    lines!(ax, r.t, r.sig(n)); vlines!(ax, [t0], linestyle = :dash, color = :gray)\n";
        j += "end\ndisplay(fig)\n";
        let file = dir.join(format!("{}_response.jl", s.name));
        self.julia_file = std::fs::write(&file, &j).is_ok().then_some(file);
        self.julia = j;
    }

    // ------------------------------------------------------------------ the stepped sine (〰 Bode)

    fn step_h(s: &Setup) -> f64 {
        if s.flat.timestep > 0.0 { s.flat.timestep } else { 0.001 }
    }

    /// Keep the linearised loop of every ticked input (to all Scope signals), and the range and
    /// settle time it suggests.
    fn ensure_lin(&mut self) {
        let Some(s) = &self.setup else { return };
        if self.bode.lin_seen != self.seen {
            self.bode.lin_seen = self.seen;
            self.bode.lin.clear();
        }
        let Some(settle) = &s.settle else { return };
        let mut new = false;
        let flat_names: Vec<String> = s.outputs.iter().map(|o| o.1.clone()).collect();
        for i in self.ins.iter().filter(|i| i.on) {
            if !self.bode.lin.contains_key(&i.name) {
                let lin = if matches!(settle, crate::scape::Settle::TimeOut { .. }) { Err("the operating point is not known".into()) }
                          else { s.flat.linear_loop_at(&s.name, i.id, &flat_names, settle.state()) };
                self.bode.lin.insert(i.name.clone(), lin);
                new = true;
            }
        }
        if !new {
            return;
        }
        if self.bode.auto_range {
            self.range_from_poles();
        }
        self.bode.summary = self.bode_summary();
    }

    /// The range and the settle time from the linearised loop's poles.
    fn range_from_poles(&mut self) {
        let Some(s) = &self.setup else { return };
        {
            let cap = 0.05 / Self::step_h(s);
            if let Some(l) = self.bode.lin.values().find_map(|l| l.as_ref().ok()) {
                let poles = l.poles();
                let mags: Vec<f64> = poles.iter().map(|p| p.norm()).filter(|m| *m > 1e-6 && *m < cap && m.is_finite()).collect();
                if !mags.is_empty() {
                    let lo = mags.iter().cloned().fold(f64::MAX, f64::min);
                    let hi = mags.iter().cloned().fold(0.0, f64::max);
                    self.bode.lo = round125((0.2 * lo).max(0.01), false);
                    self.bode.hi = round125((5.0 * hi).min(cap), true).max(self.bode.lo * 10.0);
                }
                let sig = poles.iter().filter(|p| p.re < -1e-6).map(|p| -p.re).fold(f64::MAX, f64::min);
                self.bode.settle = if sig < f64::MAX { (5.0 / sig).clamp(2.0, 120.0) } else { 10.0 };
            }
        }
    }

    fn bode_controls(&mut self, ui: &mut Ui) {
        self.ensure_lin();
        let b = &mut self.bode;
        egui::Grid::new("resp_bode").num_columns(2).show(ui, |ui| {
            ui.label("ω from [rad/s]");
            b.stale |= ui.add_enabled(!b.auto_range, egui::DragValue::new(&mut b.lo).speed(0.01).range(1e-3..=1e5)).changed();
            ui.end_row();
            ui.label("ω to [rad/s]");
            b.stale |= ui.add_enabled(!b.auto_range, egui::DragValue::new(&mut b.hi).speed(0.1).range(1e-3..=1e6)).changed();
            ui.end_row();
            ui.label("Frequencies");
            ui.add(egui::DragValue::new(&mut b.n).range(3..=60));
            ui.end_row();
            ui.label("Settle [s]");
            ui.add_enabled(!b.auto_range, egui::DragValue::new(&mut b.settle).speed(0.1).range(0.0..=600.0).max_decimals(1));
            ui.end_row();
        });
        let ticked = ui.checkbox(&mut b.auto_range, "Range and settle time from the loop's poles")
            .on_hover_text("ω from 0.2 × the slowest to 5 × the fastest pole (below 0.05/h); settle 5/σ of the slowest decaying pole, \
                            then 4 periods are measured").changed();
        if b.hi <= b.lo {
            b.hi = b.lo * 10.0;
        }
        if ticked && self.bode.auto_range {
            self.range_from_poles();
            self.bode.stale = true;
        }
    }

    /// Start the sweep: every (input, frequency) is a run of the diagram, on worker threads.
    fn start_bode(&mut self) {
        let Some(s) = self.setup.clone() else { return };
        let on = self.on();
        if on.is_empty() {
            return;
        }
        if let Some(j) = self.bode.job.take() {
            j.cancel.store(true, Ordering::Relaxed);
        }
        let ws = logspace(self.bode.lo, self.bode.hi, self.bode.n);
        let settle = self.bode.settle;
        let outs: Vec<String> = s.outputs.iter().map(|o| o.1.clone()).collect();
        let (tx, rx) = mpsc::channel();
        let cancel = Arc::new(AtomicBool::new(false));
        let done = Arc::new(AtomicU32::new(0));
        let n = ws.len() * on.len();
        let files = on.iter().map(|i| (i.name.clone(), s.flat.julia_controller_sine(&s.name, i.id, i.sine).ok())).collect();
        let (c2, d2) = (cancel.clone(), done.clone());
        std::thread::spawn(move || {
            let next = AtomicUsize::new(0);
            let tasks: Vec<(usize, usize)> = (0..on.len()).flat_map(|k| (0..ws.len()).map(move |i| (k, i))).collect();
            let slots: Vec<Mutex<Option<BodePt>>> = tasks.iter().map(|_| Mutex::new(None)).collect();
            let workers = std::thread::available_parallelism().map(|n| n.get()).unwrap_or(2).clamp(1, 6);
            std::thread::scope(|sc| {
                for _ in 0..workers {
                    sc.spawn(|| loop {
                        let t = next.fetch_add(1, Ordering::Relaxed);
                        if t >= tasks.len() || c2.load(Ordering::Relaxed) {
                            break;
                        }
                        let (k, i) = tasks[t];
                        let res = s.flat.sine_point(&s.name, on[k].id, on[k].sine, ws[i], settle, 4.0, &outs, &c2);
                        *slots[t].lock().unwrap() = Some(BodePt { w: ws[i], res });
                        d2.fetch_add(1, Ordering::Relaxed);
                    });
                }
            });
            if c2.load(Ordering::Relaxed) {
                return;
            }
            let mut pts: Vec<Option<BodePt>> = slots.into_iter().map(|m| m.into_inner().unwrap()).collect();
            let sweeps = on.iter().enumerate().map(|(k, inp)| Sweep {
                input: inp.name.clone(),
                amp: inp.sine,
                points: (0..ws.len()).filter_map(|i| pts[k * ws.len() + i].take()).collect(),
            }).collect();
            let _ = tx.send(sweeps);
        });
        self.bode.job = Some(BodeJob { rx, cancel, done, n, files });
    }

    fn poll_bode(&mut self, ctx: &egui::Context) {
        let Some(job) = &self.bode.job else { return };
        match job.rx.try_recv() {
            Ok(sw) => {
                let job = self.bode.job.take().unwrap();
                self.bode.sweeps = sw;
                self.bode.summary = self.bode_summary();
                self.bode.files = job.files.clone();
                self.write_bode_julia(job.files);
            }
            Err(mpsc::TryRecvError::Empty) => ctx.request_repaint_after(std::time::Duration::from_millis(80)),
            Err(_) => self.bode.job = None,
        }
    }

    /// The ticked inputs that have a linear model, with it.
    fn lins(&self) -> Vec<(String, &LoopLinear)> {
        self.on().into_iter().filter_map(|i| match self.bode.lin.get(&i.name) {
            Some(Ok(l)) => Some((i.name, l)),
            _ => None,
        }).collect()
    }

    /// The linear curve of input `input` to output `k`: ω, |G| [dB], ∠G [deg] unwrapped.
    fn lin_curve(&self, input: &str, k: usize) -> Option<(Vec<f64>, Vec<f64>, Vec<f64>)> {
        let Some(Ok(l)) = self.bode.lin.get(input) else { return None };
        let ws = logspace(self.bode.lo, self.bode.hi, 300);
        let (mut g, mut p) = (vec![], vec![]);
        let mut prev = None;
        for &w in &ws {
            let v = l.freq(w)[k];
            g.push(db(v.norm()));
            let ph = core::unwrap_deg(prev, v.arg().to_degrees());
            prev = Some(ph);
            p.push(ph);
        }
        // no linear path from this input to this output (a limit active at the operating point,
        // WP55): no curve at −6000 dB
        if g.iter().all(|v| !(*v > -300.0)) {
            return None;
        }
        Some((ws, g, p))
    }

    /// The measured points of input `input` to output `k`: (ω, gain, phase [deg]).
    fn measured(&self, input: &str, k: usize) -> Vec<(f64, f64, f64)> {
        self.bode.sweeps.iter().filter(|s| s.input == input).flat_map(|s| &s.points)
            .filter_map(|p| p.res.as_ref().ok().and_then(|v| v.get(k)).map(|v| (p.w, v.0, v.1))).collect()
    }

    /// The σ curves of the ticked inputs × outputs: the linear model's (ω, σ1 … σmin in dB) and the
    /// measured points' (ω, σ values in dB).
    fn sigma(&self) -> (Option<(Vec<f64>, Vec<Vec<f64>>)>, Vec<(f64, Vec<f64>)>) {
        let shown = self.shown();
        let on = self.on();
        let lins = self.lins();
        let lin = (lins.len() == on.len() && !on.is_empty() && !shown.is_empty()).then(|| {
            let ws = logspace(self.bode.lo, self.bode.hi, 300);
            let mut sv: Vec<Vec<f64>> = vec![vec![]; shown.len().min(on.len())];
            for &w in &ws {
                let cols: Vec<Vec<Complex64>> = lins.iter().map(|(_, l)| l.freq(w)).collect();
                let g = nalgebra::DMatrix::<Complex64>::from_fn(shown.len(), on.len(), |r, c| cols[c][shown[r]]);
                let mut s: Vec<f64> = crate::linalg::svd(g, false, false).singular_values.iter().cloned().collect();
                s.sort_by(|a, b| b.total_cmp(a));
                for (k, v) in s.iter().enumerate().take(sv.len()) {
                    sv[k].push(db(*v));
                }
            }
            (ws, sv)
        });
        // measured: every entry of G at a frequency
        let mut meas = vec![];
        if self.bode.sweeps.len() == on.len() && !on.is_empty() && !shown.is_empty() {
            let nw = self.bode.sweeps[0].points.len();
            for i in 0..nw {
                let w = self.bode.sweeps[0].points[i].w;
                let mut g = nalgebra::DMatrix::<Complex64>::zeros(shown.len(), on.len());
                let mut ok = true;
                for (c, inp) in on.iter().enumerate() {
                    match self.bode.sweeps.iter().find(|s| s.input == inp.name).and_then(|s| s.points.get(i)).map(|p| &p.res) {
                        Some(Ok(v)) if shown.iter().all(|&k| k < v.len()) => {
                            for (r, &k) in shown.iter().enumerate() {
                                g[(r, c)] = Complex64::from_polar(v[k].0, v[k].1.to_radians());
                            }
                        }
                        _ => ok = false,
                    }
                }
                if ok {
                    let mut s: Vec<f64> = crate::linalg::svd(g, false, false).singular_values.iter().map(|v| db(*v)).collect();
                    s.sort_by(|a, b| b.total_cmp(a));
                    meas.push((w, s));
                }
            }
        }
        (lin, meas)
    }

    /// The loop is unstable (a pole with Re > 0): no steady state for a sine.
    fn unstable(&self) -> bool {
        self.lins().iter().any(|(_, l)| l.poles().iter().any(|p| p.re > 1e-6))
    }

    fn bode_summary(&self) -> Vec<Item> {
        let mut it = vec![];
        let Some(s) = &self.setup else { return it };
        let on = self.on();
        for i in &on {
            if let Some(Err(e)) = self.bode.lin.get(&i.name) {
                it.push(Item::Warn(format!("No linear curve from {}: {e}.", i.name)));
            }
        }
        if let Some((_, l)) = self.lins().first() {
            if self.unstable() {
                it.push(Item::Bad("The linearised loop is unstable (a pole with Re > 0): a sine has no steady state, \
                                   so there are no measured points. The curves are the linear model's.".into()));
            }
            let mut poles = l.poles();
            poles.sort_by(|a, b| a.norm().total_cmp(&b.norm()));
            let txt: Vec<String> = poles.iter().filter(|p| p.im >= -1e-9).take(10).map(|p| if p.im.abs() < 1e-9 { fmt(p.re) }
                else { format!("{} ± {}j", fmt(p.re), fmt(p.im.abs())) }).collect();
            it.push(Item::P(format!("Poles of the loop (linearised): {}{}", txt.join(", "), if poles.len() > 18 { ", …" } else { "" })));
            if poles.iter().any(|p| p.norm() < 1e-6) {
                it.push(Item::Note("A pole at s = 0 is a mode nothing pulls back (a free cart's position): the diagram may drift along it, \
                                    and the curve holds for outputs that do not see it.".into()));
            }
            for s in &l.left_out {
                it.push(Item::Note(s.clone()));
            }
            if let Some(r) = l.not_at_rest() {
                it.push(Item::Warn(format!("The operating point is not an equilibrium of the diagram ({r}): \
                                            the linear curve is about a moving point.")));
            }
        }
        // WP55: the operating point, and limits that are active there
        let units = |n: &str| s.outputs.iter().find(|o| o.1 == n).map(|o| o.2.clone()).unwrap_or_default();
        match (self.timed_out(), &s.settle) {
            (Some(i), _) => it.push(i),
            (None, Some(p)) => it.push(Item::Note(Diagram::settle_text(p, &units))),
            (None, None) => {}
        }
        let mut active: Vec<String> = vec![];
        for i in &on {
            if let Some(Ok(l)) = self.bode.lin.get(&i.name) {
                for a in &l.active_limits {
                    if !active.contains(a) {
                        active.push(a.clone());
                    }
                }
            }
        }
        for a in &active {
            it.push(Item::Warn(format!("{a} is at its limit at the operating point: the loop is open there in the linear model.")));
        }
        let f = |v: f64| if v.is_finite() { fmt(v) } else { "—".into() };
        let many = on.len() > 1;
        let mut rows = vec![];
        let mut apart = vec![];
        for i in &on {
            for (k, o) in s.outputs.iter().enumerate().filter(|(_, o)| self.outputs.contains(&o.0)) {
                let pair = if many { format!("{} → {}", i.name, o.0) } else { o.0.clone() };
                let (dc, peak, at, bw) = match self.lin_curve(&i.name, k) {
                    Some((w, g, _)) => {
                        let ip = (0..g.len()).max_by(|a, b| g[*a].total_cmp(&g[*b])).unwrap_or(0);
                        let last = g.len().saturating_sub(1);
                        // an entry whose gain rises far above its low-frequency value (a coupling with G(0) = 0)
                        // has no bandwidth in MATLAB's sense: no "−3 dB" from a notch (review F5)
                        let bw = if g[ip] - g[0] > 20.0 { "—".to_string() } else {
                            w.iter().zip(&g).find(|(_, v)| **v < g[0] - 3.0).map(|(w, _)| f(*w))
                                .unwrap_or_else(|| format!("> {}", f(*w.last().unwrap())))
                        };
                        // still rising at the end of the range: no peak inside it
                        let (peak, at) = if ip == last && last > 0 { (format!("≥ {}", f(g[ip])), format!("> {} (range end)", f(w[ip]))) }
                                         else { (f(g[ip]), f(w[ip])) };
                        (f(g[0]), peak, at, bw)
                    }
                    None => ("—".into(), "—".into(), "—".into(), "—".into()),
                };
                let mut worst = (0.0f64, 0.0f64);
                let pts = self.measured(&i.name, k);
                if let Some(Ok(l)) = self.bode.lin.get(&i.name) {
                    for (w, g, ph) in &pts {
                        let e = l.freq(*w)[k];
                        worst.0 = worst.0.max((db(*g) - db(e.norm())).abs());
                        worst.1 = worst.1.max((near_deg(*ph, e.arg().to_degrees()) - e.arg().to_degrees()).abs());
                    }
                }
                // a gap only counts where the entry is not tiny (a coupling 40 dB down is noise-like)
                if worst.0 > 0.5 || worst.1 > 5.0 {
                    apart.push(pair.clone());
                }
                let meas = if pts.is_empty() || !matches!(self.bode.lin.get(&i.name), Some(Ok(_))) { "—".into() }
                           else { format!("{:.2} / {:.1}", worst.0, worst.1) };
                rows.push(vec![Cell::from(pair), Cell::from(dc), Cell::from(peak), Cell::from(at), Cell::from(bw), Cell::from(meas)]);
            }
        }
        it.push(Item::Note(format!("Linear curve: |G| at ω = {} rad/s (the lowest), the peak and where it is, the bandwidth \
            (where |G| first drops 3 dB below that; — for an entry that rises from a small low-frequency gain, such as a coupling). Meas − lin: the largest difference of the measured points (dB / degrees).", fmt(self.bode.lo))));
        it.push(num_table(&[if many { "Input → output" } else { "Output" }, "low ω [dB]", "peak [dB]", "at [rad/s]",
                            "−3 dB [rad/s]", "meas − lin [dB / °]"], rows));
        // σ: the gains of G(jω) over all input directions
        let shown = self.shown();
        if many || shown.len() > 1 {
            let (lin, _) = self.sigma();
            if let Some((_, sv)) = lin {
                let (hi, lo) = (sv[0][0], sv[sv.len() - 1][0]);
                if sv.len() > 1 {
                    it.push(Item::P(format!("σ at ω = {} rad/s: largest {} dB, smallest {} dB (condition number {}).",
                        fmt(self.bode.lo), f(hi), f(lo), f(10f64.powf((hi - lo) / 20.0)))));
                    it.push(Item::Note("σ (the singular values of G(jω)): the largest and smallest gain over every mix of the inputs. \
                        Their ratio, the condition number, says how unevenly the model responds to different input directions \
                        (large: hard to control every output independently).".into()));
                } else {
                    it.push(Item::P(format!("σ at ω = {} rad/s: {} dB (one input: σ is the length of the column of gains).", fmt(self.bode.lo), f(hi))));
                }
            }
            let units: std::collections::BTreeSet<&str> = shown.iter().map(|&k| s.outputs[k].2.as_str()).collect();
            if units.len() > 1 {
                it.push(Item::Warn(format!("The outputs have different units ({}): σ mixes them, so it changes when a unit changes \
                    (rad vs deg). Compare σ only between outputs of one unit, or read the array.", units.into_iter().map(|u| if u.is_empty() { "–" } else { u })
                    .collect::<Vec<_>>().join(", "))));
            }
        }
        if !apart.is_empty() {
            it.push(Item::Warn(format!("The measured points leave the linear curve for {}: the amplitude may be too large (nonlinear, \
                limits), the entry may be small (a weak coupling is hard to measure), or at high ω the run's step h shows \
                (the blocks run once a step: a smaller h brings the points closer).", apart.join(", "))));
        }
        let fails: Vec<String> = self.bode.sweeps.iter().flat_map(|sw| sw.points.iter().filter_map(move |p| p.res.as_ref().err()
            .map(|e| format!("{}, ω = {}: {e}", sw.input, fmt(p.w))))).collect();
        if !fails.is_empty() {
            it.push(Item::Warn(format!("Points without a result: {}", fails.join("; "))));
        }
        if let Some((_, l)) = self.lins().first() {
            if !l.saturations.is_empty() {
                it.push(Item::Note(format!("{}: linear inside the output limits (as at the operating point).", l.saturations.join(", "))));
            }
        }
        it.push(Item::Note(MARGINS_IN_JULIA.into()));
        it
    }

    /// The Frequency response page for the whole diagram.
    pub fn freq_page(&mut self, ui: &mut Ui, shared: &mut Shared, deco: &mut dyn FnMut(&mut Ui, Slot), sys: &mut SystemPanel,
                     view: &mut View3D) {
        self.follow(&shared.pick);
        self.enter(1, sys, view);
        self.poll_bode(ui.ctx());
        controls_panel(ui, "resp_controls", |ui| {
            deco(ui, Slot::Header);
            sys.ui(ui, &shared.registry, &mut shared.model);
            shared.pick.picture(ui, PageUse::All);
            ui.separator();
            ui.heading("Sine sweep");
            small_hint(ui, "Each input chosen above becomes a sine about its value at t = 0, one after the other; the other sources \
                            keep their value at t = 0. Keep the amplitude small.");
            egui::Grid::new("bode_inputs").num_columns(2).show(ui, |ui| {
                ui.label("");
                ui.label(RichText::new("amplitude").small());
                ui.end_row();
                for i in self.ins.iter_mut().filter(|i| i.on) {
                    ui.label(i.name.as_str());
                    i.typed[2] |= ui.add(egui::DragValue::new(&mut i.sine).speed(0.01)).changed();
                    ui.end_row();
                }
            });
            ui.add_space(4.0);
            self.bode_controls(ui);
        });
        if std::mem::take(&mut self.bode.stale) {
            self.bode.summary = self.bode_summary();
        }
        // screenshot hook: MUJOCO_LAB_RESPONSE_VIEW=bode runs the sweep once
        if bode_hook() && self.bode.sweeps.is_empty() && self.bode.job.is_none() && self.bode.julia.is_empty() {
            self.ensure_lin();
            self.start_bode();
        }
        let unstable = self.unstable();
        let mut go = false;
        egui::CentralPanel::default().show(ui, |ui| {
            let right = |ui: &mut Ui| {
                ui.horizontal(|ui| {
                    if unstable {
                        run_button_off(ui, "The loop is unstable: a sine has no steady state");
                    } else {
                        go |= run_button(ui, "Run the sweep: each input and frequency is a run of the whole diagram with the sine on that input");
                    }
                    ui.label(RichText::new("〰 Bode plot of the whole diagram").heading().color(pal().heading));
                });
                if let Some(j) = &self.bode.job {
                    let k = j.done.load(Ordering::Relaxed) as usize;
                    ui.horizontal(|ui| {
                        ui.add(egui::ProgressBar::new(k as f32 / j.n.max(1) as f32).desired_width(260.0)
                            .text(format!("{k} of {} runs", j.n)));
                        if ui.button("■ Stop").clicked() {
                            j.cancel.store(true, Ordering::Relaxed);
                        }
                    });
                }
                self.settle_ui(ui);
                if self.bode.sweeps.is_empty() && self.bode.job.is_none() && !unstable && !self.lins().is_empty() {
                    ui.label(RichText::new("The dashed curve is the linearised loop. ▶ Run measures it on the simulation.").color(pal().muted));
                }
                results_box(ui, &self.bode.summary, "resp_bode_summary");
                math_link_row(ui);
                if let Some(msg) = julia_box(ui, &self.bode.julia, self.bode.julia_file.as_deref(), "resp_bode_julia") {
                    shared.status = msg;
                }
            };
            top_split_w(ui, "resp", 0.45, 0.4, |ui, h| view.ui(ui, h, true), right);
            self.bode_plots(ui);
        });
        if go {
            self.start_bode();
        }
    }

    fn bode_plots(&mut self, ui: &mut Ui) {
        let Some(s) = self.setup.clone() else { return };
        let shown = self.shown();
        let on = self.on();
        if shown.is_empty() || on.is_empty() {
            ui.label("Choose an input and an output at the top.");
            return;
        }
        if shown.len() == 1 && on.len() == 1 {
            let h = plot_height(ui, 2);
            for mag in [true, false] {
                self.entry_plot(ui, &s, &on[0].name, shown[0], mag, h, None, true);
                ui.add_space(4.0);
            }
            return;
        }
        // MIMO: the Bode array (or one entry above 3 × 3) beside the σ plot
        let big = shown.len() > ARRAY_MAX || on.len() > ARRAY_MAX;
        ui.horizontal(|ui| {
            if big {
                ui.label(RichText::new(format!("{} × {} array: σ and one entry", shown.len(), on.len())).strong());
                let label = format!("{} → {}", self.bode.entry.1, self.bode.entry.0);
                egui::ComboBox::from_id_salt("resp_entry").selected_text(label).show_ui(ui, |ui| {
                    for i in &on {
                        for &k in &shown {
                            let v = (s.outputs[k].0.clone(), i.name.clone());
                            let t = format!("{} → {}", v.1, v.0);
                            ui.selectable_value(&mut self.bode.entry, v, t);
                        }
                    }
                });
            } else {
                ui.label(RichText::new(format!("Bode array {} × {} (rows: outputs, columns: inputs)", shown.len(), on.len())).strong());
                ui.selectable_value(&mut self.bode.array_phase, false, "|G|");
                ui.selectable_value(&mut self.bode.array_phase, true, "∠G");
            }
        });
        if big && !(on.iter().any(|i| i.name == self.bode.entry.1) && shown.iter().any(|&k| s.outputs[k].0 == self.bode.entry.0)) {
            self.bode.entry = (s.outputs[shown[0]].0.clone(), on[0].name.clone());
        }
        let total = (ui.available_height() - 6.0).max(240.0);
        let narrow = ui.available_width() < 900.0;
        let array = |me: &Self, ui: &mut Ui, w: f32, h: f32| {
            if big {
                let k = s.outputs.iter().position(|o| o.0 == me.bode.entry.0).unwrap_or(shown[0]);
                for mag in [true, false] {
                    me.entry_plot(ui, &s, &me.bode.entry.1, k, mag, h / 2.0 - 6.0, Some(w), true);
                }
            } else {
                let ch = h / shown.len() as f32 - 6.0;
                let cw = w / on.len() as f32 - 6.0;
                for (r, &k) in shown.iter().enumerate() {
                    ui.horizontal(|ui| {
                        for (c, i) in on.iter().enumerate() {
                            ui.vertical(|ui| {
                                me.cell_plot(ui, &s, &i.name, k, (r, c), (r + 1 == shown.len(), c == 0), cw, ch);
                            });
                        }
                    });
                }
            }
        };
        if narrow {
            array(self, ui, ui.available_width(), total * 0.62);
            self.sigma_plot(ui, total * 0.36, None);
        } else {
            let me = &*self;
            side_split(ui, "resp/sigma", 0.6, total, |ui, w| array(me, ui, w, total), |ui, w| me.sigma_plot(ui, total, Some(w)));
        }
    }

    /// One entry's magnitude or phase plot (the linear curve and the measured points).
    #[allow(clippy::too_many_arguments)]
    fn entry_plot(&self, ui: &mut Ui, s: &Setup, input: &str, k: usize, mag: bool, h: f32, w: Option<f32>, legend: bool) {
        let name = &s.outputs[k].0;
        let tag = format!("{input} → {name}");
        let curve = self.lin_curve(input, k);
        let mut p = Plot::new((if mag { "resp_bode_mag" } else { "resp_bode_ph" }, input, k)).height(h)
            .link_axis("resp_bode", [true, false]).link_cursor("resp_bode", [true, false])
            .x_grid_spacer(log_marks).x_axis_formatter(log_fmt);
        if let Some(w) = w {
            p = p.width(w);
        }
        if legend {
            p = p.legend(plot_legend());
        }
        if let Some((_, g, ph)) = &curve {
            p = p.pad_bode(if mag { g } else { ph });
        }
        p = if mag { p.axes_y().y_axis_label("|G| [dB]") } else { p.phase_axis().x_axis_label("ω [rad/s]").y_axis_label("∠G [deg]") };
        p.show(ui, |pu| {
            if let Some((w, g, ph)) = &curve {
                let x: Vec<f64> = w.iter().map(|w| w.log10()).collect();
                pu.line(Line::new(format!("{tag} (linearised loop)"), pts(&x, if mag { g } else { ph }))
                    .color(pal().th).width(1.8).style(LineStyle::dashed_loose()));
            }
            let v = self.points_xy(input, k, mag, curve.as_ref());
            if !v.is_empty() {
                pu.add(Points::new(format!("{tag} (MuJoCo, whole diagram)"), v).color(pal().mj).radius(4.0)
                    .shape(MarkerShape::Circle).filled(true));
            }
        });
    }

    /// The measured points as plot coordinates: log10 ω and |G| [dB] or the phase on the curve's branch.
    fn points_xy(&self, input: &str, k: usize, mag: bool, curve: Option<&(Vec<f64>, Vec<f64>, Vec<f64>)>) -> Vec<[f64; 2]> {
        self.measured(input, k).into_iter().map(|(w, g, ph)| {
            let y = if mag { db(g) } else {
                let near = curve.map(|(ws, _, p)| p[ws.iter().position(|x| *x >= w).unwrap_or(ws.len() - 1)]).unwrap_or(0.0);
                near_deg(ph, near)
            };
            [w.log10(), y]
        }).collect()
    }

    /// One cell of the Bode array.
    #[allow(clippy::too_many_arguments)]
    fn cell_plot(&self, ui: &mut Ui, s: &Setup, input: &str, k: usize, rc: (usize, usize), edge: (bool, bool), w: f32, h: f32) {
        let (name, _, unit, _) = &s.outputs[k];
        let mag = !self.bode.array_phase;
        let curve = self.lin_curve(input, k);
        let mut p = Plot::new(("resp_cell", rc.0, rc.1)).height(h).width(w)
            .link_axis("resp_bode", [true, false]).link_cursor("resp_bode", [true, false])
            .x_grid_spacer(log_marks).x_axis_formatter(log_fmt);
        if let Some((_, g, ph)) = &curve {
            p = p.pad_bode(if mag { g } else { ph });
        }
        p = if mag { p.axes_y() } else { p.phase_axis() };
        if edge.1 {
            let u = if unit.is_empty() { String::new() } else { format!(" [{unit}]") };
            p = p.y_axis_label(y_name(name, &format!("{u} · {}", if mag { "dB" } else { "deg" }), h));
        }
        p = p.x_axis_label(if edge.0 { format!("ω [rad/s] · from {input}") } else if rc.0 == 0 { format!("from {input}") } else { String::new() });
        p.show(ui, |pu| {
            if let Some((ws, g, ph)) = &curve {
                let x: Vec<f64> = ws.iter().map(|w| w.log10()).collect();
                pu.line(Line::new(format!("{input} → {name} (linearised loop)"), pts(&x, if mag { g } else { ph }))
                    .color(pal().th).width(1.6).style(LineStyle::dashed_loose()));
            }
            pu.add(Points::new(format!("{input} → {name} (MuJoCo)"), self.points_xy(input, k, mag, curve.as_ref()))
                .color(pal().mj).radius(3.0).shape(MarkerShape::Circle).filled(true));
        });
    }

    /// The σ plot: the singular values of G(jω) (linear curves and measured points).
    fn sigma_plot(&self, ui: &mut Ui, h: f32, w: Option<f32>) {
        let (lin, meas) = self.sigma();
        let mut p = Plot::new("resp_sigma").height(h).legend(plot_legend()).link_axis("resp_bode", [true, false])
            .link_cursor("resp_bode", [true, false]).x_grid_spacer(log_marks).x_axis_formatter(log_fmt)
            .axes_y().x_axis_label("ω [rad/s]").y_axis_label("σ(G(jω)) [dB]");
        if let Some(w) = w {
            p = p.width(w);
        }
        if let Some((_, sv)) = &lin {
            p = p.pad_bode(&sv.concat());
        }
        p.show(ui, |pu| {
            if let Some((ws, sv)) = &lin {
                let x: Vec<f64> = ws.iter().map(|w| w.log10()).collect();
                for (k, s) in sv.iter().enumerate() {
                    let label = if k == 0 { "σmax (linearised)".to_string() } else if k + 1 == sv.len() { "σmin (linearised)".to_string() }
                                else { format!("σ{} (linearised)", k + 1) };
                    pu.line(Line::new(label, pts(&x, s)).color(pal().runs[k % 8]).width(1.8).style(LineStyle::dashed_loose()));
                }
            }
            let nk = meas.first().map(|m| m.1.len()).unwrap_or(0);
            for k in 0..nk {
                let v: Vec<[f64; 2]> = meas.iter().filter_map(|(w, s)| s.get(k).map(|y| [w.log10(), *y])).collect();
                pu.add(Points::new(if k == 0 { "σ (MuJoCo, measured)" } else { "" }, v).color(pal().runs[k % 8]).radius(3.5)
                    .shape(MarkerShape::Circle).filled(true));
            }
        });
    }

    /// Write the sweep's Julia files and commands next to the Julia scripts.
    fn write_bode_julia(&mut self, files: Vec<(String, Option<String>)>) {
        let Some(s) = &self.setup else { return };
        let fail = |me: &mut Self| {
            me.bode.julia = "# (the Julia files of this sweep could not be written)".into();
            me.bode.julia_file = None;
        };
        let dir = super::tab_julia::script_folder();
        let xml = format!("{}_bode.xml", s.name);
        let Some(xml_text) = s.flat.physics(&s.name).ok().map(|p| p.xml) else { return fail(self) };
        let mut ok = std::fs::create_dir_all(&dir).is_ok() && std::fs::write(dir.join(&xml), xml_text).is_ok();
        let mut ctrls = vec![];
        for (k, (inp, c)) in files.iter().enumerate() {
            let f = format!("{}_bode_controller_{}.jl", s.name, k + 1);
            ok &= c.as_ref().is_some_and(|c| std::fs::write(dir.join(&f), c).is_ok());
            ctrls.push((inp.clone(), f));
        }
        if !ok {
            return fail(self);
        }
        let shown = self.shown();
        let names: Vec<String> = shown.iter().map(|&k| s.outputs[k].1.clone()).collect();
        let amps: Vec<f64> = self.bode.sweeps.iter().map(|sw| sw.amp).collect();
        let mut j = format!("# Bode of the KinetusLab diagram \"{}\" (Analysis ▸ Response ▸ Whole diagram ▸ Bode)\n", s.name);
        j += "# Each controller file is the diagram's signal blocks with one source replaced by a sine about its value\n";
        j += "# at t = 0 (frequency SINE_HZ[], set below) and the other sources held at their values at t = 0.\n";
        j += "using KinetusLab, LinearAlgebra\n";
        j += &format!("dir = raw{}\n", jstr(&dir.display().to_string()));
        j += &format!("m = load_model(joinpath(dir, {}))\np = Plant(m)\nh = m.timestep\n", jstr(&xml));
        j += "const SINE_HZ = Ref(1.0)\n";
        j += &format!("inputs = [{}]\n", ctrls.iter().map(|(i, _)| jstr(i)).collect::<Vec<_>>().join(", "));
        j += &format!("makes = [include(joinpath(dir, f)) for f in [{}]]\n", ctrls.iter().map(|(_, f)| jstr(f)).collect::<Vec<_>>().join(", "));
        j += &format!("amps = [{}]   # the sine amplitude of each input\n", amps.iter().map(|a| format!("{a:?}")).collect::<Vec<_>>().join(", "));
        j += &format!("names = [{}]   # the Scope signals (outputs)\n", names.iter().map(|n| jstr(n)).collect::<Vec<_>>().join(", "));
        j += &format!("settle = {:?}\n", self.bode.settle);
        j += &format!("ws = exp10.(range(log10({:?}), log10({:?}), length = {}))   # [rad/s]\n", self.bode.lo, self.bode.hi, self.bode.n);
        j += "\n# one run per input and frequency: settle, then fit a sine over 4 periods (y ≈ a sin ωt + b cos ωt + c + d t)\n";
        j += "function point(make, amp, w)\n";
        j += "    SINE_HZ[] = w / 2pi\n";
        j += "    ctrl, qpos0, qvel0 = make(p, h)\n";
        j += "    T0 = max(settle, 2 * 2pi / w); T = T0 + 4 * 2pi / w\n";
        j += "    rec = Vector{Float64}[]\n";
        j += "    r = simulate(p, ctrl; T = T, Ts = h, qpos = qpos0, qvel = qvel0, record = (t, y, u) -> push!(rec, copy(ctrl.probes)))\n";
        j += "    t = r.t[1:length(rec)]; S = permutedims(reduce(hcat, rec)); k = findfirst(>=(T0), t)\n";
        j += "    tt = t[k:end]; X = [sin.(w .* tt) cos.(w .* tt) ones(length(tt)) tt .- tt[1]]\n";
        j += "    map(names) do n\n";
        j += "        c = X \\ S[k:end, findfirst(==(n), ctrl.probe_names)]\n";
        j += "        complex(c[1], c[2]) / amp   # G(jω): gain abs, phase angle (y ≈ |G| amp sin(ωt + ∠G))\n";
        j += "    end\n";
        j += "end\n";
        j += "Gm = [[point(makes[c], amps[c], w) for c in eachindex(inputs)] for w in ws]   # Gm[i][input][output]\n";
        j += "Gmat(i) = [Gm[i][c][r] for r in eachindex(names), c in eachindex(inputs)]   # the measured G(jω) matrix\n";
        j += "for (i, w) in enumerate(ws)\n";
        j += "    G = Gmat(i)\n";
        j += "    println(\"ω = \", round(w, sigdigits = 4), \" rad/s: |G| [dB] = \", round.(20log10.(abs.(G)), digits = 2), \"   σ [dB] = \", round.(20log10.(svdvals(G)), digits = 2))\n";
        j += "end\n";
        let lins = self.lins();
        let has_lin = lins.len() == files.len() && lins.first().is_some_and(|(_, l)| l.a.nrows() <= 24);
        if has_lin {
            let l0 = lins[0].1;
            let n = l0.a.nrows();
            let row = |m: &crate::linalg::Mat, i: usize| (0..m.ncols()).map(|c| format!("{:?}", m[(i, c)])).collect::<Vec<_>>().join(" ");
            j += "\n# the linearised loop (KinetusLab's): ẋ = A x + B r, y = C x + D r (states: MuJoCo's q, q̇, act, then the blocks')\n";
            j += &format!("A = [{}]\n", (0..n).map(|i| row(&l0.a, i)).collect::<Vec<_>>().join(";\n     "));
            j += &format!("B = [{}]   # a column per input\n", (0..n).map(|i| lins.iter().map(|(_, l)| format!("{:?}", l.b[(i, 0)]))
                .collect::<Vec<_>>().join(" ")).collect::<Vec<_>>().join(";\n     "));
            j += &format!("C = [{}]\n", shown.iter().map(|&k| row(&l0.c, k)).collect::<Vec<_>>().join(";\n     "));
            j += &format!("D = [{}]\n", shown.iter().map(|&k| lins.iter().map(|(_, l)| format!("{:?}", l.d[k])).collect::<Vec<_>>().join(" "))
                .collect::<Vec<_>>().join(";\n     "));
            j += "G(w) = C * ((im * w * I - A) \\ B) + D   # rows: outputs, columns: inputs\n";
            j += "println(\"poles: \", round.(eigvals(A), digits = 3))\n";
        }
        j += "\nusing GLMakie\nset_theme!(theme_latexfonts())\n";
        if has_lin {
            j += "unwrapd(a) = (b = copy(a); for k in 2:length(b); b[k] -= 360 * round((b[k] - b[k-1]) / 360); end; b)\n";
            j += "wl = exp10.(range(log10(ws[1]), log10(ws[end]), length = 300))\n";
        }
        j += "fig = Figure()\n";
        j += "for r in eachindex(names), c in eachindex(inputs)   # the Bode array (magnitude): rows outputs, columns inputs\n";
        j += "    ax = Axis(fig[r, c], xscale = log10, xlabel = \"ω [rad/s]\", ylabel = \"$(names[r]) [dB]\", title = r == 1 ? \"from $(inputs[c])\" : \"\")\n";
        j += "    scatter!(ax, ws, [20log10(abs(Gm[i][c][r])) for i in eachindex(ws)])\n";
        if has_lin {
            j += "    lines!(ax, wl, [20log10(abs(G(w)[r, c])) for w in wl], linestyle = :dash)\n";
        }
        j += "end\n";
        j += "if length(names) * length(inputs) > 1   # the σ plot\n";
        j += "    ax = Axis(fig[:, length(inputs) + 1], xscale = log10, xlabel = \"ω [rad/s]\", ylabel = \"σ [dB]\")\n";
        j += "    S = reduce(hcat, [20log10.(svdvals(Gmat(i))) for i in eachindex(ws)])\n";
        j += "    for k in axes(S, 1); scatter!(ax, ws, S[k, :]); end\n";
        if has_lin {
            j += "    SL = reduce(hcat, [20log10.(svdvals(G(w))) for w in wl])\n";
            j += "    for k in axes(SL, 1); lines!(ax, wl, SL[k, :], linestyle = :dash); end\n";
        }
        j += "end\ndisplay(fig)\n";
        let file = dir.join(format!("{}_bode.jl", s.name));
        self.bode.julia_file = std::fs::write(&file, &j).is_ok().then_some(file);
        self.bode.julia = j;
    }
}

/// The folded *⨍ Julia commands* box (user, 2026-12-14: each analysis shows the Julia commands).
/// The pointer for what these pages do not draw (U1): loop margins, Nyquist and root locus.
pub const MARGINS_IN_JULIA: &str = "Loop margins, Nyquist and root locus of a loop L(s) = C(s)G(s): in Julia, \
    marginplot(L), nyquistplot(L), rlocusplot(L) (ControlSystemsBase).";

/// `file`: the commands saved as a file, for *Open in Julia Editor*. Returns a status message.
pub fn julia_box(ui: &mut Ui, code: &str, file: Option<&std::path::Path>, salt: &str) -> Option<String> {
    if code.is_empty() {
        return None;
    }
    let mut msg = None;
    let open = std::env::var_os("MUJOCO_LAB_JULIA_BOX").is_some().then_some(true);
    egui::CollapsingHeader::new(RichText::new("⨍ Julia commands").strong()).id_salt(salt).default_open(false)
        .open(open)
        .show(ui, |ui| {
            ui.horizontal_wrapped(|ui| {
                small_hint(ui, "The same in Julia (KinetusLab.jl and ControlSystemsBase), with this page's numbers:");
                if ui.button("📋 Copy").on_hover_text("Copy the code; paste it into Julia Editor and run it").clicked() {
                    ui.ctx().copy_text(code.to_string());
                }
                if let Some(f) = file {
                    if ui.button("Open in Julia Editor").on_hover_text(f.display().to_string()).clicked() {
                        msg = Some(super::launch_ide(Some(f)));
                    }
                }
            });
            egui::ScrollArea::both().id_salt((salt, "code")).max_height(260.0).show(ui, |ui| {
                egui::Frame::new().fill(ui.visuals().extreme_bg_color).corner_radius(4.0).inner_margin(6).show(ui, |ui| {
                    ui.add(egui::Label::new(super::jl_syntax::highlight(code, 12.5)).wrap_mode(egui::TextWrapMode::Extend));
                });
            });
        });
    msg
}

/// A Julia string literal.
fn jstr(s: &str) -> String {
    format!("{s:?}")
}

fn logspace(lo: f64, hi: f64, n: usize) -> Vec<f64> {
    let (a, b) = (lo.log10(), hi.log10());
    (0..n).map(|i| 10f64.powf(a + (b - a) * i as f64 / (n.max(2) - 1) as f64)).collect()
}

fn db(g: f64) -> f64 {
    20.0 * g.max(1e-300).log10()
}

/// 1, 2 or 5 × a power of ten, at or below (`up` false) or at or above `x`.
fn round125(x: f64, up: bool) -> f64 {
    let base = 10f64.powf(x.log10().floor());
    let c = [1.0, 2.0, 5.0, 10.0];
    if up { c.iter().map(|c| c * base).find(|v| *v >= x * (1.0 - 1e-9)).unwrap_or(10.0 * base) }
    else { c.iter().rev().map(|c| c * base).find(|v| *v <= x * (1.0 + 1e-9)).unwrap_or(base) }
}

/// A phase [deg] moved by whole turns to lie within 180° of `near`.
fn near_deg(ph: f64, near: f64) -> f64 {
    ph - 360.0 * ((ph - near) / 360.0).round()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scape::{BKind, Diagram, PortRef, Wire};

    /// Step → `outs` lags → Scope.
    fn model(outs: usize) -> Diagram {
        let mut d = Diagram { stop_time: 1.0, ..Default::default() };
        let r = d.add_named("Ref", BKind::Step { t0: 0.1, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
        let sc = d.add_named("Scope", BKind::Scope { n: outs as u8 }, [400.0, 0.0]);
        for k in 0..outs {
            let g = d.add_named(&format!("Lag{k}"), BKind::TransferFcn { num: vec![1.0], den: vec![0.2, 1.0 + k as f64] }, [200.0, 100.0 * k as f32]);
            d.wires.push(Wire::new(PortRef::new(r, "y"), PortRef::new(g, "u")));
            d.wires.push(Wire::new(PortRef::new(g, "y"), PortRef::new(sc, &format!("in{}", k + 1))));
        }
        d
    }

    /// The page after the diagram changed to `d`.
    fn show(r: &mut DiagramResponse, pick: &mut Pick, reg: &mut Registry, model: &mut SharedModel, d: &Diagram) {
        reg.live = Some(("m".into(), String::new()));
        reg.live_diagram = Some(d.clone());
        reg.live_diagram_version += 1;
        model.sel = SysSel::Builder;
        pick.follow(reg, model);
        r.follow(pick);
        // (on a busy computer the operating point comes later)
        while r.search.is_some() {
            std::thread::sleep(std::time::Duration::from_millis(5));
            r.follow(pick);
        }
    }

    /// A search for the operating point that runs out of time: no linear curve, and the page says why;
    /// *Try again* finds it, and the step comes after the diagram has settled.
    #[test]
    fn no_linear_curve_without_the_operating_point() {
        use crate::scape::Settle;
        let mut d = model(1);
        let r0 = d.by_name("Ref").unwrap().id;
        d.block_mut(r0).unwrap().kind = BKind::Step { t0: 0.1, y0: 1.0, y1: 2.0 };
        let (mut reg, mut m) = (Registry::new(std::env::temp_dir()), SharedModel::new());
        let mut r = DiagramResponse::new();
        let mut pick = Pick::default();
        show(&mut r, &mut pick, &mut reg, &mut m, &d);
        let Some(Settle::Settled { t, .. }) = r.setup.as_ref().unwrap().settle.clone() else { panic!("settles at y = 1") };
        let t0 = r.ins[0].t0;
        assert!(t0 >= t && r.duration >= d.stop_time + t, "the step at {t0} s, settled at {t} s");
        r.ensure_lin();
        assert!(r.lin_curve("Ref", 0).is_some());
        // the same diagram, out of time
        r.ins.clear();
        r.seen = u64::MAX;
        r.follow(&pick);
        r.search = None;
        r.ins[0].t0 = 0.1;
        r.settled(Settle::TimeOut { t: 0.4, max_t: 10.0 });
        r.ensure_lin();
        assert!(r.lin_curve("Ref", 0).is_none() && r.ins[0].t0 == 0.1);
        for s in [r.timed_out().into_iter().collect(), r.bode_summary()] {
            assert!(s.iter().any(|i| matches!(i, Item::Bad(t) if t.contains("not found in time"))));
        }
        r.find_settle(crate::scape::SETTLE_LIMIT);
        r.ensure_lin();
        assert!(r.lin_curve("Ref", 0).is_some() && r.ins[0].t0 == t0 && r.timed_out().is_none());
    }

    /// A changed diagram: what was typed on the page stays, the rest follows the diagram; the text says when a
    /// step comes too early, and the Julia text names the outputs shown.
    #[test]
    fn the_step_follows_the_diagram() {
        let mut d = model(2);
        let (mut reg, mut m) = (Registry::new(std::env::temp_dir()), SharedModel::new());
        let (mut r, mut pick) = (DiagramResponse::new(), Pick::default());
        show(&mut r, &mut pick, &mut reg, &mut m, &d);
        assert_eq!((r.ins[0].amp, r.ins[0].t0, r.duration), (1.0, 0.1, 1.0), "at rest at t = 0");
        // now it starts away from its rest: the step moves behind that
        let r0 = d.by_name("Ref").unwrap().id;
        d.block_mut(r0).unwrap().kind = BKind::Step { t0: 0.1, y0: 1.0, y1: 3.0 };
        show(&mut r, &mut pick, &mut reg, &mut m, &d);
        let crate::scape::Settle::Settled { t, .. } = r.setup.as_ref().unwrap().settle.clone().unwrap() else { panic!() };
        assert!(r.ins[0].amp == 2.0 && r.ins[0].t0 >= t && r.duration > r.ins[0].t0, "{} {}", r.ins[0].t0, r.duration);
        let text = |r: &DiagramResponse| r.summary_items().iter().map(|i| match i { Item::P(s) | Item::Warn(s) => s.clone(), _ => String::new() }).collect::<String>();
        let run = |r: &mut DiagramResponse| {
            r.start();
            let rx = r.job.take().unwrap().rx;
            r.res = rx.recv().unwrap().into_iter().map(|x| x.unwrap().0).collect();
        };
        run(&mut r);
        assert!(text(&r).contains("after the diagram settled") && !text(&r).contains("not at rest when"), "{}", text(&r));
        // typed on the page: it stays, and the text warns
        (r.ins[0].t0, r.ins[0].typed) = (0.2, [false, true, false]);
        (r.duration, r.typed_duration) = (7.0, true);
        run(&mut r);
        assert!(!text(&r).contains("after the diagram settled") && text(&r).contains("not at rest when the step comes (Ref)"), "{}", text(&r));
        d.blocks.iter_mut().find(|b| b.name == "Lag0").unwrap().kind = BKind::TransferFcn { num: vec![2.0], den: vec![0.2, 1.0] };
        show(&mut r, &mut pick, &mut reg, &mut m, &d);
        assert_eq!((r.ins[0].t0, r.duration), (0.2, 7.0));
        // a moved block changes nothing
        r.bode.sweeps = vec![Sweep { input: "Ref".into(), amp: 1.0, points: vec![] }];
        d.block_mut(r0).unwrap().pos = [-50.0, 30.0];
        show(&mut r, &mut pick, &mut reg, &mut m, &d);
        assert_eq!((r.bode.sweeps.len(), r.duration), (1, 7.0));
        r.bode.sweeps.clear();
        // another stop time: the page takes it
        d.stop_time = 2.0;
        show(&mut r, &mut pick, &mut reg, &mut m, &d);
        assert!(r.duration >= 2.0 && r.duration < 7.0, "{}", r.duration);
    }

    /// Adding a Scope signal after a sweep, and ticking no input at all: no crash (A8, A9).
    #[test]
    fn bode_after_a_change_of_the_diagram() {
        let mut reg = Registry::new(std::env::temp_dir());
        let mut model_ = SharedModel::new();
        let mut r = DiagramResponse::new();
        let mut pick = Pick::default();
        show(&mut r, &mut pick, &mut reg, &mut model_, &model(1));
        r.ensure_lin();
        (r.bode.n, r.bode.settle) = (3, 1.0);
        r.start_bode();
        let sw = r.bode.job.as_ref().unwrap().rx.recv().unwrap();
        r.bode.job = None;
        r.bode.sweeps = sw;
        assert_eq!(r.bode.sweeps[0].points.len(), 3);
        r.start_bode();
        let cancel = r.bode.job.as_ref().unwrap().cancel.clone();
        show(&mut r, &mut pick, &mut reg, &mut model_, &model(2));
        assert!(r.bode.sweeps.is_empty() && r.bode.job.is_none() && cancel.load(Ordering::Relaxed), "the points were the old diagram's");
        r.ensure_lin();
        pick.outs = r.setup.as_ref().unwrap().outputs.iter().map(|o| o.0.clone()).collect();
        r.follow(&pick);
        assert_eq!(r.shown().len(), 2);
        assert!(!r.bode_summary().is_empty());
        pick.ins.clear();
        r.follow(&pick);
        assert!(r.on().is_empty());
        let (lin, meas) = r.sigma();
        assert!(lin.is_none() && meas.is_empty());
        r.bode_summary();
    }

    /// CSV of the frequency response: the linearised curve before a sweep, the measured points after it
    /// (a first-order lag: −3 dB and −45° at ω = 5 rad/s).
    #[test]
    fn bode_as_csv() {
        let (mut reg, mut m, mut pick) = (Registry::new(std::env::temp_dir()), SharedModel::new(), Pick::default());
        let mut r = DiagramResponse::new();
        assert!(r.csv_bode().1.is_empty() && r.csv_time().1.is_empty());
        show(&mut r, &mut pick, &mut reg, &mut m, &model(1));
        r.ensure_lin();
        let at = |c: &[(String, Vec<f64>)]| {
            let k = (0..c[0].1.len()).min_by(|a, b| (c[0].1[*a] - 5.0).abs().total_cmp(&(c[0].1[*b] - 5.0).abs())).unwrap();
            (c[0].1[k], c[1].1[k], c[2].1[k])
        };
        let want = |w: f64| (-10.0 * (1.0 + (w / 5.0) * (w / 5.0)).log10(), -(w / 5.0).atan().to_degrees());
        let (_, c) = r.csv_bode();
        assert!(c.len() == 3 && c[0].0 == "omega_rad_s" && c[1].0.starts_with("gain_dB_linear[Ref -> ") && c[2].0.starts_with("phase_deg_linear"));
        let (w, g, p) = at(&c);
        assert!((g - want(w).0).abs() < 1e-3 && (p - want(w).1).abs() < 1e-3, "{w}: {g} dB, {p} deg");
        (r.bode.lo, r.bode.hi, r.bode.n, r.bode.settle) = (1.0, 25.0, 3, 2.0);
        r.start_bode();
        let sw = r.bode.job.as_ref().unwrap().rx.recv().unwrap();
        r.bode.job = None;
        r.bode.sweeps = sw;
        let (_, c) = r.csv_bode();
        assert!(c[0].1.len() == 3 && c[1].0.starts_with("gain_dB_measured"));
        let (w, g, p) = at(&c);
        assert!((w - 5.0).abs() < 1e-9 && (g - want(w).0).abs() < 0.05 && (p - want(w).1).abs() < 1.0, "{w}: {g} dB, {p} deg");
    }

    /// A signal that depends on the input directly jumps with the step: the value before the step is the one
    /// before the jump, also for a step at t = 0. (0.4s + 1)/(0.2s + 1) from 0: y jumps to 2 and goes to 1.
    #[test]
    fn the_value_before_a_step_that_jumps() {
        let mut d = model(1);
        let g = d.by_name("Lag0").unwrap().id;
        d.block_mut(g).unwrap().kind = BKind::TransferFcn { num: vec![0.4, 1.0], den: vec![0.2, 1.0] };
        d.stop_time = 3.0;
        let (mut reg, mut m, mut pick) = (Registry::new(std::env::temp_dir()), SharedModel::new(), Pick::default());
        let mut r = DiagramResponse::new();
        show(&mut r, &mut pick, &mut reg, &mut m, &d);
        for t0 in [0.0, 0.5] {
            r.ins[0].amp = 1.0;
            r.ins[0].t0 = t0;
            r.start();
            r.res = r.job.take().unwrap().rx.recv().unwrap().into_iter().map(|x| x.unwrap().0).collect();
            let k = r.res[0].traces.iter().position(|t| t.0 == r.outputs[0]).unwrap();
            let y = &r.res[0].traces[k].2;
            let i0 = r.res[0].t.iter().position(|&t| t >= t0 - 1e-12).unwrap();
            assert!((y[i0] - 2.0).abs() < 0.02, "it jumps at once: {}", y[i0]);
            assert!(r.res[0].before[k].abs() < 1e-12, "t0 = {t0}: {}", r.res[0].before[k]);
            let me = core::step_metrics(&r.res[0].t, y, Some(r.res[0].before[k]), None, t0);
            assert!((me.overshoot_pct.unwrap() - 100.0).abs() < 2.0 && me.rise_time == Some(0.0));
            // 2 % of the change: e^(-t/0.2) = 0.02
            assert!((me.settling_time.unwrap() - 0.2 * 50f64.ln()).abs() < 0.01, "{:?}", me.settling_time);
            assert!(!r.summary_items().is_empty());
        }
    }

    /// KinetusLab's last ▶ Run behind the step response: the same experiment gives the same curve and says so;
    /// another gain, another source that moves, and another time of the step are named.
    #[test]
    fn the_last_run_beside_the_response() {
        use super::super::last_run::By;
        let mut d = model(1);
        d.stop_time = 2.0;
        let (mut reg, mut m, mut pick) = (Registry::new(std::env::temp_dir()), SharedModel::new(), Pick::default());
        let mut r = DiagramResponse::new();
        show(&mut r, &mut pick, &mut reg, &mut m, &d);
        let run_page = |r: &mut DiagramResponse| {
            r.start();
            r.res = r.job.take().unwrap().rx.recv().unwrap().into_iter().map(|x| x.unwrap().0).collect();
            r.done_no += 1;
        };
        let ran = |d: &Diagram| {
            let out = d.simulate("m").unwrap();
            LastRun::new("run 1", &out, &super::super::tab_scape::normalized(d), By::KinetusLab).unwrap()
        };
        run_page(&mut r);
        let run = ran(&d);
        r.compare(&pick, Some(&run), 1);
        assert!(r.cmp.why.is_empty() && r.cmp.missing.is_empty(), "{:?}", r.cmp.why);
        assert!(r.cmp.gap.unwrap() < 1e-9, "the same experiment: {:?}", r.cmp.gap);
        assert!(r.cmp.lines(&run)[0].contains("the same curve: the same model and the same input"));
        // the step comes later here: 1 - e^(-t/0.2) apart, up to 1 - e^(-0.5/0.2) = 91.8 %
        r.ins[0].t0 = 0.6;
        run_page(&mut r);
        r.compare(&pick, Some(&run), 1);
        assert_eq!(r.cmp.why, ["Input: in ▶ Run, Ref steps from 0 to 1 at t = 0.1 s; here it steps from 0 to 1 at t = 0.6 s."]);
        assert!((r.cmp.gap.unwrap() - 0.918).abs() < 0.01, "{:?}", r.cmp.gap);
        // the model of the run had another time constant, and a second source that moved
        r.ins[0].t0 = 0.1;
        run_page(&mut r);
        let mut old = d.clone();
        let g = old.by_name("Lag0").unwrap().id;
        old.block_mut(g).unwrap().kind = BKind::Gain { k: 3.0 };
        let mut other = ran(&old);
        r.compare(&pick, Some(&other), 2);
        assert!(r.cmp.why == ["Blocks or wires were changed after that run."] && r.cmp.gap.unwrap() > 1.0, "{:?} {:?}", r.cmp.why, r.cmp.gap);
        let mut two = d.clone();
        two.add_named("Wind", BKind::Sine { amp: 1.0, freq: 1.0, phase: 0.0, bias: 0.0 }, [0.0, 300.0]);
        show(&mut r, &mut pick, &mut reg, &mut m, &two);
        run_page(&mut r);
        other = ran(&two);
        r.compare(&pick, Some(&other), 3);
        assert_eq!(r.cmp.why, ["Wind moved in ▶ Run; here it keeps its value at t = 0."]);
        assert!(r.cmp.gap.unwrap() < 1e-9 && r.cmp.lines(&other).len() == 1, "Wind acts on nothing: the same curve");
        // the page's step is longer than the run
        two.stop_time = 1.0;
        other = ran(&two);
        r.compare(&pick, Some(&other), 4);
        assert_eq!(r.cmp.why.last().unwrap(), "That run ended at t = 1 s.");
        // an output that was on no Scope
        two.blocks.retain(|b| b.name != "Scope");
        let s = two.add_named("Scope", BKind::Scope { n: 1 }, [400.0, 0.0]);
        two.wires.retain(|w| w.b.port != "in1");
        two.wires.push(Wire::new(PortRef::new(two.by_name("Ref").unwrap().id, "y"), PortRef::new(s, "in1")));
        other = ran(&two);
        r.compare(&pick, Some(&other), 5);
        assert!(r.cmp.missing == ["Lag0"] && r.cmp.gap.is_none() && r.cmp.lines(&other)[0].contains("did not record Lag0"));
        // no run
        r.compare(&pick, None, 6);
        assert!(r.cmp.why.is_empty() && r.cmp.gap.is_none());
    }

    /// Gains only: no states, a flat response (A2).
    #[test]
    fn a_model_without_states_has_a_response() {
        let mut d = Diagram { stop_time: 1.0, ..Default::default() };
        let r = d.add_named("R", BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
        let g = d.add_named("K", BKind::Gain { k: 3.0 }, [1.0, 0.0]);
        let s = d.add_named("Sc", BKind::Scope { n: 1 }, [2.0, 0.0]);
        d.wires.push(Wire::new(PortRef::new(r, "y"), PortRef::new(g, "u")));
        d.wires.push(Wire::new(PortRef::new(g, "y"), PortRef::new(s, "in1")));
        let l = d.linear_loop("m", r, &d.scope_signals().into_iter().map(|x| x.0).collect::<Vec<_>>()).unwrap();
        assert_eq!(l.a.nrows(), 0);
        assert!((l.freq(10.0)[0].norm() - 3.0).abs() < 1e-6 && l.poles().is_empty());
        let mut reg = Registry::new(std::env::temp_dir());
        let mut p = DiagramResponse::new();
        show(&mut p, &mut Pick::default(), &mut reg, &mut SharedModel::new(), &d);
        p.ensure_lin();
        p.bode_summary();
        let (_, g, ph) = p.lin_curve("R", 0).unwrap();
        assert!(g.iter().all(|v| (v - 20.0 * 3f64.log10()).abs() < 1e-4) && ph.iter().all(|v| v.abs() < 1e-6));
    }
}
