//! Tab 2 — stepped-sine frequency response measured on the MuJoCo model (background thread).

use std::f64::consts::PI;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::mpsc::{Receiver, TryRecvError};
use std::sync::{Arc, mpsc};
use std::time::Instant;

use eframe::egui::{self, Ui};
use egui_plot::{Line, LineStyle, MarkerShape, Plot, Points};

use super::Shared;
use super::common::*;
use super::tex;
use super::view3d::View3D;
use crate::core::{self, FreqPoint, Plant, fmt};
use crate::linalg;

struct Job {
    rx: Receiver<FreqPoint>,
    cancel: Arc<AtomicBool>,
    total: usize,
    started: Instant,
}

struct Curve {
    w: Vec<f64>,
    db: Vec<f64>,
    ph: Vec<f64>,
    num: Vec<f64>,
    den: Vec<f64>,
    src: &'static str,
}

pub struct FreqTab {
    pub(super) sys: SystemPanel,
    io: IoSelect,
    amp: f64,
    auto_range: bool,
    w_lo: f64,
    w_hi: f64,
    npts: usize,
    settle_cycles: f64,
    meas_cycles: f64,
    auto_settle: bool,
    settle_time: f64,
    use_analytical: bool,
    points: Vec<FreqPoint>,
    phases: Vec<f64>,
    selected: Option<usize>,
    job: Option<Job>,
    curve: Option<Curve>,
    refusal: Option<String>,
    view: View3D,
    seen_gen: u64,
    sys_name: String,
    elapsed: Option<f64>,
    x0: Vec<f64>,
    rest_note: Option<Item>,
    /// the sweep stopped because a point's run diverged
    diverged_note: Option<Item>,
    /// choose the amplitude once the sweep range is known (a new system)
    amp_pending: bool,
    /// the driven joint's Coulomb friction on the input side, and its unit (F177)
    friction: Option<(f64, &'static str)>,
    /// the whole diagram was shown in the last frame
    whole: bool,
    /// what to do about an unstable plant (depends on the diagram)
    unstable_hint: &'static str,
}

fn round125(x: f64, up: bool) -> f64 {
    let e = x.log10().floor();
    let base = 10f64.powf(e);
    let cands = [1.0, 2.0, 5.0, 10.0];
    if up {
        cands.iter().map(|c| c * base).find(|v| *v >= x * (1.0 - 1e-9)).unwrap_or(10.0 * base)
    } else {
        cands.iter().rev().map(|c| c * base).find(|v| *v <= x * (1.0 + 1e-9)).unwrap_or(base)
    }
}

fn logspace(lo: f64, hi: f64, n: usize) -> Vec<f64> {
    let (a, b) = (lo.log10(), hi.log10());
    (0..n).map(|i| 10f64.powf(a + (b - a) * i as f64 / (n.max(2) - 1) as f64)).collect()
}

fn db(g: f64) -> f64 {
    20.0 * g.max(1e-300).log10()
}

impl FreqTab {
    pub fn new() -> Self {
        FreqTab {
            sys: SystemPanel::new("freq", "msd"),
            io: IoSelect::default(),
            amp: 1.0,
            auto_range: true,
            w_lo: 0.5,
            w_hi: 100.0,
            npts: 25,
            settle_cycles: 2.0,
            meas_cycles: 4.0,
            auto_settle: true,
            settle_time: 5.0,
            use_analytical: true,
            points: vec![],
            phases: vec![],
            selected: None,
            job: None,
            curve: None,
            refusal: None,
            view: View3D::new("freq3d"),
            seen_gen: 0,
            sys_name: String::new(),
            elapsed: None,
            x0: vec![],
            rest_note: None,
            diverged_note: None,
            amp_pending: false,
            friction: None,
            whole: false,
            unstable_hint: "",
        }
    }

    pub fn csv(&self) -> (String, Vec<(String, Vec<f64>)>) {
        let col = |f: &dyn Fn(&FreqPoint) -> f64| self.points.iter().map(f).collect::<Vec<_>>();
        if self.points.is_empty() {
            return ("bode.csv".into(), vec![]);
        }
        ("bode.csv".into(), vec![
            ("omega_rad_s".into(), col(&|p| p.w)),
            ("gain".into(), col(&|p| p.gain)),
            ("gain_dB".into(), col(&|p| db(p.gain))),
            ("phase_deg".into(), self.phases.clone()),
            ("fit_R2".into(), col(&|p| p.r2)),
        ])
    }

    fn cancel(&mut self) {
        if let Some(j) = self.job.take() {
            j.cancel.store(true, Ordering::Relaxed);
        }
    }

    /// Recompute range, settle time, theoretical curve and stability verdict.
    fn analyse(&mut self) {
        self.cancel();
        self.points.clear();
        self.phases.clear();
        self.selected = None;
        self.curve = None;
        self.refusal = None;
        self.elapsed = None;
        let Some(p) = self.sys.plant.clone() else { return };
        if p.nu() == 0 {
            self.refusal = Some("This model has no actuators, so it cannot be driven by a sine input.".into());
            return;
        }
        let (i_in, i_out) = (self.io.i_in, self.io.i_out);
        let zero = p.zero_state();
        let u0 = vec![0.0; p.nu()];
        let mut lin = core::linearize(&p, &zero, &u0, 1e-6, true);
        self.x0 = zero.clone();
        self.rest_note = None;
        if lin.qacc_norm > 1e-6 {
            // q = 0 is not an equilibrium (e.g. a link modelled horizontally): measure about the rest position
            let acc0 = lin.qacc_norm;
            match p.rest_state(&zero, 120.0) {
                Ok((x, t)) => {
                    lin = core::linearize(&p, &x, &u0, 1e-6, true);
                    self.x0 = x;
                    self.rest_note = Some(Item::Warn(format!(
                        "{} is not an equilibrium (‖q̈‖ = {}). The system was first released and came to rest \
                         after {} s; the sweep and the linear model are taken about that rest position.",
                        p.start_text(), fmt(acc0), fmt(t))));
                }
                Err(Some(t)) => {
                    self.rest_note = Some(Item::Warn(format!(
                        "{} is not an equilibrium, and the rest position was not found in time (the search had reached t = {} s of \
                         at most 120 s): the computer is busy, or the model is slow to run. The measured response may be about a \
                         moving trajectory, and the linear model is about {}. Close other programs and open the page again.",
                        p.start_text(), fmt(t), p.start_text())));
                }
                Err(None) => {
                    self.rest_note = Some(Item::Warn(format!(
                        "{} is not an equilibrium and the unforced system does not come to rest, so the measured \
                         response is about a moving trajectory and will not match the linear model.", p.start_text())));
                }
            }
        }
        let poles = lin.poles();
        let tol = core::marginal_tol(&poles);
        if let Some(bad) = poles.iter().find(|z| z.re > tol) {
            self.refusal = Some(format!(
                "The operating point is unstable (pole at s = {}). A sinusoidal steady state does not exist, \
                 so the frequency response cannot be measured experimentally: the output would grow without bound. {}", core::fmt_c(*bad), self.unstable_hint));
        }
        let mags: Vec<f64> = poles.iter().map(|z| z.norm()).filter(|m| *m > 1e-6).collect();
        if self.auto_range {
            if mags.is_empty() {
                self.w_lo = 0.1;
                self.w_hi = 100.0;
            } else {
                let pmin = mags.iter().cloned().fold(f64::MAX, f64::min);
                let pmax = mags.iter().cloned().fold(0.0, f64::max);
                self.w_lo = round125(0.1 * pmin, false);
                self.w_hi = round125((10.0 * pmax).min(0.1 * PI / p.dt), true);
                if self.w_hi <= self.w_lo * 2.0 {
                    self.w_hi = self.w_lo * 100.0;
                }
            }
        }
        self.friction = core::input_friction(&p, i_in);
        // F176: the amplitude from |G|max over this sweep's own range
        if self.amp_pending {
            self.amp_pending = false;
            let default = p.sysdef.map(|sd| sd.step_amplitude).unwrap_or(1.0);
            self.amp = core::small_signal_amplitude(&p, i_in, i_out, default, self.w_lo, self.w_hi);
            // test hook: MUJOCO_LAB_FREQ_AMP=<A> sets the sine amplitude
            if let Some(a) = std::env::var("MUJOCO_LAB_FREQ_AMP").ok().and_then(|v| v.parse::<f64>().ok()) {
                self.amp = a;
            }
        }
        if self.auto_settle {
            let sig = poles.iter().filter(|z| z.re < -tol).map(|z| -z.re).fold(f64::MAX, f64::min);
            self.settle_time = if sig < f64::MAX { (5.0 / sig).min(120.0) } else { 10.0 };
        }
        // theoretical curve
        let (num, den, src) = match (&p.theory, self.use_analytical) {
            (Some(th), true) if th.output(&p.outputs[i_out].name).is_some() && i_in < th.b.ncols() => {
                let b = th.b.column(i_in).into_owned();
                let c = nalgebra::DVector::from_column_slice(th.output(&p.outputs[i_out].name).unwrap());
                let (n, d) = linalg::ss2tf_min(&th.a, &b, &c, 0.0);
                (linalg::clean_num(&n, &d), d, "analytical")
            }
            _ => {
                let (n, d) = lin.tf_min(i_in, i_out);
                (linalg::clean_num(&n, &d), d, "MuJoCo linearisation")
            }
        };
        let w = logspace(self.w_lo / 2.0, self.w_hi * 2.0, 400);
        let (mag, ph) = core::bode_tf(&num, &den, &w);
        self.curve = Some(Curve { db: mag.iter().map(|g| db(*g)).collect(), w, ph, num, den, src });
    }

    fn start(&mut self, ctx: &egui::Context, shared: &mut Shared) {
        self.cancel();
        self.points.clear();
        self.phases.clear();
        self.selected = None;
        self.elapsed = None;
        if self.refusal.is_some() {
            return;
        }
        let Some(p) = self.sys.plant.clone() else { return };
        let ws = logspace(self.w_lo, self.w_hi, self.npts);
        let cancel = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::channel();
        let (i_in, i_out, amp, sc, mc, st) = (self.io.i_in, self.io.i_out, self.amp, self.settle_cycles, self.meas_cycles, self.settle_time);
        let x0 = self.x0.clone();
        let c2 = cancel.clone();
        let ctx = ctx.clone();
        let plant: Arc<Plant> = p;
        std::thread::spawn(move || {
            for w in ws {
                if c2.load(Ordering::Relaxed) {
                    break;
                }
                let fp = core::frequency_point(&plant, &x0, i_in, i_out, w, amp, sc, mc, st);
                if tx.send(fp).is_err() {
                    break;
                }
                ctx.request_repaint();
            }
        });
        self.diverged_note = None;
        self.job = Some(Job { rx, cancel, total: self.npts, started: Instant::now() });
        shared.status = "Frequency sweep running…".into();
    }

    fn poll(&mut self, shared: &mut Shared) {
        let Some(job) = &self.job else { return };
        let mut done = false;
        loop {
            match job.rx.try_recv() {
                Ok(fp) if fp.diverged_at.is_some() => {
                    // the run blew up: the point is not valid and the higher ones would not be either
                    job.cancel.store(true, Ordering::Relaxed);
                    self.diverged_note = Some(Item::Bad(format!("Sweep stopped at ω = {} rad/s: {} Lower the amplitude A.",
                        fmt(fp.w), core::diverged_text(fp.diverged_at.unwrap_or(0.0)))));
                    done = true;
                    break;
                }
                Ok(fp) => {
                    let prev = self.phases.last().copied().or_else(|| {
                        // align the first measured phase with the theoretical branch
                        self.curve.as_ref().map(|c| {
                            let k = c.w.partition_point(|&x| x < fp.w).min(c.w.len() - 1);
                            c.ph[k]
                        })
                    });
                    self.phases.push(core::unwrap_deg(prev, fp.phase_deg));
                    self.points.push(fp);
                }
                Err(TryRecvError::Empty) => break,
                Err(TryRecvError::Disconnected) => {
                    done = true;
                    break;
                }
            }
        }
        if done || self.points.len() >= job.total {
            let secs = job.started.elapsed().as_secs_f64();
            self.elapsed = Some(secs);
            self.job = None;
            shared.status = format!("Frequency sweep: {} points in {:.1} s", self.points.len(), secs);
            // show the resonance (largest gain) experiment
            if let Some(i) = (0..self.points.len()).max_by(|a, b| self.points[*a].gain.total_cmp(&self.points[*b].gain)) {
                self.select(i);
            }
        }
    }

    fn select(&mut self, i: usize) {
        if let Some(fp) = self.points.get(i) {
            self.selected = Some(i);
            self.view.set_trajectory(fp.t.clone(), fp.qpos.clone(), true);
        }
    }

    /// The results box: why the page cannot measure, or the measured key numbers.
    /// ⚠ when the measured output swings beyond the small-signal range (F152).
    fn swing_warning(&self) -> Option<Item> {
        let p = self.sys.plant.as_ref()?;
        let limit = core::small_signal_limit(p, self.io.i_out)?;
        let swing = self.points.iter().map(|fp| fp.gain * self.amp).filter(|v| v.is_finite()).fold(0.0f64, f64::max);
        if swing <= 4.0 * limit {
            return None;
        }
        let unit = p.output_unit(self.io.i_out).unwrap_or("");
        let a = self.amp * limit / swing;
        let e = 10f64.powf(a.log10().floor() - 1.0);
        Some(Item::Warn(format!("The output swings ±{} {unit}: outside the small-signal range, so the points need not \
                                 match G(s). Lower A to ≈ {}.", fmt(swing), fmt((a / e).round() * e))))
    }

    fn summary(&self) -> Vec<Item> {
        let mut it = vec![];
        if let Some(r) = &self.refusal {
            // the reason is shown once, in the red box above the plots (F97)
            let why = if r.contains("unstable") { "the system is unstable" } else { "it has no input to drive" };
            it.push(Item::Warn(format!("Cannot measure: {why}. See the box above the plots.")));
            return it;
        }
        if let Some(n) = &self.rest_note {
            it.push(n.clone());
        }
        if let Some(n) = &self.diverged_note {
            it.push(n.clone());
        }
        it.push(Item::Note(super::response::MARGINS_IN_JULIA.into()));
        it.extend(self.swing_warning());
        it.extend(self.friction_warning());
        if let Some(j) = &self.job {
            it.push(Item::Warn(format!("Measuring point {}/{} …", self.points.len() + 1, j.total)));
        }
        if self.points.is_empty() {
            if self.job.is_none() {
                it.push(Item::P("No measured points yet: press ▶ Run.".into()));
            }
            return it;
        }
        let w: Vec<f64> = self.points.iter().map(|p| p.w).collect();
        let gdb: Vec<f64> = self.points.iter().map(|p| db(p.gain)).collect();
        let (ipk, pk) = gdb.iter().enumerate().fold((0, f64::MIN), |b, (i, g)| if *g > b.1 { (i, *g) } else { b });
        let bw = core::bandwidth(&w, &gdb);
        let edge = if ipk == 0 || ipk == w.len() - 1 { " (at the edge of the sweep)" } else { "" };
        let dc = self.curve.as_ref().and_then(|c| core::dc_gain(&c.num, &c.den));
        let res = self.curve.as_ref().and_then(|c| core::resonance(&c.num, &c.den, w[0], w[w.len() - 1]));
        // F217: two rows, what was measured and what the model G(s) says
        // F265: "at ω_min", not "lowest point" (which read as the smallest gain)
        let mut meas = format!("Measured: peak {} dB at {} rad/s{edge} (at ω_min = {} rad/s: {} dB)",
                               fmt(pk), fmt(w[ipk]), fmt(w[0]), fmt(gdb[0]));
        if self.curve.is_none() {
            // F175: without a model, the measured −3 dB estimate
            meas += &if bw.is_nan() { " · bandwidth beyond the range".to_string() }
                     else { format!(" · bandwidth {} rad/s (−3 dB re the gain at ω_min)", fmt(bw)) };
        }
        it.push(Item::P(meas));
        if let Some(c) = &self.curve {
            let mut parts = vec![];
            let integ = core::integrating(&c.num, &c.den);
            if let Some(g) = dc {
                parts.push(format!("DC gain {} ({} dB)", fmt(g), fmt(db(g.abs()))));
            } else if integ {
                parts.push("DC gain ∞ (integrator)".into());
            }
            parts.push(match res {
                Some((wr, g)) => format!("resonance {} dB at {} rad/s", fmt(g), fmt(wr)),
                None if integ => "no resonance".into(),
                None => "no resonance in the range".into(),
            });
            parts.push(format!("bandwidth {}", model_bandwidth_text(&c.num, &c.den).replace(" (of G(s))", "")));
            it.push(Item::P(format!("Model G(s): {}", parts.join(" · "))));
        }
        if let Some(n) = self.stuck_note() {
            it.push(n);
        }
        it
    }

    /// Points whose output is below 1e-3 of the model's prediction: stuck (friction?) (F177).
    fn stuck(&self) -> Vec<bool> {
        let Some(c) = &self.curve else { return vec![false; self.points.len()] };
        self.points.iter().map(|fp| {
            let (m, _) = core::bode_tf(&c.num, &c.den, &[fp.w]);
            m[0].is_finite() && m[0] > 0.0 && fp.gain < 1e-3 * m[0]
        }).collect()
    }

    fn stuck_note(&self) -> Option<Item> {
        let n = self.stuck().iter().filter(|s| **s).count();
        (n > 0).then(|| Item::Warn(format!("{n} of {} points are stuck (friction?): their output is below 1e-3 of G(s)'s \
                                            prediction.", self.points.len())))
    }

    /// ⚠ when the sine amplitude is small against the driven joint's Coulomb friction (F177).
    fn friction_warning(&self) -> Option<Item> {
        self.friction.and_then(|f| core::friction_note(self.amp, f)).map(Item::Warn)
    }

    fn info(&self) -> Vec<Item> {
        let mut it = vec![];
        let Some(p) = &self.sys.plant else { return it };
        let (iname, oname) = (p.inputs.get(self.io.i_in).cloned().unwrap_or_default(), p.outputs[self.io.i_out].name.clone());
        it.push(Item::H(format!("Frequency response from ${}$ to ${}$", tex::symbol(&iname), tex::symbol(&oname))));
        it.push(Item::Tex(r"G(j\omega) = |G(j\omega)|\,e^{j\angle G(j\omega)}, \qquad |G|_{\mathrm{dB}} = 20\log_{10}|G|".into()));
        if let Some(n) = &self.rest_note {
            it.push(n.clone());
        }
        if let Some(n) = &self.diverged_note {
            it.push(n.clone());
        }
        it.extend(self.swing_warning());
        it.extend(self.friction_warning());
        if let Some(c) = &self.curve {
            it.push(Item::P(format!("Theoretical transfer function ({}):", c.src)));
            it.push(tf_item("G(s)", &c.num, &c.den));
        }
        if let Some(j) = &self.job {
            it.push(Item::Warn(format!("Measuring point {}/{} …", self.points.len() + 1, j.total)));
        }
        if !self.points.is_empty() {
            let th = |w: f64| self.curve.as_ref().map(|c| {
                let (m, ph) = core::bode_tf(&c.num, &c.den, &[w]);
                (db(m[0]), ph[0])
            });
            let (ipk, pk) = self.points.iter().enumerate().fold((0, f64::MIN), |b, (i, p)| if p.gain > b.1 { (i, p.gain) } else { b });
            let w: Vec<f64> = self.points.iter().map(|p| p.w).collect();
            let gdb: Vec<f64> = self.points.iter().map(|p| db(p.gain)).collect();
            let bw = core::bandwidth(&w, &gdb);
            let r2min = self.points.iter().map(|p| p.r2).fold(f64::MAX, f64::min);
            it.push(Item::H("Measured".into()));
            let edge = if ipk == 0 || ipk == w.len() - 1 { " (sweep edge)" } else { "" };
            let dc = self.curve.as_ref().and_then(|c| core::dc_gain(&c.num, &c.den));
            let res = self.curve.as_ref().and_then(|c| core::resonance(&c.num, &c.den, w[0], w[w.len() - 1]));
            // F265: an integrating G has G(0) = ∞ (MATLAB dcgain: Inf) and no resonance
            let integ = self.curve.as_ref().is_some_and(|c| core::integrating(&c.num, &c.den));
            let none = if self.curve.is_none() { "–" } else if integ { "none" } else { "none in the range" };
            let mut rows = vec![
                vec![Cell::from(format!("gain at ω_min = {} rad/s", fmt(w[0]))), format!("{} ({} dB)", fmt(self.points[0].gain), fmt(gdb[0])).into(),
                     th(w[0]).map(|t| format!("{} dB", fmt(t.0))).unwrap_or("–".into()).into()],
                vec![Cell::from("DC gain G(0)"), "".into(),
                     dc.map(|g| format!("{} ({} dB)", fmt(g), fmt(db(g.abs()))))
                       .unwrap_or(if integ { "∞ (integrator)".into() } else { "–".into() }).into()],
                vec![Cell::from("largest measured point"), format!("{} dB at ω = {} rad/s{edge}", fmt(db(pk)), fmt(w[ipk])).into(),
                     th(w[ipk]).map(|t| format!("{} dB", fmt(t.0))).unwrap_or("–".into()).into()],
                vec![Cell::from("resonance of G(s)"), "".into(),
                     res.map(|(wr, g)| format!("{} dB at ω = {} rad/s", fmt(g), fmt(wr))).unwrap_or(none.into()).into()],
                vec![Cell::from("resonance Mr = peak / low-freq"), format!("{} dB", fmt(db(pk) - gdb[0])).into(), "".into()],
                vec![Cell::from("−3 dB bandwidth ωB"),
                     if bw.is_nan() { "beyond range (measured)".into() }
                     else { format!("{} rad/s (measured, re the gain at ω_min)", fmt(bw)).into() }, "".into()],
            ];
            if let Some(c) = &self.curve {
                rows[5][2] = model_bandwidth_text(&c.num, &c.den).into();
            }
            it.push(table(&["", "MuJoCo", "theory"], rows));
            let r2msg = format!("Sine-fit quality: min R² = {:.5}", r2min);
            it.push(if r2min >= 0.995 { Item::Good(r2msg) } else {
                Item::Warn(r2msg + " — response not purely sinusoidal (nonlinearity, transient or amplitude too large)")
            });
            if let Some(s) = self.selected {
                let fp = &self.points[s];
                it.push(Item::H(format!("Selected point #{}{}", s + 1,
                                        if self.stuck().get(s).copied().unwrap_or(false) { " — stuck (friction?)" } else { "" })));
                let t = th(fp.w);
                it.push(table(&["", "MuJoCo", "theory"], vec![
                    vec![Cell::from("ω [rad/s]  (f [Hz])"), format!("{}  ({})", fmt(fp.w), fmt(fp.w / (2.0 * PI))).into(), "".into()],
                    vec![Cell::from("|G| [dB]"), fmt(db(fp.gain)).into(), t.map(|x| fmt(x.0)).unwrap_or("–".into()).into()],
                    vec![Cell::from("∠G [deg]"), fmt(self.phases[s]).into(), t.map(|x| fmt(x.1)).unwrap_or("–".into()).into()],
                    vec![Cell::from("R² of sine fit"), format!("{:.5}", fp.r2).into(), "".into()],
                ]));
            }
        }
        it.push(Item::Note("Method: for each ω the plant is driven by u = A sin ωt; after the transient has decayed \
                            (settle time) the output is least-squares fitted to a sin ωt + b cos ωt + c + d·t, giving \
                            |G| = √(a²+b²)/A and ∠G = atan2(b, a). Click a Bode point to replay that experiment.".into()));
        it
    }

    pub(super) fn view_mut(&mut self) -> &mut View3D {
        &mut self.view
    }

    /// `deco` draws the workspace's shared parts: the header at the top of the controls and the
    /// graph-tab strip above the plots.
    pub fn ui(&mut self, ui: &mut Ui, shared: &mut Shared, diagram: &mut super::response::DiagramResponse,
              deco: &mut dyn FnMut(&mut Ui, Slot)) {
        if !shared.pick.whole() {
            self.poll(shared);
        }
        let mut reanalyse = false;
        let mut start = false;
        self.sys.sync(&shared.registry, &mut shared.model);
        // (the page may just have loaded another plant: its own inputs and outputs)
        shared.pick.follow(&shared.registry, &shared.model);
        // the KinetusLab diagram as a whole (closed loop), unless Plant only is chosen
        if shared.pick.whole() {
            if !std::mem::replace(&mut self.whole, true) {
                self.cancel();
            }
            return diagram.freq_page(ui, shared, deco, &mut self.sys, &mut self.view);
        }
        if std::mem::take(&mut self.whole) {
            diagram.leave();
            self.seen_gen = u64::MAX;
        }
        reanalyse |= self.io.take(&shared.pick.plant);
        self.unstable_hint = if shared.pick.whole_possible() {
            "Choose Whole diagram at the top to measure the loop with its controller."
        } else if self.sys.sel == SysSel::Builder {
            "Stabilise it with a controller in KinetusLab, with a source block and a Scope, then choose Whole diagram at the top."
        } else {
            "Choose a stable system, or build its loop with a controller in KinetusLab and analyse the whole diagram."
        };
        if super::common::io_guard(ui, shared, &mut self.sys, true, deco) {
            return;
        }
        controls_panel(ui, "work_controls", |ui| {
            deco(ui, Slot::Header);
            self.sys.ui(ui, &shared.registry, &mut shared.model);
            self.sys.mechanics_note(ui, &shared.registry, shared.pick.whole_possible());
            shared.pick.picture(ui, super::pick::PageUse::All);
            if self.sys.generation != self.seen_gen {
                self.seen_gen = self.sys.generation;
                if let Some(p) = self.sys.plant.clone() {
                    self.io.sync(&p);
                    self.view.set_plant(&p);
                    if p.name != self.sys_name {
                        self.sys_name = p.name.clone();
                        // chosen in analyse(), once the sweep range is known (F176)
                        self.amp_pending = true;
                    }
                }
                reanalyse = true;
            }
            ui.separator();
            ui.heading("Sweep");
            // Run (or Stop) at the top of the sweep's settings, so it is in view on a laptop (audit 2026-12-11 #10)
            ui.horizontal(|ui| {
                if self.job.is_some() {
                    if big_button(ui, "■ Stop") {
                        self.cancel();
                        shared.status = "Sweep stopped".into();
                    }
                } else {
                    // greyed out when the sweep cannot run on this model, with the reason on hover (F5 too)
                    let why = if self.sys.plant.is_none() {
                        Some("No model yet: load one in KinetusLab first.".to_string())
                    } else {
                        self.refusal.clone()
                    };
                    match &why {
                        None => start = run_button(ui, "Run the frequency sweep: one MuJoCo simulation per frequency"),
                        Some(w) => {
                            run_button_off(ui, &format!("The sweep cannot run on this model. {w}"));
                            ui.label(egui::RichText::new("cannot run on this model").small().color(pal().bad));
                        }
                    }
                }
            });
            if let Some(j) = &self.job {
                ui.add(egui::ProgressBar::new(self.points.len() as f32 / j.total as f32).show_percentage());
            }
            egui::Grid::new("freq_grid").num_columns(2).show(ui, |ui| {
                num_row(ui, "Input amplitude A", &mut self.amp, 0.05, 1e-9..=1e6, "");
                reanalyse |= ui.checkbox(&mut self.auto_range, "Auto range from poles").changed();
                ui.end_row();
                ui.add_enabled_ui(!self.auto_range, |ui| {
                    ui.label("ω min");
                });
                reanalyse |= ui.add_enabled(!self.auto_range, egui::DragValue::new(&mut self.w_lo).speed(0.01).range(1e-4..=1e5).suffix(" rad/s")).changed();
                ui.end_row();
                ui.add_enabled_ui(!self.auto_range, |ui| {
                    ui.label("ω max");
                });
                reanalyse |= ui.add_enabled(!self.auto_range, egui::DragValue::new(&mut self.w_hi).speed(0.1).range(1e-3..=1e6).suffix(" rad/s")).changed();
                ui.end_row();
                ui.label("Points");
                ui.add(egui::DragValue::new(&mut self.npts).range(3..=200));
                ui.end_row();
                num_row(ui, "Settle cycles", &mut self.settle_cycles, 0.1, 0.0..=100.0, "");
                reanalyse |= ui.checkbox(&mut self.auto_settle, "Auto settle time").changed();
                ui.end_row();
                ui.label("Settle time ≥");
                ui.add_enabled(!self.auto_settle, egui::DragValue::new(&mut self.settle_time).speed(0.1).range(0.0..=600.0).suffix(" s"));
                ui.end_row();
                num_row(ui, "Measured cycles", &mut self.meas_cycles, 0.1, 1.0..=100.0, "");
            });
            ui.label(egui::RichText::new("Auto range: from 10× below the slowest pole to 10× above the fastest.").small().weak())
                .on_hover_text("ω from 0.1·min|p| to 10·max|p| (rounded to 1-2-5); settle time = min(5/σmin, 120 s).");
            if self.sys.plant.as_ref().is_some_and(|p| p.theory.is_some()) {
                reanalyse |= ui.checkbox(&mut self.use_analytical, "Compare with analytical model (else MuJoCo linearisation)").changed();
            }

        });
        if reanalyse {
            self.analyse();
            start = self.refusal.is_none();
        }
        if start {
            self.start(ui.ctx(), shared);
        }

        let info = self.info();
        let summary = self.summary();
        egui::CentralPanel::default().show(ui, |ui| {
            let (view, sys) = (&mut self.view, &mut self.sys);
            top_split(ui, "work", 0.45, |ui, h| view.ui(ui, h, true), |ui| {
                results_box(ui, &summary, "freq_summary");
                sys.math_link(ui);
                ui.separator();
                show_info(ui, &info, "freq_info");
            });
            // why nothing is measured, where the measured points would be (the theory curve stays)
            if let Some(r) = &self.refusal {
                egui::Frame::new().stroke(egui::Stroke::new(1.5, pal().bad)).corner_radius(6.0)
                    .inner_margin(egui::Margin::symmetric(10, 6)).show(ui, |ui| {
                    ui.set_width(ui.available_width());
                    ui.label(egui::RichText::new("No MuJoCo points: the sweep cannot run on this model").strong().color(pal().bad));
                    ui.label(egui::RichText::new(r).size(13.0));
                });
                ui.add_space(4.0);
            }
            let h = plot_height(ui, 2);
            let lw: Vec<f64> = self.points.iter().map(|p| p.w.log10()).collect();
            let gdb: Vec<f64> = self.points.iter().map(|p| db(p.gain)).collect();
            let sel = self.selected;
            let no_points = self.points.is_empty();
            let refused = self.refusal.is_some();
            let curve = &self.curve;
            let phases = &self.phases;
            let (y_lab, u_lab) = self.sys.plant.as_ref()
                .map(|p| (p.output_label(self.io.i_out), p.input_label(self.io.i_in)))
                .unwrap_or_else(|| ("y".into(), "u".into()));
            let mut clicked: Option<f64> = None;
            let clicked_ref = &mut clicked;
            side_split(ui, "freq/plots", 0.62, 2.0 * h + 4.0 + ui.spacing().item_spacing.y, |ui, w_bode| {
                {
                    let r = Plot::new("bode_mag").height(h).width(w_bode).legend(plot_legend())
                        .link_axis("bode", [true, false]).link_cursor("bode", [true, false])
                        .axes_y().x_grid_spacer(log_marks).x_axis_formatter(log_fmt).y_axis_label("|G| [dB]")
                        .show(ui, |pu| {
                            if let Some(c) = curve {
                                let x: Vec<f64> = c.w.iter().map(|w| w.log10()).collect();
                                pu.line(Line::new("model G(s)", pts(&x, &c.db)).color(pal().th).width(1.8)
                                    .style(LineStyle::dashed_loose()));
                            }
                            let p: Vec<[f64; 2]> = lw.iter().zip(&gdb).map(|(a, b)| [*a, *b]).collect();
                            pu.add(Points::new("MuJoCo", p).color(pal().mj).radius(4.0).shape(MarkerShape::Circle).filled(true));
                            if let Some(s) = sel {
                                pu.add(Points::new("", vec![[lw[s], gdb[s]]]).color(pal().marker).radius(7.0).filled(false));
                            }
                            if pu.response().clicked() { pu.pointer_coordinate().map(|p| p.x) } else { None }
                        });
                    *clicked_ref = clicked_ref.or(r.inner);
                    ui.add_space(4.0);
                    let r = Plot::new("bode_ph").height(h).width(w_bode)
                        .link_axis("bode", [true, false]).link_cursor("bode", [true, false])
                        .phase_axis().x_grid_spacer(log_marks).x_axis_formatter(log_fmt)
                        .x_axis_label("ω [rad/s]").y_axis_label("∠G [deg]")
                        .show(ui, |pu| {
                            if let Some(c) = curve {
                                let x: Vec<f64> = c.w.iter().map(|w| w.log10()).collect();
                                pu.line(Line::new("model G(s)", pts(&x, &c.ph)).color(pal().th).width(1.8).style(LineStyle::dashed_loose()));
                            }
                            let p: Vec<[f64; 2]> = lw.iter().zip(phases).map(|(a, b)| [*a, *b]).collect();
                            pu.add(Points::new("MuJoCo", p).color(pal().mj).radius(4.0).filled(true));
                            if let Some(s) = sel {
                                pu.add(Points::new("", vec![[lw[s], phases[s]]]).color(pal().marker).radius(7.0).filled(false));
                            }
                            if pu.response().clicked() { pu.pointer_coordinate().map(|p| p.x) } else { None }
                        });
                    *clicked_ref = clicked_ref.or(r.inner);
                }
            }, |ui, _| {
                {
                    let Some(s) = sel else {
                        ui.label(if refused { "No Bode points: the sweep cannot run on this model (see the reason above the plots)." }
                                 else if no_points { "Run the sweep (▶ Run): each measured frequency becomes a Bode point; \
                                                 click one to see its input and output over time." }
                                 else { "Click a measured Bode point (a dot) to see its input and output over time." });
                        return;
                    };
                    let fp = &self.points[s];
                    Plot::new("freq_trace_y").height(h).legend(plot_legend()).link_axis("ftr", [true, false])
                        .axes().y_axis_label(format!("y: {y_lab}")).show(ui, |pu| {
                            pu.line(Line::new("y (steady state)", pts(&fp.t, &fp.y)).color(pal().mj).width(1.8));
                        });
                    ui.add_space(4.0);
                    Plot::new("freq_trace_u").height(h).link_axis("ftr", [true, false])
                        .axes().x_axis_label("t [s]").y_axis_label(format!("u: {u_lab}")).show(ui, |pu| {
                            pu.line(Line::new("u", pts(&fp.t, &fp.u)).color(pal().u).width(1.8));
                        });
                }
            });
            if let Some(x) = clicked {
                if let Some(i) = (0..lw.len()).min_by(|a, b| (lw[*a] - x).abs().total_cmp(&(lw[*b] - x).abs())) {
                    self.select(i);
                }
            }
        });
    }
}

/// "4.845 rad/s (of G(s))" or "n/a (integrator)" (F175).
fn model_bandwidth_text(num: &[f64], den: &[f64]) -> String {
    match core::bandwidth_tf(num, den) {
        Some(b) => format!("{} rad/s (of G(s))", fmt(b)),
        None if core::dc_gain(num, den).is_none() => "n/a (integrator)".into(),
        None => "–".into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    // WP24 (F152): a custom (Builder-like) pendulum gets a small-signal default amplitude from its
    // linearisation, and its measured resonance then matches G(s)
    #[test]
    fn small_signal_amplitude_from_linearisation() {
        let xml = "<mujoco><option timestep='0.001'/><worldbody><body><joint name='h' type='hinge' axis='0 1 0' damping='0.05'/>\
                   <geom type='capsule' fromto='0 0 0 0 0 -0.5' size='0.02' mass='1'/></body></worldbody>\
                   <actuator><motor name='tau' joint='h'/></actuator><sensor><jointpos name='angle' joint='h'/></sensor></mujoco>";
        let p = Plant::new(xml, "custom pendulum", None, None, None).unwrap();
        assert_eq!(p.output_unit(0), Some("rad"));
        let a = core::small_signal_amplitude(&p, 0, 0, 1.0, 1e-2, 1e3);
        let (n, d) = core::linearize(&p, &p.zero_state(), &[0.0], 1e-6, true).tf_min(0, 0);
        let w = logspace(1e-2, 1e3, 4000);
        let (mag, _) = core::bode_tf(&n, &d, &w);
        let (k, gmax) = mag.iter().cloned().enumerate().fold((0, 0.0), |b, (i, g)| if g > b.1 { (i, g) } else { b });
        assert!(a < 1.0 && gmax * a <= 0.0505, "A = {a}, peak {}", gmax * a);
        // measured at the resonance with that amplitude: within 1 dB of G(s)
        let fp = core::frequency_point(&p, &p.zero_state(), 0, 0, w[k], a, 40.0, 4.0, 60.0);
        let ddb = 20.0 * (fp.gain / gmax).log10();
        assert!(fp.diverged_at.is_none() && ddb.abs() < 1.0, "{ddb} dB");
    }
}
