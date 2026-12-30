//! Graph tab 1 — open-loop response: the input signal (plus input/output disturbances) drives the
//! plant, set from a block diagram; MuJoCo is compared with the analytical or linearised model.

use std::time::Instant;

use eframe::egui::{self, RichText, Ui};
use egui_plot::{Line, LineStyle, Plot, VLine};

use super::Shared;
use super::common::*;
use super::loop_diagram::{self as ld, Block, LoopSpec, Ports, Signal, Wave};
use super::tex;
use super::view3d::View3D;
use crate::core::{self, Metrics, Plant, fmt};
use crate::linalg;

const LIN_CHOICES: [&str; 3] = ["Analytical model", "MuJoCo linearisation", "None"];

struct Run {
    label: String,
    out_name: String,
    /// the actuator driven
    in_name: String,
    /// "name [unit]" of the output and of the input, for the axis labels
    y_label: String,
    u_label: String,
    t: Vec<f64>,
    u: Vec<f64>,
    /// input disturbance d_in (added to u)
    d: Vec<f64>,
    y: Vec<f64>,
    y_lin: Option<(Vec<f64>, &'static str)>,
    /// the run diverged at this time (MuJoCo stopped it); the samples end there
    diverged: Option<f64>,
    /// the run ended at the end of a drawn track: the sentence that says so
    track_end: Option<String>,
    /// … because MuJoCo would ignore the input (F171)
    badctrl: bool,
}

pub struct TimeTab {
    pub(super) sys: SystemPanel,
    /// how often runs are recorded [s] (the app's timing)
    record_dt: f64,
    io: IoSelect,
    ic: StateTable,
    kind: usize,
    amp: f64,
    t0: f64,
    freq: f64,
    duration: f64,
    lin: usize,
    keep: bool,
    auto: bool,
    /// the duration was set from outside (a Builder model's stop time): run again
    duration_set: bool,
    runs: Vec<Run>,
    cur: Option<Run>,
    info: Vec<Item>,
    /// the key numbers, shown at the top of the right pane
    summary: Vec<Item>,
    view: View3D,
    seen_gen: u64,
    sys_name: String,
    /// the block diagram (no controller): disturbances and the selected block
    spec: LoopSpec,
    seen_rev: u64,
    /// the whole diagram was shown in the last frame
    whole: bool,
    /// counts this page's runs
    run_no: u64,
    /// KinetusLab's last ▶ Run beside this page's
    cmp: super::last_run::Compare,
}

impl TimeTab {
    pub fn new() -> Self {
        TimeTab {
            sys: SystemPanel::new("time", "msd"),
            io: IoSelect::default(),
            ic: StateTable::default(),
            kind: 0,
            amp: 5.0,
            t0: 0.0,
            freq: 1.0,
            duration: 5.0,
            lin: 0,
            keep: false,
            auto: true,
            duration_set: false,
            runs: vec![],
            summary: vec![],
            cur: None,
            info: vec![],
            view: View3D::new("time3d"),
            seen_gen: 0,
            sys_name: String::new(),
            spec: LoopSpec::open(),
            record_dt: 0.001,
            seen_rev: 0,
            whole: false,
            run_no: 0,
            cmp: Default::default(),
        }
    }

    pub fn csv(&self) -> (String, Vec<(String, Vec<f64>)>) {
        let Some(r) = &self.cur else { return ("time_response.csv".into(), vec![]) };
        let mut cols = vec![("t".to_string(), r.t.clone()), ("u".to_string(), r.u.clone()), ("d_in".to_string(), r.d.clone()),
                            (format!("y_mujoco[{}]", r.out_name), r.y.clone())];
        if let Some((yl, _)) = &r.y_lin {
            cols.push(("y_linear".into(), yl.clone()));
        }
        ("time_response.csv".into(), cols)
    }

    /// The page's simulation time (F277: a Builder model's stop time).
    pub fn set_duration(&mut self, t: f64) {
        if t > 0.0 && t != self.duration {
            self.duration = t;
            self.duration_set = true;
        }
    }

    pub fn on_plant(&mut self, reg: &super::common::Registry) {
        let Some(p) = self.sys.plant.clone() else { return };
        self.io.sync(&p);
        self.ic.sync(&p);
        self.ic.seed_from_builder(&p, reg, self.sys.sel == super::common::SysSel::Builder);
        self.view.set_plant(&p);
        if p.name != self.sys_name {
            self.sys_name = p.name.clone();
            if let Some(sd) = p.sysdef {
                self.amp = sd.step_amplitude;
                self.duration = sd.sim_time;
            }
            self.runs.clear();
            self.cur = None;
            (self.summary, self.info) = (vec![], vec![]);
            if p.theory.is_none() && self.lin == 0 {
                self.lin = 1;
            }
        }
    }

    fn linear_prediction(&self, p: &Plant, t: &[f64], u: &[f64], x0: &[f64]) -> Result<Option<(Vec<f64>, &'static str)>, String> {
        let (i_in, i_out) = (self.io.i_in, self.io.i_out);
        let zero = p.zero_state();
        let dx0 = p.deviation(x0, &zero);
        match self.lin {
            0 => {
                let Some(th) = &p.theory else { return Err("No analytical model for a custom system.".into()) };
                let name = &p.outputs[i_out].name;
                let Some(crow) = th.output(name) else {
                    return Err(format!("The analytical model has no output '{name}'."));
                };
                if th.a.nrows() != dx0.len() {
                    return Err("Analytical state dimension differs from MuJoCo's.".into());
                }
                let n = th.a.nrows();
                let b = if i_in < th.b.ncols() { th.b.column(i_in).into_owned() } else { nalgebra::DVector::zeros(n) };
                let c = nalgebra::DVector::from_column_slice(crow);
                let nu = p.nu();
                let y_ref = p.simulate(&vec![0.0; nu], 1, &zero).col(i_out)[0];
                let y = core::linear_response(&th.a, &b, &c, 0.0, t, u, &dx0);
                Ok(Some((y.into_iter().map(|v| v + y_ref).collect(), "analytical")))
            }
            1 => {
                let lin = core::linearize(p, &zero, &vec![0.0; p.nu()], 1e-6, true);
                let dx0: Vec<f64> = lin.kept.iter().map(|k| dx0[*k]).collect();
                let y = core::linear_response(&lin.a, &lin.b_col(i_in), &lin.c_row(i_out), lin.d_elem(i_out, i_in), t, u, &dx0);
                let y0 = lin.y_op[i_out];
                Ok(Some((y.into_iter().map(|v| v + y0).collect(), "MuJoCo linearisation")))
            }
            _ => Ok(None),
        }
    }

    fn run(&mut self, shared: &mut Shared) {
        let Some(p) = self.sys.plant.clone() else { return };
        let (i_in, i_out) = (self.io.i_in, self.io.i_out);
        let dt = p.dt;
        let n = (self.duration / dt).round() as usize + 1;
        let t: Vec<f64> = (0..n).map(|i| i as f64 * dt).collect();
        let kind = core::INPUT_KINDS[self.kind];
        let nu = p.nu();
        let u = if nu > 0 { core::make_input(kind, &t, self.amp, self.t0, self.freq, dt) } else { vec![0.0; n] };
        // the block diagram's disturbances: d_in adds to the actuator input, d_out to the measured output
        let (din, dout) = (self.spec.d_in[0], self.spec.d_out[0]);
        let d: Vec<f64> = t.iter().map(|&x| if nu > 0 { din.value(x) } else { 0.0 }).collect();
        let u_tot: Vec<f64> = u.iter().zip(&d).map(|(a, b)| a + b).collect();
        let mut umat = vec![0.0; n * nu];
        for i in 0..n {
            if nu > 0 {
                umat[i * nu + i_in] = u_tot[i];
            }
        }
        let x0 = p.make_state(&self.ic.q, &self.ic.v);
        let started = Instant::now();
        let res = p.simulate(&umat, n, &x0);
        let elapsed = started.elapsed().as_secs_f64();
        // a diverged run stops early: keep the time axis and inputs up to its last sample
        let (mut t, mut u, mut d, mut u_tot) = (t, u, d, u_tot);
        let m = res.t.len();
        t.truncate(m);
        u.truncate(m);
        d.truncate(m);
        u_tot.truncate(m);
        let add_dout = |y: Vec<f64>| -> Vec<f64> { y.into_iter().zip(&t).map(|(v, &x)| v + dout.value(x)).collect() };
        let y = add_dout(res.col(i_out));
        let (y_lin, lin_note) = match self.linear_prediction(&p, &t, &u_tot, &x0) {
            Ok(v) => (v.map(|(y, src)| (add_dout(y), src)), None),
            Err(e) => (None, Some(e)),
        };
        let label = if p.params.is_empty() {
            p.name.clone()
        } else {
            p.params.iter().map(|(k, v)| format!("{k}={}", fmt(*v))).collect::<Vec<_>>().join(", ")
        };
        // recorded every `record_dt` (Shared timing): keep every k-th sample for the plots and the CSV
        let k = ((self.record_dt / dt).round() as usize).max(1);
        let dec = |v: Vec<f64>| -> Vec<f64> { if k == 1 { v } else { v.into_iter().step_by(k).collect() } };
        let y_lin = y_lin.map(|(y, src)| (dec(y), src));
        self.run_no += 1;
        let run = Run { label, in_name: p.inputs.get(i_in).cloned().unwrap_or_default(), out_name: p.outputs[i_out].name.clone(), y_label: p.output_label(i_out),
                        u_label: p.input_label(self.io.i_in), t: dec(t), u: dec(u), d: dec(d), y: dec(y), y_lin,
                        diverged: res.diverged_at, badctrl: res.badctrl, track_end: res.track_end };
        if let Some(prev) = self.cur.take() {
            if self.keep {
                self.runs.push(prev);
                if self.runs.len() > 8 {
                    self.runs.remove(0);
                }
            }
        }
        if !self.keep {
            self.runs.clear();
        }
        self.summary = self.summary_of(&p, &run, kind, lin_note.as_deref());
        self.info = self.build_info(&p, &run, kind, lin_note);
        self.view.set_trajectory(res.t.clone(), res.qpos, true);
        shared.status = format!("{}: simulated {} steps (h = {}, {}) in {:.0} ms", p.name, res.t.len(), super::common::fmt_time(dt),
                                p.model.integrator_name(), elapsed * 1e3);
        self.cur = Some(run);
    }

    /// Why KinetusLab's last ▶ Run differs from this page's run (worked out once for each of them).
    fn compare(&mut self, shared: &Shared, last: Option<&super::last_run::LastRun>) {
        let key = vec![shared.registry.last_run_no, self.run_no, shared.registry.live_diagram_version, last.is_some() as u64];
        if self.cmp.key == key {
            return;
        }
        self.cmp = super::last_run::Compare { key, ..Default::default() };
        let (Some(last), Some(r), Some(d)) = (last, &self.cur, &shared.registry.live_diagram) else { return };
        // the start the diagram gives the joints
        let mut there = StateTable::default();
        if let Some(p) = &self.sys.plant {
            there.sync(p);
            there.seed_from_builder(p, &shared.registry, true);
        }
        let moved = |a: &[f64], b: &[f64]| a.iter().zip(b).any(|(a, b)| (a - b).abs() > 1e-9);
        let other = moved(&there.q, &self.ic.q) || moved(&there.v, &self.ic.v);
        let end = r.t.last().copied().unwrap_or(0.0);
        let disturbed = r.d.iter().any(|v| *v != 0.0) || r.t.iter().any(|t| self.spec.d_out[0].value(*t) != 0.0);
        self.cmp.why = last.why_plant(d, &r.in_name, other, disturbed, end);
        self.cmp.measure(last, &[(r.out_name.as_str(), &r.t, &r.y)]);
    }

    /// The transfer function (minimal) from the selected input to output `out`: the analytical
    /// model's, else MuJoCo's linearisation.
    fn model_tf(&self, p: &Plant, out: &str) -> Option<(Vec<f64>, Vec<f64>)> {
        let i_in = self.io.i_in;
        if let Some(th) = p.theory.as_ref().filter(|t| t.a.nrows() > 0 && i_in < t.b.ncols()) {
            if let Some(crow) = th.output(out) {
                let b = th.b.column(i_in).into_owned();
                let c = nalgebra::DVector::from_column_slice(crow);
                return Some(linalg::ss2tf_min(&th.a, &b, &c, 0.0));
            }
        }
        let i_out = p.output_index(out)?;
        if p.nu() == 0 {
            return None;
        }
        Some(core::linearize(p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true).tf_min(i_in, i_out))
    }

    /// The results box: the measured response's key numbers and the open-loop poles.
    fn summary_of(&self, p: &Plant, r: &Run, kind: &str, lin_note: Option<&str>) -> Vec<Item> {
        let mut it = vec![];
        let tstart = if kind == "Free response" { 0.0 } else { self.t0 };
        let i0 = r.t.iter().position(|&x| x >= tstart - 1e-12).unwrap_or(0);
        let f = |v: Option<f64>| v.filter(|x| x.is_finite()).map(fmt);
        if let Some(td) = r.diverged {
            it.push(Item::Bad(format!("{} Lower the input amplitude, or check the model.", core::stop_text(td, r.badctrl))));
        }
        it.extend(r.track_end.clone().map(Item::Warn));
        let line = match kind {
            "Step" if r.diverged.is_some() => None,
            "Step" => {
                let m = core::step_metrics(&r.t, &r.y, Some(r.y[i0]), None, tstart);
                let lin = self.model_tf(p, &r.out_name).map(|(n, d)| core::linear_step(&n, &d, self.amp));
                let (settle, v) = step_verdict(&m, lin.as_ref(), r.t.last().map_or(self.duration, |t| t.min(self.duration)) - tstart, r.track_end.is_some(), "G(s)");
                if settle == core::Settle::Settled {
                    it.extend(summary_line(&[("Overshoot", f(m.overshoot_pct).map(|v| format!("{v} %"))),
                                   ("settling (2 %)", f(m.settling_time).map(|v| format!("{v} s"))),
                                   ("rise (10–90 %)", f(m.rise_time).map(|v| format!("{v} s"))),
                                   ("final value (end of run)", f(m.final_value))]));
                    // F264: the model's numbers too (final value G(0)·u, as MATLAB's stepinfo(G));
                    // the measured line keeps the last sample (WP30)
                    linear_model_line(lin.as_ref(), "G(s)")
                } else {
                    it.extend(v);
                    None
                }
            }
            "Free response" | "Impulse" => {
                let m = core::free_response_metrics(&r.t, &r.y, tstart);
                summary_line(&[("ζ", f(m.zeta_est)), ("ωn", f(m.wn_est).map(|v| format!("{v} rad/s"))),
                               ("damped period", f(m.period).map(|v| format!("{v} s"))), ("final value", f(m.final_value))])
            }
            _ => {
                let mx = r.y.iter().cloned().fold(f64::MIN, f64::max);
                let mn = r.y.iter().cloned().fold(f64::MAX, f64::min);
                summary_line(&[("max", Some(fmt(mx))), ("min", Some(fmt(mn))), ("peak-to-peak", Some(fmt(mx - mn)))])
            }
        };
        it.extend(line);
        // the open-loop poles: the analytical model's, else MuJoCo's linearisation
        let (poles, a, names) = match &p.theory {
            Some(th) if th.a.nrows() > 0 => (linalg::eig(&th.a), th.a.clone(), th.state_names.clone()),
            _ => {
                let l = core::linearize(p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true);
                (l.poles(), l.a.clone(), l.state_names.clone())
            }
        };
        // F179: the verdict for the chosen output (a pole at s = 0 it does not see is not marginal)
        let g = self.model_tf(p, &r.out_name);
        let pair = format!("{}/{}", r.out_name, p.inputs.get(self.io.i_in).cloned().unwrap_or_default());
        it.extend(pair_stability(&poles, g.as_ref().map(|x| x.1.as_slice()), Some((&a, &names)), &pair, "open-loop system"));
        if let Some(n) = lin_note {
            it.push(Item::Warn(n.to_string()));
        }
        it
    }

    fn build_info(&self, p: &Plant, r: &Run, kind: &str, lin_note: Option<String>) -> Vec<Item> {
        // the equations and the state-space model are in the Mathematical model section above
        let mut it = vec![Item::H(format!("Response of {}", p.name))];
        let th = p.theory.as_ref();
        if let Some(th) = th {
            if let Some(crow) = th.output(&r.out_name) {
                if self.io.i_in < th.b.ncols() && th.a.nrows() > 0 {
                    let b = th.b.column(self.io.i_in).into_owned();
                    let c = nalgebra::DVector::from_column_slice(crow);
                    let (num, den) = linalg::ss2tf_min(&th.a, &b, &c, 0.0);
                    it.push(Item::P(format!("Transfer function from ${}$ to ${}$:",
                        tex::symbol(&p.inputs.get(self.io.i_in).cloned().unwrap_or_default()), tex::symbol(&r.out_name))));
                    it.push(tf_item("G(s)", &linalg::clean_num(&num, &den), &den));
                }
            }
        } else {
            it.push(Item::Note("Custom model: no analytical description; compare with the MuJoCo linearisation.".into()));
        }
        if let Some(n) = lin_note {
            it.push(Item::Warn(n));
        }

        let wn = th.and_then(|t| t.info("wn"));
        let zeta = th.and_then(|t| t.info("zeta"));
        let tau = th.and_then(|t| t.info("tau"));
        let ylin = r.y_lin.as_ref().map(|(y, _)| y.as_slice());
        let tstart = if kind == "Free response" { 0.0 } else { self.t0 };
        let i0 = r.t.iter().position(|&x| x >= tstart - 1e-12).unwrap_or(0);
        it.push(Item::H("Measured response".into()));
        let mut header = vec!["quantity", "MuJoCo"];
        if ylin.is_some() {
            header.push("linear model");
        }
        header.push("theory");
        match kind {
            "Step" => {
                let m = core::step_metrics(&r.t, &r.y, Some(r.y[i0]), None, tstart);
                let ml = ylin.map(|y| core::step_metrics(&r.t, y, Some(y[i0]), None, tstart));
                let lin = self.model_tf(p, &r.out_name).map(|(n, d)| core::linear_step(&n, &d, self.amp));
                let (settle, verdict) = step_verdict(&m, lin.as_ref(), r.t.last().map_or(self.duration, |t| t.min(self.duration)) - tstart, r.track_end.is_some(), "G(s)");
                // measured values that need a steady state are not shown when there is none
                let mask = |mut m: Metrics| -> Metrics {
                    if m.settle != core::Settle::Settled || settle != core::Settle::Settled {
                        m.overshoot_pct = None;
                        m.settling_time = None;
                        m.zeta_est = None;
                        m.wn_est = None;
                        if settle != core::Settle::NotSettled {
                            m.rise_time = None;
                            m.tau63 = None;
                            m.final_value = None;
                        }
                    }
                    m
                };
                let (m, ml) = (mask(m), ml.map(mask));
                let long = lin.as_ref().and_then(|l| l.1.clone()).filter(|_| settle == core::Settle::NotSettled);
                it.extend(verdict);
                if long.is_some() {
                    header.insert(header.len() - 1, "G(s), settled");
                }
                let underdamped = matches!((wn, zeta), (Some(_), Some(z)) if z < 1.0 && z > 0.0);
                let th_val = |f: &dyn Fn(f64, f64) -> f64| -> String {
                    match (wn, zeta) {
                        (Some(w), Some(z)) if underdamped => fmt(f(w, z)),
                        _ => "–".into(),
                    }
                };
                let wd = |w: f64, z: f64| w * (1.0 - z * z).sqrt();
                // a first-order model with a second, faster time constant (the DC motor's τe): the
                // τ formulas would ignore it, so take these values from the analytical model's own
                // unit-step response (exact for both time constants)
                let exact = th.filter(|t| t.info("tau_e").is_some()).and_then(|t| {
                    let crow = t.output(&r.out_name)?;
                    if self.io.i_in >= t.b.ncols() {
                        return None;
                    }
                    let b = t.b.column(self.io.i_in).into_owned();
                    let c = nalgebra::DVector::from_column_slice(crow);
                    let u: Vec<f64> = r.t.iter().map(|&x| if x >= tstart - 1e-12 { 1.0 } else { 0.0 }).collect();
                    let y = core::linear_response(&t.a, &b, &c, 0.0, &r.t, &u, &vec![0.0; t.a.nrows()]);
                    Some(core::step_metrics(&r.t, &y, Some(0.0), None, tstart))
                });
                let ex = |f: fn(&Metrics) -> Option<f64>| exact.as_ref().map(|m| opt_fmt(f(m)));
                let rows: Vec<(&str, fn(&Metrics) -> Option<f64>, String)> = vec![
                    ("initial value", |m| m.initial, "–".into()),
                    ("final value = end of run", |m| m.final_value, "–".into()),
                    ("rise time 10–90 % [s]", |m| m.rise_time,
                     ex(|m| m.rise_time).unwrap_or_else(||
                         if underdamped { "–".into() } else { tau.map(|t| fmt(2.197 * t)).unwrap_or("–".into()) })),
                    ("peak value", |m| m.peak, "–".into()),
                    ("peak time tp [s]", |m| m.peak_time, th_val(&|w, z| std::f64::consts::PI / wd(w, z))),
                    ("overshoot Mp [%]", |m| m.overshoot_pct,
                     th_val(&|_, z| 100.0 * (-z * std::f64::consts::PI / (1.0 - z * z).sqrt()).exp())),
                    ("settling time 2 % [s]", |m| m.settling_time,
                     ex(|m| m.settling_time).unwrap_or_else(|| match (wn, zeta, tau) {
                         (Some(w), Some(z), _) if z > 0.0 => fmt(4.0 / (z * w)),
                         (_, _, Some(t)) => fmt(4.0 * t),
                         _ => "–".into(),
                     })),
                    ("time to 63.2 % [s]", |m| m.tau63, ex(|m| m.tau63).unwrap_or_else(|| tau.map(fmt).unwrap_or("–".into()))),
                    ("ζ (from overshoot)", |m| m.zeta_est, zeta.map(fmt).unwrap_or("–".into())),
                    ("ωn (from overshoot) [rad/s]", |m| m.wn_est, wn.map(fmt).unwrap_or("–".into())),
                ];
                let body = rows.into_iter().map(|(name, f, theory)| {
                    let mut row = vec![Cell::from(name), Cell::from(opt_fmt(f(&m)))];
                    if let Some(ml) = &ml {
                        row.push(Cell::from(opt_fmt(f(ml))));
                    }
                    if let Some(lg) = &long {
                        row.push(Cell::from(opt_fmt(f(lg))));
                    }
                    row.push(Cell::from(theory));
                    row
                }).collect();
                it.push(table(&header, body));
                it.push(Item::Note("Theory column (second order):".into()));
                it.push(Item::Tex(r"M_p = e^{-\zeta\pi/\sqrt{1-\zeta^{2}}},\quad t_p = \frac{\pi}{\omega_d},\quad \omega_d = \omega_n\sqrt{1-\zeta^{2}},\quad t_s \approx \frac{4}{\zeta\omega_n}".into()));
                it.push(Item::Note("First order:".into()));
                it.push(Item::Tex(r"t_r \approx 2.2\,\tau,\quad t_s \approx 4\,\tau,\quad y(\tau) = 0.632\,y_\infty".into()));
                if exact.is_some() {
                    let (tm, te) = (tau.unwrap_or(f64::NAN), th.and_then(|t| t.info("tau_e")).unwrap_or(f64::NAN));
                    it.push(Item::Note(format!("This model has two time constants (τm = {} s, τe = {} s), so the theory column's \
                        rise, settling and 63.2 % times come from the step response of its analytical G(s) with both; the \
                        first-order formulas with τm alone give {} s, {} s and {} s.", fmt(tm), fmt(te), fmt(2.197 * tm), fmt(4.0 * tm), fmt(tm))));
                }
            }
            "Free response" | "Impulse" => {
                let m = core::free_response_metrics(&r.t, &r.y, tstart);
                let ml = ylin.map(|y| core::free_response_metrics(&r.t, y, tstart));
                let th_delta = match zeta { Some(z) if z < 1.0 => fmt(2.0 * std::f64::consts::PI * z / (1.0 - z * z).sqrt()), _ => "–".into() };
                let th_td = match (wn, zeta) { (Some(w), Some(z)) if z < 1.0 => fmt(2.0 * std::f64::consts::PI / (w * (1.0 - z * z).sqrt())), _ => "–".into() };
                let rows: Vec<(&str, fn(&Metrics) -> Option<f64>, String)> = vec![
                    ("log decrement δ", |m| m.log_decrement, th_delta),
                    ("damped period Td [s]", |m| m.period, th_td),
                    ("ζ = δ/√(4π²+δ²)", |m| m.zeta_est, zeta.map(fmt).unwrap_or("–".into())),
                    ("ωn = 2π/(Td√(1−ζ²)) [rad/s]", |m| m.wn_est, wn.map(fmt).unwrap_or("–".into())),
                    ("final value", |m| m.final_value, "–".into()),
                ];
                let body = rows.into_iter().map(|(name, f, theory)| {
                    let mut row = vec![Cell::from(name), Cell::from(opt_fmt(f(&m)))];
                    if let Some(ml) = &ml {
                        row.push(Cell::from(opt_fmt(f(ml))));
                    }
                    row.push(Cell::from(theory));
                    row
                }).collect();
                it.push(table(&header, body));
                if m.log_decrement.is_none() {
                    it.push(Item::Note("Fewer than two oscillation peaks: the system is (nearly) critically or over-damped, \
                                         or no initial condition was set. Set q₀ for a free response.".into()));
                }
            }
            _ => {
                let mx = r.y.iter().cloned().fold(f64::MIN, f64::max);
                let mn = r.y.iter().cloned().fold(f64::MAX, f64::min);
                let mut rows = vec![vec![Cell::from("max y"), fmt(mx).into()], vec![Cell::from("min y"), fmt(mn).into()],
                                    vec![Cell::from("peak-to-peak"), fmt(mx - mn).into()]];
                if let Some(y) = ylin {
                    let mx = y.iter().cloned().fold(f64::MIN, f64::max);
                    let mn = y.iter().cloned().fold(f64::MAX, f64::min);
                    rows[0].push(fmt(mx).into());
                    rows[1].push(fmt(mn).into());
                    rows[2].push(fmt(mx - mn).into());
                }
                for r in &mut rows {
                    r.push("–".into());
                }
                it.push(table(&header, rows));
            }
        }
        if let Some(y) = ylin {
            let err = r.y.iter().zip(y).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
            let span = r.y.iter().cloned().fold(f64::MIN, f64::max) - r.y.iter().cloned().fold(f64::MAX, f64::min);
            let rel = if span > 1e-12 { err / span } else { err };
            let msg = format!("max |y_MuJoCo − y_linear| = {} ({:.2} % of the output range)", fmt(err), 100.0 * rel);
            it.push(if rel < 0.02 { Item::Good(msg) } else if rel < 0.1 { Item::Warn(msg) } else {
                Item::Bad(msg + " — nonlinear effects dominate")
            });
        }
        it
    }

    pub(super) fn view_mut(&mut self) -> &mut View3D {
        &mut self.view
    }

    /// The input signal's shape for the diagram's source block icon.
    fn source_icon(&self) -> Signal {
        let wave = match core::INPUT_KINDS[self.kind] {
            "Step" => Wave::Step,
            "Impulse" => Wave::Pulse,
            "Ramp" => Wave::Ramp,
            "Sine" => Wave::Sine,
            "Square" => Wave::Square,
            _ => Wave::Off,
        };
        Signal { wave, base: 0.0, amp: self.amp, t0: self.t0, period: 1.0 / self.freq.max(1e-9), width: 0.0 }
    }

    /// Settings of the input signal u(t) (the diagram's source block). Returns true when changed.
    fn input_props(ui: &mut Ui, kind_i: &mut usize, amp: &mut f64, t0: &mut f64, freq: &mut f64) -> bool {
        let mut ch = false;
        ui.label(RichText::new("Input signal u(t)").size(15.0).strong().color(pal().heading));
        small_hint(ui, "Drives the plant's selected input (actuator). 'Free response': no input, the system starts from \
                        its initial conditions (left panel).");
        ui.horizontal_wrapped(|ui| {
            for (i, k) in core::INPUT_KINDS.iter().enumerate() {
                ch |= ui.selectable_value(kind_i, i, *k).changed();
            }
        });
        egui::Grid::new("time_input").num_columns(2).show(ui, |ui| {
            let kind = core::INPUT_KINDS[*kind_i];
            if kind != "Free response" {
                ch |= num_row(ui, if kind == "Impulse" { "Area ∫u dt" } else { "Amplitude" }, amp, 0.05, -1e6..=1e6, "");
                ch |= num_row(ui, "Start time", t0, 0.01, 0.0..=1e4, " s");
            }
            if kind == "Sine" || kind == "Square" {
                ch |= num_row(ui, "Frequency", freq, 0.01, 0.001..=1e3, " Hz");
            }
        });
        ch
    }

    /// `deco` draws the workspace's shared parts: the header at the top of the controls and the
    /// graph-tab strip above the plots.
    pub fn ui(&mut self, ui: &mut Ui, shared: &mut Shared, diagram: &mut super::response::DiagramResponse,
              deco: &mut dyn FnMut(&mut Ui, Slot)) {
        let mut rerun = false;
        // the system card sits in the block diagram (plant block); keep up with the shared model always
        self.sys.sync(&shared.registry, &mut shared.model);
        // (the page may just have loaded another plant: its own inputs and outputs)
        shared.pick.follow(&shared.registry, &shared.model);
        if self.sys.generation != self.seen_gen {
            self.seen_gen = self.sys.generation;
            self.on_plant(&shared.registry);
            rerun |= self.auto;
        }
        // WP2: the KinetusLab diagram as a whole (closed loop), unless Plant only is chosen
        if shared.pick.whole() {
            self.whole = true;
            return diagram.time_page(ui, shared, deco, &mut self.sys, &mut self.view);
        }
        if std::mem::take(&mut self.whole) {
            diagram.leave();
            // the same plant again: only the 3-D view is new
            if let Some(p) = self.sys.plant.clone() {
                self.view.set_plant(&p);
                if self.sys.sel == super::common::SysSel::Builder {
                    self.ic.seed_if_new(&p, &shared.registry);
                }
            }
            rerun |= self.auto;
        }
        rerun |= self.io.take(&shared.pick.plant) && self.auto;
        if super::common::io_guard(ui, shared, &mut self.sys, false, deco) {
            return;
        }
        if self.spec.rev != self.seen_rev {
            self.seen_rev = self.spec.rev;
            rerun |= self.auto;
        }
        if std::mem::take(&mut self.duration_set) {
            rerun |= self.auto;
        }
        if shared.timing.record_dt != self.record_dt {
            self.record_dt = shared.timing.record_dt;
            rerun |= self.auto;
        }
        let last = shared.registry.last_run.clone().filter(|_| self.sys.sel == super::common::SysSel::Builder);
        self.compare(shared, last.as_deref());
        let mut plant_changed = false;
        controls_panel(ui, "work_controls", |ui| {
            deco(ui, Slot::Header);
            plant_changed = self.sys.ui(ui, &shared.registry, &mut shared.model);
            self.sys.mechanics_note(ui, &shared.registry, shared.pick.whole_possible());
            shared.pick.picture(ui, super::pick::PageUse::All);
            small_hint(ui, "Click a block in the diagram (top right) to change the input or a disturbance.");
            ui.separator();
            rerun |= self.ic.ui(ui, "time", "Initial conditions") && self.auto;
            ui.separator();
            ui.heading("Comparison");
            egui::ComboBox::from_id_salt("time_lin").selected_text(format!("Linear: {}", LIN_CHOICES[self.lin]))
                .show_ui(ui, |ui| {
                    for (i, k) in LIN_CHOICES.iter().enumerate() {
                        rerun |= ui.selectable_value(&mut self.lin, i, *k).changed() && self.auto;
                    }
                });
            ui.horizontal(|ui| {
                ui.checkbox(&mut self.keep, "Keep previous runs").on_hover_text("Each run keeps the runs before it (up to 8), to compare");
                if ui.small_button("Clear").clicked() {
                    self.runs.clear();
                }
            });
            ui.checkbox(&mut self.auto, "Re-run on every change");
            if self.sys.sel == super::common::SysSel::Builder {
                ui.separator();
                self.cmp.ui(ui, last.as_deref(), &mut shared.pick.show_run);
            }
        });
        let last = last.filter(|_| shared.pick.show_run);

        let mut changed = false;
        let io0 = (self.io.i_in, self.io.i_out);
        self.spec.r_open = self.source_icon();
        let mut head_run = false;
        egui::CentralPanel::default().show(ui, |ui| {
            let view = &mut self.view;
            let (sys, spec, io, info, summary) = (&mut self.sys, &mut self.spec, &mut self.io, &self.info, &self.summary);
            let timing = &mut shared.timing;
            let (duration, kind, amp, t0, freq) = (&mut self.duration, &mut self.kind, &mut self.amp, &mut self.t0, &mut self.freq);
            let head_run = &mut head_run;
            let right = |ui: &mut Ui| {
                let plant_dt = sys.plant.as_ref().map(|p| p.dt).unwrap_or(0.0);
                let (ch, go) = ld::header_run(ui, Some(("Simulate the open loop: u(t) drives the plant for the simulation time", true)),
                                              "○ Open-loop response", "No controller: the input signal u(t) drives the plant",
                                              duration, "Length of the simulation", None, timing, plant_dt);
                changed |= ch;
                *head_run |= go;
                ui.add_space(2.0);
                results_box(ui, summary, "time_summary");
                sys.math_link(ui);
                let (plant_name, inputs, outputs) = match &sys.plant {
                    Some(p) => (p.name.clone(), p.inputs.clone(), p.output_names()),
                    None => (String::new(), vec![], vec![]),
                };
                let (ins, outs) = ([io.i_in], [io.i_out]);
                let ports = Ports {
                    source: "u(t)", plant: &plant_name, inputs: &inputs, outputs: &outputs, ins: &ins,
                    outs: &outs, multi: false, ctrl: ("", ""), ctrl_lamp: None, error_junction: false,
                };
                if let Some((i, o)) = ld::diagram(ui, spec, &ports) {
                    (io.i_in, io.i_out) = (i[0], o[0]);
                    changed = true;
                }
                ui.separator();
                if !matches!(spec.sel, Block::Plant | Block::Controller) { plant_block_selected(ui, false); }
                match spec.sel {
                    Block::Plant | Block::Controller => plant_block_selected(ui, true),
                    Block::Reference => changed |= TimeTab::input_props(ui, kind, amp, t0, freq),
                    _ => {
                        let names = (outputs.get(io.i_out).cloned().into_iter().collect::<Vec<_>>(),
                                     inputs.get(io.i_in).cloned().into_iter().collect::<Vec<_>>());
                        ld::signal_props(ui, spec, &ld::ChannelNames { outs: &names.0, ins: &names.1 });
                    }
                }
                ui.separator();
                show_info(ui, info, "time_info");
            };
            top_split_w(ui, "work", 0.45, 0.4, |ui, h| view.ui(ui, h, true), right);
            let cursor = self.view.time();
            let h = plot_height(ui, 2);
            let (h_y, h_u) = (h * 1.15, h * 0.85);
            let Some(r) = &self.cur else {
                ui.label("Press ▶ Run.");
                return;
            };
            // an unstable linear model would set the y range: draw it up to the edge of the MuJoCo
            // trace's range (+2 spans) and say where it leaves (as the Linearisation page does)
            let clipped = r.y_lin.as_ref().map(|(yl, _)| clip_linear(&r.t, &r.y, yl));
            let mut ys: Vec<&[f64]> = vec![&r.y];
            ys.extend(clipped.as_ref().map(|(y, _)| y.as_slice()));
            // the run's parameters above the plot, not in every legend entry (audit 2026-12-11 #10)
            if self.runs.is_empty() && !r.label.is_empty() {
                ui.label(RichText::new(format!("MuJoCo run: {}", r.label)).small().weak());
            }
            self.cmp.line(ui, last.as_deref());
            Plot::new("time_y").height(h_y).legend(plot_legend()).link_axis("time_link", [true, false])
                .link_cursor("time_link", [true, false]).axes().pad_flat(&ys)
                .x_axis_label("t [s]").y_axis_label(r.y_label.clone())
                .show(ui, |pu| {
                    if let Some(o) = last.as_ref().and_then(|x| x.signal(&r.out_name)) {
                        super::last_run::draw(pu, o, &r.y, r.t.last().copied().unwrap_or(0.0));
                    }
                    for (k, old) in self.runs.iter().enumerate() {
                        let c = pal().runs[k % pal().runs.len()];
                        pu.line(Line::new(old.label.clone(), pts(&old.t, &old.y)).color(c.gamma_multiply(0.75)).width(1.3));
                    }
                    // one legend vocabulary on every page (audit 2026-12-11 #10): "MuJoCo" for the run,
                    // "model G(s)" for the comparison; the parameters only to tell runs apart
                    let run = if self.runs.is_empty() { "MuJoCo".to_string() } else { format!("MuJoCo ({})", r.label) };
                    pu.line(Line::new(run, pts(&r.t, &r.y)).color(pal().mj).width(2.2));
                    if let (Some((_, src)), Some((yl, leaves))) = (&r.y_lin, &clipped) {
                        let model = if *src == "analytical" { "model G(s)".to_string() } else { format!("model G(s), {src}") };
                        let name = match leaves {
                            Some(t) => format!("{model}, leaves the plot at t = {} s", fmt(*t)),
                            None => model,
                        };
                        let n = yl.len().min(r.t.len());
                        pu.line(Line::new(name, pts(&r.t[..n], &yl[..n])).color(pal().th).width(1.8)
                            .style(LineStyle::dashed_loose()));
                    }
                    if let Some(t) = cursor {
                        pu.vline(VLine::new("", t).color(pal().cursor).width(1.0));
                    }
                });
            ui.add_space(4.0);
            Plot::new("time_u").height(h_u).legend(plot_legend()).link_axis("time_link", [true, false])
                .link_cursor("time_link", [true, false]).axes().pad_flat(&[&r.u, &r.d]).include_y(0.0)
                .x_axis_label("t [s]").y_axis_label(format!("u: {}", r.u_label))
                .show(ui, |pu| {
                    if let Some(o) = last.as_ref().and_then(|x| x.drive(&r.in_name)) {
                        super::last_run::draw(pu, o, &r.u, r.t.last().copied().unwrap_or(0.0));
                    }
                    pu.line(Line::new("input u", pts(&r.t, &r.u)).color(pal().u).width(1.8));
                    if r.d.iter().any(|v| *v != 0.0) {
                        pu.line(Line::new("disturbance d_in", pts(&r.t, &r.d)).color(pal().th).width(1.2));
                    }
                    if let Some(t) = cursor {
                        pu.vline(VLine::new("", t).color(pal().cursor).width(1.0));
                    }
                });
        });
        // the plant block in the diagram picks the input and output too: for all pages
        if (self.io.i_in, self.io.i_out) != io0 {
            shared.pick.plant.choose(self.io.i_in, self.io.i_out);
        }
        if plant_changed || self.sys.generation != self.seen_gen {
            self.seen_gen = self.sys.generation;
            self.on_plant(&shared.registry);
            changed = true;
        }
        if (changed && self.auto) || rerun || head_run {
            self.run(shared);
        }
    }
}

/// The linear trace `yl` cut where it leaves the MuJoCo trace's range `y` by more than two spans:
/// the points up to there plus one on the edge, and the time it leaves (None when it stays).
pub fn clip_linear(t: &[f64], y: &[f64], yl: &[f64]) -> (Vec<f64>, Option<f64>) {
    let fin = y.iter().cloned().filter(|v| v.is_finite());
    let lo = fin.clone().fold(f64::MAX, f64::min);
    let hi = fin.fold(f64::MIN, f64::max);
    if lo > hi {
        return (yl.to_vec(), None);
    }
    let span = (hi - lo).max(1e-6);
    let (a, b) = (lo - 2.0 * span, hi + 2.0 * span);
    match yl.iter().position(|v| !v.is_finite() || *v < a || *v > b) {
        None => (yl.to_vec(), None),
        Some(k) => {
            let mut out = yl[..k].to_vec();
            out.push(if yl[k].is_finite() && yl[k] < a { a } else { b });
            (out, t.get(k).copied())
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn unstable_linear_trace_is_clipped() {
        let t: Vec<f64> = (0..100).map(|k| k as f64 * 0.01).collect();
        let y: Vec<f64> = t.iter().map(|t| 0.1 * t).collect();             // MuJoCo: 0 … 0.099
        let yl: Vec<f64> = t.iter().map(|t| 0.01 * (5.0 * t).exp()).collect();
        let (c, leaves) = super::clip_linear(&t, &y, &yl);
        let tl = leaves.expect("leaves");
        assert!(tl > 0.5 && tl < 0.99, "{tl}");
        assert!(c.iter().all(|v| *v <= 0.099 + 2.0 * 0.099 + 1e-12));
        let (c2, l2) = super::clip_linear(&t, &y, &y);
        assert!(l2.is_none() && c2.len() == y.len());
    }

    #[test]
    fn editor_error_line() {
        assert_eq!(crate::gui::tab_editor::error_line("XML Error: unrecognized attribute 'mas'\nElement 'geom', line 12"), Some(12));
        assert_eq!(crate::gui::tab_editor::error_line("no line here"), None);
    }
}
