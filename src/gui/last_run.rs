//! The last ▶ Run of KinetusLab behind the curves of the Analysis window (user, 2026-12-29, step 3 of the
//! link between the two windows), and why the two differ: the run follows the diagram's own sources from
//! t = 0, the analysis puts one test signal on one input.

use std::collections::HashMap;

use eframe::egui::{self, Ui};
use egui_plot::{Line, LineStyle, PlotPoints, PlotUi};

use super::common::small_hint;
use super::diagram_pic::same_signal;
use super::tab_scape::normalized;
use super::theme::pal;
use crate::core::fmt;
use crate::scape::{field_diff, source_start, source_value, BKind, Diagram, SimOut};

/// Who ran the model.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum By {
    KinetusLab,
    Julia,
    Arduino,
}

/// The signals a finished run recorded, and the diagram it ran.
pub struct LastRun {
    /// "run 2 · Kd: k 0 → 0.05"
    pub label: String,
    pub by: By,
    pub t: Vec<f64>,
    traces: Vec<(String, Vec<f64>)>,
    /// without positions and routes ([`normalized`])
    ran: Diagram,
    flat: Diagram,
    /// actuator → the Scope signal that drives it
    drives: HashMap<String, String>,
}

/// A run keeps at most about this many samples here (a plot draws 4000).
const KEEP: usize = 20_000;

impl LastRun {
    /// None: the run recorded nothing.
    pub fn new(label: &str, out: &SimOut, ran: &Diagram, by: By) -> Option<LastRun> {
        let n = out.t.len();
        if n < 2 || out.scopes.is_empty() {
            return None;
        }
        let step = n.div_ceil(KEEP).max(1);
        let thin = |v: &[f64]| -> Vec<f64> {
            let m = v.len().min(n);
            let mut w: Vec<f64> = v[..m].iter().step_by(step).copied().collect();
            if m > 0 && (m - 1) % step != 0 {
                w.push(v[m - 1]);
            }
            w
        };
        let mut traces: Vec<(String, Vec<f64>)> = vec![];
        for (name, _, v) in out.scopes.iter().flat_map(|s| &s.traces) {
            if !traces.iter().any(|t| t.0 == *name) {
                traces.push((name.clone(), thin(v)));
            }
        }
        let (flat, names) = ran.flat_names();
        let drives = flat.physics("m").map(|p| p.actuators).unwrap_or_default().into_iter().filter_map(|(b, port, an)| {
            let s = flat.signal_name(flat.source_of(&crate::scape::PortRef::new(b, &port))?);
            Some((an, names.get(&s).cloned().unwrap_or(s)))
        }).collect();
        Some(LastRun { label: label.to_string(), by, t: thin(&out.t), traces, ran: ran.clone(), flat, drives })
    }

    /// What the run recorded of the signal `name` (None: it is on no Scope).
    pub fn signal(&self, name: &str) -> Option<(&[f64], &[f64])> {
        let y = &self.traces.iter().find(|t| same_signal(&t.0, name))?.1;
        let n = y.len().min(self.t.len());
        Some((&self.t[..n], &y[..n]))
    }

    /// The signal of the source block `name` in the run: recorded, or known from its block.
    pub fn source(&self, name: &str) -> Option<(Vec<f64>, Vec<f64>)> {
        if let Some((t, y)) = self.signal(name) {
            return Some((t.to_vec(), y.to_vec()));
        }
        let end = *self.t.last()?;
        match self.flat.by_name(name)?.kind {
            BKind::Step { t0, y0, y1 } if t0 > 0.0 && t0 < end => Some((vec![0.0, t0, t0, end], vec![y0, y0, y1, y1])),
            BKind::Step { t0, y0, y1 } => Some((vec![0.0, end], vec![if t0 <= 0.0 { y1 } else { y0 }; 2])),
            BKind::Constant { v } => Some((vec![0.0, end], vec![v; 2])),
            _ => None,
        }
    }

    /// The signal that drove the actuator `name` in the run, when a Scope has it.
    pub fn drive(&self, name: &str) -> Option<(&[f64], &[f64])> {
        self.signal(self.drives.get(name)?)
    }

    fn end(&self) -> f64 {
        self.t.last().copied().unwrap_or(0.0)
    }

    /// "The last ▶ Run", or who else ran the model.
    fn who(&self) -> &'static str {
        match self.by {
            By::KinetusLab => "▶ Run",
            By::Julia => "Julia's run",
            By::Arduino => "the run on the Arduino",
        }
    }

    /// What is different in the model `now` and in how it was run.
    fn model_reasons(&self, now: &Diagram, end: f64) -> Vec<String> {
        let mut v = vec![];
        let (mut a, mut b) = (self.ran.clone(), normalized(now));
        // these do not change a curve
        (a.stop_time, a.next_id, a.card, a.arduino) = (b.stop_time, b.next_id, b.card.clone(), b.arduino.clone());
        (a.scope_styles, b.scope_styles) = Default::default();
        let mut diff = field_diff(&a, &b);
        if !diff.is_empty() {
            let more = if diff.len() > 3 { ", …" } else { "" };
            diff.truncate(3);
            v.push(format!("The model was changed after that run: {}{more}.", diff.join(", ")));
        } else if a != b {
            v.push("Blocks or wires were changed after that run.".into());
        }
        match self.by {
            By::KinetusLab => {}
            By::Julia => v.push("Julia ran the model: its script decides the controller and the time step.".into()),
            By::Arduino => v.push("That run was on the Arduino, with the real board in the loop.".into()),
        }
        if self.end() < end * (1.0 - 1e-6) {
            v.push(format!("That run ended at t = {} s.", fmt(self.end())));
        }
        v
    }

    /// Why the whole diagram's step response differs from the run: `now` is the diagram, `tests` the steps
    /// (one run each), `end` the end of the analysis. Empty: it is the same experiment.
    pub fn why_whole(&self, now: &Diagram, tests: &[Test], end: f64) -> Vec<String> {
        let mut v = vec![];
        if let [i] = tests {
            let kind = self.flat.by_name(&i.input).map(|b| &b.kind);
            let near = |a: f64, b: f64| (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.0);
            let same = match kind {
                // a step at or before 0 is there from the start
                Some(BKind::Step { t0, y0, y1 }) if *t0 > 0.0 => near(*t0, i.t0) && near(*y0, i.v0) && near(*y1, i.v0 + i.amp),
                Some(k) => i.amp == 0.0 && steady(k, end) && source_value(k).is_some_and(|x| near(x, i.v0)),
                None => false,
            };
            if !same {
                let there = kind.map_or("was not in the model".into(), source_text);
                v.push(format!("Input: in {}, {} {there}; here it steps from {} to {} at t = {} s.", self.who(), i.input,
                               fmt(i.v0), fmt(i.v0 + i.amp), fmt(i.t0)));
            }
        } else {
            v.push(format!("Here each input steps in a run of its own; in {}, all sources act together.", self.who()));
        }
        let moving: Vec<&str> = self.flat.blocks.iter().filter(|b| source_start(&b.kind).is_some() && !steady(&b.kind, self.end()))
            .map(|b| b.name.as_str()).filter(|n| !tests.iter().any(|i| i.input == *n)).collect();
        if !moving.is_empty() {
            v.push(format!("{} moved in {}; here {} at t = 0.", moving.join(", "), self.who(),
                           if moving.len() > 1 { "they keep their values" } else { "it keeps its value" }));
        }
        v.extend(self.model_reasons(now, end));
        v
    }

    /// Why the plant's own response differs from the run (it always does: the diagram drives the plant there).
    pub fn why_plant(&self, now: &Diagram, input: &str, other_start: bool, disturbed: bool, end: f64) -> Vec<String> {
        let mut v = vec![];
        if !input.is_empty() {
            v.push(match self.drives.get(input) {
                Some(s) => format!("Input: in {}, the diagram drives {input} (by {s}); here only this page's u(t) does, without the controller.", self.who()),
                None => format!("Input: in {}, nothing drives {input}; here this page's u(t) does.", self.who()),
            });
        }
        if other_start {
            v.push("The start is another one (Initial conditions).".into());
        }
        if disturbed {
            v.push("A disturbance d acts here.".into());
        }
        v.extend(self.model_reasons(now, end));
        v
    }

    /// The largest distance between the run and the curve (t, y), as a share of the curve's range, where
    /// both exist.
    pub fn gap(&self, name: &str, t: &[f64], y: &[f64]) -> Option<f64> {
        let (rt, ry) = self.signal(name)?;
        let n = t.len().min(y.len());
        let (lo, hi) = range(&y[..n])?;
        let mut k = 0;
        let mut g: Option<f64> = None;
        for (x, v) in rt.iter().zip(ry) {
            if n < 2 || *x > t[n - 1] || *x < t[0] {
                continue;
            }
            while k + 2 < n && t[k + 1] <= *x {
                k += 1;
            }
            let h = t[k + 1] - t[k];
            let f = if h > 0.0 { y[k] + (y[k + 1] - y[k]) * (x - t[k]) / h } else { y[k] };
            g = Some(g.unwrap_or(0.0).max((v - f).abs()));
        }
        g.map(|g| g / (hi - lo).max(1e-9 * hi.abs().max(lo.abs())).max(1e-300))
    }
}

/// A test step of the analysis: from v0 by amp at t0.
#[derive(Clone, Debug, PartialEq)]
pub struct Test {
    pub input: String,
    pub v0: f64,
    pub amp: f64,
    pub t0: f64,
}

/// The source does not move up to the time `end`.
fn steady(k: &BKind, end: f64) -> bool {
    match k {
        BKind::Constant { .. } => true,
        BKind::Step { t0, y0, y1 } => y0 == y1 || *t0 <= 0.0 || *t0 >= end,
        BKind::Sine { amp, .. } => *amp == 0.0,
        BKind::Ramp { slope, t0 } => *slope == 0.0 || *t0 >= end,
        BKind::SigGen { amp, .. } => *amp == 0.0,
        k => k.fixed_source().is_some(),
    }
}

/// "steps from 0 to 0.3 at t = 1 s": what a source did in the run.
fn source_text(k: &BKind) -> String {
    match k {
        BKind::Step { t0, y0, y1 } if *t0 > 0.0 => format!("steps from {} to {} at t = {} s", fmt(*y0), fmt(*y1), fmt(*t0)),
        BKind::Sine { amp, freq, .. } => format!("is a sine (amplitude {}, {} Hz)", fmt(*amp), fmt(*freq)),
        BKind::Ramp { slope, t0 } => format!("is a ramp ({} per second from t = {} s)", fmt(*slope), fmt(*t0)),
        BKind::SigGen { amp, freq, .. } => format!("is a periodic signal (amplitude {}, {} Hz)", fmt(*amp), fmt(*freq)),
        k => format!("stays at {}", source_value(k).map_or("its value".into(), fmt)),
    }
}

fn range(y: &[f64]) -> Option<(f64, f64)> {
    let r = y.iter().filter(|v| v.is_finite()).fold((f64::MAX, f64::MIN), |a, v| (a.0.min(*v), a.1.max(*v)));
    (r.0 <= r.1).then_some(r)
}

/// The run's curve (t, y) up to `end`, cut where it is more than two ranges of the analysis curve `on` outside
/// it (so that a large run does not flatten the analysis): its pieces, and whether something was cut off. An
/// analysis curve that is flat beside the run sets no limit.
pub fn pieces(t: &[f64], y: &[f64], on: &[f64], end: f64) -> (Vec<Vec<[f64; 2]>>, bool) {
    let (mut a, mut b) = (f64::NEG_INFINITY, f64::INFINITY);
    if let (Some((lo, hi)), Some((rlo, rhi))) = (range(on), range(y)) {
        let s = hi - lo;
        if s > 1e-3 * (rhi - rlo) {
            (a, b) = (lo - 2.0 * s, hi + 2.0 * s);
        }
    }
    let n = t.len().min(y.len());
    let step = (n / 4000).max(1);
    let mut out: Vec<Vec<[f64; 2]>> = vec![];
    let mut cur: Vec<[f64; 2]> = vec![];
    let mut cut = false;
    let mut last: Option<[f64; 2]> = None;
    let mut add = |p: [f64; 2], last: &mut Option<[f64; 2]>| {
        let ok = |v: f64| (a..=b).contains(&v);
        // where the line between two samples meets a limit
        let meet = |p: [f64; 2], q: [f64; 2], lim: f64| [p[0] + (q[0] - p[0]) * (lim - p[1]) / (q[1] - p[1]), lim];
        let lim = |v: f64| if v < a { a } else { b };
        match *last {
            _ if !p[1].is_finite() => out.push(std::mem::take(&mut cur)),
            Some(q) if ok(q[1]) != ok(p[1]) => {
                cut = true;
                if ok(p[1]) {
                    cur.extend([meet(q, p, lim(q[1])), p]);
                } else {
                    cur.push(meet(q, p, lim(p[1])));
                    out.push(std::mem::take(&mut cur));
                }
            }
            _ if ok(p[1]) => cur.push(p),
            // both outside
            _ => cut = true,
        }
        *last = p[1].is_finite().then_some(p);
    };
    for i in (0..n).step_by(step).chain((n > 0 && (n - 1) % step != 0).then(|| n - 1)) {
        if t[i] > end * (1.0 + 1e-9) {
            break;
        }
        add([t[i], y[i]], &mut last);
    }
    out.push(cur);
    out.retain(|p| p.len() > 1);
    (out, cut)
}

/// Draw the run's curve `r` (t, y) dotted, under the analysis curve `on`, up to `end`.
pub fn draw(pu: &mut PlotUi<'_>, r: (&[f64], &[f64]), on: &[f64], end: f64) {
    let (ps, cut) = pieces(r.0, r.1, on, end);
    let name = if cut { "last ▶ Run (partly off the plot)" } else { "last ▶ Run" };
    for p in ps {
        pu.line(Line::new(name, PlotPoints::from(p)).color(pal().muted.gamma_multiply(0.8)).width(1.5).style(LineStyle::dotted_dense()));
    }
}

/// Under the test signal's settings: *Show the last ▶ Run*, and why it differs from the page's curve.
pub struct Compare {
    /// what the reasons were worked out for (run, model, page's own run …)
    pub key: Vec<u64>,
    pub why: Vec<String>,
    /// the outputs the run did not record
    pub missing: Vec<String>,
    /// the largest distance of the two curves (a share of the range)
    pub gap: Option<f64>,
}

impl Default for Compare {
    fn default() -> Self {
        Compare { key: vec![], why: vec![], missing: vec![], gap: None }
    }
}

impl Compare {
    pub fn ui(&self, ui: &mut Ui, run: Option<&LastRun>, show: &mut bool) {
        ui.heading("Compare with ▶ Run");
        ui.add_enabled(run.is_some(), egui::Checkbox::new(show, "Show the last ▶ Run"))
            .on_hover_text("Draw the last run of the KinetusLab diagram behind this page's curve (dotted)")
            .on_disabled_hover_text("Press ▶ Run in KinetusLab first");
        let Some(run) = run else {
            small_hint(ui, "No run yet. Press ▶ Run in KinetusLab: its curve then appears here behind this page's.");
            return;
        };
        if !*show {
            return;
        }
        for l in self.lines(run) {
            small_hint(ui, &l);
        }
    }

    /// The lines under the tick box.
    pub fn lines(&self, run: &LastRun) -> Vec<String> {
        let mut v = vec![];
        let who = match run.by { By::KinetusLab => run.label.clone(), By::Julia => "Julia's run".into(), By::Arduino => format!("{}, on the Arduino", run.label) };
        if !self.missing.is_empty() {
            v.push(format!("{who} did not record {}: put the signal on a Scope and press ▶ Run again.", self.missing.join(", ")));
        }
        let Some(gap) = self.gap else { return v };
        if gap < 0.01 {
            v.push(format!("Dotted: {who}. It gives the same curve{}.", if self.why.is_empty() { ": the same model and the same input" } else { "" }));
        } else if self.why.is_empty() {
            v.push(format!("Dotted: {who}. The same model and the same input, but the curves differ by up to {} % of the range.", fmt((gap * 100.0).round())));
        } else {
            v.push(format!("Dotted: {who}. It differs because:"));
        }
        if gap >= 0.01 {
            v.extend(self.why.iter().map(|w| format!("•  {w}")));
        }
        v
    }

    /// One line over the plots: which run is dotted, and the first reason; all of them on hover.
    pub fn line(&self, ui: &mut Ui, run: Option<&LastRun>) {
        let Some(run) = run else { return };
        let v = self.lines(run);
        let Some(first) = v.first() else { return };
        let t = match v.get(1) {
            Some(w) if self.gap.is_some() && self.missing.is_empty() => format!("{} {}", first.trim_end_matches(" It differs because:"), w.trim_start_matches("•  ")),
            _ => first.clone(),
        };
        ui.horizontal(|ui| {
            // clear of the plot's axis name, which may be longer than the plot is high
            ui.add_space(58.0);
            ui.add(egui::Label::new(egui::RichText::new(t).small().color(pal().muted)).truncate())
                .on_hover_text(v.join("\n"));
        });
    }

    /// The outputs `outs` = (name, t, y) of the page beside the run's.
    pub fn measure(&mut self, run: &LastRun, outs: &[(&str, &[f64], &[f64])]) {
        self.missing = vec![];
        self.gap = None;
        for (name, t, y) in outs {
            match run.gap(name, t, y) {
                Some(g) => self.gap = Some(self.gap.unwrap_or(0.0).max(g)),
                None if run.signal(name).is_none() && !self.missing.iter().any(|m| m == name) => self.missing.push(name.to_string()),
                None => {}
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A run far outside the analysis curve is cut at two ranges from it, on the line between its samples; beside
    /// a flat curve it is drawn whole; samples after the end and blanks are left out.
    #[test]
    fn a_large_run_is_cut_at_the_plot() {
        let t: Vec<f64> = (0..5).map(f64::from).collect();
        let y = [0.0, 1.0, 5.0, 1.0, 0.0];
        let (p, cut) = pieces(&t, &y, &[0.0, 1.0], 10.0);
        // the limit is 1 + 2·1 = 3, met at t = 1.5 and 2.5
        assert!(cut);
        assert_eq!(p, [vec![[0.0, 0.0], [1.0, 1.0], [1.5, 3.0]], vec![[2.5, 3.0], [3.0, 1.0], [4.0, 0.0]]]);
        let (p, cut) = pieces(&t, &y, &[0.5, 0.5], 10.0);
        assert!(!cut && p.len() == 1 && p[0].len() == 5);
        let (p, cut) = pieces(&t, &y, &[0.0, 4.0], 2.5);
        assert!(!cut && p == [vec![[0.0, 0.0], [1.0, 1.0], [2.0, 5.0]]]);
        let (p, _) = pieces(&t, &[0.0, 1.0, f64::NAN, 1.0, 0.0], &[0.0, 1.0], 10.0);
        assert_eq!(p.len(), 2);
        assert!(pieces(&[], &[], &[0.0], 1.0).0.is_empty());
    }

    /// What drove the plant in the run, and why its own response is another one.
    #[test]
    fn the_plant_alone_and_the_run() {
        let d = crate::scape::gallery().into_iter().find(|g| g.2.by_name("CartPendulum").is_some() && g.2.by_name("AnglePID").is_some()).unwrap().2;
        let mut e = d.clone();
        e.stop_time = 0.2;
        let out = e.simulate("m").unwrap();
        let r = LastRun::new("run 1", &out, &normalized(&e), By::KinetusLab).unwrap();
        let w = r.why_plant(&e, "CartPendulum.Force", false, false, 0.2);
        assert_eq!(w, ["Input: in ▶ Run, the diagram drives CartPendulum.Force (by AnglePID); here only this page's u(t) does, without the controller."]);
        assert!(r.signal("CartPendulum.CartPos").is_some() && r.signal("CartPendulum_CartPos").is_some() && r.signal("nothing").is_none());
        // the target steps at 1 s, after this short run
        assert_eq!(r.source("CartTarget").unwrap().1.last(), Some(&0.0));
        // a changed number is named, and the later end
        let k = e.by_name("AnglePID").unwrap().id;
        if let BKind::Pid { kp, .. } = &mut e.block_mut(k).unwrap().kind {
            *kp *= 2.0;
        }
        let w = r.why_plant(&e, "CartPendulum.Force", true, true, 1.0);
        assert!(w.len() == 5 && w[3].starts_with("The model was changed after that run: AnglePID: Kp ") && w[4] == "That run ended at t = 0.2 s.", "{w:?}");
    }
}
