//! The Control page's block diagram: reference → (controller) → input disturbance → plant →
//! output disturbance → y, open loop (free run) or closed loop. The blocks are clickable: the
//! reference and the two disturbances are edited here, the plant's input and output ports pick the
//! loop signals, and the page shows the plant's system card or the controller's settings.

use std::f64::consts::PI;

use eframe::egui::{self, Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Shape, Stroke, StrokeKind, Ui, pos2, vec2};
use egui_plot::{Line, LineStyle, Plot, VLine};

use super::common::*;
use crate::core::{LoopTrace, OutKind, Plant};
use super::julia_run::RunTrace;

/// Shape of a test signal.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Wave {
    /// constant (reference) / none (disturbance)
    Off,
    Step,
    Square,
    Sine,
    Ramp,
    Pulse,
}

const REF_WAVES: [Wave; 5] = [Wave::Off, Wave::Step, Wave::Square, Wave::Sine, Wave::Ramp];
const DIST_WAVES: [Wave; 4] = [Wave::Off, Wave::Step, Wave::Pulse, Wave::Sine];

/// A signal of time: `base` before `t0`, then the wave on top of it.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Signal {
    pub wave: Wave,
    /// value before t0 (reference: initial value / offset)
    pub base: f64,
    /// step size, amplitude, or ramp slope [1/s]
    pub amp: f64,
    pub t0: f64,
    pub period: f64,
    /// pulse width [s]
    pub width: f64,
}

impl Signal {
    pub const fn off() -> Signal {
        Signal { wave: Wave::Off, base: 0.0, amp: 0.0, t0: 0.0, period: 2.0, width: 0.1 }
    }

    pub fn value(&self, t: f64) -> f64 {
        if self.wave == Wave::Off || t < self.t0 {
            return self.base;
        }
        let tt = t - self.t0;
        self.base + match self.wave {
            Wave::Off => 0.0,
            Wave::Step => self.amp,
            Wave::Square => if (tt / self.period).fract() < 0.5 { self.amp } else { 0.0 },
            Wave::Sine => self.amp * (2.0 * PI * tt / self.period).sin(),
            Wave::Ramp => self.amp * tt,
            Wave::Pulse => if tt < self.width { self.amp } else { 0.0 },
        }
    }

    /// The signal as a Julia expression in `t` (for scripts that run outside the app).
    pub fn julia(&self) -> String {
        let n = |x: f64| format!("{x:?}");
        let (b, a, t0, per) = (n(self.base), n(self.amp), n(self.t0), n(self.period));
        let tail = match self.wave {
            Wave::Off => return b,
            Wave::Step => a.clone(),
            Wave::Square => format!("(mod((t - {t0}) / {per}, 1.0) < 0.5 ? {a} : 0.0)"),
            Wave::Sine => format!("{a} * sin(2π * (t - {t0}) / {per})"),
            Wave::Ramp => format!("{a} * (t - {t0})"),
            Wave::Pulse => format!("(t - {t0} < {w} ? {a} : 0.0)", w = n(self.width)),
        };
        format!("(t < {t0} ? {b} : {b} + {tail})")
    }

    pub fn is_zero(&self) -> bool {
        self.base == 0.0 && (self.wave == Wave::Off || self.amp == 0.0)
    }

    /// One line describing the signal, e.g. "step 0.1 at t = 0.5 s".
    pub fn summary(&self, reference: bool) -> String {
        let g = crate::core::fmt;
        let base = if self.base != 0.0 { format!(" + {}", g(self.base)) } else { String::new() };
        match self.wave {
            Wave::Off if reference => format!("constant {}", g(self.base)),
            Wave::Off => "none".into(),
            Wave::Step => format!("step {} at t = {} s{base}", g(self.amp), g(self.t0)),
            Wave::Square => format!("square 0 ↔ {}, period {} s{base}", g(self.amp), g(self.period)),
            Wave::Sine => format!("sine ±{}, period {} s{base}", g(self.amp), g(self.period)),
            Wave::Ramp => format!("ramp {}/s from t = {} s{base}", g(self.amp), g(self.t0)),
            Wave::Pulse => format!("pulse {} for {} s at t = {} s", g(self.amp), g(self.width), g(self.t0)),
        }
    }

    fn name(&self, reference: bool) -> &'static str {
        match self.wave {
            Wave::Off if reference => "constant",
            Wave::Off => "none",
            Wave::Step => "step",
            Wave::Square => "square",
            Wave::Sine => "sine",
            Wave::Ramp => "ramp",
            Wave::Pulse => "pulse",
        }
    }
}

/// A clickable part of the diagram.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Block {
    Reference,
    Controller,
    Plant,
    DistIn,
    DistOut,
}

/// App-wide time settings (shown above the diagrams).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct Timing {
    /// MuJoCo's time step for every model [s]; 0 = each model's own
    pub physics_dt: f64,
    /// runs are recorded (plotted, exported) every this many seconds — at most once per sample [s]
    pub record_dt: f64,
    /// the user set `record_dt` (F277: the "finer than the physics step" note is for their value,
    /// not the page's own default)
    pub record_set: bool,
}

impl Default for Timing {
    fn default() -> Self {
        Timing { physics_dt: 0.0, record_dt: 0.001, record_set: false }
    }
}

/// What the Control page runs: the loop structure and its test signals (shared by the built-in
/// PID and the Julia script). A MIMO loop has several channels: the i-th loop output gets the
/// reference `refs[i]` and the output disturbance `d_out[i]`, the j-th loop input `d_in[j]`.
pub struct LoopSpec {
    pub closed: bool,
    /// open loop: the actuator command (in the actuator's units)
    pub r_open: Signal,
    /// closed loop: the set-points, one per loop output (in the output's units)
    pub refs: Vec<Signal>,
    pub d_in: Vec<Signal>,
    pub d_out: Vec<Signal>,
    /// the Control tab's loop: which of the plant's inputs / outputs it uses (sorted indices)
    pub ins: Vec<usize>,
    pub outs: Vec<usize>,
    port_names: (Vec<String>, Vec<String>),
    /// the channel whose signal the settings and the reference strip show
    pub ch: usize,
    /// length of a batch run [s]
    pub duration: f64,
    /// the controller's sampling time [s]
    pub ts: f64,
    /// the block whose settings are shown under the diagram
    pub sel: Block,
    /// increments whenever the loop or a signal changes (pages re-run on it)
    pub rev: u64,
    /// the plant the set-point preset was last chosen for
    preset_for: String,
}

/// "₁₂₃" for 123: channel subscripts.
pub fn sub(i: usize) -> String {
    i.to_string().chars().map(|c| char::from_u32(0x2080 + c.to_digit(10).unwrap_or(0)).unwrap_or(c)).collect()
}

impl LoopSpec {
    pub fn new() -> LoopSpec {
        LoopSpec {
            closed: true,
            r_open: Signal { wave: Wave::Step, base: 0.0, amp: 1.0, t0: 0.5, period: 4.0, width: 0.1 },
            refs: vec![Signal { wave: Wave::Step, base: 0.0, amp: 0.1, t0: 0.5, period: 4.0, width: 0.1 }],
            d_in: vec![Signal { t0: 3.0, ..Signal::off() }],
            d_out: vec![Signal { t0: 4.0, ..Signal::off() }],
            ins: vec![0],
            outs: vec![0],
            port_names: Default::default(),
            ch: 0,
            duration: 10.0,
            ts: 0.001,
            sel: Block::Plant,
            rev: 1,
            preset_for: String::new(),
        }
    }

    /// The Open-loop response tab's diagram: no controller, the input drives the plant.
    pub fn open() -> LoopSpec {
        LoopSpec { closed: false, duration: 5.0, ..LoopSpec::new() }
    }

    /// The reference of the current loop (closed loop: the first channel's).
    pub fn r(&self) -> Signal {
        if self.closed { self.refs[0] } else { self.r_open }
    }

    /// Make room for `n_out` output and `n_in` input channels (new ones start off: a new reference
    /// holds 0).
    pub fn ensure(&mut self, n_out: usize, n_in: usize) {
        let grow = |v: &mut Vec<Signal>, n: usize, t0: f64| {
            while v.len() < n.max(1) {
                v.push(Signal { t0, ..Signal::off() });
            }
        };
        grow(&mut self.refs, n_out, 0.5);
        grow(&mut self.d_out, n_out, 4.0);
        grow(&mut self.d_in, n_in, 3.0);
    }

    /// The signal of block `b` on channel `ch`.
    pub fn signal(&self, b: Block, ch: usize) -> Signal {
        match b {
            Block::Reference if !self.closed => self.r_open,
            Block::Reference => self.refs.get(ch).copied().unwrap_or(self.refs[0]),
            Block::DistIn => self.d_in.get(ch).copied().unwrap_or_else(Signal::off),
            Block::DistOut => self.d_out.get(ch).copied().unwrap_or_else(Signal::off),
            _ => Signal::off(),
        }
    }

    fn signal_mut(&mut self, b: Block, ch: usize) -> Option<&mut Signal> {
        self.ensure(ch + 1, ch + 1);
        match b {
            Block::Reference if !self.closed => Some(&mut self.r_open),
            Block::Reference => self.refs.get_mut(ch),
            Block::DistIn => self.d_in.get_mut(ch),
            Block::DistOut => self.d_out.get_mut(ch),
            _ => None,
        }
    }

    /// Keep the loop's ports valid for the plant `p`. A plant with other port names gets the default
    /// loop: its default input and output, or — with several actuators (MIMO) — every input and as
    /// many measured outputs. Returns true when the ports changed.
    pub fn sync_ports(&mut self, p: &Plant) -> bool {
        let names = (p.inputs.clone(), p.output_names());
        if names == self.port_names {
            let (ni, no) = (p.nu(), p.outputs.len());
            let ok = self.ins.iter().all(|&i| i < ni.max(1)) && self.outs.iter().all(|&o| o < no.max(1))
                && !self.ins.is_empty() && !self.outs.is_empty();
            if ok {
                return false;
            }
        }
        self.port_names = names;
        if p.nu() > 1 {
            self.ins = (0..p.nu()).collect();
            let sensors: Vec<usize> = p.outputs.iter().enumerate()
                .filter(|(_, o)| o.kind == OutKind::Sensor && !o.name.ends_with("_applied"))
                .map(|(i, _)| i).take(p.nu()).collect();
            // F165: actuator `<joint>_t` pairs with output `<joint>_q` when every name matches
            let named: Vec<usize> = p.inputs.iter().filter_map(|n| n.strip_suffix("_t")
                .and_then(|j| p.outputs.iter().position(|o| o.name == format!("{j}_q")))).collect();
            self.outs = if named.len() == p.nu() { named } else if sensors.len() >= 2 { sensors } else { vec![p.default_output] };
        } else {
            self.ins = vec![p.default_input.min(p.nu().saturating_sub(1))];
            self.outs = vec![p.default_output.min(p.outputs.len().saturating_sub(1))];
        }
        self.ch = 0;
        self.ensure(self.outs.len(), self.ins.len());
        self.rev += 1;
        true
    }

    /// A new port selection (from the diagram).
    pub fn set_ports(&mut self, ins: Vec<usize>, outs: Vec<usize>) {
        self.ins = ins;
        self.outs = outs;
        self.ensure(self.outs.len(), self.ins.len());
        self.rev += 1;
    }

    /// A new plant (`key` = its name and outputs): choose a sensible closed-loop set-point once —
    /// `setpoint` = Some(step size), or Some(0.0) for regulation (pendulums: hold upright).
    pub fn plant_preset(&mut self, key: &str, setpoint: Option<f64>) {
        if self.preset_for == key {
            return;
        }
        self.preset_for = key.to_string();
        if let Some(a) = setpoint {
            self.refs[0] = if a == 0.0 {
                Signal { wave: Wave::Off, base: 0.0, ..self.refs[0] }
            } else {
                Signal { wave: Wave::Step, base: 0.0, amp: a, t0: 0.5, ..self.refs[0] }
            };
            self.rev += 1;
        }
    }

    pub fn closed_label(&self) -> &'static str {
        if self.closed { "closed loop" } else { "open loop" }
    }
}

/// The plant and controller as the page sees them.
pub struct Ports<'a> {
    /// name of the input source block: "r(t)" (reference) or "u(t)" (input signal)
    pub source: &'a str,
    pub plant: &'a str,
    pub inputs: &'a [String],
    pub outputs: &'a [String],
    /// the loop's inputs and outputs (indices into `inputs` / `outputs`)
    pub ins: &'a [usize],
    pub outs: &'a [usize],
    /// several inputs and outputs can be ticked (MIMO); otherwise a click picks one
    pub multi: bool,
    /// controller block: name and second line ("PID" / "C(s)", "Julia" / "controller(t, y)")
    pub ctrl: (&'a str, &'a str),
    /// status lamp on the controller block (the Julia process)
    pub ctrl_lamp: Option<Color32>,
    /// draw the error junction e = r − y (PID); otherwise r and y both enter the controller
    pub error_junction: bool,
}

/// The title row above a diagram: what the page simulates and its times — the simulation time,
/// the controller's sampling time `ts` (closed loop only), MuJoCo's physics step and how often runs
/// are recorded (both app-wide, in `timing`; `plant_dt` is the model's current step). Returns true
/// when the simulation time, the sampling time or the record interval changed (a new physics step
/// rebuilds the model, which the pages notice anyway).
#[allow(clippy::too_many_arguments)]
pub fn header(ui: &mut Ui, title: &str, tip: &str, duration: &mut f64, time_tip: &str, ts: Option<&mut f64>,
              timing: &mut Timing, plant_dt: f64) -> bool {
    header_run(ui, None, title, tip, duration, time_tip, ts, timing, plant_dt).0
}

/// [`header`] with the page's ▶ Run at its start (audit 2026-12-11 #10: pinned in the page header,
/// next to the simulation time, not at the bottom of a scrolling column). `run` = (tooltip, enabled).
/// Returns (a setting changed, Run pressed or F5).
#[allow(clippy::too_many_arguments)]
pub fn header_run(ui: &mut Ui, run: Option<(&str, bool)>, title: &str, tip: &str, duration: &mut f64, time_tip: &str,
                  ts: Option<&mut f64>, timing: &mut Timing, plant_dt: f64) -> (bool, bool) {
    let mut ch = false;
    let mut go = false;
    ui.horizontal_wrapped(|ui| {
        super::common::toolbar_style(ui);
        if let Some((run_tip, enabled)) = run {
            go = ui.add_enabled_ui(enabled, |ui| run_button(ui, run_tip)).inner && enabled;
            ui.separator();
        }
        ui.label(RichText::new(title).size(16.0).strong().color(pal().heading)).on_hover_text(tip);
        ui.separator();
        keep_together(ui, 170.0);
        ui.horizontal(|ui| {
            ui.label("Simulation time");
            ch |= ui.add(super::common::time_drag(duration).range(0.1..=600.0))
                .on_hover_text(time_tip).changed();
        });
        if let Some(ts) = ts {
            ui.separator();
            ui.label("Sampling time Ts").on_hover_text("The controller runs every Ts and holds u in between (zero-order \
                                                   hold). Julia scripts read it as `Ts`.");
            let mut ms = *ts * 1e3;
            if ui.add(egui::DragValue::new(&mut ms).speed(0.05).range(0.01..=1000.0).max_decimals(3).suffix(" ms"))
                .on_hover_text("The controller's fixed sampling time").changed() {
                *ts = ms / 1e3;
                ch = true;
            }
            if plant_dt > 0.0 {
                let k = (*ts / plant_dt).round().max(1.0);
                if ((*ts / plant_dt) - k).abs() > 1e-6 {
                    ui.label(RichText::new(format!("→ {} ms", crate::core::fmt(k * plant_dt * 1e3))).small().color(pal().warn))
                        .on_hover_text("Ts is rounded to a whole number of physics steps");
                }
            }
        }
        ui.separator();
        // a value asked for outside 0.05–20 ms (typed, or MUJOCO_LAB_PHYSICS_DT) is limited: say so
        let clamp_id = egui::Id::new("physics_dt_limited");
        let want_ms = timing.physics_dt * 1e3;
        if timing.physics_dt > 0.0 && !(PHYS_MS_MIN..=PHYS_MS_MAX).contains(&want_ms) {
            ui.data_mut(|d| d.insert_temp(clamp_id, want_ms));
            timing.physics_dt = want_ms.clamp(PHYS_MS_MIN, PHYS_MS_MAX) / 1e3;
        }
        keep_together(ui, 200.0);
        ui.horizontal(|ui| {
            ui.label("Time step h");
            let mut ms = if timing.physics_dt > 0.0 { timing.physics_dt } else { plant_dt } * 1e3;
            let typed = std::cell::Cell::new(None::<f64>);
            let r = ui.add(egui::DragValue::new(&mut ms).speed(0.01).range(PHYS_MS_MIN..=PHYS_MS_MAX).max_decimals(3).suffix(" ms")
                .custom_parser(|t| { let v = crate::scape::eval_expr(t).ok(); typed.set(v); v }))
                .on_hover_text("MuJoCo's integration time step, for every model in the app (smaller: more accurate, \
                                slower); 0.05 to 20 ms");
            if r.changed() {
                timing.physics_dt = ms / 1e3;
                match typed.get() {
                    Some(v) if !(PHYS_MS_MIN..=PHYS_MS_MAX).contains(&v) => ui.data_mut(|d| { d.insert_temp(clamp_id, v); }),
                    _ => ui.data_mut(|d| d.remove::<f64>(clamp_id)),
                }
            }
            if timing.physics_dt > 0.0 && ui.small_button("↺").on_hover_text("Use each model's own time step").clicked() {
                timing.physics_dt = 0.0;
                ui.data_mut(|d| d.remove::<f64>(clamp_id));
            }
        });
        // outside the group so it wraps onto the next line instead of being cut off
        if let Some(v) = ui.data(|d| d.get_temp::<f64>(clamp_id)) {
            let lim = v.clamp(PHYS_MS_MIN, PHYS_MS_MAX);
            ui.label(RichText::new(format!("⚠ {} ms asked: limited to {} ms", crate::core::fmt(v), crate::core::fmt(lim)))
                .small().color(pal().warn))
                .on_hover_text("The physics step is kept between 0.05 and 20 ms: larger steps make most models \
                                unstable, smaller ones are very slow.");
        }
        ui.separator();
        let h_ms = if timing.physics_dt > 0.0 { timing.physics_dt } else { plant_dt } * 1e3;
        keep_together(ui, 180.0);
        ui.horizontal(|ui| {
            ui.label("Record every");
            let mut ms = timing.record_dt * 1e3;
            if ui.add(egui::DragValue::new(&mut ms).speed(0.1).range(0.01..=1000.0).max_decimals(3).suffix(" ms"))
                .on_hover_text("How often a run is recorded for the plots and the CSV export (at most once per \
                                sample: physics step, or Ts in a closed loop)").changed() {
                timing.record_dt = ms / 1e3;
                timing.record_set = true;
                ch = true;
            }
        });
        // outside the group so it wraps instead of running off the edge
        if timing.record_set && h_ms > 0.0 && timing.record_dt * 1e3 < h_ms - 1e-9 {
            ui.label(RichText::new(format!("⚠ finer than the physics step: every {} ms", crate::core::fmt(h_ms)))
                .small().color(pal().warn))
                .on_hover_text("A run has one sample per physics step (per Ts in a closed loop), so it cannot be \
                                recorded more often than that.");
        }
    });
    (ch, go)
}

/// In a wrapped row: start a new row unless a group of about `w` points still fits (a nested
/// group is not wrapped as a whole, it would run off the right edge).
fn keep_together(ui: &mut Ui, w: f32) {
    // inside a sideways-scrolling column the available width is unbounded: measure to the visible edge
    let room = ui.clip_rect().right().min(ui.max_rect().right()) - ui.cursor().min.x;
    if room < w {
        ui.end_row();
    }
}

/// The physics step's range [ms].
const PHYS_MS_MIN: f64 = 0.05;
const PHYS_MS_MAX: f64 = 20.0;

const ROW_H: f32 = 16.0;
const TITLE_H: f32 = 22.0;
const SUM_R: f32 = 8.0;

/// Draw the block diagram. Returns a new (inputs, outputs) port selection when a port was clicked.
pub fn diagram(ui: &mut Ui, spec: &mut LoopSpec, p: &Ports) -> Option<(Vec<usize>, Vec<usize>)> {
    let ink = ui.visuals().text_color();
    let weak = ui.visuals().weak_text_color();
    let accent = pal().heading;
    let font = FontId::proportional(12.5);
    let small = FontId::proportional(11.0);
    // the plant needs room for its port names: the diagram grows wider (the pane scrolls) rather than cut them
    let text_w = |t: &str| ui.fonts_mut(|f| f.layout_no_wrap(t.to_string(), FontId::proportional(11.0), Color32::WHITE).size().x);
    let in_w = (p.inputs.iter().map(|n| text_w(n)).fold(0.0f32, f32::max) + 16.0).clamp(40.0, 100.0);
    let out_w = (p.outputs.iter().map(|n| text_w(n)).fold(0.0f32, f32::max) + 16.0).clamp(40.0, 120.0);
    // the blocks and gaps outside the plant (they shrink, to 60 %, in a narrow column such as the
    // Control page's left column, F210, before the diagram grows wider than the column), the sum
    // junctions, and the plant (as wide as its port names)
    let gaps = if spec.closed { 260.0 } else { 162.0 };
    let (sums, plant_min) = (34.0, (in_w + out_w).max(80.0));
    let k = ((ui.available_width() - sums - plant_min) / gaps).clamp(0.6, 1.0);
    let w = ui.available_width().max(gaps * k + sums + plant_min).max(if k < 1.0 { 0.0 } else { 340.0 });
    let n_rows = p.inputs.len().max(p.outputs.len()).max(1);
    let plant_h = TITLE_H + n_rows as f32 * ROW_H + 6.0;
    let top_pad = 52.0;
    let closed = spec.closed;
    let ref_h = 38.0;
    let rows = |v: &[usize]| -> Vec<usize> {
        let r: Vec<usize> = v.iter().map(|&i| i.min(n_rows - 1)).collect();
        if r.is_empty() { vec![0] } else { r }
    };
    let (in_rows, out_rows) = (rows(p.ins), rows(p.outs));
    let mean = |v: &[usize]| v.iter().sum::<usize>() as f32 / v.len() as f32;
    let yc_rel = TITLE_H + (mean(&in_rows) + 0.5) * ROW_H;
    let body_bottom = (plant_h).max(yc_rel + ref_h / 2.0 + 2.0);
    let h = top_pad + body_bottom + if closed { 30.0 } else { 8.0 };
    let (rect, _) = ui.allocate_exact_size(vec2(w, h), Sense::hover());
    let painter = ui.painter_at(rect.expand(1.0));
    let id = ui.id().with("loop_diagram");

    let plant_top = rect.top() + top_pad;
    let row_y = |i: usize| plant_top + TITLE_H + (i as f32 + 0.5) * ROW_H;
    let yc = plant_top + yc_rel;
    let y_out = plant_top + TITLE_H + (mean(&out_rows) + 0.5) * ROW_H;
    let wire = Stroke::new(1.6, ink);
    let (n_in, n_out) = (p.ins.len().max(1), p.outs.len().max(1));

    // ---- horizontal layout
    let mut x = rect.left() + 2.0;
    let ref_rect = Rect::from_min_size(pos2(x, yc - ref_h / 2.0), vec2(48.0 * k, ref_h));
    x = ref_rect.right();
    let mut err_c = None;
    let mut ctrl_rect = None;
    if closed {
        if p.error_junction {
            let c = pos2(x + 18.0 * k + SUM_R, yc);
            err_c = Some(c);
            x = c.x + SUM_R;
        }
        let r = Rect::from_min_size(pos2(x + 16.0 * k, yc - 20.0), vec2(64.0 * k, 40.0));
        ctrl_rect = Some(r);
        x = r.right();
    }
    let din_c = pos2(x + 20.0 * k + SUM_R, yc);
    let plant_left = din_c.x + SUM_R + 26.0 * k;
    let end_x = rect.right() - 14.0 * k;
    let dout_c = pos2(end_x - 28.0 * k - SUM_R, y_out);
    let plant_right = (dout_c.x - SUM_R - 26.0 * k).max(plant_left + 80.0);
    let plant_rect = Rect::from_min_max(pos2(plant_left, plant_top), pos2(plant_right, plant_top + plant_h));

    let block_frame = |r: Rect, b: Block, spec: &LoopSpec, hovered: bool| {
        let sel = spec.sel == b;
        let fill = if sel {
            ui.visuals().selection.bg_fill.gamma_multiply(0.4)
        } else if hovered {
            ui.visuals().widgets.hovered.weak_bg_fill
        } else {
            ui.visuals().extreme_bg_color
        };
        painter.rect(r, 5.0, fill, Stroke::new(if sel { 2.4 } else { 1.3 }, if sel { accent } else { ink }), StrokeKind::Inside);
    };
    let click = |r: Rect, salt: &str, tip: &str| -> (bool, bool) {
        let resp = ui.interact(r, id.with(salt), Sense::click()).on_hover_text(tip);
        let hov = resp.hovered();
        if hov {
            ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
        }
        (resp.clicked(), hov)
    };

    // ---- reference
    let ref_tip = match (closed, n_out > 1) {
        (true, true) => "References r(t), one per loop output: click to choose their shapes",
        (true, false) => "Reference r(t): click to choose step, square, sine or ramp",
        _ => "Input signal u(t): click to choose its shape",
    };
    let (c, hov) = click(ref_rect, "ref", ref_tip);
    if c {
        spec.sel = Block::Reference;
    }
    block_frame(ref_rect, Block::Reference, spec, hov);
    painter.text(pos2(ref_rect.center().x, ref_rect.top() + 10.0), Align2::CENTER_CENTER, p.source, font.clone(), ink);
    let shown = spec.signal(Block::Reference, if closed { spec.ch.min(n_out - 1) } else { 0 });
    wave_icon(&painter, Rect::from_min_max(pos2(ref_rect.left() + 8.0, ref_rect.top() + 19.0),
                                         pos2(ref_rect.right() - 8.0, ref_rect.bottom() - 5.0)), &shown, pal().reference);

    // ---- controller (closed loop)
    let mut x_from = ref_rect.right();
    if let Some(c) = err_c {
        arrow(&painter, pos2(x_from, yc), pos2(c.x - SUM_R, yc), wire);
        bus_mark(&painter, pos2((x_from + c.x - SUM_R) / 2.0, yc), n_out, ink);
        sum_junction(&painter, c, ink);
        painter.text(c + vec2(-SUM_R - 2.0, -SUM_R - 2.0), Align2::RIGHT_BOTTOM, "+", small.clone(), ink);
        painter.text(c + vec2(-SUM_R + 1.0, SUM_R + 1.0), Align2::RIGHT_TOP, "−", font.clone(), ink);
        x_from = c.x + SUM_R;
        painter.text(pos2((x_from + ctrl_rect.unwrap().left()) / 2.0, yc + 3.0), Align2::CENTER_TOP, "e", small.clone(), weak);
    }
    if let Some(r) = ctrl_rect {
        arrow(&painter, pos2(x_from, yc), pos2(r.left(), yc), wire);
        if err_c.is_none() {
            painter.text(pos2((x_from + r.left()) / 2.0, yc + 3.0), Align2::CENTER_TOP, "r", small.clone(), weak);
            bus_mark(&painter, pos2((x_from + r.left()) / 2.0, yc), n_out, ink);
        }
        let (c, hov) = click(r, "ctrl", "The controller: click for its settings");
        if c {
            spec.sel = Block::Controller;
        }
        block_frame(r, Block::Controller, spec, hov);
        painter.text(pos2(r.center().x, r.top() + 13.0), Align2::CENTER_CENTER, p.ctrl.0, FontId::proportional(13.5), ink);
        painter.text(pos2(r.center().x, r.top() + 29.0), Align2::CENTER_CENTER, p.ctrl.1, small.clone(), weak);
        if let Some(col) = p.ctrl_lamp {
            painter.circle_filled(pos2(r.right() - 7.0, r.top() + 7.0), 3.5, col);
        }
        x_from = r.right();
    } else if err_c.is_none() {
        bus_mark(&painter, pos2((x_from + din_c.x - SUM_R) / 2.0 - 8.0, yc), n_in, ink);
    }

    // ---- input disturbance junction, then a bus to every loop input
    arrow(&painter, pos2(x_from, yc), pos2(din_c.x - SUM_R, yc), wire);
    painter.text(pos2((x_from + din_c.x - SUM_R) / 2.0, yc + 3.0), Align2::CENTER_TOP, "u", small.clone(), weak);
    if closed {
        bus_mark(&painter, pos2((x_from + din_c.x - SUM_R) / 2.0, yc), n_in, ink);
    }
    sum_junction(&painter, din_c, ink);
    dist_box(ui, &painter, spec, Block::DistIn, n_in, din_c, id, "d_in", "Input disturbance: added to the actuator command u");
    let x_bus_in = plant_left - 10.0;
    painter.line_segment([pos2(din_c.x + SUM_R, yc), pos2(x_bus_in, yc)], wire);
    for &r in &in_rows {
        let y = row_y(r);
        painter.line_segment([pos2(x_bus_in, yc), pos2(x_bus_in, y)], wire);
        arrow(&painter, pos2(x_bus_in, y), pos2(plant_left, y), wire);
    }

    // ---- plant with its input and output ports
    let title = Rect::from_min_size(plant_rect.min, vec2(plant_rect.width(), TITLE_H));
    let (c, hov) = click(title, "plant", "The plant: click to choose the system and its parameters");
    if c {
        spec.sel = Block::Plant;
    }
    block_frame(plant_rect, Block::Plant, spec, hov);
    let name = clip_text(&painter, &format!("G · {}", p.plant), FontId::proportional(13.0), plant_rect.width() - 10.0);
    painter.text(pos2(plant_rect.center().x, plant_rect.top() + 11.0), Align2::CENTER_CENTER, name,
                 FontId::proportional(13.0), if spec.sel == Block::Plant { accent } else { ink });
    painter.hline(plant_rect.x_range().shrink(4.0), plant_rect.top() + TITLE_H, Stroke::new(0.8, weak));
    // input column sized to its names, the outputs get the rest
    let half = in_w.min(plant_rect.width() * 0.5);
    let out_half = plant_rect.width() - half;
    let mut new_ins = p.ins.to_vec();
    let mut new_outs = p.outs.to_vec();
    let pick = |v: &mut Vec<usize>, i: usize| {
        if !p.multi {
            *v = vec![i];
        } else if let Some(k) = v.iter().position(|&x| x == i) {
            if v.len() > 1 {
                v.remove(k);
            }
        } else {
            v.push(i);
            v.sort_unstable();
        }
    };
    let (in_tip, out_tip) = if p.multi {
        ("Input (actuator): click to add it to the loop or take it out", "Output (measurement): click to add it to the loop or take it out")
    } else {
        ("Input (actuator): click to make it the loop input", "Output (measurement): click to make it the loop output y")
    };
    for (i, n) in p.inputs.iter().enumerate() {
        let y = row_y(i);
        let rr = Rect::from_min_size(pos2(plant_rect.left() + 1.0, y - ROW_H / 2.0), vec2(half - 1.0, ROW_H));
        let (c, hov) = click(rr, &format!("in{i}"), in_tip);
        if c {
            pick(&mut new_ins, i);
        }
        let on = p.ins.contains(&i);
        if hov {
            painter.rect_filled(rr, 2.0, ui.visuals().widgets.hovered.weak_bg_fill);
        }
        let t = clip_text(&painter, n, small.clone(), half - 12.0);
        painter.text(pos2(plant_rect.left() + 7.0, y), Align2::LEFT_CENTER, t, small.clone(), if on { accent } else { weak });
        painter.circle_filled(pos2(plant_rect.left(), y), 2.6, if on { accent } else { weak });
    }
    if p.inputs.is_empty() {
        painter.text(pos2(plant_rect.left() + 7.0, row_y(0)), Align2::LEFT_CENTER, "(no actuator)", small.clone(), pal().bad);
    }
    for (i, n) in p.outputs.iter().enumerate() {
        let y = row_y(i);
        let rr = Rect::from_min_size(pos2(plant_rect.left() + half, y - ROW_H / 2.0), vec2(out_half - 1.0, ROW_H));
        let (c, hov) = click(rr, &format!("out{i}"), out_tip);
        if c {
            pick(&mut new_outs, i);
        }
        let on = p.outs.contains(&i);
        if hov {
            painter.rect_filled(rr, 2.0, ui.visuals().widgets.hovered.weak_bg_fill);
        }
        let t = clip_text(&painter, n, small.clone(), out_half - 12.0);
        painter.text(pos2(plant_rect.right() - 7.0, y), Align2::RIGHT_CENTER, t, small.clone(), if on { accent } else { weak });
        painter.circle_filled(pos2(plant_rect.right(), y), 2.6, if on { accent } else { weak });
    }
    let clicked_ports = (new_ins != p.ins || new_outs != p.outs).then_some((new_ins, new_outs));

    // ---- the loop outputs join into the output bus, the output disturbance junction, the output
    let x_bus_out = plant_right + 10.0;
    for &r in &out_rows {
        let y = row_y(r);
        painter.line_segment([pos2(plant_right, y), pos2(x_bus_out, y)], wire);
        painter.line_segment([pos2(x_bus_out, y), pos2(x_bus_out, y_out)], wire);
    }
    arrow(&painter, pos2(x_bus_out, y_out), pos2(dout_c.x - SUM_R, y_out), wire);
    sum_junction(&painter, dout_c, ink);
    dist_box(ui, &painter, spec, Block::DistOut, n_out, dout_c, id, "d_out", "Output disturbance: added to the measured output y");
    arrow(&painter, pos2(dout_c.x + SUM_R, y_out), pos2(end_x, y_out), wire);
    bus_mark(&painter, pos2((dout_c.x + SUM_R + end_x) / 2.0 + 6.0, y_out), n_out, ink);
    painter.text(pos2(end_x + 3.0, y_out), Align2::LEFT_CENTER, "y", font.clone(), ink);

    // ---- feedback path
    if closed {
        let x_tap = dout_c.x + SUM_R + 10.0;
        let y_fb = rect.bottom() - 10.0;
        painter.circle_filled(pos2(x_tap, y_out), 3.0, ink);
        let (x_to, y_to) = match (err_c, ctrl_rect) {
            (Some(c), _) => (c.x, c.y + SUM_R),
            (None, Some(r)) => (r.center().x, r.bottom()),
            _ => (ref_rect.right(), yc),
        };
        painter.add(Shape::line(vec![pos2(x_tap, y_out), pos2(x_tap, y_fb), pos2(x_to, y_fb), pos2(x_to, y_to + 7.0)], wire));
        arrow(&painter, pos2(x_to, y_to + 7.5), pos2(x_to, y_to), wire);
        painter.text(pos2((x_tap + x_to) / 2.0, y_fb - 2.0), Align2::CENTER_BOTTOM,
                     if p.error_junction { "y (feedback)" } else { "y (all outputs)" }, small.clone(), weak);
    }
    clicked_ports
}

/// The block-diagram mark of a bus carrying `n` signals: a slash across the wire and the count.
fn bus_mark(p: &egui::Painter, c: Pos2, n: usize, ink: Color32) {
    if n < 2 {
        return;
    }
    p.line_segment([c + vec2(-3.5, 5.5), c + vec2(3.5, -5.5)], Stroke::new(1.4, ink));
    p.text(c + vec2(3.0, -6.0), Align2::LEFT_BOTTOM, n.to_string(), FontId::proportional(10.5), ink);
}

fn arrow(p: &egui::Painter, a: Pos2, b: Pos2, st: Stroke) {
    let d = b - a;
    let len = d.length();
    if len < 1.0 {
        return;
    }
    let u = d / len;
    let n = vec2(-u.y, u.x);
    let base = b - u * 7.0;
    p.line_segment([a, base], st);
    p.add(Shape::convex_polygon(vec![b, base + n * 3.6, base - n * 3.6], st.color, Stroke::NONE));
}

fn sum_junction(p: &egui::Painter, c: Pos2, ink: Color32) {
    p.circle(c, SUM_R, Color32::TRANSPARENT, Stroke::new(1.4, ink));
    p.text(c, Align2::CENTER_CENTER, "+", FontId::proportional(12.0), ink);
}

/// The disturbance source above a summing junction: a clickable box with the signal's shape (of the
/// shown channel, or the first active one); `n` channels.
#[allow(clippy::too_many_arguments)]
fn dist_box(ui: &Ui, p: &egui::Painter, spec: &mut LoopSpec, b: Block, n: usize, c: Pos2, id: egui::Id, label: &str, tip: &str) {
    let r = Rect::from_center_size(pos2(c.x, c.y - SUM_R - 27.0), vec2(52.0, 28.0));
    let resp = ui.interact(r, id.with(label), Sense::click()).on_hover_text(format!("{tip} — click to set it"));
    if resp.hovered() {
        ui.ctx().set_cursor_icon(egui::CursorIcon::PointingHand);
    }
    if resp.clicked() {
        spec.sel = b;
    }
    let sigs: Vec<Signal> = (0..n).map(|i| spec.signal(b, i)).collect();
    let n_active = sigs.iter().filter(|s| !s.is_zero()).count();
    let sig = if spec.sel == b && !sigs[spec.ch.min(n - 1)].is_zero() {
        sigs[spec.ch.min(n - 1)]
    } else {
        sigs.iter().copied().find(|s| !s.is_zero()).unwrap_or(sigs[0])
    };
    let sel = spec.sel == b;
    let active = n_active > 0;
    let ink = ui.visuals().text_color();
    let weak = ui.visuals().weak_text_color();
    let fill = if sel {
        ui.visuals().selection.bg_fill.gamma_multiply(0.4)
    } else if resp.hovered() {
        ui.visuals().widgets.hovered.weak_bg_fill
    } else {
        ui.visuals().extreme_bg_color
    };
    let col = if active { pal().th } else { weak };
    p.rect(r, 4.0, fill, Stroke::new(if sel { 2.2 } else { 1.0 }, if sel { pal().heading } else if active { col } else { weak }),
           StrokeKind::Inside);
    let text = if n_active > 1 { format!("{label} ×{n_active}") } else { label.to_string() };
    p.text(pos2(r.center().x, r.top() + 7.0), Align2::CENTER_CENTER, text, FontId::proportional(10.5), if active { ink } else { weak });
    if active {
        wave_icon(p, Rect::from_min_max(pos2(r.left() + 7.0, r.top() + 13.0), pos2(r.right() - 7.0, r.bottom() - 3.0)), &sig, col);
    } else {
        p.text(pos2(r.center().x, r.bottom() - 7.0), Align2::CENTER_CENTER, "off", FontId::proportional(10.0), weak);
    }
    let st = Stroke::new(1.3, if active { ink } else { weak });
    arrow(p, pos2(c.x, r.bottom()), pos2(c.x, c.y - SUM_R), st);
}

/// A small picture of the signal's shape.
fn wave_icon(p: &egui::Painter, r: Rect, s: &Signal, col: Color32) {
    let sgn = if s.amp < 0.0 { -1.0 } else { 1.0 };
    let f = |x: f32| -> f32 {
        // normalised shape on [0, 1] → [-1, 1]
        match s.wave {
            Wave::Off => 0.0,
            Wave::Step => if x < 0.3 { -0.8 } else { 0.8 },
            Wave::Square => if x < 0.15 { -0.8 } else if ((x - 0.15) / 0.34).fract() < 0.5 { 0.8 } else { -0.8 },
            Wave::Sine => if x < 0.15 { 0.0 } else { 0.85 * (2.0 * std::f32::consts::PI * (x - 0.15) / 0.42).sin() },
            Wave::Ramp => if x < 0.3 { -0.8 } else { -0.8 + 1.6 * (x - 0.3) / 0.7 },
            Wave::Pulse => if (0.35..0.55).contains(&x) { 0.8 } else { -0.8 },
        }
    };
    let n = 60;
    let pts: Vec<Pos2> = (0..=n).map(|i| {
        let x = i as f32 / n as f32;
        pos2(r.left() + x * r.width(), r.center().y - sgn * f(x) * r.height() / 2.0)
    }).collect();
    p.add(Shape::line(pts, Stroke::new(1.6, col)));
}

fn clip_text(p: &egui::Painter, s: &str, font: FontId, max_w: f32) -> String {
    let width = |t: &str| p.layout_no_wrap(t.to_string(), font.clone(), Color32::WHITE).size().x;
    if width(s) <= max_w {
        return s.to_string();
    }
    let mut chars: Vec<char> = s.chars().collect();
    while !chars.is_empty() {
        chars.pop();
        let t: String = chars.iter().collect::<String>() + "…";
        if width(&t) <= max_w {
            return t;
        }
    }
    String::new()
}

/// Names of the loop's channels: the loop outputs (references, d_out) and inputs (d_in), in order.
pub struct ChannelNames<'a> {
    pub outs: &'a [String],
    pub ins: &'a [String],
}

/// Channel chips ("r₁ · x1", "r₂ · x3"): pick the channel whose signal is shown.
fn channel_chips(ui: &mut Ui, spec: &mut LoopSpec, sym: &str, names: &[String]) -> usize {
    let n = names.len().max(1);
    let c = spec.ch.min(n - 1);
    if n > 1 {
        ui.horizontal_wrapped(|ui| {
            for (i, name) in names.iter().enumerate() {
                let txt = RichText::new(format!("{sym}{} · {name}", sub(i + 1))).strong();
                if ui.selectable_label(c == i, txt).clicked() {
                    spec.ch = i;
                }
            }
        });
    }
    spec.ch.min(n - 1)
}

/// Settings of the selected reference or disturbance block (of the shown channel). Returns true
/// when changed.
pub fn signal_props(ui: &mut Ui, spec: &mut LoopSpec, names: &ChannelNames) -> bool {
    let (sym, base_title, hint, reference, chan) = match spec.sel {
        Block::Reference if spec.closed => ("r", "Reference", "The set-point the output y should follow.", true, names.outs),
        Block::Reference => ("u", "Input signal", "Open loop: drives the actuator directly.", true, &[][..]),
        Block::DistIn => ("d_in", "Input disturbance", "Added to the actuator command: a load acting on the plant.", false, names.ins),
        Block::DistOut => ("d_out", "Output disturbance", "Added to the measured output y: a sensor offset or noise \
                                                           the controller sees but the plant does not feel.", false, names.outs),
        _ => return false,
    };
    spec.ensure(names.outs.len(), names.ins.len());
    let sel = spec.sel;
    let duration = spec.duration;
    let c = channel_chips(ui, spec, sym, chan);
    let title = match chan.get(c) {
        Some(n) if chan.len() > 1 => format!("{base_title} {sym}{}(t) — on {n}", sub(c + 1)),
        Some(n) if sel != Block::Reference || spec.closed => format!("{base_title} {sym}(t) — on {n}"),
        _ => format!("{base_title} {sym}(t)"),
    };
    let Some(sig) = spec.signal_mut(sel, c) else { return false };
    let mut ch = false;
    ui.label(RichText::new(&title).size(15.0).strong().color(pal().heading));
    small_hint(ui, hint);
    ui.add_space(2.0);
    ch |= wave_tiles(ui, sig, reference, vec2(78.0, 58.0), true);
    ui.add_space(4.0);
    egui::Grid::new(("sig_props", reference, sel == Block::DistIn)).num_columns(2).show(ui, |ui| {
        let w = sig.wave;
        if reference {
            let base = match w {
                Wave::Off => "Value",
                Wave::Sine => "Offset",
                _ => "Initial value",
            };
            ch |= num_row(ui, base, &mut sig.base, 0.01, -1e6..=1e6, "");
        }
        let amp = match w {
            Wave::Off => None,
            Wave::Step if reference => Some("Step size"),
            Wave::Step | Wave::Pulse => Some("Size"),
            Wave::Square | Wave::Sine => Some("Amplitude"),
            Wave::Ramp => Some("Slope (per s)"),
        };
        if let Some(a) = amp {
            ch |= num_row(ui, a, &mut sig.amp, 0.01, -1e6..=1e6, "");
            ch |= num_row(ui, if matches!(w, Wave::Step | Wave::Pulse) { "At time" } else { "Start time" },
                          &mut sig.t0, 0.05, 0.0..=1e4, " s");
        }
        if matches!(w, Wave::Square | Wave::Sine) {
            ch |= num_row(ui, "Period", &mut sig.period, 0.05, 0.01..=1e4, " s");
        }
        if w == Wave::Pulse {
            ch |= num_row(ui, "Width", &mut sig.width, 0.01, 0.001..=1e4, " s");
        }
    });
    let sig = *sig;
    signal_preview(ui, &sig, duration, &title);
    if ch {
        spec.rev += 1;
    }
    ch
}


/// The signal over the simulation time, so the choice can be seen before a run.
fn signal_preview(ui: &mut Ui, sig: &Signal, duration: f64, title: &str) {
    let n = 400;
    let pts: Vec<[f64; 2]> = (0..=n).map(|i| {
        let t = duration * i as f64 / n as f64;
        [t, sig.value(t)]
    }).collect();
    ui.add_space(4.0);
    Plot::new(("sig_preview", title)).height(110.0).allow_drag(false).allow_zoom(false).allow_scroll(false)
        .allow_boxed_zoom(false).include_x(0.0).include_x(duration).include_y(0.0).axes()
        .x_axis_label("t [s]").show(ui, |pu| {
            pu.line(Line::new(title.to_string(), pts).color(pal().reference).width(2.4));
        });
}

/// The signal shapes as tiles with a picture of each; `labels` adds the shape's name under it.
/// Returns true when the shape changed.
fn wave_tiles(ui: &mut Ui, sig: &mut Signal, reference: bool, size: egui::Vec2, labels: bool) -> bool {
    let waves: &[Wave] = if reference { &REF_WAVES } else { &DIST_WAVES };
    let mut ch = false;
    ui.horizontal_wrapped(|ui| {
        ui.spacing_mut().item_spacing.x = 6.0;
        for &w in waves {
            let s = Signal { wave: w, amp: if sig.amp == 0.0 { 1.0 } else { sig.amp }, ..*sig };
            let on = sig.wave == w;
            let (r, resp) = ui.allocate_exact_size(size, Sense::click());
            let v = ui.visuals().clone();
            let accent = pal().heading;
            let fill = if on {
                accent.gamma_multiply(0.22)
            } else if resp.hovered() {
                v.widgets.hovered.weak_bg_fill
            } else {
                v.extreme_bg_color
            };
            let stroke = if on { Stroke::new(2.2, accent) } else { Stroke::new(1.0, v.widgets.inactive.bg_stroke.color) };
            let p = ui.painter();
            p.rect(r, 6.0, fill, stroke, StrokeKind::Inside);
            let col = if on { accent } else { v.text_color() };
            let icon = if labels {
                Rect::from_min_max(r.min + vec2(10.0, 8.0), pos2(r.right() - 10.0, r.bottom() - 22.0))
            } else {
                r.shrink2(vec2(7.0, 6.0))
            };
            wave_icon(p, icon, &s, col);
            if labels {
                let font = FontId::proportional(13.0);
                p.text(pos2(r.center().x, r.bottom() - 11.0), Align2::CENTER_CENTER, s.name(reference), font, col);
            }
            if resp.on_hover_text(s.name(reference)).on_hover_cursor(egui::CursorIcon::PointingHand).clicked() && !on {
                sig.wave = w;
                if w != Wave::Off && sig.amp == 0.0 {
                    sig.amp = 1.0;
                }
                ch = true;
            }
        }
    });
    ch
}

/// Always-visible strip above the closed-loop diagram: the reference's shape as tiles (one
/// reference per loop output, picked with the chips), what it is now, and a button to its settings.
/// Returns true when changed.
pub fn reference_bar(ui: &mut Ui, spec: &mut LoopSpec, out_names: &[String]) -> bool {
    let mut ch = false;
    let accent = pal().reference;
    spec.ensure(out_names.len(), 1);
    egui::Frame::group(ui.style()).stroke(Stroke::new(1.4, accent)).corner_radius(6.0)
        .inner_margin(egui::Margin::symmetric(8, 5)).show(ui, |ui| {
        let multi = out_names.len() > 1;
        ui.horizontal_wrapped(|ui| {
            ui.label(RichText::new(if multi { "References r(t)" } else { "Reference r(t)" }).size(14.5).strong().color(accent));
            if multi {
                ui.label(RichText::new("one per loop output — pick one:").small().weak());
            }
        });
        let c = channel_chips(ui, spec, "r", out_names);
        ui.horizontal_wrapped(|ui| {
            let reference = true;
            if let Some(sig) = spec.signal_mut(Block::Reference, c) {
                ch |= wave_tiles(ui, sig, reference, vec2(44.0, 30.0), false);
                ui.label(RichText::new(sig.summary(reference)).strong());
            }
            let on = spec.sel == Block::Reference;
            if ui.selectable_label(on, "⚙ settings").on_hover_text("Size, timing and a preview of r(t) (or click the r(t) block)")
                .clicked() {
                spec.sel = if on { Block::Plant } else { Block::Reference };
            }
        });
    });
    if ch {
        spec.rev += 1;
        spec.sel = Block::Reference;
    }
    ch
}

/// The range of all finite values (padded 5 %), to give side-by-side plots the same y scale.
pub fn span(vs: &[&[f64]]) -> Option<(f64, f64)> {
    let (lo, hi) = vs.iter().flat_map(|v| v.iter()).filter(|x| x.is_finite())
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), &x| (lo.min(x), hi.max(x)));
    if lo > hi {
        return None;
    }
    let pad = ((hi - lo) * 0.05).max(1e-9);
    Some((lo - pad, hi + pad))
}

/// Common y ranges of several runs' output and input plots.
pub fn spans(trs: &[&RunTrace]) -> (Option<(f64, f64)>, Option<(f64, f64)>) {
    let ys: Vec<&[f64]> = trs.iter().flat_map(|t| t.y.iter().take(6).chain(t.r.iter())).map(|v| &v[..]).collect();
    let us: Vec<&[f64]> = trs.iter().flat_map(|t| t.u.iter().chain(t.d.iter())).map(|v| &v[..]).collect();
    (span(&ys), span(&us))
}

fn with_span(p: Plot<'_>, s: Option<(f64, f64)>) -> Plot<'_> {
    match s {
        Some((lo, hi)) => p.include_y(lo).include_y(hi),
        None => p,
    }
}

/// The plots of a closed-loop run: the outputs with their references (dashed; orange for a single
/// loop, the output's colour for several), and the inputs with the input disturbances. `spans`
/// fixes the y ranges (side-by-side comparisons); `h` is the plot height unit.
#[allow(clippy::too_many_arguments)]
pub fn run_plots(ui: &mut Ui, id: &str, tr: &RunTrace, cursor: Option<f64>, t_end: f64, h: f32,
                 spans: (Option<(f64, f64)>, Option<(f64, f64)>), plant: Option<&Plant>) {
    let multi = tr.outs.len() > 1;
    // one colour per signal name (the same on the Julia page); a single output keeps the MuJoCo colour
    let ycol = |k: usize| if tr.y.len() == 1 { pal().mj } else { signal_color(&tr.y_names[k]) };
    let out_unit = |n: &str| plant.and_then(|p| p.output_index(n)).and_then(|i| plant?.output_unit(i));
    let in_unit = |n: &str| plant.and_then(|p| p.inputs.iter().position(|x| x == n)).and_then(|i| plant?.input_unit(i));
    let label = |names: &[String], unit: &dyn Fn(&str) -> Option<&'static str>, many: &str| {
        let u0 = names.first().and_then(|n| unit(n));
        let same = names.iter().all(|n| unit(n) == u0);
        let what = if names.len() == 1 { names[0].clone() } else { many.to_string() };
        crate::core::with_unit(&what, if same { u0 } else { None })
    };
    let shown: Vec<String> = tr.y_names.iter().enumerate().filter(|(k, _)| *k < 6 || tr.outs.contains(k)).map(|(_, n)| n.clone()).collect();
    let y_label = label(&shown, &out_unit, "outputs y");
    let u_label = label(&tr.u_names, &in_unit, "inputs u");
    fn ser<'a>(t: &'a [f64], vs: &'a [Vec<f64>]) -> Vec<(&'a [f64], &'a [f64])> {
        vs.iter().map(|v| (t, v.as_slice())).collect()
    }
    let mut ys = ser(&tr.t, &tr.y);
    ys.extend(ser(&tr.t, &tr.r));
    with_span(Plot::new((id, "y")), spans.0).height(h * 1.25).legend(legend_for(&ys))
        .link_axis("ctrl_runs", [true, false]).link_cursor("ctrl_runs", [true, false])
        .include_x(0.0).include_x(t_end).set_margin_fraction(egui::vec2(0.0, 0.05)).axes().pad_flat(&tr.y.iter().map(|v| v.as_slice()).collect::<Vec<_>>())
        .y_axis_label(y_label).show(ui, |pu| {
            if let Some(c) = cursor {
                pu.vline(VLine::new("", c).color(pal().cursor));
            }
            // many outputs (e.g. a full state) would crowd the plot: the loop outputs and up to 6
            for (k, (name, v)) in tr.y_names.iter().zip(&tr.y).enumerate() {
                let in_loop = tr.outs.contains(&k);
                if k >= 6 && !in_loop {
                    continue;
                }
                pu.line(Line::new(name.clone(), pts(&tr.t, v)).color(ycol(k)).width(if in_loop { 2.6 } else { 1.4 }));
            }
            // the references on top, so they stay visible
            for (i, &k) in tr.outs.iter().enumerate() {
                let Some(r) = tr.r.get(i) else { continue };
                let name = tr.y_names.get(k).map(|s| s.as_str()).unwrap_or("y");
                let (label, col) = if multi {
                    (format!("r{}: {name}", sub(i + 1)), ycol(k))
                } else {
                    (format!("r: {name}"), pal().reference)
                };
                pu.line(Line::new(label, pts(&tr.t, r)).color(col).width(2.2).style(LineStyle::dashed_loose()));
            }
        });
    ui.add_space(4.0);
    let ucol = |k: usize| if tr.u.len() == 1 { pal().u } else { signal_color(&tr.u_names[k]) };
    let mut us = ser(&tr.t, &tr.u);
    us.extend(ser(&tr.t, &tr.d));
    with_span(Plot::new((id, "u")), spans.1).height(h * 0.75).legend(legend_for(&us))
        .link_axis("ctrl_runs", [true, false]).link_cursor("ctrl_runs", [true, false])
        .include_x(0.0).include_x(t_end).set_margin_fraction(egui::vec2(0.0, 0.05)).axes().pad_flat(&tr.u.iter().map(|v| v.as_slice()).collect::<Vec<_>>())
        .x_axis_label("t [s]").y_axis_label(u_label).show(ui, |pu| {
            if let Some(c) = cursor {
                pu.vline(VLine::new("", c).color(pal().cursor));
            }
            for (k, (name, v)) in tr.u_names.iter().zip(&tr.u).enumerate() {
                pu.line(Line::new(name.clone(), pts(&tr.t, v)).color(ucol(k)).width(1.8));
            }
            for (j, &k) in tr.ins.iter().enumerate() {
                let Some(d) = tr.d.get(j) else { continue };
                if d.iter().all(|v| *v == 0.0 || v.is_nan()) {
                    continue;
                }
                let name = tr.u_names.get(k).map(|s| s.as_str()).unwrap_or("u");
                pu.line(Line::new(format!("disturbance d_in on {name}"), pts(&tr.t, d)).color(pal().th).width(1.2)
                    .style(LineStyle::dashed_loose()));
            }
        });
}


/// Output and actuator plots of a single-loop trace (built-in PID, open-loop runs).
pub fn loop_plots(ui: &mut Ui, tr: &LoopTrace, out_name: &str, cursor: Option<f64>, spec: &LoopSpec, id: &str) {
    let h = plot_height(ui, 2);
    let rname = if spec.closed { "reference r" } else { "input signal r" };
    Plot::new((id, "y")).height(h * 1.3).legend(plot_legend())
        .link_axis(id.to_string(), [true, false]).link_cursor(id.to_string(), [true, false])
        .axes().y_axis_label(out_name.to_string()).show(ui, |pu| {
            pu.line(Line::new("output y", pts(&tr.t, &tr.y)).color(pal().mj).width(2.2));
            if spec.closed {
                pu.line(Line::new(rname, pts(&tr.t, &tr.r)).color(pal().reference).width(2.2).style(LineStyle::dashed_loose()));
            }
            if let Some(c) = cursor {
                pu.vline(VLine::new("", c).color(pal().cursor));
            }
        });
    ui.add_space(4.0);
    Plot::new((id, "u")).height(h * 0.7).legend(plot_legend())
        .link_axis(id.to_string(), [true, false]).link_cursor(id.to_string(), [true, false])
        .axes().x_axis_label("t [s]").y_axis_label("u").show(ui, |pu| {
            let uname = if spec.closed { "control u" } else { "input u" };
            pu.line(Line::new(uname, pts(&tr.t, &tr.u)).color(pal().u).width(1.8));
            if tr.w.iter().any(|v| *v != 0.0) {
                pu.line(Line::new("disturbance d_in", pts(&tr.t, &tr.w)).color(pal().th).width(1.2));
            }
            if let Some(c) = cursor {
                pu.vline(VLine::new("", c).color(pal().cursor));
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn signals() {
        let s = Signal { wave: Wave::Step, base: 1.0, amp: 2.0, t0: 0.5, period: 1.0, width: 0.1 };
        assert_eq!(s.value(0.4), 1.0);
        assert_eq!(s.value(0.5), 3.0);
        let q = Signal { wave: Wave::Square, ..s };
        assert_eq!(q.value(0.7), 3.0);
        assert_eq!(q.value(1.2), 1.0);
        let r = Signal { wave: Wave::Ramp, ..s };
        assert!((r.value(1.5) - 3.0).abs() < 1e-12);
        let p = Signal { wave: Wave::Pulse, ..s };
        assert_eq!(p.value(0.55), 3.0);
        assert_eq!(p.value(0.7), 1.0);
        let sn = Signal { wave: Wave::Sine, ..s };
        assert!((sn.value(0.75) - 3.0).abs() < 1e-12);
        assert!(Signal::off().is_zero());
        assert_eq!(Signal { wave: Wave::Off, ..s }.value(10.0), 1.0);
    }
}
