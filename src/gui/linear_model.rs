//! WP3 (2026-12-14): the **Linear model** page's MIMO and discrete-time parts.
//!
//! * [`LtiView`]: what the page shows about a linear model with several inputs and outputs (see
//!   [`crate::lti`]): G(s) entry by entry, G(0), poles, transmission zeros, the RGA, the PBH
//!   test, and the discrete model for a sample time Ts (ZOH or Tustin): G(z), its poles in z, the
//!   Bode plot up to π/Ts over the continuous one and the discrete step response. Used for the
//!   plant only and for the whole diagram.
//! * [`DiagramLinear`]: the page for the whole KinetusLab diagram (plant and controller blocks
//!   together, `scape::Diagram::linear_loop`), from its source blocks to its Scope signals.

use eframe::egui::{self, RichText, Ui};
use egui_plot::{HLine, Line, LineStyle, MarkerShape, Plot, Points, VLine};
use num_complex::Complex64;

use super::Shared;
use super::common::*;
use super::response::{julia_box, scope_switch, Scope};
use super::tex;
use super::view3d::View3D;
use crate::core::{self, fmt};
use crate::linalg::Mat;
use crate::lti::{Lti, Method};

/// The names that go with a model.
#[derive(Clone, Default)]
pub struct LtiNames {
    pub inputs: Vec<String>,
    pub outputs: Vec<String>,
    pub output_units: Vec<String>,
    pub states: Vec<String>,
}

/// The page's options for the MIMO and discrete parts, and the entry the plots show.
pub struct LtiView {
    pub discrete: bool,
    pub ts: f64,
    pub method: Method,
    /// the entry (output, input) the step, Bode and pole-zero plots show
    pub entry: (usize, usize),
    /// show the *Plotted entry* choice (the plant-only page uses its Signals instead)
    pub pick_entry: bool,
}

fn db(g: f64) -> f64 {
    20.0 * g.max(1e-300).log10()
}

fn logspace(lo: f64, hi: f64, n: usize) -> Vec<f64> {
    let (a, b) = (lo.log10(), hi.log10());
    (0..n).map(|i| 10f64.powf(a + (b - a) * i as f64 / (n.max(2) - 1) as f64)).collect()
}

fn fmt_c(z: Complex64) -> String {
    if z.im.abs() < 1e-9 * z.norm().max(1.0) { fmt(z.re) } else { format!("{} {} {}j", fmt(z.re), if z.im < 0.0 { "−" } else { "+" }, fmt(z.im.abs())) }
}

impl LtiView {
    pub fn new() -> Self {
        // MUJOCO_LAB_LINEAR_TS=<Ts> opens the discrete model (screenshots)
        let ts = std::env::var("MUJOCO_LAB_LINEAR_TS").ok().and_then(|v| v.parse().ok());
        LtiView { discrete: ts.is_some(), ts: ts.unwrap_or(0.01), method: Method::Zoh, entry: (0, 0), pick_entry: true }
    }

    /// The controls: the discrete model's sample time and method, and the plotted entry.
    pub fn controls(&mut self, ui: &mut Ui, names: &LtiNames) -> bool {
        let mut ch = false;
        if self.pick_entry && names.inputs.len() * names.outputs.len() > 1 {
            ui.label(RichText::new("Plotted entry").strong());
            let label = |e: (usize, usize)| format!("{} → {}", names.inputs.get(e.1).cloned().unwrap_or_default(),
                                                    names.outputs.get(e.0).cloned().unwrap_or_default());
            egui::ComboBox::from_id_salt("lm_entry").selected_text(label(self.entry)).show_ui(ui, |ui| {
                for j in 0..names.inputs.len() {
                    for i in 0..names.outputs.len() {
                        ch |= ui.selectable_value(&mut self.entry, (i, j), label((i, j))).changed();
                    }
                }
            });
        }
        ch |= ui.checkbox(&mut self.discrete, "Discrete model (sample time Ts)")
            .on_hover_text("x[k+1] = Ad x[k] + Bd u[k]: the model a digital controller sampling every Ts sees (MATLAB c2d)").changed();
        if self.discrete {
            egui::Grid::new("lm_disc").num_columns(2).show(ui, |ui| {
                ui.label("Ts [s]");
                ch |= ui.add(egui::DragValue::new(&mut self.ts).speed(0.001).range(1e-5..=10.0).max_decimals(5)).changed();
                ui.end_row();
                ui.label("Method");
                ui.horizontal(|ui| {
                    ch |= ui.radio_value(&mut self.method, Method::Zoh, "ZOH").on_hover_text("Zero-order hold: exact for inputs held between samples").changed();
                    ch |= ui.radio_value(&mut self.method, Method::Tustin, "Tustin").on_hover_text("The bilinear map s = (2/Ts)(z − 1)/(z + 1)").changed();
                });
                ui.end_row();
            });
        }
        ch
    }

    fn clamp_entry(&mut self, g: &Lti) {
        if self.entry.0 >= g.ny() || self.entry.1 >= g.nu() {
            self.entry = (0, 0);
        }
    }

    /// The Results items about the MIMO model and the discrete model.
    /// `poles`: include the poles table (the plant-only page shows its own).
    pub fn items(&mut self, g: &Lti, names: &LtiNames, poles: bool) -> Vec<Item> {
        self.clamp_entry(g);
        let mut it = vec![];
        let (ny, nu) = (g.ny(), g.nu());
        if ny == 0 || nu == 0 {
            return it;
        }
        let f = |v: f64| if v.is_infinite() { if v > 0.0 { "∞".to_string() } else { "−∞".to_string() } } else { fmt(v) };
        it.push(Item::H(format!("Transfer matrix G(s): {ny} output{} × {nu} input{}", if ny > 1 { "s" } else { "" }, if nu > 1 { "s" } else { "" })));
        let idx = |v: &[String]| v.iter().enumerate().map(|(k, n)| format!("{} {n}", k + 1)).collect::<Vec<_>>().join(", ");
        if ny * nu > 1 {
            it.push(Item::P(format!("Rows (outputs): {}. Columns (inputs): {}. Entry Gᵢⱼ goes from input j to output i.", idx(&names.outputs), idx(&names.inputs))));
        }
        if ny * nu <= 16 {
            for i in 0..ny {
                for j in 0..nu {
                    let (num, den) = g.tf(i, j);
                    let lhs = if ny * nu > 1 { format!("G_{{{}{}}}(s)", i + 1, j + 1) } else { "G(s)".into() };
                    it.push(Item::Tex(tex::tf_in(&lhs, &crate::linalg::clean_num(&num, &den), &den, "s")));
                }
            }
        } else {
            it.push(Item::Note(format!("{} entries: pick one under Plotted entry to see it.", ny * nu)));
            let (i, j) = self.entry;
            let (num, den) = g.tf(i, j);
            it.push(Item::Tex(tex::tf_in(&format!("G_{{{}{}}}(s)", i + 1, j + 1), &crate::linalg::clean_num(&num, &den), &den, "s")));
        }
        // the steady-state gain
        let g0 = g.dc_gain();
        let mut header: Vec<String> = vec!["G(0)".into()];
        header.extend(names.inputs.iter().map(|n| format!("from {n}")));
        let rows = (0..ny).map(|i| {
            let mut r: Vec<Cell> = vec![names.outputs.get(i).cloned().unwrap_or_default().into()];
            r.extend((0..nu).map(|j| Cell::from(f(g0[(i, j)]))));
            r
        }).collect();
        it.push(num_table(&header.iter().map(|s| s.as_str()).collect::<Vec<_>>(), rows));
        if g0.iter().any(|v| v.is_infinite()) {
            it.push(Item::Note("∞: the entry sees a pole at s = 0 (an integrator, a free position): a constant input makes it grow without bound.".into()));
        }
        // poles and the PBH test
        if poles {
            it.push(Item::H("Poles (eigenvalues of A)".into()));
            it.push(poles_table(&g.poles()));
        }
        if let Some((l, m)) = core::defective_marginal(&g.a) {
            it.push(Item::Warn(format!("The {m} poles at {} share one eigenvector (a Jordan block): each alone would be \
                \"marginal\", together they make a response that grows like t (as 1/s²). MATLAB's isstable says false.",
                fmt_c(l))));
        }
        let modes = g.modes();
        let hidden: Vec<_> = modes.iter().filter(|m| !(m.controllable && m.observable) && m.pole.im >= -1e-9).collect();
        if hidden.is_empty() {
            it.push(Item::Good("Every mode is controllable from the inputs and observable from the outputs.".into()));
            it.push(Item::Note("Checked one pole λ at a time (the PBH test): the inputs can move that mode when rank [λI − A, B] = n, \
                                the outputs can see it when rank [λI − A; C] = n. A hidden mode would cancel out of G(s).".into()));
        } else {
            let rows = hidden.iter().map(|m| vec![Cell::from(fmt_c(m.pole)),
                if m.controllable { colored("yes", pal().ok) } else { colored("no", pal().bad) },
                if m.observable { colored("yes", pal().ok) } else { colored("no", pal().bad) }]).collect();
            it.push(table(&["mode", "controllable", "observable"], rows));
            it.push(Item::Note("A mode the inputs cannot move, or the outputs cannot see, does not appear in G(s): \
                                its pole cancels (PBH test: rank [λI − A, B] or [λI − A; C] < n).".into()));
        }
        // transmission zeros and the RGA
        match g.tzeros() {
            Some(z) => {
                it.push(Item::H("Transmission zeros".into()));
                it.push(Item::Note("The values of s at which some input signal $e^{st}$ gives no output: the zeros of the whole model, \
                                    as the zeros of a single G(s) are.".into()));
                if z.is_empty() {
                    it.push(Item::P("None: G(s) keeps full rank at every finite s.".into()));
                } else {
                    let mut z = z;
                    z.sort_by(|a, b| a.re.total_cmp(&b.re));
                    it.push(Item::P(format!("s = {}", z.iter().filter(|q| q.im >= -1e-9).map(|q| if q.im.abs() > 1e-9 {
                        format!("{} ± {}j", fmt(q.re), fmt(q.im.abs())) } else { fmt(q.re) }).collect::<Vec<_>>().join(", "))));
                    if z.iter().any(|q| q.re > 1e-6) {
                        it.push(Item::Warn("A zero in the right half-plane (non-minimum phase): it limits how fast any controller can make \
                                            the loop, and a step may first move the wrong way.".into()));
                    }
                }
                if ny > 1 {
                    it.push(Item::Note("Where G(s) loses rank (det G(s) = 0 for a square G): an input direction then gives no output. \
                                        A MIMO model can have zeros although no entry has one.".into()));
                }
            }
            None => it.push(Item::Note(format!("Transmission zeros and the RGA need as many inputs as outputs (here {ny} × {nu}).", ))),
        }
        if ny > 1 && ny == nu {
            it.push(Item::H("Relative gain array at ω = 0 (RGA)".into()));
            match g.rga() {
                Ok(l) => {
                    let mut header: Vec<String> = vec!["Λ".into()];
                    header.extend(names.inputs.iter().cloned());
                    let rows = (0..ny).map(|i| {
                        let mut r: Vec<Cell> = vec![names.outputs.get(i).cloned().unwrap_or_default().into()];
                        r.extend((0..nu).map(|j| Cell::from(fmt(l[(i, j)]))));
                        r
                    }).collect();
                    it.push(num_table(&header.iter().map(|s| s.as_str()).collect::<Vec<_>>(), rows));
                    it.push(Item::Note("Λ = G(0) ∘ (G(0)⁻¹)ᵀ. Pair each output with the input whose λ is closest to 1; avoid a negative λ \
                                        (that loop changes sign when the others close). λ ≫ 1: strong interaction.".into()));
                }
                Err(e) => it.push(Item::Note(format!("No RGA: {e}."))),
            }
        }
        if self.discrete {
            it.extend(self.discrete_items(g, names));
        }
        it
    }

    fn discrete_items(&self, g: &Lti, names: &LtiNames) -> Vec<Item> {
        let ts = self.ts;
        let gd = g.c2d(ts, self.method);
        let mut it = vec![Item::H(format!("Discrete model, Ts = {} s ({})", fmt(ts), match self.method { Method::Zoh => "ZOH", Method::Tustin => "Tustin" }))];
        it.push(Item::Tex(r"\mathbf{x}[k+1] = \mathbf{A}_d\,\mathbf{x}[k] + \mathbf{B}_d\,\mathbf{u}[k], \qquad \mathbf{y}[k] = \mathbf{C}_d\,\mathbf{x}[k] + \mathbf{D}_d\,\mathbf{u}[k]".into()));
        it.push(Item::Tex(match self.method {
            Method::Zoh => r"\begin{bmatrix} \mathbf{A}_d & \mathbf{B}_d \\ 0 & \mathbf{I} \end{bmatrix} = \exp\!\left(\begin{bmatrix} \mathbf{A} & \mathbf{B} \\ 0 & 0 \end{bmatrix} T_s\right),\quad \mathbf{C}_d = \mathbf{C},\ \mathbf{D}_d = \mathbf{D}".into(),
            Method::Tustin => r"s = \frac{2}{T_s}\,\frac{z-1}{z+1}:\quad \mathbf{A}_d = (\mathbf{I} - \mathbf{A}T_s/2)^{-1}(\mathbf{I} + \mathbf{A}T_s/2)".into(),
        }));
        if gd.n() <= 8 {
            it.push(matrix_tex(r"\mathbf{A}_d", &gd.a));
            it.push(matrix_tex(r"\mathbf{B}_d", &gd.b));
            if self.method == Method::Tustin {
                it.push(matrix_tex(r"\mathbf{C}_d", &gd.c));
                it.push(matrix_tex(r"\mathbf{D}_d", &gd.d));
            }
        }
        let (i, j) = self.entry;
        let (num, den) = gd.tf(i, j);
        let lhs = if g.ny() * g.nu() > 1 { format!("G_{{{}{}}}(z)", i + 1, j + 1) } else { "G(z)".into() };
        if g.ny() * g.nu() > 1 {
            it.push(Item::P(format!("{} → {}:", names.inputs.get(j).cloned().unwrap_or_default(), names.outputs.get(i).cloned().unwrap_or_default())));
        }
        it.push(Item::Tex(tex::tf_in(&lhs, &crate::linalg::clean_num(&num, &den), &den, "z")));
        // the poles in z and what they mean in s
        let mut zp = gd.poles();
        zp.sort_by(|a, b| b.norm().total_cmp(&a.norm()));
        // ZOH: z = e^{sTs} of a continuous pole s; a pole faster than π/Ts folds back (aliases) and
        // ln(z)/Ts is then not s (review F4/H3: ωn 163.5 showed as 57.7)
        let cont = g.poles();
        let mut aliased = vec![];
        let rows = zp.iter().filter(|z| z.im >= -1e-12).map(|&z| {
            let s = Lti::z_to_s(z, ts);
            let wn = s.norm();
            let zeta = if wn > 1e-12 { -s.re / wn } else { f64::NAN };
            let tag = if z.norm() < 1.0 - 1e-9 { colored("inside", pal().ok) } else if z.norm() <= 1.0 + 1e-9 { colored("on the circle", pal().warn) } else { colored("outside", pal().bad) };
            let true_s = (self.method == Method::Zoh).then(|| cont.iter().filter(|c| (c.scale(ts).exp() - z).norm() <= 1e-6 * z.norm().max(1e-3))
                .find(|c| (**c - s).norm() > 1e-6 * c.norm().max(1.0))).flatten();
            let note = match true_s {
                Some(c) => {
                    aliased.push(*c);
                    colored(format!("aliased: really ωn {}", fmt(c.norm())), pal().warn)
                }
                None => Cell::from(""),
            };
            vec![Cell::from(fmt_c(z)), Cell::from(fmt(z.norm())), Cell::from(fmt_c(s)), Cell::from(fmt(wn)),
                 Cell::from(if s.im.abs() > 1e-9 { fmt(zeta) } else { "–".into() }), tag, note]
        }).collect();
        it.push(table(&["pole z", "|z|", "s = ln(z)/Ts", "ωn [rad/s]", "ζ", "unit circle", ""], rows));
        if let Some(c) = aliased.first() {
            it.push(Item::Warn(format!("Aliasing: the pole {} oscillates faster than π/Ts = {} rad/s, so in z it cannot be told apart from a \
                slower one; ln(z)/Ts gives that slower pole. MATLAB's damp(sysd) shows the same numbers. A smaller Ts keeps it.",
                fmt_c(*c).replace("+ ", "± "), fmt(std::f64::consts::PI / ts))));
        }
        it.push(Item::Note(match self.method {
            Method::Zoh => "ZOH (zero-order hold): the input is held constant between samples, as a digital controller's output is; \
                            the discrete model is then exact at the sampling instants. It adds zeros the continuous model has not \
                            (sampling zeros), often near z = −1.".into(),
            Method::Tustin => "Tustin (the bilinear map s = (2/Ts)(z − 1)/(z + 1)): it keeps a stable model stable and maps the whole \
                               frequency axis into 0 … π/Ts, so frequencies near π/Ts are squeezed (warped).".into(),
        }));
        let fastest = g.poles().iter().map(|p| p.norm()).fold(0.0, f64::max);
        let nyq = std::f64::consts::PI / ts;
        it.push(Item::Note(format!("Stable when every |z| < 1 (inside the unit circle). A sampled signal cannot show a frequency above \
            half the sampling rate, the Nyquist frequency π/Ts = {} rad/s: the frequency response repeats beyond it, so the Bode plot \
            ends there.", fmt(nyq))));
        if fastest > 0.2 * nyq {
            it.push(Item::Warn(format!("The fastest pole ({} rad/s) is above 0.2 π/Ts: Ts is coarse for this model (a rule of thumb is \
                ωn·Ts < 0.2·π); the discrete model differs a lot from the continuous one.", fmt(fastest))));
        }
        it
    }

    /// The plots: the step response and the pole-zero map of the plotted entry, then its Bode
    /// plot (continuous, and discrete up to π/Ts).
    pub fn plots(&mut self, ui: &mut Ui, g: &Lti, names: &LtiNames, salt: &str) {
        self.clamp_entry(g);
        if g.ny() == 0 || g.nu() == 0 {
            return;
        }
        let (i, j) = self.entry;
        let tag = format!("{} → {}", names.inputs.get(j).cloned().unwrap_or_default(), names.outputs.get(i).cloned().unwrap_or_default());
        let unit = names.output_units.get(i).cloned().unwrap_or_default();
        let gd = self.discrete.then(|| g.c2d(self.ts, self.method));
        let poles = g.poles();
        // the step: long enough for the slowest stable pole (5 τ), at most 60 s
        let slow = poles.iter().filter(|p| p.re < -1e-6).map(|p| -p.re).fold(f64::MAX, f64::min);
        let mut t_end = if slow < f64::MAX { (5.0 / slow).clamp(0.5, 60.0) } else { 10.0 };
        // an unstable model: until the response has grown about e⁴ times, not to 10¹⁰⁰
        let grow = poles.iter().map(|p| p.re).fold(0.0, f64::max);
        if grow > 1e-6 {
            t_end = t_end.min((4.0 / grow).max(0.05));
        }
        let fast = poles.iter().map(|p| p.norm()).fold(1e-3, f64::max);
        let dt = (t_end / 2000.0).min(0.1 / fast).max(t_end / 20000.0);
        let (t, y) = g.step(i, j, t_end, dt);
        let disc = gd.as_ref().map(|d| d.step(i, j, t_end, 0.0));
        let h = ((ui.available_height() - 12.0) * 0.55).max(120.0);
        side_split(ui, &format!("{salt}/top"), 0.62, h, |ui, w| {
            Plot::new((salt, "step")).height(h).width(w).legend(plot_legend()).axes()
                .x_axis_label("t [s]").y_axis_label(if unit.is_empty() { "y".to_string() } else { format!("y [{unit}]") })
                .show(ui, |pu| {
                    pu.line(Line::new(format!("unit step {tag}, linear model"), pts(&t, &y)).color(pal().th).width(1.8).style(LineStyle::dashed_loose()));
                    if let Some((td, yd)) = &disc {
                        // a sampled signal: held between samples
                        let mut st = vec![];
                        for k in 0..td.len() {
                            st.push([td[k], yd[k]]);
                            if let Some(tn) = td.get(k + 1) {
                                st.push([*tn, yd[k]]);
                            }
                        }
                        pu.line(Line::new(format!("discrete, Ts = {}", fmt(self.ts)), egui_plot::PlotPoints::new(st)).color(pal().mj).width(1.6));
                    }
                });
        }, |ui, _| {
            let (zeros, entry_poles): (Vec<Complex64>, Vec<Complex64>) = {
                let (num, den) = g.tf(i, j);
                (crate::linalg::roots(&crate::linalg::clean_num(&num, &den)), crate::linalg::roots(&den))
            };
            match &gd {
                None => {
                    // a pole of A that cancels out of this entry is drawn pale (review: the cart-pole looked
                    // like a double integrator, its zeros at 0 cancelled but its poles at 0 drawn)
                    let mut left = entry_poles.clone();
                    let (mut pp, mut hid): (Vec<[f64; 2]>, Vec<[f64; 2]>) = (vec![], vec![]);
                    for p in &poles {
                        let tol = 1e-4 * p.norm().max(1.0);
                        if let Some(k) = left.iter().position(|q| (q - p).norm() <= tol) {
                            left.remove(k);
                            pp.push([p.re, p.im]);
                        } else {
                            hid.push([p.re, p.im]);
                        }
                    }
                    let zz: Vec<[f64; 2]> = zeros.iter().map(|p| [p.re, p.im]).collect();
                    let r = pp.iter().chain(&zz).chain(&hid).map(|p| p[0].abs().max(p[1].abs())).fold(0.0, f64::max).max(1e-3) * 1.15;
                    let mut items = vec![(Mark::Cross, pal().bad, "poles of the entry")];
                    if !hid.is_empty() {
                        items.push((Mark::Cross, pal().faint, "cancelled in this entry"));
                    }
                    if !zz.is_empty() {
                        items.push((Mark::Circle, pal().mj, "zeros of the entry"));
                    }
                    marker_legend(ui, &items);
                    Plot::new((salt, "pz")).height((h - 20.0).max(80.0)).data_aspect(1.0).axes().include_y(-r).include_y(r)
                        .include_x(-r).include_x(0.15 * r).label_formatter(pz_hover).x_axis_label("Re s [rad/s]").y_axis_label("Im s [rad/s]")
                        .show(ui, |pu| {
                            pu.hline(HLine::new("", 0.0).color(pal().axis).width(0.8));
                            pu.vline(VLine::new("", 0.0).color(pal().axis).width(0.8));
                            pu.add(Points::new("", hid).shape(MarkerShape::Cross).radius(7.0).color(pal().faint));
                            pu.add(Points::new("", pp).shape(MarkerShape::Cross).radius(7.0).color(pal().bad));
                            pu.add(Points::new("", zz).shape(MarkerShape::Circle).radius(6.0).filled(false).color(pal().mj));
                        });
                }
                Some(d) => {
                    let pp: Vec<[f64; 2]> = d.poles().iter().map(|p| [p.re, p.im]).collect();
                    let (num, den) = d.tf(i, j);
                    let zz: Vec<[f64; 2]> = crate::linalg::roots(&crate::linalg::clean_num(&num, &den)).iter().map(|p| [p.re, p.im]).collect();
                    marker_legend(ui, &[(Mark::Cross, pal().bad, "poles in z"), (Mark::Circle, pal().mj, "zeros in z")]);
                    let circle: Vec<[f64; 2]> = (0..=200).map(|k| { let a = k as f64 / 200.0 * std::f64::consts::TAU; [a.cos(), a.sin()] }).collect();
                    Plot::new((salt, "zp")).height((h - 20.0).max(80.0)).data_aspect(1.0).axes().include_y(-1.15).include_y(1.15)
                        .include_x(-1.15).include_x(1.15).x_axis_label("Re z").y_axis_label("Im z")
                        .show(ui, |pu| {
                            pu.hline(HLine::new("", 0.0).color(pal().axis).width(0.8));
                            pu.vline(VLine::new("", 0.0).color(pal().axis).width(0.8));
                            pu.line(Line::new("unit circle", egui_plot::PlotPoints::new(circle)).color(pal().faint).width(1.0));
                            pu.add(Points::new("", pp).shape(MarkerShape::Cross).radius(7.0).color(pal().bad));
                            pu.add(Points::new("", zz).shape(MarkerShape::Circle).radius(6.0).filled(false).color(pal().mj));
                        });
                }
            }
        });
        ui.add_space(4.0);
        // Bode of the entry
        let mags: Vec<f64> = poles.iter().map(|p| p.norm()).filter(|m| *m > 1e-6).collect();
        let lo = mags.iter().cloned().fold(f64::MAX, f64::min).min(1.0) * 0.1;
        let mut hi = mags.iter().cloned().fold(0.0, f64::max).max(1.0) * 10.0;
        if self.discrete {
            hi = hi.max(std::f64::consts::PI / self.ts);
        }
        let ws = logspace(lo.max(1e-3), hi, 400);
        let curve = |m: &Lti, upto: f64| -> (Vec<f64>, Vec<f64>, Vec<f64>) {
            let (mut x, mut g1, mut p) = (vec![], vec![], vec![]);
            let mut prev = None;
            for &w in ws.iter().filter(|w| **w <= upto) {
                let v = m.freq(w)[(i, j)];
                x.push(w.log10());
                g1.push(db(v.norm()));
                let ph = core::unwrap_deg(prev, v.arg().to_degrees());
                prev = Some(ph);
                p.push(ph);
            }
            (x, g1, p)
        };
        let c = curve(g, f64::MAX);
        let dcurve = gd.as_ref().map(|d| curve(d, std::f64::consts::PI / self.ts * (1.0 - 1e-9)));
        let nyq = std::f64::consts::PI / self.ts;
        let bh = (ui.available_height() - 8.0).max(90.0);
        side_split(ui, &format!("{salt}/bode"), 0.5, bh, |ui, w| {
            Plot::new((salt, "mag")).height(bh).width(w).legend(plot_legend()).link_axis(egui::Id::new((salt, "bode")), [true, false])
                .axes_y().pad_bode(&c.1).x_grid_spacer(log_marks).x_axis_formatter(log_fmt).x_axis_label("ω [rad/s]").y_axis_label("|G| [dB]")
                .show(ui, |pu| {
                    pu.line(Line::new(format!("{tag}, continuous"), pts(&c.0, &c.1)).color(pal().th).width(1.8).style(LineStyle::dashed_loose()));
                    if let Some(d) = &dcurve {
                        pu.line(Line::new(format!("discrete (to π/Ts = {})", fmt(nyq)), pts(&d.0, &d.1)).color(pal().mj).width(1.8));
                        pu.vline(VLine::new("", nyq.log10()).color(pal().reference).style(LineStyle::dashed_loose()));
                    }
                });
        }, |ui, w| {
            Plot::new((salt, "ph")).height(bh).width(w).link_axis(egui::Id::new((salt, "bode")), [true, false])
                .phase_axis().pad_bode(&c.2).x_grid_spacer(log_marks).x_axis_formatter(log_fmt).x_axis_label("ω [rad/s]").y_axis_label("∠G [deg]")
                .show(ui, |pu| {
                    pu.line(Line::new("continuous", pts(&c.0, &c.2)).color(pal().th).width(1.8).style(LineStyle::dashed_loose()));
                    if let Some(d) = &dcurve {
                        pu.line(Line::new("discrete", pts(&d.0, &d.2)).color(pal().mj).width(1.8));
                        pu.vline(VLine::new("", nyq.log10()).color(pal().reference).style(LineStyle::dashed_loose()));
                    }
                });
        });
    }

    /// Julia (ControlSystemsBase) commands that give the same results from A, B, C, D.
    pub fn julia(&self, g: &Lti, names: &LtiNames, title: &str) -> String {
        let row = |m: &Mat, i: usize| (0..m.ncols()).map(|c| format!("{:?}", m[(i, c)])).collect::<Vec<_>>().join(" ");
        let mat = |m: &Mat| if m.nrows() == 0 || m.ncols() == 0 { format!("zeros({}, {})", m.nrows(), m.ncols()) }
                            else { format!("[{}]", (0..m.nrows()).map(|i| row(m, i)).collect::<Vec<_>>().join(";\n     ")) };
        let mut j = format!("# {title} (Analysis ▸ Linearisation), with ControlSystemsBase\n");
        j += "using ControlSystemsBase, LinearAlgebra\n";
        j += &format!("# inputs: {}\n# outputs: {}\n", names.inputs.join(", "), names.outputs.join(", "));
        if !names.states.is_empty() {
            j += &format!("# states: {}\n", names.states.join(", "));
        }
        j += &format!("A = {}\n", mat(&g.a));
        j += &format!("B = {}\n", mat(&g.b));
        j += &format!("C = {}\n", mat(&g.c));
        j += &format!("D = {}\n", mat(&g.d));
        j += "sys = ss(A, B, C, D)\n";
        j += "println(\"poles: \", round.(poles(sys), digits = 4))\n";
        j += "G = minreal(tf(sys), 1e-4)   # the transfer matrix, entry by entry (zeros on poles cancelled)\n";
        j += "display(G)\n";
        // entry by entry, on the minimal form: dcgain(sys) is Inf everywhere when A has a pole at 0
        j += "G0 = [dcgain(minreal(sys[i, j], 1e-7))[1] for i in 1:size(C, 1), j in 1:size(B, 2)]   # Inf: the entry sees a pole at s = 0\n";
        j += "println(\"G(0) = \", G0)\n";
        if g.nu() == g.ny() {
            j += "println(\"transmission zeros: \", round.(tzeros(minreal(sys, 1e-7)), digits = 4))   # minreal first, as on the page (MATLAB: tzero(minreal(sys)))\n";
            if g.nu() > 1 {
                j += "println(\"RGA: \", G0 .* inv(G0)')\n";
            }
        }
        // the PBH test, as on the page (rank(ctrb(sys)) is unreliable when A is badly scaled)
        j += "for λ in eigvals(A)   # PBH: λ controllable ⇔ rank [λI − A  B] = n, observable ⇔ rank [λI − A; C] = n\n";
        j += "    tol = 1e-7 * maximum(abs, [A B; C zeros(size(C, 1), size(B, 2))])\n";
        j += "    println(round(λ, digits = 4), \": controllable \", minimum(svdvals([λ*I - A B])) > tol, \", observable \", minimum(svdvals([λ*I - A; C])) > tol)\nend\n";
        if self.discrete {
            j += &format!("sysd = c2d(sys, {:?}, :{})   # the discrete model\n", self.ts, match self.method { Method::Zoh => "zoh", Method::Tustin => "tustin" });
            j += "println(\"poles in z: \", round.(poles(sysd), digits = 4))\n";
            j += "display(minreal(tf(sysd), 1e-4))\n";
        }
        let (i, e) = self.entry;
        j += &format!("\nusing GLMakie\nset_theme!(theme_latexfonts())\n(i, j) = ({}, {})   # the plotted entry: output i, input j\n", i + 1, e + 1);
        j += "r = step(sys[i, j], 10.0)\n";
        j += "fig = Figure(); ax = Axis(fig[1, 1], xlabel = \"t [s]\", ylabel = \"unit step\")\nlines!(ax, vec(r.t), vec(r.y), label = \"continuous\")\n";
        if self.discrete {
            j += "rd = step(sysd[i, j], 10.0); stairs!(ax, vec(rd.t), vec(rd.y), label = \"discrete\")\n";
        }
        j += "axislegend(ax); display(fig)\n";
        j
    }
}

/// A [`Lti`] from the whole-diagram linearisations of several inputs (the same A).
pub fn lti_of(lins: &[&crate::scape::LoopLinear], outputs: &[usize]) -> Option<Lti> {
    let l0 = lins.first()?;
    let n = l0.a.nrows();
    let b = Mat::from_fn(n, lins.len(), |i, j| lins[j].b[(i, 0)]);
    let c = Mat::from_fn(outputs.len(), n, |i, k| l0.c[(outputs[i], k)]);
    let d = Mat::from_fn(outputs.len(), lins.len(), |i, j| lins[j].d[outputs[i]]);
    Some(Lti::new(l0.a.clone(), b, c, d))
}

/// The Linear model page for the whole KinetusLab diagram.
pub struct DiagramLinear {
    pub scope: Scope,
    seen: u64,
    name: String,
    flat: Option<crate::scape::Diagram>,
    /// (block id, name, ticked)
    ins: Vec<(u32, String, bool)>,
    /// (name shown, name in the flat diagram, unit, ticked)
    outs: Vec<(String, String, String, bool)>,
    lins: Vec<(String, Result<crate::scape::LoopLinear, String>)>,
    /// where the diagram settles with the sources held (WP55): the operating point
    settle: Option<crate::scape::Settle>,
    /// the search for it, while it runs
    search: Option<crate::scape::SettleRun>,
    lti: Option<Lti>,
    names: LtiNames,
    view: LtiView,
    summary: Vec<Item>,
    items: Vec<Item>,
    julia: String,
    julia_file: Option<std::path::PathBuf>,
    dirty: bool,
    view_gen: u64,
}

impl DiagramLinear {
    pub fn new() -> Self {
        DiagramLinear { scope: Scope::Diagram, seen: u64::MAX, name: String::new(), flat: None, ins: vec![], outs: vec![], lins: vec![], settle: None, search: None,
                        lti: None, names: LtiNames::default(), view: LtiView::new(), summary: vec![], items: vec![], julia: String::new(),
                        julia_file: None, dirty: true, view_gen: u64::MAX }
    }

    /// Keep up with the KinetusLab diagram; true when the page can analyse it.
    pub fn available(&mut self, shared: &Shared) -> bool {
        let reg = &shared.registry;
        if shared.model.sel != SysSel::Builder {
            return false;
        }
        if reg.live_diagram_version != self.seen {
            self.seen = reg.live_diagram_version;
            self.flat = None;
            if let (Some(d), Some((name, _))) = (&reg.live_diagram, &reg.live) {
                let flat = d.flat();
                let (_, names) = d.flat_names();
                let old_in = std::mem::take(&mut self.ins);
                self.ins = flat.test_inputs().into_iter().map(|(id, n)| {
                    let on = old_in.iter().find(|o| o.1 == n).map(|o| o.2).unwrap_or(false);
                    (id, n, on)
                }).collect();
                if !self.ins.iter().any(|i| i.2) {
                    if let Some(i) = self.ins.first_mut() {
                        i.2 = true;
                    }
                }
                let old_out = std::mem::take(&mut self.outs);
                self.outs = flat.scope_signals().into_iter().filter(|(_, r)| !flat.is_reference(r)).map(|(n, r)| {
                    let unit = flat.port(&r).map(|p| p.unit).unwrap_or("").to_string();
                    let shown = names.get(&n).cloned().unwrap_or_else(|| n.clone());
                    let on = old_out.iter().find(|o| o.0 == shown).map(|o| o.3).unwrap_or(false);
                    (shown, n, unit, on)
                }).collect();
                if std::env::var("MUJOCO_LAB_RESPONSE_INPUTS").is_ok_and(|v| v == "all") {
                    self.ins.iter_mut().for_each(|i| i.2 = true);
                    self.outs.iter_mut().for_each(|o| o.3 = true);
                }
                if !self.outs.iter().any(|o| o.3) {
                    if let Some(o) = self.outs.first_mut() {
                        o.3 = true;
                    }
                }
                self.name = name.clone();
                self.flat = Some(flat);
                self.lins.clear();
                self.settle = None;
                self.search = None;
                self.dirty = true;
            }
        }
        self.flat.is_some() && !self.ins.is_empty() && !self.outs.is_empty()
    }

    fn compute(&mut self) {
        self.dirty = false;
        let Some(flat) = &self.flat else { return };
        if self.settle.is_none() && self.ins.iter().any(|i| i.2) {
            let run = self.search.take().unwrap_or_else(|| crate::scape::SettleRun::start(flat, &self.name, settle_limit()));
            self.settle = run.poll(settle_wait());
            if self.settle.is_none() {
                self.search = Some(run);
            }
        }
        // no operating point (yet): no linear model, and none of the diagram before
        if !matches!(&self.settle, Some(s) if !matches!(s, crate::scape::Settle::TimeOut { .. })) {
            self.summary = self.settle.iter().map(|s| Item::Bad(crate::scape::Diagram::settle_text(s, &|_| String::new()))).collect();
            self.lti = None;
            self.items.clear();
            self.julia.clear();
            self.julia_file = None;
            return;
        }
        let all: Vec<String> = self.outs.iter().map(|o| o.1.clone()).collect();
        for (id, n, on) in &self.ins {
            if *on && !self.lins.iter().any(|l| l.0 == *n) {
                let op = self.settle.as_ref().and_then(|s| s.state());
                self.lins.push((n.clone(), flat.linear_loop_at(&self.name, *id, &all, op)));
            }
        }
        let on_in: Vec<&(u32, String, bool)> = self.ins.iter().filter(|i| i.2).collect();
        let out_idx: Vec<usize> = self.outs.iter().enumerate().filter(|(_, o)| o.3).map(|(k, _)| k).collect();
        let mut errs = vec![];
        let mut ok = vec![];
        let mut used_in = vec![];
        for i in &on_in {
            match self.lins.iter().find(|l| l.0 == i.1).map(|l| &l.1) {
                Some(Ok(l)) => {
                    ok.push(l);
                    used_in.push(i.1.clone());
                }
                Some(Err(e)) => errs.push(format!("{}: {e}", i.1)),
                None => {}
            }
        }
        self.summary.clear();
        for e in &errs {
            self.summary.push(Item::Bad(format!("No linear model from {e}.")));
        }
        self.lti = lti_of(&ok, &out_idx);
        self.names = LtiNames {
            inputs: used_in,
            outputs: out_idx.iter().map(|&k| self.outs[k].0.clone()).collect(),
            output_units: out_idx.iter().map(|&k| self.outs[k].2.clone()).collect(),
            states: ok.first().map(|l| l.state_names.clone()).unwrap_or_default(),
        };
        let Some(g) = &self.lti else {
            self.items.clear();
            return;
        };
        let l0 = ok[0];
        let units = |n: &str| self.outs.iter().find(|o| o.1 == n).map(|o| o.2.clone()).unwrap_or_default();
        if let Some(s) = &self.settle {
            self.summary.push(Item::P(crate::scape::Diagram::settle_text(s, &units)));
        }
        self.summary.push(Item::P(format!("The whole diagram linearised there: {}.", l0.states_text())));
        if let Some(r) = l0.not_at_rest() {
            self.summary.push(Item::Warn(format!("Not an equilibrium of the diagram ({r}): the model describes the motion near this instant only.")));
        }
        for a in &l0.active_limits {
            self.summary.push(Item::Warn(format!("{a} is at its limit at the operating point: the loop is open there in the linear model.")));
        }
        for s in &l0.left_out {
            self.summary.push(Item::Note(s.clone()));
        }
        self.summary.extend(stability_summary_loop(g, &l0.state_owner, "(whole diagram)"));
        if !l0.saturations.is_empty() {
            self.summary.push(Item::Note(format!("{}: linear inside the output limits.", l0.saturations.join(", "))));
        }
        let mut it = vec![Item::H(format!("{}: the whole diagram (closed loop)", self.name))];
        it.push(Item::Tex(r"\dot{\mathbf{x}} = \mathbf{A}\,\mathbf{x} + \mathbf{B}\,\mathbf{r}, \qquad \mathbf{y} = \mathbf{C}\,\mathbf{x} + \mathbf{D}\,\mathbf{r}".into()));
        it.push(Item::P("x: MuJoCo's joint positions q and speeds q̇ (and actuator states), then the signal blocks' states \
                         (PID integral and filter, integrators, transfer functions), then the circuit's; r: the source blocks; \
                         y: the Scope signals.".into()));
        // each state by name, and the circuit values that share a state (Dyad retest N5, L1)
        if !l0.state_names.is_empty() && g.n() == l0.state_names.len() {
            it.push(Item::P(format!("x = [{}]", l0.state_names.join(", "))));
        }
        for m in &l0.merged {
            it.push(Item::Note(format!("Not a state of its own: {m}")));
        }
        if g.n() <= 12 {
            it.push(matrix_tex(r"\mathbf{A}", &g.a));
            it.push(matrix_tex(r"\mathbf{B}", &g.b));
            it.push(matrix_tex(r"\mathbf{C}", &g.c));
            if g.d.abs().max() > 0.0 {
                it.push(matrix_tex(r"\mathbf{D}", &g.d));
            }
        } else {
            it.push(Item::Note(format!("{} states: A, B, C, D are in the Julia commands.", g.n())));
        }
        it.extend(self.view.items(g, &self.names, true));
        self.items = it;
        let title = format!("Linear model of the KinetusLab diagram \"{}\" (whole diagram)", self.name);
        self.julia = self.view.julia(g, &self.names, &title);
        // the same model computed by KinetusLab.jl from the saved diagram (recomputed after a change)
        let q = |v: Vec<&String>| format!("[{}]", v.iter().map(|s| format!("{s:?}")).collect::<Vec<_>>().join(", "));
        let ins = q(self.ins.iter().filter(|i| i.2).map(|i| &i.1).collect());
        let outs = q(self.outs.iter().filter(|o| o.3).map(|o| &o.0).collect());
        self.julia = format!("# Computed again by KinetusLab.jl from the saved model (KinetusLab ▸ Add to system list), also after a change:\n\
                              #   using KinetusLab, ControlSystemsBase\n\
                              #   lin = lab_linearize({:?}; inputs = {ins}, outputs = {outs})\n\
                              #   sys = ss(lin)     # the same A, B, C, D as below\n\n{}", self.name, self.julia);
        let dir = super::tab_julia::script_folder();
        let file = dir.join(format!("{}_linear.jl", self.name));
        self.julia_file = (std::fs::create_dir_all(&dir).is_ok() && std::fs::write(&file, &self.julia).is_ok()).then_some(file);
    }

    /// The page. Returns true when the user switched to *Plant only*.
    pub fn ui(&mut self, ui: &mut Ui, shared: &mut Shared, deco: &mut dyn FnMut(&mut Ui, Slot), sys: &mut SystemPanel,
              view: &mut View3D) -> bool {
        let mut to_plant = false;
        let mut ch = false;
        if let Some(s) = self.search.as_ref().and_then(|r| r.poll(std::time::Duration::ZERO)) {
            self.settle = Some(s);
            self.search = None;
            self.dirty = true;
        }
        controls_panel(ui, "lm_controls", |ui| {
            deco(ui, Slot::Header);
            sys.ui(ui, &shared.registry, &mut shared.model);
            to_plant = scope_switch(ui, &mut self.scope, true);
            ui.separator();
            ui.heading("Inputs");
            small_hint(ui, "The diagram's source blocks (r).");
            for i in self.ins.iter_mut() {
                ch |= ui.checkbox(&mut i.2, i.1.as_str()).changed();
            }
            ui.heading("Outputs");
            small_hint(ui, "The signals on the diagram's Scopes (y).");
            for o in self.outs.iter_mut() {
                let label = if o.2.is_empty() { o.0.clone() } else { format!("{} [{}]", o.0, o.2) };
                ch |= ui.checkbox(&mut o.3, label).changed();
            }
            ui.separator();
            ch |= self.view.controls(ui, &self.names);
        });
        if ch || self.dirty {
            self.compute();
        }
        if sys.generation != self.view_gen {
            if let Some(p) = &sys.plant {
                self.view_gen = sys.generation;
                view.set_plant(p);
            }
        }
        egui::CentralPanel::default().show(ui, |ui| {
            let right = |ui: &mut Ui| {
                ui.label(RichText::new("∂ Linear model of the whole diagram").heading().color(pal().heading));
                if let Some(r) = &self.search {
                    settle_progress(ui, r);
                }
                results_box(ui, &self.summary, "lm_summary");
                if settle_again(ui, self.settle.as_ref()) {
                    self.settle = None;
                    self.dirty = true;
                }
                if let Some(msg) = julia_box(ui, &self.julia, self.julia_file.as_deref(), "lm_julia") {
                    shared.status = msg;
                }
                ui.separator();
                show_info(ui, &self.items, "lm_info");
                // the plant's own derivation comes after the loop, and says it is the plant alone (review H2)
                ui.separator();
                ui.label(RichText::new("The plant alone, without the controller blocks (its inputs are the actuators):")
                    .strong().color(pal().muted));
                sys.math_ui(ui);
            };
            top_split_w(ui, "lm", 0.45, 0.4, |ui, h| view.ui(ui, h, true), right);
            if let Some(g) = self.lti.clone() {
                self.view.plots(ui, &g, &self.names, "lm");
            } else if self.ins.iter().any(|i| i.2) && self.outs.iter().any(|o| o.3) {
                ui.label(if self.search.is_some() { "The linear model follows when the operating point is found." } else { "No linear model: see above." });
            } else {
                ui.label("Tick an input and an output on the left.");
            }
        });
        to_plant
    }
}

/// The time for the search for the operating point; hook MUJOCO_LAB_SETTLE_LIMIT=<s> (0: it runs out of
/// time at once, for a picture of that).
pub(super) fn settle_limit() -> std::time::Duration {
    std::env::var("MUJOCO_LAB_SETTLE_LIMIT").ok().and_then(|v| v.parse().ok()).map_or(crate::scape::SETTLE_LIMIT, std::time::Duration::from_secs)
}

/// How long a page waits for the operating point before it is drawn without it: most models are ready
/// by then. A picture (screenshot hook) waits for all of it.
pub(super) fn settle_wait() -> std::time::Duration {
    if std::env::var_os("MUJOCO_LAB_SCREENSHOT").is_some() { settle_limit() } else { std::time::Duration::from_millis(100) }
}

/// The search for the operating point as a progress bar.
pub(super) fn settle_progress(ui: &mut Ui, r: &crate::scape::SettleRun) {
    let (t, max_t) = r.reached();
    ui.add(egui::ProgressBar::new((t / max_t) as f32).text(format!("Finding the operating point… t = {t:.0} of at most {max_t:.0} s")))
        .on_hover_text("The diagram runs with its sources held at their values at t = 0, until the time by which it should have settled");
    ui.ctx().request_repaint_after(std::time::Duration::from_millis(80));
}

/// *Try again* after a search that ran out of time; true when clicked.
pub(super) fn settle_again(ui: &mut Ui, s: Option<&crate::scape::Settle>) -> bool {
    matches!(s, Some(crate::scape::Settle::TimeOut { .. })) && ui.button("⟲ Try again").on_hover_text("Search for the operating point again").clicked()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// No operating point in time: no linear model and no numbers of the diagram before; the next search
    /// gives them (first-order lag 1/(0.2 s + 1): pole at −5).
    #[test]
    fn no_linear_model_without_the_operating_point() {
        use crate::scape::{BKind, Diagram, PortRef, Settle, Wire};
        let mut d = Diagram { stop_time: 1.0, ..Default::default() };
        let r = d.add_named("Ref", BKind::Step { t0: 0.1, y0: 1.0, y1: 2.0 }, [0.0, 0.0]);
        let g = d.add_named("Lag", BKind::TransferFcn { num: vec![1.0], den: vec![0.2, 1.0] }, [200.0, 0.0]);
        let s = d.add_named("Scope", BKind::Scope { n: 1 }, [400.0, 0.0]);
        d.wires.push(Wire::new(PortRef::new(r, "y"), PortRef::new(g, "u")));
        d.wires.push(Wire::new(PortRef::new(g, "y"), PortRef::new(s, "in1")));
        let flat = d.flat();
        let mut p = DiagramLinear::new();
        p.name = format!("no_op_{}", std::process::id());
        p.ins = flat.test_inputs().into_iter().map(|(id, n)| (id, n, true)).collect();
        p.outs = flat.scope_signals().into_iter().map(|(n, _)| (n.clone(), n, String::new(), true)).collect();
        p.flat = Some(flat);
        let find = |p: &mut DiagramLinear| {
            p.settle = None;
            p.compute();
            while p.settle.is_none() {
                p.compute();
            }
        };
        find(&mut p);
        let pole = |p: &DiagramLinear| p.lti.as_ref().map(|g| g.a[(0, 0)]);
        assert!((pole(&p).unwrap() + 5.0).abs() < 1e-6);
        p.settle = Some(Settle::TimeOut { t: 0.4, max_t: 10.0 });
        p.compute();
        assert!(pole(&p).is_none() && p.items.is_empty() && p.julia.is_empty());
        assert!(matches!(&p.summary[..], [Item::Bad(t)] if t.contains("not found in time") && t.contains("0.4")));
        find(&mut p);
        assert!((pole(&p).unwrap() + 5.0).abs() < 1e-6 && !p.julia.is_empty());
    }

    /// Review F4/H3: with ZOH, a pole faster than π/Ts is flagged as aliased; Tustin and a fine Ts
    /// are not. 1/(s² + 2·0.3·163.5 s + 163.5²) at Ts = 0.05 (π/Ts = 62.8 rad/s).
    #[test]
    fn aliased_pole_is_flagged() {
        let (wn, z) = (163.5, 0.3);
        let a = Mat::from_row_slice(2, 2, &[0.0, 1.0, -wn * wn, -2.0 * z * wn]);
        let g = Lti::new(a, Mat::from_row_slice(2, 1, &[0.0, wn * wn]), Mat::from_row_slice(1, 2, &[1.0, 0.0]), Mat::zeros(1, 1));
        let names = LtiNames { inputs: vec!["u".into()], outputs: vec!["y".into()], ..Default::default() };
        let warned = |ts: f64, m: Method| {
            let mut v = LtiView { discrete: true, ts, method: m, entry: (0, 0), pick_entry: true };
            v.items(&g, &names, true).iter().any(|it| matches!(it, Item::Warn(s) if s.starts_with("Aliasing")))
        };
        assert!(warned(0.05, Method::Zoh));
        assert!(!warned(0.001, Method::Zoh));
        assert!(!warned(0.05, Method::Tustin));
    }
}
