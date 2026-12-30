//! Tab 3 — linearisation about an operating point, state-space model, poles, TF, validity check.

use eframe::egui::{self, Ui};
use egui_plot::{HLine, Line, LineStyle, MarkerShape, Plot, Points, VLine};

use super::Shared;
use super::common::*;
use super::tex;
use super::view3d::View3D;
use crate::core::{self, LinearModel, Plant};
use crate::linalg::{self, Mat};

pub struct LinearTab {
    pub(super) sys: SystemPanel,
    io: IoSelect,
    op: StateTable,
    u0: Vec<f64>,
    eps: f64,
    centered: bool,
    show_discrete: bool,
    pert_joint: usize,
    pert: f64,
    pert_vel: bool,
    duration: f64,
    lin: Option<LinearModel>,
    info: Vec<Item>,
    summary: Vec<Item>,
    sim: Option<(Vec<f64>, Vec<f64>, Vec<f64>)>,
    diverged: bool,
    /// the nonlinear run diverged at this time (MuJoCo stopped it)
    nl_diverged: Option<f64>,
    /// … or ended at the end of a drawn track (the sentence that says so)
    nl_track_end: Option<String>,
    pz: (Vec<[f64; 2]>, Vec<[f64; 2]>),
    view: View3D,
    seen_gen: u64,
    sys_name: String,
    /// WP3: the whole KinetusLab diagram (closed loop) on this page
    whole: super::linear_model::DiagramLinear,
    /// it was shown in the last frame
    whole_shown: bool,
    /// WP3: the MIMO and discrete-time parts for the plant only
    mimo: super::linear_model::LtiView,
    mimo_names: super::linear_model::LtiNames,
    /// the outputs the MIMO model uses: the sensors and the output chosen at the top, not every
    /// q(j)/qdot(j) the plant also offers (review: the coupled masses came out 6 × 2, not 2 × 2)
    mimo_rows: Vec<usize>,
}

impl LinearTab {
    pub fn new() -> Self {
        LinearTab {
            sys: SystemPanel::new("linear", "pendulum"),
            io: IoSelect::default(),
            op: StateTable::default(),
            u0: vec![],
            eps: 1e-6,
            centered: true,
            show_discrete: false,
            pert_joint: 0,
            pert: 0.2,
            pert_vel: false,
            duration: 5.0,
            lin: None,
            info: vec![],
            summary: vec![],
            sim: None,
            diverged: false,
            nl_diverged: None,
            nl_track_end: None,
            pz: (vec![], vec![]),
            view: View3D::new("lin3d"),
            seen_gen: 0,
            sys_name: String::new(),
            whole: super::linear_model::DiagramLinear::new(),
            whole_shown: false,
            mimo: super::linear_model::LtiView { pick_entry: false, ..super::linear_model::LtiView::new() },
            mimo_names: Default::default(),
            mimo_rows: vec![],
        }
    }

    pub fn csv(&self) -> (String, Vec<(String, Vec<f64>)>) {
        let Some((t, ynl, yl)) = &self.sim else { return ("linearisation.csv".into(), vec![]) };
        ("linearisation.csv".into(), vec![("t".into(), t.clone()), ("y_nonlinear".into(), ynl.clone()),
                                          ("y_linear".into(), yl.clone())])
    }

    fn compute(&mut self, shared: &mut Shared) {
        let Some(p) = self.sys.plant.clone() else { return };
        let x_op = p.make_state(&self.op.q, &self.op.v);
        self.u0.resize(p.nu(), 0.0);
        let lin = core::linearize(&p, &x_op, &self.u0, self.eps, self.centered);
        self.info = self.build_info(&p, &lin);
        // WP3: the MIMO model of every actuator to every output, and the discrete model
        let mut rows: Vec<usize> = (0..lin.c.nrows())
            .filter(|&i| i == self.io.i_out || p.outputs.get(i).is_some_and(|o| matches!(o.kind, core::OutKind::Sensor))).collect();
        if rows.is_empty() {
            rows = (0..lin.c.nrows()).collect();
        }
        let names = p.output_names();
        self.mimo_names = super::linear_model::LtiNames {
            inputs: p.inputs.clone(),
            outputs: rows.iter().map(|&i| names[i].clone()).collect(),
            output_units: rows.iter().map(|&i| p.output_label(i)).map(|l| l.split('[').nth(1).map(|u| u.trim_end_matches(']').to_string()).unwrap_or_default()).collect(),
            states: lin.state_names.clone(),
        };
        self.mimo_rows = rows;
        if p.nu() > 0 {
            // the plots show the pair chosen at the top
            self.mimo.entry = (self.mimo_rows.iter().position(|&i| i == self.io.i_out).unwrap_or(0), self.io.i_in);
            let g = Self::mimo_lti(&lin, &self.mimo_rows);
            self.info.extend(self.mimo.items(&g, &self.mimo_names, false));
        }
        self.summary = if lin.qacc_norm > 1e-6 {
            vec![Item::Warn(format!("Not an equilibrium: ‖q̈‖ = {} here, so the model only describes the motion near this \
                                     instant (choose q₀, u₀ where the system rests).", core::fmt(lin.qacc_norm)))]
        } else {
            vec![Item::Good(format!("Equilibrium (‖q̈‖ = {})", core::fmt(lin.qacc_norm)))]
        };
        self.summary.extend(stability_summary_a(&lin.a, "about this operating point"));
        if let Some(n) = p.model.nonsmooth_note() {
            self.summary.push(Item::Warn(n));
        }
        // F172: the physics step against the fastest mode found here
        let lam = core::fastest_mode(&lin.poles());
        if let Some(w) = core::coarse_step_text(p.model.timestep(), lam) {
            self.summary.push(Item::Warn(w));
        }
        self.simulate(&p, &lin);
        let (num, den) = lin.tf_min(self.io.i_in, self.io.i_out);
        let zeros = linalg::roots(&linalg::clean_num(&num, &den));
        self.pz = (lin.poles().iter().map(|z| [z.re, z.im]).collect(), zeros.iter().map(|z| [z.re, z.im]).collect());
        let _ = den;
        shared.status = format!("{}: linearised with mjd_transitionFD (ε = {}, {}; {})", p.name, crate::core::fmt(self.eps),
                                if self.centered { "centred" } else { "forward" }, lin.method);
        self.lin = Some(lin);
    }

    /// Nonlinear vs linear response to an initial perturbation of one joint.
    fn simulate(&mut self, p: &Plant, lin: &LinearModel) {
        let n = (self.duration / p.dt).round() as usize + 1;
        let t: Vec<f64> = (0..n).map(|i| i as f64 * p.dt).collect();
        let (mut q, mut v) = (self.op.q.clone(), self.op.v.clone());
        let target = if self.pert_vel { &mut v } else { &mut q };
        if let Some(x) = target.get_mut(self.pert_joint) {
            *x += self.pert;
        }
        let x0 = p.make_state(&q, &v);
        let nu = p.nu();
        let mut umat = vec![0.0; n * nu];
        for i in 0..n {
            umat[i * nu..(i + 1) * nu].copy_from_slice(&lin.u_op);
        }
        let res = p.simulate(&umat, n, &x0);
        // a diverged run stops early: compare only up to its last sample
        let (n, t) = (res.t.len(), t[..res.t.len()].to_vec());
        self.nl_diverged = res.diverged_at;
        self.nl_track_end = res.track_end.clone();
        let y = res.col(self.io.i_out);
        let dx0 = p.deviation(&x0, &lin.x_op);
        let dx0: Vec<f64> = lin.kept.iter().map(|k| dx0[*k]).collect();
        let du = vec![0.0; n];
        let yl: Vec<f64> = core::linear_response(&lin.a, &lin.b_col(self.io.i_in), &lin.c_row(self.io.i_out),
                                                 lin.d_elem(self.io.i_out, self.io.i_in), &t, &du, &dx0)
            .into_iter().map(|v| v + lin.y_op[self.io.i_out]).collect();
        let lo = y.iter().cloned().fold(f64::MAX, f64::min);
        let hi = y.iter().cloned().fold(f64::MIN, f64::max);
        let span = (hi - lo).max(1e-6);
        self.diverged = yl.iter().any(|v| !v.is_finite() || *v > hi + 2.0 * span || *v < lo - 2.0 * span);
        self.view.set_trajectory(res.t.clone(), res.qpos, true);
        self.sim = Some((t, y, yl));
    }

    fn build_info(&self, p: &Plant, lin: &LinearModel) -> Vec<Item> {
        let mut it = vec![Item::H(format!("{} — linear model", p.name))];
        it.push(Item::Tex(r"\dot{\mathbf{x}} = \mathbf{A}\,\mathbf{x} + \mathbf{B}\,\mathbf{u}, \qquad y = \mathbf{C}\,\mathbf{x} + \mathbf{D}\,\mathbf{u}".into()));
        if lin.qacc_norm > 1e-6 {
            it.push(Item::Warn(format!(
                "Not an equilibrium: $\\|\\ddot{{q}}\\| = {}$ at this operating point. The model describes deviations along a moving \
                 trajectory; choose $q_0$, $u_0$ so that the system is at rest (e.g. $u_0$ balancing gravity).", tex::num(lin.qacc_norm))));
        } else {
            it.push(Item::Good(format!("Equilibrium: $\\|\\ddot{{q}}\\| = {}$", tex::num(lin.qacc_norm))));
        }
        let sn = &lin.state_names;
        let xs: Vec<String> = sn.iter().map(|n| tex::symbol(n)).collect();
        let us: Vec<String> = p.inputs.iter().map(|n| tex::symbol(n)).collect();
        it.push(Item::Tex(format!(r"\mathbf{{x}} = {}{}", tex::column(&xs),
            if us.is_empty() { String::new() } else { format!(r",\qquad \mathbf{{u}} = {}", tex::column(&us)) })));
        it.push(matrix_tex(r"\mathbf{A}", &lin.a));
        if lin.b.ncols() > 0 {
            it.push(matrix_tex(r"\mathbf{B}", &lin.b));
        }
        let names = p.output_names();
        let io = self.io.i_out;
        let c1 = Mat::from_row_slice(1, lin.c.ncols(), lin.c.row(io).transpose().as_slice());
        let mut cd = format!(r"y = {}:\qquad \mathbf{{C}} = {}", tex::symbol(&names[io]), tex::matrix(&c1));
        if lin.d.ncols() > 0 {
            let d1 = Mat::from_row_slice(1, lin.d.ncols(), lin.d.row(io).transpose().as_slice());
            cd += &format!(r",\quad \mathbf{{D}} = {}", tex::matrix(&d1));
        }
        it.push(Item::Tex(cd));
        it.push(Item::H("Eigenvalues of $\\mathbf{A}$ (poles)".into()));
        let poles = lin.poles();
        it.push(poles_table(&poles));
        let tol = core::marginal_tol(&poles);
        if poles.iter().any(|z| z.re > tol) {
            it.push(Item::Bad("Unstable operating point: a pole lies in the right half-plane.".into()));
        } else if poles.iter().any(|z| z.re.abs() <= tol) {
            it.push(Item::Warn("Marginally stable — pole(s) on the imaginary axis (e.g. a free coordinate with no spring).".into()));
        } else {
            it.push(Item::Good("Asymptotically stable operating point.".into()));
        }
        if p.nu() > 0 {
            let (num, den) = lin.tf_min(self.io.i_in, io);
            it.push(Item::H(format!("Transfer function from ${}$ to ${}$", tex::symbol(&p.inputs[self.io.i_in]), tex::symbol(&names[io]))));
            it.push(tf_item("G(s)", &linalg::clean_num(&num, &den), &den));
            it.push(Item::Tex(r"G(s) = \mathbf{C}\,(s\mathbf{I} - \mathbf{A})^{-1}\mathbf{B} + \mathbf{D}".into()));
            // one pole at a time (PBH), as the whole-diagram page: the Krylov rank of ctrb/obsv is
            // unreliable when A's entries differ a lot in size (review 2026-12-14)
            let b = lin.b.columns(self.io.i_in, 1).into_owned();
            let d1 = Mat::from_element(1, 1, lin.d.get((io, self.io.i_in)).copied().unwrap_or(0.0));
            let modes = crate::lti::Lti::new(lin.a.clone(), b, c1.clone(), d1).modes();
            let n = modes.len();
            let (rc, ro) = (modes.iter().filter(|m| m.controllable).count(), modes.iter().filter(|m| m.observable).count());
            it.push(table(&["property", "modes", "of n", ""], vec![
                vec!["controllable from u".into(), rc.to_string().into(), n.to_string().into(),
                     if rc == n { colored("yes", pal().ok) } else { colored("no", pal().bad) }],
                vec!["observable from y".into(), ro.to_string().into(), n.to_string().into(),
                     if ro == n { colored("yes", pal().ok) } else { colored("no", pal().bad) }],
            ]));
            let hidden: Vec<String> = modes.iter().filter(|m| !(m.controllable && m.observable) && m.pole.im >= -1e-9)
                .map(|m| format!("{} ({})", core::fmt_c(m.pole), if !m.controllable { "u cannot move it" } else { "y cannot see it" })).collect();
            if !hidden.is_empty() {
                it.push(Item::Note(format!("Hidden modes: {}. They cancel out of G(s). Checked one pole λ at a time (PBH test): \
                    rank [λI − A, b] = n and rank [λI − A; c] = n.", hidden.join(", "))));
            }
        }
        // compare with the analytical model at the origin
        let at_origin = self.op.q.iter().chain(&self.op.v).chain(&self.u0).all(|v| v.abs() < 1e-12);
        if let Some(th) = &p.theory {
            if th.a.shape() == lin.a.shape() {
                if at_origin {
                    let diff = (&th.a - &lin.a).abs().max();
                    let scale = th.a.abs().max().max(1e-12);
                    let with_b = th.b.shape() == lin.b.shape() && lin.b.ncols() > 0;
                    it.push(Item::H(if with_b { "Analytical $\\mathbf{A}$, $\\mathbf{B}$ (hand derivation)" }
                                    else { "Analytical $\\mathbf{A}$ (hand derivation)" }.into()));
                    it.push(matrix_tex(r"\mathbf{A}_{\mathrm{theory}}", &th.a));
                    let msg = format!("$\\max|\\mathbf{{A}}_{{\\mathrm{{theory}}}} - \\mathbf{{A}}_{{\\mathrm{{MuJoCo}}}}| = {}$ ({:.3} % of $\\max|\\mathbf{{A}}|$)",
                                      tex::num(diff), 100.0 * diff / scale);
                    it.push(if diff / scale < 0.02 { Item::Good(msg) } else { Item::Warn(msg) });
                    if with_b {
                        let diff = (&th.b - &lin.b).abs().max();
                        let scale = th.b.abs().max().max(1e-12);
                        it.push(matrix_tex(r"\mathbf{B}_{\mathrm{theory}}", &th.b));
                        let msg = format!("$\\max|\\mathbf{{B}}_{{\\mathrm{{theory}}}} - \\mathbf{{B}}_{{\\mathrm{{MuJoCo}}}}| = {}$ ({:.3} % of $\\max|\\mathbf{{B}}|$)",
                                          tex::num(diff), 100.0 * diff / scale);
                        it.push(if diff / scale < 0.02 { Item::Good(msg) } else { Item::Warn(msg) });
                    }
                } else {
                    it.push(Item::Note("The analytical $\\mathbf{A}$ is derived at the origin; set the operating point to zero to compare.".into()));
                }
            }
        }
        if self.show_discrete {
            it.push(Item::H(format!("Discrete model over the physics step h = {} (not the controller's sampling time Ts)",
                                    super::common::fmt_time(lin.dt))));
            it.push(Item::Tex(r"\mathbf{x}[k+1] = \mathbf{A}_d\,\mathbf{x}[k] + \mathbf{B}_d\,\mathbf{u}[k]".into()));
            it.push(matrix_tex(r"\mathbf{A}_d", &lin.ad));
            if lin.bd.ncols() > 0 {
                it.push(matrix_tex(r"\mathbf{B}_d", &lin.bd));
            }
            it.push(Item::Tex(r"\begin{bmatrix} \mathbf{A}_d & \mathbf{B}_d \\ 0 & \mathbf{I} \end{bmatrix} = \exp\!\left(\begin{bmatrix} \mathbf{A} & \mathbf{B} \\ 0 & 0 \end{bmatrix}\Delta t\right)".into()));
            it.push(Item::Note(format!("Zero-order hold of the continuous model (A, B: {}). MuJoCo's own step (its integrator, implicit damping) differs from this by O(Δt).", lin.method)));
        }
        it
    }

    /// The plant's linear model on the chosen output rows.
    fn mimo_lti(lin: &LinearModel, rows: &[usize]) -> crate::lti::Lti {
        let c = Mat::from_fn(rows.len(), lin.c.ncols(), |i, j| lin.c[(rows[i], j)]);
        let d = Mat::from_fn(rows.len(), lin.d.ncols(), |i, j| lin.d[(rows[i], j)]);
        crate::lti::Lti::new(lin.a.clone(), lin.b.clone(), c, d)
    }

    pub(super) fn view_mut(&mut self) -> &mut View3D {
        &mut self.view
    }

    /// `deco` draws the workspace's shared parts: the header at the top of the controls and the
    /// graph-tab strip above the plots.
    pub fn ui(&mut self, ui: &mut Ui, shared: &mut Shared, deco: &mut dyn FnMut(&mut Ui, Slot)) {
        let mut recompute = false;
        self.sys.sync(&shared.registry, &mut shared.model);
        // (the page may just have loaded another plant: its own inputs and outputs)
        shared.pick.follow(&shared.registry, &shared.model);
        // WP3: the KinetusLab diagram as a whole (closed loop), unless Plant only is chosen
        if shared.pick.whole() {
            self.whole_shown = true;
            return self.whole.ui(ui, shared, deco, &mut self.sys, &mut self.view);
        }
        if std::mem::take(&mut self.whole_shown) {
            self.whole.leave();
            // the same plant again: only the 3-D view is new
            if let Some(p) = self.sys.plant.clone().filter(|_| self.sys.generation == self.seen_gen) {
                self.view.set_plant(&p);
                if self.sys.sel == super::common::SysSel::Builder {
                    self.op.seed_if_new(&p, &shared.registry);
                }
                recompute = true;
            }
        }
        let out_before = self.io.i_out;
        recompute |= self.io.take(&shared.pick.plant);
        if super::common::io_guard(ui, shared, &mut self.sys, false, deco) {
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
                    self.op.sync(&p);
                    self.op.seed_from_builder(&p, &shared.registry, self.sys.sel == super::common::SysSel::Builder);
                    self.view.set_plant(&p);
                    if p.name != self.sys_name {
                        self.sys_name = p.name.clone();
                        self.u0 = vec![0.0; p.nu()];
                        // perturb the joint the selected output measures (Furuta: the pendulum, not the arm)
                        self.pert_joint = p.output_joint(self.io.i_out)
                            .unwrap_or_else(|| p.joints.iter().position(|j| j.hinge).unwrap_or(0));
                        self.pert = if p.joints.get(self.pert_joint).is_some_and(|j| j.hinge) { 0.2 } else { 0.05 };
                        if let Some(sd) = p.sysdef {
                            self.duration = sd.sim_time;
                        }
                        // velocity-output systems have no restoring force: kick the velocity instead
                        self.pert_vel = p.sysdef.is_some_and(|s| s.key == "dc_motor" || s.key == "mass_damper");
                        if self.pert_vel {
                            self.pert = 1.0;
                        }
                    }
                }
                recompute = true;
            }
            ui.separator();
            // the discrete model near the top, where it is seen at 1366×768 (review H1)
            recompute |= self.mimo.controls(ui, &self.mimo_names);
            if self.io.i_out != out_before {
                if let Some(j) = self.sys.plant.as_ref().and_then(|p| p.output_joint(self.io.i_out)) {
                    self.pert_joint = j;
                }
            }
            ui.separator();
            recompute |= self.op.ui(ui, "lin", "Operating point x₀");
            if !self.u0.is_empty() {
                egui::Grid::new("lin_u0").num_columns(2).show(ui, |ui| {
                    let names = self.sys.plant.as_ref().map(|p| p.inputs.clone()).unwrap_or_default();
                    for (i, u) in self.u0.iter_mut().enumerate() {
                        ui.label(format!("u₀ {}", names.get(i).cloned().unwrap_or_default()));
                        recompute |= ui.add(egui::DragValue::new(u).speed(0.01).max_decimals(4)).changed();
                        ui.end_row();
                    }
                });
            }
            if self.sys.plant.as_ref().is_some_and(|p| p.sysdef.is_some_and(|s| matches!(s.key, "cartpole" | "pendulum" | "furuta"))) {
                if ui.button("Flip the pendulum: θ = π").clicked() {
                    if let Some(i) = self.op.names.iter().position(|n| n == "theta") {
                        self.op.q.iter_mut().for_each(|v| *v = 0.0);
                        self.op.v.iter_mut().for_each(|v| *v = 0.0);
                        self.op.q[i] = std::f64::consts::PI;
                        recompute = true;
                    }
                }
            }
            ui.separator();
            ui.heading("Finite differences");
            egui::Grid::new("lin_fd").num_columns(2).show(ui, |ui| {
                ui.label("ε");
                let mut e = self.eps.log10();
                if ui.add(egui::Slider::new(&mut e, -10.0..=-2.0).step_by(0.5).custom_formatter(|v, _| format!("10{}", crate::core::superscript(v.round() as i32)))).changed() {
                    self.eps = 10f64.powf(e);
                    recompute = true;
                }
                ui.end_row();
            });
            recompute |= ui.checkbox(&mut self.centered, "Centred differences (O(ε²))").changed();
            recompute |= ui.checkbox(&mut self.show_discrete, "Show Ad, Bd over the physics step h").changed();
            ui.separator();
            ui.heading("Validity check");
            small_hint(ui, "Release the system from x₀ + δ and compare the nonlinear MuJoCo response with the linear prediction.");
            egui::Grid::new("lin_pert").num_columns(2).show(ui, |ui| {
                ui.label("Perturbed joint");
                let txt = self.op.names.get(self.pert_joint).cloned().unwrap_or_default();
                egui::ComboBox::from_id_salt("lin_pj").selected_text(txt).show_ui(ui, |ui| {
                    for (i, n) in self.op.names.iter().enumerate() {
                        recompute |= ui.selectable_value(&mut self.pert_joint, i, n).changed();
                    }
                });
                ui.end_row();
                ui.label("Perturb");
                ui.horizontal(|ui| {
                    recompute |= ui.radio_value(&mut self.pert_vel, false, "position q").changed();
                    recompute |= ui.radio_value(&mut self.pert_vel, true, "velocity q̇").changed();
                });
                ui.end_row();
                ui.label("δ");
                recompute |= ui.add(egui::Slider::new(&mut self.pert, -5.0..=5.0).clamping(egui::SliderClamping::Never)).changed();
                ui.end_row();
                recompute |= num_row(ui, "Duration", &mut self.duration, 0.1, 0.1..=120.0, " s");
            });
            ui.add_space(6.0);
            recompute |= big_button(ui, "∂ Linearise") || super::common::take_run_key(ui);
        });
        if recompute {
            self.compute(shared);
        }

        egui::CentralPanel::default().show(ui, |ui| {
            let (view, sys) = (&mut self.view, &mut self.sys);
            let (info, summary, diverged) = (&self.info, &self.summary, self.diverged);
            top_split(ui, "work", 0.45, |ui, h| view.ui(ui, h, true), |ui| {
                results_box(ui, summary, "lin_summary");
                if let Some(td) = self.nl_diverged {
                    ui.label(egui::RichText::new(core::diverged_text(td)).small().color(pal().bad));
                }
                if let Some(s) = &self.nl_track_end {
                    ui.label(egui::RichText::new(s).small().color(pal().warn));
                }
                if diverged {
                    ui.label(egui::RichText::new("Validity check: the linear prediction leaves the nonlinear response (see the plot).")
                        .small().color(pal().warn));
                }
                ui.separator();
                show_info(ui, info, "lin_info");
                // the hand derivation after the linear model, not above it (review H1: it pushed G(s), G(0) … off screen)
                ui.separator();
                sys.math_ui(ui);
            });
            // WP3: with the discrete model on, the plots compare it with the continuous one
            if self.mimo.discrete {
                if let Some(l) = &self.lin {
                    if l.b.ncols() > 0 {
                        let g = Self::mimo_lti(l, &self.mimo_rows);
                        self.mimo.plots(ui, &g, &self.mimo_names, "lin_m");
                        return;
                    }
                }
            }
            let h = plot_height(ui, 1);
            let cursor = self.view.time();
            let Some((t, y, yl)) = &self.sim else { return };
            let mut to_vel = false;
            side_split(ui, "lin/plots", 0.64, h, |ui, w| {
                let out = self.sys.plant.as_ref().map(|p| p.output_label(self.io.i_out)).unwrap_or_default();
                // an output the perturbation does not move (a speed after a position step with no restoring
                // force): say so and offer the velocity, rather than draw a flat line (SU L12)
                let y0 = y.first().copied().unwrap_or(0.0);
                let dev = y.iter().chain(yl.iter()).map(|v| (v - y0).abs()).fold(0.0, f64::max);
                if dev < 1e-9 * y0.abs().max(1.0) {
                    let joint = self.op.names.get(self.pert_joint).cloned().unwrap_or_default();
                    ui.add_space(24.0);
                    ui.vertical_centered(|ui| {
                        ui.set_max_width(w.min(560.0));
                        ui.label(egui::RichText::new("Validity check: nothing to compare").size(16.0).strong());
                        ui.add_space(6.0);
                        if self.pert_vel {
                            ui.label(format!("{out} does not move when the speed of {joint} is perturbed. Pick another \
                                              perturbed joint, or another output at the top."));
                        } else {
                            ui.label(format!("{out} stays at {} when {joint} is moved by δ = {}: nothing moves it back \
                                              (no spring or gravity), so the nonlinear run and the linear model are the same \
                                              constant. Perturb the speed to compare a motion.", core::fmt(y0), core::fmt(self.pert)));
                            ui.add_space(6.0);
                            if ui.button(format!("Perturb the velocity q̇ of {joint}")).clicked() {
                                to_vel = true;
                            }
                        }
                    });
                    return;
                }
                // clip the diverging linear prediction so the nonlinear response stays readable (the CSV has it whole)
                let (lo, hi) = y.iter().fold((f64::MAX, f64::MIN), |(a, b), v| (a.min(*v), b.max(*v)));
                let room = 2.0 * (hi - lo).max(1e-6);
                let shown: Vec<f64> = yl.iter().map(|v| if v.is_finite() { v.clamp(lo - room, hi + room) } else { hi + room }).collect();
                Plot::new("lin_resp").height(h).width(w).legend(plot_legend()).axes()
                    .x_axis_label("t [s]").y_axis_label(out)
                    .show(ui, |pu| {
                        pu.line(Line::new("MuJoCo", pts(t, y)).color(pal().mj).width(2.2));
                        pu.line(Line::new(if self.diverged { "linearised model (clipped: diverges)" } else { "linearised model" },
                                          pts(t, &shown)).color(pal().th).width(1.8).style(LineStyle::dashed_loose()));
                        if let Some(c) = cursor {
                            pu.vline(VLine::new("", c).color(pal().cursor));
                        }
                    });
            }, |ui, _| {
                let (poles, zeros) = &self.pz;
                // room around the outermost pole / zero, so none sits on the frame
                let r = poles.iter().chain(zeros.iter()).map(|p| p[0].abs().max(p[1].abs())).fold(0.0, f64::max).max(1e-3) * 1.15;
                let re_lo = poles.iter().chain(zeros.iter()).map(|p| p[0]).fold(0.0, f64::min);
                let re_hi = poles.iter().chain(zeros.iter()).map(|p| p[0]).fold(0.0, f64::max);
                let mut items = vec![(Mark::Cross, pal().bad, "poles")];
                if !zeros.is_empty() {
                    items.push((Mark::Circle, pal().mj, "zeros"));
                }
                marker_legend(ui, &items);
                Plot::new("lin_pz").height((h - 20.0).max(80.0)).data_aspect(1.0).axes()
                    .include_y(-r).include_y(r).include_x(re_lo - 0.15 * r).include_x(re_hi + 0.15 * r).label_formatter(pz_hover).x_axis_label("Re s [rad/s]").y_axis_label("Im s [rad/s]")
                    .show(ui, |pu| {
                        pu.hline(HLine::new("", 0.0).color(pal().axis).width(0.8));
                        pu.vline(VLine::new("", 0.0).color(pal().axis).width(0.8));
                        pu.add(Points::new("", poles.clone()).shape(MarkerShape::Cross).radius(7.0).color(pal().bad));
                        if !zeros.is_empty() {
                            pu.add(Points::new("", zeros.clone()).shape(MarkerShape::Circle).radius(6.0).filled(false).color(pal().mj));
                        }
                    });
            });
            if to_vel {
                self.pert_vel = true;
                self.pert = 1.0;
                self.compute(shared);
            }
        });
    }
}
