//! The Mechanics page: the free-body diagram of each part of the mechanism during a run, and the
//! equations of motion as formulas (see [`crate::mechanics`]).

use eframe::egui::{self, Align2, Color32, Pos2, Rect, RichText, Shape, Stroke, Ui, vec2};

use super::Shared;
use super::common::*;
use super::tex;
use super::theme::pal;
use super::view3d::{Projection, View3D};
use crate::core::{self, Plant};
use crate::mechanics::{self as me, Equations, FreeBody, LoadKind, Mechanics, Moment};
use crate::mj::OnlyPart;

pub struct MechanicsTab {
    pub(super) sys: SystemPanel,
    op: StateTable,
    u0: Vec<f64>,
    duration: f64,
    /// the whole mechanism, with the replay
    view: View3D,
    /// one part cut free
    part_view: View3D,
    parts: Vec<(usize, String)>,
    part: usize,
    /// how far the user moved the picture of the part away from its centre of mass
    pan: [f64; 3],
    motion: bool,
    others: bool,
    moments: Vec<Moment>,
    solver: Option<Mechanics>,
    /// the largest force and moment on this part in the run: the arrows keep one scale
    scale: (f64, f64),
    scaled_for: Option<usize>,
    /// nothing moves in the run
    still: bool,
    diverged_at: Option<f64>,
    track_end: Option<String>,
    equations: Option<Result<Equations, String>>,
    short: bool,
    /// the equations as they are shown, for `short`
    items: Vec<Item>,
    seen_gen: u64,
    sys_name: String,
}

impl MechanicsTab {
    pub fn new() -> Self {
        MechanicsTab {
            sys: SystemPanel::new("mechanics", "pendulum"),
            op: StateTable::default(),
            u0: vec![],
            duration: 5.0,
            view: View3D::new("mech3d"),
            part_view: View3D::new("mech_part"),
            parts: vec![],
            part: 0,
            pan: [0.0; 3],
            motion: true,
            others: false,
            moments: vec![],
            solver: None,
            scale: (1.0, 1.0),
            scaled_for: None,
            still: false,
            diverged_at: None,
            track_end: None,
            equations: None,
            short: false,
            items: vec![],
            seen_gen: u64::MAX,
            sys_name: String::new(),
        }
    }

    pub(super) fn view_mut(&mut self) -> &mut View3D {
        &mut self.view
    }

    /// Every load on the part shown over the run: t, then each force and moment, then m a.
    pub fn csv(&mut self) -> (String, Vec<(String, Vec<f64>)>) {
        let Some(&(body, ref name)) = self.parts.get(self.part) else { return ("free_body.csv".into(), vec![]) };
        let file = format!("free_body_{}.csv", name.chars().map(|c| if c.is_alphanumeric() { c } else { '_' }).collect::<String>());
        let Some(solver) = &mut self.solver else { return (file, vec![]) };
        let mut cols: Vec<(String, Vec<f64>)> = vec![("t".into(), vec![])];
        for (i, x) in self.moments.iter().enumerate() {
            solver.set(x);
            let f = solver.free_body(body);
            cols[0].1.push(x.t);
            let mut put = |name: String, v: f64| {
                let k = cols.iter().position(|c| c.0 == name).unwrap_or_else(|| {
                    cols.push((name, vec![0.0; i]));
                    cols.len() - 1
                });
                // (two loads with one name, as the ends of two springs, are added)
                if cols[k].1.len() > i { cols[k].1[i] += v } else { cols[k].1.push(v) }
            };
            for l in &f.loads {
                for (k, a) in ["x", "y", "z"].iter().enumerate() {
                    if l.kind != LoadKind::Other || me::norm(l.force) > 0.0 {
                        put(format!("F{a} {} [N]", l.what), l.force[k]);
                    }
                    if !l.m_sym.is_empty() {
                        put(format!("M{a} {} [N m]", l.what), l.moment[k]);
                    }
                }
            }
            for (k, a) in ["x", "y", "z"].iter().enumerate() {
                put(format!("m a{a} [N]"), f.ma()[k]);
            }
            for c in &mut cols {
                c.1.resize(i + 1, 0.0); // a contact that ended
            }
        }
        (file, cols)
    }

    /// Run the model and take over its equations.
    fn compute(&mut self, shared: &mut Shared) {
        let Some(p) = self.sys.plant.clone() else { return };
        self.u0.resize(p.nu(), 0.0);
        let n = (self.duration / p.dt).round() as usize + 1;
        let x0 = p.make_state(&self.op.q, &self.op.v);
        let r = me::run(&p, &self.u0.repeat(n), n, &x0);
        self.view.set_trajectory(r.moments.iter().map(|m| m.t).collect(), r.moments.iter().flat_map(|m| m.q.iter().copied()).collect(), true);
        self.moments = r.moments;
        self.still = self.moments.iter().flat_map(|m| &m.v).all(|v| v.abs() < 1e-6);
        self.diverged_at = r.diverged_at;
        self.track_end = r.track_end;
        self.scaled_for = None;
        shared.status = format!("{}: {} s with MuJoCo, h = {} s", p.name, core::fmt(self.duration), core::fmt(p.dt));
    }

    /// Point the picture of the part along the axis of its joint, so a plane mechanism is seen as it is
    /// drawn on paper.
    fn aim(&mut self, p: &Plant) {
        let Some(&(body, _)) = self.parts.get(self.part) else { return };
        let m = &p.model;
        let hinge = (0..m.njnt()).find(|&j| m.jnt_bodyid()[j] as usize == body && m.jnt_type()[j] == crate::ffi::mjtJoint_::mjJNT_HINGE);
        let (mut az, mut el) = (90.0f64, -8.0);
        if let (Some(j), Some(s), Some(x)) = (hinge, &mut self.solver, self.moments.first()) {
            s.set(x);
            let a = s.joint_axis(j);
            if a[2].abs() > 0.7 {
                el = -30.0; // a turntable: from above
            } else {
                az = a[1].atan2(a[0]).to_degrees();
                if az <= 0.0 {
                    az += 180.0;
                }
            }
        }
        // the part's size: the balls around its shapes, from its centre of mass
        let (mut size, mut com) = (0.0f64, [0.0; 3]);
        if let (Some(s), Some(x)) = (&mut self.solver, self.moments.first()) {
            s.set(x);
            com = s.free_body(body).com;
            size = s.reach(body, com);
        }
        self.pan = [0.0; 3];
        self.part_view.look_at(com, Some(((3.1 * size).max(0.12), az, el)));
    }

    /// The largest force and moment on the part in the run.
    fn rescale(&mut self) {
        if self.scaled_for == Some(self.part) {
            return;
        }
        self.scaled_for = Some(self.part);
        self.scale = (1e-9, 1e-9);
        let (Some(s), Some(&(body, _))) = (&mut self.solver, self.parts.get(self.part)) else { return };
        for x in self.moments.iter().step_by((self.moments.len() / 150).max(1)) {
            s.set(x);
            let f = s.free_body(body);
            self.scale = (self.scale.0.max(f.max_force()), self.scale.1.max(f.max_moment()));
        }
    }

    fn free_body(&mut self) -> Option<(FreeBody, Moment)> {
        let &(body, _) = self.parts.get(self.part)?;
        let x = self.moments.get(self.view.index())?.clone();
        let s = self.solver.as_mut()?;
        s.set(&x);
        Some((s.free_body(body), x))
    }

    pub fn ui(&mut self, ui: &mut Ui, shared: &mut Shared, deco: &mut dyn FnMut(&mut Ui, Slot)) {
        let mut rerun = false;
        let mut aim = false;
        self.sys.sync(&shared.registry, &mut shared.model);
        if self.sys.plant.as_ref().is_some_and(|p| p.model.nv() == 0) {
            io_guard(ui, shared, &mut self.sys, false, deco);
            return;
        }
        controls_panel(ui, "work_controls", |ui| {
            deco(ui, Slot::Header);
            self.sys.ui(ui, &shared.registry, &mut shared.model);
            self.sys.mechanics_note(ui, &shared.registry, false);
            shared.pick.picture(ui, super::pick::PageUse::Mechanism);
            if self.sys.generation != self.seen_gen {
                self.seen_gen = self.sys.generation;
                if let Some(p) = self.sys.plant.clone() {
                    self.op.sync(&p);
                    self.op.seed_from_builder(&p, &shared.registry, self.sys.sel == SysSel::Builder);
                    self.view.set_plant(&p);
                    self.part_view.set_plant(&p);
                    self.parts = me::parts(&p.model);
                    self.part = self.part.min(self.parts.len().saturating_sub(1));
                    self.solver = Some(Mechanics::new(&p));
                    self.equations = Some(Equations::new(&p));
                    if p.name != self.sys_name {
                        self.sys_name = p.name.clone();
                        self.u0 = vec![0.0; p.nu()];
                        self.part = 0;
                        self.short = matches!(&self.equations, Some(Ok(e)) if e.long_names());
                        if let Some(sd) = p.sysdef {
                            self.duration = sd.sim_time;
                            // a built-in system at rest shows no motion: let it start a little away
                            if self.op.q.iter().chain(&self.op.v).all(|x| *x == 0.0) {
                                match p.joints.iter().rposition(|j| j.hinge) {
                                    // (a rotor that nothing pulls back rests at every angle: a speed)
                                    Some(i) if matches!(&self.equations, Some(Ok(e)) if e.g[i].is_empty() && e.s[i].is_empty()) => self.op.v[i] = 0.5,
                                    Some(i) => self.op.q[i] = 0.5,
                                    None => self.op.v[0] = 0.5,
                                }
                            }
                        }
                    }
                    // MUJOCO_LAB_MECH_PART=<n> cuts part n free (testing)
                    if let Some(n) = std::env::var("MUJOCO_LAB_MECH_PART").ok().and_then(|v| v.parse::<usize>().ok()) {
                        self.part = n.min(self.parts.len().saturating_sub(1));
                    }
                    self.write_equations();
                    aim = true;
                }
                rerun = true;
            }
            ui.separator();
            ui.heading("Free-body diagram of");
            for (i, (_, name)) in self.parts.iter().enumerate() {
                if ui.radio(self.part == i, name).clicked() {
                    self.part = i;
                    aim = true;
                }
            }
            ui.add_space(2.0);
            ui.checkbox(&mut self.motion, "Show m·a (dashed)")
                .on_hover_text("The mass times the acceleration of the centre of mass G: the sum of all the forces");
            ui.checkbox(&mut self.others, "Show the other parts faintly");
            ui.separator();
            rerun |= self.op.ui(ui, "mech", "Start of the run");
            if !self.u0.is_empty() {
                ui.add_space(4.0);
                ui.heading("Inputs (constant)");
                egui::Grid::new("mech_u0").num_columns(2).show(ui, |ui| {
                    let p = self.sys.plant.clone();
                    for (i, u) in self.u0.iter_mut().enumerate() {
                        ui.label(p.as_ref().and_then(|p| p.inputs.get(i).cloned()).unwrap_or_default());
                        rerun |= ui.add(egui::DragValue::new(u).speed(0.01).max_decimals(4)).changed();
                        ui.end_row();
                    }
                });
            }
            egui::Grid::new("mech_run").num_columns(2).show(ui, |ui| {
                rerun |= num_row(ui, "Duration", &mut self.duration, 0.1, 0.1..=120.0, " s");
            });
            ui.add_space(6.0);
            rerun |= big_button(ui, "▶ Run") || super::common::take_run_key(ui);
        });
        if rerun {
            self.compute(shared);
        }
        if aim {
            if let Some(p) = self.sys.plant.clone() {
                self.aim(&p);
            }
        }
        self.rescale();

        egui::CentralPanel::default().show(ui, |ui| {
            self.view.advance_now();
            let now = self.free_body();
            let id = "mech";
            {
                let (view, part_view) = (&mut self.view, &mut self.part_view);
                let (pan, scale, motion, others) = (&mut self.pan, self.scale, self.motion, self.others);
                top_split(ui, id, 0.52, |ui, h| view.ui(ui, h, true), |ui| {
                    let h = ui.available_height() - 4.0;
                    let Some((f, x)) = &now else { return };
                    part_view.set_only(Some(OnlyPart { body: f.body as i32, others: if others { 0.18 } else { 0.0 } }));
                    part_view.show_qpos(&x.q);
                    part_view.show_time(x.t);
                    let at: [f64; 3] = std::array::from_fn(|k| f.com[k] + pan[k]);
                    part_view.look_at(at, None);
                    part_view.ui(ui, h, false);
                    if let Some(t) = part_view.target() {
                        *pan = std::array::from_fn(|k| t[k] - f.com[k]);
                    }
                    if part_view.take_reset() {
                        aim = true;
                    }
                    if let Some(c) = part_view.projection() {
                        draw(ui, part_view.rect(), &c, f, scale, motion);
                    }
                });
            }
            if self.still && now.as_ref().is_some_and(|(f, _)| f.loads.iter().any(|l| l.always())) {
                ui.label(RichText::new("Nothing moves in this run: a damper gives no force then, and a spring only if it is stretched or \
                                        compressed. To see them work, set a start position or speed under Start of the run.").small().color(pal().warn));
            }
            if let Some(td) = self.diverged_at {
                ui.label(RichText::new(core::diverged_text(td)).small().color(pal().bad));
            }
            if let Some(s) = &self.track_end {
                ui.label(RichText::new(s).small().color(pal().warn));
            }
            let h = ui.available_height();
            let mut to_linear = false;
            let mut rewrite = false;
            let (equations, items, sys, short, status) = (&self.equations, &self.items, &mut self.sys, &mut self.short, &mut shared.status);
            side_split(ui, "mech/below", 0.5, h, |ui, w| {
                pane(ui, "mech_table", w, h, |ui| {
                    if let Some((f, x)) = &now {
                        tables(ui, f, x.t, self.scale);
                    }
                });
            }, |ui, w| {
                pane(ui, "mech_equations", w, h, |ui| {
                    if let Some(Ok(e)) = equations {
                        ui.horizontal_wrapped(|ui| {
                            ui.label(RichText::new("Equations of motion").size(15.0).strong().color(pal().heading));
                            if ui.button("📋 LaTeX").on_hover_text("Copy the equations and matrices as LaTeX").clicked() {
                                ui.ctx().copy_text(e.latex(*short));
                                *status = "The equations are on the clipboard as LaTeX".into();
                            }
                            if ui.button("📋 Julia").on_hover_text("Copy the equations as Julia functions M(q), h(q, v), g(q) … and qdd(q, v, u)").clicked() {
                                ui.ctx().copy_text(e.julia(sys.plant.as_ref().map_or("the model", |p| &p.name)));
                                *status = "The equations are on the clipboard as Julia functions".into();
                            }
                            rewrite = ui.checkbox(short, "Short names q₁, u₁").changed();
                            to_linear = ui.link("∂ Linearise").on_hover_text("Analysis ▸ ∂ Linearisation (Ctrl+3)").clicked();
                        });
                    } else {
                        ui.label(RichText::new("Equations of motion").size(15.0).strong().color(pal().heading));
                    }
                    show_info(ui, items, "mech_eq");
                    if let (Some((_, x)), Some(p)) = (&now, sys.plant.clone()) {
                        if let Some(s) = &mut self.solver {
                            s.set(x);
                            show_info(ui, &values(s, &p, x), "mech_values");
                        }
                    }
                    // the hand derivation with letters
                    if sys.plant.as_ref().is_some_and(|p| p.theory.is_some()) {
                        ui.separator();
                        sys.math_ui(ui);
                    }
                });
            });
            if to_linear {
                GOTO_LINEAR.store(true, std::sync::atomic::Ordering::Relaxed);
            }
            if rewrite || aim {
                if let Some(p) = self.sys.plant.clone() {
                    if rewrite { self.write_equations() }
                    if aim { self.aim(&p) }
                }
            }
        });
    }

    /// The text of the equations.
    fn write_equations(&mut self) {
        self.items = match &self.equations {
            Some(Ok(e)) => equation_items(e, self.short),
            Some(Err(s)) => vec![Item::Warn(s.clone())],
            None => vec![],
        };
    }
}

/// A scrolling pane of the lower half.
fn pane(ui: &mut Ui, id: &str, w: f32, h: f32, add: impl FnOnce(&mut Ui)) {
    ui.spacing_mut().scroll = egui::style::ScrollStyle::solid();
    egui::ScrollArea::both().id_salt(id).auto_shrink(false).max_height(h).show(ui, |ui| {
        ui.set_max_width((w - 22.0).max(120.0));
        add(ui);
    });
}

/// How many terms the page writes out.
const MAX_TERMS: usize = 160;

fn equation_items(e: &Equations, short: bool) -> Vec<Item> {
    let mut it = vec![];
    let n = e.joints.len();
    let names = e.names(short);
    if short {
        let list = |s: &[String], v: &[String], unit: &dyn Fn(usize) -> &'static str| s.iter().zip(v).enumerate()
            .map(|(i, (s, v))| format!("${s}$ = {v}{}", unit(i))).collect::<Vec<_>>().join(",  ");
        it.push(Item::Note(list(&names.q, &e.joints, &|i| if e.hinge[i] { " [rad]" } else { " [m]" })));
        if !e.inputs.is_empty() {
            it.push(Item::Note(list(&names.u, &e.inputs, &|_| "")));
        }
    }
    let long = e.terms() > MAX_TERMS;
    if long {
        it.push(Item::Warn(format!("The equations have {} terms, too many to read here. 📋 LaTeX and 📋 Julia copy them all.", e.terms())));
    } else {
        for (i, s) in e.equations_tex(short).into_iter().enumerate() {
            it.push(Item::Note(format!("Joint {} [{}]", e.joints[i], if e.hinge[i] { "N m" } else { "N" })));
            it.push(Item::Tex(s));
        }
    }
    it.push(Item::H("Matrix form".into()));
    it.push(Item::Tex(e.form_tex()));
    if !long {
        for (what, s) in e.matrices_tex(short) {
            it.push(Item::Note(what.into()));
            it.push(Item::Tex(s));
        }
    }
    for (i, l) in e.lag.iter().enumerate() {
        use me::InputLag::*;
        let a = &names.u[i];
        let u = &e.inputs[i];
        match l {
            None => {}
            Filter(t) => it.push(Item::Note(format!("The input {u} acts through a first-order lag: ${}\\,\\dot{{a}} = u - a$, and ${a}$ is that $a$.", tex::num(*t)))),
            Integrator => it.push(Item::Note(format!("The input {u} is integrated: $\\dot{{a}} = u$, and ${a}$ is that $a$."))),
            Other => it.push(Item::Note(format!("${a}$ is the activation of {u}; its own equation is not shown."))),
        }
    }
    if e.actuator_feedback && e.forces_ok {
        it.push(Item::Note("The damping and spring terms include the actuators' own feedback, such as a motor's back-EMF.".into()));
    }
    if !e.forces_ok {
        it.push(Item::Warn("$Q_i$ are the forces of the springs, dampers and actuators. In this model they are no simple function of the \
                            joints (a spring between two points of turning parts, for example), so they stay as a symbol.".into()));
    }
    if e.closed {
        it.push(Item::Warn("The mechanism has a closed loop. $\\mathbf{J}^{T}\\lambda$ are the forces of the pins that close it; its joints \
                            are not independent.".into()));
    }
    if e.limited {
        it.push(Item::Note("The force limits of the motors are not in the equations: they hold while no motor is at its limit.".into()));
    }
    if e.touch {
        it.push(Item::Note("The equations hold while no parts touch each other or the ground.".into()));
    }
    it.push(Item::Note(format!("Read from MuJoCo without a small-angle approximation. Largest difference from MuJoCo at 60 random \
                                states: {} of the largest value. Positions count from the model's reference position{}.",
                               if e.error < 1e-15 { "below 10⁻¹⁵".to_string() } else { core::fmt(e.error) }, if n > 1 { "s" } else { "" })));
    it
}

/// The matrices at the moment shown, for every model (also those without formulas).
fn values(s: &mut Mechanics, p: &Plant, x: &Moment) -> Vec<Item> {
    let nv = p.model.nv();
    if nv == 0 || nv > me::MAX_MATRIX {
        return vec![];
    }
    let (m, h) = s.matrices();
    let row = |v: &[f64]| crate::linalg::Mat::from_column_slice(v.len(), 1, v);
    vec![
        Item::H(format!("At t = {:.3} s", x.t)),
        Item::Tex(format!("\\mathbf{{M}} = {},\\quad \\mathbf{{h}}+\\mathbf{{g}} = {}", tex::matrix(&m), tex::matrix(&row(&h)))),
    ]
}

fn colour(k: LoadKind) -> Color32 {
    let p = pal();
    match k {
        LoadKind::Weight => p.mj,
        LoadKind::Reaction | LoadKind::Pin => p.force,
        LoadKind::Input => p.u,
        LoadKind::Spring => p.spring,
        LoadKind::Damper => p.runs[2],
        LoadKind::Friction | LoadKind::Limit => p.warn,
        LoadKind::Contact => p.ok,
        LoadKind::Other => p.muted,
    }
}

/// Numbers of one table with the same number of decimals, so they do not jump during the replay.
fn digits(max: f64) -> usize {
    (3 - max.max(1e-9).log10().floor() as i32).clamp(0, 4) as usize
}

/// Small loads in thousandths: (factor, prefix of the unit).
fn prefix(max: f64) -> (f64, &'static str) {
    if max > 0.0 && max < 0.01 { (1e3, "m") } else { (1.0, "") }
}

fn number(x: f64, d: usize) -> String {
    let s = format!("{x:.d$}");
    // no "-0.000"
    if s.trim_start_matches('-').chars().all(|c| c == '0' || c == '.') { s.trim_start_matches('-').to_string() } else { s.replace('-', "−") }
}

/// One line of a table of loads: what it is, its symbol, its three components.
struct Row {
    what: String,
    sym: String,
    v: [f64; 3],
    color: Option<Color32>,
}

/// The loads with their components in `unit` (N or N m), the numbers right-aligned; `max` is the
/// largest of them. The descriptions give way when the column is narrow.
fn load_table(ui: &mut Ui, id: &str, name: &str, unit: &str, rows: &[Row], max: f64) {
    let (k, pre) = prefix(max);
    let d = digits(k * max);
    let numbers: Vec<[String; 4]> = rows.iter().map(|r| [number(k * r.v[0], d), number(k * r.v[1], d), number(k * r.v[2], d), number(k * me::norm(r.v), d)]).collect();
    let unit = format!("{name} [{pre}{unit}]");
    // as wide as the largest load of the run with its sign, so that the columns stay in place
    let wide = numbers.iter().flatten().map(|s| s.chars().count()).max().unwrap_or(0).max(number(-k * max, d).chars().count());
    let mono = |ui: &mut Ui, s: &str, strong: bool| {
        let t = RichText::new(format!("{s:>wide$}")).monospace().size(13.0);
        ui.add(egui::Label::new(if strong { t.strong() } else { t }).extend());
    };
    let width = |ui: &Ui, s: &str, f: egui::FontId| ui.painter().layout_no_wrap(s.to_string(), f, Color32::WHITE).size().x;
    let hidden = ui.painter_at(Rect::NOTHING);
    let syms = rows.iter().map(|r| tex::paint_at(ui, &hidden, &r.sym, 14.0, Pos2::ZERO, Align2::LEFT_CENTER, Color32::WHITE).width()).fold(0.0f32, f32::max);
    let room = ui.available_width() - syms - 4.0 * width(ui, &"0".repeat(wide), egui::FontId::monospace(13.0)) - 5.0 * 8.0 - 6.0;
    let font = egui::FontId::proportional(13.0);
    egui::Grid::new(id).striped(true).num_columns(6).spacing([8.0, 2.0]).show(ui, |ui| {
        ui.add(egui::Label::new(RichText::new(unit).strong().size(13.0)).extend());
        ui.label("");
        for h in ["x", "y", "z", "size"] {
            mono(ui, h, true);
        }
        ui.end_row();
        for (r, n) in rows.iter().zip(&numbers) {
            let sum = r.sym.starts_with("\\Sigma");
            let mut what = r.what.clone();
            while width(ui, &what, font.clone()) > room.max(70.0) {
                what = format!("{}…", what.trim_end_matches('…').chars().rev().skip(1).collect::<String>().chars().rev().collect::<String>().trim_end());
            }
            let t = RichText::new(&what).size(13.0);
            let l = ui.add(egui::Label::new(if sum { t.strong() } else { t }).extend());
            if what != r.what {
                l.on_hover_text(&r.what);
            }
            tex::rich_line(ui, &format!("${}$", r.sym), 14.0, r.color.unwrap_or(ui.visuals().text_color()), false);
            for s in n {
                mono(ui, s, sum);
            }
            ui.end_row();
        }
    });
}

/// The forces, the moments about G, and the check of both sums.
/// `scale` is the largest force and moment of the run (it sets the decimals).
fn tables(ui: &mut Ui, f: &FreeBody, t: f64, scale: (f64, f64)) {
    show_info(ui, &[Item::H(format!("Forces on {} at t = {t:.3} s", f.name)),
                    Item::Note(format!("Mass {} kg. x, y, z are the world's axes, z is up.", core::fmt(f.mass)))], "mech_f");
    // a spring or damper that gives nothing now is still listed, with the reason
    let what = |l: &me::Load| match l.idle(if l.turns { scale.1 } else { scale.0 }) {
        Some(why) => format!("{} ({why})", l.what),
        None => l.what.clone(),
    };
    let mut rows: Vec<Row> = f.loads.iter().filter(|l| me::norm(l.force) > 0.0 || l.kind == LoadKind::Reaction || (l.always() && !l.turns))
        .map(|l| Row { what: what(l), sym: l.f_sym.clone(), v: l.force, color: Some(colour(l.kind)) }).collect();
    rows.push(Row { what: "sum of the forces".into(), sym: "\\Sigma F".into(), v: f.sum_f, color: None });
    rows.push(Row { what: "mass × acceleration of G".into(), sym: "m\\,a".into(), v: f.ma(), color: Some(pal().heading) });
    load_table(ui, "mech_ft", "Force", "N", &rows, f.max_force().max(scale.0));
    let (ef, em) = f.errors();
    let fine = ef <= 1e-5 * f.max_force().max(1e-9);
    show_info(ui, &[if fine { Item::Good("✔ ΣF = m a".into()) } else { Item::Warn(format!("ΣF differs from m a by {} N", core::fmt(ef))) }], "mech_fs");

    // each load's moment about G: its couple and its force times the arm
    let about = |l: &me::Load| -> [f64; 3] {
        let r: [f64; 3] = std::array::from_fn(|k| l.at[k] - f.com[k]);
        let c = [r[1] * l.force[2] - r[2] * l.force[1], r[2] * l.force[0] - r[0] * l.force[2], r[0] * l.force[1] - r[1] * l.force[0]];
        std::array::from_fn(|k| l.moment[k] + c[k])
    };
    let big = f.loads.iter().map(|l| me::norm(about(l))).fold(me::norm(f.dh), f64::max);
    let mut rows: Vec<Row> = f.loads.iter().filter(|l| me::norm(about(l)) > 1e-6 * big.max(1e-6) || (l.always() && l.turns)).map(|l| {
        let neg = l.f_sym.starts_with('-');
        let arm = if neg { format!("r \\times ({})", l.f_sym) } else { format!("r \\times {}", l.f_sym) };
        let sym = if me::norm(l.force) == 0.0 { l.m_sym.clone() } else if me::norm(l.moment) == 0.0 { arm } else { format!("{} + {arm}", l.m_sym) };
        Row { what: what(l), sym, v: about(l), color: Some(colour(l.kind)) }
    }).collect();
    let title = Item::H("Moments about the centre of mass G".into());
    if rows.is_empty() && me::norm(f.dh) < 1e-9 {
        show_info(ui, &[title, Item::P("None: every force goes through G.".into())], "mech_m");
        return;
    }
    show_info(ui, &[title], "mech_m");
    rows.push(Row { what: "sum of the moments".into(), sym: "\\Sigma M_{G}".into(), v: f.sum_m, color: None });
    rows.push(Row { what: "change of the spin".into(), sym: "I\\alpha + \\omega \\times I\\omega".into(), v: f.dh, color: Some(pal().heading) });
    load_table(ui, "mech_mt", "Moment", "N m", &rows, big.max(scale.1));
    let fine = em <= 1e-5 * big.max(f.max_force() * 1e-3).max(1e-9);
    show_info(ui, &[if fine { Item::Good("✔ ΣM = I α + ω × I ω".into()) } else { Item::Warn(format!("ΣM differs by {} N m", core::fmt(em))) }], "mech_ms");
}

/// An arrow from `a` to `b` on the screen.
fn arrow(p: &egui::Painter, a: Pos2, b: Pos2, c: Color32, dashed: bool, thick: f32) {
    let d = b - a;
    let l = d.length();
    if l < 2.0 {
        // straight at the viewer (a dot) or away
        p.circle(a, 4.0, pal().canvas, Stroke::new(2.0, c));
        p.circle_filled(a, 1.6, c);
        return;
    }
    let e = d / l;
    let head = 11.0f32.min(0.6 * l);
    let neck = b - e * head * 0.8;
    let s = Stroke::new(thick, c);
    if dashed {
        p.extend(Shape::dashed_line(&[a, neck], s, 7.0, 5.0));
    } else {
        p.line_segment([a, neck], s);
    }
    let n = vec2(-e.y, e.x) * head * 0.42;
    let q = b - e * head;
    p.add(Shape::convex_polygon(vec![b, q + n, q - n], c, Stroke::NONE));
}

/// The arrows, the centre of mass and the axes over the picture of the part.
fn draw(ui: &Ui, rect: Rect, cam: &Projection, f: &FreeBody, scale: (f64, f64), motion: bool) {
    let p = ui.painter_at(rect);
    let height = cam.height();
    let mut taken: Vec<Rect> = vec![];
    let mut lines: Vec<(Pos2, Pos2)> = vec![];
    let mut drawn: Vec<(Pos2, egui::Vec2, bool)> = vec![];
    let mut labels: Vec<(String, Pos2, egui::Vec2, Color32)> = vec![];
    // the longest force of the run is a third of the picture; the shortest arrow, 26 points
    let longest = 0.33 * height;
    let least = 26.0 / (0.33 * rect.height() as f64).max(26.0);
    let g = cam.at(f.com);
    let mut force = |sym: &str, at: [f64; 3], v: [f64; 3], c: Color32, own: bool, dashed: bool| {
        let size = me::norm(v);
        let Some(share) = me::arrow_share(size, scale.0, own, least) else { return };
        if share == 0.0 {
            // no arrow, but the spring or damper is named where it acts
            if let Some(a) = cam.at(at) {
                labels.push((format!("{sym}\\text{{: 0}}\\,\\text{{N}}"), a, vec2(0.7, 0.7), c));
            }
            return;
        }
        let end: [f64; 3] = std::array::from_fn(|k| at[k] + v[k] / size * longest * share);
        let (Some(mut a), Some(mut b)) = (cam.at(at), cam.at(end)) else { return };
        let d = b - a;
        let out = if d.length() > 1.0 { d.normalized() } else { vec2(1.0, 0.0) };
        // a spring or damper beside a force along the same line: next to it, not under it
        let same = drawn.iter().filter(|(p, e, o)| (own || *o) && p.distance(a) < 4.0 && e.dot(out) > 0.97).count();
        drawn.push((a, out, own));
        let side = vec2(-out.y, out.x) * 9.0 * same as f32;
        (a, b) = (a + side, b + side);
        // (thin where the arrow is longer than the scale says)
        arrow(&p, a, b, c, dashed, if share > size / scale.0 * 1.001 { 1.6 } else { 2.6 });
        lines.push((a, b));
        labels.push((format!("{sym}\\text{{: }}{}\\,\\text{{N}}", tex::num(size)), b, out, c));
    };
    for l in f.loads.iter().filter(|l| !(l.always() && l.turns)) {
        force(&l.f_sym, l.at, l.force, colour(l.kind), l.always(), false);
    }
    if motion {
        force("m\\,a", f.com, f.ma(), pal().heading, false, true);
    }
    // moments: three quarters of a circle round the axis, by the right-hand rule
    let shown = |l: &&me::Load| me::norm(l.moment) > 0.01 * scale.1 || (l.always() && l.turns);
    for (k, l) in f.loads.iter().filter(shown).enumerate() {
        let size = me::norm(l.moment);
        if l.idle(scale.1).is_some() {
            if let Some(a) = cam.at(l.at) {
                labels.push((format!("{}\\text{{: 0}}\\,\\text{{N m}}", l.m_sym), a, vec2(0.7, 0.7), colour(l.kind)));
            }
            continue;
        }
        let e = l.moment.map(|x| x / size);
        let h = if (0..3).map(|k| e[k] * cam.up[k]).sum::<f64>().abs() < 0.9 { cam.up } else { cam.right };
        let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        let u = cross(h, e);
        let n = me::norm(u);
        let u = u.map(|x| x / n);
        let v = cross(e, u);
        let r = height * (0.055 + 0.018 * k as f64) * (0.6 + 0.4 * (size / scale.1).min(1.0));
        let pts: Vec<Pos2> = (0..=36).filter_map(|i| {
            let (s, c) = (i as f64 / 36.0 * 1.5 * std::f64::consts::PI).sin_cos();
            cam.at(std::array::from_fn(|k| l.at[k] + r * (c * u[k] + s * v[k])))
        }).collect();
        if pts.len() < 37 {
            continue;
        }
        let c = colour(l.kind);
        p.add(Shape::line(pts[..35].to_vec(), Stroke::new(2.2, c)));
        let (tip, before) = (pts[36], pts[33]);
        let d = tip - before;
        if d.length() > 0.5 {
            let e = d.normalized();
            let n = vec2(-e.y, e.x) * 4.6;
            p.add(Shape::convex_polygon(vec![tip, tip - e * 10.0 + n, tip - e * 10.0 - n], c, Stroke::NONE));
        }
        let far = pts.iter().copied().max_by(|a, b| a.x.total_cmp(&b.x)).unwrap();
        labels.push((format!("{}\\text{{: }}{}\\,\\text{{N m}}", l.m_sym, tex::num(size)), far, vec2(1.0, 0.0), c));
    }
    if let Some(g) = g {
        let c = pal().ink;
        p.circle(g, 5.0, pal().canvas, Stroke::new(1.6, c));
        p.line_segment([g - vec2(5.0, 0.0), g + vec2(5.0, 0.0)], Stroke::new(1.2, c));
        p.line_segment([g - vec2(0.0, 5.0), g + vec2(0.0, 5.0)], Stroke::new(1.2, c));
        labels.push(("G".into(), g, vec2(-0.7, -0.7), c));
        taken.push(Rect::from_center_size(g, vec2(12.0, 12.0)));
    }
    // the world's axes, bottom left
    let o = rect.left_bottom() + vec2(34.0, -30.0);
    for (k, name) in ["x", "y", "z"].into_iter().enumerate() {
        let d = vec2(cam.right[k] as f32, -cam.up[k] as f32) * 22.0;
        if d.length() < 12.0 {
            continue; // it points at the viewer or away
        }
        p.arrow(o, d, Stroke::new(1.4, pal().muted));
        p.text(o + d * 1.35, Align2::CENTER_CENTER, name, egui::FontId::proportional(12.0), pal().muted);
    }
    // the labels near the tips, where they cover no arrow and no other label
    for (a, b) in lines {
        let n = ((b - a).length() / 8.0).ceil() as usize;
        taken.extend((0..=n).map(|i| Rect::from_center_size(a + (b - a) * (i as f32 / n.max(1) as f32), vec2(7.0, 7.0))));
    }
    let hidden = ui.painter_at(Rect::NOTHING);
    let inside = rect.shrink(3.0);
    for (s, tip, out, c) in labels {
        let size = tex::paint_at(ui, &hidden, &s, 14.0, tip, Align2::CENTER_CENTER, c).size();
        // round the tip, in the arrow's direction first, then further away
        let turn = |a: f32| vec2(out.x * a.cos() - out.y * a.sin(), out.x * a.sin() + out.y * a.cos());
        let mut best: Option<Rect> = None;
        'search: for ring in 0..7 {
            for k in [0, 1, -1, 2, -2, 3, -3, 4] {
                let e = turn(k as f32 * std::f32::consts::FRAC_PI_4);
                let far = 8.0 + 16.0 * ring as f32;
                // the label's box touches the ring from outside
                let q = tip + e * far + vec2(e.x * size.x / 2.0, e.y * size.y / 2.0);
                let r = Rect::from_center_size(q, size + vec2(4.0, 2.0));
                if inside.contains_rect(r) && !taken.iter().any(|t| t.intersects(r)) {
                    best = Some(r);
                    if ring > 1 {
                        p.line_segment([tip, tip + e * far], Stroke::new(0.8, c.gamma_multiply(0.7)));
                    }
                    break 'search;
                }
            }
        }
        let r = best.unwrap_or_else(|| {
            // no free place: beside the tip, all of it in the picture
            let half = size / 2.0 + vec2(2.0, 1.0);
            Rect::from_center_size((tip + out * 20.0).clamp(inside.min + half, (inside.max - half).max(inside.min + half)), size)
        });
        p.rect_filled(r, 3.0, pal().overlay);
        tex::paint_at(ui, &p, &s, 14.0, r.center(), Align2::CENTER_CENTER, c);
        taken.push(r);
    }
}
