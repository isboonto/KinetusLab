//! What the Analysis window analyses, chosen once for all its pages (user, 2026-12-28): the whole
//! KinetusLab diagram or the plant only, and from which input to which output. The strip under the page
//! tabs shows the choice and changes it; before, Response, Linearisation and Frequency response each
//! kept a switch and signals of their own.
//!
//! * Whole diagram: source blocks → signals on the Scopes, several of each (MIMO).
//! * Plant only: one actuator → one output of the mechanism.
//!
//! The choices are kept by name while the diagram is edited. KinetusLab's canvas menu chooses them too
//! (*Use as analysis input / output*), also a signal that is not on a Scope ([`Pick::use_outputs`]).

use std::collections::HashMap;
use std::sync::Arc;

use eframe::egui::{self, RichText, Ui};

use super::common::{clip_chars, IoSelect, Registry, SharedModel, SysSel};
use super::diagram_pic::{Choice, Picture};
use super::theme::pal;
use crate::scape::{Diagram, PortRef};

/// What the pages analyse.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Scope {
    /// the KinetusLab diagram with its controller blocks (closed loop)
    Diagram,
    /// the plant only: actuator inputs → sensor outputs
    Plant,
}

/// What a page does with the choice.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum PageUse {
    /// Response, Frequency response, Linearisation: all of it
    All,
    /// Mechanics: the mechanism alone, all its forces
    Mechanism,
    /// Control (Julia): the plant alone, driven by the Julia controller
    Controller,
}

/// The KinetusLab diagram as the pages see it: flat, with its possible inputs and outputs.
pub struct DiagramIo {
    pub name: String,
    pub flat: Diagram,
    /// the diagram as it is on the canvas, and where each block of `flat` is in it (block ids from the top)
    pub model: Diagram,
    pub origin: HashMap<u32, Vec<u32>>,
    /// (block id in `flat`, name) of each source block
    pub inputs: Vec<(u32, String)>,
    /// (name shown, name in the flat diagram, unit, a reference signal) of each Scope signal
    pub outputs: Vec<(String, String, String, bool)>,
    /// the port of `flat` each of `outputs` comes from
    pub out_ports: Vec<PortRef>,
    /// the outputs (names shown) that are on no Scope of the model: chosen on the canvas
    pub unscoped: Vec<String>,
    pub stop_time: f64,
}

/// A signal chosen on the canvas that is on no Scope: where it is, its block's name and the model's.
struct Probe {
    path: Vec<u32>,
    port: PortRef,
    block: String,
    model: String,
}

pub struct Pick {
    /// the user's choice; [`Pick::whole`] says what holds for the system shown
    pub scope: Scope,
    /// the version of the KinetusLab diagram `diagram` comes from
    seen: u64,
    /// counts the changes of `diagram`: the pages set up again when it is another one
    pub version: u64,
    /// counts every edit, a moved block too: the picture is drawn again
    drawn: u64,
    /// signals on no Scope that were chosen on the canvas
    probes: Vec<Probe>,
    pub diagram: Option<Arc<DiagramIo>>,
    /// the source blocks chosen (names)
    pub ins: Vec<String>,
    /// the Scope signals chosen (names shown)
    pub outs: Vec<String>,
    /// the plant's input and output
    pub plant: IoSelect,
    builder: bool,
    /// the picture of the choice on the diagram, drawn again when the choice changes
    picture: Option<Picture>,
    /// the Response page draws KinetusLab's last ▶ Run behind its curve
    pub show_run: bool,
}

/// MUJOCO_LAB_RESPONSE_INPUTS=all ticks every input and output (screenshots)
fn all_hook() -> bool {
    std::env::var("MUJOCO_LAB_RESPONSE_INPUTS").is_ok_and(|v| v == "all")
}

impl Default for Pick {
    fn default() -> Self {
        // MUJOCO_LAB_ANALYSE=plant starts with Plant only (screenshots)
        let scope = if std::env::var("MUJOCO_LAB_ANALYSE").is_ok_and(|v| v == "plant") { Scope::Plant } else { Scope::Diagram };
        Pick { scope, seen: u64::MAX, version: 0, drawn: 0, probes: vec![], diagram: None, ins: vec![], outs: vec![], plant: IoSelect::default(), builder: false,
               picture: None, show_run: true }
    }
}

impl Pick {
    /// Keep up with the KinetusLab diagram and the plant (every frame, before the pages).
    pub fn follow(&mut self, reg: &Registry, model: &SharedModel) {
        self.builder = model.sel == SysSel::Builder;
        if let Some(p) = &model.plant {
            self.plant.sync(p);
        }
        if self.builder && reg.live_diagram_version != self.seen {
            self.load(reg);
        }
    }

    /// Take over the KinetusLab diagram.
    fn load(&mut self, reg: &Registry) {
        self.seen = reg.live_diagram_version;
        self.drawn += 1;
        let before = self.diagram.take();
        self.diagram = reg.live_diagram.as_ref().zip(reg.live.as_ref()).map(|(d, (name, _))| {
            // a chosen signal stays while its block is there (another model may have a block with its number)
            let mut unscoped = vec![];
            self.probes.retain(|p| {
                let at = d.at_path(&p.path).filter(|a| a.port(&p.port).is_some());
                let same = at.and_then(|a| a.block(p.port.block)).is_some_and(|b| b.name == p.block || p.model == *name);
                match d.analysis_signal(&p.path, &p.port).filter(|_| same) {
                    Some((n, on_scope)) => {
                        if !on_scope {
                            unscoped.push(n);
                        }
                        true
                    }
                    None => false,
                }
            });
            let model = d.clone();
            let d = &d.with_probes(&self.probes.iter().map(|p| (p.path.clone(), p.port.clone())).collect::<Vec<_>>());
            let flat = d.flat();
            let origin = d.flatten().1;
            let (_, names) = d.flat_names();
            let signals = flat.scope_signals();
            let out_ports = signals.iter().map(|s| s.1.clone()).collect();
            let outputs = signals.into_iter().map(|(n, r)| {
                let unit = flat.port(&r).map(|p| p.unit).unwrap_or("").to_string();
                (names.get(&n).cloned().unwrap_or_else(|| n.clone()), n, unit, flat.is_reference(&r))
            }).collect();
            Arc::new(DiagramIo { name: name.clone(), inputs: flat.test_inputs(), outputs, out_ports, unscoped, stop_time: d.stop_time, flat, model, origin })
        });
        // positions, routes and plot styles change no result: the pages keep theirs
        let norm = super::tab_scape::normalized;
        let same = before.zip(self.diagram.as_ref()).is_some_and(|(a, b)| a.name == b.name && a.inputs == b.inputs && a.outputs == b.outputs
            && a.stop_time == b.stop_time && norm(&a.flat) == norm(&b.flat));
        self.version += !same as u64;
        let Some(d) = &self.diagram else { return };
        self.ins.retain(|i| d.inputs.iter().any(|x| x.1 == *i));
        self.outs.retain(|o| d.outputs.iter().any(|x| x.0 == *o));
        if all_hook() {
            self.ins = d.inputs.iter().map(|i| i.1.clone()).collect();
            self.outs = d.outputs.iter().filter(|o| !o.3).map(|o| o.0.clone()).collect();
        }
        if self.ins.is_empty() {
            self.ins.extend(d.inputs.first().map(|i| i.1.clone()));
        }
        if self.outs.is_empty() {
            // the first signal that is not a reference (a reference to itself is 1)
            self.outs.extend(d.outputs.iter().find(|o| !o.3).or(d.outputs.first()).map(|o| o.0.clone()));
        }
    }

    /// The canvas menu's *Use as analysis input*: the source block `id` of the diagram at `path`. Returns the
    /// status line.
    pub fn use_input(&mut self, reg: &Registry, path: &[u32], id: u32) -> String {
        let name = reg.live_diagram.as_ref().and_then(|d| d.analysis_input(path, id));
        if reg.live_diagram_version != self.seen {
            self.load(reg);
        }
        let Some(n) = name.filter(|n| self.diagram.as_ref().is_some_and(|d| d.inputs.iter().any(|i| i.1 == *n))) else {
            return "Not used as the analysis input: only a source block (Constant, Step, Sine …) can be one".into();
        };
        self.ins = vec![n];
        // only the whole diagram has source blocks as inputs
        self.scope = Scope::Diagram;
        self.chosen_text()
    }

    /// The canvas menu's *Use as analysis output*: these outputs of the diagram at `path`; one that is on no
    /// Scope is measured all the same. Returns the status line.
    pub fn use_outputs(&mut self, reg: &Registry, path: &[u32], ports: &[PortRef]) -> String {
        let (Some(d), Some((model, _))) = (&reg.live_diagram, &reg.live) else { return "No model yet".into() };
        let (mut names, mut new) = (vec![], false);
        for r in ports {
            let Some((n, on_scope)) = d.analysis_signal(path, r) else { continue };
            if !on_scope && !self.probes.iter().any(|p| p.path == path && p.port == *r) {
                let block = d.at_path(path).and_then(|a| a.block(r.block)).map(|b| b.name.clone()).unwrap_or_default();
                self.probes.push(Probe { path: path.to_vec(), port: r.clone(), block, model: model.clone() });
                new = true;
            }
            if !names.contains(&n) {
                names.push(n);
            }
        }
        if names.is_empty() {
            return "Not used as the analysis output: nothing drives this signal".into();
        }
        // the plant alone measures it too: keep to the plant
        if self.builder && self.scope == Scope::Plant {
            if let Some(k) = self.plant.find_out(&names[0]) {
                self.plant.choose(self.plant.i_in, k);
                return self.chosen_text();
            }
        }
        self.scope = Scope::Diagram;
        self.outs = names;
        if new || reg.live_diagram_version != self.seen {
            self.load(reg);
        }
        self.chosen_text()
    }

    /// "Ref → Cart.x, whole diagram": what the pages analyse now (None: nothing to analyse).
    pub fn now(&self) -> Option<String> {
        if self.scope == Scope::Diagram && self.diagram.as_ref().is_some_and(|d| !d.inputs.is_empty() && !d.outputs.is_empty()) {
            return Some(format!("{} → {}, whole diagram", self.ins.join(", "), self.outs.join(", ")));
        }
        let (i, o) = self.plant.names();
        Some(format!("{} → {}, plant only", i.get(self.plant.i_in)?, o.get(self.plant.i_out)?))
    }

    fn chosen_text(&self) -> String {
        match self.now() {
            Some(t) => format!("Analysis: {t}  ·  📈 Analyse ▾ beside ▶ Run shows it"),
            None => "Analysis: the diagram needs a source block as the input and a signal as the output".into(),
        }
    }

    /// The whole diagram can be analysed: the KinetusLab diagram is shown, with a source block and a
    /// signal on a Scope.
    pub fn whole_possible(&self) -> bool {
        self.builder && self.diagram.as_ref().is_some_and(|d| !d.inputs.is_empty() && !d.outputs.is_empty())
    }

    /// The pages analyse the whole diagram (else the plant only).
    pub fn whole(&self) -> bool {
        self.scope == Scope::Diagram && self.whole_possible()
    }

    /// Why the whole diagram cannot be analysed, and what to do.
    pub fn why_not_whole(&self) -> &'static str {
        if !self.builder {
            "This system is a plant without a controller. For a whole diagram, build or open one in KinetusLab."
        } else {
            "The diagram needs a source block (Step, Constant, Sine…) as the input, and a signal on a \
             Scope as the output. Add them in KinetusLab, or right-click a signal there and choose \
             Use as analysis output."
        }
    }

    /// Choose what is analysed. A signal chosen before that has the same name on the other side stays.
    pub fn set_scope(&mut self, s: Scope) {
        if s == self.scope {
            return;
        }
        self.scope = s;
        let plant_out = self.plant.out_name().map(str::to_string);
        match s {
            Scope::Plant => {
                if !plant_out.is_some_and(|p| self.outs.contains(&p)) {
                    if let Some(k) = self.outs.iter().find_map(|o| self.plant.find_out(o)) {
                        self.plant.choose(self.plant.i_in, k);
                    }
                }
            }
            Scope::Diagram => {
                let known = |o: &String| self.diagram.as_ref().is_some_and(|d| d.outputs.iter().any(|x| x.0 == *o));
                if let Some(o) = plant_out.filter(|o| known(o) && !self.outs.contains(o)) {
                    self.outs = vec![o];
                }
            }
        }
    }

    /// The picture of the KinetusLab diagram for the left column of a page: what is analysed on it.
    pub fn picture(&mut self, ui: &mut Ui, page: PageUse) {
        let whole = self.whole() && page == PageUse::All;
        let possible = self.whole_possible();
        let Some(p) = self.make_picture(page, whole) else { return };
        ui.add_space(2.0);
        if p.ui(ui, possible) {
            super::common::ask_kinetuslab();
        }
    }

    pub(super) fn make_picture(&mut self, page: PageUse, whole: bool) -> Option<&Picture> {
        let d = self.diagram.as_ref().filter(|_| self.builder)?;
        let (ins, outs) = if whole {
            (self.ins.clone(), self.outs.clone())
        } else if page == PageUse::All {
            let (i, o) = self.plant.names();
            (i.get(self.plant.i_in).cloned().into_iter().collect(), o.get(self.plant.i_out).cloned().into_iter().collect())
        } else {
            (vec![], vec![])
        };
        let c = Choice { version: self.drawn, page, whole, ins, outs };
        if self.picture.as_ref().is_none_or(|p| p.choice != c) {
            self.picture = Some(Picture::new(d, c));
        }
        self.picture.as_ref()
    }

    /// The strip: `model` is the system's name, `page` what the page shown does with the choice.
    pub fn strip(&mut self, ui: &mut Ui, model: &str, page: PageUse) {
        // a fixed height: the texts stand level with the buttons after them
        let size = egui::vec2(ui.available_width(), 34.0);
        ui.allocate_ui_with_layout(size, egui::Layout::left_to_right(egui::Align::Center), |ui| {
            ui.set_min_height(34.0);
            ui.spacing_mut().interact_size.y = 28.0;
            ui.label(RichText::new("Analysing").color(pal().muted));
            ui.label(RichText::new(clip_chars(model, 34)).strong().size(15.0).color(pal().heading)).on_hover_text(model);
            ui.separator();
            let fixed = page != PageUse::All;
            let whole = self.whole() && !fixed;
            let possible = self.whole_possible();
            let mut want = None;
            // one switch of two halves
            ui.scope(|ui| {
                ui.spacing_mut().item_spacing.x = 0.0;
                let half = |ui: &mut Ui, on: bool, enabled: bool, text: &str| {
                    let t = RichText::new(text).size(14.0);
                    let t = if on { t.strong().color(pal().heading) } else { t };
                    ui.add_enabled(enabled, egui::Button::selectable(on, t).frame_when_inactive(true))
                };
                let r = half(ui, whole, possible && !fixed, "Whole diagram")
                    .on_hover_text("The KinetusLab diagram as it runs: plant and signal blocks (the controller) together, with its loops closed.\n\
                                    Input: a source block. Output: a signal on a Scope.")
                    .on_disabled_hover_text(match page {
                        PageUse::All => self.why_not_whole(),
                        PageUse::Mechanism => "Mechanics always shows the mechanism alone",
                        PageUse::Controller => "This page always runs its Julia controller on the plant alone",
                    });
                if r.clicked() {
                    want = Some(Scope::Diagram);
                }
                // on a page that is always about the plant, this half is on and does not click
                let r = half(ui, !whole, true, "Plant only")
                    .on_hover_text("The mechanism alone, without the controller and the other signal blocks.\nInput: an actuator. Output: a \
                                    measurement of the mechanism.");
                if r.clicked() && whole {
                    want = Some(Scope::Plant);
                }
            });
            ui.separator();
            match page {
                PageUse::Mechanism => {
                    ui.label(RichText::new(if self.builder { "Always the mechanism alone: the controller and the other signal blocks are left out" }
                                           else { "The mechanism alone, all its forces" }).color(pal().muted));
                }
                PageUse::Controller => {
                    ui.label(RichText::new("Always the plant alone: your Julia script is its controller").color(pal().muted));
                }
                PageUse::All => self.signals(ui, whole),
            }
            if let Some(s) = want {
                self.set_scope(s);
            }
        });
    }

    fn signals(&mut self, ui: &mut Ui, whole: bool) {
        // two drop-downs that fit beside the rest on a small window too
        let w = ((ui.available_width() - 150.0) / 2.0).clamp(90.0, 260.0);
        if !whole {
            let (mut i, mut o) = (self.plant.i_in, self.plant.i_out);
            ui.label("Input");
            let names = self.plant.names();
            let txt = names.0.get(i).cloned().unwrap_or_else(|| "(no actuators)".into());
            egui::ComboBox::from_id_salt("pick_plant_in").selected_text(txt.as_str()).width(w).truncate().show_ui(ui, |ui| {
                for (k, n) in names.0.iter().enumerate() {
                    ui.selectable_value(&mut i, k, n);
                }
            }).response.on_hover_text(format!("{txt}\nThe actuator that drives the plant (all pages)"));
            ui.label("→  Output");
            let txt = names.1.get(o).cloned().unwrap_or_default();
            egui::ComboBox::from_id_salt("pick_plant_out").selected_text(txt.as_str()).width(w).truncate().show_ui(ui, |ui| {
                for (k, n) in names.1.iter().enumerate() {
                    ui.selectable_value(&mut o, k, n);
                }
            }).response.on_hover_text(format!("{txt}\nThe measured signal (all pages)"));
            if (i, o) != (self.plant.i_in, self.plant.i_out) {
                self.plant.choose(i, o);
            }
            return;
        }
        let Some(d) = self.diagram.clone() else { return };
        ui.label("Input");
        let list: Vec<(String, String, &str)> = d.inputs.iter().map(|i| (i.1.clone(), i.1.clone(), "")).collect();
        ticks(ui, "pick_in", w, &list, &mut self.ins, "The source block that drives the diagram (all pages).\nTick several for a system with several inputs.");
        ui.label("→  Output");
        let list: Vec<(String, String, &str)> = d.outputs.iter().map(|o| {
            (o.0.clone(), if o.2.is_empty() { o.0.clone() } else { format!("{} [{}]", o.0, o.2) },
             if o.3 { "A reference signal (a source block's output)" }
             else if d.unscoped.contains(&o.0) { "Chosen on the diagram in KinetusLab; it is not on a Scope" } else { "" })
        }).collect();
        ticks(ui, "pick_out", w, &list, &mut self.outs, "The signal that is looked at (all pages): one on a Scope, or one chosen in KinetusLab \
             (right-click it ▸ Use as analysis output).\nTick several for a system with several outputs.");
    }
}

/// A drop-down of ticks that stays open while ticking. `list`: (name, label, hover text); the choice
/// keeps the order of the list.
fn ticks(ui: &mut Ui, id: &str, w: f32, list: &[(String, String, &str)], on: &mut Vec<String>, tip: &str) {
    let txt = match on.len() {
        0 => "(none)".to_string(),
        1 => on[0].clone(),
        n => format!("{n}: {}", on.join(", ")),
    };
    let mut ch = false;
    egui::ComboBox::from_id_salt(id).selected_text(txt.as_str()).width(w).truncate()
        .close_behavior(egui::PopupCloseBehavior::CloseOnClickOutside).show_ui(ui, |ui| {
        for (name, label, hover) in list {
            let mut t = on.contains(name);
            let mut r = ui.checkbox(&mut t, label);
            if !hover.is_empty() {
                r = r.on_hover_text(*hover);
            }
            if r.changed() {
                if t { on.push(name.clone()) } else { on.retain(|o| o != name) }
                ch = true;
            }
        }
    }).response.on_hover_text(format!("{txt}\n{tip}"));
    if ch {
        *on = list.iter().filter(|l| on.contains(&l.0)).map(|l| l.0.clone()).collect();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scape::{BKind, PortRef, Wire};

    /// Ref and Load → `outs` lags → a Scope with the lags and Ref itself.
    fn model(outs: usize) -> Diagram {
        let mut d = Diagram { stop_time: 1.0, ..Default::default() };
        let r = d.add_named("Ref", BKind::Step { t0: 0.1, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
        let l = d.add_named("Load", BKind::Step { t0: 0.1, y0: 0.0, y1: 1.0 }, [0.0, 90.0]);
        let sc = d.add_named("Scope", BKind::Scope { n: outs as u8 + 1 }, [400.0, 0.0]);
        d.wires.push(Wire::new(PortRef::new(r, "y"), PortRef::new(sc, "in1")));
        for k in 0..outs {
            let g = d.add_named(&format!("Lag{k}"), BKind::TransferFcn { num: vec![1.0], den: vec![0.2, 1.0] }, [200.0, 100.0 * k as f32]);
            d.wires.push(Wire::new(PortRef::new(if k == 0 { r } else { l }, "y"), PortRef::new(g, "u")));
            d.wires.push(Wire::new(PortRef::new(g, "y"), PortRef::new(sc, &format!("in{}", k + 2))));
        }
        d
    }

    fn show(p: &mut Pick, reg: &mut Registry, m: &mut SharedModel, d: Option<Diagram>) {
        reg.live = Some(("m".into(), String::new()));
        reg.live_diagram = d;
        reg.live_diagram_version += 1;
        m.sel = SysSel::Builder;
        p.follow(reg, m);
    }

    /// The first source and the first signal that is not a reference are chosen; the choice stays by name
    /// while the diagram is edited, and a signal that is gone is replaced.
    #[test]
    fn the_choice_follows_the_diagram() {
        let (mut reg, mut m, mut p) = (Registry::new(std::env::temp_dir()), SharedModel::new(), Pick::default());
        p.follow(&reg, &m);
        assert!(!p.whole() && p.why_not_whole().contains("without a controller"), "a built-in system is a plant");
        show(&mut p, &mut reg, &mut m, Some(model(2)));
        assert!(p.whole());
        let names: Vec<String> = p.diagram.as_ref().unwrap().outputs.iter().map(|o| o.0.clone()).collect();
        assert_eq!((names.len(), p.ins.as_slice()), (3, &["Ref".to_string()][..]));
        assert!(p.outs.len() == 1 && p.outs[0].contains("Lag0"), "{:?}", p.outs);
        // the user's choice
        p.ins = vec!["Load".into()];
        p.outs = names.iter().filter(|n| n.contains("Lag")).cloned().collect();
        let both = p.outs.clone();
        show(&mut p, &mut reg, &mut m, Some(model(3)));
        assert_eq!((p.ins.as_slice(), &p.outs), (&["Load".to_string()][..], &both));
        // Lag1 is deleted
        show(&mut p, &mut reg, &mut m, Some(model(1)));
        assert!(p.outs.len() == 1 && p.outs[0].contains("Lag0") && p.ins == ["Load"]);
        // no diagram that builds, then a built-in system: the plant
        show(&mut p, &mut reg, &mut m, None);
        assert!(!p.whole() && p.why_not_whole().contains("source block"));
        show(&mut p, &mut reg, &mut m, Some(model(1)));
        m.sel = SysSel::Builtin("cartpole");
        p.follow(&reg, &m);
        assert!(!p.whole() && p.scope == Scope::Diagram, "back at the diagram, the whole diagram is chosen again");
        m.sel = SysSel::Builder;
        p.follow(&reg, &m);
        assert!(p.whole() && p.ins == ["Load"]);
    }

    /// One analysis for two pages: every page sees the same inputs and outputs, and a reference as an
    /// output gives G = 1 in the linear model.
    #[test]
    fn every_page_analyses_the_same_signals() {
        let (mut reg, mut m, mut p) = (Registry::new(std::env::temp_dir()), SharedModel::new(), Pick::default());
        let mut resp = super::super::response::DiagramResponse::new();
        let mut lin = super::super::linear_model::DiagramLinear::new();
        show(&mut p, &mut reg, &mut m, Some(model(2)));
        p.ins = vec!["Load".into()];
        p.outs = p.diagram.as_ref().unwrap().outputs.iter().map(|o| o.0.clone()).filter(|n| !n.contains("Lag0")).collect();
        assert_eq!(p.outs.len(), 2);
        for _ in 0..2 {
            resp.follow(&p);
            lin.follow(&p);
            assert_eq!(resp.chosen(), (p.ins.clone(), p.outs.clone()));
            assert_eq!(lin.chosen(), (p.ins.clone(), p.outs.clone()));
            p.ins = vec!["Ref".into()];
        }
        assert_eq!(lin.gains_now(), [1.0, 0.0], "Ref -> Ref and Ref -> Lag1");
    }

    /// Use as analysis input / output on the canvas: any signal, also inside a subsystem and on no Scope; the
    /// diagram itself does not change, and the choice stays while the diagram is edited.
    #[test]
    fn a_signal_chosen_on_the_canvas() {
        let (mut reg, mut m, mut p) = (Registry::new(std::env::temp_dir()), SharedModel::new(), Pick::default());
        // Lag1 (gain 1) → Twice (gain 2), on no Scope
        let mut d = model(2);
        let lag = d.by_name("Lag1").unwrap().id;
        let g = d.add_named("Twice", BKind::Gain { k: 2.0 }, [300.0, 100.0]);
        d.wires.push(Wire::new(PortRef::new(lag, "y"), PortRef::new(g, "u")));
        show(&mut p, &mut reg, &mut m, Some(d.clone()));
        let (v, n) = (p.version, p.diagram.as_ref().unwrap().outputs.len());
        // a signal that is on a Scope: only the choice changes, no page starts again
        let t = p.use_outputs(&reg, &[], &[PortRef::new(lag, "y")]);
        assert!(p.version == v && p.outs == ["Lag1"], "{t}");
        let load = d.by_name("Load").unwrap().id;
        let t = p.use_input(&reg, &[], load);
        assert!(p.ins == ["Load"] && t.contains("Load → Lag1, whole diagram"), "{t}");
        assert!(p.use_input(&reg, &[], g).starts_with("Not used") && p.ins == ["Load"], "a Gain is no source");
        // one that is not
        p.use_outputs(&reg, &[], &[PortRef::new(g, "y")]);
        let io = p.diagram.clone().unwrap();
        assert!(p.version > v && p.outs == ["Twice"] && io.outputs.len() == n + 1 && io.unscoped == ["Twice"]);
        assert_eq!(reg.live_diagram.as_ref(), Some(&d), "the model has no new Scope");
        let mut lin = super::super::linear_model::DiagramLinear::new();
        lin.follow(&p);
        assert_eq!(lin.gains_now(), [2.0], "Load → Lag1 → Twice");
        // a moved block is no new model
        let v = p.version;
        d.block_mut(g).unwrap().pos = [340.0, 140.0];
        show(&mut p, &mut reg, &mut m, Some(d.clone()));
        assert!(p.version == v && p.diagram.as_ref().unwrap().model == d);
        // an edit keeps it, also with a new name
        d.block_mut(g).unwrap().name = "Double".into();
        show(&mut p, &mut reg, &mut m, Some(d.clone()));
        assert!(p.diagram.as_ref().unwrap().unscoped == ["Double"] && p.ins == ["Load"]);
        p.use_outputs(&reg, &[], &[PortRef::new(g, "y")]);
        // grouped: the block is elsewhere, so the choice is made again, inside the subsystem
        let sub = d.group(&[lag, g]).unwrap();
        show(&mut p, &mut reg, &mut m, Some(d.clone()));
        assert!(!p.outs.is_empty() && p.diagram.as_ref().unwrap().unscoped.is_empty(), "{:?}", p.outs);
        let inner = d.at_path(&[sub]).unwrap().by_name("Double").unwrap().id;
        p.use_outputs(&reg, &[sub], &[PortRef::new(inner, "y")]);
        assert!(p.outs.len() == 1 && p.outs[0].ends_with("Double"), "{:?}", p.outs);
        p.ins = vec!["Load".into()];
        let mut lin = super::super::linear_model::DiagramLinear::new();
        lin.follow(&p);
        assert_eq!(lin.gains_now(), [2.0]);
        // another model with other blocks: gone
        show(&mut p, &mut reg, &mut m, Some(model(1)));
        assert!(p.diagram.as_ref().unwrap().unscoped.is_empty() && p.outs == ["Lag0"], "{:?}", p.outs);
    }

    /// The plant's input and output: one choice, kept by name when the user made it; switching between the
    /// whole diagram and the plant keeps a signal that both have.
    #[test]
    fn the_plant_choice_is_kept_by_name() {
        let sys = |k: &str| {
            let sd = crate::models::system(k).unwrap();
            crate::core::Plant::from_system(sd, &sd.defaults()).unwrap()
        };
        let (cart, msd) = (sys("cartpole"), sys("msd"));
        let mut p = Pick::default();
        p.plant.sync(&cart);
        assert_eq!(p.plant.i_out, cart.default_output);
        let other = (0..cart.outputs.len()).find(|k| *k != cart.default_output).unwrap();
        let name = cart.outputs[other].name.clone();
        p.plant.choose(0, other);
        // a page takes it over once
        let mut page = IoSelect::default();
        assert!(page.take(&p.plant) && !page.take(&p.plant) && page.i_out == other);
        // another system without that output: its own default
        p.plant.sync(&msd);
        if msd.output_names().contains(&name) {
            assert_eq!(p.plant.out_name(), Some(name.as_str()));
        } else {
            assert_eq!(p.plant.i_out, msd.default_output);
        }
        // a page that loads another system: the choice fits that system before the page uses it
        let mut page = IoSelect::default();
        for pl in [&cart, &msd, &cart] {
            p.plant.sync(pl);
            page.take(&p.plant);
            assert!(page.i_in < pl.nu() && page.i_out < pl.outputs.len());
            assert_eq!(page.names().1, pl.output_names());
        }
        // the same name on both sides
        p.plant.sync(&cart);
        let (a, b) = (cart.outputs[0].name.clone(), cart.outputs[1].name.clone());
        p.plant.choose(0, 0);
        p.outs = vec!["Other".into(), b.clone()];
        p.set_scope(Scope::Plant);
        assert_eq!(p.plant.out_name(), Some(b.as_str()));
        p.diagram = Some(Arc::new(DiagramIo { name: "m".into(), flat: Diagram::default(), model: Diagram::default(), origin: HashMap::new(),
            out_ports: vec![], inputs: vec![], unscoped: vec![], stop_time: 1.0,
            outputs: vec![(a.clone(), a.clone(), String::new(), false), (b.clone(), b.clone(), String::new(), false)] }));
        p.set_scope(Scope::Diagram);
        assert_eq!(p.outs, ["Other".to_string(), b], "already chosen: the others stay");
        p.set_scope(Scope::Plant);
        p.plant.choose(0, 0);
        p.set_scope(Scope::Diagram);
        assert_eq!(p.outs, [a]);
    }
}
