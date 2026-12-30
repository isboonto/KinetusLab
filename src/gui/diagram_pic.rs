//! A small picture of the KinetusLab diagram in the Analysis window's left column (user, 2026-12-29,
//! step 3 of the link between the two windows): where the input goes in, where the output is taken,
//! and which blocks the page is about. Filled blocks are analysed, outlined ones are not.
//!
//! * Whole diagram: the blocks through which an input acts on an output, loops included ([`between`]).
//! * Plant only, Mechanics, Control (Julia): the mechanism.
//!
//! Hovering shows it large, with the names; a click brings KinetusLab to the front.

use std::collections::{HashMap, HashSet};

use eframe::egui::{self, pos2, vec2, Align2, Color32, FontId, Pos2, Rect, RichText, Sense, Shape, Stroke, StrokeKind, Ui};

use super::common::{font_px, small_hint};
use super::pick::{DiagramIo, PageUse};
use super::tab_scape::{arrow_head, blend, draw_body, glyph, halo_text, lib_colour};
use super::theme::{on_fill, pal};
use super::wire_route;
use crate::scape::{source_value, BType, Diagram, PortKind, PortRef};

/// A block of the diagram shown, and the port where the signal goes in or comes out (None: the block).
#[derive(Clone, Debug, PartialEq)]
pub struct Mark {
    pub block: u32,
    pub port: Option<String>,
}

/// What the picture shows: the choice of the strip on the diagram.
#[derive(Clone, Debug, PartialEq)]
pub struct Choice {
    pub version: u64,
    pub page: PageUse,
    pub whole: bool,
    pub ins: Vec<String>,
    pub outs: Vec<String>,
}

pub struct Picture {
    pub choice: Choice,
    d: Diagram,
    routes: Vec<Option<Vec<wire_route::P>>>,
    /// the blocks the page is about
    pub strong: HashSet<u32>,
    pub ins: Vec<Mark>,
    pub outs: Vec<Mark>,
    /// an input acts on an output (whole diagram)
    pub reaches: bool,
}

/// The blocks of the flat diagram `d` on a way from one of `from` to one of `to`: signals go from output to
/// input, frames and electrical wires act both ways. The World and the electrical ground pass nothing on, but
/// belong to what is fixed to them.
pub fn between(d: &Diagram, from: &[u32], to: &[u32]) -> HashSet<u32> {
    let fixed: HashSet<u32> = d.blocks.iter().filter(|b| matches!(b.kind.btype(), BType::World | BType::ElecRef)).map(|b| b.id).collect();
    let (mut fwd, mut back): (HashMap<u32, Vec<u32>>, HashMap<u32, Vec<u32>>) = Default::default();
    let mut held = vec![];
    for w in &d.wires {
        let (a, b) = (w.a.block, w.b.block);
        let both = d.port(&w.a).is_some_and(|p| matches!(p.kind, PortKind::Frame | PortKind::Elec));
        if fixed.contains(&a) || fixed.contains(&b) {
            held.push((a, b));
            continue;
        }
        fwd.entry(a).or_default().push(b);
        back.entry(b).or_default().push(a);
        if both {
            fwd.entry(b).or_default().push(a);
            back.entry(a).or_default().push(b);
        }
    }
    let reach = |start: &[u32], next: &HashMap<u32, Vec<u32>>| {
        let mut seen: HashSet<u32> = start.iter().copied().collect();
        let mut todo = start.to_vec();
        while let Some(b) = todo.pop() {
            for n in next.get(&b).into_iter().flatten() {
                if seen.insert(*n) {
                    todo.push(*n);
                }
            }
        }
        seen
    };
    let mut s: HashSet<u32> = reach(from, &fwd).intersection(&reach(to, &back)).copied().collect();
    for (a, b) in held {
        if s.contains(&a) && fixed.contains(&b) {
            s.insert(b);
        } else if s.contains(&b) && fixed.contains(&a) {
            s.insert(a);
        }
    }
    s
}

/// The same signal: a sensor is "Cart_x" in MuJoCo and "Cart.x" on the canvas.
pub fn same_signal(a: &str, b: &str) -> bool {
    a == b || (a.len() == b.len() && a.replace('.', "_") == b.replace('.', "_"))
}

impl Picture {
    pub fn new(io: &DiagramIo, choice: Choice) -> Picture {
        let d = io.model.clone();
        let origin = &io.origin;
        // the block on the canvas that a block of the flat diagram is, or is in
        let top = |id: u32| origin.get(&id).and_then(|p| p.first()).copied().filter(|t| d.block(*t).is_some());
        let inside = |id: u32| origin.get(&id).is_some_and(|p| p.len() > 1);
        let (mut ins, mut outs): (Vec<Mark>, Vec<Mark>) = (vec![], vec![]);
        let push = |v: &mut Vec<Mark>, m: Mark| if !v.contains(&m) { v.push(m) };
        // a port of a subsystem that carries the signal `name`
        let sub_port = |sub: u32, name: &str| -> Option<String> {
            let ps = d.block(sub)?.kind.ports();
            ps.into_iter().filter(|p| p.kind == PortKind::Out)
                .find(|p| d.analysis_signal(&[], &PortRef::new(sub, &p.name)).is_some_and(|s| same_signal(&s.0, name))).map(|p| p.name)
        };
        let strong: HashSet<u32>;
        let mut reaches = true;
        if choice.whole {
            let from: Vec<u32> = io.inputs.iter().filter(|i| choice.ins.contains(&i.1)).map(|i| i.0).collect();
            let mut to = vec![];
            for i in &from {
                if let Some(block) = top(*i) {
                    push(&mut ins, Mark { block, port: None });
                }
            }
            for (o, r) in io.outputs.iter().zip(&io.out_ports).filter(|(o, _)| choice.outs.contains(&o.0)) {
                to.push(r.block);
                if let Some(block) = top(r.block) {
                    let port = if inside(r.block) { sub_port(block, &o.0) } else { Some(r.port.clone()) };
                    push(&mut outs, Mark { block, port });
                }
            }
            let s = between(&io.flat, &from, &to);
            reaches = !s.is_empty() || from.is_empty() || to.is_empty();
            strong = s.into_iter().filter_map(top).collect();
        } else {
            strong = io.flat.blocks.iter().filter(|b| b.kind.btype().is_physical() && !b.kind.btype().is_electrical())
                .filter_map(|b| top(b.id)).collect();
            if let Some(ph) = (choice.page == PageUse::All).then(|| io.flat.physics(&io.name).ok()).flatten() {
                for (b, port, _) in ph.actuators.iter().filter(|a| choice.ins.contains(&a.2)) {
                    if let Some(block) = top(*b) {
                        // through a subsystem's border: the port that leads to the actuator
                        let port = if inside(*b) {
                            let src = io.flat.source_of(&PortRef::new(*b, port));
                            d.wires.iter().filter(|w| w.b.block == block).find(|w| src.is_some_and(|s| top(s.block) == Some(w.a.block)))
                                .map(|w| w.b.port.clone())
                        } else {
                            Some(port.clone())
                        };
                        push(&mut ins, Mark { block, port });
                    }
                }
                for (b, port, sn, k) in &ph.sensors {
                    // a sensor of several numbers is one output each: "Tip_pos[0]", "Tip_pos[1]" …
                    let part = format!("{sn}[{k}]");
                    if let Some(block) = top(*b).filter(|_| choice.outs.iter().any(|o| o == sn || *o == part)) {
                        let port = if inside(*b) { sub_port(block, sn) } else { Some(port.clone()) };
                        push(&mut outs, Mark { block, port });
                    }
                }
            }
        }
        let routes = wire_route::routes(&d);
        Picture { choice, d, routes, strong, ins, outs, reaches }
    }

    /// Some blocks of the model are not analysed.
    pub fn leaves_out(&self) -> bool {
        self.d.blocks.iter().any(|b| !self.strong.contains(&b.id))
    }

    /// The text under the picture; true: a warning.
    pub fn caption(&self, whole_possible: bool) -> (String, bool) {
        let c = &self.choice;
        if c.whole {
            if !self.reaches {
                return (format!("Nothing in the diagram leads from {} to {}: {} not answer to {}.", c.ins.join(", "), c.outs.join(", "),
                                if c.outs.len() > 1 { "these outputs do" } else { "this output does" },
                                if c.ins.len() > 1 { "these inputs" } else { "this input" }), true);
            }
            let many = |v: &[String], one: &'static str, all: &'static str| if v.len() > 1 { all } else { one };
            let (ins, outs) = (many(&c.ins, "the input", "the inputs"), many(&c.outs, "the output", "the outputs"));
            let mut t = format!("Filled: the way from {ins} to {outs}, loops included.");
            // why the others are not filled: the first few by name
            let (mut held, mut shows, mut rest) = (vec![], vec![], vec![]);
            for b in self.d.blocks.iter().filter(|b| !self.strong.contains(&b.id) && b.kind.btype() != BType::World) {
                let v = if source_value(&b.kind).is_some() { &mut held } else if b.kind.btype().is_sink() { &mut shows } else { &mut rest };
                v.push(b.name.as_str());
            }
            let list = |v: &[&str]| if v.len() > 3 { format!("{}, …", v[..3].join(", ")) } else { v.join(", ") };
            let mut why = vec![];
            if !held.is_empty() {
                why.push(format!("{} (held at t = 0's value)", list(&held)));
            }
            if !rest.is_empty() {
                why.push(format!("{} (no effect on {})", list(&rest), many(&c.outs, "this output", "these outputs")));
            }
            if !shows.is_empty() {
                why.push(format!("{} (only {} signals)", list(&shows), if shows.len() > 1 { "take" } else { "takes" }));
            }
            if !why.is_empty() {
                t += &format!(" Outlined: {}.", why.join(", "));
            }
            (t, false)
        } else {
            let mut t = "Filled: the mechanism, all that this page uses.".to_string();
            if self.leaves_out() {
                t += " Outlined: left out.";
                if whole_possible && c.page == PageUse::All {
                    t += " Choose Whole diagram above to include them.";
                }
            }
            (t, false)
        }
    }

    /// The part of the canvas to show: the blocks, with their names when `names`, and room for the tags.
    fn bounds(&self, names: bool) -> Rect {
        let mut r = Rect::NOTHING;
        for b in &self.d.blocks {
            let low = if names { 22.0 } else { 0.0 };
            r = r.union(Rect::from_min_size(pos2(b.pos[0], b.pos[1]), vec2(b.width(), b.height() + low)));
        }
        for p in self.routes.iter().flatten().flatten() {
            r.extend_with(pos2(p[0], p[1]));
        }
        if r.is_positive() { r } else { Rect::from_min_size(Pos2::ZERO, vec2(100.0, 50.0)) }
    }

    /// The height of a picture `w` wide.
    fn height(&self, w: f32, names: bool, max: f32) -> f32 {
        let b = self.bounds(names);
        ((w - 2.0 * PAD.x) * b.height() / b.width() + 2.0 * PAD.y).clamp(76.0f32.min(max), max)
    }

    fn paint(&self, p: &egui::Painter, rect: Rect, names: bool) {
        p.rect(rect, 5.0, pal().canvas, Stroke::new(1.0, pal().tile_stroke), StrokeKind::Inside);
        let p = &p.with_clip_rect(rect.shrink(1.0).intersect(p.clip_rect()));
        let b0 = self.bounds(names);
        let room = rect.shrink2(PAD);
        let z = (room.width() / b0.width()).min(room.height() / b0.height()).clamp(0.02, 1.0);
        let at = |q: [f32; 2]| room.center() + (pos2(q[0], q[1]) - b0.center()) * z;
        let faint = |c: Color32| blend(pal().canvas, c, 0.45);
        // the wires: those between two analysed blocks strong, over the others
        for strong in [false, true] {
            for (w, pts) in self.d.wires.iter().zip(&self.routes) {
                let Some(pts) = pts else { continue };
                if (self.strong.contains(&w.a.block) && self.strong.contains(&w.b.block)) != strong {
                    continue;
                }
                let kind = self.d.port(&w.a).map(|p| p.kind);
                let c = if kind == Some(PortKind::Frame) { pal().mj } else { pal().ink };
                let c = if strong { c } else { faint(pal().muted) };
                let pts: Vec<Pos2> = pts.iter().map(|q| at(*q)).collect();
                let width = if strong { 1.6 } else { 1.0 };
                p.add(Shape::line(pts.clone(), Stroke::new(width, c)));
                if let ([.., a, b], Some(PortKind::Out)) = (&pts[..], kind) {
                    arrow_head(p, *a, *b, c, (8.0 * z).max(5.0));
                }
            }
        }
        for b in &self.d.blocks {
            let r = Rect::from_min_size(at(b.pos), vec2(b.width(), b.height()) * z);
            let t = b.kind.btype();
            let on = self.strong.contains(&b.id);
            let kc = lib_colour(t);
            let (fill, st) = if on { (blend(pal().canvas, kc, 0.32), Stroke::new(1.5, kc)) } else { (pal().canvas, Stroke::new(1.0, faint(pal().muted))) };
            draw_body(p, r, t, b.flip, z, fill, st);
            let zc = z * b.content_scale();
            // the sign inside a block only where it can be read
            if on && zc >= 0.42 && t != BType::StateFeedback && t != BType::Display {
                glyph(p, &b.kind, r.shrink(if t == BType::Subsystem { 6.0 } else { 14.0 } * zc), zc, b.flip);
            }
            if names {
                let c = if on { pal().ink } else { pal().muted };
                halo_text(p, pos2(r.center().x, r.bottom() + 2.0), Align2::CENTER_TOP, &b.name, FontId::proportional(font_px((12.0 * z).max(8.0))), c);
            }
        }
        // the tags last, over everything; the inputs' at the left end of a block, the outputs' at the right
        let mut taken: Vec<Rect> = vec![];
        for (marks, text, c, right) in [(&self.ins, "in", pal().u, false), (&self.outs, "out", pal().mj, true)] {
            for m in marks {
                let Some(b) = self.d.block(m.block) else { continue };
                let r = Rect::from_min_size(at(b.pos), vec2(b.width(), b.height()) * z);
                p.rect_stroke(r.expand(2.0), 3.0, Stroke::new(2.0, c), StrokeKind::Outside);
                let port = m.port.as_ref().and_then(|n| wire_route::port_pos(&self.d, &PortRef::new(m.block, n))).map(|(q, _)| at(q));
                if let Some(q) = port {
                    p.circle(q, 3.2, c, Stroke::new(1.0, pal().canvas));
                }
                let g = p.layout_no_wrap(text.into(), FontId::proportional(11.0), on_fill(c));
                let size = g.size() + vec2(8.0, 2.0);
                let x = if right { r.right() + 2.0 - size.x } else { r.left() - 2.0 };
                let mut tag = Rect::from_min_size(pos2(x, r.top() - 3.0 - size.y), size);
                // two tags on one small block: the second one under it
                if tag.top() < rect.top() + 1.0 || taken.iter().any(|t| t.intersects(tag)) {
                    tag = tag.translate(vec2(0.0, r.bottom() + 3.0 - tag.top()));
                }
                let dx = (rect.left() + 2.0 - tag.left()).max(0.0) - (tag.right() - rect.right() + 2.0).max(0.0);
                tag = tag.translate(vec2(dx, 0.0));
                p.rect_filled(tag, 3.0, c);
                p.galley(tag.min + vec2(4.0, 1.0), g, on_fill(c));
                taken.push(tag);
            }
        }
    }

    /// The picture and its caption; true when it was clicked (show KinetusLab).
    pub fn ui(&self, ui: &mut Ui, whole_possible: bool) -> bool {
        let w = (ui.available_width() - 4.0).max(120.0);
        let (rect, r) = ui.allocate_exact_size(vec2(w, self.height(w, false, 150.0)), Sense::click());
        self.paint(ui.painter(), rect, false);
        if r.hovered() {
            ui.painter().rect_stroke(rect, 5.0, Stroke::new(1.5, pal().hover), StrokeKind::Inside);
        }
        let r = r.on_hover_cursor(egui::CursorIcon::PointingHand).on_hover_ui(|ui| self.large(ui));
        // MUJOCO_LAB_DIAGRAM_LARGE=1 shows the large picture without the pointer (screenshots)
        if std::env::var_os("MUJOCO_LAB_DIAGRAM_LARGE").is_some() {
            egui::Window::new("diagram_large").title_bar(false).show(ui.ctx(), |ui| self.large(ui));
        }
        let (t, warn) = self.caption(whole_possible);
        if warn {
            ui.label(RichText::new(format!("⚠ {t}")).small().color(pal().warn));
        } else {
            small_hint(ui, &t);
        }
        r.clicked()
    }

    /// The picture with the blocks' names (while the pointer is on the small one).
    fn large(&self, ui: &mut Ui) {
        let s = ui.ctx().content_rect().size();
        let w = (s.x * 0.62).min(900.0);
        ui.set_max_width(w);
        let (rect, _) = ui.allocate_exact_size(vec2(w, self.height(w, true, (s.y * 0.6).min(520.0))), Sense::hover());
        self.paint(ui.painter(), rect, true);
        ui.label(RichText::new("The diagram in KinetusLab. Click the picture to go there.").color(pal().muted));
    }
}

/// Room round the diagram for the tags.
const PAD: egui::Vec2 = vec2(12.0, 21.0);

#[cfg(test)]
mod tests {
    use super::super::common::{Registry, SharedModel, SysSel};
    use super::super::pick::{Pick, Scope};
    use super::*;
    use crate::scape::{self, BKind, Wire};

    fn wire(d: &mut Diagram, a: &str, pa: &str, b: &str, pb: &str) {
        let (i, j) = (d.by_name(a).unwrap().id, d.by_name(b).unwrap().id);
        d.wires.push(Wire::new(PortRef::new(i, pa), PortRef::new(j, pb)));
    }

    /// Ref → Error → Kp → Lag → Scope and back to Error; Load → Side → Scope2.
    fn loop_model() -> Diagram {
        let mut d = Diagram { stop_time: 1.0, ..Default::default() };
        let step = BKind::Step { t0: 0.1, y0: 0.0, y1: 1.0 };
        d.add_named("Ref", step.clone(), [0.0, 0.0]);
        d.add_named("Error", BKind::Sum { signs: "+-".into() }, [100.0, 0.0]);
        d.add_named("Kp", BKind::Gain { k: 2.0 }, [200.0, 0.0]);
        d.add_named("Lag", BKind::TransferFcn { num: vec![1.0], den: vec![0.2, 1.0] }, [300.0, 0.0]);
        d.add_named("Scope", BKind::Scope { n: 1 }, [400.0, 0.0]);
        d.add_named("Load", step, [0.0, 200.0]);
        d.add_named("Side", BKind::Gain { k: 1.0 }, [200.0, 200.0]);
        d.add_named("Scope2", BKind::Scope { n: 1 }, [400.0, 200.0]);
        for (a, b, pb) in [("Ref", "Error", "in1"), ("Error", "Kp", "u"), ("Kp", "Lag", "u"), ("Lag", "Scope", "in1"), ("Lag", "Error", "in2"),
                           ("Load", "Side", "u"), ("Side", "Scope2", "in1")] {
            wire(&mut d, a, "y", b, pb);
        }
        d
    }

    fn pick_of(d: &Diagram) -> Pick {
        let mut reg = Registry::new(std::env::temp_dir());
        let mut m = SharedModel::new();
        let xml = d.flat().physics("m").map(|p| p.xml).unwrap_or_default();
        m.plant = crate::core::Plant::new(&xml, "m", None, None, None).ok().map(std::sync::Arc::new);
        reg.live = Some(("m".into(), xml));
        reg.live_diagram = Some(d.clone());
        reg.live_diagram_version = 1;
        m.sel = SysSel::Builder;
        let mut p = Pick::default();
        p.scope = Scope::Diagram;
        p.follow(&reg, &m);
        p
    }

    fn names(p: &Picture, d: &Diagram) -> Vec<String> {
        d.blocks.iter().filter(|b| p.strong.contains(&b.id)).map(|b| b.name.clone()).collect()
    }

    /// The way from the input to the output with its loop is filled; the other source, its branch and the Scopes
    /// are not, and the text says why. An input that does not act on the output is said.
    #[test]
    fn the_way_from_input_to_output() {
        let d = loop_model();
        let mut p = pick_of(&d);
        (p.ins, p.outs) = (vec!["Ref".into()], vec!["Lag".into()]);
        let pic = p.make_picture(PageUse::All, true).unwrap();
        assert_eq!(names(pic, &d), ["Ref", "Error", "Kp", "Lag"]);
        let id = |n: &str| d.by_name(n).unwrap().id;
        assert_eq!(pic.ins, [Mark { block: id("Ref"), port: None }]);
        assert_eq!(pic.outs, [Mark { block: id("Lag"), port: Some("y".into()) }]);
        let (t, warn) = pic.caption(true);
        assert!(!warn && t.contains("Load (held") && t.contains("Side (no effect") && t.contains("Scope, Scope2 (only take"), "{t}");
        // the error signal: the loop comes back to it, so all of it acts
        p.outs = vec!["Side".into()];
        let pic = p.make_picture(PageUse::All, true).unwrap();
        assert!(!pic.reaches && pic.strong.is_empty());
        let (t, warn) = pic.caption(true);
        assert!(warn && t.starts_with("Nothing in the diagram leads from Ref to Side"), "{t}");
        // both inputs, both outputs
        (p.ins, p.outs) = (vec!["Ref".into(), "Load".into()], vec!["Lag".into(), "Side".into()]);
        assert_eq!(names(p.make_picture(PageUse::All, true).unwrap(), &d).len(), 6);
    }

    /// Lab 6: the plant is a masked subsystem. Its ports carry the marks; Plant only fills it alone.
    #[test]
    fn a_subsystem_is_marked_at_its_ports() {
        let d = scape::gallery().into_iter().find(|g| g.2.by_name("CartPendulum").is_some() && g.2.by_name("AnglePID").is_some()).unwrap().2;
        let cp = d.by_name("CartPendulum").unwrap().id;
        let mut p = pick_of(&d);
        (p.ins, p.outs) = (vec!["CartTarget".into()], vec!["CartPendulum.CartPos".into()]);
        let pic = p.make_picture(PageUse::All, true).unwrap();
        assert_eq!(pic.outs, [Mark { block: cp, port: Some("CartPos".into()) }]);
        assert!(names(pic, &d).contains(&"AnglePID".to_string()) && !names(pic, &d).contains(&"Scope".to_string()));
        let pic = p.make_picture(PageUse::All, false).unwrap();
        assert_eq!(names(pic, &d), ["CartPendulum"]);
        assert_eq!(pic.ins, [Mark { block: cp, port: Some("Force".into()) }]);
        assert_eq!(pic.outs.len(), 1);
        assert!(pic.outs[0].block == cp && pic.outs[0].port.is_some(), "{:?}", pic.outs);
        assert!(pic.caption(true).0.contains("Choose Whole diagram"));
        // Mechanics: no input or output
        let pic = p.make_picture(PageUse::Mechanism, false).unwrap();
        assert!(pic.ins.is_empty() && pic.outs.is_empty() && names(pic, &d) == ["CartPendulum"]);
    }

    /// Two carts on one World: a force on one does not act on the other; a spring between them does.
    #[test]
    fn the_world_passes_nothing_on() {
        let mut d = Diagram::default();
        let joint = || match BType::Prismatic.default_kind() {
            BKind::Prismatic(j) => BKind::Prismatic(scape::JointSpec { actuated: true, sense_q: true, ..j }),
            k => k,
        };
        d.add_named("World", BKind::World, [0.0, 0.0]);
        for n in ["A", "B"] {
            d.add_named(&format!("F{n}"), BKind::Constant { v: 0.0 }, [0.0, 0.0]);
            d.add_named(n, joint(), [0.0, 0.0]);
            d.add_named(&format!("Body{n}"), BType::Solid.default_kind(), [0.0, 0.0]);
            let f = d.by_name(n).unwrap().kind.ports().into_iter().find(|p| p.kind == PortKind::In).unwrap().name;
            wire(&mut d, "World", "F", n, "B");
            wire(&mut d, n, "F", &format!("Body{n}"), "R");
            wire(&mut d, &format!("F{n}"), "y", n, &f);
        }
        let id = |n: &str| d.by_name(n).unwrap().id;
        assert!(between(&d, &[id("FA")], &[id("B")]).is_empty());
        let own = between(&d, &[id("FA")], &[id("A")]);
        assert!(own.contains(&id("World")) && own.contains(&id("BodyA")) && !own.contains(&id("BodyB")), "{own:?}");
        let mut e = d.clone();
        e.add_named("Spring", BKind::SpringDamper { k: 1.0, c: 0.0, l0: 0.0 }, [0.0, 0.0]);
        wire(&mut e, "BodyA", "R", "Spring", "B");
        wire(&mut e, "BodyB", "R", "Spring", "F");
        let s = between(&e, &[id("FA")], &[id("B")]);
        assert!(s.contains(&id("A")) && s.contains(&id("B")) && s.contains(&id("BodyB")) && !s.contains(&id("FB")));
    }

    /// Every example, lab and template: the picture has its input and its output, for both choices, and what the
    /// input acts on answers to it.
    #[test]
    fn every_example_has_its_marks() {
        for (sec, name, d) in scape::gallery() {
            let mut p = pick_of(&d);
            if p.whole_possible() {
                let (ins, outs) = (p.ins.clone(), p.outs.clone());
                let pic = p.make_picture(PageUse::All, true).unwrap();
                assert!(pic.ins.len() == ins.len() && pic.outs.len() == outs.len(), "{sec} {name}: {ins:?} {:?} {outs:?} {:?}", pic.ins, pic.outs);
                assert!(pic.outs.iter().all(|m| m.port.is_some()), "{sec} {name}: {:?}", pic.outs);
                let marked = pic.ins.iter().chain(&pic.outs).all(|m| pic.strong.contains(&m.block));
                assert_eq!(marked, pic.reaches, "{sec} {name}");
                if !pic.reaches {
                    println!("{sec} | {name}: {ins:?} does not act on {outs:?}");
                }
            }
            let (i, o) = p.plant.names();
            if !i.is_empty() && !o.is_empty() {
                let pic = p.make_picture(PageUse::All, false).unwrap();
                assert!(pic.ins.len() == 1 && !pic.strong.is_empty(), "{sec} {name}: {i:?} {:?}", pic.ins);
                if pic.outs.is_empty() {
                    println!("{sec} | {name}: no mark for the plant's output {:?}", o.get(p.plant.i_out));
                }
            }
        }
    }
}
