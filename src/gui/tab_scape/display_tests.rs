//! Display faults of 1.0.0-beta.11 that can be checked without looking: the window is drawn without a
//! screen and the texts and lines it painted are measured.
use super::*;

/// A painted text: where it is on the screen (turned text too) and what it says.
#[derive(Debug, Clone)]
struct Txt {
    r: Rect,
    s: String,
    turned: bool,
}

#[derive(Default)]
struct Painted {
    texts: Vec<Txt>,
    /// the points of every polyline of more than two points (the plots' curves)
    curves: Vec<Vec<Pos2>>,
}

fn collect(s: &egui::Shape, clip: Rect, out: &mut Painted) {
    match s {
        egui::Shape::Text(t) => {
            let size = t.galley.rect.size();
            // a y axis label is turned a quarter to the left about its top left corner
            let turned = t.angle.abs() > 0.1;
            let r = if turned { Rect::from_min_max(pos2(t.pos.x, t.pos.y - size.x), pos2(t.pos.x + size.y, t.pos.y)) }
                    else { t.galley.rect.translate(t.pos.to_vec2()) };
            if clip.intersects(r) {
                out.texts.push(Txt { r, s: t.galley.text().to_string(), turned });
            }
        }
        egui::Shape::Path(p) if p.points.len() > 2 => out.curves.push(p.points.iter().copied().filter(|p| clip.contains(*p)).collect()),
        egui::Shape::Vec(v) => v.iter().for_each(|s| collect(s, clip, out)),
        _ => {}
    }
}

struct Win {
    ctx: egui::Context,
    t: ScapeTab,
    s: Shared,
    size: Vec2,
    time: f64,
    seen: Painted,
}

impl Win {
    fn new(w: f32, h: f32) -> Win {
        use super::super::*;
        static K: std::sync::atomic::AtomicU32 = std::sync::atomic::AtomicU32::new(0);
        let dir = std::env::temp_dir().join(format!("kl_display_{}_{}", std::process::id(), K.fetch_add(1, Ordering::Relaxed)));
        std::fs::create_dir_all(&dir).unwrap();
        let ctx = egui::Context::default();
        theme::apply(&ctx, theme::Theme::Light);
        // the app's own fonts and spacing: widths decide what fits
        setup_fonts(&ctx);
        ctx.set_embed_viewports(true);
        let mut t = ScapeTab::new();
        t.scopes_float = false;
        let s = Shared { registry: common::Registry::new(dir), status: String::new(), to_editor: None, follow_builder: false, analysis_empty: true,
                         model: common::SharedModel::new(), pick: Default::default(), loop_spec: loop_diagram::LoopSpec::new(), julia: julia_run::JuliaHost::new(),
                         timing: loop_diagram::Timing::default(), link: Default::default(), app_req: vec![], open: [false; 3] };
        Win { ctx, t, s, size: vec2(w, h), time: 0.0, seen: Painted::default() }
    }

    /// Draw a few frames: of the whole Model Builder (`scopes` false), or of the Scopes alone.
    fn draw(&mut self, scopes: bool) {
        for _ in 0..8 {
            self.time += 0.02;
            let raw = egui::RawInput { time: Some(self.time), focused: true,
                                       screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), self.size)), ..Default::default() };
            let (t, s) = (&mut self.t, &mut self.s);
            let o = self.ctx.run_ui(raw, |ui| {
                if scopes {
                    egui::CentralPanel::default().show(ui, |ui| t.scopes_ui(ui));
                } else {
                    t.ui(ui, s);
                }
            });
            self.seen = Painted::default();
            for c in &o.shapes {
                collect(&c.shape, c.clip_rect, &mut self.seen);
            }
        }
    }

    fn text(&self, s: &str) -> Option<&Txt> {
        self.seen.texts.iter().find(|t| t.s == s)
    }

    /// The text `s` right of the Library (whose tiles carry block names and glyphs too).
    fn on_canvas(&self, s: &str) -> Option<&Txt> {
        self.seen.texts.iter().find(|t| t.s == s && t.r.left() > 300.0)
    }

    /// Scope results without a run: `scopes` of (name, [(signal, unit, samples)]) over `t`.
    fn results(&mut self, t: Vec<f64>, scopes: &[(&str, Vec<(&str, &str, Vec<f64>)>)]) {
        let scopes = scopes.iter().enumerate().map(|(i, (name, tr))| scape::ScopeData {
            block: i as u32 + 1, name: name.to_string(),
            traces: tr.iter().map(|x| (x.0.to_string(), x.1.to_string(), x.2.clone())).collect(),
            reference: vec![false; tr.len()] }).collect();
        self.t.diagram.stop_time = *t.last().unwrap();
        self.t.out = Some(scape::SimOut { t, scopes, ..Default::default() });
        self.t.ran = Some(normalized(&self.t.diagram));
        (self.t.show_scopes, self.t.scope_fresh) = (true, true);
    }
}

fn times() -> Vec<f64> {
    (0..=600).map(|i| i as f64 * 0.01).collect()
}

fn wave(f: f64) -> Vec<f64> {
    times().iter().map(|t| (f * t).sin()).collect()
}

/// C1: a name longer than a plot is high was printed over the Scope's title and the next plot's name.
#[test]
fn a_long_y_axis_name_stays_beside_its_own_plot() {
    let mut w = Win::new(1366.0, 560.0);
    w.results(times(), &[("Arm", vec![("RotaryPendulum.ArmAngle", "rad", wave(1.0))]),
                         ("Pendulum", vec![("RotaryPendulum.PendAngle", "rad", wave(2.0))]),
                         ("Torque", vec![("LQR", "", wave(3.0))])]);
    w.draw(true);
    let labels: Vec<&Txt> = w.seen.texts.iter().filter(|t| t.turned).collect();
    assert!(!labels.is_empty(), "{:?}", w.seen.texts);
    for (i, a) in labels.iter().enumerate() {
        for b in &w.seen.texts {
            if !std::ptr::eq(*a, b) && (b.turned || ["Arm", "Pendulum", "Torque", "✎ Edit plot…"].contains(&b.s.as_str())) {
                assert!(!a.r.shrink(0.5).intersects(b.r), "label {i} '{}' {:?} runs into '{}' {:?}", a.s, a.r, b.s, b.r);
            }
        }
    }
    // the legend keeps the full name
    assert!(w.seen.texts.iter().any(|t| !t.turned && t.s.contains("RotaryPendulum.PendAngle [rad]")), "{:?}", w.seen.texts);
}

/// C1: the shorter forms, in order.
#[test]
fn the_y_axis_name_is_shortened_by_steps() {
    let data = |name: &str, unit: &str| scape::ScopeData { block: 1, name: "S".into(), traces: vec![(name.into(), unit.into(), vec![])], reference: vec![false] };
    let st = scape::ScopeStyle::default();
    assert_eq!(ylabel_forms(&data("Rig.PendAngle", "rad"), &[0], &st), ["Rig.PendAngle [rad]", "PendAngle [rad]", "[rad]"]);
    assert_eq!(ylabel_forms(&data("Speed", ""), &[0], &st), ["Speed"]);
    // a name with a space is prose, and a number's point is not a path's
    assert_eq!(ylabel_forms(&data("speed vs. wind", "m"), &[0], &st), ["speed vs. wind [m]", "[m]"]);
}

/// A State Feedback whose states come from a subsystem with long names.
fn rig_with_feedback(t: &mut ScapeTab) -> (u32, u32) {
    let names = ["ArmAngle", "PendAngle", "ArmRate", "PendRate"];
    let mut inner = Diagram::default();
    for (i, n) in names.iter().enumerate() {
        let c = inner.add_named(&format!("c{i}"), BKind::Constant { v: 0.0 }, [0.0, i as f32 * 80.0]);
        let o = inner.add_named(n, BKind::Outport, [200.0, i as f32 * 80.0]);
        inner.connect(PortRef::new(c, "y"), PortRef::new(o, "u")).unwrap();
    }
    let sub = t.diagram.add_named("RotaryPendulum", BKind::Subsystem { inner, mask: None }, [0.0, 0.0]);
    let fb = t.diagram.add_named("LQR", BKind::StateFeedback { k: vec![1.0; 4], nbar: 1.0 }, [300.0, 0.0]);
    for (i, n) in names.iter().enumerate() {
        t.diagram.connect(PortRef::new(sub, n), PortRef::new(fb, &format!("x{}", i + 1))).unwrap();
    }
    (sub, fb)
}

/// C2: long signal names widened the Design K panel past the window's side panel, which lost its left edge.
#[test]
fn the_design_k_panel_stays_inside_the_side_panel() {
    let mut w = Win::new(1366.0, 1100.0);
    let (_, fb) = rig_with_feedback(&mut w.t);
    w.t.sel = Some(Sel::Block(fb));
    w.t.lqr = Some(LqrUi { block: fb, q: vec![1.0; 4], r: 1.0, track: Some(0),
                           result: Some(Err("x1 (RotaryPendulum.ArmAngle) does not reach the controller's output through blocks the design \
                                             can follow: wire each state straight from the plant".into())), scroll: false });
    w.draw(false);
    let left = w.on_canvas("State Feedback").expect("the properties panel").r.left();
    assert!(left > 900.0, "the panel's heading moved to {left}");
    for start in ["q1", "q4", "N makes follow r", "Design", "✖", "x1 = ", "R  (input u)", "Weights"] {
        let t = w.seen.texts.iter().find(|t| t.s.starts_with(start)).unwrap_or_else(|| panic!("no '{start}': {:?}", w.seen.texts));
        assert!(t.r.left() >= left - 2.0 && t.r.right() <= 1366.0, "'{}' at {:?}, panel from {left}", t.s, t.r);
    }
}

/// C3: the unit given to a controller's output reaches the Scope (and its CSV), for every controller.
#[test]
fn a_controllers_output_unit_reaches_the_scope() {
    for (file, unit) in [(include_str!("../../../toolboxes/Course rigs/examples/Rotary pendulum with LQR.kinetus"), "N·m"),
                         (include_str!("../../../toolboxes/Course rigs/examples/MinSeg balances with LQR.kinetus"), "V")] {
        let (_, d) = scape::from_json(file, "example").unwrap();
        let scopes = d.empty_scopes();
        let got: Vec<&str> = scopes.iter().flat_map(|s| &s.traces).filter(|t| t.0 == "LQR").map(|t| t.1.as_str()).collect();
        assert_eq!(got, [unit], "{scopes:?}");
    }
    for kind in [BType::Pid, BType::LeadLag, BType::StateFeedback, BType::Mpc, BType::StateMpc, BType::Relay] {
        let mut d = Diagram::default();
        let c = d.add_named("C", kind.default_kind(), [0.0, 0.0]);
        d.block_mut(c).unwrap().unit = "V".into();
        assert_eq!(d.port(&PortRef::new(c, "y")).unwrap().unit, "V", "{kind:?}");
        // the block's unit is not its inputs'
        for p in d.block(c).unwrap().kind.ports().iter().filter(|p| p.kind == PortKind::In) {
            assert_eq!(d.port(&PortRef::new(c, &p.name)).unwrap().unit, "", "{kind:?} {}", p.name);
        }
    }
}

/// C4: the states' names were written left of the block, across the wires into it.
#[test]
fn a_state_feedback_names_its_states_inside_the_block() {
    let mut w = Win::new(1366.0, 768.0);
    let (_, fb) = rig_with_feedback(&mut w.t);
    w.t.zoom = 1.0;
    w.draw(false);
    assert!(!w.seen.texts.iter().any(|t| t.s.starts_with("RotaryPendulum.")), "{:?}", w.seen.texts);
    let r = w.on_canvas("r").expect("the r port").r;
    let right = r.left() + w.t.diagram.block(fb).unwrap().width() * w.t.zoom - 7.0;
    for s in ["x1 ArmAngle", "x2 PendAngle", "x3 ArmRate", "x4 PendRate", "−K·x"] {
        let t = w.on_canvas(s).unwrap_or_else(|| panic!("no '{s}': {:?}", w.seen.texts));
        assert!(t.r.left() >= r.left() - 1.0 && t.r.right() <= right + 1.0, "'{s}' {:?} outside {} – {right}", t.r, r.left());
        // and nothing written over it (the block's own "y" included)
        for o in w.seen.texts.iter().filter(|o| o.s != s && o.r != t.r) {
            assert!(!o.r.shrink(1.0).intersects(t.r), "'{}' over '{s}'", o.s);
        }
    }
    // zoomed out: the port names alone
    w.t.zoom = 0.6;
    w.draw(false);
    assert!(w.text("x1").is_some() && !w.seen.texts.iter().any(|t| t.s.contains("ArmAngle") && t.s.starts_with("x1")), "{:?}", w.seen.texts);
}

#[test]
fn equal_short_names_keep_their_path() {
    let n = |v: &[&str]| super::super::common::short_names(&v.iter().map(|s| s.to_string()).collect::<Vec<_>>());
    assert_eq!(n(&["Car.q", "Cart.q", "Cart.w"]), ["Car.q", "Cart.q", "w"]);
    assert_eq!(n(&["A.Arm.q", "B.Arm.q"]), ["A.Arm.q", "B.Arm.q"]);
    assert_eq!(n(&["Rig.q", "Rig.q", "gain 0.5"]), ["q", "q", "gain 0.5"]);
}

/// The rows the toolbar takes: the texts above the first Scope's buttons, by height.
fn toolbar_rows(w: &Win) -> Vec<f32> {
    let plots = w.text("✎ Edit plot…").expect("a plot").r.top() - 4.0;
    let mut ys: Vec<f32> = w.seen.texts.iter().filter(|t| t.r.bottom() < plots && t.s != "Arm").map(|t| t.r.center().y).collect();
    ys.sort_by(f32::total_cmp);
    ys.dedup_by(|b, a| (*b - *a).abs() < 14.0);
    ys
}

/// C5: the toolbar took three rows, four when docked.
#[test]
fn the_scopes_toolbar_is_one_row_wide_and_two_narrow() {
    for float in [true, false] {
        // logical px: the Scopes' own window opens 900 wide (1350 px on a 150 % screen)
        for (width, most) in [(900.0, 1), (600.0, 2)] {
            let mut w = Win::new(width, 800.0);
            w.results(times(), &[("Arm", vec![("RotaryPendulum.ArmAngle", "rad", wave(1.0))]), ("Torque", vec![("LQR", "", wave(3.0))])]);
            w.t.name = "Rotary_pendulum_with_LQR".into();
            w.t.scopes_float = float;
            w.t.scope_cursors = 2;
            w.draw(true);
            let rows = toolbar_rows(&w);
            assert!(rows.len() <= most, "float {float}, {width} px: {} rows at {rows:?}: {:?}", rows.len(), w.seen.texts);
            for s in ["▶ Run", "■ Stop", "⤢ Autoscale", "📍 Cursors", "🔍+", "🔍−", "⧉ Separate windows"] {
                let t = w.text(s).unwrap_or_else(|| panic!("no '{s}' at {width}"));
                assert!(t.r.right() <= width, "'{s}' cut off at {:?}", t.r);
            }
        }
    }
}

/// C5: "Show all" and the replay's time came and went in the toolbar, whose second row moved the plots.
#[test]
fn a_replay_does_not_move_the_plots() {
    for (float, width, cursors) in [(true, 900.0, 0), (true, 900.0, 2), (false, 900.0, 2), (false, 600.0, 0)] {
        let mut w = Win::new(width, 800.0);
        w.results(times(), &[("Arm", vec![("RotaryPendulum.ArmAngle", "rad", wave(1.0))]), ("Torque", vec![("LQR", "", wave(3.0))])]);
        (w.t.scopes_float, w.t.scope_cursors) = (float, cursors);
        w.draw(true);
        let places = |w: &Win| -> Vec<f32> { w.seen.texts.iter().filter(|t| t.s == "✎ Edit plot…" || t.s == "t [s]").map(|t| t.r.top()).collect() };
        let (rows, before) = (toolbar_rows(&w).len(), places(&w));
        w.t.reveal = Some(std::time::Instant::now());
        (w.t.reveal_t0, w.t.reveal_view) = (0.5, false);
        w.draw(true);
        assert!(w.text("⏭ Show all").is_some() && w.seen.texts.iter().any(|t| t.s.starts_with("● t = ")), "{:?}", w.seen.texts);
        assert_eq!((toolbar_rows(&w).len(), places(&w)), (rows, before), "float {float}, {width} px, {cursors} cursors");
    }
}

/// C6: a corner is free when no piece of a line is in it, for few samples or very many.
#[test]
fn free_corners_see_edges_and_long_runs() {
    use egui_plot::Corner as C;
    for n in [11usize, 200_001] {
        let t: Vec<f64> = (0..n).map(|i| 10.0 * i as f64 / (n - 1) as f64).collect();
        // a step up in the middle: only the top left and the bottom right are empty
        let y: Vec<f64> = t.iter().map(|t| if *t > 5.0 { 1.0 } else { 0.0 }).collect();
        assert!(free_corners(&[(&t, &y)], 10.0, None, 0.3, 0.3) == [C::LeftTop, C::RightBottom], "{n}");
        // so wide that the step's edge runs through it
        assert!(free_corners(&[(&t, &y)], 10.0, None, 0.6, 0.3).is_empty(), "{n}");
        // one sample's spike
        let mut s = vec![0.0; n];
        s[n - 2] = 1.0;
        assert!(free_corners(&[(&t, &s)], 10.0, None, 0.3, 0.3) == [C::LeftTop], "{n}");
    }
}

/// C6: with no corner free of data the legend was drawn over the curves.
#[test]
fn a_legend_without_a_free_corner_goes_above_the_plot() {
    let names = ["BallAndPlate.BallX", "BallAndPlate.BallY", "BallAndPlate.TiltX", "BallAndPlate.TiltY"];
    let mut w = Win::new(1100.0, 600.0);
    let traces = names.iter().enumerate().map(|(i, n)| (*n, "m", wave(7.0 + i as f64))).collect();
    w.results(times(), &[("Ball", traces)]);
    w.draw(true);
    let entries = |w: &Win| -> Vec<Rect> {
        names.iter().map(|n| w.seen.texts.iter().find(|t| !t.turned && t.s.contains(n)).unwrap_or_else(|| panic!("no {n}: {:?}", w.seen.texts)).r).collect()
    };
    let before = entries(&w);
    assert!(w.seen.curves.iter().any(|c| c.len() > 100), "no curve drawn");
    for (n, r) in names.iter().zip(&before) {
        for c in &w.seen.curves {
            assert!(!c.iter().any(|p| r.contains(*p)), "the legend entry {n} at {r:?} covers a curve");
        }
    }
    // and it stays there while the run is replayed
    w.t.reveal = Some(std::time::Instant::now());
    (w.t.reveal_t0, w.t.reveal_view) = (0.5, false);
    w.draw(true);
    assert_eq!(entries(&w), before);
}
