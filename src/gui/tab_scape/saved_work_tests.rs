//! Work that must not be lost (bug hunt of 1.0.0-beta.9): the window is driven frame by frame with
//! clicks and keys.
use super::*;

fn shapes_text(s: &egui::Shape, out: &mut Vec<(Rect, String)>) {
    match s {
        egui::Shape::Text(t) => out.push((t.galley.rect.translate(t.pos.to_vec2()), t.galley.text().to_string())),
        egui::Shape::Vec(v) => v.iter().for_each(|s| shapes_text(s, out)),
        _ => {}
    }
}

struct Rig {
    ctx: egui::Context,
    t: ScapeTab,
    s: Shared,
    time: f64,
    texts: Vec<(Rect, String)>,
}

impl Rig {
    fn new() -> Rig {
        use super::super::*;
        let ctx = egui::Context::default();
        theme::apply(&ctx, theme::Theme::Light);
        ctx.set_embed_viewports(true);
        let mut t = ScapeTab::new();
        t.scopes_float = false;
        let s = Shared { registry: common::Registry::new(dir("list")), status: String::new(), to_editor: None, follow_builder: false, analysis_empty: true,
                         model: common::SharedModel::new(), pick: Default::default(), loop_spec: loop_diagram::LoopSpec::new(), julia: julia_run::JuliaHost::new(),
                         timing: loop_diagram::Timing::default(), link: Default::default(), app_req: vec![], open: [false; 3] };
        let mut r = Rig { ctx, t, s, time: 0.0, texts: vec![] };
        r.n(4);
        r
    }
    fn f(&mut self, events: Vec<egui::Event>, modifiers: egui::Modifiers) {
        self.time += 0.02;
        let raw = egui::RawInput { events, modifiers, time: Some(self.time), focused: true,
                                   screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(1366.0, 768.0))), ..Default::default() };
        let (t, s) = (&mut self.t, &mut self.s);
        let o = self.ctx.run_ui(raw, |ui| t.ui(ui, s));
        self.texts.clear();
        for c in &o.shapes {
            shapes_text(&c.shape, &mut self.texts);
        }
    }
    fn n(&mut self, k: usize) {
        for _ in 0..k {
            self.f(vec![], egui::Modifiers::NONE);
        }
    }
    fn click(&mut self, p: Pos2) {
        let b = |pressed| egui::Event::PointerButton { pos: p, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
        self.f(vec![egui::Event::PointerMoved(p)], egui::Modifiers::NONE);
        self.n(1);
        self.f(vec![b(true)], egui::Modifiers::NONE);
        self.f(vec![b(false)], egui::Modifiers::NONE);
        self.n(25);
    }
    /// The last text drawn that is `s`, right of `x`.
    fn find(&self, s: &str, x: f32) -> Option<Pos2> {
        self.texts.iter().rfind(|t| t.1 == s && t.0.min.x > x).map(|t| t.0.center())
    }
    fn key(&mut self, key: egui::Key, m: egui::Modifiers) {
        self.f(vec![egui::Event::Key { key, physical_key: None, pressed: true, repeat: false, modifiers: m }], m);
    }
}

fn dir(n: &str) -> std::path::PathBuf {
    use std::sync::atomic::AtomicU32;
    static K: AtomicU32 = AtomicU32::new(0);
    let d = std::env::temp_dir().join(format!("kl_work_{}_{}_{n}", std::process::id(), K.fetch_add(1, Ordering::Relaxed)));
    std::fs::create_dir_all(&d).unwrap();
    d
}

fn gain(name: &str) -> Diagram {
    let mut d = Diagram::default();
    d.add_named(name, BKind::Gain { k: 1.0 }, [0.0, 0.0]);
    d
}

/// Constant → Scope and To File.
fn logged(v: f64, scope: &str, stop: f64) -> Diagram {
    let mut d = Diagram { stop_time: stop, timestep: 1e-4, ..Default::default() };
    let a = d.add_named("Src", BKind::Constant { v }, [0.0, 0.0]);
    let s = d.add_named(scope, BKind::Scope { n: 1 }, [200.0, 0.0]);
    let f = d.add_named("Log", BType::ToFile.default_kind(), [200.0, 100.0]);
    if let BKind::ToFile { file, .. } = &mut d.block_mut(f).unwrap().kind {
        *file = "out.csv".into();
    }
    d.wires.push(scape::Wire::new(PortRef::new(a, "y"), PortRef::new(s, "in1")));
    d.wires.push(scape::Wire::new(PortRef::new(a, "y"), PortRef::new(f, "u")));
    d
}

/// A1: opening another model stops the run; nothing of it reaches the new model or its folder.
#[test]
fn opening_a_model_stops_the_run_before() {
    let d = dir("run");
    let p = d.join("second.kinetus");
    scape::save_file(&p, "second", &logged(222.0, "ScopeSecond", 1.0)).unwrap();
    let mut r = Rig::new();
    r.t.diagram = logged(111.0, "ScopeFirst", 150.0);
    r.t.dirty = true;
    r.n(3);
    r.t.run_requested = true;
    r.n(2);
    let cancel = r.t.job.as_ref().expect("running").cancel.clone();
    r.t.open_path(&p);
    assert!(cancel.load(Ordering::Relaxed), "the run (and an Arduino's outputs) is told to stop");
    assert!(!r.t.running());
    std::thread::sleep(std::time::Duration::from_millis(300));
    r.n(3);
    assert!(r.t.out.is_none() && !d.join("out.csv").exists(), "{:?}", r.t.msg);
    // the new model still runs, and writes its own file
    r.t.run_requested = true;
    r.n(2);
    for _ in 0..500 {
        if !r.t.running() {
            break;
        }
        std::thread::sleep(std::time::Duration::from_millis(10));
        r.n(1);
    }
    assert_eq!(r.t.out.as_ref().unwrap().scopes[0].name, "ScopeSecond");
    assert!(std::fs::read_to_string(d.join("out.csv")).unwrap().contains("222"));
}

/// A5: undo goes back to the model opened before, with its own name and file: Save writes that one.
#[test]
fn undo_past_an_open_brings_the_file_back_too() {
    let d = dir("undo");
    let (pa, pb) = (d.join("A.kinetus"), d.join("B.kinetus"));
    scape::save_file(&pa, "A", &gain("OnlyInA")).unwrap();
    scape::save_file(&pb, "B", &gain("OnlyInB")).unwrap();
    let mut r = Rig::new();
    r.t.open_path(&pa);
    r.n(2);
    r.t.open_path(&pb);
    r.n(2);
    r.t.diagram.stop_time = 7.0;
    r.n(2);
    r.t.undo();
    r.n(2);
    assert_eq!((r.t.name.as_str(), r.t.file.as_ref()), ("B", Some(&pb)), "the change in B first");
    assert!(!r.t.modified());
    r.t.undo();
    r.n(2);
    assert_eq!((r.t.name.as_str(), r.t.file.as_ref()), ("A", Some(&pa)));
    assert!(!r.t.modified(), "A as it was opened");
    r.t.save_in_place(&mut r.s);
    assert!(std::fs::read_to_string(&pb).unwrap().contains("OnlyInB"));
    assert!(std::fs::read_to_string(&pa).unwrap().contains("OnlyInA"));
    // and forward again
    r.t.redo();
    r.n(2);
    assert_eq!((r.t.name.as_str(), r.t.file.as_ref()), ("B", Some(&pb)));
    assert!(r.t.diagram.by_name("OnlyInB").is_some());
    r.t.redo();
    assert_eq!(r.t.diagram.stop_time, 7.0);
    // two files with the same diagram are two models all the same
    let pc = d.join("C.kinetus");
    scape::save_file(&pc, "C", &gain("OnlyInA")).unwrap();
    let mut t = ScapeTab::new();
    t.open_path(&pa);
    t.history.commit(&t.diagram);
    t.open_path(&pc);
    t.history.commit(&t.diagram);
    t.undo();
    assert_eq!(t.file.as_ref(), Some(&pa));
}

/// A6: Blank model and Your models in the system list ask before they replace changed work.
#[test]
fn a_new_model_asks_to_save_first() {
    for card in ["Blank model", "mine"] {
        let mut r = Rig::new();
        r.s.registry.add("mine", "<mujoco/>", None).unwrap();
        scape::save_file(&r.s.registry.dir.join("mine.kinetus"), "mine", &gain("Mine")).unwrap();
        r.t.diagram = gain("Work");
        r.n(3);
        assert!(r.t.modified());
        r.t.show_gallery(0);
        r.n(6);
        // the row of saved models is below the cards: call it as its button does
        if card == "mine" {
            assert!(!r.t.open_saved(&r.s.registry.dir.join("mine.kinetus"), true));
        } else {
            let p = r.find(card, 0.0).unwrap();
            r.click(p);
        }
        assert!(r.t.ask.is_some(), "{card}: the Save question");
        assert!(r.t.diagram.by_name("Work").is_some(), "{card}: nothing replaced yet");
        // Don't save
        let p = r.t.ask.take().unwrap();
        r.t.run_pending(p, &mut r.s);
        assert!(r.t.diagram.by_name("Work").is_none() && r.t.file.is_none(), "{card}");
        assert_eq!(r.t.diagram.by_name("Mine").is_some(), card == "mine");
    }
}

/// A3: a small value is shown as it is, and a click into the field and out again changes nothing.
#[test]
fn a_click_in_a_field_keeps_the_value() {
    for v in [4.7e-6, 1.0 / 3.0, 0.0123456, 1234.56789, 0.5] {
        let mut r = Rig::new();
        let c = r.t.diagram.add_named("C1", BKind::Capacitor { c: v, v0: 0.0 }, [0.0, 0.0]);
        r.t.dirty = true;
        r.n(3);
        r.t.sel = Some(Sel::Block(c));
        r.n(4);
        let unit = r.texts.iter().find(|t| t.0.min.x > 940.0 && t.1.trim_end().ends_with('F') && t.0.width() < 90.0).expect("the field").clone();
        let row: String = r.texts.iter().filter(|t| t.0.min.x > 940.0 && (t.0.center().y - unit.0.center().y).abs() < 8.0).map(|t| t.1.clone()).collect();
        if v == 4.7e-6 {
            assert!(row.contains("4.7e-6"), "{row}");
        }
        let val = |r: &Rig| match r.t.diagram.block(c).unwrap().kind { BKind::Capacitor { c, .. } => c, _ => f64::NAN };
        r.click(unit.0.left_center() + vec2(-8.0, 0.0));
        assert!(r.ctx.memory(|m| m.focused()).is_some(), "the field is being edited");
        r.click(pos2(500.0, 600.0));
        assert_eq!(val(&r), v, "{row}");
    }
    // typed text still counts, also the number shown
    let mut v = 0.0123456;
    let ctx = egui::Context::default();
    let mut id = None;
    let mut frame = |ev: Vec<egui::Event>, v: &mut f64, focus: bool| {
        let m = if ev.iter().any(|e| matches!(e, egui::Event::Key { key: egui::Key::A, .. })) { egui::Modifiers::COMMAND } else { egui::Modifiers::NONE };
        let raw = egui::RawInput { events: ev, modifiers: m, focused: true, screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(300.0, 200.0))), ..Default::default() };
        let _ = ctx.run_ui(raw, |ui| {
            let r = ui.add(super::super::common::exact_num(egui::DragValue::new(v).max_decimals(5)));
            if focus {
                r.request_focus();
            }
            id = Some(r.id);
        });
    };
    frame(vec![], &mut v, true);
    frame(vec![], &mut v, false);
    frame(vec![egui::Event::Key { key: egui::Key::A, physical_key: None, pressed: true, repeat: false, modifiers: egui::Modifiers::COMMAND }], &mut v, false);
    frame(vec![egui::Event::Text("2.5e-7".into())], &mut v, false);
    frame(vec![egui::Event::Key { key: egui::Key::Enter, physical_key: None, pressed: true, repeat: false, modifiers: Default::default() }], &mut v, false);
    frame(vec![], &mut v, false);
    assert_eq!(v, 2.5e-7);
    // the time fields
    use super::super::common::num_text;
    assert_eq!([num_text(4.7e-6, 0..=5), num_text(0.0123456, 0..=5), num_text(0.5, 0..=5), num_text(0.0, 0..=5), num_text(-2.5e-9, 0..=5),
                num_text(1.0 / 3.0, 0..=5), num_text(9.80665, 0..=6)].map(|s| s.replace('−', "-")),
               ["4.7e-6", "0.0123456", "0.5", "0", "-2.5e-9", "0.33333", "9.80665"]);
}

/// A4: a block in a subsystem with the id of a block outside shows and changes its own values.
#[test]
fn blocks_with_the_same_id_keep_their_own_fields() {
    let mut r = Rig::new();
    let mut inner = Diagram::default();
    // the first free id of the canvas (a new model's differs from an empty subsystem's)
    inner.next_id = r.t.diagram.next_id;
    let i = inner.add_named("InnerTF", BKind::TransferFcn { num: vec![7.0], den: vec![1.0, 77.0] }, [0.0, 0.0]);
    let o = r.t.diagram.add_named("OuterTF", BKind::TransferFcn { num: vec![1.0], den: vec![1.0, 2.0, 3.0] }, [0.0, 0.0]);
    assert_eq!(i, o);
    let s = r.t.diagram.add_named("Sub", BKind::Subsystem { inner, mask: None }, [200.0, 0.0]);
    r.t.dirty = true;
    r.n(3);
    r.t.sel = Some(Sel::Block(o));
    r.n(3);
    assert!(r.find("1 2 3", 900.0).is_some());
    r.t.open_sub(s);
    r.t.sel = Some(Sel::Block(i));
    r.n(3);
    assert!(r.find("1 2 3", 900.0).is_none());
    let p = r.find("1 77", 900.0).expect("its own denominator");
    r.click(p);
    r.key(egui::Key::End, egui::Modifiers::NONE);
    r.f(vec![egui::Event::Text(" 4".into())], egui::Modifiers::NONE);
    r.n(3);
    assert!(matches!(&r.t.cur().block(i).unwrap().kind, BKind::TransferFcn { den, .. } if *den == [1.0, 77.0, 4.0]));
    assert_eq!(r.t.cur().block(i).unwrap().name, "InnerTF");
}

/// A7: a model written by hand under the name of a saved diagram: the diagram is kept.
#[test]
fn the_system_list_never_deletes_a_diagram() {
    let mut r = Rig::new();
    let dir = r.s.registry.dir.clone();
    let p = dir.join("robot.kinetus");
    let kept = |d: &std::path::Path| std::fs::read_dir(d).unwrap().flatten().map(|e| e.file_name().to_string_lossy().to_string())
        .filter(|n| n.contains(".bak")).count();
    scape::save_file(&p, "robot", &gain("Drawn")).unwrap();
    let k = r.s.registry.add("robot", "<mujoco/>", None).unwrap();
    assert_eq!(k, [dir.join("robot.kinetus.bak")]);
    assert!(!p.exists() && std::fs::read_to_string(&k[0]).unwrap().contains("Drawn"));
    // Remove from list too, beside the first backup
    scape::save_file(&p, "robot", &gain("Second")).unwrap();
    assert_eq!(r.s.registry.remove("robot").unwrap(), [dir.join("robot.kinetus.bak2")]);
    assert_eq!(kept(&dir), 2);
    // File ▸ Add to system list of the diagram itself, twice: no backups of its own copy
    r.t.diagram = gain("Mine");
    r.t.name = "mine".into();
    r.t.xml = Some("<mujoco/>".into());
    r.t.add_to_list(&mut r.s);
    r.t.add_to_list(&mut r.s);
    assert!(dir.join("mine.kinetus").exists());
    assert_eq!(kept(&dir), 2);
    // another model's diagram of that name is kept
    r.t.diagram = gain("Other");
    r.t.add_to_list(&mut r.s);
    assert_eq!(kept(&dir), 3);
}

/// A12: an autosave that cannot be read is not "recovered", and autosaves on offer are not written over.
#[test]
fn recovery_says_when_it_failed() {
    let d = dir("recover");
    let bad = d.join("bad.kinetus");
    std::fs::write(&bad, "{ not json").unwrap();
    let mut t = ScapeTab::new();
    assert!(!t.recover(&bad));
    assert!(!t.msg.as_ref().unwrap().0 && t.open_error().is_some());
    let waiting = d.join("my_model.kinetus");
    scape::save_file(&waiting, "my_model", &gain("Waiting")).unwrap();
    t.diagram = gain("Now");
    let p = t.autosave(&d, std::slice::from_ref(&waiting)).unwrap();
    assert_eq!(p, d.join("my_model_2.kinetus"));
    assert!(std::fs::read_to_string(&waiting).unwrap().contains("Waiting"));
    assert!(t.recover(&waiting));
    assert!(t.diagram.by_name("Waiting").is_some() && t.file.is_none() && t.modified());
}

/// A10, A11: every model and block keeps its own Julia Function code.
#[test]
fn julia_function_code_follows_its_block() {
    // (the scripts folder is the user's own without this)
    if std::env::var_os("MUJOCO_LAB_MODELS").is_none() {
        eprintln!("not tested: MUJOCO_LAB_MODELS is not set");
        return;
    }
    let scripts = super::super::tab_julia::script_folder();
    let m = format!("jc{}", std::process::id());
    let file = |n: &str| scripts.join(format!("{m}{n}.jl"));
    let read = |n: &str| std::fs::read_to_string(file(n)).unwrap_or_default();
    let jf = || BKind::JuliaFcn { n_in: 1, n_out: 1 };
    let mut r = Rig::new();
    r.t.name = m.clone();
    let id = r.t.diagram.add_named("Fn", jf(), [0.0, 0.0]);
    r.n(3);
    std::fs::write(file("_Fn"), "one").unwrap();
    // a new model does not take it over
    let names: Vec<String> = std::fs::read_dir(&scripts).unwrap().flatten().map(|e| e.file_name().to_string_lossy().to_string()).collect();
    assert_eq!(scape::free_model_name(&m, &names), format!("{m}2"));
    assert_eq!(scape::free_model_name("my_model", &["my_model_controller.jl".into(), "My_Model_run.jl".into(),
        "my_model_linear.jl".into(), "my_model_scope_plot.jl".into()]), "my_model");
    assert_eq!(scape::free_model_name("my_model", &["My_model_Fn.jl".into(), "my_model2_Fn.jl".into()]), "my_model3");
    // the block renamed, then the model
    r.t.diagram.block_mut(id).unwrap().name = "Ctl".into();
    r.n(3);
    assert_eq!(read("_Ctl"), "one");
    std::fs::write(file("_Ctl"), "two").unwrap();
    r.t.name = format!("{m}b");
    r.n(3);
    assert_eq!(read("b_Ctl"), "two");
    // a name whose code is another model's: that file stays as it is, with a message
    std::fs::write(file("x_Ctl"), "of x").unwrap();
    r.t.name = format!("{m}x");
    r.n(3);
    assert_eq!(read("x_Ctl"), "of x");
    assert!(r.t.msg.as_ref().is_some_and(|m| !m.0 && m.1.contains("another model's code")), "{:?}", r.t.msg);
    r.t.name = format!("{m}b");
    r.n(3);
    // Save as a copy: its own code from then on, the original untouched
    let d = dir("copy");
    r.t.save_to(&d.join(format!("{m}b.kinetus")));
    r.t.save_to(&d.join(format!("{m}c.kinetus")));
    assert_eq!(r.t.name, format!("{m}c"));
    assert_eq!(read("c_Ctl"), "two");
    std::fs::write(file("c_Ctl"), "three").unwrap();
    assert_eq!(read("b_Ctl"), "two");
    // grouped into a subsystem: the name the controller includes
    r.n(2);
    r.t.multi = vec![id];
    r.t.group_selected();
    r.n(3);
    let files = r.t.code_files();
    assert_eq!(files.len(), 1);
    let (path, f) = files.iter().next().unwrap();
    assert_eq!(path.len(), 2);
    assert_ne!(*f, file("c_Ctl"));
    assert_eq!(std::fs::read_to_string(f).unwrap(), "three");
    let ctl = r.t.diagram.julia_controller(&r.t.name).unwrap_or_default();
    assert!(ctl.contains(&*f.file_name().unwrap().to_string_lossy()), "the controller includes {f:?}");
    // a block called Controller never shares the file KinetusLab writes
    assert_eq!(scape::julia_fcn_file("m", "Controller"), "m_Controller_fcn.jl");
    assert_eq!(scape::julia_fcn_file("m", "run"), "m_run_fcn.jl");
    assert_eq!(scape::julia_fcn_file("m", "My ctrl"), "m_My_ctrl.jl");
    for e in std::fs::read_dir(&scripts).unwrap().flatten().filter(|e| e.file_name().to_string_lossy().starts_with(&m)) {
        let _ = std::fs::remove_file(e.path());
    }
}

/// Two model files of one name in different folders (week1\pendulum, week2\pendulum) keep their own Julia
/// Function code: opened, reopened, saved, moved, copied, and with a block added later.
#[test]
fn model_files_of_one_name_keep_their_own_code() {
    // (the scripts folder is the user's own without this)
    if std::env::var_os("MUJOCO_LAB_MODELS").is_none() {
        eprintln!("not tested: MUJOCO_LAB_MODELS is not set");
        return;
    }
    let scripts = super::super::tab_julia::script_folder();
    let m = format!("tw{}", std::process::id());
    let model = |x: f32| {
        let mut d = scape::blank();
        d.add_named("Fn", BKind::JuliaFcn { n_in: 1, n_out: 1 }, [x, 0.0]);
        d
    };
    let root = dir("weeks");
    let at = |w: &str| {
        std::fs::create_dir_all(root.join(w)).unwrap();
        root.join(w).join(format!("{m}.kinetus"))
    };
    let (w1, w2) = (at("week1"), at("week2"));
    scape::save_file(&w1, &m, &model(0.0)).unwrap();
    scape::save_file(&w2, &m, &model(50.0)).unwrap();
    let code = |r: &Rig| r.t.code_files().into_values().next().expect("a code file");
    let read = |r: &Rig| std::fs::read_to_string(code(r)).unwrap_or_default();
    let open = |r: &mut Rig, p: &std::path::Path| {
        r.t.open_path(p);
        r.n(3);
        assert!(!r.t.modified(), "opening {} changes nothing to save", p.display());
    };
    std::fs::write(scripts.join(format!("{m}_Fn.jl")), "week 1").unwrap();

    let mut r = Rig::new();
    open(&mut r, &w1);
    assert_eq!(code(&r), scripts.join(format!("{m}_Fn.jl")));
    // the second one starts from a copy, says so, and its controller includes that copy
    open(&mut r, &w2);
    assert_ne!(code(&r), scripts.join(format!("{m}_Fn.jl")), "week 2 uses week 1's file");
    assert_eq!(read(&r), "week 1");
    let msg = r.t.msg.clone().unwrap();
    assert!(msg.0 && msg.1.contains("week1") && msg.1.contains(&r.t.name), "{msg:?}");
    let ctl = r.t.diagram.julia_controller(&r.t.name).unwrap_or_default();
    assert!(ctl.contains(&*code(&r).file_name().unwrap().to_string_lossy()));
    std::fs::write(code(&r), "week 2").unwrap();
    // each has its own again, also after a restart, without saving the model
    open(&mut r, &w1);
    assert_eq!(read(&r), "week 1");
    r = Rig::new();
    open(&mut r, &w2);
    assert_eq!(read(&r), "week 2");
    // week 2 moved before it was ever saved, then saved and moved
    let w2b = at("week2b");
    std::fs::rename(&w2, &w2b).unwrap();
    open(&mut r, &w2b);
    assert_eq!(read(&r), "week 2");
    r.t.save_to(&w2b);
    open(&mut r, &w2b);
    assert_eq!(read(&r), "week 2");
    let w2c = at("week2c");
    std::fs::rename(&w2b, &w2c).unwrap();
    open(&mut r, &w2c);
    assert_eq!(read(&r), "week 2");
    // week 1 moved keeps its name and code
    let w1b = at("week1b");
    std::fs::rename(&w1, &w1b).unwrap();
    open(&mut r, &w1b);
    assert_eq!((read(&r).as_str(), r.t.name.as_str()), ("week 1", m.as_str()));
    // Save as under the same file name in another folder: a copy of its own
    let w3 = at("week3");
    let said = r.t.save_to(&w3);
    r.n(3);
    assert!(said.contains(&r.t.name) && r.t.name != m, "{said}");
    assert_eq!(read(&r), "week 1");
    std::fs::write(code(&r), "week 3").unwrap();
    open(&mut r, &w1b);
    assert_eq!(read(&r), "week 1");
    open(&mut r, &w2c);
    assert_eq!(read(&r), "week 2");
    open(&mut r, &w3);
    assert_eq!(read(&r), "week 3");
    // a file copied in Windows: starts from the code of the one it is a copy of
    let w4 = at("week4");
    std::fs::copy(&w2c, &w4).unwrap();
    open(&mut r, &w4);
    assert_eq!(read(&r), "week 2");
    std::fs::write(code(&r), "week 4").unwrap();
    open(&mut r, &w2c);
    assert_eq!(read(&r), "week 2");
    // undo back to the model opened before, and redo
    open(&mut r, &w1b);
    open(&mut r, &w4);
    r.t.undo();
    r.n(3);
    assert_eq!(read(&r), "week 1");
    r.t.redo();
    r.n(3);
    assert_eq!(read(&r), "week 4");
    open(&mut r, &w4);
    assert_eq!(read(&r), "week 4");
    // a Julia Function block added to a model without one: a new template, not another model's code
    let w5 = at("week5");
    scape::save_file(&w5, &m, &scape::blank()).unwrap();
    open(&mut r, &w5);
    r.t.diagram.add_named("Fn", BKind::JuliaFcn { n_in: 1, n_out: 1 }, [0.0, 0.0]);
    r.n(3);
    assert!(!code(&r).exists(), "{}", code(&r).display());
    open(&mut r, &w1b);
    assert_eq!(read(&r), "week 1");
    for e in std::fs::read_dir(&scripts).unwrap().flatten().filter(|e| e.file_name().to_string_lossy().starts_with(&m)) {
        let _ = std::fs::remove_file(e.path());
    }
}

/// B12: a Transfer Fcn's coefficients take expressions, also of a parameter, and keep them; a text that
/// does not evaluate is said to be wrong, and the block keeps its coefficients.
#[test]
fn coefficients_take_expressions() {
    let mut r = Rig::new();
    r.t.diagram.params.push(scape::MaskParam { name: "K".into(), value: 3.0, ..Default::default() });
    let c = r.t.diagram.add_named("G", BKind::TransferFcn { num: vec![1.0], den: vec![1.0, 77.0] }, [0.0, 0.0]);
    r.t.dirty = true;
    r.n(3);
    r.t.sel = Some(Sel::Block(c));
    r.n(3);
    let p = r.find("1 77", 900.0).expect("the denominator");
    r.click(p);
    r.key(egui::Key::End, egui::Modifiers::NONE);
    let den = |r: &Rig| match &r.t.diagram.block(c).unwrap().kind { BKind::TransferFcn { den, .. } => den.clone(), _ => vec![] };
    r.f(vec![egui::Event::Text(" 2*pi K/2".into())], egui::Modifiers::NONE);
    r.n(3);
    assert_eq!(den(&r), [1.0, 77.0, std::f64::consts::TAU, 1.5]);
    let ex = r.t.diagram.block(c).unwrap().exprs.clone();
    assert_eq!(ex.get("Denominator coefficient 4").map(|s| s.as_str()), Some("K/2"), "{ex:?}");
    r.f(vec![egui::Event::Text(" Q".into())], egui::Modifiers::NONE);
    r.n(3);
    assert_eq!(den(&r).len(), 4);
    assert!(r.texts.iter().any(|t| t.1.contains("'Q' is not a parameter")), "{:?}", r.texts.iter().map(|t| &t.1).filter(|t| t.contains("Denom")).collect::<Vec<_>>());
    // the block shown again: the expressions, not their values
    r.t.sel = None;
    r.n(2);
    r.t.edits.clear();
    r.t.sel = Some(Sel::Block(c));
    r.n(3);
    assert!(r.find("1 77 2*pi K/2", 900.0).is_some());
    let v = |s: &str| parse_coefs(s, &[("K".into(), 3.0)]).map(|v| v.iter().map(|c| c.0).collect::<Vec<_>>());
    assert_eq!(v("[1, K + 1, -2]"), Ok(vec![1.0, 4.0, -2.0]));
    assert_eq!(v("1 -2e-3"), Ok(vec![1.0, -2e-3]));
    assert!(v("K + 1").unwrap_err().contains("without spaces"));
    assert!(v("0 0").is_err() && v("").is_err());
}

/// B13: a stop time above 600 s stays as it is in the file.
#[test]
fn a_long_stop_time_is_kept() {
    let mut r = Rig::new();
    let p = dir("long").join("long.kinetus");
    let mut d = Diagram { stop_time: 3600.0, timestep: 0.01, ..Default::default() };
    d.add_named("C", BKind::Constant { v: 1.0 }, [0.0, 0.0]);
    std::fs::write(&p, scape::to_json("long", &d)).unwrap();
    r.t.open_path(&p);
    r.n(5);
    assert_eq!(r.t.diagram.stop_time, 3600.0);
    assert!(!r.t.modified());
}

/// D8: opening Edit plot changes nothing in the model, whatever the number of stacked plots.
#[test]
fn opening_edit_plot_is_not_a_change() {
    for units in [1, 2, 3] {
        let mut r = Rig::new();
        r.t.diagram.add_named("Scope", BKind::Scope { n: units }, [0.0, 0.0]);
        r.t.dirty = true;
        r.n(3);
        let traces = (0..units).map(|i| (format!("s{i}"), ["m", "N", "rad"][i as usize].to_string(), vec![0.0, 1.0])).collect();
        let id = r.t.diagram.by_name("Scope").unwrap().id;
        r.t.out = Some(scape::SimOut { t: vec![0.0, 1.0], scopes: vec![scape::ScopeData { block: id, name: "Scope".into(), traces, reference: vec![false; units as usize] }],
                                       ..Default::default() });
        let was = r.t.diagram.clone();
        r.t.scope_edit = Some("Scope".into());
        r.n(5);
        assert!(r.texts.iter().any(|t| t.1.contains("Edit plot")), "the window is open");
        assert!(r.t.diagram == was, "{units} plots: {:?}", r.t.diagram.scope_styles);
    }
}

/// Each Scope in a window of its own: every open window is drawn with its own plots only, time is the same
/// in all of them, a closed one stays closed until it is asked for, and the last ✕ closes the Scopes.
#[test]
fn scopes_in_windows_of_their_own() {
    let mut r = Rig::new();
    let mut inner = scape::Diagram::default();
    inner.add_named("Force", BKind::Scope { n: 1 }, [0.0, 0.0]);
    let a = r.t.diagram.add_named("Speed", BKind::Scope { n: 1 }, [0.0, 0.0]);
    let sub = r.t.diagram.add_named("Ctl", BKind::Subsystem { inner, mask: None }, [300.0, 0.0]);
    let (flat, _) = r.t.diagram.flatten();
    let scopes: Vec<_> = flat.blocks.iter().filter(|b| matches!(b.kind, BKind::Scope { .. })).map(|b| scape::ScopeData {
        block: b.id, name: b.name.clone(), traces: vec![(format!("sig_{}", b.name), "m".into(), vec![0.0, 1.0, 4.0])], reference: vec![false] }).collect();
    let names: Vec<String> = scopes.iter().map(|s| s.name.clone()).collect();
    assert_eq!(names.len(), 2);
    // the field, not set_scopes_split: a test must not write the settings
    (r.t.scopes_float, r.t.scopes_split) = (true, true);
    assert!(!r.t.scopes_are_split(), "nothing to separate before a run");
    r.t.diagram.stop_time = 2.0;
    r.t.out = Some(scape::SimOut { t: vec![0.0, 1.0, 2.0], scopes, ..Default::default() });
    (r.t.show_scopes, r.t.scope_fresh) = (true, true);
    let draw = |r: &mut Rig| {
        for _ in 0..4 {
            r.time += 0.02;
            let raw = egui::RawInput { time: Some(r.time), focused: true, screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(1900.0, 1200.0))), ..Default::default() };
            let t = &mut r.t;
            let o = r.ctx.run_ui(raw, |ui| t.scope_windows(ui.ctx(), false));
            r.texts.clear();
            for c in &o.shapes {
                shapes_text(&c.shape, &mut r.texts);
            }
        }
        names.iter().map(|n| r.texts.iter().filter(|t| t.1 == format!("📈 {n}")).count()).collect::<Vec<_>>()
    };
    assert_eq!(draw(&mut r), [1, 1], "{:?}", r.texts);
    assert_eq!(r.texts.iter().filter(|t| t.1.contains("Edit plot")).count(), 2, "one plot in each window");
    // the zoom of one window is that of both
    r.t.scope_set_x = Some((0.5, 1.5));
    draw(&mut r);
    for n in &names {
        let b = r.t.scope_bounds[&(n.clone(), 0)];
        assert!((b[0] - 0.5).abs() < 1e-6 && (b[1] - 1.5).abs() < 1e-6, "{n}: {b:?}");
    }
    // the block's name in the results, at the top and in a subsystem
    assert_eq!(r.t.scope_name_of(a).as_deref(), Some("Speed"));
    r.t.path = vec![sub];
    let id = r.t.cur().blocks[0].id;
    let force = r.t.scope_name_of(id).unwrap();
    assert!(force != "Speed" && force.contains("Force"), "{force}");
    r.t.path.clear();
    // close one: it stays closed after the next run (which sets show_scopes), and opens when asked for
    r.t.close_scope(&force);
    r.t.show_scopes = true;
    assert_eq!(draw(&mut r).iter().sum::<usize>(), 1);
    r.t.open_scope(&force);
    assert_eq!(draw(&mut r), [1, 1]);
    // close all: the Scopes are closed; asking for one opens only that one
    r.t.close_scope("Speed");
    r.t.close_scope(&force);
    assert!(!r.t.show_scopes);
    r.t.open_scope("Speed");
    assert!(r.t.show_scopes && r.t.split_shown() == ["Speed"]);
    r.t.show_all_scopes();
    assert_eq!(r.t.split_shown().len(), 2);
}

fn with_toolboxes() -> Rig {
    let mut r = Rig::new();
    r.t.tools.built_in = false;
    r.t.tools.user = dir("boxes").join("toolboxes");
    r.t.tools.refresh();
    r
}

/// Toolboxes: save a subsystem with the window's button, click its tile in the Library, drop it, find
/// it by Quick insert's search; one undo takes a block back out; a read-only example is not changed.
#[test]
fn a_subsystem_goes_to_the_library_and_comes_back() {
    let mut r = with_toolboxes();
    r.t.lib_only = Some(scape::LIBRARIES.len());
    r.t.load(scape::dc_motor_masked());
    r.n(4);
    assert!(r.texts.iter().any(|t| t.1.starts_with("Your own: right-click a subsystem")), "{:?}", r.texts);
    // not a subsystem: says what to do
    r.t.hook_select("PID");
    r.t.menu_act(MenuAct::ToLibrary);
    assert!(r.t.tools.save.is_none() && !r.t.msg.as_ref().unwrap().0);
    r.t.hook_select("Motor");
    assert!(r.t.menu_items().1.iter().any(|i| i.act == MenuAct::ToLibrary && i.enabled));
    r.t.menu_act(MenuAct::ToLibrary);
    r.t.tools.save.as_mut().unwrap().name = "a/b".into();
    r.n(3);
    assert!(r.texts.iter().any(|t| t.1.contains("characters cannot be used")), "{:?}", r.texts);
    let p = r.find("💾 Save", 0.0).unwrap();
    r.click(p); // disabled
    assert!(!r.t.tools.user.exists());
    r.t.tools.save.as_mut().unwrap().name = "Lab motor".into();
    r.n(3);
    let p = r.find("💾 Save", 0.0).unwrap();
    r.click(p);
    assert!(r.t.tools.save.is_none(), "{:?}", r.texts);
    assert!(r.t.tools.user.join("My blocks/blocks/Lab motor.kinetus").is_file());
    // again: it warns before it replaces
    r.t.menu_act(MenuAct::ToLibrary);
    r.t.tools.save.as_mut().unwrap().name = "Lab motor".into();
    r.n(3);
    assert!(r.find("Replace", 0.0).is_some() && r.texts.iter().any(|t| t.1.contains("will be replaced")), "{:?}", r.texts);
    let p = r.find("Cancel", 0.0).unwrap();
    r.click(p);
    assert!(r.t.tools.save.is_none());

    // a click on its tile adds it to a new model
    r.t.load(Diagram::default());
    r.n(6);
    let p = r.find("Lab motor", 0.0).expect("the tile");
    r.click(p);
    assert_eq!(r.t.diagram.blocks.iter().map(|b| b.name.as_str()).collect::<Vec<_>>(), ["Motor"]);
    let b = |pressed, p| egui::Event::PointerButton { pos: p, button: egui::PointerButton::Primary, pressed, modifiers: Default::default() };
    // dragged onto the canvas: it lands where it is dropped
    let to = r.t.canvas_rect.unwrap().center() + vec2(150.0, 120.0);
    r.f(vec![egui::Event::PointerMoved(p)], egui::Modifiers::NONE);
    r.f(vec![b(true, p)], egui::Modifiers::NONE);
    for k in 1..=5 {
        r.f(vec![egui::Event::PointerMoved(p + (to - p) * (k as f32 / 5.0))], egui::Modifiers::NONE);
    }
    r.f(vec![b(false, to)], egui::Modifiers::NONE);
    r.n(4);
    assert_eq!(r.t.diagram.blocks.len(), 2);
    let m = r.t.diagram.by_name("Motor2").expect("a free name");
    let mid = r.t.to_screen(r.t.canvas_rect.unwrap(), [m.pos[0] + m.width() / 2.0, m.pos[1] + m.height() / 2.0]);
    assert!((mid - to).length() < 12.0, "{mid:?} {to:?}");
    r.t.undo();
    assert_eq!(r.t.diagram.blocks.len(), 1);
    // the searches
    assert_eq!(r.t.tools.quick("mot").len(), 1);
    assert!(r.t.tools.quick("tank").is_empty());
    r.t.lib_filter = "lab mot".into();
    r.n(3);
    assert!(r.find("Lab motor", 0.0).is_some() && !r.texts.iter().any(|t| t.1 == "No block matches."));
    r.t.lib_filter = "zzqq".into();
    r.n(3);
    assert!(r.texts.iter().any(|t| t.1 == "No block matches."));
    // an example is read-only: nothing is added to it
    let f = r.t.tools.list[0].blocks[0].path.clone();
    r.t.set_read_only("example");
    r.t.add_tool(&f, vec2(0.0, 0.0));
    assert_eq!(r.t.diagram.blocks.len(), 1);
}

/// The Library's own tiles: a click adds the block, a right-click offers its help.
#[test]
fn a_library_tile_can_be_clicked() {
    let mut r = with_toolboxes();
    r.t.load(Diagram::default());
    r.t.lib_filter = "saturation".into();
    r.n(6);
    let p = r.find("Saturation", 0.0).expect("the tile");
    r.click(p);
    assert_eq!(r.t.diagram.blocks.iter().map(|b| b.kind.btype()).collect::<Vec<_>>(), [BType::Saturation]);
    for pressed in [true, false] {
        r.f(vec![egui::Event::PointerButton { pos: p, button: egui::PointerButton::Secondary, pressed, modifiers: Default::default() }], egui::Modifiers::NONE);
    }
    r.n(3);
    assert!(r.texts.iter().any(|t| t.1 == "? Help for Saturation"), "{:?}", r.texts);
}

/// A toolbox's examples have a section of their own; one opens read-only, without its file, so Save
/// never writes into the toolbox.
#[test]
fn a_toolbox_example_opens_read_only() {
    let mut r = with_toolboxes();
    let ex = r.t.tools.user.join("Rigs/examples");
    std::fs::create_dir_all(&ex).unwrap();
    scape::save_file(&ex.join("My servo.kinetus"), "my_servo", &scape::dc_motor_servo()).unwrap();
    r.t.tools.refresh();
    r.t.show_gallery(99); // kept within the sections: the last one
    r.n(4);
    assert!(r.texts.iter().any(|t| t.1 == "Rigs  (1)"), "{:?}", r.texts);
    let p = r.find("My servo", 0.0).expect("its card");
    r.click(p);
    assert!(r.t.gallery.is_none());
    assert_eq!(r.t.name, "my_servo");
    assert!(r.t.file.is_none() && r.t.locked());
    assert!(!r.t.modified());
    // the ones that come with the program: every example opens the same way
    r.t.tools.built_in = true;
    r.t.tools.refresh();
    for x in crate::toolbox::built_in().iter().flat_map(|t| &t.examples) {
        r.t.open_tool_example(&x.path);
        r.n(3);
        assert_eq!(r.t.name, x.model);
        assert!(r.t.file.is_none() && r.t.locked() && !r.t.modified() && r.t.xml.is_some(), "{}", x.name);
    }
}

/// A diagram with a Sine wired to two Scopes, one of them in a subsystem, their windows separate.
fn split_rig() -> (Rig, Vec<String>) {
    let mut r = Rig::new();
    // the fields, not set_scopes_split: a test must not write the settings
    (r.t.scopes_float, r.t.scopes_split, r.t.show_scopes) = (true, true, true);
    let d = &mut r.t.diagram;
    d.stop_time = 0.05;
    let sine = d.add_named("Sine", BType::Sine.default_kind(), [0.0, 0.0]);
    let a = d.add_named("Speed", BKind::Scope { n: 1 }, [300.0, 0.0]);
    let b = d.add_named("Force", BKind::Scope { n: 1 }, [300.0, 200.0]);
    for s in [a, b] {
        let from = scape::PortRef::new(sine, &d.block(sine).unwrap().kind.ports().iter().find(|p| p.kind == scape::PortKind::Out).unwrap().name);
        let to = scape::PortRef::new(s, &d.block(s).unwrap().kind.ports()[0].name);
        d.connect(from, to).unwrap();
    }
    r.t.dirty = true;
    r.n(2);
    (r, vec!["Speed".into(), "Force".into()])
}

/// Draw frames until the run that was started is over.
fn finish(r: &mut Rig) {
    for _ in 0..600 {
        let (t, s) = (&mut r.t, &mut r.s);
        let _ = r.ctx.run_ui(Default::default(), |ui| t.poll_job(s, ui.ctx()));
        if r.t.job.is_none() {
            return;
        }
        std::thread::sleep(std::time::Duration::from_millis(20));
    }
    panic!("the run does not end");
}

/// B1: the Scopes' own windows are there from ▶ Run to the result, with and without kept runs.
#[test]
fn scope_windows_stay_open_through_a_run() {
    for keep in [false, true] {
        let (mut r, names) = split_rig();
        r.t.keep_runs = keep;
        for k in 0..3 {
            r.t.run(&r.ctx.clone());
            assert!(r.t.scopes_are_split() && r.t.split_shown() == names, "keep {keep}, run {k}: {:?} at ▶ Run", r.t.split_shown());
            finish(&mut r);
            assert!(r.t.scopes_are_split() && r.t.split_shown() == names, "keep {keep}, run {k}: {:?}", r.t.split_shown());
        }
        // a closed one stays closed, during the run and after it
        r.t.close_scope("Force");
        r.t.run(&r.ctx.clone());
        assert_eq!(r.t.split_shown(), ["Speed"]);
        finish(&mut r);
        assert_eq!(r.t.split_shown(), ["Speed"]);
        r.t.show_all_scopes();
        // a deleted Scope loses its window at once, and does not come back with a run
        let force = r.t.diagram.by_name("Force").unwrap().id;
        r.t.diagram.blocks.retain(|b| b.id != force);
        r.t.diagram.wires.retain(|w| w.a.block != force && w.b.block != force);
        assert_eq!(r.t.split_shown(), ["Speed"], "keep {keep}");
        r.t.run(&r.ctx.clone());
        assert_eq!(r.t.split_shown(), ["Speed"]);
        finish(&mut r);
        assert_eq!(r.t.split_shown(), ["Speed"]);
        // another model: none of the old one's windows
        r.t.load(scape::dc_motor_masked());
        assert!(!r.t.scopes_are_split(), "{:?}", r.t.split_shown());
    }
}

/// B1: a run that fails, a Julia Function run and a board run leave the windows open too.
#[test]
fn scope_windows_stay_open_without_a_result() {
    // fails: a loop of two gains has no value to start from
    let (mut r, names) = split_rig();
    r.t.run(&r.ctx.clone());
    finish(&mut r);
    let d = &mut r.t.diagram;
    let g = d.add_named("G1", BKind::Gain { k: 1.0 }, [0.0, 400.0]);
    let h = d.add_named("G2", BKind::Gain { k: 1.0 }, [200.0, 400.0]);
    let port = |d: &Diagram, id: u32, out: bool| scape::PortRef::new(id, &d.block(id).unwrap().kind.ports().iter()
        .find(|p| (p.kind == scape::PortKind::Out) == out).unwrap().name);
    let (a, b, c, e) = (port(d, g, true), port(d, h, false), port(d, h, true), port(d, g, false));
    d.connect(a, b).unwrap();
    d.connect(c, e).unwrap();
    r.t.dirty = true;
    r.t.run(&r.ctx.clone());
    finish(&mut r);
    assert!(!r.t.msg.as_ref().unwrap().0 && r.t.out.is_none(), "the run failed: {:?}", r.t.msg);
    assert!(r.t.scopes_are_split() && r.t.split_shown() == names);
    // each window says so, under its name
    let mut f = r.t.scope_frame();
    let t = &mut r.t;
    let o = r.ctx.run_ui(egui::RawInput { screen_rect: Some(Rect::from_min_size(pos2(0.0, 0.0), vec2(900.0, 600.0))), ..Default::default() },
                         |ui| t.scopes_ui_of(ui, Some("Speed"), &mut f));
    let mut texts = vec![];
    o.shapes.iter().for_each(|c| shapes_text(&c.shape, &mut texts));
    assert!(texts.iter().any(|t| t.1 == "📈 Speed") && texts.iter().any(|t| t.1.starts_with("No result from this run")), "{texts:?}");

    // a Julia Function block: the app runs it in Julia Editor, the result comes later
    let (mut r, names) = split_rig();
    r.t.run(&r.ctx.clone());
    finish(&mut r);
    r.t.diagram.add_named("Julia", BType::JuliaFcn.default_kind(), [0.0, 400.0]);
    r.t.dirty = true;
    r.t.run(&r.ctx.clone());
    assert!(r.t.run_in_julia && r.t.out.is_none());
    assert!(r.t.scopes_are_split() && r.t.split_shown() == names);

    // a board run (on a port that does not exist: no board is touched)
    for keep in [false, true] {
        let (mut r, names) = split_rig();
        r.t.keep_runs = keep;
        r.t.run(&r.ctx.clone());
        finish(&mut r);
        r.t.diagram.add_named("Pin", BType::AnalogIn.default_kind(), [0.0, 400.0]);
        r.t.diagram.arduino.port = "COM250".into();
        r.t.dirty = true;
        r.t.run(&r.ctx.clone());
        assert!(r.t.scopes_are_split() && r.t.split_shown() == names, "keep {keep}: at ▶ Run");
        r.t.stop();
        finish(&mut r);
        assert!(r.t.scopes_are_split() && r.t.split_shown() == names, "keep {keep}: after it");
    }
}

/// B3: Save to Library does not stay open for another model's block of the same id.
#[test]
fn save_to_library_closes_with_its_model() {
    let mut r = with_toolboxes();
    r.t.load(scape::dc_motor_masked());
    r.n(3);
    r.t.hook_select("Motor");
    r.t.menu_act(MenuAct::ToLibrary);
    r.n(2);
    assert!(r.t.tools.save.is_some());
    r.t.load(scape::dc_motor_masked());
    assert!(r.t.tools.save.is_none(), "open after another model was opened");
    // and after Undo went back to the model before
    r.n(2);
    r.t.hook_select("Motor");
    r.t.menu_act(MenuAct::ToLibrary);
    r.n(2);
    assert!(r.t.tools.save.is_some());
    r.t.undo();
    assert!(r.t.tools.save.is_none(), "open after Undo went to another model");
    // undo that takes the subsystem away, and a new one that gets its id
    r.t.load(gain("G"));
    let id = r.t.diagram.by_name("G").unwrap().id;
    r.t.history.commit(&r.t.diagram);
    r.n(2);
    r.t.sel = Some(Sel::Block(id));
    r.t.group_selected();
    r.n(2);
    r.t.ask_save_block();
    r.n(2);
    assert!(r.t.tools.save.is_some(), "{:?}", r.t.msg);
    r.t.undo();
    r.n(1);
    assert!(r.t.tools.save.is_none(), "open although Undo removed the subsystem");
}

/// B4: a block goes into the toolbox where it already is, also in an earlier version's place.
#[test]
fn a_toolbox_is_saved_to_where_it_is() {
    let mut r = with_toolboxes();
    let before = dir("before");
    std::fs::create_dir_all(before.join("My blocks/blocks")).unwrap();
    r.t.tools.old = vec![before.clone()];
    r.t.tools.refresh();
    r.t.load(scape::dc_motor_masked());
    r.n(3);
    r.t.hook_select("Motor");
    r.t.ask_save_block();
    let mut s = r.t.tools.save.clone().unwrap();
    assert_eq!(s.to.as_deref(), Some(before.join("My blocks").as_path()));
    r.t.save_block_now(&s).unwrap();
    // "New toolbox…" with the name of one that is there writes into it, not into a second one
    (s.to, s.name, s.new_box) = (None, "Second".into(), "my blocks".into());
    r.t.save_block_now(&s).unwrap();
    assert!(before.join("My blocks/blocks/Second.kinetus").is_file() && !r.t.tools.user.exists());
    s.new_box = "Other".into();
    r.t.save_block_now(&s).unwrap();
    assert!(r.t.tools.user.join("Other/blocks/Second.kinetus").is_file());
}

/// A finished ▶ Run goes to the Analysis window with its signals; a second one replaces it, another model
/// takes it away.
#[test]
fn a_run_goes_to_the_analysis_window() {
    let mut r = Rig::new();
    let run = |r: &mut Rig| {
        r.t.run_requested = true;
        r.n(2);
        for _ in 0..500 {
            if !r.t.running() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
            r.n(1);
        }
        r.n(2);
    };
    r.t.load(logged(5.0, "Scope", 0.1));
    r.n(3);
    assert!(r.s.registry.last_run.is_none());
    run(&mut r);
    let first = r.s.registry.last_run.clone().expect("handed over");
    let (t, y) = first.signal("Src").unwrap();
    assert!((t.last().unwrap() - 0.1).abs() < 1e-9 && y.iter().all(|v| *v == 5.0) && first.label == "run 1");
    let no = r.s.registry.last_run_no;
    let a = r.t.diagram.by_name("Src").unwrap().id;
    r.t.diagram.block_mut(a).unwrap().kind = BKind::Constant { v: 6.0 };
    r.t.dirty = true;
    r.n(2);
    run(&mut r);
    let second = r.s.registry.last_run.clone().unwrap();
    assert!(r.s.registry.last_run_no == no + 1 && second.signal("Src").unwrap().1[0] == 6.0 && second.label.starts_with("run 2 · Src"), "{}", second.label);
    r.t.load(gain("G"));
    r.n(3);
    assert!(r.s.registry.last_run.is_none(), "the run was the other model's");
}

/// 📈 Analyse ▾ opens the Analysis window on the page chosen, for this diagram; the canvas menu's *Use as
/// analysis input / output* choose the signals, without a change of the model.
#[test]
fn analyse_from_the_diagram() {
    let mut r = Rig::new();
    let mut d = logged(1.0, "Scope", 0.1);
    let src = d.by_name("Src").unwrap().id;
    let g = d.add_named("G", BKind::Gain { k: 3.0 }, [200.0, 200.0]);
    d.wires.push(scape::Wire::new(PortRef::new(src, "y"), PortRef::new(g, "u")));
    r.t.load(d);
    r.n(3);
    // the button: a menu with a line per analysis
    let run = r.texts.iter().find(|t| t.1 == "▶ Run").map(|t| t.0.center()).unwrap(); // the first one: the toolbar's
    let b = r.find("📈 Analyse ▾", run.x).expect("the button is beside ▶ Run");
    assert!((b.y - run.y).abs() < 15.0, "on the same row at 1366 px: {b:?} {run:?}");
    r.click(b);
    for (_, text, _) in ANALYSES {
        assert!(r.find(text, 0.0).is_some(), "{text}");
    }
    r.s.app_req.clear();
    let p = r.find("〰 Bode plot", 0.0).unwrap();
    r.click(p);
    assert_eq!(r.s.app_req, ["freq"]);
    assert!(r.s.follow_builder, "the window analyses this diagram");
    // the window follows
    (r.s.model.sel, r.s.analysis_empty) = (SysSel::Builder, false);
    let before = r.t.diagram.clone();
    // a source is an input, not an output; a gain the other way round
    r.t.hook_menu("Src|Use as analysis input").unwrap();
    assert!(r.t.hook_menu("Src|Use as analysis output").is_err());
    r.n(1);
    assert!(r.s.pick.ins == ["Src"] && r.s.status.contains("Src → "), "{}", r.s.status);
    assert!(r.t.hook_menu("G|Use as analysis input").is_err());
    r.t.hook_menu("G|Use as analysis output").unwrap();
    r.n(1);
    assert!(r.s.pick.outs == ["G"] && r.s.status.contains("Src → G, whole diagram"), "{}", r.s.status);
    r.t.hook_menu("wire:Src.y|Use as analysis input").unwrap();
    // a Scope: its signals (here only the reference)
    r.t.hook_menu("Scope|Use as analysis output").unwrap();
    r.n(1);
    assert_eq!(r.s.pick.outs, ["Src"]);
    assert_eq!(r.t.diagram, before, "the model is as it was");
    // the menu says it
    let b = r.find("📈 Analyse ▾", run.x).unwrap();
    r.click(b);
    assert!(r.find("Src → Src, whole diagram", 0.0).is_some());
    // a read-only example is analysed the same way; a joint lists its signals
    let mut t = ScapeTab::new();
    t.load_lab(6);
    t.rebuild();
    let joint = t.diagram.blocks.iter().find(|b| b.kind.ports().iter().filter(|p| p.kind == PortKind::Out).count() > 1).unwrap().clone();
    t.sel = Some(Sel::Block(joint.id));
    let n = joint.kind.ports().iter().filter(|p| p.kind == PortKind::Out).count();
    let items = t.menu_items().1;
    assert_eq!(items.iter().filter(|i| matches!(i.act, MenuAct::AnalysisOut(_)) && i.enabled).count(), n);
}
