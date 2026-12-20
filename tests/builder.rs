//! The system builder's hand-derived linear model must match MuJoCo's linearisation of the
//! generated MJCF, and its equations must be valid LaTeX.

use kinetuslab::builder::{self, Design, Kind};
use kinetuslab::core::{self, Plant};
use kinetuslab::gui::tex;
use kinetuslab::models::{self, Params};

fn plant(d: &Design) -> Plant {
    assert!(d.validate().is_empty(), "{:?}", d.validate());
    let xml = d.to_mjcf("test");
    Plant::new(&xml, "test", Some(d.theory()), None, d.default_output().as_deref())
        .unwrap_or_else(|e| panic!("{e}\n{xml}"))
}

fn check_against_mujoco(name: &str, d: &Design) {
    let p = plant(d);
    let th = p.theory.as_ref().unwrap();
    assert_eq!(th.a.nrows(), p.nx, "{name}: state size");
    assert_eq!(p.inputs.len(), th.b.ncols(), "{name}: inputs");
    for (o, _) in &th.outputs {
        assert!(p.outputs.iter().any(|x| &x.name == o), "{name}: missing sensor {o}");
    }
    let lin = core::linearize(&p, &p.zero_state(), &[], 1e-6, true);
    // MuJoCo's semi-implicit Euler step leaves O(dt) terms (e.g. A[0,0] = -k dt / 2m) in the
    // matrix logarithm, so compare relative to the size of the matrix (as the Linearisation tab does)
    for (mt, ml, what) in [(&th.a, &lin.a, "A"), (&th.b, &lin.b, "B")] {
        let scale = mt.abs().max().max(1.0);
        for i in 0..mt.nrows() {
            for j in 0..mt.ncols() {
                let (t, m) = (mt[(i, j)], ml[(i, j)]);
                assert!((t - m).abs() <= 5e-3 * t.abs() + 2e-3 * scale,
                        "{name}: {what}[{i},{j}] theory {t} vs MuJoCo {m}\n{}\n{}", mt, ml);
            }
        }
    }
    for e in &th.equations {
        tex::check_mixed(e).unwrap_or_else(|err| panic!("{name}: bad LaTeX ({err}): {e}"));
    }
    tex::check(&d.parameter_line()).unwrap();
}

#[test]
fn templates_match_mujoco() {
    for (name, d) in builder::templates() {
        if d.parts.is_empty() {
            continue;
        }
        check_against_mujoco(name, &d);
    }
}

#[test]
fn smd_matches_builtin_model() {
    // same numbers as the built-in mass-spring-damper
    let sd = models::system("msd").unwrap();
    let p = sd.defaults();
    let mut d = builder::smd();
    for part in &mut d.parts {
        match &mut part.kind {
            Kind::Mass { m, .. } => *m = p["m"],
            Kind::Spring { k, .. } => *k = p["k"],
            Kind::Damper { c, .. } => *c = p["c"],
            _ => {}
        }
    }
    let a = d.theory().a;
    let b = (sd.theory)(&p).a;
    assert!((a - b).abs().max() < 1e-12);
    let _ = Params::new();
}

#[test]
fn richer_designs_match_mujoco() {
    // three masses between two walls, a fixed upright pendulum with a torsional spring,
    // a hanging pendulum on the middle mass, forces and a torque
    let mut d = Design::default();
    let w1 = d.add("wall".into(), Kind::Wall { x: -1.2 });
    let w2 = d.add("wall2".into(), Kind::Wall { x: 1.4 });
    let m1 = d.add("m1".into(), Kind::Mass { x: -0.6, m: 0.8 });
    let m2 = d.add("cart".into(), Kind::Mass { x: 0.1, m: 1.5 });
    let m3 = d.add("m3".into(), Kind::Mass { x: 0.8, m: 0.4 });
    d.add("k1".into(), Kind::Spring { a: w1, b: m1, k: 25.0 });
    d.add("k2".into(), Kind::Spring { a: m1, b: m2, k: 10.0 });
    d.add("c2".into(), Kind::Damper { a: m1, b: m2, c: 0.3 });
    d.add("k3".into(), Kind::Spring { a: m3, b: m2, k: 15.0 }); // reversed endpoints
    d.add("c3".into(), Kind::Damper { a: m3, b: w2, c: 0.7 });
    d.add("k4".into(), Kind::Spring { a: m1, b: m3, k: 5.0 });  // spans over the middle mass
    let p1 = d.add("p1".into(), Kind::Pendulum { on: Some(m2), x: 0.0, m: 0.3, l: 0.4, c: 0.05, k: 0.0, upright: false });
    let p2 = d.add("pole".into(), Kind::Pendulum { on: None, x: 2.0, m: 0.5, l: 0.3, c: 0.0, k: 3.0, upright: true });
    d.add("F1".into(), Kind::Force { on: m1 });
    d.add("push".into(), Kind::Force { on: m2 });
    d.add("tau1".into(), Kind::Force { on: p1 });
    d.add("tau2".into(), Kind::Force { on: p2 });
    check_against_mujoco("rich", &d);
    // removing the middle mass removes everything attached to it
    d.remove(m2);
    assert!(d.parts.iter().all(|p| !matches!(p.kind, Kind::Pendulum { on: Some(o), .. } if o == m2)));
    assert!(d.part(p1).is_none());
    check_against_mujoco("rich minus cart", &d);
}

#[test]
fn validation_catches_mistakes() {
    let mut d = builder::smd();
    assert!(d.validate().is_empty());
    let m = d.parts.iter().find(|p| matches!(p.kind, Kind::Mass { .. })).unwrap().id;
    d.add("m1".into(), Kind::Mass { x: 0.05, m: 1.0 }); // duplicate name and overlapping
    let e = d.validate();
    assert!(e.iter().any(|s| s.contains("Two parts")), "{e:?}");
    assert!(e.iter().any(|s| s.contains("overlap")), "{e:?}");
    let mut d = Design::default();
    assert!(!d.validate().is_empty());
    let w = d.add("wall".into(), Kind::Wall { x: 0.0 });
    let _ = d.add("k1".into(), Kind::Spring { a: w, b: w, k: 1.0 });
    assert!(d.validate().iter().any(|s| s.contains("two different")));
    let _ = m;
}

#[test]
fn designs_round_trip_through_json() {
    for (_, d) in builder::templates() {
        let s = serde_json::to_string(&d).unwrap();
        let back: Design = serde_json::from_str(&s).unwrap();
        assert_eq!(back, d);
    }
}

#[test]
fn designs_are_saved_and_reloaded_by_the_registry() {
    use kinetuslab::gui::common::Registry;
    let dir = std::env::temp_dir().join(format!("mujoco_lab_registry_test_{}", std::process::id()));
    let _ = std::fs::remove_dir_all(&dir);
    // SAFETY: single-threaded use of this variable within this test binary
    unsafe { std::env::set_var("MUJOCO_LAB_MODELS", &dir) };
    let mut reg = Registry::load();
    reg.add_design("springcart", &builder::spring_cart_pendulum()).unwrap();
    let reg = Registry::load();
    let e = reg.get("springcart").expect("saved");
    let d = e.design.clone().expect("design kept");
    assert_eq!(d, builder::spring_cart_pendulum());
    Plant::new(&e.xml, &e.name, Some(d.theory()), None, d.default_output().as_deref()).unwrap();
    // optional: keep a copy for manual GUI checks
    if let Some(keep) = std::env::var_os("MUJOCO_LAB_KEEP_DESIGN_DIR") {
        let mut r2 = Registry::new(keep.into());
        r2.add_design("springcart", &d).unwrap();
    }
    let _ = std::fs::remove_dir_all(&dir);
}

#[test]
fn live_builder_model_is_versioned() {
    // the Model Builder publishes its MJCF; tabs rebuild only when it changes
    use kinetuslab::gui::common::Registry;
    let mut reg = Registry::new(std::env::temp_dir().join("mujoco_lab_live_test_unused"));
    assert!(reg.live.is_none());
    let mut d = builder::smd();
    reg.set_live("smd", &d.to_mjcf("smd"));
    let v = reg.live_version;
    reg.set_live("smd", &d.to_mjcf("smd")); // unchanged: tabs must not rebuild
    assert_eq!(reg.live_version, v);
    if let Some(builder::Part { kind: builder::Kind::Mass { m, .. }, .. }) =
        d.parts.iter_mut().find(|p| matches!(p.kind, builder::Kind::Mass { .. })) {
        *m = 3.0;
    }
    reg.set_live("smd", &d.to_mjcf("smd"));
    assert_eq!(reg.live_version, v + 1);
    assert_eq!(reg.live.as_ref().unwrap().1, d.to_mjcf("smd"));
}

#[test]
fn undo_redo_history() {
    use builder::{History, Kind};
    let d0 = builder::smd();
    let mut h = History::new(&d0);
    assert!(!h.can_undo(&d0) && !h.can_redo(&d0));
    assert!(!h.commit(&d0), "an unchanged design is not a step");

    // edit 1: change the mass; edit 2: add a second mass
    let mut d1 = d0.clone();
    for p in &mut d1.parts {
        if let Kind::Mass { m, .. } = &mut p.kind { *m = 4.0; }
    }
    assert!(h.commit(&d1));
    let mut d2 = d1.clone();
    d2.add("m2".into(), Kind::Mass { x: 1.0, m: 1.0 });
    // an uncommitted edit is committed by undo, so undo returns to d1
    assert!(h.can_undo(&d2));
    assert_eq!(h.undo(&d2).as_ref(), Some(&d1));
    assert_eq!(h.undo(&d1).as_ref(), Some(&d0));
    assert_eq!(h.undo(&d0), None);
    assert!(h.can_redo(&d0));
    assert_eq!(h.redo(&d0).as_ref(), Some(&d1));
    assert_eq!(h.redo(&d1).as_ref(), Some(&d2));
    assert_eq!(h.redo(&d2), None);

    // a new edit after undo drops the redo steps
    assert_eq!(h.undo(&d2).as_ref(), Some(&d1));
    let mut d3 = d1.clone();
    d3.add("w2".into(), Kind::Wall { x: 2.0 });
    assert!(!h.can_redo(&d3));
    assert_eq!(h.redo(&d3), None);
    assert_eq!(h.undo(&d3).as_ref(), Some(&d1));
    assert_eq!(h.undo(&d1).as_ref(), Some(&d0));

    // the history is bounded
    let mut h = History::new(&d0);
    let mut d = d0.clone();
    for i in 0..History::LIMIT + 50 {
        d.add(format!("w{i}"), Kind::Wall { x: i as f64 });
        h.commit(&d);
    }
    let mut n = 0;
    while let Some(prev) = h.undo(&d) { d = prev; n += 1; }
    assert_eq!(n, History::LIMIT);
}

#[test]
fn design_file_round_trip() {
    use kinetuslab::builder::{design_from_json, design_to_json, load_design_file, save_design_file, sanitize_name};
    let d = builder::cart_pole();
    let text = design_to_json("cartpole_1", &d);
    let (n, back) = design_from_json(&text, "ignored").unwrap();
    assert_eq!(n, "cartpole_1");
    assert_eq!(back, d);

    // the bare *.design.json kept in user_models also loads; its name comes from the file name
    let bare = serde_json::to_string(&d).unwrap();
    let (n, back) = design_from_json(&bare, "my rig.design.json").unwrap();
    assert_eq!(n, "my_rig");
    assert_eq!(back, d);

    // next_id is repaired so later additions cannot reuse an id
    let mut bad = d.clone();
    bad.next_id = 0;
    let (_, fixed) = design_from_json(&design_to_json("x", &bad), "x").unwrap();
    assert!(fixed.parts.iter().all(|p| p.id < fixed.next_id));

    assert!(design_from_json("{\"hello\": 1}", "x").is_err());
    assert!(design_from_json("not json", "x").is_err());
    assert_eq!(sanitize_name("2nd try"), "d_2nd_try");

    let path = std::env::temp_dir().join("mujoco_lab_test.design.json");
    save_design_file(&path, "smd_file", &builder::smd()).unwrap();
    let (n, back) = load_design_file(&path).unwrap();
    let _ = std::fs::remove_file(&path);
    assert_eq!((n.as_str(), back), ("smd_file", builder::smd()));
}

#[test]
fn furuta_template_matches_builtin_model() {
    // the builder's rotary arm + pendulum derives the same linear model as the hand-written built-in
    let sd = models::system("furuta").unwrap();
    let a_builtin = (sd.theory)(&sd.defaults());
    let th = builder::furuta().theory();
    assert!((&th.a - &a_builtin.a).abs().max() < 1e-3 * a_builtin.a.abs().max(), "{}\n{}", th.a, a_builtin.a);
    assert!((&th.b - &a_builtin.b).abs().max() < 1e-3 * a_builtin.b.abs().max());
}

#[test]
fn rotary_arm_variants_match_mujoco() {
    // hanging pendulum on a sprung arm, torque on the pendulum as well as on the arm
    let mut d = Design::default();
    let a = d.add("a1".into(), Kind::Rotor { x: 0.0, j: 0.02, r: 0.4, b: 0.05, k: 0.5 });
    let p = d.add("p1".into(), Kind::Pendulum { on: Some(a), x: 0.0, m: 0.2, l: 0.25, c: 0.01, k: 0.0, upright: false });
    d.add("tau1".into(), Kind::Force { on: a });
    d.add("tau2".into(), Kind::Force { on: p });
    check_against_mujoco("hanging Furuta", &d);
    // an arm alone, next to a mass on the track
    let mut d = builder::smd();
    let a = d.add("a1".into(), Kind::Rotor { x: 0.8, j: 0.05, r: 0.3, b: 0.1, k: 2.0 });
    d.add("tau1".into(), Kind::Force { on: a });
    check_against_mujoco("arm and mass", &d);
    // only one pendulum per arm
    let mut d = builder::furuta();
    let a = d.parts[0].id;
    d.add("p2".into(), Kind::Pendulum { on: Some(a), x: 0.0, m: 0.1, l: 0.2, c: 0.0, k: 0.0, upright: false });
    assert!(d.validate().iter().any(|s| s.contains("one pendulum")));
}

#[test]
fn furuta_designs_default_to_the_pendulum_angle() {
    let d = builder::furuta();
    assert_eq!(d.default_output().as_deref(), Some("theta1"));
    assert_eq!(d.furuta_joint().as_deref(), Some("theta1"));
    // a hanging pendulum on the arm: θ is still the default output, but no balancing preset
    let mut h = d.clone();
    for p in &mut h.parts {
        if let Kind::Pendulum { upright, .. } = &mut p.kind { *upright = false; }
    }
    assert_eq!(h.default_output().as_deref(), Some("theta1"));
    assert!(h.furuta_joint().is_none());
    // other designs keep their first coordinate
    assert_eq!(builder::cart_pole().default_output().as_deref(), Some("x1"));
}
