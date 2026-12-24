//! Toolboxes: folders of blocks and examples (src/toolbox.rs).
use kinetuslab::scape::{self, BKind, Diagram, PortRef};
use kinetuslab::toolbox;
use std::path::{Path, PathBuf};

fn fresh(name: &str) -> PathBuf {
    let d = std::env::temp_dir().join(format!("kl_toolbox_{}_{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// The program holds every file of the source tree's toolboxes/, as it is there.
#[test]
fn every_toolbox_file_is_in_the_program() {
    fn walk(d: &Path, out: &mut Vec<PathBuf>) {
        for e in std::fs::read_dir(d).unwrap().flatten() {
            if e.path().is_dir() { walk(&e.path(), out) } else { out.push(e.path()) }
        }
    }
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("toolboxes");
    let mut files = vec![];
    walk(&root, &mut files);
    let mut there: Vec<String> = files.iter().map(|f| f.strip_prefix(&root).unwrap().to_string_lossy().replace('\\', "/")).collect();
    let mut inside: Vec<String> = toolbox::BUILT_IN.iter().map(|f| f.0.to_string()).collect();
    there.sort();
    inside.sort();
    assert_eq!(there, inside);
}

#[test]
fn the_toolboxes_that_come_with_the_program_are_whole() {
    let all = toolbox::built_in();
    assert!(!all.is_empty());
    for t in &all {
        assert!(t.problems.is_empty(), "{}: {:?}", t.info.name, t.problems);
        assert!(!t.info.version.is_empty() && !t.info.licence.is_empty() && !t.info.author.is_empty());
        for b in &t.blocks {
            assert!(!b.about.is_empty(), "{} has no description", b.name);
            assert!(b.clip.params.is_empty(), "{}: its parameters belong to its mask, not to the user's model", b.name);
        }
    }
}

/// Every example runs, stays stable, and its toolbox block is the one in the toolbox.
#[test]
fn the_examples_of_the_toolboxes_run() {
    for t in toolbox::built_in() {
        assert!(!t.examples.is_empty());
        for x in &t.examples {
            assert!(!x.about.is_empty(), "{} has no task card", x.name);
            let mut d = x.diagram.clone();
            d.stop_time = d.stop_time.min(5.0);
            let o = d.simulate("t").unwrap_or_else(|e| panic!("{}: {e:?}", x.name));
            assert!(o.unstable_at.is_none(), "{}", x.name);
            for b in d.blocks.iter().filter(|b| matches!(b.kind, BKind::Subsystem { .. })) {
                assert!(t.blocks.iter().any(|tb| tb.clip.blocks[0].kind == b.kind), "{}: {} is not the toolbox's block", x.name, b.name);
            }
        }
    }
}

/// Saved from one model, read back and added to others: same block, a free name, same results.
#[test]
fn a_block_saved_from_a_model_works_in_another() {
    let dir = fresh("save").join("My blocks");
    let d = scape::dc_motor_masked();
    let id = d.by_name("Motor").unwrap().id;
    let file = toolbox::save_block(&d, &[], id, &dir, "DC motor (2 Ω)", "volts in, torque out").unwrap();
    assert!(file.is_file() && dir.join("toolbox.json").is_file());
    let t = toolbox::load(&dir).unwrap();
    assert!(t.problems.is_empty(), "{:?}", t.problems);
    assert_eq!((t.info.name.as_str(), t.blocks.len()), ("My blocks", 1));
    let b = &t.blocks[0];
    assert_eq!((b.name.as_str(), b.about.as_str()), ("DC motor (2 Ω)", "volts in, torque out"));
    assert!(b.matches("dc mot") && b.matches("torque") && !b.matches("tank"));

    // the servo with its motor taken out and the toolbox's put in gives the same run
    let mut e = d.clone();
    let wires: Vec<(PortRef, PortRef)> = e.wires.iter().map(|w| (w.a.clone(), w.b.clone())).filter(|(a, b)| a.block == id || b.block == id).collect();
    e.remove(id);
    let new = e.paste_copied(&[], &b.clip_for(&e, &[]), [0.0, 0.0]).ids[0];
    assert_eq!(e.block(new).unwrap().name, "Motor");
    for (mut a, mut c) in wires {
        for r in [&mut a, &mut c] {
            if r.block == id {
                r.block = new;
            }
        }
        e.connect(a, c).unwrap();
    }
    let (x, y) = (d.simulate("a").unwrap(), e.simulate("b").unwrap());
    for (p, q) in x.scopes.iter().zip(&y.scopes) {
        for (u, v) in p.traces.iter().zip(&q.traces) {
            assert!(u.2.iter().zip(&v.2).all(|(a, b)| (a - b).abs() < 1e-9), "{}", u.0);
        }
    }
    // a second and a third copy get names of their own
    for want in ["Motor2", "Motor3"] {
        let c = b.clip_for(&e, &[]);
        let id = e.paste_copied(&[], &c, [50.0, 50.0]).ids[0];
        assert_eq!(e.block(id).unwrap().name, want);
    }
}

/// A block whose fields use a model parameter brings the parameter along.
#[test]
fn a_block_brings_the_model_parameters_it_uses() {
    let dir = fresh("params").join("P");
    let mut d = Diagram::default();
    d.params.push(scape::MaskParam { name: "gain".into(), value: 3.0, ..Default::default() });
    d.params.push(scape::MaskParam { name: "unused".into(), value: 1.0, ..Default::default() });
    let g = d.add(BKind::Gain { k: 3.0 }, [100.0, 100.0]);
    d.block_mut(g).unwrap().exprs.insert("Gain k".into(), "gain".into());
    let s = d.group(&[g]).unwrap();
    toolbox::save_block(&d, &[], s, &dir, "Amp", "").unwrap();
    let t = toolbox::load(&dir).unwrap();
    let mut e = Diagram::default();
    let done = e.paste_copied(&[], &t.blocks[0].clip_for(&e, &[]), [0.0, 0.0]);
    assert_eq!(done.added, ["gain"]);
    assert_eq!(e.params.len(), 1);
}

/// One bad file is reported and the rest still loads; a block with Julia code or a file with
/// several blocks is refused, both when read and when saved.
#[test]
fn files_that_cannot_be_used_are_reported() {
    let root = fresh("bad");
    let dir = root.join("Mixed");
    let d = scape::dc_motor_masked();
    toolbox::save_block(&d, &[], d.by_name("Motor").unwrap().id, &dir, "Good", "").unwrap();
    std::fs::write(dir.join("blocks/broken.kinetus"), "{ not json").unwrap();
    std::fs::write(dir.join("toolbox.json"), "{ \"name\": ").unwrap();
    std::fs::write(dir.join("blocks/readme.txt"), "ignored").unwrap();
    scape::save_file(&dir.join("blocks/whole model.kinetus"), "m", &d).unwrap();
    let mut j = Diagram::default();
    let f = j.add(BKind::JuliaFcn { n_in: 1, n_out: 1 }, [0.0, 0.0]);
    let s = j.group(&[f]).unwrap();
    scape::save_file(&dir.join("blocks/julia.kinetus"), "j", &j).unwrap();
    std::fs::create_dir_all(root.join("Not a toolbox")).unwrap();
    std::fs::create_dir_all(root.join("Empty one/blocks")).unwrap();

    let all = toolbox::load_dir(&root);
    assert_eq!(all.iter().map(|t| t.info.name.as_str()).collect::<Vec<_>>(), ["Empty one", "Mixed"]);
    let t = &all[1];
    assert_eq!(t.blocks.iter().map(|b| b.name.as_str()).collect::<Vec<_>>(), ["Good"]);
    let said = t.problems.join("\n");
    assert_eq!(t.problems.len(), 4, "{said}");
    for w in ["toolbox.json", "broken.kinetus", "whole model.kinetus", "Julia Function"] {
        assert!(said.contains(w), "{w}: {said}");
    }
    assert!(toolbox::save_block(&j, &[], s, &dir, "J", "").unwrap_err().contains("Julia Function"));
    assert!(!dir.join("blocks/J.kinetus").exists());
}

#[test]
fn a_name_must_be_a_file_name() {
    for bad in ["", "  ", "a/b", "..\\x", "..", "CON", "com1", "nul.txt", "what?", "x:y", ".hidden", "end."] {
        assert!(toolbox::name_problem(bad).is_some(), "{bad:?}");
    }
    for good in ["DC motor", "มอเตอร์", "RC filter 2nd-order", "Common", "v1.2 rig"] {
        assert!(toolbox::name_problem(good).is_none(), "{good:?}");
    }
}

/// What the examples' task cards suggest to change keeps the pendulum and the robot up.
#[test]
fn the_changes_the_task_cards_suggest_work() {
    let run = |ex: &str, block: &str, par: &str, v: f64, scope: &str| {
        let all = toolbox::built_in();
        let mut d = all.iter().flat_map(|t| &t.examples).find(|x| x.name == ex).unwrap().diagram.clone();
        if par == "y1" {
            if let BKind::Step { y1, .. } = &mut d.blocks.iter_mut().find(|b| b.name == block).unwrap().kind {
                *y1 = v;
            }
        } else if let BKind::Subsystem { mask: Some(m), .. } = &mut d.blocks.iter_mut().find(|b| b.name == block).unwrap().kind {
            m.params.iter_mut().find(|p| p.name == par).unwrap().value = v;
        }
        d.apply_params();
        let o = d.simulate("t").unwrap();
        assert!(o.unstable_at.is_none());
        let y = &o.scopes.iter().find(|s| s.name == scope).unwrap().traces[0].2;
        assert!((o.t.last().unwrap() - d.stop_time).abs() < 1e-6, "{ex}, {par} = {v}: it fell and stopped");
        assert!(y.last().unwrap().abs() < 0.05, "{ex}, {par} = {v}: ends at {} rad", y.last().unwrap());
    };
    for (par, v) in [("battery", 0.3), ("tilt0", 6.0), ("friction", 0.0)] {
        run("MinSeg balances with LQR", "MinSeg", par, v, "Tilt");
    }
    for (b, par, v) in [("Target", "y1", 3.14), ("RotaryPendulum", "L", 0.4), ("RotaryPendulum", "tilt0", 10.0)] {
        run("Rotary pendulum with LQR", b, par, v, "Pendulum");
    }
}

fn example(name: &str) -> Diagram {
    toolbox::built_in().iter().flat_map(|t| &t.examples).find(|x| x.name == name).unwrap().diagram.clone()
}

fn close(a: &[f64], b: &[f64], rel: f64) -> bool {
    a.len() == b.len() && a.iter().zip(b).all(|(a, b)| (a - b).abs() <= rel * b.abs())
}

/// The LQR helper with the plant inside a toolbox block: the rotary rig gives the K of the same rig
/// at the top level (rounded: what a designer would see), by the direct route.
#[test]
fn lqr_design_reaches_the_rotary_rig_inside_its_block() {
    let d = example("Rotary pendulum with LQR");
    let id = d.by_name("LQR").unwrap().id;
    let q = [1.0, 10.0, 0.02, 0.1];
    let l = d.lqr_design(id, &q, 20.0, Some(0)).unwrap();
    // (the Furuta equations written out on their own, in Python: the same, and at 10 ms the example's K)
    assert!(close(&l.k, &[-0.223607, 1.812250, -0.131706, 0.235039], 1e-4), "K = {:?}", l.k);
    assert_eq!(l.states, ["RotaryPendulum.ArmAngle", "RotaryPendulum.PendAngle", "RotaryPendulum.ArmRate", "RotaryPendulum.PendRate"]);
    assert_eq!(l.input, "RotaryPendulum.Torque");
    assert_eq!(d.position_input_at(&[], id), Some(0));
    assert!((l.nbar.unwrap() - l.k[0]).abs() < 1e-9, "N = {:?}", l.nbar);
    // the same rig with its blocks at the top level
    let mut flat = d.clone();
    let sub = flat.by_name("RotaryPendulum").unwrap().id;
    flat.expand(sub, false);
    let f = flat.lqr_design(flat.by_name("LQR").unwrap().id, &q, 20.0, Some(0)).unwrap();
    assert!(close(&l.k, &f.k, 1e-6), "inside {:?}, at the top {:?}", l.k, f.k);
    // a state that is not wired is named as the block shows it
    let mut cut = d.clone();
    cut.wires.retain(|w| !(w.b.block == id && w.b.port == "x4"));
    if let BKind::StateFeedback { k, .. } = &mut cut.block_mut(id).unwrap().kind { k.truncate(3); }
    let e = cut.lqr_design(id, &q[..3], 20.0, None).unwrap_err();
    assert!(e.contains("also wire RotaryPendulum.PendRate"), "{e}");
}

/// The MinSeg: the voltage goes through the motor's blocks (supply, back-EMF, gears), the friction
/// is made of blocks and the gears add a fast mode. Expected values from the equations of the block
/// written out on their own in Python (motor, compliant gears, no friction; the fast gear mode taken
/// as settled): continuous lqr(A, B, diag(0.5, 0.05, 400, 4), 1). Rigid gears give the same to 2e-4.
#[test]
fn lqr_design_reaches_the_minseg_through_its_motor() {
    let d = example("MinSeg balances with LQR");
    let id = d.by_name("LQR").unwrap().id;
    let q = [0.5, 0.05, 400.0, 4.0];
    let l = d.lqr_design(id, &q, 1.0, Some(0)).unwrap();
    assert!(close(&l.k, &[-0.707107, -1.262089, -81.25777, -10.12046], 1e-5), "K = {:?}", l.k);
    assert!((l.nbar.unwrap() - l.k[0]).abs() < 1e-3, "N = {:?}", l.nbar);
    assert_eq!(l.input, "MinSeg.Volts");
    // the whole plant, gear resonance included, is stable with it
    assert!(l.poles.len() == 6 && l.poles.iter().all(|p| p.re < 0.0), "{:?}", l.poles);
    let note = l.note.unwrap();
    assert!(note.contains("Coulomb friction") && note.contains("fast mode") && note.contains("RotorSpeed (inside MinSeg)"), "{note}");
}

/// A steep Gain into a Saturation ±1 on the controller's own way to the plant is an actuator's limit, not
/// friction: it stays in the design model (20 · 0.05 = 1, so K is the same as without the three blocks).
#[test]
fn a_limit_on_the_controllers_output_is_not_friction() {
    let mut d = example("MinSeg balances with LQR");
    let id = d.by_name("LQR").unwrap().id;
    let q = [0.5, 0.05, 400.0, 4.0];
    let want = d.lqr_design(id, &q, 1.0, Some(0)).unwrap();
    let y = PortRef::new(id, "y");
    let sub = d.by_name("MinSeg").unwrap().id;
    let at = d.wires.iter().position(|w| w.a == y && w.b.block == sub).unwrap();
    let volts = d.wires.remove(at).b;
    let g = d.add(BKind::Gain { k: 20.0 }, [0.0, 0.0]);
    let lim = d.add_named("Limit", BKind::Saturation { lo: -1.0, hi: 1.0 }, [0.0, 0.0]);
    let back = d.add(BKind::Gain { k: 0.05 }, [0.0, 0.0]);
    d.wires.push(scape::Wire::new(y, PortRef::new(g, "u")));
    d.wires.push(scape::Wire::new(PortRef::new(g, "y"), PortRef::new(lim, "u")));
    d.wires.push(scape::Wire::new(PortRef::new(lim, "y"), PortRef::new(back, "u")));
    d.wires.push(scape::Wire::new(PortRef::new(back, "y"), volts));
    let l = d.lqr_design(id, &q, 1.0, Some(0)).unwrap();
    assert!(close(&l.k, &want.k, 1e-6), "{:?} vs {:?}", l.k, want.k);
    let note = l.note.unwrap();
    assert!(note.contains("FrictionSign") && !note.contains("Limit"), "{note}");
}

/// A State Feedback block that is itself inside a subsystem, and an MPC model of a plant inside one.
#[test]
fn design_helpers_work_across_subsystems() {
    let d = scape::lqr_cart_pole();
    let id = d.by_name("LQR").unwrap().id;
    let top = d.lqr_design(id, &scape::CART_POLE_LQR_Q, 0.1, Some(0)).unwrap();
    let mut g = d.clone();
    let sub = g.group(&[id]).unwrap();
    let inner = g.at_path(&[sub]).unwrap().by_name("LQR").unwrap().id;
    let l = g.lqr_design_at(&[sub], inner, &scape::CART_POLE_LQR_Q, 0.1, Some(0)).unwrap();
    assert!(close(&l.k, &top.k, 1e-6), "{:?} vs {:?}", l.k, top.k);
    // the MPC: the plant grouped, the model is the same
    let mut m = scape::mpc_mass_spring();
    let mid = m.by_name("MPC").unwrap().id;
    let top = m.mpc_model(mid).unwrap();
    let ids: Vec<u32> = ["Slider", "Mass"].iter().map(|n| m.by_name(n).unwrap().id).collect();
    m.group(&ids).unwrap();
    let got = m.mpc_model(mid).unwrap();
    assert_eq!((got.num, got.den), (top.num, top.den));
}

/// A toolbox block dropped on the canvas: the warnings name the ports the user sees, once each, on
/// the block itself, not the blocks under its mask.
#[test]
fn open_ports_of_a_block_are_named_as_on_the_canvas() {
    let all = toolbox::built_in();
    let clip = &all.iter().flat_map(|t| &t.blocks).find(|b| b.name.contains("DC motor")).unwrap().clip;
    let mut d = Diagram::default();
    d.paste_copied(&[], clip, [0.0, 0.0]);
    let motor = d.by_name("Motor").unwrap().id;
    let open: Vec<(Option<u32>, String)> = d.issues("t").into_iter().filter(|i| i.msg.contains("not connected")).map(|i| (i.block, i.msg)).collect();
    assert_eq!(open, [(Some(motor), "Motor: input V is not connected (it is 0)".to_string()),
                      (Some(motor), "Motor: input w is not connected (it is 0)".to_string())]);
    // inside another subsystem: the outermost port that is really open, then the inner one once wired
    let outer = d.group(&[motor]).unwrap();
    let name = d.block(outer).unwrap().name.clone();
    let msgs = |d: &Diagram| d.issues("t").into_iter().filter(|i| i.msg.contains("not connected")).map(|i| i.msg).collect::<Vec<_>>();
    assert_eq!(msgs(&d), [format!("{name}/Motor: input V is not connected (it is 0)"), format!("{name}/Motor: input w is not connected (it is 0)")]);
    // one port that feeds two inner blocks is named once; an inner block's own open input keeps its path
    let mut two = Diagram::default();
    let a = two.add(scape::BType::Gain.default_kind(), [0.0, 0.0]);
    let b = two.add(scape::BType::Gain.default_kind(), [0.0, 100.0]);
    let s = two.add_named("Own", scape::BType::Sum.default_kind(), [0.0, 200.0]);
    let src = two.add(BKind::Constant { v: 1.0 }, [-100.0, 0.0]);
    two.wires.push(scape::Wire::new(PortRef::new(src, "y"), PortRef::new(a, "u")));
    two.wires.push(scape::Wire::new(PortRef::new(src, "y"), PortRef::new(b, "u")));
    let sub = two.group(&[a, b, s]).unwrap();
    two.wires.retain(|w| w.a.block != src);
    let sname = two.block(sub).unwrap().name.clone();
    let got = msgs(&two);
    let port = two.block(sub).unwrap().kind.ports()[0].name.to_string();
    assert_eq!(got.iter().filter(|m| **m == format!("{sname}: input {port} is not connected (it is 0)")).count(), 1, "{got:?}");
    assert!(got.contains(&format!("{sname}/Own: input in1 is not connected (it is 0)")), "{got:?}");
}

/// The MinSeg's "Mass of the body" also sets its inertia (in proportion, 0.0007 kg·m² at 0.2 kg),
/// and at 0.2 kg nothing changes.
#[test]
fn minseg_body_inertia_follows_its_mass() {
    let block = toolbox::built_in().iter().flat_map(|t| &t.blocks).find(|b| b.name.contains("MinSeg")).unwrap().clip.clone();
    for base in [example("MinSeg balances with LQR"), block] {
        for mass in [0.2, 0.4] {
            let mut d = base.clone();
            if let BKind::Subsystem { mask: Some(m), .. } = &mut d.blocks.iter_mut().find(|b| b.name == "MinSeg").unwrap().kind {
                m.params.iter_mut().find(|p| p.name == "mass").unwrap().value = mass;
            }
            let (flat, _) = d.flatten();
            let board = flat.blocks.iter().find(|b| b.name.ends_with("Board")).unwrap();
            let BKind::Solid { mass: got, inertia: scape::Inertia::Custom(i), .. } = &board.kind else { panic!("{:?}", board.kind) };
            assert_eq!(*got, mass);
            let want = if mass == 0.2 { 0.0007 } else { 0.0014 };
            assert_eq!(*i, [want; 3], "mass {mass}");
        }
    }
}
