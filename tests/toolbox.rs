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
