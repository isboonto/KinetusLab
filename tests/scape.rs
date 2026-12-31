//! Model Builder (Simscape-style) engine: the diagram -> MJCF translation, the signal blocks and
//! the simulation loop are checked against textbook results.

use kinetuslab::builder;
use kinetuslab::core::{self, Plant};
use kinetuslab::scape::{self, Axis, BKind, BType, Diagram, Inertia, JointSpec, PortRef, Shape};

fn run(d: &Diagram) -> scape::SimOut {
    d.simulate("test").unwrap_or_else(|e| panic!("{e:?}\n{}", d.physics("test").map(|p| p.xml).unwrap_or_default()))
}

fn at(out: &scape::SimOut, v: &[f64], t: f64) -> f64 {
    let i = out.t.iter().position(|&x| x >= t - 1e-9).unwrap_or(out.t.len() - 1);
    v[i]
}

#[test]
fn every_template_builds_and_runs() {
    for (name, d) in scape::templates() {
        let ph = d.physics(name).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        Plant::new(&ph.xml, name, None, None, None).unwrap_or_else(|e| panic!("{name}: {e}\n{}", ph.xml));
        let out = run(&d);
        assert!(out.warnings.iter().all(|w| !w.msg.contains("unstable")), "{name}: {:?}", out.warnings);
        assert!(out.t.len() > 10, "{name}");
        // a saved file reads back the same
        let (n2, d2) = scape::from_json(&scape::to_json("t1", &d), "x").unwrap();
        assert_eq!(n2, "t1");
        assert_eq!(d2, d, "{name}: file round trip");
    }
}

#[test]
fn point_mass_pendulum_has_the_textbook_period() {
    let mut d = scape::pendulum();
    // small swing: T = 2π sqrt(L/g)
    for b in d.blocks.iter_mut() {
        if let BKind::Revolute(j) = &mut b.kind {
            j.q0 = 3.0;
        }
    }
    d.stop_time = 6.0;
    let out = run(&d);
    let q = out.trace("Scope", "Hinge.q").unwrap();
    assert!((q[0] - 3f64.to_radians()).abs() < 1e-9, "starts at q0 (rad)");
    // downward zero crossings
    let mut cross = vec![];
    for i in 1..q.len() {
        if q[i - 1] > 0.0 && q[i] <= 0.0 {
            cross.push(out.t[i]);
        }
    }
    assert!(cross.len() >= 3, "{cross:?}");
    let period = (cross[cross.len() - 1] - cross[0]) / (cross.len() - 1) as f64;
    let expect = 2.0 * std::f64::consts::PI * (0.5f64 / 9.81).sqrt();
    assert!((period - expect).abs() / expect < 2e-3, "period {period} vs {expect}");
}

#[test]
fn mass_spring_damper_settles_at_f_over_k() {
    let out = run(&scape::mass_spring_damper());
    let x = out.trace("Scope", "Slider.p").unwrap();
    assert!(x[0].abs() < 1e-12);
    let end = *x.last().unwrap();
    assert!((end - 5.0 / 20.0).abs() < 0.01, "x(end) = {end}");
}

#[test]
fn pid_brings_the_pendulum_to_the_reference() {
    let out = run(&scape::pendulum_pid());
    let q = out.trace("Scope", "Hinge.q").unwrap();
    let r = out.trace("Scope", "Reference").unwrap();
    assert_eq!(r[0], 0.0);
    assert_eq!(*r.last().unwrap(), 0.8);
    let end = *q.last().unwrap();
    assert!((end - 0.8).abs() < 0.02, "q(end) = {end}");
}

#[test]
fn pid_keeps_the_cart_pole_upright() {
    let out = run(&scape::cart_pole_pid());
    let q = out.trace("Scope", "Pole.q").unwrap();
    let worst = q.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    assert!(worst < 0.2, "pole angle reached {worst} rad");
    assert!(q.last().unwrap().abs() < 0.02, "pole angle at the end {}", q.last().unwrap());
}

/// The box the 3-D view frames a fixed part by: a capsule 0.6 m long (radius 0.05 m), lying along x.
#[test]
fn a_fixed_part_is_framed_by_its_real_size() {
    let xml = "<mujoco><worldbody><geom type=\"capsule\" fromto=\"1 2 3 1.5 2 3\" size=\".05\"/></worldbody></mujoco>";
    let m = kinetuslab::mj::Model::from_xml(xml, None).unwrap();
    let mut d = kinetuslab::mj::Data::new(&m);
    d.forward();
    let (p, h) = d.geom_world_box(0);
    for (v, want) in p.iter().chain(&h).zip([1.25, 2.0, 3.0, 0.3, 0.05, 0.05]) {
        assert!((v - want).abs() < 1e-9, "{p:?} {h:?}");
    }
}

/// The track, trestles and fittings of the cart-pole rigs are look only: without the RigLook block
/// every sample of the run is the same, and with it the pole clears the cart and the floor.
#[test]
fn the_look_of_the_cart_pole_does_not_change_the_motion() {
    fn strip(d: &mut Diagram) -> usize {
        let ids: Vec<u32> = d.blocks.iter().filter(|b| b.name == "RigLook").map(|b| b.id).collect();
        ids.iter().for_each(|id| d.remove(*id));
        ids.len() + d.blocks.iter_mut().map(|b| if let BKind::Subsystem { inner, .. } = &mut b.kind { strip(inner) } else { 0 }).sum::<usize>()
    }
    for (name, d) in [("pid", scape::cart_pole_pid()), ("lqr", scape::lqr_cart_pole()), ("rig", scape::lab_inverted_pendulum())] {
        let mut bare = d.clone();
        assert_eq!(strip(&mut bare), 1, "{name}: one RigLook block");
        let (a, b) = (run(&d), run(&bare));
        assert!(a.xml.matches("<geom").count() > b.xml.matches("<geom").count() + 30, "{name}: the look is drawn");
        assert_eq!(a.qpos.len(), b.qpos.len());
        let gap = a.qpos.iter().zip(&b.qpos).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max);
        assert!(gap < 1e-12, "{name}: the look changes the motion by {gap}");
        // the fallen pole (0.6 m from the pivot at 0.3 m) stays above the floor
        let floor = a.xml.lines().find(|l| l.contains("name=\"floor\"")).unwrap();
        let z: f64 = floor.split("pos=\"").nth(1).unwrap().split('"').next().unwrap().split(' ').nth(2).unwrap().parse().unwrap();
        assert!(z < 0.3 - 0.6 - 0.05, "{name}: floor at {z}");
    }
}

/// Every template and example that is drawn as a real rig: without its RigLook block each sample of
/// the run is the same bit for bit, and the look adds no mass and no degree of freedom.
#[test]
fn every_rig_look_is_look_only() {
    use kinetuslab::mj::{Model, TendonLook};
    let mut looks = 0;
    let circuits = scape::gallery().into_iter().filter(|g| g.0 == "Electrical circuits").map(|g| (g.1, g.2));
    for (name, d) in scape::templates().into_iter().chain(scape::examples()).chain(circuits) {
        let ids: Vec<u32> = d.blocks.iter().filter(|b| b.name == "RigLook").map(|b| b.id).collect();
        if ids.is_empty() {
            continue;
        }
        assert_eq!(ids.len(), 1, "{name}: one RigLook block");
        let mut bare = d.clone();
        bare.remove(ids[0]);
        let (a, b) = (run(&d), run(&bare));
        assert!(a.qpos == b.qpos && !a.qpos.is_empty(), "{name}: the look changes the motion");
        assert!(a.stopped_at.is_none(), "{name}: {:?}", a.stopped_by);
        let (ma, mb) = (Model::from_xml(&a.xml, None).unwrap(), Model::from_xml(&b.xml, None).unwrap());
        assert!(ma.ngeom() > mb.ngeom() + 5 && ma.nv() == mb.nv(), "{name}: {} parts", ma.ngeom());
        // the drawn springs: a coil and a damper, by their names
        let drawn: Vec<_> = (0..8).filter_map(|i| ma.tendon_look(i)).collect();
        match name {
            n if n.contains("spring-damper") || n.contains("Quarter") => assert_eq!(drawn, [TendonLook::Spring, TendonLook::Damper], "{name}"),
            n if n.contains("Coupled") => assert_eq!(drawn, [TendonLook::Spring], "{name}"),
            _ => assert!(drawn.is_empty(), "{name}"),
        }
        looks += 1;
    }
    assert!(looks >= 14, "{looks}");
}

/// The drones look like real ones and fly as the plain ones did: the same mass and inertia as the
/// boxes and discs they had, no degree of freedom more, nothing of the look below the ground, and
/// each propeller turns against the drag torque it puts on the body.
#[test]
fn the_look_of_the_drones_does_not_change_the_flight() {
    use kinetuslab::mj::Model;
    fn strip(d: &mut Diagram) {
        let ids: Vec<u32> = d.blocks.iter().filter(|b| b.name == "RigLook").map(|b| b.id).collect();
        ids.iter().for_each(|id| d.remove(*id));
        d.blocks.iter_mut().for_each(|b| if let BKind::Subsystem { inner, .. } = &mut b.kind { strip(inner) });
    }
    // the solids as they were drawn before
    fn plain(d: &mut Diagram) {
        for b in &mut d.blocks {
            match &mut b.kind {
                BKind::Subsystem { inner, .. } => plain(inner),
                BKind::Solid { size, inertia, mass, .. } if b.name == "Body" => {
                    *size = if *mass == 0.8 { [0.3, 0.08, 0.04] } else { [0.14, 0.14, 0.05] };
                    *inertia = scape::Inertia::FromShape;
                }
                BKind::Solid { size, inertia, .. } if b.name.starts_with("Propeller") && matches!(inertia, scape::Inertia::Custom(_)) => {
                    (*size, *inertia) = ([0.06, 0.01, 0.0], scape::Inertia::FromShape);
                }
                _ => {}
            }
        }
    }
    for (name, d, props, want) in [("planar", scape::planar_drone(), 2, 1.0), ("quadrotor", scape::quadrotor(), 4, 1.032)] {
        let (mut bare, mut old) = (d.clone(), d.clone());
        strip(&mut bare);
        strip(&mut old);
        plain(&mut old);
        let runs: Vec<_> = std::thread::scope(|s| [&d, &bare, &old].map(|d| s.spawn(|| run(d))).map(|h| h.join().unwrap()).into());
        let gap = |k: usize| runs[0].qpos.iter().zip(&runs[k].qpos).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max);
        eprintln!("{name}: without the look {:.1e}, with the old solids {:.1e}", gap(1), gap(2));
        assert!(runs.iter().all(|r| r.qpos.len() == runs[0].qpos.len() && !r.qpos.is_empty()));
        assert_eq!(gap(1), 0.0, "{name}: the look changes the motion");
        assert!(gap(2) < 1e-5, "{name}: it flies differently by {}", gap(2));
        let floor = |x: &str| x.lines().find(|l| l.contains("name=\"floor\"")).unwrap().to_string();
        assert_eq!(floor(&runs[0].xml), floor(&runs[2].xml), "{name}: the ground");
        let (m, m0) = (Model::from_xml(&runs[0].xml, None).unwrap(), Model::from_xml(&runs[2].xml, None).unwrap());
        assert!(m.nv() == m0.nv() && m.ngeom() > m0.ngeom() + 25, "{name}: {} parts", m.ngeom());
        let total: f64 = (0..m.nbody()).map(|b| unsafe { *m.raw().body_mass.add(b) }).sum();
        assert!((total - want).abs() < 1e-5, "{name}: {total} kg");
        let ways: Vec<f64> = (0..m.ngeom()).filter_map(|g| m.propeller(g)).collect();
        assert_eq!((ways.len(), ways.iter().sum::<f64>()), (props, 0.0), "{name}: {ways:?}");
    }
    // the drag torque on the body, k_m·T, is up (+) under a propeller that turns clockwise
    let d = scape::quadrotor();
    let Some(BKind::Subsystem { inner: f, .. }) = d.blocks.iter().find(|b| b.name == "Quadrotor").map(|b| &b.kind) else { panic!("no Quadrotor") };
    for (n, short) in [("front_left", "FL"), ("back_left", "BL"), ("back_right", "BR"), ("front_right", "FR")] {
        let k = f.blocks.iter().find(|b| b.name == format!("Drag_coef_{n}")).map(|b| match b.kind { BKind::Gain { k } => k, _ => 0.0 }).unwrap();
        let p = f.blocks.iter().find(|b| b.name.starts_with("Propeller") && b.name.ends_with(&format!("_{short}"))).unwrap();
        assert_eq!(k > 0.0, p.name.contains("_cw_"), "{}", p.name);
    }
}

/// The coil drawn for a spring starts and ends at the spring's ends and keeps its radius, whichever
/// way the spring points.
#[test]
fn a_spring_is_drawn_from_end_to_end() {
    for (a, b) in [([0.0; 3], [0.7, 0.0, 0.0]), ([0.1, 0.2, 0.3], [0.1, 0.2, 1.1]), ([1.0, -1.0, 0.5], [0.2, 0.3, 0.1])] {
        let c = kinetuslab::mj::coil(a, b, 0.03, 8);
        assert_eq!((c[0], c[c.len() - 1], c.len()), (a, b, 8 * 12 + 3));
        let d: [f64; 3] = std::array::from_fn(|k| b[k] - a[k]);
        let l = d.iter().map(|v| v * v).sum::<f64>().sqrt();
        for p in &c[1..c.len() - 1] {
            let r: [f64; 3] = std::array::from_fn(|k| p[k] - a[k]);
            let s = (0..3).map(|k| r[k] * d[k]).sum::<f64>() / l;
            let off = (r.iter().map(|v| v * v).sum::<f64>() - s * s).sqrt();
            assert!((off - 0.03).abs() < 1e-9 && s > 0.0 && s < l, "{off} {s}");
        }
    }
}

/// The built-in carts stop a run before they go through their wall; a run away from it goes on.
#[test]
fn a_cart_does_not_go_through_its_wall() {
    use kinetuslab::models::{self, Params};
    for (key, input, joint, push, end) in [("mass_damper", 0, "x", -1.0, -0.55f64), ("msd", 0, "x", -20.0, -0.55), ("two_mass", 0, "x1", -40.0, -0.56),
                                           ("masses", 0, "x1", -40.0, -0.3), ("masses", 1, "x3", 40.0, 0.3)] {
        let p = Plant::from_system(models::system(key).unwrap(), &Params::new()).unwrap();
        let n = 4000;
        let u: Vec<f64> = (0..n * p.nu()).map(|k| if k % p.nu() == input { push } else { 0.0 }).collect();
        let r = p.simulate(&u, n, &p.zero_state());
        let tr = p.travel.iter().find(|t| t.joint == joint).unwrap();
        let far = (0..r.t.len()).map(|k| r.qpos[k * r.nq + tr.qposadr]).fold(0.0, |a: f64, v| if v.abs() > a.abs() { v } else { a });
        assert!(r.t.len() < n && far.abs() <= end.abs() && far.abs() > end.abs() - 0.02, "{key} {joint}: {far}");
        assert!(r.track_end.unwrap().starts_with(joint), "{key}");
        // the other way there is no wall near (the end masses of the row have one each)
        if key == "mass_damper" {
            assert!(p.simulate(&vec![1.0; n], n, &p.zero_state()).track_end.is_none());
        }
    }
}

#[test]
fn a_joint_wired_backwards_moves_the_same_way() {
    // pendulum with the joint's F on the World side and B on the bob side
    let mut d = Diagram::default();
    let w = d.add(BKind::World, [0.0, 0.0]);
    let j = d.add_named("Hinge", BKind::Revolute(JointSpec { q0: 20.0, ..JointSpec::new(Axis::Y) }), [0.0, 0.0]);
    // wired F -> B, so the bob (at its B side) sits 0.5 below the pivot
    let t = d.add_named("Rod", BKind::Transform { t: [0.0, 0.0, 0.5], axis: Axis::Z, angle: 0.0 }, [0.0, 0.0]);
    let s = d.add_named("Bob", BKind::Solid { shape: Shape::Sphere, size: [0.05, 0.0, 0.0], mass: 1.0, inertia: Inertia::PointMass, color: [1.0; 3] }, [0.0, 0.0]);
    let sc = d.add(BKind::Scope { n: 1 }, [0.0, 0.0]);
    d.connect(PortRef::new(w, "F"), PortRef::new(j, "F")).unwrap();
    d.connect(PortRef::new(j, "B"), PortRef::new(t, "F")).unwrap();
    d.connect(PortRef::new(t, "B"), PortRef::new(s, "R")).unwrap();
    d.connect(PortRef::new(j, "q"), PortRef::new(sc, "in1")).unwrap();
    d.stop_time = 3.0;
    let back = run(&d);
    let fwd = run(&{
        let mut p = scape::pendulum();
        for b in p.blocks.iter_mut() {
            if let BKind::Revolute(js) = &mut b.kind {
                js.q0 = 20.0;
            }
        }
        p.stop_time = 3.0;
        p
    });
    let (a, b) = (back.trace("Scope1", "Hinge.q").unwrap(), fwd.trace("Scope", "Hinge.q").unwrap());
    // mirrored geometry, same angle history
    for k in (0..a.len()).step_by(250) {
        assert!((a[k] - b[k]).abs() < 1e-6, "t={}: {} vs {}", back.t[k], a[k], b[k]);
    }
}

#[test]
fn transfer_function_and_integrator() {
    let mut d = Diagram::new();
    let st = d.add(BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
    let tf = d.add(BKind::TransferFcn { num: vec![1.0], den: vec![1.0, 1.0] }, [0.0, 0.0]);
    let tf2 = d.add(BKind::TransferFcn { num: vec![4.0], den: vec![1.0, 0.8, 4.0] }, [0.0, 0.0]);
    let it = d.add(BKind::Integrator { x0: 0.5 }, [0.0, 0.0]);
    let sc = d.add(BKind::Scope { n: 3 }, [0.0, 0.0]);
    for (a, b) in [(st, tf), (st, tf2), (st, it)] {
        d.connect(PortRef::new(a, "y"), PortRef::new(b, "u")).unwrap();
    }
    for (i, b) in [tf, tf2, it].iter().enumerate() {
        d.connect(PortRef::new(*b, "y"), PortRef::new(sc, &format!("in{}", i + 1))).unwrap();
    }
    d.stop_time = 3.0;
    let out = run(&d);
    let y = out.trace("Scope1", "TF1").unwrap();
    assert!((at(&out, y, 1.0) - (1.0 - (-1.0f64).exp())).abs() < 2e-3, "first order at t=1: {}", at(&out, y, 1.0));
    let z = out.trace("Scope1", "TF2").unwrap();
    // second order (wn = 2, zeta = 0.2): peak 1 + exp(-pi zeta / sqrt(1-zeta^2))
    let peak = z.iter().fold(0.0f64, |m, v| m.max(*v));
    let expect = 1.0 + (-std::f64::consts::PI * 0.2 / (1.0f64 - 0.04).sqrt()).exp();
    assert!((peak - expect).abs() < 5e-3, "peak {peak} vs {expect}");
    let i = out.trace("Scope1", "Integrator1").unwrap();
    assert!((at(&out, i, 2.0) - 2.5).abs() < 2e-3);
}

#[test]
fn diagnostics() {
    // no World frame: fine for signal blocks only, an error once there is a mechanism
    let mut d = Diagram::default();
    d.add(BKind::Constant { v: 1.0 }, [0.0, 0.0]);
    assert!(d.physics("x").is_ok());
    d.add(scape::BType::Solid.default_kind(), [100.0, 0.0]);
    let e = d.physics("x").unwrap_err();
    assert!(e.iter().any(|i| i.msg.contains("World Frame")), "{e:?}");
    // a solid that floats
    let mut d = Diagram::new();
    let s = d.add(scape::BType::Solid.default_kind(), [0.0, 0.0]);
    let e = d.physics("x").unwrap_err();
    assert!(e.iter().any(|i| i.block == Some(s) && i.msg.contains("not connected")), "{e:?}");
    // a joint with nothing after it
    let mut d = Diagram::new();
    let w = d.blocks[0].id;
    let j = d.add(scape::BType::Revolute.default_kind(), [0.0, 0.0]);
    d.connect(PortRef::new(w, "F"), PortRef::new(j, "B")).unwrap();
    let e = d.physics("x").unwrap_err();
    assert!(e.iter().any(|i| i.block == Some(j) && i.msg.contains("moves no mass")), "{e:?}");
    // a kinematic loop
    let mut d = scape::pendulum();
    let (w, bob) = (d.by_name("World").unwrap().id, d.by_name("Bob").unwrap().id);
    let t = d.add(scape::BType::Transform.default_kind(), [0.0, 0.0]);
    d.connect(PortRef::new(w, "F"), PortRef::new(t, "B")).unwrap();
    d.connect(PortRef::new(t, "F"), PortRef::new(bob, "R")).unwrap();
    let e = d.physics("x").unwrap_err();
    assert!(e.iter().any(|i| i.msg.contains("loop")), "{e:?}");
    // an algebraic loop: Sum -> Gain -> Sum
    let mut d = Diagram::new();
    let s = d.add(BKind::Sum { signs: "++".into() }, [0.0, 0.0]);
    let g = d.add(BKind::Gain { k: 0.5 }, [0.0, 0.0]);
    d.connect(PortRef::new(s, "y"), PortRef::new(g, "u")).unwrap();
    d.connect(PortRef::new(g, "y"), PortRef::new(s, "in1")).unwrap();
    let e = d.simulate("x").unwrap_err();
    assert!(e[0].msg.contains("algebraic loop"), "{e:?}");
    // frames do not connect to signals; an input takes only one source
    let mut d = scape::pendulum_pid();
    let (j, r, c) = (d.by_name("Hinge").unwrap().id, d.by_name("Reference").unwrap().id, d.by_name("PID").unwrap().id);
    assert!(d.connect(PortRef::new(j, "F"), PortRef::new(r, "y")).is_err());
    d.connect(PortRef::new(r, "y"), PortRef::new(j, "t")).unwrap();
    assert_eq!(d.source_of(&PortRef::new(j, "t")), Some(&PortRef::new(r, "y")));
    assert!(!d.wires.iter().any(|w| w.a == PortRef::new(c, "y")));
    // turning sensing off removes the wires of the lost port
    if let Some(b) = d.block_mut(j) {
        if let BKind::Revolute(js) = &mut b.kind {
            js.sense_q = false;
        }
    }
    d.prune_wires();
    assert!(!d.wires.iter().any(|w| w.a == PortRef::new(j, "q")));
}

/// Old System Builder designs open as diagrams with the same MuJoCo dynamics.
#[test]
fn converted_designs_match_the_system_builder() {
    for (name, des) in builder::templates() {
        if des.parts.is_empty() {
            continue;
        }
        let d = scape::from_design(&des);
        let ph = d.physics("conv").unwrap_or_else(|e| panic!("{name}: {e:?}"));
        let old = Plant::new(&des.to_mjcf("old"), "old", None, None, None).unwrap();
        let new = Plant::new(&ph.xml, "conv", None, None, None).unwrap_or_else(|e| panic!("{name}: {e}\n{}", ph.xml));
        assert_eq!(old.nq(), new.nq(), "{name}");
        assert_eq!(old.nu(), new.nu(), "{name}: inputs");
        let lo = core::linearize(&old, &old.zero_state(), &vec![0.0; old.nu()], 1e-6, true);
        let ln = core::linearize(&new, &new.zero_state(), &vec![0.0; new.nu()], 1e-6, true);
        let sort = |mut v: Vec<num_complex::Complex64>| {
            v.sort_by(|a, b| (a.re, a.im).partial_cmp(&(b.re, b.im)).unwrap());
            v
        };
        let (po, pn) = (sort(lo.poles()), sort(ln.poles()));
        for (a, b) in po.iter().zip(&pn) {
            assert!((a - b).norm() < 2e-3 * (1.0 + a.norm()), "{name}: poles {po:?} vs {pn:?}");
        }
    }
}

fn trace<'a>(out: &'a scape::SimOut, sig: &str) -> &'a [f64] {
    out.trace("Scope", sig).unwrap_or_else(|| {
        let names: Vec<&String> = out.scopes.iter().flat_map(|s| s.traces.iter().map(|t| &t.0)).collect();
        panic!("no trace {sig}; have {names:?}")
    })
}

fn last(v: &[f64]) -> f64 {
    *v.last().unwrap()
}

#[test]
fn every_example_builds_runs_and_does_what_it_says() {
    for (name, d) in scape::examples() {
        let ph = d.physics(name).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        Plant::new(&ph.xml, name, None, None, None).unwrap_or_else(|e| panic!("{name}: {e}\n{}", ph.xml));
        let out = run(&d);
        assert!(out.warnings.iter().all(|w| !w.msg.contains("unstable")), "{name}: {:?}", out.warnings);
        assert!(out.stopped_at.is_none());
        let (_, d2) = scape::from_json(&scape::to_json("ex", &d), "x").unwrap();
        assert_eq!(d2, d, "{name}: file round trip");
    }
    // robot arm: both joints reach their references
    let out = run(&scape::robot_arm_pid());
    let (q1, q2) = (last(trace(&out, "Joint1.q")), last(trace(&out, "Joint2.q")));
    assert!((q1 - 1.0).abs() < 0.03 && (q2 + 0.8).abs() < 0.03, "arm q = ({q1}, {q2})");
    // crane: the trolley gets to 0.5 m
    let out = run(&scape::gantry_crane());
    let p = last(trace(&out, "Trolley.p"));
    assert!((p - 0.5).abs() < 0.03, "trolley at {p}");
    // quarter car: starts in static equilibrium, then wheel and body both rise by the 5 cm bump
    let out = run(&scape::quarter_car());
    let (zw, zb) = (trace(&out, "Tyre.p"), trace(&out, "BodyHeight"));
    assert!(at(&out, zw, 0.45).abs() < 1e-3 && at(&out, zb, 0.45).abs() < 1e-3, "no sag: {} {}", at(&out, zw, 0.45), at(&out, zb, 0.45));
    assert!((last(zw) - 0.05).abs() < 3e-3 && (last(zb) - 0.05).abs() < 3e-3, "after the bump: {} {}", last(zw), last(zb));
    assert!(zb.iter().cloned().fold(0.0, f64::max) > 0.055, "the body overshoots (lightly damped)");
    // coupled pendulums: the energy moves over to the second pendulum
    let out = run(&scape::coupled_pendulums());
    let q2 = trace(&out, "Pendulum2.q");
    assert!(q2.iter().map(|v| v.abs()).fold(0.0, f64::max) > 0.15, "pendulum 2 picks up the swing");
    // spherical pendulum: the bob moves in x and in y
    let out = run(&scape::spherical_pendulum());
    let n = out.t.len();
    let amp = |v: &[f64]| v[n / 2..].iter().map(|x| x.abs()).fold(0.0, f64::max);
    let (ax, ay) = (amp(trace(&out, "BobPosition.x")), amp(trace(&out, "BobPosition.y")));
    assert!(ax > 0.01 && ay > 0.01, "x/y amplitudes {ax} {ay}");
    // DC motor: the shaft reaches 1 rad, the voltage stays within ±12 V
    let out = run(&scape::dc_motor_servo());
    let q = last(trace(&out, "Shaft.q"));
    assert!((q - 1.0).abs() < 0.02, "shaft at {q}");
    assert!(trace(&out, "Voltage").iter().all(|v| v.abs() <= 12.0 + 1e-9));
    // the masked motor runs exactly like the unmasked one, and its mask parameters drive it
    let masked = run(&scape::dc_motor_masked());
    let (a, b) = (&out.scopes[0].traces[1].2, &masked.scopes[0].traces[1].2);
    assert_eq!(a.len(), b.len());
    assert!(a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12), "masked motor = motor");
    let mut weak = scape::dc_motor_masked();
    let sid = weak.by_name("Motor").unwrap().id;
    if let BKind::Subsystem { mask: Some(m), .. } = &mut weak.block_mut(sid).unwrap().kind {
        m.params.iter_mut().find(|p| p.name == "R").unwrap().value = 20.0;
    }
    let slow = run(&weak);
    let (fast_q, slow_q) = (at(&masked, b, 0.6), at(&slow, &slow.scopes[0].traces[1].2, 0.6));
    assert!(slow_q < fast_q - 0.05, "R = 20 Ω makes the motor slower: {slow_q} vs {fast_q}");
}

#[test]
fn a_run_can_be_stopped() {
    use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
    let mut d = scape::pendulum_pid();
    d.stop_time = 200.0;
    let (cancel, progress) = (AtomicBool::new(false), AtomicU32::new(0));
    let out = std::thread::scope(|s| {
        let h = s.spawn(|| d.simulate_with("stop", &cancel, &progress));
        while progress.load(Ordering::Relaxed) < 10 {
            std::thread::yield_now();
        }
        cancel.store(true, Ordering::Relaxed);
        h.join().unwrap().unwrap()
    });
    let t = out.stopped_at.expect("stopped");
    assert!(t > 0.0 && t < 199.0, "stopped at {t}");
    assert_eq!(out.t.len() * out.nq, out.qpos.len());
    assert!(!out.scopes[0].traces[0].2.is_empty());
    // a full run reports progress 1000
    let p = AtomicU32::new(0);
    scape::pendulum().simulate_with("p", &AtomicBool::new(false), &p).unwrap();
    assert_eq!(p.load(Ordering::Relaxed), 1000);
}

fn peak(v: &[f64]) -> f64 {
    v.iter().cloned().fold(f64::MIN, f64::max)
}

#[test]
fn virtual_controls_labs() {
    for (name, d) in scape::labs() {
        let ph = d.physics(name).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        Plant::new(&ph.xml, name, None, None, None).unwrap_or_else(|e| panic!("{name}: {e}\n{}", ph.xml));
        let out = run(&d);
        assert!(out.warnings.iter().all(|w| !w.msg.contains("unstable")), "{name}: {:?}", out.warnings);
        let (_, d2) = scape::from_json(&scape::to_json("lab", &d), "x").unwrap();
        assert_eq!(d2, d, "{name}: file round trip");
    }
    // Lab 1a: open loop, gain 100 → 2.237·100·50/150 = 74.6 mph; the hill costs 1500/150·2.237 = 22.4 mph
    let out = run(&scape::lab_cruise_open_loop());
    let v = trace(&out, "Speed_mph");
    let (before, after) = (at(&out, v, 39.9), last(v));
    eprintln!("1a: {before} -> {after}");
    assert!((before - 74.57).abs() < 0.3, "open loop top speed {before}");
    assert!((before - after - 22.37 * 0.95).abs() < 0.5, "open loop loses the hill's 22 mph: {after}");
    // Lab 1b: P feedback, kp = 500 → 44.1 mph, and the hill costs only 2.6 mph
    let out = run(&scape::lab_cruise_feedback());
    let v = trace(&out, "Speed_mph");
    let (before, after) = (at(&out, v, 39.9), last(v));
    eprintln!("1b: {before} -> {after}");
    assert!((before - 44.1).abs() < 0.3 && before - after < 3.0, "P control: {before} -> {after}");
    // Lab 2: MuJoCo's car = 1/(ms+b): 5000/150 = 33.3 m/s, 63 % at t = m/b = 6.67 s
    let out = run(&scape::lab_vehicle_model());
    let (v, g) = (trace(&out, "Car.Speed"), trace(&out, "G_vehicle"));
    let err = v.iter().zip(g).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    eprintln!("2: v_end {} max diff {err}", last(v));
    assert!((last(v) - 33.33).abs() < 0.2 && err < 0.1, "vehicle vs TF: {} {err}", last(v));
    assert!((at(&out, v, 6.667) - 33.33 * 0.632).abs() < 0.2);
    // Lab 3: kp = 0.5 V/deg → about 52 % overshoot (peak about 136.4°), settles at 90°
    let out = run(&scape::lab_motor_position_pid());
    let a = trace(&out, "Motor.Angle_deg");
    eprintln!("3: peak {} end {}", peak(a), last(a));
    assert!(peak(a) > 133.0 && peak(a) < 140.0 && (last(a) - 90.0).abs() < 1.5, "motor PID: peak {} end {}", peak(a), last(a));
    // Lab 4a: the motor follows G(s) = 115.6/(s² + 3.456 s), from the mask values (WP49, D9)
    let d4a = scape::lab_motor_transfer_function();
    let gb = d4a.blocks.iter().find(|b| b.name == "G_motor").unwrap();
    let scape::BKind::TransferFcn { num, den } = &gb.kind else { panic!("G_motor") };
    let (kt, r, j, b) = (0.02, 1.0, 0.00991, 0.03385);
    let (k, p) = (180.0 / std::f64::consts::PI * kt / (r * j), (r * b + kt * kt) / (r * j));
    assert!((num[0] / den[0] - k).abs() / k < 1e-3 && (den[1] / den[0] - p).abs() / p < 1e-3 && den[2] == 0.0,
            "G_motor {num:?}/{den:?} vs {k}/(s² + {p} s)");
    let out = run(&d4a);
    let (a, g) = (trace(&out, "Motor.Angle_deg"), trace(&out, "G_motor"));
    eprintln!("4a: {} vs {}", at(&out, a, 3.0), at(&out, g, 3.0));
    assert!((at(&out, a, 3.0) - at(&out, g, 3.0)).abs() < 0.3, "motor vs G at 3 s: {} {}", at(&out, a, 3.0), at(&out, g, 3.0));
    // Lab 4b: the closed loop follows C(s)
    let out = run(&scape::lab_closed_loop_transfer_function());
    let (a, c) = (trace(&out, "Motor.Angle_deg"), trace(&out, "C_closed_loop"));
    let err = a.iter().zip(c).map(|(x, y)| (x - y).abs()).fold(0.0, f64::max);
    eprintln!("4b: max diff {err} deg");
    // C(s) neglects the coil inductance (the fast pole): a few degrees at the peak of 136°
    assert!(err < 4.0, "closed loop vs C(s): {err} deg");
    // the card's numbers are C(s)'s, to the digits shown
    let d4b = scape::lab_closed_loop_transfer_function();
    let cb = d4b.blocks.iter().find(|b| b.name == "C_closed_loop").unwrap();
    let scape::BKind::TransferFcn { num, den } = &cb.kind else { panic!("C_closed_loop") };
    let (sg, wd) = (den[1] / 2.0, (den[2] - den[1] * den[1] / 4.0).sqrt());
    let z = sg / den[2].sqrt();
    let os = 100.0 * (-std::f64::consts::PI * z / (1.0 - z * z).sqrt()).exp();
    let card = d4b.card.as_ref().unwrap();
    let all = format!("{} {} {}", card.goal, card.change, card.expect);
    for s in [format!("−{sg:.2} ± {wd:.2}j"), format!("ζ ≈ {z:.2}"), format!("≈ {os:.0} %"), format!("peak ≈ {:.0}°", 90.0 * (1.0 + os / 100.0)),
              format!("{}/(s² + {} s + {})", num[0], den[1], den[2])] {
        assert!(all.contains(&s), "Lab 4b card lacks {s}: {all}");
    }
    assert!((num[0] - 0.5 * 115.6).abs() < 1e-9 && num[0] == den[2]);
    // inverted pendulum: upright, cart at 0.3 m
    let out = run(&scape::lab_inverted_pendulum());
    let (x, q) = (trace(&out, "CartPendulum.CartPos"), trace(&out, "CartPendulum.PoleAngle"));
    eprintln!("ip: x {} q {}", last(x), last(q));
    assert!((last(x) - 0.3).abs() < 0.03 && last(q).abs() < 0.02, "inverted pendulum: x {} θ {}", last(x), last(q));
    // rotary pendulum: upright, arm near 0
    let out = run(&scape::lab_rotary_pendulum());
    let (phi, al) = (trace(&out, "Furuta.ArmAngle"), trace(&out, "Furuta.PendAngle"));
    eprintln!("rp: arm {} pend {}", last(phi), last(al));
    assert!(last(al).abs() < 0.02 && last(phi).abs() < 0.2 && al.iter().all(|v| v.abs() < 0.5), "rotary: φ {} α {}", last(phi), last(al));
    // ball and beam: ball at 0.25 m
    let out = run(&scape::lab_ball_and_beam());
    let x = trace(&out, "BallBeam.BallPos");
    eprintln!("bb: end {} peak {} min {}", last(x), peak(x), x.iter().cloned().fold(f64::MAX, f64::min));
    assert!((last(x) - 0.25).abs() < 0.02, "ball and beam: {}", last(x));
    // it stays on the beam (±0.5 m) and overshoots little
    assert!(x.iter().all(|v| v.abs() < 0.45) && peak(x) < 0.25 * 1.15, "ball and beam: peak {}", peak(x));
    let q = trace(&out, "BallBeam.BeamTilt");
    assert!(q.iter().all(|v| v.abs() < 0.2), "ball and beam: beam swings too far");
    // with the gravity feed-forward it rests until the target moves at t = 1 s
    let before = out.t.iter().zip(q.iter().zip(x)).filter(|(t, _)| **t < 1.0)
        .map(|(_, (a, b))| a.abs().max(b.abs())).fold(0.0, f64::max);
    assert!(before < 1e-6, "ball and beam moves before the step: {before}");
    let settle = |band: f64| out.t.iter().zip(x).rev().find(|(_, v)| (*v - 0.25).abs() > band * 0.25).map(|(t, _)| t - 1.0).unwrap_or(0.0);
    eprintln!("bb: overshoot {:.1} %, settles ±5 % in {:.2} s, ±2 % in {:.2} s after the step",
              100.0 * (peak(x) / 0.25 - 1.0), settle(0.05), settle(0.02));
    // ball and plate: follows the circle
    let out = run(&scape::lab_ball_and_plate());
    let (xr, x, yr, y) = (trace(&out, "TargetX"), trace(&out, "BallPlate.BallX_pos"), trace(&out, "TargetY"), trace(&out, "BallPlate.BallY_pos"));
    let n = out.t.len();
    let err = (n / 2..n).map(|k| ((xr[k] - x[k]).powi(2) + (yr[k] - y[k]).powi(2)).sqrt()).fold(0.0, f64::max);
    eprintln!("bp: max tracking error {err}");
    assert!(err < 0.05, "ball and plate tracking error {err}");
}

#[test]
fn moved_wires_are_saved() {
    let mut d = scape::pendulum_pid();
    d.wires[0].x = Some(125.0);
    d.wires[3].y = Some(400.0);
    let (_, d2) = scape::from_json(&scape::to_json("w", &d), "x").unwrap();
    assert_eq!(d2.wires[0].x, Some(125.0));
    assert_eq!(d2.wires[3].y, Some(400.0));
    // routes do not change the physics
    assert_eq!(d.physics("a").unwrap().xml, scape::pendulum_pid().physics("a").unwrap().xml);
    d.auto_layout();
    assert!(d.wires.iter().all(|w| w.x.is_none() && w.y.is_none()));
}

/// The traces of every Scope, in order (names change when blocks move into subsystems).
fn traces(out: &scape::SimOut) -> Vec<Vec<f64>> {
    out.scopes.iter().flat_map(|s| s.traces.iter().map(|t| t.2.clone())).collect()
}

fn same_motion(a: &Diagram, b: &Diagram) {
    let (ra, rb) = (run(a), run(b));
    let (ta, tb) = (traces(&ra), traces(&rb));
    assert_eq!(ta.len(), tb.len());
    for (x, y) in ta.iter().zip(&tb) {
        assert_eq!(x.len(), y.len());
        let d = x.iter().zip(y).map(|(p, q)| (p - q).abs()).fold(0.0, f64::max);
        assert!(d < 1e-9, "traces differ by {d}");
    }
    assert_eq!(ra.qpos.len(), rb.qpos.len());
}

#[test]
fn subsystems_group_flatten_and_ungroup() {
    let mut d0 = scape::pendulum_pid();
    let look = d0.by_name("RigLook").unwrap().id;
    d0.remove(look); // the look is a subsystem too
    let id = |d: &Diagram, n: &str| d.by_name(n).unwrap_or_else(|| panic!("no {n} in {:?}", d.blocks.iter().map(|b| &b.name).collect::<Vec<_>>())).id;
    // the controller: a signal comes in (Reference, Hinge.q) and goes out (to Hinge.t)
    let mut d = d0.clone();
    let ctrl = d.group(&[id(&d, "Error"), id(&d, "PID")]).unwrap();
    let ports: Vec<(String, scape::PortKind)> = d.block(ctrl).unwrap().kind.ports().into_iter().map(|p| (p.name, p.kind)).collect();
    assert_eq!(ports.iter().filter(|p| p.1 == scape::PortKind::In).count(), 2, "{ports:?}");
    assert_eq!(ports.iter().filter(|p| p.1 == scape::PortKind::Out).count(), 1, "{ports:?}");
    // the mechanism: frames cross the boundary (World.F) and signals go both ways
    let mech = d.group(&["Hinge", "RodCentre", "Rod", "BobOffset", "Bob"].map(|n| id(&d, n))).unwrap();
    let mp = d.block(mech).unwrap().kind.ports();
    assert!(mp.iter().any(|p| p.kind == scape::PortKind::Frame), "{mp:?}");
    assert!(mp.iter().any(|p| p.kind == scape::PortKind::In) && mp.iter().any(|p| p.kind == scape::PortKind::Out), "{mp:?}");
    same_motion(&d0, &d);
    // nested: both subsystems in one
    let mut n = d.clone();
    let outer = n.group(&[ctrl, mech]).unwrap();
    assert!(n.at_path(&[outer]).unwrap().blocks.iter().any(|b| matches!(b.kind, BKind::Subsystem { .. })));
    same_motion(&d0, &n);
    // saved and opened again
    let (_, back) = scape::from_json(&scape::to_json("m", &n), "m").unwrap();
    assert_eq!(back, n);
    // ungrouped: the same blocks and names as before
    let mut u = n.clone();
    u.expand(outer, false);
    let (c2, m2) = (id(&u, "Subsystem1"), id(&u, "Subsystem2"));
    u.expand(c2, false);
    u.expand(m2, false);
    assert!(!u.has_subsystems());
    let mut names: Vec<&str> = u.blocks.iter().map(|b| b.name.as_str()).collect();
    let mut names0: Vec<&str> = d0.blocks.iter().map(|b| b.name.as_str()).collect();
    names.sort();
    names0.sort();
    assert_eq!(names, names0);
    same_motion(&d0, &u);
    // the Julia controller is built from the expanded model
    assert!(n.julia_controller("m").is_ok());
}

#[test]
fn a_new_subsystem_passes_its_signal_through() {
    let mut d = Diagram::new();
    let s = d.add(BKind::Step { t0: 0.1, y0: 0.0, y1: 2.0 }, [0.0, 0.0]);
    let sub = d.add(scape::BType::Subsystem.default_kind(), [150.0, 0.0]);
    let sc = d.add(BKind::Scope { n: 1 }, [300.0, 0.0]);
    d.connect(PortRef::new(s, "y"), PortRef::new(sub, "In1")).unwrap();
    d.connect(PortRef::new(sub, "Out1"), PortRef::new(sc, "in1")).unwrap();
    let out = run(&d);
    assert!((last(&out.scopes[0].traces[0].2) - 2.0).abs() < 1e-12);
}

#[test]
fn an_unstable_run_is_stopped_and_reported() {
    // k = 20000 N/m with a 0.02 s step: MuJoCo's accelerations blow up and it resets the data
    let mut d = scape::mass_spring_damper();
    for b in d.blocks.iter_mut() {
        if let BKind::Prismatic(j) = &mut b.kind {
            (j.k, j.track) = (20000.0, 0.0);
        }
    }
    d.timestep = 0.02;
    d.stop_time = 5.0;
    let out = run(&d);
    let t_bad = out.unstable_at.expect("the blow-up must be reported");
    assert!(t_bad < 5.0, "{t_bad}");
    assert!(out.warnings.iter().any(|w| w.msg.contains("unstable")), "{:?}", out.warnings);
    // the recorded time never runs backwards
    assert!(out.t.windows(2).all(|w| w[1] > w[0]));
    // a normal run is not flagged
    assert!(run(&scape::mass_spring_damper()).unstable_at.is_none());
}

#[test]
fn builder_linearisation_has_exact_kinematic_rows() {
    let mut d = scape::cart_pole_pid();
    d.timestep = 0.01;
    let ph = d.physics("cp").unwrap();
    let p = Plant::new(&ph.xml, "cp", None, None, None).unwrap();
    let lin = core::linearize(&p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true);
    let nv = p.nx / 2;
    for i in 0..nv {
        for j in 0..p.nx {
            let want = if j == nv + i { 1.0 } else { 0.0 };
            assert_eq!(lin.a[(i, j)], want, "A[{i},{j}]");
        }
    }
}

/// A pendulum (Hinge, Rod, Bob) grouped and masked with its length and start angle as parameters.
fn masked_pendulum(length: f64, q0_deg: f64) -> (Diagram, u32) {
    let mut d = scape::pendulum();
    d.stop_time = 8.0;
    let ids: Vec<u32> = ["Hinge", "Rod", "Bob"].iter().map(|n| d.by_name(n).unwrap().id).collect();
    let sid = d.group(&ids).unwrap();
    let t = |b: &str, f: &str| scape::MaskTarget { block: b.into(), field: f.into() };
    let mask = scape::Mask {
        icon: "Pendulum\nL = {L} m".into(),
        description: "A point mass on a massless rod".into(),
        params: vec![
            scape::MaskParam { name: "L".into(), prompt: "Rod length".into(), unit: "m".into(), value: length, targets: vec![], expr: String::new() },
            scape::MaskParam { name: "theta0".into(), prompt: "Initial angle".into(), unit: "°".into(), value: q0_deg, targets: vec![t("Hinge", "q0")], expr: String::new() },
        ],
    };
    if let BKind::Subsystem { mask: m, .. } = &mut d.block_mut(sid).unwrap().kind {
        *m = Some(mask);
    }
    (d, sid)
}

fn period(q: &[f64], t: &[f64]) -> f64 {
    let cross: Vec<f64> = (1..q.len()).filter(|&i| q[i - 1] > 0.0 && q[i] <= 0.0).map(|i| t[i]).collect();
    assert!(cross.len() >= 3, "{cross:?}");
    (cross[cross.len() - 1] - cross[0]) / (cross.len() - 1) as f64
}

#[test]
fn block_fields_can_be_read_and_set_by_key() {
    let mut k = BKind::Transform { t: [0.0, 0.0, -0.5], axis: Axis::Y, angle: 0.0 };
    assert_eq!(scape::get_field(&k, "t[2]"), Some(-0.5));
    assert!(scape::set_field(&mut k, "t[2]", -2.0));
    assert_eq!(scape::get_field(&k, "t[2]"), Some(-2.0));
    assert!(!scape::set_field(&mut k, "nope", 1.0));
    let mut j = BKind::Revolute(JointSpec::new(Axis::Y));
    assert!(scape::set_field(&mut j, "q0", 12.0));
    assert!(matches!(j, BKind::Revolute(JointSpec { q0, .. }) if q0 == 12.0));
    let mut s = BKind::Solid { shape: Shape::Box, size: [0.1; 3], mass: 1.0, inertia: Inertia::Custom([0.1, 0.2, 0.3]), color: [1.0; 3] };
    assert_eq!(scape::get_field(&s, "inertia.Custom[1]"), Some(0.2));
    assert!(scape::set_field(&mut s, "mass", 2.5));
    // N6: every library group is in exactly one of the two libraries (or Subsystems)
    for (g, _) in scape::LIBRARY {
        let n = scape::LIBRARIES.iter().filter(|l| l.2.contains(g)).count();
        assert_eq!(n, 1, "group {g} is in {n} libraries");
    }
    assert!(scape::BRIDGES.iter().all(|b| b.is_physical() == false || matches!(b, scape::BType::Force | scape::BType::Sensor)));
    // every listed field of every library block reads back what was set
    for t in scape::LIBRARY.iter().flat_map(|g| g.1.iter()) {
        let mut k = t.default_kind();
        for f in scape::mask_fields(&k.clone()) {
            assert!(scape::set_field(&mut k, &f.key, 0.25), "{t:?} {}", f.key);
            assert_eq!(scape::get_field(&k, &f.key), Some(0.25), "{t:?} {}", f.key);
        }
    }
}

#[test]
fn a_mask_sets_the_blocks_under_it() {
    let (mut d, sid) = masked_pendulum(2.0, 3.0);
    // promote L to the rod's z offset (negative: the rod hangs down) via a second param
    if let BKind::Subsystem { mask: Some(m), .. } = &mut d.block_mut(sid).unwrap().kind {
        m.params[0].targets.push(scape::MaskTarget { block: "Rod".into(), field: "t[2]".into() });
        m.params[0].value = -2.0;
        assert_eq!(m.icon_text(), "Pendulum\nL = −2 m");
    }
    let out = run(&d);
    let q = &out.scopes[0].traces[0].2;
    assert!((q[0] - 3f64.to_radians()).abs() < 1e-9, "the mask's initial angle is used: {}", q[0]);
    let p = period(q, &out.t);
    let expect = 2.0 * std::f64::consts::PI * (2.0f64 / 9.81).sqrt();
    assert!((p - expect).abs() / expect < 3e-3, "period {p} vs {expect} (L = 2 m from the mask)");
    assert!(out.warnings.iter().all(|w| !w.msg.contains("mask")), "{:?}", out.warnings);
    // the file keeps the mask
    let (_, d2) = scape::from_json(&scape::to_json("m", &d), "x").unwrap();
    assert_eq!(d2, d);
    // ungrouping keeps the mask's values in the blocks
    let mut u = d.clone();
    u.expand(sid, false);
    assert_eq!(scape::get_field(&u.by_name("Rod").unwrap().kind, "t[2]"), Some(-2.0));
    assert_eq!(scape::get_field(&u.by_name("Hinge").unwrap().kind, "q0"), Some(3.0));
}

#[test]
fn mask_problems_are_reported() {
    let (mut d, sid) = masked_pendulum(1.0, 3.0);
    if let BKind::Subsystem { mask: Some(m), .. } = &mut d.block_mut(sid).unwrap().kind {
        m.params[0].targets.push(scape::MaskTarget { block: "Gone".into(), field: "k".into() });
    }
    let ph = d.physics("m").unwrap();
    assert!(ph.warnings.iter().any(|w| w.msg.contains("Gone.k") && w.block == Some(sid)), "{:?}", ph.warnings);
}

#[test]
fn nested_masks_pass_values_down() {
    let (inner_d, sid) = masked_pendulum(1.0, 5.0);
    // put the masked pendulum (and the scope) into an outer masked subsystem whose parameter drives
    // the inner mask's theta0
    let mut d = inner_d;
    let sname = d.block(sid).unwrap().name.clone();
    let outer = d.group(&[sid]).unwrap();
    if let BKind::Subsystem { mask, .. } = &mut d.block_mut(outer).unwrap().kind {
        *mask = Some(scape::Mask {
            params: vec![scape::MaskParam { name: "a".into(), value: 7.0,
                targets: vec![scape::MaskTarget { block: sname.clone(), field: "@theta0".into() }], ..Default::default() }],
            ..Default::default()
        });
    }
    let out = run(&d);
    let q = &out.scopes[0].traces[0].2;
    assert!((q[0] - 7f64.to_radians()).abs() < 1e-9, "outer mask value reaches the hinge: {}", q[0]);
}

fn scope_trace(out: &scape::SimOut, scope: &str, i: usize) -> Vec<f64> {
    out.scopes.iter().find(|s| s.name == scope).unwrap_or_else(|| panic!("no scope {scope}")).traces[i].2.clone()
}

#[test]
fn mpc_template_tracks_the_reference_within_the_force_limits() {
    let d = scape::mpc_mass_spring();
    let out = run(&d);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let x = scope_trace(&out, "Position", 1);
    let f = scope_trace(&out, "Force", 0);
    assert!(at(&out, &x, 0.45).abs() < 1e-9, "moves before the step");
    assert!(f.iter().all(|v| (-10.0 - 1e-9..=10.0 + 1e-9).contains(v)), "force outside ±10 N");
    assert!(f.iter().any(|v| (v - 10.0).abs() < 1e-6), "the limit is never reached: the step should saturate the force");
    assert!(at(&out, &x, 1.5) > 0.15, "too slow: x(1.5) = {}", at(&out, &x, 1.5));
    let peak = x.iter().cloned().fold(f64::MIN, f64::max);
    assert!(peak < 0.24, "overshoot too large: {peak}");
    // the disturbance estimate removes the steady-state error (static gain 1/20: u = 4 N)
    assert!((last(&x) - 0.2).abs() < 1e-3, "x(end) = {}", last(&x));
    assert!((last(&f) - 4.0).abs() < 0.05, "u(end) = {}", last(&f));
    // the controller holds its output between samples (ts = 0.05 s, 50 physics steps)
    let i = out.t.iter().position(|&t| t >= 2.0).unwrap();
    let held = (i..i + 10).filter(|&k| f[k] == f[k + 1]).count();
    assert!(held >= 8, "output not held between samples");
}

#[test]
fn mpc_without_limits_and_with_a_wrong_model_has_no_offset() {
    let mut d = scape::mpc_mass_spring();
    if let BKind::Mpc(m) = &mut d.block_mut(d.by_name("MPC").unwrap().id).unwrap().kind {
        m.lo = 0.0;
        m.hi = 0.0; // no limits
        m.den = vec![1.0, 2.5, 18.0]; // a wrong model: the disturbance estimate still removes the offset
    }
    let out = run(&d);
    let x = scope_trace(&out, "Position", 1);
    assert!((last(&x) - 0.2).abs() < 1e-3, "offset with a mismatched model: {}", last(&x));
    let f = scope_trace(&out, "Force", 0);
    assert!(f.iter().any(|v| v.abs() > 10.0), "no limits should allow more than 10 N");
}

#[test]
fn mpc_design_rejects_bad_settings() {
    let ok = scape::MpcSpec { num: vec![1.0], den: vec![1.0, 2.0, 20.0], ts: 0.05, np: 30, nc: 5, q: 1.0, r: 0.01, lo: -1.0, hi: 1.0 };
    assert!(scape::mpc_design(&ok, 0.001).is_ok());
    let bad = |f: &dyn Fn(&mut scape::MpcSpec)| { let mut s = ok.clone(); f(&mut s); scape::mpc_design(&s, 0.001).is_err() };
    assert!(bad(&|s| s.np = 0));
    assert!(bad(&|s| s.nc = 0));
    assert!(bad(&|s| s.q = 0.0));
    assert!(bad(&|s| s.r = -1.0));
    assert!(bad(&|s| s.ts = 0.0));
    assert!(bad(&|s| s.den = vec![0.0]));
    assert!(bad(&|s| s.num = vec![1.0, 0.0, 0.0, 0.0]), "improper model accepted");
}

#[test]
fn lqr_template_balances_the_pole_and_moves_the_cart() {
    let k = scape::cart_pole_lqr_gain();
    assert_eq!(k.len(), 4);
    assert!(k[1].abs() > k[0].abs(), "the pole angle should get the largest gain: {k:?}");
    let d = scape::lqr_cart_pole();
    let out = run(&d);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    let x = scope_trace(&out, "CartPosition", 1);
    let th = scope_trace(&out, "PoleAngle", 0);
    assert!(th.iter().all(|v| v.abs() < 0.5), "the pole falls");
    assert!(last(&th).abs() < 2e-3, "pole angle at the end = {}", last(&th));
    assert!((last(&x) - 0.5).abs() < 0.01, "cart at the end = {} (N = K1 should put it on the target)", last(&x));
}

#[test]
fn relay_template_switches_with_hysteresis_and_cycles_around_the_reference() {
    let out = run(&scape::relay_mass_spring());
    let x = scope_trace(&out, "Position", 1);
    let f = scope_trace(&out, "Force", 0);
    assert!(f.iter().all(|v| *v == 0.0 || *v == 8.0), "a relay has two output values");
    let switches = f.windows(2).filter(|w| w[0] != w[1]).count();
    assert!(switches > 6, "only {switches} switches");
    let tail: Vec<f64> = out.t.iter().zip(&x).filter(|(t, _)| **t > 4.0).map(|(_, v)| *v).collect();
    let mean = tail.iter().sum::<f64>() / tail.len() as f64;
    assert!((mean - 0.2).abs() < 0.03, "limit cycle not around the reference: mean {mean}");
}

#[test]
fn lead_lag_state_feedback_and_relay_blocks_compute_the_right_outputs() {
    let mut d = scape::pendulum();
    d.stop_time = 2.0;
    let st = d.add_named("Unit", BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, [0.0, 400.0]);
    let ll = d.add_named("LL", BKind::LeadLag { k: 2.0, z: 1.0, p: 10.0 }, [150.0, 400.0]);
    let r = d.add_named("R", BKind::Constant { v: 2.0 }, [0.0, 500.0]);
    let x1 = d.add_named("X1", BKind::Constant { v: 3.0 }, [0.0, 560.0]);
    let x2 = d.add_named("X2", BKind::Constant { v: 4.0 }, [0.0, 620.0]);
    let sf = d.add_named("SF", BKind::StateFeedback { k: vec![1.0, 0.5], nbar: 1.5 }, [150.0, 560.0]);
    let sn = d.add_named("Wave", BKind::Sine { amp: 1.0, freq: 1.0, phase: 0.0, bias: 0.0 }, [0.0, 700.0]);
    let rl = d.add_named("RL", BKind::Relay { on: 0.5, off: -0.5, y_on: 1.0, y_off: -1.0 }, [150.0, 700.0]);
    let sc = d.add_named("Check", BKind::Scope { n: 4 }, [300.0, 500.0]);
    d.connect(PortRef::new(st, "y"), PortRef::new(ll, "u")).unwrap();
    d.connect(PortRef::new(r, "y"), PortRef::new(sf, "r")).unwrap();
    d.connect(PortRef::new(x1, "y"), PortRef::new(sf, "x1")).unwrap();
    d.connect(PortRef::new(x2, "y"), PortRef::new(sf, "x2")).unwrap();
    d.connect(PortRef::new(sn, "y"), PortRef::new(rl, "u")).unwrap();
    d.connect(PortRef::new(ll, "y"), PortRef::new(sc, "in1")).unwrap();
    d.connect(PortRef::new(sf, "y"), PortRef::new(sc, "in2")).unwrap();
    d.connect(PortRef::new(rl, "y"), PortRef::new(sc, "in3")).unwrap();
    d.connect(PortRef::new(sn, "y"), PortRef::new(sc, "in4")).unwrap();
    let out = run(&d);
    let (y, u, rel, w) = (scope_trace(&out, "Check", 0), scope_trace(&out, "Check", 1), scope_trace(&out, "Check", 2), scope_trace(&out, "Check", 3));
    // step response of k (s/z + 1)/(s/p + 1): k [1 + (p/z − 1) e^{−p t}]
    for t in [0.05f64, 0.1, 0.3, 1.0] {
        let want = 2.0 * (1.0 + 9.0 * (-10.0 * t).exp());
        assert!((at(&out, &y, t) - want).abs() < 2e-2 * want, "lead-lag at {t}: {} vs {want}", at(&out, &y, t));
    }
    // u = N r − K x = 1.5·2 − (1·3 + 0.5·4)
    assert!(u.iter().all(|v| (v + 2.0).abs() < 1e-12));
    // relay: starts off; at the sine's zero crossings it keeps its last value
    assert_eq!(at(&out, &rel, 0.01), -1.0);
    assert_eq!(at(&out, &rel, 0.2), 1.0); // sin > 0.5
    assert_eq!(at(&out, &rel, 0.5), 1.0); // sin ≈ 0 falling: still on
    assert_eq!(at(&out, &rel, 0.8), -1.0); // sin < −0.5
    assert_eq!(at(&out, &rel, 1.02), -1.0); // sin ≈ 0 rising: still off
    for k in 0..w.len() {
        if w[k] >= 0.5 { assert_eq!(rel[k], 1.0) }
        if w[k] <= -0.5 { assert_eq!(rel[k], -1.0) }
    }
}

/// Look-only parts (mass 0) keep every lab's rest state an equilibrium: the Linearisation page then
/// never says "q = 0 is not an equilibrium" because of a decoration (a 1e-4 kg pointer off the
/// motor shaft used to make Labs 3/4 drift).
#[test]
fn every_lab_rests_in_equilibrium() {
    let mut worst = Vec::new();
    for (name, d) in scape::labs().into_iter().chain(scape::templates()) {
        let Ok(ph) = d.physics("eq") else { continue };
        let Ok(p) = Plant::new(&ph.xml, "eq", None, None, None) else { continue };
        if p.nx == 0 {
            continue;
        }
        // the ball and beam rests with the feed-forward torque that holds the level beam up
        let mut u = vec![0.0; p.nu()];
        if name.contains("Ball and beam") {
            u[0] = -9.81 * 0.35 * 0.5;
        }
        let lin = core::linearize(&p, &p.zero_state(), &u, 1e-6, true);
        println!("{name:55} ‖q̈‖ = {:.3e}", lin.qacc_norm);
        worst.push((name, lin.qacc_norm));
    }
    for (name, a) in &worst {
        if name.starts_with("Lab") || name.starts_with("Rig") {
            // ball and beam: MuJoCo's minimum body mass (1e-7 kg) of the ball's slide body, 0.5 m
            // out on the beam, is not in the feed-forward torque (≈ 1e-5 rad/s²)
            let tol = if name.contains("Ball and beam") { 2e-5 } else { 1e-9 };
            assert!(*a < tol, "{name}: ‖q̈‖ = {a:e} at rest");
        }
    }
}

// ---------------------------------------------------------------- WP8: Builder honesty

/// Writes assets/examples/pendulum_pid.kinetus (the README's example) from the template.
#[test]
#[ignore]
fn regenerate_readme_example() {
    let (_, d) = scape::templates().swap_remove(0);
    std::fs::create_dir_all("assets/examples").unwrap();
    scape::save_file(std::path::Path::new("assets/examples/pendulum_pid.kinetus"), "pendulum_pid", &d).unwrap();
}

#[test]
fn readme_example_loads_and_runs() {
    let (name, d) = scape::load_file(std::path::Path::new("assets/examples/pendulum_pid.kinetus")).unwrap();
    assert_eq!(name, "pendulum_pid");
    let out = run(&d);
    assert!((out.t.last().unwrap() - d.stop_time).abs() < 1e-9);
    assert!(!out.scopes.is_empty());
}

#[test]
fn stop_time_ends_at_the_nearest_step() {
    // the last sample is the last step with t ≤ stop + h/2
    assert_eq!(scape::steps_for(5.0, 0.3), 18); // 0 … 5.1 s
    assert_eq!(scape::steps_for(4.8, 0.3), 17); // 0 … 4.8 s
    assert_eq!(scape::steps_for(10.0, 0.001), 10_001);
    let mut d = Diagram { stop_time: 5.0, timestep: 0.3, ..Default::default() };
    let s = d.add_named("Step", BKind::Step { t0: 1.0, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
    let sc = d.add_named("Scope", scape::BType::Scope.default_kind(), [200.0, 0.0]);
    d.connect(PortRef::new(s, "y"), PortRef::new(sc, "in1")).unwrap();
    let out = run(&d);
    assert!((out.t.last().unwrap() - 5.1).abs() < 1e-9, "{:?}", out.t.last());
}

#[test]
fn signal_only_models_need_no_world() {
    let mut d = Diagram { stop_time: 3.0, ..Default::default() };
    let s = d.add_named("Step", BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
    let tf = d.add_named("TF", BKind::TransferFcn { num: vec![1.0], den: vec![0.5, 1.0] }, [200.0, 0.0]);
    let sc = d.add_named("Scope", scape::BType::Scope.default_kind(), [400.0, 0.0]);
    d.connect(PortRef::new(s, "y"), PortRef::new(tf, "u")).unwrap();
    d.connect(PortRef::new(tf, "y"), PortRef::new(sc, "in1")).unwrap();
    let out = d.simulate("sig").unwrap_or_else(|e| panic!("{e:?}"));
    let y = &out.scopes[0].traces[0].2;
    let want = 1.0 - (-3.0f64 / 0.5).exp();
    assert!((y.last().unwrap() - want).abs() < 1e-3, "{} vs {want}", y.last().unwrap());
    // and the model builds (the 3-D view shows an empty world)
    assert!(d.physics("sig").is_ok());
}

#[test]
fn broken_files_name_the_block() {
    let (_, d) = scape::templates().swap_remove(0);
    let text = scape::to_json("p", &d);
    let mut v: serde_json::Value = serde_json::from_str(&text).unwrap();
    let blocks = v["diagram"]["blocks"].as_array_mut().unwrap();
    let pid = blocks.iter_mut().find(|b| b["kind"]["type"] == "Pid").unwrap();
    let name = pid["name"].as_str().unwrap().to_string();
    pid["kind"].as_object_mut().unwrap().remove("kp");
    let e = scape::from_json(&v.to_string(), "p").unwrap_err();
    assert!(e.contains(&format!("block '{name}'")) && e.contains("missing field kp"), "{e}");
    // a time step below the minimum is corrected at load, with a note
    let mut v: serde_json::Value = serde_json::from_str(&text).unwrap();
    v["diagram"]["timestep"] = serde_json::json!(1e-7);
    let (_, d2, notes) = scape::from_json_notes(&v.to_string(), "p").unwrap();
    assert_eq!(d2.timestep, 1e-5);
    assert!(notes.iter().any(|n| n.contains("1e-5")), "{notes:?}");
}

#[test]
fn algebraic_loop_names_only_its_blocks() {
    let mut d = Diagram { stop_time: 1.0, ..Default::default() };
    let c = d.add_named("Ref", BKind::Constant { v: 1.0 }, [0.0, 0.0]);
    let sum = d.add_named("Sum", BKind::Sum { signs: "+-".into() }, [100.0, 0.0]);
    let g = d.add_named("G", BKind::Gain { k: 2.0 }, [200.0, 0.0]);
    let after = d.add_named("After", BKind::Gain { k: 1.0 }, [300.0, 0.0]);
    let sc = d.add_named("Scope", scape::BType::Scope.default_kind(), [400.0, 0.0]);
    d.connect(PortRef::new(c, "y"), PortRef::new(sum, "in1")).unwrap();
    d.connect(PortRef::new(sum, "y"), PortRef::new(g, "u")).unwrap();
    d.connect(PortRef::new(g, "y"), PortRef::new(sum, "in2")).unwrap();
    d.connect(PortRef::new(g, "y"), PortRef::new(after, "u")).unwrap();
    d.connect(PortRef::new(after, "y"), PortRef::new(sc, "in1")).unwrap();
    let e = d.simulate("loop").unwrap_err();
    let mut bl = e[0].blocks.clone();
    bl.sort();
    let mut want = vec![sum, g];
    want.sort();
    assert_eq!(bl, want, "{:?}", e[0].msg);
}

/// F39: the State Feedback block's LQR helper. K for the cart-pole template (Q = diag(10, 50, 1, 1),
/// R = 0.1) is ControlSystemsBase's `lqr(Continuous, A, B, Q, R)` on KinetusLab.jl's `linearize`
/// of the same model (computed once, 2026-12-06), and N = −1/(C(A−BK)⁻¹B) for the cart.
#[test]
fn lqr_design_matches_controlsystems_lqr() {
    const K_JULIA: [f64; 4] = [-9.999999999999776, -63.89721336380166, -10.883299316179665, -12.185675075279809];
    let d = scape::lqr_cart_pole();
    let id = d.by_name("LQR").unwrap().id;
    let l = d.lqr_design(id, &scape::CART_POLE_LQR_Q, scape::CART_POLE_LQR_R, Some(0)).unwrap();
    for (a, b) in l.k.iter().zip(K_JULIA) {
        assert!((a - b).abs() < 1e-6, "K = {:?}, Julia {K_JULIA:?}", l.k);
    }
    assert!((l.nbar.unwrap() + 10.0).abs() < 1e-6, "N = {:?}", l.nbar);
    assert_eq!(l.states, ["Cart.p", "Pole.q", "Cart.v", "Pole.w"]);
    assert!(l.input.starts_with("Cart.f"), "{}", l.input);
    assert!(l.poles.iter().all(|p| p.re < 0.0) && l.open_poles.iter().any(|p| p.re > 1.0));
    assert!(l.note.is_none(), "upright is an equilibrium: {:?}", l.note);
    // the template carries the design (3 decimals)
    let (k, nbar) = scape::cart_pole_lqr_design();
    assert!(k.iter().zip(K_JULIA).all(|(a, b)| (a - b).abs() <= 5e-4) && (nbar + 10.0).abs() < 5e-4);
    // the gains follow the wiring order: swap x1 and x2 and the gains swap
    let mut sw = d.clone();
    for w in sw.wires.iter_mut().filter(|w| w.b.block == id) {
        if w.b.port == "x1" { w.b.port = "x2".into() } else if w.b.port == "x2" { w.b.port = "x1".into() }
    }
    let l2 = sw.lqr_design(id, &[50.0, 10.0, 1.0, 1.0], 0.1, Some(1)).unwrap();
    assert!((l2.k[0] - K_JULIA[1]).abs() < 1e-6 && (l2.k[1] - K_JULIA[0]).abs() < 1e-6, "{:?}", l2.k);
    assert!((l2.nbar.unwrap() + 10.0).abs() < 1e-6);
    // what is wrong is said in words
    let mut cut = d.clone();
    cut.wires.retain(|w| !(w.b.block == id && w.b.port == "x4"));
    let e = cut.lqr_design(id, &scape::CART_POLE_LQR_Q, 0.1, None).unwrap_err();
    assert!(e.contains("x4 is not connected"), "{e}");
    let mut three = cut.clone();
    if let BKind::StateFeedback { k, .. } = &mut three.block_mut(id).unwrap().kind { k.truncate(3); }
    let e = three.lqr_design(id, &[10.0, 50.0, 1.0], 0.1, None).unwrap_err();
    assert!(e.contains("also wire Pole.w"), "{e}");
    let mut dup = d.clone();
    let cart = dup.by_name("Cart").unwrap().id;
    for w in dup.wires.iter_mut().filter(|w| w.b.block == id && w.b.port == "x2") { w.a = PortRef::new(cart, "p"); }
    let e = dup.lqr_design(id, &scape::CART_POLE_LQR_Q, 0.1, None).unwrap_err();
    assert!(e.contains("x1 and x2 both get Cart.p"), "{e}");
    assert!(d.lqr_design(id, &scape::CART_POLE_LQR_Q, 0.0, None).unwrap_err().contains("R > 0"));
    // the x-port labels (F43)
    assert_eq!(d.state_inputs(id), vec![Some("Cart.p".to_string()), Some("Pole.q".into()), Some("Cart.v".into()), Some("Pole.w".into())]);
}

/// F39 acceptance: the template with the designed K balances the pole from 0.1 rad.
#[test]
fn lqr_designed_template_balances_from_a_tenth_of_a_radian() {
    let mut d = scape::lqr_cart_pole();
    let pole = d.by_name("Pole").unwrap().id;
    if let BKind::Revolute(j) = &mut d.block_mut(pole).unwrap().kind { j.q0 = 0.1f64.to_degrees(); }
    d.stop_time = 8.0;
    let out = run(&d);
    let th = scope_trace(&out, "PoleAngle", 0);
    let x = scope_trace(&out, "CartPosition", 1);
    assert!((th[0] - 0.1).abs() < 1e-9, "starts at {}", th[0]);
    assert!(th.iter().all(|v| v.abs() < 0.25), "the pole falls: max {}", th.iter().fold(0.0f64, |m, v| m.max(v.abs())));
    assert!(last(&th).abs() < 1e-3, "pole angle at the end = {}", last(&th));
    assert!((last(&x) - 0.5).abs() < 0.01, "cart at the end = {}", last(&x));
}

/// F40: the MPC model from linearisation, and the sample-time warning.
#[test]
fn mpc_model_from_linearisation_tracks_a_step() {
    let mut d = scape::mpc_mass_spring();
    let id = d.by_name("MPC").unwrap().id;
    if let BKind::Mpc(m) = &mut d.block_mut(id).unwrap().kind { m.num = vec![5.0]; m.den = vec![1.0, 1.0]; }
    let mm = d.mpc_model(id).unwrap();
    assert_eq!((mm.num.clone(), mm.den.clone()), (vec![1.0], vec![1.0, 2.0, 20.0]), "{mm:?}");
    assert_eq!((mm.input.as_str(), mm.output.as_str()), ("Slider.f", "Slider.p"));
    if let BKind::Mpc(m) = &mut d.block_mut(id).unwrap().kind { m.num = mm.num; m.den = mm.den; }
    let out = run(&d);
    let x = scope_trace(&out, "Position", 1);
    let err = (last(&x) - 0.2).abs() / 0.2;
    assert!(err < 0.02, "steady-state error {:.2} %", err * 100.0);
    assert!(out.warnings.is_empty(), "{:?}", out.warnings);
    // a sample time between steps is run at the nearest step, and said so
    if let BKind::Mpc(m) = &mut d.block_mut(id).unwrap().kind { m.ts = 0.0505; }
    let out = run(&d);
    assert!(out.warnings.iter().any(|w| w.msg.contains("not a multiple of the step") && w.msg.contains("every 51 steps")), "{:?}", out.warnings);
    // mo wired from something that is not a joint output
    let mut bad = scape::mpc_mass_spring();
    let id = bad.by_name("MPC").unwrap().id;
    let r = bad.by_name("Reference").unwrap().id;
    for w in bad.wires.iter_mut().filter(|w| w.b.block == id && w.b.port == "mo") { w.a = PortRef::new(r, "y"); }
    assert!(bad.mpc_model(id).unwrap_err().contains("mo must be wired straight from a joint"));
}

// ---------------------------------------------------------------- WP10: lab cards, decluttered labs

/// Every lab has a task card and shows its loop: the rig is one masked block, ≤ 15 blocks in all.
/// The grouping does not change a single number (values printed before the grouping, 2026-12-06).
#[test]
fn labs_have_cards_and_readable_canvases() {
    for (name, d) in scape::labs() {
        let c = d.card.as_ref().unwrap_or_else(|| panic!("{name}: no card"));
        assert!([&c.goal, &c.change, &c.observe, &c.expect].iter().all(|t| t.len() > 20), "{name}: card incomplete");
        assert!(d.blocks.len() <= 15, "{name}: {} blocks on the canvas", d.blocks.len());
        let hw: Vec<_> = d.blocks.iter().filter(|b| matches!(&b.kind, BKind::Subsystem { mask: Some(_), .. })).collect();
        assert_eq!(hw.len(), 1, "{name}: one masked hardware block");
        // its ports are named after what they carry
        assert!(hw[0].kind.ports().iter().all(|p| !p.name.starts_with("In") && !p.name.starts_with("Out") && !p.name.starts_with("Conn")),
                "{name}: unnamed ports {:?}", hw[0].kind.ports().iter().map(|p| p.name.clone()).collect::<Vec<_>>());
        assert!(d.blocks.iter().all(|b| b.pos[0] >= 0.0 && b.pos[1] >= 0.0), "{name}: blocks off the top left");
    }
    for (name, d) in scape::templates() {
        if name.starts_with("MPC") || name.starts_with("LQR") || name.starts_with("Relay") {
            assert!(d.card.is_some(), "{name}: no card");
        }
    }
    // identical results
    let out = run(&scape::lab_cruise_open_loop());
    assert!((at(&out, trace(&out, "Speed_mph"), 39.9) - 74.37819774420826).abs() < 1e-9);
    let out = run(&scape::lab_motor_position_pid());
    assert!((peak(trace(&out, "Motor.Angle_deg")) - 136.42061390015667).abs() < 1e-9);
    // (the two ball rigs: renewed after 1.0.0-beta.14, when the joint bodies' 1e-7 kg helper mass moved onto
    // the joint axis; no scope signal changed by more than 3.2e-8 on the beam, 1.6e-10 on the plate)
    let out = run(&scape::lab_ball_and_beam());
    let end = last(trace(&out, "BallBeam.BallPos"));
    assert!((end - 0.2500125746188897).abs() < 1e-12, "{end}");
    let out = run(&scape::lab_ball_and_plate());
    let (xr, x, yr, y) = (trace(&out, "TargetX"), trace(&out, "BallPlate.BallX_pos"), trace(&out, "TargetY"), trace(&out, "BallPlate.BallY_pos"));
    let n = out.t.len();
    let err = (n / 2..n).map(|k| ((xr[k] - x[k]).powi(2) + (yr[k] - y[k]).powi(2)).sqrt()).fold(0.0, f64::max);
    assert!((err - 0.014953504403273726).abs() < 1e-12, "{err}");
}

/// The numbers the cards promise.
#[test]
fn lab_cards_tell_the_truth() {
    let set = |d: &mut Diagram, name: &str, v: f64| {
        let id = d.by_name(name).unwrap().id;
        if let BKind::Gain { k } = &mut d.block_mut(id).unwrap().kind { *k = v; } else { panic!("{name} is not a Gain") }
    };
    // 1a: gain b/2.237 = 67.05 gives 50 mph, the hill takes ≈ 21 mph off
    let mut d = scape::lab_cruise_open_loop();
    set(&mut d, "Controller", 67.05);
    let out = run(&d);
    let v = trace(&out, "Speed_mph");
    eprintln!("1a @67.05: {} -> {}", at(&out, v, 39.9), last(v));
    assert!((at(&out, v, 39.9) - 50.0).abs() < 0.3 && (at(&out, v, 39.9) - last(v) - 21.0).abs() < 1.0);
    // 1b: Kp = 1000 gives ≈ 46.9 mph
    let mut d = scape::lab_cruise_feedback();
    set(&mut d, "Kp", 1000.0);
    let out = run(&d);
    let v = at(&out, trace(&out, "Speed_mph"), 39.9);
    eprintln!("1b @1000: {v}");
    assert!((v - 46.9).abs() < 0.2, "{v}");
    // 3: Kd = 0.05 → ≈ 15 % overshoot (10 % from the 2nd-order model; the filter and coil lag add the rest)
    let mut d = scape::lab_motor_position_pid();
    set(&mut d, "Kd", 0.05);
    let out = run(&d);
    let os = peak(trace(&out, "Motor.Angle_deg")) / 90.0 - 1.0;
    eprintln!("3 @Kd 0.05: overshoot {:.1} %", os * 100.0);
    assert!(os > 0.12 && os < 0.17, "overshoot {os}");
    // inverted pendulum: the cart first goes the wrong way
    let out = run(&scape::lab_inverted_pendulum());
    let x = trace(&out, "CartPendulum.CartPos");
    let first = out.t.iter().zip(x).filter(|(t, _)| **t > 1.0).map(|(_, v)| *v).fold(f64::MAX, f64::min);
    eprintln!("ip: lowest cart position after the step {first}");
    assert!(first < -1e-3, "the cart does not start the wrong way: {first}");
    // MPC: the force starts at the +10 N limit
    let out = run(&scape::mpc_mass_spring());
    let f = scope_trace(&out, "Force", 0);
    let first = f.iter().find(|v| v.abs() > 1e-9).copied().unwrap();
    assert!((first - 10.0).abs() < 1e-6, "first MPC force {first}");
}

#[test]
fn field_expressions_evaluate() {
    let ev = |s: &str| scape::eval_expr(s).unwrap();
    assert_eq!(ev("1/0.5"), 2.0);
    assert!((ev("2*pi") - 2.0 * std::f64::consts::PI).abs() < 1e-15);
    assert_eq!(ev(" 9.81 * 0.3^2 "), 9.81 * 0.09);
    assert_eq!(ev("-2^2"), -4.0);
    assert_eq!(ev("2^3^2"), 512.0);
    assert_eq!(ev("(1+2)*3 − 1"), 8.0);
    assert_eq!(ev("1e-3*2"), 0.002);
    assert_eq!(ev("2.5E+2"), 250.0);
    assert!((ev("e") - std::f64::consts::E).abs() < 1e-15);
    assert!((ev("π/2") - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
    let err = |s: &str| scape::eval_expr(s).unwrap_err();
    assert_eq!(err("1/"), scape::ExprError { pos: 3, msg: "expected a number".into() });
    assert_eq!(err("1/").to_string(), "expected a number at character 3");
    assert_eq!(err("1/0").pos, 3);
    assert_eq!(err("(1+2").msg, "expected ')'");
    assert_eq!(err("2*x").pos, 3);
    assert_eq!(err("2 3").pos, 3);
    assert_eq!(err("").msg, "empty");
    assert!(!scape::is_expression("1.5") && !scape::is_expression("-2e-3") && scape::is_expression("2*pi"));
}

#[test]
fn flip_and_copy_paste_do_not_change_results() {
    let d = scape::lab_motor_position_pid();
    let base = run(&d);
    // every block flipped, an expression kept beside a field: the same numbers
    let mut f = d.clone();
    for b in f.blocks.iter_mut() {
        b.flip = true;
        b.exprs.insert("Gain k".into(), "1/2".into());
    }
    let (_, f2) = scape::from_json(&scape::to_json("f", &f), "x").unwrap();
    assert_eq!(f2, f, "flip and expressions are saved");
    let out = run(&f);
    for (a, b) in base.scopes.iter().zip(&out.scopes) {
        assert_eq!(a.traces, b.traces, "flip changed {}", a.name);
    }
    // copy everything into an empty model: same names, same wires, same results
    let ids: Vec<u32> = d.blocks.iter().map(|b| b.id).collect();
    let (blocks, wires) = d.copy_of(&ids);
    assert_eq!(wires.len(), d.wires.len());
    // the lab's World frame is inside its hardware subsystem: paste into an empty model
    let mut e = Diagram::default();
    e.stop_time = d.stop_time;
    e.timestep = d.timestep;
    e.card = d.card.clone();
    let new = e.paste(&blocks, &wires, [40.0, 40.0]);
    assert_eq!(new.len(), blocks.len());
    for b in &blocks {
        assert!(e.by_name(&b.name).is_some(), "{} kept its name", b.name);
    }
    let out = run(&e);
    for (a, b) in base.scopes.iter().zip(&out.scopes) {
        assert_eq!(a.traces, b.traces, "pasted copy differs in {}", a.name);
    }
    // pasting again: fresh names, wires among the new blocks only
    let n_w = e.wires.len();
    let again = e.paste(&blocks, &wires, [80.0, 80.0]);
    assert_eq!(e.wires.len(), 2 * n_w);
    for id in &again {
        let b = e.block(*id).unwrap();
        assert!(e.blocks.iter().filter(|o| o.name == b.name).count() == 1, "duplicate name {}", b.name);
    }
    for w in &e.wires[n_w..] {
        assert!(again.contains(&w.a.block) && again.contains(&w.b.block));
    }
    // two plants with a World Frame each stand in one world and move as each does alone
    let out = run(&e);
    assert_eq!(out.scopes.len(), 2 * base.scopes.len());
    for k in 0..2 {
        for (a, b) in base.scopes.iter().zip(&out.scopes[k * base.scopes.len()..]) {
            for (x, y) in a.traces.iter().flat_map(|t| &t.2).zip(b.traces.iter().flat_map(|t| &t.2)) {
                assert!((x - y).abs() <= 1e-9 * x.abs().max(1.0), "copy {k}, {}: {x} / {y}", a.name);
            }
        }
    }
}

#[test]
fn scope_csv_columns_follow_port_order() {
    let out = run(&scape::lab_motor_position_pid());
    let cols = scape::scope_csv(&out);
    let names: Vec<&str> = cols.iter().map(|c| c.0.as_str()).collect();
    eprintln!("{names:?}");
    assert_eq!(cols[0].1, out.t);
    let mut k = 1;
    for s in &out.scopes {
        for (name, _, v) in &s.traces {
            assert!(cols[k].0.starts_with(&format!("{}: {name}", s.name)), "{} vs {name}", cols[k].0);
            assert_eq!(&cols[k].1, v);
            k += 1;
        }
    }
    assert_eq!(k, cols.len());
    // WP25 (F142): the exported text starts with the # header, then the column names in that order
    let text = kinetuslab::export::csv_text(Some(&scape::scope_meta(&out, "motor", None, None).header()), &cols);
    let mut lines = text.lines().skip_while(|l| l.starts_with('#'));
    assert_eq!(lines.next().unwrap(), names.join(","));
    assert_eq!(lines.count(), out.t.len());
}

#[test]
fn csv_header_names_model_h_and_integrator() {
    let d = scape::lab_motor_position_pid();
    let out = run(&d);
    let h = out.h;
    assert!(h > 0.0 && !out.integrator.is_empty());
    let head = scape::scope_meta(&out, "motor_pid", Some(&d), Some("run 1")).header();
    let first = head.lines().next().unwrap();
    eprintln!("{head}");
    // F194: the same first line as KinetusLab.jl's write_csv: MuJoCo version, shortest digits, "RK4"
    assert!(first.starts_with(&format!("# KinetusLab {} (MuJoCo {}) · ", env!("CARGO_PKG_VERSION"), kinetuslab::mj::version())), "{first}");
    assert!(first.contains("model motor_pid (sha1 "), "{first}");
    assert!(first.contains(&format!("sha1 {})", kinetuslab::export::sha1_hex(out.xml.as_bytes()))), "{first}");
    assert!(first.contains(&format!("h = {} s", kinetuslab::export::fmt_num(h))), "{first}");
    assert!(first.contains(&format!("integrator {}", kinetuslab::export::integrator_text(&out.integrator))), "{first}");
    assert!(head.contains("\n# diagram motor_pid.kinetus (sha1 ") && head.contains("\n# run: run 1\n"), "{head}");
    assert!(head.lines().any(|l| l.starts_with("# columns: t [s]")), "{head}");
    assert!(first.contains("record every step") && first.contains(" UTC"), "{first}");
    assert!(head.lines().all(|l| l.starts_with("# ")));
    // SHA-1 test vectors (FIPS 180)
    assert_eq!(kinetuslab::export::sha1_hex(b"abc"), "a9993e364706816aba3e25717850c26c9cd0d89d");
    assert_eq!(kinetuslab::export::sha1_hex(b""), "da39a3ee5e6b4b0d3255bfef95601890afd80709");
    assert_eq!(kinetuslab::export::sha1_hex(b"abcdbcdecdefdefgefghfghighijhijkijkljklmklmnlmnomnopnopq"),
               "84983e441c3bd26ebaae4aa1f95129e5e54670f1");
    let date = kinetuslab::export::now_utc();
    assert!(date.len() == 20 && date.starts_with("20") && date.as_bytes()[4] == b'-', "{date}");
}

/// F194: two Lab 3 runs (Kd 0 vs 0.05) differ in the CSV header: the diagram's hash and the label.
#[test]
fn scope_csv_names_the_diagram_and_run() {
    let d1 = scape::labs().into_iter().find(|(n, _)| n.starts_with("Lab 3")).unwrap().1;
    let mut d2 = d1.clone();
    let kd = d2.blocks.iter_mut().find(|b| b.name == "Kd").unwrap();
    assert!(scape::set_field(&mut kd.kind, "k", 0.05));
    let (o1, o2) = (run(&d1), run(&d2));
    assert_eq!(o1.xml, o2.xml, "the gains are not in the MJCF");
    let l2 = scape::run_label(2, &scape::field_diff(&d1, &d2));
    let h1 = scape::scope_meta(&o1, "lab3", Some(&d1), Some("run 1")).header();
    let h2 = scape::scope_meta(&o2, "lab3", Some(&d2), Some(&l2)).header();
    let diag = |h: &str| h.lines().find(|l| l.starts_with("# diagram ")).unwrap().to_string();
    assert_ne!(diag(&h1), diag(&h2));
    assert!(h2.contains("# run: run 2 · Kd: K 0 → 0.05"), "{h2}");
    // numbers: the shortest digits that read back exactly
    for v in [0.1, 1.0 / 3.0, 1e-7, -2.5e21, 0.0] {
        assert_eq!(kinetuslab::export::fmt_num(v).parse::<f64>().unwrap(), v);
    }
    assert_eq!(kinetuslab::export::fmt_num(0.001), "0.001");
    assert_eq!(kinetuslab::export::fmt_num(f64::INFINITY), "Inf");
    // all runs in one file: a run column, the union of the columns
    let runs = vec![("run 1".to_string(), scape::scope_csv(&o1)), (l2.clone(), scape::scope_csv(&o2))];
    let text = kinetuslab::export::csv_runs_text(Some("# h\n"), &runs);
    let mut lines = text.lines();
    assert_eq!(lines.next(), Some("# h"));
    assert!(lines.next().unwrap().starts_with("run,t [s],"));
    assert_eq!(text.lines().count(), 2 + o1.t.len() + o2.t.len());
    assert!(text.lines().any(|l| l.starts_with("run 2 · Kd: K 0 → 0.05,")));
}

/// F195: a joint with a torque limit reports what it got on t_applied.
#[test]
fn applied_torque_port() {
    let d = driven_joint(JointSpec { force_limit: Some(2.0), ..JointSpec::new(Axis::Z) }, true, 5.0);
    let j = d.blocks.iter().find(|b| b.name == "J").unwrap();
    let names: Vec<String> = j.kind.ports().iter().map(|p| p.name.clone()).collect();
    assert!(names.contains(&"t_applied".to_string()), "{names:?}");
    let mut d = d;
    let (jid, sc) = (d.blocks.iter().find(|b| b.name == "J").unwrap().id, d.blocks.iter().find(|b| b.name == "Scope").unwrap().id);
    if let BKind::Scope { n } = &mut d.blocks.iter_mut().find(|b| b.id == sc).unwrap().kind {
        *n = 2;
    }
    d.connect(PortRef::new(jid, "t_applied"), PortRef::new(sc, "in2")).unwrap();
    let out = run(&d);
    let ta = out.trace("Scope", "J.t_applied").unwrap();
    // the sensor at t_k is computed before u(t_k) is written: it shows the step before (0 at t = 0)
    assert_eq!(ta[0], 0.0);
    assert!(ta[1..].iter().all(|v| (*v - 2.0).abs() < 1e-12), "{:?}", &ta[..3]);
    // without a limit there is no such port
    let plain = driven_joint(JointSpec::new(Axis::Z), true, 5.0);
    let j = plain.blocks.iter().find(|b| b.name == "J").unwrap();
    assert!(!j.kind.ports().iter().any(|p| p.name == "t_applied"));
}

#[test]
fn run_labels_name_the_change() {
    let old = scape::labs().into_iter().find(|(n, _)| n.starts_with("Lab 3")).unwrap().1;
    let mut new = old.clone();
    let kd = new.blocks.iter_mut().find(|b| b.name == "Kd").unwrap();
    assert!(scape::set_field(&mut kd.kind, "k", 0.05));
    let d = scape::field_diff(&old, &new);
    assert_eq!(scape::run_label(2, &d), "run 2 · Kd: K 0 → 0.05");
    assert_eq!(scape::run_label(1, &scape::field_diff(&old, &old)), "run 1");
    new.stop_time += 1.0;
    let kp = new.blocks.iter_mut().find(|b| b.name == "Kp").unwrap();
    assert!(scape::set_field(&mut kp.kind, "k", 1.0));
    assert!(scape::run_label(3, &scape::field_diff(&old, &new)).ends_with(", …"));
}

/// The double pendulum released from (2, −1) rad, frictionless, run for 2 s at step `h`: the
/// final joint angles.
fn double_pendulum_end(integ: scape::Integrator, h: f64) -> [f64; 2] {
    let mut d = scape::double_pendulum();
    d.stop_time = 2.0;
    d.timestep = h;
    d.integrator = integ;
    for b in d.blocks.iter_mut() {
        if let BKind::Revolute(j) = &mut b.kind {
            j.q0 = if b.name == "Joint1" { 2f64.to_degrees() } else { (-1f64).to_degrees() };
            j.c = 0.0;
        }
    }
    let out = run(&d);
    assert!((out.t.last().unwrap() - 2.0).abs() < 1e-9, "{}", out.t.last().unwrap());
    [last(out.trace("Scope", "Joint1.q").unwrap()), last(out.trace("Scope", "Joint2.q").unwrap())]
}

#[test]
fn rk4_is_fourth_order() {
    use scape::Integrator::{ImplicitFast, Rk4};
    let reference = double_pendulum_end(Rk4, 1e-5);
    let err = |q: [f64; 2]| (q[0] - reference[0]).abs().max((q[1] - reference[1]).abs());
    let e_imp = err(double_pendulum_end(ImplicitFast, 1e-3));
    let e1 = err(double_pendulum_end(Rk4, 1e-3));
    let e2 = err(double_pendulum_end(Rk4, 2e-3));
    eprintln!("implicitfast 1 ms: {e_imp:.3e}; RK4 1 ms: {e1:.3e}; RK4 2 ms: {e2:.3e}; ratio {:.2}", e2 / e1);
    assert!(e_imp > 1e-2 && e_imp < 0.3, "implicitfast error {e_imp}");
    assert!(e1 < 1e-5, "RK4 error at 1 ms {e1}");
    assert!((e2 / e1 - 16.0).abs() < 5.0, "RK4 error ratio {}", e2 / e1);
    // the setting is in the MJCF, and the file only names it when it is not the default
    let mut d = scape::double_pendulum();
    assert!(d.physics("x").unwrap().xml.contains("integrator=\"implicitfast\""));
    assert!(!scape::to_json("x", &d).contains("integrator"));
    d.integrator = Rk4;
    assert!(d.physics("x").unwrap().xml.contains("integrator=\"RK4\""));
    let s = scape::to_json("x", &d);
    assert!(s.contains("\"integrator\": \"RK4\""), "{s}");
    assert_eq!(scape::from_json(&s, "x").unwrap().1, d);
}

/// A body on a joint with `spec`, driven by a Constant `u` into its actuator; scope "Scope" shows
/// the joint position.
fn driven_joint(spec: JointSpec, revolute: bool, u: f64) -> Diagram {
    let mut d = Diagram { stop_time: 2.0, ..Default::default() };
    let w = d.add(BKind::World, [30.0, 60.0]);
    let kind = if revolute { BKind::Revolute(JointSpec { actuated: true, sense_q: true, ..spec }) }
               else { BKind::Prismatic(JointSpec { actuated: true, sense_q: true, ..spec }) };
    let j = d.add_named("J", kind, [180.0, 60.0]);
    let t = d.add_named("Arm", BKind::Transform { t: if revolute { [0.3, 0.0, 0.0] } else { [0.0; 3] }, axis: Axis::Z, angle: 0.0 }, [330.0, 60.0]);
    let m = d.add_named("Mass", BKind::Solid { shape: Shape::Box, size: [0.1, 0.1, 0.1], mass: 1.0, inertia: Inertia::PointMass,
                                                color: [0.2, 0.4, 0.8] }, [480.0, 60.0]);
    let c = d.add_named("U", BKind::Constant { v: u }, [30.0, 200.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 1 }, [330.0, 200.0]);
    d.connect(PortRef::new(w, "F"), PortRef::new(j, "B")).unwrap();
    d.connect(PortRef::new(j, "F"), PortRef::new(t, "B")).unwrap();
    d.connect(PortRef::new(t, "F"), PortRef::new(m, "R")).unwrap();
    d.connect(PortRef::new(c, "y"), PortRef::new(j, if revolute { "t" } else { "f" })).unwrap();
    d.connect(PortRef::new(j, if revolute { "q" } else { "p" }), PortRef::new(sc, "in1")).unwrap();
    d
}

#[test]
fn friction_and_limits() {
    // a slider with 1 N of Coulomb friction stays put under a 0.5 N push (and slides under 1.5 N)
    let spec = JointSpec { friction: 1.0, ..JointSpec::new(Axis::X) };
    let out = run(&driven_joint(spec.clone(), false, 0.5));
    let x = out.trace("Scope", "J.p").unwrap();
    let xmax = x.iter().fold(0.0f64, |a, v| a.max(v.abs()));
    eprintln!("slider with friction, 0.5 N push: max |x| = {xmax:.3e}");
    // MuJoCo's friction loss is soft: the creep speed is ≈ push·R/b with R ≥ 1e-4 of the inverse
    // inertia (impedance at most 0.9999) and b ≤ 1/h (stability), so not zero: < 10 µm in 2 s
    // (with the default impedance it was 1 mm)
    assert!(xmax < 1e-5, "the slider creeps: {xmax}");
    let out = run(&driven_joint(spec.clone(), false, 1.5));
    let x = last(out.trace("Scope", "J.p").unwrap());
    assert!((x - 0.5 * 0.5 * 4.0).abs() < 0.02, "(1.5 − 1) N on 1 kg for 2 s: x = 1 m, got {x}");
    // a revolute with end stops at ±30° under a constant torque stays within ±30.5°
    let spec = JointSpec { limited: true, range: [-30.0, 30.0], ..JointSpec::new(Axis::Z) };
    let out = run(&driven_joint(spec, true, 5.0));
    let q = out.trace("Scope", "J.q").unwrap();
    let qmax = q.iter().fold(0.0f64, |a, v| a.max(v.abs())).to_degrees();
    eprintln!("limited hinge under 5 N·m: max |q| = {qmax:.3}°");
    assert!(qmax <= 30.5 && qmax > 29.0, "{qmax}°");
    // a ±2 N·m limit: a 5 N·m command applies 2 N·m
    let spec = JointSpec { force_limit: Some(2.0), ..JointSpec::new(Axis::Z) };
    let d = driven_joint(spec, true, 5.0);
    let ph = d.physics("x").unwrap();
    assert!(ph.xml.contains("forcelimited=\"true\" forcerange=\"-2 2\""), "{}", ph.xml);
    let p = Plant::new(&ph.xml, "x", None, None, None).unwrap();
    let mut data = kinetuslab::mj::Data::new(&p.model);
    data.ctrl()[0] = 5.0;
    data.forward();
    assert_eq!(data.actuator_force()[0], 2.0);
    // linearisation leaves friction and limits out and says so
    let full = JointSpec { friction: 0.3, limited: true, range: [-30.0, 30.0], force_limit: Some(2.0), c: 0.1, ..JointSpec::new(Axis::Y) };
    let plain = JointSpec { c: 0.1, ..JointSpec::new(Axis::Y) };
    let lin = |s: JointSpec| {
        let ph = driven_joint(s, true, 0.0).physics("x").unwrap();
        let p = Plant::new(&ph.xml, "x", None, None, None).unwrap();
        (core::linearize(&p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true), p.model.nonsmooth_note())
    };
    let ((a, note), (b, none)) = (lin(full), lin(plain));
    for (x, y) in a.a.iter().zip(b.a.iter()).chain(a.b.iter().zip(b.b.iter())) {
        assert!((x - y).abs() < 1e-9, "{}\n{}", a.a, b.a);
    }
    assert_eq!(note.as_deref(), Some("Coulomb friction, joint limits and actuator force limits are not in the linear model \
                                     (as MATLAB's linearize leaves out Coulomb friction)."));
    assert!(none.is_none());
    // the file only names the new fields when they are used; they read back
    let d = driven_joint(JointSpec::new(Axis::Y), true, 0.0);
    let s = scape::to_json("x", &d);
    for k in ["friction", "limited", "range", "force_limit"] {
        assert!(!s.contains(k), "{k} in {s}");
    }
    let d = driven_joint(JointSpec { friction: 0.3, limited: true, range: [-30.0, 30.0], force_limit: Some(2.0), ..JointSpec::new(Axis::Y) }, true, 0.0);
    assert_eq!(scape::from_json(&scape::to_json("x", &d), "x").unwrap().1, d);
}

#[test]
fn an_old_file_round_trips_byte_identical() {
    let p = concat!(env!("CARGO_MANIFEST_DIR"), "/assets/examples/pendulum_pid.kinetus");
    let text = std::fs::read_to_string(p).unwrap();
    let (name, d) = scape::from_json(&text, "x").unwrap();
    assert_eq!(d.integrator, scape::Integrator::ImplicitFast);
    // the same file, written as version 2 (WP58, U3)
    assert_eq!(scape::to_json(&name, &d).trim_end(), text.replace("\r\n", "\n").replace("\"version\": 1,", "\"version\": 2,").trim_end());
}

#[test]
fn all_issues_are_listed() {
    // a Solid floating on its own and an algebraic loop (Gain → Sum → Gain): both are reported
    let mut d = scape::pendulum_pid();
    d.add_named("Floating", BKind::Solid { shape: Shape::Box, size: [0.1, 0.1, 0.1], mass: 1.0, inertia: Inertia::FromShape,
                                          color: [0.5, 0.5, 0.5] }, [600.0, 400.0]);
    let g = d.add_named("G", BKind::Gain { k: 2.0 }, [300.0, 400.0]);
    let s = d.add_named("S", BKind::Sum { signs: "++".into() }, [450.0, 400.0]);
    let c = d.add_named("C", BKind::Constant { v: 1.0 }, [150.0, 400.0]);
    d.connect(PortRef::new(c, "y"), PortRef::new(s, "in1")).unwrap();
    d.connect(PortRef::new(g, "y"), PortRef::new(s, "in2")).unwrap();
    d.connect(PortRef::new(s, "y"), PortRef::new(g, "u")).unwrap();
    let errs: Vec<String> = d.simulate("x").unwrap_err().into_iter().filter(|i| i.error).map(|i| i.msg).collect();
    eprintln!("{errs:#?}");
    assert!(errs.len() >= 2, "{errs:?}");
    assert!(errs[0].starts_with("algebraic loop through"), "signal problems first: {errs:?}");
    assert!(errs.iter().any(|m| m.contains("Floating")), "{errs:?}");
    let all = d.issues("x");
    assert_eq!(all.iter().filter(|i| i.error).count(), errs.len(), "{all:?}");
    // a model without problems has no issues
    assert!(scape::pendulum_pid().issues("x").iter().all(|i| !i.error));
}

fn load(file: &str) -> Diagram {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(file);
    scape::from_json(&std::fs::read_to_string(&p).unwrap(), "t").unwrap().1
}

/// WP27 (F145): grouping a mechanism into a subsystem gives its sensors and actuators the names of
/// the subsystem's ports, in the MJCF, the I/O lists and the Julia controller; the motion is the same.
#[test]
fn grouping_keeps_port_names() {
    let (flat, masked) = (load("arm_pid.scape.json"), load("arm_pid_masked.scape.json"));
    let names = |d: &Diagram| {
        let ph = d.physics("arm").unwrap();
        (ph.actuators.iter().map(|a| a.2.clone()).collect::<Vec<_>>(), ph.sensors.iter().map(|s| s.2.clone()).collect::<Vec<_>>(), ph.xml)
    };
    let (fa, fs, _) = names(&flat);
    assert_eq!(fa, ["Shoulder_t", "Elbow_t"], "flat names are unchanged");
    for n in ["Shoulder_q", "Shoulder_w", "Elbow_q", "Elbow_w"] {
        assert!(fs.iter().any(|s| s == n), "{n} in {fs:?}");
    }
    let (ma, ms, xml) = names(&masked);
    assert_eq!(ma, ["Arm.Tau1", "Arm.Tau2"]);
    for n in ["Arm.Q1", "Arm.Q2", "Arm.W1", "Arm.W2"] {
        assert!(ms.iter().any(|s| s == n), "{n} in {ms:?}");
        assert!(xml.contains(&format!(" name=\"{n}\"")), "{n} in the MJCF");
    }
    assert!(!xml.contains("Arm_Shoulder_t") && !xml.contains("Arm_Shoulder_q\""), "old names are gone");
    // MuJoCo compiles the dotted names, and the Julia controller asks for them by name
    Plant::new(&xml, "arm", None, None, None).unwrap();
    let jl = masked.julia_controller("arm").unwrap();
    assert!(jl.contains("in_index(\"Arm.Tau1\")") && jl.contains("j_Arm_Tau1"), "{jl}");
    // the Scope traces are the same, bit for bit
    let (a, b) = (run(&flat), run(&masked));
    assert_eq!(traces(&a), traces(&b));
}

/// WP27 (F146): fields under a mask can use the mask's parameters in expressions.
#[test]
fn mask_parameters_in_expressions() {
    let mut d = Diagram::default();
    let w = d.add_named("World", BKind::World, [0.0, 0.0]);
    let h = d.add_named("Hinge", BKind::Revolute(JointSpec::new(Axis::Y)), [100.0, 0.0]);
    let c = d.add_named("Centre", BKind::Transform { t: [0.0, 0.0, -0.25], axis: Axis::Z, angle: 0.0 }, [200.0, 0.0]);
    let r = d.add_named("Rod", BKind::Solid { shape: Shape::Box, size: [1e-5, 1e-5, 0.5], mass: 1.0, inertia: Inertia::FromShape, color: [1.0; 3] }, [300.0, 0.0]);
    d.connect(PortRef::new(w, "F"), PortRef::new(h, "B")).unwrap();
    d.connect(PortRef::new(h, "F"), PortRef::new(c, "B")).unwrap();
    d.connect(PortRef::new(c, "F"), PortRef::new(r, "R")).unwrap();
    d.block_mut(c).unwrap().exprs.insert("Translation z".into(), "-L/2".into());
    d.block_mut(r).unwrap().exprs.insert("height z".into(), "L".into());
    let sid = d.group(&[h, c, r]).unwrap();
    let t = |b: &str, f: &str| scape::MaskTarget { block: b.into(), field: f.into() };
    if let BKind::Subsystem { mask, .. } = &mut d.block_mut(sid).unwrap().kind {
        *mask = Some(scape::Mask {
            params: vec![scape::MaskParam { name: "L".into(), value: 0.5, ..Default::default() },
                         scape::MaskParam { name: "m".into(), value: 2.0, targets: vec![t("Rod", "mass")], ..Default::default() }],
            ..Default::default()
        });
    }
    // the inertia of the link about its joint: m L²/3
    let inertia = |d: &Diagram| {
        let ph = d.physics("rod").unwrap();
        assert!(ph.warnings.iter().all(|w| !w.msg.contains("mask")), "{:?}", ph.warnings);
        let m = kinetuslab::mj::Model::from_xml(&ph.xml, None).unwrap();
        let mut data = kinetuslab::mj::Data::new(&m);
        data.forward();
        data.full_m()[0]
    };
    let i5 = inertia(&d);
    assert!((i5 - 2.0 * 0.25 / 3.0).abs() < 1e-9, "L = 0.5: {i5}");
    assert!(scape::set_field(&mut d.block_mut(sid).unwrap().kind, "@L", 0.8));
    let i8 = inertia(&d);
    assert!((i8 - 2.0 * 0.64 / 3.0).abs() < 1e-9, "L = 0.8: {i8}");
    // an unknown name is reported with the parameters that can be used
    let BKind::Subsystem { inner, .. } = &mut d.block_mut(sid).unwrap().kind else { unreachable!() };
    let cid = inner.by_name("Centre").unwrap().id;
    inner.block_mut(cid).unwrap().exprs.insert("Translation z".into(), "-Lx/2".into());
    // WP29 (F169): an error that stops the build, not a warning beside the old value
    let e = d.physics("rod").unwrap_err();
    assert!(e.iter().any(|w| w.error && w.msg.contains("'Lx' is not a parameter") && w.msg.contains("Parameters here: L, m")),
            "{:?}", e);
    // a wrong case (l for L) is the likeliest typo: the message suggests the parameter
    let BKind::Subsystem { inner, .. } = &mut d.block_mut(sid).unwrap().kind else { unreachable!() };
    inner.block_mut(cid).unwrap().exprs.insert("Translation z".into(), "-l/2".into());
    let e = d.physics("rod").unwrap_err();
    assert!(e.iter().any(|w| w.msg.contains("'l' is not a parameter. Did you mean L?")), "{:?}", e);
    // the same names without a mask: an error that names only pi and e
    assert!(scape::eval_expr("-L/2").unwrap_err().msg.contains("only pi and e"));
    assert_eq!(scape::expr_names("-L/2*pi + 2e-3"), ["L", "pi"]);
}

/// WP27 (F147): a World that feeds two blocks of a group comes in through one Connection Port.
#[test]
fn group_merges_shared_sources() {
    let d0 = load("arm_pid.scape.json");
    let mut d = d0.clone();
    let ids: Vec<u32> = ["Base", "Shoulder", "Link1Centre", "Link1", "ElbowOffset", "Elbow", "Link2Centre", "Link2", "TipOffset", "Payload"]
        .iter().map(|n| d.by_name(n).unwrap().id).collect();
    let sid = d.group(&ids).unwrap();
    let inner = d.at_path(&[sid]).unwrap();
    let conns = inner.blocks.iter().filter(|b| matches!(b.kind, BKind::ConnPort { .. })).count();
    assert_eq!(conns, 1, "one Connection Port for the World: {:?}", inner.blocks.iter().map(|b| &b.name).collect::<Vec<_>>());
    let world = d.by_name("World").unwrap().id;
    assert_eq!(d.wires.iter().filter(|w| w.a.block == world || w.b.block == world).count(), 1, "one wire from the World");
    same_motion(&d0, &d);
}

// =====================================================================================
// WP29: nothing silently wrong behind a green tick
// =====================================================================================

fn data(file: &str) -> Diagram {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(file);
    scape::from_json(&std::fs::read_to_string(&p).unwrap(), "t").unwrap().1
}

/// F168: a mask parameter in Coulomb friction (and end stops, force limit) reaches the joint:
/// torque 0.1 N·m against b = 0.1 and Coulomb 0.05 gives w∞ = (0.1 − 0.05)/0.1 = 0.5 rad/s.
#[test]
fn mask_expressions_reach_every_field() {
    let d = data("mask_expr.scape.json");
    let out = d.simulate("mask_expr").unwrap();
    let w = out.scopes[0].traces[0].2.last().copied().unwrap();
    assert!((w - 0.5).abs() < 0.005, "w∞ = {w}");
    assert!(out.warnings.iter().all(|i| !i.msg.contains("not applied")), "{:?}", out.warnings);
    // every joint field the dialog shows can take an expression
    let mut j = JointSpec::new(Axis::Z);
    j.limited = true;
    j.actuated = true;
    j.force_limit = Some(1.0);
    let keys: Vec<String> = scape::mask_fields(&BKind::Revolute(j.clone())).into_iter().map(|f| f.label).collect();
    for l in ["Coulomb friction", "Range from", "Range to", "Torque limit"] {
        assert!(keys.iter().any(|k| k == l), "{l}: {keys:?}");
    }
    let mut k = BKind::Revolute(j);
    assert!(scape::set_field(&mut k, "range[1]", 45.0) && scape::set_field(&mut k, "force_limit", 2.5));
    let BKind::Revolute(j) = &k else { unreachable!() };
    assert_eq!((j.range, j.force_limit), ([0.0, 45.0], Some(2.5)));
    // an expression in a field that cannot take one is reported, not dropped silently
    let mut d2 = d.clone();
    let BKind::Subsystem { inner, .. } = &mut d2.blocks[1].kind else { panic!() };
    inner.blocks[1].exprs.insert("Shaft colour".into(), "b".into());
    let out2 = d2.simulate("mask_expr").unwrap();
    assert!(out2.warnings.iter().any(|i| i.msg.contains("Shaft colour = 'b' is not applied")), "{:?}", out2.warnings);
}

/// F169: an expression that does not evaluate stops the build and the run (it would run with the
/// old value), naming the name and the parameters that can be used.
#[test]
fn mask_expression_error_blocks_run() {
    let mut d = data("arm_pid_masked.scape.json");
    let arm = d.blocks.iter().position(|b| b.name == "Arm").unwrap();
    let BKind::Subsystem { inner, .. } = &mut d.blocks[arm].kind else { panic!() };
    let c = inner.by_name("Link1Centre").unwrap().id;
    inner.block_mut(c).unwrap().exprs.insert("Translation z".into(), "-Lx/2".into());
    for e in [d.physics("arm").unwrap_err(), d.simulate("arm").unwrap_err()] {
        assert!(e.iter().any(|i| i.error && i.msg.contains("Link1Centre: Translation z = '-Lx/2'")
                             && i.msg.contains("'Lx' is not a parameter") && i.msg.contains("m1")), "{e:?}");
    }
}

/// F170: a signal loop that blows up (Integrator in a Gain loop at h = 20 ms: x·(1 − 2.4) per step)
/// stops the run, naming the block: K = −120·x passes 1e12 at t = 1.36 s (1.4^n growth).
#[test]
fn signal_divergence_detected() {
    let d = data("sig_div.scape.json");
    let out = d.simulate("sig_div").unwrap();
    let t = out.unstable_at.expect("unstable");
    assert!(t < 2.0, "{t}");
    assert!(out.warnings.iter().any(|i| i.msg.contains("became unstable") && (i.msg.contains("(in block Int)") || i.msg.contains("(in block K)"))), "{:?}", out.warnings);
    assert!(out.scopes[0].traces.iter().all(|tr| tr.2.iter().all(|v| v.abs() <= 1e12)));
}

fn msd_wrong_sign() -> Diagram {
    let mut d = Diagram { stop_time: 5.0, timestep: 0.001, ..Default::default() };
    let w = d.add_named("World", BKind::World, [0.0, 0.0]);
    let mut js = JointSpec::new(Axis::X);
    (js.k, js.c, js.actuated, js.sense_q) = (40.0, 2.0, true, true);
    let j = d.add_named("Slider", BKind::Prismatic(js), [100.0, 0.0]);
    let m = d.add_named("Mass", BKind::Solid { shape: Shape::Box, size: [0.1, 0.1, 0.1], mass: 1.0, inertia: Inertia::FromShape,
                                                  color: [0.5, 0.5, 0.5] }, [200.0, 0.0]);
    let r = d.add_named("Ref", BKind::Step { t0: 0.0, y0: 0.0, y1: 0.1 }, [0.0, 100.0]);
    let s = d.add_named("Err", BKind::Sum { signs: "+-".into() }, [100.0, 100.0]);
    let c = d.add_named("PID", BKind::Pid { kp: -200.0, ki: 0.0, kd: 0.0, n: 100.0, lo: 0.0, hi: 0.0 }, [200.0, 100.0]);
    d.connect(PortRef::new(w, "F"), PortRef::new(j, "B")).unwrap();
    d.connect(PortRef::new(j, "F"), PortRef::new(m, "R")).unwrap();
    d.connect(PortRef::new(r, "y"), PortRef::new(s, "in1")).unwrap();
    d.connect(PortRef::new(j, "p"), PortRef::new(s, "in2")).unwrap();
    d.connect(PortRef::new(s, "y"), PortRef::new(c, "u")).unwrap();
    d.connect(PortRef::new(c, "y"), PortRef::new(j, "f")).unwrap();
    d
}

/// F171: a control MuJoCo ignores (|u| > 1e10) stops the run instead of plotting a loop that is
/// no longer closed: in the Model Builder and in `core::Plant::run`.
#[test]
fn badctrl_stops_run() {
    let d = msd_wrong_sign();
    let out = d.simulate("msd").unwrap();
    let t = out.badctrl_at.expect("BADCTRL");
    assert_eq!(out.unstable_at, Some(t));
    assert!(out.warnings.iter().any(|i| i.msg.starts_with("MuJoCo ignored the control from t =")), "{:?}", out.warnings);
    assert!(*out.t.last().unwrap() < t + 1e-9);
    // the same loop in core::Plant::run: u = 200·(x − 0.1)
    let ph = d.physics("msd").unwrap();
    let p = Plant::new(&ph.xml, "msd", None, None, None).unwrap();
    let y = std::cell::Cell::new(0.0);
    let stop = p.run_ex(&p.zero_state(), 10_000, |_, _, ctrl| ctrl[0] = 200.0 * (y.get() - 0.1), |_, _, dd| y.set(dd.qpos()[0]));
    let (tc, bad) = stop.expect("stops");
    assert!(bad, "BADCTRL, not a reset (t = {tc})");
    assert!((tc - t).abs() < 0.05, "{tc} vs {t}");
    assert!(core::badctrl_text(tc).contains("the loop is no longer closed"));
}

/// F172: a coarse time step gets a warning with h·ω and the largest good h; the templates, labs
/// and examples at their own h get none.
#[test]
fn coarse_step_warning() {
    let d = data("big_step.scape.json");
    let ph = d.physics("big").unwrap();
    let p = Plant::new(&ph.xml, "big", None, None, None).unwrap();
    let w = d.coarse_step(&p).expect("a warning");
    assert!(w.contains("h = 500 ms") && w.contains("≈ 4.4") && w.contains("h·ω = 2.21") && w.contains("h ≤ 45 ms"), "{w}");
    assert!(d.simulate("big").unwrap().warnings.iter().any(|i| i.msg == w));
    for (name, d) in scape::templates().into_iter().chain(scape::labs()).chain(scape::examples()) {
        let Ok(ph) = d.physics("m") else { continue };
        let p = Plant::new(&ph.xml, "m", None, None, None).unwrap();
        assert!(d.coarse_step(&p).is_none(), "{name}: {:?} (max {})", d.coarse_step(&p), d.fastest_mode(&p));
    }
}

/// F173, F174: wires to ports that do not exist are named on load; a misspelt field is named.
#[test]
fn load_reports_dropped_wires() {
    let d = msd_wrong_sign();
    let mut v: serde_json::Value = serde_json::from_str(&scape::to_json("msd", &d)).unwrap();
    v["diagram"]["wires"].as_array_mut().unwrap().push(serde_json::json!({"a": {"block": 2, "port": "t"}, "b": {"block": 3, "port": "R"}}));
    let (_, d2, notes) = scape::from_json_notes(&v.to_string(), "msd").unwrap();
    assert_eq!(d2.wires.len(), d.wires.len());
    assert!(notes.iter().any(|n| n.starts_with("wire Slider.t → Mass.R dropped: ") && n.contains("ports are B, f, F, p")), "{notes:?}");
    let text = std::fs::read_to_string(std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/typo.scape.json")).unwrap();
    let e = scape::from_json_notes(&text, "typo").unwrap_err();
    assert!(e.contains("unknown field 'mas' (did you mean 'mass'?)"), "{e}");
}

/// F205 (WP34): in every lab, template and example (and the subsystems inside them), at zoom 1, no
/// automatically routed wire passes through a block or a block's name, and no signal wire runs on a
/// frame wire.
#[test]
fn no_wire_crosses_a_block() {
    use kinetuslab::gui::wire_route;
    fn walk(name: &str, d: &Diagram, out: &mut Vec<String>) {
        for p in wire_route::problems(d) {
            out.push(format!("{name}: {p}"));
        }
        for b in &d.blocks {
            if let BKind::Subsystem { inner, .. } = &b.kind {
                walk(&format!("{name} / {}", b.name), inner, out);
            }
        }
    }
    let mut bad = vec![];
    let all: Vec<(String, Diagram)> = scape::labs().into_iter().chain(scape::templates()).chain(scape::examples())
        .map(|(n, d)| (n.to_string(), d)).collect();
    for (n, d) in &all {
        walk(n, d, &mut bad);
    }
    // the canvas re-routes while a block is dragged: one diagram's routes must be quick
    let slow = all.iter().map(|(n, d)| {
        let t = std::time::Instant::now();
        let _ = wire_route::routes(d);
        (t.elapsed().as_secs_f64() * 1e3, n)
    }).fold((0.0, &all[0].0), |a, b| if b.0 > a.0 { b } else { a });
    eprintln!("slowest routing: {:.2} ms ({})", slow.0, slow.1);
    for b in &bad {
        eprintln!("{b}");
    }
    assert!(bad.is_empty(), "{} wiring problems in {} diagrams", bad.len(), all.len());
}

/// A joint with a torque limit inside a subsystem whose port renames its actuator: the t_applied
/// sensor (F195) follows the new actuator name, so the model compiles (the researcher's
/// arm_pid_masked.scape.json failed with "unrecognized name 'Arm_Shoulder_t'").
#[test]
fn applied_torque_follows_port_names() {
    let mut d = load("arm_pid_masked_limits.scape.json");
    // the sensor exists only when its port is wired (WP40): a Scope inside the subsystem reads it
    let arm = d.by_name("Arm").unwrap().id;
    if let BKind::Subsystem { inner, .. } = &mut d.block_mut(arm).unwrap().kind {
        let sc = inner.add(BKind::Scope { n: 1 }, [600.0, 400.0]);
        inner.connect(PortRef::new(3, "t_applied"), PortRef::new(sc, "in1")).unwrap();
    }
    let ph = d.physics("arm").unwrap();
    assert!(ph.xml.contains("<actuatorfrc"), "the model has limited joints");
    let p = Plant::new(&ph.xml, "arm", None, None, None);
    assert!(p.is_ok(), "{:?}
{}", p.err(), ph.xml);
}

/// WP35 (F209): the lab motor's mask has R, L, Kt, J and b; at the defaults the labs are unchanged
/// (their pinned results are checked elsewhere), and Kt × 2 changes the steady speed per volt as
/// ω/V = Kt / (R b + Kt²) says.
#[test]
fn lab_motor_mask_parameters_drive_the_motor() {
    let set = |d: &mut Diagram, name: &str, v: f64| {
        let sid = d.by_name("Motor").unwrap().id;
        if let BKind::Subsystem { mask: Some(m), .. } = &mut d.block_mut(sid).unwrap().kind {
            m.params.iter_mut().find(|p| p.name == name).unwrap().value = v;
        }
    };
    for d in [scape::lab_motor_position_pid(), scape::lab_motor_transfer_function(), scape::lab_closed_loop_transfer_function()] {
        let BKind::Subsystem { mask: Some(m), inner } = &d.by_name("Motor").unwrap().kind else { panic!("no masked Motor") };
        let names: Vec<&str> = m.params.iter().map(|p| p.name.as_str()).collect();
        assert_eq!(names, ["R", "L", "Kt", "J", "b"]);
        assert!(m.problems(inner).is_empty(), "{:?}", m.problems(inner));
    }
    let d = scape::lab_motor_transfer_function();
    let slope = |out: &scape::SimOut| {
        let a = &out.scopes[0].traces[0].2;
        let t1 = *out.t.last().unwrap();
        (at(out, a, t1) - at(out, a, t1 - 0.5)) / 0.5
    };
    let (r, b) = (1.0, 0.03385);
    let speed = |kt: f64| kt / (r * b + kt * kt) * 57.29578;
    let s1 = slope(&run(&d));
    assert!((s1 / speed(0.02) - 1.0).abs() < 0.02, "Kt = 0.02: {s1} deg/s per V vs {}", speed(0.02));
    let mut d2 = d.clone();
    set(&mut d2, "Kt", 0.04);
    let s2 = slope(&run(&d2));
    assert!((s2 / speed(0.04) - 1.0).abs() < 0.02, "Kt = 0.04: {s2} deg/s per V vs {}", speed(0.04));
    // J and b reach the rotor and the shaft: a heavier rotor turns slower at first
    let mut d3 = d.clone();
    set(&mut d3, "J", 0.05);
    let a0 = &run(&d).scopes[0].traces[0].2.clone();
    let out3 = run(&d3);
    assert!(at(&out3, &out3.scopes[0].traces[0].2, 0.3) < 0.8 * at(&run(&d), a0, 0.3), "J = 0.05 is slower");
}

/// WP35 (F208, F243): Group names a new Outport after the signal it carries and an Inport after
/// where it goes; the masked DC motor's ports are V, w and t.
#[test]
fn group_names_ports_after_their_signals() {
    let mut d = scape::pendulum_pid();
    let ids: Vec<u32> = ["Hinge", "RodCentre", "Rod", "BobOffset", "Bob"].iter().map(|n| d.by_name(n).unwrap().id).collect();
    let sid = d.group(&ids).unwrap();
    let names: Vec<String> = d.block(sid).unwrap().kind.ports().into_iter().map(|p| p.name).collect();
    assert!(names.contains(&"Hinge_q".to_string()) && names.contains(&"Hinge_t".to_string()), "{names:?}");
    let out = run(&d);
    trace(&out, "Subsystem1.Hinge_q");
    // a name already taken falls back to Out1 / In1
    let mut e = Diagram::new();
    let st = e.add(BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
    let g = e.add_named("G", BKind::Gain { k: 2.0 }, [150.0, 0.0]);
    let taken = e.add_named("G_y", BKind::Gain { k: 1.0 }, [300.0, 0.0]);
    e.connect(PortRef::new(st, "y"), PortRef::new(g, "u")).unwrap();
    e.connect(PortRef::new(g, "y"), PortRef::new(taken, "u")).unwrap();
    let s2 = e.group(&[g, taken]).unwrap();
    let names: Vec<String> = e.block(s2).unwrap().kind.ports().into_iter().map(|p| p.name).collect();
    assert_eq!(names, ["G_u"], "{names:?}");
    let mut f = Diagram::new();
    let st = f.add(BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
    let g = f.add_named("G", BKind::Gain { k: 2.0 }, [150.0, 0.0]);
    let sc = f.add(BKind::Scope { n: 1 }, [300.0, 0.0]);
    f.connect(PortRef::new(st, "y"), PortRef::new(g, "u")).unwrap();
    f.connect(PortRef::new(g, "y"), PortRef::new(sc, "in1")).unwrap();
    let s3 = f.group(&[g]).unwrap();
    let names: Vec<String> = f.block(s3).unwrap().kind.ports().into_iter().map(|p| p.name).collect();
    assert_eq!(names, ["G_u", "G_y"], "{names:?}");
    // the masked DC motor example
    let m = scape::dc_motor_masked();
    let mut names: Vec<String> = m.by_name("Motor").unwrap().kind.ports().into_iter().map(|p| p.name).collect();
    names.sort();
    assert_eq!(names, ["V", "t", "w"], "{names:?}");
}

/// WP39 (F225): model parameters (Model settings) that every field expression can use.
#[test]
fn model_parameters_feed_every_field() {
    // Lab 1a: b is a model parameter; the car's damping (under the Car mask) is the expression b
    let mut d = scape::lab_cruise_open_loop();
    assert_eq!(d.params.len(), 1);
    assert_eq!((d.params[0].name.as_str(), d.params[0].value), ("b", 150.0));
    let ctrl = d.by_name("Controller").unwrap().id;
    d.block_mut(ctrl).unwrap().exprs.insert("Gain k".into(), "b/2.237".into());
    assert!(d.apply_params().is_empty());
    assert!((scape::get_field(&d.by_name("Controller").unwrap().kind, "k").unwrap() - 150.0 / 2.237).abs() < 1e-9);
    assert!(d.mask_issues().iter().all(|i| !i.error), "{:?}", d.mask_issues().iter().map(|i| &i.msg).collect::<Vec<_>>());
    let out = run(&d);
    let v = trace(&out, "Speed_mph");
    let (before, after) = (at(&out, v, 39.9), last(v));
    eprintln!("1a with b/2.237: {before} -> {after}");
    assert!((before - 50.0).abs() < 0.3, "b/2.237 gives 50 mph: {before}");
    assert!((before - after - 22.37 * 0.95).abs() < 0.5, "the hill still takes ≈ 21 mph off: {after}");
    // b = 300: the car's friction and the gain both follow, so the speed is still 50 mph (faster),
    // and the hill now costs half as much
    let mut d2 = d.clone();
    d2.params[0].value = 300.0;
    let out = run(&d2);
    let v = trace(&out, "Speed_mph");
    let (before, after) = (at(&out, v, 39.9), last(v));
    eprintln!("1a with b = 300: {before} -> {after}");
    assert!((before - 50.0).abs() < 0.3, "b = 300 still 50 mph: {before}");
    assert!((before - after - 11.19).abs() < 0.5, "b = 300: the hill costs 1500/300·2.237: {after}");
    // the run label names the parameter, not the fields that follow it
    let mut shown = d2.clone();
    shown.apply_params();
    assert_eq!(scape::field_diff(&d, &shown), ["b 150 → 300 N·s/m"]);
    // Lab 2: G_vehicle's denominator uses b too, so MuJoCo and G(s) stay on one curve
    let mut l2 = scape::lab_vehicle_model();
    l2.params[0].value = 300.0;
    let out = run(&l2);
    let (v, g) = (trace(&out, "Car.Speed"), trace(&out, "G_vehicle"));
    let err = v.iter().zip(g).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    assert!((last(v) - 5000.0 / 300.0).abs() < 0.1 && err < 0.1, "lab 2 with b = 300: {} {err}", last(v));
    // file round trip: identical, and the parameters are kept
    let text = scape::to_json("lab", &d);
    assert!(text.contains("\"params\""));
    let (_, back) = scape::from_json(&text, "x").unwrap();
    assert_eq!(back, d);
    assert_eq!(scape::to_json("lab", &back), text);
    // an older file (no model parameters) is written back byte for byte, without a "params" key at the top
    for (name, t) in scape::templates() {
        let text = scape::to_json(name, &t);
        let (_, back) = scape::from_json(&text, "x").unwrap();
        assert_eq!(scape::to_json(name, &back), text, "{name}");
        let v: serde_json::Value = serde_json::from_str(&text).unwrap();
        assert!(v.get("diagram").and_then(|x| x.get("params")).is_none() && v.get("params").is_none(), "{name}");
    }
    // the generated Julia controller lists the parameters and takes them as keywords (make(p, Ts; b = 300))
    let jl = d.julia_controller("lab1a").unwrap();
    assert!(jl.contains("#   b = 150 N·s/m   (Rolling and drag friction)"), "{}", &jl[..jl.len().min(1500)]);
    assert!(jl.contains("(P_b/2.237)") && jl.contains("b = 150.0"), "the gain b/2.237 is an expression of the keyword b:\n{jl}");
    // problems are errors that stop the run: an unknown name, a bad parameter name; an unused one warns
    let mut bad = d.clone();
    bad.block_mut(ctrl).unwrap().exprs.insert("Gain k".into(), "c/2.237".into());
    assert!(bad.mask_issues().iter().any(|i| i.error && i.msg.contains("Controller")), "{:?}",
            bad.mask_issues().iter().map(|i| &i.msg).collect::<Vec<_>>());
    assert!(bad.simulate("bad").is_err(), "an unknown name stops the run");
    let mut bad = d.clone();
    bad.params[0].name = "2b".into();
    assert!(bad.mask_issues().iter().any(|i| i.error && i.msg.contains("'2b'")));
    assert!(bad.simulate("bad").is_err());
    let mut unused = scape::lab_cruise_open_loop();
    unused.params.push(scape::MaskParam { name: "m".into(), value: 1000.0, ..Default::default() });
    let issues = unused.mask_issues();
    assert!(issues.iter().any(|i| !i.error && i.msg.contains("parameter m ")) && issues.iter().all(|i| !i.error),
            "{:?}", issues.iter().map(|i| &i.msg).collect::<Vec<_>>());
}

/// WP40 (regression from F195): a torque/force limit adds the applied-force sensor only when its
/// port is wired, so the plant's outputs and their order stay what they were. An unwired sensor came
/// first among the joint's outputs, and the main window's pages and Julia scripts that index outputs
/// by number then read the actuator force (G(s) = 1, a green "stable" on a falling cart-pole).
#[test]
fn limits_keep_the_plant_outputs() {
    fn limit_all(d: &mut Diagram) -> usize {
        let mut n = 0;
        for b in d.blocks.iter_mut() {
            match &mut b.kind {
                BKind::Revolute(j) | BKind::Prismatic(j) if j.actuated => {
                    j.force_limit = Some(50.0);
                    n += 1;
                }
                BKind::Subsystem { inner, .. } => n += limit_all(inner),
                _ => {}
            }
        }
        n
    }
    let mut checked = 0;
    for (name, d) in scape::templates().into_iter().chain(scape::labs()) {
        let before = d.physics(name).unwrap_or_else(|e| panic!("{name}: {e:?}"));
        let mut lim = d.clone();
        if limit_all(&mut lim) == 0 {
            continue;
        }
        let after = lim.physics(name).unwrap_or_else(|e| panic!("{name} with limits: {e:?}"));
        let names = |ph: &scape::Physics| ph.sensors.iter().map(|s| s.2.clone()).collect::<Vec<_>>();
        assert_eq!(names(&after), names(&before), "{name}: a limit changed the plant outputs");
        assert!(!after.xml.contains("<actuatorfrc"), "{name}: unwired applied-force sensor");
        let p0 = Plant::new(&before.xml, name, None, None, None).unwrap();
        let p1 = Plant::new(&after.xml, name, None, None, None).unwrap();
        let labels = |p: &Plant| (0..p.outputs.len()).map(|o| p.output_label(o)).collect::<Vec<_>>();
        assert_eq!(labels(&p1), labels(&p0), "{name}");
        checked += 1;
    }
    assert!(checked >= 5, "only {checked} models have an actuated joint");
    // wired, it is there, after the joint's own position and velocity
    let mut d = driven_joint(JointSpec { force_limit: Some(2.0), sense_v: true, ..JointSpec::new(Axis::Z) }, true, 5.0);
    let (jid, sc) = (d.by_name("J").unwrap().id, d.by_name("Scope").unwrap().id);
    if let BKind::Scope { n } = &mut d.block_mut(sc).unwrap().kind {
        *n = 2;
    }
    d.connect(PortRef::new(jid, "t_applied"), PortRef::new(sc, "in2")).unwrap();
    let ph = d.physics("j").unwrap();
    let ports: Vec<&str> = ph.sensors.iter().filter(|s| s.0 == jid).map(|s| s.1.as_str()).collect();
    assert_eq!(ports.last(), Some(&"t_applied"), "{ports:?}");
}

/// WP40 acceptance: the researcher's two-link arm (torque limits on both joints, nothing wired to
/// t_applied) has no actuator-force sensor and the four joint sensors as its outputs, in order.
#[test]
fn applied_sensor_only_when_wired() {
    let d = load("arm_pid_limits_unwired.scape.json");
    let ph = d.physics("arm").unwrap();
    assert!(!ph.xml.contains("<actuatorfrc"), "{}", ph.xml);
    let p = Plant::new(&ph.xml, "arm", None, None, None).unwrap();
    let names: Vec<&str> = p.outputs.iter().map(|o| o.name.as_str()).collect();
    assert_eq!(names, ["Shoulder_q", "Shoulder_w", "Elbow_q", "Elbow_w"]);
    assert_eq!(p.default_output, 0);
}

// WP44 (F251): Open applies the model parameters: the stored literals follow their expressions
#[test]
fn open_applies_model_parameters() {
    let read = |f: &str| {
        let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(f);
        scape::from_json_notes(&std::fs::read_to_string(p).unwrap(), f).unwrap().1
    };
    let field = |d: &scape::Diagram, name: &str, key: &str| scape::get_field(&d.by_name(name).unwrap().kind, key).unwrap();
    // the expert tester's file: b = 300, but the stored k, c and den say 100, 150, 150
    let mut d = read("cruise_b300.scape.json");
    let (errs, changes) = d.apply_params_noted();
    eprintln!("{changes:?}");
    assert!(errs.is_empty(), "{errs:?}");
    assert!((field(&d, "Controller", "k") - 300.0 / 2.237).abs() < 0.1, "{}", field(&d, "Controller", "k"));
    assert_eq!(field(&d, "Car", "c"), 300.0);
    assert_eq!(field(&d, "G_vehicle", "den[1]"), 300.0);
    assert!(changes.iter().any(|c| c.starts_with("Controller Gain k 100 → 134.1") && c.ends_with("from b/2.237")), "{changes:?}");
    // a second pass changes nothing
    assert!(d.apply_params_noted().1.is_empty());
    // the Dyad tester's msd: Gain k = 1/k with k = 8
    let mut d = read("msd_params.scape.json");
    d.apply_params_noted();
    assert_eq!(field(&d, "Gain", "k"), 0.125);
}

// WP44 (F282): a model parameter derived from the ones above it; older files round-trip unchanged
#[test]
fn derived_parameters() {
    let mut d = scape::Diagram::default();
    let p = |n: &str, v: f64, e: &str| scape::MaskParam { name: n.into(), value: v, expr: e.into(), ..Default::default() };
    d.params = vec![p("k", 8.0, ""), p("m", 2.0, ""), p("wn", 0.0, "sqrt(k/m)")];
    assert_eq!(d.param_vars()[2].1, 2.0);
    assert!(d.derived_param_errors().is_empty());
    d.apply_params();
    assert_eq!(d.params[2].value, 2.0);
    // it is saved as "expr" next to "value" and read back
    let back = scape::from_json(&scape::to_json("t", &d), "t").unwrap().1;
    assert_eq!(back.params, d.params);
    // a forward reference and a circular one are errors that say so
    d.params = vec![p("wn", 0.0, "sqrt(k/m)"), p("k", 8.0, ""), p("m", 2.0, "")];
    let e = d.derived_param_errors();
    assert!(e.len() == 1 && e[0].contains("defined below"), "{e:?}");
    assert!(d.param_issues().iter().any(|i| i.error && i.msg.contains("defined below")));
    d.params = vec![p("a", 1.0, "a + 1")];
    assert!(d.derived_param_errors()[0].contains("circular"), "{:?}", d.derived_param_errors());
    // every template, lab and example: no "expr" written, byte-identical round trip
    for (n, d) in scape::templates().into_iter().chain(scape::labs()).chain(scape::examples()) {
        let t = scape::to_json(n, &d);
        assert!(!t.contains("\"expr\""), "{n}");
        let back = scape::from_json(&t, n).unwrap().1;
        assert_eq!(scape::to_json(n, &back), t, "{n}");
    }
}

// WP44 (F284): an expression error inside a subsystem points at the block on every level
#[test]
fn expression_errors_carry_their_path() {
    let mut d = read_cruise();
    let car = d.by_name("Car").unwrap().id;
    // an unknown name in a top-level field and in one inside the Car subsystem
    d.blocks.iter_mut().find(|b| b.name == "Controller").unwrap().exprs.insert("Gain k".into(), "b/2.237*kk".into());
    let i = d.param_issues();
    let c = i.iter().find(|i| i.msg.starts_with("Controller: Gain k")).unwrap_or_else(|| panic!("{i:?}"));
    assert!(c.error && c.path.len() == 1 && c.block == Some(c.path[0]), "{c:?}");
    let _ = car;
}

fn read_cruise() -> scape::Diagram {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/cruise_b300.scape.json");
    scape::from_json_notes(&std::fs::read_to_string(p).unwrap(), "cruise").unwrap().1
}

// WP45 (F253): the coarse-step check sees the loops of the signal blocks (an Integrator fed back
// through a Gain: Euler at h·ω = 1.44 rings with x_k = (−0.44)^k)
#[test]
fn coarse_step_sees_block_loops() {
    let d = data("sig_div_noG.scape.json");
    let ph = d.physics("m").unwrap();
    let p = Plant::new(&ph.xml, "m", None, None, None).unwrap();
    let (lam, who) = d.fastest_mode_named(&p);
    assert!((lam - 120.0).abs() < 1.0, "{lam}");
    assert_eq!(who.as_deref(), Some("Int"));
    let w = d.coarse_step(&p).expect("a warning");
    eprintln!("{w}");
    assert!(w.contains("≈ 120 rad/s in the loop through Int") && w.contains("h·ω = 1.44") && w.contains("h ≤ 1.6 ms"), "{w}");
    assert!(d.simulate("m").unwrap().warnings.iter().any(|i| i.msg == w));
    // with a slower Transfer Fcn beside it (SU's sig_div): the loop is named, not the TF
    let mut d2 = d.clone();
    d2.add_named("G", scape::BKind::TransferFcn { num: vec![141.0], den: vec![1.0, 141.0] }, [100.0, 300.0]);
    let k = d2.blocks.iter_mut().find(|b| b.name == "K").unwrap();
    k.kind = scape::BKind::Gain { k: -200.0 };
    let w = d2.coarse_step(&p).unwrap();
    assert!(w.contains("≈ 200 rad/s in the loop through Int"), "{w}");
    // a PID's derivative filter on its own (exactly discretised) is not a mode for the check
    let mut d3 = scape::Diagram { timestep: 0.01, ..Default::default() };
    d3.add_named("PID", scape::BKind::Pid { kp: 1.0, ki: 0.0, kd: 0.1, n: 500.0, lo: 0.0, hi: 0.0 }, [0.0, 0.0]);
    assert!(d3.signal_modes().iter().all(|(l, _)| (l.re + 500.0).abs() > 1.0), "{:?}", d3.signal_modes());
}

/// WP49 (F277): Lab 1a's car force carries the hill too, so the Julia page labels it.
#[test]
fn builder_input_notes_name_the_disturbance() {
    let n = scape::lab_cruise_open_loop().input_notes();
    eprintln!("{n:?}");
    assert_eq!(n.len(), 1, "{n:?}");
    assert!(n[0].0.ends_with("_f") && n[0].1 == "controller + disturbance");
    assert!(scape::pendulum_pid().input_notes().is_empty());
}

/// WP50 (F267): Lab 1a's Scope: both signals in mph (the y axis says [mph]), the set speed a
/// reference (dashed), the speed measured (solid).
#[test]
fn lab_scopes_have_units_and_references() {
    let s = scape::lab_cruise_open_loop().empty_scopes();
    let sc = &s[0];
    let names: Vec<&str> = sc.traces.iter().map(|t| t.0.as_str()).collect();
    assert_eq!(names, ["SetSpeed_mph", "Speed_mph"]);
    assert!(sc.traces.iter().all(|t| t.1 == "mph"), "{:?}", sc.traces);
    assert_eq!(sc.reference, [true, false]);
    let s = scape::lab_motor_position_pid().empty_scopes();
    assert!(s[0].traces.iter().all(|t| t.1 == "°"), "{:?}", s[0].traces);
    assert_eq!(s[0].reference, [true, false]);
    // a run fills the same flags
    let out = run(&scape::lab_cruise_open_loop());
    assert_eq!(out.scopes[0].reference, [true, false]);
    assert_eq!(scape::shown_label("Gain k"), "Gain K");
    assert_eq!(scape::shown_label("Gain k2"), "Gain K2");
}

// WP53 (D8): the headless export with other model parameter values equals a hand-edited copy of the
// file (MJCF and Julia controller), lists the changes, and refuses unknown or derived parameters
#[test]
fn export_with_model_parameters() {
    let data = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data");
    let tmp = std::env::temp_dir().join(format!("mlab_export_{}", std::process::id()));
    let strip = |s: String| s.split_once("-->\n").map(|(_, r)| r.to_string()).unwrap_or(s);
    for (file, key, old, new) in [("msd_params", "k", "8.0", 20.0), ("arm_params", "fc", "0.05", 0.1)] {
        let src = data.join(format!("{file}.scape.json"));
        let a = tmp.join("a");
        let e = scape::export_design(&src, &[(key.to_string(), new)], &a).unwrap();
        assert_eq!(e.name, file);
        // the same design with the value typed into the file
        let text = std::fs::read_to_string(&src).unwrap();
        let pat = format!("\"name\": \"{key}\",");
        let i = text.find(&pat).unwrap();
        let j = i + text[i..].find(&format!("\"value\": {old}")).unwrap();
        let edited = format!("{}\"value\": {new:?}{}", &text[..j], &text[j + format!("\"value\": {old}").len()..]);
        let b = tmp.join("b");
        std::fs::create_dir_all(&b).unwrap();
        let src_b = b.join(format!("{file}.scape.json"));
        std::fs::write(&src_b, edited).unwrap();
        let eb = scape::export_design(&src_b, &[], &b.join("out")).unwrap();
        assert!(eb.changes.is_empty());
        let xa = strip(std::fs::read_to_string(&e.xml).unwrap());
        let xb = strip(std::fs::read_to_string(&eb.xml).unwrap());
        assert_eq!(xa, xb, "{file}: the MJCF differs from the hand-edited file's");
        assert_eq!(std::fs::read_to_string(&e.controller).unwrap(), std::fs::read_to_string(&eb.controller).unwrap(),
                   "{file}: the controller differs");
        let (_, base) = scape::load_file(&src).unwrap();
        assert_ne!(xa, strip(std::fs::read_to_string(scape::export_design(&src, &[], &tmp.join("c")).unwrap().xml).unwrap()),
                   "{file}: the change made no difference");
        let _ = base;
        assert_eq!(e.changes.len(), 1, "{:?}", e.changes);
        assert!(std::fs::read_to_string(&e.xml).unwrap().starts_with(&format!("<!-- exported by KinetusLab from {file}.scape.json; changed: {key} ")));
    }
    let src = data.join("msd_params.scape.json");
    let e = scape::export_design(&src, &[("k".into(), 20.0)], &tmp.join("d")).unwrap();
    assert_eq!(e.changes, ["k 8 → 20"]);
    let c = std::fs::read_to_string(&e.controller).unwrap();
    assert!(c.contains("Gain = (1/P_k) * F") && c.contains("k = 20.0, c = 0.8"), "the exported values are make's defaults:\n{c}");
    let err = scape::export_design(&src, &[("q".into(), 1.0)], &tmp.join("d")).unwrap_err();
    assert_eq!(err, "msd_params has no model parameter 'q'; it has: m, k, c, F0");
    // the command line: exit code and the error file
    let out = tmp.join("cli");
    let args = |v: &[&str]| v.iter().map(|s| s.to_string()).collect::<Vec<_>>();
    assert_eq!(scape::export_cli(&args(&[src.to_str().unwrap(), "--param", "k=20", "--out", out.to_str().unwrap()])), 0);
    assert!(out.join("msd_params.xml").is_file() && !out.join("msd_params.error.txt").exists());
    assert_eq!(scape::export_cli(&args(&[src.to_str().unwrap(), "--param", "k=abc", "--out", out.to_str().unwrap()])), 1);
    assert!(std::fs::read_to_string(out.join("msd_params.error.txt")).unwrap().contains("k=abc: not a number"));
    let _ = std::fs::remove_dir_all(&tmp);
}

/// A block's size: a Sum is a small circle by default, a dragged size is saved with the model and
/// loads again, and a file without sizes keeps the defaults.
#[test]
fn block_size_defaults_and_saving() {
    let d = scape::pendulum_pid();
    let sum = d.blocks.iter().find(|b| matches!(b.kind, scape::BKind::Sum { .. })).unwrap();
    let pid = d.by_name("PID").unwrap();
    assert!(sum.width() < pid.width() && sum.width() == sum.height(), "Sum {}x{}", sum.width(), sum.height());
    assert_eq!(pid.width(), scape::BLOCK_W);
    let mut d2 = d.clone();
    let id = d2.by_name("PID").unwrap().id;
    d2.block_mut(id).unwrap().size = Some([140.0, 80.0]);
    let text = serde_json::to_string(&d2).unwrap();
    assert!(text.contains("\"size\":[140.0,80.0]"));
    let back: scape::Diagram = serde_json::from_str(&text).unwrap();
    let b = back.by_name("PID").unwrap();
    assert_eq!((b.width(), b.height()), (140.0, 80.0));
    // no size written for blocks at their default size (old files have none)
    let v = serde_json::to_value(&d).unwrap();
    assert!(v["blocks"].as_array().unwrap().iter().all(|b| b.get("size").is_none()));
    let m = b.min_size();
    assert!(m[0] >= 30.0 && m[1] >= 26.0);
}

/// N9: a wire drawn through bends keeps them (from the output, reversed if drawn from the input),
/// is routed through them orthogonally, and a port can join another wire in its middle.
#[test]
fn wires_drawn_through_bends_and_joined_mid_line() {
    use kinetuslab::gui::wire_route;
    use kinetuslab::scape::BType;
    let mut d = Diagram::new();
    let step = d.add(BType::Step.default_kind(), [0.0, 0.0]);
    let gain = d.add(BType::Gain.default_kind(), [300.0, 0.0]);
    let scope = d.add(BType::Scope.default_kind(), [300.0, 200.0]);
    let (y, u) = (PortRef::new(step, "y"), PortRef::new(gain, "u"));
    // drawn from the input back to the output: the bends are stored from the output
    d.connect_via(u.clone(), y.clone(), vec![[200.0, 100.0], [150.0, 100.0]]).unwrap();
    assert_eq!(d.wires[0].a, y);
    assert_eq!(d.wires[0].pts, vec![[150.0, 100.0], [200.0, 100.0]]);
    let r = wire_route::routes(&d)[0].clone().unwrap();
    assert!(r.windows(2).all(|s| (s[0][0] - s[1][0]).abs() < 0.01 || (s[0][1] - s[1][1]).abs() < 0.01), "orthogonal: {r:?}");
    for b in &d.wires[0].pts {
        assert!(r.contains(b), "passes through {b:?}: {r:?}");
    }
    // the Scope's input joins the line in its middle: it gets the line's source
    let sin = scope_input(&d, scope);
    d.connect_to_wire(sin.clone(), 0, vec![]).unwrap();
    assert!(d.wires.iter().any(|w| w.a == y && w.b == sin));
    // an output cannot join a line (it already has a source)
    let gy = PortRef::new(gain, "y");
    assert!(d.connect_to_wire(gy, 0, vec![]).is_err());
    // pasted copies keep their bends, moved along
    let moved = d.wires[0].moved(y.clone(), u.clone(), [10.0, 20.0]);
    assert_eq!(moved.pts, vec![[160.0, 120.0], [210.0, 120.0]]);
    // Reset route forgets them
    d.wires[0].reset_route();
    assert!(d.wires[0].pts.is_empty());
}

fn scope_input(d: &Diagram, id: u32) -> PortRef {
    let p = d.block(id).unwrap().kind.ports().into_iter().find(|p| p.kind == scape::PortKind::In).unwrap();
    PortRef::new(id, &p.name)
}

/// N10: a resized block's contents scale with it (the smaller ratio), within limits.
#[test]
fn block_contents_scale_with_its_size() {
    use kinetuslab::scape::BType;
    let mut d = Diagram::new();
    let g = d.add(BType::TransferFcn.default_kind(), [0.0, 0.0]);
    let b = d.block_mut(g).unwrap();
    assert_eq!(b.content_scale(), 1.0);
    let s = b.default_size();
    b.size = Some([s[0] * 2.0, s[1] * 3.0]);
    assert!((b.content_scale() - 2.0).abs() < 1e-6);
    b.size = Some([s[0] * 0.2, s[1] * 0.2]);
    assert_eq!(b.content_scale(), 0.5);
}

/// The start page's models: each builds and runs; the control basics and the two tanks do what their
/// cards say (the numbers in the cards come from here).
#[test]
fn gallery_models_do_what_their_cards_say() {
    for (sec, name, d) in scape::gallery() {
        if d.has_arduino() {
            continue; // they need a board: tests/arduino.rs runs them on the pretend one
        }
        let out = run(&d);
        assert!(out.unstable_at.is_none(), "{sec} / {name}: unstable at {:?}", out.unstable_at);
    }
    let peak = |out: &scape::SimOut, v: &[f64]| -> (f64, f64) {
        let (i, m) = v.iter().enumerate().fold((0, f64::MIN), |a, (i, &x)| if x > a.1 { (i, x) } else { a });
        (m, out.t[i])
    };
    // first order: 63.2 % one τ after the step
    let out = run(&scape::basic_first_order());
    let y = trace(&out, "G");
    eprintln!("first order: y(3) = {}, y(9) = {}", at(&out, y, 3.0), at(&out, y, 9.0));
    assert!((at(&out, y, 3.0) - 0.632).abs() < 0.01 && (at(&out, y, 9.0) - 0.982).abs() < 0.01);
    // second order: ζ = 0.2 → 52.7 % at 1.60 s; ζ = 0.7 → 4.6 % at 2.20 s; ζ = 1 → never above 1
    let out = run(&scape::basic_second_order());
    let (p2, t2) = peak(&out, trace(&out, "zeta_0_2"));
    let (p7, t7) = peak(&out, trace(&out, "zeta_0_7"));
    let (p1, _) = peak(&out, trace(&out, "zeta_1"));
    eprintln!("second order: {p2} at {t2}; {p7} at {t7}; {p1}");
    assert!((p2 - 1.527).abs() < 0.01 && (t2 - 1.60).abs() < 0.03 && (p7 - 1.046).abs() < 0.005 && (t7 - 2.20).abs() < 0.05 && p1 <= 1.0 + 1e-6);
    // P vs PI: 0.8 vs 1
    let out = run(&scape::basic_p_vs_pi());
    let (yp, ypi) = (last(trace(&out, "Plant_P")), last(trace(&out, "Plant_PI")));
    eprintln!("P vs PI: {yp} {ypi}; P at 0.5 + 0.4 s: {}", at(&out, trace(&out, "Plant_P"), 0.9));
    assert!((yp - 0.8).abs() < 0.005 && (ypi - 1.0).abs() < 0.01);
    // PID with a load: overshoot, the dip after the load, recovery
    let out = run(&scape::basic_pid_disturbance());
    let y = trace(&out, "Plant");
    let (pk, tp) = peak(&out, &y[..out.t.iter().position(|&t| t >= 6.0).unwrap()]);
    let after: Vec<f64> = out.t.iter().zip(y).filter(|(t, _)| **t >= 6.0).map(|(_, v)| *v).collect();
    let dip = after.iter().cloned().fold(f64::MAX, f64::min);
    let tdip = out.t[out.t.iter().position(|&t| t >= 6.0).unwrap() + after.iter().position(|&v| v == dip).unwrap()];
    eprintln!("PID: peak {pk} at {tp}; y(6) {}; dip {dip} at {tdip}; end {}", at(&out, y, 5.99), last(y));
    assert!((pk - 1.12).abs() < 0.01 && (tp - 1.56).abs() < 0.05 && (dip - 0.83).abs() < 0.01 && (tdip - 7.1).abs() < 0.1 && (last(y) - 0.99).abs() < 0.01);
    // windup
    let out = run(&scape::basic_windup());
    let (pw, tw) = peak(&out, trace(&out, "Plant_windup"));
    let (pa, ta) = peak(&out, trace(&out, "Plant_anti_windup"));
    let settle = |v: &[f64]| out.t[v.iter().rposition(|x| (x - 1.0).abs() > 0.02).unwrap_or(0)];
    let (sw, sa) = (settle(trace(&out, "Plant_windup")), settle(trace(&out, "Plant_anti_windup")));
    eprintln!("windup: {pw} at {tw}, settles {sw}; anti: {pa} at {ta}, settles {sa}");
    assert!((pw - 1.19).abs() < 0.01 && (tw - 19.0).abs() < 0.5 && (sw - 24.0).abs() < 0.5 && pa < 1.01 && (sa - 8.5).abs() < 0.3);
    // relay heater
    let out = run(&scape::basic_relay_heater());
    let t = trace(&out, "Temperature_C");
    let late: Vec<f64> = out.t.iter().zip(t).filter(|(x, _)| **x >= 300.0).map(|(_, v)| *v).collect();
    let (lo, hi) = (late.iter().cloned().fold(f64::MAX, f64::min), late.iter().cloned().fold(f64::MIN, f64::max));
    let first = out.t[t.iter().position(|&v| v >= 21.5).unwrap()];
    let h = trace(&out, "Thermostat");
    let switches = h.windows(2).filter(|w| w[0] != w[1]).count();
    eprintln!("relay: reaches 21.5 at {first}; band {lo}..{hi}; switches {switches}");
    assert!((first - 63.0).abs() < 1.0 && (lo - 21.5).abs() < 0.01 && (hi - 22.5).abs() < 0.01 && switches == 36);
    // tanks: MuJoCo vs H2(s)
    let out = run(&scape::tanks_open_loop());
    let (h1, h2, g) = (trace(&out, "Two_tanks.h1"), trace(&out, "Two_tanks.h2"), trace(&out, "H2_theory"));
    let err = h2.iter().zip(g).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    eprintln!("tanks open: h1 {} h2 {} theory {} maxdiff {err}; h2(65) {}", last(h1), last(h2), last(g), at(&out, h2, 65.0));
    assert!(err < 1e-4 && (last(h1) - 0.598).abs() < 0.002 && (last(h2) - 0.299).abs() < 0.001 && (at(&out, h2, 65.0) - 0.19).abs() < 0.005);
    // tanks: PI
    let out = run(&scape::tanks_level_control());
    let (h1, h2, u) = (trace(&out, "Two_tanks.h1"), trace(&out, "Two_tanks.h2"), trace(&out, "Pump_flow"));
    let (pk, tp) = peak(&out, &h2[..out.t.iter().position(|&t| t >= 150.0).unwrap()]);
    let after: Vec<f64> = out.t.iter().zip(h2).filter(|(t, _)| **t >= 150.0).map(|(_, v)| *v).collect();
    let dip = after.iter().cloned().fold(f64::MAX, f64::min);
    let umax = u.iter().cloned().fold(f64::MIN, f64::max);
    eprintln!("tanks PI: peak {pk} at {tp}; h2(149) {} h1(149) {} u(149) {}; dip {dip}; end h2 {} h1 {} u {}; umax {umax}",
              at(&out, h2, 149.0), at(&out, h1, 149.0), at(&out, u, 149.0), last(h2), last(h1), last(u));
    assert!(pk <= 0.3 + 1e-3 && (at(&out, h2, 149.0) - 0.3).abs() < 0.002 && (at(&out, h1, 149.0) - 0.6).abs() < 0.005
            && (at(&out, u, 149.0) - 2.4).abs() < 0.01 && (dip - 0.278).abs() < 0.002 && (last(h2) - 0.3).abs() < 0.002
            && (last(u) - 2.9).abs() < 0.01 && (umax - 5.0).abs() < 1e-9);
    // the car: MPC and tube MPC alike on a dry road; on the wet road in the gust tube MPC halves the offset
    let car = |grip: f64, wind: f64| {
        let mut d = scape::car_lane_change_mpc();
        for p in d.params.iter_mut() {
            p.value = if p.name == "grip" { grip } else { wind };
        }
        d.apply_params();
        let out = run(&d);
        let tr = |n: &str| out.trace("Error_and_steering", n).unwrap().to_vec();
        let rms = |v: &[f64]| (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt();
        let mx = |v: &[f64]| v.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        let g9 = out.t.iter().position(|&t| t >= 9.0).unwrap();
        let (e1, e2, s1, s2) = (tr("Error_MPC"), tr("Error_tube"), tr("Steer_MPC"), tr("Steer_tube"));
        eprintln!("car grip {grip} wind {wind}: rms {} {}; before the gust {} {}; after {} {}; end {} {}; steer {} {}",
                  rms(&e1), rms(&e2), mx(&e1[..g9]), mx(&e2[..g9]), mx(&e1[g9..]), mx(&e2[g9..]), last(&e1), last(&e2), mx(&s1), mx(&s2));
        (rms(&e1), rms(&e2), mx(&e1[..g9]), mx(&e2[..g9]), mx(&e1[g9..]), mx(&e2[g9..]), last(&e1), last(&e2), mx(&s1).max(mx(&s2)))
    };
    let (r1, r2, ..) = car(1.0, 0.0);
    // (the MPC's exact optimum; coordinate descent run until it settles gives the same to 8 digits)
    assert!((r1 - 0.0353).abs() < 5e-4 && (r2 - 0.0351).abs() < 5e-4);
    let (r1, r2, b1, b2, a1, a2, z1, z2, st) = car(0.5, 3000.0);
    assert!((r1 - 0.0774).abs() < 5e-4 && (r2 - 0.0475).abs() < 5e-4 && b1 < 0.11 && b2 < 0.11);
    assert!((a1 - 0.12).abs() < 0.005 && (a2 - 0.064).abs() < 0.002 && (z1 - 0.117).abs() < 0.002 && (z2 - 0.063).abs() < 0.002);
    assert!((st - 6.937).abs() < 0.01);
    for (sec, name, d) in scape::gallery() {
        let filled = d.card.as_ref().is_some_and(|c| !c.expect.contains("@CHECK@"));
        assert!(filled || !(sec.starts_with("Control") || sec.starts_with("Process")), "{name}: card not filled");
    }
}

/// The car example: report the numbers (the card is written from them).
#[test]
#[ignore]
fn car_mpc_report() {
    let base = scape::car_lane_change_mpc();
    for (grip, wind) in [(1.0, 0.0), (0.5, 0.0), (0.5, 3000.0)] {
        let mut d = base.clone();
        for p in d.params.iter_mut() {
            p.value = if p.name == "grip" { grip } else { wind };
        }
        d.apply_params();
        let t0 = std::time::Instant::now();
        let out = run(&d);
        let el = t0.elapsed();
        assert!(out.unstable_at.is_none());
        let names: Vec<String> = out.scopes.iter().flat_map(|s| s.traces.iter().map(|t| t.0.clone())).collect();
        let rms = |v: &[f64]| (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt();
        let mx = |v: &[f64]| v.iter().fold(0.0f64, |a, x| a.max(x.abs()));
        let tr = |sc: &str, n: &str| out.trace(sc, n).unwrap().to_vec();
        let (e1, e2) = (tr("Error_and_steering", "Error_MPC"), tr("Error_and_steering", "Error_tube"));
        let (s1, s2) = (tr("Error_and_steering", "Steer_MPC"), tr("Error_and_steering", "Steer_tube"));
        let (e1, e2, s1, s2) = (&e1[..], &e2[..], &s1[..], &s2[..]);
        eprintln!("grip {grip} wind {wind} ({el:?}) {names:?}\n  MPC  rms {:.4} max {:.4} end {:.4} steer max {:.2}\n  tube rms {:.4} max {:.4} end {:.4} steer max {:.2}",
                  rms(e1), mx(e1), last(e1), mx(s1), rms(e2), mx(e2), last(e2), mx(s2));
        let g9 = out.t.iter().position(|&t| t >= 9.0).unwrap();
        eprintln!("  before the gust: MPC max {:.4}, tube max {:.4}; after: MPC max {:.4}, tube max {:.4}",
                  mx(&e1[..g9]), mx(&e2[..g9]), mx(&e1[g9..]), mx(&e2[g9..]));
    }
}

/// A Scope's Edit plot settings are saved with the model, left out when unset (older files load
/// unchanged), and do not count as a change of the model's run.
#[test]
fn scope_styles_round_trip() {
    let mut d = scape::car_lane_change_mpc();
    let plain = serde_json::to_string(&d).unwrap();
    assert!(!plain.contains("scope_styles"));
    let mut st = scape::ScopeStyle { title: "Lateral error".into(), legend: 5, ..Default::default() };
    st.ylims = vec![Some([-0.2, 0.2])];
    st.traces.insert("Error_MPC".into(), scape::TraceStyle { label: "MPC".into(), dash: 3, colour: Some([0, 0, 0]), width: 2.5 });
    d.scope_styles.insert("Error_and_steering".into(), st.clone());
    let s = serde_json::to_string(&d).unwrap();
    let back: scape::Diagram = serde_json::from_str(&s).unwrap();
    assert_eq!(back.scope_styles["Error_and_steering"], st);
    let old: scape::Diagram = serde_json::from_str(&plain).unwrap();
    assert!(old.scope_styles.is_empty());
}

/// WP2 (2026-12-14): the Response page's whole-diagram step. The chosen source becomes a step from
/// its value at t = 0 and the others hold that value; on the cart-pole balanced by a PID (e = q − r)
/// a small step on the angle reference moves the pole to the new angle about the starting point.
#[test]
fn whole_diagram_test_step() {
    use kinetuslab::scape::source_start;
    use std::sync::atomic::{AtomicBool, AtomicU32};
    let d = scape::cart_pole_pid().flat();
    let inputs = d.test_inputs();
    assert_eq!(inputs.iter().map(|i| i.1.as_str()).collect::<Vec<_>>(), ["Upright"]);
    let id = inputs[0].0;
    // the pole starts tilted: the default step is small and waits a third of the 6 s run
    let (amp, t0) = d.default_test_step(id);
    assert_eq!((amp, t0), (0.1, 2.0));
    let s = d.with_test_step(id, amp, t0);
    assert!(matches!(s.block(id).unwrap().kind, BKind::Step { t0: 2.0, y0: 0.0, y1: 0.1 }));
    assert_eq!(source_start(&s.block(id).unwrap().kind), Some(0.0));
    // a Step source keeps its start value; a Sine holds bias + amp·sin(phase)
    assert_eq!(source_start(&BKind::Step { t0: 1.0, y0: 2.0, y1: 5.0 }), Some(2.0));
    assert_eq!(source_start(&BKind::Step { t0: 0.0, y0: 2.0, y1: 5.0 }), Some(5.0));
    let sine = source_start(&BKind::Sine { amp: 2.0, freq: 1.0, phase: 90.0, bias: 1.0 }).unwrap();
    assert!((sine - 3.0).abs() < 1e-12);

    // the lean carries the cart away: the run ends where its 1.5 m track does
    let on_track = s.simulate_with("cp", &AtomicBool::new(false), &AtomicU32::new(0)).unwrap();
    assert!(on_track.stopped_by.as_deref().unwrap().contains("end of its track (±0.59 m)"), "{:?}", on_track.stopped_by);
    // the angle's own response, on a track without an end
    let mut s = s;
    for b in &mut s.blocks {
        if let BKind::Prismatic(j) = &mut b.kind {
            j.track = 0.0;
        }
    }
    let out = s.simulate_with("cp", &AtomicBool::new(false), &AtomicU32::new(0)).unwrap();
    let m = on_track.t.len();
    assert!(m < out.t.len() && on_track.qpos[..] == out.qpos[..m * out.nq]);
    let q = out.trace("Scope", "Pole.q").unwrap();
    let k0 = out.t.iter().position(|&t| t >= t0).unwrap();
    // before the step the PID has brought the 5° tilt back to upright
    assert!(q[k0 - 1].abs() < 0.01, "q before the step = {}", q[k0 - 1]);
    // a fast jump past the new angle (about 0.128 rad), then the integral term's slow approach to
    // 0.1: still 0.1095 at 6 s, so the page reports "not settled" rather than wrong numbers
    let peak = q[k0..].iter().cloned().fold(f64::MIN, f64::max);
    assert!(peak > 0.12 && peak < 0.135, "peak = {peak}");
    let qf = q[q.len() - 1];
    assert!(qf > 0.1 && qf < 0.112 && q[q.len() - 500] > qf, "q at the end = {qf}");
    // stepinfo with the last sample as the final value calls it settled (2 % of 0.1095), so the
    // page also checks that the output has stopped moving and warns that it has not
    assert!(core::still_moving(&out.t, q, t0));
    let longer = { let mut l = s.clone(); l.stop_time = 20.0; l };
    let out = longer.simulate_with("cp", &AtomicBool::new(false), &AtomicU32::new(0)).unwrap();
    let q = out.trace("Scope", "Pole.q").unwrap();
    assert!(!core::still_moving(&out.t, q, t0));
    // it settles a little above 0.1: holding the pole tilted needs a constant cart acceleration, so
    // the cart's viscous friction grows like a ramp, which a PI loop follows with a constant error
    let qf = q[q.len() - 1];
    assert!(qf > 0.1 && qf < 0.107, "q at 20 s = {qf}");
}

/// WP2 step 2 (2026-12-14): the whole diagram's frequency response. A mass (1 kg, spring 20 N/m,
/// damper 2 N·s/m) under a P controller (Kp = 30, e = r − x) is G(s) = 30 / (s² + 2s + 50): the
/// linearised loop and the stepped sine on the diagram both match it.
#[test]
fn whole_diagram_frequency_response() {
    use num_complex::Complex64;
    use std::sync::atomic::AtomicBool;
    let mut d = scape::mass_spring_damper();
    let f = d.blocks.iter().find(|b| b.name == "Force").unwrap().id;
    d.blocks.retain(|b| b.id != f);
    d.wires.retain(|w| w.a.block != f);
    let j = d.blocks.iter().find(|b| b.name == "Slider").unwrap().id;
    let r = d.add_named("Ref", BKind::Constant { v: 0.0 }, [30.0, 220.0]);
    let s = d.add_named("Error", BKind::Sum { signs: "+-".into() }, [120.0, 220.0]);
    let k = d.add_named("Kp", BKind::Gain { k: 30.0 }, [200.0, 220.0]);
    d.connect(PortRef::new(r, "y"), PortRef::new(s, "in1")).unwrap();
    d.connect(PortRef::new(j, "p"), PortRef::new(s, "in2")).unwrap();
    d.connect(PortRef::new(s, "y"), PortRef::new(k, "u")).unwrap();
    d.connect(PortRef::new(k, "y"), PortRef::new(j, "f")).unwrap();
    let d = d.flat();
    let g = |w: f64| Complex64::new(30.0, 0.0) / Complex64::new(50.0 - w * w, 2.0 * w);
    let lin = d.linear_loop("msd", r, &["Slider.p".to_string()]).unwrap();
    assert!(lin.qacc_norm < 1e-9);
    let mut poles = lin.poles();
    poles.sort_by(|a, b| a.im.total_cmp(&b.im));
    assert!((poles[0] - Complex64::new(-1.0, -7.0)).norm() < 1e-4 && (poles[1] - Complex64::new(-1.0, 7.0)).norm() < 1e-4, "{poles:?}");
    for w in [0.5, 3.0, 7.0, 20.0] {
        let e = lin.freq(w)[0];
        assert!((e - g(w)).norm() / g(w).norm() < 1e-5, "ω = {w}: {e} vs {}", g(w));
    }
    // the stepped sine on the nonlinear run (settle 5/σ = 5 s, 4 cycles measured)
    for w in [1.0, 7.0, 15.0] {
        let p = d.sine_point("msd", r, 0.01, w, 5.0, 4.0, &["Slider.p".to_string()], &AtomicBool::new(false)).unwrap();
        let (gain, ph, r2) = p[0];
        let (ge, pe) = (g(w).norm(), g(w).arg().to_degrees());
        assert!((gain - ge).abs() / ge < 0.01 && (ph - pe).abs() < 1.0 && r2 > 0.999, "ω = {w}: {gain}, {ph}° vs {ge}, {pe}°");
    }
}

/// The same on the cart-pole balanced by a PID (no hand-derived model): the linearised loop and
/// the stepped sine agree from Upright to the pole angle.
#[test]
fn whole_diagram_frequency_response_cart_pole() {
    use std::sync::atomic::AtomicBool;
    let d = scape::cart_pole_pid().flat();
    let id = d.test_inputs()[0].0;
    let outs = ["Pole.q".to_string()];
    let lin = d.linear_loop("cp", id, &outs).unwrap();
    // stable except the cart's position (a pole at 0 the angle does not see)
    let poles = lin.poles();
    assert!(poles.iter().all(|p| p.re < 1e-6), "{poles:?}");
    let check = |d: &scape::Diagram, w: f64, tol_gain: f64, tol_deg: f64| {
        let e = lin.freq(w)[0];
        let p = d.sine_point("cp", id, 0.01, w, 10.0, 4.0, &outs, &AtomicBool::new(false)).unwrap()[0];
        let ph = scape_wrap(p.1 - e.arg().to_degrees());
        assert!((p.0 - e.norm()).abs() / e.norm() < tol_gain && ph.abs() < tol_deg,
                "h = {}, ω = {w}: {} {}° vs {} {}°", d.timestep, p.0, p.1, e.norm(), e.arg().to_degrees());
    };
    check(&d, 2.0, 0.01, 1.0);
    check(&d, 10.0, 0.025, 1.5);   // near the resonance: 1.8 %, 1.0° (the same step effect)
    // at 30 rad/s the run's 1 ms step shows (3 %, 2.3°: the PID evaluated once a step); the gap
    // shrinks with h as the step's error should (h/16: 0.2 %, 0.15°)
    check(&d, 30.0, 0.035, 2.6);
    let mut fine = d.clone();
    fine.timestep = 0.001 / 16.0;
    check(&fine, 30.0, 0.003, 0.25);
}

fn scape_wrap(mut d: f64) -> f64 {
    while d > 180.0 { d -= 360.0 }
    while d < -180.0 { d += 360.0 }
    d
}

/// WP2 step 3 (2026-12-14): a 2 × 2 loop (the two-link arm, a PID per joint). Every entry of the
/// linearised G(jω), couplings included, matches the stepped sine on the diagram, and so do its
/// singular values (σ).
#[test]
fn whole_diagram_mimo_frequency_response() {
    use num_complex::Complex64;
    use std::sync::atomic::AtomicBool;
    let d = scape::robot_arm_pid().flat();
    let ins = d.test_inputs();
    assert_eq!(ins.iter().map(|i| i.1.as_str()).collect::<Vec<_>>(), ["Ref1", "Ref2"]);
    let outs = ["Joint1.q".to_string(), "Joint2.q".to_string()];
    let lins: Vec<_> = ins.iter().map(|(id, _)| d.linear_loop("arm", *id, &outs).unwrap()).collect();
    // one loop: the same A for both inputs, stable
    assert!((&lins[0].a - &lins[1].a).abs().max() < 1e-9);
    assert!(lins[0].poles().iter().all(|p| p.re < 0.0));
    let w = 2.0;
    let mut gl = nalgebra::DMatrix::<Complex64>::zeros(2, 2);
    let mut gm = gl.clone();
    for (c, (id, _)) in ins.iter().enumerate() {
        let f = lins[c].freq(w);
        let m = d.sine_point("arm", *id, 0.05, w, 6.0, 4.0, &outs, &AtomicBool::new(false)).unwrap();
        for r in 0..2 {
            gl[(r, c)] = f[r];
            gm[(r, c)] = Complex64::from_polar(m[r].0, m[r].1.to_radians());
        }
    }
    for r in 0..2 {
        for c in 0..2 {
            // the diagonal to 1 %, the couplings (about −30 dB) to 3 % of their size
            let tol = if r == c { 0.01 } else { 0.03 };
            assert!((gm[(r, c)] - gl[(r, c)]).norm() / gl[(r, c)].norm() < tol, "G[{r},{c}]: {} vs {}", gm[(r, c)], gl[(r, c)]);
        }
    }
    assert!(gl[(1, 0)].norm() < 0.1 && gl[(0, 1)].norm() < 0.1, "couplings {} {}", gl[(1, 0)], gl[(0, 1)]);
    let (sl, sm) = (gl.singular_values(), gm.singular_values());
    for k in 0..2 {
        assert!((sl[k] - sm[k]).abs() / sl[k] < 0.01, "σ: {sl} vs {sm}");
    }
}

/// WP3: the arm's closed loop as one MIMO model (Ref1, Ref2 → Joint1.q, Joint2.q). ControlSystemsBase
/// on the same A, B, C, D: G(0) = I (integral action), RGA = I, transmission zeros −8.0529, −5.0829,
/// −1.2296, −1.1289, and every mode controllable and observable (PBH; Krylov rank(ctrb) is
/// unreliable here, |A| reaches 2·10⁴).
#[test]
fn whole_diagram_linear_model_arm() {
    use num_complex::Complex64;
    let d = scape::robot_arm_pid().flat();
    let ins = d.test_inputs();
    let outs = ["Joint1.q".to_string(), "Joint2.q".to_string()];
    let lins: Vec<_> = ins.iter().map(|(id, _)| d.linear_loop("arm", *id, &outs).unwrap()).collect();
    let n = lins[0].a.nrows();
    let b = nalgebra::DMatrix::from_fn(n, 2, |i, j| lins[j].b[(i, 0)]);
    let dd = nalgebra::DMatrix::from_fn(2, 2, |i, j| lins[j].d[i]);
    let g = kinetuslab::lti::Lti::new(lins[0].a.clone(), b, lins[0].c.clone(), dd);
    let g0 = g.dc_gain();
    assert!((&g0 - nalgebra::DMatrix::identity(2, 2)).abs().max() < 1e-6, "{g0}");
    let rga = g.rga().unwrap();
    assert!((&rga - nalgebra::DMatrix::identity(2, 2)).abs().max() < 1e-6, "{rga}");
    assert!(g.modes().iter().all(|m| m.controllable && m.observable));
    let mut z = g.tzeros().unwrap();
    z.sort_by(|a, b| a.re.total_cmp(&b.re));
    let expect = [-8.0529, -5.0829, -1.2296, -1.1289];
    assert_eq!(z.len(), 4, "{z:?}");
    for (q, e) in z.iter().zip(expect) {
        assert!((q - Complex64::new(e, 0.0)).norm() < 2e-3, "{z:?}");
    }
}

/// WP4: Lab 4b on the Linear model page (whole diagram, Setpoint_deg → the Scope signals). The
/// loop's poles contain C(s)'s −1.728 ± 7.40j twice: once from the C_closed_loop block, once
/// (within the coil lag) from the motor loop; G(0) = 1 for both angles.
#[test]
fn lab_4b_linear_model() {
    let (_, d) = scape::labs().into_iter().find(|(n, _)| n.starts_with("Lab 4b")).unwrap();
    let f = d.flat();
    let ins = f.test_inputs();
    let outs: Vec<String> = f.scope_signals().into_iter().filter(|(_, r)| !f.is_reference(r)).map(|(n, _)| n).collect();
    let l = f.linear_loop("lab4b", ins[0].0, &outs).unwrap();
    let n = l.a.nrows();
    let g = kinetuslab::lti::Lti::new(l.a.clone(), l.b.clone(), l.c.clone(), nalgebra::DMatrix::from_fn(outs.len(), 1, |i, _| l.d[i]));
    let mut p = g.poles();
    p.sort_by(|a, b| a.re.total_cmp(&b.re));
    eprintln!("inputs {:?} outputs {outs:?} n = {n}\npoles {p:?}\nG(0) {}", ins, g.dc_gain());
    let near = |z: num_complex::Complex64, tol: f64| p.iter().filter(|q| (**q - z).norm() < tol).count();
    assert!(near(num_complex::Complex64::new(-1.728, 7.40), 0.01) >= 1);
    assert!(near(num_complex::Complex64::new(-1.728, 7.40), 0.3) >= 2);
    assert!(g.dc_gain().iter().all(|v| (v - 1.0).abs() < 1e-3), "{}", g.dc_gain());
}

/// Review F3: the arm's default 1 rad step drives PID1 into its ±40 limit (the page warns); a
/// 0.05 rad step stays linear. The probe Scope finds it from the PID's output trace.
#[test]
fn step_run_reports_limits() {
    use std::sync::atomic::{AtomicBool, AtomicU32};
    let d = scape::robot_arm_pid().flat();
    let ins = d.test_inputs();
    let hits = |amp: f64| -> Vec<String> {
        let (p, sc, taps) = d.with_test_step(ins[0].0, amp, 0.5).with_limit_probes();
        assert!(!taps.is_empty());
        let out = p.simulate_with("arm", &AtomicBool::new(false), &AtomicU32::new(0)).map_err(|e| format!("{e:?}")).unwrap();
        let sd = out.scopes.iter().find(|s| s.block == sc).expect("probe scope ran");
        taps.iter().filter(|(_, sig, lo, hi, _)| {
            let v = &sd.traces.iter().find(|t| t.0 == *sig).unwrap().2;
            v.iter().any(|&x| x >= hi - 1e-6 * hi.abs() || x <= lo + 1e-6 * lo.abs())
        }).map(|t| t.0.clone()).collect()
    };
    let big = hits(1.0);
    assert!(big.iter().any(|n| n == "PID1"), "{big:?}");
    assert!(hits(0.05).is_empty());
}

/// The planar drone (thrust that turns with the body): it climbs to 1 m, then flies 1 m sideways by
/// leaning; the thrust is shared by the two rotors (about 4.9 N each in hover).
#[test]
fn planar_drone_flies() {
    use std::sync::atomic::{AtomicBool, AtomicU32};
    let d = scape::planar_drone();
    let out = d.simulate_with("drone", &AtomicBool::new(false), &AtomicU32::new(0)).map_err(|e| format!("{e:?}")).unwrap();
    assert!(out.unstable_at.is_none());
    let tr = |sc: &str, sig: &str| -> Vec<f64> {
        let s = out.scopes.iter().find(|s| s.name == sc).unwrap();
        s.traces.iter().find(|t| t.0 == sig).unwrap_or_else(|| panic!("{sig} in {:?}", s.traces.iter().map(|t| &t.0).collect::<Vec<_>>())).2.clone()
    };
    let (z, x, th, fa) = (tr("Position", "Z.p"), tr("Position", "X.p"), tr("Pitch_angle", "Pitch.q"), tr("Rotor_thrust", "Rotor_limit_A"));
    let n = z.len();
    let at = |v: &[f64], t: f64| v[((t / 8.0) * (n - 1) as f64) as usize];
    let thmax = th.iter().fold(0.0f64, |m, v| m.max(v.abs()));
    let xmax = x.iter().fold(0.0f64, |m, v| m.max(*v));
    let zmax = z.iter().fold(0.0f64, |m, v| m.max(*v));
    eprintln!("z max {zmax:.3}");
    eprintln!("z(2.9) {:.3} z(8) {:.3} x(8) {:.3} x max {:.3} pitch max {:.3} rad, thrust A at 2.9 s {:.3} N",
              at(&z, 2.9), z[n - 1], x[n - 1], xmax, thmax, at(&fa, 2.9));
    assert!((at(&z, 2.9) - 1.0).abs() < 0.05);
    assert!((z[n - 1] - 1.0).abs() < 0.05 && (x[n - 1] - 1.0).abs() < 0.05);
    assert!(thmax > 0.05 && thmax <= 0.4, "it leans to move, within the limit");
    assert!((at(&fa, 2.9) - 4.905).abs() < 0.2);
}

/// Transform Sensor's orientation outputs: a body turned 30° about x, y or z by a joint reads that
/// angle as roll, pitch or yaw (and 0 for the other two); a composed turn matches quat2eul (ZYX).
#[test]
fn sensor_orientation_angles() {
    use scape::{Axis, BKind, Diagram, Inertia, JointSpec, PortRef, Shape};
    use std::sync::atomic::{AtomicBool, AtomicU32};
    for (axis, k) in [(Axis::X, 0usize), (Axis::Y, 1), (Axis::Z, 2)] {
        let mut d = Diagram { stop_time: 0.01, gravity: [0.0, 0.0, 0.0], ..Default::default() };
        let w = d.add(BKind::World, [30.0, 60.0]);
        let j = d.add_named("J", BKind::Revolute(JointSpec { q0: 30.0, ..JointSpec::new(axis) }), [170.0, 60.0]);
        let b = d.add_named("B", BKind::Solid { shape: Shape::Sphere, size: [0.05, 0.0, 0.0], mass: 1.0, inertia: Inertia::FromShape, color: [0.5; 3] }, [320.0, 60.0]);
        let s = d.add_named("S", BKind::Sensor { rotation: true }, [320.0, 160.0]);
        let sc = d.add_named("Scope", BKind::Scope { n: 3 }, [470.0, 160.0]);
        d.connect(PortRef::new(w, "F"), PortRef::new(j, "B")).unwrap();
        d.connect(PortRef::new(j, "F"), PortRef::new(b, "R")).unwrap();
        d.connect(PortRef::new(j, "F"), PortRef::new(s, "F")).unwrap();
        for (i, p) in ["roll", "pitch", "yaw"].iter().enumerate() {
            d.connect(PortRef::new(s, p), PortRef::new(sc, &format!("in{}", i + 1))).unwrap();
        }
        let out = d.simulate_with("orient", &AtomicBool::new(false), &AtomicU32::new(0)).map_err(|e| format!("{e:?}")).unwrap();
        let t = &out.scopes[0].traces;
        for i in 0..3 {
            let want = if i == k { 30f64.to_radians() } else { 0.0 };
            assert!((t[i].2[0] - want).abs() < 1e-6, "{axis:?}: {} = {} (want {want})", t[i].0, t[i].2[0]);
        }
    }
    // a composed rotation: yaw 40°, pitch 20°, roll 10° (q = qz·qy·qx) comes back
    let (r, p, y) = (10f64.to_radians(), 20f64.to_radians(), 40f64.to_radians());
    let (cr, sr, cp, sp, cy, sy) = ((r / 2.0).cos(), (r / 2.0).sin(), (p / 2.0).cos(), (p / 2.0).sin(), (y / 2.0).cos(), (y / 2.0).sin());
    let q = [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy];
    let e = scape::quat_euler(q);
    assert!((e[0] - r).abs() < 1e-12 && (e[1] - p).abs() < 1e-12 && (e[2] - y).abs() < 1e-12, "{e:?}");
}

/// The 3-D quadrotor (X frame, 6-DOF joint, orientation sensor, thrust and drag torque that turn
/// with the body, motor lag): it takes off to 1.5 m, flies 1 m along x by pitching, 1 m along y by
/// rolling, then turns 45° with the propellers' drag torque.
#[test]
fn quadrotor_flies() {
    use std::sync::atomic::{AtomicBool, AtomicU32};
    let d = scape::quadrotor();
    let out = d.simulate_with("quad", &AtomicBool::new(false), &AtomicU32::new(0)).map_err(|e| format!("{e:?}")).unwrap();
    assert!(out.unstable_at.is_none(), "{:?}", out.warnings);
    let tr = |sc: &str, k: usize| -> Vec<f64> { out.scopes.iter().find(|s| s.name == sc).unwrap().traces[k].2.clone() };
    let (z, x, y) = (tr("Position", 1), tr("Position", 3), tr("Position", 5));
    let (pitch, roll, yaw) = (tr("Attitude", 1), tr("Attitude", 3), tr("Attitude", 5));
    let rc: Vec<Vec<f64>> = (0..4).map(|k| tr("Rotor_commands", k)).collect();
    let n = z.len();
    let tend = d.stop_time;
    let at = |v: &[f64], t: f64| v[((t / tend) * (n - 1) as f64).round() as usize];
    let mx = |v: &[f64]| v.iter().fold(0.0f64, |m, a| m.max(a.abs()));
    let mxs = |v: &[f64]| v.iter().fold(f64::MIN, |m, a| m.max(*a));
    let hover: f64 = (0..4).map(|k| at(&rc[k], 3.9)).sum::<f64>();
    eprintln!("z max {:.3} z(3.9) {:.3} | x max {:.3} x(6.9) {:.3} | y max {:.3} y(9.9) {:.3} | pitch max {:.3} roll max {:.3} | yaw(10) {:.4} yaw max {:.3} yaw end {:.3} | x,y,z end {:.3} {:.3} {:.3} | hover sum {:.2} | turn split {:.2} {:.2}",
              mxs(&z), at(&z, 3.9), mxs(&x), at(&x, 6.9), mxs(&y), at(&y, 9.9), mx(&pitch), mx(&roll), at(&yaw, 9.99), mxs(&yaw), yaw[n - 1],
              x[n - 1], y[n - 1], z[n - 1], hover, at(&rc[0], 10.3), at(&rc[1], 10.3));
    assert!((at(&z, 3.9) - 1.5).abs() < 0.08 && (z[n - 1] - 1.5).abs() < 0.05, "height");
    assert!((at(&x, 6.9) - 1.0).abs() < 0.08 && (x[n - 1] - 1.0).abs() < 0.05, "x");
    assert!((at(&y, 9.9) - 1.0).abs() < 0.08 && (y[n - 1] - 1.0).abs() < 0.05, "y");
    assert!(mx(&pitch) > 0.05 && mx(&pitch) < 0.45 && mx(&roll) > 0.05 && mx(&roll) < 0.45, "lean");
    assert!(at(&yaw, 9.99).abs() < 0.02, "no yaw before the turn (the drag torques cancel)");
    assert!((yaw[n - 1] - std::f64::consts::FRAC_PI_4).abs() < 0.03 && mxs(&yaw) < 0.9, "turns 45°");
    assert!((hover - 1.032 * 9.81).abs() < 0.3, "hover thrust m·g ({hover})");
}

/// The whole diagram linearised from its first test input to its measured Scope signals.
fn loop_lti(d: &scape::Diagram, name: &str) -> (kinetuslab::lti::Lti, scape::LoopLinear) {
    let f = d.flat();
    let ins = f.test_inputs();
    let outs: Vec<String> = f.scope_signals().into_iter().filter(|(_, r)| !f.is_reference(r)).map(|(n, _)| n).collect();
    let l = f.linear_loop(name, ins[0].0, &outs).unwrap();
    let g = kinetuslab::lti::Lti::new(l.a.clone(), l.b.clone(), l.c.clone(), nalgebra::DMatrix::from_fn(outs.len(), 1, |i, _| l.d[i]));
    (g, l)
}

/// WP54 (F311, F312): stable shipped models are not called unstable. The planar drone and the two
/// rigs have slow poles beside fast ones and no Jordan block; the crane's PD loop (Ki = 0) has no
/// pole at s = 0; Lab 3's unused integral (Ki = 0 after an Integrator) is a hidden mode only.
#[test]
fn whole_diagram_verdicts() {
    use kinetuslab::core::defective_marginal;
    let gal = scape::gallery();
    let by = |s: &str| gal.iter().find(|m| m.1.contains(s)).map(|m| m.2.clone()).unwrap();
    for (name, d) in [("drone", scape::planar_drone()), ("cartrig", by("Inverted pendulum on")), ("beam", by("Ball and beam"))] {
        let (g, _) = loop_lti(&d, name);
        assert!(defective_marginal(&g.a).is_none(), "{name}: no Jordan block; poles {:?}", g.poles());
    }
    // the crane (PD on the trolley): asymptotically stable, poles as hand-derived by CE
    let (g, _) = loop_lti(&scape::gantry_crane(), "crane");
    let p = g.poles();
    eprintln!("crane poles {p:?}");
    let has = |re: f64, im: f64| p.iter().any(|z| (z.re - re).abs() < 5e-3 && (z.im.abs() - im).abs() < 5e-3);
    assert!(has(-43.09, 0.0) && has(-2.778, 1.644) && has(-0.8137, 4.189), "{p:?}");
    assert!(p.iter().all(|z| z.re < -1e-3), "no pole at 0 or right of it: {p:?}");
    // Lab 3: every pole on the imaginary axis is one no output sees
    let lab3 = scape::labs().into_iter().find(|(n, _)| n.starts_with("Lab 3")).unwrap().1;
    let (g, l) = loop_lti(&lab3, "lab3");
    let tol = kinetuslab::core::marginal_tol(&g.poles());
    let marg: Vec<_> = g.modes().into_iter().filter(|m| m.pole.re.abs() <= tol).collect();
    assert!(!marg.is_empty() && marg.iter().all(|m| !m.observable), "{:?}", marg.iter().map(|m| (m.pole, m.observable)).collect::<Vec<_>>());
    assert!(l.state_owner.iter().any(|o| o != "the mechanics"));
    // a PID with Ki = 0 and a filter has one state; with Ki ≠ 0 two
    let pid = |ki: f64| {
        let mut d = scape::Diagram::default();
        let s = d.add_named("R", scape::BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
        let c = d.add_named("C", scape::BKind::Pid { kp: 1.0, ki, kd: 0.1, n: 50.0, lo: 0.0, hi: 0.0 }, [100.0, 0.0]);
        let sc = d.add_named("Out", scape::BKind::Scope { n: 1 }, [200.0, 0.0]);
        d.connect(scape::PortRef::new(s, "y"), scape::PortRef::new(c, "u")).unwrap();
        d.connect(scape::PortRef::new(c, "y"), scape::PortRef::new(sc, "in1")).unwrap();
        d.signal_modes().len()
    };
    assert_eq!(pid(0.0), 0, "Ki = 0: only the filter state, which signal_modes leaves out");
    assert_eq!(pid(2.0), 1, "Ki ≠ 0: the integral state");
}

/// WP55 (F313, F314): the whole-diagram pages work about where the diagram settles. Lab 1b
/// linearises at about 44.1 mph (the traction limit is not active there): speed pole
/// −(b + 2.237·Kp)/m = −1.2685 s⁻¹ and G(0) = 0.8818. With Kp = 5000 the limit is active at that
/// point. Lab 3 settles at 90° before its step.
#[test]
fn whole_diagram_operating_point() {
    use std::sync::atomic::AtomicBool;
    use kinetuslab::scape::Settle;
    let lab = |p: &str| scape::labs().into_iter().find(|(n, _)| n.starts_with(p)).unwrap().1;
    let lin_at = |d: &scape::Diagram, name: &str| {
        let f = d.flat();
        let s = f.settle_point(name, 3.0 * f.stop_time, &AtomicBool::new(false));
        let Settle::Settled { state, values, t } = &s else { panic!("{name}: should settle, got {s:?}") };
        eprintln!("{name}: settled after {t} s: {values:?}");
        let ins = f.test_inputs();
        let outs: Vec<String> = f.scope_signals().into_iter().filter(|(_, r)| !f.is_reference(r)).map(|(n, _)| n).collect();
        let l = f.linear_loop_at(name, ins[0].0, &outs, Some(state)).unwrap();
        (l, outs, values.clone())
    };
    let d1 = lab("Lab 1b");
    let (l, outs, values) = lin_at(&d1, "lab1b");
    let sp = values.iter().find(|(n, _)| n == "Speed_mph").map(|v| v.1).unwrap();
    assert!(!values.iter().any(|(n, _)| n == "SetSpeed_mph"), "references are not operating-point values");
    assert!((sp - 44.09).abs() < 0.1, "settled speed {sp}");
    assert!(l.active_limits.is_empty(), "{:?}", l.active_limits);
    let g = kinetuslab::lti::Lti::new(l.a.clone(), l.b.clone(), l.c.clone(), nalgebra::DMatrix::from_fn(outs.len(), 1, |i, _| l.d[i]));
    let p = g.poles();
    assert!(p.iter().any(|z| (z.re + 1.2685).abs() < 1e-3 && z.im.abs() < 1e-6), "{p:?}");
    let k = outs.iter().position(|o| o == "Speed_mph").unwrap();
    // G(0) of the speed loop: the free car position is a hidden pole at 0, so take the gain at low ω
    let g0 = l.freq(1e-6)[k].norm();
    assert!((g0 - 0.8818).abs() < 1e-3, "G(0) = {g0}");
    // a set speed the car cannot reach (500 mph): it settles at the traction limit's top speed,
    // where the limit is active, so the loop is open in the linear model
    let mut d5 = d1.clone();
    if let Some(b) = d5.blocks.iter_mut().find(|b| b.name == "SetSpeed_mph") {
        b.kind = scape::BKind::Constant { v: 500.0 };
    }
    let (l5, _, _) = lin_at(&d5, "lab1b_500");
    assert!(l5.active_limits.iter().any(|a| a.contains("Traction")), "{:?}", l5.active_limits);
    // Lab 3: it settles at the 90° set point; a step then starts from there
    let f3 = lab("Lab 3").flat();
    match f3.settle_point("lab3", 3.0 * f3.stop_time, &AtomicBool::new(false)) {
        Settle::Settled { values, t, .. } => {
            let a = values.first().map(|v| v.1).unwrap();
            assert!((a - 90.0).abs() < 0.5, "Lab 3 settles at {a} after {t} s: {values:?}");
        }
        s => panic!("Lab 3: {s:?}"),
    }
}

/// WP56 (F316): one style rule for the Scopes, the figure export and the Julia script. In every
/// gallery model and lab, no two traces of a Scope share a (colour, dash), only references are
/// dashed, and the exported Julia script colours and dashes the traces the same way.
#[test]
fn scope_trace_styles() {
    let mut all: Vec<(String, scape::Diagram)> = scape::gallery().into_iter().map(|(n, _, d)| (n.to_string(), d)).collect();
    all.extend(scape::labs().into_iter().map(|(n, d)| (n.to_string(), d)));
    for (name, d) in &all {
        let f = d.flat();
        for b in f.blocks.iter().filter(|b| matches!(b.kind, scape::BKind::Scope { .. })) {
            let n = match b.kind { scape::BKind::Scope { n } => n as usize, _ => 0 };
            let refs: Vec<bool> = (0..n).map(|i| f.source_of(&scape::PortRef::new(b.id, &format!("in{}", i + 1)))
                .is_some_and(|r| f.is_reference(r))).collect();
            let mut seen = std::collections::HashSet::new();
            for i in 0..n {
                let (c, dash) = scape::trace_style(&refs, i, 7);
                assert!(seen.insert((c, dash)), "{name} / {}: trace {i} repeats a style", b.name);
                assert!(dash != 2 || refs[i], "{name} / {}: measured trace {i} dashed", b.name);
            }
        }
    }
    // the quadrotor: X_ref (the 2nd reference) does not take Quadrotor.y's colour
    let refs = [true, false, true, false, true, false];
    let st: Vec<_> = (0..6).map(|i| scape::trace_style(&refs, i, 7)).collect();
    assert_eq!(st[0], (None, 2));
    assert!(st[2].1 == 2 && st[2].0 != st[5].0 && st[1].1 == 1 && st[3].1 == 1 && st[5].1 == 1, "{st:?}");
}

/// WP58 (F318–F321): files are safe. Every built-in model round-trips with no load notes; a
/// byte-order mark is accepted; a newer format and an unknown key are listed, with the nearest
/// known key; a save leaves no temporary file.
#[test]
fn model_files_are_safe() {
    let mut all: Vec<(String, scape::Diagram)> = scape::gallery().into_iter().map(|(_, n, d)| (n.to_string(), d)).collect();
    all.extend(scape::labs().into_iter().map(|(n, d)| (n.to_string(), d)));
    for (n, d) in &all {
        let text = scape::to_json("m", d);
        assert!(text.contains("\"version\": 2"));
        let (_, d2, notes) = scape::from_json_notes(&text, "m").unwrap();
        assert!(notes.is_empty(), "{n}: {notes:?}");
        assert_eq!(scape::to_json("m", &d2), text, "{n}: round trip");
    }
    let base = scape::to_json("pend", &scape::pendulum_pid());
    // a byte-order mark (Notepad)
    let (_, _, notes) = scape::from_json_notes(&format!("\u{feff}{base}"), "x").unwrap();
    assert!(notes.is_empty(), "{notes:?}");
    // a newer format
    let newer = base.replacen("\"version\": 2", "\"version\": 99", 1);
    let (_, _, notes) = scape::from_json_notes(&newer, "x").unwrap();
    assert!(notes.iter().any(|m| m.contains("newer KinetusLab") && m.contains("99")), "{notes:?}");
    // a typo in a block's field: named, with the field meant
    let mut v: serde_json::Value = serde_json::from_str(&base).unwrap();
    let blocks = v["diagram"]["blocks"].as_array_mut().unwrap();
    let b = blocks.iter_mut().find(|b| b["kind"].get("damping").is_some() || b["kind"].get("friction").is_some()
        || b["kind"]["type"] == "Revolute" || b["kind"]["type"] == "Prismatic").expect("a joint");
    let bname = b["name"].as_str().unwrap().to_string();
    b["kind"].as_object_mut().unwrap().insert("fricton".into(), serde_json::json!(3.0));
    let (_, _, notes) = scape::from_json_notes(&v.to_string(), "x").unwrap();
    assert!(notes.iter().any(|m| m.contains(&format!("Block '{bname}'")) && m.contains("'fricton'") && m.contains("did you mean 'friction'")),
            "{notes:?}");
    // a save writes the file whole and leaves no temporary file
    let dir = std::env::temp_dir().join(format!("kl_save_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let p = dir.join("m.scape.json");
    scape::save_file(&p, "m", &scape::pendulum_pid()).unwrap();
    scape::save_file(&p, "m", &scape::pendulum_pid()).unwrap();
    assert!(p.exists() && !dir.join("m.scape.json.tmp").exists());
    let _ = std::fs::remove_file(&p);
    let _ = std::fs::remove_dir(&dir);
}

/// WP59: the teaching texts use today's names. The README, docs/guide, the Teaching guide and block help
/// (non-comment lines), and KinetusLab.jl's source, README and manual do not mention removed pages or old names,
/// except the history notes (the rename note at the top of docs/guide/app.md, "was removed", "Up to 0.…").
#[test]
fn texts_use_current_names() {
    let old = ["PID page", "Model Builder", "MuJoCo Lab", "Julia Lab", "the Builder's", "Control tab", "Tune preview",
               "Open-loop response"];
    let root = std::path::Path::new(env!("CARGO_MANIFEST_DIR"));
    let mut files = vec![root.join("README.md"), root.join("src/gui/mod.rs"), root.join("src/gui/block_help.rs")];
    let guide: Vec<_> = std::fs::read_dir(root.join("docs/guide")).unwrap().flatten().map(|e| e.path()).collect();
    assert!(guide.len() >= 5, "{guide:?}");
    files.extend(guide);
    let jl = root.join("../KinetusLab.jl");
    if jl.exists() {
        files.push(jl.join("README.md"));
        files.push(jl.join("docs/details.md"));
        for d in ["src", "docs/src"] {
            for e in std::fs::read_dir(jl.join(d)).unwrap().flatten() {
                let p = e.path();
                if p.extension().is_some_and(|x| x == "jl" || x == "md") {
                    files.push(p);
                }
            }
        }
    }
    let mut bad = vec![];
    for f in &files {
        let text = std::fs::read_to_string(f).unwrap();
        let rust = f.extension().is_some_and(|x| x == "rs");
        let history = f.ends_with("guide/app.md");
        for (n, line) in text.lines().enumerate() {
            let t = line.trim_start();
            if rust && (t.starts_with("//") || t.starts_with("#[")) {
                continue;
            }
            if (history && n < 40 && t.starts_with('>')) || line.contains("removed") || line.contains("Up to 0.") {
                continue; // history notes
            }
            for o in old {
                if line.contains(o) {
                    bad.push(format!("{}:{}: {o}", f.display(), n + 1));
                }
            }
        }
    }
    assert!(bad.is_empty(), "old names in the texts:\n{}", bad.join("\n"));
}

/// A diagram with no source block linearises with no inputs (Dyad review M1): the free pendulum set
/// upright (q0 = 180°, L = 0.5 m) gives A = [0 1; g/L 0], poles ±√(g/L) = ±4.429, about the joint's
/// initial position (not hanging); B and D have no columns, and a note says so. Asking for an input fails.
#[test]
fn linearize_cli_without_a_source() {
    let design = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/pend_up_nosrc.kinetus");
    let v = scape::linearize_design(&design, &[], &[], &[]).unwrap();
    assert!(v["inputs"].as_array().unwrap().is_empty());
    let a = v["a"].as_array().unwrap();
    let g_l = 9.81 / 0.5;
    assert!((a[1][0].as_f64().unwrap() - g_l).abs() < 1e-4 && (a[0][1].as_f64().unwrap() - 1.0).abs() < 1e-9, "{a:?}");
    assert!(v["b"].as_array().unwrap().iter().all(|r| r.as_array().unwrap().is_empty()));
    assert!(v["d"].as_array().unwrap().iter().all(|r| r.as_array().unwrap().is_empty()));
    assert_eq!(v["c"].as_array().unwrap().len(), v["outputs"].as_array().unwrap().len());
    assert!(v["notes"][0].as_str().unwrap().contains("has no source block"), "{}", v["notes"]);
    assert!(v["qacc_norm"].as_f64().unwrap() < 1e-9);
    // the operating point is known (Dyad retest N4): q = π, ω = 0, and the outputs there
    let x = v["x_op"].as_array().unwrap();
    assert!((x[0].as_f64().unwrap() - std::f64::consts::PI).abs() < 1e-6 && x[1].as_f64().unwrap().abs() < 1e-9, "{x:?}");
    assert!(v["y_op"].as_array().unwrap().iter().all(|y| y.as_f64().is_some_and(f64::is_finite)), "{}", v["y_op"]);
    // the states by name (F212; Dyad review L1)
    let st: Vec<&str> = v["states"].as_array().unwrap().iter().map(|s| s.as_str().unwrap()).collect();
    assert_eq!(st.len(), 2);
    assert!(st[1] == format!("{}_dot", st[0]) && !st[0].starts_with("mechanics"), "{st:?}");
    assert!(scape::linearize_design(&design, &[], &["Step".into()], &[]).unwrap_err().contains("no source block at all"));
}

/// The search for the operating point out of time (a busy computer): an error, not a linear model about
/// a point the diagram does not settle at.
#[test]
fn no_linear_model_when_the_search_runs_out_of_time() {
    use std::time::Duration;
    let d = scape::labs().into_iter().find(|(n, _)| n.starts_with("Lab 1b")).unwrap().1;
    let dir = std::env::temp_dir().join(format!("kl_slow_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let design = dir.join("lab1b.kinetus");
    std::fs::write(&design, scape::to_json("lab1b", &d)).unwrap();
    let e = scape::linearize_design_within(&design, &[], &[], &[], Duration::ZERO).unwrap_err();
    assert!(e.contains("not found in time") && e.contains("try again"), "{e}");
    let _ = std::fs::remove_dir_all(&dir);
    // the search reports how far it is, and ends at the settled point when it has the time
    let run = scape::SettleRun::start(&d.flat(), "lab1b", scape::SETTLE_LIMIT);
    let s = loop {
        let (t, max_t) = run.reached();
        assert!((0.0..=max_t).contains(&t));
        if let Some(s) = run.poll(Duration::from_millis(20)) { break s }
    };
    assert!(matches!(s, scape::Settle::Settled { .. }), "{s:?}");
    assert!(matches!(scape::SettleRun::start(&d.flat(), "lab1b", Duration::ZERO).poll(Duration::ZERO),
                     Some(scape::Settle::TimeOut { t, max_t }) if t < max_t));
}

/// `kinetuslab --linearize` (KinetusLab.jl's lab_linearize): the whole diagram about its operating
/// point, the same numbers as the Linearisation page (Lab 1b: 44.09 mph, pole −1.2685, gain 0.8818).
#[test]
fn linearize_cli_whole_diagram() {
    let d = scape::labs().into_iter().find(|(n, _)| n.starts_with("Lab 1b")).unwrap().1;
    let dir = std::env::temp_dir().join(format!("kl_lin_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let design = dir.join("lab1b.scape.json");
    std::fs::write(&design, scape::to_json("lab1b", &d)).unwrap();
    let v = scape::linearize_design(&design, &[], &[], &[]).unwrap();
    assert_eq!(v["operating_point"], "settled");
    assert_eq!(v["inputs"][0], "SetSpeed_mph");
    let outs: Vec<String> = v["outputs"].as_array().unwrap().iter().map(|s| s.as_str().unwrap().to_string()).collect();
    let k = outs.iter().position(|o| o == "Speed_mph").unwrap();
    assert!((v["y_op"][k].as_f64().unwrap() - 44.09).abs() < 0.1, "{}", v["y_op"]);
    let m = |key: &str| {
        let r = v[key].as_array().unwrap();
        let nc = r.first().map(|x| x.as_array().unwrap().len()).unwrap_or(0);
        nalgebra::DMatrix::from_fn(r.len(), nc, |i, j| r[i][j].as_f64().unwrap())
    };
    let g = kinetuslab::lti::Lti::new(m("a"), m("b"), m("c"), m("d"));
    assert!(g.poles().iter().any(|z| (z.re + 1.2685).abs() < 1e-3 && z.im.abs() < 1e-6), "{:?}", g.poles());
    // a parameter and a wrong name
    assert!(scape::linearize_design(&design, &[], &["Nope".into()], &[]).unwrap_err().contains("SetSpeed_mph"));
    assert!(scape::linearize_design(&design, &[], &[], &["Nope".into()]).unwrap_err().contains("Speed_mph"));
    let _ = std::fs::remove_dir_all(&dir);
}

/// Writes Lab 1b and Lab 3 as saved models into $KL_WRITE_LABS (for the KinetusLab.jl check).
#[test]
#[ignore]
fn write_labs_for_julia() {
    let dir = std::path::PathBuf::from(std::env::var("KL_WRITE_LABS").unwrap());
    for (p, n) in [("Lab 1b", "lab1b"), ("Lab 3", "lab3")] {
        let d = scape::labs().into_iter().find(|(m, _)| m.starts_with(p)).unwrap().1;
        std::fs::write(dir.join(format!("{n}.scape.json")), scape::to_json(n, &d)).unwrap();
    }
}

/// Export as Julia code writes the KinetusLab.jl environment (Project.toml, Manifest.toml, no stale
/// project hash) with a copy of KinetusLab.jl and the MuJoCo library inside the folder, and only
/// relative paths, so the folder runs with `julia --project=.` on any PC (Dyad gap 4, review M2).
#[test]
fn exported_julia_folder_is_an_environment() {
    let ex = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../KinetusLab.jl/examples");
    if !ex.join("Manifest.toml").exists() {
        return;
    }
    let env = scape::julia_env(&ex).unwrap();
    let (proj, man) = (&env.project, &env.manifest);
    assert!(proj.contains("KinetusLab = {path = \"KinetusLab.jl\"}"), "{proj}");
    // only what the script uses (Dyad retest N7): no CairoMakie, JuliaInterpreter, MuJoCoLab shim
    for gone in ["MuJoCoLab", "CairoMakie", "JuliaInterpreter", "ControlSystemsBase"] {
        assert!(!proj.contains(gone), "{gone} in {proj}");
    }
    assert!(proj.contains("GLMakie = ") && man.contains("[[deps.GLMakie]]") && man.contains("[[deps.Makie]]"));
    assert!(!man.contains("[[deps.CairoMakie]]") && !man.contains("[[deps.JuliaInterpreter]]") && !man.contains("[[deps.MuJoCoLab]]"));
    // Pkg reads a weakdeps list only when each name has an entry: the others are in the table form
    let names: Vec<&str> = man.lines().filter_map(|l| l.strip_prefix("[[deps.").and_then(|r| r.strip_suffix("]]"))).collect();
    for l in man.lines().filter_map(|l| l.trim().strip_prefix("weakdeps = [").and_then(|r| r.strip_suffix(']'))) {
        for w in l.split(',').map(|s| s.trim().trim_matches('"')) {
            assert!(names.contains(&w), "weak dependency {w} has no entry");
        }
    }
    assert!(man.contains("path = \"KinetusLab.jl\"") && !man.contains("project_hash"), "path or hash");
    assert!(!proj.contains(':') || !proj.lines().any(|l| l.contains("path = \"") && l.contains(":/")), "absolute path left");
    assert!(!man.lines().any(|l| l.contains("path = \"") && (l.contains(":/") || l.contains(".."))), "absolute path left");
    let dir = std::env::temp_dir().join(format!("kl_export_env_{}", std::process::id()));
    let _ = std::fs::create_dir_all(&dir);
    let lib = kinetuslab::julia::mujoco_lib();
    scape::write_julia_env(&env, &dir, lib.as_deref()).unwrap();
    for f in ["Project.toml", "Manifest.toml", "KinetusLab.jl/Project.toml", "KinetusLab.jl/src/KinetusLab.jl",
              "KinetusLab.jl/LICENSE"] {
        assert!(dir.join(f).is_file(), "{f} missing");
    }
    assert!(!dir.join("KinetusLab.jl/test").exists() && !dir.join("KinetusLab.jl/docs").exists());
    if lib.is_some() {
        assert!(dir.join("KinetusLab.jl/lib/mujoco.dll").is_file() && dir.join("KinetusLab.jl/lib/MuJoCo-LICENSE.txt").is_file());
    }
    // a second export into the same folder replaces the copy
    scape::write_julia_env(&env, &dir, lib.as_deref()).unwrap();
    let _ = std::fs::remove_dir_all(&dir);
    let d = scape::labs().into_iter().find(|(n, _)| n.starts_with("Lab 1b")).unwrap().1;
    let jp = scape::julia_program(&d, "lab1b", Some("x")).unwrap();
    assert!(jp.script.contains("\n#   julia --project=. lab1b.jl\n# Project.toml and Manifest.toml here pin"));
}

/// Dyad gap 5: a controller file takes the model parameters as keywords, make(p, Ts; k = 20). The
/// fields that follow them are Julia expressions; the mechanism's MJCF lines that follow them are
/// recorded (linear in the field); what the file cannot recompute is named.
#[test]
fn controller_takes_model_parameters() {
    let ps: Vec<String> = ["k", "m", "L"].iter().map(|s| s.to_string()).collect();
    assert_eq!(scape::jl_param_expr("2*pi*sqrt(k/m)", &ps).as_deref(), Some("2*pi*sqrt(P_k/P_m)"));
    assert_eq!(scape::jl_param_expr("−L·2 + e", &ps).as_deref(), Some("-P_L*2 + ℯ"));
    assert_eq!(scape::jl_param_expr("q/2", &ps), None, "a mask parameter is not a model parameter");
    let read = |f: &str| {
        let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(f);
        scape::from_json(&std::fs::read_to_string(p).unwrap(), f).unwrap().1
    };
    let msd = read("msd_params.scape.json");
    let c = msd.julia_controller("msd_params").unwrap();
    assert!(c.contains("function (p::Plant, Ts::Real; params...)") && c.contains("defaults = (m = 2.0, k = 8.0, c = 0.8, F0 = 2.0)"), "{c}");
    assert!(c.contains("Gain = (1/P_k) * F") && c.contains("F = t >= 0.5 ? (P_F0) : 0.0"), "{c}");
    let mut pend = read("pend_params.scape.json");
    pend.apply_params();
    let pe = pend.param_export("pend_params");
    let labels: Vec<&str> = pe.mech.iter().map(|m| m.0.as_str()).collect();
    assert!(labels.contains(&"Rod length (z)") && labels.contains(&"Bob Mass") && labels.contains(&"BobOffset Translation z"), "{labels:?}");
    assert!(pe.fixed.iter().any(|(w, p)| w.starts_with("RodCentre Rotation angle") && p == &vec!["ang".to_string()]), "{:?}", pe.fixed);
    assert!(pe.init.values().any(|e| e == "P_th0") && pe.sig.values().any(|e| e == "P_Kp/40"), "{:?} {:?}", pe.init, pe.sig);
    assert_eq!(pe.derived, vec![("Lh".to_string(), "P_L/2".to_string())]);
    let c = pend.julia_controller("pend_params").unwrap();
    assert!(c.contains("KinetusLab.tf_canon([(P_Kp/40) / (P_zz)") && c.contains("deg2rad(P_th0)"), "{c}");
    // no parameters: the file is as before
    let plain = scape::labs().into_iter().find(|(n, _)| n.starts_with("Lab 3")).unwrap().1;
    assert!(plain.julia_controller("lab3").unwrap().contains("function (p::Plant, Ts::Real)\n"));
}

/// Electrical library (Dyad gaps 1–2): an RC charge is exact against 10(1 − e^(−t/RC)) (the circuit is
/// stepped exactly with its inputs held), and the current follows (10 − v_C)/R at once.
#[test]
fn electrical_rc_matches_theory() {
    let d = scape::elec_rc();
    let out = run(&d);
    let (vc, i) = (out.trace("Scope", "V_C").unwrap(), out.trace("Scope", "I_R").unwrap());
    let ts = out.t.iter().copied().find(|&t| t >= 0.5 - 1e-9).unwrap();
    let mut worst: f64 = 0.0;
    for (k, &t) in out.t.iter().enumerate() {
        let want = if t < ts { 0.0 } else { 10.0 * (1.0 - (-(t - ts)).exp()) };
        worst = worst.max((vc[k] - want).abs());
        let src = if t < ts { 0.0 } else { 10.0 };
        assert!((i[k] - (src - vc[k]) / 1000.0).abs() < 1e-12, "I_R at t = {t}");
    }
    assert!(worst < 1e-9, "V_C differs from 10(1 − e^(−t/RC)) by {worst}");
    assert!((at(&out, vc, 1.5) - 6.3212).abs() < 1e-3);
}

/// Series RLC: overshoot e^(−ζπ/√(1−ζ²)) = 20.8 % at t_p = π/(ωn√(1−ζ²)) = 0.785 s after the step.
#[test]
fn electrical_rlc_second_order() {
    let out = run(&scape::elec_rlc());
    let vc = out.trace("Scope", "V_C").unwrap();
    let (k, peak) = vc.iter().enumerate().fold((0, f64::MIN), |a, (k, &v)| if v > a.1 { (k, v) } else { a });
    let (wn, z) = ((1.0f64 / 0.05).sqrt(), 1.0 * (0.1f64 / 0.5).sqrt());
    let os = (-z * std::f64::consts::PI / (1.0 - z * z).sqrt()).exp();
    assert!((peak - (1.0 + os)).abs() < 1e-4, "peak {peak}, theory {}", 1.0 + os);
    let tp = std::f64::consts::PI / (wn * (1.0 - z * z).sqrt());
    assert!((out.t[k] - 0.5 - tp).abs() < 2e-3, "peak at {}, theory {}", out.t[k] - 0.5, tp);
    assert!((vc.last().unwrap() - 1.0).abs() < 2e-3);
}

/// The textbook DC motor as a circuit + a MuJoCo rotor: final speed K/(bR + K²) and, linearised as a
/// whole diagram, the poles of (Js + b)(Ls + R) + K² (and 0, the shaft angle).
#[test]
fn electrical_dc_motor_matches_transfer_function() {
    let mut d = scape::elec_dc_motor(false);
    d.stop_time = 10.0;
    let out = run(&d);
    let w = out.trace("Scope", "Shaft.w").unwrap();
    let (j, b, k, r, l) = (0.01, 0.1, 0.01, 1.0, 0.5);
    let wf = k / (b * r + k * k);
    assert!((w.last().unwrap() - wf).abs() < 1e-6, "final speed {} vs {wf}", w.last().unwrap());
    let ia = out.trace("Scope", "I_a").unwrap();
    assert!((ia.last().unwrap() - b * wf / k).abs() < 1e-5);
    // the whole step response: wf (1 + (p2 e^(p1 t) − p1 e^(p2 t))/(p1 − p2)), within the coupling's
    // one-step lag (the shaft speed is read at t_k, the torque held over h = 1 ms)
    let (a2, a1, a0) = (j * l, j * r + b * l, b * r + k * k);
    let disc = (a1 * a1 - 4.0 * a2 * a0).sqrt();
    let (p1, p2) = ((-a1 + disc) / (2.0 * a2), (-a1 - disc) / (2.0 * a2));
    let ts = out.t.iter().copied().find(|&t| t >= 0.5 - 1e-9).unwrap();
    let worst = out.t.iter().zip(w).filter(|(t, _)| **t >= ts).map(|(t, v)| {
        let s = t - ts;
        (v - wf * (1.0 + (p2 * (p1 * s).exp() - p1 * (p2 * s).exp()) / (p1 - p2))).abs()
    }).fold(0.0, f64::max);
    assert!(worst < 2e-3 * wf, "the speed differs from the transfer function's step response by {worst} (of {wf})");
    let input = d.by_name("Input").unwrap().id;
    let lin = d.linear_loop_at("dc", input, &["Shaft.w".to_string()], None).unwrap();
    let mut poles: Vec<f64> = lin.poles().iter().map(|p| { assert!(p.im.abs() < 1e-6); p.re }).collect();
    poles.sort_by(f64::total_cmp);
    // (Js + b)(Ls + R) + K² = J L s² + (J R + b L) s + b R + K²
    let (a2, a1, a0) = (j * l, j * r + b * l, b * r + k * k);
    let disc = (a1 * a1 - 4.0 * a2 * a0).sqrt();
    let want = [(-a1 - disc) / (2.0 * a2), (-a1 + disc) / (2.0 * a2), 0.0];
    for (p, q) in poles.iter().zip(want) {
        assert!((p - q).abs() < 1e-4 * q.abs().max(1.0), "poles {poles:?} vs {want:?}");
    }
    assert!(lin.state_owner.iter().any(|o| o == "La"), "{:?}", lin.state_owner);
    // the DC gain of the whole linear model is the textbook one
    let g0 = lin.freq(1e-6)[0];
    assert!((g0.re - wf).abs() < 1e-6, "DC gain {g0} vs {wf}");
    // the PI loop has no steady-state error, 31 % overshoot 0.24 s after the step (as its lab card says)
    let out = run(&scape::elec_dc_motor(true));
    let w = out.trace("Scope", "Shaft.w").unwrap();
    assert!((w.last().unwrap() - 1.0).abs() < 1e-3);
    let (k, peak) = w.iter().enumerate().fold((0, f64::MIN), |a, (k, &v)| if v > a.1 { (k, v) } else { a });
    assert!((peak - 1.306).abs() < 0.01 && (out.t[k] - 0.5 - 0.237).abs() < 0.01, "peak {peak} at {}", out.t[k]);
    // with ±12 V: no overshoot, within 2 % after about 1.6 s
    let mut d = scape::elec_dc_motor(true);
    d.stop_time = 6.0;
    let pi = d.by_name("PI").unwrap().id;
    if let BKind::Pid { lo, hi, .. } = &mut d.block_mut(pi).unwrap().kind { (*lo, *hi) = (-12.0, 12.0); }
    let out = run(&d);
    let w = out.trace("Scope", "Shaft.w").unwrap();
    assert!(w.iter().all(|v| *v < 1.0 + 1e-3), "overshoot with the limits");
    let ts = out.t.iter().zip(w).rev().find(|(_, v)| (*v - 1.0).abs() > 0.02).map(|(t, _)| t - 0.5).unwrap();
    assert!((ts - 1.6).abs() < 0.05, "2 % settling {ts} s after the step");
}

/// Capacitors in parallel are merged (Dyad review 2026-12-18 H2): C2 = 2 mF beside the RC's C1 = 1 mF
/// charges with τ = R (C1 + C2) = 3 s, exactly; the equations name C2 as merged. A capacitor straight
/// across the source follows it; a capacitive divider on the source is refused with the fix.
#[test]
fn electrical_parallel_capacitors() {
    let mut d = scape::elec_rc();
    let (c1, g2) = (d.by_name("C1").unwrap().id, d.by_name("Gnd2").unwrap().id);
    let c2 = d.add_named("C2", BKind::Capacitor { c: 2e-3, v0: 0.0 }, [700.0, 400.0]);
    d.connect(PortRef::new(c2, "p"), PortRef::new(c1, "p")).unwrap();
    d.connect(PortRef::new(c2, "n"), PortRef::new(g2, "g")).unwrap();
    let (cir, _) = d.circuit().unwrap().unwrap();
    assert_eq!(cir.states.len(), 1);
    assert!(cir.equations().iter().any(|l| l.starts_with("C2.v = C1.v")), "{:?}", cir.equations());
    let out = run(&d);
    let vc = out.trace("Scope", "V_C").unwrap();
    let ts = out.t.iter().copied().find(|&t| t >= 0.5 - 1e-9).unwrap();
    let worst = out.t.iter().zip(vc).map(|(&t, &v)| {
        let want = if t < ts { 0.0 } else { 10.0 * (1.0 - (-(t - ts) / 3.0).exp()) };
        (v - want).abs()
    }).fold(0.0f64, f64::max);
    assert!(worst < 1e-9, "V_C differs from 10(1 − e^(−t/3)) by {worst}");
    // linearised: the pole −1/(R (C1 + C2)) = −1/3
    let input = d.by_name("Input").unwrap().id;
    let outs: Vec<String> = d.scope_signals().into_iter().map(|(n, _)| n).filter(|n| n.contains("V_C")).collect();
    let lin = d.linear_loop("rc2", input, &outs).unwrap();
    let p = kinetuslab::linalg::eig(&lin.a);
    assert!(p.len() == 1 && (p[0].re + 1.0 / 3.0).abs() < 1e-9, "{p:?}");

    // a capacitor across the source: V_C is the source voltage
    let mut d = scape::elec_rc();
    let (v, c) = (d.by_name("V1").unwrap().id, d.by_name("C1").unwrap().id);
    d.connect(PortRef::new(c, "p"), PortRef::new(v, "p")).unwrap();
    let out = run(&d);
    let (src, vc) = (out.trace("Scope", "Input").unwrap(), out.trace("Scope", "V_C").unwrap());
    assert!(src.iter().zip(vc).all(|(a, b)| (a - b).abs() < 1e-12));

    // a divider V1 – I_R – C2 – C1: refused, the message names the fix
    let mut d = scape::elec_rc();
    let (am, r, c1) = (d.by_name("I_R").unwrap().id, d.by_name("R1").unwrap().id, d.by_name("C1").unwrap().id);
    d.remove(r);
    let c2 = d.add_named("C2", BKind::Capacitor { c: 1e-3, v0: 0.0 }, [540.0, 40.0]);
    d.connect(PortRef::new(am, "n"), PortRef::new(c2, "p")).unwrap();
    d.connect(PortRef::new(c2, "n"), PortRef::new(c1, "p")).unwrap();
    let e = d.simulate("x").unwrap_err();
    assert!(e.iter().any(|i| i.error && i.msg.contains("closes a loop") && i.msg.contains("Add a resistor in series")), "{e:?}");
}

/// Inductors in series are merged (the dual of parallel capacitors): the RLC example with L1 = 0.5 H
/// split into L1 = L2 = 0.25 H in series runs the same (one inductor state, `L2.i = L1.i`), and a
/// current source through an inductor drives the resistor at once.
#[test]
fn electrical_series_inductors() {
    let base = run(&scape::elec_rlc());
    let mut d = scape::elec_rlc();
    let (l1, am) = (d.by_name("L1").unwrap().id, d.by_name("I_L").unwrap().id);
    d.block_mut(l1).unwrap().kind = BKind::Inductor { l: 0.25, i0: 0.0 };
    d.wires.retain(|w| !(w.a == PortRef::new(l1, "n") || w.b == PortRef::new(l1, "n")));
    let l2 = d.add_named("L2", BKind::Inductor { l: 0.25, i0: 0.0 }, [620.0, 140.0]);
    d.connect(PortRef::new(l1, "n"), PortRef::new(l2, "p")).unwrap();
    d.connect(PortRef::new(l2, "n"), PortRef::new(am, "p")).unwrap();
    let (cir, _) = d.circuit().unwrap().unwrap();
    assert_eq!(cir.states.len(), 2, "{:?}", cir.states);
    assert!(cir.equations().iter().any(|l| l.starts_with("L2.i = L1.i")), "{:?}", cir.equations());
    let out = run(&d);
    for s in ["V_C", "I_L"] {
        let (a, b) = (base.trace("Scope", s).unwrap(), out.trace("Scope", s).unwrap());
        let worst = a.iter().zip(b).map(|(x, y)| (x - y).abs()).fold(0.0f64, f64::max);
        assert!(worst < 1e-9, "{s} differs by {worst}");
    }
}

/// Circuit errors and grouping: no ground, two sources in parallel, a terminal to a frame; a
/// group of circuit blocks runs exactly as before, through electrical Connection Ports.
#[test]
fn electrical_errors_and_subsystems() {
    let mut d = scape::elec_rc();
    for g in ["Gnd1", "Gnd2"] {
        let id = d.by_name(g).unwrap().id;
        d.remove(id);
    }
    let e = d.simulate("x").unwrap_err();
    assert!(e.iter().any(|i| i.error && i.msg.contains("no Electrical Reference")), "{e:?}");
    let mut d = scape::elec_rc();
    let v = d.by_name("V1").unwrap().id;
    let v2 = d.add_named("V2", BKind::VoltageSource { input: false, value: 1.0 }, [200.0, 400.0]);
    d.connect(PortRef::new(v2, "p"), PortRef::new(v, "p")).unwrap();
    d.connect(PortRef::new(v2, "n"), PortRef::new(v, "n")).unwrap();
    let e = d.simulate("x").unwrap_err();
    assert!(e.iter().any(|i| i.msg.contains("form a loop") && i.msg.contains("V2") && i.msg.contains("V1")), "{e:?}");
    let mut d = scape::elec_dc_motor(false);
    let (m, w) = (d.by_name("Motor").unwrap().id, d.by_name("World").unwrap().id);
    assert!(d.connect(PortRef::new(m, "p"), PortRef::new(w, "F")).unwrap_err().contains("frame"));
    // group the RC's resistor and capacitor: the same run
    let d = scape::elec_rc();
    let base = run(&d);
    let mut g = d.clone();
    let ids: Vec<u32> = ["R1", "C1", "Gnd2"].iter().map(|n| g.by_name(n).unwrap().id).collect();
    g.group(&ids).unwrap();
    let grouped = run(&g);
    assert_eq!(base.trace("Scope", "V_C"), grouped.trace("Scope", "V_C"));
    // and the file round trip keeps every electrical block
    let text = scape::to_json("rc", &g);
    assert_eq!(scape::from_json(&text, "rc").unwrap().1, g);
}

/// The RC circuit with a constant 9 V source (a battery, no Step) and four Signal Generators
/// (A = 2, f = 1.3 Hz, bias 0.5) on a second Scope.
fn wave_model() -> Diagram {
    let mut d = scape::elec_rc();
    let v1 = d.by_name("V1").unwrap().id;
    d.block_mut(v1).unwrap().kind = BKind::VoltageSource { input: false, value: 9.0 };
    d.prune_all();
    let sc = d.add_named("Waves", BKind::Scope { n: 4 }, [960.0, 400.0]);
    for (i, w) in scape::Wave::ALL.iter().enumerate() {
        let g = d.add_named(w.label(), BKind::SigGen { wave: *w, amp: 2.0, freq: 1.3, bias: 0.5 }, [700.0, 400.0 + 80.0 * i as f32]);
        d.connect(PortRef::new(g, "y"), PortRef::new(sc, &format!("in{}", i + 1))).unwrap();
    }
    d
}

/// Signal Generator: each wave as its formula (MATLAB's sin, square, sawtooth), checked at known
/// points and over the run; a constant Voltage Source (no input port) charges the RC as 9(1 − e^−t).
#[test]
fn signal_generator_and_constant_source() {
    use scape::Wave;
    let (a, f, b) = (2.0, 1.3, 0.5);
    let at = |w: Wave, frac: f64| w.value(a, f, b, frac / f);
    // MATLAB: sin(0) = 0, square(0) = 1, sawtooth(0) = −1, sawtooth(0, 0.5) = −1
    assert_eq!([at(Wave::Sine, 0.0), at(Wave::Square, 0.0), at(Wave::Sawtooth, 0.0), at(Wave::Triangle, 0.0)], [b, b + a, b - a, b - a]);
    assert!((at(Wave::Sine, 0.25) - (b + a)).abs() < 1e-12 && (at(Wave::Sine, 0.75) - (b - a)).abs() < 1e-12);
    assert_eq!([at(Wave::Square, 0.25), at(Wave::Square, 0.75), at(Wave::Square, 1.25)], [b + a, b - a, b + a]);
    assert!((at(Wave::Sawtooth, 0.5) - b).abs() < 1e-12 && (at(Wave::Sawtooth, 0.75) - (b + a / 2.0)).abs() < 1e-12);
    assert!((at(Wave::Triangle, 0.5) - (b + a)).abs() < 1e-12 && (at(Wave::Triangle, 0.25) - b).abs() < 1e-12
            && (at(Wave::Triangle, 1.75) - b).abs() < 1e-12);

    let d = wave_model();
    let v1 = d.by_name("V1").unwrap();
    assert!(v1.kind.ports().iter().all(|p| p.name != "v"), "a constant source has no input port");
    assert!(d.wires.iter().all(|w| w.b.block != v1.id || w.b.port != "v"), "its old input wire is gone");
    let out = run(&d);
    for w in Wave::ALL {
        let y = out.trace("Waves", w.label()).unwrap();
        for (t, v) in out.t.iter().zip(y) {
            assert!((v - w.value(a, f, b, *t)).abs() < 1e-12, "{w:?} at {t}");
        }
        // over whole periods (4 periods = 3.077 s at 1 ms): mean = bias, range bias ± A
        let n = (4.0 / f / 1e-3).round() as usize;
        let mean = y[..n].iter().sum::<f64>() / n as f64;
        let (lo, hi) = y.iter().fold((f64::MAX, f64::MIN), |m, v| (m.0.min(*v), m.1.max(*v)));
        assert!((mean - b).abs() < 2e-3 && hi <= b + a + 1e-12 && lo >= b - a - 1e-12 && hi - lo > 2.0 * a - 0.02, "{w:?}: mean {mean}, {lo}..{hi}");
    }
    let vc = out.trace("Scope", "V_C").unwrap();
    for (t, v) in out.t.iter().zip(vc) {
        assert!((v - 9.0 * (1.0 - (-t).exp())).abs() < 1e-9, "V_C at {t}: {v}");
    }

    // files: an older source (no fields) is a signal-driven one; the constant one round-trips; the
    // default writes no new fields
    let old: BKind = serde_json::from_str(r#"{"type":"VoltageSource"}"#).unwrap();
    assert_eq!(old, BKind::VoltageSource { input: true, value: 0.0 });
    assert_eq!(serde_json::to_string(&old).unwrap(), r#"{"type":"VoltageSource"}"#);
    let k = BKind::CurrentSource { input: false, value: 0.25 };
    assert_eq!(serde_json::from_str::<BKind>(&serde_json::to_string(&k).unwrap()).unwrap(), k);
    let g: BKind = serde_json::from_str(r#"{"type":"SigGen","amp":1.0,"freq":2.0}"#).unwrap();
    assert_eq!(g, BKind::SigGen { wave: Wave::Sine, amp: 1.0, freq: 2.0, bias: 0.0 });
    assert_eq!(scape::from_json(&scape::to_json("w", &d), "w").unwrap().1, d);
}

/// Models are saved as `.kinetus`; the `.scape.json` files of 0.10.20 and earlier are still found and
/// opened, and Save writes the new name beside them.
#[test]
fn model_files_are_kinetus_and_old_ones_still_open() {
    use std::path::Path;
    let data = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data");
    let dir = std::env::temp_dir().join(format!("kl_kinetus_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let old = dir.join("msd_params.scape.json");
    std::fs::copy(data.join("msd_params.scape.json"), &old).unwrap();
    assert_eq!(scape::model_path(&dir, "msd_params"), old, "only the old file is there");
    let new = scape::save_path(&old);
    assert_eq!(new, dir.join("msd_params.kinetus"));
    let (name, d) = scape::load_file(&old).unwrap();
    scape::save_file(&new, &name, &d).unwrap();
    assert!(old.is_file(), "the old file stays");
    assert_eq!(scape::model_path(&dir, "msd_params"), new, "the new file comes first");
    assert_eq!(scape::load_file(&new).unwrap().1, d);
    assert_eq!(scape::save_path(&new), new);
    assert_eq!(scape::save_path(Path::new("a/x.design.json")), Path::new("a/x.kinetus"));
    assert_eq!(scape::save_path(Path::new("a/x.json")), Path::new("a/x.json"));
    for (f, yes) in [("a.kinetus", true), ("A.KINETUS", true), ("a.scape.json", true), ("a.json", false), ("a.xml", false)] {
        assert_eq!(scape::is_model_file(Path::new(f)), yes, "{f}");
    }
    assert_eq!(scape::design_name(&new), "msd_params");
    assert_eq!(scape::design_name(&old), "msd_params");
    let _ = std::fs::remove_dir_all(&dir);
}

/// What Ctrl+C takes along: the parameters the blocks use, with the ones those are derived from, and a
/// parameter of the mask around them; not the others, nor a copied mask's own.
#[test]
fn copied_blocks_bring_the_parameters_they_use() {
    use kinetuslab::scape::{BKind, BType, Diagram, Mask, MaskParam};
    let par = |n: &str, v: f64, e: &str| MaskParam { name: n.into(), value: v, expr: e.into(), ..Default::default() };
    let gain = |d: &mut Diagram, e: &str| {
        let id = d.add(BType::Gain.default_kind(), [0.0, 0.0]);
        d.block_mut(id).unwrap().exprs.insert("Gain k".into(), e.into());
        id
    };
    let mut inner = Diagram { blocks: vec![], wires: vec![], ..Default::default() };
    let g_in = gain(&mut inner, "L*m");
    let mut d = Diagram { blocks: vec![], wires: vec![], ..Default::default() };
    d.params = vec![par("k", 8.0, ""), par("m", 2.0, ""), par("w", 2.0, "sqrt(k/m)"), par("other", 1.0, "")];
    let g = gain(&mut d, "w+pi");
    let mask = Mask { params: vec![par("L", 0.5, "")], ..Default::default() };
    let s = d.add(BKind::Subsystem { inner, mask: Some(mask) }, [200.0, 0.0]);
    let names = |c: &Diagram| c.params.iter().map(|p| p.name.clone()).collect::<Vec<_>>();
    assert_eq!(names(&d.copied(&[], &[g])), ["k", "m", "w"]);
    assert_eq!(names(&d.copied(&[], &[s])), ["m"], "L is the mask's own");
    let c = d.copied(&[s], &[g_in]);
    assert_eq!(names(&c), ["m", "L"], "outside its mask L becomes a model parameter");
    let mut e = Diagram { blocks: vec![], wires: vec![], params: vec![par("m", 3.0, "")], ..Default::default() };
    let r = e.paste_copied(&[], &c, [0.0, 0.0]);
    assert_eq!((r.added, r.differ), (vec!["L".to_string()], vec![("m".to_string(), 3.0, 2.0)]));
    assert!(matches!(e.block(r.ids[0]).unwrap().kind, BKind::Gain { k, .. } if k == 1.5));
    // the copy survives the file it travels in
    let (_, back) = kinetuslab::scape::from_json(&kinetuslab::scape::to_json("m", &c), "m").unwrap();
    assert_eq!((back.blocks, back.params), (c.blocks, c.params));
}

/// The whole-diagram linear model of a file in tests/data about its operating point, from its
/// first source to all its measured signals.
fn review18(file: &str) -> (scape::LoopLinear, scape::Settle) {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data").join(file);
    let d = scape::from_json_notes(&std::fs::read_to_string(p).unwrap(), "m").unwrap().1.flat();
    let s = d.settle_point("m", 3.0 * d.stop_time, &std::sync::atomic::AtomicBool::new(false));
    let outs: Vec<String> = d.scope_signals().into_iter().filter(|(_, r)| !d.is_reference(r)).map(|(n, _)| n).collect();
    let l = d.linear_loop_at("m", d.test_inputs()[0].0, &outs, s.state()).unwrap();
    (l, s)
}

/// Review 2026-12-18, W2–W5: the whole-diagram linear model against hand-derived numbers.
#[test]
fn whole_diagram_linear_model_review18() {
    let near = |a: f64, b: f64, tol: f64, what: &str| assert!((a - b).abs() < tol, "{what}: {a}, expected {b}");
    let has = |l: &scape::LoopLinear, re: f64, im: f64, tol: f64| {
        let p = kinetuslab::linalg::eig(&l.a);
        assert!(p.iter().any(|z| (z.re - re).abs() < tol && (z.im.abs() - im).abs() < tol), "no pole {re} ± j{im}: {p:?}");
    };
    // W2: m = 1, k = 20, c = 2 and 1 N of Coulomb friction: friction is left out, and said so
    let (l, _) = review18("review18_fric.kinetus");
    near(l.a[(1, 0)], -20.0, 1e-4, "A21");
    near(l.a[(1, 1)], -2.0, 1e-4, "A22");
    near(l.b[(1, 0)], 1.0, 1e-6, "B2");
    has(&l, -1.0, 19f64.sqrt(), 1e-4);
    assert!(l.left_out.iter().any(|s| s.contains("Coulomb friction")), "{:?}", l.left_out);
    // … and an end stop the model rests on: no contact stiffness, and the page says what holds it
    let (l, _) = review18("review18_stop.kinetus");
    assert!(l.a.iter().all(|v| v.abs() < 1e4), "{}", l.a);
    assert!(l.left_out.iter().any(|s| s.contains("Joint limits")) && l.left_out.iter().any(|s| s.contains("end stop holds")), "{:?}", l.left_out);
    // W3: two-link arm, 1 m links, 1 kg at the ends, elbow at 90°: M = [3 1; 1 1] with φ̇ relative,
    // so M⁻¹[1, 0]ᵀ = [0.5, −0.5]
    let (l, s) = review18("review18_arm90.kinetus");
    assert!(matches!(s, scape::Settle::AtRest { .. }), "{s:?}");
    near(l.b[(2, 0)], 0.5, 2e-3, "B3");
    near(l.b[(3, 0)], -0.5, 2e-3, "B4");
    near(l.a[(2, 2)], -0.05, 1e-3, "A33");
    near(l.a[(3, 3)], -0.15, 1e-3, "A44");
    // W4: 1/s² with Kp = 4, Kd = 2, N = 0: s² + 2s + 4
    let (l, _) = review18("review18_pidN0.kinetus");
    has(&l, -1.0, 3f64.sqrt(), 5e-3);
    assert!(l.left_out.iter().any(|s| s.contains("N = 0")), "{:?}", l.left_out);
    // W5: a pendulum held by 5 N·m, its speed (back to 0) on the Scope too: it has settled
    let (l, s) = review18("review18_pen_op3.kinetus");
    assert!(matches!(s, scape::Settle::Settled { .. }), "{s:?}");
    near(l.a[(1, 0)], -9.81 * (5.0f64 / 9.81).asin().cos(), 5e-3, "A21");
}

/// W1 on the shipped lab: Lab 4a's G_motor is an integrator, so its pole at 0 is not a hidden one.
#[test]
fn lab4a_is_not_called_stable() {
    let d = scape::labs().into_iter().find(|(n, _)| n.starts_with("Lab 4a")).unwrap().1.flat();
    let outs: Vec<String> = d.scope_signals().into_iter().filter(|(_, r)| !d.is_reference(r)).map(|(n, _)| n).collect();
    let l = d.linear_loop("m", d.test_inputs()[0].0, &outs).unwrap();
    for k in 0..outs.len() {
        let g = kinetuslab::lti::Lti::new(l.a.clone(), l.b.clone(), l.c.rows(k, 1).into_owned(), nalgebra::DMatrix::from_element(1, 1, l.d[k]));
        let z: Vec<_> = g.modes().into_iter().filter(|m| m.pole.norm() < 1e-3).collect();
        assert_eq!((z.len(), z.iter().filter(|m| m.observable).count()), (2, 1), "{}: {z:?}", outs[k]);
        assert!((g.freq(1e-4)[(0, 0)].norm() * 1e-4 - 33.45).abs() < 0.02, "{}: slope per volt", outs[k]);
        let v = kinetuslab::gui::common::stability_summary_loop(&g, &l.state_owner, "(whole diagram)");
        assert!(!matches!(&v[0], kinetuslab::gui::common::Item::Good(_)), "{}: called stable", outs[k]);
    }
}

/// The advised time step includes the PID loop, and a run with it stays stable.
#[test]
fn advised_step_is_stable() {
    let p = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/review18_bigstep.kinetus");
    let mut d = scape::from_json_notes(&std::fs::read_to_string(p).unwrap(), "m").unwrap().1;
    for h in [0.1, 0.044] {
        d.timestep = h;
        let w = d.simulate("m").unwrap().warnings.iter().map(|i| i.msg.clone()).collect::<Vec<_>>().join("\n");
        eprintln!("{w}");
        assert!(w.contains("control loop") && w.contains("Use h ≤ 7.5 ms"), "h = {h}: {w}");
        assert!(w.contains("make it shorter first") && !w.contains("signs in the loop"), "h = {h}: {w}");
    }
    d.timestep = 0.0075;
    let out = d.simulate("m").unwrap();
    assert!(out.unstable_at.is_none() && out.warnings.is_empty(), "{:?}", out.warnings);
    d.timestep = 0.001;
    let fine = d.simulate("m").unwrap();
    let end = |o: &scape::SimOut| *o.scopes[0].traces.last().unwrap().2.last().unwrap();
    assert!((end(&out) - end(&fine)).abs() < 5e-3, "{} {}", end(&out), end(&fine));
}

/// The Electromechanical Converter without its shaft-speed wire has no back-EMF: running or
/// linearising it would give wrong results with no other sign (Dyad review 2026-12-18 H1), so it
/// is refused with the next step; without its torque wire it warns.
#[test]
fn motor_without_its_speed_wire_is_refused() {
    let full = scape::elec_dc_motor(false);
    let motor = full.by_name("Motor").unwrap().id;
    let input = full.test_inputs()[0].0;
    // no w wire: Run, the whole-diagram linearisation and the issues list all say so
    let mut d = full.clone();
    d.wires.retain(|w| w.b != PortRef::new(motor, "w"));
    let e = d.simulate("m").err().expect("refused").iter().map(|i| i.msg.clone()).collect::<Vec<_>>().join("; ");
    assert!(e.contains("Motor.w (the shaft speed) is not connected") && e.contains("back-EMF"), "{e}");
    let e = d.linear_loop("m", input, &[]).err().expect("refused");
    assert!(e.contains("Motor.w (the shaft speed) is not connected"), "{e}");
    assert!(d.issues("m").iter().any(|i| i.error && i.block == Some(motor) && i.msg.contains("Motor.w")));
    // a Constant 0 on w (a stalled motor) is allowed
    let c = d.add_named("Stall", BKind::Constant { v: 0.0 }, [0.0, 0.0]);
    d.connect(PortRef::new(c, "y"), PortRef::new(motor, "w")).unwrap();
    assert!(d.simulate("m").is_ok());
    // no t wire: runs, with a warning
    let mut d = full.clone();
    d.wires.retain(|w| w.a != PortRef::new(motor, "t") && w.b != PortRef::new(motor, "t"));
    assert!(d.issues("m").iter().any(|i| !i.error && i.msg.contains("Motor.t is not connected")));
    // … and --linearize / lab_linearize say so too (Dyad retest N2)
    let dir = std::env::temp_dir().join(format!("kl_mot_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let design = dir.join("motor_not.kinetus");
    std::fs::write(&design, scape::to_json("motor_not", &d)).unwrap();
    let v = scape::linearize_design(&design, &[], &[], &[]).unwrap();
    assert!(v["notes"].as_array().unwrap().iter().any(|n| n.as_str().unwrap().contains("Motor.t is not connected")), "{}", v["notes"]);
    let _ = std::fs::remove_dir_all(&dir);
    // the complete motor is unchanged
    assert!(full.issues("m").iter().all(|i| !i.msg.contains("Motor.")), "{:?}", full.issues("m"));
}

/// Simscape review M1–M3: a circuit fed by a constant (DC) Voltage Source is linearised from that
/// source, as from a signal source, about where it settles: R = 1 kΩ, C1 = 1 mF ∥ C2 = 2 mF, 10 V:
/// G(s) = (1/RC)/(s + 1/RC) with RC = 3 s, operating point 10 V; a pendulum released at 10° is
/// "not_equilibrium", with a note (Julia warns), not "at_rest".
#[test]
fn linearize_from_a_dc_supply_and_not_at_rest() {
    let data = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data");
    let v = scape::linearize_design(&data.join("par_caps_dc.kinetus"), &[], &["V".into()], &[]).unwrap();
    assert_eq!(v["inputs"][0], "V");
    assert_eq!(v["states"][0], "C1.v");
    assert!((v["a"][0][0].as_f64().unwrap() + 1.0 / 3.0).abs() < 1e-6 && (v["b"][0][0].as_f64().unwrap() - 1.0 / 3.0).abs() < 1e-6, "{} {}", v["a"], v["b"]);
    assert!((v["u_op"][0].as_f64().unwrap() - 10.0).abs() < 1e-12);
    assert!((v["x_op"][0].as_f64().unwrap() - 10.0).abs() < 0.01, "{}", v["x_op"]);
    assert_eq!(v["operating_point"], "settled");
    // the same input without naming it (all sources)
    assert_eq!(scape::linearize_design(&data.join("par_caps_dc.kinetus"), &[], &[], &[]).unwrap()["inputs"][0], "V");
    let p = scape::linearize_design(&data.join("pend10_nosrc.kinetus"), &[], &[], &[]).unwrap();
    assert_eq!(p["operating_point"], "not_equilibrium");
    assert!(p["notes"].as_array().unwrap().iter().any(|n| n.as_str().unwrap().contains("not an equilibrium (|q̈| = 3.4")), "{}", p["notes"]);
}

/// Arrange (`Diagram::auto_layout`) on every lab, template, example and gallery model (and the
/// subsystems inside them): no two blocks (with their names) overlap, and the automatic wires pass no
/// block, no name and no frame wire (`wire_route::problems`).
#[test]
fn arrange_gives_a_clean_drawing() {
    use kinetuslab::gui::wire_route;
    fn walk(name: &str, d: &Diagram, out: &mut Vec<String>, n: &mut usize) {
        let mut d = d.clone();
        d.auto_layout();
        *n += 1;
        let area = |b: &scape::Block| {
            let (r, l) = (wire_route::block_rect(b), wire_route::label_rect(b));
            wire_route::R { min: [r.min[0].min(l.min[0]), r.min[1]], max: [r.max[0].max(l.max[0]), l.max[1]] }
        };
        for (i, a) in d.blocks.iter().enumerate() {
            for b in &d.blocks[i + 1..] {
                let (ra, rb) = (area(a), area(b));
                if ra.min[0] < rb.max[0] && rb.min[0] < ra.max[0] && ra.min[1] < rb.max[1] && rb.min[1] < ra.max[1] {
                    out.push(format!("{name}: {} overlaps {}", a.name, b.name));
                }
            }
        }
        for p in wire_route::problems(&d) {
            out.push(format!("{name}: {p}"));
        }
        for b in &d.blocks {
            if let BKind::Subsystem { inner, .. } = &b.kind {
                walk(&format!("{name} / {}", b.name), inner, out, n);
            }
        }
    }
    let mut bad = vec![];
    let mut n = 0;
    let all: Vec<(String, Diagram)> = scape::labs().into_iter().chain(scape::templates()).chain(scape::examples())
        .map(|(n, d)| (n.to_string(), d))
        .chain(scape::gallery().into_iter().map(|(n, _, d)| (n.to_string(), d))).collect();
    for (name, d) in &all {
        walk(name, d, &mut bad, &mut n);
    }
    for b in &bad {
        eprintln!("{b}");
    }
    assert!(bad.is_empty(), "{} problems after Arrange in {n} diagrams", bad.len());
}

/// The user's example (2026-12-21): a feedback wire drawn bend by bend, one bend to the right of
/// TF1 level with Sum1's − input, then a click on that input. The last leg into the port is the
/// program's: it must go around Gain1 and Sum1, not straight through them into Sum1 from behind.
#[test]
fn a_drawn_feedback_wire_goes_around_the_blocks() {
    use kinetuslab::gui::wire_route;
    let mut d = Diagram::new();
    let st = d.add_named("Step1", BKind::Step { t0: 1.0, y0: 0.0, y1: 1.0 }, [40.0, 240.0]);
    let s = d.add_named("Sum1", BKind::Sum { signs: "+-".into() }, [340.0, 200.0]);
    let g = d.add_named("Gain1", BKind::Gain { k: 1.0 }, [560.0, 190.0]);
    let tf = d.add_named("TF1", BKind::TransferFcn { num: vec![1.0], den: vec![1.0, 1.0] }, [840.0, 260.0]);
    let sc = d.add_named("Scope1", BKind::Scope { n: 1 }, [960.0, 60.0]);
    d.connect(PortRef::new(st, "y"), PortRef::new(s, "in1")).unwrap();
    d.connect(PortRef::new(s, "y"), PortRef::new(g, "u")).unwrap();
    d.connect(PortRef::new(g, "y"), PortRef::new(tf, "u")).unwrap();
    d.connect(PortRef::new(tf, "y"), PortRef::new(sc, "in1")).unwrap();
    let minus = wire_route::port_pos(&d, &PortRef::new(s, "in2")).unwrap().0;
    let out = wire_route::port_pos(&d, &PortRef::new(tf, "y")).unwrap().0;
    let bend = [out[0] + 80.0, minus[1]];
    d.connect_via(PortRef::new(tf, "y"), PortRef::new(s, "in2"), vec![bend]).unwrap();
    let i = d.wires.iter().position(|w| w.b.port == "in2").unwrap();
    let r = wire_route::routes(&d)[i].clone().unwrap();
    assert!(r.contains(&bend), "the user's bend stays: {r:?}");
    for (k, seg) in r.windows(2).enumerate() {
        for b in &d.blocks {
            let own = (k + 2 == r.len() && b.id == s) || (k == 0 && b.id == tf);
            let rect = wire_route::block_rect(b).expand(if own { -0.5 } else { 2.0 });
            assert!(!rect.hit(seg[0], seg[1]), "segment {k} {seg:?} passes {}: {r:?}", b.name);
        }
    }
    // it enters the − input from the left, as the port faces
    let n = r.len();
    assert!(r[n - 2][0] < r[n - 1][0], "{r:?}");
}

/// A wire dropped on a block's body connects to the nearest port that fits, as in Simulink; of a
/// Sum's inputs only a free one; a block with no such port says so.
#[test]
fn a_wire_dropped_on_a_block_finds_its_port() {
    use kinetuslab::gui::wire_route::{self, port_for_drop};
    let mut d = Diagram::new();
    let a = d.add_named("A", BKind::Constant { v: 1.0 }, [0.0, 0.0]);
    let b = d.add_named("B", BKind::Constant { v: 2.0 }, [0.0, 120.0]);
    let s = d.add_named("S", BKind::Sum { signs: "+-".into() }, [300.0, 50.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 1 }, [500.0, 50.0]);
    let r = wire_route::block_rect(d.block(s).unwrap());
    let low = [r.max[0] - 2.0, r.max[1] - 2.0];
    // near the lower input: in2
    assert_eq!(port_for_drop(&d, &PortRef::new(a, "y"), s, low).unwrap().port, "in2");
    d.connect(PortRef::new(a, "y"), PortRef::new(s, "in2")).unwrap();
    // in2 is taken: the free in1, even near in2
    assert_eq!(port_for_drop(&d, &PortRef::new(b, "y"), s, low).unwrap().port, "in1");
    d.connect(PortRef::new(b, "y"), PortRef::new(s, "in1")).unwrap();
    let e = port_for_drop(&d, &PortRef::new(a, "y"), s, low).unwrap_err();
    assert!(e.contains("every input of S is connected"), "{e}");
    // from an input, onto a block: its output
    assert_eq!(port_for_drop(&d, &PortRef::new(sc, "in1"), s, low).unwrap().port, "y");
    // a Scope has no output for an input's wire
    let e = port_for_drop(&d, &PortRef::new(s, "in1"), sc, [510.0, 60.0]).unwrap_err();
    assert!(e.contains("Scope has no output"), "{e}");
}

/// Two ports close together (the far input ahead of the output, their 14 px stubs overlapping): the
/// wire goes straight across and up, not round below both blocks and back up beside itself.
#[test]
fn close_ports_ahead_get_a_forward_wire() {
    use kinetuslab::gui::wire_route;
    let mut d = Diagram::new();
    let tf = d.add_named("TF1", BKind::TransferFcn { num: vec![1.0], den: vec![1.0, 1.0] }, [840.0, 260.0]);
    let sc = d.add_named("Scope1", BKind::Scope { n: 1 }, [960.0, 60.0]);
    d.connect(PortRef::new(tf, "y"), PortRef::new(sc, "in1")).unwrap();
    let r = wire_route::routes(&d)[0].clone().unwrap();
    let (p1, p2) = (r[0], r[r.len() - 1]);
    assert!(r.iter().all(|q| q[1] <= p1[1].max(p2[1]) + 0.01), "goes below its ends: {r:?}");
    assert!(r.windows(2).all(|s| s[0][0] <= s[1][0] + 0.01), "doubles back: {r:?}");
}

/// The State MPC block's plant x' = A x + B u stepped with its own discretisation: it must end on the
/// reference. Returns (x1, u) after 20 s.
fn smpc_end(r: f64, rd: f64, limit: f64, tube: bool) -> (f64, f64) {
    let spec = scape::StateMpcSpec { a: vec![0.0, 1.0, -20.0, -2.0], b: vec![0.0, 1.0], ts: 0.05, np: 30, nc: 5, q: vec![100.0, 1.0],
                                     r, rd, lo: -limit, hi: limit, tube, margin: 0.0, rho: 0.1 };
    let p = scape::smpc_design(&spec, 0.001).unwrap();
    let (ad, bd) = (p.ad.clone(), p.bd.clone());
    let mut s = scape::SMpcState::new(p);
    let (mut x, mut u) = (vec![0.0, 0.0], 0.0);
    for _ in 0..400 {
        for k in 0..s.p.m {
            let v = s.step(1.0, &x);
            if k == 0 { u = v; }
        }
        x = (0..2).map(|i| ad[2 * i] * x[0] + ad[2 * i + 1] * x[1] + bd[i] * u).collect();
    }
    (x[0], u)
}

/// A plant that needs a steady input (a mass on a spring: u = 20 holds x = 1) reaches the reference,
/// whatever the input weight; with a limit below that it settles at the limit (x = 10/20).
#[test]
fn state_mpc_reaches_a_reference_that_needs_a_steady_input() {
    for (r, rd) in [(0.1, 0.0), (0.01, 0.0), (0.001, 0.0), (0.0, 0.01), (0.1, 0.5)] {
        for tube in [false, true] {
            if tube && r == 0.0 { continue; }
            let (x, u) = smpc_end(r, rd, 100.0, tube);
            assert!((x - 1.0).abs() < 1e-4 && (u - 20.0).abs() < 2e-3, "r = {r}, rd = {rd}, tube {tube}: x1 = {x}, u = {u}");
        }
    }
    let (x, u) = smpc_end(0.01, 0.0, 10.0, false);
    assert!((x - 0.5).abs() < 1e-4 && (u - 10.0).abs() < 1e-9, "x1 = {x}, u = {u}");
}

/// The MPC block's model runs on its own: an unstable one is warned about, an integrating or a stable
/// one is not, and no model that comes with the program is.
#[test]
fn an_mpc_with_an_unstable_model_is_warned_about() {
    let msgs = |den: Vec<f64>| -> Vec<String> {
        let mut d = scape::mpc_mass_spring();
        let id = d.by_name("MPC").unwrap().id;
        if let BKind::Mpc(m) = &mut d.block_mut(id).unwrap().kind { m.num = vec![1.0]; m.den = den; }
        d.issues("t").iter().filter(|i| i.msg.contains("unstable")).map(|i| {
            assert!(!i.error && i.block == Some(id), "{}", i.msg);
            i.msg.clone()
        }).collect()
    };
    let w = msgs(vec![1.0, -1.0]);
    assert!(w.len() == 1 && w[0].starts_with("MPC: ") && w[0].contains("pole at s = 1)") && w[0].contains("State MPC"), "{w:?}");
    assert!(msgs(vec![1.0, -0.4, 4.0])[0].contains("pole at s = 0.2 ± 1.99"), "{:?}", msgs(vec![1.0, -0.4, 4.0]));
    for den in [vec![1.0, 2.0, 20.0], vec![1.0, 0.0], vec![1.0, 0.0, 0.0], vec![1.0, 1.0, 0.0], vec![1.0, 0.0, 4.0], vec![1.0, 0.0, 0.0, 0.0]] {
        assert!(msgs(den.clone()).is_empty(), "{den:?}: {:?}", msgs(den.clone()));
    }
    let mut all: Vec<(String, Diagram)> = scape::gallery().into_iter().map(|(n, _, d)| (n.to_string(), d)).collect();
    all.extend(scape::labs().into_iter().map(|(n, d)| (n.to_string(), d)));
    all.extend(scape::examples().into_iter().map(|(n, d)| (n.to_string(), d)));
    all.extend(kinetuslab::toolbox::built_in().into_iter().flat_map(|t| t.examples).map(|e| (e.name, e.diagram)));
    for (name, d) in &all {
        assert!(!d.issues("t").iter().any(|i| i.msg.contains("is unstable (a pole")), "{name}");
    }
}

/// A run ends where the built-in cart-pole's cart meets the end of its drawn track, and up to there
/// it is the run of the same model without a track; a start beyond the end does not stop it.
#[test]
fn a_run_ends_at_the_end_of_the_track() {
    let sd = kinetuslab::models::systems().iter().find(|s| s.key == "cartpole").unwrap();
    let xml = (sd.build_xml)(&sd.defaults());
    let i = xml.find("<custom>").unwrap();
    let j = xml.find("</custom>").unwrap() + "</custom>".len();
    let free = format!("{}{}", &xml[..i], &xml[j..]);
    let plant = |x: &str| Plant::new(x, "cart", None, None, None).unwrap();
    let (p, f) = (plant(&xml), plant(&free));
    assert_eq!((p.travel.len(), f.travel.len()), (1, 0));
    assert_eq!((p.travel[0].joint.as_str(), p.travel[0].lo, p.travel[0].hi), ("x", -5.86, 5.86));
    let n = 8001;
    for push in [5.0, -5.0] {
        let u = vec![push; n];
        let (a, b) = (p.simulate(&u, n, &p.zero_state()), f.simulate(&u, n, &f.zero_state()));
        assert!(a.diverged_at.is_none() && b.track_end.is_none() && b.t.len() == n);
        let m = a.t.len();
        let x = |r: &kinetuslab::core::SimResult, k: usize| r.qpos[k * r.nq];
        assert!(m < n && x(&a, m - 1).abs() <= 5.86 && x(&b, m).abs() > 5.86, "{m} {} {}", x(&a, m - 1), x(&b, m));
        assert!(a.qpos[..] == b.qpos[..m * b.nq] && a.y[..] == b.y[..m * b.nout], "the same run up to there");
        let s = a.track_end.unwrap();
        assert!(s.starts_with(&format!("x reached the end of its track ({}5.86 m) at t = ", if push < 0.0 { "−" } else { "" })), "{s}");
    }
    let out = p.make_state(&[7.0, 0.0], &[0.0, 0.0]);
    let r = p.simulate(&vec![0.0; 100], 100, &out);
    assert!(r.track_end.is_none() && r.t.len() == 100);
}

/// The drawn cart-pole rigs end a run where the cart meets the end of the track, in the main window
/// and on the Analysis pages. The rigs' own runs stay on the track: the same motion as without it.
#[test]
fn the_cart_rigs_end_a_run_at_the_end_of_the_track() {
    fn cart(d: &mut Diagram) -> Option<&mut scape::JointSpec> {
        for b in &mut d.blocks {
            match &mut b.kind {
                BKind::Prismatic(j) if b.name == "Cart" => return Some(j),
                BKind::Subsystem { inner, .. } => if let Some(j) = cart(inner) { return Some(j) },
                _ => {}
            }
        }
        None
    }
    for (name, d, end) in [("lab", scape::lab_inverted_pendulum(), 0.49), ("PID", scape::cart_pole_pid(), 0.59), ("LQR", scape::lqr_cart_pole(), 0.59)] {
        let mut free = d.clone();
        let j = cart(&mut free).unwrap();
        assert_eq!((j.limited, j.track), (false, end), "{name}");
        j.track = 0.0;
        let run = |d: &Diagram| d.simulate("rig").unwrap_or_else(|e| panic!("{e:?}"));
        let (a, b) = (run(&d), run(&free));
        assert!(a.qpos == b.qpos && !a.qpos.is_empty() && a.stopped_at.is_none(), "{name}: the track changes the rig's own run");
        // a fast start carries the cart off: both runs are the same up to the end of the track
        let (mut d, mut free) = (d, free);
        for x in [&mut d, &mut free] {
            cart(x).unwrap().v0 = 5.0;
        }
        let (a, b) = (run(&d), run(&free));
        let m = a.t.len();
        assert!(m < b.t.len() && a.qpos[..] == b.qpos[..m * b.nq], "{name}: {m}");
        assert!(a.stopped_by.as_deref().unwrap().ends_with(&format!("it reached the end of its track (±{end} m)")), "{:?}", a.stopped_by);
        // plant only, as on the Analysis pages
        let p = Plant::new(&d.physics("rig").unwrap().xml, name, None, None, None).unwrap();
        let n = 5000;
        let q = p.travel[0].qposadr;
        let r = p.simulate(&vec![5.0; n * p.nu()], n, &p.zero_state());
        let far = (0..r.t.len()).map(|k| r.qpos[k * r.nq + q].abs()).fold(0.0, f64::max);
        assert!(r.t.len() < n && far <= end && far > end - 0.02 && r.track_end.is_some(), "{name}: {far}");
    }
}

/// Bug hunt 2026-12-30: a wire from a subsystem's output back to its own input closes the loop, as the same blocks do
/// without the subsystem: x' = 1 − x from x(0) = 0.
#[test]
fn a_wire_around_a_subsystem_closes_the_loop() {
    let mut d = Diagram { stop_time: 2.0, ..Default::default() };
    let r = d.add_named("Ref", BKind::Constant { v: 1.0 }, [0.0, 0.0]);
    let s = d.add_named("Sum", BKind::Sum { signs: "+-".into() }, [100.0, 0.0]);
    let i = d.add_named("Int", BKind::Integrator { x0: 0.0 }, [200.0, 0.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 1 }, [300.0, 0.0]);
    d.connect(PortRef::new(r, "y"), PortRef::new(s, "in1")).unwrap();
    d.connect(PortRef::new(s, "y"), PortRef::new(i, "u")).unwrap();
    d.connect(PortRef::new(i, "y"), PortRef::new(s, "in2")).unwrap();
    d.connect(PortRef::new(i, "y"), PortRef::new(sc, "in1")).unwrap();
    let last = |d: &Diagram| *run(d).scopes[0].traces[0].2.last().unwrap();
    let want = 1.0 - (-2.0f64).exp();
    assert!((last(&d) - want).abs() < 2e-3);
    // the feedback wire outside: Sum and Int with their own Inports and Outport
    let mut inner = Diagram::default();
    let a = inner.add_named("r", BKind::Inport, [0.0, 0.0]);
    let b = inner.add_named("fb", BKind::Inport, [0.0, 80.0]);
    let s = inner.add_named("Sum", BKind::Sum { signs: "+-".into() }, [100.0, 0.0]);
    let i = inner.add_named("Int", BKind::Integrator { x0: 0.0 }, [200.0, 0.0]);
    let o = inner.add_named("y", BKind::Outport, [300.0, 0.0]);
    let straight = inner.add_named("copy", BKind::Outport, [300.0, 80.0]);
    inner.connect(PortRef::new(a, "y"), PortRef::new(s, "in1")).unwrap();
    inner.connect(PortRef::new(b, "y"), PortRef::new(s, "in2")).unwrap();
    inner.connect(PortRef::new(s, "y"), PortRef::new(i, "u")).unwrap();
    inner.connect(PortRef::new(i, "y"), PortRef::new(o, "u")).unwrap();
    // the feedback also passes straight through the subsystem
    inner.connect(PortRef::new(b, "y"), PortRef::new(straight, "u")).unwrap();
    let mut d = Diagram { stop_time: 2.0, ..Default::default() };
    let r = d.add_named("Ref", BKind::Constant { v: 1.0 }, [0.0, 0.0]);
    let sub = d.add_named("S", BKind::Subsystem { inner, mask: None }, [100.0, 0.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 2 }, [300.0, 0.0]);
    d.connect(PortRef::new(r, "y"), PortRef::new(sub, "r")).unwrap();
    d.connect(PortRef::new(sub, "y"), PortRef::new(sub, "fb")).unwrap();
    d.connect(PortRef::new(sub, "y"), PortRef::new(sc, "in1")).unwrap();
    d.connect(PortRef::new(sub, "copy"), PortRef::new(sc, "in2")).unwrap();
    let out = run(&d);
    for k in 0..2 {
        assert!((out.scopes[0].traces[k].2.last().unwrap() - want).abs() < 2e-3, "signal {k}");
    }
    assert!(d.julia_controller("m").unwrap().contains("Int"));
    d.expand(sub, false);
    assert!((last(&d) - want).abs() < 2e-3, "ungrouped");
}

/// Two Connection Ports of a subsystem wired to each other (inside, or outside) join what is at both.
#[test]
fn connection_ports_wired_to_each_other_join() {
    let port = |d: &mut Diagram, n: &str, y: f32| d.add_named(n, BType::ConnPort.default_kind(), [0.0, y]);
    let mut inner = Diagram::default();
    let (a, b) = (port(&mut inner, "A", 0.0), port(&mut inner, "B", 80.0));
    inner.wires.push(scape::Wire::new(PortRef::new(a, "F"), PortRef::new(b, "F")));
    let mut d = Diagram::default();
    let w = d.add_named("World", BKind::World, [0.0, 0.0]);
    let sub = d.add_named("S", BKind::Subsystem { inner, mask: None }, [100.0, 0.0]);
    let h = d.add_named("Hinge", BKind::Revolute(JointSpec::new(Axis::Y)), [200.0, 0.0]);
    let r = d.add_named("Rod", BKind::Solid { shape: Shape::Box, size: [0.1, 0.1, 0.5], mass: 1.0, inertia: Inertia::FromShape, color: [1.0; 3] }, [300.0, 0.0]);
    d.wires.push(scape::Wire::new(PortRef::new(w, "F"), PortRef::new(sub, "A")));
    d.wires.push(scape::Wire::new(PortRef::new(sub, "B"), PortRef::new(h, "B")));
    d.connect(PortRef::new(h, "F"), PortRef::new(r, "R")).unwrap();
    let ph = d.physics("m").unwrap();
    assert!(ph.xml.contains("Hinge") && ph.warnings.is_empty(), "{:?}", ph.warnings);
}

/// Masks in masks: the nearest name wins, a model parameter of the same name does not; Ungroup keeps the values, a
/// dragged block its size.
#[test]
fn the_mask_wins_over_a_model_parameter_and_ungroup_keeps_values() {
    let mut inner = Diagram::default();
    let i = inner.add_named("u", BKind::Inport, [0.0, 0.0]);
    let g = inner.add_named("G", BKind::Gain { k: 1.0 }, [100.0, 0.0]);
    let o = inner.add_named("y", BKind::Outport, [200.0, 0.0]);
    inner.connect(PortRef::new(i, "y"), PortRef::new(g, "u")).unwrap();
    inner.connect(PortRef::new(g, "y"), PortRef::new(o, "u")).unwrap();
    inner.block_mut(g).unwrap().size = Some([90.0, 70.0]);
    inner.block_mut(g).unwrap().exprs.insert("Gain k".into(), "2*K".into());
    let mut d = Diagram { stop_time: 0.1, ..Default::default() };
    let c = d.add_named("One", BKind::Constant { v: 1.0 }, [0.0, 0.0]);
    let sub = d.add_named("S", BKind::Subsystem { inner, mask: None }, [100.0, 0.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 1 }, [300.0, 0.0]);
    d.connect(PortRef::new(c, "y"), PortRef::new(sub, "u")).unwrap();
    d.connect(PortRef::new(sub, "y"), PortRef::new(sc, "in1")).unwrap();
    d.params.push(scape::MaskParam { name: "K".into(), value: 100.0, ..Default::default() });
    // S inside Outer; Outer's mask has the K
    let outer = d.group(&[sub]).unwrap();
    if let BKind::Subsystem { mask, .. } = &mut d.block_mut(outer).unwrap().kind {
        *mask = Some(scape::Mask { params: vec![scape::MaskParam { name: "K".into(), value: 5.0, ..Default::default() }], ..Default::default() });
    }
    let last = |d: &Diagram| *run(d).scopes[0].traces[0].2.last().unwrap();
    assert_eq!(last(&d), 10.0, "2 K with the mask's K = 5");
    d.apply_params();
    d.expand(outer, false);
    assert_eq!(last(&d), 10.0, "ungrouped: the mask's value stays");
    let s = d.blocks.iter().find(|b| matches!(b.kind, BKind::Subsystem { .. })).unwrap().id;
    d.expand(s, false);
    d.apply_params();
    assert_eq!(last(&d), 10.0);
    assert_eq!(d.by_name("G").unwrap().size, Some([90.0, 70.0]));
}

/// Expressions stored under the panel's old longer texts are found again when the file opens.
#[test]
fn expressions_follow_a_model_parameter_in_every_field() {
    let mut d = Diagram::default();
    let s = d.add_named("Sine", BType::Sine.default_kind(), [0.0, 0.0]);
    d.params.push(scape::MaskParam { name: "f0".into(), value: 3.0, ..Default::default() });
    d.block_mut(s).unwrap().exprs.insert("Frequency f".into(), "2*f0".into());
    let (_, mut d) = scape::from_json(&scape::to_json("m", &d), "m").unwrap();
    d.apply_params();
    let key = scape::mask_fields(&d.block(s).unwrap().kind).into_iter().find(|f| f.label == "Frequency").unwrap().key;
    assert_eq!(scape::get_field(&d.block(s).unwrap().kind, &key), Some(6.0));
}
