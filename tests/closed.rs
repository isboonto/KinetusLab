//! Closed mechanisms (linkages): the joints follow the exact loop geometry, the motion and the
//! linear model match the mechanism's own equation of motion written by hand.
use kinetuslab::core::{self, Plant};
use kinetuslab::mj::Data;
use kinetuslab::scape::{self, BKind, Diagram, PortRef};

/// Slider-crank: position and speed ratio of the rod and the piston at crank angle th (about +y:
/// positive turns x towards −z; the piston only sees |sin|).
const R: f64 = 0.10;
const L: f64 = 0.30;
fn piston(th: f64) -> f64 {
    R * th.cos() + (L * L - (R * th.sin()).powi(2)).sqrt()
}

/// The slider-crank's reduced equation M(θ) θ'' + ½ M'(θ) θ'² + V'(θ) + c θ' + c_p p'² θ' = τ, from
/// the energies only (numerical derivatives of T and V), independent of MuJoCo.
fn sc_accel(th: f64, w: f64, tau: f64) -> f64 {
    let (mc, mr, mp, g) = (0.5, 0.2, 0.3, 9.81);
    let inertia = |m: f64, a: f64, b: f64| m * (a * a + b * b) / 12.0;
    let jc = inertia(mc, R, 0.02) + mc * R * R / 4.0;
    let ir = inertia(mr, L, 0.02);
    let beta = |t: f64| (R * t.sin() / L).asin(); // rod angle
    let rod = |t: f64| [R * t.cos() + L / 2.0 * beta(t).cos(), -R * t.sin() / 2.0];
    let h = 1e-5;
    let dd = |f: &dyn Fn(f64) -> f64, t: f64| (f(t - 2.0 * h) - 8.0 * f(t - h) + 8.0 * f(t + h) - f(t + 2.0 * h)) / (12.0 * h);
    let m = |t: f64| {
        let (vx, vz) = (dd(&|s| rod(s)[0], t), dd(&|s| rod(s)[1], t));
        jc + mr * (vx * vx + vz * vz) + ir * dd(&beta, t).powi(2) + mp * dd(&piston, t).powi(2)
    };
    let v = |t: f64| g * (mc * (-R / 2.0 * t.sin()) + mr * rod(t)[1]);
    let dm = (m(th + 1e-3) - m(th - 1e-3)) / 2e-3;
    (tau - 0.002 * w - 0.5 * dd(&piston, th).powi(2) * w - 0.5 * dm * w * w - dd(&v, th)) / m(th)
}

fn no_controller(mut d: Diagram) -> Diagram {
    let ids: Vec<u32> = d.blocks.iter().filter(|b| ["Speed_ref", "Error", "PI"].contains(&b.name.as_str())).map(|b| b.id).collect();
    d.wires.retain(|w| !ids.contains(&w.a.block) && !ids.contains(&w.b.block));
    d.blocks.retain(|b| !ids.contains(&b.id));
    d
}

fn joint<'a>(d: &'a mut Diagram, name: &str) -> &'a mut scape::JointSpec {
    let id = d.by_name(name).unwrap().id;
    match &mut d.block_mut(id).unwrap().kind {
        BKind::Revolute(j) | BKind::Prismatic(j) => j,
        _ => panic!(),
    }
}

#[test]
fn slider_crank_follows_the_geometry() {
    let d = scape::slider_crank();
    let ph = d.physics("sc").unwrap();
    assert_eq!(ph.loops.len(), 1);
    assert!(ph.warnings.is_empty(), "{:?}", ph.warnings);
    let start = ph.joints.iter().find(|j| j.1 == "Slide").unwrap().2;
    assert!((start - 0.4).abs() < 1e-9, "the piston starts at r + l: {start}");
    let o = d.simulate("sc").unwrap();
    let (th, p) = (col(&o, &ph, "Crank"), o.trace("Scope", "Slide.p").unwrap());
    let e = th.iter().zip(p).map(|(t, p)| (p - piston(*t)).abs()).fold(0.0, f64::max);
    println!("slider-crank: max |p - exact| = {e:.2e} m; crank turned {:.3} rad", th.last().unwrap());
    let w = o.trace("Scope", "Crank.w").unwrap();
    println!("speed last turn {:?}", range(&w[w.len() - 1000..]));
    println!("p range last turn {:?}", range(&p[p.len() - 1000..]));
    assert!(e < 4e-5);
}

fn range(v: &[f64]) -> (f64, f64) {
    v.iter().fold((f64::MAX, f64::MIN), |(a, b), x| (a.min(*x), b.max(*x)))
}

fn col(o: &scape::SimOut, ph: &scape::Physics, j: &str) -> Vec<f64> {
    // hinge and slide joints only here: qpos order = joint order in the model
    let m = kinetuslab::mj::Model::from_xml(&ph.xml, None).unwrap();
    let a = m.jnt_qposadr()[m.name2id(kinetuslab::mj::mjtObj_::mjOBJ_JOINT, j).unwrap()] as usize;
    o.qpos.iter().skip(a).step_by(o.nq).copied().collect()
}

#[test]
fn four_bar_follows_the_geometry() {
    let d = scape::four_bar();
    let ph = d.physics("fb").unwrap();
    assert_eq!(ph.loops.len(), 1);
    assert!(ph.warnings.is_empty(), "{:?}", ph.warnings);
    let o = d.simulate("fb").unwrap();
    let (th, q) = (col(&o, &ph, "Crank"), o.trace("Scope", "Rocker.q").unwrap());
    // circle intersection: A = crank tip, D = rocker pivot, |AC| = 0.25, |DC| = 0.2 (C above)
    let exact = |t: f64| {
        let (ax, az) = (0.1 * t.cos(), -0.1 * t.sin());
        let (dx, dz) = (0.3 - ax, -az);
        let l = (dx * dx + dz * dz).sqrt();
        let x = (0.0625 - 0.04 + l * l) / (2.0 * l);
        let h = (0.0625 - x * x).sqrt();
        let (cx, cz) = (ax + (x * dx - h * dz) / l, az + (x * dz + h * dx) / l);
        (cx - 0.3).atan2(cz)
    };
    let e = th.iter().zip(q).map(|(t, q)| (q - exact(*t)).abs()).fold(0.0, f64::max);
    println!("four-bar: start {:?}; max |q - exact| = {e:.2e} rad; turned {:.3}", ph.joints, th.last().unwrap());
    let w = o.trace("Scope", "Crank.w").unwrap();
    println!("speed last turn {:?}; rocker {:?} deg", range(&w[w.len() - 1000..]),
             { let r = range(&q[q.len() - 1000..]); (r.0.to_degrees(), r.1.to_degrees()) });
    assert!(e < 2e-4);
}

#[test]
fn slider_crank_motion_and_linear_model_match_the_equation_of_motion() {
    let mut d = no_controller(scape::slider_crank());
    joint(&mut d, "Crank").q0 = 40.0;
    joint(&mut d, "Crank").v0 = 300.0;
    d.stop_time = 2.0;
    for (h, tol) in [(1e-3, 3e-2), (2e-4, 6e-3)] {
        d.timestep = h;
        let ph = d.physics("sc").unwrap();
        let o = d.simulate("sc").unwrap();
        let th = col(&o, &ph, "Crank");
        let (mut x, mut w) = (40f64.to_radians(), 300f64.to_radians());
        let mut e: f64 = 0.0;
        for t in &th {
            e = e.max((t - x).abs());
            let f = |x: f64, w: f64| (w, sc_accel(x, w, 0.0));
            let k1 = f(x, w);
            let k2 = f(x + h / 2.0 * k1.0, w + h / 2.0 * k1.1);
            let k3 = f(x + h / 2.0 * k2.0, w + h / 2.0 * k2.1);
            let k4 = f(x + h * k3.0, w + h * k3.1);
            x += h / 6.0 * (k1.0 + 2.0 * k2.0 + 2.0 * k3.0 + k4.0);
            w += h / 6.0 * (k1.1 + 2.0 * k2.1 + 2.0 * k3.1 + k4.1);
        }
        println!("free motion, h = {h}: max |θ - ODE| = {e:.2e} rad over {:.2} rad", th.last().unwrap() - th[0]);
        assert!(e < tol, "h = {h}: {e}");
    }
    // the linear model at a moving, non-equilibrium point: exact derivatives of the same equation
    let p = Plant::new(&d.physics("sc").unwrap().xml, "sc", None, None, None).unwrap();
    for (q, v) in [(0.0, 0.0), (0.3, 0.0), (0.3, 4.0)] {
        let nj = p.joints.len();
        let k = p.joints.iter().position(|j| j.name == "Crank").unwrap();
        let (mut dq, mut dv) = (vec![0.0; nj], vec![0.0; nj]);
        dq[k] = q;
        dv[k] = v;
        let l = core::linearize(&p, &p.make_state(&dq, &dv), &[0.0], 1e-6, true);
        assert_eq!(l.state_names, ["Crank", "Crank_dot"].map(String::from), "one degree of freedom");
        let (x, e) = (40f64.to_radians() + q, 1e-4);
        let a21 = (sc_accel(x + e, v, 0.0) - sc_accel(x - e, v, 0.0)) / (2.0 * e);
        let a22 = (sc_accel(x, v + e, 0.0) - sc_accel(x, v - e, 0.0)) / (2.0 * e);
        let b2 = sc_accel(x, v, 1.0) - sc_accel(x, v, 0.0);
        println!("A = {} b = {} hand: {a21} {a22} {b2}", l.a, l.b);
        for (got, want) in [(l.a[(1, 0)], a21), (l.a[(1, 1)], a22), (l.b[(1, 0)], b2)] {
            assert!((got - want).abs() < 1e-4 * want.abs().max(1.0), "{got} vs {want}");
        }
        // the piston's output row: dp/dθ
        let i = p.output_index("Slide_p").unwrap();
        let dp = (piston(x + e) - piston(x - e)) / (2.0 * e);
        assert!((l.c[(i, 0)] - dp).abs() < 1e-6, "{} vs {dp}", l.c[(i, 0)]);
    }
}

#[test]
fn every_joint_of_the_loop_can_carry_friction_springs_and_sensors() {
    // the same damping and spring, put on the joint that closes the loop or on a tree joint: give
    // every other joint a wired angle so the one under test must close the loop
    let base = || {
        let mut d = no_controller(scape::four_bar());
        joint(&mut d, "Crank").v0 = 200.0;
        d.stop_time = 1.0;
        d
    };
    let wire_angles = |d: &mut Diagram, js: &[&str]| {
        let s = d.add_named("Angles", BKind::Scope { n: js.len() as _ }, [0.0, 0.0]);
        for (i, j) in js.iter().enumerate() {
            joint(d, j).sense_q = true;
            let id = d.by_name(j).unwrap().id;
            d.connect(PortRef::new(id, "q"), PortRef::new(s, &format!("in{}", i + 1))).unwrap();
        }
    };
    let mut res = vec![];
    for cut in ["PinB", "PinC"] {
        let mut d = base();
        let others: Vec<&str> = ["Crank", "Rocker", "PinB", "PinC"].into_iter().filter(|j| *j != cut).collect();
        wire_angles(&mut d, &others);
        for j in ["PinB", "PinC"] {
            let s = joint(&mut d, j);
            s.c = 0.01;
            s.k = 0.3;
            s.q_eq = if j == "PinB" { -20.0 } else { 15.0 };
        }
        let ph = d.physics("x").unwrap();
        assert_eq!(ph.loops, vec![d.by_name(cut).unwrap().id], "{cut} closes the loop");
        assert!(ph.xml.contains("<fixed"), "its spring and damper are kept");
        res.push(d.simulate("x").unwrap().trace("Scope", "Rocker.q").unwrap().to_vec());
    }
    let e = res[0].iter().zip(&res[1]).map(|(a, b)| (a - b).abs()).fold(0.0, f64::max);
    println!("cut at PinB or at PinC: max difference {e:.2e} rad, range {:?}", range(&res[0]));
    assert!(e < 5e-4);
}

#[test]
fn the_whole_diagram_linearises_with_one_mechanical_degree_of_freedom() {
    let d = scape::slider_crank();
    let input = d.by_name("Speed_ref").unwrap().id;
    let l = d.linear_loop("sc", input, &["Crank.w".to_string(), "Slide.p".to_string()]).unwrap();
    assert_eq!(l.n_mech, 2);
    // θ, ω, the PI's integral (∫e; no filter state, as Kd = 0), from the hand equation
    let (e, x) = (1e-4, 0.0);
    let a21 = (sc_accel(x + e, 0.0, 0.0) - sc_accel(x - e, 0.0, 0.0)) / (2.0 * e);
    let a22 = (sc_accel(x, e, 0.0) - sc_accel(x, -e, 0.0)) / (2.0 * e);
    let b = sc_accel(x, 0.0, 1.0) - sc_accel(x, 0.0, 0.0);
    let want = nalgebra::DMatrix::from_row_slice(3, 3, &[0.0, 1.0, 0.0, a21, a22 - 0.6 * b, 4.0 * b, 0.0, -1.0, 0.0]);
    assert_eq!(l.a.nrows(), 3);
    assert!((&l.a - &want).abs().max() < 1e-3 * want.abs().max(), "{} {want}", l.a);
}

#[test]
fn loops_that_cannot_close_say_why() {
    let msg = |d: &Diagram| d.physics("x").unwrap_err().iter().map(|i| i.msg.clone()).collect::<Vec<_>>().join("; ");
    // the rod too short to reach
    let mut d = scape::four_bar();
    let id = d.by_name("Ground").unwrap().id;
    if let BKind::Transform { t, .. } = &mut d.block_mut(id).unwrap().kind { t[0] = 0.9; }
    let m = msg(&d);
    assert!(m.contains("cannot be assembled"), "{m}");
    println!("{m}");
    // a part out of the plane
    let mut d = scape::four_bar();
    let id = d.by_name("Ground").unwrap().id;
    if let BKind::Transform { t, .. } = &mut d.block_mut(id).unwrap().kind { t[1] = 0.02; }
    let m = msg(&d);
    assert!(m.contains("one plane"), "{m}");
    println!("{m}");
    // an initial position that does not fit
    let mut d = scape::four_bar();
    joint(&mut d, "Rocker").q0 = 5.0;
    joint(&mut d, "Crank").q0 = 30.0;
    let ph = d.physics("x").unwrap();
    println!("{:?}", ph.warnings);
    assert!(ph.warnings.iter().any(|w| w.msg.contains("does not fit the loop")));
}

#[test]
fn a_loop_in_space_rssr() {
    // two cranks with crossed axes joined by a rod with a ball at each end
    let mut d = scape::Diagram { stop_time: 1.0, ..Default::default() };
    let tr = |t: [f64; 3]| BKind::Transform { t, axis: scape::Axis::Z, angle: 0.0 };
    let rev = |a| BKind::Revolute(scape::JointSpec::new(a));
    let sol = || BKind::Solid { shape: scape::Shape::Sphere, size: [0.03, 0.0, 0.0], mass: 0.5, inertia: scape::Inertia::FromShape, color: [0.5; 3] };
    let mut add = |n: &str, k: BKind| d.add_named(n, k, [0.0, 0.0]);
    let w = add("World", BKind::World);
    let (a, b) = (add("A", rev(scape::Axis::Z)), add("B", rev(scape::Axis::X)));
    let (ta, sa) = (add("Ta", tr([0.1, 0.0, 0.0])), add("Sa", sol()));
    let (g, tb, sb) = (add("G", tr([0.4, 0.1, 0.0])), add("Tb", tr([0.0, 0.2, 0.0])), add("Sb", sol()));
    let (s1, s2) = (add("S1", BKind::Spherical { c: 0.001 }), add("S2", BKind::Spherical { c: 0.0 }));
    let (tc, sc, te) = (add("Tc", tr([0.2, 0.15, 0.0])), add("Sc", sol()), add("Te", tr([0.4, 0.3, 0.0])));
    for (x, p, y, q) in [(w, "F", a, "B"), (a, "F", ta, "B"), (ta, "F", sa, "R"), (w, "F", g, "B"), (g, "F", b, "B"), (b, "F", tb, "B"), (tb, "F", sb, "R"),
                         (ta, "F", s1, "B"), (s1, "F", tc, "B"), (tc, "F", sc, "R"), (s1, "F", te, "B"), (te, "F", s2, "B"), (tb, "F", s2, "F")] {
        d.connect(PortRef::new(x, p), PortRef::new(y, q)).unwrap();
    }
    let ph = d.physics("rssr").unwrap();
    assert_eq!(ph.loops, vec![s2]);
    let o = d.simulate("rssr").unwrap();
    let m = kinetuslab::mj::Model::from_xml(&ph.xml, None).unwrap().constraint_copy();
    let mut dd = Data::new(&m);
    let mut e: f64 = 0.0;
    for q in o.qpos.chunks(o.nq) {
        dd.qpos().copy_from_slice(q);
        e = e.max(kinetuslab::closed::residual(&mut dd).0.amax());
    }
    println!("RSSR: the ball stays closed within {e:.2e} m");
    assert!(e < 1e-4);
    // two cranks, the rod's own spin: 2 degrees of freedom out of 5
    dd.qpos().copy_from_slice(&o.qpos[..o.nq]);
    assert_eq!(kinetuslab::closed::Closed::new(&mut dd).unwrap().ind.len(), 2);
}
