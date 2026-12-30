//! The equations of motion and the free-body forces of `mechanics` against theory and MuJoCo.

use kinetuslab::core::Plant;
use kinetuslab::ffi;
use kinetuslab::gui::tex;
use kinetuslab::mechanics::{self as me, Equations, LoadKind, Mechanics, Moment, Term};
use kinetuslab::mj::Data;
use kinetuslab::models::{self, Params};
use kinetuslab::scape;

fn builtin(key: &str) -> Plant {
    Plant::from_system(models::system(key).unwrap(), &Params::new()).unwrap()
}

/// Every built-in system and every model of the New model window that has a mechanism.
fn all() -> Vec<Plant> {
    let mut v: Vec<Plant> = models::systems().iter().map(|s| builtin(s.key)).collect();
    for (name, d) in scape::templates().into_iter().chain(scape::labs()).chain(scape::examples()) {
        let Ok(ph) = d.physics(name) else { continue };
        if let Ok(p) = Plant::new(&ph.xml, name, None, None, None) {
            if p.nx > 0 {
                v.push(p);
            }
        }
    }
    assert!(v.len() > 25, "{}", v.len());
    v
}

struct Rand(u64);
impl Rand {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    }
}

/// The coefficient of a term given by its powers, its angles and sin or cos.
fn c(e: &[Term], pow: &[u8], k: &[i8], sin: bool) -> f64 {
    e.iter().find(|t| t.pow == pow && t.k == k && t.sin == sin).map_or(0.0, |t| t.c)
}

#[test]
fn cart_pole_equations_are_the_textbook_ones() {
    let p = builtin("cartpole");
    let v = |k: &str| p.params.iter().find(|x| x.0 == k).unwrap().1;
    let (mc, m, l) = (v("M"), v("m"), v("l"));
    let e = Equations::new(&p).unwrap();
    // (M + m) ẍ + m l cos θ θ̈ − m l sin θ θ̇² + b ẋ = F;  m l cos θ ẍ + (m l² + J) θ̈ − m g l sin θ = 0
    assert!((c(&e.m[0][0], &[0, 0], &[0, 0], false) - (mc + m)).abs() < 1e-12);
    assert_eq!(e.m[0][0].len(), 1);
    assert!((c(&e.m[0][1], &[0, 0], &[0, 1], false) - m * l).abs() < 1e-12);
    assert_eq!(e.m[0][1].len(), 1);
    assert!((c(&e.m[1][1], &[0, 0], &[0, 0], false) - m * l * l).abs() < 1e-5);
    assert!((c(&e.g[1], &[0, 0], &[0, 1], true) + m * 9.81 * l).abs() < 1e-9);
    assert!(e.g[0].is_empty());
    assert_eq!(e.h[0].len(), 1);
    assert!((c(&e.h[0][&(1, 1)], &[0, 0], &[0, 1], true) + m * l).abs() < 1e-12);
    assert!(e.h[1].is_empty());
    assert!((c(&e.b[0][0], &[0, 0], &[0, 0], false) - 1.0).abs() < 1e-12);
    assert!(e.b[1][0].is_empty());
    assert!(e.forces_ok && e.error < 1e-12);
}

#[test]
fn furuta_equations_are_the_textbook_ones() {
    let p = builtin("furuta");
    let v = |k: &str| p.params.iter().find(|x| x.0 == k).unwrap().1;
    let (m, r, l, g) = (v("m"), v("r"), v("l"), 9.81);
    let e = Equations::new(&p).unwrap();
    // M[φ,φ] = J + m r² + m l² sin²θ, M[φ,θ] = ± m r l cos θ, h_φ = m l² sin 2θ φ̇ θ̇ ∓ m r l sin θ θ̇²
    assert!((c(&e.m[0][0], &[0, 0], &[0, 2], false) + m * l * l / 2.0).abs() < 1e-7);
    assert!((c(&e.m[0][1], &[0, 0], &[0, 1], false).abs() - m * r * l).abs() < 1e-9);
    assert!((c(&e.h[0][&(0, 1)], &[0, 0], &[0, 2], true) - m * l * l).abs() < 1e-7);
    assert!((c(&e.h[1][&(0, 0)], &[0, 0], &[0, 2], true) + m * l * l / 2.0).abs() < 1e-7);
    assert!((c(&e.g[1], &[0, 0], &[0, 1], true) + m * g * l).abs() < 1e-9);
    // written with sin²θ, as in the books
    let t = me::expr_tex(&e.m[0][0], &e.names(false));
    assert!(t.contains("\\sin^{2} \\theta"), "{t}");
}

/// q̈ from the formulas is MuJoCo's q̈, for every model that has them, at random moving states.
#[test]
fn accelerations_are_mujocos() {
    let (mut full, mut part) = (0, 0);
    for p in all() {
        let e = match Equations::new(&p) {
            Ok(e) => e,
            Err(s) => { println!("{:45} no equations: {s}", p.name); continue }
        };
        println!("{:45} n = {} terms {:4} error {:.1e} forces {} closed {} touch {}", p.name, e.joints.len(), e.terms(), e.error, e.forces_ok, e.closed, e.touch);
        assert!(e.error < 1e-9, "{}: {}", p.name, e.error);
        if !e.forces_ok || e.closed {
            part += 1;
            continue;
        }
        full += 1;
        let m = p.model.linearization_copy();
        unsafe { (*(m.ptr() as *mut ffi::mjModel)).opt.disableflags |= ffi::mjtDisableBit_::mjDSBL_CONTACT };
        let mut d = Data::new(&m);
        let q0 = d.qpos().to_vec();
        let range = p.model.ctrl_range();
        let mut r = Rand(11);
        for _ in 0..40 {
            let q: Vec<f64> = e.hinge.iter().map(|h| r.next() * if *h { 3.0 } else { 0.05 }).collect();
            let v: Vec<f64> = q.iter().map(|_| r.next()).collect();
            let u: Vec<f64> = range.iter().map(|(lo, hi)| (0.5 * r.next()).clamp(*lo, *hi)).collect();
            d.qpos().copy_from_slice(&q0);
            for (i, j) in p.joints.iter().enumerate() {
                d.qpos()[j.qposadr] += q[i];
                d.qvel()[j.dofadr] = v[i];
            }
            for i in 0..u.len() {
                let (a, n) = (m.actuator_actadr()[i], m.actuator_actnum()[i]);
                if a >= 0 && n > 0 { d.act()[(a + n - 1) as usize] = u[i] } else { d.ctrl()[i] = u[i] }
            }
            d.forward();
            let want = d.qacc().to_vec();
            let got = e.acceleration(&q, &v, &u);
            let s = want.iter().fold(1.0f64, |a, b| a.max(b.abs()));
            for (a, b) in got.iter().zip(&want) {
                assert!((a - b).abs() < 1e-6 * s, "{}: {got:?} {want:?}", p.name);
            }
        }
    }
    println!("{full} complete, {part} in part");
    assert!(full > 20);
}

/// The texts are LaTeX that the app can draw, short and long names.
#[test]
fn the_equations_can_be_drawn() {
    for p in all() {
        let Ok(e) = Equations::new(&p) else { continue };
        for short in [false, true] {
            for s in e.equations_tex(short).iter().chain(e.matrices_tex(short).iter().map(|x| &x.1)).chain([&e.form_tex()]) {
                tex::check(s).unwrap_or_else(|x| panic!("{}: {x}: {s}", p.name));
            }
        }
    }
}

/// The forces and moments listed on every part add up to m a and to the change of the angular momentum.
#[test]
fn the_loads_add_up_for_every_part() {
    let mut kinds = std::collections::BTreeMap::new();
    for p in all() {
        let mut r = Rand(5);
        let q: Vec<f64> = p.joints.iter().map(|j| r.next() * if j.hinge { 0.6 } else { 0.02 }).collect();
        let v: Vec<f64> = p.joints.iter().map(|_| 0.5 * r.next()).collect();
        let n = (1.0 / p.dt) as usize;
        let u: Vec<f64> = p.model.ctrl_range().iter().map(|(lo, hi)| 0.3f64.clamp(*lo, *hi)).collect();
        let run = me::run(&p, &u.repeat(n), n, &p.make_state(&q, &v));
        let mut m = Mechanics::new(&p);
        let mut worst = (0.0f64, 0.0f64);
        for x in run.moments.iter().step_by((run.moments.len() / 25).max(1)) {
            m.set(x);
            for (b, _) in me::parts(&p.model) {
                let f = m.free_body(b);
                let (ef, em) = f.errors();
                worst = (worst.0.max(ef / f.max_force().max(1e-6)), worst.1.max(em / f.max_moment().max(f.max_force()).max(1e-6)));
                for l in &f.loads {
                    if me::norm(l.force) + me::norm(l.moment) > 0.0 {
                        assert!(!l.what.contains("gear or coupling"), "{}: {l:?}", p.name);
                        *kinds.entry(if l.kind == LoadKind::Other { format!("{} · {}", l.what, p.name) } else { format!("{:?}", l.kind) }).or_insert(0) += 1;
                        assert!(l.kind != LoadKind::Other || !l.what.contains("other constraint"), "{}: {f:#?}", p.name);
                    }
                    for s in [&l.f_sym, &l.m_sym] {
                        tex::check(s).unwrap_or_else(|x| panic!("{}: {x}: {s}", p.name));
                    }
                }
            }
        }
        println!("{:45} dF {:.1e} dM {:.1e}", p.name, worst.0, worst.1);
        assert!(worst.0 < 1e-6 && worst.1 < 1e-6, "{}: {worst:?}", p.name);
    }
    println!("{kinds:?}");
    for k in ["Weight", "Reaction", "Input", "Spring", "Damper"] {
        assert!(kinds.contains_key(k), "{k} never seen: {kinds:?}");
    }
}

/// A swinging pendulum: the pin carries m g cos θ + m L θ̇² along the rod, and m g sin θ − m L θ̈ … across it.
#[test]
fn pendulum_pin_force_is_the_textbook_one() {
    let (m, l, g) = (0.7, 0.4, 9.81);
    let xml = format!(r#"<mujoco><option gravity="0 0 -{g}"/><worldbody><body name="bob" pos="0 0 1"><joint name="theta" type="hinge" axis="0 -1 0" damping="0.02"/>
        <inertial pos="0 0 -{l}" mass="{m}" diaginertia="1e-3 1e-3 1e-3"/></body></worldbody><actuator><motor name="tau" joint="theta"/></actuator></mujoco>"#);
    let p = Plant::new(&xml, "pendulum", None, None, None).unwrap();
    let (q, w, u) = (0.8f64, 2.5f64, 0.3);
    let mut mm = Mechanics::new(&p);
    mm.set(&Moment { t: 0.0, q: vec![q], v: vec![w], act: vec![], u: vec![u] });
    let f = mm.free_body(1);
    // G is at (L sin θ, −L cos θ) from the pin
    let a = (u - 0.02 * w - m * g * l * q.sin()) / (m * l * l + 1e-3);
    let (er, et) = ([q.sin(), 0.0, -q.cos()], [q.cos(), 0.0, q.sin()]);
    let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    let r = f.loads.iter().find(|l| l.kind == LoadKind::Reaction).unwrap();
    assert!((dot(r.force, er) + m * g * q.cos() + m * l * w * w).abs() < 1e-9, "{r:?}");
    assert!((dot(r.force, et) - m * g * q.sin() - m * l * a).abs() < 1e-9, "{r:?}");
    assert!(me::norm(r.moment) < 1e-9, "a hinge carries no moment about its own axis: {r:?}");
    assert!((f.ma()[0] - m * l * (a * q.cos() - w * w * q.sin())).abs() < 1e-9);
    // the motor's moment and the damping are listed on their own
    let get = |k: LoadKind| f.loads.iter().find(|l| l.kind == k).unwrap().moment[1];
    assert!((get(LoadKind::Input) + u).abs() < 1e-12 && (get(LoadKind::Damper) - 0.02 * w).abs() < 1e-12);
    // I α about G
    assert!((f.dh[1] + 1e-3 * a).abs() < 1e-9);
}

/// A block on a spring: the spring's force is k x at its end, and the floor's guide carries the weight.
#[test]
fn spring_and_guide_forces_of_the_mass() {
    let p = builtin("msd");
    let v = |k: &str| p.params.iter().find(|x| x.0 == k).unwrap().1;
    let mut m = Mechanics::new(&p);
    m.set(&Moment { t: 0.0, q: vec![0.05], v: vec![0.3], act: vec![], u: vec![2.0] });
    let f = m.free_body(me::parts(&p.model)[0].0);
    let sum = |k: LoadKind| f.loads.iter().filter(|l| l.kind == k).fold([0.0; 3], |a, l| [a[0] + l.force[0], a[1] + l.force[1], a[2] + l.force[2]]);
    assert!((sum(LoadKind::Spring)[0] + v("k") * 0.05).abs() < 1e-9, "{:?}", f.loads);
    assert!((sum(LoadKind::Damper)[0] + v("c") * 0.3).abs() < 1e-9);
    assert!((sum(LoadKind::Input)[0] - 2.0).abs() < 1e-12);
    let r = sum(LoadKind::Reaction);
    assert!(r[0].abs() < 1e-9 && (r[2] + v("m") * p.model.raw().opt.gravity[2]).abs() < 1e-6, "{r:?}");
}

/// Springs and dampers are never left out of the diagram: at rest they are listed with 0 and the reason, and a
/// small force gets an arrow that can be seen.
#[test]
fn springs_and_dampers_are_always_shown() {
    let p = builtin("msd");
    let mut m = Mechanics::new(&p);
    let mut at = |q: f64, v: f64| {
        m.set(&Moment { t: 0.0, q: vec![q], v: vec![v], act: vec![], u: vec![0.0] });
        m.free_body(me::parts(&p.model)[0].0)
    };
    let get = |f: &me::FreeBody, k: LoadKind| f.loads.iter().find(|l| l.kind == k).unwrap_or_else(|| panic!("no {k:?}: {:?}", f.loads)).clone();
    let f = at(0.0, 0.0);
    let big = 10.0; // the largest force of a run
    for (k, why) in [(LoadKind::Spring, "at rest length"), (LoadKind::Damper, "no speed")] {
        let l = get(&f, k);
        assert_eq!((me::norm(l.force), l.idle(big), l.always(), l.turns), (0.0, Some(why), true, false));
    }
    assert!(get(&f, LoadKind::Weight).idle(big).is_none() && !get(&f, LoadKind::Reaction).always());
    // 1 mm of stretch, 1 mm/s
    let f = at(1e-3, 1e-3);
    assert!(get(&f, LoadKind::Spring).idle(big).is_none() && get(&f, LoadKind::Damper).idle(big).is_none());

    // in a hinge they are moments
    let xml = r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="th" type="hinge" axis="0 1 0" stiffness="2" damping=".1"/>
        <geom size=".05" pos="0 0 -.5" mass="1"/></body></worldbody></mujoco>"#;
    let p = Plant::new(xml, "hinge", None, None, None).unwrap();
    let mut m = Mechanics::new(&p);
    m.set(&Moment { t: 0.0, q: vec![0.0], v: vec![0.0], act: vec![], u: vec![] });
    let f = m.free_body(1);
    let (s, d) = (get(&f, LoadKind::Spring), get(&f, LoadKind::Damper));
    assert!(s.turns && d.turns);
    assert_eq!((s.idle(1.0), d.idle(1.0)), (Some("at rest angle"), Some("no speed")));

    // the arrows: in scale, at least `least` for a spring or damper, and no arrow for 0
    assert_eq!(me::arrow_share(5.0, 10.0, true, 0.3), Some(0.5));
    assert_eq!(me::arrow_share(0.1, 10.0, true, 0.3), Some(0.3));
    assert_eq!(me::arrow_share(0.0, 10.0, true, 0.3), Some(0.0));
    assert_eq!(me::arrow_share(5.0, 10.0, false, 0.3), Some(0.5));
    assert_eq!(me::arrow_share(1.0, 10.0, false, 0.3), Some(0.3));
    assert_eq!(me::arrow_share(0.1, 10.0, false, 0.3), None);
}

/// A part on a slide takes the forces of its guide along: they act on the part where it is now, not where it started.
#[test]
fn forces_of_a_slide_move_with_the_part() {
    let near = |a: [f64; 3], b: [f64; 3], e: f64| (0..3).all(|k| (a[k] - b[k]).abs() < e);
    // the cart: the track carries it straight through G, wherever it stands
    let p = builtin("cartpole");
    let b = me::parts(&p.model)[0].0;
    let mut m = Mechanics::new(&p);
    let mut at = |x: f64| {
        m.set(&Moment { t: 0.0, q: vec![x, 0.4], v: vec![0.3, -1.2], act: vec![], u: vec![2.0] });
        m.free_body(b)
    };
    let (f0, f1) = (at(0.0), at(1.0));
    assert_eq!(f0.loads.len(), f1.loads.len());
    for (a, b) in f0.loads.iter().zip(&f1.loads) {
        assert!(near(b.at, [a.at[0] + 1.0, a.at[1], a.at[2]], 1e-12), "{a:?} {b:?}");
        assert!(near(a.force, b.force, 1e-9) && near(a.moment, b.moment, 1e-9), "{a:?} {b:?}");
    }
    let r = f1.loads.iter().find(|l| l.kind == LoadKind::Reaction).unwrap();
    assert!(r.force[2] > 1.0 && me::norm(r.moment) < 1e-9, "{r:?}");

    // two slides and a hinge on one part, each through a point of its own: the reaction acts at the pin of the hinge,
    // which carries no moment about its axis
    let xml = r#"<mujoco><worldbody><body name="b" pos="0.2 0 1"><joint name="x" type="slide" axis="1 0 0" stiffness="3"/>
        <joint name="z" type="slide" axis="0 0 1" damping="0.5"/><joint name="th" type="hinge" axis="0 1 0" pos="0.1 0 0.2"/>
        <geom type="box" size=".2 .1 .05" mass="1.5"/></body></worldbody><actuator><motor name="Fx" joint="x"/><motor name="Fz" joint="z"/></actuator></mujoco>"#;
    let p = Plant::new(xml, "planar", None, None, None).unwrap();
    let mut m = Mechanics::new(&p);
    m.set(&Moment { t: 0.0, q: vec![0.7, 0.4, 0.5], v: vec![0.3, 0.2, 1.1], act: vec![], u: vec![1.0, 5.0] });
    let f = m.free_body(1);
    let r = f.loads.iter().find(|l| l.kind == LoadKind::Reaction).unwrap();
    assert!(near(r.at, [1.0, 0.0, 1.6], 1e-12) && r.moment[1].abs() < 1e-9, "{r:?}");
    // the slides move the pin, so their motors, spring and damper reach the part there too
    let slides: Vec<_> = f.loads.iter().filter(|l| matches!(l.kind, LoadKind::Input | LoadKind::Spring | LoadKind::Damper)).collect();
    assert!(slides.len() == 4 && slides.iter().all(|l| near(l.at, r.at, 1e-12)), "{slides:?}");
    let (ef, em) = f.errors();
    assert!(ef < 1e-9 && em < 1e-9, "{ef:e} {em:e}");

    // a block that slides on a turning arm: the pin stays, the motor's force goes along with the block
    let xml = r#"<mujoco><worldbody><body name="b" pos="0 0 1"><joint name="th" type="hinge" axis="0 1 0"/><joint name="s" type="slide" axis="1 0 0"/>
        <geom type="box" size=".1 .1 .05" mass="1.5"/></body></worldbody><actuator><motor name="Fs" joint="s"/></actuator></mujoco>"#;
    let p = Plant::new(xml, "arm", None, None, None).unwrap();
    let mut m = Mechanics::new(&p);
    m.set(&Moment { t: 0.0, q: vec![0.5, 0.6], v: vec![1.1, 0.2], act: vec![], u: vec![4.0] });
    let f = m.free_body(1);
    let get = |k: LoadKind| f.loads.iter().find(|l| l.kind == k).unwrap();
    assert!(near(get(LoadKind::Reaction).at, [0.0, 0.0, 1.0], 1e-12), "{f:?}");
    assert!(near(get(LoadKind::Input).at, [0.6 * 0.5f64.cos(), 0.0, 1.0 - 0.6 * 0.5f64.sin()], 1e-12), "{f:?}");
    assert!(near(get(LoadKind::Input).at, f.com, 1e-12) && me::norm(get(LoadKind::Reaction).moment) < 1e-9, "{f:?}");
    let (ef, em) = f.errors();
    assert!(ef < 1e-9 && em < 1e-9, "{ef:e} {em:e}");
}

/// A pin that closes a loop, a weld, a contact and a rotor: each is listed, and nothing is left over.
#[test]
fn pins_contacts_and_rotors_are_listed() {
    let xml = r#"<mujoco><option cone="elliptic"/><worldbody><geom name="floor" type="plane" size="2 2 .1"/>
      <body name="crank" pos="0 0 1"><joint name="a" axis="0 1 0" armature="0.01" damping="0.01"/><geom type="capsule" fromto="0 0 0 .2 0 0" size=".02" contype="0" conaffinity="0"/>
        <body name="rod" pos=".2 0 0"><joint name="b" axis="0 1 0"/><geom type="capsule" fromto="0 0 0 .5 0 0" size=".02" contype="0" conaffinity="0"/></body></body>
      <body name="slider" pos=".7 0 1"><joint name="s" type="slide" axis="1 0 0" frictionloss="0.1"/><geom type="box" size=".05 .05 .05" contype="0" conaffinity="0"/></body>
      <body name="box" pos="0 1 .099"><freejoint/><geom type="box" size=".1 .1 .1"/><body name="lid" pos="0 0 .12"><geom type="box" size=".05 .05 .02" contype="0" conaffinity="0"/></body></body>
    </worldbody><equality><connect name="pin" body1="rod" body2="slider" anchor=".5 0 0"/></equality>
    <actuator><motor name="tau" joint="a" gear="2"/></actuator></mujoco>"#;
    let p = Plant::new(xml, "loop", None, None, None).unwrap();
    assert!(Equations::new(&p).is_err_and(|e| e.contains("free")));
    let n = 400;
    let run = me::run(&p, &vec![0.5; n], n, &p.zero_state());
    let mut m = Mechanics::new(&p);
    for x in run.moments.iter().step_by(20).skip(1) {
        m.set(x);
        for (b, name) in me::parts(&p.model) {
            let f = m.free_body(b);
            let (ef, em) = f.errors();
            assert!(ef < 1e-6 * f.max_force() && em < 1e-6 * f.max_force(), "{name}: {ef:e} {em:e} {f:#?}");
            assert!(f.loads.iter().all(|l| l.what != "cable or other constraint"), "{name}: {f:#?}");
            let has = |k: LoadKind| f.loads.iter().any(|l| l.kind == k);
            match name.as_str() {
                "crank" => assert!(has(LoadKind::Input) && f.loads.iter().any(|l| l.what.contains("rotor"))),
                "rod" => assert!(has(LoadKind::Pin)),
                "slider" => assert!(has(LoadKind::Pin) && has(LoadKind::Friction)),
                "box" => assert!(has(LoadKind::Contact) && !has(LoadKind::Reaction), "{f:#?}"),
                _ => {}
            }
        }
    }
    assert_eq!(me::parts(&p.model).len(), 4, "the lid belongs to the box");
}

/// All that acts at points: a spring, a damper, a friction cable and a motor cable between two parts, motors at a
/// point (free and in the world's axes) and gravity compensation.
#[test]
fn forces_at_points_are_listed_once() {
    let xml = r#"<mujoco><worldbody><site name="w" pos="0 0 0"/>
      <body name="one" pos="-.2 0 1"><joint name="a" axis="0 1 0"/><geom size=".05" pos="0 0 -.6" contype="0" conaffinity="0"/><site name="a" pos=".02 0 -.5"/></body>
      <body name="two" pos=".2 0 1" gravcomp=".5"><joint name="b" axis="0 1 0" stiffness=".3"/><geom size=".05" pos="0 0 -.6" contype="0" conaffinity="0"/><site name="b" pos="0 .01 -.6" euler="10 20 30"/></body>
    </worldbody><tendon><spatial name="s" stiffness="5" damping=".4" frictionloss=".2" springlength=".1"><site site="a"/><site site="b"/></spatial></tendon>
    <actuator><motor name="pull" tendon="s" gear="2"/><motor name="jet" site="b" gear="1 2 3 .1 .2 .3"/><motor name="push" site="a" refsite="w" gear="0 0 1 0 0 0"/></actuator></mujoco>"#;
    let p = Plant::new(xml, "points", None, None, None).unwrap();
    assert!(!Equations::new(&p).unwrap().forces_ok, "a spring between turning parts has no simple formula");
    let mut m = Mechanics::new(&p);
    m.set(&Moment { t: 0.0, q: vec![0.4, -0.3], v: vec![1.0, 0.5], act: vec![], u: vec![0.7, 0.2, 0.4] });
    for (b, name) in me::parts(&p.model) {
        let f = m.free_body(b);
        let (ef, em) = f.errors();
        assert!(ef < 1e-9 && em < 1e-9, "{name}: {ef:e} {em:e} {f:#?}");
        assert!(f.loads.iter().all(|l| !l.what.contains("constraint") && !l.what.contains("coupling")), "{name}: {f:#?}");
        for k in [LoadKind::Spring, LoadKind::Damper, LoadKind::Friction, LoadKind::Input] {
            assert!(f.loads.iter().any(|l| l.kind == k), "{name}: {k:?}");
        }
    }
}

/// The copied Julia functions give MuJoCo's accelerations (skipped without Julia).
#[test]
fn julia_text_gives_the_same_accelerations() {
    let cfg = kinetuslab::julia::JuliaConfig::detect();
    if cfg.project.is_empty() {
        eprintln!("skipped: Julia or KinetusLab.jl not found");
        return;
    }
    let mut file = String::from("bad = 0\n");
    let mut n = 0;
    for p in all() {
        let Ok(e) = Equations::new(&p) else { continue };
        let mut r = Rand(21);
        let q: Vec<f64> = e.joints.iter().map(|_| r.next()).collect();
        let v: Vec<f64> = q.iter().map(|_| r.next()).collect();
        let u: Vec<f64> = e.inputs.iter().map(|_| r.next()).collect();
        // (the text has Coulomb friction, `acceleration` has not)
        let free = e.friction.iter().all(|f| *f == 0.0);
        if !free {
            continue;
        }
        let want = e.acceleration(&q, &v, &u);
        n += 1;
        let args = if u.is_empty() { format!("{q:?}, {v:?}") } else { format!("{q:?}, {v:?}, {u:?}") };
        file += &format!("module M{n}\n{}\nend\nlet a = M{n}.qdd({args}), w = {want:?}\n  if !(maximum(abs.(vec(a) .- w)) < 1e-8*max(1, maximum(abs.(w)))); global bad += 1; println(\"{}: \", a, w); end\nend\n",
                         e.julia(&p.name), p.name);
    }
    assert!(n > 25);
    file += "println(\"checked \", bad)\nexit(bad == 0 ? 0 : 1)\n";
    let path = std::env::temp_dir().join(format!("kinetus_mech_{}.jl", std::process::id()));
    std::fs::write(&path, file).unwrap();
    let out = std::process::Command::new(&cfg.julia).args(["--startup-file=no", "-O0"]).arg(&path).output().unwrap();
    let text = format!("{}{}", String::from_utf8_lossy(&out.stdout), String::from_utf8_lossy(&out.stderr));
    assert!(out.status.success(), "{}: {text}", path.display());
    let _ = std::fs::remove_file(&path);
    println!("{n} models: {text}");
}

fn mjcf(body: &str) -> Plant {
    Plant::new(&format!("<mujoco><compiler angle=\"radian\"/><option timestep=\"0.001\"/>{body}</mujoco>"), "test", None, None, None).unwrap()
}

/// The equations hold for a motor with a small force limit: they are those below the limit (bug hunt 2026-12-30: with a
/// limit under 1 N m the spring, the damping and the input left the equations).
#[test]
fn a_force_limit_leaves_the_equations_as_they_are() {
    for limit in ["", " forcerange=\"-0.5 0.5\"", " forcerange=\"-3 3\""] {
        let p = mjcf(&format!("<worldbody><body><joint name=\"j\" axis=\"0 0 1\" stiffness=\"0.3\" damping=\"0.02\"/><geom type=\"box\" size=\".1 .1 .1\" mass=\"1\"/></body></worldbody>
                               <actuator><motor name=\"tau\" joint=\"j\"{limit}/></actuator>"));
        let e = Equations::new(&p).unwrap();
        assert!(e.forces_ok && e.limited == !limit.is_empty(), "{limit}");
        assert!((c(&e.b[0][0], &[0], &[0], false) - 1.0).abs() < 1e-9 && (c(&e.s[0], &[1], &[0], false) - 0.3).abs() < 1e-9
                && (c(&e.d[0][0], &[0], &[0], false) - 0.02).abs() < 1e-9, "{limit}");
    }
}

/// A spring between two points along a slide is k x + c ẋ, however short it is, also between two frames that coincide.
#[test]
fn a_short_spring_along_a_slide_is_linear() {
    for (axis, d) in [("1 0 0", 0.3), ("1 0 0", 0.1), ("1 0 0", 0.03), ("0 0 1", 0.05), ("1 0 0", 0.0), ("0 1 0", 0.0), ("0 0 1", 0.0)] {
        let a: Vec<f64> = axis.split(' ').map(|x| x.parse::<f64>().unwrap() * d).collect();
        let p = mjcf(&format!("<worldbody><site name=\"w\"/><body pos=\"{} {} {}\"><joint name=\"x\" type=\"slide\" axis=\"{axis}\"/><geom type=\"box\" size=\".1 .1 .1\" mass=\"2\"/>
                               <site name=\"s\"/></body></worldbody><tendon><spatial stiffness=\"50\" damping=\"1.5\"><site site=\"w\"/><site site=\"s\"/></spatial></tendon>", a[0], a[1], a[2]));
        let e = Equations::new(&p).unwrap();
        assert!(e.forces_ok, "{axis} {d}");
        assert!((c(&e.s[0], &[1], &[0], false) - 50.0).abs() < 1e-6 && (c(&e.d[0][0], &[0], &[0], false) - 1.5).abs() < 1e-6, "{axis} {d}: {:?} {:?}", e.s, e.d);
        assert!(e.s[0].len() == 1 && e.d[0][0].len() == 1, "{axis} {d}: {:?} {:?}", e.s, e.d);
    }
}

/// A vertical axis has no gravity term, also when the frames before it are turned (the rounding was written as "+ 0 cos θ").
#[test]
fn a_turned_turntable_has_no_gravity_term() {
    let p = mjcf("<worldbody><body euler=\"1.5707963267948966 0 0\"><joint name=\"a\" axis=\"0 1 0\"/><geom type=\"box\" size=\".1 .1 .1\" pos=\"0.3 0 0\" mass=\"3\"/>
                  <body pos=\"0.5 0 0\"><joint name=\"b\" axis=\"0 1 0\"/><geom type=\"box\" size=\".05 .05 .05\" pos=\"0.2 0 0.1\" mass=\"0.01\"/></body></body></worldbody>");
    let e = Equations::new(&p).unwrap();
    assert!(e.g.iter().all(|g| g.is_empty()), "{:?}", e.g);
    // a small part on a horizontal axis keeps its own: 0.01 kg at 0.02 m under 100 kg
    let p = mjcf("<worldbody><body><joint name=\"a\" axis=\"0 0 1\"/><geom type=\"box\" size=\".1 .1 .1\" mass=\"100\"/>
                  <body pos=\"0.5 0 0\"><joint name=\"b\" axis=\"0 1 0\"/><geom type=\"sphere\" size=\".005\" pos=\"0.02 0 0\" mass=\"0.01\"/></body></body></worldbody>");
    let e = Equations::new(&p).unwrap();
    assert!((c(&e.g[1], &[0, 0], &[0, 1], false).abs() - 0.01 * 9.81 * 0.02).abs() < 1e-9, "{:?}", e.g);
}

/// Ball and free joints: their damping, spring and motors are loads of their own; the bearing of a ball carries no moment.
#[test]
fn ball_and_free_joints_show_their_forces() {
    let ball = mjcf("<worldbody><body><joint name=\"ball\" type=\"ball\" damping=\"0.05\" stiffness=\"0.4\"/><geom type=\"box\" size=\".1 .05 .02\" pos=\"0 0 -0.4\" mass=\"1\"/></body></worldbody>
                     <actuator><motor name=\"m1\" joint=\"ball\" gear=\"1 2 0\"/><motor name=\"m2\" jointinparent=\"ball\" gear=\"0 1 -1\"/></actuator>");
    let free = mjcf("<worldbody><body pos=\"0 0 1\"><joint name=\"r\" type=\"free\" damping=\"0.5\"/><geom type=\"box\" size=\".1 .05 .02\" pos=\"0.05 0 0\" mass=\"1\"/></body></worldbody>
                     <actuator><motor name=\"m1\" joint=\"r\" gear=\"0 0 1 0 0 0\"/><motor name=\"m2\" joint=\"r\" gear=\"0 0 0 0.1 0 0.2\"/><motor name=\"m3\" jointinparent=\"r\" gear=\"0 1 0 0 0.3 0\"/></actuator>");
    let air = Plant::new("<mujoco><option density=\"50\" viscosity=\"0.1\"/><worldbody><body pos=\"0 0 1\"><freejoint name=\"r\"/><geom type=\"box\" size=\".1 .05 .02\" mass=\"1\"/></body></worldbody></mujoco>", "air", None, None, None).unwrap();
    for (p, kinds) in [(&ball, vec![LoadKind::Input, LoadKind::Spring, LoadKind::Damper]), (&free, vec![LoadKind::Input, LoadKind::Damper]), (&air, vec![LoadKind::Other])] {
        let mut x = me::run(p, &vec![2.0; p.nu() * 200], 200, &p.zero_state());
        let mut m = Mechanics::new(p);
        let mut at = x.moments.remove(150);
        at.v.iter_mut().enumerate().for_each(|(i, v)| *v += [0.7, -1.1, 0.4, 2.0, 1.0, -0.5][i]);
        m.set(&at);
        let f = m.free_body(1);
        let (ef, em) = f.errors();
        assert!(ef < 1e-6 * f.max_force() && em < 1e-6 * f.max_force(), "{}: {ef} {em} {f:#?}", p.name);
        for k in kinds {
            assert!(f.loads.iter().any(|l| l.kind == k), "{k:?}: {f:#?}");
        }
        if let Some(r) = f.loads.iter().find(|l| l.kind == LoadKind::Reaction) {
            assert!(me::norm(r.moment) < 1e-7, "{r:?}");
        }
    }
    // the damping of the ball is −c ω
    let mut m = Mechanics::new(&ball);
    let mut at = me::run(&ball, &[0.0; 4], 2, &ball.zero_state()).moments.remove(0);
    at.v.copy_from_slice(&[2.0, 1.0, 0.5]);
    m.set(&at);
    let f = m.free_body(1);
    let d = f.loads.iter().find(|l| l.kind == LoadKind::Damper).unwrap();
    assert!((0..3).all(|i| (d.moment[i] + 0.05 * [2.0, 1.0, 0.5][i]).abs() < 1e-9), "{d:?}");
}

/// A start speed on every joint of a closed mechanism: none is left to follow (this crashed the program).
#[test]
fn a_closed_mechanism_with_every_speed_given() {
    let p = mjcf("<worldbody><body><joint name=\"a\" axis=\"0 0 1\"/><geom type=\"box\" size=\".1 .1 .1\" mass=\"1\"/></body><body pos=\"1 0 0\"><joint name=\"b\" axis=\"0 0 1\"/>
                  <geom type=\"box\" size=\".1 .1 .1\" mass=\"1\"/></body></worldbody><equality><joint joint1=\"a\" joint2=\"b\" polycoef=\"0 2 0 0 0\"/></equality>");
    let x = p.make_state(&[0.2, 0.3], &[1.0, 1.0]);
    let r = me::run(&p, &[], 5, &x);
    let v = &r.moments[0].v;
    assert!((v[0] - 2.0 * v[1]).abs() < 1e-6, "{v:?}");
}
