//! MuJoCo must agree with the analytical models taught in class.
//! Run with:  cargo test --release

use std::f64::consts::PI;
use std::sync::Arc;

use kinetuslab::core::{self, Plant};
use kinetuslab::linalg;
use kinetuslab::models::{self, Params};

fn plant(key: &str) -> Plant {
    Plant::from_system(models::system(key).unwrap(), &Params::new()).unwrap()
}

fn out_idx(p: &Plant, name: &str) -> usize {
    p.outputs.iter().position(|o| o.name == name).unwrap()
}

#[test]
fn models_compile() {
    for sd in models::systems() {
        let p = plant(sd.key);
        assert!(p.nu() >= 1, "{}", sd.key);
        assert_eq!(p.outputs[p.default_output].name, sd.default_output);
        let th = p.theory.as_ref().unwrap();
        assert_eq!(th.a.nrows(), p.nx, "{}", sd.key);
        for (name, _) in &th.outputs {
            out_idx(&p, name);
        }
    }
}

#[test]
fn linearisation_matches_theory() {
    for sd in models::systems() {
        let p = plant(sd.key);
        let lin = core::linearize(&p, &p.zero_state(), &[], 1e-6, true);
        let th = p.theory.as_ref().unwrap();
        // the linearisation is exact (continuous-time finite differences), actuator dynamics included;
        // 1e-4 leaves room for the hand models' geometry (e.g. the cart-pole's rod, 2e-5)
        let (rtol, atol) = (1e-4, 1e-6);
        let sa = th.a.abs().max().max(1.0);
        for (x, y) in lin.a.iter().zip(th.a.iter()) {
            assert!((x - y).abs() <= atol * sa + rtol * y.abs(), "{}: A {} vs {}\n{}\n{}", sd.key, x, y, lin.a, th.a);
        }
        let sb = th.b.abs().max().max(1.0);
        for (x, y) in lin.b.iter().zip(th.b.iter()) {
            assert!((x - y).abs() <= atol * sb + rtol * y.abs(), "{}: B {} vs {}", sd.key, x, y);
        }
        for (name, crow) in &th.outputs {
            let i = out_idx(&p, name);
            for (x, y) in lin.c.row(i).iter().zip(crow) {
                assert!((x - y).abs() < 1e-4 + rtol * y.abs(), "{}: C[{name}] {x} vs {y}", sd.key);
            }
        }
    }
}

#[test]
fn step_responses_match_theory() {
    for key in ["mass_damper", "msd", "two_mass", "dc_motor", "pendulum"] {
        let sd = models::system(key).unwrap();
        let p = plant(key);
        let n = (sd.sim_time / p.dt) as usize;
        let t: Vec<f64> = (0..n).map(|i| i as f64 * p.dt).collect();
        let amp = if key == "pendulum" { 0.2 } else { sd.step_amplitude };
        let u = core::make_input("Step", &t, amp, 0.0, 1.0, p.dt);
        let res = p.simulate(&u, n, &p.zero_state());
        let y = res.col(p.default_output);
        let th = p.theory.as_ref().unwrap();
        let c = nalgebra::DVector::from_vec(th.output(sd.default_output).unwrap().to_vec());
        let b = th.b.column(0).into_owned();
        let y_th = core::linear_response(&th.a, &b, &c, 0.0, &t, &u, &[]);
        let ymax = y_th.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        let err = y.iter().zip(&y_th).fold(0.0f64, |m, (a, b)| m.max((a - b).abs())) / ymax;
        let tol = if key == "pendulum" { 0.03 } else { 0.01 };
        assert!(err < tol, "{key}: relative error {err}");
    }
}

#[test]
fn msd_metrics_identify_parameters() {
    let p = plant("msd");
    let n = (6.0 / p.dt) as usize;
    let t: Vec<f64> = (0..n).map(|i| i as f64 * p.dt).collect();
    let res = p.simulate(&core::make_input("Step", &t, 5.0, 0.0, 1.0, p.dt), n, &p.zero_state());
    let m = core::step_metrics(&t, &res.col(p.default_output), None, None, 0.0);
    let th = p.theory.as_ref().unwrap();
    assert!((m.zeta_est.unwrap() - th.info("zeta").unwrap()).abs() < 0.01);
    assert!((m.wn_est.unwrap() - th.info("wn").unwrap()).abs() / th.info("wn").unwrap() < 0.01);
    assert!((m.final_value.unwrap() - 5.0 * th.info("K").unwrap()).abs() < 1e-3);
}

#[test]
fn frequency_response_matches_bode() {
    let p = plant("msd");
    let th = p.theory.as_ref().unwrap();
    let (num, den) = linalg::ss2tf(&th.a, &th.b.column(0).into_owned(),
                                   &nalgebra::DVector::from_vec(th.output("position").unwrap().to_vec()), 0.0);
    let x0 = p.zero_state();
    for w in [1.0, th.info("wn").unwrap(), 20.0] {
        let fp = core::frequency_point(&p, &x0, 0, p.default_output, w, 1.0, 8.0, 4.0, 6.0);
        let (mag, ph) = core::bode_tf(&num, &den, &[w]);
        assert!((fp.gain - mag[0]).abs() / mag[0] < 0.01, "w={w}: {} vs {}", fp.gain, mag[0]);
        assert!((core::unwrap_deg(Some(ph[0]), fp.phase_deg) - ph[0]).abs() < 1.0);
        assert!(fp.r2 > 0.999);
    }
}

#[test]
fn cartpole_upright_unstable_hanging_stable() {
    let p = plant("cartpole");
    let up = core::linearize(&p, &p.zero_state(), &[], 1e-6, true);
    assert!(up.poles().iter().map(|z| z.re).fold(f64::MIN, f64::max) > 1.0);
    let down = core::linearize(&p, &p.make_state(&[0.0, PI], &[]), &[], 1e-6, true);
    assert!(down.poles().iter().map(|z| z.re).fold(f64::MIN, f64::max) < 1e-3);
    assert!(down.qacc_norm < 1e-6);
    // transfer function F -> theta matches the hand derivation: -1/(Ml) s² / (s⁴ + b/M s³ - (M+m)g/(Ml) s² - b g/(Ml) s)
    let (num, den) = up.tf(0, out_idx(&p, "pole_angle"));
    assert_eq!(num.len(), 3, "{num:?}");
    assert!((num[0] + 1.0 / 0.6).abs() < 1e-2, "{num:?}");
    assert!((den[2] + 1.2 * 9.81 / 0.6).abs() < 0.05, "{den:?}");
}

#[test]
fn pid_closed_loop_msd() {
    let p = Arc::new(plant("msd"));
    let pid = core::Pid::new(200.0, 400.0, 20.0, 200.0);
    let mut sim = core::ClosedLoopSim::new(p.clone(), &p.zero_state(), 0, p.default_output, pid.clone(), p.dt);
    let mut tr = core::LoopTrace::default();
    sim.advance((4.0 / p.dt) as usize, &|_| 0.1, &|_| 0.0, &mut tr);
    assert!((tr.y.last().unwrap() - 0.1).abs() < 1e-3, "{}", tr.y.last().unwrap());
    let lin = core::linearize(&p, &p.zero_state(), &[], 1e-6, true);
    let (n, d) = lin.tf(0, p.default_output);
    assert!(core::closed_loop_poles(&n, &d, &pid).iter().all(|z| z.re < 0.0));
}

#[test]
fn open_loop_and_disturbances_msd() {
    let p = Arc::new(plant("msd"));
    let n = (8.0 / p.dt) as usize;
    let run = |open: bool, dout: f64| {
        let pid = core::Pid::new(200.0, 400.0, 20.0, 200.0);
        let mut sim = core::ClosedLoopSim::new(p.clone(), &p.zero_state(), 0, p.default_output, pid, p.dt);
        sim.open_loop = open;
        let mut tr = core::LoopTrace::default();
        sim.advance_io(n, &|t| if t < 0.5 { 0.0 } else { 0.1 }, &|_| 0.0, &|_| dout, &mut tr);
        tr
    };
    // open loop: the actuator gets the reference itself, u = r; the output settles at the static gain times r
    let a = run(true, 0.0);
    assert!(a.u.iter().zip(&a.r).all(|(u, r)| u == r));
    let lin = core::linearize(&p, &p.zero_state(), &[0.0], 1e-6, true);
    let (num, den) = lin.tf(0, p.default_output);
    let gain = num.last().unwrap() / den.last().unwrap();
    assert!((a.y.last().unwrap() - 0.1 * gain).abs() < 1e-3 * gain.abs().max(1.0), "{} vs {}", a.y.last().unwrap(), 0.1 * gain);
    // an output disturbance only shifts the measurement in open loop
    let b = run(true, 0.05);
    assert!((b.y.last().unwrap() - a.y.last().unwrap() - 0.05).abs() < 1e-9);
    // closed loop with integral action: the measured y (with the offset) goes to r, so the plant sits at r - 0.05
    let c = run(false, 0.05);
    assert!((c.y.last().unwrap() - 0.1).abs() < 1e-3, "{}", c.y.last().unwrap());
}

#[test]
fn custom_xml_without_sensors() {
    let xml = r#"<mujoco><worldbody><body><joint name="h" type="hinge" axis="0 1 0" damping="0.1"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.5" size="0.02"/></body></worldbody>
      <actuator><motor joint="h"/></actuator></mujoco>"#;
    let p = Plant::new(xml, "custom", None, None, None).unwrap();
    assert_eq!(p.output_names(), vec!["q(h)", "qdot(h)"]);
    let x0 = p.make_state(&[0.5], &[]);
    let res = p.simulate(&vec![0.0; 500], 500, &x0);
    assert!((res.col(0)[0] - 0.5).abs() < 1e-12);
    assert!(res.col(0)[499] < 0.5);
}

#[test]
fn outputs_listed_once() {
    // F153: a joint measured by a jointpos / jointvel sensor is not listed again as q(j) / qdot(j)
    let xml = r#"<mujoco><worldbody><body><joint name="h" type="hinge" axis="0 1 0" damping="0.1"/>
      <geom type="capsule" fromto="0 0 0 0 0 -0.5" size="0.02"/></body></worldbody>
      <actuator><motor joint="h"/></actuator>
      <sensor><jointpos name="angle" joint="h"/></sensor></mujoco>"#;
    let p = Plant::new(xml, "custom", None, None, None).unwrap();
    assert_eq!(p.output_names(), vec!["angle", "qdot(h)"]);
    // an old saved name finds the sensor that now measures it
    assert_eq!(p.output_index("q(h)"), Some(0));
    assert_eq!(p.output_index("qdot(h)"), Some(1));
    assert_eq!(p.output_index("nonsense"), None);
    let full = xml.replace(r#"<jointpos name="angle" joint="h"/>"#, r#"<jointpos name="angle" joint="h"/><jointvel name="rate" joint="h"/>"#);
    let p = Plant::new(&full, "custom", None, None, None).unwrap();
    assert_eq!(p.output_names(), vec!["angle", "rate"]);
    assert_eq!(p.output_index("qdot(h)"), Some(1));
    // every built-in system: no name twice
    for name in ["msd", "pendulum", "cartpole", "furuta", "two_mass"] {
        let p = plant(name);
        let n = p.output_names();
        let mut u = n.clone();
        u.sort();
        u.dedup();
        assert_eq!(u.len(), n.len(), "{name}: {n:?}");
    }
}

#[test]
fn bad_xml_reports_error() {
    assert!(Plant::new("<mujoco><worldbody><body><geom type='nonsense'/></body></worldbody></mujoco>", "x", None, None, None).is_err());
}

#[test]
fn furuta_upright_unstable_hanging_stable() {
    let p = plant("furuta");
    let up = core::linearize(&p, &p.zero_state(), &[], 1e-6, true);
    assert!(up.poles().iter().map(|z| z.re).fold(f64::MIN, f64::max) > 1.0);
    let down = core::linearize(&p, &p.make_state(&[0.0, PI], &[]), &[], 1e-6, true);
    assert!(down.poles().iter().map(|z| z.re).fold(f64::MIN, f64::max) < 1e-3);
    assert!(down.qacc_norm < 1e-6);
    // the unstable pole is the one derived by hand: sqrt(m g l (J + m r²) / det M)
    let (j, r, m, l): (f64, f64, f64, f64) = (0.01, 0.3, 0.1, 0.3);
    let (m11, m12, m22) = (j + m * r * r, m * r * l, m * l * l);
    let expect = (m * 9.81 * l * m11 / (m11 * m22 - m12 * m12)).sqrt();
    let fast = up.poles().iter().map(|z| z.re).fold(f64::MIN, f64::max);
    assert!((fast - expect).abs() < 0.05 * expect, "{fast} vs {expect}");
}

#[test]
fn masses_mimo_sizes_match_theory() {
    let sd = models::system("masses").unwrap();
    for (n, ni, no) in [(1.0, 1.0, 1.0), (4.0, 3.0, 2.0), (6.0, 6.0, 6.0), (2.0, 5.0, 1.0)] {
        let mut pr = sd.defaults();
        pr.insert("N", n);
        pr.insert("n_in", ni);
        pr.insert("n_out", no);
        let p = Plant::from_system(sd, &pr).unwrap();
        let (nn, nin, nout) = models::masses_dims(&pr);
        assert_eq!(p.nu(), nin);
        assert_eq!(p.nx, 2 * nn);
        let th = p.theory.as_ref().unwrap();
        assert_eq!(th.outputs.len(), nout);
        let lin = core::linearize(&p, &p.zero_state(), &[], 1e-6, true);
        for (x, y) in lin.a.iter().zip(th.a.iter()).chain(lin.b.iter().zip(th.b.iter())) {
            assert!((x - y).abs() <= 2e-3 * th.a.abs().max().max(1.0) + 5e-3 * y.abs(), "N={n}: {x} vs {y}");
        }
    }
}

#[test]
fn speed_transfer_functions_are_minimal() {
    // the s = 0 pole of the position state cancels in a speed output (analytical and MuJoCo)
    for (key, out, order) in [("mass_damper", "velocity", 1), ("dc_motor", "speed", 2)] {
        let p = plant(key);
        let th = p.theory.as_ref().unwrap();
        let i = out_idx(&p, out);
        let b = th.b.column(0).into_owned();
        let c = nalgebra::DVector::from_column_slice(th.output(out).unwrap());
        let (n, d) = linalg::ss2tf_min(&th.a, &b, &c, 0.0);
        assert_eq!(d.len() - 1, order, "{key} analytical den {d:?}");
        assert!(linalg::roots(&d).iter().all(|z| z.re < -1e-3), "{key}: pole at 0 left {d:?}");
        let lin = core::linearize(&p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true);
        let (nl, dl) = lin.tf_min(0, i);
        assert_eq!(dl.len() - 1, order, "{key} MuJoCo den {dl:?} num {nl:?}");
        // same DC gain
        let g = |n: &[f64], d: &[f64]| n[n.len() - 1] / d[d.len() - 1];
        assert!((g(&n, &d) - g(&nl, &dl)).abs() < 0.02 * g(&n, &d).abs(), "{key}: {} vs {}", g(&n, &d), g(&nl, &dl));
    }
    // a genuine pole at 0 stays (angle output of the DC motor), and nothing cancels without a match
    let (n, d) = linalg::minreal(&[1.0], &[1.0, 3.0, 0.0], 1e-4);
    assert_eq!((n, d), (vec![1.0], vec![1.0, 3.0, 0.0]));
    let (n, d) = linalg::minreal(&[2.0, 2.0], &[1.0, 3.0, 2.0], 1e-4); // 2(s+1)/((s+1)(s+2))
    assert!(n.len() == 1 && (n[0] - 2.0).abs() < 1e-9 && d.len() == 2 && (d[1] - 2.0).abs() < 1e-9, "{n:?} {d:?}");
}


/// A, B of the model at physics step `dt` (the XML's timestep replaced).
fn lin_at(xml: &str, dt: f64) -> core::LinearModel {
    let p = Plant::new(&core::with_timestep(xml, dt), "x", None, None, None).unwrap();
    core::linearize(&p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true)
}

fn close(x: f64, want: f64, rel: f64, what: &str) {
    assert!((x - want).abs() <= rel * want.abs().max(1.0), "{what}: {x} vs {want}");
}

#[test]
fn dc_motor_linearisation_is_exact_at_any_step() {
    // filterexact activation with actearly: A33 = −1/τe, B[ω] = 0, B[i] = 1/τe at 1 ms and 10 ms
    let p = plant("dc_motor");
    let th = p.theory.as_ref().unwrap();
    for dt in [0.001, 0.01] {
        let lin = lin_at(&p.xml, dt);
        for i in 0..3 {
            for j in 0..3 {
                close(lin.a[(i, j)], th.a[(i, j)], 1e-6, &format!("dt {dt}: A[{i},{j}]"));
            }
            close(lin.b[(i, 0)], th.b[(i, 0)], 1e-6, &format!("dt {dt}: B[{i}]"));
        }
        assert_eq!(lin.b[(1, 0)], 0.0, "dt {dt}: no direct path from the voltage to the acceleration");
        // Ad, Bd are the zero-order hold of (A, B)
        let (ad, bd) = core::zoh(&lin.a, &lin.b, dt);
        assert!((&ad - &lin.ad).abs().max() < 1e-12 && (&bd - &lin.bd).abs().max() < 1e-12);
    }
}

#[test]
fn rotor_pole_is_exact_with_implicit_damping() {
    // J = 0.01, b = 0.1: G = 100/(s + 10). The old matrix-log route gave 99.5/(s + 9.95) at 1 ms.
    let xml = r#"<mujoco><option timestep="0.001" integrator="implicitfast" gravity="0 0 0"/>
      <worldbody><body><joint name="th" type="hinge" axis="0 0 1" damping="0.1"/>
        <inertial pos="0 0 0" mass="1" diaginertia="0.01 0.01 0.01"/></body></worldbody>
      <actuator><motor name="tau" joint="th"/></actuator>
      <sensor><jointvel name="w" joint="th"/></sensor></mujoco>"#;
    for dt in [0.001, 0.01] {
        let lin = lin_at(xml, dt);
        close(lin.a[(1, 1)], -10.0, 1e-6, &format!("dt {dt}: pole"));
        close(lin.b[(1, 0)], 100.0, 1e-6, &format!("dt {dt}: gain"));
    }
}

#[test]
fn msd_linearisation_is_exact_with_a_large_step() {
    let p = plant("msd");
    let th = p.theory.as_ref().unwrap();
    let lin = lin_at(&p.xml, 0.01);
    for (x, y) in lin.a.iter().zip(th.a.iter()) {
        close(*x, *y, 1e-6, "msd A");
    }
    for (x, y) in lin.b.iter().zip(th.b.iter()) {
        close(*x, *y, 1e-6, "msd B");
    }
}

/// WP6: axis labels carry units taken from the sensor / joint / actuator types.
#[test]
fn output_and_input_units() {
    let lbl = |key: &str| {
        let p = plant(key);
        let o: Vec<String> = (0..p.outputs.len()).map(|i| p.output_label(i)).collect();
        let u: Vec<String> = (0..p.nu()).map(|i| p.input_label(i)).collect();
        (o, u)
    };
    let (o, u) = lbl("msd");
    assert!(o.contains(&"position [m]".to_string()), "{o:?}");
    assert!(o.contains(&"velocity [m/s]".to_string()), "{o:?}");
    assert_eq!(u, vec!["force [N]".to_string()]);
    let (o, u) = lbl("pendulum");
    assert!(o.iter().any(|s| s == "angle [rad]"), "{o:?}");
    assert!(o.iter().any(|s| s == "angular_velocity [rad/s]"), "{o:?}");
    assert_eq!(u, vec!["torque [N·m]".to_string()]);
    let (_, u) = lbl("dc_motor");
    assert_eq!(u, vec!["voltage [V]".to_string()]);
}

/// WP7: the DC motor has back-EMF: Ω/V = (K/R)/((τe s + 1)(J s + b + K²/R)).
#[test]
fn dc_motor_has_back_emf() {
    let sd = models::system("dc_motor").unwrap();
    let pr = Params::new();
    let val = |k: &str| sd.params.iter().find(|q| q.key == k).unwrap().default;
    let (j, b, r, k, te) = (val("J"), val("b"), val("R"), val("K"), val("tau_e"));
    let p = Plant::from_system(sd, &pr).unwrap();
    let w = out_idx(&p, "speed");
    // steady speed at 1 V: K/(R b + K²)
    let n = (12.0 / p.dt) as usize;
    let res = p.simulate(&vec![1.0; n], n, &p.zero_state());
    let wss = *res.col(w).last().unwrap();
    let want = k / (r * b + k * k);
    assert!((wss - want).abs() < 1e-4 * want, "ω_ss {wss} vs {want}");
    // the poles: 0, −(b + K²/R)/J, −1/τe (MuJoCo's linearisation)
    let lin = core::linearize(&p, &p.zero_state(), &[0.0], 1e-6, true);
    let mut poles: Vec<f64> = lin.poles().iter().map(|z| z.re).collect();
    poles.sort_by(|a, b| a.total_cmp(b));
    let mut want_p = vec![-1.0 / te, -(b + k * k / r) / j, 0.0];
    want_p.sort_by(|a, b| a.total_cmp(b));
    for (x, y) in poles.iter().zip(&want_p) {
        assert!((x - y).abs() <= 0.005 * y.abs().max(1e-3), "poles {poles:?} vs {want_p:?}");
    }
    // the measured Bode point at 1 rad/s
    let fp = core::frequency_point(&p, &p.zero_state(), 0, w, 1.0, 1.0, 8.0, 4.0, 6.0);
    let s = num_complex::Complex64::new(0.0, 1.0);
    let g = (k / r) / ((s * te + 1.0) * (s * j + b + k * k / r));
    assert!((fp.gain - g.norm()).abs() < 0.01 * g.norm(), "|G(j1)| {} vs {}", fp.gain, g.norm());
    // and the analytical model says the same
    let th = p.theory.as_ref().unwrap();
    for (x, y) in lin.a.iter().zip(th.a.iter()) {
        assert!((x - y).abs() <= 1e-6 * y.abs().max(1.0), "A {x} vs {y}");
    }
}

#[test]
fn loop_margins_msd_pid() {
    let p = plant("msd");
    let lin = core::linearize(&p, &p.zero_state(), &[], 1e-6, true);
    let (gn, gd) = lin.tf_min(0, p.default_output);
    let (cn, cd) = core::Pid::new(100.0, 150.0, 8.0, 100.0).tf();
    let (ln, ld) = (linalg::polymul(&cn, &gn), linalg::polymul(&cd, &gd));
    let (m, _) = core::loop_margins(&ln, &ld, 0.0);
    let (md, _) = core::loop_margins(&ln, &ld, 0.001);
    // ControlSystemsBase `margin(L, w)` and `margin(L*delay(0.001), w)` (examples env, computed once)
    let near = |x: Option<f64>, y: f64, tol: f64| assert!((x.unwrap() - y).abs() < tol, "{x:?} vs {y}");
    assert!(m.gm_db.is_none() && m.w_pc.is_none(), "{m:?}"); // the phase never reaches -180 deg: gm = Inf
    near(m.pm_deg, 48.20130489623719, 0.1);
    near(m.w_gc, 12.6751144083408, 1e-3);
    near(md.gm_db, 40.18525757602261, 0.1);
    near(md.w_pc, 295.202383717575, 1e-2);
    near(md.pm_deg, 47.47507433579378, 0.1);
    near(md.w_gc, 12.675114408340795, 1e-3);
}

// WP14 (F84): a PI (Kd = 0) has no derivative filter, so no fictitious pole at −N
#[test]
fn pi_controller_has_no_filter_pole() {
    let (n, d) = core::Pid::new(2.0, 4.0, 0.0, 100.0).tf();
    assert_eq!((n, d), (vec![2.0, 4.0], vec![1.0, 0.0]));
    // DC motor speed loop Ω/V = 100/(s² + 22.25 s + 45) with PI 2 + 4/s: three poles (MATLAB feedback)
    let mut p = core::closed_loop_poles(&[100.0], &[1.0, 22.25, 45.0], &core::Pid::new(2.0, 4.0, 0.0, 100.0));
    assert_eq!(p.len(), 3, "{p:?}");
    p.sort_by(|a, b| a.re.total_cmp(&b.re));
    assert!((p[0].re + 10.15).abs() < 0.01 && (p[0].im.abs() - 10.12).abs() < 0.01, "{p:?}");
    assert!((p[2].re + 1.947).abs() < 0.002 && p[2].im.abs() < 1e-9, "{p:?}");
}

/// The cart-pole PID loop of the MATLAB tester's report: θ/F and C = −60 − 20/s − 8 s/(s/100 + 1).
fn cartpole_loop() -> (Vec<f64>, Vec<f64>) {
    let (gn, gd) = (vec![-1.6666, 0.0], vec![1.0, 0.1, -19.62, -1.635]);
    let (cn, cd) = core::Pid::new(-60.0, -20.0, -8.0, 100.0).tf();
    (linalg::polymul(&cn, &gn), linalg::polymul(&cd, &gd))
}

// WP14 (F83): of several phase crossovers, the GM closest to 0 dB (MATLAB margin), all listed
#[test]
fn gain_margin_is_the_one_closest_to_0db() {
    let (ln, ld) = cartpole_loop();
    let (m, f) = core::loop_margins(&ln, &ld, 0.02); // Ts = 40 ms: delay Ts/2
    let gm = m.gm_db.unwrap();
    assert!((gm - 11.56).abs() < 0.2, "{m:?} {:?}", f.crossings);
    assert!((m.w_pc.unwrap() - 48.8).abs() < 0.5, "{m:?}");
    assert!(f.crossings.iter().any(|c| !c.gain_crossover && (c.value + 13.24).abs() < 0.2), "{:?}", f.crossings);
}

// WP14 (F83): the phase margin is wrapped into (−180°, 180°] (ControlSystemsBase gives 415°)
#[test]
fn phase_margin_is_wrapped() {
    let (ln, ld) = cartpole_loop();
    let (m, f) = core::loop_margins(&ln, &ld, 0.0005);
    let pm = m.pm_deg.unwrap();
    assert!((pm - 55.49).abs() < 0.3, "{m:?} {:?}", f.crossings);
    assert!(f.crossings.iter().all(|c| !c.gain_crossover || (c.value > -180.0 && c.value <= 180.0)));
    assert_eq!(core::wrap_deg(415.49).round(), 55.0);
    assert_eq!(core::wrap_deg(-180.0), 180.0);
}

// WP14 (F85): step metrics only against a steady state; the linear model's like MATLAB stepinfo
#[test]
fn step_metrics_wait_for_settling() {
    use core::Settle;
    let (num, den) = (vec![2.0], vec![1.0, 0.5, 9.81]); // the damped pendulum, 2 N·m step
    let (s, m, need) = core::linear_step(&num, &den, 1.0);
    let m = m.unwrap();
    assert_eq!(s, Settle::Settled);
    let near = |x: Option<f64>, y: f64, tol: f64| assert!((x.unwrap() - y).abs() < tol, "{x:?} vs {y}");
    near(m.overshoot_pct, 77.7, 0.3);
    near(m.rise_time, 0.34675, 0.002); // exact 10–90 % rise (the report's 0.351 s came from a coarse grid)
    near(m.settling_time, 15.3, 0.2);
    near(m.final_value, 2.0 / 9.81, 1e-9);
    near(need, 16.0, 0.01); // 4/σ, σ = 0.25
    let (a, b, c, d) = core::tf2ss(&num, &den).unwrap();
    let sample = |tend: f64| {
        let t: Vec<f64> = (0..=(tend * 1000.0) as usize).map(|i| i as f64 * 1e-3).collect();
        let y = core::linear_response(&a, &b, &c, d, &t, &vec![1.0; t.len()], &[0.0, 0.0]);
        core::step_metrics(&t, &y, Some(0.0), None, 0.0)
    };
    assert_eq!(sample(8.0).settle, Settle::NotSettled);
    let long = sample(40.0);
    assert_eq!(long.settle, Settle::Settled);
    near(long.overshoot_pct, 77.7, 0.5);
    // mass-spring-damper 1/(s² + 2 s + 20): MATLAB stepinfo 48.6 %
    near(core::linear_step(&[1.0], &[1.0, 2.0, 20.0], 1.0).1.unwrap().overshoot_pct, 48.6, 0.3);
    assert_eq!(core::linear_step(&[1.0], &[1.0, -1.0], 1.0).0, Settle::Unstable);
    assert_eq!(core::linear_step(&[1.0], &[1.0, 1.0, 0.0], 1.0).0, Settle::Integrator);
    // a speed output whose model has the position state: the s = 0 pole cancels, it settles
    assert_eq!(core::linear_step(&[100.0, 0.0], &[1.0, 22.25, 45.0, 0.0], 1.0).0, Settle::Settled);
}

// WP14 (F86): the Frequency page's DC gain and the true resonance (not the largest grid point)
#[test]
fn frequency_page_peak_and_dc_gain() {
    let (w, g) = core::resonance(&[1.0], &[1.0, 2.0, 20.0], 0.2, 100.0).unwrap();
    assert!((w - 18f64.sqrt()).abs() < 0.005 && (g + 18.81).abs() < 0.02, "{w} {g}");
    assert!((core::dc_gain(&[100.0], &[1.0, 22.25, 45.0]).unwrap() - 2.2222).abs() < 1e-3);
    assert!(core::dc_gain(&[1.0], &[1.0, 1.0, 0.0]).is_none());
    assert!(core::resonance(&[1.0], &[1.0, 1.0], 0.1, 10.0).is_none()); // first order: no peak
    // an integrator with a swing mode at 5 rad/s (a crane): the largest |G| is at ω_min, the peak is still found
    let (w, _) = core::resonance(&[1.0], &[1.0, 0.2, 25.0, 0.0], 0.1, 100.0).unwrap();
    assert!((w - 5.0).abs() < 0.02, "{w}");
    assert!(core::resonance(&[1.0], &[1.0, 1.0, 0.0], 0.1, 10.0).is_none()); // a plain integrator: none
}

// WP24 (F131): MuJoCo resets a run whose accelerations blow up (its clock jumps back to 0): the
// simulation stops at the last good sample instead of running on from t = 0
#[test]
fn divergence_stops_the_run() {
    let xml = "<mujoco><option timestep='0.001'/><worldbody><body><joint name='s' type='slide' axis='1 0 0'/>               <geom type='sphere' size='0.01' mass='1e-6'/></body></worldbody>               <actuator><motor name='m' joint='s'/></actuator></mujoco>";
    let p = Plant::new(xml, "tiny", None, None, None).unwrap();
    let n = 1000;
    let u: Vec<f64> = (0..n).map(|i| if i < 50 { 0.0 } else { 1e9 }).collect();
    let res = p.simulate(&u, n, &p.zero_state());
    let td = res.diverged_at.expect("the run diverges");
    assert!((td - 0.05).abs() < 1e-9, "{td}");
    assert_eq!(res.t.len(), 51);
    assert!(res.t.windows(2).all(|w| w[1] > w[0]));
    assert_eq!(res.qpos.len(), 51 * res.nq);
    // a stable run is unchanged: all samples, no divergence
    let msd = plant("msd");
    let r = msd.simulate(&vec![1.0; 500], 500, &msd.zero_state());
    assert!(r.diverged_at.is_none() && r.t.len() == 500);
    // the Frequency page's point reports it too
    let fp = core::frequency_point(&p, &p.zero_state(), 0, 0, 10.0, 1e9, 1.0, 1.0, 0.0);
    assert!(fp.diverged_at.is_some());
}

#[test]
fn mujoco_errors_are_explained() {
    let err = |x: &str| Plant::new(x, "x", None, None, None).err().unwrap();
    let cases = [
        ("<mujoco><worldbody><body name='link'><joint type='hinge'/></body></worldbody></mujoco>",
         "Body 'link' moves (it has a joint) but has no mass: add a geom"),
        ("<mujoco><worldbody><body><geom type='nonsense' size='.1'/></body></worldbody></mujoco>", "'nonsense' is not one of the allowed values"),
        ("<mujoco><worldbody><body><geom size='.1' colour='1 0 0 1'/></body></worldbody></mujoco>", "no attribute 'colour'"),
        ("<mujoco><worldbody><body><geom size='.1'></body></worldbody></mujoco>", "not well formed (line 1)"),
        ("<mujoco><worldbody><bodyy/></worldbody></mujoco>", "does not know the element <bodyy>"),
        ("<mujoco><worldbody><body name='a'><geom size='.1'/></body><body name='a'><geom size='.1'/></body></worldbody></mujoco>", "called 'a'"),
        ("<mujoco><worldbody><body><joint name='j'/><geom size='.1'/></body></worldbody><actuator><motor joint='jj'/></actuator></mujoco>", "acts on 'jj'"),
        ("<mujoco><asset><mesh file='nothere.stl'/></asset><worldbody/></mujoco>", "'nothere.stl' was not found"),
        ("<mujoco><worldbody><body><joint/><inertial pos='0 0 0' mass='1' diaginertia='1 1 5'/></body></worldbody></mujoco>", "not physical"),
        ("<mujoco><worldbody><body><geom size='abc'/></body></worldbody></mujoco>", "value of 'size' is not a number"),
        ("<mujoco><worldbody><body><joint/><geom type='box' size='0 0 0'/></body></worldbody></mujoco>", "zero or negative"),
    ];
    for (xml, want) in cases {
        let e = err(xml);
        assert!(e.contains(want), "{want:?} not in {e:?}");
        assert!(e.contains("\nMuJoCo: "), "the original message follows: {e}");
    }
    assert!(!err(cases[0].0).lines().next().unwrap().contains("mjMINVAL"), "the first line is plain");
}

// WP20 (F113): the exact sampled loop, ZOH plant and the PID as simulated, against
// ControlSystemsBase: c2d(ss(G), Ts, :zoh), C = Kp + Ki Ts/(z−1) + Kd (z−1)/((Tf+Ts) z − Tf), L = C*Gd.
// CSB's `margin` interpolates on its frequency grid (|L| = 0.99904 at its "gain crossover"), so the
// pinned values are the exact crossings, checked with CSB `freqresp(L, w)`: |L| = 1 ± 1e-9 and
// Im L ≈ 1e-13 there; `margin`'s own numbers agree to 0.01.
#[test]
fn discrete_margins_match_c2d() {
    let (gn, gd) = (vec![1.0], vec![1.0, 2.0, 20.0]); // msd, m = 1, c = 2, k = 20
    let pid = core::Pid::new(100.0, 150.0, 8.0, 100.0);
    let near = |x: Option<f64>, y: f64, tol: f64| assert!((x.unwrap() - y).abs() < tol, "{x:?} vs {y}");
    let d1 = core::discrete_loop(&gn, &gd, &pid, 0.001).unwrap();
    near(d1.m.gm_db, 46.001815608636264, 1e-4);
    near(d1.m.w_pc, 408.03757797082426, 1e-3);
    near(d1.m.pm_deg, 47.67581329310252, 1e-4);
    near(d1.m.w_gc, 12.692654477886437, 1e-5);
    near(d1.m.gm_db, 46.00306912737913, 0.01); // CSB margin
    near(d1.m.pm_deg, 47.684370332176115, 0.01);
    let d50 = core::discrete_loop(&gn, &gd, &pid, 0.05).unwrap();
    near(d50.m.gm_db, 7.802397356045904, 1e-4);
    near(d50.m.w_pc, 23.317750298883556, 1e-4);
    near(d50.m.pm_deg, 20.170174497690738, 1e-4);
    near(d50.m.w_gc, 13.199144991361166, 1e-5);
    near(d50.m.gm_db, 7.802027158489755, 0.01); // CSB margin
    near(d50.m.pm_deg, 20.165009983687554, 0.01);
    // the z-poles (CSB, minreal of the closed loop): 0.9176, 0.99522 ± 0.0098j, 0.99861 at 1 ms
    let mut z = d1.poles_z.clone();
    z.sort_by(|a, b| a.re.total_cmp(&b.re).then(a.im.total_cmp(&b.im)));
    assert_eq!(z.len(), 4, "{z:?}");
    for (a, b) in z.iter().zip([(0.9176116251032589, 0.0), (0.9952194478444805, -0.009798973796144805),
                                (0.9952194478444805, 0.009798973796144805), (0.9986090469309801, 0.0)]) {
        assert!((a.re - b.0).abs() < 1e-6 && (a.im - b.1).abs() < 1e-6, "{z:?}");
    }
    // mapped back with s = ln z / Ts: the slow poles within 1 % of the continuous loop's; the fast
    // one is moved by the backward-Euler derivative filter (N·Ts = 0.1): within 10 %
    let cont = core::closed_loop_poles(&gn, &gd, &pid);
    for s in d1.poles_s() {
        let c = cont.iter().min_by(|a, b| (*a - s).norm().total_cmp(&(*b - s).norm())).unwrap();
        let tol = if c.norm() < 20.0 { 0.01 } else { 0.10 };
        assert!((s - c).norm() < tol * c.norm(), "{s} vs {c}");
    }
    assert!(d1.stable() && d50.stable());
    // a too slow controller: Ts = 0.2 s makes this loop unstable
    let d200 = core::discrete_loop(&gn, &gd, &pid, 0.2).unwrap();
    assert!(!d200.stable(), "{:?}", d200.poles_z);
}

// WP28 (F161): the cart-pole's sampled margins at Ts = 1 ms (MATLAB c2d + margin; a z-domain
// minreal used to cancel the plant zero at z = 1 against the slow pole near it)
#[test]
fn discrete_margins_cartpole_match_c2d() {
    let (gn, gd) = default_tf("cartpole");
    let pid = core::Pid::new(-60.0, -20.0, -8.0, 100.0);
    let near = |x: Option<f64>, y: f64, tol: f64, what: &str| assert!((x.unwrap() - y).abs() <= tol, "{what}: {x:?} vs {y}");
    let d1 = core::discrete_loop(&gn, &gd, &pid, 0.001).unwrap();
    eprintln!("Ts 1 ms: {:?}", d1.m);
    near(d1.m.gm_db, -13.37, 0.02, "GM 1 ms");
    near(d1.m.w_pc, 1.368, 0.005 * 1.368, "ωpc 1 ms");
    near(d1.m.pm_deg, 55.20, 0.05, "PM 1 ms");
    near(d1.m.w_gc, 14.31, 0.005 * 14.31, "ωgc 1 ms");
    let d40 = core::discrete_loop(&gn, &gd, &pid, 0.04).unwrap();
    eprintln!("Ts 40 ms: {:?}", d40.m);
    near(d40.m.gm_db, 7.923, 0.02, "GM 40 ms");
    near(d40.m.w_pc, 29.93, 0.005 * 29.93, "ωpc 40 ms");
    near(d40.m.pm_deg, 26.72, 0.05, "PM 40 ms");
    near(d40.m.w_gc, 14.79, 0.005 * 14.79, "ωgc 40 ms");
    // the continuous margins are the limit Ts → 0
    let (cn, cd) = pid.tf();
    let (mc, _) = core::loop_margins(&linalg::polymul(&cn, &gn), &linalg::polymul(&cd, &gd), 0.0);
    assert!((mc.pm_deg.unwrap() - d1.m.pm_deg.unwrap()).abs() < 1.0, "{mc:?}");
}

// WP28 (F160): Tune on open-loop unstable plants uses the loop sign that stabilises
#[test]
fn tune_handles_unstable_plants() {
    let (gn, gd) = default_tf("cartpole");
    let check = |t: &core::Tuned, wc: f64, pm: f64| {
        let pid = core::Pid::new(t.kp, t.ki, t.kd, t.n.unwrap_or(0.0));
        let (cn, cd) = pid.tf();
        let (ln, ld) = (linalg::polymul(&cn, &gn), linalg::polymul(&cd, &gd));
        let s = num_complex::Complex64::new(0.0, wc);
        let l = linalg::polyval_c(&ln, s) / linalg::polyval_c(&ld, s);
        assert!((l.norm() - 1.0).abs() < 1e-3, "|L(jωc)| = {} ({t:?})", l.norm());
        assert!((180.0 + l.arg().to_degrees() - pm).abs() < 0.5 || (l.arg().to_degrees() + 180.0 - 360.0 - pm).abs() < 0.5,
                "∠L = {} ({t:?})", l.arg().to_degrees());
        let cl = core::closed_loop_poles(&gn, &gd, &pid);
        let tol = core::marginal_tol(&cl);
        assert!(cl.iter().all(|p| p.re < -tol || p.norm() <= tol), "{cl:?}");
    };
    let t = core::tune_pid(&gn, &gd, 14.28, 55.9, core::TuneForm::Pid, f64::INFINITY).unwrap_or_else(|e| panic!("{e}"));
    eprintln!("cart-pole 14.28/55.9: {t:?}");
    assert!(t.sign < 0.0 && t.kp < 0.0 && t.ki < 0.0 && t.kd < 0.0, "{t:?}");
    for (v, want) in [(t.kp, -43.3), (t.ki, -54.2), (t.kd, -8.66)] {
        assert!((v - want).abs() < 0.02 * want.abs(), "{v} vs {want} ({t:?})");
    }
    check(&t, 14.28, 55.9);
    let t8 = core::tune_pid(&gn, &gd, 8.0, 45.0, core::TuneForm::Pid, f64::INFINITY).unwrap_or_else(|e| panic!("{e}"));
    eprintln!("cart-pole 8/45: {t8:?}");
    assert!((t8.kp + 30.4).abs() < 0.02 * 30.4, "{t8:?}");
    check(&t8, 8.0, 45.0);
    // with the sampled loop required stable too (Ts = 1 ms), the same design
    let ts = core::tune_pid_with(&gn, &gd, 14.28, 55.9, core::TuneForm::Pid, f64::INFINITY, Some(0.001), core::TuneSign::Auto).unwrap();
    assert!((ts.kp - t.kp).abs() < 1e-12);
    // the sign forced to + : the target is reachable but the loop unstable, so it is refused or flagged
    let plus = core::tune_pid_with(&gn, &gd, 14.28, 55.9, core::TuneForm::Pid, f64::INFINITY, None, core::TuneSign::Plus);
    if let Ok(p) = &plus {
        let cl = core::closed_loop_poles(&gn, &gd, &core::Pid::new(p.kp, p.ki, p.kd, p.n.unwrap_or(0.0)));
        assert!(cl.iter().any(|s| s.re > 1e-6), "{cl:?}");
    }
    // Furuta: negative gains, stable
    let (fn_, fd) = default_tf("furuta");
    let tf = core::tune_pid(&fn_, &fd, 20.0, 50.0, core::TuneForm::Pid, f64::INFINITY).unwrap_or_else(|e| panic!("furuta: {e}"));
    eprintln!("furuta 20/50: {tf:?}");
    assert!(tf.kp < 0.0, "{tf:?}");
    let cl = core::closed_loop_poles(&fn_, &fd, &core::Pid::new(tf.kp, tf.ki, tf.kd, tf.n.unwrap_or(0.0)));
    let tol = core::marginal_tol(&cl);
    assert!(cl.iter().all(|p| p.re < -tol || p.norm() <= tol), "{cl:?}");
    // stable plants keep their sign and their gains (the msd and DC-motor designs of WP21)
    for (key, wc, pm, form) in [("msd", 10.0, 60.0, core::TuneForm::Pid), ("dc_motor", 5.0, 65.0, core::TuneForm::Pi)] {
        let (gn, gd) = default_tf(key);
        let t = core::tune_pid(&gn, &gd, wc, pm, form, f64::INFINITY).unwrap();
        assert!(t.sign > 0.0 && !t.sign_switched, "{key}: {t:?}");
    }
}

// WP28 (F162): the sampled set-point step: Y/R(z) settles to r with integral action, and an
// unstable sampled loop is reported as such
#[test]
fn sampled_setpoint_step() {
    let (gn, gd) = (vec![1.0], vec![1.0, 2.0, 20.0]);
    let pid = core::Pid::new(100.0, 150.0, 8.0, 100.0);
    let d = core::discrete_loop(&gn, &gd, &pid, 0.01).unwrap();
    let (n, dd) = d.setpoint_tf(&pid);
    let (s, m, _) = core::linear_step_z(&n, &dd, 0.01, &d.poles_z, 0.1);
    assert_eq!(s, core::Settle::Settled);
    let m = m.unwrap();
    assert!((m.final_value.unwrap() - 0.1).abs() < 1e-5, "{m:?}");
    // the continuous Y/R(s) overshoot is close at this small Ts
    let (sc, mc, _) = {
        let (cn, cd) = pid.tf();
        let cd_s = &cd[..cd.len() - 1];
        let num = linalg::polymul(&linalg::polymul(&[100.0, 150.0], &gn), cd_s);
        let den = linalg::polyadd(&linalg::polymul(&gd, &cd), &linalg::polymul(&gn, &cn));
        core::linear_step(&num, &den, 0.1)
    };
    assert_eq!(sc, core::Settle::Settled);
    let (oz, oc) = (m.overshoot_pct.unwrap(), mc.unwrap().overshoot_pct.unwrap());
    assert!((oz - oc).abs() < 0.15 * oc.max(1.0), "{oz} vs {oc}");
    let d200 = core::discrete_loop(&gn, &gd, &pid, 0.2).unwrap();
    let (n, dd) = d200.setpoint_tf(&pid);
    assert_eq!(core::linear_step_z(&n, &dd, 0.2, &d200.poles_z, 0.1).0, core::Settle::Unstable);
}

// WP20 (F114): the root locus passes through the page's closed-loop poles at K = 1
#[test]
fn root_locus_passes_through_closed_loop_poles() {
    let (gn, gd) = (vec![1.0], vec![1.0, 2.0, 20.0]);
    let pid = core::Pid::new(100.0, 150.0, 8.0, 100.0);
    let (cn, cd) = pid.tf();
    let rl = core::root_locus(&linalg::polymul(&cn, &gn), &linalg::polymul(&cd, &gd));
    assert_eq!(rl.branches.len(), 4); // the closed loop's order
    assert!(!rl.negative);
    let i = rl.k.iter().position(|&k| k == 1.0).unwrap();
    let at1: Vec<_> = rl.branches.iter().map(|b| b[i]).collect();
    for p in core::closed_loop_poles(&gn, &gd, &pid) {
        assert!(at1.iter().any(|q| (q - p).norm() < 1e-6), "{p} not in {at1:?}");
    }
    // K = 0: the open-loop poles; the branches are continuous (no jump larger than the refinement allows)
    for b in &rl.branches {
        assert!(rl.poles.iter().any(|p| (p - b[0]).norm() < 1e-9));
        let scale = rl.poles.iter().chain(&rl.zeros).map(|r| r.norm()).fold(1.0, f64::max);
        assert!(b.windows(2).all(|w| (w[1] - w[0]).norm() <= 0.03 * scale + 1e-9));
    }
    // the cart-pole loop with negative gains: num/den > 0 at high frequency, a 180° locus again
    let (ln, ld) = cartpole_loop();
    let rl = core::root_locus(&ln, &ld);
    assert_eq!(rl.branches.len(), 5);
    let (pn, pd) = (vec![-1.6666, 0.0], vec![1.0, 0.1, -19.62, -1.635]);
    let i = rl.k.iter().position(|&k| k == 1.0).unwrap();
    for p in core::closed_loop_poles(&pn, &pd, &core::Pid::new(-60.0, -20.0, -8.0, 100.0)) {
        assert!(rl.branches.iter().any(|b| (b[i] - p).norm() < 1e-6 * p.norm().max(1.0)), "{p}");
    }
}

// WP20 (F68): the Nyquist criterion counts the same as the closed-loop poles
#[test]
fn nyquist_counts_encirclements() {
    // msd PID: P = 0, N = 0, stable
    let (gn, gd) = (vec![1.0], vec![1.0, 2.0, 20.0]);
    let (cn, cd) = core::Pid::new(100.0, 150.0, 8.0, 100.0).tf();
    let ny = core::nyquist(&linalg::polymul(&cn, &gn), &linalg::polymul(&cd, &gd)).unwrap();
    assert_eq!((ny.p_rhp, ny.n_cw, ny.z_rhp), (0, 0, 0));
    assert_eq!(ny.imag_poles, 1); // the integrator, gone round on the right
    assert_eq!(ny.z_axis, 0);
    // cart-pole PID: one unstable open-loop pole, one counter-clockwise encirclement, stable
    let (ln, ld) = cartpole_loop();
    let ny = core::nyquist(&ln, &ld).unwrap();
    let (pn, pd) = (vec![-1.6666, 0.0], vec![1.0, 0.1, -19.62, -1.635]);
    let cl = core::closed_loop_poles(&pn, &pd, &core::Pid::new(-60.0, -20.0, -8.0, 100.0));
    let z_eig = cl.iter().filter(|p| p.re > 1e-9).count() as i32;
    assert_eq!((ny.p_rhp, ny.n_cw, ny.z_rhp), (1, -1, z_eig), "{cl:?}");
    // θ/F has a zero at s = 0 that cancels the integrator: one closed-loop pole at 0 (the drift
    // mode the page calls marginal), which the curve cannot show; it is reported apart
    let z_axis_eig = cl.iter().filter(|p| p.re.abs() <= 1e-9).count();
    assert_eq!((ny.z_axis, z_axis_eig), (1, 1), "{cl:?}");
    // an unstable gain: Kp too small for the cart-pole: Z > 0 by both counts
    let (cn, cd) = core::Pid::new(-10.0, -20.0, -8.0, 100.0).tf();
    let ny = core::nyquist(&linalg::polymul(&cn, &pn), &linalg::polymul(&cd, &pd)).unwrap();
    let cl = core::closed_loop_poles(&pn, &pd, &core::Pid::new(-10.0, -20.0, -8.0, 100.0));
    let z_eig = cl.iter().filter(|p| p.re > 1e-9).count() as i32;
    assert!(z_eig > 0, "{cl:?}");
    assert_eq!(ny.z_rhp, z_eig);
}

/// The analytical G(s) from input 0 to the default output.
fn default_tf(key: &str) -> (Vec<f64>, Vec<f64>) {
    let p = plant(key);
    let th = p.theory.as_ref().unwrap();
    let b = th.b.column(0).into_owned();
    let c = nalgebra::DVector::from_column_slice(th.output(&p.outputs[p.default_output].name).unwrap());
    let (n, d) = linalg::ss2tf_min(&th.a, &b, &c, 0.0);
    (linalg::clean_num(&n, &d), d)
}

#[test]
fn tune_pid_meets_its_target() {
    for (key, wc, pm, form) in [("msd", 10.0, 60.0, core::TuneForm::Pid), ("dc_motor", 5.0, 65.0, core::TuneForm::Pi)] {
        let (gn, gd) = default_tf(key);
        let t = core::tune_pid(&gn, &gd, wc, pm, form, f64::INFINITY).unwrap_or_else(|e| panic!("{key}: {e}"));
        let pid = core::Pid::new(t.kp, t.ki, t.kd, t.n.unwrap_or(0.0));
        let (cn, cd) = pid.tf();
        let (m, _) = core::loop_margins(&linalg::polymul(&cn, &gn), &linalg::polymul(&cd, &gd), 0.0);
        let (w, p) = (m.w_gc.unwrap(), m.pm_deg.unwrap());
        assert!((w - wc).abs() < 0.01 * wc, "{key}: ωgc {w} vs {wc} ({t:?})");
        assert!((p - pm).abs() < 0.5, "{key}: PM {p} vs {pm} ({t:?})");
        let cl = core::closed_loop_poles(&gn, &gd, &pid);
        assert!(cl.iter().all(|s| s.re < 0.0), "{key}: closed loop {cl:?}");
        if form == core::TuneForm::Pi {
            assert_eq!((t.kd, t.n), (0.0, None));
        } else {
            let td = t.kd / t.kp;
            assert!((t.kp / t.ki - 4.0 * td).abs() < 1e-9 * td && (t.n.unwrap() * td - 10.0).abs() < 1e-9, "{t:?}");
        }
    }
    // the N cap (the sample time) changes the shape, and the target is still met
    let (gn, gd) = default_tf("msd");
    let t = core::tune_pid(&gn, &gd, 10.0, 60.0, core::TuneForm::Pid, 50.0).unwrap();
    assert_eq!(t.n, Some(50.0));
    let (cn, cd) = core::Pid::new(t.kp, t.ki, t.kd, 50.0).tf();
    let (m, _) = core::loop_margins(&linalg::polymul(&cn, &gn), &linalg::polymul(&cd, &gd), 0.0);
    assert!((m.w_gc.unwrap() - 10.0).abs() < 0.1 && (m.pm_deg.unwrap() - 60.0).abs() < 0.5, "{m:?}");
    // an impossible target names the achievable PM
    let e = core::tune_pid(&gn, &gd, 100.0, 80.0, core::TuneForm::Pi, f64::INFINITY).unwrap_err();
    assert!(e.contains("largest phase margin") || e.contains("no positive phase margin"), "{e}");
    // F217: one short line first (the arithmetic after it goes into a tooltip)
    let first = e.lines().next().unwrap();
    assert!(first.starts_with("A PI cannot reach PM 80° at 100 rad/s (") && first.ends_with("Try: lower ωc · lower PM · use PID."),
            "{first}");
    let g = linalg::polyval_c(&gn, num_complex::Complex64::new(0.0, 100.0)) / linalg::polyval_c(&gd, num_complex::Complex64::new(0.0, 100.0));
    let best = 180.0 + g.arg().to_degrees();
    if best > 0.0 {
        assert!(e.contains(&format!("{best:.1}°")), "{e} (best {best})");
    }
    // a negative plant gain gets negative gains
    let t = core::tune_pid(&[-1.0], &gd, 10.0, 60.0, core::TuneForm::Pid, f64::INFINITY).unwrap();
    assert!(t.kp < 0.0 && t.ki < 0.0 && t.kd < 0.0, "{t:?}");
}

// WP29 (F172): the step-size guard is silent for every built-in system at its own time step
// (about the zero state, as the Linearisation page's default operating point), and fires for a
// coarse step.
#[test]
fn coarse_step_guard_quiet_on_builtins() {
    for sd in models::systems() {
        let p = plant(sd.key);
        if p.model.nv() == 0 {
            continue;
        }
        let lin = core::linearize(&p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true);
        let lam = core::fastest_mode(&lin.poles());
        assert!(core::coarse_step_text(p.model.timestep(), lam).is_none(), "{}: h {} |λ| {lam}", sd.key, p.model.timestep());
    }
    let w = core::coarse_step_text(0.5, 4.429).unwrap();
    assert!(w.contains("h = 500 ms") && w.contains("h·ω = 2.21") && w.contains("h ≤ 45 ms"), "{w}");
}

// =====================================================================================
// WP30: honest numbers on the Open-loop and Frequency pages
// =====================================================================================

/// The mechanics of a Model Builder lab as the main window builds them, and its first
/// actuator's input → the `_q` output.
fn lab_plant(name: &str) -> (Plant, usize, usize) {
    let (_, d) = kinetuslab::scape::labs().into_iter().find(|(n, _)| n.starts_with(name)).unwrap();
    let ph = d.physics("lab").unwrap();
    let p = Plant::new(&ph.xml, "scape:lab", None, None, None).unwrap();
    let o = p.outputs.iter().position(|o| o.name.ends_with("_q")).unwrap();
    (p, 0, o)
}

/// F175: the bandwidth of G(s) referred to |G(0)|; none for an integrator.
#[test]
fn bandwidth_from_model() {
    let (n, d) = default_tf("pendulum");
    let b = core::bandwidth_tf(&n, &d).unwrap();
    assert!((b - 4.845).abs() < 0.005, "{b}");
    let (p, i, o) = lab_plant("Lab 4a");
    let (n, d) = core::linearize(&p, &p.zero_state(), &[0.0], 1e-6, true).tf_min(i, o);
    eprintln!("Lab 4a G: {n:?} / {d:?}");
    assert!(core::bandwidth_tf(&n, &d).is_none(), "an integrator has no bandwidth");
    // msd: |G(jω)| = |G(0)|/√2 at the returned ω
    let (n, d) = default_tf("msd");
    let b = core::bandwidth_tf(&n, &d).unwrap();
    let g = |w: f64| (linalg::polyval_c(&n, num_complex::Complex64::new(0.0, w)) / linalg::polyval_c(&d, num_complex::Complex64::new(0.0, w))).norm();
    assert!((g(b) / g(1e-9) - 0.5f64.sqrt()).abs() < 1e-9);
}

/// F176, F177: the amplitude from |G|max over the sweep's own range; above the friction or a warning.
#[test]
fn small_signal_amplitude_over_sweep() {
    let (p, i, o) = lab_plant("Lab 4a");
    let (n, d) = core::linearize(&p, &p.zero_state(), &[0.0], 1e-6, true).tf_min(i, o);
    let a = core::small_signal_amplitude(&p, i, o, 1.0, 0.2, 50.0);
    let (m, _) = core::bode_tf(&n, &d, &[0.2]);
    let swing = m[0] * a;
    assert!((swing - 0.05).abs() < 0.005, "A = {a}, swing at ω_min {swing}");
    // the arm with Coulomb friction 0.05 N·m at the shoulder
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/arm_friction.scape.json");
    let (_, d) = kinetuslab::scape::load_file(&path).unwrap();
    let ph = d.physics("arm").unwrap();
    let p = Plant::new(&ph.xml, "scape:arm", None, None, None).unwrap();
    let i = p.inputs.iter().position(|n| n == "Shoulder_t").unwrap();
    let o = p.outputs.iter().position(|x| x.name == "Shoulder_q").unwrap();
    let fr = core::input_friction(&p, i).expect("friction");
    assert_eq!(fr, (0.05, "N·m"));
    let poles = core::linearize(&p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true).poles();
    let mags: Vec<f64> = poles.iter().map(|z| z.norm()).filter(|m| *m > 1e-6).collect();
    let (lo, hi) = (0.1 * mags.iter().cloned().fold(f64::MAX, f64::min), 10.0 * mags.iter().cloned().fold(0.0, f64::max));
    let a = core::small_signal_amplitude(&p, i, o, 1.0, lo, hi);
    eprintln!("arm: A = {a}, note {:?}", core::friction_note(a, fr));
    assert!(a >= 0.15 - 1e-12 || core::friction_note(a, fr).is_some(), "A = {a}");
}

/// F178: the final value is the last sample: a monotone step has no overshoot.
#[test]
fn monotone_step_has_no_overshoot() {
    for (key, out) in [("dc_motor", "speed"), ("msd", "position")] {
        let p = plant(key);
        let j = out_idx(&p, out);
        let n = (3.0 / p.dt) as usize;
        let u = vec![1.0; n * p.nu()];
        let r = p.simulate(&u, n, &p.zero_state());
        let y = r.col(j);
        let m = core::step_metrics(&r.t, &y, Some(y[0]), None, 0.0);
        let last = *y.last().unwrap();
        assert_eq!(m.final_value, Some(last));
        let peak = y.iter().cloned().fold(f64::MIN, f64::max);
        let want = ((peak - last) / (last - y[0]) * 100.0).max(0.0);
        assert!((m.overshoot_pct.unwrap() - want).abs() < 1e-9, "{key}: {:?} vs {want}", m.overshoot_pct);
        if key == "dc_motor" {
            assert_eq!(m.overshoot_pct, Some(0.0), "monotone");
        } else {
            assert!(want > 10.0, "msd overshoots ({want} %)");
        }
    }
}

/// F212: one state-name rule in the app and in Julia (KinetusLab.jl's test "model basics" checks
/// `state_labels` on the same XML): joint names, `_dot` speeds, `<joint>_act` activations.
#[test]
fn state_names_one_rule() {
    let names = |xml: &str| Plant::new(xml, "t", None, None, None).unwrap().state_names;
    let motor = r#"<mujoco><worldbody><body name="rotor"><joint name="Motor" type="hinge" axis="0 0 1" damping="0.1"/>
            <geom type="cylinder" size="0.1 0.05" mass="1"/></body></worldbody>
            <actuator><general name="voltage" joint="Motor" dyntype="filter" dynprm="0.01" gainprm="1"/></actuator></mujoco>"#;
    assert_eq!(names(motor), ["Motor", "Motor_dot", "Motor_act"]);
    let arm = r#"<mujoco><worldbody><body name="l1"><joint name="Shoulder" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.03"/><body name="l2" pos="0 0 -0.4"><joint name="Elbow" type="hinge" axis="0 1 0"/>
            <geom type="capsule" fromto="0 0 0 0 0 -0.4" size="0.03"/></body></body></worldbody>
            <actuator><motor name="Shoulder_t" joint="Shoulder"/><motor name="Elbow_t" joint="Elbow"/></actuator></mujoco>"#;
    assert_eq!(names(arm), ["Shoulder", "Elbow", "Shoulder_dot", "Elbow_dot"]);
    let two = r#"<mujoco><worldbody><body name="b"><freejoint name="root"/><geom type="sphere" size="0.1"/>
            <body name="c"><joint name="j" type="hinge"/><geom type="sphere" size="0.05" pos="0 0 -0.2"/></body></body></worldbody>
            <actuator><general name="a1" joint="j" dyntype="filter" dynprm="0.01"/><general name="a2" joint="j" dyntype="integrator"/>
            <general name="a3" joint="j"/></actuator></mujoco>"#;
    assert_eq!(names(two), ["root_x", "root_y", "root_z", "root_rx", "root_ry", "root_rz", "j",
                            "root_x_dot", "root_y_dot", "root_z_dot", "root_rx_dot", "root_ry_dot", "root_rz_dot", "j_dot",
                            "a1_act", "a2_act"]);
    // the built-in DC motor (joint theta, a first-order voltage lag) and the research tester's arm model
    assert_eq!(plant("dc_motor").state_names, ["theta", "theta_dot", "theta_act"]);
    let path = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/arm_pid.scape.json");
    let (_, d) = kinetuslab::scape::load_file(&path).unwrap();
    let ph = d.physics("arm").unwrap();
    let p = Plant::new(&ph.xml, "scape:arm", None, None, None).unwrap();
    assert_eq!(p.state_names, ["Shoulder", "Elbow", "Shoulder_dot", "Elbow_dot"]);
    // the linear model carries them
    let lin = core::linearize(&p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true);
    assert_eq!(lin.state_names, p.state_names);
}

/// F214, F238: one number format for display.
#[test]
fn fmt_num_cases() {
    use kinetuslab::core::fmt_num;
    assert_eq!(fmt_num(-26.0), "−26");
    assert_eq!(format!("{} dB", fmt_num(-26.02)), "−26.02 dB");
    assert_eq!(fmt_num(2e-5), "2×10⁻⁵");
    assert_eq!(fmt_num(3.5e36), "3.5×10³⁶");
    assert_eq!(format!("{}°", fmt_num(60.0)), "60°");
    assert_eq!(fmt_num(48.2), "48.2");
    assert_eq!(fmt_num(421.7), "421.7");
    assert_eq!(fmt_num(0.001234), "0.001234");
    assert_eq!(fmt_num(-0.00012346), "−1.235×10⁻⁴");
    assert_eq!(fmt_num(999_999.0), "999999");
    assert_eq!(fmt_num(1.2e6), "1.2×10⁶");
    assert_eq!(fmt_num(0.0), "0");
    assert_eq!(fmt_num(f64::INFINITY), "∞");
}

// WP41 (F247): the margins find a crossover far above the corners and the sampled loop's phase
// crossing exactly at z = −1. CTMS rotor G = 100/(s + 10), PID 100/150/8, N = 100 (SU N1):
// ControlSystemsBase gives PM = 90.06° at 9.0×10⁴ rad/s; at Ts = 1 ms L(−1) is real and negative.
#[test]
fn margins_find_far_and_nyquist_crossings() {
    let (gn, gd) = (vec![100.0], vec![1.0, 10.0]);
    let pid = core::Pid::new(100.0, 150.0, 8.0, 100.0);
    let (cn, cd) = pid.tf();
    let (ln, ld) = (linalg::polymul(&cn, &gn), linalg::polymul(&cd, &gd));
    let (m, _) = core::loop_margins(&ln, &ld, 0.0);
    eprintln!("rotor continuous: {m:?}");
    assert!((m.pm_deg.unwrap() - 90.06).abs() < 0.1, "{m:?}");
    assert!((m.w_gc.unwrap() / 9.0e4 - 1.0).abs() < 0.02, "{m:?}");
    let ts = 0.001;
    let d = core::discrete_loop(&gn, &gd, &pid, ts).unwrap();
    eprintln!("rotor sampled: {:?} unstable {}", d.m, d.unstable());
    let z = num_complex::Complex64::new(-1.0, 0.0);
    let cz = |n: &[f64], dd: &[f64]| linalg::polyval_c(n, z) / linalg::polyval_c(dd, z);
    // L(−1) = C(−1) G(−1), the PID exactly as simulated (as in discrete_margins_match_c2d)
    let (kp, ki, kd, tf) = (100.0, 150.0, 8.0, 0.01);
    let c = kp + ki * ts / (z - 1.0) + kd * (z - 1.0) / ((tf + ts) * z - tf);
    let l = c * cz(&d.gnz, &d.gdz);
    assert!(l.re < 0.0 && l.im.abs() < 1e-9 * l.norm(), "L(-1) = {l}");
    let gm = -20.0 * l.norm().log10();
    assert!((d.m.gm_db.unwrap() - gm).abs() < 1e-9, "{:?} vs {gm}", d.m);
    assert!((d.m.w_pc.unwrap() - std::f64::consts::PI / ts).abs() < 1e-6, "{:?}", d.m);
}

// WP41 (F245): the PID page's note on a negative GM follows the loop and the plant: the msd
// (stable plant) at Ts = 0.2 s is unstable and becomes stable with less gain; the cart-pole
// (P = 1) at 1 ms is stable only while the gain stays high enough.
#[test]
fn pid_page_notes_follow_the_loop() {
    let (gn, gd) = (vec![1.0], vec![1.0, 2.0, 20.0]);
    let pid = core::Pid::new(100.0, 150.0, 8.0, 100.0);
    let (cn, cd) = pid.tf();
    let ny = core::nyquist(&linalg::polymul(&cn, &gn), &linalg::polymul(&cd, &gd)).unwrap();
    let d = core::discrete_loop(&gn, &gd, &pid, 0.2).unwrap();
    eprintln!("msd 0.2 s: {:?}", d.m);
    let n = core::gm_notes(ny.p_rhp, ("exact sampled", &d.m, d.unstable()), true);
    assert_eq!(ny.p_rhp, 0);
    assert!(n.iter().all(|s| !s.contains("open-loop unstable") && !s.contains("stable only while")), "{n:?}");
    assert!(n.iter().any(|s| s.contains("lower the gain by more than 12.04 dB")), "{n:?}");
    // lowering the gain by a bit more than that makes the sampled loop stable
    let k = 10f64.powf(-12.2 / 20.0);
    let low = core::Pid::new(100.0 * k, 150.0 * k, 8.0 * k, 100.0);
    assert!(core::discrete_loop(&gn, &gd, &low, 0.2).unwrap().stable());
    let (gn, gd) = default_tf("cartpole");
    let pid = core::Pid::new(-60.0, -20.0, -8.0, 100.0);
    let (cn, cd) = pid.tf();
    let ny = core::nyquist(&linalg::polymul(&cn, &gn), &linalg::polymul(&cd, &gd)).unwrap();
    let d = core::discrete_loop(&gn, &gd, &pid, 0.001).unwrap();
    let n = core::gm_notes(ny.p_rhp, ("exact sampled", &d.m, d.unstable()), true);
    assert_eq!(ny.p_rhp, 1);
    assert!(n.iter().any(|s| s.contains("stable only while") && s.contains("1 unstable open-loop pole")), "{n:?}");
}

// WP42 (F248, F249): Tune at Ts = 40 ms (N ≤ 0.5/Ts = 12.5 rad/s): the refusal names the sign a
// stable design needs and the N cap; a design that qualifies with almost no margin is flagged
#[test]
fn tune_at_large_ts_names_sign_and_cap() {
    let ts = 0.04;
    let tune = |key: &str, wc: f64, pm: f64| {
        let (gn, gd) = default_tf(key);
        core::tune_pid_with(&gn, &gd, wc, pm, core::TuneForm::Pid, 0.5 / ts, Some(ts), core::TuneSign::Auto)
    };
    let e = tune("cartpole", 14.28, 55.9).unwrap_err();
    eprintln!("{e}");
    let short = e.lines().next().unwrap();
    assert!(short.contains("Loop sign −") && short.contains("N ≤ 0.5/Ts") && !short.contains("raise ωc"), "{e}");
    let at_most: f64 = short.split("at most ").nth(1).unwrap().split('°').next().unwrap().parse().unwrap();
    assert!((at_most - 36.9).abs() <= 0.5, "{e}");
    let e = tune("furuta", 20.0, 50.0).unwrap_err();
    eprintln!("{e}");
    let short = e.lines().next().unwrap();
    assert!(short.contains("Loop sign −") && short.contains("N ≤ 0.5/Ts"), "{e}");
    let t = tune("cartpole", 8.0, 45.0).unwrap();
    assert!((t.kp + 12.94).abs() < 0.02 * 12.94, "{t:?}");
    let (gn, gd) = default_tf("cartpole");
    let pid = core::Pid::new(t.kp, t.ki, t.kd, t.n.unwrap());
    let (cn, cd) = pid.tf();
    let (m, _) = core::loop_margins(&linalg::polymul(&cn, &gn), &linalg::polymul(&cd, &gd), 0.0);
    let d = core::discrete_loop(&gn, &gd, &pid, ts).unwrap();
    let w = core::tune_fragile(&m, Some(&d.m), 45.0).expect("fragile");
    eprintln!("{m:?}
{w}");
    assert!(w.contains("GM −0.7"), "{w}");
    // a comfortable design is not flagged
    let (gn, gd) = default_tf("msd");
    let t = core::tune_pid(&gn, &gd, 10.0, 60.0, core::TuneForm::Pid, f64::INFINITY).unwrap();
    let pid = core::Pid::new(t.kp, t.ki, t.kd, t.n.unwrap());
    let (cn, cd) = pid.tf();
    let (m, _) = core::loop_margins(&linalg::polymul(&cn, &gn), &linalg::polymul(&cd, &gd), 0.0);
    let d = core::discrete_loop(&gn, &gd, &pid, 0.001).unwrap();
    assert!(core::tune_fragile(&m, Some(&d.m), 60.0).is_none());
}

/// WP49 (F264): the Open-loop page's "Linear model G(s)" line equals MATLAB's stepinfo(G) for the
/// mass-spring-damper G = 5/(s² + 2s + 20): 48.64 % and 3.781 s (final value G(0)·u).
#[test]
fn msd_linear_step_is_stepinfo() {
    let (s, m, _) = kinetuslab::core::linear_step(&[5.0], &[1.0, 2.0, 20.0], 1.0);
    let m = m.expect("metrics");
    assert_eq!(s, kinetuslab::core::Settle::Settled);
    let (os, ts) = (m.overshoot_pct.unwrap(), m.settling_time.unwrap());
    eprintln!("msd linear: {os} % {ts} s final {:?}", m.final_value);
    assert!((os - 48.64).abs() < 0.01, "overshoot {os}");
    assert!((ts - 3.781).abs() / 3.781 < 0.005, "settling {ts}");
    assert!((m.final_value.unwrap() - 0.25).abs() < 1e-9);
    // an integrator has no DC gain (F265)
    assert!(kinetuslab::core::integrating(&[115.6], &[1.0, 3.456, 0.0]));
    assert!(!kinetuslab::core::integrating(&[5.0], &[1.0, 2.0, 20.0]));
}

/// WP50 (F271): a column of margins keeps 4 significant digits.
#[test]
fn fmt_sig4_keeps_trailing_zeros() {
    use kinetuslab::core::fmt_sig4;
    assert_eq!(fmt_sig4(8.48), "8.480");
    assert_eq!(fmt_sig4(287.0), "287.0");
    assert_eq!(fmt_sig4(46.0), "46.00");
    assert_eq!(fmt_sig4(-12.04), "−12.04");
    assert_eq!(fmt_sig4(9.99996), "10.00");
    assert_eq!(fmt_sig4(0.0), "0");
    assert_eq!(fmt_sig4(12345.0), "12345");
}

/// WP61 (F331): the rest search of the Frequency page never holds the window for long: a body
/// that falls for ever (no floor) gives up within 2 s.
#[test]
fn rest_search_is_capped() {
    let xml = r#"<mujoco><option timestep="0.0005"/><worldbody><body name="b"><freejoint/><geom type="sphere" size="0.1" mass="1"/></body></worldbody></mujoco>"#;
    let p = kinetuslab::core::Plant::new(xml, "falling", None, None, None).unwrap();
    let t = std::time::Instant::now();
    let r = p.rest_state(&p.zero_state(), 120.0);
    assert!(r.is_err(), "a falling body never rests");
    assert!(t.elapsed().as_secs_f64() < 2.0, "{:?}", t.elapsed());
}

/// Every 3-D view gets its graphics memory from these numbers: no off-screen buffer (never used,
/// 170 MB a view) and a shadow map of 2048 at most; a model's own smaller size is kept.
#[test]
fn views_reserve_little_graphics_memory() {
    for (asked, shadow) in [("", 2048), ("<quality shadowsize=\"4096\" offsamples=\"8\"/>", 2048), ("<quality shadowsize=\"512\"/>", 512), ("<quality shadowsize=\"0\"/>", 0)] {
        let xml = format!("<mujoco><visual><global offwidth=\"2048\" offheight=\"2048\"/>{asked}</visual><worldbody><body><joint/><geom size=\".1\"/></body></worldbody></mujoco>");
        let m = kinetuslab::mj::Model::from_xml(&xml, None).unwrap();
        let v = &m.raw().vis;
        assert_eq!((v.global.offwidth, v.global.offheight, v.quality.offsamples), (0, 0, 0));
        assert_eq!(v.quality.shadowsize, shadow, "{asked}");
    }
}
