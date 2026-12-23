//! Results that were wrong in 1.0.0-beta.9 (bug hunt, group B), each against theory or an exact
//! condition.
use std::sync::atomic::{AtomicBool, AtomicU32};

use kinetuslab::arduino::{Board, IoChan};
use kinetuslab::linalg::{self, Mat};
use kinetuslab::lti::Lti;
use kinetuslab::scape::{self, *};
use kinetuslab::core;

fn wire(d: &mut Diagram, a: u32, p: &str, b: u32, q: &str) {
    d.wires.push(Wire::new(PortRef::new(a, p), PortRef::new(b, q)));
}

/// Source → blocks in a row → Scope; returns the source's id.
fn chain(d: &mut Diagram, src: BKind, ks: Vec<BKind>) -> u32 {
    let s = d.add_named("Src", src, [0.0, 0.0]);
    let mut p = s;
    for (i, k) in ks.into_iter().enumerate() {
        let q = d.add_named(&format!("B{i}"), k, [100.0 * (i as f32 + 1.0), 0.0]);
        wire(d, p, "y", q, "u");
        p = q;
    }
    let sc = d.add_named("Sc", BKind::Scope { n: 1 }, [900.0, 0.0]);
    wire(d, p, "y", sc, "in1");
    s
}

fn tf(num: &[f64], den: &[f64]) -> BKind {
    BKind::TransferFcn { num: num.to_vec(), den: den.to_vec() }
}

fn lti(l: &LoopLinear) -> Lti {
    Lti::new(l.a.clone(), l.b.clone(), l.c.clone(), Mat::from_column_slice(l.d.len(), 1, &l.d))
}

fn signals(d: &Diagram) -> Vec<String> {
    d.scope_signals().into_iter().map(|x| x.0).collect()
}

/// B1: a slow stable pole beside a fast one is stable (and moved by the input, seen by the output),
/// while real integrators, single and double, still count as poles at 0.
#[test]
fn slow_poles_beside_fast_ones() {
    for fast in [1e2, 1e4, 1e6] {
        for slow in [0.05, 2e-3] {
            let mut d = Diagram::default();
            let s = chain(&mut d, BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, vec![tf(&[1.0], &[1.0 / fast, 1.0]), tf(&[1.0], &[1.0, slow])]);
            let l = d.linear_loop("m", s, &signals(&d)).unwrap();
            let p = core::describe_poles(&l.poles());
            assert!(p.iter().all(|p| p.stable && !p.marginal), "{fast} {slow}: {:?}", l.poles());
            assert!(p.iter().any(|p| (p.tau * slow - 1.0).abs() < 1e-6), "time constant 1/{slow}");
            let m = lti(&l).modes();
            assert!(m.iter().all(|m| m.controllable && m.observable), "{fast} {slow}: {:?}", m.iter().map(|m| (m.pole, m.controllable, m.observable)).collect::<Vec<_>>());
            assert!((lti(&l).dc_gain()[(0, 0)] * slow - 1.0).abs() < 1e-6);
        }
        for n in [1, 2] {
            let mut d = Diagram::default();
            let mut ks = vec![tf(&[1.0], &[1.0 / fast, 1.0])];
            ks.extend((0..n).map(|_| BKind::Integrator { x0: 0.0 }));
            let s = chain(&mut d, BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, ks);
            let l = d.linear_loop("m", s, &signals(&d)).unwrap();
            assert_eq!(core::describe_poles(&l.poles()).iter().filter(|p| p.marginal).map(|p| 1 + usize::from(p.pair)).sum::<usize>(), n, "{:?}", l.poles());
            assert_eq!(core::defective_marginal(&l.a).is_some(), n == 2);
        }
    }
    // a mode no input moves is still found
    let g = Lti::new(Mat::from_row_slice(2, 2, &[-1e5, 0.0, 0.0, -2e-3]), Mat::from_row_slice(2, 1, &[1e5, 0.0]),
                     Mat::from_row_slice(1, 2, &[1.0, 1.0]), Mat::zeros(1, 1));
    let m: Vec<_> = g.modes().into_iter().filter(|m| !m.controllable).collect();
    assert!(m.len() == 1 && (m[0].pole.re + 2e-3).abs() < 1e-9 && m[0].observable);
    // the ready models: no pole that is clearly away from the axis is called marginal
    for (_, n, d) in scape::gallery() {
        let f = if d.needs_flatten() { d.flatten().0 } else { d.clone() };
        let Some((id, _)) = f.test_inputs().into_iter().next() else { continue };
        let Ok(l) = f.linear_loop("m", id, &signals(&f)) else { continue };
        for p in core::describe_poles(&l.poles()) {
            assert!(!p.marginal || p.pole.re.abs() < 1e-4, "{n}: {} called marginal", p.pole);
        }
    }
}

/// B2: P control (Kp = 9) of 1/(2s + 1): the closed-loop pole is −5, also when the controller rests
/// exactly on its limit (a heater's 0 … 100 %); well beyond a limit the loop is open.
#[test]
fn a_controller_resting_on_its_limit() {
    let pole = |kind: &dyn Fn(f64, f64) -> Vec<BKind>, lo: f64, hi: f64, r0: f64| {
        let mut d = Diagram { stop_time: 5.0, ..Default::default() };
        let r = d.add_named("R", BKind::Step { t0: 1.0, y0: r0, y1: 1.0 }, [0.0, 0.0]);
        let s = d.add_named("E", BKind::Sum { signs: "+-".into() }, [1.0, 0.0]);
        wire(&mut d, r, "y", s, "in1");
        let mut p = s;
        for (i, k) in kind(lo, hi).into_iter().chain([tf(&[1.0], &[2.0, 1.0])]).enumerate() {
            let q = d.add_named(&format!("K{i}"), k, [2.0, 0.0]);
            wire(&mut d, p, "y", q, "u");
            p = q;
        }
        wire(&mut d, p, "y", s, "in2");
        let c = d.add_named("Sc", BKind::Scope { n: 1 }, [4.0, 0.0]);
        wire(&mut d, p, "y", c, "in1");
        let l = d.linear_loop("m", r, &signals(&d)).unwrap();
        (l.poles()[0].re, l)
    };
    let pid = |lo, hi| vec![BKind::Pid { kp: 9.0, ki: 0.0, kd: 0.0, n: 100.0, lo, hi }];
    let sat = |lo, hi| vec![BKind::Gain { k: 9.0 }, BKind::Saturation { lo, hi }];
    for kind in [&pid as &dyn Fn(f64, f64) -> Vec<BKind>, &sat] {
        for (lo, hi, on) in [(-100.0, 100.0, false), (0.0, 100.0, true), (-100.0, 0.0, true)] {
            let (p, l) = pole(kind, lo, hi, 0.0);
            assert!((p + 5.0).abs() < 1e-6, "limits {lo} … {hi}: pole {p}");
            assert_eq!(l.left_out.iter().any(|s| s.contains("exactly on its limit (0)")), on, "{:?}", l.left_out);
            assert!(l.active_limits.is_empty());
        }
        // r = 20 at the start: u = 180, limited at 100
        let (p, l) = pole(kind, 0.0, 100.0, 20.0);
        assert!((p + 0.5).abs() < 1e-6 && l.active_limits.len() == 1, "{p}");
    }
}

/// A board whose encoder rises 10 counts per sample.
struct Ramp {
    k: i32,
    out: Vec<i16>,
}
impl Board for Ramp {
    fn configure(&mut self, _: &[IoChan]) -> Result<(), String> { Ok(()) }
    fn read(&mut self) -> Result<Vec<i32>, String> {
        self.k += 1;
        Ok(vec![(self.k - 1) * 10])
    }
    fn write(&mut self, v: &[i16]) -> Result<(), String> {
        self.out.push(v[0]);
        Ok(())
    }
    fn stop(&mut self) {}
    fn describe(&self) -> String { "a ramp".into() }
}

/// B3: on a board, 1000 counts/s with Kd = 0.01 give D = 10, whatever N and h; the integral of a held
/// sample is right too.
#[test]
fn pid_derivative_of_a_sampled_input() {
    let run = |kd: f64, ki: f64, n: f64, h: f64| {
        let mut d = Diagram { stop_time: 0.5, timestep: h, ..Default::default() };
        d.arduino.ts = 0.01;
        let e = d.add_named("E", BKind::ArduinoEncoder { pin_a: 2, pin_b: 3 }, [0.0, 0.0]);
        let g = d.add_named("G", BKind::Gain { k: 1.0 }, [1.0, 0.0]);
        let p = d.add_named("P", BKind::Pid { kp: 0.0, ki, kd, n, lo: 0.0, hi: 0.0 }, [1.0, 0.0]);
        let m = d.add_named("M", BKind::ArduinoMotor { pin_a: 5, pin_b: 6, supply: 255.0 }, [2.0, 0.0]);
        wire(&mut d, e, "y", g, "u");
        wire(&mut d, g, "y", p, "u");
        wire(&mut d, p, "y", m, "u");
        let mut b = Ramp { k: 0, out: vec![] };
        let mut hw = HwRun { board: &mut b, real_time: false, live: None };
        d.simulate_hw("m", &AtomicBool::new(false), &AtomicU32::new(0), &mut hw).unwrap();
        b.out
    };
    for n in [0.0, 20.0, 100.0, 1000.0] {
        for h in [0.01, 0.005, 0.001] {
            let u = run(0.01, 0.0, n, h);
            assert_eq!(u[u.len() - 1], 10, "N = {n}, h = {h}: {u:?}");
        }
    }
    // Ki = 1: Σ e·Ts before sample 50 = 0.01·10·(0 + … + 49) = 122.5
    for h in [0.01, 0.001] {
        let u = run(0.0, 1.0, 100.0, h);
        assert!((122..=123).contains(&u[50]), "h = {h}: {}", u[50]);
    }
}

/// B4: a run that would need more samples than the program keeps says where it ends.
#[test]
fn a_run_cut_short_says_so() {
    let run = |stop: f64| {
        let mut d = Diagram { stop_time: stop, timestep: 1e-5, ..Default::default() };
        chain(&mut d, BKind::Constant { v: 1.0 }, vec![]);
        d.simulate("m").unwrap()
    };
    let o = run(30.0);
    assert!((o.t.last().unwrap() - 19.99999).abs() < 1e-9);
    assert!(o.warnings.iter().any(|w| w.msg.contains("the run ends at t = 20 s, not at the stop time 30 s")), "{:?}",
            o.warnings.iter().map(|w| &w.msg).collect::<Vec<_>>());
    let o = run(1.0);
    assert!((o.t.last().unwrap() - 1.0).abs() < 1e-9 && o.warnings.is_empty());
}

/// B7: the MPC's plan is the optimum: the gradient H U + g is 0 for a free move, and pushes against
/// the limit for one held there.
#[test]
fn mpc_reaches_the_optimum() {
    let mut hard = 0;
    for (nc, r) in [(3, 0.1), (10, 1e-3), (20, 1e-4), (30, 1e-3), (50, 1e-2)] {
        for lim in [None, Some((-1.0, 1.0)), Some((0.0, 0.3))] {
            let (lo, hi) = lim.unwrap_or((0.0, 0.0));
            let d = scape::mpc_design(&MpcSpec { num: vec![1.0], den: vec![1.0, 0.4, 1.0], ts: 0.05, np: 60, nc, q: 1.0, r, lo, hi }, 0.001).unwrap();
            let n = d.nc;
            let g: Vec<f64> = d.mr.iter().map(|m| -m).collect(); // a unit step of the reference from rest
            let mut u = vec![0.0; n];
            scape::box_qp(&d.h, &g, &mut u, lim);
            let size = g.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            for i in 0..n {
                let q = g[i] + (0..n).map(|j| d.h[i * n + j] * u[j]).sum::<f64>();
                let ok = match lim {
                    Some((lo, _)) if u[i] <= lo => q >= -1e-7 * size,
                    Some((_, hi)) if u[i] >= hi => q <= 1e-7 * size,
                    _ => q.abs() < 1e-7 * size,
                };
                assert!(ok, "nc = {nc}, R = {r}, limits {lim:?}: move {i} = {} has gradient {q}", u[i]);
            }
            // how far the 200 sweeps alone were
            let mut v = vec![0.0; n];
            for _ in 0..scape::MPC_ITERS {
                for i in 0..n {
                    let q = g[i] + (0..n).map(|j| d.h[i * n + j] * v[j]).sum::<f64>();
                    v[i] -= q / d.h[i * n + i];
                    if let Some((lo, hi)) = lim { v[i] = v[i].clamp(lo, hi); }
                }
            }
            hard += usize::from((u[0] - v[0]).abs() > 1e-3);
        }
    }
    assert!(hard > 0, "the cases include ones that coordinate descent alone gets wrong");
}

/// B8: the s² of a fast notch filter stays; the zeros are at ±jω₀.
#[test]
fn transfer_function_of_a_notch() {
    for f0 in [50.0, 1000.0, 20000.0] {
        let w = std::f64::consts::TAU * f0;
        for k in [1.0, 1e-5] {
            let mut d = Diagram { timestep: 1e-5, ..Default::default() };
            let s = chain(&mut d, BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, vec![tf(&[k, 0.0, k * w * w], &[1.0, w, w * w])]);
            let (n, de) = lti(&d.linear_loop("m", s, &signals(&d)).unwrap()).tf(0, 0);
            let n = linalg::clean_num(&n, &de);
            assert!(n.len() == 3 && (n[0] / k - 1.0).abs() < 1e-6 && (n[2] / (k * w * w) - 1.0).abs() < 1e-6, "{f0} Hz: {n:?}");
            assert!(n[1].abs() < 1e-6 * k * w, "{n:?}");
        }
    }
    // rounding noise still goes: 1e10/((s + 1e5)(s² + s + 1e5)) has a constant numerator
    let den = linalg::polymul(&[1.0, 1e5], &[1.0, 1.0, 1e5]);
    assert_eq!(linalg::clean_num(&[3e-16, 2e-11, 4e-6, 1e10], &den), vec![1e10]);
}

/// B9 and B10: a mask parameter called `e` or `pi` is used in the fields under the mask; a promoted
/// field set to 0 there reaches its parameter.
#[test]
fn mask_parameters_reach_their_fields() {
    let p = |name: &str, value: f64, t: Vec<MaskTarget>| MaskParam { name: name.into(), value, targets: t, ..Default::default() };
    for name in ["e", "pi", "K"] {
        let mut inner = Diagram::default();
        let g = inner.add_named("G", BKind::Gain { k: 1.0 }, [0.0, 0.0]);
        inner.block_mut(g).unwrap().exprs.insert(scape::mask_fields(&BKind::Gain { k: 1.0 })[0].label.clone(), format!("2*{name}"));
        let m = Mask { params: vec![p(name, 5.0, vec![])], ..Default::default() };
        assert!(m.apply(&mut inner).is_empty());
        assert!(matches!(inner.block(g).unwrap().kind, BKind::Gain { k } if k == 10.0), "{name}: {:?}", inner.block(g).unwrap().kind);
    }
    // without such a parameter they are the constants
    let mut inner = Diagram::default();
    let g = inner.add_named("G", BKind::Gain { k: 1.0 }, [0.0, 0.0]);
    inner.block_mut(g).unwrap().exprs.insert(scape::mask_fields(&BKind::Gain { k: 1.0 })[0].label.clone(), "2*pi".into());
    Mask { params: vec![p("K", 5.0, vec![])], ..Default::default() }.apply(&mut inner);
    assert!(matches!(inner.block(g).unwrap().kind, BKind::Gain { k } if k == 1.0), "a plain constant is not touched");

    let mut inner = Diagram::default();
    let j = inner.add_named("J", BKind::SigGen { wave: Wave::Sine, amp: 1.0, freq: 1.0, bias: 0.2 }, [0.0, 0.0]);
    let mut m = Mask { params: vec![p("b", 0.2, vec![MaskTarget { block: "J".into(), field: "bias".into() }])], ..Default::default() };
    if let BKind::SigGen { bias, .. } = &mut inner.block_mut(j).unwrap().kind {
        *bias = 0.0;
    }
    assert!(m.pull(&mut inner, "J") && m.params[0].value == 0.0);
    // every numeric field of every block reads back what was set, 0 too
    for (_, ts) in LIBRARY {
        for t in *ts {
            let mut k = t.default_kind();
            for f in scape::mask_fields(&k) {
                for v in [0.0, 0.25] {
                    if scape::set_field(&mut k, &f.key, v) {
                        assert_eq!(scape::get_field(&k, &f.key), Some(v), "{t:?}.{}", f.key);
                    }
                }
            }
        }
    }
}

/// B11: a step and a square wave change at their sample, not one later.
#[test]
fn steps_and_square_waves_are_on_time() {
    for h in [0.001, 0.002, 0.005, 0.01, 0.02, 0.05, 0.1] {
        for t0 in [0.1, 0.3, 0.7, 1.0, 2.0, 4.1, 7.0, 10.0] {
            let mut d = Diagram { stop_time: 11.0, timestep: h, ..Default::default() };
            chain(&mut d, BKind::Step { t0, y0: 0.0, y1: 1.0 }, vec![]);
            let o = d.simulate("m").unwrap();
            let k = o.scopes[0].traces[0].2.iter().position(|v| *v > 0.5).unwrap();
            assert_eq!(k, (t0 / h).round() as usize, "h = {h}, step at {t0}");
            assert_eq!(o.t[k], t0);
        }
    }
    for h in [0.001, 0.01, 0.05] {
        for f in [0.1, 0.5, 1.0, 2.0] {
            let mut d = Diagram { stop_time: 20.0, timestep: h, ..Default::default() };
            chain(&mut d, BKind::SigGen { wave: Wave::Square, amp: 1.0, freq: f, bias: 0.0 }, vec![]);
            let o = d.simulate("m").unwrap();
            let half = (0.5 / f / h).round() as usize;
            let bad = o.scopes[0].traces[0].2.iter().enumerate().filter(|(k, y)| (**y > 0.0) != ((k / half) % 2 == 0)).count();
            assert_eq!(bad, 0, "h = {h}, {f} Hz");
        }
    }
}

/// B12: coefficients that are expressions of a model parameter follow it.
#[test]
fn coefficients_follow_a_parameter() {
    let mut d = Diagram::default();
    d.params.push(MaskParam { name: "K".into(), value: 3.0, ..Default::default() });
    chain(&mut d, BKind::Constant { v: 1.0 }, vec![tf(&[1.0], &[1.0, 1.0])]);
    let b = d.by_name("B0").unwrap().id;
    d.block_mut(b).unwrap().exprs.insert("Numerator coefficient 1".into(), "2*K".into());
    d.apply_params();
    assert!(matches!(&d.block(b).unwrap().kind, BKind::TransferFcn { num, .. } if *num == [6.0]));
}

/// D1: a PID with Ki only breaks an algebraic loop, as the message says: y = Ki∫(1 − 2y)dt settles at 1/2
/// with the time constant 1/(2 Ki); with Kp it is still a loop. Also in the linear model.
#[test]
fn an_integral_controller_breaks_the_loop() {
    let model = |kp: f64| {
        let mut d = Diagram { stop_time: 3.0, ..Default::default() };
        let r = d.add_named("R", BKind::Step { t0: 0.0, y0: 0.0, y1: 1.0 }, [0.0, 0.0]);
        let s = d.add_named("E", BKind::Sum { signs: "+-".into() }, [1.0, 0.0]);
        let g = d.add_named("G", BKind::Gain { k: 2.0 }, [3.0, 0.0]);
        // listed after the blocks that read it, so that it is evaluated before its input
        let p = d.add_named("PI", BKind::Pid { kp, ki: 1.5, kd: 0.0, n: 100.0, lo: -5.0, hi: 5.0 }, [2.0, 0.0]);
        let c = d.add_named("Sc", BKind::Scope { n: 1 }, [4.0, 0.0]);
        for (a, b, q) in [(r, s, "in1"), (s, p, "u"), (p, g, "u"), (g, s, "in2"), (p, c, "in1")] {
            wire(&mut d, a, "y", b, q);
        }
        (d, r)
    };
    let (d, r) = model(0.0);
    let o = d.simulate("m").unwrap();
    for (t, y) in o.t.iter().zip(&o.scopes[0].traces[0].2) {
        assert!((y - 0.5 * (1.0 - (-3.0 * t).exp())).abs() < 1e-3, "t = {t}: {y}");
    }
    assert!((d.linear_loop("m", r, &signals(&d)).unwrap().poles()[0].re + 3.0).abs() < 1e-6);
    let e = model(0.1).0.simulate("m").unwrap_err();
    assert!(e[0].msg.contains("algebraic loop") && e[0].msg.contains("Ki only (Kp = Kd = 0)"), "{}", e[0].msg);
}

/// D2: a parameter that only another parameter uses is used.
#[test]
fn a_parameter_used_by_another_one() {
    let mut d = Diagram::default();
    let p = |n: &str, v: f64, e: &str| MaskParam { name: n.into(), value: v, expr: e.into(), ..Default::default() };
    d.params = vec![p("k", 2.0, ""), p("w", 4.0, "2*k"), p("idle", 1.0, "")];
    chain(&mut d, BKind::Constant { v: 1.0 }, vec![BKind::Gain { k: 4.0 }]);
    let g = d.by_name("B0").unwrap().id;
    d.block_mut(g).unwrap().exprs.insert("Gain k".into(), "w".into());
    let w: Vec<String> = d.param_issues().into_iter().map(|i| i.msg).filter(|m| m.contains("not used")).collect();
    assert_eq!(w, ["model parameter idle is not used in any expression"]);
}

/// D3 and D7: too many Arduino blocks are reported before the run, by name; a run's CSV header has Ts.
#[test]
fn arduino_limits_and_csv_header() {
    let mut d = Diagram { stop_time: 0.1, ..Default::default() };
    for (i, (a, b)) in [(2, 4), (3, 5), (18, 6)].into_iter().enumerate() {
        let e = d.add_named(&format!("Enc{i}"), BKind::ArduinoEncoder { pin_a: a, pin_b: b }, [0.0, 0.0]);
        let s = d.add_named(&format!("Sc{i}"), BKind::Scope { n: 1 }, [1.0, 0.0]);
        wire(&mut d, e, "y", s, "in1");
    }
    d.arduino.board = kinetuslab::arduino::MEGA_FQBN.into();
    let msgs = |d: &Diagram| d.signal_issues().into_iter().filter(|i| i.error).map(|i| i.msg).collect::<Vec<_>>();
    let m = msgs(&d);
    assert!(m.len() == 1 && m[0].contains("3 Encoder blocks") && m[0].contains("at most 2") && m[0].contains("Enc2"), "{m:?}");
    let mut d = Diagram { stop_time: 0.1, ..Default::default() };
    d.arduino.board = kinetuslab::arduino::MEGA_FQBN.into();
    for pin in 22..39 {
        if pin == 38 {
            assert!(msgs(&d).is_empty(), "16 are fine: {:?}", msgs(&d));
        }
        d.add_named(&format!("In{pin}"), BKind::ArduinoDigitalIn { pin }, [0.0, 0.0]);
    }
    let m = msgs(&d);
    assert!(m.len() == 1 && m[0].contains("17 Arduino blocks") && m[0].contains("at most 16"), "{m:?}");

    let mut d = Diagram { stop_time: 0.1, ..Default::default() };
    d.arduino.ts = 0.02;
    chain(&mut d, BKind::ArduinoEncoder { pin_a: 2, pin_b: 3 }, vec![]);
    let mut b = Ramp { k: 0, out: vec![] };
    let o = d.simulate_hw("m", &AtomicBool::new(false), &AtomicU32::new(0), &mut HwRun { board: &mut b, real_time: false, live: None }).unwrap();
    let h = scape::scope_meta(&o, "m", None, None).header();
    assert!(h.contains("Ts = 0.02 s") && h.contains("Arduino"), "{h}");
}

/// D8: y limits the wrong way round are no limits (the plot fits its data).
#[test]
fn reversed_y_limits_are_ignored() {
    let s = ScopeStyle { ylims: vec![Some([1.0, -1.0]), Some([0.0, 2.0]), Some([3.0, 3.0]), None], ..Default::default() };
    assert_eq!([0, 1, 2, 3, 4].map(|i| s.ylim(i)), [None, Some([0.0, 2.0]), None, None, None]);
}

/// C5: no signal of a generated controller has the name of anything else the file uses, whatever a block
/// is called: every name in the files of the ready models is tried as a block's name.
#[test]
fn block_names_never_clash_in_the_julia_controller() {
    // the names that a signal's variable could hide or overwrite. Not: strings, comments, a helper
    // function's own body (its locals are its own), fields (P.k), symbols (:x), keywords (init = 0.0)
    let idents = |code: &str| {
        let mut v = std::collections::BTreeSet::new();
        let (mut helper, mut depth) = (false, 0);
        for l in code.lines() {
            if l.starts_with("    function ") { helper = true; }
            if helper {
                helper = l != "    end";
                continue;
            }
            let c: Vec<char> = l.chars().chain([' ', ' ', ' ']).collect();
            let (mut i, mut quoted) = (0, false);
            while i < c.len() {
                match c[i] {
                    '"' if i == 0 || c[i - 1] != '\\' => quoted = !quoted,
                    _ if quoted => {}
                    '#' => break,
                    '(' | '[' => depth += 1,
                    ')' | ']' => depth -= 1,
                    x if x.is_alphanumeric() || x == '_' => {
                        let s = i;
                        while c[i].is_alphanumeric() || c[i] == '_' { i += 1; }
                        // sum! is another name than sum
                        if c[i] == '!' && c[i + 1] != '=' { i += 1; }
                        let w: String = c[s..i].iter().collect();
                        let field = s > 0 && c[s - 1] == '.' && (s < 2 || c[s - 2] != '.');
                        let symbol = s > 0 && c[s - 1] == ':' && (s < 2 || " (,[".contains(c[s - 2]));
                        let keyword = depth > 0 && c[i] == ' ' && c[i + 1] == '=' && c[i + 2] == ' ';
                        if !x.is_ascii_digit() && !field && !symbol && !keyword { v.insert(w); }
                        continue;
                    }
                    _ => {}
                }
                i += 1;
            }
        }
        v
    };
    let mut models: Vec<(String, Diagram)> = vec![("mpc".into(), scape::mpc_mass_spring()), ("motor".into(), scape::elec_dc_motor(true)),
                                                 ("relay".into(), scape::relay_mass_spring()), ("lqr".into(), scape::lqr_cart_pole())];
    let f = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/pend_params.scape.json");
    let mut pend = scape::from_json(&std::fs::read_to_string(f).unwrap(), "p").unwrap().1;
    pend.apply_params();
    models.push(("pend".into(), pend));
    let mut jf = scape::relay_mass_spring();
    chain(&mut jf, BKind::SigGen { wave: Wave::Square, amp: -2.0, freq: 1.0, bias: 0.0 },
          vec![BKind::Integrator { x0: 1.0 }, tf(&[1.0], &[1.0, 1.0]), BType::StateMpc.default_kind()]);
    models.push(("states".into(), jf));
    let (mut tried, mut clash) = (0, vec![]);
    for (n, d) in &models {
        let base = d.julia_controller(n).unwrap_or_else(|e| panic!("{n}: {e}"));
        let names = idents(&base);
        for x in names.iter().filter(|x| x.len() <= 24 && x.is_ascii() && d.by_name(x).is_none()) {
            let mut d = d.clone();
            let c = d.add_named(x, BKind::Constant { v: 1234.5 }, [0.0, 900.0]);
            let s = d.add_named("ClashScope", BKind::Scope { n: 1 }, [100.0, 900.0]);
            wire(&mut d, c, "y", s, "in1");
            let Ok(code) = d.julia_controller(n) else { continue }; // not a name a block can have
            let l = code.lines().find(|l| l.contains("= 1234.5")).unwrap().trim();
            let var = l.split(" = ").next().unwrap();
            // the name is free, or it was a signal's own (x of the model: then this one got another)
            if names.contains(var) {
                clash.push(format!("{n}: a block called {x} becomes {var}"));
            }
            tried += 1;
        }
    }
    assert!(clash.is_empty(), "names the files use already:\n{}", clash.join("\n"));
    assert!(tried > 200, "{tried}");
}
