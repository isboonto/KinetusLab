//! The Julia tab's bridge against a real Julia process running KinetusLab.jl.
//! Skipped (passes with a note) when Julia or the KinetusLab.jl project is not available.

use std::time::{Duration, Instant};

use kinetuslab::core::Plant;
use kinetuslab::julia::{Julia, JuliaConfig, Setup, Signals};
use kinetuslab::mj::{self, Data};
use kinetuslab::models;

fn start() -> Option<Julia> {
    let cfg = JuliaConfig::detect();
    if cfg.project.is_empty() {
        eprintln!("skipped: KinetusLab.jl project not found");
        return None;
    }
    let mut j = match Julia::spawn(&cfg) {
        Ok(j) => j,
        Err(e) => {
            eprintln!("skipped: {e}");
            return None;
        }
    };
    let t0 = Instant::now();
    loop {
        match j.poll_hello() {
            Ok(true) => return Some(j),
            Ok(false) if t0.elapsed() < Duration::from_secs(300) => std::thread::sleep(Duration::from_millis(50)),
            Ok(false) => panic!("Julia did not start within 300 s"),
            Err(e) => panic!("Julia failed to start: {e}"),
        }
    }
}

/// The reply to `slot`'s SETUP.
fn wait_setup(j: &mut Julia, slot: &str) -> String {
    let t0 = Instant::now();
    loop {
        if let Some(l) = j.poll_setup(slot).expect("setup reply") {
            return l;
        }
        assert!(t0.elapsed() < Duration::from_secs(300), "no SETUP reply");
        std::thread::sleep(Duration::from_millis(5));
    }
}

#[test]
fn setup_parse() {
    let s = Setup::parse("READY Ts=0.005\tinputs=0,2\tinput_names=a;b\toutputs=x;theta\tqpos0=0.0,0.1\tqvel0=").unwrap();
    assert_eq!(s.ts, 0.005);
    assert_eq!(s.inputs, vec![0, 2]);
    assert_eq!(s.input_names, vec!["a", "b"]);
    assert_eq!(s.outputs, vec!["x", "theta"]);
    assert_eq!(s.qpos0, vec![0.0, 0.1]);
    assert!(s.qvel0.is_empty());
    assert!(Setup::parse("ERR boom\\nline 2").unwrap_err().contains("boom\nline 2"));
}

#[test]
fn julia_controller_balances_the_builtin_cartpole() {
    let Some(mut j) = start() else { return };
    let sd = models::system("cartpole").unwrap();
    let plant = Plant::from_system(sd, &sd.defaults()).unwrap();
    let dir = std::env::temp_dir().join(format!("mujoco_lab_julia_test_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let xml = dir.join("model.xml");
    std::fs::write(&xml, &plant.xml).unwrap();

    // a script error comes back as ERR with the message
    let bad = dir.join("bad.jl");
    std::fs::write(&bad, "controller = (t, y) -> nope(y)\n").unwrap();
    j.begin_setup("main", &xml, &bad, None).unwrap();
    let l = wait_setup(&mut j, "main");
    assert!(l.starts_with("ERR ") && l.contains("nope"), "{l}");

    // LQR designed in Julia on the app's model
    let script = dir.join("lqr.jl");
    std::fs::write(&script, r#"
plant = Plant(m; outputs = :state)
lin = linearize(plant)
K = lqr(ss(lin), Diagonal([10.0, 100.0, 1.0, 1.0]), fill(0.1, 1, 1))
controller = StateFeedback(K)
Ts = 0.005
qpos0 = [0.0, 0.15]
println("K = ", K)
"#).unwrap();
    j.begin_setup("main", &xml, &script, None).unwrap();
    let setup = Setup::parse(&wait_setup(&mut j, "main")).unwrap();
    assert_eq!(setup.ts, 0.005);
    assert_eq!(setup.inputs, vec![0]);
    assert_eq!(setup.outputs, vec!["x", "theta", "x_dot", "theta_dot"]);
    assert_eq!(setup.qpos0, vec![0.0, 0.15]);
    std::thread::sleep(Duration::from_millis(200));
    assert!(j.take_console().iter().any(|l| l.starts_with("K = ")), "the script's println reaches the console");

    // closed loop: the app simulates, Julia controls
    let mut d = Data::new(&plant.model);
    d.qpos().copy_from_slice(&setup.qpos0);
    d.forward();
    let dt = plant.dt;
    let every = (setup.ts / dt).round() as usize;
    let mut u = vec![0.0];
    let t0 = Instant::now();
    let mut calls = 0;
    for k in 0..(4.0 / dt) as usize {
        if k % every == 0 {
            let (q, v) = (d.qpos().to_vec(), d.qvel().to_vec());
            let (uu, y) = j.step("main", d.time(), &q, &v, &[], None, Duration::from_secs(30)).unwrap();
            assert_eq!(y.len(), 4);
            assert!((y[1] - q[1]).abs() < 1e-12);
            u = uu;
            calls += 1;
        }
        d.ctrl()[setup.inputs[0]] = u[0];
        d.step();
    }
    let per_call = t0.elapsed().as_secs_f64() / calls as f64;
    eprintln!("{calls} controller calls, {:.3} ms each", per_call * 1e3);
    let th = d.qpos()[1];
    assert!(th.abs() < 1e-3, "balanced: θ = {th}");
    assert!(per_call < 0.01, "a controller round trip should take well under 10 ms (got {per_call})");
    j.reset("main", Duration::from_secs(10)).unwrap();

    // the block diagram's signals: the output disturbance is added to y[k] before the controller
    // sees it, and the script reads the reference with `reference()`
    let (q, v) = (d.qpos().to_vec(), d.qvel().to_vec());
    let sig = Signals { refs: vec![0.0], dist: vec![(2, 0.05)] };
    let (_, y) = j.step("main", d.time(), &q, &v, &[], Some(&sig), Duration::from_secs(30)).unwrap();
    assert!((y[1] - q[1] - 0.05).abs() < 1e-12, "output disturbance on y[2]: {y:?} vs {q:?}");
    let refscript = dir.join("ref.jl");
    std::fs::write(&refscript, "plant = Plant(m; outputs = :state)
controller = (t, y) -> [reference() + 10 * references()[2] + y[1]]
").unwrap();
    // a second slot: loaded while the first one keeps stepping, with the app's Ts
    j.begin_setup("pid", &xml, &refscript, Some(0.002)).unwrap();
    let (_, y) = j.step("main", d.time(), &q, &v, &[], None, Duration::from_secs(30)).unwrap();
    assert_eq!(y.len(), 4, "the main slot answers while the pid slot loads");
    let ps = Setup::parse(&wait_setup(&mut j, "pid")).unwrap();
    assert_eq!(ps.ts, 0.002, "the app's sampling time wins");
    let sig = Signals { refs: vec![0.7, 0.01], dist: vec![(1, 0.1)] };
    let (u, _) = j.step("pid", 0.0, &[0.25, 0.0], &[0.0, 0.0], &[], Some(&sig), Duration::from_secs(30)).unwrap();
    assert!((u[0] - (0.7 + 0.1 + 0.25 + 0.1)).abs() < 1e-12, "u = r1 + 10 r2 + y1 + dy: {u:?}");
    let (u, _) = j.step("main", d.time(), &q, &v, &[], None, Duration::from_secs(30)).unwrap();
    assert_eq!(u.len(), 1, "the main slot still runs its LQR");
    let _ = std::fs::remove_dir_all(&dir);
    let _ = mj::version();
}
