//! The Model Builder's signal blocks written as a Julia controller (`Diagram::julia_controller`)
//! give the same motion in KinetusLab.jl as the Model Builder's own simulation.
//! Skipped (passes with a note) when Julia or the KinetusLab.jl project is not available.

use std::process::Command;

use kinetuslab::julia::JuliaConfig;
use kinetuslab::scape::{self, Diagram};

/// The mass-spring-damper in a loop with a lead-lag compensator.
fn lead_lag_loop() -> Diagram {
    let mut d = scape::relay_mass_spring();
    let id = d.by_name("Relay").unwrap().id;
    d.block_mut(id).unwrap().kind = scape::BKind::LeadLag { k: 60.0, z: 3.0, p: 30.0 };
    d
}

fn link(d: &mut Diagram, a: u32, b: u32, q: &str) {
    d.wires.push(scape::Wire::new(scape::PortRef::new(a, "y"), scape::PortRef::new(b, q)));
}

/// The MPC lab with signals called as Julia's functions and the file's own variables (C5), a square wave
/// of a negative amplitude (C4), and a loop closed by a PID with Ki only (D1).
fn awkward_names() -> Diagram {
    use scape::BKind;
    let mut d = scape::mpc_mass_spring();
    let sc = d.add_named("Names", BKind::Scope { n: 8 }, [900.0, 600.0]);
    let mut p = d.add_named("sum", BKind::SigGen { wave: scape::Wave::Square, amp: -2.0, freq: 1.5, bias: 0.25 }, [0.0, 600.0]);
    link(&mut d, p, sc, "in1");
    let tf = |k: f64| BKind::TransferFcn { num: vec![k, 1.0], den: vec![0.1, 1.0] };
    for (i, (n, k)) in [("TF", tf(0.0)), ("a_TF", tf(0.02)), ("pr", BKind::Gain { k: -1.5 }), ("length", tf(0.0)), ("c_length", BKind::Gain { k: 2.0 })].into_iter().enumerate() {
        let b = d.add_named(n, k, [100.0, 600.0]);
        link(&mut d, p, b, "u");
        link(&mut d, b, sc, &format!("in{}", i + 2));
        p = b;
    }
    let e = d.add_named("max", BKind::Sum { signs: "+-".into() }, [0.0, 800.0]);
    let g = d.add_named("clamp", BKind::Gain { k: 2.0 }, [0.0, 800.0]);
    let i = d.add_named("rem", BKind::Pid { kp: 0.0, ki: 1.5, kd: 0.0, n: 100.0, lo: -0.4, hi: 0.4 }, [0.0, 800.0]);
    link(&mut d, p, e, "in1");
    link(&mut d, e, i, "u");
    link(&mut d, i, g, "u");
    link(&mut d, g, e, "in2");
    link(&mut d, i, sc, "in7");
    link(&mut d, e, sc, "in8");
    d
}

/// C1 and C3: an exported model with an MPC and Julia Function blocks (one in a subsystem) runs from its
/// folder: the script names the code files it includes, and the Scopes are those of the diagram.
#[test]
fn an_export_with_julia_functions_runs() {
    use scape::BKind;
    let cfg = JuliaConfig::detect();
    if cfg.project.is_empty() {
        eprintln!("skipped: KinetusLab.jl project not found");
        return;
    }
    let mut d = scape::mpc_mass_spring();
    d.stop_time = 1.0;
    let reference = d.simulate("m").unwrap();
    // the reference signal passes through two Julia Functions that change nothing
    let (step, mpc) = (d.by_name("Reference").unwrap().id, d.by_name("MPC").unwrap().id);
    let a = d.add_named("Fa", BKind::JuliaFcn { n_in: 1, n_out: 1 }, [0.0, 500.0]);
    let mut inner = Diagram::default();
    let (i, f, o) = (inner.add_named("In1", BKind::Inport, [0.0, 0.0]), inner.add_named("Fb", BKind::JuliaFcn { n_in: 1, n_out: 1 }, [100.0, 0.0]),
                     inner.add_named("Out1", BKind::Outport, [200.0, 0.0]));
    inner.wires.push(scape::Wire::new(scape::PortRef::new(i, "y"), scape::PortRef::new(f, "u1")));
    inner.wires.push(scape::Wire::new(scape::PortRef::new(f, "y1"), scape::PortRef::new(o, "u")));
    let sub = d.add_named("Ctl", BKind::Subsystem { inner, mask: None }, [200.0, 500.0]);
    d.wires.retain(|w| !(w.a.block == step && w.b.block == mpc) && !(w.b.block == step && w.a.block == mpc));
    link(&mut d, step, a, "u1");
    d.wires.push(scape::Wire::new(scape::PortRef::new(a, "y1"), scape::PortRef::new(sub, "In1")));
    d.wires.push(scape::Wire::new(scape::PortRef::new(sub, "Out1"), scape::PortRef::new(mpc, "ref")));
    let p = scape::julia_program(&d, "fexp", Some(&cfg.project)).unwrap();
    let files: Vec<&str> = p.code.iter().map(|c| c.3.as_str()).collect();
    assert_eq!(files.len(), 2);
    for f in &files {
        assert!(p.controller.contains(&format!("\"{f}\"")) && p.script.contains(f), "{f}:\n{}", p.controller);
    }
    assert_eq!(p.controller.matches("jf_out(r::Real").count(), 1);
    assert!(p.script.contains("# Scope \"Position\"") && p.script.contains("sig(\"Reference\")"), "{}", p.script);
    let dir = std::env::temp_dir().join(format!("mlab_export_fcn_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    for c in &p.code {
        std::fs::write(dir.join(&c.3), "g(t, u, s) = u[1]\n").unwrap();
    }
    std::fs::write(dir.join("fexp.xml"), &p.xml).unwrap();
    std::fs::write(dir.join("fexp_controller.jl"), &p.controller).unwrap();
    let sp = dir.join("fexp.jl");
    std::fs::write(&sp, format!("{}\nforeach(v -> println(\"F \", v), sig(\"MPC\"))\n", p.script.split("## Plots").next().unwrap())).unwrap();
    let res = Command::new(&cfg.julia).arg(format!("--project={}", cfg.project)).arg("--startup-file=no").arg(&sp).output().unwrap();
    let text = String::from_utf8_lossy(&res.stdout);
    assert!(res.status.success(), "Julia failed:\n{text}\n{}", String::from_utf8_lossy(&res.stderr));
    let got: Vec<f64> = text.lines().filter_map(|l| l.strip_prefix("F ")?.parse().ok()).collect();
    let want = reference.trace("Force", "MPC").unwrap();
    assert!(got.len() + 1 >= want.len() && got.iter().zip(want).all(|(a, b)| (a - b).abs() < 1e-6));
    let _ = std::fs::remove_dir_all(&dir);
}

fn mpc_long_horizon() -> Diagram {
    let mut d = scape::mpc_mass_spring();
    for b in d.blocks.iter_mut() {
        if let scape::BKind::Mpc(m) = &mut b.kind {
            (m.nc, m.r) = (25, m.r * 1e-3);
        }
    }
    d
}

/// State MPC on a mass on a spring: holding it at the reference takes a steady force (20 N/m).
fn smpc_spring() -> Diagram {
    let mut d = scape::mpc_mass_spring();
    let id = d.by_name("MPC").unwrap().id;
    let slider = d.by_name("Slider").unwrap().id;
    if let scape::BKind::Prismatic(j) = &mut d.block_mut(slider).unwrap().kind {
        j.sense_v = true;
    }
    d.block_mut(id).unwrap().kind = scape::BKind::StateMpc(scape::StateMpcSpec { a: vec![0.0, 1.0, -20.0, -2.0], b: vec![0.0, 1.0],
        ts: 0.05, np: 30, nc: 5, q: vec![100.0, 1.0], r: 0.01, rd: 0.0, lo: -10.0, hi: 10.0, tube: false, margin: 0.0, rho: 0.1 });
    d.wires.retain(|w| !(w.b.block == id && w.b.port == "mo"));
    for (from, to) in [("p", "x1"), ("v", "x2")] {
        d.wires.push(scape::Wire::new(scape::PortRef::new(slider, from), scape::PortRef::new(id, to)));
    }
    d
}

fn rk4(mut d: Diagram) -> Diagram {
    d.integrator = scape::Integrator::Rk4;
    d
}

/// Every hinge/slider with Coulomb friction, end stops at ±20° (±0.2 m) and a ±1 force limit.
fn friction_limits(mut d: Diagram) -> Diagram {
    for b in d.blocks.iter_mut() {
        let rev = matches!(b.kind, scape::BKind::Revolute(_));
        if let scape::BKind::Revolute(j) | scape::BKind::Prismatic(j) = &mut b.kind {
            j.friction = 0.02;
            j.limited = true;
            j.range = if rev { [-20.0, 20.0] } else { [-0.2, 0.2] };
            if j.actuated {
                j.force_limit = Some(1.0);
            }
        }
    }
    d
}

fn cases() -> Vec<(&'static str, Diagram)> {
    let mut v = vec![
        ("pendulum_pid", scape::pendulum_pid()),
        ("cart_pole", scape::cart_pole_pid()),
        ("dc_motor", scape::dc_motor_servo()),
        ("quarter_car", scape::quarter_car()),
        ("spherical", scape::spherical_pendulum()),
        ("motor_pid_lab", scape::lab_motor_position_pid()),
        ("motor_tf_lab", scape::lab_motor_transfer_function()),
        ("inverted_pendulum", scape::lab_inverted_pendulum()),
        ("ball_and_plate", scape::lab_ball_and_plate()),
        ("rotary_pendulum", scape::lab_rotary_pendulum()),
        ("ball_and_beam", scape::lab_ball_and_beam()),
        ("mpc", scape::mpc_mass_spring()),
        ("names", awkward_names()),
        // a long control horizon and a small R: the QP needs its exact solve (B7)
        ("mpc_exact", mpc_long_horizon()),
        // State MPC and tube MPC (the wet road: the real car and the plan part)
        ("car_mpc", scape::car_lane_change_mpc()),
        ("smpc_spring", smpc_spring()),
        ("lqr_cart_pole", scape::lqr_cart_pole()),
        ("relay", scape::relay_mass_spring()),
        ("lead_lag", lead_lag_loop()),
        // RK4 mechanics (mj_forward + mj_step in the Builder, mj_step in Julia) and the joint
        // nonlinearities (F143, F144)
        ("motor_pid_lab_rk4", rk4(scape::lab_motor_position_pid())),
        ("inverted_pendulum_rk4", rk4(scape::lab_inverted_pendulum())),
        ("lqr_cart_pole_rk4", rk4(scape::lqr_cart_pole())),
        ("pendulum_pid_friction_limits", friction_limits(scape::pendulum_pid())),
    ];
    for (_, d) in v.iter_mut() {
        d.stop_time = d.stop_time.min(3.0);
    }
    v
}

#[test]
fn generated_controller_reads_well() {
    let s = scape::pendulum_pid().julia_controller("pendulum").unwrap();
    assert!(s.starts_with("# KinetusLab's controller for \"pendulum\""));
    assert!(s.contains("function (p::Plant, Ts::Real)"));
    assert!(s.contains("BlockController(f, s0, probes; Ts = Ts)"));
    // every case generates
    for (n, d) in cases() {
        d.julia_controller(n).unwrap_or_else(|e| panic!("{n}: {e}"));
    }
    // a broken diagram reports why
    assert!(Diagram::default().julia_controller("x").is_err());
}

#[test]
fn julia_runs_the_same_loop_as_the_model_builder() {
    let cfg = JuliaConfig::detect();
    if cfg.project.is_empty() {
        eprintln!("skipped: KinetusLab.jl project not found");
        return;
    }
    let dir = std::env::temp_dir().join(format!("mlab_scape_julia_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let mut script = String::from("using KinetusLab\n");
    let mut builder = vec![];
    for (n, d) in cases() {
        let ph = d.physics(n).unwrap();
        let xml = dir.join(format!("{n}.xml"));
        std::fs::write(&xml, &ph.xml).unwrap();
        std::fs::write(dir.join(format!("{n}_controller.jl")), d.julia_controller(n).unwrap()).unwrap();
        let out = d.simulate(n).unwrap();
        builder.push((n, out));
        let jp = |p: &std::path::Path| p.display().to_string().replace('\\', "/");
        script += &format!(
            "let m = load_model(\"{x}\"), p = Plant(m), make = include(\"{c}\")\n\
             \x20   ctrl, q0, v0 = Base.invokelatest(make, p, m.timestep)\n\
             \x20   pr = Vector{{Float64}}[]\n\
             \x20   r = simulate(p, ctrl; T = {t}, Ts = m.timestep, qpos = q0, qvel = v0, record = (t, y, u) -> push!(pr, copy(ctrl.probes)))\n\
             \x20   open(\"{o}\", \"w\") do io\n\
             \x20       for k in axes(r.qpos, 1)\n\
             \x20           println(io, join(r.qpos[k, :], ' '))\n\
             \x20       end\n\
             \x20   end\n\
             \x20   open(\"{o}.probes\", \"w\") do io\n\
             \x20       println(io, join(ctrl.probe_names, '\\t'))\n\
             \x20       foreach(v -> println(io, join(v, ' ')), pr)\n\
             \x20   end\n\
             end\n",
            x = jp(&xml), c = jp(&dir.join(format!("{n}_controller.jl"))), t = d.stop_time, o = jp(&dir.join(format!("{n}.out"))));
    }
    let sp = dir.join("run.jl");
    std::fs::write(&sp, &script).unwrap();
    let res = Command::new(&cfg.julia).arg(format!("--project={}", cfg.project)).arg("--startup-file=no").arg(&sp).output();
    let res = match res {
        Ok(r) => r,
        Err(e) => {
            eprintln!("skipped: could not start Julia ({e})");
            return;
        }
    };
    assert!(res.status.success(), "Julia failed:\n{}\n{}", String::from_utf8_lossy(&res.stdout), String::from_utf8_lossy(&res.stderr));
    for (n, out) in builder {
        let text = std::fs::read_to_string(dir.join(format!("{n}.out"))).unwrap();
        let rows: Vec<Vec<f64>> = text.lines().map(|l| l.split_whitespace().map(|x| x.parse().unwrap()).collect()).collect();
        assert_eq!(rows.len(), out.t.len(), "{n}: number of samples");
        let mut worst: f64 = 0.0;
        for (k, row) in rows.iter().enumerate() {
            assert_eq!(row.len(), out.nq, "{n}: nq");
            for (i, v) in row.iter().enumerate() {
                worst = worst.max((v - out.qpos[k * out.nq + i]).abs());
            }
        }
        let moved = out.qpos.iter().enumerate().map(|(k, v)| (v - out.qpos[k % out.nq]).abs()).fold(0.0, f64::max);
        assert!(moved > 1e-3, "{n}: the model hardly moves ({moved}): not a useful comparison");
        eprintln!("{n}: largest qpos difference Julia vs KinetusLab = {worst:.3e}");
        assert!(worst < 1e-6, "{n}: Julia and KinetusLab differ by {worst}");
        // the Scope signals Julia reports (probes) are the Builder's Scope traces
        let text = std::fs::read_to_string(dir.join(format!("{n}.out.probes"))).unwrap();
        let mut lines = text.lines();
        let names: Vec<&str> = lines.next().unwrap().split('\t').filter(|s| !s.is_empty()).collect();
        let rows: Vec<Vec<f64>> = lines.map(|l| l.split_whitespace().map(|x| x.parse().unwrap()).collect()).collect();
        assert!(!names.is_empty(), "{n}: no Scope signals reported");
        assert_eq!(rows.len(), out.t.len(), "{n}: probe samples");
        let mut pworst: f64 = 0.0;
        for (j, name) in names.iter().enumerate() {
            let tr = out.scopes.iter().flat_map(|s| s.traces.iter()).find(|t| t.0 == *name)
                .unwrap_or_else(|| panic!("{n}: no Scope trace {name}"));
            for (k, row) in rows.iter().enumerate() {
                pworst = pworst.max((row[j] - tr.2[k]).abs());
            }
        }
        eprintln!("{n}: {} Scope signals, largest difference {pworst:.3e}", names.len());
        assert!(pworst < 1e-6, "{n}: Julia's Scope signals differ from the Builder's by {pworst}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// The app's Linearisation page and KinetusLab.jl's `linearize` use one method and give the same A, B.
#[test]
fn julia_and_the_app_linearise_the_same() {
    use kinetuslab::core::{self, Plant};
    use kinetuslab::models::{self, Params};
    let cfg = JuliaConfig::detect();
    if cfg.project.is_empty() {
        eprintln!("skipped: KinetusLab.jl project not found");
        return;
    }
    let dir = std::env::temp_dir().join(format!("mlab_lin_julia_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let sys = |k: &str| Plant::from_system(models::system(k).unwrap(), &Params::new()).unwrap().xml;
    let cases: Vec<(String, String)> = vec![
        ("msd".into(), core::with_timestep(&sys("msd"), 0.01)),
        ("dc_motor_1ms".into(), sys("dc_motor")),
        ("dc_motor_10ms".into(), core::with_timestep(&sys("dc_motor"), 0.01)),
        ("cartpole".into(), sys("cartpole")),
        ("lab4a".into(), scape::lab_motor_transfer_function().physics("lab4a").unwrap().xml),
    ];
    let jp = |p: &std::path::Path| p.display().to_string().replace('\\', "/");
    let mut script = String::from("using KinetusLab\n");
    let mut app = vec![];
    for (n, xml) in &cases {
        let path = dir.join(format!("{n}.xml"));
        std::fs::write(&path, xml).unwrap();
        let p = Plant::new(xml, n, None, None, None).unwrap();
        app.push(core::linearize(&p, &p.zero_state(), &vec![0.0; p.nu()], 1e-6, true));
        script += &format!(
            "let p = Plant(load_model(\"{x}\")), lin = linearize(p)\n\
             \x20   open(\"{o}\", \"w\") do io\n\
             \x20       println(io, join(vec(permutedims(lin.A)), ' '))\n\
             \x20       println(io, join(vec(permutedims(lin.B)), ' '))\n\
             \x20   end\n\
             end\n", x = jp(&path), o = jp(&dir.join(format!("{n}.lin"))));
    }
    let sp = dir.join("lin.jl");
    std::fs::write(&sp, &script).unwrap();
    let res = match Command::new(&cfg.julia).arg(format!("--project={}", cfg.project)).arg("--startup-file=no").arg(&sp).output() {
        Ok(r) => r,
        Err(e) => {
            eprintln!("skipped: could not start Julia ({e})");
            return;
        }
    };
    assert!(res.status.success(), "Julia failed:\n{}\n{}", String::from_utf8_lossy(&res.stdout), String::from_utf8_lossy(&res.stderr));
    for ((n, _), lin) in cases.iter().zip(&app) {
        let text = std::fs::read_to_string(dir.join(format!("{n}.lin"))).unwrap();
        let mut lines = text.lines();
        let parse = |l: &str| -> Vec<f64> { l.split_whitespace().map(|x| x.parse().unwrap()).collect() };
        let (ja, jb) = (parse(lines.next().unwrap()), parse(lines.next().unwrap_or("")));
        let (nx, nu) = (lin.a.nrows(), lin.b.ncols());
        assert_eq!(ja.len(), nx * nx, "{n}: A size");
        assert_eq!(jb.len(), nx * nu, "{n}: B size");
        let scale = lin.a.abs().max().max(lin.b.abs().max()).max(1.0);
        let mut worst: f64 = 0.0;
        for i in 0..nx {
            for j in 0..nx {
                worst = worst.max((ja[i * nx + j] - lin.a[(i, j)]).abs());
            }
            for j in 0..nu {
                worst = worst.max((jb[i * nu + j] - lin.b[(i, j)]).abs());
            }
        }
        eprintln!("{n}: largest |A, B| difference Julia vs app = {worst:.3e} (scale {scale:.3e})");
        assert!(worst <= 1e-9 * scale, "{n}: Julia and the app linearise differently by {worst}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// F200: "Try it in Julia" is a preset PID loop for the current system (gains with their signs,
/// the controlled output, the reference, the initial tilt), and it does in Julia what the page does:
/// the msd follows its step, the cart-pole and the Furuta pendulum stay up.
#[test]
fn try_snippet_matches_pid_page() {
    use kinetuslab::core::Plant;
    use kinetuslab::gui::tab_julia;
    use kinetuslab::models::{self, Params};
    let dir = std::env::temp_dir().join(format!("mlab_try_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let jp = |p: &std::path::Path| p.display().to_string().replace('\\', "/");
    let mut script = String::from("using KinetusLab\n");
    let mut checks = vec![];
    for key in ["msd", "cartpole", "furuta"] {
        let p = Plant::from_system(models::system(key).unwrap(), &Params::new()).unwrap();
        let spec = tab_julia::pid_page_defaults(&p);
        let s = tab_julia::try_snippet(&p, &spec);
        eprintln!("--- {key}\n{s}");
        // by pattern: the page's gains with their signs, the controlled output by index and name
        let k = spec.outs[0];
        let [kp, ki, kd] = spec.gains[0];
        let n = kinetuslab::export::fmt_num;
        assert!(s.contains("a PID loop for "), "{s}");
        assert!(s.contains(&format!("kp = {}, ki = {},", n(kp), n(ki))) && s.contains(&format!("kd = {}", n(kd))), "{s}");
        assert!(s.contains(&format!("# {}", p.outputs[k].name)), "{s}");
        if key != "msd" {
            assert!(kp < 0.0 && s.contains("qpos = ["), "{key}: negative gains and the initial tilt\n{s}");
        }
        // run it in Julia: the model from a file instead of the app, simulate instead of animate!
        let xml = dir.join(format!("{key}.xml"));
        std::fs::write(&xml, &p.xml).unwrap();
        let body = s.replace("using KinetusLab\n", "")
            .replace("lab = connect_lab()   # this app\n", "")
            .replace("m = lab_model(lab)    # its model\n", &format!("m = load_model(\"{}\")\n", jp(&xml)))
            .replace("T, Ts = lab_timing(lab)  # this page\n", "T, Ts = 5.0, 0.001\n")
            .replace("animate!(lab, p, pid;", "simulate(p, pid; T = T,")
            .replace("animate!(lab, p, pid)", "simulate(p, pid; T = T)");
        // (comments may name show!(lab, …): only code counts)
        assert!(!body.lines().filter(|l| !l.trim_start().starts_with('#')).any(|l| l.contains("(lab") || l.contains("= lab")), "{key}: the snippet uses the app beyond connect/model/timing/animate\n{body}");
        let out = dir.join(format!("{key}.txt"));
        script += &format!("let\n{body}\n    k = {}\n    open(\"{}\", \"w\") do io\n        println(io, join(res.y[:, k], ' '))\n        println(io, join(res.t, ' '))\n    end\nend\n",
                           s.lines().find_map(|l| l.trim().strip_prefix("output = ").and_then(|x| x.split(',').next()))
                               .expect("output = k"), jp(&out));
        checks.push((key, out));
    }
    let cfg = JuliaConfig::detect();
    if cfg.project.is_empty() {
        eprintln!("skipped running: KinetusLab.jl project not found");
        return;
    }
    let sp = dir.join("try.jl");
    std::fs::write(&sp, &script).unwrap();
    let res = match Command::new(&cfg.julia).arg(format!("--project={}", cfg.project)).arg("--startup-file=no").arg(&sp).output() {
        Ok(r) => r,
        Err(e) => {
            eprintln!("skipped running: could not start Julia ({e})");
            return;
        }
    };
    assert!(res.status.success(), "Julia failed:\n{}\n{}", String::from_utf8_lossy(&res.stdout), String::from_utf8_lossy(&res.stderr));
    for (key, out) in checks {
        let text = std::fs::read_to_string(&out).unwrap();
        let mut l = text.lines();
        let parse = |l: &str| -> Vec<f64> { l.split_whitespace().map(|x| x.parse().unwrap()).collect() };
        let (y, t) = (parse(l.next().unwrap()), parse(l.next().unwrap()));
        let last = *y.last().unwrap();
        let after = y.iter().zip(&t).filter(|(_, t)| **t >= 0.1).fold(0.0f64, |a, (y, _)| a.max(y.abs()));
        eprintln!("{key}: y(5 s) = {last:.5}, max |y| after 0.1 s = {after:.4}");
        match key {
            "msd" => assert!((last - 0.1).abs() < 0.005, "msd: y(5) = {last}"),
            _ => assert!(after < 0.1 && last.abs() < 0.01, "{key}: |θ| = {after} after 0.1 s, θ(5) = {last}"),
        }
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// N2: the Relay lab with its Relay replaced by a Julia Function block whose code is the same relay:
/// the template has the block's ports, KinetusLab's own run refuses it (it runs in Julia), and Julia's
/// run equals KinetusLab's run of the original Relay.
#[test]
fn julia_function_block_runs_in_julia() {
    let reference = scape::relay_mass_spring();
    let (on, off, y_on, y_off) = match reference.by_name("Relay").unwrap().kind {
        scape::BKind::Relay { on, off, y_on, y_off } => (on, off, y_on, y_off),
        _ => unreachable!(),
    };
    let mut d = reference.clone();
    let id = d.by_name("Relay").unwrap().id;
    d.block_mut(id).unwrap().kind = scape::BKind::JuliaFcn { n_in: 1, n_out: 1 };
    for w in d.wires.iter_mut() {
        for r in [&mut w.a, &mut w.b] {
            if r.block == id {
                r.port = if r.port == "u" { "u1".into() } else { "y1".into() };
            }
        }
    }
    // the template: one input, one output, a function named after the block
    let t = scape::julia_fcn_template("relay_jf", "Relay", 1, 1);
    assert!(t.contains("# 1 input (u1) and 1 output (y1)"), "{t}");
    assert!(t.contains("function Relay(t, u, s)") && t.contains("return y1"));
    let t3 = scape::julia_fcn_template("m", "My ctrl", 3, 2);
    assert!(t3.contains("function My_ctrl(t, u, s)") && t3.contains("u3 = u[3]") && t3.contains("return (y1, y2)"));
    assert_eq!(scape::julia_fcn_file("m", "My ctrl"), "m_My_ctrl.jl");
    // KinetusLab's simulator does not run Julia: it says where the model runs
    let e = d.simulate("relay_jf").unwrap_err();
    assert!(e[0].msg.contains("runs in Julia"), "{}", e[0].msg);
    let code = d.julia_controller("relay_jf").unwrap();
    assert!(code.contains("include(joinpath(@__DIR__, \"relay_jf_Relay.jl\"))"), "{code}");

    let cfg = JuliaConfig::detect();
    if cfg.project.is_empty() {
        eprintln!("skipped: KinetusLab.jl project not found");
        return;
    }
    let dir = std::env::temp_dir().join(format!("mlab_julia_fcn_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let n = "relay_jf";
    std::fs::write(dir.join(format!("{n}.xml")), &d.physics(n).unwrap().xml).unwrap();
    std::fs::write(dir.join(format!("{n}_controller.jl")), &code).unwrap();
    let jf = |v: f64| format!("{v:?}");
    std::fs::write(dir.join("relay_jf_Relay.jl"), format!(
        "function Relay(t, u, s)\n    on = u[1] >= {} || (u[1] > {} && get(s, :on, false))\n    s[:on] = on\n    return on ? {} : {}\nend\n",
        jf(on), jf(off), jf(y_on), jf(y_off))).unwrap();
    let jp = |p: &std::path::Path| p.display().to_string().replace('\\', "/");
    // the templates run as written: one number for one output, a tuple for several
    std::fs::write(dir.join("t31.jl"), &t3).unwrap();
    std::fs::write(dir.join("t11.jl"), &t).unwrap();
    let check = format!(
        "g = include(\"{a}\"); r = g(0.1, [1.0, 2.0, 3.0], Dict{{Symbol, Any}}()); @assert r isa Tuple && length(r) == 2\n\
         h = include(\"{b}\"); s = Dict{{Symbol, Any}}(); h(0.0, [0.5], s); y = h(0.01, [0.5], s)\n\
         @assert y isa Real && y > 5.0 \"PI of 0.5: $y\"\n",
        a = jp(&dir.join("t31.jl")), b = jp(&dir.join("t11.jl")));
    let script = check + &format!(
        "using KinetusLab\nlet m = load_model(\"{x}\"), p = Plant(m), make = include(\"{c}\")\n\
         \x20   ctrl, q0, v0 = Base.invokelatest(make, p, m.timestep)\n\
         \x20   r = simulate(p, ctrl; T = {t}, Ts = m.timestep, qpos = q0, qvel = v0)\n\
         \x20   open(\"{o}\", \"w\") do io\n\
         \x20       for k in axes(r.qpos, 1)\n\
         \x20           println(io, join(r.qpos[k, :], ' '))\n\
         \x20       end\n\
         \x20   end\n\
         end\n",
        x = jp(&dir.join(format!("{n}.xml"))), c = jp(&dir.join(format!("{n}_controller.jl"))),
        t = d.stop_time, o = jp(&dir.join(format!("{n}.out"))));
    let sp = dir.join("run.jl");
    std::fs::write(&sp, script).unwrap();
    let res = match Command::new(&cfg.julia).arg(format!("--project={}", cfg.project)).arg("--startup-file=no").arg(&sp).output() {
        Ok(r) => r,
        Err(e) => {
            eprintln!("skipped: could not start Julia ({e})");
            return;
        }
    };
    assert!(res.status.success(), "Julia failed:\n{}\n{}", String::from_utf8_lossy(&res.stdout), String::from_utf8_lossy(&res.stderr));
    let out = reference.simulate(n).unwrap();
    let text = std::fs::read_to_string(dir.join(format!("{n}.out"))).unwrap();
    let rows: Vec<Vec<f64>> = text.lines().map(|l| l.split_whitespace().map(|x| x.parse().unwrap()).collect()).collect();
    assert_eq!(rows.len(), out.t.len(), "number of samples");
    let mut worst: f64 = 0.0;
    for (k, row) in rows.iter().enumerate() {
        for (i, v) in row.iter().enumerate() {
            worst = worst.max((v - out.qpos[k * out.nq + i]).abs());
        }
    }
    let moved = out.qpos.iter().enumerate().map(|(k, v)| (v - out.qpos[k % out.nq]).abs()).fold(0.0, f64::max);
    assert!(moved > 1e-3, "the model hardly moves ({moved})");
    eprintln!("Julia Function relay vs KinetusLab's Relay: largest qpos difference {worst:.3e}");
    assert!(worst < 1e-6, "Julia Function and Relay differ by {worst}");
    let _ = std::fs::remove_dir_all(&dir);
}

/// Every model of the start page (New model or example): does it run in Julia (MJCF plant plus the
/// generated controller), and does Julia give the same motion and Scope signals as KinetusLab?
/// Prints one line per model (`--nocapture`).
#[test]
fn every_gallery_model_runs_the_same_in_julia() {
    let cfg = JuliaConfig::detect();
    if cfg.project.is_empty() {
        eprintln!("skipped: KinetusLab.jl project not found");
        return;
    }
    let dir = std::env::temp_dir().join(format!("mlab_gallery_julia_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let jp = |p: &std::path::Path| p.display().to_string().replace('\\', "/");
    let mut script = String::from("using KinetusLab\n");
    let mut runs = vec![];
    let mut report = vec![];
    for (k, (sec, name, d)) in scape::gallery().into_iter().enumerate() {
        let n = format!("m{k}");
        let ph = match d.physics(&n) {
            Ok(p) => p,
            Err(e) => {
                report.push(format!("NO PLANT  {sec} / {name}: {}", e.iter().map(|i| i.msg.clone()).collect::<Vec<_>>().join("; ")));
                continue;
            }
        };
        let ctrl = match d.julia_controller(&n) {
            Ok(c) => c,
            Err(e) => {
                report.push(format!("NO JULIA  {sec} / {name}: {e}"));
                continue;
            }
        };
        let xml = dir.join(format!("{n}.xml"));
        std::fs::write(&xml, &ph.xml).unwrap();
        std::fs::write(dir.join(format!("{n}_controller.jl")), ctrl).unwrap();
        let out = d.simulate(&n).unwrap();
        script += &format!(
            "let m = load_model(\"{x}\"), p = Plant(m), make = include(\"{c}\")\n\
             \x20   ctrl, q0, v0 = Base.invokelatest(make, p, m.timestep)\n\
             \x20   pr = Vector{{Float64}}[]\n\
             \x20   r = simulate(p, ctrl; T = {t}, Ts = m.timestep, qpos = q0, qvel = v0, record = (t, y, u) -> push!(pr, copy(ctrl.probes)))\n\
             \x20   open(\"{o}\", \"w\") do io\n\
             \x20       for k in axes(r.qpos, 1)\n\
             \x20           println(io, join(r.qpos[k, :], ' '))\n\
             \x20       end\n\
             \x20   end\n\
             \x20   open(\"{o}.probes\", \"w\") do io\n\
             \x20       println(io, join(ctrl.probe_names, '\\t'))\n\
             \x20       foreach(v -> println(io, join(v, ' ')), pr)\n\
             \x20   end\n\
             end\n",
            x = jp(&xml), c = jp(&dir.join(format!("{n}_controller.jl"))), t = d.stop_time, o = jp(&dir.join(format!("{n}.out"))));
        runs.push((n, sec, name, out));
    }
    let sp = dir.join("run.jl");
    std::fs::write(&sp, &script).unwrap();
    let res = Command::new(&cfg.julia).arg(format!("--project={}", cfg.project)).arg("--startup-file=no").arg(&sp).output().unwrap();
    assert!(res.status.success(), "Julia failed:\n{}\n{}", String::from_utf8_lossy(&res.stdout), String::from_utf8_lossy(&res.stderr));
    let mut bad = 0;
    for (n, sec, name, out) in runs {
        let text = std::fs::read_to_string(dir.join(format!("{n}.out"))).unwrap();
        let rows: Vec<Vec<f64>> = text.lines().map(|l| l.split_whitespace().map(|x| x.parse().unwrap()).collect()).collect();
        let mut worst: f64 = if rows.len() == out.t.len() { 0.0 } else { f64::INFINITY };
        for (k, row) in rows.iter().enumerate().take(out.t.len()) {
            for (i, v) in row.iter().enumerate() {
                worst = worst.max((v - out.qpos[k * out.nq + i]).abs());
            }
        }
        let text = std::fs::read_to_string(dir.join(format!("{n}.out.probes"))).unwrap();
        let mut lines = text.lines();
        let names: Vec<&str> = lines.next().unwrap_or("").split('\t').filter(|s| !s.is_empty()).collect();
        let prow: Vec<Vec<f64>> = lines.map(|l| l.split_whitespace().map(|x| x.parse().unwrap()).collect()).collect();
        let mut pworst: f64 = 0.0;
        for (j, pn) in names.iter().enumerate() {
            match out.scopes.iter().flat_map(|s| s.traces.iter()).find(|t| t.0 == *pn) {
                Some(tr) => for (k, row) in prow.iter().enumerate().take(tr.2.len()) {
                    pworst = pworst.max((row[j] - tr.2[k]).abs());
                },
                None => pworst = f64::INFINITY,
            }
        }
        let ok = worst < 1e-6 && pworst < 1e-6;
        if !ok {
            bad += 1;
        }
        report.push(format!("{}  {sec} / {name}: qpos {worst:.1e}, {} Scope signals {pworst:.1e}", if ok { "SAME    " } else { "DIFFERS " }, names.len()));
    }
    for l in &report {
        eprintln!("{l}");
    }
    let _ = std::fs::remove_dir_all(&dir);
    assert_eq!(bad, 0, "models that differ in Julia");
}

/// File ▸ Export as Julia code: the exported program (MJCF, controller, script) runs on its own in
/// Julia and its Scope signals match ▶ Run in the app (the plots left out: no windows in a test).
#[test]
fn exported_julia_program_runs_and_matches() {
    let cfg = JuliaConfig::detect();
    if cfg.project.is_empty() {
        eprintln!("skipped: KinetusLab.jl project not found");
        return;
    }
    let dir = std::env::temp_dir().join(format!("mlab_export_julia_{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    // a model with parameters: the script passes them to make (mechanism, joint start, PID, lead-lag)
    let pend = {
        let f = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/pend_params.scape.json");
        let mut d = scape::from_json(&std::fs::read_to_string(f).unwrap(), "pend_params").unwrap().1;
        d.apply_params();
        d
    };
    for (name, d) in [("car_mpc", scape::car_lane_change_mpc()), ("pid_msd", scape::gallery().into_iter().next().unwrap().2), ("pend_params", pend),
                          ("elec_rc", scape::elec_rc()), ("elec_motor_pi", scape::elec_dc_motor(true)), ("waves", wave_model())] {
        let p = scape::julia_program(&d, name, Some(&cfg.project)).unwrap();
        assert!(p.script.contains("using GLMakie") && p.script.contains("display(GLMakie.Screen(), fig)"));
        if name == "pend_params" {
            assert!(p.script.contains("params = (\n") && p.script.contains("make(p, Ts; params...)"), "{}", p.script);
        }
        std::fs::write(dir.join(format!("{name}.xml")), &p.xml).unwrap();
        std::fs::write(dir.join(format!("{name}_controller.jl")), &p.controller).unwrap();
        // the script up to its plots, then the signals to a file
        let head = p.script.split("## Plots").next().unwrap();
        let out = dir.join(format!("{name}.sig")).display().to_string().replace('\\', "/");
        let script = format!("{head}\nopen(\"{out}\", \"w\") do io\n    println(io, join(ctrl.probe_names, '\\t'))\n    \
                              for k in axes(S, 1)\n        println(io, join(S[k, :], ' '))\n    end\nend\n");
        let sp = dir.join(format!("{name}.jl"));
        std::fs::write(&sp, script).unwrap();
        let res = Command::new(&cfg.julia).arg(format!("--project={}", cfg.project)).arg("--startup-file=no").arg(&sp).output().unwrap();
        assert!(res.status.success(), "Julia failed:\n{}\n{}", String::from_utf8_lossy(&res.stdout), String::from_utf8_lossy(&res.stderr));
        let app = d.clone().simulate(name).unwrap();
        let text = std::fs::read_to_string(dir.join(format!("{name}.sig"))).unwrap();
        let mut lines = text.lines();
        let names: Vec<&str> = lines.next().unwrap().split('\t').collect();
        let rows: Vec<Vec<f64>> = lines.map(|l| l.split_whitespace().map(|x| x.parse().unwrap()).collect()).collect();
        assert!(!names.is_empty() && rows.len() + 1 >= app.t.len(), "{name}: {} rows for {} samples", rows.len(), app.t.len());
        let mut worst: f64 = 0.0;
        for (j, n) in names.iter().enumerate() {
            let tr = app.scopes.iter().flat_map(|s| s.traces.iter()).find(|t| t.0 == *n).unwrap();
            for (k, row) in rows.iter().enumerate().take(tr.2.len()) {
                worst = worst.max((row[j] - tr.2[k]).abs());
            }
        }
        eprintln!("{name}: {} signals, {} samples, largest difference {worst:.1e}", names.len(), rows.len());
        assert!(worst < 1e-6, "{name}: Julia differs from the app by {worst}");
    }
    let _ = std::fs::remove_dir_all(&dir);
}

/// The RC circuit with a constant 9 V source and the four Signal Generator waves (as tests/scape.rs).
fn wave_model() -> scape::Diagram {
    use scape::{BKind, PortRef};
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
