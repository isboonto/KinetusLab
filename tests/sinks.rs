//! The sinks besides the Scope: Display, To File and To Workspace (as Simulink's). They record what
//! they receive, write their file or Julia script after a run, are checked, stay out of the analyses,
//! and work inside subsystems and on an Arduino run.

use kinetuslab::arduino::FakeBoard;
use kinetuslab::scape::{self, BKind, BType, Diagram, HwRun, PortRef, Wire};
use std::sync::atomic::{AtomicBool, AtomicU32};
use std::sync::{Arc, Mutex};

/// A ramp of slope 2 through a Gain of 0.5 into the three sinks (and a Scope): the sinks see y = t.
fn model() -> Diagram {
    let mut d = Diagram { stop_time: 1.0, timestep: 0.01, ..Default::default() };
    let r = d.add_named("Ramp", BKind::Ramp { t0: 0.0, slope: 2.0 }, [0.0, 0.0]);
    let g = d.add_named("Half", BKind::Gain { k: 0.5 }, [150.0, 0.0]);
    let disp = d.add_named("Show", BKind::Display { digits: 4 }, [300.0, 0.0]);
    let file = d.add_named("Save", BKind::ToFile { file: "ramp_out".into() }, [300.0, 100.0]);
    let ws = d.add_named("Keep", BKind::ToWorkspace { var: "yout".into() }, [300.0, 200.0]);
    let sc = d.add_named("Scope", BKind::Scope { n: 1 }, [300.0, 300.0]);
    d.wires.push(Wire::new(PortRef::new(r, "y"), PortRef::new(g, "u")));
    for b in [disp, file, ws] {
        d.wires.push(Wire::new(PortRef::new(g, "y"), PortRef::new(b, "u")));
    }
    d.wires.push(Wire::new(PortRef::new(g, "y"), PortRef::new(sc, "in1")));
    d
}

fn tmp(name: &str) -> std::path::PathBuf {
    let d = std::env::temp_dir().join("kinetuslab_sinks_test").join(name);
    let _ = std::fs::remove_dir_all(&d);
    std::fs::create_dir_all(&d).unwrap();
    d
}

/// Each sink records its input at every time of the run; a Display shows the last value.
#[test]
fn sinks_record_what_they_receive() {
    let d = model();
    let out = d.simulate("sinks").unwrap();
    assert_eq!(out.sinks.len(), 3);
    for sk in &out.sinks {
        assert_eq!(sk.values.len(), out.t.len(), "{}", sk.name);
        assert_eq!(sk.signal, "Half");
        for (t, v) in out.t.iter().zip(&sk.values) {
            assert!((v - t).abs() < 1e-9, "{}: {v} at t = {t}", sk.name);
        }
    }
    let show = out.sinks.iter().find(|s| s.kind == Some(BType::Display)).unwrap();
    assert_eq!(show.shown().as_deref(), Some("1.000"));
    assert_eq!(out.sinks.iter().find(|s| s.kind == Some(BType::ToWorkspace)).unwrap().target, "yout");
    // the Scope still gets its signal
    assert_eq!(out.scopes.len(), 1);
}

/// To File writes a CSV (".csv" added, a relative name in the given folder); To Workspace writes a
/// Julia script that loads var.time and var.data with Base Julia only.
#[test]
fn files_and_the_workspace_script() {
    let out = model().simulate("sinks").unwrap();
    let dir = tmp("files");
    let lines = scape::write_sink_files(&out, &dir);
    assert_eq!(lines.len(), 1);
    assert!(lines[0].0 && lines[0].1.contains("101 rows"), "{:?}", lines);
    let csv = std::fs::read_to_string(dir.join("ramp_out.csv")).unwrap();
    let rows: Vec<&str> = csv.lines().collect();
    assert_eq!(rows[0], "t,Half");
    assert_eq!(rows.len(), 102);
    let last: Vec<f64> = rows[101].split(',').map(|x| x.parse().unwrap()).collect();
    assert!((last[0] - 1.0).abs() < 1e-9 && (last[1] - 1.0).abs() < 1e-9, "{}", rows[101]);
    // an absolute path is kept
    let abs = dir.join("sub_abs.csv");
    assert_eq!(scape::sink_file_path(abs.to_str().unwrap(), &std::path::PathBuf::from("C:/elsewhere")), abs);
    // a file it cannot write is reported, not a panic
    let mut bad = out.clone();
    bad.sinks.iter_mut().find(|s| s.kind == Some(BType::ToFile)).unwrap().target = "no_such_dir/x.csv".into();
    let l = scape::write_sink_files(&bad, &dir);
    assert!(!l[0].0 && l[0].1.contains("could not write"), "{l:?}");

    let script = scape::workspace_script(&out, &dir, "ramp").unwrap().unwrap();
    assert_eq!(script.file_name().unwrap(), "ramp_workspace.jl");
    let jl = std::fs::read_to_string(&script).unwrap();
    assert!(jl.contains("yout = let rows") && jl.contains("time = Base.first.(rows), data = Base.last.(rows)"), "{jl}");
    assert!(!jl.contains("using "), "Base Julia only");
    assert!(dir.join("ramp_yout.csv").is_file());
    // no To Workspace block: no script
    let mut none = out.clone();
    none.sinks.retain(|s| s.kind != Some(BType::ToWorkspace));
    assert!(scape::workspace_script(&none, &dir, "ramp").unwrap().is_none());
}

/// Names are checked: a To Workspace variable must be a Julia name, two blocks cannot write the same
/// variable or file, and an unwired sink is a warning.
#[test]
fn sink_names_are_checked() {
    for (v, ok) in [("simout", true), ("y_2", true), ("_x", true), ("2y", false), ("my var", false), ("end", false), ("", false)] {
        assert_eq!(scape::julia_var_ok(v).is_ok(), ok, "{v}");
    }
    let mut d = model();
    let id = d.by_name("Keep").unwrap().id;
    d.block_mut(id).unwrap().kind = BKind::ToWorkspace { var: "for".into() };
    let e = d.signal_issues();
    assert!(e.iter().any(|i| i.error && i.msg.contains("keyword")), "{e:?}");
    // the same variable twice
    d.block_mut(id).unwrap().kind = BKind::ToWorkspace { var: "yout".into() };
    let g = d.by_name("Half").unwrap().id;
    let w2 = d.add_named("Keep2", BKind::ToWorkspace { var: "yout".into() }, [500.0, 200.0]);
    d.wires.push(Wire::new(PortRef::new(g, "y"), PortRef::new(w2, "u")));
    let e = d.signal_issues();
    assert!(e.iter().any(|i| i.error && i.msg.contains("Keep") && i.msg.contains("variable")), "{e:?}");
    // the same file twice (case does not matter on Windows)
    let mut d = model();
    let f2 = d.add_named("Save2", BKind::ToFile { file: "RAMP_OUT".into() }, [500.0, 100.0]);
    let g = d.by_name("Half").unwrap().id;
    d.wires.push(Wire::new(PortRef::new(g, "y"), PortRef::new(f2, "u")));
    assert!(d.signal_issues().iter().any(|i| i.error && i.msg.contains("file")));
    // unwired: a warning, and the run still goes
    let mut d = model();
    d.add_named("Loose", BKind::Display { digits: 4 }, [0.0, 400.0]);
    let w = d.signal_issues();
    assert!(w.iter().any(|i| !i.error && i.msg.contains("Loose.u is not connected")), "{w:?}");
    assert!(d.simulate("x").is_ok());
}

/// `Y` and `y` are two Julia variables but one file name on Windows: each gets its own data.
#[test]
fn workspace_variables_that_differ_in_case() {
    let mut out = model().simulate("sinks").unwrap();
    let mut second = out.sinks.iter().find(|s| s.kind == Some(BType::ToWorkspace)).unwrap().clone();
    second.target = "Yout".into();
    second.values.iter_mut().for_each(|v| *v = 7.0);
    out.sinks.push(second);
    let dir = tmp("case");
    let jl = std::fs::read_to_string(scape::workspace_script(&out, &dir, "m").unwrap().unwrap()).unwrap();
    let last = |f: &str| std::fs::read_to_string(dir.join(f)).unwrap().lines().last().unwrap().split(',').nth(1).unwrap().parse::<f64>().unwrap();
    assert!((last("m_yout.csv") - 1.0).abs() < 1e-9);
    assert_eq!(last("m_Yout.2.csv"), 7.0);
    assert!(jl.contains("m_yout.csv") && jl.contains("m_Yout.2.csv"), "{jl}");
}

/// Every way to write one file name counts as the same file, before the run and when writing.
#[test]
fn two_blocks_cannot_write_one_file() {
    for (other, clash) in [("ramp_out.csv", true), ("./Ramp_Out", true), ("x/../ramp_out.csv", true), ("ramp_out.txt", false), ("ramp_out2", false)] {
        let mut d = model();
        let f2 = d.add_named("Save2", BKind::ToFile { file: other.into() }, [500.0, 100.0]);
        let g = d.by_name("Half").unwrap().id;
        d.wires.push(Wire::new(PortRef::new(g, "y"), PortRef::new(f2, "u")));
        assert_eq!(d.signal_issues().iter().any(|i| i.error && i.msg.contains("file")), clash, "{other}");
    }
    // a full path to the file another block names shortly: seen when the folder is known
    let dir = tmp("one_file");
    let mut out = model().simulate("sinks").unwrap();
    let mut second = out.sinks.iter().find(|s| s.kind == Some(BType::ToFile)).unwrap().clone();
    second.name = "Save2".into();
    second.target = dir.join("ramp_out.csv").display().to_string();
    out.sinks.push(second);
    let l = scape::write_sink_files(&out, &dir);
    assert!(l[0].0 && !l[1].0 && l[1].1.contains("Save writes the same file"), "{l:?}");
}

/// ".csv" is added unless the name has an extension; the number of "run1.5" is not one.
#[test]
fn file_names_get_their_extension() {
    let dir = std::path::Path::new("d");
    for (f, want) in [("run1.5", "run1.5.csv"), ("run", "run.csv"), ("run.csv", "run.csv"), ("a.txt", "a.txt"), ("run.", "run.csv"), ("v1.2.dat", "v1.2.dat")] {
        assert_eq!(scape::sink_file_path(f, dir), dir.join(want), "{f}");
    }
}

/// Julia's own names work as variables, with a warning; names Julia cannot read are errors.
#[test]
fn names_julia_already_uses() {
    for v in ["_", "__", "Base", "Main"] {
        assert!(scape::julia_var_ok(v).is_err(), "{v}");
    }
    let mut d = model();
    let id = d.by_name("Keep").unwrap().id;
    d.block_mut(id).unwrap().kind = BKind::ToWorkspace { var: "length".into() };
    let i = d.signal_issues();
    assert!(i.iter().any(|i| !i.error && i.msg.contains("hides Julia's own length")) && i.iter().all(|i| !i.error), "{i:?}");
}

/// The script loads right in Julia, twice, whatever Julia function the variable is named after.
#[test]
fn the_workspace_script_runs_in_julia() {
    let mut out = model().simulate("sinks").unwrap();
    let ws = out.sinks.iter().find(|s| s.kind == Some(BType::ToWorkspace)).unwrap().clone();
    out.sinks.retain(|s| s.kind != Some(BType::ToWorkspace));
    let vars = ["yout", "Yout", "first", "last", "length", "println", "parse", "split", "Float64", "eachline"];
    for v in vars {
        out.sinks.push(scape::SinkData { target: v.into(), ..ws.clone() });
    }
    let dir = tmp("julia");
    let script = scape::workspace_script(&out, &dir, "m").unwrap().unwrap();
    let check: String = vars.iter().map(|v| format!("Base.length({v}.time) == 101 && Base.last({v}.data) ≈ 1 || Base.error(\"{v}\")\n")).collect();
    let main = dir.join("main.jl");
    let inc = format!("Base.include(Main, raw\"{}\")\n", script.display());
    std::fs::write(&main, format!("{inc}{inc}{check}Base.println(\"ALL GOOD\")\n")).unwrap();
    let r = match std::process::Command::new("julia").arg("--startup-file=no").arg(&main).output() {
        Ok(r) => r,
        Err(e) => return eprintln!("skipped: no julia ({e})"),
    };
    let text = format!("{}{}", String::from_utf8_lossy(&r.stdout), String::from_utf8_lossy(&r.stderr));
    assert!(r.status.success() && text.contains("ALL GOOD"), "{text}");
}

/// The Julia controller reports the sinks' signals too, so a run in Julia can fill them.
#[test]
fn the_julia_controller_reports_the_sinks() {
    let mut d = model();
    let sc = d.by_name("Scope").unwrap().id;
    d.wires.retain(|w| w.b.block != sc);
    d.blocks.retain(|b| b.id != sc);
    let c = d.julia_controller("m").unwrap();
    assert!(c.contains("probes = [\"Half\"]") && c.contains("pr[1] = Half"), "{c}");
    let ids: Vec<u32> = ["Show", "Keep"].iter().map(|n| d.by_name(n).unwrap().id).collect();
    let sub = d.group(&ids).unwrap();
    let s = d.empty_sinks();
    assert_eq!(s.len(), 3);
    assert!(s.iter().all(|s| s.signal == "Half" && s.values.is_empty()), "{s:?}");
    assert_eq!(s.iter().find(|s| s.name.ends_with("Show")).unwrap().path[0], sub);
}

/// Sinks are not part of the controller: the Julia export and the list of signal blocks leave them
/// out, as they leave out the Scope.
#[test]
fn sinks_stay_out_of_the_analyses() {
    let d = model();
    let names = d.signal_block_names();
    assert!(names.contains(&"Half".to_string()));
    for n in ["Show", "Save", "Keep", "Scope"] {
        assert!(!names.contains(&n.to_string()), "{n} in {names:?}");
    }
    assert!(d.julia_controller("sinks").is_ok());
}

/// Inside a subsystem a sink records too, with its path on the canvas; the model file keeps every
/// field and loads without notes.
#[test]
fn sinks_in_subsystems_and_files() {
    let mut d = model();
    let ids: Vec<u32> = ["Show", "Keep"].iter().map(|n| d.by_name(n).unwrap().id).collect();
    let sub = d.group(&ids).unwrap();
    let out = d.simulate("sub").unwrap();
    let show = out.sinks.iter().find(|s| s.kind == Some(BType::Display)).unwrap();
    assert_eq!(show.path.len(), 2, "{:?}", show.path);
    assert_eq!(show.path[0], sub);
    assert!((show.values.last().unwrap() - 1.0).abs() < 1e-9);
    // a model file round trip
    let d = model();
    let text = scape::to_json("m", &d);
    let (_, d2, notes) = scape::from_json_notes(&text, "m").unwrap();
    assert!(notes.is_empty(), "{notes:?}");
    assert_eq!(scape::to_json("m", &d2), text);
}

/// On an Arduino run the live buffer carries each sink's latest value (a Display follows the run).
#[test]
fn a_display_follows_an_arduino_run() {
    let d = scape::arduino_blink_knob();
    let live = Arc::new(Mutex::new(scape::Live::default()));
    let mut b = FakeBoard::new(0.01);
    let mut hw = HwRun { board: &mut b, real_time: false, live: Some(live.clone()) };
    let mut short = d.clone();
    short.stop_time = 1.0;
    let out = short.simulate_hw("hw", &AtomicBool::new(false), &AtomicU32::new(0), &mut hw).unwrap();
    let l = live.lock().unwrap();
    let v = l.sinks.iter().find(|s| s.name == "Volts").expect("the Display in the live buffer");
    assert_eq!(v.values.len(), 1, "only the latest value");
    let full = out.sinks.iter().find(|s| s.name == "Volts").unwrap();
    assert_eq!(full.values.len(), out.t.len());
    assert_eq!(full.digits, 3);
}

/// What a Display shows: `digits` significant digits, exponent form for very large or small values.
#[test]
fn display_digits() {
    for (v, d, s) in [(0.123456, 4, "0.1235"), (14.987, 4, "14.99"), (1.0, 4, "1.000"), (0.0, 4, "0"), (-2.5, 2, "-2.5"),
                      (1234567.0, 4, "1234567"), (1.2345e9, 4, "1.234e9"), (0.000012345, 3, "1.23e-5"), (1023.0, 3, "1023"),
                      // rounding up to the next power of ten adds no digit
                      (9.9996, 4, "10.00"), (0.99996, 4, "1.000"), (-99.96, 3, "-100"), (999999999.9, 4, "1.000e9")] {
        assert_eq!(scape::fmt_digits(v, d), s, "{v} with {d} digits");
    }
}

/// Stop Simulation ends the run at the first time |u| is above its limit, and says so; 0 stops at any
/// non-zero input; a negative limit is an error.
#[test]
fn stop_simulation_ends_the_run() {
    let model = |limit: f64, slope: f64| {
        let mut d = Diagram { stop_time: 2.0, timestep: 0.001, ..Default::default() };
        let r = d.add_named("Ramp", BKind::Ramp { t0: 0.5, slope }, [0.0, 0.0]);
        let s = d.add_named("Enough", BKind::StopSim { limit }, [200.0, 0.0]);
        d.wires.push(Wire::new(PortRef::new(r, "y"), PortRef::new(s, "u")));
        d
    };
    for slope in [1.0, -1.0] {
        let out = model(0.6, slope).simulate("stop").unwrap();
        assert!((out.stopped_at.unwrap() - 1.101).abs() < 0.0015, "{:?}", out.stopped_at);
        assert_eq!(out.stopped_by.as_deref(), Some("Enough: |u| went above 0.6"));
    }
    assert!((model(0.0, 1.0).simulate("stop").unwrap().stopped_at.unwrap() - 0.501).abs() < 0.0015);
    let out = model(5.0, 1.0).simulate("stop").unwrap();
    assert!(out.stopped_at.is_none() && out.stopped_by.is_none());
    let e = model(-1.0, 1.0).simulate("stop").unwrap_err();
    assert!(e.iter().any(|i| i.error && i.msg.contains("0 or more")), "{e:?}");
}
