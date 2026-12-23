//! The KinetusLab side of the validation report (validation/README.md): runs every case with the program's own
//! engine and writes the results as CSV files. The MATLAB scripts in validation/matlab compute the same cases on
//! their own and compare.
//!
//!     cargo run --release --example validation -- validation

use std::fmt::Write as _;
use std::path::Path;
use std::sync::Arc;

use kinetuslab::core::{self, Plant};
use kinetuslab::models::{self, Params};
use kinetuslab::scape::{self, Axis, BKind, Diagram, Inertia, Integrator, JointSpec, PortRef, Shape};

/// Results are written on this grid [s], a multiple of every time step used.
const GRID: f64 = 0.004;
const STEPS_MS: [f64; 5] = [4.0, 2.0, 1.0, 0.5, 0.25];

fn plant(key: &str) -> Plant {
    Plant::from_system(models::system(key).unwrap(), &Params::new()).unwrap()
}

fn csv(dir: &Path, name: &str, head: &[&str], cols: &[Vec<f64>], every: usize) {
    let mut s = head.join(",") + "\n";
    for i in (0..cols[0].len()).step_by(every) {
        let row: Vec<String> = cols.iter().map(|c| format!("{:.15e}", c[i])).collect();
        let _ = writeln!(s, "{}", row.join(","));
    }
    std::fs::write(dir.join(name), s).unwrap();
}

fn matrix(dir: &Path, name: &str, m: &nalgebra::DMatrix<f64>) {
    let rows: Vec<String> = m.row_iter().map(|r| r.iter().map(|v| format!("{v:.15e}")).collect::<Vec<_>>().join(",")).collect();
    std::fs::write(dir.join(name), rows.join("\n") + "\n").unwrap();
}

/// Run a drawn model with every time step and both integrators; column = the Scope signals in port order.
fn drawn(dir: &Path, name: &str, d: &Diagram, head: &[&str], integrators: &[Integrator]) {
    scape::save_file(&dir.join("models").join(format!("{name}.kinetus")), name, d).unwrap();
    for integ in integrators {
        for ms in STEPS_MS {
            let mut m = d.clone();
            m.timestep = ms * 1e-3;
            m.integrator = *integ;
            let out = m.simulate(name).unwrap_or_else(|e| panic!("{name}: {e:?}"));
            assert!(out.unstable_at.is_none(), "{name} at {ms} ms");
            let mut cols = vec![out.t.clone()];
            cols.extend(out.scopes.iter().flat_map(|s| s.traces.iter().map(|t| t.2.clone())));
            assert_eq!(cols.len(), head.len(), "{name}: {:?}", out.scopes.iter().flat_map(|s| s.traces.iter().map(|t| &t.0)).collect::<Vec<_>>());
            let every = (GRID / (ms * 1e-3)).round() as usize;
            csv(&dir.join("data"), &format!("{name}_{}_{:.0}us.csv", integ.mjcf().to_lowercase(), ms * 1000.0), head, &cols, every);
            if ms == 1.0 {
                std::fs::write(dir.join("models").join(format!("{name}.xml")), &out.xml).unwrap();
            }
        }
    }
}

fn wire(d: &mut Diagram, a: u32, pa: &str, b: u32, pb: &str) {
    d.connect(PortRef::new(a, pa), PortRef::new(b, pb)).unwrap();
}

fn tr(t: [f64; 3]) -> BKind {
    BKind::Transform { t, axis: Axis::Z, angle: 0.0 }
}

fn solid(shape: Shape, size: [f64; 3], mass: f64, inertia: Inertia) -> BKind {
    BKind::Solid { shape, size, mass, inertia, color: [0.16, 0.44, 0.84] }
}

/// A rod of mass 0.2 kg and length 0.6 m swinging without friction, released at 120° from hanging.
fn pendulum() -> Diagram {
    let mut d = Diagram { stop_time: 10.0, ..Default::default() };
    let w = d.add_named("World", BKind::World, [30.0, 60.0]);
    let j = d.add_named("Pivot", BKind::Revolute(JointSpec { q0: 120.0, sense_q: true, sense_v: true, ..JointSpec::new(Axis::Y) }), [180.0, 60.0]);
    let c = d.add_named("Centre", tr([0.0, 0.0, -0.3]), [330.0, 60.0]);
    let r = d.add_named("Rod", solid(Shape::Cylinder, [0.01, 0.6, 0.0], 0.2, Inertia::Custom([0.006, 0.006, 1e-5])), [480.0, 60.0]);
    let s = d.add_named("Scope", BKind::Scope { n: 2 }, [480.0, 200.0]);
    wire(&mut d, w, "F", j, "B");
    wire(&mut d, j, "F", c, "B");
    wire(&mut d, c, "F", r, "R");
    wire(&mut d, j, "q", s, "in1");
    wire(&mut d, j, "w", s, "in2");
    d
}

/// Cart (1 kg, friction 0.1 N·s/m) and rod (0.2 kg, 0.6 m) released 30° from upright, no force.
fn cart_pole() -> Diagram {
    let mut d = Diagram { stop_time: 5.0, ..Default::default() };
    let w = d.add_named("World", BKind::World, [30.0, 60.0]);
    let cj = d.add_named("Cart", BKind::Prismatic(JointSpec { c: 0.1, sense_q: true, ..JointSpec::new(Axis::X) }), [180.0, 60.0]);
    let cb = d.add_named("CartBody", solid(Shape::Box, [0.3, 0.2, 0.1], 1.0, Inertia::FromShape), [330.0, 0.0]);
    let pj = d.add_named("Pole", BKind::Revolute(JointSpec { q0: 30.0, sense_q: true, ..JointSpec::new(Axis::Y) }), [330.0, 110.0]);
    let pc = d.add_named("PoleCentre", tr([0.0, 0.0, 0.3]), [480.0, 110.0]);
    let pr = d.add_named("PoleRod", solid(Shape::Cylinder, [0.01, 0.6, 0.0], 0.2, Inertia::Custom([0.006, 0.006, 1e-5])), [630.0, 110.0]);
    let s = d.add_named("Scope", BKind::Scope { n: 2 }, [630.0, 240.0]);
    wire(&mut d, w, "F", cj, "B");
    wire(&mut d, cj, "F", cb, "R");
    wire(&mut d, cj, "F", pj, "B");
    wire(&mut d, pj, "F", pc, "B");
    wire(&mut d, pc, "F", pr, "R");
    wire(&mut d, cj, "p", s, "in1");
    wire(&mut d, pj, "q", s, "in2");
    d
}

/// Rotary (Furuta) pendulum: the arm turns at 180°/s, the rod starts 60° from upright. No torque.
fn rotary_pendulum() -> Diagram {
    let mut d = Diagram { stop_time: 5.0, ..Default::default() };
    let w = d.add_named("World", BKind::World, [30.0, 60.0]);
    let aj = d.add_named("Arm", BKind::Revolute(JointSpec { c: 0.002, v0: 180.0, sense_q: true, ..JointSpec::new(Axis::Z) }), [180.0, 60.0]);
    let ab = d.add_named("ArmBody", solid(Shape::Cylinder, [0.05, 0.02, 0.0], 0.1, Inertia::Custom([0.004, 0.004, 0.004])), [330.0, 0.0]);
    let tip = d.add_named("ArmTip", tr([0.2, 0.0, 0.0]), [330.0, 110.0]);
    let pj = d.add_named("Pendulum", BKind::Revolute(JointSpec { c: 0.0002, q0: 60.0, sense_q: true, ..JointSpec::new(Axis::NX) }), [480.0, 110.0]);
    let pc = d.add_named("RodCentre", tr([0.0, 0.0, 0.15]), [630.0, 110.0]);
    let pr = d.add_named("Rod", solid(Shape::Cylinder, [0.005, 0.3, 0.0], 0.1, Inertia::Custom([0.00075, 0.00075, 2e-6])), [780.0, 110.0]);
    let s = d.add_named("Scope", BKind::Scope { n: 2 }, [780.0, 240.0]);
    wire(&mut d, w, "F", aj, "B");
    wire(&mut d, aj, "F", ab, "R");
    wire(&mut d, aj, "F", tip, "B");
    wire(&mut d, tip, "F", pj, "B");
    wire(&mut d, pj, "F", pc, "B");
    wire(&mut d, pc, "F", pr, "R");
    wire(&mut d, aj, "q", s, "in1");
    wire(&mut d, pj, "q", s, "in2");
    d
}

/// A 1 kg block sliding at 1 m/s against a Coulomb friction of 2 N: it stops after 0.5 s and 0.25 m.
fn friction() -> Diagram {
    let mut d = Diagram { stop_time: 1.0, ..Default::default() };
    let w = d.add_named("World", BKind::World, [30.0, 60.0]);
    let j = d.add_named("Slide", BKind::Prismatic(JointSpec { friction: 2.0, v0: 1.0, sense_q: true, ..JointSpec::new(Axis::X) }), [180.0, 60.0]);
    let b = d.add_named("Block", solid(Shape::Box, [0.1, 0.1, 0.1], 1.0, Inertia::FromShape), [330.0, 60.0]);
    let s = d.add_named("Scope", BKind::Scope { n: 1 }, [330.0, 200.0]);
    wire(&mut d, w, "F", j, "B");
    wire(&mut d, j, "F", b, "R");
    wire(&mut d, j, "p", s, "in1");
    d
}

fn main() {
    let dir = std::env::args().nth(1).expect("the output folder");
    let dir = Path::new(&dir);
    let data = dir.join("data");
    std::fs::create_dir_all(&data).unwrap();
    std::fs::create_dir_all(dir.join("models")).unwrap();
    let mut sum = String::from("quantity,value\n");
    let mut put = |k: &str, v: Option<f64>| { let _ = writeln!(sum, "{k},{:.12e}", v.unwrap_or(f64::NAN)); };

    // --- A1-A3: step responses of the built-in linear systems, h = 1 ms (as the Analysis window)
    for key in ["msd", "dc_motor", "two_mass"] {
        let sd = models::system(key).unwrap();
        let p = plant(key);
        let n = (sd.sim_time / p.dt).round() as usize + 1;
        let u = vec![sd.step_amplitude; n];
        let r = p.simulate(&u, n, &p.zero_state());
        let y = r.col(p.default_output);
        csv(&data, &format!("step_{key}.csv"), &["t", "y"], &[r.t.clone(), y], 4);
        let lin = core::linearize(&p, &p.zero_state(), &[], 1e-6, true);
        let (num, den) = lin.tf_min(0, p.default_output);
        let m = core::linear_step(&num, &den, sd.step_amplitude).1.unwrap();
        put(&format!("{key}_final"), m.final_value);
        put(&format!("{key}_rise"), m.rise_time);
        put(&format!("{key}_settling"), m.settling_time);
        put(&format!("{key}_overshoot"), m.overshoot_pct);
        put(&format!("{key}_peak"), m.peak);
        put(&format!("{key}_peaktime"), m.peak_time);
    }

    // --- A4: linear models
    for (key, name, q0) in [("msd", "msd", vec![0.0]), ("two_mass", "two_mass", vec![0.0, 0.0]), ("dc_motor", "dc_motor", vec![0.0]),
                            ("pendulum", "pendulum_down", vec![0.0]), ("cartpole", "cartpole_up", vec![0.0, 0.0]),
                            ("cartpole", "cartpole_down", vec![0.0, std::f64::consts::PI]), ("furuta", "furuta_up", vec![0.0, 0.0])] {
        let p = plant(key);
        let l = core::linearize(&p, &p.make_state(&q0, &vec![0.0; q0.len()]), &[], 1e-6, true);
        matrix(&data, &format!("lin_{name}_A.csv"), &l.a);
        matrix(&data, &format!("lin_{name}_B.csv"), &l.b);
    }

    // --- A5: frequency response by a stepped sine on the simulation (two masses, force to x2)
    {
        let p = plant("two_mass");
        let o = p.default_output;
        let w: Vec<f64> = (0..25).map(|i| 10f64.powf(i as f64 * 2.0 / 24.0)).collect();
        let (mut g, mut ph) = (vec![], vec![]);
        let mut prev = None;
        for wi in &w {
            let f = core::frequency_point(&p, &p.zero_state(), 0, o, *wi, 1.0, 5.0, 5.0, 40.0);
            let a = core::unwrap_deg(prev, f.phase_deg);
            prev = Some(a);
            g.push(20.0 * f.gain.log10());
            ph.push(a);
        }
        csv(&data, "freq_two_mass.csv", &["w", "mag_db", "phase_deg"], &[w, g, ph], 1);
    }

    // --- A6: stability margins of PID · plant (mass-spring-damper)
    let pid = core::Pid::new(200.0, 400.0, 20.0, 200.0);
    {
        let p = plant("msd");
        let l = core::linearize(&p, &p.zero_state(), &[], 1e-6, true);
        let (n, d) = l.tf_min(0, p.default_output);
        let (cn, cd) = pid.tf();
        let (num, den) = (kinetuslab::linalg::polymul(&cn, &n), kinetuslab::linalg::polymul(&cd, &d));
        for (tag, delay) in [("cont", 0.0), ("delay5ms", 0.005)] {
            let m = core::loop_margins(&num, &den, delay).0;
            put(&format!("margin_{tag}_gm"), m.gm_db);
            put(&format!("margin_{tag}_wpc"), m.w_pc);
            put(&format!("margin_{tag}_pm"), m.pm_deg);
            put(&format!("margin_{tag}_wgc"), m.w_gc);
        }
    }

    // --- A7: sampled PID (Ts = 10 ms, force limited to ±8 N) on the same plant
    {
        let p = Arc::new(plant("msd"));
        let mut c = pid.clone();
        (c.umin, c.umax) = (-8.0, 8.0);
        let mut sim = core::ClosedLoopSim::new(p.clone(), &p.zero_state(), 0, p.default_output, c, 0.01);
        let mut tr = core::LoopTrace::default();
        sim.advance((3.0 / p.dt).round() as usize + 1, &|_| 0.1, &|_| 0.0, &mut tr);
        csv(&data, "pid_msd.csv", &["t", "y", "u"], &[tr.t, tr.y, tr.u], 2);
    }

    // --- B: models drawn in the block diagram, five time steps
    let (e, rk) = (Integrator::ImplicitFast, Integrator::Rk4);
    drawn(dir, "pendulum", &pendulum(), &["t", "theta", "omega"], &[e, rk]);
    drawn(dir, "cartpole", &cart_pole(), &["t", "x", "theta"], &[e, rk]);
    drawn(dir, "rotary", &rotary_pendulum(), &["t", "phi", "theta"], &[e, rk]);
    drawn(dir, "cartpole_lqr", &scape::lqr_cart_pole(), &["t", "r", "x", "theta"], &[e, rk]);
    let (k, nbar) = scape::cart_pole_lqr_design();
    for (i, v) in k.iter().enumerate() {
        put(&format!("lqr_k{}", i + 1), Some(*v));
    }
    put("lqr_n", Some(nbar));
    drawn(dir, "dcmotor_pi", &scape::elec_dc_motor(true), &["t", "r", "w", "i"], &[e, rk]);
    drawn(dir, "pid_load", &scape::basic_pid_disturbance(), &["t", "r", "y", "u"], &[e]);
    drawn(dir, "windup", &scape::basic_windup(), &["t", "r", "y_windup", "y_antiwindup"], &[e]);
    drawn(dir, "friction", &friction(), &["t", "x"], &[e, rk]);
    // a closed mechanism: the example with the crank's angle on a Scope of its own
    let mut sc = scape::slider_crank();
    let crank = sc.by_name("Crank").unwrap().id;
    let s2 = sc.add_named("Angle", BKind::Scope { n: 1 }, [640.0, 560.0]);
    wire(&mut sc, crank, "q", s2, "in1");
    drawn(dir, "slider_crank", &sc, &["t", "r", "w", "p", "theta"], &[e, rk]);
    std::fs::write(data.join("summary.csv"), sum).unwrap();
    println!("done");
}
