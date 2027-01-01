//! Checks over every example, lab and template: a change that must not alter the results (group,
//! ungroup, copy and paste) does not, the linear model is the response to a small step, and no
//! value, damaged file or odd wiring stops the program.
//!
//! The changes are random but repeatable. For a longer hunt: PROPS_SEED (1), PROPS_THREADS (4),
//! PROPS_VALUES, PROPS_WIRES, PROPS_FILES, PROPS_ROUNDS (how many per model), PROPS_ONLY (a part of a name).

use kinetuslab::core::Plant;
use kinetuslab::linalg::Mat;
use kinetuslab::lti::Lti;
use kinetuslab::mechanics::{self, Equations};
use kinetuslab::scape::{self, BType, Diagram, PortRef};
use std::panic::{AssertUnwindSafe, catch_unwind};
use std::sync::Mutex;
use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use std::time::{Duration, Instant};

/// A small repeatable random number generator (splitmix64).
struct Rng(u64);
impl Rng {
    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9e37_79b9_7f4a_7c15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xbf58_476d_1ce4_e5b9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94d0_49bb_1331_11eb);
        z ^ (z >> 31)
    }
    fn below(&mut self, n: usize) -> usize {
        (self.next() % n.max(1) as u64) as usize
    }
}

fn env(name: &str, default: usize) -> usize {
    std::env::var(name).ok().and_then(|v| v.parse().ok()).unwrap_or(default)
}

/// Every diagram the program brings, without the ones that need a board.
fn all() -> Vec<(String, Diagram)> {
    let only = std::env::var("PROPS_ONLY").unwrap_or_default();
    let mut v: Vec<(String, Diagram)> = vec![];
    let lists = scape::gallery().into_iter().chain(scape::templates().into_iter().map(|(n, d)| ("Templates", n, d)));
    for (set, n, d) in lists {
        if !d.has_arduino() && !v.iter().any(|(_, e)| *e == d) {
            v.push((format!("{set}: {n}"), d));
        }
    }
    v.retain(|(n, _)| n.contains(&only));
    v
}

/// Run `f` over the diagrams on a few threads; what it returns is what is wrong.
fn check(f: impl Fn(&str, &Diagram, &mut Rng) -> Vec<String> + Sync) {
    let v = all();
    let next = AtomicU32::new(0);
    let bad = Mutex::new(vec![]);
    std::thread::scope(|s| {
        for _ in 0..env("PROPS_THREADS", 4) {
            s.spawn(|| loop {
                let i = next.fetch_add(1, Ordering::Relaxed) as usize;
                let Some((n, d)) = v.get(i) else { break };
                let seed = env("PROPS_SEED", 1) as u64 * 1_000_003 + n.bytes().fold(7u64, |h, b| h.wrapping_mul(31).wrapping_add(b as u64));
                let r = catch_unwind(AssertUnwindSafe(|| f(n, d, &mut Rng(seed)))).unwrap_or_else(|_| vec!["PANIC".into()]);
                bad.lock().unwrap().extend(r.into_iter().map(|m| format!("{n}: {m}")));
            });
        }
    });
    let bad = bad.into_inner().unwrap();
    assert!(bad.is_empty(), "{} of {} diagrams, {} faults:\n{}", bad.iter().map(|b| b.split(": ").nth(1)).collect::<std::collections::HashSet<_>>().len(),
            v.len(), bad.len(), bad.join("\n"));
}

/// The Scope traces of a run by Scope name (their signal names may change when blocks are grouped).
fn traces(d: &Diagram) -> Result<Vec<(String, Vec<f64>)>, String> {
    let o = d.simulate("m").map_err(|e| e.iter().map(|i| i.msg.clone()).collect::<Vec<_>>().join(" | "))?;
    let mut v = vec![];
    for s in o.scopes {
        for (k, (_, _, y)) in s.traces.into_iter().enumerate() {
            v.push((format!("{}#{k}", s.name), y));
        }
    }
    v.sort_by(|a, b| a.0.cmp(&b.0));
    Ok(v)
}

/// What differs between two runs by more than `tol` of each trace's size.
fn differ(a: &Result<Vec<(String, Vec<f64>)>, String>, b: &Result<Vec<(String, Vec<f64>)>, String>, tol: f64) -> Option<String> {
    let (a, b) = match (a, b) {
        (Ok(a), Ok(b)) => (a, b),
        (Err(_), Err(_)) => return None,
        (Ok(_), Err(e)) => return Some(format!("does not run any more: {e}")),
        (Err(e), Ok(_)) => return Some(format!("ran only after the change (before: {e})")),
    };
    let names = |v: &[(String, Vec<f64>)]| v.iter().map(|t| t.0.clone()).collect::<Vec<_>>();
    if names(a) != names(b) {
        return Some(format!("other signals: {:?} / {:?}", names(a), names(b)));
    }
    for ((n, x), (_, y)) in a.iter().zip(b) {
        if x.len() != y.len() {
            return Some(format!("{n}: {} samples, then {}", x.len(), y.len()));
        }
        let size = x.iter().fold(1e-9f64, |m, v| m.max(v.abs()));
        let e = x.iter().zip(y).map(|(p, q)| if p == q || (p.is_nan() && q.is_nan()) { 0.0 } else { (p - q).abs() }).fold(0.0, f64::max);
        if !(e <= tol * size) {
            return Some(format!("{n}: differs by {e:.3e} (size {size:.3e})"));
        }
    }
    None
}

/// Some blocks at random; never a Scope (its name is how a trace is found) and never the World.
fn some(d: &Diagram, rng: &mut Rng) -> Vec<u32> {
    let v: Vec<u32> = d.blocks.iter().filter(|b| !matches!(b.kind.btype(), BType::Scope | BType::World) && !b.kind.is_port()).map(|b| b.id).collect();
    let mut ids: Vec<u32> = v.iter().copied().filter(|_| rng.below(2) == 0).collect();
    if ids.is_empty() {
        ids.extend(v.first());
    }
    ids
}

#[test]
fn group_and_ungroup_keep_the_results() {
    check(|_, d, rng| {
        let mut d = d.clone();
        d.stop_time = d.stop_time.min(3.0);
        let before = traces(&d);
        let mut bad = vec![];
        for round in 0..env("PROPS_ROUNDS", 2) {
            let mut g = d.clone();
            let mut subs = vec![];
            // a group, then another one that may hold the first
            for _ in 0..2 {
                let ids = some(&g, rng);
                if ids.is_empty() {
                    continue;
                }
                let names: Vec<String> = ids.iter().filter_map(|i| g.block(*i)).map(|b| b.name.clone()).collect();
                match g.group(&ids) {
                    Ok(id) => subs.push((id, names)),
                    Err(e) => bad.push(format!("round {round}: group {names:?}: {e}")),
                }
            }
            if let Some(m) = differ(&before, &traces(&g), 1e-6) {
                bad.push(format!("round {round}: grouped {:?}: {m}", subs.iter().map(|s| &s.1).collect::<Vec<_>>()));
            }
            let (_, back) = scape::from_json(&scape::to_json("m", &g), "m").unwrap();
            if back != g {
                bad.push(format!("round {round}: the grouped model is not read back the same"));
            }
            while let Some((id, _)) = subs.pop() {
                if g.block(id).is_some() {
                    g.expand(id, false);
                } else if let Some(o) = g.blocks.iter().find(|b| b.kind.btype() == BType::Subsystem).map(|b| b.id) {
                    g.expand(o, false);
                }
            }
            if let Some(m) = differ(&before, &traces(&g), 1e-6) {
                bad.push(format!("round {round}: ungrouped again: {m}"));
            }
        }
        bad
    });
}

#[test]
fn a_pasted_copy_runs_the_same() {
    check(|_, d, _| {
        let mut d = d.clone();
        d.stop_time = d.stop_time.min(3.0);
        let ids: Vec<u32> = d.blocks.iter().map(|b| b.id).collect();
        let clip = d.copied(&[], &ids);
        let mut e = Diagram { blocks: vec![], wires: vec![], params: vec![], ..d.clone() };
        e.paste_copied(&[], &clip, [10.0, 10.0]);
        differ(&traces(&d), &traces(&e), 1e-6).into_iter().collect()
    });
}

/// The linear model against the run itself: the response to a small step, less the run without it.
#[test]
fn the_linear_model_is_the_response_to_a_small_step() {
    let done = AtomicU32::new(0);
    check(|name, d, _| {
        let flat = d.flat();
        let mut bad = vec![];
        let outs: Vec<String> = flat.scope_signals().into_iter().map(|s| s.0).collect();
        for src in flat.blocks.iter().filter(|b| scape::source_value(&b.kind).is_some()).map(|b| (b.id, b.name.clone())).take(3) {
            let quiet = flat.with_test_step(src.0, 0.0, 0.0);
            let skip = |why: &str| if env("PROPS_SAY", 0) > 0 { eprintln!("skipped {name}, {}: {why}", src.1) };
            let l = match quiet.linear_loop("m", src.0, &outs) {
                Ok(l) => l,
                Err(e) => { skip(&e); continue }
            };
            // where the model has nothing it says it leaves out; PROPS_MOVING: also from a start in motion
            // (right only for a linear diagram)
            if (l.not_at_rest().is_some() && env("PROPS_MOVING", 0) == 0) || !l.left_out.is_empty() || !l.active_limits.is_empty() || l.a.nrows() == 0 {
                skip(&format!("{:?} {:?} {:?} n = {}", l.not_at_rest(), l.left_out, l.active_limits, l.a.nrows()));
                continue;
            }
            let h = flat.timestep;
            let fast = l.poles().iter().fold(0.0f64, |m, p| m.max(p.norm()));
            let grow = l.poles().iter().fold(0.0f64, |m, p| m.max(p.re));
            let t_end = flat.stop_time.min(1.0).min(4.0 / grow.max(1e-9));
            // a step so small that the run's own error does not show
            let h = h.min(0.01 / fast) / env("PROPS_FINER", 1) as f64;
            if t_end / h > 600_000.0 {
                skip(&format!("fast {fast:.3e}, h {h}"));
                continue;
            }
            let amp = 1e-4;
            let run = |a: f64| {
                let mut q = flat.with_test_step(src.0, a, 0.0);
                q.stop_time = t_end;
                q.timestep = h;
                // the linear model is about every joint at 0 there: so is the run (a start 5° off can put a
                // controller at its limit at first)
                if l.x_op.iter().take(l.n_mech).all(|v| *v == 0.0) {
                    for b in q.blocks.iter_mut() {
                        scape::set_field(&mut b.kind, "q0", 0.0);
                        scape::set_field(&mut b.kind, "v0", 0.0);
                    }
                }
                q.simulate("m")
            };
            let (Ok(r0), Ok(r1)) = (run(0.0), run(amp)) else { skip("no run"); continue };
            // the exact step response: x' = A x + B u with u = 1, by a fine RK4
            let (n, m) = (l.a.nrows(), l.c.nrows());
            let mut x = vec![0.0; n];
            let f = |x: &[f64]| (0..n).map(|i| l.b[(i, 0)] + (0..n).map(|j| l.a[(i, j)] * x[j]).sum::<f64>()).collect::<Vec<_>>();
            let steps = r0.t.len() - 1;
            let mut lin = vec![vec![0.0; steps + 1]; m];
            for k in 0..=steps {
                for (i, y) in lin.iter_mut().enumerate() {
                    y[k] = l.d[i] + (0..n).map(|j| l.c[(i, j)] * x[j]).sum::<f64>();
                }
                if k < steps {
                    let dt = r0.t[k + 1] - r0.t[k];
                    let k1 = f(&x);
                    let k2 = f(&x.iter().zip(&k1).map(|(a, b)| a + dt / 2.0 * b).collect::<Vec<_>>());
                    let k3 = f(&x.iter().zip(&k2).map(|(a, b)| a + dt / 2.0 * b).collect::<Vec<_>>());
                    let k4 = f(&x.iter().zip(&k3).map(|(a, b)| a + dt * b).collect::<Vec<_>>());
                    for i in 0..n {
                        x[i] += dt / 6.0 * (k1[i] + 2.0 * k2[i] + 2.0 * k3[i] + k4[i]);
                    }
                }
            }
            done.fetch_add(1, Ordering::Relaxed);
            let find = |o: &scape::SimOut, name: &str| o.scopes.iter().flat_map(|s| &s.traces).find(|t| t.0 == name).map(|t| t.2.clone());
            for (i, out) in outs.iter().enumerate() {
                let (Some(a), Some(b)) = (find(&r0, out), find(&r1, out)) else { continue };
                let sim: Vec<f64> = a.iter().zip(&b).map(|(p, q)| (q - p) / amp).collect();
                let size = lin[i].iter().fold(0.0f64, |m, v| m.max(v.abs())).max(sim.iter().fold(0.0, |m, v| m.max(v.abs())));
                if size < 1e-3 {
                    continue; // an effect of second order (the height of a drone that tilts)
                }
                // the root of the mean square, so one sample at a jump does not count
                let e = (sim.iter().zip(&lin[i]).map(|(p, q)| (p - q).powi(2)).sum::<f64>() / sim.len() as f64).sqrt();
                if e > 0.03 * size {
                    let k = sim.len() - 1;
                    bad.push(format!("from {} to {out}: off by {:.1} % (size {size:.3e}; at the end run {:.4e}, linear {:.4e})", src.1, 100.0 * e / size, sim[k], lin[i][k]));
                }
            }
        }
        bad
    });
    eprintln!("{} linear models compared", done.load(Ordering::Relaxed));
}

/// What the Analysis pages and the export work out from a diagram.
fn pages(d: &Diagram) {
    let flat = d.flat();
    let outs: Vec<String> = flat.scope_signals().into_iter().map(|s| s.0).collect();
    for (id, _) in flat.test_inputs().into_iter().take(1) {
        if let Ok(l) = flat.linear_loop("m", id, &outs) {
            let g = Lti::new(l.a.clone(), l.b.clone(), l.c.clone(), Mat::from_column_slice(l.d.len(), 1, &l.d));
            if g.n() > 0 {
                g.modes();
                g.tzeros();
                g.dc_gain();
                g.sigma(1.0);
                for i in 0..g.ny().min(2) {
                    g.tf(i, 0);
                }
            }
        }
    }
    let _ = d.julia_controller("m");
    d.param_export("m");
    if let Some(p) = d.physics("m").ok().and_then(|ph| Plant::new(&ph.xml, "m", None, None, None).ok()).filter(|p| p.nx > 0) {
        if let Ok(e) = Equations::new(&p) {
            e.latex(false);
            e.julia("m");
        }
        mechanics::run(&p, &vec![0.0; p.nu() * 20], 20, &p.zero_state());
    }
}

/// Runs `d` for a short time; what is wrong with how it ended (a stopped program, numbers that are
/// no numbers without a word, no end). A slow one gets a second try: the computer may have been busy.
fn survives(d: &Diagram) -> Option<String> {
    ends(d).and_then(|m| if m.starts_with("took ") { ends(d) } else { Some(m) })
}

fn ends(d: &Diagram) -> Option<String> {
    let mut d = d.clone();
    d.stop_time = d.stop_time.min(0.2);
    let t = Instant::now();
    let r = catch_unwind(AssertUnwindSafe(|| {
        d.issues("m");
        pages(&d);
        d.simulate_with("m", &AtomicBool::new(false), &AtomicU32::new(0))
    }));
    let took = t.elapsed();
    match r {
        Err(e) => {
            let m = e.downcast_ref::<String>().cloned().or(e.downcast_ref::<&str>().map(|s| s.to_string())).unwrap_or_default();
            Some(format!("PANIC {m}"))
        }
        Ok(Ok(o)) => {
            if o.unstable_at.is_none() && o.badctrl_at.is_none() && o.scopes.iter().flat_map(|s| &s.traces).any(|t| t.2.iter().any(|v| !v.is_finite())) {
                return Some("not a number in a Scope and nothing said".into());
            }
            (took > Duration::from_secs(20)).then(|| format!("took {took:?}"))
        }
        Ok(Err(e)) => e.iter().all(|i| i.msg.trim().is_empty()).then(|| "an error without words".into()),
    }
}

/// A four-bar linkage held by its rocker as well: nothing can move, so no joint leads the others.
#[test]
fn a_locked_mechanism_does_not_stop_the_pages() {
    let mut d = scape::gallery().into_iter().find(|g| g.1.contains("Four-bar")).unwrap().2;
    let id = |d: &Diagram, n: &str| d.by_name(n).unwrap().id;
    d.remove(id(&d, "PinC"));
    let (a, b) = (PortRef::new(id(&d, "CouplerCentre"), "F"), PortRef::new(id(&d, "RockerBarEnd"), "F"));
    d.connect(a, b).unwrap();
    assert_eq!(survives(&d), None);
}

/// A link 1e9 m away: MuJoCo's solver warned at every iteration, and each warning opened the log file,
/// so the Mechanics page took minutes.
#[test]
fn a_part_very_far_away_does_not_stop_the_pages() {
    let mut d = scape::gallery().into_iter().find(|g| g.1.contains("Four-bar")).unwrap().2;
    let id = d.by_name("CouplerCentre").unwrap().id;
    assert!(scape::set_field(&mut d.block_mut(id).unwrap().kind, "t[2]", 1e9));
    assert_eq!(survives(&d), None);
}

#[test]
fn odd_values_are_refused_or_run() {
    check(|n, d, rng| {
        let mut bad = vec![];
        let mut jobs = vec![];
        for b in &d.blocks {
            for f in scape::mask_fields(&b.kind) {
                for v in [0.0, -1.0, 1e-12, 1e12] {
                    jobs.push((b.id, b.name.clone(), f.key.clone(), v));
                }
            }
        }
        for _ in 0..env("PROPS_VALUES", 12).min(jobs.len()) {
            let (id, name, key, v) = jobs.swap_remove(rng.below(jobs.len()));
            let mut e = d.clone();
            scape::set_field(&mut e.block_mut(id).unwrap().kind, &key, v);
            // (a hang leaves its name as the last line without an "end")
            let say = |w: &str| if env("PROPS_SAY", 0) > 0 { eprintln!("{w} {n}: {name}.{key} = {v:e}") };
            say("start");
            if let Some(m) = survives(&e) {
                bad.push(format!("{name}.{key} = {v:e}: {m}"));
            }
            say("end");
        }
        bad
    });
}

#[test]
fn odd_wiring_is_refused_or_runs() {
    check(|_, d, rng| {
        let mut bad = vec![];
        for _ in 0..env("PROPS_WIRES", 6) {
            let mut e = d.clone();
            let mut log = vec![];
            for _ in 0..3 {
                if rng.below(2) == 0 && e.blocks.len() > 1 {
                    let i = rng.below(e.blocks.len());
                    log.push(format!("removed {}", e.blocks[i].name));
                    e.remove(e.blocks[i].id);
                }
                let ports: Vec<PortRef> = e.blocks.iter().flat_map(|b| b.kind.ports().into_iter().map(|p| PortRef::new(b.id, &p.name))).collect();
                if ports.len() < 2 {
                    continue;
                }
                let (a, b) = (ports[rng.below(ports.len())].clone(), ports[rng.below(ports.len())].clone());
                let say = format!("{}.{} to {}.{}", e.block(a.block).unwrap().name, a.port, e.block(b.block).unwrap().name, b.port);
                if e.connect(a, b).is_ok() {
                    log.push(say);
                }
            }
            if let Some(m) = survives(&e) {
                bad.push(format!("{log:?}: {m}"));
            }
        }
        bad
    });
}

/// Change one value somewhere in the JSON.
fn damage(v: &mut serde_json::Value, rng: &mut Rng) -> String {
    use serde_json::Value as V;
    let (mut cur, mut path) = (v, String::new());
    loop {
        let n = match &*cur {
            V::Object(o) => o.len(),
            V::Array(a) => a.len(),
            _ => 0,
        };
        if n == 0 || (path.matches('.').count() > 2 && rng.below(6) == 0) {
            break;
        }
        let k = rng.below(n);
        cur = match cur {
            V::Object(o) => {
                let key = o.keys().nth(k).unwrap().clone();
                path += &format!(".{key}");
                o.get_mut(&key).unwrap()
            }
            V::Array(a) => {
                path += &format!(".{k}");
                &mut a[k]
            }
            _ => unreachable!(),
        };
    }
    let new = match rng.below(9) {
        0 => V::Null,
        1 => V::from(-1),
        2 => V::from(0),
        3 => V::from(1e300),
        4 => V::from(4_000_000_000u32),
        5 => V::from("ẋ \"</a>"),
        6 => V::from(""),
        7 => V::from(Vec::<f64>::new()),
        _ => V::from(255),
    };
    let s = format!("{path} = {new}");
    *cur = new;
    s
}

#[test]
fn a_damaged_file_is_refused_or_runs() {
    check(|_, d, rng| {
        let text = scape::to_json("m", d);
        let mut bad = vec![];
        for _ in 0..env("PROPS_FILES", 15) {
            let mut v: serde_json::Value = serde_json::from_str(&text).unwrap();
            let what = damage(&mut v, rng);
            match catch_unwind(AssertUnwindSafe(|| scape::from_json_notes(&v.to_string(), "m"))) {
                Err(_) => bad.push(format!("{what}: PANIC while reading")),
                Ok(Err(e)) if e.trim().is_empty() => bad.push(format!("{what}: an error without words")),
                Ok(Err(_)) => {}
                Ok(Ok((_, e, _))) => {
                    if let Some(m) = survives(&e) {
                        bad.push(format!("{what}: {m}"));
                    }
                }
            }
        }
        bad
    });
}
