//! Electrical circuits for the Model Builder's Electrical library (Dyad gaps 1–2): ideal resistors,
//! capacitors, inductors, controlled sources, sensors and the rotational electromechanical converter,
//! wired acausally (a wire joins terminals into a node).
//!
//! A circuit is reduced exactly to a linear state-space model
//!
//!   x' = A x + B u,   y = C x + D u,
//!
//! x = the capacitor voltages and inductor currents, u = the source signals (and the converters'
//! shaft speeds), y = the sensor signals (and the converters' torques). The reduction is modified
//! nodal analysis of the resistive network that remains when each capacitor is replaced by a
//! voltage source of its voltage and each inductor by a current source of its current; superposition
//! gives every branch quantity as a linear function of (x, u).
//!
//! Capacitors in parallel (any loop made only of capacitors and current sensors) share their
//! voltages: the first one in the loop keeps a state, each one that closes a loop is "merged"
//! (its voltage a sum of the others', its current C·dv/dt added to the capacitance seen by them),
//! as a structural simplification in ModelingToolkit would do. A capacitor straight across an ideal
//! voltage source follows the source and changes nothing else. A loop that needs the rate of change
//! of a source (a capacitive divider on a source, a capacitor across a motor or with an ammeter on a
//! source) is refused: it needs a resistor.
//!
//! The dual: inductors in series (a cut-set made only of inductors) share one current. An inductor
//! the network needs to reach a node (a tree branch) is merged: its current is a signed sum of the
//! others' crossing its cut, and its voltage L·di/dt adds to the inductance they see. An inductor in
//! series with a current source alone follows the source; one that would need the rate of change of
//! a source current (an inductor beside another on a current source) is refused.
//!
//! Signs (as Simscape Electrical): every element's voltage is v = v(p) − v(n), its current i flows
//! from p through the element to n. A source's signal sets v(p) − v(n) (voltage) or the current from
//! p through the source to n (current); a converter has v = K·ω and gives the torque τ = K·i on the
//! shaft (electrical power v·i in, mechanical power τ·ω out).

use crate::linalg::Mat;

/// What an element is (its parameters); see the module text for the signs.
#[derive(Clone, Debug, PartialEq)]
pub enum ElKind {
    /// resistance [Ω]
    Resistor(f64),
    /// capacitance [F], initial voltage [V]
    Capacitor(f64, f64),
    /// inductance [H], initial current [A]
    Inductor(f64, f64),
    /// v(p) − v(n) = the input signal [V]
    VoltageSource,
    /// the current from p through the source to n = the input signal [A]
    CurrentSource,
    /// v(p) − v(n) = K·ω (input ω [rad/s]); output τ = K·i [N·m]
    Converter(f64),
    /// output v(p) − v(n) [V]; draws no current
    VoltageSensor,
    /// output the current from p through the sensor to n [A]; no voltage across it
    CurrentSensor,
}

/// One element between nodes `p` and `n` (node 0 is the reference, ground).
#[derive(Clone, Debug)]
pub struct Element {
    pub block: u32,
    pub name: String,
    pub kind: ElKind,
    pub p: usize,
    pub n: usize,
}

/// A circuit's state-space model (see the module text).
#[derive(Clone, Debug)]
pub struct Circuit {
    pub a: Mat,
    pub b: Mat,
    pub c: Mat,
    pub d: Mat,
    /// the initial state (capacitor voltages, inductor currents)
    pub x0: Vec<f64>,
    /// each state: (block, its name as shown, "v" or "i", unit)
    pub states: Vec<(u32, String, &'static str, &'static str)>,
    /// each input: (block, its signal input port, unit)
    pub inputs: Vec<(u32, &'static str, &'static str)>,
    /// each output: (block, its signal output port, unit)
    pub outputs: Vec<(u32, &'static str, &'static str)>,
    /// names of the blocks of the inputs and outputs, for the equations
    pub input_names: Vec<String>,
    pub output_names: Vec<String>,
    /// the merged capacitors (not states): "C2.v = C1.v", "C4.v = V1.v"
    pub merged: Vec<String>,
    /// warnings (block, text): an initial value that is not used
    pub notes: Vec<(u32, String)>,
}

/// A problem with a circuit: the message and the blocks it is about.
#[derive(Clone, Debug, PartialEq)]
pub struct CircuitError {
    pub msg: String,
    pub blocks: Vec<u32>,
}

fn cerr(msg: impl Into<String>, blocks: Vec<u32>) -> CircuitError {
    CircuitError { msg: msg.into(), blocks }
}

/// Is the element a voltage-type branch in the reduced network (its voltage given, its current an unknown)?
fn voltage_type(k: &ElKind) -> bool {
    matches!(k, ElKind::Capacitor(..) | ElKind::VoltageSource | ElKind::Converter(_) | ElKind::CurrentSensor)
}

/// Is the element a current-type branch (its current given)?
fn current_type(k: &ElKind) -> bool {
    matches!(k, ElKind::Inductor(..) | ElKind::CurrentSource)
}

fn find(parent: &mut [usize], i: usize) -> usize {
    let mut r = i;
    while parent[r] != r {
        r = parent[r];
    }
    let mut j = i;
    while parent[j] != r {
        let next = parent[j];
        parent[j] = r;
        j = next;
    }
    r
}

/// The state-space model of the elements `els` on nodes 0 … `n_nodes − 1` (0 = reference).
/// `terminal(node)` names the terminals at a node, for the messages ("R1.n, C1.p").
pub fn analyse(els: &[Element], n_nodes: usize, terminal: &dyn Fn(usize) -> String) -> Result<Circuit, CircuitError> {
    // the parameters
    for e in els {
        let bad = match e.kind {
            ElKind::Resistor(r) => (!(r > 0.0 && r.is_finite())).then(|| format!("{}: the resistance must be > 0 (it is {r} Ω)", e.name)),
            ElKind::Capacitor(c, v0) => (!(c > 0.0 && c.is_finite() && v0.is_finite()))
                .then(|| format!("{}: the capacitance must be > 0 (it is {c} F)", e.name)),
            ElKind::Inductor(l, i0) => (!(l > 0.0 && l.is_finite() && i0.is_finite()))
                .then(|| format!("{}: the inductance must be > 0 (it is {l} H)", e.name)),
            ElKind::Converter(k) => (!k.is_finite()).then(|| format!("{}: the constant K must be a number", e.name)),
            _ => None,
        };
        if let Some(m) = bad {
            return Err(cerr(m, vec![e.block]));
        }
    }
    // a loop of voltage-type branches: their voltages are not independent. Sources, converters and
    // current sensors go in the tree first (a loop of those alone is an error); then the capacitors:
    // one that closes a loop is merged into the tree branches of its loop (see the module text)
    let mut parent: Vec<usize> = (0..n_nodes).collect();
    let mut vt: Vec<usize> = vec![];
    let mut dep: Vec<Option<Vec<(usize, f64)>>> = vec![None; els.len()];
    let mut notes: Vec<(u32, String)> = vec![];
    let caps_last = els.iter().enumerate().filter(|(_, e)| voltage_type(&e.kind) && !matches!(e.kind, ElKind::Capacitor(..)))
        .chain(els.iter().enumerate().filter(|(_, e)| matches!(e.kind, ElKind::Capacitor(..))));
    for (i, e) in caps_last {
        let (a, b) = (find(&mut parent, e.p), find(&mut parent, e.n));
        if a != b {
            parent[a] = b;
            vt.push(i);
            continue;
        }
        let path = branch_path(els, &vt, e.p, e.n);
        let mut names: Vec<String> = path.iter().map(|&(k, _)| els[k].name.clone()).collect();
        names.push(e.name.clone());
        let mut blocks: Vec<u32> = path.iter().map(|&(k, _)| els[k].block).collect();
        blocks.push(e.block);
        if !matches!(e.kind, ElKind::Capacitor(..)) {
            let what = if names.len() == 1 { format!("{} is shorted (both terminals on one node)", names[0]) }
                       else { format!("{} form a loop", names.join(", ")) };
            return Err(cerr(format!("{what} of voltage sources, current sensors or converters: their voltages \
                are not independent — add a resistor in the loop"), blocks));
        }
        let source = path.iter().any(|&(k, _)| matches!(els[k].kind, ElKind::VoltageSource | ElKind::Converter(_)));
        let other = path.iter().any(|&(k, _)| !matches!(els[k].kind, ElKind::VoltageSource));
        if source && other {
            let what = if path.iter().any(|&(k, _)| matches!(els[k].kind, ElKind::Converter(_))) { "a motor (converter)" } else { "a voltage source" };
            return Err(cerr(format!("{} closes a loop with {} that holds {what}: its current C·dv/dt would need the rate of \
                change of that voltage, which KinetusLab cannot use. Add a resistor in series with {} (a real capacitor's \
                ESR, e.g. 0.01 Ω)", e.name, names[..names.len() - 1].join(", "), e.name), blocks));
        }
        if source {
            // straight across voltage sources: it follows them from the start (Dyad retest N1)
            if let ElKind::Capacitor(_, v0) = e.kind {
                if v0 != 0.0 {
                    notes.push((e.block, format!("{} is straight across {}: it follows that voltage from the start, so its \
                        initial voltage ({} V) is not used", e.name, names[..names.len() - 1].join(", "), crate::core::fmt(v0))));
                }
            }
        }
        if !source {
            // a loop of capacitors: the initial voltages must agree (charge is shared at once)
            let v0 = |k: usize| if let ElKind::Capacitor(_, v) = els[k].kind { v } else { 0.0 };
            let want: f64 = path.iter().map(|&(k, s)| s * v0(k)).sum();
            if (want - v0(i)).abs() > 1e-9 * (1.0 + want.abs().max(v0(i).abs())) {
                let caps: Vec<String> = path.iter().filter(|&&(k, _)| matches!(els[k].kind, ElKind::Capacitor(..)))
                    .map(|&(k, _)| els[k].name.clone()).collect();
                // said as a student sees it: one other capacitor is "in parallel"; a longer loop fixes the
                // voltage by Kirchhoff's voltage law (Dyad retest N6)
                let how = if caps.len() == 1 { format!("is in parallel with {}, so they share one voltage", caps[0]) }
                          else { format!("is in a loop of capacitors with {}, so its voltage is fixed by theirs (Kirchhoff's \
                                 voltage law)", caps.join(", ")) };
                return Err(cerr(format!("{} {how}, but the initial voltages disagree: give {} an initial voltage of {} V",
                    e.name, e.name, crate::core::fmt(want)), blocks));
            }
        }
        dep[i] = Some(path);
    }
    // the rest of the tree: resistors, then the inductors the network needs to reach a node (last
    // element first, so the first inductor of a series string keeps the state); those are merged
    let mut tree: Vec<usize> = vt.clone();
    for (i, e) in els.iter().enumerate().filter(|(_, e)| matches!(e.kind, ElKind::Resistor(_))) {
        let (a, b) = (find(&mut parent, e.p), find(&mut parent, e.n));
        if a != b {
            parent[a] = b;
            tree.push(i);
        }
    }
    let mut ltree: Vec<usize> = vec![];
    for (i, e) in els.iter().enumerate().rev().filter(|(_, e)| matches!(e.kind, ElKind::Inductor(..))) {
        let (a, b) = (find(&mut parent, e.p), find(&mut parent, e.n));
        if a != b {
            parent[a] = b;
            tree.push(i);
            ltree.push(i);
        }
    }
    // a node (or group) joined to the rest only through current sources or voltage sensors
    let root0 = find(&mut parent, 0);
    for node in 1..n_nodes {
        if find(&mut parent, node) != root0 {
            let group: Vec<usize> = (1..n_nodes).filter(|&m| find(&mut parent, m) == find(&mut parent, node)).collect();
            let blocks: Vec<u32> = els.iter().filter(|e| group.contains(&e.p) || group.contains(&e.n)).map(|e| e.block).collect();
            let at: Vec<String> = group.iter().map(|&m| terminal(m)).collect();
            return Err(cerr(format!("the voltage at {} is not fixed: it connects to the rest of the circuit only through \
                current sources or voltage sensors — connect it through a resistor, or to an Electrical Reference",
                at.join("; ")), blocks));
        }
    }
    // each merged inductor k: the side F of its cut (the nodes cut off from the reference without it),
    // σ = +1 when its p is in F, and the branches crossing the cut with c = [p ∈ F] − [n ∈ F]
    // (inductors and current sources only: resistors and capacitors never cross it). KCL on F:
    // σ·i_k + Σ c·i = 0; its voltage v_k shifts F by σ·v_k
    let mut dl: Vec<Option<(Vec<bool>, f64, Vec<(usize, f64)>)>> = vec![None; els.len()];
    for &k in &ltree {
        let mut far = vec![true; n_nodes];
        far[0] = false;
        let mut q = vec![0usize];
        while let Some(nd) = q.pop() {
            for &b in tree.iter().filter(|&&b| b != k) {
                let e = &els[b];
                let other = if e.p == nd { e.n } else if e.n == nd { e.p } else { continue };
                if far[other] {
                    far[other] = false;
                    q.push(other);
                }
            }
        }
        let e = &els[k];
        let sigma = if far[e.p] { 1.0 } else { -1.0 };
        let cross: Vec<(usize, f64)> = els.iter().enumerate()
            .filter(|(b, x)| *b != k && current_type(&x.kind) && !ltree.contains(b))
            .filter_map(|(b, x)| {
                let c = f64::from(u8::from(far[x.p])) - f64::from(u8::from(far[x.n]));
                (c != 0.0).then_some((b, c))
            })
            .collect();
        let mut blocks: Vec<u32> = cross.iter().map(|&(b, _)| els[b].block).collect();
        blocks.insert(0, e.block);
        let names: Vec<String> = cross.iter().map(|&(b, _)| els[b].name.clone()).collect();
        let source = cross.iter().any(|&(b, _)| els[b].kind == ElKind::CurrentSource);
        let inductor = cross.iter().any(|&(b, _)| matches!(els[b].kind, ElKind::Inductor(..)));
        if source && inductor {
            return Err(cerr(format!("{}'s current is fixed by {} (Kirchhoff's current law where they meet), and one of them is a \
                current source: its voltage L·di/dt would need the rate of change of that current, which KinetusLab cannot \
                use. Add a resistor in parallel with {}", e.name, names.join(", "), e.name), blocks));
        }
        if source {
            if let ElKind::Inductor(_, i0) = e.kind {
                if i0 != 0.0 {
                    notes.push((e.block, format!("{} is in series with the current source {}: it carries that current from the \
                        start, so its initial current ({} A) is not used", e.name, names.join(", "), crate::core::fmt(i0))));
                }
            }
            // in series with a current source alone: v_k = L·du/dt is seen only across the cut
            if let Some(s) = els.iter().find(|x| x.kind == ElKind::VoltageSensor && far[x.p] != far[x.n]) {
                blocks.push(s.block);
                return Err(cerr(format!("{} reads the voltage across {}, which is in series with the current source {}: it \
                    would need the rate of change of the source current. Add a resistor in parallel with {}",
                    s.name, e.name, names.join(", "), e.name), blocks));
            }
        } else {
            // inductors in series: the initial currents must agree
            let i0 = |b: usize| if let ElKind::Inductor(_, v) = els[b].kind { v } else { 0.0 };
            let want = -sigma * cross.iter().map(|&(b, c)| c * i0(b)).sum::<f64>();
            if (want - i0(k)).abs() > 1e-9 * (1.0 + want.abs().max(i0(k).abs())) {
                let how = if cross.len() == 1 { format!("is in series with {}, so they carry one current", names[0]) }
                          else { format!("has its current fixed by {} (Kirchhoff's current law where they meet)", names.join(", ")) };
                return Err(cerr(format!("{} {how}, but the initial currents disagree: give {} an initial current of {} A",
                    e.name, e.name, crate::core::fmt(want)), blocks));
            }
        }
        dl[k] = Some((far, sigma, cross));
    }

    // unknowns: node voltages 1 … n_nodes−1, then the currents of the voltage-type branches
    let nn = n_nodes - 1;
    let vidx: Vec<usize> = els.iter().enumerate().filter(|(i, e)| (voltage_type(&e.kind) && dep[*i].is_none()) || dl[*i].is_some())
        .map(|(i, _)| i).collect();
    let dim = nn + vidx.len();
    // the excitations: states, then inputs
    let mut states = vec![];
    let mut x0 = vec![];
    let mut inputs = vec![];
    let mut input_names = vec![];
    for (i, e) in els.iter().enumerate() {
        match e.kind {
            ElKind::Capacitor(..) if dep[i].is_some() => {}
            ElKind::Capacitor(_, v0) => {
                states.push((e.block, e.name.clone(), "v", "V"));
                x0.push(v0);
            }
            ElKind::Inductor(..) if dl[i].is_some() => {}
            ElKind::Inductor(_, i0) => {
                states.push((e.block, e.name.clone(), "i", "A"));
                x0.push(i0);
            }
            _ => {}
        }
    }
    for e in els {
        let inp = match e.kind {
            ElKind::VoltageSource => Some(("v", "V")),
            ElKind::CurrentSource => Some(("i", "A")),
            ElKind::Converter(_) => Some(("w", "rad/s")),
            _ => None,
        };
        if let Some((p, u)) = inp {
            inputs.push((e.block, p, u));
            input_names.push(e.name.clone());
        }
    }
    let (nx, nu) = (states.len(), inputs.len());
    let ne = nx + nu;
    let mut m = Mat::zeros(dim.max(1), dim.max(1));
    let mut rhs = Mat::zeros(dim.max(1), ne.max(1));
    let row = |node: usize| (node > 0).then(|| node - 1);
    // the state of each element that has one
    let mut sidx: Vec<Option<usize>> = vec![None; els.len()];
    let mut k = 0;
    for (i, e) in els.iter().enumerate() {
        if matches!(e.kind, ElKind::Capacitor(..) | ElKind::Inductor(..)) && dep[i].is_none() && dl[i].is_none() {
            sidx[i] = Some(k);
            k += 1;
        }
    }
    let mut su = 0usize;
    for (i, e) in els.iter().enumerate() {
        if dep[i].is_some() {
            continue; // a merged capacitor: open here, its current is added below
        }
        let (p, n) = (row(e.p), row(e.n));
        match e.kind {
            ElKind::Resistor(r) => {
                let g = 1.0 / r;
                if let Some(p) = p { m[(p, p)] += g; }
                if let Some(n) = n { m[(n, n)] += g; }
                if let (Some(p), Some(n)) = (p, n) {
                    m[(p, n)] -= g;
                    m[(n, p)] -= g;
                }
            }
            _ if voltage_type(&e.kind) || dl[i].is_some() => {
                let j = nn + vidx.iter().position(|&k| k == i).unwrap();
                // the branch current leaves p and enters n; its equation is v(p) − v(n) = value
                if let Some(p) = p {
                    m[(p, j)] += 1.0;
                    m[(j, p)] += 1.0;
                }
                if let Some(n) = n {
                    m[(n, j)] -= 1.0;
                    m[(j, n)] -= 1.0;
                }
                match e.kind {
                    ElKind::Capacitor(..) => rhs[(j, sidx[i].unwrap())] = 1.0,
                    ElKind::VoltageSource => {
                        rhs[(j, nx + su)] = 1.0;
                        su += 1;
                    }
                    ElKind::Converter(k) => {
                        rhs[(j, nx + su)] = k;
                        su += 1;
                    }
                    _ => {} // current sensor, merged inductor: 0 V (a merged one's voltage is added below)
                }
            }
            _ if current_type(&e.kind) => {
                // a current I from p through the element to n leaves node p: −I on p's side, +I on n's
                let col = match e.kind {
                    ElKind::Inductor(..) => sidx[i].unwrap(),
                    _ => {
                        su += 1;
                        nx + su - 1
                    }
                };
                if let Some(p) = p { rhs[(p, col)] -= 1.0; }
                if let Some(n) = n { rhs[(n, col)] += 1.0; }
            }
            _ => {} // voltage sensor: open
        }
    }
    let z = if dim == 0 {
        Mat::zeros(0, ne)
    } else {
        let lu = m.clone().lu();
        let z = lu.solve(&rhs).ok_or_else(|| cerr("the circuit's equations have no unique solution (check its connections)", vec![]))?;
        if !z.iter().all(|v| v.is_finite()) {
            return Err(cerr("the circuit's equations have no unique solution (check its connections)", vec![]));
        }
        z.columns(0, ne).into_owned()
    };
    // a quantity as a row over the excitations
    let volt = |node: usize| -> Vec<f64> {
        match row(node) { Some(r) => (0..ne).map(|c| z[(r, c)]).collect(), None => vec![0.0; ne] }
    };
    let across = |e: &Element| -> Vec<f64> { volt(e.p).iter().zip(volt(e.n)).map(|(a, b)| a - b).collect() };
    let current0 = |i: usize| -> Vec<f64> {
        let j = nn + vidx.iter().position(|&k| k == i).unwrap();
        (0..ne).map(|c| z[(j, c)]).collect()
    };
    // a merged capacitor k: v_k = Σ s·v_b over its loop, i_k = C_k·Σ s·v_b' (only capacitor states in
    // the loop; a loop on a source alone has no effect), and i_k flows back through the loop: i_b −= s·i_k.
    // So the capacitor states obey M v' = i0, M = diag(C) + Σ_k C_k a_k a_kᵀ (a_k the signs s)
    let mut mm = Mat::zeros(nx, nx);
    for (i, e) in els.iter().enumerate() {
        match (e.kind.clone(), sidx[i]) {
            (ElKind::Capacitor(c, _), Some(s)) => mm[(s, s)] = c,
            (ElKind::Inductor(l, _), Some(s)) => mm[(s, s)] = l,
            _ => {}
        }
    }
    let loop_states = |path: &[(usize, f64)]| -> Vec<(usize, f64)> {
        path.iter().filter_map(|&(b, s)| sidx[b].map(|j| (j, s))).collect()
    };
    for (i, e) in els.iter().enumerate() {
        if let (Some(path), ElKind::Capacitor(c, _)) = (&dep[i], &e.kind) {
            let a = loop_states(path);
            for &(j1, s1) in &a {
                for &(j2, s2) in &a {
                    mm[(j1, j2)] += c * s1 * s2;
                }
            }
        }
    }
    // a merged inductor k: L_j·di_j/dt = v_j0 − Σ_k L_k c_kj Σ c_kj'·di_j'/dt over the inductor states
    // crossing its cut (with v_j0 from the network with the merged ones shorted)
    let cut_states = |cross: &[(usize, f64)]| -> Vec<(usize, f64)> {
        cross.iter().filter_map(|&(b, c)| sidx[b].map(|j| (j, c))).collect()
    };
    for (i, e) in els.iter().enumerate() {
        if let (Some((_, _, cross)), ElKind::Inductor(l, _)) = (&dl[i], &e.kind) {
            let a = cut_states(cross);
            for &(j1, s1) in &a {
                for &(j2, s2) in &a {
                    mm[(j1, j2)] += l * s1 * s2;
                }
            }
        }
    }
    let mut rhs_x = Mat::zeros(nx, ne);
    for (i, e) in els.iter().enumerate() {
        let r = match (&e.kind, sidx[i]) {
            (ElKind::Capacitor(..), Some(s)) => (s, current0(i)),
            (ElKind::Inductor(..), Some(s)) => (s, across(e)),
            _ => continue,
        };
        for (c, v) in r.1.iter().enumerate() {
            rhs_x[(r.0, c)] = *v;
        }
    }
    let dxm = if nx == 0 { Mat::zeros(0, ne) } else {
        mm.clone().lu().solve(&rhs_x).ok_or_else(|| cerr("the circuit's equations have no unique solution (check its connections)", vec![]))?
    };
    let mut dx: Vec<Vec<f64>> = (0..nx).map(|r| (0..ne).map(|c| dxm[(r, c)]).collect()).collect();
    // the current of each merged capacitor, then of each tree branch with the merged currents through it
    let mut i_dep: Vec<Option<Vec<f64>>> = vec![None; els.len()];
    for (i, e) in els.iter().enumerate() {
        if let (Some(path), ElKind::Capacitor(c, _)) = (&dep[i], &e.kind) {
            let mut r = vec![0.0; ne];
            for (j, s) in loop_states(path) {
                for (col, v) in r.iter_mut().enumerate() {
                    *v += c * s * dx[j][col];
                }
            }
            i_dep[i] = Some(r);
        }
    }
    let current = |i: usize| -> Vec<f64> {
        let mut r = current0(i);
        for (k, path) in dep.iter().enumerate() {
            let (Some(path), Some(ik)) = (path, &i_dep[k]) else { continue };
            for &(b, s) in path {
                if b == i {
                    for (col, v) in r.iter_mut().enumerate() {
                        *v -= s * ik[col];
                    }
                }
            }
        }
        r
    };
    // each merged inductor's shift of its side F: σ·v_k = −L_k Σ c·di/dt; a voltage sensor across the cut sees it
    let shift = |k: usize| -> Vec<f64> {
        let (Some((_, _, cross)), ElKind::Inductor(l, _)) = (&dl[k], &els[k].kind) else { return vec![0.0; ne] };
        let mut r = vec![0.0; ne];
        for (j, c) in cut_states(cross) {
            for (col, v) in r.iter_mut().enumerate() {
                *v -= l * c * dx[j][col];
            }
        }
        r
    };
    let shifts: Vec<Vec<f64>> = (0..els.len()).map(shift).collect();
    let across_all = |e: &Element| -> Vec<f64> {
        let mut r = across(e);
        for (k, d) in dl.iter().enumerate() {
            let Some((far, _, _)) = d else { continue };
            let c = f64::from(u8::from(far[e.p])) - f64::from(u8::from(far[e.n]));
            if c != 0.0 {
                for (col, v) in r.iter_mut().enumerate() {
                    *v += c * shifts[k][col];
                }
            }
        }
        r
    };
    // the merged capacitors and inductors, for the equations
    let mut merged = vec![];
    for (i, e) in els.iter().enumerate() {
        let Some(path) = &dep[i] else { continue };
        let mut s = String::new();
        for &(b, sg) in path {
            let q = match els[b].kind {
                ElKind::Capacitor(..) | ElKind::VoltageSource => format!("{}.v", els[b].name),
                _ => continue, // a current sensor: 0 V
            };
            if s.is_empty() {
                s = if sg < 0.0 { format!("−{q}") } else { q };
            } else {
                s.push_str(&format!(" {} {q}", if sg < 0.0 { "−" } else { "+" }));
            }
        }
        let how = if path.len() == 1 { "in parallel" } else { "a loop of capacitors" };
        merged.push(format!("{}.v = {}   (merged: {how})", e.name, if s.is_empty() { "0".into() } else { s }));
    }
    for (i, e) in els.iter().enumerate() {
        let Some((_, sigma, cross)) = &dl[i] else { continue };
        let mut s = String::new();
        for &(b, c) in cross {
            let sg = -sigma * c;
            let q = format!("{}.i", els[b].name);
            if s.is_empty() {
                s = if sg < 0.0 { format!("−{q}") } else { q };
            } else {
                s.push_str(&format!(" {} {q}", if sg < 0.0 { "−" } else { "+" }));
            }
        }
        let how = if cross.len() == 1 { "in series" } else { "Kirchhoff's current law" };
        merged.push(format!("{}.i = {}   (merged: {how})", e.name, if s.is_empty() { "0".into() } else { s }));
    }
    let mut ys: Vec<Vec<f64>> = vec![];
    let mut outputs = vec![];
    let mut output_names = vec![];
    for (i, e) in els.iter().enumerate() {
        let (y, port, unit) = match e.kind {
            ElKind::VoltageSensor => (across_all(e), "v", "V"),
            ElKind::CurrentSensor => (current(i), "i", "A"),
            ElKind::Converter(k) => (current(i).iter().map(|v| k * v).collect(), "t", "N·m"),
            _ => continue,
        };
        ys.push(y);
        outputs.push((e.block, port, unit));
        output_names.push(e.name.clone());
    }
    // round-off below 1e-15 of the row's size to exact zeros (a sensor across a source is exactly D = 1)
    let clean = |r: &mut Vec<f64>| {
        let s = r.iter().fold(0.0f64, |a, v| a.max(v.abs()));
        for v in r.iter_mut() {
            if v.abs() <= 1e-14 * s { *v = 0.0; }
        }
    };
    dx.iter_mut().for_each(clean);
    ys.iter_mut().for_each(clean);
    let a = Mat::from_fn(nx, nx, |i, j| dx[i][j]);
    let b = Mat::from_fn(nx, nu, |i, j| dx[i][nx + j]);
    let c = Mat::from_fn(ys.len(), nx, |i, j| ys[i][j]);
    let d = Mat::from_fn(ys.len(), nu, |i, j| ys[i][nx + j]);
    Ok(Circuit { a, b, c, d, x0, states, inputs, outputs, input_names, output_names, merged, notes })
}

/// The branches of the forest `vt` (indices into `els`) joining nodes `from` and `to`, in order, each
/// with its sign: v(from) − v(to) = Σ sign·v(branch), v(branch) = v(p) − v(n).
fn branch_path(els: &[Element], vt: &[usize], from: usize, to: usize) -> Vec<(usize, f64)> {
    use std::collections::{HashMap, VecDeque};
    let mut prev: HashMap<usize, (usize, usize)> = HashMap::new();
    let mut q = VecDeque::from([from]);
    let mut seen = vec![from];
    while let Some(nd) = q.pop_front() {
        if nd == to {
            break;
        }
        for &k in vt {
            let e = &els[k];
            let other = if e.p == nd { e.n } else if e.n == nd { e.p } else { continue };
            if !seen.contains(&other) {
                seen.push(other);
                prev.insert(other, (nd, k));
                q.push_back(other);
            }
        }
    }
    let mut path = vec![];
    let mut nd = to;
    while nd != from {
        let Some(&(p, k)) = prev.get(&nd) else { break };
        // walking from p to nd along branch k: +v(k) when p is its + terminal
        path.push((k, if els[k].p == p { 1.0 } else { -1.0 }));
        nd = p;
    }
    path.reverse();
    path
}

impl Circuit {
    /// The fastest pole's |λ| [1/s] (0 without states).
    pub fn fastest(&self) -> f64 {
        if self.a.nrows() == 0 {
            return 0.0;
        }
        crate::linalg::eig(&self.a).iter().map(|l| l.norm()).fold(0.0, f64::max)
    }

    /// The model as equations, one line per state and output, with the names as shown
    /// ("d(C1.v)/dt = −1000·C1.v + 1000·V1.v"); numbers with 4 significant digits.
    pub fn equations(&self) -> Vec<String> {
        let sx: Vec<String> = self.states.iter().map(|s| format!("{}.{}", s.1, s.2)).collect();
        let su: Vec<String> = self.inputs.iter().zip(&self.input_names).map(|(i, n)| format!("{n}.{}", i.1)).collect();
        let term = |row: &[f64], names: &[String], out: &mut String| {
            for (v, n) in row.iter().zip(names) {
                if *v == 0.0 {
                    continue;
                }
                let (sign, mag) = if *v < 0.0 { ("−", -v) } else { ("+", *v) };
                let num = if (mag - 1.0).abs() < 1e-12 { String::new() } else { format!("{}·", crate::core::fmt(mag)) };
                if out.is_empty() {
                    out.push_str(&format!("{}{num}{n}", if sign == "−" { "−" } else { "" }));
                } else {
                    out.push_str(&format!(" {sign} {num}{n}"));
                }
            }
        };
        let mut v = vec![];
        for i in 0..self.states.len() {
            let mut s = String::new();
            term(&self.a.row(i).iter().copied().collect::<Vec<_>>(), &sx, &mut s);
            term(&self.b.row(i).iter().copied().collect::<Vec<_>>(), &su, &mut s);
            v.push(format!("d({})/dt = {}", sx[i], if s.is_empty() { "0".into() } else { s }));
        }
        for (i, (o, n)) in self.outputs.iter().zip(&self.output_names).enumerate() {
            let mut s = String::new();
            term(&self.c.row(i).iter().copied().collect::<Vec<_>>(), &sx, &mut s);
            term(&self.d.row(i).iter().copied().collect::<Vec<_>>(), &su, &mut s);
            v.push(format!("{n}.{} = {}", o.1, if s.is_empty() { "0".into() } else { s }));
        }
        v.extend(self.merged.iter().cloned());
        v
    }

    /// The exact discretisation over a step `h` with the inputs held (zero-order hold).
    pub fn zoh(&self, h: f64) -> (Mat, Mat) {
        crate::core::zoh(&self.a, &self.b, h)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn el(block: u32, name: &str, kind: ElKind, p: usize, n: usize) -> Element {
        Element { block, name: name.into(), kind, p, n }
    }
    fn t(n: usize) -> String { format!("node{n}") }

    /// V1 → R1 → C1 to ground: v_C' = (u − v_C)/(RC); the sensor across C1 reads v_C.
    #[test]
    fn rc() {
        let els = vec![el(1, "V1", ElKind::VoltageSource, 1, 0), el(2, "R1", ElKind::Resistor(1000.0), 1, 2),
                       el(3, "C1", ElKind::Capacitor(1e-3, 0.5), 2, 0), el(4, "S", ElKind::VoltageSensor, 2, 0),
                       el(5, "I", ElKind::CurrentSensor, 0, 0)];
        let c = analyse(&els[..4], 3, &t).unwrap();
        assert!((c.a[(0, 0)] + 1.0).abs() < 1e-12 && (c.b[(0, 0)] - 1.0).abs() < 1e-12);
        assert_eq!((c.c[(0, 0)], c.d[(0, 0)]), (1.0, 0.0));
        assert_eq!(c.x0, vec![0.5]);
        assert_eq!(c.equations(), vec!["d(C1.v)/dt = −C1.v + V1.v", "S.v = C1.v"]);
        let _ = els;
    }

    /// Series RLC driven by V: i' = (u − R i − v_C)/L, v_C' = i/C; poles of L C s² + R C s + 1.
    #[test]
    fn rlc_and_current_sensor() {
        let (r, l, cap) = (2.0, 0.5, 0.1);
        let els = vec![el(1, "V", ElKind::VoltageSource, 1, 0), el(2, "R", ElKind::Resistor(r), 1, 2),
                       el(3, "L", ElKind::Inductor(l, 0.0), 2, 3), el(6, "Am", ElKind::CurrentSensor, 3, 4),
                       el(4, "C", ElKind::Capacitor(cap, 0.0), 4, 0)];
        let c = analyse(&els, 5, &t).unwrap();
        // states in element order: L.i, C.v
        assert_eq!(c.states.iter().map(|s| s.2).collect::<Vec<_>>(), ["i", "v"]);
        assert!((c.a[(1, 0)] - 1.0 / cap).abs() < 1e-12 && c.a[(1, 1)].abs() < 1e-12);
        assert!((c.a[(0, 1)] + 1.0 / l).abs() < 1e-12 && (c.a[(0, 0)] + r / l).abs() < 1e-12 && (c.b[(0, 0)] - 1.0 / l).abs() < 1e-12);
        assert_eq!((c.c[(0, 0)], c.d[(0, 0)]), (1.0, 0.0), "the ammeter reads the loop current");
        let p = crate::linalg::eig(&c.a);
        let (wn, z) = ((1.0f64 / (l * cap)).sqrt(), r / 2.0 * (cap / l).sqrt());
        assert!(p.iter().all(|s| (s.re + z * wn).abs() < 1e-9 && (s.im.abs() - wn * (1.0 - z * z).sqrt()).abs() < 1e-9), "{p:?}");
    }

    /// DC motor armature: V → R → L → converter; τ = K i, back-EMF K ω.
    #[test]
    fn converter() {
        let (r, l, k) = (1.0, 0.01, 0.05);
        let els = vec![el(1, "V", ElKind::VoltageSource, 1, 0), el(2, "R", ElKind::Resistor(r), 1, 2),
                       el(3, "L", ElKind::Inductor(l, 0.0), 2, 3), el(4, "M", ElKind::Converter(k), 3, 0)];
        let c = analyse(&els, 4, &t).unwrap();
        assert!((c.a[(0, 0)] + r / l).abs() < 1e-12);
        assert!((c.b[(0, 0)] - 1.0 / l).abs() < 1e-12 && (c.b[(0, 1)] + k / l).abs() < 1e-12);
        assert!((c.c[(0, 0)] - k).abs() < 1e-12 && c.d.iter().all(|v| *v == 0.0));
        // without the inductor the torque follows at once: τ = K (V − K ω)/R
        let els2 = vec![els[0].clone(), els[1].clone(), el(4, "M", ElKind::Converter(k), 2, 0)];
        let c2 = analyse(&els2, 3, &t).unwrap();
        assert!((c2.d[(0, 0)] - k / r).abs() < 1e-12 && (c2.d[(0, 1)] + k * k / r).abs() < 1e-12);
    }

    fn poles(c: &Circuit) -> Vec<f64> {
        let mut p: Vec<f64> = crate::linalg::eig(&c.a).iter().map(|l| { assert!(l.im.abs() < 1e-9); l.re }).collect();
        p.sort_by(|a, b| a.partial_cmp(b).unwrap());
        p
    }

    /// V → R → (C1 ∥ C2): one state, τ = R (C1 + C2); the voltmeter reads it; C2 is listed as merged.
    #[test]
    fn parallel_capacitors_merge() {
        let (r, c1, c2) = (100.0, 1e-3, 3e-3);
        let els = vec![el(1, "V", ElKind::VoltageSource, 1, 0), el(2, "R", ElKind::Resistor(r), 1, 2),
                       el(3, "C1", ElKind::Capacitor(c1, 0.2), 2, 0), el(4, "C2", ElKind::Capacitor(c2, -0.2), 0, 2),
                       el(5, "S", ElKind::VoltageSensor, 0, 2)];
        let c = analyse(&els, 3, &t).unwrap();
        assert_eq!(c.states.len(), 1);
        assert_eq!(c.x0, vec![0.2]);
        let tau = r * (c1 + c2);
        assert!((c.a[(0, 0)] + 1.0 / tau).abs() < 1e-12 && (c.b[(0, 0)] - 1.0 / tau).abs() < 1e-12, "{:?}", c.a);
        assert_eq!((c.c[(0, 0)], c.d[(0, 0)]), (-1.0, 0.0));
        assert_eq!(c.merged, vec!["C2.v = −C1.v   (merged: in parallel)"]);
        assert!(c.equations().last().unwrap().starts_with("C2.v = −C1.v"));
        // C2 reversed with an opposite initial voltage is the same capacitor; a disagreeing one is refused
        let mut bad = els.clone();
        bad[3].kind = ElKind::Capacitor(c2, 0.0);
        let e = analyse(&bad, 3, &t).unwrap_err();
        assert!(e.msg.contains("give C2 an initial voltage of −0.2 V") && e.blocks == vec![3, 4], "{e:?}");
    }

    /// C1 to ground with C2–C3 in series across it, fed through R: the loop C1, C2, C3 gives the
    /// capacitance C1 + C2 C3/(C2 + C3) and a pole at 0 (the charge kept on the node between C2 and C3).
    /// An ammeter in series with C3 reads its current C3·dv3/dt.
    #[test]
    fn capacitor_loop_and_ammeter() {
        let (r, c1, c2, c3) = (10.0, 1e-3, 2e-3, 6e-3);
        let els = vec![el(1, "V", ElKind::VoltageSource, 1, 0), el(2, "R", ElKind::Resistor(r), 1, 2),
                       el(3, "C1", ElKind::Capacitor(c1, 0.0), 2, 0), el(4, "C2", ElKind::Capacitor(c2, 0.0), 2, 3),
                       el(5, "Am", ElKind::CurrentSensor, 3, 4), el(6, "C3", ElKind::Capacitor(c3, 0.0), 4, 0)];
        let c = analyse(&els, 5, &t).unwrap();
        assert_eq!(c.states.iter().map(|s| s.1.as_str()).collect::<Vec<_>>(), ["C1", "C2"]);
        let ceq = c1 + c2 * c3 / (c2 + c3);
        let p = poles(&c);
        assert!((p[0] + 1.0 / (r * ceq)).abs() < 1e-9 && p[1].abs() < 1e-9, "{p:?}");
        assert_eq!(c.merged, vec!["C3.v = −C2.v + C1.v   (merged: a loop of capacitors)"]);
        // a loop is not "in parallel": the message says what fixes C3's voltage, and the value to use
        let mut bad = els.clone();
        bad[2].kind = ElKind::Capacitor(c1, 0.7);
        let e = analyse(&bad, 5, &t).unwrap_err();
        assert!(e.msg.contains("C3 is in a loop of capacitors with C2, C1") && e.msg.contains("initial voltage of 0.7 V"), "{e:?}");
        // at t = 0 with x = 0 and u = 1: the node voltage rises at 1/(R ceq); the series pair takes
        // the share C2 C3/(C2 + C3)/ceq of the current 1/R, and the ammeter reads it
        let share = c2 * c3 / (c2 + c3) / ceq / r;
        assert!((c.d[(0, 0)] - share).abs() < 1e-12, "{:?}", c.d);
    }

    /// A capacitor straight across a voltage source follows it and changes nothing else.
    #[test]
    fn capacitor_across_a_source() {
        let els = vec![el(1, "V", ElKind::VoltageSource, 1, 0), el(2, "Cd", ElKind::Capacitor(1e-6, 5.0), 1, 0),
                       el(3, "R", ElKind::Resistor(1000.0), 1, 2), el(4, "C", ElKind::Capacitor(1e-3, 0.0), 2, 0)];
        let c = analyse(&els, 3, &t).unwrap();
        assert_eq!(c.states.iter().map(|s| s.1.as_str()).collect::<Vec<_>>(), ["C"]);
        assert!((c.a[(0, 0)] + 1.0).abs() < 1e-12 && (c.b[(0, 0)] - 1.0).abs() < 1e-12);
        assert_eq!(c.merged, vec!["Cd.v = V.v   (merged: in parallel)"]);
        // its initial 5 V is not used, and the circuit says so
        assert_eq!(c.notes.len(), 1);
        assert!(c.notes[0].0 == 2 && c.notes[0].1.contains("initial voltage (5 V) is not used"), "{:?}", c.notes);
        // but not where its current C·dv/dt would be needed
        let refused = [
            // a capacitive divider on the source
            vec![el(1, "V", ElKind::VoltageSource, 1, 0), el(2, "C1", ElKind::Capacitor(1.0, 0.0), 1, 2),
                 el(3, "C2", ElKind::Capacitor(1.0, 0.0), 2, 0)],
            // an ammeter between the source and the capacitor
            vec![el(1, "V", ElKind::VoltageSource, 1, 0), el(2, "Am", ElKind::CurrentSensor, 1, 2),
                 el(3, "C2", ElKind::Capacitor(1.0, 0.0), 2, 0)],
            // a capacitor across a motor
            vec![el(1, "V", ElKind::VoltageSource, 1, 0), el(2, "R", ElKind::Resistor(1.0), 1, 2),
                 el(4, "M", ElKind::Converter(0.1), 2, 0), el(3, "C2", ElKind::Capacitor(1.0, 0.0), 2, 0)],
        ];
        for els in refused {
            let e = analyse(&els, 3, &t).unwrap_err();
            assert!(e.msg.starts_with("C2 closes a loop with") && e.msg.contains("Add a resistor in series with C2"), "{e:?}");
            assert!(e.blocks.contains(&3));
        }
    }

    /// V → R → L1 → L2 to ground: one state (L1.i), τ = (L1 + L2)/R; a voltmeter across L2 reads
    /// L2·di/dt = L2/(L1 + L2)·(u − R i).
    #[test]
    fn series_inductors_merge() {
        let (r, l1, l2) = (4.0, 0.3, 0.5);
        let els = vec![el(1, "V", ElKind::VoltageSource, 1, 0), el(2, "R", ElKind::Resistor(r), 1, 2),
                       el(3, "L1", ElKind::Inductor(l1, 0.1), 2, 3), el(4, "L2", ElKind::Inductor(l2, 0.1), 3, 0),
                       el(5, "S", ElKind::VoltageSensor, 3, 0)];
        let c = analyse(&els, 4, &t).unwrap();
        assert_eq!(c.states.iter().map(|s| s.1.as_str()).collect::<Vec<_>>(), ["L1"]);
        assert_eq!(c.x0, vec![0.1]);
        let lt = l1 + l2;
        assert!((c.a[(0, 0)] + r / lt).abs() < 1e-12 && (c.b[(0, 0)] - 1.0 / lt).abs() < 1e-12, "{:?}", c.a);
        assert!((c.c[(0, 0)] + r * l2 / lt).abs() < 1e-12 && (c.d[(0, 0)] - l2 / lt).abs() < 1e-12, "{:?} {:?}", c.c, c.d);
        assert_eq!(c.merged, vec!["L2.i = L1.i   (merged: in series)"]);
        // L2 reversed carries −i; a disagreeing initial current is refused with the value to use
        let mut rev = els.clone();
        rev[3] = el(4, "L2", ElKind::Inductor(l2, -0.1), 0, 3);
        assert_eq!(analyse(&rev, 4, &t).unwrap().merged, vec!["L2.i = −L1.i   (merged: in series)"]);
        rev[3].kind = ElKind::Inductor(l2, 0.0);
        let e = analyse(&rev, 4, &t).unwrap_err();
        assert!(e.msg.contains("give L2 an initial current of −0.1 A") && e.blocks == vec![4, 3], "{e:?}");
    }

    /// Series RLC with the inductance split around the capacitor: V–R–L1–C–L2. The poles are those of
    /// (L1 + L2) C s² + R C s + 1.
    #[test]
    fn inductors_in_series_through_a_capacitor() {
        let (r, l1, l2, cap) = (2.0, 0.2, 0.3, 0.1);
        let els = vec![el(1, "V", ElKind::VoltageSource, 1, 0), el(2, "R", ElKind::Resistor(r), 1, 2),
                       el(3, "L1", ElKind::Inductor(l1, 0.0), 2, 3), el(4, "C", ElKind::Capacitor(cap, 0.0), 3, 4),
                       el(5, "L2", ElKind::Inductor(l2, 0.0), 4, 0)];
        let c = analyse(&els, 5, &t).unwrap();
        assert_eq!(c.states.len(), 2);
        let l = l1 + l2;
        let (wn, z) = ((1.0f64 / (l * cap)).sqrt(), r / 2.0 * (cap / l).sqrt());
        let p = crate::linalg::eig(&c.a);
        assert!(p.iter().all(|s| (s.re + z * wn).abs() < 1e-9 && (s.im.abs() - wn * (1.0 - z * z).sqrt()).abs() < 1e-9), "{p:?}");
    }

    /// A current source through an inductor into R: the inductor follows the source (no state) and R
    /// sees R·u; a voltmeter across that inductor, or a second inductor beside it, is refused.
    #[test]
    fn inductor_on_a_current_source() {
        let els = vec![el(1, "I1", ElKind::CurrentSource, 0, 1), el(2, "L", ElKind::Inductor(0.5, 0.0), 1, 2),
                       el(3, "R", ElKind::Resistor(5.0), 2, 0), el(4, "S", ElKind::VoltageSensor, 2, 0)];
        let c = analyse(&els, 3, &t).unwrap();
        assert!(c.states.is_empty());
        assert_eq!(c.d[(0, 0)], 5.0);
        assert_eq!(c.merged, vec!["L.i = I1.i   (merged: in series)"]);
        assert!(c.notes.is_empty(), "i0 = 0: nothing to say");
        let mut i0 = els.clone();
        i0[1].kind = ElKind::Inductor(0.5, 2.0);
        let n = analyse(&i0, 3, &t).unwrap().notes;
        assert!(n.len() == 1 && n[0].1.contains("initial current (2 A) is not used"), "{n:?}");
        let mut bad = els.clone();
        bad[3] = el(4, "S", ElKind::VoltageSensor, 1, 2);
        let e = analyse(&bad, 3, &t).unwrap_err();
        assert!(e.msg.starts_with("S reads the voltage across L") && e.msg.contains("in parallel with L"), "{e:?}");
        // I1 into node 1, L1 to ground and L2 then R to ground: i1 + i2 = u needs du/dt
        let els = vec![el(1, "I1", ElKind::CurrentSource, 0, 1), el(2, "L1", ElKind::Inductor(1.0, 0.0), 1, 0),
                       el(3, "L2", ElKind::Inductor(1.0, 0.0), 1, 2), el(4, "R", ElKind::Resistor(1.0), 2, 0)];
        let e = analyse(&els, 3, &t).unwrap_err();
        assert!(e.msg.starts_with("L2's current is fixed by") && e.msg.contains("Add a resistor in parallel with L2"), "{e:?}");
    }

    #[test]
    fn errors() {
        // two voltage sources in parallel are refused; so is a shorted ammeter
        let e = analyse(&[el(1, "V1", ElKind::VoltageSource, 1, 0), el(2, "V2", ElKind::VoltageSource, 1, 0)], 2, &t).unwrap_err();
        assert!(e.msg.starts_with("V1, V2 form a loop") && e.blocks == vec![1, 2], "{e:?}");
        let e = analyse(&[el(1, "Am", ElKind::CurrentSensor, 1, 1)], 2, &t).unwrap_err();
        assert!(e.msg.starts_with("Am is shorted"), "{e:?}");
        // a node reached only through a current source: its voltage is not fixed
        let e = analyse(&[el(1, "I1", ElKind::CurrentSource, 0, 1), el(2, "S", ElKind::VoltageSensor, 1, 0)], 2, &t).unwrap_err();
        assert!(e.msg.contains("node1") && e.msg.contains("not fixed"), "{e:?}");
        let e = analyse(&[el(1, "R1", ElKind::Resistor(0.0), 1, 0)], 2, &t).unwrap_err();
        assert!(e.msg.contains("resistance must be > 0"));
    }
}
