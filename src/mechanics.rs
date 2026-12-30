//! The mechanics of a model, read from MuJoCo: its equations of motion as formulas, and the forces
//! on each of its bodies.
//!
//! **Equations.** For joints that turn (hinges) and slide, every entry of the inertia matrix M(q) and of
//! the gravity vector g(q) is a sum of terms  c · qₛᵖ · cos(k·q)  or  sin(k·q), with |k| ≤ 2 for each
//! hinge and p ≤ 2 for each slide. MuJoCo is evaluated on a grid with as many points as there are such
//! terms (5 angles for a hinge, 3 positions for a slide), which gives the coefficients exactly: no
//! small-angle approximation and no fitting error. The velocity terms follow from M (Christoffel
//! symbols):
//!
//!   M(q) q̈ + h(q, q̇) + D q̇ + s(q) + g(q) = B u,   hᵢ = Σ (∂Mᵢⱼ/∂qₖ − ½ ∂Mⱼₖ/∂qᵢ) q̇ⱼ q̇ₖ.
//!
//! The result is then compared with MuJoCo at random states ([`Equations::error`]).
//!
//! **Free-body diagram.** A part is a body with all that is fixed to it. MuJoCo gives the force that
//! each part needs from its parent; from it the loads are listed one by one (weight, joint reactions,
//! motors, springs, dampers, friction, contacts), and their sum is compared with m·a and with the
//! rate of change of the angular momentum.

use std::collections::BTreeMap;
use std::f64::consts::PI;
use std::sync::Arc;

use crate::core::Plant;
use crate::ffi;
use crate::gui::tex;
use crate::linalg::Mat;
use crate::mj::{Data, Model};

// =====================================================================================
// Formulas
// =====================================================================================

/// c · Π qⱼ^pow[j] · cos(k·q)   (or sin).
#[derive(Clone, Debug, PartialEq)]
pub struct Term {
    pub c: f64,
    pub pow: Vec<u8>,
    pub k: Vec<i8>,
    pub sin: bool,
}

pub type Expr = Vec<Term>;

pub fn eval(e: &Expr, q: &[f64]) -> f64 {
    e.iter().map(|t| {
        let arg: f64 = t.k.iter().zip(q).map(|(k, q)| *k as f64 * q).sum();
        let p: f64 = t.pow.iter().zip(q).map(|(p, q)| q.powi(*p as i32)).product();
        t.c * p * if t.sin { arg.sin() } else { arg.cos() }
    }).sum()
}

/// ∂e/∂qⱼ
fn diff(e: &Expr, j: usize) -> Expr {
    let mut out = vec![];
    for t in e {
        if t.pow[j] > 0 {
            let mut d = t.clone();
            d.c *= t.pow[j] as f64;
            d.pow[j] -= 1;
            out.push(d);
        }
        if t.k[j] != 0 {
            let mut d = t.clone();
            d.c *= if t.sin { t.k[j] as f64 } else { -(t.k[j] as f64) };
            d.sin = !t.sin;
            out.push(d);
        }
    }
    out
}

/// Σ cᵢ eᵢ with equal terms put together and terms below `drop` left out.
fn combine(parts: &[(f64, &Expr)], drop: f64) -> Expr {
    let mut map: BTreeMap<(Vec<u8>, Vec<i8>, bool), f64> = BTreeMap::new();
    for (f, e) in parts {
        for t in e.iter() {
            *map.entry((t.pow.clone(), t.k.clone(), t.sin)).or_default() += f * t.c;
        }
    }
    map.into_iter().filter(|(_, c)| c.abs() > drop).map(|((pow, k, sin), c)| Term { c, pow, k, sin }).collect()
}

/// The grid on which MuJoCo is evaluated: 5 angles for a hinge, 3 positions (−a, 0, a) for a slide, about `mid`.
struct Grid {
    hinge: Vec<bool>,
    /// half the range of the slides
    a: f64,
    /// the middle of that range, in units of a
    mid: f64,
}

impl Grid {
    fn count(hinge: &[bool]) -> usize {
        hinge.iter().map(|h| if *h { 5 } else { 3 }).fold(1usize, |a, b| a.saturating_mul(b))
    }
    fn nodes(&self, j: usize) -> usize {
        if self.hinge[j] { 5 } else { 3 }
    }
    fn at(&self, j: usize, i: usize) -> f64 {
        if self.hinge[j] { 2.0 * PI * (i as f64 - 2.0) / 5.0 } else { self.a * (self.mid + i as f64 - 1.0) }
    }
    /// Values on the grid (last joint fastest) → the formula. `scale`: what counts as large.
    fn expr(&self, mut f: Vec<f64>, scale: f64) -> Expr {
        let n = self.hinge.len();
        // joint by joint, values → coefficients of [1, cos q, sin q, cos 2q, sin 2q] or [1, q/a, (q/a)²]
        let mut stride = 1;
        for j in (0..n).rev() {
            let m = self.nodes(j);
            for start in (0..f.len()).filter(|i| (i / stride) % m == 0) {
                let v: Vec<f64> = (0..m).map(|i| f[start + i * stride]).collect();
                let c: Vec<f64> = if self.hinge[j] {
                    let sum = |g: &dyn Fn(f64) -> f64| v.iter().enumerate().map(|(i, y)| y * g(self.at(j, i))).sum::<f64>();
                    vec![sum(&|_| 0.2), sum(&|x| 0.4 * x.cos()), sum(&|x| 0.4 * x.sin()),
                         sum(&|x| 0.4 * (2.0 * x).cos()), sum(&|x| 0.4 * (2.0 * x).sin())]
                } else {
                    // in powers of (q/a − mid), then of q/a
                    let (c0, c1, c2) = (v[1], (v[2] - v[0]) / 2.0, (v[2] + v[0]) / 2.0 - v[1]);
                    vec![c0 - c1 * self.mid + c2 * self.mid * self.mid, c1 - 2.0 * c2 * self.mid, c2]
                };
                for (i, x) in c.into_iter().enumerate() {
                    f[start + i * stride] = x;
                }
            }
            stride *= m;
        }
        // products of cosines and sines → cos(k·q), sin(k·q): e^{ik·q} with a complex coefficient
        let mut map: BTreeMap<(Vec<u8>, Vec<i8>), (f64, f64)> = BTreeMap::new();
        for (idx, &c) in f.iter().enumerate() {
            if c.abs() < 1e-11 * scale {
                continue;
            }
            let (mut rest, mut pow) = (idx, vec![0u8; n]);
            let mut waves: Vec<(Vec<i8>, f64, f64)> = vec![(vec![0; n], c, 0.0)];
            for j in (0..n).rev() {
                let i = rest % self.nodes(j);
                rest /= self.nodes(j);
                if !self.hinge[j] {
                    pow[j] = i as u8;
                    for w in &mut waves {
                        w.1 /= self.a.powi(i as i32);
                        w.2 /= self.a.powi(i as i32);
                    }
                } else if i > 0 {
                    let (h, sin) = (i.div_ceil(2) as i8, i % 2 == 0);
                    waves = waves.into_iter().flat_map(|(k, re, im)| {
                        // cos = (e⁺ + e⁻)/2,  sin = (e⁺ − e⁻)/2i
                        [1i8, -1].map(|s| {
                            let mut k = k.clone();
                            k[j] = s * h;
                            if sin { (k, s as f64 * im / 2.0, -(s as f64) * re / 2.0) } else { (k, re / 2.0, im / 2.0) }
                        })
                    }).collect();
                }
            }
            for (k, re, im) in waves {
                let e = map.entry((pow.clone(), k)).or_default();
                e.0 += re;
                e.1 += im;
            }
        }
        let mut out = vec![];
        for ((pow, k), (re, im)) in map {
            let size: f64 = pow.iter().map(|p| self.a.powi(*p as i32)).product();
            let mut push = |c: f64, sin: bool| if (c * size).abs() > 1e-10 * scale {
                out.push(Term { c, pow: pow.clone(), k: k.clone(), sin });
            };
            match k.iter().find(|k| **k != 0) {
                None => push(re, false),
                Some(first) if *first > 0 => {
                    push(2.0 * re, false);
                    push(-2.0 * im, true);
                }
                _ => {}
            }
        }
        out
    }
}

/// A term as it is written: a number and its factor.
struct Shown {
    c: f64,
    tex: String,
    julia: String,
}

/// How the joints are written.
pub struct Names {
    /// LaTeX symbol of each joint
    pub q: Vec<String>,
    /// LaTeX symbol of each input
    pub u: Vec<String>,
}

fn dot(s: &str, n: usize) -> String {
    // the dot goes on the letter, not on its subscript
    let (base, sub) = match s.find("_{") { Some(i) => (&s[..i], &s[i..]), None => (s, "") };
    format!("\\{}{{{base}}}{sub}", if n == 1 { "dot" } else { "ddot" })
}

/// The terms of `e` as they are written: a + b cos 2θ becomes (a + b) − 2b sin²θ.
fn shown(e: &Expr, names: &Names) -> Vec<Shown> {
    let zero = |k: &[i8]| k.iter().all(|k| *k == 0);
    let mut plain: Vec<Term> = e.clone();
    let mut squares: Vec<(Term, usize)> = vec![];
    for i in 0..e.len() {
        let t = &e[i];
        let used: Vec<usize> = (0..t.k.len()).filter(|&j| t.k[j] != 0).collect();
        if t.sin || used.len() != 1 || t.k[used[0]] != 2 {
            continue;
        }
        let Some(p) = plain.iter().position(|p| p.pow == t.pow && zero(&p.k)) else { continue };
        plain[p].c += t.c;
        plain.retain(|p| !(p.pow == t.pow && p.k == t.k && !p.sin));
        squares.push((Term { c: -2.0 * t.c, ..t.clone() }, used[0]));
    }
    let big = e.iter().map(|t| t.c.abs()).fold(0.0, f64::max);
    plain.retain(|t| t.c.abs() > 1e-9 * big);
    let powers = |t: &Term, tex: bool| -> Vec<String> {
        t.pow.iter().enumerate().filter(|(_, p)| **p > 0).map(|(j, p)| match (tex, p) {
            (true, 1) => names.q[j].clone(),
            (true, p) => format!("{{{}}}^{{{p}}}", names.q[j]),
            (false, 1) => format!("q[{}]", j + 1),
            (false, p) => format!("q[{}]^{p}", j + 1),
        }).collect()
    };
    let mut out: Vec<(usize, Shown)> = vec![];
    for t in &plain {
        let (mut a, mut b) = (powers(t, true), powers(t, false));
        if !zero(&t.k) {
            let sum = |f: &dyn Fn(usize) -> String| {
                let mut s = String::new();
                for (j, &k) in t.k.iter().enumerate().filter(|(_, k)| **k != 0) {
                    s += match (s.is_empty(), k > 0) { (true, true) => "", (true, false) => "-", (false, true) => " + ", (false, false) => " - " };
                    if k.abs() != 1 {
                        s += &format!("{}", k.abs());
                    }
                    s += &f(j);
                }
                s
            };
            let f = if t.sin { "sin" } else { "cos" };
            let arg = sum(&|j| names.q[j].clone());
            let one = t.k.iter().filter(|k| **k != 0).count() == 1 && t.k.iter().all(|k| k.abs() < 2);
            a.push(if one { format!("\\{f} {arg}") } else { format!("\\{f}({arg})") });
            b.push(format!("{f}({})", sum(&|j| format!("q[{}]", j + 1))));
        }
        let order = t.pow.iter().map(|p| *p as usize).sum::<usize>() + 10 * t.k.iter().map(|k| k.unsigned_abs() as usize).sum::<usize>();
        out.push((order, Shown { c: t.c, tex: a.join("\\,"), julia: b.join("*") }));
    }
    for (t, j) in &squares {
        let (mut a, mut b) = (powers(t, true), powers(t, false));
        a.push(format!("\\sin^{{2}} {}", names.q[*j]));
        b.push(format!("sin(q[{}])^2", j + 1));
        out.push((20, Shown { c: t.c, tex: a.join("\\,"), julia: b.join("*") }));
    }
    out.sort_by_key(|(o, _)| *o);
    out.into_iter().map(|(_, s)| s).collect()
}

/// `coefficient factor` with the sign apart; an empty factor is a plain number.
fn tex_term(c: f64, factor: &str) -> (bool, String) {
    let n = tex::num(c.abs());
    let body = if factor.is_empty() { n } else if n == "1" { factor.to_string() } else { format!("{n}\\,{factor}") };
    (c < 0.0, body)
}

fn join_tex(terms: &[(bool, String)]) -> String {
    let mut s = String::new();
    for (i, (neg, t)) in terms.iter().enumerate() {
        s += match (i, neg) { (0, true) => "-", (0, false) => "", (_, true) => " - ", (_, false) => " + " };
        s += t;
    }
    if s.is_empty() { "0".into() } else { s }
}

/// An entry of a matrix in LaTeX.
pub fn expr_tex(e: &Expr, names: &Names) -> String {
    join_tex(&shown(e, names).iter().map(|s| tex_term(s.c, &s.tex)).collect::<Vec<_>>())
}

/// A number for program text: 12 significant digits, so 0.05 is not 0.04999999999999999.
fn julia_num(c: f64) -> String {
    let r: f64 = format!("{c:.11e}").parse().unwrap_or(c);
    format!("{r:?}")
}

fn expr_julia(e: &Expr, names: &Names) -> String {
    let mut s = String::new();
    for (i, t) in shown(e, names).iter().enumerate() {
        s += match (i, t.c < 0.0) { (0, true) => "-", (0, false) => "", (_, true) => " - ", (_, false) => " + " };
        s += &julia_num(t.c.abs());
        if !t.julia.is_empty() {
            s += "*";
            s += &t.julia;
        }
    }
    if s.is_empty() { "0.0".into() } else { s }
}

// =====================================================================================
// Equations of motion
// =====================================================================================

/// Grids up to this size are computed (5 hinges: 3125 points).
const MAX_GRID: usize = 4000;

/// How an input reaches the mechanism.
#[derive(Clone, Debug, PartialEq)]
pub enum InputLag {
    None,
    /// τ ȧ = u − a, and a acts on the mechanism
    Filter(f64),
    /// ȧ = u
    Integrator,
    /// an activation with other dynamics (a muscle, a plug-in)
    Other,
}

/// M(q) q̈ + h(q, q̇) + D q̇ + s(q) + g(q) = B u − f sgn q̇, with q the joints' positions from the
/// model's reference position.
pub struct Equations {
    pub joints: Vec<String>,
    pub hinge: Vec<bool>,
    pub inputs: Vec<String>,
    pub lag: Vec<InputLag>,
    /// n × n
    pub m: Vec<Vec<Expr>>,
    pub g: Vec<Expr>,
    /// springs (and position feedback inside actuators), moved to the left side
    pub s: Vec<Expr>,
    /// dampers (and speed feedback inside actuators, as a motor's back-EMF), n × n
    pub d: Vec<Vec<Expr>>,
    /// n × nu
    pub b: Vec<Vec<Expr>>,
    /// Coulomb friction f of each joint
    pub friction: Vec<f64>,
    /// `h[i][(j, k)]`, j ≤ k: the coefficient of q̇ⱼ q̇ₖ
    pub h: Vec<BTreeMap<(usize, usize), Expr>>,
    /// the springs, dampers or actuators have no formula of this kind (a spring between two points of
    /// a turning body, a muscle …): s, D and B are then empty
    pub forces_ok: bool,
    /// the largest difference from MuJoCo at random states, relative to the largest value
    pub error: f64,
    /// back-EMF or another feedback inside an actuator is part of D and s
    pub actuator_feedback: bool,
    /// loops: the constraint forces Jᵀλ are to be added on the right side
    pub closed: bool,
    /// bodies can touch: the equations hold while they do not
    pub touch: bool,
    /// a motor or a joint has a force limit, which is not in the equations
    pub limited: bool,
}

/// Take the force limits of the actuators, joints and tendons out of `copy`; whether it had any.
fn force_limits(copy: &Model) -> bool {
    let r = copy.raw();
    let mut any = false;
    for (p, n) in [(r.actuator_forcelimited, r.nu), (r.jnt_actfrclimited, r.njnt), (r.tendon_actfrclimited, r.ntendon)] {
        for i in 0..n as usize {
            unsafe {
                any |= *p.add(i) != 0;
                *p.add(i) = 0;
            }
        }
    }
    any
}

/// The page shows the matrices of a model with at most this many joints.
pub const MAX_MATRIX: usize = 8;

/// A small deterministic random sequence in (−1, 1).
struct Rand(u64);
impl Rand {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        (self.0 >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    }
}

fn raw_f(p: *const f64, n: usize) -> Vec<f64> {
    if n == 0 || p.is_null() { vec![] } else { unsafe { std::slice::from_raw_parts(p, n) }.to_vec() }
}
fn raw_i(p: *const i32, n: usize) -> Vec<i32> {
    if n == 0 || p.is_null() { vec![] } else { unsafe { std::slice::from_raw_parts(p, n) }.to_vec() }
}

/// The lengths of the springs and dampers between points, at the reference position.
fn point_tendons(m: &Model) -> Vec<f64> {
    let r = m.raw();
    let nt = r.ntendon as usize;
    let (adr, num, wrap) = (raw_i(r.tendon_adr, nt), raw_i(r.tendon_num, nt), raw_i(r.wrap_type, r.nwrap as usize));
    let len = raw_f(r.tendon_length0, nt);
    (0..nt).filter(|&t| wrap[adr[t] as usize..(adr[t] + num[t]) as usize].contains(&ffi::mjtWrap_::mjWRAP_SITE)).map(|t| len[t]).collect()
}

/// The model evaluated for the formulas.
struct Probe<'a> {
    p: &'a Plant,
    d: Data,
    q0: Vec<f64>,
    /// controls for which every actuator is inside its range, and a small step from them
    ub: Vec<f64>,
    du: Vec<f64>,
}

impl Probe<'_> {
    fn pose(&mut self, q: &[f64], v: &[f64]) {
        self.d.qpos().copy_from_slice(&self.q0);
        self.d.qvel().fill(0.0);
        for (i, j) in self.p.joints.iter().enumerate() {
            self.d.qpos()[j.qposadr] += q[i];
            self.d.qvel()[j.dofadr] = v[i];
        }
    }
    /// M (row by row) and the gravity and velocity forces.
    fn inertia(&mut self, q: &[f64], v: &[f64]) -> (Vec<f64>, Vec<f64>) {
        self.pose(q, v);
        self.d.ctrl().fill(0.0);
        self.d.act().fill(0.0);
        self.d.forward();
        let n = self.p.joints.len();
        (self.d.full_m(), raw_f(unsafe { (*self.d.ptr()).qfrc_bias }, n))
    }
    /// The forces of springs, dampers and actuators for the controls (or activations) `u`.
    fn forces(&mut self, q: &[f64], v: &[f64], u: &[f64]) -> Vec<f64> {
        self.pose(q, v);
        self.set_input(u);
        self.d.forward();
        let n = self.p.joints.len();
        let (a, b) = unsafe { ((*self.d.ptr()).qfrc_passive, (*self.d.ptr()).qfrc_actuator) };
        raw_f(a, n).iter().zip(raw_f(b, n)).map(|(a, b)| a + b).collect()
    }
    fn set_input(&mut self, u: &[f64]) {
        let m = self.d.model.clone();
        for i in 0..m.nu() {
            let (adr, num) = (m.actuator_actadr()[i], m.actuator_actnum()[i]);
            if adr >= 0 && num > 0 {
                self.d.ctrl()[i] = self.ub[i];
                self.d.act()[(adr + num - 1) as usize] = u[i];
            } else {
                self.d.ctrl()[i] = u[i];
            }
        }
    }
}

impl Equations {
    /// The equations of `p`, or why there are none.
    pub fn new(p: &Plant) -> Result<Equations, String> {
        let m = &p.model;
        let n = p.joints.len();
        if m.nv() == 0 {
            return Err("The model has no joints, so there are no equations of motion.".into());
        }
        if n != m.nv() {
            return Err("The model has a free or ball joint. Its orientation is not a set of independent angles, so its equations \
                        do not have the form M(q) q̈ + … with one q for each joint. The free-body diagram works.".into());
        }
        let hinge: Vec<bool> = p.joints.iter().map(|j| j.hinge).collect();
        let size = Grid::count(&hinge);
        if size > MAX_GRID {
            return Err(format!("The model has {n} joints. Its equations would fill many pages{}", if n <= MAX_MATRIX {
                ", so only the matrices at the shown moment are given."
            } else {
                ". The free-body diagram works."
            }));
        }
        let nu = m.nu();
        let copy: Arc<Model> = m.linearization_copy();
        // (a private copy) the formulas are those of the motors below their force limits
        let limited = force_limits(&copy);
        let range = m.ctrl_range();
        let ub: Vec<f64> = range.iter().map(|(lo, hi)| 0f64.clamp(lo.min(*hi), *hi)).collect();
        let du: Vec<f64> = range.iter().zip(&ub).map(|((lo, hi), u)| {
            let (up, down) = (hi - u, u - lo);
            if up >= down { up.min(1.0) } else { -down.min(1.0) }
        }).collect();
        let q0 = Data::new(m).qpos().to_vec();
        let mut pr = Probe { p, d: Data::new(&copy), q0, ub, du };
        let zero = vec![0.0; n];

        // M and g on the grid
        let grid = Grid { hinge: hinge.clone(), a: 1.0, mid: 0.0 };
        let point = |g: &Grid, mut i: usize| -> Vec<f64> {
            let mut q = vec![0.0; n];
            for j in (0..n).rev() {
                q[j] = g.at(j, i % g.nodes(j));
                i /= g.nodes(j);
            }
            q
        };
        let (mut ms, mut gs) = (vec![vec![0.0; size]; n * n], vec![vec![0.0; size]; n]);
        for i in 0..size {
            let (mm, b) = pr.inertia(&point(&grid, i), &zero);
            for (k, x) in mm.into_iter().enumerate() {
                ms[k][i] = x;
            }
            for (k, x) in b.into_iter().enumerate() {
                gs[k][i] = x;
            }
        }
        let peak = |v: &[f64]| v.iter().fold(0.0f64, |a, b| a.max(b.abs()));
        let diag: Vec<f64> = (0..n).map(|i| peak(&ms[i * n + i])).collect();
        let me: Vec<Vec<Expr>> = (0..n).map(|i| (0..n).map(|j| {
            // the size of a coupling term is judged by the inertias it couples
            grid.expr(std::mem::take(&mut ms[i * n + j]), (diag[i] * diag[j]).sqrt().max(1e-300))
        }).collect()).collect();
        let total: f64 = raw_f(m.raw().body_mass, m.nbody()).iter().sum();
        let weight = m.raw().opt.gravity.iter().map(|g| g * g).sum::<f64>().sqrt();
        let ge: Vec<Expr> = (0..n).map(|i| {
            // (a joint that gravity cannot turn has rounding only: judged by the weight of the parts)
            let s = peak(&gs[i]).max(1e-6 * weight * diag[i]).max(1e-3 * weight * (diag[i] * total).sqrt()).max(1e-300);
            grid.expr(std::mem::take(&mut gs[i]), s)
        }).collect();

        // the velocity terms (Christoffel symbols of M)
        let mut h: Vec<BTreeMap<(usize, usize), Expr>> = vec![BTreeMap::new(); n];
        for i in 0..n {
            for j in 0..n {
                for k in j..n {
                    let (a, b, c) = (diff(&me[i][j], k), diff(&me[i][k], j), diff(&me[j][k], i));
                    let e = if j == k { combine(&[(1.0, &a), (-0.5, &c)], 0.0) } else { combine(&[(1.0, &a), (1.0, &b), (-1.0, &c)], 0.0) };
                    let e: Expr = e.into_iter().filter(|t| t.c.abs() > 1e-10 * (diag[i] * (diag[j] * diag[k]).sqrt()).sqrt()).collect();
                    if !e.is_empty() {
                        h[i].insert((j, k), e);
                    }
                }
            }
        }

        let mut eq = Equations {
            joints: p.joints.iter().map(|j| j.name.clone()).collect(),
            hinge: hinge.clone(),
            inputs: p.inputs.clone(),
            lag: lags(m),
            m: me, g: ge, h,
            s: vec![vec![]; n],
            d: vec![vec![vec![]; n]; n],
            b: vec![vec![vec![]; nu]; n],
            friction: p.joints.iter().map(|j| m.dof_frictionloss()[j.dofadr]).collect(),
            forces_ok: true,
            error: 0.0,
            actuator_feedback: raw_i(m.raw().actuator_biastype, nu).iter().any(|b| *b != 0),
            closed: crate::closed::is_closed(m),
            touch: can_touch(m),
            limited,
        };
        eq.forces(&mut pr);
        eq.error = eq.check(&mut pr);
        Ok(eq)
    }

    /// s, D and B.
    fn forces(&mut self, pr: &mut Probe) {
        let (n, nu) = (self.joints.len(), self.inputs.len());
        // near the reference position: a spring's length is √(…) far away
        let mut small = Grid { hinge: self.hinge.clone(), a: (0.02 * pr.p.model.stat_extent()).clamp(1e-3, 0.05), mid: 0.0 };
        // a spring between two points turns round when its ends pass each other: stay on one side
        let slides = self.hinge.iter().filter(|h| !**h).count().max(1) as f64;
        for l in point_tendons(&pr.p.model) {
            if l > 1e-9 { small.a = small.a.min(l / (4.0 * slides)) } else { small.mid = 1.5 }
        }
        let size = Grid::count(&self.hinge);
        let zero = vec![0.0; n];
        let ub = pr.ub.clone();
        let base = pr.forces(&zero, &zero, &ub);
        // a torsion spring grows with every turn: its slope over one turn, apart from the periodic rest
        let slope: Vec<Vec<f64>> = (0..n).map(|j| {
            if !self.hinge[j] {
                return vec![0.0; n];
            }
            let mut q = zero.clone();
            q[j] = 2.0 * PI;
            pr.forces(&q, &zero, &ub).iter().zip(&base).map(|(a, b)| (a - b) / (2.0 * PI)).collect()
        }).collect();
        let mut fs = vec![vec![0.0; size]; n];
        let mut fd = vec![vec![0.0; size]; n * n];
        let mut fb = vec![vec![0.0; size]; n * nu];
        for i in 0..size {
            let (mut q, mut r) = (vec![0.0; n], i);
            for j in (0..n).rev() {
                q[j] = small.at(j, r % small.nodes(j));
                r /= small.nodes(j);
            }
            let f0 = pr.forces(&q, &zero, &ub);
            for k in 0..n {
                fs[k][i] = f0[k] - (0..n).map(|j| slope[j][k] * q[j]).sum::<f64>();
            }
            for j in 0..n {
                let mut v = zero.clone();
                v[j] = 1.0;
                for (k, x) in pr.forces(&q, &v, &ub).iter().enumerate() {
                    fd[k * n + j][i] = f0[k] - x;
                }
            }
            for j in 0..nu {
                let mut u = ub.clone();
                u[j] += pr.du[j];
                for (k, x) in pr.forces(&q, &zero, &u).iter().enumerate() {
                    let b = (x - f0[k]) / pr.du[j];
                    fb[k * nu + j][i] = b;
                    fs[k][i] -= b * ub[j];
                }
            }
        }
        let peak = |v: &[f64]| v.iter().fold(0.0f64, |a, b| a.max(b.abs()));
        let big = |v: &[Vec<f64>]| v.iter().map(|v| peak(v)).fold(0.0, f64::max).max(1e-300);
        let (sd, sb) = (big(&fd), big(&fb));
        for k in 0..n {
            let ss = peak(&fs[k]).max((0..n).map(|j| slope[j][k].abs()).fold(0.0, f64::max)).max(1e-300);
            let mut e = small.expr(std::mem::take(&mut fs[k]), ss);
            for j in 0..n {
                if slope[j][k].abs() > 1e-10 * ss {
                    let mut pow = vec![0; n];
                    pow[j] = 1;
                    e.push(Term { c: slope[j][k], pow, k: vec![0; n], sin: false });
                }
            }
            // on the left side of the equation
            self.s[k] = combine(&[(-1.0, &e)], 0.0);
            for j in 0..n {
                self.d[k][j] = small.expr(std::mem::take(&mut fd[k * n + j]), sd);
            }
            for j in 0..nu {
                self.b[k][j] = small.expr(std::mem::take(&mut fb[k * nu + j]), sb);
            }
        }
        // do the formulas hold a little further away, and with everything moving?
        let mut r = Rand(7);
        let (mut worst, mut scale) = (0.0f64, 1e-300f64);
        for _ in 0..60 {
            let q: Vec<f64> = self.hinge.iter().map(|h| r.next() * if *h { PI } else { 3.0 * small.a }).collect();
            let v: Vec<f64> = (0..n).map(|_| 2.0 * r.next()).collect();
            let u: Vec<f64> = (0..nu).map(|i| ub[i] + pr.du[i] * (0.5 + 0.5 * r.next())).collect();
            let want = pr.forces(&q, &v, &u);
            for (k, w) in want.iter().enumerate() {
                let f = self.input_force(k, &q, &u) - self.passive(k, &q, &v);
                worst = worst.max((f - w).abs());
                scale = scale.max(w.abs());
            }
        }
        if worst > 1e-7 * scale && worst > 1e-12 {
            self.forces_ok = false;
            self.s = vec![vec![]; n];
            self.d = vec![vec![vec![]; n]; n];
            self.b = vec![vec![vec![]; nu]; n];
        }
    }

    fn input_force(&self, i: usize, q: &[f64], u: &[f64]) -> f64 {
        self.b[i].iter().zip(u).map(|(b, u)| eval(b, q) * u).sum()
    }
    fn passive(&self, i: usize, q: &[f64], v: &[f64]) -> f64 {
        eval(&self.s[i], q) + self.d[i].iter().zip(v).map(|(d, v)| eval(d, q) * v).sum::<f64>()
    }

    pub fn inertia(&self, q: &[f64]) -> Mat {
        let n = self.joints.len();
        Mat::from_fn(n, n, |i, j| eval(&self.m[i][j], q))
    }
    /// h(q, q̇): the centrifugal and Coriolis terms.
    pub fn velocity_terms(&self, q: &[f64], v: &[f64]) -> Vec<f64> {
        self.h.iter().map(|h| h.iter().map(|((j, k), e)| eval(e, q) * v[*j] * v[*k]).sum()).collect()
    }
    pub fn gravity(&self, q: &[f64]) -> Vec<f64> {
        self.g.iter().map(|e| eval(e, q)).collect()
    }
    /// q̈ from the equations (without Coulomb friction).
    pub fn acceleration(&self, q: &[f64], v: &[f64], u: &[f64]) -> Vec<f64> {
        let (h, g) = (self.velocity_terms(q, v), self.gravity(q));
        let r: Vec<f64> = (0..self.joints.len()).map(|i| self.input_force(i, q, u) - self.passive(i, q, v) - h[i] - g[i]).collect();
        let x = self.inertia(q).lu().solve(&nalgebra::DVector::from_vec(r));
        x.map(|x| x.iter().copied().collect()).unwrap_or_default()
    }

    /// The largest difference of M(q) and h + g from MuJoCo at random states.
    fn check(&self, pr: &mut Probe) -> f64 {
        let n = self.joints.len();
        let mut r = Rand(3);
        let (mut em, mut sm, mut eb, mut sb) = (0.0f64, 1e-300f64, 0.0f64, 1e-300f64);
        for _ in 0..60 {
            let q: Vec<f64> = self.hinge.iter().map(|h| r.next() * if *h { PI } else { 2.0 }).collect();
            let v: Vec<f64> = (0..n).map(|_| 3.0 * r.next()).collect();
            let (m, b) = pr.inertia(&q, &v);
            let mine = self.inertia(&q);
            for i in 0..n {
                for j in 0..n {
                    em = em.max((mine[(i, j)] - m[i * n + j]).abs());
                    sm = sm.max(m[i * n + j].abs());
                }
            }
            let (h, g) = (self.velocity_terms(&q, &v), self.gravity(&q));
            for i in 0..n {
                eb = eb.max((h[i] + g[i] - b[i]).abs());
                sb = sb.max(b[i].abs()).max(m[i * n + i]);
            }
        }
        (em / sm).max(eb / sb)
    }

    /// Joint and input symbols: their own names, or q₁, q₂ … and u₁, u₂ … when `short`.
    pub fn names(&self, short: bool) -> Names {
        let own = |v: &[String], l: &str| -> Vec<String> {
            v.iter().enumerate().map(|(i, s)| if short { format!("{l}_{{{}}}", i + 1) } else { tex::symbol(s) }).collect()
        };
        let mut u = own(&self.inputs, "u");
        for (u, l) in u.iter_mut().zip(&self.lag) {
            if *l != InputLag::None {
                *u = format!("a_{{{u}}}");
            }
        }
        Names { q: own(&self.joints, "q"), u }
    }

    /// Joints that are called by a word make long equations: q₁, q₂ … are then easier to read.
    pub fn long_names(&self) -> bool {
        self.joints.iter().any(|s| tex::symbol(s).contains("\\mathrm"))
    }

    /// How many terms the equations have.
    pub fn terms(&self) -> usize {
        let count = |v: &[Expr]| v.iter().map(|e| e.len()).sum::<usize>();
        self.m.iter().map(|r| count(r)).sum::<usize>() + count(&self.g) + count(&self.s)
            + self.d.iter().chain(&self.b).map(|r| count(r)).sum::<usize>()
            + self.h.iter().flat_map(|h| h.values()).map(|e| e.len()).sum::<usize>()
    }

    /// `(…) factor` or its terms: how an expression times a symbol is written.
    fn times(e: &Expr, names: &Names, factor: &str, sign: f64) -> Vec<(bool, String)> {
        let t = shown(e, names);
        if t.len() <= 1 {
            return t.iter().map(|t| {
                let f = [t.tex.as_str(), factor].iter().filter(|s| !s.is_empty()).copied().collect::<Vec<_>>().join("\\,");
                tex_term(sign * t.c, &f)
            }).collect();
        }
        // the sign of the first term goes before the bracket
        let neg = t[0].c * sign < 0.0;
        let f = if t[0].c < 0.0 { -1.0 } else { 1.0 };
        let inner = join_tex(&t.iter().map(|t| tex_term(f * t.c, &t.tex)).collect::<Vec<_>>());
        vec![(neg, format!("\\left({inner}\\right){factor}"))]
    }

    /// One equation of motion for each joint, in LaTeX (an `aligned` block when it is long).
    pub fn equations_tex(&self, short: bool) -> Vec<String> {
        let names = self.names(short);
        let n = self.joints.len();
        (0..n).map(|i| {
            let mut left = vec![];
            for j in 0..n {
                left.extend(Self::times(&self.m[i][j], &names, &dot(&names.q[j], 2), 1.0));
            }
            for ((j, k), e) in &self.h[i] {
                let v = if j == k { format!("{{{}}}^{{2}}", dot(&names.q[*j], 1)) } else { format!("{}\\,{}", dot(&names.q[*j], 1), dot(&names.q[*k], 1)) };
                left.extend(Self::times(e, &names, &v, 1.0));
            }
            for j in 0..n {
                left.extend(Self::times(&self.d[i][j], &names, &dot(&names.q[j], 1), 1.0));
            }
            // springs and gravity together: a spring's preload may just carry the weight
            let mut rest = combine(&[(1.0, &self.s[i]), (1.0, &self.g[i])], 0.0);
            // (what is left of two equal and opposite terms is rounding and the 1e-7 kg helper bodies)
            rest.retain(|t| !self.g[i].iter().any(|g| (&g.pow, &g.k, g.sin) == (&t.pow, &t.k, t.sin) && t.c.abs() < 1e-6 * g.c.abs()));
            left.extend(shown(&rest, &names).iter().map(|s| tex_term(s.c, &s.tex)));
            if self.friction[i] > 0.0 {
                left.push(tex_term(self.friction[i], &format!("\\text{{sgn}}\\,{}", dot(&names.q[i], 1))));
            }
            let mut right = vec![];
            for j in 0..self.inputs.len() {
                right.extend(Self::times(&self.b[i][j], &names, &names.u[j], 1.0));
            }
            if !self.forces_ok {
                right.push((false, format!("Q_{{{}}}", i + 1)));
            }
            if self.closed {
                right.push((false, format!("(\\mathbf{{J}}^{{T}}\\lambda)_{{{}}}", i + 1)));
            }
            // lines of about 90 characters as printed
            let width = |s: &str| {
                let mut w = 0;
                let mut cmd = false;
                for c in s.chars() {
                    match c {
                        '\\' => { cmd = true; w += 1 }
                        '{' | '}' | '_' | '^' | ',' => cmd = false,
                        c if cmd && c.is_ascii_alphabetic() => {}
                        _ => { cmd = false; w += 1 }
                    }
                }
                w
            };
            let mut lines: Vec<String> = vec![String::new()];
            let mut w = 0;
            for (k, (neg, t)) in left.iter().enumerate() {
                let tw = width(t) + 3;
                if w > 0 && w + tw > 90 {
                    lines.push("\\quad".into());
                    w = 0;
                }
                w += tw;
                let l = lines.last_mut().unwrap();
                *l += match (k, neg) { (0, true) => "-", (0, false) => "", (_, true) => " - ", (_, false) => " + " };
                *l += t;
            }
            if left.is_empty() {
                lines[0].push('0');
            }
            *lines.last_mut().unwrap() += &format!(" = {}", join_tex(&right));
            if lines.len() == 1 {
                lines.remove(0)
            } else {
                format!("\\begin{{aligned}} {} \\end{{aligned}}", lines.iter().map(|l| format!("& {l}")).collect::<Vec<_>>().join(" \\\\ "))
            }
        }).collect()
    }

    /// The matrices in LaTeX: (what it is, the equation).
    pub fn matrices_tex(&self, short: bool) -> Vec<(&'static str, String)> {
        let names = self.names(short);
        let n = self.joints.len();
        let mat = |v: &[Vec<Expr>]| format!("\\begin{{bmatrix}}{}\\end{{bmatrix}}", v.iter()
            .map(|r| r.iter().map(|e| expr_tex(e, &names)).collect::<Vec<_>>().join(" & ")).collect::<Vec<_>>().join(" \\\\ "));
        let any = |v: &[Vec<Expr>]| v.iter().flatten().any(|e| !e.is_empty());
        let mut out = vec![("Inertia matrix", format!("\\mathbf{{M}}(q) = {}", mat(&self.m)))];
        if self.h.iter().any(|h| !h.is_empty()) {
            let rows: Vec<String> = (0..n).map(|i| join_tex(&self.h[i].iter().flat_map(|((j, k), e)| {
                let v = if j == k { format!("{{{}}}^{{2}}", dot(&names.q[*j], 1)) } else { format!("{}\\,{}", dot(&names.q[*j], 1), dot(&names.q[*k], 1)) };
                Self::times(e, &names, &v, 1.0)
            }).collect::<Vec<_>>())).collect();
            out.push(("Centrifugal and Coriolis terms", format!("\\mathbf{{h}}(q,\\dot{{q}}) = {}", tex::column(&rows))));
        }
        if any(&self.d) {
            out.push(("Damping", format!("\\mathbf{{D}} = {}", mat(&self.d))));
        }
        for (what, sym, v) in [("Springs", "s", &self.s), ("Gravity", "g", &self.g)] {
            if v.iter().any(|e| !e.is_empty()) {
                out.push((what, format!("\\mathbf{{{sym}}}(q) = {}", tex::column(&v.iter().map(|e| expr_tex(e, &names)).collect::<Vec<_>>()))));
            }
        }
        if any(&self.b) {
            out.push(("Inputs", format!("\\mathbf{{B}} = {}", mat(&self.b))));
        }
        out
    }

    /// The general form with the parts this model has.
    pub fn form_tex(&self) -> String {
        let any = |v: &[Vec<Expr>]| v.iter().flatten().any(|e| !e.is_empty());
        let mut s = String::from("\\mathbf{M}(q)\\,\\ddot{q}");
        if self.h.iter().any(|h| !h.is_empty()) { s += " + \\mathbf{h}(q,\\dot{q})"; }
        if any(&self.d) { s += " + \\mathbf{D}\\,\\dot{q}"; }
        if self.s.iter().any(|e| !e.is_empty()) { s += " + \\mathbf{s}(q)"; }
        if self.g.iter().any(|e| !e.is_empty()) { s += " + \\mathbf{g}(q)"; }
        if self.friction.iter().any(|f| *f > 0.0) { s += " + \\mathbf{f}\\,\\text{sgn}\\,\\dot{q}"; }
        s += " = ";
        let mut r = vec![];
        if any(&self.b) { r.push(if self.lag.iter().any(|l| *l != InputLag::None) { "\\mathbf{B}\\,a" } else { "\\mathbf{B}\\,u" }); }
        if !self.forces_ok { r.push("\\mathbf{Q}"); }
        if self.closed { r.push("\\mathbf{J}^{T}\\lambda"); }
        s + &if r.is_empty() { "0".to_string() } else { r.join(" + ") }
    }

    /// Everything as one LaTeX text.
    pub fn latex(&self, short: bool) -> String {
        let mut s = String::from("% Equations of motion read from MuJoCo by KinetusLab\n");
        for e in self.equations_tex(short) {
            s += &format!("\\[ {e} \\]\n");
        }
        s += "% Matrix form\n";
        s += &format!("\\[ {} \\]\n", self.form_tex());
        for (_, e) in self.matrices_tex(short) {
            s += &format!("\\[ {e} \\]\n");
        }
        s
    }

    /// The equations as Julia functions M(q), h(q, v), … and qdd(q, v, u).
    pub fn julia(&self, model: &str) -> String {
        let names = self.names(true);
        let list = |v: &[String]| v.join(", ");
        // each entry in brackets, since `[a - b c]` would be read as two entries; `[a; b;;]` is a matrix of
        // one column, `[a; b]` would be a vector
        let mat = |v: &[Vec<Expr>]| {
            let one = v.iter().all(|r| r.len() == 1);
            let rows: Vec<String> = v.iter().map(|r| r.iter().map(|e| format!("({})", expr_julia(e, &names))).collect::<Vec<_>>().join("  ")).collect();
            rows.join(if one { ";\n        " } else { "\n        " }) + if one { ";;" } else { "" }
        };
        let col = |v: &[Expr]| v.iter().map(|e| expr_julia(e, &names)).collect::<Vec<_>>().join(",\n        ");
        let h: Vec<String> = self.h.iter().map(|h| {
            let t: Vec<String> = h.iter().map(|((j, k), e)| format!("({})*v[{}]*v[{}]", expr_julia(e, &names), j + 1, k + 1)).collect();
            if t.is_empty() { "0.0".into() } else { t.join(" + ") }
        }).collect();
        let nu = self.inputs.len();
        let mut s = format!("# Equations of motion of {}, read from MuJoCo by KinetusLab\n", model.replace(['\r', '\n'], " "));
        s += &format!("# q = [{}]   (rad, m), v = dq/dt\n", list(&self.joints));
        if nu > 0 {
            s += &format!("# u = [{}]\n", list(&self.inputs));
        }
        s += "using LinearAlgebra\n\n";
        s += &format!("M(q) = [{}]                 # inertia matrix\n", mat(&self.m));
        s += &format!("h(q, v) = [{}]              # centrifugal and Coriolis terms\n", h.join(",\n        "));
        s += &format!("g(q) = [{}]                 # gravity\n", col(&self.g));
        s += &format!("s(q) = [{}]                 # springs\n", col(&self.s));
        s += &format!("D(q) = [{}]                 # damping\n", mat(&self.d));
        s += &format!("f = [{}]                    # Coulomb friction\n", self.friction.iter().map(|f| julia_num(*f)).collect::<Vec<_>>().join(", "));
        if nu > 0 {
            s += &format!("B(q) = [{}]                 # inputs\n", mat(&self.b));
            s += "\n# joint accelerations\nqdd(q, v, u) = M(q) \\ (B(q)*u - h(q, v) - D(q)*v - s(q) - g(q) - f .* sign.(v))\n";
        } else {
            s += "\n# joint accelerations\nqdd(q, v) = M(q) \\ (-h(q, v) - D(q)*v - s(q) - g(q) - f .* sign.(v))\n";
        }
        for (i, l) in self.lag.iter().enumerate() {
            match l {
                InputLag::Filter(t) => s += &format!("# u[{}] is the activation a: {}*da/dt = {} - a\n", i + 1, julia_num(*t), self.inputs[i]),
                InputLag::Integrator => s += &format!("# u[{}] is the activation a: da/dt = {}\n", i + 1, self.inputs[i]),
                _ => {}
            }
        }
        if !self.forces_ok {
            s += "# The forces of the springs, dampers and actuators have no simple formula in this model: they are NOT in these equations.\n";
        }
        if self.closed {
            s += "# The mechanism has a closed loop: its constraint forces are NOT in these equations.\n";
        }
        s
    }
}

fn lags(m: &Model) -> Vec<InputLag> {
    use ffi::mjtDyn_::*;
    let nu = m.nu();
    let t = raw_i(m.raw().actuator_dyntype, nu);
    let per = if nu > 0 { ffi_dynprm() } else { 1 };
    let prm = raw_f(m.raw().actuator_dynprm, per * nu);
    (0..nu).map(|i| match t[i] {
        x if x == mjDYN_NONE => InputLag::None,
        x if x == mjDYN_FILTER || x == mjDYN_FILTEREXACT => InputLag::Filter(prm[per * i]),
        x if x == mjDYN_INTEGRATOR => InputLag::Integrator,
        _ => InputLag::Other,
    }).collect()
}

/// mjNDYN
const fn ffi_dynprm() -> usize {
    10
}

/// Can two parts of the model touch?
fn can_touch(m: &Model) -> bool {
    let r = m.raw();
    if r.opt.disableflags & ffi::mjtDisableBit_::mjDSBL_CONTACT != 0 {
        return false; // Contacts are off in the model's settings
    }
    let ng = m.ngeom().min(400);
    let (ct, ca) = (raw_i(r.geom_contype, m.ngeom()), raw_i(r.geom_conaffinity, m.ngeom()));
    let parent = raw_i(r.body_parentid, m.nbody());
    let weld = m.body_weldid();
    (0..ng).any(|i| (i + 1..ng).any(|j| {
        let (a, b) = (weld[m.geom_bodyid()[i] as usize], weld[m.geom_bodyid()[j] as usize]);
        // MuJoCo leaves out a part and its parent (unless the parent is the world)
        let near = |a: i32, b: i32| b != 0 && weld[parent[a as usize] as usize] == b;
        a != b && !near(a, b) && !near(b, a) && (ct[i] & ca[j] != 0 || ct[j] & ca[i] != 0)
    }))
}

// =====================================================================================
// Free-body diagram
// =====================================================================================

type V3 = [f64; 3];

fn add(a: V3, b: V3) -> V3 {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}
fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}
fn mul(a: V3, k: f64) -> V3 {
    a.map(|x| x * k)
}
fn dotp(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
pub fn norm(a: V3) -> f64 {
    dotp(a, a).sqrt()
}

/// The state of a model at one moment of a run.
#[derive(Clone, Debug, Default)]
pub struct Moment {
    pub t: f64,
    pub q: Vec<f64>,
    pub v: Vec<f64>,
    pub act: Vec<f64>,
    pub u: Vec<f64>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoadKind {
    Weight,
    /// what the joint (or the bolts) must carry
    Reaction,
    /// a motor, a force input
    Input,
    Spring,
    Damper,
    Friction,
    /// a joint at its end stop
    Limit,
    Contact,
    /// a pin that closes a loop, a weld
    Pin,
    Other,
}

/// One force and one moment on a part, along the world's axes.
#[derive(Clone, Debug)]
pub struct Load {
    pub kind: LoadKind,
    /// LaTeX symbols of the force and of the moment
    pub f_sym: String,
    pub m_sym: String,
    /// what it is, in words
    pub what: String,
    /// the point it acts on
    pub at: V3,
    pub force: V3,
    /// the moment (a couple) beside the force
    pub moment: V3,
    /// it acts in a hinge: a moment and never a force
    pub turns: bool,
}

impl Load {
    /// Springs and dampers belong in the diagram also when they give little or nothing.
    pub fn always(&self) -> bool {
        matches!(self.kind, LoadKind::Spring | LoadKind::Damper)
    }
    /// Why a spring or damper gives nothing at this moment, beside the largest load `big` of the run.
    pub fn idle(&self, big: f64) -> Option<&'static str> {
        if !self.always() || !nothing(norm(if self.turns { self.moment } else { self.force }), big) {
            return None;
        }
        Some(match (self.kind, self.turns) {
            (LoadKind::Damper, _) => "no speed",
            (_, true) => "at rest angle",
            _ => "at rest length",
        })
    }
}

/// Too small beside `big` to be anything but 0.
fn nothing(size: f64, big: f64) -> bool {
    size <= 1e-6 * big
}

/// How long the arrow of a force of `size` is, as a share of the arrow of the largest one, `big`; at least
/// `least`, so that it can be seen. None: too small to draw. A spring or a damper (`always`) is never left
/// out: one of 0 gets the length 0 (a label without an arrow).
pub fn arrow_share(size: f64, big: f64, always: bool, least: f64) -> Option<f64> {
    let x = size / big.max(1e-12);
    match always {
        true if nothing(size, big) => Some(0.0),
        true => Some(x.max(least)),
        false => (x >= 0.02).then_some(x.max(least)),
    }
}

/// A part of the mechanism (a body with all that is fixed to it), cut free.
#[derive(Clone, Debug)]
pub struct FreeBody {
    /// the part's first body
    pub body: usize,
    pub name: String,
    pub mass: f64,
    /// its centre of mass G
    pub com: V3,
    /// acceleration of G
    pub acc: V3,
    pub omega: V3,
    pub alpha: V3,
    pub loads: Vec<Load>,
    /// Σ F
    pub sum_f: V3,
    /// Σ M about G
    pub sum_m: V3,
    /// the rate of change of the angular momentum about G: I α + ω × I ω
    pub dh: V3,
}

impl FreeBody {
    /// m a
    pub fn ma(&self) -> V3 {
        mul(self.acc, self.mass)
    }
    /// The largest force of the diagram.
    pub fn max_force(&self) -> f64 {
        self.loads.iter().map(|l| norm(l.force)).fold(norm(self.ma()), f64::max)
    }
    pub fn max_moment(&self) -> f64 {
        self.loads.iter().map(|l| norm(l.moment)).fold(norm(self.dh), f64::max)
    }
    /// |Σ F − m a| and |Σ M − (I α + ω × I ω)|
    pub fn errors(&self) -> (f64, f64) {
        (norm(sub(self.sum_f, self.ma())), norm(sub(self.sum_m, self.dh)))
    }
}

/// The moving parts of the model: (first body, name).
pub fn parts(m: &Model) -> Vec<(usize, String)> {
    let mass = raw_f(m.raw().body_mass, m.nbody());
    let part = |b: usize| (b..m.nbody()).filter(|&c| m.body_weldid()[c] as usize == b).map(|c| mass[c]).sum::<f64>();
    // (two joints in a row have an empty body of 1e-7 kg between them: not a part to look at)
    let least = 1e-6 * mass[1..].iter().sum::<f64>();
    (1..m.nbody()).filter(|&b| m.body_weldid()[b] as usize == b && part(b) >= least)
        .map(|b| (b, body_name(m, b))).collect()
}

fn body_name(m: &Model, b: usize) -> String {
    if b == 0 {
        return "the ground".into();
    }
    let own = |b: usize| m.name(ffi::mjtObj_::mjOBJ_BODY, b).unwrap_or_else(|| format!("body {b}"));
    let name = own(b);
    if !name.starts_with("b_") {
        return name;
    }
    // in a KinetusLab diagram the joint "Pivot" moves an empty body "b_Pivot" with the Solids on it: the
    // part is known by its heaviest Solid
    let mass = raw_f(m.raw().body_mass, m.nbody());
    (b + 1..m.nbody()).filter(|&c| m.body_weldid()[c] as usize == b).max_by(|&x, &y| mass[x].total_cmp(&mass[y]).then(y.cmp(&x)))
        .map_or_else(|| name.trim_start_matches("b_").to_string(), own)
}

/// A force that reaches a body at a point and not through its joint: a spring between two points, a
/// motor at a point …
struct Extra {
    body: usize,
    /// MuJoCo counts it as an external force (`cfrc_ext`: all that a spatial tendon does); a motor at a
    /// site and gravity compensation are not there, so they are still in the joint's force
    external: bool,
    load: Load,
}

/// The model at one moment, with the force in every joint.
pub struct Mechanics {
    d: Data,
}

impl Mechanics {
    pub fn new(p: &Plant) -> Mechanics {
        Mechanics { d: Data::new(&p.model.accurate_copy()) }
    }

    pub fn set(&mut self, x: &Moment) {
        self.d.set_time(x.t);
        self.d.qpos().copy_from_slice(&x.q);
        self.d.qvel().copy_from_slice(&x.v);
        self.d.act().copy_from_slice(&x.act);
        self.d.ctrl().copy_from_slice(&x.u);
        self.d.forward();
        unsafe { ffi::mj_rnePostConstraint(self.d.model.ptr(), self.d.ptr()) };
    }

    fn v3(&mut self, f: impl Fn(&ffi::mjData) -> *mut f64, i: usize) -> V3 {
        unsafe {
            let p = f(&*self.d.ptr()).add(3 * i);
            [*p, *p.add(1), *p.add(2)]
        }
    }
    fn m9(&mut self, f: impl Fn(&ffi::mjData) -> *mut f64, i: usize) -> [f64; 9] {
        unsafe {
            let p = f(&*self.d.ptr()).add(9 * i);
            std::array::from_fn(|k| *p.add(k))
        }
    }

    /// A force and moment that MuJoCo keeps about the centre of the body's tree, as force and moment
    /// about the world's origin.
    fn wrench(&mut self, f: impl Fn(&ffi::mjData) -> *mut f64, b: usize) -> (V3, V3) {
        let root = self.d.model.body_rootid()[b] as usize;
        let c = self.v3(|d| d.subtree_com, root);
        let (m, fo) = (self.v3(&f, 2 * b), self.v3(&f, 2 * b + 1));
        (fo, add(m, cross(c, fo)))
    }

    /// What makes tendon `t` longer (+) or shorter (−): (kind, symbol, what, force).
    fn tendon_forces(&mut self, t: usize) -> Vec<(LoadKind, String, String, f64)> {
        let m = self.d.model.clone();
        let r = m.raw();
        let nt = r.ntendon as usize;
        let get = |p: *const f64, i: usize| unsafe { *p.add(i) };
        let (k, c) = (get(r.tendon_stiffness, t), get(r.tendon_damping, t));
        let (len, vel) = unsafe { (*(*self.d.ptr()).ten_length.add(t), *(*self.d.ptr()).ten_velocity.add(t)) };
        let name = m.name(ffi::mjtObj_::mjOBJ_TENDON, t).unwrap_or_else(|| format!("tendon {t}"));
        // ("spring s1" for a tendon s1, but not "spring spring_1")
        let called = |word: &str| if name.to_lowercase().contains(word) { name.clone() } else { format!("{word} {name}") };
        let mut out = vec![];
        let (lo, hi) = (get(r.tendon_lengthspring, 2 * t), get(r.tendon_lengthspring, 2 * t + 1));
        if k != 0.0 {
            let x = if len > hi { hi - len } else if len < lo { lo - len } else { 0.0 };
            out.push((LoadKind::Spring, "k".into(), called("spring"), k * x));
        }
        if c != 0.0 {
            out.push((LoadKind::Damper, "c".into(), if k != 0.0 { format!("damping of {name}") } else { called("damper") }, -c * vel));
        }
        let force = self.d.actuator_force().to_vec();
        for a in 0..m.nu() {
            if m.actuator_trntype()[a] == ffi::mjtTrn_::mjTRN_TENDON && m.actuator_trnid()[2 * a] as usize == t {
                let n = m.name(ffi::mjtObj_::mjOBJ_ACTUATOR, a).unwrap_or_else(|| format!("actuator {a}"));
                out.push((LoadKind::Input, tex::symbol(&n), n, force[a] * m.actuator_gear()[6 * a]));
            }
        }
        let range = raw_f(r.tendon_range, 2 * nt);
        for (ty, id, f) in self.rows() {
            if id == t && ty == ffi::mjtConstraint_::mjCNSTR_FRICTION_TENDON {
                out.push((LoadKind::Friction, "f".into(), format!("friction in {name}"), f));
            } else if id == t && ty == ffi::mjtConstraint_::mjCNSTR_LIMIT_TENDON {
                let low = len < (range[2 * t] + range[2 * t + 1]) / 2.0;
                out.push((LoadKind::Limit, "lim".into(), format!("end stop of {name}"), if low { f } else { -f }));
            }
        }
        out
    }

    /// Springs, dampers and motors that act between points of two bodies.
    fn extras(&mut self) -> Vec<Extra> {
        let m = self.d.model.clone();
        let r = m.raw();
        let mut out: Vec<Extra> = vec![];
        let (nt, nu) = (r.ntendon as usize, m.nu());
        let (adr, num) = (raw_i(r.tendon_adr, nt), raw_i(r.tendon_num, nt));
        let (wt, wo) = (raw_i(r.wrap_type, r.nwrap as usize), raw_i(r.wrap_objid, r.nwrap as usize));
        let site_body = raw_i(r.site_bodyid, r.nsite as usize);
        let force = self.d.actuator_force().to_vec();
        for t in 0..nt {
            let wraps = adr[t] as usize..(adr[t] + num[t]) as usize;
            if wraps.is_empty() || wraps.clone().any(|w| wt[w] != ffi::mjtWrap_::mjWRAP_SITE) {
                continue; // joints tied by a fixed tendon (see joint_loads), or a cable round a pulley
            }
            let pulls = self.tendon_forces(t);
            let pts: Vec<(usize, V3)> = wraps.map(|w| (site_body[wo[w] as usize] as usize, self.v3(|d| d.site_xpos, wo[w] as usize))).collect();
            for w in pts.windows(2) {
                let l = norm(sub(w[1].1, w[0].1));
                if l < 1e-12 {
                    continue;
                }
                let e = mul(sub(w[1].1, w[0].1), 1.0 / l);
                for (kind, sym, what, f) in &pulls {
                    // a positive force makes the tendon longer: it pushes its ends apart
                    for (i, s) in [(0, -1.0), (1, 1.0)] {
                        out.push(Extra { body: w[i].0, external: true, load: Load { kind: *kind, f_sym: format!("F_{{{sym}}}"), m_sym: String::new(), what: what.clone(),
                                                                    at: w[i].1, force: mul(e, s * f), moment: [0.0; 3], turns: false } });
                    }
                }
            }
        }
        for a in 0..nu {
            if m.actuator_trntype()[a] != ffi::mjtTrn_::mjTRN_SITE {
                continue;
            }
            let (s, rs) = (m.actuator_trnid()[2 * a] as usize, m.actuator_trnid()[2 * a + 1]);
            let frame = self.m9(|d| d.site_xmat, if rs >= 0 { rs as usize } else { s });
            let turn = |v: &[f64]| -> V3 { std::array::from_fn(|i| (0..3).map(|j| frame[3 * i + j] * v[j]).sum::<f64>() * force[a]) };
            let g = &m.actuator_gear()[6 * a..6 * a + 6];
            let n = m.name(ffi::mjtObj_::mjOBJ_ACTUATOR, a).unwrap_or_else(|| format!("actuator {a}"));
            let sym = tex::symbol(&n);
            let load = Load { kind: LoadKind::Input, f_sym: format!("F_{{{sym}}}"), m_sym: format!("\\tau_{{{sym}}}"), what: n,
                              at: self.v3(|d| d.site_xpos, s), force: turn(&g[..3]), moment: turn(&g[3..]), turns: false };
            if rs >= 0 {
                let back = Load { at: self.v3(|d| d.site_xpos, rs as usize), force: mul(load.force, -1.0), moment: mul(load.moment, -1.0), ..load.clone() };
                out.push(Extra { body: site_body[rs as usize] as usize, external: false, load: back });
            }
            out.push(Extra { body: site_body[s] as usize, external: false, load });
        }
        // gravity compensation holds a body up at its centre of mass
        let gc = raw_f(r.body_gravcomp, m.nbody());
        for b in (1..m.nbody()).filter(|&b| gc[b] != 0.0) {
            let w = mul(self.gravity(), -gc[b] * raw_f(r.body_mass, m.nbody())[b]);
            out.push(Extra { body: b, external: false, load: Load { kind: LoadKind::Other, f_sym: "F_{gc}".into(), m_sym: String::new(),
                                                   what: "gravity compensation".into(), at: self.v3(|d| d.xipos, b), force: w, moment: [0.0; 3], turns: false } });
        }
        out
    }

    fn gravity(&self) -> V3 {
        let o = &self.d.model.raw().opt;
        if o.disableflags & ffi::mjtDisableBit_::mjDSBL_GRAVITY != 0 { [0.0; 3] } else { o.gravity }
    }

    /// The constraint rows: (type, id, force).
    fn rows(&mut self) -> Vec<(i32, usize, f64)> {
        unsafe {
            let d = &*self.d.ptr();
            (0..d.nefc as usize).map(|i| (*d.efc_type.add(i), *d.efc_id.add(i) as usize, *d.efc_force.add(i))).collect()
        }
    }

    /// Contacts and the pins of loops: the loads on every body, and the bodies on the other side.
    fn touching(&mut self) -> Vec<(usize, usize, Load)> {
        let m = self.d.model.clone();
        let r = m.raw();
        let mut out = vec![];
        let ncon = unsafe { (*self.d.ptr()).ncon } as usize;
        for i in 0..ncon {
            let c = unsafe { *(*self.d.ptr()).contact.add(i) };
            if c.efc_address < 0 || c.geom[0] < 0 || c.geom[1] < 0 {
                continue;
            }
            let mut l = [0.0; 6];
            unsafe { ffi::mj_contactForce(m.ptr(), self.d.ptr(), i as i32, l.as_mut_ptr()) };
            // the rows of the contact's frame are its axes in the world
            let world = |v: &[f64]| -> V3 { std::array::from_fn(|k| (0..3).map(|j| c.frame[3 * j + k] * v[j]).sum()) };
            let (f, t) = (world(&l[..3]), world(&l[3..]));
            let (a, b) = (m.geom_bodyid()[c.geom[0] as usize] as usize, m.geom_bodyid()[c.geom[1] as usize] as usize);
            for (on, from, s) in [(b, a, 1.0), (a, b, -1.0)] {
                out.push((on, from, Load { kind: LoadKind::Contact, f_sym: "N".into(), m_sym: "M_{N}".into(), what: String::new(),
                                           at: c.pos, force: mul(f, s), moment: mul(t, s), turns: false }));
            }
        }
        let rows = self.rows();
        let neq = r.neq as usize;
        let (ty, o1, o2, ot) = (raw_i(r.eq_type, neq), raw_i(r.eq_obj1id, neq), raw_i(r.eq_obj2id, neq), raw_i(r.eq_objtype, neq));
        for e in 0..neq {
            let weld = ty[e] == ffi::mjtEq_::mjEQ_WELD;
            if !weld && ty[e] != ffi::mjtEq_::mjEQ_CONNECT {
                continue;
            }
            let f: Vec<f64> = rows.iter().filter(|(t, id, _)| *t == ffi::mjtConstraint_::mjCNSTR_EQUALITY && *id == e).map(|r| r.2).collect();
            if f.len() < 3 {
                continue;
            }
            let f = [f[0], f[1], f[2]];
            let name = m.name(ffi::mjtObj_::mjOBJ_EQUALITY, e).unwrap_or_else(|| format!("pin {e}"));
            let data: Vec<f64> = (0..6).map(|k| unsafe { *r.eq_data.add(ffi_neqdata() * e + k) }).collect();
            let mut side = |id: i32, first: bool| -> (usize, V3) {
                if ot[e] == ffi::mjtObj_::mjOBJ_SITE {
                    let b = unsafe { *r.site_bodyid.add(id as usize) } as usize;
                    (b, self.v3(|d| d.site_xpos, id as usize))
                } else {
                    let id = id.max(0) as usize;
                    // a connect keeps the point in body 1 first, a weld the one in body 2
                    let a = if first != weld { &data[..3] } else { &data[3..] };
                    let (x, p) = (self.m9(|d| d.xmat, id), self.v3(|d| d.xpos, id));
                    (id, std::array::from_fn(|i| p[i] + (0..3).map(|j| x[3 * i + j] * a[j]).sum::<f64>()))
                }
            };
            let (a, b) = (side(o1[e], true), side(o2[e], false));
            for (on, from, s) in [(a, b, 1.0), (b, a, -1.0)] {
                out.push((on.0, from.0, Load { kind: LoadKind::Pin, f_sym: format!("R_{{{}}}", tex::symbol(&name)), m_sym: String::new(),
                                               what: format!("pin {name}"), at: on.1, force: mul(f, s), moment: [0.0; 3], turns: false }));
            }
        }
        out
    }

    /// Where joint `j` acts on its part now. A hinge or a ball: its pin. A slide: the pin that comes after it on the
    /// same part, as the guide holds that pin, or else the joint's point on the part. (MuJoCo's `xanchor` is taken
    /// before the joint moves: for a slide it stays where the part started.)
    fn joint_point(&mut self, j: usize) -> V3 {
        let m = self.d.model.clone();
        let b = m.jnt_bodyid()[j] as usize;
        let pin = (j..m.njnt()).take_while(|&i| m.jnt_bodyid()[i] as usize == b).find(|&i| m.jnt_type()[i] != ffi::mjtJoint_::mjJNT_SLIDE);
        if let Some(i) = pin {
            return self.v3(|d| d.xanchor, i);
        }
        let (x, p, c) = (self.m9(|d| d.xmat, b), self.v3(|d| d.xpos, b), &raw_f(m.raw().jnt_pos, 3 * m.njnt())[3 * j..3 * j + 3]);
        std::array::from_fn(|i| p[i] + (0..3).map(|k| x[3 * i + k] * c[k]).sum::<f64>())
    }

    /// The loads that part `w` gets from its parent: what its joints carry, and the motors, springs,
    /// dampers and friction in them. `extra`: the forces of [`extras`](Self::extras).
    fn joint_loads(&mut self, w: usize, extra: &[Extra]) -> Vec<Load> {
        let m = self.d.model.clone();
        let r = m.raw();
        let parent = raw_i(r.body_parentid, m.nbody());
        // all that the parent must give to this part and to those it carries …
        let (mut f, mut mo) = self.wrench(|d| d.cfrc_int, w);
        // … less what motors at points give them directly
        for x in extra.iter().filter(|x| !x.external) {
            let mut b = x.body;
            while b != 0 && b != w {
                b = parent[b] as usize;
            }
            if b == w {
                f = sub(f, x.load.force);
                mo = sub(mo, add(x.load.moment, cross(x.load.at, x.load.force)));
            }
        }
        let joints: Vec<usize> = (0..m.njnt()).filter(|&j| m.jnt_bodyid()[j] as usize == w).collect();
        let hs = |j: usize| m.jnt_type()[j] == ffi::mjtJoint_::mjJNT_HINGE || m.jnt_type()[j] == ffi::mjtJoint_::mjJNT_SLIDE;
        let jname = |j: usize| m.name(ffi::mjtObj_::mjOBJ_JOINT, j).unwrap_or_else(|| format!("joint{j}"));
        // the reaction acts at the pin, if the part can turn: a pin carries no moment about its axis
        let slide = |j: usize| m.jnt_type()[j] == ffi::mjtJoint_::mjJNT_SLIDE;
        let at = match joints.iter().find(|&&j| !slide(j)).or(joints.first()) { Some(&j) => self.joint_point(j), None => self.v3(|d| d.xpos, w) };
        let rows = self.rows();
        let force = self.d.actuator_force().to_vec();
        let total = (f, mo);
        let scale = norm(f).max(norm(mo)).max(norm(self.gravity()) * raw_f(r.body_subtreemass, m.nbody())[w]).max(1e-9);
        let mut out = vec![];
        for &j in joints.iter().filter(|&&j| hs(j)) {
            let (dof, qadr) = (m.jnt_dofadr()[j] as usize, m.jnt_qposadr()[j] as usize);
            let hinge = m.jnt_type()[j] == ffi::mjtJoint_::mjJNT_HINGE;
            let (axis, anchor, point) = (self.v3(|d| d.xaxis, j), self.v3(|d| d.xanchor, j), self.joint_point(j));
            let (q, v, a) = (self.d.qpos()[qadr], self.d.qvel()[dof], self.d.qacc()[dof]);
            let name = jname(j);
            let sym = tex::symbol(&name);
            // what the joint gives along its axis in all
            let along = if hinge { dotp(axis, sub(total.1, cross(anchor, total.0))) } else { dotp(axis, total.0) };
            let mut list: Vec<(LoadKind, String, String, f64)> = vec![];
            for i in 0..m.nu() {
                let t = m.actuator_trntype()[i];
                if (t == ffi::mjtTrn_::mjTRN_JOINT || t == ffi::mjtTrn_::mjTRN_JOINTINPARENT) && m.actuator_trnid()[2 * i] as usize == j {
                    let n = m.name(ffi::mjtObj_::mjOBJ_ACTUATOR, i).unwrap_or_else(|| format!("actuator {i}"));
                    list.push((LoadKind::Input, tex::symbol(&n), n, force[i] * m.actuator_gear()[6 * i]));
                }
            }
            let k = raw_f(r.jnt_stiffness, m.njnt())[j];
            if k != 0.0 {
                list.push((LoadKind::Spring, "k".into(), format!("spring at {name}"), -k * (q - raw_f(r.qpos_spring, m.nq())[qadr])));
            }
            let c = raw_f(r.dof_damping, m.nv())[dof];
            if c != 0.0 {
                list.push((LoadKind::Damper, "c".into(), format!("damping at {name}"), -c * v));
            }
            for (ty, id, f) in &rows {
                if *id == dof && *ty == ffi::mjtConstraint_::mjCNSTR_FRICTION_DOF {
                    list.push((LoadKind::Friction, "f".into(), format!("friction at {name}"), *f));
                } else if *id == j && *ty == ffi::mjtConstraint_::mjCNSTR_LIMIT_JOINT {
                    let r = raw_f(r.jnt_range, 2 * m.njnt());
                    let low = q < (r[2 * j] + r[2 * j + 1]) / 2.0;
                    list.push((LoadKind::Limit, "lim".into(), format!("end stop of joint {name}"), if low { *f } else { -*f }));
                }
            }
            // tendons that tie joints to each other: a spring between two slides on one rail
            for t in 0..r.ntendon as usize {
                let (adr, num) = unsafe { (*r.tendon_adr.add(t) as usize, *r.tendon_num.add(t) as usize) };
                let share: f64 = (adr..adr + num).filter(|&w| unsafe { *r.wrap_type.add(w) == ffi::mjtWrap_::mjWRAP_JOINT && *r.wrap_objid.add(w) as usize == j })
                    .map(|w| unsafe { *r.wrap_prm.add(w) }).sum();
                if share != 0.0 {
                    list.extend(self.tendon_forces(t).into_iter().map(|(k, s, n, f)| (k, s, n, share * f)));
                }
            }
            // a motor also turns its own rotor (armature): that part does not reach the body
            let rotor = raw_f(r.dof_armature, m.nv())[dof];
            if rotor != 0.0 {
                list.push((LoadKind::Other, "J".into(), format!("taken by the rotor of joint {name}"), -rotor * a));
            }
            let rest = along - list.iter().map(|x| x.3).sum::<f64>();
            if rest.abs() > 1e-6 * scale {
                list.push((LoadKind::Other, sym.clone(), format!("gear or coupling on joint {name}"), rest));
            }
            for (kind, s, what, x) in list {
                let w = mul(axis, x);
                let (force, moment) = if hinge { ([0.0; 3], w) } else { (w, [0.0; 3]) };
                f = sub(f, force);
                mo = sub(mo, add(moment, cross(point, force)));
                out.push(Load { kind, f_sym: format!("F_{{{s}}}"), m_sym: format!("\\tau_{{{s}}}"), what, at: point, force, moment, turns: hinge });
            }
        }
        // a ball or free joint: its motors, spring and damping turn (and push) the part in every direction
        for &j in joints.iter().filter(|&&j| !hs(j)) {
            for (kind, s, what, force, moment) in self.round_loads(j, &jname(j)) {
                f = sub(f, force);
                mo = sub(mo, add(moment, cross(at, force)));
                let turns = m.jnt_type()[j] == ffi::mjtJoint_::mjJNT_BALL;
                out.push(Load { kind, f_sym: format!("F_{{{s}}}"), m_sym: format!("\\tau_{{{s}}}"), what, at, force, moment, turns });
            }
        }
        // what is left: the forces in the bearings, the guides or the bolts
        let couple = sub(mo, cross(at, f));
        if joints.iter().any(|&j| m.jnt_type()[j] == ffi::mjtJoint_::mjJNT_FREE) {
            // a free body has no connection: what is left there is the solver's tolerance, or the drag of the air
            if norm(f) > 1e-6 * scale || norm(couple) > 1e-6 * scale {
                out.push(Load { kind: LoadKind::Other, f_sym: "F_{o}".into(), m_sym: "M_{o}".into(), what: "drag or another force on the free part".into(),
                                at, force: f, moment: couple, turns: false });
            }
        } else {
            let s = match joints.first() { Some(&j) => tex::symbol(&jname(j)), None => tex::symbol(&body_name(&m, w)) };
            let list = joints.iter().map(|&j| jname(j)).collect::<Vec<_>>().join(", ");
            out.insert(0, Load { kind: LoadKind::Reaction, f_sym: format!("R_{{{s}}}"), m_sym: format!("M_{{{s}}}"),
                                 what: if joints.is_empty() { "fixed connection".into() } else { format!("reaction at {list}") },
                                 at, force: f, moment: couple, turns: false });
        }
        out
    }

    /// The motors, spring and damping of the ball or free joint `j`, along the world's axes: (kind, symbol, what,
    /// force on the part's origin, moment). MuJoCo keeps a free joint's force along the world's axes and the
    /// moments of both along the part's.
    fn round_loads(&mut self, j: usize, name: &str) -> Vec<(LoadKind, String, String, V3, V3)> {
        let m = self.d.model.clone();
        let r = m.raw();
        let free = m.jnt_type()[j] == ffi::mjtJoint_::mjJNT_FREE;
        let (b, dof, qadr) = (m.jnt_bodyid()[j] as usize, m.jnt_dofadr()[j] as usize, m.jnt_qposadr()[j] as usize);
        let x = self.m9(|d| d.xmat, b);
        let world = |v: V3| -> V3 { std::array::from_fn(|i| (0..3).map(|k| x[3 * i + k] * v[k]).sum()) };
        let split = |v: &[f64]| -> (V3, V3) {
            if free { ([v[0], v[1], v[2]], world([v[3], v[4], v[5]])) } else { ([0.0; 3], world([v[0], v[1], v[2]])) }
        };
        let mut out = vec![];
        let force = self.d.actuator_force().to_vec();
        for i in 0..m.nu() {
            let t = m.actuator_trntype()[i];
            let parent = t == ffi::mjtTrn_::mjTRN_JOINTINPARENT;
            if !(parent || t == ffi::mjtTrn_::mjTRN_JOINT) || m.actuator_trnid()[2 * i] as usize != j {
                continue;
            }
            let mut g: Vec<f64> = m.actuator_gear()[6 * i..6 * i + 6].iter().map(|g| g * force[i]).collect();
            if parent {
                // the moment is given along the axes before the joint turned
                let (k, qa) = if free { (3, qadr + 3) } else { (0, qadr) };
                let q: [f64; 4] = std::array::from_fn(|n| self.d.qpos()[qa + n]);
                let (back, v) = ([q[0], -q[1], -q[2], -q[3]], [g[k], g[k + 1], g[k + 2]]);
                unsafe { ffi::mju_rotVecQuat(g.as_mut_ptr().add(k), v.as_ptr(), back.as_ptr()) };
            }
            let n = m.name(ffi::mjtObj_::mjOBJ_ACTUATOR, i).unwrap_or_else(|| format!("actuator {i}"));
            let (f, t) = split(&g);
            out.push((LoadKind::Input, tex::symbol(&n), n, f, t));
        }
        let k = raw_f(r.jnt_stiffness, m.njnt())[j];
        if k != 0.0 {
            let (rest, q) = (raw_f(r.qpos_spring, m.nq()), self.d.qpos().to_vec());
            let (mut v, qa) = (vec![], if free { qadr + 3 } else { qadr });
            if free {
                v.extend((0..3).map(|i| -k * (q[qadr + i] - rest[qadr + i])));
            }
            let mut turn = [0.0; 3];
            unsafe { ffi::mju_subQuat(turn.as_mut_ptr(), q[qa..].as_ptr(), rest[qa..].as_ptr()) };
            v.extend(turn.iter().map(|t| -k * t));
            let (f, t) = split(&v);
            out.push((LoadKind::Spring, "k".into(), format!("spring at {name}"), f, t));
        }
        let n = if free { 6 } else { 3 };
        let c = raw_f(r.dof_damping, m.nv())[dof..dof + n].to_vec();
        if c.iter().any(|c| *c != 0.0) {
            let v: Vec<f64> = (0..n).map(|i| -c[i] * self.d.qvel()[dof + i]).collect();
            let (f, t) = split(&v);
            out.push((LoadKind::Damper, "c".into(), format!("damping at {name}"), f, t));
        }
        out
    }

    /// The direction of joint `j`'s axis in the world.
    pub fn joint_axis(&mut self, j: usize) -> V3 {
        self.v3(|d| d.xaxis, j)
    }

    /// How far part `w` reaches from the point `c` (from the balls around its shapes).
    pub fn reach(&mut self, w: usize, c: V3) -> f64 {
        let m = self.d.model.clone();
        (0..m.ngeom()).filter(|&g| m.body_weldid()[m.geom_bodyid()[g] as usize] as usize == w)
            .map(|g| {
                let (p, h) = self.d.geom_world_box(g);
                norm(std::array::from_fn(|k| (p[k] - c[k]).abs() + h[k]))
            }).fold(0.0, f64::max)
    }

    /// M and h + g at the moment set.
    pub fn matrices(&mut self) -> (Mat, Vec<f64>) {
        let n = self.d.model.nv();
        (Mat::from_row_slice(n, n, &self.d.full_m()), raw_f(unsafe { (*self.d.ptr()).qfrc_bias }, n))
    }

    /// The part that starts at body `w`, cut free from the rest.
    pub fn free_body(&mut self, w: usize) -> FreeBody {
        let m = self.d.model.clone();
        let r = m.raw();
        let nb = m.nbody();
        let weld = m.body_weldid().to_vec();
        let parent = raw_i(r.body_parentid, nb);
        let (mass, inertia) = (raw_f(r.body_mass, nb), raw_f(r.body_inertia, 3 * nb));
        let g = self.gravity();
        let mine: Vec<usize> = (1..nb).filter(|&b| weld[b] as usize == w).collect();
        let total: f64 = mine.iter().map(|&b| mass[b]).sum();
        let mut com = [0.0; 3];
        for &b in &mine {
            com = add(com, mul(self.v3(|d| d.xipos, b), mass[b] / total.max(1e-300)));
        }
        if total == 0.0 {
            com = self.v3(|d| d.xpos, w);
        }
        // the motion: acceleration of G and the change of the angular momentum about it
        let (mut acc, mut dh, mut omega, mut alpha) = ([0.0; 3], [0.0; 3], [0.0; 3], [0.0; 3]);
        for &b in &mine {
            let (mut a, mut v) = ([0.0; 6], [0.0; 6]);
            unsafe {
                ffi::mj_objectAcceleration(m.ptr(), self.d.ptr(), ffi::mjtObj_::mjOBJ_BODY, b as i32, a.as_mut_ptr(), 0);
                ffi::mj_objectVelocity(m.ptr(), self.d.ptr(), ffi::mjtObj_::mjOBJ_BODY, b as i32, v.as_mut_ptr(), 0);
            }
            (alpha, omega) = ([a[0], a[1], a[2]], [v[0], v[1], v[2]]);
            // MuJoCo counts gravity as an upward acceleration of the world
            let ab = add([a[3], a[4], a[5]], g);
            let x = self.m9(|d| d.ximat, b);
            let i = |u: V3| -> V3 {
                let l: V3 = std::array::from_fn(|k| (0..3).map(|n| x[3 * n + k] * u[n]).sum::<f64>() * inertia[3 * b + k]);
                std::array::from_fn(|n| (0..3).map(|k| x[3 * n + k] * l[k]).sum())
            };
            let ma = mul(ab, mass[b]);
            acc = add(acc, mul(ma, 1.0 / total.max(1e-300)));
            dh = add(dh, add(add(i(alpha), cross(omega, i(omega))), cross(sub(self.v3(|d| d.xipos, b), com), ma)));
        }

        let mut loads = vec![Load { kind: LoadKind::Weight, f_sym: "W".into(), m_sym: String::new(), what: "weight m g".into(), at: com,
                                    force: mul(g, total), moment: [0.0; 3], turns: false }];
        let extra = self.extras();
        loads.extend(self.joint_loads(w, &extra).into_iter().map(|mut l| {
            if l.kind == LoadKind::Reaction {
                l.what += &format!(", from {}", body_name(&m, weld[parent[w] as usize] as usize));
            }
            l
        }));
        // the parts this one carries push back
        for c in (1..nb).filter(|&c| weld[c] as usize == c && c != w && weld[parent[c] as usize] as usize == w) {
            let name = body_name(&m, c);
            loads.extend(self.joint_loads(c, &extra).into_iter().map(|l| {
                let neg = |s: &str| if s.is_empty() { String::new() } else { format!("-{s}") };
                Load { force: mul(l.force, -1.0), moment: mul(l.moment, -1.0), f_sym: neg(&l.f_sym), m_sym: neg(&l.m_sym),
                       what: if l.kind == LoadKind::Reaction { format!("{}, from {name}", l.what) } else { format!("{}, from {name}", l.what) }, ..l }
            }));
        }

        // contacts, one resultant for each part touched, and the pins
        let mut ext = ([0.0; 3], [0.0; 3]);
        for &b in &mine {
            let e = self.wrench(|d| d.cfrc_ext, b);
            ext = (add(ext.0, e.0), add(ext.1, e.1));
        }
        for x in extra.into_iter().filter(|x| weld[x.body] as usize == w) {
            if x.external {
                ext = (sub(ext.0, x.load.force), sub(ext.1, cross(x.load.at, x.load.force)));
            }
            loads.push(x.load);
        }
        let mut touch: BTreeMap<usize, Vec<Load>> = BTreeMap::new();
        for (on, from, l) in self.touching() {
            if weld[on] as usize != w || weld[from] as usize == w {
                continue;
            }
            ext = (sub(ext.0, l.force), sub(ext.1, add(l.moment, cross(l.at, l.force))));
            if l.kind == LoadKind::Contact {
                touch.entry(weld[from] as usize).or_default().push(l);
            } else {
                loads.push(l);
            }
        }
        for (from, v) in touch {
            let size: f64 = v.iter().map(|l| norm(l.force)).sum();
            if size == 0.0 {
                continue;
            }
            let at = v.iter().fold([0.0; 3], |a, l| add(a, mul(l.at, norm(l.force) / size)));
            let f = v.iter().fold([0.0; 3], |a, l| add(a, l.force));
            let mo = v.iter().fold([0.0; 3], |a, l| add(a, add(l.moment, cross(sub(l.at, at), l.force))));
            let n = v.len();
            loads.push(Load { kind: LoadKind::Contact, f_sym: "N".into(), m_sym: "M_{N}".into(), at, force: f, moment: mo, turns: false,
                              what: format!("contact with {}{}", body_name(&m, from), if n > 1 { format!(" ({n} points)") } else { String::new() }) });
        }
        let big = loads.iter().map(|l| norm(l.force)).fold(1e-9, f64::max);
        let rest = sub(ext.1, cross(com, ext.0));
        if norm(ext.0) > 1e-7 * big || norm(rest) > 1e-7 * big {
            loads.push(Load { kind: LoadKind::Other, f_sym: "F_{o}".into(), m_sym: "M_{o}".into(), what: "cable or other constraint".into(), at: com,
                              force: ext.0, moment: rest, turns: false });
        }
        // what is nothing but rounding is nothing
        for l in &mut loads {
            for v in l.force.iter_mut().chain(l.moment.iter_mut()) {
                if v.abs() < 1e-10 * big {
                    *v = 0.0;
                }
            }
        }
        let sum_f = loads.iter().fold([0.0; 3], |a, l| add(a, l.force));
        let sum_m = loads.iter().fold([0.0; 3], |a, l| add(a, add(l.moment, cross(sub(l.at, com), l.force))));
        FreeBody { body: w, name: body_name(&m, w), mass: total, com, acc, omega, alpha, loads, sum_f, sum_m, dh }
    }
}

/// mjNEQDATA
const fn ffi_neqdata() -> usize {
    12
}

/// A run with its whole state at every step, for the free-body diagram.
pub struct Run {
    pub moments: Vec<Moment>,
    pub diverged_at: Option<f64>,
    pub track_end: Option<String>,
}

/// Run `p` from `x0` with the inputs `u` (row by row, n steps).
pub fn run(p: &Plant, u: &[f64], n: usize, x0: &[f64]) -> Run {
    let nu = p.nu();
    let mut moments = Vec::with_capacity(n);
    let mut track_end = None;
    let stop = p.run_until(x0, n, |i, _, c| c.copy_from_slice(&u[i * nu..(i + 1) * nu]), |i, t, d| {
        moments.push(Moment { t, q: d.qpos().to_vec(), v: d.qvel().to_vec(), act: d.act().to_vec(), u: u[i * nu..(i + 1) * nu].to_vec() });
    }, |before, d| {
        let t = d.time();
        track_end = p.track_end(before, d.qpos()).map(|tr| tr.text(d.qpos(), t));
        track_end.is_some()
    });
    Run { moments, diverged_at: stop.map(|s| s.0), track_end }
}
