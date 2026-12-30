//! Closed mechanisms (a four-bar linkage, a slider-crank): models whose joints are tied together by
//! MuJoCo equality constraints φ(q) = 0, so only some of the joints are independent.
//!
//! MuJoCo holds φ = 0 with a stiff stabilised constraint. A linear model in all the joints would
//! carry that stabilisation as fast false poles and joints that cannot move on their own, so the
//! linear model uses the independent joints only. With q_i the independent and q_d the dependent
//! joint coordinates:
//!
//!   J = ∂φ/∂q,   q̇ = T q̇_i,   T = [I; −J_d⁺ J_i],
//!   (TᵀM T) q̈_i = Tᵀ(τ − M Ṫ q̇_i),
//!
//! M the inertia matrix and τ MuJoCo's unconstrained generalised force (gravity, Coriolis, springs,
//! dampers and actuators). This is exact: no constraint stiffness enters. KinetusLab.jl's
//! `linearize` does the same (`src/closed.jl`).

use crate::ffi;
use crate::linalg::Mat;
use crate::mj::{self, Data, Model};
use nalgebra::DVector;

/// The largest |φ| [m, rad] that counts as closed.
pub const CLOSED_TOL: f64 = 1e-7;

/// Constraint residuals φ(q) and Jacobian J (rows = active equality constraints) at `d`'s qpos.
/// The model must use dense Jacobians ([`Model::constraint_copy`]).
pub fn residual(d: &mut Data) -> (DVector<f64>, Mat) {
    let nv = d.model.nv();
    unsafe {
        ffi::mj_fwdPosition(d.model.ptr(), d.ptr());
        let r = &*d.ptr();
        let ne = r.ne as usize;
        if ne == 0 || nv == 0 {
            return (DVector::zeros(0), Mat::zeros(0, nv));
        }
        (DVector::from_column_slice(std::slice::from_raw_parts(r.efc_pos, ne)),
         Mat::from_row_slice(ne, nv, std::slice::from_raw_parts(r.efc_J, ne * nv)))
    }
}

/// Least-squares minimum-norm solution of A x = b.
fn lstsq(a: &Mat, b: &Mat) -> Mat {
    // (every joint was given a value: nothing is free to follow; or the mechanism is locked: nothing leads)
    if a.nrows() == 0 || a.ncols() == 0 || b.ncols() == 0 {
        return Mat::zeros(a.ncols(), b.ncols());
    }
    let s = crate::linalg::svd(a.clone(), true, true);
    let tol = 1e-9 * s.singular_values.iter().fold(0.0f64, |m, v| m.max(*v));
    s.solve(b, tol.max(1e-300)).unwrap_or_else(|_| Mat::zeros(a.ncols(), b.ncols()))
}

fn columns(j: &Mat, idx: &[usize]) -> Mat {
    Mat::from_fn(j.nrows(), idx.len(), |r, c| j[(r, idx[c])])
}

/// Move the joints `free` (DoF indices) until every loop closes, from `d`'s qpos. Newton steps of
/// at most 0.3 (rad or m) per joint, so the nearest way to assemble the mechanism is found. Returns
/// the largest |φ| left.
pub fn close(d: &mut Data, free: &[usize]) -> f64 {
    let nv = d.model.nv();
    let (mut phi, mut j) = residual(d);
    let mut best = (phi.amax_or_zero(), d.qpos().to_vec());
    for _ in 0..200 {
        if best.0 < 1e-14 || free.is_empty() {
            break;
        }
        let rhs = Mat::from_fn(phi.len(), 1, |i, _| -phi[i]);
        let s = lstsq(&columns(&j, free), &rhs);
        let big = s.iter().fold(0.0f64, |m, v| m.max(v.abs()));
        if !big.is_finite() || big < 1e-16 {
            break;
        }
        let g = (0.3 / big).min(1.0);
        let mut dq = vec![0.0; nv];
        for (k, i) in free.iter().enumerate() {
            dq[*i] = g * s[(k, 0)];
        }
        let m = d.model.clone();
        mj::integrate_pos(&m, d.qpos(), &dq, 1.0);
        (phi, j) = residual(d);
        let e = phi.amax_or_zero();
        if e < best.0 {
            best = (e, d.qpos().to_vec());
        } else if g == 1.0 && best.0 < CLOSED_TOL {
            break; // round-off
        }
    }
    d.qpos().copy_from_slice(&best.1);
    residual(d);
    best.0
}

trait AmaxOrZero {
    fn amax_or_zero(&self) -> f64;
}
impl AmaxOrZero for DVector<f64> {
    fn amax_or_zero(&self) -> f64 {
        self.iter().fold(0.0f64, |m, v| if v.is_nan() { f64::INFINITY } else { m.max(v.abs()) })
    }
}

/// Put `d` (its model a [`Model::constraint_copy`]) on the constraints: positions first, then
/// velocities with J q̇ = 0. `holds` lists, in order of preference, the DoFs to keep at their values
/// (the first set that can be kept is used; an empty set always ends the list). Returns the largest
/// |φ| left: not ~0 when the loops cannot close.
pub fn assemble(d: &mut Data, holds: &[Vec<usize>], hold_v: &[usize]) -> f64 {
    let nv = d.model.nv();
    let start = d.qpos().to_vec();
    let mut best: Option<(f64, Vec<f64>)> = None;
    for hold in holds.iter().cloned().chain(std::iter::once(vec![])) {
        d.qpos().copy_from_slice(&start);
        let free: Vec<usize> = (0..nv).filter(|i| !hold.contains(i)).collect();
        let e = close(d, &free);
        if best.as_ref().is_none_or(|b| e < b.0) {
            best = Some((e, d.qpos().to_vec()));
        }
        if e < CLOSED_TOL {
            break;
        }
    }
    let (e, q) = best.unwrap();
    d.qpos().copy_from_slice(&q);
    let (_, j) = residual(d);
    if d.qvel().iter().any(|v| *v != 0.0) {
        for hold in [hold_v.to_vec(), vec![]] {
            let free: Vec<usize> = (0..nv).filter(|i| !hold.contains(i)).collect();
            let v = DVector::from_column_slice(d.qvel());
            let jv = &j * &v;
            let s = lstsq(&columns(&j, &free), &Mat::from_fn(jv.len(), 1, |i, _| -jv[i]));
            let mut v1 = v.clone();
            for (k, i) in free.iter().enumerate() {
                v1[*i] += s[(k, 0)];
            }
            if (&j * &v1).amax_or_zero() < CLOSED_TOL * (1.0 + v.amax_or_zero()) || hold.is_empty() {
                d.qvel().copy_from_slice(v1.as_slice());
                break;
            }
        }
    }
    e
}

/// The independent coordinates of a closed mechanism about a configuration.
pub struct Closed {
    /// independent and dependent DoFs
    pub ind: Vec<usize>,
    pub dep: Vec<usize>,
    q0: Vec<f64>,
}

impl Closed {
    /// None when no equality constraint acts in `d` (its model a [`Model::constraint_copy`], its
    /// qpos closed). The dependent joints are chosen so that the actuated joints, then the joints
    /// nearest the World, stay independent, as long as the choice is well conditioned.
    pub fn new(d: &mut Data) -> Option<Closed> {
        let nv = d.model.nv();
        if d.model.neq() == 0 || nv == 0 {
            return None;
        }
        let (_, mut j) = residual(d);
        if j.nrows() == 0 {
            return None;
        }
        let m = d.model.clone();
        let driven: Vec<usize> = (0..m.nu()).filter(|i| m.actuator_trntype()[*i] == ffi::mjtTrn_::mjTRN_JOINT)
            .map(|i| m.jnt_dofadr()[m.actuator_trnid()[2 * i] as usize] as usize).collect();
        let mut left: Vec<usize> = (0..nv).collect();
        let mut dep = vec![];
        let scale = (0..nv).map(|c| j.column(c).norm()).fold(0.0f64, f64::max);
        loop {
            let big = left.iter().map(|c| j.column(*c).norm()).fold(0.0f64, f64::max);
            if !(big > 1e-7 * scale) {
                break;
            }
            let good = |c: &usize| j.column(*c).norm() > 0.1 * big;
            let c = left.iter().copied().filter(|c| !driven.contains(c)).filter(good).max()
                .or_else(|| left.iter().copied().filter(good).max()).unwrap();
            let u = j.column(c).normalize();
            for k in &left {
                let p = u.dot(&j.column(*k));
                let col = j.column(*k) - &u * p;
                j.set_column(*k, &col);
            }
            left.retain(|k| *k != c);
            dep.push(c);
        }
        dep.sort();
        Some(Closed { ind: left, dep, q0: d.qpos().to_vec() })
    }

    /// T = ∂q̇/∂q̇_i at `d`'s qpos.
    fn tangent(&self, d: &mut Data) -> Mat {
        let nv = d.model.nv();
        let (_, j) = residual(d);
        let td = -lstsq(&columns(&j, &self.dep), &columns(&j, &self.ind));
        let mut t = Mat::zeros(nv, self.ind.len());
        for (k, i) in self.ind.iter().enumerate() {
            t[(*i, k)] = 1.0;
        }
        for (r, i) in self.dep.iter().enumerate() {
            for k in 0..self.ind.len() {
                t[(*i, k)] = td[(r, k)];
            }
        }
        t
    }

    /// Set `d` to the closed configuration whose independent coordinates are `xi` away from the
    /// reference, with independent velocities `vi`; returns T there.
    pub fn set(&self, d: &mut Data, xi: &[f64], vi: &[f64]) -> Mat {
        let mut dq = vec![0.0; d.model.nv()];
        for (k, i) in self.ind.iter().enumerate() {
            dq[*i] = xi[k];
        }
        let m = d.model.clone();
        d.qpos().copy_from_slice(&self.q0);
        mj::integrate_pos(&m, d.qpos(), &dq, 1.0);
        close(d, &self.dep);
        let t = self.tangent(d);
        d.qvel().copy_from_slice((&t * DVector::from_column_slice(vi)).as_slice());
        t
    }

    /// The accelerations of all joints at the state from [`set`](Self::set), after `d.forward()` with
    /// the controls applied. `d`'s position and velocity are kept.
    pub fn qdd(&self, d: &mut Data, t: &Mat, vi: &[f64]) -> DVector<f64> {
        let m = d.model.clone();
        let nv = m.nv();
        let tau = DVector::from_column_slice(unsafe { std::slice::from_raw_parts((*d.ptr()).qfrc_smooth, nv) });
        let mm = Mat::from_row_slice(nv, nv, &d.full_m());
        let mut tdv = DVector::zeros(nv);
        if vi.iter().any(|v| *v != 0.0) {
            // Ṫ q̇_i by central differences along the motion, in a data of its own
            let v = d.qvel().to_vec();
            let e = 1e-6 / v.iter().fold(1.0f64, |a, b| a.max(b.abs()));
            let vi = DVector::from_column_slice(vi);
            let mut d2 = Data::new(&m);
            let mut at = |h: f64| {
                let q = d.qpos().to_vec();
                d2.qpos().copy_from_slice(&q);
                mj::integrate_pos(&m, d2.qpos(), &v, h);
                self.tangent(&mut d2) * &vi
            };
            tdv = (at(e) - at(-e)) / (2.0 * e);
        }
        if self.ind.is_empty() {
            return tdv; // locked: no joint leads
        }
        let mr = t.transpose() * &mm * t;
        let rhs = t.transpose() * (tau - &mm * &tdv);
        let a = mr.lu().solve(&rhs).unwrap_or_else(|| DVector::zeros(self.ind.len()));
        t * a + tdv
    }
}

/// Whether a model has loops closed by equality constraints.
pub fn is_closed(m: &Model) -> bool {
    m.neq() > 0
}
