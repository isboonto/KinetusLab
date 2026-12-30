//! WP3 (2026-12-14): a linear time-invariant model with several inputs and outputs, and what the
//! Linear model page shows about it: G(s) entry by entry, the steady-state gain G(0), transmission
//! zeros, the relative gain array (RGA), which modes are controllable and observable, and the
//! discrete model for a sample time Ts (ZOH or Tustin, as MATLAB's `c2d`) with G(z), its
//! frequency response and its step response.
//!
//! Continuous: ẋ = A x + B u, y = C x + D u. Discrete: x[k+1] = Ad x[k] + Bd u[k], y = Cd x + Dd u.

use nalgebra::{DMatrix, DVector};
use num_complex::Complex64;

use crate::linalg::{self, Mat};

type CMat = DMatrix<Complex64>;

/// How a continuous model is discretised.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Method {
    /// zero-order hold on the inputs: exact for piecewise-constant inputs (MATLAB `c2d(sys, Ts)`)
    Zoh,
    /// the bilinear map s = (2/Ts)(z − 1)/(z + 1) (MATLAB `c2d(sys, Ts, 'tustin')`)
    Tustin,
}

#[derive(Clone, Debug)]
pub struct Lti {
    pub a: Mat,
    pub b: Mat,
    pub c: Mat,
    pub d: Mat,
    /// the sample time of a discrete model (None: continuous)
    pub ts: Option<f64>,
}

/// A mode (eigenvalue of A) that an input cannot move or an output cannot see.
#[derive(Clone, Debug)]
pub struct Mode {
    pub pole: Complex64,
    pub controllable: bool,
    pub observable: bool,
}

fn cm(m: &Mat) -> CMat {
    m.map(|v| Complex64::new(v, 0.0))
}

impl Lti {
    pub fn new(a: Mat, b: Mat, c: Mat, d: Mat) -> Lti {
        Lti { a, b, c, d, ts: None }
    }

    pub fn n(&self) -> usize { self.a.nrows() }
    pub fn nu(&self) -> usize { self.b.ncols() }
    pub fn ny(&self) -> usize { self.c.nrows() }

    /// The poles: the eigenvalues of A (for a discrete model, in z).
    pub fn poles(&self) -> Vec<Complex64> {
        linalg::eig(&self.a)
    }

    /// The model at the complex frequency `s` (or `z`): C (sI − A)⁻¹ B + D, ny × nu.
    pub fn eval(&self, s: Complex64) -> CMat {
        let n = self.n();
        if n == 0 {
            return cm(&self.d); // gains only: no states
        }
        let m = CMat::from_fn(n, n, |i, j| if i == j { s - self.a[(i, j)] } else { Complex64::new(-self.a[(i, j)], 0.0) });
        let x = m.lu().solve(&cm(&self.b)).unwrap_or_else(|| CMat::from_element(n, self.nu(), Complex64::new(f64::NAN, 0.0)));
        cm(&self.c) * x + cm(&self.d)
    }

    /// The frequency response at ω [rad/s]: G(jω), or for a discrete model G(e^{jωTs}).
    pub fn freq(&self, w: f64) -> CMat {
        match self.ts {
            None => self.eval(Complex64::new(0.0, w)),
            Some(ts) => self.eval(Complex64::from_polar(1.0, w * ts)),
        }
    }

    /// The singular values of the frequency response at ω, largest first (the σ plot).
    pub fn sigma(&self, w: f64) -> Vec<f64> {
        let mut s: Vec<f64> = linalg::svd(self.freq(w), false, false).singular_values.iter().cloned().collect();
        s.sort_by(|a, b| b.total_cmp(a));
        s
    }

    /// Entry (output `i`, input `j`) as a transfer function num/den (highest power first), in
    /// minimal form (zeros on poles cancelled, as MATLAB's `minreal`).
    pub fn tf(&self, i: usize, j: usize) -> (Vec<f64>, Vec<f64>) {
        let b = DVector::from_column_slice(self.b.column(j).as_slice());
        let c = DVector::from_iterator(self.n(), self.c.row(i).iter().cloned());
        let Some(ts) = self.ts else { return linalg::ss2tf_min(&self.a, &b, &c, self.d[(i, j)]) };
        // In z every slow pole lies near 1 (z ≈ 1 + s Ts), where a zero 0.1 rad/s away from a pole would seem to
        // cancel it. So the cancelling is done in δ = (z − 1)/Ts, where slow poles lie as they do in s.
        let a = (&self.a - Mat::identity(self.a.nrows(), self.a.nrows())) / ts;
        let (num, den) = linalg::ss2tf_raw(&a, &(b / ts), &c, self.d[(i, j)]);
        let (num, den) = linalg::cancel(&num, &den, linalg::MINREAL_TOL);
        let n = den.len() - 1;
        let to_z = |p: &[f64]| {
            let (mut out, mut power) = (vec![0.0], vec![1.0]); // (z − 1)^k
            for (k, c) in p.iter().rev().enumerate() {
                out = linalg::polyadd(&out, &linalg::polyscale(&power, c * ts.powi(n as i32 - k as i32)));
                power = linalg::polymul(&power, &[1.0, -1.0]);
            }
            out
        };
        let (num, den) = (to_z(&num), to_z(&den));
        (linalg::clean_num(&num, &den), den)
    }

    /// How near a zero must be to a pole for `minreal` in Julia to cancel it: in z the distance that counts is Ts
    /// times smaller (never below what rounding leaves of a double pole).
    pub fn cancel_tol(&self) -> f64 {
        self.ts.map_or(linalg::MINREAL_TOL, |ts| (linalg::MINREAL_TOL * ts).clamp(2e-8, linalg::MINREAL_TOL))
    }

    /// The steady-state gain, entry by entry: G(0) for a continuous model, G(1) for a discrete
    /// one. An entry with a pole at s = 0 (z = 1) that it sees is infinite.
    pub fn dc_gain(&self) -> Mat {
        // no pole at s = 0 (z = 1): G there directly, D − C (0·I − A)⁻¹ B
        let s0 = Complex64::new(if self.ts.is_some() { 1.0 } else { 0.0 }, 0.0);
        let n = self.n();
        if n == 0 {
            return self.d.clone();
        }
        let m = Mat::from_fn(n, n, |i, j| if i == j { s0.re } else { 0.0 }) - &self.a;
        let sv = linalg::svd(m.clone(), false, false).singular_values;
        let (smin, smax) = (sv.iter().cloned().fold(f64::MAX, f64::min), sv.iter().cloned().fold(0.0, f64::max));
        if smin > 1e-9 * smax.max(1e-300) {
            let g = self.eval(s0);
            return g.map(|v| v.re);
        }
        // a pole there: entry by entry, an entry that sees it is infinite
        let at = |p: &[f64]| linalg::polyval_c(p, Complex64::new(if self.ts.is_some() { 1.0 } else { 0.0 }, 0.0)).re;
        Mat::from_fn(self.ny(), self.nu(), |i, j| {
            let (num, den) = self.tf(i, j);
            let (nv, dv) = (at(&num), at(&den));
            let scale = den.iter().map(|c| c.abs()).fold(0.0, f64::max).max(1e-300);
            if dv.abs() <= 1e-10 * scale {
                if nv.abs() <= 1e-10 * num.iter().map(|c| c.abs()).fold(0.0, f64::max).max(1e-300) { 0.0 } else { f64::INFINITY * nv.signum() }
            } else {
                nv / dv
            }
        })
    }

    /// Which modes each input can move and each output can see (the PBH test: λ is controllable
    /// when rank [λI − A, B] = n, observable when rank [λI − A; C] = n), one entry per pole. For a
    /// repeated pole that fails, the rank test only says that *some* combination of its modes is
    /// hidden, so [`repeated`](Self::repeated) counts how many: two separate integrators seen by one
    /// output are one observable pole at 0 and one hidden one (review 2026-12-18, W1).
    pub fn modes(&self) -> Vec<Mode> {
        let n = self.n();
        // each state equation (for "seen": each state's column) in units of its own size, which leaves the
        // rank as it is: beside a fast pole the row of a slow tank is small, not zero (bug hunt B1)
        let size = |it: &mut dyn Iterator<Item = f64>| it.fold(0.0f64, |m, v| m.max(v.abs()));
        let all = self.a.abs().max().max(self.b.abs().max()).max(self.c.abs().max()).max(1e-12);
        let unit = |v: f64| if v > 1e-12 * all { v } else { all };
        let row: Vec<f64> = (0..n).map(|i| unit(size(&mut self.a.row(i).iter().chain(self.b.row(i).iter()).copied()))).collect();
        let col: Vec<f64> = (0..n).map(|j| unit(size(&mut self.a.column(j).iter().chain(self.c.column(j).iter()).copied()))).collect();
        let tol = 1e-7;
        let mut out: Vec<Mode> = self.poles().into_iter().map(|l| {
            let li = CMat::from_fn(n, n, |i, j| Complex64::new(if i == j { l.re } else { 0.0 }, if i == j { l.im } else { 0.0 })) - cm(&self.a);
            let mut pc = CMat::zeros(n, n + self.nu());
            pc.view_mut((0, 0), (n, n)).copy_from(&li);
            pc.view_mut((0, n), (n, self.nu())).copy_from(&cm(&self.b));
            let mut po = CMat::zeros(n + self.ny(), n);
            po.view_mut((0, 0), (n, n)).copy_from(&li);
            po.view_mut((n, 0), (self.ny(), n)).copy_from(&cm(&self.c));
            let smin = |m: CMat| linalg::svd(m, false, false).singular_values.iter().cloned().fold(f64::MAX, f64::min);
            // rank n ⇔ the n-th singular value is not ~0 (pc is n × (n + m): n singular values)
            for i in 0..n {
                pc.row_mut(i).scale_mut(1.0 / row[i]);
                po.column_mut(i).scale_mut(1.0 / col[i]);
            }
            // then the other side, made smaller only (a column that is all noise stays noise)
            for mut c in pc.column_iter_mut() {
                let s = c.norm();
                c.scale_mut(1.0 / s.max(1.0));
            }
            for mut r in po.row_iter_mut() {
                let s = r.norm();
                r.scale_mut(1.0 / s.max(1.0));
            }
            let ctrl = smin(pc) > tol;
            let obs = smin(po) > tol;
            Mode { pole: l, controllable: ctrl, observable: obs }
        }).collect();
        let mut done = vec![false; n];
        for k in 0..n {
            if done[k] {
                continue;
            }
            let l = out[k].pole;
            let idx: Vec<usize> = (0..n).filter(|&i| !done[i] && (out[i].pole - l).norm() <= 1e-4 * l.norm().max(1.0)).collect();
            idx.iter().for_each(|&i| done[i] = true);
            if idx.len() < 2 || idx.iter().all(|&i| out[i].controllable && out[i].observable) {
                continue;
            }
            let mean = idx.iter().map(|&i| out[i].pole).sum::<Complex64>() / idx.len() as f64;
            let Some((both, rc, ro)) = self.repeated(mean, idx.len()) else { continue };
            // Kalman's four parts: in G, only moved, only seen, neither
            for (q, &i) in idx.iter().enumerate() {
                let (c, o) = if q < both { (true, true) } else if q < rc { (true, false) }
                             else if q < rc + ro - both { (false, true) } else { (false, false) };
                out[i].controllable = c;
                out[i].observable = o;
            }
        }
        out
    }

    /// Of the `m` poles at (about) `l`: how many are in G (moved and seen), how many the inputs
    /// move, how many the outputs see. Works in the m-dimensional invariant subspaces W (of A) and
    /// Z (of Aᴴ) of these poles, found by inverse iteration: with J = Wᴴ A W, N = J − λI, the
    /// outputs see rank [C W; C W N; …], the inputs move rank [B̂, N B̂, …] with B̂ = (Zᴴ W)⁻¹ Zᴴ B.
    fn repeated(&self, l: Complex64, m: usize) -> Option<(usize, usize, usize)> {
        let n = self.n();
        let a = cm(&self.a);
        let far = self.poles().iter().map(|p| (p - l).norm()).filter(|d| *d > 2e-4 * l.norm().max(1.0)).fold(f64::INFINITY, f64::min);
        let shift = l + Complex64::new(0.6, 0.8) * if far.is_finite() { 1e-3 * far } else { 1e-3 };
        let basis = |a: &CMat, mu: Complex64| -> Option<CMat> {
            let lu = (a - CMat::identity(n, n) * mu).lu();
            let mut w = CMat::from_fn(n, m, |i, j| Complex64::new(((i * 7 + j * 13 + 3) as f64).sin(), ((i * 5 + j * 11 + 1) as f64).cos())).qr().q();
            for _ in 0..12 {
                w = lu.solve(&w)?;
                if !w.iter().all(|v| v.re.is_finite() && v.im.is_finite()) {
                    return None;
                }
                w = w.qr().q();
            }
            Some(w)
        };
        let w = basis(&a, shift)?;
        let z = basis(&a.adjoint(), shift.conj())?;
        let nn = w.adjoint() * &a * &w - CMat::identity(m, m) * l;
        let b = (z.adjoint() * &w).try_inverse()? * z.adjoint() * cm(&self.b);
        let c = cm(&self.c) * &w;
        let (nu, ny) = (self.nu(), self.ny());
        let (mut cc, mut oo) = (CMat::zeros(m, nu * m), CMat::zeros(ny * m, m));
        let (mut bk, mut ck) = (b, c);
        for k in 0..m {
            cc.view_mut((0, k * nu), (m, nu)).copy_from(&bk);
            oo.view_mut((k * ny, 0), (ny, m)).copy_from(&ck);
            bk = &nn * bk;
            ck = ck * &nn;
        }
        let rank = |x: &CMat, s: f64| linalg::svd(x.clone(), false, false).singular_values.iter().filter(|v| **v > 1e-6 * s).count();
        let (sb, sc) = (self.b.abs().max().max(1e-12), self.c.abs().max().max(1e-12));
        Some((rank(&(&oo * &cc), sb * sc), rank(&cc, sb), rank(&oo, sc)))
    }

    /// The transmission zeros of a square model (as many inputs as outputs): the s where G(s)
    /// loses rank, i.e. the roots of det [sI − A, −B; C, D] = det(sI − A)·det G(s), with the
    /// modes no input moves or no output sees taken out (MATLAB's `tzero` of a minimal
    /// realisation). None for a non-square model.
    pub fn tzeros(&self) -> Option<Vec<Complex64>> {
        let (n, m) = (self.n(), self.nu());
        if m != self.ny() || m == 0 {
            return None;
        }
        // det P(s) is a polynomial of degree ≤ n: interpolate it on a circle (an inverse DFT)
        let poles = self.poles();
        let r = {
            let mags: Vec<f64> = poles.iter().map(|p| p.norm()).filter(|v| *v > 1e-9).collect();
            if mags.is_empty() { 1.0 } else { (mags.iter().map(|v| v.ln()).sum::<f64>() / mags.len() as f64).exp() }
        };
        let k = n + 1;
        let det_p = |s: Complex64| -> Complex64 {
            let mut p = CMat::zeros(n + m, n + m);
            for i in 0..n {
                for j in 0..n {
                    p[(i, j)] = Complex64::new(if i == j { 0.0 } else { 0.0 }, 0.0) - self.a[(i, j)];
                }
                p[(i, i)] += s;
                for j in 0..m {
                    p[(i, n + j)] = Complex64::new(-self.b[(i, j)], 0.0);
                }
            }
            for i in 0..m {
                for j in 0..n {
                    p[(n + i, j)] = Complex64::new(self.c[(i, j)], 0.0);
                }
                for j in 0..m {
                    p[(n + i, n + j)] = Complex64::new(self.d[(i, j)], 0.0);
                }
            }
            p.determinant()
        };
        let pts: Vec<Complex64> = (0..k).map(|q| Complex64::from_polar(r, 2.0 * std::f64::consts::PI * q as f64 / k as f64)).collect();
        let vals: Vec<Complex64> = pts.iter().map(|s| det_p(*s)).collect();
        // c_j r^j = (1/k) Σ_q f(s_q) e^{−2πi jq/k}
        let mut coef = vec![0.0; k]; // c_0 … c_n
        for (j, c) in coef.iter_mut().enumerate() {
            let s: Complex64 = vals.iter().enumerate()
                .map(|(q, v)| v * Complex64::from_polar(1.0, -2.0 * std::f64::consts::PI * (j * q) as f64 / k as f64)).sum();
            *c = (s / k as f64).re / r.powi(j as i32);
        }
        // the degree: drop the high powers that are rounding noise (relative to the largest term on |s| = r)
        let big = coef.iter().enumerate().map(|(j, c)| c.abs() * r.powi(j as i32)).fold(0.0, f64::max);
        if big == 0.0 {
            return Some(vec![]); // G(s) is singular for every s: no isolated zeros
        }
        let mut deg = n;
        while deg > 0 && coef[deg].abs() * r.powi(deg as i32) < 1e-8 * big {
            deg -= 1;
        }
        let poly: Vec<f64> = coef[..=deg].iter().rev().cloned().collect();
        let mut z = linalg::roots(&poly);
        // take out the decoupling zeros: a zero on a mode that is not controllable or not observable
        for md in self.modes().iter().filter(|md| !(md.controllable && md.observable)) {
            if let Some(i) = z.iter().position(|q| (q - md.pole).norm() <= 1e-4 * md.pole.norm().max(1.0)) {
                z.remove(i);
            }
        }
        Some(z)
    }

    /// The relative gain array at steady state, Λ = G(0) ∘ (G(0)⁻¹)ᵀ (Bristol), for a square
    /// model with a finite, invertible G(0); else why not.
    pub fn rga(&self) -> Result<Mat, String> {
        if self.nu() != self.ny() {
            return Err(format!("the model is {} × {}: the RGA needs as many inputs as outputs", self.ny(), self.nu()));
        }
        let g = self.dc_gain();
        if g.iter().any(|v| !v.is_finite()) {
            return Err("G(0) has an infinite entry (a pole at s = 0): the steady-state RGA does not exist".into());
        }
        let inv = g.clone().try_inverse().filter(|m| m.iter().all(|v| v.is_finite()))
            .ok_or("G(0) is singular: the RGA does not exist")?;
        Ok(g.component_mul(&inv.transpose()))
    }

    /// The discrete model for sample time `ts` (MATLAB's `c2d`).
    pub fn c2d(&self, ts: f64, method: Method) -> Lti {
        let n = self.n();
        match method {
            Method::Zoh => {
                let (ad, bd) = crate::core::zoh(&self.a, &self.b, ts);
                Lti { a: ad, b: bd, c: self.c.clone(), d: self.d.clone(), ts: Some(ts) }
            }
            Method::Tustin => {
                // with M = (I − A Ts/2)⁻¹: Ad = M (I + A Ts/2), Bd = M B Ts, Cd = C M, Dd = D + C M B Ts/2
                let h = ts / 2.0;
                let i = Mat::identity(n, n);
                let m = (&i - &self.a * h).try_inverse().unwrap_or_else(|| Mat::from_element(n, n, f64::NAN));
                let ad = &m * (&i + &self.a * h);
                let bd = &m * &self.b * ts;
                let cd = &self.c * &m;
                let dd = &self.d + &self.c * &m * &self.b * h;
                Lti { a: ad, b: bd, c: cd, d: dd, ts: Some(ts) }
            }
        }
    }

    /// The step response of entry (output `i`, input `j`) to a unit step at t = 0 from rest: for a
    /// continuous model sampled every `dt` (ZOH, exact), for a discrete model at its samples.
    pub fn step(&self, i: usize, j: usize, t_end: f64, dt: f64) -> (Vec<f64>, Vec<f64>) {
        let (ad, bd, h) = match self.ts {
            Some(ts) => (self.a.clone(), self.b.column(j).into_owned(), ts),
            None => {
                let (ad, bd) = crate::core::zoh(&self.a, &self.b.columns(j, 1).into_owned(), dt);
                (ad, bd.column(0).into_owned(), dt)
            }
        };
        let steps = (t_end / h).round().max(1.0) as usize;
        let mut x = DVector::zeros(self.n());
        let (mut t, mut y) = (Vec::with_capacity(steps + 1), Vec::with_capacity(steps + 1));
        let c = self.c.row(i).transpose();
        for k in 0..=steps {
            t.push(k as f64 * h);
            y.push(c.dot(&x) + self.d[(i, j)]);
            x = &ad * &x + &bd;
        }
        (t, y)
    }

    /// The equivalent continuous poles of a discrete model's poles: s = ln(z)/Ts.
    pub fn z_to_s(z: Complex64, ts: f64) -> Complex64 {
        z.ln() / ts
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// G(z) keeps its slow poles and zeros at a small step: in z they all lie near 1. A PI loop,
    /// L = (s + 0.1)/(s (s + 1)), closed: G(1) = 1 (it was 0.51: its zero had cancelled a pole).
    #[test]
    fn a_discrete_transfer_function_keeps_its_slow_poles() {
        // x1' = −x1 + u, x2' = r − x1, u = (r − x1) + 0.1 x2
        let g = Lti::new(Mat::from_row_slice(2, 2, &[-2.0, 0.1, -1.0, 0.0]), Mat::from_row_slice(2, 1, &[1.0, 1.0]),
                         Mat::from_row_slice(1, 2, &[1.0, 0.0]), Mat::zeros(1, 1));
        for ts in [0.1, 0.01, 0.001, 1e-4] {
            for m in [Method::Zoh, Method::Tustin] {
                let (n, d) = g.c2d(ts, m).tf(0, 0);
                assert_eq!(d.len(), 3, "{ts} {m:?}: {n:?} {d:?}");
                let z = Complex64::from_polar(1.0, 0.3 * ts);
                let s = Complex64::new(0.0, 0.3);
                let want = (s + 0.1) / (s * s + 2.0 * s + 0.1);
                let got = linalg::polyval_c(&n, z) / linalg::polyval_c(&d, z);
                assert!((got - want).norm() < 0.2 * ts + 2e-4, "{ts} {m:?}: {got} {want}");
            }
        }
        // the zeros that sampling adds stay: 1/(s + 1)⁴ has (z³ + 11 z² + 11 z + 1) Ts⁴/24 for a small Ts
        let mut a = -Mat::identity(4, 4);
        for k in 0..3 {
            a[(k, k + 1)] = 1.0;
        }
        let g = Lti::new(a, Mat::from_row_slice(4, 1, &[0.0, 0.0, 0.0, 1.0]), Mat::from_row_slice(1, 4, &[1.0, 0.0, 0.0, 0.0]), Mat::zeros(1, 1));
        for ts in [0.01, 0.001] {
            let (n, d) = g.c2d(ts, Method::Zoh).tf(0, 0);
            assert!(n.len() == 4 && d.len() == 5, "{ts}: {n:?} {d:?}");
            for (c, want) in n.iter().zip([1.0, 11.0, 11.0, 1.0]) {
                assert!((c / (ts.powi(4) / 24.0) / want - 1.0).abs() < 0.05, "{ts}: {n:?}");
            }
        }
        // a hidden double integrator still goes: x1'' = u seen through x3' = −x3 + u
        let g = Lti::new(Mat::from_row_slice(3, 3, &[0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0]), Mat::from_row_slice(3, 1, &[0.0, 1.0, 1.0]),
                         Mat::from_row_slice(1, 3, &[0.0, 0.0, 1.0]), Mat::zeros(1, 1));
        for ts in [0.1, 0.001, 1e-4] {
            assert_eq!(g.c2d(ts, Method::Zoh).tf(0, 0).1.len(), 2, "{ts}");
        }
    }

    /// A model without states (gains only) answers every question a page asks (bug hunt A2).
    #[test]
    fn no_states() {
        for ts in [None, Some(0.01)] {
            let g = Lti { a: Mat::zeros(0, 0), b: Mat::zeros(0, 1), c: Mat::zeros(1, 0), d: Mat::from_element(1, 1, 3.0), ts };
            assert_eq!(g.dc_gain()[(0, 0)], 3.0);
            assert_eq!(g.freq(5.0)[(0, 0)], Complex64::new(3.0, 0.0));
            assert_eq!(g.sigma(5.0), [3.0]);
            assert!(g.poles().is_empty() && g.modes().is_empty());
            let (num, den) = g.tf(0, 0);
            assert_eq!(num[0] / den[0], 3.0);
            g.tzeros();
            assert!(g.rga().is_ok());
            g.c2d(0.01, Method::Zoh);
            assert!(g.step(0, 0, 0.1, 0.01).1.iter().all(|y| *y == 3.0));
        }
    }
}
