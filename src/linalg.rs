//! Small numerical helpers: eigenvalues, polynomials, matrix log/exp, transfer functions.

use nalgebra::{DMatrix, DVector};
use num_complex::Complex64;

pub type Mat = DMatrix<f64>;

/// Eigenvalues of a real square matrix (complex in general). Not-a-number for a matrix with entries
/// that are no numbers.
///
/// nalgebra's `complex_eigenvalues` has no limit on its iterations and does not balance the matrix: with
/// entries of very different sizes (a PID with Kd = 1e5 on a small mass) it never ended. The same steps are
/// tried first, with a limit; then the balanced matrix (as MATLAB's `eig`), then a coarser tolerance.
pub fn eig(a: &Mat) -> Vec<Complex64> {
    let n = a.nrows();
    if n == 0 {
        return vec![];
    }
    let none = || vec![Complex64::new(f64::NAN, f64::NAN); n];
    if a.iter().any(|v| !v.is_finite()) {
        return none();
    }
    let limit = 100 * n;
    let of = |m: Mat, eps: f64| nalgebra::Schur::try_new(m, eps, limit).map(|s| s.complex_eigenvalues().iter().copied().collect::<Vec<_>>())
        .filter(|v| v.iter().all(|z| z.is_finite()));
    if let Some(v) = of(a.clone(), f64::EPSILON) {
        return v;
    }
    let b = balanced(a);
    [f64::EPSILON, 1e-14, 1e-12, 1e-10].into_iter().find_map(|eps| of(b.clone(), eps)).unwrap_or_else(none)
}

/// The singular value decomposition with a limit on its iterations: nalgebra's `svd` has none, and a
/// mechanism with a part 1e9 m away never ended. The same numbers as `svd` where that one ends; else a
/// coarser tolerance, and not-a-number for a matrix with entries that are no numbers.
pub fn svd<T: nalgebra::ComplexField<RealField = f64>>(m: DMatrix<T>, u: bool, v: bool) -> nalgebra::SVD<T, nalgebra::Dyn, nalgebra::Dyn> {
    let (r, c) = m.shape();
    let k = r.min(c);
    if k > 0 && m.iter().all(|x| x.is_finite()) {
        for eps in [5.0 * f64::EPSILON, 1e-13, 1e-11, 1e-9] {
            if let Some(s) = nalgebra::SVD::try_new(m.clone(), u, v, eps, 200 * (r + c)) {
                return s;
            }
        }
    }
    nalgebra::SVD {
        u: u.then(|| DMatrix::zeros(r, k)),
        v_t: v.then(|| DMatrix::zeros(k, c)),
        singular_values: DVector::from_element(k, f64::NAN),
    }
}

/// D⁻¹ A D with a diagonal D of powers of 2, so that each row and its column have about the same size
/// (Parlett and Reinsch 1969): the same eigenvalues, found with less rounding.
fn balanced(a: &Mat) -> Mat {
    let n = a.nrows();
    let mut b = a.clone();
    for _ in 0..200 {
        let mut done = true;
        for i in 0..n {
            let c: f64 = (0..n).filter(|&j| j != i).map(|j| b[(j, i)].abs()).sum();
            let r: f64 = (0..n).filter(|&j| j != i).map(|j| b[(i, j)].abs()).sum();
            if !(c > 0.0 && r > 0.0 && (c * r).is_finite()) {
                continue;
            }
            // the power of 2 nearest to √(r/c)
            let f = 2f64.powi((0.5 * (r / c).log2()).round() as i32);
            if f.is_finite() && f > 0.0 && c * f + r / f < 0.95 * (c + r) {
                done = false;
                for j in 0..n {
                    b[(i, j)] /= f;
                }
                for j in 0..n {
                    b[(j, i)] *= f;
                }
            }
        }
        if done {
            break;
        }
    }
    b
}

/// Polynomial (highest power first) with the given roots.
pub fn poly_from_roots(roots: &[Complex64]) -> Vec<f64> {
    let mut p = vec![Complex64::new(1.0, 0.0)];
    for r in roots {
        let mut q = vec![Complex64::new(0.0, 0.0); p.len() + 1];
        for (i, c) in p.iter().enumerate() {
            q[i] += c;
            q[i + 1] -= c * r;
        }
        p = q;
    }
    p.iter().map(|c| c.re).collect()
}

pub fn trim_leading(p: &[f64]) -> Vec<f64> {
    let i = p.iter().position(|&c| c != 0.0).unwrap_or(p.len());
    if i == p.len() { vec![0.0] } else { p[i..].to_vec() }
}

/// Roots of a polynomial (highest power first) via the companion matrix.
pub fn roots(p: &[f64]) -> Vec<Complex64> {
    let p = trim_leading(p);
    let n = p.len() - 1;
    if n == 0 {
        return vec![];
    }
    // strip trailing zeros -> roots at the origin
    let nz = p.iter().rev().take_while(|&&c| c == 0.0).count();
    let core = &p[..p.len() - nz];
    let m = core.len() - 1;
    let mut out = vec![Complex64::new(0.0, 0.0); nz];
    if m > 0 {
        let mut c = Mat::zeros(m, m);
        for j in 0..m {
            c[(0, j)] = -core[j + 1] / core[0];
        }
        for i in 1..m {
            c[(i, i - 1)] = 1.0;
        }
        out.extend(eig(&c));
    }
    out
}

pub fn polyadd(a: &[f64], b: &[f64]) -> Vec<f64> {
    let n = a.len().max(b.len());
    let mut out = vec![0.0; n];
    for (i, v) in a.iter().enumerate() {
        out[n - a.len() + i] += v;
    }
    for (i, v) in b.iter().enumerate() {
        out[n - b.len() + i] += v;
    }
    out
}

pub fn polymul(a: &[f64], b: &[f64]) -> Vec<f64> {
    let mut out = vec![0.0; a.len() + b.len() - 1];
    for (i, x) in a.iter().enumerate() {
        for (j, y) in b.iter().enumerate() {
            out[i + j] += x * y;
        }
    }
    out
}

pub fn polyscale(a: &[f64], k: f64) -> Vec<f64> {
    a.iter().map(|v| v * k).collect()
}

pub fn polyval_c(p: &[f64], s: Complex64) -> Complex64 {
    p.iter().fold(Complex64::new(0.0, 0.0), |acc, &c| acc * s + c)
}

/// SISO state space -> transfer function num/den (like scipy.signal.ss2tf).
/// `b` is a column (n), `c` a row (n), `d` scalar.
pub fn ss2tf(a: &Mat, b: &DVector<f64>, c: &DVector<f64>, d: f64) -> (Vec<f64>, Vec<f64>) {
    let (num, den) = ss2tf_raw(a, b, c, d);
    (clean_num(&num, &den), den)
}

/// [`ss2tf`] with the numerator's noise left in.
pub fn ss2tf_raw(a: &Mat, b: &DVector<f64>, c: &DVector<f64>, d: f64) -> (Vec<f64>, Vec<f64>) {
    let n = a.nrows();
    if n == 0 {
        return (vec![d], vec![1.0]);
    }
    let den = poly_from_roots(&eig(a));
    let abc = a - b * c.transpose();
    let p2 = poly_from_roots(&eig(&abc));
    // num = poly(A - BC) + (D - 1) den
    let num = polyadd(&p2, &polyscale(&den, d - 1.0));
    (num, den)
}

/// `ss2tf` followed by `minreal`: the transfer function as students should see it.
pub fn ss2tf_min(a: &Mat, b: &DVector<f64>, c: &DVector<f64>, d: f64) -> (Vec<f64>, Vec<f64>) {
    let (n, dd) = ss2tf(a, b, c, d);
    minreal(&n, &dd, MINREAL_TOL)
}

/// Relative tolerance for cancelling a zero against a pole (MuJoCo's finite-difference
/// linearisation puts a cancelling pair about 1e-6 apart).
pub const MINREAL_TOL: f64 = 1e-4;

/// Minimal form of num/den: cancel the zeros that sit on poles (|z − p| ≤ tol·max(1, |p|)), like
/// MATLAB's `minreal`. A speed output of a model whose state includes the position gives
/// s·N(s) / (s·D(s)) from `ss2tf`: the s = 0 pole is not part of the transfer function and must not
/// be shown as a pole (or make a speed loop look marginally stable). The gain is kept.
pub fn minreal(num: &[f64], den: &[f64], tol: f64) -> (Vec<f64>, Vec<f64>) {
    let (n, d) = cancel(num, den, tol);
    if d.len() == trim_leading(den).len() { (n, d) } else { (clean_num(&n, &d), d) }
}

/// [`minreal`] with the numerator's noise left in.
pub fn cancel(num: &[f64], den: &[f64], tol: f64) -> (Vec<f64>, Vec<f64>) {
    let num = trim_leading(num);
    let den = trim_leading(den);
    if num.len() < 2 || den.len() < 2 || num.iter().all(|&c| c == 0.0) {
        return (num, den);
    }
    let zs = roots(&num);
    let mut ps = roots(&den);
    let mut keep_z = Vec::new();
    for z in zs {
        let best = ps.iter().enumerate()
            .map(|(i, p)| (i, (z - p).norm(), p.norm()))
            .filter(|&(_, d, pn)| d <= tol * pn.max(1.0))
            .min_by(|a, b| a.1.total_cmp(&b.1));
        match best {
            Some((i, _, _)) => { ps.remove(i); }
            None => keep_z.push(z),
        }
    }
    if ps.len() + 1 == den.len() {
        return (num, den); // nothing cancelled
    }
    let n = polyscale(&poly_from_roots(&keep_z), num[0]);
    let d = polyscale(&poly_from_roots(&ps), den[0]);
    (n, d)
}

/// Remove numerical noise from the numerator of num/den: rounding, and the finite differences of
/// MuJoCo's linearisation. A coefficient is noise when it is small beside the largest one and also
/// beside den's coefficient of the same power: the s² of a 1 kHz notch filter, (s² + ω²)/(s² + …), is
/// 1 beside ω² = 4·10⁷, but den's s² is 1 too, so it stays (bug hunt B8).
pub fn clean_num(num: &[f64], den: &[f64]) -> Vec<f64> {
    let nmax = num.iter().fold(0.0f64, |m, v| m.max(v.abs())).max(1e-300);
    // den's coefficients without cancellation: Π (s + |p|) (a pole below 1 rad/s counts as 1)
    let env = poly_from_roots(&roots(den).iter().map(|p| Complex64::new(-p.norm().max(1.0), 0.0)).collect::<Vec<_>>());
    let lead = trim_leading(den)[0].abs().max(1e-300);
    let n = num.len();
    let e = |i: usize| (env.len() + i).checked_sub(n).and_then(|k| env.get(k)).map_or(1.0, |v| v * lead);
    let rmax = num.iter().enumerate().map(|(i, v)| v.abs() / e(i)).fold(0.0, f64::max);
    let noise = |i: usize, c: f64, tol: f64| {
        c.abs() < tol * nmax && (c.abs() / e(i) < tol * rmax || c.abs() < 1e-4 * tol * e(i))
    };
    let first = (0..n).find(|&i| !noise(i, num[i], 1e-7)).unwrap_or(n.saturating_sub(1));
    // rounding noise: an 8th-order loop has coefficients up to 10⁹ and showed +0.009171 for a 0 (review)
    let v: Vec<f64> = (first..n).map(|i| if noise(i, num[i], 1e-10) { 0.0 } else { num[i] }).collect();
    trim_leading(&v)
}

fn norm1(m: &Mat) -> f64 {
    (0..m.ncols()).map(|j| m.column(j).iter().map(|v| v.abs()).sum::<f64>()).fold(0.0, f64::max)
}

/// Matrix square root (Denman-Beavers iteration).
fn sqrtm(x: &Mat) -> Option<Mat> {
    let n = x.nrows();
    let mut y = x.clone();
    let mut z = Mat::identity(n, n);
    for _ in 0..100 {
        let yi = y.clone().try_inverse()?;
        let zi = z.clone().try_inverse()?;
        let y2 = (&y + zi) * 0.5;
        let z2 = (&z + yi) * 0.5;
        let diff = norm1(&(&y2 - &y));
        y = y2;
        z = z2;
        if diff < 1e-14 * norm1(&y).max(1.0) {
            break;
        }
    }
    Some(y)
}

/// Principal matrix logarithm by inverse scaling and squaring + Mercator series.
pub fn logm(m: &Mat) -> Option<Mat> {
    let n = m.nrows();
    let id = Mat::identity(n, n);
    let mut x = m.clone();
    let mut k = 0;
    while norm1(&(&x - &id)) > 0.2 {
        x = sqrtm(&x)?;
        k += 1;
        if k > 40 {
            return None;
        }
    }
    let e = &x - &id;
    let mut term = e.clone();
    let mut sum = e.clone();
    for j in 2..60 {
        term = &term * &e;
        let s = if j % 2 == 0 { -1.0 } else { 1.0 };
        sum += &term * (s / j as f64);
        if norm1(&term) < 1e-17 {
            break;
        }
    }
    let out = sum * 2f64.powi(k);
    out.iter().all(|v| v.is_finite()).then_some(out)
}

pub fn expm(m: &Mat) -> Mat {
    m.exp()
}

/// Least squares solve X b = y.
pub fn lstsq(x: &Mat, y: &DVector<f64>) -> DVector<f64> {
    let svd = svd(x.clone(), true, true);
    svd.solve(y, 1e-12).unwrap_or_else(|_| DVector::zeros(x.ncols()))
}

pub fn rank(m: &Mat) -> usize {
    if m.nrows() == 0 || m.ncols() == 0 {
        return 0;
    }
    let s = svd(m.clone(), false, false).singular_values;
    let smax = s.iter().cloned().fold(0.0, f64::max);
    s.iter().filter(|&&v| v > 1e-8 * smax.max(1.0)).count()
}

/// Solve the continuous Lyapunov equation Aᵀ X + X A + M = 0 (small n: Kronecker form).
pub fn lyap(a: &Mat, m: &Mat) -> Option<Mat> {
    let n = a.nrows();
    let i = Mat::identity(n, n);
    let at = a.transpose();
    // column-major vec: vec(Aᵀ X) = (I ⊗ Aᵀ) vec X, vec(X A) = (Aᵀ ⊗ I) vec X
    let k = i.kronecker(&at) + at.kronecker(&i);
    let rhs = DVector::from_iterator(n * n, m.iter().map(|v| -v));
    let x = k.lu().solve(&rhs)?;
    let x = Mat::from_column_slice(n, n, x.as_slice());
    Some((&x + x.transpose()) * 0.5)
}

/// Stabilising solution P of the continuous algebraic Riccati equation (CARE)
/// Aᵀ P + P A − P B R⁻¹ Bᵀ P + Q = 0, so that K = R⁻¹ Bᵀ P makes A − B K stable.
///
/// Method: the matrix sign function of the Hamiltonian H = [A, −B R⁻¹ Bᵀ; −Q, −Aᵀ] (Newton
/// iteration with determinant scaling) gives the stable invariant subspace [I; P]; a few
/// Newton–Kleinman steps (one Lyapunov solve each) then polish P to machine precision.
/// None when (A, B) is not stabilisable or (A, Q) has unobservable modes on the imaginary axis.
pub fn care(a: &Mat, b: &Mat, q: &Mat, r: &Mat) -> Option<Mat> {
    let n = a.nrows();
    let rinv = r.clone().try_inverse()?;
    let g = b * &rinv * b.transpose();
    let mut h = Mat::zeros(2 * n, 2 * n);
    h.view_mut((0, 0), (n, n)).copy_from(a);
    h.view_mut((0, n), (n, n)).copy_from(&(-&g));
    h.view_mut((n, 0), (n, n)).copy_from(&(-q));
    h.view_mut((n, n), (n, n)).copy_from(&(-a.transpose()));
    let mut z = h;
    for _ in 0..100 {
        let det = z.determinant().abs();
        if !(det > 0.0) || !det.is_finite() {
            return None;
        }
        let c = det.powf(-1.0 / (2.0 * n as f64));
        let zi = (&z * c).try_inverse()?;
        let zn = (&z * c + zi) * 0.5;
        let diff = (&zn - &z).abs().sum();
        let size = zn.abs().sum();
        z = zn;
        if diff <= 1e-13 * size {
            break;
        }
    }
    // (W + I) [I; P] = 0  →  [W12; W22 + I] P = −[W11 + I; W21]
    let i = Mat::identity(n, n);
    let mut lhs = Mat::zeros(2 * n, n);
    lhs.view_mut((0, 0), (n, n)).copy_from(&z.view((0, n), (n, n)));
    lhs.view_mut((n, 0), (n, n)).copy_from(&(z.view((n, n), (n, n)) + &i));
    let mut rhs = Mat::zeros(2 * n, n);
    rhs.view_mut((0, 0), (n, n)).copy_from(&(-(z.view((0, 0), (n, n)) + &i)));
    rhs.view_mut((n, 0), (n, n)).copy_from(&(-z.view((n, 0), (n, n))));
    let mut p = svd(lhs, true, true).solve(&rhs, 1e-14).ok()?;
    p = (&p + p.transpose()) * 0.5;
    // Newton–Kleinman polish
    for _ in 0..6 {
        let k = &rinv * b.transpose() * &p;
        let acl = a - b * &k;
        if eig(&acl).iter().any(|l| l.re >= 0.0) {
            return None;
        }
        let pn = lyap(&acl, &(q + k.transpose() * r * &k))?;
        let d = (&pn - &p).abs().max();
        p = pn;
        if d <= 1e-14 * p.abs().max().max(1.0) {
            break;
        }
    }
    let k = &rinv * b.transpose() * &p;
    let res = a.transpose() * &p + &p * a - &p * &g * &p + q;
    let ok = eig(&(a - b * k)).iter().all(|l| l.re < 0.0) && res.abs().max() <= 1e-8 * p.abs().max().max(q.abs().max()).max(1.0);
    p.iter().all(|v| v.is_finite()).then_some(p).filter(|_| ok)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn care_double_integrator() {
        // ẍ = u, Q = I, R = 1: K = [1, √3]
        let a = Mat::from_row_slice(2, 2, &[0.0, 1.0, 0.0, 0.0]);
        let b = Mat::from_row_slice(2, 1, &[0.0, 1.0]);
        let p = care(&a, &b, &Mat::identity(2, 2), &Mat::identity(1, 1)).unwrap();
        let k = b.transpose() * &p;
        assert!((k[(0, 0)] - 1.0).abs() < 1e-12 && (k[(0, 1)] - 3f64.sqrt()).abs() < 1e-12, "{k}");
        // an unstabilisable pair is refused
        let b0 = Mat::from_row_slice(2, 1, &[0.0, 0.0]);
        assert!(care(&Mat::from_row_slice(2, 2, &[1.0, 0.0, 0.0, 1.0]), &b0, &Mat::identity(2, 2), &Mat::identity(1, 1)).is_none());
    }

    #[test]
    fn logm_inverts_expm() {
        let a = Mat::from_row_slice(3, 3, &[0.0, 1.0, 0.0, -20.0, -2.0, 5.0, 0.0, 0.0, -20.0]) * 0.01;
        let l = logm(&expm(&a)).unwrap();
        assert!((l - a).abs().max() < 1e-10);
    }

    /// Matrices with entries of very different sizes: the plain method never ended for some of them (a
    /// quadrotor whose PID has Kd = 1e5 froze ▶ Run).
    #[test]
    fn eigenvalues_of_badly_scaled_matrices_end() {
        // T diag(p) T⁻¹ with T = diag(10^k) (I + N): the eigenvalues are p
        let p = [-1.0, -2.0, -30.0, -400.0, -5.0, -7.0];
        let n = p.len();
        for spread in [0.0, 4.0, 8.0, 12.0] {
            let up = Mat::from_fn(n, n, |i, j| if i == j { 1.0 } else if j > i { 0.3 } else { 0.0 });
            let a = &up * Mat::from_diagonal(&DVector::from_column_slice(&p)) * up.clone().try_inverse().unwrap();
            let s = |i: usize| 10f64.powf(spread * (i % 3) as f64 - spread);
            let a = Mat::from_fn(n, n, |i, j| a[(i, j)] * s(i) / s(j));
            let mut z = eig(&a);
            z.sort_by(|x, y| y.re.total_cmp(&x.re));
            let mut want = p;
            want.sort_by(|x, y| y.total_cmp(x));
            for (z, w) in z.iter().zip(want) {
                assert!((z.re - w).abs() < 1e-6 * w.abs() && z.im.abs() < 1e-6 * w.abs(), "spread {spread}: {z} is not {w}");
            }
        }
        // no number in, no number out, and an end
        assert!(svd(Mat::from_element(4, 3, f64::NAN), true, true).singular_values.iter().all(|v| v.is_nan()));
        assert_eq!(svd(Mat::zeros(0, 3), false, false).singular_values.len(), 0);
        assert!(eig(&Mat::from_element(4, 4, f64::NAN)).iter().all(|z| z.re.is_nan()));
        assert!(eig(&Mat::from_element(3, 3, 1e300)).len() == 3);
    }

    #[test]
    fn roots_and_poly() {
        let p = poly_from_roots(&[Complex64::new(-1.0, 2.0), Complex64::new(-1.0, -2.0), Complex64::new(0.0, 0.0)]);
        assert!((p[0] - 1.0).abs() < 1e-12 && (p[1] - 2.0).abs() < 1e-12 && (p[2] - 5.0).abs() < 1e-12);
        let r = roots(&p);
        assert_eq!(r.len(), 3);
    }

    #[test]
    fn ss2tf_msd() {
        let a = Mat::from_row_slice(2, 2, &[0.0, 1.0, -20.0, -2.0]);
        let b = DVector::from_vec(vec![0.0, 1.0]);
        let c = DVector::from_vec(vec![1.0, 0.0]);
        let (num, den) = ss2tf(&a, &b, &c, 0.0);
        assert_eq!(num.len(), 1);
        assert!((num[0] - 1.0).abs() < 1e-9);
        assert!((den[1] - 2.0).abs() < 1e-9 && (den[2] - 20.0).abs() < 1e-9);
    }
}
