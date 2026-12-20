//! WP3 (2026-12-14): the MIMO linear-model maths of the Linear model page, against hand results.

use kinetuslab::linalg::Mat;
use kinetuslab::lti::{Lti, Method};
use num_complex::Complex64;

/// G = [1/(s+1), 2/(s+3); 1/(s+1), 1/(s+1)] (3 states): det G = (1 − s)/((s+1)²(s+3)), a
/// transmission zero at s = +1 although no entry has a zero; G(0) = [1, 2/3; 1, 1], RGA [3, −2; −2, 3].
fn rhp_zero() -> Lti {
    let a = Mat::from_row_slice(3, 3, &[-1.0, 0.0, 0.0, 0.0, -3.0, 0.0, 0.0, 0.0, -1.0]);
    let b = Mat::from_row_slice(3, 2, &[1.0, 0.0, 0.0, 1.0, 0.0, 1.0]);
    let c = Mat::from_row_slice(2, 3, &[1.0, 2.0, 0.0, 1.0, 0.0, 1.0]);
    Lti::new(a, b, c, Mat::zeros(2, 2))
}

#[test]
fn transfer_matrix_dc_gain_and_rga() {
    let g = rhp_zero();
    let (n, d) = g.tf(0, 1);
    assert_eq!(n.len(), 1);
    assert!((n[0] / d[0] - 2.0).abs() < 1e-9 && (d[1] / d[0] - 3.0).abs() < 1e-9, "{n:?} / {d:?}");
    let g0 = g.dc_gain();
    let expect = Mat::from_row_slice(2, 2, &[1.0, 2.0 / 3.0, 1.0, 1.0]);
    assert!((&g0 - &expect).abs().max() < 1e-9, "{g0}");
    let rga = g.rga().unwrap();
    let expect = Mat::from_row_slice(2, 2, &[3.0, -2.0, -2.0, 3.0]);
    assert!((&rga - &expect).abs().max() < 1e-9, "{rga}");
    // the entries agree with C (jωI − A)⁻¹ B + D
    let w = 1.7;
    let s = Complex64::new(0.0, w);
    let f = g.freq(w);
    assert!((f[(0, 1)] - Complex64::new(2.0, 0.0) / (s + 3.0)).norm() < 1e-12);
    // σ: the largest and smallest gain over the input directions
    let sv = g.sigma(w);
    assert!(sv[0] >= sv[1] && (sv[0] * sv[1] - f.determinant().norm()).abs() < 1e-12);
}

#[test]
fn transmission_zero_in_the_right_half_plane() {
    let z = rhp_zero().tzeros().unwrap();
    assert_eq!(z.len(), 1, "{z:?}");
    assert!((z[0] - Complex64::new(1.0, 0.0)).norm() < 1e-8, "{z:?}");
    // not square: no transmission zeros by this definition
    let mut g = rhp_zero();
    g.c = g.c.rows(0, 1).into_owned();
    g.d = g.d.rows(0, 1).into_owned();
    assert!(g.tzeros().is_none());
    assert!(g.rga().is_err());
}

/// An extra mode (s = −5) that no input moves: flagged as not controllable, and not reported as a
/// zero (a decoupling zero of the realisation, not of G).
#[test]
fn uncontrollable_mode_is_found_and_not_a_zero() {
    let g0 = rhp_zero();
    let mut a = Mat::zeros(4, 4);
    a.view_mut((0, 0), (3, 3)).copy_from(&g0.a);
    a[(3, 3)] = -5.0;
    let mut b = Mat::zeros(4, 2);
    b.view_mut((0, 0), (3, 2)).copy_from(&g0.b);
    let mut c = Mat::zeros(2, 4);
    c.view_mut((0, 0), (2, 3)).copy_from(&g0.c);
    c[(0, 3)] = 1.0;
    let g = Lti::new(a, b, c, Mat::zeros(2, 2));
    let modes = g.modes();
    let m5 = modes.iter().find(|m| (m.pole.re + 5.0).abs() < 1e-9).unwrap();
    assert!(!m5.controllable && m5.observable);
    assert!(modes.iter().filter(|m| (m.pole.re + 5.0).abs() > 1e-9).all(|m| m.controllable && m.observable));
    let z = g.tzeros().unwrap();
    assert_eq!(z.len(), 1, "{z:?}");
    assert!((z[0].re - 1.0).abs() < 1e-7);
    // the same G
    assert!((g.freq(2.0) - g0.freq(2.0)).norm() < 1e-12);
}

/// c2d: ZOH of 1/(s+1) is (1 − e^{−T})/(z − e^{−T}); Tustin is G at s = (2/T)(z − 1)/(z + 1).
#[test]
fn discretisation_zoh_and_tustin() {
    let g = Lti::new(Mat::from_element(1, 1, -1.0), Mat::from_element(1, 1, 1.0), Mat::from_element(1, 1, 1.0), Mat::zeros(1, 1));
    let t = 0.1;
    let z = g.c2d(t, Method::Zoh);
    let e = (-t).exp();
    assert!((z.a[(0, 0)] - e).abs() < 1e-12 && (z.b[(0, 0)] - (1.0 - e)).abs() < 1e-12);
    let (num, den) = z.tf(0, 0);
    assert!((num[0] / den[0] - (1.0 - e)).abs() < 1e-12 && (den[1] / den[0] + e).abs() < 1e-12);
    assert!((z.dc_gain()[(0, 0)] - 1.0).abs() < 1e-12);
    // a 2-state model with a zero for Tustin
    let c = rhp_zero();
    let d = c.c2d(t, Method::Tustin);
    for zz in [Complex64::new(0.3, 0.4), Complex64::from_polar(1.0, 0.7), Complex64::new(-0.5, 0.1)] {
        let s = (zz - 1.0) / (zz + 1.0) * (2.0 / t);
        assert!((d.eval(zz) - c.eval(s)).norm() < 1e-10, "z = {zz}");
    }
    // steady state kept by both
    assert!((d.dc_gain() - c.dc_gain()).abs().max() < 1e-9);
    assert!((c.c2d(t, Method::Zoh).dc_gain() - c.dc_gain()).abs().max() < 1e-9);
    // ZOH: the discrete step equals the continuous step at the samples
    let (_, yd) = c.c2d(t, Method::Zoh).step(0, 1, 2.0, 0.0);
    let (tc, yc) = c.step(0, 1, 2.0, t);
    assert_eq!(yd.len(), yc.len());
    for k in 0..yd.len() {
        assert!((yd[k] - yc[k]).abs() < 1e-12);
    }
    // 2/(s+3) step: 2/3 (1 − e^{−3t})
    let k = 10;
    assert!((yc[k] - 2.0 / 3.0 * (1.0 - (-3.0 * tc[k]).exp())).abs() < 1e-12);
    // the poles map back: z = e^{sT}
    let zp = c.c2d(t, Method::Zoh).poles();
    assert!(zp.iter().any(|p| (Lti::z_to_s(*p, t) - Complex64::new(-3.0, 0.0)).norm() < 1e-9));
}

/// A pole at s = 0 the entry sees gives an infinite G(0) entry; the RGA then says why it is missing.
#[test]
fn integrator_dc_gain() {
    let g = Lti::new(Mat::from_row_slice(2, 2, &[0.0, 1.0, 0.0, -1.0]), Mat::from_row_slice(2, 1, &[0.0, 1.0]),
                     Mat::from_row_slice(1, 2, &[1.0, 0.0]), Mat::zeros(1, 1));
    assert!(g.dc_gain()[(0, 0)].is_infinite());
    assert!(g.rga().unwrap_err().contains("infinite"));
    // a speed output of the same model: s/(s(s+1)) = 1/(s+1), finite
    let mut v = g.clone();
    v.c = Mat::from_row_slice(1, 2, &[0.0, 1.0]);
    assert!((v.dc_gain()[(0, 0)] - 1.0).abs() < 1e-9);
}

/// Review F1: a double pole at 0 with one eigenvector (1/s², a free mass) is a Jordan block and
/// unstable; two independent integrators (diag(0, 0)) are marginally stable.
#[test]
fn jordan_block_at_zero() {
    let free_mass = Mat::from_row_slice(2, 2, &[0.0, 1.0, 0.0, 0.0]);
    let (l, m) = kinetuslab::core::defective_marginal(&free_mass).unwrap();
    assert!(l.norm() < 1e-12 && m == 2);
    assert!(kinetuslab::core::defective_marginal(&Mat::zeros(2, 2)).is_none());
    let damped = Mat::from_row_slice(2, 2, &[0.0, 1.0, 0.0, -0.5]);
    assert!(kinetuslab::core::defective_marginal(&damped).is_none());
    // an undamped oscillator twice over, coupled: ±j repeated without eigenvectors
    let mut a = Mat::zeros(4, 4);
    a[(0, 1)] = 1.0; a[(1, 0)] = -1.0; a[(2, 3)] = 1.0; a[(3, 2)] = -1.0; a[(1, 2)] = 1.0;
    assert!(kinetuslab::core::defective_marginal(&a).is_some());
    // WP54 (F311): slow stable poles beside fast ones are not "repeated poles at 0": one pole at 0,
    // −0.12 and −0.34, and fast poles at −74 and −130 (the planar drone's pattern) is not defective
    let mut s = Mat::zeros(5, 5);
    for (i, p) in [0.0, -0.1206, -0.3421, -74.0, -130.0].iter().enumerate() {
        s[(i, i)] = *p;
    }
    s[(0, 1)] = 0.7; s[(1, 2)] = 0.3; s[(2, 3)] = 5.0; s[(3, 4)] = 20.0;
    assert!(kinetuslab::core::defective_marginal(&s).is_none(), "slow poles counted as repeated zeros");
    // two independent zero poles (two eigenvectors) beside slow ones: marginal, not a Jordan block
    let mut s2 = Mat::zeros(4, 4);
    s2[(2, 2)] = -0.05; s2[(3, 3)] = -90.0; s2[(2, 3)] = 3.0;
    assert!(kinetuslab::core::defective_marginal(&s2).is_none());
    // a Jordan block at 0 beside slow and fast poles is still found
    let mut s3 = s2.clone();
    s3[(0, 1)] = 1.0;
    assert_eq!(kinetuslab::core::defective_marginal(&s3).map(|x| x.1), Some(2));
}

/// Review 2026-12-18, W1: a repeated pole. Two separate integrators and an output that sees one:
/// one pole at 0 is in G, the other is hidden (the rank test alone called both hidden). Each
/// of Kalman's four parts is counted.
#[test]
fn repeated_pole_modes() {
    let count = |g: &Lti| {
        let m = g.modes();
        let z: Vec<_> = m.iter().filter(|m| m.pole.norm() < 1e-3).collect();
        (z.len(), z.iter().filter(|m| m.controllable && m.observable).count(),
         z.iter().filter(|m| m.controllable).count(), z.iter().filter(|m| m.observable).count())
    };
    let d = Mat::zeros(1, 1);
    let diag = Mat::from_diagonal(&nalgebra::DVector::from_column_slice(&[0.0, 0.0, -3.0]));
    let col = |v: [f64; 3]| Mat::from_column_slice(3, 1, &v);
    let row = |v: [f64; 3]| Mat::from_row_slice(1, 3, &v);
    assert_eq!(count(&Lti::new(diag.clone(), col([1.0, 1.0, 1.0]), row([1.0, 0.0, 1.0]), d.clone())), (2, 1, 1, 1));
    // x1 moved only, x2 seen only: neither is in G
    assert_eq!(count(&Lti::new(diag.clone(), col([1.0, 0.0, 1.0]), row([0.0, 1.0, 1.0]), d.clone())), (2, 0, 1, 1));
    // no output sees either: both hidden
    assert_eq!(count(&Lti::new(diag, col([1.0, 1.0, 1.0]), row([0.0, 0.0, 1.0]), d.clone())), (2, 0, 1, 0));
    // 1/s² with a fast pole beside it: both seen from the position, one from the speed
    let a = Mat::from_row_slice(3, 3, &[0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, -100.0]);
    assert_eq!(count(&Lti::new(a.clone(), col([0.0, 0.0, 1.0]), row([1.0, 0.0, 0.0]), d.clone())), (2, 2, 2, 2));
    assert_eq!(count(&Lti::new(a, col([0.0, 0.0, 1.0]), row([0.0, 1.0, 0.0]), d)), (2, 1, 2, 1));
}
