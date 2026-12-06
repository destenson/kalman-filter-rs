//! Models with n >= 8, where the filters use the blocked matrix multiply, agree
//! with a naive reference implementation of the same equations.

use kalman_filters::filter::KalmanFilter;
use kalman_filters::UpdateOptions;

struct Rng(u64);
impl Rng {
    fn next(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64 * 2.0 - 1.0
    }
    fn matrix(&mut self, r: usize, c: usize) -> Vec<f64> {
        (0..r * c).map(|_| self.next()).collect()
    }
    /// A A^T + d I: symmetric positive definite.
    fn spd(&mut self, k: usize, d: f64) -> Vec<f64> {
        let a = self.matrix(k, k);
        let mut s = mul(&a, &transpose(&a, k, k), k, k, k);
        for i in 0..k {
            s[i * k + i] += d;
        }
        s
    }
}

fn mul(a: &[f64], b: &[f64], m: usize, k: usize, n: usize) -> Vec<f64> {
    let mut c = vec![0.0; m * n];
    for i in 0..m {
        for j in 0..n {
            for l in 0..k {
                c[i * n + j] += a[i * k + l] * b[l * n + j];
            }
        }
    }
    c
}

fn transpose(a: &[f64], r: usize, c: usize) -> Vec<f64> {
    let mut t = vec![0.0; r * c];
    for i in 0..r {
        for j in 0..c {
            t[j * r + i] = a[i * c + j];
        }
    }
    t
}

/// Gauss-Jordan inverse, adequate for the well-conditioned S used here.
fn inverse(a: &[f64], k: usize) -> Vec<f64> {
    let mut m = a.to_vec();
    let mut inv = vec![0.0; k * k];
    for i in 0..k {
        inv[i * k + i] = 1.0;
    }
    for c in 0..k {
        let p = (c..k)
            .max_by(|&x, &y| m[x * k + c].abs().total_cmp(&m[y * k + c].abs()))
            .unwrap();
        for j in 0..k {
            m.swap(c * k + j, p * k + j);
            inv.swap(c * k + j, p * k + j);
        }
        let d = m[c * k + c];
        for j in 0..k {
            m[c * k + j] /= d;
            inv[c * k + j] /= d;
        }
        for r in 0..k {
            if r != c {
                let f = m[r * k + c];
                for j in 0..k {
                    m[r * k + j] -= f * m[c * k + j];
                    inv[r * k + j] -= f * inv[c * k + j];
                }
            }
        }
    }
    inv
}

struct Model {
    n: usize,
    m: usize,
    f: Vec<f64>,
    q: Vec<f64>,
    h: Vec<f64>,
    r: Vec<f64>,
}

/// One naive predict + update; `joseph` picks the covariance formula.
fn reference_step(md: &Model, x: &mut Vec<f64>, p: &mut Vec<f64>, z: &[f64], joseph: bool) {
    let (n, m) = (md.n, md.m);
    *x = mul(&md.f, x, n, n, 1);
    let fp = mul(&md.f, p, n, n, n);
    *p = mul(&fp, &transpose(&md.f, n, n), n, n, n);
    for (pi, qi) in p.iter_mut().zip(&md.q) {
        *pi += qi;
    }
    let hx = mul(&md.h, x, m, n, 1);
    let y: Vec<f64> = z.iter().zip(&hx).map(|(a, b)| a - b).collect();
    let ht = transpose(&md.h, m, n);
    let pht = mul(p, &ht, n, n, m);
    let mut s = mul(&md.h, &pht, m, n, m);
    for (si, ri) in s.iter_mut().zip(&md.r) {
        *si += ri;
    }
    let k = mul(&pht, &inverse(&s, m), n, m, m);
    let ky = mul(&k, &y, n, m, 1);
    for i in 0..n {
        x[i] += ky[i];
    }
    let kh = mul(&k, &md.h, n, m, n);
    let mut a = vec![0.0; n * n];
    for i in 0..n {
        for j in 0..n {
            a[i * n + j] = if i == j { 1.0 } else { 0.0 } - kh[i * n + j];
        }
    }
    let ap = mul(&a, p, n, n, n);
    if joseph {
        let apat = mul(&ap, &transpose(&a, n, n), n, n, n);
        let krkt = mul(&mul(&k, &md.r, n, m, m), &transpose(&k, n, m), n, m, n);
        *p = apat.iter().zip(&krkt).map(|(a, b)| a + b).collect();
    } else {
        *p = ap;
    }
}

fn check(n: usize, m: usize, seed: u64, options: UpdateOptions) {
    let mut rng = Rng(seed);
    let f: Vec<f64> = rng.matrix(n, n).iter().map(|v| v * 0.3).collect();
    let mut f = f;
    for i in 0..n {
        f[i * n + i] += 1.0;
    }
    let md = Model {
        n,
        m,
        f,
        q: rng.spd(n, 0.1),
        h: rng.matrix(m, n),
        r: rng.spd(m, 0.5),
    };
    let p0 = rng.spd(n, 1.0);
    let mut kf = KalmanFilter::initialize(
        n,
        m,
        vec![0.0; n],
        p0.clone(),
        md.f.clone(),
        md.q.clone(),
        md.h.clone(),
        md.r.clone(),
    )
    .unwrap();
    let (mut x, mut p) = (vec![0.0; n], p0);
    for step in 0..20 {
        let z: Vec<f64> = (0..m).map(|_| rng.next()).collect();
        kf.predict();
        kf.update_with(&z, options).unwrap();
        reference_step(&md, &mut x, &mut p, &z, options.joseph_form);
        let scale = p.iter().fold(1.0f64, |a, v| a.max(v.abs()));
        for (a, b) in kf.P.iter().zip(&p) {
            assert!(
                (a - b).abs() <= 1e-9 * scale,
                "n={n} m={m} step {step}: P {a} vs {b}"
            );
        }
        for (a, b) in kf.x.iter().zip(&x) {
            assert!(
                (a - b).abs() <= 1e-9 * (1.0 + b.abs()) * scale.sqrt(),
                "n={n} m={m} step {step}: x {a} vs {b}"
            );
        }
    }
}

#[test]
fn large_models_match_the_reference_with_the_joseph_form() {
    for (i, (n, m)) in [(8, 1), (8, 4), (10, 3), (12, 6), (16, 16), (20, 7)]
        .into_iter()
        .enumerate()
    {
        check(n, m, 0x9e37_79b9 + i as u64, UpdateOptions::default());
    }
}

#[test]
fn large_models_match_the_reference_with_the_simple_form() {
    for (i, (n, m)) in [(8, 1), (8, 4), (12, 6), (16, 16), (20, 7)]
        .into_iter()
        .enumerate()
    {
        check(n, m, 0x51ed_270b + i as u64, UpdateOptions::fast());
    }
}

/// `StaticKalmanFilter` switches to the blocked multiply at a different size
/// than the `Vec` filter; both paths must agree with it.
#[cfg(feature = "nalgebra")]
#[test]
fn static_filter_matches_the_vec_filter_on_both_sides_of_its_threshold() {
    use kalman_filters::nalgebra::{SMatrix, SVector};
    use kalman_filters::StaticKalmanFilter;

    fn run<const M: usize, const N: usize>(seed: u64, options: UpdateOptions) {
        let mut rng = Rng(seed);
        let mut f: Vec<f64> = rng.matrix(N, N).iter().map(|v| v * 0.3).collect();
        for i in 0..N {
            f[i * N + i] += 1.0;
        }
        let (q, h, r, p0) = (
            rng.spd(N, 0.1),
            rng.matrix(M, N),
            rng.spd(M, 0.5),
            rng.spd(N, 1.0),
        );
        let mut v = KalmanFilter::initialize(
            N,
            M,
            vec![0.0; N],
            p0.clone(),
            f.clone(),
            q.clone(),
            h.clone(),
            r.clone(),
        )
        .unwrap();
        let mut s = StaticKalmanFilter::<f64, M, N>::new(
            SVector::zeros(),
            SMatrix::from_row_slice(&p0),
            SMatrix::from_row_slice(&f),
            SMatrix::from_row_slice(&q),
            SMatrix::from_row_slice(&h),
            SMatrix::from_row_slice(&r),
        );
        for _ in 0..20 {
            let z: Vec<f64> = (0..M).map(|_| rng.next()).collect();
            v.predict();
            s.predict();
            v.update_with(&z, options).unwrap();
            s.update_with(&SVector::from_row_slice(&z), options)
                .unwrap();
            let scale = v.P.iter().fold(1.0f64, |a, x| a.max(x.abs()));
            for (a, b) in s.state().iter().zip(&v.x) {
                assert!((a - b).abs() <= 1e-9 * scale, "N={N}: x {a} vs {b}");
            }
        }
    }
    for options in [UpdateOptions::default(), UpdateOptions::fast()] {
        run::<6, 12>(11, options);
        run::<8, 16>(12, options);
        run::<5, 20>(13, options);
    }
}
