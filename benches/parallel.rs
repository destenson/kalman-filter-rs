//! Serial vs parallel benchmarks for the particle, ensemble, unscented and
//! cubature filters: each workload is timed with the serial method and with
//! its `_par` counterpart, which uses the thread pool only where that is
//! faster (see `ParallelTuning`). Run with `cargo bench --features parallel
//! --bench parallel`.
//!
//! Model: constant velocity with `axes` independent axes, state
//! [p0, v0, p1, v1, ...] (n = 2*axes), positions measured (m = axes), the
//! same model as the SOTA comparison (n = 4, 12, 32).
//! "cheap" uses that model as is (an O(n) transition). "costly" runs the
//! transition as 200 sub-steps, standing in for a model that integrates an
//! ODE, so the per-call work is large enough for threads to pay off.

#[cfg(feature = "rand")]
use std::hint::black_box;

use criterion::{criterion_group, criterion_main, BenchmarkId, Criterion};
use kalman_filters::{CubatureKalmanFilterBuilder, NonlinearSystem, UnscentedKalmanFilterBuilder};
#[cfg(feature = "rand")]
use kalman_filters::{EnsembleKalmanFilterBuilder, ParticleFilterBuilder};

const DT: f64 = 0.1;
const NS: &[usize] = &[4, 12, 32];
#[cfg(feature = "rand")]
const PARTICLES: &[usize] = &[100, 1_000, 10_000, 100_000];
#[cfg(feature = "rand")]
const MEMBERS: &[usize] = &[50, 100, 500, 2_000];
const COSTLY_SUBSTEPS: usize = 200;

fn fx(x: &[f64], substeps: usize) -> Vec<f64> {
    let mut out = x.to_vec();
    let h = DT / substeps as f64;
    for _ in 0..substeps {
        for a in 0..x.len() / 2 {
            out[2 * a] += h * out[2 * a + 1];
        }
    }
    out
}

fn hx(x: &[f64]) -> Vec<f64> {
    (0..x.len() / 2).map(|a| x[2 * a]).collect()
}

fn eye(k: usize, s: f64) -> Vec<f64> {
    let mut a = vec![0.0; k * k];
    for i in 0..k {
        a[i * k + i] = s;
    }
    a
}

#[derive(Clone)]
struct Cv {
    n: usize,
    substeps: usize,
}

impl NonlinearSystem<f64> for Cv {
    fn state_transition(&self, s: &[f64], _: Option<&[f64]>, _: f64) -> Vec<f64> {
        fx(s, self.substeps)
    }
    fn measurement(&self, s: &[f64]) -> Vec<f64> {
        hx(s)
    }
    fn state_jacobian(&self, _: &[f64], _: Option<&[f64]>, _: f64) -> Vec<f64> {
        unreachable!()
    }
    fn measurement_jacobian(&self, _: &[f64]) -> Vec<f64> {
        unreachable!()
    }
    fn state_dim(&self) -> usize {
        self.n
    }
    fn measurement_dim(&self) -> usize {
        self.n / 2
    }
}

fn models() -> [(&'static str, usize); 2] {
    [("cheap", 1), ("costly", COSTLY_SUBSTEPS)]
}

#[cfg(feature = "rand")]
fn particle(c: &mut Criterion) {
    let n = 4;
    for (label, sub) in models() {
        let mut g = c.benchmark_group(format!("pf/{label}"));
        for &np in PARTICLES {
            let mut pf = ParticleFilterBuilder::new(n, np)
                .initial_mean(vec![0.0; n])
                .initial_std(vec![1.0; n])
                .process_noise_std(vec![0.03; n])
                .measurement_noise_std(vec![0.3; n / 2])
                .dt(DT)
                .ess_threshold(0.0) // never resample inside update
                .build()
                .unwrap();
            let z = vec![1.0; n / 2];
            g.bench_with_input(BenchmarkId::new("predict", np), &np, |b, _| {
                b.iter(|| pf.predict(|x, _| fx(x, sub)))
            });
            g.bench_with_input(BenchmarkId::new("predict_par", np), &np, |b, _| {
                b.iter(|| pf.predict_par(|x, _| fx(x, sub)))
            });
            if sub == 1 {
                g.bench_with_input(BenchmarkId::new("update_gaussian", np), &np, |b, _| {
                    b.iter(|| pf.update_gaussian(&z, hx).unwrap())
                });
                g.bench_with_input(BenchmarkId::new("update_gaussian_par", np), &np, |b, _| {
                    b.iter(|| pf.update_gaussian_par(&z, hx).unwrap())
                });
                g.bench_with_input(BenchmarkId::new("resample", np), &np, |b, _| {
                    b.iter(|| pf.resample().unwrap())
                });
                g.bench_with_input(BenchmarkId::new("mean", np), &np, |b, _| {
                    b.iter(|| black_box(pf.mean()))
                });
            }
        }
        g.finish();
    }
}

#[cfg(feature = "rand")]
fn ensemble(c: &mut Criterion) {
    for (label, sub) in models() {
        let mut g = c.benchmark_group(format!("enkf/{label}"));
        g.sample_size(30);
        for &n in NS {
            for &ms in MEMBERS {
                let mut f = EnsembleKalmanFilterBuilder::new(Cv { n, substeps: sub })
                    .initial_mean(vec![0.0; n])
                    .initial_spread(vec![1.0; n])
                    .ensemble_size(ms)
                    .process_noise(eye(n, 1e-3))
                    .measurement_noise(eye(n / 2, 0.1))
                    .dt(DT)
                    // No inflation: forecasts are timed back to back without
                    // updates, and 5% inflation per call would overflow.
                    .inflation_factor(1.0)
                    .build()
                    .unwrap();
                let z = vec![1.0; n / 2];
                let id = format!("n{n}/m{ms}");
                g.bench_function(BenchmarkId::new("forecast", &id), |b| {
                    b.iter(|| f.forecast())
                });
                g.bench_function(BenchmarkId::new("forecast_par", &id), |b| {
                    b.iter(|| f.forecast_par())
                });
                if sub == 1 {
                    g.bench_function(BenchmarkId::new("update", &id), |b| {
                        b.iter(|| f.update(&z).unwrap())
                    });
                    g.bench_function(BenchmarkId::new("update_par", &id), |b| {
                        b.iter(|| f.update_par(&z).unwrap())
                    });
                }
            }
        }
        g.finish();
    }
}

fn sigma(c: &mut Criterion) {
    for (label, sub) in models() {
        let mut g = c.benchmark_group(format!("sigma/{label}"));
        for &n in NS {
            let m = n / 2;
            let z = vec![1.0; m];
            let mut u = UnscentedKalmanFilterBuilder::new(Cv { n, substeps: sub })
                .initial_state(vec![0.0; n])
                .initial_covariance(eye(n, 1.0))
                .process_noise(eye(n, 1e-3))
                .measurement_noise(eye(m, 0.1))
                .dt(DT)
                .alpha(0.1)
                .beta(2.0)
                .kappa(0.0)
                .build()
                .unwrap();
            g.bench_with_input(BenchmarkId::new("ukf_step", n), &n, |b, _| {
                b.iter(|| {
                    u.predict().unwrap();
                    u.update(&z).unwrap();
                })
            });
            g.bench_with_input(BenchmarkId::new("ukf_step_par", n), &n, |b, _| {
                b.iter(|| {
                    u.predict_par().unwrap();
                    u.update_par(&z).unwrap();
                })
            });
            let mut ck = CubatureKalmanFilterBuilder::new(Cv { n, substeps: sub })
                .initial_state(vec![0.0; n])
                .initial_covariance(eye(n, 1.0))
                .process_noise(eye(n, 1e-3))
                .measurement_noise(eye(m, 0.1))
                .dt(DT)
                .build()
                .unwrap();
            g.bench_with_input(BenchmarkId::new("ckf_step", n), &n, |b, _| {
                b.iter(|| {
                    ck.predict().unwrap();
                    ck.update(&z).unwrap();
                })
            });
            g.bench_with_input(BenchmarkId::new("ckf_step_par", n), &n, |b, _| {
                b.iter(|| {
                    ck.predict_par().unwrap();
                    ck.update_par(&z).unwrap();
                })
            });
        }
        g.finish();
    }
}

#[cfg(feature = "rand")]
criterion_group! {
    name = benches;
    config = Criterion::default()
        .warm_up_time(std::time::Duration::from_millis(500))
        .measurement_time(std::time::Duration::from_secs(2));
    targets = particle, ensemble, sigma
}
#[cfg(not(feature = "rand"))]
criterion_group! {
    name = benches;
    config = Criterion::default()
        .warm_up_time(std::time::Duration::from_millis(500))
        .measurement_time(std::time::Duration::from_secs(2));
    targets = sigma
}
criterion_main!(benches);
