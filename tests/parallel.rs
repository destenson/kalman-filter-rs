//! The `_par` methods of the `parallel` feature give the same results as
//! their serial counterparts. Where the serial method draws random noise, the
//! noise is turned off so the two can be compared exactly. The parallel
//! filters get a budget of zero, so the second call of each step runs on the
//! thread pool, and later calls do whenever that is faster.
#![cfg(feature = "parallel")]

use std::time::Duration;

use kalman_filters::{
    CubatureKalmanFilterBuilder, KalmanError, NonlinearSystem, ParallelTuning,
    UnscentedKalmanFilterBuilder,
};
#[cfg(feature = "rand")]
use kalman_filters::{
    EnsembleKalmanFilter, EnsembleKalmanFilterBuilder, ParticleFilter, ParticleFilterBuilder,
};

const DT: f64 = 0.1;

/// A nonlinear model with `n` states and `n / 2` measurements.
#[derive(Clone)]
struct Pendulums {
    n: usize,
}

impl NonlinearSystem<f64> for Pendulums {
    fn state_transition(&self, s: &[f64], _: Option<&[f64]>, dt: f64) -> Vec<f64> {
        let mut out = s.to_vec();
        for a in 0..self.n / 2 {
            out[2 * a] = s[2 * a] + dt * s[2 * a + 1];
            out[2 * a + 1] = s[2 * a + 1] - dt * 9.81 * s[2 * a].sin();
        }
        out
    }
    fn measurement(&self, s: &[f64]) -> Vec<f64> {
        (0..self.n / 2).map(|a| s[2 * a].sin()).collect()
    }
    fn state_jacobian(&self, _: &[f64], _: Option<&[f64]>, _: f64) -> Vec<f64> {
        unreachable!("not used by the sigma-point and ensemble filters")
    }
    fn measurement_jacobian(&self, _: &[f64]) -> Vec<f64> {
        unreachable!("not used by the sigma-point and ensemble filters")
    }
    fn state_dim(&self) -> usize {
        self.n
    }
    fn measurement_dim(&self) -> usize {
        self.n / 2
    }
}

fn diag(k: usize, v: f64) -> Vec<f64> {
    let mut a = vec![0.0; k * k];
    for i in 0..k {
        a[i * k + i] = v;
    }
    a
}

fn initial_state(n: usize) -> Vec<f64> {
    (0..n).map(|i| 0.1 * (i as f64 + 1.0)).collect()
}

fn measurement(m: usize, step: usize) -> Vec<f64> {
    (0..m).map(|a| (0.05 * (step + a) as f64).sin()).collect()
}

#[test]
fn ukf_par_matches_serial() {
    for n in [2, 4, 12] {
        let build = || {
            UnscentedKalmanFilterBuilder::new(Pendulums { n })
                .initial_state(initial_state(n))
                .initial_covariance(diag(n, 0.5))
                .process_noise(diag(n, 1e-3))
                .measurement_noise(diag(n / 2, 0.1))
                .dt(DT)
                .build()
                .unwrap()
        };
        let (mut serial, mut par) = (build(), build());
        par.parallel_tuning = ParallelTuning::new(Duration::ZERO);
        for step in 0..20 {
            serial.predict().unwrap();
            par.predict_par().unwrap();
            let z = measurement(n / 2, step);
            serial.update(&z).unwrap();
            par.update_par(&z).unwrap();
            assert_eq!(serial.state(), par.state());
            assert_eq!(serial.covariance(), par.covariance());
        }
        let wrong = vec![0.0; n / 2 + 1];
        assert!(matches!(
            par.update_par(&wrong),
            Err(KalmanError::DimensionMismatch { .. })
        ));
    }
}

#[test]
fn ckf_par_matches_serial() {
    for n in [2, 4, 12] {
        let build = || {
            CubatureKalmanFilterBuilder::new(Pendulums { n })
                .initial_state(initial_state(n))
                .initial_covariance(diag(n, 0.5))
                .process_noise(diag(n, 1e-3))
                .measurement_noise(diag(n / 2, 0.1))
                .dt(DT)
                .build()
                .unwrap()
        };
        let (mut serial, mut par) = (build(), build());
        par.parallel_tuning = ParallelTuning::new(Duration::ZERO);
        for step in 0..20 {
            serial.predict().unwrap();
            par.predict_par().unwrap();
            let z = measurement(n / 2, step);
            serial.update(&z).unwrap();
            par.update_par(&z).unwrap();
            assert_eq!(serial.state(), par.state());
            assert_eq!(serial.covariance(), par.covariance());
        }
        let wrong = vec![0.0; n / 2 + 1];
        assert!(matches!(
            par.update_par(&wrong),
            Err(KalmanError::DimensionMismatch { .. })
        ));
    }
}

#[cfg(feature = "rand")]
/// Two ensemble filters with the same members. With zero measurement noise
/// the update perturbs no observation, so it is deterministic.
fn enkf_pair(
    n: usize,
    size: usize,
) -> (
    EnsembleKalmanFilter<f64, Pendulums>,
    EnsembleKalmanFilter<f64, Pendulums>,
) {
    let mut serial = EnsembleKalmanFilterBuilder::new(Pendulums { n })
        .initial_mean(initial_state(n))
        .initial_spread(vec![0.3; n])
        .ensemble_size(size)
        .process_noise(diag(n, 1e-3))
        .measurement_noise(diag(n / 2, 0.1))
        .dt(DT)
        .build()
        .unwrap();
    serial.R = vec![0.0; (n / 2) * (n / 2)];
    let mut par = EnsembleKalmanFilterBuilder::new(Pendulums { n })
        .initial_mean(initial_state(n))
        .initial_spread(vec![0.3; n])
        .ensemble_size(size)
        .process_noise(diag(n, 1e-3))
        .measurement_noise(diag(n / 2, 0.1))
        .dt(DT)
        .build()
        .unwrap();
    par.R = serial.R.clone();
    par.ensemble = serial.ensemble.clone();
    par.parallel_tuning = ParallelTuning::new(Duration::ZERO);
    (serial, par)
}

#[cfg(feature = "rand")]
#[test]
fn enkf_forecast_par_matches_serial() {
    for (n, size) in [(2, 10), (4, 50), (12, 200)] {
        let (mut serial, mut par) = enkf_pair(n, size);
        for _ in 0..10 {
            serial.forecast();
            par.forecast_par();
            assert_eq!(serial.ensemble, par.ensemble);
        }
    }
}

#[cfg(feature = "rand")]
#[test]
fn enkf_update_par_matches_serial() {
    for (n, size) in [(2, 10), (4, 50), (12, 200)] {
        let (mut serial, mut par) = enkf_pair(n, size);
        for step in 0..5 {
            serial.forecast();
            par.forecast_par();
            let z = measurement(n / 2, step);
            serial.update(&z).unwrap();
            par.update_par(&z).unwrap();
            assert_eq!(serial.ensemble, par.ensemble);
        }
    }
}

#[cfg(feature = "rand")]
#[test]
fn enkf_update_localized_par_matches_serial() {
    let (n, size) = (12, 100);
    let (mut serial, mut par) = enkf_pair(n, size);
    serial.localization_radius = 4.0;
    par.localization_radius = 4.0;
    let state_positions: Vec<f64> = (0..n).map(|i| (i / 2) as f64).collect();
    let observation_positions: Vec<f64> = (0..n / 2).map(|a| a as f64).collect();
    for step in 0..5 {
        serial.forecast();
        par.forecast_par();
        let z = measurement(n / 2, step);
        serial
            .update_localized(&z, &state_positions, &observation_positions)
            .unwrap();
        par.update_localized_par(&z, &state_positions, &observation_positions)
            .unwrap();
        assert_eq!(serial.ensemble, par.ensemble);
    }
    assert!(matches!(
        par.update_localized_par(&[0.0; 6], &[0.0; 3], &observation_positions),
        Err(KalmanError::DimensionMismatch { .. })
    ));
}

#[cfg(feature = "rand")]
/// Two particle filters with the same particles and no process noise, so
/// that `predict` is deterministic.
fn pf_pair(n: usize, count: usize) -> (ParticleFilter<f64>, ParticleFilter<f64>) {
    let build = || {
        ParticleFilterBuilder::new(n, count)
            .initial_mean(initial_state(n))
            .initial_std(vec![0.3; n])
            .process_noise_std(vec![0.0; n])
            .measurement_noise_std(vec![0.2; n / 2])
            .dt(DT)
            // Never resample, since resampling draws random numbers.
            .ess_threshold(0.0)
            .build()
            .unwrap()
    };
    let serial = build();
    let mut par = build();
    par.particles = serial.particles.clone();
    par.parallel_tuning = ParallelTuning::new(Duration::ZERO);
    (serial, par)
}

#[cfg(feature = "rand")]
fn assert_same_particles(a: &ParticleFilter<f64>, b: &ParticleFilter<f64>) {
    for (p, q) in a.particles.iter().zip(&b.particles) {
        assert_eq!(p.state, q.state);
        assert_eq!(p.weight, q.weight);
        assert_eq!(p.log_weight, q.log_weight);
    }
}

#[cfg(feature = "rand")]
#[test]
fn pf_par_matches_serial() {
    let n = 4;
    let model = Pendulums { n };
    let (mut serial, mut par) = pf_pair(n, 500);
    for step in 0..10 {
        serial.predict(|s, dt| model.state_transition(s, None, dt));
        par.predict_par(|s, dt| model.state_transition(s, None, dt));
        assert_same_particles(&serial, &par);

        let z = measurement(n / 2, step);
        if step % 2 == 0 {
            serial
                .update_gaussian(&z, |s| model.measurement(s))
                .unwrap();
            par.update_gaussian_par(&z, |s| model.measurement(s))
                .unwrap();
        } else {
            let likelihood = |s: &[f64], z: &[f64]| {
                let h = model.measurement(s);
                let d: f64 = h.iter().zip(z).map(|(h, z)| (h - z).powi(2)).sum();
                (-d).exp()
            };
            serial.update(&z, likelihood).unwrap();
            par.update_par(&z, likelihood).unwrap();
        }
        assert_same_particles(&serial, &par);
    }
}

#[cfg(feature = "rand")]
#[test]
fn pf_predict_par_adds_process_noise() {
    let n = 2;
    let mut pf = ParticleFilterBuilder::new(n, 2000)
        .initial_mean(vec![0.0; n])
        .initial_std(vec![1e-9; n])
        .process_noise_std(vec![0.5, 0.0])
        .measurement_noise_std(vec![0.2])
        .dt(DT)
        .parallel_budget(Duration::ZERO)
        .build()
        .unwrap();
    // The first call runs serially to time the step; the second uses the pool.
    pf.predict_par(|s, _| s.to_vec());
    let before: Vec<Vec<f64>> = pf.particles.iter().map(|p| p.state.clone()).collect();
    pf.predict_par(|s, _| s.to_vec());
    let moves: Vec<f64> = pf
        .particles
        .iter()
        .zip(&before)
        .map(|(p, b)| p.state[0] - b[0])
        .collect();
    let mean = moves.iter().sum::<f64>() / moves.len() as f64;
    let var = moves.iter().map(|d| (d - mean).powi(2)).sum::<f64>() / moves.len() as f64;
    assert!(mean.abs() < 0.05, "mean of the noise {mean}");
    assert!(
        (var.sqrt() - 0.5).abs() < 0.05,
        "std of the noise {}",
        var.sqrt()
    );
    // The component with zero noise is unchanged.
    for (p, b) in pf.particles.iter().zip(&before) {
        assert_eq!(p.state[1], b[1]);
    }
}

#[cfg(feature = "rand")]
#[test]
fn pf_par_errors_match_serial() {
    let n = 4;
    let (mut serial, mut par) = pf_pair(n, 50);

    // A NaN likelihood leaves the weights unchanged.
    assert!(matches!(
        par.update_par(&[0.0, 0.0], |_, _| f64::NAN),
        Err(KalmanError::FilterDivergence(_))
    ));
    assert_same_particles(&serial, &par);

    // A prediction of the wrong length.
    let wrong = |s: &[f64]| vec![s[0]];
    assert!(matches!(
        serial.update_gaussian(&[0.0, 0.0], wrong),
        Err(KalmanError::DimensionMismatch { .. })
    ));
    assert!(matches!(
        par.update_gaussian_par(&[0.0, 0.0], wrong),
        Err(KalmanError::DimensionMismatch { .. })
    ));
    // A measurement of the wrong length.
    assert!(matches!(
        par.update_gaussian_par(&[0.0], |s| vec![s[0], s[2]]),
        Err(KalmanError::DimensionMismatch { .. })
    ));
    assert_same_particles(&serial, &par);

    // With the strict feature, a non-finite prediction is not committed.
    if cfg!(feature = "strict") {
        par.predict_par(|_, _| vec![f64::NAN; n]);
        assert_same_particles(&serial, &par);
    }
}

#[cfg(feature = "rand")]
/// Whether a `predict_par` call ran any of the motion model off the calling
/// thread.
fn used_other_threads(pf: &mut ParticleFilter<f64>) -> bool {
    use std::sync::atomic::{AtomicBool, Ordering};
    let caller = std::thread::current().id();
    let other = AtomicBool::new(false);
    pf.predict_par(|s, _| {
        if std::thread::current().id() != caller {
            other.store(true, Ordering::Relaxed);
        }
        s.to_vec()
    });
    other.into_inner()
}

#[cfg(feature = "rand")]
#[test]
fn par_methods_use_the_pool_only_above_the_budget() {
    let build = |count: usize, budget: Option<Duration>| {
        let mut builder = ParticleFilterBuilder::new(2, count)
            .initial_mean(vec![0.0; 2])
            .initial_std(vec![1.0; 2])
            .process_noise_std(vec![0.0; 2])
            .measurement_noise_std(vec![0.2])
            .dt(DT);
        if let Some(budget) = budget {
            builder = builder.parallel_budget(budget);
        }
        builder.build().unwrap()
    };
    let pool = rayon::current_num_threads() > 1;

    // The first call is timed serially; the step exceeds a zero budget, so
    // the second call is timed on the pool.
    let mut cheap_budget = build(2000, Some(Duration::ZERO));
    assert!(!used_other_threads(&mut cheap_budget));
    let later: Vec<bool> = (0..10)
        .map(|_| used_other_threads(&mut cheap_budget))
        .collect();
    assert_eq!(later.iter().any(|&u| u), pool);

    // A step can never exceed the largest budget.
    let mut no_budget = build(2000, Some(Duration::MAX));
    assert!((0..10).all(|_| !used_other_threads(&mut no_budget)));

    // Copying 10 two-element states is far below the default budget, even
    // in an unoptimised build.
    let mut default = build(10, None);
    assert!((0..10).all(|_| !used_other_threads(&mut default)));
}
