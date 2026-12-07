//! Particle and ensemble filters built with a seed give the same results on
//! every run, in their serial and `_par` methods alike.

#![cfg(feature = "rand")]

use kalman_filters::{
    EnsembleKalmanFilter, EnsembleKalmanFilterBuilder, NonlinearSystem, ParticleFilter,
    ParticleFilterBuilder, ResamplingStrategy,
};

const DT: f64 = 0.1;

/// A pendulum: angle and angular velocity, measuring the angle's sine.
#[derive(Clone)]
struct Pendulum;

impl NonlinearSystem<f64> for Pendulum {
    fn state_transition(&self, s: &[f64], _: Option<&[f64]>, dt: f64) -> Vec<f64> {
        vec![s[0] + dt * s[1], s[1] - dt * 9.81 * s[0].sin()]
    }
    fn measurement(&self, s: &[f64]) -> Vec<f64> {
        vec![s[0].sin()]
    }
    fn state_jacobian(&self, _: &[f64], _: Option<&[f64]>, _: f64) -> Vec<f64> {
        unreachable!("not used by the ensemble filter")
    }
    fn measurement_jacobian(&self, _: &[f64]) -> Vec<f64> {
        unreachable!("not used by the ensemble filter")
    }
    fn state_dim(&self) -> usize {
        2
    }
    fn measurement_dim(&self) -> usize {
        1
    }
}

fn motion(s: &[f64], dt: f64) -> Vec<f64> {
    Pendulum.state_transition(s, None, dt)
}

/// 1000 particles: several chunks of the seeded predict step.
fn particle_builder(strategy: ResamplingStrategy) -> ParticleFilterBuilder<f64> {
    ParticleFilterBuilder::new(2, 1000)
        .initial_mean(vec![0.3, 0.0])
        .initial_std(vec![0.2, 0.1])
        .process_noise_std(vec![0.01, 0.02])
        .measurement_noise_std(vec![0.1])
        .resampling_strategy(strategy)
        // Resample after every update, so every strategy's draws are used.
        .ess_threshold(1001.0)
        .dt(DT)
}

fn particle_bits(pf: &ParticleFilter<f64>) -> Vec<u64> {
    pf.particles
        .iter()
        .flat_map(|p| p.state.iter().chain([&p.weight]))
        .map(|v| v.to_bits())
        .collect()
}

/// Run ten predict and update steps, returning the particles after each.
fn run_particle(pf: &mut ParticleFilter<f64>) -> Vec<Vec<u64>> {
    let mut out = vec![particle_bits(pf)];
    for k in 0..10 {
        pf.predict(motion);
        pf.update_gaussian(&[(0.3 * k as f64).sin()], |s| vec![s[0].sin()])
            .unwrap();
        out.push(particle_bits(pf));
    }
    out
}

const STRATEGIES: [ResamplingStrategy; 4] = [
    ResamplingStrategy::Multinomial,
    ResamplingStrategy::Systematic,
    ResamplingStrategy::Stratified,
    ResamplingStrategy::Residual,
];

#[test]
fn particle_filter_same_seed_same_run() {
    for strategy in STRATEGIES {
        let mut a = particle_builder(strategy).seed(7).build().unwrap();
        let mut b = particle_builder(strategy).seed(7).build().unwrap();
        assert_eq!(run_particle(&mut a), run_particle(&mut b), "{strategy:?}");
    }
}

#[test]
fn particle_filter_different_seed_different_run() {
    let mut a = particle_builder(ResamplingStrategy::Systematic)
        .seed(7)
        .build()
        .unwrap();
    let mut b = particle_builder(ResamplingStrategy::Systematic)
        .seed(8)
        .build()
        .unwrap();
    assert_ne!(particle_bits(&a), particle_bits(&b));
    a.predict(motion);
    b.predict(motion);
    assert_ne!(particle_bits(&a), particle_bits(&b));
}

#[test]
fn particle_filter_unseeded_runs_differ() {
    let a = particle_builder(ResamplingStrategy::Systematic)
        .build()
        .unwrap();
    let b = particle_builder(ResamplingStrategy::Systematic)
        .build()
        .unwrap();
    assert_ne!(particle_bits(&a), particle_bits(&b));
}

fn ensemble_builder() -> EnsembleKalmanFilterBuilder<f64, Pendulum> {
    EnsembleKalmanFilterBuilder::new(Pendulum)
        .initial_mean(vec![0.3, 0.0])
        .initial_spread(vec![0.2, 0.1])
        .ensemble_size(300)
        .process_noise(vec![1e-4, 0.0, 0.0, 1e-4])
        .measurement_noise(vec![0.01])
        .dt(DT)
}

fn ensemble_bits(enkf: &EnsembleKalmanFilter<f64, Pendulum>) -> Vec<u64> {
    enkf.ensemble.iter().map(|v| v.to_bits()).collect()
}

fn run_ensemble(enkf: &mut EnsembleKalmanFilter<f64, Pendulum>) -> Vec<Vec<u64>> {
    let mut out = vec![ensemble_bits(enkf)];
    for k in 0..10 {
        enkf.forecast();
        enkf.update(&[(0.3 * k as f64).sin()]).unwrap();
        out.push(ensemble_bits(enkf));
    }
    out
}

#[test]
fn ensemble_filter_same_seed_same_run() {
    let mut a = ensemble_builder().seed(11).build().unwrap();
    let mut b = ensemble_builder().seed(11).build().unwrap();
    assert_eq!(run_ensemble(&mut a), run_ensemble(&mut b));
}

#[test]
fn ensemble_filter_different_seed_different_run() {
    let a = ensemble_builder().seed(11).build().unwrap();
    let b = ensemble_builder().seed(12).build().unwrap();
    assert_ne!(ensemble_bits(&a), ensemble_bits(&b));
}

#[cfg(feature = "chacha")]
mod chacha {
    use super::*;

    #[test]
    fn particle_filter_same_chacha_seed_same_run() {
        for strategy in STRATEGIES {
            let mut a = particle_builder(strategy).seed_chacha(7).build().unwrap();
            let mut b = particle_builder(strategy).seed_chacha(7).build().unwrap();
            assert_eq!(run_particle(&mut a), run_particle(&mut b), "{strategy:?}");
        }
    }

    #[test]
    fn chacha_seed_differs_from_std_seed() {
        let a = particle_builder(ResamplingStrategy::Systematic)
            .seed(7)
            .build()
            .unwrap();
        let b = particle_builder(ResamplingStrategy::Systematic)
            .seed_chacha(7)
            .build()
            .unwrap();
        assert_ne!(particle_bits(&a), particle_bits(&b));
    }

    #[test]
    fn ensemble_filter_same_chacha_seed_same_run() {
        let mut a = ensemble_builder().seed_chacha(11).build().unwrap();
        let mut b = ensemble_builder().seed_chacha(11).build().unwrap();
        assert_eq!(run_ensemble(&mut a), run_ensemble(&mut b));
    }
}

/// The seeded `_par` methods give the same results as the serial methods,
/// with any number of threads. The parallel filters get a budget of zero, so
/// the second call of each step runs on the thread pool, and later calls do
/// whenever that is faster.
#[cfg(feature = "parallel")]
mod parallel {
    use super::*;
    use kalman_filters::ParallelTuning;
    use std::time::Duration;

    fn run_particle_par(pf: &mut ParticleFilter<f64>) -> Vec<Vec<u64>> {
        pf.parallel_tuning = ParallelTuning::new(Duration::ZERO);
        let mut out = vec![particle_bits(pf)];
        for k in 0..10 {
            pf.predict_par(motion);
            pf.update_gaussian_par(&[(0.3 * k as f64).sin()], |s| vec![s[0].sin()])
                .unwrap();
            out.push(particle_bits(pf));
        }
        out
    }

    fn run_ensemble_par(enkf: &mut EnsembleKalmanFilter<f64, Pendulum>) -> Vec<Vec<u64>> {
        enkf.parallel_tuning = ParallelTuning::new(Duration::ZERO);
        let mut out = vec![ensemble_bits(enkf)];
        for k in 0..10 {
            enkf.forecast_par();
            enkf.update_par(&[(0.3 * k as f64).sin()]).unwrap();
            out.push(ensemble_bits(enkf));
        }
        out
    }

    fn pool(threads: usize) -> rayon::ThreadPool {
        rayon::ThreadPoolBuilder::new()
            .num_threads(threads)
            .build()
            .unwrap()
    }

    #[test]
    fn seeded_particle_par_matches_serial() {
        for strategy in STRATEGIES {
            let serial = run_particle(&mut particle_builder(strategy).seed(3).build().unwrap());
            for threads in [2, 3, 8] {
                let par = pool(threads).install(|| {
                    run_particle_par(&mut particle_builder(strategy).seed(3).build().unwrap())
                });
                assert_eq!(serial, par, "{strategy:?}, {threads} threads");
            }
        }
    }

    #[test]
    fn seeded_ensemble_par_matches_serial() {
        let serial = run_ensemble(&mut ensemble_builder().seed(5).build().unwrap());
        for threads in [2, 3, 8] {
            let par = pool(threads)
                .install(|| run_ensemble_par(&mut ensemble_builder().seed(5).build().unwrap()));
            assert_eq!(serial, par, "{threads} threads");
        }
    }
}
