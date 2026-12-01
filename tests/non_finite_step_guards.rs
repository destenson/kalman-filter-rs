//! Steps that can't return an error in 1.x skip a non-finite result instead
//! of committing it, the particle filter rejects a NaN likelihood, and EnKF
//! inflation keeps the forecast mean.
#![allow(deprecated)]

use kalman_filters::{EnsembleKalmanFilter, ExtendedKalmanFilter, NonlinearSystem, ParticleFilter};

/// A 1-D system whose transition returns NaN once `x` exceeds a threshold.
struct Blowup;

impl NonlinearSystem<f64> for Blowup {
    fn state_transition(&self, state: &[f64], _: Option<&[f64]>, _: f64) -> Vec<f64> {
        if state[0] > 0.5 {
            vec![f64::NAN]
        } else {
            vec![state[0] + 1.0]
        }
    }
    fn measurement(&self, state: &[f64]) -> Vec<f64> {
        state.to_vec()
    }
    fn state_jacobian(&self, _: &[f64], _: Option<&[f64]>, _: f64) -> Vec<f64> {
        vec![1.0]
    }
    fn measurement_jacobian(&self, _: &[f64]) -> Vec<f64> {
        vec![1.0]
    }
    fn state_dim(&self) -> usize {
        1
    }
    fn measurement_dim(&self) -> usize {
        1
    }
}

#[test]
fn ekf_predict_skips_a_non_finite_step() {
    let mut ekf =
        ExtendedKalmanFilter::new(Blowup, vec![1.0], vec![1.0], vec![0.1], vec![0.1], 1.0).unwrap();
    ekf.predict();
    assert_eq!(ekf.x, vec![1.0]);
    assert_eq!(ekf.P, vec![1.0]);
}

#[test]
fn ekf_predict_still_applies_a_finite_step() {
    let mut ekf =
        ExtendedKalmanFilter::new(Blowup, vec![0.0], vec![1.0], vec![0.1], vec![0.1], 1.0).unwrap();
    ekf.predict();
    assert_eq!(ekf.x, vec![1.0]);
    assert!((ekf.P[0] - 1.1).abs() < 1e-12);
}

#[test]
fn enkf_forecast_skips_a_non_finite_ensemble() {
    let mut enkf =
        EnsembleKalmanFilter::new(Blowup, vec![10.0], vec![0.1], 8, vec![0.1], vec![0.1], 1.0)
            .unwrap();
    let before = enkf.ensemble.clone();
    enkf.forecast();
    assert_eq!(enkf.ensemble, before);
}

fn particle_filter() -> ParticleFilter<f64> {
    ParticleFilter::new(1, 16, vec![0.0], vec![1.0], vec![0.1], vec![0.1], 1.0).unwrap()
}

#[test]
fn particle_predict_skips_a_non_finite_state() {
    let mut pf = particle_filter();
    let before: Vec<Vec<f64>> = pf.particles.iter().map(|p| p.state.clone()).collect();
    pf.predict(|_, _| vec![f64::INFINITY]);
    let after: Vec<Vec<f64>> = pf.particles.iter().map(|p| p.state.clone()).collect();
    assert_eq!(after, before);
}

#[test]
fn particle_update_rejects_a_nan_likelihood() {
    let mut pf = particle_filter();
    let before: Vec<f64> = pf.particles.iter().map(|p| p.weight).collect();
    let err = pf.update(&[0.0], |_, _| f64::NAN).unwrap_err();
    assert!(matches!(
        err,
        kalman_filters::KalmanError::FilterDivergence(_)
    ));
    let after: Vec<f64> = pf.particles.iter().map(|p| p.weight).collect();
    assert_eq!(after, before);
    assert!(after.iter().all(|w| w.is_finite()));
}

#[test]
fn particle_update_with_zero_likelihood_everywhere_gives_uniform_weights() {
    let mut pf = particle_filter();
    pf.update(&[0.0], |_, _| 0.0).unwrap();
    let w = 1.0 / pf.particles.len() as f64;
    assert!(pf.particles.iter().all(|p| (p.weight - w).abs() < 1e-12));
}

/// A 1-D model that translates every member by +100.
struct Shift;

impl NonlinearSystem<f64> for Shift {
    fn state_transition(&self, state: &[f64], _: Option<&[f64]>, _: f64) -> Vec<f64> {
        vec![state[0] + 100.0]
    }
    fn measurement(&self, state: &[f64]) -> Vec<f64> {
        state.to_vec()
    }
    fn state_jacobian(&self, _: &[f64], _: Option<&[f64]>, _: f64) -> Vec<f64> {
        vec![1.0]
    }
    fn measurement_jacobian(&self, _: &[f64]) -> Vec<f64> {
        vec![1.0]
    }
    fn state_dim(&self) -> usize {
        1
    }
    fn measurement_dim(&self) -> usize {
        1
    }
}

/// DES-170: inflation widens the spread around the forecast mean and does
/// not move the mean.
#[test]
fn enkf_inflation_keeps_the_forecast_mean() {
    let mut enkf =
        EnsembleKalmanFilter::new(Shift, vec![0.0], vec![1.0], 32, vec![0.1], vec![0.1], 1.0)
            .unwrap();
    enkf.set_inflation(1.5);
    let before = enkf.compute_statistics();
    enkf.forecast();
    let after = enkf.compute_statistics();
    assert!((after.mean[0] - (before.mean[0] + 100.0)).abs() < 1e-9);
    assert!((after.spread[0] - 1.5 * before.spread[0]).abs() < 1e-9);
}
