//! `predict_dt` and `forecast_dt`: a step with `dt` for one call gives the
//! same result as `predict` on a filter built with that `dt`, leaves the
//! stored `dt` unchanged, and a `dt` that is not finite and greater than
//! zero is rejected with `InvalidParameter` without changing the filter.

use kalman_filters::information::ExtendedInformationFilter;
use kalman_filters::{
    CubatureKalmanFilter, CubatureKalmanFilterBuilder, ExtendedKalmanFilter,
    ExtendedKalmanFilterBuilder, KalmanError, KalmanResult, NonlinearSystem, UnscentedKalmanFilter,
    UnscentedKalmanFilterBuilder,
};

const STORED: f64 = 0.1;
const CALL: f64 = 0.37;
const BAD: [f64; 5] = [0.0, -0.1, f64::NAN, f64::INFINITY, f64::NEG_INFINITY];

/// A pendulum-like nonlinear model, so `dt` reaches both the transition and
/// the Jacobian.
#[derive(Clone)]
struct Pendulum;
impl NonlinearSystem<f64> for Pendulum {
    fn state_transition(&self, x: &[f64], _: Option<&[f64]>, dt: f64) -> Vec<f64> {
        vec![x[0] + dt * x[1], x[1] - dt * x[0].sin()]
    }
    fn measurement(&self, x: &[f64]) -> Vec<f64> {
        vec![x[0]]
    }
    fn state_jacobian(&self, x: &[f64], _: Option<&[f64]>, dt: f64) -> Vec<f64> {
        vec![1.0, dt, -dt * x[0].cos(), 1.0]
    }
    fn measurement_jacobian(&self, _: &[f64]) -> Vec<f64> {
        vec![1.0, 0.0]
    }
    fn state_dim(&self) -> usize {
        2
    }
    fn measurement_dim(&self) -> usize {
        1
    }
}

const X0: [f64; 2] = [0.4, -0.2];
const P0: [f64; 4] = [0.5, 0.1, 0.1, 0.3];
const Q: [f64; 4] = [0.01, 0.0, 0.0, 0.02];
const R: [f64; 1] = [0.1];

fn assert_invalid(r: KalmanResult<()>) {
    assert!(matches!(r, Err(KalmanError::InvalidParameter(_))), "{r:?}");
}

fn ekf(dt: f64) -> ExtendedKalmanFilter<f64, Pendulum> {
    ExtendedKalmanFilterBuilder::new(Pendulum)
        .initial_state(X0.to_vec())
        .initial_covariance(P0.to_vec())
        .process_noise(Q.to_vec())
        .measurement_noise(R.to_vec())
        .dt(dt)
        .build()
        .unwrap()
}

fn ukf(dt: f64) -> UnscentedKalmanFilter<f64, Pendulum> {
    UnscentedKalmanFilterBuilder::new(Pendulum)
        .initial_state(X0.to_vec())
        .initial_covariance(P0.to_vec())
        .process_noise(Q.to_vec())
        .measurement_noise(R.to_vec())
        .dt(dt)
        .build()
        .unwrap()
}

fn ckf(dt: f64) -> CubatureKalmanFilter<f64, Pendulum> {
    CubatureKalmanFilterBuilder::new(Pendulum)
        .initial_state(X0.to_vec())
        .initial_covariance(P0.to_vec())
        .process_noise(Q.to_vec())
        .measurement_noise(R.to_vec())
        .dt(dt)
        .build()
        .unwrap()
}

fn eif(dt: f64) -> ExtendedInformationFilter<f64, Pendulum> {
    // Y = P0⁻¹ and y = Y x0, for the 2 x 2 P0 above.
    let det = P0[0] * P0[3] - P0[1] * P0[2];
    let y_mat = vec![P0[3] / det, -P0[1] / det, -P0[2] / det, P0[0] / det];
    let y_vec = vec![
        y_mat[0] * X0[0] + y_mat[1] * X0[1],
        y_mat[2] * X0[0] + y_mat[3] * X0[1],
    ];
    ExtendedInformationFilter::new(Pendulum, y_mat, y_vec, Q.to_vec(), R.to_vec(), dt).unwrap()
}

#[test]
fn ekf_predict_dt_matches_predict_with_that_dt_and_keeps_the_stored_dt() {
    let (mut a, mut b) = (ekf(STORED), ekf(CALL));
    a.predict_dt(CALL).unwrap();
    b.predict();
    assert_eq!((&a.x, &a.P), (&b.x, &b.P));
    assert_eq!(a.dt, STORED);
    let mut c = ekf(STORED);
    c.predict_dt(CALL).unwrap();
    c.predict();
    a.predict();
    assert_eq!((&a.x, &a.P), (&c.x, &c.P));
}

#[test]
fn ekf_predict_dt_rejects_a_bad_dt_and_leaves_the_filter_unchanged() {
    for dt in BAD {
        let mut f = ekf(STORED);
        assert_invalid(f.predict_dt(dt));
        let g = ekf(STORED);
        assert_eq!((&f.x, &f.P, f.dt), (&g.x, &g.P, g.dt), "dt = {dt}");
    }
}

#[test]
fn ukf_predict_dt_matches_predict_with_that_dt_and_keeps_the_stored_dt() {
    let (mut a, mut b) = (ukf(STORED), ukf(CALL));
    a.predict_dt(CALL).unwrap();
    b.predict().unwrap();
    assert_eq!((a.state(), a.covariance()), (b.state(), b.covariance()));
    assert_eq!(a.dt, STORED);
}

#[test]
fn ukf_predict_dt_rejects_a_bad_dt_and_leaves_the_filter_unchanged() {
    for dt in BAD {
        let mut f = ukf(STORED);
        assert_invalid(f.predict_dt(dt));
        let g = ukf(STORED);
        assert_eq!(
            (f.state(), f.covariance(), f.dt),
            (g.state(), g.covariance(), g.dt)
        );
    }
}

#[test]
fn ckf_predict_dt_matches_predict_with_that_dt_and_keeps_the_stored_dt() {
    let (mut a, mut b) = (ckf(STORED), ckf(CALL));
    a.predict_dt(CALL).unwrap();
    b.predict().unwrap();
    assert_eq!((a.state(), a.covariance()), (b.state(), b.covariance()));
    assert_eq!(a.dt, STORED);
}

#[test]
fn ckf_predict_dt_rejects_a_bad_dt_and_leaves_the_filter_unchanged() {
    for dt in BAD {
        let mut f = ckf(STORED);
        assert_invalid(f.predict_dt(dt));
        let g = ckf(STORED);
        assert_eq!(
            (f.state(), f.covariance(), f.dt),
            (g.state(), g.covariance(), g.dt)
        );
    }
}

#[test]
fn eif_predict_dt_matches_predict_with_that_dt_and_keeps_the_stored_dt() {
    let (mut a, mut b) = (eif(STORED), eif(CALL));
    a.predict_dt(CALL).unwrap();
    b.predict().unwrap();
    assert_eq!((&a.state.Y, &a.state.y), (&b.state.Y, &b.state.y));
    assert_eq!(a.dt, STORED);
}

#[test]
fn eif_predict_dt_rejects_a_bad_dt_and_leaves_the_filter_unchanged() {
    for dt in BAD {
        let mut f = eif(STORED);
        assert_invalid(f.predict_dt(dt));
        let g = eif(STORED);
        assert_eq!(
            (&f.state.Y, &f.state.y, f.dt),
            (&g.state.Y, &g.state.y, g.dt)
        );
    }
}

#[cfg(feature = "parallel")]
#[test]
fn par_versions_match_the_serial_ones() {
    let (mut a, mut b) = (ukf(STORED), ukf(STORED));
    a.predict_dt_par(CALL).unwrap();
    b.predict_dt(CALL).unwrap();
    assert_eq!(
        (a.state(), a.covariance(), a.dt),
        (b.state(), b.covariance(), b.dt)
    );
    assert_invalid(a.predict_dt_par(f64::NAN));

    let (mut a, mut b) = (ckf(STORED), ckf(STORED));
    a.predict_dt_par(CALL).unwrap();
    b.predict_dt(CALL).unwrap();
    assert_eq!(
        (a.state(), a.covariance(), a.dt),
        (b.state(), b.covariance(), b.dt)
    );
    assert_invalid(a.predict_dt_par(0.0));
}

#[cfg(not(all(feature = "libm", not(feature = "std"))))]
mod sampled {
    use super::*;
    use kalman_filters::{
        EnsembleKalmanFilter, EnsembleKalmanFilterBuilder, ParticleFilter, ParticleFilterBuilder,
    };

    fn pf(dt: f64) -> ParticleFilter<f64> {
        ParticleFilterBuilder::new(2, 200)
            .initial_mean(X0.to_vec())
            .initial_std(vec![0.5, 0.5])
            .process_noise_std(vec![0.1, 0.1])
            .measurement_noise_std(vec![0.1])
            .dt(dt)
            .seed(7)
            .build()
            .unwrap()
    }

    fn enkf(dt: f64) -> EnsembleKalmanFilter<f64, Pendulum> {
        EnsembleKalmanFilterBuilder::new(Pendulum)
            .initial_mean(X0.to_vec())
            .initial_spread(vec![0.5, 0.5])
            .ensemble_size(50)
            .process_noise(Q.to_vec())
            .measurement_noise(R.to_vec())
            .dt(dt)
            .seed(7)
            .build()
            .unwrap()
    }

    fn model(x: &[f64], dt: f64) -> Vec<f64> {
        Pendulum.state_transition(x, None, dt)
    }

    fn states(f: &ParticleFilter<f64>) -> Vec<Vec<f64>> {
        f.particles.iter().map(|p| p.state.clone()).collect()
    }

    #[test]
    fn particle_predict_dt_matches_predict_with_that_dt_and_keeps_the_stored_dt() {
        let (mut a, mut b) = (pf(STORED), pf(CALL));
        a.predict_dt(model, CALL).unwrap();
        b.predict(model);
        assert_eq!(states(&a), states(&b));
        assert_eq!(a.dt, STORED);
    }

    #[test]
    fn particle_predict_dt_rejects_a_bad_dt_and_leaves_the_filter_unchanged() {
        for dt in BAD {
            let mut f = pf(STORED);
            assert_invalid(f.predict_dt(model, dt));
            assert_eq!((states(&f), f.dt), (states(&pf(STORED)), STORED));
        }
    }

    #[test]
    fn ensemble_forecast_dt_matches_forecast_with_that_dt_and_keeps_the_stored_dt() {
        let (mut a, mut b) = (enkf(STORED), enkf(CALL));
        a.forecast_dt(CALL).unwrap();
        b.forecast();
        assert_eq!(a.ensemble, b.ensemble);
        assert_eq!(a.dt, STORED);
    }

    #[test]
    fn ensemble_forecast_dt_rejects_a_bad_dt_and_leaves_the_filter_unchanged() {
        for dt in BAD {
            let mut f = enkf(STORED);
            assert_invalid(f.forecast_dt(dt));
            assert_eq!((&f.ensemble, f.dt), (&enkf(STORED).ensemble, STORED));
        }
    }

    #[cfg(feature = "parallel")]
    #[test]
    fn par_versions_match_the_serial_ones() {
        let (mut a, mut b) = (pf(STORED), pf(STORED));
        a.predict_dt_par(model, CALL).unwrap();
        b.predict_dt(model, CALL).unwrap();
        assert_eq!((states(&a), a.dt), (states(&b), b.dt));
        assert_invalid(a.predict_dt_par(model, -1.0));

        let (mut a, mut b) = (enkf(STORED), enkf(STORED));
        a.forecast_dt_par(CALL).unwrap();
        b.forecast_dt(CALL).unwrap();
        assert_eq!((&a.ensemble, a.dt), (&b.ensemble, b.dt));
        assert_invalid(a.forecast_dt_par(f64::INFINITY));
    }
}
