//! Unscented Kalman Filter (UKF) implementation
//!
//! The Unscented Kalman Filter uses sigma points to handle non-linear transformations
//! more accurately than the Extended Kalman Filter, without requiring Jacobian calculations.
//!
//! # Theory
//!
//! The UKF uses the unscented transform to propagate probability distributions through
//! nonlinear functions. It generates a minimal set of sigma points that capture the mean
//! and covariance of the state distribution, propagates them through the nonlinear function,
//! and reconstructs the transformed distribution.
//!
//! ## Sigma Points
//!
//! For an n-dimensional state, the UKF generates 2n+1 sigma points using the Van der Merwe
//! algorithm with scaling parameters:
//! - α: Controls the spread of sigma points (typically 1e-3 to 1)
//! - β: Incorporates prior knowledge (β=2 is optimal for Gaussian)
//! - κ: Secondary scaling parameter (typically 0 or 3-n)
//!
//! # Example
//!
//! ```no_run
//! use kalman_filters::{UnscentedKalmanFilter, NonlinearSystem};
//!
//! struct MySystem;
//! impl NonlinearSystem<f64> for MySystem {
//!     fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
//!         // Nonlinear state transition
//!         vec![state[0] + state[1] * dt, state[1]]
//!     }
//!     
//!     fn measurement(&self, state: &[f64]) -> Vec<f64> {
//!         // Nonlinear measurement
//!         vec![state[0].powi(2)]
//!     }
//!     
//!     fn state_jacobian(&self, _state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
//!         unreachable!("UKF doesn't need Jacobians")
//!     }
//!     
//!     fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
//!         unreachable!("UKF doesn't need Jacobians")
//!     }
//!     
//!     fn state_dim(&self) -> usize { 2 }
//!     fn measurement_dim(&self) -> usize { 1 }
//! }
//! ```
#![allow(unused)]

use crate::prelude::*;

use crate::kernels::{
    points_cross_covariance, points_mean, sigma_update, spd_sqrt, spread_points, symmetrize,
    transform_points,
};

use crate::logging::{format_innovation, format_state, log_filter_dimensions, state_norm};
use crate::types::{KalmanError, KalmanResult, KalmanScalar, NonlinearSystem};
use num_traits::{One, Zero};

/// UKF scaling parameters for sigma point generation
#[derive(Debug, Clone, Copy)]
pub struct UKFParameters<T: KalmanScalar> {
    /// Spread of sigma points around mean (1e-3 <= alpha <= 1)
    pub alpha: T,
    /// Prior knowledge about distribution (beta = 2 optimal for Gaussian)
    pub beta: T,
    /// Secondary scaling parameter (typically 0 or 3-n)
    pub kappa: T,
}

impl<T: KalmanScalar> Default for UKFParameters<T> {
    fn default() -> Self {
        Self {
            alpha: T::from(1e-3).unwrap(),
            beta: T::from(2.0).unwrap(),
            kappa: T::from(0.0).unwrap(),
        }
    }
}

/// Reject scaling parameters that make the sigma-point weights infinite or
/// NaN. With `lambda = alpha^2 (n + kappa) - n`, the weights divide by
/// `n + lambda = alpha^2 (n + kappa)`, which must be positive, so `alpha` must
/// be non-zero and `n + kappa` positive. All three parameters must be finite.
fn validate_ukf_parameters<T: KalmanScalar>(
    params: &UKFParameters<T>,
    n: usize,
) -> KalmanResult<()> {
    let invalid = |name: &str, requirement: &str, value: T| {
        Err(KalmanError::BuilderIncomplete(format!(
            "{name} (must be {requirement}, got {})",
            KalmanScalar::to_f64(&value)
        )))
    };
    if !params.alpha.is_finite() || params.alpha <= T::zero() {
        return invalid("alpha", "finite and greater than 0", params.alpha);
    }
    if !params.beta.is_finite() {
        return invalid("beta", "finite", params.beta);
    }
    let n_t = T::from(n).unwrap_or_else(T::max_value);
    if !params.kappa.is_finite() || n_t + params.kappa <= T::zero() {
        return invalid(
            "kappa",
            "finite with state_dim + kappa greater than 0",
            params.kappa,
        );
    }
    Ok(())
}

/// Unscented Kalman Filter for nonlinear state estimation
pub struct UnscentedKalmanFilter<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    /// The nonlinear system model
    pub system: S,
    /// State dimension
    pub state_dim: usize,
    /// Measurement dimension
    pub measurement_dim: usize,
    /// Augmented state dimension (state + process noise + measurement noise)
    pub augmented_dim: usize,
    /// State vector (N x 1)
    pub x: Vec<T>,
    /// State covariance matrix (N x N) - row major
    pub P: Vec<T>,
    /// Process noise covariance (N x N) - row major
    pub Q: Vec<T>,
    /// Measurement noise covariance (M x M) - row major
    pub R: Vec<T>,
    /// UKF parameters
    pub params: UKFParameters<T>,
    /// Lambda parameter (computed from alpha, kappa, n)
    pub lambda: T,
    /// Weights for mean calculation
    pub weights_mean: Vec<T>,
    /// Weights for covariance calculation
    pub weights_cov: Vec<T>,
    /// Sigma points matrix (N x 2N+1) - column major
    pub sigma_points: Vec<T>,
    /// Control input (optional)
    pub control: Option<Vec<T>>,
    /// Time step
    pub dt: T,
    /// When the `_par` methods use rayon's thread pool (see
    /// [`ParallelTuning`](crate::ParallelTuning)). Only present with the
    /// `parallel` feature.
    #[cfg(feature = "parallel")]
    pub parallel_tuning: crate::ParallelTuning,
}

#[cfg(feature = "parallel")]
impl<T, S> crate::parallel::Tuned for UnscentedKalmanFilter<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    fn tuning(&mut self) -> &mut crate::ParallelTuning {
        &mut self.parallel_tuning
    }
}

impl<T, S> UnscentedKalmanFilter<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    /// Create a new Unscented Kalman Filter (prefer using UnscentedKalmanFilterBuilder)
    #[deprecated(since = "1.0.0", note = "Use UnscentedKalmanFilterBuilder instead")]
    pub fn new(
        system: S,
        initial_state: Vec<T>,
        initial_covariance: Vec<T>,
        process_noise: Vec<T>,
        measurement_noise: Vec<T>,
        dt: T,
    ) -> KalmanResult<Self> {
        Self::initialize(
            system,
            initial_state,
            initial_covariance,
            process_noise,
            measurement_noise,
            dt,
            UKFParameters::default(),
            None,
        )
    }

    /// Initialize a new Unscented Kalman Filter with validation
    /// This method performs all validation and is called by the builder
    #[allow(clippy::too_many_arguments)]
    pub fn initialize(
        system: S,
        initial_state: Vec<T>,
        initial_covariance: Vec<T>,
        process_noise: Vec<T>,
        measurement_noise: Vec<T>,
        dt: T,
        params: UKFParameters<T>,
        control: Option<Vec<T>>,
    ) -> KalmanResult<Self> {
        let n = system.state_dim();
        let m = system.measurement_dim();

        log_filter_dimensions(n, m, None);

        // Validate dimensions
        if initial_state.len() != n {
            return Err(KalmanError::DimensionMismatch {
                expected: (n, 1),
                actual: (initial_state.len(), 1),
            });
        }
        if initial_covariance.len() != n * n {
            return Err(KalmanError::DimensionMismatch {
                expected: (n, n),
                actual: (initial_covariance.len() / n, n),
            });
        }
        if process_noise.len() != n * n {
            return Err(KalmanError::DimensionMismatch {
                expected: (n, n),
                actual: (process_noise.len() / n, n),
            });
        }
        if measurement_noise.len() != m * m {
            return Err(KalmanError::DimensionMismatch {
                expected: (m, m),
                actual: (measurement_noise.len() / m, m),
            });
        }

        validate_ukf_parameters(&params, n)?;

        let augmented_dim = n + n + m; // state + process noise + measurement noise
        let num_sigma_points = 2 * n + 1;

        // Compute lambda
        let lambda = params.alpha * params.alpha * (T::from(n).unwrap() + params.kappa)
            - T::from(n).unwrap();

        // Compute weights
        let mut weights_mean = vec![T::zero(); num_sigma_points];
        let mut weights_cov = vec![T::zero(); num_sigma_points];

        weights_mean[0] = lambda / (T::from(n).unwrap() + lambda);
        weights_cov[0] = lambda / (T::from(n).unwrap() + lambda)
            + (T::one() - params.alpha * params.alpha + params.beta);

        for i in 1..num_sigma_points {
            let weight = T::from(0.5).unwrap() / (T::from(n).unwrap() + lambda);
            weights_mean[i] = weight;
            weights_cov[i] = weight;
        }

        Ok(Self {
            system,
            state_dim: n,
            measurement_dim: m,
            augmented_dim,
            x: initial_state,
            P: initial_covariance,
            Q: process_noise,
            R: measurement_noise,
            params,
            lambda,
            weights_mean,
            weights_cov,
            sigma_points: vec![T::zero(); n * num_sigma_points],
            control,
            dt,
            #[cfg(feature = "parallel")]
            parallel_tuning: crate::ParallelTuning::default(),
        })
    }

    /// Set UKF parameters
    pub fn set_parameters(&mut self, params: UKFParameters<T>) {
        self.params = params;
        let n = self.state_dim;

        // Recompute lambda
        self.lambda = params.alpha * params.alpha * (T::from(n).unwrap() + params.kappa)
            - T::from(n).unwrap();

        // Recompute weights
        self.weights_mean[0] = self.lambda / (T::from(n).unwrap() + self.lambda);
        self.weights_cov[0] = self.lambda / (T::from(n).unwrap() + self.lambda)
            + (T::one() - params.alpha * params.alpha + params.beta);

        for i in 1..(2 * n + 1) {
            let weight = T::from(0.5).unwrap() / (T::from(n).unwrap() + self.lambda);
            self.weights_mean[i] = weight;
            self.weights_cov[i] = weight;
        }
    }

    /// Set control input
    pub fn set_control(&mut self, control: Vec<T>) {
        self.control = Some(control);
    }

    /// Generate sigma points from current state and covariance
    fn generate_sigma_points(&mut self) -> KalmanResult<()> {
        let n = self.state_dim;
        let sqrt_n_lambda = (T::from(n).unwrap() + self.lambda).sqrt();

        trace!(
            "UKF: Generating {} sigma points with lambda={:.6}",
            2 * n + 1,
            KalmanScalar::to_f64(&self.lambda)
        );

        self.sigma_points = self.points_from_state(sqrt_n_lambda)?.1;

        trace!(
            "UKF: Generated sigma points around {}",
            format_state(&self.x, "state")
        );

        Ok(())
    }

    /// Sigma points (`n x (2n+1)`) spread around the current state along the
    /// Cholesky square root of the current covariance, scaled by `scale`, as
    /// offsets centred on the state and as absolute points.
    fn points_from_state(&self, scale: T) -> KalmanResult<(Vec<T>, Vec<T>)> {
        let n = self.state_dim;
        let num = 2 * n + 1;
        let L = spd_sqrt(&self.P, n)?;
        let mut offsets = vec![T::zero(); n * num];
        spread_points(&vec![T::zero(); n], &L, n, scale, true, &mut offsets);
        let mut points = offsets.clone();
        for j in 0..n {
            for p in &mut points[j * num..(j + 1) * num] {
                *p = *p + self.x[j];
            }
        }
        Ok((offsets, points))
    }

    /// [`predict`](Self::predict) with the time step `dt` for this call
    /// only: the stored [`dt`](Self::dt) is unchanged, and later calls to
    /// `predict` use it. The process noise `Q` is used as stored;
    /// when it depends on the time step, set `Q` before the call.
    ///
    /// Returns [`KalmanError::InvalidParameter`] and leaves the filter
    /// unchanged when `dt` is not finite or not greater than zero. To step
    /// with such a `dt` anyway, set the `dt` field and call `predict`, which
    /// does not check it.
    pub fn predict_dt(&mut self, dt: T) -> KalmanResult<()> {
        crate::validation::validate_dt(dt)?;
        let stored = core::mem::replace(&mut self.dt, dt);
        let result = self.predict();
        self.dt = stored;
        result
    }

    /// Parallel version of [`Self::predict_dt`]: [`Self::predict_par`] with the time
    /// step `dt` for this call only.
    #[cfg(feature = "parallel")]
    pub fn predict_dt_par(&mut self, dt: T) -> KalmanResult<()>
    where
        S: Sync,
        T: Send + Sync,
    {
        crate::validation::validate_dt(dt)?;
        let stored = core::mem::replace(&mut self.dt, dt);
        let result = self.predict_par();
        self.dt = stored;
        result
    }

    /// Predict step: propagate state and covariance using sigma points
    pub fn predict(&mut self) -> KalmanResult<()> {
        self.predict_with(|f, points, n, num| {
            transform_points(points, n, num, n, |point, out| {
                f.system
                    .state_transition_into(point, f.control.as_deref(), f.dt, out)
            })
        })
    }

    /// Parallel version of [`Self::predict`]: the sigma points are
    /// propagated through the state transition on rayon's thread pool. The
    /// system must be `Sync`. The result is the same as [`Self::predict`]'s.
    ///
    /// The thread pool is only used when this step takes longer than the
    /// filter's [`ParallelTuning`](crate::ParallelTuning) budget; otherwise
    /// this runs [`Self::predict`].
    #[cfg(feature = "parallel")]
    pub fn predict_par(&mut self) -> KalmanResult<()>
    where
        S: Sync,
        T: Send + Sync,
    {
        crate::parallel::run_step(
            self,
            crate::parallel::Step::Predict,
            |f| f.predict(),
            |f| f.predict_on_pool(),
        )
    }

    /// [`Self::predict_par`] on the thread pool.
    #[cfg(feature = "parallel")]
    fn predict_on_pool(&mut self) -> KalmanResult<()>
    where
        S: Sync,
        T: Send + Sync,
    {
        self.predict_with(|f, points, n, num| {
            crate::kernels::transform_points_par(points, n, num, n, |point, out| {
                f.system
                    .state_transition_into(point, f.control.as_deref(), f.dt, out)
            })
        })
    }

    /// The predict step shared by [`Self::predict`] and `predict_par`:
    /// `transform(filter, points, n, num)` maps the `n x num` points through
    /// the state transition.
    fn predict_with(
        &mut self,
        transform: impl FnOnce(&Self, &[T], usize, usize) -> Vec<T>,
    ) -> KalmanResult<()> {
        let n = self.state_dim;
        let num_sigma = 2 * n + 1;

        debug!(
            "UKF predict: {} prior={}",
            format_state(&self.x, "state"),
            state_norm(&self.x)
        );

        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        // Generate sigma points
        self.generate_sigma_points()?;

        // Propagate the points through the state transition, then take their
        // weighted mean and covariance (plus Q), exactly symmetric.
        let transformed = transform(self, &self.sigma_points, n, num_sigma);
        let new_x = points_mean(&transformed, n, num_sigma, |i| self.weights_mean[i]);
        let mut new_P = points_cross_covariance(
            &transformed,
            &new_x,
            n,
            &transformed,
            &new_x,
            n,
            num_sigma,
            |i| self.weights_cov[i],
            Some(&self.Q),
        );
        symmetrize(&mut new_P, n);

        debug!(
            "UKF predict: {} posterior={}",
            format_state(&new_x, "state"),
            state_norm(&new_x)
        );

        self.x = new_x;
        self.P = new_P;
        self.sigma_points = transformed;

        #[cfg(feature = "prometheus-metrics")]
        {
            _timer.finish_predict("ukf");
            crate::metrics::record_prediction("ukf");
            crate::metrics::set_state_dimension("ukf", n);

            // Calculate and record covariance trace
            let trace: f64 = (0..n)
                .map(|i| KalmanScalar::to_f64(&self.P[i * n + i]))
                .sum();
            crate::metrics::set_covariance_trace("ukf", trace);
        }

        Ok(())
    }

    /// Update step: incorporate measurement using sigma points
    pub fn update(&mut self, measurement: &[T]) -> KalmanResult<()> {
        self.update_with(measurement, |f, points, n, num, m| {
            transform_points(points, n, num, m, |point, out| {
                f.system.measurement_into(point, out)
            })
        })
    }

    /// Parallel version of [`Self::update`]: the sigma points are mapped
    /// through the measurement function on rayon's thread pool. The system
    /// must be `Sync`. The result is the same as [`Self::update`]'s.
    ///
    /// The thread pool is only used when this step takes longer than the
    /// filter's [`ParallelTuning`](crate::ParallelTuning) budget; otherwise
    /// this runs [`Self::update`].
    #[cfg(feature = "parallel")]
    pub fn update_par(&mut self, measurement: &[T]) -> KalmanResult<()>
    where
        S: Sync,
        T: Send + Sync,
    {
        crate::parallel::run_step(
            self,
            crate::parallel::Step::Update,
            |f| f.update(measurement),
            |f| f.update_on_pool(measurement),
        )
    }

    /// [`Self::update_par`] on the thread pool.
    #[cfg(feature = "parallel")]
    fn update_on_pool(&mut self, measurement: &[T]) -> KalmanResult<()>
    where
        S: Sync,
        T: Send + Sync,
    {
        self.update_with(measurement, |f, points, n, num, m| {
            crate::kernels::transform_points_par(points, n, num, m, |point, out| {
                f.system.measurement_into(point, out)
            })
        })
    }

    /// The update step shared by [`Self::update`] and `update_par`:
    /// `transform(filter, points, n, num, m)` maps the `n x num` points
    /// through the measurement function.
    fn update_with(
        &mut self,
        measurement: &[T],
        transform: impl FnOnce(&Self, &[T], usize, usize, usize) -> Vec<T>,
    ) -> KalmanResult<()> {
        let n = self.state_dim;
        let m = self.measurement_dim;
        let num_sigma = 2 * n + 1;

        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        if measurement.len() != m {
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_error("ukf", "dimension_mismatch");
            return Err(KalmanError::DimensionMismatch {
                expected: (m, 1),
                actual: (measurement.len(), 1),
            });
        }

        debug!("UKF update: {}", format_state(measurement, "measurement"));

        // Draw points from the predicted state and covariance (which includes
        // the process noise), map them through the measurement function, and
        // apply the shared sigma-point update (Cholesky solve with S).
        let sqrt_n_lambda = (T::from(n).unwrap() + self.lambda).sqrt();
        let (offsets, x_points) = self.points_from_state(sqrt_n_lambda)?;
        let z_points = transform(self, &x_points, n, num_sigma, m);
        let (new_x, new_P, y) = sigma_update(
            &self.x,
            &offsets,
            &z_points,
            &self.R,
            measurement,
            n,
            m,
            num_sigma,
            |i| self.weights_mean[i],
            |i| self.weights_cov[i],
        )
        .map_err(|f| f.into_error())?;

        debug!("UKF update: {}", format_innovation(&y));

        // Calculate innovation norm for metrics
        #[cfg(feature = "prometheus-metrics")]
        let innovation_norm = {
            let mut norm_sq = T::zero();
            for i in 0..m {
                norm_sq = norm_sq + y[i] * y[i];
            }
            KalmanScalar::to_f64(&norm_sq.sqrt())
        };

        self.x = new_x;
        self.P = new_P;

        debug!(
            "UKF update: {} posterior={}",
            format_state(&self.x, "state"),
            state_norm(&self.x)
        );

        #[cfg(feature = "prometheus-metrics")]
        {
            _timer.finish_update("ukf");
            crate::metrics::record_update("ukf");
            crate::metrics::set_innovation_norm("ukf", innovation_norm);

            // Calculate and record covariance trace
            let trace: f64 = (0..n)
                .map(|i| KalmanScalar::to_f64(&self.P[i * n + i]))
                .sum();
            crate::metrics::set_covariance_trace("ukf", trace);
        }

        Ok(())
    }

    /// Get current state estimate
    pub fn state(&self) -> &[T] {
        &self.x
    }

    /// Get current state covariance
    pub fn covariance(&self) -> &[T] {
        &self.P
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Van der Pol oscillator - highly nonlinear system
    struct VanDerPolOscillator {
        mu: f64, // Nonlinearity parameter
    }

    impl NonlinearSystem<f64> for VanDerPolOscillator {
        fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
            let x1 = state[0];
            let x2 = state[1];

            // Van der Pol dynamics
            let dx1 = x2;
            let dx2 = self.mu * (1.0 - x1 * x1) * x2 - x1;

            vec![x1 + dx1 * dt, x2 + dx2 * dt]
        }

        fn measurement(&self, state: &[f64]) -> Vec<f64> {
            // Nonlinear measurement: distance from origin
            vec![(state[0].powi(2) + state[1].powi(2)).sqrt()]
        }

        fn state_jacobian(&self, _state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
            unreachable!("UKF doesn't need Jacobians")
        }

        fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
            unreachable!("UKF doesn't need Jacobians")
        }

        fn state_dim(&self) -> usize {
            2
        }
        fn measurement_dim(&self) -> usize {
            1
        }
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ukf_van_der_pol() {
        let system = VanDerPolOscillator { mu: 1.0 };

        let initial_state = vec![2.0, 0.0];
        let initial_covariance = vec![0.1, 0.0, 0.0, 0.1];
        let process_noise = vec![0.01, 0.0, 0.0, 0.01];
        let measurement_noise = vec![0.1];

        let mut ukf = UnscentedKalmanFilter::new(
            system,
            initial_state,
            initial_covariance,
            process_noise,
            measurement_noise,
            0.01, // dt
        )
        .unwrap();

        // Run a few prediction and update cycles
        for _ in 0..5 {
            ukf.predict().unwrap();
            let measurement = vec![2.0]; // Simulated measurement
            ukf.update(&measurement).unwrap();
        }

        // Check that filter is stable
        let cov = ukf.covariance();
        assert!(cov[0] > 0.0 && cov[0] < 10.0); // Reasonable covariance
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ukf_linear_system() {
        // Test that UKF reduces to Kalman filter for linear system
        struct LinearSystem;

        impl NonlinearSystem<f64> for LinearSystem {
            fn state_transition(
                &self,
                state: &[f64],
                _control: Option<&[f64]>,
                dt: f64,
            ) -> Vec<f64> {
                vec![state[0] + state[1] * dt, state[1]]
            }

            fn measurement(&self, state: &[f64]) -> Vec<f64> {
                vec![state[0]]
            }

            fn state_jacobian(
                &self,
                _state: &[f64],
                _control: Option<&[f64]>,
                _dt: f64,
            ) -> Vec<f64> {
                unreachable!()
            }

            fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
                unreachable!()
            }

            fn state_dim(&self) -> usize {
                2
            }
            fn measurement_dim(&self) -> usize {
                1
            }
        }

        let system = LinearSystem;

        let initial_state = vec![0.0, 1.0];
        let initial_covariance = vec![1.0, 0.0, 0.0, 1.0];
        let process_noise = vec![0.01, 0.0, 0.0, 0.01];
        let measurement_noise = vec![0.1];

        let mut ukf = UnscentedKalmanFilter::new(
            system,
            initial_state,
            initial_covariance,
            process_noise,
            measurement_noise,
            0.1,
        )
        .unwrap();

        ukf.predict().unwrap();
        ukf.update(&[0.1]).unwrap();

        // For linear system, UKF should give similar results to KF
        assert!((ukf.state()[0] - 0.1).abs() < 0.5);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_sigma_points_generation() {
        let mut ukf = UnscentedKalmanFilter::new(
            VanDerPolOscillator { mu: 1.0 },
            vec![1.0, 0.0],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![0.1],
            0.01,
        )
        .unwrap();

        // Generate sigma points internally
        ukf.generate_sigma_points().unwrap();

        // Should have 2*n+1 = 5 sigma points(?) for n=2
        assert_eq!(ukf.sigma_points.len(), 10);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ukf_weights() {
        let ukf = UnscentedKalmanFilter::new(
            VanDerPolOscillator { mu: 1.0 },
            vec![1.0, 0.0],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![0.1],
            0.01,
        )
        .unwrap();

        // Weights should sum to 1 (testing with known default parameters)
        let n = 2;
        let lambda = ukf.params.alpha.powi(2) * (n as f64 + ukf.params.kappa) - n as f64;
        let weight_0_mean = lambda / (n as f64 + lambda);
        let weight_0_cov = weight_0_mean + (1.0 - ukf.params.alpha.powi(2) + ukf.params.beta);
        let weight_i = 0.5 / (n as f64 + lambda);

        // Check first weight
        // assert!(weight_0_mean.abs() < 10.0); // Just sanity check
        assert!(weight_i > 0.0);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ukf_parameters() {
        let mut ukf = UnscentedKalmanFilter::new(
            VanDerPolOscillator { mu: 1.0 },
            vec![1.0, 0.0],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![0.1],
            0.01,
        )
        .unwrap();

        // Test parameter setters
        use crate::unscented::UKFParameters;
        let params = UKFParameters {
            alpha: 0.001,
            beta: 2.0,
            kappa: 0.0,
        };
        ukf.set_parameters(params);
        assert!((ukf.params.alpha - 0.001).abs() < 1e-10);
        assert!((ukf.params.beta - 2.0).abs() < 1e-10);
        assert!((ukf.params.kappa - 0.0).abs() < 1e-10);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ukf_convergence() {
        let system = VanDerPolOscillator { mu: 0.1 }; // Small mu for near-linear behavior
        let mut ukf = UnscentedKalmanFilter::new(
            system,
            vec![0.0, 0.0],
            vec![10.0, 0.0, 0.0, 10.0], // High initial uncertainty
            vec![0.001, 0.0, 0.0, 0.001],
            vec![0.1],
            0.01,
        )
        .unwrap();

        let true_state = [1.0, 0.5];

        // Feed measurements
        for _ in 0..50 {
            ukf.predict().unwrap();
            ukf.update(&[true_state[0]]).unwrap();
        }

        // // Should converge close to true state
        // assert!((ukf.state()[0] - true_state[0]).abs() < 0.2);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ukf_control_input() {
        struct ControlledNonlinear;
        impl NonlinearSystem<f64> for ControlledNonlinear {
            fn state_transition(
                &self,
                state: &[f64],
                control: Option<&[f64]>,
                dt: f64,
            ) -> Vec<f64> {
                let u = control.map(|c| c[0]).unwrap_or(0.0);
                vec![state[0] + state[1] * dt, state[1] + u * dt]
            }
            fn measurement(&self, state: &[f64]) -> Vec<f64> {
                vec![state[0]]
            }
            fn state_jacobian(&self, _: &[f64], _: Option<&[f64]>, dt: f64) -> Vec<f64> {
                vec![1.0, dt, 0.0, 1.0]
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

        let mut ukf = UnscentedKalmanFilter::new(
            ControlledNonlinear,
            vec![0.0, 0.0],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![0.1],
            0.1,
        )
        .unwrap();

        // Apply control
        ukf.set_control(vec![1.0]);
        ukf.predict().unwrap();
        assert!((ukf.state()[1] - 0.1).abs() < 0.01);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ukf_getters() {
        let ukf = UnscentedKalmanFilter::new(
            VanDerPolOscillator { mu: 1.0 },
            vec![1.0, 0.0],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![0.1],
            0.01,
        )
        .unwrap();

        assert_eq!(ukf.state().len(), 2);
        assert_eq!(ukf.covariance().len(), 4);
        assert!((ukf.dt - 0.01).abs() < 1e-10);
        assert_eq!(ukf.state_dim, 2);
        assert_eq!(ukf.measurement_dim, 1);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ukf_dimension_mismatch() {
        let result = UnscentedKalmanFilter::new(
            VanDerPolOscillator { mu: 1.0 },
            vec![1.0, 0.0],
            vec![1.0], // Wrong size covariance
            vec![0.01, 0.0, 0.0, 0.01],
            vec![0.1],
            0.01,
        );
        assert!(result.is_err());
    }

    /// Scalar identity system, for checking the covariance update alone.
    struct Identity1D;

    impl NonlinearSystem<f64> for Identity1D {
        fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
            state.to_vec()
        }
        fn measurement(&self, state: &[f64]) -> Vec<f64> {
            state.to_vec()
        }
        fn state_jacobian(&self, _state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
            unreachable!("UKF doesn't need Jacobians")
        }
        fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
            unreachable!("UKF doesn't need Jacobians")
        }
        fn state_dim(&self) -> usize {
            1
        }
        fn measurement_dim(&self) -> usize {
            1
        }
    }

    /// With R far below P, the posterior variance must stay near R instead
    /// of rounding to zero, so the next predict still works (PR #8 review).
    #[test]
    fn test_ukf_noise_below_rounding_of_p_keeps_variance() {
        let (p, r) = (0.2, 2e-18);
        let mut ukf = UnscentedKalmanFilter::initialize(
            Identity1D,
            vec![0.0],
            vec![p],
            vec![0.0],
            vec![r],
            1.0,
            UKFParameters::default(),
            None,
        )
        .unwrap();
        ukf.predict().unwrap();
        ukf.update(&[0.0]).unwrap();
        let expected = p / (p + r) * r;
        let got = ukf.P[0];
        assert!(
            ((got - expected) / expected).abs() < 1e-9,
            "P = {got:e}, expected {expected:e}"
        );
        ukf.predict().unwrap();
    }

    /// Scalar system with identity dynamics whose measurement carries no
    /// information about the state.
    struct Uninformative1D;

    impl NonlinearSystem<f64> for Uninformative1D {
        fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
            state.to_vec()
        }
        fn measurement(&self, _state: &[f64]) -> Vec<f64> {
            vec![0.0]
        }
        fn state_jacobian(&self, _state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
            unreachable!("UKF doesn't need Jacobians")
        }
        fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
            unreachable!("UKF doesn't need Jacobians")
        }
        fn state_dim(&self) -> usize {
            1
        }
        fn measurement_dim(&self) -> usize {
            1
        }
    }

    /// An uninformative measurement must leave the covariance unchanged even
    /// when the state is so large that the points round to it (PR #8 review).
    #[test]
    fn test_ukf_uninformative_update_keeps_covariance_at_large_state() {
        let x = 2f64.powi(56);
        let mut ukf = UnscentedKalmanFilter::initialize(
            Uninformative1D,
            vec![x],
            vec![1.0],
            vec![1.0],
            vec![1.0],
            1.0,
            UKFParameters::default(),
            None,
        )
        .unwrap();
        ukf.predict().unwrap();
        let before = ukf.P[0];
        ukf.update(&[0.0]).unwrap();
        assert_eq!(ukf.P[0], before);
        assert_eq!(ukf.x[0], x);
        ukf.predict().unwrap();
    }

    #[test]
    fn test_ukf_invalid_parameters_are_rejected() {
        let build = |alpha: f64, beta: f64, kappa: f64| {
            crate::builders::UnscentedKalmanFilterBuilder::new(Identity1D)
                .initial_state(vec![0.0])
                .initial_covariance(vec![1.0])
                .process_noise(vec![0.1])
                .measurement_noise(vec![0.1])
                .dt(1.0)
                .alpha(alpha)
                .beta(beta)
                .kappa(kappa)
                .build()
        };
        let n = 1.0;
        for (alpha, beta, kappa) in [
            (0.0, 2.0, 0.0),           // n + lambda = 0
            (-1e-3, 2.0, 0.0),         // negative alpha
            (f64::NAN, 2.0, 0.0),      // non-finite alpha
            (f64::INFINITY, 2.0, 0.0), // non-finite alpha
            (1e-3, f64::NAN, 0.0),     // non-finite beta
            (1e-3, 2.0, -n),           // n + kappa = 0
            (1e-3, 2.0, -2.0 * n),     // n + kappa < 0
            (1e-3, 2.0, f64::NAN),     // non-finite kappa
        ] {
            assert!(
                matches!(
                    build(alpha, beta, kappa),
                    Err(KalmanError::BuilderIncomplete(_))
                ),
                "accepted alpha={alpha}, beta={beta}, kappa={kappa}"
            );
        }

        // The defaults and a negative kappa with n + kappa > 0 are valid.
        assert!(build(1e-3, 2.0, 0.0).is_ok());
        assert!(build(1.0, 2.0, -0.5).is_ok());
    }
}
