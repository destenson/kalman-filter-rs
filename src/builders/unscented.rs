//! Builder for Unscented Kalman Filter

use crate::prelude::*;

use crate::types::{KalmanError, KalmanResult, KalmanScalar, NonlinearSystem};
use crate::unscented::{UKFParameters, UnscentedKalmanFilter};

/// Builder for constructing Unscented Kalman Filters
///
/// # Example
/// ```no_run
/// use kalman_filters::builders::UnscentedKalmanFilterBuilder;
/// use kalman_filters::NonlinearSystem;
///
/// # struct MySystem;
/// # impl NonlinearSystem<f64> for MySystem {
/// #     fn state_dim(&self) -> usize { 2 }
/// #     fn measurement_dim(&self) -> usize { 1 }
/// #     fn state_transition(&self, x: &[f64], u: Option<&[f64]>, dt: f64) -> Vec<f64> { vec![0.0; 2] }
/// #     fn measurement(&self, x: &[f64]) -> Vec<f64> { vec![0.0] }
/// #     fn state_jacobian(&self, x: &[f64], u: Option<&[f64]>, dt: f64) -> Vec<f64> { vec![0.0; 4] }
/// #     fn measurement_jacobian(&self, x: &[f64]) -> Vec<f64> { vec![0.0; 2] }
/// # }
/// let system = MySystem;
/// let ukf = UnscentedKalmanFilterBuilder::new(system)
///     .initial_state(vec![0.0, 0.0])
///     .initial_covariance(vec![1.0, 0.0, 0.0, 1.0])
///     .process_noise(vec![0.01, 0.0, 0.0, 0.01])
///     .measurement_noise(vec![0.1])
///     .dt(0.01)
///     .build()
///     .unwrap();
/// ```
pub struct UnscentedKalmanFilterBuilder<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    system: S,
    initial_state: Option<Vec<T>>,
    initial_covariance: Option<Vec<T>>,
    process_noise: Option<Vec<T>>,
    measurement_noise: Option<Vec<T>>,
    dt: Option<T>,
    ukf_params: UKFParameters<T>,
    control: Option<Vec<T>>,
    #[cfg(feature = "parallel")]
    parallel_budget: Option<std::time::Duration>,
}

impl<T, S> UnscentedKalmanFilterBuilder<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    /// Create a new builder with the nonlinear system
    pub fn new(system: S) -> Self {
        debug!(
            "Creating UnscentedKalmanFilterBuilder: state_dim={}, measurement_dim={}",
            system.state_dim(),
            system.measurement_dim()
        );
        Self {
            system,
            initial_state: None,
            initial_covariance: None,
            process_noise: None,
            measurement_noise: None,
            dt: None,
            ukf_params: UKFParameters::default(),
            control: None,
            #[cfg(feature = "parallel")]
            parallel_budget: None,
        }
    }

    /// Set the initial state vector
    pub fn initial_state(mut self, state: Vec<T>) -> Self {
        self.initial_state = Some(state);
        self
    }

    /// Set the initial state covariance matrix (row-major)
    pub fn initial_covariance(mut self, covariance: Vec<T>) -> Self {
        self.initial_covariance = Some(covariance);
        self
    }

    /// Set the process noise covariance (Q) (row-major)
    pub fn process_noise(mut self, noise: Vec<T>) -> Self {
        self.process_noise = Some(noise);
        self
    }

    /// Set the measurement noise covariance (R) (row-major)
    pub fn measurement_noise(mut self, noise: Vec<T>) -> Self {
        self.measurement_noise = Some(noise);
        self
    }

    /// Set the time step
    pub fn dt(mut self, dt: T) -> Self {
        self.dt = Some(dt);
        self
    }

    /// Set UKF parameters (alpha, beta, kappa)
    pub fn ukf_parameters(mut self, params: UKFParameters<T>) -> Self {
        self.ukf_params = params;
        self
    }

    /// Set individual UKF alpha parameter
    pub fn alpha(mut self, alpha: T) -> Self {
        self.ukf_params.alpha = alpha;
        self
    }

    /// Set individual UKF beta parameter
    pub fn beta(mut self, beta: T) -> Self {
        self.ukf_params.beta = beta;
        self
    }

    /// Set individual UKF kappa parameter
    pub fn kappa(mut self, kappa: T) -> Self {
        self.ukf_params.kappa = kappa;
        self
    }

    /// Set the control input
    pub fn control(mut self, control: Vec<T>) -> Self {
        self.control = Some(control);
        self
    }

    /// Set the time budget of the `_par` methods (see
    /// [`ParallelTuning`](crate::ParallelTuning)). Only present with the
    /// `parallel` feature.
    #[cfg(feature = "parallel")]
    pub fn parallel_budget(mut self, budget: std::time::Duration) -> Self {
        self.parallel_budget = Some(budget);
        self
    }

    /// Build the Unscented Kalman Filter
    pub fn build(self) -> KalmanResult<UnscentedKalmanFilter<T, S>> {
        let n = self.system.state_dim();
        let m = self.system.measurement_dim();

        debug!(
            "Building Unscented Kalman Filter: state_dim={}, measurement_dim={}",
            n, m
        );

        // Extract required parameters
        let initial_state = self
            .initial_state
            .ok_or_else(|| KalmanError::BuilderIncomplete("initial_state".to_string()))?;

        let initial_covariance = self
            .initial_covariance
            .ok_or_else(|| KalmanError::BuilderIncomplete("initial_covariance".to_string()))?;

        let process_noise = self
            .process_noise
            .ok_or_else(|| KalmanError::BuilderIncomplete("process_noise".to_string()))?;

        let measurement_noise = self
            .measurement_noise
            .ok_or_else(|| KalmanError::BuilderIncomplete("measurement_noise".to_string()))?;

        let dt = self
            .dt
            .ok_or_else(|| KalmanError::BuilderIncomplete("dt".to_string()))?;

        // Call the initialize method
        let mut filter = UnscentedKalmanFilter::initialize(
            self.system,
            initial_state,
            initial_covariance,
            process_noise,
            measurement_noise,
            dt,
            self.ukf_params,
            self.control,
        )?;
        #[cfg(feature = "parallel")]
        if let Some(budget) = self.parallel_budget {
            filter.parallel_tuning.set_budget(budget);
        }
        Ok(filter)
    }
}
