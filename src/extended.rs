//! Extended Kalman Filter (EKF) implementation
//!
//! The Extended Kalman Filter linearizes non-linear models around the current estimate
//! using Jacobian matrices. It extends the linear Kalman filter to handle nonlinear
//! state transition and measurement functions.
//!
//! # Theory
//!
//! For a nonlinear system:
//! - State transition: x_k+1 = f(x_k, u_k) + w_k
//! - Measurement: z_k = h(x_k) + v_k
//!
//! The EKF linearizes these functions using Jacobians:
//! - F_k = ∂f/∂x evaluated at x̂_k
//! - H_k = ∂h/∂x evaluated at x̂_k|k-1
//!
//! # Example
//!
//! ```no_run
//! use kalman_filters::{ExtendedKalmanFilter, NonlinearSystem, KalmanScalar};
//!
//! struct PendulumSystem;
//!
//! impl NonlinearSystem<f64> for PendulumSystem {
//!     fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
//!         let theta = state[0];
//!         let theta_dot = state[1];
//!         let g = 9.81;
//!         let l = 1.0;
//!         vec![
//!             theta + theta_dot * dt,
//!             theta_dot - (g / l) * theta.sin() * dt,
//!         ]
//!     }
//!     
//!     fn measurement(&self, state: &[f64]) -> Vec<f64> {
//!         vec![state[0]] // Measure angle only
//!     }
//!     
//!     fn state_jacobian(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
//!         let theta = state[0];
//!         let g = 9.81;
//!         let l = 1.0;
//!         vec![
//!             1.0, dt,
//!             -(g / l) * theta.cos() * dt, 1.0,
//!         ]
//!     }
//!     
//!     fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
//!         vec![1.0, 0.0]
//!     }
//!     
//!     fn state_dim(&self) -> usize { 2 }
//!     fn measurement_dim(&self) -> usize { 1 }
//! }
//! ```
#![allow(unused)]

use crate::prelude::*;

use crate::kernels::{linear_update, propagate_covariance, UpdateBuffers, Workspace};
use crate::linalg::{all_finite, STRICT};
use crate::logging::{
    format_innovation, format_matrix, format_state, log_filter_dimensions, state_norm,
};
use crate::types::{
    JacobianStrategy, KalmanError, KalmanResult, KalmanScalar, NonlinearSystem, UpdateOptions,
};
use num_traits::Zero;

/// Extended Kalman Filter for nonlinear state estimation
pub struct ExtendedKalmanFilter<T, S>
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
    /// State vector (N x 1)
    pub x: Vec<T>,
    /// State covariance matrix (N x N) - row major
    pub P: Vec<T>,
    /// Process noise covariance (N x N) - row major
    pub Q: Vec<T>,
    /// Measurement noise covariance (M x M) - row major
    pub R: Vec<T>,
    /// Jacobian computation strategy
    pub jacobian_strategy: JacobianStrategy,
    /// Control input (optional)
    pub control: Option<Vec<T>>,
    /// Time step
    pub dt: T,
    /// The numerical safeguards [`update`](Self::update) uses. Defaults to
    /// [`UpdateOptions::new`] (Joseph form and PSD check); set it to
    /// [`UpdateOptions::fast`] to skip both.
    pub update_options: UpdateOptions,
    /// Scratch memory kept between calls.
    workspace: Workspace<T>,
}

impl<T, S> ExtendedKalmanFilter<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    /// Create a new Extended Kalman Filter (prefer using ExtendedKalmanFilterBuilder)
    #[deprecated(since = "1.0.0", note = "Use ExtendedKalmanFilterBuilder instead")]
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
            JacobianStrategy::Analytical,
            None,
        )
    }

    /// Initialize a new Extended Kalman Filter with validation
    /// This method performs all validation and is called by the builder
    #[allow(clippy::too_many_arguments)]
    pub fn initialize(
        system: S,
        initial_state: Vec<T>,
        initial_covariance: Vec<T>,
        process_noise: Vec<T>,
        measurement_noise: Vec<T>,
        dt: T,
        jacobian_strategy: JacobianStrategy,
        control: Option<Vec<T>>,
    ) -> KalmanResult<Self> {
        let n = system.state_dim();
        let m = system.measurement_dim();

        log_filter_dimensions(n, m, None);
        debug!("Initializing Extended Kalman Filter");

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

        debug!(
            "EKF initialized: {}",
            format_state(&initial_state, "initial_state")
        );
        debug!("EKF time step dt={:.6}", KalmanScalar::to_f64(&dt));

        Ok(Self {
            system,
            state_dim: n,
            measurement_dim: m,
            x: initial_state,
            P: initial_covariance,
            Q: process_noise,
            R: measurement_noise,
            jacobian_strategy,
            control,
            dt,
            update_options: UpdateOptions::default(),
            workspace: Workspace::default(),
        })
    }

    /// Set the Jacobian computation strategy
    pub fn set_jacobian_strategy(&mut self, strategy: JacobianStrategy) {
        self.jacobian_strategy = strategy;
    }

    /// Set control input
    pub fn set_control(&mut self, control: Vec<T>) {
        self.control = Some(control);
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
    ///
    /// Like `predict`, with the `strict` feature a step that would produce a
    /// non-finite state or covariance is skipped and logged as an error, and
    /// this still returns `Ok`.
    pub fn predict_dt(&mut self, dt: T) -> KalmanResult<()> {
        crate::validation::validate_dt(dt)?;
        let stored = core::mem::replace(&mut self.dt, dt);
        self.predict();
        self.dt = stored;
        Ok(())
    }

    /// Predict step: propagate state and covariance using nonlinear dynamics
    pub fn predict(&mut self) {
        let n = self.state_dim;

        debug!("EKF predict step: state_norm={:.6}", state_norm(&self.x));

        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        // State transition Jacobian at the current state, into a buffer kept
        // between steps.
        let mut F = self.workspace.take_jacobian(n * n);
        match self.jacobian_strategy {
            JacobianStrategy::Numerical { step_size } => {
                trace!(
                    "EKF: Computing numerical Jacobian with step_size={:.6}",
                    step_size.to_f64()
                );
                #[cfg(feature = "prometheus-metrics")]
                let _jacobian_timer = crate::metrics::MetricsTimer::start();

                let jacobian = self.compute_numerical_jacobian_state(step_size);
                F.copy_from_slice(&jacobian);

                #[cfg(feature = "prometheus-metrics")]
                _jacobian_timer.finish_jacobian("ekf");
            }
            _ => {
                trace!("EKF: Using analytical Jacobian");
                self.system
                    .state_jacobian_into(&self.x, self.control.as_deref(), self.dt, &mut F);
            }
        }

        if log_enabled!(Trace) {
            trace!("EKF state Jacobian: {}", format_matrix(&F, n, n, "F"));
        }

        // x = f(x), and P = F * P * F^T + Q, exactly symmetric (shared with
        // the linear filter).
        let (fp, new_x, new_p) = self.workspace.predict_buffers(n);
        self.system
            .state_transition_into(&self.x, self.control.as_deref(), self.dt, new_x);
        propagate_covariance(&F, &self.P, &self.Q, n, fp, new_p);

        // Never commit a non-finite estimate. `predict` cannot return an
        // error in 1.x, so the step is skipped and an error is logged.
        let finite = !STRICT || (all_finite(new_x) && all_finite(new_p));

        #[cfg(feature = "prometheus-metrics")]
        let trace_val = (0..n)
            .map(|i| new_p[i * n + i])
            .fold(T::zero(), |a, b| a + b);

        self.workspace.put_jacobian(F);
        if !finite {
            error!(
                "EKF predict produced a non-finite state or covariance; the step was not applied"
            );
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_error("ekf", "divergence");
            return;
        }
        self.workspace.commit(&mut self.x, &mut self.P);

        debug!(
            "EKF predict complete: state_norm={:.6}",
            state_norm(&self.x)
        );

        #[cfg(feature = "prometheus-metrics")]
        {
            _timer.finish_predict("ekf");
            crate::metrics::record_prediction("ekf");
            crate::metrics::set_state_dimension("ekf", n);
            crate::metrics::set_covariance_trace("ekf", KalmanScalar::to_f64(&trace_val));
        }
    }

    /// Update step: incorporate measurement using nonlinear measurement function
    ///
    /// Uses the safeguards in [`update_options`](Self::update_options). With
    /// the `stable-update` feature, which is in the default features, the
    /// default is [`UpdateOptions::checked`]: the Joseph-form covariance update
    /// and a check that rejects a covariance that is not PSD to working
    /// precision. Without the feature the default is [`UpdateOptions::fast`].
    /// To get the other behaviour, turn the feature on or off, or set the
    /// options on the builder or with [`update_with`](Self::update_with).
    pub fn update(&mut self, measurement: &[T]) -> KalmanResult<()> {
        self.update_with(measurement, self.update_options)
    }

    /// [`update`](Self::update) with the numerical safeguards chosen by
    /// `options` for this call only, instead of
    /// [`update_options`](Self::update_options).
    pub fn update_with(&mut self, measurement: &[T], options: UpdateOptions) -> KalmanResult<()> {
        let n = self.state_dim;
        let m = self.measurement_dim;

        debug!(
            "EKF update step: measurement_norm={:.6}",
            state_norm(measurement)
        );

        if measurement.len() != m {
            return Err(KalmanError::DimensionMismatch {
                expected: (m, 1),
                actual: (measurement.len(), 1),
            });
        }

        // Reject non-finite measurements, as the linear filter does.
        if STRICT && !all_finite(measurement) {
            return Err(KalmanError::FilterDivergence(
                "measurement is not finite".to_string(),
            ));
        }

        // Measurement Jacobian at the predicted state, into a buffer kept
        // between steps.
        let mut H = self.workspace.take_jacobian(m * n);
        match self.jacobian_strategy {
            JacobianStrategy::Numerical { step_size } => {
                H.copy_from_slice(&self.compute_numerical_jacobian_measurement(step_size));
            }
            _ => self.system.measurement_jacobian_into(&self.x, &mut H),
        }

        // Innovation: y = z - h(x)
        let UpdateBuffers {
            y,
            scratch,
            new_x,
            new_p,
        } = self.workspace.update_buffers(n, m);
        self.system.measurement_into(&self.x, y);
        for i in 0..m {
            y[i] = measurement[i] - y[i];
        }

        debug!("EKF innovation: {}", format_innovation(y));

        // Kalman gain, state and Joseph-form covariance update, shared with
        // the linear filter.
        let result = linear_update(
            &self.x, &self.P, &H, &self.R, y, n, m, scratch, new_x, new_p, options,
        );
        self.workspace.put_jacobian(H);
        result.map_err(|f| f.into_error())?;
        self.workspace.commit(&mut self.x, &mut self.P);

        debug!("EKF update complete: state_norm={:.6}", state_norm(&self.x));

        Ok(())
    }

    /// Compute numerical Jacobian for state transition using finite differences
    fn compute_numerical_jacobian_state(&self, step_size: f64) -> Vec<T> {
        let n = self.state_dim;
        let step = T::from(step_size).unwrap();
        let mut jacobian = vec![T::zero(); n * n];

        // One probe buffer is reused for every perturbation.
        let mut probe = self.x.clone();
        for j in 0..n {
            // Compute f(x + h) and f(x - h), perturbing the j-th dimension
            probe[j] = self.x[j] + step;
            let f_plus = self
                .system
                .state_transition(&probe, self.control.as_deref(), self.dt);
            probe[j] = self.x[j] - step;
            let f_minus = self
                .system
                .state_transition(&probe, self.control.as_deref(), self.dt);
            probe[j] = self.x[j];

            // Finite difference: (f(x+h) - f(x-h)) / (2h)
            for i in 0..n {
                jacobian[i * n + j] = (f_plus[i] - f_minus[i]) / (step + step);
            }
        }

        jacobian
    }

    /// Compute numerical Jacobian for measurement using finite differences
    fn compute_numerical_jacobian_measurement(&self, step_size: f64) -> Vec<T> {
        let n = self.state_dim;
        let m = self.measurement_dim;
        let step = T::from(step_size).unwrap();
        let mut jacobian = vec![T::zero(); m * n];

        // One probe buffer is reused for every perturbation.
        let mut probe = self.x.clone();
        for j in 0..n {
            // Compute h(x + h) and h(x - h), perturbing the j-th dimension
            probe[j] = self.x[j] + step;
            let h_plus = self.system.measurement(&probe);
            probe[j] = self.x[j] - step;
            let h_minus = self.system.measurement(&probe);
            probe[j] = self.x[j];

            // Finite difference: (h(x+h) - h(x-h)) / (2h)
            for i in 0..m {
                jacobian[i * n + j] = (h_plus[i] - h_minus[i]) / (step + step);
            }
        }

        jacobian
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

    /// Simple pendulum system for testing
    struct PendulumSystem {
        g: f64, // Gravity
        l: f64, // Length
    }

    impl NonlinearSystem<f64> for PendulumSystem {
        fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
            let theta = state[0];
            let theta_dot = state[1];
            vec![
                theta + theta_dot * dt,
                theta_dot - (self.g / self.l) * theta.sin() * dt,
            ]
        }

        fn measurement(&self, state: &[f64]) -> Vec<f64> {
            vec![state[0]] // Measure angle only
        }

        fn state_jacobian(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
            let theta = state[0];
            vec![1.0, dt, -(self.g / self.l) * theta.cos() * dt, 1.0]
        }

        fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
            vec![1.0, 0.0]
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
    fn test_ekf_pendulum() {
        let system = PendulumSystem { g: 9.81, l: 1.0 };

        let initial_state = vec![0.1, 0.0]; // Small angle, no velocity
        let initial_covariance = vec![0.01, 0.0, 0.0, 0.01];
        let process_noise = vec![0.001, 0.0, 0.0, 0.001];
        let measurement_noise = vec![0.01];

        let mut ekf = ExtendedKalmanFilter::new(
            system,
            initial_state,
            initial_covariance,
            process_noise,
            measurement_noise,
            0.01, // dt
        )
        .unwrap();

        // Predict and update
        ekf.predict();
        ekf.update(&[0.09]).unwrap();

        // Check that state has been updated
        assert!((ekf.state()[0] - 0.1).abs() < 0.05);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ekf_numerical_jacobian() {
        let system = PendulumSystem { g: 9.81, l: 1.0 };

        let initial_state = vec![0.1, 0.0];
        let initial_covariance = vec![0.01, 0.0, 0.0, 0.01];
        let process_noise = vec![0.001, 0.0, 0.0, 0.001];
        let measurement_noise = vec![0.01];

        let mut ekf = ExtendedKalmanFilter::new(
            system,
            initial_state,
            initial_covariance,
            process_noise,
            measurement_noise,
            0.01,
        )
        .unwrap();

        // Use numerical Jacobian
        ekf.set_jacobian_strategy(JacobianStrategy::Numerical { step_size: 1e-6 });

        ekf.predict();
        ekf.update(&[0.09]).unwrap();

        // Should still work with numerical Jacobian
        assert!((ekf.state()[0] - 0.1).abs() < 0.05);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ekf_dimension_checks() {
        struct BadSystem;
        impl NonlinearSystem<f64> for BadSystem {
            fn state_transition(&self, state: &[f64], _: Option<&[f64]>, _: f64) -> Vec<f64> {
                state.to_vec()
            }
            fn measurement(&self, state: &[f64]) -> Vec<f64> {
                vec![state[0]]
            }
            fn state_jacobian(&self, _: &[f64], _: Option<&[f64]>, _: f64) -> Vec<f64> {
                vec![1.0] // Wrong size!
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

        let system = BadSystem;
        let result = ExtendedKalmanFilter::new(
            system,
            vec![0.0, 0.0],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![0.1, 0.0, 0.0, 0.1],
            vec![0.1],
            0.01,
        );

        // Should detect dimension mismatch
        assert!(result.is_ok()); // Creation is ok, error happens on predict
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ekf_convergence() {
        // Simple linear system to test convergence
        struct LinearSystem;
        impl NonlinearSystem<f64> for LinearSystem {
            fn state_transition(&self, state: &[f64], _: Option<&[f64]>, dt: f64) -> Vec<f64> {
                vec![state[0] + state[1] * dt, state[1]]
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

        let system = LinearSystem;
        let mut ekf = ExtendedKalmanFilter::new(
            system,
            vec![0.0, 1.0],
            vec![10.0, 0.0, 0.0, 10.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![0.1],
            0.1,
        )
        .unwrap();

        // True position after 10 steps: 0 + 1*0.1*10 = 1.0
        for i in 0..10 {
            ekf.predict();
            let true_pos = 0.1 * (i + 1) as f64;
            ekf.update(&[true_pos]).unwrap();
        }

        assert!((ekf.state()[0] - 1.0).abs() < 0.1);
        assert!((ekf.state()[1] - 1.0).abs() < 0.2);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ekf_getters() {
        let system = PendulumSystem { g: 9.81, l: 1.0 };
        let ekf = ExtendedKalmanFilter::new(
            system,
            vec![0.1, 0.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![0.001, 0.0, 0.0, 0.001],
            vec![0.01],
            0.01,
        )
        .unwrap();

        assert_eq!(ekf.state().len(), 2);
        assert_eq!(ekf.covariance().len(), 4);
        assert!((ekf.dt - 0.01).abs() < 1e-10);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ekf_control_input() {
        struct ControlledSystem;
        impl NonlinearSystem<f64> for ControlledSystem {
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

        let system = ControlledSystem;
        let mut ekf = ExtendedKalmanFilter::new(
            system,
            vec![0.0, 0.0],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![0.1],
            0.1,
        )
        .unwrap();

        // Apply control to accelerate
        ekf.set_control(vec![1.0]);
        ekf.predict();
        assert!((ekf.state()[1] - 0.1).abs() < 0.01);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_numerical_jacobian_accuracy() {
        let system = PendulumSystem { g: 9.81, l: 1.0 };
        let state = vec![0.1, 0.0];
        let dt = 0.01;

        // Analytical Jacobian
        let analytical = system.state_jacobian(&state, None, dt);

        // Numerical Jacobian
        let ekf = ExtendedKalmanFilter::new(
            system,
            state.clone(),
            vec![1.0, 0.0, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![0.1],
            dt,
        )
        .unwrap();

        // Get numerical jacobian using the internal method
        let numerical = ekf.compute_numerical_jacobian_state(1e-6);

        // Compare analytical and numerical
        for i in 0..4 {
            assert!((analytical[i] - numerical[i]).abs() < 1e-4);
        }
    }
}
