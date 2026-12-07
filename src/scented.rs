//! Cubature Kalman Filter (CKF) implementation
//!
//! The Cubature Kalman Filter is a specialized variant of the sigma-point Kalman filters
//! that uses a spherical-radial cubature rule for numerical integration. It provides
//! better numerical stability than UKF for high-dimensional systems.
//!
//! # Theory
//!
//! The CKF uses a third-degree spherical-radial cubature rule to approximate the
//! Gaussian weighted integrals. For an n-dimensional state, it generates 2n cubature
//! points located on the surface of a hypersphere.
//!
//! ## Cubature Points
//!
//! The cubature points are generated as:
//! - ξᵢ = √n * eᵢ for i = 1, ..., n (positive direction)
//! - ξᵢ = -√n * eᵢ₋ₙ for i = n+1, ..., 2n (negative direction)
//!
//! where eᵢ is the i-th unit vector.
//!
//! All cubature points have equal weight: wᵢ = 1/(2n)
#![allow(unused)]

use crate::prelude::*;

use crate::kernels::{
    points_cross_covariance, points_mean, sigma_update, spd_sqrt, spread_points, symmetrize,
    transform_points,
};

use crate::logging::{format_innovation, format_state, log_filter_dimensions, state_norm};
use crate::types::{KalmanError, KalmanResult, KalmanScalar, NonlinearSystem};
use num_traits::{One, Zero};

/// Cubature Kalman Filter for nonlinear state estimation
///
/// The CKF is particularly well-suited for high-dimensional systems where
/// numerical stability is critical. Unlike UKF, it doesn't require tuning
/// parameters and provides consistent performance across different dimensions.
pub struct CubatureKalmanFilter<T, S>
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
    /// Cubature points matrix (N x 2N) - column major
    pub cubature_points: Vec<T>,
    /// Weight for each cubature point (always 1/2n)
    pub weight: T,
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
impl<T, S> crate::parallel::Tuned for CubatureKalmanFilter<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    fn tuning(&mut self) -> &mut crate::ParallelTuning {
        &mut self.parallel_tuning
    }
}

impl<T, S> CubatureKalmanFilter<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    /// Create a new Cubature Kalman Filter
    #[deprecated(
        since = "1.0.0-alpha0",
        note = "Use CubatureKalmanFilterBuilder instead"
    )]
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
            None,
        )
    }

    /// Initialize a new Cubature Kalman Filter (internal method)
    pub fn initialize(
        system: S,
        initial_state: Vec<T>,
        initial_covariance: Vec<T>,
        process_noise: Vec<T>,
        measurement_noise: Vec<T>,
        dt: T,
        control: Option<Vec<T>>,
    ) -> KalmanResult<Self> {
        let n = system.state_dim();
        let m = system.measurement_dim();

        log_filter_dimensions(n, m, None);
        debug!(
            "Cubature Kalman Filter: Initializing with {} cubature points",
            2 * n
        );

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

        // Cubature weight is always 1/(2n)
        let weight = T::one() / T::from(2 * n).unwrap();

        let mut filter = Self {
            system,
            state_dim: n,
            measurement_dim: m,
            x: initial_state,
            P: initial_covariance,
            Q: process_noise,
            R: measurement_noise,
            cubature_points: vec![T::zero(); n * 2 * n],
            weight,
            control,
            dt,
            #[cfg(feature = "parallel")]
            parallel_tuning: crate::ParallelTuning::default(),
        };

        Ok(filter)
    }

    /// Set control input
    pub fn set_control(&mut self, control: Vec<T>) {
        self.control = Some(control);
    }

    /// Generate cubature points from current state and covariance
    fn generate_cubature_points(&mut self) -> KalmanResult<()> {
        let n = self.state_dim;

        trace!(
            "CKF: Generating {} cubature points with weight={:.6}",
            2 * n,
            KalmanScalar::to_f64(&self.weight)
        );

        self.cubature_points = self.points_from_state()?.1;

        trace!(
            "CKF: Generated cubature points around {}",
            format_state(&self.x, "state")
        );

        Ok(())
    }

    /// Cubature points (`n x 2n`) spread around the current state along the
    /// Cholesky square root of the current covariance, scaled by `sqrt(n)`,
    /// as offsets centred on the state and as absolute points.
    fn points_from_state(&self) -> KalmanResult<(Vec<T>, Vec<T>)> {
        let n = self.state_dim;
        let num = 2 * n;
        let L = spd_sqrt(&self.P, n)?;
        let mut offsets = vec![T::zero(); n * num];
        let scale = T::from(n).unwrap().sqrt();
        spread_points(&vec![T::zero(); n], &L, n, scale, false, &mut offsets);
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

    /// Predict step: propagate state and covariance using cubature points
    pub fn predict(&mut self) -> KalmanResult<()> {
        self.predict_with(|f, points, n, num| {
            transform_points(points, n, num, n, |point, out| {
                f.system
                    .state_transition_into(point, f.control.as_deref(), f.dt, out)
            })
        })
    }

    /// Parallel version of [`Self::predict`]: the cubature points are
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
        let num_points = 2 * n;

        debug!(
            "CKF predict: {} prior={:.4}",
            format_state(&self.x, "state"),
            state_norm(&self.x)
        );

        // Generate cubature points
        self.generate_cubature_points()?;

        // Propagate the points through the state transition, then take their
        // weighted mean and covariance (plus Q), exactly symmetric.
        let transformed = transform(self, &self.cubature_points, n, num_points);
        let new_x = points_mean(&transformed, n, num_points, |_| self.weight);
        let mut new_P = points_cross_covariance(
            &transformed,
            &new_x,
            n,
            &transformed,
            &new_x,
            n,
            num_points,
            |_| self.weight,
            Some(&self.Q),
        );
        symmetrize(&mut new_P, n);

        debug!(
            "CKF predict: {} posterior={:.4}",
            format_state(&new_x, "state"),
            state_norm(&new_x)
        );

        self.x = new_x;
        self.P = new_P;
        self.cubature_points = transformed;

        Ok(())
    }

    /// Update step: incorporate measurement using cubature points
    pub fn update(&mut self, measurement: &[T]) -> KalmanResult<()> {
        self.update_with(measurement, |f, points, n, num, m| {
            transform_points(points, n, num, m, |point, out| {
                f.system.measurement_into(point, out)
            })
        })
    }

    /// Parallel version of [`Self::update`]: the cubature points are mapped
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
        let num_points = 2 * n;

        if measurement.len() != m {
            return Err(KalmanError::DimensionMismatch {
                expected: (m, 1),
                actual: (measurement.len(), 1),
            });
        }

        debug!("CKF update: {}", format_state(measurement, "measurement"));

        // Draw points from the predicted state and covariance (which includes
        // the process noise), map them through the measurement function, and
        // apply the shared sigma-point update (Cholesky solve with S).
        let (offsets, x_points) = self.points_from_state()?;
        let z_points = transform(self, &x_points, n, num_points, m);
        let (new_x, new_P, y) = sigma_update(
            &self.x,
            &offsets,
            &z_points,
            &self.R,
            measurement,
            n,
            m,
            num_points,
            |_| self.weight,
            |_| self.weight,
        )
        .map_err(|f| f.into_error())?;

        debug!("CKF update: {}", format_innovation(&y));

        self.x = new_x;
        self.P = new_P;

        debug!(
            "CKF update: {} posterior={:.4}",
            format_state(&self.x, "state"),
            state_norm(&self.x)
        );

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

    /// Simple nonlinear system for testing
    struct NonlinearSystem2D;

    impl NonlinearSystem<f64> for NonlinearSystem2D {
        fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
            let x = state[0];
            let y = state[1];

            // Nonlinear dynamics with rotation
            vec![
                x * (1.0 - 0.1 * dt) + y * 0.1 * dt,
                -x * 0.1 * dt + y * (1.0 - 0.1 * dt),
            ]
        }

        fn measurement(&self, state: &[f64]) -> Vec<f64> {
            // Nonlinear measurement: distance from origin
            vec![(state[0].powi(2) + state[1].powi(2)).sqrt()]
        }

        fn state_jacobian(&self, _state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
            unreachable!("CKF doesn't need Jacobians")
        }

        fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
            unreachable!("CKF doesn't need Jacobians")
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
    fn test_ckf_basic() {
        let system = NonlinearSystem2D;

        let initial_state = vec![1.0, 0.0];
        let initial_covariance = vec![0.1, 0.0, 0.0, 0.1];
        let process_noise = vec![0.01, 0.0, 0.0, 0.01];
        let measurement_noise = vec![0.1];

        let mut ckf = CubatureKalmanFilter::new(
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
            ckf.predict().unwrap();
            let measurement = vec![1.0]; // Simulated measurement
            ckf.update(&measurement).unwrap();
        }

        // Check that filter is stable
        let cov = ckf.covariance();
        assert!(cov[0] > 0.0 && cov[0] < 10.0); // Reasonable covariance
        assert!(cov[3] > 0.0 && cov[3] < 10.0); // Diagonal element
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_ckf_weight() {
        let system = NonlinearSystem2D;

        let initial_state = vec![1.0, 0.0];
        let initial_covariance = vec![0.1, 0.0, 0.0, 0.1];
        let process_noise = vec![0.01, 0.0, 0.0, 0.01];
        let measurement_noise = vec![0.1];

        let ckf = CubatureKalmanFilter::new(
            system,
            initial_state,
            initial_covariance,
            process_noise,
            measurement_noise,
            0.01,
        )
        .unwrap();

        // Check cubature weight is 1/(2n) = 1/4 for 2D system
        assert!((ckf.weight - 0.25).abs() < 1e-10);
    }

    /// Scalar identity system, for checking the covariance update alone.
    struct Identity1D;

    impl<T: KalmanScalar> NonlinearSystem<T> for Identity1D {
        fn state_transition(&self, state: &[T], _control: Option<&[T]>, _dt: T) -> Vec<T> {
            state.to_vec()
        }
        fn measurement(&self, state: &[T]) -> Vec<T> {
            state.to_vec()
        }
        fn state_jacobian(&self, _state: &[T], _control: Option<&[T]>, _dt: T) -> Vec<T> {
            unreachable!("CKF doesn't need Jacobians")
        }
        fn measurement_jacobian(&self, _state: &[T]) -> Vec<T> {
            unreachable!("CKF doesn't need Jacobians")
        }
        fn state_dim(&self) -> usize {
            1
        }
        fn measurement_dim(&self) -> usize {
            1
        }
    }

    /// With a tiny R in f32, the posterior variance must stay positive
    /// (about R) so the next predict can spread its points (PR #8 review).
    #[test]
    fn test_ckf_tiny_measurement_noise_f32_keeps_variance() {
        let mut ckf = CubatureKalmanFilter::<f32, _>::initialize(
            Identity1D,
            vec![0.0],
            vec![1.0],
            vec![0.0],
            vec![1e-7],
            1.0,
            None,
        )
        .unwrap();
        ckf.predict().unwrap();
        ckf.update(&[0.0]).unwrap();
        assert!(ckf.covariance()[0] > 0.0, "P = {}", ckf.covariance()[0]);
        ckf.predict().unwrap();
    }

    /// With Q and R far below P in f64, the update must not commit a
    /// negative variance (PR #8 review).
    #[test]
    fn test_ckf_tiny_noise_f64_never_commits_negative_variance() {
        let mut ckf = CubatureKalmanFilter::<f64, _>::initialize(
            Identity1D,
            vec![0.0],
            vec![0.01],
            vec![1e-20],
            vec![1e-20],
            1.0,
            None,
        )
        .unwrap();
        ckf.predict().unwrap();
        let before = ckf.covariance()[0];
        match ckf.update(&[0.0]) {
            Ok(()) => assert!(ckf.covariance()[0] >= 0.0, "P = {}", ckf.covariance()[0]),
            Err(_) => assert_eq!(ckf.covariance()[0], before),
        }
    }

    /// With variances near the top of the f64 range, the update must not
    /// overflow when the posterior is representable (PR #8 review).
    #[test]
    fn test_ckf_huge_covariance_f64_does_not_overflow() {
        let (p, r) = (1e308, 1e306);
        let mut ckf = CubatureKalmanFilter::<f64, _>::initialize(
            Identity1D,
            vec![0.0],
            vec![p],
            vec![0.0],
            vec![r],
            1.0,
            None,
        )
        .unwrap();
        ckf.predict().unwrap();
        ckf.update(&[0.0]).unwrap();
        let expected = p / (p + r) * r;
        let got = ckf.covariance()[0];
        assert!(
            ((got - expected) / expected).abs() < 1e-9,
            "P = {got:e}, expected {expected:e}"
        );
    }

    /// With R far below P in f64, the posterior variance must stay near R
    /// instead of rounding to zero, so the next predict still works
    /// (PR #8 review).
    #[test]
    fn test_ckf_noise_below_rounding_of_p_keeps_variance() {
        let (p, r) = (0.2, 2e-18);
        let mut ckf = CubatureKalmanFilter::<f64, _>::initialize(
            Identity1D,
            vec![0.0],
            vec![p],
            vec![0.0],
            vec![r],
            1.0,
            None,
        )
        .unwrap();
        ckf.predict().unwrap();
        ckf.update(&[0.0]).unwrap();
        let expected = p / (p + r) * r;
        let got = ckf.covariance()[0];
        assert!(
            ((got - expected) / expected).abs() < 1e-9,
            "P = {got:e}, expected {expected:e}"
        );
        ckf.predict().unwrap();
    }

    /// Scalar system with identity dynamics whose measurement carries no
    /// information about the state.
    struct Uninformative1D;

    impl<T: KalmanScalar> NonlinearSystem<T> for Uninformative1D {
        fn state_transition(&self, state: &[T], _control: Option<&[T]>, _dt: T) -> Vec<T> {
            state.to_vec()
        }
        fn measurement(&self, _state: &[T]) -> Vec<T> {
            vec![T::zero()]
        }
        fn state_jacobian(&self, _state: &[T], _control: Option<&[T]>, _dt: T) -> Vec<T> {
            unreachable!("CKF doesn't need Jacobians")
        }
        fn measurement_jacobian(&self, _state: &[T]) -> Vec<T> {
            unreachable!("CKF doesn't need Jacobians")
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
    fn test_ckf_uninformative_update_keeps_covariance_at_large_state() {
        let x = 2f64.powi(56);
        let mut ckf = CubatureKalmanFilter::<f64, _>::initialize(
            Uninformative1D,
            vec![x],
            vec![1.0],
            vec![1.0],
            vec![1.0],
            1.0,
            None,
        )
        .unwrap();
        ckf.predict().unwrap();
        let before = ckf.covariance()[0];
        ckf.update(&[0.0]).unwrap();
        assert_eq!(ckf.covariance()[0], before);
        assert_eq!(ckf.state()[0], x);
        ckf.predict().unwrap();
    }
}
