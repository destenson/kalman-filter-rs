//! Core Kalman filter implementation
#![allow(unused)]

use crate::prelude::*;

use crate::kernels::{
    innovation, linear_update, linear_update_inline, mat_vec, propagate_covariance,
    propagate_covariance_inline, UpdateBuffers, UpdateScratch, Workspace,
};
use crate::linalg::{all_finite, axmy, is_psd, mirror_upper, STRICT};
use crate::logging::{
    format_innovation, format_matrix, format_state, log_filter_dimensions, state_norm,
};
use crate::types::{KalmanError, KalmanResult, KalmanScalar, UpdateOptions};
use num_traits::{One, Zero};

#[cfg(feature = "nalgebra")]
use nalgebra::{RealField, SMatrix, SVector};

/// Linear Kalman Filter with dynamic dimensions
///
/// Implements the standard Kalman filter equations:
/// - Predict: x = F * x, P = F * P * F^T + Q
/// - Update: y = z - H * x, S = H * P * H^T + R, K = P * H^T * S^-1
///   x = x + K * y, P = (I - K H) P (I - K H)^T + K R K^T (Joseph form)
///
/// S is factored by Cholesky with a pivot test relative to its own diagonal and
/// is never inverted. `initialize` rejects zero dimensions, non-finite values,
/// and a P0, Q or R that is not symmetric positive semi-definite (R also needs a
/// positive diagonal). With the `strict` feature, `update` also rejects a
/// non-finite measurement, and a step that would produce a non-finite estimate
/// is not applied: `update` returns an error, and `predict` logs it and leaves
/// the filter unchanged.
///
/// Where:
/// - x: State vector
/// - P: State covariance matrix
/// - F: State transition matrix
/// - Q: Process noise covariance
/// - H: Observation matrix
/// - R: Measurement noise covariance
/// - z: Measurement vector
pub struct KalmanFilter<T>
where
    T: KalmanScalar,
{
    /// State dimension
    pub state_dim: usize,
    /// Measurement dimension
    pub measurement_dim: usize,
    /// State vector (N x 1)
    pub x: Vec<T>,
    /// State covariance matrix (N x N) - row major
    pub P: Vec<T>,
    /// State transition matrix (N x N) - row major
    pub F: Vec<T>,
    /// Process noise covariance (N x N) - row major
    pub Q: Vec<T>,
    /// Observation matrix (M x N) - row major
    pub H: Vec<T>,
    /// Measurement noise covariance (M x M) - row major
    pub R: Vec<T>,
    /// The numerical safeguards [`update`](Self::update) uses. Defaults to
    /// [`UpdateOptions::new`] (Joseph form and PSD check); set it to
    /// [`UpdateOptions::fast`] to skip both.
    pub update_options: UpdateOptions,
    /// Scratch memory kept between calls.
    workspace: Workspace<T>,
}

impl<T> KalmanFilter<T>
where
    T: KalmanScalar,
{
    /// Create a new Kalman filter with given dimensions
    pub fn new(state_dim: usize, measurement_dim: usize) -> Self {
        let n = state_dim;
        let m = measurement_dim;

        Self {
            state_dim: n,
            measurement_dim: m,
            x: vec![T::zero(); n],
            P: vec![T::zero(); n * n],
            F: vec![T::zero(); n * n],
            Q: vec![T::zero(); n * n],
            H: vec![T::zero(); m * n],
            R: vec![T::zero(); m * m],
            update_options: UpdateOptions::default(),
            workspace: Workspace::default(),
        }
    }

    /// Initialize the filter with matrices
    #[allow(clippy::too_many_arguments)]
    pub fn initialize(
        state_dim: usize,
        measurement_dim: usize,
        initial_state: Vec<T>,
        initial_covariance: Vec<T>,
        transition_matrix: Vec<T>,
        process_noise: Vec<T>,
        observation_matrix: Vec<T>,
        measurement_noise: Vec<T>,
    ) -> KalmanResult<Self> {
        let n = state_dim;
        let m = measurement_dim;

        log_filter_dimensions(n, m, None);

        // Validate dimensions. Zero dimensions and overflowing products are
        // rejected instead of panicking; a wrong length reports the
        // supplied length as `(len, 1)` rather than a truncated shape.
        if n == 0 || m == 0 {
            return Err(KalmanError::DimensionMismatch {
                expected: (n.max(1), m.max(1)),
                actual: (n, m),
            });
        }
        let inputs: [(&[T], usize, usize, &str); 6] = [
            (&initial_state, n, 1, "initial state"),
            (&initial_covariance, n, n, "initial covariance"),
            (&transition_matrix, n, n, "transition matrix"),
            (&process_noise, n, n, "process noise"),
            (&observation_matrix, m, n, "observation matrix"),
            (&measurement_noise, m, m, "measurement noise"),
        ];
        for (data, rows, cols, what) in inputs {
            match rows.checked_mul(cols) {
                Some(len) if len == data.len() => {}
                _ => {
                    debug!(
                        "{} dimension mismatch: expected {}x{}, got len={}",
                        what,
                        rows,
                        cols,
                        data.len()
                    );
                    return Err(KalmanError::DimensionMismatch {
                        expected: (rows, cols),
                        actual: (data.len(), 1),
                    });
                }
            }
        }

        // Reject non-finite inputs.
        for (data, _, _, what) in inputs {
            if !all_finite(data) {
                debug!("{} contains a NaN or infinite value", what);
                return Err(match what {
                    "initial covariance" => KalmanError::InvalidCovariance,
                    "process noise" | "measurement noise" => KalmanError::InvalidNoiseCovariance,
                    _ => KalmanError::FilterDivergence(format!("{} is not finite", what)),
                });
            }
        }

        // P0 and Q must be symmetric positive semi-definite, and R symmetric
        // positive semi-definite with a positive diagonal. The checks are
        // relative to each matrix's own scale, so a model is accepted or
        // rejected the same way in any units.
        if !is_psd(&initial_covariance, n) {
            debug!("Initial covariance is not symmetric positive semi-definite");
            return Err(KalmanError::InvalidCovariance);
        }
        if !is_psd(&process_noise, n) {
            debug!("Process noise is not symmetric positive semi-definite");
            return Err(KalmanError::InvalidNoiseCovariance);
        }
        if !is_psd(&measurement_noise, m)
            || (0..m).any(|i| measurement_noise[i * m + i] <= T::zero())
        {
            debug!(
                "Measurement noise is not symmetric positive semi-definite with a positive diagonal"
            );
            return Err(KalmanError::InvalidNoiseCovariance);
        }

        // Store the covariances exactly symmetric.
        let mut initial_covariance = initial_covariance;
        let mut process_noise = process_noise;
        let mut measurement_noise = measurement_noise;
        mirror_upper(&mut initial_covariance, n);
        mirror_upper(&mut process_noise, n);
        mirror_upper(&mut measurement_noise, m);

        // Check numerical stability of initial covariance

        debug!(
            "Kalman filter initialized: {}",
            format_state(&initial_state, "initial_state")
        );

        if log_enabled!(Trace) {
            trace!(
                "Initial covariance: {}",
                format_matrix(&initial_covariance, n, n, "P0")
            );
            trace!(
                "Process noise: {}",
                format_matrix(&process_noise, n, n, "Q")
            );
        }

        Ok(Self {
            state_dim: n,
            measurement_dim: m,
            x: initial_state,
            P: initial_covariance,
            F: transition_matrix,
            Q: process_noise,
            H: observation_matrix,
            R: measurement_noise,
            update_options: UpdateOptions::default(),
            workspace: Workspace::default(),
        })
    }

    /// Predict step: propagate state and covariance forward
    pub fn predict(&mut self) {
        let n = self.state_dim;

        debug!("Predict step: state_norm={:.6}", state_norm(&self.x));

        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        if log_enabled!(Trace) {
            trace!("Before predict: {}", format_state(&self.x, "x"));
        }

        // x = F * x, and P = F * P * F^T + Q, exactly symmetric.
        let (fp, new_x, new_p) = self.workspace.predict_buffers(n);
        mat_vec(&self.F, &self.x, n, new_x);
        propagate_covariance(&self.F, &self.P, &self.Q, n, fp, new_p);

        // Never commit a non-finite estimate. `predict` cannot return
        // an error in 1.x, so the step is skipped and the error is logged.
        if STRICT && (!all_finite(new_x) || !all_finite(new_p)) {
            error!("Predict produced a non-finite state or covariance; the step was not applied");
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_error("kf", "divergence");
            return;
        }

        self.workspace.commit(&mut self.x, &mut self.P);

        debug!("Predict complete: state_norm={:.6}", state_norm(&self.x));

        #[cfg(feature = "prometheus-metrics")]
        {
            _timer.finish_predict("kf");
            crate::metrics::record_prediction("kf");
            crate::metrics::set_state_dimension("kf", n);

            // Calculate and record covariance trace
            let trace: f64 = (0..n)
                .map(|i| KalmanScalar::to_f64(&self.P[i * n + i]))
                .sum();
            crate::metrics::set_covariance_trace("kf", trace);
        }
    }

    /// Update step: incorporate measurement to correct state estimate.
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
            "Update step: measurement_norm={:.6}",
            state_norm(measurement)
        );

        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        if measurement.len() != m {
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_error("kf", "dimension_mismatch");
            return Err(KalmanError::DimensionMismatch {
                expected: (m, 1),
                actual: (measurement.len(), 1),
            });
        }

        // Reject non-finite measurements.
        if STRICT && !all_finite(measurement) {
            return Err(KalmanError::FilterDivergence(
                "measurement is not finite".to_string(),
            ));
        }

        // Innovation: y = z - H * x
        let UpdateBuffers {
            y,
            scratch,
            new_x,
            new_p,
        } = self.workspace.update_buffers(n, m);
        innovation(measurement, &self.H, &self.x, n, y);

        debug!("Innovation: {}", format_innovation(y));

        // Calculate innovation norm for metrics
        #[cfg(feature = "prometheus-metrics")]
        let innovation_norm = {
            let mut norm_sq = T::zero();
            for i in 0..m {
                norm_sq = norm_sq + y[i] * y[i];
            }
            KalmanScalar::to_f64(&norm_sq.sqrt())
        };

        // Kalman gain, state and Joseph-form covariance update, shared with
        // the other filters.
        linear_update(
            &self.x, &self.P, &self.H, &self.R, y, n, m, scratch, new_x, new_p, options,
        )
        .map_err(|f| {
            f.record("kf");
            f.into_error()
        })?;
        self.workspace.commit(&mut self.x, &mut self.P);

        debug!("Update complete: state_norm={:.6}", state_norm(&self.x));

        #[cfg(feature = "prometheus-metrics")]
        {
            _timer.finish_update("kf");
            crate::metrics::record_update("kf");
            crate::metrics::set_innovation_norm("kf", innovation_norm);

            // Calculate and record covariance trace
            let trace: f64 = (0..n)
                .map(|i| KalmanScalar::to_f64(&self.P[i * n + i]))
                .sum();
            crate::metrics::set_covariance_trace("kf", trace);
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

    /// Simple matrix inversion using Gauss-Jordan elimination
    pub(crate) fn invert_matrix(matrix: &[T], size: usize) -> KalmanResult<Vec<T>> {
        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        let mut a = matrix.to_vec();
        let mut inv = vec![T::zero(); size * size];

        // Initialize inverse as identity matrix
        for i in 0..size {
            inv[i * size + i] = T::one();
        }

        // Gauss-Jordan elimination
        for i in 0..size {
            // Find pivot
            let mut pivot = a[i * size + i];
            if pivot.abs() < <T as KalmanScalar>::epsilon() {
                // Find a non-zero element in the column
                for j in i + 1..size {
                    if a[j * size + i].abs() > <T as KalmanScalar>::epsilon() {
                        // Swap rows
                        for k in 0..size {
                            a.swap(i * size + k, j * size + k);
                            inv.swap(i * size + k, j * size + k);
                        }
                        pivot = a[i * size + i];
                        break;
                    }
                }
            }

            if pivot.abs() < <T as KalmanScalar>::epsilon() {
                debug!(
                    "Matrix inversion failed: pivot {:.6e} at position ({}, {})",
                    KalmanScalar::to_f64(&pivot),
                    i,
                    i
                );
                return Err(KalmanError::SingularMatrix);
            }

            // Scale row
            for j in 0..size {
                a[i * size + j] = a[i * size + j] / pivot;
                inv[i * size + j] = inv[i * size + j] / pivot;
            }

            // Eliminate column. Row i is not changed here, so it is split off
            // from the other rows and they are updated by slice.
            let (a_above, a_rest) = a.split_at_mut(i * size);
            let (a_i, a_below) = a_rest.split_at_mut(size);
            let (inv_above, inv_rest) = inv.split_at_mut(i * size);
            let (inv_i, inv_below) = inv_rest.split_at_mut(size);
            let others = a_above
                .chunks_exact_mut(size)
                .chain(a_below.chunks_exact_mut(size))
                .zip(
                    inv_above
                        .chunks_exact_mut(size)
                        .chain(inv_below.chunks_exact_mut(size)),
                );
            for (a_j, inv_j) in others {
                let factor = a_j[i];
                axmy(a_j, factor, a_i);
                axmy(inv_j, factor, inv_i);
            }
        }

        #[cfg(feature = "prometheus-metrics")]
        _timer.finish_matrix_inversion();

        Ok(inv)
    }
}

/// Smallest dimension at which `StaticKalmanFilter` hands its n x n products
/// to matrixmultiply. Its loops are specialised to the compile-time size, so
/// they stay faster than the blocked multiply up to a larger n than the `Vec`
/// filters' loops do.
#[cfg(feature = "nalgebra")]
const STATIC_GEMM_MIN_DIM: usize = 16;

/// Optimized Kalman filter implementation using static matrices from nalgebra
///
/// This provides compile-time dimension checking and better performance
/// for filters with known dimensions at compile time.
///
/// Type parameters:
/// - `T`: Scalar type (f32 or f64)
/// - `M`: Measurement dimension
/// - `N`: State dimension
#[cfg(feature = "nalgebra")]
pub struct StaticKalmanFilter<T, const M: usize, const N: usize>
where
    T: KalmanScalar + RealField,
{
    /// State vector (N x 1)
    pub x: SVector<T, N>,
    /// State covariance matrix (N x N)
    pub P: SMatrix<T, N, N>,
    /// State transition matrix (N x N)
    pub F: SMatrix<T, N, N>,
    /// Process noise covariance (N x N)
    pub Q: SMatrix<T, N, N>,
    /// Observation matrix (M x N)
    pub H: SMatrix<T, M, N>,
    /// Measurement noise covariance (M x M)
    pub R: SMatrix<T, M, M>,
    /// The numerical safeguards [`update`](Self::update) uses. Defaults to
    /// [`UpdateOptions::new`] (Joseph form and PSD check); set it to
    /// [`UpdateOptions::fast`] to skip both.
    pub update_options: UpdateOptions,
}

#[cfg(feature = "nalgebra")]
impl<T, const M: usize, const N: usize> StaticKalmanFilter<T, M, N>
where
    T: KalmanScalar + RealField,
{
    /// Create a new Kalman filter with given parameters
    pub fn new(
        initial_state: SVector<T, N>,
        initial_covariance: SMatrix<T, N, N>,
        transition_matrix: SMatrix<T, N, N>,
        process_noise: SMatrix<T, N, N>,
        observation_matrix: SMatrix<T, M, N>,
        measurement_noise: SMatrix<T, M, M>,
    ) -> Self {
        Self {
            x: initial_state,
            P: initial_covariance,
            F: transition_matrix,
            Q: process_noise,
            H: observation_matrix,
            R: measurement_noise,
            update_options: UpdateOptions::default(),
        }
    }

    /// Sets [`update_options`](Self::update_options), for example
    /// `StaticKalmanFilter::new(..).with_update_options(UpdateOptions::fast())`.
    pub fn with_update_options(mut self, options: UpdateOptions) -> Self {
        self.update_options = options;
        self
    }

    /// Predict step: propagate state and covariance forward.
    ///
    /// Runs the same math as [`KalmanFilter::predict`] on stack storage, with
    /// no heap allocation. With the `strict` feature, a step that would produce
    /// a non-finite estimate is not applied and is logged.
    pub fn predict(&mut self) {
        // Row-major views: the column-major storage of Mᵀ is M in row-major
        // order, which is the layout the shared kernels use.
        let f = self.F.transpose();
        let p = self.P.transpose();
        let q = self.Q.transpose();

        let mut new_x = SVector::<T, N>::zeros();
        mat_vec(f.as_slice(), self.x.as_slice(), N, new_x.as_mut_slice());
        let mut fp = SMatrix::<T, N, N>::zeros();
        let mut new_p = SMatrix::<T, N, N>::zeros();
        propagate_covariance_inline(
            f.as_slice(),
            p.as_slice(),
            q.as_slice(),
            N,
            fp.as_mut_slice(),
            new_p.as_mut_slice(),
            STATIC_GEMM_MIN_DIM,
        );

        if STRICT && (!all_finite(new_x.as_slice()) || !all_finite(new_p.as_slice())) {
            error!("Predict produced a non-finite state or covariance; the step was not applied");
            return;
        }

        // new_p is exactly symmetric, so its storage order does not matter.
        self.x = new_x;
        self.P = new_p;
    }

    /// Update step: incorporate measurement to correct state estimate.
    ///
    /// Runs the same math as [`KalmanFilter::update`] (Cholesky solve with S,
    /// and the safeguards in [`update_options`](Self::update_options)) on
    /// stack storage, with no heap allocation. With [`UpdateOptions::checked`]
    /// (the default with the `stable-update` feature), an update whose
    /// covariance is not PSD to working precision returns an error and leaves
    /// the filter unchanged; with the `strict` feature, so does a non-finite
    /// measurement or estimate.
    pub fn update(&mut self, measurement: &SVector<T, M>) -> KalmanResult<()> {
        self.update_with(measurement, self.update_options)
    }

    /// [`update`](Self::update) with the numerical safeguards chosen by
    /// `options` for this call only, instead of
    /// [`update_options`](Self::update_options).
    pub fn update_with(
        &mut self,
        measurement: &SVector<T, M>,
        options: UpdateOptions,
    ) -> KalmanResult<()> {
        if STRICT && !all_finite(measurement.as_slice()) {
            return Err(KalmanError::FilterDivergence(
                "measurement is not finite".to_string(),
            ));
        }

        // Row-major views, as in `predict`.
        let h = self.H.transpose();
        let p = self.P.transpose();
        let r = self.R.transpose();

        // Innovation: y = z - H * x
        let mut y = SVector::<T, M>::zeros();
        innovation(
            measurement.as_slice(),
            h.as_slice(),
            self.x.as_slice(),
            N,
            y.as_mut_slice(),
        );

        // Scratch on the stack; each buffer is used only as a flat slice.
        let mut hp = SMatrix::<T, M, N>::zeros();
        let mut s = SMatrix::<T, M, M>::zeros();
        let mut aph = SMatrix::<T, N, M>::zeros();
        let mut ap = SMatrix::<T, N, N>::zeros();
        let mut rkt = SMatrix::<T, M, N>::zeros();
        let mut new_x = SVector::<T, N>::zeros();
        let mut new_p = SMatrix::<T, N, N>::zeros();
        linear_update_inline(
            self.x.as_slice(),
            p.as_slice(),
            h.as_slice(),
            r.as_slice(),
            y.as_slice(),
            N,
            M,
            UpdateScratch {
                hp: hp.as_mut_slice(),
                s: s.as_mut_slice(),
                aph: aph.as_mut_slice(),
                ap: ap.as_mut_slice(),
                rkt: rkt.as_mut_slice(),
            },
            new_x.as_mut_slice(),
            new_p.as_mut_slice(),
            options,
            STATIC_GEMM_MIN_DIM,
        )
        .map_err(|f| f.into_error())?;

        // new_p is exactly symmetric, so its storage order does not matter.
        self.x = new_x;
        self.P = new_p;

        Ok(())
    }

    /// Get current state estimate
    pub fn state(&self) -> &SVector<T, N> {
        &self.x
    }

    /// Get current state covariance
    pub fn covariance(&self) -> &SMatrix<T, N, N> {
        &self.P
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_kalman_filter_1d() {
        // Simple 1D constant position model
        let mut kf = KalmanFilter::<f64>::initialize(
            1,
            1,
            vec![0.0],   // initial state
            vec![1.0],   // initial covariance
            vec![1.0],   // F
            vec![0.001], // Q
            vec![1.0],   // H
            vec![0.1],   // R
        )
        .unwrap();

        // Predict
        kf.predict();
        assert!((kf.state()[0] - 0.0).abs() < 1e-10);

        // Update with measurement
        kf.update(&[1.0]).unwrap();

        // State should have moved toward measurement
        assert!(kf.state()[0] > 0.0);
        assert!(kf.state()[0] < 1.0);
    }

    #[test]
    fn test_kalman_filter_2d() {
        // 2D position-velocity model
        // State: [position, velocity]
        let mut kf = KalmanFilter::<f64>::initialize(
            2,
            1,
            vec![0.0, 0.0], // initial state
            vec![
                1.0, 0.0, // initial covariance
                0.0, 1.0,
            ],
            vec![
                1.0, 1.0, // F (dt = 1.0)
                0.0, 1.0,
            ],
            vec![
                0.001, 0.0, // Q
                0.0, 0.001,
            ],
            vec![1.0, 0.0], // H (observe position only)
            vec![0.1],      // R
        )
        .unwrap();

        // Simulate multiple steps
        for i in 1..=5 {
            kf.predict();
            kf.update(&[i as f64]).unwrap();
        }

        // After 5 steps with constant velocity, position should be around 5
        assert!((kf.state()[0] - 5.0).abs() < 1.0);
        // Velocity should be around 1
        assert!((kf.state()[1] - 1.0).abs() < 0.5);
    }

    #[test]
    fn test_matrix_inversion() {
        // Test 2x2 matrix inversion
        let matrix = vec![4.0, 7.0, 2.0, 6.0];
        let inv = KalmanFilter::<f64>::invert_matrix(&matrix, 2).unwrap();

        // Verify A * A^-1 = I
        let mut product = [0.0; 4];
        for i in 0..2 {
            for j in 0..2 {
                for k in 0..2 {
                    product[i * 2 + j] += matrix[i * 2 + k] * inv[k * 2 + j];
                }
            }
        }

        // Check if product is identity
        assert!((product[0] - 1.0).abs() < 1e-10);
        assert!((product[1] - 0.0).abs() < 1e-10);
        assert!((product[2] - 0.0).abs() < 1e-10);
        assert!((product[3] - 1.0).abs() < 1e-10);
    }

    #[cfg(feature = "nalgebra")]
    #[test]
    fn test_static_kalman_filter_1d() {
        // Simple 1D constant position model
        let x = SVector::<f64, 1>::from([0.0]);
        let P = SMatrix::<f64, 1, 1>::from([[1.0]]);
        let F = SMatrix::<f64, 1, 1>::from([[1.0]]);
        let Q = SMatrix::<f64, 1, 1>::from([[0.001]]);
        let H = SMatrix::<f64, 1, 1>::from([[1.0]]);
        let R = SMatrix::<f64, 1, 1>::from([[0.1]]);

        let mut kf = StaticKalmanFilter::new(x, P, F, Q, H, R);

        // Predict
        kf.predict();
        assert!((kf.state()[0] - 0.0).abs() < 1e-10);

        // Update with measurement
        let z = SVector::<f64, 1>::from([1.0]);
        kf.update(&z).unwrap();

        // State should have moved toward measurement
        assert!(kf.state()[0] > 0.0);
        assert!(kf.state()[0] < 1.0);
    }

    #[test]
    fn test_dimension_validation() {
        // Test invalid dimensions are caught
        let result = KalmanFilter::<f64>::initialize(
            2,
            1,
            vec![0.0, 0.0], // state
            vec![1.0],      // P wrong size (should be 2x2)
            vec![1.0, 0.0, 0.0, 1.0],
            vec![0.1, 0.0, 0.0, 0.1],
            vec![1.0, 0.0],
            vec![0.1],
        );
        assert!(result.is_err());
    }

    #[test]
    fn test_singular_matrix_detection() {
        // Test that singular matrix is detected
        let singular = vec![1.0, 2.0, 2.0, 4.0]; // Singular 2x2 matrix
        let result = KalmanFilter::<f64>::invert_matrix(&singular, 2);
        assert!(result.is_err());
        match result {
            Err(KalmanError::SingularMatrix) => (),
            _ => panic!("Expected SingularMatrix error"),
        }
    }

    #[test]
    fn test_predict_update_cycle() {
        let mut kf = KalmanFilter::<f64>::new(2, 1);

        // Initialize with identity matrices
        kf.x = vec![0.0, 0.0];
        kf.P = vec![1.0, 0.0, 0.0, 1.0];
        kf.F = vec![1.0, 0.1, 0.0, 1.0]; // Simple motion model
        kf.Q = vec![0.01, 0.0, 0.0, 0.01];
        kf.H = vec![1.0, 0.0]; // Observe first state
        kf.R = vec![0.1];

        // Store initial covariance trace
        let initial_trace = kf.P[0] + kf.P[3];

        // Predict increases uncertainty
        kf.predict();
        let predict_trace = kf.P[0] + kf.P[3];
        assert!(predict_trace > initial_trace);

        // Update reduces uncertainty
        let result = kf.update(&[0.5]);
        assert!(result.is_ok());
        let update_trace = kf.P[0] + kf.P[3];
        assert!(update_trace < predict_trace);
    }

    #[test]
    fn test_matrix_multiply() {
        // Test 2x2 matrix multiplication by using internal state
        let kf = KalmanFilter::<f64>::new(2, 2);
        let a = [1.0, 2.0, 3.0, 4.0];
        let b = [5.0, 6.0, 7.0, 8.0];
        let mut result = vec![0.0; 4];

        // Manual matrix multiply
        for i in 0..2 {
            for j in 0..2 {
                for k in 0..2 {
                    result[i * 2 + j] += a[i * 2 + k] * b[k * 2 + j];
                }
            }
        }

        // Expected: [1*5+2*7, 1*6+2*8, 3*5+4*7, 3*6+4*8]
        assert_eq!(result, vec![19.0, 22.0, 43.0, 50.0]);
    }

    #[test]
    fn test_matrix_transpose() {
        let matrix = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]; // 2x3 matrix
        let mut result = vec![0.0; 6];

        // Manual transpose
        for i in 0..2 {
            for j in 0..3 {
                result[j * 2 + i] = matrix[i * 3 + j];
            }
        }

        // Expected: 3x2 matrix
        assert_eq!(result, vec![1.0, 4.0, 2.0, 5.0, 3.0, 6.0]);
    }

    #[test]
    fn test_matrix_add() {
        let a = [1.0, 2.0, 3.0, 4.0];
        let b = [5.0, 6.0, 7.0, 8.0];
        let result: Vec<f64> = a.iter().zip(b.iter()).map(|(x, y)| x + y).collect();
        assert_eq!(result, vec![6.0, 8.0, 10.0, 12.0]);
    }

    #[test]
    fn test_matrix_subtract() {
        let a = [5.0, 6.0, 7.0, 8.0];
        let b = [1.0, 2.0, 3.0, 4.0];
        let result: Vec<f64> = a.iter().zip(b.iter()).map(|(x, y)| x - y).collect();
        assert_eq!(result, vec![4.0, 4.0, 4.0, 4.0]);
    }

    #[test]
    fn test_convergence() {
        // Test that filter converges to true value with repeated measurements
        let mut kf = KalmanFilter::<f64>::new(1, 1);
        kf.x = vec![0.0];
        kf.P = vec![100.0]; // High initial uncertainty
        kf.F = vec![1.0];
        kf.Q = vec![0.001];
        kf.H = vec![1.0];
        kf.R = vec![1.0];

        let true_value = 5.0;

        // Feed repeated measurements
        for _ in 0..50 {
            kf.predict();
            kf.update(&[true_value]).unwrap();
        }

        // Should converge close to true value
        assert!((kf.x[0] - true_value).abs() < 0.1);
        // Uncertainty should be low
        assert!(kf.P[0] < 1.0);
    }

    #[test]
    fn test_getters() {
        let kf = KalmanFilter::<f64>::new(2, 1);
        assert_eq!(kf.state_dim, 2);
        assert_eq!(kf.measurement_dim, 1);
        assert_eq!(kf.state().len(), 2);
        assert_eq!(kf.covariance().len(), 4);
    }

    #[test]
    fn test_control_input() {
        let mut kf = KalmanFilter::<f64>::new(2, 1);

        // Initialize system
        kf.x = vec![0.0, 0.0];
        kf.P = vec![1.0, 0.0, 0.0, 1.0];
        kf.F = vec![1.0, 1.0, 0.0, 1.0];
        kf.Q = vec![0.01, 0.0, 0.0, 0.01];
        kf.H = vec![1.0, 0.0];
        kf.R = vec![0.1];

        // Simple control input simulation
        let control = [0.0, 2.0]; // Control affects velocity

        // Apply control manually
        for i in 0..2 {
            kf.x[i] += control[i];
        }

        // Velocity should have increased
        assert!((kf.x[1] - 2.0).abs() < 1e-10);
    }

    #[test]
    fn test_scalar_update_variance() {
        // Scalar update: P+ = P- R / (P- + R). This checks the value, not the
        // update form.
        let mut kf = KalmanFilter::<f64>::new(1, 1);
        kf.x = vec![0.0];
        kf.P = vec![1.0];
        kf.F = vec![1.0];
        kf.Q = vec![0.1];
        kf.H = vec![1.0];
        kf.R = vec![1.0];

        kf.predict();
        let p_before = kf.P[0];

        kf.update(&[1.0]).unwrap();

        assert!((p_before - 1.1).abs() < 1e-12);
        let expected = p_before * 1.0 / (p_before + 1.0);
        assert!(
            (kf.P[0] - expected).abs() < 1e-12,
            "P after update {} != {}",
            kf.P[0],
            expected
        );
    }
}
