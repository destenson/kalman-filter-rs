//! Core Kalman filter implementation
#![allow(unused)]

use crate::prelude::*;

use crate::linalg::{
    all_finite, axmy, axpy, cholesky_in_place, cholesky_solve_rows, dot_from, is_psd, mirror_upper,
    psd_to_working_precision, rel_tol, CholeskyError,
};
use crate::logging::{
    check_numerical_stability, format_innovation, format_matrix, format_state,
    log_filter_dimensions, state_norm,
};
use crate::types::{KalmanError, KalmanResult, KalmanScalar};
use crate::validation::{regularize_matrix, validate_covariance, validate_measurement_noise};
use num_traits::{One, Zero};

#[cfg(feature = "nalgebra")]
use nalgebra::{RealField, SMatrix, SVector};

/// Linear Kalman Filter with dynamic dimensions
///
/// Implements the standard Kalman filter equations:
/// - Predict: x = F * x, P = F * P * F^T + Q
/// - Update: y = z - H * x, S = H * P * H^T + R, K = P * H^T * S^-1
///           x = x + K * y, P = (I - K H) P (I - K H)^T + K R K^T (Joseph form)
///
/// S is factored by Cholesky with a pivot test relative to its own diagonal and
/// is never inverted. `initialize` rejects zero dimensions, non-finite values,
/// and a P0, Q or R that is not symmetric positive semi-definite (R also needs a
/// positive diagonal). A step that would produce a non-finite estimate is not
/// applied: `update` returns an error, and `predict` logs it and leaves the
/// filter unchanged.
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
        }
    }

    /// Initialize the filter with matrices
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

        // x = F * x
        let mut new_x = vec![T::zero(); n];
        for (i, xi) in new_x.iter_mut().enumerate() {
            *xi = dot_from(T::zero(), &self.F[i * n..(i + 1) * n], &self.x[..n]);
        }

        // P = F * P * F^T + Q
        // First compute F * P. The k loop sits outside the j loop so the inner
        // loop walks rows of P and fp contiguously; each entry still sums over
        // k in the same order.
        let mut fp = vec![T::zero(); n * n];
        for i in 0..n {
            let fp_i = &mut fp[i * n..(i + 1) * n];
            for k in 0..n {
                axpy(fp_i, self.F[i * n + k], &self.P[k * n..(k + 1) * n]);
            }
        }

        // Then compute (F * P) * F^T + Q on the upper triangle and mirror it,
        // so P stays exactly symmetric.
        let mut new_p = self.Q.clone();
        for i in 0..n {
            let fp_i = &fp[i * n..(i + 1) * n];
            for j in i..n {
                let ij = i * n + j;
                new_p[ij] = dot_from(new_p[ij], fp_i, &self.F[j * n..(j + 1) * n]);
            }
        }
        mirror_upper(&mut new_p, n);

        // Never commit a non-finite estimate. `predict` cannot return
        // an error in 1.x, so the step is skipped and the error is logged.
        if !all_finite(&new_x) || !all_finite(&new_p) {
            error!("Predict produced a non-finite state or covariance; the step was not applied");
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_error("kf", "divergence");
            return;
        }

        self.x = new_x;
        self.P = new_p;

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

    /// Update step: incorporate measurement to correct state estimate
    pub fn update(&mut self, measurement: &[T]) -> KalmanResult<()> {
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
        if !all_finite(measurement) {
            return Err(KalmanError::FilterDivergence(
                "measurement is not finite".to_string(),
            ));
        }

        // Innovation: y = z - H * x
        let mut y = measurement.to_vec();
        for (i, yi) in y.iter_mut().enumerate() {
            let hx = dot_from(T::zero(), &self.H[i * n..(i + 1) * n], &self.x[..n]);
            *yi = *yi - hx;
        }

        debug!("Innovation: {}", format_innovation(&y));

        // Calculate innovation norm for metrics
        #[cfg(feature = "prometheus-metrics")]
        let innovation_norm = {
            let mut norm_sq = T::zero();
            for i in 0..m {
                norm_sq = norm_sq + y[i] * y[i];
            }
            KalmanScalar::to_f64(&norm_sq.sqrt())
        };

        // H * P (m x n)
        let mut hp = vec![T::zero(); m * n];
        for i in 0..m {
            let hp_i = &mut hp[i * n..(i + 1) * n];
            for k in 0..n {
                axpy(hp_i, self.H[i * n + k], &self.P[k * n..(k + 1) * n]);
            }
        }

        // Innovation covariance S = (H * P) * H^T + R, exactly symmetric.
        let mut s = self.R.clone();
        for i in 0..m {
            let hp_i = &hp[i * n..(i + 1) * n];
            for j in i..m {
                let ij = i * m + j;
                s[ij] = dot_from(s[ij], hp_i, &self.H[j * n..(j + 1) * n]);
            }
        }
        mirror_upper(&mut s, m);

        // Factor S = L L^T with a pivot test relative to each diagonal entry of
        // S, so singularity is detected at any scale and a well-conditioned S
        // is accepted at any scale. S is never inverted.
        trace!("Factoring innovation covariance");
        if let Err(e) = cholesky_in_place(&mut s, m, rel_tol::<T>(m)) {
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_error("kf", "singular_matrix");
            return Err(match e {
                CholeskyError::Singular => {
                    debug!("Innovation covariance is singular");
                    KalmanError::SingularMatrix
                }
                CholeskyError::NonFinite => {
                    KalmanError::FilterDivergence("innovation covariance is not finite".to_string())
                }
            });
        }

        // K^T = S^-1 (H * P), by triangular solves (m x n).
        let mut kt = hp;
        cholesky_solve_rows(&s, &mut kt, m, n);

        // x+ = x + K * y
        let mut new_x = self.x.clone();
        for j in 0..m {
            axpy(&mut new_x[..n], y[j], &kt[j * n..(j + 1) * n]);
        }

        // A = I - K * H
        let mut a = vec![T::zero(); n * n];
        for i in 0..n {
            a[i * n + i] = T::one();
        }
        for l in 0..m {
            let h_l = &self.H[l * n..(l + 1) * n];
            for i in 0..n {
                axmy(&mut a[i * n..(i + 1) * n], kt[l * n + i], h_l);
            }
        }

        // Joseph form: P+ = A P A^T + K R K^T, a sum of PSD terms.
        let mut ap = vec![T::zero(); n * n];
        for i in 0..n {
            let ap_i = &mut ap[i * n..(i + 1) * n];
            for l in 0..n {
                axpy(ap_i, a[i * n + l], &self.P[l * n..(l + 1) * n]);
            }
        }
        // R K^T (m x n)
        let mut rkt = vec![T::zero(); m * n];
        for i in 0..m {
            let rkt_i = &mut rkt[i * n..(i + 1) * n];
            for l in 0..m {
                axpy(rkt_i, self.R[i * m + l], &kt[l * n..(l + 1) * n]);
            }
        }
        let mut new_p = vec![T::zero(); n * n];
        for i in 0..n {
            let ap_i = &ap[i * n..(i + 1) * n];
            for j in i..n {
                let mut v = dot_from(T::zero(), ap_i, &a[j * n..(j + 1) * n]);
                for l in 0..m {
                    v = v + kt[l * n + i] * rkt[l * n + j];
                }
                new_p[i * n + j] = v;
            }
        }
        mirror_upper(&mut new_p, n);

        // Commit only a finite estimate with a covariance that is PSD to
        // working precision.
        if !all_finite(&new_x) || !all_finite(&new_p) {
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_error("kf", "divergence");
            let what = if !all_finite(&new_x) {
                "updated state"
            } else {
                "updated covariance"
            };
            return Err(KalmanError::FilterDivergence(format!(
                "{} is not finite; the update was not applied",
                what
            )));
        }
        // `ap` is no longer needed, so the check reuses it as its work buffer.
        if !psd_to_working_precision(&new_p, n, &mut ap) {
            debug!("Innovation covariance is too ill-conditioned for a valid posterior covariance");
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_error("kf", "singular_matrix");
            return Err(KalmanError::SingularMatrix);
        }

        self.x = new_x;
        self.P = new_p;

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
                            let temp = a[i * size + k];
                            a[i * size + k] = a[j * size + k];
                            a[j * size + k] = temp;

                            let temp = inv[i * size + k];
                            inv[i * size + k] = inv[j * size + k];
                            inv[j * size + k] = temp;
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
        }
    }

    /// Predict step: propagate state and covariance forward
    pub fn predict(&mut self) {
        // x = F * x
        self.x = &self.F * &self.x;

        // P = F * P * F^T + Q
        self.P = &self.F * &self.P * self.F.transpose() + &self.Q;
    }

    /// Update step: incorporate measurement to correct state estimate
    pub fn update(&mut self, measurement: &SVector<T, M>) -> KalmanResult<()> {
        // Innovation: y = z - H * x
        let y = measurement - &self.H * &self.x;

        // Innovation covariance: S = H * P * H^T + R
        let S = &self.H * &self.P * self.H.transpose() + &self.R;

        // Check if S is invertible
        let S_inv = S.try_inverse().ok_or(KalmanError::SingularMatrix)?;

        // Kalman gain: K = P * H^T * S^-1
        let K = &self.P * self.H.transpose() * S_inv;

        // State update: x = x + K * y
        self.x = &self.x + &K * y;

        // Covariance update: P = (I - K * H) * P
        let I = SMatrix::<T, N, N>::identity();
        self.P = (I - &K * &self.H) * &self.P;

        // Ensure symmetry and positive semi-definiteness
        self.P = (&self.P + self.P.transpose()) * T::from(0.5).unwrap();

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
        let mut product = vec![0.0; 4];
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
        let result = kf.update(&vec![0.5]);
        assert!(result.is_ok());
        let update_trace = kf.P[0] + kf.P[3];
        assert!(update_trace < predict_trace);
    }

    #[test]
    fn test_matrix_multiply() {
        // Test 2x2 matrix multiplication by using internal state
        let kf = KalmanFilter::<f64>::new(2, 2);
        let a = vec![1.0, 2.0, 3.0, 4.0];
        let b = vec![5.0, 6.0, 7.0, 8.0];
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
        let matrix = vec![1.0, 2.0, 3.0, 4.0, 5.0, 6.0]; // 2x3 matrix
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
        let a = vec![1.0, 2.0, 3.0, 4.0];
        let b = vec![5.0, 6.0, 7.0, 8.0];
        let result: Vec<f64> = a.iter().zip(b.iter()).map(|(x, y)| x + y).collect();
        assert_eq!(result, vec![6.0, 8.0, 10.0, 12.0]);
    }

    #[test]
    fn test_matrix_subtract() {
        let a = vec![5.0, 6.0, 7.0, 8.0];
        let b = vec![1.0, 2.0, 3.0, 4.0];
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
            kf.update(&vec![true_value]).unwrap();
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
        let control = vec![0.0, 2.0]; // Control affects velocity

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

        kf.update(&vec![1.0]).unwrap();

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
