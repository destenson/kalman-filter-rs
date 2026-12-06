//! Core Information Filter implementation
#![allow(unused)]

use crate::prelude::*;

use crate::kernels::{propagate_covariance, spd_inverse};
use crate::linalg::{axpy, dot_from};

use crate::information::InformationForm;
use crate::logging::{format_state, log_filter_dimensions, matrix_condition_estimate, state_norm};
use crate::types::{KalmanError, KalmanResult, KalmanScalar};
use num_traits::Zero;

/// Information state representation
#[derive(Clone, Debug)]
pub struct InformationState<T: KalmanScalar> {
    /// Information matrix Y = P^-1 (n x n)
    pub Y: Vec<T>,
    /// Information vector y = Y·x (n x 1)
    pub y: Vec<T>,
    /// State dimension
    pub dim: usize,
}

impl<T: KalmanScalar> InformationState<T> {
    /// Create new information state
    pub fn new(dim: usize) -> Self {
        log_filter_dimensions(dim, 0, None);
        debug!(
            "Information Filter: Initializing information state with dimension {}",
            dim
        );

        Self {
            Y: vec![T::zero(); dim * dim],
            y: vec![T::zero(); dim],
            dim,
        }
    }

    /// Initialize with information matrix and vector
    pub fn from_information(Y: Vec<T>, y: Vec<T>) -> KalmanResult<Self> {
        let dim = y.len();
        if Y.len() != dim * dim {
            debug!(
                "Information Filter: dimension mismatch: expected {}x{}, got len={}",
                dim,
                dim,
                Y.len()
            );
            return Err(KalmanError::DimensionMismatch {
                expected: (dim, dim),
                actual: (Y.len() / dim, dim),
            });
        }

        debug!("Information Filter: Initialized from information matrix Y and vector y");

        Ok(Self { Y, y, dim })
    }

    /// Initialize from state and covariance
    pub fn from_state_covariance(state: &[T], covariance: &[T]) -> KalmanResult<Self> {
        let dim = state.len();
        if covariance.len() != dim * dim {
            debug!(
                "Information Filter: covariance dimension mismatch: expected {}x{}, got len={}",
                dim,
                dim,
                covariance.len()
            );
            return Err(KalmanError::DimensionMismatch {
                expected: (dim, dim),
                actual: (covariance.len() / dim, dim),
            });
        }

        debug!(
            "Information Filter: Converting {} to information form",
            format_state(state, "state")
        );

        // Y = P^-1
        let Y = spd_inverse(covariance, dim, "covariance")?;

        // y = Y·x
        let mut y = vec![T::zero(); dim];
        for i in 0..dim {
            for j in 0..dim {
                y[i] = y[i] + Y[i * dim + j] * state[j];
            }
        }

        debug!(
            "Information Filter: Converted to information form with condition number ≈ {:.2e}",
            matrix_condition_estimate(&Y, dim)
        );

        Ok(Self { Y, y, dim })
    }

    /// `x = P·y` for a covariance `P = Y^-1` the caller already recovered, so a
    /// step that needs both the state and the covariance inverts `Y` once.
    /// Computes exactly what `recover_state` computes.
    pub(crate) fn state_from_covariance(&self, covariance: &[T]) -> Vec<T> {
        let mut state = vec![T::zero(); self.dim];
        for i in 0..self.dim {
            for j in 0..self.dim {
                state[i] = state[i] + covariance[i * self.dim + j] * self.y[j];
            }
        }
        state
    }
}

impl<T: KalmanScalar> InformationForm<T> for InformationState<T> {
    fn information_matrix(&self) -> &[T] {
        &self.Y
    }

    fn information_vector(&self) -> &[T] {
        &self.y
    }

    fn recover_state(&self) -> KalmanResult<Vec<T>> {
        trace!("Information Filter: Recovering state from information form");

        // x = Y^-1 · y
        let Y_inv = spd_inverse(&self.Y, self.dim, "information matrix")?;
        let mut state = vec![T::zero(); self.dim];
        for i in 0..self.dim {
            for j in 0..self.dim {
                state[i] = state[i] + Y_inv[i * self.dim + j] * self.y[j];
            }
        }

        debug!(
            "Information Filter: Recovered {}",
            format_state(&state, "state")
        );
        Ok(state)
    }

    fn recover_covariance(&self) -> KalmanResult<Vec<T>> {
        trace!("Information Filter: Recovering covariance from information matrix");

        // P = Y^-1
        let cov = spd_inverse(&self.Y, self.dim, "information matrix")?;

        Ok(cov)
    }

    fn add_information(&mut self, delta_y: &[T], delta_Y: &[T]) {
        trace!("Information Filter: Adding information update");

        // Y = Y + ΔY
        for i in 0..self.Y.len() {
            self.Y[i] = self.Y[i] + delta_Y[i];
        }
        // y = y + Δy
        for i in 0..self.y.len() {
            self.y[i] = self.y[i] + delta_y[i];
        }
    }
}

/// Information Filter for state estimation
pub struct InformationFilter<T: KalmanScalar> {
    /// Current information state
    pub state: InformationState<T>,
    /// State dimension
    pub state_dim: usize,
    /// Measurement dimension
    pub measurement_dim: usize,
    /// State transition matrix F (n x n)
    pub F: Vec<T>,
    /// Process noise covariance Q (n x n)
    pub Q: Vec<T>,
    /// Observation matrix H (m x n)
    pub H: Vec<T>,
    /// Measurement noise covariance R (m x m)
    pub R: Vec<T>,
    /// Values of the update that depend only on H and R, kept between calls.
    workspace: MeasurementCache<T>,
}

/// `Hᵀ R⁻¹` and `Hᵀ R⁻¹ H` for the `H` and `R` they were computed from, so an
/// update recomputes them only after `H` or `R` changes.
struct MeasurementCache<T> {
    h: Vec<T>,
    r: Vec<T>,
    ht_r_inv: Vec<T>,
    delta_Y: Vec<T>,
    delta_y: Vec<T>,
}

impl<T> Default for MeasurementCache<T> {
    fn default() -> Self {
        Self {
            h: Vec::new(),
            r: Vec::new(),
            ht_r_inv: Vec::new(),
            delta_Y: Vec::new(),
            delta_y: Vec::new(),
        }
    }
}

/// `true` when `a` and `b` hold the same values, with the same sign of zero,
/// so values computed from one are exactly those computed from the other. A
/// NaN never matches.
pub(super) fn same_values<T: KalmanScalar>(a: &[T], b: &[T]) -> bool {
    a.len() == b.len()
        && a.iter()
            .zip(b)
            .all(|(&x, &y)| x == y && x.is_sign_negative() == y.is_sign_negative())
}

impl<T: KalmanScalar> MeasurementCache<T> {
    /// Make the cache hold `Hᵀ R⁻¹` and `Hᵀ R⁻¹ H` for `h` (`m x n`) and `r`
    /// (`m x m`), recomputing them only when `h` or `r` differs from the
    /// values they were computed from. Fails, leaving the cache invalid for
    /// these `h` and `r`, when `r` is not invertible.
    fn refresh(&mut self, h: &[T], r: &[T], n: usize, m: usize) -> KalmanResult<()> {
        if same_values(h, &self.h) && same_values(r, &self.r) {
            return Ok(());
        }

        let R_inv = spd_inverse(r, m, "measurement noise")?;

        // H^T·R^-1 (n x m)
        self.ht_r_inv.clear();
        self.ht_r_inv.resize(n * m, T::zero());
        for i in 0..n {
            let out_i = &mut self.ht_r_inv[i * m..(i + 1) * m];
            for k in 0..m {
                axpy(out_i, h[k * n + i], &R_inv[k * m..(k + 1) * m]);
            }
        }

        // H^T·R^-1·H (n x n)
        self.delta_Y.clear();
        self.delta_Y.resize(n * n, T::zero());
        for i in 0..n {
            let out_i = &mut self.delta_Y[i * n..(i + 1) * n];
            for k in 0..m {
                axpy(out_i, self.ht_r_inv[i * m + k], &h[k * n..(k + 1) * n]);
            }
        }

        self.h.clear();
        self.h.extend_from_slice(h);
        self.r.clear();
        self.r.extend_from_slice(r);
        Ok(())
    }
}

impl<T: KalmanScalar> InformationFilter<T> {
    /// Create new Information Filter
    #[deprecated(since = "1.0.0-alpha0", note = "Use InformationFilterBuilder instead")]
    #[allow(clippy::too_many_arguments)]
    pub fn new(
        state_dim: usize,
        measurement_dim: usize,
        initial_Y: Vec<T>,
        initial_y: Vec<T>,
        F: Vec<T>,
        Q: Vec<T>,
        H: Vec<T>,
        R: Vec<T>,
    ) -> KalmanResult<Self> {
        Self::initialize(state_dim, measurement_dim, initial_Y, initial_y, F, Q, H, R)
    }

    /// Initialize a new Information Filter (internal method)
    #[allow(clippy::too_many_arguments)]
    pub fn initialize(
        state_dim: usize,
        measurement_dim: usize,
        initial_Y: Vec<T>,
        initial_y: Vec<T>,
        F: Vec<T>,
        Q: Vec<T>,
        H: Vec<T>,
        R: Vec<T>,
    ) -> KalmanResult<Self> {
        log_filter_dimensions(state_dim, measurement_dim, None);
        debug!(
            "Information Filter: Initializing filter with state_dim={}, measurement_dim={}",
            state_dim, measurement_dim
        );

        // Validate dimensions
        if initial_Y.len() != state_dim * state_dim {
            debug!(
                "Information Filter: initial Y dimension mismatch: expected {}x{}, got len={}",
                state_dim,
                state_dim,
                initial_Y.len()
            );
            return Err(KalmanError::DimensionMismatch {
                expected: (state_dim, state_dim),
                actual: (initial_Y.len() / state_dim, state_dim),
            });
        }
        if initial_y.len() != state_dim {
            return Err(KalmanError::DimensionMismatch {
                expected: (state_dim, 1),
                actual: (initial_y.len(), 1),
            });
        }
        if F.len() != state_dim * state_dim {
            return Err(KalmanError::DimensionMismatch {
                expected: (state_dim, state_dim),
                actual: (F.len() / state_dim, state_dim),
            });
        }
        if Q.len() != state_dim * state_dim {
            return Err(KalmanError::DimensionMismatch {
                expected: (state_dim, state_dim),
                actual: (Q.len() / state_dim, state_dim),
            });
        }
        if H.len() != measurement_dim * state_dim {
            return Err(KalmanError::DimensionMismatch {
                expected: (measurement_dim, state_dim),
                actual: (H.len() / state_dim, state_dim),
            });
        }
        if R.len() != measurement_dim * measurement_dim {
            return Err(KalmanError::DimensionMismatch {
                expected: (measurement_dim, measurement_dim),
                actual: (R.len() / measurement_dim, measurement_dim),
            });
        }

        let state = InformationState::from_information(initial_Y, initial_y)?;

        Ok(Self {
            state,
            state_dim,
            measurement_dim,
            F,
            Q,
            H,
            R,
            workspace: MeasurementCache::default(),
        })
    }

    /// Predict step (complex in information form)
    /// Y_k|k-1 = (F·Y_k-1^-1·F^T + Q)^-1
    /// y_k|k-1 = Y_k|k-1·F·Y_k-1^-1·y_k-1
    pub fn predict(&mut self) -> KalmanResult<()> {
        let n = self.state_dim;

        // Step 1: Compute Y_k-1^-1 (covariance form), and the prior state
        // x_k-1 = Y_k-1^-1·y_k-1 from it, so Y is inverted only once.
        let P_prev = self.state.recover_covariance()?;
        let prior_state = self.state.state_from_covariance(&P_prev);
        debug!(
            "Information Filter predict: {} prior_norm={:.4}",
            format_state(&prior_state, "state"),
            state_norm(&prior_state)
        );

        // Step 2: P_pred = F·P·F^T + Q, exactly symmetric.
        let mut buf = vec![T::zero(); 2 * n * n];
        let (FP, P_pred) = buf.split_at_mut(n * n);
        propagate_covariance(&self.F, &P_prev, &self.Q, n, FP, P_pred);

        // Step 3: Y_k|k-1 = P_pred^-1
        let Y_pred = spd_inverse(P_pred, n, "predicted covariance")?;

        // Step 4: Compute y_k|k-1 = Y_k|k-1·F·Y_k-1^-1·y_k-1
        // The previous state x_k-1 = Y_k-1^-1·y_k-1 was recovered above.
        let x_prev = prior_state;

        // Then compute F·x_k-1
        let mut Fx = vec![T::zero(); n];
        for i in 0..n {
            for j in 0..n {
                Fx[i] = Fx[i] + self.F[i * n + j] * x_prev[j];
            }
        }

        // Finally compute y_k|k-1 = Y_k|k-1·F·x_k-1
        let mut y_pred = vec![T::zero(); n];
        for i in 0..n {
            for j in 0..n {
                y_pred[i] = y_pred[i] + Y_pred[i * n + j] * Fx[j];
            }
        }

        // Update state
        self.state.Y = Y_pred;
        self.state.y = y_pred;

        // The posterior state is recovered only for the debug log: it costs a
        // full matrix inversion, and a singular information matrix is a valid
        // state (no information along some direction), so it never fails the step.
        if log_enabled!(Debug) {
            match self.state.recover_state() {
                Ok(posterior_state) => debug!(
                    "Information Filter predict: {} posterior_norm={:.4}",
                    format_state(&posterior_state, "state"),
                    state_norm(&posterior_state)
                ),
                Err(_) => debug!(
                    "Information Filter predict: posterior state not recoverable (information matrix is singular)"
                ),
            }
        }

        Ok(())
    }

    /// Update step (simple in information form)
    /// Y_k = Y_k|k-1 + H^T·R^-1·H
    /// y_k = y_k|k-1 + H^T·R^-1·z
    pub fn update(&mut self, measurement: &[T]) -> KalmanResult<()> {
        let n = self.state_dim;
        let m = self.measurement_dim;

        if measurement.len() != m {
            return Err(KalmanError::DimensionMismatch {
                expected: (m, 1),
                actual: (measurement.len(), 1),
            });
        }

        debug!(
            "Information Filter update: {}",
            format_state(measurement, "measurement")
        );

        // Steps 1 and 2: H^T·R^-1 and H^T·R^-1·H, which depend only on H
        // and R, so they are recomputed only after either changes.
        self.workspace.refresh(&self.H, &self.R, n, m)?;
        let cache = &mut self.workspace;

        // Step 3: Compute H^T·R^-1·z
        cache.delta_y.clear();
        cache.delta_y.extend(
            (0..n).map(|i| dot_from(T::zero(), &cache.ht_r_inv[i * m..(i + 1) * m], measurement)),
        );

        // Step 4: Update information state
        self.state.add_information(&cache.delta_y, &cache.delta_Y);

        // The posterior state is recovered only for the debug log: it costs a
        // full matrix inversion, and a singular information matrix is a valid
        // state (no information along some direction), so it never fails the step.
        if log_enabled!(Debug) {
            match self.state.recover_state() {
                Ok(final_state) => debug!(
                    "Information Filter update: {} posterior_norm={:.4}",
                    format_state(&final_state, "state"),
                    state_norm(&final_state)
                ),
                Err(_) => debug!(
                    "Information Filter update: posterior state not recoverable (information matrix is singular)"
                ),
            }
        }

        Ok(())
    }

    /// Update with no measurement (do nothing - key advantage of IF)
    pub fn skip_update(&self) {
        // No operation needed - information remains unchanged
    }

    /// Fuse multiple measurements at once
    pub fn fuse_measurements(&mut self, measurements: Vec<(&[T], &[T], &[T])>) -> KalmanResult<()> {
        // measurements: Vec<(z_i, H_i, R_i)>
        let n = self.state_dim;

        debug!(
            "Information Filter: Fusing {} measurements simultaneously",
            measurements.len()
        );

        let mut total_delta_Y = vec![T::zero(); n * n];
        let mut total_delta_y = vec![T::zero(); n];
        let mut measurements_len = 0;

        for (z, H, R) in &measurements {
            measurements_len += 1;
            let m = z.len();

            // Compute R^-1
            let R_inv = spd_inverse(R, m, "measurement noise")?;

            // Compute H^T·R^-1
            let mut HtR_inv = vec![T::zero(); n * m];
            for i in 0..n {
                let out_i = &mut HtR_inv[i * m..(i + 1) * m];
                for k in 0..m {
                    axpy(out_i, H[k * n + i], &R_inv[k * m..(k + 1) * m]);
                }
            }

            // Add H^T·R^-1·H to total
            for i in 0..n {
                let out_i = &mut total_delta_Y[i * n..(i + 1) * n];
                for k in 0..m {
                    axpy(out_i, HtR_inv[i * m + k], &H[k * n..(k + 1) * n]);
                }
            }

            // Add H^T·R^-1·z to total
            for i in 0..n {
                for j in 0..m {
                    total_delta_y[i] = total_delta_y[i] + HtR_inv[i * m + j] * z[j];
                }
            }
        }

        // Update information state with total contribution
        self.state.add_information(&total_delta_y, &total_delta_Y);

        // The posterior state is recovered only for the debug log: it costs a
        // full matrix inversion, and a singular information matrix is a valid
        // state (no information along some direction), so it never fails the step.
        if log_enabled!(Debug) {
            match self.state.recover_state() {
                Ok(fused_state) => debug!(
                    "Information Filter: Fused {} measurements, final {}",
                    measurements_len,
                    format_state(&fused_state, "state")
                ),
                Err(_) => debug!(
                    "Information Filter: Fused measurements: posterior state not recoverable (information matrix is singular)"
                ),
            }
        }

        Ok(())
    }

    /// Get current state estimate
    pub fn get_state(&self) -> KalmanResult<Vec<T>> {
        self.state.recover_state()
    }

    /// Get current covariance
    pub fn get_covariance(&self) -> KalmanResult<Vec<T>> {
        self.state.recover_covariance()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn test_information_state_conversion() {
        // Test conversion between state/covariance and information forms
        let state = vec![1.0, 2.0];
        let covariance = vec![2.0, 0.5, 0.5, 1.0];

        let info_state = InformationState::from_state_covariance(&state, &covariance).unwrap();

        // Recover state and covariance
        let recovered_state = info_state.recover_state().unwrap();
        let recovered_cov = info_state.recover_covariance().unwrap();

        // Check recovery accuracy
        for i in 0..2 {
            assert_relative_eq!(state[i], recovered_state[i], epsilon = 1e-10f64);
        }
        for i in 0..4 {
            assert_relative_eq!(covariance[i], recovered_cov[i], epsilon = 1e-10f64);
        }
    }

    #[test]
    fn update_uses_the_current_h_and_r_after_they_are_edited() {
        let filter = |h: Vec<f64>, r: Vec<f64>| {
            InformationFilter::initialize(
                2,
                2,
                vec![1.0, 0.2, 0.2, 2.0],
                vec![0.5, -0.3],
                vec![1.0, 0.1, 0.0, 1.0],
                vec![0.01, 0.0, 0.0, 0.01],
                h,
                r,
            )
            .unwrap()
        };
        let (h1, r1) = (vec![1.0, 0.0, 0.3, 1.0], vec![0.1, 0.02, 0.02, 0.2]);
        let (h2, r2) = (vec![0.5, 0.2, 0.0, 2.0], vec![0.4, 0.0, 0.0, 0.05]);
        let z = [0.7, -1.1];

        // Edit H and R between updates; each update must use the new values.
        let mut edited = filter(h1.clone(), r1.clone());
        edited.update(&z).unwrap();
        edited.H = h2.clone();
        edited.update(&z).unwrap();
        edited.R = r2.clone();
        edited.update(&z).unwrap();

        let mut fresh = filter(h1, r1);
        fresh.update(&z).unwrap();
        let mut fresh = InformationFilter::initialize(
            2,
            2,
            fresh.state.Y.clone(),
            fresh.state.y.clone(),
            fresh.F.clone(),
            fresh.Q.clone(),
            h2.clone(),
            fresh.R.clone(),
        )
        .unwrap();
        fresh.update(&z).unwrap();
        let mut fresh = InformationFilter::initialize(
            2,
            2,
            fresh.state.Y.clone(),
            fresh.state.y.clone(),
            fresh.F.clone(),
            fresh.Q.clone(),
            h2,
            r2,
        )
        .unwrap();
        fresh.update(&z).unwrap();

        assert_eq!(edited.state.Y, fresh.state.Y);
        assert_eq!(edited.state.y, fresh.state.y);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_information_filter_update() {
        // Simple 1D test
        let Y_init = vec![1.0]; // P^-1 = 1.0, so P = 1.0
        let y_init = vec![0.0]; // x = Y^-1·y = 0.0

        let mut filter = InformationFilter::new(
            1,
            1,
            Y_init,
            y_init,
            vec![1.0],  // F
            vec![0.01], // Q
            vec![1.0],  // H
            vec![0.1],  // R
        )
        .unwrap();

        // Update with measurement
        filter.update(&[1.0]).unwrap();

        // Information should have increased
        assert!(filter.state.Y[0] > 1.0);

        // State should move toward measurement
        let state = filter.get_state().unwrap();
        assert!(state[0] > 0.0);
        assert!(state[0] < 1.0);
    }
}

#[cfg(test)]
mod singular_information_tests {
    use super::*;

    /// With no prior information along the second axis, Y stays singular after
    /// a measurement of the first axis. The update must still succeed and add
    /// the information, whether or not debug logging is enabled.
    #[test]
    fn update_succeeds_when_information_matrix_stays_singular() {
        let mut filter = InformationFilter::<f64>::initialize(
            2,
            1,
            vec![0.0; 4],
            vec![0.0; 2],
            vec![1.0, 0.0, 0.0, 1.0],
            vec![0.01, 0.0, 0.0, 0.01],
            vec![1.0, 0.0],
            vec![0.5],
        )
        .unwrap();

        filter.update(&[3.0]).unwrap();

        let close = |a: &[f64], b: &[f64]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-12);
        assert!(
            close(&filter.state.Y, &[2.0, 0.0, 0.0, 0.0]),
            "{:?}",
            filter.state.Y
        );
        assert!(close(&filter.state.y, &[6.0, 0.0]), "{:?}", filter.state.y);
    }

    /// A covariance whose inverse overflows must be rejected, not turned
    /// into an infinite information matrix (PR #8 review).
    #[test]
    fn test_from_state_covariance_rejects_overflowing_inverse() {
        let result = InformationState::<f64>::from_state_covariance(&[0.0], &[1e-310]);
        assert!(
            matches!(result, Err(KalmanError::SingularMatrix)),
            "expected SingularMatrix, got {:?}",
            result.map(|s| s.Y)
        );
    }
}
