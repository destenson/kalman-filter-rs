//! Builder pattern for Kalman filter construction

use crate::prelude::*;

use crate::filter::KalmanFilter;
use crate::types::{KalmanError, KalmanResult, KalmanScalar, UpdateOptions};

/// Builder for constructing Kalman filters
///
/// Provides a convenient way to construct Kalman filters with validation
///
/// # Example
/// ```
/// use kalman_filters::KalmanFilterBuilder;
///
/// let kf = KalmanFilterBuilder::<f64>::new(2, 1)  // 2 states, 1 measurement
///     .initial_state(vec![0.0, 0.0])
///     .initial_covariance(vec![1.0, 0.0, 0.0, 1.0])
///     .transition_matrix(vec![1.0, 1.0, 0.0, 1.0])
///     .process_noise(vec![0.01, 0.0, 0.0, 0.01])
///     .observation_matrix(vec![1.0, 0.0])
///     .measurement_noise(vec![0.1])
///     .build()
///     .unwrap();
/// ```
pub struct KalmanFilterBuilder<T>
where
    T: KalmanScalar,
{
    state_dim: usize,
    measurement_dim: usize,
    initial_state: Option<Vec<T>>,
    initial_covariance: Option<Vec<T>>,
    transition_matrix: Option<Vec<T>>,
    process_noise: Option<Vec<T>>,
    observation_matrix: Option<Vec<T>>,
    measurement_noise: Option<Vec<T>>,
    update_options: UpdateOptions,
}

impl<T> KalmanFilterBuilder<T>
where
    T: KalmanScalar,
{
    /// Create a new builder with specified dimensions
    pub fn new(state_dim: usize, measurement_dim: usize) -> Self {
        debug!(
            "Creating KalmanFilterBuilder: state_dim={state_dim}, measurement_dim={measurement_dim}"
        );
        Self {
            state_dim,
            measurement_dim,
            initial_state: None,
            initial_covariance: None,
            transition_matrix: None,
            process_noise: None,
            observation_matrix: None,
            measurement_noise: None,
            update_options: UpdateOptions::default(),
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

    /// Set the state transition matrix (F) (row-major)
    pub fn transition_matrix(mut self, matrix: Vec<T>) -> Self {
        self.transition_matrix = Some(matrix);
        self
    }

    /// Set the process noise covariance (Q) (row-major)
    pub fn process_noise(mut self, noise: Vec<T>) -> Self {
        self.process_noise = Some(noise);
        self
    }

    /// Set the observation matrix (H) (row-major)
    pub fn observation_matrix(mut self, matrix: Vec<T>) -> Self {
        self.observation_matrix = Some(matrix);
        self
    }

    /// Set the measurement noise covariance (R) (row-major)
    pub fn measurement_noise(mut self, noise: Vec<T>) -> Self {
        self.measurement_noise = Some(noise);
        self
    }

    /// Set the numerical safeguards that `update` uses, for example
    /// [`UpdateOptions::fast`]. Defaults to [`UpdateOptions::new`].
    pub fn update_options(mut self, options: UpdateOptions) -> Self {
        self.update_options = options;
        self
    }

    /// Build the Kalman filter
    pub fn build(self) -> KalmanResult<KalmanFilter<T>> {
        debug!(
            "Building Kalman filter: state_dim={}, measurement_dim={}",
            self.state_dim, self.measurement_dim
        );
        let initial_state = self
            .initial_state
            .ok_or_else(|| KalmanError::BuilderIncomplete("initial_state".to_string()))?;

        let initial_covariance = self
            .initial_covariance
            .ok_or_else(|| KalmanError::BuilderIncomplete("initial_covariance".to_string()))?;

        let transition_matrix = self
            .transition_matrix
            .ok_or_else(|| KalmanError::BuilderIncomplete("transition_matrix".to_string()))?;

        let process_noise = self
            .process_noise
            .ok_or_else(|| KalmanError::BuilderIncomplete("process_noise".to_string()))?;

        let observation_matrix = self
            .observation_matrix
            .ok_or_else(|| KalmanError::BuilderIncomplete("observation_matrix".to_string()))?;

        let measurement_noise = self
            .measurement_noise
            .ok_or_else(|| KalmanError::BuilderIncomplete("measurement_noise".to_string()))?;

        // Validate covariance matrices are symmetric. A matrix of the wrong
        // length is left to `KalmanFilter::initialize`, which reports it as
        // `DimensionMismatch`; checking its symmetry here would index past
        // the end of the slice.
        let n = self.state_dim;
        let m = self.measurement_dim;

        if is_square(&initial_covariance, n) && !is_symmetric(&initial_covariance, n) {
            debug!("KalmanFilterBuilder: initial_covariance is not symmetric (size={n}x{n})");
            return Err(KalmanError::InvalidCovariance);
        }
        debug!("Initial covariance matrix validated as symmetric");
        if is_square(&process_noise, n) && !is_symmetric(&process_noise, n) {
            debug!("KalmanFilterBuilder: process_noise is not symmetric (size={n}x{n})");
            return Err(KalmanError::InvalidNoiseCovariance);
        }
        debug!("Process noise matrix validated as symmetric");
        if is_square(&measurement_noise, m) && !is_symmetric(&measurement_noise, m) {
            debug!("KalmanFilterBuilder: measurement_noise is not symmetric (size={m}x{m})");
            return Err(KalmanError::InvalidNoiseCovariance);
        }
        debug!("Measurement noise matrix validated as symmetric");

        let mut filter = KalmanFilter::initialize(
            self.state_dim,
            self.measurement_dim,
            initial_state,
            initial_covariance,
            transition_matrix,
            process_noise,
            observation_matrix,
            measurement_noise,
        )?;
        filter.update_options = self.update_options;
        Ok(filter)
    }
}

impl<T> Default for KalmanFilterBuilder<T>
where
    T: KalmanScalar,
{
    fn default() -> Self {
        Self::new(1, 1)
    }
}

/// Whether `matrix` has exactly `size * size` elements.
fn is_square<T>(matrix: &[T], size: usize) -> bool {
    size.checked_mul(size) == Some(matrix.len())
}

fn is_symmetric<T>(matrix: &[T], size: usize) -> bool
where
    T: KalmanScalar,
{
    for i in 0..size {
        for j in i + 1..size {
            let diff = (matrix[i * size + j] - matrix[j * size + i]).abs();
            if diff > <T as KalmanScalar>::epsilon() {
                debug!(
                    "Matrix symmetry check failed at ({},{}) and ({},{}): diff={:.6e}",
                    i,
                    j,
                    j,
                    i,
                    KalmanScalar::to_f64(&diff)
                );
                return false;
            }
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_builder_complete() {
        let result = KalmanFilterBuilder::<f64>::new(2, 1)
            .initial_state(vec![0.0, 0.0])
            .initial_covariance(vec![1.0, 0.0, 0.0, 1.0])
            .transition_matrix(vec![1.0, 1.0, 0.0, 1.0])
            .process_noise(vec![0.01, 0.0, 0.0, 0.01])
            .observation_matrix(vec![1.0, 0.0])
            .measurement_noise(vec![0.1])
            .build();

        assert!(result.is_ok());
    }

    #[test]
    fn test_builder_incomplete() {
        let result = KalmanFilterBuilder::<f64>::new(2, 1)
            .initial_state(vec![0.0, 0.0])
            .build();

        assert!(result.is_err());
        match result {
            Err(KalmanError::BuilderIncomplete(field)) => {
                assert_eq!(field, "initial_covariance");
            }
            _ => panic!("Expected BuilderIncomplete error"),
        }
    }

    #[test]
    fn test_builder_invalid_covariance() {
        let result = KalmanFilterBuilder::<f64>::new(2, 1)
            .initial_state(vec![0.0, 0.0])
            .initial_covariance(vec![1.0, 2.0, 0.0, 1.0]) // Not symmetric
            .transition_matrix(vec![1.0, 1.0, 0.0, 1.0])
            .process_noise(vec![0.01, 0.0, 0.0, 0.01])
            .observation_matrix(vec![1.0, 0.0])
            .measurement_noise(vec![0.1])
            .build();

        assert!(result.is_err());
        match result {
            Err(KalmanError::InvalidCovariance) => {}
            _ => panic!("Expected InvalidCovariance error"),
        }
    }

    /// Builds a 2-state, 1-measurement filter with one input replaced.
    fn build_with(
        x0: Vec<f64>,
        p0: Vec<f64>,
        f: Vec<f64>,
        q: Vec<f64>,
        h: Vec<f64>,
        r: Vec<f64>,
    ) -> KalmanResult<KalmanFilter<f64>> {
        KalmanFilterBuilder::<f64>::new(2, 1)
            .initial_state(x0)
            .initial_covariance(p0)
            .transition_matrix(f)
            .process_noise(q)
            .observation_matrix(h)
            .measurement_noise(r)
            .build()
    }

    #[test]
    fn test_builder_wrong_lengths_return_dimension_mismatch() {
        let x0 = || vec![0.0, 0.0];
        let p0 = || vec![1.0, 0.0, 0.0, 1.0];
        let f = || vec![1.0, 1.0, 0.0, 1.0];
        let q = || vec![0.01, 0.0, 0.0, 0.01];
        let h = || vec![1.0, 0.0];
        let r = || vec![0.1];

        let cases: [(&str, KalmanResult<KalmanFilter<f64>>); 9] = [
            (
                "short initial_state",
                build_with(vec![0.0], p0(), f(), q(), h(), r()),
            ),
            (
                "short initial_covariance",
                build_with(x0(), vec![1.0], f(), q(), h(), r()),
            ),
            (
                "long initial_covariance",
                build_with(x0(), vec![1.0, 0.0, 0.0, 1.0, 0.0], f(), q(), h(), r()),
            ),
            (
                "short transition_matrix",
                build_with(x0(), p0(), vec![1.0], q(), h(), r()),
            ),
            (
                "short process_noise",
                build_with(x0(), p0(), f(), vec![0.01], h(), r()),
            ),
            (
                "short observation_matrix",
                build_with(x0(), p0(), f(), q(), vec![1.0], r()),
            ),
            (
                "long observation_matrix",
                build_with(x0(), p0(), f(), q(), vec![1.0, 0.0, 0.0], r()),
            ),
            (
                "empty measurement_noise",
                build_with(x0(), p0(), f(), q(), h(), vec![]),
            ),
            (
                "long measurement_noise",
                build_with(x0(), p0(), f(), q(), h(), vec![0.1, 0.0, 0.0, 0.1]),
            ),
        ];
        for (what, result) in cases {
            assert!(
                matches!(result, Err(KalmanError::DimensionMismatch { .. })),
                "{what}: expected DimensionMismatch, got {:?}",
                result.map(|_| ())
            );
        }
    }
}
