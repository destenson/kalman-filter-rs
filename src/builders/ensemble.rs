//! Builder for Ensemble Kalman Filter

use crate::prelude::*;

use crate::ensemble::EnsembleKalmanFilter;
use crate::rng::FilterRng;
use crate::types::{KalmanError, KalmanResult, KalmanScalar, NonlinearSystem};

/// Builder for constructing Ensemble Kalman Filters
///
/// # Example
/// ```no_run
/// use kalman_filters::builders::EnsembleKalmanFilterBuilder;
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
/// let enkf = EnsembleKalmanFilterBuilder::new(system)
///     .initial_mean(vec![0.0, 0.0])
///     .initial_spread(vec![1.0, 1.0])
///     .ensemble_size(100)
///     .process_noise(vec![0.01, 0.0, 0.0, 0.01])
///     .measurement_noise(vec![0.1])
///     .dt(0.01)
///     .build()
///     .unwrap();
/// ```
pub struct EnsembleKalmanFilterBuilder<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    system: S,
    initial_mean: Option<Vec<T>>,
    initial_spread: Option<Vec<T>>,
    ensemble_size: Option<usize>,
    process_noise: Option<Vec<T>>,
    measurement_noise: Option<Vec<T>>,
    dt: Option<T>,
    inflation_factor: T,
    localization_radius: T,
    control: Option<Vec<T>>,
    rng: FilterRng,
    #[cfg(feature = "parallel")]
    parallel_budget: Option<std::time::Duration>,
}

impl<T, S> EnsembleKalmanFilterBuilder<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    /// Create a new builder with the nonlinear system
    pub fn new(system: S) -> Self {
        debug!(
            "Creating EnsembleKalmanFilterBuilder: state_dim={}, measurement_dim={}",
            system.state_dim(),
            system.measurement_dim()
        );
        Self {
            system,
            initial_mean: None,
            initial_spread: None,
            ensemble_size: None,
            process_noise: None,
            measurement_noise: None,
            dt: None,
            inflation_factor: T::from(1.05).unwrap_or_else(|| T::from(1.05f64).unwrap()), // 5% default inflation
            localization_radius: T::zero(),
            control: None,
            rng: FilterRng::default(),
            #[cfg(feature = "parallel")]
            parallel_budget: None,
        }
    }

    /// Set the initial mean state vector
    pub fn initial_mean(mut self, mean: Vec<T>) -> Self {
        self.initial_mean = Some(mean);
        self
    }

    /// Set the initial spread (standard deviation) for each state component
    pub fn initial_spread(mut self, spread: Vec<T>) -> Self {
        self.initial_spread = Some(spread);
        self
    }

    /// Set the ensemble size (number of particles)
    pub fn ensemble_size(mut self, size: usize) -> Self {
        self.ensemble_size = Some(size);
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

    /// Set the multiplicative inflation factor (> 1.0)
    pub fn inflation_factor(mut self, factor: T) -> Self {
        self.inflation_factor = factor;
        self
    }

    /// Set the localization radius used by
    /// [`EnsembleKalmanFilter::update_localized`] (0 = no localization)
    pub fn localization_radius(mut self, radius: T) -> Self {
        self.localization_radius = radius;
        self
    }

    /// Set the control input
    pub fn control(mut self, control: Vec<T>) -> Self {
        self.control = Some(control);
        self
    }

    /// Seed the filter's random number generator, a `StdRng`, so that runs
    /// with the same seed and inputs give the same results, in the serial
    /// and `_par` methods alike and whatever the number of threads (see
    /// [`FilterRng`](crate::FilterRng)). Without a seed, every draw comes
    /// from `rand::thread_rng`. `StdRng`'s algorithm may change in a future
    /// `rand` release, which would change a seed's results;
    /// `seed_chacha`, with the `chacha` feature, does not.
    pub fn seed(mut self, seed: u64) -> Self {
        self.rng = FilterRng::seeded(seed);
        self
    }

    /// Seed the filter's random number generator with a `ChaCha8Rng`
    /// instead of a `StdRng` (see [`Self::seed`]). A seed gives the same
    /// results across `rand` releases. Only present with the `chacha`
    /// feature.
    #[cfg(feature = "chacha")]
    pub fn seed_chacha(mut self, seed: u64) -> Self {
        self.rng = FilterRng::seeded_chacha(seed);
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

    /// Build the Ensemble Kalman Filter
    pub fn build(self) -> KalmanResult<EnsembleKalmanFilter<T, S>> {
        let n = self.system.state_dim();
        let m = self.system.measurement_dim();

        debug!(
            "Building Ensemble Kalman Filter: state_dim={}, measurement_dim={}",
            n, m
        );

        // Extract required parameters
        let initial_mean = self
            .initial_mean
            .ok_or_else(|| KalmanError::BuilderIncomplete("initial_mean".to_string()))?;

        let initial_spread = self
            .initial_spread
            .ok_or_else(|| KalmanError::BuilderIncomplete("initial_spread".to_string()))?;

        let ensemble_size = self
            .ensemble_size
            .ok_or_else(|| KalmanError::BuilderIncomplete("ensemble_size".to_string()))?;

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
        let mut filter = EnsembleKalmanFilter::initialize_with_rng(
            self.system,
            initial_mean,
            initial_spread,
            ensemble_size,
            process_noise,
            measurement_noise,
            dt,
            self.inflation_factor,
            self.localization_radius,
            self.control,
            self.rng,
        )?;
        #[cfg(feature = "parallel")]
        if let Some(budget) = self.parallel_budget {
            filter.parallel_tuning.set_budget(budget);
        }
        Ok(filter)
    }
}
