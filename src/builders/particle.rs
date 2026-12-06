//! Builder for Particle Filter

use crate::prelude::*;

use crate::particle::{ParticleFilter, ResamplingStrategy};
use crate::rng::FilterRng;
use crate::types::{KalmanError, KalmanResult, KalmanScalar};

/// Builder for constructing Particle Filters
///
/// # Example
/// ```no_run
/// use kalman_filters::builders::ParticleFilterBuilder;
///
/// let pf = ParticleFilterBuilder::new(2, 100)
///     .initial_mean(vec![0.0, 0.0])
///     .initial_std(vec![1.0, 1.0])
///     .process_noise_std(vec![0.1, 0.1])
///     .measurement_noise_std(vec![0.5])
///     .dt(0.01)
///     .build()
///     .unwrap();
/// ```
pub struct ParticleFilterBuilder<T: KalmanScalar> {
    state_dim: usize,
    num_particles: usize,
    initial_mean: Option<Vec<T>>,
    initial_std: Option<Vec<T>>,
    process_noise_std: Option<Vec<T>>,
    measurement_noise_std: Option<Vec<T>>,
    dt: Option<T>,
    resampling_strategy: ResamplingStrategy,
    ess_threshold: Option<T>,
    rng: FilterRng,
    #[cfg(feature = "parallel")]
    parallel_budget: Option<std::time::Duration>,
}

impl<T: KalmanScalar> ParticleFilterBuilder<T> {
    /// Create a new builder with the given state dimension and number of particles
    pub fn new(state_dim: usize, num_particles: usize) -> Self {
        debug!(
            "Creating ParticleFilterBuilder: state_dim={}, num_particles={}",
            state_dim, num_particles
        );
        Self {
            state_dim,
            num_particles,
            initial_mean: None,
            initial_std: None,
            process_noise_std: None,
            measurement_noise_std: None,
            dt: None,
            resampling_strategy: ResamplingStrategy::Systematic,
            ess_threshold: None,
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

    /// Set the initial standard deviation for each state component
    pub fn initial_std(mut self, std: Vec<T>) -> Self {
        self.initial_std = Some(std);
        self
    }

    /// Set the process noise standard deviation for each state component
    pub fn process_noise_std(mut self, std: Vec<T>) -> Self {
        self.process_noise_std = Some(std);
        self
    }

    /// Set the measurement noise standard deviation for each measurement component
    pub fn measurement_noise_std(mut self, std: Vec<T>) -> Self {
        self.measurement_noise_std = Some(std);
        self
    }

    /// Set the time step
    pub fn dt(mut self, dt: T) -> Self {
        self.dt = Some(dt);
        self
    }

    /// Set the resampling strategy
    pub fn resampling_strategy(mut self, strategy: ResamplingStrategy) -> Self {
        self.resampling_strategy = strategy;
        self
    }

    /// Set the effective sample size threshold for resampling
    pub fn ess_threshold(mut self, threshold: T) -> Self {
        self.ess_threshold = Some(threshold);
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

    /// Build the Particle Filter
    pub fn build(self) -> KalmanResult<ParticleFilter<T>> {
        debug!(
            "Building Particle Filter: state_dim={}, num_particles={}",
            self.state_dim, self.num_particles
        );

        // Extract required parameters
        let initial_mean = self
            .initial_mean
            .ok_or_else(|| KalmanError::BuilderIncomplete("initial_mean".to_string()))?;

        let initial_std = self
            .initial_std
            .ok_or_else(|| KalmanError::BuilderIncomplete("initial_std".to_string()))?;

        let process_noise_std = self
            .process_noise_std
            .ok_or_else(|| KalmanError::BuilderIncomplete("process_noise_std".to_string()))?;

        let measurement_noise_std = self
            .measurement_noise_std
            .ok_or_else(|| KalmanError::BuilderIncomplete("measurement_noise_std".to_string()))?;

        let dt = self
            .dt
            .ok_or_else(|| KalmanError::BuilderIncomplete("dt".to_string()))?;

        // Call the initialize method
        let mut pf = ParticleFilter::initialize_with_rng(
            self.state_dim,
            self.num_particles,
            initial_mean,
            initial_std,
            process_noise_std,
            measurement_noise_std,
            dt,
            self.rng,
        )?;

        // Set optional parameters
        pf.set_resampling_strategy(self.resampling_strategy);

        if let Some(threshold) = self.ess_threshold {
            pf.ess_threshold = threshold;
        }

        #[cfg(feature = "parallel")]
        if let Some(budget) = self.parallel_budget {
            pf.parallel_tuning.set_budget(budget);
        }

        Ok(pf)
    }
}
