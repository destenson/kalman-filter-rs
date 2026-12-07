//! Core Particle Filter implementation
//!
//! Sequential Monte Carlo methods for state estimation in nonlinear,
//! non-Gaussian systems using weighted particle samples.
#![allow(unused, non_snake_case)] // DO NOT CHANGE

use crate::prelude::*;

use crate::linalg::all_finite;
use crate::logging::{format_state, log_filter_dimensions, state_norm};
use crate::rng::{FilterRng, CHUNK};
use crate::types::{KalmanError, KalmanResult, KalmanScalar};
use num_traits::{One, Zero};
use rand::distributions::Distribution;
use rand::{thread_rng, Rng};
use rand_distr::Normal;

/// A single particle representing a state hypothesis
#[derive(Debug, Clone)]
pub struct Particle<T: KalmanScalar> {
    /// State vector
    pub state: Vec<T>,
    /// Weight (probability)
    pub weight: T,
    /// Log weight for numerical stability
    pub log_weight: T,
}

/// Resampling strategy for particle filter
#[derive(Debug, Clone, Copy)]
pub enum ResamplingStrategy {
    /// Simple multinomial resampling
    Multinomial,
    /// Systematic resampling (lower variance)
    Systematic,
    /// Stratified resampling
    Stratified,
    /// Residual resampling
    Residual,
}

/// Particle Filter for Sequential Monte Carlo estimation
///
/// The particle filter represents the posterior distribution using
/// a set of weighted samples (particles), avoiding the Gaussian
/// assumption of traditional Kalman filters.
pub struct ParticleFilter<T>
where
    T: KalmanScalar,
{
    /// State dimension
    pub state_dim: usize,
    /// Number of particles
    pub num_particles: usize,
    /// Particle set
    pub particles: Vec<Particle<T>>,
    /// Process noise standard deviation
    pub process_noise_std: Vec<T>,
    /// Measurement noise standard deviation  
    pub measurement_noise_std: Vec<T>,
    /// Resampling strategy
    pub resampling_strategy: ResamplingStrategy,
    /// Effective sample size threshold for resampling
    pub ess_threshold: T,
    /// Time step
    pub dt: T,
    /// Where the filter draws its random numbers: unseeded by default, or
    /// seeded with [`ParticleFilterBuilder::seed`](crate::ParticleFilterBuilder::seed).
    pub rng: FilterRng,
    /// When the `_par` methods use rayon's thread pool (see
    /// [`ParallelTuning`](crate::ParallelTuning)). Only present with the
    /// `parallel` feature.
    #[cfg(feature = "parallel")]
    pub parallel_tuning: crate::ParallelTuning,
}

#[cfg(feature = "parallel")]
impl<T> crate::parallel::Tuned for ParticleFilter<T>
where
    T: KalmanScalar,
{
    fn tuning(&mut self) -> &mut crate::ParallelTuning {
        &mut self.parallel_tuning
    }
}

impl<T> ParticleFilter<T>
where
    T: KalmanScalar,
{
    /// Create a new Particle Filter
    #[deprecated(since = "1.0.0-alpha0", note = "Use ParticleFilterBuilder instead")]
    pub fn new(
        state_dim: usize,
        num_particles: usize,
        initial_mean: Vec<T>,
        initial_std: Vec<T>,
        process_noise_std: Vec<T>,
        measurement_noise_std: Vec<T>,
        dt: T,
    ) -> KalmanResult<Self> {
        Self::initialize(
            state_dim,
            num_particles,
            initial_mean,
            initial_std,
            process_noise_std,
            measurement_noise_std,
            dt,
        )
    }

    /// Initialize a new Particle Filter (internal method)
    pub fn initialize(
        state_dim: usize,
        num_particles: usize,
        initial_mean: Vec<T>,
        initial_std: Vec<T>,
        process_noise_std: Vec<T>,
        measurement_noise_std: Vec<T>,
        dt: T,
    ) -> KalmanResult<Self> {
        Self::initialize_with_rng(
            state_dim,
            num_particles,
            initial_mean,
            initial_std,
            process_noise_std,
            measurement_noise_std,
            dt,
            FilterRng::default(),
        )
    }

    /// [`Self::initialize`], drawing the initial particles from `rng` and
    /// keeping it for later steps.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn initialize_with_rng(
        state_dim: usize,
        num_particles: usize,
        initial_mean: Vec<T>,
        initial_std: Vec<T>,
        process_noise_std: Vec<T>,
        measurement_noise_std: Vec<T>,
        dt: T,
        mut filter_rng: FilterRng,
    ) -> KalmanResult<Self> {
        log_filter_dimensions(state_dim, measurement_noise_std.len(), None);
        debug!(
            "Particle Filter: Initializing with {} particles",
            num_particles
        );

        // Resampling and the weight normalisation need at least one particle.
        if num_particles == 0 {
            return Err(KalmanError::BuilderIncomplete(
                "num_particles (must be at least 1, got 0)".to_string(),
            ));
        }

        // Validate dimensions
        if initial_mean.len() != state_dim {
            return Err(KalmanError::DimensionMismatch {
                expected: (state_dim, 1),
                actual: (initial_mean.len(), 1),
            });
        }
        if initial_std.len() != state_dim {
            return Err(KalmanError::DimensionMismatch {
                expected: (state_dim, 1),
                actual: (initial_std.len(), 1),
            });
        }
        if process_noise_std.len() != state_dim {
            return Err(KalmanError::DimensionMismatch {
                expected: (state_dim, 1),
                actual: (process_noise_std.len(), 1),
            });
        }

        // Initialize particles from initial distribution
        let mut particles = Vec::with_capacity(num_particles);
        let mut rng = filter_rng.step();
        let initial_weight = T::one() / T::from(num_particles).unwrap();
        let initial_log_weight = initial_weight.ln();

        for _ in 0..num_particles {
            let mut state = vec![T::zero(); state_dim];
            for i in 0..state_dim {
                let mean_f64 = KalmanScalar::to_f64(&initial_mean[i]);
                let std_f64 = KalmanScalar::to_f64(&initial_std[i]);

                if std_f64 > 0.0f64 {
                    let normal = Normal::new(mean_f64, std_f64).unwrap();
                    state[i] = T::from(normal.sample(&mut rng)).unwrap();
                } else {
                    state[i] = initial_mean[i];
                }
            }

            particles.push(Particle {
                state,
                weight: initial_weight,
                log_weight: initial_log_weight,
            });
        }

        Ok(Self {
            state_dim,
            num_particles,
            particles,
            process_noise_std,
            measurement_noise_std,
            resampling_strategy: ResamplingStrategy::Systematic,
            ess_threshold: T::from(num_particles / 2).unwrap(),
            dt,
            rng: filter_rng,
            #[cfg(feature = "parallel")]
            parallel_tuning: crate::ParallelTuning::default(),
        })
    }

    /// Set resampling strategy
    pub fn set_resampling_strategy(&mut self, strategy: ResamplingStrategy) {
        self.resampling_strategy = strategy;
    }

    /// [`predict`](Self::predict) with the time step `dt` for this call
    /// only: the stored [`dt`](Self::dt) is unchanged, and later calls to
    /// `predict` use it. `motion_model` receives `dt`. The process
    /// noise is used as stored; when it depends on the time step, set it
    /// before the call.
    ///
    /// Returns [`KalmanError::InvalidParameter`] and leaves the filter
    /// unchanged when `dt` is not finite or not greater than zero. To step
    /// with such a `dt` anyway, set the `dt` field and call `predict`, which
    /// does not check it.
    ///
    /// Like `predict`, with the `strict` feature a step that would produce a
    /// non-finite particle is skipped and logged as an error, and this still
    /// returns `Ok`.
    pub fn predict_dt<F>(&mut self, motion_model: F, dt: T) -> KalmanResult<()>
    where
        F: Fn(&[T], T) -> Vec<T>,
    {
        crate::validation::validate_dt(dt)?;
        let stored = core::mem::replace(&mut self.dt, dt);
        self.predict(motion_model);
        self.dt = stored;
        Ok(())
    }

    /// Parallel version of [`Self::predict_dt`]: [`Self::predict_par`] with the time
    /// step `dt` for this call only.
    #[cfg(feature = "parallel")]
    pub fn predict_dt_par<F>(&mut self, motion_model: F, dt: T) -> KalmanResult<()>
    where
        F: Fn(&[T], T) -> Vec<T> + Sync,
        T: Send + Sync,
    {
        crate::validation::validate_dt(dt)?;
        let stored = core::mem::replace(&mut self.dt, dt);
        self.predict_par(motion_model);
        self.dt = stored;
        Ok(())
    }

    /// Predict step: propagate particles through motion model
    pub fn predict<F>(&mut self, motion_model: F)
    where
        F: Fn(&[T], T) -> Vec<T>,
    {
        let chunks = self.rng.chunks();
        self.predict_with(|pf| {
            let noise = pf.process_noise();
            match chunks {
                None => {
                    let mut rng = thread_rng();
                    pf.particles
                        .iter()
                        .map(|p| pf.propagate(&p.state, &motion_model, &noise, &mut rng))
                        .collect()
                }
                Some(chunks) => pf
                    .particles
                    .chunks(CHUNK)
                    .enumerate()
                    .flat_map(|(c, chunk)| {
                        let mut rng = chunks.rng(c);
                        chunk
                            .iter()
                            .map(|p| pf.propagate(&p.state, &motion_model, &noise, &mut rng))
                            .collect::<Vec<_>>()
                    })
                    .collect(),
            }
        })
    }

    /// Parallel version of [`Self::predict`]: the particles are propagated
    /// on rayon's thread pool. `motion_model` must be `Sync`. A seeded filter
    /// (see [`ParticleFilterBuilder::seed`](crate::ParticleFilterBuilder::seed))
    /// makes the same draws as [`Self::predict`], so the result is the same.
    /// An unseeded one draws process noise from each thread's own
    /// `thread_rng`: the result has the same distribution as
    /// [`Self::predict`]'s, but not the same random draws.
    ///
    /// The thread pool is only used when this step takes longer than the
    /// filter's [`ParallelTuning`](crate::ParallelTuning) budget; otherwise
    /// this runs [`Self::predict`].
    #[cfg(feature = "parallel")]
    pub fn predict_par<F>(&mut self, motion_model: F)
    where
        F: Fn(&[T], T) -> Vec<T> + Sync,
        T: Send + Sync,
    {
        crate::parallel::run_step(
            self,
            crate::parallel::Step::Predict,
            |pf| pf.predict(&motion_model),
            |pf| pf.predict_on_pool(&motion_model),
        )
    }

    /// [`Self::predict_par`] on the thread pool.
    #[cfg(feature = "parallel")]
    fn predict_on_pool<F>(&mut self, motion_model: F)
    where
        F: Fn(&[T], T) -> Vec<T> + Sync,
        T: Send + Sync,
    {
        use rayon::prelude::*;
        let chunks = self.rng.chunks();
        self.predict_with(|pf| {
            let noise = pf.process_noise();
            match chunks {
                None => pf
                    .particles
                    .par_iter()
                    .map_init(thread_rng, |rng, p| {
                        pf.propagate(&p.state, &motion_model, &noise, rng)
                    })
                    .collect(),
                Some(chunks) => pf
                    .particles
                    .par_chunks(CHUNK)
                    .enumerate()
                    .map(|(c, chunk)| {
                        let mut rng = chunks.rng(c);
                        chunk
                            .iter()
                            .map(|p| pf.propagate(&p.state, &motion_model, &noise, &mut rng))
                            .collect::<Vec<_>>()
                    })
                    .collect::<Vec<_>>()
                    .concat(),
            }
        })
    }

    /// The process noise distribution of each state component, or `None`
    /// where its standard deviation is not greater than 0.
    fn process_noise(&self) -> Vec<Option<Normal<f64>>> {
        self.process_noise_std
            .iter()
            .map(|s| {
                let noise_std = KalmanScalar::to_f64(s);
                (noise_std > 0.0f64).then(|| Normal::new(0.0, noise_std).unwrap())
            })
            .collect()
    }

    /// One particle's predicted state: `motion_model` plus process noise.
    fn propagate<F, R>(
        &self,
        state: &[T],
        motion_model: &F,
        noise: &[Option<Normal<f64>>],
        rng: &mut R,
    ) -> Vec<T>
    where
        F: Fn(&[T], T) -> Vec<T>,
        R: Rng,
    {
        // Apply motion model
        let mut new_state = motion_model(state, self.dt);

        // Add process noise
        for i in 0..self.state_dim {
            if let Some(normal) = &noise[i] {
                new_state[i] = new_state[i] + T::from(normal.sample(rng)).unwrap();
            }
        }

        new_state
    }

    /// The predict step shared by [`Self::predict`] and `predict_par`:
    /// `propagate_all` returns every particle's predicted state.
    fn predict_with(&mut self, propagate_all: impl FnOnce(&Self) -> Vec<Vec<T>>) {
        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        let mean_state = self.mean();
        debug!(
            "Particle Filter predict: {} prior={:.4}",
            format_state(&mean_state, "mean_state"),
            state_norm(&mean_state)
        );

        let new_states = propagate_all(self);

        // Never commit non-finite particles. `predict` cannot return an error
        // in 1.x, so the step is skipped and an error is logged.
        if crate::linalg::STRICT && !new_states.iter().all(|s| all_finite(s)) {
            error!("Particle Filter predict produced a non-finite particle state; the step was not applied");
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_error("pf", "divergence");
            return;
        }

        for (particle, new_state) in self.particles.iter_mut().zip(new_states) {
            particle.state = new_state;
        }

        let new_mean_state = self.mean();
        debug!(
            "Particle Filter predict: {} posterior={:.4}",
            format_state(&new_mean_state, "mean_state"),
            state_norm(&new_mean_state)
        );

        #[cfg(feature = "prometheus-metrics")]
        {
            _timer.finish_predict("pf");
            crate::metrics::record_prediction("pf");
            crate::metrics::set_state_dimension("pf", self.state_dim);
        }
    }

    /// Update step: update particle weights based on measurement likelihood
    pub fn update<F>(&mut self, measurement: &[T], likelihood_fn: F) -> KalmanResult<()>
    where
        F: Fn(&[T], &[T]) -> T,
    {
        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        debug!(
            "Particle Filter update: {}",
            format_state(measurement, "measurement")
        );

        // Compute every likelihood before touching the weights, so a NaN or
        // infinite likelihood can't corrupt them.
        let likelihoods: Vec<T> = self
            .particles
            .iter()
            .map(|p| likelihood_fn(&p.state, measurement))
            .collect();
        self.apply_likelihoods(
            &likelihoods,
            #[cfg(feature = "prometheus-metrics")]
            _timer,
        )
    }

    /// Parallel version of [`Self::update`]: the likelihoods are computed on
    /// rayon's thread pool. `likelihood_fn` must be `Sync`. The reweighting
    /// and any resampling that follow are the same as in [`Self::update`].
    ///
    /// The thread pool is only used when this step takes longer than the
    /// filter's [`ParallelTuning`](crate::ParallelTuning) budget; otherwise
    /// this runs [`Self::update`].
    #[cfg(feature = "parallel")]
    pub fn update_par<F>(&mut self, measurement: &[T], likelihood_fn: F) -> KalmanResult<()>
    where
        F: Fn(&[T], &[T]) -> T + Sync,
        T: Send + Sync,
    {
        crate::parallel::run_step(
            self,
            crate::parallel::Step::Update,
            |pf| pf.update(measurement, &likelihood_fn),
            |pf| pf.update_on_pool(measurement, &likelihood_fn),
        )
    }

    /// [`Self::update_par`] on the thread pool.
    #[cfg(feature = "parallel")]
    fn update_on_pool<F>(&mut self, measurement: &[T], likelihood_fn: F) -> KalmanResult<()>
    where
        F: Fn(&[T], &[T]) -> T + Sync,
        T: Send + Sync,
    {
        use rayon::prelude::*;

        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        debug!(
            "Particle Filter update: {}",
            format_state(measurement, "measurement")
        );

        let likelihoods: Vec<T> = self
            .particles
            .par_iter()
            .map(|p| likelihood_fn(&p.state, measurement))
            .collect();
        self.apply_likelihoods(
            &likelihoods,
            #[cfg(feature = "prometheus-metrics")]
            _timer,
        )
    }

    /// Update step with a Gaussian measurement model.
    ///
    /// `measurement_fn` maps a particle's state to the measurement it predicts.
    /// Each particle is weighted by the Gaussian likelihood of `measurement`
    /// around that prediction, with independent noise per component whose
    /// standard deviations are `measurement_noise_std`. Use [`Self::update`]
    /// for any other likelihood.
    ///
    /// Returns `DimensionMismatch` if `measurement` or a prediction does not
    /// have one entry per `measurement_noise_std` entry, and
    /// `BuilderIncomplete` if a standard deviation is not finite and greater
    /// than 0. The weights are unchanged when an error is returned.
    pub fn update_gaussian<H>(&mut self, measurement: &[T], measurement_fn: H) -> KalmanResult<()>
    where
        H: Fn(&[T]) -> Vec<T>,
    {
        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        debug!(
            "Particle Filter Gaussian update: {}",
            format_state(measurement, "measurement")
        );

        self.check_gaussian_update(measurement)?;
        let likelihoods = self
            .particles
            .iter()
            .map(|p| self.gaussian_likelihood(measurement, &measurement_fn(&p.state)))
            .collect::<KalmanResult<Vec<T>>>()?;
        self.apply_likelihoods(
            &likelihoods,
            #[cfg(feature = "prometheus-metrics")]
            _timer,
        )
    }

    /// Parallel version of [`Self::update_gaussian`]: the predicted
    /// measurements and likelihoods are computed on rayon's thread pool.
    /// `measurement_fn` must be `Sync`. The errors are the same as for
    /// [`Self::update_gaussian`], except that when several predictions have
    /// the wrong length, which one is reported is not fixed.
    ///
    /// The thread pool is only used when this step takes longer than the
    /// filter's [`ParallelTuning`](crate::ParallelTuning) budget; otherwise
    /// this runs [`Self::update_gaussian`].
    #[cfg(feature = "parallel")]
    pub fn update_gaussian_par<H>(
        &mut self,
        measurement: &[T],
        measurement_fn: H,
    ) -> KalmanResult<()>
    where
        H: Fn(&[T]) -> Vec<T> + Sync,
        T: Send + Sync,
    {
        crate::parallel::run_step(
            self,
            crate::parallel::Step::OtherUpdate,
            |pf| pf.update_gaussian(measurement, &measurement_fn),
            |pf| pf.update_gaussian_on_pool(measurement, &measurement_fn),
        )
    }

    /// [`Self::update_gaussian_par`] on the thread pool.
    #[cfg(feature = "parallel")]
    fn update_gaussian_on_pool<H>(
        &mut self,
        measurement: &[T],
        measurement_fn: H,
    ) -> KalmanResult<()>
    where
        H: Fn(&[T]) -> Vec<T> + Sync,
        T: Send + Sync,
    {
        use rayon::prelude::*;

        #[cfg(feature = "prometheus-metrics")]
        let _timer = crate::metrics::MetricsTimer::start();

        debug!(
            "Particle Filter Gaussian update: {}",
            format_state(measurement, "measurement")
        );

        self.check_gaussian_update(measurement)?;
        let likelihoods = self
            .particles
            .par_iter()
            .map(|p| self.gaussian_likelihood(measurement, &measurement_fn(&p.state)))
            .collect::<KalmanResult<Vec<T>>>()?;
        self.apply_likelihoods(
            &likelihoods,
            #[cfg(feature = "prometheus-metrics")]
            _timer,
        )
    }

    /// Check the measurement length and the noise standard deviations for a
    /// Gaussian update.
    fn check_gaussian_update(&self, measurement: &[T]) -> KalmanResult<()> {
        let m = self.measurement_noise_std.len();
        if measurement.len() != m {
            return Err(KalmanError::DimensionMismatch {
                expected: (m, 1),
                actual: (measurement.len(), 1),
            });
        }
        if let Some(bad) = self
            .measurement_noise_std
            .iter()
            .find(|s| !s.is_finite() || **s <= T::zero())
        {
            return Err(KalmanError::BuilderIncomplete(format!(
                "measurement_noise_std (every entry must be finite and greater than 0, got {})",
                KalmanScalar::to_f64(bad)
            )));
        }
        Ok(())
    }

    /// The Gaussian likelihood of `measurement` around one particle's
    /// `predicted` measurement.
    fn gaussian_likelihood(&self, measurement: &[T], predicted: &[T]) -> KalmanResult<T> {
        let m = self.measurement_noise_std.len();
        if predicted.len() != m {
            return Err(KalmanError::DimensionMismatch {
                expected: (m, 1),
                actual: (predicted.len(), 1),
            });
        }
        // likelihood = exp(-1/2 * sum(((z_i - h_i) / std_i)^2)); the
        // normalising constant is the same for every particle and cancels.
        let half = T::from(0.5).unwrap();
        let mut sq = T::zero();
        for ((&z, &h), &std) in measurement
            .iter()
            .zip(predicted)
            .zip(&self.measurement_noise_std)
        {
            let r = (z - h) / std;
            sq = sq + r * r;
        }
        Ok((-half * sq).exp())
    }

    /// Reweight the particles by `likelihoods` (one per particle) and resample
    /// if the effective sample size falls below the threshold.
    fn apply_likelihoods(
        &mut self,
        likelihoods: &[T],
        #[cfg(feature = "prometheus-metrics")] _timer: crate::metrics::MetricsTimer,
    ) -> KalmanResult<()> {
        if likelihoods.iter().any(|l| !l.is_finite()) {
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_error("pf", "divergence");
            return Err(KalmanError::FilterDivergence(
                "likelihood function returned NaN or infinity; the update was not applied"
                    .to_string(),
            ));
        }
        if likelihoods.iter().all(|l| *l <= T::zero()) {
            // Reset explicitly: the log-sum-exp in normalize_with_likelihoods cannot normalize when
            // every log weight is the same huge negative sentinel, and would
            // leave each weight at 1 instead of 1/N.
            warn!("Particle Filter update: every particle has zero likelihood for this measurement; weights reset to uniform");
            let uniform = T::one() / T::from(self.particles.len()).unwrap();
            let log_uniform = uniform.ln();
            for particle in &mut self.particles {
                particle.weight = uniform;
                particle.log_weight = log_uniform;
            }
        } else {
            self.normalize_with_likelihoods(likelihoods);
        }

        // Check for particle degeneracy and resample if needed
        let ess = self.effective_sample_size();
        debug!(
            "Particle Filter update: ESS={:.2}/{}, threshold={:.2}",
            KalmanScalar::to_f64(&ess),
            self.num_particles,
            KalmanScalar::to_f64(&self.ess_threshold)
        );

        if ess < self.ess_threshold {
            debug!("Particle Filter: Resampling triggered (ESS below threshold)");
            self.resample()?;
        }

        let final_mean_state = self.mean();
        debug!(
            "Particle Filter update: {} posterior={:.4}",
            format_state(&final_mean_state, "mean_state"),
            state_norm(&final_mean_state)
        );

        #[cfg(feature = "prometheus-metrics")]
        {
            _timer.finish_update("pf");
            crate::metrics::record_update("pf");
            crate::metrics::set_effective_particles("pf", KalmanScalar::to_f64(&ess));
        }

        Ok(())
    }

    /// Multiply each particle's weight by its likelihood and renormalize, in
    /// log space. At least one likelihood must be positive.
    fn normalize_with_likelihoods(&mut self, likelihoods: &[T]) {
        // Update weights based on measurement likelihood
        let mut max_log_weight = T::from(-1e308).unwrap();

        for (particle, &likelihood) in self.particles.iter_mut().zip(likelihoods) {
            if likelihood <= T::zero() {
                particle.log_weight = T::from(-1e308).unwrap();
            } else {
                particle.log_weight = particle.log_weight + likelihood.ln();
            }

            if particle.log_weight > max_log_weight {
                max_log_weight = particle.log_weight;
            }
        }

        // Normalize weights using log-sum-exp trick for numerical stability
        let mut log_sum = T::zero();
        for particle in &self.particles {
            log_sum = log_sum + (particle.log_weight - max_log_weight).exp();
        }
        log_sum = max_log_weight + log_sum.ln();

        // Convert back to regular weights
        for particle in &mut self.particles {
            particle.weight = (particle.log_weight - log_sum).exp();
        }
    }

    /// Compute effective sample size (ESS)
    pub fn effective_sample_size(&self) -> T {
        let mut sum_squared = T::zero();
        for particle in &self.particles {
            sum_squared = sum_squared + particle.weight * particle.weight;
        }

        if sum_squared > T::zero() {
            T::one() / sum_squared
        } else {
            T::zero()
        }
    }

    /// Resample particles according to their weights
    pub fn resample(&mut self) -> KalmanResult<()> {
        trace!(
            "Particle Filter: Resampling using {:?} strategy",
            self.resampling_strategy
        );

        #[cfg(feature = "prometheus-metrics")]
        let strategy_str = match self.resampling_strategy {
            ResamplingStrategy::Multinomial => "multinomial",
            ResamplingStrategy::Systematic => "systematic",
            ResamplingStrategy::Stratified => "stratified",
            ResamplingStrategy::Residual => "residual",
        };

        let result = match self.resampling_strategy {
            ResamplingStrategy::Multinomial => self.multinomial_resample(),
            ResamplingStrategy::Systematic => self.systematic_resample(),
            ResamplingStrategy::Stratified => self.stratified_resample(),
            ResamplingStrategy::Residual => self.residual_resample(),
        };

        if result.is_ok() {
            debug!("Particle Filter: Resampling completed, weights reset to uniform");
            #[cfg(feature = "prometheus-metrics")]
            crate::metrics::record_resampling("pf", strategy_str);
        }

        result
    }

    /// Multinomial resampling
    fn multinomial_resample(&mut self) -> KalmanResult<()> {
        let mut rng = self.rng.step();
        let mut new_particles = Vec::with_capacity(self.num_particles);

        // Build cumulative distribution
        let mut cumsum = vec![T::zero(); self.num_particles];
        cumsum[0] = self.particles[0].weight;
        for i in 1..self.num_particles {
            cumsum[i] = cumsum[i - 1] + self.particles[i].weight;
        }

        // Sample new particles
        let uniform_weight = T::one() / T::from(self.num_particles).unwrap();
        let log_weight = uniform_weight.ln();

        for _ in 0..self.num_particles {
            let u: f64 = rng.gen();
            let u_t = T::from(u).unwrap();

            // Binary search for particle
            let mut idx = 0;
            for (i, &cum_weight) in cumsum.iter().enumerate() {
                if u_t <= cum_weight {
                    idx = i;
                    break;
                }
            }

            new_particles.push(Particle {
                state: self.particles[idx].state.clone(),
                weight: uniform_weight,
                log_weight,
            });
        }

        self.particles = new_particles;
        Ok(())
    }

    /// Systematic resampling (lower variance)
    fn systematic_resample(&mut self) -> KalmanResult<()> {
        let mut rng = self.rng.step();
        let mut new_particles = Vec::with_capacity(self.num_particles);

        // Build cumulative distribution
        let mut cumsum = vec![T::zero(); self.num_particles];
        cumsum[0] = self.particles[0].weight;
        for i in 1..self.num_particles {
            cumsum[i] = cumsum[i - 1] + self.particles[i].weight;
        }

        // Systematic resampling
        let step = T::one() / T::from(self.num_particles).unwrap();
        let u0: f64 = rng.gen::<f64>() / self.num_particles as f64;
        let uniform_weight = step;
        let log_weight = uniform_weight.ln();

        let mut j = 0;
        for i in 0..self.num_particles {
            let u = T::from(u0).unwrap() + step * T::from(i).unwrap();

            while j < self.num_particles - 1 && cumsum[j] < u {
                j += 1;
            }

            new_particles.push(Particle {
                state: self.particles[j].state.clone(),
                weight: uniform_weight,
                log_weight,
            });
        }

        self.particles = new_particles;
        Ok(())
    }

    /// Stratified resampling
    fn stratified_resample(&mut self) -> KalmanResult<()> {
        let mut rng = self.rng.step();
        let mut new_particles = Vec::with_capacity(self.num_particles);

        // Build cumulative distribution
        let mut cumsum = vec![T::zero(); self.num_particles];
        cumsum[0] = self.particles[0].weight;
        for i in 1..self.num_particles {
            cumsum[i] = cumsum[i - 1] + self.particles[i].weight;
        }

        // Stratified resampling
        let step = T::one() / T::from(self.num_particles).unwrap();
        let uniform_weight = step;
        let log_weight = uniform_weight.ln();

        for i in 0..self.num_particles {
            let u: f64 = (i as f64 + rng.gen::<f64>()) / self.num_particles as f64;
            let u_t = T::from(u).unwrap();

            // Find particle
            let mut j = 0;
            while j < self.num_particles - 1 && cumsum[j] < u_t {
                j += 1;
            }

            new_particles.push(Particle {
                state: self.particles[j].state.clone(),
                weight: uniform_weight,
                log_weight,
            });
        }

        self.particles = new_particles;
        Ok(())
    }

    /// Residual resampling
    fn residual_resample(&mut self) -> KalmanResult<()> {
        let mut new_particles = Vec::with_capacity(self.num_particles);

        // Deterministic part
        let n_f64 = self.num_particles as f64;
        let mut residuals = Vec::with_capacity(self.num_particles);
        let mut residual_sum = 0.0;

        for particle in &self.particles {
            let expected = KalmanScalar::to_f64(&particle.weight) * n_f64;
            let deterministic = expected.floor() as usize;
            let residual = expected - deterministic as f64;

            // Add deterministic copies
            for _ in 0..deterministic {
                new_particles.push(particle.clone());
            }

            residuals.push(residual);
            residual_sum += residual;
        }

        // Stochastic part for remaining particles
        let remaining = self.num_particles - new_particles.len();
        if remaining > 0 {
            // Normalize residuals
            for r in &mut residuals {
                *r /= residual_sum;
            }

            // Sample from residuals
            let mut rng = self.rng.step();
            for _ in 0..remaining {
                let u: f64 = rng.gen();
                let mut cumsum = 0.0;

                for (i, &r) in residuals.iter().enumerate() {
                    cumsum += r;
                    if u <= cumsum {
                        new_particles.push(self.particles[i].clone());
                        break;
                    }
                }
            }
        }

        // Reset weights
        let uniform_weight = T::one() / T::from(self.num_particles).unwrap();
        let log_weight = uniform_weight.ln();

        for particle in &mut new_particles {
            particle.weight = uniform_weight;
            particle.log_weight = log_weight;
        }

        self.particles = new_particles;
        Ok(())
    }

    /// Get weighted mean estimate
    pub fn mean(&self) -> Vec<T> {
        let mut mean = vec![T::zero(); self.state_dim];

        for particle in &self.particles {
            for i in 0..self.state_dim {
                mean[i] = mean[i] + particle.weight * particle.state[i];
            }
        }

        mean
    }

    /// Get weighted covariance estimate
    pub fn covariance(&self) -> Vec<T> {
        let mean = self.mean();
        let mut cov = vec![T::zero(); self.state_dim * self.state_dim];

        for particle in &self.particles {
            for i in 0..self.state_dim {
                for j in 0..self.state_dim {
                    let di = particle.state[i] - mean[i];
                    let dj = particle.state[j] - mean[j];
                    cov[i * self.state_dim + j] =
                        cov[i * self.state_dim + j] + particle.weight * di * dj;
                }
            }
        }

        cov
    }

    /// Get particle with maximum weight
    pub fn best_particle(&self) -> &Particle<T> {
        self.particles
            .iter()
            .max_by(|a, b| a.weight.partial_cmp(&b.weight).unwrap())
            .unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_particle_filter_basic() {
        let state_dim = 2;
        let num_particles = 100;
        let initial_mean = vec![0.0, 0.0];
        let initial_std = vec![1.0, 1.0];
        let process_noise_std = vec![0.1, 0.1];
        let measurement_noise_std = vec![0.5];

        let mut pf = ParticleFilter::new(
            state_dim,
            num_particles,
            initial_mean,
            initial_std,
            process_noise_std,
            measurement_noise_std,
            0.1,
        )
        .unwrap();

        // Simple motion model: constant velocity
        let motion_model =
            |state: &[f64], dt: f64| -> Vec<f64> { vec![state[0] + state[1] * dt, state[1]] };

        // Simple likelihood: Gaussian around measurement
        let likelihood = |state: &[f64], measurement: &[f64]| -> f64 {
            let diff = state[0] - measurement[0];
            let sigma = 0.5;
            (-0.5 * diff * diff / (sigma * sigma)).exp()
        };

        // Predict and update
        pf.predict(motion_model);
        pf.update(&[1.0], likelihood).unwrap();

        // Check ESS
        let ess = pf.effective_sample_size();
        assert!(ess > 0.0);

        // Check mean is reasonable
        let mean = pf.mean();
        assert!(mean[0].abs() < 5.0);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_resampling_strategies() {
        let state_dim = 1;
        let num_particles = 50;
        let initial_mean = vec![0.0];
        let initial_std = vec![1.0];
        let process_noise_std = vec![0.1];
        let measurement_noise_std = vec![0.5];

        // Test each resampling strategy
        for strategy in [
            ResamplingStrategy::Multinomial,
            ResamplingStrategy::Systematic,
            ResamplingStrategy::Stratified,
            ResamplingStrategy::Residual,
        ] {
            let mut pf = ParticleFilter::new(
                state_dim,
                num_particles,
                initial_mean.clone(),
                initial_std.clone(),
                process_noise_std.clone(),
                measurement_noise_std.clone(),
                0.1,
            )
            .unwrap();

            pf.set_resampling_strategy(strategy);

            // Force resampling by setting skewed weights
            for (i, particle) in pf.particles.iter_mut().enumerate() {
                particle.weight = if i == 0 {
                    0.9
                } else {
                    0.1 / (num_particles - 1) as f64
                };
            }

            pf.resample().unwrap();

            // Check weights are uniform after resampling
            let expected_weight = 1.0 / num_particles as f64;
            for particle in &pf.particles {
                assert!((particle.weight - expected_weight).abs() < 1e-10);
            }
        }
    }

    #[test]
    fn test_zero_particles_is_rejected() {
        let result = ParticleFilter::<f64>::initialize(
            1,
            0,
            vec![0.0],
            vec![1.0],
            vec![0.1],
            vec![0.1],
            0.1,
        );
        assert!(matches!(result, Err(KalmanError::BuilderIncomplete(_))));

        let result = crate::builders::ParticleFilterBuilder::<f64>::new(1, 0)
            .initial_mean(vec![0.0])
            .initial_std(vec![1.0])
            .process_noise_std(vec![0.1])
            .measurement_noise_std(vec![0.1])
            .dt(0.1)
            .build();
        assert!(matches!(result, Err(KalmanError::BuilderIncomplete(_))));

        // One particle is the smallest valid filter.
        assert!(ParticleFilter::<f64>::initialize(
            1,
            1,
            vec![0.0],
            vec![1.0],
            vec![0.1],
            vec![0.1],
            0.1
        )
        .is_ok());
    }

    /// A two-particle, one-measurement filter with the particles at 0 and 1
    /// and equal weights. Resampling is off so the weights can be inspected.
    fn two_particle_filter(noise_std: Vec<f64>) -> ParticleFilter<f64> {
        let mut pf = ParticleFilter::<f64>::initialize(
            1,
            2,
            vec![0.0],
            vec![0.0],
            vec![0.1],
            noise_std,
            0.1,
        )
        .unwrap();
        pf.particles[1].state[0] = 1.0;
        pf.ess_threshold = 0.0;
        pf
    }

    #[test]
    fn test_update_gaussian_weights_by_measurement_noise_std() {
        let mut pf = two_particle_filter(vec![1.0]);
        pf.update_gaussian(&[0.0], |x| vec![x[0]]).unwrap();
        // The likelihood ratio of the particle at 1 to the one at 0 is
        // exp(-1/2 * (1 / std)^2).
        let ratio = pf.particles[1].weight / pf.particles[0].weight;
        assert!((ratio - (-0.5f64).exp()).abs() < 1e-12, "ratio = {ratio}");

        // A smaller std sharpens the likelihood.
        let mut pf = two_particle_filter(vec![0.5]);
        pf.update_gaussian(&[0.0], |x| vec![x[0]]).unwrap();
        let ratio = pf.particles[1].weight / pf.particles[0].weight;
        assert!((ratio - (-2.0f64).exp()).abs() < 1e-12, "ratio = {ratio}");
    }

    #[test]
    fn test_update_gaussian_matches_update_with_the_same_likelihood() {
        let mut a = two_particle_filter(vec![0.7]);
        let mut b = two_particle_filter(vec![0.7]);
        a.update_gaussian(&[0.3], |x| vec![2.0 * x[0]]).unwrap();
        b.update(&[0.3], |x, z| {
            let r = (z[0] - 2.0 * x[0]) / 0.7;
            (-0.5 * r * r).exp()
        })
        .unwrap();
        for (pa, pb) in a.particles.iter().zip(&b.particles) {
            assert!((pa.weight - pb.weight).abs() < 1e-15);
        }
    }

    #[test]
    fn test_update_gaussian_rejects_bad_input_without_changing_weights() {
        let mut pf = two_particle_filter(vec![1.0]);
        let before: Vec<f64> = pf.particles.iter().map(|p| p.weight).collect();
        let weights =
            |pf: &ParticleFilter<f64>| pf.particles.iter().map(|p| p.weight).collect::<Vec<_>>();

        // Measurement length differs from measurement_noise_std.
        assert!(matches!(
            pf.update_gaussian(&[0.0, 0.0], |x| vec![x[0]]),
            Err(KalmanError::DimensionMismatch { .. })
        ));
        // Prediction length differs from measurement_noise_std.
        assert!(matches!(
            pf.update_gaussian(&[0.0], |x| vec![x[0], x[0]]),
            Err(KalmanError::DimensionMismatch { .. })
        ));
        assert_eq!(weights(&pf), before);

        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut pf = two_particle_filter(vec![bad]);
            assert!(
                matches!(
                    pf.update_gaussian(&[0.0], |x| vec![x[0]]),
                    Err(KalmanError::BuilderIncomplete(_))
                ),
                "accepted std {bad}"
            );
            assert_eq!(weights(&pf), before);
        }
    }
}
