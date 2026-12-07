//! Core Ensemble Kalman Filter implementation
//!
//! The EnKF represents the state distribution using an ensemble of realizations,
//! propagating each member through the full nonlinear model and using ensemble
//! statistics to approximate the covariance matrix.
#![allow(unused, non_snake_case)] // DO NOT CHANGE

use crate::prelude::*;

use crate::linalg::all_finite;
use crate::logging::{format_state, log_filter_dimensions, state_norm};
use crate::rng::FilterRng;
use crate::types::{KalmanError, KalmanResult, KalmanScalar, NonlinearSystem};
use num_traits::{One, Zero};
use rand::distributions::Distribution;
use rand_distr::Normal;

/// Statistics computed from an ensemble
#[derive(Debug, Clone)]
pub struct EnsembleStatistics<T: KalmanScalar> {
    /// Ensemble mean
    pub mean: Vec<T>,
    /// Ensemble spread (standard deviation)
    pub spread: Vec<T>,
    /// Ensemble anomalies (deviations from mean)
    pub anomalies: Vec<T>,
}

/// Ensemble Kalman Filter for high-dimensional state estimation
///
/// The EnKF is particularly suited for systems with dimensions >> 1000 where
/// storing and manipulating full covariance matrices becomes prohibitive.
/// It uses Monte Carlo sampling to represent uncertainty.
///
/// # Example
///
/// ```no_run
/// use kalman_filters::{EnsembleKalmanFilterBuilder, NonlinearSystem};
///
/// struct SimpleSystem;
///
/// impl NonlinearSystem<f64> for SimpleSystem {
///     fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
///         vec![state[0] + dt * state[1], state[1]]
///     }
///     
///     fn measurement(&self, state: &[f64]) -> Vec<f64> {
///         vec![state[0]] // Measure position only
///     }
///     
///     fn state_jacobian(&self, _state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
///         vec![1.0, dt, 0.0, 1.0]
///     }
///     
///     fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
///         vec![1.0, 0.0]
///     }
///     
///     fn state_dim(&self) -> usize { 2 }
///     fn measurement_dim(&self) -> usize { 1 }
/// }
///
/// let mut enkf = EnsembleKalmanFilterBuilder::new(SimpleSystem)
///     .initial_mean(vec![0.0, 0.0])
///     .initial_spread(vec![1.0, 0.1])
///     .ensemble_size(100)
///     .process_noise(vec![0.01, 0.0, 0.0, 0.01])
///     .measurement_noise(vec![0.1])
///     .dt(0.1)
///     .build()
///     .unwrap();
///     
/// enkf.forecast();  // Predict step
/// enkf.update(&[1.0]).unwrap(); // Update step
/// ```
pub struct EnsembleKalmanFilter<T, S>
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
    /// Ensemble size
    pub ensemble_size: usize,
    /// Ensemble matrix (N x M) - each column is a member
    pub ensemble: Vec<T>,
    /// Measurement noise covariance (M x M)
    pub R: Vec<T>,
    /// Process noise covariance (N x N) - for additive inflation
    pub Q: Vec<T>,
    /// Multiplicative inflation factor (> 1.0)
    pub inflation_factor: T,
    /// Localization radius (0 = no localization): the distance at which the
    /// Gaspari-Cohn taper used by [`Self::update_localized`] reaches zero.
    pub localization_radius: T,
    /// Control input (optional)
    pub control: Option<Vec<T>>,
    /// Time step
    pub dt: T,
    /// Where the filter draws its random numbers: unseeded by default, or
    /// seeded with
    /// [`EnsembleKalmanFilterBuilder::seed`](crate::EnsembleKalmanFilterBuilder::seed).
    pub rng: FilterRng,
    /// When the `_par` methods use rayon's thread pool (see
    /// [`ParallelTuning`](crate::ParallelTuning)). Only present with the
    /// `parallel` feature.
    #[cfg(feature = "parallel")]
    pub parallel_tuning: crate::ParallelTuning,
}

#[cfg(feature = "parallel")]
impl<T, S> crate::parallel::Tuned for EnsembleKalmanFilter<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    fn tuning(&mut self) -> &mut crate::ParallelTuning {
        &mut self.parallel_tuning
    }
}

impl<T, S> EnsembleKalmanFilter<T, S>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
{
    /// Create a new Ensemble Kalman Filter
    #[deprecated(
        since = "1.0.0-alpha0",
        note = "Use EnsembleKalmanFilterBuilder instead"
    )]
    pub fn new(
        system: S,
        initial_mean: Vec<T>,
        initial_spread: Vec<T>,
        ensemble_size: usize,
        process_noise: Vec<T>,
        measurement_noise: Vec<T>,
        dt: T,
    ) -> KalmanResult<Self> {
        Self::initialize(
            system,
            initial_mean,
            initial_spread,
            ensemble_size,
            process_noise,
            measurement_noise,
            dt,
            T::from(1.05).unwrap(), // Default 5% inflation
            T::zero(),              // No localization by default
            None,
        )
    }

    /// Initialize a new Ensemble Kalman Filter (internal method)
    #[allow(clippy::too_many_arguments)]
    pub fn initialize(
        system: S,
        initial_mean: Vec<T>,
        initial_spread: Vec<T>,
        ensemble_size: usize,
        process_noise: Vec<T>,
        measurement_noise: Vec<T>,
        dt: T,
        inflation_factor: T,
        localization_radius: T,
        control: Option<Vec<T>>,
    ) -> KalmanResult<Self> {
        Self::initialize_with_rng(
            system,
            initial_mean,
            initial_spread,
            ensemble_size,
            process_noise,
            measurement_noise,
            dt,
            inflation_factor,
            localization_radius,
            control,
            FilterRng::default(),
        )
    }

    /// [`Self::initialize`], drawing the initial ensemble from `rng` and
    /// keeping it for later steps.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn initialize_with_rng(
        system: S,
        initial_mean: Vec<T>,
        initial_spread: Vec<T>,
        ensemble_size: usize,
        process_noise: Vec<T>,
        measurement_noise: Vec<T>,
        dt: T,
        inflation_factor: T,
        localization_radius: T,
        control: Option<Vec<T>>,
        mut filter_rng: FilterRng,
    ) -> KalmanResult<Self> {
        let n = system.state_dim();
        let m = system.measurement_dim();

        log_filter_dimensions(n, m, None);
        debug!(
            "Ensemble Kalman Filter: Initializing with {} ensemble members",
            ensemble_size
        );

        // The ensemble covariance divides by ensemble_size - 1, so it needs at
        // least two members.
        if ensemble_size < 2 {
            return Err(KalmanError::BuilderIncomplete(format!(
                "ensemble_size (must be at least 2, got {ensemble_size})"
            )));
        }

        // Validate dimensions
        if initial_mean.len() != n {
            return Err(KalmanError::DimensionMismatch {
                expected: (n, 1),
                actual: (initial_mean.len(), 1),
            });
        }
        if initial_spread.len() != n {
            return Err(KalmanError::DimensionMismatch {
                expected: (n, 1),
                actual: (initial_spread.len(), 1),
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

        // Initialize ensemble from initial distribution
        let mut ensemble = vec![T::zero(); n * ensemble_size];
        let mut rng = filter_rng.step();

        for j in 0..ensemble_size {
            for i in 0..n {
                // Sample from N(mean, spread²)
                let mean_f64 = KalmanScalar::to_f64(&initial_mean[i]);
                let spread_f64 = KalmanScalar::to_f64(&initial_spread[i]);

                if spread_f64 > 0.0f64 {
                    let normal = Normal::new(mean_f64, spread_f64).unwrap();
                    ensemble[i * ensemble_size + j] = T::from(normal.sample(&mut rng)).unwrap();
                } else {
                    ensemble[i * ensemble_size + j] = initial_mean[i];
                }
            }
        }

        Ok(Self {
            system,
            state_dim: n,
            measurement_dim: m,
            ensemble_size,
            ensemble,
            R: measurement_noise,
            Q: process_noise,
            inflation_factor,
            localization_radius,
            control,
            dt,
            rng: filter_rng,
            #[cfg(feature = "parallel")]
            parallel_tuning: crate::ParallelTuning::default(),
        })
    }

    /// Set multiplicative inflation factor
    pub fn set_inflation(&mut self, factor: T) {
        self.inflation_factor = factor;
    }

    /// Set localization radius
    pub fn set_localization(&mut self, radius: T) {
        self.localization_radius = radius;
    }

    /// Set control input
    pub fn set_control(&mut self, control: Vec<T>) {
        self.control = Some(control);
    }

    /// Compute ensemble statistics
    pub fn compute_statistics(&self) -> EnsembleStatistics<T> {
        let n = self.state_dim;
        let m = self.ensemble_size;

        // Compute mean
        let mut mean = vec![T::zero(); n];
        for i in 0..n {
            for j in 0..m {
                mean[i] = mean[i] + self.ensemble[i * m + j];
            }
            mean[i] = mean[i] / T::from(m).unwrap();
        }

        // Compute anomalies and spread
        let mut anomalies = vec![T::zero(); n * m];
        let mut spread = vec![T::zero(); n];

        for i in 0..n {
            for j in 0..m {
                anomalies[i * m + j] = self.ensemble[i * m + j] - mean[i];
                spread[i] = spread[i] + anomalies[i * m + j] * anomalies[i * m + j];
            }
            spread[i] = (spread[i] / T::from(m - 1).unwrap()).sqrt();
        }

        EnsembleStatistics {
            mean,
            spread,
            anomalies,
        }
    }

    /// [`forecast`](Self::forecast) with the time step `dt` for this call
    /// only: the stored [`dt`](Self::dt) is unchanged, and later calls to
    /// `forecast` use it. The process noise is used as stored;
    /// when it depends on the time step, set it before the call.
    ///
    /// Returns [`KalmanError::InvalidParameter`] and leaves the filter
    /// unchanged when `dt` is not finite or not greater than zero. To step
    /// with such a `dt` anyway, set the `dt` field and call `forecast`, which
    /// does not check it.
    ///
    /// Like `forecast`, with the `strict` feature a step that would produce a
    /// non-finite ensemble is skipped and logged as an error, and this still
    /// returns `Ok`.
    pub fn forecast_dt(&mut self, dt: T) -> KalmanResult<()> {
        crate::validation::validate_dt(dt)?;
        let stored = core::mem::replace(&mut self.dt, dt);
        self.forecast();
        self.dt = stored;
        Ok(())
    }

    /// Parallel version of [`Self::forecast_dt`]: [`Self::forecast_par`] with the time
    /// step `dt` for this call only.
    #[cfg(feature = "parallel")]
    pub fn forecast_dt_par(&mut self, dt: T) -> KalmanResult<()>
    where
        S: Sync,
        T: Send + Sync,
    {
        crate::validation::validate_dt(dt)?;
        let stored = core::mem::replace(&mut self.dt, dt);
        self.forecast_par();
        self.dt = stored;
        Ok(())
    }

    /// Forecast step: propagate ensemble through nonlinear model
    pub fn forecast(&mut self) {
        self.forecast_with::<Serial>()
    }

    /// Parallel version of [`Self::forecast`]: the members are propagated
    /// through the state transition on rayon's thread pool. The system must
    /// be `Sync`. The result is the same as [`Self::forecast`]'s.
    ///
    /// The thread pool is only used when this step takes longer than the
    /// filter's [`ParallelTuning`](crate::ParallelTuning) budget; otherwise
    /// this runs [`Self::forecast`].
    #[cfg(feature = "parallel")]
    pub fn forecast_par(&mut self)
    where
        S: Sync,
        T: Send + Sync,
    {
        crate::parallel::run_step(
            self,
            crate::parallel::Step::Predict,
            |f| f.forecast(),
            |f| f.forecast_with::<Parallel>(),
        )
    }

    /// The forecast step shared by [`Self::forecast`] and `forecast_par`.
    fn forecast_with<E: Exec<T, S>>(&mut self) {
        let n = self.state_dim;
        let m = self.ensemble_size;

        let prior_stats = self.compute_statistics();
        debug!(
            "EnKF forecast: {} prior_norm={:.4} spread={:.4}",
            format_state(&prior_stats.mean, "mean"),
            state_norm(&prior_stats.mean),
            state_norm(&prior_stats.spread)
        );

        // Propagate each ensemble member through the nonlinear model
        let mut new_ensemble = E::map_members(self, n, |f, member| {
            f.system
                .state_transition(member, f.control.as_deref(), f.dt)
        });

        // Apply multiplicative inflation to maintain spread
        if self.inflation_factor > T::one() {
            debug!(
                "EnKF forecast: Applying multiplicative inflation factor={:.4}",
                KalmanScalar::to_f64(&self.inflation_factor)
            );
            // Inflate around the forecast mean, not the pre-forecast one, so
            // inflation widens the spread without shifting the ensemble.
            let m_t = T::from(m).unwrap();
            for i in 0..n {
                let row = &mut new_ensemble[i * m..(i + 1) * m];
                let mean = row.iter().fold(T::zero(), |acc, &v| acc + v) / m_t;
                for v in row.iter_mut() {
                    *v = mean + self.inflation_factor * (*v - mean);
                }
            }
        }

        // Never commit a non-finite ensemble. `forecast` cannot return an
        // error in 1.x, so the step is skipped and an error is logged.
        if crate::linalg::STRICT && !all_finite(&new_ensemble) {
            error!("EnKF forecast produced a non-finite ensemble; the step was not applied");
            return;
        }

        self.ensemble = new_ensemble;

        let posterior_stats = self.compute_statistics();
        debug!(
            "EnKF forecast: {} posterior_norm={:.4} spread={:.4}",
            format_state(&posterior_stats.mean, "mean"),
            state_norm(&posterior_stats.mean),
            state_norm(&posterior_stats.spread)
        );
    }

    /// Update step: assimilate observations using stochastic EnKF
    pub fn update(&mut self, observation: &[T]) -> KalmanResult<()> {
        self.update_with_tapers::<Serial>(observation, None)
    }

    /// Parallel version of [`Self::update`]: the members are mapped through
    /// the measurement function, and the ensemble covariances and the member
    /// updates are computed, on rayon's thread pool. The system must be
    /// `Sync`. The perturbed observations are drawn as in [`Self::update`],
    /// and the result is otherwise the same.
    ///
    /// The thread pool is only used when this step takes longer than the
    /// filter's [`ParallelTuning`](crate::ParallelTuning) budget; otherwise
    /// this runs [`Self::update`].
    #[cfg(feature = "parallel")]
    pub fn update_par(&mut self, observation: &[T]) -> KalmanResult<()>
    where
        S: Sync,
        T: Send + Sync,
    {
        crate::parallel::run_step(
            self,
            crate::parallel::Step::Update,
            |f| f.update(observation),
            |f| f.update_with_tapers::<Parallel>(observation, None),
        )
    }

    /// Update step with covariance localization.
    ///
    /// `state_positions` gives the position of each state variable and
    /// `observation_positions` the position of each observation, on a single
    /// axis. When `localization_radius` is greater than 0, each
    /// state-observation and observation-observation covariance estimated
    /// from the ensemble is multiplied by the Gaspari-Cohn function of the
    /// distance between the two positions, which is 1 at distance 0 and
    /// reaches 0 at the radius, so observations do not update state variables
    /// farther away than the radius. With a radius of 0 this is the same as
    /// [`Self::update`].
    ///
    /// Returns `DimensionMismatch` if the position lists are not the state and
    /// measurement dimensions, and `BuilderIncomplete` if a position is not
    /// finite. The ensemble is unchanged when an error is returned.
    pub fn update_localized(
        &mut self,
        observation: &[T],
        state_positions: &[T],
        observation_positions: &[T],
    ) -> KalmanResult<()> {
        let tapers = self.localization_tapers(state_positions, observation_positions)?;
        self.update_with_tapers::<Serial>(observation, tapers)
    }

    /// Parallel version of [`Self::update_localized`], parallelised as
    /// [`Self::update_par`] is. The system must be `Sync`.
    ///
    /// The thread pool is only used when this step takes longer than the
    /// filter's [`ParallelTuning`](crate::ParallelTuning) budget; otherwise
    /// this runs [`Self::update_localized`].
    #[cfg(feature = "parallel")]
    pub fn update_localized_par(
        &mut self,
        observation: &[T],
        state_positions: &[T],
        observation_positions: &[T],
    ) -> KalmanResult<()>
    where
        S: Sync,
        T: Send + Sync,
    {
        let tapers = self.localization_tapers(state_positions, observation_positions)?;
        crate::parallel::run_step(
            self,
            crate::parallel::Step::OtherUpdate,
            |f| f.update_with_tapers::<Serial>(observation, tapers.clone()),
            |f| f.update_with_tapers::<Parallel>(observation, tapers.clone()),
        )
    }

    /// Check the localization positions and compute the state-observation and
    /// observation-observation tapers, or `None` when localization is off.
    #[allow(clippy::type_complexity)]
    fn localization_tapers(
        &self,
        state_positions: &[T],
        observation_positions: &[T],
    ) -> KalmanResult<Option<(Vec<T>, Vec<T>)>> {
        if state_positions.len() != self.state_dim {
            return Err(KalmanError::DimensionMismatch {
                expected: (self.state_dim, 1),
                actual: (state_positions.len(), 1),
            });
        }
        if observation_positions.len() != self.measurement_dim {
            return Err(KalmanError::DimensionMismatch {
                expected: (self.measurement_dim, 1),
                actual: (observation_positions.len(), 1),
            });
        }
        if !all_finite(state_positions) || !all_finite(observation_positions) {
            return Err(KalmanError::BuilderIncomplete(
                "localization positions (every position must be finite)".to_string(),
            ));
        }
        let radius = self.localization_radius;
        let tapers = if radius > T::zero() && radius.is_finite() {
            let taper_xh = state_positions
                .iter()
                .flat_map(|&x| {
                    observation_positions
                        .iter()
                        .map(move |&z| gaspari_cohn((x - z).abs(), radius))
                })
                .collect();
            let taper_hh = observation_positions
                .iter()
                .flat_map(|&a| {
                    observation_positions
                        .iter()
                        .map(move |&b| gaspari_cohn((a - b).abs(), radius))
                })
                .collect();
            Some((taper_xh, taper_hh))
        } else {
            None
        };
        Ok(tapers)
    }

    /// The update shared by [`Self::update`] and [`Self::update_localized`].
    /// `tapers` holds the state-observation (n x m) and observation-observation
    /// (m x m) localization tapers, or `None` for no localization.
    fn update_with_tapers<E: Exec<T, S>>(
        &mut self,
        observation: &[T],
        tapers: Option<(Vec<T>, Vec<T>)>,
    ) -> KalmanResult<()> {
        let n = self.state_dim;
        let m_state = self.ensemble_size;
        let m_obs = self.measurement_dim;

        if observation.len() != m_obs {
            return Err(KalmanError::DimensionMismatch {
                expected: (m_obs, 1),
                actual: (observation.len(), 1),
            });
        }

        debug!("EnKF update: {}", format_state(observation, "observation"));

        // Get ensemble statistics
        let stats = self.compute_statistics();

        // Generate observation ensemble (perturbed observations)
        let mut obs_ensemble = vec![T::zero(); m_obs * m_state];
        let mut rng = self.rng.step();

        for j in 0..m_state {
            for i in 0..m_obs {
                // Sample observation noise
                let obs_f64 = KalmanScalar::to_f64(&observation[i]);
                let noise_var = KalmanScalar::to_f64(&self.R[i * m_obs + i]).sqrt();

                if noise_var > 0.0f64 {
                    let normal = Normal::new(obs_f64, noise_var).unwrap();
                    obs_ensemble[i * m_state + j] = T::from(normal.sample(&mut rng)).unwrap();
                } else {
                    obs_ensemble[i * m_state + j] = observation[i];
                }
            }
        }

        // Transform ensemble through observation operator
        let H_ensemble = E::map_members(self, m_obs, |f, member| f.system.measurement(member));

        // Compute observation ensemble mean
        let mut H_mean = vec![T::zero(); m_obs];
        for i in 0..m_obs {
            for j in 0..m_state {
                H_mean[i] = H_mean[i] + H_ensemble[i * m_state + j];
            }
            H_mean[i] = H_mean[i] / T::from(m_state).unwrap();
        }

        // Compute cross-covariance P_xh and observation covariance P_hh
        // P_xh = (1/(m-1)) * X' * (HX)'T
        // P_hh = (1/(m-1)) * (HX)' * (HX)'T + R

        let mut P_xh = vec![T::zero(); n * m_obs];
        // With localization the ensemble part is tapered before R is added,
        // so P_hh starts at zero; otherwise it starts at R as before.
        let mut P_hh = if tapers.is_some() {
            vec![T::zero(); m_obs * m_obs]
        } else {
            self.R.clone()
        };

        let x_members = Members {
            values: &self.ensemble,
            mean: &stats.mean,
            size: m_state,
        };
        let h_members = Members {
            values: &H_ensemble,
            mean: &H_mean,
            size: m_state,
        };
        E::add_cross_covariance(&mut P_xh, x_members, h_members);
        E::add_cross_covariance(&mut P_hh, h_members, h_members);

        if let Some((taper_xh, taper_hh)) = &tapers {
            for (p, &t) in P_xh.iter_mut().zip(taper_xh) {
                *p = *p * t;
            }
            for ((p, &t), &r) in P_hh.iter_mut().zip(taper_hh).zip(&self.R) {
                *p = *p * t + r;
            }
        }

        // Compute Kalman gain K = P_xh * P_hh^-1
        let P_hh_inv = crate::kernels::spd_inverse(&P_hh, m_obs, "innovation covariance")?;
        let mut K = vec![T::zero(); n * m_obs];

        for i in 0..n {
            for j in 0..m_obs {
                for k in 0..m_obs {
                    K[i * m_obs + j] =
                        K[i * m_obs + j] + P_xh[i * m_obs + k] * P_hh_inv[k * m_obs + j];
                }
            }
        }

        // Update each ensemble member with its own innovation
        let innovations: Vec<T> = obs_ensemble
            .iter()
            .zip(&H_ensemble)
            .map(|(&o, &h)| o - h)
            .collect();
        E::apply_gain(&mut self.ensemble, &K, &innovations, m_obs, m_state);

        let final_stats = self.compute_statistics();
        debug!(
            "EnKF update: {} posterior_norm={:.4} spread={:.4}",
            format_state(&final_stats.mean, "mean"),
            state_norm(&final_stats.mean),
            state_norm(&final_stats.spread)
        );

        Ok(())
    }

    /// Get ensemble mean
    pub fn mean(&self) -> Vec<T> {
        self.compute_statistics().mean
    }

    /// Get ensemble spread
    pub fn spread(&self) -> Vec<T> {
        self.compute_statistics().spread
    }
}

/// The members of an ensemble (`rows x size`, one member per column) and
/// the mean of each row.
#[derive(Clone, Copy)]
struct Members<'a, T> {
    values: &'a [T],
    mean: &'a [T],
    size: usize,
}

/// Map every member (column) of the filter's ensemble through `f`, which
/// returns a `dim`-vector, and return the results as a `dim x size` ensemble.
fn map_member<T, S, F>(
    filter: &EnsembleKalmanFilter<T, S>,
    member: &mut [T],
    j: usize,
    f: &F,
) -> Vec<T>
where
    T: KalmanScalar,
    S: NonlinearSystem<T>,
    F: Fn(&EnsembleKalmanFilter<T, S>, &[T]) -> Vec<T>,
{
    let m = filter.ensemble_size;
    for (i, v) in member.iter_mut().enumerate() {
        *v = filter.ensemble[i * m + j];
    }
    f(filter, member)
}

/// Scatter mapped members (one vector per member) into a `dim x size`
/// ensemble.
fn scatter_members<T: KalmanScalar>(mapped: &[Vec<T>], dim: usize) -> Vec<T> {
    let size = mapped.len();
    let mut out = vec![T::zero(); dim * size];
    for (j, v) in mapped.iter().enumerate() {
        for i in 0..dim {
            out[i * size + j] = v[i];
        }
    }
    out
}

/// Add row `i` of the ensemble cross-covariance of `a` and `b`,
/// `sum_j (a_ij - mean_a_i)(b_kj - mean_b_k) / (size - 1)` for each `k`, to
/// `row`.
fn add_cross_covariance_row<T: KalmanScalar>(
    row: &mut [T],
    i: usize,
    a: Members<'_, T>,
    b: Members<'_, T>,
) {
    let size = a.size;
    let denom = T::from(size - 1).unwrap();
    for (k, p) in row.iter_mut().enumerate() {
        for j in 0..size {
            let a_anomaly = a.values[i * size + j] - a.mean[i];
            let b_anomaly = b.values[k * size + j] - b.mean[k];
            *p = *p + a_anomaly * b_anomaly / denom;
        }
    }
}

/// Add `K * innovation_j` to each member `j` in row `row` of the ensemble.
fn apply_gain_row<T: KalmanScalar>(row: &mut [T], gain_row: &[T], innovations: &[T], size: usize) {
    for (j, e) in row.iter_mut().enumerate() {
        for (k, &g) in gain_row.iter().enumerate() {
            *e = *e + g * innovations[k * size + j];
        }
    }
}

/// How the per-member and per-row work of a forecast or update is run:
/// [`Serial`] on the calling thread, `Parallel` on rayon's thread pool.
trait Exec<T: KalmanScalar, S: NonlinearSystem<T>> {
    /// Map every member through `f` (see [`map_member`]).
    fn map_members<F>(filter: &EnsembleKalmanFilter<T, S>, dim: usize, f: F) -> Vec<T>
    where
        F: Fn(&EnsembleKalmanFilter<T, S>, &[T]) -> Vec<T> + Sync;
    /// Add the cross-covariance of `a` and `b` to `out` (`rows_a x rows_b`).
    fn add_cross_covariance(out: &mut [T], a: Members<'_, T>, b: Members<'_, T>);
    /// Add `K * innovation_j` to each member `j` of `ensemble`.
    fn apply_gain(ensemble: &mut [T], gain: &[T], innovations: &[T], m_obs: usize, size: usize);
}

/// Run the work on the calling thread.
struct Serial;

impl<T: KalmanScalar, S: NonlinearSystem<T>> Exec<T, S> for Serial {
    fn map_members<F>(filter: &EnsembleKalmanFilter<T, S>, dim: usize, f: F) -> Vec<T>
    where
        F: Fn(&EnsembleKalmanFilter<T, S>, &[T]) -> Vec<T> + Sync,
    {
        let mut member = vec![T::zero(); filter.state_dim];
        let mapped: Vec<Vec<T>> = (0..filter.ensemble_size)
            .map(|j| map_member(filter, &mut member, j, &f))
            .collect();
        scatter_members(&mapped, dim)
    }

    fn add_cross_covariance(out: &mut [T], a: Members<'_, T>, b: Members<'_, T>) {
        let cols = b.mean.len();
        if cols == 0 {
            return;
        }
        for (i, row) in out.chunks_mut(cols).enumerate() {
            add_cross_covariance_row(row, i, a, b);
        }
    }

    fn apply_gain(ensemble: &mut [T], gain: &[T], innovations: &[T], m_obs: usize, size: usize) {
        if m_obs == 0 || size == 0 {
            return;
        }
        for (row, gain_row) in ensemble.chunks_mut(size).zip(gain.chunks(m_obs)) {
            apply_gain_row(row, gain_row, innovations, size);
        }
    }
}

/// Run the work on rayon's thread pool.
#[cfg(feature = "parallel")]
struct Parallel;

#[cfg(feature = "parallel")]
impl<T, S> Exec<T, S> for Parallel
where
    T: KalmanScalar + Send + Sync,
    S: NonlinearSystem<T> + Sync,
{
    fn map_members<F>(filter: &EnsembleKalmanFilter<T, S>, dim: usize, f: F) -> Vec<T>
    where
        F: Fn(&EnsembleKalmanFilter<T, S>, &[T]) -> Vec<T> + Sync,
    {
        use rayon::prelude::*;
        let mapped: Vec<Vec<T>> = (0..filter.ensemble_size)
            .into_par_iter()
            .map_init(
                || vec![T::zero(); filter.state_dim],
                |member, j| map_member(filter, member, j, &f),
            )
            .collect();
        scatter_members(&mapped, dim)
    }

    fn add_cross_covariance(out: &mut [T], a: Members<'_, T>, b: Members<'_, T>) {
        use rayon::prelude::*;
        let cols = b.mean.len();
        if cols == 0 {
            return;
        }
        out.par_chunks_mut(cols)
            .enumerate()
            .for_each(|(i, row)| add_cross_covariance_row(row, i, a, b));
    }

    fn apply_gain(ensemble: &mut [T], gain: &[T], innovations: &[T], m_obs: usize, size: usize) {
        use rayon::prelude::*;
        if m_obs == 0 || size == 0 {
            return;
        }
        ensemble
            .par_chunks_mut(size)
            .zip(gain.par_chunks(m_obs))
            .for_each(|(row, gain_row)| apply_gain_row(row, gain_row, innovations, size));
    }
}

/// The Gaspari-Cohn (1999) fifth-order compactly supported correlation
/// function of `distance`, scaled so that it is 1 at distance 0 and reaches 0
/// at `radius` (its half-width is `radius / 2`).
fn gaspari_cohn<T: KalmanScalar>(distance: T, radius: T) -> T {
    let c = |v: f64| T::from(v).unwrap();
    let z = distance / (radius * c(0.5));
    if z <= T::one() {
        ((((c(-0.25) * z + c(0.5)) * z + c(0.625)) * z - c(5.0 / 3.0)) * z * z) + T::one()
    } else if z < c(2.0) {
        ((((c(1.0 / 12.0) * z - c(0.5)) * z + c(0.625)) * z + c(5.0 / 3.0)) * z - c(5.0)) * z
            + c(4.0)
            - c(2.0 / 3.0) / z
    } else {
        T::zero()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Simple nonlinear system for testing
    struct SimpleNonlinearSystem;

    impl NonlinearSystem<f64> for SimpleNonlinearSystem {
        fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
            // Simple nonlinear dynamics
            vec![
                state[0] + state[1] * dt + 0.01 * state[0] * state[0] * dt,
                state[1] * (1.0 - 0.1 * dt),
            ]
        }

        fn measurement(&self, state: &[f64]) -> Vec<f64> {
            // Nonlinear measurement
            vec![state[0] * state[0] + state[1] * state[1]]
        }

        fn state_jacobian(&self, _state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
            unreachable!("EnKF doesn't need Jacobians")
        }

        fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
            unreachable!("EnKF doesn't need Jacobians")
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
    fn test_enkf_basic() {
        let system = SimpleNonlinearSystem;

        let initial_mean = vec![1.0, 0.5];
        let initial_spread = vec![0.1, 0.1];
        let ensemble_size = 50;
        let process_noise = vec![0.01, 0.0, 0.0, 0.01];
        let measurement_noise = vec![0.1];

        let mut enkf = EnsembleKalmanFilter::new(
            system,
            initial_mean,
            initial_spread,
            ensemble_size,
            process_noise,
            measurement_noise,
            0.01,
        )
        .unwrap();

        // Run forecast-update cycle
        enkf.forecast();
        enkf.update(&[1.25]).unwrap();

        // Check ensemble statistics
        let mean = enkf.mean();
        let spread = enkf.spread();

        // Mean should be reasonable
        assert!(mean[0] > 0.5 && mean[0] < 2.0);
        assert!(mean[1] > -0.5 && mean[1] < 1.5);

        // Spread should be positive
        assert!(spread[0] > 0.0);
        assert!(spread[1] > 0.0);
    }

    #[test]
    #[allow(deprecated)] // exercises the deprecated constructor
    fn test_enkf_ensemble_size() {
        let system = SimpleNonlinearSystem;

        let initial_mean = vec![1.0, 0.5];
        let initial_spread = vec![0.1, 0.1];
        let ensemble_size = 100;
        let process_noise = vec![0.01, 0.0, 0.0, 0.01];
        let measurement_noise = vec![0.1];

        let enkf = EnsembleKalmanFilter::new(
            system,
            initial_mean,
            initial_spread,
            ensemble_size,
            process_noise,
            measurement_noise,
            0.01,
        )
        .unwrap();

        assert_eq!(enkf.ensemble_size, 100);
        assert_eq!(enkf.ensemble.len(), 2 * 100); // state_dim * ensemble_size
    }

    #[test]
    fn test_ensemble_smaller_than_two_is_rejected() {
        let build = |size: usize| {
            crate::builders::EnsembleKalmanFilterBuilder::new(SimpleNonlinearSystem)
                .initial_mean(vec![1.0, 0.5])
                .initial_spread(vec![0.1, 0.1])
                .ensemble_size(size)
                .process_noise(vec![0.01, 0.0, 0.0, 0.01])
                .measurement_noise(vec![0.1])
                .dt(0.01)
                .build()
        };
        for size in [0, 1] {
            assert!(
                matches!(build(size), Err(KalmanError::BuilderIncomplete(_))),
                "ensemble_size {size} was accepted"
            );
        }

        // Two members is the smallest valid ensemble.
        assert!(build(2).is_ok());
    }

    /// Two-state random walk observing the first state only.
    struct ObserveFirst;

    impl NonlinearSystem<f64> for ObserveFirst {
        fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
            state.to_vec()
        }
        fn measurement(&self, state: &[f64]) -> Vec<f64> {
            vec![state[0]]
        }
        fn state_jacobian(&self, _state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
            unreachable!("EnKF doesn't need Jacobians")
        }
        fn measurement_jacobian(&self, _state: &[f64]) -> Vec<f64> {
            unreachable!("EnKF doesn't need Jacobians")
        }
        fn state_dim(&self) -> usize {
            2
        }
        fn measurement_dim(&self) -> usize {
            1
        }
    }

    /// A 3-member ensemble whose two states are perfectly correlated, with
    /// R = 0 so the update draws no random observation noise.
    fn correlated_enkf(radius: f64) -> EnsembleKalmanFilter<f64, ObserveFirst> {
        let mut enkf = crate::builders::EnsembleKalmanFilterBuilder::new(ObserveFirst)
            .initial_mean(vec![0.0, 0.0])
            .initial_spread(vec![1.0, 1.0])
            .ensemble_size(3)
            .process_noise(vec![0.0, 0.0, 0.0, 0.0])
            .measurement_noise(vec![0.0])
            .dt(1.0)
            .localization_radius(radius)
            .build()
            .unwrap();
        // Row-major: state i, member j at i * 3 + j.
        enkf.ensemble = vec![-1.0, 0.0, 1.0, -2.0, 0.0, 2.0];
        enkf
    }

    #[test]
    fn test_gaspari_cohn_shape() {
        let r = 4.0f64;
        assert_eq!(gaspari_cohn(0.0, r), 1.0);
        assert!((gaspari_cohn(r / 2.0, r) - 5.0 / 24.0).abs() < 1e-12);
        assert!(gaspari_cohn(r, r).abs() < 1e-12);
        assert_eq!(gaspari_cohn(r * 1.5, r), 0.0);
        // Decreasing on [0, r].
        let mut prev = 1.0;
        for i in 1..=100 {
            let v = gaspari_cohn(r * f64::from(i) / 100.0, r);
            assert!(v <= prev && v >= -1e-12, "not decreasing at step {i}");
            prev = v;
        }
    }

    #[test]
    fn test_update_localized_leaves_states_beyond_the_radius_unchanged() {
        let mut local = correlated_enkf(5.0);
        local
            .update_localized(&[1.0], &[0.0, 10.0], &[0.0])
            .unwrap();
        // The second state is 10 away from the observation, beyond the
        // radius of 5, so it is not updated.
        assert_eq!(&local.ensemble[3..], &[-2.0, 0.0, 2.0]);
        // The observed state is pulled to the exact observation.
        for v in &local.ensemble[..3] {
            assert!((v - 1.0).abs() < 1e-12, "{v}");
        }

        // Without localization the correlated second state moves too.
        let mut global = correlated_enkf(5.0);
        global.update(&[1.0]).unwrap();
        assert!(global.ensemble[3..].iter().all(|v| (v - 2.0).abs() < 1e-12));
    }

    #[test]
    fn test_update_localized_without_effective_localization_matches_update() {
        // A radius of 0 turns localization off: identical to update.
        let mut a = correlated_enkf(0.0);
        let mut b = correlated_enkf(0.0);
        a.update_localized(&[1.0], &[0.0, 10.0], &[0.0]).unwrap();
        b.update(&[1.0]).unwrap();
        assert_eq!(a.ensemble, b.ensemble);

        // A radius far larger than every distance tapers by almost nothing.
        let mut a = correlated_enkf(1e9);
        let mut b = correlated_enkf(1e9);
        a.update_localized(&[1.0], &[0.0, 10.0], &[0.0]).unwrap();
        b.update(&[1.0]).unwrap();
        for (x, y) in a.ensemble.iter().zip(&b.ensemble) {
            assert!((x - y).abs() < 1e-9, "{x} vs {y}");
        }
    }

    #[test]
    fn test_update_localized_rejects_bad_positions_without_changing_the_ensemble() {
        let mut enkf = correlated_enkf(5.0);
        let before = enkf.ensemble.clone();
        assert!(matches!(
            enkf.update_localized(&[1.0], &[0.0], &[0.0]),
            Err(KalmanError::DimensionMismatch { .. })
        ));
        assert!(matches!(
            enkf.update_localized(&[1.0], &[0.0, 1.0], &[]),
            Err(KalmanError::DimensionMismatch { .. })
        ));
        assert!(matches!(
            enkf.update_localized(&[1.0], &[0.0, f64::NAN], &[0.0]),
            Err(KalmanError::BuilderIncomplete(_))
        ));
        assert_eq!(enkf.ensemble, before);
    }
}
