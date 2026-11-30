//! # kalman_filters
//!
//! Kalman filter variants for state estimation in noisy systems.
//!
//! ## Filters
//!
//! - [`KalmanFilter`]: linear Kalman filter
//! - [`InformationFilter`]: information (inverse-covariance) form, plus
//!   sparse, extended and distributed variants in [`information`]
//! - [`ExtendedKalmanFilter`]: linearizes a [`NonlinearSystem`] with Jacobians
//! - [`UnscentedKalmanFilter`]: sigma-point filter for nonlinear systems
//! - [`CubatureKalmanFilter`]: spherical-radial cubature filter
//! - [`EnsembleKalmanFilter`]: Monte Carlo ensemble filter
//! - [`ParticleFilter`]: sequential Monte Carlo filter
//!
//! Each filter has a builder (for example [`ExtendedKalmanFilterBuilder`]),
//! works with `f32` or `f64`, and stores matrices as row-major `Vec<T>`.
//!
//! ## Example
//!
//! ```
//! use kalman_filters::{KalmanFilterBuilder, KalmanFilterTrait};
//!
//! // Create a simple 1D Kalman filter using the builder
//! let mut kf = KalmanFilterBuilder::new(1, 1)
//!     .initial_state(vec![0.0])
//!     .initial_covariance(vec![1.0])
//!     .transition_matrix(vec![1.0])
//!     .process_noise(vec![0.001])
//!     .observation_matrix(vec![1.0])
//!     .measurement_noise(vec![0.1])
//!     .build()
//!     .unwrap();
//!
//! // Predict step
//! kf.predict();
//!
//! // Update with measurement
//! kf.update(&[1.0]).unwrap();
//! ```

#![allow(unused, non_snake_case)] // DO NOT CHANGE

pub mod builder;
pub mod builders;
pub mod ensemble;
/// Error types and result definitions for the Kalman filter library
pub mod error;
pub mod extended;
pub mod filter;
pub mod information;
pub mod logging;
pub mod matrix;

#[cfg(feature = "prometheus-metrics")]
pub mod metrics;

pub mod particle;
pub mod scented;
pub mod types;
pub mod unscented;
pub mod unified;
/// Validation utilities for matrices and numerical stability checks
pub mod validation;

// Compile the README's code blocks as doctests so they cannot drift from the API.
#[cfg(doctest)]
#[doc = include_str!("../README.md")]
struct ReadmeDoctests;

// Re-export main types for convenience
pub use builder::KalmanFilterBuilder;
pub use builders::{
    CubatureKalmanFilterBuilder, EnsembleKalmanFilterBuilder, ExtendedKalmanFilterBuilder,
    InformationFilterBuilder, ParticleFilterBuilder, UnscentedKalmanFilterBuilder,
};
pub use ensemble::{EnsembleKalmanFilter, EnsembleStatistics};
pub use error::KalmanError;
pub use extended::ExtendedKalmanFilter;

pub use filter::KalmanFilter;

pub use information::filter::InformationFilter;
pub use particle::{Particle, ParticleFilter, ResamplingStrategy};
pub use scented::CubatureKalmanFilter;
pub use types::{JacobianStrategy, KalmanResult, KalmanScalar, NonlinearSystem};
pub use unified::{KalmanFilterTrait, UnifiedKalmanFilter};
pub use unscented::{UKFParameters, UnscentedKalmanFilter};

#[cfg(feature = "nalgebra")]
pub use filter::StaticKalmanFilter;

#[cfg(feature = "nalgebra")]
pub use nalgebra;
