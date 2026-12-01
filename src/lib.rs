//! # Kalman Filter Implementation
//!
//! This crate provides Kalman filter variants for state estimation in linear
//! and non-linear dynamic systems. A Kalman filter is a recursive estimator
//! that combines predictions from a system model with measurements to
//! estimate the true state of a system.
//!
//! ## Features
//!
//! - Linear Kalman filter ([`filter::KalmanFilter`]) with predict and update steps
//! - Information filter ([`InformationFilter`]), including distributed and sparse forms
//! - Extended Kalman filter ([`ExtendedKalmanFilter`])
//! - Unscented Kalman filter ([`UnscentedKalmanFilter`])
//! - Cubature Kalman filter ([`CubatureKalmanFilter`])
//! - Ensemble Kalman filter ([`EnsembleKalmanFilter`])
//! - Particle filter ([`ParticleFilter`])
//! - Dynamic dimension support without external dependencies
//! - Support for both f32 and f64 precision
//! - Builder pattern for easy initialization
//!
//! ## Example
//!
//! ```
//! use kalman_filters::KalmanFilterBuilder;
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

#[macro_use]
mod macros;

pub mod builder;
pub mod builders;
pub mod ensemble;
/// Error types and result definitions for the Kalman filter library
pub mod error;
pub mod extended;
pub mod filter;
pub mod information;
mod linalg;
pub mod logging;

#[cfg(feature = "prometheus-metrics")]
pub mod metrics;

pub mod particle;
pub mod scented;
pub mod types;
pub mod unscented;
/// Validation utilities for matrices and numerical stability checks
pub mod validation;

// Re-export main types for convenience
pub use builder::KalmanFilterBuilder;
pub use builders::{
    CubatureKalmanFilterBuilder, EnsembleKalmanFilterBuilder, ExtendedKalmanFilterBuilder,
    InformationFilterBuilder, ParticleFilterBuilder, UnscentedKalmanFilterBuilder,
};
pub use ensemble::{EnsembleKalmanFilter, EnsembleStatistics};
pub use error::KalmanError;
pub use extended::ExtendedKalmanFilter;

// Export modern KalmanFilter only when legacy is not enabled
#[cfg(not(feature = "legacy"))]
pub use filter::KalmanFilter;

// Export as ModernKalmanFilter when legacy is enabled
#[cfg(feature = "legacy")]
pub use filter::KalmanFilter as ModernKalmanFilter;

pub use information::filter::InformationFilter;
pub use particle::{Particle, ParticleFilter, ResamplingStrategy};
pub use scented::CubatureKalmanFilter;
pub use types::{JacobianStrategy, KalmanResult, KalmanScalar, NonlinearSystem};
pub use unscented::{UKFParameters, UnscentedKalmanFilter};

#[cfg(feature = "nalgebra")]
pub use filter::StaticKalmanFilter;

#[cfg(feature = "adskalman")]
pub use adskalman;

// Legacy API compatibility
#[cfg(feature = "legacy")]
pub mod legacy;

// When legacy feature is enabled, use the legacy API as default KalmanFilter
#[cfg(feature = "legacy")]
pub use legacy::KalmanFilter;

#[cfg(feature = "nalgebra")]
pub use nalgebra;
