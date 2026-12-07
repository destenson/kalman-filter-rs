//! Builder patterns for constructing Kalman filters
//!
//! This module provides builder patterns for all filter types, enabling
//! type-safe construction with validation deferred to the build phase.

#[cfg(not(all(feature = "libm", not(feature = "std-base"))))]
mod ensemble;
mod extended;
mod information;
#[cfg(not(all(feature = "libm", not(feature = "std-base"))))]
mod particle;
mod scented;
mod unscented;

#[cfg(not(all(feature = "libm", not(feature = "std-base"))))]
pub use ensemble::EnsembleKalmanFilterBuilder;
pub use extended::ExtendedKalmanFilterBuilder;
pub use information::InformationFilterBuilder;
#[cfg(not(all(feature = "libm", not(feature = "std-base"))))]
pub use particle::ParticleFilterBuilder;
pub use scented::CubatureKalmanFilterBuilder;
pub use unscented::UnscentedKalmanFilterBuilder;
