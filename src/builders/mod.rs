//! Builder patterns for constructing Kalman filters
//!
//! This module provides builder patterns for all filter types, enabling
//! type-safe construction with validation deferred to the build phase.

#[cfg(all(feature = "rand", not(all(feature = "libm", not(feature = "std")))))]
mod ensemble;
mod extended;
mod information;
#[cfg(all(feature = "rand", not(all(feature = "libm", not(feature = "std")))))]
mod particle;
mod scented;
mod unscented;

#[cfg(all(feature = "rand", not(all(feature = "libm", not(feature = "std")))))]
pub use ensemble::EnsembleKalmanFilterBuilder;
pub use extended::ExtendedKalmanFilterBuilder;
pub use information::InformationFilterBuilder;
#[cfg(all(feature = "rand", not(all(feature = "libm", not(feature = "std")))))]
pub use particle::ParticleFilterBuilder;
pub use scented::CubatureKalmanFilterBuilder;
pub use unscented::UnscentedKalmanFilterBuilder;
