//! Information Filter implementation
//!
//! The Information Filter is the dual form of the Kalman filter that operates on
//! information matrices (inverse covariance) and information vectors. This form
//! offers advantages for sparse measurements and distributed sensor networks.
//!
//! # Theory
//!
//! The information form uses:
//! - Information matrix: Y = P^-1
//! - Information vector: y = Y·x = P^-1·x
//!
//! ## Advantages
//! - Natural handling of no measurements (skip update)
//! - Simple fusion via information addition
//! - Better numerical properties for nearly singular covariances
//! - Efficient for sparse measurement systems
//!
//! ## Trade-offs
//! - Prediction step more complex than standard KF
//! - State recovery requires matrix inversion
//! - Initialization requires non-zero prior information

use crate::prelude::*;

#[cfg(not(all(feature = "libm", not(feature = "std"))))]
pub mod consensus;
pub mod conversion;
#[cfg(not(all(feature = "libm", not(feature = "std"))))]
pub mod distributed;
pub mod extended;
pub mod filter;
#[cfg(not(all(feature = "libm", not(feature = "std"))))]
pub mod sparse;

#[cfg(not(all(feature = "libm", not(feature = "std"))))]
pub use consensus::{AverageConsensus, ConsensusAlgorithm, WeightedConsensus};
pub use conversion::{information_to_kalman, kalman_to_information};
#[cfg(not(all(feature = "libm", not(feature = "std"))))]
pub use distributed::{DistributedInformationFilter, NodeState};
pub use extended::ExtendedInformationFilter;
pub use filter::{InformationFilter, InformationState};
#[cfg(not(all(feature = "libm", not(feature = "std"))))]
pub use sparse::SparseInformationFilter;

use crate::types::{KalmanError, KalmanResult, KalmanScalar};
use num_traits::{One, Zero};

/// Information matrix type (Y = P^-1)
pub type InformationMatrix<T> = Vec<T>;

/// Information vector type (y = Y·x)
pub type InformationVector<T> = Vec<T>;

/// Trait for information form operations
pub trait InformationForm<T: KalmanScalar> {
    /// Get information matrix
    fn information_matrix(&self) -> &[T];

    /// Get information vector
    fn information_vector(&self) -> &[T];

    /// Recover state from information form (x = Y^-1·y)
    fn recover_state(&self) -> KalmanResult<Vec<T>>;

    /// Recover covariance from information matrix (P = Y^-1)
    fn recover_covariance(&self) -> KalmanResult<Vec<T>>;

    /// Add information contribution (for sensor fusion)
    fn add_information(&mut self, delta_y: &[T], delta_Y: &[T]);
}
