//! Type definitions for Kalman filter implementation

use crate::prelude::*;

use core::fmt;
use num_traits::Float;

#[deprecated(note = "Use crate::error::{KalmanError, KalmanResult} instead")]
pub use crate::error::{KalmanError, KalmanResult};

/// Numerical safeguards of a linear measurement update.
///
/// Each filter stores the options its `update` uses, set with the builders'
/// `update_options` (for example
/// [`KalmanFilterBuilder::update_options`](crate::KalmanFilterBuilder::update_options)),
/// `StaticKalmanFilter::with_update_options`, or the `update_options` field.
/// `update_with` overrides them for one call, in either direction: a filter
/// built with [`UpdateOptions::fast`] can still run one update with
/// [`UpdateOptions::checked`], and a default filter one with `fast`.
///
/// The default depends on the `stable-update` Cargo feature, which is in the
/// crate's default features:
///
/// - With `stable-update` (the default build), the default is
///   [`UpdateOptions::checked`]: the Joseph-form covariance update followed by
///   a check that the new covariance is PSD to working precision.
/// - Without it (`default-features = false` and the feature not added), the
///   default is [`UpdateOptions::fast`], which turns both off: the update is
///   cheaper, but on ill-conditioned models (for example R far below H P Hᵀ)
///   rounding can leave the covariance indefinite, and nothing reports it.
///
/// To keep the checked default in a build without the default features, add
/// `stable-update` to its features. To get the other preset whatever the
/// features, set it explicitly on the filter or pass it to `update_with`.
/// Because Cargo features are additive, another crate in the dependency graph
/// that turns `stable-update` on also gives this crate the checked default.
/// With the `strict` feature, a non-finite result is rejected whichever
/// options are chosen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[non_exhaustive]
pub struct UpdateOptions {
    /// `P = (I - K H) P (I - K H)ᵀ + K R Kᵀ` when `true` (about 2n³ flops);
    /// `P = P - K (H P)` when `false` (about n²m flops).
    pub joseph_form: bool,
    /// Reject an update whose covariance is not PSD to working precision
    /// (one Cholesky factorisation of P, about n³/6 flops).
    pub check_psd: bool,
}

impl Default for UpdateOptions {
    fn default() -> Self {
        Self::new()
    }
}

impl UpdateOptions {
    /// The default: [`UpdateOptions::checked`] when the `stable-update`
    /// feature is on (it is in the default features), and
    /// [`UpdateOptions::fast`] when it is off.
    pub const fn new() -> Self {
        #[cfg(feature = "stable-update")]
        {
            Self::checked()
        }
        #[cfg(not(feature = "stable-update"))]
        {
            Self::fast()
        }
    }

    /// Joseph-form covariance update and PSD check.
    pub const fn checked() -> Self {
        Self {
            joseph_form: true,
            check_psd: true,
        }
    }

    /// Simple covariance update and no PSD check.
    pub const fn fast() -> Self {
        Self {
            joseph_form: false,
            check_psd: false,
        }
    }

    /// Choose the Joseph form (`true`) or `P - K (H P)` (`false`).
    pub const fn with_joseph_form(mut self, on: bool) -> Self {
        self.joseph_form = on;
        self
    }

    /// Turn the PSD check of the updated covariance on or off.
    pub const fn with_psd_check(mut self, on: bool) -> Self {
        self.check_psd = on;
        self
    }
}

/// Trait for numeric types that can be used in Kalman filters
pub trait KalmanScalar: Float + Default + fmt::Debug + fmt::Display + 'static {
    /// Small epsilon value for numerical stability
    fn epsilon() -> Self;
    /// Deprecated: Use epsilon() instead
    fn Epsilon(&self) -> Self {
        <Self as KalmanScalar>::epsilon()
    }

    /// Convert to f64 for logging purposes
    fn to_f64(&self) -> f64 {
        num_traits::cast::ToPrimitive::to_f64(self).unwrap_or(f64::NAN)
    }
}

impl KalmanScalar for f32 {
    fn epsilon() -> Self {
        1e-6
    }
}

impl KalmanScalar for f64 {
    fn epsilon() -> Self {
        1e-10
    }
}

/// Trait for nonlinear system dynamics
pub trait NonlinearSystem<T: KalmanScalar> {
    /// State transition function: x_k+1 = f(x_k, u_k)
    fn state_transition(&self, state: &[T], control: Option<&[T]>, dt: T) -> Vec<T>;

    /// Measurement function: z_k = h(x_k)
    fn measurement(&self, state: &[T]) -> Vec<T>;

    /// State transition Jacobian: F = ∂f/∂x
    fn state_jacobian(&self, state: &[T], control: Option<&[T]>, dt: T) -> Vec<T>;

    /// Measurement Jacobian: H = ∂h/∂x
    fn measurement_jacobian(&self, state: &[T]) -> Vec<T>;

    /// [`state_transition`](Self::state_transition) written into `out`
    /// (length `state_dim()`). The filters call this one, with buffers they
    /// keep between steps. The default calls `state_transition` and copies
    /// its result; implement it to skip that allocation.
    fn state_transition_into(&self, state: &[T], control: Option<&[T]>, dt: T, out: &mut [T]) {
        copy_into(out, &self.state_transition(state, control, dt));
    }

    /// [`measurement`](Self::measurement) written into `out` (length
    /// `measurement_dim()`). The default calls `measurement` and copies.
    fn measurement_into(&self, state: &[T], out: &mut [T]) {
        copy_into(out, &self.measurement(state));
    }

    /// [`state_jacobian`](Self::state_jacobian) written into `out` (row-major,
    /// `state_dim() x state_dim()`). The default calls `state_jacobian` and
    /// copies.
    fn state_jacobian_into(&self, state: &[T], control: Option<&[T]>, dt: T, out: &mut [T]) {
        copy_into(out, &self.state_jacobian(state, control, dt));
    }

    /// [`measurement_jacobian`](Self::measurement_jacobian) written into
    /// `out` (row-major, `measurement_dim() x state_dim()`). The default calls
    /// `measurement_jacobian` and copies.
    fn measurement_jacobian_into(&self, state: &[T], out: &mut [T]) {
        copy_into(out, &self.measurement_jacobian(state));
    }

    /// Get state dimension
    fn state_dim(&self) -> usize;

    /// Get measurement dimension
    fn measurement_dim(&self) -> usize;
}

/// Copy `src` into `out` entry by entry, as far as the shorter of the two
/// goes, so a model that returns the wrong length cannot make a step panic.
fn copy_into<T: Copy>(out: &mut [T], src: &[T]) {
    for (o, &v) in out.iter_mut().zip(src) {
        *o = v;
    }
}

/// Strategy for computing Jacobian matrices
pub enum JacobianStrategy {
    /// User provides analytical Jacobian functions
    Analytical,
    /// Compute Jacobian using finite differences
    Numerical {
        /// Step size for finite difference approximation
        step_size: f64,
    },
    /// Use automatic differentiation (future enhancement)
    #[allow(dead_code)]
    Automatic,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_kalman_scalar_f32() {
        assert_eq!(<f32 as KalmanScalar>::epsilon(), 1e-6);
        let val = 2.5_f32;
        assert_eq!(val.Epsilon(), 1e-6);
        assert!((val.to_f64() - 2.5).abs() < 1e-12);
    }

    #[test]
    fn test_kalman_scalar_f64() {
        assert_eq!(<f64 as KalmanScalar>::epsilon(), 1e-10);
        let val = 1.23456_f64;
        assert_eq!(val.Epsilon(), 1e-10);
        assert!((val.to_f64() - 1.23456).abs() < 1e-10);
    }

    #[test]
    fn test_jacobian_strategy() {
        let _ = JacobianStrategy::Analytical;
        let _ = JacobianStrategy::Numerical { step_size: 1e-6 };
        // Just ensure enum variants can be created
    }

    // Mock implementation for testing NonlinearSystem trait
    struct TestSystem {
        state_dim: usize,
        measurement_dim: usize,
    }

    impl NonlinearSystem<f64> for TestSystem {
        fn state_transition(&self, state: &[f64], _control: Option<&[f64]>, dt: f64) -> Vec<f64> {
            state.iter().map(|&x| x + dt).collect()
        }

        fn measurement(&self, state: &[f64]) -> Vec<f64> {
            vec![state[0]]
        }

        fn state_jacobian(&self, state: &[f64], _control: Option<&[f64]>, _dt: f64) -> Vec<f64> {
            let n = state.len();
            let mut jac = vec![0.0; n * n];
            for i in 0..n {
                jac[i * n + i] = 1.0;
            }
            jac
        }

        fn measurement_jacobian(&self, state: &[f64]) -> Vec<f64> {
            let n = state.len();
            let mut jac = vec![0.0; self.measurement_dim * n];
            jac[0] = 1.0;
            jac
        }

        fn state_dim(&self) -> usize {
            self.state_dim
        }

        fn measurement_dim(&self) -> usize {
            self.measurement_dim
        }
    }

    #[test]
    fn test_nonlinear_system_trait() {
        let system = TestSystem {
            state_dim: 2,
            measurement_dim: 1,
        };

        let state = vec![1.0, 2.0];
        let dt = 0.1;

        let new_state = system.state_transition(&state, None, dt);
        assert_eq!(new_state.len(), 2);
        assert!((new_state[0] - 1.1).abs() < 1e-10);
        assert!((new_state[1] - 2.1).abs() < 1e-10);

        let measurement = system.measurement(&state);
        assert_eq!(measurement.len(), 1);
        assert_eq!(measurement[0], 1.0);

        let state_jac = system.state_jacobian(&state, None, dt);
        assert_eq!(state_jac.len(), 4);
        assert_eq!(state_jac[0], 1.0);
        assert_eq!(state_jac[3], 1.0);

        let meas_jac = system.measurement_jacobian(&state);
        assert_eq!(meas_jac.len(), 2);
        assert_eq!(meas_jac[0], 1.0);
        assert_eq!(meas_jac[1], 0.0);

        assert_eq!(system.state_dim(), 2);
        assert_eq!(system.measurement_dim(), 1);
    }
}
