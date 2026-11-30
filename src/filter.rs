//! The linear Kalman filter.
//!
//! All storage is allocated once in [`LinearKalmanFilter::try_new`]: the model
//! (F, Q, H, R), the estimate (x, P) and a fixed workspace sized for n and m.
//! `predict` and `update` only write into the workspace; when every check has
//! passed, the candidate estimate is committed by swapping two boxed slices
//! (O(1), no copy). A failed step therefore leaves the filter untouched, and
//! steady-state operation performs no heap allocation.
//!
//! Numerics:
//! - predict: `x ← F x`, `P ← F P Fᵀ + Q` (only the upper triangle is
//!   computed, then mirrored: P is exactly symmetric after every step).
//! - update: `S = H P Hᵀ + R` is Cholesky-factored with a pivot test relative to
//!   each diagonal entry of S; `Kᵀ = S⁻¹ (H P)` is obtained by triangular solves
//!   (S is never inverted); by default the covariance uses the Joseph form
//!   `P ← (I − K H) P (I − K H)ᵀ + K R Kᵀ`, a sum of PSD terms.
//!
//! [`FilterOptions`], fixed at construction, trades those guarantees for speed:
//! the cheaper `P ← P − K (H P)` update and/or no per-step PSD check.

use crate::error::{KalmanError, KalmanResult};
use crate::matrix::{
    CholeskyError, add_inplace, add_transpose_matmul_upper, all_finite, axpy, cholesky_in_place,
    cholesky_solve_rows, dot, matmul, matmul_transpose_upper, mirror_upper, rel_tol,
};
use crate::types::KalmanScalar;
use crate::validation::{is_psd, psd_to_working_precision};

/// The public module named by the specification: `kalman_filters::linear`.
pub mod linear {
    pub use super::{CovarianceUpdate, FilterOptions, LinearKalmanFilter};
    pub use crate::builder::{Covariance, LinearKalmanFilterBuilder};
}

/// How [`LinearKalmanFilter::update`] computes the posterior covariance.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub enum CovarianceUpdate {
    /// `P⁺ = (I − K H) P (I − K H)ᵀ + K R Kᵀ`: a sum of PSD terms, robust on
    /// ill-conditioned models (SPEC B11). About 2n³ flops.
    #[default]
    Joseph,
    /// `P⁺ = P − K (H P)`, upper triangle then mirrored, so P stays exactly
    /// symmetric. About n²m flops, but rounding can make P indefinite on
    /// ill-conditioned models.
    Simple,
}

/// Numerical safeguards of a [`LinearKalmanFilter`], fixed at construction.
///
/// The default keeps every SPEC guarantee. [`FilterOptions::fast`] turns both
/// safeguards off; it is up to 2x faster but no longer guarantees that P
/// stays PSD (SPEC B11, B21).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FilterOptions {
    /// Posterior covariance formula. Default: [`CovarianceUpdate::Joseph`].
    pub covariance_update: CovarianceUpdate,
    /// Reject a step whose covariance is not PSD to working precision (one
    /// Cholesky factorisation of P per `predict` and per `update`). When off,
    /// a step is still rejected if its result is not finite. Default: `true`.
    pub check_psd: bool,
}

impl Default for FilterOptions {
    fn default() -> Self {
        Self { covariance_update: CovarianceUpdate::Joseph, check_psd: true }
    }
}

impl FilterOptions {
    /// Simple covariance update and no per-step PSD check.
    pub fn fast() -> Self {
        Self { covariance_update: CovarianceUpdate::Simple, check_psd: false }
    }
}

/// Linear Kalman filter for `x_{k+1} = F x_k + w`, `z_k = H x_k + v`,
/// `w ~ N(0, Q)`, `v ~ N(0, R)`. All matrices are dense and row-major.
#[derive(Debug, Clone)]
pub struct LinearKalmanFilter<T> {
    n: usize,
    m: usize,
    // Estimate.
    x: Box<[T]>, // n
    p: Box<[T]>, // n×n
    // Model; Q and R are stored exactly symmetric.
    f: Box<[T]>, // n×n
    q: Box<[T]>, // n×n
    h: Box<[T]>, // m×n
    r: Box<[T]>, // m×m
    opts: FilterOptions,
    ws: Workspace<T>,
}

/// Scratch buffers, overwritten by every step. `x` and `p` hold the candidate
/// estimate and trade places with the committed one on success.
#[derive(Debug, Clone)]
struct Workspace<T> {
    x: Box<[T]>,   // n    candidate state
    p: Box<[T]>,   // n×n  candidate covariance
    a: Box<[T]>,   // n×n  I − K H
    ap: Box<[T]>,  // n×n  F P (predict) / (I − K H) P (update)
    y: Box<[T]>,   // m    innovation z − H x
    s: Box<[T]>,   // m×m  S, then its Cholesky factor (lower triangle)
    kt: Box<[T]>,  // m×n  H P, then Kᵀ = S⁻¹ H P
    rkt: Box<[T]>, // m×n  R Kᵀ (Joseph) / H P (Simple)
}

impl<T: KalmanScalar> Workspace<T> {
    /// `n·n`, `m·n` and `m·m` are known not to overflow: they are the lengths
    /// of validated input slices.
    fn new(n: usize, m: usize) -> Self {
        let z = |len: usize| vec![T::zero(); len].into_boxed_slice();
        let (nn, mn, mm) = (n * n, m * n, m * m);
        Self { x: z(n), p: z(nn), a: z(nn), ap: z(nn), y: z(m), s: z(mm), kt: z(mn), rkt: z(mn) }
    }
}

fn diverged(what: &str) -> KalmanError {
    KalmanError::FilterDivergence(format!("{what} is not finite"))
}

/// `ZeroDimension` unless both dimensions are positive.
pub(crate) fn check_dims(n: usize, m: usize) -> KalmanResult<()> {
    if n == 0 || m == 0 { Err(KalmanError::ZeroDimension) } else { Ok(()) }
}

/// `Ok` if `data` holds exactly `rows × cols` elements. An overflowing product
/// can never equal a real slice length, so it is a `DimensionMismatch` too.
pub(crate) fn check_len<T>(data: &[T], rows: usize, cols: usize) -> KalmanResult<()> {
    match rows.checked_mul(cols) {
        Some(len) if len == data.len() => Ok(()),
        _ => Err(KalmanError::DimensionMismatch { expected: (rows, cols), actual: (data.len(), 1) }),
    }
}

impl<T: KalmanScalar> LinearKalmanFilter<T> {
    /// The one validated constructor; every other construction path ends here.
    /// Slices are row-major: `x0`: n, `p0`: n×n, `f`: n×n, `q`: n×n, `h`: m×n,
    /// `r`: m×m.
    ///
    /// Errors, checked in this order (one cause, one variant):
    /// `ZeroDimension` (n or m is 0), `DimensionMismatch` (wrong slice length,
    /// including an overflowing `rows × cols`), `NonFiniteInput` (NaN/±∞ in
    /// any input), `InvalidCovariance` (p0 not symmetric PSD),
    /// `InvalidNoiseCovariance` (q or r not symmetric PSD).
    /// Singular PSD matrices are accepted; all tolerances are relative to the
    /// matrix's own diagonal, so validity does not depend on units.
    #[allow(clippy::too_many_arguments)]
    pub fn try_new(
        state_dim: usize,
        measurement_dim: usize,
        x0: &[T],
        p0: &[T],
        f: &[T],
        q: &[T],
        h: &[T],
        r: &[T],
    ) -> KalmanResult<Self> {
        Self::try_new_with(state_dim, measurement_dim, x0, p0, f, q, h, r, FilterOptions::default())
    }

    /// [`try_new`](Self::try_new) with explicit [`FilterOptions`]. The inputs
    /// are validated the same way whatever the options.
    #[allow(clippy::too_many_arguments)]
    pub fn try_new_with(
        state_dim: usize,
        measurement_dim: usize,
        x0: &[T],
        p0: &[T],
        f: &[T],
        q: &[T],
        h: &[T],
        r: &[T],
        opts: FilterOptions,
    ) -> KalmanResult<Self> {
        let (n, m) = (state_dim, measurement_dim);
        check_dims(n, m)?;
        let inputs = [(x0, n, 1), (p0, n, n), (f, n, n), (q, n, n), (h, m, n), (r, m, m)];
        for (data, rows, cols) in inputs {
            check_len(data, rows, cols)?;
        }
        if !inputs.iter().all(|(data, _, _)| all_finite(data)) {
            return Err(KalmanError::NonFiniteInput);
        }

        // Validation borrows workspace buffers as scratch: no extra allocation.
        let mut ws = Workspace::new(n, m);
        if !is_psd(p0, n, &mut ws.p) {
            return Err(KalmanError::InvalidCovariance);
        }
        if !is_psd(q, n, &mut ws.p) || !is_psd(r, m, &mut ws.s) {
            return Err(KalmanError::InvalidNoiseCovariance);
        }
        // Symmetric within tolerance; store exactly symmetric (no arithmetic).
        let mut p: Box<[T]> = p0.into();
        let mut q: Box<[T]> = q.into();
        let mut r: Box<[T]> = r.into();
        mirror_upper(&mut p, n);
        mirror_upper(&mut q, n);
        mirror_upper(&mut r, m);

        Ok(Self { n, m, x: x0.into(), p, f: f.into(), q, h: h.into(), r, opts, ws })
    }

    pub fn state_dim(&self) -> usize {
        self.n
    }

    pub fn measurement_dim(&self) -> usize {
        self.m
    }

    /// The options this filter was built with.
    pub fn options(&self) -> FilterOptions {
        self.opts
    }

    /// State estimate x (length n).
    pub fn state(&self) -> &[T] {
        &self.x
    }

    /// Covariance P (n×n, row-major). Exactly symmetric after any step.
    pub fn covariance(&self) -> &[T] {
        &self.p
    }

    /// State transition matrix F (n×n).
    pub(crate) fn transition(&self) -> &[T] {
        &self.f
    }

    /// Process noise covariance Q (n×n), as stored (exactly symmetric).
    pub(crate) fn process_noise(&self) -> &[T] {
        &self.q
    }

    /// Observation matrix H (m×n).
    pub(crate) fn observation(&self) -> &[T] {
        &self.h
    }

    /// Measurement noise covariance R (m×m), as stored (exactly symmetric).
    pub(crate) fn measurement_noise(&self) -> &[T] {
        &self.r
    }

    /// `x ← F x`, `P ← F P Fᵀ + Q`. If the result is non-finite or (with
    /// [`FilterOptions::check_psd`]) not PSD to working precision, returns
    /// `FilterDivergence` and leaves the filter unchanged.
    pub fn predict(&mut self) -> KalmanResult<()> {
        let n = self.n;
        let ws = &mut self.ws;

        for (xi, f_row) in ws.x.iter_mut().zip(self.f.chunks_exact(n)) {
            *xi = dot(f_row, &self.x);
        }
        matmul(&self.f, &self.p, &mut ws.ap, n, n, n); // F P
        matmul_transpose_upper(&ws.ap, &self.f, &mut ws.p, n, n); // (F P) Fᵀ
        add_inplace(&mut ws.p, &self.q, n * n);
        mirror_upper(&mut ws.p, n);

        self.commit(|| {
            KalmanError::FilterDivergence(
                "predicted covariance lost positive semi-definiteness to rounding".into(),
            )
        })
    }

    /// Incorporate measurement `z` (length m).
    ///
    /// Errors, all leaving the filter unchanged: `DimensionMismatch` (wrong
    /// length), `NonFiniteInput` (NaN/∞ in z), `SingularMatrix` (S not
    /// numerically positive definite relative to its own diagonal, or so
    /// ill-conditioned that the Joseph-form P⁺ is not PSD to working precision),
    /// `FilterDivergence` (non-finite intermediate or result).
    pub fn update(&mut self, z: &[T]) -> KalmanResult<()> {
        let (n, m) = (self.n, self.m);
        if z.len() != m {
            return Err(KalmanError::DimensionMismatch { expected: (m, 1), actual: (z.len(), 1) });
        }
        if !all_finite(z) {
            return Err(KalmanError::NonFiniteInput);
        }
        let ws = &mut self.ws;

        // y = z − H x
        for ((yi, &zi), h_row) in ws.y.iter_mut().zip(z).zip(self.h.chunks_exact(n)) {
            *yi = zi - dot(h_row, &self.x);
        }
        // A non-finite y makes x⁺ = x + K y non-finite: `commit` catches it.

        // H P into kt; S = (H P) Hᵀ + R, exactly symmetric.
        matmul(&self.h, &self.p, &mut ws.kt, m, n, n);
        matmul_transpose_upper(&ws.kt, &self.h, &mut ws.s, m, n);
        add_inplace(&mut ws.s, &self.r, m * m);
        mirror_upper(&mut ws.s, m);

        // S = L Lᵀ, then Kᵀ = S⁻¹ (H P) in place: K = P Hᵀ S⁻¹ without inverting S.
        cholesky_in_place(&mut ws.s, m, rel_tol::<T>(m)).map_err(|e| match e {
            CholeskyError::Singular => KalmanError::SingularMatrix,
            CholeskyError::NonFinite => diverged("innovation covariance"),
        })?;
        if self.opts.covariance_update == CovarianceUpdate::Simple {
            ws.rkt.copy_from_slice(&ws.kt); // keep H P
        }
        cholesky_solve_rows(&ws.s, &mut ws.kt, m, n);

        // x⁺ = x + K y  (sum over rows of Kᵀ)
        ws.x.copy_from_slice(&self.x);
        for (&yj, kt_row) in ws.y.iter().zip(ws.kt.chunks_exact(n)) {
            axpy(yj, kt_row, &mut ws.x);
        }

        if self.opts.covariance_update == CovarianceUpdate::Simple {
            // P⁺ = P − K (H P) = P − Σ_j (Kᵀ row j)ᵀ (H P row j): upper triangle, then mirror.
            ws.p.copy_from_slice(&self.p);
            for (hp_row, kt_row) in ws.rkt.chunks_exact(n).zip(ws.kt.chunks_exact(n)) {
                for (i, p_row) in ws.p.chunks_exact_mut(n).enumerate() {
                    axpy(-kt_row[i], &hp_row[i..], &mut p_row[i..]);
                }
            }
            mirror_upper(&mut ws.p, n);
            return self.commit(|| KalmanError::SingularMatrix);
        }

        // A = I − K H  (subtract the outer products of Kᵀ rows and H rows)
        ws.a.fill(T::zero());
        for (i, row) in ws.a.chunks_exact_mut(n).enumerate() {
            row[i] = T::one();
        }
        for (kt_row, h_row) in ws.kt.chunks_exact(n).zip(self.h.chunks_exact(n)) {
            for (a_row, &k_ij) in ws.a.chunks_exact_mut(n).zip(kt_row) {
                axpy(-k_ij, h_row, a_row);
            }
        }

        // Joseph form: P⁺ = A P Aᵀ + K R Kᵀ  (upper triangle, then mirror)
        matmul(&ws.a, &self.p, &mut ws.ap, n, n, n);
        matmul_transpose_upper(&ws.ap, &ws.a, &mut ws.p, n, n);
        matmul(&self.r, &ws.kt, &mut ws.rkt, m, m, n);
        add_transpose_matmul_upper(&ws.kt, &ws.rkt, &mut ws.p, n);
        mirror_upper(&mut ws.p, n);

        // Rounding in the Joseph sum grows with ‖I − K H‖²; when S is so
        // ill-conditioned that it swamps the posterior, report S as singular
        // rather than commit an invalid covariance.
        self.commit(|| KalmanError::SingularMatrix)
    }

    /// Make the candidate estimate in the workspace current (pointer swap) if
    /// it is finite and (when `check_psd` is on) P is PSD to working precision (SPEC B11/B21; `ws.a` is
    /// free by now and serves as scratch). `on_inconsistent` is a closure so
    /// that no error value is built (or allocated) on success.
    fn commit(&mut self, on_inconsistent: impl FnOnce() -> KalmanError) -> KalmanResult<()> {
        let ws = &mut self.ws;
        if !all_finite(&ws.x) {
            return Err(diverged("candidate state"));
        }
        if !all_finite(&ws.p) {
            return Err(diverged("candidate covariance"));
        }
        if self.opts.check_psd && !psd_to_working_precision(&ws.p, self.n, &mut ws.a) {
            return Err(on_inconsistent());
        }
        core::mem::swap(&mut self.x, &mut ws.x);
        core::mem::swap(&mut self.p, &mut ws.p);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cv_filter() -> LinearKalmanFilter<f64> {
        LinearKalmanFilter::try_new(
            2,
            1,
            &[0.0, 1.0],
            &[1.0, 0.0, 0.0, 1.0],
            &[1.0, 0.1, 0.0, 1.0],
            &[0.01, 0.0, 0.0, 0.01],
            &[1.0, 0.0],
            &[0.1],
        )
        .unwrap()
    }

    #[test]
    fn rejected_steps_leave_filter_unchanged() {
        let mut kf = cv_filter();
        kf.predict().unwrap();
        let before = (kf.state().to_vec(), kf.covariance().to_vec());
        assert!(matches!(kf.update(&[f64::NAN]), Err(KalmanError::NonFiniteInput)));
        assert!(matches!(kf.update(&[1.0, 2.0]), Err(KalmanError::DimensionMismatch { .. })));
        assert_eq!((kf.state().to_vec(), kf.covariance().to_vec()), before);
    }

    #[test]
    fn covariance_is_exactly_symmetric_after_each_step() {
        let mut kf = cv_filter();
        for k in 0..100 {
            kf.predict().unwrap();
            kf.update(&[k as f64 * 0.1]).unwrap();
            let p = kf.covariance();
            assert_eq!(p[1], p[2]);
        }
    }

    #[test]
    fn filter_recovers_after_rejected_step() {
        // F P Fᵀ overflows: predict is rejected and leaves ∞ in the scratch.
        let new = || LinearKalmanFilter::<f64>::try_new(1, 1, &[1.0], &[1e200], &[1e200], &[0.0], &[1.0], &[1.0]).unwrap();
        let mut kf = new();
        assert!(matches!(kf.predict(), Err(KalmanError::FilterDivergence(_))));
        assert_eq!(kf.covariance(), &[1e200]);
        // Stale scratch must not leak: same result as a fresh filter, bit for bit.
        let mut fresh = new();
        kf.update(&[1.0]).unwrap();
        fresh.update(&[1.0]).unwrap();
        assert_eq!((kf.state(), kf.covariance()), (fresh.state(), fresh.covariance()));
    }

    #[test]
    fn invalid_dimensions_do_not_panic() {
        let e = LinearKalmanFilter::<f32>::try_new(0, 1, &[], &[], &[], &[], &[], &[1.0]);
        assert!(matches!(e, Err(KalmanError::ZeroDimension)));
        let e = LinearKalmanFilter::<f32>::try_new(usize::MAX, 1, &[], &[], &[], &[], &[], &[1.0]);
        assert!(matches!(e, Err(KalmanError::DimensionMismatch { .. })));
    }

    #[test]
    fn huge_finite_noise_survives_construction_and_predict() {
        // Averaging the off-diagonal pair as (a + b)/2 would overflow to ∞.
        let q = [1e308; 4];
        let mut kf = LinearKalmanFilter::<f64>::try_new(2, 1, &[0.0; 2], &[0.0; 4], &[0.0; 4], &q, &[1.0, 0.0], &[1.0])
            .unwrap();
        kf.predict().unwrap();
        assert_eq!(kf.covariance(), &q);
    }

    #[test]
    fn nan_in_any_input_is_non_finite_input() {
        let nan = f64::NAN;
        let id = [1.0, 0.0, 0.0, 1.0];
        let bad = [nan, 0.0, 0.0, 1.0];
        for (p0, q) in [(&bad, &id), (&id, &bad)] {
            let e = LinearKalmanFilter::try_new(2, 1, &[0.0; 2], p0, &id, q, &[1.0, 0.0], &[1.0]);
            assert!(matches!(e, Err(KalmanError::NonFiniteInput)), "{e:?}");
        }
        let e = LinearKalmanFilter::try_new(2, 1, &[0.0; 2], &id, &id, &id, &[1.0, 0.0], &[nan]);
        assert!(matches!(e, Err(KalmanError::NonFiniteInput)), "{e:?}");
    }

    fn cv_filter_with(opts: FilterOptions) -> LinearKalmanFilter<f64> {
        LinearKalmanFilter::try_new_with(
            2,
            1,
            &[0.0, 1.0],
            &[1.0, 0.0, 0.0, 1.0],
            &[1.0, 0.1, 0.0, 1.0],
            &[0.01, 0.0, 0.0, 0.01],
            &[1.0, 0.0],
            &[0.1],
            opts,
        )
        .unwrap()
    }

    #[test]
    fn default_options_keep_spec_safeguards() {
        let o = FilterOptions::default();
        assert_eq!(o.covariance_update, CovarianceUpdate::Joseph);
        assert!(o.check_psd);
        assert_eq!(cv_filter().options(), o);
    }

    #[test]
    fn try_new_equals_try_new_with_default_bit_for_bit() {
        let (mut a, mut b) = (cv_filter(), cv_filter_with(FilterOptions::default()));
        for k in 0..50 {
            for kf in [&mut a, &mut b] {
                kf.predict().unwrap();
                kf.update(&[k as f64 * 0.1]).unwrap();
            }
            assert_eq!((a.state(), a.covariance()), (b.state(), b.covariance()));
        }
    }

    #[test]
    fn simple_update_matches_joseph_on_well_conditioned_model() {
        for opts in [
            FilterOptions { covariance_update: CovarianceUpdate::Simple, check_psd: true },
            FilterOptions::fast(),
        ] {
            let (mut j, mut s) = (cv_filter(), cv_filter_with(opts));
            for k in 0..100 {
                for kf in [&mut j, &mut s] {
                    kf.predict().unwrap();
                    kf.update(&[(k as f64 * 0.3).sin()]).unwrap();
                }
                for (a, b) in j.state().iter().zip(s.state()) {
                    assert!((a - b).abs() <= 1e-12 * (1.0 + a.abs()), "{a} vs {b}");
                }
                for (a, b) in j.covariance().iter().zip(s.covariance()) {
                    assert!((a - b).abs() <= 1e-12 * (1.0 + a.abs()), "{a} vs {b}");
                }
                let p = s.covariance();
                assert_eq!(p[1], p[2], "simple update must stay exactly symmetric");
            }
        }
    }

    #[test]
    fn fast_options_still_reject_bad_input_and_leave_filter_unchanged() {
        let mut kf = cv_filter_with(FilterOptions::fast());
        kf.predict().unwrap();
        let before = (kf.state().to_vec(), kf.covariance().to_vec());
        assert!(matches!(kf.update(&[f64::NAN]), Err(KalmanError::NonFiniteInput)));
        assert!(matches!(kf.update(&[1.0, 2.0]), Err(KalmanError::DimensionMismatch { .. })));
        assert_eq!((kf.state().to_vec(), kf.covariance().to_vec()), before);
    }

    #[test]
    fn builder_passes_options_through() {
        use crate::builder::Covariance;
        let kf = LinearKalmanFilter::<f64>::builder(2, 1, &[1.0, 0.1, 0.0, 1.0], &[1.0, 0.0])
            .p0(Covariance::Scalar(1.0))
            .q(Covariance::Scalar(0.01))
            .r(Covariance::Scalar(0.1))
            .options(FilterOptions::fast())
            .try_build()
            .unwrap();
        assert_eq!(kf.options(), FilterOptions::fast());
    }
}
