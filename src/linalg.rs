//! Dense row-major kernels used by the linear Kalman filter: Cholesky
//! factorisation with a scale-relative pivot test, triangular solves, and the
//! PSD checks used to validate inputs and results.
//!
//! Backported from the 2.0 linear core (`dev-main`, `src/matrix` and
//! `src/validation.rs`) for 1.0.2.

use crate::prelude::*;

use crate::types::KalmanScalar;
use num_traits::Float;

/// `true` when every entry is finite (no NaN or infinity).
pub(crate) fn all_finite<T: Float>(a: &[T]) -> bool {
    a.iter().all(|v| v.is_finite())
}

/// Relative tolerance for a `k x k` factorisation: `64 k` machine epsilons.
pub(crate) fn rel_tol<T: KalmanScalar>(k: usize) -> T {
    <T as Float>::epsilon() * T::from(k.saturating_mul(64)).unwrap_or_else(T::max_value)
}

/// Copy the upper triangle onto the lower one, so the matrix is exactly symmetric.
pub(crate) fn mirror_upper<T: Copy>(a: &mut [T], n: usize) {
    for i in 0..n {
        for j in i + 1..n {
            a[j * n + i] = a[i * n + j];
        }
    }
}

/// Why a Cholesky factorisation stopped.
pub(crate) enum CholeskyError {
    /// A diagonal entry is NaN or infinite.
    NonFinite,
    /// A pivot is not above `rel_tol` times its own diagonal entry.
    Singular,
}

fn dot<T: Float>(a: &[T], b: &[T]) -> T {
    dot_from(T::zero(), a, b)
}

/// `acc + a[0] b[0] + a[1] b[1] + ...`, added strictly left to right, so it
/// gives the same result as the equivalent indexed loop. Iterating over the
/// slices avoids a bounds check per element.
#[inline]
pub(crate) fn dot_from<T: Float>(acc: T, a: &[T], b: &[T]) -> T {
    a.iter().zip(b).fold(acc, |acc, (&x, &y)| acc + x * y)
}

/// `out[i] = out[i] + alpha * x[i]` for each `i`. Each entry is computed
/// exactly as in the equivalent indexed loop; iterating over the slices avoids
/// the bounds checks and lets the compiler vectorise where the target can.
#[inline]
pub(crate) fn axpy<T: Float>(out: &mut [T], alpha: T, x: &[T]) {
    for (o, &v) in out.iter_mut().zip(x) {
        *o = *o + alpha * v;
    }
}

/// `out[i] = out[i] - alpha * x[i]` for each `i` (see [`axpy`]).
#[inline]
pub(crate) fn axmy<T: Float>(out: &mut [T], alpha: T, x: &[T]) {
    for (o, &v) in out.iter_mut().zip(x) {
        *o = *o - alpha * v;
    }
}

/// In-place Cholesky `S = L Lᵀ` of an `m x m` matrix. Only the lower triangle is
/// read and written. Each pivot is tested against its own diagonal entry, so
/// the verdict does not depend on the overall scale or units of `S`.
pub(crate) fn cholesky_in_place<T: Float>(
    s: &mut [T],
    m: usize,
    rel_tol: T,
) -> Result<(), CholeskyError> {
    for j in 0..m {
        let s_jj = s[j * m + j];
        if !s_jj.is_finite() {
            return Err(CholeskyError::NonFinite);
        }
        let d = s_jj - dot(&s[j * m..j * m + j], &s[j * m..j * m + j]);
        if d.is_nan() || d <= rel_tol * s_jj {
            return Err(CholeskyError::Singular);
        }
        let l_jj = d.sqrt();
        s[j * m + j] = l_jj;
        for i in j + 1..m {
            let v = (s[i * m + j] - dot(&s[i * m..i * m + j], &s[j * m..j * m + j])) / l_jj;
            s[i * m + j] = v;
        }
    }
    Ok(())
}

/// Solve `L Lᵀ X = B` in place, where `l` holds the factor from
/// [`cholesky_in_place`] (`m x m`) and `x` holds `B` (`m x n`, row-major).
pub(crate) fn cholesky_solve_rows<T: Float>(l: &[T], x: &mut [T], m: usize, n: usize) {
    // Forward: L Y = B. Rows before j are already solved.
    for j in 0..m {
        let (done, rest) = x.split_at_mut(j * n);
        let row_j = &mut rest[..n];
        for k in 0..j {
            axmy(row_j, l[j * m + k], &done[k * n..(k + 1) * n]);
        }
        let l_jj = l[j * m + j];
        for v in row_j.iter_mut() {
            *v = *v / l_jj;
        }
    }
    // Backward: Lᵀ X = Y. Rows after j are already solved.
    for j in (0..m).rev() {
        let (head, done) = x.split_at_mut((j + 1) * n);
        let row_j = &mut head[j * n..];
        for k in j + 1..m {
            let r = (k - j - 1) * n;
            axmy(row_j, l[k * m + j], &done[r..r + n]);
        }
        let l_jj = l[j * m + j];
        for v in row_j.iter_mut() {
            *v = *v / l_jj;
        }
    }
}

/// `true` when `a` (`n x n`) is finite, symmetric and positive semi-definite,
/// judged on its correlation form so the verdict is independent of scale.
pub(crate) fn is_psd<T: KalmanScalar>(a: &[T], n: usize) -> bool {
    if a.len() != n * n || !all_finite(a) {
        return false;
    }
    let tol = rel_tol::<T>(n);
    let half = T::one() / (T::one() + T::one());
    let diag = |i: usize| a[i * n + i];
    if (0..n).any(|i| diag(i) < T::zero()) {
        return false;
    }
    let mut work = vec![T::zero(); n * n];
    for i in 0..n {
        for j in 0..=i {
            let (aij, aji) = (a[i * n + j], a[j * n + i]);
            let (di, dj) = (diag(i).sqrt(), diag(j).sqrt());
            if di == T::zero() || dj == T::zero() {
                // PSD forces the whole row/column of a zero variance to vanish.
                if aij != T::zero() || aji != T::zero() {
                    return false;
                }
                work[i * n + j] = if i == j { T::one() } else { T::zero() };
                continue;
            }
            // Divide stepwise so neither tiny nor huge variances under/overflow.
            let (cij, cji) = (aij / di / dj, aji / di / dj);
            let asym = (cij - cji).abs();
            if asym.is_nan() || asym > tol {
                return false;
            }
            work[i * n + j] = (cij + cji) * half + if i == j { tol } else { T::zero() };
        }
    }
    cholesky_in_place(&mut work, n, T::zero()).is_ok()
}

/// `true` when the symmetric `p` is PSD to working precision: it factors after
/// a diagonal shift proportional to its largest variance. `work` is scratch
/// space of the same length as `p`; its contents are overwritten.
pub(crate) fn psd_to_working_precision<T: KalmanScalar>(p: &[T], n: usize, work: &mut [T]) -> bool {
    let max_var = (0..n).fold(T::zero(), |acc, i| acc.max(p[i * n + i]));
    let eps = <T as Float>::epsilon();
    let shift = eps.sqrt() * eps.sqrt().sqrt() * max_var + T::min_positive_value();
    work.copy_from_slice(p);
    for i in 0..n {
        work[i * n + i] = work[i * n + i] + shift;
    }
    cholesky_in_place(work, n, T::zero()).is_ok()
}
