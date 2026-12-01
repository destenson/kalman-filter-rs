//! Dense row-major kernels used by the linear Kalman filter: Cholesky
//! factorisation with a scale-relative pivot test, triangular solves, and the
//! PSD checks used to validate inputs and results.
//!
//! Backported from the 2.0 linear core (`dev-main`, `src/matrix` and
//! `src/validation.rs`) for 1.0.2 (DES-145, DES-147, DES-148, DES-149, DES-151).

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
    a.iter().zip(b).fold(T::zero(), |acc, (&x, &y)| acc + x * y)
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
    // Forward: L Y = B.
    for j in 0..m {
        for k in 0..j {
            let l_jk = l[j * m + k];
            for c in 0..n {
                x[j * n + c] = x[j * n + c] - l_jk * x[k * n + c];
            }
        }
        let l_jj = l[j * m + j];
        for c in 0..n {
            x[j * n + c] = x[j * n + c] / l_jj;
        }
    }
    // Backward: Lᵀ X = Y.
    for j in (0..m).rev() {
        for k in j + 1..m {
            let l_kj = l[k * m + j];
            for c in 0..n {
                x[j * n + c] = x[j * n + c] - l_kj * x[k * n + c];
            }
        }
        let l_jj = l[j * m + j];
        for c in 0..n {
            x[j * n + c] = x[j * n + c] / l_jj;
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
/// a diagonal shift proportional to its largest variance.
pub(crate) fn psd_to_working_precision<T: KalmanScalar>(p: &[T], n: usize) -> bool {
    let max_var = (0..n).fold(T::zero(), |acc, i| acc.max(p[i * n + i]));
    let eps = <T as Float>::epsilon();
    let shift = eps.sqrt() * eps.sqrt().sqrt() * max_var + T::min_positive_value();
    let mut work = p.to_vec();
    for i in 0..n {
        work[i * n + i] = work[i * n + i] + shift;
    }
    cholesky_in_place(&mut work, n, T::zero()).is_ok()
}
