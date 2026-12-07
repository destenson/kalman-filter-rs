//! Dense row-major kernels used by the linear Kalman filter: Cholesky
//! factorisation with a scale-relative pivot test, triangular solves, and the
//! PSD checks used to validate inputs and results.
//!
//! Backported from the 2.0 linear core (`dev-main`, `src/matrix` and
//! `src/validation.rs`) for 1.0.2.

use crate::prelude::*;

use crate::types::KalmanScalar;
use num_traits::Float;

/// Whether the per-step finiteness checks run: rejecting a non-finite
/// measurement, and refusing to commit a non-finite predict or update result.
/// They run only with the `strict` feature.
pub(crate) const STRICT: bool = cfg!(feature = "strict");

/// `true` when every entry is finite (no NaN or infinity).
#[inline]
pub(crate) fn all_finite<T: Float>(a: &[T]) -> bool {
    a.iter().all(|v| v.is_finite())
}

/// Relative tolerance for a `k x k` factorisation: `64 k` machine epsilons.
pub(crate) fn rel_tol<T: KalmanScalar>(k: usize) -> T {
    <T as Float>::epsilon() * T::from(k.saturating_mul(64)).unwrap_or_else(T::max_value)
}

/// Copy the upper triangle onto the lower one, so the matrix is exactly symmetric.
#[inline]
pub(crate) fn mirror_upper<T: Copy>(a: &mut [T], n: usize) {
    for i in 0..n {
        for j in i + 1..n {
            a[j * n + i] = a[i * n + j];
        }
    }
}

/// Smallest state dimension at which [`gemm`] is used for the `n x n`
/// products of `T`. Below it, matrixmultiply's packing costs more than it
/// saves; its `f32` kernel works on wider blocks, so `f32` breaks even at a
/// larger size than `f64`.
pub(crate) fn gemm_min_dim<T: 'static>() -> usize {
    if core::any::TypeId::of::<T>() == core::any::TypeId::of::<f32>() {
        10
    } else {
        8
    }
}

/// A read-only matrix operand of [`gemm`]: `data[i * rs + j * cs]` is entry
/// `(i, j)`, so a row-major matrix has `rs = cols, cs = 1` and its transpose
/// `rs = 1, cs = cols`.
#[derive(Clone, Copy)]
pub(crate) struct Operand<'a, T> {
    pub data: &'a [T],
    pub rs: usize,
    pub cs: usize,
}

impl<'a, T> Operand<'a, T> {
    /// A row-major `_ x cols` matrix.
    pub fn rows(data: &'a [T], cols: usize) -> Self {
        Self {
            data,
            rs: cols,
            cs: 1,
        }
    }

    /// The transpose of a row-major `_ x cols` matrix.
    pub fn transposed(data: &'a [T], cols: usize) -> Self {
        Self {
            data,
            rs: 1,
            cs: cols,
        }
    }

    /// `true` when every entry of a `rows x cols` view lies inside `data`.
    fn covers(&self, rows: usize, cols: usize) -> bool {
        rows == 0
            || cols == 0
            || (rows - 1)
                .checked_mul(self.rs)
                .and_then(|r| {
                    (cols - 1)
                        .checked_mul(self.cs)
                        .and_then(|c| r.checked_add(c))
                })
                .is_some_and(|last| last < self.data.len())
    }
}

/// `C = alpha A B + beta C` with matrixmultiply, for `f32` and `f64`. `A` is
/// `m x k`, `B` is `k x n`, `C` is `m x n` row-major. When `beta` is zero, C
/// is not read. Returns `false` and leaves `C` untouched for any other scalar
/// type or an operand that does not cover its shape; the caller then uses its
/// own loop.
#[allow(clippy::too_many_arguments)]
pub(crate) fn gemm<T: KalmanScalar>(
    m: usize,
    k: usize,
    n: usize,
    alpha: T,
    a: Operand<'_, T>,
    b: Operand<'_, T>,
    beta: T,
    c: &mut [T],
) -> bool {
    use core::any::TypeId;
    if !a.covers(m, k) || !b.covers(k, n) || m.checked_mul(n).is_none_or(|len| len > c.len()) {
        return false;
    }
    let (rsa, csa) = (a.rs as isize, a.cs as isize);
    let (rsb, csb) = (b.rs as isize, b.cs as isize);
    let (alpha, beta) = (KalmanScalar::to_f64(&alpha), KalmanScalar::to_f64(&beta));
    // SAFETY: T is exactly f64 (or f32) by TypeId, so the pointer casts are
    // identity casts. `covers` checked that every entry matrixmultiply reads
    // from A and B lies inside its slice, and C holds at least m x n entries
    // with row stride n and column stride 1.
    unsafe {
        if TypeId::of::<T>() == TypeId::of::<f64>() {
            matrixmultiply::dgemm(
                m,
                k,
                n,
                alpha,
                a.data.as_ptr().cast::<f64>(),
                rsa,
                csa,
                b.data.as_ptr().cast::<f64>(),
                rsb,
                csb,
                beta,
                c.as_mut_ptr().cast::<f64>(),
                n as isize,
                1,
            );
            return true;
        }
        if TypeId::of::<T>() == TypeId::of::<f32>() {
            matrixmultiply::sgemm(
                m,
                k,
                n,
                alpha as f32,
                a.data.as_ptr().cast::<f32>(),
                rsa,
                csa,
                b.data.as_ptr().cast::<f32>(),
                rsb,
                csb,
                beta as f32,
                c.as_mut_ptr().cast::<f32>(),
                n as isize,
                1,
            );
            return true;
        }
    }
    false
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
#[inline(always)]
pub(crate) fn cholesky_in_place_inline<T: Float>(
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

/// [`cholesky_in_place_inline`], kept out of line for callers with runtime
/// dimensions, so they share one copy.
pub(crate) fn cholesky_in_place<T: Float>(
    s: &mut [T],
    m: usize,
    rel_tol: T,
) -> Result<(), CholeskyError> {
    cholesky_in_place_inline(s, m, rel_tol)
}

/// Solve `L Lᵀ X = B` in place, where `l` holds the factor from
/// [`cholesky_in_place`] (`m x m`) and `x` holds `B` (`m x n`, row-major).
#[inline(always)]
pub(crate) fn cholesky_solve_rows_inline<T: Float>(l: &[T], x: &mut [T], m: usize, n: usize) {
    cholesky_forward_rows(l, x, m, n);
    cholesky_backward_rows(l, x, m, n);
}

/// [`cholesky_solve_rows_inline`], kept out of line for callers with runtime
/// dimensions, so they share one copy.
pub(crate) fn cholesky_solve_rows<T: Float>(l: &[T], x: &mut [T], m: usize, n: usize) {
    cholesky_solve_rows_inline(l, x, m, n)
}

/// Solve `L Y = B` in place (the first half of [`cholesky_solve_rows`]).
#[inline(always)]
pub(crate) fn cholesky_forward_rows<T: Float>(l: &[T], x: &mut [T], m: usize, n: usize) {
    // Rows before j are already solved.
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
}

/// Solve `Lᵀ X = Y` in place (the second half of [`cholesky_solve_rows`]).
#[inline(always)]
pub(crate) fn cholesky_backward_rows<T: Float>(l: &[T], x: &mut [T], m: usize, n: usize) {
    // Rows after j are already solved.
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
#[inline(always)]
pub(crate) fn psd_to_working_precision_inline<T: KalmanScalar>(
    p: &[T],
    n: usize,
    work: &mut [T],
) -> bool {
    let max_var = (0..n).fold(T::zero(), |acc, i| acc.max(p[i * n + i]));
    let eps = <T as Float>::epsilon();
    let shift = eps.sqrt() * eps.sqrt().sqrt() * max_var + T::min_positive_value();
    work.copy_from_slice(p);
    for i in 0..n {
        work[i * n + i] = work[i * n + i] + shift;
    }
    cholesky_in_place_inline(work, n, T::zero()).is_ok()
}

/// [`psd_to_working_precision_inline`], kept out of line for callers with runtime
/// dimensions, so they share one copy.
pub(crate) fn psd_to_working_precision<T: KalmanScalar>(p: &[T], n: usize, work: &mut [T]) -> bool {
    psd_to_working_precision_inline(p, n, work)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn naive(m: usize, k: usize, n: usize, a: Operand<'_, f64>, b: Operand<'_, f64>) -> Vec<f64> {
        let mut c = vec![0.0; m * n];
        for i in 0..m {
            for j in 0..n {
                for l in 0..k {
                    c[i * n + j] += a.data[i * a.rs + l * a.cs] * b.data[l * b.rs + j * b.cs];
                }
            }
        }
        c
    }

    fn matrix(len: usize, seed: f64) -> Vec<f64> {
        (0..len).map(|i| ((i as f64 + seed) * 0.37).sin()).collect()
    }

    #[test]
    fn gemm_matches_naive_for_plain_and_transposed_operands() {
        let (m, k, n) = (5, 9, 7);
        let a = matrix(m * k, 1.0);
        let at = matrix(k * m, 2.0); // read as the transpose of a k x m matrix
        let b = matrix(k * n, 3.0);
        let bt = matrix(n * k, 4.0); // read as the transpose of an n x k matrix
        for (a, b) in [
            (Operand::rows(&a, k), Operand::rows(&b, n)),
            (Operand::transposed(&at, m), Operand::rows(&b, n)),
            (Operand::rows(&a, k), Operand::transposed(&bt, k)),
        ] {
            let want = naive(m, k, n, a, b);
            let mut c = vec![f64::NAN; m * n];
            assert!(
                gemm(m, k, n, 1.0, a, b, 0.0, &mut c),
                "beta = 0 must not read C"
            );
            for (x, y) in c.iter().zip(&want) {
                assert!((x - y).abs() <= 1e-12, "{x} vs {y}");
            }
            // C = 2 C - A B
            assert!(gemm(m, k, n, -1.0, a, b, 2.0, &mut c));
            for (x, y) in c.iter().zip(&want) {
                assert!((x - y).abs() <= 1e-12, "{x} vs {y}");
            }
        }
    }

    #[test]
    fn gemm_works_for_f32() {
        let a: Vec<f32> = (0..6).map(|v| v as f32).collect();
        let b: Vec<f32> = (0..6).map(|v| v as f32 * 0.5).collect();
        let mut c = vec![0.0f32; 4];
        assert!(gemm(
            2,
            3,
            2,
            1.0,
            Operand::rows(&a, 3),
            Operand::rows(&b, 2),
            0.0,
            &mut c
        ));
        // [[0,1,2],[3,4,5]] x [[0,0.5],[1,1.5],[2,2.5]]
        assert_eq!(c, vec![5.0, 6.5, 14.0, 20.0]);
    }

    #[test]
    fn gemm_refuses_operands_that_do_not_cover_the_shape() {
        let a = vec![1.0; 5];
        let b = vec![1.0; 6];
        let mut c = vec![7.0; 4];
        assert!(!gemm(
            2,
            3,
            2,
            1.0,
            Operand::rows(&a, 3),
            Operand::rows(&b, 2),
            0.0,
            &mut c
        ));
        assert_eq!(c, vec![7.0; 4], "C is untouched when gemm refuses");
        let a = vec![1.0; 6];
        let mut short = vec![0.0; 3];
        assert!(!gemm(
            2,
            3,
            2,
            1.0,
            Operand::rows(&a, 3),
            Operand::rows(&b, 2),
            0.0,
            &mut short
        ));
    }
}
