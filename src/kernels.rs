//! Filter math shared by every filter, implemented once.
//!
//! All matrices are dense and row-major, passed as slices. Each kernel writes
//! its result into buffers the caller provides, so a caller that owns
//! fixed-size storage (such as `StaticKalmanFilter`) runs without allocating,
//! and a caller with `Vec` storage decides when to allocate.

use crate::prelude::*;

use crate::linalg::{
    all_finite, axmy, axpy, cholesky_backward_rows, cholesky_in_place, cholesky_in_place_inline,
    cholesky_solve_rows, cholesky_solve_rows_inline, dot_from, gemm, gemm_min_dim, mirror_upper,
    psd_to_working_precision, psd_to_working_precision_inline, rel_tol, CholeskyError, Operand,
    STRICT,
};
use crate::types::{KalmanError, KalmanResult, KalmanScalar, UpdateOptions};

/// `out = A x` for an `out.len() x cols` matrix `A`.
#[inline]
pub(crate) fn mat_vec<T: KalmanScalar>(a: &[T], x: &[T], cols: usize, out: &mut [T]) {
    for (i, o) in out.iter_mut().enumerate() {
        *o = dot_from(T::zero(), &a[i * cols..(i + 1) * cols], &x[..cols]);
    }
}

/// `out = z - H x` for an `m x n` matrix `H`, where `m = z.len()`.
#[inline]
pub(crate) fn innovation<T: KalmanScalar>(z: &[T], h: &[T], x: &[T], n: usize, out: &mut [T]) {
    for (i, (o, &zi)) in out.iter_mut().zip(z).enumerate() {
        *o = zi - dot_from(T::zero(), &h[i * n..(i + 1) * n], &x[..n]);
    }
}

/// `out = F P Fᵀ + Q` for `n x n` matrices, exactly symmetric: the upper
/// triangle is computed and mirrored. `fp` is `n x n` scratch.
pub(crate) fn propagate_covariance<T: KalmanScalar>(
    f: &[T],
    p: &[T],
    q: &[T],
    n: usize,
    fp: &mut [T],
    out: &mut [T],
) {
    #[cfg(feature = "small-dims")]
    if small::propagate_covariance(f, p, q, n, fp, out) {
        return;
    }
    propagate_covariance_inline(f, p, q, n, fp, out, gemm_min_dim::<T>())
}

/// [`propagate_covariance`] forced inline, for callers with compile-time dimensions
/// (`StaticKalmanFilter`), so the loops are specialised to them. Callers with
/// runtime dimensions use [`propagate_covariance`], which keeps one shared copy.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn propagate_covariance_inline<T: KalmanScalar>(
    f: &[T],
    p: &[T],
    q: &[T],
    n: usize,
    fp: &mut [T],
    out: &mut [T],
    gemm_min: usize,
) {
    if n >= gemm_min {
        let (one, zero) = (T::one(), T::zero());
        out[..n * n].copy_from_slice(&q[..n * n]);
        if gemm(
            n,
            n,
            n,
            one,
            Operand::rows(f, n),
            Operand::rows(p, n),
            zero,
            fp,
        ) && gemm(
            n,
            n,
            n,
            one,
            Operand::rows(fp, n),
            Operand::transposed(f, n),
            one,
            out,
        ) {
            mirror_upper(out, n);
            return;
        }
    }
    // F P, walking rows of P contiguously.
    fp[..n * n].fill(T::zero());
    for i in 0..n {
        let fp_i = &mut fp[i * n..(i + 1) * n];
        for k in 0..n {
            axpy(fp_i, f[i * n + k], &p[k * n..(k + 1) * n]);
        }
    }
    // (F P) Fᵀ + Q on the upper triangle.
    out[..n * n].copy_from_slice(&q[..n * n]);
    for i in 0..n {
        let fp_i = &fp[i * n..(i + 1) * n];
        for j in i..n {
            let ij = i * n + j;
            out[ij] = dot_from(out[ij], fp_i, &f[j * n..(j + 1) * n]);
        }
    }
    mirror_upper(out, n);
}

/// Copies of [`propagate_covariance`] and [`linear_update`] with the state
/// and measurement dimensions fixed at compile time, for every `m <= n` below
/// the size where the products switch to [`gemm`]. They run the same
/// operations in the same order as the generic code, so the results are
/// identical; the dimensions being constants lets the compiler unroll the loops.
#[cfg(feature = "small-dims")]
mod small {
    use super::{
        linear_update_inline, propagate_covariance_inline, UpdateFailure, UpdateOptions,
        UpdateScratch,
    };
    use crate::linalg::gemm_min_dim;
    use crate::types::KalmanScalar;

    #[inline(never)]
    fn propagate<T: KalmanScalar, const N: usize>(
        f: &[T],
        p: &[T],
        q: &[T],
        fp: &mut [T],
        out: &mut [T],
    ) {
        propagate_covariance_inline(
            &f[..N * N],
            &p[..N * N],
            &q[..N * N],
            N,
            &mut fp[..N * N],
            &mut out[..N * N],
            gemm_min_dim::<T>(),
        );
    }

    #[inline(never)]
    #[allow(clippy::too_many_arguments)]
    fn update<T: KalmanScalar, const N: usize, const M: usize>(
        x: &[T],
        p: &[T],
        h: &[T],
        r: &[T],
        y: &[T],
        ws: UpdateScratch<'_, T>,
        new_x: &mut [T],
        new_p: &mut [T],
        opts: UpdateOptions,
    ) -> Result<(), UpdateFailure> {
        linear_update_inline(
            &x[..N],
            &p[..N * N],
            &h[..M * N],
            &r[..M * M],
            &y[..M],
            N,
            M,
            ws,
            &mut new_x[..N],
            &mut new_p[..N * N],
            opts,
            gemm_min_dim::<T>(),
        )
    }

    /// Whether `n` is below the size where `T`'s products switch to `gemm`.
    /// The type test is a constant, so the copies `T` can never reach are
    /// left out of the build.
    #[inline(always)]
    fn covered<T: 'static>(n: usize) -> bool {
        n < gemm_min_dim::<T>()
    }

    macro_rules! dispatch_propagate {
        ($($n:literal)*) => {
            /// Run the copy for `n`, if there is one; `false` when there is not.
            pub(super) fn propagate_covariance<T: KalmanScalar>(
                f: &[T],
                p: &[T],
                q: &[T],
                n: usize,
                fp: &mut [T],
                out: &mut [T],
            ) -> bool {
                if !covered::<T>(n) {
                    return false;
                }
                match n {
                    $($n => propagate::<T, $n>(f, p, q, fp, out),)*
                    _ => return false,
                }
                true
            }
        };
    }
    dispatch_propagate!(1 2 3 4 5 6 7 8 9);

    macro_rules! dispatch_update {
        ($(($n:literal, $m:literal))*) => {
            /// Run the copy for `(n, m)`, if there is one; the scratch back
            /// when there is not.
            #[allow(clippy::too_many_arguments)]
            pub(super) fn linear_update<'a, T: KalmanScalar>(
                x: &[T],
                p: &[T],
                h: &[T],
                r: &[T],
                y: &[T],
                n: usize,
                m: usize,
                ws: UpdateScratch<'a, T>,
                new_x: &mut [T],
                new_p: &mut [T],
                opts: UpdateOptions,
            ) -> Result<Result<(), UpdateFailure>, UpdateScratch<'a, T>> {
                if !covered::<T>(n) {
                    return Err(ws);
                }
                Ok(match (n, m) {
                    $(($n, $m) => update::<T, $n, $m>(x, p, h, r, y, ws, new_x, new_p, opts),)*
                    _ => return Err(ws),
                })
            }
        };
    }
    dispatch_update!(
        (1, 1)(2, 1)(2, 2)(3, 1)(3, 2)(3, 3)(4, 1)(4, 2)(4, 3)(4, 4)(5, 1)(5, 2)(5, 3)(5, 4)(5, 5)(
            6, 1
        )(6, 2)(6, 3)(6, 4)(6, 5)(6, 6)(7, 1)(7, 2)(7, 3)(7, 4)(7, 5)(7, 6)(7, 7)(8, 1)(
            8, 2
        )(8, 3)(8, 4)(8, 5)(8, 6)(8, 7)(8, 8)(9, 1)(9, 2)(9, 3)(9, 4)(9, 5)(9, 6)(9, 7)(
            9, 8
        )(9, 9)
    );
}

/// Copy `a` into `l` and factor it in place as `L Lᵀ`, with a pivot test
/// relative to each diagonal entry, so the verdict does not depend on the
/// scale or units of `a`.
pub(crate) fn factor_spd<T: KalmanScalar>(
    a: &[T],
    n: usize,
    l: &mut [T],
) -> Result<(), CholeskyError> {
    l[..n * n].copy_from_slice(&a[..n * n]);
    cholesky_in_place(l, n, rel_tol::<T>(n))
}

/// The crate error for a failed factorisation of the matrix named `what`.
pub(crate) fn factor_error(e: CholeskyError, what: &str) -> KalmanError {
    match e {
        CholeskyError::Singular => {
            debug!("{} is singular", what);
            KalmanError::SingularMatrix
        }
        CholeskyError::NonFinite => {
            KalmanError::FilterDivergence(format!("{} is not finite", what))
        }
    }
}

/// Inverse of a symmetric positive definite `n x n` matrix, by Cholesky
/// factorisation and triangular solves, exactly symmetric. Only the lower
/// triangle of `a` is read. Fails with `SingularMatrix` when a pivot is not
/// above a tolerance relative to its own diagonal entry, so the verdict does
/// not depend on the scale of `a`, and when the inverse is not finite.
pub(crate) fn spd_inverse<T: KalmanScalar>(a: &[T], n: usize, what: &str) -> KalmanResult<Vec<T>> {
    #[cfg(feature = "prometheus-metrics")]
    let _timer = crate::metrics::MetricsTimer::start();

    let mut l = vec![T::zero(); n * n];
    factor_spd(a, n, &mut l).map_err(|e| factor_error(e, what))?;
    let mut inv = vec![T::zero(); n * n];
    for i in 0..n {
        inv[i * n + i] = T::one();
    }
    // Forward solve L Y = I. Row k of Y is zero beyond column k, so each
    // row operation reads only columns 0..=k; skipping the zero terms leaves
    // every entry exactly as the full solve computes it.
    for j in 0..n {
        let (done, rest) = inv.split_at_mut(j * n);
        let row_j = &mut rest[..=j];
        for k in 0..j {
            axmy(&mut row_j[..=k], l[j * n + k], &done[k * n..=k * n + k]);
        }
        let l_jj = l[j * n + j];
        for v in row_j.iter_mut() {
            *v = *v / l_jj;
        }
    }
    cholesky_backward_rows(&l, &mut inv, n, n);
    mirror_upper(&mut inv, n);

    // A finite matrix whose pivots pass can still have an inverse too large
    // to represent (a tiny but positive variance); that is singular in
    // floating point, so reject it rather than return infinities.
    if !all_finite(&inv) {
        debug!("{} has an inverse that is not finite", what);
        return Err(KalmanError::SingularMatrix);
    }

    #[cfg(feature = "prometheus-metrics")]
    _timer.finish_matrix_inversion();

    Ok(inv)
}

/// Lower-triangular square root `L` of a symmetric positive definite matrix
/// (`P = L Lᵀ`), with the upper triangle zero. Used to spread sigma and
/// cubature points. Only a pivot that is not positive is rejected, so a
/// covariance that is merely small is accepted.
pub(crate) fn spd_sqrt<T: KalmanScalar>(p: &[T], n: usize) -> KalmanResult<Vec<T>> {
    let mut l = p[..n * n].to_vec();
    cholesky_in_place(&mut l, n, T::zero()).map_err(|e| factor_error(e, "covariance"))?;
    for i in 0..n {
        for j in i + 1..n {
            l[i * n + j] = T::zero();
        }
    }
    Ok(l)
}

/// Why a linear measurement update was not applied.
pub(crate) enum UpdateFailure {
    /// The innovation covariance `S` could not be factored.
    Factor(CholeskyError),
    /// The updated state is not finite.
    NonFiniteState,
    /// The updated covariance is not finite.
    NonFiniteCovariance,
    /// The updated covariance is not PSD to working precision.
    NotPsd,
}

impl UpdateFailure {
    /// Record this failure in the metrics under the calling filter's `label`.
    #[allow(unused_variables)]
    pub(crate) fn record(&self, label: &str) {
        #[cfg(feature = "prometheus-metrics")]
        crate::metrics::record_error(
            label,
            match self {
                UpdateFailure::NonFiniteState | UpdateFailure::NonFiniteCovariance => "divergence",
                _ => "singular_matrix",
            },
        );
    }

    /// The crate error for this failure.
    pub(crate) fn into_error(self) -> KalmanError {
        match self {
            UpdateFailure::Factor(CholeskyError::Singular) => {
                debug!("Innovation covariance is singular");
                KalmanError::SingularMatrix
            }
            UpdateFailure::Factor(CholeskyError::NonFinite) => {
                KalmanError::FilterDivergence("innovation covariance is not finite".to_string())
            }
            UpdateFailure::NonFiniteState => KalmanError::FilterDivergence(
                "updated state is not finite; the update was not applied".to_string(),
            ),
            UpdateFailure::NonFiniteCovariance => KalmanError::FilterDivergence(
                "updated covariance is not finite; the update was not applied".to_string(),
            ),
            UpdateFailure::NotPsd => {
                debug!(
                    "Innovation covariance is too ill-conditioned for a valid posterior covariance"
                );
                KalmanError::SingularMatrix
            }
        }
    }
}

/// Scratch space for [`linear_update`]: `hp` and `rkt` are `m x n`, `s` is
/// `m x m`, `aph` is `n x m` and `ap` is `n x n`.
pub(crate) struct UpdateScratch<'a, T> {
    pub hp: &'a mut [T],
    pub s: &'a mut [T],
    pub aph: &'a mut [T],
    pub ap: &'a mut [T],
    pub rkt: &'a mut [T],
}

/// Linear measurement update with innovation `y`:
///
/// `S = H P Hᵀ + R` (factored by Cholesky, never inverted),
/// `K = P Hᵀ S⁻¹`, `x+ = x + K y`, and the Joseph form
/// `P+ = (I - K H) P (I - K H)ᵀ + K R Kᵀ`, a sum of PSD terms.
///
/// The result goes to `new_x` (`n`) and `new_p` (`n x n`) only; the caller
/// commits it. It fails, leaving the caller's state alone, when `S` cannot
/// be factored or the result is not finite or not PSD to working precision.
#[allow(clippy::too_many_arguments)]
pub(crate) fn linear_update<T: KalmanScalar>(
    x: &[T],
    p: &[T],
    h: &[T],
    r: &[T],
    y: &[T],
    n: usize,
    m: usize,
    ws: UpdateScratch<'_, T>,
    new_x: &mut [T],
    new_p: &mut [T],
    opts: UpdateOptions,
) -> Result<(), UpdateFailure> {
    #[cfg(feature = "small-dims")]
    let ws = match small::linear_update(x, p, h, r, y, n, m, ws, new_x, new_p, opts) {
        Ok(result) => return result,
        Err(ws) => ws,
    };
    linear_update_inline(
        x,
        p,
        h,
        r,
        y,
        n,
        m,
        ws,
        new_x,
        new_p,
        opts,
        gemm_min_dim::<T>(),
    )
}

/// [`linear_update`] forced inline, for callers with compile-time dimensions
/// (`StaticKalmanFilter`), so the loops are specialised to them. Callers with
/// runtime dimensions use [`linear_update`], which keeps one shared copy.
#[inline(always)]
#[allow(clippy::too_many_arguments)]
pub(crate) fn linear_update_inline<T: KalmanScalar>(
    x: &[T],
    p: &[T],
    h: &[T],
    r: &[T],
    y: &[T],
    n: usize,
    m: usize,
    ws: UpdateScratch<'_, T>,
    new_x: &mut [T],
    new_p: &mut [T],
    opts: UpdateOptions,
    gemm_min: usize,
) -> Result<(), UpdateFailure> {
    let UpdateScratch {
        hp,
        s,
        aph,
        ap,
        rkt,
    } = ws;

    let big = n >= gemm_min;
    let (one, zero) = (T::one(), T::zero());

    // H P (m x n)
    if !(big
        && gemm(
            m,
            n,
            n,
            one,
            Operand::rows(h, n),
            Operand::rows(p, n),
            zero,
            hp,
        ))
    {
        hp[..m * n].fill(T::zero());
        for i in 0..m {
            let hp_i = &mut hp[i * n..(i + 1) * n];
            for k in 0..n {
                axpy(hp_i, h[i * n + k], &p[k * n..(k + 1) * n]);
            }
        }
    }

    // S = (H P) Hᵀ + R, exactly symmetric.
    s[..m * m].copy_from_slice(&r[..m * m]);
    for i in 0..m {
        let hp_i = &hp[i * n..(i + 1) * n];
        for j in i..m {
            let ij = i * m + j;
            s[ij] = dot_from(s[ij], hp_i, &h[j * n..(j + 1) * n]);
        }
    }
    mirror_upper(s, m);

    // Factor S = L Lᵀ with a pivot test relative to each diagonal entry of S,
    // so singularity is detected at any scale. S is never inverted.
    trace!("Factoring innovation covariance");
    cholesky_in_place_inline(s, m, rel_tol::<T>(m)).map_err(UpdateFailure::Factor)?;

    // Kᵀ = S⁻¹ (H P), by triangular solves (m x n), in place of H P.
    // Both covariance forms need H P after the solve overwrites it.
    rkt[..m * n].copy_from_slice(&hp[..m * n]);
    let kt = hp;
    cholesky_solve_rows_inline(s, kt, m, n);

    // x+ = x + K y
    new_x[..n].copy_from_slice(&x[..n]);
    for j in 0..m {
        axpy(&mut new_x[..n], y[j], &kt[j * n..(j + 1) * n]);
    }

    if !opts.joseph_form {
        // P+ = P - K (H P), upper triangle then mirrored, so P+ is exactly
        // symmetric. `rkt` holds H P; K = (Kᵀ)ᵀ.
        new_p[..n * n].copy_from_slice(&p[..n * n]);
        let done = big
            && gemm(
                n,
                m,
                n,
                -one,
                Operand::transposed(kt, n),
                Operand::rows(rkt, n),
                one,
                new_p,
            );
        for l in 0..if done { 0 } else { m } {
            let hp_l = &rkt[l * n..(l + 1) * n];
            for i in 0..n {
                axmy(
                    &mut new_p[i * n + i..(i + 1) * n],
                    kt[l * n + i],
                    &hp_l[i..],
                );
            }
        }
        mirror_upper(new_p, n);
        return accept_update(new_x, new_p, n, ap, opts);
    }

    // Joseph form with A = I - K H, never formed: A P = P - K (H P), and
    // (A P) Aᵀ = A P - (A P Hᵀ) Kᵀ. `rkt` holds H P.
    ap[..n * n].copy_from_slice(&p[..n * n]);
    if !(big
        && gemm(
            n,
            m,
            n,
            -one,
            Operand::transposed(kt, n),
            Operand::rows(rkt, n),
            one,
            ap,
        ))
    {
        for l in 0..m {
            let hp_l = &rkt[l * n..(l + 1) * n];
            for i in 0..n {
                axmy(&mut ap[i * n..(i + 1) * n], kt[l * n + i], hp_l);
            }
        }
    }
    // A P Hᵀ (n x m)
    if !(big
        && gemm(
            n,
            n,
            m,
            one,
            Operand::rows(ap, n),
            Operand::transposed(h, n),
            zero,
            aph,
        ))
    {
        for i in 0..n {
            let ap_i = &ap[i * n..(i + 1) * n];
            for l in 0..m {
                aph[i * m + l] = dot_from(zero, ap_i, &h[l * n..(l + 1) * n]);
            }
        }
    }
    // R Kᵀ (m x n), in place of H P.
    if !(big
        && gemm(
            m,
            m,
            n,
            one,
            Operand::rows(r, m),
            Operand::rows(kt, n),
            zero,
            rkt,
        ))
    {
        rkt[..m * n].fill(T::zero());
        for i in 0..m {
            let rkt_i = &mut rkt[i * n..(i + 1) * n];
            for l in 0..m {
                axpy(rkt_i, r[i * m + l], &kt[l * n..(l + 1) * n]);
            }
        }
    }
    // P+ = A P - (A P Hᵀ) Kᵀ + K (R Kᵀ), upper triangle then mirrored.
    new_p[..n * n].copy_from_slice(&ap[..n * n]);
    if !(big
        && gemm(
            n,
            m,
            n,
            -one,
            Operand::rows(aph, m),
            Operand::rows(kt, n),
            one,
            new_p,
        )
        && gemm(
            n,
            m,
            n,
            one,
            Operand::transposed(kt, n),
            Operand::rows(rkt, n),
            one,
            new_p,
        ))
    {
        for i in 0..n {
            let row = &mut new_p[i * n + i..(i + 1) * n];
            for l in 0..m {
                axmy(row, aph[i * m + l], &kt[l * n + i..(l + 1) * n]);
            }
            for l in 0..m {
                axpy(row, kt[l * n + i], &rkt[l * n + i..(l + 1) * n]);
            }
        }
    }
    mirror_upper(new_p, n);

    accept_update(new_x, new_p, n, ap, opts)
}

/// Accept only a finite estimate and, when `opts.check_psd`, a covariance that
/// is PSD to working precision. `work` (`n x n`) is scratch.
#[inline(always)]
fn accept_update<T: KalmanScalar>(
    new_x: &[T],
    new_p: &[T],
    n: usize,
    work: &mut [T],
    opts: UpdateOptions,
) -> Result<(), UpdateFailure> {
    if STRICT && !all_finite(&new_x[..n]) {
        return Err(UpdateFailure::NonFiniteState);
    }
    if STRICT && !all_finite(&new_p[..n * n]) {
        return Err(UpdateFailure::NonFiniteCovariance);
    }
    if opts.check_psd && !psd_to_working_precision_inline(&new_p[..n * n], n, &mut work[..n * n]) {
        return Err(UpdateFailure::NotPsd);
    }
    Ok(())
}

/// Memory that a filter with `Vec` storage keeps between calls, so that its
/// predict and update stop allocating once it has grown to the filter's
/// dimensions. It holds no state: a new or cloned filter starts with an empty
/// one.
pub(crate) struct Workspace<T> {
    scratch: Vec<T>,
    x: Vec<T>,
    p: Vec<T>,
    jacobian: Vec<T>,
}

impl<T> Default for Workspace<T> {
    fn default() -> Self {
        Self {
            scratch: Vec::new(),
            x: Vec::new(),
            p: Vec::new(),
            jacobian: Vec::new(),
        }
    }
}

impl<T> Clone for Workspace<T> {
    fn clone(&self) -> Self {
        Self::default()
    }
}

impl<T> core::fmt::Debug for Workspace<T> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.write_str("Workspace")
    }
}

/// The buffers of one [`linear_update`] taken from a [`Workspace`]: the
/// innovation `y` (`m`), to be filled in first, the scratch, and the
/// candidate state (`n`) and covariance (`n x n`).
pub(crate) struct UpdateBuffers<'a, T> {
    pub y: &'a mut [T],
    pub scratch: UpdateScratch<'a, T>,
    pub new_x: &'a mut [T],
    pub new_p: &'a mut [T],
}

impl<T: KalmanScalar> Workspace<T> {
    /// `len` entries of scratch, and the candidate state (`n`) and
    /// covariance (`n x n`). Contents are left from earlier calls.
    fn take(&mut self, len: usize, n: usize) -> (&mut [T], &mut [T], &mut [T]) {
        if self.scratch.len() < len {
            self.scratch.resize(len, T::zero());
        }
        if self.x.len() != n {
            self.x.resize(n, T::zero());
        }
        if self.p.len() != n * n {
            self.p.resize(n * n, T::zero());
        }
        (&mut self.scratch[..len], &mut self.x, &mut self.p)
    }

    /// Scratch for [`propagate_covariance`] (`n x n`), and the candidate state
    /// and covariance.
    pub(crate) fn predict_buffers(&mut self, n: usize) -> (&mut [T], &mut [T], &mut [T]) {
        self.take(n * n, n)
    }

    /// The buffers for a [`linear_update`] with state dimension `n` and
    /// measurement dimension `m`.
    pub(crate) fn update_buffers(&mut self, n: usize, m: usize) -> UpdateBuffers<'_, T> {
        let (mn, mm, nn) = (m * n, m * m, n * n);
        let (scratch, new_x, new_p) = self.take(3 * mn + mm + nn + m, n);
        let (hp, rest) = scratch.split_at_mut(mn);
        let (s, rest) = rest.split_at_mut(mm);
        let (aph, rest) = rest.split_at_mut(mn);
        let (ap, rest) = rest.split_at_mut(nn);
        let (rkt, y) = rest.split_at_mut(mn);
        UpdateBuffers {
            y,
            scratch: UpdateScratch {
                hp,
                s,
                aph,
                ap,
                rkt,
            },
            new_x,
            new_p,
        }
    }

    /// Make the candidate state and covariance the filter's `x` and `p`, by
    /// swapping storage rather than copying.
    pub(crate) fn commit(&mut self, x: &mut Vec<T>, p: &mut Vec<T>) {
        core::mem::swap(x, &mut self.x);
        core::mem::swap(p, &mut self.p);
    }

    /// A buffer of `len` entries for a model Jacobian, owned by the caller
    /// until it hands it back with [`put_jacobian`](Self::put_jacobian).
    pub(crate) fn take_jacobian(&mut self, len: usize) -> Vec<T> {
        let mut j = core::mem::take(&mut self.jacobian);
        j.resize(len, T::zero());
        j
    }

    /// Keep the buffer from [`take_jacobian`](Self::take_jacobian) for the
    /// next call.
    pub(crate) fn put_jacobian(&mut self, j: Vec<T>) {
        self.jacobian = j;
    }

    /// [`commit`](Self::commit) for the covariance alone.
    pub(crate) fn commit_covariance(&mut self, p: &mut Vec<T>) {
        core::mem::swap(p, &mut self.p);
    }
}

// ---------------------------------------------------------------------------
// Sigma-point (unscented and cubature) filters.
//
// A point set is a row-major `dim x num` matrix: column `i` is point `i`.
// ---------------------------------------------------------------------------

/// Fill `out` (`n x num`) with points spread around `x` along the columns of
/// the lower-triangular square root `l` of the covariance: with a centre point
/// `x` in column 0 when `with_center`, then `x + scale L eᵢ` and
/// `x - scale L eᵢ` for each `i`.
pub(crate) fn spread_points<T: KalmanScalar>(
    x: &[T],
    l: &[T],
    n: usize,
    scale: T,
    with_center: bool,
    out: &mut [T],
) {
    let c = usize::from(with_center);
    let num = 2 * n + c;
    for j in 0..n {
        let row = &mut out[j * num..(j + 1) * num];
        if with_center {
            row[0] = x[j];
        }
        for i in 0..n {
            row[c + i] = x[j] + scale * l[j * n + i];
            row[c + n + i] = x[j] - scale * l[j * n + i];
        }
    }
}

/// Map each point (column) of `points` (`n x num`) through `f`, which returns
/// a `dim`-vector, and return the results as a `dim x num` point set.
pub(crate) fn transform_points<T: KalmanScalar>(
    points: &[T],
    n: usize,
    num: usize,
    dim: usize,
    mut f: impl FnMut(&[T], &mut [T]),
) -> Vec<T> {
    let mut out = vec![T::zero(); dim * num];
    let mut point = vec![T::zero(); n];
    let mut mapped = vec![T::zero(); dim];
    for i in 0..num {
        for j in 0..n {
            point[j] = points[j * num + i];
        }
        f(&point, &mut mapped);
        for j in 0..dim {
            out[j * num + i] = mapped[j];
        }
    }
    out
}

/// Parallel version of [`transform_points`]: the points are mapped on
/// rayon's thread pool.
#[cfg(feature = "parallel")]
pub(crate) fn transform_points_par<T: KalmanScalar + Send + Sync>(
    points: &[T],
    n: usize,
    num: usize,
    dim: usize,
    f: impl Fn(&[T], &mut [T]) + Sync,
) -> Vec<T> {
    use rayon::prelude::*;
    let mapped: Vec<Vec<T>> = (0..num)
        .into_par_iter()
        .map_init(
            || vec![T::zero(); n],
            |point, i| {
                for j in 0..n {
                    point[j] = points[j * num + i];
                }
                let mut mapped = vec![T::zero(); dim];
                f(point, &mut mapped);
                mapped
            },
        )
        .collect();
    let mut out = vec![T::zero(); dim * num];
    for (i, mapped) in mapped.iter().enumerate() {
        for j in 0..dim {
            out[j * num + i] = mapped[j];
        }
    }
    out
}

/// Weighted mean of the points (columns) of a `dim x num` point set.
pub(crate) fn points_mean<T: KalmanScalar>(
    points: &[T],
    dim: usize,
    num: usize,
    weight: impl Fn(usize) -> T,
) -> Vec<T> {
    let mut mean = vec![T::zero(); dim];
    for i in 0..num {
        let w = weight(i);
        for j in 0..dim {
            mean[j] = mean[j] + w * points[j * num + i];
        }
    }
    mean
}

/// `noise + Σᵢ wᵢ (aᵢ - a_mean)(bᵢ - b_mean)ᵀ` for point sets `a` (`da x num`)
/// and `b` (`db x num`): a `da x db` cross-covariance, or a covariance when
/// `a` and `b` are the same set.
#[allow(clippy::too_many_arguments)]
pub(crate) fn points_cross_covariance<T: KalmanScalar>(
    a: &[T],
    a_mean: &[T],
    da: usize,
    b: &[T],
    b_mean: &[T],
    db: usize,
    num: usize,
    weight: impl Fn(usize) -> T,
    noise: Option<&[T]>,
) -> Vec<T> {
    let mut out = match noise {
        Some(q) => q[..da * db].to_vec(),
        None => vec![T::zero(); da * db],
    };
    let mut a_diff = vec![T::zero(); da];
    let mut b_diff = vec![T::zero(); db];
    for i in 0..num {
        for j in 0..da {
            a_diff[j] = a[j * num + i] - a_mean[j];
        }
        for j in 0..db {
            b_diff[j] = b[j * num + i] - b_mean[j];
        }
        let w = weight(i);
        for j in 0..da {
            axpy(&mut out[j * db..(j + 1) * db], w * a_diff[j], &b_diff);
        }
    }
    out
}

/// Make a square matrix exactly symmetric by averaging it with its transpose.
pub(crate) fn symmetrize<T: KalmanScalar>(a: &mut [T], n: usize) {
    let half = T::one() / (T::one() + T::one());
    for i in 0..n {
        for j in i + 1..n {
            let avg = (a[i * n + j] + a[j * n + i]) * half;
            a[i * n + j] = avg;
            a[j * n + i] = avg;
        }
    }
}

/// New state, covariance and innovation from [`sigma_update`].
pub(crate) type SigmaUpdate<T> = (Vec<T>, Vec<T>, Vec<T>);

/// Sigma-point measurement update. `offsets` (`n x num`) are the points
/// drawn from the predicted mean `x` and covariance `P`, centred on `x` (so
/// their weighted covariance is `P`, including any process noise), and
/// `z_points` (`m x num`) are the points `x + offsets` mapped through the
/// measurement function. The offsets are passed directly, not recovered by
/// subtracting `x` from the absolute points, so they keep their precision
/// even when `x` is so large that the absolute points round to it.
///
/// `S = Pzz + R` is factored by Cholesky (never inverted), `K = Pxz S⁻¹`,
/// `x+ = x + K (z - ẑ)`, and the covariance is accumulated from the residual
/// of each point, `P+ = Σᵢ wᵢ (δxᵢ - K δzᵢ)(δxᵢ - K δzᵢ)ᵀ + K R Kᵀ`, exactly
/// symmetric. Returns the new state, covariance and the innovation, only
/// when the result is finite and the covariance is PSD to working precision.
#[allow(clippy::too_many_arguments)]
pub(crate) fn sigma_update<T: KalmanScalar>(
    x: &[T],
    offsets: &[T],
    z_points: &[T],
    r: &[T],
    z: &[T],
    n: usize,
    m: usize,
    num: usize,
    w_mean: impl Fn(usize) -> T,
    w_cov: impl Fn(usize) -> T + Copy,
) -> Result<SigmaUpdate<T>, UpdateFailure> {
    let z_pred = points_mean(z_points, m, num, w_mean);
    trace!(
        "Sigma-point update: predicted measurement {}",
        crate::logging::format_state(&z_pred, "z_pred")
    );

    // S = Pzz + R, factored in place.
    let mut s = points_cross_covariance(
        z_points,
        &z_pred,
        m,
        z_points,
        &z_pred,
        m,
        num,
        w_cov,
        Some(r),
    );
    cholesky_in_place(&mut s, m, rel_tol::<T>(m)).map_err(UpdateFailure::Factor)?;

    // Pzx = Pxzᵀ (m x n), then Kᵀ = S⁻¹ Pzx by triangular solves.
    let zero_mean = vec![T::zero(); n];
    let pzx = points_cross_covariance(
        z_points, &z_pred, m, offsets, &zero_mean, n, num, w_cov, None,
    );
    let mut kt = pzx;
    cholesky_solve_rows(&s, &mut kt, m, n);

    // x+ = x + K y, with innovation y = z - ẑ
    let y: Vec<T> = z[..m]
        .iter()
        .zip(&z_pred)
        .map(|(&zi, &zp)| zi - zp)
        .collect();
    let mut new_x = x[..n].to_vec();
    for j in 0..m {
        axpy(&mut new_x, y[j], &kt[j * n..(j + 1) * n]);
    }

    // P+ = Σᵢ wᵢ eᵢ eᵢᵀ + K R Kᵀ with residuals eᵢ = δxᵢ - K δzᵢ. Expanded,
    // this is P - K Pxzᵀ - Pxz Kᵀ + K S Kᵀ (the sigma-point form of Joseph's
    // update), so an error in K enters it only to second order. Summing the
    // residuals instead of subtracting cross terms from P never cancels
    // large terms against each other: when R is far below P the residuals
    // vanish and K R Kᵀ keeps the posterior variance near R, instead of
    // rounding it to zero or below, and no intermediate is larger than the
    // terms of the result, so it cannot overflow when the result is
    // representable.
    let mut new_p = vec![T::zero(); n * n];
    let mut e = vec![T::zero(); n];
    for i in 0..num {
        for j in 0..n {
            e[j] = offsets[j * num + i];
        }
        for l in 0..m {
            axmy(
                &mut e,
                z_points[l * num + i] - z_pred[l],
                &kt[l * n..(l + 1) * n],
            );
        }
        let w = w_cov(i);
        for j in 0..n {
            let we = w * e[j];
            let row = &mut new_p[j * n..(j + 1) * n];
            for k in j..n {
                row[k] = row[k] + we * e[k];
            }
        }
    }
    // + K R Kᵀ, with R Kᵀ (m x n).
    let mut rkt = vec![T::zero(); m * n];
    for l in 0..m {
        let rkt_l = &mut rkt[l * n..(l + 1) * n];
        for k in 0..m {
            axpy(rkt_l, r[l * m + k], &kt[k * n..(k + 1) * n]);
        }
    }
    for i in 0..n {
        for j in i..n {
            let mut v = new_p[i * n + j];
            for l in 0..m {
                v = v + kt[l * n + i] * rkt[l * n + j];
            }
            new_p[i * n + j] = v;
        }
    }
    mirror_upper(&mut new_p, n);

    if STRICT && !all_finite(&new_x) {
        return Err(UpdateFailure::NonFiniteState);
    }
    if STRICT && !all_finite(&new_p) {
        return Err(UpdateFailure::NonFiniteCovariance);
    }
    // Accept only a covariance that is PSD to working precision, as the
    // linear update does.
    let mut work = vec![T::zero(); n * n];
    if !psd_to_working_precision(&new_p, n, &mut work) {
        return Err(UpdateFailure::NotPsd);
    }
    Ok((new_x, new_p, y))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spd(n: usize, seed: f64) -> Vec<f64> {
        let a: Vec<f64> = (0..n * n)
            .map(|i| ((i as f64 + seed) * 0.37).sin())
            .collect();
        let mut p = vec![0.0; n * n];
        for i in 0..n {
            for j in 0..n {
                let dot: f64 = (0..n).map(|k| a[i * n + k] * a[j * n + k]).sum();
                p[i * n + j] = dot / n as f64 + if i == j { 1e-3 } else { 0.0 };
            }
        }
        p
    }

    #[test]
    fn spd_inverse_matches_the_full_cholesky_solve_bit_for_bit() {
        for n in [1, 2, 3, 4, 7, 12, 33] {
            for seed in [0.5, 2.0, 9.0] {
                let a = spd(n, seed);
                let mut l = vec![0.0; n * n];
                assert!(factor_spd(&a, n, &mut l).is_ok());
                let mut want = vec![0.0; n * n];
                for i in 0..n {
                    want[i * n + i] = 1.0;
                }
                cholesky_solve_rows(&l, &mut want, n, n);
                mirror_upper(&mut want, n);

                let got = spd_inverse(&a, n, "a").unwrap();
                for (g, w) in got.iter().zip(&want) {
                    assert_eq!(g.to_bits(), w.to_bits(), "n = {n}, seed = {seed}");
                }
            }
        }
    }

    /// The size-specialised copies give exactly the results of the generic
    /// kernels, for every size they cover and both update forms.
    #[cfg(feature = "small-dims")]
    fn small_dims_match_generic<T: KalmanScalar>() {
        let c = |v: f64| T::from(v).unwrap();
        let bits = |a: &[T]| {
            a.iter()
                .map(|v| KalmanScalar::to_f64(v).to_bits())
                .collect::<Vec<_>>()
        };
        for n in 1..=10 {
            let f: Vec<T> = (0..n * n)
                .map(|i| {
                    c(((i as f64) * 0.71).cos() * 0.5 + if i % (n + 1) == 0 { 1.0 } else { 0.0 })
                })
                .collect();
            let p: Vec<T> = spd(n, 1.5).into_iter().map(c).collect();
            let q: Vec<T> = spd(n, 4.0).into_iter().map(|v| c(v * 1e-2)).collect();
            let x: Vec<T> = (0..n).map(|i| c((i as f64 * 1.3).sin())).collect();

            let (mut fp, mut want, mut got) = (
                vec![c(0.0); n * n],
                vec![c(0.0); n * n],
                vec![c(0.0); n * n],
            );
            propagate_covariance_inline(&f, &p, &q, n, &mut fp, &mut want, gemm_min_dim::<T>());
            propagate_covariance(&f, &p, &q, n, &mut fp, &mut got);
            assert_eq!(bits(&got), bits(&want), "propagate, n = {n}");

            for m in 1..=n + 1 {
                let h: Vec<T> = (0..m * n)
                    .map(|i| c(((i as f64) * 0.43 + 0.2).sin()))
                    .collect();
                let r: Vec<T> = spd(m, 7.0).into_iter().map(|v| c(v * 0.1)).collect();
                let y: Vec<T> = (0..m).map(|i| c(0.3 - i as f64 * 0.1)).collect();
                for opts in [UpdateOptions::checked(), UpdateOptions::fast()] {
                    let run = |specialised: bool| {
                        let (mn, mm, nn) = (m * n, m * m, n * n);
                        let mut buf = vec![c(0.0); 3 * mn + mm + nn];
                        let (hp, rest) = buf.split_at_mut(mn);
                        let (s, rest) = rest.split_at_mut(mm);
                        let (aph, rest) = rest.split_at_mut(mn);
                        let (ap, rkt) = rest.split_at_mut(nn);
                        let ws = UpdateScratch {
                            hp,
                            s,
                            aph,
                            ap,
                            rkt,
                        };
                        let (mut nx, mut np) = (vec![c(0.0); n], vec![c(0.0); n * n]);
                        let ok = if specialised {
                            linear_update(&x, &p, &h, &r, &y, n, m, ws, &mut nx, &mut np, opts)
                        } else {
                            linear_update_inline(
                                &x,
                                &p,
                                &h,
                                &r,
                                &y,
                                n,
                                m,
                                ws,
                                &mut nx,
                                &mut np,
                                opts,
                                gemm_min_dim::<T>(),
                            )
                        }
                        .is_ok();
                        (ok, bits(&nx), bits(&np))
                    };
                    assert_eq!(run(true), run(false), "update, n = {n}, m = {m}, {opts:?}");
                }
            }
        }
    }

    #[cfg(feature = "small-dims")]
    #[test]
    fn small_dims_match_generic_f64() {
        small_dims_match_generic::<f64>();
    }

    #[cfg(feature = "small-dims")]
    #[test]
    fn small_dims_match_generic_f32() {
        small_dims_match_generic::<f32>();
    }
}
