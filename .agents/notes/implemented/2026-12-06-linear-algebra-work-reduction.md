# Agent Note: Doing less work in the shared linear algebra

Status: implemented

## Problem

The shared kernels in [src/kernels.rs](../../../src/kernels.rs) and [src/linalg.rs](../../../src/linalg.rs) did work that the result does not need. The Joseph-form update formed `A = I - K H` and ran two `n x n x n` products on it, although `K (H P)` from the gain step already gives `A P`. Each `Vec` filter update allocated the innovation separately from the update's scratch. `spd_inverse` ran the forward triangular solve over every column of the identity, although row `k` of the intermediate result is zero beyond column `k`.

## Decision

The Joseph form is evaluated without forming `A`: `A P = P - K (H P)`, then `(A P) Aᵀ = A P - (A P Hᵀ) Kᵀ`, plus `K (R Kᵀ)`, upper triangle then mirrored. The formula is unchanged; only the association differs, so results move in the last bits. The products drop from about `2n³ + n²m` to about `3n²m + m²n` flops, and the `n x n` scratch for `A` becomes an `n x m` one (`UpdateScratch::aph`).

`VecUpdate` makes one allocation that holds the innovation, the scratch and the candidate estimate. `KalmanFilter` and `ExtendedKalmanFilter` write the innovation into it and then apply the update.

`spd_inverse` restricts each forward-solve row operation to the columns that can be non-zero, then runs the ordinary backward solve. Every skipped term subtracts a product with an exact `+0` from an entry that is still its initial value, so the result is bit-for-bit the same as the full solve; `spd_inverse_matches_the_full_cholesky_solve_bit_for_bit` pins that.

`InformationFilter::predict` and `ExtendedInformationFilter::predict` form `F P Fᵀ + Q` with the shared `propagate_covariance` kernel instead of its own loops over the full matrix: the upper triangle only, mirrored, and through matrixmultiply from the same sizes as `KalmanFilter`. The predicted covariance is exactly symmetric and differs from the old loops by about one unit in the last place; its inverse differs by up to the inversion's own error bound, about the condition number times machine epsilon. `InformationFilter::predict` is 20% faster at `n = 12` and 36% faster at `n = 32`.

Measured on a 4-core x86_64 VM, release build, `m = n/2`: the checked update is 13-23% faster for `n` from 12 to 32 in `f64` and `f32` (for example 13.7 µs to 10.5 µs at `n = 32`, `f64`), and up to 33% faster when `m` is much smaller than `n`. A full `KalmanFilter` predict and update cycle is 10-21% faster. `spd_inverse` gains up to 14% at `n >= 16`. At `n = 4` the differences are within the measurement noise.

## Alternatives considered

Rewriting the loops into forms that vectorise while keeping the strict left-to-right summation order (a column Cholesky vectorised across rows, and `(F P) Fᵀ` as row updates against a transposed `F`) gave identical bits but ran 10-60% slower on the baseline x86_64 target, so it was dropped.

Dot products with several independent accumulators were 10-25% faster on the loop paths and in Cholesky, but they change rounding everywhere, including borderline PSD verdicts, and were declined.

Restricting the backward solve of `spd_inverse` to the upper triangle needs entries of later rows that are not yet computed, or their mirrored values, which changes the result; it was dropped.

## Consequences

The checked update's covariance differs from the previous release in the last bits; every test, including the ill-conditioned PSD tests, holds unchanged. The fast update and the linear predict are untouched. Small-dimension cost is unchanged, so fixed overhead (allocation per call, the PSD check) now dominates at `n <= 8`.
