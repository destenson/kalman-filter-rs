# Agent Note: Doing less work in the shared linear algebra

Status: implemented

## Problem

The shared kernels in [src/kernels.rs](../../../src/kernels.rs) and [src/linalg.rs](../../../src/linalg.rs) did work that the result does not need. The Joseph-form update formed `A = I - K H` and ran two `n x n x n` products on it, although `K (H P)` from the gain step already gives `A P`. The `Vec` filters allocated their scratch on every predict and update. The information filter inverted `R` and formed `Hᵀ R⁻¹ H` on every update, although both depend only on `H` and `R`. `spd_inverse` ran the forward triangular solve over every column of the identity, although row `k` of the intermediate result is zero beyond column `k`.

## Decision

The Joseph form is evaluated without forming `A`: `A P = P - K (H P)`, then `(A P) Aᵀ = A P - (A P Hᵀ) Kᵀ`, plus `K (R Kᵀ)`, upper triangle then mirrored. The formula is unchanged; only the association differs, so results move in the last bits. The products drop from about `2n³ + n²m` to about `3n²m + m²n` flops, and the `n x n` scratch for `A` becomes an `n x m` one (`UpdateScratch::aph`).

`KalmanFilter` and `ExtendedKalmanFilter` keep a private `Workspace` ([src/kernels.rs](../../../src/kernels.rs)) that holds the scratch, the innovation and the candidate estimate between calls, so they stop allocating once it has grown to the filter's size. A successful step swaps the candidate storage with `x` and `P` instead of copying it. The workspace holds no state: a clone starts with an empty one.

`InformationFilter` keeps `Hᵀ R⁻¹` and `Hᵀ R⁻¹ H` in a private cache with copies of the `H` and `R` they came from. Each update compares the public `H` and `R` with those copies, which costs `mn + m²` comparisons, and recomputes only on a difference, so editing either field can never leave the cache stale and no setters are needed. Equal values with the same sign of zero give exactly the values a recomputation would. `ExtendedInformationFilter` caches `R⁻¹` the same way; its `H` is a Jacobian that changes every step, so nothing else is reusable.

`spd_inverse` restricts each forward-solve row operation to the columns that can be non-zero, then runs the ordinary backward solve. Every skipped term subtracts a product with an exact `+0` from an entry that is still its initial value, so the result is bit-for-bit the same as the full solve; `spd_inverse_matches_the_full_cholesky_solve_bit_for_bit` pins that.

`InformationFilter::predict` and `ExtendedInformationFilter::predict` form `F P Fᵀ + Q` with the shared `propagate_covariance` kernel instead of its own loops over the full matrix: the upper triangle only, mirrored, and through matrixmultiply from the same sizes as `KalmanFilter`. The predicted covariance is exactly symmetric and differs from the old loops by about one unit in the last place; its inverse differs by up to the inversion's own error bound, about the condition number times machine epsilon. `InformationFilter::predict` is 20% faster at `n = 12` and 36% faster at `n = 32`.

Measured on a 4-core x86_64 VM, release build, `m = n/2`: the checked update is 13-23% faster for `n` from 12 to 32 in `f64` and `f32` (for example 13.7 µs to 10.5 µs at `n = 32`, `f64`), and up to 33% faster when `m` is much smaller than `n`. A full `KalmanFilter` predict and update cycle is 10-21% faster. `spd_inverse` gains up to 14% at `n >= 16`. At `n = 4` the differences are within the measurement noise.

The Cholesky factorisation, the triangular solves and the PSD check have `_inline` versions in [src/linalg.rs](../../../src/linalg.rs), forced inline, which `linear_update_inline` calls; the plain names stay out of line for the other callers. `StaticKalmanFilter` and the `small-dims` copies therefore get those routines specialised to their constant dimensions too, which cuts the static update's instructions by about 40% and its predict + update at n = 4 from 147 to 134 ns (checked) and 83 to 74 ns (fast), with identical results. The runtime-sized `linear_update` inlines them as well, which costs about 4 KB of code and changes its speed by under 5%.

## Alternatives considered

Making `H` and `R` private behind getters and a setter that refreshes the cache would avoid the comparison, but breaks every caller that reads or writes the fields; the comparison is far cheaper than the work it saves.

Allocating the scratch on each call, as before, keeps the structs constructible with struct literals, but costs a fixed 40 to 100 ns per cycle and rules out allocation-free steady-state operation.

Rewriting the loops into forms that vectorise while keeping the strict left-to-right summation order (a column Cholesky vectorised across rows, and `(F P) Fᵀ` as row updates against a transposed `F`) gave identical bits but ran 10-60% slower on the baseline x86_64 target, so it was dropped.

Dot products with several independent accumulators were 10-25% faster on the loop paths and in Cholesky, but they change rounding everywhere, including borderline PSD verdicts, and were declined.

Restricting the backward solve of `spd_inverse` to the upper triangle needs entries of later rows that are not yet computed, or their mirrored values, which changes the result; it was dropped.

## Consequences

The checked update's covariance differs from the previous release in the last bits; every test, including the ill-conditioned PSD tests, holds unchanged. The fast update and the linear predict are untouched. The private fields mean `KalmanFilter`, `ExtendedKalmanFilter`, `InformationFilter` and `ExtendedInformationFilter` can no longer be built with struct literals; the changelog lists this. The workspace keeps about `3mn + m² + 2n²` entries alive between calls, which each call used to allocate and free, and the information filter's cache about `2mn + m² + n²`. `spec_change_no_heap_allocation_in_steady_state` pins the allocation-free cycle.
