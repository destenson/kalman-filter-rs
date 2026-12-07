# Agent Note: Kernels specialised to small dimensions

Status: implemented

## Problem

At small sizes the `Vec` filters spend most of a predict and update on loop overhead, not arithmetic. The shared kernels in [src/kernels.rs](../../../src/kernels.rs) take the state and measurement dimensions at run time, so iterator setup, bounds checks and short loops that cannot be unrolled dominate when n is 4. The same kernels compiled with constant dimensions (as `StaticKalmanFilter` already does) run about five times fewer instructions at n = 4, and `KalmanFilter` took twice as long as `StaticKalmanFilter` for the same work.

## Decision

The `small-dims` feature adds a `small` module in [src/kernels.rs](../../../src/kernels.rs) with one copy of `propagate_covariance` per state dimension and one copy of `linear_update` per `(n, m)` pair with `m <= n`, each a const-generic wrapper around the existing `_inline` kernel. `propagate_covariance` and `linear_update` dispatch to a copy when one exists and fall through to the generic code otherwise, so every filter that calls them (`KalmanFilter`, `ExtendedKalmanFilter`, and the predict of `InformationFilter` and `ExtendedInformationFilter`) uses the copies without changes of its own. `StaticKalmanFilter` already calls the `_inline` kernels with its own constants and is untouched.

Copies cover every n below `gemm_min_dim::<T>()`, the size where the products switch to matrixmultiply: n up to 7 for `f64` and up to 9 for `f32`. The test of n against that threshold is a constant per type, so the compiler drops the copies a type can never reach. The copies pass the same threshold to the kernel, so they run the same operations in the same order as the generic path and give bit-for-bit the same results; `small_dims_match_generic_f64` and `small_dims_match_generic_f32` pin that for every covered size, both update forms, and the uncovered `m = n + 1`.

Measured on a 4-core x86_64 VM, release build, predict + update of `KalmanFilter` with the default update: 31-46% faster for `f64` at n from 1 to 7, 28-54% for `f32` at n from 1 to 9, and 1-4% slower at uncovered sizes, which is the cost of the dispatch test. At n = 4, m = 2 for `f64`: `KalmanFilter` 329 to 187 ns, `ExtendedKalmanFilter` 427 to 257 ns. Measured code size of the copies: about 265 KB for `f64` and 500 KB for `f32` on x86_64, and 320 KB for `f32` on `thumbv7em-none-eabihf` with LTO and `opt-level = 3`.

## Alternatives considered

Copies for sizes at and above the matrixmultiply threshold were measured too: they gained only 4-12%, because the products there already run in matrixmultiply's kernels, for as much code again, so they were left out.

Dispatching on n alone, with m left at run time, was both slower (n = 4, m = 2: 136 ns against 103 ns with the fast update) and larger than dispatching on the pair, because the Cholesky solve over m and the `m x n` products stay generic.

Turning the copies on by default, either all of them or only n up to 4 (about 26 KB on Cortex-M and 44 KB on x86_64), lost to an opt-in feature: the copies cost more flash than many microcontroller targets can spare, and a program that needs the speed can turn the feature on.

Pointing users who need speed at small sizes to `StaticKalmanFilter` alone does not help the extended or information filters, which have no static form.

## Consequences

Builds without the feature are unchanged. With it, small filters are faster with identical results, binaries grow by the amounts above per scalar type used, and the crate takes longer to compile. Pairs with `m > n` and all larger sizes use the generic code. The dispatch adds a few nanoseconds to every predict and update of an uncovered size.
