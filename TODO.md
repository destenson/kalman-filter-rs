# Long-term goals

These are directions for the crate, not commitments for any release.

## Numerical robustness

- Square-root and UD-factorized filter forms
- Accept a very ill-conditioned update conservatively instead of refusing it with `SingularMatrix`
- Decide whether an `R` with an exact zero diagonal is valid; the filters currently reject it at construction

## New capabilities

- Rauch-Tung-Striebel (fixed-interval) and fixed-lag smoothers
- Time-varying F, Q, H and R in the linear core
- Control input (a `B·u` term) for the linear filters; the non-linear filters already take an optional control, the linear ones do not
- Treat a non-finite measurement component as missing rather than rejecting the whole measurement, so a sensor that reports one bad channel can still contribute the rest
- Automatic differentiation for EKF Jacobians (`JacobianStrategy::Automatic` is declared but not implemented)
- Interacting Multiple Model (IMM) and adaptive noise estimation

## Platforms and integration

- Implement the declared `serde` feature
- CI on macOS and Windows as well as Linux

## Performance

- Remove per-cycle heap allocations from predict and update
- Optional accelerated matrix backends, with published benchmark numbers

## Validation

- Cross-validate results against FilterPy and other reference implementations
