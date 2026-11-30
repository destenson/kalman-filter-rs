# Long-term goals

These are directions for the crate, not commitments for any release.
Day-to-day work is tracked in Linear.

## Numerical robustness
- Joseph-form covariance update as an option for the linear filters
- Square-root and UD-factorized filter forms
- Report divergence (NaN, infinite or non-positive-definite covariance) as an error instead of continuing

## New capabilities
- Rauch-Tung-Striebel (fixed-interval) and fixed-lag smoothers
- Time-varying F, Q, H and R in the linear core
- Automatic differentiation for EKF Jacobians (`JacobianStrategy::Automatic` is declared but not implemented)
- Interacting Multiple Model (IMM) and adaptive noise estimation

## Platforms and integration
- `no_std` (core + alloc) support for embedded targets
- Implement the declared `parallel`, `serde` and `opencv` features
- CI on macOS and Windows as well as Linux

## Performance
- Remove per-cycle heap allocations from predict and update
- Optional accelerated matrix backends, with published benchmark numbers

## Validation
- Cross-validate results against FilterPy and other reference implementations
