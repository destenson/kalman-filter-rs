# Changelog

## [Unreleased]

### Added

- `no_std` support. With the default features off and the new `libm` feature on, the crate builds on `core` + `alloc` (for example for `thumbv7em-none-eabihf`), with `libm` supplying float math. The linear, extended, unscented, cubature, information and extended information filters work without `std`, as do the `log`, `nalgebra`, `serde`, `adskalman`, `alloc` and `legacy` features. The particle and ensemble filters, the distributed, consensus and sparse information filters, and the `parallel`, `opencv`, `prometheus-metrics` and `tracing-subscriber` features need `std`. Builds that already turn off the default features without enabling `libm` are unchanged.

### Changed

- The `parallel`, `opencv`, `prometheus-metrics` and `tracing-subscriber` features now turn on `std`.

## [1.0.2]

No public API changes from 1.0.1 (`cargo semver-checks` reports no semver update required). Some calls that used to panic, silently store NaN, or silently do nothing now return an error or skip the step instead. See **Changed behaviour**.

### Fixed

- `KalmanFilter` uses the Joseph-form covariance update and a Cholesky solve of the innovation covariance, with pivot tests relative to each matrix's own scale. A singular innovation covariance is detected at any scale, and a well-conditioned one is accepted at any scale.
- `KalmanFilter::update` changes the filter only when the result is finite and the covariance is positive semi-definite to working precision. Otherwise it returns an error and leaves the filter unchanged.
- `KalmanFilter`'s stored covariances are kept exactly symmetric.
- `EnsembleKalmanFilter` inflation widens the spread around the forecast mean. It used the pre-forecast mean, which shifted the ensemble whenever the model moved it.
- `HybridFilter::to_information_form` and `to_covariance_form` return an error when the inner filter is missing, instead of reporting success. `auto_select_form` rejects an empty H instead of quietly choosing the covariance form.
- The benchmarks and the `position_2d`, `sensor_fusion` and `simple_1d` examples build with the `legacy` feature.
- `ParticleFilter::update` left every weight at 1 instead of 1/N when every particle had zero likelihood. This showed when resampling was disabled.
- The `logging_demo` example no longer panics.

### Changed behaviour

- `KalmanFilter::initialize` (and so `KalmanFilterBuilder::build`) returns an error for zero dimensions, wrong-length or overflowing sizes, NaN or infinite inputs, a non-PSD initial or process noise covariance, and a measurement noise covariance that is not PSD with a positive diagonal. Some of these used to panic or be accepted.
- `KalmanFilter::update` returns `FilterDivergence` for a NaN or infinite measurement.
- `KalmanFilter::predict`, `ExtendedKalmanFilter::predict`, `EnsembleKalmanFilter::forecast` and `ParticleFilter::predict` skip a step that would produce a NaN or infinite estimate and log it at error level, because they cannot return an error in 1.x. They used to store the non-finite values.
- `ParticleFilter::update` returns `FilterDivergence` when the likelihood function returns NaN or an infinite value (positive or negative), and leaves the weights unchanged. When every particle has zero likelihood, it resets the weights to uniform (1/N) and logs a warning.

### Logging

- `log` is now an optional dependency behind a `log` feature, enabled by default. With the feature off, the crate does not depend on `log`, and its log calls compile to nothing.
- The filters no longer log failures that they also return as an error. The caller gets the error and can log it. Detail the error type cannot carry, such as which input failed or where a pivot failed, is logged at debug level.
- The per-step numerical stability checks were removed from predict and update. They computed a condition estimate on every step only to decide whether to log a warning.

### Documentation and packaging

- The README, crate docs and `docs/SOTA.md` now describe what 1.x actually does, and the examples in them compile.
- The stale TODO files were replaced by a short list of long-term goals in `TODO.md`.
- The published package no longer includes `.github/` or a coverage report. The unused `once_cell` dependency was removed.
- Test coverage was expanded substantially.
- `Cargo.lock` is refreshed to the latest compatible dependency versions. The minimum versions in `Cargo.toml` are unchanged.

## [1.0.1] - 2025-10-06

### Changed

- Routine messages from the builders and filters (such as "filter created") are logged at debug level instead of info.
- The minimum supported versions of `nalgebra` (0.34.1) and `log` (0.4.28) were raised.

### Documentation

- The `EnsembleKalmanFilter` documentation example calls the correct update method.
- The README and `docs/SOTA.md` show the released version number instead of a pre-release one.

## [1.0.0] - 2025-09-01

Initial release.
