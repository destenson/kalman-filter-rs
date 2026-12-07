# Changelog

## [Unreleased]

### Added

- `UpdateOptions` chooses the numerical safeguards of an update for `KalmanFilter`, `StaticKalmanFilter` and `ExtendedKalmanFilter`. Each filter stores its options in a new `update_options` field, which plain `update` uses. Set them with `update_options(..)` on `KalmanFilterBuilder` and `ExtendedKalmanFilterBuilder`, or `with_update_options(..)` on `StaticKalmanFilter`. `update_with(measurement, options)` overrides them for one call, in either direction. `UpdateOptions::checked()` is the Joseph-form covariance update and a check that the new covariance is PSD to working precision. `UpdateOptions::fast()` uses `P = P - K(HP)` (kept exactly symmetric) and skips the PSD check. It is faster, but on ill-conditioned models the covariance can become indefinite without an error. With the new `strict` feature, non-finite results are rejected under either preset. Which one is the default depends on the new `stable-update` feature (see below).
- The `stable-update` feature, in the default features, makes `UpdateOptions::checked()` the default update. Without it the default is `UpdateOptions::fast()`. With default features nothing changes. Because Cargo features are additive, turning it on anywhere in a dependency graph can only make updates safer. The default features are planned to drop it in a future major release, which would make `fast()` the default.
- With the `opencv` feature, the new `kalman_filters::opencv` module converts between OpenCV `Mat`s and the crate's row-major `Vec<T>` matrices (`mat_from_slice` and `mat_to_vec`, for `f32` and `f64`), and `KalmanFilterBuilder::from_opencv(&cv_kalman_filter)` starts a builder from a configured `cv::KalmanFilter`, copying its state, covariance, transition, process noise, measurement and measurement noise matrices. Errors are returned as `opencv::Error`: a `Mat` of the wrong element type, a non-continuous `Mat`, or a `cv::KalmanFilter` with a control matrix. Before this, the feature compiled the `opencv` crate but nothing used it.
- `benches/opencv_comparison.rs` (needs the `opencv` feature) times `KalmanFilter` against `cv::KalmanFilter` on the docs/SOTA.md constant-velocity model.
- The `parallel` feature, which only pulled in `rayon` before, adds `_par` versions of the steps of the particle, ensemble, unscented and cubature filters that run on `rayon`'s thread pool: `ParticleFilter::predict_par`, `update_par` and `update_gaussian_par`, `EnsembleKalmanFilter::forecast_par`, `update_par` and `update_localized_par`, and `predict_par` and `update_par` on `UnscentedKalmanFilter` and `CubatureKalmanFilter`. Their closures and systems must be `Sync`. They give the same results as the serial methods, except that an unseeded particle filter's `predict_par` draws different process noise from the same distribution (a seeded one, see below, draws the same). The serial methods are unchanged. Each `_par` method times its own serial and parallel runs on that filter and only uses the thread pool when the serial run takes longer than a budget and the parallel run is faster, so small steps run at serial speed. The default budget comes from the number of threads and the cost of a hand-off to the pool, measured once per process; each filter's public `parallel_tuning` field (a `ParallelTuning`) and the builders' `parallel_budget(..)` set it by hand. With the `parallel` feature on, code that builds one of these filters with a struct literal must add the `parallel_tuning` field. The README's "Parallel processing" section has measured speedups.
- `ParticleFilterBuilder::seed(u64)` and `EnsembleKalmanFilterBuilder::seed(u64)` make particle and ensemble filter runs reproducible: a filter built with the same seed and fed the same inputs makes the same random draws, so it gives the same results on every run. This covers the initial particles or ensemble, the particle filter's process noise and resampling, and the ensemble filter's perturbed observations. The seeded `_par` methods give exactly the same results as the serial ones, whatever the number of threads: a seeded particle filter's predict step draws its noise in fixed chunks of 256 particles, each from its own generator derived from the seed. A seed uses `StdRng`, whose algorithm may change in a future `rand` release, which would change what a seed produces. The new optional `chacha` feature adds `seed_chacha(u64)` to both builders, which uses `ChaCha8Rng` from `rand_chacha` instead and keeps a seed's results across `rand` releases; turning the feature on does not change what `seed` produces. Filters built without a seed draw from `rand::thread_rng` as before. The filters keep their generator in a new public `rng` field of the new type `FilterRng`.
- `predict_dt(dt)` runs one predict step with the time step `dt` instead of the stored one, which it leaves unchanged, on `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `CubatureKalmanFilter` and `ExtendedInformationFilter`. `ParticleFilter` has `predict_dt(motion_model, dt)` and `EnsembleKalmanFilter` has `forecast_dt(dt)`. With the `parallel` feature, `predict_dt_par` and `forecast_dt_par` do the same for the `_par` steps of the unscented, cubature, particle and ensemble filters. The process noise is used as stored. Each returns `KalmanResult<()>`, and a `dt` that is not finite and greater than zero returns the new `KalmanError::InvalidParameter` without changing the filter. Like `predict` and `forecast`, the extended, particle and ensemble versions skip and log a step that would produce a non-finite estimate, and still return `Ok`.
- The optional `small-dims` feature adds copies of the predict and update kernels with the state and measurement dimensions fixed at compile time, for every state dimension below the size where the products switch to `matrixmultiply` (n up to 7 for `f64`, up to 9 for `f32`) and every measurement dimension up to n. `KalmanFilter`, `ExtendedKalmanFilter` and the information filters' predict pick the copy for their size at run time. Results are bit-for-bit identical. Predict + update is 30-55% faster at those sizes (`KalmanFilter` at n = 4, m = 2: 329 to 187 ns with the default update), and other sizes are unaffected. The cost is code size: about 270 KB for `f64` and 320 KB (Cortex-M) to 500 KB (x86_64) for `f32`, per scalar type the program uses, so the feature is off by default. It works without `std`.
- The `strict` feature, off by default, turns on the per-step finiteness checks: `update` of `KalmanFilter`, `StaticKalmanFilter` and `ExtendedKalmanFilter` rejects a non-finite measurement, and predict and update refuse to commit a non-finite state or covariance in those filters, the unscented and cubature filters' update, and the particle and ensemble filters' predict. Construction still always rejects non-finite or invalid inputs. It works without `std`.
- The `rand` feature, in the default features, gates everything in the crate that draws random numbers: the particle and ensemble filters, their builders, and the `rng` module with `FilterRng`. Without it the crate does not depend on `rand` or `rand_distr`. The `chacha` feature turns it on.
- `NonlinearSystem` has four provided methods that write into a buffer the filter supplies: `state_transition_into`, `measurement_into`, `state_jacobian_into` and `measurement_jacobian_into`. `ExtendedKalmanFilter` and the unscented and cubature filters call them, with buffers they keep between steps. Their default bodies call the existing `Vec` methods, which stay required, and copy the result, so existing models work unchanged and give identical results. A model that implements them saves those allocations: an `ExtendedKalmanFilter` whose model implements all four makes no allocations in steady state, and a predict + update at n = 4 takes about 130 ns less (452 to 321 ns with the default update). A model that implements only the `Vec` methods pays for the copy, about 20 ns per cycle at that size. A returned `Vec` of the wrong length no longer panics the step; the overlapping entries are used.

### Changed behaviour

- The per-step finiteness checks now run only with the new `strict` feature, which is off by default. Without it, `update` of `KalmanFilter`, `StaticKalmanFilter` and `ExtendedKalmanFilter` no longer returns `FilterDivergence` for a NaN or infinite measurement, and predict and update of those filters, the unscented and cubature filters' update, and the particle and ensemble filters' predict commit a non-finite state or covariance instead of refusing the step. With `stable-update` on (a default feature), an update whose covariance is not finite is still refused, because it fails the PSD check. To keep the previous behaviour, add `strict` to the crate's features.
- The particle and ensemble filters (`ParticleFilter`, `EnsembleKalmanFilter`, their builders, `Particle`, `ResamplingStrategy`, `EnsembleStatistics` and the `particle`, `ensemble` and `rng` modules) now need the new `rand` feature. Builds with default features are unaffected. Builds with `default-features = false` that use them must add `rand` to the crate's features (for example `features = ["std", "rand"]`).
- `KalmanError` has a new variant, `InvalidParameter(String)`, for an argument outside its allowed range. Code that matches on `KalmanError` without a wildcard arm must add an arm for it.
- Builds with `default-features = false` now get `UpdateOptions::fast()` as the default update of `KalmanFilter`, `StaticKalmanFilter` and `ExtendedKalmanFilter`, instead of `UpdateOptions::checked()`. That includes the `no_std` build with `--no-default-features --features libm`. Their updates are cheaper, but no longer use the Joseph form, and no longer refuse an update whose covariance is not PSD, so on ill-conditioned models the covariance can become indefinite without an error. To keep the previous behaviour, add `stable-update` to the crate's features (for example `features = ["libm", "stable-update"]`), or set `UpdateOptions::checked()` on the filter. Builds with default features are unaffected.
- The `legacy` feature and the `kalman_filters::legacy` module are removed, along with the `legacy` example. With the feature on, `kalman_filters::KalmanFilter` was the `f32`-only wrapper from the `legacy` module (`new(state_dim, measurement_dim, control_dim)`, `transition_matrix`, `correct`, ...) and the real filter was re-exported as `ModernKalmanFilter`; both of those are gone, and `kalman_filters::KalmanFilter` is always `filter::KalmanFilter`. Callers must drop `legacy` from their features, since Cargo rejects an unknown feature. Code that used the wrapper must build the filter with `KalmanFilterBuilder` or `KalmanFilter::new(state_dim, measurement_dim)`, set the `F`, `H`, `Q`, `R`, `P` and `x` fields in place of `transition_matrix`, `measurement_matrix`, `process_noise_cov`, `measurement_noise_cov`, `error_cov_post` and `state_post`, call `predict()` for `predict(None)` and `update(measurement)` for `correct(measurement)` (which now returns a `Result` the wrapper used to discard), and read `x` and `P` (or `state()` and `covariance()`) for `state()` and `error_cov()`. Code that used `ModernKalmanFilter` must use `KalmanFilter`.
- `ParticleFilter` and `EnsembleKalmanFilter` have a new public field, `rng`. Code that builds one of them with a struct literal must add it (`rng: FilterRng::default()` keeps the previous, unseeded behaviour). Code that uses the constructors or builders is unaffected.
- `KalmanFilter`, `ExtendedKalmanFilter`, `InformationFilter` and `ExtendedInformationFilter` have a new private field that holds scratch memory between calls, so they can no longer be built with a struct literal or destructured without `..`. Build them with their constructors or builders. Their public fields are unchanged.
- `KalmanFilter`, `StaticKalmanFilter` and `ExtendedKalmanFilter` have a new public field, `update_options`. Code that builds one of them with a struct literal must add it (`update_options: UpdateOptions::checked()` keeps the previous behaviour). Code that uses the constructors or builders is unaffected.

### Changed

- The `opencv` feature accepts any `opencv` crate from 0.88.4 to 0.102 (it required 0.95 before), so an application that already uses `opencv` shares its version, and its `Mat` type, with this crate. When nothing else picks a version, Cargo chooses 0.102, which needs Rust 1.88; on Rust 1.87, pin `opencv` to 0.98 or older in the application. The crate's minimum Rust version stays 1.87.
- `KalmanFilter`, `StaticKalmanFilter` and `ExtendedKalmanFilter` compute the n x n products of predict and update with the `matrixmultiply` crate (a new dependency, `no_std`-compatible) when n is 8 or more for `f64` and 10 or more for `f32`. For n = 32, a predict + update cycle takes about half the time. Results at those sizes change in the last digits. Smaller filters and other scalar types keep the previous loops and give identical results.
- `StaticKalmanFilter` is about twice as fast (275 to 134 ns per predict + update at n = 4): its predict and update use copies of the shared kernels specialised to its compile-time dimensions, including the Cholesky factorisation, triangular solves and PSD check, and switch to `matrixmultiply` from n = 16. Results are unchanged.
- `InformationFilter::predict` and `ExtendedInformationFilter::predict` compute the predicted covariance `F P Fᵀ + Q` with the same kernel as `KalmanFilter`: only the upper triangle, mirrored, and with `matrixmultiply` from the same sizes. The predicted covariance is now exactly symmetric, and predict is about a third faster at n = 32. Results change in the last digits; on an ill-conditioned covariance the predicted information matrix can differ by more, up to the error the inversion itself allows.
- `KalmanFilter` keeps its scratch memory between calls, so after the first predict and update it does not allocate at all (it made 3 allocations per cycle before, and 11 before that). `ExtendedKalmanFilter` does the same; its predict and update allocate only what the system's callbacks return. This saves a fixed cost per call: a predict + update cycle is about 15% faster at n = 4, and the gain shrinks as n grows.
- The Joseph-form update does less work: it computes `(I - K H) P` as `P - K (H P)`, reusing `H P` from the gain, and never forms `I - K H`. The checked update (the default) is 13-23% faster for n = 12 to 32, and up to a third faster when there are many fewer measurements than states. The covariance changes in the last digits.
- `InformationFilter::update` keeps `Hᵀ R⁻¹` and `Hᵀ R⁻¹ H` between calls and recomputes them only after `H` or `R` changes, which it detects by comparing the fields with the values they were computed from. An update is 4-7 times faster, with identical results. `ExtendedInformationFilter::update` keeps `R⁻¹` the same way (its `H` is a Jacobian that changes every step), which saves an m x m inversion per update. Inverting an SPD matrix (in the information and ensemble filters) skips arithmetic on known zeros, also with identical results.

## [1.1.2]

A patch release with no API changes: the adskalman comparison benchmark builds again, `AverageConsensus` logs an error it used to drop silently, and CI builds the benchmarks and the API docs.

### Fixed

- The adskalman comparison benchmark (`cargo bench --features adskalman`) did not compile against adskalman 0.17. It now runs adskalman's filter on the same model as the crate's `KalmanFilter`, carrying the estimate from one step to the next.
- `AverageConsensus::get_consensus` logs the error at error level when the averaged information state cannot be built. It used to return `None` with no trace of why. It still returns `None`.

### Documentation and packaging

- CI builds the benchmarks with default features and with every std-side feature, on stable and on 1.87, and runs clippy on every target, benchmarks included, with every std-side feature.
- CI builds the API docs with default features, with every std-side feature, and for `thumbv7em-none-eabihf` without `std`, and fails on rustdoc warnings.
- `nalgebra` is a dev-dependency, used by the adskalman benchmark. It does not change the crate's dependencies.

## [1.1.1]

Two methods are added for settings the filters stored but never used, and some inputs that used to panic or produce NaN are now rejected with an error. See **Changed behaviour**.

### Added

- `ParticleFilter::update_gaussian(measurement, measurement_fn)` weights each particle by a Gaussian likelihood built from `measurement_noise_std`. The filter stored that setting but never read it, because `update` takes a caller-supplied likelihood function. `update` is unchanged.
- `EnsembleKalmanFilter::update_localized(observation, state_positions, observation_positions)` applies covariance localization with `localization_radius`. The filter stored that setting but never read it. Each state variable and each observation has a position on a single axis, and the covariances estimated from the ensemble are tapered by the Gaspari-Cohn function of their distance, so an observation does not update state variables farther away than the radius. With a radius of 0 it gives exactly the same result as `update`, which is unchanged.

### Fixed

- `KalmanFilterBuilder::build` returns `DimensionMismatch` for an initial covariance, process noise or measurement noise of the wrong length. It used to panic with an index out of bounds in the symmetry check.
- `logging::matrix_condition_estimate` returns infinity for a matrix with a zero on the diagonal. It skipped zeros, so a singular matrix such as `[1, 0; 0, 0]` was reported as perfectly conditioned.
- The README says which filters use the Joseph-form covariance update. It still said that `StaticKalmanFilter`, the extended filter and the information filter used the simple `P = (I - KH)P` form.
- The information filter benchmark passed inputs of the wrong shape and panicked, which stopped the benchmark run before the particle filter groups.

### Changed behaviour

- `ParticleFilter` rejects zero particles at construction with `BuilderIncomplete`. It used to panic at the first resample.
- `EnsembleKalmanFilter` rejects ensembles with fewer than two members at construction with `BuilderIncomplete`. The ensemble covariance divides by `ensemble_size - 1`, which is zero for one member and underflows for none.
- `UnscentedKalmanFilter` construction returns `BuilderIncomplete` unless `alpha` is finite and greater than 0, `beta` is finite, and `kappa` is finite with `state_dim + kappa` greater than 0. Other values made the sigma-point weights infinite or NaN, and `predict` returned `Ok` with a NaN state. `set_parameters` still accepts any value, because it returns nothing in 1.x.

### Documentation and packaging

- The examples and benchmarks use the builders instead of the deprecated `new` constructors.
- The published package no longer includes `TODO.md`. The generated coverage report is no longer tracked in git.
- The property test comparing `KalmanFilter` with `InformationFilter` now runs both filters. It used to pass without building the information filter.
- CI checks formatting, fails on clippy warnings, tests on the declared rust-version (1.87) as well as stable, tests the std features one at a time and together, and builds for `thumbv7em-none-eabihf` and `wasm32-unknown-unknown` without `std`. Pushes to `master` and `dev-main` also test every combination of the std features and build every combination of the no_std features.

## [1.1.0]

The minimum Rust version is now declared, results of the nonlinear and information filters change in the last digits, and some updates that used to store NaN or an invalid covariance now return an error instead. See **Changed behaviour**.

### Added

- `no_std` support. With the default features off and the new `libm` feature on, the crate builds on `core` + `alloc` (for example for `thumbv7em-none-eabihf` or `wasm32-unknown-unknown`), with `libm` supplying float math. The linear, extended, unscented, cubature, information and extended information filters work without `std`, as do the `log`, `nalgebra`, `serde`, `adskalman`, `alloc` and `legacy` features. The particle and ensemble filters, the distributed, consensus and sparse information filters, and the `parallel`, `opencv`, `prometheus-metrics` and `tracing-subscriber` features need `std`. Builds that already turn off the default features without enabling `libm` are unchanged.
- In `no_std` builds, `KalmanError` implements `core::error::Error`. Builds with `std` implement `std::error::Error` as before.
- `rust-version = "1.87"` is declared in `Cargo.toml`, so older compilers give a clear error. Every build needs Rust 1.87, because `nalgebra` 0.34 requires it, and Cargo before 1.85 cannot read the manifest of its `nalgebra-macros` dependency even when the `nalgebra` feature is off.

### Fixed

- `UnscentedKalmanFilter` and `CubatureKalmanFilter` updates use a numerically robust covariance update. Points are drawn from the predicted state and covariance at update time, and the posterior is accumulated as `Σ wᵢ (δxᵢ − K δzᵢ)(δxᵢ − K δzᵢ)ᵀ + K R Kᵀ`, the sigma-point form of the Joseph update. When the measurement noise is far smaller than the predicted variance, the posterior variance stays close to its true value instead of rounding to zero, which made the next predict fail, or to a value many times too large.
- `UnscentedKalmanFilter` and `CubatureKalmanFilter` updates solve with the innovation covariance by Cholesky instead of inverting it by Gauss-Jordan with a fixed 1e-10 pivot cutoff.
- `ExtendedKalmanFilter` and `StaticKalmanFilter` use the same Cholesky solve and Joseph-form update as `KalmanFilter`. `StaticKalmanFilter` gives the same results as `KalmanFilter` for the same model, and still makes no heap allocations.
- The information filters and `EnsembleKalmanFilter` invert matrices by Cholesky with a pivot test relative to each matrix's own scale, so whether a matrix counts as singular no longer depends on the model's units. A covariance whose inverse would overflow (such as `[1e-310]`) is rejected with `SingularMatrix` instead of producing an infinite information matrix.
- `InformationFilter::predict`, `update` and `fuse_measurements` inverted the information matrix after every step only to print a debug line. A singular information matrix, which is a valid state, made the step return an error after it had already been applied. The inversion now runs only when debug logging is on, and a failure is logged instead of returned.
- With `prometheus-metrics`, `kalman_filter_matrix_inversion_duration_seconds` again records the inversions done by the information filters, the information builder and the ensemble filter.

### Changed

- The `parallel`, `opencv`, `prometheus-metrics` and `tracing-subscriber` features now turn on `std`.
- Faster filters with fewer allocations. Matrix products walk rows contiguously instead of indexed triple loops, scratch buffers are allocated once per call instead of once per sigma point or Jacobian column, and the information filters invert the information matrix once per predict instead of two or three times. On x86-64 with `f64` this is 1.5x to 2.8x faster at state sizes 12 and 32, and UKF and CKF allocations per step drop by about 70 percent. `KalmanFilter`'s results are bit-for-bit unchanged.

### Changed behaviour

- Results of the extended, unscented, cubature, information and ensemble filters change in the last digits, because they now use Cholesky instead of Gauss-Jordan. UKF and CKF results also change slightly because the update draws its points from the predicted covariance, which includes the process noise.
- `ExtendedKalmanFilter`, `UnscentedKalmanFilter`, `CubatureKalmanFilter` and `StaticKalmanFilter` updates return `SingularMatrix` or `FilterDivergence`, and leave the filter unchanged, when the result would not be finite or the covariance would not be positive semi-definite. They used to store it. `ExtendedKalmanFilter::update` also returns `FilterDivergence` for a NaN or infinite measurement.
- `UnscentedKalmanFilter` and `CubatureKalmanFilter` updates return an error when the predicted covariance cannot be factored. Repeated updates without a predict in between are now consistent. The public `sigma_points` and `cubature_points` fields still hold the points propagated by predict.
- `StaticKalmanFilter::predict` skips a step that would produce a NaN or infinite estimate and logs it, like `KalmanFilter::predict`.
- `InformationFilter` steps no longer return an error when the information matrix is singular. Some debug and trace lines from the information filters' internal state recovery no longer appear.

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
