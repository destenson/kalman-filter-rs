# State of the Art Review: Kalman Filter Implementations

## Executive Summary

This document reviews Kalman filter implementations, with a detailed, measured comparison of `kalman_filters` against the other Rust crates and a broader, unmeasured look at libraries in other languages.

Last updated 2026-12-06, for `kalman_filters` 1.1.1. The Rust ecosystem comparison and its benchmarks are from that date. The sections on other languages date from the January 2025 version of this review and have not been re-checked.

### Key Findings

- `kalman_filters` has the widest range of filter types of any general-purpose crate: KF, EKF, UKF, CKF, information (including extended, sparse and distributed/consensus forms), ensemble and particle filters. No other crate in the survey covers CKF, EnKF and distributed information filtering together.
- It is behind the state of the art in four areas:
  - **Speed.** On the linear and extended filters it is 3 to 9 times slower than the fastest crate, and about 1.7 to 1.9 times slower than smelly's dynamically sized filters, which have the same kind of runtime-sized API. Its UKF is closer: 1.7 times slower than the fastest at n = 32, and faster there than kfilter, typed-kalman and smelly's static UKF.
  - **Static sizes.** Only the linear filter has a statically sized form (`StaticKalmanFilter`, behind the `nalgebra` feature), and it is no faster than the `Vec`-based filter. Most competitors are built on const generics or nalgebra's generic dimensions throughout.
  - **Smoothers and numerically robust forms.** It has no RTS or fixed-lag smoother, and no square-root or UD form. adskalman, kalmanfilt, minikalman, typed-kalman and bayes_estimate each have at least one of these.
  - **Embedded.** The crate builds for `no_std` targets but needs a global allocator, and the particle and ensemble filters need `std`. minikalman, typed-kalman, kfilter and adskalman run without an allocator.
- The `serde` feature exists, but in 1.1.1 no type implements `Serialize` or `Deserialize`. Among the main crates below, only kfilter has working serde support.

## Global Landscape Analysis

### Filter Implementation Coverage by Language

| Language | Leading Libraries | Filter Variants | Production Ready | Performance (not measured, except Rust) |
|----------|------------------|-----------------|------------------|-------------|
| **Rust (Ours)** | kalman_filters | 7 (KF, EKF, UKF, PF, EnKF, CKF, IF) | ✅ | Measured: 3 to 9× slower than the fastest Rust crate for KF and EKF, 1.7 to 5.5× for UKF (see below) |
| **Rust (Others)** | minikalman, bayes_estimate, typed-kalman, smelly, kfilter, adskalman, kalmanfilt | 2 to 9 | ✅ | Measured: the fastest Rust crates (see below) |
| **MATLAB** | Control System Toolbox | 8+ | ✅ | Good |
| **C++** | OpenCV, BFL | 5-6 | ✅ | Excellent |
| **Python** | FilterPy | 10+ | ✅ | Poor |
| **Julia** | KalmanFilters.jl | 6 | ✅ | Very Good |
| **Java** | Apache Commons | 2-3 | ✅ | Good |
| **JavaScript** | kalmanjs | 1-2 | ⚠️ | Poor |
| **Go** | go-kalman | 2 | ⚠️ | Good |
| **R** | KFAS | 5+ | ✅ | Moderate |

## Rust Ecosystem Comparison

### How the crates were found

Searches on crates.io for `kalman`, `kalman filter`, `ukf`, `unscented`, `ekf`, `extended kalman`, `unscented kalman`, `particle filter`, `ensemble kalman`, `enkf`, `information filter`, `cubature`, `square root filter`, `bayesian filter`, `rauch tung striebel`, `kalman smoother`, `rts smoother`, `state estimation`, `sensor fusion` and `tracking`. Each candidate's published source was downloaded from crates.io and read; the matrices below come from that source, not only from the README. Download counts are crates.io's all-time count and its count for the last 90 days, as of the survey date.

### The main general-purpose crates

These are the crates that offer general Kalman filtering as a library, are published with source, and either are maintained or are widely used.

#### Filter types

| Crate | KF | EKF | UKF | CKF | Information | Square-root / UD | EnKF | Particle | Smoother | Other |
|---|---|---|---|---|---|---|---|---|---|---|
| **kalman_filters 1.1.1** | ✅ | ✅ analytic or finite-difference Jacobians | ✅ | ✅ | ✅ IF, extended IF, sparse IF, distributed IF with consensus | ❌ | ✅ (with localization) | ✅ (several resampling strategies) | ❌ | |
| [adskalman] 0.18.0 | ✅ | ◐ the user linearizes each step | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ✅ RTS | |
| [kalmanfilt] 0.3.0 | ✅ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ✅ RTS | g-h and g-h-k filters, discrete Bayes |
| [bayes_estimate] 0.20.0 | ✅ | ✅ | ✅ | ❌ | ✅ | ✅ UD, information root, unscented root | ❌ | ✅ SIR | ❌ | reciprocal condition numbers |
| [minikalman] 0.9.1 | ✅ | ✅ | ✅ | ◐ UKF with α = 1, β = 0, κ = 0 | ✅ | ✅ square-root and UD | ❌ | ❌ | ✅ RTS and fixed-lag | Luenberger observer, recursive least squares, Student-t robust correction, gating, noise adaptation |
| [kfilter] 0.5.1 | ✅ | ✅ | ✅ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | multi-rate measurements |
| [smelly] 0.2.0 | ✅ | ✅ | ✅ | ❌ | ❌ | ❌ | ❌ | ✅ | ❌ | |
| [typed-kalman] 0.1.1 | ✅ | ✅ (optional automatic Jacobians) | ✅ | ❌ | ❌ | ✅ square-root KF and UKF | ❌ | ❌ | ✅ RTS (also unscented) | NIS/NEES consistency checks |
| [kalman-rust] 0.3.1 | ◐ fixed 1D, 2D and bounding-box trackers | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | ❌ | object tracking |

✅ yes, ◐ partly (see the note in the cell), ❌ no.

#### Platform, API and maintenance

| Crate | `no_std` | Static sizes | Scalar types | Linear algebra | serde | License | MSRV | Latest release | Downloads (all time / 90 days) |
|---|---|---|---|---|---|---|---|---|---|
| **kalman_filters 1.1.1** | ◐ needs `alloc` and `libm`; particle, ensemble and distributed filters need `std` | ◐ linear KF only, with the `nalgebra` feature | f32, f64 | its own row-major `Vec<T>` code; nalgebra optional | ◐ feature exists, nothing implements it yet | MIT | 1.87 | 2026-12-06 | 93,195 / 7,797 |
| adskalman | ✅ no allocation | ✅ nalgebra generic dimensions (static or dynamic) | any nalgebra `RealField` | nalgebra | ❌ | MIT OR Apache-2.0 | 1.89 | 2026-08-07 | 275,911 / 35,556 |
| kalmanfilt | ✅ (`alloc` optional) | ✅ nalgebra generic dimensions | f32, f64 | nalgebra | ❌ | MIT | not declared | 2024-11-16 | 325,149 / 62,021 |
| bayes_estimate | ✅ | ✅ nalgebra generic dimensions | any nalgebra `RealField` | nalgebra | ❌ | MIT | not declared | 2026-06-04 | 45,633 / 2,735 |
| minikalman | ✅ no allocation, runs on Cortex-M0+ | ✅ const generics, caller-provided buffers | f32, f64, Q16.16 and Q32.32 fixed point | its own; nalgebra interop optional | ❌ | MIT OR Apache-2.0 | 1.85 | 2026-11-24 | 56,805 / 10,295 |
| kfilter | ✅ no allocation (`defmt` support) | ✅ const generics only | any nalgebra `RealField` | nalgebra | ✅ | MIT | not declared | 2026-05-22 | 25,140 / 9,743 |
| smelly | ✅ static filters do not allocate; dynamic ones need `alloc` | ✅ both static (`S*` types) and dynamic | f32, f64 | nalgebra | ❌ | BSD-3-Clause | not declared | 2026-10-25 | 1,177 / 1,177 |
| typed-kalman | ✅ no allocation | ✅ const generics only | f32, f64 | nalgebra | ❌ | MIT OR Apache-2.0 | 1.89 | 2026-10-06 | 32 / 32 |
| kalman-rust | ❌ | fixed small models | f32 only | nalgebra | ❌ | MIT | not declared | 2026-08-20 | 20,302 / 7,041 |

Notes:

- adskalman is the most depended-on crate here, and `kalman_filters` can re-export it through its `adskalman` feature.
- kalmanfilt has the most downloads, but its last release was in November 2024. gazefilter-kalman 0.2.0 is a fork of it.
- smelly and typed-kalman are new (first published in October 2026). typed-kalman's README describes its own benchmark suite but publishes no numbers yet.
- sci-filter 0.2.0 depends on both smelly and `kalman_filters`.

### Other crates found

These were found in the same searches but are narrower, domain-specific, very new with little use, or unmaintained. They were not benchmarked.

| Crate | Version (date) | What it offers | License |
|---|---|---|---|
| [spacelab-estimation] | 0.3.0 (2026-10) | Orbit determination: EKF variants (multiplicative, invariant), square-root information filter, square-root UKF, EnKF, particle filter, IMM, H∞, RTS and fixed-lag smoothers. Large (about 23k lines). `no_std`. | MIT OR Apache-2.0 |
| [yakf] | 0.1.12 (2022-07) | EKF variants (error-state, second-order), UKF, Lie groups SO(2), SO(3), SE(2), SE(3). `no_std`. | MIT OR Apache-2.0 |
| [nonlinear-filters] | 0.1.0 (2026-10) | Sigma-point filters with adaptive noise, gating, consider covariance, IMM. | MIT |
| [aegis-filter] | 0.4.0 (2026-11) | Scalar KF, 2D UKF, error-state KF, H∞; no linear algebra dependency; serde. | MIT OR Apache-2.0 |
| [estima] | 0.3.0 (2025-10) | UKF on manifolds (quaternions). `no_std`. | MIT |
| [solow-statespace] | 0.7.4 (2026-09) | Econometric state-space models: KF and smoother, SARIMAX, dynamic factor models (ndarray). | BSD-3-Clause |
| [filter] | 0.2.0 (2020-06) | KF, g-h filters. Unmaintained. | MIT |
| [linearkalman] | 0.1.3 (2017-02) | KF and smoother (rulinalg). Unmaintained. | GPL-3.0 |
| ukf, rust-ukf, rudie, ukalman, kalman_rs, kalmanrs, kalman_filter, kalman-fusion, kalman, robo-kalman-filter, kalix | 2018 to 2026 | Small or single-purpose KF or UKF implementations, most with one or two releases. | MIT or GPL-3.0 |

Navigation and attitude crates that embed a Kalman filter for one fixed model (eskf, drifters-eskf, fusion-nav, ekf2, sensor-fusion, uf-ahrs, multicalc and similar) were left out, because they are not general filtering libraries.

### Performance

#### Setup

- One iteration is one predict step and one update step, measured with criterion 0.7 (500 ms warm-up, 2 s measurement, 40 samples). Each table cell is the mean of two full runs; the two runs agreed within 5% on all but one cell (9%).
- Model: constant velocity with `axes` independent axes, state `[p0, v0, p1, v1, …]` with n = 2·axes, positions measured (m = n/2). Q = 10⁻³·I, R = 0.1·I, P₀ = I, dt = 0.1, every measurement component 1.0. Sizes: n = 4, 12 and 32.
- EKF: the same linear model passed as a nonlinear model with constant Jacobians, so it measures each crate's EKF overhead. UKF: Merwe scaled sigma points with α = 0.1, β = 2, κ = 0, and the process and measurement functions passed as closures or model types.
- f64 throughout. Release profile, Rust 1.97.0, x86-64 Linux, a 4-core Intel Xeon virtual machine. Absolute times will differ on other machines; the ratios are what matter.
- Versions: kalman_filters 1.1.1 (with the `nalgebra` feature for `StaticKalmanFilter`), smelly 0.2.0, adskalman 0.18.0, kfilter 0.5.1, typed-kalman 0.1.1, minikalman 0.9.1 (`std` feature; filters built with its `alloc` builders, so the fixed-size buffers sit on the heap).
- Agreement check: after 200 steps of the same measurement sequence, the linear filters of kalman_filters (both forms), smelly, kfilter, typed-kalman and minikalman, and the UKFs of kalman_filters and smelly, all end with the same state and covariance to six significant digits. adskalman and the other EKF and UKF implementations were not part of that check.

#### Results

Time per predict + update, lower is better. The factor in brackets is relative to the fastest crate in that column.

##### Linear Kalman filter

| Crate | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** (`Vec` API) | 553 ns (8.9×) | 3.72 µs (3.1×) | 41.9 µs (3.2×) |
| **kalman_filters** `StaticKalmanFilter` | 298 ns (4.8×) | 3.47 µs (2.9×) | 44.3 µs (3.4×) |
| smelly (dynamic) | 312 ns (5.0×) | 1.98 µs (1.7×) | 13.0 µs (fastest) |
| smelly (static) | 103 ns (1.7×) | 1.19 µs (fastest) | 20.1 µs (1.5×) |
| adskalman | 163 ns (2.6×) | 2.25 µs (1.9×) | 33.9 µs (2.6×) |
| kfilter | 62 ns (fastest) | 1.55 µs (1.3×) | 24.7 µs (1.9×) |
| typed-kalman | 138 ns (2.2×) | 2.40 µs (2.0×) | 34.2 µs (2.6×) |
| minikalman | 114 ns (1.8×) | 1.91 µs (1.6×) | 29.2 µs (2.2×) |

##### Extended Kalman filter

| Crate | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** (`Vec` API) | 595 ns (8.4×) | 3.73 µs (3.0×) | 42.3 µs (3.2×) |
| smelly (dynamic) | 317 ns (4.5×) | 2.06 µs (1.7×) | 13.0 µs (fastest) |
| smelly (static) | 108 ns (1.5×) | 1.23 µs (fastest) | 19.5 µs (1.5×) |
| kfilter | 71 ns (fastest) | 1.63 µs (1.3×) | 26.3 µs (2.0×) |
| typed-kalman | 135 ns (1.9×) | 2.43 µs (2.0×) | 34.7 µs (2.7×) |

##### Unscented Kalman filter

| Crate | n = 4 | n = 12 | n = 32 |
|---|---:|---:|---:|
| **kalman_filters** (`Vec` API) | 1.68 µs (5.5×) | 8.75 µs (2.2×) | 73.9 µs (1.7×) |
| smelly (dynamic) | 980 ns (3.2×) | 5.70 µs (1.5×) | 43.3 µs (fastest) |
| smelly (static) | 308 ns (fastest) | 4.14 µs (1.1×) | 84.5 µs (2.0×) |
| kfilter | 329 ns (1.1×) | 3.91 µs (fastest) | 79.3 µs (1.8×) |
| typed-kalman | 316 ns (1.0×) | 5.87 µs (1.5×) | 123 µs (2.8×) |

#### Not measured

- adskalman and minikalman EKF and UKF, bayes_estimate, kalmanfilt and every crate in "Other crates found": not benchmarked. adskalman has no UKF and leaves EKF linearization to the caller; minikalman's EKF and UKF and bayes_estimate need model code that was not written for this comparison.
- Information, cubature, ensemble and particle filters: no comparable implementation of the same model was benchmarked, so there are no numbers for them.
- f32, embedded targets, code size and memory use: not measured. minikalman publishes Cortex-M instruction counts and typed-kalman states a Cortex-M4F image under 14 KB; neither claim was checked here.

#### Reading the numbers

- The crates do not all do the same arithmetic. kalman_filters, adskalman, typed-kalman and minikalman use the Joseph-form covariance update by default. smelly and kfilter use the shorter `P − KHP` form and then symmetrize P, which costs fewer matrix products. kfilter also inverts the innovation covariance explicitly, where the others factor it.
- At n = 32 the dynamically sized filters (smelly dynamic, and kalman_filters for the UKF) beat the statically sized ones. The cause was not profiled for this comparison; large static matrices are copied on the stack, and nalgebra uses different matrix-product code for dynamic sizes.
- kalman_filters' `Vec` API does its own linear algebra and allocates new vectors and matrices in every predict and update step, which dominates at small sizes. Its `StaticKalmanFilter` halves the time at n = 4 but stays 3 times slower than smelly's static filter.

### Where kalman_filters stands

Ahead:

- Breadth of filter types: CKF, ensemble filtering with localization, and sparse and distributed information filtering are not offered together by any other general-purpose crate in the survey.
- A runtime-sized API that needs no nalgebra types, for problems whose sizes are only known at run time.
- UKF speed at larger state sizes, where it is second to smelly's dynamic UKF.

Behind:

- Speed of the linear filter and the EKF at every size measured.
- Statically sized filters beyond the linear KF, and allocation-free operation.
- RTS and fixed-lag smoothing, square-root and UD forms, and consistency checks such as NIS/NEES.
- Fixed-point arithmetic for MCUs without an FPU (only minikalman has it).
- Working serde support.


## Comprehensive Feature Matrix (all languages)

The columns for other languages are from the January 2025 review and were not re-checked. The column for this crate is current as of 1.1.1.


### Core Filtering Algorithms

| Feature | Ours | MATLAB | C++ (OpenCV) | Python (FilterPy) | Julia | Best-in-Class |
|---------|------|--------|--------------|-------------------|-------|---------------|
| **Linear Filters** |
| Standard Kalman Filter | ✅ | ✅ | ✅ | ✅ | ✅ | All |
| Information Filter | ✅ | ✅ | ⚠️ | ✅ | ✅ | MATLAB |
| Square-root KF | ❌ | ✅ | ✅ | ✅ | ✅ | C++ |
| UD Factorized KF | ❌ | ✅ | ✅ | ⚠️ | ✅ | MATLAB |
| **Non-linear Filters** |
| Extended KF | ✅ | ✅ | ✅ | ✅ | ✅ | All |
| Unscented KF | ✅ | ✅ | ⚠️ | ✅ | ✅ | FilterPy |
| Cubature KF | ✅ | ✅ | ❌ | ✅ | ✅ | MATLAB |
| Particle Filter | ✅ | ✅ | ✅ | ✅ | ✅ | All |
| Ensemble KF | ✅ | ✅ | ⚠️ | ✅ | ✅ | Julia |
| **Smoothers** |
| RTS Smoother | ❌ | ✅ | ✅ | ✅ | ✅ | MATLAB |
| Two-filter Smoother | ❌ | ✅ | ⚠️ | ✅ | ⚠️ | MATLAB |
| Fixed-interval | ❌ | ✅ | ✅ | ✅ | ✅ | C++ |
| Fixed-lag | ❌ | ✅ | ⚠️ | ✅ | ⚠️ | MATLAB |

### Advanced Features

| Feature | Ours | MATLAB | C++ | Python | Julia | Best-in-Class |
|---------|------|--------|-----|--------|-------|---------------|
| **Numerical Stability** |
| Joseph Form | ✅ linear KF | ✅ | ✅ | ⚠️ | ✅ | C++ |
| Symmetry Enforcement | ✅ | ✅ | ✅ | ✅ | ✅ | All |
| Condition Monitoring | ✅ | ✅ | ⚠️ | ⚠️ | ✅ | MATLAB |
| Adaptive Regularization | ⚠️ | ✅ | ⚠️ | ❌ | ⚠️ | MATLAB |
| **Performance** |
| SIMD Support | ⚠️ | ✅ | ✅ | ❌ | ✅ | C++ |
| GPU Acceleration | ❌ | ✅ | ✅ | ⚠️ | ✅ | MATLAB |
| Sparse Matrix | ✅ | ✅ | ✅ | ⚠️ | ✅ | C++ |
| Static Allocation | ⚠️ linear KF only | ⚠️ | ✅ | ❌ | ⚠️ | C++ |
| **Developer Experience** |
| Builder Pattern | ✅ | ❌ | ⚠️ | ❌ | ❌ | Ours |
| Type Safety | ✅ | ❌ | ✅ | ❌ | ⚠️ | Rust/C++ |
| Comprehensive Docs | ✅ | ✅ | ⚠️ | ✅ | ⚠️ | FilterPy |
| Interactive Examples | ✅ | ✅ | ❌ | ✅ | ✅ | MATLAB |
| **Production Features** |
| Logging Support | ✅ | ⚠️ | ⚠️ | ⚠️ | ⚠️ | Ours |
| Prometheus Metrics | ✅ | ❌ | ❌ | ❌ | ❌ | Ours |
| Error Recovery | ✅ | ✅ | ⚠️ | ⚠️ | ⚠️ | Ours/MATLAB |
| Cross-validation Tests | ✅ | ✅ | ⚠️ | ✅ | ⚠️ | FilterPy |

Legend: ✅ Full support | ⚠️ Partial/Limited | ❌ Not available

## Performance Benchmarks

### Rust crates

Measured; see [Performance](#performance) under the Rust ecosystem comparison for the setup, the results and what was not measured.

### Other languages

Cross-language benchmarks have not been run. The expectations below are from the January 2025 review and are based on general language characteristics, not measurements. The Rust row has been corrected: measured against other Rust crates, this crate is 1.7 to 9 times slower than the fastest one, so it should not be expected to match C++.

| Language | Expected Performance | Memory Model | Notes |
|----------|---------------------|--------------|-------|
| C++ | Excellent | Manual/Stack | Baseline for embedded systems |
| **Rust (Ours)** | Not measured against C++ | Ownership/heap (`Vec`) | Allocates in every predict and update step; slower than the fastest Rust crates |
| Julia | Very Good | GC/JIT | JIT compilation provides optimization |
| Go | Good | GC | Concurrent GC may add latency |
| Java | Good | GC/JVM | JIT can optimize hot paths |
| MATLAB | Moderate | Interpreted | Vectorization helps performance |
| Python | Poor | Interpreted/GC | NumPy helps but still slowest |

### Benchmarks TODO

To compare with other languages, we need to:
1. Implement common benchmark scenarios across libraries
2. Run on same hardware with same datasets
3. Measure actual timings for predict/update cycles
4. Profile memory usage patterns
5. Test scaling behavior with dimension size

The comparison with other Rust crates has been done (see above). The comparison with libraries in other languages has not.

## Unique Innovations by Implementation

### MATLAB Innovations
- **Automatic Tuning**: Parameter estimation via ML
- **Symbolic Jacobians**: Automatic differentiation
- **Sensor Fusion Toolbox**: Integrated IMU/GPS/Vision fusion
- **Code Generation**: C/C++ code generation for embedded

### C++ (OpenCV/BFL) Innovations  
- **Template Metaprogramming**: Zero-cost abstractions
- **SIMD Vectorization**: AVX/SSE optimizations
- **Real-time Guarantees**: Deterministic execution
- **Minimal Dependencies**: Suitable for embedded

### Python (FilterPy) Innovations
- **Educational Focus**: Companion book and tutorials
- **Visualization Tools**: Built-in plotting utilities
- **Flexible API**: Multiple update strategies
- **Cross-validation**: Extensive test datasets

### Julia Innovations
- **Multiple Dispatch**: Elegant API design
- **Automatic Differentiation**: ForwardDiff.jl integration
- **GPU Support**: CUDA.jl integration
- **Probabilistic Programming**: Turing.jl compatibility

### Our Rust Implementation Innovations
- **Comprehensive Variant Coverage**: 7 filter types in one library
- **Production Observability**: Built-in logging and Prometheus metrics
- **Builder Pattern**: Dimension validation at build time
- **Generic Scalar Support**: Works with f32/f64
- **Validation Suite**: Analytical and textbook test cases (FilterPy/PyKalman cross-validation planned)

## Critical Feature Gaps

### High Priority (Must Have)
1. **RTS Smoother**: Industry standard for offline processing
2. **Square-root Forms**: Critical for numerical stability
3. **UD Factorization**: Required for embedded systems
4. **Automatic Differentiation**: For EKF Jacobians
5. **Fixed-interval Smoothing**: Common requirement

### Medium Priority (Should Have)
6. **GPU Acceleration**: For large-scale problems
7. **SIMD Optimization**: Performance improvement
8. **Adaptive Noise Estimation**: Robustness
9. **IMM (Interactive Multiple Model)**: Multi-hypothesis tracking
10. **H-infinity Filter**: Robust estimation

### Low Priority (Nice to Have)
11. **Symbolic Jacobians**: Developer convenience
12. **ML Integration**: Neural Kalman filters
13. **Visualization Tools**: Debugging aid
14. **WASM Support**: Browser deployment
15. **Python Bindings**: Cross-language usage

## Best Practices Extracted

### From MATLAB
- Provide comprehensive examples for each filter variant
- Include sensor fusion scenarios (IMU, GPS, vision)
- Automatic parameter tuning capabilities

### From C++
- Use template metaprogramming for zero-cost abstractions
- Implement SIMD optimizations for matrix operations
- Ensure deterministic memory allocation

### From Python
- Create educational documentation with theory
- Provide visualization and debugging tools
- Include standard test datasets

### From Julia
- Leverage multiple dispatch for clean APIs
- Integrate with automatic differentiation
- Support probabilistic programming patterns

## Competitive Positioning

### Our Unique Value Proposition
1. **Widest Range of Filter Types in Rust**: CKF, ensemble and distributed information filters are not offered together by any other Rust crate
2. **Production-Ready**: The only Rust crate in the survey with Prometheus metrics
3. **Performance**: Behind the fastest Rust crates today (3 to 9× for KF and EKF); matching them is a goal, not a current property
4. **Type Safety**: Compile-time guarantees unavailable in dynamic languages
5. **Modern API**: Builder pattern and error handling

### Target Markets
- **Embedded Systems**: `no_std` with an allocator works today; allocation-free operation is not yet available
- **Robotics**: ROS integration potential, real-time capable
- **Autonomous Vehicles**: Safety-critical applications
- **IoT/Edge**: Low memory footprint, efficient
- **Scientific Computing**: Validated algorithms, numerical stability

## Recommended Roadmap

### Phase 1: Numerical Stability (Q1 2025)
- [ ] Implement Square-root Kalman Filter
- [ ] Add UD Factorization support
- [ ] Implement Bierman-Thornton algorithm
- [ ] Add numerical stability benchmarks

### Phase 2: Smoothers (Q2 2025)
- [ ] Implement RTS (Rauch-Tung-Striebel) smoother
- [ ] Add Two-filter smoother
- [ ] Implement Fixed-interval smoothing
- [ ] Create smoothing examples

### Phase 3: Performance (Q3 2025)
- [ ] Add SIMD optimizations (portable_simd)
- [ ] Implement GPU support (optional feature)
- [ ] Optimize sparse matrix operations
- [ ] Profile and optimize hot paths

### Phase 4: Advanced Features (Q4 2025)
- [ ] Automatic differentiation support
- [ ] Adaptive noise estimation
- [ ] IMM filter implementation
- [ ] H-infinity filter

### Phase 5: Ecosystem (2026)
- [ ] Python bindings (PyO3)
- [ ] ROS2 integration
- [ ] WASM support
- [ ] Visualization tools

## Marketing Strategy

### Positioning Statement
"The most comprehensive, production-ready Kalman filter library in Rust, offering memory safety and observability for modern state estimation challenges."

### Key Differentiators
1. **Safety**: Memory-safe by design, no segfaults
2. **Performance**: Goal: close the measured gap with the fastest Rust crates
3. **Comprehensive**: 7 filter variants in one library
4. **Observable**: Built-in metrics and logging
5. **Validated**: Cross-checked against reference implementations

### Target Audiences
1. **Rust Developers**: Need production Kalman filtering
2. **Embedded Engineers**: Migrating from C/C++
3. **Robotics Teams**: Safety-critical applications
4. **Research Groups**: Validated, documented algorithms
5. **Industry**: Autonomous systems, IoT, aerospace

## Conclusion

Our Kalman filter implementation offers the widest range of filter types in the Rust ecosystem. It is behind the best Rust crates in speed, statically sized and allocation-free filters, smoothers, and square-root forms; the measured comparison above shows by how much.

### Immediate Actions
1. ✅ Complete this SOTA analysis
2. Implement RTS smoother (highest demand)
3. Add square-root forms for numerical stability
4. Create migration guides from other libraries
5. ✅ Publish benchmarks vs Rust competitors (cross-language benchmarks still to do)

### Success Metrics
- Become the most downloaded Kalman filter crate on crates.io
- Achieve 1000+ GitHub stars within 12 months
- Get adopted by 3+ major robotics/autonomous projects
- Maintain <5% performance overhead vs C++
- Zero safety issues reported

---
*Document Version: 1.1.0*  
*Last Updated: 2026-12-06 (Rust ecosystem comparison); January 2025 (other languages)*  
*Next Review: Q2 2025*

[adskalman]: https://crates.io/crates/adskalman
[kalmanfilt]: https://crates.io/crates/kalmanfilt
[bayes_estimate]: https://crates.io/crates/bayes_estimate
[minikalman]: https://crates.io/crates/minikalman
[kfilter]: https://crates.io/crates/kfilter
[smelly]: https://crates.io/crates/smelly
[typed-kalman]: https://crates.io/crates/typed-kalman
[kalman-rust]: https://crates.io/crates/kalman-rust
[spacelab-estimation]: https://crates.io/crates/spacelab-estimation
[yakf]: https://crates.io/crates/yakf
[nonlinear-filters]: https://crates.io/crates/nonlinear-filters
[aegis-filter]: https://crates.io/crates/aegis-filter
[estima]: https://crates.io/crates/estima
[solow-statespace]: https://crates.io/crates/solow-statespace
[filter]: https://crates.io/crates/filter
[linearkalman]: https://crates.io/crates/linearkalman
